"""Private, versioned mower settings and the ROS 1 import path."""

import copy
import fcntl
import hashlib
import math
import os
from pathlib import Path
import re
import shlex
import tempfile
import xml.etree.ElementTree as ET

import yaml


GAMEPAD_PROFILES = ("xbox360", "ps3", "shield", "steam_stick", "steam_touch", "switch_pro")


class ConfigError(ValueError):
    """An operator-correctable error. Messages must not contain secret values."""


def mapping(value, name):
    if not isinstance(value, dict) or not all(isinstance(k, str) for k in value):
        raise ConfigError(f"{name} must be a mapping with text keys")
    return value


class UniqueKeys(yaml.SafeLoader):
    pass


def _construct_map(loader, node):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node)
        if not isinstance(key, str) or key in result:
            raise ConfigError(f"Invalid or duplicate key at YAML line {key_node.start_mark.line + 1}")
        result[key] = loader.construct_object(value_node)
    return result


UniqueKeys.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _construct_map)


def read_yaml(path):
    try:
        data = yaml.load(Path(path).read_text(), Loader=UniqueKeys)
    except yaml.YAMLError as exc:
        mark = getattr(exc, "problem_mark", None)
        line = f" at line {mark.line + 1}" if mark else ""
        raise ConfigError(f"Invalid YAML in {Path(path).name}{line}") from None
    return mapping({} if data is None else data, Path(path).name)


def merge(base, overlay):
    result = copy.deepcopy(base)
    for k, v in overlay.items():
        if isinstance(v, dict) and isinstance(result.get(k), dict):
            result[k] = merge(result[k], v)
        else:
            result[k] = copy.deepcopy(v)
    return result


def fsync_directory(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def atomic_write(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp, path)
        fsync_directory(path.parent)
    finally:
        Path(tmp).unlink(missing_ok=True)


def migrate_emergency_latch(data_dir, latch):
    """Import a legacy latch once for this physical mower, independently of restored job data."""
    latch = Path(latch)
    marker = latch.with_name("legacy-latch-migrated")
    try:
        latch.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        with latch.with_name(".legacy-latch.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            if marker.exists():
                return
            if (Path(data_dir) / "hardware-emergency").exists() and not latch.exists():
                atomic_write(latch, b"")
            atomic_write(marker, b"1\n")
    except OSError as error:
        raise ConfigError(
            f"Cannot initialize the physical emergency store at {latch.parent}. "
            "Check the service account's write access before starting the mower."
        ) from error


def gamepad_settings(config):
    hardware = config["hardware"]
    legacy = config.get("legacy_environment", {})
    from_environment = legacy.get("OM_MOWER_GAMEPAD") if isinstance(legacy, dict) else None
    if "gamepad" in hardware:
        settings = mapping(hardware["gamepad"], "hardware.gamepad")
    else:
        settings = {"enabled": bool(from_environment), "profile": from_environment or "xbox360"}
    enabled = settings.get("enabled", True)
    profile = settings.get("profile", "xbox360")
    device = settings.get("device", "/dev/input/js0")
    if not isinstance(enabled, bool):
        raise ConfigError("hardware.gamepad.enabled must be a YAML boolean")
    if profile not in GAMEPAD_PROFILES:
        raise ConfigError("hardware.gamepad.profile must name a supported gamepad")
    if not (isinstance(device, str) and Path(device).is_relative_to("/dev/input") and
            ".." not in Path(device).parts and Path(device) != Path("/dev/input")):
        raise ConfigError("hardware.gamepad.device must be a joystick path under /dev/input")
    return {"enabled": enabled, "profile": profile, "device": device}


def validated_initial_pose(value):
    try:
        if (
            isinstance(value, list) and len(value) == 3
            and all(type(coordinate) in (float, int) and math.isfinite(coordinate) for coordinate in value)
        ):
            return [float(coordinate) for coordinate in value]
    except OverflowError:
        pass
    raise ConfigError("nodes.simulation.initial_pose must contain finite [x, y, yaw] in meters and radians")


def validate(config, *, strict_telemetry=True):
    if config.get("schema_version") != 2:
        raise ConfigError("Expected configuration schema_version 2. Run config import for a ROS 1 file.")
    hardware = mapping(config.get("hardware"), "hardware")
    if hardware.get("profile") not in ("v1", "v2", "simulation"):
        raise ConfigError("Select hardware.profile v1, v2 or simulation")
    if not isinstance(hardware.get("model"), str) or not hardware["model"].strip():
        raise ConfigError("hardware.model must name a mower model or CUSTOM")
    if not isinstance(hardware.get("commissioned", False), bool):
        raise ConfigError("hardware.commissioned must be a YAML boolean")
    gamepad_settings(config)
    from .recording import recording_settings

    recording_settings(config)
    if strict_telemetry:
        level = mapping(config.get("telemetry", {}), "telemetry").get("level", "NONE")
        if level not in ("NONE", "LOW", "FULL"):
            raise ConfigError("telemetry.level must be NONE, LOW or FULL. Sharing is disabled.")
    mapping(config.get("parameters", {}), "parameters")
    overrides = mapping(config.get("nodes", {}), "nodes")
    for node, params in overrides.items():
        mapping(params, node)
    simulation = overrides.get("simulation", {})
    if "initial_pose" in simulation:
        if hardware["profile"] != "simulation":
            raise ConfigError("nodes.simulation.initial_pose requires the simulation hardware profile")
        validated_initial_pose(simulation["initial_pose"])
    return config


def write_config(path, config, expected=None):
    """Create, repeat an identical import, or replace a known on-disk revision."""
    validate(config)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    body = yaml.safe_dump(config, sort_keys=False, allow_unicode=True).encode()
    with path.with_name("." + path.name + ".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        current = path.read_bytes() if path.exists() else None
        if current == body:
            return hashlib.sha256(body).hexdigest()
        if current is not None and hashlib.sha256(current).hexdigest() != expected:
            raise ConfigError(
                "Settings changed or already exist. Read the current revision before replacing them."
            )
        if expected is not None and current is None:
            raise ConfigError("The settings to replace no longer exist.")
        atomic_write(path, body)
    return hashlib.sha256(body).hexdigest()


def literal_environment(path):
    env = {}
    for n, line in enumerate(Path(path).read_text().splitlines(), 1):
        try:
            words = shlex.split(line, comments=True, posix=True)
        except ValueError:
            raise ConfigError(f"Unclosed quote at line {n} of the settings file") from None
        if words[:1] == ["export"]:
            words = words[1:]
        if not words:
            continue
        if len(words) != 1 or not re.fullmatch(r"[A-Za-z_][A-Za-z_0-9]*=.*", words[0]):
            raise ConfigError(
                f"Line {n} needs a resolved environment export; shell scripts are never executed"
            )
        key, value = words[0].split("=", 1)
        if any(c in value for c in ("$", "`", "\n")):
            raise ConfigError(
                f"{key} uses an expression. Supply its resolved value in an environment export."
            )
        env[key] = value
    return env


def _nested(path, value):
    for key in reversed(path.split("/")):
        value = {key: value}
    return value


def _env_overlay(env, launch_path):
    """Use the original parameter-to-environment mapping as the compatibility table."""
    result = {}
    group = ET.parse(launch_path).getroot().find("./group[@if]")
    if group is None:
        raise ConfigError("The installed legacy parameter mapping is missing")
    for param in group.iter("param"):
        path = param.get("name")
        # These are the only conditional parameter families in the pinned
        # legacy launch. Read literal values without evaluating shell or XML code.
        if (
            path in ("ll/services/gps/tcp_host", "ll/services/gps/tcp_port")
            and env.get("OM_GPS_DEVICE_TYPE", "serial") != "tcp"
        ):
            continue
        relative = env.get("OM_USE_RELATIVE_POSITION", "false").lower() == "true"
        if path.startswith("ll/services/gps/datum_") and relative:
            continue
        if path == "ll/services/gps/mode":
            result = merge(result, _nested(path, "relative" if relative else "absolute"))
            continue
        match = re.fullmatch(r"\$\((?:opt)?env (\w+)(?: (.*))?\)", param.get("value", ""))
        if match:
            key, default = match.groups()
            value = env.get(key, default)
        else:
            value = param.get("value", "")
            if "$" in value:
                continue
        if value is None or value == "":
            continue
        if (
            path.endswith(("password", "username", "mountpoint", "tcp_host", "hostname", "serial_port"))
            or param.get("type") == "string"
        ):
            parsed = value
        elif value.lower() in ("true", "false"):
            parsed = value.lower() == "true"
        elif re.fullmatch(r"[-+]?\d+", value):
            parsed = int(value)
        elif re.fullmatch(r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?", value):
            parsed = float(value)
        else:
            parsed = value
        result = merge(result, _nested(path, parsed))
    empty = env.get("OM_BATTERY_EMPTY_VOLTAGE")
    critical = env.get("OM_BATTERY_CRITICAL_VOLTAGE") or empty
    if critical:
        result = merge(result, _nested("ll/services/power/battery_critical_voltage", float(critical)))
    return result


def import_legacy(directory, model, profile, esc, stock, shell=None):
    directory, stock = Path(directory), Path(stock)
    for value in (model, esc):
        if not re.fullmatch(r"[A-Za-z0-9_-]+", value):
            raise ConfigError("Invalid model or ESC profile name")
    if profile not in ("v1", "v2"):
        raise ConfigError("Legacy imports require the installed firmware generation, v1 or v2")
    params = {}
    model_dir = stock / "params" / "hardware_specific" / model
    env = literal_environment(shell) if shell else {}

    def add(path, prefix=None):
        nonlocal params
        overlay = read_yaml(path)
        params = merge(params, _nested(prefix, overlay) if prefix else overlay)

    if model == "CUSTOM" and not shell:
        add(directory / "custom_params.yaml")
    else:
        if shell or profile == "v1":
            add(stock / "params" / "openmower_defaults_v1.yaml")
            if model != "CUSTOM":
                add(model_dir / "comms_general_params.yaml", "ll")
                add(model_dir / f"comms_{esc}_params.yaml", "ll/services/diff_drive")
                add(model_dir / "comms_gps_params.yaml", "ll/services/gps")
            else:
                if env.get("OM_NO_COMMS", "").lower() != "true":
                    add(directory / "comms_params.yaml", "ll")
                add(directory / "gps_params.yaml", "ll/services/gps")
        if shell:
            params = merge(params, _env_overlay(env, stock / "_params.launch"))
        else:
            add(stock / "params" / "openmower_defaults_v2.yaml")
            add(model_dir / "params_v2.yaml")
            add(directory / "mower_params.yaml")

    gps = params.get("ll", {}).get("services", {}).get("gps", {})
    if profile == "v1" and (
        str(gps.get("mode", "")).lower() == "relative"
        or env.get("OM_USE_RELATIVE_POSITION", "").lower() == "true"
    ):
        raise ConfigError("V1 RELPOSNED was retired. Choose an absolute position source and import again.")
    config = {
        "schema_version": 2,
        "hardware": {"profile": profile, "model": model},
        "telemetry": {"level": "NONE"},
        "parameters": params,
        "nodes": {},
    }
    if env.get("OM_MOWER_GAMEPAD"):
        config["hardware"]["gamepad"] = {"enabled": True, "profile": env["OM_MOWER_GAMEPAD"]}
    planner = env.get("OM_PLANNER")
    if planner:
        config["legacy_planner"] = planner
        if planner != "slic3r":
            config["nodes"]["coverage"] = {"provider_action": "coverage/providers/legacy"}
            config["nodes"]["legacy_provider"] = {
                "legacy_service": "slic3r_coverage_planner/plan_path",
                "legacy_provider_name": planner,
            }
    if env:
        config["legacy_environment"] = env
    return validate(config)


def native_bridge_settings(config):
    validate(config, strict_telemetry=False)
    ll = config["parameters"].get("ll", {})
    services = ll.get("services", {})
    drive = services.get("diff_drive", {})
    gps = services.get("gps", {})
    result = {
        "board_port": ll.get("ll_serial_port"),
        "wheel_distance_m": drive.get("wheel_distance_m"),
        "wheel_ticks_per_m": drive.get("ticks_per_m"),
        "commissioned": config["hardware"].get("commissioned", False),
    }
    if gps.get("device_type") == "tcp":
        host = gps.get("tcp_host", "127.0.0.1")
        try:
            port = int(gps.get("tcp_port", 2102))
        except (ValueError, TypeError):
            raise ConfigError("The V1 GPS TCP port must be an integer") from None
        if not isinstance(host, str) or not re.fullmatch(r"[A-Za-z0-9._-]+", host) or not 1 <= port <= 65535:
            raise ConfigError("The V1 GPS needs a valid TCP host and port")
        result["gps_port"] = f"tcp://{host}:{port}"
    elif gps.get("serial_port"):
        result.update(
            gps_port=gps["serial_port"], gps_baudrate=gps.get("baud_rate", gps.get("baudrate", 921600))
        )
    for label, src in (("left", "left_xesc"), ("right", "right_xesc"), ("blade", "mower_xesc")):
        esc = drive.get(src, {})
        kind = esc.get("xesc_type", "xesc_mini")
        keys = {"serial_port", "xesc_type", "max_duty", "reverse", "motor_pole_pairs", "has_motor_temp"}
        if kind in ("xesc_2040", "xesc_yfr4"):
            keys.update(("motor_current_limit", "min_pcb_temp", "max_pcb_temp"))
        if kind == "xesc_2040":
            keys.update(("acceleration", "min_motor_temp", "max_motor_temp"))
            keys.update(f"hall_table_{i}" for i in range(8))
        for key in sorted(keys & esc.keys()):
            native_key = {"serial_port": "port", "xesc_type": "type"}.get(key, key)
            result[label + "." + native_key] = esc[key]
    sound, power = services.get("sound", {}), services.get("power", {})
    logic = config["parameters"].get("mower_logic", {})
    sources = (
        (
            sound,
            {
                "dfp_is_5v": "board.dfp_is_5v",
                "background_sounds": "board.background_sounds",
                "language": "board.language",
                "volume": "board.volume",
            },
        ),
        (
            power,
            {
                "battery_empty_voltage": "board.v_battery_empty",
                "battery_full_voltage": "board.v_battery_full",
                "battery_critical_voltage": "battery_low_voltage",
                "battery_critical_high_voltage": "board.v_battery_cutoff",
                "charge_critical_high_voltage": "board.v_charge_cutoff",
                "charge_critical_high_current": "board.i_charge_cutoff",
            },
        ),
        (
            logic,
            {
                "ignore_charging_current": "board.ignore_charging_current",
                "cu_rain_threshold": "board.rain_threshold",
                "emergency_lift_period": "board.lift_period",
                "emergency_tilt_period": "board.tilt_period",
                "shutdown_esc_max_pitch": "board.shutdown_esc_max_pitch",
                "emergency_input_config": "board.hall_inputs",
            },
        ),
    )
    for source, names in sources:
        for key, native_key in names.items():
            val = source.get(key)
            if val is not None and val != "" and not (isinstance(val, (float, int)) and val < 0):
                result[native_key] = val
    result.update(config["hardware"].get("bridge", {}))
    result["commissioned"] = config["hardware"].get("commissioned", False)
    result["enable_blade"] = logic.get("enable_mower", False)
    if not isinstance(result["enable_blade"], bool):
        raise ConfigError("mower_logic.enable_mower must be a YAML boolean")
    for k in ("board_port", "wheel_distance_m", "wheel_ticks_per_m", "left.port", "right.port"):
        if result.get(k) in (None, ""):
            raise ConfigError(f"V1 bridge setting {k} is missing")
    for k in ("wheel_distance_m", "wheel_ticks_per_m"):
        if not isinstance(result[k], (int, float)) or not math.isfinite(result[k]) or result[k] <= 0:
            raise ConfigError(f"V1 bridge setting {k} must be positive")
    lines = []
    for key, value in result.items():
        if (
            not re.fullmatch(r"[A-Za-z0-9_.]+", key)
            or isinstance(value, (dict, list))
            or any(c in str(value) for c in "\n\r\x00")
        ):
            raise ConfigError("Invalid value in native bridge configuration")
        text = str(value).lower() if isinstance(value, bool) else str(value)
        lines.append(f"{key}={text}")
    return "\n".join(lines) + "\n"
