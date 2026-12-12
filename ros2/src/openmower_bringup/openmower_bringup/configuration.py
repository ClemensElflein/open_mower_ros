"""Private, versioned mower settings."""

import copy
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import tempfile

import yaml


#: Gamepad profile names accepted by the hardware configuration and teleop node.
GAMEPAD_PROFILES = ("xbox360", "ps3", "shield", "steam_stick", "steam_touch", "switch_pro")


class ConfigError(ValueError):
    """An operator-correctable error. Messages must not contain secret values."""


def mapping(value, name):
    """Require a dictionary with string keys and identify the offending section by name."""
    if not isinstance(value, dict) or not all(isinstance(k, str) for k in value):
        raise ConfigError(f"{name} must be a mapping with text keys")
    return value


class UniqueKeys(yaml.SafeLoader):
    """Restrict configuration mappings without changing the process-wide YAML loader."""
    pass


def _construct_map(loader, node):
    """Reject duplicate or non-text keys at their source line before building the mapping."""
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node)
        if not isinstance(key, str) or key in result:
            raise ConfigError(f"Invalid or duplicate key at YAML line {key_node.start_mark.line + 1}")
        result[key] = loader.construct_object(value_node)
    return result


UniqueKeys.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _construct_map)


def read_yaml(path):
    """Load a settings mapping, reporting syntax errors without exposing file contents."""
    try:
        data = yaml.load(Path(path).read_text(), Loader=UniqueKeys)
    except yaml.YAMLError as exc:
        mark = getattr(exc, "problem_mark", None)
        line = f" at line {mark.line + 1}" if mark else ""
        raise ConfigError(f"Invalid YAML in {Path(path).name}{line}") from None
    return mapping({} if data is None else data, Path(path).name)


def merge(base, overlay):
    """Return a deep copy with nested dictionaries merged and other values replaced."""
    result = copy.deepcopy(base)
    for k, v in overlay.items():
        if isinstance(v, dict) and isinstance(result.get(k), dict):
            result[k] = merge(result[k], v)
        else:
            result[k] = copy.deepcopy(v)
    return result


def fsync_directory(path):
    """Flush directory entry changes after publishing a file or directory."""
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def atomic_write(path, data):
    """Replace a file with private, fully written bytes and sync its parent directory."""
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


def gamepad_settings(config):
    """Validate joystick settings and enable an explicitly supplied section by default."""
    hardware = config["hardware"]
    settings = mapping(hardware.get("gamepad", {}), "hardware.gamepad")
    enabled = settings.get("enabled", "gamepad" in hardware)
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
    """Return finite simulation coordinates [x, y, yaw] in metres and radians as floats."""
    try:
        if (
            isinstance(value, list) and len(value) == 3
            and all(type(coordinate) in (float, int) and math.isfinite(coordinate) for coordinate in value)
        ):
            return [float(coordinate) for coordinate in value]
    except OverflowError:
        pass
    raise ConfigError("nodes.simulation.initial_pose must contain finite [x, y, yaw] in meters and radians")


def v1_motor_temperature(config):
    """Use one measured blade temperature capability across the two processes."""
    hardware = config["hardware"]
    bridge = mapping(hardware.get("bridge", {}), "hardware.bridge")
    drive = config.get("firmware", {}).get("services", {}).get("diff_drive", {})
    esc = mapping(drive.get("mower_xesc", {}), "firmware.services.diff_drive.mower_xesc")
    values = [settings[key] for settings, key in
              ((bridge, "blade.has_motor_temp"), (esc, "has_motor_temp")) if key in settings]
    if not values and hardware.get("enable_blade"):
        raise ConfigError("Set hardware.bridge blade.has_motor_temp for the installed V1 blade ESC before enabling mowing")
    if any(type(value) is not bool for value in values) or len(set(values)) > 1:
        raise ConfigError("V1 blade.has_motor_temp must be a consistent YAML boolean")
    return values[0] if values else True


def validate(config, *, strict_telemetry=True):
    """Return the checked configuration or raise ConfigError for invalid settings."""
    if type(config.get("schema_version")) is not int or config["schema_version"] != 3:
        raise ConfigError("Expected configuration schema_version 3. Start with mower_config init and review the new settings.")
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
    if "parameters" in config:
        raise ConfigError("Unsupported parameters section. Use firmware for board settings and nodes.mission for behavior.")
    firmware = mapping(config.get("firmware", {}), "firmware")
    for service, values in mapping(firmware.get("services", {}), "firmware.services").items():
        mapping(values, f"firmware.services.{service}")
    if not isinstance(hardware.get("enable_blade", False), bool):
        raise ConfigError("hardware.enable_blade must be a YAML boolean")
    if hardware["profile"] == "v1":
        v1_motor_temperature(config)
    overrides = mapping(config.get("nodes", {}), "nodes")
    for node, params in overrides.items():
        mapping(params, node)
    simulation = overrides.get("simulation", {})
    if "initial_pose" in simulation:
        if hardware["profile"] != "simulation":
            raise ConfigError("nodes.simulation.initial_pose requires the simulation hardware profile")
        validated_initial_pose(simulation["initial_pose"])
    return config


def input_configuration(config, source):
    """Resolve and check V2 input definitions before starting any nodes."""
    hardware = config["hardware"]
    if hardware["profile"] != "v2":
        return None
    comms = config.get("nodes", {}).get("mower_comms", {})
    enabled = comms.get("enable_input", True)
    if type(enabled) is not bool:
        raise ConfigError("nodes.mower_comms.enable_input must be a YAML boolean")
    if not enabled:
        return None
    profile = hardware.get("input_profile", "")
    custom = comms.get("input_config_file", "")
    if not isinstance(profile, str) or not isinstance(custom, str):
        raise ConfigError("hardware.input_profile and nodes.mower_comms.input_config_file must be text")
    if profile and custom:
        raise ConfigError("Select either hardware.input_profile or nodes.mower_comms.input_config_file")
    if profile:
        from ament_index_python.packages import get_package_share_directory

        stock = Path(get_package_share_directory("openmower_bringup")) / "config/inputs"
        profiles = {path.stem: path for path in stock.glob("*.json")}
        if profile not in profiles:
            raise ConfigError("Choose hardware.input_profile from " + ", ".join(sorted(profiles)))
        path = profiles[profile]
    elif custom:
        path = Path(source).resolve().parent / Path(custom).expanduser()
    elif hardware.get("commissioned"):
        raise ConfigError("Verify the V2 button and stop inputs. Set hardware.input_profile or nodes.mower_comms.input_config_file.")
    else:
        return None
    try:
        drivers = json.loads(path.read_text())
    except (OSError, ValueError):
        raise ConfigError(f"Cannot read V2 input definitions. Check permissions and JSON in {path.name}.") from None
    if not isinstance(drivers, dict) or not all(isinstance(group, list) for group in drivers.values()):
        raise ConfigError("V2 input definitions need one array per driver")
    entries = [item for group in drivers.values() for item in group]
    if not 1 <= len(entries) <= 64:
        raise ConfigError("V2 input definitions need 1 to 64 inputs")
    for item in entries:
        actions = mapping(mapping(item, "V2 input").get("actions", {}), "V2 input actions")
        if not all(isinstance(action, str) and action for action in actions.values()):
            raise ConfigError("V2 input actions must name mission commands")
    return str(path)


def write_config(path, config, expected=None):
    """Create settings, repeat an identical write, or replace a known on-disk revision."""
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


def native_bridge_settings(config):
    """Render validated firmware and hardware settings as V1 bridge key=value lines."""
    validate(config, strict_telemetry=False)
    services = config.get("firmware", {}).get("services", {})
    drive = services.get("diff_drive", {})
    gps = services.get("gps", {})
    result = {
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
            gps_port=gps["serial_port"], gps_baudrate=gps.get("baud_rate", 921600)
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
    )
    for source, names in sources:
        for key, native_key in names.items():
            val = source.get(key)
            if val is not None and val != "" and not (isinstance(val, (float, int)) and val < 0):
                result[native_key] = val
    result.update(config["hardware"].get("bridge", {}))
    result["commissioned"] = config["hardware"].get("commissioned", False)
    result["enable_blade"] = config["hardware"].get("enable_blade", False)
    result["blade.has_motor_temp"] = v1_motor_temperature(config)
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
