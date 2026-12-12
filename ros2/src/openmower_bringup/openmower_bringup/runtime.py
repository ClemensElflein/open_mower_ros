"""Translate one validated installation revision into node-scoped parameters."""

import json
import math
import os
from ipaddress import IPv4Address
from pathlib import Path
import re

from .configuration import ConfigError, gamepad_settings, merge, read_yaml, validate
from .mission_legacy import mission_legacy_params


SIM_FOOTPRINT = [[-0.30, -0.22], [0.30, -0.22], [0.30, 0.22], [-0.30, 0.22]]
# The Gazebo chassis extends forward from the rear axle, which defines base_link.
GAZEBO_FOOTPRINT = [[-0.175, -0.22], [0.425, -0.22], [0.425, 0.22], [-0.175, 0.22]]


def _copy_params(source, specification):
    result = {}
    for key, name, kind in specification:
        if key not in source:
            continue
        x = source[key]
        if kind is bool and not isinstance(x, bool):
            raise ConfigError(f"{key} must be a YAML boolean")
        if kind in (float, int) and (
            isinstance(x, bool) or not isinstance(x, (float, int)) or not math.isfinite(x)
        ):
            raise ConfigError(f"{key} must be a finite number")
        result[name] = kind(x)
    return result


def sensor_limits(settings, comms, power, drive):
    """Use configured limits rather than guesses for optional ESC and power channels."""
    legacy_comms = settings.get("mower_comms", {})
    left, right, blade = (merge(legacy_comms.get(key, {}), drive.get(key, {}))
                          for key in ("left_xesc", "right_xesc", "mower_xesc"))
    limits = {
        "om_v_battery": dict(min_value=comms.get("battery_empty_voltage"),
                             max_value=comms.get("battery_full_voltage"),
                             lower_critical_value=comms.get("battery_critical_low_voltage"),
                             upper_critical_value=comms.get("battery_critical_high_voltage")),
        "om_v_charge": dict(upper_critical_value=power.get("charge_critical_high_voltage")),
        "om_charge_current": dict(upper_critical_value=power.get("charge_critical_high_current")),
        "om_left_esc_temp": dict(max_value=left.get("max_pcb_temp")),
        "om_right_esc_temp": dict(max_value=right.get("max_pcb_temp")),
        "om_mow_esc_temp": dict(max_value=blade.get("max_pcb_temp")),
        "om_mow_motor_current": dict(upper_critical_value=blade.get("motor_current_limit")),
        "om_mow_motor_rpm": dict(min_value=blade.get("min_motor_rpm", 2800),
                                 max_value=blade.get("max_motor_rpm", 3800),
                                 lower_critical_value=blade.get("min_motor_rpm_critical", 2300)),
        "om_mow_motor_temp": dict(min_value=comms.get("motor_cold_temperature"),
                                  max_value=comms.get("motor_hot_temperature")),
    }
    return json.dumps({sensor: {key: value for key, value in spec.items()
                               if type(value) in (float, int) and math.isfinite(value) and value > 0}
                       for sensor, spec in limits.items()})


def runtime(config, data_dir, *, plant_backend="fast"):
    validate(config, strict_telemetry=False)
    data = Path(data_dir).absolute()
    hardware = config["hardware"]
    settings = config.get("parameters", {})
    profile = hardware["profile"]
    simulated = profile == "simulation"
    commissioned = hardware.get("commissioned", False)
    overrides = config.get("nodes", {})
    ll = settings.get("ll", {})
    svc = ll.get("services", {})
    gnss, power, drive = (svc.get(k, {}) for k in ("gps", "power", "diff_drive"))
    logic = settings.get("mower_logic", {})
    cut_enabled = logic.get("enable_mower", False)
    if not isinstance(cut_enabled, bool):
        raise ConfigError("mower_logic.enable_mower must be a boolean")
    simulation_footprint = GAZEBO_FOOTPRINT if plant_backend == "gazebo" else SIM_FOOTPRINT
    footprint = hardware.get("footprint", simulation_footprint if simulated else None)
    if footprint is None and commissioned:
        raise ConfigError("Measure hardware.footprint before commissioning drive")
    if footprint is not None:
        if not (
            isinstance(footprint, list)
            and len(footprint) >= 3
            and all(
                isinstance(p, list)
                and len(p) == 2
                and all(type(v) in (float, int) and math.isfinite(v) for v in p)
                for p in footprint
            )
        ):
            raise ConfigError("hardware.footprint needs at least three finite [x, y] points in meters")
        from shapely.geometry import Point, Polygon

        polygon = Polygon(footprint)
        if not polygon.is_valid or polygon.area <= 0 or not polygon.covers(Point(0, 0)):
            raise ConfigError("hardware.footprint must be a valid polygon around base_link")
    radius = max((math.hypot(*p) for p in footprint), default=0.0) if footprint else 0.0
    mode = logic.get("automatic_mode", 0)
    if type(mode) is not int or mode not in (0, 1, 2):
        raise ConfigError("automatic_mode must be 0 (manual), 1 (semiautomatic), or 2 (automatic)")
    # This path belongs to the installation. Restoring configuration and job
    # data must never roll back a physical emergency acknowledgement.
    safety = (
        data / "run"
        if simulated
        else Path(os.environ.get("OPENMOWER_SAFETY_DIR", "/var/lib/openmower/safety")).resolve()
    )
    if not simulated and (safety.is_relative_to(data.resolve()) or data.resolve().is_relative_to(safety)):
        raise ConfigError("Keep the physical emergency store outside the restorable data directory")
    comms = {
        "profile": "v2" if simulated else profile,
        "commissioned": commissioned,
        "enable_blade": cut_enabled,
        "emergency_latch_file": str(safety / "hardware-emergency"),
        "enable_gps": bool(gnss) or simulated,
        "gps_absolute": profile == "v1" or gnss.get("absolute_coords", True),
        "gps_datum_set": "datum_lat" in gnss and "datum_long" in gnss,
        "blade_reversible": False,
        "dock_contact_voltage": 5.0,
        "motor_hot_temperature": 70.0,
        "motor_cold_temperature": 40.0,
    }
    comms.update(_copy_params(
        gnss,
        [("datum_lat", "gps_datum_lat", float), ("datum_long", "gps_datum_lon", float),
         ("datum_height", "gps_datum_height", float)],
    ))
    comms.update(_copy_params(logic, [("randomize_mow_motor_direction", "blade_reversible", bool)]))
    if "bind_ip" in ll:
        comms["bind_ip"] = ll["bind_ip"]
    if profile == "v2":
        if ll.get("board"):
            comms["firmware_variant"] = ll["board"]
        elif hardware["model"] in ("Sabo", "xBot"):
            # These unified boards self-identify even without a Robot Firmware register.
            comms["firmware_variant"] = hardware["model"]
        if hardware.get("peer_ip") or ll.get("peer_ip"):
            comms["peer_ip"] = hardware.get("peer_ip") or ll["peer_ip"]
    if profile == "v1":
        comms["bind_ip"] = hardware.get("bridge", {}).get("client_ip", "127.0.0.1")
        comms["peer_ip"] = hardware.get("bridge", {}).get("bind_ip", "127.0.0.1")
    comms.update(
        _copy_params(
            drive,
            [("wheel_distance_m", "wheel_distance_m", float), ("ticks_per_m", "wheel_ticks_per_m", float)],
        )
    )
    comms.update(
        _copy_params(
            power,
            [
                ("battery_empty_voltage", "battery_low_voltage", float),
                ("battery_empty_voltage", "battery_empty_voltage", float),
                ("battery_full_voltage", "battery_full_voltage", float),
            ],
        )
    )
    optional_currents = ("charge_current", "charge_voltage", "charge_termination_current",
                         "charge_precharge_current", "system_current")
    comms.update({
        key: value for key, value in _copy_params(power, [(key, key, float) for key in optional_currents]).items()
        if value > 0
    })
    recharge = power.get("charge_re_charge_voltage", -1)
    if type(recharge) is not int or recharge not in (-1, 0, 1, 2, 3):
        raise ConfigError("power.charge_re_charge_voltage must be -1 or an integer from 0 to 3")
    comms.update(_copy_params(power, [
        ("charge_re_charge_voltage", "charge_re_charge_voltage", int), ("log_debug", "power_log_debug", bool)
    ]))
    comms.update(
        _copy_params(
            logic, [(key, key, float) for key in ("motor_hot_temperature", "motor_cold_temperature")]
        )
    )
    comms["motor_temperature_required"] = drive.get("mower_xesc", {}).get("has_motor_temp", True)
    comms["motor_temperature_available"] = comms["motor_temperature_required"]
    if power.get("battery_critical_voltage", -1) > 0:
        comms["battery_critical_low_voltage"] = float(power["battery_critical_voltage"])
    if power.get("battery_critical_high_voltage", -1) > 0:
        comms["battery_critical_high_voltage"] = float(power["battery_critical_high_voltage"])
    if "axis_config" in svc.get("imu", {}):
        axes = re.findall(r"([+-])([XYZ])", svc["imu"]["axis_config"])
        if len(axes) != 3 or len({axis for _, axis in axes}) != 3:
            raise ConfigError("The IMU axis configuration must specify X, Y and Z once each")
        comms["imu_axis_remap"] = [
            (1 if sign == "+" else -1) * ("XYZ".index(axis) + 1) for sign, axis in axes
        ]
    gps_rate = gnss.get("baud_rate", gnss.get("baudrate"))
    if gps_rate is not None:
        comms["gps_baudrate"] = int(gps_rate)
    if "protocol" in gnss:
        protocol = str(gnss["protocol"]).strip().upper()
        if protocol not in ("NMEA", "UBX"):
            raise ConfigError("parameters.ll.services.gps.protocol must be UBX or NMEA")
        comms["gps_nmea"] = protocol == "NMEA"
    if "port_index" in gnss:
        comms["gps_uart"] = int(gnss["port_index"])
    mission = {
        "mode": ("manual", "semi_auto", "auto")[mode],
        "enable_mower": cut_enabled,
        "checkpoint_path": str(data / "mission.checkpoint"),
    }
    mission.update(
        _copy_params(
            logic,
            [
                ("tool_width", "cut_width", float),
                ("mower_spinup_rpm", "blade_confirmed_rpm", float),
                ("tool_width", "mowing_distance", float),
                ("mower_spinup_timeout", "blade_spinup_seconds", float),
                ("docking_retry_count", "dock_retry_limit", int),
                ("docking_approach_distance", "dock_approach_distance", float),
                ("outline_count", "outline_count", int),
                ("outline_overlap_count", "outline_overlap_count", int),
                ("outline_offset", "outline_offset", float),
                ("perimeter_signal", "perimeter_signal", int),
                ("perimeter_undock", "perimeter_undock", bool),
                ("mow_angle_offset", "mow_angle_degrees", float),
                ("mow_angle_increment", "mow_angle_increment_degrees", float),
                ("rain_check_seconds", "rain_debounce_seconds", float),
            ],
        )
    )
    if "rain_delay_minutes" in logic:
        mission["rain_delay_seconds"] = 60.0 * logic["rain_delay_minutes"]
    mission.update(mission_legacy_params(logic))
    if (
        "perimeter_undock" not in logic
        and logic.get("perimeter_signal")
        and logic.get("undock_distance", 0) > 1.0
    ):
        mission["perimeter_undock"] = True
    positioning = settings.get("xbot_positioning", {})
    localization = _copy_params(
        positioning,
        [
            (key, key, float)
            for key in ("antenna_offset_x", "antenna_offset_y", "max_gps_accuracy", "gyro_offset")
        ],
    )
    localization.update(
        _copy_params(gnss, [("datum_lat", "datum_lat", float), ("datum_long", "datum_long", float)])
    )
    localization.update(datum_set=comms["gps_datum_set"], local_cartesian=not comms["gps_absolute"])
    monitoring = settings.get("xbot_monitoring", {})
    gateway = _copy_params(
        monitoring,
        [
            ("external_mqtt_enable", "external_mqtt_enabled", bool),
            ("external_mqtt_hostname", "external_mqtt_host", str),
            ("external_mqtt_port", "external_mqtt_port", int),
            ("external_mqtt_username", "external_mqtt_username", str),
            ("external_mqtt_password", "external_mqtt_password", str),
            ("external_mqtt_topic_prefix", "external_mqtt_topic_prefix", str),
            ("software_version", "version", str),
        ],
    )
    gateway.update(_copy_params(gnss, [(k, k, float) for k in ("datum_lat", "datum_long", "datum_height")]))
    if "sensor_ids" in settings:
        sensor_ids = settings["sensor_ids"]
        if isinstance(sensor_ids, list) and all(isinstance(s, str) for s in sensor_ids):
            sensor_ids = ",".join(sensor_ids)
        if not isinstance(sensor_ids, str):
            raise ConfigError("sensor_ids must be a comma-separated string or a list of sensor names")
        gateway["heatmap_sensor_ids"] = sensor_ids
    gateway.update(history_path=str(data / "gateway.sqlite3"), datum_set=localization["datum_set"])
    result = merge(
        {
            "mower_comms": comms,
            "mission": mission,
            "localization": localization,
            "map": {"path": str(data / "map.json")},
            "coverage": {},
            "ntrip": settings.get("ntrip_client", {}),
            "gateway": gateway,
            "navigation": {},
            "simulation": {},
            "legacy_provider": {},
            "perimeter": _copy_params(logic, [("docking_distance", "dock_follow_distance", float)]),
        },
        overrides,
    )
    # Hardware identity, persistent state and actuator authorization are single-owner values.
    result["mower_comms"].update(
        profile=comms["profile"],
        commissioned=commissioned,
        enable_blade=cut_enabled,
        emergency_latch_file=comms["emergency_latch_file"],
    )
    if "max_gps_accuracy" in result["localization"]:
        result["mower_comms"]["max_gps_accuracy"] = result["localization"]["max_gps_accuracy"]
    result["mission"].update(enable_mower=cut_enabled, checkpoint_path=mission["checkpoint_path"])
    result["gateway"]["simulation_enabled"] = simulated
    result["gateway"].setdefault("sensor_limits_json", sensor_limits(settings, result["mower_comms"], power, drive))
    if footprint:
        result["navigation"]["footprint"] = json.dumps(footprint)
        result["mission"]["clearance_radius"] = max(
            radius, float(result["mission"].get("clearance_radius", 0))
        )
        result["coverage"]["minimum_clearance_radius"] = result["mission"]["clearance_radius"]
        result["coverage"]["minimum_tracking_margin"] = max(
            float(result["mission"].get("tracking_corridor", 0.13)),
            float(result["mission"].get("endpoint_tolerance", 0.12)),
        )
    if simulated:
        result["mower_comms"].update(bind_ip="127.0.0.1", peer_ip="127.0.0.1")
        simulation = result["simulation"]
        simulation["bind_ip"] = "127.0.0.1"
        if "initial_pose" in simulation:
            simulation["initial_pose"] = [float(value) for value in simulation["initial_pose"]]
        firmware = hardware.get("simulation_firmware", "v2")
        if firmware == "v1":
            from .v1_simulation import apply_v1_profile

            apply_v1_profile(result)
        elif firmware != "v2":
            raise ConfigError("simulation_firmware must be v1 or v2")
    if commissioned:
        if profile == "v2":
            try:
                address = IPv4Address(result["mower_comms"].get("peer_ip", ""))
                if address.is_loopback or address.is_multicast or address.is_unspecified:
                    raise ValueError()
            except ValueError:
                raise ConfigError(
                    "Set hardware.peer_ip to the xbot firmware address before commissioning V2"
                ) from None
        if not (
            0
            < result["mower_comms"]["motor_cold_temperature"]
            < result["mower_comms"]["motor_hot_temperature"]
            and result["mower_comms"]["dock_contact_voltage"] > 0
        ):
            raise ConfigError(
                "Commissioning needs positive dock-contact voltage and distinct cooling and overheat thresholds"
            )
        for key in ("linear_mps_per_duty", "angular_rps_per_duty", "wheel_distance_m", "wheel_ticks_per_m"):
            val = result["mower_comms"].get(key)
            if type(val) not in (int, float) or not math.isfinite(val) or val <= 0:
                raise ConfigError(f"Commissioning needs calibrated mower_comms.{key}")
        for limit, scale, default in [
            ("max_drive_speed", "linear_mps_per_duty", 0.75),
            ("max_turn_speed", "angular_rps_per_duty", 1.5),
        ]:
            result["mission"][limit] = min(
                float(result["mission"].get(limit, default)), float(result["mower_comms"][scale])
            )
    pad = gamepad_settings(config)
    result["gamepad"] = pad
    result["teleop"] = {
        "gamepad_profile": pad["profile"] if pad["enabled"] else "",
        "gamepad_device": pad["device"],
        "max_drive_speed": float(result["mission"].get("max_drive_speed", 0.75)),
        "max_turn_speed": float(result["mission"].get("max_turn_speed", 1.5)),
    }
    result["gateway"]["position_accuracy_limit"] = float(result["mission"].get("max_position_accuracy", 0.2))
    for key in ("max_drive_speed", "max_turn_speed"):
        result["gateway"][key] = result["teleop"][key]
    return result
