"""Map legacy maneuver and rain policy parameters into the ROS 2 mission."""

import math

from .configuration import ConfigError


def mission_legacy_params(logic):
    mission = {}
    numeric = {
        "docking_distance": ("dock_contact_search_distance", 0.0, 100.0),
        "undock_distance": ("undock_distance", 0.0, 100.0),
        "undock_angled_distance": ("undock_angled_distance", 0.0, 100.0),
        "undock_angle": ("undock_angle_degrees", -90.0, 90.0),
        "docking_waiting_time": ("docking_waiting_time", 0.0, 60.0),
        "undocking_waiting_time": ("undocking_waiting_time", 0.0, 60.0),
        "gps_wait_time": ("gps_wait_time", 0.0, 60.0),
        "gps_timeout": ("gps_timeout", 0.0, 60.0),
        "max_position_accuracy": ("max_position_accuracy", 0.01, 1.0),
        "docking_extra_time": ("docking_extra_time", 0.0, 1.0),
    }
    for source, (target, minimum, maximum) in numeric.items():
        if source not in logic:
            continue
        value = logic[source]
        if type(value) not in (int, float) or not math.isfinite(value) or not minimum <= value <= maximum:
            raise ConfigError(f"mower_logic.{source} must be a number in [{minimum}, {maximum}]")
        mission[target] = float(value)
    for name in ("undock_fixed_angle", "undock_use_curve", "docking_redock", "mow_angle_offset_is_absolute",
                 "manual_pause_mowing", "randomize_mow_motor_direction", "add_fake_obstacle"):
        if name in logic:
            if type(logic[name]) is not bool:
                raise ConfigError(f"mower_logic.{name} must be a boolean")
            mission[name] = logic[name]
    if "max_first_point_attempts" in logic:
        value = logic["max_first_point_attempts"]
        if type(value) is not int or not 1 <= value <= 10:
            raise ConfigError("mower_logic.max_first_point_attempts must be an integer in [1, 10]")
        mission["max_first_point_attempts"] = value
    if "rain_mode" in logic:
        value = logic["rain_mode"]
        if type(value) is not int or value not in range(4):
            raise ConfigError("mower_logic.rain_mode must be 0, 1, 2, or 3")
        mission["rain_mode"] = value
    return mission
