from pathlib import Path
import hashlib
import json
import zipfile

import pytest

from openmower_bringup.backup import backup, restore
from openmower_bringup.cli import main
from openmower_bringup.configuration import (
    ConfigError,
    input_configuration,
    native_bridge_settings,
    read_yaml,
    validate,
    write_config,
)
from openmower_bringup.runtime import runtime

#: Bringup package root, independent of the test working directory.
PACKAGE = Path(__file__).resolve().parents[1]
#: Directory of installation templates used by the configuration CLI.
CONFIG = PACKAGE / "config"


@pytest.mark.parametrize("profile", ["v1", "v2"])
def test_init_uses_uncommissioned_installation_template(tmp_path, monkeypatch, profile):
    """Check private file permissions and prevent replacement of an existing installation."""
    import sys
    from types import SimpleNamespace

    monkeypatch.setitem(sys.modules, "ament_index_python.packages", SimpleNamespace(
        get_package_share_directory=lambda package: str(PACKAGE)
    ))
    dst = tmp_path / "config/mower_params.yaml"
    arguments = ["init", str(dst), "--hardware", profile, "--model", "MyMower"]
    assert main(arguments) == 0
    assert main(arguments) == 0
    assert main(["check", str(dst)]) == 0
    config = validate(read_yaml(dst))
    assert config["hardware"]["profile"] == profile
    assert config["hardware"]["model"] == "MyMower"
    values = runtime(config, tmp_path / "data")
    assert not values["mower_comms"]["commissioned"]
    assert not values["mower_comms"]["enable_blade"]
    assert not values["mission"]["enable_mower"]
    assert not values["gateway"]["simulation_enabled"]
    assert values["gateway"]["mqtt_host"] == "127.0.0.1"
    assert values["gateway"]["mqtt_port"] == 1883
    assert config["telemetry"]["level"] == "NONE"
    assert dst.stat().st_mode & 0o077 == 0
    assert main([*arguments[:-1], "DifferentMower"]) == 2


@pytest.mark.parametrize("profile", ["v1", "v2"])
def test_hardware_uses_host_broker(profile, tmp_path):
    """Verify that each hardware profile forwards the host broker address and port."""
    cfg = read_yaml(CONFIG / f"hardware-{profile}.yaml")
    cfg["nodes"]["gateway"].update(mqtt_host="host-broker", mqtt_port=1884)
    gateway = runtime(cfg, tmp_path)["gateway"]
    assert (gateway["mqtt_host"], gateway["mqtt_port"]) == ("host-broker", 1884)


def test_config_revision_compare_and_swap(tmp_path):
    """Reject stale revisions and return the digest of the bytes written."""
    cfg = read_yaml(CONFIG / "hardware-v2.yaml")
    dst = tmp_path / "config/mower_params.yaml"
    old_hash = write_config(dst, cfg)
    assert old_hash == write_config(dst, cfg)
    cfg["nodes"]["mission"] = {"mode": "manual"}
    with pytest.raises(ConfigError):
        write_config(dst, cfg, "outdated")
    new_hash = write_config(dst, cfg, old_hash)
    assert new_hash == hashlib.sha256(dst.read_bytes()).hexdigest()


def test_v2_hardware_template_requires_measured_commissioning_values(tmp_path):
    """Require drive and power calibration before the V2 profile can run."""
    cfg = read_yaml(CONFIG / "hardware-v2.yaml")
    cfg["hardware"]["commissioned"] = True
    with pytest.raises(ConfigError, match=r"hardware\.footprint"):
        runtime(cfg, tmp_path / "data")

    cfg["hardware"].update(peer_ip="192.0.2.2",
                           footprint=[[-0.3, -0.2], [0.3, -0.2], [0.3, 0.2], [-0.3, 0.2]])
    ll = cfg["firmware"]
    ll.update(bind_ip="192.0.2.1", board="YardForce")
    ll["services"]["diff_drive"].update(wheel_distance_m=0.37, ticks_per_m=1600)
    with pytest.raises(ConfigError, match="linear_mps_per_duty"):
        runtime(cfg, tmp_path / "data")

    cfg["nodes"]["mower_comms"].update(linear_mps_per_duty=0.5, angular_rps_per_duty=1.2,
                                     input_config_file="input.json")
    effective = runtime(cfg, tmp_path / "data")
    comms = effective["mower_comms"]
    assert comms["commissioned"] and not comms["enable_blade"]
    assert (comms["bind_ip"], comms["peer_ip"], comms["firmware_variant"]) == (
        "192.0.2.1", "192.0.2.2", "YardForce"
    )
    assert (comms["wheel_distance_m"], comms["wheel_ticks_per_m"]) == (0.37, 1600.0)
    assert effective["mission"]["max_drive_speed"] == 0.5


def test_invalid_and_duplicate_config_rejected_without_leaking(tmp_path):
    """Reject duplicate keys and unsupported schemas without printing private values."""
    duplicate = tmp_path / "bad.yaml"
    duplicate.write_text("mqtt: SECRET\nmqtt: OTHER\n")
    with pytest.raises(ConfigError, match="duplicate") as error:
        read_yaml(duplicate)
    assert "SECRET" not in str(error.value)
    for version in (None, 1, 2, 3.0):
        with pytest.raises(ConfigError, match="schema_version 3"):
            validate({"schema_version": version})


def test_mission_holds_cannot_silently_disappear(tmp_path):
    """Preserve configured mission holds when building node parameters."""
    cfg = read_yaml(CONFIG / "hardware-v2.yaml")
    holds = {"manual_pause_mowing": True, "rain_mode": 3}
    cfg["parameters"] = {"mower_logic": holds}
    with pytest.raises(ConfigError, match="nodes.mission"):
        runtime(cfg, tmp_path)
    del cfg["parameters"]
    cfg["nodes"]["mission"] = holds
    assert runtime(cfg, tmp_path)["mission"].items() >= holds.items()


def test_v2_input_layouts_are_explicit_and_use_native_commands(tmp_path, monkeypatch):
    """Validate the selected panel layout and the commands in a custom profile."""
    import sys
    from types import SimpleNamespace

    monkeypatch.setitem(sys.modules, "ament_index_python.packages", SimpleNamespace(
        get_package_share_directory=lambda package: str(PACKAGE)
    ))
    cfg = read_yaml(CONFIG / "hardware-v2.yaml")
    cfg["hardware"]["commissioned"] = True
    source = tmp_path / "mower.yaml"
    with pytest.raises(ConfigError, match="input_profile"):
        input_configuration(cfg, source)
    for name in ("Sabo", "YardForce500", "YardForce500B_OEM", "YardForce500_OEM", "YardForceSA650", "YardForceSA_OEM"):
        cfg["hardware"]["input_profile"] = name
        path = Path(input_configuration(cfg, source))
        definitions = json.loads(path.read_text())
        entries = [entry for group in definitions.values() for entry in group]
        assert any("emergency" in entry for entry in entries)
        assert {cmd for entry in entries for cmd in entry.get("actions", {}).values()} <= {
            "StartMowing", "Pause", "Resume", "Dock", "SkipSegment", "SkipArea", "AcknowledgeEmergency"
        }
    cfg["hardware"]["input_profile"] = "../bad"
    with pytest.raises(ConfigError, match="Choose hardware.input_profile"):
        input_configuration(cfg, source)
    cfg["nodes"]["mower_comms"]["input_config_file"] = "custom.json"
    with pytest.raises(ConfigError, match="either"):
        input_configuration(cfg, source)
    cfg["hardware"]["input_profile"] = ""
    write_config(source, cfg)
    assert main(["check", str(source)]) == 2
    custom = tmp_path / "custom.json"
    custom.write_text('{"gpio":[{"line":"GPIO1"}]}')
    assert input_configuration(cfg, source) == str(custom)
    assert main(["check", str(source)]) == 0
    custom.write_text("{}")
    assert main(["check", str(source)]) == 2


def test_private_backup_restores_both_trees_without_replacing_live_data(tmp_path):
    """Check that restore uses a new destination and rejects unsafe archive entries."""
    config, data = tmp_path / "config", tmp_path / "data"
    config.mkdir()
    data.mkdir()
    (config / "mower_params.yaml").write_text("test: secret")
    (data / "map.json").write_text("{}")
    archive = tmp_path / "copy.zip"
    backup(config, data, archive)
    assert archive.stat().st_mode & 0o077 == 0
    restore(archive, tmp_path / "restored")
    assert (tmp_path / "restored/config/mower_params.yaml").read_text() == "test: secret"
    assert (tmp_path / "restored/data/map.json").read_text() == "{}"
    with pytest.raises(ConfigError):
        restore(archive, data)
    with zipfile.ZipFile(archive, "a") as z:
        z.writestr("../outside", "broken")
    with pytest.raises(ConfigError):
        restore(archive, tmp_path / "bad")
    assert not (tmp_path / "bad").exists()


def test_runtime_keeps_current_trip_and_privacy_through_restore(tmp_path, monkeypatch):
    """Keep the physical emergency latch and local consent rules across a restore."""
    cfg_dir = tmp_path / "config"
    data = tmp_path / "data"
    data.mkdir()
    cfg = read_yaml(CONFIG / "hardware-v2.yaml")
    cfg["firmware"]["services"]["power"] = {"charge_current": 2.5}
    cfg["nodes"]["mission"] = {"rain_mode": 3, "dock_contact_search_distance": 0.14, "cut_width": 0.33, "mowing_distance": 0.28}
    write_config(cfg_dir / "mower_params.yaml", cfg)

    safety = tmp_path / "system-safety"
    safety.mkdir()
    monkeypatch.setenv("OPENMOWER_SAFETY_DIR", str(safety))
    p = runtime(cfg, data)
    assert p["mission"]["cut_width"] == 0.33
    assert p["mission"]["mowing_distance"] == 0.28
    assert p["mission"]["rain_mode"] == 3
    assert p["mission"]["dock_contact_search_distance"] == 0.14
    assert p["mower_comms"]["charge_current"] == 2.5
    assert p["mower_comms"]["motor_cold_temperature"] < p["mower_comms"]["motor_hot_temperature"]
    archive = tmp_path / "before-trip.zip"
    backup(cfg_dir, data, archive)
    physical_latch = Path(p["mower_comms"]["emergency_latch_file"])
    physical_latch.touch()
    fresh = tmp_path / "after-restore"
    restore(archive, fresh)
    cfg = read_yaml(fresh / "config/mower_params.yaml")
    cfg["telemetry"] = ["unrecognized"]
    restored = runtime(cfg, fresh / "data")
    assert Path(restored["mower_comms"]["emergency_latch_file"]) == physical_latch
    assert physical_latch.exists()
    assert not restored["mower_comms"]["commissioned"]


def test_v1_bridge_renders_native_serial_and_gps_configuration(tmp_path):
    """Check the serial device and receiver endpoint passed to the V1 bridge."""
    cfg = read_yaml(CONFIG / "hardware-v1.yaml")
    services = cfg["firmware"]["services"]
    services["diff_drive"].update(wheel_distance_m=0.325, ticks_per_m=1600)
    services["gps"] = {"device_type": "tcp", "tcp_host": "receiver.local", "tcp_port": 2102}
    cfg["hardware"]["bridge"].update({
        "board_port": "/dev/board", "left.port": "/dev/left", "right.port": "/dev/right",
        "blade.port": "/dev/blade", "blade.has_motor_temp": True, "blade.motor_pole_pairs": 4,
    })
    path = tmp_path / "mower_params.yaml"
    output = tmp_path / "run/bridge.conf"
    write_config(path, cfg)
    assert main(["render-v1", str(path), str(output)]) == 0
    bridge = dict(line.split("=", 1) for line in output.read_text().splitlines())
    assert bridge["board_port"] == "/dev/board"
    assert bridge["gps_port"] == "tcp://receiver.local:2102"
    assert bridge["wheel_ticks_per_m"] == "1600"
    assert bridge["blade.has_motor_temp"] == "true"
    assert bridge["blade.motor_pole_pairs"] == "4"
    assert bridge["enable_blade"] == bridge["commissioned"] == "false"
    assert output.stat().st_mode & 0o077 == 0
    services["gps"]["tcp_port"] = -1
    with pytest.raises(ConfigError, match="valid TCP host and port"):
        native_bridge_settings(cfg)


def test_native_gamepad_selection(tmp_path):
    """Restrict the joystick device to the supported input paths."""
    cfg = read_yaml(CONFIG / "hardware-v2.yaml")
    assert runtime(cfg, tmp_path / "data")["teleop"]["gamepad_profile"] == ""
    cfg["hardware"]["gamepad"] = {"profile": "steam_touch", "device": "/dev/input/js1"}
    assert runtime(cfg, tmp_path / "data")["teleop"]["gamepad_profile"] == "steam_touch"
    cfg["hardware"]["gamepad"]["enabled"] = False
    assert runtime(cfg, tmp_path / "data")["teleop"]["gamepad_profile"] == ""
    cfg["hardware"]["gamepad"]["device"] = "/dev/input/../../other"
    with pytest.raises(ConfigError, match="joystick path"):
        runtime(cfg, tmp_path / "data")


@pytest.mark.parametrize(("protocol", "nmea"), [("UBX", False), ("nmea", True), ("invalid", None)])
def test_gnss_protocol_selection(tmp_path, protocol, nmea):
    """Check receiver protocol selection and reject unsupported values."""
    cfg = read_yaml(CONFIG / "simulation.yaml")
    cfg["firmware"]["services"]["gps"]["protocol"] = protocol
    if nmea is None:
        with pytest.raises(ConfigError, match="UBX or NMEA"):
            runtime(cfg, tmp_path)
    else:
        assert runtime(cfg, tmp_path)["mower_comms"]["gps_nmea"] is nmea


def test_simulation_initial_pose_reaches_runtime_as_doubles(tmp_path):
    """Normalize all three components of the simulator pose to floating point."""
    cfg = read_yaml(CONFIG / "simulation.yaml")
    assert "initial_pose" not in runtime(cfg, tmp_path)["simulation"]
    cfg["nodes"]["simulation"] = {"initial_pose": [2, -3.25, 0]}
    pose = runtime(cfg, tmp_path)["simulation"]["initial_pose"]
    assert pose == [2.0, -3.25, 0.0]
    assert all(type(value) is float for value in pose)


@pytest.mark.parametrize("pose", [None, [1, 2], [1, 2, 3, 4], [True, 2, 3], [1, "2", 3], [1, 2, float("inf")]])
def test_invalid_simulation_initial_pose_is_rejected(pose):
    """Reject malformed starting poses before launch."""
    cfg = read_yaml(CONFIG / "simulation.yaml")
    cfg["nodes"]["simulation"] = {"initial_pose": pose}
    with pytest.raises(ConfigError, match=r"nodes\.simulation\.initial_pose"):
        validate(cfg)


def test_local_rover_datum_and_original_v2_power_settings(tmp_path):
    """Check the local reference origin and V2 charger voltage limits."""
    cfg = read_yaml(CONFIG / "simulation.yaml")
    services = cfg["firmware"]["services"]
    services["gps"].update(datum_lat=-34.15, datum_long=151.10, datum_height=23.5)
    services["power"].update(system_current=3.0, charge_re_charge_voltage=0, log_debug=True)
    cfg["nodes"]["mower_comms"]["blade_reversible"] = True
    cfg["nodes"]["localization"] = {"max_gps_accuracy": 0.13}
    params = runtime(cfg, tmp_path)
    assert params["localization"]["local_cartesian"]
    comms = params["mower_comms"]
    assert comms["gps_datum_set"] and not comms["gps_absolute"]
    assert (comms["gps_datum_lat"], comms["gps_datum_lon"], comms["gps_datum_height"]) == (-34.15, 151.10, 23.5)
    assert comms["system_current"] == 3.0 and comms["charge_re_charge_voltage"] == 0
    assert comms["power_log_debug"] and comms["blade_reversible"] and comms["max_gps_accuracy"] == 0.13
    services["power"]["charge_re_charge_voltage"] = 4
    with pytest.raises(ConfigError, match="charge_re_charge_voltage"):
        runtime(cfg, tmp_path)


@pytest.mark.parametrize("measured", [False, True])
def test_v1_temperature_capability_matches_native_bridge(tmp_path, measured):
    """Require consistent temperature capability flags for the V1 motor controller."""
    cfg = read_yaml(CONFIG / "hardware-v1.yaml")
    cfg["hardware"]["enable_blade"] = True
    cfg["hardware"]["bridge"].update({"board_port": "/dev/board", "left.port": "/dev/left", "right.port": "/dev/right"})
    drive = cfg["firmware"]["services"]["diff_drive"]
    drive.update(wheel_distance_m=0.37, ticks_per_m=1600)
    with pytest.raises(ConfigError, match="blade.has_motor_temp"):
        validate(cfg)
    cfg["hardware"]["bridge"]["blade.has_motor_temp"] = measured
    assert f"blade.has_motor_temp={str(measured).lower()}" in native_bridge_settings(cfg)
    comms = runtime(cfg, tmp_path)["mower_comms"]
    assert comms["motor_temperature_available"] is comms["motor_temperature_required"] is measured
    drive["mower_xesc"] = {"has_motor_temp": not measured}
    with pytest.raises(ConfigError, match="consistent YAML boolean"):
        validate(cfg)
