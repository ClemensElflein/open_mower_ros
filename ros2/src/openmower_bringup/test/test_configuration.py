from pathlib import Path
import hashlib
import zipfile

import pytest

from openmower_bringup.backup import backup, restore
from openmower_bringup.configuration import (
    ConfigError,
    import_legacy,
    literal_environment,
    migrate_emergency_latch,
    native_bridge_settings,
    read_yaml,
    write_config,
)

REPO = Path(__file__).resolve().parents[4]


def stock(tmp_path):
    resource = tmp_path / "legacy"
    resource.mkdir()
    (resource / "params").symlink_to(REPO / "src/open_mower/params")
    (resource / "_params.launch").symlink_to(REPO / "src/open_mower/launch/include/_params.launch")
    return resource


def test_standard_yaml_overlay_and_compare_and_swap(tmp_path):
    source = tmp_path / "mower_params.yaml"
    source.write_text("ll:\n  services:\n    diff_drive:\n      ticks_per_m: 2000\nvendor: {custom: true}\n")
    cfg = import_legacy(tmp_path, "YardForce500", "v1", "xesc_2040", stock(tmp_path))
    assert cfg["parameters"]["vendor"]["custom"]
    native = native_bridge_settings(cfg)
    assert "board_port=/dev/ttyAMA0" in native and "wheel_ticks_per_m=2000" in native
    dst = tmp_path / "new/mower_params.yaml"
    old_hash = write_config(dst, cfg)
    assert old_hash == write_config(dst, cfg)
    cfg["nodes"]["mission"] = {"mode": "manual"}
    with pytest.raises(ConfigError):
        write_config(dst, cfg, "outdated")
    new_hash = write_config(dst, cfg, old_hash)
    assert new_hash == hashlib.sha256(dst.read_bytes()).hexdigest()
    assert dst.stat().st_mode & 0o077 == 0
    assert source.read_text().startswith("ll:")


def test_custom_import_preserves_unknown_and_v2_local_gps(tmp_path):
    (tmp_path / "custom_params.yaml").write_text(
        "ll: {services: {gps: {absolute_coords: false}}}\ncustom_gain: 0.3\n"
    )
    cfg = import_legacy(tmp_path, "CUSTOM", "v2", "custom", tmp_path)
    assert cfg["telemetry"]["level"] == "NONE"
    assert cfg["parameters"]["custom_gain"] == 0.3
    assert not cfg["parameters"]["ll"]["services"]["gps"]["absolute_coords"]


def test_invalid_and_duplicate_config_rejected_without_leaking(tmp_path):
    duplicate = tmp_path / "bad.yaml"
    duplicate.write_text("mqtt: SECRET\nmqtt: OTHER\n")
    with pytest.raises(ConfigError, match="duplicate") as error:
        read_yaml(duplicate)
    assert "SECRET" not in str(error.value)
    script = tmp_path / "mower_config.sh"
    script.write_text("OM_NAME=$(touch should-not-exist)\n")
    with pytest.raises(ConfigError):
        literal_environment(script)


def test_private_backup_restores_both_trees_without_replacing_live_data(tmp_path):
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
    from openmower_bringup.runtime import runtime

    cfg_dir = tmp_path / "old-config"
    data = tmp_path / "old-data"
    cfg_dir.mkdir()
    data.mkdir()
    (cfg_dir / "mower_params.yaml").write_text("mower_logic: {tool_width: 0.33, rain_mode: 3}\n")
    cfg = import_legacy(cfg_dir, "Sabo", "v2", "custom", stock(tmp_path))
    safety = tmp_path / "system-safety"
    safety.mkdir()
    monkeypatch.setenv("OPENMOWER_SAFETY_DIR", str(safety))
    p = runtime(cfg, data)
    assert p["mission"]["cut_width"] == p["mission"]["mowing_distance"] == 0.33
    assert p["mission"]["rain_mode"] == 3
    assert p["mower_comms"]["charge_current"] == 2.5
    assert p["mower_comms"]["motor_cold_temperature"] < p["mower_comms"]["motor_hot_temperature"]
    archive = tmp_path / "before-trip.zip"
    backup(cfg_dir, data, archive)
    physical_latch = Path(p["mower_comms"]["emergency_latch_file"])
    physical_latch.touch()
    fresh = tmp_path / "after-restore"
    restore(archive, fresh)
    cfg["telemetry"] = ["unrecognized"]
    restored = runtime(cfg, fresh / "data")
    assert Path(restored["mower_comms"]["emergency_latch_file"]) == physical_latch
    assert physical_latch.exists()
    assert not restored["mower_comms"]["commissioned"]


def test_legacy_latch_cannot_replay_after_acknowledgement(tmp_path):
    old = tmp_path / "legacy-data"
    old.mkdir()
    (old / "hardware-emergency").touch()
    latch = tmp_path / "physical-mower" / "hardware-emergency"
    migrate_emergency_latch(old, latch)
    assert latch.exists()
    latch.unlink()  # A confirmed hardware acknowledgement clears the independent latch.
    migrate_emergency_latch(old, latch)
    restored = tmp_path / "restored-data"
    restored.mkdir()
    (restored / "hardware-emergency").touch()
    migrate_emergency_latch(restored, latch)
    assert not latch.exists()


def test_v1_tcp_shell_import_and_retired_positioning(tmp_path):
    shell = tmp_path / "old.env"
    shell.write_text(
        "OM_GPS_DEVICE_TYPE=tcp\nOM_GPS_TCP_HOSTNAME=receiver.local\nOM_GPS_TCP_PORT=2102\n"
        "OM_WHEEL_DISTANCE_M=0.325\nOM_WHEEL_TICKS_PER_M=1600\n"
    )
    resource = stock(tmp_path)
    cfg = import_legacy(tmp_path, "YardForce500", "v1", "xesc_mini", resource, shell)
    assert "gps_port=tcp://receiver.local:2102" in native_bridge_settings(cfg)
    shell.write_text("OM_USE_RELATIVE_POSITION=True\n")
    with pytest.raises(ConfigError, match="RELPOSNED"):
        import_legacy(tmp_path, "YardForce500", "v1", "xesc_mini", resource, shell)


@pytest.mark.parametrize("has_job_id", [False, True])
def test_interrupted_legacy_job_is_kept_for_explicit_restart(tmp_path, has_job_id):
    import json
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg
    from openmower_bringup.legacy_data import import_checkpoint

    types = get_typestore(Stores.ROS1_NOETIC)
    name = "mower_logic/msg/CheckPoint"
    schema = (REPO / "src/mower_logic/msg/CheckPoint.msg").read_text()
    if not has_job_id:
        schema = '\n'.join(line for line in schema.splitlines() if line.strip() != 'string job_id')
    types.register(get_types_from_msg(schema, name))
    args = ['synthetic-job'] if has_job_id else []
    job = types.types[name](*args, 1, 0, 7, "unverifiable-old-pose-hash", 15.0)
    bag = tmp_path / "checkpoint.bag"
    with Writer(bag) as writer:
        channel = writer.add_connection("checkpoint", name, typestore=types)
        writer.write(channel, 100, types.serialize_ros1(job, name))
    original = bag.read_bytes()
    marker = import_checkpoint(tmp_path)
    saved = json.loads(marker.read_text())
    assert saved["verified"] is False and saved["job_id"] == ("synthetic-job" if has_job_id else "")
    assert saved["area_index"] == 0 and saved["path_index"] == 1 and saved["progress_index"] == 7
    assert saved["plan_digest"] == job.currentMowingPlanDigest
    assert import_checkpoint(tmp_path) == marker and bag.read_bytes() == original


def test_legacy_gamepad_is_imported_and_modern_config_can_disable_it(tmp_path, monkeypatch):
    from openmower_bringup.runtime import runtime

    monkeypatch.setenv("OPENMOWER_SAFETY_DIR", str(tmp_path / "safety"))
    shell = tmp_path / "old.env"
    shell.write_text("OM_MOWER_GAMEPAD=steam_touch\n")
    cfg = import_legacy(tmp_path, "YardForce500", "v1", "xesc_mini", stock(tmp_path), shell)
    assert cfg["legacy_environment"]["OM_MOWER_GAMEPAD"] == "steam_touch"
    assert cfg["hardware"]["gamepad"]["profile"] == "steam_touch"
    assert runtime(cfg, tmp_path / "data")["teleop"]["gamepad_profile"] == "steam_touch"
    del cfg["hardware"]["gamepad"]
    assert runtime(cfg, tmp_path / "data")["teleop"]["gamepad_profile"] == "steam_touch"
    cfg["hardware"]["gamepad"] = {"enabled": False}
    assert runtime(cfg, tmp_path / "data")["teleop"]["gamepad_profile"] == ""
    cfg["hardware"]["gamepad"] = {"profile": "steam_touch", "device": "/dev/input/../../other"}
    with pytest.raises(ConfigError, match="joystick path"):
        runtime(cfg, tmp_path / "data")


@pytest.mark.parametrize(("protocol", "nmea"), [("UBX", False), ("nmea", True), ("invalid", None)])
def test_gnss_protocol_selection(tmp_path, protocol, nmea):
    from openmower_bringup.runtime import runtime

    cfg = read_yaml(REPO / "ros2/src/openmower_bringup/config/simulation.yaml")
    cfg["parameters"]["ll"]["services"]["gps"]["protocol"] = protocol
    if nmea is None:
        with pytest.raises(ConfigError, match="UBX or NMEA"):
            runtime(cfg, tmp_path)
    else:
        assert runtime(cfg, tmp_path)["mower_comms"]["gps_nmea"] is nmea


def test_simulation_initial_pose_reaches_runtime_as_doubles(tmp_path):
    from openmower_bringup.runtime import runtime

    cfg = read_yaml(REPO / "ros2/src/openmower_bringup/config/simulation.yaml")
    assert "initial_pose" not in runtime(cfg, tmp_path)["simulation"]
    cfg["nodes"]["simulation"] = {"initial_pose": [2, -3.25, 0]}
    pose = runtime(cfg, tmp_path)["simulation"]["initial_pose"]
    assert pose == [2.0, -3.25, 0.0]
    assert all(type(value) is float for value in pose)


@pytest.mark.parametrize("pose", [None, [1, 2], [1, 2, 3, 4], [True, 2, 3], [1, "2", 3], [1, 2, float("inf")]])
def test_invalid_simulation_initial_pose_is_rejected(pose):
    from openmower_bringup.configuration import validate

    cfg = read_yaml(REPO / "ros2/src/openmower_bringup/config/simulation.yaml")
    cfg["nodes"]["simulation"] = {"initial_pose": pose}
    with pytest.raises(ConfigError, match=r"nodes\.simulation\.initial_pose"):
        validate(cfg)


def test_local_rover_datum_and_original_v2_power_settings(tmp_path):
    from openmower_bringup.runtime import runtime

    cfg = read_yaml(REPO / "ros2/src/openmower_bringup/config/simulation.yaml")
    services = cfg["parameters"]["ll"]["services"]
    services["gps"].update(datum_lat=-34.15, datum_long=151.10, datum_height=23.5)
    services["power"].update(system_current=3.0, charge_re_charge_voltage=0, log_debug=True)
    cfg["parameters"]["mower_logic"]["randomize_mow_motor_direction"] = True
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


@pytest.mark.parametrize("model", ["YardForce500", "YardForceSA650"])
def test_stock_mini_blade_thermistor_is_passed_to_native_bridge(tmp_path, model):
    (tmp_path / "mower_params.yaml").write_text("{}\n")
    config = import_legacy(tmp_path, model, "v1", "xesc_mini", stock(tmp_path))
    bridge = native_bridge_settings(config)
    assert "blade.has_motor_temp=true" in bridge
    assert "blade.motor_pole_pairs=4" in bridge
    assert "left.has_motor_temp=false" in bridge and "right.has_motor_temp=false" in bridge
