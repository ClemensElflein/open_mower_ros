import sys
from types import SimpleNamespace

import pytest

from openmower_bringup.configuration import ConfigError
from openmower_bringup.recording import playback_command, recorder_commands, recording_settings


#: Position and heading observations required in a diagnostic bag.
GPS_TOPICS = {"/hardware/fix", "/hardware/gnss_local", "/hardware/gnss_course",
              "/hardware/gnss_velocity", "/hardware/gnss_heading"}


def test_off_and_diagnostics_snapshot(tmp_path):
    """Check continuous recording and the snapshot buffer independently."""
    assert recorder_commands({}, tmp_path) == []
    assert not list(tmp_path.iterdir())
    config = {"recording": {"mode": "diagnostics", "snapshot_cache_mib": 2.5,
                            "snapshot_seconds": 8, "directory": str(tmp_path)}}
    settings = recording_settings(config)
    assert settings["mode"] == "diagnostics" and settings["snapshot_cache_bytes"] == 2_621_440
    regular, snapshot = recorder_commands(config, tmp_path)
    assert "--snapshot-mode" in snapshot and "/hardware/command" in regular
    assert "--use-sim-time" not in regular and "--use-sim-time" not in snapshot
    assert next(tmp_path.iterdir()).stat().st_mode & 0o777 == 0o700
    config["recording"].update(mode="off", snapshot_seconds=0)
    assert recorder_commands(config, tmp_path) == []


def test_simulation_recorder_clock_and_diagnostic_observations(tmp_path):
    """Require simulated time and the sensor topics needed to replay a run."""
    settings = {"recording": {"mode": "diagnostics", "snapshot_cache_mib": 1}}
    regular, snapshot = recorder_commands(settings, tmp_path, use_sim_time=True)
    assert "--use-sim-time" in regular and "--use-sim-time" in snapshot
    assert GPS_TOPICS | {"/clock"} <= set(regular)


def test_bad_option_and_missing_bag(tmp_path):
    """Reject invalid recorder limits and missing replay data."""
    for opts in ({"mode": "background"}, {"split_mib": False}, {"files_per_session": 0.5},
                 {"directory": "../old"}, {"snapshot_seconds": float("inf")}):
        with pytest.raises(ConfigError):
            recording_settings({"recording": opts})
    with pytest.raises(ConfigError):
        playback_command(tmp_path)


@pytest.mark.parametrize(("clock_type", "clock_samples", "embedded_clock"), [
    ("rosgraph_msgs/msg/Clock", 1, True),
    ("rosgraph_msgs/msg/Clock", 0, False),
    ("std_msgs/msg/String", 1, False),
])
def test_observation_remapping(tmp_path, monkeypatch, clock_type, clock_samples, embedded_clock):
    """Restrict playback to remapped observations and select the correct clock source."""
    topic = SimpleNamespace(topic_metadata=SimpleNamespace(name="/clock", type=clock_type),
                            message_count=clock_samples)
    metadata = SimpleNamespace(topics_with_message_count=[topic])
    monkeypatch.setitem(sys.modules, "rosbag2_py", SimpleNamespace(
        Info=lambda: SimpleNamespace(read_metadata=lambda _path, _storage: metadata)))
    (tmp_path / "metadata.yaml").touch()
    play = playback_command(tmp_path)
    topics = play[play.index("--topics") + 1:play.index("--remap")]
    assert ("/clock" in topics) == embedded_clock
    assert ("--clock" in play) != embedded_clock
    assert GPS_TOPICS <= set(topics)
    assert "/hardware/command" not in topics and "/teleop/joy" not in topics
    assert all(f"{topic}:=/replay{topic}" in play for topic in {*topics, "/clock"})
