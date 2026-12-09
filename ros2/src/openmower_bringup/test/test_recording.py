import pytest

from openmower_bringup.configuration import ConfigError
from openmower_bringup.recording import playback_command, recorder_commands, recording_settings


def test_off_and_legacy_snapshot(tmp_path):
    assert recorder_commands({}, tmp_path) == []
    assert not list(tmp_path.iterdir())
    old = {"OM_ENABLE_RECORDING": "true", "OM_SNAPSHOT_MEMORY_PER_TOPIC": "2.5",
           "OM_SNAPSHOT_DURATION": "8", "RECORDINGS_PATH": str(tmp_path)}
    settings = recording_settings({"legacy_environment": old})
    assert settings["mode"] == "diagnostics" and settings["snapshot_cache_bytes"] == 2_621_440
    regular, snapshot = recorder_commands({"legacy_environment": old}, tmp_path)
    assert "--snapshot-mode" in snapshot and "/hardware/command" in regular
    assert next(tmp_path.iterdir()).stat().st_mode & 0o777 == 0o700
    assert recorder_commands({"legacy_environment": old, "recording": {"mode": "off", "snapshot_seconds": 0}},
                             tmp_path) == []


def test_bad_option_and_observation_remapping(tmp_path):
    for opts in ({"mode": "background"}, {"split_mib": False}, {"files_per_session": 0.5},
                 {"directory": "../old"}, {"snapshot_seconds": float("inf")}):
        with pytest.raises(ConfigError):
            recording_settings({"recording": opts})
    with pytest.raises(ConfigError):
        playback_command(tmp_path)
    (tmp_path / "metadata.yaml").touch()
    play = playback_command(tmp_path)
    topics = play[play.index("--topics") + 1:play.index("--remap")]
    assert "/hardware/command" not in topics and "/teleop/joy" not in topics
    assert all(f"{topic}:=/replay{topic}" in play for topic in [*topics, "/clock"])
