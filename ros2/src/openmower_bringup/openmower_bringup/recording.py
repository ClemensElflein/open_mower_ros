"""Private diagnostic recordings and observation-only playback."""

from datetime import datetime, timezone
import math
from pathlib import Path
import tempfile

from .configuration import ConfigError, mapping


OBSERVATIONS = (
    "/tf", "/tf_static", "/map", "/odom", "/hardware/status", "/hardware/telemetry",
    "/hardware/twist", "/hardware/imu", "/hardware/fix", "/hardware/gnss_local",
    "/hardware/gnss_course", "/hardware/gnss_velocity", "/hardware/gnss_heading",
    "/localization/status", "/localization/pose", "/mission/state", "/mission/transitions",
    "/mission/active_plan", "/diagnostics", "/diagnostics_agg", "/simulation/observed_odom",
)
DIAGNOSTICS = (*OBSERVATIONS, "/clock", "/hardware/command", "/teleop/joy")


def _legacy_flag(env, name):
    value = str(env.get(name, "false")).lower()
    if value not in ("true", "false", "0", "1"):
        raise ConfigError(f"{name} must be true or false")
    return value in ("true", "1")


def recording_settings(config):
    """Translate legacy recorder flags into the ROS 2 recorder's total cache budget."""
    env = mapping(config.get("legacy_environment", {}), "legacy_environment")
    values = mapping(config.get("recording", {}), "recording")
    mode = "diagnostics" if _legacy_flag(env, "OM_ENABLE_RECORDING") else "off"
    if _legacy_flag(env, "OM_ENABLE_RECORDING_ALL"):
        mode = "all"
    mode = values.get("mode", mode)
    if mode not in ("off", "diagnostics", "all"):
        raise ConfigError("recording.mode must be off, diagnostics or all")
    directory = values.get("directory", env.get("RECORDINGS_PATH"))
    if directory is not None and (not isinstance(directory, str) or not Path(directory).is_absolute()):
        raise ConfigError("recording.directory must be an absolute path writable by the mower")

    def number(key, default, *, min_value=0, maximum=2**31 - 1):
        value = values.get(key, default)
        try:
            parsed = float(value)
        except (ValueError, TypeError):
            parsed = math.nan
        if isinstance(value, bool) or not math.isfinite(parsed) or not min_value <= parsed <= maximum:
            raise ConfigError(f"recording.{key} must be a finite number between {min_value} and {maximum}")
        return parsed

    def positive_integer(key, default):
        value = number(key, default, min_value=1)
        if not value.is_integer():
            raise ConfigError(f"recording.{key} must be a whole number")
        return int(value)

    # ROS 1 allocated this many MiB per topic. Retain the numeric value as
    # a conservative process-wide limit on a Pi, exposed in the central YAML.
    cache = number("snapshot_cache_mib", env.get("OM_SNAPSHOT_MEMORY_PER_TOPIC", 0))
    duration = number("snapshot_seconds", env.get("OM_SNAPSHOT_DURATION", 1200))
    return dict(mode=mode, directory=directory, snapshot_cache_bytes=math.ceil(cache * 1024**2),
                snapshot_seconds=math.ceil(duration), split_bytes=positive_integer("split_mib", 64) * 1024**2,
                files=positive_integer("files_per_session", 8))


def recorder_commands(config, data, *, use_sim_time=False):
    settings = recording_settings(config)
    snapshot = bool(settings["snapshot_cache_bytes"] and settings["snapshot_seconds"])
    if settings["mode"] == "off" and not snapshot:
        return []
    root = Path(settings["directory"] or Path(data) / "recordings")
    root.mkdir(mode=0o700, parents=True, exist_ok=True)
    prefix = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ-")
    session = Path(tempfile.mkdtemp(prefix=prefix, dir=root))
    base = ["ros2", "bag", "record", "-s", "mcap", "--disable-keyboard-controls",
            "--storage-preset-profile", "zstd_fast", "--max-bag-size", str(settings["split_bytes"]),
            "--max-bag-files", str(settings["files"]), "--repeat-all-transient-local"]
    if use_sim_time:
        base.append("--use-sim-time")
    result = []
    if settings["mode"] != "off":
        topics = ["--all-topics"] if settings["mode"] == "all" else ["--topics", *DIAGNOSTICS]
        result.append([*base, "-o", str(session / "record"), "--node-name", "openmower_record", *topics])
    if snapshot:
        result.append([*base, "-o", str(session / "snapshot"), "--node-name", "openmower_snapshot",
                       "--snapshot-mode", "--max-cache-size", str(settings["snapshot_cache_bytes"]),
                       "--max-cache-duration", str(settings["snapshot_seconds"]), "--all-topics"])
    return result


def playback_command(bag):
    path = Path(bag).expanduser().resolve()
    if not ((path.is_dir() and (path / "metadata.yaml").is_file()) or
            (path.is_file() and path.suffix in (".mcap", ".db3"))):
        raise ConfigError("Select an MCAP, DB3 or ROS 2 bag directory containing metadata.yaml")
    from rosbag2_py import Info

    try:
        storage = {".mcap": "mcap", ".db3": "sqlite3"}.get(path.suffix, "") if path.is_file() else ""
        metadata = Info().read_metadata(str(path), storage)
    except RuntimeError as error:
        raise ConfigError(f"Cannot read the ROS 2 recording metadata in {path}.") from error
    has_clock = any(t.topic_metadata.name == "/clock" and t.topic_metadata.type == "rosgraph_msgs/msg/Clock"
                    and t.message_count > 0 for t in metadata.topics_with_message_count)
    # Older Gazebo bags used wall time for storage and simulation time in the
    # messages. Replaying their recorded clock preserves the sensor/TF time domain.
    clock = [] if has_clock else ["--clock", "30"]
    topics = (*OBSERVATIONS, "/clock") if has_clock else OBSERVATIONS
    return ["ros2", "bag", "play", str(path), "--disable-keyboard-controls", *clock,
            "--topics", *topics, "--remap", *(f"{name}:=/replay{name}" for name in (*OBSERVATIONS, "/clock"))]
