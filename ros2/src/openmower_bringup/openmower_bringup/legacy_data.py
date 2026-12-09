"""Read-only ROS 1 checkpoint import. A native-pose digest cannot authorize a ROS 2 resume."""

import fcntl
import json
import math
from pathlib import Path

from .configuration import ConfigError, atomic_write


def import_checkpoint(directory):
    directory = Path(directory)
    source = directory / "checkpoint.bag"
    marker = directory / "mission.checkpoint.legacy.json"
    if not source.exists():
        return None
    with (directory / ".checkpoint-import.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if marker.exists():
            try:
                existing = json.loads(marker.read_text())
                if isinstance(existing, dict) and 'plan_digest' in existing:
                    return marker
            except (OSError, ValueError, TypeError):
                # Decode the original bag again if the existing marker was truncated.
                pass
        try:
            from rosbags.highlevel import AnyReader
        except ImportError as e:
            raise ConfigError(
                "Install rosbags to import the saved ROS 1 job. Keep checkpoint.bag for recovery."
            ) from e
        last = None
        try:
            with AnyReader([source]) as reader:
                connections = [
                    c
                    for c in reader.connections
                    if c.topic.strip("/") == "checkpoint" and c.msgtype == "mower_logic/msg/CheckPoint"
                ]
                for connection, _, raw in reader.messages(connections=connections):
                    if connection not in connections:
                        continue
                    msg = reader.deserialize(raw, connection.msgtype)
                    last = dict(
                        format=1,
                        verified=False,
                        job_id=str(getattr(msg, 'job_id', '')),
                        area_index=int(msg.currentMowingArea),
                        path_index=int(msg.currentMowingPath),
                        progress_index=int(msg.currentMowingPathIndex),
                        plan_digest=str(msg.currentMowingPlanDigest),
                        angle_increment_sum=float(msg.currentMowingAngleIncrementSum),
                        reason="LEGACY_PLAN_UNVERIFIED",
                    )
        except Exception as e:
            raise ConfigError(
                "The saved ROS 1 checkpoint could not be decoded. Keep the original file and restore a known backup."
            ) from e
        if (
            not last
            or not math.isfinite(last["angle_increment_sum"])
            or min(last[k] for k in ("area_index", "path_index", "progress_index")) < 0
        ):
            raise ConfigError(
                "The saved checkpoint has no valid progress record. Keep the original file for recovery."
            )
        atomic_write(marker, (json.dumps(last, sort_keys=True, allow_nan=False) + "\n").encode())
        return marker
