"""Record the installed simulation, flush a snapshot, then replay into isolated topic names."""

import argparse
from pathlib import Path
import os
import signal
import subprocess
from tempfile import mkdtemp
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosbag2_interfaces.srv import Snapshot
import yaml

from openmower_interfaces.msg import ActuatorCommand, MissionState


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=4)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--artifacts", type=Path, required=True)
    work = p.parse_args().artifacts
    work.mkdir(parents=True, exist_ok=True)
    work = Path(mkdtemp(prefix="record-", dir=work)).resolve()
    base = Path(get_package_share_directory("openmower_bringup"))
    cfg = yaml.safe_load((base / "config/simulation.yaml").read_text())
    cfg["recording"] = {"mode": "diagnostics", "snapshot_cache_mib": 8, "snapshot_seconds": 15}
    path = work / "simulation.yaml"
    path.write_text(yaml.safe_dump(cfg))
    rclpy.init()
    node = rclpy.create_node("operator_recording_check")
    samples = []
    node.create_subscription(ActuatorCommand, "hardware/command", samples.append, 10)
    snap = node.create_client(Snapshot, "openmower_snapshot/snapshot")

    def wait(predicate, message, process):
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if predicate():
                return
            if process.poll() is not None:
                break
        raise RuntimeError(f"{message}. See {work}")

    try:
        with (work / "record.log").open("w") as log:
            mower = subprocess.Popen(
                ["ros2", "launch", "openmower_bringup", "mower.launch.py", f"config:={path}",
                 f"data_dir:={work / 'data'}", "start_gateway:=false"],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                wait(lambda: snap.service_is_ready() and len(samples) >= 30,
                     "Recorder or hardware command stream unavailable", mower)
                result = snap.call_async(Snapshot.Request())
                wait(result.done, "Snapshot never completed", mower)
                assert result.result().success
            finally:
                stop(mower)
        session, = (work / "data/recordings").iterdir()
        assert session.stat().st_mode & 0o777 == 0o700
        for bag in ("record", "snapshot"):
            metadata = yaml.safe_load((session / bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
            counts = {t["topic_metadata"]["name"]: t["message_count"] for t in metadata["topics_with_message_count"]}
            assert counts.get("/mission/state", 0) > 0 and counts.get("/hardware/command", 0) > 0, counts
        replayed = []
        node.create_subscription(MissionState, "/replay/mission/state", replayed.append, qos_profile_sensor_data)
        # Drain samples received while bringup was shutting down, before observing playback.
        drained_at = time.monotonic()
        while node.count_publishers("/hardware/command"):
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() - drained_at > 10:
                raise RuntimeError("The simulation command publisher survived launch shutdown")
        for _ in range(32):
            rclpy.spin_once(node, timeout_sec=0)
        samples.clear()
        with (work / "play.log").open("w") as log:
            player = subprocess.Popen(
                ["ros2", "launch", "openmower_bringup", "replay.launch.py", f"bag:={session / 'snapshot'}"],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                wait(lambda: bool(replayed), "No remapped mission observations from saved snapshot", player)
                assert not samples and node.count_publishers("/hardware/command") == 0
                assert node.count_publishers("/mission/state") == 0
            finally:
                stop(player)
        print(f"Recorded diagnostic and snapshot MCAP. Replayed only observations under /replay. Evidence in {work}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
