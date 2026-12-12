"""Record the installed simulation, flush a snapshot, then replay into isolated topic names."""

import argparse
from pathlib import Path
import os
import signal
import subprocess
from tempfile import mkdtemp
import time

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, TwistWithCovarianceStamped
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rosbag2_interfaces.srv import Snapshot
from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions, TopicMetadata
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Joy, NavSatFix
from tf2_msgs.msg import TFMessage
import yaml

from openmower_interfaces.msg import ActuatorCommand, GnssCourse, GnssHeading, MissionState


#: GNSS topics and message types that must survive recording and replay.
GPS_TYPES = {
    "/hardware/fix": NavSatFix,
    "/hardware/gnss_local": PoseWithCovarianceStamped,
    "/hardware/gnss_course": GnssCourse,
    "/hardware/gnss_velocity": TwistWithCovarianceStamped,
    "/hardware/gnss_heading": GnssHeading,
}


def write_recorded_sim_clock_bag(path):
    """Write a ROS 2 simulation bag with wall receipt and simulation header stamps."""
    messages = {
        "/clock": Clock(),
        "/tf": TFMessage(transforms=[TransformStamped(child_frame_id="base_link")]),
        **{topic: msg_type() for topic, msg_type in GPS_TYPES.items()},
        "/hardware/command": ActuatorCommand(),
        "/teleop/joy": Joy(),
    }
    messages["/tf"].transforms[0].header.frame_id = "odom"
    writer = SequentialWriter()
    writer.open(StorageOptions(uri=str(path), storage_id="mcap"), ConverterOptions("cdr", "cdr"))
    for queue, (topic, message) in enumerate(messages.items()):
        package, _, _ = type(message).__module__.split(".")
        writer.create_topic(TopicMetadata(queue, topic, f"{package}/msg/{type(message).__name__}", "cdr"))

    receipt_base = time.time_ns()
    for tick in range(35):
        elapsed = tick * 100_000_000
        stamp = Time(sec=15 + elapsed // 1_000_000_000, nanosec=elapsed % 1_000_000_000)
        messages["/clock"].clock = stamp
        messages["/tf"].transforms[0].header.stamp = stamp
        for topic in GPS_TYPES:
            messages[topic].header.stamp = stamp
        for index, (topic, message) in enumerate(messages.items()):
            writer.write(topic, serialize_message(message), receipt_base + elapsed + index * 1_000_000)
    writer.close()


def stop(process):
    """Interrupt the launch process and wait for its children to exit."""
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=4)


def main():
    """Record a simulated mission and check replay isolation and clock alignment."""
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
        """Process observations until the check passes or the launch fails or times out."""
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if predicate():
                return
            if process.poll() is not None:
                break
        raise RuntimeError(f"{message}. See {work}")

    def launch(kind, command):
        """Capture each launch in a separate log for the current test run."""
        with (work / f"{kind}.log").open("w") as log:
            return subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def launch_mower(kind):
        """Start the simulation with the test recording configuration."""
        return launch(kind, ["ros2", "launch", "openmower_bringup", "mower.launch.py", f"config:={path}",
                             f"data_dir:={work / 'data'}", "start_gateway:=false"])

    def replay(kind, path):
        """Play a recorded session without opening RViz."""
        return launch(kind, ["ros2", "launch", "openmower_bringup", "replay.launch.py", f"bag:={path}"])

    def wait_for_publishers_to_leave(*topics):
        """Drain queued samples after the live publishers disappear."""
        deadline = time.monotonic() + 10
        while any(node.count_publishers(topic) for topic in topics):
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() > deadline:
                raise RuntimeError(f"Publishers for {topics} survived launch shutdown")
        for _ in range(32):
            rclpy.spin_once(node, timeout_sec=0)

    def verify_isolation(*observations):
        """Check that replay exposes only observations on the replay topics."""
        assert not samples
        forbidden = ("/hardware/command", "/replay/hardware/command", "/teleop/joy", "/replay/teleop/joy",
                     "/clock", *observations)
        assert not any(node.count_publishers(topic) for topic in forbidden), node.get_topic_names_and_types()

    try:
        mower = launch_mower("record")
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
            assert not counts.get("/clock", 0), counts

        # Wall-time snapshot playback needs a synthesized clock on the replay graph.
        wait_for_publishers_to_leave("/hardware/command", "/mission/state")
        samples.clear()
        clocks = []
        replayed = []
        node.create_subscription(Clock, "/replay/clock", clocks.append, qos_profile_sensor_data)
        node.create_subscription(MissionState, "/replay/mission/state", replayed.append, qos_profile_sensor_data)
        player = replay("play-wall-clock", session / "snapshot")
        try:
            wait(lambda: replayed and clocks, "No remapped mission observations or synthetic clock", player)
            assert abs(clocks[-1].clock.sec - int(time.time())) < 120, clocks[-1]
            verify_isolation("/mission/state")
        finally:
            stop(player)

        # Simulated header stamps must agree with the recorded clock despite wall receipt timestamps.
        wait_for_publishers_to_leave("/replay/clock", "/replay/mission/state")
        clocks.clear()
        fixes = {topic: [] for topic in GPS_TYPES}
        transforms = []
        for topic, msg_type in GPS_TYPES.items():
            node.create_subscription(msg_type, f"/replay{topic}", fixes[topic].append, qos_profile_sensor_data)
        node.create_subscription(TFMessage, "/replay/tf", transforms.append, qos_profile_sensor_data)

        def have_matching_clock_and_observations():
            """Require replay clock samples that match the recorded observation stamps."""
            stamps = {(msg.clock.sec, msg.clock.nanosec) for msg in clocks}
            groups = (*fixes.values(), [transform for msg in transforms for transform in msg.transforms])
            for messages in groups:
                stamps.intersection_update((msg.header.stamp.sec, msg.header.stamp.nanosec) for msg in messages)
            return len(clocks) >= 3 and stamps

        recorded_clock_bag = work / "recorded-sim-clock"
        write_recorded_sim_clock_bag(recorded_clock_bag)
        player = replay("play-recorded-clock", recorded_clock_bag)
        try:
            wait(have_matching_clock_and_observations, "No common recorded clock, transform and GNSS stamp", player)
            assert all(15 <= msg.clock.sec <= 18 for msg in clocks), clocks
            verify_isolation("/tf", *GPS_TYPES)
        finally:
            stop(player)

        cfg["recording"]["directory"] = f"/sys/openmower-recording-{work.name}"
        path.write_text(yaml.safe_dump(cfg))
        mower = launch_mower("archive-unavailable")
        try:
            wait(lambda: len(samples) >= 3 and node.count_publishers("/mission/state"),
                 "Mower graph did not start with the optional archive unavailable", mower)
            warning = (work / "archive-unavailable.log").read_text()
            assert "Cannot initialize diagnostic recordings." in warning and cfg["recording"]["directory"] in warning
            assert mower.poll() is None and not snap.service_is_ready()
        finally:
            stop(mower)

        cfg["recording"]["mode"] = "invalid"
        path.write_text(yaml.safe_dump(cfg))
        mower = launch_mower("invalid-recording")
        try:
            assert mower.wait(timeout=15) != 0
            assert 'recording.mode must be off, diagnostics or all' in (work / "invalid-recording.log").read_text()
        finally:
            stop(mower)
        print(f"Recorded diagnostic and snapshot MCAP. Verified isolated wall and recorded clock playback. See {work}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
