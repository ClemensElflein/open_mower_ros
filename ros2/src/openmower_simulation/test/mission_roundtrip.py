#!/usr/bin/env python3
"""Run a durable mowing job using the production graph and closed-loop fast plant."""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import SetBool
import yaml

from openmower_bringup.runtime import runtime, SIM_FOOTPRINT
from openmower_interfaces.msg import ActuatorCommand, HardwareStatus, MissionState
from openmower_interfaces.srv import MissionCommand
from swept_footprint import verify_travel


def area(name, kind, xmin, ymin, xmax, ymax):
    corners = [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]
    return {
        "id": name,
        "properties": {"name": name, "type": kind, "active": True},
        "outline": [{"x": x, "y": y} for x, y in corners],
    }


def prepare(work, firmware, backend):
    stock = Path(get_package_share_directory("openmower_bringup")) / "config"
    data = work / "data"
    data.mkdir(mode=0o700)
    config = yaml.safe_load((stock / "simulation.yaml").read_text())
    config["hardware"]["simulation_firmware"] = firmware
    config["nodes"]["mission"].update(outline_count=0, skip_area_outline=True, skip_obstacle_outlines=True)
    source = work / "mower.yaml"
    source.write_text(yaml.safe_dump(config))
    field = json.loads((stock / "simulation-map.json").read_text())
    field["areas"] = [
        area("cut", "mow", -2.6, -0.70, -0.35, 0.70),
        area("access", "nav", -3.2, -1.3, 0.7, 1.3),
        area("raised-bed", "obstacle", -2.8, 0.9, -2.2, 1.5),
    ]
    (data / "map.json").write_text(json.dumps(field))
    mission = work / "mission.yaml"
    mission_params = dict(runtime(config, data)["mission"], use_sim_time=backend == "gazebo")
    mission.write_text(yaml.safe_dump({"/**": {"ros__parameters": mission_params}}))
    return source, data, mission


class Scenario:
    def __init__(self, work, firmware, bridge, backend):
        self.work = work
        self.firmware = firmware
        self.bridge = bridge
        self.backend = backend
        self.children = []
        self.node = rclpy.create_node("mission_roundtrip_observer")
        self.state = self.hardware = self.output = self.pose = None
        self.observed_counts = {}
        self.transitions = []
        self.motion = None
        self.motion_permits = 0
        self.physical_trace = []
        self.broker_connected = False
        snapshots = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for kind, topic, attr, qos in [
            (MissionState, "mission/state", "state", snapshots),
            (HardwareStatus, "hardware/status", "hardware", qos_profile_sensor_data),
            (PoseWithCovarianceStamped, "localization/pose", "pose", qos_profile_sensor_data),
        ]:
            self.node.create_subscription(kind, topic, lambda m, key=attr: self.observe(key, m), qos)
        self.node.create_subscription(ActuatorCommand, "hardware/command", self.actuator_command, 10)
        self.node.create_subscription(MissionState, "mission/transitions", self.transitions.append, 128)
        self.node.create_subscription(String, "gateway/status", self.gateway_status, snapshots)
        self.node.create_subscription(Odometry, "simulation/observed_odom", self.physical_pose, 30)
        self.command = self.node.create_client(MissionCommand, "mission/command")
        self.trip = self.node.create_client(SetBool, "simulation/stop")

    def observe(self, key, message):
        setattr(self, key, message)
        self.observed_counts[key] = self.observed_counts.get(key, 0) + 1

    def gateway_status(self, message):
        self.broker_connected = json.loads(message.data).get("local_connected") is True

    def actuator_command(self, message):
        self.output = message
        if message.enable_drive or message.enable_blade:
            self.motion_permits += 1

    def physical_pose(self, message):
        twist = message.twist.twist
        self.motion = (time.monotonic(), abs(twist.linear.x), abs(twist.angular.z))
        p = message.pose.pose
        q = p.orientation
        angle = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        spinning = bool(
            self.hardware and self.hardware.blade_feedback_valid and abs(self.hardware.blade_rpm) > 1
        )
        self.physical_trace.append((p.position.x, p.position.y, angle, spinning))

    def actuators_stopped(self):
        return (
            self.output and not self.output.enable_drive and not self.output.enable_blade
            and self.hardware and self.hardware.online and self.hardware.blade_feedback_valid
            and abs(self.hardware.blade_rpm) < 1
            and self.motion and time.monotonic() - self.motion[0] < 1.0
            and self.motion[1] < 0.01 and self.motion[2] < 0.03
        )

    def wait_for_navigation(self):
        for name in ("controller_server", "bt_navigator"):
            client = self.node.create_client(GetState, name + "/get_state")
            self.wait(client.service_is_ready, name + " lifecycle service", 30)
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                reply = client.call_async(GetState.Request())
                self.wait(reply.done, name + " lifecycle state")
                if reply.result().current_state.label == "active":
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError(f"{name} did not become active")

    def launch(self, name, args):
        with (self.work / (name + ".log")).open("wb") as log:
            proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.children.append(proc)
        return proc

    def stop(self, proc):
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=3)
        self.children.remove(proc)

    def wait(self, test, what, timeout=15):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if any(child.poll() is not None for child in self.children):
                raise RuntimeError(f"A process exited while waiting for {what}. Inspect {self.work}.")
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if test():
                return
        detail = (self.state.state, self.state.reason_code, self.state.detail) if self.state else "no state"
        raise RuntimeError(f"Timed out waiting for {what}. Last observation {detail}. Logs in {self.work}")

    def send(self, command, seq):
        self.wait(
            lambda: self.state and command in self.state.allowed_commands and self.command.service_is_ready(),
            command,
        )
        req = MissionCommand.Request()
        req.command, req.request_id = command, f"ci-{seq}"
        future = self.command.call_async(req)
        self.wait(future.done, command + " reply")
        assert future.result().accepted, future.result().message

    def emergency(self, active):
        self.wait(self.trip.service_is_ready, "emergency injector")
        req = SetBool.Request(data=active)
        future = self.trip.call_async(req)
        self.wait(future.done, "injection reply")
        assert future.result().success

    def run(self):
        source, data, params = prepare(self.work, self.firmware, self.backend)
        bag = self.work / "mission-trace"
        recorder = self.launch(
            "recorder",
            [
                "ros2",
                "bag",
                "record",
                "-s",
                "mcap",
                "-o",
                str(bag),
                "--disable-keyboard-controls",
                "-b",
                "16777216",
                "--max-bag-files",
                "3",
                "--topics",
                "/mission/state",
                "/mission/transitions",
                "/hardware/status",
                "/hardware/command",
                "/localization/pose",
                "/simulation/observed_odom",
                "/localization/status",
                *(
                    ["/hardware/fix", "/hardware/gnss_course", "/hardware/twist", "/hardware/imu"]
                    if self.firmware == "v1" else []
                ),
                *(["/clock"] if self.backend == "gazebo" else []),
            ],
        )
        self.launch(
            "bringup",
            [
                "ros2",
                "launch",
                "openmower_bringup",
                "mower.launch.py",
                f"config:={source}",
                f"data_dir:={data}",
                "start_mission:=false",
                "start_sim_broker:=true",
                f"simulation_firmware:={self.firmware}",
                f"plant_backend:={self.backend}",
                f"v1_bridge_binary:={self.bridge}",
            ],
        )
        run_mission = [
            "ros2",
            "run",
            "openmower_mission",
            "mission_node",
            "--ros-args",
            "--params-file",
            str(params),
        ]
        mission = self.launch("mission", run_mission)
        self.wait(
            lambda: self.hardware and self.hardware.online and self.hardware.charging and self.pose,
            "contact and pose",
            40,
        )
        self.emergency(True)
        self.wait(
            lambda: self.state and self.state.state == "Emergency" and self.hardware.emergency_active,
            "physical stop",
        )
        self.emergency(False)
        self.wait(
            lambda: self.hardware.emergency_known and not self.hardware.emergency_active,
            "cause cleared on the firmware wire",
        )
        self.send("AcknowledgeEmergency", "ack")
        self.wait(
            lambda: self.state.state == "Docked" and not self.hardware.emergency_latched,
            "one acknowledgement",
        )
        assert self.output and not self.output.enable_drive and not self.output.enable_blade
        self.wait_for_navigation()
        self.wait(lambda: self.broker_connected, "local app broker ready")
        self.send("StartMowing", "start")
        self.wait(
            lambda: self.state.state == "Cutting" and self.state.confirmed_index >= 2, "verified cut", 100
        )
        assert self.hardware.blade_feedback_valid and abs(self.hardware.blade_rpm) > 1200
        self.send("Pause", "pause")
        self.wait(
            lambda: self.state.state == "Paused"
            and "Resume" in self.state.allowed_commands
            and self.actuators_stopped(),
            "stopped wheels and blade, terminal goal",
        )
        saved = self.state
        permits_before_restart = self.motion_permits
        self.stop(mission)
        self.launch("mission-restarted", run_mission)
        self.wait(
            lambda: self.state.session_id != saved.session_id
            and (self.state.state == "Emergency"
                 or (self.state.state == "Paused" and "Resume" in self.state.allowed_commands)),
            "restored checkpoint or guarded hardware rediscovery",
        )
        if self.state.state == "Emergency":
            assert self.state.reason_code == "HARDWARE_STATUS_UNKNOWN", self.state.reason_code
            self.wait(
                lambda: self.hardware.emergency_known and not self.hardware.emergency_active
                and "AcknowledgeEmergency" in self.state.allowed_commands and self.actuators_stopped(),
                "cleared hardware cause and stopped actuators after mission restart",
            )
            self.send("AcknowledgeEmergency", "restart-ack")
            print("Acknowledged the hardware rediscovery stop after confirming rest.", flush=True)
        self.wait(
            lambda: self.state.state == "Paused" and "Resume" in self.state.allowed_commands
            and not self.hardware.emergency_latched and self.actuators_stopped(),
            "restored checkpoint and stopped actuators before explicit Resume",
        )
        assert (self.state.job_id, self.state.plan_id, self.state.confirmed_index) == (
            saved.job_id,
            saved.plan_id,
            saved.confirmed_index,
        )
        assert self.motion_permits == permits_before_restart
        self.send("Resume", "resume")
        self.wait(
            lambda: any(
                t.reason_code == "JOB_VERIFIED_COMPLETE" and t.job_id == saved.job_id
                for t in self.transitions
            ),
            "verified whole job",
            100,
        )
        self.wait(
            lambda: self.state.state == "Docked"
            and self.hardware.dock_contact
            and self.hardware.charging
            and self.state.reason_code == "DOCK_CHARGING_CONFIRMED",
            "return and measured charging",
            100,
        )
        assert not self.output.enable_blade and abs(self.hardware.blade_rpm) < 1
        field = json.loads((data / "map.json").read_text())
        profile = yaml.safe_load(source.read_text())
        metrics = verify_travel(
            self.physical_trace, field, SIM_FOOTPRINT, profile["parameters"]["mower_logic"]["tool_width"] / 2
        )
        (self.work / "measured-clearance.json").write_text(json.dumps(metrics, indent=2) + "\n")
        self.stop(recorder)
        metadata = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
        counts = {
            row["topic_metadata"]["name"]: row["message_count"]
            for row in metadata["topics_with_message_count"]
        }
        assert counts.get("/mission/transitions", 0) > 0 and counts.get("/hardware/status", 0) > 0, counts
        print(
            f"Job completed after mission restart at confirmed sample {saved.confirmed_index}. Dock charge verified."
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--artifacts", type=Path, required=True)
    parser.add_argument("--firmware", choices=("v1", "v2"), default="v2")
    parser.add_argument("--bridge", default="openmower-v1-bridge")
    parser.add_argument("--backend", choices=("fast", "gazebo"), default="fast")
    args = parser.parse_args()
    if args.firmware == "v1" and args.backend != "fast":
        parser.error("Choose the fast plant to simulate V1 serial devices.")
    args.artifacts.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    work = Path(tempfile.mkdtemp(prefix=f"{args.firmware}-{args.backend}-", dir=args.artifacts))
    print(f"Mission artifacts in {work}", flush=True)
    scenario = Scenario(work, args.firmware, args.bridge, args.backend)
    try:
        scenario.run()
    finally:
        for child in reversed(scenario.children.copy()):
            scenario.stop(child)
        scenario.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
