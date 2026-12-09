#!/usr/bin/env python3
"""Exercise the installed xbot client against simulated firmware on loopback."""

import argparse
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from openmower_interfaces.msg import ActuatorCommand, HardwareStatus
from openmower_interfaces.srv import AcknowledgeEmergency
from rclpy.qos import qos_profile_sensor_data


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--comms", help="Path to test build of mower_comms")
    parser.add_argument("--backend", choices=["fast", "gazebo"], default="fast")
    parser.add_argument("--artifacts", type=Path, required=True)
    opt = parser.parse_args()
    opt.artifacts.mkdir(parents=True, exist_ok=True)
    proc = []
    logs = []

    def launch(label, cmd):
        log = (opt.artifacts / (label + ".log")).open("wb")
        logs.append(log)
        proc.append(subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))

    with tempfile.TemporaryDirectory() as work:
        try:
            launch(
                "firmware",
                [
                    "ros2",
                    "launch",
                    "openmower_simulation",
                    "plant.launch.py",
                    "plant_backend:=" + opt.backend,
                ],
            )
            params = {
                "profile": "v2",
                "bind_ip": "127.0.0.1",
                "peer_ip": "127.0.0.1",
                "firmware_variant": "Simulation",
                "commissioned": "true",
                "enable_blade": "true",
                "enable_input": "false",
                "enable_bms": "false",
                "linear_mps_per_duty": "1.0",
                "angular_rps_per_duty": "1.0",
                "wheel_distance_m": "0.376",
                "wheel_ticks_per_m": "1600.0",
                "dock_contact_voltage": "5.0",
                "battery_low_voltage": "23.0",
                "battery_empty_voltage": "22.4",
                "battery_critical_low_voltage": "21.5",
                "battery_critical_high_voltage": "30.0",
                "battery_full_voltage": "28.0",
                "motor_hot_temperature": "70.0",
                "gps_absolute": "false",
                "emergency_latch_file": work + "/trip",
            }
            binary = [opt.comms] if opt.comms else ["ros2", "run", "mower_comms", "mower_comms"]
            launch(
                "comms",
                binary + ["--ros-args"] + [part for k, v in params.items() for part in ("-p", k + ":=" + v)],
            )
            rclpy.init()
            n = rclpy.create_node("wire_roundtrip_observer")
            hw, odom, wheel_twist = [], [], []
            wheel_odom = [] if opt.backend == "gazebo" else odom

            def set_hw(msg):
                hw[:] = [msg]

            def set_odom(msg):
                odom[:] = [msg]

            def set_wheel_twist(msg):
                wheel_twist[:] = [msg]

            n.create_subscription(HardwareStatus, "hardware/status", set_hw, qos_profile_sensor_data)
            n.create_subscription(Odometry, "simulation/observed_odom", set_odom, 10)
            if opt.backend == "gazebo":
                def set_wheel_odom(msg):
                    wheel_odom[:] = [msg]

                n.create_subscription(Odometry, "simulation/odom", set_wheel_odom, 10)
            n.create_subscription(TwistStamped, "hardware/twist", set_wheel_twist, qos_profile_sensor_data)
            pub = n.create_publisher(ActuatorCommand, "hardware/command", 1)
            ack = n.create_client(AcknowledgeEmergency, "hardware/acknowledge")

            def until(check, timeout, description):
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    if any(p.poll() is not None for p in proc):
                        raise RuntimeError("A simulated process exited; see local logs")
                    rclpy.spin_once(n, timeout_sec=0.03)
                    if check():
                        return
                current = (hw[0].fault_code, hw[0].emergency_reason, hw[0].online) if hw else None
                raise RuntimeError(f"Timed out waiting for {description}. Hardware observation {current}")

            until(
                lambda: hw and odom and hw[0].online and hw[0].emergency_known and not hw[0].emergency_active,
                35,
                "fresh physical feedback",
            )
            if hw[0].emergency_latched:
                assert ack.wait_for_service(timeout_sec=2)
                req = AcknowledgeEmergency.Request()
                req.session_id = hw[0].session_id
                future = ack.call_async(req)
                until(future.done, 4, "emergency acknowledgement")
                assert future.result().accepted, future.result().reason
            until(lambda: hw[0].drive_ready and not hw[0].emergency_latched, 10, "guarded drive readiness")
            first = odom[0].pose.pose.position.x
            token = hw[0].session_id
            until(lambda: pub.get_subscription_count() > 0, 5, "single command subscriber")
            seq = 1

            def publish_permit(speed=None, blade=False, blade_request=0, angular=0.0):
                nonlocal seq
                msg = ActuatorCommand()
                msg.header.stamp = n.get_clock().now().to_msg()
                msg.session_id = token
                msg.sequence = seq
                seq += 1
                msg.enable_drive = speed is not None or angular != 0.0
                if speed is not None:
                    msg.twist.linear.x = speed
                msg.twist.angular.z = angular
                msg.enable_blade = blade
                msg.blade_request_id = blade_request
                pub.publish(msg)

            def drive_until(speed, reached, timeout):
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline and not reached():
                    publish_permit(speed)
                    rclpy.spin_once(n, timeout_sec=0.025)
                    time.sleep(0.015)

            drive_until(-0.25, lambda: odom[0].pose.pose.position.x < first - 0.15, 4)
            assert odom[0].pose.pose.position.x < first - 0.15, "No measured reverse motion"
            until(lambda: abs(odom[0].twist.twist.linear.x) < 0.015, 3, "independent deadline stop")
            travel = first - odom[0].pose.pose.position.x
            assert not hw[0].dock_contact and not hw[0].charging
            power_id = seq

            def blade_feedback(blade, request, evidence):
                publish_permit(blade=blade, blade_request=request)
                return hw[0].blade_request_id == request and hw[0].blade_request_state == evidence

            until(lambda: blade_feedback(True, power_id, HardwareStatus.BLADE_POWER_SENT) and
                  hw[0].blade_rpm_after_power and abs(hw[0].blade_rpm) > 700, 5,
                  "RPM measured after a correlated blade transmission")
            rest_id = seq
            neutral_since = time.monotonic()
            until(lambda: blade_feedback(False, rest_id, HardwareStatus.BLADE_REST_CONFIRMED), 20,
                  "correlated standstill after the watchdog")
            assert time.monotonic() - neutral_since > 13
            assert abs(hw[0].blade_rpm) < 1

            drive_until(0.10, lambda: hw[0].dock_contact and hw[0].charging, 8)
            assert hw[0].dock_contact and hw[0].charging, "Charger feedback absent on physical return"
            assert not hw[0].blade_feedback_valid or abs(hw[0].blade_rpm) < 1

            def turning(rate):
                publish_permit(angular=rate)
                if not wheel_twist or not wheel_odom:
                    return False
                measured = wheel_twist[-1].twist.angular.z
                source_rate = wheel_odom[0].twist.twist.angular.z
                return measured * rate > 0.1 and abs(measured - source_rate) < 0.08

            for rate in (0.55, -0.55):
                until(lambda: turning(rate), 5, f"calibrated wheel yaw at turn command {rate}")
            print(
                f"{opt.backend}: measured reverse travel {travel:.3f} m, expired drive stopped, blade standstill, dock contact, charging and calibrated turns verified"
            )
        finally:
            if rclpy.ok():
                rclpy.shutdown()
            for p in reversed(proc):
                if p.poll() is None:
                    os.killpg(p.pid, signal.SIGINT)
            for p in proc:
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait()
            for log in logs:
                log.close()


if __name__ == "__main__":
    main()
