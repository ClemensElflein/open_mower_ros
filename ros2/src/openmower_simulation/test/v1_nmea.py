"""Verify NMEA coordinates, timing and quality through the simulated V1 serial receiver and bridge."""

import argparse
from datetime import datetime, timezone
from functools import reduce
import math
from operator import xor
import os
from pathlib import Path
import re
from select import select
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistWithCovarianceStamped
from openmower_interfaces.msg import GnssCourse, GnssHeading, LocalizationStatus
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_srvs.srv import SetBool
import yaml

from physics_startup import running


def wait(node, predicate, description, timeout=15):
    """Process ROS observations until the requested condition holds or times out."""
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert predicate(), description


def set_gps(node, enabled):
    """Select a good or degraded receiver fix in the simulator."""
    client = node.create_client(SetBool, "simulation/gps_good")
    try:
        assert client.wait_for_service(timeout_sec=5)
        result = client.call_async(SetBool.Request(data=enabled))
        wait(node, result.done, "simulated GPS quality reply")
        assert result.result().success
    finally:
        node.destroy_client(client)


def sentences(fd, quality):
    """Validate the serial frames and collect GGA and GST for the requested quality."""
    buffer = b""
    gga = {}
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        if not select([fd], [], [], 0.1)[0]:
            continue
        buffer += os.read(fd, 4096)
        while b"\n" in buffer:
            line, _, buffer = buffer.partition(b"\n")
            assert line.startswith(b"$") and line.endswith(b"\r"), line
            payload, checksum = line[1:-1].split(b"*")
            assert len(checksum) == 2 and int(checksum, 16) == reduce(xor, payload, 0), line
            fields = payload.decode("ascii").split(",")
            assert re.fullmatch(r"\d{6}\.\d{3}", fields[1]), fields
            if fields[0] == "GPGGA" and fields[6] == str(quality):
                gga[fields[1]] = fields
            elif fields[0] == "GPGST" and fields[1] in gga:
                return gga[fields[1]], fields
            else:
                assert fields[0] in ("GPGGA", "GPGST"), fields
    raise AssertionError(f"Did not receive GGA quality {quality} paired with GST")


def coordinate(value, hemisphere, width):
    """Check NMEA precision and convert a hemisphere coordinate to signed degrees."""
    assert re.fullmatch(rf"\d{{{width + 2}}}\.\d{{7}}", value), value
    return (-1 if hemisphere in ("S", "W") else 1) * (int(value[:width]) + float(value[width:]) / 60)


def verify_serial(node, work):
    """Check position, time and uncertainty on the emulated receiver port."""
    path = work / "receiver.conf"
    log = work / "serial.log"
    latitude, longitude = -33.12345671, -70.45678912
    with running(log, "ros2", "run", "openmower_simulation", "serial_emulator", "--ros-args",
                 "-p", f"bridge_config:={path}", "-p", "gps_nmea:=true",
                 "-p", f"datum_lat:={latitude}", "-p", f"datum_long:={longitude}"):
        wait(node, lambda: "V1_SERIAL_READY" in log.read_text(), "serial receiver path")
        config = dict(line.split("=", 1) for line in path.read_text().splitlines())
        port = os.open(config["gps_port"], os.O_RDONLY | os.O_NONBLOCK)
        try:
            fixed, gst = sentences(port, 4)
            assert fixed[3] == "S" and fixed[5] == "W", fixed
            assert abs(coordinate(fixed[2], fixed[3], 2) - latitude) < 1e-8
            assert abs(coordinate(fixed[4], fixed[5], 3) - longitude) < 1e-8
            assert tuple(map(float, gst[6:9])) == (0.02, 0.02, 0.03), gst
            observed = datetime.strptime(fixed[1], "%H%M%S.%f").time()
            utc = datetime.now(timezone.utc)
            skew = (datetime.combine(utc.date(), observed, timezone.utc) - utc).total_seconds()
            assert abs(math.remainder(skew, 86400)) < 5, fixed
            set_gps(node, False)
            degraded, gst = sentences(port, 5)
            assert degraded[1] != fixed[1] and tuple(map(float, gst[6:9])) == (1.0, 1.0, 1.0)
        finally:
            os.close(port)


def verify_bridge(node, work, bridge):
    """Verify ROS fix covariance and the absence of unsupported direction data."""
    share = Path(get_package_share_directory("openmower_bringup"))
    cfg = yaml.safe_load((share / "config" / "simulation.yaml").read_text())
    cfg["firmware"].setdefault("services", {}).setdefault("gps", {})["protocol"] = "NMEA"
    config = work / "simulation.yaml"
    config.write_text(yaml.safe_dump(cfg))
    fixes, course, headings, velocity, localization = [], [], [], [], []
    node.create_subscription(LocalizationStatus, "localization/status", localization.append, qos_profile_sensor_data)
    for msg, topic, samples in ((NavSatFix, "fix", fixes), (GnssCourse, "gnss_course", course),
                                (GnssHeading, "gnss_heading", headings),
                                (TwistWithCovarianceStamped, "gnss_velocity", velocity)):
        node.create_subscription(msg, f"hardware/{topic}", samples.append, qos_profile_sensor_data)

    def fixed():
        """Wait for a corrected fix from the serial bridge."""
        return (fixes and fixes[-1].status.status == NavSatStatus.STATUS_GBAS_FIX and
                localization and localization[-1].position_valid)

    with running(work / "mower.log", "ros2", "launch", "openmower_bringup", "mower.launch.py",
                 f"config:={config}", f"data_dir:={work / 'data'}", "simulation_firmware:=v1",
                 f"v1_bridge_binary:={bridge}", "start_gateway:=false", "start_mission:=false",
                 "start_diagnostics:=false"):
        wait(node, fixed, "fixed NMEA GGA/GST through V1 bringup", 25)
        fix = fixes[-1]
        assert abs(fix.latitude - 50.0) < 1e-6 and abs(fix.longitude - 9.0) < 1e-6
        assert math.isclose(fix.position_covariance[0], 0.02**2, rel_tol=1e-5)
        assert math.isclose(fix.position_covariance[8], 0.03**2, rel_tol=1e-5)
        set_gps(node, False)
        wait(node, lambda: fixes[-1].status.status == NavSatStatus.STATUS_FIX and
             not localization[-1].position_valid, "float stops navigation fix")
        assert math.isclose(fixes[-1].position_covariance[0], 1.0, rel_tol=1e-5)
        set_gps(node, True)
        wait(node, fixed, "fixed NMEA navigation position recovered")
        assert not course and not headings and not velocity


def main():
    """Check raw receiver output and the same protocol through the V1 bridge."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--artifacts", required=True, type=Path)
    parser.add_argument("--bridge", default="openmower-v1-bridge")
    args = parser.parse_args()
    args.artifacts.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix="v1-nmea-", dir=args.artifacts))
    rclpy.init()
    node = rclpy.create_node("v1_nmea_check")
    try:
        verify_serial(node, work)
        verify_bridge(node, work, args.bridge)
        print(f"V1 NMEA fixed, degraded and recovered position verified with serial and ROS evidence in {work}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
