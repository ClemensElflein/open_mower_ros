"""Verify firmware telemetry and live GGA on isolated loopback."""

import argparse
import contextlib
import functools
import math
import operator
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import threading
import time

import rclpy
from openmower_interfaces.msg import GnssHeading, HardwareTelemetry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String


def child(stack, command, path):
    with path.open("w") as log:
        proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def stop():
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=5)

    stack.callback(stop)
    return proc


def args(parameters):
    return ["--ros-args"] + [part for key, value in parameters.items() for part in ("-p", f"{key}:={value}")]


def caster_line(listening, received):
    with listening.accept()[0] as connection:
        connection.settimeout(20)
        request = b""
        while b"\r\n\r\n" not in request:
            chunk = connection.recv(4096)
            if not chunk:
                return
            request += chunk
        connection.sendall(b"ICY 200 OK\r\n")
        line = b""
        while b"\r\n" not in line:
            chunk = connection.recv(4096)
            if not chunk:
                return
            line += chunk
        received.append(line.split(b"\r\n", 1)[0].decode("ascii"))


def position(sentence):
    assert sentence.startswith("$GPGGA,")
    body, checksum = sentence[1:].split("*")
    assert functools.reduce(operator.xor, body.encode("ascii"), 0) == int(checksum, 16)
    fields = body.split(",")

    def coordinate(formatted, direction, width):
        value = int(formatted[:width]) + float(formatted[width:]) / 60
        return -value if direction in ("S", "W") else value

    return coordinate(fields[2], fields[3], 2), coordinate(fields[4], fields[5], 3), float(fields[9])


def wait(predicate, node, proc, path, seconds=17):
    until = time.monotonic() + seconds
    while not predicate() and time.monotonic() < until:
        assert proc.poll() is None, f"Firmware test process exited. Logs in {path}"
        rclpy.spin_once(node, timeout_sec=0.04)
    assert predicate(), f"Did not receive expected wire data. Logs in {path}"


def test_v2(profile, wire, comms, ntrip, path):
    absolute = profile == "absolute"
    with contextlib.ExitStack() as stack:
        node = rclpy.create_node(f"v2_{profile}_observer")
        stack.callback(node.destroy_node)
        fixes, headings, gga, telemetry, uplink = [], [], [], [], []
        node.create_subscription(NavSatFix, "hardware/fix", fixes.append, qos_profile_sensor_data)
        node.create_subscription(GnssHeading, "hardware/gnss_heading", headings.append, qos_profile_sensor_data)
        node.create_subscription(String, "hardware/gga", lambda msg: gga.append(msg.data), 5)
        node.create_subscription(
            HardwareTelemetry, "hardware/telemetry", telemetry.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        if not absolute:
            listener = stack.enter_context(socket.socket())
            listener.bind(("127.0.0.1", 0))
            listener.listen(1)
            listener.settimeout(20)
            threading.Thread(target=caster_line, args=(listener, uplink), daemon=True).start()
            child(stack, ntrip + args({
                "host": "127.0.0.1", "port": listener.getsockname()[1], "mountpoint": "fixture",
                "gga_send_interval_sec": 1.0, "send_initial_gga": "true",
            }), path / "ntrip.log")
        firmware = child(stack, wire + args({"dock_x": 50.0, "dock_y": 12.0, "dock_yaw": 0.4}),
                         path / f"{profile}-firmware.log")
        supervisor = child(stack, comms + args({
            "profile": "v2", "gps_absolute": str(absolute).lower(), "gps_datum_set": "true",
            "gps_datum_lat": 50.0, "gps_datum_lon": 9.0, "gps_datum_height": 130.0,
            "battery_low_voltage": 23.0, "battery_empty_voltage": 22.4, "battery_full_voltage": 28.0,
            "battery_critical_low_voltage": 21.5, "battery_critical_high_voltage": 30.0,
            "emergency_latch_file": path / "latch",
        }), path / f"{profile}-comms.log")

        await_wire = functools.partial(wait, node=node, proc=supervisor, path=path)
        await_wire(lambda: telemetry and telemetry[-1].left_esc.status_valid and
                   telemetry[-1].right_esc.status_valid and telemetry[-1].charger.available)
        msg = telemetry[-1]
        assert math.isnan(msg.left_esc.rpm) and not msg.left_esc.ticks_valid
        assert msg.mower_esc.running_valid and not msg.mower_esc.running and msg.mower_esc.rpm == 0.0
        assert msg.charger.battery_voltage > 0 and math.isnan(msg.charger.charger_input_current)
        assert not msg.bms.available and math.isnan(msg.bms.voltage)
        if absolute:
            await_wire(lambda: bool(fixes and headings and any(gga)))
            heading = headings[-1]
            assert heading.header.frame_id == "map"
            assert any(row.header.stamp == heading.header.stamp for row in fixes)
            # At 50 N, 12 E, the UTM zone 32 grid converges east of the central meridian.
            gamma = math.atan(math.tan(math.radians(3.0)) * math.sin(math.radians(50.0)))
            assert math.isclose(heading.yaw_rad, 0.4 + gamma, abs_tol=0.0001)
            assert math.isclose(heading.variance_rad2, 0.03 ** 2)
            assert position(next(row for row in gga if row)) == (50.0, 12.0, 0.0)
        else:
            await_wire(lambda: bool(uplink))
            lat, lon, alt = position(uplink[0])
            assert 50.00010 < lat < 50.00012 and 9.00068 < lon < 9.00072 and alt == 130.0, uplink
            assert not headings
        os.killpg(firmware.pid, signal.SIGINT)
        firmware.wait(timeout=5)
        await_wire(lambda: not telemetry[-1].left_esc.status_valid and not telemetry[-1].charger.available, seconds=7)
        assert math.isnan(telemetry[-1].mower_esc.rpm) and math.isnan(telemetry[-1].charger.battery_voltage)


def test_v1(serial, bridge, comms, path):
    with contextlib.ExitStack() as stack:
        node = rclpy.create_node("v1_telemetry_observer")
        stack.callback(node.destroy_node)
        telemetry = []
        node.create_subscription(
            HardwareTelemetry, "hardware/telemetry", telemetry.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        config = path / "v1-bridge.conf"
        fixture = child(stack, serial + args({"bridge_config": config}), path / "v1-firmware.log")
        wait(lambda: "V1_SERIAL_READY" in (path / "v1-firmware.log").read_text(),
             node, fixture, path, seconds=8)
        native = child(stack, [bridge, "--config", str(config)], path / "v1-bridge.log")
        supervisor = child(stack, comms + args({
            "profile": "v1", "enable_gps": "true", "wheel_distance_m": 0.376, "wheel_ticks_per_m": 1600.0,
            "emergency_latch_file": path / "v1-latch",
        }), path / "v1-comms.log")
        wait(lambda: telemetry and telemetry[-1].left_esc.fault_valid and telemetry[-1].right_esc.fault_valid and
             telemetry[-1].mower_esc.running_valid and telemetry[-1].charger.available, node, supervisor, path)
        msg = telemetry[-1]
        assert msg.left_esc.ticks_valid and msg.right_esc.ticks_valid
        assert msg.left_esc.temperature_motor > 0 and math.isnan(msg.left_esc.rpm)
        assert msg.mower_esc.rpm == 0.0 and not msg.mower_esc.running
        assert msg.charger.battery_voltage_adc > 0 and math.isnan(msg.charger.battery_voltage)
        assert not msg.bms.available and math.isnan(msg.bms.voltage)
        os.killpg(native.pid, signal.SIGINT)
        native.wait(timeout=5)
        wait(lambda: not telemetry[-1].left_esc.status_valid and not telemetry[-1].charger.available,
             node, supervisor, path, seconds=7)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wire")
    parser.add_argument("--comms")
    parser.add_argument("--ntrip")
    parser.add_argument("--serial")
    parser.add_argument("--bridge")
    parser.add_argument("--artifacts", type=Path)
    opt = parser.parse_args()
    wire = [opt.wire] if opt.wire else ["ros2", "run", "openmower_simulation", "wire_emulator"]
    comms = [opt.comms] if opt.comms else ["ros2", "run", "mower_comms", "mower_comms"]
    ntrip = [opt.ntrip] if opt.ntrip else ["ros2", "run", "openmower_ntrip", "ntrip_node"]
    serial = [opt.serial] if opt.serial else ["ros2", "run", "openmower_simulation", "serial_emulator"]
    if opt.artifacts:
        opt.artifacts.mkdir(parents=True, exist_ok=True)
    path = Path(tempfile.mkdtemp(prefix="v2-telemetry-", dir=opt.artifacts))
    rclpy.init()
    try:
        for mode in ("absolute", "local"):
            test_v2(mode, wire, comms, ntrip, path)
        if opt.bridge:
            test_v1(serial, opt.bridge, comms, path)
        print(f"Firmware telemetry and live GGA verified. Logs in {path}")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
