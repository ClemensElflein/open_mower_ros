# OpenMower V1 bridge

The Linux bridge connects the V1 mainboard, motor controllers and optional GNSS receiver to xbot.
[`mower_comms`](../ros2/src/mower_comms/README.md) is its ROS client.
The bridge runs without ROS. [ROS bringup](../ros2/docs/installation.md#v1-serial-bridge) normally starts it.

## Build and test

Use C++20, CMake, Boost headers and Python with `venv`.
The xbot build installs pinned code generation packages. Tests also need ASIO headers.
Run these commands from the repository root.

```sh
git submodule update --init --recursive third_party/xbot_framework services
cmake -S native -B build/native -DCMAKE_BUILD_TYPE=Release
cmake --build build/native
ctest --test-dir build/native --output-on-failure
```

The serial frame test runs without UDP. The full test needs isolated IPv4 loopback multicast.
It connects an xbot client to the bridge and virtual serial ports.
It checks motor feedback, competing claims, correction packets, serial loss, recovery and heartbeat expiry.
Recovery must discard the previous target.

## Run a separate bridge

Use `-DBUILD_TESTING=OFF` at configuration time to omit the test client.
For a separate service, install in a writable prefix. Use the reviewed settings from [mower setup](../ros2/docs/installation.md).
Set `start_v1_bridge:=false` in bringup to avoid a second bridge.

```sh
cmake --install build/native --prefix "$HOME/.local"
# In a ROS workspace, generate the settings file once.
ros2 run openmower_bringup mower_config render-v1 /etc/openmower/mower_params.yaml "$HOME/v1-bridge.conf"
"$HOME/.local/bin/openmower-v1-bridge" --config "$HOME/v1-bridge.conf"
```

The bridge reads one `key=value` file and writes JSON health records to standard output.
It starts with zero outputs and sends serial heartbeats before accepting movement.
The mainboard uses 115200 baud and a five-second startup delay.

| Setting | Meaning |
| --- | --- |
| `board_port`, `left.port`, `right.port` | Required serial devices. The right motor defaults to inverted polarity. |
| `wheel_distance_m`, `wheel_ticks_per_m` | Required wheel track and encoder calibration. |
| `bind_ip`, `client_ip` | Bridge and client IPv4 addresses. Both default to `127.0.0.1`. Use explicit addresses for a dedicated link. |
| `commissioned`, `enable_blade` | Independent controls. Both default to `false`. |
| `blade.port` | Omit for drive only. Verify the fitted controller's `blade.has_motor_temp` setting. |

### Motor controllers

Use the model's measured settings. Check the [configuration parser](src/config.cpp) for limits.

| ESC type | Requirements |
| --- | --- |
| `xesc_mini` | A VESC-compatible blade controller needs calibrated `blade.motor_pole_pairs` for measured RPM. |
| `xesc_yfr4` | Set current and circuit board temperature limits. |
| `xesc_2040` | Also set acceleration, motor temperature limits and eight hall table entries. It reports no RPM, so the bridge cannot authorize blade operation. |

The V1 ESC service reports ticks, faults, RPM and motor temperature when available.
The board firmware version remains unknown. Remote File/Sound, smart battery and remote GPIO services require V2.

### Receiver

`gps_port` accepts a serial path, `tcp://hostname:port` or `tcp://[IPv6]:port`.
The bridge reads UBX NAV-PVT and NMEA GGA. It forwards RTCM corrections from the xbot GPS service.
Use `gps_wheel_aiding` only with an ESF-capable UBX receiver and a calibrated `gps_wheel_tick_divisor` (default 10).

The decoder compares UBX time of week or NMEA UTC with a steady clock per connection.
It drops repeated or out-of-order fixes. It also drops fixes more than 350 ms behind the receiver clock.
A reopen resets the reference. Two consistent epochs can correct an initial queued read.
The reference becomes stable after correction or two timely advancing reads.
The decoder waits up to 400 ms for matching GST before reporting unknown GGA covariance.
The ROS client uses the xbot claim and heartbeat to convert capture time to its clock.

## Credits and licences

The V1 bridge and serial emulator share the mainboard and ESC packet formats in [`protocol/`](protocol/). The mainboard packet definitions are part of OpenMower and use the repository's GPL-3.0 license. The COBS implementation retains Christopher Baker's and Jacques Fortier's MIT notice. The xESC 2040 and YFR4 packet definitions come from xESC, with its Apache-2.0 license included in that directory. The VESC packet files retain their SoftBank and Michael T. Boulet notices and the licenses in each file.
