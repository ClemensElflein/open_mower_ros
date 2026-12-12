# OpenMower V1 bridge

Build and install the Linux C++20 bridge with plain CMake. The target uses the repository's pinned xbot framework and OpenMower service definitions. Initialize both submodules recursively. The xbot build requires Python with `venv`, its pinned code-generation packages, CMake and Boost headers. Builds with the default `BUILD_TESTING=ON` also build a native xbot client and require the framework's ASIO dependency.

```sh
git submodule update --init --recursive third_party/xbot_framework services
cmake -S native -B build/native -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
cmake --build build/native
cmake --install build/native
openmower-v1-bridge --config /etc/openmower/v1-bridge.conf
```

Use the effective configuration produced by OpenMower bringup. The bridge takes one `key=value` settings file. `board_port`, `left.port`, `right.port`, `wheel_distance_m` and `wheel_ticks_per_m` are required. The default xbot link and claimant address are both `127.0.0.1`. Set `bind_ip` and `client_ip` to explicit mower-internal IPv4 addresses for a dedicated link. `commissioned` defaults false. `enable_blade` independently defaults false. The bridge starts its zero-output and serial heartbeat loops before accepting movement. The mainboard uses 115200 baud and a five-second startup delay.

ESC types are `xesc_mini`, `xesc_2040` and `xesc_yfr4`. Reuse the model's hall table, temperature limits and current settings. The right motor defaults to inverted polarity. A VESC-compatible mini needs a calibrated `blade.motor_pole_pairs` value before it can produce measured blade RPM. The 2040 wire status has no RPM field, so it cannot authorize blade operation through this bridge. Leave `blade.port` unset for a drive-only setup. V1 reports the board firmware as unknown. Its separate V1 ESC service publishes raw ticks, fault codes, measured RPM and motor temperature when the fitted controller reports them.

The optional `gps_port` accepts a serial path, `tcp://hostname:port`, or `tcp://[IPv6]:port`. The bridge decodes UBX NAV-PVT and GGA, and forwards RTCM from the common GPS xbot service. The decoder tracks UBX time-of-week or NMEA UTC against a steady clock within each receiver connection. It drops repeats, reordered fixes, and queued epochs more than 350 ms behind the receiver clock, without resetting the clock from delayed packets. A serial reopen starts a new timing reference. Two consistently timed epochs can correct an initially queued read while the timing reference is provisional. The phase is established after correction or two timely advancing reads. The decoder waits up to 400 ms for matching NMEA GST before publishing a GGA position with unknown covariance. It forwards the capture time in the existing GPS transaction timestamp. The ROS 2 client projects that time from the bridge’s claim and heartbeat, including on a dedicated mower-internal link. Enable `gps_wheel_aiding` only for an ESF-capable UBX receiver with the calibrated `gps_wheel_tick_divisor` (legacy default 10). A single receiver position and course do not establish vehicle heading. Remote File/Sound, smart BMS and remote GPIO remain native V2 capabilities.

Native health records go to stdout as JSON for the process supervisor. The serial frame test runs without UDP. The full wire test needs an isolated environment that permits IPv4 loopback multicast. It starts the shipping bridge against pseudoterminals, then connects through generated xbot interfaces. It checks duty, wheel and blade feedback, a competing claimant, RTCM packet boundaries, UART loss, recovery without resuming an old target and an expired application heartbeat.

```sh
cmake -S native -B build/native-test
cmake --build build/native-test
ctest --test-dir build/native-test --output-on-failure
```

The V1 bridge and serial emulator share the mainboard and ESC packet formats in [`protocol/`](protocol/). The mainboard packet definitions are part of OpenMower and use the repository's GPL-3.0 license. The COBS implementation retains Christopher Baker's and Jacques Fortier's MIT notice. The xESC 2040 and YFR4 packet definitions come from xESC, with its Apache-2.0 license included in that directory. The VESC packet files retain their SoftBank and Michael T. Boulet notices and the licenses in each file.
