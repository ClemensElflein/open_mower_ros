# ROS 2 release qualification

[Build and test](docs/development.md) · [Hardware setup](docs/installation.md) · [Recorded map tests](test/maps/README.md)

> [!IMPORTANT]
> **Physical qualification remains open.** Simulation checks software behavior.
> Qualify each combination of mower, board, firmware, motor controllers, receiver, software revision and configuration.
> Repeat the tests for the release revision.

## Field gates

| Test | Record before release |
| --- | --- |
| Target computer | Native ARM64 build and boot on the target Pi and OS. Record image digest, device permissions, idle and mowing memory and CPU use, transform discovery, sensor rates and latency under load. Test power loss, restart and rollback. |
| Bench with blade physically isolated | Record component IDs, revisions, configuration units, motor direction, blade feedback capability, charge current and voltage limits. Measure independent stop times for stop, lift, bump, communication loss and process death. Verify RTCM delivery at the receiver. |
| Physical controls | Verify the panel, target phones, manual controls and any perimeter receiver against the same mission transitions. Record board, driver and app versions. |
| Controlled lawn | Measure position, heading and tracking errors. Check loss and reacquisition of the fix. Measure cut coverage, overlap, obstacle and boundary clearance, and stopping distance. Repeat dock approaches. Verify contact and charging. Keep the limits with the model profile. |
| Optional telemetry | Confirm independent operators, access logs, retention and opt-out on the [deployed service](src/openmower_diagnostics/TELEMETRY.md). The mower can operate at `NONE`. A transformed FULL map can identify a garden. |

During a change of installation, stop the old writer and independently disable actuators.
Verify release of serial devices and xbot claims. Select the intended data volume.
Keep the physical emergency latch outside restored snapshots.

## Read the test results

[`test-workspace BUILD_DIRECTORY all`](tools/test-workspace) builds the V1 bridge and ROS packages, then runs tests with the installed executables.
CI separates the build and test stages for network isolation.
The [workflow](../.github/workflows/ros2-simulation.yaml) also tests the packaged image and clients.
Release tags, manual runs and failures retain full qualification artifacts for 30 days.

| Under `artifacts/` | Evidence to inspect |
| --- | --- |
| `results/` | Source revision, standalone bridge JUnit results, saved-map checks and colcon summary. |
| `mission/` | Bounded MCAP, logs, configuration, map, checkpoint, blade travel, clearance and measured stop time. Verify stop before restart, matching job, plan, segment and sample, then explicit resume. |
| `mission-outlines/`, `mission-fill/` | [Compare swept paths with the original geometry](docs/development.md#inspect-the-driven-paths-and-mowing-coverage). Check every segment and the fixed five-pass target. |
| `real-maps/`, `gazebo-maps/`, `lawn-tests/` | Verify each start separately. Four passes alone cannot establish dock clearance. Inspect `drive_error` in `measured-clearance.json` after a failure. |
| `wire-telemetry/`, `v1-nmea/`, `v1-heading/` | Check serial checksum, coordinates, UTC, quality, loopback NTRIP, fix loss, silence, stationary reacquisition and heading. |
| `operator-recording/`, `localization/` | Check snapshots, isolated replay and clocks. Compare the xbot reference estimator with `robot_localization` on identical inputs. A default change requires field data. |

### Release checks

- **Firmware.** Test the [released V2 interfaces](src/mower_comms/README.md#v2-compatibility) and [standalone V1 bridge](../native/README.md).
  Verify panel state, selected area, charging registers, absolute and local positions, timestamps and independent expiry of motor and power readings.
  Test UBX and NMEA with live GGA. Check [V2 issue 96](https://github.com/xtech/fw-openmower-v2/issues/96) on the installed firmware.
  V1 RELPOSNED support is retired. A blade controller without measured RPM permits only blade-off tests.
- **Mission.** Exercise panel, app and ROS commands, recording, skips, interruptions, rain, docking and configured blade reversal.
  Check footprint clearance and infeasible settings. A changed Slic3r plan version after corner splitting requires review and an explicit area restart.
  Keep the original geometry for preview.
- **Installation and clients.** Check schema 3 settings, invalid input and private backup restore.
  Verify map, policy, checkpoints, history, owner settings, recording buttons and [Home Assistant automations](src/openmower_gateway/README.md#local-client-acceptance).
- **Distribution.** Start each architecture image with an empty persistent simulation volume.
  Test supervision, standstill, explicit restart authorization, diagnostics and recording outside the source checkout.

## Historical measurements

These x86_64 results apply only to the listed runs.
They provide comparison data for a new qualification.

### 11 December 2026

| Revision | Result |
| --- | --- |
| `7d481f708aa26e5c92aaaa89a8592951b5462a03` | Lyrical, Jetty and Fields2Cover. Colcon reported 215 tests across 14 packages. Both native tests passed on a ROS-free host and in the image. Six outline segments, 17.57 m blade travel, 0.172 m minimum obstacle clearance. |
| `af5a050` | 239 tests. Six complete missions returned to charge. Five-pass fill covered 1.453 of 5.33 m², 96.1% of the planned swath and all 0.825 m² of the fixed target. Outline coverage reached 99.3% with 0.174 m clearance. |
| `a374438` | 269 tests, 16 saved-map checks and two native tests. Six missions returned to charge. Fill reached 96.06% of the plan and all of the fixed target. Six outline segments with 0.173 m clearance. App, owner console, image and Gazebo GUI checks passed. |

Each colcon run had zero errors and failures. The skipped Home Assistant case passed separately.
Home Assistant 2026.11.3 retained entity identities and automation with HACS 0.6.3.
At `7d481f708a`, Chrome verified settings and consent changes.
The unprivileged amd64 image started with zero motion permits and retained the map.

**Mission process loss at `7d481f708a`**

| Firmware | Plant | GNSS | Mission process killed | Blade at kill (RPM) | Time to measured standstill (s) | Restored path sample |
|---|---|---|---|---:|---:|---:|
| V1 | Fast plant | NMEA | After a verified pause | 0 | 0.100 | 2 |
| V1 | Gazebo Jetty | UBX | During a verified cut | 3250 | 0.800 | 6 |
| V2 | Fast plant | NMEA | During a verified cut | 3250 | 0.801 | 6 |
| V2 | Gazebo Jetty | UBX | After a verified pause | 0 | 0.100 | 2 |

Each run restored the saved job and confirmed sample.
After `Resume`, the mower verified its cut, dock contact and charging.
NMEA tests require new displacement-based heading and a matching RTK fix after resume and before dock contact.
The longer test lawn permits the necessary heading baseline.
UBX tests check the receiver's directional data.

### Timing observations to repeat

| Observation | Follow-up |
| --- | --- |
| A slow transform delayed Nav2 startup. All 822 commands disabled drive and blade. | Measure transform discovery and worst-case sensor latency on the Pi. |
| A checkpoint write blocked callbacks for 1.74 s after blade rest. | Regression tests inject delayed and failed writes. Verify feedback during the write and fresh rest after it. |
| A concurrent V2 run lost an undock acknowledgement. The server reported an unknown ID. All 2600 permits inhibited motion. | Cause unresolved. Test action delivery under load. Require terminal status for the saved ID, including ambiguous cancellation. See [recovery](src/openmower_mission/README.md#stopped-server-recovery). |
| At `2ef14dc`, V1 stayed parked for 14.5 s after five Nav2 nodes became active. All 447 commands inhibited motion. Four later starts received readiness within 40 ms. | The original trace lacked service replies. Inspect [readiness observations](src/openmower_diagnostics/README.md#check-a-fault). A separate initial pause lacked a rejection reason. The fixture now captures the receipt and passed five action-result scenarios. |
| One V1 receiver test got fewer than 317 RTCM bytes within 500 ms. Three reruns received both chunks on time. | Cause unresolved. Check byte count and prefix at the receiver. |

Other regressions include charging loss with continued contact, stale rotation while parked, delayed action results and a permit during hardware polling.

### 12 December 2026

A fresh locked Pixi build covered all 14 packages.
Bridge, NMEA recovery, released V2, estimator, mission, panel, gamepad, MQTT and recording tests passed across the initial run and serial retries.
The app decoded broker samples and sent joystick packets. The restart test used HACS 0.6.3.

The [starter garden](test/maps/starter-garden/map.json) loaded six lawns, four access areas, eight obstacles and one dock without raster warnings.
At the station the chassis extended 0.093 m² outside the drive area in the fast model and 0.148 m² in Gazebo.
Only the direct blade-off dock legs allow this [boundary crossing](docs/starter-garden-clearance.png).

Slic3r planned 215 cut segments. The swath covered 70.19 of 149.58 m², counting overlaps once.
The 0.22 m deck could reach about 70.38 m².
The mowing inset included 13 cm for tracking error, giving 50.2 cm on the fast model and 60.9 cm in Gazebo.

| Start | Backend | Verified passes | Measured overlap with those passes | Minimum gap |
|---|---|---:|---:|---:|
| Dock | [Gazebo](docs/starter-garden-dock-run.png) | 4 | 1.073 of 1.122 m² (95.6%) | 21.3 cm |
| Dock | Fast | 3 | 1.164 of 1.209 m² (96.3%) | 22.3 cm |
| Lawn | [Gazebo](docs/starter-garden-gazebo.png) | 4 | 1.072 of 1.122 m² (95.6%) | 22.2 cm |
| Lawn | [Fast](docs/starter-garden-drive.png) | 3 | 1.162 of 1.209 m² (96.1%) | 22.3 cm |

The gap measures chassis clearance during mapped travel.
Both recorded V2 dock starts reached *Liegefläche* and returned to charge.
Lawn starts stopped on the lawn. These runs verified selected passes only.
Full-property mowing, physical commissioning, Pi runtime, field recordings and live telemetry remain open.
