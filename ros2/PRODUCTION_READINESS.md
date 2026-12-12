# ROS 2 production qualification plan

Qualification applies to a combination of mower model, board revision, firmware, ESC, receiver, software revision and configuration. Simulated evidence covers software behavior. The field gates below remain open until measured on the target hardware.

## Implementation and evidence

| Work | Acceptance |
|---|---|
| V1 and V2 hardware | Build the V1 bridge independently of ROS. Exercise actual firmware wire formats. Check absolute and local GNSS, capture time, qualified heading, live rover GGA, panel state and area, charging registers, and independently expiring ESC and power readings. Unknown or absent measurements remain unknown. |
| Mission and navigation | Exercise the guarded command service through the panel, apps and ROS. Compare recording, skips, interruptions, rain, docking, and configured reversible blade behavior. Verify original sample identity and measured blade feedback during recovery. Use the actual footprint and report infeasible saved settings. Run at least one full cutting scenario with outlines. |
| Configuration and clients | Create a schema 3 installation, check invalid settings and restore a private backup. Verify the saved mission policy, map, checkpoints and history. Exercise the current app, owner settings, guarded recording buttons and existing Home Assistant automations. |
| Distribution and operations | Build a runnable image locally and on the architecture matrix. Start with an empty, persistent simulation directory. Exercise crash supervision with the normal entry point, observe stopped hardware, and require explicit authorization to move again. Test the installed operator and recording tools outside a source checkout. |
| Simulation and CI | Use production communications on each simulated wire. Exercise fast serial V1 and xbot V2, Gazebo contact, outline mowing, obstacle clearance, failure handling and restart. Keep actuator observations, MCAP, process logs, resolved configuration and completion assertions. |

Use the build and runtime checks in the [operator guide](README.md). Stop the outgoing writer, independently inhibit the actuators, verify released serial and xbot claims, and select the intended data volume. Keep the physical stop latch outside all restored data snapshots.

## Runtime choices

- The V1 bridge is a standalone C++ xbot service provider. Its ROS 2 client and the physical V2 client share the hardware API. V1 RELPOSNED support is retired. A V1 blade ESC without usable measured RPM supports the explicit blade-off test.
- The V2 wire fixtures exercise the released unified mower firmware tags `v1.4.0`, `v1.4.1`, `v1.4.2`, `v1.4.3` and `v1.5.0`, alongside the pinned newer service definitions. Configure the board variant for Yard Force releases. An older smart BMS can repeat retained readings, so a v1.4.x mower requires current board power evidence. The blade-less xBot is outside the mower motion qualification. [Firmware compatibility and commissioning](src/mower_comms/README.md)
- Both UBX and NMEA use the firmware’s current position and reported quality, including for live NTRIP GGA. Exercise loss, unchanged stationary coordinates and reacquisition on the selected receiver. Older V2 NMEA firmware can repeat a cached fix. The upstream report tracks that physical qualification dependency. [V2 firmware issue 96](https://github.com/xtech/fw-openmower-v2/issues/96)
- The xbot estimator remains the positioning authority. CI measures the reference and the `robot_localization` candidate on the same input. A change of default requires representative field data.
- Slic3r remains the default pivot-capable coverage provider. It splits sharp corners at their actual coordinates so the mower can stop the blade and align there. The plan version changes. An older stored Slic3r job needs operator review and an explicit area restart. Original map geometry remains available for preview. Community planners can use the typed `PlanCoverage` action. Fields2Cover currently supports straight swaths. [Planner and controller interfaces](src/openmower_navigation/README.md)
- YASMIN drives the mission chart. The hardware panel, MQTT clients and mower logic use one guarded command API. A process restart restores confirmed progress and requires a separate valid motion command. The first stored dock remains the default until an operator changes it. External perimeter drivers retain their documented interface. [Mission statechart and extension guide](src/openmower_mission/README.md)
- MQTT remains the deployed app and Home Assistant transport. State, observations and commands use typed ROS 2 interfaces internally. CI exercises the pinned editable clients and an actual Home Assistant installation with an existing entity registry and automation. Local recording and the owner broker operate independently of optional project telemetry. [Gateway contracts](src/openmower_gateway/README.md)

## Reading the local qualification result

The normal test entry point is `ros2/tools/test-workspace BUILD_DIRECTORY all`. It builds the standalone bridge and ROS packages, runs package tests, then launches each scenario using the installed executables. The release workflow also boots the packaged image and tests editable client sources against a captured broker exchange. Release and manually requested CI runs retain qualification artifacts for 30 days.

- `artifacts/results` records the source revision, standalone bridge JUnit results and colcon summary.
- Each `artifacts/mission` run contains a bounded MCAP, process logs, map, checkpoint, and `measured-clearance.json`. The latter reports blade travel, chassis clearance, and the measured stop after mission process loss. The energized cases kill the mission during a confirmed cut on V1 with Gazebo and V2 with the fast plant, before any pause. Both require stop before supervisor respawn, recovery of the saved job, plan, segment and sample, and a separate resume command.
- `artifacts/mission-outlines` exercises both the outside of a notched lawn and the inside obstacle. The oracle checks the swept footprint against the original geometry and requires a verified cut event for every planned cutting segment.
- `artifacts/mission-fill` records five adjacent cutting passes. At least 95% of a fixed 0.825 m² interior must fall within the swath confirmed by chassis motion and blade RPM. Every mission directory contains the plan, driven path and coverage measurements in `mowing-path.png` and `mowing-coverage.json`. GitHub Actions also publishes these small reports on pull requests. [Viewing the simulator and reports](README.md#inspect-the-driven-paths-and-mowing-coverage)
- `artifacts/wire-telemetry` includes standalone GNSS, real NTRIP exchange on loopback, RTK acquisition, no-fix, silence and stationary reacquisition. `artifacts/operator-recording` covers snapshots, clock-correct playback and observation isolation.
- The four firmware/backend recovery missions select NMEA on the fast plant and UBX in Gazebo. The outline and five-pass fill missions both use UBX on the V2 fast plant. Each run counts qualified fixes and records whether the receiver supplied directional evidence. V1 serial NMEA gets a separate raw checksum, coordinate, UTC and quality test in `artifacts/v1-nmea`.

## Earlier qualification runs on 11 December 2026

These results describe the source revisions listed below. A release must qualify its own revision.

On x86_64, source `7d481f708aa26e5c92aaaa89a8592951b5462a03` passed the complete `test-workspace all` run on isolated loopback with ROS 2 Lyrical, Gazebo Jetty and Fields2Cover enabled. Colcon reported 215 tests across 14 packages, zero errors, zero failures and one skip. The skipped case ran separately against the released Home Assistant integration. The standalone V1 bridge passed both native tests on a ROS-free host and in the ROS build image.

| Firmware | Plant | GNSS | Mission process killed | Blade at kill (RPM) | Time to measured standstill (s) | Restored path sample |
|---|---|---|---|---:|---:|---:|
| V1 | Fast plant | NMEA | After a verified pause | 0 | 0.100 | 2 |
| V1 | Gazebo Jetty | UBX | During a verified cut | 3250 | 0.800 | 6 |
| V2 | Fast plant | NMEA | During a verified cut | 3250 | 0.801 | 6 |
| V2 | Gazebo Jetty | UBX | After a verified pause | 0 | 0.100 | 2 |

Each run restored the job, plan, segment and last confirmed sample. After an explicit Resume, each mower verified its cut and returned to measured dock contact and charging. The separate outline run verified all six cutting segments around the lawn and its raised bed. The simulated blade travelled 17.57 m. Minimum clearance between the moving chassis and the obstacle was 0.172 m.

The modern app passed its schema and generated RPC checks. Home Assistant 2026.11.3 retained its entity identities and existing automation with the official OpenMower HACS 0.6.3 release. In Chrome, the owner console applied, saved and restored settings. It also displayed the sharing previews and handled consent downgrade and revocation. The packaged amd64 image `openmower-mower:7d481f708a` started unprivileged with zero motion permits and retained the simulation map across container runs.

Regression tests cover charging ending while the stationary mower still touches the dock, a stale rotation estimate while parked, delayed or missing action results, and a fresh permit arriving during the hardware status poll. The mission queries the original goal ID. When its result remains unavailable, the mission retains confirmed mowing progress and requires an explicit Resume. In a separate startup under load, the Nav2 costmap waited for its map transform. All 822 recorded actuator commands inhibited the drive and blade. Include transform discovery and worst-case sensor-to-estimator delay in the Pi timing measurements.

The qualification workstation keeps the JSON measurements, MCAP files and logs in `.ros2-work/production/qualification-7d481f708a/artifacts`. The client and browser records are in `.ros2-work/production/clients/7d481f708a`. CI produces corresponding scenario evidence under the selected build directory. [Test entry point](tools/test-workspace) · [CI workflow](../.github/workflows/ros2-simulation.yaml)

### Driven-path qualification

Source `af5a050` passed the serial CI test entry point on x86_64. All six mowing missions generated complete path reports and returned to measured charging. The five-pass fill swept 1.453 m² of a 5.33 m² test lawn, reached 96.1% of its planned swath and covered the full 0.825 m² marked interior. The outline mission verified six cutting segments, reached 99.3% of its planned swath and measured a minimum chassis-to-obstacle clearance of 0.174 m. Colcon reported 239 tests with zero errors, zero failures and one Home Assistant skip. That test passed in its separate Home Assistant installation. [How to read the plots](README.md#inspect-the-driven-paths-and-mowing-coverage)

An earlier trace showed a 1.74-second checkpoint write blocking mission callbacks after the hardware confirmed blade rest. The mission now processes feedback during that write and waits for durable completion and fresh rest confirmation before releasing motion. Regression tests inject both delayed storage and a failed write.

In an additional four-group concurrent run, one V2 mower stayed docked after its undock action was never acknowledged. All 2,600 recorded drive and blade permits were inhibited. The server reported the goal ID as unknown, and the mission retained the job pending confirmation. The trace did not establish why the request was lost. Include this case when measuring action discovery and delivery under load on the target computer.

### Mission and wire checks

The x86_64 build of `a374438` passed 16 saved-map checks and both standalone V1 tests in the ROS build image. Colcon reported 269 tests across 14 packages with zero errors, zero failures and one Home Assistant skip. That test passed in the separate Home Assistant installation. The editable app contracts, owner console and packaged amd64 mower also passed their checks. The packaged Gazebo GUI displayed the 3D yard and reported advancing chassis odometry.

All six complete mowing scenarios reached measured dock contact and charging. V1 and V2 each resumed a saved job on both the fast plant with NMEA and Gazebo with UBX. In the five-pass fill scenario, the measured swath reached 96.06% of the planned swath and covered the full 0.825 m² fixed interior. The outline scenario verified all six segments and measured 0.173 m of chassis clearance from the obstacle. [Run the suite and view its plots](README.md#inspect-the-driven-paths-and-mowing-coverage)

A V1 fast run at `2ef14dc` stayed parked for 14.5 seconds after Nav2 reported all five managed nodes active. All 447 actuator commands inhibited drive and blade. The recording lacks the mission's readiness service replies. Three stationary cold starts and a later V1 mowing run obtained readiness within 40 ms of activation. The mission now reports its own discovery, timeout and reply observations in the operator tools. [Checking navigation readiness](README.md#run-the-simulator)

The action recovery regression also reproduced a ROS cancellation ambiguity. A repeated cancel request returned the same code for a goal that was still stopping and one that had stopped. Recovery now keeps the saved goal and inhibits motion until it observes terminal status for that exact goal. The regression holds the server in its stopping state, checks the durable goal and inhibited commands, then releases the server and verifies cleanup after its terminal status. [Mission action recovery](src/openmower_mission/README.md#stopped-server-recovery)

One additional run paused during its initial `StartMowing` request, before any navigation action started. The fixture did not retain the rejection reason. It now includes the rejected service receipt in the failure output. The integrated binary passed all five action-result scenarios with that assertion.

In a separate ROS-free host test of the V1 bridge, the emulated receiver saw fewer than 317 RTCM bytes within 500 ms. Three consecutive runs of the same binaries received both chunks intact and in order within the original deadline. The first run did not capture where the missing bytes were delayed or lost. The test now reports the received byte count and whether those bytes match the expected prefix. Include RTCM delivery at the receiver in the V1 bench qualification. [Standalone bridge wire tests](../native/README.md)

## Local ROS 2 checks on 12 December 2026

A fresh x86_64 build of all 14 OpenMower packages used the locked Pixi environment. The standalone V1 bridge, V1 NMEA recovery, released V2 wire fixtures, estimator replays, mission commands, panel layouts, gamepad, MQTT and recording checks passed. The mission tests passed across the initial run and serial retries. The current app decoded the broker samples and its browser joystick produced the expected packets. The Home Assistant restart test exercised HACS 0.6.3.

The runs below use the schema 3 simulation profile and the [pinned garden](test/maps/starter-garden/map.json). They verify selected passes and measured standstill. A full-property job and physical commissioning remain separate tests.

### Saved garden map

The recorded starter garden contains six mowing areas, four access areas, eight obstacles and one dock. The fixture follows the recorded perimeter at four crossings in *Zur Liegewiese* and *Zum Plateau*. All 18 areas load without raster warnings. At the station the fast chassis extends 0.093 m² outside the mapped drive area and the Gazebo chassis extends 0.148 m² outside. This is allowed during direct, blade-off docking and undocking. The direct controller uses local odometry and ignores mapped obstacles. The physical suitability of each installation still requires field verification. [Dock and access detail](docs/starter-garden-clearance.png)

The stock Slic3r planner produced 215 cutting segments across the six areas. Their combined planned swath covers 70.19 m² of the 149.58 m² mapped mowing surface, counting overlaps once. With the stock clearance and 0.22 m deck, approximately 70.38 m² lies within geometric blade reach. The mowing inset includes the farthest chassis corner and a 13 cm tracking allowance. It measures 50.2 cm on the fast model and 60.9 cm from the rear axle in Gazebo. Nav2 uses the configured footprint and costmap for ordinary transit, including the trip to the dock approach point. [Map, qualification commands and artifacts](test/maps/README.md)

Both dock-start V2 runs drove from the recorded station through the access area to *Liegefläche* and returned to confirmed charging. The test pauses the job after the selected passes and leaves the rest of the property unfinished. The gap below measures the closest approach of the swept chassis to the drive boundary during map-based travel.

| Start | Backend | Verified passes | Measured overlap with those passes | Minimum gap |
|---|---|---:|---:|---:|
| Dock | [Gazebo](docs/starter-garden-dock-run.png) | 4 | 1.073 of 1.122 m² (95.6%) | 21.3 cm |
| Dock | Fast | 3 | 1.164 of 1.209 m² (96.3%) | 22.3 cm |
| Lawn | [Gazebo](docs/starter-garden-gazebo.png) | 4 | 1.072 of 1.122 m² (95.6%) | 22.2 cm |
| Lawn | [Fast](docs/starter-garden-drive.png) | 3 | 1.162 of 1.209 m² (96.1%) | 22.3 cm |

The separate lawn tests start on *Liegefläche* from the first physics frame and stop there. The fast model verifies three of its five fill passes. Gazebo verifies all four on that lawn. CI requires the dock runs independently.

## Field gates

| Gate | Evidence to record |
|---|---|
| Target computer | Native ARM64 build and boot on the supported Pi/OS, loaded image digest, device permissions, idle and mowing RAM/CPU, transform discovery, sensor rates and end-to-end timing under load, power-loss restart, and operator rollback rehearsal. |
| Inhibited bench | Board/ESC/receiver identifiers and revisions, matching configured units, electrical direction, blade feedback capability, charge current and voltage limits. Record independent stop timing for stop/lift/bump, loss of board communications, and process death with a physically isolated blade. |
| Controls on the mower | Verify the physical panel, target phones, manual controls and any deployed perimeter receiver against the same guarded state transitions. Record the board, driver and app versions used. |
| Controlled lawn | Repeat the measured course on the calibrated mower. Record XY/yaw errors, reacquisition, cut/overlap, obstacle and boundary clearance, cross-track error, stopping distance and dock contact/charging for repeated approaches. Preserve the measured limits with the model profile. |
| Optional telemetry service | Verify relay and aggregator operator independence, retention, access logging and opt-out against the actual deployment before enabling uploads. The mower remains usable at `NONE`. Removing a GPS datum preserves recognizable garden shapes in `FULL`. |

The local qualification host is x86_64. The operator selected simulation for this run. Physical mower, field recording, Pi runtime and live telemetry service gates remain open.
