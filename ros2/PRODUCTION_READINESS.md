# ROS 2 production qualification plan

The reference release is the ROS 1 tree at `f8dca4e`. The ROS 2 starting point for this qualification is `ac88984`. Qualification applies to a combination of mower model, board, ESC, receiver, antenna mounting, firmware revision and drive calibration. A passing simulator test covers the specified software scenario. Hardware release requires measurements on the named combination.

## Implementation and evidence

| Work | Acceptance |
|---|---|
| V1 and V2 hardware | Build the V1 bridge independently of ROS. Exercise actual firmware wire formats. Check absolute and local GNSS, capture time, qualified heading, live rover GGA, panel state and area, charging registers, and independently expiring ESC and power readings. Unknown or absent measurements remain unknown. |
| Mission and navigation | Exercise the guarded command service through the panel, apps and ROS. Compare recording, skips, interruptions, rain, docking, and configured reversible blade behavior. Verify original sample identity and measured blade feedback during recovery. Use the actual footprint and report infeasible saved settings. Run at least one full cutting scenario with outlines. |
| Configuration and client compatibility | Import a copy of the old configuration, map, job, event and position history. Test a retry, an empty checkpoint, invalid data and restoration. Exercise stock MQTT readings, custom readings, recording buttons, settings, and blade-off status through the original client contracts. Test saved Home Assistant automations against the new gateway. |
| Distribution and operations | Build a runnable image locally and on the architecture matrix. Start with an empty, persistent simulation directory. Exercise crash supervision with the normal entry point, observe stopped hardware, and require explicit authorization to move again. Test the installed operator and recording tools outside a source checkout. |
| Simulation and CI | Use production communications on each simulated wire. Exercise fast serial V1 and xbot V2, Gazebo contact, outline mowing, obstacle clearance, failure handling and restart. Keep actuator observations, MCAP, process logs, resolved configuration and completion assertions. |

Use the local binary and source checks in [the operator guide](README.md). Keep the original data volume and ROS 1 image for rollback. Copy data to a new volume for import. Before transferring a physical mower between stacks, stop the outgoing writer, independently inhibit the actuators, verify the released serial and xbot claims, and select the intended data volume. Keep the physical stop latch outside either restored data snapshot.

## Compatibility choices

- The V1 bridge is a standalone C++ xbot service provider. Its ROS 2 client and the physical V2 client share the hardware API. V1 RELPOSNED support is retired. A V1 blade ESC without usable measured RPM supports the explicit blade-off test.
- The V2 wire fixtures exercise the released unified mower firmware tags `v1.4.0`, `v1.4.1`, `v1.4.2`, `v1.4.3` and `v1.5.0`, alongside the pinned newer service definitions. Configure the board variant for Yard Force releases. An older smart BMS can repeat retained readings, so a v1.4.x mower requires current board power evidence. The blade-less xBot is outside the mower motion qualification. [Firmware compatibility and commissioning](src/mower_comms/README.md)
- Both UBX and NMEA use the firmware’s current position and reported quality, including for live NTRIP GGA. Exercise loss, unchanged stationary coordinates and reacquisition on the selected receiver. Older V2 NMEA firmware can repeat a cached fix. The upstream report tracks that physical qualification dependency. [V2 firmware issue 96](https://github.com/xtech/fw-openmower-v2/issues/96)
- The xbot estimator remains the positioning authority. CI measures the reference and the `robot_localization` candidate on the same input. A change of default requires representative field data.
- Slic3r remains the default pivot-capable coverage provider. It splits sharp corners at their actual coordinates so the mower can stop the blade and align there. The plan version changes. An older stored Slic3r job needs operator review and an explicit area restart. Original map geometry remains available for preview. Community planners can use the typed action or the ROS 2 legacy-service adapter. Fields2Cover currently supports straight swaths. [Planner and controller interfaces](src/openmower_navigation/README.md)
- YASMIN drives the mission chart. The hardware panel, MQTT clients and mower logic use one guarded command API. A process restart restores confirmed progress and requires a separate valid motion command. The first stored dock remains the compatibility default until an operator changes it. External perimeter drivers retain their documented interface. [Mission statechart and extension guide](src/openmower_mission/README.md)
- MQTT remains the deployed app and Home Assistant transport. State, observations and commands use typed ROS 2 interfaces internally. CI exercises the pinned editable clients and an actual Home Assistant installation with an existing entity registry and automation. Local recording and the owner broker operate independently of optional project telemetry. [Gateway contracts](src/openmower_gateway/README.md)

## Reading the local qualification result

The normal test entry point is `ros2/tools/test-workspace BUILD_DIRECTORY all`. It builds the standalone bridge and ROS packages, runs package tests, then launches each scenario using the installed executables. The release workflow also boots the packaged image and tests editable client sources against a captured broker exchange. Release and manually requested CI runs retain qualification artifacts for 30 days.

- `artifacts/results` records the source revision, standalone bridge JUnit results and colcon summary.
- Each `artifacts/mission` run contains a bounded MCAP, process logs, map, checkpoint, and `measured-clearance.json`. The latter reports blade travel, chassis clearance, and the measured stop after mission process loss. The energized cases kill the mission during a confirmed cut on V1 with Gazebo and V2 with the fast plant, before any pause. Both require stop before supervisor respawn, recovery of the saved job, plan, segment and sample, and a separate resume command.
- `artifacts/mission-outlines` exercises both the outside of a notched lawn and the inside obstacle. The oracle checks the swept footprint against the original geometry and requires a verified cut event for every planned cutting segment.
- `artifacts/wire-telemetry` includes standalone GNSS, real NTRIP exchange on loopback, RTK acquisition, no-fix, silence and stationary reacquisition. `artifacts/operator-recording` covers snapshots, clock-correct playback and observation isolation.
- Both fast-plant missions select NMEA. The Gazebo missions select UBX. Each run counts qualified fixes and records whether the receiver supplied directional evidence. V1 serial NMEA gets a separate raw checksum, coordinate, UTC and quality test in `artifacts/v1-nmea`.

## Field gates

| Gate | Evidence to record |
|---|---|
| Target computer | Native ARM64 build and boot on the supported Pi/OS, loaded image digest, device permissions, idle and mowing RAM/CPU, sensor rates, power-loss restart, and operator rollback rehearsal. |
| Inhibited bench | Board/ESC/receiver identifiers and revisions, matching configured units, electrical direction, blade feedback capability, charge current and voltage limits. Record independent stop timing for stop/lift/bump, loss of board communications, and process death with a physically isolated blade. |
| Controlled lawn | Compare with ROS 1 on the same permitted course and calibrated mower. Record XY/yaw errors, reacquisition, cut/overlap, obstacle and boundary clearance, cross-track error, stopping distance and dock contact/charging for repeated approaches. Preserve the measured limits with the model profile. |
| Optional telemetry service | Verify relay and aggregator operator independence, retention, access logging and opt-out against the actual deployment before enabling uploads. The mower remains usable at `NONE`. Removing a GPS datum preserves recognizable garden shapes in `FULL`. |

The local qualification host is x86_64. The operator selected simulation for this run. Physical mower, field recording, Pi runtime and live telemetry service gates remain open.
