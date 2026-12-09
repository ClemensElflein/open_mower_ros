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

## Field gates

| Gate | Evidence to record |
|---|---|
| Target computer | Native ARM64 build and boot on the supported Pi/OS, loaded image digest, device permissions, idle and mowing RAM/CPU, sensor rates, power-loss restart, and operator rollback rehearsal. |
| Inhibited bench | Board/ESC/receiver identifiers and revisions, matching configured units, electrical direction, blade feedback capability, charge current and voltage limits. Record independent stop timing for stop/lift/bump, loss of board communications, and process death with a physically isolated blade. |
| Controlled lawn | Compare with ROS 1 on the same permitted course and calibrated mower. Record XY/yaw errors, reacquisition, cut/overlap, obstacle and boundary clearance, cross-track error, stopping distance and dock contact/charging for repeated approaches. Preserve the measured limits with the model profile. |
| Optional telemetry service | Verify relay and aggregator operator independence, retention, access logging and opt-out against the actual deployment before enabling uploads. The mower remains usable at `NONE`. Removing a GPS datum preserves recognizable garden shapes in `FULL`. |

The local qualification host is x86_64. The operator selected simulation for this run. Physical mower, field recording, Pi runtime and live telemetry service gates remain open.
