# OpenMower mission

`mission_node` exposes the same ROS command service for the panel, MQTT
adapters and local operators. It owns the mission's coverage and Nav2 action
goals and is the sole publisher of actuator permits. The hardware receiver
expires permits independently.

`mission/state` provides the latest reliable, transient-local snapshot.
`mission/get_state` provides a fresh snapshot on demand. The reliable
`mission/transitions` stream carries committed transitions with their
revision and originating request ID where applicable. Fetch the snapshot
after reconnecting. One request ID identifies one command and its disposition,
including across mission process restarts. An interrupted request stays
interrupted. Inspect the snapshot before issuing a new command.

| Command | Argument and effect |
| --- | --- |
| `StartMowing`, `Resume` | Optional active area ID. For an existing job, the requested area must match the checkpoint. |
| `StartNavigationTest` | Optional active area ID. Runs the checked plan with blade off and earns no mowing credit. |
| `Pause` | Revokes both permits and waits for the owned goal to stop. |
| `Dock` | Stops any active job, waits for its owned action to terminate and returns to the selected station. |
| `SkipSegment`, `SkipArea` | Records a deliberate skip and pauses before continuing. |
| `RestartArea` | Resets the interrupted area's progress. An explicit active area ID can replace an area removed from the map. |
| `DiscardJob` | Drops the interrupted job. |
| `AcknowledgeEmergency` | Requires a current, cleared hardware cause and fresh confirmation. Give a separate command to move. |
| `StartRecording` | `manual` or `automatic`. Automatic mode samples polygon points as the position changes. |
| `SampleRecording` | Captures a fresh map pose. For a dock, capture the approach first and then the charger pose. |
| `RecordHole`, `RecordNavigationArea`, `RecordDock` | Finishes the current drawing and opens the specified recording. |
| `SaveRecording`, `DiscardRecording` | Saves against the original map revision or drops the scratch recording. |
| `StartManualMowing`, `StopManualMowing` | Enables or stops the blade during recording. Starting needs fresh manual motion input, a usable pose, measured blade feedback and clear interlocks. Neutral or expired input stops the blade and requires a separate start. |

For a local command, use a unique request ID. The following requests a snapshot.

```sh
ros2 service call /mission/get_state openmower_interfaces/srv/GetMissionState '{}'
```

Set `enable_mower: true` only for a configured cutting profile. Cutting
requires measured blade RPM and verified path observations. `mode` accepts
`manual`, `semi_auto`, or `auto`. An explicit start authorizes an active
semiautomatic job or arms automatic scheduling for the current process.
Scheduling requires sustained, fresh full-charge and cooling evidence.
Process restart and emergency require a new motion command.

Nav2's `navigate_to_pose` handles transit. `follow_path` handles validated
coverage segments, reverse undock and dock ingress. Production bringup waits
for the Nav2 lifecycle manager to report all its nodes active. A standalone
mock action fixture can set `require_nav2_lifecycle: false`. The
default IDs match `openmower_navigation` on Lyrical. Calibrate the blade
threshold, footprint clearance, tool width and tracking tolerances per mower.
Enable reverse coverage only for a controller configured to reverse.
`allow_reverse_undock` independently controls the reverse dock exit.
`undock_distance` defaults to the measured dock-to-approach distance.
`undock_angled_distance` adds a second reverse leg. It uses
`undock_angle_degrees` as a fixed heading change by default. Setting
`undock_fixed_angle: false` samples the angle symmetrically within that range.
`undock_use_curve` selects a curved second leg. A wire-guided departure uses
`undock_distance` as the minimum exit displacement.
`undocking_waiting_time`, `gps_wait_time` and `docking_waiting_time`
set stationary waits. `docking_redock` enables one guarded retry after
losing contact following a completed dock in the current mission instance.
`rain_mode` values 0–3 select ignore, return, return until dry, and return
with automatic resume disarmed. Mode 2 uses `rain_delay_seconds`.
The final dock/undock path waits until the localization status confirms GNSS
corrections are gated and odometry is fresh. Recorded station poses preserve
the legacy `position` and `heading` fields and add `approach_position`.
The first listed station remains the default when no station is selected.

The coverage provider is selected through `coverage_action` and must pass
the independent geometry checks behind the public coverage broker. The mission
requires an executable plan ID and hashes the accepted provider, map revision,
settings, sample IDs and path coordinates before issuing a cut goal.

Keep `checkpoint_path`, its `.receipts.sqlite3` database, and its
`.events.jsonl` history on the persistent data volume. A resumed cut starts
at the last conservatively confirmed original sample. If a replacement plan
cannot be identified exactly, the mission pauses for `RestartArea`. If a
process dies with a journaled action, the next instance retains the
inhibit and requests cancellation of its saved UUID. Recovery requires a
terminal status for that UUID or a targeted cancel response confirming that
it is already terminal. An unknown UUID can still be awaiting acceptance.
An incomplete journal requires the stopped-server recovery procedure.

## Stopped-server recovery

Use this procedure when an action never arrived or the original server can
no longer provide terminal evidence.

1. Engage an independent drive and blade inhibit. Stop the mission and the
   action server named by the journal. Keep their supervisors from restarting
   them. Verify the old endpoint process has exited so its pending requests
   and goals cannot survive.
2. Run the reset tool with the persistent checkpoint path and the exact
   pending action value from the checkpoint. The tool takes the mission's
   exclusive checkpoint lock and clears only the action journal. The tool
   relies on your verification that the action server has stopped.

   ```sh
   ros2 run openmower_mission reset_action --confirm-server-stopped \
     /data/mission.checkpoint follow_path:0123456789abcdef0123456789abcdef
   ```

3. Start the server and mission under the normal startup interlocks. Verify
   the stopped state before releasing the independent inhibit. A new motion
   command is required. Any recorded emergency still requires acknowledgement.

## Statechart and tests

The runtime loads `graph/mission_v1.xml`. Open the installed XML in the
YASMIN editor from a sourced workspace. The mission publishes live state for
the YASMIN viewer when `publish_yasmin_viewer` is enabled. Run the viewer
with `ros2 run yasmin_viewer yasmin_viewer_node`.

```sh
colcon build --packages-up-to openmower_mission
. install/setup.sh
colcon test --packages-select openmower_mission --event-handlers console_direct+
```

The ROS fixture exercises emergency acknowledgement, blade confirmation,
undock, cut, pause, durable resume, return, charging and blade-off testing
through real ROS interfaces and simulated feedback. It also checks manual
blade deadman release, lifecycle readiness, completion event correlation,
and exact cancellation after interruption before the action response.
