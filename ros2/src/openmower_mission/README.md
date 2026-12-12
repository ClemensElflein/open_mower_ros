# Mission controller

[System architecture](../../docs/architecture.md) · [Try a command in simulation](../../README.md#send-a-command) · [YASMIN chart](graph/mission_v1.xml)

`mission_node` controls a job from start to finish.
It requests coverage and Nav2 actions. It alone sends drive and blade permissions.
[`mower_comms`](../mower_comms/README.md) expires them independently.

## A typical job

```mermaid
flowchart TB
    Docked --> Leave["Undocking → Acquire"]
    Leave --> Planning --> Transit
    Transit --> Cut["SpinUp → Cutting"]
    Cut -->|next pass| Transit
    Cut -->|next area| Planning
    Cut -->|job complete| Return["DockTransit → DockApproach → DockSettle"]
    Return --> Docked

    classDef dock fill:#e7f2ff,stroke:#42709f,color:#193747
    classDef route fill:#dff4e7,stroke:#27815a,color:#143e31
    classDef mowing fill:#fff0d9,stroke:#b27029,color:#543516
    class Docked,Leave,Return dock
    class Planning,Transit route
    class Cut mowing
```

`Acquire` waits for a valid field pose. `Transit` takes the mower to the next segment.
`SpinUp` waits for measured blade speed. `DockSettle` checks charging after contact.
The diagram omits pauses, faults, recording, blade-off travel and recovery.

## Commands and state

The panel, MQTT gateway and local operators use [`/mission/command`](../openmower_interfaces/srv/MissionCommand.srv).
Give each new request a unique `request_id` of 1–128 printable ASCII characters without spaces.
To reject a command after a state change, set `check_revision: true` and supply `expected_revision` from the last snapshot.
The mission stores the result across restarts.
An interrupted request stays interrupted. Read the state before sending another command.

```sh
ros2 service call /mission/get_state openmower_interfaces/srv/GetMissionState '{}'
```

[`/mission/state`](../openmower_interfaces/msg/MissionState.msg) retains the latest snapshot.
Check `allowed_commands` and `command_rejections`.
`/mission/transitions` reports committed changes, revision and request ID where applicable.
Both topics use reliable delivery. Get a fresh snapshot after reconnecting.

| Command | Argument and effect |
| --- | --- |
| `StartMowing`, `Resume` | Optional active area ID. For an existing job, it must match the checkpoint. |
| `StartNavigationTest` | Optional active area ID. Follow the plan with the blade off. Give no mowing credit. |
| `Pause` | Revoke both permissions and wait for the current goal to stop. |
| `Dock` | Stop the active job, wait for the action to end and return to the selected station. |
| `SkipSegment`, `SkipArea` | Save a deliberate skip and pause. |
| `RestartArea` | Reset progress for the interrupted area. Specify an active area ID to replace a removed area. Resume separately. |
| `DiscardJob` | Remove the interrupted job. |
| `AcknowledgeEmergency` | Require fresh confirmation that the cause has cleared. Send a separate command to move. |

## Recording areas and docks

Start with `StartRecording`. Its default argument `paused` lets you position the mower first.
Use `manual` for immediate point collection by hand or `automatic` to sample as the mower moves.
See [gamepad controls](../openmower_teleop/README.md).

| Command | Effect |
| --- | --- |
| `BeginPolygon`, `FinishPolygon`, `ToggleRecording` | Start or stop one boundary or exclusion. Keep at least three points. |
| `EnableAutomaticCollection`, `DisableAutomaticCollection`, `ToggleAutomaticCollection` | Select how to collect points. |
| `SampleRecording` | Add the current map pose during manual collection or dock recording. |
| `RecordHole`, `RecordNavigationArea` | Close the current drawing and start the specified polygon. |
| `RecordDock` | With `sample`, capture the approach first and the charging pose second. The second call saves the dock. An empty argument opens a draft for two `SampleRecording` calls and `SaveRecording`. |
| `SaveRecording` | Save against the starting map revision. Use `mow` or `nav` to classify an area. Use `mow_keep` or `navigation_keep` to keep recording open. |
| `DiscardRecordingDraft`, `DiscardRecording` | Clear the draft or exit recording. |
| `DeleteMaps` | Remove all areas, docks and the selected dock ID from the saved map. |
| `StartManualMowing`, `StopManualMowing` | Request or stop blade power during recording. Starting needs fresh manual motion, a valid pose, measured blade feedback and clear interlocks. Neutral or expired input requires a new start. |

## Mission settings

Set `nodes.mission` in [`mower_params.yaml`](../../docs/installation.md).
Bringup derives `enable_mower` from `hardware.enable_blade`.
Calibrate the footprint, deck width, blade speed threshold and tracking limits for each mower.

- **Mode.** Select `manual`, `semi_auto` or `auto`. An explicit start authorizes the current semiautomatic job or enables automatic scheduling for this process.
  Scheduling requires sustained full charge and cooling. Restart or emergency requires a new motion command.
- **Pause.** `manual_pause_mowing` holds the job and requests a return. Clearing the setting restores eligibility. Normal start and charge checks still apply.
- **Rain.** `rain_mode` selects ignore (0), return (1), return until dry (2), or return and disable automatic resume (3).
  Mode 2 uses `rain_delay_seconds`.
- **Position.** `max_position_accuracy` limits receiver uncertainty. Without a receiver metric, the pose must supply finite horizontal covariance within the limit.
  Lost localization removes drive and blade permission immediately. A positive `gps_timeout` permits a wait while odometry and estimator messages remain fresh.
  On recovery the mission waits for the old action to end before returning to the last confirmed sample.
  A timeout or stale estimator requires a new command.

### Navigation and docking

Bringup requires the Nav2 lifecycle manager to confirm that all managed nodes are active.
Only standalone mock tests should use `require_nav2_lifecycle: false`.
[Nav2](../openmower_navigation/README.md) uses `navigate_to_pose` for transit and `follow_path` for segments and direct dock travel.
Use reverse coverage only with a controller configured for it.

| Setting | Effect |
| --- | --- |
| `allow_reverse_undock` | Permit reverse exit separately from reverse coverage. |
| `undock_distance` | Default to the distance from the dock to its approach. For a wire exit, set the minimum displacement. |
| `undock_angled_distance`, `undock_angle_degrees` | Add a second reverse leg. Set `undock_fixed_angle: false` to sample within the symmetric angle range. `undock_use_curve` selects a curve. |
| `undocking_waiting_time`, `gps_wait_time`, `docking_waiting_time` | Set stationary waits in seconds. |
| `docking_redock` | Permit one retry if contact drops after a completed dock in this process. |

The first saved station is the default. A recorded station stores `position`, `heading` and `approach_position`.
If the approach point is missing, the mission computes it from `dock_approach_distance` and the station heading.
Direct travel requires fresh local odometry and confirmation that GNSS corrections are disabled.
**Keep this route clear. The direct controller ignores mapped obstacles.** See also [wire docking](../openmower_perimeter/README.md).

### Approach and outline corners

The mission requests a checked plan through `coverage_action` (default `coverage/plan`).
It verifies an executable ID and hashes the provider, map revision, settings, sample IDs and path coordinates.

Slic3r splits sharp corners at the original vertices. Each leg must reach its last sample.
Nav2 aligns to the next leg with the blade stopped and footprint checks active.
Rounded outlines keep their original vertices in one action.
A pose can verify multiple closely spaced vertices if the crossings occur in order.

After a failed approach, the stock chart can back up or move forward with collision checks.
Each retry targets the same confirmed sample. `max_first_point_attempts` limits retries.
`add_fake_obstacle` adds a temporary global costmap obstacle at an outline entry.
The local controller keeps its normal footprint checks.

## Recover a job

Keep `mission.checkpoint`, `mission.checkpoint.receipts.sqlite3` and `mission.checkpoint.events.jsonl` on persistent storage.
A cut resumes at the last confirmed original sample.
If the new plan differs, inspect the change and use `RestartArea`.

Before blade power, the mission records that later blade-off travel requires proof of rest.
This requirement survives a restart. Fresh feedback after power removal clears it.
The mission reads version 1 checkpoints and stores the requirement in version 2.

On restart, the mission requests cancellation of the saved action UUID and keeps motion disabled.
It needs terminal status for that exact goal.
`ERROR_GOAL_TERMINATED` can occur during cancellation. An unknown UUID can still await acceptance.

## Stopped-server recovery

Use this procedure only if the original server cannot provide terminal status.

1. Independently disable drive and blade. Stop the mission and the action server named in the journal.
   Prevent both supervisors from restarting them. Verify that the old server process has exited.
2. Supply the actual checkpoint path and **exact** pending action from the checkpoint.
   The tool locks the checkpoint and clears only the action journal. It relies on your check that the server stopped.

   ```sh
   ros2 run openmower_mission reset_action --confirm-server-stopped \
     /var/lib/openmower/data/mission.checkpoint follow_path:0123456789abcdef0123456789abcdef
   ```

3. Restart under normal interlocks. Verify standstill before releasing the independent inhibit.
   Acknowledge any remaining emergency. Motion requires a new command.

## Editing the mission chart

[`mission_v1.xml`](graph/mission_v1.xml) selects the destination for each outcome.
For example, the worker emits `cut_verified` after it verifies and saves a segment.
The runtime validates all edges at startup.
The graph cannot grant motion, start a job or docking attempt, or acknowledge an emergency by itself.

With `publish_yasmin_viewer` enabled, run `ros2 run yasmin_viewer yasmin_viewer_node`.
For editing, install the YASMIN editor separately if needed. Work on a copy.
Set `chart_path` to the edited file. Keep the controller state names and reserve `hardware_trip`, `fault` and `Shutdown` for safety exits.

### Add a passive state

1. Derive from `openmower_mission::PassiveMissionState`. Implement `observe(elapsed)`.
   Return a declared outcome promptly, or `std::nullopt` to wait.
   The mission disables drive and blade. The hook receives elapsed time only.
2. Export with `PLUGINLIB_EXPORT_CLASS(YourState, yasmin::State)`.
   Declare the class in plug-in XML and use `pluginlib_export_plugin_description_file(yasmin ...)`.
   A separate package can link `openmower_mission::openmower_mission_graph`.
3. Approve only trusted native code in the startup parameter `passive_plugins`.
   The bundled [`IdleInspection`](examples/idle_inspection.cpp) and [declaration](examples/idle_plugins.xml) provide a working example.

Generate the sample chart in a prepared ROS workspace.

```sh
mission_share="$(ros2 pkg prefix --share openmower_mission)"
python3 "$mission_share/examples/extend_chart.py" \
  "$mission_share/graph/mission_v1.xml" /tmp/openmower-idle-demo.xml
ros2 run yasmin_editor yasmin_editor
```

Open the generated file, save it and select it with `chart_path`.
`Ready` enters `InspectIdle`. The `inspection_finished` outcome returns to `Ready`.
The state topics, snapshot service and viewer show the plug-in state.

### Reuse an existing behavior

Each exit needs valid authorization from **every** incoming edge.
A passive check on `Cutting / job_finished_return` can lead to `DockTransit`.
The same check cannot also lead from `Ready / idle_entered` to `DockTransit`.
A new motion request uses `/mission/command`.
The host checks the map revision, hardware, localization, Nav2 and job again before motion.

To reuse `Transit`, copy the state with `name="ApproachFirstSample" behavior="Transit"`.
Keep all outcomes and point `plan_validated` to the copy.
Other supported behaviors are `Planning`, `SpinUp`, `Transfer`, `NavigationTest` and `DockTransit`.
The ROS API keeps the original behavior names. The viewer shows the custom names.
Custom charts can include both approach recovery states and the `recover_approach` edge.

## Statechart and tests

In a ROS workspace with tests enabled, run

```sh
colcon build --packages-up-to openmower_mission
. install/setup.sh
colcon test --packages-select openmower_mission --event-handlers console_direct+
```

[Tests](test) cover commands, manual release, blade feedback, navigation readiness, cut progress, charging, restart and cancellation before a goal reply.
