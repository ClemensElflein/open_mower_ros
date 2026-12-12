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
| `StartRecording` | `paused` (default), `manual` for immediate manual polygon collection, or `automatic` to start sampling as the position changes. |
| `SampleRecording` | Captures a fresh map pose during manual polygon collection or explicit dock recording. |
| `RecordHole`, `RecordNavigationArea` | Finishes the current drawing and starts collecting the specified polygon type. |
| `RecordDock` | `sample` captures the approach on the first call and saves the charging pose on the second. An empty argument opens a dock draft for `SampleRecording` and `SaveRecording`. |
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
corrections are gated and odometry is fresh. Each recorded station stores
`position`, `heading` and `approach_position`.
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
terminal action status for the saved UUID. A cancel response can report
`ERROR_GOAL_TERMINATED` while the goal is still canceling. An unknown UUID can
still be awaiting acceptance. Use the stopped-server recovery procedure if the
journal is incomplete or terminal status is unavailable.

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

## Editing the mission chart

The installed chart uses semantic outcomes. For example, the worker emits
`cut_verified` only after it has verified and persisted the segment. The
XML picks the destination. The runtime validates each edge against the
mission's authorization rules before starting. The graph cannot authorize
a blade, drive permit, new job, docking attempt or emergency acknowledgement.

Open the installed `graph/mission_v1.xml` in the YASMIN editor and save changes
to a separate file. Set the mission's `chart_path` to that file. Keep the
existing controller-state names and reserve `hardware_trip`, `fault`
and `Shutdown` for their safety exits.

A passive plug-in derives from `openmower_mission::PassiveMissionState` and
implements `observe(elapsed)`. The method returns a declared outcome, or
`std::nullopt` to wait for the next observation. It should return promptly.
The mission inhibits blade and drive throughout the hook. The API supplies
elapsed time and no hardware, action-server or mission-node handles.
Native plug-ins are trusted installed code. Approve an external plug-in by
listing its exported class in the startup-only `passive_plugins` parameter.
The loader checks this list before loading the library. The bundled
`openmower_mission/IdleInspection` is approved by default.

Export the class through `PLUGINLIB_EXPORT_CLASS(YourState, yasmin::State)`,
declare it in a plug-in XML file and export it using
`pluginlib_export_plugin_description_file(yasmin ...)`. A separate package
can find `openmower_mission` and link
`openmower_mission::openmower_mission_graph`. The shipped
`examples/idle_inspection.cpp` and its plug-in declaration are a working
example. Generate an optional chart with the idle hook enabled.

```sh
mission_share="$(ros2 pkg prefix --share openmower_mission)"
python3 "$mission_share/examples/extend_chart.py" \
  "$mission_share/graph/mission_v1.xml" /tmp/openmower-idle-demo.xml
ros2 run yasmin_editor yasmin_editor
```

Open the generated file in the editor, save it and launch the mission with
that path. On entry to Ready, the chart enters `InspectIdle` with both permits
inhibited. Its `inspection_finished` outcome returns to Ready. ROS
`mission/state`, the snapshot service, `mission/transitions` and the YASMIN
viewer expose the actual plug-in state name.

To compose an already authorized operation, connect a plug-in's outcome to
the existing state that carries it out. For example, insert a verification
or display wait on `Cutting / job_finished_return` and connect its
`inspection_finished` outcome to `DockTransit`. That entry already authorizes
the return, and the worker checks fresh hardware, localization, Nav2 and
dock evidence against the same map before starting it. If the checks fail, the worker
pauses with the permits inhibited. The same plug-in state cannot also be
reachable from `Ready / idle_entered` with an exit to `DockTransit`.
Every exit must qualify for every incoming authorization. A genuinely
new motion request after an idle hook uses the existing guarded
`mission/command` service.

## Outline corners

Slic3r splits sharp outline corners at the original coverage vertices. The
first leg verifies its last sample before the mission moves to the next leg.
At a shared vertex, Nav2 aligns to the outgoing heading with the blade stopped
and footprint collision checking enabled. Rounded outlines preserve their
source vertices and continue through one tracking action. Progress can cross
multiple dense vertices when the independent pose proves the crossings in order.

## Mission holds and recovery

Setting `manual_pause_mowing` holds the current mowing job
and requests a guarded return to the dock. Releasing it restores eligibility to
start or resume. An already authorized automatic job still waits for the usual
charging and start conditions.

Before allowing the blade to run, the mission checkpoint records that future
blade-off movement requires a measured stop. The requirement survives a
process restart and clears when fresh hardware feedback confirms rest after
blade power was withdrawn. The mission reads existing version 1 checkpoints
and carries the new interlock in version 2 checkpoints.

A nonzero `gps_timeout` holds a job while fresh odometry and estimator messages
are available and the position or heading is temporarily unqualified.
Localization loss immediately stops drive and blade permissions. The mission
waits for the owned action to terminate before reacquiring the last confirmed
path sample. The timeout or stale estimator messages require a new command.
`max_position_accuracy` bounds the qualified receiver accuracy. A pose
producer without a receiver metric must provide finite horizontal covariance
within the same threshold.

The stock chart uses bounded, collision-checked backup or forward motion after
a failed segment approach. Each try targets the same confirmed sample.
`max_first_point_attempts` sets the limit. `add_fake_obstacle` enables an expiring
global-costmap obstacle in front of an outline entry. The local controller keeps
its normal footprint checks. Custom charts can include the two recovery states
and a guarded `recover_approach` edge. They can also insert passive hooks after
a validated plan or segment approach. The host revalidates the map revision,
hardware, and job prerequisites before entering the selected active state.

To compose an existing active behavior in a custom chart, copy its state and
give the copy a new `name` and a `behavior` attribute naming the original.
For example, copy the `Transit` state with
`name="ApproachFirstSample" behavior="Transit"`, keep its full set of outcomes,
and point the `plan_validated` transition at `ApproachFirstSample`. XML can
compose `Planning`, `Transit`, `SpinUp`, `Transfer`, `NavigationTest` and
`DockTransit` in this way. An edge still has to authorize the selected behavior.
The mission uses the existing runtime handlers and keeps the original state
names in the mission status API. The YASMIN viewer shows the custom chart names.

## Recording areas and docks

Start a `paused` session to position the mower before beginning collection.
`BeginPolygon` and `FinishPolygon` control one boundary or exclusion at a time.
`EnableAutomaticCollection` and `DisableAutomaticCollection` select how to
collect points while a polygon is active. `SampleRecording` adds a point during
manual collection.
`SaveRecording` with `mow_keep` or `navigation_keep` commits the polygon and
keeps recording open. `DiscardRecordingDraft` clears the draft while keeping
recording open. `DiscardRecording` exits. Manual blade commands require fresh
drive input and measured blade feedback.
