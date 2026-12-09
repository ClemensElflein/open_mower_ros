# OpenMower map, coverage and Nav2

The ROS 2 map server reads and writes the legacy `map.json`. Select its data directory with the `path` parameter. `map/get` returns the document and its revision. `map/save` takes the full edited document and the revision returned by `map/get`. Guarded saves preserve the byte-for-byte original as `map.json.original`, keep the preceding version in `map.json.bak`, and publish an updated static grid after the replacement is synced. The original map stays readable by ROS 1. Keep the two map writers on separate volumes during migration.

Area order, properties and station records survive round trips. Set the optional `selected_dock_id` root property to select a station. A map without that field uses its first station regardless of that station's active flag. The selected pose is published on `map/selected_dock`. Send a map-frame `PoseStamped` on `map/approach_obstacle` to add the legacy temporary obstacle and call `map/clear_approach_obstacle` to remove it. The overlay affects the occupancy grid for this process only.

For an installation with only `map.bag`, run `ros2 run openmower_map import_map /path/to/data` on the stopped data copy. The offline importer needs the `rosbags` Python package. It reads embedded ROS 1 definitions and keeps the original bag. An existing valid JSON takes precedence. Corrupt JSON requires an explicit recovery choice.

## Planning

`coverage/plan` is the public broker action. It checks the current vector map revision, invokes the configured `provider_action`, validates the complete returned paths and checks the map revision again. Clearance is an installation-supplied circumscribed footprint radius with a tracking margin. Preview and executable requests use the same path validation. Only broker results beginning with `plan:` are eligible for execution.

```sh
ros2 run openmower_map map_server --ros-args -p path:=/path/to/data/map.json
ros2 run openmower_coverage slic3r_provider
ros2 run openmower_coverage coverage_server
```

Slic3r uses the existing pinned AGPL source. The build downloads it by default. For an offline build, pass `-DOPENMOWER_SLIC3R_SOURCE_DIR=/path/to/pinned/checkout` to colcon's CMake arguments. The custom-provider build can omit Slic3r with `-DOPENMOWER_BUILD_SLIC3R=OFF`. An unavailable provider causes planning to expire. Slic3r keeps linear and concentric fills with separate outline loops and swaths. Plan transit between segments with the blade inhibited.

Set `provider_action` in the broker's ROS parameter YAML to the action of an external `PlanCoverage` server. The included `example_provider` is an independent server available at `coverage/providers/example`. It clips independent linear swaths to the requested geometry and accepts goals with outlines disabled. Other providers may run in a separate process or container sharing the same DDS graph and action definition.

A ported legacy planner can expose `LegacyPlanPath` as a ROS 2 service. Run `ros2 run openmower_coverage legacy_provider` and select `coverage/providers/legacy` in the broker configuration. The adapter calls `coverage/legacy/plan_path` by default. The service must label each path's cut or transfer classification and direction. Classify any uncertain connector as a transfer. The adapter discards replies after cancellation or expiry and the broker still validates the full returned plan.

## Navigation

```sh
ros2 launch openmower_navigation navigation.launch.py
```

The default footprint models the simulation chassis. Supply the measured polygon around `base_link` using `footprint` and set the coverage broker's `minimum_clearance_radius` to the corresponding padded radius. `params_file` selects a full Nav2 parameter overlay. The launch provides the standard `navigate_to_pose`, `follow_path`, `dock_robot` and `undock_robot` actions and publishes stamped twists on `cmd_vel_topic`, which defaults to `cmd_vel`. The mission arbitrates these commands and grants hardware drive and blade permits. Localization supplies `map → odom → base_link` and the `odom_topic` input.

`FollowPath` is the regular controller ID. `DockPath` allows slow reverse motion for the mission's direct docking and undocking paths. The `cut_goal_checker` goal checker uses a 2.5 cm XY tolerance. Transit uses `general_goal_checker`. The docking plugin uses fresh contact and charging observations as separate signals. The default profile waits for feedback that charging has stopped before native Nav2 undocking. The direct mission path handles model-specific undocking geometry. Hardware calibration and stopping tolerances still need commissioning for each model.

The source checkout includes a kinematic smoke test. Run `test/run_smoke.sh` from this package directory after sourcing the built workspace. Run `test/run_smoke.sh example` to exercise the provider swap.
