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

## Fields2Cover trial

The optional trial calls the BSD-3-Clause Fields2Cover 2.1.1 library from its public Lyrical package. The OpenMower adapter uses the existing coverage action broker and emits separate linear cut swaths. The mission uses blade-off Nav2 transit between them. The trial accepts forward linear fill with outlines and obstacle outlines disabled, spacing at or below cut width, and pivot-capable profiles without a minimum turn radius. Slic3r remains the default.

Install the Lyrical package and enable the provider build explicitly.

```sh
sudo apt-get install 'ros-lyrical-fields2cover=2.1.1-*'
export OPENMOWER_BUILD_FIELDS2COVER=ON
colcon build --packages-up-to openmower_coverage --cmake-args -DOPENMOWER_BUILD_FIELDS2COVER=ON
```

In `mower_params.yaml`, set `nodes.coverage.provider_action` to `coverage/providers/fields2cover` and `nodes.mission.outline_count` to `0`. Area-specific outline settings also need to leave outlines disabled. Managed bringup starts the selected provider. For a manually assembled graph, run `ros2 run openmower_coverage fields2cover_provider` and set `provider_action` on the broker. The provider reports its library and adapter version in each result so saved plan identities remain tied to the provider.

Build both providers to run the stock-like and wide-custom comparisons under `colcon test --packages-select openmower_coverage`. See `fields2cover_trial.txt` under the package's CMake test output. After sourcing the installed workspace, run `test/run_smoke.sh fields2cover` from the navigation package directory to exercise provider selection, a rejected turn constraint, and matched preview and execution plans over DDS.

These synthetic amd64 Lyrical measurements used the published `2.1.1-1resolute.20261024.184254` package and the pinned Slic3r worker. The stock-like fixture uses a 22 cm deck, a 38 cm clearance radius, and an interior hole. The wider custom fixture uses a 30 cm deck, a 55 cm clearance radius, a narrow connection removed by clearance, and an obstacle crossing the boundary. Both planners used the same fill angle, spacing, map geometry and 13 cm tracking margin per fixture.

| Fixture and provider | Cut segments | Minimum clearance | Total cut | Reachable cut | Cut overlap | Median planner time |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Stock-like Slic3r | 83 | 0.6009 m | 70.73% | 90.84% | 17.08% | 1.48 ms |
| Stock-like Fields2Cover | 83 | 0.5108 m | 75.66% | 97.17% | 17.16% | 29.16 ms |
| Wide-custom Slic3r | 48 | 0.8008 m | 50.54% | 84.33% | 17.90% | 1.81 ms |
| Wide-custom Fields2Cover | 51 | 0.6808 m | 57.40% | 95.79% | 18.02% | 23.60 ms |

Cut area is the union of each path swept by half the deck width on either side. Reachable cut uses the coverage region permitted by body clearance and tracking margin, expanded by half the deck width. Overlap is the repeated fraction of the summed swath area. Planner time includes worker startup and sample generation. Each provider reproduced the same ordered samples on all three runs in each fixture. These measurements do not include travel between swaths or physical deck performance. ARM64 availability was verified in the Lyrical package status and execution was tested on amd64.

## Navigation

```sh
ros2 launch openmower_navigation navigation.launch.py
```

The default footprint models the simulation chassis. Supply the measured polygon around `base_link` using `footprint` and set the coverage broker's `minimum_clearance_radius` to the corresponding padded radius. `params_file` selects a full Nav2 parameter overlay. The launch provides the standard `navigate_to_pose`, `follow_path`, `dock_robot` and `undock_robot` actions and publishes stamped twists on `cmd_vel_topic`, which defaults to `cmd_vel`. The mission arbitrates these commands and grants hardware drive and blade permits. Localization supplies `map → odom → base_link` and the `odom_topic` input.

Nav2's servers and lifecycle manager share one process and use separate executors. The startup gate waits for a map, fresh odometry and the base transform, then requests lifecycle startup once. Use `autostart:=false` for externally managed lifecycle transitions. On normal termination, the host requests lifecycle shutdown before releasing the executors.

`FollowPath` checks the costmap during transit and mowing, including the return to the dock approach point. Transit uses `general_goal_checker`. Cutting uses `cut_goal_checker`. See [the Nav2 profile](config/nav2.yaml) for the goal tolerances.

The station may lie outside the mapped drive area. The mission uses `DockPath` for the slow, direct legs in `Undocking` and `DockApproach`. These legs use local odometry with the blade off. The controller ignores map boundaries and mapped obstacles, so keep the entire physical path clear. Place the handoff point where the full mower fits on mapped ground. Docking still requires fresh contact and confirmed charging.

The separate Nav2 docking plugin uses fresh contact and charging observations as separate signals. The default profile waits for feedback that charging has stopped before native Nav2 undocking. Hardware calibration and stopping tolerances still need commissioning for each model.

The transit behavior tree selects Nav2's `PoseProgressChecker`. A measured turn in place can advance a transit goal, including the approach to a paused job's last confirmed sample. The cutting controller keeps its translation-based progress checker. The mission grants mowing credit only for confirmed path samples with usable blade feedback.

The source checkout includes a kinematic smoke test. Run `test/run_smoke.sh` from this package directory after sourcing the built workspace. Run `test/run_smoke.sh example` to exercise the provider swap.
