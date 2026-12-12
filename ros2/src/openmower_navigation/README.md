# Map, coverage and Nav2

[Architecture](../../docs/architecture.md) · [Test a map](../../test/maps/README.md) · [Mission settings](../openmower_mission/README.md#navigation-and-docking)

The map server describes **where** the mower can go. The coverage planner generates cutting passes.
Nav2 plans the route between passes and follows each path.
The mission controller decides when the drive and blade may run.

## Map

The [map server](../openmower_map/openmower_map/node.py) uses `map.json`. Set `path` to select another file.

| ROS interface | Use |
| --- | --- |
| `/map/get` | Read the document and its revision. |
| `/map/save` | Supply the full edited document and the revision you read. A successful save updates the static grid on `/map`. |
| `/map/selected_dock` | Read the station pose. Set `selected_dock_id` in the document root. Otherwise the first station is the default, regardless of its active flag. |
| `/map/approach_obstacle` | Send a `PoseStamped` in the map frame to add a temporary grid obstacle. Call `/map/clear_approach_obstacle` to remove it. |

Saves preserve area order, properties and station records.
`map.json.original` keeps the original bytes. `map.json.bak` keeps the previous version.
Temporary obstacles last only for this process.

## Planning

Call [`/coverage/plan`](../openmower_interfaces/action/PlanCoverage.action).
The coverage server checks the map revision before and after the provider runs.
It validates entire paths for previews and execution.
Clearance includes the maximum footprint radius and a tracking margin.
Only results with a `plan:` ID can run.

Set `nodes.coverage.provider_action` in [`mower_params.yaml`](../../docs/installation.md).
Bringup starts the selected built-in provider.

| Action | Capabilities |
| --- | --- |
| `coverage/providers/slic3r` | Default. Linear and concentric fill, outlines and separate swaths. [Sharp outline corners](../openmower_mission/README.md#approach-and-outline-corners) use separate legs. |
| `coverage/providers/example` | Independent example server. Linear swaths with outlines disabled. |
| `coverage/providers/fields2cover` | Optional Fields2Cover 2.1.1 provider. Forward linear swaths only. |

For a custom provider, implement `PlanCoverage` and start it in the same ROS domain.
Select its action name. An unavailable provider causes a timeout.
For a manual setup, run each command in a separate ROS terminal.
The Nav2 startup check also needs localization, odometry and the base transform.

```sh
ros2 run openmower_map map_server --ros-args -p path:=/path/to/data/map.json
ros2 run openmower_coverage slic3r_provider
ros2 run openmower_coverage coverage_server
ros2 launch openmower_navigation navigation.launch.py
```

The build downloads the pinned AGPL Slic3r source by default.
For offline builds, pass `-DOPENMOWER_SLIC3R_SOURCE_DIR=/path/to/pinned/checkout` to colcon's CMake arguments.
To omit Slic3r, use `-DOPENMOWER_BUILD_SLIC3R=OFF`.

## Navigation

The [Nav2 profile](config/nav2.yaml) defines controller and goal tolerances.
Localization supplies `map → odom → base_link` and `odom_topic`.
The launch publishes stamped velocity requests on `cmd_vel_topic` (default `cmd_vel`).
Use `params_file` for another Nav2 parameter file.

For a separate deployment, replace the simulated `footprint` with the measured polygon around `base_link`.
Set `minimum_clearance_radius` on the coverage server.
Managed bringup derives both from `hardware.footprint`.

| Task | Action or controller |
| --- | --- |
| Transit | `navigate_to_pose` and `general_goal_checker`. The [transit tree](config/transit.xml) uses `PoseProgressChecker` so a measured turn can count as progress. |
| Cut | `follow_path` with `FollowPath` and `cut_goal_checker`. Progress requires translation. Mowing credit also requires blade feedback. |
| Direct dock legs | `follow_path` with `DockPath`. Use local odometry with the blade off. |
| Native Nav2 docking | `dock_robot` and `undock_robot` use separate contact and charge readings. The default plug-in requires charging to stop before undocking. |

> [!WARNING]
> The station can be outside the mapped drive area.
> `DockPath` ignores mapped obstacles and boundaries. Keep the entire exit and approach clear.
> Place the approach point where the full mower fits on mapped ground.
> Ordinary transit to that point uses the costmap.

Servers and lifecycle manager share one process with separate executors.
Startup waits for the map, fresh odometry and the base transform.
Use `autostart:=false` for external lifecycle management.
Normal shutdown stops the lifecycle nodes before releasing the executors.

## Fields2Cover trial

The [CI image](../../docs/development.md) includes the BSD-3-Clause library.
For a separate Lyrical build, install the package and enable the provider.

```sh
sudo apt-get install 'ros-lyrical-fields2cover=2.1.1-*'
colcon build --packages-up-to openmower_coverage --cmake-args -DOPENMOWER_BUILD_FIELDS2COVER=ON
```

Select `coverage/providers/fields2cover` and set `nodes.mission.outline_count` to `0`.
Disable area and obstacle outlines in per-area settings too.
Spacing must not exceed cut width. The mower must pivot without a minimum turn radius.
For manual setup, run `fields2cover_provider` and set the coverage server's `provider_action`.
Plan IDs include library and adapter versions.

### Test the providers

From this package directory in a prepared ROS shell, run `test/run_smoke.sh`.
Use `test/run_smoke.sh example` or `test/run_smoke.sh fields2cover` to test another provider.
For comparisons, build both libraries and run `colcon test --packages-select openmower_coverage`.
See `fields2cover_trial.txt` in the package's CMake test output.

<details>
<summary>Compare synthetic planner measurements on amd64</summary>

This Lyrical run used Fields2Cover `2.1.1-1resolute.20261024.184254` and the pinned Slic3r worker.
Both planners used the same angle, spacing, map and 13 cm tracking margin per test.
The stock fixture has a 22 cm deck, a 38 cm clearance radius and a hole.
The wide fixture uses a 30 cm deck, a 55 cm radius, a narrow connection and an obstacle across the boundary.

| Fixture and provider | Cut segments | Minimum clearance | Total cut | Reachable cut | Cut overlap | Median planner time |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Stock-like Slic3r | 83 | 0.6009 m | 70.73% | 90.84% | 17.08% | 1.48 ms |
| Stock-like Fields2Cover | 83 | 0.5108 m | 75.66% | 97.17% | 17.16% | 29.16 ms |
| Wide-custom Slic3r | 48 | 0.8008 m | 50.54% | 84.33% | 17.90% | 1.81 ms |
| Wide-custom Fields2Cover | 51 | 0.6808 m | 57.40% | 95.79% | 18.02% | 23.60 ms |

Cut area counts the union of paths swept by the deck.
Reachable cut uses the clearance region expanded by half the deck width.
Overlap measures the repeated fraction of the summed swaths.
Time includes worker startup and sample generation.
Each provider reproduced all ordered samples on three runs per fixture.
These figures exclude transit and physical deck performance. ARM64 package availability was checked separately.

</details>
