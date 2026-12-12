# Saved OpenMower maps used in CI

Put each saved map in its own directory, for example `ros2/test/maps/my-yard/map.json`. CI discovers it on the next run. Keep the saved coordinates, active flags, exclusions and docking stations together so the test exercises the same geometry the mower sees.

The `ros1-starter` fixture comes from a real mower map shipped in commit `99a9fdf`. Its ROS 2 copy repairs one crossing in *Zur Liegewiese* and three in *Zum Plateau*. Each repaired outline follows the outer edges of the recorded loops, joining them at their exact intersections. No access boundary was extended beyond the traced perimeter. The other 16 areas and the docking station are unchanged. [Original map](../../../docker-simulation/data/ros/map.json) · [Repaired map](ros1-starter/map.json) · [Map detail](../../docs/ros1-starter-clearance.png)

## Run the map tests

To watch the recorded starter yard on Linux x86_64, follow the [local Pixi setup](../../README.md#run-locally-with-pixi). Run `./pixi run --locked demo` in `ros2/native-sim`. For another saved garden, run `./pixi shell` there and source `install/setup.bash` in Bash or `install/setup.zsh` in Zsh. Replace `ros1-starter` in this command with the garden's directory name.

```sh
python ../src/openmower_simulation/test/real_map_mission.py --backend gazebo --gui \
  --map ../test/maps/ros1-starter/map.json --artifacts "$PWD/artifacts"
```

The world uses the saved dock pose, lawn and access boundaries, and collision meshes for active obstacles. The demo confirms charging and standstill before asking the mission to mow. The dock may extend outside the mapped drive area. Direct undocking and final approach run blade-off using local odometry. Nav2 plans the trip between the approach point and the lawn using the costmap. Omit `--gui` for a headless run. A blocked drive saves the error and exits with status 1 in either mode.

The test checks the swept chassis between consecutive physical poses. Both samples need fresh dock-state and stopped-blade evidence to allow crossing the map boundary. The transition to mapped travel must fit on the map in both directions. Obstacle clearance and pose continuity are checked throughout the drive. [Measured Gazebo round trip](../../docs/ros1-starter-dock-run.png)

Run `./pixi run --locked lawn-test` to watch the separate four-pass CI scenario. It starts directly on *Liegefläche* with the charger still at its recorded location. To run it headless, use the Python command above with `--use-fixture-start` in place of `--gui`. [Gazebo result](../../docs/ros1-starter-gazebo.png)

In the [ROS 2 build container](../../README.md#run-the-ci-simulator-build), source the completed workspace to run the automatic planner and fast drive tests.

```sh
source /work/build/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ROS_DOMAIN_ID=71 python3 /repo/ros2/test/maps/qualify.py \
  --artifacts /work/build/artifacts/real-maps
ROS_DOMAIN_ID=72 python3 /repo/ros2/src/openmower_simulation/test/real_map_mission.py \
  --maps /repo/ros2/test/maps --artifacts /work/build/artifacts/real-maps
```

The planner test checks the published map, selected dock, every occupancy cell and stock Slic3r paths for every active mowing area. The overview shows the fraction of the mapped lawn in the plan and the area the blade can reach at the configured chassis clearance. The JSON includes the total mapped lawn in square meters. Dock connectivity is assessed separately.

The fast drive test runs the production V2 mission in one selected area per map. It checks up to three fill passes. Both backends start at the dock by default. A failed drive never selects a different starting pose. The separate `--use-fixture-start` test requires one explicit `--map` and a `drive_start_pose` in its hash-pinned `expectations.json`. The three values are map x and y in metres and yaw in radians. The pose must be inside a lawn with enough clearance. The simulator sets this initial condition before the first physics step.

CI checks the recorded starter yard separately in Gazebo. Both firmware profiles must confirm the dock position, charging and standstill. Both V2 dock-start tests must pass. Their results go to `real-maps/ros1-starter/driven` and `gazebo-maps/ros1-starter/driven`. CI also runs lawn tests under `lawn-tests/<backend>/ros1-starter/driven`. The starter map's `gazebo_cut_passes` expectation requires four fill passes. These results cannot override a dock failure.

Open `<yard>/coverage-plan.png` for the whole property and `<yard>/driven/mowing-path.png` for the measured path. Their companion JSON files contain the numeric results. `<yard>/driven/measured-clearance.json` reports dock overhang and the mowing inset separately from measured chassis clearance. Each drive keeps its own recording under `<yard>/driven/run-*/`. [Whole-property example](../../docs/ros1-starter-plan.png) · [Driven example](../../docs/ros1-starter-drive.png) · [Replay a recording](../../README.md#regenerate-a-recorded-path-plot)

New maps require successful planning and a clean raster. Expectations apply only to the exact source SHA-256. The starter map requires zero raster warnings. Its `minimum_planned_cut_percent_of_mowable_union` is 45. A shorter plan that falls below this floor fails even if the planner accepts it. [Starter expectations](ros1-starter/expectations.json)

The drive gate compares each credited pass with the swath measured while that pass was cutting. It requires at least 75% overlap on every pass and 90% on their combined area, with overlaps counted once. The starter map also requires 1.05 m² of credited overlap through `minimum_driven_cut_area_m2`. This fixed area catches regressions that shorten the plan and the measured drive together.

The tests run on working copies. The published plots show the shape of the garden, so use maps intended for repository and CI use here.
