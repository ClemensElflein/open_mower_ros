# Saved OpenMower maps used in CI

Put each saved map in its own directory, for example `ros2/test/maps/my-yard/map.json`. CI discovers it on the next run. Keep the saved coordinates, active flags, exclusions and docking stations together so the test exercises the same geometry the mower sees.

The `ros1-starter` fixture is a real mower map that shipped with the ROS 1 Docker simulator in commit `99a9fdf`. This byte-for-byte copy includes six mowing areas, four access areas, eight obstacles and one docking station. [Original map](../../../docker-simulation/data/ros/map.json)

## Run the map tests

To watch the recorded starter yard on Linux x86_64, follow the [local Pixi setup](../../README.md#run-locally-with-pixi). Run `./pixi run --locked demo` in `ros2/native-sim`. For another saved garden, run `./pixi shell` there and source `install/setup.bash` in Bash or `install/setup.zsh` in Zsh. Replace `ros1-starter` in this command with the garden's directory name.

```sh
python ../src/openmower_simulation/test/real_map_mission.py --backend gazebo --gui \
  --map ../test/maps/ros1-starter/map.json --artifacts "$PWD/artifacts"
```

Omit `--gui` for a headless run. The world uses the saved dock pose, lawn and access boundaries, and collision meshes for active obstacles. The recorded garden fails the dock approach clearance check. The demo confirms dock contact, places the stationary mower in *Liegefläche* and waits for localization and Nav2 to agree before starting. The four passes and final stop are measured on that lawn. [Gazebo result](../../docs/ros1-starter-gazebo.png)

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

The fast drive test runs the production V2 mission in one selected area per map. It checks up to three fill passes. A normal mowing job requires a saved dock. If the stock chassis cannot safely use the mapped approach, the fixture places the stationary mower in the lawn before starting the job. The report identifies the starting condition.

CI checks the recorded starter yard separately in Gazebo. Both firmware profiles must confirm the dock position, charging and standstill. The V2 driving test uses Cyclone DDS, matching the desktop demo. The starter map's `gazebo_cut_passes` expectation requires four fill passes. CI saves the drive results under `gazebo-maps/ros1-starter/driven`.

Open `<yard>/coverage-plan.png` for the whole property and `<yard>/driven/mowing-path.png` for the measured path. Their companion JSON files contain the numeric results. `<yard>/driven/measured-clearance.json` includes the dock approach assessment and chassis clearance. Each drive keeps its own recording under `<yard>/driven/run-*/`. [Whole-property example](../../docs/ros1-starter-plan.png) · [Driven example](../../docs/ros1-starter-drive.png) · [Replay a recording](../../README.md#regenerate-a-recorded-path-plot)

New maps require successful planning and a clean raster. A map with a known geometry issue can record its expected diagnostic in an optional `expectations.json` next to the map. Expectations apply only to the exact source SHA-256. The starter map records two self-intersecting access areas that the map server excludes from free space. Its `minimum_planned_cut_percent_of_mowable_union` is 45. A shorter plan that falls below this floor fails even if the planner accepts it. [Starter expectations](ros1-starter/expectations.json)

The drive gate compares each credited pass with the swath measured while that pass was cutting. It requires at least 75% overlap on every pass and 90% on their combined area, with overlaps counted once. The starter map also requires 1.05 m² of credited overlap through `minimum_driven_cut_area_m2`. This fixed area catches regressions that shorten the plan and the measured drive together.

The tests run on working copies. The published plots show the shape of the garden, so use maps intended for repository and CI use here.
