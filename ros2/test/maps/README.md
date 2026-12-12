# Test a saved garden

[Run the demo](../../README.md#run-locally-with-pixi) · [Whole-property plan](../../docs/starter-garden-plan.png) · [Measured path](../../docs/starter-garden-dock-run.png)

Use `ros2/test/maps/<yard-name>/map.json` for a new CI map.
Keep the coordinates, active flags, exclusions and docks together.
Tests use working copies. **Use only maps suitable for publication.** The plots reveal the garden shape.

The [starter garden](starter-garden/map.json) comes from commit `99a9fdf`.
The fixture repairs one crossing in *Zur Liegewiese* and three in *Zum Plateau*.
It joins recorded loops at the exact intersections without extending the boundary.
The other 16 areas and the dock are unchanged. [Inspect the access paths](../../docs/starter-garden-clearance.png).

## Run the map tests

In `ros2/native-sim`, run `./pixi run --locked demo` for the recorded dock start.
For a different map, run `./pixi shell` and load `install/setup.bash` in Bash or `install/setup.zsh` in Zsh with `source`.
Replace `starter-garden` with your directory name.

```sh
python ../src/openmower_simulation/test/real_map_mission.py --backend gazebo --gui \
  --map ../test/maps/starter-garden/map.json --artifacts "$PWD/artifacts"
```

Omit `--gui` for a headless run.
The world uses the saved dock, lawn, access boundaries and obstacle meshes.
The test checks standstill and charging before departure. A blocked drive saves the failure and exits with status 1.

For the separate lawn start, use `./pixi run --locked lawn-test`.
For headless operation, replace `--gui` with `--use-fixture-start` in the Python command.
This option requires one `--map` and `drive_start_pose` in the matching `expectations.json`.
Use map x and y in metres and yaw in radians.
The pose must fit inside the lawn from the first physics step.

### Test all maps in Docker

In the [build container](../../docs/development.md#open-a-shell-in-the-build-container), run

```sh
source /work/build/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ROS_DOMAIN_ID=71 python3 /repo/ros2/test/maps/qualify.py \
  --artifacts /work/build/artifacts/real-maps
ROS_DOMAIN_ID=72 python3 /repo/ros2/src/openmower_simulation/test/real_map_mission.py \
  --maps /repo/ros2/test/maps --artifacts /work/build/artifacts/real-maps
```

## Read the results

| CI directory under `artifacts/` | Required result |
| --- | --- |
| `real-maps/<yard>/` | Load the map, select the dock, check each grid cell and plan every active mowing area with Slic3r. |
| `real-maps/<yard>/driven/` | Start V2 at the dock in the fast model. Check up to three passes in one area and return to charge. |
| `starter-yard/<firmware>/` | Confirm the recorded dock pose, charging and standstill in Gazebo for V1 and V2. |
| `gazebo-maps/starter-garden/driven/` | Complete a [V2 dock start](../../docs/starter-garden-dock-run.png) with four passes. |
| `lawn-tests/<backend>/starter-garden/driven/` | Stop on the lawn after [three fast passes](../../docs/starter-garden-drive.png) or [four Gazebo passes](../../docs/starter-garden-gazebo.png). Both dock starts must pass independently. |

Open `coverage-plan.png` for the whole map and `driven/mowing-path.png` for the actual drive.
Read the companion JSON files for area and overlap.
`driven/measured-clearance.json` separates dock overhang and mowing inset from measured clearance.
Recordings stay under `driven/run-*/`. [Regenerate a plot](../../docs/development.md#regenerate-a-recorded-path-plot).

The demo tests one area. It can request `Dock` before the full job ends.
In this case, `full_job_finished_and_charged` stays `false` even if charging starts.
Use `Verified driven cutting` to confirm that the demo passed.

### Acceptance limits

- **Plan.** New maps need successful planning and a clean grid.
  [Starter expectations](starter-garden/expectations.json) apply to the exact SHA-256 only.
  They require zero raster warnings and at least 45% planned coverage of the mowable area.
- **Travel.** Check the swept chassis between consecutive poses.
  Both samples need fresh evidence of direct docking or undocking with the blade stopped to cross the map boundary.
  The mower must fit on mapped ground at both transitions. Check obstacles and pose continuity throughout.
- **Cut.** The measured swath must overlap at least 75% of each credited pass and 90% of the combined area.
  Count overlaps once. The starter map also requires 1.05 m² of credited overlap.
