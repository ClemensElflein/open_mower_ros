# Develop OpenMower on your PC

[Local simulator](../README.md) · [Architecture](architecture.md) · [CI build](#run-the-ci-simulator-build) · [Qualification results](../PRODUCTION_READINESS.md)

## Set up the workspace

Use Linux x86_64 with Git, curl, tar and internet access.
Allow about 8 GB in the checkout, plus space for the Pixi cache and recordings.
Start in the repository root. Open a terminal that has no other ROS environment.

```sh
cd ros2
./dev setup
```

The [launcher](../dev) uses a local copy of Pixi or finds one on your PATH.
If necessary, it downloads Pixi, checks the SHA-256 digest and installs it in [`devenv/`](../devenv/).
[Setup](../devenv/setup.sh) gets the Git submodules and builds the pinned dependencies.
It then builds OpenMower with tests and debug symbols. The first build takes several minutes.
You can use the tools without starting a simulator or connecting a mower.

| Location under `ros2/` | Purpose |
| --- | --- |
| [`src/`](../src/) | Edit the ROS packages here. |
| [`devenv/`](../devenv/pixi.toml) | Pixi supplies ROS 2 Lyrical, the compilers, Gazebo and RViz. The pinned Nav2, YASMIN and Gazebo bridge builds stay here. |
| `build/`, `install/`, `log/` | Local build files, runnable packages and colcon logs. |
| `sim-data/`, `artifacts/` | Saved interactive garden and test reports. Keep these when you rebuild. |

If you have an older `ros2/native-sim/` directory, move it outside the workspace.
You can reuse its `sim-data/` and `artifacts/` directories under `ros2/`. Keep any new files separate.

## Use the ROS environment

Start each terminal in `ros2/`. Run `./dev shell` to load the dependencies and your local packages.
The shell uses Cyclone DDS, ROS domain 71 and local discovery. Use `exit` to leave it.

In the shell, check the package path and start the fast simulator.

```sh
ros2 pkg prefix openmower_mission
ros2 launch openmower_bringup mower.launch.py start_sim_broker:=true
```

The first command must show a path that ends in `ros2/install/openmower_mission`.
Use **Ctrl+C** to stop the simulator.

In another terminal, prefix a single command with `./dev` to use the same environment.

```sh
./dev ros2 node list
./dev state
./dev rviz
```

The [live RViz view](../src/openmower_bringup/config/live.rviz) shows the map, dock, wheel odometry and mower pose.
For [Gazebo](../README.md#control-the-simulator), use `./dev rviz --ros-args -p use_sim_time:=true` to follow its clock.
For the default RViz view, run `rviz2` inside the shell.

### Start an IDE

Close existing IDE instances first. An existing process can retain the environment from its first start.
Choose one command in `ros2/`. The two dots select the repository root.

| IDE | From a normal terminal | Inside `./dev shell` |
| --- | --- | --- |
| VS Code | `./dev code ..` | `code ..` |
| CLion | `./dev clion ..` | `clion ..` |

The IDE launcher must be on your PATH. You can also use its absolute path.
In the IDE terminal, run `ros2 pkg prefix openmower_mission` to verify the environment.

| IDE setting | Path from the repository root |
| --- | --- |
| C++ compilation database | `ros2/build/compile_commands.json` |
| V1 bridge compilation database | `ros2/build/native/compile_commands.json` |
| Python interpreter | `ros2/devenv/.pixi/envs/default/bin/python` |

### Edit, build and test

Edit a [source package](architecture.md#find-the-code). Stop the affected nodes before rebuilding.
Run these examples from `ros2/`.

```sh
./dev build --packages-select openmower_mission
./dev ctest --test-dir build/openmower_mission -R mission_core_test --output-on-failure
./dev python -m pytest -q src/openmower_map/test
```

- After a **C++** change, rebuild the package and restart its nodes.
- After a **Python** change, restart the node. Rebuild to install new files.
- After changing **interfaces or shared headers**, run `./dev build` to rebuild the workspace and the standalone V1 bridge.
- After a **dependency** change, run `./dev setup` again. Open a new shell to load new packages.

The default build uses `RelWithDebInfo`. For unoptimized code, run `CMAKE_BUILD_TYPE=Debug ./dev build --packages-select openmower_mission`.
Run `./dev --help` for more commands.

## Run the CI simulator build

Use Docker for the full test suite, the optional Fields2Cover planner and the runtime image.
The [CI workflow](../../.github/workflows/ros2-simulation.yaml) tests amd64 and arm64.

Start in the repository root with Docker and Git.
Use an empty `.ros2-work/build` directory. Keep old results in a separate directory.
The first build needs internet access and several GB of disk space.

```sh
git submodule update --init --recursive
docker build -f ros2/docker/Dockerfile -t openmower-ros2:local .
mkdir -p .ros2-work
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD:/repo:ro" -v "$PWD/.ros2-work:/work" openmower-ros2:local \
  /repo/ros2/tools/test-workspace /work/build build
```

Run the tests on isolated loopback. Each simulator needs its own network namespace because xbot uses fixed ports.

```sh
docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD:/repo:ro" -v "$PWD/.ros2-work:/work" openmower-ros2:local \
  /repo/ros2/tools/test-workspace /work/build test
```

[`test-workspace`](../tools/test-workspace) runs the V1 bridge tests, ROS package tests and system scenarios.
CI also runs the [app and Home Assistant checks](../src/openmower_gateway/README.md#local-client-acceptance) and the image tests.

### Open a shell in the build container

```sh
docker run --rm -it --network none --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD:/repo:ro" -v "$PWD/.ros2-work:/work" openmower-ros2:local bash
```

Inside the container, load the installed workspace. You can now [test a saved map](../test/maps/README.md) or start the simulator.

```sh
source /work/build/install/setup.bash
ros2 launch openmower_bringup mower.launch.py data_dir:=/work/simulation start_sim_broker:=true
```

<details>
<summary>Open Gazebo in Docker on Linux with X11 or XWayland</summary>

Use this shell command on the host. It passes an X11 cookie and enables software rendering.

```sh
xauth_file=$(mktemp)
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$xauth_file" nmerge -
docker run --rm -it --network none --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -e DISPLAY -e XAUTHORITY=/tmp/openmower.xauth -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$xauth_file:/tmp/openmower.xauth:ro" \
  -v "$PWD:/repo:ro" -v "$PWD/.ros2-work:/work" openmower-ros2:local bash
rm -f -- "$xauth_file"
```

Inside the container, start the graphical simulator.

```sh
source /work/build/install/setup.bash
ros2 launch openmower_bringup mower.launch.py plant_backend:=gazebo gazebo_gui:=true
```

</details>

## Inspect the driven paths and mowing coverage

Open `.ros2-work/build/artifacts/` or select **Download driven paths and measured mowing coverage** in the CI run summary.
The `mowing-paths-<runner>` download includes plots and measurements for pull requests.

![Planned paths and measured blade coverage in the five-pass test](mowing-path.png)

Compare the accepted plan with the measured chassis path in `mowing-path.png`.
The plot separates travel with a stopped blade, travel at cutting speed and missing feedback.
The shaded area uses the configured deck width. Overlaps count once.

`mowing-coverage.json` reports two percentages. One uses the entire mowable area, excluding obstacles and holes.
The other uses the planned cut strips. Both are geometric estimates.

| Directory under `artifacts/` | Test |
| --- | --- |
| `mission/` | V1 and V2 restart and resume on each backend. Fast uses NMEA. Gazebo uses UBX. Each run must return to charge. |
| `mission-outlines/` | Check the lawn boundary, inner exclusion and every planned cut segment. |
| `mission-fill/` | Cover at least 95% of a fixed 0.825 m² rectangle in five passes. |
| `real-maps/`, `gazebo-maps/`, `lawn-tests/` | [Compare dock and lawn starts](../test/maps/README.md). |
| `localization/errors.json` | Compare the xbot reference estimator and `robot_localization` on the same inputs. |

### Regenerate a recorded path plot

In the build container, load `/work/build/install/setup.bash`.
Use a run directory that contains `mission-trace/`, `mower.yaml` and `data/map.json`.
Failed runs can contain partial observations.

```sh
ros2 bag info /work/path/to/mission-run/mission-trace
python3 /repo/ros2/src/openmower_simulation/test/report_mission.py /work/path/to/mission-run \
  --output-dir /work/mowing-report
```

### Check the Gazebo model

The [chassis](gazebo-casters.png) measures 0.60 m × 0.44 m. Two powered rear wheels have a track of 0.376 m.
Two passive caster pivots sit 0.35 m ahead of the rear axle.
The footprint extends 0.175 m behind the axle and 0.425 m ahead.
The 60.9 cm mowing inset includes 47.9 cm to the farthest corner and 13 cm for tracking error.

Use `/simulation/observed_odom` or `/simulation/pose_sensor` for the measured chassis pose in `simulation_world`.
Wheel odometry on `/simulation/odom` starts at zero in `simulation_wheel_odom`, independent of dock pose.
Gazebo publishes its wheel transform on `/simulation/wheel_odom_tf`.

## Run the packaged mower

Leave the container. Package the tested install on the same architecture.
Run these commands from the repository root.

```sh
ros2/tools/package-image .ros2-work/build/install openmower-mower:local openmower-ros2:local
ros2/tools/test-image openmower-mower:local
docker volume create openmower-simulation
docker run --rm --init --network none --name openmower-sim \
  -v openmower-simulation:/home/openmower/.local/share/openmower \
  openmower-mower:local simulate
```

`simulate` creates `simulation-config/mower_params.yaml` and a separate `simulation/` data directory in the volume.
It starts a loopback broker. In another terminal, read the live status and map.

```sh
docker exec openmower-sim mower-entrypoint sim-doctor
```

See [hardware setup](installation.md) for the physical configuration, volumes and host broker.
