# OpenMower on ROS 2

![OpenMower](img/open_mower_header.jpg)

[![ROS 2 simulation](https://github.com/ClemensElflein/open_mower_ros/actions/workflows/ros2-simulation.yaml/badge.svg)](https://github.com/ClemensElflein/open_mower_ros/actions/workflows/ros2-simulation.yaml)

OpenMower plans a route across a lawn, follows the route and returns to a charging station.
This branch uses ROS 2 Lyrical. You can run the complete control system on a virtual mower.

**[Develop on your PC](ros2/docs/development.md)** · **[Run the simulator](ros2/README.md)** · **[Explore the architecture](ros2/docs/architecture.md)**

## Start on Linux

Use a Linux x86_64 PC with Git, curl and internet access.
From the repository root, [set up the workspace](ros2/docs/development.md#set-up-the-workspace) once.

```sh
cd ros2
./dev setup
```

Choose a command in `ros2/`.

| Goal | Command |
| --- | --- |
| Use `ros2`, `colcon` and `rviz2` in a terminal | `./dev shell` |
| Open the repository with ROS available | `./dev code ..` or `./dev clion ..` |
| Watch the [Gazebo demo](ros2/README.md#run-locally-with-pixi) | `./dev demo` |
| Control the virtual mower | `./dev sim` |
| See the live mower in RViz | `./dev rviz --ros-args -p use_sim_time:=true` in another terminal during Gazebo simulation |

The demo checks dock departure, four cutting passes, clearance and return to charge.
Wait for `Verified driven cutting` to confirm that the drive passed all checks.
Compare the plan with the [measured path](ros2/docs/starter-garden-dock-run.png).

## Folder guide

| Folder | Contents |
| --- | --- |
| [`ros2/`](ros2/) | ROS 2 workspace and the [`dev` command](ros2/dev). |
| [`ros2/devenv/`](ros2/devenv/) | Pixi environment, dependency versions and desktop build scripts. |
| [`ros2/src/`](ros2/src/) | ROS packages for the mower. Start with the [source guide](ros2/docs/architecture.md#find-the-code). |
| [`ros2/src/openmower_simulation/`](ros2/src/openmower_simulation/) | Virtual firmware, fast model and Gazebo worlds. |
| [`ros2/docs/`](ros2/docs/) | Architecture, development and installation guides. |
| [`ros2/test/`](ros2/test/) | Saved gardens and map tests. |
| [`ros2/tools/`](ros2/tools/) | Simulator commands, system tests and image packaging. |
| [`ros2/docker/`](ros2/docker/) | Container definitions for builds and the mower. |
| [`native/`](native/README.md) | Standalone C++ bridge for the V1 mainboard and motor controllers. It runs without ROS. |
| [`services/`](services/) | Firmware service definitions shared by the mower and ROS client. |
| [`third_party/`](third_party/) | The xbot communication framework. |
| [`sounds/`](sounds/) | Audio files for mower events. |
| [`utils/`](utils/) | Sound tools and firmware utilities. |
| [`img/`](img/) | Project images. |
| [`.github/`](.github/) | CI workflows and scripts. |

## How it works

The panel, ROS clients and MQTT apps send commands to one mission controller.
It uses a saved map to plan passes and Nav2 to follow them.
Only the mission controller can authorize movement and blade power.
The same ROS nodes work with the simulator, a V1 serial bridge or a V2 board.
The [source guide](ros2/docs/architecture.md#find-the-code) shows where to start reading.

| Task | Guide |
| --- | --- |
| Follow a command from the app to the wheels | [ROS and hardware connections](ros2/docs/architecture.md) · [MQTT and Home Assistant](ros2/src/openmower_gateway/README.md) |
| Understand a mowing job | [Mission states and commands](ros2/src/openmower_mission/README.md) · [Map, planners and Nav2](ros2/src/openmower_navigation/README.md) |
| Test a garden | [Saved maps and coverage reports](ros2/test/maps/README.md) |
| Investigate a fault | [Diagnostics](ros2/src/openmower_diagnostics/README.md) · [Record and replay](ros2/docs/installation.md#record-a-fault-and-replay-it-locally) |
| Prepare a mower | [Settings and backup](ros2/docs/installation.md) · [Firmware interfaces](ros2/src/mower_comms/README.md) · [V1 bridge](native/README.md) |

> [!IMPORTANT]
> Start with simulation. Physical operation requires checks on the target mower.
> See the [open field tests](ros2/PRODUCTION_READINESS.md#field-gates).

## I am available for hire
Hello! With a background in software engineering, embedded programming, hardware design, and robotics, I'm on the lookout for new challenges.
If you're in search of someone with my skills, let's team up and create something amazing! https://x-tech.online/
