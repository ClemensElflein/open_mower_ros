# OpenMower on ROS 2

![OpenMower](img/open_mower_header.jpg)

[![ROS 2 simulation](https://github.com/ClemensElflein/open_mower_ros/actions/workflows/ros2-simulation.yaml/badge.svg)](https://github.com/ClemensElflein/open_mower_ros/actions/workflows/ros2-simulation.yaml)

OpenMower plans a route across a lawn, follows the route and returns to a charging station.
This branch uses ROS 2 Lyrical. You can run the complete control system on a virtual mower.

**[Run the simulator](ros2/README.md)** · **[Explore the architecture](ros2/docs/architecture.md)** · **[Build and test](ros2/docs/development.md)**

## Watch the mower in Gazebo

Use a Linux x86_64 desktop. For your first run, follow the [Pixi installation and demo](ros2/README.md#run-locally-with-pixi).
If Pixi is already installed locally, run these commands from the repository root.
Use `pixi` in place of `./pixi` for a system installation.

```sh
cd ros2/native-sim
./pixi run --locked build
./pixi run --locked demo
```

The demo checks dock departure, four cutting passes, clearance and return to charge.
Wait for `Verified driven cutting` to confirm that the drive passed all checks.
Compare the plan with the [measured path](ros2/docs/starter-garden-dock-run.png).
To control the mower yourself, run `./pixi run --locked sim` after the demo.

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
