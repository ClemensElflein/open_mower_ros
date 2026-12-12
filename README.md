# OpenMower on ROS 2

![OpenMower](img/open_mower_header.jpg)

[![ROS 2 simulation](https://github.com/ClemensElflein/open_mower_ros/actions/workflows/ros2-simulation.yaml/badge.svg)](https://github.com/ClemensElflein/open_mower_ros/actions/workflows/ros2-simulation.yaml)

OpenMower runs on ROS 2 Lyrical. The default configuration runs a virtual mower on loopback. The firmware interface supports both generations of mower hardware.

## Run locally

Follow the [Pixi installation steps](ros2/README.md#run-locally-with-pixi) on Linux x86_64. The project keeps ROS 2, Gazebo Jetty and the build under `ros2/native-sim`. Once Pixi is installed there, run these commands from the repository root.

```sh
cd ros2/native-sim
./pixi run --locked build
./pixi run --locked demo
```

The mower starts at the recorded dock, mows four passes and returns to charge. The test saves a [plot of the measured path](ros2/docs/starter-garden-dock-run.png) and reports any failure. Run `./pixi run --locked sim` for interactive control.

## Project guide

| Area | Start here |
| --- | --- |
| Mower setup | [Configuration, backup and operation](ros2/README.md#configure-a-mower-and-make-a-backup) |
| State and commands | [YASMIN mission graph and behavior guide](ros2/src/openmower_mission/README.md) |
| Navigation | [Map, interchangeable coverage planners and Nav2](ros2/src/openmower_navigation/README.md) |
| Simulation and CI | [Recorded gardens, coverage plots and test criteria](ros2/test/maps/README.md) |
| Firmware | [ROS 2 communications](ros2/src/mower_comms/README.md) and [standalone V1 bridge](native/README.md) |
| Clients | [MQTT, owner console and Home Assistant](ros2/src/openmower_gateway/README.md) |
| Diagnostics | [Troubleshooting and telemetry](ros2/src/openmower_diagnostics/README.md) |
| Release | [Qualification evidence and outstanding hardware checks](ros2/PRODUCTION_READINESS.md) |

The packages live under `ros2/src`. Initialize the pinned xbot framework and firmware definitions with `git submodule update --init --recursive` before a standalone build. The Pixi build handles that step automatically.

## I am available for hire
Hello! With a background in software engineering, embedded programming, hardware design, and robotics, I'm on the lookout for new challenges.
If you're in search of someone with my skills, let's team up and create something amazing! https://x-tech.online/
