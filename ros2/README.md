# Run OpenMower on ROS 2

**[Architecture](docs/architecture.md)** · **[Build and test](docs/development.md)** · **[Hardware setup](docs/installation.md)** · **[Troubleshooting](#troubleshooting)**

Use this guide to watch a test drive or control a virtual mower.
The simulator uses the same mission, navigation, localization and firmware interfaces as the mower.
You can leave the physical mower disconnected.

## Run locally with Pixi

Use a **Linux x86_64 desktop** with Git and internet access.
Allow about 7 GB for the installation, plus space for downloads and recordings.
Pixi installs ROS 2 Lyrical and Gazebo Jetty in the project.
The first build takes several minutes.

### 1. Install Pixi

Open a desktop terminal in a checkout that contains [`ros2/native-sim/pixi.toml`](native-sim/pixi.toml).
Start in the repository root. If Pixi is on your PATH, run only the first line.
Then use `pixi` in place of `./pixi` below.

```sh
cd ros2/native-sim
curl -fL https://github.com/prefix-dev/pixi/releases/download/v0.86.0/pixi-x86_64-unknown-linux-musl.tar.gz -o pixi.tar.gz
echo '2cc953162d7e5d2023d2063743c7c7a1a1f3230d603e25203943246309803479  pixi.tar.gz' | sha256sum -c - && tar -xzf pixi.tar.gz pixi
```

### 2. Build and watch the demo

```sh
./pixi run --locked build
./pixi run --locked demo
```

The [build script](native-sim/build.sh) also gets the Git submodules. Repeat the build after source changes.

![Gazebo view of the virtual mower in the starter garden](docs/gazebo-yard.png)

The demo checks that the mower is stationary and charging at the recorded dock.
It then drives to *Liegefläche*, cuts four passes and checks charging on return.
Wait for **`Verified driven cutting`**. The test also checks clearance along the route.
A failed drive exits with status 1, even if the mower completed four passes.

Open `artifacts/demo/starter-garden/driven/mowing-path.png`.
The same directory contains `mowing-coverage.json`, `measured-clearance.json` and the logs under `run-*/`.

[Example path](docs/starter-garden-dock-run.png) · [Dock view](docs/gazebo-dock.png) · [Try another map](test/maps/README.md)

## Control the simulator

Run **one simulator at a time**. The firmware and the broker use fixed loopback ports.
Use `ros2/native-sim` in both terminals.

| Terminal | Command | Result |
| --- | --- | --- |
| 1 | `./pixi run --locked sim` | Gazebo starts at the saved dock. The mower waits for a command. |
| 2 | `./pixi run --locked state` | The terminal shows the current state, permitted commands and reasons for rejection. |

On a fresh run, look for `state: Docked` and `navigation_ready: true` after startup.
If you see `Emergency`, check the cause before you [acknowledge it](#acknowledge-an-emergency).

Use **Ctrl+C in terminal 1** to stop the simulator. Closing the Gazebo window leaves the mower running.
Interactive mode keeps the map and job data in `sim-data/`.

### Load the ROS commands

In terminal 2, run `./pixi shell`. Then run `source install/setup.bash` in Bash or `source install/setup.zsh` in Zsh.
This loads the installed ROS packages. Pixi selects Cyclone DDS, ROS domain 71 and local discovery.

```sh
ros2 topic echo --once --qos-durability transient_local /mission/state
```

### Send a command

When `allowed_commands` includes `StartNavigationTest`, request a drive with the blade off.

```sh
ros2 service call /mission/command openmower_interfaces/srv/MissionCommand \
  "{request_id: local-test-$(date +%s%N), command: StartNavigationTest}"
```

Check `accepted` and `reason_code` in the reply. Read `/mission/state` again to see the result.
Use a new request ID for each new command. An identical request with the same ID returns the stored reply.

Use the same service for `Pause`, `Resume` or `Dock`.
A navigation test records no mowing progress.
`StartMowing` requires measured blade speed. See the [command list](src/openmower_mission/README.md).

### Test an emergency stop

Run these commands **only in the simulator**. First assert the stop and check the state.

```sh
ros2 service call /simulation/stop std_srvs/srv/SetBool '{data: true}'
ros2 topic echo --once --qos-durability transient_local /mission/state
```

Release the simulated stop.

```sh
ros2 service call /simulation/stop std_srvs/srv/SetBool '{data: false}'
```

### Acknowledge an emergency

In the [ROS shell](#load-the-ros-commands), check the simulated hardware and mission state.
After a startup delay, the mission can report `HARDWARE_STATUS_UNKNOWN`.

```sh
ros2 topic echo --once --qos-durability transient_local /hardware/status
ros2 topic echo --once --qos-durability transient_local /mission/state
```

Verify that the virtual mower has stopped and the cause has cleared.
Wait for `emergency_known: true`, `emergency_active: false` and `AcknowledgeEmergency` in `allowed_commands`.

```sh
ros2 service call /mission/command openmower_interfaces/srv/MissionCommand \
  "{request_id: local-ack-$(date +%s%N), command: AcknowledgeEmergency}"
```

The mower needs a separate command to move again.

## Choose a test

| Goal | Use |
| --- | --- |
| Repeat the dock test with a fresh map | `./pixi run --locked demo` |
| Start on the lawn, cut four passes and stop there | `./pixi run --locked lawn-test`. Open `artifacts/lawn-test/starter-garden/driven/mowing-path.png`. |
| Test a map without a display | [Run a saved map without `--gui`](test/maps/README.md#run-the-map-tests) |
| Test both firmware versions and build a package | [Use the Docker build](docs/development.md) |

### Run without a display

From the [Pixi shell with the ROS setup file loaded](#load-the-ros-commands), start the fast model.

```sh
ros2 launch openmower_bringup mower.launch.py start_sim_broker:=true
```

The default ROS launch uses a compact test yard and V2 firmware.
Use a separate, absolute `data_dir` for each yard. A saved `map.json` takes precedence over the initial map.

| Launch argument | Effect |
| --- | --- |
| `plant_backend:=fast` | Simulate wheel motion, sensors, blade, battery and dock contact. |
| `plant_backend:=gazebo` | Run 3D physics in the saved garden. Add `gazebo_gui:=true` for the window. |
| `simulation_yard:=synthetic` | Use the compact Gazebo yard. The default `auto` and `starter` use the recorded garden for a new directory. |
| `simulation_firmware:=v1` | Run the V1 bridge with virtual serial devices. The default `v2` simulates xbot services. |
| `start_sim_broker:=true` | Start Mosquitto on loopback. Use port 1883 for MQTT and 9001 for WebSocket clients. Omit this option if a broker already runs there. |

The V1 simulator sends UBX by default. To test GGA and GST, set `firmware.services.gps.protocol` to `NMEA` in a copy of the [simulation file](src/openmower_bringup/config/simulation.yaml).
Pass that file with `config:=/absolute/path/to/simulation.yaml`.

Without `data_dir`, ROS uses `~/.local/share/openmower/ros2-gazebo` for the saved Gazebo garden and `~/.local/share/openmower/ros2-simulation` otherwise.
Restart Gazebo after a map or dock change. To attach a window to a running Gazebo server, use `GZ_IP=127.0.0.1 gz sim -g` in the same environment and partition.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| The old build refers to missing files | Move `build/`, `native-build/` and `install/` aside in `ros2/native-sim`. Keep `sim-data/` and `artifacts/`. Build again. |
| `state` waits for a message | Check that `sim` is running. Use the same Pixi environment in both terminals. |
| The mower stays at the dock | Read `command_rejections` and `navigation_ready` in `/mission/state`. Check the [fault guide](src/openmower_diagnostics/README.md). |
| The demo fails a clearance check near the dock | Keep `artifacts/demo/`. Read `drive_error` in `starter-garden/driven/measured-clearance.json` there. Compare `mowing-path.png` with the [dock boundary](docs/starter-garden-clearance.png). Check `run-*/bringup.log` for that attempt. |

The [test reports](docs/development.md#inspect-the-driven-paths-and-mowing-coverage) can include partial paths.
A successful lawn test cannot replace a failed dock test.

For an interactive Pixi run, use this command in the prepared ROS shell.

```sh
openmower --config "$(ros2 pkg prefix --share openmower_bringup)/config/simulation.yaml" \
  --data-dir "$PWD/sim-data" doctor
```
