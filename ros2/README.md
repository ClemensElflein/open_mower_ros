# OpenMower on ROS 2

This workspace runs the mower application on ROS 2 Lyrical. Its default profile runs a simulated mower on loopback. The standalone V1 bridge and the V2 client use the pinned xbot framework and service definitions. Physical deployment requires a qualified board, ESC, receiver, footprint and drive calibration for the specific mower.

## Run the simulator

### Run locally with Pixi

On Linux x86_64, open a desktop terminal at the repository root. This setup keeps ROS 2, Gazebo and the build in `ros2/native-sim`. It needs no system ROS installation or Docker. Allow space for about 7 GB of installed files plus downloads and recordings. The first build needs internet access and takes several minutes.

After a successful build, run `./pixi run --locked demo` from `ros2/native-sim`. On a fresh checkout, install the pinned Pixi executable locally and build once. If Pixi is on your PATH, skip the download and use `pixi` in place of `./pixi`.

```sh
cd ros2/native-sim
curl -fL https://github.com/prefix-dev/pixi/releases/download/v0.86.0/pixi-x86_64-unknown-linux-musl.tar.gz -o pixi.tar.gz
echo '2cc953162d7e5d2023d2063743c7c7a1a1f3230d603e25203943246309803479  pixi.tar.gz' | sha256sum -c - && tar -xzf pixi.tar.gz pixi
./pixi run --locked build
./pixi run --locked demo
```

**Rebuilding an older checkout.** Start with fresh `build/`, `native-build/` and `install/` directories under `ros2/native-sim`. Move any existing ones aside before running the build. Reused CMake caches can point to moved sources, and old installs can retain removed executables. Keep `sim-data/` and `artifacts/`. Use an empty build directory for `test-workspace` and packaging too.

**Watch a dock start.** The demo verifies charging and standstill at the saved dock. It asks the mission to undock, drive to *Liegefläche*, mow four passes and return to charge. A failed drive exits with status 1. Open `artifacts/demo/starter-garden/driven/mowing-path.png` to see the drive. The same directory contains `measured-clearance.json` and the logs under `run-*/`. [Gazebo at the dock](docs/gazebo-dock.png) · [Measured round trip](docs/starter-garden-dock-run.png)

The dock may sit outside the drive area. The mower follows the direct exit and final approach with the blade off, using local odometry. These legs ignore the map. Nav2 uses the chassis footprint and costmap for the trip between the approach point and the lawn. The 60.9 cm mowing inset consists of 47.9 cm from the rear axle to the farthest corner plus 13 cm for tracking error. [Dock and access detail](docs/starter-garden-clearance.png)

**Watch the separate mowing test.** Run `./pixi run --locked lawn-test`. The CI scenario starts directly on *Liegefläche* from the first physics frame. Gazebo follows four planned passes and closes after verified standstill. Open `artifacts/lawn-test/starter-garden/driven/mowing-path.png` for the measured path. The same directory contains coverage and clearance reports and a `run-*` directory for each recording. The compact test yard exercises full dock departures and returns.

**Explore the yard manually.** Run `./pixi run --locked sim` to open Gazebo at the dock and keep it running. In another terminal in the same directory, run `./pixi run --locked state` to see the mission state and available commands. Use Ctrl+C in the launch terminal to stop the simulator. Run only one simulator at a time. The firmware and broker use fixed loopback ports.

Interactive mode keeps the map and mission data in `sim-data/`. The demo and lawn test each use a fresh copy of the [recorded example](test/maps/starter-garden/map.json). Pixi selects Cyclone DDS on ROS domain 71 with local discovery. To use ROS commands directly, run `./pixi shell` and then `source install/setup.zsh` in Zsh or `source install/setup.bash` in Bash. Rebuild after source changes.

The native build targets local simulation with the stock Slic3r planner. It uses RoboStack, the project's pinned Nav2 and YASMIN releases, the standalone V1 bridge and a local WebSockets-enabled broker. It builds `ros_gz_bridge` 3.0.12 for the [upstream shutdown fixes](https://github.com/gazebosim/ros_gz/blob/3.0.12/ros_gz_bridge/CHANGELOG.rst). Use the CI build below for the full test suite and deployment packages.

### Run the CI simulator build

Start in the repository root on a machine with Docker. The initial build downloads the pinned source dependencies and the Lyrical toolchain. Allow a few gigabytes of free disk space.

```sh
git submodule update --init --recursive
docker build -f ros2/docker/Dockerfile -t openmower-ros2:local .
mkdir -p .ros2-work
# The container writes build products and synthetic mower data to .ros2-work.
docker run --rm -it --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD:/repo:ro" -v "$PWD/.ros2-work:/work" openmower-ros2:local bash
```

In that shell, build and run the test suite. It compiles the stand-alone V1 application, ROS interfaces and all ROS packages. The suite exercises both the fast plant and Gazebo on the firmware wire. Each wire simulator needs its own network namespace because xbot uses fixed ports.

```sh
/repo/ros2/tools/test-workspace /work/build
source /work/build/install/setup.bash
ros2 launch openmower_bringup mower.launch.py data_dir:=/work/simulation start_sim_broker:=true
```

The default `fast` backend uses a custom differential-drive model. It integrates wheel motion and models the blade, battery, sensors and dock contact. With `plant_backend:=gazebo`, Gazebo Jetty simulates wheel motion, chassis collisions and charging contact in a 3D yard built from the saved map. Both backends run the production mission, navigation, localization and mower communications. Select `simulation_firmware:=v1` to connect the standalone V1 bridge to emulated serial devices, or `simulation_firmware:=v2` to exercise the firmware’s xbot services. The V1 receiver emits UBX by default. Set `firmware.services.gps.protocol: NMEA` for position-only GGA and GST over the same serial path.

The V1 and V2 position-only NMEA missions use a longer lawn to leave room for each profile's GNSS heading baseline after resuming. Each mission checks its recording for a new heading that localization accepted from GNSS displacement, a matching RTK fix and valid undocked localization after explicit `Resume` and before physical dock contact. The mission ends with confirmed charging.

The optional simulation broker listens on loopback at port 1883 for MQTT and port 9001 for MQTT over WebSocket. Omit `start_sim_broker:=true` if an existing broker already serves that mower. The physical profile uses the installation's configured broker.

### Inspect mission state and control the simulator

In another sourced shell in the same environment, inspect state and control the simulator. Every motion request needs a new request ID. Replaying a request ID returns its recorded response.

```sh
ros2 topic echo --once --qos-durability transient_local /mission/state
ros2 service call /mission/command openmower_interfaces/srv/MissionCommand \
  "{request_id: local-test-1, command: StartNavigationTest}"
ros2 service call /simulation/stop std_srvs/srv/SetBool '{data: true}'
ros2 service call /simulation/stop std_srvs/srv/SetBool '{data: false}'
ros2 service call /mission/command openmower_interfaces/srv/MissionCommand \
  "{request_id: local-ack-1, command: AcknowledgeEmergency}"
```

The state message lists the commands the mower can accept and explains rejected commands. `StartNavigationTest` keeps the blade off and earns no mowing progress. `StartMowing` requires measured blade feedback. After an emergency, clear the cause, acknowledge it and issue a separate command. `Pause`, `Resume` and `Dock` all use the same service as the panel and MQTT gateway. To reproduce a failure, keep the test's `artifacts` directory, which contains launch logs and the synthetic mission checkpoint and event history.

The mower saves the job and checks readiness again before moving. If blade feedback expires during that write, the command returns `BLADE_CONFIRMATION_UNAVAILABLE` and the saved job stays Paused. Check the blade feedback in `openmower doctor`. If this recurs with live sensor readings, check storage latency and mission process timing. Once the state lists `Resume`, a new request ID can resume the saved job.

If the mower reports `NAVIGATION_NOT_READY`, run `openmower doctor`. It distinguishes service discovery, an unanswered or expired readiness check, and a manager that reported inactive nodes. The mission state names the service it checked. In a sourced shell on the same ROS domain, query the default service with `ros2 service call /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger '{}'`. The mower needs its own fresh active reply. A paused mower still needs a separate `Resume` command.

Each full mission test records a bounded MCAP trace. Run `ros2 bag info <mission-trace-directory>` to inspect it. Use the replay command below to see positions and mission transitions.

### Watch the live Gazebo yard

This command starts the mower and opens Gazebo in a sourced ROS 2 workspace with a graphical display.

```sh
ros2 launch openmower_bringup mower.launch.py plant_backend:=gazebo gazebo_gui:=true
```

The Gazebo view shows green lawns, tan access areas, raised brown obstacles and the selected charging dock. Closing the window leaves the simulated mower running. To attach to a headless run, use `GZ_IP=127.0.0.1 gz sim -g` in the same environment and Gazebo partition.

With `simulation_yard:=auto` or `simulation_yard:=starter`, a fresh Gazebo data directory gets the recorded garden. An existing `map.json` takes precedence. For a direct ROS launch, the default directory is `~/.local/share/openmower/ros2-gazebo`. Use `data_dir:=/absolute/path` for another saved yard. Restart Gazebo after editing the map or changing the dock so it can regenerate the meshes and collision shapes. Use `simulation_yard:=synthetic` with a separate fresh directory for the compact test yard.

Two powered rear wheels drive the mower. Two passive front casters swivel and roll independently. The simulation assumes a 0.60 m × 0.44 m chassis, a 0.376 m rear track and a 0.35 m distance from the rear axle to each caster pivot along the chassis. The rear axle defines the pose origin. The navigation footprint extends 0.175 m behind it and 0.425 m ahead. [Front caster view](docs/gazebo-casters.png)

Use `/simulation/observed_odom` or `/simulation/pose_sensor` for the measured chassis pose in `simulation_world`. Wheel odometry on `/simulation/odom` starts at zero in `simulation_wheel_odom`, independent of the dock pose. Gazebo publishes its wheel transform separately on `/simulation/wheel_odom_tf`.

![Gazebo following the four-wheel mower across the recorded starter lawn](docs/gazebo-yard.png)

On Linux with X11 or XWayland, use this version of the Docker shell command above. It passes a display cookie to the container and supports software rendering. Run the same `source /work/build/install/setup.bash` and launch commands inside.

```sh
xauth_file=$(mktemp)
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$xauth_file" nmerge -
docker run --rm -it --network none --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -e DISPLAY -e XAUTHORITY=/tmp/openmower.xauth -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$xauth_file:/tmp/openmower.xauth:ro" \
  -v "$PWD:/repo:ro" -v "$PWD/.ros2-work:/work" openmower-ros2:local bash
rm -f -- "$xauth_file"
```

### Inspect the driven paths and mowing coverage

Open the **ROS 2 simulation** GitHub Actions run and select **Download driven paths and measured mowing coverage** in its summary. The small `mowing-paths-<runner>` artifact contains a `mowing-path.png` and `mowing-coverage.json` for each recorded mission. Successful pull requests publish these plots too. Locally, look in the build directory under `artifacts/mission`, `artifacts/mission-outlines` and `artifacts/mission-fill`. [CI workflow](../.github/workflows/ros2-simulation.yaml)

The plot puts the accepted coverage plan beside the path measured by the simulated chassis. It distinguishes travel with a stopped blade, travel at cutting RPM and intervals with unknown feedback. The shaded area uses the configured deck width. Overlapping passes count once. The whole-lawn percentage uses the saved mowable surface with obstacles and holes removed. A second percentage compares the measured cut against the planned swaths. This is a geometric estimate of the cut.

CI checks the swept chassis and blade against the map, verifies completion of the planned cut segments, interrupts and resumes the job, and requires measured charging on return. A separate outline mission follows the lawn and the interior exclusion. The five-pass fill mission must cover at least 95% of a fixed 0.825 m² interior rectangle, independent of the planner’s answer. Each completed plot ends at the verified return to charging, before the fixture exercises its placement controls. Failed runs keep partial observations when available.

![Five-pass CI run showing the accepted plan beside the driven path, confirmed blade swath and marked interior](docs/mowing-path.png)

### Test a real mower map

Put each export at `ros2/test/maps/<yard-name>/map.json`. CI discovers new directories automatically for planning and fast simulation. It loads each map through the ROS map server, checks the occupancy grid and calls the stock Slic3r planner for every active mowing area. It then runs the mission, navigation, localization and V2 mower communications on the saved coordinates. [Map fixtures and expectations](test/maps/README.md)

The `real-maps/<yard-name>` artifact contains a plan overview for the entire property and the fast simulator's dock-start result. Gazebo writes the corresponding starter garden result under `gazebo-maps/starter-garden/driven`. Both dock starts are required. The drive test checks every observed pose before authorization and measures the path from authorization onward. A blocked route fails CI even when every lawn test passes.

CI also verifies V1 and V2 charging and pose at the recorded starter dock in Gazebo. Separate V2 lawn tests check three passes in the fast simulator and four in Gazebo. Their plots and reports go to `lawn-tests/<backend>/starter-garden/driven`. Both firmware profiles run full Gazebo round trips on the compact synthetic yard. [Full starter garden plan](docs/starter-garden-plan.png) · [Measured Gazebo passes](docs/starter-garden-gazebo.png) · [Measured fast-simulator passes](docs/starter-garden-drive.png)

### Regenerate a recorded path plot

To regenerate a plot from a retained test mission, extract its full qualification artifact and run this in the sourced build container. Supply the individual run directory containing `mission-trace`, `mower.yaml` and `data/map.json`.

```sh
python3 /repo/ros2/src/openmower_simulation/test/report_mission.py /work/path/to/mission-run \
  --output-dir /work/mowing-report
```

## Run the packaged mower

On V1 and V2 hardware the host serves the web app and runs the MQTT broker.
The mower connects as an MQTT client. Set `nodes.gateway.mqtt_host` and
`nodes.gateway.mqtt_port` to the host broker's reachable address and port.
The default `127.0.0.1:1883` works when the mower shares the host's network
namespace. A container on a bridge network needs a reachable hostname or IP.
Configure MQTT over WebSocket on the host for browser clients.

The `simulate` command starts its own loopback broker for isolated testing.
Hardware profiles reject `start_sim_broker:=true`.

After building and testing as above, leave the build container. Package its install directory on the same architecture.

```sh
ros2/tools/package-image .ros2-work/build/install openmower-mower:local openmower-ros2:local
ros2/tools/test-image openmower-mower:local
docker volume create openmower-simulation
docker run --rm --init --network none --name openmower-sim \
  -v openmower-simulation:/home/openmower/.local/share/openmower \
  openmower-mower:local simulate
```

The image starts as user 10001. Mount the physical installation's writable configuration directory at `/etc/openmower`. It must contain `mower_params.yaml`; saving settings replaces this file atomically. Use separate writable persistent volumes at `/var/lib/openmower/data` and `/var/lib/openmower/safety`. The latter holds the physical emergency latch across backups and rollbacks. Supply the board network interface or the V1 serial devices and their group permissions for the commissioned mower. The packaged CLI uses the same physical configuration and data paths as bringup. The `simulate` command creates a writable `simulation-config/mower_params.yaml` and a separate `simulation` data directory in the simulation volume. Run `docker exec openmower-sim mower-entrypoint sim-doctor` from another terminal to read that simulator’s live status and map. [Production qualification plan and field gates](PRODUCTION_READINESS.md)

## Record a fault and replay it locally

Recording defaults to off. To retain local observations, add the following to the central YAML. A ROS bag can contain precise positions, device details and operator inputs. It stays in the installation's chosen directory. Project telemetry consent is managed separately.

```yaml
recording:
  mode: diagnostics
  split_mib: 64
  files_per_session: 8
  snapshot_cache_mib: 8
  snapshot_seconds: 120
```

`diagnostics` records selected sensors, transforms, state and command evidence. `all` records all public topics. The optional snapshot keeps a rolling memory buffer even with `mode: off`. Save the recent window with the first command. List the recorded topics or open the observation-only player with the other commands.

```sh
ros2 service call /openmower_snapshot/snapshot rosbag2_interfaces/srv/Snapshot '{}'
ros2 bag info /path/to/recordings/SESSION/snapshot
ros2 launch openmower_bringup replay.launch.py bag:=/path/to/recordings/SESSION/snapshot rviz:=true
```

Each launch writes a private session under `data_dir/recordings`. Set `recording.directory` to an absolute path for another disk. The file limit applies per recorder within a session. Previous sessions remain available for archiving. The player publishes sensors, the saved map and state under `/replay/`. Its RViz preset uses those same names. Headless playback works with `rviz:=false`.

## Configure a mower and make a backup

Use one private `mower_params.yaml` with `schema_version: 3`. Generate it in a writable installation directory in a sourced workspace. Choose `--hardware v1` for the standalone serial bridge or `--hardware v2` for a native xbot board. Both templates start uncommissioned with blade authorization and sharing disabled.

```sh
ros2 run openmower_bringup mower_config init /etc/openmower/mower_params.yaml --hardware v2 --model YardForce500
ros2 run openmower_bringup mower_config check /etc/openmower/mower_params.yaml
```

The model names your installation. It never selects actuator calibration or button wiring automatically. See the [V1](src/openmower_bringup/config/hardware-v1.yaml), [V2](src/openmower_bringup/config/hardware-v2.yaml) and [simulation](src/openmower_bringup/config/simulation.yaml) examples. Older schemas are rejected. Enter the reviewed values into a fresh file. There is no import command.

| YAML section | Contents |
| --- | --- |
| `hardware` | Profile, model, commissioning, footprint, blade authorization, gamepad, V1 bridge or V2 board address and input profile |
| `firmware` | Xbot bind address, board variant and service settings for wheels, positioning, power, sound and IMU |
| `nodes` | Node parameters, including `mission` for mowing rules, `mower_comms` for calibrated speeds and `coverage` for the planner |
| `telemetry` and `recording` | Independent sharing and local recording policies |

For a V2 panel, compare the actual stop, lift and button wiring with the [input layouts](src/openmower_bringup/config/inputs). Set `hardware.input_profile` to the matching filename without `.json`. For a custom layout, set `nodes.mower_comms.input_config_file` to a JSON file beside the installation YAML and leave `input_profile` empty. Review the [input format](src/mower_comms/README.md#v2-input-layouts). On V1, supply the serial devices and ESC settings in `hardware.bridge`, including the actual `blade.has_motor_temp` capability before authorizing mowing.

Use `nodes.mission.mode` to select `manual`, `semi_auto` or `auto`. Set `nodes.mission.cut_width` and `nodes.mission.mowing_distance` in meters. The owner console saves mission changes in this same section.

Stop the application before a backup. Keep configuration and job data in separate directories. The archive includes private credentials, the map and mission data. Restore it to a new directory and inspect it before use.

```sh
ros2 run openmower_bringup mower_config backup /etc/openmower /var/lib/openmower/data /backups/mower-1.zip
ros2 run openmower_bringup mower_config restore /backups/mower-1.zip /restored/mower-1
```

The physical emergency store defaults to `/var/lib/openmower/safety`. The comms process needs write access to this persistent directory. If you set `OPENMOWER_SAFETY_DIR`, keep it outside both backup trees. Restoring settings and jobs leaves the emergency latch intact.

## Hardware and interchangeable modules

Keep the mower uncommissioned while setting up its hardware. Measure the chassis polygon in meters around `base_link`, wheel separation, encoder ticks per meter, and linear and angular speed at full duty. Set `hardware.footprint`, the `nodes.mower_comms` calibration values and the actual V2 firmware address in `hardware.peer_ip`. Set `firmware.board` to the installed board variant. Use an independent stop and blade-off commissioning to verify direction, stopping distance and clearance before enabling mowing on a physical profile. A saved map that cannot accommodate the measured mower remains available for blade-off preview.

With a single antenna, a stationary V1 or V2 mower can have a fixed RTK position before it knows which way it faces. An aligned charging dock can establish heading. During straight travel, localization can also use measured GNSS displacement and signed wheel motion. A UBX receiver can supply course and its accuracy. Once heading is established, the mower tracks turns while the calibrated wheel encoders and gyro agree within the estimator's uncertainty limit. If `openmower doctor` reports `HEADING_UNCONFIRMED`, check dock alignment, GNSS reception, wheel calibration and gyro feedback. On V1 NMEA receivers, enable GGA for position and GST for measured uncertainty.

`HEADING_MOTION_STALE` means a gap in rotation feedback interrupted heading tracking. Compare timestamps on `/hardware/twist`, `/hardware/imu` and `/localization/pose` in the recording. `HEADING_CONFIDENCE_EXHAUSTED` means heading uncertainty reached the permitted limit. A fixed RTK position alone cannot restore heading while parked. Use the approved dock alignment or heading calibration for the mower.

Select `UBX` or `NMEA` with `firmware.services.gps.protocol` in the central YAML. The V1 bridge reads the receiver's serial data directly. On V2 the board decodes the sentences and reports each current observation over xbot. Holding the same coordinates while parked is normal. If an older V2 board keeps reporting RTK fixed after the receiver has lost its fix, check the installed firmware revision and the upstream report. That board behavior makes a repeated old observation indistinguishable from a genuine stationary fix on the host. [V2 firmware issue 96](https://github.com/xtech/fw-openmower-v2/issues/96)

The xbot reference estimator is the default. CI also runs `robot_localization` on the same synthetic sensor stream. Its comparison with the reference is saved in `artifacts/localization/errors.json`.

| Package | Operator or developer entry point |
|---|---|
| `mower_comms` | One xbot client process with an internal ROS node per service. V2 uses native firmware and supports [sound synchronization](src/openmower_bringup/SOUNDS.md). V1 uses the separately built [C++ bridge](../native/README.md). |
| `openmower_mission` | The [YASMIN statechart](src/openmower_mission/graph/mission_v1.xml), [commands and behavior guide](src/openmower_mission/README.md), state query and transition history. |
| `openmower_map` | Editable and versioned polygon map, dock selection and derived occupancy grid. The first stored dock is the default until selected otherwise. |
| `openmower_coverage` | Select `nodes.coverage.provider_action`. Slic3r is the default. The [Fields2Cover 2.1.1 provider](src/openmower_navigation/README.md) supports straight swaths. `coverage/providers/example` is a working independent planner with `outline_count: 0`. Community planners implement the `openmower_interfaces/action/PlanCoverage` action. |
| `openmower_navigation`, `openmower_perimeter` | [Nav2 transit, cut and dock controllers](src/openmower_navigation/README.md). A deployed wire receiver can provide `/mower/perimeter` and `/mower_service/perimeter_listen`. |
| `openmower_teleop` | [USB controller setup, recording buttons and remote handoff](src/openmower_teleop/README.md). Xbox, PS3, Shield, Steam and Switch Pro presets use the same manual motion guard. |
| `openmower_localization`, `openmower_ntrip` | Wheel/IMU/GNSS reference estimation, map coordinates, actual observation freshness, heading confidence and NTRIP corrections. |
| `openmower_gateway` | [MQTT contracts](src/openmower_gateway/README.md) for existing apps and Home Assistant. The local broker and configured owner broker are independent of project telemetry. |
| `openmower_diagnostics` | [Fault catalogue, local support preview and telemetry settings](src/openmower_diagnostics/README.md). |

## Troubleshooting and sharing

Start with `openmower doctor`. It reads local observations, explains the cause and suggests the next physical or software check. It also works when ROS or MQTT has stopped. Supply the same paths used at launch. On V1 the native bridge emits bounded local health records even when ROS cannot reach the board.

```sh
openmower --config /etc/openmower/mower_params.yaml --data-dir /var/lib/openmower/data doctor
openmower --config /etc/openmower/mower_params.yaml --data-dir /var/lib/openmower/data support
openmower --config /etc/openmower/mower_params.yaml --data-dir /var/lib/openmower/data telemetry get
openmower --config /etc/openmower/mower_params.yaml --data-dir /var/lib/openmower/data telemetry preview FULL
```

The optional loopback owner console offers settings Apply, Save and a preview of each telemetry level. On hardware, enable the owner RPC, its MQTT ACL and `nodes.gateway.owner_ui_enabled` to use it. See the [owner console guide](src/openmower_gateway/README.md) for sign-in and port forwarding.

Sharing defaults to `NONE`. LOW contributes a few allowlisted counters to private aggregates. FULL can include local map geometry, mowing traces, structured events and coarse time offsets. A garden can remain recognizable after removing its GPS datum. Inspect the preview before confirming. Project uploads require a separately provisioned transport and consent. CI uses synthetic data and private endpoints. Local diagnosis and mowing work with sharing off. [Telemetry, retention and deployment](src/openmower_diagnostics/README.md)
