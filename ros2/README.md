# OpenMower on ROS 2

This workspace runs the mower application on ROS 2 Lyrical. Its default profile runs a simulated mower on loopback. The ROS 1 source and the pinned firmware contracts are in the same checkout. Physical deployment requires a qualified board, ESC, receiver, footprint and drive calibration for the specific mower.

## Run the simulator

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

Set `plant_backend:=gazebo` on the same launch command to use headless Jetty physics. Both backends support `simulation_firmware:=v1` and `simulation_firmware:=v2`. V1 models the board, wheel ESCs and GNSS receiver as serial devices behind the standalone bridge. The V1 receiver emits UBX by default. Set `parameters.ll.services.gps.protocol: NMEA` for position-only GGA and GST over the same serial path. V2 speaks the firmware's xbot services. Gazebo supplies chassis pose, wheel motion and charger contact. The default yard includes a dock, lawn and raised bed. The tests compare the swept blade and chassis against saved geometry and exercise forced process death with a recoverable job.

The V1 and V2 position-only NMEA missions use a longer lawn to leave room for each profile's GNSS heading baseline after resuming. Each mission checks its recording for a new heading that localization accepted from GNSS displacement, a matching RTK fix and valid undocked localization after explicit `Resume` and before physical dock contact. The mission ends with confirmed charging.

The optional simulation broker listens on loopback at port 1883 for MQTT and port 9001 for MQTT over WebSocket. Omit `start_sim_broker:=true` if an existing broker already serves that mower. The physical profile uses the installation's configured broker.

In a second sourced shell in the same container, inspect state and control the simulator. Every motion request needs a new request ID. Replaying a request ID returns its recorded response.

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

Each full mission test records a bounded MCAP trace. Run `ros2 bag info <mission-trace-directory>` to inspect it. Use the replay command below to see positions and mission transitions.

## Run the packaged mower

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

The importer reads `OM_ENABLE_RECORDING`, `OM_ENABLE_RECORDING_ALL`, `RECORDINGS_PATH`, `OM_SNAPSHOT_DURATION` and `OM_SNAPSHOT_MEMORY_PER_TOPIC`. ROS 2 uses an aggregate snapshot cache. The old per-topic MiB value becomes the initial total MiB limit. Set `snapshot_cache_mib` to the memory budget appropriate for the mower.

## Import settings and make a backup

Use one `mower_params.yaml` for the mower. `hardware` selects the generation, model, calibrated geometry and commissioning state. `parameters` preserves the old names and vendor fields. `nodes` holds explicit ROS 2 overrides. The importer takes a directory containing the existing YAML. For older shell installations, supply a file of resolved literal assignments with `--shell`. Keep configuration and job data in separate directories.

```sh
ros2 run openmower_bringup mower_config import /old/config /new/config/mower_params.yaml \
  --model YardForce500 --hardware v1 --esc xesc_mini
ros2 run openmower_bringup mower_config check /new/config/mower_params.yaml
# Run import-data on a copy of the old data volume.
ros2 run openmower_bringup mower_config import-data /new/data
ros2 run openmower_bringup mower_config backup /new/config /new/data /backups/mower-1.zip
ros2 run openmower_bringup mower_config restore /backups/mower-1.zip /restored/mower-1
```

Stop the application for a consistent private backup. Archives include credentials and map data. Restore into a new directory. Map JSON, the original bags and custom keys are preserved. An interrupted ROS 1 job retains its original progress for inspection and requires `RestartArea` or `DiscardJob`. V1 relative positioning using RELPOSNED was retired. For V1 absolute positioning select a receiver with fixed RTK and usable uncertainty information.

The physical emergency store defaults to `/var/lib/openmower/safety` and is shared across restores on the same mower. Its directory must be writable by the supervised comms process. A system service can set `OPENMOWER_SAFETY_DIR` to a separate durable path outside the data volume. Keep the hardware inhibited through a host replacement or rollback. The ROS 1 software can request an emergency reset at startup. Restore its original volume with the independent inhibit in place and verify stopped hardware and released serial claims before handoff.

## Hardware and interchangeable modules

Imported hardware starts uncommissioned. Measure the chassis polygon in meters around `base_link`, wheel separation, encoder ticks per meter, and linear and angular speed at full duty. Set `hardware.footprint`, the `nodes.mower_comms` calibration values and the actual V2 firmware address in `hardware.peer_ip`. Preserve the board's `ll.board` variant. Use an independent stop and blade-off commissioning to verify direction, stopping distance and clearance before enabling mowing on a physical profile. A saved map that cannot accommodate the measured mower remains available for blade-off preview.

With a single antenna, a stationary V1 or V2 mower can have a fixed RTK position before it knows which way it faces. An aligned charging dock can establish heading. During straight travel, localization can also use measured GNSS displacement and signed wheel motion. A UBX receiver can supply course and its accuracy. Once heading is established, the mower tracks turns while the calibrated wheel encoders and gyro agree within the estimator's uncertainty limit. If `openmower doctor` reports `HEADING_UNCONFIRMED`, check dock alignment, GNSS reception, wheel calibration and gyro feedback. On V1 NMEA receivers, enable GGA for position and GST for measured uncertainty.

`HEADING_MOTION_STALE` means a gap in rotation feedback interrupted heading tracking. Compare timestamps on `/hardware/twist`, `/hardware/imu` and `/localization/pose` in the recording. `HEADING_CONFIDENCE_EXHAUSTED` means heading uncertainty reached the permitted limit. A fixed RTK position alone cannot restore heading while parked. Use the approved dock alignment or heading calibration for the mower.

Select `UBX` or `NMEA` with `parameters.ll.services.gps.protocol` in the central YAML. The V1 bridge reads the receiver's serial data directly. On V2 the board decodes the sentences and reports each current observation over xbot. Holding the same coordinates while parked is normal. If an older V2 board keeps reporting RTK fixed after the receiver has lost its fix, check the installed firmware revision and the upstream report. That board behavior makes a repeated old observation indistinguishable from a genuine stationary fix on the host. [V2 firmware issue 96](https://github.com/xtech/fw-openmower-v2/issues/96)

The xbot reference estimator is the default. CI also runs `robot_localization` on the same synthetic sensor stream. Its comparison with the reference is saved in `artifacts/localization/errors.json`.

| Package | Operator or developer entry point |
|---|---|
| `mower_comms` | One xbot client process with an internal ROS node per service. V2 uses native firmware and supports [sound synchronization](src/openmower_bringup/SOUNDS.md). V1 uses the separately built [C++ bridge](../native/README.md). |
| `openmower_mission` | The [YASMIN statechart](src/openmower_mission/graph/mission_v1.xml), [commands and behavior guide](src/openmower_mission/README.md), state query and transition history. |
| `openmower_map` | Editable and versioned polygon map, dock selection, legacy import and derived occupancy grid. The first stored dock is the default until selected otherwise. |
| `openmower_coverage` | Select `nodes.coverage.provider_action`. Slic3r is the default. The [Fields2Cover 2.1.1 provider](src/openmower_navigation/README.md) supports straight swaths. `coverage/providers/example` is a working independent planner with `outline_count: 0`. Community planners can implement `LegacyPlanPath` through the ROS 2 adapter. |
| `openmower_navigation`, `openmower_perimeter` | [Nav2 transit, cut and dock controllers](src/openmower_navigation/README.md). A deployed wire receiver can provide `/mower/perimeter` and `/mower_service/perimeter_listen`. |
| `openmower_teleop` | [USB controller setup, recording buttons and remote handoff](src/openmower_teleop/README.md). Xbox, PS3, Shield, Steam and Switch Pro presets use the same manual motion guard. |
| `openmower_localization`, `openmower_ntrip` | Wheel/IMU/GNSS reference estimation, map coordinates, actual observation freshness, heading confidence and NTRIP corrections. |
| `openmower_gateway` | [MQTT contracts](src/openmower_gateway/README.md) for existing apps and Home Assistant. The local broker and configured owner broker are independent of project telemetry. |
| `openmower_diagnostics` | [Fault catalogue, local support preview and telemetry settings](src/openmower_diagnostics/README.md). |

## Troubleshooting and sharing

Start with `openmower doctor`. It reads local observations, explains the cause and suggests the next physical or software check. It also works when ROS or MQTT has stopped. Supply the same paths used at launch. On V1 the native bridge emits bounded local health records even when ROS cannot reach the board.

```sh
openmower --config /new/config/mower_params.yaml --data-dir /new/data doctor
openmower --config /new/config/mower_params.yaml --data-dir /new/data support
openmower --config /new/config/mower_params.yaml --data-dir /new/data telemetry get
openmower --config /new/config/mower_params.yaml --data-dir /new/data telemetry preview FULL
```

The local owner console offers settings Apply, Save, and a preview of each telemetry level. Enable the owner RPC and its MQTT ACL, then open the console on the mower's loopback interface or through an SSH port forward. The operator guide includes the broker settings and sign-in instructions. [Owner console](src/openmower_gateway/README.md)

Sharing defaults to `NONE`. LOW contributes a few allowlisted counters to private aggregates. FULL can include local map geometry, mowing traces, structured events and coarse time offsets. A garden can remain recognizable after removing its GPS datum. Inspect the preview before confirming. Project uploads require a separately provisioned transport and consent. CI uses synthetic data and private endpoints. Local diagnosis and mowing work with sharing off. [Telemetry, retention and deployment](src/openmower_diagnostics/README.md)
