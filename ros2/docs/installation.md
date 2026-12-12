# Configure a mower and make a backup

[Architecture](architecture.md) · [Build the image](development.md#run-the-packaged-mower) · [Check the installation](../PRODUCTION_READINESS.md#field-gates)

> [!WARNING]
> Keep the drive and blade independently disabled during setup.
> Leave `hardware.commissioned` and `hardware.enable_blade` at `false`.
> A valid file and a successful simulation cannot verify the physical mower.

## Create the installation file

Load the ROS workspace. Use a private, writable configuration directory.
Select `--hardware v1` for the serial bridge or `--hardware v2` for a native xbot board.
This example creates a V2 file.

```sh
ros2 run openmower_bringup mower_config init /etc/openmower/mower_params.yaml --hardware v2 --model YardForce500
ros2 run openmower_bringup mower_config check /etc/openmower/mower_params.yaml
```

Use `schema_version: 3`. For an older installation, create a new file and transfer each reviewed value.
There is no automatic import. The model name does not select drive calibration or button wiring.

Compare the [V1](../src/openmower_bringup/config/hardware-v1.yaml), [V2](../src/openmower_bringup/config/hardware-v2.yaml) and [simulation](../src/openmower_bringup/config/simulation.yaml) templates.
These settings use paths in the YAML file.

| Section | Set for this mower |
| --- | --- |
| `hardware.footprint` | Measure the chassis polygon around `base_link`. Use at least three `[x, y]` points in metres. |
| `firmware.services.diff_drive` | Set `wheel_distance_m` and `ticks_per_m` from the wheel track and encoders. |
| `nodes.mower_comms` | Set `linear_mps_per_duty` and `angular_rps_per_duty` from the measured speeds at full duty. Check temperature and dock contact limits. |
| `nodes.mission` | Select `manual`, `semi_auto` or `auto` with `mode`. Set deck width (`cut_width`) and pass spacing (`mowing_distance`) in metres. |
| `nodes.coverage` | Select the [planner](../src/openmower_navigation/README.md) with `provider_action`. The default is Slic3r. |
| `hardware.gamepad` | Select the [USB controller and device](../src/openmower_teleop/README.md) if fitted. |

### V1 serial bridge

Set `board_port`, `left.port`, `right.port` and the ESC types under `hardware.bridge`.
Use the fitted blade controller's actual `blade.has_motor_temp` capability.
Check the [bridge settings and controller limits](../../native/README.md).
Bringup writes `data_dir/run/v1-bridge.conf` and starts the bridge.
For a separate bridge process, set `start_v1_bridge:=false`.

### V2 board

Set `firmware.bind_ip` to the host IPv4 address on the board network and `hardware.peer_ip` to the board address.
Check the [firmware variant](../src/mower_comms/README.md) before setting `firmware.board`.

Compare every stop, lift and button input with the [stock layouts](../src/openmower_bringup/config/inputs).
Set `hardware.input_profile` to the matching filename without `.json`.
For a [custom layout](../src/mower_comms/README.md#v2-input-layouts), leave that field empty.
Set `nodes.mower_comms.input_config_file` to the JSON path relative to the YAML file or an absolute path.
See also [V2 sound setup](../src/openmower_bringup/SOUNDS.md).

### Position and heading

Set the following fields under `firmware.services.gps`.

| Input | Settings |
| --- | --- |
| Absolute coordinates (V1 and default V2) | Set `datum_lat` and `datum_long` in degrees to the origin of the saved map. Without this origin, localization rejects absolute fixes. |
| Local coordinates (V2) | Set `absolute_coords: false`. Use the same grid as the saved map. Supply the datum for live NTRIP position reports. |
| V1 receiver | Set `serial_port` and `baud_rate`, or use `device_type: tcp` with `tcp_host` and `tcp_port`. For NMEA, enable GGA for position and GST for uncertainty. |
| V2 receiver | Select `UBX` or `NMEA` with `protocol`. Match `port_index` and `baud_rate` to the board. |

Set `nodes.localization.antenna_offset_x` and `antenna_offset_y` for the antenna position relative to `base_link` in metres.
Verify loss of fix and reacquisition. Older V2 firmware can repeat a previous fixed position after signal loss.
See [V2 issue 96](https://github.com/xtech/fw-openmower-v2/issues/96).

For corrections from an NTRIP server, set `nodes.ntrip.host`, `port` and `mountpoint`.
Set the account and TLS options for that server. Bringup starts the client only on hardware with a configured host.
If the server needs the rover position, check the [GGA and datum settings](../src/mower_comms/README.md#positioning).
Monitor `/ntrip/status`.

A stationary single antenna can give an accurate real-time kinematic (RTK) position without a heading.
Localization uses an aligned dock or GNSS displacement with signed wheel motion to establish heading.
A UBX receiver can also supply course and accuracy. Wheel encoders and the gyroscope track turns.
See the [heading fault checks](../src/openmower_diagnostics/README.md#check-a-fault).

## Prepare the runtime

The host supplies the web app and MQTT broker.
Set `nodes.gateway.mqtt_host` and `mqtt_port` to an address and port reachable from the mower process.
The default `127.0.0.1:1883` requires a shared network namespace.
A container on a bridge network needs a reachable hostname or IP address.
Configure MQTT over WebSocket for browsers. Hardware profiles reject `start_sim_broker:=true`.
See [gateway settings and the owner console](../src/openmower_gateway/README.md).

The [runtime image](development.md#run-the-packaged-mower) runs as UID 10001.
Give it access to the board network or the V1 serial devices and their groups.
Supply these persistent, writable directories.

| Mount | Contents |
| --- | --- |
| `/etc/openmower` | `mower_params.yaml` and custom files. Mount the directory so the settings tool can replace the file atomically. |
| `/var/lib/openmower/data` | Map, checkpoints, command history, diagnostics and local recordings. |
| `/var/lib/openmower/safety` | Physical emergency latch. Keep it separate from configuration and data, including when you override `OPENMOWER_SAFETY_DIR`. |

Run `mower_config check` again after edits. It checks the file and V2 input definitions.
Bringup performs further checks on [runtime parameters](../src/openmower_bringup/openmower_bringup/runtime.py).
Before a change of installation, stop the old processes and verify release of all serial devices and xbot claims.
Complete the [bench and field checks](../PRODUCTION_READINESS.md#field-gates) for this combination of parts and software.

The image's `mower` command uses the paths above. The equivalent ROS command in a prepared workspace is

```sh
ros2 launch openmower_bringup mower.launch.py \
  config:=/etc/openmower/mower_params.yaml data_dir:=/var/lib/openmower/data
```

Check the [local status](../src/openmower_diagnostics/README.md). Project sharing defaults to `NONE` and is independent of MQTT, NTRIP and recordings.

## Back up and restore

Stop the application. Use separate configuration and data directories.
Choose a new archive outside both directories. Protect it because it can contain credentials and precise positions.

```sh
ros2 run openmower_bringup mower_config backup /etc/openmower /var/lib/openmower/data /backups/mower-1.zip
ros2 run openmower_bringup mower_config restore /backups/mower-1.zip /restored/mower-1
```

Restore requires a new directory. It verifies checksums and creates `config/` and `data/`.
Inspect both before use. The backup excludes `data/run/` and the physical emergency latch.
Review sharing again after a restore.

## Record a fault and replay it locally

Recording is off by default. To record selected observations and commands, add this section to `mower_params.yaml`.

```yaml
recording:
  mode: diagnostics
  split_mib: 64
  files_per_session: 8
  snapshot_cache_mib: 8
  snapshot_seconds: 120
```

Use `mode: all` to record all public topics. Quote `mode: "off"` to stop continuous recording.
A positive snapshot cache and duration keep a rolling buffer of **all topics** even with continuous recording off.
Bags can contain precise positions, device details and operator inputs.

Each launch creates a private session under `data_dir/recordings`.
Use an absolute `recording.directory` to select another disk.
The file limit applies per recorder in each session. Archive old sessions separately.

Save the snapshot, inspect the bag and replay it. Replace the sample path with the session directory.

```sh
ros2 service call /openmower_snapshot/snapshot rosbag2_interfaces/srv/Snapshot '{}'
ros2 bag info /path/to/recordings/SESSION/snapshot
ros2 launch openmower_bringup replay.launch.py bag:=/path/to/recordings/SESSION/snapshot rviz:=true
```

The player publishes selected observations, map and state under `/replay/` and excludes actuator commands.
Use `rviz:=false` without a display.
