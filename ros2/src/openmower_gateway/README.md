# MQTT gateway

[Architecture](../../docs/architecture.md) · [Mission commands](../openmower_mission/README.md) · [Owner console](#installation-settings-and-consent)

Bringup starts `mqtt_gateway`. For a standalone instance, run `ros2 run openmower_gateway mqtt_gateway`.
The gateway connects to the host broker as a client. Mission control can run without a broker.

## Connect a client

Set these options under `nodes.gateway` in [`mower_params.yaml`](../../docs/installation.md).

| Connection | Settings |
| --- | --- |
| Local broker | `mqtt_host`, `mqtt_port`, `mqtt_prefix`, `mqtt_username`, `mqtt_password`, `mqtt_tls`. Defaults to `127.0.0.1:1883` with an empty prefix. |
| Browser | Use MQTT over WebSocket. The simulation broker listens on loopback port 9001. |
| Optional second broker | Set `external_mqtt_enabled` and the `external_mqtt_` options `host`, `port`, `topic_prefix`, `username`, `password` and `tls`. Each broker has its own subscriptions and replies. |

For control, the gateway requires MQTT 5. It starts a clean session on reconnect and preserves the original retain flag.
Apps and Home Assistant can use MQTT 3.1.1 with the same broker.
For an MQTT 3.1.1 second broker, set `external_mqtt_read_only: true`.
It receives observations and supports read-only requests. All Home Assistant actions show as disabled.
Check the ROS topic `/gateway/status` for connection errors.

### Read the mower state

Subscribe to `availability` and `mission/state/json`. Add the configured prefix to all MQTT topics.
Check availability and data freshness before using retained values.

| Delivery | Topics |
| --- | --- |
| Retained state | `availability`, `mission/state/json`, `actions/json`, `map/json`, `map_overlay/json` |
| Retained metadata | `version/json`, `capabilities/json`, `params/json`, `params/info/json`, `sensor_infos/json` |
| Live updates | `robot_state/json`, `position/json`, `events/json`, `sensors/<id>/data`, `rpc/response` |
| Local broker only | `diagnostics/json` and the owner channel |

The mission snapshot includes the revision, permitted commands, rejections, area, progress and recording state.
`NAVIGATION_TEST` and `blade_off_test` in `robot_state/json` identify a drive with the blade off.

### Use JSON-RPC

Subscribe to `rpc/response` before publishing a request to `rpc/request`.
For example, read the current mission state with this JSON.

```json
{"jsonrpc":"2.0","id":"read-1","method":"mission.get_state","params":{}}
```

Use a string ID of 1 to 128 characters. Use a new ID for each change.
For `mission.command`, use up to 123 printable ASCII characters without spaces.
The gateway adds `mqtt:` to the ROS request ID.
The gateway reserves IDs for durable changes for seven days, up to 4096 entries.
It rejects retained or repeated control input. The request limit is 1 MiB.

| Method | Use |
| --- | --- |
| `rpc.methods` | List methods for this channel. |
| `mission.command` | Supply `command`, optional `argument` and optional `expected_revision`. The gateway checks the current mission revision on every ROS request. |
| `map.get`, `map.replace` | Read the map and revision. Use named `map` and `expected_revision` to detect other edits. The app's positional form uses the current revision and preserves unknown extensions. |
| `mowing.plan` | Preview a saved `area_id` through `/coverage/plan`. A draft `outline` with optional `obstacles` goes to the preview provider. Both use the current mission angle progression when available. |
| `events.history`, `position.history` | Read bounded SQLite history. Replies can reach 8 MiB. Bringup sets `history_path` to `data_dir/gateway.sqlite3`. The backup includes it. |
| `diagnostics.get` | Read the local [operator report](../openmower_diagnostics/README.md). |

Preview paths include `is_outline`, `outline_known` and original point indices.
They respect `mow_angle_offset_is_absolute`. A draft preview ID cannot authorize a cut.

ROS providers register via `/xbot/rpc/register`. Renew before the lease expires.
Read `/xbot/rpc/request` and reply on `/xbot/rpc/response` with the request's `call_id` and your `node_id`.
External broker services can use `meta.*` and `ext.*`.

### Home Assistant, joystick and simulation

- Home Assistant sends an ID from `actions/json` to `action`. The gateway checks the mission before sending the corresponding ROS command.
  Recording buttons can open a paused session, collect a polygon or record a dock.
- The app joystick sends BSON axes `vx` and `vz` in the range −1 to 1 to `teleop`.
  Release the joystick before driving in a new recording session or after input expiry.
  The gateway checks hardware, recording state, frame rate and velocity. Silence, disconnection or lost permission stops the request.
- In simulation, `sim.state.get` lists available methods.
  [Simulator controls](openmower_gateway_runtime/simulation.py) change stop, movement, battery (`full` or `volts`), GPS quality and position.
  The gateway checks the resulting observations where available.
  `sim.twist.set` requires a neutral input and fresh updates during recording.
  Clearing a stop still requires mission acknowledgement.

## Installation settings and consent

### Enable the owner console

Use a broker with named accounts and topic access controls.
The default simulation broker permits anonymous access and leaves the owner channel disabled in the stock profile.

1. Give the owner and gateway separate accounts. Deny anonymous, app and automation accounts access to owner topics.
   For an empty prefix, add these permissions to the existing Mosquitto access list.

   ```text
   user mower-owner
   topic write owner/rpc/request
   topic read owner/rpc/response

   user mower-gateway
   topic read owner/rpc/request
   topic write owner/rpc/response
   ```

2. Configure `mqtt_username`, `mqtt_password` and `mqtt_tls` for the gateway.
   Set `local_owner_rpc_enabled: true` and `owner_ui_enabled: true`.
   Simulation enables the page with the owner channel unless you explicitly disable the page.
3. Open `http://127.0.0.1:8765/` on the mower and sign in with the owner broker account.
   From another computer, first run `ssh -L 8765:127.0.0.1:8765 mower`.
   Use `owner_ui_port` for another port.

The page uses a short-lived local session, same-origin requests and the same broker permissions.
The app's `meta.config.*` settings require a separate deployment provider.

### Apply, save or restore

`params/json` contains effective values and the datum.
`params/info/json` describes editable fields, availability and restart requirements.
All saved mission settings use `nodes.mission` in the schema 3 installation file.

| Owner method | Effect |
| --- | --- |
| `params.get`, `params.preview` | Compare effective and saved values, or validate an edit. |
| `params.set` | Apply an edit such as `{"params":{"outline_count":2}}` to the idle mission. It must have no active or recoverable job. |
| `params.save` | Merge `{"expected_revision":"…","params":{"outline_count":2}}` into the YAML file. Concurrent edits cause a revision conflict. |
| `params.rollback` | Supply the current revision to restore saved values to the idle mission. |
| `telemetry.get`, `telemetry.preview`, `telemetry.set` | Check actual sharing. Preview a level, then submit `level` and `confirmation`. `NONE` requires no token. These operations use the [CLI consent policy](../openmower_diagnostics/README.md#project-telemetry). |

Apply and save are separate operations. New previews and goals use the live values.
[Live settings](openmower_gateway_runtime/settings.py) include coverage, pause, GPS limits, contact time, reversible blade direction and path approach.
Fields with `apply_mode: restart` include docking geometry, delays, rain response and absolute angle selection.

## Sensors, preview and heatmaps

Stock sensors include battery, charger, motor temperature, RPM, current and GPS accuracy.
The gateway publishes only fresh, finite numeric samples.
Check `sensors/<id>/availability` for missing or stale readings.

For a custom sensor, publish [`SensorReading`](msg/SensorReading.msg) on `/sensors/readings`.
Include a current ROS timestamp, unique ID, name, unit, value type and measurement.
Use letters, digits and underscores. Start with a letter or underscore.
Numeric sensors can include ranges and critical limits. Text sensors only report observations.

Set `heatmap_sensor_ids` to a comma-separated list such as `om_v_battery,om_gps_accuracy`.
Each local heatmap stores the latest fresh reading per 20 cm cell, up to 4096 cells.
A map change clears the cache. Custom sensors can appear after startup.
Use `heatmap.get` or the transient-local ROS topic `/heatmap/<sensor_id>` (`PointCloud2`).

## Local client acceptance

Load the ROS workspace and use the [app revision from CI](../../../.github/workflows/ros2-simulation.yaml).
Run from the repository root on isolated loopback.

```sh
export OPENMOWER_MODERN_JSON_FIXTURE=/tmp/openmower-mqtt.json
python3 -m pytest -q \
  ros2/src/openmower_gateway/test/test_mosquitto.py::test_leaf_brokers_publish_state_and_guard_ros_commands
npm ci --prefix /path/to/openmower-app --ignore-scripts --no-audit --no-fund
node ros2/tools/test-modern-app.mjs /path/to/openmower-app "$OPENMOWER_MODERN_JSON_FIXTURE"
```

This checks captured MQTT messages, generated RPCs and browser joystick frames.
For browser tests, build the [app](https://github.com/xtech/openmower-app) and serve it against the simulation broker.

For Home Assistant, run `ros2/tools/test-home-assistant BUILT_WORKSPACE OPENMOWER_RELEASE_ZIP ROS_IMAGE`.
The runner checks the [HACS 0.6.3 archive](https://github.com/vermut/ha_openmower/releases/tag/v0.6.3) checksum and manifest.
It also accepts a local integration checkout.
The test verifies entity identities, saved automation and ROS commands after restart.

<details>
<summary>Run the Home Assistant fixture manually</summary>

Use a disposable Home Assistant 2026.11.3 installation with HACS OpenMower 0.6.3 and a fresh configuration.
Share an isolated loopback network with the ROS test. The fixture creates a user, registry, integration and automation.

```yaml
config:
automation: !include automations.yaml
input_boolean:
  run_openmower:
    name: Run OpenMower
```

Set `automations.yaml` to `[]`.
Run [`test_ha_contract.py`](test/test_ha_contract.py) with `OPENMOWER_HA_CONTRACT=1`.
`OPENMOWER_HA_URL` defaults to `http://127.0.0.1:8123`. `OPENMOWER_HA_MQTT_PORT` defaults to `11883`.

</details>
