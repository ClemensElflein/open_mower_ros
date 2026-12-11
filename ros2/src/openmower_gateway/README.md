# OpenMower MQTT gateway

Run `ros2 run openmower_gateway mqtt_gateway` or use the mower bringup. The gateway connects to local Mosquitto at `127.0.0.1:1883` by default. Keep Mosquitto's WebSocket listener on port 9001 for deployed browser apps. The separate `legacy_remote_enabled` listener accepts the old binary WebSocket joystick frames on port 9002 and binds to loopback by default.

Control connections require MQTT 5. The gateway requests the original retain flag on every delivery and opens a clean session on every reconnect. Mosquitto 2, used by the simulation stack, supports those features. The apps and Home Assistant can continue connecting to Mosquitto using MQTT 3.1.1. An MQTT 3.1.1 owner broker can receive observations and read-only RPC with `external_mqtt_read_only:=true`. Its action metadata shows every action disabled. Check `gateway/status` for the broker connection and rejection reason.

The optional owner broker uses `external_mqtt_enabled`, `external_mqtt_host`, `external_mqtt_port`, `external_mqtt_topic_prefix`, `external_mqtt_username`, `external_mqtt_password` and `external_mqtt_tls`. Each broker has its own subscriptions and prefixed replies. Use the broker's existing authentication and topic ACLs for write access. No MQTT broker is required by mission control.

`robot_state/json`, `position/json`, raw scalar sensor samples, events and RPC responses are live. Version, map, map overlay, actions, capabilities, sensor definitions and allowed parameter metadata are retained. The local broker also receives the BSON forms consumed by deployed clients. The retained `availability` topic goes offline on connection loss and accompanies `mission/state/json`, which provides the ROS mission revision, allowed commands, rejection reasons, progress and observation freshness. The rich local operator report is available on `diagnostics/json` and through `diagnostics.get`.

JSON-RPC uses a string ID and the existing `rpc/request` and `rpc/response` topics. `mission.command` accepts a typed command, optional argument and optional `expected_revision`. The ROS command is always conditioned on the gateway's current revision. Durable mutating requests reserve their IDs locally for seven days under a fixed capacity. Held simulator twist frames use the manual deadman. Legacy action strings are checked against the current mission and duplicate input edges. Manual motion is permitted only during recording with fresh hardware evidence. It expires on silence, loss of a source connection, or loss of the mission or hardware guard. The legacy action list includes the recording boundary and point-collection controls, and `mower_logic:idle/start_navigation_test` starts the blade-off mission. `NAVIGATION_TEST` and `blade_off_test` identify the test in the legacy status. The typed snapshot reports the current area and the recording and blade-off flags.

`map.get` returns the map and its revision. Named `map.replace` calls can specify `expected_revision` for optimistic concurrency. The deployed one-argument form uses the gateway's current map revision and preserves extensions absent from the app's editing schema. Use the named form when a client needs to detect changes since it loaded a map. `mowing.plan` requests a preview of a saved area from the coverage action with the same node parameters that mission uses. New events and traces are bounded in the local SQLite database. Set `history_path` through bringup to include it in the installation data directory. With ROS 1 stopped, run `mower_config import-data DIRECTORY` on a copy of the old data directory containing `event_history/` and `position_history/` or the earlier `events.jsonl` and `positions.jsonl` files. The command imports the deployed JSONL journals into `gateway.sqlite3`, preserves original files and segment boundaries, and retries unchanged imports without duplicates. A malformed journal rolls back that import. Whole history replies support up to 8 MiB over MQTT. The general request limit is 1 MiB. The normal `mower_config backup` and `restore` include the database and the copied journals.

ROS RPC providers register through `xbot/rpc/register`, renew before the returned lease expires, and consume `xbot/rpc/request`. A provider replies through `xbot/rpc/response` using the request's `call_id` and its own `node_id`. `meta.*` and `ext.*` remain available to external broker services.

Simulation bringup exposes `sim.state.get`, stop assertion and release, movement, battery presets or exact voltage (`volts` or `voltage`), GPS quality, move-to-dock, and relative displacement. The gateway waits for observations where the operation changes a published state. Clearing the simulated stop cause leaves emergency acknowledgement to the mission. `sim.twist.set` accepts fresh held motion in recording after a neutral frame and reports its guarded input. The ROS 1 joystick override bypassed the mower controller. `sim.joy_override.set` returns an explicit error when asked to enable that bypass. The physical joystick continues to use the recording and deadman controls.

## Installation settings and consent

`params/json` keeps the legacy flat parameter names. `params/info/json` describes the locally editable fields and reports when saved values need a restart. The legacy `params.set` request accepts `{"params":{"/mower_logic/outline_count":2}}` and returns the applied values in their existing flat shape. It applies the whole edit to the current mission process when the mower is idle and has no active or recoverable mowing job. New mission goals and previews use those live values. The live allowlist covers coverage geometry, mowing pause, GPS timeout and accuracy, docking contact time, blade direction on reversible profiles, and path approach controls. Docking and undocking geometry, delays, rain response and absolute angle selection use `apply_mode: restart`. Node overrides are read-only. Fields unavailable in the running mission carry an availability reason. The modern app's `meta.config.*` settings require its deployment provider. Use the local owner page when that provider is unavailable.

Enable `local_owner_rpc_enabled` with a named gateway account on the local broker. Set the gateway connection with `mqtt_username`, `mqtt_password`, and `mqtt_tls` as appropriate. For the configured local topic prefix, the broker must limit `owner/rpc/request` write and `owner/rpc/response` read to the owner, and grant the gateway the inverse permissions. Anonymous or ordinary app and automation accounts must have no access to the owner topics. For example, with an empty prefix and separate broker users, add these entries to the existing ACL:

```text
user mower-owner
topic write owner/rpc/request
topic read owner/rpc/response

user mower-gateway
topic read owner/rpc/request
topic write owner/rpc/response
```

On the owner channel, `rpc.methods` lists the available operations. Use `params.get` to compare current and saved values, and `params.preview` to validate proposed edits. An explicit `params.save` with `{"expected_revision":"…","params":{"/mower_logic/outline_count":2}}` merges those edits into the installation YAML and returns the saved revision and restart requirement. Live fields may be applied before or after saving, and restart fields take effect at startup. `params.rollback` takes the current revision and restores the saved values to the running mission under the same idle guard. A simultaneous CLI edit or save yields a revision conflict and leaves the existing file intact.

Enabling the local owner channel starts the owner settings page at `http://127.0.0.1:8765/` on the mower. Set `owner_ui_enabled` to false to disable the page or set `owner_ui_port` to select another port. From another computer, open a loopback SSH forward such as `ssh -L 8765:127.0.0.1:8765 mower` and visit the same address locally. Sign in with an owner broker account. The page uses a short-lived local session, requires same-origin requests, and relays operations through the same broker ACLs as other owner clients. The page offers live Apply, explicit Save and Restore, plus a separate preview and confirmation for each sharing level.

Use `telemetry.get` to read the sharing preference and actual outbound level. `telemetry.preview` accepts a level and returns the local review, its limitations and any confirmation token. `telemetry.set` accepts the reviewed level and confirmation token. The owner can set `NONE` without a token. The gateway exposes these operations only on the local owner channel and uses the same durable preference and consent policy as the CLI.

## Sensors, preview and heatmaps

`mowing.plan` accepts a saved `area_id` or draft `outline` and optional `obstacles`. The latter calls the configured preview provider directly and creates a preview ID. A saved-area preview uses `coverage/plan` and its saved-map checks. Both use the current mission angle progression when the mission reports it. Paths include `is_outline`, `outline_known` and the indices of the reported points in the full path. Previews respect the mission’s `mow_angle_offset_is_absolute` setting and its saved angle progression.

Stock MQTT sensors include battery and charger measurements, wheel and mower ESC temperature, mower motor RPM, current and temperature, and GPS accuracy. Optional inputs publish only finite, fresh samples. `sensors/<sensor_id>/availability` and `sensor_infos/json` identify missing or stale channels. Sensor limits are taken from the installation and the stock mower metadata.

Publish `openmower_gateway/msg/SensorReading` to `sensors/readings` with a current ROS timestamp, unique identifier, name, unit, value type and measurement. The gateway discovers it automatically. Use letters, digits and underscores in IDs, beginning with a letter or underscore. Numeric sensors can provide ranges and critical limits. Text sensors only publish observations.

Set `heatmap_sensor_ids` to a comma-separated list such as `om_v_battery,om_gps_accuracy` to collect local 20 cm sensor heatmaps from fresh ROS pose and measurements. Each surface retains the latest sample per cell, bounds its cache to 4096 cells, and clears on map changes. Configured custom IDs can appear after startup. Read it locally with `heatmap.get` or subscribe to the latched ROS 2 `heatmap/<sensor_id>` PointCloud2 topic.

## Local client acceptance

The amd64 CI check captures live BSON using the gateway’s Mosquitto fixture and passes it to the original Dart parsers from OpenMowerApp commit `5333e435b8d4943b0c096239c6768e06068fedea` with Flutter 3.38.3. It checks action availability, saved map geometry and dock pose, open and closed overlays, sensor metadata and values, and robot state. Only the editable client files needed by the test are copied into a temporary directory. Flutter runs with networking disabled after package bootstrap.

To reproduce it with a sourced ROS 2 workspace and a local checkout of the pinned client, run:

```sh
export OPENMOWER_CLASSIC_BSON_FIXTURE=/tmp/openmower-mqtt-bson.json
python3 -m pytest -q \
  ros2/src/openmower_gateway/test/test_mosquitto.py::test_leaf_brokers_retain_legacy_contract_and_guard_ros_commands
ros2/tools/test-classic-flutter /path/to/OpenMowerApp "$OPENMOWER_CLASSIC_BSON_FIXTURE"
```

Set `FLUTTER` to the Flutter 3.38.3 executable if needed. Set `OPENMOWER_FLUTTER_CACHE_ONLY=1` to use an already populated Flutter and Dart cache. On Linux, `OPENMOWER_FLUTTER_ISOLATE=1` runs the Flutter test in a loopback-only network namespace using passwordless sudo, as in CI.

The opt-in `test/test_ha_contract.py` target uses a fresh Home Assistant 2026.11.3 config with the installed HACS OpenMower integration pinned to 0.6.3. Give the fixture Home Assistant and the ROS 2 test process one isolated loopback network, using a fresh Home Assistant config. The test starts its own MQTT broker, creates the fixture user and registry, saves an automation, restarts Home Assistant, and verifies the unchanged registry entries, the saved automation and the typed mower commands. Enable the test with `OPENMOWER_HA_CONTRACT=1`; `OPENMOWER_HA_URL` defaults to `http://127.0.0.1:8123` and `OPENMOWER_HA_MQTT_PORT` defaults to `11883`. The Home Assistant config needs these entries alongside the pinned integration:

```yaml
config:
automation: !include automations.yaml
input_boolean:
  run_openmower:
    name: Run OpenMower
```

Initialize `automations.yaml` to an empty list. Keep the fixture instance disposable because the test writes an integration entry, registry and automation.

Run `ros2/tools/test-home-assistant BUILT_WORKSPACE OPENMOWER_RELEASE_ZIP ROS_IMAGE` to reproduce the CI check in Docker. The runner verifies the SHA-256 and manifest version of the HACS release archive before installing it. You can also pass a local integration checkout instead of the release archive. [OpenMower 0.6.3 HACS release](https://github.com/vermut/ha_openmower/releases/tag/v0.6.3)

For browser tests, build each app in its own source checkout and serve its output against the simulation broker. The classic Flutter decoder reads action, sensor and overlay flags as integers on BSON topics. The broker tests exercise those wire types and the JSON used by newer clients. [Classic Flutter decoder](https://github.com/ClemensElflein/OpenMowerApp/blob/5333e435b8d4943b0c096239c6768e06068fedea/lib/io/mqtt_connection.dart) · [Modern app source](https://github.com/xtech/openmower-app)
