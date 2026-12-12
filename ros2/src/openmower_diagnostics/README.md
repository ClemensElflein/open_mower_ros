# Diagnose a mower fault

[Simulator checks](../../README.md#troubleshooting) · [Fault codes](openmower_diagnostics/catalog.py) · [Record and replay](../../docs/installation.md#record-a-fault-and-replay-it-locally)

Load the ROS installation. Set the same paths that bringup uses.
For a physical installation with the default directories, run

```sh
export OPENMOWER_CONFIG=/etc/openmower/mower_params.yaml
export OPENMOWER_DATA_DIR=/var/lib/openmower/data
openmower status
openmower doctor
openmower fault V1_MAINBOARD_STALE
```

`status` shows the first fault. `doctor` lists the observations, age and next checks.
Both can read local data when ROS or MQTT has stopped. Neither changes mower state.
**A status check cannot confirm motor standstill.**

For V1, `doctor` also checks the bridge service and journal, serial devices and permissions.
Use `--config` and `--data-dir` before the command to override the paths.
Specify `--map-path` if the map is outside the data directory.

## Check a fault

| Code | Next check |
| --- | --- |
| `NAVIGATION_NOT_READY` | Check the service named in `/mission/state`. `doctor` distinguishes discovery, pending or expired replies, timeout and inactive nodes. |
| `BLADE_CONFIRMATION_UNAVAILABLE` | Check blade speed feedback. If it expires during a checkpoint write, the saved job stays paused. Check storage latency and mission timing if the fault repeats. |
| `HEADING_UNCONFIRMED` | Check dock alignment, GNSS reception, wheel calibration and gyroscope feedback. |
| `HEADING_MOTION_STALE` | Compare timestamps on `/hardware/twist`, `/hardware/imu` and `/localization/pose` for gaps. |
| `HEADING_CONFIDENCE_EXHAUSTED` | The heading uncertainty reached its limit. Check dock alignment or use the mower's approved heading calibration. A stationary RTK fix alone cannot restore heading. |

To inspect the default Nav2 readiness service, use the same ROS domain as the mission.

```sh
ros2 service call /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger '{}'
```

The mission needs its own fresh active reply. For a paused job, wait until `allowed_commands` includes `Resume`.
Use a new request ID.

## Prepare a support report

Preview the report locally. The second command writes the same fields to a new private file.

```sh
openmower support
openmower support --output ./mower-support.json
```

The report includes selected observations and fault codes. Review it before sharing.
The full local snapshot remains in `data_dir/run/diagnostics.json`.
The node publishes versioned JSON on `/diagnostics/operator` with transient-local delivery.
It also uses `diagnostic_updater` and the [ROS analyzer settings](config/aggregator.yaml).

## Project telemetry

Local diagnostics, backups, the owner broker and NTRIP work independently of project sharing.
The [owner console](../openmower_gateway/README.md#installation-settings-and-consent) and CLI use the same policy.

| Level | Project data |
| --- | --- |
| `NONE` (default) | No project connection, DNS lookup, crash ping or queued report. Invalid preferences also resolve to `NONE`. |
| `LOW` | Daily contributions to private aggregates for hardware feedback, temperature and GNSS quality. |
| `FULL` | Transformed garden geometry, docks, accepted plans, driven traces, relative time and selected state and fault codes. **A distinctive garden can remain recognizable.** |

Read `level` and `outbound_level`. A saved preference alone cannot start delivery.

```sh
openmower telemetry get
openmower telemetry preview LOW
openmower telemetry preview FULL --map-output ./telemetry-preview.svg
```

Review one level and its destination before opting in.
For example, after a fresh LOW preview, replace the placeholder with its confirmation token.
Tokens expire after 15 minutes. A new preview replaces the previous token.

```sh
openmower telemetry set LOW --confirm CONFIRMATION_FROM_PREVIEW
```

For FULL, preview and confirm `FULL`. To stop sharing, run `openmower telemetry set NONE`.
A downgrade from FULL to LOW without a reviewed destination stops FULL and withholds LOW.

The preference lives at `telemetry.level` in `mower_params.yaml`.
A local review record binds consent to the deployment.
Keep `data_dir/run` out of backups. Restore, receiver key changes and destination changes require a new review.
Changing levels purges pending reports. An open request can take up to 12 seconds to finish.
Delivered reports cannot be recalled.

[Deployment, retention and verification](TELEMETRY.md) explains the optional server infrastructure.
The default installation contains no project upload destination.
