# OpenMower diagnostics

After sourcing the installation environment, use the same persistent
configuration and data locations as bringup.

```sh
openmower --config /config/mower_params.yaml --data-dir /data status
openmower --config /config/mower_params.yaml --data-dir /data doctor
openmower fault V1_MAINBOARD_STALE
openmower support
openmower support --output ./mower-support.json
```

`status` and `doctor` work without ROS or MQTT. They read the latest local
diagnostic snapshot, inspect map and storage, and distinguish fresh evidence from
stale observations. Doctor also checks the V1 bridge journal and service, serial
device existence and permissions. These commands do not change mower state.
The support file includes only typed observations and catalog codes. Preview it
locally and choose whether to share it.

The diagnostics node consumes the regular hardware, localization, mission and
gateway status topics. Bringup supplies `config_path`, `data_dir`, `map_path`
and `ntrip_enabled`. The transient-local `diagnostics/operator` topic carries a
versioned JSON snapshot for local apps. Standard ROS diagnostics are published
through `diagnostic_updater` and the optional analyzer configuration in
`config/aggregator.yaml`. The saved snapshot is in `DATA/run/diagnostics.json`.

## Project telemetry

```sh
openmower telemetry get
openmower telemetry preview FULL --map-output ./telemetry-preview.svg
openmower telemetry set FULL --confirm CONFIRMATION_FROM_PREVIEW
openmower telemetry preview LOW
openmower telemetry set LOW --confirm CONFIRMATION_FROM_PREVIEW
openmower telemetry set NONE
```

Confirm a LOW preview before enabling its aggregation destination. A downgrade to LOW without a reviewed destination stops FULL immediately and leaves sharing withheld.
The local owner app can use the same `Privacy.describe`, `Privacy.preview` and
`Privacy.set_level` methods.

The preference lives in `mower_params.yaml` at `telemetry.level`. The default
and any invalid preference resolve to NONE. Use the app or CLI to change
sharing. A private installation-local review marker enables the selected
destination and policy. Keep `DATA/run` out of backups. A restore into a new
directory requires a fresh review. Unrelated settings updates retain the
review. A new receiver key, relay, or receiver invalidates it.

NONE makes no project connection, DNS lookup, crash ping, or report queue.
Private backups, local diagnostics, the owner broker and NTRIP are independent
features. Switching levels revokes the prior generation and purges the queue.
An open request gets at most twelve seconds to finish before the setting change
completes. Reports delivered before opt-out cannot be recalled.

### FULL report format and retention

The preview shows the local sanitized report when one is pending. Before a
recorded run is available it shows the transformed map. FULL starts collecting
new runs after consent. It omits arbitrary logs, names, original identifiers,
coordinates tied to the earth, datum, altitude and absolute time.

The JSON wire schema is validated on both sides by `full.decode_report`.
Schema 1 has a random, single-report ID, outline polygons and holes, dock
positions and heading, actual accepted plan segments, and sampled driven
positions and headings. Optional velocity vectors are in the same transformed
frame. A single fresh random rotation and translation applies to all of those
objects. Rigid transforms preserve distances and shape. A distinctive outline
can identify a property. The report carries no transform or north reference.
The timeline contains elapsed seconds, state enums, blade feedback enums and
approved fault codes. Text and numeric log arguments outside those fields are
excluded. A size or consistency limit can drop a run.

The local queue keeps at most four 480 KiB reports, for up to 24 hours and at
most three durable send attempts each. Opportunities for sending are scheduled
at randomized intervals from 60 to 300 seconds, independently of fault or run
completion. The gateway vault stores at most 256 reports for at most 14 days.
Keep the vault off backups, or enforce the same expiry for every backup.
The receiver performs deduplication by the random report ID. It stores no
network sources or request headers.

### Optional FULL deployment

There are no project URLs or credentials in the package. FULL delivery requires
an independently operated RFC 9458 relay and OHTTP gateway. Operator separation
is a deployment responsibility. Each tier must disable access logs and omit
forwarding, tracing, identity and correlation headers. The relay sees the mower's
address and encrypted padded request. The receiver sees the relay and sanitized
report. Colluding operators, network observers and low-traffic timing
correlation can weaken that protection.

Build the optional codec from `telemetry_codec` with `cargo build --release
--locked` and install the binary at
`/usr/local/bin/openmower-telemetry-codec`. It uses the pinned
[OHTTP](https://crates.io/crates/ohttp/0.7.2) and
[Binary HTTP](https://crates.io/crates/bhttp/0.7.2) implementations. It performs no
network I/O. Use a random private 32-byte seed held by the receiver and print
the public enrollment value with `openmower-telemetry-codec key SEED_FILE`.
Set up `openmower_telemetry_receive` under a dedicated receiver user with a TLS
certificate, private vault, receiver URL and seed. Restrict its ingress to the
independently operated relay. Use the included service/socket templates on a
systemd-based mower after adjusting the installation path and owner group.
The socket service receives one prepared report and has no access to the
mower's mounted configuration, persistent data or serial devices. Do not mount
those resources into the network worker on alternate runtimes.

The deployment administrator installs the public, root-owned
`/etc/openmower/telemetry-deployment.json`, with mode 0644. The record requires
exactly these fields, and enrollment must use the real approved operators and
ingress paths.

```json
{
  "schema": 1,
  "protocol": "RFC9458",
  "relay": "https://relay.example/openmower",
  "receiver": "https://receiver.example/reports",
  "relay_operator": "Independent relay operator",
  "receiver_operator": "OpenMower project receiver operator",
  "key_config": "<RFC 9458 public key configuration list in hex>"
}
```

The relay forwards the encrypted request to the configured receiver path and
returns the encrypted response. The client verifies that response through
OHTTP. There is no direct delivery fallback. A TLS proxy may forward the
configured gateway path only and must omit access logs. The gateway rejects
plaintext JSON and unrecognized report fields.

### LOW private aggregation

LOW uses [Janus DAP draft 09](https://datatracker.ietf.org/doc/html/draft-ietf-ppm-dap-09)
and the pinned [libprio Prio3Histogram](https://crates.io/crates/prio/0.16.8)
implementation. Each approved metric is a separate task with two bins. A
mower samples only fresh typed status. For each task and UTC day, it produces
one encrypted contribution, with a value in precisely one bin.

| Task | Bins |
| --- | --- |
| `hardware_feedback` | Available, or one reviewed drive/mainboard/xbot feedback fault occurred |
| `esc_heat` | Normal, or the motor thermal limit flag was observed |
| `gnss_position` | Any observed unqualified position, or all observed positions qualified |

An installation stores a local high-water mark to prevent same-window
contributions across restarts or renewed consent. Pending packets contain two
separately encrypted Janus input shares. A retry reuses the same DAP report
and random report ID. The mower makes at most three durable attempts before
the end of the following day. It selects a random pending task for each
scheduled send, padded and encrypted to a separate OHTTP relay. There is no
plaintext or direct upload fallback.

Leader and helper independently validate and aggregate their shares. They
must have separate operators, keys, logging and infrastructure. The relay
must also have a separate operator. It sees the mower's network address and
fixed-size ciphertext. DAP's leader sees the report's task, window start,
random per-window report ID and encrypted helper share. Report IDs and window
timestamps are protocol inputs. The project receives only gate-approved
histogram counts and the approved metric name. It receives no report ID,
window timestamp, installation ID, exact sensor reading, location or event
text. Timing can still correlate traffic when operators collude or a fleet is
small. A collector has access to the whole histogram inside its private release
environment.

Run separate Janus 0.7.118 leader and helper deployments. Provision every metric
as a time-interval task with a precision of one day, Prio3Histogram with length
2 and chunk length 1, minimum batch size 100, a three-day report expiry, and
different leader and helper HPKE public keys for the X25519/HKDF-SHA256/
AES-128-GCM suite. Disable access logs and correlation headers. Configure an
RFC 9458 gateway at the leader to accept the fixed `PUT` report resource for
each task and route to the private Janus leader. The relay forwards the
encrypted request and cannot read its task or change the DAP report. Put the
collector on an isolated privacy service. Have it query each closed UTC day
only once after a 24-hour retry grace and a further 15-minute margin. The
collector validates the authenticated Janus aggregation result, rejects
cohorts below 100 accepted reports, and withholds the entire result when either
cell has fewer than 20 reports. This prevents recovering a suppressed bin from
its complement. Do not equate reports with distinct people or devices. New
weekly or overlapping windows require a new privacy assessment. Verify an
appropriate cohort and independence before enabling each task.

Build the binary in `low_codec` with `cargo build --release --locked` and install
it at `/usr/local/bin/openmower-low-telemetry`. The same optional worker socket
uses the deployment's root-owned `/etc/openmower/telemetry-low-deployment.json`.
This requires `schema: 1`, protocol `DAP-09+RFC9458`, HTTPS URLs for `leader`,
`helper` and `relay`, distinct names for `leader_operator`, `helper_operator` and
`relay_operator`, the pinned gateway `key_config`, `min_batch: 100`,
`min_cell: 20`, `window_seconds: 86400` and a `tasks` object keyed by approved
metric names. A task supplies its Janus base64url `task` ID, and hex
`leader_hpke` and `helper_hpke` DAP-encoded public configurations. These can be
enrolled out of band without giving the mower an aggregator key-discovery
endpoint. Incomplete policies and unsupported tasks are withheld. Neither
this repository nor the default ROS deployment config points to a public
telemetry service.

Use `openmower-low-telemetry collect COLLECTOR_CONFIG WINDOW_START PRIVATE_VAULT`
on the privacy service. The config requires the Janus `task`, approved
`metric`, HTTPS `leader`, authenticated `token` and `collector_key` using Janus
JSON serialization. The binary reserves each metric/window before collecting
and emits only a release-approved JSON result. Publish only that JSON. Keep
the working vault private and run `openmower-low-telemetry expire PRIVATE_VAULT`
every day. Retention for released counts is at most 90 days, including backups.
Expire aggregator shares and replay records at the task's configured three-day
limit. LOW cannot ship until those operational controls are qualified with
independent operators for the deployment.

## Local verification

`colcon test --packages-select openmower_diagnostics` runs the offline and
typed ROS checks. Build both optional codecs and set `OPENMOWER_TEST_OHTTP_CODEC`
and `OPENMOWER_TEST_LOW_CODEC` to their paths for the TLS loopback relay tests and
the real FULL receiver CLI check. Run `cargo test --locked` under `low_codec` to
exercise two local aggregator fixtures using real Janus wire messages, separate
HPKE keys and libprio proof verification. The official Janus Collector client
retrieves authenticated aggregate shares from a local fixture. The tests cover
repeated uploads, insufficient cohorts, rare cells and successful release.
They use synthetic inputs and no public endpoint.
