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
openmower telemetry set LOW
openmower telemetry set NONE
```

Run `telemetry preview LOW` and confirm it when moving from NONE to LOW.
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

### LOW release status

LOW is visible as a preference and all metrics are withheld in this release.
The FULL route cannot accept LOW. No purpose-built secure aggregation backend
is shipped. [Janus](https://github.com/divviup/janus) with
[DAP draft 09](https://datatracker.ietf.org/doc/html/draft-ietf-ppm-dap-09) is a
candidate whose separate leader and helper can validate encrypted shares.
Before enabling any metric, qualify a pinned release across independent
operators with a fixed, non-overlapping collection window. Require one
bounded contribution per metric per window and retain the same random report
ID through retries. Verify the replay and expiry behavior before deployment.
Thresholding accepted report counts does not count distinct devices. Release
criteria must address repeated contributions, small cohorts, rare cells,
differencing between collections and timing correlation. The collector must
withhold results without adequately large disjoint batches and expire any
published aggregate within 90 days. No dates, identifiers, per-mower events or
precise measurements may appear in the released totals.

## Local verification

`colcon test --packages-select openmower_diagnostics` runs the offline and
typed ROS checks. Build the optional codec and set `OPENMOWER_TEST_OHTTP_CODEC`
to its absolute path for the TLS loopback relay and receiver check. These tests
use synthetic inputs and no public telemetry endpoint.
