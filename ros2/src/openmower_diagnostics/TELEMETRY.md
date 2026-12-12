# Optional telemetry deployment

[Owner controls](README.md#project-telemetry) · [Deployment checks](../../PRODUCTION_READINESS.md#field-gates)

The package contains no public project endpoint or credentials.
Qualify independent operators, access controls, retention and opt-out before enabling delivery.
Disable access logs. Omit forwarding, identity, tracing and correlation headers.

Use the [worker socket](config/openmower-telemetry.socket) and [service](config/openmower-telemetry@.service) on systemd.
Adjust the installation paths, protected directories and owner group.
Give the network worker only the prepared payload and public deployment policy.
Keep private configuration, persistent mower data and serial devices outside the worker.

Use root-owned policy files with mode 0644. The client uses encrypted, padded requests through an independent RFC 9458 relay.
It has no plaintext or direct delivery fallback. The relay sees the mower address.
The receiver sees the relay and report. Low traffic, timing observations or collusion can weaken this separation.

## FULL reports

The [schema 1 decoder](openmower_diagnostics/full.py) checks reports on both sides.
Each report has a random ID. One random translation and rotation apply to the outline, holes, docks,
headings, accepted plan segments, sampled path and optional velocity vectors.
This preserves shape and distance. A property can remain identifiable.

The timeline contains elapsed seconds, state and blade feedback values and approved fault codes.
Reports omit arbitrary logs, names, original IDs, geographic coordinates, datum, altitude, absolute time, transform and north reference.
Size or consistency limits can drop a run.
The preview shows a pending report or a transformed map. Collection starts with new runs after consent.

| Location | Limits |
| --- | --- |
| Mower | Four reports, 480 KiB each, 24 hours, three attempts per report. Random send intervals of 60–300 seconds are independent of faults and run completion. |
| Receiver | 256 reports for 14 days. Exclude the vault from backups or enforce the same expiry. Deduplicate by report ID. Store no network sources or headers. |

### Deploy FULL

1. Build [the codec](telemetry_codec) with `cargo build --release --locked`.
   Install `/usr/local/bin/openmower-telemetry-codec`.
   It uses [OHTTP](https://crates.io/crates/ohttp/0.7.2) and [Binary HTTP](https://crates.io/crates/bhttp/0.7.2) without network I/O.
2. Keep a random private 32-byte seed at the receiver. Get the public value with `openmower-telemetry-codec key SEED_FILE`.
3. Run `openmower_telemetry_receive` under a dedicated account with a TLS certificate, private vault, receiver URL and seed.
   Restrict ingress to the independent relay. Forward only the configured path.
   The receiver rejects plaintext JSON and unknown fields. The client verifies the encrypted response.
4. Install `/etc/openmower/telemetry-deployment.json` with exactly these fields.
   Replace the example addresses, operators and key with approved values.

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

## LOW private aggregation

LOW uses [Janus DAP draft 09](https://datatracker.ietf.org/doc/html/draft-ietf-ppm-dap-09)
and [libprio Prio3Histogram](https://crates.io/crates/prio/0.16.8).
Each approved task has two bins. A mower contributes to one bin per task per UTC day using fresh status only.

| Task | Bins |
| --- | --- |
| `hardware_feedback` | Available, or a reviewed drive, mainboard or xbot fault occurred |
| `esc_heat` | Normal, or the motor thermal limit flag was set |
| `gnss_position` | Any unqualified observation, or all observations qualified |

The local record prevents a second contribution for the same window after restart or renewed consent.
Each packet contains two independently encrypted shares.
Retries reuse the same DAP report and random ID. The mower makes up to three attempts by the end of the following day.
It selects a random pending task for each scheduled send.

The leader sees the task, window start, random report ID and encrypted helper share.
The collector can see the full histogram in its private environment.
The project receives only approved counts and metric names. It receives no ID, timestamp, exact reading, location or event text.
Report counts do not measure unique people or devices.

### Deploy LOW

1. Use separate Janus 0.7.118 leader, helper and relay operators with independent keys, logging and infrastructure.
   Use one time-interval task per metric, one-day precision, histogram length 2, chunk length 1, minimum batch 100 and three-day expiry.
   Use different leader and helper HPKE public keys for X25519/HKDF-SHA256/AES-128-GCM.
2. At the leader, accept the fixed `PUT` report path per task through an RFC 9458 gateway.
   Route to the private Janus leader. The relay cannot read or change the DAP report.
3. Build [the LOW codec](low_codec) with `cargo build --release --locked`.
   Install `/usr/local/bin/openmower-low-telemetry`.
4. Install `/etc/openmower/telemetry-low-deployment.json` with the [required fields](openmower_diagnostics/low_policy.py).
   Incomplete policies and unsupported tasks block delivery.

| Fields | Values |
| --- | --- |
| `schema`, `protocol`, `key_config` | `1`, `DAP-09+RFC9458` and pinned gateway configuration in hex |
| `leader`, `helper`, `relay` | Distinct HTTPS destinations with fixed paths |
| `leader_operator`, `helper_operator`, `relay_operator` | Distinct names |
| `min_batch`, `min_cell`, `window_seconds` | `100`, `20`, `86400` |
| `tasks` | Object keyed by approved metric. Each entry supplies the Janus base64url `task` ID and hex DAP configurations `leader_hpke` and `helper_hpke`. |

### Collect and expire LOW data

Use an isolated privacy service. Query each closed UTC day once after a 24-hour retry period and a further 15 minutes.
Supply `task`, `metric`, HTTPS `leader`, authentication `token` and `collector_key` in Janus JSON format.

```sh
openmower-low-telemetry collect COLLECTOR_CONFIG WINDOW_START PRIVATE_VAULT
openmower-low-telemetry expire PRIVATE_VAULT
```

The collector reserves each task and window before collection. It validates the authenticated Janus result.
It withholds all results for fewer than 100 accepted reports or fewer than 20 reports in either bin.
Publish only the resulting approved JSON. New weekly or overlapping windows require a new privacy assessment.

Run `expire` daily. Keep released counts at most 90 days, including backups.
Expire aggregator shares and replay records after three days.

## Local verification

Run `colcon test --packages-select openmower_diagnostics` for offline and ROS tests.
Set `OPENMOWER_TEST_OHTTP_CODEC` and `OPENMOWER_TEST_LOW_CODEC` to both built binaries for loopback TLS and receiver tests.
In `low_codec`, run `cargo test --locked`.
These tests use local Janus messages, separate HPKE keys, libprio proofs and the Janus Collector client.
They cover retries, insufficient cohorts, rare cells and release using synthetic data.
