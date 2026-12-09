//! DAP-09 wire encoding and collection using pinned Janus and libprio implementations.
use janus_collector::Collector;
use janus_core::{
    auth_tokens::AuthenticationToken,
    hpke::{self, HpkeApplicationInfo, HpkeKeypair, Label},
};
use janus_messages::{
    Duration, HpkeConfig, InputShareAad, Interval, PlaintextInputShare, Query, Report, ReportId,
    ReportMetadata, Role, TaskId, Time,
};
use prio::{
    codec::{Decode, Encode},
    vdaf::{prio3::Prio3Histogram, Client},
};
use rand::random;
use serde::Deserialize;
use std::{
    env, fs,
    io::{self, Read, Write},
    os::unix::{fs::OpenOptionsExt, fs::PermissionsExt},
    path::Path,
    process,
    time::{SystemTime, UNIX_EPOCH},
};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

const WINDOW: u64 = 86_400;
const MIN_BATCH: u64 = 100;
const MIN_CELL: u128 = 20;
const GRACE: u64 = WINDOW + 900;
const MAX_SHARES_AGE: u64 = 3 * WINDOW;
const RELEASE_RETENTION: u64 = 90 * WINDOW;

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Metric {
    HardwareFeedback,
    EscHeat,
    GnssPosition,
}

impl Metric {
    fn name(self) -> &'static str {
        match self {
            Self::HardwareFeedback => "hardware_feedback",
            Self::EscHeat => "esc_heat",
            Self::GnssPosition => "gnss_position",
        }
    }

    fn cells(self) -> [&'static str; 2] {
        match self {
            Self::HardwareFeedback => ["available", "feedback_fault"],
            Self::EscHeat => ["normal", "hot"],
            Self::GnssPosition => ["unqualified", "qualified"],
        }
    }
}

fn histogram() -> Result<Prio3Histogram> {
    Ok(Prio3Histogram::new_histogram(2, 2, 1)?)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Contribution {
    task: TaskId,
    leader_hpke: String,
    helper_hpke: String,
    window: u64,
    bin: usize,
}

fn encode(input: Contribution) -> Result<Vec<u8>> {
    if input.window == 0 || input.window % WINDOW != 0 || input.bin >= 2 {
        return Err("invalid measurement window or bin".into());
    }
    let configs = [
        HpkeConfig::get_decoded(&hex::decode(input.leader_hpke)?)?,
        HpkeConfig::get_decoded(&hex::decode(input.helper_hpke)?)?,
    ];
    if configs[0].public_key() == configs[1].public_key() {
        return Err("aggregators must have distinct public keys".into());
    }

    let nonce: ReportId = random();
    let (public, shards) = histogram()?.shard(&input.bin, nonce.as_ref())?;
    let public_bytes = public.get_encoded()?;
    let meta = ReportMetadata::new(nonce, Time::from_seconds_since_epoch(input.window));
    let aad = InputShareAad::new(input.task, meta.clone(), public_bytes.clone()).get_encoded()?;
    let encrypt = |index: usize, role: Role| -> Result<_> {
        let context = HpkeApplicationInfo::new(&Label::InputShare, &Role::Client, &role);
        let plaintext = PlaintextInputShare::new(vec![], shards[index].get_encoded()?).get_encoded()?;
        Ok(hpke::seal(&configs[index], &context, &plaintext, &aad)?)
    };

    let packet = Report::new(
        meta,
        public_bytes,
        encrypt(0, Role::Leader)?,
        encrypt(1, Role::Helper)?,
    );
    Ok(packet.get_encoded()?)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CollectConfig {
    task: TaskId,
    metric: Metric,
    leader: String,
    token: AuthenticationToken,
    collector_key: HpkeKeypair,
}

fn release(metric: Metric, accepted: u64, totals: &[u128]) -> Option<serde_json::Value> {
    let labels = metric.cells();
    if totals.len() != labels.len()
        || accepted < MIN_BATCH
        || totals.iter().any(|count| *count < MIN_CELL || *count > u128::from(accepted))
        || totals.iter().sum::<u128>() != u128::from(accepted)
    {
        return None;
    }
    Some(serde_json::json!({
        "schema": 1,
        "metric": metric.name(),
        "counts": { labels[0]: totals[0] as u64, labels[1]: totals[1] as u64 },
    }))
}

fn release_directory(path: &Path) -> Result<()> {
    let metadata = fs::symlink_metadata(path)?;
    if !metadata.is_dir() || metadata.permissions().mode() & 0o077 != 0 {
        return Err("collector state requires a private directory".into());
    }
    Ok(())
}

fn expire_releases(directory: &Path) -> Result<()> {
    release_directory(directory)?;
    for item in fs::read_dir(directory)? {
        let entry = item?;
        let filename = entry.file_name();
        let Some(name) = filename.to_str() else { continue };
        let Some((metric, _, suffix)) = name.split_once('-').and_then(|(metric, rest)| {
            rest.split_once('.').map(|(window, suffix)| (metric, window, suffix))
        }) else { continue };
        if !matches!(metric, "hardware_feedback" | "esc_heat" | "gnss_position")
            || !matches!(suffix, "spent" | "json")
            || !entry.file_type()?.is_file()
        {
            continue;
        }
        let age = SystemTime::now().duration_since(entry.metadata()?.modified()?);
        if age.map_or(true, |elapsed| elapsed.as_secs() >= RELEASE_RETENTION) {
            fs::remove_file(entry.path())?;
        }
    }
    Ok(())
}

async fn collect(config: CollectConfig, start: u64, directory: &Path) -> Result<Option<serde_json::Value>> {
    let now = SystemTime::now().duration_since(UNIX_EPOCH)?.as_secs();
    let age = now.checked_sub(start).ok_or("window is in the future")?;
    if start % WINDOW != 0 || age < WINDOW + GRACE || age >= MAX_SHARES_AGE {
        return Err("collection requires a completed, aligned window past the retry grace".into());
    }
    let endpoint: janus_messages::Url = janus_messages::Url::try_from(config.leader.as_bytes())?;
    if !config.leader.starts_with("https://") {
        return Err("collector requires a TLS leader endpoint".into());
    }
    let collector = Collector::new(
        config.task,
        (&endpoint).try_into()?,
        config.token,
        config.collector_key,
        histogram()?,
    )?;
    expire_releases(directory)?;
    let reserved = directory.join(format!("{}-{}.spent", config.metric.name(), start));
    let reserve = fs::OpenOptions::new().write(true).create_new(true).mode(0o600).open(reserved)?;
    reserve.sync_all()?;
    fs::File::open(directory)?.sync_all()?;

    let interval = Interval::new(Time::from_seconds_since_epoch(start), Duration::from_seconds(WINDOW))?;
    let result = tokio::time::timeout(
        std::time::Duration::from_secs(60),
        collector.collect(Query::new_time_interval(interval), &()),
    )
    .await??;
    Ok(release(config.metric, result.report_count(), result.aggregate_result()))
}

fn bounded(mut input: impl Read) -> Result<Vec<u8>> {
    let mut bytes = vec![];
    input.by_ref().take(8193).read_to_end(&mut bytes)?;
    if bytes.len() > 8192 {
        return Err("input exceeds limit".into());
    }
    Ok(bytes)
}

#[tokio::main(flavor = "current_thread")]
async fn run() -> Result<()> {
    let args: Vec<_> = env::args().skip(1).collect();
    match args.as_slice() {
        [cmd] if cmd == "encode" => {
            let input = serde_json::from_slice(&bounded(io::stdin().lock())?)?;
            io::stdout().write_all(&encode(input)?)?;
        }
        [cmd, config, start, directory] if cmd == "collect" => {
            let input: CollectConfig = serde_json::from_slice(&bounded(fs::File::open(config)?)?)?;
            let start: u64 = start.parse()?;
            let directory = Path::new(directory);
            let name = input.metric.name();
            if let Some(result) = collect(input, start, directory).await? {
                let bytes = serde_json::to_vec(&result)?;
                let mut file = fs::OpenOptions::new().write(true).create_new(true).mode(0o600)
                    .open(directory.join(format!("{name}-{start}.json")))?;
                file.write_all(&bytes)?;
                file.sync_all()?;
                io::stdout().write_all(&bytes)?;
            }
        }
        [cmd, directory] if cmd == "expire" => expire_releases(Path::new(directory))?,
        _ => return Err("expected encode or collect".into()),
    }
    Ok(())
}

fn main() {
    // No errors include the report, input bins, keys or endpoint data.
    if run().is_err() {
        eprintln!("LOW telemetry operation failed");
        process::exit(2);
    }
}

#[cfg(test)]
mod tests;
