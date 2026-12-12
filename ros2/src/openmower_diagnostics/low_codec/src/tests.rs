use super::*;
use janus_messages::{HpkeAeadId, HpkeKdfId, HpkeKemId};
use prio::{
    codec::ParameterizedDecode,
    vdaf::{Aggregator, Collector as VdafCollector, PrepareTransition, Vdaf},
};
use std::collections::HashSet;

type State = <Prio3Histogram as Aggregator<16, 16>>::PrepareState;
type Proof = <Prio3Histogram as Aggregator<16, 16>>::PrepareShare;
type Message = <Prio3Histogram as Aggregator<16, 16>>::PrepareMessage;
type Output = <Prio3Histogram as Vdaf>::OutputShare;
type Aggregate = <Prio3Histogram as Vdaf>::AggregateShare;

/// One aggregator with its own decryption key and accepted report IDs.
struct AggregatorFixture {
    key: HpkeKeypair,
    index: usize,
    seen: HashSet<ReportId>,
    outputs: Vec<Output>,
}

impl AggregatorFixture {
    /// Create a leader or helper with an empty set of output shares.
    fn new(index: usize) -> Self {
        Self {
            key: HpkeKeypair::generate(
                (index as u8).into(),
                HpkeKemId::X25519HkdfSha256,
                HpkeKdfId::HkdfSha256,
                HpkeAeadId::Aes128Gcm,
            )
            .unwrap(),
            index,
            seen: HashSet::new(),
            outputs: Vec::new(),
        }
    }

    /// Ignore duplicates and other windows before verifying this aggregator's share.
    fn prepare(
        &self,
        task: TaskId,
        verify_key: &[u8; 16],
        window: u64,
        packet: &Report,
    ) -> Result<Option<(State, Proof)>> {
        let metadata = packet.metadata();
        if metadata.time().as_seconds_since_epoch() != window || self.seen.contains(metadata.id()) {
            return Ok(None);
        }
        let (role, cipher) = if self.index == 0 {
            (Role::Leader, packet.leader_encrypted_input_share())
        } else {
            (Role::Helper, packet.helper_encrypted_input_share())
        };
        let aad = InputShareAad::new(task, metadata.clone(), packet.public_share().to_vec()).get_encoded()?;
        let info = HpkeApplicationInfo::new(&Label::InputShare, &Role::Client, &role);
        let plain = PlaintextInputShare::get_decoded(&hpke::open(&self.key, &info, cipher, &aad)?)?;
        assert!(plain.extensions().is_empty());
        let vdaf = histogram()?;
        let public = <Prio3Histogram as Vdaf>::PublicShare::get_decoded_with_param(&vdaf, packet.public_share())?;
        let share = <Prio3Histogram as Vdaf>::InputShare::get_decoded_with_param(
            &(&vdaf, self.index),
            plain.payload(),
        )?;
        let nonce: &[u8; 16] = metadata.id().as_ref().try_into()?;
        Ok(Some(vdaf.prepare_init(verify_key, self.index, &(), nonce, &public, &share)?))
    }

    /// Retain an output share and mark its report as seen only after verification.
    fn finish(&mut self, nonce: ReportId, state: State, message: Message) -> Result<()> {
        let PrepareTransition::Finish(output) = histogram()?.prepare_next(state, message)? else {
            return Err("unexpected extra Prio3 round".into());
        };
        self.outputs.push(output);
        self.seen.insert(nonce);
        Ok(())
    }

    /// Combine the local shares once the minimum batch size is met.
    fn collect(&self) -> Result<Option<Aggregate>> {
        if self.outputs.len() < MIN_BATCH as usize {
            return Ok(None);
        }
        Ok(Some(histogram()?.aggregate(&(), self.outputs.clone())?))
    }
}

/// Pair two independent test aggregators for one task and time window.
struct CohortFixture {
    leader: AggregatorFixture,
    helper: AggregatorFixture,
    task: TaskId,
    verify_key: [u8; 16],
    start: u64,
}

impl CohortFixture {
    /// Create a fresh task and verification key for both participants.
    fn new() -> Self {
        Self {
            leader: AggregatorFixture::new(0),
            helper: AggregatorFixture::new(1),
            task: random(),
            verify_key: random(),
            start: 20_000 * WINDOW,
        }
    }

    /// Encode a category using the public configurations of this pair.
    fn contribution(&self, bin: usize) -> Vec<u8> {
        encode(Contribution {
            task: self.task,
            leader_hpke: hex::encode(self.leader.key.config().get_encoded().unwrap()),
            helper_hpke: hex::encode(self.helper.key.config().get_encoded().unwrap()),
            window: self.start,
            bin,
        })
        .unwrap()
    }

    /// Commit a report only when both participants accept its proof.
    fn add(&mut self, wire: &[u8]) -> Result<bool> {
        let report = Report::get_decoded(wire)?;
        let leader = self.leader.prepare(self.task, &self.verify_key, self.start, &report)?;
        let helper = self.helper.prepare(self.task, &self.verify_key, self.start, &report)?;
        if let (Some((leader_state, leader_msg)), Some((helper_state, helper_msg))) = (leader, helper) {
            let proof = histogram()?.prepare_shares_to_prepare_message(&(), [leader_msg, helper_msg])?;
            self.leader.finish(*report.metadata().id(), leader_state, proof.clone())?;
            self.helper.finish(*report.metadata().id(), helper_state, proof)?;
            Ok(true)
        } else {
            Ok(false)
        }
    }

    /// Combine matching aggregate shares and apply the publication thresholds.
    fn result(&self) -> Option<serde_json::Value> {
        assert_eq!(self.leader.seen, self.helper.seen);
        let count = self.leader.seen.len();
        let shares = [self.leader.collect().unwrap()?, self.helper.collect().unwrap()?];
        release(
            Metric::EscHeat,
            count as u64,
            &histogram().unwrap().unshard(&(), shares, count).unwrap(),
        )
    }
}

/// Verify that duplicate or invalid shares cannot inflate the batch count.
#[test]
fn separate_aggregators_verify_dap_shares_deduplicate_and_threshold() {
    let mut cohort = CohortFixture::new();
    let packet = cohort.contribution(0);
    assert!(cohort.add(&packet).unwrap());
    for _ in 0..(2 * MIN_BATCH) {
        assert!(!cohort.add(&packet).unwrap());
    }
    assert!(cohort.result().is_none());

    let mut corrupt = cohort.contribution(1);
    let last = corrupt.len() - 1;
    corrupt[last] ^= 0x80;
    assert!(cohort.add(&corrupt).is_err());
    let misrouted = Report::get_decoded(&cohort.contribution(1)).unwrap();
    let unrelated = AggregatorFixture::new(1);
    assert!(unrelated.prepare(cohort.task, &cohort.verify_key, cohort.start, &misrouted).is_err());
    assert!(cohort
        .helper
        .prepare(cohort.task, &cohort.verify_key, cohort.start + WINDOW, &misrouted)
        .unwrap()
        .is_none());

    for idx in 1..MIN_BATCH {
        let wire = cohort.contribution((idx % 2) as usize);
        assert!(cohort.add(&wire).unwrap());
    }
    assert_eq!(
        cohort.result().unwrap(),
        serde_json::json!({"schema": 1, "metric": "esc_heat", "counts": {"normal": 50, "hot": 50}})
    );
}

/// Withhold both counts when one category falls below the release threshold.
#[test]
fn rare_cell_withholds_correlated_total() {
    let mut cohort = CohortFixture::new();
    for index in 0..MIN_BATCH {
        let wire = cohort.contribution(usize::from(index == 0));
        assert!(cohort.add(&wire).unwrap());
    }
    assert!(cohort.result().is_none());
    assert!(release(Metric::EscHeat, 100, &[60, 59]).is_none());
}

/// Check that the Janus collector receives aggregate shares for the requested interval.
#[tokio::test]
async fn authenticated_janus_collector_reads_only_final_aggregate_shares() {
    use janus_messages::{
        query_type::TimeInterval, AggregateShareAad, BatchSelector, Collection as CollectionResponse,
        CollectionReq, PartialBatchSelector,
    };
    use std::{
        io::{BufRead, BufReader},
        net::TcpListener,
        thread,
    };

    let mut cohort = CohortFixture::new();
    for index in 0..MIN_BATCH {
        let wire = cohort.contribution((index % 2) as usize);
        assert!(cohort.add(&wire).unwrap());
    }
    let collector_key = AggregatorFixture::new(0).key;
    let interval = Interval::new(
        Time::from_seconds_since_epoch(cohort.start),
        Duration::from_seconds(WINDOW),
    )
    .unwrap();
    let aead_context = AggregateShareAad::new(
        cohort.task,
        vec![],
        BatchSelector::new_time_interval(interval),
    )
    .get_encoded()
    .unwrap();
    let protect = |share: Aggregate, role: Role| {
        hpke::seal(
            collector_key.config(),
            &HpkeApplicationInfo::new(&Label::AggregateShare, &role, &Role::Collector),
            &share.get_encoded().unwrap(),
            &aead_context,
        )
        .unwrap()
    };
    let answer = CollectionResponse::new(
        PartialBatchSelector::new_time_interval(),
        MIN_BATCH,
        interval,
        protect(cohort.leader.collect().unwrap().unwrap(), Role::Leader),
        protect(cohort.helper.collect().unwrap().unwrap(), Role::Helper),
    )
    .get_encoded()
    .unwrap();
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let address = listener.local_addr().unwrap();
    let task_path = format!("/tasks/{}/collection_jobs/", cohort.task);
    let server = thread::spawn(move || {
        for method in ["PUT", "POST"] {
            let (mut stream, source) = listener.accept().unwrap();
            assert!(source.ip().is_loopback());
            stream.set_read_timeout(Some(std::time::Duration::from_secs(3))).unwrap();
            let mut reader = BufReader::new(&stream);
            let mut request_line = String::new();
            reader.read_line(&mut request_line).unwrap();
            assert!(request_line.starts_with(&format!("{method} {task_path}")));
            let mut length = 0;
            let mut authorized = false;
            for header in reader.by_ref().lines() {
                let header = header.unwrap().to_ascii_lowercase();
                if header.is_empty() {
                    break;
                }
                if let Some(size) = header.strip_prefix("content-length: ") {
                    length = size.parse().unwrap();
                }
                authorized |= header == "authorization: bearer synthetic-test";
            }
            assert!(authorized);
            let mut request = vec![0; length];
            reader.read_exact(&mut request).unwrap();
            if method == "PUT" {
                let query = CollectionReq::<TimeInterval>::get_decoded(&request).unwrap();
                assert_eq!(query.query().batch_interval(), &interval);
                stream
                    .write_all(b"HTTP/1.1 201 Created\r\nConnection: close\r\nContent-Length: 0\r\n\r\n")
                    .unwrap();
            } else {
                write!(
                    stream,
                    "HTTP/1.1 200 OK\r\nContent-Type: application/dap-collection\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                    answer.len()
                )
                .unwrap();
                stream.write_all(&answer).unwrap();
            }
        }
    });
    let client = Collector::new(
        cohort.task,
        format!("http://{address}").parse().unwrap(),
        "bearer:synthetic-test".parse().unwrap(),
        collector_key,
        histogram().unwrap(),
    )
    .unwrap();
    let verified = tokio::time::timeout(
        std::time::Duration::from_secs(5),
        client.collect(Query::new_time_interval(interval), &()),
    )
    .await
    .unwrap()
    .unwrap();
    server.join().unwrap();
    assert_eq!(
        release(Metric::EscHeat, verified.report_count(), verified.aggregate_result()).unwrap(),
        serde_json::json!({"schema": 1, "metric": "esc_heat", "counts": {"normal": 50, "hot": 50}})
    );
}
