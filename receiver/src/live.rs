//! Live positioning from a stream of beacon messages.

use std::collections::{BTreeMap, HashMap};
use std::mem::Discriminant;
use std::time::Duration;

use shared_positioning::error_handling::ConfigurationImpact;
use shared_positioning::geodesy::geodetic_to_local;
use shared_positioning::{
    anchor_id_from_uuid, unix_time_us, AnchorMessage, GeodeticPosition, MessageParser, PositioningError, RawMessage,
    TimingIssue,
};
use tokio::time::{interval_at, Instant, MissedTickBehavior};
use uuid::Uuid;

use crate::describe_single_fault;
use crate::ipc_client::IpcServer;
use crate::solver::{solve, DepthReading, Observation, PositionFix, SolverConfig};
use crate::tracking::{TrackEstimate, Tracker, TrackerConfig};
use crate::virtual_transceiver::VirtualTransceiver;

/// Coarsest transmission timestamp worth ranging on: 1 ms is 1.5 m of range.
const MAX_TIMESTAMP_RESOLUTION_US: u64 = 1_000;

/// Latest signal of one beacon.
#[derive(Debug, Clone)]
struct Heard {
    beacon_uuid: Option<Uuid>,
    position: GeodeticPosition,
    /// Transmission time as stated in the message
    transmitted_us: u64,
    received_us: u64,
    /// When the message was taken in, by a clock that cannot be set
    heard_at: Instant,
    travel_time_s: f64,
    timing_sigma_s: f64,
}

impl Heard {
    /// Age of the signal. The wall clock includes the time that the message waited
    /// before it was taken in, but it can be set back. The other one cannot, so the
    /// longer time is the safe one.
    fn age(&self, now_us: u64) -> Duration {
        longer_of(now_us.saturating_sub(self.received_us), self.heard_at)
    }
}

/// The time since `since`, or `wall_clock_us` if that is longer.
fn longer_of(wall_clock_us: u64, since: Instant) -> Duration {
    Duration::from_micros(wall_clock_us).max(since.elapsed())
}

/// Collects beacon messages and computes positions from the latest of each beacon.
///
/// The range follows from the arrival time, not from the time of the computation,
/// so it does not matter how long a message waits here.
#[derive(Debug)]
pub struct LiveReceiver {
    config: SolverConfig,
    max_age: Duration,
    heard: BTreeMap<String, Heard>,
}

impl LiveReceiver {
    pub fn new(config: SolverConfig, max_age: Duration) -> Self {
        Self { config, max_age, heard: BTreeMap::new() }
    }

    /// Take in a message that arrived at `received_at_us`. Returns whether it is
    /// news: duplicates and messages overtaken by a later one are ignored.
    ///
    /// A message that cannot be ranged on is an error. If its travel time is
    /// impossible, one of the clocks is wrong, so the previous range of that beacon
    /// is discarded as well. Other beacons are not affected.
    pub fn on_message(&mut self, message: &AnchorMessage, received_at_us: u64) -> Result<bool, PositioningError> {
        let resolution_us = message.timestamp_resolution_us();
        if resolution_us > MAX_TIMESTAMP_RESOLUTION_US {
            return Err(PositioningError::ConfigurationError {
                parameter: format!("timestamp resolution of message format V{}", message.message_version),
                current_value: format!("{resolution_us} us"),
                expected_range: format!("at most {MAX_TIMESTAMP_RESOLUTION_US} us, use V4"),
                impact: ConfigurationImpact::Critical,
            });
        }
        // A beacon may change its format. It must not count as two anchors, which
        // would seem to confirm each other. V1 has only the short ID, so another
        // beacon with the same one can get lost here, which is the safe side.
        match message.beacon_uuid {
            Some(uuid) => {
                self.heard.remove(&anchor_id_from_uuid(&uuid).to_string());
            }
            None => {
                let is_same = |uuid| anchor_id_from_uuid(&uuid) == message.anchor_id;
                let mut known = self.heard.values().filter(|h| self.is_current(h, received_at_us));
                if known.any(|h| h.beacon_uuid.is_some_and(is_same)) {
                    return Ok(false);
                }
            }
        }
        let source = message.source_id();
        if let Some(known) = self.heard.get(&source) {
            if message.timestamp_us <= known.transmitted_us && self.is_current(known, received_at_us) {
                return Ok(false);
            }
        }

        // The timestamp is truncated: on average the signal left half a step later
        let elapsed_us = received_at_us as i128 - message.timestamp_us as i128;
        let travel_time_s = (elapsed_us as f64 - resolution_us as f64 / 2.0) / 1e6;
        let timing_sigma_s = resolution_us as f64 / 12f64.sqrt() / 1e6;

        // The limits of the solver, which would otherwise refuse the whole set
        let earliest = -3.0 * (self.config.clock_sigma_s + timing_sigma_s);
        let latest = self.config.max_range_m / self.config.sound_speed_mps;
        if !(travel_time_s >= earliest && travel_time_s <= latest) {
            self.heard.remove(&source);
            return Err(PositioningError::TimingError {
                error_type: if travel_time_s > latest {
                    TimingIssue::PropagationDelayError
                } else {
                    TimingIssue::TimestampInvalid
                },
                time_offset_ms: (travel_time_s * 1000.0) as i64,
                affected_anchors: vec![message.anchor_id],
            });
        }
        self.heard.insert(
            source,
            Heard {
                beacon_uuid: message.beacon_uuid,
                position: message.position,
                transmitted_us: message.timestamp_us,
                received_us: received_at_us,
                heard_at: Instant::now(),
                travel_time_s,
                timing_sigma_s,
            },
        );
        Ok(true)
    }

    /// Whether `heard` is recent. An arrival far in the future means that the clock
    /// was set back since, which makes the age unknown.
    fn is_current(&self, heard: &Heard, now_us: u64) -> bool {
        Duration::from_micros(heard.received_us.saturating_sub(now_us)).max(heard.age(now_us)) <= self.max_age
    }

    /// Position from the beacons heard within the maximum age.
    pub fn solve_at(&mut self, now_us: u64, depth: Option<DepthReading>) -> Result<PositionFix, PositioningError> {
        let mut heard = std::mem::take(&mut self.heard);
        heard.retain(|_, h| self.is_current(h, now_us));
        self.heard = heard;

        let observations: Vec<Observation> = self
            .heard
            .iter()
            .map(|(id, h)| Observation {
                id: id.clone(),
                position: h.position,
                travel_time_s: h.travel_time_s,
                timing_sigma_s: h.timing_sigma_s,
                age_s: h.age(now_us).as_secs_f64(),
            })
            .collect();
        solve(&observations, depth, &self.config)
    }
}

/// Settings of the `virtual` subcommand.
#[derive(Debug, Clone)]
pub struct LiveOptions {
    pub server: IpcServer,
    pub channel: String,
    pub receiver_id: u8,
    pub update_interval: Duration,
    /// Number of position computations, successful or not
    pub max_attempts: u32,
    pub max_age: Duration,
    /// True position of the simulated receiver
    pub sim_position: Option<GeodeticPosition>,
    pub depth: Option<DepthReading>,
    pub config: SolverConfig,
}

/// Receive beacon messages from the emulator and print positions. Returns the
/// last fix, or an error if there was none or the connection was lost.
pub async fn run(options: LiveOptions) -> Result<PositionFix, PositioningError> {
    // Report a wrong setting now, not with every attempt
    if let Err(error @ PositioningError::ConfigurationError { .. }) = solve(&[], options.depth, &options.config) {
        return Err(error);
    }
    if options.sim_position.is_none() {
        // The emulator then sends signals without an arrival time
        return Err(PositioningError::ConfigurationError {
            parameter: "sim_position".to_string(),
            current_value: "none".to_string(),
            expected_range: "--sim-position LAT,LON,DEPTH, from which the emulator derives the travel times".to_string(),
            impact: ConfigurationImpact::Critical,
        });
    }
    let transceiver_error = |error| PositioningError::TransceiverError {
        transceiver_id: options.receiver_id,
        error,
        recovery_attempted: false,
    };
    let mut transceiver = VirtualTransceiver::new(
        options.receiver_id,
        options.channel.clone(),
        options.server.clone(),
        options.sim_position,
    );
    transceiver.connect().await.map_err(transceiver_error)?;
    println!(
        "Receiver {} listening on channel '{}' of {}:{}",
        options.receiver_id, options.channel, options.server.host, options.server.port
    );

    let mut session = Session::new(&options);
    let mut ticks = interval_at(Instant::now() + options.update_interval, options.update_interval);
    ticks.set_missed_tick_behavior(MissedTickBehavior::Delay);
    let mut attempts = 0;
    let mut result = Err(PositioningError::InsufficientAnchors {
        available: 0,
        required: crate::solver::MIN_ANCHORS as u8,
        anchor_ids: Vec::new(),
    });
    while attempts < options.max_attempts {
        tokio::select! {
            received = transceiver.recv_message() => session.hear(&received.map_err(transceiver_error)?),
            _ = ticks.tick() => {
                attempts += 1;
                match session.attempt(unix_time_us()) {
                    Ok(fix) => {
                        println!("[{attempts}] Fix: {}", summarise(&fix));
                        for warning in &fix.warnings {
                            eprintln!("Warning: {warning}");
                        }
                        result = Ok(fix);
                    }
                    Err(error) => {
                        println!("[{attempts}] No position: {error}");
                        if result.is_err() {
                            result = Err(error);
                        }
                    }
                }
            }
        }
    }
    transceiver.disconnect().await;
    result
}

/// State of one run, without the connection.
struct Session {
    receiver: LiveReceiver,
    parser: MessageParser,
    tracker: Tracker,
    /// Time of the track. Starts as Unix time, but does not follow a clock set back
    track_time_us: u64,
    /// When the track was last updated, by the wall clock and by one that cannot be set
    tracked_at: Option<(u64, Instant)>,
    /// Limit of the solver, which applies to an extrapolated depth as well
    max_vertical_accuracy_m: f64,
    depth: Option<DepthReading>,
    sim_position: Option<GeodeticPosition>,
    /// Something was received since the last fix
    news: bool,
    /// Beacons whose latest message was refused, and why. Keeps a beacon from
    /// being reported with every message.
    refused: HashMap<String, Discriminant<PositioningError>>,
}

impl Session {
    fn new(options: &LiveOptions) -> Self {
        Self {
            receiver: LiveReceiver::new(options.config.clone(), options.max_age),
            parser: MessageParser::new(),
            tracker: Tracker::new(TrackerConfig::new(options.config.max_receiver_speed_mps)),
            track_time_us: 0,
            tracked_at: None,
            max_vertical_accuracy_m: options.config.max_vertical_accuracy_m,
            depth: options.depth,
            sim_position: options.sim_position,
            news: false,
            refused: HashMap::new(),
        }
    }

    fn hear(&mut self, raw: &RawMessage) {
        match self.parser.parse_message(raw) {
            Ok(message) => {
                if let Some(warning) = self.take_in(&message, raw.received_at_us) {
                    eprintln!("Warning: {warning}");
                }
            }
            Err(error) => eprintln!("Warning: unreadable message ignored: {error}"),
        }
    }

    /// Pass a message on. Returns a warning when a beacon starts to be refused.
    fn take_in(&mut self, message: &AnchorMessage, received_at_us: u64) -> Option<String> {
        let source = message.source_id();
        match self.receiver.on_message(message, received_at_us) {
            Ok(news) => {
                self.news |= news;
                self.refused.remove(&source);
                None
            }
            Err(error) => {
                let warning = format!("beacon {source} ignored: {error}");
                let kind = std::mem::discriminant(&error);
                (self.refused.insert(source, kind) != Some(kind)).then_some(warning)
            }
        }
    }

    /// Compute a position and print what surrounds it: track and simulation error.
    fn attempt(&mut self, now_us: u64) -> Result<PositionFix, PositioningError> {
        let fix = self.receiver.solve_at(now_us, self.depth);
        if !self.refused.is_empty() {
            let mut beacons: Vec<&str> = self.refused.keys().map(String::as_str).collect();
            beacons.sort_unstable();
            eprintln!("Warning: ignoring {} beacon(s): {}", beacons.len(), beacons.join(", "));
        }
        let fix = fix?;
        if let Some(track) = self.follow(&fix, now_us) {
            println!("Track: {}", describe_track(&track, self.max_vertical_accuracy_m));
        }
        if let Some(truth) = &self.sim_position {
            println!("{}", describe_error(&fix, truth));
        }
        Ok(fix)
    }

    /// Continue the track, unless the fix comes from the same signals as the one
    /// before: that would tell the tracker that the receiver stopped.
    fn follow(&mut self, fix: &PositionFix, now_us: u64) -> Option<TrackEstimate> {
        if !std::mem::take(&mut self.news) {
            return None;
        }
        self.track_time_us = match self.tracked_at {
            Some((then_us, then)) => {
                let passed = longer_of(now_us.saturating_sub(then_us), then).as_micros() as u64;
                self.track_time_us.saturating_add(passed)
            }
            None => now_us,
        };
        self.tracked_at = Some((now_us, Instant::now()));
        self.tracker
            .update(fix, self.track_time_us)
            .map_err(|error| eprintln!("Warning: fix does not match the track: {error}"))
            .ok()
    }
}

fn summarise(fix: &PositionFix) -> String {
    let depth = fix.depth_m.map_or("not determined".to_string(), |depth| format!("{depth:.2} m"));
    format!(
        "lat={:.7}, lon={:.7}, depth={depth}, accuracy {:.1} m horizontal, {:.1} m vertical, {} anchors, \
         if one anchor is faulty: {}",
        fix.latitude,
        fix.longitude,
        fix.horizontal_accuracy_m,
        fix.vertical_accuracy_m,
        fix.residuals_m.len(),
        describe_single_fault(fix)
    )
}

/// The depth is withheld if it is less certain than `max_vertical_accuracy_m`.
fn describe_track(track: &TrackEstimate, max_vertical_accuracy_m: f64) -> String {
    let mut text = format!("lat={:.7}, lon={:.7}", track.latitude, track.longitude);
    let vertical = track.vertical_accuracy_m.filter(|accuracy| *accuracy <= max_vertical_accuracy_m);
    let vertical = match (track.depth_m, vertical) {
        (Some(depth), Some(accuracy)) => {
            let origin = if track.depth_measured { "" } else { " (extrapolated, not measured)" };
            text += &format!(", depth={depth:.2} m{origin}");
            Some(accuracy)
        }
        _ => {
            text += ", depth=not determined";
            None
        }
    };
    text += &format!(", accuracy {:.1} m horizontal", track.horizontal_accuracy_m);
    if let Some(accuracy) = vertical {
        text += &format!(", {accuracy:.1} m vertical");
    }
    text += &format!(
        ", speed {:.2} m/s (east {:.2}, north {:.2}",
        track.east_mps.hypot(track.north_mps),
        track.east_mps,
        track.north_mps
    );
    if let Some(down) = track.down_mps.filter(|_| vertical.is_some()) {
        text += &format!(", down {down:.2}");
    }
    text.push(')');
    if track.restarted {
        text += ", new track";
    }
    text
}

/// Horizontal distance between a fix and the true position.
fn horizontal_error_m(fix: &PositionFix, truth: &GeodeticPosition) -> f64 {
    let fixed = GeodeticPosition { latitude: fix.latitude, longitude: fix.longitude, depth: truth.depth };
    (geodetic_to_local(&fixed, truth) - geodetic_to_local(truth, truth)).norm()
}

fn describe_error(fix: &PositionFix, truth: &GeodeticPosition) -> String {
    let horizontal = format!("Error against --sim-position: horizontal {:.2} m", horizontal_error_m(fix, truth));
    match fix.depth_m {
        Some(depth) => format!("{horizontal}, depth {:+.2} m", depth - truth.depth),
        None => horizontal,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ipc_client::test_server::{listen, read_messages};
    use nalgebra::Vector3;
    use proptest::prelude::*;
    use shared_positioning::geodesy::{down_from_depth, local_to_geodetic, slant_range_m};
    use shared_positioning::{encode_frame, CommError, IpcMessage, MessageBuilder, VirtualMessage};
    use tokio::io::AsyncWriteExt;
    use uuid::Uuid;

    const TRUTH: GeodeticPosition = GeodeticPosition { latitude: 32.124, longitude: 45.478, depth: 60.0 };
    const T0_US: u64 = 1_723_111_199_000_000;
    /// East, north and depth from TRUTH. The deep one determines the depth.
    const LAYOUT: [(f64, f64, f64); 5] =
        [(-450., -400., 0.), (500., -350., 0.), (450., 480., 0.), (-480., 400., 0.), (60., 40., 150.)];

    fn at(east: f64, north: f64, depth: f64) -> GeodeticPosition {
        let local = Vector3::new(east, north, down_from_depth(east, north, depth));
        GeodeticPosition { depth, ..local_to_geodetic(&local, &TRUTH) }
    }

    fn beacon(index: usize) -> GeodeticPosition {
        let (east, north, depth) = LAYOUT[index];
        at(east, north, depth)
    }

    /// Message as the parser would return it. V4, V1 (1 ms) and V2 (1 s) are used.
    fn message(index: usize, version: u8, position: GeodeticPosition, sent_us: u64) -> AnchorMessage {
        let mut message = AnchorMessage {
            anchor_id: index as u16 + 1,
            beacon_uuid: (version >= 3).then(|| Uuid::from_u128(index as u128 + 1)),
            timestamp_ms: 0,
            timestamp_us: 0,
            position,
            signal_quality: 200,
            message_sequence: 1,
            message_version: version,
            checksum: 0,
        };
        message.timestamp_us = sent_us - sent_us % message.timestamp_resolution_us();
        message.timestamp_ms = message.timestamp_us / 1000;
        message
    }

    fn arrival_us(from: &GeodeticPosition, sent_us: u64) -> u64 {
        sent_us + (slant_range_m(from, &TRUTH) / 1500.0 * 1e6).round() as u64
    }

    fn new_receiver() -> LiveReceiver {
        LiveReceiver::new(SolverConfig::default(), Duration::from_secs(5))
    }

    /// Feed one V4 message of the beacon, sent at `sent_us`.
    fn hear(receiver: &mut LiveReceiver, index: usize, sent_us: u64) -> Result<bool, PositioningError> {
        let position = beacon(index);
        receiver.on_message(&message(index, 4, position, sent_us), arrival_us(&position, sent_us))
    }

    fn assert_at_truth(fix: &PositionFix) {
        // Exact data except for rounding to 1 us, which is 1.5 mm
        assert!(horizontal_error_m(fix, &TRUTH) < 0.1, "{fix:?}");
        let depth = fix.depth_m.expect("depth");
        assert!((depth - TRUTH.depth).abs() <= fix.vertical_accuracy_m, "{fix:?}");
    }

    /// Regression: the age of a message used to be taken as its travel time, so
    /// waiting 1 s added 1500 m to every range.
    #[test]
    fn solving_later_does_not_change_the_ranges() {
        let mut receiver = new_receiver();
        for index in 0..5 {
            assert_eq!(hear(&mut receiver, index, T0_US), Ok(true));
        }
        let early = receiver.solve_at(T0_US + 500_000, None).unwrap();
        let late = receiver.solve_at(T0_US + 4_500_000, None).unwrap();
        assert_at_truth(&early);
        assert_at_truth(&late);
        for (a, b) in early.residuals_m.iter().zip(&late.residuals_m) {
            assert!(a.0 == b.0 && (a.1 - b.1).abs() < 0.05, "{a:?} {b:?}");
        }
        // The receiver may have moved since, which only the accuracy shows
        assert!(late.horizontal_accuracy_m > early.horizontal_accuracy_m);
    }

    /// Regression: duplicates used to count as additional anchors.
    #[test]
    fn duplicates_and_overtaken_messages_are_ignored() {
        let mut receiver = new_receiver();
        assert_eq!(hear(&mut receiver, 0, T0_US), Ok(true));
        assert_eq!(hear(&mut receiver, 1, T0_US), Ok(true));
        // An echo of the same message, 80 ms later
        let position = beacon(0);
        let echo = message(0, 4, position, T0_US);
        assert_eq!(receiver.on_message(&echo, arrival_us(&position, T0_US) + 80_000), Ok(false));
        assert_eq!(hear(&mut receiver, 0, T0_US - 1_000_000), Ok(false));
        assert!(matches!(
            receiver.solve_at(T0_US + 1_000_000, None),
            Err(PositioningError::InsufficientAnchors { available: 2, required: 3, .. })
        ));

        // The echo did not replace the direct signal, a newer message does
        for index in 2..5 {
            hear(&mut receiver, index, T0_US).unwrap();
        }
        assert_at_truth(&receiver.solve_at(T0_US + 1_000_000, None).unwrap());
        assert_eq!(hear(&mut receiver, 0, T0_US + 1_000_000), Ok(true));
        assert_at_truth(&receiver.solve_at(T0_US + 2_000_000, None).unwrap());
    }

    #[test]
    fn beacons_with_the_same_short_id_are_told_apart() {
        let mut receiver = new_receiver();
        for index in 0..5 {
            let position = beacon(index);
            let clashing = AnchorMessage { anchor_id: 7, ..message(index, 4, position, T0_US) };
            assert_eq!(receiver.on_message(&clashing, arrival_us(&position, T0_US)), Ok(true));
        }
        assert_at_truth(&receiver.solve_at(T0_US + 1_000_000, None).unwrap());
    }

    #[test]
    fn whole_second_timestamps_are_refused() {
        let position = beacon(0);
        let error = new_receiver()
            .on_message(&message(0, 2, position, T0_US), arrival_us(&position, T0_US))
            .unwrap_err();
        assert!(
            matches!(&error, PositioningError::ConfigurationError { parameter, .. } if parameter.contains("V2")),
            "{error}"
        );
    }

    /// The timestamp of V1 is cut to 1 ms; uncorrected, all ranges are too long.
    #[test]
    fn truncated_timestamps_are_centred() {
        let mut receiver = new_receiver();
        for (index, sent_us) in [T0_US + 500, T0_US + 1_500, T0_US + 7_500].into_iter().enumerate() {
            let position = beacon(index);
            receiver.on_message(&message(index, 1, position, sent_us), arrival_us(&position, sent_us)).unwrap();
            let heard = &receiver.heard[&(index + 1).to_string()];
            let range = slant_range_m(&position, &TRUTH);
            assert!((heard.travel_time_s * 1500.0 - range).abs() < 0.002, "{heard:?} {range}");
            // 1 ms uniform
            assert!((heard.timing_sigma_s - 0.000_288_7).abs() < 1e-7);
        }
    }

    #[test]
    fn stale_beacons_are_dropped() {
        let mut receiver = new_receiver();
        for index in 0..5 {
            // The first was last heard 4 s before the others
            let sent_us = if index < 1 { T0_US } else { T0_US + 4_000_000 };
            hear(&mut receiver, index, sent_us).unwrap();
        }
        assert_eq!(receiver.solve_at(T0_US + 5_000_000, None).unwrap().residuals_m.len(), 5);
        assert_eq!(receiver.solve_at(T0_US + 6_000_000, None).unwrap().residuals_m.len(), 4);
        assert!(matches!(
            receiver.solve_at(T0_US + 60_000_000, None),
            Err(PositioningError::InsufficientAnchors { available: 0, .. })
        ));
    }

    #[test]
    fn impossible_travel_times_disable_only_that_beacon() {
        let mut receiver = new_receiver();
        for index in 0..5 {
            hear(&mut receiver, index, T0_US).unwrap();
        }
        let later = T0_US + 1_000_000;
        let position = beacon(0);
        // Its clock now runs 20 s behind, then 1 s ahead
        for (offset_us, expected) in
            [(20_000_000i64, TimingIssue::PropagationDelayError), (-1_000_000, TimingIssue::TimestampInvalid)]
        {
            let sent = message(0, 4, position, later);
            let arrival = arrival_us(&position, later).saturating_add_signed(offset_us);
            match receiver.on_message(&sent, arrival).unwrap_err() {
                PositioningError::TimingError { error_type, affected_anchors, .. } => {
                    assert_eq!((error_type, affected_anchors), (expected, vec![1]));
                }
                other => panic!("{other}"),
            }
        }
        let fix = receiver.solve_at(later, None).unwrap();
        assert_eq!(fix.residuals_m.len(), 4);
        assert_at_truth(&fix);
        // It is used again once its clock is right
        hear(&mut receiver, 0, later + 1_000_000).unwrap();
        assert_eq!(receiver.solve_at(later + 1_500_000, None).unwrap().residuals_m.len(), 5);
    }

    #[test]
    fn clock_running_backwards_is_safe() {
        let mut receiver = new_receiver();
        for index in 0..5 {
            hear(&mut receiver, index, T0_US).unwrap();
        }
        // A small step does not matter, a large one makes the ages unknown
        assert_at_truth(&receiver.solve_at(T0_US - 1_000_000, None).unwrap());
        assert!(matches!(
            receiver.solve_at(T0_US - 3_600_000_000, None),
            Err(PositioningError::InsufficientAnchors { available: 0, .. })
        ));
        // Extreme values do not overflow
        let position = beacon(0);
        let mut absurd = message(0, 4, position, 0);
        assert!(matches!(receiver.on_message(&absurd, u64::MAX), Err(PositioningError::TimingError { .. })));
        absurd.timestamp_us = u64::MAX;
        assert!(matches!(receiver.on_message(&absurd, 0), Err(PositioningError::TimingError { .. })));
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: 64, ..ProptestConfig::default() })]

        /// Beacons and receiver drift, messages are staggered, the clocks and the
        /// sound speed are off by one standard deviation at most.
        #[test]
        fn moving_beacons_give_fixes_within_the_stated_accuracy(
            drift in prop::collection::vec((-1.0f64..1.0, -1.0f64..1.0), 5),
            jitter in prop::collection::vec((-50.0f64..50.0, -50.0f64..50.0), 5),
            stagger in prop::collection::vec(0u64..1_000_000, 5),
            velocity in (-0.3f64..0.3, -0.3f64..0.3, -0.1f64..0.1),
            depth in 20.0f64..120.0,
            sound_speed in 1480.0f64..1520.0,
            clock_us in -1000i64..1000,
            v4 in any::<bool>(),
        ) {
            let seconds = |t: u64| (t - T0_US) as f64 / 1e6;
            let true_position = |t: f64| at(velocity.0 * t, velocity.1 * t, depth + velocity.2 * t);
            let mut receiver = new_receiver();
            for round in 0..5u64 {
                for i in 0..LAYOUT.len() {
                    let sent_us = T0_US + round * 1_000_000 + stagger[i];
                    let t = seconds(sent_us);
                    let (east, north, beacon_depth) = LAYOUT[i];
                    let position = at(
                        east + jitter[i].0 + drift[i].0 * t,
                        north + jitter[i].1 + drift[i].1 * t,
                        beacon_depth,
                    );
                    // The receiver moves less than 0.2 m while the signal travels;
                    // three rounds settle its position at the arrival
                    let mut travel = 0.0;
                    for _ in 0..3 {
                        travel = slant_range_m(&position, &true_position(t + travel)) / sound_speed;
                    }
                    let arrival_us = (sent_us + (travel * 1e6) as u64).saturating_add_signed(clock_us);
                    let version = if v4 { 4 } else { 3 };
                    prop_assert_eq!(receiver.on_message(&message(i, version, position, sent_us), arrival_us), Ok(true));
                }
                let now_us = T0_US + (round + 1) * 1_000_000 + 600_000;
                let fix = receiver.solve_at(now_us, None).unwrap();
                let truth = true_position(seconds(now_us));
                let error = horizontal_error_m(&fix, &truth);
                prop_assert!(error <= fix.horizontal_accuracy_m, "{} m: {:?}", error, fix);
                if let Some(d) = fix.depth_m {
                    prop_assert!((d - truth.depth).abs() <= fix.vertical_accuracy_m, "{}: {:?}", truth.depth, fix);
                }
                prop_assert!(fix.excluded_anchors.is_empty());
            }
        }
    }

    fn options(server: IpcServer) -> LiveOptions {
        LiveOptions {
            server,
            channel: "test".to_string(),
            receiver_id: 1,
            update_interval: Duration::from_millis(20),
            max_attempts: 3,
            max_age: Duration::from_secs(5),
            sim_position: Some(TRUTH),
            depth: None,
            config: SolverConfig::default(),
        }
    }

    /// Regression: the age of a signal came from the wall clock alone. After a step back
    /// of 4 s it seemed 4 s younger, and the motion since was missing in the accuracy.
    #[tokio::test(start_paused = true)]
    async fn a_clock_set_back_does_not_make_signals_younger() {
        let accuracy_after = |step_back_us: u64| async move {
            let mut receiver = new_receiver();
            (0..5).for_each(|i| assert_eq!(hear(&mut receiver, i, T0_US), Ok(true)));
            tokio::time::advance(Duration::from_millis(4500)).await;
            receiver.solve_at(T0_US + 4_500_000 - step_back_us, None).unwrap().horizontal_accuracy_m
        };
        let steady = accuracy_after(0).await;
        for step_back_us in [1_000_000, 4_000_000, 4_500_000, 6_000_000] {
            // The signals take up to 0.5 s, at 1 m/s
            let accuracy = accuracy_after(step_back_us).await;
            assert!(accuracy > steady - 0.01 && accuracy < steady + 0.5, "{step_back_us}: {accuracy}, {steady}");
        }
        
        // Too old by the time that really passed
        let mut receiver = new_receiver();
        (0..5).for_each(|i| assert_eq!(hear(&mut receiver, i, T0_US), Ok(true)));
        tokio::time::advance(Duration::from_millis(5100)).await;
        assert!(matches!(
            receiver.solve_at(T0_US + 1_000_000, None),
            Err(PositioningError::InsufficientAnchors { available: 0, .. })
        ));
    }

    /// Likewise for the track: the time between two fixes is the time that passed.
    #[tokio::test(start_paused = true)]
    async fn a_clock_set_back_does_not_disturb_the_track() {
        let mut session = Session::new(&options(IpcServer { host: String::new(), port: 0 }));
        (0..5).for_each(|i| assert_eq!(hear(&mut session.receiver, i, T0_US), Ok(true)));
        let fix = session.receiver.solve_at(T0_US + 500_000, None).unwrap();
        session.news = true;
        assert!(session.follow(&fix, T0_US + 500_000).unwrap().restarted);
        for (passed_s, now_us) in [(2, T0_US - 1_000_000), (2, T0_US + 1_000_000), (1, T0_US + 5_000_000)] {
            tokio::time::advance(Duration::from_secs(passed_s)).await;
            session.news = true;
            let before = session.track_time_us;
            assert!(!session.follow(&fix, now_us).expect("the track goes on").restarted);
            // A step forward counts in full, because the time may really have passed
            let expected = if passed_s == 1 { 4_000_000 } else { 2_000_000 };
            assert_eq!(session.track_time_us - before, expected);
        }
    }

    #[test]
    fn refused_beacon_is_reported_once() {
        let mut session = Session::new(&options(IpcServer { host: String::new(), port: 0 }));
        let position = beacon(0);
        let v2 = message(0, 2, position, T0_US);
        assert!(session.take_in(&v2, T0_US).unwrap().contains("V2"));
        assert_eq!(session.take_in(&v2, T0_US), None);
        // Another reason, and the same one again after a good message, are news
        let v4 = message(1, 4, position, T0_US);
        assert!(session.take_in(&v4, 0).is_some());
        assert_eq!(session.take_in(&v4, 0), None);
        assert_eq!(session.take_in(&v4, arrival_us(&position, T0_US)), None);
        let next = message(1, 4, position, T0_US + 1);
        assert!(session.take_in(&next, 0).is_some());
        assert_eq!(session.refused.len(), 2);
    }

    #[test]
    fn repeated_signals_do_not_feed_the_tracker() {
        let mut session = Session::new(&options(IpcServer { host: String::new(), port: 0 }));
        for index in 0..5 {
            let position = beacon(index);
            session.take_in(&message(index, 4, position, T0_US), arrival_us(&position, T0_US));
        }
        assert!(session.news);
        assert_at_truth(&session.attempt(T0_US + 1_000_000).unwrap());
        assert!(!session.news);
        assert_at_truth(&session.attempt(T0_US + 2_000_000).unwrap());
    }

    #[test]
    fn descriptions_omit_an_unknown_depth() {
        let mut receiver = new_receiver();
        (0..5).for_each(|i| assert_eq!(hear(&mut receiver, i, T0_US), Ok(true)));
        let mut fix = receiver.solve_at(T0_US + 500_000, None).unwrap();
        let track = Tracker::new(TrackerConfig::new(1.0)).update(&fix, T0_US).unwrap();
        let text = describe_track(&track, 10.0);
        assert!(text.contains("depth=6") && text.contains("down") && text.contains("m vertical"), "{text}");
        assert!(!text.contains("extrapolated"), "{text}");
        assert!(describe_error(&fix, &TRUTH).contains("depth"));
        fix.depth_m = None;
        let track = Tracker::new(TrackerConfig::new(1.0)).update(&fix, T0_US).unwrap();
        let text = describe_track(&track, 10.0);
        assert!(text.contains("depth=not determined"), "{text}");
        assert!(!text.contains("down") && !text.contains("vertical"), "{text}");
        assert!(!describe_error(&fix, &TRUTH).contains("depth"));
        assert!(summarise(&fix).contains("depth=not determined"));
        fix.single_fault_horizontal_m = 12.34;
        assert!(summarise(&fix).ends_with("if one anchor is faulty: 12.3 m"), "{}", summarise(&fix));
        fix.single_fault_horizontal_m = f64::INFINITY;
        assert!(summarise(&fix).ends_with("if one anchor is faulty: cannot be determined"), "{}", summarise(&fix));
    }

    /// Regression: the track went on showing the extrapolated depth as if it were
    /// measured, 13 m too shallow after 30 s.
    #[test]
    fn track_withholds_a_depth_that_is_not_measured_any_more() {
        let mut session = Session::new(&options(IpcServer { host: String::new(), port: 0 }));
        let mut extrapolated = 0;
        let mut text = String::new();
        for second in 0..30u64 {
            // The deep beacon falls silent, and the receiver sinks at 0.5 m/s
            let deep_is_heard = second <= 5;
            let depth_at = |t: f64| 60.0 + 0.5 * (t - 5.0).max(0.0);
            for index in 0..if deep_is_heard { 5 } else { 4 } {
                let (position, sent_us) = (beacon(index), T0_US + second * 1_000_000);
                let receiver = GeodeticPosition { depth: depth_at(second as f64), ..TRUTH };
                let travel_us = (slant_range_m(&position, &receiver) / 1500.0 * 1e6) as u64;
                assert_eq!(session.take_in(&message(index, 4, position, sent_us), sent_us + travel_us), None);
            }
            let now_us = T0_US + second * 1_000_000 + 700_000;
            let fix = session.receiver.solve_at(now_us, None).unwrap();
            let track = session.follow(&fix, now_us).unwrap();
            assert_eq!(track.depth_measured, fix.depth_m.is_some());
            text = describe_track(&track, session.max_vertical_accuracy_m);
            assert_eq!(text.contains("extrapolated"), text.contains("depth=6") && fix.depth_m.is_none(), "{text}");
            extrapolated += u32::from(text.contains("extrapolated"));
            if !text.contains("not determined") {
                let error = (number_after(&text, "depth=") - depth_at(second as f64 + 0.7)).abs();
                let accuracy = number_after(&text, "horizontal, ");
                assert!(error <= accuracy && accuracy <= 10.0, "{error} m off: {text}");
            }
        }
        assert!(extrapolated > 0);
        assert!(text.contains("depth=not determined") && !text.contains("down"), "{text}");
    }

    fn number_after(text: &str, label: &str) -> f64 {
        let rest = &text[text.find(label).unwrap() + label.len()..];
        rest.split(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-')).next().unwrap().parse().unwrap()
    }

    /// Regression: the solver assumed 0.5 m/s, so a diver at 2 m/s was 6 m away
    /// from a fix of 3.5 m accuracy.
    #[test]
    fn a_fast_receiver_stays_within_the_stated_accuracy() {
        let config = SolverConfig { max_receiver_speed_mps: 2.0, ..SolverConfig::default() };
        let options = LiveOptions { config, ..options(IpcServer { host: String::new(), port: 0 }) };
        let mut session = Session::new(&options);
        let mut largest_error: f64 = 0.0;
        for round in 0..10u64 {
            let sent_us = T0_US + round * 2_000_000;
            let true_position = |time_us: u64| at((time_us - T0_US) as f64 / 1e6 * 2.0, 0.0, 60.0);
            for index in 0..5 {
                let position = beacon(index);
                let travel_us = |receiver| (slant_range_m(&position, &receiver) / 1500.0 * 1e6) as u64;
                // The receiver moves up to 1 m during the travel
                let arrival_us = sent_us + travel_us(true_position(sent_us + travel_us(true_position(sent_us))));
                assert_eq!(session.take_in(&message(index, 4, position, sent_us), arrival_us), None);
            }
            // Just before the next signals arrive
            let now_us = sent_us + 2_000_000;
            let truth = true_position(now_us);
            let fix = session.receiver.solve_at(now_us, None).unwrap();
            let error = horizontal_error_m(&fix, &truth);
            assert!(error <= fix.horizontal_accuracy_m, "{error} m off: {fix:?}");
            largest_error = largest_error.max(error);

            let track = session.follow(&fix, now_us).unwrap();
            let tracked = GeodeticPosition { latitude: track.latitude, longitude: track.longitude, ..truth };
            let error = slant_range_m(&tracked, &truth);
            assert!(error <= track.horizontal_accuracy_m, "{error} m off: {track:?}");
        }
        // The test is about the motion since the signals arrived
        assert!(largest_error > 3.0, "{largest_error}");
    }

    /// Regression: a beacon that changed its format counted as two anchors.
    #[test]
    fn a_beacon_heard_in_two_formats_is_one_anchor() {
        for versions in [[1, 4], [4, 1], [1, 3], [3, 1]] {
            let mut receiver = new_receiver();
            for (version, sent_us) in versions.into_iter().zip([T0_US, T0_US + 1_000_000]) {
                for index in 0..3 {
                    let position = beacon(index);
                    let news = receiver
                        .on_message(&message(index, version, position, sent_us), arrival_us(&position, sent_us));
                    // V1 does not tell for certain which beacon it is
                    assert_eq!(news, Ok(!(version == 1 && sent_us > T0_US)), "{versions:?}");
                }
            }
            let depth = Some(DepthReading { depth_m: 60.0, sigma_m: 0.3 });
            let fix = receiver.solve_at(T0_US + 2_000_000, depth).unwrap();
            assert_eq!(fix.residuals_m.len(), 3, "{versions:?}: {fix:?}");
            assert_eq!(fix.single_fault_horizontal_m, f64::INFINITY);
        }

        // V1 is used again when the other format has not been heard for long
        let mut receiver = new_receiver();
        let position = beacon(0);
        hear(&mut receiver, 0, T0_US).unwrap();
        let later = T0_US + 6_000_000;
        assert_eq!(receiver.on_message(&message(0, 1, position, later), arrival_us(&position, later)), Ok(true));
    }

    #[tokio::test]
    async fn run_positions_against_a_server() {
        let (listener, server) = listen().await;
        let emulator = tokio::spawn(async move {
            let (mut peer, _) = listener.accept().await.unwrap();
            let subscribed = read_messages(&mut peer, 1).await;
            assert!(matches!(subscribed[0], IpcMessage::Subscribe { receiver_position: Some(TRUTH), .. }));
            // Garbage in a valid frame must not stop the receiver
            let mut payloads = vec![(vec![9; 50], unix_time_us())];
            for index in 0..5 {
                let (position, sent_us) = (beacon(index), unix_time_us());
                let id = Uuid::from_u128(index as u128 + 1);
                let data = MessageBuilder::new().build_v4_message(id, position, 200, 1, sent_us).unwrap();
                payloads.push((data, arrival_us(&position, sent_us)));
            }
            for (message_data, arrival_time_us) in payloads {
                let message = VirtualMessage {
                    beacon_id: Uuid::from_u128(1),
                    timestamp: std::time::SystemTime::now(),
                    position: TRUTH,
                    message_data,
                    signal_quality: 200,
                };
                let frame = encode_frame(&IpcMessage::PropagatedMessage { message, arrival_time_us }).unwrap();
                peer.write_all(&frame).await.unwrap();
            }
            read_messages(&mut peer, 1).await.remove(0)
        });
        let fix = run(LiveOptions { max_attempts: 20, ..options(server) }).await.unwrap();
        assert_at_truth(&fix);
        assert!(matches!(emulator.await.unwrap(), IpcMessage::Unsubscribe { .. }));
    }

    /// Regression: only successes used to count, so this never ended.
    #[tokio::test]
    async fn run_ends_without_any_signal() {
        let (_listener, server) = listen().await;
        let error = run(options(server.clone())).await.unwrap_err();
        assert!(matches!(error, PositioningError::InsufficientAnchors { available: 0, .. }), "{error}");
        
        let error = run(LiveOptions { sim_position: None, ..options(server) }).await.unwrap_err();
        assert!(matches!(&error, PositioningError::ConfigurationError { parameter, .. } if parameter == "sim_position"));
    }

    #[tokio::test]
    async fn run_reports_connection_and_configuration_errors() {
        let (listener, server) = listen().await;
        let closing = tokio::spawn(async move { drop(listener.accept().await.unwrap()) });
        let error = run(LiveOptions { max_attempts: u32::MAX, ..options(server.clone()) }).await.unwrap_err();
        assert!(matches!(
            error,
            PositioningError::TransceiverError { transceiver_id: 1, error: CommError::ConnectionFailed(_), .. }
        ));
        closing.await.unwrap();

        // Nobody listens any more, and the setting is wrong: that is checked first
        let error = run(options(server.clone())).await.unwrap_err();
        assert!(matches!(error, PositioningError::TransceiverError { .. }), "{error}");
        let config = SolverConfig { sound_speed_mps: 340.0, ..SolverConfig::default() };
        let error = run(LiveOptions { config, ..options(server) }).await.unwrap_err();
        assert!(matches!(&error, PositioningError::ConfigurationError { parameter, .. } if parameter == "sound_speed_mps"));
    }
}
