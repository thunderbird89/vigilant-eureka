//! What the beacon puts on air: position, format and transmission time.

mod common;

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime};

use beacon::{BeaconController, LocalEmergencyType, OperationalState};
use common::{create_gps, test_config, use_scratch_directory};
use shared_positioning::{
    anchor_id_from_uuid, unix_time_us, AnchorMessage, BeaconConfig, BeaconError, BeaconMessageVersion, CommError,
    GpsPosition, MessageParser, MockCommunicationManager, MockGpsManager, MockPowerManager, MockTransceiver,
    PowerMode, RawMessage, TransceiverConfig, TransceiverInterface, TransceiverStatus, TransmissionErrorType,
    TransmissionStatus,
};

/// Transceiver that records every transmission attempt.
struct RecordingTransceiver {
    inner: MockTransceiver,
    /// Message bytes and the time (Unix microseconds) each attempt started and ended
    attempts: Arc<Mutex<Vec<(Vec<u8>, u64, u64)>>>,
}

impl TransceiverInterface for RecordingTransceiver {
    fn transmit_message(&mut self, data: &[u8]) -> Result<(), CommError> {
        let start_us = unix_time_us();
        let result = self.inner.transmit_message(data);
        self.attempts.lock().unwrap().push((data.to_vec(), start_us, unix_time_us()));
        result
    }
    fn read_message(&mut self) -> Result<Option<RawMessage>, CommError> { self.inner.read_message() }
    fn set_transmission_power(&mut self, power_level: u8) -> Result<(), CommError> { self.inner.set_transmission_power(power_level) }
    fn get_transmission_status(&self) -> TransmissionStatus { self.inner.get_transmission_status() }
    fn get_status(&self) -> TransceiverStatus { self.inner.get_status() }
    fn configure(&mut self, config: TransceiverConfig) -> Result<(), CommError> { self.inner.configure(config) }
    fn send_command(&mut self, command: &[u8]) -> Result<Vec<u8>, CommError> { self.inner.send_command(command) }
    fn is_connected(&self) -> bool { self.inner.is_connected() }
    fn reset(&mut self) -> Result<(), CommError> { self.inner.reset() }
    fn get_id(&self) -> u8 { self.inner.get_id() }
    fn flush_buffers(&mut self) -> Result<(), CommError> { self.inner.flush_buffers() }
    fn set_power_mode(&mut self, mode: PowerMode) -> Result<(), CommError> { self.inner.set_power_mode(mode) }
}

type RecordingBeacon = BeaconController<MockGpsManager, MockPowerManager, MockCommunicationManager, RecordingTransceiver>;

fn create_recording_beacon(config: BeaconConfig, gps: MockGpsManager) -> RecordingBeacon {
    use_scratch_directory();
    let transceiver = RecordingTransceiver { inner: MockTransceiver::new(1), attempts: Arc::default() };
    BeaconController::new(config, gps, MockPowerManager::new(), MockCommunicationManager::new(), transceiver).unwrap()
}

/// Beacon that has been started and has a GPS position.
fn start_recording_beacon(config: BeaconConfig) -> RecordingBeacon {
    let gps = create_gps(&config);
    let mut beacon = create_recording_beacon(config, gps);
    beacon.start().unwrap();
    beacon.update_gps().unwrap();
    beacon
}

fn attempts(beacon: &RecordingBeacon) -> Vec<(Vec<u8>, u64, u64)> {
    beacon.transceiver.attempts.lock().unwrap().clone()
}

fn parse(data: &[u8]) -> AnchorMessage {
    MessageParser::new()
        .parse_message(&RawMessage {
            data: data.to_vec(),
            received_at_us: unix_time_us(),
            transceiver_id: 1,
            signal_strength: None,
        })
        .unwrap()
}

#[test]
fn broadcast_depth_is_the_configured_transducer_depth_not_the_gps_altitude() {
    for altitude in [10.0, -10.0] {
        for version in
            [BeaconMessageVersion::V1, BeaconMessageVersion::V2, BeaconMessageVersion::V3, BeaconMessageVersion::V4]
        {
            let mut config = test_config();
            config.hardware.transducer_depth_m = 2.5;
            config.transmission.message_version = version;
            let mut gps = MockGpsManager::new(beacon::gps_manager_config(&config.gps)).unwrap();
            gps.set_acquisition_delay(Duration::ZERO);
            gps.add_simulated_position(GpsPosition {
                latitude: 32.123456,
                longitude: -117.654321,
                altitude,
                timestamp: SystemTime::now(),
                accuracy_m: 2.0,
                satellite_count: 9,
                velocity: None,
                satellites: vec![],
                hdop: 1.0,
                vdop: 1.0,
                quality_score: 1.0,
            });
            let beacon_id = config.beacon_id;
            let mut beacon = create_recording_beacon(config, gps);
            beacon.start().unwrap();
            beacon.update_gps().unwrap();
            beacon.handle_transmission().unwrap();

            let attempts = attempts(&beacon);
            assert_eq!(attempts.len(), 1);
            let message = parse(&attempts[0].0);
            assert_eq!(message.position.depth, 2.5, "GPS altitude {altitude}");
            assert!((message.position.latitude - 32.123456).abs() < 1e-6);
            assert!((message.position.longitude + 117.654321).abs() < 1e-6);
            assert_eq!(message.anchor_id, anchor_id_from_uuid(&beacon_id));
        }
    }
}

#[test]
fn emergency_messages_state_the_configured_depth() {
    let mut config = test_config();
    config.hardware.transducer_depth_m = 2.5;
    let mut beacon = start_recording_beacon(config);
    beacon.handle_emergency(LocalEmergencyType::BatteryDepleted).unwrap();

    // One distress signal, which has its own format, then ten position messages
    let attempts = attempts(&beacon);
    assert_eq!(attempts.len(), 11);
    let distress = String::from_utf8_lossy(&attempts[0].0);
    assert!(distress.contains(r#""depth":2.5"#), "{distress}");
    for (data, _, _) in &attempts[1..] {
        assert_eq!(parse(data).position.depth, 2.5);
    }
}

#[test]
fn transmission_after_a_failure_states_a_new_time() {
    let mut beacon = start_recording_beacon(test_config());
    beacon.transceiver.inner.set_should_fail_transmission(true);
    for _ in 0..2 {
        assert!(matches!(
            beacon.handle_transmission(),
            Err(BeaconError::TransmissionError { error_type: TransmissionErrorType::TransceiverFault, .. })
        ));
    }
    beacon.transceiver.inner.set_should_fail_transmission(false);
    beacon.handle_transmission().unwrap();

    let attempts = attempts(&beacon);
    assert_eq!(attempts.len(), 3);
    let mut previous_end_us = 0;
    for (data, start_us, end_us) in &attempts {
        let stated_us = parse(data).timestamp_us;
        assert!((previous_end_us..=*start_us).contains(&stated_us), "message states the time of another attempt");
        previous_end_us = *end_us;
    }
}

#[test]
fn v4_message_reaches_a_receiver() {
    let config = test_config();
    assert_eq!(config.transmission.message_version, BeaconMessageVersion::V4, "V4 must be the default");
    let beacon_id = config.beacon_id;
    let mut beacon = start_recording_beacon(config);
    beacon.handle_transmission().unwrap();
    beacon.handle_transmission().unwrap();

    let mut receiver = MockTransceiver::new(2);
    receiver.configure(TransceiverConfig::default()).unwrap();
    let mut parser = MessageParser::new();
    for (sequence, (data, start_us, _)) in attempts(&beacon).into_iter().enumerate() {
        receiver.add_test_message(data);
        let raw = receiver.read_message().unwrap().unwrap();
        let message = parser.parse_message(&raw).unwrap();
        assert_eq!(message.message_version, 4);
        assert_eq!(message.beacon_uuid, Some(beacon_id));
        assert_eq!(usize::from(message.message_sequence), sequence);
        assert_eq!((message.position.latitude, message.position.longitude), (37.7749, -122.4194));
        assert_eq!(message.timestamp_resolution_us(), 1);
        assert!(message.timestamp_us <= start_us);
        assert!(start_us - message.timestamp_us < 50_000, "time was not taken directly before transmission");
    }
}

#[test]
fn control_cycle_broadcasts_at_the_configured_interval() {
    let mut config = test_config();
    config.transmission.interval_ms = 1000;
    let gps = create_gps(&config);
    let mut beacon = create_recording_beacon(config, gps);
    beacon.run_cycle().unwrap();
    assert!(attempts(&beacon).is_empty(), "a beacon that was not started must be silent");

    beacon.start().unwrap();
    let started = Instant::now();
    while beacon.transmission_sequence < 2 {
        assert!(started.elapsed() < Duration::from_secs(20), "no broadcast");
        beacon.run_cycle().unwrap();
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(started.elapsed() >= Duration::from_secs(2));
    assert_eq!(beacon.operational_state, OperationalState::Normal);
}

#[test]
fn beacon_without_a_position_transmits_nothing() {
    let config = test_config();
    let mut gps = create_gps(&config);
    gps.simulate_signal_loss(true);
    let mut beacon = create_recording_beacon(config, gps);
    beacon.start().unwrap();
    beacon.update_gps().unwrap();
    beacon.run_cycle().unwrap();
    assert!(matches!(
        beacon.handle_transmission(),
        Err(BeaconError::TransmissionError { error_type: TransmissionErrorType::MessageBuildFailed, .. })
    ));
    assert!(attempts(&beacon).is_empty());
}
