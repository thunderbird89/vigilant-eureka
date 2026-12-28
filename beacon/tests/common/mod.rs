// Every test target compiles this module, and none uses all of it
#![allow(dead_code)]

use std::sync::Once;
use std::time::{Duration, Instant};

use beacon::{gps_manager_config, transceiver_config, BeaconController};
use shared_positioning::{
    BeaconConfig, EnvironmentalMonitor, EnvironmentalThresholds, ExtendedEnvironmentalConditions, GpsManager,
    GpsStatus, MockCommunicationManager, MockGpsManager, MockPowerManager, MockTransceiver, TransceiverInterface,
};
use uuid::Uuid;

pub type TestBeacon = BeaconController<MockGpsManager, MockPowerManager, MockCommunicationManager, MockTransceiver>;

/// The controller writes configuration backups to the working directory. Keep
/// them out of the source tree.
pub fn use_scratch_directory() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(env!("CARGO_CRATE_NAME"));
        std::fs::create_dir_all(&dir).unwrap();
        std::env::set_current_dir(dir).unwrap();
    });
}

/// Configuration whose GPS manager notices a change after one second.
pub fn test_config() -> BeaconConfig {
    let mut config = BeaconConfig::new(Uuid::new_v4());
    config.gps.update_interval_s = 1;
    config
}

/// GPS receiver that finds its position at once.
pub fn create_gps(config: &BeaconConfig) -> MockGpsManager {
    let mut gps = MockGpsManager::with_test_positions(gps_manager_config(&config.gps)).unwrap();
    gps.set_acquisition_delay(Duration::ZERO);
    gps
}

pub fn create_beacon(config: BeaconConfig) -> TestBeacon {
    use_scratch_directory();
    let mut transceiver = MockTransceiver::new(1);
    transceiver.configure(transceiver_config()).unwrap();
    let gps = create_gps(&config);
    BeaconController::new(config, gps, MockPowerManager::new(), MockCommunicationManager::new(), transceiver).unwrap()
}

/// Beacon in normal operation, with a GPS position.
pub fn create_running_beacon() -> TestBeacon {
    let mut beacon = create_beacon(test_config());
    beacon.start().unwrap();
    beacon.update_gps().unwrap();
    assert_eq!(beacon.gps_manager.get_status(), GpsStatus::Locked);
    assert_eq!(beacon.operational_state, beacon::OperationalState::Normal);
    beacon
}

pub fn wait_until(mut condition: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(20);
    while !condition() {
        assert!(Instant::now() < deadline, "condition not met in time");
        std::thread::sleep(Duration::from_millis(5));
    }
}

pub fn lose_gps_signal(beacon: &mut TestBeacon) {
    beacon.gps_manager.simulate_signal_loss(true);
    wait_until(|| {
        beacon.gps_manager.update().unwrap();
        beacon.gps_manager.get_status() == GpsStatus::SignalLost
    });
}

pub fn logged(beacon: &TestBeacon, text: &str) -> bool {
    beacon.error_log.iter().any(|entry| entry.message.contains(text))
}

/// Conditions without any sensor reading, to fill in what a test needs.
pub fn no_readings() -> ExtendedEnvironmentalConditions {
    EnvironmentalMonitor::new(EnvironmentalThresholds::default()).get_current_conditions().clone()
}
