use std::time::{Duration, Instant, SystemTime};
use uuid::Uuid;

use shared_positioning::{
    BatteryHealth, BatteryStatus, BatteryStatusSnapshot, BeaconBatteryHealth, BeaconChargingStatus, BeaconConfig,
    BeaconError, BeaconPowerMode, CommunicationManager, ConfigurationErrorType, GeodeticPosition, GpsErrorType,
    GpsManager, GpsStatus, MessageBuilder, MockCommunicationManager, MockGpsManager, MockPowerManager,
    MockTransceiver, PowerErrorType, TransceiverInterface, TransmissionErrorType,
};

use crate::{gps_manager_config, transceiver_config, BeaconController, LocalEmergencyType, OperationalState};

type TestController = BeaconController<MockGpsManager, MockPowerManager, MockCommunicationManager, MockTransceiver>;

fn create_controller(config: BeaconConfig) -> TestController {
    let mut gps = MockGpsManager::with_test_positions(gps_manager_config(&config.gps)).unwrap();
    gps.set_acquisition_delay(Duration::ZERO);
    let mut transceiver = MockTransceiver::new(1);
    transceiver.configure(transceiver_config()).unwrap();
    BeaconController::new(config, gps, MockPowerManager::new(), MockCommunicationManager::new(), transceiver).unwrap()
}

fn create_test_controller() -> TestController {
    create_controller(BeaconConfig::new(Uuid::new_v4()))
}

fn lock_gps(controller: &mut TestController) {
    controller.gps_manager.start_acquisition().unwrap();
    controller.update_gps().unwrap();
    assert_eq!(controller.gps_manager.get_status(), GpsStatus::Locked);
}

fn wait_until(mut condition: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(20);
    while !condition() {
        assert!(Instant::now() < deadline, "condition not met in time");
        std::thread::sleep(Duration::from_millis(5));
    }
}

fn logged(controller: &TestController, text: &str) -> bool {
    controller.error_log.iter().any(|entry| entry.message.contains(text))
}

fn invalid_parameter(result: Result<(), BeaconError>) -> String {
    match result {
        Err(BeaconError::ConfigurationError {
            error_type: ConfigurationErrorType::ParameterOutOfRange, parameter_name, ..
        }) => parameter_name,
        other => panic!("expected a parameter out of range, got {other:?}"),
    }
}

#[test]
fn test_beacon_controller_creation() {
    let config = BeaconConfig::new(Uuid::new_v4());
    let controller = create_controller(config.clone());
    assert_eq!(controller.get_config().beacon_id, config.beacon_id);
    assert_eq!(controller.operational_state, OperationalState::Initializing);
}

#[test]
fn test_config_validation() {
    let mut config = BeaconConfig::new(Uuid::new_v4());
    assert!(TestController::validate_config(&config).is_ok());

    for interval_ms in [500, 70000] {
        config.transmission.interval_ms = interval_ms;
        assert_eq!(invalid_parameter(TestController::validate_config(&config)), "transmission.interval_ms");
    }
    config.transmission.interval_ms = 5000;

    config.emergency.emergency_interval_ms = 500; // Too low
    assert_eq!(invalid_parameter(TestController::validate_config(&config)), "emergency.emergency_interval_ms");
}

#[test]
fn test_configuration_update() {
    let mut controller = create_test_controller();
    let mut new_config = BeaconConfig::new(Uuid::new_v4());
    new_config.transmission.interval_ms = 10000;
    new_config.gps.update_interval_s = 10;

    controller.update_configuration(new_config).unwrap();
    assert_eq!(controller.get_config().transmission.interval_ms, 10000);
    assert_eq!(controller.get_config().gps.update_interval_s, 10);
}

#[test]
fn test_emergency_handling() {
    let mut controller = create_test_controller();
    let mut battery_status = BatteryStatus::new(3.0, 100.0, 3.0, 25.0);
    battery_status.health = BatteryHealth::Critical;
    controller.power_manager.set_battery_status(battery_status);

    assert!(controller.handle_emergency(LocalEmergencyType::BatteryDepleted).is_ok());
    assert_eq!(controller.operational_state, OperationalState::Emergency);

    assert!(controller.handle_emergency(LocalEmergencyType::HardwareFault).is_ok());
    assert!(matches!(controller.operational_state, OperationalState::Error(_)));

    assert!(controller.handle_emergency(LocalEmergencyType::GpsSignalLost).is_ok());
    assert!(controller.handle_emergency(LocalEmergencyType::TemperatureExtreme).is_ok());

    assert!(controller.handle_emergency(LocalEmergencyType::SystemOverload).is_ok());
    assert_eq!(controller.operational_state, OperationalState::PowerSave);
}

#[test]
fn test_gps_state_transitions() {
    let mut config = BeaconConfig::new(Uuid::new_v4());
    config.gps.acquisition_timeout_s = 1;
    config.gps.update_interval_s = 1;

    // Acquisition takes longer than the timeout
    let mut controller = create_controller(config.clone());
    controller.gps_manager.set_acquisition_delay(Duration::from_secs(120));
    controller.gps_manager.start_acquisition().unwrap();
    let mut result = Ok(());
    wait_until(|| {
        result = controller.update_gps();
        result.is_err()
    });
    assert!(matches!(result, Err(BeaconError::GpsError { error_type: GpsErrorType::AcquisitionTimeout, .. })));

    // Signal lost for longer than five minutes: an emergency, but not an error
    let mut controller = create_controller(config.clone());
    lock_gps(&mut controller);
    controller.gps_manager.simulate_signal_loss(true);
    wait_until(|| {
        controller.update_gps().unwrap();
        controller.gps_manager.get_status() == GpsStatus::SignalLost
    });
    assert!(!logged(&controller, "Emergency triggered"));
    controller.last_gps_update = Some(SystemTime::now() - Duration::from_secs(400));
    controller.update_gps().unwrap();
    assert!(logged(&controller, "Emergency triggered: GpsSignalLost"));

    // Hardware fault
    let mut controller = create_controller(config);
    controller.gps_manager.start_acquisition().unwrap();
    controller.gps_manager.simulate_hardware_fault(true);
    assert!(matches!(
        controller.update_gps(),
        Err(BeaconError::GpsError { error_type: GpsErrorType::HardwareFault, .. })
    ));
}

#[test]
fn test_power_status_monitoring() {
    let mut controller = create_test_controller();
    assert!(controller.check_power_status().is_ok());
    assert_eq!(controller.operational_state, OperationalState::Initializing);

    // An empty battery is handled as an emergency
    controller.power_manager.simulate_discharge(92.0);
    assert!(controller.check_power_status().is_ok());
    assert_eq!(controller.operational_state, OperationalState::Emergency);

    let mut controller = create_test_controller();
    controller.operational_state = OperationalState::Normal;
    controller.power_manager.simulate_discharge(62.0); // 23 % left, should trigger power save
    assert!(controller.check_power_status().is_ok());
    assert_eq!(controller.operational_state, OperationalState::PowerSave);
}

#[test]
fn test_transmission_handling() {
    let mut controller = create_test_controller();

    // No position, no message
    assert!(matches!(
        controller.handle_transmission(),
        Err(BeaconError::TransmissionError { error_type: TransmissionErrorType::MessageBuildFailed, .. })
    ));
    assert_eq!(controller.transmission_sequence, 0);

    lock_gps(&mut controller);
    controller.operational_state = OperationalState::Normal;
    controller.handle_transmission().unwrap();
    assert!(controller.last_transmission.is_some());
    assert_eq!(controller.transmission_sequence, 1);

    // Still works with the last known position after the signal is lost
    controller.gps_manager.simulate_signal_loss(true);
    wait_until(|| {
        controller.gps_manager.update().unwrap();
        controller.gps_manager.get_status() == GpsStatus::SignalLost
    });
    controller.handle_transmission().unwrap();
    assert_eq!(controller.transmission_sequence, 2);
}

#[test]
fn test_communication_management() {
    let mut controller = create_test_controller();
    controller.communication_manager.set_connection_success_rate(1.0);
    controller.check_communication().unwrap();
    assert_eq!(controller.communication_manager.get_reports_sent(), 1);
    assert!(controller.get_status().communication_status.last_successful_contact.is_some());

    // The beacon works on without a connection: a warning, not an error
    controller.communication_manager.disconnect().unwrap();
    controller.communication_manager.set_connection_success_rate(0.0);
    controller.check_communication().unwrap();
    assert_eq!(controller.communication_manager.get_reports_sent(), 1);
    assert!(!controller.get_status().communication_status.is_connected);
    assert!(logged(&controller, "Communication connection failed"));
}

#[test]
fn test_system_health_monitoring() {
    let mut controller = create_test_controller();
    controller.check_system_health();
    assert!((0.0..=1.0).contains(&controller.get_system_health_score()));
}

#[test]
fn test_diagnostic_reporting() {
    let mut controller = create_test_controller();
    let report = controller.generate_diagnostic_report();
    assert!((0.0..=1.0).contains(&report.system_health.overall_health_score));
    assert_eq!(report.beacon_id, Some(controller.get_config().beacon_id));
    assert_eq!(report.error_statistics.total_errors, 0);
}

#[test]
fn test_environmental_monitoring() {
    let mut controller = create_test_controller();
    controller.update_environmental_monitoring().unwrap();

    let mut conditions = controller.environmental_monitor.get_current_conditions().clone();
    conditions.air_temperature_c = Some(70.0); // Extreme temperature
    conditions.humidity_percent = Some(95.0);
    conditions.wind_speed_ms = Some(25.0); // High wind
    conditions.wave_height_m = Some(5.0); // High waves
    let actions = controller.environmental_monitor.update_conditions(conditions).unwrap();
    assert!(!actions.is_empty());

    controller.update_environmental_monitoring().unwrap();
    assert_eq!(controller.environmental_monitor.get_statistics().total_measurements, 3);
}

#[test]
fn test_hardware_diagnostics() {
    let mut controller = create_test_controller();
    controller.run_hardware_diagnostics().unwrap();
    assert!(controller.hardware_monitor.get_statistics().total_diagnostics >= 1);
}

#[test]
fn test_reliability_monitoring() {
    let mut controller = create_test_controller();
    controller.update_reliability_monitoring().unwrap();
    let report = controller.reliability_monitor.generate_reliability_report().unwrap();
    assert!((0.0..=1.0).contains(&report.overall_metrics.overall_availability));
}

#[test]
fn test_error_recovery_strategies() {
    let mut controller = create_test_controller();

    let gps_error = BeaconError::GpsError {
        error_type: GpsErrorType::SignalLost,
        last_known_position: None,
        satellite_count: 0,
        signal_strength: None,
    };
    let strategy = controller.log_beacon_error(gps_error).unwrap();
    assert!(controller.apply_recovery_strategy(strategy).is_ok());

    let power_error = BeaconError::PowerError {
        error_type: PowerErrorType::BatteryDepleted,
        battery_status: BatteryStatusSnapshot {
            voltage_v: 3.0,
            current_ma: 100.0,
            capacity_percent: 3.0,
            temperature_c: 25.0,
            health: BeaconBatteryHealth::Critical,
            cycles: 100,
        },
        power_mode: BeaconPowerMode::Emergency,
        charging_status: BeaconChargingStatus::NotCharging,
    };
    let strategy = controller.log_beacon_error(power_error).unwrap();
    assert!(controller.apply_recovery_strategy(strategy).is_ok());
}

#[test]
fn test_message_building_and_transmission() {
    let mut controller = create_test_controller();
    lock_gps(&mut controller);
    let fix = controller.gps_manager.get_current_position().unwrap();
    let position = GeodeticPosition { latitude: fix.latitude, longitude: fix.longitude, depth: 1.5 };
    let beacon_id = controller.get_config().beacon_id;

    let builder = MessageBuilder::new();
    let messages = [
        builder.build_v1_message_with_uuid(beacon_id, position, 8, 0).unwrap(),
        builder.build_v2_message_with_uuid(beacon_id, position, 8, 0).unwrap(),
        builder.build_v3_message(beacon_id, position, 8, 0).unwrap(),
    ];
    for message in messages {
        controller.transceiver.transmit_message(&message).unwrap();
    }
}

/// The controller is not `Send` (its log handlers are not), so the service shares
/// it between tasks on one thread.
#[tokio::test]
async fn test_concurrent_operations() {
    let controller = tokio::sync::RwLock::new(create_test_controller());
    let read_status = || async {
        for _ in 0..10 {
            let controller = controller.write().await;
            assert_eq!(controller.get_status().beacon_id, controller.get_config().beacon_id);
            tokio::task::yield_now().await;
        }
    };
    tokio::join!(read_status(), read_status(), read_status(), read_status(), read_status());
}

#[test]
fn test_error_log_keeps_only_the_newest_entries() {
    let mut controller = create_test_controller();
    controller.handle_emergency(LocalEmergencyType::CommunicationLost).unwrap();
    for _ in 0..1000 {
        // Logs a warning, because there is no GPS position yet
        controller.handle_transmission().unwrap_err();
    }
    assert_eq!(controller.error_log.len(), 100);
    assert!(controller.error_log.iter().all(|entry| entry.message.contains("No GPS position")));
}

#[test]
fn test_configuration_persistence() {
    let config = BeaconConfig::new(Uuid::new_v4());
    let controller = create_controller(config.clone());
    let stored_config = controller.get_config();
    assert_eq!(stored_config.beacon_id, config.beacon_id);
    assert_eq!(stored_config.transmission.interval_ms, config.transmission.interval_ms);
    assert_eq!(stored_config.gps.acquisition_timeout_s, config.gps.acquisition_timeout_s);
}
