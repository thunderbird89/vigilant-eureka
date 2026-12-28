mod common;

use std::time::{Duration, SystemTime};

use beacon::{gps_manager_config, LocalEmergencyType, OperationalState};
use common::{create_beacon, create_running_beacon, lose_gps_signal, logged, test_config, wait_until, TestBeacon};
use shared_positioning::{
    BatteryStatus, BeaconError, BeaconSystemState, ChargingStatus, CommError, CommunicationManager,
    ConfigurationErrorType, GeodeticPosition, GpsError, GpsErrorType, GpsManager, GpsStatus, HardwareComponent,
    HardwareFaultType, MessageBuilder, MessageParseError, MockGpsManager, MockTransceiver, PowerConfig, PowerError,
    PowerManager, PowerOperationMode, ResourceUsageSnapshot, StatusReport, SystemErrorType, SystemHealth,
    TransceiverInterface, TransmissionErrorType,
};
use uuid::Uuid;

/// Update the GPS until it reports an error, and return its type.
fn gps_error(beacon: &mut TestBeacon) -> GpsErrorType {
    let mut result = Ok(());
    wait_until(|| {
        result = beacon.update_gps();
        result.is_err()
    });
    match result {
        Err(BeaconError::GpsError { error_type, .. }) => error_type,
        other => panic!("expected a GPS error, got {other:?}"),
    }
}

fn is_transmission_error(result: Result<(), BeaconError>, expected: TransmissionErrorType) -> bool {
    matches!(result, Err(BeaconError::TransmissionError { error_type, .. }) if error_type == expected)
}

#[test]
fn test_gps_hardware_failure() {
    let mut beacon = create_running_beacon();
    beacon.gps_manager.simulate_hardware_fault(true);
    assert_eq!(gps_error(&mut beacon), GpsErrorType::HardwareFault);

    // Verify system enters error state
    beacon.handle_emergency(LocalEmergencyType::HardwareFault).unwrap();
    assert!(matches!(beacon.operational_state, OperationalState::Error(_)));

    // The beacon restarts the receiver by itself once the fault is gone
    beacon.gps_manager.simulate_hardware_fault(false);
    wait_until(|| {
        let _ = beacon.update_gps();
        beacon.gps_manager.get_status() == GpsStatus::Locked
    });
}

#[test]
fn test_gps_signal_loss_scenarios() {
    let mut beacon = create_running_beacon();
    beacon.gps_manager.set_accuracy_variation(5.0); // Poor accuracy
    beacon.update_gps().unwrap();
    lose_gps_signal(&mut beacon);
    beacon.update_gps().unwrap();
    assert!(!logged(&beacon, "Emergency triggered"));

    // Prolonged signal loss is an emergency, but the beacon goes on
    beacon.last_gps_update = Some(SystemTime::now() - Duration::from_secs(400));
    beacon.update_gps().unwrap();
    assert!(logged(&beacon, "Emergency triggered: GpsSignalLost"));

    // Test signal recovery
    beacon.gps_manager.simulate_signal_loss(false);
    beacon.gps_manager.set_accuracy_variation(-3.0);
    beacon.update_gps().unwrap();
    assert_eq!(beacon.gps_manager.get_status(), GpsStatus::Locked);
}

#[test]
fn test_gps_acquisition_timeout() {
    let mut config = test_config();
    config.gps.acquisition_timeout_s = 1;
    let mut beacon = create_beacon(config);
    beacon.gps_manager.set_acquisition_delay(Duration::from_secs(120));
    beacon.gps_manager.start_acquisition().unwrap();

    assert_eq!(gps_error(&mut beacon), GpsErrorType::AcquisitionTimeout);
    assert_eq!(beacon.gps_manager.get_status(), GpsStatus::HardwareFault);
}

#[test]
fn test_power_system_failures() {
    let mut beacon = create_running_beacon();

    // Battery depletion: an emergency in which the beacon sends its position
    beacon.power_manager.simulate_discharge(97.0);
    beacon.check_power_status().unwrap();
    assert!(logged(&beacon, "Emergency triggered: BatteryDepleted"));
    assert_eq!(beacon.operational_state, OperationalState::Emergency);
    assert_eq!(beacon.power_manager.get_power_mode(), PowerOperationMode::Emergency);
    assert_eq!(beacon.transmission_sequence, 10);

    // Test charging system failure
    beacon.power_manager.set_charging_status(ChargingStatus::ChargingFault("Charger disconnected".to_string()));
    assert!(matches!(beacon.power_manager.get_charging_status(), Ok(ChargingStatus::ChargingFault(_))));

    // Test emergency shutdown
    beacon.power_manager.prepare_emergency_shutdown().unwrap();
    assert_eq!(beacon.power_manager.get_power_mode(), PowerOperationMode::Emergency);

    // Test power sensor failure
    beacon.power_manager.set_simulate_faults(true);
    assert!(matches!(beacon.power_manager.get_battery_status(), Err(PowerError::HardwareFault(_))));
    assert!(matches!(beacon.check_power_status(), Err(BeaconError::PowerError { .. })));
}

#[test]
fn test_temperature_extreme_failures() {
    let mut beacon = create_running_beacon();
    for temperature_c in [-50.0, 70.0] {
        beacon.power_manager.simulate_temperature_change(temperature_c);
        let violations = beacon.power_manager.check_thresholds().unwrap();
        assert!(violations.iter().any(|v| matches!(v, PowerError::TemperatureExtreme { .. })));
    }

    // Test temperature-induced emergency
    beacon.handle_emergency(LocalEmergencyType::TemperatureExtreme).unwrap();
    assert_eq!(beacon.power_manager.get_power_mode(), PowerOperationMode::PowerSave);
}

#[test]
fn test_voltage_and_current_failures() {
    let mut beacon = create_running_beacon();

    let mut battery_status = BatteryStatus::new(2.5, 100.0, 50.0, 25.0); // Voltage too low
    beacon.power_manager.set_battery_status(battery_status.clone());
    let violations = beacon.power_manager.check_thresholds().unwrap();
    assert!(violations.iter().any(|v| matches!(v, PowerError::VoltageOutOfRange { .. })));

    battery_status.current_ma = 3000.0; // Exceeds maximum
    beacon.power_manager.set_battery_status(battery_status);
    let violations = beacon.power_manager.check_thresholds().unwrap();
    assert!(violations.iter().any(|v| matches!(v, PowerError::CurrentOverload { .. })));
}

#[test]
fn test_communication_system_failures() {
    let mut beacon = create_running_beacon();

    // Without a connection the beacon works on, and no report counts as sent
    beacon.communication_manager.set_connection_success_rate(0.0);
    for _ in 0..10 {
        beacon.check_communication().unwrap();
    }
    assert!(logged(&beacon, "Communication connection failed"));
    assert_eq!(beacon.communication_manager.get_connection_stats().failed_connections, 10);
    assert_eq!(beacon.communication_manager.get_reports_sent(), 0);
    assert_eq!(beacon.get_status().communication_status.last_successful_contact, None);

    // Test status report transmission failure
    let status = beacon.get_status();
    let report = StatusReport {
        beacon_id: status.beacon_id,
        timestamp: SystemTime::now(),
        position_history: vec![],
        battery_status: status.battery_status,
        system_health: SystemHealth { comm_signal_quality: 0, ..status.system_health },
        transmission_stats: status.transmission_stats,
        uptime: status.uptime,
        recent_errors: vec![],
    };
    assert!(matches!(beacon.communication_manager.send_status_report(report), Err(CommError::NotConnected)));

    // The report goes out as soon as a connection is possible
    beacon.communication_manager.set_connection_success_rate(1.0);
    beacon.check_communication().unwrap();
    assert_eq!(beacon.communication_manager.get_reports_sent(), 1);
}

#[test]
fn test_transmission_system_failures() {
    let mut beacon = create_running_beacon();

    // Every failed attempt is reported and none is counted as sent
    beacon.transceiver.set_should_fail_transmission(true);
    for _ in 0..3 {
        assert!(is_transmission_error(beacon.handle_transmission(), TransmissionErrorType::TransceiverFault));
    }
    assert_eq!(beacon.transmission_sequence, 0);
    assert_eq!(beacon.last_transmission, None);
    beacon.transceiver.set_should_fail_transmission(false);
    beacon.handle_transmission().unwrap();
    assert_eq!(beacon.transmission_sequence, 1);

    // Test transmission power failure
    let mut uninitialized = MockTransceiver::new(2);
    assert!(matches!(uninitialized.set_transmission_power(200), Err(CommError::ConnectionFailed(_))));

    // A nearly empty battery does not silence the beacon
    beacon.power_manager.simulate_discharge(84.0);
    beacon.handle_transmission().unwrap();
}

#[test]
fn test_message_building_failures() {
    let beacon_id = Uuid::new_v4();
    let builder = MessageBuilder::new();
    let valid = GeodeticPosition { latitude: 37.7749, longitude: -122.4194, depth: 10.0 };

    for (position, invalid_field) in [
        (GeodeticPosition { latitude: 91.0, ..valid }, "latitude"),
        (GeodeticPosition { longitude: -181.0, ..valid }, "longitude"),
        (GeodeticPosition { depth: -10.0, ..valid }, "depth"),
    ] {
        for result in [
            builder.build_v1_message_with_uuid(beacon_id, position, 85, 123),
            builder.build_v2_message_with_uuid(beacon_id, position, 85, 123),
            builder.build_v3_message(beacon_id, position, 85, 123),
            builder.build_v4_message(beacon_id, position, 85, 123, 1_700_000_000_000_000),
        ] {
            assert!(
                matches!(&result, Err(MessageParseError::InvalidPosition { field, .. }) if field == invalid_field),
                "{invalid_field}: {result:?}"
            );
        }
    }
}

#[test]
fn test_configuration_failures() {
    let mut beacon = create_beacon(test_config());

    // Transmission interval too short
    let mut invalid_config = test_config();
    invalid_config.transmission.interval_ms = 500;
    assert!(matches!(
        beacon.update_configuration(invalid_config.clone()),
        Err(BeaconError::ConfigurationError { error_type: ConfigurationErrorType::ParameterOutOfRange, .. })
    ));

    // Too few satellites
    invalid_config.transmission.interval_ms = 5000;
    invalid_config.gps.min_satellite_count = 2;
    let gps_config = gps_manager_config(&invalid_config.gps);
    assert!(matches!(MockGpsManager::new(gps_config), Err(GpsError::ConfigurationInvalid)));
    assert!(matches!(
        beacon.update_configuration(invalid_config),
        Err(BeaconError::GpsError { error_type: GpsErrorType::ConfigurationInvalid, .. })
    ));
    assert_eq!(beacon.get_config().gps.min_satellite_count, 4, "the valid configuration must stay in use");

    // Low battery threshold below the critical one
    let power_config = PowerConfig {
        low_battery_threshold_percent: 5.0,
        critical_battery_threshold_percent: 10.0,
        ..PowerConfig::default()
    };
    assert!(matches!(power_config.validate(), Err(PowerError::ConfigurationInvalid(_))));
}

#[test]
fn test_system_resource_exhaustion() {
    let mut beacon = create_running_beacon();
    beacon.communication_manager.set_connection_success_rate(0.0);

    for i in 0..1000 {
        beacon.log_beacon_error(BeaconError::SystemError {
            error_type: SystemErrorType::ResourceExhausted,
            system_state: BeaconSystemState {
                operational_state: "Normal".to_string(),
                uptime_ms: 0,
                last_gps_fix: None,
                last_transmission: None,
                last_communication: None,
                active_threads: 1,
                error_count: i,
            },
            resource_usage: ResourceUsageSnapshot {
                memory_usage_bytes: 1024,
                memory_total_bytes: 1024 * 1024,
                cpu_usage_percent: 90.0,
                flash_usage_bytes: 2048,
                flash_total_bytes: 1024 * 1024,
                active_connections: 1,
            },
        });
        beacon.check_communication().unwrap(); // Logs the failed connection
    }
    assert_eq!(beacon.error_log.len(), 100);

    // Test system overload emergency
    beacon.handle_emergency(LocalEmergencyType::SystemOverload).unwrap();
    assert_eq!(beacon.operational_state, OperationalState::PowerSave);
}

#[test]
fn test_hardware_component_failures() {
    let mut beacon = create_beacon(test_config());
    for (component, fault_type, recovery_possible) in [
        (HardwareComponent::GpsReceiver, HardwareFaultType::ComponentFailure, false),
        (HardwareComponent::PowerManagement, HardwareFaultType::SensorMalfunction, true),
        (HardwareComponent::CommunicationModule, HardwareFaultType::CommunicationTimeout, true),
        (HardwareComponent::Transceiver, HardwareFaultType::ComponentFailure, false),
    ] {
        let error = BeaconError::HardwareError { component, fault_type, diagnostic_data: vec![], recovery_possible };
        assert!(beacon.log_beacon_error(error).is_some());
    }
}

#[test]
fn test_cascading_failures() {
    let mut beacon = create_running_beacon();

    // GPS failure: the last known position is still broadcast
    beacon.gps_manager.simulate_hardware_fault(true);
    assert_eq!(gps_error(&mut beacon), GpsErrorType::HardwareFault);
    beacon.handle_transmission().unwrap();

    // Add power system stress and a communication failure
    beacon.power_manager.simulate_discharge(85.0);
    beacon.power_manager.simulate_temperature_change(55.0);
    beacon.communication_manager.set_connection_success_rate(0.0);
    beacon.check_power_status().unwrap();
    beacon.check_communication().unwrap();
    assert!(logged(&beacon, "Communication connection failed"));
    assert_eq!(beacon.get_status().operational_state, OperationalState::Emergency);

    beacon.handle_emergency(LocalEmergencyType::SystemOverload).unwrap();
    assert_eq!(beacon.get_status().operational_state, OperationalState::PowerSave);
}

#[test]
fn test_recovery_from_failures() {
    let mut beacon = create_running_beacon();

    // Introduce multiple failures, all of which are detected
    beacon.gps_manager.simulate_hardware_fault(true);
    beacon.power_manager.set_simulate_faults(true);
    beacon.communication_manager.set_connection_success_rate(0.0);
    beacon.transceiver.set_should_fail_transmission(true);
    assert_eq!(gps_error(&mut beacon), GpsErrorType::HardwareFault);
    assert!(matches!(beacon.power_manager.get_battery_status(), Err(PowerError::HardwareFault(_))));
    beacon.check_communication().unwrap();
    assert!(!beacon.communication_manager.is_connected());
    assert!(is_transmission_error(beacon.handle_transmission(), TransmissionErrorType::TransceiverFault));

    // Begin recovery process
    beacon.gps_manager.simulate_hardware_fault(false);
    beacon.power_manager.set_simulate_faults(false);
    beacon.communication_manager.set_connection_success_rate(1.0);
    beacon.transceiver.set_should_fail_transmission(false);

    beacon.gps_manager.start_acquisition().unwrap();
    wait_until(|| {
        beacon.update_gps().unwrap();
        beacon.gps_manager.get_status() == GpsStatus::Locked
    });
    beacon.check_power_status().unwrap();
    beacon.check_communication().unwrap();
    assert!(beacon.communication_manager.is_connected());
    beacon.handle_transmission().unwrap();

    // System should return to normal operation
    assert_eq!(beacon.get_status().operational_state, OperationalState::Normal);
}

#[test]
fn test_graceful_degradation() {
    let mut beacon = create_running_beacon();

    // Should still be able to transmit with last known position
    lose_gps_signal(&mut beacon);
    beacon.handle_transmission().unwrap();

    // Moderate battery drain leads to power save mode
    beacon.power_manager.simulate_discharge(75.0);
    beacon.check_power_status().unwrap();
    assert_eq!(beacon.operational_state, OperationalState::PowerSave);
    assert_eq!(beacon.power_manager.get_power_mode(), PowerOperationMode::PowerSave);

    // Transmissions go on whenever the transceiver works
    beacon.communication_manager.set_connection_success_rate(0.0);
    beacon.check_communication().unwrap();
    for failing in [true, false, true, false] {
        beacon.transceiver.set_should_fail_transmission(failing);
        assert_eq!(beacon.handle_transmission().is_err(), failing);
    }
    assert_eq!(beacon.transmission_sequence, 3);
    assert_ne!(beacon.get_status().operational_state, OperationalState::Shutdown);
}
