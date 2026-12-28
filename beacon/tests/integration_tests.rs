mod common;

use std::time::{Duration, Instant, SystemTime};

use beacon::{gps_manager_config, LocalEmergencyType, OperationalState};
use common::{
    create_beacon, create_running_beacon, lose_gps_signal, logged, no_readings, test_config, wait_until,
};
use shared_positioning::{
    BatteryStatus, BeaconError, ChargingStatus, CommError, CommTransmissionStats, CommunicationConfig,
    CommunicationManager, GeodeticPosition, GpsConfig, GpsError, GpsErrorType, GpsManager, GpsPosition, GpsStatus,
    MessageBuilder, MockCommunicationManager, MockGpsManager, MockPowerManager, MockTransceiver, PowerConfig,
    PowerError, PowerManager, PowerOperationMode, StatusReport, SystemHealth, TransceiverConfig,
    TransceiverInterface, TransmissionErrorType,
};
use uuid::Uuid;

/// Integration test for GPS system functionality
#[test]
fn test_gps_integration() {
    let config = GpsConfig {
        acquisition_timeout_s: 30,
        update_interval_s: 1,
        min_satellite_count: 4,
        accuracy_threshold_m: 5.0,
        cold_start_timeout_s: 60,
        ..GpsConfig::default()
    };
    let mut gps_manager = MockGpsManager::with_test_positions(config.clone()).unwrap();
    gps_manager.set_acquisition_delay(Duration::from_millis(50));

    // Test GPS acquisition sequence
    assert_eq!(gps_manager.get_status(), GpsStatus::Initializing);
    assert!(!gps_manager.is_locked());
    gps_manager.start_acquisition().unwrap();
    assert_eq!(gps_manager.get_status(), GpsStatus::Acquiring);
    wait_until(|| {
        gps_manager.update().unwrap();
        gps_manager.is_locked()
    });
    assert_eq!(gps_manager.get_status(), GpsStatus::Locked);

    // Verify position data
    let position = gps_manager.get_current_position().unwrap();
    assert!((-90.0..=90.0).contains(&position.latitude));
    assert!((-180.0..=180.0).contains(&position.longitude));
    assert!(position.accuracy_m <= config.accuracy_threshold_m);
    assert!(position.satellite_count >= config.min_satellite_count);

    // Test signal loss, which shows at the next position update, and recovery
    gps_manager.simulate_signal_loss(true);
    wait_until(|| {
        gps_manager.update().unwrap();
        gps_manager.get_status() == GpsStatus::SignalLost
    });
    gps_manager.simulate_signal_loss(false);
    gps_manager.update().unwrap();
    assert_eq!(gps_manager.get_status(), GpsStatus::Locked);

    // Test hardware fault simulation: reported by the next update, and it
    // prevents a new acquisition
    gps_manager.simulate_hardware_fault(true);
    let mut result = Ok(());
    wait_until(|| {
        result = gps_manager.update();
        result.is_err()
    });
    assert!(matches!(result, Err(GpsError::HardwareFault)));
    assert!(matches!(gps_manager.start_acquisition(), Err(GpsError::HardwareFault)));
    assert_eq!(gps_manager.get_status(), GpsStatus::HardwareFault);

    // Test stop
    gps_manager.simulate_hardware_fault(false);
    gps_manager.stop().unwrap();
    assert_eq!(gps_manager.get_status(), GpsStatus::Initializing);
}

/// Integration test for power management system
#[test]
fn test_power_integration() {
    let mut power_manager = MockPowerManager::with_config(PowerConfig::default()).unwrap();

    // Test initial state
    let initial_capacity = power_manager.get_battery_status().unwrap().capacity_percent;
    assert!(initial_capacity > 0.0);
    assert_eq!(power_manager.get_power_mode(), PowerOperationMode::Normal);

    // Test power mode transitions
    for mode in [PowerOperationMode::PowerSave, PowerOperationMode::Emergency] {
        power_manager.set_power_mode(mode.clone()).unwrap();
        assert_eq!(power_manager.get_power_mode(), mode);
    }

    // Test battery discharge simulation
    power_manager.simulate_discharge(10.0);
    assert!(power_manager.get_battery_status().unwrap().capacity_percent < initial_capacity);
    assert!(power_manager.check_thresholds().unwrap().is_empty());

    // Test threshold violations
    power_manager.simulate_discharge(70.0); // Should trigger low battery
    let low_capacity = power_manager.get_battery_status().unwrap().capacity_percent;
    let violations = power_manager.check_thresholds().unwrap();
    assert!(violations.iter().any(|v| matches!(v, PowerError::ThresholdViolation { .. })));

    // Test charging functionality
    power_manager.simulate_charge(20.0);
    assert!(power_manager.get_battery_status().unwrap().capacity_percent > low_capacity);

    // Test charging status
    for status in [
        ChargingStatus::Charging { rate_ma: 500.0 },
        ChargingStatus::SolarCharging { rate_ma: 200.0, solar_voltage_v: 5.0 },
    ] {
        power_manager.set_charging_status(status.clone());
        assert_eq!(power_manager.get_charging_status().unwrap(), status);
    }

    // Test temperature extremes: below minimum, above maximum
    for temperature_c in [-25.0, 65.0] {
        power_manager.simulate_temperature_change(temperature_c);
        let violations = power_manager.check_thresholds().unwrap();
        assert!(violations.iter().any(|v| matches!(v, PowerError::TemperatureExtreme { .. })));
    }

    // Test emergency shutdown preparation
    power_manager.set_power_mode(PowerOperationMode::Normal).unwrap();
    power_manager.prepare_emergency_shutdown().unwrap();
    assert_eq!(power_manager.get_power_mode(), PowerOperationMode::Emergency);

    // Test power statistics
    assert!(power_manager.get_power_stats().average_current_ma >= 0.0);
}

/// Integration test for communication system
#[test]
fn test_communication_integration() {
    let mut comm_manager = MockCommunicationManager::new();
    comm_manager.configure(CommunicationConfig::default()).unwrap();

    // Test successful connection
    comm_manager.set_connection_success_rate(1.0);
    comm_manager.connect().unwrap();
    assert!(comm_manager.is_connected());

    // Test status report transmission
    let status_report = StatusReport {
        beacon_id: Uuid::new_v4(),
        timestamp: SystemTime::now(),
        position_history: vec![GpsPosition {
            latitude: 37.7749,
            longitude: -122.4194,
            altitude: 10.0,
            timestamp: SystemTime::now(),
            accuracy_m: 3.0,
            satellite_count: 8,
            velocity: None,
            satellites: vec![],
            hdop: 1.5,
            vdop: 2.0,
            quality_score: 0.9,
        }],
        battery_status: BatteryStatus::new(3.7, 100.0, 75.0, 25.0),
        system_health: SystemHealth {
            cpu_usage_percent: 20.0,
            memory_usage_percent: 50.0,
            temperature_c: 25.0,
            gps_signal_quality: 85,
            comm_signal_quality: 80,
            restart_count: 0,
            last_restart_reason: "Normal startup".to_string(),
        },
        transmission_stats: CommTransmissionStats {
            messages_sent: 100,
            transmission_failures: 2,
            last_transmission_time: Some(SystemTime::now()),
            average_transmission_interval_ms: 5000,
            signal_quality_history: vec![85, 87, 83, 89, 86],
            power_level_history: vec![128],
        },
        uptime: Duration::from_secs(3600),
        recent_errors: vec![],
    };
    comm_manager.send_status_report(status_report.clone()).unwrap();

    // Test configuration update checking
    assert!(comm_manager.check_for_updates().unwrap().is_none());

    // Test connection failure and retry
    comm_manager.set_connection_success_rate(0.0);
    assert!(matches!(comm_manager.connect(), Err(CommError::ConnectionFailed(_))));
    assert!(!comm_manager.is_connected());
    assert!(matches!(comm_manager.send_status_report(status_report), Err(CommError::NotConnected)));

    // Test signal strength monitoring
    comm_manager.set_connection_success_rate(1.0);
    comm_manager.connect().unwrap();
    assert!(comm_manager.get_signal_strength().unwrap() <= 100);

    // Test disconnection
    comm_manager.disconnect().unwrap();
    assert!(!comm_manager.is_connected());
}

#[test]
fn test_beacon_start_stop() {
    let mut beacon = create_beacon(test_config());
    beacon.start().unwrap();
    assert_eq!(beacon.operational_state, OperationalState::GpsAcquisition);

    beacon.stop().unwrap();
    assert_eq!(beacon.operational_state, OperationalState::Shutdown);
}

/// End-to-end integration test with mock hardware interfaces
#[test]
fn test_end_to_end_beacon_operation() {
    let mut config = test_config();
    config.transmission.interval_ms = 1000; // Faster for testing
    let mut beacon = create_beacon(config.clone());
    beacon.communication_manager.set_connection_success_rate(1.0);

    // Startup, GPS acquisition and the first broadcast, all by the control loop
    beacon.start().unwrap();
    wait_until(|| {
        beacon.run_cycle().unwrap();
        beacon.transmission_sequence > 0
    });
    let status = beacon.get_status();
    assert_eq!(status.beacon_id, config.beacon_id);
    assert_eq!(status.operational_state, OperationalState::Normal);
    assert_eq!(status.gps_status, GpsStatus::Locked);
    beacon.handle_transmission().unwrap();

    // Test configuration update during operation
    let mut new_config = config;
    new_config.transmission.interval_ms = 3000;
    beacon.update_configuration(new_config).unwrap();
    assert_eq!(beacon.get_config().transmission.interval_ms, 3000);

    // Test emergency scenario
    beacon.power_manager.simulate_discharge(92.0);
    let sent = beacon.transmission_sequence;
    beacon.handle_emergency(LocalEmergencyType::BatteryDepleted).unwrap();
    assert_eq!(beacon.get_status().operational_state, OperationalState::Emergency);
    assert_eq!(beacon.transmission_sequence, sent + 10);

    // Test graceful shutdown
    beacon.stop().unwrap();
    assert_eq!(beacon.get_status().operational_state, OperationalState::Shutdown);
}

/// Test message transmission integration
#[test]
fn test_message_transmission_integration() {
    let beacon_id = Uuid::new_v4();
    let builder = MessageBuilder::new();
    let position = GeodeticPosition { latitude: 37.7749, longitude: -122.4194, depth: 10.0 };

    let mut transceiver = MockTransceiver::new(1);
    transceiver.configure(TransceiverConfig::default()).unwrap();
    let v1_message = builder.build_v1_message_with_uuid(beacon_id, position, 85, 123).unwrap();
    transceiver.transmit_message(&v1_message).unwrap();
    let v2_message = builder.build_v2_message_with_uuid(beacon_id, position, 87, 124).unwrap();
    transceiver.transmit_message(&v2_message).unwrap();
    let v3_message = builder.build_v3_message(beacon_id, position, 89, 125).unwrap();
    transceiver.transmit_message(&v3_message).unwrap();

    // Test transmission power control
    transceiver.set_transmission_power(200).unwrap();
    assert_eq!(transceiver.get_transmission_status().current_power_level, 200);

    // Test transmission failure handling and recovery
    transceiver.set_should_fail_transmission(true);
    assert!(matches!(transceiver.transmit_message(&v1_message), Err(CommError::HardwareError { .. })));
    transceiver.set_should_fail_transmission(false);
    transceiver.transmit_message(&v1_message).unwrap();
}

/// Test environmental conditions and system adaptation
#[test]
fn test_environmental_adaptation_integration() {
    let mut beacon = create_beacon(test_config());
    beacon.update_environmental_monitoring().unwrap();

    // Extreme cold with high waves, then extreme heat
    let mut cold = no_readings();
    cold.air_temperature_c = Some(-25.0);
    cold.humidity_percent = Some(95.0);
    cold.atmospheric_pressure_hpa = Some(980.0);
    cold.wind_speed_ms = Some(30.0);
    cold.wave_height_m = Some(6.0);
    let mut hot = no_readings();
    hot.air_temperature_c = Some(65.0);
    hot.battery_temperature_c = Some(55.0);
    hot.wave_height_m = Some(1.0);
    for conditions in [cold, hot] {
        let actions = beacon.environmental_monitor.update_conditions(conditions).unwrap();
        assert!(!actions.is_empty());
        beacon.update_environmental_monitoring().unwrap();
    }

    let stats = beacon.environmental_monitor.get_statistics();
    assert_eq!(stats.total_measurements, 5);
    assert!(stats.adaptation_actions >= 2);
}

/// Test system reliability and fault tolerance
#[test]
fn test_reliability_and_fault_tolerance() {
    let mut beacon = create_running_beacon();

    // Test transmission fault tolerance
    beacon.transceiver.set_should_fail_transmission(true);
    assert!(matches!(
        beacon.handle_transmission(),
        Err(BeaconError::TransmissionError { error_type: TransmissionErrorType::TransceiverFault, .. })
    ));
    beacon.transceiver.set_should_fail_transmission(false);
    beacon.handle_transmission().unwrap();

    // Test GPS fault tolerance
    beacon.gps_manager.simulate_hardware_fault(true);
    let mut result = Ok(());
    wait_until(|| {
        result = beacon.update_gps();
        result.is_err()
    });
    assert!(matches!(result, Err(BeaconError::GpsError { error_type: GpsErrorType::HardwareFault, .. })));
    beacon.gps_manager.simulate_hardware_fault(false);

    // Test power system fault tolerance
    beacon.power_manager.set_simulate_faults(true);
    assert!(matches!(beacon.check_power_status(), Err(BeaconError::PowerError { .. })));
    beacon.power_manager.set_simulate_faults(false);

    // Without a connection the beacon works on, with a warning
    beacon.communication_manager.set_connection_success_rate(0.0);
    beacon.check_communication().unwrap();
    assert!(logged(&beacon, "Communication connection failed"));

    // Test reliability monitoring
    beacon.update_reliability_monitoring().unwrap();
    let report = beacon.reliability_monitor.generate_reliability_report().unwrap();
    assert!((0.0..=1.0).contains(&report.overall_metrics.overall_availability));

    // Test hardware diagnostics. They must not hold up the position broadcasts,
    // not even with a component that needs attention
    let start = Instant::now();
    beacon.run_hardware_diagnostics().unwrap();
    assert!(start.elapsed() < Duration::from_secs(1));
    assert_eq!(beacon.hardware_monitor.get_statistics().total_diagnostics, 1);
    assert!(beacon.hardware_monitor.get_statistics().faults_detected >= 1);
}

/// Performance test for continuous operation
#[test]
fn test_continuous_operation_performance() {
    let mut beacon = create_running_beacon();
    beacon.communication_manager.set_connection_success_rate(1.0);

    let start = Instant::now();
    for _ in 0..10 {
        beacon.update_gps().unwrap();
        beacon.check_power_status().unwrap();
        beacon.handle_transmission().unwrap();
        beacon.check_communication().unwrap();
        beacon.check_system_health();
    }
    assert!(start.elapsed() < Duration::from_secs(5));
    assert_eq!(beacon.get_status().transmission_stats.messages_sent, 10);
}

/// The control loop broadcasts the last known position while the signal is lost
#[test]
fn test_broadcast_continues_after_signal_loss() {
    let mut beacon = create_running_beacon();
    lose_gps_signal(&mut beacon);
    beacon.handle_transmission().unwrap();
    assert_eq!(beacon.transmission_sequence, 1);
}

#[test]
fn test_gps_settings_reach_the_gps_manager() {
    let mut config = test_config();
    config.gps.acquisition_timeout_s = 77;
    config.gps.min_satellite_count = 6;
    config.gps.accuracy_threshold_m = 2.5;
    let gps = gps_manager_config(&config.gps);
    assert_eq!((gps.acquisition_timeout_s, gps.update_interval_s, gps.min_satellite_count), (77, 1, 6));
    assert_eq!((gps.accuracy_threshold_m, gps.cold_start_timeout_s), (2.5, config.gps.cold_start_timeout_s));
}
