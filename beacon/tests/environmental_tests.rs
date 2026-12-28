mod common;

use beacon::{LocalEmergencyType, OperationalState};
use common::{create_beacon, create_running_beacon, lose_gps_signal, no_readings, test_config, TestBeacon};
use shared_positioning::{
    AdaptationAction, EnvironmentalError, EnvironmentalMonitor, EnvironmentalThresholds,
    ExtendedEnvironmentalConditions, GpsManager, GpsStatus, PowerError, PowerManager, PowerOperationMode,
};

/// Weather as the sensors of a beacon see it.
fn weather(
    air_temperature_c: f32,
    humidity_percent: f32,
    atmospheric_pressure_hpa: f32,
    wind_speed_ms: f32,
    wave_height_m: f32,
) -> ExtendedEnvironmentalConditions {
    let mut conditions = no_readings();
    conditions.air_temperature_c = Some(air_temperature_c);
    conditions.humidity_percent = Some(humidity_percent);
    conditions.atmospheric_pressure_hpa = Some(atmospheric_pressure_hpa);
    conditions.wind_speed_ms = Some(wind_speed_ms);
    conditions.wave_height_m = Some(wave_height_m);
    conditions
}

fn update(beacon: &mut TestBeacon, conditions: ExtendedEnvironmentalConditions) -> Vec<AdaptationAction> {
    beacon.environmental_monitor.update_conditions(conditions).unwrap()
}

fn is_battery_temperature_extreme(beacon: &TestBeacon) -> bool {
    let violations = beacon.power_manager.check_thresholds().unwrap();
    violations.iter().any(|v| matches!(v, PowerError::TemperatureExtreme { .. }))
}

#[test]
fn test_extreme_cold_conditions() {
    let mut beacon = create_running_beacon();

    let mut cold = weather(-35.0, 85.0, 1030.0, 20.0, 3.0);
    cold.battery_temperature_c = Some(-35.0);
    let actions = update(&mut beacon, cold);
    assert!(actions.iter().any(|a| matches!(a, AdaptationAction::EnablePowerSaveMode)));

    // Test that power management adapts to cold
    beacon.power_manager.simulate_temperature_change(-35.0);
    assert!(is_battery_temperature_extreme(&beacon));
    beacon.update_environmental_monitoring().unwrap();
    assert_eq!(beacon.power_manager.get_power_mode(), PowerOperationMode::PowerSave);

    // GPS and transmission keep working
    beacon.gps_manager.set_accuracy_variation(2.0);
    beacon.update_gps().unwrap();
    beacon.handle_transmission().unwrap();
    assert_eq!(beacon.get_status().operational_state, OperationalState::PowerSave);
}

#[test]
fn test_extreme_heat_conditions() {
    let mut beacon = create_running_beacon();

    let mut heat = weather(55.0, 95.0, 995.0, 5.0, 1.0);
    heat.battery_temperature_c = Some(55.0);
    let actions = update(&mut beacon, heat);
    assert!(actions.iter().any(|a| matches!(a, AdaptationAction::EnablePowerSaveMode)));

    beacon.power_manager.simulate_temperature_change(55.0);
    assert!(is_battery_temperature_extreme(&beacon));

    // Heat should trigger power save mode
    beacon.handle_emergency(LocalEmergencyType::TemperatureExtreme).unwrap();
    assert_eq!(beacon.power_manager.get_power_mode(), PowerOperationMode::PowerSave);
    beacon.update_environmental_monitoring().unwrap();
    assert_eq!(beacon.get_status().operational_state, OperationalState::PowerSave);
}

#[test]
fn test_storm_conditions() {
    let mut beacon = create_running_beacon();

    let actions = update(&mut beacon, weather(15.0, 98.0, 960.0, 45.0, 8.0));
    assert!(actions.iter().any(|a| matches!(a, AdaptationAction::EnableRoughSeaMode { .. })));
    assert!(beacon.environmental_monitor.is_rough_sea_mode_active());
    beacon.update_environmental_monitoring().unwrap();

    // Test GPS performance in storm
    beacon.gps_manager.set_accuracy_variation(5.0);
    lose_gps_signal(&mut beacon);
    beacon.update_gps().unwrap();
    assert_eq!(beacon.gps_manager.get_status(), GpsStatus::SignalLost);

    // A failed transmission is reported, and the next one is not affected
    beacon.transceiver.set_should_fail_transmission(true);
    beacon.handle_transmission().unwrap_err();
    beacon.transceiver.set_should_fail_transmission(false);
    beacon.handle_transmission().unwrap();

    // System should continue operating despite storm conditions
    beacon.power_manager.simulate_discharge(5.0);
    beacon.check_power_status().unwrap();
    assert_eq!(beacon.get_status().operational_state, OperationalState::Normal);
}

#[test]
fn test_marine_fog_conditions() {
    let mut beacon = create_running_beacon();

    // Fog is no reason to adapt anything
    let actions = update(&mut beacon, weather(12.0, 99.0, 1015.0, 2.0, 0.5));
    assert!(actions.is_empty());
    beacon.update_environmental_monitoring().unwrap();
    assert!(beacon.environmental_monitor.get_statistics().total_measurements > 0);

    beacon.update_gps().unwrap();
    beacon.handle_transmission().unwrap();
    assert_eq!(beacon.get_status().operational_state, OperationalState::Normal);
}

#[test]
fn test_high_altitude_conditions() {
    let mut beacon = create_running_beacon();
    update(&mut beacon, weather(-10.0, 40.0, 850.0, 25.0, 0.0));
    beacon.update_environmental_monitoring().unwrap();

    beacon.gps_manager.set_accuracy_variation(-1.0); // Better accuracy at altitude
    beacon.update_gps().unwrap();

    beacon.power_manager.simulate_temperature_change(-10.0);
    assert!(beacon.power_manager.get_battery_status().unwrap().temperature_c < 0.0);

    beacon.handle_transmission().unwrap();
    assert!(!matches!(beacon.get_status().operational_state, OperationalState::Error(_)));
}

#[test]
fn test_tropical_cyclone_conditions() {
    let mut beacon = create_running_beacon();

    let actions = update(&mut beacon, weather(28.0, 95.0, 940.0, 60.0, 12.0));
    assert!(actions.iter().any(|a| matches!(a, AdaptationAction::EnableRoughSeaMode { .. })));
    assert!(beacon.environmental_monitor.get_statistics().rough_sea_events > 0);
    beacon.update_environmental_monitoring().unwrap();

    beacon.gps_manager.set_accuracy_variation(10.0); // Very poor accuracy
    lose_gps_signal(&mut beacon);
    beacon.power_manager.simulate_discharge(10.0);

    beacon.handle_emergency(LocalEmergencyType::SystemOverload).unwrap();
    assert_eq!(beacon.get_status().operational_state, OperationalState::PowerSave);
}

#[test]
fn test_arctic_conditions() {
    let mut beacon = create_running_beacon();
    update(&mut beacon, weather(-45.0, 70.0, 1040.0, 15.0, 2.0));
    beacon.update_environmental_monitoring().unwrap();

    // Extreme cold makes the battery state critical, whatever its charge
    beacon.power_manager.simulate_temperature_change(-45.0);
    assert!(is_battery_temperature_extreme(&beacon));
    beacon.power_manager.simulate_discharge(20.0); // Rapid discharge in cold
    assert!(beacon.power_manager.get_battery_status().unwrap().is_critical());

    // The periodic check notices by itself and saves power
    beacon.check_power_status().unwrap();
    assert_eq!(beacon.power_manager.get_power_mode(), PowerOperationMode::PowerSave);
    beacon.update_environmental_monitoring().unwrap();
    assert_eq!(beacon.get_status().operational_state, OperationalState::PowerSave);
}

#[test]
fn test_desert_conditions() {
    let mut beacon = create_running_beacon();

    // The sun heats the enclosure above the air temperature
    let mut desert = weather(50.0, 15.0, 1010.0, 10.0, 0.0);
    desert.internal_temperature_c = Some(72.0);
    let actions = update(&mut beacon, desert);
    assert!(actions.iter().any(|a| matches!(a, AdaptationAction::ActivateCooling { .. })));
    assert!(beacon.environmental_monitor.is_cooling_system_active());

    beacon.gps_manager.set_accuracy_variation(-0.5);
    beacon.update_gps().unwrap();

    // 50 °C is the last allowed battery temperature
    beacon.power_manager.simulate_temperature_change(50.0);
    assert!(!is_battery_temperature_extreme(&beacon));
    beacon.power_manager.simulate_temperature_change(50.5);
    assert!(is_battery_temperature_extreme(&beacon));
    beacon.handle_emergency(LocalEmergencyType::TemperatureExtreme).unwrap();
    beacon.update_environmental_monitoring().unwrap();
    assert_eq!(beacon.get_status().operational_state, OperationalState::PowerSave);
}

#[test]
fn test_rapid_weather_changes() {
    let mut beacon = create_running_beacon();
    let sequence = [
        weather(20.0, 60.0, 1015.0, 5.0, 1.0),
        weather(15.0, 85.0, 995.0, 20.0, 3.0), // Front approaching
        weather(8.0, 95.0, 980.0, 35.0, 6.5),  // Storm
    ];

    let mut adapted = Vec::new();
    for (i, conditions) in sequence.into_iter().enumerate() {
        adapted.push(!update(&mut beacon, conditions).is_empty());
        beacon.update_environmental_monitoring().unwrap();
        // One measurement from the test and one from the beacon each time
        assert_eq!(beacon.environmental_monitor.get_statistics().total_measurements, 2 * (i as u64 + 1));
        assert_ne!(beacon.get_status().operational_state, OperationalState::Shutdown);
    }
    assert_eq!(adapted, [false, true, true]);
    assert!(beacon.environmental_monitor.get_statistics().rough_sea_events > 0);
}

#[test]
fn test_environmental_threshold_configuration() {
    let mut beacon = create_beacon(test_config());
    // Too hot, too humid and too rough for the custom limits; the default
    // limits (60 °C, 95 %, 2.5 m) only object to the waves
    let conditions = weather(50.0, 94.0, 1000.0, 10.0, 6.0);
    update(&mut beacon, conditions.clone());
    assert_eq!(beacon.environmental_monitor.get_statistics().threshold_violations, 1);

    beacon.environmental_monitor = EnvironmentalMonitor::new(EnvironmentalThresholds {
        air_temp_max: 45.0,
        humidity_max: 90.0,
        rough_sea_wave_height_threshold: 5.0,
        ..EnvironmentalThresholds::default()
    });
    let actions = update(&mut beacon, conditions);
    assert!(!actions.is_empty());
    assert_eq!(beacon.environmental_monitor.get_statistics().threshold_violations, 3);
}

#[test]
fn test_implausible_reading_is_rejected() {
    let mut beacon = create_beacon(test_config());
    let result = beacon.environmental_monitor.update_conditions(weather(120.0, 60.0, 1015.0, 5.0, 1.0));
    assert!(matches!(result, Err(EnvironmentalError::ReadingOutOfRange { .. })));
}

#[test]
fn test_environmental_data_logging() {
    let mut beacon = create_beacon(test_config());
    for _ in 0..3 {
        beacon.update_environmental_monitoring().unwrap();
    }
    assert_eq!(beacon.environmental_monitor.get_statistics().total_measurements, 3);
    assert_eq!(beacon.environmental_monitor.get_environmental_data_log("wave_height", None).len(), 3);
}
