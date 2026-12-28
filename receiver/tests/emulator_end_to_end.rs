//! Virtual beacons, the IPC server of the emulator and the real receiver binary.

use std::process::Output;
use std::time::Duration;

use beacon_emulator::{IpcServer, VirtualBeacon};
use shared_positioning::geodesy::slant_range_m;
use shared_positioning::{BeaconConfig, BeaconMessageVersion, GeodeticPosition};
use tokio::process::Command;
use uuid::Uuid;

mod common;
use common::number_after;

const TRUTH: GeodeticPosition = GeodeticPosition { latitude: 32.124, longitude: 45.478, depth: 60.0 };
const SIM_POSITION: &str = "32.124,45.478,60";

/// Buoys at the corners of a square of about 1 km around TRUTH.
const SURFACE: [(f64, f64, f64); 4] =
    [(32.1195, 45.4727, 0.0), (32.1195, 45.4833, 0.0), (32.1285, 45.4833, 0.0), (32.1285, 45.4727, 0.0)];

/// Run `receiver virtual` against an emulator with a beacon at each position.
async fn receive(beacons: &[(f64, f64, f64)], version: BeaconMessageVersion, arguments: &[&str]) -> Output {
    let mut server = IpcServer::new(Some(0));
    server.start().await.unwrap();
    let channel = server.get_communication_space().write().await.get_or_create_channel("test");
    // A beacon stops when it is dropped
    let mut running = Vec::new();
    for (&(latitude, longitude, depth), id) in beacons.iter().zip(1..) {
        let id = Uuid::from_u128(id);
        let mut config = BeaconConfig::new(id);
        config.transmission.message_version = version;
        config.transmission.interval_ms = 300;
        let position = GeodeticPosition { latitude, longitude, depth };
        let mut beacon = VirtualBeacon::new(id, config, position, channel.clone()).unwrap();
        beacon.start().await.unwrap();
        running.push(beacon);
    }
    let receiver = Command::new(env!("CARGO_BIN_EXE_receiver"))
        .args(["virtual", "--channel", "test", "--port", &server.port().to_string(), "--max-attempts", "4"])
        .args(arguments)
        .kill_on_drop(true)
        .output();
    tokio::time::timeout(Duration::from_secs(60), receiver).await.expect("the receiver did not finish").unwrap()
}

/// Every position printed, fix or track, must be right. Returns the fixes.
fn assert_positions_are_right(output: &Output) -> Vec<String> {
    let text = String::from_utf8(output.stdout.clone()).unwrap();
    assert_eq!(output.status.code(), Some(0), "{output:?}");
    for line in text.lines().filter(|line| line.contains("lat=")) {
        let position = GeodeticPosition {
            latitude: number_after(line, "lat="),
            longitude: number_after(line, "lon="),
            depth: TRUTH.depth,
        };
        let error = slant_range_m(&position, &TRUTH);
        // The signals are exact to a few microseconds, which is millimetres
        assert!(error < 2.0 && error <= number_after(line, "accuracy "), "{error} m off: {line}");
    }
    let fixes: Vec<String> = text.lines().filter(|line| line.contains("Fix: ")).map(str::to_string).collect();
    assert!(!fixes.is_empty(), "{output:?}");
    fixes
}

fn assert_depth_is_right(fix: &str) {
    let error = (number_after(fix, "depth=") - TRUTH.depth).abs();
    assert!(error < 3.0 && error <= number_after(fix, "horizontal, "), "{error} m off: {fix}");
}

/// The run must fail without printing any position.
fn assert_gives_no_position(output: &Output) -> String {
    assert_eq!(output.status.code(), Some(1), "{output:?}");
    assert!(!String::from_utf8_lossy(&output.stdout).contains("lat="), "{output:?}");
    String::from_utf8(output.stderr.clone()).unwrap()
}

#[tokio::test(flavor = "multi_thread")]
async fn surface_buoys_and_a_pressure_sensor_give_the_position() {
    let arguments = ["--sim-position", SIM_POSITION, "--depth", "60.3", "--sound-speed", "1500"];
    let output = receive(&SURFACE, BeaconMessageVersion::V4, &arguments).await;
    for fix in assert_positions_are_right(&output) {
        assert_depth_is_right(&fix);
    }
}

/// The emulator uses 1500 m/s, which is sea water of 13 C.
#[tokio::test(flavor = "multi_thread")]
async fn water_temperature_replaces_the_sound_speed() {
    let arguments = ["--sim-position", SIM_POSITION, "--depth", "60.3", "--water-temp", "13", "--salinity", "35"];
    let output = receive(&SURFACE, BeaconMessageVersion::V4, &arguments).await;
    assert_positions_are_right(&output);
    assert!(String::from_utf8_lossy(&output.stdout).contains("Sound speed from temperature and salinity: 1500"), "{output:?}");
}

#[tokio::test(flavor = "multi_thread")]
async fn surface_buoys_alone_do_not_give_a_depth() {
    let output = receive(&SURFACE, BeaconMessageVersion::V4, &["--sim-position", SIM_POSITION]).await;
    for fix in assert_positions_are_right(&output) {
        assert!(fix.contains("depth=not determined"), "{fix}");
        assert!(fix.contains("if one anchor is faulty: "), "{fix}");
    }
    assert!(String::from_utf8_lossy(&output.stderr).contains("use a depth sensor"), "{output:?}");
    let text = String::from_utf8_lossy(&output.stdout);
    let tracks: Vec<&str> = text.lines().filter(|line| line.contains("Track: ")).collect();
    assert!(!tracks.is_empty(), "{text}");
    assert!(tracks.iter().all(|track| track.contains("depth=not determined") && !track.contains("down")), "{text}");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_submerged_beacon_determines_the_depth() {
    let mut beacons = SURFACE.to_vec();
    beacons.push((32.1244, 45.4786, 150.0));
    let output = receive(&beacons, BeaconMessageVersion::V4, &["--sim-position", SIM_POSITION]).await;
    // Beacons that are still unheard at the first attempts may be missing there
    assert_depth_is_right(assert_positions_are_right(&output).last().unwrap());
}

#[tokio::test(flavor = "multi_thread")]
async fn v2_beacons_are_refused() {
    let output = receive(&SURFACE, BeaconMessageVersion::V2, &["--sim-position", SIM_POSITION, "--depth", "60"]).await;
    let stderr = assert_gives_no_position(&output);
    assert!(stderr.contains("timestamp resolution of message format V2"), "{stderr}");
    assert!(stderr.contains("use V4"), "{stderr}");
}

/// Regression: the time of reading from the TCP connection counted as the arrival of
/// the sound. Beacons 5 m apart then gave a position with a stated accuracy of 2.5 m.
#[tokio::test(flavor = "multi_thread")]
async fn no_position_without_modelled_travel_times() {
    let close = [(32.0, 45.0, 0.0), (32.000045, 45.0, 0.0), (32.000045, 45.000053, 0.0), (32.0, 45.000053, 0.0)];
    for beacons in [SURFACE, close] {
        let output = receive(&beacons, BeaconMessageVersion::V4, &["--depth", "0"]).await;
        let stderr = assert_gives_no_position(&output);
        assert!(stderr.contains("Error: Configuration error: sim_position"), "{stderr}");
    }
}
