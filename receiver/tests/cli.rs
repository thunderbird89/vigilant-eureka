//! Runs the real binary and checks its output and exit code.

use std::io::Write;
use std::process::{Command, Output};

use shared_positioning::geodesy::slant_range_m;
use shared_positioning::GeodeticPosition;

mod common;
use common::number_after;

const RECEIVER_TIME_MS: u64 = 1723111199990;
const TRUTH: GeodeticPosition = GeodeticPosition { latitude: 32.124, longitude: 45.478, depth: 60.0 };

fn run(arguments: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_receiver")).args(arguments).output().unwrap()
}

/// Run the `json` command on anchors that a receiver at TRUTH hears.
fn run_json(anchors: &[(f64, f64, f64)]) -> Output {
    run_json_with_late_signal(anchors, 0)
}

/// Likewise, but the signal of the first anchor arrives `late_ms` late.
fn run_json_with_late_signal(anchors: &[(f64, f64, f64)], late_ms: u64) -> Output {
    run_text(&anchors_json(anchors, late_ms))
}

fn anchors_json(anchors: &[(f64, f64, f64)], late_ms: u64) -> String {
    let anchors: Vec<_> = anchors
        .iter()
        .enumerate()
        .map(|(i, &(latitude, longitude, depth))| {
            let travel_ms = slant_range_m(&GeodeticPosition { latitude, longitude, depth }, &TRUTH) / 1.5;
            let late_ms = if i == 0 { late_ms } else { 0 };
            serde_json::json!({
                "id": i.to_string(),
                "timestamp": RECEIVER_TIME_MS - travel_ms.round() as u64 - late_ms,
                "position": { "lat": latitude, "long": longitude, "depth": depth },
            })
        })
        .collect();
    serde_json::json!({ "anchors": anchors }).to_string()
}

fn run_text(json: &str) -> Output {
    run_text_with(json, &[])
}

fn run_text_with(json: &str, options: &[&str]) -> Output {
    let mut file = tempfile::NamedTempFile::new().unwrap();
    file.write_all(json.as_bytes()).unwrap();
    run(&[&["json", file.path().to_str().unwrap(), &RECEIVER_TIME_MS.to_string()], options].concat())
}

fn stdout(output: &Output) -> String {
    assert!(output.status.success(), "{output:?}");
    String::from_utf8(output.stdout.clone()).unwrap()
}

/// The command must fail, print no position and explain itself.
fn assert_fails(output: &Output, message: &str) {
    assert_eq!(output.status.code(), Some(1), "{output:?}");
    assert!(!String::from_utf8_lossy(&output.stdout).contains("lat="), "{output:?}");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(stderr.contains(message), "'{message}' missing in {stderr}");
}

fn assert_finds_the_truth(text: &str) {
    let position = GeodeticPosition {
        latitude: number_after(text, "lat="),
        longitude: number_after(text, "lon="),
        depth: TRUTH.depth,
    };
    let accuracy = number_after(text, "horizontal ");
    // Seven decimals are 1 cm
    assert!(slant_range_m(&position, &TRUTH) <= accuracy + 0.02, "{text}");
    assert!(accuracy < 10.0, "{text}");
}

#[test]
fn json_finds_the_documented_position_of_the_sample() {
    let sample = concat!(env!("CARGO_MANIFEST_DIR"), "/anchors.json");
    let time = RECEIVER_TIME_MS.to_string();
    let text = stdout(&run(&["json", sample, &time]));
    assert_finds_the_truth(&text);
    let error = (number_after(&text, "Depth: ") - TRUTH.depth).abs();
    assert!(error <= number_after(&text, "vertical "), "{text}");

    // A pressure sensor and a measured sound speed make it better
    let better = stdout(&run(&["json", sample, &time, "--depth", "60.2", "--depth-sigma", "0.3", "--sound-speed", "1500"]));
    assert_finds_the_truth(&better);
    assert!((number_after(&better, "Depth: ") - TRUTH.depth).abs() < 1.0, "{better}");
    assert!(number_after(&better, "vertical ") < number_after(&text, "vertical "), "{better}");
}

#[test]
fn json_takes_temperature_and_salinity() {
    let sample = concat!(env!("CARGO_MANIFEST_DIR"), "/anchors.json");
    let time = RECEIVER_TIME_MS.to_string();
    let run_at = |temperature| {
        run(&["json", sample, &time, "--depth", "60.2", "--water-temp", temperature, "--salinity", "35"])
    };
    // The sample was made with 1500 m/s, which is sea water of 13 C
    let text = stdout(&run_at("13"));
    assert!((number_after(&text, "salinity: ") - 1500.0).abs() < 1.0, "{text}");
    assert_finds_the_truth(&text);
    assert_fails(&run_at("68"), "water_temp");
    assert_fails(&run_at("-2"), "water_temp");
}

/// The surface can be 7 C warmer than the mean of layered water. The default error
/// allows for it; with a smaller one, the solver suspects the depth sensor.
#[test]
fn surface_temperature_of_layered_water_does_no_harm() {
    let surface = [(32.1195, 45.4727, 0.0), (32.1195, 45.4833, 0.0), (32.1285, 45.4833, 0.0), (32.1285, 45.4727, 0.0)];
    let warm = ["--depth", "60.2", "--water-temp", "20", "--salinity", "35"];
    let text = stdout(&run_text_with(&anchors_json(&surface, 0), &warm));
    assert_finds_the_truth(&text);
    assert!((number_after(&text, "Depth: ") - TRUTH.depth).abs() < 1.0, "{text}");
    assert!(!text.contains("Disagrees"), "{text}");

    let overconfident = [&warm[..], &["--water-temp-sigma", "1"]].concat();
    let output = run_text_with(&anchors_json(&surface, 0), &overconfident);
    assert!(!String::from_utf8_lossy(&output.stdout).contains("Depth: 6"), "{output:?}");
}

#[test]
fn json_does_not_invent_a_depth() {
    // Submerged anchors in a plane: 60 m and 140 m fit equally well
    let output =
        run_json(&[(32.1205, 45.4735, 100.0), (32.1210, 45.4830, 100.0), (32.1280, 45.4825, 100.0), (32.1275, 45.4730, 100.0)]);
    let text = stdout(&output);
    assert_finds_the_truth(&text);
    assert!(text.contains("Depth: not determined"), "{text}");
}

/// The sample layout and one more anchor. A signal 100 ms late is 150 m too long.
#[test]
fn json_excludes_a_faulty_anchor_only_if_enough_others_confirm_it() {
    let anchors = [
        (32.1205, 45.4735, 0.0),
        (32.1210, 45.4830, 5.0),
        (32.1280, 45.4825, 0.0),
        (32.1275, 45.4730, 5.0),
        (32.1243, 45.4786, 150.0),
        (32.1200, 45.4780, 80.0),
    ];
    let text = stdout(&run_json_with_late_signal(&anchors, 100));
    assert_finds_the_truth(&text);
    assert!(text.contains("Excluded anchors: 0"), "{text}");
    assert_fails(&run_json_with_late_signal(&anchors[..5], 100), "inconsistent");
}

#[test]
fn json_states_the_effect_of_a_faulty_anchor() {
    let four = [(32.1205, 45.4735, 0.0), (32.1210, 45.4830, 5.0), (32.1280, 45.4825, 0.0), (32.1275, 45.4730, 5.0)];
    let label = "if one anchor is faulty: ";
    let text = stdout(&run_json(&four));
    assert!(number_after(&text, label) > number_after(&text, "horizontal "), "{text}");
    // Three anchors cannot check each other
    let text = stdout(&run_json(&four[..3]));
    assert!(text.contains(&format!("{label}cannot be determined")), "{text}");
}

#[test]
fn json_refuses_collinear_anchors() {
    let output =
        run_json(&[(32.1200, 45.4700, 0.0), (32.1220, 45.4720, 0.0), (32.1240, 45.4740, 0.0), (32.1260, 45.4760, 0.0)]);
    assert_fails(&output, "Collinear");
}

#[test]
fn json_refuses_too_few_anchors() {
    let output = run_json(&[(32.1205, 45.4735, 0.0), (32.1210, 45.4830, 0.0)]);
    assert_fails(&output, "2 available, 3 required");
}

/// The sample data shipped before: anchors 44 m apart, both 6 m away.
#[test]
fn json_refuses_impossible_ranges() {
    let anchors = [(32.12345, 45.47675, 4), (32.12365, 45.47695, 2), (32.12365, 45.47655, 2), (32.12385, 45.47675, 4)]
        .map(|(lat, long, travel_ms)| {
            serde_json::json!({
                "id": lat.to_string() + &long.to_string(),
                "timestamp": RECEIVER_TIME_MS - travel_ms,
                "position": { "lat": lat, "long": long, "depth": 0.0 },
            })
        });
    let output = run_text(&serde_json::json!({ "anchors": anchors }).to_string());
    assert_fails(&output, "inconsistent");
}

#[test]
fn json_reports_unusable_files_and_settings() {
    assert_fails(&run(&["json", "/nonexistent/anchors.json", "1"]), "cannot read /nonexistent/anchors.json");
    assert_fails(&run_text("{ \"anchors\": [ {"), "cannot parse");
    assert_fails(&run_text("{ \"anchors\": [ { \"id\": \"1\" } ] }"), "timestamp");
    let sample = concat!(env!("CARGO_MANIFEST_DIR"), "/anchors.json");
    let time = RECEIVER_TIME_MS.to_string();
    assert_fails(&run(&["json", sample, &time, "--sound-speed", "340"]), "sound_speed_mps");
    assert_fails(&run(&["json", sample, &time, "--depth", "-3"]), "depth_m");
    assert_fails(&run(&["json", sample, &time, "--max-speed", "NaN"]), "max_receiver_speed_mps");
}

#[test]
fn virtual_fails_without_an_emulator() {
    // Nobody listens on a port that was just released
    let listener = std::net::TcpListener::bind(("127.0.0.1", 0)).unwrap();
    let port = listener.local_addr().unwrap().port().to_string();
    drop(listener);
    assert_fails(&run(&["virtual", "--port", &port, "--sim-position", "32.124,45.478,60"]), "Connection failed");
}

#[test]
fn demos_run() {
    for demo in ["embedded-demo", "performance-demo", "error-handling-demo", "virtual-receiver-demo"] {
        let text = stdout(&run(&[demo]));
        assert!(text.contains("lat=32.12"), "{demo}: {text}");
    }
    for demo in ["message-parsing-demo", "transceiver-demo"] {
        let text = stdout(&run(&[demo]));
        assert!(text.contains("DEMO"), "{demo}: {text}");
    }
    assert!(stdout(&run(&[])).contains("--help"));
}
