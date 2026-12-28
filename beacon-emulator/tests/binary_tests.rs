//! System tests that run the real `beacon-emulator` binary.

use shared_positioning::geodesy::slant_range_m;
use shared_positioning::{
    encode_frame, BeaconMessageVersion, FrameDecoder, GeodeticPosition, IpcMessage, MessageParser,
    RawMessage,
};
use beacon_emulator::emulator::EmulatorState;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::TcpStream;
use std::path::Path;
use std::process::{Child, Command, Output, Stdio};
use std::time::Duration;
use tempfile::TempDir;

/// The binary with its state file and daemon socket inside `dir`
fn emulator(dir: &Path) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_beacon-emulator"));
    command.current_dir(dir).env("TMPDIR", dir).env_remove("RUST_LOG");
    command
}

fn run(dir: &Path, arguments: &[&str]) -> Output {
    let output = emulator(dir).args(arguments).output().unwrap();
    assert!(output.status.success(), "{arguments:?} failed: {output:?}");
    output
}

fn state(path: &Path) -> EmulatorState {
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn default_state(dir: &Path) -> EmulatorState {
    state(&dir.join("data/emulator_state.json"))
}

struct Daemon {
    process: Child,
    ipc_port: u16,
}

impl Daemon {
    /// Start a daemon on a free port and wait until it reports the port
    fn start(dir: &Path, options: &[&str]) -> Self {
        let mut process = emulator(dir)
            .args(["--ipc-port", "0", "daemon", "--background"])
            .args(options)
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let mut lines = BufReader::new(process.stdout.take().unwrap()).lines();
        let ipc_port = lines
            .by_ref()
            .find_map(|line| line.unwrap().strip_prefix("IPC server started on port ")?.parse().ok())
            .expect("the daemon did not report its port");
        // Keep reading, or the daemon blocks once the pipe is full
        std::thread::spawn(move || lines.for_each(drop));
        Self { process, ipc_port }
    }
}

impl Drop for Daemon {
    fn drop(&mut self) {
        let _ = self.process.kill();
        let _ = self.process.wait();
    }
}

#[test]
fn create_uses_v4_unless_told_otherwise() {
    let dir = TempDir::new().unwrap();
    let create = ["create", "--lat", "45", "--lon", "10"];
    for (option, expected) in [
        (None, BeaconMessageVersion::V4),
        (Some("v1"), BeaconMessageVersion::V1),
        (Some("v2"), BeaconMessageVersion::V2),
        (Some("v3"), BeaconMessageVersion::V3),
        (Some("v4"), BeaconMessageVersion::V4),
    ] {
        let mut arguments = create.to_vec();
        if let Some(version) = option {
            arguments.extend(["--version", version]);
        }
        run(dir.path(), &arguments);
        let state = default_state(dir.path());
        assert_eq!(state.beacons.len(), 1);
        assert_eq!(state.beacons[0].config.transmission.message_version, expected);
        run(dir.path(), &["clear", "--confirm"]);
    }
}

#[test]
fn scenario_and_movement_options_are_stored() {
    let dir = TempDir::new().unwrap();
    run(dir.path(), &["scenario", "triangle", "--count", "3", "--interval", "700"]);
    let state = default_state(dir.path());
    assert_eq!(state.beacons.len(), 3);
    for beacon in &state.beacons {
        assert_eq!(beacon.config.transmission.interval_ms, 700);
        assert_eq!(beacon.config.transmission.message_version, BeaconMessageVersion::V4);
    }

    run(dir.path(), &["clear", "--confirm"]);
    run(dir.path(), &["create", "--lat", "45", "--lon", "10", "--movement", "linear:1.5:45"]);
    assert_eq!(default_state(dir.path()).beacons[0].movement_pattern.to_string(), "linear:1.5:45");
}

// Regression: beacons of the default state file were copied into the selected one.
#[test]
fn state_file_option_selects_a_separate_state() {
    let dir = TempDir::new().unwrap();
    run(dir.path(), &["create", "--lat", "45", "--lon", "10"]);
    run(dir.path(), &["--state-file", "other.json", "create", "--lat", "46", "--lon", "11"]);
    let other = state(&dir.path().join("other.json"));
    assert_eq!(other.beacons.len(), 1);
    assert_eq!(other.beacons[0].position.latitude, 46.0);
}

#[test]
fn batch_honours_continue_on_error() {
    let dir = TempDir::new().unwrap();
    std::fs::write(
        dir.path().join("batch.json"),
        r#"{"operations": [
            {"type": "stop_beacon", "id": "00000000-0000-0000-0000-000000000001"},
            {"type": "create_beacon", "position": [45.0, 10.0, 5.0], "interval": 900}
        ]}"#,
    )
    .unwrap();
    let batch = ["batch", "--file", "batch.json"];
    assert!(!emulator(dir.path()).args(batch).status().unwrap().success());
    assert!(!dir.path().join("data/emulator_state.json").exists(), "stopped at the first error");

    let status = emulator(dir.path()).args(batch).arg("--continue-on-error").status().unwrap();
    assert!(!status.success(), "a failed operation is still reported");
    assert_eq!(default_state(dir.path()).beacons[0].config.transmission.interval_ms, 900);
}

#[test]
fn impossible_sound_speed_is_refused() {
    let dir = TempDir::new().unwrap();
    for speed in ["1399", "1601", "NaN", "fast"] {
        let output = emulator(dir.path()).args(["daemon", "--sound-speed", speed]).output().unwrap();
        assert_eq!(output.status.code(), Some(2), "{speed}");
        assert!(String::from_utf8_lossy(&output.stderr).to_lowercase().contains("sound speed"));
    }
}

#[test]
fn daemon_models_travel_time_and_obeys_the_client_options() {
    let dir = TempDir::new().unwrap();
    let daemon = Daemon::start(dir.path(), &["--sound-speed", "1480"]);

    // Subscribe before the beacon exists: its first message is sent at once
    let receiver_position = GeodeticPosition { latitude: 45.001, longitude: 10.001, depth: 40.0 };
    let mut stream = TcpStream::connect(("127.0.0.1", daemon.ipc_port)).unwrap();
    stream.set_read_timeout(Some(Duration::from_secs(20))).unwrap();
    let subscribe = IpcMessage::Subscribe {
        channel_name: "default".to_string(),
        receiver_id: 1,
        receiver_position: Some(receiver_position),
    };
    stream.write_all(&encode_frame(&subscribe).unwrap()).unwrap();
    let mut decoder = FrameDecoder::new();
    let mut receive = || loop {
        if let Some(message) = decoder.next_message().unwrap() {
            return message;
        }
        let mut buffer = [0u8; 1024];
        let count = stream.read(&mut buffer).unwrap();
        assert_ne!(count, 0, "the daemon closed the connection");
        decoder.push(&buffer[..count]);
    };
    assert!(matches!(receive(), IpcMessage::Ack));

    // The daemon may still be opening its command socket
    let socket = dir.path().join("beacon-emulator.sock");
    let start = std::time::Instant::now();
    while !socket.exists() {
        assert!(start.elapsed() < Duration::from_secs(20), "no command socket");
        std::thread::yield_now();
    }
    run(dir.path(), &["create", "--lat", "45", "--lon", "10", "--depth", "2", "--interval", "250", "--start"]);

    let IpcMessage::PropagatedMessage { message, arrival_time_us } = receive() else {
        panic!("expected a PropagatedMessage");
    };
    let parsed = MessageParser::new()
        .parse_message(&RawMessage {
            data: message.message_data,
            received_at_us: arrival_time_us,
            transceiver_id: 0,
            signal_strength: None,
        })
        .unwrap();
    assert_eq!(parsed.message_version, 4);
    assert_eq!(parsed.beacon_uuid, Some(message.beacon_id));
    // V4 holds the exact time of transmission, and the position to about a centimeter (7 us)
    let travel_us = (slant_range_m(&parsed.position, &receiver_position) / 1480.0 * 1e6).round() as u64;
    let expected_us = parsed.timestamp_us + travel_us;
    assert!(arrival_time_us.abs_diff(expected_us) <= 20, "{arrival_time_us} instead of {expected_us}");

    let list = run(dir.path(), &["--quiet", "list", "--format", "json"]);
    let beacons: serde_json::Value = serde_json::from_slice(&list.stdout).unwrap();
    assert_eq!(beacons[0]["config"]["transmission"]["interval_ms"], 250);

    // The daemon has the history, so an export holds the transmitted messages
    run(dir.path(), &["export", "--output", dir.path().join("log.json").to_str().unwrap(), "--include-messages"]);
    let log = std::fs::read_to_string(dir.path().join("log.json")).unwrap();
    assert!(log.contains("MessageTransmitted"));
}
