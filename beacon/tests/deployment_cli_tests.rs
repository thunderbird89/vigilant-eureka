//! System tests that run the real `beacon` binary with the samples of DEPLOYMENT.md.

use std::path::Path;
use std::process::{Command, Output};

use shared_positioning::BeaconConfig;
use tempfile::TempDir;

fn beacon(dir: &Path, arguments: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_beacon")).current_dir(dir).args(arguments).output().unwrap()
}

/// Run a command that must succeed. Returns what it printed.
fn run(dir: &Path, arguments: &[&str]) -> String {
    let output = beacon(dir, arguments);
    assert!(output.status.success(), "{arguments:?} failed: {output:?}");
    String::from_utf8(output.stdout).unwrap()
}

/// Write the JSON sample under `heading` to a file
fn write_sample(heading: &str, path: &Path) {
    let section = include_str!("../DEPLOYMENT.md").split_once(heading).unwrap().1;
    let sample = section.split_once("```json").unwrap().1.split_once("```").unwrap().0;
    std::fs::write(path, sample).unwrap();
}

#[test]
fn documented_deployment_works() {
    let dir = TempDir::new().unwrap();
    let dir = dir.path();
    write_sample("### Site Configuration Format", &dir.join("site.json"));
    write_sample("### Configuration Template Format", &dir.join("template.json"));

    let generate = ["deploy", "generate-configs", "--count", "2", "--output", "deployment"];
    let samples = ["--site-config", "site.json", "--template", "template.json"];
    run(dir, &[&generate[..], &samples[..]].concat());
    let configs: Vec<_> = std::fs::read_dir(dir.join("deployment"))
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .filter(|path| path.extension().is_some_and(|extension| extension == "toml"))
        .collect();
    assert_eq!(configs.len(), 2);
    let mut ids = Vec::new();
    for path in &configs {
        run(dir, &["--config", path.to_str().unwrap(), "validate-config"]);
        let config: BeaconConfig = toml::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        ids.push(config.beacon_id.to_string());
    }

    // Regression: add-beacons panicked in debug builds
    let fleet = ["--fleet-id", "my_fleet"];
    run(dir, &["deploy", "fleet", "create", "--id", "my_fleet", "--name", "My Fleet"]);
    run(dir, &[&["deploy", "fleet", "add-site", "--site-config", "site.json"], &fleet[..]].concat());
    let manifest = "deployment/deployment_manifest.json";
    run(dir, &[&["deploy", "fleet", "add-beacons", "--deployment", manifest], &fleet[..]].concat());
    let summary = run(dir, &[&["deploy", "fleet", "summary"], &fleet[..]].concat());
    assert!(summary.contains("Total Beacons: 2") && summary.contains("Total Sites: 1"), "{summary}");

    let update = ["deploy", "update-configs", "--fleet-config", "fleet_data/my_fleet.json"];
    let report = run(dir, &[&update[..], &["--template", "template.json"]].concat());
    assert!(report.contains("Total Attempted: 2"), "{report}");
    for id in ids {
        assert!(report.contains(&id), "{id} missing in {report}");
    }
}

#[test]
fn an_incomplete_template_is_refused() {
    let dir = TempDir::new().unwrap();
    std::fs::write(dir.path().join("template.json"), r#"{"transmission_interval_ms": 7000}"#).unwrap();
    let output = beacon(dir.path(), &["deploy", "generate-configs", "--template", "template.json"]);
    assert_eq!(output.status.code(), Some(1));
    let error = String::from_utf8_lossy(&output.stderr);
    assert!(error.contains("missing field `message_version`"), "{error}");
    assert!(!dir.path().join("deployment").exists());
}
