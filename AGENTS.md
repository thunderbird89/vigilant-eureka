# AGENTS.md

Guidance for coding agents working in this repository. This is the single source
of truth; `CLAUDE.md` imports it. Edit shared guidance here, not there.

## Project

Underwater positioning system in Rust. Surface beacons broadcast their position
and the time of transmission; a submerged receiver computes its own position from
the travel time of the signals. Its clock must be synchronised with the beacons. **Divers may depend on the output for their safety**: an
explicit error is always better than a plausible but wrong position.

| Crate | Role |
|---|---|
| `shared-positioning` | Library used by all others: message formats, coordinates, config, errors, GPS/power/comms/transceiver traits and their mocks |
| `beacon` | Beacon controller, fleet deployment and CLI (lib + bin) |
| `receiver` | Position solver (`solver.rs`), live positioning (`live.rs`), tracking, degradation handling, virtual transceiver (**bin only**, no lib target) |
| `beacon-emulator` | Virtual beacons, scenarios and an IPC server for hardware-free testing (lib + bin) |

`beacon-emulator` and `receiver` talk over TCP on `127.0.0.1:8765`, exchanging
`IpcMessage` from `shared-positioning/src/virtual_communication.rs`. TCP does not keep
message boundaries: always use `encode_frame` and `FrameDecoder`.
Emulator commands reach the daemon that uses the same `--state-file`.

Every position comes from `solver::solve`. Do not add a second algorithm.

Requirements and designs are in `.kiro/specs/*/`, user documentation in `docs/`.

## Commands

Run from the repository root. Prefer `-p <crate>` while iterating.

```bash
cargo check -p <crate> --all-targets           # includes tests, benches, examples
cargo test -p <crate>                          # one crate
cargo test -p <crate> <name_substring>         # one test
cargo test --workspace --no-fail-fast          # everything
cargo clippy -p <crate> --all-targets
cargo run -p receiver -- json receiver/anchors.json 1723111199990 --depth 60.2 --sound-speed 1500
cargo run -p beacon-emulator -- daemon --auto-start
cargo run -p receiver -- virtual --sim-position 32.124,45.478,60   # needs the daemon with beacons
cargo run --release -p receiver -- accuracy-validation             # after changing the solver
```

Coverage (once: `rustup component add llvm-tools && cargo install cargo-llvm-cov --locked`):

```bash
cargo llvm-cov -p <crate> --summary-only       # per-file table
cargo llvm-cov --workspace --lib --bins --tests --fail-under-lines 85 --fail-under-functions 90
```

`docs/virtual-receiver-integration.md` has a complete emulator and receiver example.

Do not use `run_tests.sh` as a gate: its repeated `cd` calls break after the first step.

## Testing policy

Targets, workspace-wide:

- **Line coverage above 85%**
- **Function/method coverage above 90%**

The existing code is below both except in `receiver` (see Known issues). Until it catches up, new and
changed code must meet the targets, and no change may lower a crate's coverage.

Use all three kinds of test. Each finds faults the others miss:

| Kind | Use for | Where |
|---|---|---|
| Unit | Specific behaviour, boundaries, **every error variant** | `#[cfg(test)] mod tests` in the source file |
| Property-based (`proptest`) | Invariants over the whole input domain | Beside the unit tests, or `<crate>/tests/` |
| System | Behaviour across crates or through a real binary: CLI exit codes and output, emulator → IPC → receiver, failure and recovery | `<crate>/tests/` |

Properties worth having:

- build → parse returns the original message for V1 to V4, within each format's precision
- corrupting any byte of a message, or passing arbitrary bytes, yields `Err`, never a panic
- geodetic → local → geodetic returns the original position within a stated tolerance
- trilateration recovers a known position from synthetic timestamps, and rejects degenerate anchor geometry
- config serialises and deserialises to an equal value

Rules:

- Cover the happy path **and** the failure path. Assert on the specific error variant, not just `is_err()`.
- A bug fix starts with a test that fails without the fix.
- Compare floats with an explicit tolerance and justify it in physical units.
- Keep tests deterministic: seed RNGs, use `tempfile` for files, bind port 0 rather than a fixed port, and wait on a condition or paused Tokio time instead of `sleep`.
- Tests must not need a service that is already running; start it in the test.
- Commit `proptest-regressions/` files.
- Never reach a target by ignoring, deleting or weakening tests, by excluding files from coverage, or with tests that assert nothing.

## Conventions

- Depth is in metres, positive **down**. Latitude and longitude are in degrees. Timestamps say their unit in the name (`_us`, `_ms`); arrival and transmission times are Unix microseconds. The local frame is East-North-Down.
- 1 ms of timing error is about 1.5 m of range error (sound travels at ~1500 m/s in water). Treat any loss of time precision as a correctness bug.
- Wire messages are little-endian, end in a CRC-16, and have fixed lengths: V1 36 bytes, V2 23, V3 50, V4 50. V4 is the default: V3 with a microsecond timestamp. V2 has whole seconds and is unusable for ranging. Never change an existing layout; add a version.
- Take the transmission time directly before transmitting, and the arrival time when the signal arrives. Never derive a range from the time of processing.
- The broadcast depth is `hardware.transducer_depth_m`, never the GPS altitude.
- Tell beacons apart by `AnchorMessage::source_id()`, not by `anchor_id`, which can collide.
- Types used by more than one crate belong in `shared-positioning`. Do not redefine them locally; duplicated IPC types have already broken compatibility once.
- Return typed errors (`PositioningError`, `BeaconError`, `EmulatorError`). No `unwrap`, `expect` or `panic!` on runtime input outside tests.
- Do not hold a `tokio::sync` lock guard while awaiting a method that takes the same lock.
- When adding a field to a public config or status struct, update every initialiser, including tests and benches, and check with `--all-targets`.
- The code is not rustfmt-clean. Format only what you touch; do not run `cargo fmt --all` as part of another change.
- Commits follow `type(scope): summary`, e.g. `fix(beacon): ...`. Scopes in use: `app`, `beacon`, `emulator`, `receiver`.
- `Cargo.lock` is git-ignored, so dependency versions can differ between machines.
- The emulator writes state to `data/` in the current directory (git-ignored).

## Known issues

Measured 2026-12-28. Remove an entry when you fix it. Do not mistake these for
regressions from your change, and do not add to them.

- **Two faulty anchors at the same time can give a wrong position** without a warning. `solver.rs` checks for one fault only: with four buoys, one signal 30 ms late and another 30 ms early moved the position by 46 m at a stated accuracy of 2.2 m. See `docs/configuration/receiver-configuration.md`.
- **A beacon without GPS keeps broadcasting its last position**: `gps.max_fix_age_s` is not enforced, and `transmission_manager` sends queued positions without checking their age.
- **`transducer_depth_m` defaults to 0** and nothing warns if it was never set.
- **`emergency_beacon.rs`** sends DISTRESS and EMRG_ID messages in a format of its own with a JSON payload, which `MessageParser` cannot read, reports a missing position as 0, 0, 0, and blocks while it retries.
- **The demo recovery strategies in `shared-positioning/src/error_handling.rs`** suggest fewer anchors or stale data. The receiver does not act on them; do not wire them up.
- **`beacon-emulator`**: `status` and `list` always show 0 messages sent and the starting position. The daemon keeps running without IPC if the port is taken.
- **Older documentation describes commands and options that do not exist**, such as `beacon config update` and `beacon validate-config --strict`: `docs/api/cli-interface.md`, `docs/manuals/cli-tools.md`, `docs/deployment/quick-start.md` and `docs/troubleshooting/common-issues.md`. Trust `--help`.
- **Coverage**: 70.8% lines, 73.7% functions over the whole workspace (repeated runs differ by about 0.1), so `--fail-under` still fails. By crate in the same run: `receiver` 93.0 / 93.4, `shared-positioning` 68.0 / 63.7, `beacon-emulator` 65.2 / 74.2, `beacon` 58.8 / 61.2. With `-p` only the tests of that crate count, which gives the same within 0.2 except for `shared-positioning`: 55.7 / 51.9. Lowest: `beacon-emulator`'s `daemon_server.rs`, `monitor.rs` and `scenario_templates.rs`, `shared-positioning`'s `config.rs` and `receiver`'s `coordinate_system_demo.rs`, all 0%, `beacon-emulator`'s `main.rs`, 19%, and `beacon`'s `cli.rs`, 28%. The system tests stop the emulator daemon by killing it, so what runs in it is not counted.
- **Compiler warnings**: all crates have some, `shared-positioning` and `beacon` dozens, mostly unused imports and variables.

## Before you finish

1. `cargo check -p <crate> --all-targets` adds no errors or warnings, for each crate you changed. After changing `shared-positioning`, check the whole workspace.
2. Tests pass apart from the known issues above.
3. Coverage of the code you changed meets the targets.
4. `docs/` matches any change to a CLI, config field or message format.
5. Report what you ran and what failed or was skipped.
