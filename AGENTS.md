# AGENTS.md

Guidance for coding agents working in this repository. This is the single source
of truth; `CLAUDE.md` imports it. Edit shared guidance here, not there.

## Project

Underwater positioning system in Rust. Surface beacons broadcast their position
and a timestamp; a submerged receiver computes its own position by trilateration
from signal travel time. **Divers may depend on the output for their safety**: an
explicit error is always better than a plausible but wrong position.

| Crate | Role |
|---|---|
| `shared-positioning` | Library used by all others: message formats, coordinates, config, errors, GPS/power/comms/transceiver traits and their mocks |
| `beacon` | Beacon controller, fleet deployment and CLI (lib + bin) |
| `receiver` | Trilateration, filtering, degradation handling, virtual transceiver (**bin only**, no lib target) |
| `beacon-emulator` | Virtual beacons, scenarios and an IPC server for hardware-free testing (lib + bin) |

`beacon-emulator` and `receiver` talk over TCP on `127.0.0.1:8765`, exchanging the
`IpcMessage` type from `shared-positioning/src/virtual_communication.rs`.

Requirements and designs are in `.kiro/specs/*/`, user documentation in `docs/`.

## Commands

Run from the repository root. Prefer `-p <crate>` while iterating.

```bash
cargo check -p <crate> --all-targets           # includes tests, benches, examples
cargo test -p <crate>                          # one crate
cargo test -p <crate> <name_substring>         # one test
cargo test --workspace --no-fail-fast          # everything
cargo clippy -p <crate> --all-targets
cargo run -p receiver -- json receiver/anchors.json 1723111199990
cargo run -p beacon-emulator -- daemon --auto-start
```

Coverage (once: `rustup component add llvm-tools && cargo install cargo-llvm-cov --locked`):

```bash
cargo llvm-cov -p <crate> --summary-only       # per-file table
cargo llvm-cov --workspace --lib --bins --tests --fail-under-lines 85 --fail-under-functions 90
```

Do not use `run_tests.sh` as a gate: its repeated `cd` calls break after the first step.

## Testing policy

Targets, workspace-wide:

- **Line coverage above 85%**
- **Function/method coverage above 90%**

The existing code is below both (see Known issues). Until it catches up, new and
changed code must meet the targets, and no change may lower a crate's coverage.

Use all three kinds of test. Each finds faults the others miss:

| Kind | Use for | Where |
|---|---|---|
| Unit | Specific behaviour, boundaries, **every error variant** | `#[cfg(test)] mod tests` in the source file |
| Property-based (`proptest`) | Invariants over the whole input domain | Beside the unit tests, or `<crate>/tests/` |
| System | Behaviour across crates or through a real binary: CLI exit codes and output, emulator → IPC → receiver, failure and recovery | `<crate>/tests/` |

Properties worth having:

- build → parse returns the original message for V1, V2 and V3, within each format's precision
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

- Depth is in metres, positive **down**. Latitude and longitude are in degrees. Timestamps are Unix milliseconds unless a name says otherwise. The local frame is East-North-Down.
- 1 ms of timing error is about 1.5 m of range error (sound travels at ~1500 m/s in water). Treat any loss of time precision as a correctness bug.
- Wire messages are little-endian, end in a CRC-16, and have fixed lengths: V1 36 bytes, V2 23, V3 50. Never change an existing layout; add a version.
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

- **`beacon` binary does not compile**: `create_beacon_controller` in `beacon/src/main.rs` omits newer `GpsConfig` fields. The library compiles.
- **Test targets that do not compile**: all of `beacon`'s, and `beacon-emulator`'s `cli_workflow_tests`. Benches in `beacon` and `shared-positioning` do not compile either. As a result `cargo test --workspace` and the workspace coverage command fail at build.
- **`performance::tests::test_memory_tracker` hangs**: a real deadlock. `MemoryTracker::track_*` and `untrack_*` in `beacon-emulator/src/performance.rs` hold a write lock while `update_total_usage` reads the same lock. `emulator.rs` calls them too. Until fixed, pass `-- --skip test_memory_tracker`.
- **Failing in `beacon-emulator`**: `test_beacon_config_update`, `test_mock_utils`, `test_triangle_scenario_creation`, `test_beacon_config_file_integration`, `test_emulator_config_integration`. `test_beacon_message_transmission` is timing-dependent and fails under load.
- **Failing in `receiver`**: 8 `virtual_transceiver` tests need an emulator on port 8765. Two still fail with one: `..._connection` does not await `disconnect()`, and `..._reset` uses `block_in_place`, which panics on the single-threaded test runtime.
- **Coverage**: 48.9% lines, 52.0% functions, excluding `beacon`, which cannot be measured yet. `proptest` is a dev-dependency of every crate except `receiver`, but no property tests exist.
- **`receiver/src/coordinate_system.rs` and `receiver/src/error_handling.rs` are dead code**, not declared as modules. Edit the `shared-positioning` versions.
- **`VirtualMessage.timestamp` is serialised in whole seconds**, too coarse for ranging. Use the millisecond timestamp inside `message_data`.

## Before you finish

1. `cargo check -p <crate> --all-targets` adds no errors or warnings, for each crate you changed. After changing `shared-positioning`, check the whole workspace.
2. Tests pass apart from the known issues above.
3. Coverage of the code you changed meets the targets.
4. `docs/` matches any change to a CLI, config field or message format.
5. Report what you ran and what failed or was skipped.
