# Virtual Receiver Integration

The receiver can connect to the beacon emulator instead of an acoustic modem. The emulator then
delivers the messages of virtual beacons as if they had travelled through water, so the whole path
from beacon to position can be tested without hardware.

## Quick start

Run from the repository root. The four beacons are buoys at the corners of a square of about 1 km.

```bash
# 1. Create the beacons. They start transmitting when the daemon runs.
for p in "32.1195 45.4727" "32.1195 45.4833" "32.1285 45.4833" "32.1285 45.4727"; do
    set -- $p
    cargo run -p beacon-emulator -- create --lat $1 --lon $2 --interval 1000 --start
done

# 2. Transmit. Keep this running.
cargo run -p beacon-emulator -- daemon --auto-start

# 3. In another terminal: a receiver at 60 m depth with a pressure sensor
cargo run -p receiver -- virtual --sim-position 32.124,45.478,60 \
    --depth 60.3 --sound-speed 1500 --max-attempts 4
```

Output of step 3:

```
Track: lat=32.1240000, lon=45.4780000, depth=60.30 m, accuracy 2.3 m horizontal, 1.0 m vertical, speed 0.00 m/s (east 0.00, north 0.00, down 0.00), new track
Error against --sim-position: horizontal 0.00 m, depth +0.30 m
[2] Fix: lat=32.1240000, lon=45.4780000, depth=60.30 m, accuracy 2.3 m horizontal, 1.0 m vertical, 4 anchors, if one anchor is faulty: 3.5 m
```

`Fix` is computed from the latest signal of each beacon. `Track` is the smoothed position. The
accuracy is a 95 % bound for the case that no beacon is faulty. The last value of `Fix` is the
horizontal bound that also holds if one of them is. Both grow with the age of the signals, so they can
differ by some 0.1 m between runs. The first attempts can fail until enough beacons were heard.

`cargo run -p receiver -- virtual-receiver-demo` shows the same without an emulator.

## `--sim-position` is required for a position

The position follows from the travel time of the signals. The emulator can only model it if it
knows where the receiver is, which is what `--sim-position LAT,LON,DEPTH` states. The receiver uses
the value for nothing else than this request and the `Error against --sim-position` line.

Without it, the emulator sends the messages without an arrival time. The time at which they are read
says nothing about the way of the sound, so the receiver does not start. It prints
`Configuration error: sim_position` and exits with code 1.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--channel <NAME>` | `default` | Virtual channel, must equal the `--channel` of the emulator |
| `--id <ID>` | 1 | Receiver ID |
| `--sim-position <LAT,LON,DEPTH>` | none, required | True position of the simulated receiver |
| `--update-interval <S>` | 1 | Seconds between position computations |
| `--max-attempts <N>` | 100 | Number of computations, successful or not |
| `--max-age <S>` | 7 | Ignore beacons last heard longer ago. Must exceed the transmission interval of the beacons (5 s by default in the emulator). A high value costs accuracy, see `--max-speed` |
| `--host`, `--port` | 127.0.0.1, 8765 | Address of the emulator |

The measurement options `--depth`, `--depth-sigma`, `--water-temp`, `--water-temp-sigma`, `--salinity`, `--sound-speed`, `--sound-speed-sigma`,
`--anchor-sigma`, `--clock-sigma-ms` and `--max-speed` are shared with the `json` command, see
[Receiver Configuration](configuration/receiver-configuration.md#measurement-options). Read
[what the accuracy depends on](configuration/receiver-configuration.md#what-the-accuracy-depends-on)
too.

The exit code is 0 if at least one position was found and 1 if there was none or the connection was
lost.

## IPC protocol

Emulator and receiver talk over TCP. The types and the framing are in
`shared-positioning/src/virtual_communication.rs`; use `encode_frame` and `FrameDecoder` rather than
writing your own.

**Framing.** In both directions, each message is a `u32` little-endian length followed by that many
bytes of a bincode-encoded `IpcMessage`. A frame may be at most 1 MiB long. After a framing error the
stream position is lost, so the connection must be closed.

**Messages.**

| Message | Direction | Meaning |
|---|---|---|
| `Subscribe { channel_name, receiver_id, receiver_position }` | to the emulator | Listen to a channel. Answered with `Ack`, or with `Error` if the position is impossible |
| `VirtualMessage` | from the emulator | Beacon message without travel time, sent if `receiver_position` is `None`. The receiver refuses to range on it and closes the connection |
| `PropagatedMessage { message, arrival_time_us }` | from the emulator | Beacon message, sent if `receiver_position` is given |
| `Unsubscribe`, `Heartbeat`, `ListChannels` | to the emulator | |
| `Ack`, `Error`, `ChannelList` | from the emulator | |

`arrival_time_us` is the transmission time plus the straight-line distance divided by the sound
speed, in Unix microseconds. The emulator delivers the message at that time, so signals of near
beacons overtake those of far ones. The sound speed is 1500 m/s unless the daemon was started with
`--sound-speed`.

`VirtualMessage.timestamp` is the transmission time and is serialised in Unix **microseconds** (it
used to be whole seconds). `message_data` holds the same bytes a real beacon transmits, see
[message formats](integration/receiver-integration.md#message-format-compatibility).

These changes are not compatible with older builds: use emulator and receiver of the same version.

## Tests

```bash
cargo test -p receiver --test emulator_end_to_end   # emulator, IPC and the real receiver binary
cargo test -p beacon-emulator --test binary_tests   # the real emulator binary
```

Both start what they need on a free port.

## Troubleshooting

| Message | Cause |
|---|---|
| `Connection failed` | The daemon is not running, or listens on another port |
| `Insufficient anchors: 0 available` | Different channel names, or the daemon has no running beacons |
| `Insufficient anchors: 2 available, 3 required` | Not enough beacons, or `--max-age` is shorter than the transmission interval |
| `Configuration error: sim_position` | `--sim-position` is missing |
| `Anchor ranges are inconsistent` | A `--sound-speed` that differs from the one of the daemon, a wrong clock, or a faulty beacon. With four or five beacons, a faulty one usually leads to no position. It is excluded only if at least five others remain |
| `Position too uncertain to report` | Usually `--depth` and `--sound-speed` are missing and the receiver is not near the centre of the beacons: pass `--depth` first of all, then `--water-temp` and `--salinity`. Otherwise the signals are old (transmit more often), or the beacons do not surround the receiver |
| `Ambiguous position` | Two separate places fit the ranges: pass `--depth` and `--sound-speed`, or add a beacon |
| `Not cross-checked: a faulty anchor would go unnoticed` | Without one of the beacons the others give no position, as always with three: add a beacon |
| `Weak cross-check: with one faulty anchor ...` | One faulty beacon could shift the position or depth by the stated distance: add a beacon, or pass `--depth` and `--sound-speed` |
| `Depth is from the sensor alone: a faulty sensor would go unnoticed` | Normal over surface buoys, whose ranges hardly determine the depth. Compare the sensor with another one, or add a deep beacon |
| `Disagrees with the other measurements, accuracy reduced: ...` | One of the listed beacons, or the depth sensor, may be faulty. The stated accuracy allows for it. Check them, also `--depth` and `--sound-speed` |
| `Depth is not determined because of the disagreement` | Follows from the warning above: without one of these measurements, the depth could be more than 10 m off |
| `Ignored faulty anchor` | The ranges of all others agree without this beacon. Check it |
| `Reduced horizontal accuracy` | The stated accuracy is worse than 5 m, often because the signals are old, `--depth` is missing or the measurements disagree |
| `timestamp resolution of message format V2` | V2 cannot be used for ranging; create the beacons with V4 |
| `Degenerate geometry` | The beacons are (almost) on a line |
| `Depth: not determined` | Expected with surface beacons only; add `--depth` |
