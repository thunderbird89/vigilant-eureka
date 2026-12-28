# Receiver Configuration

The receiver takes its settings from the command line. The structures for embedded targets are
described [further below](#system-configuration).

## Commands

```bash
# One position from a file with anchor data, see "JSON anchor files"
cargo run -p receiver -- json receiver/anchors.json 1723111199990 --depth 60.2 --sound-speed 1500

# Positions from the beacon emulator, see docs/virtual-receiver-integration.md
cargo run -p receiver -- virtual --sim-position 32.124,45.478,60 --depth 60.2 --sound-speed 1500

# Check the solver against simulated errors
cargo run --release -p receiver -- accuracy-validation
```

Further commands are the demos `embedded-demo`, `performance-demo`, `message-parsing-demo`,
`transceiver-demo`, `error-handling-demo` and `virtual-receiver-demo`.

If there is no reliable position, `json` and `virtual` print the reason and exit with code 1. Wrong
command lines exit with code 2.

## Measurement options

| Option | Default | Meaning |
|---|---|---|
| `--depth <M>` | none | Current depth from the pressure sensor of the receiver |
| `--depth-sigma <M>` | 0.5 | Standard deviation of `--depth` |
| `--water-temp <C>` | none | Mean water temperature between the beacons and the receiver, 0 to 35 °C. Gives the sound speed; needs `--salinity` |
| `--water-temp-sigma <C>` | 5 | Standard deviation of `--water-temp`. The default allows for layered water |
| `--salinity <G/KG>` | none | 0 in fresh water, about 35 in the ocean, at most 45. Taken as known to 1 g/kg |
| `--sound-speed <M/S>` | 1500 | Sound speed if known from a probe, 1400 to 1600. Not together with `--water-temp` |
| `--sound-speed-sigma <M/S>` | 2 with `--sound-speed`, calculated with `--water-temp`, else 20 | Standard deviation of the sound speed. Replaces the calculated one |
| `--anchor-sigma <M>` | 1 | Standard deviation of the anchor positions |
| `--clock-sigma-ms <MS>` | 1 | Standard deviation of the offset between receiver and beacon clocks |
| `--max-speed <M/S>` | 1 | Highest speed of the receiver, currents included |

The stated accuracy is only as good as these values. Do not state smaller errors than you have.

`virtual` also has `--max-age <S>` (default 7): beacons last heard longer ago are ignored. See its
[options](../virtual-receiver-integration.md#options).

## What the accuracy depends on

- **The receiver clock must be synchronised with the beacons.** The range is the travel time times
  the sound speed, so 1 ms of clock error is 1.5 m of range error. All beacons must share
  one time base, such as GPS time. The receiver has no GPS under water and its clock drifts. Synchronise it before each dive and
  set `--clock-sigma-ms` to the drift to be expected by the end of it.
- **Use a pressure sensor (`--depth`). It matters more than the sound speed.** With surface
  buoys the depth is very sensitive to the sound speed: a wrong sound speed looks exactly like
  another depth. About 570 m from the buoys and 60 m deep, 10 m/s of error (0.7 %) shift the depth by
  more than 30 m. Unless a submerged beacon settles the depth, a receiver without a sensor
  reports `Depth: not determined` and prints the possible range.
- **The sound speed is optional, and best calculated from the water temperature.** It need not be
  measured. With a depth reading and at least four buoys, the ranges themselves show most of its error;
  a better value mainly helps where the buoys surround the receiver badly. `--water-temp` and
  `--salinity` give it by the formula of Medwin (1975), with an error that follows from
  `--water-temp-sigma`. 1 °C is worth 3 to 4 m/s at 5 to 15 °C, 1 g/kg about 1.3 m/s. The program does
  not fetch these values; pass them in:
  ```bash
  cargo run -p receiver -- json receiver/anchors.json 1723111199990 --depth 60.2 --water-temp 13 --salinity 35
  ```
  What counts is the **mean over the way of the sound**, and neither usual source gives that:
  - *Satellite data* are for the surface. In summer the water below is colder. With 24 °C in the
    upper 20 m and 14 °C below, the mean down to 60 m is 17 °C. The surface value is then 7 °C too
    high and the sound speed about 18 m/s.
  - *A thermometer on the receiver* gives the temperature at its own depth, usually the coldest of the way.

  With both, pass their mean, and half their difference as `--water-temp-sigma` (at least 1). With one
  of them, keep the default of 5, which allows for such a case. A profile from an ocean model or the
  log of an earlier dive is better than either. Do not state a smaller error than you have: with the
  24 °C above and `--water-temp-sigma 2`, the solver suspected the depth sensor and withheld the depth
  or the position. The values are read once at the start and do not change during a run.

  In the 1 km square below, with `--depth`, even the exact temperature improved the stated accuracy by
  0.4 m at most. It matters more for layouts that do not surround the receiver.
- **The depth reading counts as current, the signals may be older.** The receiver may have moved up or
  down since the signals arrived, so the older they are, the less the reading helps to place them. The
  reported depth is that of now.
- **Over surface buoys nothing checks the depth sensor.** With the first four anchors of
  `receiver/anchors.json`, which are near the surface, and the receiver at 60 m, `--depth 90` is
  accepted. The only sign is the warning `Depth is from the sensor alone: a faulty sensor would go
  unnoticed`, which appears whenever the ranges cannot confirm the depth to 10 m. The horizontal position is then hardly wrong, but the depth is. Together
  with the fifth anchor, at 150 m, the same reading is refused as inconsistent.
- **Without both options the receiver often refuses to give a position at all**, unless it is near the
  centre of the buoys. Anywhere else, an uncertain depth and sound speed also shift the horizontal
  position, and the stated accuracy covers all depths that fit. Four buoys at the corners of a 1 km
  square and a receiver at 60 m depth give, with times rounded to 1 ms:

  | Receiver, metres from a corner | Neither option | `--sound-speed 1500` | `--depth 60` |
  |---|---|---|---|
  | 500, 500 (centre) | 2.1 m | 2.0 m | 2.0 m |
  | 400, 300 | refused (14.7 m) | 3.9 m | 2.5 m |
  | 100, 100 | refused (40.7 m) | 6.4 m | 4.0 m |

  The refusal reads `Position too uncertain to report: 14.7 m horizontally (95%), limit 10.0 m, ...`
  or, if two separate places fit, `Ambiguous position: solutions ... m apart horizontally fit the
  ranges.` Pass `--depth` first of all, and the temperature or sound speed if that is not enough.
- **The stated accuracy assumes that no beacon is faulty.** A faulty one sends a wrong position or
  time, or its signal arrives late over a detour. The line `Horizontal accuracy if one anchor is
  faulty` states the radius that still holds if any **one** anchor is wrong by any amount. It comes with
  every position, but there is a warning only if it exceeds 10 m, so always read it. Take these
  warnings seriously:

  | Warning | Meaning |
  |---|---|
  | `Not cross-checked: a faulty anchor would go unnoticed` | Without one of the anchors, the others give no position. Always so with three |
  | `Weak cross-check: with one faulty anchor the position can be 32 m off` | The others give a position, but it allows an error above the limit of 10 m |
  | `Weak cross-check: with one faulty anchor the depth can be ... m off` | The same for the depth |
  | `Disagrees with the other measurements, accuracy reduced: 005, depth sensor` | The rest fits clearly better without one of the listed measurements, but not so much better that the position is refused. One of them may be faulty. The stated accuracy is widened to hold if one of them is |
  | `Depth is not determined because of the disagreement` | The depth is withheld, because without one of these measurements it could be more than 10 m off |

  A depth sensor does not replace an anchor: with three anchors and a sensor, one signal delayed by
  30 ms moved the position by 48 m at a stated accuracy of 3.8 m, with the first of these warnings.
- **Use at least four anchors, better six.** With four or five, a faulty anchor normally leads to **no
  position**: nothing is excluded, and the receiver prints `Anchor ranges are inconsistent`, with the
  suspects if there are any. A faulty anchor is excluded only if it can be identified without doubt and
  at least five others remain, so it takes six. The warning is then `Ignored faulty anchor`.

  Not every fault is refused. With the first four or all five anchors of `receiver/anchors.json`,
  `--depth 60.2` and `--sound-speed 1500`, one signal late by
  - 1 to 4 ms gave a position up to 3.7 m off, partly without a warning, at a stated accuracy of 2.2 m,
  - 5 or 6 ms gave a position up to 5.2 m off with the warning
    `Disagrees with the other measurements`, or none,
  - 7 ms or more gave no position.

  The position was always within the accuracy for one faulty anchor. In a weak layout even a large fault
  passes: with only anchors 001, 003, 004 and 005, and 004 late by 30 ms, the position was 48 m off at a
  stated accuracy of 3.8 m. The only sign was the warning `Weak cross-check`, with 106 m.
- **Two faulty anchors at the same time can give a wrong position without any warning.** With the first
  four anchors of `receiver/anchors.json` and `--depth 60 --sound-speed 1500`, 001 late by 30 ms and 003
  early by 30 ms moved the position by 46 m. The stated accuracy was 2.2 m, and 3.7 m if one anchor is
  faulty. Check the clocks of all beacons, because a common cause can affect several of them.
- **Motion adds to the stated accuracy**: `--max-speed` times the age of the oldest signal used. At
  the default 1 m/s, a signal 5 s old adds 5 m. Set `--max-speed` to the highest speed the receiver can
  reach with the current, because the position is otherwise further off than stated. If
  positions are refused for it, let the beacons transmit more often or lower `--max-age`; do not
  understate the speed. The `json` command assumes that all signals have just arrived.
- **The anchors must surround the receiver.** Anchors on a line are refused, because both sides of
  the line fit equally well.
- **The beacons must transmit V4** (or V1 or V3, which add up to 1 ms). V2 states the time in whole
  seconds, worth 1500 m, and is refused. See
  [message formats](../integration/receiver-integration.md#message-format-compatibility).
- **The depth of each beacon must be right**, see `transducer_depth_m` in
  [Beacon Configuration](beacon-configuration.md#hardware-configuration).

## Embedded structures

The structures below are demonstrated by `embedded-demo`. The solver does not read them.

## System Configuration

Controls global positioning system behavior and performance parameters.

### Basic System Configuration

```rust
pub struct EmbeddedSystemConfig {
    pub sound_speed_mm_per_ms: u16,     // Sound speed in mm/ms (space-optimized)
    pub max_anchor_age_ms: u32,         // Maximum age of anchor data
    pub min_anchors: u8,                // Minimum anchors required
    pub position_timeout_ms: u32,       // Position calculation timeout
    pub accuracy_threshold_mm: u16,     // Accuracy threshold in millimeters
}
```

### Default System Configuration

```rust
EmbeddedSystemConfig {
    sound_speed_mm_per_ms: 1500,        // 1500 m/s = 1.5 mm/ms
    max_anchor_age_ms: 5000,            // 5 seconds maximum age
    min_anchors: 3,                     // Minimum 3 anchors for positioning
    position_timeout_ms: 200,           // 200ms calculation timeout
    accuracy_threshold_mm: 2000,        // 2 meters accuracy threshold
}
```

### System Configuration Parameters

#### Sound Speed Configuration
- **Parameter**: `sound_speed_mm_per_ms`
- **Type**: `u16` (millimeters per millisecond)
- **Range**: 1400-1600 (equivalent to 1400-1600 m/s)
- **Default**: 1500 (1500 m/s)
- **Description**: Speed of sound in water, varies with temperature, salinity, and pressure

#### Anchor Age Limits
- **Parameter**: `max_anchor_age_ms`
- **Type**: `u32` (milliseconds)
- **Range**: 100-60000 (0.1 seconds to 1 minute)
- **Default**: 5000 (5 seconds)
- **Description**: Maximum age of anchor data before considered stale

#### Minimum Anchors
- **Parameter**: `min_anchors`
- **Type**: `u8`
- **Range**: 3-10
- **Default**: 3
- **Description**: Minimum number of anchors required for position calculation

#### Position Timeout
- **Parameter**: `position_timeout_ms`
- **Type**: `u32` (milliseconds)
- **Range**: 10-10000 (10ms to 10 seconds)
- **Default**: 200 (200ms)
- **Description**: Maximum time allowed for position calculation

#### Accuracy Threshold
- **Parameter**: `accuracy_threshold_mm`
- **Type**: `u16` (millimeters)
- **Range**: 100-1000000 (0.1m to 1000m)
- **Default**: 2000 (2 meters)
- **Description**: Required positioning accuracy threshold

## Anchor Configuration

Defines individual anchor positions and operational parameters.

### Embedded Anchor Configuration

```rust
pub struct EmbeddedAnchorConfig {
    pub id: u16,                        // Unique anchor identifier
    pub position: CompactAnchorMessage, // Anchor position data
    pub max_range_mm: u32,              // Maximum range in millimeters
    pub enabled: bool,                  // Whether anchor is enabled
}
```

### Anchor Configuration Parameters

#### Anchor Identification
- **Parameter**: `id`
- **Type**: `u16`
- **Range**: 1-65535
- **Description**: Unique identifier for the anchor

#### Position Data
- **Parameter**: `position`
- **Type**: `CompactAnchorMessage`
- **Fields**:
  - `anchor_id`: u16
  - `timestamp_ms`: u64 (transmission time, Unix milliseconds)
  - `lat_micro_deg`, `lon_micro_deg`: i32 (degrees * 1e6, WGS84)
  - `depth_mm`: i32 (millimeters, positive downward)
  - `quality`: u8
- **Validation**:
  - Latitude: -90.0 to 90.0 degrees
  - Longitude: -180.0 to 180.0 degrees
  - Depth: 0.0 to 11000.0 meters

#### Maximum Range
- **Parameter**: `max_range_mm`
- **Type**: `u32` (millimeters)
- **Range**: 1000-100000000 (1m to 100km)
- **Default**: 5000000 (5000m)
- **Description**: Maximum operational range for this anchor

#### Enable/Disable
- **Parameter**: `enabled`
- **Type**: `bool`
- **Default**: `true`
- **Description**: Whether this anchor is active for positioning

## Configuration Presets

### Standard Configuration

For typical underwater positioning applications:

```rust
// System configuration
EmbeddedSystemConfig {
    sound_speed_mm_per_ms: 1500,        // Standard seawater
    max_anchor_age_ms: 5000,            // 5 second freshness
    min_anchors: 3,                     // No cross-check possible
    position_timeout_ms: 200,           // Real-time response
    accuracy_threshold_mm: 2000,        // 2 meter accuracy
}

// Example anchor configuration
EmbeddedAnchorConfig {
    id: 1,
    position: CompactAnchorMessage::new(1, 0, 32.123, 45.476, 10.0, 255)?, // None if invalid
    max_range_mm: 5000000,              // 5km range
    enabled: true,
}
```

### High-Precision Configuration

For applications requiring high accuracy:

```rust
// System configuration
EmbeddedSystemConfig {
    sound_speed_mm_per_ms: 1500,        // Calibrated for conditions
    max_anchor_age_ms: 10000,           // Allow older data for precision
    min_anchors: 4,                     // 4+ anchors for 3D positioning
    position_timeout_ms: 500,           // Allow more calculation time
    accuracy_threshold_mm: 500,         // 0.5 meter accuracy
}

// Anchor configuration with extended range
EmbeddedAnchorConfig {
    id: 1,
    position: CompactAnchorMessage::new(1, 0, 32.123, 45.476, 10.0, 255)?, // None if invalid
    max_range_mm: 20000000,             // 20km range
    enabled: true,
}
```

### Embedded/Real-Time Configuration

For resource-constrained embedded systems:

```rust
// System configuration
EmbeddedSystemConfig {
    sound_speed_mm_per_ms: 1500,        // Fixed value
    max_anchor_age_ms: 3000,            // Shorter for real-time
    min_anchors: 3,                     // Minimum required
    position_timeout_ms: 100,           // Fast response required
    accuracy_threshold_mm: 5000,        // More lenient for speed
}

// Anchor configuration with limited range
EmbeddedAnchorConfig {
    id: 1,
    position: CompactAnchorMessage::new(1, 0, 32.123, 45.476, 10.0, 255)?, // None if invalid
    max_range_mm: 5000000,              // 5km range
    enabled: true,
}
```

## JSON anchor files

The `json` command computes one position from a file with the signals received and the time at which
they arrived, which is its second argument in Unix milliseconds. `receiver/anchors.json` is an
example with a known solution.

```json
{
  "anchors": [
    {
      "id": "001",
      "timestamp": 1723111199604,
      "position": { "lat": 32.1205, "long": 45.4735, "depth": 0.0 }
    },
    {
      "id": "002",
      "timestamp": 1723111199603,
      "position": { "lat": 32.121, "long": 45.483, "depth": 5.0 }
    }
  ]
}
```

At least three anchors are needed. Whole milliseconds limit the range to steps of 1.5 m.

### JSON Field Descriptions

- `id`: String identifier for the anchor, unique within the file
- `timestamp`: Time of transmission, Unix timestamp in milliseconds
- `position.lat`: Latitude in decimal degrees
- `position.long`: Longitude in decimal degrees (note: "long" not "lon")
- `position.depth`: Depth in meters (positive downward)

## Configuration Management

### Runtime Configuration

The receiver supports runtime configuration updates through the `RuntimeParameterManager`:

```rust
let mut param_manager = RuntimeParameterManager::new(config);

// Create backup before changes
param_manager.create_backup();

// Update sound speed
param_manager.update_sound_speed(1520.0)?;

// Rollback if needed
param_manager.rollback()?;
```

### Configuration Validation

All configurations are validated with specific rules:

```rust
// System configuration validation
if sound_speed_m_per_s < 1400.0 || sound_speed_m_per_s > 1600.0 {
    return Err("Sound speed outside valid range (1400-1600 m/s)");
}

// Anchor configuration validation
if position.latitude < -90.0 || position.latitude > 90.0 {
    return Err("Invalid latitude");
}
if position.depth < 0.0 || position.depth > 11000.0 {
    return Err("Invalid depth");
}
```

### Memory Optimization

The receiver uses memory-optimized structures for embedded systems:

- **Fixed-size arrays**: Replace dynamic vectors with fixed arrays
- **Compact data types**: Use `u16` for millimeter measurements instead of `f32`
- **Bit packing**: Efficient storage of boolean flags and small integers
- **Stack allocation**: Prefer stack over heap allocation where possible

## Configuration Examples

### Basic 3-Anchor Setup

```rust
// System configuration
let system_config = EmbeddedSystemConfig::new();

// Anchor configurations
let anchors = [
    EmbeddedAnchorConfig::new(1, 32.123, 45.476, 10.0, 5000.0),
    EmbeddedAnchorConfig::new(2, 32.124, 45.477, 12.0, 5000.0),
    EmbeddedAnchorConfig::new(3, 32.125, 45.478, 8.0, 5000.0),
    None, None, None, None, None  // Unused slots
];
```

### High-Density Anchor Network

```rust
// System configuration for dense network
let system_config = EmbeddedSystemConfig {
    sound_speed_mm_per_ms: 1500,
    max_anchor_age_ms: 3000,        // Shorter age for dense network
    min_anchors: 4,                 // Require 4+ anchors
    position_timeout_ms: 300,       // More time for complex calculations
    accuracy_threshold_mm: 1000,    // 1 meter accuracy
};

// Multiple anchors with overlapping coverage
let anchors = [
    EmbeddedAnchorConfig::new(1, 32.120, 45.470, 10.0, 3000.0),
    EmbeddedAnchorConfig::new(2, 32.125, 45.475, 12.0, 3000.0),
    EmbeddedAnchorConfig::new(3, 32.130, 45.480, 8.0, 3000.0),
    EmbeddedAnchorConfig::new(4, 32.122, 45.482, 15.0, 3000.0),
    EmbeddedAnchorConfig::new(5, 32.128, 45.472, 9.0, 3000.0),
    None, None, None  // Unused slots
];
```

## Performance Considerations

### Memory Usage

- **System Config**: ~16 bytes
- **Anchor Config**: ~32 bytes per anchor
- **Total for 8 anchors**: ~272 bytes
- **JSON parsing overhead**: Temporary, released after parsing

### Processing Time

- **Configuration validation**: <1ms
- **Anchor distance calculation**: <0.1ms per anchor
- **Position timeout**: Configurable (default 200ms)

### Real-Time Constraints

- **Maximum anchor age**: Keep under 5 seconds for real-time applications
- **Position timeout**: Balance accuracy vs. responsiveness
- **Minimum anchors**: 3 give a position, 4 or more allow a fault to be detected, which then usually means no position, 6 or more allow the faulty anchor to be excluded

## Best Practices

1. **Calibrate Sound Speed**: Measure actual sound speed for your water conditions
2. **Position Anchors Strategically**: Ensure good geometric dilution of precision (GDOP)
3. **Set Realistic Timeouts**: Balance responsiveness with accuracy requirements
4. **Monitor Anchor Age**: Ensure anchor data remains fresh
5. **Use Appropriate Accuracy**: Don't over-constrain accuracy requirements
6. **Test Configurations**: Validate in actual deployment conditions
7. **Plan for Failures**: Configure redundant anchors for critical applications
8. **Optimize for Hardware**: Adjust parameters for your specific embedded platform

## Troubleshooting

### Common Configuration Issues

1. **No Position Fix**: The error names the reason: too few anchors, anchors on a line, a position that is too uncertain or ambiguous (pass `--depth` and `--sound-speed`), or ranges that contradict each other (check the clocks, the sound speed and the anchor positions). See the [table of messages](../virtual-receiver-integration.md#troubleshooting)
2. **Poor Accuracy**: Verify clock synchronisation, sound speed and anchor positions
3. **No Depth**: Pass the reading of a pressure sensor with `--depth`
4. **Stale Data**: Shorten the transmission interval of the beacons. A higher `--max-age` keeps more beacons, but the motion since the oldest signal is added to the stated accuracy
5. **Memory Issues**: Reduce anchor count or optimize data structures
