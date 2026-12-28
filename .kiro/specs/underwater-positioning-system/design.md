# Design Document

## Overview

The Underwater Positioning System (UPS) is designed as a modular, microcontroller-optimized solution that transforms acoustic ranging data from JANUS transceivers into precise 3D positioning information. The system architecture separates concerns between low-level acoustic communication (handled by JANUS transceivers) and high-level positioning calculations (handled by the UPS software).

The design prioritizes computational efficiency, memory optimization, and real-time performance to enable deployment on resource-constrained embedded systems while maintaining the mathematical precision required for accurate underwater navigation.

## Architecture

### System Architecture Overview

```mermaid
graph TB
    subgraph "Underwater Environment"
        A1[Anchor Node 1<br/>JANUS Transceiver]
        A2[Anchor Node 2<br/>JANUS Transceiver]
        A3[Anchor Node 3<br/>JANUS Transceiver]
        A4[Anchor Node 4<br/>JANUS Transceiver]
    end
    
    subgraph "Receiver Platform"
        JT[JANUS Transceiver<br/>Hardware]
        MCU[Microcontroller<br/>UPS Software]
        NAV[Navigation System]
    end
    
    A1 -.->|Acoustic Signal| JT
    A2 -.->|Acoustic Signal| JT
    A3 -.->|Acoustic Signal| JT
    A4 -.->|Acoustic Signal| JT
    
    JT -->|Serial/I2C| MCU
    MCU -->|Position Data| NAV
```

### Software Architecture

The UPS software follows a layered architecture optimized for embedded systems:

```mermaid
graph TB
    subgraph "Application Layer"
        API[Position API]
        CFG[Configuration Manager]
    end
    
    subgraph "Processing Layer"
        TRIL[Trilateration Engine]
        GEOM[Geometry Validator]
        COORD[Coordinate Converter]
    end
    
    subgraph "Data Layer"
        PARSE[Message Parser]
        VALID[Data Validator]
        CACHE[Anchor Cache]
    end
    
    subgraph "Hardware Abstraction Layer"
        COMM[Transceiver Interface]
        TIMER[Timing Services]
    end
    
    API --> TRIL
    CFG --> GEOM
    TRIL --> COORD
    TRIL --> GEOM
    COORD --> PARSE
    GEOM --> CACHE
    PARSE --> VALID
    VALID --> COMM
    COMM --> TIMER
```

## Components and Interfaces

### Core Components

#### 1. Transceiver Interface Module
**Purpose:** Manages communication with JANUS transceivers
**Key Functions:**
- Serial/I2C communication protocol handling
- Message framing and error detection
- Multi-transceiver support for redundancy
- Hardware abstraction for different transceiver models

**Interface:**
```rust
pub trait TransceiverInterface {
    fn read_message(&mut self) -> Result<RawMessage, CommError>;
    fn get_status(&self) -> TransceiverStatus;
    fn configure(&mut self, config: TransceiverConfig) -> Result<(), CommError>;
}
```

#### 2. Message Parser
**Purpose:** Converts raw transceiver data into structured anchor information
**Key Functions:**
- Parse JANUS message payloads
- Extract anchor ID, timestamp, and position data
- Validate message integrity and format
- Handle different message versions/formats

**Data Structures:**
```rust
pub struct AnchorMessage {
    pub anchor_id: u16,
    pub beacon_uuid: Option<Uuid>,  // V3 and V4 only
    pub timestamp_ms: u64,
    pub timestamp_us: u64,          // Transmission time, exact to 1 us in V4
    pub position: GeodeticPosition,
    pub signal_quality: u8,
    pub message_sequence: u16,
    pub message_version: u8,
    pub checksum: u16,
}

pub struct GeodeticPosition {
    pub latitude: f64,
    pub longitude: f64,
    pub depth: f64,
}
```

#### 3. Trilateration Engine
**Purpose:** Core positioning calculations optimized for embedded systems
**Key Functions:**
- 3D and 2D trilateration algorithms
- Least-squares optimization for overdetermined systems
- Geometric quality assessment
- Error propagation and uncertainty estimation

**Algorithm:** `receiver/src/solver.rs` fits the position to the measured ranges by generalised least
squares, with the pressure sensor as an additional measurement if there is one.
- **Fewer than 3 anchors, or anchors so close to a line that the two sides cannot be told apart:** error
- **Contradictory ranges:** a single faulty anchor is excluded if it can be identified without doubt and at least five others remain, otherwise error
- **Undetected fault:** the position is computed again without each anchor in turn. The result states how far off it can be if any one anchor is faulty, with a warning if that exceeds the accuracy limit
- **Suspect measurement:** if the rest fits clearly better without one anchor or without the pressure sensor, the stated accuracy is widened to hold without it, with a warning. The depth is withheld, or the position refused, if that exceeds the limit
- **Two simultaneous faults:** not covered; they can give a wrong position without a warning
- **Pressure sensor:** the reading is current, the signals may be older. The vertical motion possible in between is added to its uncertainty
- **Motion:** the highest receiver speed times the age of the oldest signal is added to the stated accuracy
- **Undetermined depth (e.g. surface buoys only):** horizontal position without a depth. Its stated accuracy covers all depths that fit, so it is refused more often than with a pressure sensor
- **3 Anchors Only:** position without cross-check, with a warning, also if there is a pressure sensor

#### 4. Coordinate System Manager
**Purpose:** Handles coordinate transformations and reference frame management
**Key Functions:**
- Geodetic to local tangent plane conversion
- Local tangent plane to geodetic conversion
- Reference point management
- Precision optimization for local operations

#### 5. Geometry Validator
**Purpose:** Assesses anchor configuration quality and positioning reliability
**Key Functions:**
- Dilution of Precision (DOP) calculations
- Anchor collinearity detection
- Tetrahedron volume analysis
- Condition number assessment

### Memory-Optimized Data Structures

#### Fixed-Point Arithmetic Support
For microcontrollers without floating-point units:
```rust
pub struct FixedPoint32 {
    value: i32,
    scale: u8,
}

pub struct LocalPosition {
    pub east_mm: i32,    // millimeters east
    pub north_mm: i32,   // millimeters north  
    pub down_mm: i32,    // millimeters down
}
```

#### Circular Buffer for Anchor Data
```rust
pub struct AnchorBuffer<const N: usize> {
    messages: [Option<AnchorMessage>; N],
    head: usize,
    count: usize,
}
```

## Data Models

### Primary Data Models

#### Position Representation
```rust
pub struct PositionResult {
    pub geodetic: GeodeticPosition,
    pub local: LocalPosition,
    pub accuracy_estimate: f32,
    pub timestamp_ms: u64,
    pub anchor_count: u8,
    pub geometry_quality: GeometryQuality,
}

pub enum GeometryQuality {
    Excellent,      // DOP < 2.0
    Good,          // DOP < 5.0
    Acceptable,    // DOP < 10.0
    Poor,          // DOP >= 10.0
    Degenerate,    // Nearly singular
}
```

#### Configuration Data
```rust
pub struct SystemConfig {
    pub sound_speed_ms: f32,
    pub max_anchor_age_ms: u32,
    pub min_anchors: u8,
    pub position_timeout_ms: u32,
    pub accuracy_threshold_m: f32,
}

pub struct AnchorConfig {
    pub id: u16,
    pub position: GeodeticPosition,
    pub max_range_m: f32,
    pub enabled: bool,
}
```

### Memory Layout Optimization

#### Packed Structures for Embedded Systems
```rust
#[repr(C, packed)]
pub struct CompactAnchorMessage {
    pub anchor_id: u16,
    pub timestamp_ms: u64,      // Unix milliseconds
    pub lat_micro_deg: i32,     // Latitude * 1e6
    pub lon_micro_deg: i32,     // Longitude * 1e6
    pub depth_mm: i32,          // Depth in millimeters
    pub quality: u8,
}
```

## Error Handling

### Error Classification
```rust
pub enum PositioningError {
    InsufficientAnchors { available: u8, required: u8 },
    DegenerateGeometry { condition_number: f32 },
    StaleData { oldest_anchor_age_ms: u32 },
    ComputationFailure { details: String },
    TransceiverError { transceiver_id: u8, error: CommError },
}
```

### Error Recovery Strategies
1. **Insufficient Anchors:** Wait for additional signals, use last known position
2. **Poor Geometry:** Report an error instead of an unreliable position
3. **Stale Data:** Ignore it; report the last position with its age and growing uncertainty
4. **Computation Errors:** Report the error

### Graceful Degradation
- **Depth not determined:** Horizontal position only
- **Fewer than 3 Anchors, or contradictory ranges:** Last known position for up to 30 s, marked as not measured
- **After that:** Error

## Testing Strategy

### Unit Testing Approach
1. **Mathematical Validation:** Test trilateration algorithms against known solutions
2. **Edge Case Handling:** Validate behavior with degenerate anchor configurations
3. **Performance Testing:** Measure computation time and memory usage
4. **Precision Testing:** Verify coordinate transformation accuracy

### Integration Testing
1. **Transceiver Interface:** Mock JANUS transceiver responses
2. **End-to-End Positioning:** Simulate complete positioning scenarios
3. **Error Handling:** Test recovery from various failure modes
4. **Real-time Performance:** Validate timing requirements under load

### Hardware-in-the-Loop Testing
1. **Microcontroller Deployment:** Test on target hardware platforms
2. **Power Consumption:** Measure battery life under operational conditions
3. **Environmental Testing:** Validate performance across temperature ranges
4. **Acoustic Testing:** Test with actual JANUS transceivers in controlled environments

### Test Data Sets
```rust
pub struct TestScenario {
    pub name: &'static str,
    pub anchors: Vec<AnchorMessage>,
    pub expected_position: GeodeticPosition,
    pub expected_accuracy: f32,
    pub geometry_quality: GeometryQuality,
}
```

## Performance Considerations

### Computational Optimization
1. **Matrix Operations:** Use specialized embedded linear algebra libraries
2. **Trigonometric Functions:** Implement lookup tables for common calculations
3. **Memory Access:** Optimize data layout for cache efficiency
4. **Algorithm Selection:** Choose algorithms based on available anchor count

### Real-time Constraints
- **Position Update Rate:** Target 5-10 Hz for dynamic platforms
- **Latency Budget:** <200ms from signal reception to position output
- **Memory Footprint:** <32KB RAM, <128KB flash for core functionality
- **Power Efficiency:** Optimize for battery-powered operation

### Scalability Considerations
- **Multiple Receivers:** Support for fleet positioning scenarios
- **Extended Range:** Handle anchor networks spanning several kilometers
- **High-Precision Mode:** Optional double-precision calculations for survey applications
- **Adaptive Algorithms:** Automatically adjust processing based on available resources