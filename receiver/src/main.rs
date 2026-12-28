use std::process::ExitCode;
use std::time::Duration;

use clap::{Args, Parser, Subcommand};
use nalgebra::Vector3;
use serde::Deserialize;
use shared_positioning::{GeodeticPosition, PositioningError};

use solver::{DepthReading, Observation, PositionFix, SolverConfig};
use sound_speed::Water;

pub mod accuracy_validation;
pub mod performance_monitor;
pub mod optimization_cache;
pub mod message_parser_demo;
pub mod transceiver_demo;
pub mod graceful_degradation;
pub mod coordinate_system_demo;
pub mod virtual_transceiver;
pub mod virtual_receiver_demo;
pub mod ipc_client;
pub mod live;
pub mod solver;
pub mod sound_speed;
pub mod tracking;

// Fixed-point arithmetic support for microcontrollers without FPU
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FixedPoint32 {
    value: i32,
    scale: u8, // Number of fractional bits
}

impl FixedPoint32 {
    /// `None` if the value does not fit into 32 bits with `scale` fractional bits.
    pub fn new(value: f64, scale: u8) -> Option<Self> {
        if scale > 30 {
            return None;
        }
        Some(Self { value: to_i32((value * (1i32 << scale) as f64).trunc())?, scale })
    }
    
    pub fn to_f64(self) -> f64 {
        self.value as f64 / (1i32 << self.scale) as f64
    }
    
    /// The operations return `None` on overflow and for operands of different scale.
    pub fn add(self, other: Self) -> Option<Self> {
        self.combine(other, i32::checked_add)
    }
    
    pub fn sub(self, other: Self) -> Option<Self> {
        self.combine(other, i32::checked_sub)
    }
    
    pub fn mul(self, other: Self) -> Option<Self> {
        self.combine(other, |a, b| i32::try_from((a as i64 * b as i64) >> self.scale).ok())
    }
    
    fn combine(self, other: Self, operation: impl Fn(i32, i32) -> Option<i32>) -> Option<Self> {
        if self.scale != other.scale {
            return None;
        }
        Some(Self { value: operation(self.value, other.value)?, scale: self.scale })
    }
}

/// Convert to integer, or `None` if the value is out of range or not a number.
fn to_i32(value: f64) -> Option<i32> {
    (value >= i32::MIN as f64 && value <= i32::MAX as f64).then_some(value as i32)
}

// Memory-optimized position representation using fixed-point arithmetic
#[derive(Debug, Clone, Copy)]
pub struct LocalPosition {
    pub east_mm: i32,   // millimeters east
    pub north_mm: i32,  // millimeters north  
    pub down_mm: i32,   // millimeters down
}

impl LocalPosition {
    /// `None` beyond 2147 km, which does not fit into 32 bits.
    pub fn new(east_m: f64, north_m: f64, down_m: f64) -> Option<Self> {
        Some(Self {
            east_mm: to_i32((east_m * 1000.0).round())?,
            north_mm: to_i32((north_m * 1000.0).round())?,
            down_mm: to_i32((down_m * 1000.0).round())?,
        })
    }
    
    pub fn to_meters(&self) -> (f64, f64, f64) {
        (
            self.east_mm as f64 / 1000.0,
            self.north_mm as f64 / 1000.0,
            self.down_mm as f64 / 1000.0,
        )
    }
    
    pub fn to_vector3(&self) -> Vector3<f64> {
        let (east, north, down) = self.to_meters();
        Vector3::new(east, north, down)
    }
}

// Packed structure for minimal memory footprint
#[repr(C, packed)]
#[derive(Debug, Clone, Copy)]
pub struct CompactAnchorMessage {
    pub anchor_id: u16,
    pub timestamp_ms: u64,
    pub lat_micro_deg: i32,     // Latitude * 1e6 (saves 4 bytes vs f64)
    pub lon_micro_deg: i32,     // Longitude * 1e6 (saves 4 bytes vs f64)
    pub depth_mm: i32,          // Depth in millimeters (saves 4 bytes vs f64)
    pub quality: u8,            // Signal quality indicator
}

impl CompactAnchorMessage {
    /// `None` if the position is not on Earth or too deep for any ocean.
    pub fn new(anchor_id: u16, timestamp_ms: u64, lat: f64, lon: f64, depth: f64, quality: u8) -> Option<Self> {
        let scaled = |value: f64, min: f64, max: f64, scale: f64| {
            (value >= min && value <= max).then_some((value * scale).round() as i32)
        };
        Some(Self {
            anchor_id,
            timestamp_ms,
            lat_micro_deg: scaled(lat, -90.0, 90.0, 1e6)?,
            lon_micro_deg: scaled(lon, -180.0, 180.0, 1e6)?,
            depth_mm: scaled(depth, 0.0, 11_000.0, 1e3)?,
            quality,
        })
    }
    
    pub fn get_position(&self) -> Position {
        Position {
            lat: self.lat_micro_deg as f64 / 1_000_000.0,
            lon: self.lon_micro_deg as f64 / 1_000_000.0,
            depth: self.depth_mm as f64 / 1000.0,
        }
    }
    
    pub fn get_timestamp(&self) -> u64 {
        self.timestamp_ms
    }
}

// Circular buffer for anchor message storage with fixed size
#[derive(Debug)]
pub struct AnchorBuffer<const N: usize> {
    messages: [Option<CompactAnchorMessage>; N],
    head: usize,
    count: usize,
}

impl<const N: usize> AnchorBuffer<N> {
    pub fn new() -> Self {
        Self {
            messages: [None; N],
            head: 0,
            count: 0,
        }
    }
    
    pub fn push(&mut self, message: CompactAnchorMessage) {
        self.messages[self.head] = Some(message);
        self.head = (self.head + 1) % N;
        if self.count < N {
            self.count += 1;
        }
    }
    
    pub fn get_recent_messages(&self, max_age_ms: u32, current_time_ms: u64) -> [Option<CompactAnchorMessage>; N] {
        let mut result = [None; N];
        let mut result_idx = 0;
        
        for i in 0..self.count {
            let idx = if self.head >= i + 1 {
                self.head - i - 1
            } else {
                N + self.head - i - 1
            };
            
            if let Some(msg) = self.messages[idx] {
                let age_ms = current_time_ms.saturating_sub(msg.get_timestamp());
                if age_ms <= max_age_ms as u64 && result_idx < N {
                    result[result_idx] = Some(msg);
                    result_idx += 1;
                }
            }
        }
        
        result
    }
    
    pub fn len(&self) -> usize {
        self.count
    }
    
    pub fn is_empty(&self) -> bool {
        self.count == 0
    }
    
    pub fn clear(&mut self) {
        self.messages = [None; N];
        self.head = 0;
        self.count = 0;
    }
}

// Memory-optimized anchor configuration
#[derive(Debug, Clone)]
pub struct EmbeddedAnchorConfig {
    pub id: u16,
    pub position: CompactAnchorMessage,
    pub max_range_mm: u32,  // Range in millimeters to save space
    pub enabled: bool,
}

impl EmbeddedAnchorConfig {
    /// `None` if the position is invalid or the range does not fit into 32 bits.
    pub fn new(id: u16, lat: f64, lon: f64, depth: f64, max_range_m: f32) -> Option<Self> {
        let max_range_mm = max_range_m as f64 * 1000.0;
        if !(max_range_mm >= 0.0 && max_range_mm <= u32::MAX as f64) {
            return None;
        }
        Some(Self {
            id,
            position: CompactAnchorMessage::new(id, 0, lat, lon, depth, 255)?,
            max_range_mm: max_range_mm as u32,
            enabled: true,
        })
    }
    
    pub fn get_max_range_m(&self) -> f32 {
        self.max_range_mm as f32 / 1000.0
    }
}

// Fixed-size array for anchor configurations (replaces Vec)
pub type AnchorConfigArray<const N: usize> = [Option<EmbeddedAnchorConfig>; N];

// System configuration optimized for embedded systems
#[derive(Debug, Clone)]
pub struct EmbeddedSystemConfig {
    pub sound_speed_mm_per_ms: u16,     // Sound speed in mm/ms (saves space vs f32)
    pub max_anchor_age_ms: u32,
    pub min_anchors: u8,
    pub position_timeout_ms: u32,
    pub accuracy_threshold_mm: u16,     // Accuracy threshold in millimeters
}

impl EmbeddedSystemConfig {
    pub fn new() -> Self {
        Self {
            sound_speed_mm_per_ms: 1500,  // 1500 m/s = 1.5 mm/ms
            max_anchor_age_ms: 5000,
            min_anchors: 3,
            position_timeout_ms: 200,
            accuracy_threshold_mm: 2000,  // 2 meters
        }
    }
    
    pub fn get_sound_speed_m_per_s(&self) -> f64 {
        self.sound_speed_mm_per_ms as f64 / 1000.0 * 1000.0
    }
    
    pub fn get_accuracy_threshold_m(&self) -> f32 {
        self.accuracy_threshold_mm as f32 / 1000.0
    }
}

// Legacy structures for compatibility with existing JSON parsing
#[derive(Debug, Deserialize)]
struct AnchorsJson {
    anchors: Vec<Anchor>,
}

#[derive(Debug, Deserialize, Clone)]
pub struct Anchor {
    pub id: String,
    pub timestamp: u64, // milliseconds
    pub position: Position,
}

#[derive(Debug, Deserialize, Clone, Default, PartialEq)]
pub struct Position {
    pub lat: f64,  // degrees
    #[serde(rename = "long")]
    pub lon: f64,  // degrees
    pub depth: f64, // meters (positive down)
}

/// Observations from anchors that state their transmission time in milliseconds,
/// all heard at `receiver_time_ms`.
pub fn observe(anchors: &[Anchor], receiver_time_ms: u64) -> Vec<Observation> {
    anchors
        .iter()
        .map(|anchor| Observation {
            id: anchor.id.clone(),
            position: GeodeticPosition {
                latitude: anchor.position.lat,
                longitude: anchor.position.lon,
                depth: anchor.position.depth,
            },
            travel_time_s: (receiver_time_ms as i128 - anchor.timestamp as i128) as f64 / 1000.0,
            // Both times are rounded to 1 ms: sqrt(2 / 12) ms
            timing_sigma_s: 0.00041,
            age_s: 0.0,
        })
        .collect()
}

/// Sample data for the demos, heard at `SAMPLE_TIME_MS` at `SAMPLE_POSITION`.
const SAMPLE_JSON: &str = include_str!("../anchors.json");
const SAMPLE_TIME_MS: u64 = 1723111199990;
const SAMPLE_POSITION: GeodeticPosition = GeodeticPosition { latitude: 32.124, longitude: 45.478, depth: 60.0 };

fn sample_anchors() -> Result<Vec<Anchor>, serde_json::Error> {
    Ok(serde_json::from_str::<AnchorsJson>(SAMPLE_JSON)?.anchors)
}

/// How far off the horizontal position can be if any one of the anchors is faulty.
fn describe_single_fault(fix: &PositionFix) -> String {
    if fix.single_fault_horizontal_m.is_finite() {
        format!("{:.1} m", fix.single_fault_horizontal_m)
    } else {
        "cannot be determined".to_string()
    }
}

/// Everything there is to know about a fix, one item per line.
pub fn describe_fix(fix: &PositionFix) -> String {
    let depth = fix.depth_m.map_or("not determined".to_string(), |depth| format!("{depth:.2} m"));
    let residuals: Vec<String> =
        fix.residuals_m.iter().map(|(id, residual)| format!("{id} {residual:+.2} m")).collect();
    let mut lines = vec![
        format!("Position: lat={:.7}, lon={:.7}", fix.latitude, fix.longitude),
        format!("Depth: {depth}"),
        format!("Local position: {:.2} m east, {:.2} m north of the first anchor", fix.east_m, fix.north_m),
        format!(
            "Accuracy (95 %): horizontal {:.2} m, vertical {:.2} m",
            fix.horizontal_accuracy_m, fix.vertical_accuracy_m
        ),
        format!("Horizontal accuracy if one anchor is faulty: {}", describe_single_fault(fix)),
        format!(
            "Geometry: condition number {:.1}, HDOP {:.2}, VDOP {:.2}, redundancy {}",
            fix.condition_number, fix.hdop, fix.vdop, fix.redundancy
        ),
        format!("Residuals: {}", residuals.join(", ")),
    ];
    if !fix.excluded_anchors.is_empty() {
        lines.push(format!("Excluded anchors: {}", fix.excluded_anchors.join(", ")));
    }
    lines.extend(fix.warnings.iter().map(|warning| format!("Warning: {warning}")));
    lines.join("\n")
}

/// Compute a position from a JSON file and describe it.
fn position_from_json(path: &str, receiver_time_ms: u64, options: &SolverOptions) -> Result<String, Error> {
    let json = std::fs::read_to_string(path).map_err(|e| format!("cannot read {path}: {e}"))?;
    let data: AnchorsJson = serde_json::from_str(&json).map_err(|e| format!("cannot parse {path}: {e}"))?;
    let config = options.config()?;
    let fix = solver::solve(&observe(&data.anchors, receiver_time_ms), options.depth(), &config)?;
    Ok(options.describe_sound_speed(&config).unwrap_or_default() + &describe_fix(&fix))
}

// Demonstration function showing embedded-optimized data structures usage
pub fn embedded_positioning_demo() -> Result<(), Error> {
    println!("=== Embedded Positioning System Demo ===");
    
    // Initialize system configuration
    let config = EmbeddedSystemConfig::new();
    println!("System config: sound speed = {:.1} m/s, max anchor age = {}ms", 
             config.get_sound_speed_m_per_s(), config.max_anchor_age_ms);
    
    // Store the messages in compact form in a buffer of fixed size (no heap allocation)
    let mut anchor_buffer: AnchorBuffer<8> = AnchorBuffer::new();
    for (i, anchor) in sample_anchors()?.iter().enumerate() {
        let Position { lat, lon, depth } = anchor.position;
        let message = CompactAnchorMessage::new(i as u16 + 1, anchor.timestamp, lat, lon, depth, 255)
            .ok_or_else(|| format!("anchor {} has no valid position", anchor.id))?;
        anchor_buffer.push(message);
    }
    println!("Added {} anchor messages to buffer", anchor_buffer.len());
    
    let valid_anchors: Vec<Anchor> = anchor_buffer
        .get_recent_messages(config.max_anchor_age_ms, SAMPLE_TIME_MS)
        .iter()
        .flatten()
        .map(|message| {
            // Copy the value to avoid unaligned access to the packed struct
            let anchor_id = message.anchor_id;
            Anchor { id: anchor_id.to_string(), timestamp: message.get_timestamp(), position: message.get_position() }
        })
        .collect();
    println!("Found {} recent anchor messages", valid_anchors.len());
    
    let solver_config =
        SolverConfig { sound_speed_mps: config.get_sound_speed_m_per_s(), ..SolverConfig::default() };
    let fix = solver::solve(&observe(&valid_anchors, SAMPLE_TIME_MS), None, &solver_config)?;
    println!("{}", describe_fix(&fix));
    println!("True position: {SAMPLE_POSITION:?}");
    
    if let Some(position) = fix.depth_m.and_then(|depth| LocalPosition::new(fix.east_m, fix.north_m, depth)) {
        println!("Embedded local position: {position:?}");
    }
    // Fixed-point arithmetic for microcontrollers without FPU
    if let (Some(east), Some(north)) = (FixedPoint32::new(fix.east_m, 16), FixedPoint32::new(fix.north_m, 16)) {
        println!("Fixed-point (16-bit fractional): east={:.3}, north={:.3}", east.to_f64(), north.to_f64());
    }
    
    // Show memory usage
    use std::mem;
    println!("\n=== Memory Footprint Analysis ===");
    println!("CompactAnchorMessage: {} bytes", mem::size_of::<CompactAnchorMessage>());
    println!("Legacy Anchor: {} bytes", mem::size_of::<Anchor>());
    println!("LocalPosition: {} bytes", mem::size_of::<LocalPosition>());
    println!("FixedPoint32: {} bytes", mem::size_of::<FixedPoint32>());
    println!("AnchorBuffer<8>: {} bytes", mem::size_of::<AnchorBuffer<8>>());
    println!("EmbeddedSystemConfig: {} bytes", mem::size_of::<EmbeddedSystemConfig>());
    Ok(())
}

/// Demonstration of message parsing and validation system
pub fn message_parsing_system_demo() {
    message_parser_demo::message_parsing_demo();
    message_parser_demo::timestamp_precision_demo();
}

/// Demonstration of transceiver interface and communication system
pub fn transceiver_communication_demo() {
    transceiver_demo::transceiver_interface_demo();
    transceiver_demo::transceiver_performance_test();
}

/// Demonstration of coordinate system management with optimized transformations
pub fn coordinate_system_management_demo() {
    coordinate_system_demo::coordinate_system_demo();
}

/// Default of `--max-age` in seconds. It must exceed the interval at which the
/// beacons transmit, 5 s by default in the emulator, or beacons drop out between
/// two transmissions. The 2 s on top cover travel time and delays. More would do
/// harm: the motion since the oldest signal is added to the accuracy, so at 1 m/s a
/// signal older than 6 to 8 s takes the whole fix beyond the limit of 10 m. A
/// beacon that fell silent must be dropped before that, for the others to be used.
const DEFAULT_MAX_AGE_S: u64 = 7;

/// Errors shown to the user; `main` prints the message
type Error = Box<dyn std::error::Error>;

/// CLI structure for receiver program
#[derive(Parser)]
#[command(name = "receiver")]
#[command(about = "Underwater positioning system receiver")]
pub struct Cli {
    #[command(subcommand)]
    command: Option<ReceiverCommand>,
}

/// Measurements and error estimates for the solver
#[derive(Args)]
pub struct SolverOptions {
    /// Depth from the pressure sensor of the receiver in metres
    #[arg(long, allow_negative_numbers = true)]
    depth: Option<f64>,
    
    /// Standard deviation of --depth in metres
    #[arg(long, default_value_t = 0.5, requires = "depth")]
    depth_sigma: f64,
    
    /// Water temperature in degrees Celsius, averaged between the beacons and the
    /// receiver. Gives the sound speed, together with --salinity
    #[arg(long, requires = "salinity", conflicts_with = "sound_speed", allow_negative_numbers = true)]
    water_temp: Option<f64>,
    
    /// Standard deviation of --water-temp in degrees. The default allows for layered
    /// water, where the surface or the receiver can be far from the mean
    #[arg(long, default_value_t = 5.0, requires = "water_temp", conflicts_with = "sound_speed_sigma")]
    water_temp_sigma: f64,
    
    /// Salinity in g/kg: 0 in fresh water, about 35 in the ocean
    #[arg(long, requires = "water_temp")]
    salinity: Option<f64>,
    
    /// Sound speed in m/s, if known from a probe [default: 1500 with a large uncertainty]
    #[arg(long)]
    sound_speed: Option<f64>,
    
    /// Standard deviation of the sound speed in m/s [default: 2 with --sound-speed,
    /// calculated with --water-temp, else 20]
    #[arg(long)]
    sound_speed_sigma: Option<f64>,
    
    /// Standard deviation of the anchor positions in metres [default: 1]
    #[arg(long)]
    anchor_sigma: Option<f64>,
    
    /// Standard deviation of the offset between receiver and beacon clocks in ms [default: 1]
    #[arg(long)]
    clock_sigma_ms: Option<f64>,
    
    /// Highest speed of the receiver in m/s. The distance it may have moved since the
    /// oldest signal arrived is added to the stated accuracy
    #[arg(long, default_value_t = SolverConfig::default().max_receiver_speed_mps)]
    max_speed: f64,
}

impl SolverOptions {
    fn depth(&self) -> Option<DepthReading> {
        self.depth.map(|depth_m| DepthReading { depth_m, sigma_m: self.depth_sigma })
    }
    
    fn config(&self) -> Result<SolverConfig, PositioningError> {
        let mut config = self.sound_speed.map_or_else(SolverConfig::default, SolverConfig::with_measured_sound_speed);
        if let (Some(temperature_c), Some(salinity_g_per_kg)) = (self.water_temp, self.salinity) {
            let water = Water {
                temperature_c,
                temperature_sigma_c: self.water_temp_sigma,
                salinity_g_per_kg,
                receiver_depth_m: self.depth,
            };
            (config.sound_speed_mps, config.sound_speed_sigma_mps) = water.sound_speed()?;
        }
        if let Some(sigma) = self.sound_speed_sigma {
            config.sound_speed_sigma_mps = sigma;
        }
        if let Some(sigma) = self.anchor_sigma {
            config.anchor_sigma_m = sigma;
        }
        if let Some(sigma) = self.clock_sigma_ms {
            config.clock_sigma_s = sigma / 1000.0;
        }
        config.max_receiver_speed_mps = self.max_speed;
        Ok(config)
    }
    
    /// The sound speed that `config` contains, if it was calculated.
    fn describe_sound_speed(&self, config: &SolverConfig) -> Option<String> {
        self.water_temp?;
        Some(format!(
            "Sound speed from temperature and salinity: {:.1} m/s, standard deviation {:.1} m/s\n",
            config.sound_speed_mps, config.sound_speed_sigma_mps
        ))
    }
}

/// Parse LAT,LON,DEPTH in degrees and metres.
fn parse_position(text: &str) -> Result<GeodeticPosition, String> {
    let values: Vec<f64> = text
        .split(',')
        .map(|value| value.trim().parse().map_err(|e| format!("'{value}': {e}")))
        .collect::<Result<_, _>>()?;
    match values[..] {
        [latitude, longitude, depth]
            if (-90.0..=90.0).contains(&latitude)
                && (-180.0..=180.0).contains(&longitude)
                && (0.0..=11_000.0).contains(&depth) =>
        {
            Ok(GeodeticPosition { latitude, longitude, depth })
        }
        [_, _, _] => Err("position is out of range".to_string()),
        _ => Err("expected LAT,LON,DEPTH".to_string()),
    }
}

#[derive(Subcommand)]
pub enum ReceiverCommand {
    /// Run receiver in virtual mode (connect to beacon emulator)
    Virtual {
        /// Virtual communication channel name
        #[arg(short, long, default_value = "default")]
        channel: String,
        
        /// Receiver ID
        #[arg(short, long, default_value = "1")]
        id: u8,
        
        /// Update interval in seconds
        #[arg(short, long, default_value = "1", value_parser = clap::value_parser!(u64).range(1..=3600))]
        update_interval: u64,
        
        /// Number of positioning attempts, successful or not, one per update interval
        #[arg(short, long, default_value = "100", value_parser = clap::value_parser!(u32).range(1..))]
        max_attempts: u32,
        
        /// Ignore beacons last heard longer ago than this, in seconds. Must exceed the
        /// transmission interval of the beacons
        #[arg(long, default_value_t = DEFAULT_MAX_AGE_S, value_parser = clap::value_parser!(u64).range(1..=3600))]
        max_age: u64,
        
        /// Host of the beacon emulator
        #[arg(long, default_value = ipc_client::DEFAULT_IPC_HOST)]
        host: String,
        
        /// Port of the beacon emulator
        #[arg(long, default_value_t = ipc_client::DEFAULT_IPC_PORT)]
        port: u16,
        
        /// True position of the simulated receiver, from which the emulator derives the travel
        /// times. Without it there is no position
        #[arg(long, value_name = "LAT,LON,DEPTH", value_parser = parse_position, allow_hyphen_values = true)]
        sim_position: Option<GeodeticPosition>,
        
        #[command(flatten)]
        solver: SolverOptions,
    },
    
    /// Compute one position from a JSON file with anchor data
    Json {
        /// JSON file path
        json_file: String,
        
        /// Receiver timestamp in milliseconds
        receiver_timestamp: u64,
        
        #[command(flatten)]
        solver: SolverOptions,
    },
    
    /// Run embedded positioning demo
    EmbeddedDemo,
    
    /// Run performance monitoring demo
    PerformanceDemo,
    
    /// Run accuracy validation
    AccuracyValidation,
    
    /// Run message parsing demo
    MessageParsingDemo,
    
    /// Run transceiver demo
    TransceiverDemo,
    
    /// Run error handling demo
    ErrorHandlingDemo,
    
    /// Run virtual receiver demo
    VirtualReceiverDemo,
}

/// Demonstration of comprehensive error handling and graceful degradation
pub fn error_handling_and_degradation_demo() -> Result<(), Error> {
    use shared_positioning::{ErrorLogger, ErrorRecoveryManager, PositioningError, ErrorSeverity, ErrorContext, ConsoleLogHandler};
    
    println!("=== ERROR HANDLING AND GRACEFUL DEGRADATION DEMO ===\n");
    
    // Initialize error handling system
    let mut error_logger = ErrorLogger::new(100, ErrorSeverity::Warning);
    error_logger.add_output_handler(Box::new(ConsoleLogHandler::new(ErrorSeverity::Error)));
    
    let mut recovery_manager = ErrorRecoveryManager::new();
    
    println!("1. GRACEFUL DEGRADATION");
    graceful_degradation::degradation_demo();
    
    println!("\n2. ERROR HANDLING DEMONSTRATION");
    
    // Simulate various errors
    let errors = vec![
        PositioningError::InsufficientAnchors {
            available: 1,
            required: 3,
            anchor_ids: vec![1],
        },
        PositioningError::DegenerateGeometry {
            condition_number: 15000.0,
            volume: 0.001,
            geometry_type: shared_positioning::GeometryIssue::Collinear,
            anchor_positions: vec![(1, 32.0, 45.0, 0.0), (2, 32.001, 45.0, 0.0)],
        },
        PositioningError::StaleData {
            oldest_anchor_age_ms: 10000,
            max_allowed_age_ms: 5000,
            stale_anchor_ids: vec![1, 2, 3],
        },
    ];
    
    let context = ErrorContext::default();
    
    for (i, error) in errors.iter().enumerate() {
        println!("   Error {}: {}", i + 1, error);
        
        if let Some(strategy) = recovery_manager.handle_error(error, &context) {
            println!("   Recovery strategy: {:?}", strategy);
        }
        
        error_logger.log_error(error.clone(), context.clone(), None);
    }
    
    println!("\n3. ERROR STATISTICS");
    let error_stats = error_logger.get_error_statistics();
    println!("   Total errors: {}", error_stats.total_errors);
    println!("   Error rate per hour: {:.1}", error_stats.error_rate_per_hour);
    
    println!("\n4. RECOVERY STATISTICS");
    let recovery_stats = recovery_manager.get_recovery_statistics();
    println!("   Recovery attempts: {}", recovery_stats.total_attempts);
    println!("   Success rate: {:.1}%", recovery_stats.success_rate * 100.0);
    println!("   Average recovery time: {:.1} ms", recovery_stats.average_recovery_time);
    Ok(())
}

/// Demonstration of performance monitoring and optimization features
pub fn performance_optimization_demo() -> Result<(), Error> {
    use performance_monitor::{MemoryTracker, PerformanceConstraints, PerformanceMetrics, PerformanceMonitor, TimingProfiler};
    use optimization_cache::OptimizationManager;
    
    println!("=== PERFORMANCE OPTIMIZATION DEMO ===\n");
    
    // Initialize performance monitoring for embedded system
    let constraints = PerformanceConstraints::embedded_system();
    let mut monitor = PerformanceMonitor::new(constraints);
    
    // Initialize optimization manager with caching
    let mut optimizer = OptimizationManager::new();
    
    println!("1. PERFORMANCE MONITORING SETUP");
    println!("   - Max computation time: {:.1} ms", monitor.constraints.max_computation_time_ms);
    println!("   - Max memory usage: {} KB", monitor.constraints.max_memory_usage_bytes / 1024);
    println!("   - Min update rate: {:.1} Hz\n", monitor.constraints.min_update_rate_hz);
    
    let test_anchors = sample_anchors()?;
    
    println!("2. RUNNING PERFORMANCE TESTS");
    
    let mut memory_tracker = MemoryTracker::new();
    let mut profiler = TimingProfiler::new();
    profiler.start();
    for i in 0..10 {
        // Add some anchor data to cache
        for (id, anchor) in (1u16..).zip(&test_anchors) {
            let Position { lat, lon, depth } = anchor.position;
            if let Some(message) = CompactAnchorMessage::new(id, anchor.timestamp, lat, lon, depth, 255) {
                optimizer.anchor_cache.insert(id, message);
            }
        }
        
        let observations = observe(&test_anchors, SAMPLE_TIME_MS);
        memory_tracker.track_allocation("observations", std::mem::size_of_val(observations.as_slice()));
        let start = std::time::Instant::now();
        let fix = solver::solve(&observations, None, &SolverConfig::default())?;
        let metrics = PerformanceMetrics {
            computation_time_ms: start.elapsed().as_secs_f64() * 1000.0,
            memory_usage_bytes: memory_tracker.get_peak_usage(),
            operation_count: 1,
            timestamp: start,
        };
        profiler.checkpoint(&format!("position {}", i + 1));
        println!("   Test {}: Position calculated in {:.2} ms - lat={:.6}, lon={:.6}", 
                 i + 1, metrics.computation_time_ms, fix.latitude, fix.longitude);
        monitor.record_metrics(metrics);
    }
    println!("{}", profiler.generate_report());
    println!("{}", memory_tracker.generate_report());
    
    println!("\n3. PERFORMANCE STATISTICS");
    let stats = monitor.get_statistics();
    println!("   Total operations: {}", stats.total_operations);
    println!("   Mean computation time: {:.2} ms", stats.mean_computation_time_ms);
    println!("   Max computation time: {:.2} ms", stats.max_computation_time_ms);
    println!("   95th percentile time: {:.2} ms", stats.p95_computation_time_ms);
    println!("   Violation count: {}", stats.violation_count);
    println!("   Violation rate: {:.1}%", stats.violation_rate * 100.0);
    
    // Validate constraints
    let validation = monitor.validate_real_time_constraints();
    println!("\n4. CONSTRAINT VALIDATION");
    if validation.is_valid {
        println!("   ✓ All real-time constraints satisfied");
    } else {
        println!("   ⚠ Constraint violations detected:");
        for violation in &validation.violations {
            println!("     - {}", violation);
        }
    }
    
    println!("\n5. CACHE OPTIMIZATION STATISTICS");
    let cache_stats = optimizer.anchor_cache.get_stats();
    println!("   Anchor cache entries: {}/{}", cache_stats.total_entries, cache_stats.max_entries);
    println!("   Total cache accesses: {}", cache_stats.total_accesses);
    println!("   Average data age: {} ms", cache_stats.avg_age_ms);
    
    // Test calculation caching
    optimizer.calculation_cache.cache_coordinate_transform(
        "test_transform".to_string(), 
        nalgebra::Vector3::new(1.0, 2.0, 3.0)
    );
    optimizer.calculation_cache.cache_distance("test_distance".to_string(), 150.0);
    
    let calc_stats = optimizer.calculation_cache.get_stats();
    println!("   Calculation cache entries: {}", calc_stats.total_entries);
    println!("   Coordinate transforms cached: {}", calc_stats.coordinate_transforms);
    println!("   Distance calculations cached: {}", calc_stats.distance_calculations);
    
    // Memory pool utilization
    let vector_util = optimizer.vector_pool.get_utilization();
    let position_util = optimizer.position_pool.get_utilization();
    println!("\n6. MEMORY POOL UTILIZATION");
    println!("   Vector3 pool: {}/{} ({:.1}% utilized)", 
             vector_util.allocated_count, vector_util.total_capacity, vector_util.utilization_percent);
    println!("   Position pool: {}/{} ({:.1}% utilized)", 
             position_util.allocated_count, position_util.total_capacity, position_util.utilization_percent);
    
    // Generate comprehensive reports
    println!("\n7. DETAILED REPORTS");
    println!("\n--- PERFORMANCE MONITOR REPORT ---");
    let perf_report = monitor.generate_embedded_report();
    println!("{}", perf_report);
    
    println!("\n--- OPTIMIZATION SYSTEM REPORT ---");
    let opt_report = optimizer.generate_report();
    println!("{}", opt_report);
    
    // Test lazy evaluation
    println!("\n8. LAZY EVALUATION DEMO");
    use optimization_cache::LazyValue;
    let mut lazy_calculation = LazyValue::new(|| {
        println!("   Performing expensive calculation...");
        std::thread::sleep(std::time::Duration::from_millis(50));
        42.0
    });
    
    println!("   Lazy value initialized: {}", lazy_calculation.is_initialized());
    println!("   First access: {}", lazy_calculation.get());
    println!("   Lazy value initialized: {}", lazy_calculation.is_initialized());
    println!("   Second access (cached): {}", lazy_calculation.get());
    
    println!("\n=== PERFORMANCE OPTIMIZATION DEMO COMPLETE ===");
    Ok(())
}

#[tokio::main]
async fn main() -> ExitCode {
    match run(Cli::parse()).await {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("Error: {error}");
            ExitCode::FAILURE
        }
    }
}

async fn run(cli: Cli) -> Result<(), Error> {
    match cli.command {
        Some(ReceiverCommand::Virtual {
            channel, id, update_interval, max_attempts, max_age, host, port, sim_position, solver,
        }) => {
            let options = live::LiveOptions {
                server: ipc_client::IpcServer { host, port },
                channel,
                receiver_id: id,
                update_interval: Duration::from_secs(update_interval),
                max_attempts,
                max_age: Duration::from_secs(max_age),
                sim_position,
                depth: solver.depth(),
                config: solver.config()?,
            };
            if let Some(text) = solver.describe_sound_speed(&options.config) {
                print!("{text}");
            }
            live::run(options).await?;
        }
        
        Some(ReceiverCommand::Json { json_file, receiver_timestamp, solver }) => {
            println!("{}", position_from_json(&json_file, receiver_timestamp, &solver)?);
        }
        
        Some(ReceiverCommand::EmbeddedDemo) => embedded_positioning_demo()?,
        
        Some(ReceiverCommand::PerformanceDemo) => performance_optimization_demo()?,
        
        Some(ReceiverCommand::AccuracyValidation) => {
            println!("Running comprehensive accuracy validation tests...");
            let validator = accuracy_validation::AccuracyValidator::new().with_trials(200);
            let results = validator.run_validation();
            println!("{}", validator.generate_report(&results));
            if !accuracy_validation::passes(&results) {
                return Err("accuracy validation failed".into());
            }
            println!("Accuracy validation completed successfully!");
        }
        
        Some(ReceiverCommand::MessageParsingDemo) => message_parsing_system_demo(),
        
        Some(ReceiverCommand::TransceiverDemo) => transceiver_communication_demo(),
        
        Some(ReceiverCommand::ErrorHandlingDemo) => error_handling_and_degradation_demo()?,
        
        Some(ReceiverCommand::VirtualReceiverDemo) => virtual_receiver_demo::virtual_receiver_demo()?,
        
        None => {
            // Default behavior - show help
            println!("Use --help to see available commands");
            println!("Examples:");
            println!("  receiver virtual --channel my_channel --sim-position 32.124,45.478,60");
            println!("  receiver json anchors.json 1723111199990");
            println!("  receiver embedded-demo");
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use shared_positioning::geodesy::slant_range_m;
    use shared_positioning::{GeometryIssue, PositioningError};

    const RECEIVER: GeodeticPosition = SAMPLE_POSITION;

    fn anchors(positions: &[(f64, f64, f64)]) -> Vec<Anchor> {
        positions
            .iter()
            .enumerate()
            .map(|(i, &(lat, lon, depth))| {
                let position = GeodeticPosition { latitude: lat, longitude: lon, depth };
                let travel_ms = slant_range_m(&position, &RECEIVER) / 1500.0 * 1000.0;
                Anchor {
                    id: format!("{:03}", i + 1),
                    timestamp: SAMPLE_TIME_MS - travel_ms.round() as u64,
                    position: Position { lat, lon, depth },
                }
            })
            .collect()
    }

    fn position(anchors: &[Anchor], depth: Option<DepthReading>) -> Result<PositionFix, PositioningError> {
        solver::solve(&observe(anchors, SAMPLE_TIME_MS), depth, &SolverConfig::default())
    }

    fn assert_within_accuracy(fix: &PositionFix) {
        let fixed = GeodeticPosition { latitude: fix.latitude, longitude: fix.longitude, depth: RECEIVER.depth };
        assert!(slant_range_m(&fixed, &RECEIVER) <= fix.horizontal_accuracy_m, "{fix:?}");
        if let Some(depth) = fix.depth_m {
            assert!((depth - RECEIVER.depth).abs() <= fix.vertical_accuracy_m, "{fix:?}");
        }
    }

    #[test]
    fn test_trilateration_with_hardcoded_data() {
        let anchors = sample_anchors().unwrap();
        // The sample is what a receiver at the documented position hears
        let expected = self::anchors(
            &anchors.iter().map(|a| (a.position.lat, a.position.lon, a.position.depth)).collect::<Vec<_>>(),
        );
        for (anchor, expected) in anchors.iter().zip(&expected) {
            assert_eq!((&anchor.id, anchor.timestamp), (&expected.id, expected.timestamp));
        }
        let fix = position(&anchors, None).unwrap();
        assert_within_accuracy(&fix);
        // Rounding to 1 ms is worth 0.75 m per range
        assert!(fix.horizontal_accuracy_m < 5.0, "{fix:?}");
        assert!(fix.depth_m.is_some(), "{fix:?}");
        assert!(fix.excluded_anchors.is_empty());
    }

    #[test]
    fn test_trilateration_2() {
        // Anchors at different depths, with a pressure sensor
        let anchors =
            anchors(&[(32.1205, 45.4735, 6.5), (32.1210, 45.4830, 15.0), (32.1280, 45.4825, 25.0), (32.1275, 45.4730, 12.6)]);
        let fix = position(&anchors, Some(DepthReading { depth_m: 60.4, sigma_m: 0.5 })).unwrap();
        assert_within_accuracy(&fix);
        assert!((fix.depth_m.unwrap() - 60.0).abs() < 1.0, "{fix:?}");
    }

    #[test]
    fn test_trilateration_nearly_collinear_anchors() {
        // Everything on one side of the line has a mirror image on the other
        let anchors =
            anchors(&[(32.1200, 45.4700, 0.0), (32.1220, 45.4721, 0.0), (32.1240, 45.4739, 0.0), (32.1260, 45.4760, 0.0)]);
        let error = position(&anchors, None).unwrap_err();
        assert!(
            matches!(error, PositioningError::DegenerateGeometry { geometry_type: GeometryIssue::Collinear, .. }),
            "{error}"
        );
    }

    #[test]
    fn test_trilateration_three_anchors_only() {
        let anchors = anchors(&[(32.1205, 45.4735, 5.0), (32.1210, 45.4830, 10.0), (32.1280, 45.4780, 15.0)]);
        let fix = position(&anchors, Some(DepthReading { depth_m: 59.8, sigma_m: 0.5 })).unwrap();
        assert_within_accuracy(&fix);
        assert_eq!(fix.residuals_m.len(), 3);
    }

    #[test]
    fn observe_uses_signed_travel_times() {
        let mut anchors = anchors(&[(32.1205, 45.4735, 5.0)]);
        anchors[0].timestamp = SAMPLE_TIME_MS + 2;
        let observation = &observe(&anchors, SAMPLE_TIME_MS)[0];
        assert_eq!(observation.travel_time_s, -0.002);
        assert_eq!((observation.id.as_str(), observation.age_s), ("001", 0.0));
    }

    #[test]
    fn fix_description_is_complete() {
        let mut fix = position(&sample_anchors().unwrap(), None).unwrap();
        let text = describe_fix(&fix);
        for expected in ["Position: lat=32.12", "Depth: ", "95 %", "condition number", "HDOP", "VDOP", "redundancy 2", "005 "] {
            assert!(text.contains(expected), "{expected} missing in {text}");
        }
        assert!(!text.contains("not determined") && !text.contains("Excluded"));
        assert!(text.contains(&format!("faulty: {:.1} m\n", fix.single_fault_horizontal_m)), "{text}");
        fix.single_fault_horizontal_m = f64::INFINITY;
        fix.depth_m = None;
        fix.excluded_anchors = vec!["009".to_string()];
        fix.warnings = vec!["careful".to_string()];
        let text = describe_fix(&fix);
        for expected in ["Depth: not determined", "one anchor is faulty: cannot be determined", "Excluded anchors: 009", "Warning: careful"] {
            assert!(text.contains(expected), "{expected} missing in {text}");
        }
    }

    fn json_options(arguments: &[&str]) -> SolverOptions {
        let cli = Cli::try_parse_from(["receiver", "json", "f", "1"].iter().chain(arguments)).unwrap();
        match cli.command {
            Some(ReceiverCommand::Json { solver, .. }) => solver,
            _ => panic!("wrong command"),
        }
    }

    #[test]
    fn solver_options_reach_the_solver() {
        let options = json_options(&[]);
        assert_eq!(options.config().unwrap(), SolverConfig::default());
        assert_eq!(options.depth(), None);
        
        let options = json_options(&["--depth", "12.5", "--sound-speed", "1480"]);
        assert_eq!(options.config().unwrap(), SolverConfig::with_measured_sound_speed(1480.0));
        assert_eq!(options.depth(), Some(DepthReading { depth_m: 12.5, sigma_m: 0.5 }));
        
        let options = json_options(&[
            "--depth", "12.5", "--depth-sigma", "0.2", "--sound-speed-sigma", "5", "--anchor-sigma", "3", "--clock-sigma-ms", "7",
        ]);
        assert_eq!(options.depth().unwrap().sigma_m, 0.2);
        let expected = SolverConfig {
            sound_speed_sigma_mps: 5.0, anchor_sigma_m: 3.0, clock_sigma_s: 0.007, ..SolverConfig::default()
        };
        assert_eq!(options.config().unwrap(), expected);
        
        let expected = SolverConfig { max_receiver_speed_mps: 2.0, ..SolverConfig::default() };
        assert_eq!(json_options(&["--max-speed", "2"]).config().unwrap(), expected);
    }

    #[test]
    fn temperature_and_salinity_give_the_sound_speed() {
        let config = |arguments: &[&str]| json_options(arguments).config().unwrap();
        // Tropical sea water, cold fresh water: values of Mackenzie and of pure water tables
        let warm = config(&["--water-temp", "25", "--salinity", "35"]);
        assert!((warm.sound_speed_mps - 1534.4).abs() < 1.0, "{warm:?}");
        assert!((5.0..15.0).contains(&warm.sound_speed_sigma_mps), "{warm:?}");
        let lake = config(&["--water-temp", "10", "--salinity", "0"]);
        assert!((lake.sound_speed_mps - 1447.3).abs() < 1.0, "{lake:?}");
        
        // Both ways to state the error
        let precise = config(&["--water-temp", "25", "--salinity", "35", "--water-temp-sigma", "0.5"]);
        assert!(precise.sound_speed_sigma_mps < 3.0, "{precise:?}");
        let stated = config(&["--water-temp", "25", "--salinity", "35", "--sound-speed-sigma", "9"]);
        assert_eq!(stated.sound_speed_sigma_mps, 9.0);
        // The pressure raises the speed by 0.8 m/s for a receiver at 100 m
        let deep = config(&["--water-temp", "25", "--salinity", "35", "--depth", "100"]);
        assert!((deep.sound_speed_mps - warm.sound_speed_mps - 0.8).abs() < 1e-9, "{deep:?}");
        
        for bad in [
            &["--water-temp", "25"][..],
            &["--salinity", "35"],
            &["--water-temp-sigma", "1"],
            &["--water-temp", "25", "--salinity", "35", "--sound-speed", "1500"],
            &["--water-temp", "25", "--salinity", "35", "--water-temp-sigma", "1", "--sound-speed-sigma", "4"],
        ] {
            assert!(Cli::try_parse_from(["receiver", "json", "f", "1"].iter().chain(bad)).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn command_line_is_checked() {
        let sim = |text: &str| Cli::try_parse_from(["receiver", "virtual", "--sim-position", text]);
        match sim("-33.5, 151.2,20").unwrap().command {
            Some(ReceiverCommand::Virtual { sim_position, .. }) => assert_eq!(
                sim_position,
                Some(GeodeticPosition { latitude: -33.5, longitude: 151.2, depth: 20.0 })
            ),
            _ => panic!("wrong command"),
        }
        for bad in ["1,2", "1,2,3,4", "a,2,3", "91,0,0", "0,181,0", "0,0,-1", "NaN,0,0"] {
            assert!(sim(bad).is_err(), "{bad}");
        }
        for bad in [["--update-interval", "0"], ["--max-attempts", "0"], ["--max-age", "0"], ["--port", "65536"]] {
            assert!(Cli::try_parse_from(["receiver", "virtual"].iter().chain(&bad)).is_err(), "{bad:?}");
        }
    }

    /// Regression: the default age limit was equal to the default interval, so
    /// beacons were missing whenever a signal was a little late.
    #[test]
    fn default_max_age_bridges_the_default_interval() {
        let Some(ReceiverCommand::Virtual { max_age, solver, .. }) =
            Cli::try_parse_from(["receiver", "virtual"]).unwrap().command
        else {
            panic!("wrong command")
        };
        let beacon = beacon_emulator::EmulatorConfigManager::create_default_beacon_config();
        let interval_s = beacon.transmission.interval_ms / 1000;
        assert!(max_age > interval_s as u64, "{max_age} {interval_s}");
        // Shortly before the next signals the position must still be usable
        let mut observations = observe(&sample_anchors().unwrap(), SAMPLE_TIME_MS);
        observations.iter_mut().for_each(|o| o.age_s = interval_s as f64 + 0.5);
        solver::solve(&observations, None, &solver.config().unwrap()).unwrap();
    }

    #[test]
    fn test_fixed_point_arithmetic() {
        // Test basic fixed-point operations
        let a = FixedPoint32::new(3.5, 16).unwrap();
        let b = FixedPoint32::new(2.25, 16).unwrap();
        
        // Test conversion back to f64
        assert!((a.to_f64() - 3.5).abs() < 1e-4);
        assert!((b.to_f64() - 2.25).abs() < 1e-4);
        
        // Test addition
        let sum = a.add(b).unwrap();
        assert!((sum.to_f64() - 5.75).abs() < 1e-4);
        
        // Test subtraction
        let diff = a.sub(b).unwrap();
        assert!((diff.to_f64() - 1.25).abs() < 1e-4);
        
        // Test multiplication
        let prod = a.mul(b).unwrap();
        assert!((prod.to_f64() - 7.875).abs() < 1e-3); // Allow slightly more error for multiplication
    }

    /// Regression: values out of range used to be replaced by the nearest limit.
    #[test]
    fn fixed_point_refuses_what_it_cannot_hold() {
        // 16 fractional bits leave 15 for the integer part
        assert!(FixedPoint32::new(32767.9, 16).is_some());
        for (value, scale) in [(32768.0, 16), (-32769.0, 16), (f64::NAN, 16), (f64::INFINITY, 0), (0.0, 31)] {
            assert_eq!(FixedPoint32::new(value, scale), None, "{value} {scale}");
        }
        let large = FixedPoint32::new(30000.0, 16).unwrap();
        let negative = FixedPoint32::new(-30000.0, 16).unwrap();
        assert_eq!(large.add(large), None);
        assert_eq!(negative.sub(large), None);
        assert_eq!(large.mul(large), None);
        assert_eq!(large.add(FixedPoint32::new(1.0, 8).unwrap()), None);
    }

    #[test]
    fn test_local_position() {
        let pos = LocalPosition::new(123.456, -78.9, 45.67).unwrap();
        
        // Test conversion to meters
        let (east, north, down) = pos.to_meters();
        assert!((east - 123.456).abs() < 1e-3);
        assert!((north - (-78.9)).abs() < 1e-3);
        assert!((down - 45.67).abs() < 1e-3);
        
        // Test conversion to Vector3
        let vec = pos.to_vector3();
        assert!((vec.x - 123.456).abs() < 1e-3);
        assert!((vec.y - (-78.9)).abs() < 1e-3);
        assert!((vec.z - 45.67).abs() < 1e-3);
        
        assert!(LocalPosition::new(3e6, 0.0, 0.0).is_none());
        assert!(LocalPosition::new(0.0, 0.0, f64::NAN).is_none());
    }

    #[test]
    fn test_compact_anchor_message() {
        let test_timestamp = 1723111199986u64;
        let msg = CompactAnchorMessage::new(
            42,
            test_timestamp,
            32.123456,
            45.476789,
            12.345,
            200
        ).unwrap();
        
        // Test that data is preserved with expected precision
        // Copy values to avoid unaligned access to packed struct
        let anchor_id = msg.anchor_id;
        let quality = msg.quality;
        assert_eq!(anchor_id, 42);
        assert_eq!(msg.get_timestamp(), test_timestamp);
        assert_eq!(quality, 200);
        
        let pos = msg.get_position();
        assert!((pos.lat - 32.123456).abs() < 1e-6);
        assert!((pos.lon - 45.476789).abs() < 1e-6);
        assert!((pos.depth - 12.345).abs() < 1e-3); // mm precision
        
        // Regression: 65.535 m used to be the largest depth, and an anchor
        // at 200 m was stored at that depth
        let deep = CompactAnchorMessage::new(43, 0, -32.0, -45.0, 200.0, 255).unwrap();
        assert_eq!(deep.get_position(), Position { lat: -32.0, lon: -45.0, depth: 200.0 });
        for (lat, lon, depth) in
            [(91.0, 0.0, 0.0), (0.0, -180.1, 0.0), (0.0, 0.0, -0.1), (0.0, 0.0, 11_001.0), (0.0, 0.0, f64::NAN)]
        {
            assert!(CompactAnchorMessage::new(1, 0, lat, lon, depth, 255).is_none(), "{lat} {lon} {depth}");
        }
    }

    #[test]
    fn test_anchor_buffer() {
        let mut buffer: AnchorBuffer<4> = AnchorBuffer::new();
        
        // Test empty buffer
        assert!(buffer.is_empty());
        assert_eq!(buffer.len(), 0);
        
        // Add messages with timestamps that are close to each other
        let base_time = 2000000000u64;
        
        let msg1 = CompactAnchorMessage::new(1, base_time + 1000, 32.0, 45.0, 10.0, 255).unwrap();
        let msg2 = CompactAnchorMessage::new(2, base_time + 2000, 32.1, 45.1, 11.0, 254).unwrap();
        let msg3 = CompactAnchorMessage::new(3, base_time + 3000, 32.2, 45.2, 12.0, 253).unwrap();
        
        buffer.push(msg1);
        buffer.push(msg2);
        buffer.push(msg3);
        
        assert_eq!(buffer.len(), 3);
        assert!(!buffer.is_empty());
        
        // Test getting recent messages
        let current_time = base_time + 4000;
        let recent = buffer.get_recent_messages(5000, current_time);
        let mut count = 0;
        for msg in recent.iter() {
            if msg.is_some() {
                count += 1;
            }
        }
        assert_eq!(count, 3); // All messages should be recent
        
        // Test age filtering - messages older than 1500ms from current_time should be filtered
        // msg1 is 3000ms old, msg2 is 2000ms old, msg3 is 1000ms old
        let recent_strict = buffer.get_recent_messages(1500, current_time);
        let mut count_strict = 0;
        for msg in recent_strict.iter() {
            if msg.is_some() {
                count_strict += 1;
            }
        }
        // Only msg3 (1000ms old) should be within 1500ms threshold
        assert_eq!(count_strict, 1);
        
        // Test circular buffer overflow
        let msg4 = CompactAnchorMessage::new(4, base_time + 4000, 32.3, 45.3, 13.0, 252).unwrap();
        let msg5 = CompactAnchorMessage::new(5, base_time + 5000, 32.4, 45.4, 14.0, 251).unwrap();
        buffer.push(msg4);
        buffer.push(msg5);
        
        assert_eq!(buffer.len(), 4); // Should be at capacity
        
        // Clear buffer
        buffer.clear();
        assert!(buffer.is_empty());
        assert_eq!(buffer.len(), 0);
    }

    #[test]
    fn test_embedded_anchor_config() {
        let config = EmbeddedAnchorConfig::new(123, 32.123, 45.456, 15.5, 1000.0).unwrap();
        
        assert_eq!(config.id, 123);
        assert!(config.enabled);
        assert!((config.get_max_range_m() - 1000.0).abs() < 1e-3);
        
        assert!(EmbeddedAnchorConfig::new(1, 32.0, 45.0, 0.0, -1.0).is_none());
        assert!(EmbeddedAnchorConfig::new(1, 32.0, 45.0, 0.0, 5e6).is_none());
        assert!(EmbeddedAnchorConfig::new(1, 99.0, 45.0, 0.0, 100.0).is_none());
        
        let pos = config.position.get_position();
        assert!((pos.lat - 32.123).abs() < 1e-6);
        assert!((pos.lon - 45.456).abs() < 1e-6);
        assert!((pos.depth - 15.5).abs() < 1e-3);
    }

    #[test]
    fn test_embedded_system_config() {
        let config = EmbeddedSystemConfig::new();
        
        // Test default values
        assert_eq!(config.min_anchors, 3);
        assert_eq!(config.position_timeout_ms, 200);
        assert_eq!(config.max_anchor_age_ms, 5000);
        
        // Test conversions
        assert!((config.get_sound_speed_m_per_s() - 1500.0).abs() < 1e-3);
        assert!((config.get_accuracy_threshold_m() - 2.0).abs() < 1e-3);
    }

    #[test]
    fn test_memory_footprint() {
        use std::mem;
        
        // Test that compact structures are indeed smaller
        let compact_size = mem::size_of::<CompactAnchorMessage>();
        let legacy_anchor_size = mem::size_of::<Anchor>();
        let legacy_position_size = mem::size_of::<Position>();
        
        println!("CompactAnchorMessage size: {} bytes", compact_size);
        println!("Legacy Anchor size: {} bytes", legacy_anchor_size);
        println!("Legacy Position size: {} bytes", legacy_position_size);
        
        // CompactAnchorMessage should be significantly smaller than Anchor + Position
        // CompactAnchorMessage: 2+8+4+4+4+1 = 23 bytes
        // Anchor contains String + u64 + Position (3*f64) = String(24) + 8 + 24 = 56+ bytes
        assert!(compact_size < 32); // Should be much smaller than legacy structures
        
        // Test LocalPosition size
        let local_pos_size = mem::size_of::<LocalPosition>();
        println!("LocalPosition size: {} bytes", local_pos_size);
        assert_eq!(local_pos_size, 12); // 3 * i32 = 12 bytes
        
        // Test FixedPoint32 size
        let fixed_point_size = mem::size_of::<FixedPoint32>();
        println!("FixedPoint32 size: {} bytes", fixed_point_size);
        assert_eq!(fixed_point_size, 8); // i32 + u8 + padding = 8 bytes
    }
} 