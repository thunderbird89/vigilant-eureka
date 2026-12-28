use uuid::Uuid;
use serde::{Serialize, Deserialize, Serializer, Deserializer};
use std::time::{SystemTime, UNIX_EPOCH, Duration};
use tokio::time::interval;
use tokio::sync::mpsc;
use shared_positioning::{
    BeaconConfig,
    GeodeticPosition,
    MessageBuilder,
    BeaconMessageVersion,
    anchor_id_from_uuid,
    unix_time_us,
};
use crate::{
    EmulatorError, 
    VirtualChannel, 
    MovementPattern,
    BeaconLogger,
    LogEntryType,
    LogMetadata,
    movement::{MovementCoordinateTransformer, MovementPatternValidator}
};
use shared_positioning::VirtualMessage;

/// Control messages for beacon lifecycle management
#[derive(Debug)]
enum BeaconControl {
    Stop,
    UpdatePosition(GeodeticPosition),
    UpdateMovementPattern(MovementPattern),
    UpdateConfig(BeaconConfig),
}

/// Virtual beacon that emulates real beacon behavior
pub struct VirtualBeacon {
    id: Uuid,
    config: BeaconConfig,
    position: GeodeticPosition,
    initial_position: GeodeticPosition, // Store initial position for circular movement
    movement_pattern: MovementPattern,
    sequence_number: u16,
    is_running: bool,
    virtual_channel: VirtualChannel,
    stats: VirtualBeaconStats,
    message_builder: MessageBuilder,
    start_time: Option<SystemTime>,
    control_tx: Option<mpsc::UnboundedSender<BeaconControl>>,
    logger: std::sync::Arc<BeaconLogger>,
    channel_name: String,
}

impl VirtualBeacon {
    pub fn new(
        id: Uuid,
        config: BeaconConfig,
        initial_position: GeodeticPosition,
        virtual_channel: VirtualChannel,
    ) -> Result<Self, EmulatorError> {
        let channel_name = virtual_channel.name().to_string();
        Ok(Self {
            id,
            config,
            position: initial_position,
            initial_position,
            movement_pattern: MovementPattern::Stationary,
            sequence_number: 0,
            is_running: false,
            virtual_channel,
            stats: VirtualBeaconStats::new(),
            message_builder: MessageBuilder::new(),
            start_time: None,
            control_tx: None,
            logger: std::sync::Arc::new(BeaconLogger::new()),
            channel_name,
        })
    }
    
    /// Create a new virtual beacon with a shared logger
    pub fn new_with_logger(
        id: Uuid,
        config: BeaconConfig,
        initial_position: GeodeticPosition,
        virtual_channel: VirtualChannel,
        logger: std::sync::Arc<BeaconLogger>,
    ) -> Result<Self, EmulatorError> {
        let channel_name = virtual_channel.name().to_string();
        Ok(Self {
            id,
            config,
            position: initial_position,
            initial_position,
            movement_pattern: MovementPattern::Stationary,
            sequence_number: 0,
            is_running: false,
            virtual_channel,
            stats: VirtualBeaconStats::new(),
            message_builder: MessageBuilder::new(),
            start_time: None,
            control_tx: None,
            logger,
            channel_name,
        })
    }
    
    pub fn id(&self) -> Uuid {
        self.id
    }
    
    pub fn position(&self) -> GeodeticPosition {
        self.position
    }
    
    pub fn is_running(&self) -> bool {
        self.is_running
    }
    
    pub fn get_status(&self) -> VirtualBeaconStatus {
        let uptime = if let Some(start_time) = self.start_time {
            SystemTime::now().duration_since(start_time).unwrap_or_default()
        } else {
            Duration::new(0, 0)
        };
        
        let mut stats = self.stats.clone();
        stats.uptime = uptime;
        
        VirtualBeaconStatus {
            id: self.id,
            position: self.position,
            is_running: self.is_running,
            movement_pattern: self.movement_pattern.clone(),
            stats,
            config: self.config.clone(),
        }
    }
    
    /// Start the virtual beacon transmission loop
    pub async fn start(&mut self) -> Result<tokio::task::JoinHandle<()>, EmulatorError> {
        if self.is_running {
            return Err(EmulatorError::ConfigError("Beacon is already running".to_string()));
        }
        Self::check_interval(&self.config)?;
        
        self.is_running = true;
        self.start_time = Some(SystemTime::now());
        self.sequence_number = 0;
        
        // Create control channel
        let (control_tx, control_rx) = mpsc::unbounded_channel();
        self.control_tx = Some(control_tx);
        
        // Clone necessary data for the async task
        let id = self.id;
        let config = self.config.clone();
        let position = self.position;
        let initial_position = self.initial_position;
        let movement_pattern = self.movement_pattern.clone();
        let virtual_channel = self.virtual_channel.clone();
        let message_builder = MessageBuilder::new();
        let sequence_number = self.sequence_number;
        let stats = self.stats.clone();
        let logger = self.logger.clone();
        let channel_name = self.channel_name.clone();
        
        // Spawn the transmission task
        let task_handle = tokio::spawn(async move {
            Self::transmission_loop(
                id,
                config,
                position,
                initial_position,
                movement_pattern,
                virtual_channel,
                message_builder,
                sequence_number,
                stats,
                control_rx,
                logger,
                channel_name,
            ).await;
        });
        
        Ok(task_handle)
    }
    
    /// Stop the virtual beacon
    pub fn stop(&mut self) -> Result<(), EmulatorError> {
        if !self.is_running {
            return Ok(());
        }
        
        self.is_running = false;
        
        if let Some(control_tx) = &self.control_tx {
            let _ = control_tx.send(BeaconControl::Stop);
        }
        
        self.control_tx = None;
        Ok(())
    }
    
    /// Update beacon position with validation
    pub fn update_position(&mut self, new_position: GeodeticPosition) -> Result<(), EmulatorError> {
        // Validate the new position before setting it
        MovementPatternValidator::validate_position(new_position)?;
        
        self.position = new_position;
        self.initial_position = new_position;
        
        if let Some(control_tx) = &self.control_tx {
            control_tx.send(BeaconControl::UpdatePosition(new_position))
                .map_err(|_| EmulatorError::ChannelError("Failed to send position update".to_string()))?;
        }
        
        Ok(())
    }
    
    /// Set movement pattern with validation
    pub fn set_movement_pattern(&mut self, pattern: MovementPattern) -> Result<(), EmulatorError> {
        // Validate the movement pattern before setting it
        MovementPatternValidator::validate_pattern(&pattern)?;
        
        self.movement_pattern = pattern.clone();
        
        if let Some(control_tx) = &self.control_tx {
            control_tx.send(BeaconControl::UpdateMovementPattern(pattern))
                .map_err(|_| EmulatorError::ChannelError("Failed to send movement pattern update".to_string()))?;
        }
        
        Ok(())
    }
    
    /// The timer of the transmission task panics on an interval of 0.
    pub(crate) fn check_interval(config: &BeaconConfig) -> Result<(), EmulatorError> {
        if config.transmission.interval_ms == 0 {
            return Err(EmulatorError::ConfigError("Transmission interval must not be 0".to_string()));
        }
        Ok(())
    }
    
    /// Update beacon configuration
    pub fn update_config(&mut self, new_config: BeaconConfig) -> Result<(), EmulatorError> {
        Self::check_interval(&new_config)?;
        self.config = new_config.clone();
        
        if let Some(control_tx) = &self.control_tx {
            control_tx.send(BeaconControl::UpdateConfig(new_config))
                .map_err(|_| EmulatorError::ChannelError("Failed to send config update".to_string()))?;
        }
        
        Ok(())
    }
    
    /// Main transmission loop that runs in a separate task
    async fn transmission_loop(
        id: Uuid,
        mut config: BeaconConfig,
        mut position: GeodeticPosition,
        mut initial_position: GeodeticPosition,
        mut movement_pattern: MovementPattern,
        virtual_channel: VirtualChannel,
        message_builder: MessageBuilder,
        mut sequence_number: u16,
        mut stats: VirtualBeaconStats,
        mut control_rx: mpsc::UnboundedReceiver<BeaconControl>,
        logger: std::sync::Arc<BeaconLogger>,
        channel_name: String,
    ) {
        let mut transmission_interval = interval(Duration::from_millis(
            config.transmission.interval_ms as u64
        ));
        let loop_start_time = SystemTime::now();
        let mut last_move = tokio::time::Instant::now();
        
        loop {
            tokio::select! {
                // Handle control messages
                control_msg = control_rx.recv() => {
                    match control_msg {
                        Some(BeaconControl::Stop) => {
                            break;
                        }
                        Some(BeaconControl::UpdatePosition(new_position)) => {
                            position = new_position;
                            initial_position = new_position;
                        }
                        Some(BeaconControl::UpdateMovementPattern(new_pattern)) => {
                            movement_pattern = new_pattern;
                        }
                        Some(BeaconControl::UpdateConfig(new_config)) => {
                            config = new_config;
                            // Update transmission interval
                            transmission_interval = interval(Duration::from_millis(
                                config.transmission.interval_ms as u64
                            ));
                        }
                        None => break, // Channel closed
                    }
                }
                
                // Handle transmission timing
                _ = transmission_interval.tick() => {
                    // Update position based on movement pattern
                    let time_delta_s = last_move.elapsed().as_secs_f64();
                    last_move = tokio::time::Instant::now();
                    position = Self::update_position_from_movement(
                        position,
                        initial_position,
                        &movement_pattern,
                        loop_start_time,
                        time_delta_s,
                    );
                    
                    // Build and transmit message
                    match Self::build_and_transmit_message(
                        &message_builder,
                        id,
                        position,
                        sequence_number,
                        &config,
                        &virtual_channel,
                        &logger,
                        &channel_name,
                        None, // Rate limiter not available in this context
                    ).await {
                        Ok(()) => {
                            stats.messages_sent += 1;
                            stats.last_transmission = Some(SystemTime::now());
                            sequence_number = sequence_number.wrapping_add(1);
                            println!("🔊 Beacon {}: Transmitted message #{} to channel '{}'", 
                                     id, stats.messages_sent, virtual_channel.name());
                        }
                        Err(e) => {
                            stats.transmission_failures += 1;
                            eprintln!("❌ Beacon {}: Transmission failed: {}", id, e);
                            
                            // Log transmission failure
                            let metadata = LogMetadata {
                                channel: channel_name.clone(),
                                message_version: Some(format!("{:?}", config.transmission.message_version)),
                                transmission_interval_ms: Some(config.transmission.interval_ms),
                                movement_pattern: Some(format!("{:?}", movement_pattern)),
                                custom_fields: std::collections::HashMap::new(),
                            };
                            
                            if let Err(log_err) = logger.log_transmission_failure(
                                id,
                                position,
                                e.to_string(),
                                metadata,
                            ).await {
                                eprintln!("Failed to log transmission failure: {}", log_err);
                            }
                        }
                    }
                }
            }
        }
    }
    
    /// Build and transmit a message based on configuration
    async fn build_and_transmit_message(
        message_builder: &MessageBuilder,
        beacon_id: Uuid,
        position: GeodeticPosition,
        sequence_number: u16,
        config: &BeaconConfig,
        virtual_channel: &VirtualChannel,
        logger: &std::sync::Arc<BeaconLogger>,
        channel_name: &str,
        rate_limiter: Option<&crate::performance::RateLimiter>,
    ) -> Result<(), EmulatorError> {
        // Check rate limiting if available
        if let Some(limiter) = rate_limiter {
            match limiter.can_transmit(beacon_id, channel_name).await {
                Ok(true) => {
                    // Transmission allowed, continue
                }
                Err(delay) => {
                    // Rate limited, wait for the specified delay
                    tokio::time::sleep(delay).await;
                }
                Ok(false) => {
                    // Should not happen with current implementation
                    return Err(EmulatorError::ChannelError("Transmission not allowed".to_string()));
                }
            }
        }
        // The one instant of transmission: the message carries it at the resolution of
        // its format, the emulator needs it exactly to model the travel time
        let transmit_time_us = unix_time_us();
        let quality = 255; // Full signal quality for virtual beacons
        let short_id = anchor_id_from_uuid(&beacon_id);
        let message_data = match config.transmission.message_version {
            BeaconMessageVersion::V1 => {
                message_builder.build_v1_message_at(short_id, position, quality, sequence_number, transmit_time_us)
            }
            BeaconMessageVersion::V2 => {
                message_builder.build_v2_message_at(short_id, position, quality, sequence_number, transmit_time_us)
            }
            BeaconMessageVersion::V3 => {
                message_builder.build_v3_message_at(beacon_id, position, quality, sequence_number, transmit_time_us)
            }
            BeaconMessageVersion::V4 => {
                message_builder.build_v4_message(beacon_id, position, quality, sequence_number, transmit_time_us)
            }
        }.map_err(|e| EmulatorError::MessageBuildError(e.to_string()))?;
        
        // Create virtual message
        let virtual_message = VirtualMessage {
            beacon_id,
            timestamp: UNIX_EPOCH + Duration::from_micros(transmit_time_us),
            position,
            message_data,
            signal_quality: quality,
        };
        
        // Transmit to virtual channel
        virtual_channel.broadcast_message(virtual_message.clone()).await?;
        
        // Log the message transmission
        let metadata = LogMetadata {
            channel: channel_name.to_string(),
            message_version: Some(format!("{:?}", config.transmission.message_version)),
            transmission_interval_ms: Some(config.transmission.interval_ms),
            movement_pattern: None, // Will be set by caller if needed
            custom_fields: std::collections::HashMap::new(),
        };
        
        if let Err(e) = logger.log_message_transmission(
            beacon_id,
            position,
            &virtual_message,
            metadata,
        ).await {
            tracing::warn!("Failed to log message transmission: {}", e);
        }
        
        Ok(())
    }
    
    /// Update position based on movement pattern using high-precision coordinate transformations
    fn update_position_from_movement(
        current_position: GeodeticPosition,
        initial_position: GeodeticPosition,
        movement_pattern: &MovementPattern,
        loop_start_time: SystemTime,
        time_delta_s: f64,
    ) -> GeodeticPosition {
        // Validate current position
        if let Err(_) = MovementPatternValidator::validate_position(current_position) {
            // If position is invalid, return current position without movement
            return current_position;
        }
        
        // Validate time delta
        if let Err(_) = MovementPatternValidator::validate_time_delta(time_delta_s) {
            return current_position;
        }
        
        // Create a thread-local coordinate transformer
        thread_local! {
            static TRANSFORMER: std::cell::RefCell<MovementCoordinateTransformer> = 
                std::cell::RefCell::new(MovementCoordinateTransformer::new());
        }
        
        let result = TRANSFORMER.with(|transformer| {
            let mut transformer = transformer.borrow_mut();
            
            match movement_pattern {
                MovementPattern::Stationary => Ok(current_position),
                
                MovementPattern::Linear { speed_m_per_s, bearing_deg } => {
                    transformer.apply_linear_movement(
                        current_position,
                        *speed_m_per_s,
                        *bearing_deg,
                        time_delta_s,
                    )
                }
                
                MovementPattern::Circular { radius_m, period_s } => {
                    let elapsed = SystemTime::now().duration_since(loop_start_time)
                        .unwrap_or_default().as_secs_f64();
                    
                    transformer.apply_circular_movement(
                        initial_position,
                        *radius_m,
                        *period_s,
                        elapsed,
                    )
                }
                
                MovementPattern::Random { max_speed_m_per_s } => {
                    transformer.apply_random_movement(
                        current_position,
                        *max_speed_m_per_s,
                        time_delta_s,
                    )
                }
            }
        });
        
        // Return the new position or current position if there was an error
        result.unwrap_or(current_position)
    }
}

/// Status information for a virtual beacon
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VirtualBeaconStatus {
    pub id: Uuid,
    pub position: GeodeticPosition,
    pub is_running: bool,
    pub movement_pattern: MovementPattern,
    pub stats: VirtualBeaconStats,
    pub config: BeaconConfig,
}

/// Statistics for virtual beacon operation
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VirtualBeaconStats {
    pub messages_sent: u64,
    #[serde(
        serialize_with = "serialize_optional_system_time",
        deserialize_with = "deserialize_optional_system_time"
    )]
    pub last_transmission: Option<SystemTime>,
    pub uptime: Duration,
    pub transmission_failures: u32,
}

impl VirtualBeaconStats {
    pub fn new() -> Self {
        Self {
            messages_sent: 0,
            last_transmission: None,
            uptime: Duration::new(0, 0),
            transmission_failures: 0,
        }
    }
}

// Custom serialization for SystemTime
fn serialize_optional_system_time<S>(
    time: &Option<SystemTime>,
    serializer: S,
) -> Result<S::Ok, S::Error>
where
    S: Serializer,
{
    match time {
        Some(t) => {
            let duration = t.duration_since(UNIX_EPOCH)
                .map_err(serde::ser::Error::custom)?;
            serializer.serialize_some(&duration.as_secs())
        }
        None => serializer.serialize_none(),
    }
}

fn deserialize_optional_system_time<'de, D>(
    deserializer: D,
) -> Result<Option<SystemTime>, D::Error>
where
    D: Deserializer<'de>,
{
    let opt_secs: Option<u64> = Option::deserialize(deserializer)?;
    match opt_secs {
        Some(secs) => {
            let time = UNIX_EPOCH + Duration::from_secs(secs);
            Ok(Some(time))
        }
        None => Ok(None),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use shared_positioning::{BeaconConfig, GeodeticPosition};
    use uuid::Uuid;
    use tokio::time::{sleep, Duration as TokioDuration};
    use crate::{VirtualChannel, MovementPattern};

    fn create_test_beacon_config() -> BeaconConfig {
        BeaconConfig::new(Uuid::new_v4())
    }

    fn create_test_position() -> GeodeticPosition {
        GeodeticPosition {
            latitude: 32.123,
            longitude: 45.476,
            depth: 10.0,
        }
    }

    #[tokio::test]
    async fn test_virtual_beacon_creation() {
        let beacon_id = Uuid::new_v4();
        let config = create_test_beacon_config();
        let position = create_test_position();
        let channel = VirtualChannel::new("test_channel");

        let beacon = VirtualBeacon::new(beacon_id, config, position, channel).unwrap();

        assert_eq!(beacon.id(), beacon_id);
        assert_eq!(beacon.position().latitude, position.latitude);
        assert_eq!(beacon.position().longitude, position.longitude);
        assert_eq!(beacon.position().depth, position.depth);
        assert!(!beacon.is_running());
    }

    #[tokio::test]
    async fn test_virtual_beacon_status() {
        let beacon_id = Uuid::new_v4();
        let config = create_test_beacon_config();
        let position = create_test_position();
        let channel = VirtualChannel::new("test_channel");

        let beacon = VirtualBeacon::new(beacon_id, config, position, channel).unwrap();
        let status = beacon.get_status();

        assert_eq!(status.id, beacon_id);
        assert_eq!(status.position.latitude, position.latitude);
        assert!(!status.is_running);
        assert!(matches!(status.movement_pattern, MovementPattern::Stationary));
        assert_eq!(status.stats.messages_sent, 0);
        assert!(status.stats.last_transmission.is_none());
    }

    #[tokio::test]
    async fn test_virtual_beacon_position_update() {
        let beacon_id = Uuid::new_v4();
        let config = create_test_beacon_config();
        let initial_position = create_test_position();
        let channel = VirtualChannel::new("test_channel");

        let mut beacon = VirtualBeacon::new(beacon_id, config, initial_position, channel).unwrap();

        let new_position = GeodeticPosition {
            latitude: 33.456,
            longitude: 46.789,
            depth: 15.0,
        };

        beacon.update_position(new_position).unwrap();
        assert_eq!(beacon.position().latitude, new_position.latitude);
        assert_eq!(beacon.position().longitude, new_position.longitude);
        assert_eq!(beacon.position().depth, new_position.depth);
    }

    #[tokio::test]
    async fn test_virtual_beacon_movement_pattern_update() {
        let beacon_id = Uuid::new_v4();
        let config = create_test_beacon_config();
        let position = create_test_position();
        let channel = VirtualChannel::new("test_channel");

        let mut beacon = VirtualBeacon::new(beacon_id, config, position, channel).unwrap();

        let linear_pattern = MovementPattern::Linear {
            speed_m_per_s: 1.5,
            bearing_deg: 45.0,
        };

        beacon.set_movement_pattern(linear_pattern.clone()).unwrap();
        let status = beacon.get_status();
        
        match status.movement_pattern {
            MovementPattern::Linear { speed_m_per_s, bearing_deg } => {
                assert_eq!(speed_m_per_s, 1.5);
                assert_eq!(bearing_deg, 45.0);
            }
            _ => panic!("Expected Linear movement pattern"),
        }
    }

    #[tokio::test]
    async fn test_virtual_beacon_start_stop() {
        let beacon_id = Uuid::new_v4();
        let config = create_test_beacon_config();
        let position = create_test_position();
        let channel = VirtualChannel::new("test_channel");

        let mut beacon = VirtualBeacon::new(beacon_id, config, position, channel).unwrap();

        // Test starting beacon
        assert!(!beacon.is_running());
        let task_handle = beacon.start().await.unwrap();
        assert!(beacon.is_running());

        // Let it run for a short time
        sleep(TokioDuration::from_millis(100)).await;

        // Test stopping beacon
        beacon.stop().unwrap();
        assert!(!beacon.is_running());

        // Clean up the task
        task_handle.abort();
    }

    #[tokio::test]
    async fn test_virtual_beacon_message_transmission() {
        let beacon_id = Uuid::new_v4();
        let config = create_test_beacon_config();
        let position = create_test_position();
        let channel = VirtualChannel::new("test_channel");
        let mut receiver = channel.subscribe();

        let mut beacon = VirtualBeacon::new(beacon_id, config, position, channel.clone()).unwrap();

        // Start the beacon
        let task_handle = beacon.start().await.unwrap();

        // Wait for at least one message to be transmitted
        sleep(TokioDuration::from_millis(200)).await;

        // Check if we received a message
        let received_message = tokio::time::timeout(
            TokioDuration::from_millis(100),
            receiver.recv()
        ).await;

        assert!(received_message.is_ok(), "Should have received a message");
        
        let message = received_message.unwrap().unwrap();
        assert_eq!(message.beacon_id, beacon_id);
        assert_eq!(message.position.latitude, position.latitude);
        assert_eq!(message.signal_quality, 255);
        assert!(!message.message_data.is_empty());

        // Stop the beacon
        beacon.stop().unwrap();
        task_handle.abort();

        // Verify message was logged in channel
        let message_count = channel.get_message_count().await;
        assert!(message_count > 0, "Channel should have logged messages");
    }

    async fn first_message(version: BeaconMessageVersion, position: GeodeticPosition) -> VirtualMessage {
        let mut config = create_test_beacon_config();
        config.transmission.message_version = version;
        let channel = VirtualChannel::new("test_channel");
        let mut receiver = channel.subscribe();
        let mut beacon = VirtualBeacon::new(Uuid::from_u128(77), config, position, channel).unwrap();
        beacon.start().await.unwrap();
        tokio::time::timeout(TokioDuration::from_secs(10), receiver.recv()).await
            .expect("no transmission").unwrap()
    }

    // Regression: the message and the emulator used two different instants.
    #[tokio::test]
    async fn message_and_emulator_agree_on_the_transmission_time() {
        for (version, number) in [
            (BeaconMessageVersion::V1, 1),
            (BeaconMessageVersion::V2, 2),
            (BeaconMessageVersion::V3, 3),
            (BeaconMessageVersion::V4, 4),
        ] {
            let before_us = unix_time_us();
            let sent = first_message(version, create_test_position()).await;
            let sent_us = sent.timestamp.duration_since(UNIX_EPOCH).unwrap().as_micros() as u64;
            assert!((before_us..=unix_time_us()).contains(&sent_us));

            let parsed = shared_positioning::MessageParser::new().parse_message(&shared_positioning::RawMessage {
                data: sent.message_data,
                received_at_us: unix_time_us(),
                transceiver_id: 0,
                signal_strength: Some(sent.signal_quality),
            }).unwrap();
            assert_eq!(parsed.message_version, number);
            // The message holds the same instant, cut to the resolution of its format
            let resolution_us = parsed.timestamp_resolution_us();
            assert_eq!(parsed.timestamp_us, sent_us / resolution_us * resolution_us);
        }
    }

    #[tokio::test]
    async fn movement_starts_at_the_configured_position() {
        let position = create_test_position();
        let channel = VirtualChannel::new("test_channel");
        let mut receiver = channel.subscribe();
        let mut beacon =
            VirtualBeacon::new(Uuid::new_v4(), create_test_beacon_config(), position, channel).unwrap();
        beacon.set_movement_pattern(MovementPattern::Linear { speed_m_per_s: 1.0, bearing_deg: 0.0 }).unwrap();
        beacon.start().await.unwrap();
        let sent = tokio::time::timeout(TokioDuration::from_secs(10), receiver.recv()).await.unwrap().unwrap();
        // 1 m/s: up to 1 s of scheduling delay. The whole 3 s interval used to be applied.
        assert!(shared_positioning::geodesy::slant_range_m(&position, &sent.position) < 1.0);
    }

    // Regression: a circling beacon returned to its old circle after a position update.
    #[tokio::test]
    async fn position_update_moves_the_circle() {
        let channel = VirtualChannel::new("test_channel");
        let mut receiver = channel.subscribe();
        let mut config = create_test_beacon_config();
        config.transmission.interval_ms = 20;
        let mut beacon =
            VirtualBeacon::new(Uuid::new_v4(), config, create_test_position(), channel).unwrap();
        beacon.set_movement_pattern(MovementPattern::Circular { radius_m: 50.0, period_s: 60.0 }).unwrap();
        beacon.start().await.unwrap();
        let center = GeodeticPosition { latitude: 33.0, longitude: 46.0, depth: 15.0 };
        beacon.update_position(center).unwrap();

        tokio::time::timeout(TokioDuration::from_secs(10), async {
            // Skip what was sent before the update took effect
            while receiver.recv().await.unwrap().position.depth != center.depth {}
            for _ in 0..3 {
                let position = receiver.recv().await.unwrap().position;
                let radius = shared_positioning::geodesy::slant_range_m(&center, &position);
                assert!((radius - 50.0).abs() < 0.1, "{radius} m from the new center");
            }
        }).await.expect("the update never took effect");
    }

    #[tokio::test]
    async fn test_virtual_beacon_statistics_tracking() {
        let beacon_id = Uuid::new_v4();
        let config = create_test_beacon_config();
        let position = create_test_position();
        let channel = VirtualChannel::new("test_channel");

        let mut beacon = VirtualBeacon::new(beacon_id, config, position, channel).unwrap();

        // Start the beacon
        let task_handle = beacon.start().await.unwrap();

        // Let it run for a short time to send some messages
        sleep(TokioDuration::from_millis(200)).await;

        // Stop the beacon
        beacon.stop().unwrap();

        // Check statistics
        let status = beacon.get_status();
        assert!(status.stats.uptime.as_millis() > 0, "Uptime should be greater than 0");

        task_handle.abort();
    }

    #[tokio::test]
    async fn test_virtual_beacon_config_update() {
        let beacon_id = Uuid::new_v4();
        let config = create_test_beacon_config();
        let position = create_test_position();
        let channel = VirtualChannel::new("test_channel");

        let mut beacon = VirtualBeacon::new(beacon_id, config, position, channel).unwrap();

        let new_config = create_test_beacon_config();
        beacon.update_config(new_config.clone()).unwrap();

        let status = beacon.get_status();
        assert_eq!(status.config.beacon_id, new_config.beacon_id);
    }

    #[tokio::test]
    async fn test_movement_pattern_calculations() {
        // Test stationary movement
        let current_pos = GeodeticPosition {
            latitude: 32.123,
            longitude: 45.476,
            depth: 10.0,
        };
        
        let updated_pos = VirtualBeacon::update_position_from_movement(
            current_pos,
            current_pos,
            &MovementPattern::Stationary,
            std::time::SystemTime::now(),
            1.0,
        );
        
        assert_eq!(updated_pos.latitude, current_pos.latitude);
        assert_eq!(updated_pos.longitude, current_pos.longitude);
        assert_eq!(updated_pos.depth, current_pos.depth);

        // Test linear movement (basic test - just verify it changes position)
        let linear_pattern = MovementPattern::Linear {
            speed_m_per_s: 1.0,
            bearing_deg: 0.0, // North
        };
        
        let updated_pos = VirtualBeacon::update_position_from_movement(
            current_pos,
            current_pos,
            &linear_pattern,
            std::time::SystemTime::now(),
            1.0,
        );
        
        // Should move north (increase latitude)
        assert!(updated_pos.latitude > current_pos.latitude);
        assert_eq!(updated_pos.longitude, current_pos.longitude);
        assert_eq!(updated_pos.depth, current_pos.depth);
    }
}