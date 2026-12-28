use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::SystemTime;
use uuid::Uuid;
use crate::config::validate_transmission_interval;
use tokio::task::JoinHandle;
use tokio::sync::RwLock;
use serde::{Serialize, Deserialize};
use shared_positioning::{
    BeaconConfig,
    BeaconMessageVersion,
    GeodeticPosition,
};
use crate::{
    EmulatorError,
    VirtualBeacon,
    VirtualBeaconStatus,
    VirtualCommunicationSpace,
    ScenarioType,
    ExportFormat,
    MovementPattern,
    IpcServer,
    ipc_server::{validate_sound_speed, DEFAULT_SOUND_SPEED_M_PER_S},
    BeaconLogger,
    LogEntryType,
    LogMetadata,
    LogFilter,
    config::{EmulatorConfigManager, EmulatorBeaconConfig},
    performance::{PerformanceMonitor, PerformanceOptimizer, PerformanceConfig, PerformanceMetrics},
};

/// Persistent beacon data for saving/loading state
#[derive(Serialize, Deserialize, Debug, Clone)]
pub struct PersistentBeaconData {
    pub id: Uuid,
    pub position: GeodeticPosition,
    pub config: BeaconConfig,
    pub movement_pattern: MovementPattern,
    pub intended_running: bool, // Whether the beacon should be running (persistent intent)
    /// Configuration file path if loaded from file
    pub config_file_path: Option<std::path::PathBuf>,
    /// Configuration checksum for integrity verification
    pub config_checksum: Option<String>,
    /// Last configuration update timestamp
    pub config_updated_at: Option<u64>,
}

/// Emulator state that can be persisted
#[derive(Serialize, Deserialize, Debug, Clone)]
pub struct EmulatorState {
    pub beacons: Vec<PersistentBeaconData>,
    pub current_channel: String,
}

/// Main emulator manager that coordinates virtual beacons
pub struct EmulatorManager {
    virtual_beacons: HashMap<Uuid, VirtualBeacon>,
    beacon_tasks: HashMap<Uuid, JoinHandle<()>>,
    communication_space: Arc<RwLock<VirtualCommunicationSpace>>,
    current_channel: String,
    state_file_path: PathBuf,
    ipc_server: Option<IpcServer>,
    sound_speed_m_per_s: f64,
    config_manager: EmulatorConfigManager,
    logger: Arc<BeaconLogger>,
    performance_monitor: Arc<PerformanceMonitor>,
    performance_optimizer: Arc<PerformanceOptimizer>,
}

impl EmulatorManager {
    pub fn new(channel_name: &str) -> Self {
        let communication_space = Arc::new(RwLock::new(VirtualCommunicationSpace::new()));
        let current_channel = channel_name.to_string();
        let state_file_path = Self::get_default_state_file_path();
        let config_manager = EmulatorConfigManager::new();
        let logger = Arc::new(BeaconLogger::new());
        let performance_monitor = Arc::new(PerformanceMonitor::new());
        let performance_optimizer = Arc::new(PerformanceOptimizer::new(performance_monitor.clone()));
        
        Self {
            virtual_beacons: HashMap::new(),
            beacon_tasks: HashMap::new(),
            communication_space,
            current_channel,
            state_file_path,
            ipc_server: None,
            sound_speed_m_per_s: DEFAULT_SOUND_SPEED_M_PER_S,
            config_manager,
            logger,
            performance_monitor,
            performance_optimizer,
        }
    }
    
    /// Create a new emulator manager and load existing state
    pub async fn new_with_persistence(channel_name: &str) -> Result<Self, EmulatorError> {
        let mut manager = Self::new(channel_name);
        manager.load_state().await?;
        Ok(manager)
    }
    
    /// Get the default state file path
    pub fn get_default_state_file_path() -> PathBuf {
        PathBuf::from("data/emulator_state.json")
    }
    
    /// Set a custom state file path
    pub fn set_state_file_path(&mut self, path: PathBuf) {
        self.state_file_path = path;
    }
    
    /// Get the current state file path
    pub fn get_state_file_path(&self) -> &PathBuf {
        &self.state_file_path
    }
    
    /// Create a new virtual beacon with optional configuration
    pub async fn create_beacon(
        &mut self,
        id: Option<Uuid>,
        position: GeodeticPosition,
        config: Option<BeaconConfig>,
    ) -> Result<Uuid, EmulatorError> {
        let beacon_id = id.unwrap_or_else(Uuid::new_v4);
        
        if self.virtual_beacons.contains_key(&beacon_id) {
            return Err(EmulatorError::BeaconExists(beacon_id));
        }
        
        let beacon_config = config.unwrap_or_else(|| {
            // Create default config for emulator
            let mut default_config = self.create_default_beacon_config();
            default_config.beacon_id = beacon_id;
            default_config
        });
        VirtualBeacon::check_interval(&beacon_config)?;
        
        let virtual_channel = {
            let mut comm_space = self.communication_space.write().await;
            comm_space.get_or_create_channel(&self.current_channel)
        };
        
        let virtual_beacon = VirtualBeacon::new_with_logger(
            beacon_id,
            beacon_config.clone(),
            position,
            virtual_channel,
            self.logger.clone(),
        )?;
        
        self.virtual_beacons.insert(beacon_id, virtual_beacon);
        
        // Log beacon creation
        let metadata = LogMetadata {
            channel: self.current_channel.clone(),
            message_version: Some(format!("{:?}", beacon_config.transmission.message_version)),
            transmission_interval_ms: Some(beacon_config.transmission.interval_ms),
            movement_pattern: Some("Stationary".to_string()),
            custom_fields: std::collections::HashMap::new(),
        };
        
        if let Err(e) = self.logger.log_event(
            beacon_id,
            LogEntryType::BeaconCreated,
            position,
            255,
            metadata,
        ).await {
            tracing::warn!("Failed to log beacon creation: {}", e);
        }
        
        // Save state after creating beacon
        if let Err(e) = self.save_state().await {
            eprintln!("Warning: Failed to save state after creating beacon: {}", e);
        }
        
        Ok(beacon_id)
    }
    
    /// Configuration for a new beacon: the file if there is one, else the emulator
    /// defaults, with the explicitly given options on top
    pub async fn build_beacon_config(
        &self,
        id: Option<Uuid>,
        config_path: Option<&Path>,
        interval_ms: Option<u32>,
        version: Option<BeaconMessageVersion>,
    ) -> Result<BeaconConfig, EmulatorError> {
        let mut config = match config_path {
            Some(path) => self.load_beacon_config(path).await?,
            None => self.create_default_beacon_config(),
        };
        if let Some(id) = id {
            config.beacon_id = id;
        }
        if let Some(interval_ms) = interval_ms {
            config.transmission.interval_ms = interval_ms;
        }
        if let Some(version) = version {
            config.transmission.message_version = version;
        }
        Ok(config)
    }
    
    /// Create a new virtual beacon from a configuration file
    pub async fn create_beacon_from_config(
        &mut self,
        id: Option<Uuid>,
        position: GeodeticPosition,
        config_path: &Path,
    ) -> Result<Uuid, EmulatorError> {
        let config = self.load_beacon_config(config_path).await?;
        self.create_beacon(id, position, Some(config)).await
    }
    
    /// Create a new virtual beacon from an emulator configuration file
    pub async fn create_beacon_from_emulator_config(
        &mut self,
        config_path: &Path,
    ) -> Result<Uuid, EmulatorError> {
        let emulator_config = self.load_emulator_beacon_config(config_path).await?;
        
        // Use the beacon ID from the config or generate a new one
        let beacon_id = if emulator_config.beacon_config.beacon_id.is_nil() {
            Uuid::new_v4()
        } else {
            emulator_config.beacon_config.beacon_id
        };
        
        // Create the beacon
        let created_id = self.create_beacon(
            Some(beacon_id),
            emulator_config.initial_position,
            Some(emulator_config.beacon_config),
        ).await?;
        
        // Set the movement pattern
        self.update_beacon_movement_pattern(created_id, emulator_config.movement_pattern).await?;
        
        // Auto-start if configured
        if emulator_config.auto_start {
            self.start_beacon(created_id).await?;
        }
        
        Ok(created_id)
    }
    
    /// Start a virtual beacon by ID
    pub async fn start_beacon(&mut self, id: Uuid) -> Result<(), EmulatorError> {
        if let Some(beacon) = self.virtual_beacons.get_mut(&id) {
            if beacon.is_running() {
                return Err(EmulatorError::ConfigError(
                    format!("Beacon {} is already running", id)
                ));
            }
            
            let task_handle = beacon.start().await?;
            self.beacon_tasks.insert(id, task_handle);
            
            // Log beacon start
            let status = beacon.get_status();
            let metadata = LogMetadata {
                channel: self.current_channel.clone(),
                message_version: Some(format!("{:?}", status.config.transmission.message_version)),
                transmission_interval_ms: Some(status.config.transmission.interval_ms),
                movement_pattern: Some(format!("{:?}", status.movement_pattern)),
                custom_fields: std::collections::HashMap::new(),
            };
            
            if let Err(e) = self.logger.log_event(
                id,
                LogEntryType::BeaconStarted,
                status.position,
                255,
                metadata,
            ).await {
                tracing::warn!("Failed to log beacon start: {}", e);
            }
            
            // Save state after starting beacon
            if let Err(e) = self.save_state().await {
                eprintln!("Warning: Failed to save state after starting beacon: {}", e);
            }
            
            Ok(())
        } else {
            Err(EmulatorError::BeaconNotFound(id))
        }
    }
    
    /// Start all virtual beacons that are not running yet. Returns those it started.
    pub async fn start_all_beacons(&mut self) -> Result<Vec<Uuid>, EmulatorError> {
        let beacon_ids: Vec<Uuid> =
            self.virtual_beacons.iter().filter(|(_, beacon)| !beacon.is_running()).map(|(id, _)| *id).collect();
        let mut started_beacons = Vec::new();
        let mut errors = Vec::new();
        
        for id in beacon_ids {
            match self.start_beacon(id).await {
                Ok(()) => started_beacons.push(id),
                Err(e) => errors.push((id, e)),
            }
        }
        
        if !errors.is_empty() {
            // Log errors but don't fail completely if some beacons started
            for (id, error) in errors {
                eprintln!("Failed to start beacon {}: {}", id, error);
            }
        }
        
        Ok(started_beacons)
    }
    
    /// Stop a virtual beacon by ID
    pub async fn stop_beacon(&mut self, id: Uuid) -> Result<(), EmulatorError> {
        if let Some(beacon) = self.virtual_beacons.get_mut(&id) {
            let status = beacon.get_status();
            beacon.stop()?;
            
            // Wait for task to complete gracefully, then remove it
            if let Some(task) = self.beacon_tasks.remove(&id) {
                // Give the task a moment to shut down gracefully
                tokio::time::timeout(
                    std::time::Duration::from_millis(100),
                    task
                ).await.ok(); // Ignore timeout errors
            }
            
            // Log beacon stop
            let metadata = LogMetadata {
                channel: self.current_channel.clone(),
                message_version: Some(format!("{:?}", status.config.transmission.message_version)),
                transmission_interval_ms: Some(status.config.transmission.interval_ms),
                movement_pattern: Some(format!("{:?}", status.movement_pattern)),
                custom_fields: std::collections::HashMap::new(),
            };
            
            if let Err(e) = self.logger.log_event(
                id,
                LogEntryType::BeaconStopped,
                status.position,
                255,
                metadata,
            ).await {
                tracing::warn!("Failed to log beacon stop: {}", e);
            }
            
            // Save state after stopping beacon
            if let Err(e) = self.save_state().await {
                eprintln!("Warning: Failed to save state after stopping beacon: {}", e);
            }
            
            Ok(())
        } else {
            Err(EmulatorError::BeaconNotFound(id))
        }
    }
    
    /// Remove a stopped beacon from the registry
    pub async fn remove_beacon(&mut self, id: Uuid) -> Result<(), EmulatorError> {
        if let Some(beacon) = self.virtual_beacons.get(&id) {
            if beacon.is_running() {
                return Err(EmulatorError::ConfigError(
                    format!("Cannot remove running beacon {}. Stop it first.", id)
                ));
            }
        }
        
        if let Some(beacon) = self.virtual_beacons.remove(&id) {
            let status = beacon.get_status();
            
            // Ensure task is cleaned up
            if let Some(task) = self.beacon_tasks.remove(&id) {
                task.abort();
            }
            
            // Log beacon removal
            let metadata = LogMetadata {
                channel: self.current_channel.clone(),
                message_version: Some(format!("{:?}", status.config.transmission.message_version)),
                transmission_interval_ms: Some(status.config.transmission.interval_ms),
                movement_pattern: Some(format!("{:?}", status.movement_pattern)),
                custom_fields: std::collections::HashMap::new(),
            };
            
            if let Err(e) = self.logger.log_event(
                id,
                LogEntryType::BeaconRemoved,
                status.position,
                255,
                metadata,
            ).await {
                tracing::warn!("Failed to log beacon removal: {}", e);
            }
            
            // Save state after removing beacon
            if let Err(e) = self.save_state().await {
                eprintln!("Warning: Failed to save state after removing beacon: {}", e);
            }
            
            Ok(())
        } else {
            Err(EmulatorError::BeaconNotFound(id))
        }
    }
    
    /// Stop all virtual beacons
    pub async fn stop_all_beacons(&mut self) -> Result<Vec<Uuid>, EmulatorError> {
        let beacon_ids: Vec<Uuid> = self.virtual_beacons.keys().cloned().collect();
        let mut stopped_beacons = Vec::new();
        let mut errors = Vec::new();
        
        for id in beacon_ids {
            match self.stop_beacon(id).await {
                Ok(()) => stopped_beacons.push(id),
                Err(e) => errors.push((id, e)),
            }
        }
        
        if !errors.is_empty() {
            // Log errors but don't fail completely if some beacons stopped
            for (id, error) in errors {
                eprintln!("Failed to stop beacon {}: {}", id, error);
            }
        }
        
        Ok(stopped_beacons)
    }
    
    /// Shutdown the emulator manager and clean up all resources
    pub async fn shutdown(&mut self) -> Result<(), EmulatorError> {
        // Stop all beacons
        let _ = self.stop_all_beacons().await;
        
        // Wait a bit for graceful shutdown
        tokio::time::sleep(std::time::Duration::from_millis(100)).await;
        
        // Force abort any remaining tasks
        for (id, task) in self.beacon_tasks.drain() {
            task.abort();
            eprintln!("Force aborted task for beacon {}", id);
        }
        
        // Clear beacon registry
        self.virtual_beacons.clear();
        
        Ok(())
    }
    
    /// List all virtual beacons with their current status
    pub fn list_beacons(&self) -> Vec<VirtualBeaconStatus> {
        self.virtual_beacons.values()
            .map(|beacon| beacon.get_status())
            .collect()
    }
    
    /// Get status of a specific beacon
    pub fn get_beacon_status(&self, id: Uuid) -> Result<VirtualBeaconStatus, EmulatorError> {
        if let Some(beacon) = self.virtual_beacons.get(&id) {
            Ok(beacon.get_status())
        } else {
            Err(EmulatorError::BeaconNotFound(id))
        }
    }
    
    /// Get count of active (running) beacons
    pub fn get_active_beacon_count(&self) -> usize {
        self.virtual_beacons.values()
            .filter(|beacon| beacon.is_running())
            .count()
    }
    
    /// Get count of total beacons
    pub fn get_total_beacon_count(&self) -> usize {
        self.virtual_beacons.len()
    }
    
    /// Check if a beacon exists
    pub fn beacon_exists(&self, id: Uuid) -> bool {
        self.virtual_beacons.contains_key(&id)
    }
    
    /// Update beacon position
    pub async fn update_beacon_position(
        &mut self,
        id: Uuid,
        position: GeodeticPosition,
    ) -> Result<(), EmulatorError> {
        if let Some(beacon) = self.virtual_beacons.get_mut(&id) {
            let old_status = beacon.get_status();
            beacon.update_position(position)?;
            
            // Log position update
            let metadata = LogMetadata {
                channel: self.current_channel.clone(),
                message_version: Some(format!("{:?}", old_status.config.transmission.message_version)),
                transmission_interval_ms: Some(old_status.config.transmission.interval_ms),
                movement_pattern: Some(format!("{:?}", old_status.movement_pattern)),
                custom_fields: std::collections::HashMap::new(),
            };
            
            if let Err(e) = self.logger.log_event(
                id,
                LogEntryType::PositionUpdated { old_position: old_status.position },
                position,
                255,
                metadata,
            ).await {
                tracing::warn!("Failed to log position update: {}", e);
            }
            
            // Save state after updating the position
            if let Err(e) = self.save_state().await {
                eprintln!("Warning: Failed to save state after updating the position: {}", e);
            }
            
            Ok(())
        } else {
            Err(EmulatorError::BeaconNotFound(id))
        }
    }
    
    /// Update beacon configuration
    pub async fn update_beacon_config(
        &mut self,
        id: Uuid,
        config: BeaconConfig,
    ) -> Result<(), EmulatorError> {
        if let Some(beacon) = self.virtual_beacons.get_mut(&id) {
            beacon.update_config(config)?;
            
            // Save state after updating the configuration
            if let Err(e) = self.save_state().await {
                eprintln!("Warning: Failed to save state after updating the configuration: {}", e);
            }
            
            Ok(())
        } else {
            Err(EmulatorError::BeaconNotFound(id))
        }
    }
    
    /// Update beacon movement pattern
    pub async fn update_beacon_movement_pattern(
        &mut self,
        id: Uuid,
        pattern: crate::MovementPattern,
    ) -> Result<(), EmulatorError> {
        if let Some(beacon) = self.virtual_beacons.get_mut(&id) {
            let status = beacon.get_status();
            beacon.set_movement_pattern(pattern.clone())?;
            
            // Log movement pattern change
            let metadata = LogMetadata {
                channel: self.current_channel.clone(),
                message_version: Some(format!("{:?}", status.config.transmission.message_version)),
                transmission_interval_ms: Some(status.config.transmission.interval_ms),
                movement_pattern: Some(format!("{:?}", pattern)),
                custom_fields: std::collections::HashMap::new(),
            };
            
            if let Err(e) = self.logger.log_event(
                id,
                LogEntryType::MovementPatternChanged,
                status.position,
                255,
                metadata,
            ).await {
                tracing::warn!("Failed to log movement pattern change: {}", e);
            }
            
            // Save state after changing the movement pattern
            if let Err(e) = self.save_state().await {
                eprintln!("Warning: Failed to save state after changing the movement pattern: {}", e);
            }
            
            Ok(())
        } else {
            Err(EmulatorError::BeaconNotFound(id))
        }
    }
    
    /// Create a scenario whose beacons transmit every 5 seconds
    pub async fn create_scenario(
        &mut self,
        scenario_type: ScenarioType,
        count: usize,
        spacing: f64,
        center: GeodeticPosition,
    ) -> Result<Vec<Uuid>, EmulatorError> {
        self.create_scenario_with_interval(scenario_type, count, spacing, center, 5000).await
    }
    
    /// Create a scenario with the given transmission interval
    pub async fn create_scenario_with_interval(
        &mut self,
        scenario_type: ScenarioType,
        count: usize,
        spacing: f64,
        center: GeodeticPosition,
        interval_ms: u32,
    ) -> Result<Vec<Uuid>, EmulatorError> {
        use crate::scenario::{generate_scenario_positions, validate_scenario_parameters};
        
        // Validate scenario parameters
        validate_scenario_parameters(&scenario_type, count, spacing)?;
        validate_transmission_interval(interval_ms)?;
        
        // Generate beacon positions
        let positions = generate_scenario_positions(&scenario_type, count, spacing, &center)?;
        
        let mut beacon_ids = Vec::new();
        
        // Get virtual channel for beacons
        let virtual_channel = {
            let mut comm_space = self.communication_space.write().await;
            comm_space.get_or_create_channel(&self.current_channel)
        };
        
        // Create beacons at generated positions
        for (index, position) in positions.into_iter().enumerate() {
            // Generate a descriptive beacon ID based on scenario
            let beacon_id = uuid::Uuid::new_v4();
            
            // Create default configuration for scenario beacons
            let mut config = shared_positioning::BeaconConfig::new(beacon_id);
            
            // Configure transmission settings for scenario testing
            config.transmission.interval_ms = interval_ms;
            config.transmission.message_version = BeaconMessageVersion::V4;
            config.transmission.power_level = 255; // Full power for testing
            config.transmission.max_retries = 3;
            config.transmission.retry_delay_ms = 1000;
            
            // Configure power settings for emulation (disable power saving features)
            config.power.charging_enabled = false;
            config.power.solar_charging_enabled = false;
            config.power.power_modes.power_save_transmission_multiplier = 1.0; // No power saving
            
            // Create the virtual beacon
            let virtual_beacon = VirtualBeacon::new_with_logger(
                beacon_id,
                config,
                position,
                virtual_channel.clone(),
                self.logger.clone(),
            )?;
            
            // Add to registry
            self.virtual_beacons.insert(beacon_id, virtual_beacon);
            beacon_ids.push(beacon_id);
            
            tracing::info!(
                "Created scenario beacon {} ({}/{}) at position {:.6}, {:.6}, {:.1}m for {} scenario",
                beacon_id,
                index + 1,
                count,
                position.latitude,
                position.longitude,
                position.depth,
                scenario_type
            );
        }
        
        tracing::info!(
            "Successfully created {} scenario with {} beacons (spacing: {:.1}m)",
            scenario_type,
            beacon_ids.len(),
            spacing
        );
        
        // Save state after creating the scenario
        if let Err(e) = self.save_state().await {
            eprintln!("Warning: Failed to save state after creating scenario: {}", e);
        }
        
        Ok(beacon_ids)
    }
    
    pub async fn export_logs(
        &self,
        output_path: &std::path::Path,
        format: ExportFormat,
        duration_s: u64,
        all_time: bool,
        beacon_id: Option<Uuid>,
        include_messages: bool,
    ) -> Result<usize, EmulatorError> {
        use crate::export::export_beacon_data;
        
        // Create filter based on parameters
        let filter = if all_time {
            LogFilter {
                beacon_id,
                ..Default::default()
            }
        } else {
            let since = std::time::SystemTime::now() - std::time::Duration::from_secs(duration_s);
            LogFilter {
                beacon_id,
                start_time: Some(since),
                ..Default::default()
            }
        };
        
        // Get current beacon status
        let beacon_status = if let Some(id) = beacon_id {
            if self.beacon_exists(id) {
                vec![self.get_beacon_status(id)?]
            } else {
                vec![]
            }
        } else {
            self.list_beacons()
        };
        
        // Export the data
        export_beacon_data(
            &self.logger,
            &beacon_status,
            output_path,
            format,
            filter,
            include_messages,
        ).await
    }
    
    /// Load beacon configuration from a file with automatic format detection and validation
    pub async fn load_beacon_config(&self, config_path: &Path) -> Result<BeaconConfig, EmulatorError> {
        self.config_manager.load_beacon_config(config_path).await
    }
    
    /// Load emulator-specific beacon configuration with extended metadata
    pub async fn load_emulator_beacon_config(&self, config_path: &Path) -> Result<EmulatorBeaconConfig, EmulatorError> {
        self.config_manager.load_emulator_beacon_config(config_path).await
    }
    
    /// Save beacon configuration to a file
    pub async fn save_beacon_config(&self, config: &BeaconConfig, config_path: &Path) -> Result<(), EmulatorError> {
        self.config_manager.save_beacon_config(config, config_path).await
    }
    
    /// Save emulator-specific beacon configuration
    pub async fn save_emulator_beacon_config(&self, config: &EmulatorBeaconConfig, config_path: &Path) -> Result<(), EmulatorError> {
        self.config_manager.save_emulator_beacon_config(config, config_path).await
    }
    
    /// Create a default beacon configuration template for emulator use
    pub fn create_default_beacon_config(&self) -> BeaconConfig {
        EmulatorConfigManager::create_default_beacon_config()
    }
    
    /// Create a default emulator beacon configuration
    pub fn create_default_emulator_config(&self, beacon_id: Option<Uuid>, position: GeodeticPosition) -> EmulatorBeaconConfig {
        EmulatorConfigManager::create_default_emulator_config(beacon_id, position)
    }
    
    /// Validate beacon configuration for emulator use
    pub fn validate_emulator_config(&self, config: &BeaconConfig) -> Result<(), EmulatorError> {
        self.config_manager.validate_emulator_config(config)
    }
    
    /// Validate emulator-specific configuration
    pub fn validate_emulator_specific_config(&self, config: &EmulatorBeaconConfig) -> Result<(), EmulatorError> {
        self.config_manager.validate_emulator_specific_config(config)
    }
    
    /// Generate configuration template files. Returns the path of the written file.
    pub async fn generate_config_template(&self, template_path: &Path, format: crate::config::ConfigFormat) -> Result<PathBuf, EmulatorError> {
        self.config_manager.generate_config_template(template_path, format).await
    }
    
    /// Generate emulator configuration template. Returns the path of the written file.
    pub async fn generate_emulator_config_template(&self, template_path: &Path, position: GeodeticPosition, format: crate::config::ConfigFormat) -> Result<PathBuf, EmulatorError> {
        self.config_manager.generate_emulator_config_template(template_path, position, format).await
    }
    
    /// Get current communication channel name
    pub fn get_current_channel(&self) -> &str {
        &self.current_channel
    }
    
    /// Switch to a different communication channel
    pub fn set_current_channel(&mut self, channel_name: &str) {
        self.current_channel = channel_name.to_string();
    }
    
    /// Get communication space reference for advanced operations
    pub fn get_communication_space(&self) -> Arc<RwLock<VirtualCommunicationSpace>> {
        self.communication_space.clone()
    }
    
    /// Save current emulator state to file
    pub async fn save_state(&self) -> Result<(), EmulatorError> {
        let mut beacon_data = Vec::new();
        
        for (id, beacon) in &self.virtual_beacons {
            let status = beacon.get_status();
            beacon_data.push(PersistentBeaconData {
                id: *id,
                position: status.position,
                config: status.config.clone(),
                movement_pattern: status.movement_pattern,
                intended_running: status.is_running,
                config_file_path: None, // TODO: Track config file path if loaded from file
                config_checksum: None, // TODO: Calculate config checksum
                config_updated_at: Some(std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .unwrap()
                    .as_secs()),
            });
        }
        
        let state = EmulatorState {
            beacons: beacon_data,
            current_channel: self.current_channel.clone(),
        };
        
        // Ensure the data directory exists
        if let Some(parent) = self.state_file_path.parent() {
            tokio::fs::create_dir_all(parent).await?;
        }
        
        let json = serde_json::to_string_pretty(&state)?;
        tokio::fs::write(&self.state_file_path, json).await?;
        
        Ok(())
    }
    
    /// Load emulator state from file
    pub async fn load_state(&mut self) -> Result<(), EmulatorError> {
        if !self.state_file_path.exists() {
            // No state file exists, start with empty state
            return Ok(());
        }
        
        let json = tokio::fs::read_to_string(&self.state_file_path).await?;
        let state: EmulatorState = serde_json::from_str(&json)?;
        
        // Set channel from saved state
        self.current_channel = state.current_channel;
        
        // Starting a beacon saves the state, so recreate all of them first
        let mut intended_running = Vec::new();
        
        // Recreate beacons from saved state
        for beacon_data in state.beacons {
            let virtual_channel = {
                let mut comm_space = self.communication_space.write().await;
                comm_space.get_or_create_channel(&self.current_channel)
            };
            
            let mut virtual_beacon = VirtualBeacon::new_with_logger(
                beacon_data.id,
                beacon_data.config,
                beacon_data.position,
                virtual_channel,
                self.logger.clone(),
            )?;
            
            // Set movement pattern
            virtual_beacon.set_movement_pattern(beacon_data.movement_pattern)?;
            
            self.virtual_beacons.insert(beacon_data.id, virtual_beacon);
            
            if beacon_data.intended_running {
                intended_running.push(beacon_data.id);
            }
        }
        
        for id in intended_running {
            if let Err(e) = self.start_beacon(id).await {
                eprintln!("Warning: Failed to restart beacon {}: {}", id, e);
            }
        }
        
        Ok(())
    }
    
    /// Clear all state and delete state file
    pub async fn clear_state(&mut self) -> Result<(), EmulatorError> {
        // Stop and remove all beacons
        self.shutdown().await?;
        
        // Delete state file if it exists
        if self.state_file_path.exists() {
            tokio::fs::remove_file(&self.state_file_path).await?;
        }
        
        Ok(())
    }
    
    /// Get statistics about the emulator manager
    pub async fn get_manager_stats(&self) -> EmulatorManagerStats {
        let running_beacons = self.get_active_beacon_count();
        let total_beacons = self.get_total_beacon_count();
        let channels = {
            let comm_space = self.communication_space.read().await;
            comm_space.list_channels()
        };
        
        // Update performance monitor with current counts
        self.performance_monitor.update_beacon_count(running_beacons).await;
        self.performance_monitor.update_channel_count(channels.len()).await;
        
        // Update channel queue depths
        let mut queue_depths = HashMap::new();
        {
            let comm_space = self.communication_space.read().await;
            for channel_name in &channels {
                if let Some(channel) = comm_space.get_channel(channel_name) {
                    let count = channel.get_message_count().await;
                    queue_depths.insert(channel_name.clone(), count);
                }
            }
        }
        self.performance_monitor.update_channel_queue_depths(queue_depths).await;
        
        EmulatorManagerStats {
            total_beacons,
            running_beacons,
            stopped_beacons: total_beacons - running_beacons,
            active_channels: channels.len(),
            current_channel: self.current_channel.clone(),
            channel_names: channels,
        }
    }
    
    /// Set the sound speed used to model travel time. Call it before `start_ipc_server`.
    pub fn set_sound_speed(&mut self, speed_m_per_s: f64) -> Result<(), EmulatorError> {
        self.sound_speed_m_per_s = validate_sound_speed(speed_m_per_s)?;
        Ok(())
    }
    
    /// Start the IPC server for cross-platform communication. With port 0 the system
    /// picks a free one, see `get_ipc_server_port`.
    pub async fn start_ipc_server(&mut self, port: Option<u16>) -> Result<(), EmulatorError> {
        if self.ipc_server.is_some() {
            return Err(EmulatorError::ConfigError("IPC server is already running".to_string()));
        }
        
        // Create IPC server with shared communication space
        let mut ipc_server = IpcServer::new_with_shared_communication_space(
            port, 
            self.communication_space.clone()
        ).with_sound_speed(self.sound_speed_m_per_s)?;
        
        // Start the IPC server
        ipc_server.start().await?;
        
        println!("IPC server started on port {}", ipc_server.port());
        self.ipc_server = Some(ipc_server);
        
        Ok(())
    }
    
    /// Stop the IPC server
    pub async fn stop_ipc_server(&mut self) -> Result<(), EmulatorError> {
        if let Some(ipc_server) = self.ipc_server.take() {
            ipc_server.shutdown().await?;
            println!("IPC server stopped");
        }
        Ok(())
    }
    
    /// Check if IPC server is running
    pub fn is_ipc_server_running(&self) -> bool {
        self.ipc_server.is_some()
    }
    
    /// Get IPC server port (if running)
    pub fn get_ipc_server_port(&self) -> Option<u16> {
        self.ipc_server.as_ref().map(|server| server.port())
    }
    
    /// Get reference to the beacon logger
    pub fn get_logger(&self) -> Arc<BeaconLogger> {
        self.logger.clone()
    }
    
    /// Get logging statistics
    pub async fn get_logging_stats(&self) -> crate::LoggingStats {
        self.logger.get_stats().await
    }
    
    /// Clear all log entries
    pub async fn clear_logs(&self) -> Result<(), EmulatorError> {
        self.logger.clear_logs().await;
        Ok(())
    }
    
    /// Get performance metrics
    pub async fn get_performance_metrics(&self) -> PerformanceMetrics {
        // Update current counts before getting metrics
        let running_beacons = self.get_active_beacon_count();
        let channels = {
            let comm_space = self.communication_space.read().await;
            comm_space.list_channels()
        };
        
        self.performance_monitor.update_beacon_count(running_beacons).await;
        self.performance_monitor.update_channel_count(channels.len()).await;
        
        self.performance_monitor.get_metrics().await
    }
    
    /// Get performance optimizer
    pub fn get_performance_optimizer(&self) -> Arc<PerformanceOptimizer> {
        self.performance_optimizer.clone()
    }
    
    /// Get performance monitor
    pub fn get_performance_monitor(&self) -> Arc<PerformanceMonitor> {
        self.performance_monitor.clone()
    }
    
    /// Update performance configuration
    pub async fn update_performance_config(&self, config: PerformanceConfig) -> Result<(), EmulatorError> {
        self.performance_optimizer.update_config(config).await;
        Ok(())
    }
    
    /// Get performance configuration
    pub async fn get_performance_config(&self) -> PerformanceConfig {
        self.performance_optimizer.get_config().await
    }
    
    /// Run performance optimization
    pub async fn optimize_performance(&self) -> Result<Vec<String>, EmulatorError> {
        self.performance_optimizer.optimize_if_needed().await
    }
    
    /// Get performance recommendations
    pub async fn get_performance_recommendations(&self) -> Vec<String> {
        self.performance_optimizer.get_recommendations().await
    }
    
    /// Enable or disable automatic performance optimization
    pub async fn set_auto_optimization(&self, enabled: bool) -> Result<(), EmulatorError> {
        let mut config = self.performance_optimizer.get_config().await;
        config.auto_optimization_enabled = enabled;
        self.performance_optimizer.update_config(config).await;
        Ok(())
    }
    
    /// Set global message rate limit
    pub async fn set_global_rate_limit(&self, rate: Option<f64>) -> Result<(), EmulatorError> {
        let mut config = self.performance_optimizer.get_config().await;
        config.global_rate_limit = rate;
        self.performance_optimizer.update_config(config).await;
        Ok(())
    }
    
    /// Set per-beacon message rate limit
    pub async fn set_per_beacon_rate_limit(&self, rate: Option<f64>) -> Result<(), EmulatorError> {
        let mut config = self.performance_optimizer.get_config().await;
        config.per_beacon_rate_limit = rate;
        self.performance_optimizer.update_config(config).await;
        Ok(())
    }
    
    /// Enable or disable collision avoidance
    pub async fn set_collision_avoidance(&self, enabled: bool) -> Result<(), EmulatorError> {
        let mut config = self.performance_optimizer.get_config().await;
        config.collision_avoidance_enabled = enabled;
        self.performance_optimizer.update_config(config).await;
        Ok(())
    }
    
    /// Cleanup old messages from channels to free memory
    pub async fn cleanup_old_messages(&self, max_age_seconds: u64) -> Result<usize, EmulatorError> {
        let cutoff_time = SystemTime::now() - std::time::Duration::from_secs(max_age_seconds);
        let mut total_cleaned = 0;
        
        let comm_space = self.communication_space.read().await;
        let channels = comm_space.list_channels();
        
        for channel_name in channels {
            if let Some(channel) = comm_space.get_channel(&channel_name) {
                // Get messages before cleanup
                let before_count = channel.get_message_count().await;
                
                // For now, we'll just clear all messages if any are older than cutoff
                // A more sophisticated implementation would selectively remove old messages
                let messages = channel.get_messages_since(cutoff_time).await;
                if messages.len() < before_count {
                    // Some messages are older than cutoff, clear the channel
                    channel.clear_messages().await;
                    total_cleaned += before_count;
                    
                    tracing::info!("Cleaned {} old messages from channel '{}'", before_count, channel_name);
                }
            }
        }
        
        Ok(total_cleaned)
    }
    
    /// Get memory usage breakdown
    pub async fn get_memory_breakdown(&self) -> Result<crate::performance::MemoryBreakdown, EmulatorError> {
        let memory_tracker = self.performance_monitor.get_memory_tracker();
        Ok(memory_tracker.get_memory_breakdown().await)
    }
    
    /// Force garbage collection and memory cleanup
    pub async fn force_memory_cleanup(&self) -> Result<(), EmulatorError> {
        // Cleanup old messages
        let config = self.performance_optimizer.get_config().await;
        if config.message_queue_cleanup_enabled {
            let cleanup_interval = config.message_queue_cleanup_interval_s;
            let cleaned = self.cleanup_old_messages(cleanup_interval).await?;
            if cleaned > 0 {
                tracing::info!("Force cleanup removed {} old messages", cleaned);
            }
        }
        
        // Update memory tracking
        let memory_tracker = self.performance_monitor.get_memory_tracker();
        
        // Re-estimate beacon memory usage
        for (beacon_id, beacon) in &self.virtual_beacons {
            let estimated_size = Self::estimate_beacon_memory_usage(beacon);
            memory_tracker.track_beacon_memory(*beacon_id, estimated_size).await;
        }
        
        // Re-estimate channel memory usage
        let comm_space = self.communication_space.read().await;
        for channel_name in comm_space.list_channels() {
            if let Some(channel) = comm_space.get_channel(&channel_name) {
                let message_count = channel.get_message_count().await;
                let estimated_size = message_count * 256; // Rough estimate: 256 bytes per message
                memory_tracker.track_channel_memory(channel_name, estimated_size as u64).await;
            }
        }
        
        Ok(())
    }
    
    /// Estimate memory usage for a beacon
    fn estimate_beacon_memory_usage(beacon: &VirtualBeacon) -> u64 {
        // Rough estimate based on beacon components
        let base_size = 1024; // Base beacon structure
        let config_size = 512; // Configuration data
        let stats_size = 256; // Statistics
        let buffer_size = 1024; // Message buffers and other data
        
        base_size + config_size + stats_size + buffer_size
    }
}

/// Statistics about the emulator manager
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EmulatorManagerStats {
    pub total_beacons: usize,
    pub running_beacons: usize,
    pub stopped_beacons: usize,
    pub active_channels: usize,
    pub current_channel: String,
    pub channel_names: Vec<String>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use shared_positioning::GeodeticPosition;
    use tokio::time::Duration;

    fn create_test_position() -> GeodeticPosition {
        GeodeticPosition {
            latitude: 32.123,
            longitude: 45.476,
            depth: 10.0,
        }
    }



    #[tokio::test]
    async fn test_emulator_manager_creation() {
        let manager = EmulatorManager::new("test_channel");
        assert_eq!(manager.get_current_channel(), "test_channel");
        assert_eq!(manager.get_total_beacon_count(), 0);
        assert_eq!(manager.get_active_beacon_count(), 0);
    }

    #[tokio::test]
    async fn test_beacon_creation() {
        let mut manager = EmulatorManager::new("test_channel");
        let position = create_test_position();
        
        let beacon_id = manager.create_beacon(None, position, None).await.unwrap();
        
        assert!(manager.beacon_exists(beacon_id));
        assert_eq!(manager.get_total_beacon_count(), 1);
        assert_eq!(manager.get_active_beacon_count(), 0); // Not started yet
        
        let status = manager.get_beacon_status(beacon_id).unwrap();
        assert_eq!(status.id, beacon_id);
        assert!(!status.is_running);
    }

    #[tokio::test]
    async fn test_beacon_creation_with_specific_id() {
        let mut manager = EmulatorManager::new("test_channel");
        let position = create_test_position();
        let specific_id = Uuid::new_v4();
        
        let beacon_id = manager.create_beacon(Some(specific_id), position, None).await.unwrap();
        
        assert_eq!(beacon_id, specific_id);
        assert!(manager.beacon_exists(beacon_id));
    }

    #[tokio::test]
    async fn test_duplicate_beacon_creation() {
        let mut manager = EmulatorManager::new("test_channel");
        let position = create_test_position();
        let specific_id = Uuid::new_v4();
        
        // Create first beacon
        manager.create_beacon(Some(specific_id), position, None).await.unwrap();
        
        // Try to create duplicate
        let result = manager.create_beacon(Some(specific_id), position, None).await;
        assert!(matches!(result, Err(EmulatorError::BeaconExists(_))));
    }

    #[tokio::test]
    async fn test_beacon_lifecycle() {
        let mut manager = EmulatorManager::new("test_channel");
        let position = create_test_position();
        
        // Create beacon
        let beacon_id = manager.create_beacon(None, position, None).await.unwrap();
        assert!(!manager.get_beacon_status(beacon_id).unwrap().is_running);
        
        // Start beacon
        manager.start_beacon(beacon_id).await.unwrap();
        assert!(manager.get_beacon_status(beacon_id).unwrap().is_running);
        assert_eq!(manager.get_active_beacon_count(), 1);
        
        // Stop beacon
        manager.stop_beacon(beacon_id).await.unwrap();
        assert!(!manager.get_beacon_status(beacon_id).unwrap().is_running);
        assert_eq!(manager.get_active_beacon_count(), 0);
        
        // Remove beacon
        manager.remove_beacon(beacon_id).await.unwrap();
        assert!(!manager.beacon_exists(beacon_id));
        assert_eq!(manager.get_total_beacon_count(), 0);
    }

    #[tokio::test]
    async fn test_start_already_running_beacon() {
        let mut manager = EmulatorManager::new("test_channel");
        let position = create_test_position();
        
        let beacon_id = manager.create_beacon(None, position, None).await.unwrap();
        manager.start_beacon(beacon_id).await.unwrap();
        
        // Try to start again
        let result = manager.start_beacon(beacon_id).await;
        assert!(matches!(result, Err(EmulatorError::ConfigError(_))));
    }

    #[tokio::test]
    async fn test_remove_running_beacon() {
        let mut manager = EmulatorManager::new("test_channel");
        let position = create_test_position();
        
        let beacon_id = manager.create_beacon(None, position, None).await.unwrap();
        manager.start_beacon(beacon_id).await.unwrap();
        
        // Try to remove running beacon
        let result = manager.remove_beacon(beacon_id).await;
        assert!(matches!(result, Err(EmulatorError::ConfigError(_))));
        
        // Stop first, then remove
        manager.stop_beacon(beacon_id).await.unwrap();
        manager.remove_beacon(beacon_id).await.unwrap();
        assert!(!manager.beacon_exists(beacon_id));
    }

    #[tokio::test]
    async fn test_multiple_beacons() {
        let mut manager = EmulatorManager::new("test_channel");
        let position = create_test_position();
        
        // Create multiple beacons
        let beacon1 = manager.create_beacon(None, position, None).await.unwrap();
        let beacon2 = manager.create_beacon(None, position, None).await.unwrap();
        let beacon3 = manager.create_beacon(None, position, None).await.unwrap();
        
        assert_eq!(manager.get_total_beacon_count(), 3);
        assert_eq!(manager.get_active_beacon_count(), 0);
        
        // Start all beacons
        let started = manager.start_all_beacons().await.unwrap();
        assert_eq!(started.len(), 3);
        assert_eq!(manager.get_active_beacon_count(), 3);
        
        // Stop all beacons
        let stopped = manager.stop_all_beacons().await.unwrap();
        assert_eq!(stopped.len(), 3);
        assert_eq!(manager.get_active_beacon_count(), 0);
    }

    #[tokio::test]
    async fn test_beacon_operations_on_nonexistent_beacon() {
        let mut manager = EmulatorManager::new("test_channel");
        let nonexistent_id = Uuid::new_v4();
        
        // Test various operations on nonexistent beacon
        assert!(matches!(
            manager.start_beacon(nonexistent_id).await,
            Err(EmulatorError::BeaconNotFound(_))
        ));
        
        assert!(matches!(
            manager.stop_beacon(nonexistent_id).await,
            Err(EmulatorError::BeaconNotFound(_))
        ));
        
        assert!(matches!(
            manager.get_beacon_status(nonexistent_id),
            Err(EmulatorError::BeaconNotFound(_))
        ));
        
        let position = create_test_position();
        assert!(matches!(
            manager.update_beacon_position(nonexistent_id, position).await,
            Err(EmulatorError::BeaconNotFound(_))
        ));
    }

    #[tokio::test]
    async fn test_beacon_position_update() {
        let mut manager = EmulatorManager::new("test_channel");
        let initial_position = create_test_position();
        
        let beacon_id = manager.create_beacon(None, initial_position, None).await.unwrap();
        
        let new_position = GeodeticPosition {
            latitude: 33.456,
            longitude: 46.789,
            depth: 15.0,
        };
        
        manager.update_beacon_position(beacon_id, new_position).await.unwrap();
        
        let status = manager.get_beacon_status(beacon_id).unwrap();
        assert_eq!(status.position.latitude, new_position.latitude);
        assert_eq!(status.position.longitude, new_position.longitude);
        assert_eq!(status.position.depth, new_position.depth);
    }

    #[tokio::test]
    async fn test_config_validation() {
        let manager = EmulatorManager::new("test_channel");
        
        // Test invalid config with too short interval
        let mut invalid_config = BeaconConfig::new(Uuid::new_v4());
        invalid_config.transmission.interval_ms = 50; // Too short
        
        let result = manager.validate_emulator_config(&invalid_config);
        assert!(matches!(result, Err(EmulatorError::ConfigError(_))));
        
        // Test invalid config with invalid power thresholds
        let mut invalid_config2 = BeaconConfig::new(Uuid::new_v4());
        invalid_config2.power.critical_battery_threshold_percent = 25.0;
        invalid_config2.power.low_battery_threshold_percent = 20.0; // Critical > Low
        
        let result2 = manager.validate_emulator_config(&invalid_config2);
        assert!(matches!(result2, Err(EmulatorError::ConfigError(_))));
    }

    #[tokio::test]
    async fn test_beacon_creation_with_config() {
        let mut manager = EmulatorManager::new("test_channel");
        let position = create_test_position();
        
        // Create a custom config
        let mut config = BeaconConfig::new(Uuid::new_v4());
        config.transmission.interval_ms = 2000;
        
        let beacon_id = manager.create_beacon(None, position, Some(config.clone())).await.unwrap();
        
        assert!(manager.beacon_exists(beacon_id));
        
        let status = manager.get_beacon_status(beacon_id).unwrap();
        assert_eq!(status.config.transmission.interval_ms, 2000);
    }

    #[tokio::test]
    async fn test_channel_management() {
        let mut manager = EmulatorManager::new("channel1");
        assert_eq!(manager.get_current_channel(), "channel1");
        
        // Switch channel
        manager.set_current_channel("channel2");
        assert_eq!(manager.get_current_channel(), "channel2");
        
        // Create beacon on new channel
        let position = create_test_position();
        let beacon_id = manager.create_beacon(None, position, None).await.unwrap();
        
        // Verify beacon is on the correct channel
        assert!(manager.beacon_exists(beacon_id));
    }

    #[tokio::test]
    async fn test_manager_stats() {
        let mut manager = EmulatorManager::new("test_channel");
        let position = create_test_position();
        
        // Initial stats
        let stats = manager.get_manager_stats().await;
        assert_eq!(stats.total_beacons, 0);
        assert_eq!(stats.running_beacons, 0);
        assert_eq!(stats.stopped_beacons, 0);
        assert_eq!(stats.current_channel, "test_channel");
        
        // Create and start some beacons
        let beacon1 = manager.create_beacon(None, position, None).await.unwrap();
        let beacon2 = manager.create_beacon(None, position, None).await.unwrap();
        
        manager.start_beacon(beacon1).await.unwrap();
        
        let stats = manager.get_manager_stats().await;
        assert_eq!(stats.total_beacons, 2);
        assert_eq!(stats.running_beacons, 1);
        assert_eq!(stats.stopped_beacons, 1);
    }

    #[tokio::test]
    async fn test_shutdown() {
        let mut manager = EmulatorManager::new("test_channel");
        let position = create_test_position();
        
        // Create and start multiple beacons
        let beacon1 = manager.create_beacon(None, position, None).await.unwrap();
        let beacon2 = manager.create_beacon(None, position, None).await.unwrap();
        
        manager.start_beacon(beacon1).await.unwrap();
        manager.start_beacon(beacon2).await.unwrap();
        
        assert_eq!(manager.get_active_beacon_count(), 2);
        
        // Shutdown
        manager.shutdown().await.unwrap();
        
        assert_eq!(manager.get_total_beacon_count(), 0);
        assert_eq!(manager.get_active_beacon_count(), 0);
    }

    #[tokio::test]
    async fn test_beacon_message_transmission() {
        let mut manager = EmulatorManager::new("test_channel");
        let position = create_test_position();
        
        // Subscribe before the start: the first message is sent at once, the next 5 s later
        let comm_space_arc = manager.get_communication_space();
        let channel = {
            let mut comm_space = comm_space_arc.write().await;
            comm_space.get_or_create_channel("test_channel")
        };
        let mut receiver = channel.subscribe();
        
        // Create and start beacon
        let beacon_id = manager.create_beacon(None, position, None).await.unwrap();
        manager.start_beacon(beacon_id).await.unwrap();
        
        let received_message = tokio::time::timeout(
            Duration::from_secs(10),
            receiver.recv()
        ).await;
        
        assert!(received_message.is_ok(), "Should have received a message");
        
        let message = received_message.unwrap().unwrap();
        assert_eq!(message.beacon_id, beacon_id);
        assert_eq!(message.position.latitude, position.latitude);
        
        // Stop beacon
        manager.stop_beacon(beacon_id).await.unwrap();
    }

    fn manager_with_state(dir: &tempfile::TempDir) -> EmulatorManager {
        let mut manager = EmulatorManager::new("test_channel");
        manager.set_state_file_path(dir.path().join("state.json"));
        manager
    }

    // Regression: restarting a beacon during the load overwrote the file before the
    // beacons that follow it were read.
    #[tokio::test]
    async fn loading_state_keeps_every_beacon_in_the_file() {
        let dir = tempfile::tempdir().unwrap();
        let mut manager = manager_with_state(&dir);
        for _ in 0..4 {
            manager.create_beacon(None, create_test_position(), None).await.unwrap();
        }
        manager.start_all_beacons().await.unwrap();
        let path = manager.get_state_file_path().clone();
        // Only the first beacon in the file is to be restarted
        let mut state: EmulatorState =
            serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
        for beacon in &mut state.beacons[1..] {
            beacon.intended_running = false;
        }
        std::fs::write(&path, serde_json::to_string(&state).unwrap()).unwrap();

        for _ in 0..2 {
            let mut reloaded = manager_with_state(&dir);
            reloaded.load_state().await.unwrap();
            assert_eq!(reloaded.get_total_beacon_count(), 4);
            assert_eq!(reloaded.get_active_beacon_count(), 1);
        }
    }

    // State files written before V4 have no transducer depth, and keep their version.
    #[tokio::test]
    async fn older_state_files_stay_loadable() {
        let dir = tempfile::tempdir().unwrap();
        let mut manager = manager_with_state(&dir);
        let mut config = manager.create_default_beacon_config();
        config.transmission.message_version = BeaconMessageVersion::V3;
        let id = manager.create_beacon(None, create_test_position(), Some(config)).await.unwrap();
        let path = manager.get_state_file_path().clone();
        let mut state: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
        let hardware = state["beacons"][0]["config"]["hardware"].as_object_mut().unwrap();
        assert!(hardware.remove("transducer_depth_m").is_some());
        std::fs::write(&path, state.to_string()).unwrap();

        let mut reloaded = manager_with_state(&dir);
        reloaded.load_state().await.unwrap();
        let status = reloaded.get_beacon_status(id).unwrap();
        assert_eq!(status.config.transmission.message_version, BeaconMessageVersion::V3);
        assert_eq!(status.position, create_test_position());
    }

    // Regression: an interval of 0 made the transmission task panic, while the beacon
    // was reported as running.
    #[tokio::test]
    async fn impossible_intervals_are_refused() {
        fn assert_refused<T: std::fmt::Debug>(result: Result<T, EmulatorError>) {
            assert!(
                matches!(&result, Err(EmulatorError::ConfigError(text)) if text.contains("interval")),
                "{result:?}"
            );
        }
        let dir = tempfile::tempdir().unwrap();
        let mut manager = manager_with_state(&dir);
        let id = manager.create_beacon(None, create_test_position(), None).await.unwrap();
        let mut config = manager.get_beacon_status(id).unwrap().config;
        for interval_ms in [0, 99, 300_001] {
            assert_refused(manager.create_scenario_with_interval(
                ScenarioType::Triangle, 3, 100.0, create_test_position(), interval_ms,
            ).await);
        }
        config.transmission.interval_ms = 0;
        assert_refused(manager.create_beacon(None, create_test_position(), Some(config.clone())).await);
        assert_refused(manager.update_beacon_config(id, config.clone()).await);
        assert_eq!(manager.get_total_beacon_count(), 1);
        assert_eq!(manager.get_beacon_status(id).unwrap().config.transmission.interval_ms, 5000);

        // A state file of an older version can contain one. It must load, so that the
        // beacon can be corrected, but the beacon must not count as running.
        let path = manager.get_state_file_path().clone();
        let mut state: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
        state["beacons"][0]["config"]["transmission"]["interval_ms"] = 0.into();
        state["beacons"][0]["intended_running"] = true.into();
        std::fs::write(&path, state.to_string()).unwrap();
        let mut reloaded = manager_with_state(&dir);
        reloaded.load_state().await.unwrap();
        assert!(!reloaded.get_beacon_status(id).unwrap().is_running);
        assert_refused(reloaded.start_beacon(id).await);
        config.transmission.interval_ms = 100;
        reloaded.update_beacon_config(id, config).await.unwrap();
        reloaded.start_beacon(id).await.unwrap();
        assert!(reloaded.get_beacon_status(id).unwrap().is_running);
    }

    #[tokio::test]
    async fn batches_with_impossible_intervals_are_refused() {
        use crate::batch::{BatchConfig, BatchExecutor};
        let dir = tempfile::tempdir().unwrap();
        let mut manager = manager_with_state(&dir);
        let id = manager.create_beacon(None, create_test_position(), None).await.unwrap();
        for operation in [
            serde_json::json!({"type": "create_beacon", "position": [32.0, 45.0, 10.0], "interval": 0}),
            serde_json::json!({"type": "create_scenario", "scenario_type": "triangle", "count": 3,
                "spacing": 100.0, "center": [32.0, 45.0, 10.0], "start_all": true, "interval": 0}),
            serde_json::json!({"type": "update_beacon", "id": id, "interval": 99, "restart": true}),
        ] {
            let config: BatchConfig = serde_json::from_value(serde_json::json!({"operations": [operation]})).unwrap();
            let executor = BatchExecutor::new(&mut manager);
            assert!(
                matches!(executor.validate_batch(&config), Err(EmulatorError::ConfigError(text)) if text.contains("interval")),
                "{config:?}"
            );
            let result = BatchExecutor::new(&mut manager).execute_batch(config).await.unwrap();
            assert_eq!((result.successful_operations, result.failed_operations), (0, 1), "{result:?}");
        }
        assert_eq!(manager.get_total_beacon_count(), 1);

        // The interval is documented as unused with a file
        let config: BatchConfig = serde_json::from_value(serde_json::json!({"operations": [
            {"type": "create_beacon", "position": [32.0, 45.0, 10.0], "interval": 0, "config_file": "beacon.toml"}
        ]})).unwrap();
        assert_eq!(BatchExecutor::new(&mut manager).validate_batch(&config).unwrap(), Vec::<String>::new());
    }

    #[test]
    fn daemon_status_interval_must_not_be_zero() {
        use clap::Parser;
        let parse = |seconds| crate::cli::Cli::try_parse_from(["beacon-emulator", "daemon", "--status-interval", seconds]);
        assert!(parse("1").is_ok());
        assert_eq!(parse("0").err().unwrap().kind(), clap::error::ErrorKind::ValueValidation);
    }

    // Regression: updates and scenarios were lost unless a beacon was started afterwards.
    #[tokio::test]
    async fn updates_and_scenarios_are_persisted() {
        let dir = tempfile::tempdir().unwrap();
        let mut manager = manager_with_state(&dir);
        let ids = manager.create_scenario_with_interval(
            ScenarioType::Triangle, 3, 100.0, create_test_position(), 700,
        ).await.unwrap();

        let mut reloaded = manager_with_state(&dir);
        reloaded.load_state().await.unwrap();
        let mut config = reloaded.get_beacon_status(ids[0]).unwrap().config;
        assert_eq!(config.transmission.interval_ms, 700);
        assert_eq!(config.transmission.message_version, BeaconMessageVersion::V4);
        config.transmission.interval_ms = 900;
        reloaded.update_beacon_config(ids[0], config).await.unwrap();
        let moved = GeodeticPosition { latitude: 1.0, longitude: 2.0, depth: 3.0 };
        reloaded.update_beacon_position(ids[1], moved).await.unwrap();
        reloaded.update_beacon_movement_pattern(
            ids[2], MovementPattern::Random { max_speed_m_per_s: 1.0 },
        ).await.unwrap();

        let mut last = manager_with_state(&dir);
        last.load_state().await.unwrap();
        assert_eq!(last.get_beacon_status(ids[0]).unwrap().config.transmission.interval_ms, 900);
        assert_eq!(last.get_beacon_status(ids[1]).unwrap().position, moved);
        assert!(matches!(
            last.get_beacon_status(ids[2]).unwrap().movement_pattern,
            MovementPattern::Random { .. }
        ));
    }

    #[tokio::test]
    async fn explicit_options_override_the_configuration_file() {
        let dir = tempfile::tempdir().unwrap();
        let manager = manager_with_state(&dir);
        let mut file_config = manager.create_default_beacon_config();
        file_config.transmission.message_version = BeaconMessageVersion::V1;
        file_config.transmission.interval_ms = 1234;
        let path = dir.path().join("beacon.toml");
        manager.save_beacon_config(&file_config, &path).await.unwrap();

        let defaults = manager.build_beacon_config(None, None, None, None).await.unwrap().transmission;
        assert_eq!((defaults.message_version, defaults.interval_ms), (BeaconMessageVersion::V4, 5000));

        let from_file = manager.build_beacon_config(None, Some(&path), None, None).await.unwrap().transmission;
        assert_eq!((from_file.message_version, from_file.interval_ms), (BeaconMessageVersion::V1, 1234));

        let id = Uuid::new_v4();
        let explicit = manager
            .build_beacon_config(Some(id), Some(&path), Some(800), Some(BeaconMessageVersion::V3))
            .await.unwrap();
        assert_eq!(explicit.beacon_id, id);
        assert_eq!(
            (explicit.transmission.message_version, explicit.transmission.interval_ms),
            (BeaconMessageVersion::V3, 800)
        );
    }

    // Regression: tracking memory deadlocked.
    #[tokio::test]
    async fn memory_cleanup_does_not_deadlock() {
        let dir = tempfile::tempdir().unwrap();
        let mut manager = manager_with_state(&dir);
        manager.create_beacon(None, create_test_position(), None).await.unwrap();
        tokio::time::timeout(Duration::from_secs(5), manager.force_memory_cleanup())
            .await.expect("memory cleanup deadlocked").unwrap();
        assert_eq!(manager.get_memory_breakdown().await.unwrap().beacon_count, 1);
    }

    #[tokio::test]
    async fn sound_speed_out_of_range_is_refused() {
        let mut manager = EmulatorManager::new("test_channel");
        assert!(matches!(manager.set_sound_speed(1000.0), Err(EmulatorError::ConfigError(_))));
        manager.set_sound_speed(1450.0).unwrap();
        manager.start_ipc_server(Some(0)).await.unwrap();
        assert_ne!(manager.get_ipc_server_port(), Some(0));
        manager.stop_ipc_server().await.unwrap();
    }

    #[tokio::test]
    async fn test_concurrent_beacon_operations() {
        let mut manager = EmulatorManager::new("test_channel");
        let position = create_test_position();
        
        // Create multiple beacons concurrently
        let mut handles = Vec::new();
        for _ in 0..5 {
            let beacon_id = manager.create_beacon(None, position, None).await.unwrap();
            let handle = tokio::spawn(async move {
                beacon_id
            });
            handles.push(handle);
        }
        
        // Wait for all creations to complete
        let mut beacon_ids = Vec::new();
        for handle in handles {
            beacon_ids.push(handle.await.unwrap());
        }
        
        assert_eq!(manager.get_total_beacon_count(), 5);
        
        // Start all beacons
        for beacon_id in &beacon_ids {
            manager.start_beacon(*beacon_id).await.unwrap();
        }
        
        assert_eq!(manager.get_active_beacon_count(), 5);
        
        // Stop all beacons
        for beacon_id in &beacon_ids {
            manager.stop_beacon(*beacon_id).await.unwrap();
        }
        
        assert_eq!(manager.get_active_beacon_count(), 0);
    }
}