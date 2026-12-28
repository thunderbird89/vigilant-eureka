use serde::{Deserialize, Serialize};
use std::hash::{DefaultHasher, Hash, Hasher};
use std::io;
use std::path::{Path, PathBuf};
use uuid::Uuid;
use shared_positioning::{BeaconMessageVersion, GeodeticPosition};
use crate::{MovementPattern, VirtualBeaconStatus, EmulatorManagerStats, ScenarioType, ExportFormat};

/// Commands that can be sent to the daemon
#[derive(Serialize, Deserialize, Debug, Clone)]
pub enum DaemonCommand {
    /// Create a new beacon
    CreateBeacon {
        id: Option<Uuid>,
        position: GeodeticPosition,
        config_path: Option<PathBuf>,
        interval: Option<u32>,
        version: Option<BeaconMessageVersion>,
        movement: MovementPattern,
        start: bool,
    },
    
    /// Start a beacon
    StartBeacon { id: Uuid },
    
    /// Start all beacons
    StartAllBeacons,
    
    /// Stop a beacon
    StopBeacon { id: Uuid, remove: bool },
    
    /// Stop all beacons
    StopAllBeacons { remove: bool },
    
    /// Remove a beacon
    RemoveBeacon { id: Uuid, force: bool },
    
    /// Update beacon configuration
    UpdateBeacon {
        id: Uuid,
        position: Option<GeodeticPosition>,
        interval: Option<u32>,
        movement: Option<MovementPattern>,
        restart: bool,
    },
    
    /// List all beacons
    ListBeacons { detailed: bool, running_only: bool },
    
    /// Get emulator status
    GetStatus { detailed: bool },
    
    /// Create a scenario
    CreateScenario {
        scenario_type: ScenarioType,
        count: usize,
        spacing: f64,
        center: GeodeticPosition,
        start_all: bool,
        interval: u32,
    },
    
    /// Export logs
    ExportLogs {
        output: PathBuf,
        format: ExportFormat,
        duration: u64,
        all_time: bool,
        beacon: Option<Uuid>,
        include_messages: bool,
    },
    
    /// Clear all state
    ClearState { confirm: bool },
    
    /// Shutdown daemon
    Shutdown,
    
    /// Ping daemon (health check)
    Ping,
}

/// Responses from the daemon
#[derive(Serialize, Deserialize, Debug, Clone)]
pub enum DaemonResponse {
    /// Success with optional message
    Success { message: Option<String> },
    
    /// Success with beacon ID
    BeaconCreated { id: Uuid },
    
    /// Success with multiple beacon IDs
    BeaconsStarted { ids: Vec<Uuid> },
    
    /// Success with multiple beacon IDs
    BeaconsStopped { ids: Vec<Uuid> },
    
    /// Beacon list response
    BeaconList { beacons: Vec<VirtualBeaconStatus> },
    
    /// Status response
    Status { stats: EmulatorManagerStats },
    
    /// Error response
    Error { message: String },
    
    /// Pong response
    Pong,
}

/// Command socket of the daemon that uses `state_file`.
///
/// It depends on the canonical path, so that each state file has at most one daemon and
/// every spelling of the path leads to it. The state file need not exist, but its
/// directory must.
pub fn get_socket_path(state_file: &Path) -> io::Result<PathBuf> {
    let canonical = match state_file.canonicalize() {
        Err(e) if e.kind() == io::ErrorKind::NotFound => {
            let name = state_file.file_name().ok_or(e)?;
            state_directory(state_file).canonicalize()?.join(name)
        }
        result => result?,
    };
    // The path itself can exceed the length limit of socket names (about 100 bytes)
    let mut hasher = DefaultHasher::new();
    canonical.hash(&mut hasher);
    Ok(std::env::temp_dir().join(format!("beacon-emulator-{:016x}.sock", hasher.finish())))
}

/// Directory of the state file; "." if the path is a bare file name
pub(crate) fn state_directory(state_file: &Path) -> &Path {
    state_file.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new("."))
}

/// Check if the daemon of `state_file` is running by trying to connect to its socket
pub async fn is_daemon_running(state_file: &Path) -> bool {
    // Without the directory of the state file there is no daemon, because that creates it
    let Ok(socket_path) = get_socket_path(state_file) else {
        return false;
    };
    if !socket_path.exists() {
        return false;
    }
    
    match tokio::net::UnixStream::connect(&socket_path).await {
        Ok(_) => true,
        Err(_) => {
            // Clean up stale socket file
            let _ = std::fs::remove_file(&socket_path);
            false
        }
    }
}

/// Send a command to the daemon of `state_file` and get response
pub async fn send_daemon_command(
    state_file: &Path,
    command: DaemonCommand,
) -> Result<DaemonResponse, Box<dyn std::error::Error>> {
    if !is_daemon_running(state_file).await {
        return Err("Daemon is not running. Start it with 'beacon-emulator daemon'".into());
    }
    
    let socket_path = get_socket_path(state_file)?;
    let mut stream = tokio::net::UnixStream::connect(&socket_path).await?;
    
    // Send command
    let command_json = serde_json::to_string(&command)?;
    let command_bytes = command_json.as_bytes();
    let length = command_bytes.len() as u32;
    
    use tokio::io::{AsyncWriteExt, AsyncReadExt};
    
    // Send length prefix
    stream.write_all(&length.to_le_bytes()).await?;
    // Send command
    stream.write_all(command_bytes).await?;
    stream.flush().await?;
    
    // Read response length
    let mut length_bytes = [0u8; 4];
    stream.read_exact(&mut length_bytes).await?;
    let response_length = u32::from_le_bytes(length_bytes) as usize;
    
    // Read response
    let mut response_bytes = vec![0u8; response_length];
    stream.read_exact(&mut response_bytes).await?;
    
    let response_json = String::from_utf8(response_bytes)?;
    let response: DaemonResponse = serde_json::from_str(&response_json)?;
    
    Ok(response)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn socket_path_identifies_the_state_file() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("state.json");
        let socket = get_socket_path(&file).unwrap();
        assert_ne!(socket, get_socket_path(&dir.path().join("other.json")).unwrap());

        // The daemon creates the file after it has opened the socket
        std::fs::write(&file, "{}").unwrap();
        assert_eq!(get_socket_path(&file).unwrap(), socket);

        std::fs::create_dir(dir.path().join("sub")).unwrap();
        assert_eq!(get_socket_path(&dir.path().join("sub/../state.json")).unwrap(), socket);
        std::os::unix::fs::symlink(&file, dir.path().join("link.json")).unwrap();
        assert_eq!(get_socket_path(&dir.path().join("link.json")).unwrap(), socket);
    }

    #[tokio::test]
    async fn no_daemon_without_the_directory_of_the_state_file() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("missing/state.json");
        assert_eq!(get_socket_path(&file).unwrap_err().kind(), io::ErrorKind::NotFound);
        assert!(!is_daemon_running(&file).await);
        let error = send_daemon_command(&file, DaemonCommand::Ping).await.unwrap_err();
        assert!(error.to_string().contains("Daemon is not running"), "{error}");
    }
}
