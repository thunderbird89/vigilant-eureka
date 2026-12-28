use shared_positioning::{
    TransceiverInterface, CommError, TransceiverStatus, TransceiverConfig, 
    PowerMode, TransmissionStatus, RawMessage, BaseTransceiver, GeodeticPosition, IpcMessage
};
use std::time::Instant;
use crate::ipc_client::{IpcClient, IpcServer, ReceivedSignal};

/// Virtual transceiver that connects to beacon emulator's virtual communication space
pub struct VirtualTransceiver {
    base: BaseTransceiver,
    channel_name: String,
    server: IpcServer,
    /// True position of the simulated receiver, from which the emulator derives
    /// the travel times
    receiver_position: Option<GeodeticPosition>,
    ipc_client: Option<IpcClient>,
}

impl VirtualTransceiver {
    pub fn new(
        id: u8,
        channel_name: String,
        server: IpcServer,
        receiver_position: Option<GeodeticPosition>,
    ) -> Self {
        Self {
            base: BaseTransceiver::new(id),
            channel_name,
            server,
            receiver_position,
            ipc_client: None,
        }
    }
    
    fn subscription(&self) -> IpcMessage {
        IpcMessage::Subscribe {
            channel_name: self.channel_name.clone(),
            receiver_id: self.base.id,
            receiver_position: self.receiver_position,
        }
    }
    
    /// Connect to the virtual communication channel
    pub async fn connect(&mut self) -> Result<(), CommError> {
        if !self.is_connected() {
            self.ipc_client = Some(IpcClient::connect(&self.server, &self.subscription()).await?);
        }
        Ok(())
    }
    
    /// Disconnect from the virtual communication channel
    pub async fn disconnect(&mut self) {
        if let Some(ipc_client) = self.ipc_client.take() {
            let unsubscribe = IpcMessage::Unsubscribe {
                channel_name: self.channel_name.clone(),
                receiver_id: self.base.id,
            };
            ipc_client.disconnect(&unsubscribe).await;
        }
    }
    
    /// Get the channel name this transceiver is connected to
    pub fn channel_name(&self) -> &str {
        &self.channel_name
    }
    
    /// Wait for the next message. Cancel safe.
    pub async fn recv_message(&mut self) -> Result<RawMessage, CommError> {
        let ipc_client = self.ipc_client.as_mut().ok_or(CommError::NotConnected)?;
        let signal = ipc_client.recv().await?;
        Ok(self.to_raw_message(signal))
    }
    
    fn to_raw_message(&mut self, signal: ReceivedSignal) -> RawMessage {
        self.base.stats.record_message_received(signal.message.message_data.len());
        self.base.status.last_message_time = Some(Instant::now());
        self.base.status.signal_strength = Some(signal.message.signal_quality);
        
        RawMessage {
            data: signal.message.message_data,
            received_at_us: signal.received_at_us,
            transceiver_id: self.base.id,
            signal_strength: Some(signal.message.signal_quality),
        }
    }
}

impl TransceiverInterface for VirtualTransceiver {
    fn read_message(&mut self) -> Result<Option<RawMessage>, CommError> {
        let ipc_client = self.ipc_client.as_mut().ok_or(CommError::NotConnected)?;
        let signal = ipc_client.try_recv()?;
        Ok(signal.map(|signal| self.to_raw_message(signal)))
    }
    
    fn transmit_message(&mut self, _data: &[u8]) -> Result<(), CommError> {
        // Virtual receivers are receive-only for now
        // In the future, this could be extended to support bidirectional communication
        Err(CommError::UnsupportedOperation {
            operation: "Virtual receiver transmission not supported".to_string(),
        })
    }
    
    fn set_transmission_power(&mut self, _power_level: u8) -> Result<(), CommError> {
        // Not applicable for receive-only virtual transceiver
        Err(CommError::UnsupportedOperation {
            operation: "Power control not supported for virtual receiver".to_string(),
        })
    }
    
    fn get_transmission_status(&self) -> TransmissionStatus {
        // Virtual receivers don't transmit
        TransmissionStatus::default()
    }
    
    fn get_status(&self) -> TransceiverStatus {
        let mut status = self.base.status.clone();
        status.is_connected = self.is_connected();
        if status.is_connected {
            status.firmware_version = Some("VirtualTransceiver v1.0".to_string());
            status.hardware_id = Some(0x5649); // "VI" in hex
            status.battery_level = Some(100); // Virtual transceivers don't use battery
            status.temperature = Some(2000); // 20.0°C
        }
        status
    }
    
    fn configure(&mut self, config: TransceiverConfig) -> Result<(), CommError> {
        // Validate configuration parameters
        if config.buffer_size < 64 {
            return Err(CommError::ConfigurationError(
                "Buffer size too small (minimum 64 bytes)".to_string()
            ));
        }
        
        self.base.config = config;
        Ok(())
    }
    
    fn send_command(&mut self, command: &[u8]) -> Result<Vec<u8>, CommError> {
        if !self.is_connected() {
            return Err(CommError::NotConnected);
        }
        
        // Mock command responses for virtual transceiver
        match command.get(0) {
            Some(0x01) => Ok(b"VIRTUAL_OK\r\n".to_vec()),
            Some(0x02) => Ok(format!("VIRTUAL_STATUS:CONNECTED:{}\r\n", self.channel_name).into_bytes()),
            Some(0x03) => Ok(b"VIRTUAL_VERSION:1.0\r\n".to_vec()),
            Some(0x04) => Ok(b"VIRTUAL_SIGNAL:200\r\n".to_vec()),
            Some(0x05) => Ok(format!("VIRTUAL_CHANNEL:{}\r\n", self.channel_name).into_bytes()),
            _ => Err(CommError::UnsupportedOperation {
                operation: format!("Virtual command 0x{:02X}", command.get(0).unwrap_or(&0)),
            }),
        }
    }
    
    fn is_connected(&self) -> bool {
        self.ipc_client.as_ref().is_some_and(IpcClient::is_connected)
    }
    
    fn reset(&mut self) -> Result<(), CommError> {
        // Dropping the client closes the old connection
        self.ipc_client = None;
        self.ipc_client = Some(IpcClient::connect_blocking(&self.server, &self.subscription())?);
        Ok(())
    }
    
    fn get_id(&self) -> u8 {
        self.base.id
    }
    
    fn flush_buffers(&mut self) -> Result<(), CommError> {
        if let Some(ipc_client) = &mut self.ipc_client {
            while ipc_client.try_recv()?.is_some() {}
        }
        Ok(())
    }
    
    fn set_power_mode(&mut self, mode: PowerMode) -> Result<(), CommError> {
        self.base.config.power_mode = mode;
        
        // Virtual transceivers don't have real power management,
        // but we can simulate different response characteristics
        match mode {
            PowerMode::Normal => {
                // Normal operation
            }
            PowerMode::PowerSave => {
                // Could simulate reduced polling frequency
            }
            PowerMode::Sleep => {
                // Could simulate periodic wake-up
            }
            PowerMode::Emergency => {
                // Could simulate minimal operation
            }
        }
        
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ipc_client::test_server::{listen, read_messages};
    use shared_positioning::{encode_frame, VirtualMessage};
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::net::{TcpListener, TcpStream};

    const POSITION: GeodeticPosition = GeodeticPosition { latitude: 32.1, longitude: 45.4, depth: 20.0 };

    /// A transceiver that was never connected
    fn offline() -> VirtualTransceiver {
        let server = IpcServer { host: "127.0.0.1".to_string(), port: 1 };
        VirtualTransceiver::new(1, "test_channel".to_string(), server, None)
    }

    /// Accept a connection and check its subscription.
    async fn accept(listener: &TcpListener) -> TcpStream {
        let (mut peer, _) = listener.accept().await.unwrap();
        match &read_messages(&mut peer, 1).await[0] {
            IpcMessage::Subscribe { channel_name, receiver_id, receiver_position } => {
                assert_eq!((channel_name.as_str(), *receiver_id), ("test_channel", 1));
                assert_eq!(*receiver_position, Some(POSITION));
            }
            other => panic!("unexpected message {other:?}"),
        }
        peer
    }

    /// A connected transceiver, with the server side of its connection
    async fn connected() -> (VirtualTransceiver, TcpListener, TcpStream) {
        let (listener, server) = listen().await;
        let mut transceiver = VirtualTransceiver::new(1, "test_channel".to_string(), server, Some(POSITION));
        transceiver.connect().await.unwrap();
        let peer = accept(&listener).await;
        (transceiver, listener, peer)
    }

    async fn send(peer: &mut TcpStream, data: u8) {
        let message = VirtualMessage {
            beacon_id: uuid::Uuid::from_u128(1),
            timestamp: std::time::SystemTime::now(),
            position: POSITION,
            message_data: vec![data],
            signal_quality: 77,
        };
        let frame = encode_frame(&IpcMessage::PropagatedMessage { message, arrival_time_us: 123_456 }).unwrap();
        peer.write_all(&frame).await.unwrap();
    }

    #[tokio::test]
    async fn test_virtual_transceiver_creation() {
        let transceiver = offline();
        assert_eq!(transceiver.channel_name(), "test_channel");
        assert_eq!(transceiver.get_id(), 1);
        assert!(!transceiver.is_connected());
    }

    #[tokio::test]
    async fn test_virtual_transceiver_connection() {
        let (mut transceiver, _listener, mut peer) = connected().await;
        assert!(transceiver.is_connected());
        
        transceiver.disconnect().await;
        assert!(!transceiver.is_connected());
        assert_eq!(transceiver.read_message().unwrap_err(), CommError::NotConnected);
        assert!(matches!(read_messages(&mut peer, 1).await[0], IpcMessage::Unsubscribe { receiver_id: 1, .. }));
    }

    #[tokio::test]
    async fn arrival_time_is_passed_on() {
        let (mut transceiver, _listener, mut peer) = connected().await;
        assert!(transceiver.read_message().unwrap().is_none());
        send(&mut peer, 42).await;
        let message = transceiver.recv_message().await.unwrap();
        assert_eq!(message.data, [42]);
        assert_eq!(message.received_at_us, 123_456);
        assert_eq!(message.signal_strength, Some(77));
        assert_eq!(transceiver.get_status().signal_strength, Some(77));
    }

    #[tokio::test]
    async fn lost_connection_is_reported() {
        let (mut transceiver, _listener, peer) = connected().await;
        drop(peer);
        assert!(matches!(transceiver.recv_message().await, Err(CommError::ConnectionFailed(_))));
        assert_eq!(transceiver.recv_message().await.unwrap_err(), CommError::NotConnected);
        assert!(!transceiver.is_connected());
        assert!(!transceiver.get_status().is_connected);
        assert_eq!(transceiver.send_command(&[0x02]).unwrap_err(), CommError::NotConnected);
    }

    #[tokio::test]
    async fn test_virtual_transceiver_configuration() {
        let mut transceiver = offline();
        
        let config = TransceiverConfig {
            buffer_size: 1024,
            timeout_ms: 5000,
            ..Default::default()
        };
        
        transceiver.configure(config.clone()).unwrap();
        assert_eq!(transceiver.base.config.buffer_size, 1024);
        assert_eq!(transceiver.base.config.timeout_ms, 5000);
    }

    #[tokio::test]
    async fn test_virtual_transceiver_commands() {
        let (mut transceiver, _listener, _peer) = connected().await;
        
        // Test status command
        let response = transceiver.send_command(&[0x02]).unwrap();
        let response_str = String::from_utf8(response).unwrap();
        assert!(response_str.contains("VIRTUAL_STATUS:CONNECTED:test_channel"));
        
        // Test version command
        let response = transceiver.send_command(&[0x03]).unwrap();
        let response_str = String::from_utf8(response).unwrap();
        assert!(response_str.contains("VIRTUAL_VERSION:1.0"));
        
        // Test channel command
        let response = transceiver.send_command(&[0x05]).unwrap();
        let response_str = String::from_utf8(response).unwrap();
        assert!(response_str.contains("VIRTUAL_CHANNEL:test_channel"));
    }

    #[tokio::test]
    async fn test_virtual_transceiver_unsupported_operations() {
        let (mut transceiver, _listener, _peer) = connected().await;
        
        // Test unsupported transmission
        let result = transceiver.transmit_message(b"test");
        assert!(matches!(result, Err(CommError::UnsupportedOperation { .. })));
        
        // Test unsupported power control
        let result = transceiver.set_transmission_power(128);
        assert!(matches!(result, Err(CommError::UnsupportedOperation { .. })));
    }

    #[tokio::test]
    async fn test_virtual_transceiver_status() {
        // Status when disconnected
        let status = offline().get_status();
        assert!(!status.is_connected);
        assert!(status.firmware_version.is_none());
        
        // Status when connected
        let (transceiver, _listener, _peer) = connected().await;
        let status = transceiver.get_status();
        assert!(status.is_connected);
        assert_eq!(status.firmware_version, Some("VirtualTransceiver v1.0".to_string()));
        assert_eq!(status.hardware_id, Some(0x5649)); // "VI" in hex
        assert_eq!(status.battery_level, Some(100));
    }

    #[tokio::test]
    async fn test_virtual_transceiver_power_modes() {
        let (mut transceiver, _listener, _peer) = connected().await;
        
        // Test different power modes
        transceiver.set_power_mode(PowerMode::Normal).unwrap();
        assert_eq!(transceiver.base.config.power_mode, PowerMode::Normal);
        
        transceiver.set_power_mode(PowerMode::PowerSave).unwrap();
        assert_eq!(transceiver.base.config.power_mode, PowerMode::PowerSave);
        
        transceiver.set_power_mode(PowerMode::Sleep).unwrap();
        assert_eq!(transceiver.base.config.power_mode, PowerMode::Sleep);
        
        transceiver.set_power_mode(PowerMode::Emergency).unwrap();
        assert_eq!(transceiver.base.config.power_mode, PowerMode::Emergency);
    }

    /// Regression: this used to panic on a single-threaded runtime.
    #[tokio::test]
    async fn test_virtual_transceiver_reset() {
        let (mut transceiver, listener, mut old_peer) = connected().await;
        
        transceiver.reset().unwrap();
        assert!(transceiver.is_connected());
        
        // The old connection is closed and the new one is subscribed and works
        assert_eq!(old_peer.read(&mut [0u8; 16]).await.unwrap(), 0);
        let mut peer = accept(&listener).await;
        send(&mut peer, 7).await;
        assert_eq!(transceiver.recv_message().await.unwrap().data, [7]);
        
        drop((listener, peer));
        assert!(matches!(transceiver.reset(), Err(CommError::ConnectionFailed(_))));
        assert!(!transceiver.is_connected());
    }

    #[tokio::test]
    async fn test_virtual_transceiver_buffer_flush() {
        let (mut transceiver, _listener, mut peer) = connected().await;
        for data in 1..=3 {
            send(&mut peer, data).await;
        }
        while transceiver.ipc_client.as_ref().unwrap().queued() < 3 {
            tokio::task::yield_now().await;
        }
        
        transceiver.flush_buffers().unwrap();
        assert!(transceiver.read_message().unwrap().is_none());
    }
}
