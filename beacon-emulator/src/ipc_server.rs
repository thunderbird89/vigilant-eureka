use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::tcp::{OwnedReadHalf, OwnedWriteHalf};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::{broadcast, mpsc, RwLock};
use tokio::task::JoinSet;
use std::collections::HashMap;
use std::net::SocketAddr;
use std::sync::Arc;
use std::time::{Duration, SystemTimeError, UNIX_EPOCH};
use crate::movement::MovementPatternValidator;
use crate::virtual_channel::VirtualCommunicationSpace;
use crate::EmulatorError;
use shared_positioning::geodesy::slant_range_m;
use shared_positioning::{encode_frame, unix_time_us, FrameDecoder, GeodeticPosition, IpcMessage, VirtualMessage};

/// Default port for the IPC server
pub const DEFAULT_IPC_PORT: u16 = 8765;

/// Default sound speed in water, metres per second
pub const DEFAULT_SOUND_SPEED_M_PER_S: f64 = 1500.0;

/// Messages queued for a client before its subscriptions have to wait
const OUTGOING_QUEUE: usize = 256;

/// Signals travelling to one receiver at the same time, per subscription
const MAX_IN_FLIGHT: usize = 1000;

/// Time allowed to send the last replies before the server closes a connection
const FLUSH_TIMEOUT: Duration = Duration::from_secs(1);

/// Check that a sound speed is possible in natural water
pub fn validate_sound_speed(speed_m_per_s: f64) -> Result<f64, EmulatorError> {
    if (1400.0..=1600.0).contains(&speed_m_per_s) {
        Ok(speed_m_per_s)
    } else {
        Err(EmulatorError::ConfigError(
            format!("Sound speed must be between 1400 and 1600 m/s, got {}", speed_m_per_s)
        ))
    }
}

/// Client connection information
#[derive(Debug, Clone)]
pub struct ClientInfo {
    pub id: u8,
    pub address: SocketAddr,
    pub subscribed_channels: Vec<String>,
}

type Clients = Arc<RwLock<HashMap<SocketAddr, ClientInfo>>>;

/// Cross-platform IPC server for virtual communication
pub struct IpcServer {
    port: u16,
    sound_speed_m_per_s: f64,
    local_addr: Option<SocketAddr>,
    communication_space: Arc<RwLock<VirtualCommunicationSpace>>,
    clients: Clients,
    shutdown_tx: Option<broadcast::Sender<()>>,
}

impl IpcServer {
    pub fn new(port: Option<u16>) -> Self {
        Self::new_with_shared_communication_space(
            port,
            Arc::new(RwLock::new(VirtualCommunicationSpace::new())),
        )
    }
    
    /// Create a new IPC server with a shared communication space.
    /// With port 0 the system picks a free one, see [`IpcServer::local_addr`].
    pub fn new_with_shared_communication_space(
        port: Option<u16>, 
        communication_space: Arc<RwLock<VirtualCommunicationSpace>>
    ) -> Self {
        Self {
            port: port.unwrap_or(DEFAULT_IPC_PORT),
            sound_speed_m_per_s: DEFAULT_SOUND_SPEED_M_PER_S,
            local_addr: None,
            communication_space,
            clients: Arc::new(RwLock::new(HashMap::new())),
            shutdown_tx: None,
        }
    }
    
    /// Set the sound speed used to model travel time. Call it before `start`.
    pub fn with_sound_speed(mut self, speed_m_per_s: f64) -> Result<Self, EmulatorError> {
        self.sound_speed_m_per_s = validate_sound_speed(speed_m_per_s)?;
        Ok(self)
    }
    
    /// Start the IPC server
    pub async fn start(&mut self) -> Result<(), EmulatorError> {
        let addr = format!("127.0.0.1:{}", self.port);
        let listener = TcpListener::bind(&addr).await
            .map_err(|e| EmulatorError::ConfigError(format!("Failed to bind to {}: {}", addr, e)))?;
        let local_addr = listener.local_addr()?;
        self.local_addr = Some(local_addr);
        
        tracing::info!("IPC server listening on {}", local_addr);
        
        let (shutdown_tx, mut shutdown_rx) = broadcast::channel(1);
        self.shutdown_tx = Some(shutdown_tx.clone());
        
        let communication_space = self.communication_space.clone();
        let clients = self.clients.clone();
        let sound_speed = self.sound_speed_m_per_s;
        
        tokio::spawn(async move {
            loop {
                tokio::select! {
                    result = listener.accept() => {
                        match result {
                            Ok((stream, addr)) => {
                                tracing::info!("New client connected: {}", addr);
                                
                                let connection = Connection {
                                    addr,
                                    communication_space: communication_space.clone(),
                                    clients: clients.clone(),
                                    sound_speed,
                                };
                                let shutdown_rx = shutdown_tx.subscribe();
                                
                                tokio::spawn(async move {
                                    if let Err(e) = connection.serve(stream, shutdown_rx).await {
                                        tracing::warn!("Client {} error: {}", addr, e);
                                    }
                                    connection.clients.write().await.remove(&addr);
                                    tracing::info!("Client {} disconnected", addr);
                                });
                            }
                            Err(e) => {
                                tracing::error!("Failed to accept connection: {}", e);
                            }
                        }
                    }
                    _ = shutdown_rx.recv() => {
                        tracing::info!("IPC server shutting down");
                        break;
                    }
                }
            }
        });
        
        Ok(())
    }
    
    /// Get the communication space for broadcasting messages
    pub fn get_communication_space(&self) -> Arc<RwLock<VirtualCommunicationSpace>> {
        self.communication_space.clone()
    }
    
    /// Get connected clients information
    pub async fn get_clients(&self) -> Vec<ClientInfo> {
        let clients_guard = self.clients.read().await;
        clients_guard.values().cloned().collect()
    }
    
    /// Shutdown the server
    pub async fn shutdown(&self) -> Result<(), EmulatorError> {
        if let Some(shutdown_tx) = &self.shutdown_tx {
            let _ = shutdown_tx.send(());
        }
        Ok(())
    }
    
    /// Address the server listens on, once started
    pub fn local_addr(&self) -> Option<SocketAddr> {
        self.local_addr
    }
    
    /// Get server port: the bound one once started, else the configured one
    pub fn port(&self) -> u16 {
        self.local_addr.map_or(self.port, |addr| addr.port())
    }
}

/// One connected client
struct Connection {
    addr: SocketAddr,
    communication_space: Arc<RwLock<VirtualCommunicationSpace>>,
    clients: Clients,
    sound_speed: f64,
}

impl Connection {
    async fn serve(
        &self,
        stream: TcpStream,
        mut shutdown_rx: broadcast::Receiver<()>,
    ) -> Result<(), EmulatorError> {
        // Frames are small and their arrival time matters
        stream.set_nodelay(true)?;
        let (read_half, write_half) = stream.into_split();
        let (outgoing, queued) = mpsc::channel(OUTGOING_QUEUE);
        let writer = write_messages(write_half, queued);
        tokio::pin!(writer);
        
        tokio::select! {
            result = &mut writer => result,
            result = self.read_messages(read_half, outgoing) => {
                // The queue is closed now: send what is left, such as the reason for closing
                let _ = tokio::time::timeout(FLUSH_TIMEOUT, writer).await;
                result
            }
            _ = shutdown_rx.recv() => Ok(()),
        }
    }
    
    /// Handle requests until the client disconnects or breaks the protocol
    async fn read_messages(
        &self,
        mut stream: OwnedReadHalf,
        outgoing: mpsc::Sender<IpcMessage>,
    ) -> Result<(), EmulatorError> {
        let mut buffer = vec![0u8; 8192];
        let mut decoder = FrameDecoder::new();
        // Dropping a JoinSet stops its forwarder and the signals still in flight
        let mut subscriptions: HashMap<String, JoinSet<()>> = HashMap::new();
        
        loop {
            let count = stream.read(&mut buffer).await?;
            if count == 0 {
                return Ok(());
            }
            decoder.push(&buffer[..count]);
            loop {
                match decoder.next_message() {
                    Ok(Some(message)) => {
                        self.process_message(message, &outgoing, &mut subscriptions).await?;
                    }
                    Ok(None) => break,
                    Err(e) => {
                        let message = e.to_string();
                        send(&outgoing, IpcMessage::Error { message: message.clone() }).await?;
                        return Err(EmulatorError::ChannelError(message));
                    }
                }
            }
        }
    }
    
    /// Process a message from the client
    async fn process_message(
        &self,
        message: IpcMessage,
        outgoing: &mpsc::Sender<IpcMessage>,
        subscriptions: &mut HashMap<String, JoinSet<()>>,
    ) -> Result<(), EmulatorError> {
        match message {
            IpcMessage::Subscribe { channel_name, receiver_id, receiver_position } => {
                if let Some(position) = receiver_position {
                    if let Err(e) = MovementPatternValidator::validate_position(position) {
                        return send(outgoing, IpcMessage::Error {
                            message: format!("Invalid receiver position: {}", e),
                        }).await;
                    }
                }
                tracing::info!("Client {} subscribing to channel '{}' with ID {}", self.addr, channel_name, receiver_id);
                
                let messages = self.communication_space.write().await
                    .get_or_create_channel(&channel_name)
                    .subscribe();
                
                {
                    let mut clients = self.clients.write().await;
                    let client = clients.entry(self.addr).or_insert_with(|| ClientInfo {
                        id: receiver_id,
                        address: self.addr,
                        subscribed_channels: Vec::new(),
                    });
                    if !client.subscribed_channels.contains(&channel_name) {
                        client.subscribed_channels.push(channel_name.clone());
                    }
                }
                
                // Queued before the forwarder starts, so the client sees it first
                send(outgoing, IpcMessage::Ack).await?;
                
                let mut forwarder = JoinSet::new();
                match receiver_position {
                    Some(position) => forwarder.spawn(
                        forward_propagated(messages, position, self.sound_speed, outgoing.clone())
                    ),
                    None => forwarder.spawn(forward_directly(messages, outgoing.clone())),
                };
                subscriptions.insert(channel_name, forwarder);
                Ok(())
            }
            
            IpcMessage::Unsubscribe { channel_name, receiver_id: _ } => {
                tracing::info!("Client {} unsubscribing from channel '{}'", self.addr, channel_name);
                subscriptions.remove(&channel_name);
                if let Some(client) = self.clients.write().await.get_mut(&self.addr) {
                    client.subscribed_channels.retain(|name| name != &channel_name);
                }
                send(outgoing, IpcMessage::Ack).await
            }
            
            IpcMessage::ListChannels => {
                let channels = self.communication_space.read().await.list_channels();
                send(outgoing, IpcMessage::ChannelList { channels }).await
            }
            
            IpcMessage::Heartbeat => send(outgoing, IpcMessage::Ack).await,
            
            _ => send(outgoing, IpcMessage::Error {
                message: "Unexpected message type from client".to_string(),
            }).await,
        }
    }
}

/// Queue a message for the client
async fn send(outgoing: &mpsc::Sender<IpcMessage>, message: IpcMessage) -> Result<(), EmulatorError> {
    outgoing.send(message).await
        .map_err(|_| EmulatorError::ChannelError("Client connection closed".to_string()))
}

/// Write queued messages to the client. It is the only writer of the stream, so
/// frames never interleave.
async fn write_messages(
    mut stream: OwnedWriteHalf,
    mut queued: mpsc::Receiver<IpcMessage>,
) -> Result<(), EmulatorError> {
    while let Some(message) = queued.recv().await {
        let frame = encode_frame(&message)
            .map_err(|e| EmulatorError::ChannelError(e.to_string()))?;
        stream.write_all(&frame).await?;
    }
    Ok(())
}

/// Next message of a channel, or `None` once the channel is closed
async fn next_message(messages: &mut broadcast::Receiver<VirtualMessage>) -> Option<VirtualMessage> {
    loop {
        match messages.recv().await {
            Ok(message) => return Some(message),
            Err(broadcast::error::RecvError::Lagged(skipped)) => {
                tracing::warn!("Client too slow, {} messages skipped", skipped);
            }
            Err(broadcast::error::RecvError::Closed) => return None,
        }
    }
}

/// Forward the messages of a channel without travel time
async fn forward_directly(
    mut messages: broadcast::Receiver<VirtualMessage>,
    outgoing: mpsc::Sender<IpcMessage>,
) {
    while let Some(message) = next_message(&mut messages).await {
        if outgoing.send(IpcMessage::VirtualMessage(message)).await.is_err() {
            return;
        }
    }
}

/// Forward the messages of a channel when they reach the receiver. Every signal
/// travels on its own, so one from a near beacon overtakes one from a far beacon.
async fn forward_propagated(
    mut messages: broadcast::Receiver<VirtualMessage>,
    receiver_position: GeodeticPosition,
    sound_speed: f64,
    outgoing: mpsc::Sender<IpcMessage>,
) {
    let mut in_flight = JoinSet::new();
    loop {
        tokio::select! {
            message = next_message(&mut messages), if in_flight.len() < MAX_IN_FLIGHT => {
                let Some(message) = message else { break };
                let arrival_time_us = match arrival_time_us(&message, &receiver_position, sound_speed) {
                    Ok(time) => time,
                    Err(e) => {
                        tracing::error!("Beacon {} has an invalid transmission time: {}", message.beacon_id, e);
                        continue;
                    }
                };
                let outgoing = outgoing.clone();
                in_flight.spawn(async move {
                    let remaining_us = arrival_time_us.saturating_sub(unix_time_us());
                    tokio::time::sleep(Duration::from_micros(remaining_us)).await;
                    // Fails only when the connection is closing
                    let _ = outgoing.send(IpcMessage::PropagatedMessage { message, arrival_time_us }).await;
                });
            }
            Some(_) = in_flight.join_next() => {}
        }
    }
    while in_flight.join_next().await.is_some() {}
}

/// Time at which a signal reaches the receiver, Unix microseconds
fn arrival_time_us(
    message: &VirtualMessage,
    receiver_position: &GeodeticPosition,
    sound_speed: f64,
) -> Result<u64, SystemTimeError> {
    let transmit_time_us = message.timestamp.duration_since(UNIX_EPOCH)?.as_micros() as u64;
    let travel_time_s = slant_range_m(&message.position, receiver_position) / sound_speed;
    Ok(transmit_time_us + (travel_time_s * 1e6).round() as u64)
}

#[cfg(test)]
mod tests {
    use super::*;
    use uuid::Uuid;

    const CLIENT_TIMEOUT: Duration = Duration::from_secs(10);

    fn position(latitude: f64, longitude: f64, depth: f64) -> GeodeticPosition {
        GeodeticPosition { latitude, longitude, depth }
    }

    fn message_at(id: u128, position: GeodeticPosition, transmit_time_us: u64) -> VirtualMessage {
        VirtualMessage {
            beacon_id: Uuid::from_u128(id),
            timestamp: UNIX_EPOCH + Duration::from_micros(transmit_time_us),
            position,
            message_data: vec![0x01, 0x02, 0x03],
            signal_quality: 255,
        }
    }

    async fn started_server() -> IpcServer {
        let mut server = IpcServer::new(Some(0));
        server.start().await.unwrap();
        server
    }

    async fn broadcast(server: &IpcServer, channel: &str, message: VirtualMessage) {
        let channel = server.get_communication_space().write().await.get_or_create_channel(channel);
        channel.broadcast_message(message).await.unwrap();
    }

    struct Client {
        stream: TcpStream,
        decoder: FrameDecoder,
    }

    impl Client {
        async fn connect(server: &IpcServer) -> Self {
            let stream = TcpStream::connect(server.local_addr().unwrap()).await.unwrap();
            Self { stream, decoder: FrameDecoder::new() }
        }

        async fn send(&mut self, message: &IpcMessage) {
            self.stream.write_all(&encode_frame(message).unwrap()).await.unwrap();
        }

        /// Next message, or `None` when the server closed the connection
        async fn receive(&mut self) -> Option<IpcMessage> {
            tokio::time::timeout(CLIENT_TIMEOUT, async {
                loop {
                    if let Some(message) = self.decoder.next_message().unwrap() {
                        return Some(message);
                    }
                    let mut buffer = [0u8; 1024];
                    match self.stream.read(&mut buffer).await.unwrap() {
                        0 => return None,
                        count => self.decoder.push(&buffer[..count]),
                    }
                }
            }).await.expect("no answer from the server")
        }

        async fn subscribe(&mut self, channel: &str, receiver_position: Option<GeodeticPosition>) {
            self.send(&subscribe_request(channel, receiver_position)).await;
            assert!(matches!(self.receive().await, Some(IpcMessage::Ack)));
        }

        async fn receive_virtual(&mut self) -> VirtualMessage {
            match self.receive().await {
                Some(IpcMessage::VirtualMessage(message)) => message,
                other => panic!("expected VirtualMessage, got {other:?}"),
            }
        }

        async fn receive_propagated(&mut self) -> (VirtualMessage, u64) {
            match self.receive().await {
                Some(IpcMessage::PropagatedMessage { message, arrival_time_us }) => (message, arrival_time_us),
                other => panic!("expected PropagatedMessage, got {other:?}"),
            }
        }
    }

    fn subscribe_request(channel: &str, receiver_position: Option<GeodeticPosition>) -> IpcMessage {
        IpcMessage::Subscribe {
            channel_name: channel.to_string(),
            receiver_id: 1,
            receiver_position,
        }
    }

    #[tokio::test]
    async fn port_zero_exposes_the_bound_address() {
        let mut server = IpcServer::new(Some(0));
        assert_eq!(server.local_addr(), None);
        assert_eq!(server.port(), 0);

        server.start().await.unwrap();

        let addr = server.local_addr().unwrap();
        assert_ne!(addr.port(), 0);
        assert_eq!(server.port(), addr.port());
        let mut client = Client::connect(&server).await;
        client.send(&IpcMessage::Heartbeat).await;
        assert!(matches!(client.receive().await, Some(IpcMessage::Ack)));

        server.shutdown().await.unwrap();
        assert!(client.receive().await.is_none(), "shutdown closes the connection");
    }

    #[test]
    fn default_port_is_the_documented_one() {
        assert_eq!(IpcServer::new(None).port(), 8765);
    }

    #[tokio::test]
    async fn occupied_port_is_an_error() {
        let first = started_server().await;
        let mut second = IpcServer::new(Some(first.port()));
        assert!(matches!(second.start().await, Err(EmulatorError::ConfigError(_))));
    }

    // Regression: a read was decoded as exactly one message.
    #[tokio::test]
    async fn split_and_merged_frames_are_answered() {
        let server = started_server().await;
        let mut client = Client::connect(&server).await;
        client.stream.set_nodelay(true).unwrap();
        client.subscribe("beacons", None).await;

        // Half a request, then a beacon message that makes the server write, then the rest
        let request = encode_frame(&IpcMessage::ListChannels).unwrap();
        client.stream.write_all(&request[..5]).await.unwrap();
        broadcast(&server, "beacons", message_at(1, position(1.0, 2.0, 3.0), 1_000_001)).await;
        assert_eq!(client.receive_virtual().await.beacon_id, Uuid::from_u128(1));
        client.stream.write_all(&request[5..]).await.unwrap();
        match client.receive().await {
            Some(IpcMessage::ChannelList { channels }) => assert_eq!(channels, ["beacons"]),
            other => panic!("expected ChannelList, got {other:?}"),
        }

        // Two requests in one write
        let mut requests = encode_frame(&IpcMessage::Heartbeat).unwrap();
        requests.extend(encode_frame(&IpcMessage::ListChannels).unwrap());
        client.stream.write_all(&requests).await.unwrap();
        assert!(matches!(client.receive().await, Some(IpcMessage::Ack)));
        assert!(matches!(client.receive().await, Some(IpcMessage::ChannelList { .. })));
    }

    #[tokio::test]
    async fn broken_frame_is_reported_and_closes_the_connection() {
        let server = started_server().await;
        let mut client = Client::connect(&server).await;
        client.stream.write_all(&u32::MAX.to_le_bytes()).await.unwrap();
        match client.receive().await {
            Some(IpcMessage::Error { message }) => assert!(message.contains("exceeds the limit"), "{message}"),
            other => panic!("expected Error, got {other:?}"),
        }
        assert!(client.receive().await.is_none());
    }

    #[tokio::test]
    async fn server_only_message_is_refused_and_the_connection_survives() {
        let server = started_server().await;
        let mut client = Client::connect(&server).await;
        client.send(&IpcMessage::Ack).await;
        assert!(matches!(client.receive().await, Some(IpcMessage::Error { .. })));
        client.send(&IpcMessage::Heartbeat).await;
        assert!(matches!(client.receive().await, Some(IpcMessage::Ack)));
    }

    // Regression: with several subscriptions only one channel was polled.
    #[tokio::test]
    async fn all_subscribed_channels_are_served() {
        let server = started_server().await;
        let mut client = Client::connect(&server).await;
        for channel in ["a", "b", "c"] {
            client.subscribe(channel, None).await;
        }
        for (id, channel) in [(1, "a"), (2, "b"), (3, "c"), (4, "a")] {
            broadcast(&server, channel, message_at(id, position(1.0, 2.0, 3.0), 1_000_001)).await;
            let received = client.receive_virtual().await;
            assert_eq!(received.beacon_id, Uuid::from_u128(id));
            assert_eq!(received.timestamp, UNIX_EPOCH + Duration::from_micros(1_000_001));
        }
        assert_eq!(server.get_clients().await[0].subscribed_channels, ["a", "b", "c"]);
    }

    #[tokio::test]
    async fn unsubscribed_channel_is_silent() {
        let server = started_server().await;
        let mut client = Client::connect(&server).await;
        client.subscribe("a", None).await;
        client.subscribe("b", None).await;
        client.send(&IpcMessage::Unsubscribe { channel_name: "a".to_string(), receiver_id: 1 }).await;
        assert!(matches!(client.receive().await, Some(IpcMessage::Ack)));

        broadcast(&server, "a", message_at(1, position(1.0, 2.0, 3.0), 1)).await;
        broadcast(&server, "b", message_at(2, position(1.0, 2.0, 3.0), 1)).await;
        assert_eq!(client.receive_virtual().await.beacon_id, Uuid::from_u128(2));
    }

    #[tokio::test]
    async fn arrival_time_is_transmission_plus_travel_time() {
        let mut server = IpcServer::new(Some(0)).with_sound_speed(1480.0).unwrap();
        server.start().await.unwrap();
        let mut client = Client::connect(&server).await;
        // Straight below the beacon, so the range is the depth difference
        client.subscribe("beacons", Some(position(45.0, 10.0, 305.0))).await;

        let sent_us = unix_time_us();
        broadcast(&server, "beacons", message_at(1, position(45.0, 10.0, 5.0), sent_us)).await;
        let (message, arrival_us) = client.receive_propagated().await;
        let received_us = unix_time_us();

        // 300 m at 1480 m/s
        let expected_us = sent_us + 202_703;
        assert!(arrival_us.abs_diff(expected_us) <= 1, "{arrival_us} instead of {expected_us}");
        assert_eq!(message.timestamp, UNIX_EPOCH + Duration::from_micros(sent_us));
        assert!(received_us >= arrival_us, "delivered {} us early", arrival_us - received_us);
    }

    #[tokio::test]
    async fn near_beacon_overtakes_far_beacon() {
        let server = started_server().await;
        let mut client = Client::connect(&server).await;
        client.subscribe("beacons", Some(position(45.0, 10.0, 0.0))).await;

        let sent_us = unix_time_us();
        // 1500 m and 15 m away: 1 s and 10 ms at 1500 m/s
        broadcast(&server, "beacons", message_at(1, position(45.0, 10.0, 1500.0), sent_us)).await;
        broadcast(&server, "beacons", message_at(2, position(45.0, 10.0, 15.0), sent_us + 1000)).await;

        let (first, first_arrival_us) = client.receive_propagated().await;
        let (second, second_arrival_us) = client.receive_propagated().await;
        assert_eq!(first.beacon_id, Uuid::from_u128(2));
        assert!(first_arrival_us.abs_diff(sent_us + 11_000) <= 1);
        assert_eq!(second.beacon_id, Uuid::from_u128(1));
        assert!(second_arrival_us.abs_diff(sent_us + 1_000_000) <= 1);
    }

    #[tokio::test]
    async fn invalid_receiver_position_is_rejected() {
        let server = started_server().await;
        let mut client = Client::connect(&server).await;
        for invalid in [
            position(f64::NAN, 10.0, 5.0),
            position(45.0, f64::INFINITY, 5.0),
            position(90.1, 10.0, 5.0),
            position(45.0, -180.1, 5.0),
            position(45.0, 10.0, -0.1),
            position(45.0, 10.0, f64::NAN),
        ] {
            client.send(&subscribe_request("beacons", Some(invalid))).await;
            match client.receive().await {
                Some(IpcMessage::Error { message }) => {
                    assert!(message.starts_with("Invalid receiver position"), "{message}")
                }
                other => panic!("expected Error for {invalid:?}, got {other:?}"),
            }
        }
        assert!(server.get_clients().await.is_empty(), "nothing was subscribed");
    }

    #[test]
    fn sound_speed_is_limited_to_natural_water() {
        for valid in [1400.0, 1500.0, 1600.0] {
            assert_eq!(validate_sound_speed(valid).unwrap(), valid);
        }
        for invalid in [1399.9, 1600.1, 0.0, f64::NAN, f64::INFINITY] {
            assert!(matches!(validate_sound_speed(invalid), Err(EmulatorError::ConfigError(_))));
            assert!(IpcServer::new(Some(0)).with_sound_speed(invalid).is_err());
        }
    }

    // Travel time in flight must not delay replies, and concurrent forwarders must not mix frames
    #[tokio::test]
    async fn concurrent_channels_keep_frames_intact() {
        let server = started_server().await;
        let mut client = Client::connect(&server).await;
        client.subscribe("direct", None).await;
        client.subscribe("propagated", Some(position(45.0, 10.0, 15.0))).await;
        for id in 0..100 {
            broadcast(&server, "direct", message_at(id, position(45.0, 10.0, 0.0), 1)).await;
            broadcast(&server, "propagated", message_at(id, position(45.0, 10.0, 0.0), unix_time_us())).await;
        }
        let (mut direct, mut propagated) = (0, 0);
        while direct + propagated < 200 {
            match client.receive().await {
                Some(IpcMessage::VirtualMessage(_)) => direct += 1,
                Some(IpcMessage::PropagatedMessage { .. }) => propagated += 1,
                other => panic!("unexpected {other:?}"),
            }
        }
        assert_eq!((direct, propagated), (100, 100));
    }
}
