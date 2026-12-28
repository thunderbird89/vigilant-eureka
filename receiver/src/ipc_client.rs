//! TCP client for the IPC server of the beacon emulator.

use std::io::Write;
use std::net::ToSocketAddrs;
use std::sync::Arc;
use std::time::Duration;

use shared_positioning::{encode_frame, CommError, FrameDecoder, IpcMessage, VirtualMessage};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::tcp::{OwnedReadHalf, OwnedWriteHalf};
use tokio::net::TcpStream;
use tokio::sync::{mpsc, Mutex};
use tokio::task::JoinHandle;

/// Default address of the IPC server
pub const DEFAULT_IPC_HOST: &str = "127.0.0.1";
pub const DEFAULT_IPC_PORT: u16 = 8765;

const CONNECT_TIMEOUT: Duration = Duration::from_secs(5);

/// Address of the IPC server
#[derive(Debug, Clone, PartialEq)]
pub struct IpcServer {
    pub host: String,
    pub port: u16,
}

/// A beacon signal together with the time it arrived
#[derive(Debug, Clone)]
pub struct ReceivedSignal {
    pub message: VirtualMessage,
    /// Arrival time as modelled by the emulator, Unix microseconds
    pub received_at_us: u64,
}

/// Open connection to the beacon emulator, subscribed to one channel
pub struct IpcClient {
    writer: Arc<Mutex<OwnedWriteHalf>>,
    /// Signals in order. The reason why the connection was lost comes last.
    signals: mpsc::UnboundedReceiver<Result<ReceivedSignal, CommError>>,
    reader: JoinHandle<()>,
}

impl IpcClient {
    /// Connect to the server and send `subscription`.
    pub async fn connect(server: &IpcServer, subscription: &IpcMessage) -> Result<Self, CommError> {
        let (server, subscription) = (server.clone(), subscription.clone());
        let stream = tokio::task::spawn_blocking(move || dial(&server, &subscription))
            .await
            .map_err(|e| CommError::ConnectionFailed(e.to_string()))??;
        Self::start(stream)
    }

    /// As [`IpcClient::connect`], for callers that cannot await. Blocks the thread
    /// until the connection is open, and must be called within a Tokio runtime.
    pub fn connect_blocking(server: &IpcServer, subscription: &IpcMessage) -> Result<Self, CommError> {
        Self::start(dial(server, subscription)?)
    }

    fn start(stream: std::net::TcpStream) -> Result<Self, CommError> {
        let runtime = tokio::runtime::Handle::try_current()
            .map_err(|e| CommError::ConnectionFailed(e.to_string()))?;
        stream.set_nonblocking(true).map_err(connection_error)?;
        let (read_half, write_half) = TcpStream::from_std(stream).map_err(connection_error)?.into_split();
        let writer = Arc::new(Mutex::new(write_half));
        let (sender, signals) = mpsc::unbounded_channel();
        let reader = runtime.spawn(read_signals(read_half, writer.clone(), sender));
        Ok(Self { writer, signals, reader })
    }

    /// Take the next signal without waiting. `None` if none has arrived.
    pub fn try_recv(&mut self) -> Result<Option<ReceivedSignal>, CommError> {
        match self.signals.try_recv() {
            Ok(signal) => signal.map(Some),
            Err(mpsc::error::TryRecvError::Empty) => Ok(None),
            Err(mpsc::error::TryRecvError::Disconnected) => Err(CommError::NotConnected),
        }
    }

    /// Wait for the next signal. Cancel safe.
    pub async fn recv(&mut self) -> Result<ReceivedSignal, CommError> {
        self.signals.recv().await.unwrap_or(Err(CommError::NotConnected))
    }

    /// False as soon as either side has closed the connection
    pub fn is_connected(&self) -> bool {
        !self.reader.is_finished()
    }

    #[cfg(test)]
    pub(crate) fn queued(&self) -> usize {
        self.signals.len()
    }

    /// Send a last message and close the connection.
    pub async fn disconnect(self, farewell: &IpcMessage) {
        let mut writer = self.writer.lock().await;
        // The server may be gone already, which is just as well
        if let Ok(frame) = encode_frame(farewell) {
            let _ = writer.write_all(&frame).await;
        }
        let _ = writer.shutdown().await;
    }
}

impl Drop for IpcClient {
    fn drop(&mut self) {
        self.reader.abort();
    }
}

fn connection_error(error: std::io::Error) -> CommError {
    CommError::ConnectionFailed(error.to_string())
}

/// Open the connection and subscribe, blocking the thread.
fn dial(server: &IpcServer, subscription: &IpcMessage) -> Result<std::net::TcpStream, CommError> {
    let frame = encode_frame(subscription).map_err(|e| CommError::SerializationError(e.to_string()))?;
    let addresses = (server.host.as_str(), server.port).to_socket_addrs().map_err(connection_error)?;
    let mut failure = CommError::ConnectionFailed(format!("{} has no address", server.host));
    for address in addresses {
        match std::net::TcpStream::connect_timeout(&address, CONNECT_TIMEOUT) {
            Ok(mut stream) => {
                stream.write_all(&frame).map_err(connection_error)?;
                return Ok(stream);
            }
            Err(e) => failure = CommError::ConnectionFailed(format!("{address}: {e}")),
        }
    }
    Err(failure)
}

/// Forward signals until the connection ends, then close it and report why.
async fn read_signals(
    mut stream: OwnedReadHalf,
    writer: Arc<Mutex<OwnedWriteHalf>>,
    signals: mpsc::UnboundedSender<Result<ReceivedSignal, CommError>>,
) {
    let mut decoder = FrameDecoder::new();
    let mut buffer = [0u8; 8192];
    let reason = 'connection: loop {
        match stream.read(&mut buffer).await {
            Ok(0) => break CommError::ConnectionFailed("closed by the server".to_string()),
            Ok(count) => decoder.push(&buffer[..count]),
            Err(e) => break connection_error(e),
        }
        loop {
            let signal = match decoder.next_message() {
                Ok(Some(IpcMessage::PropagatedMessage { message, arrival_time_us })) => {
                    ReceivedSignal { message, received_at_us: arrival_time_us }
                }
                // The time of reading it says nothing about the travel time of the sound
                Ok(Some(IpcMessage::VirtualMessage(_))) => {
                    break 'connection CommError::UnsupportedOperation {
                        operation: "ranging on a signal without a modelled arrival time".to_string(),
                    };
                }
                Ok(Some(IpcMessage::Error { message })) => {
                    eprintln!("IPC server reports an error: {message}");
                    continue;
                }
                Ok(Some(_)) => continue,
                Ok(None) => break,
                Err(e) => break 'connection CommError::InvalidData { details: e.to_string() },
            };
            // Fails only if the client was dropped, which also aborts this task
            let _ = signals.send(Ok(signal));
        }
    };
    let _ = writer.lock().await.shutdown().await;
    let _ = signals.send(Err(reason));
}

/// The server side of the protocol, for tests.
#[cfg(test)]
pub(crate) mod test_server {
    use super::*;
    use tokio::net::TcpListener;

    pub async fn listen() -> (TcpListener, IpcServer) {
        let listener = TcpListener::bind((DEFAULT_IPC_HOST, 0)).await.unwrap();
        let port = listener.local_addr().unwrap().port();
        (listener, IpcServer { host: DEFAULT_IPC_HOST.to_string(), port })
    }

    /// Read messages until `count` have arrived.
    pub async fn read_messages(stream: &mut TcpStream, count: usize) -> Vec<IpcMessage> {
        let mut decoder = FrameDecoder::new();
        let mut messages = Vec::new();
        let mut buffer = [0u8; 1024];
        while messages.len() < count {
            let read = stream.read(&mut buffer).await.unwrap();
            assert!(read > 0, "connection closed after {messages:?}");
            decoder.push(&buffer[..read]);
            while let Some(message) = decoder.next_message().unwrap() {
                messages.push(message);
            }
        }
        messages
    }
}

#[cfg(test)]
mod tests {
    use super::test_server::{listen, read_messages};
    use super::*;
    use shared_positioning::GeodeticPosition;
    use std::time::SystemTime;
    use uuid::Uuid;

    fn subscription() -> IpcMessage {
        IpcMessage::Subscribe { channel_name: "test".to_string(), receiver_id: 1, receiver_position: None }
    }

    fn signal(data: u8) -> VirtualMessage {
        VirtualMessage {
            beacon_id: Uuid::from_u128(1),
            timestamp: SystemTime::now(),
            position: GeodeticPosition { latitude: 32.123, longitude: 45.476, depth: 10.0 },
            message_data: vec![data],
            signal_quality: 255,
        }
    }

    async fn connected() -> (IpcClient, TcpStream) {
        let (listener, server) = listen().await;
        let client = IpcClient::connect(&server, &subscription()).await.unwrap();
        let (mut peer, _) = listener.accept().await.unwrap();
        assert!(matches!(&read_messages(&mut peer, 1).await[0],
            IpcMessage::Subscribe { channel_name, receiver_id: 1, .. } if channel_name == "test"));
        (client, peer)
    }

    /// Regression: one read used to be decoded as exactly one message.
    #[tokio::test]
    async fn messages_survive_any_segmentation() {
        let (mut client, mut peer) = connected().await;
        let mut stream = Vec::new();
        for (i, arrival_time_us) in [(1, 111), (2, 222), (3, 333)] {
            stream.extend(encode_frame(&IpcMessage::PropagatedMessage { message: signal(i), arrival_time_us }).unwrap());
        }
        let (first, second) = stream.split_at(stream.len() / 2);
        peer.write_all(first).await.unwrap();
        let received = client.recv().await.unwrap();
        assert_eq!((received.message.message_data[0], received.received_at_us), (1, 111));
        peer.write_all(second).await.unwrap();
        for expected in [(2, 222), (3, 333)] {
            let received = client.recv().await.unwrap();
            assert_eq!((received.message.message_data[0], received.received_at_us), expected);
        }
        assert!(client.try_recv().unwrap().is_none());
    }

    #[tokio::test]
    async fn signal_without_arrival_time_is_refused() {
        let (mut client, mut peer) = connected().await;
        for message in [IpcMessage::Ack, IpcMessage::Error { message: "x".into() }, IpcMessage::VirtualMessage(signal(9))] {
            peer.write_all(&encode_frame(&message).unwrap()).await.unwrap();
        }
        assert!(matches!(client.recv().await, Err(CommError::UnsupportedOperation { .. })));
    }

    /// Regression: the client used to claim to be connected for ever.
    #[tokio::test]
    async fn server_closing_the_connection_is_reported() {
        let (mut client, mut peer) = connected().await;
        assert!(client.is_connected());
        let last = IpcMessage::PropagatedMessage { message: signal(1), arrival_time_us: 111 };
        peer.write_all(&encode_frame(&last).unwrap()).await.unwrap();
        drop(peer);
        // What was received before is still delivered
        assert_eq!(client.recv().await.unwrap().message.message_data, [1]);
        assert!(matches!(client.recv().await, Err(CommError::ConnectionFailed(_))));
        assert_eq!(client.recv().await.unwrap_err(), CommError::NotConnected);
        assert_eq!(client.try_recv().unwrap_err(), CommError::NotConnected);
        assert!(!client.is_connected());
    }

    #[tokio::test]
    async fn corrupt_stream_closes_the_connection() {
        let (mut client, mut peer) = connected().await;
        peer.write_all(&u32::MAX.to_le_bytes()).await.unwrap();
        assert!(matches!(client.recv().await, Err(CommError::InvalidData { .. })));
        // The server sees the end of the stream
        assert_eq!(peer.read(&mut [0u8; 16]).await.unwrap(), 0);
    }

    #[tokio::test]
    async fn disconnect_says_goodbye_and_closes() {
        let (client, mut peer) = connected().await;
        client.disconnect(&IpcMessage::Heartbeat).await;
        assert!(matches!(read_messages(&mut peer, 1).await[0], IpcMessage::Heartbeat));
        assert_eq!(peer.read(&mut [0u8; 16]).await.unwrap(), 0);
    }

    #[tokio::test]
    async fn connection_failure_is_an_error() {
        // Nobody listens on a port that was just released
        let (listener, server) = listen().await;
        drop(listener);
        let result = IpcClient::connect(&server, &subscription()).await;
        assert!(matches!(result, Err(CommError::ConnectionFailed(_))));

        // Regression: an address that does not parse used to panic
        let server = IpcServer { host: "not an address".to_string(), port: 1 };
        let result = IpcClient::connect(&server, &subscription()).await;
        assert!(matches!(result, Err(CommError::ConnectionFailed(_))));
    }

    #[test]
    fn needs_a_runtime() {
        let listener = std::net::TcpListener::bind((DEFAULT_IPC_HOST, 0)).unwrap();
        let server = IpcServer { host: DEFAULT_IPC_HOST.to_string(), port: listener.local_addr().unwrap().port() };
        let result = IpcClient::connect_blocking(&server, &subscription());
        assert!(matches!(result, Err(CommError::ConnectionFailed(_))));
    }
}
