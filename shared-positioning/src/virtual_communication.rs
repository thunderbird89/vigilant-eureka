//! Message types and stream framing for the link between `beacon-emulator` and
//! `receiver`.

use serde::{Serialize, Deserialize, Serializer, Deserializer};
use std::time::{SystemTime, UNIX_EPOCH, Duration};
use uuid::Uuid;
use crate::GeodeticPosition;

/// Message transmitted in virtual communication space
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VirtualMessage {
    pub beacon_id: Uuid,
    /// Transmission time, serialised as Unix microseconds
    #[serde(
        serialize_with = "serialize_system_time",
        deserialize_with = "deserialize_system_time"
    )]
    pub timestamp: SystemTime,
    pub position: GeodeticPosition,
    pub message_data: Vec<u8>,
    pub signal_quality: u8,
}

/// IPC protocol messages for virtual communication
///
/// Send these with [`encode_frame`] and read them with [`FrameDecoder`]: TCP does
/// not preserve message boundaries.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum IpcMessage {
    /// Subscribe to a virtual channel
    Subscribe {
        channel_name: String,
        receiver_id: u8,
        /// True position of the simulated receiver. With it, the emulator models
        /// the travel time of each signal and answers with `PropagatedMessage`.
        receiver_position: Option<GeodeticPosition>,
    },
    /// Unsubscribe from a virtual channel
    Unsubscribe { channel_name: String, receiver_id: u8 },
    /// Virtual beacon message broadcast, without travel time
    VirtualMessage(VirtualMessage),
    /// Virtual beacon message as heard at the simulated receiver position
    PropagatedMessage {
        message: VirtualMessage,
        /// Arrival time at the receiver, Unix microseconds
        arrival_time_us: u64,
    },
    /// Acknowledgment response
    Ack,
    /// Error response
    Error { message: String },
    /// Heartbeat/keepalive
    Heartbeat,
    /// List available channels
    ListChannels,
    /// Channel list response
    ChannelList { channels: Vec<String> },
}

/// Largest payload accepted in one frame. Bounds what a corrupt length can make
/// the reader allocate.
const MAX_FRAME_BYTES: usize = 1 << 20;
const LENGTH_PREFIX_BYTES: usize = 4;

/// Framing error. The stream position is lost, so the connection must be closed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FrameError {
    /// The frame is longer than the protocol allows
    TooLarge { length: usize },
    /// The payload is not a valid message
    Malformed(String),
}

impl std::fmt::Display for FrameError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FrameError::TooLarge { length } => {
                write!(f, "IPC frame of {} bytes exceeds the limit of {}", length, MAX_FRAME_BYTES)
            }
            FrameError::Malformed(details) => write!(f, "Malformed IPC message: {}", details),
        }
    }
}

impl std::error::Error for FrameError {}

/// Encode a message for the stream: `u32` little-endian length, then the payload.
pub fn encode_frame(message: &IpcMessage) -> Result<Vec<u8>, FrameError> {
    let payload = bincode::serialize(message).map_err(|e| FrameError::Malformed(e.to_string()))?;
    if payload.len() > MAX_FRAME_BYTES {
        return Err(FrameError::TooLarge { length: payload.len() });
    }
    let mut frame = Vec::with_capacity(LENGTH_PREFIX_BYTES + payload.len());
    frame.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    frame.extend_from_slice(&payload);
    Ok(frame)
}

/// Splits a byte stream back into messages, however the bytes were chunked.
#[derive(Debug, Default)]
pub struct FrameDecoder {
    buffer: Vec<u8>,
}

impl FrameDecoder {
    pub fn new() -> Self {
        Self::default()
    }

    /// Add bytes read from the stream.
    pub fn push(&mut self, bytes: &[u8]) {
        self.buffer.extend_from_slice(bytes);
    }

    /// Take the next complete message, or `None` if more bytes are needed.
    /// Call it repeatedly: one read can complete several messages.
    pub fn next_message(&mut self) -> Result<Option<IpcMessage>, FrameError> {
        let Some(prefix) = self.buffer.first_chunk::<LENGTH_PREFIX_BYTES>() else {
            return Ok(None);
        };
        let length = u32::from_le_bytes(*prefix) as usize;
        if length > MAX_FRAME_BYTES {
            return Err(FrameError::TooLarge { length });
        }
        let end = LENGTH_PREFIX_BYTES + length;
        if self.buffer.len() < end {
            return Ok(None);
        }
        let message = bincode::deserialize(&self.buffer[LENGTH_PREFIX_BYTES..end])
            .map_err(|e| FrameError::Malformed(e.to_string()))?;
        self.buffer.drain(..end);
        Ok(Some(message))
    }
}

// Custom serialization for SystemTime
fn serialize_system_time<S>(
    time: &SystemTime,
    serializer: S,
) -> Result<S::Ok, S::Error>
where
    S: Serializer,
{
    let duration = time.duration_since(UNIX_EPOCH)
        .map_err(serde::ser::Error::custom)?;
    serializer.serialize_u64(duration.as_micros() as u64)
}

fn deserialize_system_time<'de, D>(
    deserializer: D,
) -> Result<SystemTime, D::Error>
where
    D: Deserializer<'de>,
{
    let micros: u64 = u64::deserialize(deserializer)?;
    Ok(UNIX_EPOCH + Duration::from_micros(micros))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn message(time_us: u64) -> IpcMessage {
        IpcMessage::PropagatedMessage {
            message: VirtualMessage {
                beacon_id: Uuid::from_u128(7),
                timestamp: UNIX_EPOCH + Duration::from_micros(time_us),
                position: GeodeticPosition { latitude: 1.0, longitude: 2.0, depth: 3.0 },
                message_data: vec![1, 2, 3],
                signal_quality: 200,
            },
            arrival_time_us: time_us + 5,
        }
    }

    fn times(decoder: &mut FrameDecoder) -> Vec<u64> {
        let mut times = Vec::new();
        while let Some(decoded) = decoder.next_message().unwrap() {
            match decoded {
                IpcMessage::PropagatedMessage { message, arrival_time_us } => {
                    let sent = message.timestamp.duration_since(UNIX_EPOCH).unwrap().as_micros() as u64;
                    assert_eq!(arrival_time_us, sent + 5);
                    times.push(sent);
                }
                other => panic!("unexpected message {other:?}"),
            }
        }
        times
    }

    #[test]
    fn oversized_frame_is_rejected_before_it_is_buffered() {
        let mut decoder = FrameDecoder::new();
        decoder.push(&u32::MAX.to_le_bytes());
        assert_eq!(
            decoder.next_message().unwrap_err(),
            FrameError::TooLarge { length: u32::MAX as usize }
        );
        let huge = IpcMessage::Error { message: "x".repeat(MAX_FRAME_BYTES) };
        assert!(matches!(encode_frame(&huge), Err(FrameError::TooLarge { .. })));
    }

    #[test]
    fn malformed_payload_is_an_error() {
        let mut decoder = FrameDecoder::new();
        decoder.push(&4u32.to_le_bytes());
        decoder.push(&[0xFF; 4]);
        let error = decoder.next_message().unwrap_err();
        assert!(matches!(error, FrameError::Malformed(_)));
        assert!(error.to_string().starts_with("Malformed IPC message"));
    }

    proptest! {
        // Regression: each read used to be decoded as exactly one message, and
        // timestamps were cut to whole seconds.
        #[test]
        fn stream_survives_any_chunking(
            sent in prop::collection::vec(0u64..4_000_000_000_000_000, 1..8),
            chunk in 1usize..400,
        ) {
            let stream: Vec<u8> =
                sent.iter().flat_map(|t| encode_frame(&message(*t)).unwrap()).collect();
            let mut decoder = FrameDecoder::new();
            let mut received = Vec::new();
            for bytes in stream.chunks(chunk) {
                decoder.push(bytes);
                received.extend(times(&mut decoder));
            }
            prop_assert_eq!(received, sent);
        }
    }
}
