use crate::live::LiveReceiver;
use crate::solver::{PositionFix, SolverConfig};
use crate::{describe_fix, sample_anchors, Error, SAMPLE_POSITION};
use shared_positioning::geodesy::slant_range_m;
use shared_positioning::{unix_time_us, GeodeticPosition, MessageBuilder, MessageParser, RawMessage};
use std::time::Duration;
use uuid::Uuid;

/// Demonstration of the way from beacon messages to a position, without an emulator
pub fn virtual_receiver_demo() -> Result<(), Error> {
    println!("=== VIRTUAL RECEIVER DEMO ===\n");
    let fix = simulate(unix_time_us())?;
    println!("{}", describe_fix(&fix));
    println!("True position: {SAMPLE_POSITION:?}");
    Ok(())
}

/// Let every beacon of the sample data transmit once at `sent_us`, and compute
/// the position from what a receiver at `SAMPLE_POSITION` hears.
fn simulate(sent_us: u64) -> Result<PositionFix, Error> {
    let config = SolverConfig::default();
    let sound_speed_mps = config.sound_speed_mps;
    let mut receiver = LiveReceiver::new(config, Duration::from_secs(5));
    let (builder, mut parser) = (MessageBuilder::new(), MessageParser::new());
    let mut last_arrival_us = sent_us;
    for (sequence, anchor) in (1u16..).zip(sample_anchors()?) {
        let position = GeodeticPosition {
            latitude: anchor.position.lat,
            longitude: anchor.position.lon,
            depth: anchor.position.depth,
        };
        let travel_time_s = slant_range_m(&position, &SAMPLE_POSITION) / sound_speed_mps;
        let received_at_us = sent_us + (travel_time_s * 1e6) as u64;
        let raw = RawMessage {
            data: builder.build_v4_message(Uuid::new_v4(), position, 255, sequence, sent_us)?,
            received_at_us,
            transceiver_id: 1,
            signal_strength: Some(255),
        };
        let message = parser.parse_message(&raw)?;
        println!("Beacon {} heard after {:.1} ms", message.source_id(), travel_time_s * 1e3);
        receiver.on_message(&message, received_at_us)?;
        last_arrival_us = last_arrival_us.max(received_at_us);
    }
    println!();
    Ok(receiver.solve_at(last_arrival_us, None)?)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn demo_finds_the_true_position() {
        let fix = simulate(unix_time_us()).unwrap();
        let fixed = GeodeticPosition { latitude: fix.latitude, longitude: fix.longitude, depth: SAMPLE_POSITION.depth };
        // Depth is carried as f32 and times are cut to 1 us: millimetres
        assert!(slant_range_m(&fixed, &SAMPLE_POSITION) < 0.1, "{fix:?}");
        assert!((fix.depth_m.unwrap() - SAMPLE_POSITION.depth).abs() <= fix.vertical_accuracy_m, "{fix:?}");
    }
}
