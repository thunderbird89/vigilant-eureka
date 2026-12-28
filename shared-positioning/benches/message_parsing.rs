use criterion::{black_box, criterion_group, criterion_main, BenchmarkId, Criterion};
use uuid::Uuid;

use shared_positioning::{
    anchor_id_from_uuid, unix_time_us, AnchorMessage, GeodeticPosition, MessageBuilder, MessageParser, RawMessage,
};

const POSITION: GeodeticPosition = GeodeticPosition { latitude: 37.7749, longitude: -122.4194, depth: 10.0 };

fn build(version: &str, beacon_id: Uuid, sequence: u16) -> Vec<u8> {
    let builder = MessageBuilder::new();
    let anchor_id = anchor_id_from_uuid(&beacon_id);
    let transmit_time_us = unix_time_us();
    match version {
        "V1" => builder.build_v1_message_at(anchor_id, POSITION, 85, sequence, transmit_time_us),
        "V2" => builder.build_v2_message_at(anchor_id, POSITION, 87, sequence, transmit_time_us),
        "V3" => builder.build_v3_message_at(beacon_id, POSITION, 89, sequence, transmit_time_us),
        "V4" => builder.build_v4_message(beacon_id, POSITION, 91, sequence, transmit_time_us),
        _ => unreachable!(),
    }
    .unwrap()
}

fn raw(data: Vec<u8>) -> RawMessage {
    RawMessage { data, received_at_us: unix_time_us(), transceiver_id: 1, signal_strength: None }
}

fn benchmark_single_messages(c: &mut Criterion) {
    let beacon_id = Uuid::new_v4();
    let builder = MessageBuilder::new();
    for version in ["V1", "V2", "V3", "V4"] {
        c.bench_function(&format!("build_message/{version}"), |b| {
            b.iter(|| build(version, black_box(beacon_id), 123));
        });
        let message = raw(build(version, beacon_id, 123));
        c.bench_function(&format!("parse_message/{version}"), |b| {
            let mut parser = MessageParser::new();
            b.iter(|| parser.parse_message(black_box(&message)).unwrap());
        });
        c.bench_function(&format!("validate_message/{version}"), |b| {
            b.iter(|| builder.validate_message_data(black_box(&message.data)).unwrap());
        });
    }
}

fn benchmark_checksum_calculation(c: &mut Criterion) {
    let mut group = c.benchmark_group("checksum_calculation");
    let builder = MessageBuilder::new();
    for size in [32, 64, 128, 256, 512, 1024] {
        let data = vec![0xAA; size];
        group.bench_with_input(BenchmarkId::new("crc16_checksum", size), &data, |b, data| {
            b.iter(|| builder.calculate_checksum(black_box(data)));
        });
    }
    group.finish();
}

fn benchmark_batch_message_processing(c: &mut Criterion) {
    let mut group = c.benchmark_group("batch_processing");
    let messages: Vec<_> = (0..100).map(|i| raw(build("V4", Uuid::new_v4(), i))).collect();

    group.bench_function("process_message_batch", |b| {
        let mut parser = MessageParser::new();
        b.iter(|| -> Vec<AnchorMessage> {
            messages.iter().map(|message| parser.parse_message(message).unwrap()).collect()
        });
    });
    group.bench_function("process_message_batch_in_4_threads", |b| {
        b.iter(|| {
            std::thread::scope(|scope| {
                for chunk in messages.chunks(25) {
                    scope.spawn(move || {
                        let mut parser = MessageParser::new();
                        for message in chunk {
                            black_box(parser.parse_message(message).unwrap());
                        }
                    });
                }
            });
        });
    });
    group.finish();
}

fn benchmark_message_filtering(c: &mut Criterion) {
    let mut group = c.benchmark_group("message_filtering");
    let beacons = [Uuid::new_v4(), Uuid::new_v4(), Uuid::new_v4()];
    let mut parser = MessageParser::new();
    let messages: Vec<_> = (0..300)
        .map(|i| {
            let mut message = parser.parse_message(&raw(build("V4", beacons[i % 3], i as u16))).unwrap();
            message.signal_quality = (i % 100) as u8;
            message
        })
        .collect();

    group.bench_function("filter_by_beacon_id", |b| {
        b.iter(|| messages.iter().filter(|m| m.beacon_uuid == Some(black_box(beacons[0]))).count());
    });
    group.bench_function("filter_by_signal_quality", |b| {
        b.iter(|| messages.iter().filter(|m| m.signal_quality > black_box(80)).count());
    });
    group.finish();
}

criterion_group!(
    message_benches,
    benchmark_single_messages,
    benchmark_checksum_calculation,
    benchmark_batch_message_processing,
    benchmark_message_filtering
);
criterion_main!(message_benches);
