use criterion::{black_box, criterion_group, criterion_main, Criterion};

use shared_positioning::geodesy::{geodetic_to_local, local_to_geodetic, slant_range_m};
use shared_positioning::{
    CoordinateSystemManager, CoordinateSystemType, GeodeticPosition, MultiCoordinateSystemManager, Position,
};

const REFERENCE: GeodeticPosition = GeodeticPosition { latitude: 37.7749, longitude: -122.4194, depth: 0.0 };

/// Positions up to about 5 km away from the reference, 0 to 99 m deep.
fn positions() -> Vec<GeodeticPosition> {
    (0..100)
        .map(|i| GeodeticPosition {
            latitude: REFERENCE.latitude + f64::from(i % 10) * 0.005,
            longitude: REFERENCE.longitude + f64::from(i / 10) * 0.005,
            depth: f64::from(i),
        })
        .collect()
}

fn benchmark_geodesy(c: &mut Criterion) {
    let mut group = c.benchmark_group("geodesy");
    let position = positions()[55];
    let local = geodetic_to_local(&position, &REFERENCE);

    group.bench_function("geodetic_to_local", |b| {
        b.iter(|| geodetic_to_local(black_box(&position), black_box(&REFERENCE)));
    });
    group.bench_function("local_to_geodetic", |b| {
        b.iter(|| local_to_geodetic(black_box(&local), black_box(&REFERENCE)));
    });
    group.bench_function("slant_range", |b| {
        b.iter(|| slant_range_m(black_box(&position), black_box(&REFERENCE)));
    });
    group.finish();
}

fn benchmark_coordinate_managers(c: &mut Criterion) {
    let mut group = c.benchmark_group("coordinate_managers");
    let convert = |p: GeodeticPosition| Position { lat: p.latitude, lon: p.longitude, depth: p.depth };
    let positions: Vec<Position> = positions().into_iter().map(convert).collect();
    let reference = convert(REFERENCE);

    group.bench_function("geodetic_to_local_optimized", |b| {
        let mut manager = CoordinateSystemManager::new();
        b.iter(|| manager.geodetic_to_local_optimized(black_box(&positions[55]), &reference));
    });
    group.bench_function("local_to_geodetic_optimized", |b| {
        let mut manager = CoordinateSystemManager::new();
        let local = manager.geodetic_to_local_optimized(&positions[55], &reference);
        b.iter(|| manager.local_to_geodetic_optimized(black_box(&local), &reference));
    });
    group.bench_function("geodetic_to_local_high_precision", |b| {
        let mut manager = CoordinateSystemManager::new();
        b.iter(|| manager.geodetic_to_local_high_precision(black_box(&positions[55]), &reference));
    });
    group.bench_function("geodetic_to_local_batch", |b| {
        let mut manager = CoordinateSystemManager::new();
        b.iter(|| manager.geodetic_to_local_batch(black_box(&positions), &reference));
    });

    let mut manager = MultiCoordinateSystemManager::new(CoordinateSystemType::WGS84);
    group.bench_function("great_circle_distance", |b| {
        b.iter(|| manager.calculate_great_circle_distance(black_box(&positions[55]), &reference).unwrap());
    });
    group.bench_function("validate_position", |b| {
        b.iter(|| manager.validate_position(black_box(&positions[55])).unwrap());
    });
    group.bench_function("wgs84_to_utm", |b| {
        b.iter(|| manager.wgs84_to_utm(black_box(&positions[55])).unwrap());
    });
    group.finish();
}

criterion_group!(coordinate_benches, benchmark_geodesy, benchmark_coordinate_managers);
criterion_main!(coordinate_benches);
