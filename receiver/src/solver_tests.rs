//! Every test starts from a known position, derives the travel times from it and
//! compares the solution with the truth.

use super::*;
use proptest::prelude::*;
use rand::{rngs::StdRng, Rng, SeedableRng};

const REFERENCE: GeodeticPosition = GeodeticPosition { latitude: 32.12345, longitude: 45.47675, depth: 0.0 };

/// Position at `east` and `north` metres from the reference.
fn at(east: f64, north: f64, depth: f64) -> GeodeticPosition {
    let on_grid = Vector3::new(east, north, down_from_depth(east, north, depth));
    // down_from_depth is approximate; keep the depth exact
    GeodeticPosition { depth, ..local_to_geodetic(&on_grid, &REFERENCE) }
}

fn local(p: &GeodeticPosition) -> Vector3<f64> {
    geodetic_to_local(p, &REFERENCE)
}

/// Exact travel times at the configured sound speed, with no timing error stated.
fn hear(anchors: &[(f64, f64, f64)], receiver: &GeodeticPosition, sound_speed: f64) -> Vec<Observation> {
    anchors
        .iter()
        .enumerate()
        .map(|(i, &(east, north, depth))| {
            let position = at(east, north, depth);
            Observation {
                id: (i + 1).to_string(),
                position,
                travel_time_s: (local(&position) - local(receiver)).norm() / sound_speed,
                timing_sigma_s: 0.0001,
                age_s: 0.0,
            }
        })
        .collect()
}

/// Small stated errors, for tests with exact data.
fn precise() -> SolverConfig {
    SolverConfig {
        sound_speed_sigma_mps: 0.1,
        clock_sigma_s: 1e-5,
        anchor_sigma_m: 0.05,
        ..SolverConfig::default()
    }
}

fn horizontal_error(fix: &PositionFix, truth: &GeodeticPosition) -> f64 {
    let fixed = GeodeticPosition { latitude: fix.latitude, longitude: fix.longitude, depth: truth.depth };
    (local(&fixed) - local(truth)).norm()
}

const SQUARE: [(f64, f64, f64); 4] = [(0., 0., 0.), (1000., 0., 0.), (1000., 1000., 0.), (0., 1000., 0.)];

/// Regression: four surface buoys used to give the depth of the buoys, 0 m.
#[test]
fn surface_buoys_determine_depth() {
    for depth in [60.0, 200.0, 500.0] {
        let truth = at(400.0, 300.0, depth);
        let fix = solve(&hear(&SQUARE, &truth, 1500.0), None, &precise()).unwrap();
        assert!(horizontal_error(&fix, &truth) < 0.05, "{depth}: {fix:?}");
        // The middle of the depth interval is reported, which is slightly
        // asymmetric: 60 m is at the centre of 57.8 to 62.1 m
        let error = (fix.depth_m.unwrap() - depth).abs();
        assert!(error < 0.5 && error <= fix.vertical_accuracy_m, "{depth}: {fix:?}");
        assert_eq!(fix.redundancy, 1);
        assert!((fix.east_m - 400.0).abs() < 0.05 && (fix.north_m - 300.0).abs() < 0.05);
    }
}

/// Regression: 0.5 m of depth spread used to select an ill-conditioned 3D
/// solution that was 309 m off in depth, a tilted plane one 125 km off.
#[test]
fn nearly_coplanar_and_tilted_layouts() {
    let truth = at(400.0, 300.0, 60.0);
    for depths in [[0.0, 0.2, 0.5, 0.1], [0.0, 5.0, 2.0, 1.0], [0.0, 10.0, 10.0, 0.0], [5.0, 60.0, 30.0, 90.0]] {
        let mut anchors = SQUARE;
        for (anchor, depth) in anchors.iter_mut().zip(depths) {
            anchor.2 = depth;
        }
        let fix = solve(&hear(&anchors, &truth, 1500.0), None, &precise()).unwrap();
        assert!(horizontal_error(&fix, &truth) < 0.5, "{depths:?}: {fix:?}");
        let error = (fix.depth_m.unwrap() - 60.0).abs();
        assert!(error < 1.0 && error <= fix.vertical_accuracy_m, "{depths:?}: {fix:?}");
    }
}

/// Regression: three anchors used to give up to 19 m of horizontal error and the
/// mean anchor depth.
#[test]
fn three_anchors_give_a_position_without_cross_check() {
    let anchors = [(0., 0., 5.), (1000., 0., 50.), (500., 900., 100.)];
    let truth = at(450.0, 350.0, 200.0);
    // The mirror image above the anchors is above the surface or far from fitting
    let fix = solve(&hear(&anchors, &truth, 1500.0), None, &precise()).unwrap();
    assert!(horizontal_error(&fix, &truth) < 0.1, "{fix:?}");
    assert!((fix.depth_m.unwrap() - 200.0).abs() < 1.0, "{fix:?}");
    assert_eq!(fix.redundancy, 0);
    assert!(fix.warnings.iter().any(|w| w.contains("faulty anchor would go unnoticed")));
}

/// Submerged anchors in a plane cannot tell a receiver above them from one below.
#[test]
fn mirrored_depths_are_not_guessed() {
    let anchors = SQUARE.map(|(e, n, _)| (e, n, 100.0));
    let truth = at(400.0, 300.0, 60.0);
    let heard = hear(&anchors, &truth, 1500.0);

    // 60 m and 140 m fit equally well
    let fix = solve(&heard, None, &precise()).unwrap();
    assert_eq!(fix.depth_m, None);
    assert!((38.0..45.0).contains(&fix.vertical_accuracy_m), "{fix:?}");
    assert!(horizontal_error(&fix, &truth) <= fix.horizontal_accuracy_m, "{fix:?}");
    assert!(fix.warnings.iter().any(|w| w.contains("Depth is not determined")));

    // The pressure sensor settles it
    let reading = DepthReading { depth_m: 60.3, sigma_m: 0.3 };
    let fix = solve(&heard, Some(reading), &precise()).unwrap();
    assert!((fix.depth_m.unwrap() - 60.0).abs() < 0.7, "{fix:?}");
    assert_eq!(fix.redundancy, 2);
}

/// Regression: collinear anchors used to give errors up to 5.6 million km.
#[test]
fn collinear_anchors_are_refused() {
    let truth = at(400.0, 100.0, 50.0);
    for count in [3, 4] {
        let line: Vec<_> = (0..count).map(|i| (300.0 * i as f64, 0.0, 0.0)).collect();
        let error = solve(&hear(&line, &truth, 1500.0), None, &precise()).unwrap_err();
        assert!(
            matches!(error, PositioningError::DegenerateGeometry { geometry_type: GeometryIssue::Collinear, .. }),
            "{error:?}"
        );
    }
    // A bend of 100 m in 900 m is enough to tell the two sides apart, one of 30 m
    // is not, although it does not count as a line any more
    let bent = [(0., 0., 0.), (300., 100., 0.), (600., 0., 0.), (900., 0., 0.)];
    let fix = solve(&hear(&bent, &truth, 1500.0), None, &SolverConfig::default()).unwrap();
    assert!(horizontal_error(&fix, &truth) < 0.1, "{fix:?}");
    let bent = [(0., 0., 0.), (300., 30., 0.), (600., -30., 0.), (900., 0., 0.)];
    let error = solve(&hear(&bent, &truth, 1500.0), None, &SolverConfig::default()).unwrap_err();
    assert!(
        matches!(error, PositioningError::AmbiguousPosition { horizontal_separation_m, .. } if horizontal_separation_m > 10.0),
        "{error:?}"
    );
}

#[test]
fn anchors_in_one_place_are_refused() {
    let cluster = [(0., 0., 0.), (0.2, 0., 0.), (0., 0.2, 0.)];
    let error = solve(&hear(&cluster, &at(100., 0., 10.), 1500.0), None, &precise()).unwrap_err();
    assert!(
        matches!(error, PositioningError::DegenerateGeometry { geometry_type: GeometryIssue::InsufficientSpread { .. }, .. }),
        "{error:?}"
    );
}

/// Regression: one anchor 4 s late used to give a position 16 km off.
#[test]
fn faulty_anchor_is_detected_and_only_excluded_when_identified() {
    let truth = at(400.0, 300.0, 60.0);
    let config = SolverConfig::with_measured_sound_speed(1500.0);

    // One redundant range shows that something is wrong, but not what
    let mut heard = hear(&SQUARE, &truth, 1500.0);
    heard[2].travel_time_s += 0.2;
    match solve(&heard, None, &config).unwrap_err() {
        PositioningError::InconsistentMeasurements { chi_squared, limit, suspect_anchors } => {
            assert!(chi_squared > limit);
            assert!(suspect_anchors.len() > 1, "{suspect_anchors:?}");
        }
        other => panic!("{other:?}"),
    }

    // Six anchors identify the culprit
    let mut anchors = SQUARE.to_vec();
    anchors.extend([(500., -200., 0.), (-200., 500., 0.)]);
    let mut heard = hear(&anchors, &truth, 1500.0);
    heard[2].travel_time_s += 0.2;
    let fix = solve(&heard, None, &config).unwrap();
    assert_eq!(fix.excluded_anchors, ["3"]);
    assert!(fix.warnings[0].contains("faulty anchor 3"), "{fix:?}");
    assert!(horizontal_error(&fix, &truth) <= fix.horizontal_accuracy_m, "{fix:?}");
    assert_eq!(fix.residuals_m.len(), 5);

    // Two faults cannot be isolated
    heard[4].travel_time_s -= 0.1;
    let error = solve(&heard, None, &config).unwrap_err();
    assert!(matches!(error, PositioningError::InconsistentMeasurements { .. }), "{error:?}");
}

/// The solver does not decide on its own that the depth sensor is wrong.
#[test]
fn contradicting_depth_sensor_is_reported() {
    let truth = at(400.0, 300.0, 200.0);
    let reading = DepthReading { depth_m: 20.0, sigma_m: 0.5 };
    let error = solve(&hear(&SQUARE, &truth, 1500.0), Some(reading), &precise()).unwrap_err();
    assert!(
        matches!(&error, PositioningError::InconsistentMeasurements { suspect_anchors, .. }
            if suspect_anchors.iter().any(|s| s == DEPTH_SENSOR)),
        "{error:?}"
    );
}

#[test]
fn repeated_messages_do_not_count_as_anchors() {
    let truth = at(400.0, 300.0, 60.0);
    let mut heard = hear(&SQUARE, &truth, 1500.0);
    // An older message of anchor 1, sent while the receiver was elsewhere
    let mut old = heard[0].clone();
    old.travel_time_s *= 0.5;
    old.age_s = 5.0;
    heard.insert(0, old);
    let fix = solve(&heard, None, &precise()).unwrap();
    assert_eq!(fix.residuals_m.len(), 4);
    assert!(horizontal_error(&fix, &truth) < 0.05, "{fix:?}");

    let same: Vec<_> = (0..4).map(|_| heard[1].clone()).collect();
    assert_eq!(
        solve(&same, None, &precise()).unwrap_err(),
        PositioningError::InsufficientAnchors { available: 1, required: 3, anchor_ids: vec![1] }
    );
}

/// Regression: the sound speed used to be fixed at 1500 m/s.
#[test]
fn sound_speed_is_configurable_and_its_error_is_accounted_for() {
    let truth = at(800.0, 700.0, 100.0);
    let heard = hear(&SQUARE, &truth, 1450.0);
    let measured = SolverConfig { sound_speed_mps: 1450.0, ..precise() };
    let fix = solve(&heard, None, &measured).unwrap();
    assert!(horizontal_error(&fix, &truth) < 0.05, "{fix:?}");
    assert!((fix.depth_m.unwrap() - 100.0).abs() < 0.5, "{fix:?}");

    // Over a flat square a wrong sound speed fits perfectly, with a wrong depth.
    // So an assumed sound speed must not yield a confident one.
    let heard = hear(&SQUARE, &truth, 1470.0);
    let wrong = solve(&heard, None, &precise()).unwrap();
    assert!(wrong.chi_squared < 1e-3 && wrong.depth_m.unwrap() > 150.0, "{wrong:?}");
    let lenient = SolverConfig { max_horizontal_accuracy_m: 50.0, ..SolverConfig::default() };
    let fix = solve(&heard, None, &lenient).unwrap();
    assert_eq!(fix.depth_m, None, "{fix:?}");
    assert!(fix.vertical_accuracy_m > 50.0, "{fix:?}");
    assert!(horizontal_error(&fix, &truth) <= fix.horizontal_accuracy_m, "{fix:?}");
}

/// With five anchors a large stated clock uncertainty makes the solver estimate
/// the offset, as a GPS receiver does.
#[test]
fn clock_offset_can_be_estimated() {
    let truth = at(400.0, 300.0, 150.0);
    let mut anchors = SQUARE.to_vec();
    anchors.push((500., 500., 80.));
    let mut heard = hear(&anchors, &truth, 1500.0);
    for observation in &mut heard {
        observation.travel_time_s += 0.05; // 75 m
    }
    assert!(solve(&heard, None, &precise()).is_err());
    let config = SolverConfig { clock_sigma_s: 1.0, ..precise() };
    let fix = solve(&heard, None, &config).unwrap();
    assert!(horizontal_error(&fix, &truth) <= fix.horizontal_accuracy_m, "{fix:?}");
}

/// The surface drops 2 m below the tangent plane at 5 km.
#[test]
fn long_ranges_follow_the_earths_curvature() {
    let anchors = [(-4000., -4000., 0.), (4000., -4000., 0.), (4000., 4000., 0.), (-4000., 4000., 0.)];
    let truth = at(1500.0, 500.0, 300.0);
    let config = SolverConfig { sound_speed_sigma_mps: 0.0, clock_sigma_s: 0.0, ..precise() };
    let fix = solve(&hear(&anchors, &truth, 1500.0), None, &config).unwrap();
    assert!(horizontal_error(&fix, &truth) < 0.1, "{fix:?}");
    assert!((fix.depth_m.unwrap() - 300.0).abs() < 0.2, "{fix:?}");
}

#[test]
fn receiver_at_the_surface_among_surface_buoys() {
    let truth = at(400.0, 300.0, 0.0);
    let fix = solve(&hear(&SQUARE, &truth, 1500.0), None, &precise()).unwrap();
    assert!(horizontal_error(&fix, &truth) <= fix.horizontal_accuracy_m, "{fix:?}");
    assert!(fix.depth_m.unwrap() <= fix.vertical_accuracy_m, "{fix:?}");
    // Directly at a buoy the range has no direction
    let truth = at(0.0, 0.0, 0.0);
    let fix = solve(&hear(&SQUARE, &truth, 1500.0), None, &precise()).unwrap();
    assert!(horizontal_error(&fix, &truth) <= fix.horizontal_accuracy_m, "{fix:?}");
}

#[test]
fn uncertain_position_is_refused() {
    let truth = at(400.0, 300.0, 60.0);
    let mut heard = hear(&SQUARE, &truth, 1500.0);
    // One-second timestamps, as in V2 messages
    for observation in &mut heard {
        observation.timing_sigma_s = 0.4;
    }
    match solve(&heard, None, &SolverConfig::default()).unwrap_err() {
        PositioningError::AccuracyInsufficient { horizontal_accuracy_m, limit_m, .. } => {
            assert!(horizontal_accuracy_m > 100.0);
            assert_eq!(limit_m, 10.0);
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn invalid_input_is_refused() {
    let truth = at(400.0, 300.0, 60.0);
    let good = hear(&SQUARE, &truth, 1500.0);
    let config = SolverConfig::default();
    let solve_with = |change: &dyn Fn(&mut Observation)| {
        let mut heard = good.clone();
        change(&mut heard[1]);
        solve(&heard, None, &config).unwrap_err()
    };
    let parameter = |error: PositioningError| match error {
        PositioningError::ConfigurationError { parameter, .. } => parameter,
        other => panic!("{other:?}"),
    };

    assert!(matches!(
        solve_with(&|o| o.travel_time_s = -0.1),
        PositioningError::TimingError { error_type: TimingIssue::TimestampInvalid, time_offset_ms: -100, affected_anchors }
            if affected_anchors == [2]
    ));
    assert!(matches!(
        solve_with(&|o| o.travel_time_s = 60.0),
        PositioningError::TimingError { error_type: TimingIssue::PropagationDelayError, .. }
    ));
    assert!(matches!(solve_with(&|o| o.travel_time_s = f64::NAN), PositioningError::TimingError { .. }));
    assert_eq!(parameter(solve_with(&|o| o.position.latitude = 91.0)), "anchor latitude");
    assert_eq!(parameter(solve_with(&|o| o.position.longitude = f64::NAN)), "anchor longitude");
    assert_eq!(parameter(solve_with(&|o| o.position.depth = -1.0)), "anchor depth");
    assert_eq!(parameter(solve_with(&|o| o.timing_sigma_s = -1.0)), "timing_sigma_s");
    assert_eq!(parameter(solve_with(&|o| o.age_s = f64::INFINITY)), "age_s");

    let reading = DepthReading { depth_m: -5.0, sigma_m: 0.5 };
    assert_eq!(parameter(solve(&good, Some(reading), &config).unwrap_err()), "depth_m");
    let reading = DepthReading { depth_m: 5.0, sigma_m: 0.0 };
    assert_eq!(parameter(solve(&good, Some(reading), &config).unwrap_err()), "depth_sigma_m");
    let wrong = SolverConfig::with_measured_sound_speed(150.0);
    assert_eq!(parameter(solve(&good, None, &wrong).unwrap_err()), "sound_speed_mps");
    assert!(matches!(
        solve(&good[..2], None, &config),
        Err(PositioningError::InsufficientAnchors { available: 2, required: 3, .. })
    ));
}

/// Measure how often the truth is inside the stated accuracy when the errors are
/// as large as configured. Returns (fixes, horizontal hits, depths, depth hits).
fn coverage(anchors: &[(f64, f64, f64)], with_sensor: bool, trials: u64) -> (u32, u32, u32, u32) {
    let config = SolverConfig { max_horizontal_accuracy_m: 50.0, max_vertical_accuracy_m: 200.0, ..SolverConfig::default() };
    let mut rng = StdRng::seed_from_u64(42);
    let (mut fixes, mut hits, mut depths, mut depth_hits) = (0, 0, 0, 0);
    for _ in 0..trials {
        let truth = at(rng.gen_range(0.0..800.0), rng.gen_range(0.0..800.0), rng.gen_range(0.0..200.0));
        let heard = noisy(&mut rng, anchors, &truth, &config);
        // Uniform within +-0.87 m has a standard deviation of 0.5 m
        let reading = with_sensor.then(|| DepthReading {
            depth_m: (truth.depth + rng.gen_range(-0.87..0.87)).max(0.0),
            sigma_m: 0.5,
        });
        let Ok(fix) = solve(&heard, reading, &config) else { continue };
        fixes += 1;
        hits += u32::from(horizontal_error(&fix, &truth) <= fix.horizontal_accuracy_m);
        if let Some(depth) = fix.depth_m {
            depths += 1;
            depth_hits += u32::from((depth - truth.depth).abs() <= fix.vertical_accuracy_m);
        }
    }
    (fixes, hits, depths, depth_hits)
}

/// The stated 95 % accuracy has to be true, otherwise it is worse than none.
#[test]
fn stated_accuracy_holds() {
    const TRIALS: u64 = 400;
    let shallow = [(0., 0., 0.), (1000., 0., 3.), (1000., 1000., 8.), (0., 1000., 1.)];
    let small = [(350., 350., 0.), (450., 350., 0.), (450., 450., 0.), (350., 450., 0.)];
    let deep = [(0., 0., 5.), (1000., 0., 300.), (1000., 1000., 20.), (0., 1000., 200.), (500., 500., 400.)];
    let layouts: [(&str, &[(f64, f64, f64)]); 5] = [
        ("square", &SQUARE), ("triangle", &SQUARE[..3]), ("shallow", &shallow), ("small", &small), ("deep", &deep),
    ];
    for (name, anchors) in layouts {
        for sensor in [false, true] {
            let (fixes, hits, depths, depth_hits) = coverage(anchors, sensor, TRIALS);
            println!("{name} sensor={sensor}: {fixes} fixes, {hits} hits, {depths} depths, {depth_hits} hits");
            // 95 % minus three standard deviations of a binomial with 400 trials
            assert!(hits as f64 >= 0.917 * fixes as f64, "{name} {sensor}: {hits}/{fixes}");
            assert!(depth_hits as f64 >= 0.917 * depths as f64, "{name} {sensor}: {depth_hits}/{depths}");
            // and good data must not be refused as inconsistent
            assert!(fixes as f64 >= 0.5 * TRIALS as f64, "{name} {sensor}: {fixes}");
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(200))]

    /// Whatever the layout: with exact data the solution is within its stated
    /// accuracy, or there is none.
    #[test]
    fn never_claims_more_than_it_knows(
        anchors in prop::collection::vec((-1000.0f64..1000.0, -1000.0f64..1000.0, 0.0f64..100.0), 3..8),
        east in -1500.0f64..1500.0, north in -1500.0f64..1500.0, depth in 0.0f64..400.0,
        flat: bool,
    ) {
        let anchors: Vec<_> = anchors.into_iter().map(|(e, n, d)| (e, n, if flat { 0.0 } else { d })).collect();
        let truth = at(east, north, depth);
        for config in [precise(), SolverConfig::default()] {
            match solve(&hear(&anchors, &truth, config.sound_speed_mps), None, &config) {
                Ok(fix) => {
                    prop_assert!(horizontal_error(&fix, &truth) <= fix.horizontal_accuracy_m, "{fix:?}");
                    prop_assert!(fix.horizontal_accuracy_m <= config.max_horizontal_accuracy_m);
                    if let Some(found) = fix.depth_m {
                        prop_assert!((found - depth).abs() <= fix.vertical_accuracy_m + 0.01, "{fix:?}");
                        prop_assert!(fix.vertical_accuracy_m <= config.max_vertical_accuracy_m);
                    }
                }
                Err(
                    PositioningError::AccuracyInsufficient { .. }
                    | PositioningError::AmbiguousPosition { .. }
                    | PositioningError::DegenerateGeometry { .. },
                ) => {}
                // Exact data is neither inconsistent nor a reason not to converge
                Err(other) => prop_assert!(false, "{other:?}"),
            }
        }
    }

    /// One grossly wrong range never yields a position outside the stated accuracy
    /// if there is enough redundancy to identify it.
    #[test]
    fn gross_fault_is_never_reported_as_a_position(
        anchor in 0usize..6, delay_s in 0.1f64..2.0,
        east in 0.0f64..1000.0, north in 0.0f64..1000.0, depth in 0.0f64..200.0,
    ) {
        let mut anchors = SQUARE.to_vec();
        anchors.extend([(500., -300., 0.), (-300., 500., 0.)]);
        let truth = at(east, north, depth);
        let mut heard = hear(&anchors, &truth, 1500.0);
        heard[anchor].travel_time_s += delay_s;
        match solve(&heard, None, &SolverConfig::default()) {
            Ok(fix) => {
                prop_assert_eq!(&fix.excluded_anchors, &[(anchor + 1).to_string()]);
                prop_assert!(horizontal_error(&fix, &truth) <= fix.horizontal_accuracy_m, "{fix:?}");
            }
            // Not identified, or the remaining anchors are not good enough
            Err(
                PositioningError::InconsistentMeasurements { .. }
                | PositioningError::AccuracyInsufficient { .. }
                | PositioningError::AmbiguousPosition { .. },
            ) => {}
            Err(other) => prop_assert!(false, "{other:?}"),
        }
    }
}

/// A fault that fits the ranges is not detectable, but the fix has to say how far
/// off it can be. The stated accuracy alone was 5 m for an error of 53 m.
#[test]
fn moderate_faults_are_covered_by_the_single_fault_bound() {
    let deep = [(0., 0., 0.), (1000., 0., 0.), (1000., 1000., 0.), (0., 1000., 0.), (500., 500., 150.)];
    let (mut fixes, mut outside_accuracy) = (0, 0);
    for anchors in [&SQUARE[..3], &SQUARE, &deep] {
        for sensor in [false, true] {
            for config in [SolverConfig::default(), SolverConfig::with_measured_sound_speed(1500.0)] {
                for (east, north) in [(0., 0.), (400., 300.), (500., 1000.), (1000., 1000.), (1300., 500.)] {
                    for faulty in 0..anchors.len() {
                        for delay_s in [-0.01, 0.005, 0.01, 0.02, 0.06, 0.1] {
                            let truth = at(east, north, 40.0);
                            let mut heard = hear(anchors, &truth, 1500.0);
                            heard[faulty].travel_time_s += delay_s;
                            let reading = sensor.then_some(DepthReading { depth_m: 40.0, sigma_m: 0.5 });
                            let Ok(fix) = solve(&heard, reading, &config) else { continue };
                            fixes += 1;
                            let error = horizontal_error(&fix, &truth);
                            outside_accuracy += u32::from(error > fix.horizontal_accuracy_m);
                            assert!(
                                error <= fix.single_fault_horizontal_m,
                                "{} anchors, {sensor}, {east} {north}, {faulty} {delay_s}: {error} {fix:?}",
                                anchors.len()
                            );
                            if fix.single_fault_horizontal_m > config.max_horizontal_accuracy_m {
                                assert!(fix.warnings.iter().any(|w| w.contains("faulty anchor")), "{fix:?}");
                            }
                            if let Some(depth) = fix.depth_m {
                                assert!((depth - 40.0).abs() <= fix.single_fault_vertical_m, "{fix:?}");
                            }
                            assert!(fix.excluded_anchors.is_empty(), "{fix:?}");
                        }
                    }
                }
            }
        }
    }
    println!("{fixes} fixes with a fault, {outside_accuracy} outside the stated accuracy");
    // The point of the test: such faults do get through
    assert!(fixes > 100 && outside_accuracy > 50);
}

/// The case of the review: 20 ms late, 53 m off, stated 5.1 m, no warning.
#[test]
fn late_signal_next_to_an_anchor_is_refused() {
    let truth = at(1000.0, 1000.0, 40.0);
    let mut heard = hear(&SQUARE, &truth, 1500.0);
    heard[2].travel_time_s += 0.02;
    let reading = DepthReading { depth_m: 40.0, sigma_m: 0.5 };
    // 53 m off and at the anchor fit about equally well
    let error = solve(&heard, Some(reading), &SolverConfig::default()).unwrap_err();
    assert!(
        matches!(error, PositioningError::AmbiguousPosition { horizontal_separation_m, .. } if horizontal_separation_m > 50.0),
        "{error:?}"
    );
}

/// With two faults among few anchors, leaving out a healthy one can make the rest
/// agree. Five anchors are not enough to exclude one.
#[test]
fn healthy_anchor_is_not_blamed() {
    // Anchor 1 late: without anchor 4 the rest agree as well
    let layout = [(0., 0., 0.), (1000., 0., 0.), (1000., 1000., 0.), (0., 1000., 0.), (500., 500., 150.)];
    let truth = at(400.0, 300.0, 60.0);
    for delay_s in [0.06, 0.1] {
        let mut heard = hear(&layout, &truth, 1500.0);
        heard[0].travel_time_s += delay_s;
        match solve(&heard, None, &SolverConfig::default()) {
            Err(PositioningError::InconsistentMeasurements { suspect_anchors, .. }) => {
                assert!(suspect_anchors.len() > 1, "{suspect_anchors:?}")
            }
            other => panic!("{other:?}"),
        }
    }

    // Anchors 1 and 2 late; anchor 4 used to be blamed, for an error of 100 m
    let truth = at(974.9, 134.0, 40.0);
    let mut heard = hear(&SQUARE, &truth, 1500.0);
    heard[0].travel_time_s += 100.0 / 1500.0;
    heard[1].travel_time_s += 20.0 / 1500.0;
    let reading = DepthReading { depth_m: 40.0, sigma_m: 0.5 };
    let error = solve(&heard, Some(reading), &SolverConfig::with_measured_sound_speed(1500.0)).unwrap_err();
    assert!(matches!(error, PositioningError::InconsistentMeasurements { .. }), "{error:?}");
}

/// The receiver can have moved since the signals arrived, in one direction for all.
#[test]
fn motion_since_the_signals_is_part_of_the_accuracy() {
    let heard_at = at(400.0, 300.0, 60.0);
    let config = SolverConfig { max_receiver_speed_mps: 2.0, max_horizontal_accuracy_m: 20.0, ..SolverConfig::default() };
    let reading = Some(DepthReading { depth_m: 60.0, sigma_m: 0.5 });
    let mut heard = hear(&SQUARE, &heard_at, 1500.0);
    let fresh = solve(&heard, reading, &config).unwrap();
    for observation in &mut heard {
        observation.age_s = 4.0;
    }
    let fix = solve(&heard, reading, &config).unwrap();
    // 2 m/s for 4 s, and up to 2 m because the depth may have changed by 8 m as well,
    // so the reading says less about where the signals arrived
    let increase = fix.horizontal_accuracy_m - fresh.horizontal_accuracy_m;
    assert!((8.0..10.0).contains(&increase), "{increase} {fix:?}");
    let now = at(408.0, 300.0, 60.0);
    assert!(horizontal_error(&fix, &now) <= fix.horizontal_accuracy_m, "{fix:?}");
}

/// Noisy travel times drawn from the error model of `config`.
fn noisy(
    rng: &mut StdRng,
    anchors: &[(f64, f64, f64)],
    truth: &GeodeticPosition,
    config: &SolverConfig,
) -> Vec<Observation> {
    let mut gauss = || {
        let (u, v): (f64, f64) = (rng.gen_range(1e-12..1.0), rng.gen());
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    };
    let speed = config.sound_speed_mps + config.sound_speed_sigma_mps * gauss();
    let clock = config.clock_sigma_s * gauss();
    let mut heard = hear(anchors, truth, speed);
    for observation in &mut heard {
        observation.timing_sigma_s = 0.0004;
        observation.travel_time_s += clock + 0.0004 * gauss() + config.anchor_sigma_m * gauss() / 1500.0;
    }
    heard
}

/// No solution that fits may be missed: compare with starts on a dense grid.
#[test]
fn every_plausible_minimum_is_found() {
    let trials = std::env::var("SOLVER_TRIALS").map_or(100, |n| n.parse().unwrap());
    let mut rng = StdRng::seed_from_u64(7);
    let (mut compared, mut missed) = (0, 0);
    for _ in 0..trials {
        let extent = [50.0, 300.0, 1000.0, 3000.0][rng.gen_range(0..4)];
        let count = rng.gen_range(3..6);
        let deepest = if rng.gen_bool(0.6) { 1e-9 } else { 60.0 };
        let anchors: Vec<_> = (0..count)
            .map(|_| (rng.gen_range(-extent..extent), rng.gen_range(-extent..extent), rng.gen_range(0.0..deepest)))
            .collect();
        let truth = at(rng.gen_range(-1.5 * extent..1.5 * extent), rng.gen_range(-1.5 * extent..1.5 * extent), rng.gen_range(0.0..100.0));
        let config = SolverConfig::default();
        let heard = noisy(&mut rng, &anchors, &truth, &config);
        let reading = rng.gen_bool(0.5).then_some(DepthReading { depth_m: truth.depth, sigma_m: 0.5 });
        let heard: Vec<&Observation> = heard.iter().collect();
        let positions: Vec<_> = heard.iter().map(|o| geodetic_to_local(&o.position, &heard[0].position)).collect();
        let Ok(problem) = Problem::new(&heard, &positions, reading, &config) else { continue };
        let minima = problem.minima().unwrap();
        let mut reference = Vec::new();
        for east in -6..=6 {
            for north in -6..=6 {
                for depth in [0.0, 15.0, 60.0, 150.0] {
                    let start = problem.centroid + Vector3::new(east as f64, north as f64, 0.0) * (extent * 0.4);
                    problem.descend(Vector3::new(start.x, start.y, depth), &mut reference);
                }
            }
        }
        compared += 1;
        let best = reference.iter().map(|m| m.cost).fold(minima[0].cost, f64::min);
        let within = |m: &&Minimum| m.cost < best + if m.saddle { CHI2_95_2DOF } else { CHI2_99_3DOF };
        for other in reference.iter().filter(within) {
            if minima.iter().all(|m| (m.state - other.state).norm() > 0.5) {
                missed += 1;
                println!("missed {:?}, found {:?}, anchors {anchors:?} sensor {}", other, minima, reading.is_some());
                break;
            }
        }
    }
    println!("{compared} layouts compared, {missed} with a missed minimum");
    assert_eq!(missed, 0);
}

/// Statistics over random layouts, for `--nocapture` after a change of the solver.
#[test]
fn statistics_over_random_layouts() {
    let trials = std::env::var("SOLVER_TRIALS").map_or(100, |n| n.parse().unwrap());
    let mut rng = StdRng::seed_from_u64(11);
    for faults in 0..3 {
        for sensor in [false, true] {
            for (name, config) in
                [("assumed", SolverConfig::default()), ("measured", SolverConfig::with_measured_sound_speed(1500.0))]
            {
                let (mut fixes, mut outside, mut unwarned, mut beyond_bound, mut excluded) = (0, 0, 0, 0, 0);
                for _ in 0..trials {
                    let anchors: Vec<_> = (0..rng.gen_range(4..8))
                        .map(|_| (rng.gen_range(-600.0..600.0), rng.gen_range(-600.0..600.0), rng.gen_range(0.0..5.0)))
                        .collect();
                    let truth = at(rng.gen_range(-500.0..500.0), rng.gen_range(-500.0..500.0), rng.gen_range(5.0..100.0));
                    let mut heard = noisy(&mut rng, &anchors, &truth, &config);
                    for observation in heard.iter_mut().take(faults) {
                        observation.travel_time_s += rng.gen_range(5.0..100.0) / 1500.0;
                    }
                    let reading = sensor.then_some(DepthReading { depth_m: truth.depth, sigma_m: 0.5 });
                    let Ok(fix) = solve(&heard, reading, &config) else { continue };
                    let error = horizontal_error(&fix, &truth);
                    fixes += 1;
                    excluded += u32::from(!fix.excluded_anchors.is_empty());
                    if error > fix.horizontal_accuracy_m {
                        outside += 1;
                        unwarned += u32::from(!fix.warnings.iter().any(|w| w.contains("one faulty anchor")));
                    }
                    beyond_bound += u32::from(error > fix.single_fault_horizontal_m);
                }
                println!(
                    "faults={faults} sensor={sensor} sound speed {name}: {fixes}/{trials} fixes, {outside} outside the \
                     accuracy ({unwarned} unwarned), {beyond_bound} beyond the single-fault bound, {excluded} with exclusion"
                );
                if faults == 0 {
                    // 5 % plus three standard deviations of a binomial with 100 trials
                    assert!(outside * 100 <= 12 * fixes);
                }
                if faults < 2 {
                    // The bound itself holds with 95 % probability
                    assert!(beyond_bound * 100 <= 12 * fixes);
                }
            }
        }
    }
}

/// A position is needed about once per second, also in a debug build.
#[test]
fn many_anchors_are_solved_in_time() {
    let mut rng = StdRng::seed_from_u64(3);
    let anchors: Vec<_> = (0..20).map(|_| (rng.gen_range(-900.0..900.0), rng.gen_range(-900.0..900.0), 0.0)).collect();
    let truth = at(100.0, 50.0, 60.0);
    let start = std::time::Instant::now();
    let fix = solve(&hear(&anchors, &truth, 1500.0), None, &precise()).unwrap();
    println!("20 anchors: {:?}", start.elapsed());
    assert!(horizontal_error(&fix, &truth) < 0.05, "{fix:?}");
}

/// Share of fixes outside the stated horizontal and vertical accuracy, in percent,
/// and the number of fixes.
fn misses(anchors: &[(f64, f64, f64)], truth: &GeodeticPosition, config: &SolverConfig, trials: u32) -> (f64, f64, u32) {
    let mut rng = StdRng::seed_from_u64(5);
    let (mut fixes, mut horizontal, mut vertical) = (0, 0, 0);
    for _ in 0..trials {
        let heard = noisy(&mut rng, anchors, truth, config);
        let Ok(fix) = solve(&heard, None, config) else { continue };
        fixes += 1;
        horizontal += u32::from(horizontal_error(&fix, truth) > fix.horizontal_accuracy_m);
        vertical += u32::from(fix.depth_m.is_some_and(|d| (d - truth.depth).abs() > fix.vertical_accuracy_m));
    }
    let percent = |count: u32| 100.0 * count as f64 / fixes.max(1) as f64;
    println!("{anchors:?}: {fixes} fixes, {:.1} % horizontal, {:.1} % vertical", percent(horizontal), percent(vertical));
    (percent(horizontal), percent(vertical), fixes)
}

/// Small layouts where the spread is far from an ellipse. Up to half of the fixes
/// used to be outside the stated accuracy.
#[test]
fn stated_accuracy_holds_in_awkward_small_layouts() {
    let measured = SolverConfig::with_measured_sound_speed(1500.0);
    let instruments = |anchor_sigma_m, clock_sigma_s| SolverConfig { anchor_sigma_m, clock_sigma_s, ..measured.clone() };
    type Case<'a> = (&'a [(f64, f64, f64)], (f64, f64, f64), SolverConfig);
    let cases: [Case; 6] = [
        // Nearly on a line: the mirrored position is behind a saddle on the surface
        (&[(6.10, 8.16, 0.), (-3.73, -7.24, 0.), (-14.65, -21.69, 0.)], (-3.64, 9.49, 3.64), instruments(0.4, 0.0004)),
        (&[(-6.42, -1.65, 0.), (17.07, -0.72, 0.), (-5.43, -1.8, 0.)], (23.19, 2.4, 8.0), instruments(0.3, 0.0003)),
        // At the surface, which is the end of the depth interval
        (&[(49., -6., 3.), (32., -74., 4.), (-84., -9., 27.), (88., 71., 5.)], (-93., -55., 0.0), measured.clone()),
        (&[(35., 0., 23.), (35., 35., 9.), (-18., -1., 18.)], (-45., 37., 0.0), measured.clone()),
        (&[(53., -68., 21.), (-36., 57., 13.), (96., 57., 15.), (51., 82., 27.)], (-33., 55., 28.0), SolverConfig::default()),
        (&[(8., 17., 0.), (9., 9., 0.), (-37., -34., 0.)], (-33., -40., 3.0), SolverConfig::default()),
    ];
    let trials = std::env::var("SOLVER_TRIALS").map_or(150, |n| n.parse().unwrap());
    for (anchors, (east, north, depth), config) in cases {
        // 5 % plus three standard deviations of a binomial
        let limit = |fixes: u32| 5.0 + 300.0 * (0.05f64 * 0.95 / fixes.max(1) as f64).sqrt();
        let truth = at(east, north, depth);
        let (horizontal, _, fixes) = misses(anchors, &truth, &config, trials);
        assert!(horizontal <= limit(fixes), "{anchors:?}: {horizontal} of {fixes}");
        // Without the acceptance limits, which favour data that looks better than it is
        let open = SolverConfig { max_horizontal_accuracy_m: 1e4, max_vertical_accuracy_m: 1e4, ..config };
        let (horizontal, vertical, fixes) = misses(anchors, &truth, &open, trials);
        assert!(horizontal <= limit(fixes) && vertical <= limit(fixes), "{anchors:?}: {horizontal} {vertical} of {fixes}");
    }
}

/// The depth reading is current, the signals can be seconds old. A descending
/// receiver used to be refused as inconsistent.
#[test]
fn depth_reading_is_newer_than_the_signals() {
    let deep = [(0., 0., 0.), (1000., 0., 0.), (1000., 1000., 0.), (0., 1000., 0.), (500., 500., 300.)];
    let config = SolverConfig { clock_sigma_s: 0.0001, anchor_sigma_m: 0.3, ..SolverConfig::with_measured_sound_speed(1500.0) };
    let mut heard = hear(&deep, &at(400.0, 300.0, 60.0), 1500.0);
    for observation in &mut heard {
        observation.age_s = 5.0;
    }
    // 1 m/s down for 5 s
    let reading = DepthReading { depth_m: 65.0, sigma_m: 0.3 };
    let fix = solve(&heard, Some(reading), &config).unwrap();
    assert_eq!(fix.depth_m, Some(65.0));
    assert!(fix.vertical_accuracy_m < 0.6, "{fix:?}");
    // The same difference in fresh data is a contradiction
    for observation in &mut heard {
        observation.age_s = 0.0;
    }
    let error = solve(&heard, Some(reading), &config).unwrap_err();
    assert!(matches!(error, PositioningError::InconsistentMeasurements { .. }), "{error:?}");
}

/// Buoys 1 and 5 are neighbours. If one of them is late, the rest agree without
/// either, so the faulty one is not known.
#[test]
fn anchor_is_only_excluded_if_it_is_the_only_suspect() {
    let anchors = [(540., 90., 0.), (-420., -500., 0.), (360., -370., 0.), (270., -420., 0.), (540., 70., 0.), (110., -390., 0.)];
    let config = SolverConfig::with_measured_sound_speed(1500.0);
    let mut heard = hear(&anchors, &at(370.0, 420.0, 40.0), 1500.0);
    heard[0].travel_time_s += 0.05;
    match solve(&heard, None, &config).unwrap_err() {
        PositioningError::InconsistentMeasurements { suspect_anchors, .. } => assert_eq!(suspect_anchors, ["1", "5"]),
        other => panic!("{other:?}"),
    }
}

/// The set as a whole passes the consistency test, but fits much better without
/// anchor 1, which would move the position by more than the limit.
#[test]
fn suspect_measurement_that_matters_is_refused() {
    let anchors = [(-480., 230., 0.), (220., 250., 0.), (590., 350., 0.), (200., 240., 0.), (110., -490., 0.), (-120., -390., 0.)];
    let config = SolverConfig::with_measured_sound_speed(1500.0);
    let truth = at(30.0, 220.0, 40.0);
    let mut heard = hear(&anchors, &truth, 1500.0);
    heard[0].travel_time_s += 0.01;
    match solve(&heard, None, &config).unwrap_err() {
        PositioningError::InconsistentMeasurements { limit, suspect_anchors, .. } => {
            assert_eq!(limit, CHI2_99_1DOF);
            assert_eq!(suspect_anchors, ["1"]);
        }
        other => panic!("{other:?}"),
    }

    // If it matters less than the limit, the accuracy says so and the anchor is named
    let lenient = SolverConfig { max_horizontal_accuracy_m: 100.0, ..config };
    let fix = solve(&heard, None, &lenient).unwrap();
    assert!(horizontal_error(&fix, &truth) <= fix.horizontal_accuracy_m, "{fix:?}");
    assert!(fix.warnings.iter().any(|w| w == "Disagrees with the other measurements, accuracy reduced: 1"), "{fix:?}");
}

/// Surface buoys do not notice a wrong depth sensor, so the fix has to say so.
#[test]
fn unchecked_depth_sensor_is_reported() {
    let config = SolverConfig::with_measured_sound_speed(1500.0);
    let unchecked = |fix: &PositionFix| fix.warnings.iter().any(|w| w.contains("faulty sensor would go unnoticed"));
    let truth = at(400.0, 300.0, 30.0);
    let wrong = DepthReading { depth_m: 40.0, sigma_m: 0.5 };
    let fix = solve(&hear(&SQUARE, &truth, 1500.0), Some(wrong), &config).unwrap();
    assert!((fix.depth_m.unwrap() - 40.0).abs() < 1.0 && unchecked(&fix), "{fix:?}");

    // A deep anchor determines the depth without the sensor
    let deep = [(0., 0., 0.), (1000., 0., 0.), (1000., 1000., 0.), (0., 1000., 0.), (400., 350., 150.)];
    let right = DepthReading { depth_m: 30.0, sigma_m: 0.5 };
    let fix = solve(&hear(&deep, &truth, 1500.0), Some(right), &config).unwrap();
    assert!(!unchecked(&fix), "{fix:?}");
}
