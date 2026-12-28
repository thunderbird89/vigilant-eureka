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
    // is not: it is not a line any more, but the mirrored position still fits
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
            assert!(suspect_anchors.is_empty());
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
        let mut gauss = || {
            let (u, v): (f64, f64) = (rng.gen_range(1e-12..1.0), rng.gen());
            (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
        };
        let sound_speed = config.sound_speed_mps + config.sound_speed_sigma_mps * gauss();
        let clock = config.clock_sigma_s * gauss();
        let truth = at(400.0 + 200.0 * gauss(), 400.0 + 200.0 * gauss(), (80.0 + 40.0 * gauss()).abs());
        let mut heard = hear(anchors, &truth, sound_speed);
        for o in &mut heard {
            o.timing_sigma_s = 0.0004;
            o.travel_time_s += clock + 0.0004 * gauss() + config.anchor_sigma_m * gauss() / 1500.0;
        }
        let reading = with_sensor
            .then(|| DepthReading { depth_m: (truth.depth + 0.5 * gauss()).max(0.0), sigma_m: 0.5 });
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
    #![proptest_config(ProptestConfig::with_cases(400))]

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
