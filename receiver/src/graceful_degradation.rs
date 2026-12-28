//! Positioning that keeps giving the best honest answer while conditions get worse.
//!
//! The result says what it is worth: a measured position with depth, a measured
//! position without depth, or the last position with the distance the receiver may
//! have travelled since. If there is not even that, the solver's error is returned.

use crate::solver::{solve, DepthReading, Observation, PositionFix, SolverConfig, MIN_ANCHORS};
use shared_positioning::geodesy::slant_range_m;
use shared_positioning::{GeodeticPosition, PositioningError};
use std::collections::HashSet;

/// Limits for using old data. How fast a position loses accuracy follows from
/// `SolverConfig::max_receiver_speed_mps`.
#[derive(Debug, Clone, PartialEq)]
pub struct DegradationThresholds {
    /// Ignore signals that arrived longer ago than this
    pub max_observation_age_s: f64,
    /// Report the last position no longer than this after it was measured
    pub max_dead_reckoning_s: f64,
}

impl Default for DegradationThresholds {
    fn default() -> Self {
        Self { max_observation_age_s: 5.0, max_dead_reckoning_s: 30.0 }
    }
}

/// A position and the way it was obtained.
#[derive(Debug, Clone, PartialEq)]
pub enum Positioning {
    /// Measured, including the depth
    Full3D(PositionFix),
    /// Measured, but the depth is not determined
    HorizontalOnly(PositionFix),
    /// Not measured
    DeadReckoning(LastKnownPosition),
}

/// Where the receiver was, and how far it can be from there now.
#[derive(Debug, Clone, PartialEq)]
pub struct LastKnownPosition {
    pub latitude: f64,
    pub longitude: f64,
    pub depth_m: Option<f64>,
    /// Time since the arrival of the oldest signal the position was computed from
    pub age_s: f64,
    /// Accuracy of the measurement plus the distance travelled at maximum speed
    pub horizontal_accuracy_m: f64,
    /// Likewise for the depth; `None` if `depth_m` is
    pub vertical_accuracy_m: Option<f64>,
    /// Why there is no measured position
    pub reason: PositioningError,
}

/// Number of attempts by outcome.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PositioningStatistics {
    pub full_3d: u64,
    pub horizontal_only: u64,
    pub dead_reckoning: u64,
    pub failed: u64,
}

impl PositioningStatistics {
    pub fn attempts(&self) -> u64 {
        self.measured() + self.dead_reckoning + self.failed
    }

    /// Attempts that gave a measured position.
    pub fn measured(&self) -> u64 {
        self.full_3d + self.horizontal_only
    }
}

/// Last measured position.
struct LastFix {
    fix: PositionFix,
    /// Time of the computation, in microseconds
    computed_us: u64,
    /// Age of the oldest signal at that time
    signal_age_s: f64,
}

pub struct GracefulDegradationManager {
    config: SolverConfig,
    thresholds: DegradationThresholds,
    last_fix: Option<LastFix>,
    statistics: PositioningStatistics,
}

impl GracefulDegradationManager {
    pub fn new(config: SolverConfig, thresholds: DegradationThresholds) -> Self {
        Self { config, thresholds, last_fix: None, statistics: PositioningStatistics::default() }
    }

    /// Compute the position at `now_us`, the time the ages of the observations
    /// refer to.
    pub fn attempt_positioning(
        &mut self,
        observations: &[Observation],
        depth: Option<DepthReading>,
        now_us: u64,
    ) -> Result<Positioning, PositioningError> {
        let result = self
            .fresh(observations)
            .and_then(|fresh| Ok((solve(&fresh, depth, &self.config)?, fresh)))
            .map(|(fix, fresh)| {
                let signal_age_s = oldest_signal_s(&fix, &fresh);
                self.last_fix = Some(LastFix { fix: fix.clone(), computed_us: now_us, signal_age_s });
                if fix.depth_m.is_some() { Positioning::Full3D(fix) } else { Positioning::HorizontalOnly(fix) }
            })
            .or_else(|reason| self.dead_reckoning(reason, now_us).map(Positioning::DeadReckoning));
        let counter = match &result {
            Ok(Positioning::Full3D(_)) => &mut self.statistics.full_3d,
            Ok(Positioning::HorizontalOnly(_)) => &mut self.statistics.horizontal_only,
            Ok(Positioning::DeadReckoning(_)) => &mut self.statistics.dead_reckoning,
            Err(_) => &mut self.statistics.failed,
        };
        *counter += 1;
        result
    }

    pub fn statistics(&self) -> &PositioningStatistics {
        &self.statistics
    }

    /// The observations that are recent enough. Fails if their age is what keeps
    /// them from giving a position.
    fn fresh(&self, observations: &[Observation]) -> Result<Vec<Observation>, PositioningError> {
        let limit = self.thresholds.max_observation_age_s;
        // An invalid age (NaN) is not stale; the solver reports it
        let (stale, fresh): (Vec<_>, Vec<_>) =
            observations.iter().cloned().partition(|observation| observation.age_s > limit);
        let distinct = |set: &[Observation]| set.iter().map(|o| o.id.clone()).collect::<HashSet<_>>().len();
        if distinct(&fresh) < MIN_ANCHORS && distinct(observations) >= MIN_ANCHORS {
            let oldest = stale.iter().map(|o| o.age_s).fold(0.0, f64::max);
            return Err(PositioningError::StaleData {
                oldest_anchor_age_ms: (oldest * 1000.0) as u32,
                max_allowed_age_ms: (limit * 1000.0) as u32,
                stale_anchor_ids: stale.iter().filter_map(|o| o.id.parse().ok()).collect(),
            });
        }
        Ok(fresh)
    }

    /// The last measured position, or `reason` if there is none that still helps.
    fn dead_reckoning(
        &self,
        reason: PositioningError,
        now_us: u64,
    ) -> Result<LastKnownPosition, PositioningError> {
        let Some(LastFix { fix, computed_us, signal_age_s }) = &self.last_fix else { return Err(reason) };
        // If the clock went back, the time since the fix is unknown
        let Some(since_us) = now_us.checked_sub(*computed_us) else { return Err(reason) };
        let since_s = since_us as f64 / 1e6;
        let age_s = signal_age_s + since_s;
        if age_s > self.thresholds.max_dead_reckoning_s {
            return Err(reason);
        }
        // The accuracy of the fix covers the motion up to its computation
        let travelled = self.config.max_receiver_speed_mps * since_s;
        Ok(LastKnownPosition {
            latitude: fix.latitude,
            longitude: fix.longitude,
            depth_m: fix.depth_m,
            age_s,
            horizontal_accuracy_m: fix.horizontal_accuracy_m + travelled,
            vertical_accuracy_m: fix.depth_m.map(|_| fix.vertical_accuracy_m + travelled),
            reason,
        })
    }
}

/// Age of the oldest signal in the solution, which uses the latest of each anchor.
fn oldest_signal_s(fix: &PositionFix, observations: &[Observation]) -> f64 {
    let latest = |id: &String| {
        observations.iter().filter(|o| o.id == *id).map(|o| o.age_s).fold(f64::INFINITY, f64::min)
    };
    fix.residuals_m.iter().map(|(id, _)| latest(id)).fold(0.0, f64::max)
}

/// Position of the receiver in the demonstration.
const DEMO_RECEIVER: GeodeticPosition = GeodeticPosition { latitude: 32.1270, longitude: 45.4810, depth: 40.0 };

/// Exact signals from the four corners of a square of about 900 m, at `depth_m`.
fn demo_observations(depth_m: f64, sound_speed_mps: f64) -> Vec<Observation> {
    [(32.1230, 45.4760), (32.1230, 45.4855), (32.1310, 45.4855), (32.1310, 45.4760)]
        .into_iter()
        .zip(1..)
        .map(|((latitude, longitude), id)| {
            let position = GeodeticPosition { latitude, longitude, depth: depth_m };
            Observation {
                id: id.to_string(),
                position,
                travel_time_s: slant_range_m(&position, &DEMO_RECEIVER) / sound_speed_mps,
                timing_sigma_s: 1e-5,
                age_s: 0.0,
            }
        })
        .collect()
}

/// Print how the result changes as signals are lost, next to the true position.
pub fn degradation_demo() {
    let config = SolverConfig::with_measured_sound_speed(1500.0);
    let seabed = demo_observations(80.0, config.sound_speed_mps);
    let mut contradictory = seabed.clone();
    // 30 ms are 45 m of range
    contradictory[0].travel_time_s += 0.03;
    let mut manager = GracefulDegradationManager::new(config, DegradationThresholds::default());
    let sensor = Some(DepthReading { depth_m: DEMO_RECEIVER.depth, sigma_m: 0.3 });

    let steps: [(&str, u64, &[Observation], Option<DepthReading>); 6] = [
        ("Two anchors, nothing known before", 0, &seabed[..2], sensor),
        ("Four seabed anchors and a depth sensor", 1, &seabed, sensor),
        ("Depth sensor lost: above or below the anchors?", 2, &seabed, None),
        ("Two anchors left", 6, &seabed[..2], None),
        ("Four anchors, one contradicts the others", 10, &contradictory, None),
        ("Two anchors, last position too old", 60, &seabed[..2], None),
    ];
    let depth_text = |depth: Option<f64>, accuracy: Option<f64>| match (depth, accuracy) {
        (Some(depth), Some(accuracy)) => format!("depth {depth:.1} m +/- {accuracy:.1} m"),
        _ => "depth unknown".to_string(),
    };
    println!(
        "True position: lat={:.6}, lon={:.6}, depth {:.1} m",
        DEMO_RECEIVER.latitude, DEMO_RECEIVER.longitude, DEMO_RECEIVER.depth
    );
    for (title, second, observations, depth) in steps {
        println!("\n{second:>3} s  {title}");
        match manager.attempt_positioning(observations, depth, second * 1_000_000) {
            Ok(Positioning::Full3D(fix) | Positioning::HorizontalOnly(fix)) => {
                println!(
                    "       MEASURED lat={:.6}, lon={:.6} +/- {:.1} m, {}",
                    fix.latitude,
                    fix.longitude,
                    fix.horizontal_accuracy_m,
                    depth_text(fix.depth_m, Some(fix.vertical_accuracy_m))
                );
                for warning in &fix.warnings {
                    println!("       Warning: {warning}");
                }
            }
            Ok(Positioning::DeadReckoning(last)) => {
                println!(
                    "       NOT MEASURED, position {:.0} s ago: lat={:.6}, lon={:.6} +/- {:.1} m, {}",
                    last.age_s,
                    last.latitude,
                    last.longitude,
                    last.horizontal_accuracy_m,
                    depth_text(last.depth_m, last.vertical_accuracy_m)
                );
                println!("       Reason: {}", last.reason);
            }
            Err(error) => println!("       NO POSITION: {error}"),
        }
    }
    let statistics = manager.statistics();
    println!(
        "\n{} attempts: {} measured ({} with depth), {} from the last position, {} without a position",
        statistics.attempts(),
        statistics.measured(),
        statistics.full_3d,
        statistics.dead_reckoning,
        statistics.failed
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use shared_positioning::GeometryIssue;

    const SECOND: u64 = 1_000_000;
    const SENSOR: Option<DepthReading> = Some(DepthReading { depth_m: 40.0, sigma_m: 0.3 });

    fn manager() -> GracefulDegradationManager {
        let config =
            SolverConfig { max_receiver_speed_mps: 5.0, ..SolverConfig::with_measured_sound_speed(1500.0) };
        GracefulDegradationManager::new(config, DegradationThresholds::default())
    }

    /// Exact signals from anchors at a depth of 80 m.
    fn heard() -> Vec<Observation> {
        demo_observations(80.0, 1500.0)
    }

    fn horizontal_error(latitude: f64, longitude: f64) -> f64 {
        slant_range_m(&GeodeticPosition { latitude, longitude, ..DEMO_RECEIVER }, &DEMO_RECEIVER)
    }

    fn last_known(result: Result<Positioning, PositioningError>) -> LastKnownPosition {
        match result {
            Ok(Positioning::DeadReckoning(last)) => last,
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn depth_known_is_full_3d() {
        match manager().attempt_positioning(&heard(), SENSOR, 0).unwrap() {
            Positioning::Full3D(fix) => {
                // Exact data: 10 cm covers the pull of the error model
                assert!(horizontal_error(fix.latitude, fix.longitude) < 0.1, "{fix:?}");
                assert!((fix.depth_m.unwrap() - 40.0).abs() < 0.7, "{fix:?}");
            }
            other => panic!("{other:?}"),
        }
    }

    /// 40 and 120 m fit the ranges equally well.
    #[test]
    fn depth_unknown_is_horizontal_only() {
        match manager().attempt_positioning(&heard(), None, 0).unwrap() {
            Positioning::HorizontalOnly(fix) => {
                assert_eq!(fix.depth_m, None);
                let error = horizontal_error(fix.latitude, fix.longitude);
                assert!(error <= fix.horizontal_accuracy_m, "{fix:?}");
            }
            other => panic!("{other:?}"),
        }
    }

    /// Regression: two anchors used to give a position on the line between them.
    #[test]
    fn two_anchors_never_give_a_measured_position() {
        let mut manager = manager();
        for _ in 0..2 {
            let error = manager.attempt_positioning(&heard()[..2], SENSOR, 0).unwrap_err();
            assert!(
                matches!(error, PositioningError::InsufficientAnchors { available: 2, required: 3, .. }),
                "{error:?}"
            );
        }
        assert_eq!(manager.statistics().failed, 2);
    }

    #[test]
    fn dead_reckoning_repeats_the_last_position_with_growing_uncertainty() {
        let mut manager = manager();
        let fix = match manager.attempt_positioning(&heard(), SENSOR, SECOND).unwrap() {
            Positioning::Full3D(fix) => fix,
            other => panic!("{other:?}"),
        };
        for age in [0, 4, 30] {
            let result = manager.attempt_positioning(&heard()[..2], SENSOR, (1 + age) * SECOND);
            let last = last_known(result);
            assert_eq!((last.latitude, last.longitude), (fix.latitude, fix.longitude));
            assert_eq!((last.depth_m, last.age_s), (fix.depth_m, age as f64));
            // Dead reckoning does not renew the position, so the age is not reset
            let travelled = 5.0 * age as f64;
            assert!((last.horizontal_accuracy_m - fix.horizontal_accuracy_m - travelled).abs() < 1e-9);
            assert!((last.vertical_accuracy_m.unwrap() - fix.vertical_accuracy_m - travelled).abs() < 1e-9);
            assert!(matches!(last.reason, PositioningError::InsufficientAnchors { available: 2, .. }));
        }
        let error = manager.attempt_positioning(&heard()[..2], SENSOR, 31 * SECOND + 1).unwrap_err();
        assert!(matches!(error, PositioningError::InsufficientAnchors { available: 2, .. }), "{error:?}");
    }

    /// Regression: the age was counted from the computation, although the signals
    /// had arrived long before. The receiver moves at its maximum speed.
    #[test]
    fn dead_reckoning_counts_from_the_oldest_signal() {
        let config =
            SolverConfig { max_receiver_speed_mps: 1.5, ..SolverConfig::with_measured_sound_speed(1500.0) };
        let mut manager = GracefulDegradationManager::new(config, DegradationThresholds::default());
        let mut observations = heard();
        observations.iter_mut().for_each(|o| o.age_s = 4.0);
        // An overtaken signal is not used, so its age does not matter
        observations.push(Observation { age_s: 4.9, ..observations[0].clone() });
        // The receiver was at DEMO_RECEIVER when the signals arrived, at 6 s
        manager.attempt_positioning(&observations, SENSOR, 10 * SECOND).unwrap();
        for second in [10, 11, 36] {
            let last = last_known(manager.attempt_positioning(&[], SENSOR, second * SECOND));
            assert!((last.age_s - (second as f64 - 6.0)).abs() < 1e-9, "{last:?}");
            let travelled = 1.5 * last.age_s;
            let error = travelled + horizontal_error(last.latitude, last.longitude);
            assert!(error <= last.horizontal_accuracy_m, "{error} m off: {last:?}");
            // Counted once: the rest is the accuracy of the ranges, about 3 m
            assert!(last.horizontal_accuracy_m < travelled + 5.0, "{last:?}");
        }
        let error = manager.attempt_positioning(&[], SENSOR, 36 * SECOND + 1).unwrap_err();
        assert!(matches!(error, PositioningError::InsufficientAnchors { available: 0, .. }), "{error:?}");
    }

    #[test]
    fn dead_reckoning_does_not_invent_a_depth() {
        let mut manager = manager();
        manager.attempt_positioning(&heard(), None, 0).unwrap();
        let last = last_known(manager.attempt_positioning(&[], None, SECOND));
        assert_eq!((last.depth_m, last.vertical_accuracy_m), (None, None));
    }

    #[test]
    fn a_clock_that_went_back_ends_dead_reckoning() {
        let mut manager = manager();
        manager.attempt_positioning(&heard(), SENSOR, 10 * SECOND).unwrap();
        let error = manager.attempt_positioning(&[], SENSOR, 9 * SECOND).unwrap_err();
        assert!(matches!(error, PositioningError::InsufficientAnchors { available: 0, .. }), "{error:?}");
    }

    #[test]
    fn contradictory_measurements_are_reported_as_such() {
        let mut bad = heard();
        bad[0].travel_time_s += 0.03;
        let is_inconsistent =
            |error: &PositioningError| matches!(error, PositioningError::InconsistentMeasurements { .. });

        let mut manager = manager();
        let error = manager.attempt_positioning(&bad, None, 0).unwrap_err();
        assert!(is_inconsistent(&error), "{error:?}");

        manager.attempt_positioning(&heard(), None, 0).unwrap();
        let last = last_known(manager.attempt_positioning(&bad, None, SECOND));
        assert!(is_inconsistent(&last.reason), "{last:?}");
    }

    /// Regression: a line of anchors used to be rated as good geometry.
    #[test]
    fn degenerate_geometry_is_refused() {
        let mut line = heard();
        for (i, observation) in line.iter_mut().enumerate() {
            observation.position.latitude = 32.1230;
            observation.position.longitude = 45.4760 + 0.003 * i as f64;
            observation.travel_time_s = slant_range_m(&observation.position, &DEMO_RECEIVER) / 1500.0;
        }
        let error = manager().attempt_positioning(&line, None, 0).unwrap_err();
        assert!(
            matches!(error, PositioningError::DegenerateGeometry { geometry_type: GeometryIssue::Collinear, .. }),
            "{error:?}"
        );
    }

    /// Regression: old signals used to go into the solution once a mode was chosen.
    #[test]
    fn old_signals_are_not_used() {
        let mut observations = heard();
        observations[3].age_s = 5.1;
        // Far off, so using it would show
        observations[3].travel_time_s += 0.1;
        match manager().attempt_positioning(&observations, SENSOR, 0).unwrap() {
            Positioning::Full3D(fix) => {
                assert_eq!(fix.residuals_m.len(), 3);
                assert!(horizontal_error(fix.latitude, fix.longitude) < 0.1, "{fix:?}");
            }
            other => panic!("{other:?}"),
        }

        observations[2].age_s = 9.0;
        match manager().attempt_positioning(&observations, SENSOR, 0).unwrap_err() {
            PositioningError::StaleData { oldest_anchor_age_ms, max_allowed_age_ms, stale_anchor_ids } => {
                assert_eq!((oldest_anchor_age_ms, max_allowed_age_ms), (9000, 5000));
                assert_eq!(stale_anchor_ids, [3, 4]);
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn an_invalid_age_is_an_error() {
        let mut observations = heard();
        observations[0].age_s = f64::NAN;
        let error = manager().attempt_positioning(&observations, SENSOR, 0).unwrap_err();
        assert!(
            matches!(&error, PositioningError::ConfigurationError { parameter, .. } if parameter == "age_s"),
            "{error:?}"
        );
    }

    #[test]
    fn recovers_and_counts_every_outcome() {
        let mut manager = manager();
        let all = heard();
        manager.attempt_positioning(&[], None, 0).unwrap_err();
        assert!(matches!(manager.attempt_positioning(&all, SENSOR, SECOND), Ok(Positioning::Full3D(_))));
        assert!(matches!(manager.attempt_positioning(&all, None, 2 * SECOND), Ok(Positioning::HorizontalOnly(_))));
        last_known(manager.attempt_positioning(&all[..1], None, 3 * SECOND));
        assert!(matches!(manager.attempt_positioning(&all, SENSOR, 4 * SECOND), Ok(Positioning::Full3D(_))));
        // The new position replaces the old one
        assert_eq!(last_known(manager.attempt_positioning(&[], None, 5 * SECOND)).age_s, 1.0);
        let expected = PositioningStatistics { full_3d: 2, horizontal_only: 1, dead_reckoning: 2, failed: 1 };
        assert_eq!(manager.statistics(), &expected);
        assert_eq!((expected.attempts(), expected.measured()), (6, 3));
    }

    #[test]
    fn demo_runs() {
        degradation_demo();
    }
}
