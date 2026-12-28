//! Smooths a sequence of position fixes.
//!
//! A constant-velocity Kalman filter with a separate velocity for each axis. East
//! and north are metres from the first fix, in a frame that stays fixed while the
//! track lasts; the anchors a fix was computed from may change at any time.
//!
//! Consecutive fixes share errors (sound speed, clock offset, anchor positions)
//! that averaging does not remove. The stated accuracy therefore assumes that the
//! errors of all fixes are fully correlated: smoothing makes the track steadier,
//! but is never claimed to make it more accurate than the fixes.

use crate::solver::{PositionFix, RADIUS_95};
use nalgebra::Vector3;
use shared_positioning::error_handling::ValidationIssue;
use shared_positioning::geodesy::{down_from_depth, geodetic_to_local, local_to_geodetic, slant_range_m};
use shared_positioning::{GeodeticPosition, PositioningError, TimingIssue};

/// Half-width of a 95 % interval in standard deviations.
const HALF_WIDTH_95: f64 = 1.96;
/// 99.99 % point of chi-squared with two degrees of freedom. A receiver that
/// moves as configured exceeds it once in 10 000 fixes, and less often in depth.
const GATE_CHI2: f64 = 18.42;
/// This many fixes in a row that do not match the track prove the track wrong.
const MAX_REJECTIONS: u32 = 5;
/// An acceleration lasts about this long, or for the whole interval between two
/// fixes if that is longer.
const ACCELERATION_TIME_S: f64 = 1.0;

/// How the receiver is expected to move.
#[derive(Debug, Clone, PartialEq)]
pub struct TrackerConfig {
    /// Typical acceleration (one standard deviation)
    pub acceleration_sigma_mps2: f64,
    /// Speed the receiver cannot exceed
    pub max_speed_mps: f64,
    /// Time without a fix after which the track is given up
    pub max_gap_s: f64,
}

impl TrackerConfig {
    /// A diver or a small underwater drone. The speed has no default, because it
    /// must be the one the solver assumes.
    pub fn new(max_speed_mps: f64) -> Self {
        Self { acceleration_sigma_mps2: 0.5, max_speed_mps, max_gap_s: 30.0 }
    }
}

/// Smoothed position and velocity at the time of the latest fix.
#[derive(Debug, Clone, PartialEq)]
pub struct TrackEstimate {
    pub latitude: f64,
    pub longitude: f64,
    /// Extrapolated if the latest fix has no depth; `None` if no fix had one
    /// within the maximum gap
    pub depth_m: Option<f64>,
    /// Whether the latest fix has a depth
    pub depth_measured: bool,
    pub east_mps: f64,
    pub north_mps: f64,
    /// Positive when descending. Known whenever `depth_m` is.
    pub down_mps: Option<f64>,
    /// Radius that contains the true horizontal position with 95 % probability
    pub horizontal_accuracy_m: f64,
    /// Half-width of the 95 % depth interval. Known whenever `depth_m` is.
    pub vertical_accuracy_m: Option<f64>,
    /// The track started anew with this fix; earlier estimates do not connect to it
    pub restarted: bool,
}

/// Position and velocity along one axis.
#[derive(Debug, Clone, PartialEq)]
struct Axis {
    position: f64,
    velocity: f64,
    /// Covariance for independent fix errors, which sets the filter gain
    var_position: f64,
    covariance: f64,
    var_velocity: f64,
    /// Standard deviation of the position if the fix errors are fully correlated
    correlated_sigma: f64,
}

impl Axis {
    fn new(position: f64, sigma: f64, config: &TrackerConfig) -> Self {
        Self {
            position,
            velocity: 0.0,
            var_position: sigma * sigma,
            covariance: 0.0,
            // The maximum speed is the 95 % limit of the unknown velocity
            var_velocity: (config.max_speed_mps / HALF_WIDTH_95).powi(2),
            correlated_sigma: sigma,
        }
    }

    fn predict(&self, dt: f64, config: &TrackerConfig) -> Self {
        let noise = config.acceleration_sigma_mps2.powi(2) * dt.max(ACCELERATION_TIME_S);
        let var_position = self.var_position
            + 2.0 * dt * self.covariance
            + dt * dt * self.var_velocity
            + noise * dt.powi(3) / 3.0;
        let growth = (var_position - self.var_position).max(0.0);
        Self {
            position: self.position + self.velocity * dt,
            velocity: self.velocity,
            var_position,
            covariance: self.covariance + dt * self.var_velocity + noise * dt * dt / 2.0,
            var_velocity: self.var_velocity + noise * dt,
            correlated_sigma: (self.correlated_sigma.powi(2) + growth).sqrt(),
        }
    }

    /// Squared innovation in units of its variance.
    fn mismatch(&self, measured: f64, sigma: f64) -> f64 {
        (measured - self.position).powi(2) / (self.var_position + sigma * sigma)
    }

    fn correct(&self, measured: f64, sigma: f64) -> Self {
        let innovation = measured - self.position;
        let variance = self.var_position + sigma * sigma;
        let (gain, velocity_gain) = (self.var_position / variance, self.covariance / variance);
        Self {
            position: self.position + gain * innovation,
            velocity: self.velocity + velocity_gain * innovation,
            var_position: (1.0 - gain) * self.var_position,
            covariance: (1.0 - gain) * self.covariance,
            var_velocity: self.var_velocity - velocity_gain * self.covariance,
            correlated_sigma: (1.0 - gain) * self.correlated_sigma + gain * sigma,
        }
    }
}

/// Depth axis and the time of its last measurement.
#[derive(Debug, Clone, PartialEq)]
struct DepthTrack {
    axis: Axis,
    measured_us: u64,
    /// Accuracy (95 %) at that time
    measured_accuracy_m: f64,
}

impl DepthTrack {
    fn new(axis: Axis, measured_us: u64) -> Self {
        Self { measured_accuracy_m: HALF_WIDTH_95 * axis.correlated_sigma, axis, measured_us }
    }

    /// Accuracy (95 %) at `time_us`. The typical acceleration alone is too
    /// optimistic: the receiver may have turned to full speed right after the
    /// last measurement, while the track went on as before.
    fn accuracy_m(&self, time_us: u64, max_speed_mps: f64) -> f64 {
        let age_s = time_us.saturating_sub(self.measured_us) as f64 / 1e6;
        let reachable = self.measured_accuracy_m + (max_speed_mps + self.axis.velocity.abs()) * age_s;
        reachable.max(HALF_WIDTH_95 * self.axis.correlated_sigma)
    }
}

#[derive(Debug, Clone, PartialEq)]
struct Track {
    /// Origin of the local frame
    origin: GeodeticPosition,
    time_us: u64,
    east: Axis,
    north: Axis,
    depth: Option<DepthTrack>,
}

/// One fix, checked and expressed in filter terms.
struct Measurement {
    time_us: u64,
    /// The position on the surface above the receiver
    surface: GeodeticPosition,
    horizontal_sigma_m: f64,
    /// Depth and its standard deviation
    depth: Option<(f64, f64)>,
}

impl Measurement {
    fn new(fix: &PositionFix, time_us: u64) -> Result<Self, PositioningError> {
        // The solver accepts no accuracy limit above 10 km
        let mut checks = vec![
            ("latitude", fix.latitude, -90.0, 90.0),
            ("longitude", fix.longitude, -180.0, 180.0),
            ("horizontal_accuracy_m", fix.horizontal_accuracy_m, 0.0, 10_000.0),
        ];
        if let Some(depth) = fix.depth_m {
            checks.push(("depth_m", depth, 0.0, 11_000.0));
            checks.push(("vertical_accuracy_m", fix.vertical_accuracy_m, 0.0, 10_000.0));
        }
        for (name, value, min, max) in checks {
            // Written so that NaN fails the check
            if !(value >= min && value <= max) {
                return Err(PositioningError::PositionValidationError {
                    position: (fix.latitude, fix.longitude, fix.depth_m.unwrap_or(f64::NAN)),
                    validation_issue: ValidationIssue::CoordinateInvalid {
                        coordinate: name.to_string(),
                        value,
                    },
                    previous_position: None,
                });
            }
        }
        // No acoustic fix is better than a centimetre; zero would break the filter
        let sigma = |accuracy: f64, factor: f64| (accuracy / factor).max(0.01);
        Ok(Self {
            time_us,
            surface: GeodeticPosition { latitude: fix.latitude, longitude: fix.longitude, depth: 0.0 },
            horizontal_sigma_m: sigma(fix.horizontal_accuracy_m, RADIUS_95),
            depth: fix.depth_m.map(|depth| (depth, sigma(fix.vertical_accuracy_m, HALF_WIDTH_95))),
        })
    }
}

impl Track {
    fn start(fix: &Measurement, config: &TrackerConfig) -> Self {
        let horizontal = Axis::new(0.0, fix.horizontal_sigma_m, config);
        Self {
            origin: fix.surface,
            time_us: fix.time_us,
            east: horizontal.clone(),
            north: horizontal,
            depth: fix.depth.map(|(depth, sigma)| DepthTrack::new(Axis::new(depth, sigma, config), fix.time_us)),
        }
    }

    fn surface(&self) -> GeodeticPosition {
        let (east, north) = (self.east.position, self.north.position);
        local_to_geodetic(&Vector3::new(east, north, down_from_depth(east, north, 0.0)), &self.origin)
    }

    /// The track including `fix`, or the reason why the two do not match.
    fn advance(&self, fix: &Measurement, config: &TrackerConfig) -> Result<Self, PositioningError> {
        let dt = fix.time_us.saturating_sub(self.time_us) as f64 / 1e6;
        if dt == 0.0 {
            return Err(PositioningError::TimingError {
                error_type: TimingIssue::MessageOrderingError,
                time_offset_ms: -((self.time_us.abs_diff(fix.time_us) / 1000) as i64),
                affected_anchors: Vec::new(),
            });
        }
        let (east, north) = (self.east.predict(dt, config), self.north.predict(dt, config));
        // Without a measurement for too long, the extrapolated depth means nothing
        let depth = self
            .depth
            .as_ref()
            .filter(|d| (fix.time_us - d.measured_us) as f64 / 1e6 <= config.max_gap_s)
            .map(|d| DepthTrack { axis: d.axis.predict(dt, config), ..d.clone() });

        let gate = GATE_CHI2.sqrt();
        let reachable = |before: &Axis, sigma: f64| {
            config.max_speed_mps * dt + gate * (before.correlated_sigma + sigma)
        };
        let local = geodetic_to_local(&fix.surface, &self.origin);
        let mut distance = slant_range_m(&self.surface(), &fix.surface);
        let mut plausible = distance <= reachable(&self.east, fix.horizontal_sigma_m)
            && east.mismatch(local.x, fix.horizontal_sigma_m)
                + north.mismatch(local.y, fix.horizontal_sigma_m)
                <= GATE_CHI2;
        if let (Some(before), Some(predicted), Some((measured, sigma))) = (&self.depth, &depth, fix.depth) {
            let change = (measured - before.axis.position).abs();
            distance = distance.hypot(change);
            plausible &= change <= reachable(&before.axis, sigma)
                && predicted.axis.mismatch(measured, sigma) <= GATE_CHI2;
        }
        if !plausible {
            let before = self.surface();
            let depth_or_nan = |depth: Option<f64>| depth.unwrap_or(f64::NAN);
            return Err(PositioningError::PositionValidationError {
                position: (
                    fix.surface.latitude,
                    fix.surface.longitude,
                    depth_or_nan(fix.depth.map(|(depth, _)| depth)),
                ),
                validation_issue: ValidationIssue::UnrealisticJump {
                    distance_m: distance,
                    time_ms: (dt * 1000.0) as u64,
                },
                previous_position: Some((
                    before.latitude,
                    before.longitude,
                    depth_or_nan(self.depth.as_ref().map(|d| d.axis.position)),
                )),
            });
        }

        let depth = match (depth, fix.depth) {
            (Some(predicted), Some((measured, sigma))) => {
                Some(DepthTrack::new(predicted.axis.correct(measured, sigma), fix.time_us))
            }
            (None, Some((measured, sigma))) => {
                Some(DepthTrack::new(Axis::new(measured, sigma, config), fix.time_us))
            }
            (predicted, None) => predicted,
        };
        Ok(Self {
            origin: self.origin,
            time_us: fix.time_us,
            east: east.correct(local.x, fix.horizontal_sigma_m),
            north: north.correct(local.y, fix.horizontal_sigma_m),
            depth,
        })
    }

    fn estimate(&self, restarted: bool, config: &TrackerConfig) -> TrackEstimate {
        let position = self.surface();
        let depth = self.depth.as_ref();
        TrackEstimate {
            latitude: position.latitude,
            longitude: position.longitude,
            depth_m: depth.map(|d| d.axis.position.max(0.0)),
            depth_measured: depth.is_some_and(|d| d.measured_us == self.time_us),
            east_mps: self.east.velocity,
            north_mps: self.north.velocity,
            down_mps: depth.map(|d| d.axis.velocity),
            horizontal_accuracy_m: RADIUS_95 * self.east.correlated_sigma,
            vertical_accuracy_m: depth.map(|d| d.accuracy_m(self.time_us, config.max_speed_mps)),
            restarted,
        }
    }
}

/// Follows one receiver.
#[derive(Debug, Clone)]
pub struct Tracker {
    config: TrackerConfig,
    track: Option<Track>,
    /// Consecutive fixes that did not match the track
    rejections: u32,
}

impl Tracker {
    pub fn new(config: TrackerConfig) -> Self {
        Self { config, track: None, rejections: 0 }
    }

    /// Add the fix measured at `time_us` and return the smoothed position.
    ///
    /// A fix that is not later than the previous one, or that the receiver cannot
    /// have reached, is refused and leaves the track as it was. The track starts
    /// anew after a long gap, and with the fifth refused fix in a row, because
    /// then the track itself (or its clock) must be wrong.
    pub fn update(&mut self, fix: &PositionFix, time_us: u64) -> Result<TrackEstimate, PositioningError> {
        let fix = Measurement::new(fix, time_us)?;
        let advanced = match &self.track {
            Some(track) if time_us.saturating_sub(track.time_us) as f64 / 1e6 <= self.config.max_gap_s => {
                track.advance(&fix, &self.config).map(|track| (track, false))
            }
            _ => Ok((Track::start(&fix, &self.config), true)),
        };
        let (track, restarted) = match advanced {
            Ok(advanced) => advanced,
            Err(_) if self.rejections + 1 >= MAX_REJECTIONS => (Track::start(&fix, &self.config), true),
            Err(error) => {
                self.rejections += 1;
                return Err(error);
            }
        };
        self.rejections = 0;
        let estimate = track.estimate(restarted, &self.config);
        self.track = Some(track);
        Ok(estimate)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use rand::{rngs::StdRng, Rng, SeedableRng};

    const START: GeodeticPosition = GeodeticPosition { latitude: 32.12345, longitude: 45.47675, depth: 0.0 };
    const SECOND: u64 = 1_000_000;
    const MAX_SPEED_MPS: f64 = 5.0;

    fn gaussian(rng: &mut StdRng) -> f64 {
        let u: f64 = 1.0 - rng.gen::<f64>();
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * rng.gen::<f64>()).cos()
    }

    /// A fix `east` and `north` metres from `origin`, accurate to 1 m (one
    /// standard deviation) horizontally and vertically.
    fn fix_from(origin: &GeodeticPosition, east: f64, north: f64, depth_m: Option<f64>) -> PositionFix {
        let down = down_from_depth(east, north, 0.0);
        let position = local_to_geodetic(&Vector3::new(east, north, down), origin);
        PositionFix {
            latitude: position.latitude,
            longitude: position.longitude,
            depth_m,
            // Relative to the anchors, so useless for the tracker
            east_m: f64::NAN,
            north_m: f64::NAN,
            horizontal_accuracy_m: RADIUS_95,
            vertical_accuracy_m: HALF_WIDTH_95,
            single_fault_horizontal_m: 5.0,
            single_fault_vertical_m: 5.0,
            condition_number: 1.0,
            hdop: 1.0,
            vdop: 1.0,
            chi_squared: 0.0,
            redundancy: 1,
            residuals_m: Vec::new(),
            excluded_anchors: Vec::new(),
            warnings: Vec::new(),
        }
    }

    fn fix(east: f64, north: f64, depth: f64) -> PositionFix {
        fix_from(&START, east, north, Some(depth))
    }

    /// East and north of an estimate relative to `origin`.
    fn offset(estimate: &TrackEstimate, origin: &GeodeticPosition) -> (f64, f64) {
        let position =
            GeodeticPosition { latitude: estimate.latitude, longitude: estimate.longitude, depth: 0.0 };
        let local = geodetic_to_local(&position, origin);
        (local.x, local.y)
    }

    fn is_jump(error: &PositioningError) -> bool {
        matches!(
            error,
            PositioningError::PositionValidationError {
                validation_issue: ValidationIssue::UnrealisticJump { .. },
                ..
            }
        )
    }

    fn is_out_of_order(error: &PositioningError) -> bool {
        matches!(
            error,
            PositioningError::TimingError { error_type: TimingIssue::MessageOrderingError, .. }
        )
    }

    /// Regression: one velocity shared by all axes made a receiver moving east
    /// drift north and down as well.
    #[test]
    fn motion_along_one_axis_does_not_leak_into_the_others() {
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        for t in 0..60 {
            let estimate = tracker.update(&fix(1.5 * t as f64, 0.0, 20.0), t * SECOND).unwrap();
            let (east, north) = offset(&estimate, &START);
            assert_eq!(estimate.restarted, t == 0);
            // Exact input: only the rounding of degrees remains, about 1 nm
            assert!(north.abs() < 1e-6 && estimate.north_mps.abs() < 1e-6, "{t}: {estimate:?}");
            assert!((estimate.depth_m.unwrap() - 20.0).abs() < 1e-6, "{t}: {estimate:?}");
            assert!(estimate.down_mps.unwrap().abs() < 1e-6, "{t}: {estimate:?}");
            if t > 20 {
                // The velocity is learnt from zero, to within a centimetre by now
                assert!((east - 1.5 * t as f64).abs() < 0.01, "{t}: {east}");
                assert!((estimate.east_mps - 1.5).abs() < 0.01, "{t}: {estimate:?}");
            }
        }
    }

    #[test]
    fn each_axis_has_its_own_velocity() {
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        let mut last = None;
        for t in 0..60 {
            let s = t as f64;
            last = Some(tracker.update(&fix(1.0 * s, -2.0 * s, 10.0 + 0.5 * s), t * SECOND).unwrap());
        }
        let last = last.unwrap();
        assert!((last.east_mps - 1.0).abs() < 0.01, "{last:?}");
        assert!((last.north_mps + 2.0).abs() < 0.01, "{last:?}");
        assert!((last.down_mps.unwrap() - 0.5).abs() < 0.01, "{last:?}");
        assert!((last.depth_m.unwrap() - 39.5).abs() < 0.01, "{last:?}");
    }

    /// The covariance that sets the gain must describe the actual errors, and
    /// smoothing must reduce the noise of the fixes.
    #[test]
    fn covariance_matches_independent_noise() {
        let mut rng = StdRng::seed_from_u64(1);
        let (mut normalised, mut smoothed, mut raw, mut within, mut count) = (0.0, 0.0, 0.0f64, 0, 0);
        let config = TrackerConfig { acceleration_sigma_mps2: 0.05, ..TrackerConfig::new(MAX_SPEED_MPS) };
        for _ in 0..200 {
            let mut tracker = Tracker::new(config.clone());
            let (mut east, mut speed) = (0.0, 1.0);
            for t in 0..40 {
                let acceleration = 0.05 * gaussian(&mut rng);
                // The filter's motion model: white acceleration, here in 1 s steps
                east += speed + acceleration / 2.0;
                speed += acceleration;
                let (noise_east, noise_north) = (gaussian(&mut rng), gaussian(&mut rng));
                let noisy = fix(east + noise_east, noise_north, 20.0);
                let estimate = tracker.update(&noisy, t * SECOND).unwrap();
                if t < 20 {
                    continue;
                }
                let (e, n) = offset(&estimate, &START);
                let track = tracker.track.as_ref().unwrap();
                normalised += (e - east).powi(2) / track.east.var_position;
                smoothed += (e - east).powi(2) + n.powi(2);
                raw += noise_east.powi(2) + noise_north.powi(2);
                within += u32::from((e - east).hypot(n) <= estimate.horizontal_accuracy_m);
                count += 1;
            }
        }
        // Expected value 1. The 4000 samples are correlated over about ten steps,
        // so their mean scatters by about 0.07.
        let normalised: f64 = normalised / count as f64;
        assert!((0.8..1.2).contains(&normalised), "{normalised}");
        let improvement: f64 = (smoothed / raw).sqrt();
        assert!(improvement < 0.6, "{improvement}");
        assert!(within as f64 >= 0.95 * count as f64, "{within} of {count}");
    }

    /// An error common to all fixes is not averaged away, so the accuracy must not
    /// shrink as if it were.
    #[test]
    fn stated_accuracy_covers_a_common_error() {
        let mut rng = StdRng::seed_from_u64(2);
        let mut within = 0;
        for _ in 0..1000 {
            let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
            let (east, north, down) = (gaussian(&mut rng), gaussian(&mut rng), gaussian(&mut rng));
            let mut last = None;
            for t in 0..30 {
                last = Some(tracker.update(&fix(east, north, 50.0 + down), t * SECOND).unwrap());
            }
            let last = last.unwrap();
            assert!(last.horizontal_accuracy_m >= RADIUS_95, "{last:?}");
            assert!(last.vertical_accuracy_m.unwrap() >= HALF_WIDTH_95, "{last:?}");
            let (e, n) = offset(&last, &START);
            within += u32::from(e.hypot(n) <= last.horizontal_accuracy_m);
        }
        assert!(within >= 950, "{within} of 1000");
    }

    #[test]
    fn a_jump_is_refused_and_leaves_the_track_unchanged() {
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        for t in 0..10 {
            tracker.update(&fix(t as f64, 0.0, 20.0), t * SECOND).unwrap();
        }
        let before = tracker.track.clone();
        for jump in [fix(500.0, 0.0, 20.0), fix(10.0, 0.0, 90.0)] {
            let error = tracker.update(&jump, 10 * SECOND).unwrap_err();
            match &error {
                PositioningError::PositionValidationError {
                    validation_issue: ValidationIssue::UnrealisticJump { distance_m, time_ms },
                    previous_position: Some(previous),
                    ..
                } => {
                    assert!(*distance_m > 60.0 && *time_ms == 1000, "{error:?}");
                    assert!((previous.2 - 20.0).abs() < 0.01);
                }
                other => panic!("{other:?}"),
            }
            assert_eq!(tracker.track, before);
        }
        let estimate = tracker.update(&fix(10.0, 0.0, 20.0), 10 * SECOND).unwrap();
        assert!((offset(&estimate, &START).0 - 10.0).abs() < 0.3, "{estimate:?}");
        assert_eq!(tracker.rejections, 0);
    }

    /// 11 m are within reach of a receiver at maximum speed (5 m in one second and
    /// 8.6 m for the uncertainties), but not of one that has been at rest.
    #[test]
    fn a_step_that_contradicts_the_motion_is_refused() {
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        for t in 0..20 {
            tracker.update(&fix(0.0, 0.0, 20.0), t * SECOND).unwrap();
        }
        for step in [fix(0.0, 11.0, 20.0), fix(0.0, 0.0, 31.0)] {
            assert!(is_jump(&tracker.update(&step, 20 * SECOND).unwrap_err()));
        }
        tracker.update(&fix(0.0, 2.0, 22.0), 20 * SECOND).unwrap();
    }

    /// The antipode has the same east and north as the start.
    #[test]
    fn the_far_side_of_the_earth_is_a_jump() {
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        let mut near = fix(0.0, 0.0, 20.0);
        (near.latitude, near.longitude) = (0.0, 0.0);
        tracker.update(&near, 0).unwrap();
        let far = PositionFix { longitude: 180.0, ..near };
        assert!(is_jump(&tracker.update(&far, SECOND).unwrap_err()));
    }

    /// After 20 s the filter's own uncertainty is large, but the receiver still
    /// cannot be faster than its maximum speed.
    #[test]
    fn maximum_speed_limits_the_distance_after_a_pause() {
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        tracker.update(&fix(0.0, 0.0, 20.0), 0).unwrap();
        // 100 m at 5 m/s, and 8.6 m for the uncertainty of the two fixes
        assert!(is_jump(&tracker.update(&fix(112.0, 0.0, 20.0), 20 * SECOND).unwrap_err()));
        tracker.update(&fix(95.0, 0.0, 20.0), 20 * SECOND).unwrap();
    }

    #[test]
    fn a_wrong_start_does_not_lock_the_receiver_out() {
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        tracker.update(&fix(5000.0, 0.0, 20.0), 0).unwrap();
        for t in 1..5 {
            assert!(is_jump(&tracker.update(&fix(0.0, 0.0, 20.0), t * SECOND).unwrap_err()));
        }
        let estimate = tracker.update(&fix(0.0, 0.0, 20.0), 5 * SECOND).unwrap();
        assert!(estimate.restarted);
        assert!(offset(&estimate, &START).0.abs() < 1e-6, "{estimate:?}");
        assert!(!tracker.update(&fix(0.0, 0.0, 20.0), 6 * SECOND).unwrap().restarted);
    }

    #[test]
    fn a_long_gap_starts_a_new_track() {
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        tracker.update(&fix(0.0, 0.0, 20.0), 0).unwrap();
        assert!(!tracker.update(&fix(1.0, 0.0, 20.0), 30 * SECOND).unwrap().restarted);
        let estimate = tracker.update(&fix(900.0, 0.0, 20.0), 60 * SECOND + 1).unwrap();
        assert!(estimate.restarted);
        assert_eq!((estimate.east_mps, estimate.north_mps), (0.0, 0.0));
        assert!((offset(&estimate, &START).0 - 900.0).abs() < 1e-6);
    }

    #[test]
    fn out_of_order_fixes_are_refused() {
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        tracker.update(&fix(0.0, 0.0, 20.0), 10 * SECOND).unwrap();
        let before = tracker.track.clone();
        for (time_us, offset_ms) in [(10 * SECOND, 0), (7 * SECOND, -3000), (0, -10_000)] {
            let error = tracker.update(&fix(0.0, 0.0, 20.0), time_us).unwrap_err();
            assert!(is_out_of_order(&error), "{error:?}");
            assert!(
                matches!(error, PositioningError::TimingError { time_offset_ms, .. } if time_offset_ms == offset_ms),
                "{error:?}"
            );
            assert_eq!(tracker.track, before);
        }
        tracker.update(&fix(0.0, 0.0, 20.0), 11 * SECOND).unwrap();
    }

    /// One fix with a time far in the future must not block all later ones.
    #[test]
    fn recovers_from_a_wrong_time() {
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        tracker.update(&fix(0.0, 0.0, 20.0), u64::MAX).unwrap();
        for t in 1..5 {
            assert!(is_out_of_order(&tracker.update(&fix(0.0, 0.0, 20.0), t * SECOND).unwrap_err()));
        }
        assert!(tracker.update(&fix(0.0, 0.0, 20.0), 5 * SECOND).unwrap().restarted);
        assert!(!tracker.update(&fix(0.0, 0.0, 20.0), 6 * SECOND).unwrap().restarted);
    }

    #[test]
    fn a_fix_without_depth_updates_only_the_horizontal_position() {
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        let shallow = |t: f64| fix_from(&START, t, 0.0, None);
        let estimate = tracker.update(&shallow(0.0), 0).unwrap();
        assert_eq!((estimate.depth_m, estimate.down_mps, estimate.vertical_accuracy_m), (None, None, None));

        for t in 1..=20 {
            tracker.update(&fix(t as f64, 0.0, 20.0), t * SECOND).unwrap();
        }
        let mut accuracy = 0.0;
        for t in 21..=50 {
            let estimate = tracker.update(&shallow(t as f64), t * SECOND).unwrap();
            assert!((offset(&estimate, &START).0 - t as f64).abs() < 0.1, "{estimate:?}");
            // Extrapolated, and less certain every time
            assert!(!estimate.depth_measured, "{estimate:?}");
            assert!((estimate.depth_m.unwrap() - 20.0).abs() < 1e-6, "{estimate:?}");
            assert!(estimate.vertical_accuracy_m.unwrap() > accuracy, "{estimate:?}");
            accuracy = estimate.vertical_accuracy_m.unwrap();
        }
        assert_eq!(tracker.update(&shallow(51.0), 51 * SECOND).unwrap().depth_m, None);
        // Unrelated to the old depth, so not a jump
        let estimate = tracker.update(&fix(52.0, 0.0, 300.0), 52 * SECOND).unwrap();
        assert_eq!(estimate.depth_m, Some(300.0));
    }

    /// The receiver hovers, then sinks at its maximum speed as soon as the depth is
    /// not measured any more: the worst case for an extrapolation.
    #[test]
    fn accuracy_of_an_extrapolated_depth_covers_the_maximum_speed() {
        let mut tracker = Tracker::new(TrackerConfig::new(2.0));
        for t in 0..30 {
            assert!(tracker.update(&fix(0.0, 0.0, 20.0), t * SECOND).unwrap().depth_measured);
        }
        for t in 1..=20 {
            let estimate = tracker.update(&fix_from(&START, 0.0, 0.0, None), (29 + t) * SECOND).unwrap();
            let error = (estimate.depth_m.unwrap() - 20.0 - 2.0 * t as f64).abs();
            assert!(!estimate.depth_measured);
            assert!(error <= estimate.vertical_accuracy_m.unwrap(), "{t}: {error} m off, {estimate:?}");
        }
        assert!(tracker.update(&fix(0.0, 0.0, 60.0), 50 * SECOND).unwrap().depth_measured);
    }

    #[test]
    fn extrapolated_depth_stays_below_the_surface() {
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        for t in 0..10 {
            tracker.update(&fix(0.0, 0.0, 10.0 - t as f64), t * SECOND).unwrap();
        }
        let estimate = tracker.update(&fix_from(&START, 0.0, 0.0, None), 20 * SECOND).unwrap();
        assert_eq!(estimate.depth_m, Some(0.0));
    }

    #[test]
    fn tracks_across_the_antimeridian() {
        let origin = GeodeticPosition { latitude: -17.0, longitude: 179.9999, depth: 0.0 };
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        let mut last = None;
        for t in 0..40 {
            last = Some(tracker.update(&fix_from(&origin, t as f64, 0.0, Some(20.0)), t * SECOND).unwrap());
        }
        let last = last.unwrap();
        assert!(last.longitude < -179.999, "{last:?}");
        let (east, north) = offset(&last, &origin);
        assert!((east - 39.0).abs() < 0.01 && north.abs() < 1e-5, "{east} {north}");
        assert!((last.east_mps - 1.0).abs() < 0.01, "{last:?}");
    }

    #[test]
    fn invalid_fixes_are_refused() {
        let good = fix(0.0, 0.0, 20.0);
        let bad = [
            ("latitude", PositionFix { latitude: 90.1, ..good.clone() }),
            ("longitude", PositionFix { longitude: f64::NAN, ..good.clone() }),
            ("horizontal_accuracy_m", PositionFix { horizontal_accuracy_m: f64::INFINITY, ..good.clone() }),
            ("depth_m", PositionFix { depth_m: Some(-1.0), ..good.clone() }),
            ("vertical_accuracy_m", PositionFix { vertical_accuracy_m: -1.0, ..good.clone() }),
        ];
        let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
        for (name, fix) in bad {
            match tracker.update(&fix, 0).unwrap_err() {
                PositioningError::PositionValidationError {
                    validation_issue: ValidationIssue::CoordinateInvalid { coordinate, .. },
                    ..
                } => assert_eq!(coordinate, name),
                other => panic!("{other:?}"),
            }
            assert!(tracker.track.is_none());
        }
        // Without a depth its accuracy is irrelevant
        let no_depth = PositionFix { depth_m: None, vertical_accuracy_m: f64::INFINITY, ..good };
        tracker.update(&no_depth, 0).unwrap();
    }

    proptest! {
        #[test]
        fn estimates_are_always_valid(
            lat in -90.0f64..=90.0, lon in -180.0f64..=180.0,
            steps in proptest::collection::vec(
                (
                    prop_oneof![-20.0f64..20.0, -1e6f64..1e6],
                    -20.0f64..20.0,
                    proptest::option::of(0.0f64..11_000.0),
                    prop_oneof![0.0f64..5.0, 0.0f64..1e4],
                    prop_oneof![0u64..100_000_000, any::<u64>()],
                ),
                1..40,
            ),
        ) {
            let origin = GeodeticPosition { latitude: lat, longitude: lon, depth: 0.0 };
            let mut tracker = Tracker::new(TrackerConfig::new(MAX_SPEED_MPS));
            for (east, north, depth, accuracy, time_us) in steps {
                let mut fix = fix_from(&origin, east, north, depth);
                fix.horizontal_accuracy_m = accuracy;
                fix.vertical_accuracy_m = accuracy;
                match tracker.update(&fix, time_us) {
                    Ok(e) => {
                        prop_assert!(e.latitude.abs() <= 90.0 && e.longitude.abs() <= 180.0, "{e:?}");
                        prop_assert!(e.east_mps.is_finite() && e.north_mps.is_finite(), "{e:?}");
                        prop_assert!(e.horizontal_accuracy_m > 0.0 && e.horizontal_accuracy_m.is_finite());
                        prop_assert!(e.depth_m.is_some() || depth.is_none(), "{e:?}");
                        if let (Some(d), Some(v), Some(a)) = (e.depth_m, e.down_mps, e.vertical_accuracy_m) {
                            prop_assert!(d >= 0.0 && d.is_finite() && v.is_finite(), "{e:?}");
                            prop_assert!(a > 0.0 && a.is_finite(), "{e:?}");
                        }
                    }
                    Err(error) => prop_assert!(is_jump(&error) || is_out_of_order(&error), "{error:?}"),
                }
            }
        }
    }
}
