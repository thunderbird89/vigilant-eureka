//! Position solver.
//!
//! Finds the receiver position that best explains the measured signal travel
//! times, together with a statement of how far it can be wrong. It works on the
//! ranges themselves, not on differences of squared ranges: differencing discards
//! the information that determines depth when the anchors are at similar depths,
//! which is the normal case for surface buoys.
//!
//! Steps:
//!
//! 1. Generalised least squares (damped Newton), started from every side of
//!    the anchor layout. Anchors in a plane fit two mirrored positions and anchors
//!    on a line fit a whole circle, so all minima are needed, not just one.
//! 2. Positions above the water surface are discarded.
//! 3. A chi-squared test compares the residuals with the expected errors. If it
//!    fails, a single faulty anchor is excluded, but only if it can be identified
//!    without doubt and enough others remain to confirm it.
//! 4. The uncertainty covers every position that fits the data. It comes from the
//!    likelihood profile, because the usual linear estimate is meaningless when the
//!    receiver is near the plane of the anchors.
//! 5. A moderate fault can pass the test and still move the position by much more
//!    than the stated accuracy. So the position is computed again without each
//!    anchor in turn: if that anchor is the faulty one, this is where the receiver
//!    is. The fix states how far away that can be.
//!
//! The result is an error if the horizontal position is not known well enough,
//! and has no depth if only the depth is not.

use nalgebra::{DMatrix, DVector, Matrix2, Matrix3, Vector3};
use shared_positioning::geodesy::{
    down_from_depth, geodetic_to_local, local_to_geodetic, MEAN_EARTH_RADIUS_M,
};
use shared_positioning::{GeodeticPosition, GeometryIssue, PositioningError, TimingIssue};

/// Fewest distinct anchors that give a position.
pub const MIN_ANCHORS: usize = 3;
/// Name under which the depth sensor is reported in errors.
pub const DEPTH_SENSOR: &str = "depth sensor";

/// 95 % point of chi-squared with one degree of freedom, for the depth interval.
const CHI2_95_1DOF: f64 = 3.841;
/// 99 % point of chi-squared with three degrees of freedom. Another minimum this
/// close to the best one cannot be ruled out.
const CHI2_99_3DOF: f64 = 11.345;
/// 95 % point of chi-squared with two degrees of freedom, for the horizontal position.
const CHI2_95_2DOF: f64 = 5.991;
/// 99 % point of chi-squared with one degree of freedom. If the fit improves by
/// more than this without a measurement, that measurement is suspected.
const CHI2_99_1DOF: f64 = 6.635;
/// Fewest anchors that must remain after the exclusion of a faulty one. With less
/// than two redundant ranges, a second fault can make a healthy anchor look faulty.
const MIN_ANCHORS_AFTER_EXCLUSION: usize = MIN_ANCHORS + 2;
/// Radius of a 95 % circle in standard deviations of a circular 2D error.
pub const RADIUS_95: f64 = 2.4477;
/// Smallest extent of the anchor layout that is worth solving.
const MIN_EXTENT_M: f64 = 1.0;
/// Second-largest over largest extent below which a layout counts as a line.
const COLLINEAR_RATIO: f64 = 0.05;

/// Expected errors and acceptance limits. Every `sigma` is one standard deviation.
#[derive(Debug, Clone, PartialEq)]
pub struct SolverConfig {
    /// Mean sound speed between the anchors and the receiver
    pub sound_speed_mps: f64,
    /// Uncertainty of the sound speed. It affects all ranges in proportion.
    pub sound_speed_sigma_mps: f64,
    /// Offset between the receiver clock and the beacon clocks. It affects all
    /// ranges equally. A large value lets the solver estimate the offset, which
    /// takes one more anchor.
    pub clock_sigma_s: f64,
    /// Error of the anchor positions as seen in the range
    pub anchor_sigma_m: f64,
    /// Highest speed of the receiver. It may have moved this fast since the oldest
    /// signal arrived, which is added to the stated accuracy.
    pub max_receiver_speed_mps: f64,
    /// Longest plausible range
    pub max_range_m: f64,
    /// Refuse a position that is less certain than this (95 %)
    pub max_horizontal_accuracy_m: f64,
    /// Withhold a depth that is less certain than this (95 %)
    pub max_vertical_accuracy_m: f64,
}

impl Default for SolverConfig {
    fn default() -> Self {
        Self {
            sound_speed_mps: 1500.0,
            // Seawater ranges from 1450 to 1550 m/s, so an assumed value is rough.
            // Over a flat layout a wrong sound speed goes unnoticed, because it
            // looks exactly like a different depth.
            sound_speed_sigma_mps: 20.0,
            clock_sigma_s: 0.001,
            anchor_sigma_m: 1.0,
            max_receiver_speed_mps: 1.0,
            max_range_m: 10_000.0,
            max_horizontal_accuracy_m: 10.0,
            max_vertical_accuracy_m: 10.0,
        }
    }
}

impl SolverConfig {
    /// Configuration for a sound speed that was measured on site.
    pub fn with_measured_sound_speed(sound_speed_mps: f64) -> Self {
        Self { sound_speed_mps, sound_speed_sigma_mps: 2.0, ..Self::default() }
    }

    fn validate(&self) -> Result<(), PositioningError> {
        // (name, value, min, max). Fresh cold water is 1400 m/s, warm brine 1600 m/s.
        let checks = [
            ("sound_speed_mps", self.sound_speed_mps, 1400.0, 1600.0),
            ("sound_speed_sigma_mps", self.sound_speed_sigma_mps, 0.0, 100.0),
            ("clock_sigma_s", self.clock_sigma_s, 0.0, 3600.0),
            ("anchor_sigma_m", self.anchor_sigma_m, 0.001, 1000.0),
            ("max_receiver_speed_mps", self.max_receiver_speed_mps, 0.0, 100.0),
            ("max_range_m", self.max_range_m, 1.0, 100_000.0),
            ("max_horizontal_accuracy_m", self.max_horizontal_accuracy_m, 0.001, 10_000.0),
            ("max_vertical_accuracy_m", self.max_vertical_accuracy_m, 0.001, 10_000.0),
        ];
        for (name, value, min, max) in checks {
            check_range(name, value, min, max)?;
        }
        Ok(())
    }
}

/// One anchor heard by the receiver.
#[derive(Debug, Clone, PartialEq)]
pub struct Observation {
    /// Identity of the anchor. Of several observations with the same ID only the
    /// most recent one is used.
    pub id: String,
    pub position: GeodeticPosition,
    /// Arrival time minus transmission time
    pub travel_time_s: f64,
    /// Random error of the travel time, including timestamp rounding
    pub timing_sigma_s: f64,
    /// Time since the signal arrived
    pub age_s: f64,
}

/// Depth from the pressure sensor of the receiver.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DepthReading {
    pub depth_m: f64,
    pub sigma_m: f64,
}

/// A position the receiver can rely on, within the stated accuracy.
#[derive(Debug, Clone, PartialEq)]
pub struct PositionFix {
    pub latitude: f64,
    pub longitude: f64,
    /// `None` if the measurements do not determine the depth well enough
    pub depth_m: Option<f64>,
    /// East and north of the first anchor
    pub east_m: f64,
    pub north_m: f64,
    /// Radius that contains the true horizontal position with 95 % probability,
    /// provided that no anchor is faulty beyond the configured errors
    pub horizontal_accuracy_m: f64,
    /// Half-width of the 95 % depth interval, also if `depth_m` is `None`. Assumes that
    /// the depth sensor works; a warning says if the ranges cannot confirm it.
    pub vertical_accuracy_m: f64,
    /// The same two if any one of the anchors is faulty by any amount. Infinite if
    /// the others do not give a position. `warnings` mentions them only if they exceed
    /// the acceptance limits, so show them with every fix.
    pub single_fault_horizontal_m: f64,
    pub single_fault_vertical_m: f64,
    /// Condition number of the least-squares problem; large means weak geometry
    pub condition_number: f64,
    /// Horizontal and vertical dilution of precision; infinite if undefined
    pub hdop: f64,
    pub vdop: f64,
    /// Weighted sum of squared residuals
    pub chi_squared: f64,
    /// Number of measurements beyond the minimum. It does not tell whether a fault
    /// would be noticed; see `single_fault_horizontal_m` for that.
    pub redundancy: usize,
    /// Anchors in the solution with their range residuals (computed - measured)
    pub residuals_m: Vec<(String, f64)>,
    /// Anchors left out as faulty
    pub excluded_anchors: Vec<String>,
    pub warnings: Vec<String>,
}

pub(crate) fn check_range(name: &str, value: f64, min: f64, max: f64) -> Result<(), PositioningError> {
    // Written so that NaN fails the check
    if value >= min && value <= max {
        return Ok(());
    }
    Err(PositioningError::ConfigurationError {
        parameter: name.to_string(),
        current_value: value.to_string(),
        expected_range: format!("{min} to {max}"),
        impact: shared_positioning::error_handling::ConfigurationImpact::Critical,
    })
}

/// Compute the receiver position.
pub fn solve(
    observations: &[Observation],
    depth: Option<DepthReading>,
    config: &SolverConfig,
) -> Result<PositionFix, PositioningError> {
    config.validate()?;
    if let Some(reading) = depth {
        check_range("depth_m", reading.depth_m, 0.0, 11_000.0)?;
        check_range("depth_sigma_m", reading.sigma_m, 0.001, 1000.0)?;
    }
    let anchors = usable_anchors(observations, config)?;
    let reference = anchors[0].position;
    let positions: Vec<Vector3<f64>> =
        anchors.iter().map(|a| geodetic_to_local(&a.position, &reference)).collect();
    let mut used = anchors;
    let mut used_positions = positions;
    let mut problem = Problem::new(&used, &used_positions, depth, config)?;
    let mut minima = problem.minima()?;
    let mut excluded = Vec::new();
    if !problem.is_consistent(&minima) {
        let faulty = isolate_fault(&used, &used_positions, depth, config, minima[0].cost, &problem)?;
        excluded.push(used[faulty].id.clone());
        (used, used_positions) = without(&used, &used_positions, faulty);
        problem = Problem::new(&used, &used_positions, depth, config)?;
        minima = problem.minima()?;
    }
    let estimate = problem.estimate(&minima)?;
    problem.check_accuracy(&estimate, config)?;
    let separation = separate(&used, &used_positions, depth, config, &estimate)?;
    problem.report(estimate, separation, &reference, excluded, config)
}

/// How far the position can be off if one measurement is wrong.
struct Separation {
    single_fault_horizontal_m: f64,
    single_fault_vertical_m: f64,
    /// The largest of these over the measurements that the others contradict
    suspected_horizontal_m: f64,
    suspected_vertical_m: f64,
    suspects: Vec<String>,
    /// There is a depth reading and the ranges alone do not confirm it
    depth_unchecked: bool,
}

/// Compare the estimate with those without each measurement in turn.
///
/// Fails if a measurement is suspect and its error could matter.
fn separate(
    anchors: &[&Observation],
    positions: &[Vector3<f64>],
    depth: Option<DepthReading>,
    config: &SolverConfig,
    estimate: &Estimate,
) -> Result<Separation, PositioningError> {
    // Horizontal and vertical bound, and the cost of the best fit
    let bound = |problem: Result<Problem, PositioningError>| -> Option<(f64, f64, f64)> {
        let problem = problem.ok()?;
        let minima = problem.minima().ok()?;
        let other = problem.estimate(&minima).ok()?;
        let offset = other.state - estimate.state;
        Some((
            offset.xy().norm() + other.horizontal_accuracy_m,
            offset.z.abs() + other.vertical_accuracy_m,
            minima[0].cost,
        ))
    };
    let mut separation = Separation {
        single_fault_horizontal_m: 0.0,
        single_fault_vertical_m: 0.0,
        suspected_horizontal_m: 0.0,
        suspected_vertical_m: 0.0,
        suspects: Vec::new(),
        depth_unchecked: false,
    };
    let mut largest_improvement: f64 = 0.0;
    let mut suspect = |id: &str, (horizontal, vertical, cost): (f64, f64, f64), separation: &mut Separation| {
        let improvement = estimate.best.cost - cost;
        if improvement > CHI2_99_1DOF {
            separation.suspects.push(id.to_string());
            largest_improvement = largest_improvement.max(improvement);
            separation.suspected_horizontal_m = separation.suspected_horizontal_m.max(horizontal);
            separation.suspected_vertical_m = separation.suspected_vertical_m.max(vertical);
        }
    };
    const UNKNOWN: (f64, f64, f64) = (f64::INFINITY, f64::INFINITY, 0.0);
    for index in 0..anchors.len() {
        let bounds = if anchors.len() > MIN_ANCHORS {
            let (kept, kept_positions) = without(anchors, positions, index);
            bound(Problem::new(&kept, &kept_positions, depth, config)).unwrap_or(UNKNOWN)
        } else {
            UNKNOWN
        };
        separation.single_fault_horizontal_m = separation.single_fault_horizontal_m.max(bounds.0);
        separation.single_fault_vertical_m = separation.single_fault_vertical_m.max(bounds.1);
        suspect(&anchors[index].id, bounds, &mut separation);
    }
    if depth.is_some() {
        let bounds = bound(Problem::new(anchors, positions, None, config)).unwrap_or(UNKNOWN);
        separation.depth_unchecked = bounds.1 > config.max_vertical_accuracy_m;
        suspect(DEPTH_SENSOR, bounds, &mut separation);
    }
    if separation.suspected_horizontal_m > config.max_horizontal_accuracy_m {
        return Err(PositioningError::InconsistentMeasurements {
            chi_squared: largest_improvement,
            limit: CHI2_99_1DOF,
            suspect_anchors: separation.suspects,
        });
    }
    Ok(separation)
}

/// Validate the observations and keep the most recent one per anchor.
fn usable_anchors<'a>(
    observations: &'a [Observation],
    config: &SolverConfig,
) -> Result<Vec<&'a Observation>, PositioningError> {
    let mut anchors: Vec<&Observation> = Vec::new();
    for observation in observations {
        let position = &observation.position;
        check_range("anchor latitude", position.latitude, -90.0, 90.0)?;
        check_range("anchor longitude", position.longitude, -180.0, 180.0)?;
        check_range("anchor depth", position.depth, 0.0, 11_000.0)?;
        check_range("timing_sigma_s", observation.timing_sigma_s, 0.0, 10.0)?;
        check_range("age_s", observation.age_s, 0.0, 3600.0)?;

        let travel = observation.travel_time_s;
        // A clock offset can make the travel time from a nearby anchor negative
        let earliest = -3.0 * (config.clock_sigma_s + observation.timing_sigma_s);
        let latest = config.max_range_m / config.sound_speed_mps;
        if !(travel >= earliest && travel <= latest) {
            return Err(PositioningError::TimingError {
                error_type: if travel > latest {
                    TimingIssue::PropagationDelayError
                } else {
                    TimingIssue::TimestampInvalid
                },
                time_offset_ms: (travel * 1000.0) as i64,
                affected_anchors: numeric_ids(&[observation]),
            });
        }
        match anchors.iter_mut().find(|a| a.id == observation.id) {
            Some(known) if observation.age_s < known.age_s => *known = observation,
            Some(_) => {}
            None => anchors.push(observation),
        }
    }
    if anchors.len() < MIN_ANCHORS {
        return Err(PositioningError::InsufficientAnchors {
            available: anchors.len() as u8,
            required: MIN_ANCHORS as u8,
            anchor_ids: numeric_ids(&anchors),
        });
    }
    Ok(anchors)
}

/// The error types carry 16-bit IDs; other IDs are left out.
fn numeric_ids(anchors: &[&Observation]) -> Vec<u16> {
    anchors.iter().filter_map(|a| a.id.parse().ok()).collect()
}

fn without<'a>(
    anchors: &[&'a Observation],
    positions: &[Vector3<f64>],
    index: usize,
) -> (Vec<&'a Observation>, Vec<Vector3<f64>>) {
    let (mut anchors, mut positions) = (anchors.to_vec(), positions.to_vec());
    anchors.remove(index);
    positions.remove(index);
    (anchors, positions)
}

/// Find the one anchor whose removal makes the rest consistent.
///
/// Fails unless exactly one measurement qualifies.
fn isolate_fault(
    anchors: &[&Observation],
    positions: &[Vector3<f64>],
    depth: Option<DepthReading>,
    config: &SolverConfig,
    chi_squared: f64,
    problem: &Problem,
) -> Result<usize, PositioningError> {
    let inconsistent = |suspect_anchors| PositioningError::InconsistentMeasurements {
        chi_squared,
        limit: problem.consistency_limit(),
        suspect_anchors,
    };
    if anchors.len() <= MIN_ANCHORS {
        return Err(inconsistent(Vec::new()));
    }
    let mut suspects = Vec::new();
    let mut faulty = None;
    for index in 0..anchors.len() {
        let (kept, kept_positions) = without(anchors, positions, index);
        let reduced = Problem::new(&kept, &kept_positions, depth, config)?;
        if reduced.minima().is_ok_and(|minima| reduced.is_consistent(&minima)) {
            suspects.push(anchors[index].id.clone());
            faulty = Some(index);
        }
    }
    if depth.is_some() {
        let reduced = Problem::new(anchors, positions, None, config)?;
        if reduced.minima().is_ok_and(|minima| reduced.is_consistent(&minima)) {
            suspects.push(DEPTH_SENSOR.to_string());
            faulty = None;
        }
    }
    match (faulty, suspects.len()) {
        (Some(index), 1) if anchors.len() > MIN_ANCHORS_AFTER_EXCLUSION => Ok(index),
        _ => Err(inconsistent(suspects)),
    }
}

/// A local minimum of the cost function. `state` is (east, north, depth).
#[derive(Debug, Clone, Copy)]
struct Minimum {
    state: Vector3<f64>,
    cost: f64,
    /// Best point on the surface, but deeper is better on either side of it. Over a
    /// nearly straight line of buoys it leads to positions on the other side.
    saddle: bool,
}

/// Which directions a minimisation may move in.
#[derive(Debug, Clone, Copy)]
enum Free {
    All,
    /// Horizontally, at constant depth
    Horizontal,
    /// Along one horizontal line
    Along(Vector3<f64>),
}

impl Free {
    fn projector(self) -> Matrix3<f64> {
        match self {
            Free::All => Matrix3::identity(),
            Free::Horizontal => Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, 0.0)),
            Free::Along(direction) => direction * direction.transpose(),
        }
    }
}

/// Best position and everything else that fits.
struct Estimate {
    best: Minimum,
    /// `best`, moved to the middle of the depth interval
    state: Vector3<f64>,
    plausible: Vec<Minimum>,
    shallowest: f64,
    deepest: f64,
    horizontal_accuracy_m: f64,
    vertical_accuracy_m: f64,
}

/// The least-squares problem: anchors, measurements and their error model.
struct Problem {
    ids: Vec<String>,
    anchors: Vec<Vector3<f64>>,
    /// Measured ranges, followed by the measured depth if there is one
    measured: DVector<f64>,
    depth: Option<DepthReading>,
    /// Inverse of the Cholesky factor of the measurement covariance
    whitening: DMatrix<f64>,
    /// How far the receiver may have moved since the oldest signal arrived
    motion_m: f64,
    /// Anchor extent (standard deviation) along the principal axes, descending
    extents: Vector3<f64>,
    centroid: Vector3<f64>,
    axes: [Vector3<f64>; 3],
}

impl Problem {
    fn new(
        observations: &[&Observation],
        positions: &[Vector3<f64>],
        depth: Option<DepthReading>,
        config: &SolverConfig,
    ) -> Result<Self, PositioningError> {
        let count = observations.len();
        let rows = count + usize::from(depth.is_some());
        let mut measured = DVector::zeros(rows);
        let mut covariance = DMatrix::zeros(rows, rows);
        let oldest = observations.iter().map(|a| a.age_s).fold(0.0, f64::max);
        let newest = observations.iter().map(|a| a.age_s).fold(oldest, f64::min);
        for (i, a) in observations.iter().enumerate() {
            measured[i] = config.sound_speed_mps * a.travel_time_s;
            covariance[(i, i)] = (config.sound_speed_mps * a.timing_sigma_s).powi(2)
                + config.anchor_sigma_m.powi(2)
                // Motion between the signals makes the ranges disagree. Motion since
                // the newest one does not; see `motion_m`.
                + (config.max_receiver_speed_mps / 2.0 * (a.age_s - newest)).powi(2);
            // Sound speed and clock errors are common to all ranges
            for (j, b) in observations.iter().enumerate() {
                covariance[(i, j)] += config.sound_speed_sigma_mps.powi(2) * a.travel_time_s * b.travel_time_s
                    + (config.sound_speed_mps * config.clock_sigma_s).powi(2);
            }
        }
        if let Some(reading) = depth {
            measured[count] = reading.depth_m;
            // The reading is current. The receiver may have moved up or down since the
            // newest signal arrived.
            covariance[(count, count)] =
                reading.sigma_m.powi(2) + (config.max_receiver_speed_mps * newest).powi(2);
        }
        let whitening = covariance
            .cholesky()
            .and_then(|factor| factor.l().try_inverse())
            .ok_or_else(|| failure("measurement covariance is not positive definite", count))?;

        let centroid = positions.iter().sum::<Vector3<f64>>() / count as f64;
        let scatter = positions
            .iter()
            .map(|p| (p - centroid) * (p - centroid).transpose())
            .sum::<Matrix3<f64>>()
            / count as f64;
        let eigen = scatter.symmetric_eigen();
        let mut order = [0, 1, 2];
        order.sort_by(|a, b| eigen.eigenvalues[*b].total_cmp(&eigen.eigenvalues[*a]));
        let extents = Vector3::from_fn(|i, _| eigen.eigenvalues[order[i]].max(0.0).sqrt());
        if extents[0] < MIN_EXTENT_M {
            return Err(PositioningError::DegenerateGeometry {
                condition_number: f64::INFINITY,
                volume: 0.0,
                geometry_type: GeometryIssue::InsufficientSpread { max_distance: extents[0] },
                anchor_positions: Vec::new(),
            });
        }
        Ok(Self {
            ids: observations.iter().map(|a| a.id.clone()).collect(),
            anchors: positions.to_vec(),
            measured,
            depth,
            whitening,
            motion_m: config.max_receiver_speed_mps * oldest,
            extents,
            centroid,
            axes: order.map(|i| eigen.eigenvectors.column(i).into_owned()),
        })
    }

    /// Measurements beyond the three unknowns.
    fn redundancy(&self) -> usize {
        self.measured.len() - 3
    }

    /// Largest chi-squared that is accepted. A good set exceeds it once in 1000.
    fn consistency_limit(&self) -> f64 {
        // Wilson-Hilferty approximation of the 99.9 % point. Without redundancy
        // the residuals should vanish; one degree of freedom allows for rounding.
        let dof = self.redundancy().max(1) as f64;
        let variance = 2.0 / (9.0 * dof);
        dof * (1.0 - variance + 3.0902 * variance.sqrt()).powi(3)
    }

    fn is_consistent(&self, minima: &[Minimum]) -> bool {
        minima[0].cost <= self.consistency_limit()
    }

    /// Computed minus measured values, and their derivatives.
    fn linearise(&self, state: &Vector3<f64>) -> (DVector<f64>, DMatrix<f64>) {
        let receiver = Vector3::new(state.x, state.y, down_from_depth(state.x, state.y, state.z));
        let mut residuals = -&self.measured;
        let mut jacobian = DMatrix::zeros(self.measured.len(), 3);
        for (i, anchor) in self.anchors.iter().enumerate() {
            let offset = receiver - anchor;
            let distance = offset.norm();
            residuals[i] += distance;
            // The direction is undefined at the anchor itself; any will do there
            let direction = if distance > 1e-9 { offset / distance } else { Vector3::z() };
            jacobian[(i, 0)] = direction.x + direction.z * state.x / MEAN_EARTH_RADIUS_M;
            jacobian[(i, 1)] = direction.y + direction.z * state.y / MEAN_EARTH_RADIUS_M;
            jacobian[(i, 2)] = direction.z;
        }
        if self.depth.is_some() {
            let row = self.anchors.len();
            residuals[row] += state.z;
            jacobian[(row, 2)] = 1.0;
        }
        (residuals, jacobian)
    }

    fn cost(&self, state: &Vector3<f64>) -> f64 {
        (&self.whitening * self.linearise(state).0).norm_squared()
    }

    /// Normal matrix and gradient of the whitened problem.
    fn normal_equations(&self, state: &Vector3<f64>) -> (Matrix3<f64>, Vector3<f64>) {
        let (residuals, jacobian) = self.linearise(state);
        let (residuals, jacobian) = (&self.whitening * residuals, &self.whitening * jacobian);
        let normal = jacobian.transpose() * &jacobian;
        let gradient = jacobian.transpose() * residuals;
        (Matrix3::from_fn(|i, j| normal[(i, j)]), Vector3::from_fn(|i, _| gradient[i]))
    }

    /// Second-order part of the Hessian, which the normal matrix leaves out. Where
    /// the ranges do not fit well, convergence would be very slow without it.
    fn curvature(&self, state: &Vector3<f64>) -> Matrix3<f64> {
        let (residuals, jacobian) = self.linearise(state);
        let weighted = self.whitening.transpose() * (&self.whitening * &residuals);
        (0..self.anchors.len())
            .map(|i| {
                let distance = (residuals[i] + self.measured[i]).max(1e-3);
                let direction = Vector3::from_fn(|j, _| jacobian[(i, j)]);
                (Matrix3::identity() - direction * direction.transpose()) * (weighted[i] / distance)
            })
            .sum()
    }

    /// Damped Newton (Levenberg-Marquardt) from `start` in the `free`
    /// directions. Returns `None` if it does not converge.
    fn minimise(&self, start: Vector3<f64>, free: Free) -> Option<Minimum> {
        let mut state = start;
        let mut cost = self.cost(&state);
        let mut damping = 1e-3;
        let projector = free.projector();
        for _ in 0..200 {
            let (normal, gradient) = self.normal_equations(&state);
            // Damping in proportion to the largest diagonal element keeps the step
            // finite in directions the measurements do not constrain
            let scale = normal.diagonal().max();
            let hessian = normal + self.curvature(&state) + Matrix3::identity() * damping * scale;
            let hessian = projector * hessian * projector + (Matrix3::identity() - projector) * scale;
            let gradient = projector * gradient;
            let Some(factor) = hessian.cholesky() else {
                // Not positive definite: no minimum in this direction yet
                damping *= 5.0;
                continue;
            };
            let step = factor.solve(&gradient);
            let candidate = state - step;
            let candidate_cost = self.cost(&candidate);
            if !candidate_cost.is_finite() {
                return None;
            }
            // 0.1 mm is far below any measurement error
            let settled = step.norm() < 1e-4;
            if candidate_cost <= cost {
                state = candidate;
                cost = candidate_cost;
                damping = (damping * 0.2).max(1e-12);
                if settled {
                    return Some(Minimum { state, cost, saddle: false });
                }
            } else {
                if settled {
                    return Some(Minimum { state, cost, saddle: false });
                }
                damping *= 5.0;
            }
        }
        None
    }

    /// Starting points around the layout.
    ///
    /// Differencing the squared ranges gives the coordinates along the axes in
    /// which the anchors are spread out, and the mean squared range gives the
    /// distance from their centroid. What is left of that distance lies along the
    /// remaining axes, in an unknown direction: try them all.
    fn starting_points(&self) -> Vec<Vector3<f64>> {
        let count = self.anchors.len() as f64;
        let squares: Vec<f64> = (0..self.anchors.len())
            .map(|i| (self.anchors[i] - self.centroid).norm_squared() - self.measured[i].powi(2))
            .collect();
        let mean = squares.iter().sum::<f64>() / count;
        let distance = (-mean).max(1.0).sqrt();
        let coordinate = |axis: usize| {
            let projection: f64 = self
                .anchors
                .iter()
                .zip(&squares)
                .map(|(anchor, square)| (anchor - self.centroid).dot(&self.axes[axis]) * (square - mean))
                .sum();
            let value = projection / (2.0 * count * self.extents[axis].powi(2).max(1e-6));
            value.clamp(-distance, distance)
        };
        let along = [0, 1, 2].map(coordinate);
        let [a, b, c] = self.axes;
        // At least 1 m off the plane: exactly in it the gradient does not point out
        let rest = |used: f64| (distance * distance - used).max(1.0).sqrt();

        let line = self.centroid + a * along[0];
        let plane = line + b * along[1];
        let off_line = rest(along[0].powi(2));
        let off_plane = rest(along[0].powi(2) + along[1].powi(2));
        let mut points = vec![plane + c * along[2], plane + c * off_plane, plane - c * off_plane];
        points.extend((0..8).map(|k| {
            let (sin, cos) = (k as f64 * std::f64::consts::FRAC_PI_4).sin_cos();
            line + (b * cos + c * sin) * off_line
        }));
        points
    }

    /// Mirror images of `state`: about the line of the anchors, horizontally and in
    /// depth. For a nearly straight layout they fit almost as well, but noise can
    /// hide them from `starting_points`.
    fn reflections(&self, state: &Vector3<f64>) -> [Vector3<f64>; 3] {
        let axis = Vector3::new(self.axes[0].x, self.axes[0].y, 0.0);
        let axis = axis.try_normalize(1e-9).unwrap_or_else(Vector3::x);
        let across = axis.cross(&Vector3::z());
        let offset = state - self.centroid;
        let mirrored = state - across * (2.0 * offset.dot(&across));
        let flip = |p: Vector3<f64>| Vector3::new(p.x, p.y, 2.0 * self.centroid.z - p.z);
        [mirrored, flip(*state), flip(mirrored)]
    }

    /// Points at the measured range of the nearest anchor, all around it. Close to
    /// an anchor the direction to it is the most uncertain part.
    fn ring(&self) -> Vec<Vector3<f64>> {
        let nearest = (0..self.anchors.len())
            .min_by(|a, b| self.measured[*a].total_cmp(&self.measured[*b]))
            .unwrap_or(0);
        let range = self.measured[nearest].max(1.0);
        let anchor = self.anchors[nearest];
        let depth = self.depth.map_or(anchor.z, |reading| reading.depth_m);
        let radius = (range * range - (depth - anchor.z).powi(2)).max(1.0).sqrt();
        (0..8)
            .map(|k| {
                let (sin, cos) = (k as f64 * std::f64::consts::FRAC_PI_4).sin_cos();
                Vector3::new(anchor.x + radius * cos, anchor.y + radius * sin, depth)
            })
            .collect()
    }

    /// Add the minima that `start` leads to, below the surface and on it.
    fn descend(&self, start: Vector3<f64>, minima: &mut Vec<Minimum>) {
        let mut add = |mut found: Minimum| {
            // The plane of surface buoys is a saddle: deeper and higher both fit
            // better. The curvature of the earth puts it up to 1 m below the surface.
            let deeper = found.state + Vector3::new(0.0, 0.0, 0.5);
            let is_saddle = || self.minimise(deeper, Free::Horizontal).is_some_and(|m| m.cost < found.cost);
            found.saddle = found.state.z < 1.0 && is_saddle();
            if minima.iter().all(|m| (m.state - found.state).norm() > 0.01) {
                minima.push(found);
            }
        };
        if let Some(found) = self.minimise(start, Free::All) {
            if found.state.z >= 0.0 {
                add(found);
            }
        }
        let surface = Vector3::new(start.x, start.y, 0.0);
        if let Some(found) = self.minimise(surface, Free::Horizontal) {
            add(found);
        }
    }

    /// All distinct minima at or below the surface, best first; never empty.
    fn minima(&self) -> Result<Vec<Minimum>, PositioningError> {
        let mut minima: Vec<Minimum> = Vec::new();
        for start in self.starting_points().into_iter().chain(self.ring()) {
            self.descend(start, &mut minima);
        }
        for found in minima.clone() {
            for start in self.reflections(&found.state) {
                self.descend(start, &mut minima);
            }
        }
        minima.sort_by(|a, b| a.cost.total_cmp(&b.cost));
        if minima.is_empty() {
            return Err(failure("least squares did not converge", self.anchors.len()));
        }
        Ok(minima)
    }

    /// Follow the best fit from `from` in steps along `direction`, moving in the
    /// `free` directions, to where the cost exceeds `acceptable`. Stops at the
    /// surface, and where there is no useful bound.
    fn limit(&self, from: &Minimum, direction: Vector3<f64>, free: Free, acceptable: f64) -> Option<Minimum> {
        // Largest distance along `direction` before the surface
        let room = |state: &Vector3<f64>| if direction.z < 0.0 { state.z.max(0.0) } else { f64::INFINITY };
        let mut inside = *from;
        let mut step: f64 = 0.05;
        let mut width;
        let mut outside = loop {
            width = step.min(room(&inside.state));
            let next = self.minimise(inside.state + direction * width, free)?;
            if next.cost > acceptable {
                break next;
            }
            inside = next;
            if room(&inside.state) <= 0.0 || step > 1e4 {
                return Some(inside);
            }
            step *= 1.5;
        };
        while width > 0.01 {
            width /= 2.0;
            let middle = self.minimise(inside.state + direction * width, free)?;
            if middle.cost > acceptable {
                outside = middle;
            } else {
                inside = middle;
            }
        }
        Some(outside)
    }

    /// Standard deviation at constant depth in the least certain horizontal
    /// direction, and that direction.
    fn weakest_horizontal(&self, state: &Vector3<f64>) -> (f64, Vector3<f64>) {
        let normal = self.normal_equations(state).0;
        let eigen = Matrix2::new(normal.m11, normal.m12, normal.m21, normal.m22).symmetric_eigen();
        let weakest = eigen.eigenvalues.imin();
        let axis = eigen.eigenvectors.column(weakest);
        (1.0 / eigen.eigenvalues[weakest].max(0.0).sqrt(), Vector3::new(axis[0], axis[1], 0.0))
    }

    /// The minima that cannot be ruled out. A saddle belongs to the region around
    /// other minima, so it only counts if it is inside the 95 % region.
    fn plausible(minima: &[Minimum]) -> Vec<Minimum> {
        let excess = |m: &Minimum| m.cost - minima[0].cost;
        let limit = |m: &Minimum| if m.saddle { CHI2_95_2DOF } else { CHI2_99_3DOF };
        minima.iter().copied().filter(|m| excess(m) <= limit(m)).collect()
    }

    /// Everything that fits, and the best position in it.
    fn estimate(&self, minima: &[Minimum]) -> Result<Estimate, PositioningError> {
        let not_converged = || failure("uncertainty estimate did not converge", self.anchors.len());
        let best = minima[0];
        let plausible = Self::plausible(minima);

        // The minima and the ends of their depth intervals
        let mut extremes = plausible.clone();
        for minimum in &plausible {
            let acceptable =
                if minimum.saddle { best.cost + CHI2_95_2DOF } else { minimum.cost + CHI2_95_1DOF };
            for direction in [-Vector3::z(), Vector3::z()] {
                let end = self.limit(minimum, direction, Free::Horizontal, acceptable);
                extremes.push(end.ok_or_else(not_converged)?);
            }
        }
        let shallowest = extremes.iter().map(|m| m.state.z).fold(f64::INFINITY, f64::min);
        let deepest = extremes.iter().map(|m| m.state.z).fold(0.0, f64::max);

        // Report the middle of the interval, so that the stated accuracy is the
        // largest error in either direction
        let middle = Vector3::new(best.state.x, best.state.y, (shallowest + deepest) / 2.0);
        let centre = self.minimise(middle, Free::Horizontal).ok_or_else(not_converged)?;
        let state = centre.state;

        // At this depth: the profile along the weakest direction, which is wider
        // than the linear estimate close to an anchor
        let (sigma, axis) = self.weakest_horizontal(&state);
        let across = Free::Along(Vector3::new(-axis.y, axis.x, 0.0));
        let mut at_depth = RADIUS_95 * sigma;
        for direction in [axis, -axis] {
            let end = self.limit(&centre, direction, across, centre.cost + CHI2_95_2DOF);
            at_depth = at_depth.max((end.ok_or_else(not_converged)?.state - state).norm());
        }
        // The unknown depth is not a random error: a receiver at the surface is
        // always at the end of the interval, and only the rest varies around it,
        // mostly along the weakest direction
        let spread = extremes
            .iter()
            .map(|m| (m.state - state).xy().norm() + CHI2_95_1DOF.sqrt() * self.weakest_horizontal(&m.state).0)
            .fold(at_depth, f64::max);

        // This is the depth where the signals arrived. The receiver may have moved
        // since, and then the depth sensor alone is the better source.
        let mut state = state;
        let mut vertical_accuracy_m = (deepest - shallowest) / 2.0 + self.motion_m;
        if let Some(reading) = self.depth {
            let sensor_accuracy_m = CHI2_95_1DOF.sqrt() * reading.sigma_m;
            if sensor_accuracy_m < vertical_accuracy_m {
                state.z = reading.depth_m;
                vertical_accuracy_m = sensor_accuracy_m;
            }
        }
        Ok(Estimate {
            best,
            state,
            plausible,
            shallowest,
            deepest,
            horizontal_accuracy_m: spread + self.motion_m,
            vertical_accuracy_m,
        })
    }

    fn condition_number(&self, state: &Vector3<f64>) -> f64 {
        let eigenvalues = self.normal_equations(state).0.symmetric_eigenvalues();
        if eigenvalues.min() > 0.0 {
            (eigenvalues.max() / eigenvalues.min()).sqrt()
        } else {
            f64::INFINITY
        }
    }

    /// Refuse an estimate that is too uncertain, and say why it is.
    fn check_accuracy(&self, estimate: &Estimate, config: &SolverConfig) -> Result<(), PositioningError> {
        let limit_m = config.max_horizontal_accuracy_m;
        // Written so that NaN is refused
        if estimate.horizontal_accuracy_m <= limit_m {
            return Ok(());
        }
        let condition_number = self.condition_number(&estimate.best.state);
        if self.extents[1] < COLLINEAR_RATIO * self.extents[0] {
            return Err(PositioningError::DegenerateGeometry {
                condition_number,
                volume: 0.0,
                geometry_type: GeometryIssue::Collinear,
                anchor_positions: Vec::new(),
            });
        }
        let horizontal_separation_m =
            estimate.plausible.iter().map(|m| (m.state - estimate.best.state).xy().norm()).fold(0.0, f64::max);
        if horizontal_separation_m > limit_m {
            return Err(PositioningError::AmbiguousPosition {
                horizontal_separation_m,
                details: "Another anchor or a depth reading is needed to tell them apart".to_string(),
            });
        }
        Err(PositioningError::AccuracyInsufficient {
            horizontal_accuracy_m: estimate.horizontal_accuracy_m,
            limit_m,
            condition_number,
        })
    }

    fn report(
        &self,
        estimate: Estimate,
        separation: Separation,
        reference: &GeodeticPosition,
        excluded_anchors: Vec<String>,
        config: &SolverConfig,
    ) -> Result<PositionFix, PositioningError> {
        let Estimate { best, state, shallowest, deepest, .. } = estimate;
        let horizontal_accuracy_m = estimate.horizontal_accuracy_m.max(separation.suspected_horizontal_m);
        let vertical_accuracy_m = estimate.vertical_accuracy_m.max(separation.suspected_vertical_m);
        let depth_known = vertical_accuracy_m <= config.max_vertical_accuracy_m;

        let mut warnings = Vec::new();
        if !excluded_anchors.is_empty() {
            warnings.push(format!("Ignored faulty anchor {}", excluded_anchors.join(", ")));
        }
        let (horizontal, vertical) = (separation.single_fault_horizontal_m, separation.single_fault_vertical_m);
        if horizontal.is_infinite() {
            warnings.push("Not cross-checked: a faulty anchor would go unnoticed".to_string());
        } else if horizontal > config.max_horizontal_accuracy_m {
            warnings.push(format!(
                "Weak cross-check: with one faulty anchor the position can be {horizontal:.0} m off"
            ));
        } else if depth_known && vertical > config.max_vertical_accuracy_m {
            warnings.push(format!("Weak cross-check: with one faulty anchor the depth can be {vertical:.0} m off"));
        }
        if depth_known && separation.depth_unchecked {
            warnings.push("Depth is from the sensor alone: a faulty sensor would go unnoticed".to_string());
        }
        let doubtful = horizontal_accuracy_m > estimate.horizontal_accuracy_m
            || vertical_accuracy_m > estimate.vertical_accuracy_m;
        if doubtful {
            warnings.push(format!(
                "Disagrees with the other measurements, accuracy reduced: {}",
                separation.suspects.join(", ")
            ));
        }
        if !depth_known && doubtful && estimate.vertical_accuracy_m <= config.max_vertical_accuracy_m {
            warnings.push("Depth is not determined because of the disagreement".to_string());
        } else if !depth_known {
            warnings.push(format!(
                "Depth is not determined (between {shallowest:.0} and {deepest:.0} m); use a depth sensor"
            ));
        } else if estimate.plausible.len() > 1 && vertical_accuracy_m > 1.0 {
            warnings.push(format!(
                "Depths from {shallowest:.1} to {deepest:.1} m fit the ranges; the middle is reported"
            ));
        }
        if horizontal_accuracy_m > config.max_horizontal_accuracy_m / 2.0 {
            warnings.push(format!("Reduced horizontal accuracy: {horizontal_accuracy_m:.1} m"));
        }

        let (hdop, vdop) = self.dilution(&best.state);
        let position =
            local_to_geodetic(&Vector3::new(state.x, state.y, down_from_depth(state.x, state.y, state.z)), reference);
        let residuals = self.linearise(&best.state).0;
        Ok(PositionFix {
            latitude: position.latitude,
            longitude: position.longitude,
            depth_m: depth_known.then_some(state.z),
            east_m: state.x,
            north_m: state.y,
            horizontal_accuracy_m,
            vertical_accuracy_m,
            single_fault_horizontal_m: horizontal,
            single_fault_vertical_m: vertical,
            condition_number: self.condition_number(&best.state),
            hdop,
            vdop,
            chi_squared: best.cost,
            redundancy: self.redundancy(),
            residuals_m: self.ids.iter().cloned().zip(residuals.iter().copied()).collect(),
            excluded_anchors,
            warnings,
        })
    }

    /// Dilution of precision of the anchor directions alone.
    fn dilution(&self, state: &Vector3<f64>) -> (f64, f64) {
        let jacobian = self.linearise(state).1;
        let ranges = jacobian.rows(0, self.anchors.len());
        let normal = ranges.transpose() * ranges;
        match Matrix3::from_fn(|i, j| normal[(i, j)]).try_inverse() {
            Some(inverse) if inverse.diagonal().min() >= 0.0 => {
                ((inverse.m11 + inverse.m22).sqrt(), inverse.m33.sqrt())
            }
            _ => (f64::INFINITY, f64::INFINITY),
        }
    }
}

fn failure(details: &str, anchors: usize) -> PositioningError {
    PositioningError::ComputationFailure {
        operation: "trilateration".to_string(),
        details: details.to_string(),
        input_data_summary: format!("{anchors} anchors"),
    }
}

#[cfg(test)]
#[path = "solver_tests.rs"]
mod tests;
