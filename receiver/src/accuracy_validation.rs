//! Checks the solver against simulated measurements with a known truth.
//!
//! Each trial draws every error the solver's configuration states: sound speed and
//! clock offset once per trial, anchor position and timing once per anchor. Some
//! configurations add a receiver that moves while its signals grow old, or one
//! anchor whose signal is late. The position is then compared with the truth.
//!
//! Every configuration has [`Limits`]. They follow from the requirements and from
//! the size of the simulated errors, not from what the solver happens to achieve:
//!
//! * **Integrity**: the stated 95 % accuracy holds, a faulty anchor does not
//!   mislead, and layouts that do not determine a position are refused.
//! * **Usefulness**: a position that the measurements determine is given, and its
//!   stated accuracy is not much worse than its actual error. Without this, a
//!   solver that refuses everything or is never sure would pass.
//! * **Requirement 1.3**: the error is at most 2 m. It is demanded where the
//!   instruments allow it, and only reported elsewhere.

use crate::solver::{solve, DepthReading, Observation, PositionFix, SolverConfig};
use nalgebra::Vector3;
use shared_positioning::geodesy::{down_from_depth, geodetic_to_local, local_to_geodetic, slant_range_m};
use shared_positioning::GeodeticPosition;
use std::sync::atomic::{AtomicUsize, Ordering};

/// Upper end of the 1-2 m that requirement 1.3 demands.
const REQUIRED_ACCURACY_M: f64 = 2.0;
/// Share of errors that must be within the stated accuracy, and share of trials
/// that must meet the requirement.
const CONFIDENCE: f64 = 0.95;
/// Largest share of trials without a position, or without a depth, where the
/// measurements determine it. It is what the 95 % of requirement 1.3 leaves. The
/// solver's own tests raise a false alarm in about 1 % of the trials per measurement.
const MAX_UNAVAILABLE: f64 = 1.0 - CONFIDENCE;
/// Largest ratio of the median stated accuracy to the 95 % point of the errors.
/// Honest reasons to state too much are the radius of a circle around a long
/// ellipse of errors (up to 2.45 / 1.96 = 1.25) and allowing for the depth on top
/// (up to 1.41), together 1.8.
const MAX_OVERSTATEMENT: f64 = 2.0;
/// The same if the signals differ in age. The solver allows for motion since the
/// oldest one, but the error is that of their mean age, about half of it.
const MAX_OVERSTATEMENT_MIXED_AGES: f64 = 2.0 * MAX_OVERSTATEMENT;
/// Age of the oldest signals of a moving receiver. At 1 m/s this is 5 m, so that
/// the position is still within the 10 m the solver may give.
const OLDEST_SIGNAL_S: f64 = 5.0;
/// Error of a pressure sensor, one standard deviation.
const DEPTH_SENSOR_SIGMA_M: f64 = 0.3;
/// Arrival time of the simulated signals (Unix microseconds).
const ARRIVAL_US: f64 = 1_723_111_200_000_000.0;

/// Deterministic random numbers.
struct Noise {
    state: u64,
}

impl Noise {
    /// SplitMix64 (Steele, Lea and Flood 2014).
    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in [0, 1).
    fn uniform(&mut self) -> f64 {
        // The upper 53 bits are what an f64 can hold
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Normally distributed around 0 (Box-Muller).
    fn gaussian(&mut self, sigma: f64) -> f64 {
        let radius = (-2.0 * (1.0 - self.uniform()).ln()).sqrt();
        sigma * radius * (std::f64::consts::TAU * self.uniform()).cos()
    }
}

/// What happens beyond the random errors.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Disturbance {
    None,
    /// The receiver moves at its highest speed. The signals are up to
    /// [`OLDEST_SIGNAL_S`] old, or all of them exactly that.
    Motion { same_age: bool },
    /// The signal of one anchor is this late, for example because it was reflected
    LateAnchor { delay_s: f64 },
}

/// Delay that no other error can explain: 150 m, a hundred standard deviations.
const GROSS_DELAY_S: f64 = 0.1;

/// Anchors and receiver.
#[derive(Debug, Clone)]
struct Scenario {
    name: String,
    anchors: Vec<GeodeticPosition>,
    receiver: GeodeticPosition,
    /// The layout does not determine a position, so every trial must be refused
    degenerate: bool,
    /// The ranges alone determine the depth to less than the 10 m the solver may
    /// give. Surface buoys far away do not: a range of 500 m hardly depends on depth.
    determines_depth: bool,
    disturbance: Disturbance,
}

impl Scenario {
    /// Positions are (east, north, depth) in metres.
    fn new(name: &str, anchors: &[(f64, f64, f64)], receiver: (f64, f64, f64)) -> Self {
        let reference = GeodeticPosition { latitude: 32.12345, longitude: 45.47675, depth: 0.0 };
        let at = |&(east, north, depth): &(f64, f64, f64)| {
            let down = down_from_depth(east, north, depth);
            let position = local_to_geodetic(&Vector3::new(east, north, down), &reference);
            // down_from_depth is approximate; keep the depth exact
            GeodeticPosition { depth, ..position }
        };
        Self {
            name: name.to_string(),
            anchors: anchors.iter().map(at).collect(),
            receiver: at(&receiver),
            degenerate: false,
            determines_depth: true,
            disturbance: Disturbance::None,
        }
    }

    fn all() -> Vec<Self> {
        vec![
            Self::new(
                "Buoys, 100 m square",
                &[(0., 0., 0.), (100., 0., 0.), (100., 100., 0.), (0., 100., 0.)],
                (40., 30., 50.),
            ),
            Self {
                determines_depth: false,
                ..Self::new(
                    "Buoys, 1 km square",
                    &[(0., 0., 0.), (1000., 0., 0.), (1000., 1000., 0.), (0., 1000., 0.)],
                    (400., 300., 50.),
                )
            },
            Self::new(
                "3D array, 100 m",
                &[(0., 0., 5.), (100., 0., 80.), (100., 100., 5.), (0., 100., 80.), (50., 50., 100.)],
                (40., 30., 50.),
            ),
            Self::new(
                "3D array, 1 km",
                &[(0., 0., 5.), (1000., 0., 200.), (1000., 1000., 5.), (0., 1000., 200.), (500., 500., 300.)],
                (400., 300., 50.),
            ),
            Self {
                determines_depth: false,
                ..Self::new(
                    "Three buoys, 1 km",
                    &[(0., 0., 0.), (1000., 0., 0.), (500., 900., 0.)],
                    (450., 350., 50.),
                )
            },
            Self {
                degenerate: true,
                ..Self::new(
                    "Anchors in a line",
                    &[(0., 0., 10.), (300., 0., 10.), (600., 0., 10.), (900., 0., 10.)],
                    (400., 100., 50.),
                )
            },
        ]
    }

    /// The smallest layout from which the solver may exclude an anchor.
    fn six_anchors() -> Self {
        Self::new(
            "Six anchors, 1 km",
            &[
                (0., 0., 5.),
                (1000., 0., 200.),
                (1000., 1000., 5.),
                (0., 1000., 200.),
                (500., 500., 300.),
                (500., -200., 5.),
            ],
            (400., 300., 50.),
        )
    }

    fn with(&self, disturbance: Disturbance) -> Self {
        let what = match disturbance {
            Disturbance::None => String::new(),
            Disturbance::Motion { same_age: true } => format!(", moving, all signals {OLDEST_SIGNAL_S} s old"),
            Disturbance::Motion { same_age: false } => format!(", moving, signals up to {OLDEST_SIGNAL_S} s old"),
            Disturbance::LateAnchor { delay_s } => format!(", one anchor {:.0} ms late", delay_s * 1e3),
        };
        Self { name: self.name.clone() + &what, disturbance, ..self.clone() }
    }
}

/// Instruments and their errors.
#[derive(Debug, Clone)]
struct Setup {
    name: &'static str,
    /// Step of the transmission time in the message
    timestamp_step_us: f64,
    depth_sensor: bool,
    /// Accurate enough for requirement 1.3 in every layout that determines a position
    precise: bool,
    /// What the receiver assumes, and the size of the simulated errors
    config: SolverConfig,
}

impl Setup {
    fn all() -> Vec<Self> {
        let measured = SolverConfig::with_measured_sound_speed(1500.0);
        // Synchronised to 0.1 ms, with surveyed anchors
        let precise = SolverConfig { clock_sigma_s: 1e-4, anchor_sigma_m: 0.3, ..measured.clone() };
        let setup = |name, timestamp_step_us, depth_sensor, config: &SolverConfig| Self {
            name,
            timestamp_step_us,
            depth_sensor,
            precise: *config == precise,
            config: config.clone(),
        };
        vec![
            setup("us time, precise", 1.0, false, &precise),
            setup("us time, precise, depth sensor", 1.0, true, &precise),
            setup("us time", 1.0, false, &measured),
            setup("us time, depth sensor", 1.0, true, &measured),
            setup("1 ms time, depth sensor", 1000.0, true, &measured),
            setup("us time, assumed sound speed, depth sensor", 1.0, true, &SolverConfig::default()),
        ]
    }

    /// Signals as the receiver would measure them, with random errors. `trial`
    /// selects the faulty anchor, if there is one.
    fn measure(
        &self,
        scenario: &Scenario,
        trial: usize,
        noise: &mut Noise,
    ) -> (Vec<Observation>, Option<DepthReading>) {
        /// Detection of the signal, one standard deviation
        const DETECTION_SIGMA_US: f64 = 50.0;
        let config = &self.config;
        let sound_speed = config.sound_speed_mps + noise.gaussian(config.sound_speed_sigma_mps);
        let clock_offset_us = noise.gaussian(config.clock_sigma_s) * 1e6;
        let velocity = match scenario.disturbance {
            // In any direction, also up and down
            Disturbance::Motion { .. } => {
                Vector3::from_fn(|_, _| noise.gaussian(1.0)).normalize() * config.max_receiver_speed_mps
            }
            _ => Vector3::zeros(),
        };
        let observations = scenario
            .anchors
            .iter()
            .enumerate()
            .map(|(index, stated)| {
                // The anchor is not exactly where its message says
                let mut local = geodetic_to_local(stated, stated);
                local += Vector3::from_fn(|_, _| noise.gaussian(config.anchor_sigma_m));
                let actual = local_to_geodetic(&local, stated);
                let age_s = match scenario.disturbance {
                    Disturbance::Motion { same_age: true } => OLDEST_SIGNAL_S,
                    Disturbance::Motion { same_age: false } => OLDEST_SIGNAL_S * noise.uniform(),
                    _ => 0.0,
                };
                // Where the receiver was when the signal arrived
                let receiver = geodetic_to_local(&scenario.receiver, &scenario.receiver) - velocity * age_s;
                let receiver = local_to_geodetic(&receiver, &scenario.receiver);
                let delay_s = match scenario.disturbance {
                    Disturbance::LateAnchor { delay_s } if index == trial % scenario.anchors.len() => delay_s,
                    _ => 0.0,
                };
                let travel_us = (slant_range_m(&actual, &receiver) / sound_speed + delay_s) * 1e6;

                // The clock shows any time within a second, to vary the rounding
                let arrival_us = ARRIVAL_US - 1e6 * noise.uniform();
                let sent_us = arrival_us - travel_us;
                let received_us =
                    (arrival_us + clock_offset_us + noise.gaussian(DETECTION_SIGMA_US)).floor();
                // Messages truncate the time, so on average half a step is lost
                let step = self.timestamp_step_us;
                let stated_us = (sent_us / step).floor() * step + step / 2.0;
                Observation {
                    id: (index + 1).to_string(),
                    position: *stated,
                    travel_time_s: (received_us - stated_us) / 1e6,
                    // A value rounded to a step has a standard deviation of step / sqrt(12)
                    timing_sigma_s: DETECTION_SIGMA_US.hypot(step / 12f64.sqrt()) / 1e6,
                    age_s,
                }
            })
            .collect();
        let depth = self.depth_sensor.then(|| DepthReading {
            depth_m: (scenario.receiver.depth + noise.gaussian(DEPTH_SENSOR_SIGMA_M)).max(0.0),
            sigma_m: DEPTH_SENSOR_SIGMA_M,
        });
        (observations, depth)
    }
}

/// What one configuration must achieve.
#[derive(Debug, Clone, PartialEq)]
pub struct Limits {
    /// The layout does not determine a position, so every trial must be refused.
    /// The other limits do not apply then.
    pub must_refuse: bool,
    /// Largest share of refused trials
    pub max_refused: f64,
    /// Largest share of positions without a depth
    pub max_without_depth: f64,
    /// Whether requirement 1.3 must be met
    pub meets_requirement: bool,
    /// Largest ratio of stated accuracy to actual error. `None` if one anchor is
    /// faulty: the solver should then state more than usual.
    pub max_overstatement: Option<f64>,
}

impl Limits {
    fn new(scenario: &Scenario, setup: &Setup) -> Self {
        // The 5 m of motion and the 3 to 5 m from anchors that are 1 m off are together
        // about the 10 m at which the solver withholds a depth from ranges
        let is_moving = matches!(scenario.disturbance, Disturbance::Motion { .. });
        let with_depth = setup.depth_sensor || (scenario.determines_depth && (setup.precise || !is_moving));
        // Requirement 1.3 follows from the Cramer-Rao bound, the smallest error any
        // solver can have. With the precise instruments, 95 % of the horizontal
        // errors are within 0.5 to 0.7 m wherever the depth is known, and 95 % of
        // the depth errors within 0.4 to 0.9 m. With anchors that are 1 m off, the
        // horizontal bound is 1.6 to 2.4 m, so the best solver may miss the 2 m.
        let accurate = setup.precise && with_depth && !scenario.degenerate;
        // Motion alone exceeds 2 m
        let (max_refused, meets_requirement, max_overstatement) = match scenario.disturbance {
            Disturbance::None => (MAX_UNAVAILABLE, accurate, Some(MAX_OVERSTATEMENT)),
            Disturbance::Motion { same_age: true } => (MAX_UNAVAILABLE, false, Some(MAX_OVERSTATEMENT)),
            Disturbance::Motion { same_age: false } => {
                (MAX_UNAVAILABLE, false, Some(MAX_OVERSTATEMENT_MIXED_AGES))
            }
            // An obvious fault among six anchors leaves five that confirm each
            // other, so the solver must carry on without it (requirement 4.3)
            Disturbance::LateAnchor { delay_s } if delay_s >= GROSS_DELAY_S && scenario.anchors.len() >= 6 => {
                (MAX_UNAVAILABLE, accurate, None)
            }
            // Otherwise a refusal is a good answer to a faulty anchor
            Disturbance::LateAnchor { .. } => (1.0, false, None),
        };
        let is_faulty = matches!(scenario.disturbance, Disturbance::LateAnchor { .. });
        Self {
            must_refuse: scenario.degenerate,
            max_refused,
            max_without_depth: if with_depth && !is_faulty { MAX_UNAVAILABLE } else { 1.0 },
            meets_requirement,
            max_overstatement,
        }
    }
}

/// Every scenario with the instruments it is tried with.
fn configurations() -> Vec<(Scenario, Setup)> {
    let (layouts, setups) = (Scenario::all(), Setup::all());
    let layout = |name: &'static str| layouts.iter().filter(move |l| l.name == name).cloned();
    let mut all: Vec<(Scenario, Setup)> = Vec::new();
    let mut add = |scenario: &Scenario, setups: &[Setup]| {
        all.extend(setups.iter().map(|setup| (scenario.clone(), setup.clone())));
    };
    for scenario in &layouts {
        add(scenario, &setups);
    }
    // With and without precise instruments, and with and without a depth sensor
    let selected = &setups[..4];
    // Without a depth sensor, precise instruments add nothing to the faulty cases
    let selected_for_faults = &setups[1..4];
    for scenario in layout("Buoys, 100 m square").chain(layout("3D array, 1 km")) {
        for same_age in [true, false] {
            add(&scenario.with(Disturbance::Motion { same_age }), selected);
        }
    }
    // 3 m: hardly larger than the random errors. 15 m: larger than the stated
    // accuracy, but not always noticed.
    for delay_s in [0.002, 0.01, GROSS_DELAY_S] {
        let few = layout("Three buoys, 1 km").chain(layout("Buoys, 1 km square")).chain(layout("3D array, 100 m"));
        for scenario in few.chain([Scenario::six_anchors()]) {
            add(&scenario.with(Disturbance::LateAnchor { delay_s }), selected_for_faults);
        }
    }
    all
}

/// Distribution of the errors of one configuration in metres.
#[derive(Debug, Clone, PartialEq)]
pub struct ErrorSummary {
    pub count: usize,
    pub mean_m: f64,
    pub p50_m: f64,
    pub p95_m: f64,
    /// Median of the accuracies stated with the positions
    pub stated_m: f64,
    /// Share of errors within the 95 % accuracy stated with each position
    pub coverage: f64,
}

impl ErrorSummary {
    /// `errors` are pairs of actual error and stated accuracy. `None` if empty.
    fn new(mut errors: Vec<(f64, f64)>) -> Option<Self> {
        if errors.is_empty() {
            return None;
        }
        let count = errors.len();
        errors.sort_by(|a, b| a.1.total_cmp(&b.1));
        let stated_m = errors[(count - 1) / 2].1;
        errors.sort_by(|a, b| a.0.total_cmp(&b.0));
        // The smallest error that at least this share of errors does not exceed
        let percentile = |share: f64| errors[(share * count as f64).ceil() as usize - 1].0;
        Some(Self {
            count,
            mean_m: errors.iter().map(|e| e.0).sum::<f64>() / count as f64,
            p50_m: percentile(0.5),
            p95_m: percentile(CONFIDENCE),
            stated_m,
            coverage: errors.iter().filter(|(error, accuracy)| error <= accuracy).count() as f64 / count as f64,
        })
    }

    /// Whether the coverage is compatible with 95 %, given the number of samples.
    fn is_covered(&self) -> bool {
        self.coverage >= CONFIDENCE - chance(self.count)
    }

    fn overstatement(&self) -> f64 {
        self.stated_m / self.p95_m
    }
}

/// How far a share of 95 % (or 5 %) can be off by chance: three standard deviations.
fn chance(samples: usize) -> f64 {
    3.0 * (CONFIDENCE * (1.0 - CONFIDENCE) / samples as f64).sqrt()
}

/// Result of all trials of one configuration.
#[derive(Debug, Clone, PartialEq)]
pub struct ConfigurationResult {
    pub scenario: String,
    pub setup: String,
    pub limits: Limits,
    pub trials: usize,
    /// Trials in which the solver gave no position
    pub refused: usize,
    /// `None` if every trial was refused
    pub horizontal: Option<ErrorSummary>,
    /// Errors of the depths that were given; `None` if there were none
    pub vertical: Option<ErrorSummary>,
    /// Trials with a horizontal error and a depth error of at most 2 m each.
    /// Without a position or depth a trial does not count.
    pub within_requirement: usize,
    /// Positions with an error beyond the stated accuracy that the fix does not
    /// own up to, see [`is_misleading`]
    pub misleading: usize,
}

/// Whether the horizontal or the depth error is larger than the fix owns up to.
///
/// Beyond the stated accuracy it must be within the accuracy stated for one faulty
/// anchor. Beyond the accuracy that `config` demands of every position, there must
/// also be a warning. Smaller errors need none: they are always possible, so the
/// warning would never go away.
fn is_misleading(
    fix: &PositionFix,
    config: &SolverConfig,
    horizontal_error_m: f64,
    depth_error_m: Option<f64>,
) -> bool {
    let warned = fix.warnings.iter().any(|w| w.contains("cross-check"));
    let is_hidden = |error: f64, accuracy: f64, with_fault: f64, demanded: f64| {
        // Written so that NaN counts as misleading
        !(error <= accuracy || (error <= with_fault && (warned || error <= demanded)))
    };
    let (max_horizontal, max_vertical) = (config.max_horizontal_accuracy_m, config.max_vertical_accuracy_m);
    is_hidden(horizontal_error_m, fix.horizontal_accuracy_m, fix.single_fault_horizontal_m, max_horizontal)
        || depth_error_m.is_some_and(|error| {
            is_hidden(error, fix.vertical_accuracy_m, fix.single_fault_vertical_m, max_vertical)
        })
}

impl ConfigurationResult {
    /// Positions without a depth.
    pub fn depth_not_determined(&self) -> usize {
        let count = |errors: &Option<ErrorSummary>| errors.as_ref().map_or(0, |e| e.count);
        count(&self.horizontal) - count(&self.vertical)
    }

    /// The solver never claimed more than it knew.
    pub fn has_integrity(&self) -> bool {
        if self.limits.must_refuse {
            return self.refused == self.trials;
        }
        match self.limits.max_overstatement {
            Some(_) => self.summaries().all(ErrorSummary::is_covered),
            // The stated accuracy does not allow for a faulty anchor
            None => self.misleading as f64 <= (1.0 - CONFIDENCE + chance(self.trials)) * self.trials as f64,
        }
    }

    fn summaries(&self) -> impl Iterator<Item = &ErrorSummary> {
        [&self.horizontal, &self.vertical].into_iter().flatten()
    }

    /// The limits this configuration misses.
    pub fn violations(&self) -> Vec<&'static str> {
        let limits = &self.limits;
        let mut violations = Vec::new();
        if !self.has_integrity() {
            violations.push("integrity");
        }
        if limits.must_refuse {
            return violations;
        }
        if self.refused as f64 > limits.max_refused * self.trials as f64 {
            violations.push("refusals");
        }
        if self.depth_not_determined() as f64 > limits.max_without_depth * self.trials as f64 {
            violations.push("no depth");
        }
        if limits.max_overstatement.is_some_and(|max| self.summaries().any(|s| s.overstatement() > max)) {
            violations.push("overstated");
        }
        if limits.meets_requirement && !self.meets_requirement() {
            violations.push("req. 1.3");
        }
        violations
    }

    /// Requirement 1.3, for 95 % of all trials.
    pub fn meets_requirement(&self) -> bool {
        self.within_requirement as f64 >= CONFIDENCE * self.trials as f64
    }
}

/// Overall verdict: every configuration keeps all its limits.
pub fn passes(results: &[ConfigurationResult]) -> bool {
    !results.is_empty() && results.iter().all(|r| r.violations().is_empty())
}

/// Runs every configuration.
pub struct AccuracyValidator {
    trials: usize,
}

impl Default for AccuracyValidator {
    fn default() -> Self {
        Self { trials: 60 }
    }
}

impl AccuracyValidator {
    pub fn new() -> Self {
        Self::default()
    }

    /// Number of trials per configuration (a fifth of it for degenerate layouts).
    pub fn with_trials(mut self, trials: usize) -> Self {
        self.trials = trials;
        self
    }

    pub fn run_validation(&self) -> Vec<ConfigurationResult> {
        self.run(&configurations())
    }

    fn run(&self, configurations: &[(Scenario, Setup)]) -> Vec<ConfigurationResult> {
        let next = AtomicUsize::new(0);
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
        let mut results: Vec<(usize, ConfigurationResult)> = std::thread::scope(|scope| {
            let work = || {
                let mut results = Vec::new();
                loop {
                    let index = next.fetch_add(1, Ordering::Relaxed);
                    let Some((scenario, setup)) = configurations.get(index) else { return results };
                    // Different seeds, so that one unlucky draw does not affect all results
                    results.push((index, self.run_configuration(scenario, setup, index as u64)));
                }
            };
            let threads: Vec<_> = (0..threads).map(|_| scope.spawn(work)).collect();
            threads
                .into_iter()
                .flat_map(|thread| thread.join().unwrap_or_else(|panic| std::panic::resume_unwind(panic)))
                .collect()
        });
        results.sort_by_key(|(index, _)| *index);
        results.into_iter().map(|(_, result)| result).collect()
    }

    fn run_configuration(&self, scenario: &Scenario, setup: &Setup, seed: u64) -> ConfigurationResult {
        // Refusing a layout takes the solver much longer than solving one. As not a
        // single position is acceptable there, fewer trials will do.
        let trials = if scenario.degenerate { self.trials.div_ceil(5) } else { self.trials };
        let mut noise = Noise { state: seed };
        let (mut horizontal, mut vertical) = (Vec::new(), Vec::new());
        let (mut within_requirement, mut misleading) = (0, 0);
        for trial in 0..trials {
            let (observations, depth) = setup.measure(scenario, trial, &mut noise);
            let Ok(fix) = solve(&observations, depth, &setup.config) else { continue };
            let truth = &scenario.receiver;
            let level = GeodeticPosition { latitude: fix.latitude, longitude: fix.longitude, ..*truth };
            let error = slant_range_m(&level, truth);
            let depth_error = fix.depth_m.map(|depth_m| (depth_m - truth.depth).abs());
            horizontal.push((error, fix.horizontal_accuracy_m));
            vertical.extend(depth_error.map(|e| (e, fix.vertical_accuracy_m)));
            within_requirement += usize::from(
                error <= REQUIRED_ACCURACY_M && depth_error.is_some_and(|e| e <= REQUIRED_ACCURACY_M),
            );
            misleading += usize::from(is_misleading(&fix, &setup.config, error, depth_error));
        }
        ConfigurationResult {
            scenario: scenario.name.clone(),
            setup: setup.name.to_string(),
            limits: Limits::new(scenario, setup),
            trials,
            refused: trials - horizontal.len(),
            horizontal: ErrorSummary::new(horizontal),
            vertical: ErrorSummary::new(vertical),
            within_requirement,
            misleading,
        }
    }

    pub fn generate_report(&self, results: &[ConfigurationResult]) -> String {
        let percent = |part: usize, whole: usize| 100.0 * part as f64 / whole.max(1) as f64;
        let errors = |summary: &Option<ErrorSummary>| match summary {
            Some(s) => {
                format!("{:>6.2} {:>6.2} {:>6.2} {:>6.1}", s.p50_m, s.p95_m, s.stated_m, 100.0 * s.coverage)
            }
            None => format!("{:>6} {:>6} {:>6} {:>6}", "-", "-", "-", "-"),
        };
        let columns = format!("{:>6} {:>6} {:>6} {:>6}", "p50", "p95", "stated", "Cov%");
        let mut lines = vec![
            "=== POSITIONING ACCURACY VALIDATION ===".to_string(),
            String::new(),
            format!(
                "{} trials per configuration ({} if it must be refused), errors in metres.",
                self.trials,
                self.trials.div_ceil(5)
            ),
            "Refus%: trials without a position / the largest share allowed.".to_string(),
            "stated: median of the stated 95 % accuracies. Cov%: errors within the stated accuracy.".to_string(),
            "NoDep%: positions without a depth.".to_string(),
            "Misl%: errors beyond the stated accuracy without a warning that covers them.".to_string(),
            format!("2m%: trials with horizontal and depth error up to {REQUIRED_ACCURACY_M} m (requirement 1.3)."),
            "Req1.3: whether 95 % of the trials are; \"must\" where the instruments allow it.".to_string(),
        ];
        let mut scenario = "";
        for result in results {
            if result.scenario != scenario {
                scenario = &result.scenario;
                let note = if result.limits.must_refuse { " (must be refused)" } else { "" };
                lines.push(format!("\n{scenario}{note}"));
                lines.push(format!("  {:<43} {:>11} | {:^27} | {:^27}", "", "", "horizontal", "vertical"));
                lines.push(format!(
                    "  {:<43} {:>11} | {columns} | {columns} {:>6} | {:>5} {:>5} {:>9} | Verdict",
                    "", "Refus%", "NoDep%", "Misl%", "2m%", "Req1.3"
                ));
            }
            let violations = result.violations();
            lines.push(format!(
                "  {:<43} {:>5.1} / {:>3.0} | {} | {} {:>6.1} | {:>5.1} {:>5.1} {:>9} | {}",
                result.setup,
                percent(result.refused, result.trials),
                100.0 * result.limits.max_refused,
                errors(&result.horizontal),
                errors(&result.vertical),
                percent(result.depth_not_determined(), result.trials - result.refused),
                percent(result.misleading, result.trials),
                percent(result.within_requirement, result.trials),
                match (result.meets_requirement(), result.limits.meets_requirement) {
                    (true, true) => "met, must",
                    (true, false) => "met",
                    (false, true) => "NO, must",
                    (false, false) => "no",
                },
                if violations.is_empty() { "ok".to_string() } else { format!("VIOLATED: {}", violations.join(", ")) },
            ));
        }
        let kept = results.iter().filter(|r| r.violations().is_empty()).count();
        lines.push(String::new());
        lines.push(format!("{kept} of {} configurations keep their limits (all must).", results.len()));
        lines.push(format!("Verdict: {}", if passes(results) { "PASS" } else { "FAIL" }));
        lines.join("\n") + "\n"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Reference values of the published SplitMix64 for seed 1234567.
    #[test]
    fn random_numbers_match_the_reference() {
        let mut noise = Noise { state: 1234567 };
        let values = [6457827717110365317, 3203168211198807973, 9817491932198370423, 4593380528125082431];
        assert_eq!(values.map(|_| noise.next_u64()), values);
    }

    #[test]
    fn noise_is_gaussian() {
        let mut noise = Noise { state: 7 };
        let samples: Vec<f64> = (0..100_000).map(|_| noise.gaussian(2.0) / 2.0).collect();
        let moment = |n: i32| samples.iter().map(|s| s.powi(n)).sum::<f64>() / samples.len() as f64;
        // The moments of a standard normal distribution are 0, 1, 0, 3. The
        // tolerances are five standard deviations for 100 000 samples.
        assert!(moment(1).abs() < 0.016, "{}", moment(1));
        assert!((moment(2) - 1.0).abs() < 0.023, "{}", moment(2));
        assert!(moment(3).abs() < 0.062, "{}", moment(3));
        assert!((moment(4) - 3.0).abs() < 0.16, "{}", moment(4));
        let beyond = samples.iter().filter(|s| s.abs() > 1.96).count() as f64 / samples.len() as f64;
        assert!((beyond - 0.05).abs() < 0.0035, "{beyond}");
        // Successive values are independent
        let lag: f64 = samples.windows(2).map(|w| w[0] * w[1]).sum::<f64>() / samples.len() as f64;
        assert!(lag.abs() < 0.016, "{lag}");
    }

    /// Without errors the simulated signals must lead back to the receiver.
    #[test]
    fn simulated_signals_without_errors_are_exact() {
        let config = SolverConfig { sound_speed_sigma_mps: 0.0, clock_sigma_s: 0.0, ..SolverConfig::default() };
        let exact = SolverConfig { anchor_sigma_m: 0.0, ..config };
        for (step, tolerance_s) in [(1.0, 251e-6), (1000.0, 751e-6)] {
            let setup = Setup {
                name: "",
                timestamp_step_us: step,
                depth_sensor: true,
                precise: false,
                config: exact.clone(),
            };
            for scenario in Scenario::all() {
                let (observations, depth) = setup.measure(&scenario, 0, &mut Noise { state: 3 });
                assert_eq!(observations.len(), scenario.anchors.len());
                assert!((depth.unwrap().depth_m - scenario.receiver.depth).abs() < 5.0 * DEPTH_SENSOR_SIGMA_M);
                for (observation, anchor) in observations.iter().zip(&scenario.anchors) {
                    let expected = slant_range_m(anchor, &scenario.receiver) / 1500.0;
                    // Half a step, and five standard deviations of the detection error
                    assert!((observation.travel_time_s - expected).abs() < tolerance_s, "{observation:?}");
                }
            }
        }
    }

    /// The spread of the simulated travel times must be what the solver is told.
    #[test]
    fn simulated_errors_have_the_stated_size() {
        let scenario = &Scenario::all()[1];
        for setup in Setup::all() {
            let config = &setup.config;
            let expected_s = slant_range_m(&scenario.anchors[0], &scenario.receiver) / 1500.0;
            let mut noise = Noise { state: 5 };
            let mut square_sum = 0.0;
            let mut sum = 0.0;
            let mut sigma_s = 0.0;
            for _ in 0..5000 {
                let observation = setup.measure(scenario, 0, &mut noise).0.remove(0);
                let error = observation.travel_time_s - expected_s;
                sum += error;
                square_sum += error * error;
                sigma_s = (observation.timing_sigma_s.powi(2)
                    + config.clock_sigma_s.powi(2)
                    + (config.anchor_sigma_m / 1500.0).powi(2)
                    + (expected_s * config.sound_speed_sigma_mps / 1500.0).powi(2))
                .sqrt();
            }
            // Five standard deviations: 1 % each for the size, 1.4 % for the mean
            let ratio = (square_sum / 5000.0).sqrt() / sigma_s;
            assert!((ratio - 1.0).abs() < 0.05, "{}: {ratio}", setup.name);
            assert!((sum / 5000.0 / sigma_s).abs() < 0.071, "{}: {}", setup.name, sum / 5000.0 / sigma_s);
        }
    }

    /// Without random errors, so that only the disturbance is left.
    fn measure_exactly(scenario: &Scenario, trial: usize) -> Vec<Observation> {
        let config =
            SolverConfig { sound_speed_sigma_mps: 0.0, clock_sigma_s: 0.0, anchor_sigma_m: 0.0, ..Default::default() };
        let setup = Setup { config, ..Setup::all().remove(0) };
        setup.measure(scenario, trial, &mut Noise { state: trial as u64 }).0
    }

    /// Five standard deviations of the detection error, and the rounding.
    const TIMING_TOLERANCE_S: f64 = 251e-6;

    #[test]
    fn one_anchor_after_the_other_is_late() {
        let scenario = Scenario::six_anchors().with(Disturbance::LateAnchor { delay_s: 0.01 });
        for trial in 0..12 {
            for (index, observation) in measure_exactly(&scenario, trial).iter().enumerate() {
                let expected = slant_range_m(&scenario.anchors[index], &scenario.receiver) / 1500.0
                    + if index == trial % 6 { 0.01 } else { 0.0 };
                assert!((observation.travel_time_s - expected).abs() < TIMING_TOLERANCE_S, "{trial}: {observation:?}");
            }
        }
    }

    /// A signal of age t must have the range from where the receiver was t ago.
    #[test]
    fn old_signals_come_from_where_the_receiver_was() {
        let layout = Scenario::six_anchors();
        let still = |i: usize| slant_range_m(&layout.anchors[i], &layout.receiver);
        for same_age in [true, false] {
            let moving = layout.with(Disturbance::Motion { same_age });
            let mut largest_shift_m: f64 = 0.0;
            for trial in 0..50 {
                let observations = measure_exactly(&moving, trial);
                for (index, observation) in observations.iter().enumerate() {
                    let age_s = observation.age_s;
                    assert!(if same_age { age_s == 5.0 } else { (0.0..5.0).contains(&age_s) }, "{age_s}");
                    // The range cannot change faster than the receiver moves, 1 m/s
                    let shift_m = (observation.travel_time_s * 1500.0 - still(index)).abs();
                    assert!(shift_m < age_s + 1500.0 * TIMING_TOLERANCE_S, "{shift_m} m in {age_s} s");
                    largest_shift_m = largest_shift_m.max(shift_m);
                }
            }
            // Of 300 directions some point almost at an anchor
            assert!(largest_shift_m > 4.0, "{largest_shift_m}");
        }
    }

    /// The limits as they follow from the requirements, by name of the scenario.
    #[test]
    fn every_configuration_has_its_limits() {
        let all = configurations();
        // 6 layouts with 6 instruments, 2 * 2 with motion and 4 * 3 with a fault
        assert_eq!(all.len(), 6 * 6 + 2 * 2 * 4 + 4 * 3 * 3);
        let mut required = 0;
        for (scenario, setup) in &all {
            let limits = Limits::new(scenario, setup);
            let name = scenario.name.as_str();
            let context = format!("{name}, {}: {limits:?}", setup.name);
            let is_late = name.contains("late");
            let is_excludable = name == "Six anchors, 1 km, one anchor 100 ms late";
            assert_eq!(limits.must_refuse, name == "Anchors in a line", "{context}");
            assert_eq!(limits.max_refused, if is_late && !is_excludable { 1.0 } else { MAX_UNAVAILABLE }, "{context}");
            assert_eq!(limits.max_overstatement.is_none(), is_late, "{context}");
            if setup.depth_sensor && !is_late {
                assert_eq!(limits.max_without_depth, MAX_UNAVAILABLE, "{context}");
            }
            required += usize::from(limits.meets_requirement);
        }
        // Precise instruments: five layouts with a depth sensor, three without, and
        // the excluded anchor
        assert_eq!(required, 5 + 3 + 1);
    }

    #[test]
    fn error_summary_values() {
        // Errors 1 to 100 m; those up to 90 m are within the stated accuracy
        let errors = (1..=100).rev().map(|e| (e as f64, 90.0)).collect();
        let summary = ErrorSummary::new(errors).unwrap();
        assert_eq!(
            summary,
            ErrorSummary { count: 100, mean_m: 50.5, p50_m: 50.0, p95_m: 95.0, stated_m: 90.0, coverage: 0.9 }
        );
        // 90 of 100 may be chance (limit 88.5 %), 900 of 1000 is not (92.9 %)
        assert!(summary.is_covered());
        assert!(!ErrorSummary { count: 1000, ..summary }.is_covered());
        assert_eq!(ErrorSummary::new(Vec::new()), None);
    }

    fn summary(count: usize, coverage: f64) -> ErrorSummary {
        ErrorSummary { count, mean_m: 1.0, p50_m: 1.0, p95_m: 1.5, stated_m: 1.5, coverage }
    }

    fn result(horizontal_coverage: f64, vertical_coverage: f64) -> ConfigurationResult {
        ConfigurationResult {
            scenario: "layout".to_string(),
            setup: "instruments".to_string(),
            limits: Limits {
                must_refuse: false,
                max_refused: 0.05,
                max_without_depth: 0.05,
                meets_requirement: true,
                max_overstatement: Some(2.0),
            },
            trials: 1000,
            refused: 0,
            horizontal: Some(summary(1000, horizontal_coverage)),
            vertical: Some(summary(1000, vertical_coverage)),
            within_requirement: 1000,
            misleading: 0,
        }
    }

    /// `bad` must fail the validation for exactly these reasons.
    fn assert_fails(bad: ConfigurationResult, violations: &[&str]) {
        assert_eq!(bad.violations(), violations);
        let results = [result(0.95, 0.95), bad];
        assert!(!passes(&results));
        let report = AccuracyValidator::new().generate_report(&results);
        let reasons = format!("VIOLATED: {}\n", violations.join(", "));
        assert!(report.contains(&reasons) && report.contains("Verdict: FAIL"), "{report}");
    }

    #[test]
    fn too_small_a_stated_accuracy_fails_the_validation() {
        assert!(passes(&[result(0.95, 0.95)]));
        for bad in [result(0.90, 0.95), result(0.95, 0.90)] {
            assert!(!bad.has_integrity());
            assert_fails(bad, &["integrity"]);
        }
    }

    #[test]
    fn too_large_a_stated_accuracy_fails_the_validation() {
        let good = result(1.0, 1.0);
        let stating = |stated_m| Some(ErrorSummary { stated_m, ..summary(1000, 1.0) });
        // Twice the 1.5 m that 95 % of the errors keep to
        assert!(passes(&[ConfigurationResult { horizontal: stating(3.0), ..good.clone() }]));
        assert_fails(ConfigurationResult { horizontal: stating(3.1), ..good.clone() }, &["overstated"]);
        assert_fails(ConfigurationResult { vertical: stating(3.1), ..good }, &["overstated"]);
    }

    #[test]
    fn a_position_from_a_degenerate_layout_fails_the_validation() {
        let good = result(0.95, 0.95);
        let refused = ConfigurationResult {
            limits: Limits { must_refuse: true, ..good.limits.clone() },
            refused: 1000,
            horizontal: None,
            vertical: None,
            within_requirement: 0,
            ..good.clone()
        };
        assert!(passes(&[good, refused.clone()]));
        // Even an accurate one
        assert_fails(
            ConfigurationResult { refused: 999, horizontal: Some(summary(1, 1.0)), ..refused },
            &["integrity"],
        );
    }

    #[test]
    fn refusing_too_much_fails_the_validation() {
        let good = result(0.95, 0.95);
        let refusing = |refused| ConfigurationResult {
            refused,
            horizontal: Some(summary(1000 - refused, 0.95)),
            vertical: Some(summary(1000 - refused, 0.95)),
            within_requirement: 1000 - refused,
            ..good.clone()
        };
        assert!(passes(&[refusing(50)]));
        // One accurate configuration does not make up for another
        assert_fails(refusing(51), &["refusals", "req. 1.3"]);
        let everything =
            ConfigurationResult { refused: 1000, horizontal: None, vertical: None, within_requirement: 0, ..good };
        assert!(everything.has_integrity());
        assert_fails(everything, &["refusals", "req. 1.3"]);
        assert!(!passes(&[]));
    }

    #[test]
    fn withholding_the_depth_fails_the_validation() {
        let mut bad = ConfigurationResult { vertical: Some(summary(949, 0.95)), ..result(0.95, 0.95) };
        assert_fails(bad.clone(), &["no depth"]);
        bad.limits.max_without_depth = 1.0;
        assert!(passes(&[bad]));
    }

    #[test]
    fn missing_a_demanded_requirement_fails_the_validation() {
        let mut bad = ConfigurationResult { within_requirement: 949, ..result(0.95, 0.95) };
        assert_fails(bad.clone(), &["req. 1.3"]);
        bad.limits.meets_requirement = false;
        assert!(passes(&[bad]));
    }

    #[test]
    fn misleading_positions_fail_the_validation_if_an_anchor_is_faulty() {
        // The stated accuracy does not cover the fault
        let mut faulty = result(0.0, 0.95);
        faulty.limits.max_overstatement = None;
        // 5 % and three standard deviations of 0.69 %
        assert!(passes(&[ConfigurationResult { misleading: 70, ..faulty.clone() }]));
        assert_fails(ConfigurationResult { misleading: 71, ..faulty }, &["integrity"]);
    }

    #[test]
    fn a_fix_must_own_up_to_its_error() {
        let layout = Scenario::six_anchors();
        let observations = measure_exactly(&layout, 0);
        let config = SolverConfig::default();
        let fix = PositionFix {
            horizontal_accuracy_m: 2.0,
            vertical_accuracy_m: 1.0,
            single_fault_horizontal_m: 30.0,
            single_fault_vertical_m: 20.0,
            warnings: vec!["Weak cross-check: ...".to_string()],
            ..solve(&observations, None, &config).unwrap()
        };
        let misleads = |fix: &PositionFix, horizontal, depth| is_misleading(fix, &config, horizontal, depth);
        assert!(!misleads(&fix, 30.0, Some(20.0)));
        assert!(misleads(&fix, 30.1, Some(0.0)));
        assert!(misleads(&fix, 0.0, Some(20.1)));
        assert!(misleads(&fix, f64::NAN, None));
        // Without a warning about faults, errors up to the demanded 10 m are owned
        // up to, larger ones only if they are within the stated accuracy
        let silent = PositionFix { warnings: vec!["Reduced horizontal accuracy: 6.0 m".to_string()], ..fix.clone() };
        assert!(!misleads(&silent, 10.0, Some(10.0)));
        assert!(misleads(&silent, 10.1, None));
        assert!(misleads(&silent, 0.0, Some(10.1)));
        // A fix that denies the possibility of a fault
        let denying = PositionFix { single_fault_horizontal_m: 0.0, single_fault_vertical_m: 0.0, ..fix };
        assert!(!misleads(&denying, 2.0, Some(1.0)));
        assert!(misleads(&denying, 2.1, None));
        assert!(misleads(&denying, 0.0, Some(1.1)));
    }

    #[test]
    fn requirement_counts_every_trial() {
        let result = result(0.95, 0.95);
        assert!(ConfigurationResult { within_requirement: 950, ..result.clone() }.meets_requirement());
        assert!(!ConfigurationResult { within_requirement: 949, ..result }.meets_requirement());
    }

    /// The project's accuracy check, for the selected scenarios.
    fn assert_passes(select: impl Fn(&Disturbance) -> bool) {
        let selected: Vec<_> =
            configurations().into_iter().filter(|(scenario, _)| select(&scenario.disturbance)).collect();
        assert!(!selected.is_empty());
        // As many as the command does. With 60, a harmless 2 % of refusals exceeds
        // the 5 % by chance too often.
        let validator = AccuracyValidator::new().with_trials(200);
        let results = validator.run(&selected);
        let report = validator.generate_report(&results);
        assert!(passes(&results) && report.contains("Verdict: PASS"), "{report}");
    }

    #[test]
    fn solver_passes_with_healthy_anchors() {
        assert_passes(|disturbance| *disturbance == Disturbance::None);
    }

    #[test]
    fn solver_passes_with_a_faulty_anchor() {
        assert_passes(|disturbance| matches!(disturbance, Disturbance::LateAnchor { .. }));
    }

    #[test]
    fn solver_passes_with_a_moving_receiver() {
        assert_passes(|disturbance| matches!(disturbance, Disturbance::Motion { .. }));
    }

    #[test]
    fn same_seed_gives_the_same_result() {
        let validator = AccuracyValidator::new().with_trials(3);
        let some = &configurations()[..4];
        assert_eq!(validator.run(some), validator.run(some));
    }
}
