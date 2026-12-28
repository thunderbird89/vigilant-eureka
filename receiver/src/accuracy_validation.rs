//! Checks the solver against simulated measurements with a known truth.
//!
//! Each trial draws every error the solver's configuration states: sound speed and
//! clock offset once per trial, anchor position and timing once per anchor. The
//! position is then compared with the truth. There are two separate verdicts:
//!
//! * **Integrity**: the stated 95 % accuracy holds, and layouts that do not
//!   determine a position are refused. This must hold in every configuration.
//! * **Requirement 1.3**: the error is at most 2 m. Whether it is depends on the
//!   layout and the instruments, so it is reported and not demanded everywhere.

use crate::solver::{solve, DepthReading, Observation, SolverConfig};
use nalgebra::Vector3;
use shared_positioning::geodesy::{down_from_depth, geodetic_to_local, local_to_geodetic, slant_range_m};
use shared_positioning::GeodeticPosition;

/// Upper end of the 1-2 m that requirement 1.3 demands.
const REQUIRED_ACCURACY_M: f64 = 2.0;
/// Share of errors that must be within the stated accuracy, and share of trials
/// that must meet the requirement.
const CONFIDENCE: f64 = 0.95;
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

/// Anchors and receiver.
#[derive(Debug, Clone)]
struct Scenario {
    name: &'static str,
    anchors: Vec<GeodeticPosition>,
    receiver: GeodeticPosition,
    /// The layout does not determine a position, so every trial must be refused
    degenerate: bool,
}

impl Scenario {
    /// Positions are (east, north, depth) in metres.
    fn new(name: &'static str, anchors: &[(f64, f64, f64)], receiver: (f64, f64, f64)) -> Self {
        let reference = GeodeticPosition { latitude: 32.12345, longitude: 45.47675, depth: 0.0 };
        let at = |&(east, north, depth): &(f64, f64, f64)| {
            let down = down_from_depth(east, north, depth);
            let position = local_to_geodetic(&Vector3::new(east, north, down), &reference);
            // down_from_depth is approximate; keep the depth exact
            GeodeticPosition { depth, ..position }
        };
        Self { name, anchors: anchors.iter().map(at).collect(), receiver: at(&receiver), degenerate: false }
    }

    fn all() -> Vec<Self> {
        vec![
            Self::new(
                "Buoys, 100 m square",
                &[(0., 0., 0.), (100., 0., 0.), (100., 100., 0.), (0., 100., 0.)],
                (40., 30., 50.),
            ),
            Self::new(
                "Buoys, 1 km square",
                &[(0., 0., 0.), (1000., 0., 0.), (1000., 1000., 0.), (0., 1000., 0.)],
                (400., 300., 50.),
            ),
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
            Self::new(
                "Three buoys, 1 km",
                &[(0., 0., 0.), (1000., 0., 0.), (500., 900., 0.)],
                (450., 350., 50.),
            ),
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
}

/// Instruments and their errors.
#[derive(Debug, Clone)]
struct Setup {
    name: &'static str,
    /// Step of the transmission time in the message
    timestamp_step_us: f64,
    depth_sensor: bool,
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

    /// Signals as the receiver would measure them, with random errors.
    fn measure(&self, scenario: &Scenario, noise: &mut Noise) -> (Vec<Observation>, Option<DepthReading>) {
        /// Detection of the signal, one standard deviation
        const DETECTION_SIGMA_US: f64 = 50.0;
        let config = &self.config;
        let sound_speed = config.sound_speed_mps + noise.gaussian(config.sound_speed_sigma_mps);
        let clock_offset_us = noise.gaussian(config.clock_sigma_s) * 1e6;
        let observations = scenario
            .anchors
            .iter()
            .zip(1..)
            .map(|(stated, id)| {
                // The anchor is not exactly where its message says
                let mut local = geodetic_to_local(stated, stated);
                local += Vector3::from_fn(|_, _| noise.gaussian(config.anchor_sigma_m));
                let actual = local_to_geodetic(&local, stated);
                let travel_us = slant_range_m(&actual, &scenario.receiver) / sound_speed * 1e6;

                // Signals arrive at any time within the last second
                let arrival_us = ARRIVAL_US - 1e6 * noise.uniform();
                let sent_us = arrival_us - travel_us;
                let received_us =
                    (arrival_us + clock_offset_us + noise.gaussian(DETECTION_SIGMA_US)).floor();
                // Messages truncate the time, so on average half a step is lost
                let step = self.timestamp_step_us;
                let stated_us = (sent_us / step).floor() * step + step / 2.0;
                Observation {
                    id: id.to_string(),
                    position: *stated,
                    travel_time_s: (received_us - stated_us) / 1e6,
                    // A value rounded to a step has a standard deviation of step / sqrt(12)
                    timing_sigma_s: DETECTION_SIGMA_US.hypot(step / 12f64.sqrt()) / 1e6,
                    // The receiver does not move
                    age_s: 0.0,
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

/// Distribution of the errors of one configuration in metres.
#[derive(Debug, Clone, PartialEq)]
pub struct ErrorSummary {
    pub count: usize,
    pub mean_m: f64,
    pub p50_m: f64,
    pub p95_m: f64,
    /// Share of errors within the 95 % accuracy stated with each position
    pub coverage: f64,
}

impl ErrorSummary {
    /// `errors` are pairs of actual error and stated accuracy. `None` if empty.
    fn new(mut errors: Vec<(f64, f64)>) -> Option<Self> {
        if errors.is_empty() {
            return None;
        }
        errors.sort_by(|a, b| a.0.total_cmp(&b.0));
        let count = errors.len();
        // The smallest error that at least this share of errors does not exceed
        let percentile = |share: f64| errors[(share * count as f64).ceil() as usize - 1].0;
        Some(Self {
            count,
            mean_m: errors.iter().map(|e| e.0).sum::<f64>() / count as f64,
            p50_m: percentile(0.5),
            p95_m: percentile(CONFIDENCE),
            coverage: errors.iter().filter(|(error, accuracy)| error <= accuracy).count() as f64 / count as f64,
        })
    }

    /// Whether the coverage is compatible with 95 %, given the number of samples.
    fn is_covered(&self) -> bool {
        // Three standard deviations of a binomial share
        let tolerance = 3.0 * (CONFIDENCE * (1.0 - CONFIDENCE) / self.count as f64).sqrt();
        self.coverage >= CONFIDENCE - tolerance
    }
}

/// Result of all trials of one configuration.
#[derive(Debug, Clone, PartialEq)]
pub struct ConfigurationResult {
    pub scenario: String,
    pub setup: String,
    /// The layout does not determine a position
    pub degenerate: bool,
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
}

impl ConfigurationResult {
    /// Positions without a depth.
    pub fn depth_not_determined(&self) -> usize {
        let count = |errors: &Option<ErrorSummary>| errors.as_ref().map_or(0, |e| e.count);
        count(&self.horizontal) - count(&self.vertical)
    }

    /// The solver never claimed more than it knew.
    pub fn has_integrity(&self) -> bool {
        if self.degenerate {
            return self.refused == self.trials;
        }
        [&self.horizontal, &self.vertical].into_iter().flatten().all(ErrorSummary::is_covered)
    }

    /// Requirement 1.3, for 95 % of all trials.
    pub fn meets_requirement(&self) -> bool {
        self.within_requirement as f64 >= CONFIDENCE * self.trials as f64
    }
}

/// Overall verdict: integrity in every configuration. A solver that refuses
/// everything has integrity too, so at least one configuration must also meet the
/// accuracy requirement.
pub fn passes(results: &[ConfigurationResult]) -> bool {
    results.iter().all(ConfigurationResult::has_integrity)
        && results.iter().any(ConfigurationResult::meets_requirement)
}

/// Runs every scenario with every instrument setup.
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
        let (scenarios, setups) = (Scenario::all(), Setup::all());
        // One thread per scenario
        std::thread::scope(|scope| {
            let threads: Vec<_> = scenarios
                .iter()
                .enumerate()
                .map(|(index, scenario)| {
                    let setups = &setups;
                    scope.spawn(move || {
                        // Different seeds, so that one unlucky draw does not affect all results
                        let seeds = (index * setups.len()) as u64..;
                        setups
                            .iter()
                            .zip(seeds)
                            .map(|(setup, seed)| self.run_configuration(scenario, setup, seed))
                            .collect::<Vec<_>>()
                    })
                })
                .collect();
            threads
                .into_iter()
                .flat_map(|thread| thread.join().unwrap_or_else(|panic| std::panic::resume_unwind(panic)))
                .collect()
        })
    }

    fn run_configuration(&self, scenario: &Scenario, setup: &Setup, seed: u64) -> ConfigurationResult {
        // Refusing a layout takes the solver much longer than solving one. As not a
        // single position is acceptable there, fewer trials will do.
        let trials = if scenario.degenerate { self.trials.div_ceil(5) } else { self.trials };
        let mut noise = Noise { state: seed };
        let (mut horizontal, mut vertical) = (Vec::new(), Vec::new());
        let mut within_requirement = 0;
        for _ in 0..trials {
            let (observations, depth) = setup.measure(scenario, &mut noise);
            let Ok(fix) = solve(&observations, depth, &setup.config) else { continue };
            let truth = &scenario.receiver;
            let level = GeodeticPosition { latitude: fix.latitude, longitude: fix.longitude, ..*truth };
            let error = slant_range_m(&level, truth);
            horizontal.push((error, fix.horizontal_accuracy_m));
            if let Some(depth_m) = fix.depth_m {
                let depth_error = (depth_m - truth.depth).abs();
                vertical.push((depth_error, fix.vertical_accuracy_m));
                within_requirement +=
                    usize::from(error <= REQUIRED_ACCURACY_M && depth_error <= REQUIRED_ACCURACY_M);
            }
        }
        ConfigurationResult {
            scenario: scenario.name.to_string(),
            setup: setup.name.to_string(),
            degenerate: scenario.degenerate,
            trials,
            refused: trials - horizontal.len(),
            horizontal: ErrorSummary::new(horizontal),
            vertical: ErrorSummary::new(vertical),
            within_requirement,
        }
    }

    pub fn generate_report(&self, results: &[ConfigurationResult]) -> String {
        let percent = |part: usize, whole: usize| 100.0 * part as f64 / whole.max(1) as f64;
        let errors = |summary: &Option<ErrorSummary>| match summary {
            Some(s) => {
                format!("{:>6.2} {:>6.2} {:>6.2} {:>6.1}", s.mean_m, s.p50_m, s.p95_m, 100.0 * s.coverage)
            }
            None => format!("{:>6} {:>6} {:>6} {:>6}", "-", "-", "-", "-"),
        };
        let mut lines = vec![
            "=== POSITIONING ACCURACY VALIDATION ===".to_string(),
            String::new(),
            format!("{} trials per configuration ({} if it must be refused), errors in metres.", self.trials, self.trials.div_ceil(5)),
            "Cov%: errors within the stated 95 % accuracy. NoDep%: positions without depth.".to_string(),
            format!("2m%: trials with horizontal and depth error up to {REQUIRED_ACCURACY_M} m (requirement 1.3)."),
        ];
        let mut scenario = "";
        for result in results {
            if result.scenario != scenario {
                scenario = &result.scenario;
                let note = if result.degenerate { " (must be refused)" } else { "" };
                lines.push(format!("\n{scenario}{note}"));
                lines.push(format!(
                    "  {:<43} {:>7} | {:^27} | {:^27} {:>6} | {:>5} {:>9} {:>6}",
                    "", "", "horizontal", "vertical", "", "", "", ""
                ));
                let columns = format!("{:>6} {:>6} {:>6} {:>6}", "mean", "p50", "p95", "Cov%");
                lines.push(format!(
                    "  {:<43} {:>7} | {columns} | {columns} {:>6} | {:>5} {:>9} {:>6}",
                    "", "Refus%", "NoDep%", "2m%", "Integrity", "Req1.3"
                ));
            }
            lines.push(format!(
                "  {:<43} {:>7.1} | {} | {} {:>6.1} | {:>5.1} {:>9} {:>6}",
                result.setup,
                percent(result.refused, result.trials),
                errors(&result.horizontal),
                errors(&result.vertical),
                percent(result.depth_not_determined(), result.trials - result.refused),
                percent(result.within_requirement, result.trials),
                if result.has_integrity() { "ok" } else { "VIOLATED" },
                match (result.degenerate, result.meets_requirement()) {
                    (true, _) => "-",
                    (false, true) => "met",
                    (false, false) => "no",
                },
            ));
        }
        let with_integrity = results.iter().filter(|r| r.has_integrity()).count();
        let applicable = results.iter().filter(|r| !r.degenerate).count();
        let accurate = results.iter().filter(|r| !r.degenerate && r.meets_requirement()).count();
        lines.push(String::new());
        lines.push(format!("Integrity holds in {with_integrity} of {} configurations (all must).", results.len()));
        lines.push(format!(
            "Requirement 1.3 is met in {accurate} of {applicable} configurations (depends on layout and instruments)."
        ));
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
            let setup =
                Setup { name: "", timestamp_step_us: step, depth_sensor: true, config: exact.clone() };
            for scenario in Scenario::all() {
                let (observations, depth) = setup.measure(&scenario, &mut Noise { state: 3 });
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
                let observation = setup.measure(scenario, &mut noise).0.remove(0);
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

    #[test]
    fn error_summary_values() {
        // Errors 1 to 100 m; those up to 90 m are within the stated accuracy
        let errors = (1..=100).rev().map(|e| (e as f64, 90.0)).collect();
        let summary = ErrorSummary::new(errors).unwrap();
        assert_eq!(
            summary,
            ErrorSummary { count: 100, mean_m: 50.5, p50_m: 50.0, p95_m: 95.0, coverage: 0.9 }
        );
        // 90 of 100 may be chance (limit 88.5 %), 900 of 1000 is not (92.9 %)
        assert!(summary.is_covered());
        assert!(!ErrorSummary { count: 1000, ..summary }.is_covered());
        assert_eq!(ErrorSummary::new(Vec::new()), None);
    }

    fn result(horizontal_coverage: f64, vertical_coverage: f64) -> ConfigurationResult {
        let summary = |coverage| ErrorSummary { count: 1000, mean_m: 1.0, p50_m: 1.0, p95_m: 1.5, coverage };
        ConfigurationResult {
            scenario: "layout".to_string(),
            setup: "instruments".to_string(),
            degenerate: false,
            trials: 1000,
            refused: 0,
            horizontal: Some(summary(horizontal_coverage)),
            vertical: Some(summary(vertical_coverage)),
            within_requirement: 1000,
        }
    }

    #[test]
    fn overstated_accuracy_fails_the_validation() {
        let good = result(0.95, 0.95);
        assert!(passes(std::slice::from_ref(&good)));
        for bad in [result(0.90, 0.95), result(0.95, 0.90)] {
            assert!(!bad.has_integrity());
            let results = [good.clone(), bad];
            assert!(!passes(&results));
            let report = AccuracyValidator::new().generate_report(&results);
            assert!(report.contains("VIOLATED") && report.contains("Verdict: FAIL"), "{report}");
        }
    }

    #[test]
    fn a_position_from_a_degenerate_layout_fails_the_validation() {
        let good = result(0.95, 0.95);
        let refused = ConfigurationResult {
            degenerate: true,
            refused: 1000,
            horizontal: None,
            vertical: None,
            within_requirement: 0,
            ..good.clone()
        };
        assert!(passes(&[good.clone(), refused.clone()]));
        // Even an accurate one
        let one = ErrorSummary { count: 1, mean_m: 0.0, p50_m: 0.0, p95_m: 0.0, coverage: 1.0 };
        let accepted = ConfigurationResult { refused: 999, horizontal: Some(one), ..refused };
        assert!(!passes(&[good, accepted]));
    }

    #[test]
    fn refusing_everything_fails_the_validation() {
        let refused = ConfigurationResult {
            refused: 1000,
            horizontal: None,
            vertical: None,
            within_requirement: 0,
            ..result(1.0, 1.0)
        };
        assert!(refused.has_integrity() && !refused.meets_requirement());
        assert!(!passes(&[refused]));
        assert!(!passes(&[]));
    }

    #[test]
    fn requirement_counts_every_trial() {
        let result = result(0.95, 0.95);
        assert!(ConfigurationResult { within_requirement: 950, ..result.clone() }.meets_requirement());
        assert!(!ConfigurationResult { within_requirement: 949, ..result }.meets_requirement());
    }

    /// The project's accuracy check.
    #[test]
    fn solver_passes_the_validation() {
        let validator = AccuracyValidator::new();
        let results = validator.run_validation();
        let report = validator.generate_report(&results);
        println!("{report}");
        assert_eq!(results.len(), Scenario::all().len() * Setup::all().len());
        for result in &results {
            assert!(result.has_integrity(), "{result:?}\n{report}");
        }
        assert!(passes(&results) && report.contains("Verdict: PASS"), "{report}");
        assert!(results.iter().any(|r| r.degenerate));
        assert!(results.iter().any(|r| r.depth_not_determined() > 0), "{report}");
        // Same seed, same result
        let short = AccuracyValidator::new().with_trials(5);
        assert_eq!(short.run_validation(), short.run_validation());
    }
}
