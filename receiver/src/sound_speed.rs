//! Sound speed from water temperature and salinity.

use shared_positioning::PositioningError;

use crate::solver::check_range;

/// Standard deviation of the salinity. A sea is known to about 1 g/kg from its
/// name alone, except near river mouths and ice.
const SALINITY_SIGMA_G_PER_KG: f64 = 1.0;
/// Error of the formula, and of the depth of the path if that is not known.
const MODEL_SIGMA_MPS: f64 = 1.0;

/// Water between the beacons and the receiver, averaged along the way of the sound.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Water {
    pub temperature_c: f64,
    pub temperature_sigma_c: f64,
    pub salinity_g_per_kg: f64,
    /// Depth of the receiver, if known
    pub receiver_depth_m: Option<f64>,
}

impl Water {
    /// Mean sound speed and its standard deviation in m/s.
    ///
    /// Formula of Medwin (1975). Unlike most others it includes fresh water.
    pub fn sound_speed(&self) -> Result<(f64, f64), PositioningError> {
        let (t, s) = (self.temperature_c, self.salinity_g_per_kg);
        check_range("water_temp", t, 0.0, 35.0)?;
        check_range("water_temp_sigma", self.temperature_sigma_c, 0.0, 20.0)?;
        check_range("salinity", s, 0.0, 45.0)?;
        // The formula holds down to 1000 m. The sound comes from the surface, so the
        // mean depth of its way is half that of the receiver.
        let receiver_depth = self.receiver_depth_m.unwrap_or(0.0);
        check_range("depth_m", receiver_depth, 0.0, 2000.0)?;
        let depth = receiver_depth / 2.0;

        let speed = 1449.2 + 4.6 * t - 0.055 * t.powi(2) + 0.00029 * t.powi(3)
            + (1.34 - 0.01 * t) * (s - 35.0)
            + 0.016 * depth;
        let per_degree = 4.6 - 0.11 * t + 0.00087 * t.powi(2) - 0.01 * (s - 35.0);
        let per_salinity = 1.34 - 0.01 * t;
        let sigma = (per_degree * self.temperature_sigma_c)
            .hypot(per_salinity * SALINITY_SIGMA_G_PER_KG)
            .hypot(MODEL_SIGMA_MPS);
        Ok((speed, sigma))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn water(temperature_c: f64, salinity_g_per_kg: f64, receiver_depth_m: f64) -> Water {
        Water { temperature_c, temperature_sigma_c: 2.0, salinity_g_per_kg, receiver_depth_m: Some(receiver_depth_m) }
    }

    /// Mackenzie (1981), an independent fit for sea water of 2 to 30 C, 25 to 40 g/kg.
    fn mackenzie(t: f64, s: f64, d: f64) -> f64 {
        1448.96 + 4.591 * t - 5.304e-2 * t.powi(2) + 2.374e-4 * t.powi(3) + 1.340 * (s - 35.0)
            + 1.630e-2 * d + 1.675e-7 * d.powi(2)
            - 1.025e-2 * t * (s - 35.0)
            - 7.139e-13 * t * d.powi(3)
    }

    #[test]
    fn matches_published_values() {
        // Check value that Mackenzie gives for his formula, at 1000 m
        assert!((mackenzie(25.0, 35.0, 1000.0) - 1550.744).abs() < 0.001);
        assert!((water(25.0, 35.0, 2000.0).sound_speed().unwrap().0 - 1550.744).abs() < 1.0);
        // Pure water at atmospheric pressure
        for (temperature, expected) in [(0.0, 1402.4), (10.0, 1447.3), (20.0, 1482.3), (30.0, 1509.2)] {
            let (speed, _) = water(temperature, 0.0, 0.0).sound_speed().unwrap();
            assert!((speed - expected).abs() < 1.0, "{temperature}: {speed}");
        }
    }

    #[test]
    fn uncertainty_follows_from_the_inputs() {
        // 3.6 m/s per degree at 10 C, 1.24 m/s per g/kg, 1 m/s for the formula
        let (_, sigma) = water(10.0, 35.0, 0.0).sound_speed().unwrap();
        assert!((sigma - (7.17f64.powi(2) + 1.24f64.powi(2) + 1.0).sqrt()).abs() < 0.05, "{sigma}");
        // An unknown depth counts as the surface
        let unknown = Water { receiver_depth_m: None, ..water(10.0, 35.0, 0.0) };
        assert_eq!(unknown.sound_speed(), water(10.0, 35.0, 0.0).sound_speed());
    }

    #[test]
    fn values_outside_the_formula_are_refused() {
        let good = water(10.0, 35.0, 20.0);
        for (bad, name) in [
            (Water { temperature_c: -2.0, ..good }, "water_temp"),
            // Fahrenheit
            (Water { temperature_c: 68.0, ..good }, "water_temp"),
            (Water { temperature_c: f64::NAN, ..good }, "water_temp"),
            (Water { temperature_sigma_c: -1.0, ..good }, "water_temp_sigma"),
            (Water { salinity_g_per_kg: 46.0, ..good }, "salinity"),
            (Water { receiver_depth_m: Some(-1.0), ..good }, "depth_m"),
            (Water { receiver_depth_m: Some(2001.0), ..good }, "depth_m"),
        ] {
            assert!(
                matches!(bad.sound_speed(), Err(PositioningError::ConfigurationError { ref parameter, .. }) if parameter == name),
                "{bad:?}"
            );
        }
    }

    proptest! {
        /// Two independent formulas agree within the stated error of the formula.
        #[test]
        fn agrees_with_mackenzie(t in 2.0f64..30.0, s in 25.0f64..40.0, depth in 0.0f64..1000.0) {
            let (speed, _) = water(t, s, depth).sound_speed().unwrap();
            prop_assert!((speed - mackenzie(t, s, depth / 2.0)).abs() < MODEL_SIGMA_MPS);
        }

        /// The stated error is the change of the speed when the temperature is off.
        #[test]
        fn uncertainty_covers_the_temperature_error(t in 2.0f64..33.0, s in 0.0f64..45.0) {
            let (speed, sigma) = water(t, s, 0.0).sound_speed().unwrap();
            let (warmer, _) = water(t + 2.0, s, 0.0).sound_speed().unwrap();
            prop_assert!((warmer - speed).abs() <= sigma);
            prop_assert!((1400.0..=1600.0).contains(&speed));
        }
    }
}
