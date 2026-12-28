//! WGS84 conversions between geodetic positions and a local tangent frame.
//!
//! The local frame is East-North-Down with its origin at the reference position
//! **on the water surface**. The conversion goes through Earth-centred
//! coordinates, so distances in the local frame are true straight-line distances
//! at any latitude and range.
//!
//! Depth is measured from the surface, which curves away from the tangent plane:
//! 5 km from the origin the surface is 2 m below it. `down` and `depth` are
//! therefore only equal at the origin; see [`down_from_depth`].

use crate::GeodeticPosition;
use nalgebra::{Matrix3, Vector3};

/// WGS84 semi-major axis in metres.
const SEMI_MAJOR_M: f64 = 6_378_137.0;
/// WGS84 flattening.
const FLATTENING: f64 = 1.0 / 298.257_223_563;
/// WGS84 first eccentricity squared.
const ECCENTRICITY_SQ: f64 = FLATTENING * (2.0 - FLATTENING);
/// Mean Earth radius in metres.
pub const MEAN_EARTH_RADIUS_M: f64 = 6_371_008.8;

fn to_ecef(position: &GeodeticPosition) -> Vector3<f64> {
    let (sin_lat, cos_lat) = position.latitude.to_radians().sin_cos();
    let (sin_lon, cos_lon) = position.longitude.to_radians().sin_cos();
    let height = -position.depth;
    let normal = SEMI_MAJOR_M / (1.0 - ECCENTRICITY_SQ * sin_lat * sin_lat).sqrt();
    Vector3::new(
        (normal + height) * cos_lat * cos_lon,
        (normal + height) * cos_lat * sin_lon,
        (normal * (1.0 - ECCENTRICITY_SQ) + height) * sin_lat,
    )
}

fn from_ecef(ecef: &Vector3<f64>) -> GeodeticPosition {
    let horizontal = ecef.x.hypot(ecef.y);
    // Fixed-point iteration for the latitude. It gains more than two digits per
    // step near the surface, so this reaches f64 precision.
    let mut latitude = ecef.z.atan2(horizontal * (1.0 - ECCENTRICITY_SQ));
    let mut normal = SEMI_MAJOR_M;
    for _ in 0..8 {
        let sin_lat = latitude.sin();
        normal = SEMI_MAJOR_M / (1.0 - ECCENTRICITY_SQ * sin_lat * sin_lat).sqrt();
        latitude = (ecef.z + ECCENTRICITY_SQ * normal * sin_lat).atan2(horizontal);
    }
    let (sin_lat, cos_lat) = latitude.sin_cos();
    // This form is well conditioned everywhere, including at the poles.
    let height = horizontal * cos_lat + ecef.z * sin_lat - SEMI_MAJOR_M * SEMI_MAJOR_M / normal;
    GeodeticPosition {
        latitude: latitude.to_degrees(),
        longitude: ecef.y.atan2(ecef.x).to_degrees(),
        depth: -height,
    }
}

/// Rotation from Earth-centred axes to East-North-Down at the reference.
fn rotation(reference: &GeodeticPosition) -> Matrix3<f64> {
    let (sin_lat, cos_lat) = reference.latitude.to_radians().sin_cos();
    let (sin_lon, cos_lon) = reference.longitude.to_radians().sin_cos();
    Matrix3::new(
        -sin_lon, cos_lon, 0.0,
        -sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat,
        -cos_lat * cos_lon, -cos_lat * sin_lon, -sin_lat,
    )
}

fn on_surface(reference: &GeodeticPosition) -> GeodeticPosition {
    GeodeticPosition { depth: 0.0, ..*reference }
}

/// Convert a position to East-North-Down metres relative to the surface point
/// above `reference`. The depth of `reference` is ignored.
pub fn geodetic_to_local(position: &GeodeticPosition, reference: &GeodeticPosition) -> Vector3<f64> {
    rotation(reference) * (to_ecef(position) - to_ecef(&on_surface(reference)))
}

/// Inverse of [`geodetic_to_local`].
pub fn local_to_geodetic(local: &Vector3<f64>, reference: &GeodeticPosition) -> GeodeticPosition {
    from_ecef(&(to_ecef(&on_surface(reference)) + rotation(reference).transpose() * local))
}

/// Straight-line distance between two positions in metres.
pub fn slant_range_m(a: &GeodeticPosition, b: &GeodeticPosition) -> f64 {
    (to_ecef(a) - to_ecef(b)).norm()
}

/// Local `down` coordinate of a point at `depth`, `east` and `north` metres away
/// from the reference. Accurate to a few centimetres within 5 km.
pub fn down_from_depth(east: f64, north: f64, depth: f64) -> f64 {
    depth + (east * east + north * north) / (2.0 * MEAN_EARTH_RADIUS_M)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn at(latitude: f64, longitude: f64, depth: f64) -> GeodeticPosition {
        GeodeticPosition { latitude, longitude, depth }
    }

    #[test]
    fn reference_point_values() {
        // One degree of latitude is 110 574 m at the equator and 111 694 m at
        // the pole (standard WGS84 figures). A 0.001 degree step is 1/1000 of it.
        let equator = geodetic_to_local(&at(0.001, 0.0, 0.0), &at(0.0, 0.0, 0.0));
        assert!((equator.y - 110.574).abs() < 0.001, "{equator}");
        let pole = geodetic_to_local(&at(89.999, 0.0, 0.0), &at(90.0, 0.0, 0.0));
        assert!((pole.norm() - 111.694).abs() < 0.001, "{pole}");
        // One degree of longitude at the equator is 111 319.49 m.
        let east = geodetic_to_local(&at(0.0, 0.001, 0.0), &at(0.0, 0.0, 0.0));
        assert!((east.x - 111.319).abs() < 0.001, "{east}");
    }

    #[test]
    fn axes_point_east_north_down() {
        let reference = at(-35.0, 150.0, 40.0);
        let below = geodetic_to_local(&at(-35.0, 150.0, 25.0), &reference);
        assert!((below - Vector3::new(0.0, 0.0, 25.0)).norm() < 1e-6, "{below}");
        assert!(geodetic_to_local(&at(-35.0, 150.01, 0.0), &reference).x > 900.0);
        assert!(geodetic_to_local(&at(-34.99, 150.0, 0.0), &reference).y > 1100.0);
    }

    #[test]
    fn crosses_the_antimeridian() {
        let local = geodetic_to_local(&at(0.0, -179.9995, 0.0), &at(0.0, 179.9995, 0.0));
        assert!((local.x - 111.319).abs() < 0.001, "{local}");
    }

    proptest! {
        #[test]
        fn round_trip_returns_the_position(
            lat in -89.0f64..89.0, lon in -179.0f64..179.0, depth in 0.0f64..1000.0,
            east in -5000.0f64..5000.0, north in -5000.0f64..5000.0, down in 0.0f64..1000.0,
        ) {
            let reference = at(lat, lon, depth);
            let local = Vector3::new(east, north, down);
            let back = geodetic_to_local(&local_to_geodetic(&local, &reference), &reference);
            // f64 resolves about 1 nm at the scale of the Earth's radius
            prop_assert!((back - local).norm() < 1e-6, "{local} -> {back}");
        }

        #[test]
        fn local_distance_is_the_slant_range(
            lat in -85.0f64..85.0, dlat in -0.04f64..0.04, dlon in -0.04f64..0.04,
            d1 in 0.0f64..500.0, d2 in 0.0f64..500.0,
        ) {
            let (a, b) = (at(lat, 10.0, d1), at(lat + dlat, 10.0 + dlon, d2));
            let local = geodetic_to_local(&b, &a) - geodetic_to_local(&a, &a);
            prop_assert!((local.norm() - slant_range_m(&a, &b)).abs() < 1e-6);
            prop_assert!((slant_range_m(&a, &b) - slant_range_m(&b, &a)).abs() < 1e-9);
        }

        #[test]
        fn down_from_depth_follows_the_surface(
            lat in -80.0f64..80.0, bearing in 0.0f64..std::f64::consts::TAU, distance in 0.0f64..5000.0,
            depth in 0.0f64..500.0,
        ) {
            let reference = at(lat, 20.0, 0.0);
            let (east, north) = (distance * bearing.sin(), distance * bearing.cos());
            let down = down_from_depth(east, north, depth);
            let back = local_to_geodetic(&Vector3::new(east, north, down), &reference);
            // The Earth's radius varies by 0.7 % with latitude and direction,
            // which is 1.3 cm of the 2 m drop at 5 km.
            prop_assert!((back.depth - depth).abs() < 0.02, "{} vs {depth}", back.depth);
        }
    }
}
