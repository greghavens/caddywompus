//! Pocket recognition (`RecognizedPocket`, `RecognizedPocketInput`, `RecognizedPockets`).
//!
//! Recognition looks along attack vectors: tool-axis directions pointing from the holder to
//! the cutting tip, into the material where pocket floors lie. When an input has no attack
//! vectors they are filled in from the body: the distinct face directions, kept once each
//! when every component is equal within 1e-12, in ascending (x, y, z) order. Vectors given by
//! the caller are used as they are, one recognition per vector, after normalisation.

use std::cmp::Ordering;

use cw_math::Vector3;

/// Component tolerance of the automatic attack-vector set.
pub const DIRECTION_TOLERANCE: f64 = 1e-12;

/// The ordering of the automatic attack-vector set: lexicographic on x, then y, then z, two
/// components counting as equal when they differ by less than 1e-12.
#[must_use]
pub fn compare_directions(a: &Vector3, b: &Vector3) -> Ordering {
    for (p, q) in [(a.x, b.x), (a.y, b.y), (a.z, b.z)] {
        if (p - q).abs() < DIRECTION_TOLERANCE {
            continue;
        }
        return if p < q {
            Ordering::Less
        } else {
            Ordering::Greater
        };
    }
    Ordering::Equal
}

/// Inserts each direction into an ordered set under [`compare_directions`]: directions equal
/// to one already in the set are dropped (the first one is kept). Opposite directions are
/// distinct.
#[must_use]
pub fn distinct_directions(directions: impl IntoIterator<Item = Vector3>) -> Vec<Vector3> {
    let mut set: Vec<Vector3> = Vec::new();
    for d in directions {
        match set.binary_search_by(|probe| compare_directions(probe, &d)) {
            Ok(_) => {}
            Err(at) => set.insert(at, d),
        }
    }
    set
}

/// A normalised copy of a vector; a zero vector stays zero (it is not rejected).
#[must_use]
pub fn normalize_or_keep(v: Vector3) -> Vector3 {
    let len = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
    if len > 0.0 {
        Vector3::new(v.x / len, v.y / len, v.z / len)
    } else {
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn automatic_directions_are_sorted_and_merged_within_tolerance() {
        let v = Vector3::new;
        let set = distinct_directions([
            v(0.0, 0.0, 1.0),
            v(0.0, 0.0, -1.0),
            v(1.0, 0.0, 0.0),
            v(0.0, 0.0, 1.0 + 5e-13),
            v(-1.0, 0.0, 0.0),
            v(0.0, 2e-12, 1.0),
        ]);
        assert_eq!(
            set,
            vec![
                v(-1.0, 0.0, 0.0),
                v(0.0, 0.0, -1.0),
                v(0.0, 0.0, 1.0),
                v(0.0, 2e-12, 1.0),
                v(1.0, 0.0, 0.0),
            ]
        );
        assert_eq!(
            compare_directions(&v(0.0, 0.0, 1.0), &v(9e-13, 0.0, 1.0)),
            Ordering::Equal
        );
    }

    #[test]
    fn normalisation_keeps_zero_vectors() {
        let n = normalize_or_keep(Vector3::new(0.0, 3.0, 4.0));
        assert!((n.y - 0.6).abs() < 1e-15 && (n.z - 0.8).abs() < 1e-15);
        assert_eq!(
            normalize_or_keep(Vector3::new(0.0, 0.0, 0.0)),
            Vector3::new(0.0, 0.0, 0.0)
        );
    }
}
