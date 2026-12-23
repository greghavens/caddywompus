//! The geometry a design-rule finding carries: its marker polygons, the rule type
//! numbers, and the signature key computed from them.
//!
//! # Rule types
//!
//! Every finding has a rule type number, the index into [`RULE_TYPES`]; the number
//! is the error's `code`.
//!
//! # Marker polygons
//!
//! A finding holds one or more closed polygons marking the offending region. A
//! polygon is a list of integer vertices without the closing repeat of the first.
//! Round copper is turned into a polygon by [`circle`]: a regular polygon
//! circumscribing the circle, with a vertex count that grows with the radius so the
//! largest gap between polygon and circle stays within a tolerance.
//!
//! # Signature
//!
//! The signature is `type,layer,key`, the key a 64-bit value printed as 16
//! lower-case hexadecimal digits. The key folds every vertex of every marker polygon,
//! in order, into a 64-bit accumulator: for each vertex the accumulator is rotated
//! left by 8 bits and xor-ed with the sign-extended y, then rotated again and
//! xor-ed with the sign-extended x. A non-zero sub-index then mixes in
//! `(sub + 1) · 0x9E3779B97F4A7C15`. The location reported for a finding is the
//! centre of the bounding box of its polygons.

/// The rule type names, indexed by rule type number.
pub const RULE_TYPES: [&str; 37] = [
    "",
    "Drill Size",
    "Drill Clearance",
    "Copper Width",
    "Board Outline Clearance",
    "Copper Clearance",
    "Copper - Restrict Clearance",
    "Component Exclude Clearance",
    "Acute Angle",
    "Off Grid",
    "Wire Style",
    "No Vector Font",
    "No real Vector Font",
    "Layer Abuse",
    "Layer Setup",
    "Blind (micro) Via Ratio",
    "Micro Via Size",
    "Invalid Polygon",
    "Soldermask - Silkscreen Clearance",
    "Overlap",
    "Clearance (polygons with same rank)",
    "Air Wire",
    "Unconnected Lines",
    "Wire Stub",
    "Polygon Layer",
    "Polygon Signal",
    "Polygon Stale Fill",
    "Matched Signal Lengths",
    "Via - Restrict Clearance",
    "Teardrop",
    "Annular Ring",
    "Solder Mask",
    "Stencil",
    "Annular Ring Warning",
    "Solder Mask Warning",
    "Stencil Warning",
    "",
];

/// Rule type numbers used by the checks.
pub mod rule {
    /// Drill below the minimum.
    pub const DRILL_SIZE: i32 = 1;
    /// Drills too close.
    pub const DRILL_CLEARANCE: i32 = 2;
    /// Copper narrower than the minimum.
    pub const COPPER_WIDTH: i32 = 3;
    /// Copper too close to the board outline.
    pub const BOARD_OUTLINE_CLEARANCE: i32 = 4;
    /// Copper of two signals too close.
    pub const COPPER_CLEARANCE: i32 = 5;
    /// Copper of two signals touching.
    pub const OVERLAP: i32 = 19;
    /// An unrouted connection.
    pub const AIR_WIRE: i32 = 21;
}

/// Rounds half away from zero to an integer.
#[must_use]
pub fn round_half_away(v: f64) -> i32 {
    // Geometry values stay well inside i32.
    #[allow(clippy::cast_possible_truncation)]
    let r = if v >= 0.0 {
        (v + 0.5).floor()
    } else {
        (v - 0.5).ceil()
    } as i32;
    r
}

/// The relative deviation table: entry n is `1/cos(π/n) − 1`, the outward gap of a
/// regular n-gon circumscribing a unit circle.
fn deviation(n: i32) -> f64 {
    1.0 / (std::f64::consts::PI / f64::from(n)).cos() - 1.0
}

/// The vertex count for a circle of `radius`: the smallest n in 8..=256 whose
/// relative gap is within `tolerance / radius` (8 when the radius is not positive
/// or even an octagon is close enough). Tolerance selectors: −4 → 1600, −3 and −2
/// → 16000, any other negative → 320 internal units; a value t ≥ 0 asks for a
/// relative gap of 1/(2t).
#[must_use]
pub fn segment_count(radius: f64, selector: i32) -> i32 {
    let (num, r) = if selector < 0 {
        let num = match selector {
            -4 => 1600.0,
            -3 | -2 => 16000.0,
            _ => 320.0,
        };
        (num, radius)
    } else {
        (1.0, f64::from(selector) * 2.0)
    };
    if r <= 0.0 || deviation(8) < num / r {
        return 8;
    }
    let (mut lo, mut hi) = (8, 256);
    while hi - lo > 1 {
        let mid = (hi + lo) / 2;
        if deviation(mid) <= num / r {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    hi
}

/// The polygon of a circle of diameter `d` (at least 4) centred on (cx, cy): 4q
/// vertices with q = 2·⌊(n − 1)/8⌋ + 2 for the segment count n (rounded up to a
/// multiple of `multiple` first when that is non-zero). The polygon circumscribes the
/// circle; its first vertex lies half a step after `start` radians and the vertices
/// are listed in the order the four quarter-turn copies are written.
#[must_use]
pub fn circle(
    cx: i32,
    cy: i32,
    d: i32,
    selector: i32,
    start: f64,
    multiple: i32,
) -> Vec<(i32, i32)> {
    let d = d.max(4);
    let mut n = segment_count(f64::from(d / 2), selector);
    if multiple != 0 {
        n = (n - 1) - (n - 1) % multiple + multiple;
    }
    let q = ((n - 1) / 8) * 2 + 2;
    let total = q * 4;
    let step = std::f64::consts::TAU / f64::from(total);
    let half = step * 0.5;
    let r = (f64::from(d) * 0.5) / half.cos();
    let mut a = start + half;
    // Every slot is written by the loop below.
    #[allow(clippy::cast_sign_loss)]
    let mut out = vec![(0, 0); total as usize];
    #[allow(clippy::cast_sign_loss)]
    let at = |i: i32| (i - 1) as usize;
    for k in 0..q {
        let x = round_half_away(a.cos() * r);
        let y = round_half_away(a.sin() * r);
        a += step;
        let i = total - k;
        out[at(i)] = (cx + x, cy + y);
        out[at(i - q)] = (cx - y, cy + x);
        out[at(i - 2 * q)] = (cx - x, cy - y);
        out[at(q - k)] = (cx + y, cy - x);
    }
    out
}

/// The marker polygons of an object's outline pieces, in order: a contour is its
/// vertices; an exact disc is stored as its centre (with its radius beside it),
/// so it marks and signs by its centre alone; an exact round-ended line likewise
/// by its two ends (its width beside them). The design-rule check asks for
/// outlines without exact records, so its markers are contours.
#[must_use]
pub fn marker_polygons(pieces: &[crate::outline::Piece]) -> Vec<Vec<(i32, i32)>> {
    pieces
        .iter()
        .map(|p| match p {
            crate::outline::Piece::Contour(c) => c.points.clone(),
            crate::outline::Piece::Disc { centre, .. } => vec![*centre],
            crate::outline::Piece::Stadium { start, end, .. } => vec![*start, *end],
        })
        .collect()
}

/// The outline flags the design-rule check asks for: contours (no exact discs) at
/// the finest tolerance.
pub const DRC_OUTLINE_FLAGS: u32 = 2;

/// The signature key of a finding's polygons and sub-index.
#[must_use]
pub fn signature_key(polygons: &[Vec<(i32, i32)>], sub: i16) -> u64 {
    let mut h: u64 = 0;
    for poly in polygons {
        for &(x, y) in poly {
            // Sign extension to 64 bits, then the bit pattern.
            #[allow(clippy::cast_sign_loss)]
            {
                h = (i64::from(y) as u64) ^ h.rotate_left(8);
                h = (i64::from(x) as u64) ^ h.rotate_left(8);
            }
        }
    }
    if sub != 0 {
        #[allow(clippy::cast_sign_loss)]
        let s = (i64::from(sub) + 1) as u64;
        h ^= s.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    }
    h
}

/// The signature text: `type,layer,key`.
#[must_use]
pub fn signature(type_number: i32, layer: u16, polygons: &[Vec<(i32, i32)>], sub: i16) -> String {
    format!(
        "{type_number},{layer},{:016x}",
        signature_key(polygons, sub)
    )
}

/// The bounding box (min x, min y, max x, max y) of a finding's polygons.
#[must_use]
pub fn bounds(polygons: &[Vec<(i32, i32)>]) -> Option<(i32, i32, i32, i32)> {
    let mut it = polygons.iter().flatten();
    let &(x, y) = it.next()?;
    Some(it.fold((x, y, x, y), |(a, b, c, d), &(x, y)| {
        (a.min(x), b.min(y), c.max(x), d.max(y))
    }))
}

/// The reported location: the centre of the bounding box.
#[must_use]
pub fn centre(polygons: &[Vec<(i32, i32)>]) -> (i32, i32) {
    bounds(polygons).map_or((0, 0), |(a, b, c, d)| {
        let mid = |p: i32, q: i32| i32::try_from((i64::from(p) + i64::from(q)) / 2).unwrap_or(0);
        (mid(a, c), mid(b, d))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rule_type_numbers_index_the_name_table() {
        assert_eq!(RULE_TYPES[rule::DRILL_SIZE as usize], "Drill Size");
        assert_eq!(RULE_TYPES[rule::COPPER_WIDTH as usize], "Copper Width");
        assert_eq!(
            RULE_TYPES[rule::COPPER_CLEARANCE as usize],
            "Copper Clearance"
        );
        assert_eq!(RULE_TYPES[rule::OVERLAP as usize], "Overlap");
        assert_eq!(RULE_TYPES[rule::AIR_WIRE as usize], "Air Wire");
    }

    #[test]
    fn segment_counts_grow_with_the_radius() {
        assert_eq!(segment_count(0.0, -1), 8);
        assert_eq!(segment_count(100.0, -1), 8, "an octagon is close enough");
        // A 1 mm radius at 320 units of tolerance: 1/cos(π/n) − 1 ≤ 0.001 → n ≥ 71.
        assert_eq!(segment_count(320_000.0, -1), 71);
        assert_eq!(segment_count(1e12, -1), 256);
    }

    #[test]
    fn circles_are_regular_and_circumscribed() {
        let p = circle(0, 0, 640_000, -1, 0.0, 0);
        // n = 71 → q = 2·8 + 2 = 18 → 72 vertices.
        assert_eq!(p.len(), 72);
        let r = 320_000.0 / (std::f64::consts::PI / 72.0).cos();
        for &(x, y) in &p {
            assert!((f64::from(x).hypot(f64::from(y)) - r).abs() < 1.0);
        }
        // Quarter-turn symmetry of the written copies.
        let q = 18;
        assert_eq!(p[q - 1].0, p[71].1);
        // Small circles are octagons with q = 2.
        assert_eq!(circle(5, 5, 2, -1, 0.0, 0).len(), 8);
    }

    #[test]
    fn the_key_folds_y_then_x_with_byte_rotations() {
        let one = vec![vec![(1, 2)]];
        assert_eq!(signature_key(&one, 0), (2u64.rotate_left(8)) ^ 1);
        let neg = vec![vec![(-1, 0)]];
        assert_eq!(signature_key(&neg, 0), u64::MAX);
        assert_eq!(
            signature_key(&[], 1),
            2u64.wrapping_mul(0x9E37_79B9_7F4A_7C15)
        );
        assert_eq!(signature(5, 1, &one, 0), "5,1,0000000000000201");
    }

    #[test]
    fn the_location_is_the_box_centre() {
        let polys = vec![vec![(0, 0), (10, 0), (10, 4)], vec![(-2, 8)]];
        assert_eq!(bounds(&polys), Some((-2, 0, 10, 8)));
        assert_eq!(centre(&polys), (4, 4));
    }

    #[test]
    fn markers_are_contour_vertices_and_disc_centres() {
        use crate::outline::{Contour, Piece};
        let pieces = vec![
            Piece::Contour(Contour::close(vec![(0, 0), (10, 0), (10, 10)])),
            Piece::Disc {
                centre: (5, 6),
                radius: 3,
            },
        ];
        let m = marker_polygons(&pieces);
        assert_eq!(m, vec![vec![(0, 0), (10, 0), (10, 10)], vec![(5, 6)]]);
        // The disc folds its centre into the key after the triangle.
        let tri = signature_key(&m[..1], 0);
        let mut h = tri;
        h = 6 ^ h.rotate_left(8);
        h = 5 ^ h.rotate_left(8);
        assert_eq!(signature_key(&m, 0), h);
    }
}
