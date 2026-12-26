//! Element sizes of the local mesher: the average size over the whole model and
//! the size each body is meshed at.
//!
//! The average size is the largest extent of the model's bounding box times the
//! solid size fraction (the shell fraction when every body is a shell). When the
//! edges of the model would hold fewer whole elements, in total, than half their
//! count, the size is divided by √2 until they hold at least that many (counting
//! each edge's `round(length/size)`).
//!
//! A body is meshed at its local size when it has one (times the average size
//! when the local size is a multiplier), else at the absolute size when one is
//! set, else — without per-part scaling — at the average size (scaled from the
//! solid fraction to the shell fraction for a shell body). With per-part scaling
//! the body's own diameter times its fraction is used instead, reduced for thin
//! solids and short edges and capped at half the body's median extent.

use cw_brep::BRepBody;
use cw_math::eval::EvalError;

use crate::edgemesh::edge_length;

/// The size settings the mesher reads (fractions of the model diameter).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SizeSettings {
    /// Element size as a fraction of the diameter, for solids.
    pub fraction: f64,
    /// Element size as a fraction of the diameter, for shells.
    pub fraction_in_shells: f64,
    /// Absolute element size; not positive means none.
    pub absolute: f64,
    /// Per-part scaling: each body sized from its own diameter.
    pub part_based: bool,
    /// Whether thin solids get a smaller size (per-part scaling only).
    pub adjust_thin_solids: bool,
    /// Whether the short-edge reduction uses the measured edge factor
    /// (per-part scaling only; the reference default is on).
    pub better_size_adjustment: bool,
}

/// One body as the sizing sees it.
#[derive(Debug, Clone, Copy)]
pub struct SizedBody<'a> {
    /// The B-Rep.
    pub brep: &'a BRepBody,
    /// Whether the body is a shell (a surface body).
    pub shell: bool,
    /// The body's local size; not positive means none.
    pub local: f64,
    /// Whether `local` multiplies the average size rather than giving a length.
    pub local_is_multiplier: bool,
}

/// The lengths of every edge of `brep` that has a curve.
///
/// # Errors
/// Curve evaluation failures.
pub fn edge_lengths(brep: &BRepBody) -> Result<Vec<f64>, EvalError> {
    let mut out = Vec::new();
    for e in brep.edges() {
        let Some(edge) = brep.edge(e) else { continue };
        let Some(curve) = edge.curve.as_ref() else {
            continue;
        };
        let range = edge
            .range
            .unwrap_or_else(|| cw_math::eval::CurveEvaluator::parameter_range(curve));
        out.push(edge_length(curve, range.start, range.end)?);
    }
    Ok(out)
}

/// The largest extent of a box given as `(min, max)` corners.
fn largest_extent(min: [f64; 3], max: [f64; 3]) -> f64 {
    (0..3)
        .map(|i| max[i] - min[i])
        .fold(f64::NEG_INFINITY, f64::max)
}

/// The union box of `bodies`, as `(min, max)` corners.
fn union_box(bodies: &[SizedBody<'_>]) -> ([f64; 3], [f64; 3]) {
    let mut min = [1e40_f64; 3];
    let mut max = [-1e40_f64; 3];
    for b in bodies {
        let bb = b.brep.bounding_box();
        let (lo, hi) = (bb.min, bb.max);
        for (i, (l, h)) in [(lo.x, hi.x), (lo.y, hi.y), (lo.z, hi.z)]
            .into_iter()
            .enumerate()
        {
            min[i] = min[i].min(l);
            max[i] = max[i].max(h);
        }
    }
    (min, max)
}

/// The short-edge reduction of the average size: while the edges hold, in
/// total, fewer whole elements than half their count, divide by √2.
fn reduce_for_short_edges(mut size: f64, lengths: &[f64]) -> f64 {
    if !lengths.iter().any(|&l| l > 0.) || !size.is_normal() || size <= 0.0 {
        return size;
    }
    let half = lengths.len() / 2;
    // The first count truncates; the recounts round.
    let mut count: usize = lengths
        .iter()
        .map(|l| (l / size) as usize)
        .fold(0, usize::saturating_add);
    while count < half && size.is_normal() {
        size /= std::f64::consts::SQRT_2;
        count = lengths
            .iter()
            .map(|l| (l / size + 0.5).floor() as usize)
            .fold(0, usize::saturating_add);
    }
    size
}

/// The average element size over the whole model.
///
/// # Errors
/// Curve evaluation failures while measuring edges.
pub fn average_size(bodies: &[SizedBody<'_>], s: &SizeSettings) -> Result<f64, EvalError> {
    if bodies.is_empty() {
        return Ok(0.0);
    }
    let (min, max) = union_box(bodies);
    let diameter = largest_extent(min, max);
    let any_solid = bodies.iter().any(|b| !b.shell);
    let size = diameter
        * if any_solid {
            s.fraction
        } else {
            s.fraction_in_shells
        };
    let mut lengths = Vec::new();
    for b in bodies {
        lengths.extend(edge_lengths(b.brep)?);
    }
    Ok(reduce_for_short_edges(size, &lengths))
}

/// The thin-solid factor of a body of volume `v` and area `a`:
/// `s = (36π·v²/a³)^(1/6)` (1 for a sphere), the factor `(16 s²)²/3` below
/// 0.25, `s/(1 − s)` below 0.5, else 1. Returns `(factor, s)`.
#[must_use]
pub fn thin_solid_factor(volume: f64, area: f64) -> (f64, f64) {
    let s = (volume * volume * 113.097_335_529_232_55 / (area * area * area)).powf(1.0 / 6.0);
    let f = if s < 0.25 {
        let x = s * 4.0 * s * 4.0;
        x * x / 3.0
    } else if s < 0.5 {
        s / (1.0 - s)
    } else {
        1.0
    };
    (f, s)
}

/// The element size of `body`, given the model's average size `average`.
///
/// # Errors
/// Curve evaluation failures while measuring edges; mass property failures
/// are treated as "no thin-solid adjustment".
pub fn body_size(body: &SizedBody<'_>, average: f64, s: &SizeSettings) -> Result<f64, EvalError> {
    if body.local > 0.0 {
        return Ok(if body.local_is_multiplier {
            average * body.local
        } else {
            body.local
        });
    }
    if s.absolute > 0.0 {
        return Ok(s.absolute);
    }
    if !s.part_based {
        // The shell scaling applies to a shell body with faces.
        if body.shell && !body.brep.faces().is_empty() && s.fraction > 0.0 {
            return Ok(s.fraction_in_shells / s.fraction * average);
        }
        return Ok(average);
    }
    // Per-part scaling.
    let one = [*body];
    let (min, max) = union_box(&one);
    let ext = [max[0] - min[0], max[1] - min[1], max[2] - min[2]];
    let diameter = largest_extent(min, max);
    let mut size = diameter
        * if body.shell {
            s.fraction_in_shells
        } else {
            s.fraction
        };
    let mut better = s.better_size_adjustment;
    if !body.shell
        && s.adjust_thin_solids
        && let (Ok(v), Ok(a)) = (body.brep.volume(1e-6), body.brep.area())
        && v > 0.0
        && a > 0.0
    {
        let (f, sph) = thin_solid_factor(v, a);
        size *= f;
        better = better && sph >= 0.275;
    }
    let lengths = edge_lengths(body.brep)?;
    let n = lengths.len();
    let count = |size: f64| {
        lengths
            .iter()
            .map(|l| (l / size) as usize)
            .fold(0, usize::saturating_add)
    };
    let mut c = count(size);
    while c < n / 2 && size.is_normal() && lengths.iter().any(|&l| l > 0.) {
        let calculated = (c as f64 * 2.0) / n as f64;
        let mut adj = std::f64::consts::FRAC_1_SQRT_2;
        if better {
            adj = calculated.min(0.95);
            if adj <= std::f64::consts::FRAC_1_SQRT_2 {
                adj = std::f64::consts::FRAC_1_SQRT_2;
            }
        }
        size *= adj;
        c = count(size);
    }
    // The median extent caps the size at half of it.
    let mut sorted = ext;
    sorted.sort_by(f64::total_cmp);
    let median = sorted[1];
    if median <= size {
        size = median * 0.5;
    }
    Ok(size)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settings() -> SizeSettings {
        SizeSettings {
            fraction: 0.1,
            fraction_in_shells: 0.1,
            absolute: 0.0,
            part_based: false,
            adjust_thin_solids: false,
            better_size_adjustment: true,
        }
    }

    fn block(x: f64, y: f64, z: f64) -> BRepBody {
        use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::{Point3, Vector3};
        let obb = OrientedBoundingBox3D::create(
            Point3::ORIGIN,
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            x,
            y,
            z,
        )
        .unwrap();
        TemporaryBRepManager::get().create_box(&obb).unwrap()
    }

    #[test]
    fn average_size_is_a_tenth_of_the_largest_extent() {
        // 10 x 4 x 4: size 1. Edges hold 4*10 + 8*4 = 72 elements, over 12/2.
        let b = block(10.0, 4.0, 4.0);
        let body = SizedBody {
            brep: &b,
            shell: false,
            local: 0.0,
            local_is_multiplier: false,
        };
        let a = average_size(&[body], &settings()).unwrap();
        assert!((a - 1.0).abs() < 1e-12, "{a}");
        assert!((body_size(&body, a, &settings()).unwrap() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn degenerate_edges_do_not_loop_or_overflow() {
        assert_eq!(reduce_for_short_edges(1., &[0., 0.]), 1.);
        assert_eq!(reduce_for_short_edges(1e-30, &[1., 2.]), 1e-30);
    }

    #[test]
    fn short_edges_shrink_the_average_size() {
        // A 10 x 0.5 x 0.5 bar at fraction 0.1: size 1. The four long edges hold
        // 40 elements, the eight short ones none: 40 >= 6, no change. At fraction
        // 1 (size 10): 4 elements < 6, so divide by sqrt 2 until round(len/size)
        // sums to 6: 10/sqrt2 = 7.07 gives 4*round(1.41) = 4; 5 gives 4*2 = 8.
        let b = block(10.0, 0.5, 0.5);
        let body = SizedBody {
            brep: &b,
            shell: false,
            local: 0.0,
            local_is_multiplier: false,
        };
        let mut s = settings();
        s.fraction = 1.0;
        let a = average_size(&[body], &s).unwrap();
        assert!((a - 5.0).abs() < 1e-9, "{a}");
    }

    #[test]
    fn local_and_absolute_sizes_win() {
        let b = block(10.0, 4.0, 4.0);
        let mut body = SizedBody {
            brep: &b,
            shell: false,
            local: 0.3,
            local_is_multiplier: false,
        };
        let mut s = settings();
        s.absolute = 2.0;
        assert_eq!(body_size(&body, 1.0, &s).unwrap(), 0.3);
        body.local_is_multiplier = true;
        assert_eq!(body_size(&body, 4.0, &s).unwrap(), 4.0 * 0.3);
        body.local = 0.0;
        assert_eq!(body_size(&body, 4.0, &s).unwrap(), 2.0);
    }

    #[test]
    fn per_part_size_is_capped_by_the_median_extent() {
        // 10 x 4 x 1 with fraction 0.5: size 5; median extent 4 <= 5, so 2.
        let b = block(10.0, 4.0, 1.0);
        let body = SizedBody {
            brep: &b,
            shell: false,
            local: 0.0,
            local_is_multiplier: false,
        };
        let mut s = settings();
        s.part_based = true;
        s.fraction = 0.5;
        let size = body_size(&body, 1.0, &s).unwrap();
        assert!((size - 2.0).abs() < 1e-12, "{size}");
    }

    #[test]
    fn thin_solid_factor_matches_its_formula() {
        // A unit sphere: s = 1, no change.
        let v = 4.0 / 3.0 * std::f64::consts::PI;
        let a = 4.0 * std::f64::consts::PI;
        let (f, s) = thin_solid_factor(v, a);
        assert!((s - 1.0).abs() < 1e-12);
        assert_eq!(f, 1.0);
        // A 10 x 10 x 0.1 plate: v = 10, a = 204; s = (36 pi 100 / 204^3)^(1/6).
        let (f, s) = thin_solid_factor(10.0, 204.0);
        let want_s = (36.0 * std::f64::consts::PI * 100.0 / 204f64.powi(3)).powf(1.0 / 6.0);
        assert!((s - want_s).abs() < 1e-12);
        assert!((f - want_s / (1.0 - want_s)).abs() < 1e-12);
    }

    #[test]
    fn recorded_block_mesh() {
        // The reference meshed a 10 x 2 x 1 block (solid, fraction 0.1) into a
        // grid of 11 x 3 x 2 = 66 nodes and 120 tetrahedra, and logged the
        // body's thin ratio as 0.746. It meshed it as an extrusion, so only
        // the size and the per-edge counts are compared here.
        let b = block(10.0, 2.0, 1.0);
        let body = SizedBody {
            brep: &b,
            shell: false,
            local: 0.0,
            local_is_multiplier: false,
        };
        let a = average_size(&[body], &settings()).unwrap();
        assert!((a - 1.0).abs() < 1e-12, "{a}");
        let h = body_size(&body, a, &settings()).unwrap();
        let mut counts: Vec<usize> = edge_lengths(&b)
            .unwrap()
            .iter()
            .map(|l| ((l / h + 0.5).floor() as usize).max(1))
            .collect();
        counts.sort_unstable();
        assert_eq!(counts, [1, 1, 1, 1, 2, 2, 2, 2, 10, 10, 10, 10]);
        let (_, ratio) = thin_solid_factor(20.0, 64.0);
        assert_eq!((ratio * 1000.0).round(), 746.0);
    }
}
