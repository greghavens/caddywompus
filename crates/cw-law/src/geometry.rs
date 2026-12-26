//! What the curve and surface items of a law answer: points and derivatives of the geometry
//! they hold, as the kernel's curve and surface items work them out.
//!
//! - **Curve item, point or derivative:** derivative 0 is the curve's point by the kernel's
//!   position evaluator; derivatives 1 and 2 come from its evaluator with derivatives, looked
//!   at from below for side `-1`, from above for side `1` and from the curve's own choice
//!   otherwise. Any other derivative is the kernel's error 96030.
//! - **Curvature of a path item:** for a curve, the length of the curve's curvature vector;
//!   a parameter curve has none (error 96060).
//! - **Surface item:** the point and the first and second derivatives by the kernel's shorter
//!   surface evaluator.
//! - **Curvatures of a surface item:** from the principal curvatures `k₁`, `k₂` at the point:
//!   Gaussian `k₁·k₂`, mean `(k₁ + k₂)·0.5`, greatest `k₁` when `k₁ > k₂` else `k₂`, least
//!   `k₁` when `k₁ < k₂` else `k₂`.
//! - **Spline position of a surface item:** only a spline surface has one (else error 95049).

use cw_geom::kernel::curve::KernelCurve;
use cw_geom::kernel::surface::{KernelSurface, SurfaceDerivs};

use crate::data::{DataKind, Geometry, LawData};
use crate::problem::{LawError, Result};

/// The kernel's error for a curve it cannot evaluate to the derivatives asked for.
const CURVE_NOT_EVALUATED: LawError = LawError::Hard(0x109a6);
/// The kernel's error for a derivative a curve item does not give.
const BAD_DERIVATIVE: LawError = LawError::Hard(0x1771e);
/// The kernel's error for the spline position of a surface that is not a spline.
const NOT_A_SPLINE: LawError = LawError::Hard(0x17749);
/// The surface evaluator's failure (the kernel stops with an error there).
const SURFACE_NOT_EVALUATED: LawError = LawError::Crash("a surface evaluated where it cannot be");

fn curve_of(item: &LawData) -> Result<&KernelCurve> {
    match item.geometry() {
        Some(Geometry::Curve(c)) => Ok(c),
        _ => Err(LawError::Crash(
            "a curve item without its curve is evaluated",
        )),
    }
}

fn surface_of(item: &LawData) -> Result<KernelSurface<'_>> {
    match item.geometry() {
        Some(Geometry::Surface(s)) => Ok(KernelSurface::from_surface(s)),
        _ => Err(LawError::Crash(
            "a surface item without its surface is evaluated",
        )),
    }
}

/// The point (`which` 0) or derivative `which` (1 or 2) of a curve item at `t`, from `side`.
pub(crate) fn curve_eval(item: &LawData, t: f64, which: i32, side: i32) -> Result<[f64; 3]> {
    if item.kind() == DataKind::Wire {
        let (edge, local) = item.wire_edge(t)?;
        if !(0..=2).contains(&which) {
            return Err(LawError::Hard(0x1771f));
        }
        let v = edge
            .curve
            .evaluate(local, which as usize, 0)
            .ok_or(CURVE_NOT_EVALUATED)?;
        if which == 0 {
            return Ok(v.point);
        }
        let mut d = *v
            .derivs
            .get(which as usize - 1)
            .ok_or(CURVE_NOT_EVALUATED)?;
        for _ in 0..which {
            d = d.map(|x| x * edge.scale);
        }
        return Ok(d);
    }
    let curve = curve_of(item)?;
    match which {
        0 => curve.eval_position(t).ok_or(CURVE_NOT_EVALUATED),
        1 | 2 => {
            let side = match side {
                -1 => -1,
                1 => 1,
                _ => 0,
            };
            let nd = usize::from(which == 2) + 1;
            let d = curve.evaluate(t, nd, side).ok_or(CURVE_NOT_EVALUATED)?;
            d.derivs.get(nd - 1).copied().ok_or(CURVE_NOT_EVALUATED)
        }
        _ => Err(BAD_DERIVATIVE),
    }
}

/// A curve item's foot or length that is not worked out for its curve yet.
const CURVE_UNPORTED: LawError =
    LawError::Unported("the foot of a perpendicular or a length on this kind of curve");

/// The parameter `len` along a curve item's curve from `start`.
pub(crate) fn curve_length_param(item: &LawData, start: f64, len: f64) -> Result<f64> {
    let (t, _) = curve_of(item)?
        .length_param(start, len)
        .ok_or(CURVE_UNPORTED)?;
    Ok(t)
}

/// The parameter of the foot of the perpendicular from `pos` to a curve item's curve (near
/// the parameter `guess` when given).
pub(crate) fn curve_point_perp(item: &LawData, pos: [f64; 3], guess: Option<f64>) -> Result<f64> {
    Ok(curve_of(item)?
        .point_perp(pos, guess)
        .ok_or(CURVE_UNPORTED)?
        .param)
}

/// The kernel's interval of a law interval.
fn kernel_interval(i: crate::interval::Interval) -> cw_geom::kernel::interval::Interval {
    use crate::interval::Bound;
    use cw_geom::kernel::interval::Bounds;
    cw_geom::kernel::interval::Interval {
        lo: i.low,
        hi: i.high,
        bounds: match i.bound {
            Bound::Finite => Bounds::Both,
            Bound::Below => Bounds::Below,
            Bound::Above => Bounds::Above,
            Bound::Infinite => Bounds::Neither,
        },
    }
}

/// Brings one parameter of a foot into the item's interval `within`: a parameter outside it
/// (by more than the absolute resolution) on a periodic direction is moved by the surface's
/// whole parameter range towards it, and kept so when that lands inside; otherwise it is held
/// to the interval's ends.
fn into_item_range(
    t: &mut f64,
    within: crate::interval::Interval,
    periodic: bool,
    range: &cw_geom::kernel::interval::Interval,
) {
    let k = kernel_interval(within);
    if k.contains(*t, crate::interval::RESABS) {
        return;
    }
    if periodic {
        let moved = if k.lo <= *t {
            if k.hi <= *t && *t != k.hi {
                *t - range.length()
            } else {
                *t
            }
        } else {
            range.length() + *t
        };
        if k.contains(moved, crate::interval::RESABS) {
            *t = moved;
            return;
        }
    }
    if *t < k.lo {
        *t = k.lo;
    }
    if k.hi < *t {
        *t = k.hi;
    }
}

/// The parameters of the foot of the perpendicular from `pos` to a surface item's surface:
/// near `guess` when given, otherwise brought into the item's parameter intervals.
pub(crate) fn surface_point_perp(
    item: &LawData,
    pos: [f64; 3],
    guess: Option<[f64; 2]>,
) -> Result<[f64; 2]> {
    let s = surface_of(item)?;
    let mut uv = match s {
        KernelSurface::Spline { .. } => {
            return Err(LawError::Unported(
                "the foot of a perpendicular on a spline surface",
            ));
        }
        KernelSurface::Plane { .. } => s.param(pos, None),
        _ => {
            let (foot, _) = s.point_perp(pos, guess).ok_or(SURFACE_NOT_EVALUATED)?;
            s.param(foot, guess)
        }
    };
    if guess.is_none() {
        let (mut u, mut v) = (uv[0], uv[1]);
        into_item_range(
            &mut u,
            item.surface_range(0),
            s.periodic_u(),
            &s.param_range_u(),
        );
        into_item_range(
            &mut v,
            item.surface_range(1),
            s.periodic_v(),
            &s.param_range_v(),
        );
        uv = [u, v];
    }
    Ok(uv)
}

/// Parameter curves have two coordinates and support derivatives through order two.
pub(crate) fn pcurve_eval(item: &LawData, t: f64, order: i32) -> Result<[f64; 2]> {
    if !(0..=2).contains(&order) {
        return Err(LawError::Hard(0x1773c));
    }
    let Some(Geometry::Pcurve(curve)) = item.geometry() else {
        return Err(LawError::Crash("a parameter curve item has no curve"));
    };
    let order = order as usize;
    let [u, v, _] = curve.eval_at(t, order)[order];
    Ok([u, v])
}

/// The kernel's error for the curvature of a parameter curve.
const NO_PCURVE_CURVATURE: LawError = LawError::Hard(0x1773c);

/// The curvature of a path item at `t`.
pub(crate) fn path_curvature(item: &LawData, t: f64) -> Result<f64> {
    let k = match item.kind() {
        DataKind::Pcurve => return Err(NO_PCURVE_CURVATURE),
        DataKind::Wire => {
            let (edge, local) = item.wire_edge(t)?;
            edge.curve.eval_curvature(local)
        }
        _ => curve_of(item)?.eval_curvature(t),
    };
    Ok((k[0] * k[0] + k[1] * k[1] + k[2] * k[2]).sqrt())
}

/// The point and the first and second derivatives of a surface item at `uv`.
pub(crate) fn surface_eval(item: &LawData, uv: [f64; 2]) -> Result<SurfaceDerivs> {
    surface_of(item)?.eval(uv, 2).ok_or(SURFACE_NOT_EVALUATED)
}

/// Which curvature of a surface a law asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SurfaceCurvature {
    Gaussian,
    Mean,
    Max,
    Min,
}

/// A curvature of a surface item at `uv`.
pub(crate) fn surface_curvature(
    item: &LawData,
    uv: [f64; 2],
    which: SurfaceCurvature,
) -> Result<f64> {
    let p = surface_of(item)?
        .eval_prin_curv(uv)
        .ok_or(SURFACE_NOT_EVALUATED)?;
    let (k1, k2) = (p.cur1, p.cur2);
    Ok(match which {
        SurfaceCurvature::Gaussian => k1 * k2,
        SurfaceCurvature::Mean => (k1 + k2) * 0.5,
        SurfaceCurvature::Max => {
            if k1 > k2 {
                k1
            } else {
                k2
            }
        }
        SurfaceCurvature::Min => {
            if k1 < k2 {
                k1
            } else {
                k2
            }
        }
    })
}

/// The point of a surface item at `uv` from its spline (error 95049 for a surface that is not
/// a spline).
pub(crate) fn surface_spline_position(item: &LawData, uv: [f64; 2]) -> Result<[f64; 3]> {
    let s = surface_of(item)?;
    if !matches!(s, KernelSurface::Spline { .. }) {
        return Err(NOT_A_SPLINE);
    }
    Ok(s.evaluate(uv, 0).ok_or(SURFACE_NOT_EVALUATED)?.0.point)
}
