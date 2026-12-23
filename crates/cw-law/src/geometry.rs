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

/// The kernel's error for the curvature of a parameter curve.
const NO_PCURVE_CURVATURE: LawError = LawError::Hard(0x1773c);

/// The curvature of a path item at `t`.
pub(crate) fn path_curvature(item: &LawData, t: f64) -> Result<f64> {
    match item.kind() {
        DataKind::Pcurve => Err(NO_PCURVE_CURVATURE),
        DataKind::Wire => Err(LawError::Unported("the curvature of a wire item")),
        _ => {
            let k = curve_of(item)?.eval_curvature(t);
            Ok((k[0] * k[0] + k[1] * k[1] + k[2] * k[2]).sqrt())
        }
    }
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
