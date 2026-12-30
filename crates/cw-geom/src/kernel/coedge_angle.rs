//! The kernel's turning angle between two coedges meeting at a vertex.
//!
//! The boundary polygon classifies each corner of a face loop by the signed angle the loop
//! turns through there. The angle is measured about the face's outward direction at the
//! start of the later coedge, from that coedge's reversed start direction to the earlier
//! coedge's reversed end direction. Corners that fold back on themselves (an angle within
//! `10⁻³` of ±π) are told apart by the curvatures of the two coedges.

use super::curve::KernelCurve;
use super::cvec::{RESABS, RESNOR, biparallel, is_zero, normalise};
use super::surface::KernelSurface;

type V = [f64; 3];

/// One coedge as the angle routine reads it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CoedgeGeom<'a> {
    /// The edge's curve.
    pub(crate) curve: &'a KernelCurve,
    /// The edge's start and end parameters, in the edge's direction: negated curve
    /// parameters when the edge runs against its curve.
    pub(crate) edge_start: f64,
    pub(crate) edge_end: f64,
    /// Whether the edge runs against its curve.
    pub(crate) edge_reversed: bool,
    /// The positions of the edge's start and end vertices.
    pub(crate) start_pos: V,
    pub(crate) end_pos: V,
    /// Whether the coedge runs against its edge.
    pub(crate) reversed: bool,
    /// The coedge's parameter-space points at its start and end, when it has a
    /// parameter-space curve; used as guesses on the surface.
    pub(crate) start_uv: Option<[f64; 2]>,
    pub(crate) end_uv: Option<[f64; 2]>,
    /// The surface of the face the coedge's loop bounds.
    pub(crate) surface: &'a KernelSurface<'a>,
    /// Whether that face runs against its surface.
    pub(crate) face_reversed: bool,
}

/// What the angle routine reports.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct CoedgeAngle {
    /// Whether an angle was found.
    pub(crate) found: bool,
    /// The angle in `(−π, π]`; set whenever the two directions were compared.
    pub(crate) angle: Option<f64>,
    /// The corner folds back and the two coedges have equal curvature there.
    pub(crate) tangential: bool,
    /// The corner folds back.
    pub(crate) near_pi: bool,
}

/// The tolerance on the angle's distance from ±π before curvatures are compared.
const FOLD_TOL: f64 = 1e-3;
/// The tolerance on the two out-directions agreeing.
const OUTDIR_TOL: f64 = 0.01;
/// The shortest edge parameter range the routine measures.
const SHORT_RANGE: f64 = 1e-11;
/// How many resnor two curvatures must differ by to decide the sign.
const CURVATURE_MARGIN: f64 = 100.0;

fn neg(a: V) -> V {
    [-a[0], -a[1], -a[2]]
}

impl CoedgeGeom<'_> {
    /// The coedge's start parameter, in its own direction.
    fn start_param(&self) -> f64 {
        if self.reversed {
            -self.edge_end
        } else {
            self.edge_start
        }
    }

    /// The coedge's end parameter, in its own direction.
    fn end_param(&self) -> f64 {
        if self.reversed {
            -self.edge_start
        } else {
            self.edge_end
        }
    }

    /// The curve's unit direction at the edge's start (`at_start`) or end, along the edge.
    fn edge_dir(&self, at_start: bool) -> Option<V> {
        let (t, pos) = if at_start {
            (self.edge_start, self.start_pos)
        } else {
            (self.edge_end, self.end_pos)
        };
        let t = if self.edge_reversed { -t } else { t };
        let d = self.curve.point_direction(pos, Some(t))?;
        Some(if self.edge_reversed { neg(d) } else { d })
    }

    /// The coedge's unit direction at its start.
    fn start_dir(&self) -> Option<V> {
        Some(if self.reversed {
            neg(self.edge_dir(false)?)
        } else {
            self.edge_dir(true)?
        })
    }

    /// The coedge's unit direction at its end.
    fn end_dir(&self) -> Option<V> {
        Some(if self.reversed {
            neg(self.edge_dir(true)?)
        } else {
            self.edge_dir(false)?
        })
    }

    /// The face's outward direction at the coedge parameter `t`, with `uv` the guess. The
    /// point is the vertex when `t` is exactly the edge's start or end parameter, else the
    /// curve's point at the edge parameter.
    fn outdir(&self, t: f64, _uv: Option<[f64; 2]>) -> Option<V> {
        let t = if self.reversed { -t } else { t };
        let pos = if t == self.edge_start {
            self.start_pos
        } else if t == self.edge_end {
            self.end_pos
        } else {
            self.curve.evaluate(t, 0, 0)?.point
        };
        let n = self.surface.point_outdir(pos)?;
        Some(if self.face_reversed { neg(n) } else { n })
    }

    /// The curvature vector at the coedge parameter `t`.
    fn curvature(&self, t: f64) -> V {
        let t = if self.edge_reversed != self.reversed {
            -t
        } else {
            t
        };
        self.curve.eval_curvature(t)
    }
}

/// The signed turning angle from `c1`'s reversed start direction to `c2`'s reversed end
/// direction about the face's outward direction at `c1`'s start. `None` where a direction
/// the routine needs cannot be evaluated here.
///
/// The routine gives up (not found) when either edge's range is shorter than `10⁻¹¹`, when
/// `c1`'s outward direction is zero within resabs, when `c2`'s outward direction at its end
/// is zero or does not lie along `c1`'s within `0.01`, or when the reversed end direction of
/// `c2` has no component in the plane measured. With `T₁ = −start_dir(c1)`, the outward
/// direction `O`, `N = unit(T₁ × O)` and `T₂ = −end_dir(c2)`, the angle is
/// `atan2(T₂·N, T₂·T₁)`.
///
/// When the angle lies within `10⁻³` of ±π the corner may fold back: with `k₁ = (K₁ × O)·T₁`
/// and `k₂ = (K₂ × O)·T₁` from the curvature vectors at `c1`'s start and `c2`'s end, and
/// `θ = max(resnor·π, √(2·resabs·|k₁ − k₂|))`, an angle within `θ` of ±π folds back: it is
/// made negative when `k₂ > k₁ + 100·resnor`, positive when `k₁ − 100·resnor > k₂`, and
/// otherwise the coedges are tangential and no angle is found.
pub(crate) fn angle_between_coedges(c1: &CoedgeGeom, c2: &CoedgeGeom) -> Option<CoedgeAngle> {
    let mut out = CoedgeAngle {
        found: false,
        angle: None,
        tangential: false,
        near_pi: false,
    };
    // A NaN length takes the kernel's way: `1e-11 > NaN` fails and the routine goes on.
    if SHORT_RANGE > c1.edge_end - c1.edge_start || SHORT_RANGE > c2.edge_end - c2.edge_start {
        return Some(out);
    }
    let o1 = c1.outdir(c1.start_param(), c1.start_uv)?;
    if is_zero(o1, RESABS) {
        return Some(out);
    }
    let o2 = c2.outdir(c2.end_param(), c2.end_uv)?;
    if is_zero(o2, RESABS) || !biparallel(o2, o1, OUTDIR_TOL) {
        return Some(out);
    }
    let t1 = neg(c1.start_dir()?);
    let n = normalise([
        o1[2] * t1[1] - o1[1] * t1[2],
        o1[0] * t1[2] - o1[2] * t1[0],
        t1[0] * o1[1] - o1[0] * t1[1],
    ]);
    let pi_tol = RESNOR * std::f64::consts::PI;
    let t2 = neg(c2.end_dir()?);
    let x = t2[0] * t1[0] + t2[1] * t1[1] + t2[2] * t1[2];
    let y = n[0] * t2[0] + n[1] * t2[1] + n[2] * t2[2];
    if x == 0.0 && y == 0.0 {
        return Some(out);
    }
    let mut angle = cw_math::libm::atan2(y, x);
    out.angle = Some(angle);
    let pi = std::f64::consts::PI;
    if !(FOLD_TOL > (angle + pi).abs() || FOLD_TOL > (angle - pi).abs()) {
        out.found = true;
        return Some(out);
    }
    let triple = |k: V| {
        let a = (k[1] * o1[2] - k[2] * o1[1]) * t1[0];
        let b = (k[2] * o1[0] - k[0] * o1[2]) * t1[1];
        let c = (k[0] * o1[1] - k[1] * o1[0]) * t1[2];
        a + b + c
    };
    let k1 = triple(c1.curvature(c1.start_param()));
    let k2 = triple(c2.curvature(c2.end_param()));
    let spread = (RESABS + RESABS) * (k1 - k2).abs();
    let s = spread.sqrt();
    // `maxsd`: the second operand unless the first is greater.
    let th = if pi_tol > s { pi_tol } else { s };
    if !(th > (angle + pi).abs() || th > (angle - pi).abs()) {
        out.found = true;
        return Some(out);
    }
    out.near_pi = true;
    if k2 > RESNOR * CURVATURE_MARGIN + k1 {
        angle = -angle.abs();
        out.angle = Some(angle);
        out.found = true;
    } else if k1 - RESNOR * CURVATURE_MARGIN > k2 {
        angle = angle.abs();
        out.angle = Some(angle);
        out.found = true;
    } else {
        out.tangential = true;
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kernel::interval::Interval;
    use crate::{Plane, Surface};
    use cw_math::{Point3, Vector3};
    use std::f64::consts::{FRAC_PI_2, PI};

    fn line(from: V, to: V) -> KernelCurve {
        let d = [to[0] - from[0], to[1] - from[1], to[2] - from[2]];
        let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        KernelCurve::Straight {
            root: Point3::new(from[0], from[1], from[2]),
            direction: Vector3::new(d[0] / l, d[1] / l, d[2] / l),
            scale: 1.0,
            subset: Interval::unbounded(),
        }
    }

    fn coedge<'a>(
        curve: &'a KernelCurve,
        range: (f64, f64),
        ends: (V, V),
        surface: &'a KernelSurface<'a>,
    ) -> CoedgeGeom<'a> {
        CoedgeGeom {
            curve,
            edge_start: range.0,
            edge_end: range.1,
            edge_reversed: false,
            start_pos: ends.0,
            end_pos: ends.1,
            reversed: false,
            start_uv: None,
            end_uv: None,
            surface,
            face_reversed: false,
        }
    }

    fn plane() -> Surface {
        Surface::Plane(
            Plane::create(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0)).unwrap(),
        )
    }

    #[test]
    fn a_square_corner_turns_a_quarter() {
        let p = plane();
        let ks = KernelSurface::from_surface(&p);
        let a = line([1.0, 0.0, 0.0], [1.0, 1.0, 0.0]);
        let b = line([1.0, 1.0, 0.0], [0.0, 1.0, 0.0]);
        let prev = coedge(&a, (0.0, 1.0), ([1.0, 0.0, 0.0], [1.0, 1.0, 0.0]), &ks);
        let next = coedge(&b, (0.0, 1.0), ([1.0, 1.0, 0.0], [0.0, 1.0, 0.0]), &ks);
        let r = angle_between_coedges(&next, &prev).unwrap();
        assert!(r.found && !r.near_pi && !r.tangential);
        assert_eq!(r.angle, Some(FRAC_PI_2));
    }

    #[test]
    fn two_straights_folding_back_are_tangential() {
        let p = plane();
        let ks = KernelSurface::from_surface(&p);
        let a = line([-1.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        let b = line([0.0, 0.0, 0.0], [-1.0, 0.0, 0.0]);
        let prev = coedge(&a, (0.0, 1.0), ([-1.0, 0.0, 0.0], [0.0, 0.0, 0.0]), &ks);
        let next = coedge(&b, (0.0, 1.0), ([0.0, 0.0, 0.0], [-1.0, 0.0, 0.0]), &ks);
        let r = angle_between_coedges(&next, &prev).unwrap();
        assert!(!r.found && r.near_pi && r.tangential);
        assert_eq!(r.angle, Some(PI));
    }

    #[test]
    fn a_fold_against_a_curving_coedge_takes_its_side() {
        let p = plane();
        let ks = KernelSurface::from_surface(&p);
        // A unit circle about (0, 1, 0) arriving at the origin moving +x, curving toward +y.
        let arc = KernelCurve::Ellipse {
            centre: Point3::new(0.0, 1.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(1.0, 0.0, 0.0),
            ratio: 1.0,
            subset: Interval::unbounded(),
        };
        let back = line([0.0, 0.0, 0.0], [-1.0, 0.0, 0.0]);
        let prev = coedge(
            &arc,
            (-PI, -FRAC_PI_2),
            ([-1.0, 1.0, 0.0], [0.0, 0.0, 0.0]),
            &ks,
        );
        let next = coedge(&back, (0.0, 1.0), ([0.0, 0.0, 0.0], [-1.0, 0.0, 0.0]), &ks);
        let r = angle_between_coedges(&next, &prev).unwrap();
        assert!(r.found && r.near_pi && !r.tangential);
        assert!(r.angle.unwrap() < 0.0 && (r.angle.unwrap() + PI).abs() < 1e-12);
    }
}
