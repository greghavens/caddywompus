//! Splitting a boundary edge where it crosses a seam: the new use lands on the crossing,
//! and on an edge with a curve it is moved onto the curve where the curve meets the
//! surface line through the crossing.

use cw_geom::Curve3D;
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3, Vector3};

use super::boundary::{RESABS, RESNOR, WorkingFace};
use super::mesh::{AT_VERTEX, ON_BOX, OUTSIDE, UseId};
use super::seam::split_at;

/// The most steps the line–curve solver takes.
const MAX_STEPS: i32 = 40;

fn dot(a: Vector3, b: Vector3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

/// Where the surface line `base + s·dir` meets `curve` near parameter `t`, with the
/// curve parameter kept in `[t0, t1]`. Returns whether the solve converged, the line's
/// parameters there and the curve parameter.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub fn line_meets_curve(
    surface: &dyn SurfaceEvaluator,
    base: Point2,
    dir: Point2,
    curve: &Curve3D,
    t: f64,
    t0: f64,
    t1: f64,
) -> (bool, Point2, f64) {
    let tol2 = RESABS * RESABS;
    let mut s = 0.0;
    let mut t = t;
    let at = |s: f64| Point2::new(s * dir.x + base.x, s * dir.y + base.y);
    let mut step = 0;
    loop {
        if MAX_STEPS <= step {
            return (false, at(s), t);
        }
        step += 1;
        let Ok(c) = curve.evaluate(t, 1) else {
            return (false, at(s), t);
        };
        let cp: Point3 = c.point;
        let cd: Vector3 = c.d1;
        let uv = at(s);
        let Ok(sd) = surface.evaluate(uv, 1) else {
            return (false, uv, t);
        };
        let ld = sd.du * dir.x + sd.dv * dir.y;
        let diff = cp - sd.point;
        if dot(diff, diff) < tol2 * 1e-8 {
            return (true, uv, t);
        }
        let a = dot(ld, ld);
        let b = dot(cd, ld);
        let c2 = dot(cd, cd);
        let d = dot(diff, ld);
        let e = dot(cd, diff);
        let dt_num = d * b - e * a;
        let ds_num = c2 * d - e * b;
        let det = c2 * a - b * b;
        if det.abs() <= (RESNOR * ds_num).abs() || det.abs() <= (RESNOR * dt_num).abs() {
            return (false, at(s), t);
        }
        let dt = dt_num / det;
        let ds = ds_num / det;
        t += dt;
        s += ds;
        if t1 <= t0 {
            if t < t1 {
                t = t1;
            }
            if !(t < t0) && t0 != t {
                t = t0;
            }
        } else {
            if t1 < t {
                t = t1;
            }
            if !(t0 < t) && t0 != t {
                t = t0;
            }
        }
        let big_s = ds * ds * dot(ld, ld) >= tol2 * 1e-4;
        let big_t = dt * dt * dot(cd, cd) >= tol2 * 1e-4;
        if !big_s && !big_t {
            break;
        }
    }
    (true, at(s), t)
}

/// Splits the edge after `p` at fraction `f`, putting the new use at `uv`; on a boundary
/// edge with a curve (when `project` is set or the body grids to its edges) the new use
/// is moved onto the curve along `dir`. `inside`/`outside` say whether to split an edge
/// between two inside uses and one touching the outside. Returns the new use and its
/// mate.
#[allow(clippy::too_many_arguments)]
pub fn split_edge(
    wf: &mut WorkingFace<'_>,
    p: UseId,
    uv: Point2,
    f: f64,
    dir: Point2,
    inside: bool,
    outside: bool,
    project: bool,
) -> Option<(UseId, UseId)> {
    let link = wf.mesh.get(p).link;
    let coedge = match link {
        super::mesh::Link::Coedge(i) => Some(i),
        _ => None,
    };
    let interior = !wf.mesh.get(p).has(OUTSIDE) && {
        let n = wf.mesh.get(p).next;
        !wf.mesh.get(wf.mesh.get(n).mate).has(OUTSIDE)
    };
    let go = if interior { inside } else { outside };
    if !go {
        return None;
    }
    let mut made: Option<(UseId, UseId)> = None;
    if let (true, Some(ci)) = (wf.project_splits || project, coedge) {
        let n = wf.mesh.get(p).next;
        let l3 = wf.mesh.get(wf.mesh.get(n).mate).next;
        let l4 = {
            let m = wf.mesh.get(l3).mate;
            wf.mesh.get(wf.mesh.get(m).next).mate
        };
        if wf.mesh.get(l3).has(OUTSIDE) && !wf.mesh.get(p).has(ON_BOX) {
            let t0 = wf.mesh.get(l3).uv.y;
            let t1 = if !wf.mesh.get(l4).has(AT_VERTEX)
                && !wf.mesh.get(wf.mesh.get(l4).mate).has(ON_BOX)
            {
                wf.mesh.get(l4).uv.y
            } else {
                wf.coedge_end.get(ci).copied().unwrap_or(0.0)
            };
            if let Some(curve) = wf.coedge_curve.get(ci).copied().flatten() {
                let uvs = wf.inverse(uv);
                let tp = (t1 - t0) * f + t0;
                let seam = wf.coedge_seam.get(ci).copied().unwrap_or(false);
                let solved = if !seam {
                    let (ok, at, t) = line_meets_curve(wf.surface, uvs, dir, curve, tp, t0, t1);
                    ok.then_some((at, t))
                } else {
                    let t = wf
                        .surface
                        .point_at(uvs)
                        .ok()
                        .and_then(|pt| curve.parameter_at_point(pt).ok());
                    t.map(|t| (uvs, t))
                };
                if let Some((at, t)) = solved {
                    let mut cur = Some(p);
                    let (a, b) = wf.mesh.add_edge(&mut cur);
                    let fw = wf.forward(at);
                    wf.mesh.get_mut(a).set_uv(fw);
                    wf.mesh.get_mut(b).set_uv(Point2::new(0.0, t));
                    made = Some((a, b));
                }
            }
        }
    }
    let (a, b) = match made {
        Some(x) => x,
        None => {
            let (a, b) = split_at(wf, p, f);
            wf.mesh.get_mut(a).set_uv(uv);
            (a, b)
        }
    };
    wf.mesh.get_mut(a).link = link;
    wf.split_count += 1;
    if wf.needs_grid && !interior {
        wf.mesh.record_outside(b);
    }
    Some((a, b))
}
