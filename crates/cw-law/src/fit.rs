//! The kernel's fit of a cubic spline to a law of one input giving a position
//! (`law_to_sw_curve`).
//!
//! 1. **Pieces.** Cubic Bézier pieces are laid between the ends of the range and the law's
//!    singular points inside it. Each piece runs between two nodes, each node holding the
//!    position and tangent of the law there; the piece's inner control points sit a third of
//!    the parameter step along each tangent.
//! 2. **Refinement.** A piece longer in parameter than the tolerance is tested at three
//!    fractions of its step (`0.113`, `0.491`, `0.915`); one that strays further than the
//!    tolerance from the law is split at its middle, until every piece passes. Then, walking
//!    three pieces at a time, the middle two are replaced by one when the two pieces through
//!    the middle of the run pass.
//! 3. **Spline.** The pieces become a cubic spline with every inner knot doubled (the joins
//!    are only tangent continuous). Knot removal then turns a doubled knot into a single one
//!    where the control points the two sides imply agree.
//!
//! Tangents come from differences of positions (the kernel's `fast_euler` option, which it
//! leaves on): at an end from four positions a thousandth apart, inside from four positions
//! at `±0.0005` and `±0.0015`.

use crate::frame::{position_side, vector_side};
use crate::interval::RESABS;
use crate::law::Law;
use crate::problem::{LawError, Problems, Result};
use crate::singular::singularities;

/// The kernel's fit tolerance (`resfit`).
pub const RESFIT: f64 = 0.001;

/// How a fit removes the doubled knots of its spline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KnotRemoval {
    /// Fit to half the tolerance, and remove a knot where the two sides agree within twice it.
    Tolerant,
    /// Keep every knot doubled.
    Keep,
    /// Remove every doubled knot.
    All,
    /// Any other strategy the kernel is given: try to remove, with nothing ever close enough.
    Other,
}

/// A fitted cubic spline: its knots (each end four times) and control points.
#[derive(Clone, Debug, PartialEq)]
pub struct Fit {
    pub knots: Vec<f64>,
    pub points: Vec<[f64; 3]>,
    /// Where the spline's range starts and ends (its fourth knot and its fourth from last).
    pub start: f64,
    pub end: f64,
}

#[derive(Clone, Copy, Debug)]
struct Node {
    pos: [f64; 3],
    tan: [f64; 3],
    t: f64,
    p1: [f64; 3],
    p2: [f64; 3],
}

impl Node {
    fn new(pos: [f64; 3], tan: [f64; 3], t: f64) -> Self {
        Self {
            pos,
            tan,
            t,
            p1: [0.0; 3],
            p2: [0.0; 3],
        }
    }
}

const ONE_27TH: f64 = 0.037_037_037_037_037_035;
const END_SCALE: f64 = 166.666_666_666_666_66;

fn start_node(p: &mut dyn Problems, law: &Law, t: f64) -> Result<Node> {
    let v0 = vector_side(p, law, t, None)?;
    let v1 = vector_side(p, law, t + 0.001, None)?;
    let v2 = vector_side(p, law, t + 0.002, None)?;
    let v3 = vector_side(p, law, t + 0.003, None)?;
    let tan = std::array::from_fn(|i| {
        -(((v0[i] * 11.0 - v1[i] * 18.0) + v2[i] * 9.0) - (v3[i] + v3[i])) * END_SCALE
    });
    Ok(Node::new(v0, tan, t))
}

fn end_node(p: &mut dyn Problems, law: &Law, t: f64) -> Result<Node> {
    let v0 = vector_side(p, law, t, None)?;
    let v1 = vector_side(p, law, t - 0.001, None)?;
    let v2 = vector_side(p, law, t - 0.002, None)?;
    let v3 = vector_side(p, law, t - 0.003, None)?;
    let tan = std::array::from_fn(|i| {
        -(((v0[i] * 11.0 - v1[i] * 18.0) + v2[i] * 9.0) - (v3[i] + v3[i])) * -END_SCALE
    });
    Ok(Node::new(v0, tan, t))
}

fn inner_node(p: &mut dyn Problems, law: &Law, t: f64) -> Result<Node> {
    let a = vector_side(p, law, t - 0.0015, None)?;
    let b = vector_side(p, law, t - 0.0005, None)?;
    let c = vector_side(p, law, t + 0.0005, None)?;
    let d = vector_side(p, law, t + 0.0015, None)?;
    let tan = std::array::from_fn(|i| ((c[i] - b[i]) - (d[i] - a[i]) * ONE_27TH) * 1125.0);
    let pos = position_side(p, law, t, None)?;
    Ok(Node::new(pos, tan, t))
}

/// Whether the piece from `a` to `b` strays from the law by more than `tol` at one of the test
/// fractions; when it does not, its inner control points are kept on `a`.
fn needs_split(p: &mut dyn Problems, a: &mut Node, b: &Node, law: &Law, tol: f64) -> Result<bool> {
    let dt = b.t - a.t;
    let p1: [f64; 3] = std::array::from_fn(|i| (a.tan[i] / 3.0) * dt + a.pos[i]);
    let v: [f64; 3] = std::array::from_fn(|i| (b.tan[i] / 3.0) * dt);
    let p2: [f64; 3] = std::array::from_fn(|i| b.pos[i] - v[i]);
    if tol < dt {
        let tol2 = tol * tol;
        for f in [0.113, 0.491, 0.915] {
            let u = 1.0 - f;
            let c2 = f * f * u * 3.0;
            let f3 = f * f * f;
            let c1 = u * u * f * 3.0;
            let u3 = u * u * u;
            let t = u * a.t + f * b.t;
            let bez: [f64; 3] = std::array::from_fn(|i| {
                ((c1 * p1[i] + u3 * a.pos[i]) + c2 * p2[i]) + f3 * b.pos[i]
            });
            let e = position_side(p, law, t, None)?;
            let dx = e[0] - bez[0];
            let dy = e[1] - bez[1];
            let dz = e[2] - bez[2];
            if tol2 < (dy * dy + dx * dx) + dz * dz {
                return Ok(true);
            }
        }
    }
    a.p1 = p1;
    a.p2 = p2;
    Ok(false)
}

/// The kernel's `create_bezier_segments`: the nodes of the pieces over `[lo, hi]`, refined.
fn bezier_nodes(p: &mut dyn Problems, law: &Law, lo: f64, hi: f64, tol: f64) -> Result<Vec<Node>> {
    let tol = if tol <= 0.0 { RESFIT } else { tol };
    let mut nodes = vec![start_node(p, law, lo)?];
    let s = singularities(p, law, lo, hi)?;
    let at: Vec<f64> = s.at.first().cloned().unwrap_or_default();
    if let (Some(&first), Some(&last)) = (at.first(), at.last()) {
        if RESABS + first < lo {
            return Err(LawError::Hard(0x17752));
        }
        for w in at.windows(2) {
            if w[1] - RESABS < w[0] {
                return Err(LawError::Hard(0x17752));
            }
        }
        if hi + RESABS < last {
            return Err(LawError::Hard(0x17752));
        }
    }
    for &w in &at {
        if lo < w && RESABS < (w - lo).abs() && w < hi && RESABS < (w - hi).abs() {
            nodes.push(inner_node(p, law, w)?);
        }
    }
    nodes.push(end_node(p, law, hi)?);
    refine(p, law, tol, &mut nodes)?;
    Ok(nodes)
}

/// Splits pieces until each passes, then merges runs of two pieces where one does.
fn refine(p: &mut dyn Problems, law: &Law, tol: f64, nodes: &mut Vec<Node>) -> Result<()> {
    let mut i = 0;
    while i + 1 < nodes.len() {
        let next = nodes[i + 1];
        if needs_split(p, &mut nodes[i], &next, law, tol)? {
            let mid = (next.t + nodes[i].t) * 0.5;
            let node = inner_node(p, law, mid)?;
            nodes.insert(i + 1, node);
        } else {
            i += 1;
        }
    }
    let mut i = 0;
    while i + 3 < nodes.len() {
        let mut copy = nodes[i];
        let mid = (nodes[i + 1].t + nodes[i + 2].t) * 0.5;
        let mut x = inner_node(p, law, mid)?;
        let n3 = nodes[i + 3];
        let merge =
            !needs_split(p, &mut copy, &x, law, tol)? && !needs_split(p, &mut x, &n3, law, tol)?;
        if merge {
            nodes.splice(i + 1..i + 3, [x]);
            nodes[i].p1 = copy.p1;
            nodes[i].p2 = copy.p2;
            i += 2;
        } else {
            i += 3;
        }
    }
    Ok(())
}

/// One entry of the kernel's spline breakpoint list: a knot and the control point beside it.
#[derive(Clone, Copy, Debug)]
struct Entry {
    t: f64,
    q: [f64; 3],
}

/// The kernel's knot removal: walking the list, a doubled knot whose two sides imply control
/// points within `tol` of each other (`tol` `-1`: always) becomes single, its remaining entry
/// moved to the average of the two.
fn remove_knots(list: &mut Vec<Entry>, tol: f64) -> Result<()> {
    let mut i = 2;
    // The kernel walks on while the entry six places on exists.
    while i + 6 < list.len() {
        let (p12, p3, p4, p5) = (list[i], list[i + 1], list[i + 2], list[i + 3]);
        if p5.t - p4.t >= 1e-11 {
            return Err(LawError::Crash(
                "knot removal meets a knot that is not doubled and loops for ever",
            ));
        }
        let p6 = list[i + 4];
        let p7 = list[i + 5];
        let d10 = p4.t - p12.t;
        let d14 = p6.t - p12.t;
        let d13 = p7.t - p3.t;
        let d7 = p7.t - p5.t;
        let a: [f64; 3] = std::array::from_fn(|k| ((p4.q[k] - p3.q[k]) * d14) / d10 + p3.q[k]);
        let b: [f64; 3] = std::array::from_fn(|k| ((p5.q[k] - p6.q[k]) * d13) / d7 + p6.q[k]);
        let remove = tol == -1.0 || {
            let dz = a[2] - b[2];
            let dy = a[1] - b[1];
            let dx = a[0] - b[0];
            dy * dy + dx * dx + dz * dz < tol * tol
        };
        if remove {
            list.remove(i + 3);
            list[i + 2].q = [
                a[0] * 0.5 + b[0] * 0.5,
                a[1] * 0.5 + b[1] * 0.5,
                b[2] * 0.5 + a[2] * 0.5,
            ];
            i += 1;
        } else {
            i += 2;
        }
    }
    Ok(())
}

/// The kernel's `law_to_sw_curve`: a cubic spline within `tol` of `law` over `[lo, hi]`.
pub fn law_to_spline(
    p: &mut dyn Problems,
    law: &Law,
    lo: f64,
    hi: f64,
    tol: f64,
    removal: KnotRemoval,
) -> Result<Fit> {
    let (tol, remove_tol) = match removal {
        KnotRemoval::Tolerant => (tol * 0.5, tol + tol),
        KnotRemoval::All => (tol, -1.0),
        KnotRemoval::Keep | KnotRemoval::Other => (tol, 0.0),
    };
    let nodes = bezier_nodes(p, law, lo, hi, tol)?;
    let head = nodes[0];
    let last = nodes[nodes.len() - 1];
    let mut list = vec![
        Entry {
            t: head.t,
            q: [0.0; 3],
        },
        Entry {
            t: head.t,
            q: [0.0; 3],
        },
        Entry {
            t: head.t,
            q: head.pos,
        },
        Entry {
            t: head.t,
            q: head.p1,
        },
        Entry {
            t: nodes[1].t,
            q: head.p2,
        },
    ];
    for k in 1..nodes.len() - 1 {
        list.push(Entry {
            t: nodes[k].t,
            q: nodes[k].p1,
        });
        list.push(Entry {
            t: nodes[k + 1].t,
            q: nodes[k].p2,
        });
    }
    for q in [last.pos, [0.0; 3], [0.0; 3]] {
        list.push(Entry { t: last.t, q });
    }
    if removal != KnotRemoval::Keep {
        remove_knots(&mut list, remove_tol)?;
    }
    let n = list.len();
    let knots: Vec<f64> = list.iter().map(|e| e.t).collect();
    let points: Vec<[f64; 3]> = list[2..n - 2].iter().map(|e| e.q).collect();
    Ok(Fit {
        start: knots[3],
        end: knots[n - 4],
        knots,
        points,
    })
}
