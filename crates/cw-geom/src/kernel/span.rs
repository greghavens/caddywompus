//! The root finder's spans: pieces of a curve's parameter range, halved on demand, each
//! knowing its box, the cone of its tangents and how far its tangent turns.
//!
//! The spans of one curve live in a [`SpanTree`]; a span refers to its end points and its
//! halves by index. Halving a span makes two spans that share its end points and its middle
//! point. What a span works out it keeps:
//!
//! - **Box:** for a span not yet halved, the curve's box over the span; once halved, the
//!   union of its halves' boxes.
//! - **Cone:** the curve's tangent cone over the span, its half-angle no wider than π/2.
//! - **Turning angle:** zero for a straight, the parameter length for an ellipse.
//! - **Parameter estimate** for a point: direct for a straight; for an ellipse, the angle
//!   of the point about the centre, or the middle of the span when the point is on the axis,
//!   taken into the turn centred on the span.
//!
//! This is the kernel's span for straights and ellipses. A spline's spans (the kernel's
//! `PARA_SPAN`) each also carry the piece of the spline they cover.

use super::bbox::Bbox;
use super::curve::KernelCurve;
use super::spline_curve::Bs3;
use super::cvec::{Cvec, RESMCH};
use super::interval::Interval;
use super::periodic::{MapSetting, map_near_target};

/// A span's tangent cone: the axis, and the half-angles worked out for its lower and upper
/// uses (`None` until asked for).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct SpanCone {
    pub axis: [f64; 3],
    pub lower: Option<f64>,
    pub upper: Option<f64>,
}

/// One span.
#[derive(Clone, Debug)]
pub(crate) struct Span {
    /// The curve points at the span's ends and middle, as indices into the tree's points.
    pub lo: usize,
    pub hi: usize,
    pub mid: usize,
    /// Whether this is the span over the whole range.
    pub root: bool,
    bbox: Option<Bbox>,
    halves: Option<(usize, usize)>,
    cone: SpanCone,
    turning: Option<f64>,
    /// For a spline, the piece of the spline over the span, until the span is halved.
    pub piece: Option<Bs3>,
}

/// The spans of one curve and the curve points they share.
#[derive(Debug)]
pub(crate) struct SpanTree<'a> {
    pub curve: &'a KernelCurve,
    pub points: Vec<Cvec<'a>>,
    pub spans: Vec<Span>,
}

impl<'a> SpanTree<'a> {
    /// The tree with one span over `range`, its end points looked at from inside the range
    /// and evaluated, with the middle, for two derivatives.
    pub(crate) fn new(curve: &'a KernelCurve, range: &Interval) -> Self {
        let mid = Cvec::new(curve, range.mid_pt(), 0);
        let lo = Cvec::new(curve, range.lo, 1);
        let hi = Cvec::new(curve, range.hi, -1);
        let mut tree = Self {
            curve,
            points: vec![mid, lo, hi],
            spans: Vec::new(),
        };
        for i in [1, 2, 0] {
            tree.points[i].prepare(2);
        }
        tree.spans.push(Span {
            lo: 1,
            hi: 2,
            mid: 0,
            root: true,
            bbox: None,
            halves: None,
            cone: SpanCone::default(),
            turning: None,
            piece: None,
        });
        if let KernelCurve::Spline { curve: c, .. } = curve {
            let lo = (tree.points[1].p(), tree.points[1].tangent());
            let hi = (tree.points[2].p(), tree.points[2].tangent());
            tree.spans[0].piece = Some(root_piece(Bs3::from_nurbs(c), range, lo, hi));
        }
        tree
    }

    /// The parameters of a span's ends.
    pub(crate) fn range(&self, s: usize) -> Interval {
        let sp = &self.spans[s];
        Interval::new(self.points[sp.lo].t, self.points[sp.hi].t)
    }

    /// The halves of a span, made the first time they are asked for.
    pub(crate) fn halves(&mut self, s: usize) -> (usize, usize) {
        if let Some(h) = self.spans[s].halves {
            return h;
        }
        let (lo, mid, hi) = (self.spans[s].lo, self.spans[s].mid, self.spans[s].hi);
        let a = self.child(lo, mid);
        let b = self.child(mid, hi);
        self.spans[s].halves = Some((a, b));
        (a, b)
    }

    /// Whether a span has been halved.
    pub(crate) fn subdivided(&self, s: usize) -> bool {
        self.spans[s].halves.is_some()
    }

    /// Forgets a span's halves.
    pub(crate) fn lose_halves(&mut self, s: usize) {
        self.spans[s].halves = None;
    }

    fn child(&mut self, lo: usize, hi: usize) -> usize {
        let t = (self.points[hi].t + self.points[lo].t) * 0.5;
        self.points.push(Cvec::new(self.curve, t, 0));
        let mid = self.points.len() - 1;
        self.spans.push(Span {
            lo,
            hi,
            mid,
            root: false,
            bbox: None,
            halves: None,
            cone: SpanCone::default(),
            turning: None,
            piece: None,
        });
        self.spans.len() - 1
    }

    /// A span's box. `None` where the kernel reports an error.
    pub(crate) fn bx(&mut self, s: usize) -> Option<Bbox> {
        if let Some(b) = self.spans[s].bbox {
            return Some(b);
        }
        let b = match self.spans[s].halves {
            None => self.curve.bound(Some(&self.range(s)))?,
            Some((a, c)) => {
                let ba = self.bx(a)?;
                let bc = self.bx(c)?;
                Bbox::union(&ba, &bc)
            }
        };
        self.spans[s].bbox = Some(b);
        Some(b)
    }

    /// Works out a span's tangent cone for its lower use (`lower`) or its upper one.
    fn make_cone(&mut self, s: usize, lower: bool) -> Option<()> {
        let c = self.curve.tangent_cone(Some(&self.range(s)))?;
        let angle = if std::f64::consts::FRAC_PI_2 < c.angle {
            std::f64::consts::FRAC_PI_2
        } else {
            c.angle
        };
        let cone = &mut self.spans[s].cone;
        cone.axis = c.axis;
        if lower {
            cone.lower = Some(angle);
        }
        cone.upper = Some(angle);
        Some(())
    }

    /// A span's cone half-angle for its lower use.
    pub(crate) fn cone_angle_lower(&mut self, s: usize) -> Option<f64> {
        if self.spans[s].cone.lower.is_none() {
            self.make_cone(s, true)?;
        }
        self.spans[s].cone.lower
    }

    /// A span's cone half-angle for its upper use.
    pub(crate) fn cone_angle_upper(&mut self, s: usize) -> Option<f64> {
        if self.spans[s].cone.upper.is_none() {
            self.make_cone(s, false)?;
        }
        self.spans[s].cone.upper
    }

    /// A span's cone axis.
    pub(crate) fn cone_axis(&mut self, s: usize) -> Option<[f64; 3]> {
        if self.spans[s].cone.lower.is_none() {
            self.make_cone(s, true)?;
        }
        Some(self.spans[s].cone.axis)
    }

    /// A span's cone half-angle as first worked out: the upper one when known, else the lower.
    pub(crate) fn cone_rough_angle(&mut self, s: usize) -> Option<f64> {
        if let Some(u) = self.spans[s].cone.upper {
            return Some(u);
        }
        if self.spans[s].cone.lower.is_none() {
            self.make_cone(s, true)?;
        }
        self.spans[s].cone.lower
    }

    /// How far a span's tangent turns: zero for a straight, the parameter length of an
    /// ellipse span; `None` for other curves.
    pub(crate) fn turning_angle(&mut self, s: usize) -> Option<f64> {
        if self.spans[s].turning.is_none() {
            let sp = &self.spans[s];
            self.spans[s].turning = match self.curve {
                KernelCurve::Straight { .. } => Some(0.0),
                KernelCurve::Ellipse { .. } => {
                    Some((self.points[sp.lo].t - self.points[sp.hi].t).abs())
                }
                KernelCurve::Spline { .. } | KernelCurve::Evaluated { .. } => None,
            };
        }
        self.spans[s].turning
    }

    /// A first guess at the parameter of the curve point nearest `x` within a span. `None`
    /// where the kernel reports an error, and for a spline.
    pub(crate) fn estimate_parm(&self, s: usize, x: [f64; 3]) -> Option<f64> {
        match self.curve {
            KernelCurve::Straight {
                root,
                direction: d,
                scale,
                ..
            } => Some(
                (((x[1] - root.y) * d.y + (x[0] - root.x) * d.x) + (x[2] - root.z) * d.z) / scale,
            ),
            KernelCurve::Ellipse {
                centre: c,
                normal: n,
                major: m,
                ratio,
                ..
            } => {
                let dy = x[1] - c.y;
                let dx = x[0] - c.x;
                let dz = x[2] - c.z;
                let mut along = (m.y * dy + m.x * dx) + m.z * dz;
                let across = ((n.z * m.x - n.x * m.z) * dy + (n.y * m.z - n.z * m.y) * dx)
                    + (n.x * m.y - n.y * m.x) * dz;
                let mut t = if along.abs() > RESMCH || across.abs() > RESMCH {
                    along *= ratio;
                    if across == 0.0 && along == 0.0 {
                        return None;
                    }
                    across.atan2(along)
                } else {
                    self.range(s).mid_pt()
                };
                map_near_target(
                    self.range(s).mid_pt(),
                    &mut t,
                    std::f64::consts::TAU,
                    MapSetting::DownClosed,
                )?;
                Some(t)
            }
            KernelCurve::Spline { .. } | KernelCurve::Evaluated { .. } => None,
        }
    }
}

/// The piece of a spline a root span covers (the kernel's `intcurve::make_span`): the
/// spline cut at the range's lower end, keeping the part above, then at its upper end,
/// keeping the part below, each cut meeting the curve point and unit tangent at that end
/// (`(point, tangent)` in `lo` and `hi`). When nothing is left, the whole spline.
fn root_piece(
    whole: Bs3,
    range: &Interval,
    lo: ([f64; 3], [f64; 3]),
    hi: ([f64; 3], [f64; 3]),
) -> Bs3 {
    let above = whole.clone().kernel_split_meeting(range.lo, Some(lo)).1;
    above
        .and_then(|a| a.kernel_split_meeting(range.hi, Some(hi)).0)
        .unwrap_or(whole)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::{Point3, Vector3};

    fn arc() -> KernelCurve {
        KernelCurve::Ellipse {
            centre: Point3::new(0.0, 0.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(1.0, 0.0, 0.0),
            ratio: 1.0,
            subset: Interval::new(0.0, std::f64::consts::PI),
        }
    }

    #[test]
    fn halves_share_their_points_and_boxes_unite() {
        let c = arc();
        let mut t = SpanTree::new(&c, &Interval::new(0.0, std::f64::consts::PI));
        let whole = t.bx(0).unwrap();
        let (a, b) = t.halves(0);
        assert_eq!(t.spans[a].hi, t.spans[0].mid);
        assert_eq!(t.spans[b].lo, t.spans[0].mid);
        let ba = t.bx(a).unwrap();
        assert!(ba.hi[0] > 0.99 && ba.lo[0] > -1e-12);
        assert_eq!(whole.hi[1], 1.0);
        assert_eq!(t.turning_angle(a), Some(std::f64::consts::FRAC_PI_2));
    }

    fn cubic() -> KernelCurve {
        let pts = [
            (0.0, 0.0, 0.0),
            (1.0, 2.0, 0.5),
            (2.0, -1.0, 1.0),
            (3.0, 1.0, -0.5),
            (4.0, 0.0, 0.0),
        ]
        .map(|(x, y, z)| Point3::new(x, y, z));
        let k = [0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0];
        KernelCurve::Spline {
            curve: cw_nurbs::NurbsCurve::create_non_rational(&pts, 3, &k, false).unwrap(),
            subset: Interval::unbounded(),
        }
    }

    #[test]
    fn a_spline_root_span_carries_the_piece_over_its_range() {
        let c = cubic();
        let mut t = SpanTree::new(&c, &Interval::new(0.25, 1.5));
        let piece = t.spans[0].piece.clone().unwrap();
        let (lo, hi) = (t.points[1].p(), t.points[2].p());
        assert_eq!(piece.points[0], lo);
        assert_eq!(*piece.points.last().unwrap(), hi);
        assert!((piece.knots[0] - 0.25).abs() < 1e-12);
        assert!((piece.knots.last().unwrap() - 1.5).abs() < 1e-12);
        let whole = SpanTree::new(&c, &Interval::new(0.0, 2.0));
        assert_eq!(whole.spans[0].piece.as_ref().unwrap().points.len(), 5);
        assert!(SpanTree::new(&arc(), &Interval::new(0.0, 1.0)).spans[0].piece.is_none());
    }

    #[test]
    fn cones_and_estimates() {
        let c = arc();
        let mut t = SpanTree::new(&c, &Interval::new(0.0, std::f64::consts::PI));
        assert_eq!(t.cone_angle_upper(0), Some(std::f64::consts::FRAC_PI_2));
        let e = t.estimate_parm(0, [0.0, 2.0, 0.0]).unwrap();
        assert!((e - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
    }
}
