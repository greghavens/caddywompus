//! The root finder's spans: pieces of a curve's parameter range, halved on demand, each
//! knowing its box, the cone of its tangents and how far its tangent turns.
//!
//! The spans of one curve live in a [`SpanTree`]; a span refers to its end points and its
//! halves by index. Halving a span makes two spans that share its end points and its middle
//! point. What a span works out it keeps:
//!
//! - **Box:** for a span not yet halved, the curve's box over the span (for a spline, the
//!   box of the span's piece); once halved, the union of its halves' boxes.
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
use super::cvec::{Cvec, RESMCH};
use super::cvec::{NULL_VALUE, RESABS, normalise};
use super::discontinuity::{discontinuities_up_to, discontinuous_at};
use super::interval::Interval;
use super::para_span::{coincident, split_parameter};
use super::periodic::{MapSetting, map_near_target};
use super::spline_curve::Bs3;

/// A span's tangent cone: the axis, and the half-angles worked out for its lower and upper
/// uses (`None` until asked for).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct SpanCone {
    pub axis: [f64; 3],
    pub lower: Option<f64>,
    pub upper: Option<f64>,
}

/// The fit tolerance of a spline the kernel holds exactly, which grows a spline span's box.
const EXACT_FIT_TOLERANCE: f64 = 0.0;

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
    /// The span's hull, once made.
    pub(crate) hull: Option<super::hull::Hull>,
}

impl Span {
    /// The span's halves, if it has been halved.
    pub(crate) fn halves_made(&self) -> Option<(usize, usize)> {
        self.halves
    }
}

/// The spans of one curve and the curve points they share.
#[derive(Debug)]
pub(crate) struct SpanTree<'a> {
    pub curve: &'a KernelCurve,
    pub points: Vec<Cvec<'a>>,
    pub spans: Vec<Span>,
    /// Whether the spans work from a spline (the kernel's `PARA_SPAN`): a spline curve, or an
    /// evaluated curve with an approximation.
    para: bool,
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
            para: false,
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
            hull: None,
        });
        if let Some(c) = curve.span_spline() {
            let lo = (tree.points[1].p(), tree.points[1].tangent());
            let hi = (tree.points[2].p(), tree.points[2].tangent());
            tree.spans[0].piece = Some(root_piece(c, range, lo, hi));
            tree.para = true;
        }
        tree
    }

    /// The parameters of a span's ends.
    pub(crate) fn range(&self, s: usize) -> Interval {
        let sp = &self.spans[s];
        Interval::new(self.points[sp.lo].t, self.points[sp.hi].t)
    }

    /// The halves of a span, made the first time they are asked for. `None` where the kernel
    /// cannot halve a spline span (see [`SpanTree::halve_spline`]).
    pub(crate) fn halves(&mut self, s: usize) -> Option<(usize, usize)> {
        if let Some(h) = self.spans[s].halves {
            return Some(h);
        }
        if self.para {
            return self.halve_spline(s);
        }
        let (lo, mid, hi) = (self.spans[s].lo, self.spans[s].mid, self.spans[s].hi);
        let a = self.child(lo, mid);
        let b = self.child(mid, hi);
        self.spans[s].halves = Some((a, b));
        Some((a, b))
    }

    /// Halves a spline span as the kernel's `PARA_SPAN::subdivide` does.
    ///
    /// The split parameter comes from [`split_parameter`]. When it is not the middle, the
    /// middle point moves there, looked at from below if the curve has a discontinuity of
    /// order 1 or 2 at it. A middle point within the absolute resolution of either end point
    /// leaves the span whole (`None`). The span's piece is then cut at the middle, meeting the
    /// middle point and unit tangent when the piece is a single knot span; with both parts,
    /// they become the halves' pieces (the shared middle point looked at from above for the
    /// upper half after a discontinuity), and with only one the span keeps it and stays whole.
    fn halve_spline(&mut self, s: usize) -> Option<(usize, usize)> {
        if !self.para {
            return None;
        }
        let all = self.curve.span_discontinuities()?;
        let discs = discontinuities_up_to(&all, 3);
        let (lo, hi, mid) = (self.spans[s].lo, self.spans[s].hi, self.spans[s].mid);
        let spans = self.spans[s].piece.as_ref()?.spans();
        let lo_end = (self.points[lo].t, self.points[lo].p());
        let hi_end = (self.points[hi].t, self.points[hi].p());
        let mid_t = self.points[mid].t;
        let curve = self.curve;
        let point_at = |t: f64| curve.evaluate(t, 0, 0).map_or([f64::NAN; 3], |d| d.point);
        let split = split_parameter(lo_end, hi_end, mid_t, &discs, &spans, point_at);
        let mut order = 0;
        #[allow(clippy::float_cmp)] // The kernel compares exactly.
        if split != mid_t {
            order = discontinuous_at(&all, split);
            if order == 3 {
                order = 0;
            }
            self.points[mid].overwrite(split, if order != 0 { -1 } else { 0 });
            self.points[mid].prepare(2);
        }
        let m = self.points[mid].p();
        if coincident(m, lo_end.1, RESABS) || coincident(m, self.points[hi].p(), RESABS) {
            return None;
        }
        let piece = self.spans[s].piece.take()?;
        let t = self.points[mid].t;
        let meet = (spans.len() == 1).then(|| (m, self.points[mid].tangent()));
        match piece.kernel_split_meeting(t, meet) {
            (Some(lower), Some(upper)) => {
                let a = self.child(lo, mid);
                self.spans[a].piece = Some(lower);
                if order != 0 {
                    self.points[mid].overwrite(t, 1);
                }
                let b = self.child(mid, hi);
                self.spans[b].piece = Some(upper);
                self.spans[s].halves = Some((a, b));
                Some((a, b))
            }
            (lower, upper) => {
                self.spans[s].piece = lower.or(upper);
                None
            }
        }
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
            hull: None,
        });
        self.spans.len() - 1
    }

    /// A span's box. `None` where the kernel reports an error.
    pub(crate) fn bx(&mut self, s: usize) -> Option<Bbox> {
        if let Some(b) = self.spans[s].bbox {
            return Some(b);
        }
        let b = match self.spans[s].halves {
            None if self.para => self.spans[s]
                .piece
                .as_ref()?
                .control_box(EXACT_FIT_TOLERANCE),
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
        if self.para {
            self.make_spline_cone(s, lower);
            return Some(());
        }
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

    /// Works out a spline span's tangent cone as the kernel's `PARA_SPAN::make_cone` does,
    /// for its lower use (`lower`) or its upper one; the half-angle is not narrowed.
    ///
    /// - **With a piece:** the piece's cone ([`Bs3::tangent_cone`]) sets the axis and the
    ///   half-angle for that use. When the piece's control points all coincide, the upper use
    ///   instead takes the unit vector of the sum of the unit tangents at the span's ends as
    ///   axis, and the arc cosine of its cosine with the lower end's tangent as half-angle (π
    ///   unless that cosine is positive), unless a tangent vanishes.
    /// - **Halved:** the union of its halves' cones for the same use ([`union_cones`]).
    /// - **Neither:** the X axis, lower half-angle π/2.
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // The kernel's NaN outcome.
    fn make_spline_cone(&mut self, s: usize, lower: bool) {
        let pi = std::f64::consts::PI;
        let set = |cone: &mut SpanCone, axis, angle| {
            cone.axis = axis;
            if lower {
                cone.lower = Some(angle);
            } else {
                cone.upper = Some(angle);
            }
        };
        if let Some(piece) = &self.spans[s].piece {
            let tc = piece.tangent_cone(lower);
            if !tc.degenerate || lower {
                set(&mut self.spans[s].cone, tc.axis, tc.angle);
                return;
            }
            let (lo, hi) = (self.spans[s].lo, self.spans[s].hi);
            let ta = self.points[lo].tangent();
            let tb = self.points[hi].tangent();
            if ta == [0.0; 3] || tb == [0.0; 3] {
                set(&mut self.spans[s].cone, tc.axis, tc.angle);
                return;
            }
            let a = normalise([ta[0] + tb[0], ta[1] + tb[1], ta[2] + tb[2]]);
            let c = (a[1] * ta[1] + a[0] * ta[0]) + a[2] * ta[2];
            let angle = if !(c > 0.0) {
                pi
            } else if c > 1.0 {
                0.0
            } else if -1.0 > c {
                pi
            } else {
                cw_math::libm::acos(c)
            };
            set(&mut self.spans[s].cone, a, angle);
            return;
        }
        match self.spans[s].halves {
            Some((a, b)) => {
                for h in [a, b] {
                    let have = if lower {
                        self.spans[h].cone.lower
                    } else {
                        self.spans[h].cone.upper
                    };
                    if have.is_none() {
                        self.make_spline_cone(h, lower);
                    }
                }
                self.spans[s].cone = union_cones(&self.spans[a].cone, &self.spans[b].cone);
            }
            None => {
                let cone = &mut self.spans[s].cone;
                cone.axis = [1.0, 0.0, 0.0];
                cone.lower = Some(std::f64::consts::FRAC_PI_2);
            }
        }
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
    /// ellipse span. For a spline span, the turning angle of its piece
    /// ([`Bs3::angle`]); once halved, the sum of its halves' angles, no more than 2π (2π when
    /// it has no halves). `None` for other curves.
    pub(crate) fn turning_angle(&mut self, s: usize) -> Option<f64> {
        if self.spans[s].turning.is_none() {
            let sp = &self.spans[s];
            self.spans[s].turning = match self.curve {
                KernelCurve::Straight { .. } => Some(0.0),
                KernelCurve::Ellipse { .. } => {
                    Some((self.points[sp.lo].t - self.points[sp.hi].t).abs())
                }
                KernelCurve::Spline { .. } | KernelCurve::Evaluated { .. } if self.para => {
                    Some(match (&sp.piece, sp.halves) {
                        (Some(piece), _) => piece.angle(),
                        (None, None) => std::f64::consts::TAU,
                        (None, Some((a, b))) => {
                            let sum = self.turning_angle(a)? + self.turning_angle(b)?;
                            if sum > std::f64::consts::TAU {
                                std::f64::consts::TAU
                            } else {
                                sum
                            }
                        }
                    })
                }
                KernelCurve::Spline { .. } | KernelCurve::Evaluated { .. } => None,
            };
        }
        self.spans[s].turning
    }

    /// A first guess at the parameter of the curve point nearest `x` within a span. `None`
    /// where the kernel reports an error.
    ///
    /// A span working from a spline (the kernel's `PARA_SPAN::estimate_parm`): with a piece,
    /// the piece's own estimate ([`Bs3::estimate_param`]); with neither piece nor halves, the
    /// middle of its range. A halved span asks the half whose box holds `x` to the absolute
    /// resolution. When both boxes hold it, the lower half answers if its hull is kept and
    /// meets `x`, unless the upper half's hull is kept and meets `x` too; when neither box
    /// holds it, or when both do and that test does not decide, both halves answer and the
    /// one whose curve point is nearer `x` wins (the lower one on a tie).
    pub(crate) fn estimate_parm(&mut self, s: usize, x: [f64; 3]) -> Option<f64> {
        if self.para {
            return self.estimate_parm_para(s, x);
        }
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
                    cw_math::libm::atan2(across, along)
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

    fn estimate_parm_para(&mut self, s: usize, x: [f64; 3]) -> Option<f64> {
        if let Some(piece) = &self.spans[s].piece {
            return Some(piece.estimate_param(x));
        }
        let Some((a, b)) = self.spans[s].halves else {
            return Some(self.range(s).mid_pt());
        };
        let in_a = box_holds(&self.bx(a)?, x, RESABS);
        let in_b = box_holds(&self.bx(b)?, x, RESABS);
        let lower_alone = match (in_a, in_b) {
            (false, false) => None,
            (false, true) => return self.estimate_parm_para(b, x),
            (true, false) => return self.estimate_parm_para(a, x),
            (true, true) => {
                let b_meets = self.spans[b].hull.is_some()
                    && super::hull::Hull::span_clash_point(self, b, x, RESABS);
                (!b_meets
                    && self.spans[a].hull.is_some()
                    && super::hull::Hull::span_clash_point(self, a, x, RESABS))
                .then_some(())
            }
        };
        if lower_alone.is_some() {
            return self.estimate_parm_para(a, x);
        }
        let ea = self.estimate_parm_para(a, x)?;
        let eb = self.estimate_parm_para(b, x)?;
        let da = distance(x, self.curve.evaluate(ea, 0, 0)?.point);
        let db = distance(x, self.curve.evaluate(eb, 0, 0)?.point);
        Some(if da > db { eb } else { ea })
    }
}

/// Whether `x` lies in the box widened by `tol` on every side (NaN coordinates pass).
#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn box_holds(b: &Bbox, x: [f64; 3], tol: f64) -> bool {
    (0..3).all(|i| !(b.lo[i] > x[i] + tol)) && (0..3).all(|i| !(x[i] - tol > b.hi[i]))
}

/// `|x − p|` as the kernel's `vector::len` sums it.
fn distance(x: [f64; 3], p: [f64; 3]) -> f64 {
    super::curve_function::vlen([x[0] - p[0], x[1] - p[1], x[2] - p[2]])
}

/// The kernel's union of two cones (`BOUNDING_CONE::operator|`).
///
/// Each cone's width is its upper half-angle, or its lower one when it has none. When one
/// cone's width less the angle between the axes still exceeds the other's, it is the union.
/// Otherwise the union's half-angle is half the sum of the widths and that angle, given as
/// lower half-angle, and as upper one too unless either cone lacked an upper one; its axis
/// is the unit vector of `sin(h − w_b)·a + sin(h − w_a)·b` — the first cone's axis where that
/// vanishes.
fn union_cones(a: &SpanCone, b: &SpanCone) -> SpanCone {
    let mut partial = false;
    let mut width = |c: &SpanCone| match c.upper {
        Some(u) => u,
        None => {
            partial = true;
            c.lower.unwrap_or(NULL_VALUE)
        }
    };
    let wa = width(a);
    let wb = width(b);
    let (x, y) = (a.axis, b.axis);
    let c = (y[1] * x[1] + y[0] * x[0]) + x[2] * y[2];
    let gap = if c > 1.0 {
        0.0
    } else if -1.0 > c {
        std::f64::consts::PI
    } else {
        cw_math::libm::acos(c)
    };
    if wa - gap > wb {
        return *a;
    }
    if wb - gap > wa {
        return *b;
    }
    let half = ((wb + wa) + gap) * 0.5;
    let sa = cw_math::libm::sin(half - wb);
    let sb = cw_math::libm::sin(half - wa);
    let mut axis = normalise([
        sa * x[0] + sb * y[0],
        sa * x[1] + sb * y[1],
        sb * y[2] + sa * x[2],
    ]);
    if axis == [0.0; 3] {
        axis = x;
    }
    SpanCone {
        axis,
        lower: Some(half),
        upper: (!partial).then_some(half),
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
        let (a, b) = t.halves(0).unwrap();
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
            form: crate::kernel::curve::SplineForm::Open,
        }
    }

    /// An evaluated curve that is the cubic itself, with the cubic as its approximation.
    #[derive(Debug)]
    struct Approximated(cw_nurbs::NurbsCurve<Point3>);

    impl super::super::curve::CurveEvaluator for Approximated {
        fn evaluate(
            &self,
            t: f64,
            nd: usize,
            side: i8,
        ) -> Option<super::super::curve::CurveDerivs> {
            let d =
                super::super::spline_curve::Bs3::from_nurbs(&self.0).evaluate_sided(t, nd, side);
            Some(super::super::curve::CurveDerivs {
                point: d[0],
                derivs: d[1..].to_vec(),
            })
        }
        fn param_range(&self) -> Interval {
            Interval::new(0.0, 2.0)
        }
        fn periodic(&self) -> bool {
            false
        }
        fn param_period(&self) -> f64 {
            0.0
        }
        fn closed(&self) -> bool {
            false
        }
        fn turning_angle(&self, _: &Interval) -> f64 {
            0.0
        }
        fn seek_knots(&self) -> Option<(Vec<f64>, bool)> {
            None
        }
        fn approximation(&self) -> Option<Bs3> {
            Some(Bs3::from_nurbs(&self.0))
        }
    }

    #[test]
    fn evaluated_curves_span_from_their_approximation_as_spline_spans_do() {
        let KernelCurve::Spline { curve: n, .. } = cubic() else {
            unreachable!()
        };
        let e = KernelCurve::Evaluated {
            curve: std::sync::Arc::new(Approximated(n)),
            subset: Interval::unbounded(),
        };
        let s = cubic();
        let r = Interval::new(0.25, 1.5);
        let (mut te, mut ts) = (SpanTree::new(&e, &r), SpanTree::new(&s, &r));
        assert_eq!(te.spans[0].piece, ts.spans[0].piece);
        assert_eq!(te.bx(0), ts.bx(0));
        assert_eq!(te.turning_angle(0), ts.turning_angle(0));
        assert_eq!(te.halves(0).is_some(), ts.halves(0).is_some());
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
        assert!(
            SpanTree::new(&arc(), &Interval::new(0.0, 1.0)).spans[0]
                .piece
                .is_none()
        );
    }

    #[test]
    fn spline_spans_halve_at_knots_and_pass_their_pieces_down() {
        let c = cubic();
        let mut t = SpanTree::new(&c, &Interval::new(0.0, 2.0));
        let (a, b) = t.halves(0).unwrap();
        assert!(t.spans[0].piece.is_none());
        assert_eq!(t.points[t.spans[0].mid].t, 1.0);
        let (pa, pb) = (
            t.spans[a].piece.clone().unwrap(),
            t.spans[b].piece.clone().unwrap(),
        );
        assert_eq!(pa.spans().len(), 1);
        assert_eq!(pb.spans().len(), 1);
        assert_eq!(pa.points.last(), pb.points.first());
        let (aa, _) = t.halves(a).unwrap();
        let m = t.spans[a].mid;
        assert_eq!(t.points[m].t, 0.5);
        let joint = t.points[m].p();
        assert_eq!(
            *t.spans[aa].piece.as_ref().unwrap().points.last().unwrap(),
            joint
        );
        assert_eq!(t.halves(0), Some((a, b)));
        let whole = t.turning_angle(0).unwrap();
        let parts = t.turning_angle(a).unwrap() + t.turning_angle(b).unwrap();
        assert_eq!(whole, parts);
        assert_eq!(t.turning_angle(b), Some(pb.angle()));
        assert_eq!(t.bx(b), Some(pb.control_box(0.0)));
        let united = t.bx(0).unwrap();
        assert_eq!(united, Bbox::union(&t.bx(a).unwrap(), &t.bx(b).unwrap()));
    }

    #[test]
    fn spline_span_cones_come_from_pieces_and_unite_over_halves() {
        let c = cubic();
        let mut t = SpanTree::new(&c, &Interval::new(0.0, 2.0));
        let tc = t.spans[0].piece.as_ref().unwrap().tangent_cone(false);
        assert_eq!(t.cone_angle_upper(0), Some(tc.angle));
        assert_eq!(t.cone_axis(0), Some(tc.axis));
        let mut h = SpanTree::new(&c, &Interval::new(0.0, 2.0));
        let (a, b) = h.halves(0).unwrap();
        h.cone_angle_upper(0);
        let ca = h.spans[a].cone;
        let cb = h.spans[b].cone;
        assert_eq!(h.spans[0].cone, union_cones(&ca, &cb));
        assert!(h.spans[0].cone.upper.is_some());
    }

    #[test]
    fn cone_union() {
        let z = |lower, upper| SpanCone {
            axis: [0.0, 0.0, 1.0],
            lower,
            upper,
        };
        let wide = z(Some(1.0), Some(1.0));
        let narrow = z(Some(0.2), Some(0.2));
        assert_eq!(union_cones(&wide, &narrow), wide);
        assert_eq!(union_cones(&narrow, &wide), wide);
        let x = SpanCone {
            axis: [1.0, 0.0, 0.0],
            lower: Some(0.1),
            upper: None,
        };
        let u = union_cones(&narrow, &x);
        let half = ((0.1 + 0.2) + std::f64::consts::FRAC_PI_2) * 0.5;
        assert_eq!(u.lower, Some(half));
        assert_eq!(u.upper, None);
        let w = normalise([(half - 0.2).sin(), 0.0, (half - 0.1).sin()]);
        assert_eq!(u.axis, w);
    }

    #[test]
    fn spline_span_estimates_come_from_pieces_or_the_nearer_half() {
        let c = cubic();
        let r = Interval::new(0.0, 2.0);
        let mut t = SpanTree::new(&c, &r);
        let x = [3.0, 0.9, -0.3];
        let piece = t.spans[0].piece.clone().unwrap();
        assert_eq!(t.estimate_parm(0, x), Some(piece.estimate_param(x)));
        let (a, b) = t.halves(0).unwrap();
        let pb = t.spans[b].piece.clone().unwrap();
        // The point lies in the upper half's box only.
        assert!(box_holds(&t.bx(b).unwrap(), x, RESABS));
        assert!(!box_holds(&t.bx(a).unwrap(), x, RESABS));
        assert_eq!(t.estimate_parm(0, x), Some(pb.estimate_param(x)));
        // Far outside both boxes both halves answer and the nearer curve point wins.
        let far = [20.0, 20.0, 20.0];
        let (ea, eb) = (
            t.estimate_parm(a, far).unwrap(),
            t.estimate_parm(b, far).unwrap(),
        );
        let d = |e: f64| distance(far, c.evaluate(e, 0, 0).unwrap().point);
        let want = if d(ea) > d(eb) { eb } else { ea };
        assert_eq!(t.estimate_parm(0, far), Some(want));
    }

    #[test]
    fn boxes_hold_points_within_the_tolerance() {
        let b = Bbox::from_points([0.0; 3], [1.0; 3]);
        assert!(box_holds(&b, [1.0 + 1e-7, 0.5, 0.5], 1e-6));
        assert!(!box_holds(&b, [1.0 + 2e-6, 0.5, 0.5], 1e-6));
        assert!(!box_holds(&b, [0.5, -2e-6, 0.5], 1e-6));
        assert!(box_holds(&b, [0.5, f64::NAN, 0.5], 1e-6));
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
