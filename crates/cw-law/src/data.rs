//! Law data: the geometry and other values a law expression refers to by position.
//!
//! A law read from a stream is its expression text and a list of data items. The text names an
//! item by its symbol and one-based position (`EDGE1`, `SURF2`); any data symbol names any item,
//! the symbol only says what kind of reference it is. Laws that take data check the item's
//! [`DataKind::type_id`].

mod spline;
pub use spline::SplineData;

use std::rc::Rc;

use cw_geom::Surface;
use cw_geom::kernel::curve::KernelCurve;

use crate::interval::Interval;
use crate::law::Law;
use crate::transf::Transf;

/// What a data item is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DataKind {
    /// A law (made when an argument of a data law is itself a law expression).
    Law,
    /// A transform (`TRANS`).
    Transform,
    /// A wire: curves with their parameter ranges (`WIRE`).
    Wire,
    /// A curve with its parameter range (`EDGE`).
    Curve,
    /// A surface with its parameter ranges (`SURF`).
    Surface,
    /// A parameter curve with its range (`PCURVE`).
    Pcurve,
    /// A pattern (`PATTERN`).
    Pattern,
    /// A swept edge curve (`SWEDGE`).
    SweptEdge,
    /// Spline law data (`SPLINE_LAW`).
    Spline,
}

impl DataKind {
    /// The type number laws check their data against.
    pub const fn type_id(self) -> i32 {
        match self {
            Self::Wire => 2,
            Self::Curve | Self::SweptEdge => 3,
            Self::Pcurve => 4,
            Self::Surface => 5,
            Self::Law => 6,
            Self::Transform => 7,
            Self::Pattern => 9,
            Self::Spline => 10,
        }
    }
}

/// A wire edge with its starting wire parameter, local curve range and signed
/// rate of change of curve parameter per unit of wire parameter.
#[derive(Debug, Clone)]
pub struct WireEdge {
    /// Curve traversed by the wire.
    pub curve: KernelCurve,
    /// Wire parameter at this edge's start.
    pub start: f64,
    /// Local parameter at the start and end, decreasing for a reversed edge.
    pub range: (f64, f64),
    /// Signed derivative of local parameter with respect to wire parameter.
    pub scale: f64,
}

/// A rectangular pattern's shape and resolved transformations.
#[derive(Debug, Clone)]
pub struct PatternData {
    counts: Vec<i32>,
    transforms: Vec<Transf>,
}

/// The geometry a curve, wire or surface item holds.
#[derive(Debug, Clone)]
pub enum Geometry {
    /// A curve.
    Curve(Rc<KernelCurve>),
    /// Spline-valued law data.
    Spline(Rc<SplineData>),
    /// Pattern axis counts and resolved transforms, last axis varying fastest.
    Pattern(Rc<PatternData>),
    /// Edges ordered by increasing wire parameter.
    Wire(Rc<[WireEdge]>),
    /// Curve in the surface parameter plane.
    Pcurve(Rc<cw_nurbs::NurbsCurve2>),
    /// A surface.
    Surface(Rc<Surface>),
}

/// One data item.
#[derive(Debug, Clone)]
pub struct LawData {
    kind: DataKind,
    law: Option<Law>,
    size: i32,
    range: (f64, f64),
    uv: (Interval, Interval),
    transf: Option<Transf>,
    geometry: Option<Geometry>,
    /// The item's identity: copies of one item share it, as the kernel shares one item.
    token: Rc<()>,
}

const NO_RANGE: (f64, f64) = (0.0, 0.0);
const NO_UV: (Interval, Interval) = (Interval::EMPTY, Interval::EMPTY);

impl LawData {
    /// A data item of `kind` (not a law, spline or pattern).
    pub fn new(kind: DataKind) -> Self {
        Self {
            kind,
            law: None,
            size: 0,
            range: NO_RANGE,
            uv: NO_UV,
            transf: None,
            geometry: None,
            token: Rc::new(()),
        }
    }

    /// A transform item.
    pub fn transform(t: Transf) -> Self {
        Self {
            transf: Some(t),
            ..Self::new(DataKind::Transform)
        }
    }

    /// A data item holding a law (or no law, when the argument could not be read).
    pub fn law(law: Option<Law>) -> Self {
        Self {
            kind: DataKind::Law,
            law,
            size: 0,
            range: NO_RANGE,
            uv: NO_UV,
            transf: None,
            geometry: None,
            token: Rc::new(()),
        }
    }

    /// Spline law data whose values have `values` coordinates.
    pub fn spline(values: i32) -> Self {
        Self {
            kind: DataKind::Spline,
            law: None,
            size: values,
            range: NO_RANGE,
            uv: NO_UV,
            transf: None,
            geometry: None,
            token: Rc::new(()),
        }
    }

    /// A pattern whose laws take `inputs` inputs.
    pub fn pattern(inputs: i32) -> Self {
        Self {
            kind: DataKind::Pattern,
            law: None,
            size: inputs,
            range: NO_RANGE,
            uv: NO_UV,
            transf: None,
            geometry: None,
            token: Rc::new(()),
        }
    }

    /// A rectangular pattern with one transform per element. The last input
    /// is the fastest varying index. Counts must be positive and the whole
    /// pattern must fit a signed 32-bit element index.
    pub fn with_pattern(counts: Vec<i32>, transforms: Vec<Transf>) -> Option<Self> {
        if counts.is_empty() || counts.iter().any(|&n| n <= 0) {
            return None;
        }
        let count = counts
            .iter()
            .try_fold(1i32, |total, &n| total.checked_mul(n))?;
        if count as usize != transforms.len() {
            return None;
        }
        let size = i32::try_from(counts.len()).ok()?;
        Some(Self {
            geometry: Some(Geometry::Pattern(Rc::new(PatternData {
                counts,
                transforms,
            }))),
            ..Self::pattern(size)
        })
    }

    pub(crate) fn pattern_domain(&self, term: i32) -> crate::Result<Option<Interval>> {
        let Some(Geometry::Pattern(pattern)) = self.geometry() else {
            return Err(crate::LawError::Crash(
                "a pattern without data is asked its range",
            ));
        };
        Ok(pattern
            .counts
            .get(term as usize)
            .map(|n| Interval::new(0., f64::from(n - 1))))
    }

    pub(crate) fn pattern_transform(&self, x: &[f64]) -> crate::Result<Transf> {
        let Some(Geometry::Pattern(pattern)) = self.geometry() else {
            return Err(crate::LawError::Crash("a pattern has no transforms"));
        };
        let PatternData { counts, transforms } = pattern.as_ref();
        let inputs = x
            .get(..counts.len())
            .ok_or(crate::LawError::Crash("a pattern index is missing"))?;
        let mut stride = 1;
        let mut index = 0i32;
        for (&v, &n) in inputs.iter().zip(counts.iter()).rev() {
            let offset = crate::problem::truncate(v * f64::from(stride));
            index = index.wrapping_add(offset);
            stride *= n;
        }
        Ok(transforms.get(index as usize).copied().unwrap_or_default())
    }

    /// A curve, wire or parameter curve item over the parameter range `start` to `end`.
    pub fn curve(kind: DataKind, start: f64, end: f64) -> Self {
        Self {
            range: (start, end),
            ..Self::new(kind)
        }
    }

    /// A surface item over the parameter intervals `u` and `v`.
    pub fn surface(u: Interval, v: Interval) -> Self {
        Self {
            uv: (u, v),
            ..Self::new(DataKind::Surface)
        }
    }

    /// A curve item (`EDGE`, or a swept edge) holding `curve` over the parameter range
    /// `start` to `end`.
    pub fn with_curve(kind: DataKind, curve: KernelCurve, start: f64, end: f64) -> Self {
        Self {
            geometry: Some(Geometry::Curve(Rc::new(curve))),
            ..Self::curve(kind, start, end)
        }
    }

    /// A parameter-space spline with its native knot interval.
    pub fn with_pcurve(curve: cw_nurbs::NurbsCurve2) -> Self {
        let r = curve.parameter_range();
        Self {
            geometry: Some(Geometry::Pcurve(Rc::new(curve))),
            ..Self::curve(DataKind::Pcurve, r.start, r.end)
        }
    }

    /// Makes a wire from ordered edge mappings. Empty, non-finite, stationary or
    /// backward mappings are invalid. Neighboring intervals must meet at a join.
    pub fn with_wire(edges: Vec<WireEdge>) -> Option<Self> {
        let start = edges.first()?.start;
        let mut end = start;
        for (i, edge) in edges.iter().enumerate() {
            if !edge.start.is_finite()
                || !edge.scale.is_finite()
                || edge.scale == 0.0
                || (i > 0 && edge.start <= edges[i - 1].start)
                || (edge.start - end).abs() > crate::interval::RESABS
            {
                return None;
            }
            end = edge.start + (edge.range.1 - edge.range.0) / edge.scale;
            if !end.is_finite() || end <= edge.start {
                return None;
            }
        }
        Some(Self {
            geometry: Some(Geometry::Wire(edges.into())),
            ..Self::curve(DataKind::Wire, start, end)
        })
    }

    pub(crate) fn edges(&self) -> crate::Result<&[WireEdge]> {
        match self.geometry() {
            Some(Geometry::Wire(edges)) if !edges.is_empty() => Ok(edges),
            _ => Err(crate::LawError::Crash("a wire item has no edges")),
        }
    }

    /// Exact joins belong to the following edge. Outside the wire use the first
    /// or last mapping without clamping its local parameter.
    pub(crate) fn wire_edge(&self, t: f64) -> crate::Result<(&WireEdge, f64)> {
        let edges = self.edges()?;
        let index = edges[1..].partition_point(|edge| edge.start <= t);
        let edge = &edges[index];
        Ok((edge, (t - edge.start) * edge.scale + edge.range.0))
    }

    /// A surface item holding `surface` over the parameter intervals `u` and `v`.
    pub fn with_surface(surface: Surface, u: Interval, v: Interval) -> Self {
        Self {
            geometry: Some(Geometry::Surface(Rc::new(surface))),
            ..Self::surface(u, v)
        }
    }

    /// The geometry the item holds, if any.
    pub const fn geometry(&self) -> Option<&Geometry> {
        self.geometry.as_ref()
    }

    /// For spline data, the coordinates of its values; for a pattern, its laws' inputs.
    pub const fn size(&self) -> i32 {
        self.size
    }

    /// A curve item's parameter range.
    pub const fn range(&self) -> (f64, f64) {
        self.range
    }

    /// A surface item's parameter interval for input `term` (0 for u, any other for v).
    pub const fn surface_range(&self, term: i32) -> Interval {
        if term == 0 { self.uv.0 } else { self.uv.1 }
    }

    /// What the item is.
    pub const fn kind(&self) -> DataKind {
        self.kind
    }

    /// A new item like this one (not a copy of it in [`same_item`](Self::same_item)'s sense),
    /// holding `law` in place of its law.
    pub(crate) fn fresh_copy(&self, law: Option<Law>) -> Self {
        Self {
            law,
            token: Rc::new(()),
            ..self.clone()
        }
    }

    /// Whether `self` and `other` are copies of one item.
    pub fn same_item(&self, other: &Self) -> bool {
        Rc::ptr_eq(&self.token, &other.token)
    }

    /// A straight or ellipse as a vector expression over the item's domain.
    /// Other curves keep their geometry evaluator.
    ///
    /// # Errors
    /// A curve item must carry geometry to construct its expression.
    pub fn law_form(&self) -> crate::Result<Option<Law>> {
        use crate::Class;
        use crate::build::{konst, multi, plus, times, un, vector, x};
        if self.kind != DataKind::Curve {
            return Ok(None);
        }
        let Some(Geometry::Curve(curve)) = self.geometry() else {
            return Err(crate::LawError::Crash("a curve item has no geometry"));
        };
        let components = match curve.as_ref() {
            KernelCurve::Straight {
                root,
                direction,
                scale,
                ..
            } => {
                let t = times(x(0), konst(*scale));
                [
                    (root.x, direction.x),
                    (root.y, direction.y),
                    (root.z, direction.z),
                ]
                .map(|(r, d)| plus(times(t.clone(), konst(d)), konst(r)))
            }
            KernelCurve::Ellipse {
                centre,
                normal,
                major,
                ratio,
                ..
            } => {
                let m = [major.x, major.y, major.z];
                let n = [normal.x, normal.y, normal.z];
                let minor = crate::frame::cross(n, m);
                let origin = [centre.x, centre.y, centre.z];
                let cos = un(Class::Cos, x(0));
                let sin = un(Class::Sin, x(0));
                std::array::from_fn(|i| {
                    let radial = plus(
                        times(cos.clone(), konst(m[i])),
                        times(sin.clone(), konst(minor[i] * ratio)),
                    );
                    plus(radial, konst(origin[i]))
                })
            }
            _ => return Ok(None),
        };
        let (a, b) = self.range;
        Ok(Some(multi(
            Class::Domain,
            vec![vector(components.into()), konst(a), konst(b)],
        )))
    }

    /// The law of a law item.
    pub fn held_law(&self) -> Option<&Law> {
        self.law.as_ref()
    }

    /// The transform of a transform item (`None` for an item made without one).
    pub const fn transf(&self) -> Option<&Transf> {
        self.transf.as_ref()
    }
}
