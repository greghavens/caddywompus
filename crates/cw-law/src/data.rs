//! Law data: the geometry and other values a law expression refers to by position.
//!
//! A law read from a stream is its expression text and a list of data items. The text names an
//! item by its symbol and one-based position (`EDGE1`, `SURF2`); any data symbol names any item,
//! the symbol only says what kind of reference it is. Laws that take data check the item's
//! [`DataKind::type_id`].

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

/// The geometry a curve or surface item holds.
#[derive(Debug, Clone)]
pub enum Geometry {
    /// A curve.
    Curve(Rc<KernelCurve>),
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

    /// The item's own law form, wrapped in its domain: for a curve item, the curve written as
    /// a law when the kernel can write it so (a straight, an ellipse, a degenerate curve and
    /// some intersection curves).
    ///
    /// # Errors
    /// The curve itself is not carried by the item yet.
    pub fn law_form(&self) -> crate::Result<Option<Law>> {
        match self.kind {
            DataKind::Curve => Err(crate::LawError::Unported("the law form of a curve item")),
            _ => Ok(None),
        }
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
