//! §10 dimensions: the base class, the concrete kinds (§10.3), the collection view and the
//! §10.2 creators.
//!
//! The two-phase flow of the reference collapses to one call here: every `add*Dimension`
//! validates its entity arguments, measures the value from the current geometry and records a
//! [`SketchDimension`]. A new dimension measures the current geometry, so nothing moves at
//! creation; `is_driving` stores the caller's flag. Setting the value of a driving
//! dimension moves the geometry to it (`solve` module rules). The reference also creates a
//! `ModelParameter` whose initial value is the measured value (§10.1); the crate has no
//! parameter table (the §9 text precedent).
//!
//! The two surface-based §10.2 creators (`addDistanceBetweenPointAndSurfaceDimension`,
//! `addDistanceBetweenLineAndPlanarSurfaceDimension`) and their §10.3 classes belong with
//! the B-Rep model: their `Base` surface argument (BRepFace / ConstructionPlane) has no
//! representation in this crate.
//!
//! The creators reject in two layers. Argument conversion first: an entity of the wrong
//! family for a typed argument fails with code 2 naming the argument. Then the sketch-side
//! checks, code 3: the same entity given twice, and a driving dimension duplicating an
//! existing driving dimension on the same geometry (see [`Sketch::commit_dimension`]).
//!
//! The §10.1 `parameter` member is absent with the parameter table; §22.1's "Concentric
//! radii 2,3 yield parameter value 1" is reproduced by the dimension's measured `value`.

use crate::entity::{CurveGeometry, CurveKind, EntityId, SketchEntity};
use crate::error::SketchError;
use crate::sketch::Sketch;
use cw_math::{Point3, Tolerance};

/// A dimension id: dimensions are a distinct API class from entities (§10), so they carry
/// their own id space (counting from 0 per sketch, independent of the entity counter).
pub type DimensionId = usize;

/// Dimension orientation (§4.1): the measurement axis of a point-to-point linear dimension.
///
/// | API name | Value | Crate variant |
/// |---|---|---|
/// | `AlignedDimensionOrientation` | 0 | [`DimensionOrientations::Aligned`] — measured along the line joining the points |
/// | `HorizontalDimensionOrientation` | 1 | [`DimensionOrientations::Horizontal`] — measured along sketch X |
/// | `VerticalDimensionOrientation` | 2 | [`DimensionOrientations::Vertical`] — measured along sketch Y |
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DimensionOrientations {
    Aligned,
    Horizontal,
    Vertical,
}

/// Which concrete dimension class a [`SketchDimension`] reports (§10.3). The two
/// surface-based classes are absent (module doc).
#[derive(Clone, Debug, PartialEq)]
pub enum DimensionKind {
    /// `SketchLinearDimension`: `entity_one`/`entity_two` are SketchPoints; the orientation
    /// sets the measurement axis (§10.2).
    Linear {
        entity_one: EntityId,
        entity_two: EntityId,
        orientation: DimensionOrientations,
    },
    /// `SketchOffsetDimension`: `entity_two` is a SketchPoint or a **parallel** SketchLine;
    /// measured perpendicular to `line` (§10.2).
    Offset {
        line: EntityId,
        entity_two: EntityId,
    },
    /// `SketchAngularDimension`: two SketchLines; the text position selects which of the 4
    /// angles is dimensioned at creation (§10.2). `supplementary` keeps that choice: the
    /// measured angle is `π − θ` instead of the angle `θ` between the lines' directions.
    Angular {
        line_one: EntityId,
        line_two: EntityId,
        supplementary: bool,
    },
    /// The angular dimension of three SketchPoints: the angle at `vertex` between the rays to
    /// `first` and `second`, with `supplementary` as in [`Self::Angular`].
    AngularPoints {
        vertex: EntityId,
        first: EntityId,
        second: EntityId,
        supplementary: bool,
    },
    /// `SketchDiameterDimension`: circle or arc; value = twice the radius.
    Diameter { entity: EntityId },
    /// `SketchRadialDimension`: circle or arc; value = the radius.
    Radial { entity: EntityId },
    /// `SketchEllipseMajorRadiusDimension`: requires an ellipse; an elliptical arc fails
    /// code 2 (§22.1).
    EllipseMajorRadius { ellipse: EntityId },
    /// `SketchEllipseMinorRadiusDimension`: as the major-radius creator (§22.1).
    EllipseMinorRadius { ellipse: EntityId },
    /// `SketchConcentricCircleDimension`: two circles/arcs; value = the distance between
    /// the points the text position picks on them (§22.1: concentric radii 2,3 yield 1 in
    /// driving and driven mode).
    ConcentricCircle {
        circle_one: EntityId,
        circle_two: EntityId,
    },
    /// `SketchOffsetCurvesDimension`: created automatically by the offset creators (§13.2:
    /// it has no creator of its own). `offset_constraint` is the index into the sketch's offset
    /// store; retiring an offset renumbers the later dimensions, so the index stays valid.
    OffsetCurves { offset_constraint: usize },
    /// `SketchTangentDistanceDimension`: `entity_one` is a SketchPoint, SketchLine,
    /// SketchCircle or SketchArc; `entity_two` is a SketchCircle or SketchArc. The creation
    /// flags pick which tangent side of each circle is measured; they are not stored —
    /// §10.3 exposes no flag accessor and the duplicate check ignores them.
    TangentDistance {
        entity_one: EntityId,
        entity_two: EntityId,
    },
    /// `SketchLinearDiameterDimension`: `entity_two` is a SketchPoint or a **parallel**
    /// SketchLine; shows **twice** the perpendicular distance about the centerline (§22.1:
    /// the AB-through-D fixture yields 6 for distance 3).
    LinearDiameter {
        line: EntityId,
        entity_two: EntityId,
    },
}

/// A sketch dimension (§10.1 base + §10.3 concrete classes). One struct carries every class;
/// [`DimensionKind`] says which, and the §10.3 accessors return `None` for the members a
/// kind does not have.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchDimension {
    pub(crate) id: DimensionId,
    pub(crate) kind: DimensionKind,
    /// §10.1 `textPosition`: text location in sketch space. For angular dimensions this also
    /// selects the measured sector at creation.
    pub(crate) text_position: Point3,
    /// §10.1 `isDriving`: driving dimensions control geometry; driven ones report only.
    pub(crate) is_driving: bool,
    /// §10.1 `value`: internal units (cm, or rad for the angular dimension). The driving
    /// dimension's parameter initial value is the measured value (§10.1); the crate has no
    /// parameter table (module doc).
    pub(crate) value: f64,
    /// §10.1 `isDeletable`: every sketch dimension reached through the sketch API is
    /// deletable.
    pub(crate) is_deletable: bool,
}

impl SketchDimension {
    /// The dimension id.
    #[must_use]
    pub fn id(&self) -> DimensionId {
        self.id
    }

    /// The concrete class (§10.3).
    #[must_use]
    pub fn kind(&self) -> &DimensionKind {
        &self.kind
    }

    /// §10.1 `textPosition` getter.
    #[must_use]
    pub fn text_position(&self) -> Point3 {
        self.text_position
    }

    /// §10.1 `isDriving` getter.
    #[must_use]
    pub fn is_driving(&self) -> bool {
        self.is_driving
    }

    /// §10.1 `value` getter (cm, or rad for the angular dimension).
    #[must_use]
    pub fn value(&self) -> f64 {
        self.value
    }

    /// §10.1 `isDeletable` getter.
    #[must_use]
    pub fn is_deletable(&self) -> bool {
        self.is_deletable
    }

    /// `SketchLinearDimension::entityOne` / `SketchTangentDistanceDimension::entityOne`
    /// (§10.3); `None` for the other kinds.
    #[must_use]
    pub fn entity_one(&self) -> Option<EntityId> {
        match &self.kind {
            DimensionKind::Linear { entity_one, .. }
            | DimensionKind::TangentDistance { entity_one, .. } => Some(*entity_one),
            _ => None,
        }
    }

    /// `SketchLinearDimension::entityTwo` / `SketchOffsetDimension::entityTwo` /
    /// `SketchLinearDiameterDimension::entityTwo` (§10.3); `None` for the other kinds.
    #[must_use]
    pub fn entity_two(&self) -> Option<EntityId> {
        match &self.kind {
            DimensionKind::Linear { entity_two, .. }
            | DimensionKind::Offset { entity_two, .. }
            | DimensionKind::LinearDiameter { entity_two, .. } => Some(*entity_two),
            _ => None,
        }
    }

    /// `SketchOffsetDimension::line` / `SketchLinearDiameterDimension::line` (§10.3);
    /// `None` for the other kinds.
    #[must_use]
    pub fn line(&self) -> Option<EntityId> {
        match &self.kind {
            DimensionKind::Offset { line, .. } | DimensionKind::LinearDiameter { line, .. } => {
                Some(*line)
            }
            _ => None,
        }
    }

    /// `SketchAngularDimension::lineOne` (§10.3); `None` for the other kinds.
    #[must_use]
    pub fn line_one(&self) -> Option<EntityId> {
        match &self.kind {
            DimensionKind::Angular { line_one, .. } => Some(*line_one),
            _ => None,
        }
    }

    /// `SketchAngularDimension::lineTwo` (§10.3); `None` for the other kinds.
    #[must_use]
    pub fn line_two(&self) -> Option<EntityId> {
        match &self.kind {
            DimensionKind::Angular { line_two, .. } => Some(*line_two),
            _ => None,
        }
    }

    /// `SketchDiameterDimension::entity` / `SketchRadialDimension::entity` (§10.3);
    /// `None` for the other kinds.
    #[must_use]
    pub fn entity(&self) -> Option<EntityId> {
        match &self.kind {
            DimensionKind::Diameter { entity } | DimensionKind::Radial { entity } => Some(*entity),
            _ => None,
        }
    }

    /// `SketchEllipseMajorRadiusDimension::ellipse` /
    /// `SketchEllipseMinorRadiusDimension::ellipse` (§10.3); `None` for the other kinds.
    #[must_use]
    pub fn ellipse(&self) -> Option<EntityId> {
        match &self.kind {
            DimensionKind::EllipseMajorRadius { ellipse }
            | DimensionKind::EllipseMinorRadius { ellipse } => Some(*ellipse),
            _ => None,
        }
    }

    /// `SketchConcentricCircleDimension::circleOne` (§10.3); `None` for the other kinds.
    #[must_use]
    pub fn circle_one(&self) -> Option<EntityId> {
        match &self.kind {
            DimensionKind::ConcentricCircle { circle_one, .. } => Some(*circle_one),
            _ => None,
        }
    }

    /// `SketchConcentricCircleDimension::circleTwo` (§10.3); `None` for the other kinds.
    #[must_use]
    pub fn circle_two(&self) -> Option<EntityId> {
        match &self.kind {
            DimensionKind::ConcentricCircle { circle_two, .. } => Some(*circle_two),
            _ => None,
        }
    }

    /// `SketchLinearDimension::orientation` (§10.3); `None` for the other kinds.
    #[must_use]
    pub fn orientation(&self) -> Option<DimensionOrientations> {
        match &self.kind {
            DimensionKind::Linear { orientation, .. } => Some(*orientation),
            _ => None,
        }
    }

    /// `SketchOffsetCurvesDimension::offsetConstraint` (§10.3): the index into the sketch's
    /// offset store (resolve through [`Sketch::offset_constraints`]); `None` for the other
    /// kinds.
    #[must_use]
    pub fn offset_constraint(&self) -> Option<usize> {
        match &self.kind {
            DimensionKind::OffsetCurves { offset_constraint } => Some(*offset_constraint),
            _ => None,
        }
    }

    /// `SketchTangentDistanceDimension::circleOrArc` (§10.3); `None` for the other kinds.
    #[must_use]
    pub fn circle_or_arc(&self) -> Option<EntityId> {
        match &self.kind {
            DimensionKind::TangentDistance { entity_two, .. } => Some(*entity_two),
            _ => None,
        }
    }
}

impl DimensionKind {
    /// Does this kind dimension `id` (any of its entity members equal `id`)? The
    /// store's dangling-reference invariant uses it when an entity is deleted; the
    /// `OffsetCurves` kind dimensions an offset constraint, not an entity, so it never
    /// matches.
    pub(crate) fn references(&self, id: EntityId) -> bool {
        match self {
            DimensionKind::Linear {
                entity_one,
                entity_two,
                ..
            }
            | DimensionKind::Offset {
                line: entity_one,
                entity_two,
            }
            | DimensionKind::LinearDiameter {
                line: entity_one,
                entity_two,
            }
            | DimensionKind::TangentDistance {
                entity_one,
                entity_two,
            } => *entity_one == id || *entity_two == id,
            DimensionKind::Angular {
                line_one, line_two, ..
            } => *line_one == id || *line_two == id,
            DimensionKind::AngularPoints {
                vertex,
                first,
                second,
                ..
            } => [*vertex, *first, *second].contains(&id),
            DimensionKind::Diameter { entity }
            | DimensionKind::Radial { entity }
            | DimensionKind::EllipseMajorRadius { ellipse: entity }
            | DimensionKind::EllipseMinorRadius { ellipse: entity } => *entity == id,
            DimensionKind::ConcentricCircle {
                circle_one,
                circle_two,
            } => *circle_one == id || *circle_two == id,
            DimensionKind::OffsetCurves { .. } => false,
        }
    }
}

/// The duplicate-check class of a dimension kind (§10.1): Aligned distance and offset
/// dimensions share one linear class; Horizontal and Vertical distances, angular,
/// diameter, radial, the two ellipse radii, concentric circle, tangent distance and linear
/// diameter are each their own. Offset-curves dimensions are never compared.
fn duplicate_class(kind: &DimensionKind) -> Option<u8> {
    Some(match kind {
        DimensionKind::Linear {
            orientation: DimensionOrientations::Aligned,
            ..
        }
        | DimensionKind::Offset { .. } => 0,
        DimensionKind::Linear {
            orientation: DimensionOrientations::Horizontal,
            ..
        } => 1,
        DimensionKind::Linear {
            orientation: DimensionOrientations::Vertical,
            ..
        } => 2,
        DimensionKind::Angular { .. } | DimensionKind::AngularPoints { .. } => 3,
        DimensionKind::Diameter { .. } => 4,
        DimensionKind::Radial { .. } => 5,
        DimensionKind::EllipseMajorRadius { .. } => 6,
        DimensionKind::EllipseMinorRadius { .. } => 7,
        DimensionKind::ConcentricCircle { .. } => 8,
        DimensionKind::TangentDistance { .. } => 9,
        DimensionKind::LinearDiameter { .. } => 10,
        DimensionKind::OffsetCurves { .. } => return None,
    })
}

/// The dimensioned geometries of a kind, in argument order.
impl DimensionKind {
    /// The kind with every dimensioned entity replaced through `f`; `None` when `f` has no
    /// replacement for one of them, or for the offset-curves kind, which dimensions an
    /// offset constraint rather than entities.
    pub(crate) fn remapped(&self, f: impl Fn(EntityId) -> Option<EntityId>) -> Option<Self> {
        Some(match self {
            Self::Linear {
                entity_one,
                entity_two,
                orientation,
            } => Self::Linear {
                entity_one: f(*entity_one)?,
                entity_two: f(*entity_two)?,
                orientation: *orientation,
            },
            Self::Offset { line, entity_two } => Self::Offset {
                line: f(*line)?,
                entity_two: f(*entity_two)?,
            },
            Self::Angular {
                line_one,
                line_two,
                supplementary,
            } => Self::Angular {
                line_one: f(*line_one)?,
                line_two: f(*line_two)?,
                supplementary: *supplementary,
            },
            Self::AngularPoints {
                vertex,
                first,
                second,
                supplementary,
            } => Self::AngularPoints {
                vertex: f(*vertex)?,
                first: f(*first)?,
                second: f(*second)?,
                supplementary: *supplementary,
            },
            Self::Diameter { entity } => Self::Diameter {
                entity: f(*entity)?,
            },
            Self::Radial { entity } => Self::Radial {
                entity: f(*entity)?,
            },
            Self::EllipseMajorRadius { ellipse } => Self::EllipseMajorRadius {
                ellipse: f(*ellipse)?,
            },
            Self::EllipseMinorRadius { ellipse } => Self::EllipseMinorRadius {
                ellipse: f(*ellipse)?,
            },
            Self::ConcentricCircle {
                circle_one,
                circle_two,
            } => Self::ConcentricCircle {
                circle_one: f(*circle_one)?,
                circle_two: f(*circle_two)?,
            },
            Self::OffsetCurves { .. } => return None,
            Self::TangentDistance {
                entity_one,
                entity_two,
            } => Self::TangentDistance {
                entity_one: f(*entity_one)?,
                entity_two: f(*entity_two)?,
            },
            Self::LinearDiameter { line, entity_two } => Self::LinearDiameter {
                line: f(*line)?,
                entity_two: f(*entity_two)?,
            },
        })
    }

    /// True for a horizontal or vertical linear dimension, which only holds while the
    /// sketch axes keep their directions.
    pub(crate) fn is_axis_bound(&self) -> bool {
        matches!(
            self,
            Self::Linear {
                orientation: DimensionOrientations::Horizontal | DimensionOrientations::Vertical,
                ..
            }
        )
    }
}

pub(crate) fn geometries(kind: &DimensionKind) -> Vec<EntityId> {
    match kind {
        DimensionKind::Linear {
            entity_one,
            entity_two,
            ..
        }
        | DimensionKind::TangentDistance {
            entity_one,
            entity_two,
        } => vec![*entity_one, *entity_two],
        DimensionKind::Offset { line, entity_two }
        | DimensionKind::LinearDiameter { line, entity_two } => vec![*line, *entity_two],
        DimensionKind::Angular {
            line_one, line_two, ..
        } => vec![*line_one, *line_two],
        DimensionKind::AngularPoints {
            vertex,
            first,
            second,
            ..
        } => vec![*first, *vertex, *second],
        DimensionKind::ConcentricCircle {
            circle_one,
            circle_two,
        } => vec![*circle_one, *circle_two],
        DimensionKind::Diameter { entity }
        | DimensionKind::Radial { entity }
        | DimensionKind::EllipseMajorRadius { ellipse: entity }
        | DimensionKind::EllipseMinorRadius { ellipse: entity } => vec![*entity],
        DimensionKind::OffsetCurves { .. } => Vec::new(),
    }
}

/// Do two kinds dimension the same geometry in the duplicate-check sense: the same class,
/// the same number of geometries, and the same geometries — in argument order for the
/// angular kind, as a set for every other kind. Side flags, orientations beyond the class
/// and text points are not compared.
fn same_signature(a: &DimensionKind, b: &DimensionKind) -> bool {
    let (Some(ca), Some(cb)) = (duplicate_class(a), duplicate_class(b)) else {
        return false;
    };
    let (ga, gb) = (geometries(a), geometries(b));
    if ca != cb || ga.len() != gb.len() {
        return false;
    }
    if ca == 3 {
        ga == gb
    } else {
        ga.iter().all(|g| gb.contains(g))
    }
}

/// The perpendicular distance from `p` to the infinite line through `line` (the §10.2
/// reading: the distance is measured perpendicular to `line`). `dir` must be non-degenerate
/// (the callers reject zero-length lines first).
pub(crate) fn point_line_distance(p: Point3, line: &crate::entity::SketchLine) -> f64 {
    let dir = line.direction();
    (p - line.start()).cross(dir).length() / dir.length()
}

/// The offset dimension between `line` and a second line (§10.2): the line through the
/// text point perpendicular to `line` meets `line` and the infinite line through `other`;
/// the value is the distance between those two points. For parallel lines this is their
/// perpendicular distance whatever the text point. `None` when `other` runs perpendicular
/// to `line` (the perpendicular never meets it).
pub(crate) fn offset_between_lines(
    line: &crate::entity::SketchLine,
    other: &crate::entity::SketchLine,
    text: Point3,
) -> Option<f64> {
    let d = line.direction().normalized();
    let foot = line.start() + d * (text - line.start()).dot(d);
    // The other line in the frame (along d, across d): solve for the point of `other`
    // whose coordinate along d equals the foot's.
    let along = |p: Point3| (p - line.start()).dot(d);
    let od = other.direction();
    let rate = od.dot(d);
    if rate.abs() <= f64::EPSILON * od.length() {
        return None;
    }
    let s = (along(foot) - along(other.start())) / rate;
    let meet = other.start() + od * s;
    Some(meet.distance_to(foot))
}

/// The angular dimension's value (§10.2): the text point picks one of the four sectors
/// the two lines make. With `d1`, `d2` the lines' unit start→end directions and `Q1`, `Q2`
/// the feet of the text point on lines one and two, `a = (T − Q2)·d1` and
/// `b = (T − Q1)·d2` have the signs of the text point's coordinates along `d1` and `d2`
/// from the vertex. Sectors 0 (+d1, +d2) and 2 (−d1, −d2) measure the angle θ between the
/// directions; sectors 1 and 3 measure π − θ. A text point at the vertex picks sector 0;
/// parallel lines measure θ. Returns `(value, supplementary)`.
pub(crate) fn angular_value(
    one: &crate::entity::SketchLine,
    two: &crate::entity::SketchLine,
    text: Point3,
) -> (f64, bool) {
    const SECTOR_TOL: f64 = 1e-7;
    let (d1, d2) = (one.direction().normalized(), two.direction().normalized());
    let theta = d1.angle_to(d2);
    if d1.cross(d2).length() <= Tolerance::GLOBAL.equal_vector {
        return (theta, false);
    }
    let foot = |l: &crate::entity::SketchLine, d: cw_math::Vector3| {
        l.start() + d * (text - l.start()).dot(d)
    };
    let a = (text - foot(two, d2)).dot(d1);
    let b = (text - foot(one, d1)).dot(d2);
    if a.abs() < SECTOR_TOL && b.abs() < SECTOR_TOL {
        return (theta, false);
    }
    let supplementary = (a >= SECTOR_TOL) != (b >= SECTOR_TOL);
    if supplementary {
        (std::f64::consts::PI - theta, true)
    } else {
        (theta, false)
    }
}

/// The circle or arc of a curve as (centre, radius, unit normal, arc span), the span
/// `None` for a full circle.
fn circle_data(curve: &crate::entity::SketchCurve) -> Option<(Point3, f64, cw_math::Vector3)> {
    match curve.geometry() {
        CurveGeometry::Circle(c) => Some((c.center(), c.radius(), c.normal())),
        CurveGeometry::Arc(a) => Some((a.center(), a.radius(), a.normal())),
        _ => None,
    }
}

/// The point of a circle or arc nearest `p` (for an arc, on the arc itself — it can be
/// an end point).
fn nearest_on_circle_family(curve: &crate::entity::SketchCurve, p: Point3) -> Option<Point3> {
    let (c, r, n) = circle_data(curve)?;
    let radial = (p - c) - n * (p - c).dot(n);
    let on_circle = match radial.try_normalized() {
        Some(u) => c + u * r,
        None => match curve.geometry() {
            CurveGeometry::Arc(a) => a.start_point(),
            CurveGeometry::Circle(ci) => c + ci.reference_vector() * r,
            _ => return None,
        },
    };
    match curve.geometry() {
        CurveGeometry::Arc(a) => {
            let inside = {
                let u = a.reference_vector();
                let v = a.normal().cross(u);
                let d = on_circle - c;
                let angle = d.dot(v).atan2(d.dot(u));
                (angle - a.start_angle()).rem_euclid(std::f64::consts::TAU) <= a.sweep()
            };
            if inside {
                Some(on_circle)
            } else {
                let (s, e) = (a.start_point(), a.end_point());
                Some(if s.distance_to(p) <= e.distance_to(p) {
                    s
                } else {
                    e
                })
            }
        }
        _ => Some(on_circle),
    }
}

/// The concentric-circle dimension's value (§10.2): the linear distance between two points
/// chosen from the text point `t`. `p1`/`p2` are the points of circle one/two nearest `t`
/// and `L` the line through circle one's centre `c1` and `t`. Both on `L`: kept. Only `p1`
/// on `L`: `p1` moves to `c1 + r1·unit(p2 − c1)`. Otherwise `p2` moves to
/// `c1 + r2·unit(p1 − c1)`. Concentric circles give `|r1 − r2|` whatever the order.
pub(crate) fn concentric_value(
    one: &crate::entity::SketchCurve,
    two: &crate::entity::SketchCurve,
    t: Point3,
) -> Option<f64> {
    const ON_LINE_TOL: f64 = 1e-10;
    let (c1, r1, _) = circle_data(one)?;
    let (_, r2, _) = circle_data(two)?;
    let mut p1 = nearest_on_circle_family(one, t)?;
    let mut p2 = nearest_on_circle_family(two, t)?;
    let on_line = |p: Point3| match (t - c1).try_normalized() {
        Some(u) => {
            let d = p - c1;
            (d - u * d.dot(u)).length() <= ON_LINE_TOL
        }
        None => true,
    };
    if on_line(p1) && on_line(p2) {
    } else if on_line(p1) {
        p1 = c1 + (p2 - c1).try_normalized()? * r1;
    } else {
        p2 = c1 + (p1 - c1).try_normalized()? * r2;
    }
    Some(p2.distance_to(p1))
}

/// The circle/arc radius for the value computations (the kind gates guarantee the variant).
pub(crate) fn circle_family_radius(curve: &crate::entity::SketchCurve) -> f64 {
    match curve.geometry() {
        CurveGeometry::Circle(c) => c.radius(),
        CurveGeometry::Arc(a) => a.radius(),
        _ => 0.0,
    }
}

/// The tangent-distance dimension's value (§10.2). Tangent points are taken on the full
/// circle of each circle or arc; `near_two` (`isCloseToEnityOne`) picks the side of
/// entityTwo nearer entityOne, `near_one` (`isCloseToEnityTwo`) the side of a circular
/// entityOne nearer entityTwo. A point at circle two's centre or on it, coincident centres
/// and entities off circle two's plane fail with code 2.
pub(crate) fn tangent_value(
    one: &SketchEntity,
    near_one: bool,
    two: &crate::entity::SketchCurve,
    near_two: bool,
) -> Result<f64, SketchError> {
    const TANGENT_TOL: f64 = 1e-6;
    let search = SketchError::InternalValidation("tangent_point_search");
    let (c2, r2, n2) = circle_data(two).ok_or(SketchError::InvalidGeometry("entity_two_circle"))?;
    let off_plane = |p: Point3| (p - c2).dot(n2).abs() > TANGENT_TOL;
    let s2 = if near_two { 1.0 } else { -1.0 };
    match one {
        SketchEntity::Point(p) => {
            let p = p.geometry();
            if off_plane(p) {
                return Err(search);
            }
            let d = p.distance_to(c2);
            if d <= TANGENT_TOL || (d - r2).abs() <= TANGENT_TOL {
                return Err(search);
            }
            Ok((d - s2 * r2).abs())
        }
        SketchEntity::Curve(c) => match c.geometry() {
            CurveGeometry::Line(l) => {
                if off_plane(l.start()) || off_plane(l.end()) {
                    return Err(search);
                }
                let h = point_line_distance(c2, l);
                Ok((h - s2 * r2).abs())
            }
            CurveGeometry::Circle(_) | CurveGeometry::Arc(_) => {
                let (c1, r1, n1) = circle_data(c).ok_or(search.clone())?;
                if off_plane(c1) || n1.cross(n2).length() > TANGENT_TOL {
                    return Err(search);
                }
                let d = c1.distance_to(c2);
                if d <= TANGENT_TOL {
                    return Err(search);
                }
                let s1 = if near_one { 1.0 } else { -1.0 };
                Ok((d - s2 * r2 - s1 * r1).abs())
            }
            _ => Err(SketchError::InvalidGeometry("entity_one_unsupported")),
        },
        SketchEntity::Text(_) => Err(SketchError::InvalidGeometry("entity_one_unsupported")),
    }
}

impl Sketch {
    /// Resolve an entity id to a SketchPoint (§10.2: points only): a missing id or any
    /// other entity kind fails the argument conversion with code 2 naming the argument.
    fn require_point_entity(
        &self,
        id: EntityId,
        name: &'static str,
    ) -> Result<&crate::entity::SketchPoint, SketchError> {
        match self.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => Ok(p),
            _ => Err(SketchError::InternalValidation(name)),
        }
    }

    /// Resolve an entity id to a SketchLine: a missing id or any other entity kind fails
    /// the argument conversion with code 2 naming the argument.
    fn require_line_entity(
        &self,
        id: EntityId,
        name: &'static str,
    ) -> Result<&crate::entity::SketchLine, SketchError> {
        match self.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) => match c.geometry() {
                CurveGeometry::Line(l) => Ok(l),
                _ => Err(SketchError::InternalValidation(name)),
            },
            _ => Err(SketchError::InternalValidation(name)),
        }
    }

    /// Resolve an entity id to a SketchCurve of one of `allowed` kinds: a missing id, a
    /// non-curve or a disallowed kind fails the argument conversion with code 2.
    fn require_curve_of_kind(
        &self,
        id: EntityId,
        allowed: &[CurveKind],
        name: &'static str,
    ) -> Result<&crate::entity::SketchCurve, SketchError> {
        match self.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) if allowed.contains(&c.kind()) => Ok(c),
            _ => Err(SketchError::InternalValidation(name)),
        }
    }

    /// Is there an existing **driving** dimension with the same signature (§22.1: repeating
    /// a driving dimension raises code 3; a driven one allows a subsequent driving one)?
    /// `except` excludes the dimension being toggled (`set_dimension_is_driving`).
    fn has_driving_twin(&self, kind: &DimensionKind, except: Option<DimensionId>) -> bool {
        self.dimensions
            .iter()
            .any(|d| d.is_driving && Some(d.id) != except && same_signature(&d.kind, kind))
    }

    /// Record a dimension (§10.1). The sketch-side checks run first: the same entity given
    /// twice fails code 3 for driving and driven dimensions alike, then a driving dimension
    /// whose class and geometry already carry a driving dimension fails code 3 (§22.1).
    /// The dimension is then stored with a fresh id; it measures the current geometry, so
    /// nothing moves.
    pub(crate) fn commit_dimension(
        &mut self,
        kind: DimensionKind,
        value: f64,
        text_position: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let g = geometries(&kind);
        if g.len() == 2 && g[0] == g[1] {
            return Err(SketchError::InvalidGeometry("dimension_same_entity"));
        }
        if is_driving && self.has_driving_twin(&kind, None) {
            return Err(SketchError::InvalidGeometry("dimension_duplicate"));
        }
        if is_driving && let Some(Err(e)) = self.clone().solve_new_dimension(None, &kind, value) {
            return Err(e);
        }
        let id = self.next_dimension_id;
        self.next_dimension_id += 1;
        let dimension = SketchDimension {
            id,
            kind,
            text_position,
            is_driving,
            value,
            is_deletable: true,
        };
        self.dimensions.push(dimension.clone());
        Ok(dimension)
    }

    /// §10.2: `addDistanceDimension(pointOne, pointTwo, orientation, textPoint)` — points
    /// only (another kind fails code 2); the orientation sets the measurement axis. The
    /// value is never negative: Aligned is the full point-to-point distance, Horizontal
    /// |Δx| and Vertical |Δy|, whatever the argument order.
    pub fn add_distance_dimension(
        &mut self,
        point_one: EntityId,
        point_two: EntityId,
        orientation: DimensionOrientations,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let p1 = self.require_point_entity(point_one, "pointOne")?.geometry();
        let p2 = self.require_point_entity(point_two, "pointTwo")?.geometry();
        let value = match orientation {
            DimensionOrientations::Aligned => p1.distance_to(p2),
            DimensionOrientations::Horizontal => (p2.x - p1.x).abs(),
            DimensionOrientations::Vertical => (p2.y - p1.y).abs(),
        };
        self.commit_dimension(
            DimensionKind::Linear {
                entity_one: point_one,
                entity_two: point_two,
                orientation,
            },
            value,
            text_point,
            is_driving,
        )
    }

    /// §10.2: `addOffsetDimension(line, entityTwo, textPoint)` — `line` must be a line
    /// (code 2 otherwise); `entityTwo` is a SketchPoint (the perpendicular distance to
    /// `line`) or a SketchLine (the distance along the perpendicular of `line` through the
    /// text point — the two lines need not be parallel; a driving dimension then forces
    /// them). Any other `entityTwo` fails code 3. A zero-length line has no direction and
    /// fails code 3 (it cannot arise in the original, whose sketch lines are never zero-length).
    pub fn add_offset_dimension(
        &mut self,
        line: EntityId,
        entity_two: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let line_curve = *self.require_line_entity(line, "line")?;
        let value = match self.entity_by_id(entity_two) {
            Some(SketchEntity::Point(p)) => {
                if line_curve.is_zero_length() {
                    return Err(SketchError::InvalidGeometry("degenerate_dimension_curve"));
                }
                point_line_distance(p.geometry(), &line_curve)
            }
            Some(SketchEntity::Curve(c)) => match c.geometry() {
                CurveGeometry::Line(other) => {
                    if line_curve.is_zero_length() || other.is_zero_length() {
                        return Err(SketchError::InvalidGeometry("degenerate_dimension_curve"));
                    }
                    offset_between_lines(&line_curve, other, text_point)
                        .ok_or(SketchError::InvalidGeometry("dimension_unsolvable"))?
                }
                _ => return Err(SketchError::InvalidGeometry("entity_two_unsupported")),
            },
            _ => return Err(SketchError::InvalidGeometry("entity_two_unsupported")),
        };
        self.commit_dimension(
            DimensionKind::Offset { line, entity_two },
            value,
            text_point,
            is_driving,
        )
    }

    /// §10.2: `addAngularDimension(lineOne, lineTwo, textPoint)` — both arguments are lines
    /// (code 2 otherwise). The text position picks which of the four angles is measured
    /// ([`angular_value`]); the choice is kept with the dimension. A zero-length line fails
    /// code 3 (a crate-only guard).
    pub fn add_angular_dimension(
        &mut self,
        line_one: EntityId,
        line_two: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let l1 = *self.require_line_entity(line_one, "lineOne")?;
        let l2 = *self.require_line_entity(line_two, "lineTwo")?;
        if l1.is_zero_length() || l2.is_zero_length() {
            return Err(SketchError::InvalidGeometry("degenerate_dimension_curve"));
        }
        let (value, supplementary) = angular_value(&l1, &l2, text_point);
        self.commit_dimension(
            DimensionKind::Angular {
                line_one,
                line_two,
                supplementary,
            },
            value,
            text_point,
            is_driving,
        )
    }

    /// The angular dimension of three different points: the angle at `vertex` between the
    /// rays to `first` and `second`; the text position picks one of the four sectors the
    /// lines through them make, as for two lines.
    pub fn add_three_point_angular_dimension(
        &mut self,
        first: EntityId,
        vertex: EntityId,
        second: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let at = |id: EntityId| match self.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => Ok(p.point),
            _ => Err(SketchError::InternalValidation("point")),
        };
        let (p, v, q) = (at(first)?, at(vertex)?, at(second)?);
        if first == vertex || second == vertex || first == second {
            return Err(SketchError::InvalidGeometry("dimension_same_entity"));
        }
        let rays = [p, q].map(|end| crate::entity::SketchLine::new(v, end));
        if rays.iter().any(crate::entity::SketchLine::is_zero_length) {
            return Err(SketchError::InvalidGeometry("degenerate_dimension_curve"));
        }
        let (value, supplementary) = angular_value(&rays[0], &rays[1], text_point);
        self.commit_dimension(
            DimensionKind::AngularPoints {
                vertex,
                first,
                second,
                supplementary,
            },
            value,
            text_point,
            is_driving,
        )
    }

    /// §10.2: `addDiameterDimension(entity, textPoint)` — circle or arc; value = twice the
    /// radius. Another kind fails the argument conversion with code 2.
    pub fn add_diameter_dimension(
        &mut self,
        entity: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let curve =
            self.require_curve_of_kind(entity, &[CurveKind::Circle, CurveKind::Arc], "entity")?;
        let value = 2.0 * circle_family_radius(curve);
        self.commit_dimension(
            DimensionKind::Diameter { entity },
            value,
            text_point,
            is_driving,
        )
    }

    /// §10.2: `addRadialDimension(entity, textPoint)` — circle or arc; value = the radius.
    /// Another kind fails code 2.
    pub fn add_radial_dimension(
        &mut self,
        entity: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let curve =
            self.require_curve_of_kind(entity, &[CurveKind::Circle, CurveKind::Arc], "entity")?;
        let value = circle_family_radius(curve);
        self.commit_dimension(
            DimensionKind::Radial { entity },
            value,
            text_point,
            is_driving,
        )
    }

    /// §10.2: `addEllipseMajorRadiusDimension(ellipse, textPoint)` — requires a full
    /// ellipse; an elliptical arc or any other kind fails code 2 (§22.1). Value = the
    /// major radius.
    pub fn add_ellipse_major_radius_dimension(
        &mut self,
        ellipse: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        self.ellipse_radius_dimension(ellipse, text_point, is_driving, true)
    }

    /// §10.2: `addEllipseMinorRadiusDimension(ellipse, textPoint)` — as the major-radius
    /// creator (§22.1). Value = the minor radius.
    pub fn add_ellipse_minor_radius_dimension(
        &mut self,
        ellipse: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        self.ellipse_radius_dimension(ellipse, text_point, is_driving, false)
    }

    /// The shared ellipse-radius creator logic: anything but a full ellipse fails the
    /// argument conversion with code 2.
    fn ellipse_radius_dimension(
        &mut self,
        ellipse: EntityId,
        text_point: Point3,
        is_driving: bool,
        major: bool,
    ) -> Result<SketchDimension, SketchError> {
        let curve = self.require_curve_of_kind(ellipse, &[CurveKind::Ellipse], "ellipse")?;
        // The radii in the sketch's labelling (§22.4: a larger minor radius keeps its label).
        let (major_radius, minor_radius) = curve
            .ellipse_radii()
            .ok_or(SketchError::InternalValidation("ellipse"))?;
        let value = if major { major_radius } else { minor_radius };
        let kind = if major {
            DimensionKind::EllipseMajorRadius { ellipse }
        } else {
            DimensionKind::EllipseMinorRadius { ellipse }
        };
        self.commit_dimension(kind, value, text_point, is_driving)
    }

    /// §10.2: `addConcentricCircleDimension(circleOne, circleTwo, textPoint)` — two circles
    /// or arcs (another kind fails code 2); the circles need not be concentric. The value
    /// is the linear distance [`concentric_value`] picks from the text point: `|r1 − r2|`
    /// for concentric circles (§22.1: radii 2, 3 yield 1 in driving and driven mode).
    pub fn add_concentric_circle_dimension(
        &mut self,
        circle_one: EntityId,
        circle_two: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let family = [CurveKind::Circle, CurveKind::Arc];
        let c1 = self.require_curve_of_kind(circle_one, &family, "circleOne")?;
        let c2 = self.require_curve_of_kind(circle_two, &family, "circleTwo")?;
        let value = concentric_value(c1, c2, text_point)
            .ok_or(SketchError::InvalidGeometry("dimension_unsolvable"))?;
        self.commit_dimension(
            DimensionKind::ConcentricCircle {
                circle_one,
                circle_two,
            },
            value,
            text_point,
            is_driving,
        )
    }

    /// §10.2: `addTangentDistanceDimension(entityOne, isCloseToEnityTwo, entityTwo,
    /// isCloseToEnityOne, textPoint)` — `entityOne` is a SketchPoint, SketchLine,
    /// SketchCircle or SketchArc and `entityTwo` a SketchCircle or SketchArc (other kinds
    /// fail code 3). The value is [`tangent_value`]: from a point `d ∓ r₂`, from a line its
    /// perpendicular distance `h` to circle two's centre `h ∓ r₂`, between circles
    /// `|D − s₂·r₂ − s₁·r₁|`. The flags are not stored.
    pub fn add_tangent_distance_dimension(
        &mut self,
        entity_one: EntityId,
        is_close_to_entity_two: bool,
        entity_two: EntityId,
        is_close_to_entity_one: bool,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let one = match self.entity_by_id(entity_one) {
            Some(e @ SketchEntity::Point(_)) => e,
            Some(e @ SketchEntity::Curve(c))
                if matches!(
                    c.kind(),
                    CurveKind::Line | CurveKind::Circle | CurveKind::Arc
                ) =>
            {
                e
            }
            _ => return Err(SketchError::InvalidGeometry("entity_one_unsupported")),
        };
        let two = match self.entity_by_id(entity_two) {
            Some(SketchEntity::Curve(c))
                if matches!(c.kind(), CurveKind::Circle | CurveKind::Arc) =>
            {
                c
            }
            _ => return Err(SketchError::InvalidGeometry("entity_two_circle")),
        };
        let value = tangent_value(one, is_close_to_entity_two, two, is_close_to_entity_one)?;
        self.commit_dimension(
            DimensionKind::TangentDistance {
                entity_one,
                entity_two,
            },
            value,
            text_point,
            is_driving,
        )
    }

    /// §10.2: `addLinearDiameterDimension(centerLine, entityTwo, textPoint)` —
    /// `centerLine` must be a line (code 2 otherwise); `entityTwo` is a SketchPoint or a
    /// SketchLine parallel to the centre line (the global vector tolerance on the unit
    /// directions, either orientation), anything else failing code 3. The value is
    /// **twice** the perpendicular distance about the centre line (§22.1: the AB-through-D
    /// fixture yields 6 for distance 3). A zero-length line fails code 3 (crate-only).
    pub fn add_linear_diameter_dimension(
        &mut self,
        center_line: EntityId,
        entity_two: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let center = *self.require_line_entity(center_line, "centerLine")?;
        if center.is_zero_length() {
            return Err(SketchError::InvalidGeometry("degenerate_dimension_curve"));
        }
        let value = match self.entity_by_id(entity_two) {
            Some(SketchEntity::Point(p)) => 2.0 * point_line_distance(p.geometry(), &center),
            Some(SketchEntity::Curve(c)) => match c.geometry() {
                CurveGeometry::Line(other) => {
                    if other.is_zero_length() {
                        return Err(SketchError::InvalidGeometry("degenerate_dimension_curve"));
                    }
                    if center.direction().is_parallel_to(other.direction()) != Ok(true) {
                        return Err(SketchError::InvalidGeometry("not_parallel"));
                    }
                    2.0 * point_line_distance(other.start(), &center)
                }
                _ => return Err(SketchError::InvalidGeometry("entity_two_unsupported")),
            },
            _ => return Err(SketchError::InvalidGeometry("entity_two_unsupported")),
        };
        self.commit_dimension(
            DimensionKind::LinearDiameter {
                line: center_line,
                entity_two,
            },
            value,
            text_point,
            is_driving,
        )
    }

    /// §10.1 `value` setter. A **driven** dimension is read-only and the set fails code 3
    /// with the read-only meaning. A
    /// driving dimension moves its geometry to the new value first (`solve` module rules:
    /// the second entity moves, shared points carry the curves attached to them); a value
    /// that is not finite and positive, a kind the crate cannot drive, or a result that
    /// breaks another constraint or driving dimension fails code 3 and changes nothing; a value
    /// no geometry can reach is taken and nothing moves. An
    /// unknown id fails code 4 (the dimension no longer exists).
    pub fn set_dimension_value(&mut self, id: DimensionId, value: f64) -> Result<(), SketchError> {
        let (kind, is_driving) = self
            .dimensions
            .iter()
            .find(|d| d.id == id)
            .map(|d| (d.kind.clone(), d.is_driving))
            .ok_or(SketchError::Deleted)?;
        if !is_driving {
            return Err(SketchError::InvalidGeometry("driven_dimension_read_only"));
        }
        if !value.is_finite() || value <= 0.0 {
            return Err(SketchError::InvalidArgument("dimensionValue"));
        }
        let mut solved = self.clone();
        match solved.solve_dimension_value(id, value) {
            Some(Ok(())) => self.restore(solved),
            // A value the sketch cannot reach is still taken: the geometry stays where it
            // is, unsolved.
            Some(Err(SketchError::InvalidGeometry("failed_to_solve"))) => {}
            Some(Err(e)) => return Err(e),
            None => {
                let (before, contacts) = (self.clone(), self.contacts());
                self.drive_dimension(id, &kind, value)?;
                // Curves that touched go on touching, or the value is refused.
                let held = geometries(&kind).first().copied().unwrap_or_default();
                if !self.keep_contacts(&contacts, held) {
                    self.restore(before);
                    return Err(SketchError::InvalidGeometry("dimension_conflict"));
                }
            }
        }
        if let Some(d) = self.dimensions.iter_mut().find(|d| d.id == id) {
            d.value = value;
        }
        Ok(())
    }

    /// Whether the geometry has the value of the dimension `id`; true for the kinds that are
    /// not measured again.
    #[must_use]
    pub fn dimension_is_met(&self, id: DimensionId) -> bool {
        self.dimensions.iter().find(|d| d.id == id).is_none_or(|d| {
            let plan = crate::edit_plan::EditPlan::default();
            self.measure_dimension(&plan, &d.kind, d.text_position)
                .is_none_or(|v| (v - d.value).abs() <= 1e-6 * d.value.abs().max(1.0))
        })
    }

    /// §10.1 `isDriving` setter. Setting the value the dimension already has succeeds
    /// without any check. Turning a driven dimension driving re-solves the sketch with it
    /// active; another driving dimension on the same geometry over-constrains that solve,
    /// which fails code 3 and leaves the dimension driven. Turning a driving dimension
    /// driven always succeeds here (the crate has no parameter table, so nothing can
    /// reference its parameter). An unknown id fails code 4.
    pub fn set_dimension_is_driving(
        &mut self,
        id: DimensionId,
        is_driving: bool,
    ) -> Result<(), SketchError> {
        let (kind, current, value) = self
            .dimensions
            .iter()
            .find(|d| d.id == id)
            .map(|d| (d.kind.clone(), d.is_driving, d.value))
            .ok_or(SketchError::Deleted)?;
        if current == is_driving {
            return Ok(());
        }
        if is_driving && self.has_driving_twin(&kind, Some(id)) {
            return Err(SketchError::InvalidGeometry("dimension_over_constrained"));
        }
        if is_driving && let Some(Err(e)) = self.clone().solve_new_dimension(Some(id), &kind, value)
        {
            return Err(e);
        }
        match self.dimensions.iter_mut().find(|d| d.id == id) {
            None => Err(SketchError::Deleted),
            Some(d) => {
                d.is_driving = is_driving;
                Ok(())
            }
        }
    }

    /// §10.1 `textPosition` setter (sketch space). No check is made; an angular dimension
    /// keeps the sector its text position picked at creation. An unknown id fails code 4.
    pub fn set_dimension_text_position(
        &mut self,
        id: DimensionId,
        text_position: Point3,
    ) -> Result<(), SketchError> {
        match self.dimensions.iter_mut().find(|d| d.id == id) {
            None => Err(SketchError::Deleted),
            Some(d) => {
                d.text_position = text_position;
                Ok(())
            }
        }
    }

    /// §10.1 `deleteMe`: deletes the dimension (and its parameter — unrepresentable, the
    /// crate has no parameter table). Fails (`false`) when the id is unknown or
    /// `isDeletable` is false. A deleted dimension clears any [`OffsetConstraint`] link
    /// pointing at it (§13.2's "null" arm): the offset constraint stays.
    pub fn delete_dimension(&mut self, id: DimensionId) -> bool {
        match self.dimensions.iter().position(|d| d.id == id) {
            None => false,
            Some(index) if !self.dimensions[index].is_deletable => false,
            Some(index) => {
                self.dimensions.remove(index);
                for offset in &mut self.offsets {
                    if offset.dimension == Some(id) {
                        offset.dimension = None;
                    }
                }
                true
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::{SketchCurve, SketchEntity as SE, SketchLine};
    use crate::error::SketchErrorCode;
    use cw_geom::{Circle3D, Ellipse3D, EllipticalArc3D};
    use cw_math::{Matrix4, Vector3};

    const ORIGIN: Point3 = Point3::new(0.0, 0.0, 0.0);

    fn sketch() -> Sketch {
        Sketch::new("Dimensions", Matrix4::IDENTITY)
    }

    fn push_point(s: &mut Sketch, p: Point3) -> EntityId {
        s.add_raw_point(p)
    }

    fn push_line(s: &mut Sketch, start: Point3, end: Point3) -> EntityId {
        let line = SketchLine::new(start, end);
        s.push_curve(CurveKind::Line, CurveGeometry::Line(line), vec![])
    }

    fn push_circle(s: &mut Sketch, center: Point3, radius: f64) -> EntityId {
        let circle = Circle3D::create_proper(center, Vector3::Z, radius).expect("circle");
        s.push_curve(CurveKind::Circle, CurveGeometry::Circle(circle), vec![])
    }

    fn push_ellipse(s: &mut Sketch, major: f64, minor: f64) -> EntityId {
        let ellipse = Ellipse3D::create_proper(ORIGIN, Vector3::Z, Vector3::X, major, minor)
            .expect("ellipse");
        s.push_curve(CurveKind::Ellipse, CurveGeometry::Ellipse(ellipse), vec![])
    }

    fn push_elliptical_arc(s: &mut Sketch, major: f64, minor: f64) -> EntityId {
        let arc =
            EllipticalArc3D::create_proper(ORIGIN, Vector3::Z, Vector3::X, major, minor, 0.0, 2.0)
                .expect("arc");
        s.push_curve(
            CurveKind::EllipticalArc,
            CurveGeometry::EllipticalArc(arc),
            vec![],
        )
    }

    /// The owned SketchCurve an id refers to (the offset-input pattern).
    fn curve_of(s: &Sketch, id: EntityId) -> SketchCurve {
        match s.entity_by_id(id).expect("entity") {
            SE::Curve(c) => c.clone(),
            _ => panic!("not a curve"),
        }
    }

    fn dimension_of(s: &Sketch, id: DimensionId) -> SketchDimension {
        s.dimension_by_id(id).expect("dimension").clone()
    }

    #[test]
    fn distance_dimension_orientations() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(3.0, 4.0, 0.0));
        let aligned = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("aligned");
        assert_eq!(aligned.value(), 5.0);
        let horizontal = s
            .add_distance_dimension(a, b, DimensionOrientations::Horizontal, ORIGIN, true)
            .expect("horizontal");
        assert_eq!(horizontal.value(), 3.0);
        // With the aligned and horizontal distances driving, the vertical one is implied
        // (over-constrained); as a driven dimension it measures.
        assert_eq!(
            s.add_distance_dimension(a, b, DimensionOrientations::Vertical, ORIGIN, true),
            Err(SketchError::InvalidGeometry("over_constrained"))
        );
        let vertical = s
            .add_distance_dimension(a, b, DimensionOrientations::Vertical, ORIGIN, false)
            .expect("vertical");
        assert_eq!(vertical.value(), 4.0);
        // §10.3 accessors.
        assert_eq!(
            aligned.kind(),
            &DimensionKind::Linear {
                entity_one: a,
                entity_two: b,
                orientation: DimensionOrientations::Aligned,
            }
        );
        assert_eq!(aligned.entity_one(), Some(a));
        assert_eq!(aligned.entity_two(), Some(b));
        assert_eq!(aligned.orientation(), Some(DimensionOrientations::Aligned));
        assert_eq!(aligned.line(), None);
        assert!(aligned.is_driving());
        assert!(aligned.is_deletable());
    }

    #[test]
    fn distance_dimension_requires_points() {
        let mut s = sketch();
        let p = push_point(&mut s, ORIGIN);
        let l = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        // A line is not a point: the argument conversion fails with code 2.
        let err = s
            .add_distance_dimension(p, l, DimensionOrientations::Aligned, ORIGIN, true)
            .expect_err("line");
        assert_eq!(err, SketchError::InternalValidation("pointTwo"));
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        let err = s
            .add_distance_dimension(l, p, DimensionOrientations::Aligned, ORIGIN, true)
            .expect_err("line first");
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        // A missing id: code 2 as well.
        assert_eq!(
            s.add_distance_dimension(99, p, DimensionOrientations::Aligned, ORIGIN, true),
            Err(SketchError::InternalValidation("pointOne"))
        );
    }

    #[test]
    fn offset_dimension_point_and_parallel_line() {
        let mut s = sketch();
        let l = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        let p = push_point(&mut s, Point3::new(2.0, 3.0, 0.0));
        let d = s
            .add_offset_dimension(l, p, ORIGIN, true)
            .expect("point offset");
        assert_eq!(d.value(), 3.0);
        assert_eq!(
            d.kind(),
            &DimensionKind::Offset {
                line: l,
                entity_two: p
            }
        );
        // A parallel line measures the same perpendicular distance.
        let l2 = push_line(
            &mut s,
            Point3::new(0.0, 3.0, 0.0),
            Point3::new(10.0, 3.0, 0.0),
        );
        let d2 = s
            .add_offset_dimension(l, l2, ORIGIN, true)
            .expect("parallel line");
        assert_eq!(d2.value(), 3.0);
    }

    #[test]
    fn offset_dimension_gates() {
        let mut s = sketch();
        let l = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        let c = push_circle(&mut s, Point3::new(20.0, 0.0, 0.0), 1.0);
        let p = push_point(&mut s, ORIGIN);
        // entityTwo of an unsupported kind: code 3.
        let err = s
            .add_offset_dimension(l, c, ORIGIN, true)
            .expect_err("circle");
        assert_eq!(err, SketchError::InvalidGeometry("entity_two_unsupported"));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // A point is not a line: code 2.
        let err = s
            .add_offset_dimension(p, l, ORIGIN, true)
            .expect_err("point");
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        // A zero-length line has no direction (a crate-only guard, code 3).
        let z = push_line(&mut s, ORIGIN, ORIGIN);
        assert_eq!(
            s.add_offset_dimension(z, p, ORIGIN, true),
            Err(SketchError::InvalidGeometry("degenerate_dimension_curve"))
        );
        // A missing id: code 2.
        assert_eq!(
            s.add_offset_dimension(99, p, ORIGIN, true)
                .expect_err("missing")
                .code(),
            SketchErrorCode::InternalValidationError
        );
    }

    #[test]
    fn angular_dimension_value() {
        let mut s = sketch();
        let h = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let v = push_line(&mut s, ORIGIN, Point3::new(0.0, 1.0, 0.0));
        let d = s
            .add_angular_dimension(h, v, ORIGIN, true)
            .expect("angular");
        assert!((d.value() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert_eq!(d.line_one(), Some(h));
        assert_eq!(d.line_two(), Some(v));
        // Both lines required: a point fails the conversion with code 2.
        let p = push_point(&mut s, ORIGIN);
        assert_eq!(
            s.add_angular_dimension(h, p, ORIGIN, true),
            Err(SketchError::InternalValidation("lineTwo"))
        );
    }

    #[test]
    fn diameter_and_radial_dimension() {
        let mut s = sketch();
        let c = push_circle(&mut s, ORIGIN, 2.0);
        let dia = s.add_diameter_dimension(c, ORIGIN, true).expect("diameter");
        assert_eq!(dia.value(), 4.0);
        // The driving diameter decides the radius: a driving radius on the same circle
        // fails to solve, a driven one measures it.
        assert_eq!(
            s.add_radial_dimension(c, ORIGIN, true),
            Err(SketchError::InvalidGeometry("failed_to_solve"))
        );
        let rad = s.add_radial_dimension(c, ORIGIN, false).expect("radial");
        assert_eq!(rad.value(), 2.0);
        assert_eq!(dia.entity(), Some(c));
        // An ellipse or a line is not a circle or arc: code 2.
        let e = push_ellipse(&mut s, 3.0, 1.0);
        assert_eq!(
            s.add_diameter_dimension(e, ORIGIN, true),
            Err(SketchError::InternalValidation("entity"))
        );
        let l = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        assert_eq!(
            s.add_radial_dimension(l, ORIGIN, true)
                .expect_err("line")
                .code(),
            SketchErrorCode::InternalValidationError
        );
    }

    #[test]
    fn ellipse_radius_dimensions() {
        let mut s = sketch();
        let e = push_ellipse(&mut s, 3.0, 1.0);
        let major = s
            .add_ellipse_major_radius_dimension(e, ORIGIN, true)
            .expect("major");
        assert_eq!(major.value(), 3.0);
        let minor = s
            .add_ellipse_minor_radius_dimension(e, ORIGIN, true)
            .expect("minor");
        assert_eq!(minor.value(), 1.0);
        assert_eq!(major.ellipse(), Some(e));
        // §22.1: an elliptical arc of radii 3,1 spanning 0…2 raises code 2 in both.
        let arc = push_elliptical_arc(&mut s, 3.0, 1.0);
        let err = s
            .add_ellipse_major_radius_dimension(arc, ORIGIN, true)
            .expect_err("arc major");
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        assert_eq!(
            s.add_ellipse_minor_radius_dimension(arc, ORIGIN, true)
                .expect_err("arc minor")
                .code(),
            SketchErrorCode::InternalValidationError
        );
        // A line or a circle: code 2 as well.
        let l = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let c = push_circle(&mut s, ORIGIN, 1.0);
        for id in [l, c] {
            assert_eq!(
                s.add_ellipse_major_radius_dimension(id, ORIGIN, true),
                Err(SketchError::InternalValidation("ellipse"))
            );
        }
    }

    #[test]
    fn concentric_circle_gap() {
        let mut s = sketch();
        let c1 = push_circle(&mut s, ORIGIN, 2.0);
        let c2 = push_circle(&mut s, ORIGIN, 3.0);
        // §22.1: concentric radii 2 and 3 give a value of 1, driving or driven.
        let d = s
            .add_concentric_circle_dimension(c1, c2, ORIGIN, true)
            .expect("concentric");
        assert_eq!(d.value(), 1.0);
        assert_eq!(d.circle_one(), Some(c1));
        assert_eq!(d.circle_two(), Some(c2));
        // An arc is accepted; a line is not.
        let arc = {
            let a = cw_geom::Arc3D::create_proper(
                ORIGIN,
                Vector3::Z,
                Vector3::X,
                1.0,
                0.0,
                std::f64::consts::PI,
            )
            .expect("arc");
            s.push_curve(CurveKind::Arc, CurveGeometry::Arc(a), vec![])
        };
        assert!(
            s.add_concentric_circle_dimension(c1, arc, ORIGIN, false)
                .is_ok()
        );
        let l = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        assert_eq!(
            s.add_concentric_circle_dimension(c1, l, ORIGIN, true),
            Err(SketchError::InternalValidation("circleTwo"))
        );
    }

    #[test]
    fn linear_diameter_doubles_the_distance() {
        let mut s = sketch();
        let center = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        let d_pt = push_point(&mut s, Point3::new(0.0, 3.0, 0.0));
        // §22.1: the linear diameter relative to AB through D is 6 — distance 3 × 2.
        let d = s
            .add_linear_diameter_dimension(center, d_pt, ORIGIN, true)
            .expect("linear diameter");
        assert_eq!(d.value(), 6.0);
        assert_eq!(d.line(), Some(center));
        assert_eq!(d.entity_two(), Some(d_pt));
        // A parallel line measures from its start point.
        let l2 = push_line(
            &mut s,
            Point3::new(0.0, 3.0, 0.0),
            Point3::new(10.0, 3.0, 0.0),
        );
        assert_eq!(
            s.add_linear_diameter_dimension(center, l2, ORIGIN, true)
                .expect("parallel")
                .value(),
            6.0
        );
        // Non-parallel: code 3.
        let tilted = push_line(&mut s, ORIGIN, Point3::new(5.0, 1.0, 0.0));
        assert_eq!(
            s.add_linear_diameter_dimension(center, tilted, ORIGIN, true),
            Err(SketchError::InvalidGeometry("not_parallel"))
        );
        // A point is not a valid centerLine: code 2.
        assert_eq!(
            s.add_linear_diameter_dimension(d_pt, d_pt, ORIGIN, true),
            Err(SketchError::InternalValidation("centerLine"))
        );
    }

    #[test]
    fn tangent_distance_values() {
        let mut s = sketch();
        let c1 = push_circle(&mut s, ORIGIN, 1.0);
        let c2 = push_circle(&mut s, Point3::new(10.0, 0.0, 0.0), 2.0);
        // Both near-side (both flags true): |10 − 1 − 2| = 7.
        let d = s
            .add_tangent_distance_dimension(c1, true, c2, true, ORIGIN, true)
            .expect("tangent");
        assert_eq!(d.value(), 7.0);
        assert_eq!(d.entity_one(), Some(c1));
        assert_eq!(d.circle_or_arc(), Some(c2));
        // entityOne far side (first flag false): |10 + 1 − 2| = 9. Driven: the flags are
        // creator parameters only, so a second driving dimension on the pair would be a
        // duplicate.
        let d2 = s
            .add_tangent_distance_dimension(c1, false, c2, true, ORIGIN, false)
            .expect("far side");
        assert_eq!(d2.value(), 9.0);
        // A point entityOne (first flag ignored): |10 − 2| = 8 for the near-side tangent.
        let p = push_point(&mut s, ORIGIN);
        let d3 = s
            .add_tangent_distance_dimension(p, false, c2, true, ORIGIN, true)
            .expect("point entity");
        assert_eq!(d3.value(), 8.0);
        // entityTwo must be a circle or arc; entityOne a point, line, circle or arc.
        let l = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        assert_eq!(
            s.add_tangent_distance_dimension(p, true, l, true, ORIGIN, true),
            Err(SketchError::InvalidGeometry("entity_two_circle"))
        );
        let e = push_ellipse(&mut s, 3.0, 1.0);
        let err = s
            .add_tangent_distance_dimension(e, true, c2, true, ORIGIN, true)
            .expect_err("ellipse");
        assert_eq!(err, SketchError::InvalidGeometry("entity_one_unsupported"));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    }

    #[test]
    fn duplicate_driving_dimension_fails_code_3() {
        let mut s = sketch();
        let c1 = push_circle(&mut s, ORIGIN, 2.0);
        let c2 = push_circle(&mut s, ORIGIN, 3.0);
        s.add_concentric_circle_dimension(c1, c2, ORIGIN, true)
            .expect("first driving");
        // §22.1: repeating a driving dimension fails code 3 — the swapped pair is the
        // same geometry set.
        let err = s
            .add_concentric_circle_dimension(c2, c1, ORIGIN, true)
            .expect_err("repeat driving");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // A driven one still allows a later driving one: a driven duplicate records.
        assert!(
            s.add_concentric_circle_dimension(c1, c2, ORIGIN, false)
                .is_ok()
        );
        // A different pair is fine.
        let c3 = push_circle(&mut s, Point3::new(20.0, 0.0, 0.0), 1.0);
        assert!(
            s.add_concentric_circle_dimension(c1, c3, ORIGIN, true)
                .is_ok()
        );
        // The duplicate check is driving-only: driven after driven always records.
        assert!(
            s.add_concentric_circle_dimension(c2, c1, ORIGIN, false)
                .is_ok()
        );
    }

    #[test]
    fn driven_value_set_fails_and_driving_records() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 0.0, 0.0));
        let driven = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, false)
            .expect("driven");
        // §10.1: driven dimensions are read-only; the set fails code 3.
        let err = s
            .set_dimension_value(driven.id(), 5.0)
            .expect_err("driven set");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        let driving = s
            .add_distance_dimension(a, b, DimensionOrientations::Horizontal, ORIGIN, true)
            .expect("driving");
        s.set_dimension_value(driving.id(), 9.0)
            .expect("driving set");
        assert_eq!(dimension_of(&s, driving.id()).value(), 9.0);
        // The first point carries fewer constraints than the second point's axis
        // helper, so it moved to the new value; the second stayed.
        assert_eq!(point_at(&s, a), Point3::new(-8.0, 0.0, 0.0));
        assert_eq!(point_at(&s, b), Point3::new(1.0, 0.0, 0.0));
        // Unknown id: code 4.
        assert_eq!(
            s.set_dimension_value(99, 1.0).expect_err("unknown").code(),
            SketchErrorCode::UnderlyingObjectDeletedError
        );
    }

    fn point_at(s: &Sketch, id: EntityId) -> Point3 {
        match s.entity_by_id(id) {
            Some(SE::Point(p)) => p.geometry(),
            other => panic!("expected a point, got {other:?}"),
        }
    }

    #[test]
    fn a_driven_distance_stretches_the_line_sharing_the_point() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(3.0, 4.0, 0.0));
        let line = s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(ORIGIN, Point3::new(3.0, 4.0, 0.0))),
            vec![a, b],
        );
        let d = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("aligned");
        s.set_dimension_value(d.id(), 10.0).expect("drive");
        assert!(point_at(&s, b).distance_to(Point3::new(6.0, 8.0, 0.0)) < 1e-12);
        match s.entity_by_id(line) {
            Some(SE::Curve(c)) => match c.geometry() {
                CurveGeometry::Line(l) => {
                    assert_eq!(l.start(), ORIGIN);
                    assert!(l.end().distance_to(Point3::new(6.0, 8.0, 0.0)) < 1e-12);
                }
                other => panic!("{other:?}"),
            },
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn a_driven_diameter_resizes_the_circle_about_its_centre() {
        let mut s = sketch();
        let c = push_circle(&mut s, Point3::new(2.0, 1.0, 0.0), 1.0);
        let d = s.add_diameter_dimension(c, ORIGIN, true).expect("diameter");
        s.set_dimension_value(d.id(), 5.0).expect("drive");
        match s.entity_by_id(c) {
            Some(SE::Curve(curve)) => match curve.geometry() {
                CurveGeometry::Circle(circle) => {
                    assert!((circle.radius() - 2.5).abs() < 1e-12);
                    assert_eq!(circle.center(), Point3::new(2.0, 1.0, 0.0));
                }
                other => panic!("{other:?}"),
            },
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn a_driven_value_solves_with_the_other_dimensions_of_the_sketch() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(3.0, 4.0, 0.0));
        let aligned = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("aligned");
        let horizontal = s
            .add_distance_dimension(a, b, DimensionOrientations::Horizontal, ORIGIN, true)
            .expect("horizontal");
        // The horizontal distance acts on the first point and the second point's
        // axis helper; the point carries fewer constraints, so it is the one that
        // moves, to where the aligned 5 and the horizontal 4 meet.
        s.set_dimension_value(horizontal.id(), 4.0)
            .expect("solvable with the aligned distance");
        let moved = point_at(&s, a);
        assert!(
            moved.distance_to(Point3::new(-1.0, 1.0, 0.0)) <= 1e-9,
            "a at {moved:?}"
        );
        assert_eq!(point_at(&s, b), Point3::new(3.0, 4.0, 0.0));
        assert_eq!(dimension_of(&s, horizontal.id()).value(), 4.0);
        assert_eq!(dimension_of(&s, aligned.id()).value(), 5.0);
        let b_now = point_at(&s, b);
        // Values that are not finite and positive are rejected before anything moves.
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert_eq!(
                s.set_dimension_value(aligned.id(), bad),
                Err(SketchError::InvalidArgument("dimensionValue"))
            );
        }
        assert_eq!(point_at(&s, b), b_now);
    }

    #[test]
    fn set_is_driving_reruns_the_duplicate_check() {
        let mut s = sketch();
        let c1 = push_circle(&mut s, ORIGIN, 2.0);
        let c2 = push_circle(&mut s, ORIGIN, 3.0);
        let original = s
            .add_concentric_circle_dimension(c1, c2, ORIGIN, true)
            .expect("driving");
        let driven = s
            .add_concentric_circle_dimension(c1, c2, ORIGIN, false)
            .expect("driven");
        // Toggling the driven one to driving collides with the existing driving twin.
        let err = s
            .set_dimension_is_driving(driven.id(), true)
            .expect_err("toggle");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // Turning the original off frees the collision; the driven toggle then succeeds.
        s.set_dimension_is_driving(original.id(), false)
            .expect("original off");
        s.set_dimension_is_driving(driven.id(), true).expect("on");
        assert!(dimension_of(&s, driven.id()).is_driving());
    }

    #[test]
    fn delete_dimension_and_text_position() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 1.0, 0.0));
        let d = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("dim");
        s.set_dimension_text_position(d.id(), Point3::new(5.0, 5.0, 0.0))
            .expect("text position");
        assert_eq!(
            dimension_of(&s, d.id()).text_position(),
            Point3::new(5.0, 5.0, 0.0)
        );
        assert!(s.delete_dimension(d.id()));
        assert!(!s.delete_dimension(d.id()));
        assert!(s.dimension_by_id(d.id()).is_none());
        assert_eq!(s.dimensions().len(), 0);
    }

    #[test]
    fn offset_creates_a_linked_offset_curves_dimension() {
        let mut s = sketch();
        let l = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        let owned = curve_of(&s, l);
        let input = crate::offsets::OffsetConstraintInput::new(
            vec![owned],
            crate::patterns::ValueInput::Real(0.3),
        )
        .expect("input");
        let constraint = s.add_offset2(&input).expect("offset");
        // §13.2: the offset creator makes a SketchOffsetCurvesDimension automatically.
        let dim_id = constraint.dimension().expect("dimension");
        let d = dimension_of(&s, dim_id);
        assert!(d.is_driving());
        assert_eq!(d.value(), 0.3);
        assert_eq!(
            d.kind(),
            &DimensionKind::OffsetCurves {
                offset_constraint: 0
            }
        );
        assert_eq!(d.offset_constraint(), Some(0));
        assert_eq!(s.dimensions().len(), 1);
        // Deleting the dimension nulls the link (§13.2's null arm).
        assert!(s.delete_dimension(dim_id));
        assert_eq!(s.offset_constraints()[0].dimension(), None);
    }

    #[test]
    fn two_sides_offset_creates_two_dimensions() {
        let mut s = sketch();
        let l = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        let owned = curve_of(&s, l);
        let input = crate::offsets::OffsetConstraintInput::new(
            vec![owned],
            crate::patterns::ValueInput::Real(0.3),
        )
        .expect("input");
        let constraints = s.add_two_sides_offset(&input, false).expect("two sides");
        assert_eq!(constraints.len(), 2);
        assert_eq!(s.dimensions().len(), 2);
        let first = dimension_of(&s, constraints[0].dimension().expect("d0"));
        let second = dimension_of(&s, constraints[1].dimension().expect("d1"));
        // §22.5: the first parameter is 0.30 cm; the second side carries the negated
        // distance (offset-curves dimensions keep their sign).
        assert_eq!(first.value(), 0.3);
        assert_eq!(second.value(), -0.3);
    }

    #[test]
    fn dimensions_collection_view() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 2.0, 0.0));
        s.add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("d1");
        s.add_distance_dimension(a, b, DimensionOrientations::Horizontal, ORIGIN, true)
            .expect("d2");
        assert_eq!(s.dimensions().len(), 2);
        // item(index): positional, in creation order.
        assert_eq!(
            s.dimensions()[0].orientation(),
            Some(DimensionOrientations::Aligned)
        );
        assert_eq!(
            s.dimensions()[1].orientation(),
            Some(DimensionOrientations::Horizontal)
        );
    }

    #[test]
    fn dimension_creator_rejections_report_their_codes_and_add_nothing() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 0.0, 0.0));
        let degenerate = push_line(&mut s, ORIGIN, ORIGIN);
        let line = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let arc = push_elliptical_arc(&mut s, 3.0, 2.0);
        let ellipse = push_ellipse(&mut s, 3.0, 2.0);
        let circle = push_circle(&mut s, Point3::new(5.0, 0.0, 0.0), 1.0);
        s.add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("first driving dimension");
        let stored = s.dimensions().len();
        let code = |r: Result<SketchDimension, SketchError>| r.expect_err("rejected").code();
        // Argument conversions: code 2.
        assert_eq!(
            code(s.add_distance_dimension(line, a, DimensionOrientations::Aligned, ORIGIN, true)),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            code(s.add_diameter_dimension(ellipse, ORIGIN, true)),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            code(s.add_radial_dimension(line, ORIGIN, true)),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            code(s.add_ellipse_major_radius_dimension(circle, ORIGIN, true)),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            code(s.add_ellipse_major_radius_dimension(arc, ORIGIN, true)),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            code(s.add_offset_dimension(a, line, ORIGIN, true)),
            SketchErrorCode::InternalValidationError
        );
        // Sketch-side and kind rejections: code 3.
        assert_eq!(
            code(s.add_offset_dimension(line, circle, ORIGIN, true)),
            SketchErrorCode::BadApiCallError
        );
        let skew = push_line(
            &mut s,
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(10.0, 2.0, 0.0),
        );
        let base = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        assert_eq!(
            code(s.add_linear_diameter_dimension(base, skew, ORIGIN, true)),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            code(s.add_tangent_distance_dimension(ellipse, true, circle, true, ORIGIN, true)),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            code(s.add_tangent_distance_dimension(a, true, line, true, ORIGIN, true)),
            SketchErrorCode::BadApiCallError
        );
        for driving in [true, false] {
            assert_eq!(
                s.add_distance_dimension(a, a, DimensionOrientations::Aligned, ORIGIN, driving),
                Err(SketchError::InvalidGeometry("dimension_same_entity"))
            );
        }
        let twin = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect_err("driving twin");
        assert_eq!(twin, SketchError::InvalidGeometry("dimension_duplicate"));
        assert_eq!(twin.code(), SketchErrorCode::BadApiCallError);
        // The crate-only zero-length guard: code 3.
        assert_eq!(
            s.add_offset_dimension(degenerate, a, ORIGIN, true),
            Err(SketchError::InvalidGeometry("degenerate_dimension_curve"))
        );
        assert_eq!(s.dimensions().len(), stored);
    }

    #[test]
    fn orientation_measurement_is_absolute() {
        let mut s = sketch();
        let a = push_point(&mut s, Point3::new(5.0, 0.0, 0.0));
        let b = push_point(&mut s, ORIGIN);
        for (x, y) in [(a, b), (b, a)] {
            let h = s
                .add_distance_dimension(x, y, DimensionOrientations::Horizontal, ORIGIN, false)
                .expect("horizontal");
            assert_eq!(h.value(), 5.0);
            let v = s
                .add_distance_dimension(x, y, DimensionOrientations::Vertical, ORIGIN, false)
                .expect("vertical");
            assert_eq!(v.value(), 0.0);
        }
        let c = push_point(&mut s, Point3::new(1.0, 2.0, 0.0));
        let d = push_point(&mut s, Point3::new(4.0, -2.0, 0.0));
        for (x, y) in [(c, d), (d, c)] {
            for (orientation, value) in [
                (DimensionOrientations::Horizontal, 3.0),
                (DimensionOrientations::Vertical, 4.0),
                (DimensionOrientations::Aligned, 5.0),
            ] {
                let dim = s
                    .add_distance_dimension(x, y, orientation, ORIGIN, false)
                    .expect("dimension");
                assert_eq!(dim.value(), value);
            }
        }
    }

    #[test]
    fn angular_text_position_picks_the_sector() {
        use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, PI};
        let close = |a: f64, b: f64| (a - b).abs() < 1e-12;
        let mut s = sketch();
        let h = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let v = push_line(&mut s, ORIGIN, Point3::new(0.0, 1.0, 0.0));
        let at = |s: &mut Sketch, one, two, x: f64, y: f64| {
            s.add_angular_dimension(one, two, Point3::new(x, y, 0.0), false)
                .expect("angular")
                .value()
        };
        assert!(close(at(&mut s, h, v, 0.0, 0.0), FRAC_PI_2));
        let h_rev = push_line(&mut s, Point3::new(1.0, 0.0, 0.0), ORIGIN);
        assert!(close(at(&mut s, h_rev, v, 0.0, 0.0), FRAC_PI_2));
        let sixty = push_line(
            &mut s,
            ORIGIN,
            Point3::new(FRAC_PI_3.cos(), FRAC_PI_3.sin(), 0.0),
        );
        assert!(close(at(&mut s, h, sixty, 1.0, 0.2), FRAC_PI_3));
        assert!(close(at(&mut s, h, sixty, -1.0, 0.2), 2.0 * FRAC_PI_3));
        assert!(close(at(&mut s, h, sixty, -1.0, -0.2), FRAC_PI_3));
        assert!(close(at(&mut s, h, sixty, 1.0, -0.2), 2.0 * FRAC_PI_3));
        assert!(close(at(&mut s, h, sixty, 0.0, 0.0), FRAC_PI_3));
        // With line one reversed (θ = 2π/3) the geometric sector still decides.
        assert!(close(at(&mut s, h_rev, sixty, 1.0, 0.2), FRAC_PI_3));
        assert!(close(at(&mut s, h_rev, sixty, -1.0, 0.2), 2.0 * FRAC_PI_3));
        // The value always lies in [0, π].
        assert!(at(&mut s, h, sixty, -1.0, 0.2) <= PI);
    }

    #[test]
    fn concentric_circle_value_follows_the_text_point() {
        let mut s = sketch();
        let c1 = push_circle(&mut s, ORIGIN, 3.0);
        let c2 = push_circle(&mut s, ORIGIN, 2.0);
        for text in [ORIGIN, Point3::new(10.0, 0.0, 0.0)] {
            for (x, y) in [(c1, c2), (c2, c1)] {
                let d = s
                    .add_concentric_circle_dimension(x, y, text, false)
                    .expect("concentric");
                assert!((d.value() - 1.0).abs() < 1e-12);
            }
        }
        // A non-concentric pair is accepted and measured between the chosen points.
        let a = push_circle(&mut s, ORIGIN, 2.0);
        let b = push_circle(&mut s, Point3::new(5.0, 0.0, 0.0), 2.0);
        let d = s
            .add_concentric_circle_dimension(a, b, Point3::new(10.0, 0.0, 0.0), false)
            .expect("aligned text");
        assert!((d.value() - 5.0).abs() < 1e-12);
        let d = s
            .add_concentric_circle_dimension(a, b, Point3::new(0.0, 10.0, 0.0), false)
            .expect("text above");
        assert!(
            (d.value() - 2.4783622106748853).abs() < 1e-12,
            "{}",
            d.value()
        );
    }

    #[test]
    fn tangent_distance_measurements() {
        let mut s = sketch();
        let c1 = push_circle(&mut s, ORIGIN, 1.0);
        let c2 = push_circle(&mut s, Point3::new(10.0, 0.0, 0.0), 2.0);
        for (near_one, near_two, value) in [
            (true, false, 11.0),
            (true, true, 7.0),
            (false, false, 13.0),
            (false, true, 9.0),
        ] {
            let d = s
                .add_tangent_distance_dimension(c1, near_one, c2, near_two, ORIGIN, false)
                .expect("circles");
            assert_eq!(d.value(), value);
        }
        // A line measures the perpendicular distance from circle two's centre to the
        // infinite line, not the distance to its start point.
        let l = push_line(&mut s, ORIGIN, Point3::new(0.0, 10.0, 0.0));
        let l_up = push_line(
            &mut s,
            Point3::new(0.0, 5.0, 0.0),
            Point3::new(0.0, 10.0, 0.0),
        );
        for line in [l, l_up] {
            let near = s
                .add_tangent_distance_dimension(line, true, c2, true, ORIGIN, false)
                .expect("near");
            assert_eq!(near.value(), 8.0);
            let far = s
                .add_tangent_distance_dimension(line, true, c2, false, ORIGIN, false)
                .expect("far");
            assert_eq!(far.value(), 12.0);
        }
        // A point: near 3, far 7.
        let c3 = push_circle(&mut s, Point3::new(3.0, 4.0, 0.0), 2.0);
        let p = push_point(&mut s, ORIGIN);
        let near = s
            .add_tangent_distance_dimension(p, false, c3, true, ORIGIN, false)
            .expect("point near");
        assert!((near.value() - 3.0).abs() < 1e-12);
        let far = s
            .add_tangent_distance_dimension(p, false, c3, false, ORIGIN, false)
            .expect("point far");
        assert!((far.value() - 7.0).abs() < 1e-12);
        // The tangent-point search fails with code 2: a point at the centre or on the
        // circle, and two circles with the same centre.
        let centre = push_point(&mut s, Point3::new(3.0, 4.0, 0.0));
        let on = push_point(&mut s, Point3::new(5.0, 4.0, 0.0));
        let same_centre = push_circle(&mut s, Point3::new(3.0, 4.0, 0.0), 5.0);
        for one in [centre, on, same_centre] {
            let err = s
                .add_tangent_distance_dimension(one, true, c3, true, ORIGIN, false)
                .expect_err("no tangent point");
            assert_eq!(err, SketchError::InternalValidation("tangent_point_search"));
            assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        }
    }

    #[test]
    fn duplicate_check_compares_class_and_geometry() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 2.0, 0.0));
        s.add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("aligned");
        // Horizontal is a different class.
        s.add_distance_dimension(b, a, DimensionOrientations::Horizontal, ORIGIN, true)
            .expect("horizontal");
        // The same class and set in the other order collides; a driven one never does.
        assert_eq!(
            s.add_distance_dimension(b, a, DimensionOrientations::Aligned, ORIGIN, true),
            Err(SketchError::InvalidGeometry("dimension_duplicate"))
        );
        s.add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, false)
            .expect("driven");
        // Offset dimensions compare their pair as a set.
        let la = push_line(
            &mut s,
            Point3::new(0.0, 5.0, 0.0),
            Point3::new(10.0, 5.0, 0.0),
        );
        let lb = push_line(
            &mut s,
            Point3::new(0.0, 7.0, 0.0),
            Point3::new(10.0, 7.0, 0.0),
        );
        s.add_offset_dimension(la, lb, ORIGIN, true)
            .expect("offset");
        assert_eq!(
            s.add_offset_dimension(lb, la, ORIGIN, true),
            Err(SketchError::InvalidGeometry("dimension_duplicate"))
        );
        // Angular dimensions compare their lines in order.
        let l1 = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let l2 = push_line(&mut s, ORIGIN, Point3::new(0.0, 1.0, 0.0));
        s.add_angular_dimension(l1, l2, Point3::new(1.0, 1.0, 0.0), true)
            .expect("angular");
        s.add_angular_dimension(l2, l1, Point3::new(1.0, 1.0, 0.0), true)
            .expect("reversed angular");
        assert_eq!(
            s.add_angular_dimension(l1, l2, Point3::new(1.0, 1.0, 0.0), true),
            Err(SketchError::InvalidGeometry("dimension_duplicate"))
        );
        // Tangent dimensions ignore the side flags and the order.
        let c1 = push_circle(&mut s, Point3::new(20.0, 0.0, 0.0), 1.0);
        let c2 = push_circle(&mut s, Point3::new(30.0, 0.0, 0.0), 2.0);
        s.add_tangent_distance_dimension(c1, true, c2, true, ORIGIN, true)
            .expect("tangent");
        assert_eq!(
            s.add_tangent_distance_dimension(c2, false, c1, false, ORIGIN, true),
            Err(SketchError::InvalidGeometry("dimension_duplicate"))
        );
        // §22.1: a driven concentric dimension does not block a driving one.
        let r2 = push_circle(&mut s, Point3::new(40.0, 0.0, 0.0), 2.0);
        let r3 = push_circle(&mut s, Point3::new(40.0, 0.0, 0.0), 3.0);
        s.add_concentric_circle_dimension(r2, r3, ORIGIN, false)
            .expect("driven");
        s.add_concentric_circle_dimension(r3, r2, ORIGIN, true)
            .expect("driving");
        // The same entity twice is rejected first.
        assert_eq!(
            s.add_distance_dimension(a, a, DimensionOrientations::Aligned, ORIGIN, false),
            Err(SketchError::InvalidGeometry("dimension_same_entity"))
        );
    }

    #[test]
    fn a_driven_value_set_fails_code_3_and_changes_nothing() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 0.0, 0.0));
        let driven = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, false)
            .expect("driven");
        let err = s.set_dimension_value(driven.id(), 2.0).expect_err("driven");
        assert_eq!(
            err,
            SketchError::InvalidGeometry("driven_dimension_read_only")
        );
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(dimension_of(&s, driven.id()).value(), 1.0);
        assert!(!dimension_of(&s, driven.id()).is_driving());
        match s.entity_by_id(b) {
            Some(SE::Point(p)) => assert_eq!(p.geometry(), Point3::new(1.0, 0.0, 0.0)),
            _ => panic!("point b"),
        }
        // Setting isDriving to the value it already has succeeds without any check.
        let driving = s
            .add_distance_dimension(a, b, DimensionOrientations::Horizontal, ORIGIN, true)
            .expect("driving");
        s.set_dimension_is_driving(driving.id(), true)
            .expect("same value");
        s.set_dimension_is_driving(driven.id(), false)
            .expect("same value");
    }

    #[test]
    fn every_dimension_is_deletable() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 0.0, 0.0));
        let d = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("dim");
        assert!(d.is_deletable());
        assert!(s.delete_dimension(d.id()));
        assert!(s.dimensions().is_empty());
        assert!(!s.delete_dimension(d.id()));
        // An offset's dimension: deleting it keeps the offset constraint, unlinked.
        let l = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        let input = crate::offsets::OffsetConstraintInput::new(
            vec![curve_of(&s, l)],
            crate::patterns::ValueInput::Real(0.3),
        )
        .expect("input");
        let offset = s.add_offset2(&input).expect("offset");
        let dim = offset.dimension().expect("dimension");
        assert!(dimension_of(&s, dim).is_deletable());
        assert!(s.delete_dimension(dim));
        assert_eq!(s.offset_constraints().len(), 1);
        assert_eq!(s.offset_constraints()[0].dimension(), None);
    }

    #[test]
    fn offset_dimension_defaults() {
        let offset = |s: &mut Sketch, ids: &[EntityId], d: f64, point: Option<Point3>| {
            let curves = ids.iter().map(|id| curve_of(s, *id)).collect();
            let mut input = s
                .create_offset_input(curves, crate::patterns::ValueInput::Real(d))
                .expect("input");
            input.set_dimension_point(point);
            s.add_offset2(&input)
        };
        // The dimension point anchors a driving dimension with the signed distance.
        let mut s = sketch();
        let l = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        let c = offset(&mut s, &[l], -0.3, Some(Point3::new(1.0, 0.0, 0.0))).expect("offset");
        let d = dimension_of(&s, c.dimension().expect("dimension"));
        assert!(d.is_driving());
        assert_eq!(d.value(), -0.3);
        assert_eq!(d.text_position(), Point3::new(1.0, 0.0, 0.0));
        // Without one, the middle of the first curve's parameter range.
        let c = offset(&mut s, &[l], -0.3, None).expect("offset");
        let d = dimension_of(&s, c.dimension().expect("dimension"));
        assert_eq!(d.text_position(), Point3::new(5.0, 0.0, 0.0));
        let circle = s
            .add_circle_by_center_radius(Some(crate::sketch::PointArg::Raw(ORIGIN)), 2.0)
            .expect("circle");
        let c = offset(&mut s, &[circle], 0.3, None).expect("offset");
        let d = dimension_of(&s, c.dimension().expect("dimension"));
        assert!(d.text_position().distance_to(Point3::new(-2.0, 0.0, 0.0)) < 1e-12);
        // A dimension point off the curves.
        let err = offset(&mut s, &[l], 0.3, Some(Point3::new(3.0, 5.0, 0.0))).unwrap_err();
        assert_eq!(err.code(), crate::error::SketchErrorCode::BadApiCallError);
        // Two sides: two driving dimensions, the second negated.
        let input = s
            .create_offset_input(
                vec![curve_of(&s, l)],
                crate::patterns::ValueInput::Real(0.3),
            )
            .expect("input");
        let sides = s.add_two_sides_offset(&input, false).expect("two sides");
        let values: Vec<(f64, bool)> = sides
            .iter()
            .map(|c| {
                let d = dimension_of(&s, c.dimension().expect("dimension"));
                (d.value(), d.is_driving())
            })
            .collect();
        assert_eq!(values, vec![(0.3, true), (-0.3, true)]);
        // The retired path records no dimension.
        let mut s2 = sketch();
        let l2 = push_line(&mut s2, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        let owned2 = curve_of(&s2, l2);
        let retired = s2
            .add_offset(
                std::slice::from_ref(&owned2),
                &crate::patterns::ValueInput::Real(0.1),
                ORIGIN,
            )
            .expect("retired");
        assert_eq!(retired.dimension(), None);
        assert_eq!(s2.dimensions().len(), 0);
    }

    #[test]
    fn kind_gate_tolerances() {
        let mut s = sketch();
        let center = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        // Linear diameter: parallel within the global vector tolerance on the unit
        // directions.
        let nearly = push_line(
            &mut s,
            Point3::new(0.0, 2.0, 0.0),
            Point3::new(10.0, 2.0 + 5e-12, 0.0),
        );
        let d = s
            .add_linear_diameter_dimension(center, nearly, ORIGIN, false)
            .expect("parallel within tolerance");
        assert_eq!(d.value(), 4.0);
        let off = push_line(
            &mut s,
            Point3::new(0.0, 2.0, 0.0),
            Point3::new(10.0, 2.0 + 1e-9, 0.0),
        );
        assert_eq!(
            s.add_linear_diameter_dimension(center, off, ORIGIN, false),
            Err(SketchError::InvalidGeometry("not_parallel"))
        );
        // Offset: no parallel check; the perpendicular of line one through the text point
        // meets both lines.
        let slight = push_line(
            &mut s,
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(10.0, 1.0 + 1e-9, 0.0),
        );
        let d = s
            .add_offset_dimension(center, slight, Point3::new(5.0, 0.0, 0.0), false)
            .expect("nearly parallel");
        assert!((d.value() - (1.0 + 5e-10)).abs() < 1e-15);
        let steep = push_line(
            &mut s,
            Point3::new(0.0, 1.0, 0.0),
            Point3::new(10.0, 3.0, 0.0),
        );
        let d = s
            .add_offset_dimension(center, steep, Point3::new(5.0, 0.0, 0.0), false)
            .expect("skew");
        assert!((d.value() - 2.0).abs() < 1e-12);
        let exact = push_line(
            &mut s,
            Point3::new(0.0, 2.0, 0.0),
            Point3::new(7.0, 2.0, 0.0),
        );
        let d = s
            .add_offset_dimension(center, exact, ORIGIN, false)
            .expect("parallel");
        assert_eq!(d.value(), 2.0);
        // A zero-length line is a crate-only degenerate case (code 3).
        let z = push_line(&mut s, ORIGIN, ORIGIN);
        assert_eq!(
            s.add_angular_dimension(center, z, ORIGIN, true),
            Err(SketchError::InvalidGeometry("degenerate_dimension_curve"))
        );
    }

    #[test]
    fn entity_deletion_removes_dimensions() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 0.0, 0.0));
        for driving in [true, false] {
            let d = s
                .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, driving)
                .expect("dim");
            assert!(s.dimension_by_id(d.id()).is_some());
        }
        assert!(s.delete_entity(a));
        assert!(s.dimensions().is_empty());
        // A circle's diameter and radial dimensions go with it.
        let c = push_circle(&mut s, ORIGIN, 1.0);
        s.add_diameter_dimension(c, ORIGIN, false)
            .expect("diameter");
        s.add_radial_dimension(c, ORIGIN, false).expect("radial");
        assert!(s.delete_entity(c));
        assert!(s.dimensions().is_empty());
        // Deleting one line of an angular dimension removes it; an unrelated one stays.
        let l1 = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let l2 = push_line(&mut s, ORIGIN, Point3::new(0.0, 1.0, 0.0));
        let other = push_circle(&mut s, Point3::new(5.0, 0.0, 0.0), 1.0);
        s.add_angular_dimension(l1, l2, Point3::new(1.0, 1.0, 0.0), true)
            .expect("angular");
        let keep = s
            .add_radial_dimension(other, ORIGIN, true)
            .expect("unrelated");
        assert!(s.delete_entity(l2));
        assert_eq!(s.dimensions().len(), 1);
        assert_eq!(s.dimensions()[0].id(), keep.id());
    }
}
