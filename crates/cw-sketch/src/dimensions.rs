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
//! `addDistanceBetweenLineAndPlanarSurfaceDimension`) and their §10.3 classes are absent:
//! their `Base` surface argument (BRepFace / ConstructionPlane) has no crate representation
//! (§6.4 item-39 precedent), so no creator exists.
//!
//! The §10.1 `parameter` member is absent with the parameter table; §22.1's "Concentric
//! radii 2,3 yield parameter value 1" is reproduced by the dimension's measured `value`.

use crate::entity::{CurveGeometry, CurveKind, EntityId, SketchEntity};
use crate::error::SketchError;
use crate::sketch::Sketch;
use cw_math::Point3;

/// A dimension id: dimensions are a distinct API class from entities (§10), so they carry
/// their own id space (counting from 0 per sketch, independent of the entity counter).
pub type DimensionId = usize;

/// Dimension orientation (§4.1): the measurement axis of a point-to-point linear dimension.
///
/// | Fusion name | Value | Crate variant |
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
    /// angles is dimensioned at creation (§10.2) — the crate records the angle between the
    /// lines' directions (item 58).
    Angular {
        line_one: EntityId,
        line_two: EntityId,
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
    /// `SketchConcentricCircleDimension`: two concentric circles/arcs; value = the radial
    /// gap (§22.1: radii 2,3 yield 1 in driving and driven mode).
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
    /// flags pick which tangent side of each circle is measured; the value is the crate's
    /// registered reading (item 60), so the flags are not stored — §10.3 exposes no flag
    /// accessor.
    TangentDistance {
        entity_one: EntityId,
        entity_two: EntityId,
    },
    /// `SketchLinearDiameterDimension`: `entity_two` is a SketchPoint or a **parallel**
    /// SketchLine; shows **twice** the perpendicular distance about the centerline (§22.1:
    /// U-61 resolved — diameter; the AB-through-D fixture yields 6 for distance 3).
    LinearDiameter {
        line: EntityId,
        entity_two: EntityId,
    },
}

/// A sketch dimension (§10.1 base + §10.3 concrete classes). One struct carries every class;
/// [`DimensionKind`] says which, and the §10.3 accessors return `None` for the members a
/// kind does not have.
#[derive(Clone, Debug)]
pub struct SketchDimension {
    pub(crate) id: DimensionId,
    pub(crate) kind: DimensionKind,
    /// §10.1 `textPosition`: text location in sketch space. For angular dimensions this also
    /// selects the measured quadrant at creation (unmodelled — item 58).
    pub(crate) text_position: Point3,
    /// §10.1 `isDriving`: driving dimensions control geometry; driven ones report only.
    pub(crate) is_driving: bool,
    /// §10.1 `value`: internal units (cm, or rad for the angular dimension). The driving
    /// dimension's parameter initial value is the measured value (§10.1); the crate has no
    /// parameter table (module doc).
    pub(crate) value: f64,
    /// §10.1 `isDeletable`: the record does not say what makes it false; every crate
    /// dimension is created deletable (item 63).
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
            DimensionKind::Angular { line_one, line_two } => *line_one == id || *line_two == id,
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

/// The unordered pair of two entity ids — the duplicate-driving comparison's key for the
/// two-entity kinds (§22.1 records the concentric fixture only; the generalisation is item
/// 61).
fn unordered_pair(a: EntityId, b: EntityId) -> (EntityId, EntityId) {
    if a <= b { (a, b) } else { (b, a) }
}

/// Do two kinds dimension the same entity pair (unordered for the two-entity kinds,
/// orientation-sensitive for `Linear`)? The duplicate-driving check (§22.1) compares
/// signatures this way.
fn same_signature(a: &DimensionKind, b: &DimensionKind) -> bool {
    match (a, b) {
        (
            DimensionKind::Linear {
                entity_one: o1,
                entity_two: o2,
                orientation: r1,
            },
            DimensionKind::Linear {
                entity_one: t1,
                entity_two: t2,
                orientation: r2,
            },
        ) => unordered_pair(*o1, *o2) == unordered_pair(*t1, *t2) && r1 == r2,
        (
            DimensionKind::Offset {
                line: l1,
                entity_two: e1,
            },
            DimensionKind::Offset {
                line: l2,
                entity_two: e2,
            },
        ) => l1 == l2 && e1 == e2,
        (
            DimensionKind::LinearDiameter {
                line: l1,
                entity_two: e1,
            },
            DimensionKind::LinearDiameter {
                line: l2,
                entity_two: e2,
            },
        ) => l1 == l2 && e1 == e2,
        (
            DimensionKind::Angular {
                line_one: l1,
                line_two: l2,
            },
            DimensionKind::Angular {
                line_one: l3,
                line_two: l4,
            },
        ) => unordered_pair(*l1, *l2) == unordered_pair(*l3, *l4),
        (DimensionKind::Diameter { entity: e1 }, DimensionKind::Diameter { entity: e2 }) => {
            e1 == e2
        }
        (DimensionKind::Radial { entity: e1 }, DimensionKind::Radial { entity: e2 }) => e1 == e2,
        (
            DimensionKind::EllipseMajorRadius { ellipse: e1 },
            DimensionKind::EllipseMajorRadius { ellipse: e2 },
        ) => e1 == e2,
        (
            DimensionKind::EllipseMinorRadius { ellipse: e1 },
            DimensionKind::EllipseMinorRadius { ellipse: e2 },
        ) => e1 == e2,
        (
            DimensionKind::ConcentricCircle {
                circle_one: c1,
                circle_two: c2,
            },
            DimensionKind::ConcentricCircle {
                circle_one: c3,
                circle_two: c4,
            },
        ) => unordered_pair(*c1, *c2) == unordered_pair(*c3, *c4),
        (
            DimensionKind::TangentDistance {
                entity_one: e1,
                entity_two: e2,
            },
            DimensionKind::TangentDistance {
                entity_one: e3,
                entity_two: e4,
            },
        ) => unordered_pair(*e1, *e2) == unordered_pair(*e3, *e4),
        // Different kinds never collide; two OffsetCurves dimensions always reference
        // different constraints (each offset creates its own).
        _ => false,
    }
}

/// The perpendicular distance from `p` to the infinite line through `line` (the §10.2
/// reading: the distance is measured perpendicular to `line`). `dir` must be non-degenerate
/// (the callers reject zero-length lines first).
pub(crate) fn point_line_distance(p: Point3, line: &crate::entity::SketchLine) -> f64 {
    let dir = line.direction();
    (p - line.start()).cross(dir).length() / dir.length()
}

/// Are two line directions parallel? The crate's scale-relative `f64::EPSILON` test
/// (item 65); Fusion's tolerance is not recorded.
fn directions_parallel(d1: cw_math::Vector3, d2: cw_math::Vector3) -> bool {
    d1.cross(d2).length() <= f64::EPSILON * d1.length() * d2.length()
}

/// The circle/arc radius for the value computations (the kind gates guarantee the variant).
pub(crate) fn circle_family_radius(curve: &crate::entity::SketchCurve) -> f64 {
    match curve.geometry() {
        CurveGeometry::Circle(c) => c.radius(),
        CurveGeometry::Arc(a) => a.radius(),
        _ => 0.0,
    }
}

impl Sketch {
    /// Resolve an entity id to a SketchPoint (§10.2: points only): a missing id or any
    /// other entity kind fails code 3 (the §11.2 kind-gate convention).
    fn require_point_entity(
        &self,
        id: EntityId,
    ) -> Result<&crate::entity::SketchPoint, SketchError> {
        match self.entity_by_id(id) {
            Some(SketchEntity::Point(p)) => Ok(p),
            _ => Err(SketchError::InvalidGeometry("entity_not_a_point")),
        }
    }

    /// Resolve an entity id to a SketchLine: a missing id or any other entity kind fails
    /// code 3.
    fn require_line_entity(&self, id: EntityId) -> Result<&crate::entity::SketchLine, SketchError> {
        match self.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) if c.kind() == CurveKind::Line => match c.geometry() {
                CurveGeometry::Line(l) => Ok(l),
                _ => Err(SketchError::InvalidGeometry("entity_not_a_line")),
            },
            _ => Err(SketchError::InvalidGeometry("entity_not_a_line")),
        }
    }

    /// Resolve an entity id to a SketchCurve of one of `allowed` kinds: a missing id, a
    /// non-curve or a disallowed kind fails code 3.
    fn require_curve_of_kind(
        &self,
        id: EntityId,
        allowed: &[CurveKind],
    ) -> Result<&crate::entity::SketchCurve, SketchError> {
        match self.entity_by_id(id) {
            Some(SketchEntity::Curve(c)) if allowed.contains(&c.kind()) => Ok(c),
            _ => Err(SketchError::InvalidGeometry("unsupported_curve_kind")),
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

    /// Record a dimension (§10.1): the driving duplicate check runs first (§22.1), then the
    /// dimension is stored with a fresh id. The reference solves the geometry to the value
    /// and creates the `ModelParameter` here; the crate records the measured value only
    /// (module doc).
    pub(crate) fn commit_dimension(
        &mut self,
        kind: DimensionKind,
        value: f64,
        text_position: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        if is_driving && self.has_driving_twin(&kind, None) {
            return Err(SketchError::InvalidGeometry("dimension_over_constrained"));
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
    /// only; the orientation sets the measurement axis. The value is the measured distance
    /// (cm): Aligned = the full point-to-point distance, Horizontal = |Δx|, Vertical = |Δy|
    /// (the absolute-value reading — item 57).
    pub fn add_distance_dimension(
        &mut self,
        point_one: EntityId,
        point_two: EntityId,
        orientation: DimensionOrientations,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let p1 = self.require_point_entity(point_one)?.geometry();
        let p2 = self.require_point_entity(point_two)?.geometry();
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

    /// §10.2: `addOffsetDimension(line, entityTwo, textPoint)` — `entityTwo` is a
    /// SketchPoint or a **parallel** SketchLine; measured perpendicular to `line`. A
    /// non-parallel line, a non-line `line` or a zero-length line fails code 3.
    pub fn add_offset_dimension(
        &mut self,
        line: EntityId,
        entity_two: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let line_curve = self.require_line_entity(line)?;
        if line_curve.is_zero_length() {
            return Err(SketchError::InvalidGeometry("degenerate_dimension_curve"));
        }
        let value = match self.entity_by_id(entity_two) {
            Some(SketchEntity::Point(p)) => point_line_distance(p.geometry(), line_curve),
            Some(SketchEntity::Curve(c)) if c.kind() == CurveKind::Line => {
                let other = match c.geometry() {
                    CurveGeometry::Line(l) => l,
                    _ => return Err(SketchError::InvalidGeometry("entity_not_a_line")),
                };
                if other.is_zero_length() {
                    return Err(SketchError::InvalidGeometry("degenerate_dimension_curve"));
                }
                if !directions_parallel(line_curve.direction(), other.direction()) {
                    return Err(SketchError::InvalidGeometry("not_parallel"));
                }
                point_line_distance(other.start(), line_curve)
            }
            _ => return Err(SketchError::InvalidGeometry("entity_not_a_point")),
        };
        self.commit_dimension(
            DimensionKind::Offset { line, entity_two },
            value,
            text_point,
            is_driving,
        )
    }

    /// §10.2: `addAngularDimension(lineOne, lineTwo, textPoint)` — the text position
    /// selects which of the 4 angles is dimensioned at creation. The crate records the
    /// unsigned angle between the lines' directions (rad), in `[0, π]`; the quadrant
    /// selection is unmodelled (item 58).
    pub fn add_angular_dimension(
        &mut self,
        line_one: EntityId,
        line_two: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let l1 = self.require_line_entity(line_one)?;
        let l2 = self.require_line_entity(line_two)?;
        if l1.is_zero_length() || l2.is_zero_length() {
            return Err(SketchError::InvalidGeometry("degenerate_dimension_curve"));
        }
        let value = l1.direction().angle_to(l2.direction());
        self.commit_dimension(
            DimensionKind::Angular { line_one, line_two },
            value,
            text_point,
            is_driving,
        )
    }

    /// §10.2: `addDiameterDimension(entity, textPoint)` — circle or arc; value = twice the
    /// radius. Another kind fails code 3 (§10.1: unsupported entity types are rejected).
    pub fn add_diameter_dimension(
        &mut self,
        entity: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let curve = self.require_curve_of_kind(entity, &[CurveKind::Circle, CurveKind::Arc])?;
        let value = 2.0 * circle_family_radius(curve);
        self.commit_dimension(
            DimensionKind::Diameter { entity },
            value,
            text_point,
            is_driving,
        )
    }

    /// §10.2: `addRadialDimension(entity, textPoint)` — circle or arc; value = the radius.
    pub fn add_radial_dimension(
        &mut self,
        entity: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let curve = self.require_curve_of_kind(entity, &[CurveKind::Circle, CurveKind::Arc])?;
        let value = circle_family_radius(curve);
        self.commit_dimension(
            DimensionKind::Radial { entity },
            value,
            text_point,
            is_driving,
        )
    }

    /// §10.2: `addEllipseMajorRadiusDimension(ellipse, textPoint)` — requires an ellipse;
    /// an elliptical arc fails code 2 (§22.1), another kind code 3. Value = the major
    /// radius.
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

    /// The shared ellipse-radius creator logic (§22.1): the elliptical-arc rejection is
    /// code 2 in **both** creators; the internal-check key is the crate's own (item 56).
    fn ellipse_radius_dimension(
        &mut self,
        ellipse: EntityId,
        text_point: Point3,
        is_driving: bool,
        major: bool,
    ) -> Result<SketchDimension, SketchError> {
        let curve = match self.entity_by_id(ellipse) {
            Some(SketchEntity::Curve(c)) => c,
            _ => return Err(SketchError::InvalidGeometry("unsupported_curve_kind")),
        };
        // The radii in the sketch's labelling (§22.4: a larger minor radius keeps its label).
        let value = match (curve.geometry(), curve.ellipse_radii()) {
            (CurveGeometry::Ellipse(_), Some((major_radius, minor_radius))) => {
                if major {
                    major_radius
                } else {
                    minor_radius
                }
            }
            _ => {
                if curve.kind() == CurveKind::EllipticalArc {
                    return Err(SketchError::InternalValidation("ellipse_required"));
                }
                return Err(SketchError::InvalidGeometry("unsupported_curve_kind"));
            }
        };
        let kind = if major {
            DimensionKind::EllipseMajorRadius { ellipse }
        } else {
            DimensionKind::EllipseMinorRadius { ellipse }
        };
        self.commit_dimension(kind, value, text_point, is_driving)
    }

    /// §10.2: `addConcentricCircleDimension(circleOne, circleTwo, textPoint)` — two
    /// concentric circles/arcs; value = the radial gap (§22.1: radii 2,3 yield 1 in driving
    /// and driven mode). The crate takes the absolute radius difference and does not enforce
    /// concentricity (item 59). Another kind fails code 3.
    pub fn add_concentric_circle_dimension(
        &mut self,
        circle_one: EntityId,
        circle_two: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let c1 = self.require_curve_of_kind(circle_one, &[CurveKind::Circle, CurveKind::Arc])?;
        let c2 = self.require_curve_of_kind(circle_two, &[CurveKind::Circle, CurveKind::Arc])?;
        let value = (circle_family_radius(c2) - circle_family_radius(c1)).abs();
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
    /// SketchCircle or SketchArc; `entityTwo` is a SketchCircle or SketchArc. The bool flags
    /// pick which tangent side of each circle is measured (true = the side nearer the other
    /// entity); the first flag is ignored when `entityOne` is a point or line. The value is
    /// the crate's registered reading (item 60): with `d` the reference-to-centre distance
    /// and `s = +1` for a near-side tangent, `value = |d − s₂·r₂ − s₁·r₁|` (the `r₁` term
    /// only when `entityOne` is a circle/arc).
    pub fn add_tangent_distance_dimension(
        &mut self,
        entity_one: EntityId,
        is_close_to_entity_two: bool,
        entity_two: EntityId,
        is_close_to_entity_one: bool,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        // entityOne's reference point and radius (None for a point or line).
        let (reference, r1) = match self.entity_by_id(entity_one) {
            Some(SketchEntity::Point(p)) => (p.geometry(), None),
            Some(SketchEntity::Curve(c)) => match c.geometry() {
                CurveGeometry::Line(l) => (l.start(), None),
                CurveGeometry::Circle(circ) => (circ.center(), Some(circ.radius())),
                CurveGeometry::Arc(a) => (a.center(), Some(a.radius())),
                _ => return Err(SketchError::InvalidGeometry("unsupported_curve_kind")),
            },
            _ => return Err(SketchError::InvalidGeometry("unsupported_curve_kind")),
        };
        // entityTwo: a circle or arc.
        let two = self.require_curve_of_kind(entity_two, &[CurveKind::Circle, CurveKind::Arc])?;
        let (two_center, r2) = match two.geometry() {
            CurveGeometry::Circle(c) => (c.center(), c.radius()),
            CurveGeometry::Arc(a) => (a.center(), a.radius()),
            _ => return Err(SketchError::InvalidGeometry("unsupported_curve_kind")),
        };
        let d = reference.distance_to(two_center);
        let s2 = if is_close_to_entity_one { 1.0 } else { -1.0 };
        let value = match r1 {
            Some(r1) => {
                let s1 = if is_close_to_entity_two { 1.0 } else { -1.0 };
                (d - s2 * r2 - s1 * r1).abs()
            }
            None => (d - s2 * r2).abs(),
        };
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
    /// `entityTwo` is a SketchPoint or a **parallel** SketchLine; shows **twice** the
    /// perpendicular distance about the centerline (§22.1: U-61 resolved — the
    /// AB-through-D fixture yields 6 for distance 3). A non-parallel line or a
    /// zero-length line fails code 3.
    pub fn add_linear_diameter_dimension(
        &mut self,
        center_line: EntityId,
        entity_two: EntityId,
        text_point: Point3,
        is_driving: bool,
    ) -> Result<SketchDimension, SketchError> {
        let center = self.require_line_entity(center_line)?;
        if center.is_zero_length() {
            return Err(SketchError::InvalidGeometry("degenerate_dimension_curve"));
        }
        let value = match self.entity_by_id(entity_two) {
            Some(SketchEntity::Point(p)) => 2.0 * point_line_distance(p.geometry(), center),
            Some(SketchEntity::Curve(c)) if c.kind() == CurveKind::Line => {
                let other = match c.geometry() {
                    CurveGeometry::Line(l) => l,
                    _ => return Err(SketchError::InvalidGeometry("entity_not_a_line")),
                };
                if other.is_zero_length() {
                    return Err(SketchError::InvalidGeometry("degenerate_dimension_curve"));
                }
                if !directions_parallel(center.direction(), other.direction()) {
                    return Err(SketchError::InvalidGeometry("not_parallel"));
                }
                2.0 * point_line_distance(other.start(), center)
            }
            _ => return Err(SketchError::InvalidGeometry("entity_not_a_point")),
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
    /// (item 62; edits go through a dedicated dimension-edit operation in Fusion). A
    /// driving dimension moves its geometry to the new value first (`solve` module rules:
    /// the second entity moves, shared points carry the curves attached to them); a value
    /// that is not finite and positive, a kind the crate cannot drive, or a result that
    /// breaks another constraint or driving dimension fails code 3 and changes nothing. An
    /// unknown id fails code 4 (the dimension no longer exists).
    pub fn set_dimension_value(&mut self, id: DimensionId, value: f64) -> Result<(), SketchError> {
        let (kind, is_driving) = self
            .dimensions
            .iter()
            .find(|d| d.id == id)
            .map(|d| (d.kind.clone(), d.is_driving))
            .ok_or(SketchError::Deleted)?;
        if !is_driving || !value.is_finite() || value <= 0.0 {
            return Err(SketchError::InvalidArgument("dimensionValue"));
        }
        self.drive_dimension(id, &kind, value)?;
        if let Some(d) = self.dimensions.iter_mut().find(|d| d.id == id) {
            d.value = value;
        }
        Ok(())
    }

    /// §10.1 `isDriving` setter. Setting **true** fails code 3 when another driving
    /// dimension already carries the same signature (§22.1's over-constraint rule; the
    /// crate's reading — items 61/62). Setting false always succeeds. An
    /// unknown id fails code 4.
    pub fn set_dimension_is_driving(
        &mut self,
        id: DimensionId,
        is_driving: bool,
    ) -> Result<(), SketchError> {
        if is_driving {
            let kind = self
                .dimensions
                .iter()
                .find(|d| d.id == id)
                .map(|d| d.kind.clone())
                .ok_or(SketchError::Deleted)?;
            if self.has_driving_twin(&kind, Some(id)) {
                return Err(SketchError::InvalidGeometry("dimension_over_constrained"));
            }
        }
        match self.dimensions.iter_mut().find(|d| d.id == id) {
            None => Err(SketchError::Deleted),
            Some(d) => {
                d.is_driving = is_driving;
                Ok(())
            }
        }
    }

    /// §10.1 `textPosition` setter (sketch space). No check is recorded; for angular
    /// dimensions the reference re-selects the measured quadrant at creation only. An
    /// unknown id fails code 4.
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
    /// pointing at it (§13.2's "null" arm — item 63).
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
        let vertical = s
            .add_distance_dimension(a, b, DimensionOrientations::Vertical, ORIGIN, true)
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
        // A line is not a point: code 3.
        let err = s
            .add_distance_dimension(p, l, DimensionOrientations::Aligned, ORIGIN, true)
            .expect_err("line");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // A missing id: code 3.
        assert!(
            s.add_distance_dimension(99, p, DimensionOrientations::Aligned, ORIGIN, true)
                .is_err()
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
    fn offset_dimension_non_parallel_fails_and_gates() {
        let mut s = sketch();
        let l = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        let tilted = push_line(&mut s, ORIGIN, Point3::new(5.0, 1.0, 0.0));
        let err = s
            .add_offset_dimension(l, tilted, ORIGIN, true)
            .expect_err("tilted");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // A point is not a line.
        let p = push_point(&mut s, ORIGIN);
        assert!(s.add_offset_dimension(p, p, ORIGIN, true).is_err());
        // A zero-length line is degenerate geometry.
        let z = push_line(&mut s, ORIGIN, ORIGIN);
        assert!(s.add_offset_dimension(z, p, ORIGIN, true).is_err());
        // A missing id.
        assert!(s.add_offset_dimension(99, p, ORIGIN, true).is_err());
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
        // Both lines required.
        let p = push_point(&mut s, ORIGIN);
        assert!(s.add_angular_dimension(h, p, ORIGIN, true).is_err());
    }

    #[test]
    fn diameter_and_radial_dimension() {
        let mut s = sketch();
        let c = push_circle(&mut s, ORIGIN, 2.0);
        let dia = s.add_diameter_dimension(c, ORIGIN, true).expect("diameter");
        assert_eq!(dia.value(), 4.0);
        let rad = s.add_radial_dimension(c, ORIGIN, true).expect("radial");
        assert_eq!(rad.value(), 2.0);
        assert_eq!(dia.entity(), Some(c));
        // An ellipse is not a circle or arc: code 3 (§10.1 unsupported entity types).
        let e = push_ellipse(&mut s, 3.0, 1.0);
        assert_eq!(
            s.add_diameter_dimension(e, ORIGIN, true)
                .expect_err("ellipse")
                .code(),
            SketchErrorCode::BadApiCallError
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
        // A line: code 3.
        let l = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        assert!(
            s.add_ellipse_major_radius_dimension(l, ORIGIN, true)
                .is_err()
        );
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
        assert!(
            s.add_concentric_circle_dimension(c1, l, ORIGIN, true)
                .is_err()
        );
    }

    #[test]
    fn linear_diameter_doubles_the_distance() {
        let mut s = sketch();
        let center = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        let d_pt = push_point(&mut s, Point3::new(0.0, 3.0, 0.0));
        // §22.1: the linear diameter relative to AB through D is 6 — distance 3 × 2 (U-61).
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
        assert!(
            s.add_linear_diameter_dimension(center, tilted, ORIGIN, true)
                .is_err()
        );
        // A point is not a valid centerLine.
        assert!(
            s.add_linear_diameter_dimension(d_pt, d_pt, ORIGIN, true)
                .is_err()
        );
    }

    #[test]
    fn tangent_distance_values() {
        let mut s = sketch();
        let c1 = push_circle(&mut s, ORIGIN, 1.0);
        let c2 = push_circle(&mut s, Point3::new(10.0, 0.0, 0.0), 2.0);
        // Both near-side (both flags true): |10 − 1 − 2| = 7 (item 60's reading).
        let d = s
            .add_tangent_distance_dimension(c1, true, c2, true, ORIGIN, true)
            .expect("tangent");
        assert_eq!(d.value(), 7.0);
        assert_eq!(d.entity_one(), Some(c1));
        assert_eq!(d.circle_or_arc(), Some(c2));
        // entityOne far side (first flag false): |10 + 1 − 2| = 9. Driven: the flags are
        // creator params only (§10.3 records no flag member), so the same pair with a
        // second driving dimension is the item-61 duplicate reading.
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
        // entityTwo must be a circle or arc.
        let l = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        assert!(
            s.add_tangent_distance_dimension(p, true, l, true, ORIGIN, true)
                .is_err()
        );
    }

    #[test]
    fn duplicate_driving_dimension_fails_code_3() {
        let mut s = sketch();
        let c1 = push_circle(&mut s, ORIGIN, 2.0);
        let c2 = push_circle(&mut s, ORIGIN, 3.0);
        s.add_concentric_circle_dimension(c1, c2, ORIGIN, true)
            .expect("first driving");
        // §22.1: repeating a driving dimension fails code 3 — the swapped pair is the
        // same signature (item 61's unordered reading).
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
        // §10.1: driven dimensions are read-only; the set fails code 3 (item 62).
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
        // The second point moved to the new value; the first stayed.
        assert_eq!(point_at(&s, a), ORIGIN);
        assert_eq!(point_at(&s, b), Point3::new(9.0, 0.0, 0.0));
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
    fn a_driven_value_that_breaks_another_dimension_fails_and_changes_nothing() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(3.0, 4.0, 0.0));
        let aligned = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("aligned");
        let horizontal = s
            .add_distance_dimension(a, b, DimensionOrientations::Horizontal, ORIGIN, true)
            .expect("horizontal");
        let err = s
            .set_dimension_value(horizontal.id(), 4.0)
            .expect_err("conflict");
        assert_eq!(err, SketchError::InvalidGeometry("constraint_conflict"));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(point_at(&s, b), Point3::new(3.0, 4.0, 0.0));
        assert_eq!(dimension_of(&s, horizontal.id()).value(), 3.0);
        assert_eq!(dimension_of(&s, aligned.id()).value(), 5.0);
        // Values that are not finite and positive are rejected before anything moves.
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert_eq!(
                s.set_dimension_value(aligned.id(), bad),
                Err(SketchError::InvalidArgument("dimensionValue"))
            );
        }
        assert_eq!(point_at(&s, b), Point3::new(3.0, 4.0, 0.0));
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
        // Deleting the dimension nulls the link (§13.2's null arm — item 63).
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
        // §22.5: the first parameter is 0.30 cm — the signed distance reading (item 64).
        assert_eq!(first.value(), 0.3);
        assert_eq!(second.value(), -0.3);
    }

    #[test]
    fn dimensions_collection_view() {
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 0.0, 0.0));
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
        // Item 56: the creators' code-3/code-2 rejections are recorded (§10.1 failure modes,
        // §22.1); each leaves the dimension store as it was.
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 0.0, 0.0));
        let degenerate = push_line(&mut s, ORIGIN, ORIGIN);
        let line = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let arc = push_elliptical_arc(&mut s, 3.0, 2.0);
        s.add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("first driving dimension");
        let stored = s.dimensions().len();
        let twin = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect_err("driving twin");
        assert!(matches!(
            twin,
            SketchError::InvalidGeometry("dimension_over_constrained")
        ));
        assert_eq!(twin.code(), SketchErrorCode::BadApiCallError);
        let zero = s
            .add_offset_dimension(degenerate, a, ORIGIN, true)
            .expect_err("zero-length line");
        assert!(matches!(
            zero,
            SketchError::InvalidGeometry("degenerate_dimension_curve")
        ));
        assert_eq!(zero.code(), SketchErrorCode::BadApiCallError);
        let not_a_line = s
            .add_angular_dimension(a, line, ORIGIN, true)
            .expect_err("point as line");
        assert_eq!(not_a_line.code(), SketchErrorCode::BadApiCallError);
        let elliptical = s
            .add_ellipse_major_radius_dimension(arc, ORIGIN, true)
            .expect_err("elliptical arc");
        assert!(matches!(
            elliptical,
            SketchError::InternalValidation("ellipse_required")
        ));
        assert_eq!(elliptical.code(), SketchErrorCode::InternalValidationError);
        assert_eq!(s.dimensions().len(), stored);
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn orientation_measurement_absolute_unconfirmed() {
        // Item 57: Horizontal/Vertical measure |Δx|/|Δy| (absolute); the signed reading is
        // unconfirmed. Points in reverse order give the same value under the crate's reading.
        let mut s = sketch();
        let a = push_point(&mut s, Point3::new(5.0, 0.0, 0.0));
        let b = push_point(&mut s, ORIGIN);
        let d = s
            .add_distance_dimension(a, b, DimensionOrientations::Horizontal, ORIGIN, true)
            .expect("horizontal");
        assert_eq!(d.value(), 5.0);
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn angular_quadrant_unrecorded() {
        // Item 58: the crate records the unsigned direction angle in [0, π]; which of the
        // 4 angles the text position selects is unmodelled.
        let mut s = sketch();
        let h = push_line(&mut s, ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let v = push_line(&mut s, ORIGIN, Point3::new(0.0, 1.0, 0.0));
        let d = s
            .add_angular_dimension(h, v, ORIGIN, true)
            .expect("angular");
        assert!((d.value() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        // Reversed directions give the supplementary angle under the crate's reading.
        let h2 = push_line(&mut s, Point3::new(1.0, 0.0, 0.0), ORIGIN);
        let d2 = s
            .add_angular_dimension(h2, v, ORIGIN, true)
            .expect("angular2");
        assert!((d2.value() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn concentric_gap_absolute_unconfirmed() {
        // Item 59: the value is |r_one − r_two|; the order/sign convention is unrecorded.
        let mut s = sketch();
        let c1 = push_circle(&mut s, ORIGIN, 3.0);
        let c2 = push_circle(&mut s, ORIGIN, 2.0);
        let d = s
            .add_concentric_circle_dimension(c1, c2, ORIGIN, true)
            .expect("concentric");
        assert_eq!(d.value(), 1.0);
        // Non-concentric inputs record the gap without a concentricity check (item 59).
        let c3 = push_circle(&mut s, Point3::new(5.0, 0.0, 0.0), 2.0);
        assert!(
            s.add_concentric_circle_dimension(c2, c3, ORIGIN, true)
                .is_ok()
        );
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn tangent_distance_formula_unconfirmed() {
        // Item 60: value = |d − s₂·r₂ − s₁·r₁| (near-side flags +1); the line entityOne
        // reference is its start point. Fusion's measurement is not recorded.
        let mut s = sketch();
        let c1 = push_circle(&mut s, ORIGIN, 1.0);
        let c2 = push_circle(&mut s, Point3::new(10.0, 0.0, 0.0), 2.0);
        let d = s
            .add_tangent_distance_dimension(c1, true, c2, false, ORIGIN, true)
            .expect("mixed sides");
        assert_eq!(d.value(), 11.0);
        // A line entityOne: the start point is the reference.
        let l = push_line(&mut s, ORIGIN, Point3::new(0.0, 10.0, 0.0));
        let d2 = s
            .add_tangent_distance_dimension(l, true, c2, true, ORIGIN, true)
            .expect("line entity");
        assert_eq!(d2.value(), 8.0);
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn duplicate_check_scope_unconfirmed() {
        // Item 61: the duplicate check generalises §22.1's concentric fixture to every
        // creator: same kind + same unordered entity pair (orientation-sensitive for
        // Linear). The Linear orientation arm and the generalisation are the crate's reading.
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 0.0, 0.0));
        s.add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("aligned");
        // Same pair, different orientation: a different signature — records.
        assert!(
            s.add_distance_dimension(b, a, DimensionOrientations::Horizontal, ORIGIN, true)
                .is_ok()
        );
        // Same pair AND orientation: the driving twin fails.
        assert!(
            s.add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
                .is_err()
        );
    }

    #[test]
    fn a_driven_value_set_fails_code_3_and_changes_nothing() {
        // Item 62: setting the value of a driven dimension is a code-3 failure; the stored
        // value and the geometry stay as they were.
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 0.0, 0.0));
        let driven = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, false)
            .expect("driven");
        let err = s.set_dimension_value(driven.id(), 2.0).expect_err("driven");
        assert!(matches!(
            err,
            SketchError::InvalidArgument("dimensionValue")
        ));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(dimension_of(&s, driven.id()).value(), 1.0);
        assert!(!dimension_of(&s, driven.id()).is_driving());
        match s.entity_by_id(b) {
            Some(SE::Point(p)) => assert_eq!(p.geometry(), Point3::new(1.0, 0.0, 0.0)),
            _ => panic!("point b"),
        }
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn is_deletable_default_unconfirmed() {
        // Item 63: every crate dimension is created deletable; what makes Fusion's
        // isDeletable false is not recorded.
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 0.0, 0.0));
        let d = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("dim");
        assert!(d.is_deletable());
        assert!(s.delete_dimension(d.id()));
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn offset_dimension_defaults_unconfirmed() {
        // Item 64: the auto OffsetCurves dimension is driving with the signed offset as
        // its value; the text position is the input's dimensionPoint (or the origin when
        // absent); the retired addOffset path records no dimension (§13.2's null arm).
        let mut s = sketch();
        let l = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        let owned = curve_of(&s, l);
        let mut input = crate::offsets::OffsetConstraintInput::new(
            vec![owned],
            crate::patterns::ValueInput::Real(-0.3),
        )
        .expect("input");
        input.set_dimension_point(Some(Point3::new(1.0, 0.0, 0.0)));
        let constraint = s.add_offset2(&input).expect("offset");
        let d = dimension_of(&s, constraint.dimension().expect("dimension"));
        assert!(d.is_driving());
        assert_eq!(d.value(), -0.3);
        assert_eq!(d.text_position(), Point3::new(1.0, 0.0, 0.0));
        // The retired path: no dimension (§13.2 null).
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
    #[ignore = "needs differential confirmation"]
    fn kind_gate_tolerances_unconfirmed() {
        // Item 65: the parallel test is the crate's scale-relative f64::EPSILON test and
        // the degeneracy test is SketchLine::is_zero_length (the global point tolerance);
        // Fusion's tolerances are not recorded.
        let mut s = sketch();
        let l = push_line(&mut s, ORIGIN, Point3::new(10.0, 0.0, 0.0));
        // A near-parallel line at ~1e-9 rad is NOT parallel under the crate's tight test.
        let near = push_line(&mut s, ORIGIN, Point3::new(10.0, 10.0e-9, 0.0));
        assert!(s.add_offset_dimension(l, near, ORIGIN, true).is_err());
        // Exactly axis-aligned: parallel.
        let exact = push_line(
            &mut s,
            Point3::new(0.0, 2.0, 0.0),
            Point3::new(7.0, 2.0, 0.0),
        );
        assert!(s.add_offset_dimension(l, exact, ORIGIN, true).is_ok());
        // A zero-length line is degenerate (code 3), not a zero distance.
        let z = push_line(&mut s, ORIGIN, ORIGIN);
        assert!(s.add_angular_dimension(l, z, ORIGIN, true).is_err());
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn entity_deletion_removes_dimensions_unconfirmed() {
        // Item 66: deleting an entity a dimension dimensioning removes the dimension —
        // the store's dangling-reference invariant extended to the dimensions store. The
        // reference behaviour is not recorded; OffsetCurves dimensions reference offset
        // constraints, not entities, so entity deletion never removes them.
        let mut s = sketch();
        let a = push_point(&mut s, ORIGIN);
        let b = push_point(&mut s, Point3::new(1.0, 0.0, 0.0));
        let d = s
            .add_distance_dimension(a, b, DimensionOrientations::Aligned, ORIGIN, true)
            .expect("dim");
        assert!(s.delete_entity(a));
        assert!(s.dimension_by_id(d.id()).is_none());
        assert_eq!(s.dimensions().len(), 0);
    }
}
