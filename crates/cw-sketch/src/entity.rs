//! The sketch entity model: points, curves and text, with the per-type state flags.
//!
//! Mirrors `Xl::Fusion::SketchEntity` / `SketchPoint` / `SketchCurve<...>` and the concrete
//! curve classes from `FusionXLayer10`. State flags follow the spec's member table, which
//! was read off the `*_raw` bodies: `isReference` only transitions true→false, `isFixed` and
//! `isConstruction` are plain settable booleans, and `isVisible` is read-only and false for
//! automatically added geometry (origin point, projected face edges).

use cw_geom::{Arc3D, Circle3D, Line3D};
use cw_math::{Matrix4, Point3, Vector3};

use crate::error::SketchError;

/// Tolerance used by the per-type `is2D` test (sketch-space z == 0 within tolerance).
///
/// UNCERTAIN: the exact epsilon lives in the geometry kernel (`Ns::Geometry`), not in the
/// XLayer bodies; pinned as a behaviour test and registered in the UNCERTAIN register.
pub const IS_2D_TOLERANCE: f64 = 1e-7;

/// Identifies an entity inside its sketch. Fusion entities carry opaque handles; the crate uses
/// dense ids assigned at creation in the order entities enter the sketch.
pub type EntityId = usize;

/// Which flavour of curve an entity is. Mirrors the concrete `SketchCurve<T>` instantiations
/// found in the vtable thunks (1807e8c10 family): line, arc, circle, and the three spline
/// kinds, plus text variants.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CurveKind {
    Line,
    Arc,
    Circle,
    ControlPointSpline,
    FittedSpline,
    FixedSpline,
    LegacyText,
    MultiLineText,
    PathText,
}

/// A sketch point. `point` is stored in sketch space (the plane's local frame); the owning
/// sketch maps it to world space through its placement matrix.
#[derive(Clone, Debug)]
pub struct SketchPoint {
    pub id: EntityId,
    pub name: Option<String>,
    pub point: Point3,
    pub is_fixed: bool,
    pub is_reference: bool,
    pub is_construction: bool,
    /// False for automatically added geometry (the origin point, projected face edges).
    pub is_visible: bool,
    /// True when this point was created by projection/inclusion (link to source geometry).
    pub is_projected: bool,
}

impl SketchPoint {
    /// Creates a sketch point with the default state flags (all false except visibility).
    #[cfg(test)]
    fn new(id: EntityId, point: Point3, visible: bool) -> Self {
        Self {
            id,
            name: None,
            point,
            is_fixed: false,
            is_reference: false,
            is_construction: false,
            is_visible: visible,
            is_projected: false,
        }
    }

    /// `is2D` for points: the negation of the kernel's `is3D` test — sketch-space z is zero
    /// within [`IS_2D_TOLERANCE`].
    #[must_use]
    pub fn is2d(&self) -> bool {
        self.point.z.abs() <= IS_2D_TOLERANCE
    }
}

/// A sketch curve. The concrete geometry is one of the `curve` variants; splines keep their
/// control points for the `is2D` test (U-29: splines additionally test their control points).
#[derive(Clone, Debug)]
pub struct SketchCurve {
    pub id: EntityId,
    pub name: Option<String>,
    pub kind: CurveKind,
    pub curve: CurveGeometry,
    pub is_fixed: bool,
    pub is_reference: bool,
    pub is_construction: bool,
    pub is_visible: bool,
    pub is_projected: bool,
}

/// The analytic backing of a sketch curve. Lines and arcs/circles are stored in sketch space;
/// splines store their control polygon (and, for fitted splines, the fit points).
#[derive(Clone, Debug)]
pub enum CurveGeometry {
    Line(Line3D),
    Arc(Arc3D),
    Circle(Circle3D),
    ControlPointSpline {
        degree: u32,
        control_points: Vec<Point3>,
        knots: Vec<f64>,
    },
    FittedSpline {
        degree: u32,
        fit_points: Vec<Point3>,
    },
    FixedSpline {
        degree: u32,
        control_points: Vec<Point3>,
        knots: Vec<f64>,
        fit_points: Vec<Point3>,
    },
}

impl SketchCurve {
    /// `is2D` for curves. Points and plain curves test sketch-space z = 0 / coplanarity with
    /// the sketch X-Y plane within tolerance; splines additionally test their control points
    /// (U-29, read off the per-instantiation vtable thunks).
    #[must_use]
    pub fn is2d(&self) -> bool {
        match &self.curve {
            CurveGeometry::Line(l) => {
                let (s, e) = l.get_data();
                z_ok(s.z) && z_ok(e.z)
            }
            CurveGeometry::Arc(a) => z_ok(a.center().z),
            CurveGeometry::Circle(c) => z_ok(c.center().z),
            CurveGeometry::ControlPointSpline { control_points, .. }
            | CurveGeometry::FixedSpline { control_points, .. } => {
                control_points.iter().all(|p| z_ok(p.z))
            }
            CurveGeometry::FittedSpline { fit_points, .. } => fit_points.iter().all(|p| z_ok(p.z)),
        }
    }
}

fn z_ok(z: f64) -> bool {
    z.abs() <= IS_2D_TOLERANCE
}

/// Text entities: legacy text carries a placement matrix; multi-line and path text carry a
/// placement plane. `is2D` differs per variant (U-29): legacy text tests the placement matrix
/// against identity; multi-line/path text test plane coplanarity.
#[derive(Clone, Debug)]
pub struct SketchText {
    pub id: EntityId,
    pub name: Option<String>,
    pub kind: CurveKind,
    pub content: String,
    /// Legacy text placement matrix (identity means 2D).
    pub matrix: Option<Matrix4>,
    /// Multi-line / path text placement normal (zero z within tolerance means 2D).
    pub plane_normal: Option<Vector3>,
    pub is_fixed: bool,
    pub is_reference: bool,
    pub is_construction: bool,
    pub is_visible: bool,
}

impl SketchText {
    #[must_use]
    pub fn is2d(&self) -> bool {
        match self.kind {
            CurveKind::LegacyText => match &self.matrix {
                Some(m) => matrix_is_identity(m),
                None => false,
            },
            _ => match &self.plane_normal {
                // Multi-line/path text is 2D when its placement plane is coplanar with the
                // sketch X-Y plane: the normal is parallel to the sketch normal (Z).
                Some(n) => {
                    n.z.abs() > IS_2D_TOLERANCE
                        && n.x.abs() <= IS_2D_TOLERANCE * n.z.abs().max(1.0)
                        && n.y.abs() <= IS_2D_TOLERANCE * n.z.abs().max(1.0)
                }
                None => false,
            },
        }
    }
}

fn matrix_is_identity(m: &Matrix4) -> bool {
    m.as_array() == Matrix4::IDENTITY.as_array()
}

/// Any sketch entity. The three Rust types above are the three Fusion families.
#[derive(Clone, Debug)]
pub enum SketchEntity {
    Point(SketchPoint),
    Curve(SketchCurve),
    Text(SketchText),
}

impl SketchEntity {
    #[must_use]
    pub fn id(&self) -> EntityId {
        match self {
            Self::Point(p) => p.id,
            Self::Curve(c) => c.id,
            Self::Text(t) => t.id,
        }
    }

    /// `isReference` setter semantics: only the true→false transition succeeds (it breaks the
    /// link); false→true fails. Returns `Err(SketchError::InvalidArgument)` on the failing
    /// transition, matching the zero-value (`false`) return.
    pub fn set_is_reference(&mut self, value: bool) -> Result<(), SketchError> {
        let current = match self {
            Self::Point(p) => &mut p.is_reference,
            Self::Curve(c) => &mut c.is_reference,
            Self::Text(t) => &mut t.is_reference,
        };
        if !*current && value {
            return Err(SketchError::InvalidArgument("isReference"));
        }
        *current = value;
        Ok(())
    }

    /// `isFixed` / `isConstruction` setters: plain settable booleans, always succeed.
    pub fn set_is_fixed(&mut self, value: bool) {
        match self {
            Self::Point(p) => p.is_fixed = value,
            Self::Curve(c) => c.is_fixed = value,
            Self::Text(t) => t.is_fixed = value,
        }
    }

    pub fn set_is_construction(&mut self, value: bool) {
        if let Self::Curve(c) = self {
            c.is_construction = value;
        }
    }

    #[must_use]
    pub fn is2d(&self) -> bool {
        match self {
            Self::Point(p) => p.is2d(),
            Self::Curve(c) => c.is2d(),
            Self::Text(t) => t.is2d(),
        }
    }

    pub fn set_id(&mut self, id: EntityId) {
        match self {
            Self::Point(p) => p.id = id,
            Self::Curve(c) => c.id = id,
            Self::Text(t) => t.id = id,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(z: f64) -> SketchPoint {
        SketchPoint::new(0, Point3::new(1.0, 2.0, z), true)
    }

    #[test]
    fn point_is2d_tests_sketch_z_within_tolerance() {
        assert!(point(0.0).is2d());
        assert!(point(IS_2D_TOLERANCE).is2d());
        assert!(!point(IS_2D_TOLERANCE * 2.0).is2d());
        assert!(!point(-1.0).is2d());
    }

    #[test]
    fn reference_setter_only_true_to_false() {
        let mut e = SketchEntity::Point(point(0.0));
        // false→true fails.
        assert!(e.set_is_reference(true).is_err());
        assert!(!matches!(&e, SketchEntity::Point(p) if p.is_reference));
        // Set true through the projected-geometry path, then break the link.
        if let SketchEntity::Point(p) = &mut e {
            p.is_reference = true;
        }
        assert!(e.set_is_reference(false).is_ok());
        assert!(!matches!(&e, SketchEntity::Point(p) if p.is_reference));
    }

    #[test]
    fn legacy_text_is2d_is_identity_matrix() {
        let mut t = SketchText {
            id: 0,
            name: None,
            kind: CurveKind::LegacyText,
            content: "hi".into(),
            matrix: Some(Matrix4::IDENTITY),
            plane_normal: None,
            is_fixed: false,
            is_reference: false,
            is_construction: false,
            is_visible: true,
        };
        assert!(t.is2d());
        // A pure translation is not identity: legacy text off the plane is 3D.
        let mut translated = Matrix4::IDENTITY;
        translated.set_cell(0, 3, 1.0).expect("valid cell index");
        t.matrix = Some(translated);
        assert!(!t.is2d());
    }

    #[test]
    fn multiline_text_is2d_tests_plane_normal() {
        let t = SketchText {
            id: 0,
            name: None,
            kind: CurveKind::MultiLineText,
            content: "hi".into(),
            matrix: None,
            plane_normal: Some(Vector3::Z),
            is_fixed: false,
            is_reference: false,
            is_construction: false,
            is_visible: true,
        };
        assert!(t.is2d());
    }
}
