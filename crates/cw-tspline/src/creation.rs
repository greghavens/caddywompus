//! The creation layer (§5): the six shape inputs, the primitive cage
//! builders behind `addByShapeInput`, and the `TSplineBodies` collection.
//!
//! Every shape input is a plain record of the settled properties (§5.1
//! `create*Input`): the origin and the two direction vectors plus the shape's
//! own sizes. The direction vectors are **not** validated here — the
//! perpendicularity and length checks run when the body is built
//! (`addByShapeInput`, §5.1), never in the input constructors or the property
//! setters. Sizes are validated at set time (§5.3): every size/radius setter
//! refuses non-positive values (code 3) and every face-count setter refuses
//! values below its minimum; the kernel's own limits (radius ≤ 1e8 cm and
//! friends) are applied at build time.
//!
//! A shape input stores the caller's vectors **by reference** (§5.2): the
//! input keeps the objects the caller passed, so mutating a direction after
//! assigning it changes what the input carries. This crate's model keeps the
//! values; the by-reference aliasing behaviour is an implementation-layer
//! detail confirmed under Wine (UNCERTAIN pin).
//!
//! The primitive cages are model choices of this crate, not settled spec:
//! box and quadball are the boundary grid of their control lattice (a hollow
//! shell, topologically a sphere, whose face count matches the §5.3 budget
//! 2·(xy + yz + xz)); cylinder is an open tube (no caps — the TSM cap type
//! handles the ends); sphere is pole-collapsed with triangle bands; torus is
//! a closed wrapped grid (genus 1); plane is an open grid. Symmetry flags are
//! validated and passed through but do not change the cage topology here.

use crate::cage::{Cage, CageEdgeId, CageGripId, CageVertexId};
use crate::tsm::{TsmSurface, read_tsm};
use crate::{TsplineBody, TsplineError};
use cw_math::{Matrix4, Point3, Tolerance, Vector3};
use std::collections::HashMap;
use std::fs;

/// A corner of an `addFace` input (§6.7): a cage vertex, a cage grip, or a
/// point in the body's space. An input carries at least three corners (the
/// factory refuses fewer, code 3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FaceCorner {
    /// An existing cage vertex (§4.4).
    Vertex(CageVertexId),
    /// An existing cage grip (§4.5).
    Grip(CageGripId),
    /// A point in the body's space — not an existing entity; the kernel
    /// creates the corner it needs.
    Point(Point3),
}

// ---------------------------------------------------------------------------
// §5.2 the shape input base
// ---------------------------------------------------------------------------

/// The properties every shape input carries (§5.2 `TSplineShapeInput`): the
/// placement frame — origin plus the two direction vectors — and the three
/// mirror-symmetry flags. The direction setters reject only null (code 3);
/// zero length and perpendicularity are checked when the body is built
/// (§5.1). The symmetry flags default to false and are plain properties here.
#[derive(Clone, Debug, PartialEq)]
pub struct ShapeInputBase {
    /// The placement origin (§5.2 `origin`): the minimum corner of box and
    /// plane, the centre of the base of cylinder, or the centre of sphere,
    /// quadball and torus.
    pub origin: Point3,
    /// The local X direction (§5.2 `xDirection`).
    pub x_direction: Vector3,
    /// The local Y direction (§5.2 `yDirection`); it must be perpendicular to
    /// X, checked only at `addByShapeInput` (§5.1).
    pub y_direction: Vector3,
    /// Mirror symmetry about the local Y-Z plane (§5.2 `isXSymmetric`).
    pub is_x_symmetric: bool,
    /// Mirror symmetry about the local X-Z plane (§5.2 `isYSymmetric`).
    pub is_y_symmetric: bool,
    /// Mirror symmetry about the local X-Y plane (§5.2 `isZSymmetric`).
    pub is_z_symmetric: bool,
}

impl ShapeInputBase {
    /// A base from the three frame arguments of a `create*Input`: a null
    /// origin, xDirection or yDirection is code 3 (§5.1). The symmetry flags
    /// default to false (§5.2).
    pub(crate) fn new(
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
    ) -> Result<Self, TsplineError> {
        let Some(origin) = origin else {
            return Err(TsplineError::validation("origin"));
        };
        let Some(x_direction) = x_direction else {
            return Err(TsplineError::validation("xDirection"));
        };
        let Some(y_direction) = y_direction else {
            return Err(TsplineError::validation("yDirection"));
        };
        Ok(Self {
            origin,
            x_direction,
            y_direction,
            is_x_symmetric: false,
            is_y_symmetric: false,
            is_z_symmetric: false,
        })
    }

    /// Sets the origin (§5.2 `origin`); a null value is refused (code 3).
    pub fn set_origin(&mut self, origin: Option<Point3>) -> bool {
        match origin {
            Some(point) => {
                self.origin = point;
                true
            }
            None => false,
        }
    }

    /// Sets the X direction (§5.2 `xDirection`): the setter rejects only null
    /// (code 3) — neither length nor perpendicularity is checked here (§5.1).
    pub fn set_x_direction(&mut self, x_direction: Option<Vector3>) -> bool {
        match x_direction {
            Some(direction) => {
                self.x_direction = direction;
                true
            }
            None => false,
        }
    }

    /// Sets the Y direction (§5.2 `yDirection`): the setter rejects only null
    /// (code 3); perpendicularity to X is checked only at `addByShapeInput`.
    pub fn set_y_direction(&mut self, y_direction: Option<Vector3>) -> bool {
        match y_direction {
            Some(direction) => {
                self.y_direction = direction;
                true
            }
            None => false,
        }
    }
}

// ---------------------------------------------------------------------------
// §5.3 the six shape inputs
// ---------------------------------------------------------------------------

/// The "0 < value" check every size and radius setter applies (§5.3): a
/// value ≤ 0 — NaN included — is refused with code 3. Positive infinity
/// passes this layer; the kernel refuses it (§5.3 kernel limits).
fn require_positive(value: f64, param: &str) -> Result<(), TsplineError> {
    if value > 0.0 {
        Ok(())
    } else {
        Err(TsplineError::validation(param))
    }
}

/// The box shape input (§5.3 `TSplineBoxInput`): the three sizes and the
/// three face counts (default 2, 2, 2; setter minimum 1).
#[derive(Clone, Debug, PartialEq)]
pub struct BoxInput {
    /// The placement frame and the symmetry flags (§5.2). The three flags are
    /// passed through without symmetry-specific checks (§5.3).
    pub base: ShapeInputBase,
    /// The X size in cm (`xSize`); the setter refuses ≤ 0.
    pub x_size: f64,
    /// The Y size in cm (`ySize`); the setter refuses ≤ 0.
    pub y_size: f64,
    /// The Z size in cm (`zSize`); the setter refuses ≤ 0.
    pub z_size: f64,
    /// The face count along X (`xFaceCount`): default 2, setter minimum 1.
    pub x_face_count: u32,
    /// The face count along Y (`yFaceCount`): default 2, setter minimum 1.
    pub y_face_count: u32,
    /// The face count along Z (`zFaceCount`): default 2, setter minimum 1.
    pub z_face_count: u32,
}

impl BoxInput {
    /// A box input from the `createBoxInput` arguments (§5.1): a null origin,
    /// xDirection or yDirection is code 3; any size ≤ 0 is code 3 (the
    /// "0 < value" form, which refuses NaN too). The face counts default to
    /// 2, 2, 2 and are not arguments of the factory.
    pub fn new(
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
        x_size: f64,
        y_size: f64,
        z_size: f64,
    ) -> Result<Self, TsplineError> {
        let base = ShapeInputBase::new(origin, x_direction, y_direction)?;
        require_positive(x_size, "xSize")?;
        require_positive(y_size, "ySize")?;
        require_positive(z_size, "zSize")?;
        Ok(Self {
            base,
            x_size,
            y_size,
            z_size,
            x_face_count: 2,
            y_face_count: 2,
            z_face_count: 2,
        })
    }

    /// Sets `xSize` (cm): a value ≤ 0 is refused (code 3).
    pub fn set_x_size(&mut self, x_size: f64) -> bool {
        if x_size > 0.0 {
            self.x_size = x_size;
            true
        } else {
            false
        }
    }

    /// Sets `ySize` (cm): a value ≤ 0 is refused (code 3).
    pub fn set_y_size(&mut self, y_size: f64) -> bool {
        if y_size > 0.0 {
            self.y_size = y_size;
            true
        } else {
            false
        }
    }

    /// Sets `zSize` (cm): a value ≤ 0 is refused (code 3).
    pub fn set_z_size(&mut self, z_size: f64) -> bool {
        if z_size > 0.0 {
            self.z_size = z_size;
            true
        } else {
            false
        }
    }

    /// Sets `xFaceCount`: a value below the minimum (1) is refused (code 3);
    /// there is no upper bound at set time (§5.3).
    pub fn set_x_face_count(&mut self, x_face_count: u32) -> bool {
        if x_face_count >= 1 {
            self.x_face_count = x_face_count;
            true
        } else {
            false
        }
    }

    /// Sets `yFaceCount`: a value below the minimum (1) is refused (code 3).
    pub fn set_y_face_count(&mut self, y_face_count: u32) -> bool {
        if y_face_count >= 1 {
            self.y_face_count = y_face_count;
            true
        } else {
            false
        }
    }

    /// Sets `zFaceCount`: a value below the minimum (1) is refused (code 3).
    pub fn set_z_face_count(&mut self, z_face_count: u32) -> bool {
        if z_face_count >= 1 {
            self.z_face_count = z_face_count;
            true
        } else {
            false
        }
    }
}

/// The plane shape input (§5.3 `TSplinePlaneInput`): the two sizes and the
/// two face counts (default 2, 2; setter minimum 1).
#[derive(Clone, Debug, PartialEq)]
pub struct PlaneInput {
    /// The placement frame and the symmetry flags (§5.2). The Z flag is not
    /// passed to the request — ignored (§5.3).
    pub base: ShapeInputBase,
    /// The X size in cm (`xSize`); the setter refuses ≤ 0.
    pub x_size: f64,
    /// The Y size in cm (`ySize`); the setter refuses ≤ 0.
    pub y_size: f64,
    /// The face count along X (`xFaceCount`): default 2, setter minimum 1.
    pub x_face_count: u32,
    /// The face count along Y (`yFaceCount`): default 2, setter minimum 1.
    pub y_face_count: u32,
}

impl PlaneInput {
    /// A plane input from the `createPlaneInput` arguments (§5.1): the same
    /// null and positive-size rules as the box. The face counts default to
    /// 2, 2.
    pub fn new(
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
        x_size: f64,
        y_size: f64,
    ) -> Result<Self, TsplineError> {
        let base = ShapeInputBase::new(origin, x_direction, y_direction)?;
        require_positive(x_size, "xSize")?;
        require_positive(y_size, "ySize")?;
        Ok(Self {
            base,
            x_size,
            y_size,
            x_face_count: 2,
            y_face_count: 2,
        })
    }

    /// Sets `xSize` (cm): a value ≤ 0 is refused (code 3).
    pub fn set_x_size(&mut self, x_size: f64) -> bool {
        if x_size > 0.0 {
            self.x_size = x_size;
            true
        } else {
            false
        }
    }

    /// Sets `ySize` (cm): a value ≤ 0 is refused (code 3).
    pub fn set_y_size(&mut self, y_size: f64) -> bool {
        if y_size > 0.0 {
            self.y_size = y_size;
            true
        } else {
            false
        }
    }

    /// Sets `xFaceCount`: a value below the minimum (1) is refused (code 3).
    pub fn set_x_face_count(&mut self, x_face_count: u32) -> bool {
        if x_face_count >= 1 {
            self.x_face_count = x_face_count;
            true
        } else {
            false
        }
    }

    /// Sets `yFaceCount`: a value below the minimum (1) is refused (code 3).
    pub fn set_y_face_count(&mut self, y_face_count: u32) -> bool {
        if y_face_count >= 1 {
            self.y_face_count = y_face_count;
            true
        } else {
            false
        }
    }
}

/// The cylinder shape input (§5.3 `TSplineCylinderInput`): the base-centre
/// origin, the axis along local +Z, the radial and length face counts
/// (default 8, 4; setter minimum 3, 1) and the circular-symmetry properties.
#[derive(Clone, Debug, PartialEq)]
pub struct CylinderInput {
    /// The placement frame and the symmetry flags (§5.2). With circular
    /// symmetry on, the three mirror flags are ignored (sent as false).
    pub base: ShapeInputBase,
    /// The radius in cm (`radius`); the setter refuses ≤ 0.
    pub radius: f64,
    /// The height in cm (`height`); the setter refuses ≤ 0. The height
    /// extends from the base along local +Z.
    pub height: f64,
    /// The face count around the axis (`radialFaceCount`): default 8, setter
    /// minimum 3.
    pub radial_face_count: u32,
    /// The face count along the axis (`lengthFaceCount`): default 4, setter
    /// minimum 1.
    pub length_face_count: u32,
    /// Circular symmetry (`isCircularSymmetry`): default false. When true the
    /// mirror flags are ignored.
    pub is_circular_symmetry: bool,
    /// The circular-symmetry segment count (`symmetricFaceCount`): default 2,
    /// setter minimum 1. Used only when circular symmetry is on.
    pub symmetric_face_count: u32,
}

impl CylinderInput {
    /// A cylinder input from the `createCylinderInput` arguments (§5.1):
    /// `origin` is the centre of the base; a null frame argument or a radius
    /// or height ≤ 0 is code 3. The face counts default to 8 and 4.
    pub fn new(
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
        radius: f64,
        height: f64,
    ) -> Result<Self, TsplineError> {
        let base = ShapeInputBase::new(origin, x_direction, y_direction)?;
        require_positive(radius, "radius")?;
        require_positive(height, "height")?;
        Ok(Self {
            base,
            radius,
            height,
            radial_face_count: 8,
            length_face_count: 4,
            is_circular_symmetry: false,
            symmetric_face_count: 2,
        })
    }

    /// Sets `radius` (cm): a value ≤ 0 is refused (code 3).
    pub fn set_radius(&mut self, radius: f64) -> bool {
        if radius > 0.0 {
            self.radius = radius;
            true
        } else {
            false
        }
    }

    /// Sets `height` (cm): a value ≤ 0 is refused (code 3).
    pub fn set_height(&mut self, height: f64) -> bool {
        if height > 0.0 {
            self.height = height;
            true
        } else {
            false
        }
    }

    /// Sets `radialFaceCount`: a value below the minimum (3) is refused
    /// (code 3).
    pub fn set_radial_face_count(&mut self, radial_face_count: u32) -> bool {
        if radial_face_count >= 3 {
            self.radial_face_count = radial_face_count;
            true
        } else {
            false
        }
    }

    /// Sets `lengthFaceCount`: a value below the minimum (1) is refused
    /// (code 3).
    pub fn set_length_face_count(&mut self, length_face_count: u32) -> bool {
        if length_face_count >= 1 {
            self.length_face_count = length_face_count;
            true
        } else {
            false
        }
    }

    /// Sets `symmetricFaceCount`: a value below the minimum (1) is refused
    /// (code 3). Used only when circular symmetry is on.
    pub fn set_symmetric_face_count(&mut self, symmetric_face_count: u32) -> bool {
        if symmetric_face_count >= 1 {
            self.symmetric_face_count = symmetric_face_count;
            true
        } else {
            false
        }
    }
}

/// The sphere shape input (§5.3 `TSplineSphereInput`): the centre origin and
/// the longitude/latitude face counts (default 8, 8; setter minimum 3, 2)
/// plus the circular-symmetry properties.
#[derive(Clone, Debug, PartialEq)]
pub struct SphereInput {
    /// The placement frame and the symmetry flags (§5.2). `origin` is the
    /// centre; the pole axis is local Z. With circular symmetry on, the three
    /// mirror flags are ignored (sent as false).
    pub base: ShapeInputBase,
    /// The radius in cm (`radius`); the setter refuses ≤ 0.
    pub radius: f64,
    /// The longitude face count (`longitudeFaceCount`): default 8, setter
    /// minimum 3.
    pub longitude_face_count: u32,
    /// The latitude face count (`latitudeFaceCount`): default 8, setter
    /// minimum 2.
    pub latitude_face_count: u32,
    /// Circular symmetry (`isCircularSymmetry`): default false.
    pub is_circular_symmetry: bool,
    /// The circular-symmetry segment count (`symmetricFaceCount`): default 2,
    /// setter minimum 1.
    pub symmetric_face_count: u32,
}

impl SphereInput {
    /// A sphere input from the `createSphereInput` arguments (§5.1):
    /// `origin` is the centre; a null frame argument or a radius ≤ 0 is code
    /// 3. The face counts default to 8 and 8.
    pub fn new(
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
        radius: f64,
    ) -> Result<Self, TsplineError> {
        let base = ShapeInputBase::new(origin, x_direction, y_direction)?;
        require_positive(radius, "radius")?;
        Ok(Self {
            base,
            radius,
            longitude_face_count: 8,
            latitude_face_count: 8,
            is_circular_symmetry: false,
            symmetric_face_count: 2,
        })
    }

    /// Sets `radius` (cm): a value ≤ 0 is refused (code 3).
    pub fn set_radius(&mut self, radius: f64) -> bool {
        if radius > 0.0 {
            self.radius = radius;
            true
        } else {
            false
        }
    }

    /// Sets `longitudeFaceCount`: a value below the minimum (3) is refused
    /// (code 3).
    pub fn set_longitude_face_count(&mut self, longitude_face_count: u32) -> bool {
        if longitude_face_count >= 3 {
            self.longitude_face_count = longitude_face_count;
            true
        } else {
            false
        }
    }

    /// Sets `latitudeFaceCount`: a value below the minimum (2) is refused
    /// (code 3).
    pub fn set_latitude_face_count(&mut self, latitude_face_count: u32) -> bool {
        if latitude_face_count >= 2 {
            self.latitude_face_count = latitude_face_count;
            true
        } else {
            false
        }
    }

    /// Sets `symmetricFaceCount`: a value below the minimum (1) is refused
    /// (code 3).
    pub fn set_symmetric_face_count(&mut self, symmetric_face_count: u32) -> bool {
        if symmetric_face_count >= 1 {
            self.symmetric_face_count = symmetric_face_count;
            true
        } else {
            false
        }
    }
}

/// The quadball shape input (§5.3 `TSplineQuadballInput`): the centre origin
/// and the faces-per-side count (default 2; setter minimum 1).
#[derive(Clone, Debug, PartialEq)]
pub struct QuadballInput {
    /// The placement frame and the symmetry flags (§5.2). `origin` is the
    /// centre. The three flags are passed through without symmetry-specific
    /// checks (§5.3).
    pub base: ShapeInputBase,
    /// The radius in cm (`radius`); the setter refuses ≤ 0. The cage cube's
    /// half-edge is `radius / √3`, so the cage corners lie on the sphere of
    /// the input radius (§5.3 kernel rule).
    pub radius: f64,
    /// The faces per side of the quadball (`faceCount`): default 2, setter
    /// minimum 1.
    pub face_count: u32,
}

impl QuadballInput {
    /// A quadball input from the `createQuadballInput` arguments (§5.1):
    /// `origin` is the centre; a null frame argument or a radius ≤ 0 is code
    /// 3. The face count defaults to 2.
    pub fn new(
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
        radius: f64,
    ) -> Result<Self, TsplineError> {
        let base = ShapeInputBase::new(origin, x_direction, y_direction)?;
        require_positive(radius, "radius")?;
        Ok(Self {
            base,
            radius,
            face_count: 2,
        })
    }

    /// Sets `radius` (cm): a value ≤ 0 is refused (code 3).
    pub fn set_radius(&mut self, radius: f64) -> bool {
        if radius > 0.0 {
            self.radius = radius;
            true
        } else {
            false
        }
    }

    /// Sets `faceCount`: a value below the minimum (1) is refused (code 3).
    pub fn set_face_count(&mut self, face_count: u32) -> bool {
        if face_count >= 1 {
            self.face_count = face_count;
            true
        } else {
            false
        }
    }
}

/// The torus shape input (§5.3 `TSplineTorusInput`): the centre origin, the
/// major and minor radii and the two face counts (default 8, 4; setter
/// minimum 3, 3) plus the circular-symmetry properties. No check that
/// `minorRadius < majorRadius` exists anywhere in the API layer (§5.1).
#[derive(Clone, Debug, PartialEq)]
pub struct TorusInput {
    /// The placement frame and the symmetry flags (§5.2). `origin` is the
    /// centre; the axis is local +Z. With circular symmetry on, the three
    /// mirror flags are ignored (sent as false).
    pub base: ShapeInputBase,
    /// The major radius in cm (`majorRadius`); the setter refuses ≤ 0.
    pub major_radius: f64,
    /// The minor radius in cm (`minorRadius`); the setter refuses ≤ 0.
    pub minor_radius: f64,
    /// The face count around the axis (`majorFaceCount`): default 8, setter
    /// minimum 3.
    pub major_face_count: u32,
    /// The face count around the tube (`minorFaceCount`): default 4, setter
    /// minimum 3.
    pub minor_face_count: u32,
    /// Circular symmetry (`isCircularSymmetry`): default false.
    pub is_circular_symmetry: bool,
    /// The circular-symmetry segment count (`symmetricFaceCount`): default 2,
    /// setter minimum 1.
    pub symmetric_face_count: u32,
}

impl TorusInput {
    /// A torus input from the `createTorusInput` arguments (§5.1): the major
    /// radius comes **first**; `origin` is the centre. A null frame argument
    /// or either radius ≤ 0 is code 3. There is no `minorRadius <
    /// majorRadius` check anywhere in the API layer (§5.1). The face counts
    /// default to 8 and 4.
    pub fn new(
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, TsplineError> {
        let base = ShapeInputBase::new(origin, x_direction, y_direction)?;
        require_positive(major_radius, "majorRadius")?;
        require_positive(minor_radius, "minorRadius")?;
        Ok(Self {
            base,
            major_radius,
            minor_radius,
            major_face_count: 8,
            minor_face_count: 4,
            is_circular_symmetry: false,
            symmetric_face_count: 2,
        })
    }

    /// Sets `majorRadius` (cm): a value ≤ 0 is refused (code 3).
    pub fn set_major_radius(&mut self, major_radius: f64) -> bool {
        if major_radius > 0.0 {
            self.major_radius = major_radius;
            true
        } else {
            false
        }
    }

    /// Sets `minorRadius` (cm): a value ≤ 0 is refused (code 3).
    pub fn set_minor_radius(&mut self, minor_radius: f64) -> bool {
        if minor_radius > 0.0 {
            self.minor_radius = minor_radius;
            true
        } else {
            false
        }
    }

    /// Sets `majorFaceCount`: a value below the minimum (3) is refused
    /// (code 3).
    pub fn set_major_face_count(&mut self, major_face_count: u32) -> bool {
        if major_face_count >= 3 {
            self.major_face_count = major_face_count;
            true
        } else {
            false
        }
    }

    /// Sets `minorFaceCount`: a value below the minimum (3) is refused
    /// (code 3).
    pub fn set_minor_face_count(&mut self, minor_face_count: u32) -> bool {
        if minor_face_count >= 3 {
            self.minor_face_count = minor_face_count;
            true
        } else {
            false
        }
    }

    /// Sets `symmetricFaceCount`: a value below the minimum (1) is refused
    /// (code 3).
    pub fn set_symmetric_face_count(&mut self, symmetric_face_count: u32) -> bool {
        if symmetric_face_count >= 1 {
            self.symmetric_face_count = symmetric_face_count;
            true
        } else {
            false
        }
    }
}

/// Any of the six shape inputs (§5.1 `addByShapeInput` argument): each of the
/// six concrete input classes derives from `TSplineShapeInput` in the
/// original; here the base properties live in [`ShapeInputBase`], which every
/// variant carries as `base`.
#[derive(Clone, Debug)]
pub enum ShapeInput {
    /// `TSplineBoxInput`.
    Box(BoxInput),
    /// `TSplinePlaneInput`.
    Plane(PlaneInput),
    /// `TSplineCylinderInput`.
    Cylinder(CylinderInput),
    /// `TSplineSphereInput`.
    Sphere(SphereInput),
    /// `TSplineQuadballInput`.
    Quadball(QuadballInput),
    /// `TSplineTorusInput`.
    Torus(TorusInput),
}

impl ShapeInput {
    /// The placement frame and symmetry flags the input carries (§5.2).
    #[must_use]
    pub const fn base(&self) -> &ShapeInputBase {
        match self {
            Self::Box(input) => &input.base,
            Self::Plane(input) => &input.base,
            Self::Cylinder(input) => &input.base,
            Self::Sphere(input) => &input.base,
            Self::Quadball(input) => &input.base,
            Self::Torus(input) => &input.base,
        }
    }
}

// ---------------------------------------------------------------------------
// §5.3 checks at `addByShapeInput` time
// ---------------------------------------------------------------------------

/// The face budget of §5.3: the total number of cage faces may not exceed
/// 100,000.
const FACE_BUDGET: u64 = 100_000;

/// The failure the face budget reports: code 3, nothing created.
fn over_budget() -> TsplineError {
    TsplineError::validation_message("the face budget of 100,000 faces is exceeded")
}

/// Re-checks a face count against its setter minimum (§5.3: the sizes and
/// minimum counts are checked again when the input is used).
fn recheck_count(count: u32, min: u32, param: &str) -> Result<(), TsplineError> {
    if count >= min {
        Ok(())
    } else {
        Err(TsplineError::validation(param))
    }
}

/// The box face total 2·(x·y + y·z + x·z), or `None` on arithmetic overflow
/// (which is over budget).
fn box_face_total(x: u32, y: u32, z: u32) -> Option<u64> {
    let (x, y, z) = (x as u64, y as u64, z as u64);
    let xy = x.checked_mul(y)?;
    let yz = y.checked_mul(z)?;
    let xz = x.checked_mul(z)?;
    xy.checked_add(yz)?.checked_add(xz)?.checked_mul(2)
}

/// The plane face total x·y, or `None` on overflow.
fn plane_face_total(x: u32, y: u32) -> Option<u64> {
    (x as u64).checked_mul(y as u64)
}

/// The quadball face total 6·faceCount², or `None` on overflow.
fn quadball_face_total(face_count: u32) -> Option<u64> {
    let n = face_count as u64;
    n.checked_mul(n)?.checked_mul(6)
}

/// The revolved face total radial·length (times `symmetric_face_count` when
/// circular symmetry multiplies it), or `None` on overflow.
fn revolved_face_total(radial: u32, length: u32, circular: bool, symmetric: u32) -> Option<u64> {
    let total = (radial as u64).checked_mul(length as u64)?;
    if circular {
        total.checked_mul(symmetric as u64)?;
        Some(total * symmetric as u64)
    } else {
        Some(total)
    }
}

/// The box checks of §5.3: sizes, minimum counts, then the face budget. No
/// symmetry-specific checks — the three flags are passed through.
fn validate_box(input: &BoxInput) -> Result<(), TsplineError> {
    require_positive(input.x_size, "xSize")?;
    require_positive(input.y_size, "ySize")?;
    require_positive(input.z_size, "zSize")?;
    recheck_count(input.x_face_count, 1, "xFaceCount")?;
    recheck_count(input.y_face_count, 1, "yFaceCount")?;
    recheck_count(input.z_face_count, 1, "zFaceCount")?;
    match box_face_total(input.x_face_count, input.y_face_count, input.z_face_count) {
        Some(total) if total <= FACE_BUDGET => Ok(()),
        _ => Err(over_budget()),
    }
}

/// The plane checks of §5.3: sizes, minimum counts, then the face budget
/// **before** the symmetry rules (the plane's order). X symmetry needs
/// `xFaceCount` ≥ 2; Y symmetry needs `yFaceCount` ≥ 2; the Z flag is ignored.
fn validate_plane(input: &PlaneInput) -> Result<(), TsplineError> {
    require_positive(input.x_size, "xSize")?;
    require_positive(input.y_size, "ySize")?;
    recheck_count(input.x_face_count, 1, "xFaceCount")?;
    recheck_count(input.y_face_count, 1, "yFaceCount")?;
    match plane_face_total(input.x_face_count, input.y_face_count) {
        Some(total) if total <= FACE_BUDGET => {}
        _ => return Err(over_budget()),
    }
    if input.base.is_x_symmetric && input.x_face_count < 2 {
        return Err(TsplineError::validation_message(
            "X symmetry needs xFaceCount >= 2",
        ));
    }
    if input.base.is_y_symmetric && input.y_face_count < 2 {
        return Err(TsplineError::validation_message(
            "Y symmetry needs yFaceCount >= 2",
        ));
    }
    Ok(())
}

/// The cylinder checks of §5.3: sizes, minimum counts, then the symmetry
/// rules **before** the face budget (the revolved shapes' order). With
/// circular symmetry on, `symmetricFaceCount` must be ≥ 1 and the mirror
/// flags are sent as false; with it off, X or Y symmetry needs
/// `radialFaceCount` ≥ 4, X and Y together need a multiple of 4, and Z
/// symmetry needs `lengthFaceCount` ≥ 2.
fn validate_cylinder(input: &CylinderInput) -> Result<(), TsplineError> {
    require_positive(input.radius, "radius")?;
    require_positive(input.height, "height")?;
    recheck_count(input.radial_face_count, 3, "radialFaceCount")?;
    recheck_count(input.length_face_count, 1, "lengthFaceCount")?;
    if input.is_circular_symmetry {
        recheck_count(input.symmetric_face_count, 1, "symmetricFaceCount")?;
    } else {
        let (x, y, z) = (
            input.base.is_x_symmetric,
            input.base.is_y_symmetric,
            input.base.is_z_symmetric,
        );
        if (x || y) && input.radial_face_count < 4 {
            return Err(TsplineError::validation_message(
                "X or Y symmetry needs radialFaceCount >= 4",
            ));
        }
        if x && y && !input.radial_face_count.is_multiple_of(4) {
            return Err(TsplineError::validation_message(
                "X and Y symmetry needs radialFaceCount to be a multiple of 4",
            ));
        }
        if z && input.length_face_count < 2 {
            return Err(TsplineError::validation_message(
                "Z symmetry needs lengthFaceCount >= 2",
            ));
        }
    }
    match revolved_face_total(
        input.radial_face_count,
        input.length_face_count,
        input.is_circular_symmetry,
        input.symmetric_face_count,
    ) {
        Some(total) if total <= FACE_BUDGET => Ok(()),
        _ => Err(over_budget()),
    }
}

/// The sphere checks of §5.3: sizes, minimum counts, then the symmetry rules
/// before the face budget. X or Y symmetry needs `longitudeFaceCount` ≥ 4; X
/// and Y together need a multiple of 4; Z symmetry has no extra check.
fn validate_sphere(input: &SphereInput) -> Result<(), TsplineError> {
    require_positive(input.radius, "radius")?;
    recheck_count(input.longitude_face_count, 3, "longitudeFaceCount")?;
    recheck_count(input.latitude_face_count, 2, "latitudeFaceCount")?;
    if input.is_circular_symmetry {
        recheck_count(input.symmetric_face_count, 1, "symmetricFaceCount")?;
    } else {
        let (x, y) = (input.base.is_x_symmetric, input.base.is_y_symmetric);
        if (x || y) && input.longitude_face_count < 4 {
            return Err(TsplineError::validation_message(
                "X or Y symmetry needs longitudeFaceCount >= 4",
            ));
        }
        if x && y && !input.longitude_face_count.is_multiple_of(4) {
            return Err(TsplineError::validation_message(
                "X and Y symmetry needs longitudeFaceCount to be a multiple of 4",
            ));
        }
    }
    match revolved_face_total(
        input.longitude_face_count,
        input.latitude_face_count,
        input.is_circular_symmetry,
        input.symmetric_face_count,
    ) {
        Some(total) if total <= FACE_BUDGET => Ok(()),
        _ => Err(over_budget()),
    }
}

/// The quadball checks of §5.3: the radius, the minimum count and the face
/// budget 6·faceCount². No symmetry-specific checks.
fn validate_quadball(input: &QuadballInput) -> Result<(), TsplineError> {
    require_positive(input.radius, "radius")?;
    recheck_count(input.face_count, 1, "faceCount")?;
    match quadball_face_total(input.face_count) {
        Some(total) if total <= FACE_BUDGET => Ok(()),
        _ => Err(over_budget()),
    }
}

/// The torus checks of §5.3: the radii, the minimum counts, then the
/// symmetry rules before the face budget. Any mirror symmetry needs both
/// counts ≥ 4; X and Y together need `minorFaceCount` to be a multiple of 4
/// (the API rule — the kernel checks `majorFaceCount`, §5.3 consequences).
fn validate_torus(input: &TorusInput) -> Result<(), TsplineError> {
    require_positive(input.major_radius, "majorRadius")?;
    require_positive(input.minor_radius, "minorRadius")?;
    recheck_count(input.major_face_count, 3, "majorFaceCount")?;
    recheck_count(input.minor_face_count, 3, "minorFaceCount")?;
    if input.is_circular_symmetry {
        recheck_count(input.symmetric_face_count, 1, "symmetricFaceCount")?;
    } else {
        let (x, y, z) = (
            input.base.is_x_symmetric,
            input.base.is_y_symmetric,
            input.base.is_z_symmetric,
        );
        if (x || y || z) && (input.major_face_count < 4 || input.minor_face_count < 4) {
            return Err(TsplineError::validation_message(
                "mirror symmetry needs majorFaceCount >= 4 and minorFaceCount >= 4",
            ));
        }
        if x && y && !input.minor_face_count.is_multiple_of(4) {
            return Err(TsplineError::validation_message(
                "X and Y symmetry needs minorFaceCount to be a multiple of 4",
            ));
        }
    }
    match revolved_face_total(
        input.major_face_count,
        input.minor_face_count,
        input.is_circular_symmetry,
        input.symmetric_face_count,
    ) {
        Some(total) if total <= FACE_BUDGET => Ok(()),
        _ => Err(over_budget()),
    }
}

/// The per-shape validation of §5.3, run first at `addByShapeInput`: every
/// failure is code 3 and nothing is created.
fn validate_shape(input: &ShapeInput) -> Result<(), TsplineError> {
    match input {
        ShapeInput::Box(input) => validate_box(input),
        ShapeInput::Plane(input) => validate_plane(input),
        ShapeInput::Cylinder(input) => validate_cylinder(input),
        ShapeInput::Sphere(input) => validate_sphere(input),
        ShapeInput::Quadball(input) => validate_quadball(input),
        ShapeInput::Torus(input) => validate_torus(input),
    }
}

// ---------------------------------------------------------------------------
// §5.1 the direction check (run last, when the placement plane is built)
// ---------------------------------------------------------------------------

/// The §5.1 direction check: the placement-plane builder reads the two
/// directions with the zero-length allowance switched off, so a zero-length
/// (global tolerance) direction is refused with code 3 **before** any
/// perpendicularity test, X before Y. Then `yDirection` must be perpendicular
/// to `xDirection` within the default geometric tolerance. Both directions
/// are then normalised, so their lengths do not matter.
fn checked_directions(base: &ShapeInputBase) -> Result<(Vector3, Vector3), TsplineError> {
    let tol = Tolerance::GLOBAL;
    if base.x_direction.is_zero_length_with(tol) {
        return Err(TsplineError::validation_message(
            "xDirection is null, foreign or zero length",
        ));
    }
    if base.y_direction.is_zero_length_with(tol) {
        return Err(TsplineError::validation_message(
            "yDirection is null, foreign or zero length",
        ));
    }
    if !base
        .y_direction
        .is_perpendicular_to_with(base.x_direction, tol)
    {
        return Err(TsplineError::validation_message(
            "yDirection is not perpendicular to xDirection",
        ));
    }
    Ok((
        base.x_direction.normalized_with(tol),
        base.y_direction.normalized_with(tol),
    ))
}

// ---------------------------------------------------------------------------
// §5.3 kernel limits
// ---------------------------------------------------------------------------

/// The kernel radius bounds in cm (§5.3): radii in (0, 0.001) pass the API
/// and fail in the kernel — the API's "> 0" rule is not the effective
/// minimum.
const KERNEL_RADIUS_MIN: f64 = 0.001;
const KERNEL_RADIUS_MAX: f64 = 1e8;

/// The refusal a kernel validator produces (§5.3): a refused input makes
/// `primitive*` add a "create failed" status, so `addByShapeInput` fails with
/// code 3 carrying that status text, and nothing is created. The outcome
/// code (1 accepted, 22 below minimum, 21 above maximum, 6 refused symmetry)
/// is not carried past the API layer.
fn kernel_refusal() -> TsplineError {
    TsplineError::status("create failed")
}

/// The plane kernel checks (§5.3): the symmetry/count rules first (outcome
/// 22), then the 1,024 cap (outcome 21). Sizes are not checked.
fn kernel_limits_plane(input: &PlaneInput) -> Result<(), TsplineError> {
    if (input.base.is_x_symmetric && input.x_face_count < 2)
        || (input.base.is_y_symmetric && input.y_face_count < 2)
        || input.x_face_count == 0
        || input.y_face_count == 0
    {
        return Err(kernel_refusal());
    }
    if input.x_face_count > 1024 || input.y_face_count > 1024 {
        return Err(kernel_refusal());
    }
    Ok(())
}

/// The box kernel checks (§5.3): a zero count (22) or a count above 128
/// (21). The two corner points are not checked — an infinite box or plane
/// size is not range-checked by the kernel (UNCERTAIN-16).
fn kernel_limits_box(input: &BoxInput) -> Result<(), TsplineError> {
    if input.x_face_count == 0
        || input.y_face_count == 0
        || input.z_face_count == 0
        || input.x_face_count > 128
        || input.y_face_count > 128
        || input.z_face_count > 128
    {
        return Err(kernel_refusal());
    }
    Ok(())
}

/// The shared revolved-shape count caps (§5.3): without circular symmetry
/// each count must be ≤ 256; with it, each count ≤ 64 and
/// `symmetricFaceCount` ≤ 16 (and `symmetricFaceCount` 0 is outcome 22).
fn revolved_count_caps(
    counts: [u32; 2],
    circular: bool,
    symmetric: u32,
) -> Result<(), TsplineError> {
    if circular {
        if symmetric == 0 {
            return Err(kernel_refusal());
        }
        if counts[0] > 64 || counts[1] > 64 || symmetric > 16 {
            return Err(kernel_refusal());
        }
    } else if counts[0] > 256 || counts[1] > 256 {
        return Err(kernel_refusal());
    }
    Ok(())
}

/// The cylinder kernel checks (§5.3), in order: the radius and height bounds
/// (22/21), the count minimums (22), the mirror rules (22/6), then the caps.
/// With circular symmetry on the API sends the mirror flags as false, so the
/// mirror rules cannot fire and the circular caps apply.
fn kernel_limits_cylinder(input: &CylinderInput) -> Result<(), TsplineError> {
    if input.radius < KERNEL_RADIUS_MIN || input.height < KERNEL_RADIUS_MIN {
        return Err(kernel_refusal());
    }
    if input.radius > KERNEL_RADIUS_MAX || input.height > KERNEL_RADIUS_MAX {
        return Err(kernel_refusal());
    }
    if input.radial_face_count < 3 || input.length_face_count == 0 {
        return Err(kernel_refusal());
    }
    if !input.is_circular_symmetry {
        let (x, y, z) = (
            input.base.is_x_symmetric,
            input.base.is_y_symmetric,
            input.base.is_z_symmetric,
        );
        if (x || y) && input.radial_face_count < 4 {
            return Err(kernel_refusal());
        }
        if x && y && !input.radial_face_count.is_multiple_of(4) {
            return Err(kernel_refusal());
        }
        if z && input.length_face_count < 2 {
            return Err(kernel_refusal());
        }
    }
    revolved_count_caps(
        [input.radial_face_count, input.length_face_count],
        input.is_circular_symmetry,
        input.symmetric_face_count,
    )
}

/// The sphere kernel checks (§5.3), in order: the radius bounds (22/21), the
/// count minimums (22), the mirror rules (22/6 — Z symmetry has no extra
/// check), then the caps as for the cylinder.
fn kernel_limits_sphere(input: &SphereInput) -> Result<(), TsplineError> {
    if input.radius < KERNEL_RADIUS_MIN {
        return Err(kernel_refusal());
    }
    if input.radius > KERNEL_RADIUS_MAX {
        return Err(kernel_refusal());
    }
    if input.longitude_face_count < 3 || input.latitude_face_count < 2 {
        return Err(kernel_refusal());
    }
    if !input.is_circular_symmetry {
        let (x, y) = (input.base.is_x_symmetric, input.base.is_y_symmetric);
        if (x || y) && input.longitude_face_count < 4 {
            return Err(kernel_refusal());
        }
        if x && y && !input.longitude_face_count.is_multiple_of(4) {
            return Err(kernel_refusal());
        }
    }
    revolved_count_caps(
        [input.longitude_face_count, input.latitude_face_count],
        input.is_circular_symmetry,
        input.symmetric_face_count,
    )
}

/// The quadball kernel checks (§5.3): the radius bounds (22/21) and the
/// face-count bounds (0 is 22, above 32 is 21).
fn kernel_limits_quadball(input: &QuadballInput) -> Result<(), TsplineError> {
    if input.radius < KERNEL_RADIUS_MIN {
        return Err(kernel_refusal());
    }
    if input.radius > KERNEL_RADIUS_MAX {
        return Err(kernel_refusal());
    }
    if input.face_count == 0 || input.face_count > 32 {
        return Err(kernel_refusal());
    }
    Ok(())
}

/// The torus kernel checks (§5.3), in order: the radius bounds (22/21 — the
/// request passes the minor values before the major ones, but both are
/// checked), the count minimums (22), the mirror rules (22; X and Y with
/// **majorFaceCount** not a multiple of 4 is outcome 6 — the API checked
/// `minorFaceCount`, §5.3 consequences), then the caps.
fn kernel_limits_torus(input: &TorusInput) -> Result<(), TsplineError> {
    if input.minor_radius < KERNEL_RADIUS_MIN || input.major_radius < KERNEL_RADIUS_MIN {
        return Err(kernel_refusal());
    }
    if input.minor_radius > KERNEL_RADIUS_MAX || input.major_radius > KERNEL_RADIUS_MAX {
        return Err(kernel_refusal());
    }
    if input.major_face_count < 3 || input.minor_face_count < 3 {
        return Err(kernel_refusal());
    }
    if !input.is_circular_symmetry {
        let (x, y, z) = (
            input.base.is_x_symmetric,
            input.base.is_y_symmetric,
            input.base.is_z_symmetric,
        );
        if (x || y || z) && (input.major_face_count < 4 || input.minor_face_count < 4) {
            return Err(kernel_refusal());
        }
        if x && y && !input.major_face_count.is_multiple_of(4) {
            return Err(kernel_refusal());
        }
    }
    revolved_count_caps(
        [input.major_face_count, input.minor_face_count],
        input.is_circular_symmetry,
        input.symmetric_face_count,
    )
}

/// The kernel limits of §5.3, run after the direction check (the request
/// reaches the kernel after the placement plane is built).
fn kernel_limits(input: &ShapeInput) -> Result<(), TsplineError> {
    match input {
        ShapeInput::Box(input) => kernel_limits_box(input),
        ShapeInput::Plane(input) => kernel_limits_plane(input),
        ShapeInput::Cylinder(input) => kernel_limits_cylinder(input),
        ShapeInput::Sphere(input) => kernel_limits_sphere(input),
        ShapeInput::Quadball(input) => kernel_limits_quadball(input),
        ShapeInput::Torus(input) => kernel_limits_torus(input),
    }
}

// ---------------------------------------------------------------------------
// The primitive cage builders
// ---------------------------------------------------------------------------

/// Adds the edge between two vertices once: the dedup map keys on the ordered
/// pair, so adjacent faces share one edge object.
fn shared_edge(
    cage: &mut Cage,
    seen: &mut HashMap<(CageVertexId, CageVertexId), CageEdgeId>,
    a: CageVertexId,
    b: CageVertexId,
) -> CageEdgeId {
    let key = if a <= b { (a, b) } else { (b, a) };
    if let Some(&id) = seen.get(&key) {
        return id;
    }
    let id = cage.add_edge(a, b);
    seen.insert(key, id);
    id
}

/// Adds the quad face with its four boundary edges (shared with neighbours).
fn quad_face(
    cage: &mut Cage,
    seen: &mut HashMap<(CageVertexId, CageVertexId), CageEdgeId>,
    quad: [CageVertexId; 4],
) {
    let edges = [
        shared_edge(cage, seen, quad[0], quad[1]),
        shared_edge(cage, seen, quad[1], quad[2]),
        shared_edge(cage, seen, quad[2], quad[3]),
        shared_edge(cage, seen, quad[3], quad[0]),
    ];
    cage.add_face(edges.to_vec(), quad.to_vec());
}

/// Adds the triangle face with its three boundary edges.
fn tri_face(
    cage: &mut Cage,
    seen: &mut HashMap<(CageVertexId, CageVertexId), CageEdgeId>,
    tri: [CageVertexId; 3],
) {
    let edges = [
        shared_edge(cage, seen, tri[0], tri[1]),
        shared_edge(cage, seen, tri[1], tri[2]),
        shared_edge(cage, seen, tri[2], tri[0]),
    ];
    cage.add_face(edges.to_vec(), tri.to_vec());
}

/// The plane cage: an open (nx+1)×(ny+1) vertex grid with nx·ny quad faces
/// (the §5.3 budget). The origin is the minimum corner; the grid spans xSize
/// along local X and ySize along local Y at z = 0.
fn build_plane_cage(input: &PlaneInput) -> Cage {
    let nx = input.x_face_count as usize;
    let ny = input.y_face_count as usize;
    debug_assert!(nx >= 1 && ny >= 1, "validated before the build");
    let mut cage = Cage::new();
    let mut grid: Vec<Vec<CageVertexId>> = Vec::with_capacity(ny + 1);
    for j in 0..=ny {
        let mut row = Vec::with_capacity(nx + 1);
        for i in 0..=nx {
            row.push(cage.add_vertex(Point3::new(
                input.x_size * i as f64 / nx as f64,
                input.y_size * j as f64 / ny as f64,
                0.0,
            )));
        }
        grid.push(row);
    }
    let mut seen = HashMap::new();
    for j in 0..ny {
        for i in 0..nx {
            quad_face(
                &mut cage,
                &mut seen,
                [
                    grid[j][i],
                    grid[j][i + 1],
                    grid[j + 1][i + 1],
                    grid[j + 1][i],
                ],
            );
        }
    }
    cage
}

/// The box cage: the **boundary grid** of the (nx+1)×(ny+1)×(nz+1) control
/// lattice — every vertex with at least one coordinate on the boundary, every
/// lattice edge that lies on the boundary surface, and one quad per boundary
/// cell of the six sides, wound outward. The topology is a sphere and the
/// face count matches the §5.3 budget 2·(xy + yz + xz); this matches the
/// Fusion wireframe recollection (a modeling choice of this crate).
///
/// `corner` and `size` are the minimum corner and the extents in the local
/// placement frame: the box API passes the frame origin and the point
/// (xSize, ySize, zSize) of the frame (the kernel builder takes two corner
/// points); the quadball passes the centred cube of half-edge
/// `radius / √3`.
fn build_box_cage(nx: usize, ny: usize, nz: usize, corner: Point3, size: Vector3) -> Cage {
    debug_assert!(nx >= 1 && ny >= 1 && nz >= 1, "validated before the build");
    let mut cage = Cage::new();
    let mut grid: HashMap<(usize, usize, usize), CageVertexId> = HashMap::new();
    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                let boundary = i == 0 || i == nx || j == 0 || j == ny || k == 0 || k == nz;
                if !boundary {
                    continue;
                }
                let position = Point3::new(
                    corner.x + size.x * i as f64 / nx as f64,
                    corner.y + size.y * j as f64 / ny as f64,
                    corner.z + size.z * k as f64 / nz as f64,
                );
                grid.insert((i, j, k), cage.add_vertex(position));
            }
        }
    }
    let mut seen = HashMap::new();
    // Lattice edges along X at (j, k): on the surface when j or k is on the
    // boundary of its axis.
    for j in 0..=ny {
        for k in 0..=nz {
            if j == 0 || j == ny || k == 0 || k == nz {
                for i in 0..nx {
                    shared_edge(&mut cage, &mut seen, grid[&(i, j, k)], grid[&(i + 1, j, k)]);
                }
            }
        }
    }
    // Lattice edges along Y at (i, k).
    for i in 0..=nx {
        for k in 0..=nz {
            if i == 0 || i == nx || k == 0 || k == nz {
                for j in 0..ny {
                    shared_edge(&mut cage, &mut seen, grid[&(i, j, k)], grid[&(i, j + 1, k)]);
                }
            }
        }
    }
    // Lattice edges along Z at (i, j).
    for i in 0..=nx {
        for j in 0..=ny {
            if i == 0 || i == nx || j == 0 || j == ny {
                for k in 0..nz {
                    shared_edge(&mut cage, &mut seen, grid[&(i, j, k)], grid[&(i, j, k + 1)]);
                }
            }
        }
    }
    // One quad per boundary cell of each of the six sides, wound outward.
    for i in 0..nx {
        for j in 0..ny {
            // Side z = 0 (outward −Z).
            quad_face(
                &mut cage,
                &mut seen,
                [
                    grid[&(i, j, 0)],
                    grid[&(i, j + 1, 0)],
                    grid[&(i + 1, j + 1, 0)],
                    grid[&(i + 1, j, 0)],
                ],
            );
            // Side z = nz (outward +Z).
            quad_face(
                &mut cage,
                &mut seen,
                [
                    grid[&(i, j, nz)],
                    grid[&(i + 1, j, nz)],
                    grid[&(i + 1, j + 1, nz)],
                    grid[&(i, j + 1, nz)],
                ],
            );
        }
    }
    for i in 0..nx {
        for k in 0..nz {
            // Side y = 0 (outward −Y).
            quad_face(
                &mut cage,
                &mut seen,
                [
                    grid[&(i, 0, k)],
                    grid[&(i + 1, 0, k)],
                    grid[&(i + 1, 0, k + 1)],
                    grid[&(i, 0, k + 1)],
                ],
            );
            // Side y = ny (outward +Y).
            quad_face(
                &mut cage,
                &mut seen,
                [
                    grid[&(i, ny, k)],
                    grid[&(i, ny, k + 1)],
                    grid[&(i + 1, ny, k + 1)],
                    grid[&(i + 1, ny, k)],
                ],
            );
        }
    }
    for j in 0..ny {
        for k in 0..nz {
            // Side x = 0 (outward −X).
            quad_face(
                &mut cage,
                &mut seen,
                [
                    grid[&(0, j, k)],
                    grid[&(0, j, k + 1)],
                    grid[&(0, j + 1, k + 1)],
                    grid[&(0, j + 1, k)],
                ],
            );
            // Side x = nx (outward +X).
            quad_face(
                &mut cage,
                &mut seen,
                [
                    grid[&(nx, j, k)],
                    grid[&(nx, j + 1, k)],
                    grid[&(nx, j + 1, k + 1)],
                    grid[&(nx, j, k + 1)],
                ],
            );
        }
    }
    cage
}

/// The quadball cage: the box boundary grid with three equal counts and the
/// centred cube whose half-edge is `radius / √3` (§5.3 kernel rule: the cage
/// cube's half-edge is radius/√3, so the cage corners lie on the sphere of
/// the input radius).
fn build_quadball_cage(input: &QuadballInput) -> Cage {
    let n = input.face_count as usize;
    let half = input.radius / 3.0f64.sqrt();
    build_box_cage(
        n,
        n,
        n,
        Point3::new(-half, -half, -half),
        Vector3::new(2.0 * half, 2.0 * half, 2.0 * half),
    )
}

/// The cylinder cage: an open tube — `radial` vertices per ring, one ring per
/// length step (`radial·(length+1)` vertices), `radial·length` quad side
/// faces and no caps (the TSM cap type handles the ends). The origin is the
/// centre of the base; the axis is local +Z and the height extends from
/// z = 0 to z = height.
fn build_cylinder_cage(input: &CylinderInput) -> Cage {
    let radial = input.radial_face_count as usize;
    let length = input.length_face_count as usize;
    debug_assert!(radial >= 3 && length >= 1, "validated before the build");
    let mut cage = Cage::new();
    let mut rings: Vec<Vec<CageVertexId>> = Vec::with_capacity(length + 1);
    for l in 0..=length {
        let z = input.height * l as f64 / length as f64;
        let mut ring = Vec::with_capacity(radial);
        for i in 0..radial {
            let theta = 2.0 * std::f64::consts::PI * i as f64 / radial as f64;
            ring.push(cage.add_vertex(Point3::new(
                input.radius * theta.cos(),
                input.radius * theta.sin(),
                z,
            )));
        }
        rings.push(ring);
    }
    let mut seen = HashMap::new();
    for l in 0..length {
        for i in 0..radial {
            let j = (i + 1) % radial;
            quad_face(
                &mut cage,
                &mut seen,
                [rings[l][i], rings[l][j], rings[l + 1][j], rings[l + 1][i]],
            );
        }
    }
    cage
}

/// The sphere cage: two poles and (latitude−1) rings of longitude vertices —
/// the top and bottom bands are triangles meeting at the poles, the middle
/// bands are quads; `latitude·longitude` faces in total (the §5.3 budget).
/// The origin is the centre; the pole axis is local Z. Winding is outward
/// everywhere: shared edges are traversed in opposite directions by the two
/// faces that use them.
fn build_sphere_cage(input: &SphereInput) -> Cage {
    let lon = input.longitude_face_count as usize;
    let lat = input.latitude_face_count as usize;
    debug_assert!(lon >= 3 && lat >= 2, "validated before the build");
    let mut cage = Cage::new();
    let mut rings: Vec<Vec<CageVertexId>> = Vec::with_capacity(lat);
    for r in 1..lat {
        let phi = std::f64::consts::PI * r as f64 / lat as f64;
        let ring_radius = input.radius * phi.sin();
        let z = input.radius * phi.cos();
        let mut ring = Vec::with_capacity(lon);
        for i in 0..lon {
            let theta = 2.0 * std::f64::consts::PI * i as f64 / lon as f64;
            ring.push(cage.add_vertex(Point3::new(
                ring_radius * theta.cos(),
                ring_radius * theta.sin(),
                z,
            )));
        }
        rings.push(ring);
    }
    let north = cage.add_vertex(Point3::new(0.0, 0.0, input.radius));
    let south = cage.add_vertex(Point3::new(0.0, 0.0, -input.radius));
    let mut seen = HashMap::new();
    // Top band: triangles at the north pole.
    for i in 0..lon {
        tri_face(
            &mut cage,
            &mut seen,
            [north, rings[0][i], rings[0][(i + 1) % lon]],
        );
    }
    // Middle bands: quads between consecutive rings.
    for b in 0..lat - 2 {
        for i in 0..lon {
            let j = (i + 1) % lon;
            quad_face(
                &mut cage,
                &mut seen,
                [rings[b][i], rings[b + 1][i], rings[b + 1][j], rings[b][j]],
            );
        }
    }
    // Bottom band: triangles at the south pole (the last ring is
    // `lat - 2`: the rings run `1..lat`, one per latitude step above the
    // equator side).
    let last = lat - 2;
    for i in 0..lon {
        tri_face(
            &mut cage,
            &mut seen,
            [rings[last][(i + 1) % lon], rings[last][i], south],
        );
    }
    cage
}

/// The torus cage: a closed wrapped grid — `major·minor` vertices and the
/// same number of quad faces, wrapped in both directions (genus 1, Euler
/// characteristic 0). The origin is the centre; the axis is local +Z; the
/// ring centre circle of radius `majorRadius` lies in the local X-Y plane
/// and the tube radius is `minorRadius`. A `minorRadius ≥ majorRadius` is
/// **not** refused anywhere (§5.1): the cage self-intersects and what it
/// looks like is UNCERTAIN-16.
fn build_torus_cage(input: &TorusInput) -> Cage {
    let major = input.major_face_count as usize;
    let minor = input.minor_face_count as usize;
    debug_assert!(major >= 3 && minor >= 3, "validated before the build");
    let mut cage = Cage::new();
    let mut grid: Vec<Vec<CageVertexId>> = Vec::with_capacity(major);
    for i in 0..major {
        let theta = 2.0 * std::f64::consts::PI * i as f64 / major as f64;
        let mut ring = Vec::with_capacity(minor);
        for j in 0..minor {
            let phi = 2.0 * std::f64::consts::PI * j as f64 / minor as f64;
            let ring_radius = input.major_radius + input.minor_radius * phi.cos();
            ring.push(cage.add_vertex(Point3::new(
                ring_radius * theta.cos(),
                ring_radius * theta.sin(),
                input.minor_radius * phi.sin(),
            )));
        }
        grid.push(ring);
    }
    let mut seen = HashMap::new();
    for i in 0..major {
        let i2 = (i + 1) % major;
        for j in 0..minor {
            let j2 = (j + 1) % minor;
            quad_face(
                &mut cage,
                &mut seen,
                [grid[i][j], grid[i2][j], grid[i2][j2], grid[i][j2]],
            );
        }
    }
    cage
}

/// Builds the cage of a primitive in the **local coordinates** of the
/// placement frame; the caller maps it into the frame.
fn build_cage(input: &ShapeInput) -> Cage {
    match input {
        ShapeInput::Box(input) => build_box_cage(
            input.x_face_count as usize,
            input.y_face_count as usize,
            input.z_face_count as usize,
            Point3::ORIGIN,
            Vector3::new(input.x_size, input.y_size, input.z_size),
        ),
        ShapeInput::Plane(input) => build_plane_cage(input),
        ShapeInput::Cylinder(input) => build_cylinder_cage(input),
        ShapeInput::Sphere(input) => build_sphere_cage(input),
        ShapeInput::Quadball(input) => build_quadball_cage(input),
        ShapeInput::Torus(input) => build_torus_cage(input),
    }
}

// ---------------------------------------------------------------------------
// §5.1 the TSplineBodies collection
// ---------------------------------------------------------------------------

/// The owner a `TSplineBodies` collection was taken from (§5.1), mirroring
/// [`ManagerOwner`](crate::ManagerOwner).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodiesOwner {
    /// `Component.tSplineBodies`: in a design that is not direct-modeling,
    /// every creating method fails with code 3 — the Component collection
    /// does **not** create a form feature implicitly (UNCERTAIN-12 resolved).
    Component,
    /// `FormFeature.tSplineBodies`: adds into that feature; always full.
    FormFeature,
}

/// Whether a creating method is allowed for the owner (§5.1): the guard runs
/// **before** any input check, mirroring the manager's mutator gate.
fn creator_allowed(owner: BodiesOwner, direct_modeling: bool) -> bool {
    match owner {
        BodiesOwner::FormFeature => true,
        BodiesOwner::Component => direct_modeling,
    }
}

/// The failure a refused creator call reports (§5.1): code 3; the caller sees
/// null.
fn refused_creation() -> TsplineError {
    TsplineError::validation_message(
        "the collection belongs to a Component of a parametric design; the method must be called on FormFeature.tSplineBodies",
    )
}

/// The creation collection (§5.1 `TSplineBodies`): the six shape inputs and
/// the TSM import entry points, over the bodies it owns.
#[derive(Debug)]
pub struct TsplineBodies {
    owner: BodiesOwner,
    /// Whether the design is direct-modeling (the Component guard §5.1).
    direct_modeling: bool,
    bodies: Vec<TsplineBody>,
}

impl TsplineBodies {
    /// A collection with the given owner and design mode.
    pub fn new(owner: BodiesOwner, direct_modeling: bool) -> Self {
        Self {
            owner,
            direct_modeling,
            bodies: Vec::new(),
        }
    }

    /// The owner the collection came from (§5.1).
    #[must_use]
    pub const fn owner(&self) -> BodiesOwner {
        self.owner
    }

    /// The browser name of the next created body: sequential
    /// `"T-Spline{n}"` — a model choice of this crate; the spec does not
    /// settle the naming scheme.
    fn next_body_name(&self) -> String {
        format!("T-Spline{}", self.bodies.len() + 1)
    }

    // ------------------------------------------------------------------
    // Collection access (§5.1): not guarded.
    // ------------------------------------------------------------------

    /// `count` (§5.1): the number of bodies.
    #[must_use]
    pub fn count(&self) -> usize {
        self.bodies.len()
    }

    /// `item` (§5.1): the body at the index. An out-of-range index is code 3
    /// (the caller sees null).
    pub fn item(&self, index: usize) -> Result<&TsplineBody, TsplineError> {
        self.bodies
            .get(index)
            .ok_or_else(|| TsplineError::validation("index"))
    }

    /// `itemByName` (§5.1): the body whose browser name matches,
    /// case-sensitively. No match is null without an error.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&TsplineBody> {
        self.bodies.iter().find(|body| body.name() == name)
    }

    /// The bodies in creation order (the collection's live view).
    #[must_use]
    pub fn bodies(&self) -> &[TsplineBody] {
        &self.bodies
    }

    /// The mutable bodies in creation order — the borrowing path the manager
    /// layer uses (§6.1: `Manager::new` takes `&mut` bodies).
    pub fn bodies_mut(&mut self) -> &mut [TsplineBody] {
        &mut self.bodies
    }

    // ------------------------------------------------------------------
    // §5.1 the six create*Input factories (guarded).
    // ------------------------------------------------------------------

    /// `createBoxInput` (§5.1): the box shape input. In a non-direct-modeling
    /// design a Component collection fails with code 3 here — the guard runs
    /// before any input check. Otherwise a null origin, xDir or yDir is code
    /// 3 and any size ≤ 0 is code 3 ([`BoxInput::new`]).
    #[allow(clippy::too_many_arguments)]
    pub fn create_box_input(
        &self,
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
        x_size: f64,
        y_size: f64,
        z_size: f64,
    ) -> Result<BoxInput, TsplineError> {
        if !creator_allowed(self.owner, self.direct_modeling) {
            return Err(refused_creation());
        }
        BoxInput::new(origin, x_direction, y_direction, x_size, y_size, z_size)
    }

    /// `createPlaneInput` (§5.1): the plane shape input; the same guard and
    /// null/positive rules as [`create_box_input`](Self::create_box_input).
    pub fn create_plane_input(
        &self,
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
        x_size: f64,
        y_size: f64,
    ) -> Result<PlaneInput, TsplineError> {
        if !creator_allowed(self.owner, self.direct_modeling) {
            return Err(refused_creation());
        }
        PlaneInput::new(origin, x_direction, y_direction, x_size, y_size)
    }

    /// `createCylinderInput` (§5.1): the cylinder shape input (`origin` is
    /// the centre of the base); the same guard and rules.
    pub fn create_cylinder_input(
        &self,
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
        radius: f64,
        height: f64,
    ) -> Result<CylinderInput, TsplineError> {
        if !creator_allowed(self.owner, self.direct_modeling) {
            return Err(refused_creation());
        }
        CylinderInput::new(origin, x_direction, y_direction, radius, height)
    }

    /// `createSphereInput` (§5.1): the sphere shape input (`origin` is the
    /// centre); the same guard and rules.
    pub fn create_sphere_input(
        &self,
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
        radius: f64,
    ) -> Result<SphereInput, TsplineError> {
        if !creator_allowed(self.owner, self.direct_modeling) {
            return Err(refused_creation());
        }
        SphereInput::new(origin, x_direction, y_direction, radius)
    }

    /// `createQuadballInput` (§5.1): the quadball shape input (`origin` is
    /// the centre); the same guard and rules.
    pub fn create_quadball_input(
        &self,
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
        radius: f64,
    ) -> Result<QuadballInput, TsplineError> {
        if !creator_allowed(self.owner, self.direct_modeling) {
            return Err(refused_creation());
        }
        QuadballInput::new(origin, x_direction, y_direction, radius)
    }

    /// `createTorusInput` (§5.1): the torus shape input — the **major**
    /// radius comes first; `origin` is the centre. The same guard and rules;
    /// there is no `minorRadius < majorRadius` check anywhere in the API
    /// layer.
    pub fn create_torus_input(
        &self,
        origin: Option<Point3>,
        x_direction: Option<Vector3>,
        y_direction: Option<Vector3>,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<TorusInput, TsplineError> {
        if !creator_allowed(self.owner, self.direct_modeling) {
            return Err(refused_creation());
        }
        TorusInput::new(origin, x_direction, y_direction, major_radius, minor_radius)
    }

    // ------------------------------------------------------------------
    // §5.1 the creation methods (guarded).
    // ------------------------------------------------------------------

    /// `addByShapeInput` (§5.1): builds the primitive of the input and adds
    /// it to the collection.
    ///
    /// Order (§5.1/§5.3): the owner guard first; then a null input is code 3
    /// (a foreign implementation cannot exist in this model); then the
    /// per-shape validation of §5.3 (code 3, nothing created); then the
    /// direction check, which runs **last** of the input checks when the
    /// placement plane is built; then the kernel limits of §5.3 (a refused
    /// input fails with the "create failed" status, code 3). The cage is
    /// built in the placement frame's local coordinates — X is xDirection, Y
    /// is yDirection and Z is X × Y (right-handed), both directions
    /// normalised — and mapped into the frame. The kernel surface geometry
    /// itself is not modeled: the body carries a neutral surface.
    pub fn add_by_shape_input(
        &mut self,
        input: Option<&ShapeInput>,
    ) -> Result<&TsplineBody, TsplineError> {
        if !creator_allowed(self.owner, self.direct_modeling) {
            return Err(refused_creation());
        }
        let Some(input) = input else {
            return Err(TsplineError::validation_message("a null shape input"));
        };
        validate_shape(input)?;
        let (x, y) = checked_directions(input.base())?;
        kernel_limits(input)?;
        let z = x.cross(y);
        let frame = Matrix4::from_coordinate_system(input.base().origin, x, y, z);
        let mut cage = build_cage(input);
        cage.transform(&frame);
        let body = TsplineBody::new(&self.next_body_name(), TsmSurface::new(), cage);
        self.bodies.push(body);
        Ok(self.bodies.last().expect("the body was just pushed"))
    }

    /// `addByTSMFile` (§5.1): reads a TSM file and creates a body. A null
    /// path is code 3; a read or parse failure is null with code 3. The TSM
    /// body records carry no positional data the cage model uses, so the
    /// imported body's cage is empty (UNCERTAIN-13).
    pub fn add_by_tsm_file(
        &mut self,
        tsm_filename: Option<&str>,
    ) -> Result<&TsplineBody, TsplineError> {
        if !creator_allowed(self.owner, self.direct_modeling) {
            return Err(refused_creation());
        }
        let Some(path) = tsm_filename else {
            return Err(TsplineError::validation("tsmFilename"));
        };
        let text = fs::read_to_string(path).map_err(|_| {
            TsplineError::validation_message(format!("cannot read the TSM file `{path}`"))
        })?;
        self.import_tsm(&text)
    }

    /// `addByTSMDescription` (§5.1): creates a body from in-memory TSM text.
    /// A null text is code 3; a parse failure is code 3 — the reader refuses
    /// anything whose first seven bytes are not the version tag (kernel
    /// outcome 6). The creation happens inside one document transaction in
    /// the original (one undo step); here it is a single collection push.
    pub fn add_by_tsm_description(
        &mut self,
        tsm_description: Option<&str>,
    ) -> Result<&TsplineBody, TsplineError> {
        if !creator_allowed(self.owner, self.direct_modeling) {
            return Err(refused_creation());
        }
        let Some(text) = tsm_description else {
            return Err(TsplineError::validation("tsmDescription"));
        };
        self.import_tsm(text)
    }

    /// The import body shared by `addByTSMFile` and `addByTSMDescription`:
    /// parse, then create the body with the parsed surface and an empty cage.
    fn import_tsm(&mut self, text: &str) -> Result<&TsplineBody, TsplineError> {
        let surface = read_tsm(text).map_err(|error| {
            TsplineError::validation_message(format!("TSM parse failed: {}", error.message()))
        })?;
        let body = TsplineBody::new(&self.next_body_name(), surface, Cage::new());
        self.bodies.push(body);
        Ok(self.bodies.last().expect("the body was just pushed"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::GenericErrorCode;
    use crate::tsm::write_tsm;

    fn frame() -> (Option<Point3>, Option<Vector3>, Option<Vector3>) {
        (Some(Point3::ORIGIN), Some(Vector3::X), Some(Vector3::Y))
    }

    fn box_input() -> BoxInput {
        let (origin, x, y) = frame();
        BoxInput::new(origin, x, y, 2.0, 3.0, 4.0).expect("valid")
    }

    fn bodies() -> TsplineBodies {
        TsplineBodies::new(BodiesOwner::FormFeature, false)
    }

    // -- §5.1/§5.3 input construction ------------------------------------

    #[test]
    fn input_new_refuses_null_frame_and_non_positive_sizes() {
        let (_, x, y) = frame();
        let error = BoxInput::new(None, x, y, 1.0, 1.0, 1.0).unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        let error = BoxInput::new(Some(Point3::ORIGIN), None, y, 1.0, 1.0, 1.0).unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        let error = BoxInput::new(Some(Point3::ORIGIN), x, None, 1.0, 1.0, 1.0).unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        // Any size ≤ 0 is code 3; the "0 < value" form refuses NaN too.
        for size in [0.0, -1.0, f64::NAN] {
            let error = BoxInput::new(Some(Point3::ORIGIN), x, y, size, 1.0, 1.0).unwrap_err();
            assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        }
        // Positive infinity passes the API-layer check (§5.1 non-finite).
        let input = BoxInput::new(Some(Point3::ORIGIN), x, y, f64::INFINITY, 1.0, 1.0)
            .expect("infinity passes the API layer");
        assert_eq!(input.x_size, f64::INFINITY);
    }

    #[test]
    fn input_defaults_and_setters() {
        let mut input = box_input();
        assert_eq!(
            (input.x_face_count, input.y_face_count, input.z_face_count),
            (2, 2, 2)
        );
        assert!(!input.base.is_x_symmetric);
        assert!(!input.base.is_y_symmetric);
        assert!(!input.base.is_z_symmetric);
        // Sizes: ≤ 0 refused, positive stored.
        assert!(!input.set_x_size(0.0));
        assert!(!input.set_x_size(-1.0));
        assert!(input.set_x_size(5.0));
        assert_eq!(input.x_size, 5.0);
        // Counts: below the minimum (1) refused.
        assert!(!input.set_y_face_count(0));
        assert!(input.set_y_face_count(3));
        assert_eq!(input.y_face_count, 3);
        // Directions: only null refused.
        assert!(!input.base.set_x_direction(None));
        assert!(input.base.set_x_direction(Some(Vector3::X * 2.0)));
    }

    #[test]
    fn cylinder_defaults_and_minimums() {
        let (origin, x, y) = frame();
        let mut input = CylinderInput::new(origin, x, y, 8.0, 4.0).expect("valid");
        assert_eq!((input.radial_face_count, input.length_face_count), (8, 4));
        assert!(!input.is_circular_symmetry);
        assert_eq!(input.symmetric_face_count, 2);
        assert!(!input.set_radial_face_count(2)); // minimum 3
        assert!(input.set_radial_face_count(3));
        assert!(!input.set_length_face_count(0)); // minimum 1
        assert!(input.set_length_face_count(1));
        assert!(!input.set_symmetric_face_count(0));
        assert!(input.set_symmetric_face_count(1));
        assert!(!input.set_radius(0.0));
        assert!(!input.set_height(-1.0));
    }

    #[test]
    fn sphere_and_torus_defaults_and_minimums() {
        let (origin, x, y) = frame();
        let mut sphere = SphereInput::new(origin, x, y, 5.0).expect("valid");
        assert_eq!(
            (sphere.longitude_face_count, sphere.latitude_face_count),
            (8, 8)
        );
        assert!(!sphere.set_longitude_face_count(2)); // minimum 3
        assert!(!sphere.set_latitude_face_count(1)); // minimum 2
        assert!(sphere.set_latitude_face_count(2));
        let mut torus = TorusInput::new(origin, x, y, 8.0, 2.0).expect("valid");
        assert_eq!((torus.major_face_count, torus.minor_face_count), (8, 4));
        // No minor < major check anywhere in the API layer (§5.1).
        let crossed = TorusInput::new(origin, x, y, 2.0, 8.0).expect("valid");
        assert!(crossed.minor_radius > crossed.major_radius);
        assert!(!torus.set_major_face_count(2)); // minimum 3
        assert!(!torus.set_minor_face_count(2)); // minimum 3
        assert!(torus.set_minor_face_count(3));
    }

    #[test]
    fn quadball_defaults() {
        let (origin, x, y) = frame();
        let mut input = QuadballInput::new(origin, x, y, 1.0).expect("valid");
        assert_eq!(input.face_count, 2);
        assert!(!input.set_face_count(0));
        assert!(input.set_face_count(1));
    }

    // -- §5.1 the owner guard --------------------------------------------

    #[test]
    fn component_guard_in_parametric_design() {
        let mut collection = TsplineBodies::new(BodiesOwner::Component, false);
        let (origin, x, y) = frame();
        // Every creating method fails with code 3 (the guard runs before any
        // input check).
        assert!(
            collection
                .create_box_input(origin, x, y, 1.0, 1.0, 1.0)
                .is_err()
        );
        assert!(
            collection
                .create_plane_input(origin, x, y, 1.0, 1.0)
                .is_err()
        );
        assert!(
            collection
                .create_cylinder_input(origin, x, y, 1.0, 1.0)
                .is_err()
        );
        assert!(collection.create_sphere_input(origin, x, y, 1.0).is_err());
        assert!(collection.create_quadball_input(origin, x, y, 1.0).is_err());
        assert!(
            collection
                .create_torus_input(origin, x, y, 1.0, 1.0)
                .is_err()
        );
        assert!(collection.add_by_shape_input(None).is_err());
        assert!(collection.add_by_tsm_file(None).is_err());
        assert!(collection.add_by_tsm_description(None).is_err());
        // item/count/itemByName are not guarded.
        assert_eq!(collection.count(), 0);
        assert!(collection.item(0).is_err());
        assert!(collection.item_by_name("T-Spline1").is_none());
    }

    #[test]
    fn component_guard_in_direct_modeling() {
        let mut collection = TsplineBodies::new(BodiesOwner::Component, true);
        let (origin, x, y) = frame();
        let input = collection
            .create_box_input(origin, x, y, 1.0, 1.0, 1.0)
            .expect("direct modeling allows creation");
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Box(input)))
            .expect("created");
        assert_eq!(body.name(), "T-Spline1");
        assert_eq!(collection.count(), 1);
    }

    // -- §5.1 addByShapeInput: cage topology -----------------------------

    #[test]
    fn box_cage_is_the_boundary_grid() {
        let mut collection = bodies();
        let input = box_input(); // 2, 2, 2 counts, sizes 2/3/4
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Box(input)))
            .expect("created");
        let cage = body.cage();
        // Boundary grid of the 3×3×3 lattice: 27 − 1 interior vertex.
        assert_eq!(cage.vertices().len(), 26);
        // 48 boundary lattice edges, 24 faces = 2·(2·2 + 2·4 + 2·4)... = 2·(4+8+8)? no:
        // 2·(xy + yz + xz) with the face counts = 2·(4 + 4 + 4) = 24.
        assert_eq!(cage.faces().len(), 24);
        assert_eq!(cage.edges().len(), 48);
        // Euler characteristic of a sphere.
        assert_eq!(
            cage.vertices().len() as i64 - cage.edges().len() as i64 + cage.faces().len() as i64,
            2
        );
        // Every face is a quad; the sizes set the extents (identity frame).
        assert!(cage.faces().iter().all(|f| f.vertices().len() == 4));
        let positions: Vec<Point3> = cage.vertices().iter().map(|v| v.position()).collect();
        let max_x = positions.iter().fold(0.0f64, |m, p| m.max(p.x));
        let max_y = positions.iter().fold(0.0f64, |m, p| m.max(p.y));
        let max_z = positions.iter().fold(0.0f64, |m, p| m.max(p.z));
        assert_eq!((max_x, max_y, max_z), (2.0, 3.0, 4.0));
    }

    #[test]
    fn plane_cage_is_an_open_grid() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let input = PlaneInput::new(origin, x, y, 4.0, 6.0).expect("valid");
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Plane(input)))
            .expect("created");
        let cage = body.cage();
        // (2+1)×(2+1) vertices, 2·2 faces.
        assert_eq!(cage.vertices().len(), 9);
        assert_eq!(cage.faces().len(), 4);
        // Euler characteristic of a disk.
        assert_eq!(
            cage.vertices().len() as i64 - cage.edges().len() as i64 + cage.faces().len() as i64,
            1
        );
        assert!(cage.vertices().iter().all(|v| v.position().z == 0.0));
    }

    #[test]
    fn cylinder_cage_is_an_open_tube() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let mut input = CylinderInput::new(origin, x, y, 5.0, 10.0).expect("valid");
        input.radial_face_count = 4;
        input.length_face_count = 2;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(input)))
            .expect("created");
        let cage = body.cage();
        // radial·(length+1) vertices, radial·length faces, no caps.
        assert_eq!(cage.vertices().len(), 12);
        assert_eq!(cage.faces().len(), 8);
        // Euler characteristic of a tube.
        assert_eq!(
            cage.vertices().len() as i64 - cage.edges().len() as i64 + cage.faces().len() as i64,
            0
        );
        // The base ring is at z = 0, the top at z = height; every vertex is
        // on the cylinder surface.
        let positions: Vec<Point3> = cage.vertices().iter().map(|v| v.position()).collect();
        assert!(positions.iter().any(|p| p.z == 0.0));
        assert!(positions.iter().any(|p| (p.z - 10.0).abs() < 1e-12));
        assert!(
            positions
                .iter()
                .all(|p| (p.x * p.x + p.y * p.y - 25.0).abs() < 1e-12)
        );
    }

    #[test]
    fn sphere_cage_has_poles_and_triangle_bands() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let mut input = SphereInput::new(origin, x, y, 7.0).expect("valid");
        input.longitude_face_count = 4;
        input.latitude_face_count = 4;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Sphere(input)))
            .expect("created");
        let cage = body.cage();
        // 2 poles + (lat−1)·lon ring vertices; lat·lon faces.
        assert_eq!(cage.vertices().len(), 14);
        assert_eq!(cage.faces().len(), 16);
        // Euler characteristic of a sphere.
        assert_eq!(
            cage.vertices().len() as i64 - cage.edges().len() as i64 + cage.faces().len() as i64,
            2
        );
        // The poles are on the Z axis at ±radius; the triangle bands meet
        // there.
        let poles: Vec<&crate::cage::CageVertex> = cage
            .vertices()
            .iter()
            .filter(|v| {
                let p = v.position();
                p.x == 0.0 && p.y == 0.0 && (p.z.abs() - 7.0).abs() < 1e-12
            })
            .collect();
        assert_eq!(poles.len(), 2);
        let triangles = cage
            .faces()
            .iter()
            .filter(|f| f.vertices().len() == 3)
            .count();
        assert_eq!(triangles, 8); // 2·lon
    }

    #[test]
    fn torus_cage_is_a_wrapped_grid() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let mut input = TorusInput::new(origin, x, y, 8.0, 2.0).expect("valid");
        input.major_face_count = 4;
        input.minor_face_count = 3;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Torus(input)))
            .expect("created");
        let cage = body.cage();
        // major·minor vertices and faces; wrapped in both directions.
        assert_eq!(cage.vertices().len(), 12);
        assert_eq!(cage.faces().len(), 12);
        // Euler characteristic of genus 1.
        assert_eq!(
            cage.vertices().len() as i64 - cage.edges().len() as i64 + cage.faces().len() as i64,
            0
        );
        // minorRadius ≥ majorRadius is not refused (§5.1): the cage builds.
        let mut crossed = TorusInput::new(origin, x, y, 2.0, 8.0).expect("valid");
        crossed.major_face_count = 4;
        crossed.minor_face_count = 3;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Torus(crossed)))
            .expect("self-intersecting cage builds");
        assert_eq!(body.cage().faces().len(), 12);
    }

    #[test]
    fn quadball_cage_corners_lie_on_the_sphere() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let input = QuadballInput::new(origin, x, y, 3.0).expect("valid");
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Quadball(input)))
            .expect("created");
        let cage = body.cage();
        // faceCount 2 → the boundary grid of the 2×2×2 lattice: the same
        // topology as the box cage (26 vertices, 48 edges) and the §5.3
        // budget 6·2² = 24 faces.
        assert_eq!(cage.vertices().len(), 26);
        assert_eq!(cage.faces().len(), 24);
        assert_eq!(cage.edges().len(), 48);
        // The cage cube's half-edge is radius/√3: the eight cage corners
        // (all three coordinates on the boundary) lie on the sphere of the
        // input radius.
        let half = 3.0 / 3.0f64.sqrt();
        let corners: Vec<Point3> = cage
            .vertices()
            .iter()
            .map(|v| v.position())
            .filter(|p| {
                (p.x.abs() - half).abs() < 1e-12
                    && (p.y.abs() - half).abs() < 1e-12
                    && (p.z.abs() - half).abs() < 1e-12
            })
            .collect();
        assert_eq!(corners.len(), 8);
        for p in corners {
            let distance = (p.x * p.x + p.y * p.y + p.z * p.z).sqrt();
            assert!((distance - 3.0).abs() < 1e-12);
        }
    }

    // -- §5.1 direction checks (last) ------------------------------------

    #[test]
    fn direction_checks_run_at_build_time() {
        let mut collection = bodies();
        let (origin, _, _) = frame();
        // Zero-length X is refused before Y (X before Y).
        let mut input = BoxInput::new(origin, Some(Vector3::ZERO), Some(Vector3::Y), 1.0, 1.0, 1.0)
            .expect("setters do not check length");
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Box(input.clone())))
            .unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        assert!(error.message().contains("xDirection"));
        // Zero-length Y next.
        input.base.x_direction = Vector3::X;
        input.base.y_direction = Vector3::ZERO;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Box(input.clone())))
            .unwrap_err();
        assert!(error.message().contains("yDirection"));
        // Then perpendicularity.
        input.base.y_direction = Vector3::X; // parallel, not perpendicular
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Box(input)))
            .unwrap_err();
        assert!(error.message().contains("perpendicular"));
        // Nothing was created by any failure.
        assert_eq!(collection.count(), 0);
    }

    #[test]
    fn direction_lengths_do_not_matter() {
        let mut short = bodies();
        let mut long = bodies();
        let (origin, _, _) = frame();
        let a = BoxInput::new(origin, Some(Vector3::X), Some(Vector3::Y), 2.0, 2.0, 2.0)
            .expect("valid");
        let b = BoxInput::new(
            origin,
            Some(Vector3::X * 7.5),
            Some(Vector3::Y * 0.01),
            2.0,
            2.0,
            2.0,
        )
        .expect("valid");
        let body_a = short
            .add_by_shape_input(Some(&ShapeInput::Box(a)))
            .expect("created");
        let body_b = long
            .add_by_shape_input(Some(&ShapeInput::Box(b)))
            .expect("created");
        // Both directions are normalised at build time: identical cages.
        let pa: Vec<Point3> = body_a
            .cage()
            .vertices()
            .iter()
            .map(|v| v.position())
            .collect();
        let pb: Vec<Point3> = body_b
            .cage()
            .vertices()
            .iter()
            .map(|v| v.position())
            .collect();
        assert_eq!(pa, pb);
    }

    // -- §5.3 validation order --------------------------------------------

    #[test]
    fn plane_checks_budget_before_symmetry() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let mut input = PlaneInput::new(origin, x, y, 1.0, 1.0).expect("valid");
        input.x_face_count = 1;
        input.base.is_x_symmetric = true;
        // Budget 1·1 ≤ 100,000 passes; the symmetry rule fails first of the
        // two plane stages that can fail here.
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Plane(input)))
            .unwrap_err();
        assert!(error.message().contains("xFaceCount"));
    }

    #[test]
    fn revolved_shapes_check_symmetry_before_budget() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let mut input = CylinderInput::new(origin, x, y, 5.0, 5.0).expect("valid");
        input.radial_face_count = 3; // X symmetry needs ≥ 4
        input.length_face_count = 40_000; // budget 3·40,000 > 100,000
        input.base.is_x_symmetric = true;
        // Symmetry is checked before the budget for the revolved shapes.
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(input)))
            .unwrap_err();
        assert!(error.message().contains("radialFaceCount"));
    }

    #[test]
    fn face_budget_is_100_000() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        // Plane 400×400: budget 160,000 > 100,000 (and both counts ≤ 1,024,
        // so only the API budget can catch it).
        let mut input = PlaneInput::new(origin, x, y, 1.0, 1.0).expect("valid");
        input.x_face_count = 400;
        input.y_face_count = 400;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Plane(input)))
            .unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        assert!(error.message().contains("100,000"));
        // Circular symmetry multiplies the total: cylinder 3×2 with
        // symmetricFaceCount 17,000 → 3·2·17,000 > 100,000.
        let mut cyl = CylinderInput::new(origin, x, y, 5.0, 5.0).expect("valid");
        cyl.radial_face_count = 3;
        cyl.length_face_count = 2;
        cyl.is_circular_symmetry = true;
        cyl.symmetric_face_count = 17_000;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(cyl)))
            .unwrap_err();
        assert!(error.message().contains("100,000"));
    }

    // -- §5.3 kernel limits ------------------------------------------------

    #[test]
    fn kernel_limits_refuse_with_create_failed() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        // Plane 1,025 > 1,024 (outcome 21): the API budget (1,025·2 = 2,050)
        // passes; the kernel refuses.
        let mut plane = PlaneInput::new(origin, x, y, 1.0, 1.0).expect("valid");
        plane.x_face_count = 1025;
        plane.y_face_count = 2;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Plane(plane)))
            .unwrap_err();
        assert_eq!(error.message(), "create failed");
        // Box 129 > 128 (outcome 21): budget 2·3·129² = 99,846 passes.
        let mut b = BoxInput::new(origin, x, y, 1.0, 1.0, 1.0).expect("valid");
        b.x_face_count = 129;
        b.y_face_count = 129;
        b.z_face_count = 129;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Box(b)))
            .unwrap_err();
        assert_eq!(error.message(), "create failed");
        // Cylinder radius in (0, 0.001) passes the API and fails the kernel.
        let cyl = CylinderInput::new(origin, x, y, 0.0005, 5.0).expect("valid");
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(cyl)))
            .unwrap_err();
        assert_eq!(error.message(), "create failed");
        // Radius above 1e8.
        let cyl = CylinderInput::new(origin, x, y, 2e8, 5.0).expect("valid");
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(cyl)))
            .unwrap_err();
        assert_eq!(error.message(), "create failed");
        assert_eq!(collection.count(), 0);
    }

    #[test]
    fn torus_symmetry_api_checks_minor_kernel_checks_major() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        // X and Y together: the API requires minorFaceCount % 4 == 0.
        let mut torus = TorusInput::new(origin, x, y, 8.0, 2.0).expect("valid");
        torus.base.is_x_symmetric = true;
        torus.base.is_y_symmetric = true;
        torus.major_face_count = 8;
        torus.minor_face_count = 3; // not a multiple of 4
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Torus(torus.clone())))
            .unwrap_err();
        assert!(error.message().contains("minorFaceCount"));
        // Both counts multiples of 4 pass the API; the kernel requires
        // majorFaceCount % 4 == 0 — major 6 fails with outcome 6 (§5.3
        // consequences: both must be multiples of 4).
        torus.major_face_count = 6;
        torus.minor_face_count = 4;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Torus(torus)))
            .unwrap_err();
        assert_eq!(error.message(), "create failed");
    }

    #[test]
    fn circular_symmetry_sends_mirror_flags_false() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        // With circular symmetry on, the API skips the mirror rules: radial 3
        // would fail "X or Y symmetry needs radialFaceCount >= 4" with the
        // flag off, but the flag is sent as false.
        let mut cyl = CylinderInput::new(origin, x, y, 5.0, 5.0).expect("valid");
        cyl.radial_face_count = 3;
        cyl.length_face_count = 2;
        cyl.is_circular_symmetry = true;
        cyl.symmetric_face_count = 2;
        cyl.base.is_x_symmetric = true;
        cyl.base.is_y_symmetric = true;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(cyl)))
            .expect("mirror flags ignored under circular symmetry");
        assert_eq!(body.cage().faces().len(), 6); // radial 3 · length 2
        // symmetricFaceCount above 16 fails the kernel cap.
        let mut cyl = CylinderInput::new(origin, x, y, 5.0, 5.0).expect("valid");
        cyl.is_circular_symmetry = true;
        cyl.symmetric_face_count = 17;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(cyl)))
            .unwrap_err();
        assert_eq!(error.message(), "create failed");
        // symmetricFaceCount 0 (mutated past the setter) fails the API
        // re-check under circular symmetry.
        let mut cyl = CylinderInput::new(origin, x, y, 5.0, 5.0).expect("valid");
        cyl.is_circular_symmetry = true;
        cyl.symmetric_face_count = 0;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(cyl)))
            .unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
    }

    // -- §5.1 placement frame ---------------------------------------------

    #[test]
    fn placement_frame_maps_the_local_cage() {
        let mut collection = bodies();
        // Frame X = world +Y, Y = world +X, so Z = X × Y = world −Z.
        let input = BoxInput::new(
            Some(Point3::ORIGIN),
            Some(Vector3::Y),
            Some(Vector3::X),
            2.0,
            1.0,
            1.0,
        )
        .expect("valid");
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Box(input)))
            .expect("created");
        let positions: Vec<Point3> = body
            .cage()
            .vertices()
            .iter()
            .map(|v| v.position())
            .collect();
        // Local X (0..2) maps to world Y; local Y (0..1) to world X; local Z
        // (0..1) to world −Z.
        let min_x = positions.iter().fold(f64::INFINITY, |m, p| m.min(p.x));
        let max_y = positions.iter().fold(f64::NEG_INFINITY, |m, p| m.max(p.y));
        let min_z = positions.iter().fold(f64::INFINITY, |m, p| m.min(p.z));
        assert_eq!((min_x, max_y, min_z), (0.0, 2.0, -1.0));
        // A translated frame: origin moves the whole cage.
        let mut collection = bodies();
        let input = BoxInput::new(
            Some(Point3::new(10.0, 20.0, 30.0)),
            Some(Vector3::X),
            Some(Vector3::Y),
            1.0,
            1.0,
            1.0,
        )
        .expect("valid");
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Box(input)))
            .expect("created");
        let min = body.cage().vertices().iter().map(|v| v.position()).fold(
            Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
            |m, p| Point3::new(m.x.min(p.x), m.y.min(p.y), m.z.min(p.z)),
        );
        assert_eq!(min, Point3::new(10.0, 20.0, 30.0));
    }

    // -- §5.1 collection access and TSM import -----------------------------

    #[test]
    fn collection_access() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let input = collection
            .create_box_input(origin, x, y, 1.0, 1.0, 1.0)
            .expect("valid");
        collection
            .add_by_shape_input(Some(&ShapeInput::Box(input)))
            .expect("created");
        collection
            .add_by_shape_input(Some(&ShapeInput::Box(
                BoxInput::new(
                    Some(Point3::new(5.0, 0.0, 0.0)),
                    Some(Vector3::X),
                    Some(Vector3::Y),
                    1.0,
                    1.0,
                    1.0,
                )
                .expect("valid"),
            )))
            .expect("created");
        assert_eq!(collection.count(), 2);
        assert!(collection.item(0).is_ok());
        assert!(collection.item(2).is_err()); // out of range: code 3
        // itemByName: case-sensitive match.
        assert!(collection.item_by_name("T-Spline1").is_some());
        assert!(collection.item_by_name("T-Spline2").is_some());
        assert!(collection.item_by_name("t-spline1").is_none());
        assert!(collection.item_by_name("T-Spline3").is_none());
        // Names are sequential.
        assert_eq!(collection.item(0).unwrap().name(), "T-Spline1");
        assert_eq!(collection.item(1).unwrap().name(), "T-Spline2");
    }

    #[test]
    fn tsm_import_creates_a_body_with_an_empty_cage() {
        let mut collection = bodies();
        let surface = TsmSurface::new();
        let text = write_tsm(&surface);
        let body = collection
            .add_by_tsm_description(Some(&text))
            .expect("imported");
        assert_eq!(body.name(), "T-Spline1");
        assert!(body.cage().vertices().is_empty());
        // Round trip: the imported body's surface writes back.
        let again = write_tsm(body.tsm_surface().unwrap());
        assert_eq!(again, text);
        // Null text: code 3. A parse failure: code 3.
        assert!(collection.add_by_tsm_description(None).is_err());
        let error = collection
            .add_by_tsm_description(Some("not a TSM file"))
            .unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        // A null file path: code 3; an unreadable path: code 3.
        assert!(collection.add_by_tsm_file(None).is_err());
        assert!(
            collection
                .add_by_tsm_file(Some("/nonexistent/tspline-file.tsm"))
                .is_err()
        );
        assert_eq!(collection.count(), 1);
    }

    #[test]
    fn null_shape_input_is_code_3() {
        let mut collection = bodies();
        let error = collection.add_by_shape_input(None).unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
    }
}
