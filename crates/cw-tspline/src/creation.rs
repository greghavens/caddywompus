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
//! A shape input keeps the values the caller assigned (§5.2); in this crate
//! a direction is a value, so changing the caller's copy after assigning it
//! does not change the input: assign the new value to change it.
//!
//! The primitive cages are numbered and shaped as the kernel builds them, so
//! a fresh primitive's TSM description is the kernel's: the box and the
//! quadball come from the lattice builder (the quadball's lattice moved onto
//! its sphere); the plane, cylinder, sphere and torus come from the converter
//! grid, which puts one vertex at each knot and hangs the extra clamped end
//! control points on the border vertices as extra grips. The cylinder is an
//! open tube; each sphere pole is a ring of coincident vertices; the torus is
//! closed in both directions.
//!
//! **Symmetry.** Circular symmetry revolves `radialFaceCount` segments
//! (longitude for the sphere, major for the torus) of `symmetricFaceCount`
//! columns each, so the shape has their product of columns around the axis;
//! the cage carries the radial symmetry record and the body a circular
//! relation of that many segments about the local Z axis (the mirror flags
//! are ignored). Mirror flags give the body a mirror relation about the
//! shape's centre planes. Revolved grids start on local +X. The relation is
//! kept for editing: moving a vertex moves its partners.

use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

use crate::cage::{Cage, Mirror, Radial};
use crate::design::{BodiesContext, BodiesOwner, Design};
use crate::fbx::{mesh_cages, read_fbx_meshes};
use crate::manager::{Manager, ManagerOwner};
use crate::symmetry::Symmetry;
use crate::tsm::{TsmSurface, VertexDirection, decode_cage, read_tsm, read_tsm_file};
use crate::tss::read_tss_file;
use crate::{TsplineBody, TsplineError};
use cw_math::{Matrix4, Point3, Tolerance, Vector3};

// ---------------------------------------------------------------------------
// §5.2 the shape input base
// ---------------------------------------------------------------------------

/// The properties every shape input carries (§5.2 `TSplineShapeInput`): the
/// placement frame — origin plus the two direction vectors — and the three
/// mirror-symmetry flags. The direction setters reject only null (code 3);
/// zero length and perpendicularity are checked when the body is built
/// (§5.1). The symmetry flags default to false; they set the body's mirror
/// relation (see the module documentation).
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
/// passes this layer; the build refuses it (§5.3 kernel limits).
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
/// product API; here the base properties live in [`ShapeInputBase`], which every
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

/// The status text of a refused primitive (this crate's wording).
pub const KERNEL_REFUSAL_TEXT: &str = "the primitive could not be built within the kernel limits";

/// with code 3 carrying a status text and nothing is created, whichever
/// limit refused the input (a value below its minimum, above its maximum,
/// or a symmetry the shape cannot have).
fn kernel_refusal() -> TsplineError {
    TsplineError::status(KERNEL_REFUSAL_TEXT)
}

/// The plane kernel checks (§5.3): the symmetry/count minimums first,
/// then the 1,024 cap. Sizes are not checked here: an infinite size is
/// built into a cage that is not finite.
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

/// The box kernel checks (§5.3): a zero count or a count above 128. Sizes
/// are not checked here: an infinite size is built into a cage that is not
/// finite.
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
/// `symmetricFaceCount` ≤ 16 (and `symmetricFaceCount` 0 is below the minimum).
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
/// the count minimums, the mirror rules, then the caps.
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

/// The sphere kernel checks (§5.3), in order: the radius bounds, the
/// count minimums, the mirror rules (Z symmetry has no extra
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

/// The quadball kernel checks (§5.3): the radius bounds and the
/// face-count bounds (at least 1, at most 32).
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

/// The torus kernel checks (§5.3), in order: the radius bounds (both
/// radii are checked), the count minimums, the mirror rules (X and
/// Y with **majorFaceCount** not a multiple of 4 is refused — the API
/// checked `minorFaceCount`, §5.3 consequences), then the caps.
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

/// The mirror relation of the flags, about the planes through `centre`
/// (local coordinates).
fn mirror_relation(flags: [bool; 3], centre: Point3) -> Symmetry {
    let normals = [Vector3::X, Vector3::Y, Vector3::Z];
    let planes: Vec<(Point3, Vector3)> = flags
        .iter()
        .zip(normals)
        .filter(|(on, _)| **on)
        .map(|(_, n)| (centre, n))
        .collect();
    Symmetry::mirror(&planes)
}

/// The circular relation of `count` segments about local Z through the
/// origin; none for a single segment.
fn circular_relation(count: usize) -> Symmetry {
    if count > 1 {
        Symmetry::circular(Point3::ORIGIN, Vector3::Z, count as u32)
    } else {
        Symmetry::none()
    }
}

/// The lattice coordinate of index `i` of `n` between `min` and `max`:
/// `min + (i/n)·(max − min)`, and `max` itself for the last index.
fn lattice(min: f64, max: f64, i: usize, n: usize) -> f64 {
    if i == n {
        max
    } else {
        min + (i as f64 / n as f64) * (max - min)
    }
}

/// A box lattice point `(i, j, k)`.
type Lattice = (usize, usize, usize);

/// The two thirds and one third the clamped end rows are blended with.
const TWO_THIRDS: f64 = 0.666_666_666_666_666_6;
const ONE_THIRD: f64 = 0.333_333_333_333_333_3;

/// The control fractions of a clamped direction of `n` spans: `n + 3`
/// values, `0`, `(1/n)/3`, `i/n` for `i` in `1..n`, `((n−1)/n)/3 + 2/3`, `1`.
fn clamped_fractions(n: usize) -> Vec<f64> {
    let nf = n as f64;
    let mut out = vec![0.0, (1.0 / nf) * ONE_THIRD];
    out.extend((1..n).map(|i| i as f64 / nf));
    out.push(((n - 1) as f64 / nf) * ONE_THIRD + TWO_THIRDS);
    out.push(1.0);
    out
}

/// The radial factor of a revolve or a closed profile of `n` spans: the
/// control ring sits outside the circle by `3 / (cos(2π/n) + 2)`.
fn ring_factor(n: usize) -> f64 {
    3.0 / ((std::f64::consts::TAU / n as f64).cos() + 2.0)
}

/// The four lattice directions of the box walk, in link order: +Y, −Y, −X,
/// +X, −Z, +Z.
const BOX_LINK_ORDER: [(i64, i64, i64); 6] = [
    (0, 1, 0),
    (0, -1, 0),
    (-1, 0, 0),
    (1, 0, 0),
    (0, 0, -1),
    (0, 0, 1),
];

/// The box cage (§5.3): the boundary of the (nx+1)×(ny+1)×(nz+1) lattice
/// between `min` and `max`, numbered as the kernel builds it.
///
/// * Vertices: for k (outer) and i (inner), (i,0,k) then (i,ny,k); then for
///   j in 1..ny (outer) and k (inner), (0,j,k) then (nx,j,k); then for j in
///   1..ny (outer) and i in 1..nx (inner), (i,j,0) then (i,j,nz). Each
///   vertex owns one grip with its own number.
/// * Edges, faces and links walk the surface lattice points sorted by
///   (i, j, k): at each point the X, Y and Z edges that start there, the
///   faces whose minimum corner it is (XY on a z side, XZ on a y side, YZ on
///   an x side), and the links leaving it in the order +Y, −Y, −X, +X, −Z,
///   +Z. An edge starts at its lower end.
/// * Every face is counter-clockwise about its outward normal; its loop
///   starts as the kernel's does (see [`box_face_loop`]).
/// * A vertex is oriented by its +Y link, else its +Z link, else its −Z
///   link, running `NORTH`.
pub(crate) fn build_box_cage(n: [usize; 3], min: Point3, max: Point3) -> Cage {
    let [nx, ny, nz] = n;
    debug_assert!(nx >= 1 && ny >= 1 && nz >= 1, "validated before the build");
    let on_surface =
        |i: usize, j: usize, k: usize| i == 0 || i == nx || j == 0 || j == ny || k == 0 || k == nz;
    let position = |i: usize, j: usize, k: usize| {
        Point3::new(
            lattice(min.x, max.x, i, nx),
            lattice(min.y, max.y, j, ny),
            lattice(min.z, max.z, k, nz),
        )
    };
    let mut cage = Cage::new();
    let mut vertex: HashMap<(usize, usize, usize), u32> = HashMap::new();
    let mut add = |cage: &mut Cage, i, j, k| {
        let v = cage.push_vertex(position(i, j, k));
        vertex.insert((i, j, k), v);
    };
    for k in 0..=nz {
        for i in 0..=nx {
            add(&mut cage, i, 0, k);
            add(&mut cage, i, ny, k);
        }
    }
    for j in 1..ny {
        for k in 0..=nz {
            add(&mut cage, 0, j, k);
            add(&mut cage, nx, j, k);
        }
    }
    for j in 1..ny {
        for i in 1..nx {
            add(&mut cage, i, j, 0);
            add(&mut cage, i, j, nz);
        }
    }
    let mut points: Vec<(usize, usize, usize)> = vertex.keys().copied().collect();
    points.sort_unstable();
    let step = |(i, j, k): (usize, usize, usize), (di, dj, dk): (i64, i64, i64)| {
        let (a, b, c) = (i as i64 + di, j as i64 + dj, k as i64 + dk);
        if a < 0 || b < 0 || c < 0 || a > nx as i64 || b > ny as i64 || c > nz as i64 {
            return None;
        }
        let q = (a as usize, b as usize, c as usize);
        // A lattice segment lies on the surface when both ends share a side.
        let shares_side = (q.0 == i && (i == 0 || i == nx))
            || (q.1 == j && (j == 0 || j == ny))
            || (q.2 == k && (k == 0 || k == nz));
        (on_surface(q.0, q.1, q.2) && shares_side).then_some(q)
    };
    // Edges: X, Y, Z at each point, starting at the lower end.
    let mut edge: HashMap<(Lattice, Lattice), u32> = HashMap::new();
    for &p in &points {
        for d in [(1, 0, 0), (0, 1, 0), (0, 0, 1)] {
            if let Some(q) = step(p, d) {
                let e = cage.push_edge(vertex[&p], vertex[&q]);
                edge.insert((p, q), e);
                edge.insert((q, p), e);
            }
        }
    }
    // Faces.
    for &(i, j, k) in &points {
        let mut faces = Vec::new();
        if (k == 0 || k == nz) && i < nx && j < ny {
            faces.push(box_face_loop(2, k == nz, (i, j, k)));
        }
        if (j == 0 || j == ny) && i < nx && k < nz {
            faces.push(box_face_loop(1, j == ny, (i, j, k)));
        }
        if (i == 0 || i == nx) && j < ny && k < nz {
            faces.push(box_face_loop(0, i == nx, (i, j, k)));
        }
        for corners in faces {
            let vertices: Vec<u32> = corners.iter().map(|c| vertex[c]).collect();
            let edges: Vec<u32> = (0..4)
                .map(|s| edge[&(corners[s], corners[(s + 1) % 4])])
                .collect();
            cage.push_face_on(vertices, edges);
        }
    }
    // Links, in walk order; each belongs to the edge it runs along.
    let mut next_link = 0u32;
    let mut leaving: HashMap<(Lattice, (i64, i64, i64)), u32> = HashMap::new();
    let mut links: HashMap<u32, [u32; 2]> = HashMap::new();
    for &p in &points {
        for d in BOX_LINK_ORDER {
            if let Some(q) = step(p, d) {
                let e = edge[&(p, q)];
                let lower = d.0 + d.1 + d.2 > 0;
                let pair = links.entry(e).or_insert([u32::MAX; 2]);
                pair[usize::from(!lower)] = next_link;
                leaving.insert((p, d), next_link);
                next_link += 1;
            }
        }
    }
    for (&e, &pair) in &links {
        cage.set_links(e, pair);
    }
    cage.rebuild_records();
    for (&p, &v) in &vertex {
        let link = [(0, 1, 0), (0, 0, 1), (0, 0, -1)]
            .iter()
            .find_map(|d| leaving.get(&(p, *d)).copied());
        if let Some(link) = link {
            cage.set_orientation(v, Some(link), VertexDirection::North);
        }
    }
    cage
}

/// The loop of the box face whose minimum lattice corner is `p`, on the
/// side normal to `axis` (0 x, 1 y, 2 z) at its minimum (`top` false) or
/// maximum: counter-clockwise about the outward normal, starting where the
/// kernel's face loop starts.
fn box_face_loop(
    axis: usize,
    top: bool,
    (i, j, k): (usize, usize, usize),
) -> [(usize, usize, usize); 4] {
    match (axis, top) {
        (2, false) => [(i + 1, j, k), (i, j, k), (i, j + 1, k), (i + 1, j + 1, k)],
        (2, true) => [(i, j, k), (i + 1, j, k), (i + 1, j + 1, k), (i, j + 1, k)],
        (1, false) => [(i, j, k), (i + 1, j, k), (i + 1, j, k + 1), (i, j, k + 1)],
        (1, true) => [(i, j, k + 1), (i + 1, j, k + 1), (i + 1, j, k), (i, j, k)],
        (0, false) => [(i, j, k), (i, j, k + 1), (i, j + 1, k + 1), (i, j + 1, k)],
        _ => [(i, j, k + 1), (i, j, k), (i, j + 1, k), (i, j + 1, k + 1)],
    }
}

/// A direction of a converter grid: its span count, whether it closes on
/// itself, and the control positions along it.
struct GridAxis {
    spans: usize,
    periodic: bool,
}

impl GridAxis {
    /// The number of distinct vertex columns.
    fn vertices(&self) -> usize {
        if self.periodic {
            self.spans
        } else {
            self.spans + 1
        }
    }

    /// The number of control points along the direction.
    fn controls(&self) -> usize {
        if self.periodic {
            self.spans
        } else {
            self.spans + 3
        }
    }

    /// The control indices vertex `i` owns: its position control first,
    /// then the extra one at a clamped end.
    fn owned(&self, i: usize) -> (usize, Option<usize>) {
        if self.periodic {
            (i, None)
        } else if i == 0 {
            (0, Some(1))
        } else if i == self.spans {
            (self.spans + 2, Some(self.spans + 1))
        } else {
            (i + 1, None)
        }
    }

    /// The edge count along the direction for one row.
    fn edges(&self) -> usize {
        self.spans
    }
}

/// A converter grid cage (plane, cylinder, sphere, torus), numbered as the
/// kernel's converter builds it from a control grid of `u.controls() ×
/// v.controls()` points (`control(column, row)`):
///
/// * one vertex per distinct knot, id `j·NU + i`; a clamped end vertex owns
///   the end control point (its position grip) and the extra end rows, so
///   corner vertices own four grips and border vertices two; grip ids are
///   `row·MU + column`;
/// * u-edges row by row (id `j·Su + i`), then v-edges column by column (id
///   `U + i·Sv + j`); edge `e` has links `2e` (leaving its start) and
///   `2e + 1`;
/// * face `(i, j)` has id `j·Su + i` and the loop (i,j), (i+1,j), (i+1,j+1),
///   (i,j+1), counter-clockwise about +u × +v;
/// * vertices are oriented by the link of their u-edge running `EAST`; on a
///   clamped last row by the second link of the v-edge below, `SOUTH`; on a
///   clamped last column by the second link of the u-edge before, `WEST`;
/// * every edge on a clamped border gets the end condition 0.
fn build_grid_cage(
    u: &GridAxis,
    v: &GridAxis,
    control: &dyn Fn(usize, usize) -> Point3,
    interval: (f64, f64),
) -> Cage {
    let (nu, nv) = (u.vertices(), v.vertices());
    let (mu, mv) = (u.controls(), v.controls());
    let mut cage = Cage::new();
    for row in 0..mv {
        for column in 0..mu {
            cage.push_loose_grip(control(column, row));
        }
    }
    let grip = |column: usize, row: usize| (row * mu + column) as u32;
    // Offsets of the four layout directions in (column, row) steps.
    let directions: [(i64, i64); 4] = [(0, 1), (-1, 0), (0, -1), (1, 0)];
    for j in 0..nv {
        for i in 0..nu {
            let (cu, eu) = u.owned(i);
            let (cv, ev) = v.owned(j);
            let mut rows = [0u32; 4];
            if let Some(e) = ev {
                rows[if e > cv { 0 } else { 2 }] = 1;
            }
            if let Some(e) = eu {
                rows[if e > cu { 3 } else { 1 }] = 1;
            }
            let mut grips = vec![grip(cu, cv)];
            for k in 0..4 {
                for r in 1..=rows[k] as i64 {
                    for s in 0..=rows[(k + 1) % 4] as i64 {
                        let (a, b) = (directions[k], directions[(k + 1) % 4]);
                        let column = cu as i64 + r * a.0 + s * b.0;
                        let row = cv as i64 + r * a.1 + s * b.1;
                        grips.push(grip(column as usize, row as usize));
                    }
                }
            }
            cage.push_vertex_on(grips, rows);
        }
    }
    let vertex = |i: usize, j: usize| (j % nv * nu + i % nu) as u32;
    let (su, sv) = (u.edges(), v.edges());
    let mut u_edge = vec![vec![0u32; su]; nv];
    for (j, row) in u_edge.iter_mut().enumerate() {
        for (i, slot) in row.iter_mut().enumerate() {
            *slot = cage.push_edge(vertex(i, j), vertex(i + 1, j));
            cage.set_knot_interval(*slot, interval.0);
        }
    }
    let mut v_edge = vec![vec![0u32; sv]; nu];
    for (i, column) in v_edge.iter_mut().enumerate() {
        for (j, slot) in column.iter_mut().enumerate() {
            *slot = cage.push_edge(vertex(i, j), vertex(i, j + 1));
            cage.set_knot_interval(*slot, interval.1);
        }
    }
    let edge_count = (nv * su + nu * sv) as u32;
    for e in 0..edge_count {
        cage.set_links(e, [2 * e, 2 * e + 1]);
    }
    for j in 0..sv {
        for i in 0..su {
            let vertices = vec![
                vertex(i, j),
                vertex(i + 1, j),
                vertex(i + 1, j + 1),
                vertex(i, j + 1),
            ];
            let edges = vec![
                u_edge[j][i],
                v_edge[(i + 1) % nu][j],
                u_edge[(j + 1) % nv][i],
                v_edge[i][j],
            ];
            cage.push_face_on(vertices, edges);
        }
    }
    cage.rebuild_records();
    // Orientation.
    for (j, row) in u_edge.iter().enumerate().take(nv.min(sv)) {
        for (i, &e) in row.iter().enumerate().take(nu.min(su)) {
            cage.set_orientation(vertex(i, j), Some(2 * e), VertexDirection::East);
        }
    }
    if !v.periodic {
        for (i, column) in v_edge.iter().enumerate().take(nu) {
            let e = column[sv - 1];
            cage.set_orientation(vertex(i, nv - 1), Some(2 * e + 1), VertexDirection::South);
        }
    }
    if !u.periodic {
        for (j, row) in u_edge.iter().enumerate().take(nv) {
            let e = row[su - 1];
            cage.set_orientation(vertex(nu - 1, j), Some(2 * e + 1), VertexDirection::West);
        }
    }
    // Clamped borders.
    if !v.periodic {
        for j in [0, nv - 1] {
            for &e in &u_edge[j] {
                cage.set_end_condition(e, Some(0.0));
            }
        }
    }
    if !u.periodic {
        for i in [0, nu - 1] {
            for &e in &v_edge[i] {
                cage.set_end_condition(e, Some(0.0));
            }
        }
    }
    cage
}

/// The plane cage (§5.3): the converter grid of an `nx × ny` clamped
/// surface over `[0, xSize] × [0, ySize]`: control fractions from
/// [`clamped_fractions`], one vertex per knot, knot interval `1/n` along
/// each direction.
pub(crate) fn build_plane_cage(input: &PlaneInput) -> Cage {
    let (nx, ny) = (input.x_face_count as usize, input.y_face_count as usize);
    debug_assert!(nx >= 1 && ny >= 1, "validated before the build");
    let fu = clamped_fractions(nx);
    let fv = clamped_fractions(ny);
    let control = |c: usize, r: usize| {
        Point3::new(
            fu[c] * (input.x_size - 0.0) + 0.0,
            fv[r] * (input.y_size - 0.0) + 0.0,
            0.0,
        )
    };
    build_grid_cage(
        &GridAxis {
            spans: nx,
            periodic: false,
        },
        &GridAxis {
            spans: ny,
            periodic: false,
        },
        &control,
        (1.0 / nx as f64, 1.0 / ny as f64),
    )
}

/// The quadball cage (§5.3): the box cage of the centred cube of half-edge
/// `r/√3` with `c` faces per side, each vertex then moved onto the sphere of
/// radius `r`: on each cube face, with corners A, B, C, D on the sphere,
/// the vertex at grid step (s, t) goes to
/// `slerp(slerp(A, B, s/c), slerp(D, C, s/c), t/c)`.
fn build_quadball_cage(input: &QuadballInput) -> Cage {
    let c = input.face_count as usize;
    let a = input.radius / 3.0f64.sqrt();
    let mut cage = build_box_cage([c, c, c], Point3::new(-a, -a, -a), Point3::new(a, a, a));
    let corner = |x: f64, y: f64, z: f64| Vector3::new(x * a, y * a, z * a);
    // Faces in processing order: the side, its corners A, B, C, D, and how
    // the lattice indices give (s, t).
    type Side = (
        fn(usize, usize, usize, usize) -> Option<(usize, usize)>,
        [Vector3; 4],
    );
    let sides: [Side; 6] = [
        (
            |i, j, k, _| (k == 0).then_some((i, j)),
            [
                corner(-1.0, -1.0, -1.0),
                corner(1.0, -1.0, -1.0),
                corner(1.0, 1.0, -1.0),
                corner(-1.0, 1.0, -1.0),
            ],
        ),
        (
            |i, j, k, _| (j == 0).then_some((i, k)),
            [
                corner(-1.0, -1.0, -1.0),
                corner(1.0, -1.0, -1.0),
                corner(1.0, -1.0, 1.0),
                corner(-1.0, -1.0, 1.0),
            ],
        ),
        (
            |i, j, k, c| (i == c).then_some((j, k)),
            [
                corner(1.0, -1.0, -1.0),
                corner(1.0, 1.0, -1.0),
                corner(1.0, 1.0, 1.0),
                corner(1.0, -1.0, 1.0),
            ],
        ),
        (
            |i, j, k, c| (j == c).then_some((c - i, k)),
            [
                corner(1.0, 1.0, -1.0),
                corner(-1.0, 1.0, -1.0),
                corner(-1.0, 1.0, 1.0),
                corner(1.0, 1.0, 1.0),
            ],
        ),
        (
            |i, j, k, c| (i == 0).then_some((c - j, k)),
            [
                corner(-1.0, 1.0, -1.0),
                corner(-1.0, -1.0, -1.0),
                corner(-1.0, -1.0, 1.0),
                corner(-1.0, 1.0, 1.0),
            ],
        ),
        (
            |i, j, k, c| (k == c).then_some((i, j)),
            [
                corner(-1.0, -1.0, 1.0),
                corner(1.0, -1.0, 1.0),
                corner(1.0, 1.0, 1.0),
                corner(-1.0, 1.0, 1.0),
            ],
        ),
    ];
    let index = |x: f64| (((x + a) / (2.0 * a)) * c as f64).round() as usize;
    let moves: Vec<(u32, Point3)> = cage
        .vertices()
        .map(|v| {
            let p = v.position();
            let (i, j, k) = (index(p.x), index(p.y), index(p.z));
            let (s, t, abcd) = sides
                .iter()
                .find_map(|(on, abcd)| on(i, j, k, c).map(|(s, t)| (s, t, abcd)))
                .expect("a lattice vertex lies on a side");
            let (fs, ft) = (s as f64 / c as f64, t as f64 / c as f64);
            let bottom = slerp(abcd[0], abcd[1], fs);
            let top = slerp(abcd[3], abcd[2], fs);
            (v.id().index(), slerp(bottom, top, ft).as_point())
        })
        .collect();
    for (v, p) in moves {
        cage.set_vertex_position(v, p);
    }
    cage
}

/// Spherical interpolation between two vectors of equal length:
/// `(sin((1−f)Ω)·a + sin(fΩ)·b) / sin Ω`, Ω the angle between them.
fn slerp(a: Vector3, b: Vector3, f: f64) -> Vector3 {
    let cos = (a.dot(b) / (a.length() * b.length())).clamp(-1.0, 1.0);
    let omega = cos.acos();
    if omega.abs() < 1e-15 {
        return a;
    }
    (a * ((1.0 - f) * omega).sin() + b * (f * omega).sin()) / omega.sin()
}

/// The number of columns around the axis of a revolved shape: the count
/// times `symmetricFaceCount` under circular symmetry.
fn around(count: u32, circular: bool, symmetric: u32) -> usize {
    if circular {
        count as usize * symmetric as usize
    } else {
        count as usize
    }
}

/// Revolves a profile point `(x, z)` (x the distance from the axis) to
/// column `a` of `n`: the distance is scaled by the ring factor and the
/// point turned counter-clockwise from local +X.
fn revolve(x: f64, z: f64, a: usize, n: usize, factor: f64) -> Point3 {
    let theta = (a as f64 / n as f64) * std::f64::consts::TAU;
    let r = x * factor;
    Point3::new(r * theta.cos(), r * theta.sin(), z)
}

/// The cylinder cage (§5.3): an open tube, the converter grid of a periodic
/// revolve (`radial` columns, counter-clockwise from local +X) by a clamped
/// line of `length` spans from z = 0 to z = height. Control rings sit at
/// radius `r · 3/(cos(2π/radial) + 2)`.
fn build_cylinder_cage(input: &CylinderInput) -> Cage {
    let radial = around(
        input.radial_face_count,
        input.is_circular_symmetry,
        input.symmetric_face_count,
    );
    let length = input.length_face_count as usize;
    debug_assert!(radial >= 3 && length >= 1, "validated before the build");
    let fv = clamped_fractions(length);
    let factor = ring_factor(radial);
    let control =
        |c: usize, r: usize| revolve(input.radius, fv[r] * input.height, c, radial, factor);
    build_grid_cage(
        &GridAxis {
            spans: radial,
            periodic: true,
        },
        &GridAxis {
            spans: length,
            periodic: false,
        },
        &control,
        (1.0 / radial as f64, 1.0 / length as f64),
    )
}

/// The control points of a clamped circular arc of `n` spans from angle
/// `a0` to `a1` and radius `r`, as `(cos, sin)` pairs: the exact ends, the
/// blended rows next to them, and the scaled interior points
/// `P_i = r·f·(cos θ_i, sin θ_i)` with `f = 3/(cos((a1−a0)/n) + 2)`.
fn arc_controls(r: f64, a0: f64, a1: f64, n: usize) -> Vec<(f64, f64)> {
    let f = 3.0 / (((a1 - a0) / n as f64).cos() + 2.0);
    let p = |i: usize| {
        let theta = a0 + (i as f64 / n as f64) * (a1 - a0);
        (r * f * theta.cos(), r * f * theta.sin())
    };
    let mut out = vec![(r * a0.cos(), r * a0.sin())];
    let (p0, p1) = (p(0), p(1));
    out.push((
        p0.0 * TWO_THIRDS + p1.0 * ONE_THIRD,
        p0.1 * TWO_THIRDS + p1.1 * ONE_THIRD,
    ));
    out.extend((1..n).map(p));
    let (pn, pm) = (p(n), p(n - 1));
    out.push((
        pn.0 * TWO_THIRDS + pm.0 * ONE_THIRD,
        pn.1 * TWO_THIRDS + pm.1 * ONE_THIRD,
    ));
    out.push((r * a1.cos(), r * a1.sin()));
    out
}

/// The sphere cage (§5.3): the converter grid of a periodic revolve
/// (`longitude` columns) of a clamped half-circle profile (`latitude`
/// spans) from the −Z pole to the +Z pole. Each pole is a ring of
/// coincident vertices joined by zero-length border edges; there are no
/// triangles.
fn build_sphere_cage(input: &SphereInput) -> Cage {
    let lon = around(
        input.longitude_face_count,
        input.is_circular_symmetry,
        input.symmetric_face_count,
    );
    let lat = input.latitude_face_count as usize;
    debug_assert!(lon >= 3 && lat >= 2, "validated before the build");
    let profile = arc_controls(input.radius, 0.0, std::f64::consts::PI, lat);
    let factor = ring_factor(lon);
    // The profile frame maps (cos θ, sin θ) to (sin θ, 0, −cos θ).
    let control = |c: usize, r: usize| {
        let (px, py) = profile[r];
        revolve(py, -px, c, lon, factor)
    };
    build_grid_cage(
        &GridAxis {
            spans: lon,
            periodic: true,
        },
        &GridAxis {
            spans: lat,
            periodic: false,
        },
        &control,
        (1.0 / lon as f64, 1.0 / lat as f64),
    )
}

/// The torus cage (§5.3): the converter grid of a periodic revolve
/// (`major` columns) of a periodic circle profile (`minor` spans) starting
/// on the outer equator and turning toward +Z. Profile points sit at
/// `(R + f·r·cos φ, f·r·sin φ)` with `f = 3/(cos(2π/minor) + 2)`; a
/// `minorRadius ≥ majorRadius` is not refused (the cage self-intersects).
fn build_torus_cage(input: &TorusInput) -> Cage {
    let major = around(
        input.major_face_count,
        input.is_circular_symmetry,
        input.symmetric_face_count,
    );
    let minor = input.minor_face_count as usize;
    debug_assert!(major >= 3 && minor >= 3, "validated before the build");
    let f = ring_factor(minor);
    let g = ring_factor(major);
    let control = |c: usize, r: usize| {
        let phi = (r as f64 / minor as f64) * std::f64::consts::TAU;
        revolve(
            input.major_radius + f * input.minor_radius * phi.cos(),
            f * input.minor_radius * phi.sin(),
            c,
            major,
            g,
        )
    };
    build_grid_cage(
        &GridAxis {
            spans: major,
            periodic: true,
        },
        &GridAxis {
            spans: minor,
            periodic: true,
        },
        &control,
        (1.0 / major as f64, 1.0 / minor as f64),
    )
}

/// The radial symmetry record of a revolved grid of `columns` columns in
/// `segments` segments: the local frame, sweep 1, and the forward partner
/// of every face, edge and vertex one segment further, except in the last
/// segment.
fn radial_record(
    cage: &Cage,
    columns: usize,
    segments: usize,
    v_spans: usize,
    v_vertices: usize,
) -> Radial {
    let step = columns / segments;
    let mut radial = Radial {
        plane: [0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        segments: segments as i32,
        sweep: 1.0,
        isolate: Vec::new(),
        faces: BTreeMap::new(),
        edges: BTreeMap::new(),
        vertices: BTreeMap::new(),
    };
    for c in 0..columns - step {
        for j in 0..v_vertices {
            radial
                .vertices
                .insert((j * columns + c) as u32, (j * columns + c + step) as u32);
            radial
                .edges
                .insert((j * columns + c) as u32, (j * columns + c + step) as u32);
        }
        for j in 0..v_spans {
            radial
                .faces
                .insert((j * columns + c) as u32, (j * columns + c + step) as u32);
            let u = v_vertices * columns;
            radial.edges.insert(
                (u + c * v_spans + j) as u32,
                (u + (c + step) * v_spans + j) as u32,
            );
        }
    }
    debug_assert!(radial.edges.keys().all(|&e| cage.raw_edge(e).is_some()));
    radial
}

/// The mirror flags that apply to a shape and the centre its mirror planes
/// pass through (local coordinates): none under circular symmetry, and the
/// plane ignores its Z flag.
fn mirror_setup(input: &ShapeInput) -> ([bool; 3], Point3) {
    let base = input.base();
    let flags = [
        base.is_x_symmetric,
        base.is_y_symmetric,
        base.is_z_symmetric,
    ];
    match input {
        ShapeInput::Box(b) => (
            flags,
            Point3::new(b.x_size / 2.0, b.y_size / 2.0, b.z_size / 2.0),
        ),
        ShapeInput::Plane(p) => (
            [flags[0], flags[1], false],
            Point3::new(p.x_size / 2.0, p.y_size / 2.0, 0.0),
        ),
        ShapeInput::Cylinder(c) if c.is_circular_symmetry => ([false; 3], Point3::ORIGIN),
        ShapeInput::Cylinder(c) => (flags, Point3::new(0.0, 0.0, c.height / 2.0)),
        ShapeInput::Sphere(s) if s.is_circular_symmetry => ([false; 3], Point3::ORIGIN),
        ShapeInput::Torus(t) if t.is_circular_symmetry => ([false; 3], Point3::ORIGIN),
        _ => (flags, Point3::ORIGIN),
    }
}

/// The mirror symmetry records of a fresh cage, one per flag in X, Y, Z
/// order (local coordinates), each about the plane through `centre` normal
/// to its axis. Every face, edge and vertex is paired with its exact mirror
/// image (matched by centroid, midpoint and position); elements on the
/// positive side of the plane are flagged, and elements on the plane are
/// their own image. The frame's origin is the midpoint of the first vertex
/// and its image, its first axis is local X made orthogonal to the normal
/// (local Y when X is the normal), and its second axis is the normal crossed
/// with the first. `None` when some element has no image: the kernel then
/// refuses the symmetry. A cage that is not finite gets no records.
fn mirror_records(cage: &Cage, flags: [bool; 3], centre: Point3) -> Option<Vec<Mirror>> {
    if !cage.is_finite() {
        return Some(Vec::new());
    }
    let scale = cage
        .bounding_box()
        .map_or(1.0, |b| (b.max() - b.min()).length().max(1.0));
    let tolerance = 1e-9 * scale;
    let mut records = Vec::new();
    for (axis, normal) in [Vector3::X, Vector3::Y, Vector3::Z].into_iter().enumerate() {
        if !flags[axis] {
            continue;
        }
        let reflect = |p: Point3| p - normal * (2.0 * (p - centre).dot(normal));
        let side = |p: Point3| (p - centre).dot(normal) > tolerance;
        let pair = |points: &[(u32, Point3)]| -> Option<BTreeMap<u32, (u32, bool)>> {
            points
                .iter()
                .map(|&(slot, p)| {
                    let image = reflect(p);
                    points
                        .iter()
                        .find(|(_, q)| q.distance_to(image) <= tolerance)
                        .map(|&(other, _)| (slot, (other, side(p))))
                })
                .collect()
        };
        let vertices: Vec<(u32, Point3)> = cage
            .vertices()
            .map(|v| (v.id().index(), v.position()))
            .collect();
        let faces: Vec<(u32, Point3)> = cage
            .faces()
            .map(|f| (f.id().index(), cage.face_centroid(f.id().index())))
            .collect();
        let edges: Vec<(u32, Point3)> = cage
            .edges()
            .map(|e| (e.id().index(), cage.edge_midpoint(e.id().index())))
            .collect();
        let vertex_map = pair(&vertices)?;
        let face_map = pair(&faces)?;
        let edge_map = pair(&edges)?;
        let first = vertices.first().map_or(centre, |&(_, p)| p);
        let origin = first.midpoint(reflect(first));
        let mut a = Vector3::X - normal * Vector3::X.dot(normal);
        if a.length() <= 1e-12 {
            a = Vector3::Y - normal * Vector3::Y.dot(normal);
        }
        let a = a / a.length();
        let b = normal.cross(a);
        records.push(Mirror {
            plane: [
                origin.x, origin.y, origin.z, 1.0, a.x, a.y, a.z, 0.0, b.x, b.y, b.z, 0.0,
            ],
            isolate: Vec::new(),
            faces: face_map,
            edges: edge_map,
            vertices: vertex_map,
        });
    }
    Some(records)
}

/// Builds the cage of a primitive and its symmetry relation in the **local
/// coordinates** of the placement frame; the caller maps both into the
/// frame.
fn build_cage(input: &ShapeInput) -> (Cage, Symmetry) {
    let flags = |base: &ShapeInputBase| {
        [
            base.is_x_symmetric,
            base.is_y_symmetric,
            base.is_z_symmetric,
        ]
    };
    match input {
        ShapeInput::Box(input) => {
            let size = Point3::new(input.x_size, input.y_size, input.z_size);
            let cage = build_box_cage(
                [
                    input.x_face_count as usize,
                    input.y_face_count as usize,
                    input.z_face_count as usize,
                ],
                Point3::ORIGIN,
                size,
            );
            let centre = Point3::new(size.x / 2.0, size.y / 2.0, size.z / 2.0);
            (cage, mirror_relation(flags(&input.base), centre))
        }
        ShapeInput::Plane(input) => {
            let centre = Point3::new(input.x_size / 2.0, input.y_size / 2.0, 0.0);
            // The Z flag is ignored for the plane (§5.3).
            let [x, y, _] = flags(&input.base);
            (
                build_plane_cage(input),
                mirror_relation([x, y, false], centre),
            )
        }
        ShapeInput::Cylinder(input) => {
            let mut cage = build_cylinder_cage(input);
            let symmetry = if input.is_circular_symmetry {
                let columns = cage.vertex_count() / (input.length_face_count as usize + 1);
                let segments = input.radial_face_count as usize;
                let length = input.length_face_count as usize;
                cage.set_radial(Some(radial_record(
                    &cage,
                    columns,
                    segments,
                    length,
                    length + 1,
                )));
                circular_relation(segments)
            } else {
                mirror_relation(
                    flags(&input.base),
                    Point3::new(0.0, 0.0, input.height / 2.0),
                )
            };
            (cage, symmetry)
        }
        ShapeInput::Sphere(input) => {
            let mut cage = build_sphere_cage(input);
            let symmetry = if input.is_circular_symmetry {
                let lat = input.latitude_face_count as usize;
                let columns = cage.vertex_count() / (lat + 1);
                let segments = input.longitude_face_count as usize;
                cage.set_radial(Some(radial_record(&cage, columns, segments, lat, lat + 1)));
                circular_relation(segments)
            } else {
                mirror_relation(flags(&input.base), Point3::ORIGIN)
            };
            (cage, symmetry)
        }
        ShapeInput::Quadball(input) => (
            build_quadball_cage(input),
            mirror_relation(flags(&input.base), Point3::ORIGIN),
        ),
        ShapeInput::Torus(input) => {
            let mut cage = build_torus_cage(input);
            let symmetry = if input.is_circular_symmetry {
                let minor = input.minor_face_count as usize;
                let columns = cage.vertex_count() / minor;
                let segments = input.major_face_count as usize;
                cage.set_radial(Some(radial_record(&cage, columns, segments, minor, minor)));
                circular_relation(segments)
            } else {
                mirror_relation(flags(&input.base), Point3::ORIGIN)
            };
            (cage, symmetry)
        }
    }
}
// ---------------------------------------------------------------------------
// §5.1 the TSplineBodies collection
// ---------------------------------------------------------------------------

/// Whether a creating method is allowed for the owner (§5.1): the guard runs
/// **before** any input check, mirroring the manager's mutator gate.
fn creator_allowed(owner: BodiesOwner, direct_modeling: bool) -> bool {
    match owner {
        BodiesOwner::FormFeature(_) => true,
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
/// the TSM import entry points, over the bodies it owns. Every body it
/// creates shares the collection's context (design, owner, light bulbs).
#[derive(Debug)]
pub struct TsplineBodies {
    context: Arc<BodiesContext>,
    bodies: Vec<TsplineBody>,
}

impl TsplineBodies {
    /// A collection of the design with the given owner.
    pub fn new(design: Arc<Design>, owner: BodiesOwner) -> Self {
        Self {
            context: BodiesContext::new(design, owner),
            bodies: Vec::new(),
        }
    }

    /// The owner the collection came from (§5.1).
    #[must_use]
    pub fn owner(&self) -> BodiesOwner {
        self.context.owner()
    }

    /// The design the collection belongs to.
    #[must_use]
    pub fn design(&self) -> &Arc<Design> {
        self.context.design()
    }

    /// The context the collection shares with its bodies (the Bodies-folder
    /// and parent light bulbs live here).
    #[must_use]
    pub fn context(&self) -> &Arc<BodiesContext> {
        &self.context
    }

    fn allowed(&self) -> bool {
        creator_allowed(
            self.context.owner(),
            self.context.design().is_direct_modeling(),
        )
    }

    /// The default browser name of the next created body: `Body{n}`, with
    /// `n` from the owning component's body-creation counter (it only goes
    /// up, so a deleted body's number is not reused). A default name another
    /// body already carries is made unique when the body is created.
    fn next_body_name(&self) -> String {
        self.context.next_default_body_name()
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

    /// The mutable bodies in creation order.
    pub fn bodies_mut(&mut self) -> &mut [TsplineBody] {
        &mut self.bodies
    }

    /// Adds a blank body (no cage entities) with the next default name, as
    /// a points-only `addFace` does, and returns its index.
    pub(crate) fn add_blank_body(&mut self) -> usize {
        let body = TsplineBody::new(
            self.context.clone(),
            &self.next_body_name(),
            TsmSurface::primitive(),
            Cage::new(),
            Symmetry::none(),
        );
        self.bodies.push(body);
        self.bodies.len() - 1
    }

    /// Removes the body at an index from the collection (a body a merge
    /// absorbed); later bodies move down.
    pub(crate) fn remove_body(&mut self, index: usize) -> TsplineBody {
        self.bodies.remove(index)
    }

    /// The manager of the collection's owner (§6.1) over its bodies.
    pub fn manager(&mut self) -> Manager<'_> {
        let owner = match self.context.owner() {
            BodiesOwner::Component => ManagerOwner::Component,
            BodiesOwner::FormFeature(_) => ManagerOwner::FormFeature,
        };
        let direct = self.context.design().is_direct_modeling();
        Manager::over_collection(owner, direct, self)
    }

    /// Detach the last created body, retaining its identity and undo history.
    pub fn pop_body(&mut self) -> Option<TsplineBody> {
        self.bodies.pop()
    }

    /// Restore a detached body to its original collection.
    ///
    /// # Errors
    /// A body from another collection would have a different owner.
    pub fn restore_body(&mut self, body: TsplineBody) -> Result<(), TsplineError> {
        if !Arc::ptr_eq(body.context(), &self.context) {
            return Err(TsplineError::validation("body"));
        }
        self.bodies.push(body);
        Ok(())
    }

    /// Discard the abandoned branch of a multi-body edit.
    pub fn discard_redo(&mut self) {
        for body in &mut self.bodies {
            body.discard_redo();
        }
    }

    /// Undoes the latest undoable change made to the collection's bodies (one
    /// manager call or one body edit is one step); false when there is none.
    pub fn undo(&mut self) -> bool {
        let Some(latest) = self
            .bodies
            .iter()
            .filter_map(TsplineBody::last_transaction)
            .max()
        else {
            return false;
        };
        for body in &mut self.bodies {
            if body.last_transaction() == Some(latest) {
                body.undo();
            }
        }
        true
    }

    /// Redoes the latest undone step; false when there is none.
    pub fn redo(&mut self) -> bool {
        let Some(latest) = self
            .bodies
            .iter()
            .filter_map(TsplineBody::last_undone_transaction)
            .min()
        else {
            return false;
        };
        for body in &mut self.bodies {
            if body.last_undone_transaction() == Some(latest) {
                body.redo();
            }
        }
        true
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
        if !self.allowed() {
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
        if !self.allowed() {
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
        if !self.allowed() {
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
        if !self.allowed() {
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
        if !self.allowed() {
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
        if !self.allowed() {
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
    /// Order (§5.1/§5.3): the owner guard first; then a null input is code 3;
    /// then the per-shape validation of §5.3 (code 3, nothing created); then
    /// the direction check, which runs **last** of the input checks when the
    /// placement plane is built; then the kernel limits of §5.3 (a refused
    /// input fails with code 3 and a status text). The cage and its symmetry
    /// relation are built in the placement frame's local coordinates — X is
    /// xDirection, Y is yDirection and Z is X × Y (right-handed), both
    /// directions normalised — and mapped into the frame. Nothing checks
    /// that the result is finite: an infinite box or plane size gives a cage
    /// with infinite and NaN positions (an index 0 grid point is 0 · ∞), and
    /// the body is created all the same.
    pub fn add_by_shape_input(
        &mut self,
        input: Option<&ShapeInput>,
    ) -> Result<&TsplineBody, TsplineError> {
        if !self.allowed() {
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
        let (mut cage, symmetry) = build_cage(input);
        let (flags, centre) = mirror_setup(input);
        let mirrors = mirror_records(&cage, flags, centre).ok_or_else(kernel_refusal)?;
        cage.set_mirrors(mirrors);
        cage.transform_all(&frame);
        let symmetry = symmetry.conjugated(&frame);
        let body = TsplineBody::new(
            self.context.clone(),
            &self.next_body_name(),
            TsmSurface::primitive(),
            cage,
            symmetry,
        );
        self.bodies.push(body);
        Ok(self.bodies.last().expect("the body was just pushed"))
    }

    /// `addByTSMFile` (§5.1): imports a file chosen by its extension,
    /// case-insensitively, and returns the last body it created; every body
    /// it creates stays in the collection.
    ///
    /// * `.tsm`: one TSM text, read with the bounds of [`read_tsm_file`];
    /// * `.tss`: a TSS container, one body per surface that loads;
    /// * `.fbx`: one body per connected piece of every polygon mesh that
    ///   converts (see [`crate::fbx`]).
    ///
    /// A null path, any other extension, a file that cannot be read and an
    /// import that creates no body are code 3.
    pub fn add_by_tsm_file(
        &mut self,
        tsm_filename: Option<&str>,
    ) -> Result<&TsplineBody, TsplineError> {
        if !self.allowed() {
            return Err(refused_creation());
        }
        let Some(path) = tsm_filename else {
            return Err(TsplineError::validation("tsmFilename"));
        };
        let extension = std::path::Path::new(path)
            .extension()
            .and_then(|e| e.to_str())
            .map(str::to_ascii_lowercase);
        let failed = |message: &str| {
            TsplineError::validation_message(format!(
                "the file could not be converted to a T-Spline: {message}"
            ))
        };
        match extension.as_deref() {
            Some("tsm") => {
                let surface = read_tsm_file(path).map_err(|e| failed(e.message()))?;
                self.import_surface(&surface)
            }
            Some("tss") => {
                let surfaces = read_tss_file(path).map_err(|e| failed(e.message()))?;
                let before = self.bodies.len();
                for surface in &surfaces {
                    // A surface whose tables do not describe a cage is skipped.
                    let _ = self.import_surface(surface);
                }
                if self.bodies.len() == before {
                    return Err(failed("no surface of the container is a valid cage"));
                }
                Ok(self.bodies.last().expect("a body was created"))
            }
            Some("fbx") => {
                let bytes = std::fs::read(path).map_err(|e| failed(&e.to_string()))?;
                let meshes = read_fbx_meshes(&bytes).map_err(|e| failed(e.message()))?;
                let before = self.bodies.len();
                for mesh in &meshes {
                    for cage in mesh_cages(mesh) {
                        self.push_imported(TsmSurface::primitive(), cage);
                    }
                }
                if self.bodies.len() == before {
                    return Err(failed("the file holds no mesh that converts"));
                }
                Ok(self.bodies.last().expect("a body was created"))
            }
            _ => Err(TsplineError::validation_message(
                "the file is not a TSM, TSS or FBX file",
            )),
        }
    }

    /// `addByTSMDescription` (§5.1): creates a body from in-memory TSM text.
    /// A null text is code 3; a parse failure is code 3 — the reader refuses
    /// anything whose first seven bytes are not the version tag.
    pub fn add_by_tsm_description(
        &mut self,
        tsm_description: Option<&str>,
    ) -> Result<&TsplineBody, TsplineError> {
        if !self.allowed() {
            return Err(refused_creation());
        }
        let Some(text) = tsm_description else {
            return Err(TsplineError::validation("tsmDescription"));
        };
        let surface = read_tsm(text).map_err(|error| {
            TsplineError::validation_message(format!("TSM parse failed: {}", error.message()))
        })?;
        self.import_surface(&surface)
    }

    /// The import shared by the TSM entry points: the cage is decoded from
    /// the body tables (a table that does not describe a valid cage is code
    /// 3), the header and trailer are kept for the next write, and the
    /// symmetry records the text carries give the body its symmetry.
    fn import_surface(&mut self, surface: &TsmSurface) -> Result<&TsplineBody, TsplineError> {
        let cage = decode_cage(surface).map_err(|error| {
            TsplineError::validation_message(format!("TSM parse failed: {}", error.message()))
        })?;
        if !cage.is_finite() {
            return Err(TsplineError::validation_message(
                "TSM parse failed: a position is not finite",
            ));
        }
        Ok(self.push_imported(surface.without_tables(), cage))
    }

    /// Adds an imported body over a cage, its symmetry from the cage's
    /// symmetry records.
    fn push_imported(&mut self, surface: TsmSurface, cage: Cage) -> &TsplineBody {
        let symmetry = symmetry_of_records(&cage);
        let body = TsplineBody::new(
            self.context.clone(),
            &self.next_body_name(),
            surface,
            cage,
            symmetry,
        );
        self.bodies.push(body);
        self.bodies.last().expect("the body was just pushed")
    }
}

/// The symmetry relation the symmetry records of a cage describe: circular
/// about the radial record's frame Z axis (X × Y) with its segment count,
/// otherwise mirror about each mirror record's plane (normal first axis ×
/// second axis). A record with a degenerate frame is ignored.
fn symmetry_of_records(cage: &Cage) -> Symmetry {
    let point = |p: &[f64]| Point3::new(p[0], p[1], p[2]);
    let vector = |p: &[f64]| Vector3::new(p[0], p[1], p[2]);
    let normal = |plane: &[f64; 12]| {
        let n = vector(&plane[4..8]).cross(vector(&plane[8..12]));
        let length = n.length();
        (length > 0.0 && length.is_finite()).then(|| n * (1.0 / length))
    };
    if let Some(radial) = cage.radial() {
        return match normal(&radial.plane) {
            Some(axis) if radial.segments > 1 => {
                Symmetry::circular(point(&radial.plane[..4]), axis, radial.segments as u32)
            }
            _ => Symmetry::none(),
        };
    }
    let planes: Vec<(Point3, Vector3)> = cage
        .mirrors()
        .iter()
        .filter_map(|m| Some((point(&m.plane[..4]), normal(&m.plane)?)))
        .collect();
    Symmetry::mirror(&planes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::FormFeatureHandle;
    use crate::error::GenericErrorCode;
    use crate::manager::{EditFormInput, Entity};

    fn frame() -> (Option<Point3>, Option<Vector3>, Option<Vector3>) {
        (Some(Point3::ORIGIN), Some(Vector3::X), Some(Vector3::Y))
    }

    fn box_input() -> BoxInput {
        let (origin, x, y) = frame();
        BoxInput::new(origin, x, y, 2.0, 3.0, 4.0).expect("valid")
    }

    fn bodies() -> TsplineBodies {
        TsplineBodies::new(
            Design::new(false),
            BodiesOwner::FormFeature(FormFeatureHandle::new(1)),
        )
    }

    fn euler(cage: &Cage) -> i64 {
        cage.vertex_count() as i64 - cage.edge_count() as i64 + cage.face_count() as i64
    }

    fn positions(cage: &Cage) -> Vec<Point3> {
        cage.vertices().map(|v| v.position()).collect()
    }

    /// Every edge borders one or two faces and every face is a closed loop.
    fn assert_manifold(cage: &Cage) {
        assert!(cage.edges().all(|e| (1..=2).contains(&e.faces().len())));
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
        // Positive infinity passes the API-layer check (§5.1 non-finite);
        // the build refuses it.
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
        assert!(!input.set_x_size(0.0));
        assert!(!input.set_x_size(-1.0));
        assert!(input.set_x_size(5.0));
        assert_eq!(input.x_size, 5.0);
        assert!(!input.set_y_face_count(0));
        assert!(input.set_y_face_count(3));
        assert_eq!(input.y_face_count, 3);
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
        assert!(!input.set_radial_face_count(2));
        assert!(input.set_radial_face_count(3));
        assert!(!input.set_length_face_count(0));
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
        assert!(!sphere.set_longitude_face_count(2));
        assert!(!sphere.set_latitude_face_count(1));
        assert!(sphere.set_latitude_face_count(2));
        let mut torus = TorusInput::new(origin, x, y, 8.0, 2.0).expect("valid");
        assert_eq!((torus.major_face_count, torus.minor_face_count), (8, 4));
        let crossed = TorusInput::new(origin, x, y, 2.0, 8.0).expect("valid");
        assert!(crossed.minor_radius > crossed.major_radius);
        assert!(!torus.set_major_face_count(2));
        assert!(!torus.set_minor_face_count(2));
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
        let mut collection = TsplineBodies::new(Design::new(false), BodiesOwner::Component);
        let (origin, x, y) = frame();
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
        assert_eq!(collection.count(), 0);
        assert!(collection.item(0).is_err());
        assert!(collection.item_by_name("Body1").is_none());
    }

    #[test]
    fn component_guard_in_direct_modeling() {
        let mut collection = TsplineBodies::new(Design::new(true), BodiesOwner::Component);
        let (origin, x, y) = frame();
        let input = collection
            .create_box_input(origin, x, y, 1.0, 1.0, 1.0)
            .expect("direct modeling allows creation");
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Box(input)))
            .expect("created");
        assert_eq!(body.name(), "Body1");
        // A Component-owned body has no owning form feature (code 2).
        let (feature, error) = body.parent_form_feature();
        assert!(feature.is_none());
        assert_eq!(
            error.unwrap().code(),
            GenericErrorCode::InternalValidationError
        );
        assert_eq!(collection.count(), 1);
    }

    #[test]
    fn created_bodies_carry_owner_and_token() {
        let mut collection = bodies();
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Box(box_input())))
            .expect("created");
        let (feature, error) = body.parent_form_feature();
        assert_eq!(feature, Some(FormFeatureHandle::new(1)));
        assert!(error.is_none());
        let token = body.entity_token().to_string();
        let serial = body.serial();
        assert!(!token.is_empty());
        assert_eq!(
            collection.design().find_entity_by_token(&token),
            Some(Entity::body(serial))
        );
    }

    // -- §5.1 addByShapeInput: cage topology -----------------------------

    #[test]
    fn box_cage_is_the_boundary_grid() {
        let mut collection = bodies();
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Box(box_input())))
            .expect("created");
        let cage = body.cage();
        // Boundary grid of the 3×3×3 lattice: 27 − 1 interior vertex.
        assert_eq!(cage.vertex_count(), 26);
        // 2·(xy + yz + xz) with the face counts = 2·(4 + 4 + 4) = 24.
        assert_eq!(cage.face_count(), 24);
        assert_eq!(cage.edge_count(), 48);
        assert_eq!(euler(cage), 2);
        assert!(cage.edges().all(|e| e.faces().len() == 2));
        assert!(cage.faces().all(|f| f.vertices().len() == 4));
        let b = body.bounding_box().expect("box");
        assert_eq!(b.max(), Point3::new(2.0, 3.0, 4.0));
        // The TSM description carries the cage.
        let text = body.get_tsm_description().expect("description");
        let decoded = decode_cage(&read_tsm(&text).expect("parse")).expect("decode");
        assert_eq!(decoded, *cage);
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
        assert_eq!(cage.vertex_count(), 9);
        assert_eq!(cage.face_count(), 4);
        assert_eq!(euler(cage), 1);
        assert_manifold(cage);
        assert!(cage.vertices().all(|v| v.position().z == 0.0));
    }

    #[test]
    fn cylinder_cage_is_an_open_tube() {
        // Control rings sit outside the circle by 3/(cos(2π/4) + 2) = 1.5.
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let mut input = CylinderInput::new(origin, x, y, 5.0, 10.0).expect("valid");
        input.radial_face_count = 4;
        input.length_face_count = 2;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(input)))
            .expect("created");
        let cage = body.cage();
        assert_eq!(cage.vertex_count(), 12);
        assert_eq!(cage.face_count(), 8);
        assert_eq!(euler(cage), 0);
        assert_manifold(cage);
        let positions = positions(cage);
        assert!(positions.iter().any(|p| p.z == 0.0));
        assert!(positions.iter().any(|p| (p.z - 10.0).abs() < 1e-12));
        assert!(
            positions
                .iter()
                .all(|p| (p.x * p.x + p.y * p.y - 7.5 * 7.5).abs() < 1e-9)
        );
    }

    #[test]
    fn sphere_cage_has_collapsed_ring_poles() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let mut input = SphereInput::new(origin, x, y, 7.0).expect("valid");
        input.longitude_face_count = 4;
        input.latitude_face_count = 4;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Sphere(input)))
            .expect("created");
        let cage = body.cage();
        // Five rings of four vertices; each pole is a ring of four coincident
        // vertices joined by zero-length border edges, and every face is a quad.
        assert_eq!(cage.vertex_count(), 20);
        assert_eq!(cage.edge_count(), 36);
        assert_eq!(cage.face_count(), 16);
        assert!(cage.faces().all(|f| f.vertices().len() == 4));
        let bottom = cage
            .vertices()
            .filter(|v| v.position() == Point3::new(0.0, 0.0, -7.0))
            .count();
        assert_eq!(bottom, 4);
        let degenerate = cage.edges().filter(|e| cage.is_degenerate(e.id())).count();
        assert_eq!(degenerate, 8);
        assert_eq!(
            cage.edges()
                .filter(|e| e.end_condition() == Some(0.0))
                .count(),
            8
        );
        assert_eq!(cage.grip_count(), 4 * 7);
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
        assert_eq!(cage.vertex_count(), 12);
        assert_eq!(cage.face_count(), 12);
        assert_eq!(euler(cage), 0);
        assert!(cage.edges().all(|e| e.faces().len() == 2));
        let mut crossed = TorusInput::new(origin, x, y, 2.0, 8.0).expect("valid");
        crossed.major_face_count = 4;
        crossed.minor_face_count = 3;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Torus(crossed)))
            .expect("self-intersecting cage builds");
        assert_eq!(body.cage().face_count(), 12);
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
        assert_eq!(cage.vertex_count(), 26);
        assert_eq!(cage.face_count(), 24);
        assert_eq!(cage.edge_count(), 48);
        let half = 3.0 / 3.0f64.sqrt();
        let corners: Vec<Point3> = positions(cage)
            .into_iter()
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

    // -- symmetry ---------------------------------------------------------

    #[test]
    fn circular_symmetry_builds_the_sectors() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        // radial 4 × symmetricFaceCount 3 → 12 faces around: 4 segments of 90°.
        let mut cyl = CylinderInput::new(origin, x, y, 5.0, 5.0).expect("valid");
        cyl.radial_face_count = 4;
        cyl.length_face_count = 1;
        cyl.is_circular_symmetry = true;
        cyl.symmetric_face_count = 3;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(cyl)))
            .expect("created");
        assert_eq!(body.cage().face_count(), 12);
        assert_eq!(body.symmetry().order(), 4);
        assert!(body.symmetry().holds_for(body.cage()));
        let rotation = body.symmetry().elements()[0];
        let p = rotation.transform_point(Point3::new(1.0, 0.0, 0.0));
        let angle = p.y.atan2(p.x);
        assert!((angle - std::f64::consts::TAU / 4.0).abs() < 1e-12);
        let radial = body.cage().radial().expect("a radial record");
        assert_eq!(radial.segments, 4);
        assert_eq!(radial.vertices.get(&0), Some(&3));
        // Sphere and torus multiply the count around the axis too.
        let mut sphere = SphereInput::new(origin, x, y, 5.0).expect("valid");
        sphere.longitude_face_count = 3;
        sphere.latitude_face_count = 2;
        sphere.is_circular_symmetry = true;
        sphere.symmetric_face_count = 4;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Sphere(sphere)))
            .expect("created");
        assert_eq!(body.cage().face_count(), 24);
        assert!(body.symmetry().holds_for(body.cage()));
        let mut torus = TorusInput::new(origin, x, y, 8.0, 2.0).expect("valid");
        torus.major_face_count = 3;
        torus.minor_face_count = 3;
        torus.is_circular_symmetry = true;
        torus.symmetric_face_count = 2;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Torus(torus)))
            .expect("created");
        assert_eq!(body.cage().face_count(), 18);
        assert!(body.symmetry().holds_for(body.cage()));
    }

    #[test]
    fn mirror_symmetry_is_applied_and_kept_for_editing() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        // Revolved grids start on local +X, so an odd radial count has no
        // mirror image across the plane normal to X: the kernel refuses it.
        let mut odd = CylinderInput::new(origin, x, y, 5.0, 4.0).expect("valid");
        odd.radial_face_count = 5;
        odd.base.is_x_symmetric = true;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(odd)))
            .unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        assert_eq!(collection.count(), 0);
        let mut cyl = CylinderInput::new(origin, x, y, 5.0, 4.0).expect("valid");
        cyl.radial_face_count = 6;
        cyl.length_face_count = 2;
        cyl.base.is_x_symmetric = true;
        cyl.base.is_z_symmetric = true;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(cyl)))
            .expect("created");
        assert_eq!(body.symmetry().order(), 4);
        assert!(body.symmetry().holds_for(body.cage()));
        // A box with all three flags, placed in a rotated, translated frame.
        let mut b = BoxInput::new(
            Some(Point3::new(3.0, -2.0, 1.0)),
            Some(Vector3::Y),
            Some(Vector3::new(-1.0, 0.0, 0.0)),
            2.0,
            4.0,
            6.0,
        )
        .expect("valid");
        b.x_face_count = 3;
        b.base.is_x_symmetric = true;
        b.base.is_y_symmetric = true;
        b.base.is_z_symmetric = true;
        collection
            .add_by_shape_input(Some(&ShapeInput::Box(b)))
            .expect("created");
        let body = collection.item(1).unwrap();
        assert_eq!(body.symmetry().order(), 8);
        // One mirror record per flag, X first.
        assert_eq!(body.cage().mirrors().len(), 3);
        assert!(body.symmetry().holds_for(body.cage()));
        // Editing one vertex moves its partners and keeps the relation.
        let vertex = body.cage().vertices().next().unwrap().id();
        let mut manager = collection.manager();
        let input = EditFormInput::new(
            vec![Entity::vertex(vertex)],
            Matrix4::from_translation(Vector3::new(0.0, 0.0, -0.5)),
        )
        .unwrap();
        let (ok, error) = manager.edit_form(&input);
        assert!(ok, "{error:?}");
        drop(manager);
        let body = collection.item(1).unwrap();
        assert!(body.symmetry().holds_for(body.cage()));
        // Under circular symmetry the mirror flags are ignored.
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
        assert_eq!(body.cage().face_count(), 12);
        assert_eq!(body.symmetry().order(), 3);
        assert!(body.cage().mirrors().is_empty());
    }

    // -- §5.1 direction checks (last) ------------------------------------

    #[test]
    fn direction_checks_run_at_build_time() {
        let mut collection = bodies();
        let (origin, _, _) = frame();
        let mut input = BoxInput::new(origin, Some(Vector3::ZERO), Some(Vector3::Y), 1.0, 1.0, 1.0)
            .expect("setters do not check length");
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Box(input.clone())))
            .unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        assert!(error.message().contains("xDirection"));
        input.base.x_direction = Vector3::X;
        input.base.y_direction = Vector3::ZERO;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Box(input.clone())))
            .unwrap_err();
        assert!(error.message().contains("yDirection"));
        input.base.y_direction = Vector3::X;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Box(input)))
            .unwrap_err();
        assert!(error.message().contains("perpendicular"));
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
        let pa = positions(body_a.cage());
        let body_b = long
            .add_by_shape_input(Some(&ShapeInput::Box(b)))
            .expect("created");
        assert_eq!(pa, positions(body_b.cage()));
    }

    // -- §5.3 validation order --------------------------------------------

    #[test]
    fn plane_checks_budget_before_symmetry() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let mut input = PlaneInput::new(origin, x, y, 1.0, 1.0).expect("valid");
        input.x_face_count = 1;
        input.base.is_x_symmetric = true;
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
        input.radial_face_count = 3;
        input.length_face_count = 40_000;
        input.base.is_x_symmetric = true;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(input)))
            .unwrap_err();
        assert!(error.message().contains("radialFaceCount"));
    }

    #[test]
    fn face_budget_is_100_000() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let mut input = PlaneInput::new(origin, x, y, 1.0, 1.0).expect("valid");
        input.x_face_count = 400;
        input.y_face_count = 400;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Plane(input)))
            .unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        assert!(error.message().contains("100,000"));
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

    /// A refused primitive: code 3 with this crate's status text, and the
    /// collection is unchanged.
    fn assert_refused(collection: &mut TsplineBodies, input: ShapeInput) {
        let before = collection.count();
        let error = collection.add_by_shape_input(Some(&input)).unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        assert_eq!(error.message(), KERNEL_REFUSAL_TEXT);
        assert_eq!(collection.count(), before);
    }

    #[test]
    fn kernel_limits_refuse_with_code_3_and_nothing_created() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        // Plane 1,025 > 1,024: the API budget passes; the kernel refuses.
        let mut plane = PlaneInput::new(origin, x, y, 1.0, 1.0).expect("valid");
        plane.x_face_count = 1025;
        plane.y_face_count = 2;
        assert_refused(&mut collection, ShapeInput::Plane(plane));
        // Box 129 > 128: budget 2·3·129² = 99,846 passes.
        let mut b = BoxInput::new(origin, x, y, 1.0, 1.0, 1.0).expect("valid");
        b.x_face_count = 129;
        b.y_face_count = 129;
        b.z_face_count = 129;
        assert_refused(&mut collection, ShapeInput::Box(b));
        // Cylinder radius in (0, 0.001) and above 1e8.
        let cyl = CylinderInput::new(origin, x, y, 0.0005, 5.0).expect("valid");
        assert_refused(&mut collection, ShapeInput::Cylinder(cyl));
        let cyl = CylinderInput::new(origin, x, y, 2e8, 5.0).expect("valid");
        assert_refused(&mut collection, ShapeInput::Cylinder(cyl));
        // An infinite box or plane size is not checked: the body is created
        // with a cage that is not finite (0 · ∞ is NaN at index 0, and the
        // frame mapping spreads it), and its bounding box is an internal error.
        let b = BoxInput::new(origin, x, y, f64::INFINITY, 1.0, 1.0).expect("valid");
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Box(b)))
            .expect("created");
        assert!(!body.cage().is_finite());
        assert!(body.cage().vertices().any(|v| v.position().x.is_nan()));
        assert_eq!(
            body.bounding_box().unwrap_err().code(),
            GenericErrorCode::InternalValidationError
        );
        let plane = PlaneInput::new(origin, x, y, 1.0, f64::INFINITY).expect("valid");
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Plane(plane)))
            .expect("created");
        assert!(!body.cage().is_finite());
        // A finite size whose placed cage overflows is created as well.
        let b = BoxInput::new(
            Some(Point3::new(f64::MAX, 0.0, 0.0)),
            x,
            y,
            f64::MAX,
            1.0,
            1.0,
        )
        .expect("valid");
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Box(b)))
            .expect("created");
        assert!(!body.cage().is_finite());
        // A huge finite size builds a finite grid (no i·size overflow).
        let mut b = BoxInput::new(origin, x, y, f64::MAX / 2.0, 1.0, 1.0).expect("valid");
        b.x_face_count = 4;
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Box(b)))
            .expect("finite");
        assert!(body.cage().is_finite());
    }

    #[test]
    fn torus_symmetry_api_checks_minor_kernel_checks_major() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let mut torus = TorusInput::new(origin, x, y, 8.0, 2.0).expect("valid");
        torus.base.is_x_symmetric = true;
        torus.base.is_y_symmetric = true;
        torus.major_face_count = 8;
        torus.minor_face_count = 3;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Torus(torus.clone())))
            .unwrap_err();
        assert!(error.message().contains("minorFaceCount"));
        torus.major_face_count = 6;
        torus.minor_face_count = 4;
        assert_refused(&mut collection, ShapeInput::Torus(torus));
    }

    #[test]
    fn circular_symmetry_caps() {
        let mut collection = bodies();
        let (origin, x, y) = frame();
        let mut cyl = CylinderInput::new(origin, x, y, 5.0, 5.0).expect("valid");
        cyl.is_circular_symmetry = true;
        cyl.symmetric_face_count = 17;
        assert_refused(&mut collection, ShapeInput::Cylinder(cyl));
        let mut cyl = CylinderInput::new(origin, x, y, 5.0, 5.0).expect("valid");
        cyl.is_circular_symmetry = true;
        cyl.symmetric_face_count = 0;
        let error = collection
            .add_by_shape_input(Some(&ShapeInput::Cylinder(cyl)))
            .unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        assert_eq!(collection.count(), 0);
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
        let b = body.bounding_box().unwrap();
        assert_eq!((b.min().x, b.max().y, b.min().z), (0.0, 2.0, -1.0));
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
        assert_eq!(
            body.bounding_box().unwrap().min(),
            Point3::new(10.0, 20.0, 30.0)
        );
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
        assert!(collection.item(2).is_err());
        assert!(collection.item_by_name("Body1").is_some());
        assert!(collection.item_by_name("Body2").is_some());
        assert!(collection.item_by_name("t-spline1").is_none());
        assert!(collection.item_by_name("Body3").is_none());
        assert_eq!(collection.item(0).unwrap().name(), "Body1");
        assert_eq!(collection.item(1).unwrap().name(), "Body2");
    }

    /// A crate-authored nonempty fixture: a box with one vertex moved, one
    /// creased edge and one unlinked tangency handle.
    fn fixture(collection: &mut TsplineBodies) -> String {
        let body = collection
            .add_by_shape_input(Some(&ShapeInput::Box(box_input())))
            .expect("created");
        let vertex = body.cage().vertices().nth(3).unwrap().id();
        let edge = body.cage().edges().nth(5).unwrap().id();
        let body = collection.bodies_mut().last_mut().unwrap();
        let grip = body.cage().vertex(vertex).unwrap().grips()[0];
        assert!(body.move_grip(grip, Point3::new(-1.0, 0.25, 0.5)).0);
        assert!(body.set_edge_is_creased(edge, true).0);
        let tangent = body
            .cage_mut()
            .add_tangency_grip(
                vertex,
                crate::tsm::VertexDirection::East,
                Point3::new(-1.5, 0.25, 0.5),
            )
            .unwrap();
        assert!(body.move_grip(tangent, Point3::new(-1.5, 0.5, 0.5)).0);
        body.get_tsm_description().expect("description")
    }

    #[test]
    fn tsm_import_rebuilds_the_cage_through_both_entry_points() {
        let mut collection = bodies();
        let text = fixture(&mut collection);
        let source = collection.item(0).unwrap().cage().snapshot();
        assert!(source.vertex_count() > 0);
        // addByTSMDescription.
        let body = collection
            .add_by_tsm_description(Some(&text))
            .expect("imported");
        assert_eq!(body.name(), "Body2");
        assert_eq!(*body.cage(), source);
        assert_eq!(body.get_tsm_description().unwrap(), text);
        // addByTSMFile, through a file the source body saved.
        let dir = std::env::temp_dir().join(format!(
            "cw-tspline-import-{}",
            collection.item(0).unwrap().serial()
        ));
        std::fs::create_dir_all(&dir).expect("scratch dir");
        let path = dir.join("fixture.tsm");
        let path = path.to_str().expect("utf-8").to_string();
        assert!(collection.item(0).unwrap().save_as_tsm_file(&path).0);
        let body = collection.add_by_tsm_file(Some(&path)).expect("imported");
        assert_eq!(*body.cage(), source);
        assert!(body.bounding_box().is_ok());
        // A file whose first bytes are not the tag is refused at once.
        let bad = dir.join("bad.tsm");
        std::fs::write(&bad, b"#TS0199\n\n").expect("write");
        let error = collection
            .add_by_tsm_file(Some(bad.to_str().unwrap()))
            .unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        std::fs::remove_dir_all(&dir).ok();
        // Null text, a parse failure and an unreadable path: code 3, nothing
        // created.
        let before = collection.count();
        assert!(collection.add_by_tsm_description(None).is_err());
        let error = collection
            .add_by_tsm_description(Some("not a TSM file"))
            .unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        assert!(collection.add_by_tsm_file(None).is_err());
        let missing = std::env::temp_dir()
            .join("cw-tspline-missing-dir")
            .join("x.tsm");
        assert!(
            collection
                .add_by_tsm_file(Some(missing.to_str().unwrap()))
                .is_err()
        );
        assert_eq!(collection.count(), before);
    }

    #[test]
    fn collection_undo_reverts_one_manager_call_across_bodies() {
        let mut collection = bodies();
        collection
            .add_by_shape_input(Some(&ShapeInput::Box(box_input())))
            .expect("created");
        collection
            .add_by_shape_input(Some(&ShapeInput::Box(box_input())))
            .expect("created");
        let serials: Vec<usize> = collection
            .bodies()
            .iter()
            .map(TsplineBody::serial)
            .collect();
        let before: Vec<Cage> = collection
            .bodies()
            .iter()
            .map(|b| b.cage().snapshot())
            .collect();
        let mut manager = collection.manager();
        let input = EditFormInput::new(
            serials.iter().map(|&s| Entity::body(s)).collect(),
            Matrix4::from_translation(Vector3::new(1.0, 0.0, 0.0)),
        )
        .unwrap();
        assert!(manager.edit_form(&input).0);
        drop(manager);
        assert!(collection.undo());
        for (body, cage) in collection.bodies().iter().zip(&before) {
            assert_eq!(body.cage(), cage);
        }
        assert!(!collection.undo());
        assert!(collection.redo());
        assert_eq!(
            collection.item(0).unwrap().bounding_box().unwrap().min().x,
            1.0
        );
        assert_eq!(
            collection.item(1).unwrap().bounding_box().unwrap().min().x,
            1.0
        );
    }

    #[test]
    fn null_shape_input_is_code_3() {
        let mut collection = bodies();
        let error = collection.add_by_shape_input(None).unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
    }

    /// A scratch file path unique to one test.
    fn scratch(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("cw-tspline-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        dir.join(name)
    }

    #[test]
    fn an_import_takes_its_symmetry_from_the_records() {
        let (_, x, y) = frame();
        let origin = Some(Point3::new(1.0, 2.0, 3.0));
        let mut mirrored = BoxInput::new(origin, x, y, 2.0, 3.0, 4.0).unwrap();
        mirrored.base.is_x_symmetric = true;
        let mut cylinder = CylinderInput::new(origin, x, y, 5.0, 4.0).unwrap();
        cylinder.is_circular_symmetry = true;
        cylinder.symmetric_face_count = 1;
        for input in [ShapeInput::Box(mirrored), ShapeInput::Cylinder(cylinder)] {
            let mut collection = bodies();
            let made = collection.add_by_shape_input(Some(&input)).unwrap();
            let order = made.symmetry().order();
            assert!(order > 1);
            let text = made.get_tsm_description().unwrap();
            let imported = collection.add_by_tsm_description(Some(&text)).unwrap();
            assert_eq!(imported.symmetry().order(), order);
            assert!(imported.symmetry().holds_for(imported.cage()));
        }
        let mut collection = bodies();
        let plain = collection
            .add_by_shape_input(Some(&ShapeInput::Box(box_input())))
            .unwrap()
            .get_tsm_description()
            .unwrap();
        let imported = collection.add_by_tsm_description(Some(&plain)).unwrap();
        assert!(imported.symmetry().is_none());
    }

    #[test]
    fn a_file_import_dispatches_on_the_extension() {
        let mut collection = bodies();
        let text = collection
            .add_by_shape_input(Some(&ShapeInput::Box(box_input())))
            .unwrap()
            .get_tsm_description()
            .unwrap();
        let surface = read_tsm(&text).unwrap();
        // .tsm, any letter case.
        let tsm = scratch("box.TSM");
        std::fs::write(&tsm, &text).unwrap();
        let body = collection.add_by_tsm_file(tsm.to_str()).unwrap();
        assert_eq!(body.get_tsm_description().unwrap(), text);
        assert_eq!(collection.count(), 2);
        // .tss: one body per surface; the last one is returned.
        let tss = scratch("two.tss");
        std::fs::write(&tss, crate::tss::write_tss(&[surface.clone(), surface])).unwrap();
        let last = collection
            .add_by_tsm_file(tss.to_str())
            .unwrap()
            .name()
            .to_string();
        assert_eq!(collection.count(), 4);
        assert_eq!(collection.item(3).unwrap().name(), last);
        // .fbx: one body per mesh piece.
        let fbx = scratch("quads.fbx");
        std::fs::write(
            &fbx,
            "Objects: {\n Geometry: 1, \"Geometry::A\", \"Mesh\" {\n  Vertices: *24 {\n   a: 0,0,0,1,0,0,1,1,0,0,1,0,5,0,0,6,0,0,6,1,0,5,1,0\n  }\n  PolygonVertexIndex: *8 {\n   a: 0,1,2,-4,4,5,6,-8\n  }\n }\n Model: 2, \"Model::A\", \"Mesh\" {\n }\n}\nConnections: {\n C: \"OO\",2,0\n C: \"OO\",1,2\n}\n",
        )
        .unwrap();
        let body = collection.add_by_tsm_file(fbx.to_str()).unwrap();
        assert_eq!(body.cage().face_count(), 1);
        assert_eq!(collection.count(), 6);
        let quad = &collection.bodies()[4];
        assert_eq!(
            quad.cage().vertices().next().unwrap().position(),
            Point3::ORIGIN
        );
        // Refusals: code 3 and nothing created.
        let empty = scratch("empty.fbx");
        std::fs::write(&empty, "Objects: {\n}\n").unwrap();
        let other = scratch("box.obj");
        std::fs::write(&other, &text).unwrap();
        let missing = scratch("missing.tsm");
        for path in [&empty, &other, &missing] {
            let error = collection.add_by_tsm_file(path.to_str()).unwrap_err();
            assert_eq!(error.code(), GenericErrorCode::BadApiCallError, "{path:?}");
        }
        assert_eq!(
            collection.add_by_tsm_file(None).unwrap_err().code(),
            GenericErrorCode::BadApiCallError
        );
        assert_eq!(collection.count(), 6);
        std::fs::remove_dir_all(tsm.parent().unwrap()).unwrap();
    }
}
