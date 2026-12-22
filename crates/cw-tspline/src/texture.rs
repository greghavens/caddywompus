//! `TSplineBody.textureMapControl` (§4.1) and the texture map controls it
//! hands out: `ProjectedTextureMapControl` and `TextureMapControl3D`.
//!
//! **The mapping.** A body carries the texture mapping of its applied
//! appearance ([`TextureMapping`]), or none when the appearance has no
//! texture; the appearance layer sets it with
//! [`TsplineBody::set_texture_mapping`]. The mapping has a native mode, a
//! mapping transform, the transform baked into the geometry, an axis, the cap
//! flag of a cylindrical projection and, for a procedural wood mapping, the
//! wood origin and board-face axis.
//!
//! **The control.** `textureMapControl` is `None` without a mapping. Native
//! mode 6 (procedural wood) gives a [`TextureMapControlKind::ThreeD`] control,
//! modes 0-5, 7 and 8 a [`TextureMapControlKind::Projected`] one, and any
//! other mode is code 3. Every member resolves the body's mapping again; once
//! it is gone the member is code 3.
//!
//! **Edits.** A change builds a request from the mapping's current mode,
//! axis, transform and (cylindrical) cap, changes one of them and applies it
//! as one undoable change. A mode change makes a fresh mapping of the new
//! mode that takes over the old one's axis and both transforms (and the cap
//! of a cylindrical source). Setting Box zeroes the axis; a cylindrical
//! mapping takes the request's cap, which is set (true) unless the old
//! mapping was cylindrical.
//!
//! **The transform.** The `transform` getter returns the accumulated
//! transform: the occurrence transform `O` (the identity for a native body)
//! times the baked transform `B`, oriented by the mapping axis or else by the
//! mapping transform. Its translation is the texture origin (the centre of
//! the cage's bounding box; for wood, the wood origin through `B`) mapped
//! through `O`, plus the translation the oriented product already carries,
//! so a translated occurrence or baked transform counts twice. The setter
//! solves for the mapping transform that makes the getter return the given
//! matrix.

use cw_math::{Matrix4, Point3, Tolerance, Vector3};

use crate::body::{TsplineBody, next_transaction};
use crate::design::OccurrenceId;
use crate::error::TsplineError;

/// The native mode of a procedural wood mapping.
const WOOD_MODE: u32 = 6;
/// The native mode of a cylindrical projection.
const CYLINDRICAL_MODE: u32 = 4;
/// The native mode of a box projection.
const BOX_MODE: u32 = 2;
/// The native mode of the T-Spline body's own mapping.
const TSPLINE_MODE: u32 = 5;
/// The highest native mode a control can be made for.
const LAST_MODE: u32 = 8;
/// The tolerance of the axis comparisons (both parts 0.001).
const AXIS_TOLERANCE: Tolerance = Tolerance::new(0.001, 0.001);

/// The procedural wood record of a mode-6 mapping.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WoodMapping {
    /// The wood origin, in the space of the baked transform.
    pub origin: Point3,
    /// The axis normal to the board face; zero when unset.
    pub board_face_axis: Vector3,
}

/// The texture mapping of a body's applied appearance.
#[derive(Clone, Debug, PartialEq)]
pub struct TextureMapping {
    /// The native mode: 1 planar, 2 box, 3 spherical, 4 cylindrical, 5 the
    /// T-Spline mapping, 6 procedural wood, 8 automatic; 0 and 7 read as
    /// automatic.
    pub mode: u32,
    /// The mapping transform.
    pub transform: Matrix4,
    /// The transform baked into the geometry.
    pub baked_transform: Matrix4,
    /// The mapping axis; zero when unset.
    pub axis: Vector3,
    /// Whether a cylindrical projection is capped.
    pub cap: bool,
    /// The wood record of a procedural wood mapping.
    pub wood: Option<WoodMapping>,
}

impl TextureMapping {
    /// A fresh mapping of a mode: both transforms the identity, no axis, no
    /// cap.
    #[must_use]
    pub const fn new(mode: u32) -> Self {
        Self {
            mode,
            transform: Matrix4::IDENTITY,
            baked_transform: Matrix4::IDENTITY,
            axis: Vector3::ZERO,
            cap: false,
            wood: None,
        }
    }
}

/// The projection types of `ProjectedTextureMapControl`
/// (`ProjectedTextureMapTypes`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProjectedTextureMapType {
    /// `AutomaticTextureMapProjection` (0).
    Automatic,
    /// `PlanarTextureMapProjection` (1).
    Planar,
    /// `BoxTextureMapProjection` (2).
    Box,
    /// `SphericalTextureMapProjection` (3).
    Spherical,
    /// `CylindricalTextureMapProjection` (4).
    Cylindrical,
}

impl ProjectedTextureMapType {
    /// The type of an API value; `None` outside 0-4.
    #[must_use]
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Automatic),
            1 => Some(Self::Planar),
            2 => Some(Self::Box),
            3 => Some(Self::Spherical),
            4 => Some(Self::Cylindrical),
            _ => None,
        }
    }

    /// The API value.
    #[must_use]
    pub const fn value(self) -> i32 {
        match self {
            Self::Automatic => 0,
            Self::Planar => 1,
            Self::Box => 2,
            Self::Spherical => 3,
            Self::Cylindrical => 4,
        }
    }

    /// The native mode the type is written as.
    const fn native_mode(self) -> u32 {
        match self {
            Self::Automatic => 8,
            Self::Planar => 1,
            Self::Box => 2,
            Self::Spherical => 3,
            Self::Cylindrical => 4,
        }
    }

    /// The type a native mode reads as; `None` for wood and unknown modes.
    const fn from_native(mode: u32) -> Option<Self> {
        match mode {
            0 | 5 | 7 | 8 => Some(Self::Automatic),
            1 => Some(Self::Planar),
            2 => Some(Self::Box),
            3 => Some(Self::Spherical),
            4 => Some(Self::Cylindrical),
            _ => None,
        }
    }
}

/// The class of a texture map control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TextureMapControlKind {
    /// `ProjectedTextureMapControl`.
    Projected,
    /// `TextureMapControl3D`.
    ThreeD,
}

/// A texture map control of a body (§4.1 `textureMapControl`): a handle on
/// the body's mapping, seen natively or through an occurrence. Its members
/// take the body they were made from; another body is code 3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TextureMapControl {
    body: usize,
    occurrence: Option<OccurrenceId>,
    kind: TextureMapControlKind,
}

/// A request built from a mapping: the fields one edit changes.
struct Request {
    mode: u32,
    axis: Vector3,
    transform: Matrix4,
    cap: bool,
}

fn invalid_object() -> TsplineError {
    TsplineError::validation_message("invalid object")
}

impl TsplineBody {
    /// The texture mapping of the applied appearance, if it has a texture.
    #[must_use]
    pub const fn texture_mapping(&self) -> Option<&TextureMapping> {
        self.texture_mapping.as_ref()
    }

    /// Sets the texture mapping of the applied appearance (the appearance
    /// layer's hook); `None` when the appearance has no texture.
    pub fn set_texture_mapping(&mut self, mapping: Option<TextureMapping>) {
        self.texture_mapping = mapping;
    }

    /// Sets the oriented UVW axes of the body's display mesh (the render
    /// layer's hook), the frame `bestFit` fits a wood mapping to.
    pub fn set_texture_uvw_axes(&mut self, axes: Matrix4) {
        self.texture_uvw_axes = axes;
    }

    /// The texture map control of the body (§4.1 `textureMapControl`):
    /// `None` when the applied appearance has no texture mapping. A mapping
    /// of an unknown mode is code 3.
    pub fn texture_map_control(&self) -> Result<Option<TextureMapControl>, TsplineError> {
        self.make_texture_map_control(None)
    }

    /// The texture map control of the body seen through an occurrence; an
    /// unknown occurrence is code 3.
    pub fn texture_map_control_in(
        &self,
        occurrence: OccurrenceId,
    ) -> Result<Option<TextureMapControl>, TsplineError> {
        self.occurrence_matrix(occurrence)?;
        self.make_texture_map_control(Some(occurrence))
    }

    fn make_texture_map_control(
        &self,
        occurrence: Option<OccurrenceId>,
    ) -> Result<Option<TextureMapControl>, TsplineError> {
        let Some(mapping) = &self.texture_mapping else {
            return Ok(None);
        };
        let kind = match mapping.mode {
            WOOD_MODE => TextureMapControlKind::ThreeD,
            m if m <= LAST_MODE => TextureMapControlKind::Projected,
            _ => {
                return Err(TsplineError::validation_message(
                    "unknown texture mapping mode",
                ));
            }
        };
        Ok(Some(TextureMapControl {
            body: self.serial(),
            occurrence,
            kind,
        }))
    }

    /// Applies an edit request to the mapping as one undoable change.
    fn apply_texture_request(&mut self, request: &Request) {
        let Some(current) = self.texture_mapping.clone() else {
            return;
        };
        let mut mapping = if request.mode == current.mode {
            current
        } else {
            let mut fresh = TextureMapping::new(request.mode);
            fresh.axis = current.axis;
            fresh.transform = current.transform;
            fresh.baked_transform = current.baked_transform;
            if current.mode == CYLINDRICAL_MODE && request.mode == CYLINDRICAL_MODE {
                fresh.cap = current.cap;
            }
            fresh
        };
        if request.mode == TSPLINE_MODE || request.mode == BOX_MODE {
            mapping.axis = Vector3::ZERO;
        } else if !request.axis.is_equal_to_with(mapping.axis, AXIS_TOLERANCE) {
            mapping.axis = request.axis;
        }
        if request.mode == CYLINDRICAL_MODE {
            mapping.cap = request.cap;
        }
        mapping.transform = request.transform;
        self.record(next_transaction());
        self.texture_mapping = Some(mapping);
    }

    /// The texture origin: the centre of the cage's bounding box (the origin
    /// for an empty cage).
    fn texture_origin(&self) -> Point3 {
        self.cage().bounding_box().map_or(Point3::ORIGIN, |b| {
            let (lo, hi) = (b.min(), b.max());
            Point3::new(
                (lo.x + hi.x) * 0.5,
                (lo.y + hi.y) * 0.5,
                (lo.z + hi.z) * 0.5,
            )
        })
    }
}

impl TextureMapControl {
    /// The class of the control.
    #[must_use]
    pub const fn kind(&self) -> TextureMapControlKind {
        self.kind
    }

    /// The occurrence the control sees the body through, if any.
    #[must_use]
    pub const fn assembly_context(&self) -> Option<OccurrenceId> {
        self.occurrence
    }

    fn check_body(&self, body: &TsplineBody) -> Result<(), TsplineError> {
        if body.serial() == self.body {
            Ok(())
        } else {
            Err(TsplineError::validation("body"))
        }
    }

    fn check_kind(&self, kind: TextureMapControlKind) -> Result<(), TsplineError> {
        if self.kind == kind {
            Ok(())
        } else {
            Err(TsplineError::validation_message(
                "the member belongs to another texture map control class",
            ))
        }
    }

    /// The body's mapping; gone is code 3.
    fn mapping<'b>(&self, body: &'b TsplineBody) -> Result<&'b TextureMapping, TsplineError> {
        self.check_body(body)?;
        body.texture_mapping.as_ref().ok_or_else(invalid_object)
    }

    /// The edit request of the current mapping; gone is code 3.
    fn request(&self, body: &TsplineBody) -> Result<Request, TsplineError> {
        let m = self.mapping(body)?;
        Ok(Request {
            mode: m.mode,
            axis: m.axis,
            transform: m.transform,
            cap: if m.mode == CYLINDRICAL_MODE {
                m.cap
            } else {
                true
            },
        })
    }

    /// The projection type (`projectedTextureMapType`). Native modes 0, 5, 7
    /// and 8 read as automatic; a wood or unknown mode is code 3.
    pub fn projected_texture_map_type(
        &self,
        body: &TsplineBody,
    ) -> Result<ProjectedTextureMapType, TsplineError> {
        self.check_kind(TextureMapControlKind::Projected)?;
        let m = self.mapping(body)?;
        ProjectedTextureMapType::from_native(m.mode)
            .ok_or_else(|| TsplineError::validation_message("unknown texture mapping mode"))
    }

    /// Sets the projection type. The value is checked first (outside 0-4 is
    /// code 3), then the mapping is resolved (gone is code 3). Setting the
    /// current native mode is a no-op returning true.
    pub fn set_projected_texture_map_type(
        &self,
        body: &mut TsplineBody,
        value: i32,
    ) -> Result<bool, TsplineError> {
        self.check_kind(TextureMapControlKind::Projected)?;
        let ty = ProjectedTextureMapType::from_value(value)
            .ok_or_else(|| TsplineError::validation("projectedTextureMapType"))?;
        let mut request = self.request(body)?;
        let mode = ty.native_mode();
        if request.mode == mode {
            return Ok(true);
        }
        request.mode = mode;
        body.apply_texture_request(&request);
        Ok(true)
    }

    /// Whether a cylindrical projection is capped (`isCapped`); false for
    /// every other type.
    pub fn is_capped(&self, body: &TsplineBody) -> Result<bool, TsplineError> {
        self.check_kind(TextureMapControlKind::Projected)?;
        let m = self.mapping(body)?;
        Ok(m.mode == CYLINDRICAL_MODE && m.cap)
    }

    /// Sets the cap of a cylindrical projection. Any other type is code 3;
    /// setting the current value is a no-op returning true.
    pub fn set_is_capped(&self, body: &mut TsplineBody, value: bool) -> Result<bool, TsplineError> {
        self.check_kind(TextureMapControlKind::Projected)?;
        let mut request = self.request(body)?;
        if request.mode != CYLINDRICAL_MODE {
            return Err(TsplineError::validation_message(
                "the projection is not cylindrical",
            ));
        }
        if request.cap == value {
            return Ok(true);
        }
        request.cap = value;
        body.apply_texture_request(&request);
        Ok(true)
    }

    /// The position and orientation of the mapping (`transform`): the
    /// accumulated transform.
    pub fn transform(&self, body: &TsplineBody) -> Result<Matrix4, TsplineError> {
        self.accumulated(body, false)
    }

    /// Sets the mapping so that [`transform`](Self::transform) gives the
    /// matrix. A missing matrix is code 3. With `A0` the accumulated
    /// transform, `A1` its unoriented form (`O · B` with the texture origin
    /// as translation) and `T` the mapping transform, the new mapping
    /// transform is `A1⁻¹ · M · A0⁻¹ · A1 · T`.
    pub fn set_transform(
        &self,
        body: &mut TsplineBody,
        matrix: Option<&Matrix4>,
    ) -> Result<bool, TsplineError> {
        let matrix = matrix.ok_or_else(|| TsplineError::validation("transform"))?;
        let a0 = self.accumulated(body, false)?;
        let a1 = self.accumulated(body, true)?;
        let delta = a1.inverse() * *matrix * a0.inverse() * a1;
        let mut request = self.request(body)?;
        request.transform = delta * request.transform;
        body.apply_texture_request(&request);
        Ok(true)
    }

    /// Restores the default mapping transform (`reset`): the identity.
    pub fn reset(&self, body: &mut TsplineBody) -> Result<bool, TsplineError> {
        let mut request = self.request(body)?;
        request.transform = Matrix4::IDENTITY;
        body.apply_texture_request(&request);
        Ok(true)
    }

    /// Re-orients a 3D mapping to the body (`bestFit`): the mapping
    /// transform becomes the identity and a wood mapping takes the Z axis of
    /// the display mesh's oriented UVW axes as its axis.
    pub fn best_fit(&self, body: &mut TsplineBody) -> Result<bool, TsplineError> {
        self.check_kind(TextureMapControlKind::ThreeD)?;
        let mut request = self.request(body)?;
        request.transform = Matrix4::IDENTITY;
        if request.mode == WOOD_MODE {
            let (_, _, _, z) = body.texture_uvw_axes.get_as_coordinate_system();
            request.axis = z;
        }
        body.apply_texture_request(&request);
        Ok(true)
    }

    /// The accumulated transform; `unoriented` gives `O · B` with the
    /// texture origin as translation.
    fn accumulated(&self, body: &TsplineBody, unoriented: bool) -> Result<Matrix4, TsplineError> {
        self.check_body(body)?;
        let o = match self.occurrence {
            None => Matrix4::IDENTITY,
            Some(occurrence) => body
                .occurrence_matrix(occurrence)
                .map_err(|_| invalid_object())?,
        };
        let m = self.mapping(body)?;
        let b = m.baked_transform;
        let wood = || {
            m.wood
                .as_ref()
                .ok_or_else(|| TsplineError::internal("proceduralWoodTextureMapping"))
        };
        let mut origin = body.texture_origin();
        if m.mode == WOOD_MODE {
            origin = b.transform_point(wood()?.origin);
        }
        let origin = o.transform_point(origin);
        let r = o * b;
        if unoriented {
            let mut result = r;
            result.set_translation(origin.as_vector());
            return Ok(result);
        }
        let mut rotation = r;
        rotation.set_translation(Vector3::ZERO);
        let mut frame = rotation * m.transform;
        let mut r = r;
        let axis = m.axis;
        if !axis.is_zero_length() {
            frame = Matrix4::IDENTITY;
            if m.mode == WOOD_MODE {
                let board = wood()?.board_face_axis;
                if !board.is_zero_length() {
                    frame = Matrix4::from_coordinate_system(
                        Point3::ORIGIN,
                        board.cross(axis),
                        board,
                        axis,
                    );
                }
            }
            if frame.is_equal_to(&Matrix4::IDENTITY) {
                frame = axis_frame(axis);
            }
            r = r * frame;
        }
        let mut result = frame * r;
        let translation = result.translation();
        result.set_translation(origin.as_vector() + translation);
        Ok(result)
    }
}

/// The frame of a mapping axis: Z is the axis; along ±X the frame is
/// (±Y, ±Z, ±axis), otherwise Y is `axis × X` and X is `Y × axis`, both
/// normalised.
fn axis_frame(axis: Vector3) -> Matrix4 {
    let (x, y, z) = if axis.is_equal_to_with(Vector3::X, AXIS_TOLERANCE) {
        (Vector3::Y, Vector3::Z, axis)
    } else if axis.is_equal_to_with(-Vector3::X, AXIS_TOLERANCE) {
        (-Vector3::Y, -Vector3::Z, -axis)
    } else {
        let y = axis.cross(Vector3::X).normalized();
        let x = y.cross(axis).normalized();
        (x, y, axis)
    };
    Matrix4::from_coordinate_system(Point3::ORIGIN, x, y, z)
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use cw_geom::ErrorCode;

    use super::*;
    use crate::cage::Cage;
    use crate::design::{BodiesContext, BodiesOwner, Design};
    use crate::symmetry::Symmetry;
    use crate::tsm::TsmSurface;

    /// One quad on [0, 2] x [0, 4] at z = 0: the texture origin is (1, 2, 0).
    fn body() -> TsplineBody {
        let mut cage = Cage::new();
        let v: Vec<_> = [(0.0, 0.0), (2.0, 0.0), (2.0, 4.0), (0.0, 4.0)]
            .iter()
            .map(|&(x, y)| cage.add_vertex(Point3::new(x, y, 0.0)).unwrap())
            .collect();
        cage.add_face(&v).unwrap();
        let context: Arc<BodiesContext> =
            BodiesContext::new(Design::new(true), BodiesOwner::Component);
        TsplineBody::new(
            context,
            "Body1",
            TsmSurface::primitive(),
            cage,
            Symmetry::none(),
        )
    }

    fn with_mapping(mode: u32) -> (TsplineBody, TextureMapControl) {
        let mut b = body();
        b.set_texture_mapping(Some(TextureMapping::new(mode)));
        let control = b.texture_map_control().unwrap().unwrap();
        (b, control)
    }

    fn code<T: std::fmt::Debug>(r: Result<T, TsplineError>) -> ErrorCode {
        r.expect_err("error").code()
    }

    #[test]
    fn the_control_follows_the_mapping_mode() {
        let mut b = body();
        assert_eq!(b.texture_map_control().unwrap(), None);
        b.set_texture_mapping(Some(TextureMapping::new(1)));
        let c = b.texture_map_control().unwrap().unwrap();
        assert_eq!(c.kind(), TextureMapControlKind::Projected);
        b.set_texture_mapping(Some(TextureMapping::new(6)));
        let c = b.texture_map_control().unwrap().unwrap();
        assert_eq!(c.kind(), TextureMapControlKind::ThreeD);
        b.set_texture_mapping(Some(TextureMapping::new(9)));
        assert_eq!(code(b.texture_map_control()), ErrorCode::BadApiCallError);
    }

    #[test]
    fn the_projection_type_reads_and_writes_native_modes() {
        let (mut b, c) = with_mapping(5);
        assert_eq!(
            c.projected_texture_map_type(&b).unwrap(),
            ProjectedTextureMapType::Automatic
        );
        assert!(c.set_projected_texture_map_type(&mut b, 0).unwrap());
        assert_eq!(b.texture_mapping().unwrap().mode, 8);
        // Setting the current mode records nothing.
        let before = b.last_transaction();
        assert!(c.set_projected_texture_map_type(&mut b, 0).unwrap());
        assert_eq!(b.last_transaction(), before);
        assert_eq!(
            code(c.set_projected_texture_map_type(&mut b, 5)),
            ErrorCode::BadApiCallError
        );
        // The argument is checked before the mapping is resolved.
        b.set_texture_mapping(None);
        assert_eq!(
            code(c.set_projected_texture_map_type(&mut b, 7)),
            ErrorCode::BadApiCallError
        );
        assert_eq!(
            code(c.projected_texture_map_type(&b)),
            ErrorCode::BadApiCallError
        );
    }

    #[test]
    fn box_zeroes_the_axis_and_cylinder_takes_the_request_cap() {
        let mut b = body();
        let mut planar = TextureMapping::new(1);
        planar.axis = Vector3::Z;
        planar.transform = Matrix4::from_translation(Vector3::new(1.0, 0.0, 0.0));
        b.set_texture_mapping(Some(planar.clone()));
        let c = b.texture_map_control().unwrap().unwrap();
        assert!(!c.is_capped(&b).unwrap());
        assert_eq!(
            code(c.set_is_capped(&mut b, true)),
            ErrorCode::BadApiCallError
        );
        c.set_projected_texture_map_type(&mut b, 4).unwrap();
        let m = b.texture_mapping().unwrap();
        assert!(m.cap);
        assert_eq!(m.axis, Vector3::Z);
        assert_eq!(m.transform, planar.transform);
        assert!(c.set_is_capped(&mut b, false).unwrap());
        assert!(!c.is_capped(&b).unwrap());
        c.set_projected_texture_map_type(&mut b, 2).unwrap();
        assert_eq!(b.texture_mapping().unwrap().axis, Vector3::ZERO);
        assert!(b.undo());
        assert_eq!(b.texture_mapping().unwrap().mode, 4);
    }

    #[test]
    fn the_transform_setter_inverts_the_getter() {
        let (mut b, c) = with_mapping(1);
        // Identity mapping: the texture origin is the translation.
        assert_eq!(
            c.transform(&b).unwrap(),
            Matrix4::from_translation(Vector3::new(1.0, 2.0, 0.0))
        );
        let target = Matrix4::rotation(0.5, Vector3::Z, Point3::new(3.0, -1.0, 2.0));
        assert!(c.set_transform(&mut b, Some(&target)).unwrap());
        assert!(c.transform(&b).unwrap().is_equal_to(&target));
        assert_eq!(
            code(c.set_transform(&mut b, None)),
            ErrorCode::BadApiCallError
        );
        assert!(c.reset(&mut b).unwrap());
        assert_eq!(b.texture_mapping().unwrap().transform, Matrix4::IDENTITY);
    }

    #[test]
    fn an_axis_orients_the_transform() {
        let mut b = body();
        let mut m = TextureMapping::new(1);
        m.axis = Vector3::X;
        b.set_texture_mapping(Some(m));
        let c = b.texture_map_control().unwrap().unwrap();
        let t = c.transform(&b).unwrap();
        let (origin, x, y, z) = t.get_as_coordinate_system();
        // The frame (Y, Z, X) applied twice.
        assert_eq!((x, y, z), (Vector3::Z, Vector3::X, Vector3::Y));
        assert_eq!(origin, Point3::new(1.0, 2.0, 0.0));
    }

    #[test]
    fn an_occurrence_moves_the_texture_origin() {
        let (b, _) = with_mapping(1);
        let shift = Vector3::new(10.0, 0.0, 0.0);
        let occurrence = b
            .design()
            .add_occurrence(Matrix4::from_translation(shift))
            .unwrap();
        let c = b.texture_map_control_in(occurrence).unwrap().unwrap();
        // The origin goes through the occurrence (11, 2, 0) and the
        // translation of the oriented `O · B` (10, 0, 0) is added to it.
        assert_eq!(
            c.transform(&b).unwrap().translation(),
            Vector3::new(21.0, 2.0, 0.0)
        );
        // The unoriented form carries the mapped origin alone, so the setter
        // still inverts the getter.
        let mut b = b;
        let target = Matrix4::from_translation(Vector3::new(-3.0, 4.0, 1.0));
        assert!(c.set_transform(&mut b, Some(&target)).unwrap());
        assert!(c.transform(&b).unwrap().is_equal_to(&target));
    }

    #[test]
    fn best_fit_orients_a_wood_mapping_to_the_display_mesh() {
        let mut b = body();
        let mut wood = TextureMapping::new(6);
        wood.wood = Some(WoodMapping {
            origin: Point3::new(5.0, 5.0, 5.0),
            board_face_axis: Vector3::ZERO,
        });
        wood.transform = Matrix4::from_translation(Vector3::new(0.0, 1.0, 0.0));
        b.set_texture_mapping(Some(wood));
        b.set_texture_uvw_axes(Matrix4::from_coordinate_system(
            Point3::ORIGIN,
            Vector3::Y,
            Vector3::Z,
            Vector3::X,
        ));
        let c = b.texture_map_control().unwrap().unwrap();
        // A wood mapping's origin comes from the wood record.
        assert_eq!(
            c.transform(&b).unwrap().translation(),
            Vector3::new(5.0, 6.0, 5.0)
        );
        assert!(c.best_fit(&mut b).unwrap());
        let m = b.texture_mapping().unwrap();
        assert_eq!(m.axis, Vector3::X);
        assert_eq!(m.transform, Matrix4::IDENTITY);
        assert_eq!(
            code(c.projected_texture_map_type(&b)),
            ErrorCode::BadApiCallError
        );
        let other = body();
        assert_eq!(code(c.transform(&other)), ErrorCode::BadApiCallError);
    }
}
