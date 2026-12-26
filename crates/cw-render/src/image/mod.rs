//! Image features: canvases (an image on a plane) and decals (an image on faces).
//!
//! Both are timeline features of a component that never change geometry; each embeds a copy
//! of its image so `saveImage` works after the original file is gone. This module holds the
//! creation inputs, the feature records and their collections. Inserting the timeline item
//! and resolving faces, planes and occurrences belong to the design layer, reached through
//! [`ImageGeometryHost`].

pub mod canvas;
pub mod decal;
pub mod file;

pub use canvas::{Canvas, CanvasInput, Canvases, PlanarHost};
pub use decal::{Decal, DecalInput, Decals};
pub use file::{EmbeddedImage, ImageCodec, RasterFormat, image_info, is_valid_image_file};

use cw_math::{Point3, Vector3};

use crate::host::{EntityRef, OccurrencePath};

/// A plane with its in-plane axes (unit vectors) in model space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneFrame {
    /// Origin (cm).
    pub origin: Point3,
    /// In-plane X axis.
    pub x_axis: Vector3,
    /// In-plane Y axis.
    pub y_axis: Vector3,
    /// Normal.
    pub normal: Vector3,
}

/// The modeller's absolute resolution (cm): how far a point may lie from a face and still
/// be on it.
pub const FACE_POINT_TOLERANCE: f64 = 1e-6;

/// A face's frame at a point, as [`ImageGeometryHost::face_frame_at`] gives it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceFrame {
    /// Unit normal.
    pub normal: Vector3,
    /// Unit first-parameter direction, or zero.
    pub u_direction: Vector3,
}

/// What image features need from the design.
pub trait ImageGeometryHost {
    /// The plane of a planar face or construction plane; `None` when the entity is not
    /// planar or does not resolve.
    fn planar_entity_plane(&self, entity: &EntityRef) -> Option<PlaneFrame>;
    /// Whether the entity is a live B-Rep face.
    fn is_face(&self, entity: &EntityRef) -> bool;
    /// Whether a point lies on the face, within the modeller's absolute resolution
    /// [`FACE_POINT_TOLERANCE`].
    fn is_point_on_face(&self, face: &EntityRef, point: Point3) -> bool;
    /// The face's frame at a point on it: the unit surface normal there (reversed when the
    /// face is reversed on its surface) and the surface's unit first-parameter direction at
    /// the point's parameters (zero where it vanishes, also reversed for a reversed face);
    /// `None` when the surface cannot be evaluated there.
    fn face_frame_at(&self, face: &EntityRef, point: Point3) -> Option<FaceFrame>;
    /// The length of the diagonal of the face's bounding box; `None` when the box cannot be
    /// computed.
    fn face_box_diagonal(&self, face: &EntityRef) -> Option<f64>;
    /// Whether an occurrence path resolves.
    fn occurrence_valid(&self, path: &OccurrencePath) -> bool;
    /// Whether the design records history.
    fn is_parametric(&self) -> bool;
}

/// The name an image feature takes from its file: the file name after the last `/` or `\`,
/// cut at its last `.` (so `a.b.png` gives `a.b` and `.png` gives the empty name).
#[must_use]
pub fn image_base_name(image: &EmbeddedImage) -> String {
    let name = image
        .filename
        .rsplit(['/', '\\'])
        .next()
        .unwrap_or_default();
    match name.rfind('.') {
        Some(i) => name[..i].to_owned(),
        None => name.to_owned(),
    }
}

/// A name made unique among `taken`: `base` itself when free, else `base 1`, `base 2`, …
/// (compared exactly).
#[must_use]
pub fn unique_name<'a>(base: &str, taken: impl Iterator<Item = &'a str> + Clone) -> String {
    let mut candidate = base.to_owned();
    let mut n = 0_u32;
    while taken.clone().any(|t| t == candidate) {
        n += 1;
        candidate = format!("{base} {n}");
    }
    candidate
}
