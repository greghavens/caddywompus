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

/// Default length of an image axis, in cm per image pixel, for both canvases and decals
/// (`UNCERTAIN.md` U-IMG-1, U-IMG-3).
pub const DEFAULT_CM_PER_PIXEL: f64 = 0.01;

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

/// What image features need from the design.
pub trait ImageGeometryHost {
    /// The plane of a planar face or construction plane; `None` when the entity is not
    /// planar or does not resolve.
    fn planar_entity_plane(&self, entity: &EntityRef) -> Option<PlaneFrame>;
    /// Whether the entity is a live B-Rep face.
    fn is_face(&self, entity: &EntityRef) -> bool;
    /// The face's outward normal at a point on it; `None` when the point is not on it.
    fn face_normal_at(&self, face: &EntityRef, point: Point3) -> Option<Vector3>;
    /// Whether every face is connected to the first, directly or through the others.
    fn faces_connected(&self, faces: &[EntityRef]) -> bool;
    /// Whether an occurrence path resolves.
    fn occurrence_valid(&self, path: &OccurrencePath) -> bool;
    /// Whether the design records history.
    fn is_parametric(&self) -> bool;
}

/// The default name of an image feature: the image file's stem (`UNCERTAIN.md`
/// U-RND-IMG-NAME).
#[must_use]
pub fn default_feature_name(image: &EmbeddedImage) -> String {
    std::path::Path::new(&image.filename)
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default()
}
