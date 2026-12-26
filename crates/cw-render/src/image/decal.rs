//! Decals: an image applied to faces of a body.

use std::f64::consts::SQRT_2;
use std::path::PathBuf;

use cw_math::{Matrix4, Point3, Vector3};

use super::file::{EmbeddedImage, ImageCodec};
use super::{FaceFrame, ImageGeometryHost, image_base_name};
use crate::error::{ApiError, ApiResult};
use crate::host::{EntityRef, OccurrencePath};

/// The vector tolerance of the axis rules: `|cos|` of the angle between axes that must be
/// perpendicular, and the length at or below which a vector counts as zero.
pub const PERPENDICULAR_TOLERANCE: f64 = 1e-12;

/// The length above which a vector is normalised; shorter ones are left as they are.
const NORMALISE_THRESHOLD: f64 = 1e-12;

/// Clamps an opacity to 0..1 the way the setters compare: the value when `0 <= v`, else 0;
/// then that when `v <= 1`, else 1. NaN fails both comparisons and becomes 1.
fn clamp_opacity(v: f64) -> f64 {
    let low = if 0.0 <= v { v } else { 0.0 };
    if v <= 1.0 { low } else { 1.0 }
}

/// Divides a vector by its length when that is above [`NORMALISE_THRESHOLD`].
fn normalise(v: Vector3) -> Vector3 {
    let len = (v.y * v.y + v.x * v.x + v.z * v.z).sqrt();
    if NORMALISE_THRESHOLD < len {
        let k = 1.0 / len;
        Vector3::new(v.x * k, v.y * k, v.z * k)
    } else {
        v
    }
}

/// Whether two vectors are perpendicular: each normalised, then `|a · b|` at most
/// [`PERPENDICULAR_TOLERANCE`]. A zero vector is perpendicular to everything; a non-finite
/// one to nothing.
#[must_use]
pub fn is_perpendicular(a: Vector3, b: Vector3) -> bool {
    let (a, b) = (normalise(a), normalise(b));
    (b.y * a.y + b.x * a.x + b.z * a.z).abs() <= PERPENDICULAR_TOLERANCE
}

fn check_faces(
    host: &dyn ImageGeometryHost,
    faces: Option<&[EntityRef]>,
) -> ApiResult<Vec<EntityRef>> {
    let faces = faces
        .filter(|f| !f.is_empty())
        .ok_or_else(|| ApiError::bad_call("no faces were given"))?;
    if faces.iter().any(|f| !host.is_face(f)) {
        return Err(ApiError::bad_call("every entry must be a face"));
    }
    Ok(faces.to_vec())
}

fn axes(m: &Matrix4) -> (Point3, Vector3, Vector3, Vector3) {
    m.get_as_coordinate_system()
}

/// Checks the axis rules of a decal placement, in order: X and Y, X and Z, then Y and Z
/// must be perpendicular ([`is_perpendicular`]).
///
/// # Errors
/// Code 3 for the first pair that is not.
pub fn validate_decal_axes(m: &Matrix4) -> ApiResult<()> {
    let (_, x, y, z) = axes(m);
    if !is_perpendicular(x, y) {
        return Err(ApiError::bad_call("the X and Y axes must be perpendicular"));
    }
    if !is_perpendicular(x, z) {
        return Err(ApiError::bad_call("the X and Z axes must be perpendicular"));
    }
    if !is_perpendicular(y, z) {
        return Err(ApiError::bad_call("the Y and Z axes must be perpendicular"));
    }
    Ok(())
}

/// The arbitrary-axis rule: a vector perpendicular to `n`. `(−y, x, 0)` when `|x|` or `|y|`
/// is at least 1/64; otherwise `(z, 0, −x)`, falling back to `(−y, x, 0)` when that has
/// squared length at most 1e-24.
fn ortho_vector(n: Vector3) -> Vector3 {
    let a = Vector3::new(-n.y, n.x, 0.0);
    if 0.015625 <= n.x.abs() || 0.015625 <= n.y.abs() {
        return a;
    }
    let b = Vector3::new(n.z, 0.0, -n.x);
    let (bx, bz) = (n.z - 0.0, -n.x - 0.0);
    if bx * bx + 0.0 + bz * bz <= 1e-24 {
        a
    } else {
        b
    }
}

/// The placement a decal gets from a point on a face, in order:
/// 1. Z is the face normal at the point, X the surface's first-parameter direction there
///    and Y = Z × X. When X has zero length, X and Y are the axes of the plane through the
///    point with that normal: X the normalised [`ortho_vector`] of the normal, Y the
///    normalised normal × X.
/// 2. When the face box is known, X and Y are scaled by a quarter of its diagonal.
/// 3. X and Y are scaled by the image aspect: with `r` = height / width (as displayed), the
///    longer side gets √2 and the shorter √2 times the ratio of the sides.
#[must_use]
pub fn default_decal_transform(
    point: Point3,
    frame: FaceFrame,
    face_box_diagonal: Option<f64>,
    (width, height): (u32, u32),
) -> Matrix4 {
    let z = frame.normal;
    let mut x = frame.u_direction;
    let mut y = z.cross(x);
    if (x.y * x.y + x.x * x.x + x.z * x.z).sqrt() <= PERPENDICULAR_TOLERANCE {
        x = normalise(normalise(ortho_vector(z)));
        y = normalise(z.cross(x));
    }
    if let Some(d) = face_box_diagonal {
        let s = d * 0.25;
        x = Vector3::new(s * x.x, s * x.y, s * x.z);
        y = Vector3::new(s * y.x, s * y.y, s * y.z);
    }
    let r = f64::from(height) / f64::from(width);
    let ax = if 1.0 < r { 1.0 / r } else { 1.0 } * SQRT_2;
    let ay = if 1.0 <= r { 1.0 } else { r } * SQRT_2;
    x = Vector3::new(ax * x.x, ax * x.y, ax * x.z);
    y = Vector3::new(ay * y.x, ay * y.y, ay * y.z);
    Matrix4::from_coordinate_system(point, x, y, z)
}

/// `DecalInput`.
#[derive(Clone, Debug, PartialEq)]
pub struct DecalInput {
    faces: Vec<EntityRef>,
    opacity: f64,
    /// `isChainFaces`.
    pub is_chain_faces: bool,
    image: EmbeddedImage,
    transform: Matrix4,
    /// `targetBaseFeature`.
    pub target_base_feature: Option<u64>,
    creation_occurrence: Option<OccurrencePath>,
}

impl DecalInput {
    /// `Decals.createInput(imageFilename, faces, point)`, checking in order: a missing file
    /// name, a missing or empty face list, the image, a first entry that is not a face, a
    /// point off the first face, then the whole face list. The point becomes the decal
    /// centre and the placement is [`default_decal_transform`].
    ///
    /// # Errors
    /// Code 3 for each refusal; code 2 when the surface cannot be evaluated at the point.
    pub fn new(
        host: &dyn ImageGeometryHost,
        image_filename: Option<&str>,
        faces: Option<&[EntityRef]>,
        point: Point3,
    ) -> ApiResult<Self> {
        let image_filename =
            image_filename.ok_or_else(|| ApiError::bad_call("the image file name is missing"))?;
        let given = faces
            .filter(|f| !f.is_empty())
            .ok_or_else(|| ApiError::bad_call("no faces were given"))?;
        let image = EmbeddedImage::load(Some(image_filename))?;
        let first = &given[0];
        if !host.is_face(first) {
            return Err(ApiError::bad_call("the first entry is not a face"));
        }
        if !host.is_point_on_face(first, point) {
            return Err(ApiError::bad_call("the point is not on the first face"));
        }
        let faces = check_faces(host, Some(given))?;
        let frame = host
            .face_frame_at(first, point)
            .ok_or_else(|| ApiError::internal("the face cannot be evaluated at the point"))?;
        let transform = default_decal_transform(
            point,
            frame,
            host.face_box_diagonal(first),
            image.display_size(),
        );
        Ok(Self {
            faces,
            opacity: 1.0,
            is_chain_faces: true,
            image,
            transform,
            target_base_feature: None,
            creation_occurrence: None,
        })
    }

    /// `faces`.
    #[must_use]
    pub fn faces(&self) -> &[EntityRef] {
        &self.faces
    }

    /// `faces` (set).
    ///
    /// # Errors
    /// Code 3 for a missing, empty or invalid list.
    pub fn set_faces(
        &mut self,
        host: &dyn ImageGeometryHost,
        faces: Option<&[EntityRef]>,
    ) -> ApiResult<bool> {
        self.faces = check_faces(host, faces)?;
        Ok(true)
    }

    /// `opacity`.
    #[must_use]
    pub const fn opacity(&self) -> f64 {
        self.opacity
    }

    /// `opacity` (set): clamped to 0..1, NaN reading as 1.
    pub fn set_opacity(&mut self, v: f64) -> bool {
        self.opacity = clamp_opacity(v);
        true
    }

    /// `imageFilename`.
    #[must_use]
    pub fn image_filename(&self) -> &str {
        &self.image.filename
    }

    /// `imageFilename` (set).
    ///
    /// # Errors
    /// Code 3 for an unusable image.
    pub fn set_image_filename(&mut self, v: Option<&str>) -> ApiResult<bool> {
        self.image = EmbeddedImage::load(v)?;
        Ok(true)
    }

    /// `transform`.
    #[must_use]
    pub const fn transform(&self) -> Matrix4 {
        self.transform
    }

    /// `transform` (set): any matrix is kept; the axis rules are checked by `add`.
    pub fn set_transform(&mut self, m: Matrix4) -> bool {
        self.transform = m;
        true
    }

    /// `creationOccurrence` (set).
    ///
    /// # Errors
    /// Code 3 for an occurrence that does not resolve.
    pub fn set_creation_occurrence(
        &mut self,
        host: &dyn ImageGeometryHost,
        v: Option<OccurrencePath>,
    ) -> ApiResult<bool> {
        if let Some(p) = &v
            && !host.occurrence_valid(p)
        {
            return Err(ApiError::bad_call("invalid occurrence"));
        }
        self.creation_occurrence = v;
        Ok(true)
    }

    /// `creationOccurrence`.
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<&OccurrencePath> {
        self.creation_occurrence.as_ref()
    }
}

/// Id of a decal.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct DecalId(pub u64);

/// A decal feature.
#[derive(Clone, Debug, PartialEq)]
pub struct Decal {
    id: DecalId,
    /// `name`.
    pub name: String,
    faces: Vec<EntityRef>,
    /// Stored as an f32.
    opacity: f32,
    chain: bool,
    image: EmbeddedImage,
    transform: Matrix4,
    /// `isLightBulbOn`.
    pub is_light_bulb_on: bool,
    /// `isDerived`.
    pub is_derived: bool,
    /// The base feature it was made in.
    pub base_feature: Option<u64>,
    /// The occurrence it was made in.
    pub creation_occurrence: Option<OccurrencePath>,
}

impl Decal {
    /// The id.
    #[must_use]
    pub const fn id(&self) -> DecalId {
        self.id
    }

    /// `faces`: the primary face only when chaining.
    #[must_use]
    pub fn faces(&self) -> &[EntityRef] {
        if self.chain {
            &self.faces[..1]
        } else {
            &self.faces
        }
    }

    /// `isChainFaces`.
    #[must_use]
    pub const fn is_chain_faces(&self) -> bool {
        self.chain
    }

    /// `opacity`.
    #[must_use]
    pub fn opacity(&self) -> f64 {
        f64::from(self.opacity)
    }

    /// `opacity` (set): clamped to 0..1, NaN reading as 1.
    pub fn set_opacity(&mut self, v: f64) -> bool {
        self.opacity = clamp_opacity(v) as f32;
        true
    }

    /// `transform`.
    #[must_use]
    pub const fn transform(&self) -> Matrix4 {
        self.transform
    }

    /// `isVisible`: own bulb, the Decals folder bulb and the occurrence's visibility.
    #[must_use]
    pub const fn is_visible(&self, folder_bulb_on: bool, occurrence_visible: bool) -> bool {
        self.is_light_bulb_on && folder_bulb_on && occurrence_visible
    }

    /// `imageFilename`.
    #[must_use]
    pub fn image_filename(&self) -> &str {
        &self.image.filename
    }

    /// `imageFilename` (set): on failure the old image stays.
    ///
    /// # Errors
    /// Code 3 for an unusable image.
    pub fn set_image_filename(&mut self, v: Option<&str>) -> ApiResult<bool> {
        self.image = EmbeddedImage::load(v)?;
        Ok(true)
    }

    /// `saveImage(filename)`.
    ///
    /// # Errors
    /// As [`EmbeddedImage::save`].
    pub fn save_image(&self, filename: &str, codec: Option<&dyn ImageCodec>) -> ApiResult<PathBuf> {
        self.image.save(filename, codec)
    }

    /// `redefine(position, faces, isChainFaces)`, checking in order: a missing or empty
    /// face list; with history, that the timeline is rolled to just before the decal; the
    /// axis rules ([`validate_decal_axes`]); a first entry that is a face; and the origin on
    /// that face.
    ///
    /// # Errors
    /// Code 3 when a rule fails; nothing changes then.
    pub fn redefine(
        &mut self,
        host: &dyn ImageGeometryHost,
        rolled_back_to_decal: bool,
        position: Matrix4,
        faces: Option<&[EntityRef]>,
        is_chain_faces: bool,
    ) -> ApiResult<bool> {
        let given = faces
            .filter(|f| !f.is_empty())
            .ok_or_else(|| ApiError::bad_call("no faces were given"))?;
        if host.is_parametric() && !rolled_back_to_decal {
            return Err(ApiError::bad_call(
                "roll the timeline back to just before the decal",
            ));
        }
        validate_decal_axes(&position)?;
        if !host.is_face(&given[0]) {
            return Err(ApiError::bad_call("the first entry is not a face"));
        }
        let (origin, _, _, _) = axes(&position);
        if !host.is_point_on_face(&given[0], origin) {
            return Err(ApiError::bad_call("the origin is not on the first face"));
        }
        self.faces = check_faces(host, Some(given))?;
        self.chain = is_chain_faces;
        self.transform = position;
        Ok(true)
    }
}

/// `BaseComponent.decals`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Decals {
    items: Vec<Decal>,
    next: u64,
}

impl Decals {
    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// `item(index)`.
    ///
    /// # Errors
    /// Code 3 for a bad index.
    pub fn item(&self, index: usize) -> ApiResult<&Decal> {
        self.items
            .get(index)
            .ok_or_else(|| ApiError::bad_call("decal index out of range"))
    }

    /// `itemByName(name)`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&Decal> {
        self.items.iter().find(|d| d.name == name)
    }

    /// One decal by id.
    ///
    /// # Errors
    /// Code 4 for a deleted decal.
    pub fn get_mut(&mut self, id: DecalId) -> ApiResult<&mut Decal> {
        self.items
            .iter_mut()
            .find(|d| d.id == id)
            .ok_or_else(|| ApiError::deleted("the decal no longer exists"))
    }

    /// `add(input)`: checks the axis rules ([`validate_decal_axes`]) and makes the decal; the
    /// caller inserts its timeline item at the marker.
    ///
    /// # Errors
    /// Code 3 when an axis rule fails.
    pub fn add(&mut self, input: &DecalInput) -> ApiResult<DecalId> {
        validate_decal_axes(&input.transform)?;
        self.next += 1;
        let id = DecalId(self.next);
        self.items.push(Decal {
            id,
            name: image_base_name(&input.image),
            faces: input.faces.clone(),
            opacity: input.opacity as f32,
            chain: input.is_chain_faces,
            image: input.image.clone(),
            transform: input.transform,
            is_light_bulb_on: true,
            is_derived: false,
            base_feature: input.target_base_feature,
            creation_occurrence: input.creation_occurrence.clone(),
        });
        Ok(id)
    }

    /// `deleteMe()`.
    ///
    /// # Errors
    /// Code 3 for a derived decal; code 4 for a deleted one.
    pub fn delete(&mut self, id: DecalId) -> ApiResult<bool> {
        let i = self
            .items
            .iter()
            .position(|d| d.id == id)
            .ok_or_else(|| ApiError::deleted("the decal no longer exists"))?;
        if self.items[i].is_derived {
            return Err(ApiError::bad_call("a derived decal cannot be deleted"));
        }
        self.items.remove(i);
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::super::canvas::tests::{Geo, image_file};
    use super::*;

    const GEO: Geo = Geo { parametric: true };

    #[test]
    fn input_rules_in_order() {
        let (dir, img) = image_file("decal-input");
        let on = Point3::new(1.0, 2.0, 5.0);
        let face1 = [EntityRef::Face(1)];
        assert!(DecalInput::new(&GEO, None, Some(&face1), on).is_err());
        assert!(DecalInput::new(&GEO, Some(&img), Some(&[]), on).is_err());
        assert!(DecalInput::new(&GEO, Some(&img), None, on).is_err());
        assert!(DecalInput::new(&GEO, Some(&img), Some(&[EntityRef::Edge(1)]), on).is_err());
        assert!(DecalInput::new(&GEO, Some(&img), Some(&face1), Point3::ORIGIN).is_err());
        let near = Point3::new(1.0, 2.0, 5.0 + 5e-7);
        assert!(DecalInput::new(&GEO, Some(&img), Some(&face1), near).is_ok());
        let mixed = [EntityRef::Face(1), EntityRef::Edge(4)];
        assert!(DecalInput::new(&GEO, Some(&img), Some(&mixed), on).is_err());
        let mut i = DecalInput::new(&GEO, Some(&img), Some(&face1), on).unwrap();
        assert_eq!(i.opacity(), 1.0);
        assert!(i.is_chain_faces);
        assert!(i.set_opacity(3.0));
        assert_eq!(i.opacity(), 1.0);
        assert!(i.set_opacity(-3.0));
        assert_eq!(i.opacity(), 0.0);
        assert!(i.set_opacity(f64::NAN));
        assert_eq!(i.opacity(), 1.0);
        let skew = Matrix4::from_coordinate_system(
            on,
            Vector3::X,
            Vector3::new(1.0, 1.0, 0.0),
            Vector3::Z,
        );
        assert!(i.set_transform(skew));
        assert_eq!(i.transform(), skew);
        assert!(i.set_faces(&GEO, None).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn default_placement_follows_the_surface_box_and_aspect() {
        // A 200 × 100 image: r = 0.5, so X gets √2 and Y √2 / 2.
        let (dir, img) = image_file("decal-default");
        let on = Point3::new(1.0, 2.0, 5.0);
        let i = DecalInput::new(&GEO, Some(&img), Some(&[EntityRef::Face(1)]), on).unwrap();
        let (o, x, y, z) = i.transform().get_as_coordinate_system();
        assert_eq!(o, on);
        assert_eq!(z, Vector3::Z);
        // Face 1: box diagonal 8, so a quarter is 2.
        assert_eq!(x, Vector3::new(2.0 * SQRT_2, 0.0, 0.0));
        assert_eq!(y, Vector3::new(0.0, 2.0 * (0.5 * SQRT_2), 0.0));
        // Face 2: no surface direction, so the plane axes of the normal −X; no box.
        let p = Point3::new(0.0, 3.0, 1.0);
        let i = DecalInput::new(&GEO, Some(&img), Some(&[EntityRef::Face(2)]), p).unwrap();
        let (_, x, y, z) = i.transform().get_as_coordinate_system();
        assert_eq!(z, -Vector3::X);
        assert_eq!(x, Vector3::new(0.0, -SQRT_2, 0.0));
        assert_eq!(y, Vector3::new(0.0, 0.0, 0.5 * SQRT_2));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn aspect_and_plane_axes() {
        let frame = FaceFrame {
            normal: Vector3::Z,
            u_direction: Vector3::X,
        };
        let tall = default_decal_transform(Point3::ORIGIN, frame, None, (100, 400));
        let (_, x, y, _) = tall.get_as_coordinate_system();
        assert_eq!(x, Vector3::new((1.0 / 4.0) * SQRT_2, 0.0, 0.0));
        assert_eq!(y, Vector3::new(0.0, SQRT_2, 0.0));
        assert_eq!(
            ortho_vector(Vector3::new(0.01, 0.01, 1.0)),
            Vector3::new(1.0, 0.0, -0.01)
        );
        assert_eq!(
            ortho_vector(Vector3::new(0.0, 0.02, 1.0)),
            Vector3::new(-0.02, 0.0, 0.0)
        );
        assert_eq!(ortho_vector(Vector3::ZERO), Vector3::new(-0.0, 0.0, 0.0));
    }

    #[test]
    fn axis_rules() {
        let on = Point3::new(1.0, 2.0, 5.0);
        let ok = Matrix4::from_coordinate_system(on, Vector3::X, Vector3::Y, Vector3::Z);
        assert!(validate_decal_axes(&ok).is_ok());
        let zero = Matrix4::from_coordinate_system(on, Vector3::ZERO, Vector3::Y, Vector3::Z);
        assert!(validate_decal_axes(&zero).is_ok());
        let tilted = Matrix4::from_coordinate_system(on, Vector3::X, Vector3::Z, -Vector3::Y);
        assert!(validate_decal_axes(&tilted).is_ok());
        let skew = Matrix4::from_coordinate_system(
            on,
            Vector3::X,
            Vector3::new(1.0, 1e-11, 0.0),
            Vector3::Z,
        );
        assert!(validate_decal_axes(&skew).is_err());
        let nan = Matrix4::from_coordinate_system(
            on,
            Vector3::new(f64::NAN, 0.0, 0.0),
            Vector3::Y,
            Vector3::Z,
        );
        assert!(validate_decal_axes(&nan).is_err());
        assert!(is_perpendicular(Vector3::X, Vector3::new(1e-13, 1.0, 0.0)));
        assert!(!is_perpendicular(Vector3::X, Vector3::new(1e-11, 1.0, 0.0)));
    }

    #[test]
    fn add_and_redefine() {
        let (dir, img) = image_file("decal-add");
        let on = Point3::new(1.0, 2.0, 5.0);
        let faces = [EntityRef::Face(1), EntityRef::Face(99)];
        let mut input = DecalInput::new(&GEO, Some(&img), Some(&faces), on).unwrap();
        let mut ds = Decals::default();
        input.set_transform(Matrix4::from_coordinate_system(
            on,
            Vector3::X,
            Vector3::new(1.0, 1.0, 0.0),
            Vector3::Z,
        ));
        assert!(ds.add(&input).is_err());
        // Neither the face normal nor connectivity is checked.
        let tilted = Matrix4::from_coordinate_system(on, Vector3::X, Vector3::Z, -Vector3::Y);
        input.set_transform(tilted);
        input.is_chain_faces = false;
        input.set_opacity(0.3);
        let id = ds.add(&input).unwrap();
        let d = ds.get_mut(id).unwrap();
        assert_eq!(d.faces(), &faces);
        assert_eq!(d.name, "logo");
        assert_eq!(d.opacity(), f64::from(0.3_f32));
        let moved = Matrix4::from_coordinate_system(
            Point3::new(3.0, 3.0, 5.0),
            Vector3::Y,
            -Vector3::X,
            Vector3::Z,
        );
        let face1 = [EntityRef::Face(1)];
        assert!(d.redefine(&GEO, true, moved, None, true).is_err());
        assert!(d.redefine(&GEO, false, moved, Some(&face1), true).is_err());
        let skew = Matrix4::from_coordinate_system(
            on,
            Vector3::X,
            Vector3::new(1.0, 1.0, 0.0),
            Vector3::Z,
        );
        assert!(d.redefine(&GEO, true, skew, Some(&face1), true).is_err());
        assert!(
            d.redefine(&GEO, true, moved, Some(&[EntityRef::Edge(1)]), true)
                .is_err()
        );
        let off =
            Matrix4::from_coordinate_system(Point3::ORIGIN, Vector3::Y, -Vector3::X, Vector3::Z);
        assert!(d.redefine(&GEO, true, off, Some(&face1), true).is_err());
        let two = [EntityRef::Face(1), EntityRef::Face(2)];
        assert!(d.redefine(&GEO, true, tilted, Some(&two), false).unwrap());
        assert_eq!(d.faces().len(), 2);
        assert!(!d.is_chain_faces());
        assert_eq!(d.transform(), tilted);
        let direct = Geo { parametric: false };
        assert!(
            d.redefine(&direct, false, moved, Some(&face1), true)
                .unwrap()
        );
        assert_eq!(d.faces(), &face1);
        assert!(d.set_opacity(f64::NAN));
        assert_eq!(d.opacity(), 1.0);
        ds.delete(id).unwrap();
        assert_eq!(ds.count(), 0);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
