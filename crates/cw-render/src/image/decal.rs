//! Decals: an image applied to faces of a body.

use std::path::PathBuf;

use cw_math::{Matrix4, Point3, Vector3};

use super::file::{EmbeddedImage, ImageCodec};
use super::{DEFAULT_CM_PER_PIXEL, ImageGeometryHost, default_feature_name};
use crate::error::{ApiError, ApiResult};
use crate::host::{EntityRef, OccurrencePath};

/// Tolerance of the axis rules of decal placements: `1 − cos` of the angle between the Z
/// axis and the face normal, and `|cos|` between axes that must be perpendicular
/// (`UNCERTAIN.md` U-IMG-4).
pub const DECAL_AXIS_TOLERANCE: f64 = 1e-6;

fn clamp_opacity(v: f64) -> ApiResult<f64> {
    if v.is_nan() {
        return Err(ApiError::bad_call("the opacity is not a number"));
    }
    Ok(v.clamp(0.0, 1.0))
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

/// Checks the axis rules of a decal placement: finite, non-zero X, Y and Z, each pair
/// perpendicular.
///
/// # Errors
/// Code 3 otherwise.
pub fn validate_decal_axes(m: &Matrix4) -> ApiResult<()> {
    if m.m.iter().flatten().any(|v| !v.is_finite()) {
        return Err(ApiError::bad_call("invalid transform"));
    }
    let (_, x, y, z) = axes(m);
    let (Some(xn), Some(yn), Some(zn)) =
        (x.try_normalized(), y.try_normalized(), z.try_normalized())
    else {
        return Err(ApiError::bad_call("the decal axes must not be zero"));
    };
    if xn.dot(yn).abs() > DECAL_AXIS_TOLERANCE
        || xn.dot(zn).abs() > DECAL_AXIS_TOLERANCE
        || yn.dot(zn).abs() > DECAL_AXIS_TOLERANCE
    {
        return Err(ApiError::bad_call("the decal axes must be perpendicular"));
    }
    Ok(())
}

/// The placement a decal gets from a point and the face normal there: origin at the point,
/// Z along the normal, X the model X axis projected into the face's tangent plane (the
/// model Y axis when X is along the normal), Y = Z × X; X and Y scaled to
/// [`DEFAULT_CM_PER_PIXEL`] (`UNCERTAIN.md` U-IMG-3).
#[must_use]
pub fn default_decal_transform(point: Point3, normal: Vector3) -> Matrix4 {
    let z = normal.try_normalized().unwrap_or(Vector3::Z);
    let project = |v: Vector3| (v - z * v.dot(z)).try_normalized();
    let x = project(Vector3::X)
        .filter(|_| Vector3::X.dot(z).abs() < 1.0 - DECAL_AXIS_TOLERANCE)
        .or_else(|| project(Vector3::Y))
        .unwrap_or(Vector3::X);
    let y = z.cross(x);
    Matrix4::from_coordinate_system(point, x * DEFAULT_CM_PER_PIXEL, y * DEFAULT_CM_PER_PIXEL, z)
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
    /// `Decals.createInput(imageFilename, faces, point)`: the point must lie on the first
    /// face and becomes the decal centre.
    ///
    /// # Errors
    /// Code 3 for an unusable image, missing or non-face entries, or a point off the first
    /// face.
    pub fn new(
        host: &dyn ImageGeometryHost,
        image_filename: Option<&str>,
        faces: Option<&[EntityRef]>,
        point: Point3,
    ) -> ApiResult<Self> {
        let image = EmbeddedImage::load(image_filename)?;
        let faces = check_faces(host, faces)?;
        let normal = host
            .face_normal_at(&faces[0], point)
            .ok_or_else(|| ApiError::bad_call("the point is not on the first face"))?;
        Ok(Self {
            faces,
            opacity: 1.0,
            is_chain_faces: true,
            image,
            transform: default_decal_transform(point, normal),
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

    /// `opacity` (set): clamped to 0..1 (`UNCERTAIN.md` U-RND-IMG-NAN for NaN).
    ///
    /// # Errors
    /// Code 3 for NaN.
    pub fn set_opacity(&mut self, v: f64) -> ApiResult<bool> {
        self.opacity = clamp_opacity(v)?;
        Ok(true)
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

    /// `transform` (set).
    ///
    /// # Errors
    /// Code 3 for zero or non-perpendicular axes.
    pub fn set_transform(&mut self, m: Matrix4) -> ApiResult<bool> {
        validate_decal_axes(&m)?;
        self.transform = m;
        Ok(true)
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
    opacity: f64,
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

fn check_placement(
    host: &dyn ImageGeometryHost,
    faces: &[EntityRef],
    chain: bool,
    m: &Matrix4,
) -> ApiResult<()> {
    validate_decal_axes(m)?;
    let (origin, _, _, z) = axes(m);
    let normal = host
        .face_normal_at(&faces[0], origin)
        .and_then(|n| n.try_normalized())
        .ok_or_else(|| ApiError::bad_call("the origin is not on the first face"))?;
    let zn = z.try_normalized().unwrap_or(Vector3::ZERO);
    if 1.0 - zn.dot(normal) > DECAL_AXIS_TOLERANCE {
        return Err(ApiError::bad_call("the Z axis must follow the face normal"));
    }
    if !chain && !host.faces_connected(faces) {
        return Err(ApiError::bad_call(
            "the faces must be connected to the first face",
        ));
    }
    Ok(())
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
    pub const fn opacity(&self) -> f64 {
        self.opacity
    }

    /// `opacity` (set): clamped to 0..1.
    ///
    /// # Errors
    /// Code 3 for NaN.
    pub fn set_opacity(&mut self, v: f64) -> ApiResult<bool> {
        self.opacity = clamp_opacity(v)?;
        Ok(true)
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

    /// `imageFilename` (set): on failure the old image stays (`UNCERTAIN.md` U-IMG-7).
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

    /// `redefine(position, faces, isChainFaces)`: the timeline must be rolled to just
    /// before the decal; the origin must lie on the first face, Z must follow the face
    /// normal, the axes must be perpendicular, and without chaining the faces must be
    /// connected.
    ///
    /// # Errors
    /// Code 3 when not rolled back or when a rule fails; nothing changes then.
    pub fn redefine(
        &mut self,
        host: &dyn ImageGeometryHost,
        rolled_back_to_decal: bool,
        position: Matrix4,
        faces: Option<&[EntityRef]>,
        is_chain_faces: bool,
    ) -> ApiResult<bool> {
        if !rolled_back_to_decal {
            return Err(ApiError::bad_call(
                "roll the timeline back to just before the decal",
            ));
        }
        let faces = check_faces(host, faces)?;
        check_placement(host, &faces, is_chain_faces, &position)?;
        self.faces = faces;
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

    /// `add(input)`: checks the placement against the faces and makes the decal; the caller
    /// inserts its timeline item at the marker.
    ///
    /// # Errors
    /// Code 3 when the placement or the face set is not usable.
    pub fn add(&mut self, host: &dyn ImageGeometryHost, input: &DecalInput) -> ApiResult<DecalId> {
        check_placement(host, &input.faces, input.is_chain_faces, &input.transform)?;
        self.next += 1;
        let id = DecalId(self.next);
        self.items.push(Decal {
            id,
            name: default_feature_name(&input.image),
            faces: input.faces.clone(),
            opacity: input.opacity,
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
    fn input_rules() {
        let (dir, img) = image_file("decal-input");
        let on = Point3::new(1.0, 2.0, 5.0);
        assert!(DecalInput::new(&GEO, Some(&img), Some(&[]), on).is_err());
        assert!(DecalInput::new(&GEO, Some(&img), Some(&[EntityRef::Edge(1)]), on).is_err());
        assert!(
            DecalInput::new(
                &GEO,
                Some(&img),
                Some(&[EntityRef::Face(1)]),
                Point3::ORIGIN
            )
            .is_err()
        );
        let mut i = DecalInput::new(&GEO, Some(&img), Some(&[EntityRef::Face(1)]), on).unwrap();
        assert_eq!(i.opacity(), 1.0);
        assert!(i.is_chain_faces);
        i.set_opacity(3.0).unwrap();
        assert_eq!(i.opacity(), 1.0);
        i.set_opacity(-3.0).unwrap();
        assert_eq!(i.opacity(), 0.0);
        let (o, x, y, z) = i.transform().get_as_coordinate_system();
        assert_eq!(o, on);
        assert_eq!(z, Vector3::Z);
        assert!((x - Vector3::X * DEFAULT_CM_PER_PIXEL).length() < 1e-15);
        assert!((y - Vector3::Y * DEFAULT_CM_PER_PIXEL).length() < 1e-15);
        let skew = Matrix4::from_coordinate_system(
            on,
            Vector3::X,
            Vector3::new(1.0, 1.0, 0.0),
            Vector3::Z,
        );
        assert!(i.set_transform(skew).is_err());
        assert!(i.set_faces(&GEO, None).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn add_and_redefine() {
        let (dir, img) = image_file("decal-add");
        let on = Point3::new(1.0, 2.0, 5.0);
        let mut input = DecalInput::new(
            &GEO,
            Some(&img),
            Some(&[EntityRef::Face(1), EntityRef::Face(99)]),
            on,
        )
        .unwrap();
        let mut ds = Decals::default();
        input.is_chain_faces = false;
        assert!(ds.add(&GEO, &input).is_err());
        input.is_chain_faces = true;
        let id = ds.add(&GEO, &input).unwrap();
        let d = ds.get_mut(id).unwrap();
        assert_eq!(d.faces(), &[EntityRef::Face(1)]);
        assert_eq!(d.name, "logo");
        let tilted = Matrix4::from_coordinate_system(on, Vector3::X, Vector3::Z, -Vector3::Y);
        assert!(
            d.redefine(&GEO, true, tilted, Some(&[EntityRef::Face(1)]), true)
                .is_err()
        );
        let moved = Matrix4::from_coordinate_system(
            Point3::new(3.0, 3.0, 5.0),
            Vector3::Y,
            -Vector3::X,
            Vector3::Z,
        );
        assert!(
            d.redefine(&GEO, false, moved, Some(&[EntityRef::Face(1)]), true)
                .is_err()
        );
        let off =
            Matrix4::from_coordinate_system(Point3::ORIGIN, Vector3::Y, -Vector3::X, Vector3::Z);
        assert!(
            d.redefine(&GEO, true, off, Some(&[EntityRef::Face(1)]), true)
                .is_err()
        );
        d.redefine(
            &GEO,
            true,
            moved,
            Some(&[EntityRef::Face(1), EntityRef::Face(2)]),
            false,
        )
        .unwrap();
        assert_eq!(d.faces().len(), 2);
        assert!(!d.is_chain_faces());
        assert_eq!(d.transform(), moved);
        assert!(d.set_opacity(f64::NAN).is_err());
        ds.delete(id).unwrap();
        assert_eq!(ds.count(), 0);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn default_axes_and_tolerances() {
        // U-IMG-3, U-IMG-4, U-RND-IMG-NAN: default axis length, the axis tolerance, NaN refused.
        let m = default_decal_transform(Point3::ORIGIN, Vector3::X);
        let (_, x, y, z) = m.get_as_coordinate_system();
        assert_eq!(z, Vector3::X);
        assert!((x.length() - DEFAULT_CM_PER_PIXEL).abs() < 1e-15);
        assert!((y.length() - DEFAULT_CM_PER_PIXEL).abs() < 1e-15);
        assert_eq!(DECAL_AXIS_TOLERANCE, 1e-6);
        assert!(clamp_opacity(f64::NAN).is_err());
    }
}
