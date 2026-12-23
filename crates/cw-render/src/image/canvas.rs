//! Canvases: an image placed on a plane.

use std::path::PathBuf;

use cw_math::{Matrix3, Point2, Vector2};

use super::file::EmbeddedImage;
use super::{ImageGeometryHost, PlaneFrame, image_base_name, unique_name};
use crate::error::{ApiError, ApiResult};
use crate::host::{EntityRef, OccurrencePath};

/// What a canvas sits on.
#[derive(Clone, Debug, PartialEq)]
pub enum PlanarHost {
    /// A planar face or a construction plane.
    Entity(EntityRef),
    /// A plain plane (only in a direct-modeling design or inside a base feature).
    Plane(PlaneFrame),
}

/// The vector tolerance of the perpendicular-axes rule: `|cos|` of the angle between the
/// axes.
pub const AXIS_PERPENDICULAR_TOLERANCE: f64 = 1e-12;

/// The length above which a vector is normalised; shorter ones are left as they are.
const NORMALISE_THRESHOLD: f64 = 1e-12;

fn resolve_plane(
    host: &dyn ImageGeometryHost,
    planar: &PlanarHost,
    in_base_feature: bool,
) -> ApiResult<PlaneFrame> {
    match planar {
        PlanarHost::Entity(e) => host
            .planar_entity_plane(e)
            .ok_or_else(|| ApiError::bad_call("the entity is not planar")),
        PlanarHost::Plane(p) => {
            if host.is_parametric() && !in_base_feature {
                Err(ApiError::bad_call(
                    "a plain plane is only accepted in a direct design or a base feature",
                ))
            } else {
                Ok(*p)
            }
        }
    }
}

fn normalise2(v: Vector2) -> Vector2 {
    let len = (v.x * v.x + v.y * v.y).sqrt();
    if NORMALISE_THRESHOLD < len {
        let k = 1.0 / len;
        Vector2::new(v.x * k, v.y * k)
    } else {
        v
    }
}

/// Checks a canvas transform: its X and Y columns, each normalised, must have `|x · y|` at
/// most [`AXIS_PERPENDICULAR_TOLERANCE`]. A zero axis passes; a non-finite one fails.
///
/// # Errors
/// Code 3 otherwise.
pub fn validate_canvas_transform(m: &Matrix3) -> ApiResult<()> {
    let x = normalise2(Vector2::new(m.m[0][0], m.m[1][0]));
    let y = normalise2(Vector2::new(m.m[0][1], m.m[1][1]));
    if (y.y * x.y + y.x * x.x).abs() <= AXIS_PERPENDICULAR_TOLERANCE {
        Ok(())
    } else {
        Err(ApiError::bad_call("the X and Y axes must be perpendicular"))
    }
}

/// Mirrors a placement along one axis column while keeping the image where it is: the
/// position moves by that axis, then the axis is negated.
fn flip_column(m: &mut Matrix3, col: usize) {
    m.m[0][2] += m.m[0][col];
    m.m[1][2] += m.m[1][col];
    m.m[0][col] *= -1.0;
    m.m[1][col] *= -1.0;
}

/// The default canvas transform for an image of the given displayed size: it maps the unit
/// image square onto a frame centred on the plane origin whose longer side is 1 cm. With
/// `a` = height / width in f32, the frame is `s` × `s·a` with `s` = min(1 / a, 1); the
/// position is the frame's lower-left corner.
#[must_use]
pub fn default_canvas_transform((width, height): (u32, u32)) -> Matrix3 {
    #[allow(clippy::cast_precision_loss)]
    let a = height as f32 / width as f32;
    let fh = 1.0_f32 * a;
    let r = 1.0_f32 / fh;
    let s = if r <= 1.0 { r } else { 1.0 };
    let (w, h) = (f64::from(s * 1.0), f64::from(s * fh));
    Matrix3::from_coordinate_system(
        Point2::new(w * -0.5, h * -0.5),
        Vector2::new(w, 0.0),
        Vector2::new(0.0, h),
    )
}

/// `CanvasInput`.
#[derive(Clone, Debug, PartialEq)]
pub struct CanvasInput {
    planar: PlanarHost,
    plane: PlaneFrame,
    opacity: i32,
    /// `isDisplayedThrough`.
    pub is_displayed_through: bool,
    /// `isSelectable`.
    pub is_selectable: bool,
    /// `isRenderable`.
    pub is_renderable: bool,
    image: EmbeddedImage,
    /// The frame made from the image when the input was created.
    frame: Matrix3,
    /// The transform set on the input, if any.
    explicit: Option<Matrix3>,
    /// `targetBaseFeature`: the id of the base feature to create in.
    pub target_base_feature: Option<u64>,
    creation_occurrence: Option<OccurrencePath>,
}

impl CanvasInput {
    /// `Canvases.createInput(imageFilename, planarEntity)`.
    ///
    /// # Errors
    /// Code 3 for an unusable image or a missing or non-planar host.
    pub fn new(
        host: &dyn ImageGeometryHost,
        image_filename: Option<&str>,
        planar: Option<PlanarHost>,
    ) -> ApiResult<Self> {
        let image = EmbeddedImage::load(image_filename)?;
        let planar = planar.ok_or_else(|| ApiError::bad_call("the planar entity is missing"))?;
        let plane = resolve_plane(host, &planar, false)?;
        let frame = default_canvas_transform(image.display_size());
        Ok(Self {
            planar,
            plane,
            opacity: 50,
            is_displayed_through: true,
            is_selectable: false,
            is_renderable: false,
            image,
            frame,
            explicit: None,
            target_base_feature: None,
            creation_occurrence: None,
        })
    }

    /// `opacity` (0..100).
    #[must_use]
    pub const fn opacity(&self) -> i32 {
        self.opacity
    }

    /// `opacity` (set): the value is read as unsigned, so 0..=100 is accepted and anything
    /// else (negative values included) is refused and not stored.
    ///
    /// # Errors
    /// Code 3 outside 0..100.
    pub fn set_opacity(&mut self, v: i32) -> ApiResult<bool> {
        if v as u32 > 100 {
            return Err(ApiError::bad_call("the opacity must be between 0 and 100"));
        }
        self.opacity = v;
        Ok(true)
    }

    /// `imageFilename`.
    #[must_use]
    pub fn image_filename(&self) -> &str {
        &self.image.filename
    }

    /// `imageFilename` (set): all checks run now.
    ///
    /// # Errors
    /// Code 3 for an unusable image.
    pub fn set_image_filename(&mut self, v: Option<&str>) -> ApiResult<bool> {
        self.image = EmbeddedImage::load(v)?;
        Ok(true)
    }

    /// The image that will be embedded.
    #[must_use]
    pub const fn image(&self) -> &EmbeddedImage {
        &self.image
    }

    /// `planarEntity`.
    #[must_use]
    pub const fn planar_entity(&self) -> &PlanarHost {
        &self.planar
    }

    /// `planarEntity` (set).
    ///
    /// # Errors
    /// Code 3 for a missing or non-planar host.
    pub fn set_planar_entity(
        &mut self,
        host: &dyn ImageGeometryHost,
        v: Option<PlanarHost>,
    ) -> ApiResult<bool> {
        let v = v.ok_or_else(|| ApiError::bad_call("the planar entity is missing"))?;
        self.plane = resolve_plane(host, &v, self.target_base_feature.is_some())?;
        self.planar = v;
        Ok(true)
    }

    /// `plane`: the plane of the planar entity.
    #[must_use]
    pub const fn plane(&self) -> PlaneFrame {
        self.plane
    }

    /// `transform`: the transform set on the input, else the frame made from the image when
    /// the input was created. It maps the unit image square into plane parameter space:
    /// axes in columns 0 and 1, the lower-left corner in column 2.
    #[must_use]
    pub fn transform(&self) -> Matrix3 {
        self.explicit.unwrap_or(self.frame)
    }

    /// `transform` (set): any matrix is kept.
    pub fn set_transform(&mut self, m: Matrix3) -> bool {
        self.explicit = Some(m);
        true
    }

    /// `flipHorizontal()`: mirrors the set transform, or else the frame, along X.
    pub fn flip_horizontal(&mut self) -> bool {
        flip_column(self.explicit.as_mut().unwrap_or(&mut self.frame), 0);
        true
    }

    /// `flipVertical()`: mirrors the set transform, or else the frame, along Y.
    pub fn flip_vertical(&mut self) -> bool {
        flip_column(self.explicit.as_mut().unwrap_or(&mut self.frame), 1);
        true
    }

    /// `creationOccurrence`.
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<&OccurrencePath> {
        self.creation_occurrence.as_ref()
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
}

/// Id of a canvas.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct CanvasId(pub u64);

/// A canvas feature.
#[derive(Clone, Debug, PartialEq)]
pub struct Canvas {
    id: CanvasId,
    /// `name`.
    pub name: String,
    planar: PlanarHost,
    plane: PlaneFrame,
    opacity: f32,
    /// `isDisplayedThrough`.
    pub is_displayed_through: bool,
    /// `isSelectable`.
    pub is_selectable: bool,
    /// `isRenderable`.
    pub is_renderable: bool,
    image: EmbeddedImage,
    transform: Matrix3,
    /// `isLightBulbOn`.
    pub is_light_bulb_on: bool,
    /// `isDerived`.
    pub is_derived: bool,
    /// The base feature it was made in.
    pub base_feature: Option<u64>,
    /// The occurrence it was made in.
    pub creation_occurrence: Option<OccurrencePath>,
}

impl Canvas {
    /// The id.
    #[must_use]
    pub const fn id(&self) -> CanvasId {
        self.id
    }

    /// `opacity` (percent), from the stored fraction.
    #[must_use]
    pub fn opacity(&self) -> i32 {
        (f64::from(self.opacity) * 100.0).round() as i32
    }

    /// `opacity` (set): no range check; an unchanged value does nothing; otherwise the
    /// value / 100 is stored as a 32-bit float (`UNCERTAIN.md` U-IMG-1 note on range).
    pub fn set_opacity(&mut self, v: i32) -> bool {
        if v != self.opacity() {
            self.opacity = (f64::from(v) / 100.0) as f32;
        }
        true
    }

    /// The stored opacity fraction.
    #[must_use]
    pub fn opacity_fraction(&self) -> f64 {
        f64::from(self.opacity)
    }

    /// `isVisible`: own bulb, the Canvases folder bulb and the occurrence's visibility.
    #[must_use]
    pub const fn is_visible(&self, folder_bulb_on: bool, occurrence_visible: bool) -> bool {
        self.is_light_bulb_on && folder_bulb_on && occurrence_visible
    }

    /// `imageFilename`: the name used when the image was embedded.
    #[must_use]
    pub fn image_filename(&self) -> &str {
        &self.image.filename
    }

    /// `imageFilename` (set): replaces and re-embeds the image; on failure the old image
    /// and name stay (`UNCERTAIN.md` U-IMG-7).
    ///
    /// # Errors
    /// Code 3 for an unusable image.
    pub fn set_image_filename(&mut self, v: Option<&str>) -> ApiResult<bool> {
        self.image = EmbeddedImage::load(v)?;
        Ok(true)
    }

    /// The embedded image.
    #[must_use]
    pub const fn image(&self) -> &EmbeddedImage {
        &self.image
    }

    /// `saveImage(filename)`: copies the original image file.
    ///
    /// # Errors
    /// As [`EmbeddedImage::copy_to`].
    pub fn save_image(&self, filename: &str) -> ApiResult<PathBuf> {
        self.image.copy_to(filename)
    }

    /// `planarEntity`.
    #[must_use]
    pub const fn planar_entity(&self) -> &PlanarHost {
        &self.planar
    }

    /// `planarEntity` (set): re-hosts the canvas.
    ///
    /// # Errors
    /// Code 3 for a missing or non-planar host.
    pub fn set_planar_entity(
        &mut self,
        host: &dyn ImageGeometryHost,
        v: Option<PlanarHost>,
    ) -> ApiResult<bool> {
        let v = v.ok_or_else(|| ApiError::bad_call("the planar entity is missing"))?;
        self.plane = resolve_plane(host, &v, self.base_feature.is_some())?;
        self.planar = v;
        Ok(true)
    }

    /// `plane`.
    #[must_use]
    pub const fn plane(&self) -> PlaneFrame {
        self.plane
    }

    /// `transform`: maps the unit image square into the plane's parameter space, as the
    /// input's does.
    #[must_use]
    pub const fn transform(&self) -> Matrix3 {
        self.transform
    }

    /// `transform` (set): the same matrix again changes nothing; otherwise the axes must be
    /// perpendicular ([`validate_canvas_transform`]).
    ///
    /// # Errors
    /// Code 3 for axes that are not perpendicular.
    pub fn set_transform(&mut self, m: Matrix3) -> ApiResult<bool> {
        if m == self.transform {
            return Ok(true);
        }
        validate_canvas_transform(&m)?;
        self.transform = m;
        Ok(true)
    }

    /// `flipHorizontal()`: mirrors the image along X in place.
    pub fn flip_horizontal(&mut self) -> bool {
        flip_column(&mut self.transform, 0);
        true
    }

    /// `flipVertical()`: mirrors the image along Y in place.
    pub fn flip_vertical(&mut self) -> bool {
        flip_column(&mut self.transform, 1);
        true
    }

    /// The model-space corners of the image (lower left, lower right, upper right, upper
    /// left): the images of the unit square's corners under the transform, on the plane.
    #[must_use]
    pub fn corners(&self) -> [cw_math::Point3; 4] {
        [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(u, v)| {
            let p = self.transform.transform_point(Point2::new(u, v));
            self.plane.origin + self.plane.x_axis * p.x + self.plane.y_axis * p.y
        })
    }
}

/// `BaseComponent.canvases`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Canvases {
    items: Vec<Canvas>,
    next: u64,
}

impl Canvases {
    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// `item(index)`.
    ///
    /// # Errors
    /// Code 3 for a bad index.
    pub fn item(&self, index: usize) -> ApiResult<&Canvas> {
        self.items
            .get(index)
            .ok_or_else(|| ApiError::bad_call("canvas index out of range"))
    }

    /// `itemByName(name)`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&Canvas> {
        self.items.iter().find(|c| c.name == name)
    }

    /// One canvas by id.
    ///
    /// # Errors
    /// Code 4 for a deleted canvas.
    pub fn get_mut(&mut self, id: CanvasId) -> ApiResult<&mut Canvas> {
        self.items
            .iter_mut()
            .find(|c| c.id == id)
            .ok_or_else(|| ApiError::deleted("the canvas no longer exists"))
    }

    /// `add(input)`: makes the canvas, named after its image file ([`image_base_name`], or
    /// `Canvas` when that is empty) made unique among the other canvases; the caller inserts
    /// its timeline item at the marker.
    pub fn add(&mut self, input: &CanvasInput) -> CanvasId {
        let base = image_base_name(&input.image);
        let base = if base.is_empty() {
            "Canvas".to_owned()
        } else {
            base
        };
        let name = unique_name(&base, self.items.iter().map(|c| c.name.as_str()));
        self.next += 1;
        let id = CanvasId(self.next);
        self.items.push(Canvas {
            id,
            name,
            planar: input.planar.clone(),
            plane: input.plane,
            opacity: (f64::from(input.opacity) / 100.0) as f32,
            is_displayed_through: input.is_displayed_through,
            is_selectable: input.is_selectable,
            is_renderable: input.is_renderable,
            image: input.image.clone(),
            transform: input
                .explicit
                .unwrap_or_else(|| default_canvas_transform(input.image.display_size())),
            is_light_bulb_on: true,
            is_derived: false,
            base_feature: input.target_base_feature,
            creation_occurrence: input.creation_occurrence.clone(),
        });
        id
    }

    /// `deleteMe()`.
    ///
    /// # Errors
    /// Code 3 for a derived canvas; code 4 for a deleted one.
    pub fn delete(&mut self, id: CanvasId) -> ApiResult<bool> {
        let i = self
            .items
            .iter()
            .position(|c| c.id == id)
            .ok_or_else(|| ApiError::deleted("the canvas no longer exists"))?;
        if self.items[i].is_derived {
            return Err(ApiError::bad_call("a derived canvas cannot be deleted"));
        }
        self.items.remove(i);
        Ok(true)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::super::file::png_header;
    use super::*;
    use cw_math::{Point3, Vector3};

    pub(crate) struct Geo {
        pub parametric: bool,
    }
    impl ImageGeometryHost for Geo {
        fn planar_entity_plane(&self, e: &EntityRef) -> Option<PlaneFrame> {
            matches!(e, EntityRef::Face(1) | EntityRef::ConstructionPlane(_)).then_some(
                PlaneFrame {
                    origin: Point3::new(0.0, 0.0, 5.0),
                    x_axis: Vector3::X,
                    y_axis: Vector3::Y,
                    normal: Vector3::Z,
                },
            )
        }
        fn is_face(&self, e: &EntityRef) -> bool {
            matches!(e, EntityRef::Face(_))
        }
        /// Face 1 is the plane z = 5; face 2 is the plane x = 0, reversed, whose surface
        /// has no first-parameter direction; other faces hold no points.
        fn is_point_on_face(&self, face: &EntityRef, p: Point3) -> bool {
            match face {
                EntityRef::Face(1) => (p.z - 5.0).abs() <= super::super::FACE_POINT_TOLERANCE,
                EntityRef::Face(2) => p.x.abs() <= super::super::FACE_POINT_TOLERANCE,
                _ => false,
            }
        }
        fn face_frame_at(&self, face: &EntityRef, _p: Point3) -> Option<super::super::FaceFrame> {
            match face {
                EntityRef::Face(1) => Some(super::super::FaceFrame {
                    normal: Vector3::Z,
                    u_direction: Vector3::X,
                }),
                EntityRef::Face(2) => Some(super::super::FaceFrame {
                    normal: -Vector3::X,
                    u_direction: Vector3::ZERO,
                }),
                _ => None,
            }
        }
        fn face_box_diagonal(&self, face: &EntityRef) -> Option<f64> {
            matches!(face, EntityRef::Face(1)).then_some(8.0)
        }
        fn occurrence_valid(&self, p: &OccurrencePath) -> bool {
            p.0.len() < 3
        }
        fn is_parametric(&self) -> bool {
            self.parametric
        }
    }

    pub(crate) fn image_file(tag: &str) -> (PathBuf, String) {
        let dir =
            std::env::temp_dir().join(format!("cw-render-canvas-{}-{tag}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let f = dir.join("logo.png");
        std::fs::write(&f, png_header(200, 100)).unwrap();
        let s = f.to_str().unwrap().to_owned();
        (dir, s)
    }

    #[test]
    fn input_defaults_and_rules() {
        let (dir, img) = image_file("input");
        let geo = Geo { parametric: true };
        assert!(CanvasInput::new(&geo, Some(&img), None).is_err());
        assert!(
            CanvasInput::new(
                &geo,
                Some(&img),
                Some(PlanarHost::Entity(EntityRef::Face(2)))
            )
            .is_err()
        );
        let frame = geo.planar_entity_plane(&EntityRef::Face(1)).unwrap();
        assert!(CanvasInput::new(&geo, Some(&img), Some(PlanarHost::Plane(frame))).is_err());
        assert!(
            CanvasInput::new(
                &Geo { parametric: false },
                Some(&img),
                Some(PlanarHost::Plane(frame))
            )
            .is_ok()
        );
        let mut i = CanvasInput::new(
            &geo,
            Some(&img),
            Some(PlanarHost::Entity(EntityRef::Face(1))),
        )
        .unwrap();
        assert_eq!(i.opacity(), 50);
        assert!(i.is_displayed_through && !i.is_selectable && !i.is_renderable);
        assert!(i.set_opacity(101).is_err());
        assert!(i.set_opacity(-1).is_err());
        i.set_opacity(0).unwrap();
        assert_eq!(i.opacity(), 0);
        // 200 × 100: a 1 × 0.5 frame centred on the plane origin.
        let frame_of = |o: (f64, f64), x: (f64, f64), y: (f64, f64)| {
            Matrix3::from_coordinate_system(
                Point2::new(o.0, o.1),
                Vector2::new(x.0, x.1),
                Vector2::new(y.0, y.1),
            )
        };
        assert_eq!(
            i.transform(),
            frame_of((-0.5, -0.25), (1.0, 0.0), (0.0, 0.5))
        );
        // Flips keep the image in place.
        assert!(i.flip_horizontal());
        assert_eq!(
            i.transform(),
            frame_of((0.5, -0.25), (-1.0, 0.0), (0.0, 0.5))
        );
        assert!(i.flip_vertical());
        assert_eq!(
            i.transform(),
            frame_of((0.5, 0.25), (-1.0, 0.0), (0.0, -0.5))
        );
        // Any matrix is kept on the input, and flips then apply to it.
        let skew = frame_of((0.0, 0.0), (1.0, 0.0), (1.0, 1.0));
        assert!(i.set_transform(skew));
        assert_eq!(i.transform(), skew);
        assert!(i.flip_horizontal());
        assert_eq!(i.transform(), frame_of((1.0, 0.0), (-1.0, 0.0), (1.0, 1.0)));
        assert!(
            i.set_creation_occurrence(&geo, Some(OccurrencePath(vec![1, 2, 3])))
                .is_err()
        );
        i.set_creation_occurrence(&geo, Some(OccurrencePath(vec![1])))
            .unwrap();
        i.target_base_feature = Some(7);
        i.set_planar_entity(&geo, Some(PlanarHost::Plane(frame)))
            .unwrap();
        assert!(i.set_image_filename(Some("")).is_err());
        assert_eq!(i.image().width, 200);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn canvas_feature() {
        let (dir, img) = image_file("feature");
        let geo = Geo { parametric: true };
        let input = CanvasInput::new(
            &geo,
            Some(&img),
            Some(PlanarHost::Entity(EntityRef::Face(1))),
        )
        .unwrap();
        let mut cs = Canvases::default();
        let id = cs.add(&input);
        assert_eq!(cs.item(0).unwrap().name, "logo");
        let c = cs.get_mut(id).unwrap();
        assert_eq!(c.opacity(), 50);
        c.set_opacity(250);
        assert_eq!(c.opacity(), 250);
        assert_eq!(c.opacity_fraction(), f64::from(2.5f32));
        assert!(c.is_visible(true, true));
        c.is_light_bulb_on = false;
        assert!(!c.is_visible(true, true));
        let corners = c.corners();
        assert_eq!(corners[0], Point3::new(-0.5, -0.25, 5.0));
        assert_eq!(corners[2], Point3::new(0.5, 0.25, 5.0));
        assert!(c.set_image_filename(Some("/nonexistent.png")).is_err());
        assert_eq!(c.image_filename(), img);
        let out = c.save_image(dir.join("out").to_str().unwrap()).unwrap();
        assert_eq!(out, dir.join("out.png"));
        cs.get_mut(id).unwrap().is_derived = true;
        assert!(cs.delete(id).is_err());
        cs.get_mut(id).unwrap().is_derived = false;
        cs.delete(id).unwrap();
        assert_eq!(cs.get_mut(id).unwrap_err().code_value(), 4);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn default_frame_naming_and_feature_transform() {
        // Wide, tall and square images: the longer side is 1 cm, centred on the plane origin.
        assert_eq!(
            default_canvas_transform((400, 100)),
            Matrix3::from_coordinate_system(
                Point2::new(-0.5, -0.125),
                Vector2::new(1.0, 0.0),
                Vector2::new(0.0, 0.25),
            )
        );
        assert_eq!(
            default_canvas_transform((100, 400)),
            Matrix3::from_coordinate_system(
                Point2::new(-0.125, -0.5),
                Vector2::new(0.25, 0.0),
                Vector2::new(0.0, 1.0),
            )
        );
        let third = f64::from(1.0_f32 / 3.0_f32);
        assert_eq!(default_canvas_transform((300, 100)).m[1][1], third);
        let (dir, img) = image_file("defaults");
        let geo = Geo { parametric: true };
        let mut input = CanvasInput::new(
            &geo,
            Some(&img),
            Some(PlanarHost::Entity(EntityRef::Face(1))),
        )
        .unwrap();
        // A flip of the frame alone is not kept: add makes the frame again from the image.
        input.flip_horizontal();
        let mut cs = Canvases::default();
        let id = cs.add(&input);
        assert_eq!(
            cs.get_mut(id).unwrap().transform(),
            default_canvas_transform((200, 100))
        );
        // Names: the file name cut at its last dot, made unique among the canvases.
        let id2 = cs.add(&input);
        assert_eq!(cs.get_mut(id).unwrap().name, "logo");
        assert_eq!(cs.get_mut(id2).unwrap().name, "logo 1");
        let id3 = cs.add(&input);
        assert_eq!(cs.get_mut(id3).unwrap().name, "logo 2");
        let dotted = dir.join("a.b.png");
        std::fs::copy(&img, &dotted).unwrap();
        input.set_image_filename(dotted.to_str()).unwrap();
        let id4 = cs.add(&input);
        assert_eq!(cs.get_mut(id4).unwrap().name, "a.b");
        let bare = dir.join(".png");
        std::fs::copy(&img, &bare).unwrap();
        input.set_image_filename(bare.to_str()).unwrap();
        let id5 = cs.add(&input);
        assert_eq!(cs.get_mut(id5).unwrap().name, "Canvas");
        let id6 = cs.add(&input);
        assert_eq!(cs.get_mut(id6).unwrap().name, "Canvas 1");
        // A matrix set on the input is used as it is.
        let skew = Matrix3::from_coordinate_system(
            Point2::new(1.0, 2.0),
            Vector2::new(1.0, 0.0),
            Vector2::new(1.0, 1.0),
        );
        input.set_transform(skew);
        let id7 = cs.add(&input);
        let c = cs.get_mut(id7).unwrap();
        assert_eq!(c.transform(), skew);
        // The feature's setter: the same matrix is accepted; others need perpendicular axes.
        assert!(c.set_transform(skew).unwrap());
        let other = Matrix3::from_coordinate_system(
            Point2::new(0.0, 0.0),
            Vector2::new(2.0, 1e-11),
            Vector2::new(0.0, 1.0),
        );
        assert!(c.set_transform(other).is_err());
        let zero = Matrix3::from_coordinate_system(
            Point2::new(0.0, 0.0),
            Vector2::new(0.0, 0.0),
            Vector2::new(0.0, 1.0),
        );
        assert!(c.set_transform(zero).unwrap());
        let mut nan = zero;
        nan.m[0][0] = f64::NAN;
        assert!(c.set_transform(nan).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn image_replacement_keeps_the_old_image_on_failure() {
        let (dir, img) = image_file("replace");
        let (dir2, other) = image_file("replace2");
        let geo = Geo { parametric: true };
        let input = CanvasInput::new(
            &geo,
            Some(&img),
            Some(PlanarHost::Entity(EntityRef::Face(1))),
        )
        .unwrap();
        let mut cs = Canvases::default();
        let id = cs.add(&input);
        let c = cs.get_mut(id).unwrap();
        let before = c.image().clone();
        assert!(c.set_image_filename(Some("/missing/x.png")).is_err());
        assert_eq!(c.image(), &before);
        c.set_image_filename(Some(&other)).unwrap();
        assert_eq!(c.image_filename(), other);
        std::fs::remove_dir_all(&dir).unwrap();
        std::fs::remove_dir_all(&dir2).unwrap();
    }
}
