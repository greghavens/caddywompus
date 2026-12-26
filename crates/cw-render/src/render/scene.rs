//! Scene settings (`RenderManager.sceneSettings`) and the render environments.
//!
//! The per-design render-settings record holds the background, ground, brightness, camera
//! and aspect settings. A new design's record is first filled with constructor values and
//! then overwritten from the user's current render preferences, which on a fresh profile
//! equal the factory defaults in [`RenderPreferences::factory`]. Brightness and the
//! perspective angle are 32-bit floats in the record; the focal length the API reports is
//! derived from the angle for a 36 mm frame (`angle = 2·atan(18 / f)`).

use std::path::{Path, PathBuf};

use cw_math::{Point3, Vector3};

use crate::enums::{CameraType, RenderAspectRatio, RenderSceneBackgroundType};
use crate::error::{ApiError, ApiResult};
use crate::host::{Color, ColorF};

/// Half the height of the 36 mm reference frame (mm).
pub const HALF_FRAME_MM: f64 = 18.0;

/// Centimetres per millimetre: the unit factor the focal-length setter divides by.
pub const MM_TO_CM: f64 = 0.1;

/// Degrees per radian as the environment-angle conversion spells it.
pub const DEGREES_PER_RADIAN_F: f64 = 57.295_78;

/// Model background type of a solid colour.
pub const MODEL_BACKGROUND_SOLID: i32 = 0;
/// Model background type of an environment.
pub const MODEL_BACKGROUND_ENVIRONMENT: i32 = 2;

/// A render environment: a library environment or a custom image-based one.
#[derive(Clone, Debug, PartialEq)]
pub struct RenderEnvironment {
    /// Internal id (`Studio1`, ...); custom environments use their file path.
    pub id: String,
    /// User-visible name.
    pub name: String,
    /// Whether this environment was loaded from a user file.
    pub is_custom: bool,
    /// The image file backing the environment, when known locally.
    pub file: Option<PathBuf>,
    /// The environment's own exposure.
    pub exposure: f64,
    /// The environment's integer rotation angle (degrees).
    pub angle_degrees: i32,
}

/// Path suffixes accepted for custom environments: the text from the path's last `.` must
/// equal one of these exactly (case-sensitive).
pub const CUSTOM_ENVIRONMENT_EXTENSIONS: [&str; 2] = [".hdr", ".exr"];

impl RenderEnvironment {
    /// A library environment.
    #[must_use]
    pub fn library(id: &str, name: &str, exposure: f64) -> Self {
        Self {
            id: id.to_owned(),
            name: name.to_owned(),
            is_custom: false,
            file: None,
            exposure,
            angle_degrees: 0,
        }
    }

    /// `RenderEnvironment.loadCustomEnvironment(fullFilename)`: an existing HDR or EXR file;
    /// `None` when not loadable.
    #[must_use]
    pub fn load_custom(path: &Path) -> Option<Self> {
        let text = path.to_str()?;
        let ext = &text[text.rfind('.')?..];
        if !CUSTOM_ENVIRONMENT_EXTENSIONS.contains(&ext) || !path.is_file() {
            return None;
        }
        let name = path.file_stem()?.to_string_lossy().into_owned();
        Some(Self {
            id: path.to_string_lossy().into_owned(),
            name,
            is_custom: true,
            file: Some(path.to_path_buf()),
            exposure: 0.0,
            angle_degrees: 0,
        })
    }
}

/// `RenderManager.renderEnvironments`: the library environments and the custom slot.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RenderEnvironments {
    items: Vec<RenderEnvironment>,
}

impl RenderEnvironments {
    /// A library with the given environments; custom files are dropped (the library's own
    /// custom slot comes only with [`Self::builtin`]).
    #[must_use]
    pub fn new(items: Vec<RenderEnvironment>) -> Self {
        Self {
            items: items.into_iter().filter(|e| !e.is_custom).collect(),
        }
    }

    /// The library: the render workspace's lighting environments in library order, then
    /// the custom-environment slot (a custom member named `Custom...`).
    #[must_use]
    pub fn builtin() -> Self {
        let mut items: Vec<RenderEnvironment> = super::envlib::RENDER_LIBRARY
            .iter()
            .filter_map(|id| super::envlib::find(id))
            .map(|e| {
                let mut r =
                    RenderEnvironment::library(&e.id, &e.name, e.exposure_base.unwrap_or(0.0));
                // The library's centre angles are whole degrees.
                #[allow(clippy::cast_possible_truncation)]
                {
                    r.angle_degrees = e.center_angle.round() as i32;
                }
                r
            })
            .collect();
        items.push(RenderEnvironment {
            id: super::envlib::CUSTOM_SLOT_ID.to_owned(),
            name: super::envlib::CUSTOM_SLOT_NAME.to_owned(),
            is_custom: true,
            file: None,
            exposure: 0.0,
            angle_degrees: 0,
        });
        Self { items }
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// `item(index)` (an `int` index).
    ///
    /// # Errors
    /// Code 3 for a negative or out-of-range index.
    pub fn item(&self, index: i32) -> ApiResult<&RenderEnvironment> {
        usize::try_from(index)
            .ok()
            .and_then(|i| self.items.get(i))
            .ok_or_else(|| ApiError::bad_call("environment index out of range"))
    }

    /// `itemByName(name)` (user-visible name).
    ///
    /// # Errors
    /// Code 3 for an empty name or no match.
    pub fn item_by_name(&self, name: &str) -> ApiResult<&RenderEnvironment> {
        if name.is_empty() {
            return Err(ApiError::bad_call("the environment name is empty"));
        }
        self.items
            .iter()
            .find(|e| e.name == name)
            .ok_or_else(|| ApiError::bad_call("no environment has this name"))
    }

    /// `itemById(id)`.
    ///
    /// # Errors
    /// Code 3 for an empty id or no match.
    pub fn item_by_id(&self, id: &str) -> ApiResult<&RenderEnvironment> {
        if id.is_empty() {
            return Err(ApiError::bad_call("the environment id is empty"));
        }
        self.items
            .iter()
            .find(|e| e.id == id)
            .ok_or_else(|| ApiError::bad_call("no environment has this id"))
    }
}

/// The user's render preferences that seed a new design.
#[derive(Clone, Debug, PartialEq)]
pub struct RenderPreferences {
    /// Background is the environment (else a solid colour).
    pub background_is_environment: bool,
    /// Background colour as the preference string `"r,g,b"` (0..255 integers).
    pub background_color: String,
    /// Brightness (lux).
    pub brightness: f64,
    /// Ground plane shown.
    pub ground_shown: bool,
    /// Ground flattened.
    pub ground_flattened: bool,
    /// Ground reflections.
    pub ground_reflections: bool,
    /// Ground roughness.
    pub roughness: f64,
    /// Depth of field enabled.
    pub depth_of_field: bool,
    /// Lens radius.
    pub lens_radius: f64,
    /// Camera projection (model value).
    pub camera_projection: i32,
    /// Focal length (integer mm).
    pub focal_length: i32,
    /// Exposure (EV).
    pub exposure: f64,
    /// Environment key.
    pub environment: String,
    /// Perspective with orthographic faces.
    pub perspective_with_ortho_faces: bool,
    /// Aspect-ratio choice; `None` when none was chosen (gives 0:0).
    pub aspect_ratio: Option<RenderAspectRatio>,
    /// Custom aspect terms (width, height).
    pub aspect_custom: (i32, i32),
}

impl RenderPreferences {
    /// The factory preferences of a fresh profile.
    #[must_use]
    pub fn factory() -> Self {
        Self {
            background_is_environment: false,
            background_color: "178, 178, 178".to_owned(),
            brightness: 1000.0,
            ground_shown: true,
            ground_flattened: false,
            ground_reflections: false,
            roughness: 0.1,
            depth_of_field: false,
            lens_radius: 0.0,
            camera_projection: 2,
            focal_length: 90,
            exposure: 9.5,
            environment: "Studio1".to_owned(),
            perspective_with_ortho_faces: false,
            aspect_ratio: None,
            aspect_custom: (0, 0),
        }
    }
}

/// Parses the preference colour string: three comma-separated integers, each divided by
/// 255 as a float; anything that does not split into exactly three parts gives mid grey.
/// A part that is not an integer reads as 0.
#[must_use]
pub fn parse_preference_color(s: &str) -> ColorF {
    let parts: Vec<&str> = s.split(',').collect();
    if parts.len() != 3 {
        return ColorF::new(0.5, 0.5, 0.5, 1.0);
    }
    let c = |p: &str| p.trim().parse::<i32>().unwrap_or(0) as f32 / 255.0;
    ColorF::new(c(parts[0]), c(parts[1]), c(parts[2]), 1.0)
}

/// The perspective angle (rad, stored as a 32-bit float) of a focal length (mm).
#[must_use]
pub fn perspective_angle_for_focal_length(focal_mm: f64) -> f32 {
    (2.0 * (HALF_FRAME_MM / focal_mm).atan()) as f32
}

/// The focal length (mm) of a stored perspective angle.
#[must_use]
pub fn focal_length_for_angle(angle: f32) -> f64 {
    HALF_FRAME_MM / (f64::from(angle) / 2.0).tan()
}

/// The aspect terms (width, height) a preference choice gives a new design.
#[must_use]
pub const fn preference_aspect_terms(
    choice: Option<RenderAspectRatio>,
    custom: (i32, i32),
) -> (i32, i32) {
    match choice {
        Some(RenderAspectRatio::Square1to1) => (1, 1),
        Some(RenderAspectRatio::Presentation4to3) => (4, 3),
        Some(RenderAspectRatio::Widescreen16to9) => (16, 9),
        Some(RenderAspectRatio::Landscape5to4) => (5, 4),
        Some(RenderAspectRatio::Portrait4to5) => (4, 5),
        Some(RenderAspectRatio::Custom) => custom,
        _ => (0, 0),
    }
}

/// The per-design scene settings.
#[derive(Clone, Debug, PartialEq)]
pub struct SceneSettings {
    background_type: i32,
    background_color: ColorF,
    environment: Option<RenderEnvironment>,
    ground_shown: bool,
    ground_flattened: bool,
    ground_reflections: bool,
    roughness: f32,
    ground_offset: f64,
    ground_position: Point3,
    brightness: f32,
    environment_intensity: f32,
    exposure: f32,
    lens_radius: f64,
    focal_distance: f64,
    perspective_angle: f32,
    camera_type: CameraType,
    aspect_ratio: RenderAspectRatio,
    aspect_width: i32,
    aspect_height: i32,
    light_angle: f64,
    environment_angle: f64,
    center_of_focus: Point3,
    depth_of_field: bool,
    dof_blur: f32,
    saved_defaults: Option<Box<SceneSettings>>,
}

/// The view's ground manipulator, as the ground position setter reads it: the
/// manipulator's position and its first and third axes, and the ground centre.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundManipulatorFrame {
    /// Translation of the position manipulator transform.
    pub position: Point3,
    /// First axis of the manipulator transform.
    pub x_axis: Vector3,
    /// Third axis of the manipulator transform.
    pub z_axis: Vector3,
    /// Ground centre of the view.
    pub ground_center: Point3,
}

impl GroundManipulatorFrame {
    fn moved_position(&self, a: f64, b: f64) -> Point3 {
        let scale = |v: Vector3, k: f64| [v.x * k, v.y * k, v.z * k];
        let tiny = |v: f64| v.abs() < 1e-6;
        let mv = if tiny(b) {
            scale(self.x_axis, a)
        } else if tiny(a) {
            scale(self.z_axis, b)
        } else {
            // Product of translation(zAxis·a) and translation(xAxis·b).
            let first = scale(self.z_axis, a);
            let second = scale(self.x_axis, b);
            [
                second[0] + first[0],
                second[1] + first[1],
                second[2] + first[2],
            ]
        };
        let t = [self.position.x, self.position.y, self.position.z];
        let g = [
            self.ground_center.x,
            self.ground_center.y,
            self.ground_center.z,
        ];
        let out: [f64; 3] = std::array::from_fn(|i| {
            let d = g[i] - t[i];
            ((t[i] + d) + mv[i]) + -d
        });
        Point3::new(out[0], out[1], out[2])
    }
}

impl SceneSettings {
    /// The record's constructor values. `up` is the design's up axis; the ground projection
    /// position is 150 cm along it.
    #[must_use]
    pub fn constructed(up: Vector3) -> Self {
        let up = up.try_normalized().unwrap_or(Vector3::Y);
        Self {
            background_type: MODEL_BACKGROUND_SOLID,
            background_color: ColorF::new(0.7, 0.7, 0.7, 1.0),
            environment: None,
            ground_shown: true,
            ground_flattened: false,
            ground_reflections: false,
            roughness: 0.1,
            ground_offset: 0.0,
            ground_position: Point3::ORIGIN + up * 150.0,
            brightness: 1000.0,
            environment_intensity: 1000.0,
            exposure: f32::from_bits(0x4118_6a7f),
            lens_radius: 0.0,
            focal_distance: 1.0,
            perspective_angle: perspective_angle_for_focal_length(90.0),
            camera_type: CameraType::Perspective,
            aspect_ratio: RenderAspectRatio::CurrentViewport,
            aspect_width: 0,
            aspect_height: 0,
            light_angle: 0.0,
            environment_angle: 0.0,
            center_of_focus: Point3::ORIGIN,
            depth_of_field: false,
            dof_blur: 0.001,
            saved_defaults: None,
        }
    }

    /// A new design's settings: constructor values overwritten from the preferences. The
    /// environment is applied only when the preference key is in the library.
    #[must_use]
    pub fn for_new_design(
        prefs: &RenderPreferences,
        library: &RenderEnvironments,
        up: Vector3,
    ) -> Self {
        let mut s = Self::constructed(up);
        if let Ok(env) = library.item_by_id(&prefs.environment) {
            s.environment_angle = -f64::from(env.angle_degrees) / DEGREES_PER_RADIAN_F;
            s.environment = Some(env.clone());
        }
        s.brightness = prefs.brightness as f32;
        s.environment_intensity = s.brightness;
        s.ground_offset = 0.0;
        s.light_angle = 0.0;
        s.background_type = if prefs.background_is_environment {
            MODEL_BACKGROUND_ENVIRONMENT
        } else {
            MODEL_BACKGROUND_SOLID
        };
        s.background_color = parse_preference_color(&prefs.background_color);
        s.ground_shown = prefs.ground_shown;
        s.ground_flattened = prefs.ground_flattened;
        s.ground_reflections = prefs.ground_reflections;
        s.roughness = prefs.roughness as f32;
        s.exposure = prefs.exposure as f32;
        s.perspective_angle = perspective_angle_for_focal_length(f64::from(prefs.focal_length));
        let (w, h) = preference_aspect_terms(prefs.aspect_ratio, prefs.aspect_custom);
        s.aspect_width = w;
        s.aspect_height = h;
        if let Some(a) = prefs.aspect_ratio {
            s.aspect_ratio = a;
        }
        s
    }

    /// `brightness` (lux): the stored 32-bit float.
    #[must_use]
    pub fn brightness(&self) -> f64 {
        f64::from(self.brightness)
    }

    /// `brightness` (set): no range check; narrowed to a 32-bit float and written to both
    /// the render setting and the environment intensity.
    pub fn set_brightness(&mut self, v: f64) -> bool {
        self.brightness = v as f32;
        self.environment_intensity = self.brightness;
        true
    }

    /// The environment intensity (follows `brightness`).
    #[must_use]
    pub fn environment_intensity(&self) -> f64 {
        f64::from(self.environment_intensity)
    }

    /// `groundPosition` (cm): only while the ground is flattened.
    ///
    /// # Errors
    /// Code 3 when the ground is not flattened.
    pub fn ground_position(&self) -> ApiResult<Point3> {
        if !self.ground_flattened {
            return Err(ApiError::bad_call("the ground is not flattened"));
        }
        Ok(self.ground_position)
    }

    /// `groundPosition` (set): only while the ground is flattened. Only the point's `x`
    /// and `y` are used, as offsets along the view's ground manipulator: with
    /// `a = y` and `b = x`, the move is `xAxis·a` when `|b| < 1e-6`, else `zAxis·b` when
    /// `|a| < 1e-6`, else `xAxis·b + zAxis·a`. The stored point is the manipulator
    /// position moved by it, evaluated as `((t + d) + move) - d` with
    /// `d = groundCenter - t`.
    ///
    /// # Errors
    /// Code 3 when not flattened.
    pub fn set_ground_position(
        &mut self,
        p: Point3,
        frame: &GroundManipulatorFrame,
    ) -> ApiResult<bool> {
        if !self.ground_flattened {
            return Err(ApiError::bad_call("the ground is not flattened"));
        }
        self.ground_position = frame.moved_position(p.y, p.x);
        Ok(true)
    }

    /// `groundOffset` (cm).
    #[must_use]
    pub const fn ground_offset(&self) -> f64 {
        self.ground_offset
    }

    /// `groundOffset` (set).
    pub fn set_ground_offset(&mut self, v: f64) -> bool {
        self.ground_offset = v;
        true
    }

    /// `lightAngle` (rad).
    #[must_use]
    pub const fn light_angle(&self) -> f64 {
        self.light_angle
    }

    /// `lightAngle` (set).
    pub fn set_light_angle(&mut self, v: f64) -> bool {
        self.light_angle = v;
        true
    }

    /// The environment's centre angle (rad), seeded from the environment's own angle.
    #[must_use]
    pub const fn environment_angle(&self) -> f64 {
        self.environment_angle
    }

    /// `backgroundType`: model environment → API environment, anything else → solid
    /// colour.
    #[must_use]
    pub const fn background_type(&self) -> RenderSceneBackgroundType {
        if self.background_type == MODEL_BACKGROUND_ENVIRONMENT {
            RenderSceneBackgroundType::Environment
        } else {
            RenderSceneBackgroundType::SolidColor
        }
    }

    /// `backgroundSolidColor`: only while the background is a solid colour.
    ///
    /// # Errors
    /// Code 3 otherwise.
    pub fn background_solid_color(&self) -> ApiResult<Color> {
        if self.background_type() != RenderSceneBackgroundType::SolidColor {
            return Err(ApiError::bad_call("the background is not a solid colour"));
        }
        Ok(self.background_color.to_color().rgb_only())
    }

    /// `backgroundSolidColor` (set): RGB only; switches the background to solid colour.
    ///
    /// # Errors
    /// Code 3 for a missing colour.
    pub fn set_background_solid_color(&mut self, c: Option<Color>) -> ApiResult<bool> {
        let c = c.ok_or_else(|| ApiError::bad_call("the colour is missing"))?;
        self.background_color = ColorF::from_color(c.rgb_only());
        self.background_type = MODEL_BACKGROUND_SOLID;
        Ok(true)
    }

    /// `backgroundEnvironment`: only while the background is an environment.
    ///
    /// # Errors
    /// Code 3 otherwise, or when no environment is selected.
    pub fn background_environment(&self) -> ApiResult<&RenderEnvironment> {
        if self.background_type() != RenderSceneBackgroundType::Environment {
            return Err(ApiError::bad_call("the background is not an environment"));
        }
        self.environment
            .as_ref()
            .ok_or_else(|| ApiError::bad_call("no environment is selected"))
    }

    /// `backgroundEnvironment` (set): a library or custom environment; switches the
    /// background to environment and seeds the centre angle from the environment's own
    /// angle.
    ///
    /// # Errors
    /// Code 3 for a missing environment.
    pub fn set_background_environment(&mut self, e: Option<&RenderEnvironment>) -> ApiResult<bool> {
        let e = e.ok_or_else(|| ApiError::bad_call("the environment is missing"))?;
        self.environment_angle = -f64::from(e.angle_degrees) / DEGREES_PER_RADIAN_F;
        self.environment = Some(e.clone());
        self.background_type = MODEL_BACKGROUND_ENVIRONMENT;
        Ok(true)
    }

    /// The selected environment, whatever the background type.
    #[must_use]
    pub fn environment(&self) -> Option<&RenderEnvironment> {
        self.environment.as_ref()
    }

    /// `isGroundDisplayed`.
    #[must_use]
    pub const fn is_ground_displayed(&self) -> bool {
        self.ground_shown
    }

    /// `isGroundDisplayed` (set).
    pub fn set_ground_displayed(&mut self, v: bool) -> bool {
        self.ground_shown = v;
        true
    }

    /// `isGroundFlattened`.
    #[must_use]
    pub const fn is_ground_flattened(&self) -> bool {
        self.ground_flattened
    }

    /// `isGroundFlattened` (set).
    pub fn set_ground_flattened(&mut self, v: bool) -> bool {
        self.ground_flattened = v;
        true
    }

    /// `isGroundReflections`.
    #[must_use]
    pub const fn is_ground_reflections(&self) -> bool {
        self.ground_reflections
    }

    /// `isGroundReflections` (set).
    pub fn set_ground_reflections(&mut self, v: bool) -> bool {
        self.ground_reflections = v;
        true
    }

    /// `groundRoughness`: the stored 32-bit float.
    #[must_use]
    pub fn ground_roughness(&self) -> f64 {
        f64::from(self.roughness)
    }

    /// `groundRoughness` (set): only while reflections are on.
    ///
    /// # Errors
    /// Code 3 when reflections are off.
    pub fn set_ground_roughness(&mut self, v: f64) -> ApiResult<bool> {
        if !self.ground_reflections {
            return Err(ApiError::bad_call("ground reflections are off"));
        }
        self.roughness = v as f32;
        Ok(true)
    }

    /// `cameraType`.
    #[must_use]
    pub const fn camera_type(&self) -> CameraType {
        self.camera_type
    }

    /// `cameraType` (set).
    pub fn set_camera_type(&mut self, v: CameraType) -> bool {
        self.camera_type = v;
        true
    }

    /// `cameraFocalLength` (mm), from the stored perspective angle.
    #[must_use]
    pub fn camera_focal_length(&self) -> f64 {
        focal_length_for_angle(self.perspective_angle)
    }

    /// `cameraFocalLength` (set): stored as the perspective angle with no range check. The
    /// value goes through centimetres and back to millimetres before the angle is taken, so
    /// zero gives an angle of pi and a negative length a negative angle.
    pub fn set_camera_focal_length(&mut self, mm: f64) -> bool {
        let cm = mm / 10.0;
        let back_to_mm = cm / MM_TO_CM;
        self.perspective_angle = (2.0 * (HALF_FRAME_MM / back_to_mm).atan()) as f32;
        true
    }

    /// The stored perspective angle (rad).
    #[must_use]
    pub fn perspective_angle(&self) -> f64 {
        f64::from(self.perspective_angle)
    }

    /// `cameraExposure` (EV): the stored 32-bit float.
    #[must_use]
    pub fn camera_exposure(&self) -> f64 {
        f64::from(self.exposure)
    }

    /// `cameraExposure` (set): stored as a 32-bit float without a range check.
    pub fn set_camera_exposure(&mut self, v: f64) -> bool {
        self.exposure = v as f32;
        true
    }

    /// `isDepthOfFieldEnabled`.
    #[must_use]
    pub const fn is_depth_of_field_enabled(&self) -> bool {
        self.depth_of_field
    }

    /// `isDepthOfFieldEnabled` (set).
    pub fn set_depth_of_field_enabled(&mut self, v: bool) -> bool {
        self.depth_of_field = v;
        true
    }

    /// `centerOfFocus` (cm).
    #[must_use]
    pub const fn center_of_focus(&self) -> Point3 {
        self.center_of_focus
    }

    /// `centerOfFocus` (set): ignored (still reporting success) while depth of field is off.
    pub fn set_center_of_focus(&mut self, p: Point3) -> bool {
        if self.depth_of_field {
            self.center_of_focus = p;
        }
        true
    }

    /// `depthOfFieldBlur`.
    #[must_use]
    pub fn depth_of_field_blur(&self) -> f64 {
        f64::from(self.dof_blur)
    }

    /// `depthOfFieldBlur` (set): the camera lens radius as a 32-bit float, without a range
    /// check; ignored (still reporting success) while depth of field is off.
    pub fn set_depth_of_field_blur(&mut self, v: f64) -> bool {
        if self.depth_of_field {
            self.dof_blur = v as f32;
        }
        true
    }

    /// `aspectRatio`.
    #[must_use]
    pub const fn aspect_ratio(&self) -> RenderAspectRatio {
        self.aspect_ratio
    }

    /// `aspectRatio` (set) with a raw integer.
    ///
    /// # Errors
    /// Code 3 for a value outside the enumeration.
    pub fn set_aspect_ratio(&mut self, v: i32) -> ApiResult<bool> {
        let a = RenderAspectRatio::from_value(v)
            .ok_or_else(|| ApiError::bad_call("invalid aspect ratio"))?;
        self.aspect_ratio = a;
        Ok(true)
    }

    /// `aspectRatioWidth`.
    #[must_use]
    pub const fn aspect_ratio_width(&self) -> i32 {
        self.aspect_width
    }

    /// `aspectRatioHeight`.
    #[must_use]
    pub const fn aspect_ratio_height(&self) -> i32 {
        self.aspect_height
    }

    /// `aspectRatioWidth` (set): an unchanged value does nothing (the aspect ratio stays);
    /// otherwise the term is stored verbatim (no range check, no reduction) and the aspect
    /// ratio becomes custom.
    pub fn set_aspect_ratio_width(&mut self, v: i32) -> bool {
        if v != self.aspect_width {
            self.aspect_width = v;
            self.aspect_ratio = RenderAspectRatio::Custom;
        }
        true
    }

    /// `aspectRatioHeight` (set): as [`Self::set_aspect_ratio_width`].
    pub fn set_aspect_ratio_height(&mut self, v: i32) -> bool {
        if v != self.aspect_height {
            self.aspect_height = v;
            self.aspect_ratio = RenderAspectRatio::Custom;
        }
        true
    }

    /// `saveAsDefaults()`: keeps the current settings as this design's defaults.
    pub fn save_as_defaults(&mut self) -> bool {
        let mut copy = self.clone();
        copy.saved_defaults = None;
        self.saved_defaults = Some(Box::new(copy));
        true
    }

    /// `restoreDefaults()`: back to the saved defaults, or to `fallback` (the new-design
    /// settings) when none were saved.
    pub fn restore_defaults(&mut self, fallback: &SceneSettings) -> bool {
        let saved = self.saved_defaults.take();
        let mut base = match &saved {
            Some(s) => (**s).clone(),
            None => fallback.clone(),
        };
        base.saved_defaults = saved;
        *self = base;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constructed_values() {
        let s = SceneSettings::constructed(Vector3::Y);
        assert_eq!(s.brightness(), 1000.0);
        assert!((s.camera_exposure() - 9.526).abs() < 1e-6);
        assert!((s.perspective_angle() - 2.0 * 0.2f64.atan()).abs() < 1e-7);
        assert_eq!(s.background_type(), RenderSceneBackgroundType::SolidColor);
        assert!(s.is_ground_displayed());
        assert!((s.ground_roughness() - 0.1).abs() < 1e-7);
        assert_eq!(s.ground_position, Point3::new(0.0, 150.0, 0.0));
    }

    #[test]
    fn new_design_uses_preferences() {
        let prefs = RenderPreferences::factory();
        let s = SceneSettings::for_new_design(&prefs, &RenderEnvironments::builtin(), Vector3::Y);
        assert_eq!(s.environment().unwrap().id, "Studio1");
        // The scene file's centre angle for the first studio: -135 degrees.
        assert_eq!(s.environment_angle(), -135.0 / DEGREES_PER_RADIAN_F);
        assert_eq!(s.camera_exposure(), 9.5);
        assert_eq!(
            s.background_solid_color().unwrap(),
            Color::new(178, 178, 178, 255)
        );
        assert!((s.camera_focal_length() - 90.0).abs() < 1e-4);
        assert_eq!((s.aspect_ratio_width(), s.aspect_ratio_height()), (0, 0));
        let mut p2 = prefs.clone();
        p2.environment = "Studio7".into();
        p2.background_is_environment = true;
        p2.background_color = "1,2".into();
        p2.aspect_ratio = Some(RenderAspectRatio::Widescreen16to9);
        let s2 = SceneSettings::for_new_design(&p2, &RenderEnvironments::builtin(), Vector3::Y);
        assert_eq!(s2.background_environment().unwrap().name, "Grid Light");
        assert_eq!(s2.environment_angle(), -30.0 / DEGREES_PER_RADIAN_F);
        assert_eq!(s2.background_color, ColorF::new(0.5, 0.5, 0.5, 1.0));
        assert_eq!((s2.aspect_ratio_width(), s2.aspect_ratio_height()), (16, 9));
        assert!(s2.background_solid_color().is_err());
    }

    #[test]
    fn brightness_is_a_float_without_range_check() {
        let mut s = SceneSettings::constructed(Vector3::Z);
        s.set_brightness(1e9 + 1.0);
        assert_eq!(s.brightness(), f64::from((1e9 + 1.0) as f32));
        assert_eq!(s.environment_intensity(), s.brightness());
        s.set_brightness(-3.0);
        assert_eq!(s.brightness(), -3.0);
    }

    #[test]
    fn gated_members() {
        let mut s = SceneSettings::constructed(Vector3::Z);
        assert!(s.ground_position().is_err());
        let frame = GroundManipulatorFrame {
            position: Point3::new(10.0, 20.0, 30.0),
            x_axis: Vector3::new(1.0, 0.0, 0.0),
            z_axis: Vector3::new(0.0, 0.0, 1.0),
            ground_center: Point3::new(4.0, 5.0, 6.0),
        };
        assert!(s.set_ground_position(Point3::ORIGIN, &frame).is_err());
        s.set_ground_flattened(true);
        // Both offsets: x along the first axis, y along the third; z is ignored.
        s.set_ground_position(Point3::new(2.0, 3.0, 99.0), &frame)
            .unwrap();
        assert_eq!(s.ground_position().unwrap(), Point3::new(12.0, 20.0, 33.0));
        // A tiny x moves along the first axis by y.
        s.set_ground_position(Point3::new(0.0, 3.0, 0.0), &frame)
            .unwrap();
        assert_eq!(s.ground_position().unwrap(), Point3::new(13.0, 20.0, 30.0));
        // A tiny y moves along the third axis by x.
        s.set_ground_position(Point3::new(2.0, 0.0, 0.0), &frame)
            .unwrap();
        assert_eq!(s.ground_position().unwrap(), Point3::new(10.0, 20.0, 32.0));
        // No range check: a non-finite offset is stored as computed.
        s.set_ground_position(Point3::new(f64::NAN, 1.0, 0.0), &frame)
            .unwrap();
        assert!(s.ground_position().unwrap().z.is_nan());
        assert!(s.set_ground_roughness(0.5).is_err());
        s.set_ground_reflections(true);
        s.set_ground_roughness(0.5).unwrap();
        s.set_depth_of_field_enabled(false);
        s.set_center_of_focus(Point3::new(1.0, 0.0, 0.0));
        s.set_depth_of_field_blur(3.0);
        assert!(!s.is_depth_of_field_enabled());
        assert_ne!(s.depth_of_field_blur(), 3.0);
        assert!(s.set_background_solid_color(None).is_err());
        assert!(s.set_background_environment(None).is_err());
    }

    #[test]
    fn aspect_terms() {
        let mut s = SceneSettings::constructed(Vector3::Z);
        s.set_aspect_ratio(2).unwrap();
        // Unchanged value: no switch to custom.
        s.set_aspect_ratio_width(0);
        assert_eq!(s.aspect_ratio(), RenderAspectRatio::Presentation4to3);
        s.set_aspect_ratio_width(20);
        s.set_aspect_ratio_height(15);
        assert_eq!(s.aspect_ratio(), RenderAspectRatio::Custom);
        assert_eq!((s.aspect_ratio_width(), s.aspect_ratio_height()), (20, 15));
        s.set_aspect_ratio_height(-4);
        assert_eq!(s.aspect_ratio_height(), -4);
        assert!(s.set_aspect_ratio(7).is_err());
    }

    #[test]
    fn defaults_save_and_restore() {
        let mut s = SceneSettings::constructed(Vector3::Z);
        let fallback = s.clone();
        s.set_light_angle(1.0);
        s.save_as_defaults();
        s.set_light_angle(2.0);
        s.restore_defaults(&fallback);
        assert_eq!(s.light_angle(), 1.0);
        let mut t = SceneSettings::constructed(Vector3::Z);
        t.set_light_angle(3.0);
        t.restore_defaults(&fallback);
        assert_eq!(t.light_angle(), 0.0);
    }

    #[test]
    fn environments() {
        let lib = RenderEnvironments::builtin();
        assert_eq!(lib.count(), 7);
        assert_eq!(lib.item(0).unwrap().id, "Studio1");
        assert!(lib.item(-1).is_err());
        assert!(lib.item(7).is_err());
        assert_eq!(lib.item_by_name("Warm Light").unwrap().id, "Studio5");
        assert!(lib.item(6).unwrap().is_custom);
        assert!(lib.item_by_name("").is_err());
        assert!(lib.item_by_id("Nope").is_err());
        assert!(RenderEnvironment::load_custom(Path::new("/nonexistent/x.hdr")).is_none());
        let dir = std::env::temp_dir().join(format!("cw-render-lib-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let f = dir.join("sky.hdr");
        std::fs::write(&f, b"#?RADIANCE\n").unwrap();
        let e = RenderEnvironment::load_custom(&f).unwrap();
        assert!(e.is_custom);
        let lib2 = RenderEnvironments::new(vec![e]);
        assert_eq!(lib2.count(), 0);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn focal_length_round_trip() {
        for f in [18.0, 35.0, 90.0, 300.0] {
            let a = perspective_angle_for_focal_length(f);
            assert!((focal_length_for_angle(a) - f).abs() / f < 1e-5);
        }
        assert_eq!(
            parse_preference_color("255,0, 51"),
            ColorF::new(1.0, 0.0, 0.2, 1.0)
        );
    }
}
