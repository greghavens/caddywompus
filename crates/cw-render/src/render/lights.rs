//! Scene lights (`RenderManager.lights`).
//!
//! A design holds at most eight lights. Each light carries one model record: type, position,
//! direction, colours, multiplier, attenuation, the spot-cone pair (hotspot, falloff) as
//! 32-bit floats, and for photometric lights the photometric block. New lights are numbered
//! from a per-design counter that is never decremented. The API light kinds map onto the
//! model's own type numbers: point 1, spot 2, directional 3, photometric 4.

use std::path::Path;

use cw_math::{Point3, Vector3};

use super::light_color::{PhotometricColorInputs, computed_light_color};
use crate::enums::{
    LightDistributionType, LightShapeType, LightType, PhotometricColorMode, PhotometricColorPreset,
    PhotometricColorShift, PhotometricIntensityUnit,
};
use crate::error::{ApiError, ApiResult};
use crate::host::{Color, ColorF};

/// The most lights a design can hold.
pub const MAX_LIGHTS: usize = 8;

/// The English default-name prefix of new lights (followed directly by the creation index).
pub const LIGHT_NAME_PREFIX: &str = "Light";

/// Multiplier the creation request gives point, spot and directional lights.
pub const CREATED_MULTIPLIER: f32 = 1500.0;

/// Model light type numbers.
pub mod model_type {
    /// Point light.
    pub const POINT: i32 = 1;
    /// Spot light.
    pub const SPOT: i32 = 2;
    /// Directional light.
    pub const DIRECTIONAL: i32 = 3;
    /// Photometric light.
    pub const PHOTOMETRIC: i32 = 4;
}

/// Stable id of a light within its design.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct LightId(pub u64);

/// An IES profile stored with a photometric light: the profile text verbatim and, when it
/// was read from a file, that file's path.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct IesProfile {
    /// Profile bytes as read.
    pub data: Vec<u8>,
    /// The file the profile was read from, if any.
    pub file_name: Option<String>,
}

/// The photometric block of a light record.
#[derive(Clone, Debug, PartialEq)]
pub struct Photometric {
    /// Distribution type (0 uniform, 1 diffuse, 2 spot, 3 web).
    pub distribution: i32,
    /// Shape type (0 point .. 5 cylinder).
    pub shape: i32,
    /// Colour preset.
    pub color_preset: i32,
    /// Colour unit (0 kelvin, 1 RGB).
    pub color_unit: i32,
    /// Temperature (K).
    pub temperature: f64,
    /// Filter colour.
    pub filter: ColorF,
    /// Intensity unit.
    pub intensity_unit: i32,
    /// Intensity in the intensity unit.
    pub intensity: f64,
    /// Colour shift.
    pub color_shift: i32,
    /// The dimension vector shared by every shape (cm).
    pub shape_dimension: [f64; 3],
    /// Whether the emitter shape is drawn.
    pub object_visible: bool,
    /// The up vector of the emitter.
    pub up: Vector3,
    /// The IES profile of a web distribution.
    pub ies: Option<IesProfile>,
    /// Further model doubles kept at their constructor values (1.0 and the electrical
    /// efficiency 15.0).
    pub extra: [f64; 2],
}

impl Default for Photometric {
    fn default() -> Self {
        Self {
            distribution: 0,
            shape: 0,
            color_preset: 0,
            color_unit: 0,
            temperature: 3500.0,
            filter: ColorF::new(1.0, 1.0, 1.0, 1.0),
            intensity_unit: 0,
            intensity: 1500.0,
            color_shift: 0,
            shape_dimension: [0.0; 3],
            object_visible: false,
            up: Vector3::Z,
            ies: None,
            extra: [1.0, 15.0],
        }
    }
}

/// One light record.
#[derive(Clone, Debug, PartialEq)]
pub struct LightRecord {
    /// Model type number.
    pub model_type: i32,
    /// Light space.
    pub light_space: i32,
    /// Position (cm).
    pub position: Point3,
    /// Direction.
    pub direction: Vector3,
    /// Diffuse colour.
    pub diffuse: ColorF,
    /// Specular colour.
    pub specular: ColorF,
    /// Ambient colour.
    pub ambient: ColorF,
    /// Intensity multiplier.
    pub multiplier: f32,
    /// Attenuation (constant, linear, quadratic).
    pub attenuation: [f32; 3],
    /// Spot cone: hotspot then falloff (rad).
    pub spot_cone: [f32; 2],
    /// Enabled flag.
    pub enabled: bool,
    /// Shadow flag.
    pub shadow: bool,
    /// The photometric block (photometric lights only).
    pub photometric: Option<Photometric>,
}

impl LightRecord {
    /// The constructor values of a plain light record.
    #[must_use]
    pub fn constructed(model_type: i32) -> Self {
        let photometric = model_type == model_type::PHOTOMETRIC;
        Self {
            model_type,
            light_space: 0,
            position: Point3::ORIGIN,
            direction: Vector3::X,
            diffuse: ColorF::new(1.0, 1.0, 1.0, 1.0),
            specular: ColorF::new(1.0, 1.0, 1.0, 1.0),
            ambient: ColorF::new(0.0, 0.0, 0.0, 1.0),
            multiplier: 1.0,
            attenuation: if photometric {
                [0.0, 0.0, 1.0]
            } else {
                [1.0, 0.0, 0.0]
            },
            spot_cone: [0.3, 0.5],
            enabled: true,
            shadow: true,
            photometric: photometric.then(Photometric::default),
        }
    }

    /// The record the creation request makes for a model type at a position and direction.
    #[must_use]
    pub fn created(model_type: i32, position: Point3, direction: Vector3, z_up: bool) -> Self {
        let mut r = Self::constructed(model_type);
        r.light_space = 2;
        r.position = position;
        r.direction = direction;
        match model_type {
            model_type::PHOTOMETRIC => {
                if let Some(p) = r.photometric.as_mut() {
                    p.up = if z_up { Vector3::Z } else { Vector3::Y };
                }
            }
            _ => {
                r.diffuse = ColorF::new(1.0, 1.0, 1.0, 1.0);
                r.specular = ColorF::new(1.0, 1.0, 1.0, 1.0);
                r.ambient = ColorF::new(0.0, 0.0, 0.0, 1.0);
                r.multiplier = CREATED_MULTIPLIER;
                r.enabled = true;
                if model_type != model_type::DIRECTIONAL {
                    r.attenuation = [0.0, 0.0, 1.0];
                }
                if model_type == model_type::SPOT {
                    r.spot_cone = [0.5, 1.0];
                }
            }
        }
        r
    }

    /// The API light type.
    #[must_use]
    pub const fn light_type(&self) -> LightType {
        match self.model_type {
            model_type::SPOT => LightType::Spot,
            model_type::DIRECTIONAL => LightType::Directional,
            model_type::PHOTOMETRIC => LightType::Photometric,
            _ => LightType::Point,
        }
    }

    /// The emission colour the renderer receives.
    #[must_use]
    pub fn emission_color(&self) -> [f32; 4] {
        match &self.photometric {
            None => [self.diffuse.r, self.diffuse.g, self.diffuse.b, 1.0],
            Some(p) => computed_light_color(&PhotometricColorInputs {
                color_unit: p.color_unit,
                rgb: [self.diffuse.r, self.diffuse.g, self.diffuse.b],
                preset: p.color_preset,
                temperature: p.temperature,
                color_shift: p.color_shift,
                multiplier: f64::from(self.multiplier),
            }),
        }
    }
}

/// A named light of the design.
#[derive(Clone, Debug, PartialEq)]
pub struct NamedLight {
    id: LightId,
    creation_index: u64,
    name: String,
    suppressed: bool,
    record: LightRecord,
}

impl NamedLight {
    /// The id.
    #[must_use]
    pub const fn id(&self) -> LightId {
        self.id
    }

    /// The creation index (1 for the first light of a design, never reused).
    #[must_use]
    pub const fn creation_index(&self) -> u64 {
        self.creation_index
    }

    /// `Light.name`.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `Light.isSuppressed`.
    #[must_use]
    pub const fn is_suppressed(&self) -> bool {
        self.suppressed
    }

    /// The model record.
    #[must_use]
    pub const fn record(&self) -> &LightRecord {
        &self.record
    }

    /// `Light.lightType`.
    #[must_use]
    pub const fn light_type(&self) -> LightType {
        self.record.light_type()
    }
}

/// `RenderManager.lights`.
#[derive(Clone, Debug, PartialEq)]
pub struct Lights {
    lights: Vec<NamedLight>,
    next_index: u64,
    next_id: u64,
    bulb_on: bool,
    z_up: bool,
}

impl Default for Lights {
    fn default() -> Self {
        Self::new(true)
    }
}

fn not_negative(v: f64, what: &'static str) -> ApiResult<()> {
    if v >= 0.0 {
        Ok(())
    } else {
        Err(ApiError::bad_call(format!("{what} must not be negative")))
    }
}

fn finite_point(p: Point3) -> ApiResult<()> {
    if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
        Ok(())
    } else {
        Err(ApiError::bad_call("invalid point"))
    }
}

fn usable_direction(v: Vector3) -> ApiResult<()> {
    if !(v.x.is_finite() && v.y.is_finite() && v.z.is_finite()) {
        return Err(ApiError::bad_call("invalid vector"));
    }
    if v.length_squared() == 0.0 {
        return Err(ApiError::bad_call("the direction must not be zero length"));
    }
    Ok(())
}

impl Lights {
    /// An empty light collection. `z_up` is the design's up axis (the default up vector of
    /// photometric emitters).
    #[must_use]
    pub const fn new(z_up: bool) -> Self {
        Self {
            lights: Vec::new(),
            next_index: 0,
            next_id: 0,
            bulb_on: true,
            z_up,
        }
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.lights.len()
    }

    /// All lights in order.
    #[must_use]
    pub fn lights(&self) -> &[NamedLight] {
        &self.lights
    }

    /// `item(index)`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item(&self, index: usize) -> ApiResult<&NamedLight> {
        self.lights
            .get(index)
            .ok_or_else(|| ApiError::bad_call("light index out of range"))
    }

    /// `itemByName(name)`: `None` when missing.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&NamedLight> {
        self.lights.iter().find(|l| l.name == name)
    }

    /// One light by id.
    ///
    /// # Errors
    /// Code 4 when the light was deleted.
    pub fn get(&self, id: LightId) -> ApiResult<&NamedLight> {
        self.lights
            .iter()
            .find(|l| l.id == id)
            .ok_or_else(|| ApiError::deleted("the light no longer exists"))
    }

    fn get_mut(&mut self, id: LightId) -> ApiResult<&mut NamedLight> {
        self.lights
            .iter_mut()
            .find(|l| l.id == id)
            .ok_or_else(|| ApiError::deleted("the light no longer exists"))
    }

    /// `isLightBulbOn`.
    #[must_use]
    pub const fn is_light_bulb_on(&self) -> bool {
        self.bulb_on
    }

    /// `isLightBulbOn` (set).
    pub fn set_light_bulb_on(&mut self, v: bool) {
        self.bulb_on = v;
    }

    /// The name, made unique by appending ` (n)` with the smallest free `n`
    /// (`UNCERTAIN.md` U-RND-REN-LIGHTNAME).
    fn unique_name(&self, base: &str, except: Option<LightId>) -> String {
        let taken = |n: &str| {
            self.lights
                .iter()
                .any(|l| Some(l.id) != except && l.name == n)
        };
        if !taken(base) {
            return base.to_owned();
        }
        (1..)
            .map(|i| format!("{base} ({i})"))
            .find(|n| !taken(n))
            .unwrap_or_else(|| base.to_owned())
    }

    fn create(&mut self, record: LightRecord) -> ApiResult<LightId> {
        if self.lights.len() >= MAX_LIGHTS {
            return Err(ApiError::bad_call(
                "a design cannot hold more than eight lights",
            ));
        }
        self.next_index += 1;
        self.next_id += 1;
        let id = LightId(self.next_id);
        let name = self.unique_name(&format!("{LIGHT_NAME_PREFIX}{}", self.next_index), None);
        self.lights.push(NamedLight {
            id,
            creation_index: self.next_index,
            name,
            suppressed: false,
            record,
        });
        Ok(id)
    }

    /// `addPointLight(position)`.
    ///
    /// # Errors
    /// Code 3 at the eight-light limit or for an invalid position (the light then exists:
    /// the position is applied after creation).
    pub fn add_point_light(&mut self, position: Point3) -> ApiResult<LightId> {
        let id = self.create(LightRecord::created(
            model_type::POINT,
            Point3::ORIGIN,
            Vector3::X,
            self.z_up,
        ))?;
        self.set_position(id, position)?;
        Ok(id)
    }

    /// `addDirectionalLight(direction)`: always refused in this build, before any argument
    /// check; no light is created and the counter does not advance.
    ///
    /// # Errors
    /// Always code 3.
    pub fn add_directional_light(&mut self, _direction: Vector3) -> ApiResult<LightId> {
        Err(ApiError::bad_call("directional lights cannot be created"))
    }

    /// `addSpotLight(position, direction)`.
    ///
    /// # Errors
    /// Code 3 at the limit or for an invalid position or direction (applied after creation).
    pub fn add_spot_light(&mut self, position: Point3, direction: Vector3) -> ApiResult<LightId> {
        let id = self.create(LightRecord::created(
            model_type::SPOT,
            Point3::ORIGIN,
            Vector3::X,
            self.z_up,
        ))?;
        self.set_position(id, position)?;
        self.set_direction(id, direction)?;
        Ok(id)
    }

    /// `addPhotometricLight(position, direction)`.
    ///
    /// # Errors
    /// As [`Self::add_spot_light`].
    pub fn add_photometric_light(
        &mut self,
        position: Point3,
        direction: Vector3,
    ) -> ApiResult<LightId> {
        let id = self.create(LightRecord::created(
            model_type::PHOTOMETRIC,
            Point3::ORIGIN,
            Vector3::X,
            self.z_up,
        ))?;
        self.set_position(id, position)?;
        self.set_direction(id, direction)?;
        Ok(id)
    }

    /// Adds a light record as loaded from a document or made by the user interface
    /// (directional lights included).
    ///
    /// # Errors
    /// Code 3 at the limit.
    pub fn insert_record(&mut self, record: LightRecord) -> ApiResult<LightId> {
        self.create(record)
    }

    /// `Light.copy()`: same settings, a fresh creation index and a unique name.
    ///
    /// # Errors
    /// Code 3 at the limit, code 4 for a deleted light.
    pub fn copy(&mut self, id: LightId) -> ApiResult<LightId> {
        let src = self.get(id)?.clone();
        let new = self.create(src.record.clone())?;
        let name = self.unique_name(&src.name, Some(new));
        let l = self.get_mut(new)?;
        l.name = name;
        l.suppressed = src.suppressed;
        Ok(new)
    }

    /// `Light.deleteMe()`: frees a slot; the creation counter is not decremented.
    ///
    /// # Errors
    /// Code 4 for a deleted light.
    pub fn delete(&mut self, id: LightId) -> ApiResult<bool> {
        let i = self
            .lights
            .iter()
            .position(|l| l.id == id)
            .ok_or_else(|| ApiError::deleted("the light no longer exists"))?;
        self.lights.remove(i);
        Ok(true)
    }

    /// `Light.name` (set): refused for an empty name or one another light uses
    /// (`UNCERTAIN.md` U-RND-REN-LIGHTNAME).
    ///
    /// # Errors
    /// Code 3 when refused.
    pub fn set_name(&mut self, id: LightId, name: &str) -> ApiResult<bool> {
        if name.is_empty() || self.lights.iter().any(|l| l.id != id && l.name == name) {
            return Err(ApiError::bad_call("the light cannot be given this name"));
        }
        name.clone_into(&mut self.get_mut(id)?.name);
        Ok(true)
    }

    /// `Light.isSuppressed` (set).
    ///
    /// # Errors
    /// Code 4 for a deleted light.
    pub fn set_suppressed(&mut self, id: LightId, v: bool) -> ApiResult<bool> {
        self.get_mut(id)?.suppressed = v;
        Ok(true)
    }

    fn record_mut(&mut self, id: LightId) -> ApiResult<&mut LightRecord> {
        Ok(&mut self.get_mut(id)?.record)
    }

    fn require_type(&self, id: LightId, kinds: &[i32]) -> ApiResult<()> {
        if kinds.contains(&self.get(id)?.record.model_type) {
            Ok(())
        } else {
            Err(ApiError::bad_call("the light does not have this property"))
        }
    }

    fn photometric_mut(&mut self, id: LightId) -> ApiResult<&mut Photometric> {
        self.record_mut(id)?
            .photometric
            .as_mut()
            .ok_or_else(|| ApiError::bad_call("not a photometric light"))
    }

    fn photometric(&self, id: LightId) -> ApiResult<&Photometric> {
        self.get(id)?
            .record
            .photometric
            .as_ref()
            .ok_or_else(|| ApiError::bad_call("not a photometric light"))
    }

    /// `position` (point, spot, photometric).
    ///
    /// # Errors
    /// Code 3 for another kind.
    pub fn position(&self, id: LightId) -> ApiResult<Point3> {
        self.require_type(
            id,
            &[model_type::POINT, model_type::SPOT, model_type::PHOTOMETRIC],
        )?;
        Ok(self.get(id)?.record.position)
    }

    /// `position` (set).
    ///
    /// # Errors
    /// Code 3 for an invalid point or another kind.
    pub fn set_position(&mut self, id: LightId, p: Point3) -> ApiResult<bool> {
        self.require_type(
            id,
            &[model_type::POINT, model_type::SPOT, model_type::PHOTOMETRIC],
        )?;
        finite_point(p)?;
        self.record_mut(id)?.position = p;
        Ok(true)
    }

    /// `direction` (directional, spot, photometric).
    ///
    /// # Errors
    /// Code 3 for another kind.
    pub fn direction(&self, id: LightId) -> ApiResult<Vector3> {
        self.require_type(
            id,
            &[
                model_type::DIRECTIONAL,
                model_type::SPOT,
                model_type::PHOTOMETRIC,
            ],
        )?;
        Ok(self.get(id)?.record.direction)
    }

    /// `direction` (set): a zero-length vector is refused.
    ///
    /// # Errors
    /// Code 3 for an invalid or zero vector or another kind.
    pub fn set_direction(&mut self, id: LightId, v: Vector3) -> ApiResult<bool> {
        self.require_type(
            id,
            &[
                model_type::DIRECTIONAL,
                model_type::SPOT,
                model_type::PHOTOMETRIC,
            ],
        )?;
        usable_direction(v)?;
        self.record_mut(id)?.direction = v;
        Ok(true)
    }

    /// `color` (point, spot, directional): the diffuse colour.
    ///
    /// # Errors
    /// Code 3 for a photometric light.
    pub fn color(&self, id: LightId) -> ApiResult<Color> {
        self.require_type(
            id,
            &[model_type::POINT, model_type::SPOT, model_type::DIRECTIONAL],
        )?;
        Ok(self.get(id)?.record.diffuse.to_color().rgb_only())
    }

    /// `color` (set): RGB used, alpha ignored; stored as diffuse and specular.
    ///
    /// # Errors
    /// Code 3 for a missing colour or a photometric light.
    pub fn set_color(&mut self, id: LightId, c: Option<Color>) -> ApiResult<bool> {
        self.require_type(
            id,
            &[model_type::POINT, model_type::SPOT, model_type::DIRECTIONAL],
        )?;
        let c = c.ok_or_else(|| ApiError::bad_call("the colour is missing"))?;
        let f = ColorF::from_color(c.rgb_only());
        let r = self.record_mut(id)?;
        r.diffuse = f;
        r.specular = f;
        Ok(true)
    }

    /// `intensity` of point, spot and directional lights: the multiplier (a 32-bit float
    /// widened); of photometric lights: the intensity number in its unit.
    ///
    /// # Errors
    /// Code 4 for a deleted light.
    pub fn intensity(&self, id: LightId) -> ApiResult<f64> {
        let r = &self.get(id)?.record;
        Ok(match &r.photometric {
            Some(p) => p.intensity,
            None => f64::from(r.multiplier),
        })
    }

    /// `intensity` (set): a plain store, no range check.
    ///
    /// # Errors
    /// Code 4 for a deleted light.
    pub fn set_intensity(&mut self, id: LightId, v: f64) -> ApiResult<bool> {
        let r = self.record_mut(id)?;
        match r.photometric.as_mut() {
            Some(p) => p.intensity = v,
            None => r.multiplier = v as f32,
        }
        Ok(true)
    }

    /// `SpotLight.hotspotConeAngle` / `SpotLightDistribution.hotspotConeAngle` (rad).
    ///
    /// # Errors
    /// Code 3 for a light without a spot cone.
    pub fn hotspot_cone_angle(&self, id: LightId) -> ApiResult<f64> {
        Ok(f64::from(self.spot_cone(id)?[0]))
    }

    /// The falloff angle (rad).
    ///
    /// # Errors
    /// As [`Self::hotspot_cone_angle`].
    pub fn falloff_cone_angle(&self, id: LightId) -> ApiResult<f64> {
        Ok(f64::from(self.spot_cone(id)?[1]))
    }

    fn spot_cone(&self, id: LightId) -> ApiResult<[f32; 2]> {
        let r = &self.get(id)?.record;
        let spot = r.model_type == model_type::SPOT
            || r.photometric
                .as_ref()
                .is_some_and(|p| p.distribution == LightDistributionType::Spot.value());
        if spot {
            Ok(r.spot_cone)
        } else {
            Err(ApiError::bad_call("the light has no spot cone"))
        }
    }

    /// Sets one member of the spot-cone pair (0 hotspot, 1 falloff): `0 ≤ v` required, the
    /// pair written back as 32-bit floats, no ordering check.
    ///
    /// # Errors
    /// Code 3 for a negative or NaN angle or a light without a spot cone.
    pub fn set_cone_angle(&mut self, id: LightId, which: usize, v: f64) -> ApiResult<bool> {
        let mut pair = self.spot_cone(id)?;
        not_negative(v, "the cone angle")?;
        pair[which.min(1)] = v as f32;
        self.record_mut(id)?.spot_cone = pair;
        Ok(true)
    }

    /// `PhotometricLight.distribution` type.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn distribution(&self, id: LightId) -> ApiResult<LightDistributionType> {
        let p = self.photometric(id)?;
        Ok(LightDistributionType::from_value(p.distribution)
            .unwrap_or(LightDistributionType::Uniform))
    }

    /// `setDistribution(type)`: 1..3 stored, anything else becomes uniform, no error.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn set_distribution(&mut self, id: LightId, kind: i32) -> ApiResult<LightDistributionType> {
        let stored = if (1..=3).contains(&kind) { kind } else { 0 };
        self.photometric_mut(id)?.distribution = stored;
        self.distribution(id)
    }

    /// `PhotometricLight.shape` type.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn shape(&self, id: LightId) -> ApiResult<LightShapeType> {
        let p = self.photometric(id)?;
        Ok(LightShapeType::from_value(p.shape).unwrap_or(LightShapeType::Point))
    }

    /// `setShape(type)`: 1..5 stored, anything else becomes point, no error. The shared
    /// dimension vector and the visibility flag are untouched.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn set_shape(&mut self, id: LightId, kind: i32) -> ApiResult<LightShapeType> {
        let stored = if (1..=5).contains(&kind) { kind } else { 0 };
        self.photometric_mut(id)?.shape = stored;
        self.shape(id)
    }

    /// A shape dimension: `Line.length`, `Disc.radius`, `Sphere.radius`, `Cylinder.radius`
    /// and `Rectangle.width` read component 0; `Rectangle.length` and `Cylinder.height`
    /// component 1.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn shape_dimension(&self, id: LightId, component: usize) -> ApiResult<f64> {
        Ok(self.photometric(id)?.shape_dimension[component.min(2)])
    }

    /// Sets a shape dimension: values that are not `≥ 0` are refused; 0 is accepted.
    ///
    /// # Errors
    /// Code 3 for a negative or NaN value or a non-photometric light.
    pub fn set_shape_dimension(
        &mut self,
        id: LightId,
        component: usize,
        v: f64,
    ) -> ApiResult<bool> {
        not_negative(v, "the shape dimension")?;
        self.photometric_mut(id)?.shape_dimension[component.min(2)] = v;
        Ok(true)
    }

    /// `LightShape.isVisible` (a light-level flag, kept across shape changes).
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn shape_visible(&self, id: LightId) -> ApiResult<bool> {
        Ok(self.photometric(id)?.object_visible)
    }

    /// `LightShape.isVisible` (set).
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn set_shape_visible(&mut self, id: LightId, v: bool) -> ApiResult<bool> {
        self.photometric_mut(id)?.object_visible = v;
        Ok(true)
    }

    /// `colorMode`.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn color_mode(&self, id: LightId) -> ApiResult<PhotometricColorMode> {
        let p = self.photometric(id)?;
        Ok(if p.color_unit == 1 {
            PhotometricColorMode::Rgb
        } else {
            PhotometricColorMode::Kelvin
        })
    }

    /// `colorMode` (set): a plain store.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn set_color_mode(&mut self, id: LightId, mode: PhotometricColorMode) -> ApiResult<bool> {
        self.photometric_mut(id)?.color_unit = mode.value();
        Ok(true)
    }

    /// `colorPreset`.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn color_preset(&self, id: LightId) -> ApiResult<i32> {
        Ok(self.photometric(id)?.color_preset)
    }

    /// `colorPreset` (set): a plain store.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn set_color_preset(&mut self, id: LightId, v: PhotometricColorPreset) -> ApiResult<bool> {
        self.photometric_mut(id)?.color_preset = v.value();
        Ok(true)
    }

    /// `temperature` (K).
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn temperature(&self, id: LightId) -> ApiResult<f64> {
        Ok(self.photometric(id)?.temperature)
    }

    /// `temperature` (set): a plain store, no range check.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn set_temperature(&mut self, id: LightId, v: f64) -> ApiResult<bool> {
        self.photometric_mut(id)?.temperature = v;
        Ok(true)
    }

    /// `colorShift`.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn color_shift(&self, id: LightId) -> ApiResult<i32> {
        Ok(self.photometric(id)?.color_shift)
    }

    /// `colorShift` (set): a plain store.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn set_color_shift(&mut self, id: LightId, v: PhotometricColorShift) -> ApiResult<bool> {
        self.photometric_mut(id)?.color_shift = v.value();
        Ok(true)
    }

    /// `intensityUnit`.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn intensity_unit(&self, id: LightId) -> ApiResult<i32> {
        Ok(self.photometric(id)?.intensity_unit)
    }

    /// `intensityUnit` (set): stores the unit only, so the intensity number is
    /// reinterpreted in the new unit.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn set_intensity_unit(
        &mut self,
        id: LightId,
        v: PhotometricIntensityUnit,
    ) -> ApiResult<bool> {
        self.photometric_mut(id)?.intensity_unit = v.value();
        Ok(true)
    }

    /// `rgbColor`: the diffuse colour.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn rgb_color(&self, id: LightId) -> ApiResult<Color> {
        self.photometric(id)?;
        Ok(self.get(id)?.record.diffuse.to_color().rgb_only())
    }

    /// `rgbColor` (set): stored as diffuse and specular, ambient set to black.
    ///
    /// # Errors
    /// Code 3 for a missing colour or a non-photometric light.
    pub fn set_rgb_color(&mut self, id: LightId, c: Option<Color>) -> ApiResult<bool> {
        self.photometric(id)?;
        let c = c.ok_or_else(|| ApiError::bad_call("the colour is missing"))?;
        let f = ColorF::from_color(c.rgb_only());
        let r = self.record_mut(id)?;
        r.diffuse = f;
        r.specular = f;
        r.ambient = ColorF::new(0.0, 0.0, 0.0, 1.0);
        Ok(true)
    }

    /// `filterColor`.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn filter_color(&self, id: LightId) -> ApiResult<Color> {
        Ok(self.photometric(id)?.filter.to_color().rgb_only())
    }

    /// `filterColor` (set): RGB only, a plain store.
    ///
    /// # Errors
    /// Code 3 for a missing colour or a non-photometric light.
    pub fn set_filter_color(&mut self, id: LightId, c: Option<Color>) -> ApiResult<bool> {
        let c = c.ok_or_else(|| ApiError::bad_call("the colour is missing"))?;
        self.photometric_mut(id)?.filter = ColorF::from_color(c.rgb_only());
        Ok(true)
    }

    /// `WebLightDistribution.iesProfileData`: the stored profile text, empty when none.
    ///
    /// # Errors
    /// Code 3 for a non-photometric light.
    pub fn ies_profile_data(&self, id: LightId) -> ApiResult<String> {
        Ok(self
            .photometric(id)?
            .ies
            .as_ref()
            .filter(|p| !p.data.is_empty())
            .map(|p| String::from_utf8_lossy(&p.data).into_owned())
            .unwrap_or_default())
    }

    /// `WebLightDistribution.iesProfileData` (set): `None` or empty removes the profile. A
    /// string naming an existing regular file is read whole (and the path recorded);
    /// otherwise the string itself is the profile. The profile is stored verbatim (no
    /// parsing) and the distribution switches to web.
    ///
    /// # Errors
    /// Code 3 when an existing file cannot be read; code 2 when the profile data is empty
    /// (an empty file); code 3 for a non-photometric light.
    pub fn set_ies_profile_data(&mut self, id: LightId, value: Option<&str>) -> ApiResult<bool> {
        self.photometric(id)?;
        let Some(value) = value.filter(|v| !v.is_empty()) else {
            self.photometric_mut(id)?.ies = None;
            return Ok(true);
        };
        let path = Path::new(value);
        let profile = if path.is_file() {
            let data = std::fs::read(path)
                .map_err(|_| ApiError::bad_call("the IES file could not be read"))?;
            IesProfile {
                data,
                file_name: Some(value.to_owned()),
            }
        } else {
            IesProfile {
                data: value.as_bytes().to_vec(),
                file_name: None,
            }
        };
        if profile.data.is_empty() {
            return Err(ApiError::internal("the IES profile is empty"));
        }
        let p = self.photometric_mut(id)?;
        p.ies = Some(profile);
        p.distribution = LightDistributionType::Web.value();
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn creation_defaults() {
        let mut l = Lights::new(true);
        let p = l.add_point_light(Point3::new(1.0, 2.0, 3.0)).unwrap();
        let s = l
            .add_spot_light(Point3::ORIGIN, Vector3::new(0.0, 0.0, -1.0))
            .unwrap();
        let f = l.add_photometric_light(Point3::ORIGIN, Vector3::Z).unwrap();
        assert_eq!(l.get(p).unwrap().name(), "Light1");
        assert_eq!(l.get(f).unwrap().name(), "Light3");
        assert_eq!(l.intensity(p).unwrap(), 1500.0);
        assert_eq!(l.intensity(s).unwrap(), 1500.0);
        assert_eq!(l.hotspot_cone_angle(s).unwrap(), 0.5);
        assert_eq!(l.falloff_cone_angle(s).unwrap(), 1.0);
        assert_eq!(l.color(p).unwrap(), Color::WHITE);
        assert_eq!(l.get(p).unwrap().record().attenuation, [0.0, 0.0, 1.0]);
        assert_eq!(l.get(p).unwrap().light_type(), LightType::Point);
        // Photometric defaults.
        assert_eq!(l.intensity(f).unwrap(), 1500.0);
        assert_eq!(l.temperature(f).unwrap(), 3500.0);
        assert_eq!(l.distribution(f).unwrap(), LightDistributionType::Uniform);
        assert_eq!(l.shape(f).unwrap(), LightShapeType::Point);
        assert!(!l.shape_visible(f).unwrap());
        assert_eq!(l.color_mode(f).unwrap(), PhotometricColorMode::Kelvin);
        assert_eq!(l.filter_color(f).unwrap(), Color::WHITE);
        assert_eq!(l.get(f).unwrap().record().multiplier, 1.0);
        // A photometric spot distribution keeps the constructor cone.
        l.set_distribution(f, 2).unwrap();
        assert!((l.hotspot_cone_angle(f).unwrap() - 0.3).abs() < 1e-7);
        assert!((l.falloff_cone_angle(f).unwrap() - 0.5).abs() < 1e-7);
    }

    #[test]
    fn eight_light_limit_and_counter() {
        let mut l = Lights::new(true);
        let ids: Vec<LightId> = (0..8)
            .map(|_| l.add_point_light(Point3::ORIGIN).unwrap())
            .collect();
        assert!(l.add_point_light(Point3::ORIGIN).is_err());
        assert_eq!(l.count(), 8);
        l.delete(ids[0]).unwrap();
        let n = l.add_point_light(Point3::ORIGIN).unwrap();
        // Creation numbers are never reused.
        assert_eq!(l.get(n).unwrap().name(), "Light9");
        assert!(l.copy(n).is_err());
    }

    #[test]
    fn directional_lights_cannot_be_added() {
        let mut l = Lights::new(true);
        assert_eq!(
            l.add_directional_light(Vector3::X)
                .unwrap_err()
                .code_value(),
            3
        );
        let p = l.add_point_light(Point3::ORIGIN).unwrap();
        assert_eq!(l.get(p).unwrap().name(), "Light1");
        let d = l
            .insert_record(LightRecord::created(
                model_type::DIRECTIONAL,
                Point3::ORIGIN,
                Vector3::X,
                true,
            ))
            .unwrap();
        assert_eq!(l.get(d).unwrap().light_type(), LightType::Directional);
        assert_eq!(l.intensity(d).unwrap(), 1500.0);
        assert_eq!(l.get(d).unwrap().record().attenuation, [1.0, 0.0, 0.0]);
        assert!(l.position(d).is_err());
    }

    #[test]
    fn zero_direction_fails_after_creation() {
        let mut l = Lights::new(true);
        let r = l.add_spot_light(Point3::ORIGIN, Vector3::ZERO);
        assert_eq!(r.unwrap_err().code_value(), 3);
        // The light was created before the direction setter refused the vector.
        assert_eq!(l.count(), 1);
    }

    #[test]
    fn cones_are_stored_as_floats_without_ordering() {
        let mut l = Lights::new(true);
        let s = l.add_spot_light(Point3::ORIGIN, Vector3::X).unwrap();
        l.set_cone_angle(s, 0, 4.0).unwrap();
        assert_eq!(l.hotspot_cone_angle(s).unwrap(), 4.0);
        assert_eq!(l.falloff_cone_angle(s).unwrap(), 1.0);
        l.set_cone_angle(s, 1, 0.1).unwrap();
        assert_eq!(l.falloff_cone_angle(s).unwrap(), f64::from(0.1f32));
        assert!(l.set_cone_angle(s, 1, -0.1).is_err());
        assert!(l.set_cone_angle(s, 1, f64::NAN).is_err());
        let p = l.add_point_light(Point3::ORIGIN).unwrap();
        assert!(l.set_cone_angle(p, 0, 0.2).is_err());
    }

    #[test]
    fn shapes_share_one_dimension_vector() {
        let mut l = Lights::new(true);
        let f = l.add_photometric_light(Point3::ORIGIN, Vector3::Z).unwrap();
        assert_eq!(l.set_shape(f, 9).unwrap(), LightShapeType::Point);
        assert_eq!(l.set_shape(f, 2).unwrap(), LightShapeType::Disc);
        l.set_shape_visible(f, true).unwrap();
        l.set_shape_dimension(f, 0, 2.5).unwrap();
        assert_eq!(l.set_shape(f, 3).unwrap(), LightShapeType::Rectangle);
        // The disc radius is the rectangle width.
        assert_eq!(l.shape_dimension(f, 0).unwrap(), 2.5);
        assert!(l.shape_visible(f).unwrap());
        assert!(l.set_shape_dimension(f, 1, -1.0).is_err());
        l.set_shape_dimension(f, 1, 0.0).unwrap();
        assert_eq!(
            l.set_distribution(f, -4).unwrap(),
            LightDistributionType::Uniform
        );
    }

    #[test]
    fn photometric_plain_stores() {
        let mut l = Lights::new(true);
        let f = l.add_photometric_light(Point3::ORIGIN, Vector3::Z).unwrap();
        l.set_intensity(f, 800.0).unwrap();
        l.set_intensity_unit(f, PhotometricIntensityUnit::Watt)
            .unwrap();
        assert_eq!(l.intensity(f).unwrap(), 800.0);
        l.set_temperature(f, -5.0).unwrap();
        assert_eq!(l.temperature(f).unwrap(), -5.0);
        l.set_rgb_color(f, Some(Color::new(10, 20, 30, 0))).unwrap();
        assert_eq!(l.rgb_color(f).unwrap(), Color::new(10, 20, 30, 255));
        assert_eq!(
            l.get(f).unwrap().record().ambient,
            ColorF::new(0.0, 0.0, 0.0, 1.0)
        );
        assert!(l.set_rgb_color(f, None).is_err());
        l.set_color_mode(f, PhotometricColorMode::Rgb).unwrap();
        let e = l.get(f).unwrap().record().emission_color();
        assert!((e[0] - 10.0 / 255.0).abs() < 1e-6);
    }

    #[test]
    fn ies_profiles_are_stored_verbatim() {
        let mut l = Lights::new(true);
        let f = l.add_photometric_light(Point3::ORIGIN, Vector3::Z).unwrap();
        assert_eq!(l.ies_profile_data(f).unwrap(), "");
        l.set_ies_profile_data(f, Some("not really IES")).unwrap();
        assert_eq!(l.ies_profile_data(f).unwrap(), "not really IES");
        assert_eq!(l.distribution(f).unwrap(), LightDistributionType::Web);
        let dir = std::env::temp_dir().join(format!("cw-render-ies-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("lamp.ies");
        std::fs::write(&file, b"IESNA:LM-63-2002\n").unwrap();
        l.set_ies_profile_data(f, file.to_str()).unwrap();
        assert_eq!(l.ies_profile_data(f).unwrap(), "IESNA:LM-63-2002\n");
        let empty = dir.join("empty.ies");
        std::fs::write(&empty, b"").unwrap();
        assert_eq!(
            l.set_ies_profile_data(f, empty.to_str())
                .unwrap_err()
                .code_value(),
            2
        );
        l.set_ies_profile_data(f, Some("")).unwrap();
        assert_eq!(l.ies_profile_data(f).unwrap(), "");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn names_copy_and_rename() {
        let mut l = Lights::new(true);
        let a = l.add_point_light(Point3::ORIGIN).unwrap();
        let b = l.copy(a).unwrap();
        assert_eq!(l.get(b).unwrap().name(), "Light1 (1)");
        assert!(l.set_name(b, "Light1").is_err());
        assert!(l.set_name(b, "").is_err());
        l.set_name(b, "Key").unwrap();
        assert!(l.item_by_name("Key").is_some());
        l.set_suppressed(a, true).unwrap();
        assert!(l.item(0).unwrap().is_suppressed());
        assert!(l.item(5).is_err());
    }
}
