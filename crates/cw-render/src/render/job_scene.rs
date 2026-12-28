//! A local render's tracer scene from a design's render settings and the view being
//! rendered.
//!
//! The render job states the camera as the view's eye, target and up with one extent:
//! for a perspective view the horizontal field of view of the viewport
//! ([`horizontal_field_of_view`]), which the render keeps horizontal at its own aspect;
//! for an orthographic view the width that field covers at the target
//! ([`orthographic_width`]). Depth of field passes an aperture of twice the setting's blur,
//! focused at the target.
//!
//! The scene file states the rest:
//! - the environment: the selected library or custom map (the first studio when there is
//!   none), its illuminance the scene's brightness and its centre angle the environment's
//!   angle less the light angle, wrapped to [−π, π];
//! - the exposure: the tone mapper's exposure value is `0.526 − cameraExposure`;
//! - the ground: shown with the scene's ground setting, at the model's lowest point plus the
//!   ground offset; a solid-colour background makes it a matte object of the background's
//!   colour, an environment background de-lights the environment onto it; a flattened
//!   ground projects the environment from the ground position.

use std::f64::consts::PI;
use std::sync::Arc;

use cw_math::{Point3, Vector3};

use super::envlib;
use super::scene::SceneSettings;
use super::trace::bsdf::Ndf;
use super::trace::env::LatLong;
use super::trace::material::{Ground, GroundShading, Material};
use super::trace::scene::{
    Background, Camera, Environment, Light, Mesh, Projection, Scene, model_bounds,
};
use super::trace::tonemap::{self, ToneMap};
use super::trace::vec::V3;
use crate::enums::RenderSceneBackgroundType;
use crate::scene_mesh::{SceneBody, effective_level, trace_mesh};

/// The environment a scene without one renders with.
pub const FALLBACK_ENVIRONMENT: &str = "Studio1";

/// The exposure value the tone mapper adds to the negated camera exposure.
pub const EXPOSURE_BASE: f32 = 0.526;

/// The view a render is taken from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RenderView {
    /// Eye (cm).
    pub eye: Point3,
    /// Target (cm).
    pub target: Point3,
    /// Up.
    pub up: Vector3,
    /// The view's vertical field of view (rad), as its perspective angle.
    pub perspective_angle: f64,
    /// Whether the view is orthographic.
    pub orthographic: bool,
    /// The viewport's width and height (pixels).
    pub viewport: (u32, u32),
}

/// The horizontal field of view of `view`'s viewport: the job's perspective extent.
#[must_use]
pub fn horizontal_field_of_view(view: &RenderView) -> f64 {
    let (w, h) = view.viewport;
    (2.0 * ((view.perspective_angle / 2.0).tan() * f64::from(w) / f64::from(h.max(1))).atan()).abs()
}

/// The width an orthographic `view` shows: the width its horizontal field of view covers
/// at the target.
#[must_use]
pub fn orthographic_width(view: &RenderView) -> f64 {
    2.0 * view.eye.distance_to(view.target) * (horizontal_field_of_view(view) / 2.0).tan()
}

#[allow(clippy::cast_possible_truncation)]
fn v3(p: Point3) -> V3 {
    V3::new(p.x as f32, p.y as f32, p.z as f32)
}

#[allow(clippy::cast_possible_truncation)]
fn v3v(p: Vector3) -> V3 {
    V3::new(p.x as f32, p.y as f32, p.z as f32)
}

/// The tracer camera of `view` for a `width` × `height` image: the horizontal extent
/// kept, the vertical one following the image's aspect.
#[must_use]
#[allow(clippy::cast_possible_truncation)]
pub fn camera(view: &RenderView, settings: &SceneSettings, width: u32, height: u32) -> Camera {
    let aspect = f64::from(height) / f64::from(width.max(1));
    let projection = if view.orthographic {
        Projection::Orthographic {
            height: (orthographic_width(view) * aspect) as f32,
        }
    } else {
        let h = horizontal_field_of_view(view);
        Projection::Perspective {
            fov_y: (2.0 * ((h / 2.0).tan() * aspect).atan()) as f32,
        }
    };
    let mut c = Camera::look_at(v3(view.eye), v3(view.target), v3v(view.up), projection);
    if settings.is_depth_of_field_enabled() && !view.orthographic {
        // The job's aperture is twice the blur, read as the lens diameter.
        let aperture = 2.0 * settings.depth_of_field_blur() as f32;
        c.lens_radius = aperture / 2.0;
        c.focal_distance = view.eye.distance_to(view.target) as f32;
    }
    c
}

/// The environment's centre angle: its own angle (the library's centre angle, negated)
/// less the light angle, wrapped to [−π, π].
#[must_use]
pub fn center_angle(settings: &SceneSettings) -> f64 {
    let mut a = settings.environment_angle() - settings.light_angle();
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

/// The environment map of `settings`: a custom environment's file, the library map of the
/// selected environment, or the fallback studio's.
fn environment_map(settings: &SceneSettings) -> Option<Arc<LatLong>> {
    if let Some(e) = settings.environment() {
        if e.is_custom {
            if let Some(m) = e.file.as_deref().and_then(|f| LatLong::load(f).ok()) {
                return Some(Arc::new(m));
            }
        } else if let Some(m) = envlib::find(&e.id).and_then(|d| d.radiance_map().ok()) {
            return Some(m);
        }
    }
    envlib::find(FALLBACK_ENVIRONMENT).and_then(|d| d.radiance_map().ok())
}

/// The tone mapper of `settings`: the camera tone mapping at the scene's base exposure, in its
/// colour-preserving form (a scene's camera tone map selects the renderer's first tone
/// mapper, the one that preserves colour; the scene writer's solid ground colour is that
/// mapper's inverse too).
#[must_use]
#[allow(clippy::cast_possible_truncation)]
pub fn tone(settings: &SceneSettings) -> ToneMap {
    ToneMap {
        ev: EXPOSURE_BASE - settings.camera_exposure() as f32,
        color_preserving: true,
    }
}

/// The solid background's display colour, when the background is a solid colour.
fn solid_background(settings: &SceneSettings) -> Option<[u8; 3]> {
    (settings.background_type() == RenderSceneBackgroundType::SolidColor)
        .then(|| settings.background_solid_color().ok())
        .flatten()
        .map(|c| [c.red, c.green, c.blue])
}

/// The ground's quad and material for meshes `meshes`, when the ground is shown.
fn ground(
    settings: &SceneSettings,
    meshes: &[Mesh],
    environment: &Environment,
    tone: ToneMap,
    material: usize,
) -> Option<(Mesh, Material)> {
    if !settings.is_ground_displayed() {
        return None;
    }
    let (lo, hi) = model_bounds(meshes)?;
    #[allow(clippy::cast_possible_truncation)]
    let height = settings.ground_offset() as f32 + lo.z;
    let center = V3::new((lo.x + hi.x) * 0.5, (lo.y + hi.y) * 0.5, height);
    let radius = (hi - lo).length() * 0.5;
    let solid = solid_background(settings);
    let reflections = settings.is_ground_reflections();
    let fade = reflections && solid.is_none();
    #[allow(clippy::cast_possible_truncation)]
    let g = Ground {
        cull_backface: true,
        shading: match solid {
            Some(c) => GroundShading::SolidColorHdr(tonemap::display_to_scene_radiance(c, tone.ev)),
            None => GroundShading::Delighting,
        },
        reflections,
        f0: 0.04,
        roughness: settings.ground_roughness() as f32,
        ndf: Ndf::Ggx,
        fade,
        pivot: if settings.is_ground_flattened() {
            settings.ground_position().ok().map(v3)
        } else {
            None
        },
        center,
        radius,
        sky_color: environment.sky_color(),
        env_gain: environment.gain,
        fade_scales: [3.0, 10.0, 11.0],
        tone,
        matte: solid.is_some(),
    };
    // A quad 22 radii across, just under the ground height.
    let r = 11.0 * radius;
    let z = height - (height.abs() * 1.0e-4).max(1.0e-4);
    let c = V3::new(center.x, center.y, z);
    let quad = Mesh {
        positions: vec![
            c + V3::new(-r, -r, 0.0),
            c + V3::new(r, -r, 0.0),
            c + V3::new(r, r, 0.0),
            c + V3::new(-r, r, 0.0),
        ],
        indices: vec![[0, 1, 2], [0, 2, 3]],
        material,
        is_ground: true,
        ..Mesh::default()
    };
    Some((quad, Material::Ground(Box::new(g))))
}

/// The tracer scene of `bodies` rendered from `view` at `width` × `height` with `settings`
/// and `lights`.
///
/// # Errors
/// A face the faceter cannot evaluate.
#[allow(clippy::cast_possible_truncation)]
pub fn build(
    bodies: Vec<SceneBody<'_>>,
    settings: &SceneSettings,
    view: &RenderView,
    width: u32,
    height: u32,
    lights: Vec<Light>,
) -> cw_translators::Result<Scene> {
    let mut meshes = Vec::with_capacity(bodies.len() + 1);
    let mut materials = Vec::with_capacity(bodies.len() + 1);
    for b in bodies {
        meshes.push(trace_mesh(
            b.body,
            effective_level(b.level),
            materials.len(),
        )?);
        materials.push(b.material);
    }
    let tone = tone(settings);
    let map = environment_map(settings).unwrap_or_else(|| Arc::new(LatLong::constant(V3::ONE)));
    let gain = map.illuminance_gain(settings.brightness() as f32);
    let environment = Environment::new(
        map,
        Environment::rotation(center_angle(settings) as f32),
        gain,
    );
    if let Some((quad, material)) = ground(settings, &meshes, &environment, tone, materials.len()) {
        meshes.push(quad);
        materials.push(material);
    }
    let background = match solid_background(settings) {
        Some(c) => Background::Color(V3::new(
            f32::from(c[0]) / 255.0,
            f32::from(c[1]) / 255.0,
            f32::from(c[2]) / 255.0,
        )),
        None => Background::Environment,
    };
    Ok(Scene::new(
        meshes,
        materials,
        camera(view, settings, width, height),
        environment,
        background,
        lights,
        tone,
    ))
}

/// Resolve a photometric emitter in the same illuminance units as
/// the environment. Integrate the spot's smoothstep in cosine space: the
/// transition interval contributes half as much flux as its full cone.
#[allow(clippy::cast_possible_truncation)]
fn photometric(r: &super::LightRecord, color: V3) -> crate::ApiResult<Light> {
    use crate::enums::PhotometricIntensityUnit as Unit;
    let p = r
        .photometric
        .as_ref()
        .ok_or_else(|| crate::ApiError::internal("missing photometric record"))?;
    use super::trace::{
        bsdf::Frame,
        emitter::{Emitter, Pattern, Shape},
    };
    let [width, height, _] = p.shape_dimension.map(|v| v as f32);
    if !width.is_finite() || !height.is_finite() || width < 0. || height < 0. {
        return Err(crate::ApiError::bad_call("invalid lamp dimensions"));
    }
    let surface = match p.shape {
        0 => None,
        1 => Some(Shape::Line(width)),
        2 => Some(Shape::Disc(width)),
        3 => Some(Shape::Rectangle(width, height)),
        4 => Some(Shape::Sphere(width)),
        5 => Some(Shape::Cylinder(width, height)),
        _ => return Err(crate::ApiError::bad_call("invalid lamp geometry")),
    };
    let [inner, outer] = r.spot_cone.map(|angle| (angle * 0.5).cos());
    let mut web_angle = 0.;
    let profile = if p.distribution == 3 {
        let blob = p
            .ies
            .as_ref()
            .ok_or_else(|| crate::ApiError::bad_call("missing photometric web"))?;
        let table = super::trace::ies::Web::parse(&blob.data)?;
        web_angle = table.solid_angle;
        Some(Pattern::Web(Arc::new(table)))
    } else {
        None
    };
    let angle = match p.distribution {
        0 if matches!(surface, Some(Shape::Disc(_) | Shape::Rectangle(..))) => 2. * PI,
        0 if matches!(surface, Some(Shape::Cylinder(..))) => PI * PI,
        0 => 4. * PI,
        1 => PI,
        2 => PI * (2. - f64::from(inner) - f64::from(outer)),
        3 => web_angle,
        _ => return Err(crate::ApiError::bad_call("invalid light distribution")),
    };
    let candela = match Unit::from_value(p.intensity_unit) {
        Some(Unit::Candela) => p.intensity,
        Some(Unit::Lux) => p.intensity * p.extra[0].powi(2),
        Some(Unit::Lumen) => p.intensity / angle,
        Some(Unit::Watt) => p.intensity * p.extra[1] / angle,
        None => return Err(crate::ApiError::bad_call("invalid photometric unit")),
    };
    // Inverse-square attenuation in the tracer uses centimeters.
    let scale = (candela * 10000.) as f32;
    if !scale.is_finite() {
        return Err(crate::ApiError::bad_call("invalid photometric intensity"));
    }
    let intensity = color * V3::new(p.filter.r, p.filter.g, p.filter.b) * scale;
    let position = v3(r.position);
    let direction = v3v(r.direction).normalize();
    if surface.is_some() || profile.is_some() {
        let shape = surface.unwrap_or(Shape::Point);
        let normal = if direction == V3::ZERO {
            V3::new(0., 0., -1.)
        } else {
            direction
        };
        let frame = Frame::from_normal_tangent(normal, v3v(p.up).cross(normal));
        let pattern = match p.distribution {
            1 => Pattern::Diffuse,
            2 => Pattern::Cone(inner, outer),
            3 => profile.ok_or_else(|| crate::ApiError::bad_call("invalid distribution"))?,
            _ => Pattern::Uniform,
        };
        return Ok(Light::Extended(Emitter {
            origin: position,
            frame,
            shape,
            pattern,
            intensity,
            visible: p.object_visible,
        }));
    }
    Ok(match p.distribution {
        1 => Light::Diffuse {
            position,
            direction,
            intensity,
        },
        2 => Light::Spot {
            position,
            direction,
            intensity,
            cos_inner: inner,
            cos_outer: outer,
        },
        _ => Light::Point {
            position,
            intensity,
        },
    })
}

/// The active point, spot and distant lights in a design's scene.
///
/// # Errors
/// Invalid lamp parameters or missing or malformed photometry.
pub fn scene_lights(lights: &super::Lights) -> crate::ApiResult<Vec<Light>> {
    use crate::enums::LightType;
    if !lights.is_light_bulb_on() {
        return Ok(Vec::new());
    }
    lights
        .lights()
        .iter()
        .filter(|l| !l.is_suppressed() && l.record().enabled)
        .map(|l| {
            let r = l.record();
            let [red, green, blue, _] = r.emission_color();
            let intensity = V3::new(red, green, blue) * r.multiplier;
            let position = v3(r.position);
            Ok(match r.light_type() {
                LightType::Point => Light::Point {
                    position,
                    intensity,
                },
                LightType::Directional => Light::Directional {
                    direction: v3v(r.direction).normalize(),
                    irradiance: intensity,
                },
                LightType::Spot => Light::Spot {
                    position,
                    direction: v3v(r.direction).normalize(),
                    intensity,
                    cos_inner: (0.5 * r.spot_cone[0]).cos(),
                    cos_outer: (0.5 * r.spot_cone[1]).cos(),
                },
                LightType::Photometric => photometric(r, intensity)?,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::Lights;
    #[test]
    fn photometric_units_and_diffuse_falloff() {
        use crate::enums::{PhotometricColorMode, PhotometricIntensityUnit as Unit};
        let mut lights = Lights::new(true);
        let id = lights
            .add_photometric_light(Point3::ORIGIN, Vector3::Z)
            .unwrap();
        lights
            .set_color_mode(id, PhotometricColorMode::Rgb)
            .unwrap();
        for (unit, value) in [
            (Unit::Candela, 15.),
            (Unit::Lux, 15.),
            (Unit::Lumen, 60. * PI),
            (Unit::Watt, 4. * PI),
        ] {
            lights.set_intensity_unit(id, unit).unwrap();
            lights.set_intensity(id, value).unwrap();
            let l = &scene_lights(&lights).unwrap()[0];
            let (_, _, energy) = l.sample(V3::new(0., 0., 100.)).unwrap();
            assert!((energy.x - 15.).abs() < 1e-5);
        }
        lights.set_distribution(id, 1).unwrap();
        let l = &scene_lights(&lights).unwrap()[0];
        assert!(l.sample(V3::new(0., 0., -100.)).is_none());
        let (_, _, energy) = l.sample(V3::new(80., 0., 60.)).unwrap();
        assert!((energy.x - 36.).abs() < 1e-4);
    }

    #[test]
    fn embedded_ies_distributes_flux_in_the_lamp_frame() {
        use crate::enums::{PhotometricColorMode, PhotometricIntensityUnit as Unit};
        let mut lights = Lights::new(true);
        let key = lights
            .add_photometric_light(Point3::ORIGIN, Vector3::X)
            .unwrap();
        lights
            .set_color_mode(key, PhotometricColorMode::Rgb)
            .unwrap();
        lights.set_intensity_unit(key, Unit::Lumen).unwrap();
        lights.set_intensity(key, 20. * PI).unwrap();
        let profile = "IESNA:LM-63-2002\nTILT=NONE\n1 200 1 2 1 1 2 0 0 0\n1 1 6\n0 90 0 30 30";
        lights.set_ies_profile_data(key, Some(profile)).unwrap();
        let l = &scene_lights(&lights).unwrap()[0];
        let (_, _, e) = l.sample(V3::new(100., 0., 0.)).unwrap();
        assert!((e.x - 10.).abs() < 1e-5);
        assert!(l.sample(V3::new(-100., 0., 0.)).is_none());
        lights.set_ies_profile_data(key, Some("invalid")).unwrap();
        assert!(scene_lights(&lights).is_err());
    }

    #[test]
    fn area_samples_span_the_surface_and_preserve_far_field_intensity() {
        use super::super::trace::{rng::Rng, vec::Ray};
        use crate::enums::{PhotometricColorMode, PhotometricIntensityUnit as Unit};
        let mut lamps = Lights::new(true);
        let key = lamps
            .add_photometric_light(Point3::ORIGIN, Vector3::Z)
            .unwrap();
        lamps
            .set_color_mode(key, PhotometricColorMode::Rgb)
            .unwrap();
        lamps.set_intensity_unit(key, Unit::Candela).unwrap();
        lamps.set_intensity(key, 10.).unwrap();
        lamps.set_shape_dimension(key, 0, 2.).unwrap();
        lamps.set_shape_dimension(key, 1, 6.).unwrap();
        lamps.set_shape_visible(key, true).unwrap();
        let mut rng = Rng::new(1, 4);
        for shape in 1..=5 {
            lamps.set_shape(key, shape).unwrap();
            let Light::Extended(source) = &scene_lights(&lamps).unwrap()[0] else {
                panic!()
            };
            let dir = if shape == 5 {
                V3::new(1., 0., 0.)
            } else {
                V3::new(0., 0., 1.)
            };
            let mut total = 0.;
            let mut spread = 0.;
            for _ in 0..32768 {
                if let Some((wi, d, li)) = source.sample(dir * 100., rng.next_2d()) {
                    total += li.x;
                    spread += (dir * 100. + wi * d).length();
                }
            }
            assert!(spread > 100.);
            assert!(
                (total / 32768. - 10.).abs() < 0.35,
                "shape {shape}: {}",
                total / 32768.
            );
            if shape != 1 {
                let (t, color) = source
                    .hit(Ray {
                        origin: dir * 100.,
                        dir: -dir,
                    })
                    .unwrap();
                assert!((98. ..=100.).contains(&t) && color.x > 0.);
            }
        }
    }

    #[test]
    fn active_lights_use_world_space_and_the_scene_switches() {
        let mut lights = Lights::new(true);
        let id = lights.add_point_light(Point3::new(4., 2., 3.)).unwrap();
        lights.set_intensity(id, 8.).unwrap();
        lights.add_spot_light(Point3::ORIGIN, Vector3::Z).unwrap();
        let traced = scene_lights(&lights).unwrap();
        let (dir, dist, energy) = traced[0].sample(V3::new(2., 2., 3.)).unwrap();
        assert_eq!((dir, dist, energy), (V3::new(1., 0., 0.), 2., V3::ONE * 2.));
        assert!(traced[1].sample(V3::new(0., 0., 1.)).is_some());
        assert!(traced[1].sample(V3::new(1., 0., 0.)).is_none());
        lights.set_suppressed(id, true).unwrap();
        assert_eq!(scene_lights(&lights).unwrap().len(), 1);
        lights.set_light_bulb_on(false);
        assert!(scene_lights(&lights).unwrap().is_empty());
    }
}
