//! A solid background and the solid-colour ground composite in display space: the background
//! shows as its own colour, and the ground away from the model's shadow too, at any exposure
//! (as the reference renderer's images do: its ground keeps grey 178 from exposure 9.5 to 14,
//! shadows included).

use cw_brep::BRepBody;
use cw_features::extrude::{ExtrudeFeatures, FeatureOperations, ProfileGeometry, ProfileShape};
use cw_features::{Component, ValueInput};
use cw_math::{Point3, Vector3};
use cw_render::host::Color;
use cw_render::render::appearance::library_material;
use cw_render::render::job_scene::{self, RenderView};
use cw_render::render::scene::{RenderEnvironments, RenderPreferences};
use cw_render::render::trace::render::{self, Image, Options};
use cw_render::scene_mesh::SceneBody;

fn box_body() -> BRepBody {
    let mut c = Component::new();
    let p = c.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Polygon {
            points: vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(4.0, 0.0, 0.0),
                Point3::new(4.0, 3.0, 0.0),
                Point3::new(0.0, 3.0, 0.0),
            ],
            closed: true,
        },
    });
    let id = ExtrudeFeatures::add_simple(
        &mut c,
        Some(p),
        Some(ValueInput::Real(2.0)),
        FeatureOperations::NewBodyFeatureOperation,
    )
    .unwrap();
    BRepBody::from_built_topology(c.compute_extrude(id).unwrap().topology.unwrap())
}

/// The box in satin steel, from the view the reference renders used, on a solid background.
fn render(color: [u8; 3], exposure: f64, ground: bool) -> Image {
    let body = box_body();
    let mut prefs = RenderPreferences::factory();
    prefs.background_is_environment = false;
    let lib = RenderEnvironments::builtin();
    let mut settings = cw_render::render::scene::SceneSettings::for_new_design(
        &prefs,
        &lib,
        Vector3::new(0.0, 0.0, 1.0),
    );
    settings.set_camera_exposure(exposure);
    settings
        .set_background_solid_color(Some(Color::new(color[0], color[1], color[2], 255)))
        .unwrap();
    settings.set_ground_displayed(ground);
    let view = RenderView {
        eye: Point3::new(
            8.524_732_552_438_25,
            -5.840_324_121_493_04,
            5.893_549_414_328_675,
        ),
        target: Point3::new(2.0, 1.5, 1.0),
        up: Vector3::new(0.0, 0.0, 1.0),
        perspective_angle: 0.394_791_119_699_762,
        orthographic: false,
        viewport: (1136, 697),
    };
    let (w, h) = (40, 30);
    let material = library_material("Prism-256").expect("satin steel");
    let scene = job_scene::build(
        vec![SceneBody {
            body: &body,
            level: None,
            material,
        }],
        &settings,
        &view,
        w,
        h,
        vec![],
    )
    .unwrap();
    let opts = Options {
        width: w as usize,
        height: h as usize,
        target_pnr: render::pnr_with_noise_reduction(render::pnr_from_local_quality(25.0), 1.0),
        noise_reduction: 1.0,
        max_runtime: None,
        seed: 1,
        endless: false,
    };
    render::render(&scene, &opts, &mut |_| true)
}

fn byte(img: &Image, x: usize, y: usize) -> [u8; 3] {
    let p = img.rgba[y * img.width + x];
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    [0, 1, 2].map(|c| (p[c].clamp(0.0, 1.0) * 255.0 + 0.5) as u8)
}

#[test]
fn far_ground_keeps_the_background_colour_at_any_exposure() {
    // At exposure 14 the ground's albedo would clamp (its colour turned into radiance is
    // brighter than the environment lights it): shaded plainly it would show far darker.
    let a = render([178, 178, 178], 9.5, true);
    let b = render([178, 178, 178], 14.0, true);
    // The top corners are ground well away from the box (the box hides a sliver of the sky
    // from them: 177 or 178, as in the reference images).
    for x in [0, 39] {
        for img in [&a, &b] {
            let p = byte(img, x, 0);
            assert!(p.iter().all(|&c| (177..=178).contains(&c)), "x {x}: {p:?}");
        }
    }
}

#[test]
fn bare_background_shows_its_own_colour() {
    for exposure in [9.5, 14.0] {
        let img = render([40, 90, 200], exposure, false);
        for (x, y) in [(0, 0), (39, 0), (0, 29), (39, 29)] {
            assert_eq!(
                byte(&img, x, y),
                [40, 90, 200],
                "exposure {exposure} at ({x}, {y})"
            );
        }
    }
}
