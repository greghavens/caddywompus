//! Snapshot an open design for the local render worker.

use std::time::Duration;

use cw_brep::{BRepBody, BRepEntity, TemporaryBRepManager};
use cw_design::assets::AppearanceOwner;
use cw_design::types::{BodyKey, ComponentKey};
use cw_math::Matrix4;
use cw_render::render::appearance::library_material;
use cw_render::render::job_scene::RenderView;
use cw_render::render::queue::RenderQueue;
use cw_render::render::trace::material::Material;
use cw_render::render::trace::scene::Scene;
use cw_render::render::{LocalRenderRequest, RenderFuture};
use cw_render::scene_mesh::SceneBody;
use cw_render::{ApiError, ApiResult};

use crate::camera::CameraType;
use crate::documents::OpenDocument;

fn failure(e: impl std::fmt::Display) -> ApiError {
    ApiError::internal(e.to_string())
}

fn recipe_material(name: &str) -> Option<Material> {
    use cw_render::render::trace::{
        material::{Color, Opaque, Scalar, Surface, Transparent},
        vec::V3,
    };
    let (rgb, alpha) = crate::materials::recipe_color(name)?;
    let surface = Surface::default();
    let [r, g, b] = rgb;
    if alpha == 255 {
        Some(Material::Opaque(Opaque {
            surface,
            albedo: Color::of(V3::new(r, g, b)),
            f0: Scalar::of(0.04),
            translucency: None,
            emission: None,
        }))
    } else {
        // Use a centimetre of material as the reference path for the tint.
        let opacity = f32::from(alpha) / 255.;
        let absorb = |channel: f32| -(1. - opacity * (1. - channel)).ln();
        Some(Material::Transparent(Transparent {
            surface,
            ior: 1.5,
            absorption: V3::new(absorb(r), absorb(g), absorb(b)),
        }))
    }
}

impl OpenDocument {
    fn render_material(
        &self,
        component: ComponentKey,
        body: Option<BodyKey>,
        owner: &AppearanceOwner,
    ) -> ApiResult<Material> {
        let d = self.design();
        let libs = crate::materials::libraries();
        let mut name = d.appearance(owner).map_err(failure)?;
        if name.is_none()
            && let Some(b) = body
        {
            name = d
                .appearance(&AppearanceOwner::Body(b.source(), b.ordinal()))
                .map_err(failure)?;
        }
        if let Some(mat) = name.as_deref().and_then(recipe_material) {
            return Ok(mat);
        }
        if name.is_none() {
            let physical = match body {
                Some(b) => d.body_material(b),
                None => d.component_material(component),
            }
            .map_err(failure)?;
            name = libs.material(&physical).and_then(|m| m.appearance.clone());
        }
        name.as_deref()
            .and_then(|n| libs.appearance(n))
            .and_then(|a| library_material(&a.id))
            .ok_or_else(|| ApiError::not_implemented("body appearance has no local shader"))
    }

    /// The visible bodies in place with their materials. `shown` tells which of them the
    /// viewport shows, by body and path of occurrences.
    pub(crate) fn render_bodies(
        &self,
        shown: &dyn Fn(Option<BodyKey>, &[u64]) -> bool,
    ) -> ApiResult<Vec<(BRepBody, Material)>> {
        let d = self.design();
        let root = d.root_component_key();
        let mut instances = vec![(root, Matrix4::IDENTITY, AppearanceOwner::Root)];
        let paths = d.component_all_occurrences(root).map_err(failure)?;
        let isolated = (paths.iter()).find(|p| d.occurrence_is_isolated(*p).unwrap_or(false));
        for path in &paths {
            if isolated.is_none_or(|p| path.indices().starts_with(p.indices()))
                && d.occurrence_is_visible(path).map_err(failure)?
            {
                let matrix = d.occurrence_transform2(path).map_err(failure)?;
                instances.push((
                    d.occurrence_component(path).map_err(failure)?,
                    Matrix4::from_array(&matrix).map_err(failure)?,
                    AppearanceOwner::Occurrence(path.indices().to_vec()),
                ));
            }
        }
        let solids = d.solid_bodies();
        let owners = d.solid_body_components();
        let manager = TemporaryBRepManager::get();
        let mut result = Vec::new();
        for (component, placement, owner) in instances {
            let keys = d.component_bodies(component).map_err(failure)?;
            let local = solids.iter().zip(&owners).filter(|(_, c)| **c == component);
            // Some feature results have no corresponding history body. Never
            // attach a different body's material or visibility in that case.
            let identified = local.clone().count() == keys.len();
            for (index, (body, _)) in local.enumerate() {
                let key = identified.then(|| keys[index]);
                if let Some(b) = key
                    && !d.body_shown_in_component(b).map_err(failure)?
                {
                    continue;
                }
                let path = match &owner {
                    AppearanceOwner::Occurrence(p) => p.as_slice(),
                    _ => &[],
                };
                if (path.is_empty() && isolated.is_some()) || !shown(key, path) {
                    continue;
                }
                let mat = self.render_material(component, key, &owner)?;
                let mut placed = manager.copy(BRepEntity::Body(body)).map_err(failure)?;
                if placement != Matrix4::IDENTITY
                    && !manager
                        .transform(Some(&mut placed), Some(placement))
                        .map_err(failure)?
                {
                    return Err(ApiError::internal("cannot place render body"));
                }
                result.push((placed, mat));
            }
        }
        Ok(result)
    }

    /// The view of the viewport, for a camera `distance` from its target (the viewport's own
    /// by default).
    fn render_view(&self, distance: Option<f64>, viewport: (u32, u32)) -> RenderView {
        let c = &self.camera;
        let orthographic = c.camera_type == CameraType::Orthographic;
        let perspective_angle = if orthographic {
            let distance = distance.unwrap_or_else(|| c.distance());
            2. * (c.raw_extents().1 / (2. * distance)).atan()
        } else {
            c.perspective_angle()
        };
        RenderView {
            eye: c.eye,
            target: c.target,
            up: c.up_vector,
            orthographic,
            perspective_angle,
            viewport,
        }
    }

    /// What makes the scene of the visible solids as the viewport shows them, to trace at
    /// `size`: it owns copies, so that the faces can be cut up away from the window.
    pub(crate) fn traced_scene(
        &self,
        viewport: (u32, u32),
        size: (u32, u32),
        shown: &dyn Fn(Option<BodyKey>, &[u64]) -> bool,
    ) -> ApiResult<impl FnOnce() -> Result<Scene, String> + Send + 'static> {
        let bodies = self.render_bodies(shown)?;
        let lights = cw_render::render::job_scene::scene_lights(&self.render.lights)?;
        let settings = self.render.scene.clone();
        let view = self.render_view(None, viewport);
        Ok(move || {
            let scene = bodies
                .iter()
                .map(|(body, material)| SceneBody {
                    body,
                    material: material.clone(),
                    level: None,
                })
                .collect();
            cw_render::render::job_scene::build(scene, &settings, &view, size.0, size.1, lights)
                .map_err(|e| e.to_string())
        })
    }

    /// Render the visible solids at the current viewport framing, using the
    /// request's camera pose when supplied. The queue can outlive this document.
    ///
    /// # Errors
    /// Invalid dimensions, invalid placement, unavailable shader or failed faceting.
    pub fn start_local_render(
        &self,
        queue: &mut RenderQueue,
        request: LocalRenderRequest,
        viewport: (u32, u32),
        now: Duration,
    ) -> ApiResult<RenderFuture> {
        let distance = request.camera.as_ref().map(|p| p.eye.distance_to(p.target));
        let view = self.render_view(distance, viewport);
        let (bodies, materials): (Vec<_>, Vec<_>) =
            self.render_bodies(&|_, _| true)?.into_iter().unzip();
        let scene = bodies
            .iter()
            .zip(materials)
            .map(|(body, material)| SceneBody {
                body,
                material,
                level: None,
            })
            .collect();
        queue.render_design(&self.render, scene, view, request, now)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::documents::Documents;
    use cw_design::{
        Design,
        geometry::{BodyOperation, PrimitiveShape, SketchPlane},
    };
    use cw_render::host::FixedView;

    #[test]
    fn local_job_uses_each_occurrences_placement_and_visibility() {
        use cw_design::types::{Entity, translation};
        for hidden in [false, true] {
            let mut design = Design::new_parametric();
            let root = design.root_component_key();
            let first = design
                .add_new_component(root, translation(5., 0., 0.))
                .unwrap();
            design.activate_occurrence(first).unwrap();
            design
                .add_primitive(
                    PrimitiveShape::Box,
                    SketchPlane::XY,
                    &["2 cm", "2 cm", "1 cm"],
                    BodyOperation::NewBody.api_value(),
                )
                .unwrap();
            design.activate_root_component().unwrap();
            let component = design.occurrence_component(first).unwrap();
            design
                .add_existing_component(root, component, translation(0., 9., 0.))
                .unwrap();
            design.set_occurrence_light_bulb(first, false).unwrap();
            let key = design.component_bodies(component).unwrap()[0];
            if hidden {
                design
                    .set_light_bulb_on(&[Entity::Body(key)], false)
                    .unwrap();
            }
            let original = design.solid_bodies()[0].bounding_box();
            let mut docs = Documents::new();
            docs.add(design);
            let doc = docs.active().unwrap();
            let snapshot = doc.render_bodies(&|_, _| true).unwrap();
            if hidden {
                assert!(snapshot.is_empty());
            } else {
                assert_eq!(snapshot.len(), 1);
                let placed = snapshot[0].0.bounding_box();
                assert_eq!(placed.min.x, original.min.x);
                assert_eq!(placed.min.y, original.min.y + 9.);
                assert_eq!(doc.design().solid_bodies()[0].bounding_box(), original);
            }
        }
    }

    #[test]
    fn local_job_owns_its_scene_after_the_document_closes() {
        let dir = tempfile::tempdir().unwrap();
        let mut docs = Documents::new();
        let mut design = Design::new_parametric();
        design
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["2 cm", "2 cm", "1 cm"],
                BodyOperation::NewBody.api_value(),
            )
            .unwrap();
        docs.add(design);
        let doc = docs.active_mut().unwrap();
        doc.render.scene.set_ground_displayed(false);
        assert_eq!(doc.render_bodies(&|_, _| true).unwrap().len(), 1);
        let ui = FixedView {
            width: 108,
            height: 108,
        };
        let mut settings = doc.render.rendering(Some(&ui)).unwrap();
        settings.set_resolution_width(108, Some(&ui)).unwrap();
        settings.set_render_quality(25).unwrap();
        let request = settings
            .start_local_render("", None, &dir.path().join("box"))
            .unwrap();
        let mut queue = RenderQueue::new();
        let job = doc
            .start_local_render(&mut queue, request, (108, 108), Duration::ZERO)
            .unwrap();
        drop(docs);
        queue.finish();
        assert_eq!(
            job.progress(queue.status(job.job()).as_ref(), Duration::ZERO),
            Ok(1.)
        );
        let bytes = std::fs::read(job.filename()).unwrap();
        assert_eq!(&bytes[..8], b"\x89PNG\r\n\x1a\n");
        assert_eq!(job.image_width(), 108);
    }
}
