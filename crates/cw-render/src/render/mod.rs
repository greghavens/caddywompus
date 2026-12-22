//! Render: scene settings, environments, local background renders, in-canvas rendering and
//! scene lights. None of these create design-timeline items.
//!
//! The model stops at the render request: the ray tracer and the encoder belong to the
//! application's graphics layer, which receives [`LocalRenderRequest`]s and reports job
//! status back as [`JobStatus`] records.

pub mod in_canvas;
pub mod light_color;
pub mod lights;
pub mod rendering;
pub mod scene;

pub use in_canvas::{InCanvasRendering, RenderEvent, RenderEventArgs, rapid_render_settings};
pub use lights::{LightId, LightRecord, Lights, MAX_LIGHTS, NamedLight};
pub use rendering::{
    ImageFormat, JobStatus, LocalRenderRequest, RenderFuture, Rendering, validate_render_path,
};
pub use scene::{RenderEnvironment, RenderEnvironments, RenderPreferences, SceneSettings};

use cw_math::Vector3;

use crate::error::{ApiError, ApiResult};
use crate::host::ViewHost;

/// The Render workspace user interface, as the model needs it.
pub trait RenderWorkspace {
    /// Whether the Render workspace is active.
    fn is_active(&self) -> bool;
    /// Activates it.
    fn activate(&mut self);
}

/// `Design.renderManager`.
pub struct RenderManager {
    /// `sceneSettings`.
    pub scene: SceneSettings,
    /// The settings a new design gets; `restoreDefaults` falls back to them.
    pub new_design_scene: SceneSettings,
    /// `renderEnvironments`.
    pub environments: RenderEnvironments,
    /// `lights`.
    pub lights: Lights,
    in_canvas: InCanvasRendering,
    workspace: Option<Box<dyn RenderWorkspace>>,
}

impl std::fmt::Debug for RenderManager {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RenderManager")
            .field("scene", &self.scene)
            .field("lights", &self.lights)
            .field("has_ui", &self.workspace.is_some())
            .finish_non_exhaustive()
    }
}

impl RenderManager {
    /// The render data of a new design, seeded from the preferences.
    #[must_use]
    pub fn new(prefs: &RenderPreferences, environments: RenderEnvironments, up: Vector3) -> Self {
        let scene = SceneSettings::for_new_design(prefs, &environments, up);
        let z_up = up.z.abs() >= up.y.abs();
        Self {
            new_design_scene: scene.clone(),
            scene,
            environments,
            lights: Lights::new(z_up),
            in_canvas: InCanvasRendering::new(),
            workspace: None,
        }
    }

    /// Attaches (or detaches) the Render workspace user interface.
    pub fn set_workspace(&mut self, w: Option<Box<dyn RenderWorkspace>>) {
        self.workspace = w;
    }

    /// `isRenderWorkspaceActive`.
    ///
    /// # Errors
    /// Code 3 without a user interface.
    pub fn is_render_workspace_active(&self) -> ApiResult<bool> {
        self.workspace
            .as_ref()
            .map(|w| w.is_active())
            .ok_or_else(|| ApiError::bad_call("the render user interface is not available"))
    }

    /// `activateRenderWorkspace()`: idempotent.
    ///
    /// # Errors
    /// Code 3 without a user interface.
    pub fn activate_render_workspace(&mut self) -> ApiResult<bool> {
        let w = self
            .workspace
            .as_mut()
            .ok_or_else(|| ApiError::bad_call("the render user interface is not available"))?;
        if !w.is_active() {
            w.activate();
        }
        Ok(true)
    }

    /// `inCanvasRendering`: only while the Render workspace is active.
    ///
    /// # Errors
    /// Code 3 otherwise.
    pub fn in_canvas_rendering(&mut self) -> ApiResult<&mut InCanvasRendering> {
        if !self.is_render_workspace_active().unwrap_or(false) {
            return Err(ApiError::bad_call("the render workspace is not active"));
        }
        Ok(&mut self.in_canvas)
    }

    /// `rendering`: a new settings object on every call.
    ///
    /// # Errors
    /// Code 3 without a viewport.
    pub fn rendering(&self, ui: Option<&dyn ViewHost>) -> ApiResult<Rendering> {
        Rendering::new(&self.scene, ui)
    }

    /// `restoreDefaults()` of the scene settings.
    pub fn restore_scene_defaults(&mut self) -> bool {
        let fallback = self.new_design_scene.clone();
        self.scene.restore_defaults(&fallback)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::host::FixedView;

    struct Ws(bool);
    impl RenderWorkspace for Ws {
        fn is_active(&self) -> bool {
            self.0
        }
        fn activate(&mut self) {
            self.0 = true;
        }
    }

    #[test]
    fn workspace_gates() {
        let mut m = RenderManager::new(
            &RenderPreferences::factory(),
            RenderEnvironments::builtin(),
            Vector3::Z,
        );
        assert!(m.is_render_workspace_active().is_err());
        assert!(m.in_canvas_rendering().is_err());
        m.set_workspace(Some(Box::new(Ws(false))));
        assert!(m.in_canvas_rendering().is_err());
        m.activate_render_workspace().unwrap();
        assert!(m.in_canvas_rendering().is_ok());
        let view = FixedView {
            width: 800,
            height: 600,
        };
        let mut a = m.rendering(Some(&view)).unwrap();
        a.set_render_quality(30).unwrap();
        let b = m.rendering(Some(&view)).unwrap();
        assert_eq!(b.render_quality(), 75);
    }

    #[test]
    fn restore_defaults_falls_back_to_new_design() {
        let mut m = RenderManager::new(
            &RenderPreferences::factory(),
            RenderEnvironments::builtin(),
            Vector3::Z,
        );
        m.scene.set_light_angle(1.0);
        m.restore_scene_defaults();
        assert_eq!(m.scene.light_angle(), 0.0);
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn pin_scene_conversions_and_unchecked_ranges() {
        // U-REN-2: focal length ↔ stored angle (32-bit). U-REN-4: background and camera
        // mapping of a new design, exposure reported as stored. U-RND-REN-GROUND: ground
        // projection 150 cm along the up axis. U-RND-REN-RANGES: exposure and blur unchecked.
        let mut s = SceneSettings::constructed(Vector3::new(0.0, 0.0, 1.0));
        s.set_camera_focal_length(50.0).unwrap();
        assert!((s.camera_focal_length() - 50.0).abs() < 1e-4);
        assert_eq!(
            s.perspective_angle(),
            f64::from(scene::perspective_angle_for_focal_length(50.0))
        );
        assert_eq!(
            s.background_type(),
            crate::enums::RenderSceneBackgroundType::SolidColor
        );
        s.set_ground_flattened(true);
        assert_eq!(
            s.ground_position().unwrap(),
            cw_math::Point3::new(0.0, 0.0, 150.0)
        );
        s.set_camera_exposure(-1e9);
        assert_eq!(s.camera_exposure(), f64::from(-1e9f32));
        s.set_depth_of_field_blur(-3.0);
        assert_eq!(s.depth_of_field_blur(), -3.0);
        let fresh = SceneSettings::for_new_design(
            &RenderPreferences::factory(),
            &RenderEnvironments::builtin(),
            Vector3::new(0.0, 0.0, 1.0),
        );
        assert_eq!(fresh.camera_type(), crate::enums::CameraType::Perspective);
        assert_eq!(fresh.camera_exposure(), f64::from(9.5f32));
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn pin_environments() {
        // U-REN-5: the offline library. U-REN-6: custom environments are .hdr or .exr.
        let lib = RenderEnvironments::builtin();
        let ids: Vec<_> = (0..lib.count() as i32)
            .map(|i| lib.item(i).unwrap().id.clone())
            .collect();
        assert_eq!(ids, ["GridLight", "Plaza", "Snowfield", "WarmLight"]);
        assert_eq!(scene::CUSTOM_ENVIRONMENT_EXTENSIONS, ["hdr", "exr"]);
        assert!(RenderEnvironment::load_custom(std::path::Path::new("sky.png")).is_none());
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn pin_lights() {
        // U-RND-REN-LIGHTNAME: creation-index names, uniquified with " (n)"; renaming to a
        // taken name is refused. U-REN-13: a web distribution without a profile is stored.
        // U-REN-20: temperatures are not range-checked.
        let mut l = Lights::new(true);
        let a = l.add_point_light(cw_math::Point3::ORIGIN).unwrap();
        let b = l
            .add_photometric_light(cw_math::Point3::ORIGIN, Vector3::new(0.0, 0.0, -1.0))
            .unwrap();
        assert_eq!(l.get(a).unwrap().name(), "Light1");
        assert_eq!(l.get(b).unwrap().name(), "Light2");
        assert_eq!(l.set_name(b, "Light1").unwrap_err().code_value(), 3);
        l.set_name(a, "Light3").unwrap();
        let c = l.add_point_light(cw_math::Point3::ORIGIN).unwrap();
        assert_eq!(l.get(c).unwrap().name(), "Light3 (1)");
        assert_eq!(
            l.set_distribution(b, 3).unwrap(),
            crate::enums::LightDistributionType::Web
        );
        assert_eq!(l.ies_profile_data(b).unwrap(), "");
        l.set_temperature(b, -40.0).unwrap();
        assert_eq!(l.temperature(b).unwrap(), -40.0);
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn pin_in_canvas_session_and_events() {
        // U-REN-21: a start resets the counters; a stop before convergence fires nothing;
        // one event per converged start. U-GEN-4: handlers run in registration order.
        use std::cell::RefCell;
        use std::rc::Rc;
        let order = Rc::new(RefCell::new(Vec::new()));
        let mut r = InCanvasRendering::new();
        r.set_advanced(true);
        for tag in [1, 2] {
            let o = order.clone();
            r.render_complete.add(move |_| o.borrow_mut().push(tag));
        }
        r.start(0.5, 9, (100, 50)).unwrap();
        r.report_progress(3, 10, false);
        r.start(0.5, 9, (100, 50)).unwrap();
        assert_eq!((r.elapsed_time(), r.iterations()), (0, 0));
        r.stop();
        r.report_progress(4, 11, true);
        assert!(order.borrow().is_empty());
        r.start(0.5, 9, (100, 50)).unwrap();
        r.report_progress(4, 11, true);
        r.report_progress(5, 12, true);
        assert_eq!(*order.borrow(), vec![1, 2]);
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn pin_future_progress_above_one() {
        // U-REN-22: a host progress above 1 reads as 0.5.
        let view = FixedView {
            width: 800,
            height: 600,
        };
        let m = RenderManager::new(
            &RenderPreferences::factory(),
            RenderEnvironments::builtin(),
            Vector3::new(0.0, 0.0, 1.0),
        );
        let r = m.rendering(Some(&view)).unwrap();
        let req = r
            .start_local_render("", None, std::path::Path::new("x"))
            .unwrap();
        let f = RenderFuture::new(1, &req, std::time::Duration::ZERO);
        let st = rendering::JobStatus {
            status: "InProgress".into(),
            progress: Some(1.2),
        };
        assert_eq!(
            f.progress(Some(&st), std::time::Duration::from_secs(60)),
            Ok(0.5)
        );
    }
}
