//! Render: scene settings, environments, local background renders, in-canvas rendering and
//! scene lights. None of these create design-timeline items.
//!
//! The model stops at the render request: the ray tracer and the encoder belong to the
//! application's graphics layer, which receives [`LocalRenderRequest`]s and reports job
//! status back as [`JobStatus`] records.

pub mod appearance;
pub mod encode;
pub mod envlib;
pub mod in_canvas;
pub mod job_scene;
pub mod library_textures;
pub mod light_color;
pub mod lights;
pub mod queue;
pub mod rendering;
pub mod scene;
pub mod trace;

pub use in_canvas::{InCanvasRendering, RenderEvent, RenderEventArgs, rapid_render_settings};
pub use lights::{LightId, LightRecord, Lights, MAX_LIGHTS, NamedLight};
pub use rendering::{
    ImageFormat, JobStatus, LocalRenderRequest, RenderFuture, Rendering, validate_render_path,
};
pub use scene::{
    GroundManipulatorFrame, RenderEnvironment, RenderEnvironments, RenderPreferences, SceneSettings,
};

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
    fn scene_conversions_and_unchecked_ranges() {
        // Focal length is stored as 2*atan(18 / f) (32-bit) with no range check: zero gives
        // pi, a negative length a negative angle. Exposure is stored as a 32-bit float. The
        // blur and the centre of focus are ignored, still reporting success, while depth of
        // field is off; the blur is stored as a 32-bit float.
        let mut s = SceneSettings::constructed(Vector3::new(0.0, 0.0, 1.0));
        assert!(s.set_camera_focal_length(50.0));
        assert!((s.camera_focal_length() - 50.0).abs() < 1e-4);
        assert_eq!(
            s.perspective_angle(),
            f64::from(scene::perspective_angle_for_focal_length(50.0))
        );
        assert!(s.set_camera_focal_length(0.0));
        assert_eq!(
            s.perspective_angle(),
            f64::from(std::f64::consts::PI as f32)
        );
        assert!(s.set_camera_focal_length(-50.0));
        assert!(s.perspective_angle() < 0.0);
        assert_eq!(
            s.background_type(),
            crate::enums::RenderSceneBackgroundType::SolidColor
        );
        // The ground projection starts 150 cm along the scene's up axis.
        s.set_ground_flattened(true);
        assert_eq!(
            s.ground_position().unwrap(),
            cw_math::Point3::new(0.0, 0.0, 150.0)
        );
        s.set_camera_exposure(-1e9);
        assert_eq!(s.camera_exposure(), f64::from(-1e9f32));
        s.set_depth_of_field_enabled(false);
        let blur = s.depth_of_field_blur();
        let focus = s.center_of_focus();
        assert!(s.set_depth_of_field_blur(-3.0));
        assert!(s.set_center_of_focus(cw_math::Point3::new(1.0, 2.0, 3.0)));
        assert_eq!(s.depth_of_field_blur(), blur);
        assert_eq!(s.center_of_focus(), focus);
        assert!(!s.is_depth_of_field_enabled());
        s.set_depth_of_field_enabled(true);
        s.set_depth_of_field_blur(0.1);
        assert_eq!(s.depth_of_field_blur(), f64::from(0.1f32));
        s.set_center_of_focus(cw_math::Point3::new(1.0, 2.0, 3.0));
        assert_eq!(s.center_of_focus(), cw_math::Point3::new(1.0, 2.0, 3.0));
        let fresh = SceneSettings::for_new_design(
            &RenderPreferences::factory(),
            &RenderEnvironments::builtin(),
            Vector3::new(0.0, 0.0, 1.0),
        );
        assert_eq!(fresh.camera_type(), crate::enums::CameraType::Perspective);
        assert_eq!(fresh.camera_exposure(), f64::from(9.5f32));
    }

    #[test]
    fn environment_library_and_custom_suffixes() {
        // The library as the reference lists it. A custom environment is accepted only when
        // the text from the path's last '.' is exactly ".hdr" or ".exr" and the file exists.
        let lib = RenderEnvironments::builtin();
        let ids: Vec<_> = (0..lib.count() as i32)
            .map(|i| lib.item(i).unwrap().id.clone())
            .collect();
        assert_eq!(
            ids,
            [
                "Studio1",
                "Studio2",
                "Studio3",
                "Studio5",
                "Studio6",
                "Studio7",
                "CustomLoadedEnvironment"
            ]
        );
        let names: Vec<_> = (0..lib.count() as i32)
            .map(|i| lib.item(i).unwrap().name.clone())
            .collect();
        assert_eq!(
            names,
            [
                "Sharp Highlights",
                "Rim Highlights",
                "Cool Light",
                "Warm Light",
                "Soft Light",
                "Grid Light",
                "Custom..."
            ]
        );
        let dir = std::env::temp_dir().join(format!("cw-render-env-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for name in ["sky.hdr", "sky.exr", "sky.HDR", "sky.png", ".hdr"] {
            std::fs::write(dir.join(name), b"x").unwrap();
        }
        let loads = |n: &str| RenderEnvironment::load_custom(&dir.join(n)).is_some();
        assert!(loads("sky.hdr"));
        assert!(loads("sky.exr"));
        assert!(!loads("sky.HDR"));
        assert!(!loads("sky.png"));
        assert!(loads(".hdr"));
        assert!(!loads("missing.hdr"));
        let env = RenderEnvironment::load_custom(&dir.join("sky.hdr")).unwrap();
        assert!(env.is_custom);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn light_names_distribution_and_temperature() {
        // Names are "Light" + the collection's never-reused creation counter; a clash gets
        // " (n)" from 1; renaming to a sibling's name is refused. A web distribution needs no
        // profile, and the temperature is stored without a range check.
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
    fn in_canvas_session_and_events() {
        // A start keeps the last reported counters; a stop makes the renderer inactive so a
        // later converged report fires nothing; a new start completes once, notifying the
        // handlers in registration order.
        use std::cell::RefCell;
        use std::rc::Rc;
        let _g = in_canvas::settings_test_guard();
        let order = Rc::new(RefCell::new(Vec::new()));
        let mut r = InCanvasRendering::new();
        r.set_advanced(true);
        for tag in [1, 2] {
            let o = order.clone();
            r.render_complete.add(move |_| o.borrow_mut().push(tag));
        }
        r.start(0.5, 9, (100, 50)).unwrap();
        r.report_progress(10, 3, 10.0);
        r.start(0.5, 9, (100, 50)).unwrap();
        assert_eq!((r.elapsed_time(), r.iterations()), (3, 10));
        r.stop();
        r.report_progress(100, 4, 11.0);
        assert!(order.borrow().is_empty());
        assert_eq!((r.elapsed_time(), r.iterations()), (4, 11));
        r.start(0.5, 9, (100, 50)).unwrap();
        r.report_progress(100, 4, 11.0);
        r.report_progress(100, 5, 12.0);
        assert_eq!(*order.borrow(), vec![1, 2]);
    }
}
