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
}
