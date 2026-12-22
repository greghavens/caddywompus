//! `FusionProductPreferences` (design-structure.md §4.6): application preferences of the
//! design product. They live in the user's options and are never saved in a design file.
//!
//! The retired `isAutoLookAtSketch` boolean is a view of `isAutoLookAtSketch2`: it reads
//! true for any value other than Off; writing false selects Off and writing true selects
//! UserCamera, even from AlwaysOrthographic.

/// `DefaultDesignTypeOptions`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum DefaultDesignTypeOption {
    /// Ask on the first feature.
    Prompt = 0,
    /// Direct designs.
    Direct = 1,
    /// Parametric designs.
    Parametric = 2,
}

/// `DefaultWorkspaces`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum DefaultWorkspace {
    /// The model workspace.
    Model = 0,
    /// The sculpt workspace.
    Sculpt = 1,
    /// The patch workspace.
    Patch = 2,
}

/// `AutoLookAtSketchSettings`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum AutoLookAtSketch {
    /// Never look at a new sketch.
    Off = 0,
    /// Look at it with the user's camera.
    UserCamera = 1,
    /// Look at it with an orthographic camera.
    AlwaysOrthographic = 2,
}

/// The product preferences. Every member is read-write; the defaults are the reference
/// application's out-of-box values: look-at-sketch uses the orthographic camera, 3D
/// sketching is off and the first component is grounded to its parent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools)]
pub struct ProductPreferences {
    /// Whether the active component's visibility is used.
    pub is_active_component_visibility_used: bool,
    /// The design type of new designs.
    pub default_design_type: DefaultDesignTypeOption,
    /// The workspace new designs open in.
    pub default_workspace: DefaultWorkspace,
    /// Whether the joint preview is animated.
    pub is_joint_preview_animated: bool,
    /// Whether 3D sketching is allowed.
    pub is_3d_sketching_allowed: bool,
    /// Whether the ghosted result body is shown.
    pub is_ghosted_result_body_shown: bool,
    /// Whether a dimension is edited right after it is created.
    pub is_dimension_edited_when_created: bool,
    /// The look-at-sketch setting.
    pub auto_look_at_sketch: AutoLookAtSketch,
    /// Whether geometry is projected automatically.
    pub is_auto_project_geometry: bool,
    /// Whether edges are projected automatically on reference.
    pub is_auto_project_edges_on_reference: bool,
    /// Whether a sketch is hidden when a feature consumes it.
    pub is_auto_hide_sketch_on_feature_creation: bool,
    /// Whether a sketch is scaled with its first dimension.
    pub is_sketch_scaled_with_first_dimension: bool,
    /// Whether references are allowed during edit in place.
    pub is_allow_references_during_edit_in_place: bool,
    /// Whether the arrange and simplify tools are on the modify menu.
    pub is_enable_arrange_and_simplify_tools: bool,
    /// Whether the first component created inside another is grounded to its parent.
    pub is_first_component_ground_to_parent: bool,
}

impl Default for ProductPreferences {
    fn default() -> Self {
        Self {
            is_active_component_visibility_used: true,
            default_design_type: DefaultDesignTypeOption::Parametric,
            default_workspace: DefaultWorkspace::Model,
            is_joint_preview_animated: true,
            is_3d_sketching_allowed: false,
            is_ghosted_result_body_shown: true,
            is_dimension_edited_when_created: true,
            auto_look_at_sketch: AutoLookAtSketch::AlwaysOrthographic,
            is_auto_project_geometry: false,
            is_auto_project_edges_on_reference: false,
            is_auto_hide_sketch_on_feature_creation: true,
            is_sketch_scaled_with_first_dimension: true,
            is_allow_references_during_edit_in_place: true,
            is_enable_arrange_and_simplify_tools: false,
            is_first_component_ground_to_parent: true,
        }
    }
}

impl ProductPreferences {
    /// The retired boolean: true for any setting other than Off.
    #[must_use]
    pub fn is_auto_look_at_sketch(&self) -> bool {
        self.auto_look_at_sketch != AutoLookAtSketch::Off
    }

    /// The retired boolean setter: false selects Off, true selects UserCamera.
    pub fn set_is_auto_look_at_sketch(&mut self, on: bool) {
        self.auto_look_at_sketch = if on {
            AutoLookAtSketch::UserCamera
        } else {
            AutoLookAtSketch::Off
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn retired_look_at_sketch_maps_both_ways() {
        let mut p = ProductPreferences::default();
        for (setting, read) in [
            (AutoLookAtSketch::Off, false),
            (AutoLookAtSketch::UserCamera, true),
            (AutoLookAtSketch::AlwaysOrthographic, true),
        ] {
            p.auto_look_at_sketch = setting;
            assert_eq!(p.is_auto_look_at_sketch(), read);
            p.set_is_auto_look_at_sketch(true);
            assert_eq!(p.auto_look_at_sketch, AutoLookAtSketch::UserCamera);
            p.auto_look_at_sketch = setting;
            p.set_is_auto_look_at_sketch(false);
            assert_eq!(p.auto_look_at_sketch, AutoLookAtSketch::Off);
        }
    }
}
