//! Automatic-drawing preferences (drawing spec §6): plain value holders created with a
//! [`CreateDrawingInput`](crate::creation::CreateDrawingInput). They only influence automatic
//! creation.

use crate::enums::{
    DEFAULT_OMIT_KEYWORDS, DefaultOriginTypes, DimensionStrategyTypes, DrawingViewStyleTypes,
    HolePreferencesTypes, TableLocationTypes, TangentEdgeDisplayTypes,
};
use crate::error::{DrawingError, DrawingResult};
use crate::settings::{CenterLineOptions, CenterMarkOptions};

/// Sheet generation switches and omission rules (§6.2).
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct GlobalPreferences {
    omit_keywords: String,
    /// Stored and read back; detecting fasteners by geometry needs a remote service, so
    /// locally the option omits nothing.
    pub is_detect_and_omit_fasteners: bool,
    pub is_main_assembly_sheet_generated: bool,
    pub is_sub_assembly_sheet_generated: bool,
    pub is_animation_sheet_generated: bool,
    pub is_component_sheet_generated: bool,
    pub is_folded_model_sheet_generated: bool,
    pub is_flat_pattern_sheet_generated: bool,
    pub is_auto_dimension_enabled: bool,
    /// Automatic creation breaks long uniform base views before dimensioning them.
    #[serde(default = "on")]
    pub is_auto_break_enabled: bool,
    /// Components linked in from other design files get sheets too.
    #[serde(default)]
    pub is_external_components_included: bool,
    /// Automatic creation draws parts that hold only mesh bodies too.
    #[serde(default)]
    pub is_mesh_bodies_included: bool,
}

impl Default for GlobalPreferences {
    fn default() -> Self {
        Self {
            omit_keywords: DEFAULT_OMIT_KEYWORDS.to_string(),
            is_detect_and_omit_fasteners: false,
            is_main_assembly_sheet_generated: true,
            is_sub_assembly_sheet_generated: true,
            is_animation_sheet_generated: false,
            is_component_sheet_generated: true,
            is_folded_model_sheet_generated: true,
            is_flat_pattern_sheet_generated: true,
            is_auto_dimension_enabled: true,
            is_auto_break_enabled: true,
            is_external_components_included: false,
            is_mesh_bodies_included: false,
        }
    }
}

impl GlobalPreferences {
    /// Comma-separated keywords of components left out of automatic sheets.
    #[must_use]
    pub fn omit_components_with_keywords(&self) -> &str {
        &self.omit_keywords
    }

    /// Sets the keywords (stored as given); the list cannot be cleared.
    pub fn set_omit_components_with_keywords(&mut self, value: &str) -> DrawingResult<()> {
        if value.is_empty() {
            return Err(DrawingError::bad_call(
                "the argument value must not be empty",
            ));
        }
        self.omit_keywords = value.to_string();
        Ok(())
    }

    /// Whether a component name is omitted: a keyword (split on commas, trimmed of
    /// surrounding whitespace, empty ones dropped) occurring anywhere in the name, letter case
    /// ignored for A-Z only.
    #[must_use]
    pub fn omits(&self, component_name: &str) -> bool {
        let name = component_name.to_ascii_lowercase();
        self.omit_keywords
            .split(',')
            .map(|k| k.trim().to_ascii_lowercase())
            .filter(|k| !k.is_empty())
            .any(|k| name.contains(&k))
    }
}

/// One generated assembly sheet (§6.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct AssemblySheetPreferences {
    pub is_parts_list_included: bool,
    pub parts_list_location_type: TableLocationTypes,
    pub is_sheet_created: bool,
}

/// What tidy-up does with views that do not fit their sheet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ViewFitTypes {
    /// Leave the views as they are.
    None,
    /// Scale the views down to a standard scale that fits.
    #[default]
    ScaleDown,
    /// Keep the scales and move to the smallest bigger standard sheet that holds the views.
    MoveToBiggerSheet,
}

fn on() -> bool {
    true
}

/// Auto-dimension switches (§6.7), plus the tidy-up steps that follow automatic
/// dimensioning for the same kind of design.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct AutoDimensionPreferences {
    pub is_auto_dimension_enabled: bool,
    pub dimension_strategy_type: DimensionStrategyTypes,
    pub hole_preferences_type: HolePreferencesTypes,
    /// Component preferences only.
    pub default_origin_type: DefaultOriginTypes,
    /// Component preferences only.
    pub is_circular_pattern_dimensions_included: bool,
    /// Tidy-up step 1: arrange automatic dimensions in rows (also run after auto-dimension).
    #[serde(default = "on")]
    pub is_arrange_dimensions_enabled: bool,
    /// Tidy-up step 2: fit the views to the sheet as [`view_fit_type`](Self::view_fit_type)
    /// says.
    #[serde(default = "on")]
    pub is_auto_scale_views_enabled: bool,
    /// How step 2 fits the views.
    #[serde(default)]
    pub view_fit_type: ViewFitTypes,
    /// Tidy-up step 3: nest the view chains side by side in the drawing area.
    #[serde(default = "on")]
    pub is_auto_nest_views_enabled: bool,
}

/// Where automatic creation nests the group of a sheet's views in the sheet's free space.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum NestTargetTypes {
    /// Centred both ways.
    #[default]
    MiddleCenter,
    /// Against the upper-left corner.
    UpperLeft,
    /// Against the top edge, centred across.
    UpperCenter,
    /// Against the upper-right corner.
    UpperRight,
    /// Against the lower-left corner.
    LowerLeft,
    /// Against the bottom edge, centred across.
    LowerCenter,
    /// Against the lower-right corner.
    LowerRight,
}

/// The diagonal zone of a component sheet's isometric view.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum IsometricCornerTypes {
    /// Above and right of the base view (preference value 0).
    #[default]
    TopRight,
    /// Above and left (1).
    TopLeft,
    /// Below and left (2).
    BottomLeft,
    /// Below and right (3).
    BottomRight,
}

impl IsometricCornerTypes {
    /// The corner of a preference value (0..=3).
    #[must_use]
    pub fn from_raw(raw: i32) -> Option<Self> {
        Some(match raw {
            0 => Self::TopRight,
            1 => Self::TopLeft,
            2 => Self::BottomLeft,
            3 => Self::BottomRight,
            _ => return None,
        })
    }

    /// The side signs `(sx, sy)` of the corner.
    #[must_use]
    pub fn signs(self) -> (i32, i32) {
        match self {
            Self::TopRight => (1, 1),
            Self::TopLeft => (-1, 1),
            Self::BottomLeft => (-1, -1),
            Self::BottomRight => (1, -1),
        }
    }

    /// The sheet corner a view in this zone is nested toward.
    #[must_use]
    pub fn nest_corner(self) -> NestTargetTypes {
        match self {
            Self::TopRight => NestTargetTypes::UpperRight,
            Self::TopLeft => NestTargetTypes::UpperLeft,
            Self::BottomLeft => NestTargetTypes::LowerLeft,
            Self::BottomRight => NestTargetTypes::LowerRight,
        }
    }
}

/// The order nesting scans candidate positions in for a corner target.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum NestDirectionTypes {
    /// Along rows first.
    #[default]
    Horizontal,
    /// Along columns first.
    Vertical,
}

/// Bit of [`ViewLayoutPreferences`] projection sets: the view above the base view.
pub const KEEP_TOP: u8 = 1;
/// Bit of a projection set: the view left of the base view.
pub const KEEP_LEFT: u8 = 2;
/// Bit of a projection set: the view below the base view.
pub const KEEP_BOTTOM: u8 = 4;
/// Bit of a projection set: the view right of the base view.
pub const KEEP_RIGHT: u8 = 8;

/// How automatic creation lays out the views of a generated sheet: which member of a pair of
/// repeating projected views stays (per measurement system), where the isometric view of a
/// component sheet goes, and where the views are nested.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct ViewLayoutPreferences {
    /// Projected views preferred by deduplication on metric drawings: a bit field of
    /// [`KEEP_TOP`], [`KEEP_LEFT`], [`KEEP_BOTTOM`] and [`KEEP_RIGHT`] (default 9: top and
    /// right).
    pub metric_kept_projections: u8,
    /// The same on imperial drawings (default 6: left and bottom).
    pub imperial_kept_projections: u8,
    /// The isometric view's corner on metric drawings.
    pub metric_isometric_corner: IsometricCornerTypes,
    /// The isometric view's corner on imperial drawings.
    pub imperial_isometric_corner: IsometricCornerTypes,
    /// Where the views are nested.
    pub nest_target: NestTargetTypes,
    /// The scan order of corner targets.
    #[serde(default)]
    pub nest_direction: NestDirectionTypes,
    /// A corner the isometric view is always nested toward; `None` (the default) nests it
    /// toward the corner of its own zone.
    #[serde(default)]
    pub forced_isometric_corner: Option<NestTargetTypes>,
}

impl Default for ViewLayoutPreferences {
    fn default() -> Self {
        Self {
            metric_kept_projections: KEEP_TOP | KEEP_RIGHT,
            imperial_kept_projections: KEEP_LEFT | KEEP_BOTTOM,
            metric_isometric_corner: IsometricCornerTypes::TopRight,
            imperial_isometric_corner: IsometricCornerTypes::TopRight,
            nest_target: NestTargetTypes::MiddleCenter,
            nest_direction: NestDirectionTypes::Horizontal,
            forced_isometric_corner: None,
        }
    }
}

impl ViewLayoutPreferences {
    /// The preferred projections of a document unit (inches are imperial).
    #[must_use]
    pub fn kept_projections(&self, units: crate::enums::DrawingUnitTypes) -> u8 {
        match units {
            crate::enums::DrawingUnitTypes::Inch => self.imperial_kept_projections,
            crate::enums::DrawingUnitTypes::Millimeter => self.metric_kept_projections,
        }
    }

    /// The isometric corner of a document unit.
    #[must_use]
    pub fn isometric_corner(&self, units: crate::enums::DrawingUnitTypes) -> IsometricCornerTypes {
        match units {
            crate::enums::DrawingUnitTypes::Inch => self.imperial_isometric_corner,
            crate::enums::DrawingUnitTypes::Millimeter => self.metric_isometric_corner,
        }
    }
}

impl Default for AutoDimensionPreferences {
    fn default() -> Self {
        Self {
            is_auto_dimension_enabled: true,
            dimension_strategy_type: DimensionStrategyTypes::Overall,
            hole_preferences_type: HolePreferencesTypes::HoleAndThreadNote,
            default_origin_type: DefaultOriginTypes::ModelOrigin,
            is_circular_pattern_dimensions_included: true,
            is_arrange_dimensions_enabled: true,
            is_auto_scale_views_enabled: true,
            view_fit_type: ViewFitTypes::ScaleDown,
            is_auto_nest_views_enabled: true,
        }
    }
}

/// View defaults of one generated sheet kind (§6.8).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DrawingViewPreferences {
    style: DrawingViewStyleTypes,
    tangent: TangentEdgeDisplayTypes,
    /// Interference edges.
    pub is_show_interference_edges: bool,
    /// Thread edges.
    pub is_show_thread_edges: bool,
    /// Automatic center marks.
    pub center_mark_options: CenterMarkOptions,
    /// Automatic center lines.
    pub center_line_options: CenterLineOptions,
    /// Bend extents (flat-pattern preferences only).
    pub is_show_bend_extents: bool,
}

impl DrawingViewPreferences {
    fn new(marks: bool) -> Self {
        Self {
            style: DrawingViewStyleTypes::VisibleEdges,
            tangent: TangentEdgeDisplayTypes::Off,
            is_show_interference_edges: true,
            is_show_thread_edges: true,
            center_mark_options: CenterMarkOptions::with_flag(marks),
            center_line_options: CenterLineOptions::with_flag(marks),
            is_show_bend_extents: false,
        }
    }

    fn flat_pattern() -> Self {
        Self {
            style: DrawingViewStyleTypes::VisibleAndHiddenEdges,
            tangent: TangentEdgeDisplayTypes::Shortened,
            is_show_interference_edges: false,
            is_show_thread_edges: false,
            center_mark_options: CenterMarkOptions::with_flag(true),
            center_line_options: CenterLineOptions::with_flag(true),
            is_show_bend_extents: true,
        }
    }

    /// Display style.
    #[must_use]
    pub fn style(&self) -> DrawingViewStyleTypes {
        self.style
    }

    /// Sets the display style (the four concrete styles only).
    pub fn set_style(&mut self, style: DrawingViewStyleTypes) -> DrawingResult<()> {
        if matches!(
            style,
            DrawingViewStyleTypes::FromParent | DrawingViewStyleTypes::Unknown
        ) {
            return Err(crate::error::rejected_value());
        }
        self.style = style;
        Ok(())
    }

    /// Tangent-edge display.
    #[must_use]
    pub fn tangent_edges_type(&self) -> TangentEdgeDisplayTypes {
        self.tangent
    }

    /// Sets the tangent-edge display (not `Unknown`).
    pub fn set_tangent_edges_type(&mut self, value: TangentEdgeDisplayTypes) -> DrawingResult<()> {
        if value == TangentEdgeDisplayTypes::Unknown {
            return Err(crate::error::rejected_value());
        }
        self.tangent = value;
        Ok(())
    }
}

/// Main or sub-assembly preferences (§6.3).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct AssemblyPreferences {
    pub iso_view_sheet_preferences: AssemblySheetPreferences,
    pub orthogonal_view_sheet_preferences: AssemblySheetPreferences,
    pub auto_dimension_preferences: AutoDimensionPreferences,
    pub drawing_view_preferences: DrawingViewPreferences,
}

impl Default for AssemblyPreferences {
    fn default() -> Self {
        Self {
            iso_view_sheet_preferences: AssemblySheetPreferences {
                is_parts_list_included: true,
                parts_list_location_type: TableLocationTypes::TopRight,
                is_sheet_created: true,
            },
            orthogonal_view_sheet_preferences: AssemblySheetPreferences {
                is_parts_list_included: false,
                parts_list_location_type: TableLocationTypes::TopLeft,
                is_sheet_created: true,
            },
            auto_dimension_preferences: AutoDimensionPreferences::default(),
            drawing_view_preferences: DrawingViewPreferences::new(false),
        }
    }
}

/// Which views a part sheet gets (§6.5).
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct ComponentSheetViewPreferences {
    pub is_orthogonal_view_added: bool,
    pub is_isometric_view_added: bool,
}

/// Part or folded-model preferences (§6.5).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct ComponentPreferences {
    pub sheet_view_preferences: ComponentSheetViewPreferences,
    pub auto_dimension_preferences: AutoDimensionPreferences,
    pub drawing_view_preferences: DrawingViewPreferences,
}

impl Default for ComponentPreferences {
    fn default() -> Self {
        Self {
            sheet_view_preferences: ComponentSheetViewPreferences {
                is_orthogonal_view_added: true,
                is_isometric_view_added: false,
            },
            auto_dimension_preferences: AutoDimensionPreferences::default(),
            drawing_view_preferences: DrawingViewPreferences::new(true),
        }
    }
}

/// Flat-pattern sheet contents (§6.6).
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct FlatPatternOrthogonalViewPreferences {
    pub is_folded_model_isometric_view_added: bool,
    pub is_bend_table_included: bool,
    pub bend_table_location: TableLocationTypes,
}

/// Flat-pattern preferences (§6.6).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct FlatPatternPreferences {
    pub orthogonal_view_sheet_preferences: FlatPatternOrthogonalViewPreferences,
    pub auto_dimension_preferences: AutoDimensionPreferences,
    pub drawing_view_preferences: DrawingViewPreferences,
}

impl Default for FlatPatternPreferences {
    fn default() -> Self {
        Self {
            orthogonal_view_sheet_preferences: FlatPatternOrthogonalViewPreferences {
                is_folded_model_isometric_view_added: false,
                is_bend_table_included: true,
                bend_table_location: TableLocationTypes::TopRight,
            },
            auto_dimension_preferences: AutoDimensionPreferences::default(),
            drawing_view_preferences: DrawingViewPreferences::flat_pattern(),
        }
    }
}

/// The preference hub (§6.1).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct AutomationPreferences {
    pub global_preferences: GlobalPreferences,
    pub main_assembly_preferences: AssemblyPreferences,
    pub sub_assembly_preferences: AssemblyPreferences,
    /// Animation sheets: view defaults only.
    pub animation_preferences: DrawingViewPreferences,
    pub component_preferences: ComponentPreferences,
    pub folded_model_preferences: ComponentPreferences,
    pub flat_pattern_preferences: FlatPatternPreferences,
    /// View layout of generated sheets.
    #[serde(default)]
    pub view_layout_preferences: ViewLayoutPreferences,
}

impl Default for AutomationPreferences {
    fn default() -> Self {
        Self {
            global_preferences: GlobalPreferences::default(),
            main_assembly_preferences: AssemblyPreferences::default(),
            sub_assembly_preferences: AssemblyPreferences::default(),
            animation_preferences: DrawingViewPreferences::new(false),
            component_preferences: ComponentPreferences::default(),
            folded_model_preferences: ComponentPreferences::default(),
            flat_pattern_preferences: FlatPatternPreferences::default(),
            view_layout_preferences: ViewLayoutPreferences::default(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_follow_the_spec() {
        let p = AutomationPreferences::default();
        assert_eq!(
            p.global_preferences.omit_components_with_keywords(),
            DEFAULT_OMIT_KEYWORDS
        );
        assert!(!p.global_preferences.is_animation_sheet_generated);
        assert!(
            p.main_assembly_preferences
                .iso_view_sheet_preferences
                .is_parts_list_included
        );
        assert!(
            !p.main_assembly_preferences
                .orthogonal_view_sheet_preferences
                .is_parts_list_included
        );
        assert!(
            !p.main_assembly_preferences
                .drawing_view_preferences
                .center_mark_options
                .is_applied_to_holes
        );
        let c = &p.component_preferences.drawing_view_preferences;
        assert!(c.center_mark_options.is_applied_to_holes);
        assert!(!c.center_mark_options.is_applied_to_fillets);
        let f = &p.flat_pattern_preferences.drawing_view_preferences;
        assert_eq!(f.style(), DrawingViewStyleTypes::VisibleAndHiddenEdges);
        assert_eq!(f.tangent_edges_type(), TangentEdgeDisplayTypes::Shortened);
        assert!(!f.is_show_thread_edges);
        assert!(f.is_show_bend_extents);
        // Every tidy-up step is on and views are scaled down to fit.
        let a = AutoDimensionPreferences::default();
        assert_eq!(a.dimension_strategy_type, DimensionStrategyTypes::Overall);
        assert!(a.is_arrange_dimensions_enabled);
        assert!(a.is_auto_scale_views_enabled);
        assert!(a.is_auto_nest_views_enabled);
        assert_eq!(a.view_fit_type, ViewFitTypes::ScaleDown);
        // Preferences stored before the switches existed read back with them on.
        let mut stored = serde_json::to_value(a).unwrap();
        let fields = stored.as_object_mut().unwrap();
        for k in [
            "is_arrange_dimensions_enabled",
            "is_auto_scale_views_enabled",
            "view_fit_type",
            "is_auto_nest_views_enabled",
        ] {
            fields.remove(k);
        }
        let back: AutoDimensionPreferences = serde_json::from_value(stored).unwrap();
        assert_eq!(back, a);
    }

    #[test]
    fn view_layout_defaults_depend_on_the_measurement_system() {
        use crate::enums::DrawingUnitTypes;
        let p = AutomationPreferences::default();
        let l = p.view_layout_preferences;
        assert_eq!(l.kept_projections(DrawingUnitTypes::Millimeter), 9);
        assert_eq!(l.kept_projections(DrawingUnitTypes::Inch), 6);
        assert_eq!(
            l.isometric_corner(DrawingUnitTypes::Millimeter),
            IsometricCornerTypes::TopRight
        );
        assert_eq!(
            l.isometric_corner(DrawingUnitTypes::Inch),
            IsometricCornerTypes::TopRight
        );
        assert_eq!(l.nest_target, NestTargetTypes::MiddleCenter);
        assert_eq!(
            IsometricCornerTypes::from_raw(2),
            Some(IsometricCornerTypes::BottomLeft)
        );
        assert_eq!(IsometricCornerTypes::from_raw(4), None);
        assert_eq!(IsometricCornerTypes::BottomRight.signs(), (1, -1));
        assert_eq!(IsometricCornerTypes::TopLeft.signs(), (-1, 1));
        // Isometric views are off for components and folded models on this path; the
        // flat-pattern sheet's bend table is on, top-right; auto-break is off.
        assert!(
            !p.component_preferences
                .sheet_view_preferences
                .is_isometric_view_added
        );
        assert!(
            !p.folded_model_preferences
                .sheet_view_preferences
                .is_isometric_view_added
        );
        let f = p.flat_pattern_preferences.orthogonal_view_sheet_preferences;
        assert!(!f.is_folded_model_isometric_view_added);
        assert!(f.is_bend_table_included);
        assert_eq!(f.bend_table_location, TableLocationTypes::TopRight);
        assert!(p.global_preferences.is_auto_break_enabled);
        assert!(!p.global_preferences.is_external_components_included);
        assert!(!p.global_preferences.is_mesh_bodies_included);
        let l = p.view_layout_preferences;
        assert_eq!(l.nest_direction, NestDirectionTypes::Horizontal);
        assert_eq!(l.forced_isometric_corner, None);
        assert_eq!(
            IsometricCornerTypes::BottomRight.nest_corner(),
            NestTargetTypes::LowerRight
        );
        // Preferences stored before the layout existed read back with the defaults.
        let mut stored = serde_json::to_value(&p).unwrap();
        stored
            .as_object_mut()
            .unwrap()
            .remove("view_layout_preferences");
        let back: AutomationPreferences = serde_json::from_value(stored).unwrap();
        assert_eq!(back, p);
    }

    #[test]
    fn setters_check_their_values() {
        let mut g = GlobalPreferences::default();
        assert!(g.set_omit_components_with_keywords("").is_err());
        g.set_omit_components_with_keywords("Pin, Clip").unwrap();
        assert!(g.omits("Dowel pin 4"));
        assert!(g.omits("CLIP-2"));
        assert!(!g.omits("Bolt"));
        // The defaults, matched as plain substrings.
        let d = GlobalPreferences::default();
        assert!(d.omits("hex BOLT m6") && d.omits("Thunderbolt") && d.omits("Bolted"));
        assert!(!d.omits("Plate"));
        g.set_omit_components_with_keywords(" , Bolt,,\t Nut ,")
            .unwrap();
        assert!(g.omits("NUT") && !g.omits("Plate"));
        g.set_omit_components_with_keywords(" plate , pin").unwrap();
        assert!(g.omits("Base Plate") && g.omits("PIN 3") && g.omits("Spinner"));
        // Only A-Z fold.
        g.set_omit_components_with_keywords("écrou").unwrap();
        assert!(g.omits("écrou m6"));
        assert!(!g.omits("ÉCROU M6"));
        // Nothing left after trimming omits nothing.
        g.set_omit_components_with_keywords(" , ,").unwrap();
        assert!(!g.omits("Bolt"));
        let mut v = DrawingViewPreferences::new(true);
        assert!(v.set_style(DrawingViewStyleTypes::FromParent).is_err());
        assert!(
            v.set_tangent_edges_type(TangentEdgeDisplayTypes::Unknown)
                .is_err()
        );
        v.set_style(DrawingViewStyleTypes::ShadedVisibleEdges)
            .unwrap();
        assert_eq!(v.style(), DrawingViewStyleTypes::ShadedVisibleEdges);
    }
}
