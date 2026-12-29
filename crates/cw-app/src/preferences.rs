//! Application preferences (core-app-ui.md §5.7, §10A.4).
//!
//! Preferences belong to the user, not to a design: they are kept in the user's options file
//! (`preferences.json` in the caddywompus configuration folder) and never in a design file.
//!
//! Members without a range accept any value. Ranged and enumerated members refuse a value
//! outside their set with code 3 and leave the stored value unchanged:
//!
//! * automatic versioning interval 15..=120 minutes (no step rule; the dialog steps by 5);
//! * automatic recovery backup interval 5..=120 minutes (stored as a double, read truncated);
//! * the four unit precisions 0..=9; hidden-edge dimming 0..=100 percent;
//! * the recovery scan frequency must be > 0 (seconds; no upper bound; stored as a 32-bit
//!   value, so its low 32 bits are what reads back, sign-extended);
//! * enumerations accept exactly their listed values.
//!
//! Graphics: every display setting except the preset can be written only while the preset
//! is Custom (code 3 otherwise). Selecting Performance or Quality shows that preset's fixed
//! values; the Custom values are the user's own profile and come back unchanged when Custom
//! is selected again.

use std::path::{Path, PathBuf};

use cw_design::units::DefaultUnitsPreferences;
use cw_units::{DistanceUnits, MassUnits, UnitSystem};
use serde_json::{Map, Value, json};

use crate::error::{AppError, AppResult, api};

/// `DefaultModelingOrientations`: Y up.
pub const Y_UP_ORIENTATION: i32 = 0;
/// `DefaultModelingOrientations`: Z up.
pub const Z_UP_ORIENTATION: i32 = 1;

/// `GraphicsPresets`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(i32)]
pub enum GraphicsPreset {
    /// Fixed values for speed.
    Performance = 0,
    /// Fixed values for looks.
    Quality = 1,
    /// The user's own values.
    Custom = 2,
}

impl GraphicsPreset {
    /// The preset of an API value.
    #[must_use]
    pub const fn from_value(v: i32) -> Option<Self> {
        match v {
            0 => Some(Self::Performance),
            1 => Some(Self::Quality),
            2 => Some(Self::Custom),
            _ => None,
        }
    }
}

fn bad(what: &str) -> AppError {
    AppError::bad_call(format!("{what} is out of range"))
}

fn in_set(v: i32, set: &[i32], what: &str) -> AppResult<()> {
    if set.contains(&v) {
        Ok(())
    } else {
        Err(bad(what))
    }
}

fn in_range(v: i32, lo: i32, hi: i32, what: &str) -> AppResult<()> {
    if (lo..=hi).contains(&v) {
        Ok(())
    } else {
        Err(bad(what))
    }
}

/// The `UserLanguages` value of the desktop's language (`LC_ALL`, `LC_MESSAGES`, `LANG`),
/// English (3) when it has no translation.
#[must_use]
pub fn os_language() -> i32 {
    let tag = ["LC_ALL", "LC_MESSAGES", "LANG"]
        .iter()
        .filter_map(|k| std::env::var(k).ok())
        .find(|v| !v.is_empty())
        .unwrap_or_default();
    language_of(&tag)
}

/// The `UserLanguages` value of a locale tag such as `de_DE.UTF-8`.
#[must_use]
pub fn language_of(tag: &str) -> i32 {
    let tag = tag.split(['.', '@']).next().unwrap_or("").replace('-', "_");
    let lang = tag.split('_').next().unwrap_or("").to_ascii_lowercase();
    let region = tag.split('_').nth(1).unwrap_or("").to_ascii_uppercase();
    match (lang.as_str(), region.as_str()) {
        ("zh", "TW" | "HK" | "MO") => 1,
        ("zh", _) => 0,
        ("cs", _) => 2,
        ("fr", _) => 4,
        ("de", _) => 5,
        ("hu", _) => 6,
        ("it", _) => 7,
        ("ja", _) => 8,
        ("ko", _) => 9,
        ("pl", _) => 10,
        ("pt", "BR") => 11,
        ("ru", _) => 12,
        ("es", _) => 13,
        ("tr", _) => 14,
        _ => 3,
    }
}

/// The caddywompus data folder: `$XDG_DATA_HOME/caddywompus`, else
/// `$HOME/.local/share/caddywompus`.
#[must_use]
pub fn data_dir() -> Option<PathBuf> {
    let base = std::env::var_os("XDG_DATA_HOME")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/share")))?;
    Some(base.join("caddywompus"))
}

/// `GeneralPreferences`.
#[derive(Clone, Debug, PartialEq)]
pub struct GeneralPreferences {
    /// `userLanguage` (`UserLanguages` 0..=14; takes effect at the next start).
    user_language: i32,
    /// `defaultModelingOrientation`.
    default_modeling_orientation: i32,
    /// `defaultOrbit` (0 constrained, 1 free).
    default_orbit: i32,
    /// `panZoomOrbitShortcuts` (0..=5).
    pan_zoom_orbit_shortcuts: i32,
    /// `userInterfaceTheme` (1 light gray, 2 dark blue, 4 follow the desktop; 0 and 3 retired).
    user_interface_theme: i32,
    /// `startupExperience` (0 home, 1 a new design of the default type).
    startup_experience: i32,
    /// `areasOfInterest` (bitwise OR of 2, 4, 16; 0 not chosen yet).
    areas_of_interest: i32,
    /// `defaultDesignType` (`DefaultDesignTypes` 0..=4).
    default_design_type: i32,
    /// `selectionBarHideBehavior` (0..=1).
    selection_bar_hide_behavior: i32,
    /// `viewCubeSize` (0..=4).
    view_cube_size: i32,
    /// `automateVersioningTimeInterval`, minutes.
    versioning_interval: i32,
    /// `automaticRecoveryBackupInterval`, minutes, stored as a double.
    recovery_interval: f64,
    /// `offlineCachePeriod`, days.
    offline_cache_period: f64,
    /// The stored option behind `isCreateNewShortcutsWhenUpdatingFusionEnabled` and its
    /// inverse `isSkipCreationWhenLiveUpdate`.
    create_new_shortcuts_when_updating: bool,
    /// `areHubNotificationsShown`.
    pub are_notifications_shown: bool,
    /// `isWindowsTouchpadUsedForGestures`: touchpad scrolling navigates.
    pub is_touchpad_used_for_gestures: bool,
    /// `isAutomaticSaveOnCloseEnabled`.
    pub is_automatic_save_on_close_enabled: bool,
    /// `isAutomaticVersioningEnabled`.
    pub is_automatic_versioning_enabled: bool,
    /// `isShowRecoverDocumentsOnStartup`.
    pub is_show_recover_documents_on_startup: bool,
    /// `isHangDetectionEnabled`.
    pub is_hang_detection_enabled: bool,
    /// `areTooltipsShown`.
    pub are_tooltips_shown: bool,
    /// `isCommandPromptShown`.
    pub is_command_prompt_shown: bool,
    /// `areTipsAndTricksShown`.
    pub are_tips_and_tricks_shown: bool,
    /// `areInCommandErrorsAndWarningsShown`.
    pub are_in_command_errors_and_warnings_shown: bool,
    /// `isGestureBasedViewNavigationUsed`.
    pub is_gesture_based_view_navigation_used: bool,
    /// `isZoomDirectionReversed`.
    pub is_zoom_direction_reversed: bool,
    /// `isCameraPivotEnabled`.
    pub is_camera_pivot_enabled: bool,
    /// `isDefaultMeasureShown`.
    pub is_default_measure_shown: bool,
    /// `isNewDocumentTabCreatesDefaultDesign`.
    pub is_new_document_tab_creates_default_design: bool,
    /// `isSpacebarRepeatsLastCommandEnabled`.
    pub is_spacebar_repeats_last_command_enabled: bool,
}

impl Default for GeneralPreferences {
    fn default() -> Self {
        Self {
            user_language: os_language(),
            default_modeling_orientation: Z_UP_ORIENTATION,
            default_orbit: 0,
            pan_zoom_orbit_shortcuts: 0,
            user_interface_theme: 4,
            startup_experience: 0,
            areas_of_interest: 0,
            default_design_type: 2,
            selection_bar_hide_behavior: 0,
            view_cube_size: 0,
            versioning_interval: 60,
            recovery_interval: 5.0,
            offline_cache_period: 15.0,
            create_new_shortcuts_when_updating: false,
            are_notifications_shown: true,
            is_touchpad_used_for_gestures: false,
            is_automatic_save_on_close_enabled: false,
            is_automatic_versioning_enabled: false,
            is_show_recover_documents_on_startup: true,
            is_hang_detection_enabled: false,
            are_tooltips_shown: true,
            is_command_prompt_shown: true,
            are_tips_and_tricks_shown: false,
            are_in_command_errors_and_warnings_shown: true,
            is_gesture_based_view_navigation_used: true,
            is_zoom_direction_reversed: false,
            is_camera_pivot_enabled: true,
            is_default_measure_shown: true,
            is_new_document_tab_creates_default_design: false,
            is_spacebar_repeats_last_command_enabled: true,
        }
    }
}

macro_rules! enum_member {
    ($get:ident, $set:ident, $field:ident, $check:expr, $what:literal) => {
        #[doc = concat!("`", $what, "`.")]
        #[must_use]
        pub const fn $get(&self) -> i32 {
            self.$field
        }

        #[doc = concat!("`", $what, "` setter.")]
        ///
        /// # Errors
        /// Code 3 for a value outside the member's set.
        pub fn $set(&mut self, value: i32) -> AppResult<bool> {
            api(|| {
                let check: fn(i32) -> AppResult<()> = $check;
                check(value)?;
                self.$field = value;
                Ok(true)
            })
        }
    };
}

impl GeneralPreferences {
    enum_member!(
        user_language,
        set_user_language,
        user_language,
        |v| in_range(v, 0, 14, "userLanguage"),
        "userLanguage"
    );
    enum_member!(
        default_modeling_orientation,
        set_default_modeling_orientation,
        default_modeling_orientation,
        |v| in_range(v, 0, 1, "defaultModelingOrientation"),
        "defaultModelingOrientation"
    );
    enum_member!(
        default_orbit,
        set_default_orbit,
        default_orbit,
        |v| in_range(v, 0, 1, "defaultOrbit"),
        "defaultOrbit"
    );
    enum_member!(
        pan_zoom_orbit_shortcuts,
        set_pan_zoom_orbit_shortcuts,
        pan_zoom_orbit_shortcuts,
        |v| in_range(v, 0, 5, "panZoomOrbitShortcuts"),
        "panZoomOrbitShortcuts"
    );
    enum_member!(
        user_interface_theme,
        set_user_interface_theme,
        user_interface_theme,
        |v| in_range(v, 0, 4, "userInterfaceTheme"),
        "userInterfaceTheme"
    );
    enum_member!(
        startup_experience,
        set_startup_experience,
        startup_experience,
        |v| in_range(v, 0, 1, "startupExperience"),
        "startupExperience"
    );
    enum_member!(
        areas_of_interest,
        set_areas_of_interest,
        areas_of_interest,
        |v| if v != 0 && v & !(2 | 4 | 16) == 0 {
            Ok(())
        } else {
            Err(bad("areasOfInterest"))
        },
        "areasOfInterest"
    );
    enum_member!(
        default_design_type,
        set_default_design_type,
        default_design_type,
        |v| in_range(v, 0, 4, "defaultDesignType"),
        "defaultDesignType"
    );
    enum_member!(
        selection_bar_hide_behavior,
        set_selection_bar_hide_behavior,
        selection_bar_hide_behavior,
        |v| in_range(v, 0, 1, "selectionBarHideBehavior"),
        "selectionBarHideBehavior"
    );
    enum_member!(
        view_cube_size,
        set_view_cube_size,
        view_cube_size,
        |v| in_range(v, 0, 4, "viewCubeSize"),
        "viewCubeSize"
    );
    enum_member!(
        automate_versioning_time_interval,
        set_automate_versioning_time_interval,
        versioning_interval,
        |v| in_range(v, 15, 120, "automateVersioningTimeInterval"),
        "automateVersioningTimeInterval"
    );

    /// `activeUserInterfaceTheme`: the stored theme, with "follow the desktop" (4) resolved
    /// each time it is read to dark blue (2) on a dark desktop and light gray (1) otherwise.
    #[must_use]
    pub const fn active_user_interface_theme(&self, desktop_dark: bool) -> i32 {
        match self.user_interface_theme {
            4 if desktop_dark => 2,
            4 => 1,
            other => other,
        }
    }

    /// `offlineCachePeriod`, days.
    #[must_use]
    pub const fn offline_cache_period(&self) -> f64 {
        self.offline_cache_period
    }

    /// `offlineCachePeriod` setter.
    ///
    /// # Errors
    /// Code 3 outside 7..=360 days.
    pub fn set_offline_cache_period(&mut self, days: f64) -> AppResult<bool> {
        api(|| {
            if !(7.0..=360.0).contains(&days) {
                return Err(bad("offlineCachePeriod"));
            }
            self.offline_cache_period = days;
            Ok(true)
        })
    }

    /// `graphicsDriver`: always automatic selection (2) on Linux.
    #[must_use]
    pub const fn graphics_driver(&self) -> i32 {
        2
    }

    /// `graphicsDriver` setter: only automatic selection (2) is a Linux driver choice.
    ///
    /// # Errors
    /// Code 3 for any other value.
    pub fn set_graphics_driver(&mut self, value: i32) -> AppResult<bool> {
        api(|| in_set(value, &[2], "graphicsDriver").map(|()| true))
    }

    /// `isCreateNewShortcutsWhenUpdatingFusionEnabled`.
    #[must_use]
    pub const fn is_create_new_shortcuts_when_updating_enabled(&self) -> bool {
        self.create_new_shortcuts_when_updating
    }

    /// `isCreateNewShortcutsWhenUpdatingFusionEnabled` setter.
    pub fn set_is_create_new_shortcuts_when_updating_enabled(&mut self, on: bool) -> bool {
        self.create_new_shortcuts_when_updating = on;
        true
    }

    /// `isSkipCreationWhenLiveUpdate`: the inverse of the same stored option.
    #[must_use]
    pub const fn is_skip_creation_when_live_update(&self) -> bool {
        !self.create_new_shortcuts_when_updating
    }

    /// `isSkipCreationWhenLiveUpdate` setter.
    pub fn set_is_skip_creation_when_live_update(&mut self, on: bool) -> bool {
        self.create_new_shortcuts_when_updating = !on;
        true
    }

    /// `automaticRecoveryBackupInterval`: the stored minutes, truncated.
    #[must_use]
    #[expect(
        clippy::cast_possible_truncation,
        reason = "the stored value is 5..=120"
    )]
    pub const fn automatic_recovery_backup_interval(&self) -> i32 {
        self.recovery_interval as i32
    }

    /// `automaticRecoveryBackupInterval` setter.
    ///
    /// # Errors
    /// Code 3 outside 5..=120 (no clamping).
    pub fn set_automatic_recovery_backup_interval(&mut self, minutes: i32) -> AppResult<bool> {
        api(|| {
            in_range(minutes, 5, 120, "automaticRecoveryBackupInterval")?;
            self.recovery_interval = f64::from(minutes);
            Ok(true)
        })
    }
}

/// `CanvasEffects`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct CanvasEffects {
    /// The environment dome.
    pub environment_dome: bool,
    /// The ground plane.
    pub ground_plane: bool,
    /// The ground shadow.
    pub ground_shadow: bool,
    /// The ground reflection.
    pub ground_reflection: bool,
    /// Object shadows.
    pub object_shadow: bool,
    /// Ambient occlusion.
    pub ambient_occlusion: bool,
    /// Anti-aliasing.
    pub anti_aliasing: bool,
}

/// The display settings a graphics preset fixes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GraphicsSettings {
    /// `selectionDisplayStyle`; `None` reads as an error (code 3).
    pub selection_display_style: Option<i32>,
    /// `degradedSelectionDisplayStyle`; `None` reads as an error (code 3).
    pub degraded_selection_display_style: Option<i32>,
    /// `transparencyEffects`.
    pub transparency_effects: i32,
    /// `minimumFramesPerSecond` (used only while dynamic).
    pub minimum_frames_per_second: f64,
    /// `isDynamic`.
    pub is_dynamic: bool,
    /// `hiddenEdgeDimming`, percent.
    pub hidden_edge_dimming: i32,
    /// `isWoodBumpEnabled`.
    pub is_wood_bump_enabled: bool,
    /// `isAnimateViewTransitions`.
    pub is_animate_view_transitions: bool,
    /// `isHighResolutionCanvasGraphicsEnabled`.
    pub is_high_resolution_canvas_graphics_enabled: bool,
    /// `isSurfaceNormalDisplayDisabled` (an int with a boolean meaning).
    pub is_surface_normal_display_disabled: i32,
    /// The canvas effects.
    pub effects: CanvasEffects,
}

impl GraphicsSettings {
    /// The Performance preset.
    pub const PERFORMANCE: Self = Self {
        selection_display_style: None,
        degraded_selection_display_style: None,
        transparency_effects: 0,
        minimum_frames_per_second: 60.0,
        is_dynamic: true,
        hidden_edge_dimming: 50,
        is_wood_bump_enabled: false,
        is_animate_view_transitions: false,
        is_high_resolution_canvas_graphics_enabled: true,
        is_surface_normal_display_disabled: 1,
        effects: CanvasEffects {
            environment_dome: false,
            ground_plane: false,
            ground_shadow: false,
            ground_reflection: false,
            object_shadow: false,
            ambient_occlusion: false,
            anti_aliasing: false,
        },
    };

    /// The Quality preset.
    pub const QUALITY: Self = Self {
        selection_display_style: Some(0),
        degraded_selection_display_style: Some(0),
        transparency_effects: 1,
        minimum_frames_per_second: 0.0,
        is_dynamic: false,
        hidden_edge_dimming: 50,
        is_wood_bump_enabled: true,
        is_animate_view_transitions: true,
        is_high_resolution_canvas_graphics_enabled: true,
        is_surface_normal_display_disabled: 0,
        effects: CanvasEffects {
            environment_dome: false,
            ground_plane: true,
            ground_shadow: true,
            ground_reflection: false,
            object_shadow: true,
            ambient_occlusion: true,
            anti_aliasing: true,
        },
    };

    /// The out-of-box Custom profile.
    pub const CUSTOM_DEFAULT: Self = Self {
        selection_display_style: Some(0),
        degraded_selection_display_style: None,
        transparency_effects: 0,
        minimum_frames_per_second: 35.0,
        is_dynamic: true,
        hidden_edge_dimming: 50,
        is_wood_bump_enabled: true,
        is_animate_view_transitions: true,
        is_high_resolution_canvas_graphics_enabled: true,
        is_surface_normal_display_disabled: 0,
        effects: CanvasEffects {
            environment_dome: false,
            ground_plane: true,
            ground_shadow: true,
            ground_reflection: false,
            object_shadow: false,
            ambient_occlusion: true,
            anti_aliasing: true,
        },
    };
}

/// `GraphicsPreferences`.
#[derive(Clone, Debug, PartialEq)]
pub struct GraphicsPreferences {
    preset: GraphicsPreset,
    custom: GraphicsSettings,
}

impl Default for GraphicsPreferences {
    fn default() -> Self {
        Self {
            preset: GraphicsPreset::Custom,
            custom: GraphicsSettings::CUSTOM_DEFAULT,
        }
    }
}

impl GraphicsPreferences {
    /// `graphicsPreset`.
    #[must_use]
    pub const fn graphics_preset(&self) -> GraphicsPreset {
        self.preset
    }

    /// `graphicsPreset` setter (always allowed).
    ///
    /// # Errors
    /// Code 3 for a value that is not a preset.
    pub fn set_graphics_preset(&mut self, value: i32) -> AppResult<bool> {
        api(|| {
            self.preset = GraphicsPreset::from_value(value).ok_or_else(|| bad("graphicsPreset"))?;
            Ok(true)
        })
    }

    /// The settings in effect.
    #[must_use]
    pub const fn settings(&self) -> GraphicsSettings {
        match self.preset {
            GraphicsPreset::Performance => GraphicsSettings::PERFORMANCE,
            GraphicsPreset::Quality => GraphicsSettings::QUALITY,
            GraphicsPreset::Custom => self.custom,
        }
    }

    /// Changes the canvas effects from the Effects menu: the settings in effect become the
    /// custom profile with `effects`, and the preset becomes Custom.
    pub fn choose_effects(&mut self, effects: CanvasEffects) {
        let mut s = self.settings();
        s.effects = effects;
        self.custom = s;
        self.preset = GraphicsPreset::Custom;
    }

    /// `selectionDisplayStyle`.
    ///
    /// # Errors
    /// Code 3 when the setting in effect has no API value.
    pub fn selection_display_style(&self) -> AppResult<i32> {
        api(|| {
            self.settings()
                .selection_display_style
                .ok_or_else(|| AppError::bad_call("the selection display style has no API value"))
        })
    }

    /// `degradedSelectionDisplayStyle`.
    ///
    /// # Errors
    /// Code 3 when the setting in effect has no API value.
    pub fn degraded_selection_display_style(&self) -> AppResult<i32> {
        api(|| {
            self.settings()
                .degraded_selection_display_style
                .ok_or_else(|| {
                    AppError::bad_call("the degraded selection display style has no API value")
                })
        })
    }

    /// Changes one Custom setting.
    ///
    /// # Errors
    /// Code 3 unless the preset is Custom, or when `check` refuses the new settings.
    pub fn update(
        &mut self,
        change: impl FnOnce(&mut GraphicsSettings),
        check: impl FnOnce(&GraphicsSettings) -> bool,
    ) -> AppResult<bool> {
        api(|| {
            if self.preset != GraphicsPreset::Custom {
                return Err(AppError::bad_call(
                    "graphics settings change only under the Custom preset",
                ));
            }
            let mut next = self.custom;
            change(&mut next);
            if !check(&next) {
                return Err(bad("the graphics setting"));
            }
            self.custom = next;
            Ok(true)
        })
    }

    /// `hiddenEdgeDimming` setter.
    ///
    /// # Errors
    /// Code 3 outside Custom or outside 0..=100.
    pub fn set_hidden_edge_dimming(&mut self, percent: i32) -> AppResult<bool> {
        self.update(
            |s| s.hidden_edge_dimming = percent,
            |s| (0..=100).contains(&s.hidden_edge_dimming),
        )
    }

    /// `selectionDisplayStyle` setter.
    ///
    /// # Errors
    /// Code 3 outside Custom or for a value other than 0 and 1.
    pub fn set_selection_display_style(&mut self, value: i32) -> AppResult<bool> {
        self.update(
            |s| s.selection_display_style = Some(value),
            |_| (0..=1).contains(&value),
        )
    }

    /// `degradedSelectionDisplayStyle` setter.
    ///
    /// # Errors
    /// Code 3 outside Custom or for a value other than 0 and 1.
    pub fn set_degraded_selection_display_style(&mut self, value: i32) -> AppResult<bool> {
        self.update(
            |s| s.degraded_selection_display_style = Some(value),
            |_| (0..=1).contains(&value),
        )
    }

    /// `transparencyEffects` setter.
    ///
    /// # Errors
    /// Code 3 outside Custom or for a value other than 0 and 1.
    pub fn set_transparency_effects(&mut self, value: i32) -> AppResult<bool> {
        self.update(
            |s| s.transparency_effects = value,
            |_| (0..=1).contains(&value),
        )
    }

    /// `isDynamic` setter.
    ///
    /// # Errors
    /// Code 3 outside Custom.
    pub fn set_is_dynamic(&mut self, on: bool) -> AppResult<bool> {
        self.update(|s| s.is_dynamic = on, |_| true)
    }

    /// `minimumFramesPerSecond` setter.
    ///
    /// # Errors
    /// Code 3 outside Custom.
    pub fn set_minimum_frames_per_second(&mut self, fps: f64) -> AppResult<bool> {
        self.update(|s| s.minimum_frames_per_second = fps, |_| fps.is_finite())
    }

    /// `isAnimateViewTransitions` setter.
    ///
    /// # Errors
    /// Code 3 outside Custom.
    pub fn set_is_animate_view_transitions(&mut self, on: bool) -> AppResult<bool> {
        self.update(|s| s.is_animate_view_transitions = on, |_| true)
    }

    /// Sets one canvas effect.
    ///
    /// # Errors
    /// Code 3 outside Custom.
    pub fn set_effects(&mut self, effects: CanvasEffects) -> AppResult<bool> {
        self.update(|s| s.effects = effects, |_| true)
    }
}

/// `UnitAndValuePreferences`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UnitAndValuePreferences {
    general_precision: i32,
    angular_precision: i32,
    scientific_notation_precision: i32,
    minimum_precision_when_hiding_zeros: i32,
    foot_and_inch_display_format: i32,
    degree_display_format: i32,
    material_display_unit: i32,
    /// `isPeriodDecimalPoint` (false: comma).
    pub is_period_decimal_point: bool,
    /// `areAbbreviationsForUnitDisplayed`.
    pub are_abbreviations_for_unit_displayed: bool,
    /// `areSymbolsForUnitDisplayed`.
    pub are_symbols_for_unit_displayed: bool,
    /// `isScientificNotationUsed`.
    pub is_scientific_notation_used: bool,
    /// `useScientficNotationAbove` (sic), whole digits.
    pub use_scientific_notation_above: i32,
    /// `useScientficNotationBelow` (sic), nonzero decimals.
    pub use_scientific_notation_below: i32,
    /// `areTrailingZerosHidden`.
    pub are_trailing_zeros_hidden: bool,
}

impl Default for UnitAndValuePreferences {
    fn default() -> Self {
        Self {
            general_precision: 3,
            angular_precision: 1,
            scientific_notation_precision: 3,
            minimum_precision_when_hiding_zeros: 2,
            foot_and_inch_display_format: 0,
            degree_display_format: 0,
            material_display_unit: 0,
            is_period_decimal_point: true,
            are_abbreviations_for_unit_displayed: true,
            are_symbols_for_unit_displayed: false,
            is_scientific_notation_used: true,
            use_scientific_notation_above: 5,
            use_scientific_notation_below: 4,
            are_trailing_zeros_hidden: true,
        }
    }
}

impl UnitAndValuePreferences {
    enum_member!(
        general_precision,
        set_general_precision,
        general_precision,
        |v| in_range(v, 0, 9, "generalPrecision"),
        "generalPrecision"
    );
    enum_member!(
        angular_precision,
        set_angular_precision,
        angular_precision,
        |v| in_range(v, 0, 9, "angularPrecision"),
        "angularPrecision"
    );
    enum_member!(
        scientific_notation_precision,
        set_scientific_notation_precision,
        scientific_notation_precision,
        |v| in_range(v, 0, 9, "scientificNotationPrecision"),
        "scientificNotationPrecision"
    );
    enum_member!(
        minimum_precision_when_hiding_zeros,
        set_minimum_precision_when_hiding_zeros,
        minimum_precision_when_hiding_zeros,
        |v| in_range(v, 0, 9, "minimumPrecisionWhenHidingZeros"),
        "minimumPrecisionWhenHidingZeros"
    );
    enum_member!(
        foot_and_inch_display_format,
        set_foot_and_inch_display_format,
        foot_and_inch_display_format,
        |v| in_range(v, 0, 2, "footAndInchDisplayFormat"),
        "footAndInchDisplayFormat"
    );
    enum_member!(
        degree_display_format,
        set_degree_display_format,
        degree_display_format,
        |v| in_range(v, 0, 1, "degreeDisplayFormat"),
        "degreeDisplayFormat"
    );
    enum_member!(
        material_display_unit,
        set_material_display_unit,
        material_display_unit,
        |v| in_range(v, 0, 7, "materialDisplayUnit"),
        "materialDisplayUnit"
    );
}

/// `APIPreferences`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ApiPreferences {
    default_script_language: i32,
    default_add_in_language: i32,
    default_path: Option<PathBuf>,
    debugging_port: i32,
    /// `isDeveloperToolsEnabled`.
    pub is_developer_tools_enabled: bool,
}

impl Default for ApiPreferences {
    fn default() -> Self {
        Self {
            default_script_language: 0,
            default_add_in_language: 0,
            default_path: data_dir().map(|d| d.join("API")),
            debugging_port: 9000,
            is_developer_tools_enabled: false,
        }
    }
}

impl ApiPreferences {
    enum_member!(
        default_script_language,
        set_default_script_language,
        default_script_language,
        |v| in_set(v, &[0, 1, 2, 3], "defaultScriptLanguage"),
        "defaultScriptLanguage"
    );
    enum_member!(
        default_add_in_language,
        set_default_add_in_language,
        default_add_in_language,
        |v| in_set(v, &[0, 1, 2, 3], "defaultAddInLanguage"),
        "defaultAddInLanguage"
    );
    enum_member!(
        debugging_port,
        set_debugging_port,
        debugging_port,
        |v| if v >= 0 {
            Ok(())
        } else {
            Err(bad("debuggingPort"))
        },
        "debuggingPort"
    );

    /// `defaultPathForScriptsAndAddIns`: scripts live in its `Scripts` folder and add-ins in
    /// its `AddIns` folder.
    ///
    /// # Errors
    /// Code 3 when no path is stored.
    pub fn default_path_for_scripts_and_add_ins(&self) -> AppResult<PathBuf> {
        api(|| {
            self.default_path
                .clone()
                .ok_or_else(|| AppError::bad_call("no scripts and add-ins path is set"))
        })
    }

    /// `defaultPathForScriptsAndAddIns` setter.
    ///
    /// # Errors
    /// Code 3 for a path that does not exist or is not a folder.
    pub fn set_default_path_for_scripts_and_add_ins(&mut self, path: &Path) -> AppResult<bool> {
        api(|| {
            if !path.is_dir() {
                return Err(AppError::bad_call("the path is not an existing folder"));
            }
            self.default_path = Some(path.to_path_buf());
            Ok(true)
        })
    }
}

/// `CompatibilityPreferences` (the members that apply on Linux).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CompatibilityPreferences {
    recover_save_scan_frequency: u32,
    /// `isHighDPIScaling`.
    pub is_high_dpi_scaling: bool,
    /// `isEventPerformanceLogged`.
    pub is_event_performance_logged: bool,
    /// `isCacheGraphicsOnDocumentSave`: saved designs carry cached display graphics.
    pub is_cache_graphics_on_document_save: bool,
    /// `isUseLatestSpaceMouseDriver`.
    pub is_use_latest_space_mouse_driver: bool,
    qt_rendering_interface: i32,
    chromium_graphics_backend: i32,
    /// `isAcceleratedDataTransfer`.
    pub is_accelerated_data_transfer: bool,
    /// `isCompatibleLegacyDataTransfer`.
    pub is_compatible_legacy_data_transfer: bool,
    /// `isOverrideChromiumGPUWorkarounds`.
    pub is_override_gpu_workarounds: bool,
    /// The stored option behind `isLogHTTPRequestAndResponseBodies`.
    log_http_bodies: bool,
    /// `isWindowParentingForPalettesEnforced`.
    pub is_window_parenting_for_palettes_enforced: bool,
}

impl Default for CompatibilityPreferences {
    fn default() -> Self {
        Self {
            recover_save_scan_frequency: 15,
            is_high_dpi_scaling: true,
            is_event_performance_logged: false,
            is_cache_graphics_on_document_save: true,
            is_use_latest_space_mouse_driver: true,
            qt_rendering_interface: 2,
            chromium_graphics_backend: 2,
            is_accelerated_data_transfer: true,
            is_compatible_legacy_data_transfer: true,
            is_override_gpu_workarounds: false,
            log_http_bodies: true,
            is_window_parenting_for_palettes_enforced: true,
        }
    }
}

impl CompatibilityPreferences {
    enum_member!(
        qt_rendering_interface,
        set_qt_rendering_interface,
        qt_rendering_interface,
        |v| in_set(v, &[1, 2, 4], "qtRenderingInterface"),
        "qtRenderingInterface"
    );
    enum_member!(
        chromium_graphics_backend,
        set_chromium_graphics_backend,
        chromium_graphics_backend,
        |v| in_set(v, &[0, 1, 2, 5, 6, 7, 8], "chromiumGraphicsBackend"),
        "chromiumGraphicsBackend"
    );

    /// `isLogHTTPRequestAndResponseBodies`: the stored option counts only together with the
    /// extra HTTP logging switch, which this application does not have, so it reads false.
    #[must_use]
    pub const fn is_log_http_request_and_response_bodies(&self) -> bool {
        false
    }

    /// The stored Log HTTP Request and Response Bodies option (what the Preferences page
    /// shows).
    #[must_use]
    pub const fn stored_log_http_bodies(&self) -> bool {
        self.log_http_bodies
    }

    /// `isLogHTTPRequestAndResponseBodies` setter: stores the option.
    pub fn set_is_log_http_request_and_response_bodies(&mut self, on: bool) -> bool {
        self.log_http_bodies = on;
        true
    }

    /// `recoverSaveScanFrequency`, seconds: the stored 32-bit value sign-extended.
    #[must_use]
    #[expect(
        clippy::cast_possible_wrap,
        clippy::cast_sign_loss,
        reason = "reads back sign-extended"
    )]
    pub const fn recover_save_scan_frequency(&self) -> u64 {
        self.recover_save_scan_frequency as i32 as i64 as u64
    }

    /// `recoverSaveScanFrequency` setter: keeps the low 32 bits.
    ///
    /// # Errors
    /// Code 3 for 0.
    #[expect(clippy::cast_possible_truncation, reason = "stored as a 32-bit value")]
    pub fn set_recover_save_scan_frequency(&mut self, seconds: u64) -> AppResult<bool> {
        api(|| {
            if seconds == 0 {
                return Err(bad("recoverSaveScanFrequency"));
            }
            self.recover_save_scan_frequency = seconds as u32;
            Ok(true)
        })
    }

    /// The period of the recovery scan: the stored seconds, at least one.
    #[must_use]
    pub fn scan_period(&self) -> std::time::Duration {
        let s = self.recover_save_scan_frequency.cast_signed();
        std::time::Duration::from_secs(u64::from(s.max(1).unsigned_abs()))
    }
}

/// `NetworkPreferences` (the proxy setting starts at automatic, 0).
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct NetworkPreferences {
    proxy_setting: i32,
}

impl NetworkPreferences {
    enum_member!(
        network_proxy_setting,
        set_network_proxy_setting,
        proxy_setting,
        |v| in_range(v, 0, 3, "networkProxySetting"),
        "networkProxySetting"
    );

    /// `proxyHost`: empty.
    #[must_use]
    pub const fn proxy_host(&self) -> &str {
        ""
    }

    /// `proxyPort`: −1 (none).
    #[must_use]
    pub const fn proxy_port(&self) -> i32 {
        -1
    }

    /// `proxyHost` setter.
    ///
    /// # Errors
    /// Always code 3: the proxy endpoint cannot be written through this member.
    pub fn set_proxy_host(&mut self, _host: &str) -> AppResult<bool> {
        api(|| Err(AppError::bad_call("the proxy host cannot be set")))
    }

    /// `proxyPort` setter.
    ///
    /// # Errors
    /// Always code 3: the proxy endpoint cannot be written through this member.
    pub fn set_proxy_port(&mut self, _port: i32) -> AppResult<bool> {
        api(|| Err(AppError::bad_call("the proxy port cannot be set")))
    }
}

/// `ProductUsageData`: nothing is collected, so every member reads false.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct ProductUsageData;

impl ProductUsageData {
    /// `isTrackingToImproveSoftwareEnabled`, `isTrackingToImproveCommunicationEnabled`,
    /// `isGoogleAnalyticsTrackingEnabled` and `isLearningPanelContextEnabled`: false.
    #[must_use]
    pub const fn is_enabled(self) -> bool {
        false
    }

    /// `isGoogleAnalyticsTrackingEnabled` setter: changes nothing and returns false.
    #[must_use]
    pub const fn set_google_analytics_tracking_enabled(self, _on: bool) -> bool {
        false
    }

    /// `isLearningPanelContextEnabled` setter: false is accepted.
    ///
    /// # Errors
    /// Code 3 for true.
    pub fn set_learning_panel_context_enabled(self, on: bool) -> AppResult<bool> {
        api(|| {
            if on {
                Err(AppError::bad_call(
                    "the learning panel context cannot be enabled",
                ))
            } else {
                Ok(true)
            }
        })
    }
}

/// The PMI preferences (Preferences → General → Design → PMI): the defaults new PMI
/// takes.
#[derive(Clone, Debug, PartialEq)]
pub struct PmiPreferences {
    /// Default Standard for PMI: `ISOStandard`, `ASMEStandard` or `InferStandard`; empty
    /// (the default) picks no standard, which infers it from the units.
    pub standard: String,
    /// Use Automatic Size for PMI.
    pub use_automatic_size: bool,
    /// Default Size for PMI (cm).
    pub size_cm: f64,
    /// Default Size for General Notes: 0 Small, 1 Medium, 2 Large, 3 Custom.
    pub general_note_size: i32,
    /// Custom Default Size for General Notes (0 to 1000).
    pub custom_general_note_size: f64,
    /// Default Tolerance for PMI (cm).
    pub tolerance_cm: f64,
    /// Default Precision for PMI: decimal places, 0 to 9.
    pub precision: i32,
    /// Default Leading Zero for PMI.
    pub leading_zero: bool,
    /// Default Trailing Zero for PMI.
    pub trailing_zero: bool,
}

impl Default for PmiPreferences {
    fn default() -> Self {
        Self {
            standard: String::new(),
            use_automatic_size: true,
            size_cm: 0.5,
            general_note_size: 1,
            custom_general_note_size: 50.0,
            tolerance_cm: 0.01,
            precision: 3,
            leading_zero: true,
            trailing_zero: false,
        }
    }
}

impl PmiPreferences {
    fn to_json(&self) -> Value {
        json!({
            "DefaultDrawingStandard": self.standard,
            "UseAutoAnnotationSize": self.use_automatic_size,
            "DefaultAnnotationSize": self.size_cm,
            "DefaultGeneralNoteSizeOption": self.general_note_size,
            "DefaultGeneralNoteCustomSize": self.custom_general_note_size,
            "DefaultAnnotationTolerance": self.tolerance_cm,
            "DefaultAnnotationPrecision": self.precision,
            "DefaultAnnotationLeadingZero": self.leading_zero,
            "DefaultAnnotationTrailingZero": self.trailing_zero,
        })
    }

    fn read_json(&mut self, m: &Map<String, Value>) {
        if let Some(v) = m.get("DefaultDrawingStandard").and_then(Value::as_str)
            && ["", "ISOStandard", "ASMEStandard", "InferStandard"].contains(&v)
        {
            v.clone_into(&mut self.standard);
        }
        if let Some(v) = get_bool(m, "UseAutoAnnotationSize") {
            self.use_automatic_size = v;
        }
        if let Some(v) = m.get("DefaultAnnotationSize").and_then(Value::as_f64)
            && v > 0.0
        {
            self.size_cm = v;
        }
        if let Some(v) = m
            .get("DefaultGeneralNoteSizeOption")
            .and_then(Value::as_i64)
            && (0..=3).contains(&v)
        {
            self.general_note_size = i32::try_from(v).unwrap_or(1);
        }
        if let Some(v) = m
            .get("DefaultGeneralNoteCustomSize")
            .and_then(Value::as_f64)
            && (0.0..=1000.0).contains(&v)
        {
            self.custom_general_note_size = v;
        }
        if let Some(v) = m.get("DefaultAnnotationTolerance").and_then(Value::as_f64)
            && v >= 0.0
        {
            self.tolerance_cm = v;
        }
        if let Some(v) = m.get("DefaultAnnotationPrecision").and_then(Value::as_i64)
            && (0..=9).contains(&v)
        {
            self.precision = i32::try_from(v).unwrap_or(3);
        }
        if let Some(v) = get_bool(m, "DefaultAnnotationLeadingZero") {
            self.leading_zero = v;
        }
        if let Some(v) = get_bool(m, "DefaultAnnotationTrailingZero") {
            self.trailing_zero = v;
        }
    }
}

/// The drawing viewer's graphics profile (the `drawingGraphics` member of the options
/// file, read when the application starts).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DrawingGraphicsProfile {
    /// `CurveTessellationTol`: the curve tessellation percent as stored (any unsigned
    /// 32-bit value), when the profile holds one.
    pub curve_tessellation_tol: Option<u32>,
}

impl DrawingGraphicsProfile {
    fn to_json(&self) -> Value {
        let mut m = Map::new();
        if let Some(v) = self.curve_tessellation_tol {
            m.insert("CurveTessellationTol".into(), json!(v));
        }
        Value::Object(m)
    }

    fn read_json(m: &Map<String, Value>) -> Self {
        Self {
            curve_tessellation_tol: m
                .get("CurveTessellationTol")
                .and_then(Value::as_u64)
                .and_then(|v| u32::try_from(v).ok()),
        }
    }
}

/// The stored curve tessellation setting the drawing viewer reads from `profile`: 0 with no
/// profile (the viewer keeps its initial setting), the profile's value, or all ones (the
/// profile's default for a missing unsigned value) when the profile has none.
#[must_use]
pub fn drawing_curve_tessellation(profile: Option<&DrawingGraphicsProfile>) -> u32 {
    profile.map_or(0, |p| {
        p.curve_tessellation_tol
            .unwrap_or(cw_drawing::curve_display::MISSING_TESSELLATION_SETTING)
    })
}

/// The feature switch that sends flat-pattern exports through the unified 2D export
/// (off unless turned on).
pub const UNIFIED_2D_EXPORT: &str = "design-sm-unified-export";

/// `Preferences`: every preference group of the application.
#[derive(Clone, Debug, PartialEq)]
pub struct Preferences {
    /// `generalPreferences`.
    pub general: GeneralPreferences,
    /// `graphicsPreferences`.
    pub graphics: GraphicsPreferences,
    /// `unitAndValuePreferences`.
    pub units: UnitAndValuePreferences,
    /// `apiPreferences`.
    pub api: ApiPreferences,
    /// `compatibilityPreferences`.
    pub compatibility: CompatibilityPreferences,
    /// `networkPreferences`.
    pub network: NetworkPreferences,
    /// `productUsageData`.
    pub usage: ProductUsageData,
    /// `gridPreferences.isLayoutGridLockEnabled`.
    pub is_layout_grid_lock_enabled: bool,
    /// The design product's preferences (`productPreferences.itemByName("Design")`).
    pub design: cw_design::preferences::ProductPreferences,
    /// Default Units → Design: the units of new designs.
    pub default_units: DefaultUnitsPreferences,
    /// The layout grid and move increments.
    pub grid: GridPreferences,
    /// The PMI defaults.
    pub pmi: PmiPreferences,
    /// The drawing viewer's graphics profile, when there is one.
    pub drawing_graphics: Option<DrawingGraphicsProfile>,
    /// Feature switches by name (the `features` member of the options file); a missing
    /// switch is off.
    pub features: std::collections::BTreeMap<String, bool>,
    /// The values of the data-described pages ([`crate::pref_pages`]) by option id; a
    /// missing option has its default.
    pub pages: std::collections::BTreeMap<String, Value>,
}

impl Default for Preferences {
    fn default() -> Self {
        Self {
            general: GeneralPreferences::default(),
            graphics: GraphicsPreferences::default(),
            units: UnitAndValuePreferences::default(),
            api: ApiPreferences::default(),
            compatibility: CompatibilityPreferences::default(),
            network: NetworkPreferences::default(),
            usage: ProductUsageData,
            is_layout_grid_lock_enabled: true,
            design: cw_design::preferences::ProductPreferences::default(),
            default_units: DefaultUnitsPreferences::default(),
            grid: GridPreferences::default(),
            pmi: PmiPreferences::default(),
            drawing_graphics: None,
            features: std::collections::BTreeMap::new(),
            pages: std::collections::BTreeMap::new(),
        }
    }
}

/// The units the grid and increment settings are kept for, in order: millimetre,
/// centimetre, metre, inch, foot, mil.
pub const GRID_UNITS: [DistanceUnits; 6] = [
    DistanceUnits::Millimeter,
    DistanceUnits::Centimeter,
    DistanceUnits::Meter,
    DistanceUnits::Inch,
    DistanceUnits::Foot,
    DistanceUnits::Mil,
];

/// The JSON key suffixes of [`GRID_UNITS`].
const GRID_UNIT_KEYS: [&str; 6] = ["MM", "CM", "M", "IN", "FT", "MIL"];

/// The layout grid and move increment settings (Grid Settings and Set Increments). The
/// fixed grid's spacing and subdivisions and the fixed distance increment are kept for each
/// of [`GRID_UNITS`] and shown in the active design's length unit; any other unit uses
/// the fallback values.
#[derive(Clone, Debug, PartialEq)]
pub struct GridPreferences {
    /// The adaptive grid (false: the fixed grid).
    pub adaptive_grid: bool,
    /// Reference numbers show on the grid.
    pub reference_numbers: bool,
    /// Fixed increments (false: adaptive).
    pub fixed_increments: bool,
    /// The fixed rotation increment, degrees.
    pub angle_increment: f64,
    spacing: [f64; 6],
    subdivisions: [u32; 6],
    distance_increment: [f64; 6],
}

impl Default for GridPreferences {
    fn default() -> Self {
        Self {
            adaptive_grid: true,
            reference_numbers: true,
            fixed_increments: false,
            angle_increment: 5.0,
            spacing: [250.0, 25.0, 0.25, 5.0, 0.5, 5000.0],
            subdivisions: [5; 6],
            distance_increment: [5.0, 0.5, 0.05, 0.5, 0.05, 5.0],
        }
    }
}

/// The fixed grid spacing, subdivisions and distance increment for a unit without stored
/// values.
pub const GRID_FALLBACK: (f64, u32, f64) = (100.0, 10, 5.0);

fn grid_slot(unit: DistanceUnits) -> Option<usize> {
    GRID_UNITS.iter().position(|u| *u == unit)
}

impl GridPreferences {
    /// The fixed grid's major spacing in `unit`.
    #[must_use]
    pub fn spacing(&self, unit: DistanceUnits) -> f64 {
        grid_slot(unit).map_or(GRID_FALLBACK.0, |i| self.spacing[i])
    }

    /// The fixed grid's minor subdivisions for `unit`.
    #[must_use]
    pub fn subdivisions(&self, unit: DistanceUnits) -> u32 {
        grid_slot(unit).map_or(GRID_FALLBACK.1, |i| self.subdivisions[i])
    }

    /// The fixed distance increment in `unit`.
    #[must_use]
    pub fn distance_increment(&self, unit: DistanceUnits) -> f64 {
        grid_slot(unit).map_or(GRID_FALLBACK.2, |i| self.distance_increment[i])
    }

    /// Sets the fixed grid for `unit` (ignored for a unit without stored values).
    pub fn set_fixed_grid(&mut self, unit: DistanceUnits, spacing: f64, subdivisions: u32) {
        if let Some(i) = grid_slot(unit) {
            self.spacing[i] = spacing.max(0.0);
            self.subdivisions[i] = subdivisions.max(1);
        }
    }

    /// Sets the fixed distance increment for `unit` (ignored for a unit without stored
    /// values).
    pub fn set_distance_increment(&mut self, unit: DistanceUnits, value: f64) {
        if let Some(i) = grid_slot(unit)
            && value > 0.0
        {
            self.distance_increment[i] = value;
        }
    }

    fn to_json(&self) -> Value {
        let mut m = Map::new();
        m.insert("isAdaptiveGrid".into(), json!(self.adaptive_grid));
        m.insert(
            "isGridReferenceNumbersShown".into(),
            json!(self.reference_numbers),
        );
        m.insert("isFixedIncrements".into(), json!(self.fixed_increments));
        m.insert("fixedAngleIncrement".into(), json!(self.angle_increment));
        for (i, k) in GRID_UNIT_KEYS.iter().enumerate() {
            m.insert(format!("fixedGridSpacingIn{k}"), json!(self.spacing[i]));
            m.insert(
                format!("fixedGridSubdivisions{k}"),
                json!(self.subdivisions[i]),
            );
            m.insert(
                format!("fixedDistanceIncrement{k}"),
                json!(self.distance_increment[i]),
            );
        }
        Value::Object(m)
    }

    fn read_json(&mut self, m: &Map<String, Value>) {
        if let Some(v) = get_bool(m, "isAdaptiveGrid") {
            self.adaptive_grid = v;
        }
        if let Some(v) = get_bool(m, "isGridReferenceNumbersShown") {
            self.reference_numbers = v;
        }
        if let Some(v) = get_bool(m, "isFixedIncrements") {
            self.fixed_increments = v;
        }
        if let Some(v) = m.get("fixedAngleIncrement").and_then(Value::as_f64)
            && v > 0.0
        {
            self.angle_increment = v;
        }
        for (i, k) in GRID_UNIT_KEYS.iter().enumerate() {
            if let Some(v) = m
                .get(&format!("fixedGridSpacingIn{k}"))
                .and_then(Value::as_f64)
                && v >= 0.0
            {
                self.spacing[i] = v;
            }
            if let Some(v) = m
                .get(&format!("fixedGridSubdivisions{k}"))
                .and_then(Value::as_u64)
                .and_then(|v| u32::try_from(v).ok())
                && v >= 1
            {
                self.subdivisions[i] = v;
            }
            if let Some(v) = m
                .get(&format!("fixedDistanceIncrement{k}"))
                .and_then(Value::as_f64)
                && v > 0.0
            {
                self.distance_increment[i] = v;
            }
        }
    }
}

fn default_units_json(u: &DefaultUnitsPreferences) -> Value {
    json!({
        "defaultUnitSystem": u.default_unit_system() as i32,
        "distanceDisplayUnits": u.distance_display_units() as i32,
        "massDisplayUnits": u.mass_display_units() as i32,
    })
}

fn read_default_units(m: &Map<String, Value>) -> DefaultUnitsPreferences {
    let system = get_i32(m, "defaultUnitSystem")
        .and_then(UnitSystem::from_api)
        .unwrap_or(cw_design::units::DEFAULT_NEW_DESIGN_SYSTEM);
    let mut u = DefaultUnitsPreferences::with_system(system);
    if system == UnitSystem::Custom {
        if let Some(d) = get_i32(m, "distanceDisplayUnits").and_then(DistanceUnits::from_api) {
            u.set_distance_display_units(d);
        }
        if let Some(w) = get_i32(m, "massDisplayUnits").and_then(MassUnits::from_api) {
            u.set_mass_display_units(w);
        }
    }
    u
}

/// The name of the options file in the configuration folder.
pub const OPTIONS_FILE: &str = "preferences.json";

/// The caddywompus configuration folder: `$XDG_CONFIG_HOME/caddywompus`, else
/// `$HOME/.config/caddywompus`.
#[must_use]
pub fn config_dir() -> Option<PathBuf> {
    let base = std::env::var_os("XDG_CONFIG_HOME")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))?;
    Some(base.join("caddywompus"))
}

fn get_i32(m: &Map<String, Value>, key: &str) -> Option<i32> {
    m.get(key)?.as_i64().and_then(|v| i32::try_from(v).ok())
}

fn get_bool(m: &Map<String, Value>, key: &str) -> Option<bool> {
    m.get(key)?.as_bool()
}

impl Preferences {
    /// Whether the feature switch `name` is on.
    #[must_use]
    pub fn feature(&self, name: &str) -> bool {
        self.features.get(name).copied().unwrap_or(false)
    }

    /// The options as JSON.
    #[must_use]
    pub fn to_json(&self) -> Value {
        let g = &self.general;
        let c = &self.graphics.custom;
        let u = &self.units;
        let mut out = json!({
            "general": {
                "userLanguage": g.user_language,
                "defaultModelingOrientation": g.default_modeling_orientation,
                "defaultOrbit": g.default_orbit,
                "panZoomOrbitShortcuts": g.pan_zoom_orbit_shortcuts,
                "userInterfaceTheme": g.user_interface_theme,
                "startupExperience": g.startup_experience,
                "areasOfInterest": g.areas_of_interest,
                "defaultDesignType": g.default_design_type,
                "selectionBarHideBehavior": g.selection_bar_hide_behavior,
                "viewCubeSize": g.view_cube_size,
                "automateVersioningTimeInterval": g.versioning_interval,
                "automaticRecoveryBackupInterval": g.recovery_interval,
                "offlineCachePeriod": g.offline_cache_period,
                "isCreateNewShortcutsWhenUpdatingFusionEnabled": g.create_new_shortcuts_when_updating,
                "areHubNotificationsShown": g.are_notifications_shown,
                "isWindowsTouchpadUsedForGestures": g.is_touchpad_used_for_gestures,
                "isAutomaticSaveOnCloseEnabled": g.is_automatic_save_on_close_enabled,
                "isAutomaticVersioningEnabled": g.is_automatic_versioning_enabled,
                "isShowRecoverDocumentsOnStartup": g.is_show_recover_documents_on_startup,
                "isHangDetectionEnabled": g.is_hang_detection_enabled,
                "areTooltipsShown": g.are_tooltips_shown,
                "isCommandPromptShown": g.is_command_prompt_shown,
                "areTipsAndTricksShown": g.are_tips_and_tricks_shown,
                "areInCommandErrorsAndWarningsShown": g.are_in_command_errors_and_warnings_shown,
                "isGestureBasedViewNavigationUsed": g.is_gesture_based_view_navigation_used,
                "isZoomDirectionReversed": g.is_zoom_direction_reversed,
                "isCameraPivotEnabled": g.is_camera_pivot_enabled,
                "isDefaultMeasureShown": g.is_default_measure_shown,
                "isNewDocumentTabCreatesDefaultDesign": g.is_new_document_tab_creates_default_design,
                "isSpacebarRepeatsLastCommandEnabled": g.is_spacebar_repeats_last_command_enabled,
            },
            "graphics": {
                "graphicsPreset": self.graphics.preset as i32,
                "selectionDisplayStyle": c.selection_display_style,
                "degradedSelectionDisplayStyle": c.degraded_selection_display_style,
                "transparencyEffects": c.transparency_effects,
                "minimumFramesPerSecond": c.minimum_frames_per_second,
                "isDynamic": c.is_dynamic,
                "hiddenEdgeDimming": c.hidden_edge_dimming,
                "isWoodBumpEnabled": c.is_wood_bump_enabled,
                "isAnimateViewTransitions": c.is_animate_view_transitions,
                "isHighResolutionCanvasGraphicsEnabled": c.is_high_resolution_canvas_graphics_enabled,
                "isSurfaceNormalDisplayDisabled": c.is_surface_normal_display_disabled,
                "effects": [
                    c.effects.environment_dome, c.effects.ground_plane, c.effects.ground_shadow,
                    c.effects.ground_reflection, c.effects.object_shadow,
                    c.effects.ambient_occlusion, c.effects.anti_aliasing,
                ],
            },
            "units": {
                "generalPrecision": u.general_precision,
                "angularPrecision": u.angular_precision,
                "scientificNotationPrecision": u.scientific_notation_precision,
                "minimumPrecisionWhenHidingZeros": u.minimum_precision_when_hiding_zeros,
                "footAndInchDisplayFormat": u.foot_and_inch_display_format,
                "degreeDisplayFormat": u.degree_display_format,
                "materialDisplayUnit": u.material_display_unit,
                "isPeriodDecimalPoint": u.is_period_decimal_point,
                "areAbbreviationsForUnitDisplayed": u.are_abbreviations_for_unit_displayed,
                "areSymbolsForUnitDisplayed": u.are_symbols_for_unit_displayed,
                "isScientificNotationUsed": u.is_scientific_notation_used,
                "useScientficNotationAbove": u.use_scientific_notation_above,
                "useScientficNotationBelow": u.use_scientific_notation_below,
                "areTrailingZerosHidden": u.are_trailing_zeros_hidden,
            },
            "api": {
                "defaultScriptLanguage": self.api.default_script_language,
                "defaultAddInLanguage": self.api.default_add_in_language,
                "defaultPathForScriptsAndAddIns": self.api.default_path.as_ref().map(|p| p.to_string_lossy().into_owned()),
                "debuggingPort": self.api.debugging_port,
                "isDeveloperToolsEnabled": self.api.is_developer_tools_enabled,
            },
            "compatibility": {
                "recoverSaveScanFrequency": self.compatibility.recover_save_scan_frequency,
                "isHighDPIScaling": self.compatibility.is_high_dpi_scaling,
                "isEventPerformanceLogged": self.compatibility.is_event_performance_logged,
                "isCacheGraphicsOnDocumentSave": self.compatibility.is_cache_graphics_on_document_save,
                "isUseLatestSpaceMouseDriver": self.compatibility.is_use_latest_space_mouse_driver,
                "qtRenderingInterface": self.compatibility.qt_rendering_interface,
                "chromiumGraphicsBackend": self.compatibility.chromium_graphics_backend,
                "isAcceleratedDataTransfer": self.compatibility.is_accelerated_data_transfer,
                "isCompatibleLegacyDataTransfer": self.compatibility.is_compatible_legacy_data_transfer,
                "isOverrideChromiumGPUWorkarounds": self.compatibility.is_override_gpu_workarounds,
                "isLogHTTPRequestAndResponseBodies": self.compatibility.log_http_bodies,
                "isWindowParentingForPalettesEnforced": self.compatibility.is_window_parenting_for_palettes_enforced,
            },
            "grid": { "isLayoutGridLockEnabled": self.is_layout_grid_lock_enabled },
            "gridSettings": self.grid.to_json(),
            "pmi": self.pmi.to_json(),
            "pages": Value::Object(self.pages.clone().into_iter().collect()),
            "defaultUnits": default_units_json(&self.default_units),
            "network": { "networkProxySetting": self.network.proxy_setting },
        });
        if !self.features.is_empty()
            && let Some(m) = out.as_object_mut()
        {
            m.insert("features".into(), json!(self.features));
        }
        if let (Some(d), Some(m)) = (&self.drawing_graphics, out.as_object_mut()) {
            m.insert("drawingGraphics".into(), d.to_json());
        }
        out
    }

    /// Options read from JSON: every member present and valid replaces its default; a
    /// missing or invalid member keeps the default.
    #[must_use]
    pub fn from_json(value: &Value) -> Self {
        let mut p = Self::default();
        let empty = Map::new();
        let section = |name: &str| value.get(name).and_then(Value::as_object).unwrap_or(&empty);
        let g = section("general");
        macro_rules! set_i {
            ($m:expr, $key:literal, $setter:expr) => {
                if let Some(v) = get_i32($m, $key) {
                    let _ = $setter(v);
                }
            };
        }
        macro_rules! set_b {
            ($m:expr, $key:literal, $field:expr) => {
                if let Some(v) = get_bool($m, $key) {
                    $field = v;
                }
            };
        }
        let gp = &mut p.general;
        set_i!(g, "userLanguage", |v| gp.set_user_language(v));
        set_i!(g, "defaultModelingOrientation", |v| gp
            .set_default_modeling_orientation(v));
        set_i!(g, "defaultOrbit", |v| gp.set_default_orbit(v));
        set_i!(g, "panZoomOrbitShortcuts", |v| gp
            .set_pan_zoom_orbit_shortcuts(v));
        set_i!(g, "userInterfaceTheme", |v| gp.set_user_interface_theme(v));
        set_i!(g, "startupExperience", |v| gp.set_startup_experience(v));
        set_i!(g, "areasOfInterest", |v| gp.set_areas_of_interest(v));
        set_i!(g, "defaultDesignType", |v| gp.set_default_design_type(v));
        set_i!(g, "selectionBarHideBehavior", |v| gp
            .set_selection_bar_hide_behavior(v));
        set_i!(g, "viewCubeSize", |v| gp.set_view_cube_size(v));
        set_i!(g, "automateVersioningTimeInterval", |v| gp
            .set_automate_versioning_time_interval(v));
        if let Some(v) = g
            .get("automaticRecoveryBackupInterval")
            .and_then(Value::as_f64)
            && (5.0..=120.0).contains(&v)
        {
            gp.recovery_interval = v;
        }
        if let Some(v) = g.get("offlineCachePeriod").and_then(Value::as_f64) {
            let _ = gp.set_offline_cache_period(v);
        }
        set_b!(
            g,
            "isCreateNewShortcutsWhenUpdatingFusionEnabled",
            gp.create_new_shortcuts_when_updating
        );
        set_b!(g, "areHubNotificationsShown", gp.are_notifications_shown);
        set_b!(
            g,
            "isWindowsTouchpadUsedForGestures",
            gp.is_touchpad_used_for_gestures
        );
        set_b!(
            g,
            "isAutomaticSaveOnCloseEnabled",
            gp.is_automatic_save_on_close_enabled
        );
        set_b!(
            g,
            "isAutomaticVersioningEnabled",
            gp.is_automatic_versioning_enabled
        );
        set_b!(
            g,
            "isShowRecoverDocumentsOnStartup",
            gp.is_show_recover_documents_on_startup
        );
        set_b!(g, "isHangDetectionEnabled", gp.is_hang_detection_enabled);
        set_b!(g, "areTooltipsShown", gp.are_tooltips_shown);
        set_b!(g, "isCommandPromptShown", gp.is_command_prompt_shown);
        set_b!(g, "areTipsAndTricksShown", gp.are_tips_and_tricks_shown);
        set_b!(
            g,
            "areInCommandErrorsAndWarningsShown",
            gp.are_in_command_errors_and_warnings_shown
        );
        set_b!(
            g,
            "isGestureBasedViewNavigationUsed",
            gp.is_gesture_based_view_navigation_used
        );
        set_b!(g, "isZoomDirectionReversed", gp.is_zoom_direction_reversed);
        set_b!(g, "isCameraPivotEnabled", gp.is_camera_pivot_enabled);
        set_b!(g, "isDefaultMeasureShown", gp.is_default_measure_shown);
        set_b!(
            g,
            "isNewDocumentTabCreatesDefaultDesign",
            gp.is_new_document_tab_creates_default_design
        );
        set_b!(
            g,
            "isSpacebarRepeatsLastCommandEnabled",
            gp.is_spacebar_repeats_last_command_enabled
        );

        let gr = section("graphics");
        let c = &mut p.graphics.custom;
        let style = |key: &str| {
            gr.get(key)
                .and_then(Value::as_i64)
                .and_then(|v| i32::try_from(v).ok())
                .filter(|v| (0..=1).contains(v))
        };
        if gr.contains_key("selectionDisplayStyle") {
            c.selection_display_style = style("selectionDisplayStyle");
        }
        if gr.contains_key("degradedSelectionDisplayStyle") {
            c.degraded_selection_display_style = style("degradedSelectionDisplayStyle");
        }
        if let Some(v) = get_i32(gr, "transparencyEffects").filter(|v| (0..=1).contains(v)) {
            c.transparency_effects = v;
        }
        if let Some(v) = gr.get("minimumFramesPerSecond").and_then(Value::as_f64) {
            c.minimum_frames_per_second = v;
        }
        set_b!(gr, "isDynamic", c.is_dynamic);
        if let Some(v) = get_i32(gr, "hiddenEdgeDimming").filter(|v| (0..=100).contains(v)) {
            c.hidden_edge_dimming = v;
        }
        set_b!(gr, "isWoodBumpEnabled", c.is_wood_bump_enabled);
        set_b!(
            gr,
            "isAnimateViewTransitions",
            c.is_animate_view_transitions
        );
        set_b!(
            gr,
            "isHighResolutionCanvasGraphicsEnabled",
            c.is_high_resolution_canvas_graphics_enabled
        );
        if let Some(v) = get_i32(gr, "isSurfaceNormalDisplayDisabled") {
            c.is_surface_normal_display_disabled = v;
        }
        if let Some(e) = gr.get("effects").and_then(Value::as_array)
            && e.len() == 7
            && let Some(b) = e.iter().map(Value::as_bool).collect::<Option<Vec<_>>>()
        {
            c.effects = CanvasEffects {
                environment_dome: b[0],
                ground_plane: b[1],
                ground_shadow: b[2],
                ground_reflection: b[3],
                object_shadow: b[4],
                ambient_occlusion: b[5],
                anti_aliasing: b[6],
            };
        }
        if let Some(v) = get_i32(gr, "graphicsPreset") {
            let _ = p.graphics.set_graphics_preset(v);
        }

        let u = section("units");
        let up = &mut p.units;
        set_i!(u, "generalPrecision", |v| up.set_general_precision(v));
        set_i!(u, "angularPrecision", |v| up.set_angular_precision(v));
        set_i!(u, "scientificNotationPrecision", |v| up
            .set_scientific_notation_precision(v));
        set_i!(u, "minimumPrecisionWhenHidingZeros", |v| up
            .set_minimum_precision_when_hiding_zeros(v));
        set_i!(u, "footAndInchDisplayFormat", |v| up
            .set_foot_and_inch_display_format(v));
        set_i!(u, "degreeDisplayFormat", |v| up
            .set_degree_display_format(v));
        set_i!(u, "materialDisplayUnit", |v| up
            .set_material_display_unit(v));
        set_b!(u, "isPeriodDecimalPoint", up.is_period_decimal_point);
        set_b!(
            u,
            "areAbbreviationsForUnitDisplayed",
            up.are_abbreviations_for_unit_displayed
        );
        set_b!(
            u,
            "areSymbolsForUnitDisplayed",
            up.are_symbols_for_unit_displayed
        );
        set_b!(
            u,
            "isScientificNotationUsed",
            up.is_scientific_notation_used
        );
        if let Some(v) = get_i32(u, "useScientficNotationAbove") {
            up.use_scientific_notation_above = v;
        }
        if let Some(v) = get_i32(u, "useScientficNotationBelow") {
            up.use_scientific_notation_below = v;
        }
        set_b!(u, "areTrailingZerosHidden", up.are_trailing_zeros_hidden);

        let a = section("api");
        let ap = &mut p.api;
        set_i!(a, "defaultScriptLanguage", |v| ap
            .set_default_script_language(v));
        set_i!(a, "defaultAddInLanguage", |v| ap
            .set_default_add_in_language(v));
        set_i!(a, "debuggingPort", |v| ap.set_debugging_port(v));
        if let Some(path) = a
            .get("defaultPathForScriptsAndAddIns")
            .and_then(Value::as_str)
        {
            ap.default_path = Some(PathBuf::from(path));
        }
        set_b!(a, "isDeveloperToolsEnabled", ap.is_developer_tools_enabled);

        let c = section("compatibility");
        let cp = &mut p.compatibility;
        if let Some(v) = c.get("recoverSaveScanFrequency").and_then(Value::as_u64)
            && let Ok(v) = u32::try_from(v)
            && v != 0
        {
            cp.recover_save_scan_frequency = v;
        }
        set_b!(c, "isHighDPIScaling", cp.is_high_dpi_scaling);
        set_b!(
            c,
            "isEventPerformanceLogged",
            cp.is_event_performance_logged
        );
        set_b!(
            c,
            "isCacheGraphicsOnDocumentSave",
            cp.is_cache_graphics_on_document_save
        );
        set_b!(
            c,
            "isUseLatestSpaceMouseDriver",
            cp.is_use_latest_space_mouse_driver
        );
        set_i!(c, "qtRenderingInterface", |v| cp
            .set_qt_rendering_interface(v));
        set_i!(c, "chromiumGraphicsBackend", |v| cp
            .set_chromium_graphics_backend(v));
        set_b!(
            c,
            "isAcceleratedDataTransfer",
            cp.is_accelerated_data_transfer
        );
        set_b!(
            c,
            "isCompatibleLegacyDataTransfer",
            cp.is_compatible_legacy_data_transfer
        );
        set_b!(
            c,
            "isOverrideChromiumGPUWorkarounds",
            cp.is_override_gpu_workarounds
        );
        set_b!(c, "isLogHTTPRequestAndResponseBodies", cp.log_http_bodies);
        set_b!(
            c,
            "isWindowParentingForPalettesEnforced",
            cp.is_window_parenting_for_palettes_enforced
        );
        let np = &mut p.network;
        set_i!(section("network"), "networkProxySetting", |v| np
            .set_network_proxy_setting(v));
        set_b!(
            section("grid"),
            "isLayoutGridLockEnabled",
            p.is_layout_grid_lock_enabled
        );
        p.grid.read_json(section("gridSettings"));
        p.pmi.read_json(section("pmi"));
        if let Some(m) = value.get("features").and_then(Value::as_object) {
            p.features = m
                .iter()
                .filter_map(|(k, v)| v.as_bool().map(|b| (k.clone(), b)))
                .collect();
        }
        if let Some(m) = value.get("drawingGraphics").and_then(Value::as_object) {
            p.drawing_graphics = Some(DrawingGraphicsProfile::read_json(m));
        }
        p.pages = section("pages").clone().into_iter().collect();
        if value.get("defaultUnits").is_some() {
            p.default_units = read_default_units(section("defaultUnits"));
        }
        p
    }

    /// Reads the options file; a missing or unreadable file gives the defaults.
    #[must_use]
    pub fn load(path: &Path) -> Self {
        std::fs::read_to_string(path)
            .ok()
            .and_then(|s| serde_json::from_str::<Value>(&s).ok())
            .map_or_else(Self::default, |v| Self::from_json(&v))
    }

    /// Writes the options file (creating its folder).
    ///
    /// # Errors
    /// The I/O error when the folder or file cannot be written.
    pub fn store(&self, path: &Path) -> std::io::Result<()> {
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let text = serde_json::to_string_pretty(&self.to_json()).map_err(std::io::Error::other)?;
        let tmp = path.with_extension("json.tmp");
        std::fs::write(&tmp, text)?;
        std::fs::rename(&tmp, path)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::last_error;

    #[test]
    fn auto_save_ranges_and_defaults() {
        let mut g = GeneralPreferences::default();
        assert_eq!(g.automate_versioning_time_interval(), 60);
        assert_eq!(g.automatic_recovery_backup_interval(), 5);
        assert!(!g.is_automatic_versioning_enabled);
        assert!(!g.is_automatic_save_on_close_enabled);
        assert!(!g.is_hang_detection_enabled);
        assert!(g.is_show_recover_documents_on_startup);
        for bad_v in [14, 121, 0, -5] {
            assert!(g.set_automate_versioning_time_interval(bad_v).is_err());
            assert_eq!(last_error().0, 3);
        }
        assert_eq!(g.automate_versioning_time_interval(), 60);
        assert!(g.set_automate_versioning_time_interval(17).unwrap());
        assert_eq!(g.automate_versioning_time_interval(), 17);
        assert!(g.set_automatic_recovery_backup_interval(4).is_err());
        assert!(g.set_automatic_recovery_backup_interval(121).is_err());
        assert!(g.set_automatic_recovery_backup_interval(120).unwrap());
        assert_eq!(g.automatic_recovery_backup_interval(), 120);
        assert!(g.set_pan_zoom_orbit_shortcuts(6).is_err());
        assert!(g.set_pan_zoom_orbit_shortcuts(5).unwrap());
        assert!(g.set_view_cube_size(5).is_err());
        assert!(g.set_selection_bar_hide_behavior(2).is_err());
        assert!(g.set_areas_of_interest(2 | 16).unwrap());
        assert!(g.set_areas_of_interest(1).is_err());
        assert_eq!(g.active_user_interface_theme(true), 2);
        assert_eq!(g.active_user_interface_theme(false), 1);
    }

    #[test]
    fn precision_range() {
        let mut u = UnitAndValuePreferences::default();
        for ok in [0, 1, 8, 9] {
            assert!(u.set_general_precision(ok).unwrap());
            assert!(u.set_angular_precision(ok).unwrap());
            assert!(u.set_scientific_notation_precision(ok).unwrap());
            assert!(u.set_minimum_precision_when_hiding_zeros(ok).unwrap());
        }
        for b in [-1, 10, 15, 16, 99] {
            assert!(u.set_general_precision(b).is_err());
            assert!(u.set_angular_precision(b).is_err());
            assert!(u.set_scientific_notation_precision(b).is_err());
            assert!(u.set_minimum_precision_when_hiding_zeros(b).is_err());
            assert_eq!(last_error().0, 3);
        }
        assert_eq!(u.general_precision(), 9);
    }

    #[test]
    fn graphics_presets_keep_the_custom_profile() {
        let mut g = GraphicsPreferences::default();
        assert_eq!(g.graphics_preset(), GraphicsPreset::Custom);
        assert_eq!(g.selection_display_style().unwrap(), 0);
        assert!(g.degraded_selection_display_style().is_err());
        assert!(g.set_hidden_edge_dimming(101).is_err());
        assert!(g.set_hidden_edge_dimming(20).unwrap());
        assert!(g.set_graphics_preset(0).unwrap());
        assert_eq!(g.settings(), GraphicsSettings::PERFORMANCE);
        assert!(g.selection_display_style().is_err());
        assert!(g.set_hidden_edge_dimming(30).is_err());
        assert_eq!(last_error().0, 3);
        assert!(g.set_graphics_preset(1).unwrap());
        let q = g.settings();
        assert!(q.effects.object_shadow && q.effects.anti_aliasing && !q.effects.environment_dome);
        assert_eq!(q.minimum_frames_per_second, 0.0);
        assert!(g.set_graphics_preset(3).is_err());
        assert!(g.set_graphics_preset(2).unwrap());
        assert_eq!(g.settings().hidden_edge_dimming, 20);
        assert_eq!(g.settings().minimum_frames_per_second, 35.0);
        assert!(!g.settings().effects.object_shadow);
        assert!(g.set_graphics_preset(1).unwrap());
        let mut e = g.settings().effects;
        e.ground_reflection = true;
        g.choose_effects(e);
        assert_eq!(g.graphics_preset(), GraphicsPreset::Custom);
        assert!(g.settings().effects.ground_reflection && g.settings().effects.object_shadow);
    }

    #[test]
    fn api_and_compatibility_rules() {
        let mut a = ApiPreferences::default();
        assert_eq!(a.default_script_language(), 0);
        assert_eq!(a.default_add_in_language(), 0);
        assert_eq!(a.debugging_port(), 9000);
        if let Some(d) = data_dir() {
            assert_eq!(
                a.default_path_for_scripts_and_add_ins().unwrap(),
                d.join("API")
            );
        }
        a.default_path = None;
        assert!(a.default_path_for_scripts_and_add_ins().is_err());
        assert!(
            a.set_default_path_for_scripts_and_add_ins(Path::new("no/such/dir"))
                .is_err()
        );
        let dir = std::env::temp_dir();
        assert!(a.set_default_path_for_scripts_and_add_ins(&dir).unwrap());
        assert_eq!(a.default_path_for_scripts_and_add_ins().unwrap(), dir);
        assert!(a.set_default_script_language(4).is_err());
        assert!(a.set_default_script_language(0).unwrap());
        assert!(a.set_debugging_port(-1).is_err());
        assert!(a.set_debugging_port(70000).unwrap());
        assert!(a.set_debugging_port(0).unwrap());
        let mut c = CompatibilityPreferences::default();
        assert_eq!(c.recover_save_scan_frequency(), 15);
        assert!(c.set_recover_save_scan_frequency(0).is_err());
        assert!(c.set_recover_save_scan_frequency(1001).unwrap());
        assert_eq!(c.recover_save_scan_frequency(), 1001);
        assert!(c.set_recover_save_scan_frequency(1 << 32).unwrap());
        assert_eq!(c.recover_save_scan_frequency(), 0);
        assert_eq!(c.scan_period(), std::time::Duration::from_secs(1));
        assert!(c.set_recover_save_scan_frequency((1 << 32) - 1).unwrap());
        assert_eq!(c.recover_save_scan_frequency(), u64::MAX);
        assert_eq!(c.qt_rendering_interface(), 2);
        assert!(c.set_qt_rendering_interface(3).is_err());
        assert!(c.set_qt_rendering_interface(4).unwrap());
        assert_eq!(c.chromium_graphics_backend(), 2);
        for v in [-1, 3, 4, 9] {
            assert!(c.set_chromium_graphics_backend(v).is_err());
        }
        assert!(c.set_chromium_graphics_backend(8).unwrap());
        assert!(!c.is_log_http_request_and_response_bodies());
        assert!(c.is_accelerated_data_transfer && c.is_compatible_legacy_data_transfer);
        let mut n = NetworkPreferences::default();
        assert_eq!(
            (n.network_proxy_setting(), n.proxy_host(), n.proxy_port()),
            (0, "", -1)
        );
        assert!(n.set_proxy_host("proxy").is_err());
        assert!(n.set_proxy_port(8080).is_err());
        assert!(n.set_network_proxy_setting(4).is_err());
        let u = ProductUsageData;
        assert!(!u.is_enabled());
        assert!(!u.set_google_analytics_tracking_enabled(true));
        assert!(u.set_learning_panel_context_enabled(true).is_err());
        assert!(u.set_learning_panel_context_enabled(false).unwrap());
    }

    #[test]
    fn reference_profile_defaults() {
        let p = Preferences::default();
        let g = &p.general;
        assert_eq!(g.user_interface_theme(), 4);
        assert_eq!(g.default_modeling_orientation(), Z_UP_ORIENTATION);
        assert_eq!(g.startup_experience(), 0);
        assert_eq!(g.default_design_type(), 2);
        assert_eq!(g.areas_of_interest(), 0);
        assert!(!g.are_tips_and_tricks_shown && g.is_gesture_based_view_navigation_used);
        assert!(!g.is_new_document_tab_creates_default_design);
        assert_eq!(g.offline_cache_period(), 15.0);
        assert_eq!(g.graphics_driver(), 2);
        assert!(g.is_skip_creation_when_live_update());
        let mut g2 = g.clone();
        assert!(g2.set_is_create_new_shortcuts_when_updating_enabled(true));
        assert!(!g2.is_skip_creation_when_live_update());
        assert!(g2.set_offline_cache_period(6.0).is_err());
        assert!(g2.set_offline_cache_period(361.0).is_err());
        assert!(g2.set_graphics_driver(1).is_err());
        assert!(g2.set_graphics_driver(2).unwrap());
        assert!(g2.set_areas_of_interest(0).is_err());
        assert!(g2.set_user_interface_theme(3).unwrap());
        assert_eq!(g2.active_user_interface_theme(false), 3);
        let u = &p.units;
        assert_eq!(
            (
                u.general_precision(),
                u.angular_precision(),
                u.scientific_notation_precision()
            ),
            (3, 1, 3)
        );
        assert_eq!(u.minimum_precision_when_hiding_zeros(), 2);
        assert!(
            u.is_scientific_notation_used
                && u.are_trailing_zeros_hidden
                && !u.are_symbols_for_unit_displayed
        );
        assert_eq!(
            (
                u.use_scientific_notation_above,
                u.use_scientific_notation_below
            ),
            (5, 4)
        );
        assert!(p.is_layout_grid_lock_enabled);
        assert_eq!(language_of("de_DE.UTF-8"), 5);
        assert_eq!(language_of("pt_BR"), 11);
        assert_eq!(language_of("pt_PT"), 3);
        assert_eq!(language_of("zh_TW"), 1);
        assert_eq!(language_of("C"), 3);
    }

    #[test]
    fn options_file_round_trip() {
        let mut p = Preferences::default();
        p.general.set_automate_versioning_time_interval(45).unwrap();
        p.general.is_zoom_direction_reversed = true;
        p.units.set_general_precision(5).unwrap();
        p.graphics.set_hidden_edge_dimming(70).unwrap();
        p.graphics.set_graphics_preset(1).unwrap();
        p.compatibility.set_recover_save_scan_frequency(30).unwrap();
        p.is_layout_grid_lock_enabled = true;
        p.features.insert(UNIFIED_2D_EXPORT.into(), true);
        let path = std::env::temp_dir()
            .join(format!("cw-app-prefs-{}", std::process::id()))
            .join(OPTIONS_FILE);
        p.store(&path).unwrap();
        let mut back = Preferences::load(&path);
        back.design = p.design;
        assert_eq!(back, p);
        // Bad members keep their defaults.
        let odd =
            Preferences::from_json(&json!({"general": {"automateVersioningTimeInterval": 500}}));
        assert_eq!(odd.general.automate_versioning_time_interval(), 60);
        // Feature switches: on when stored on, off when missing or not a boolean.
        assert!(back.feature(UNIFIED_2D_EXPORT));
        let features = Preferences::from_json(&json!({"features": {
            "design-sm-unified-export": "yes", "other": false}}));
        assert!(!features.feature(UNIFIED_2D_EXPORT));
        assert!(!features.feature("other"));
        assert!(!Preferences::default().feature(UNIFIED_2D_EXPORT));
        assert_eq!(
            Preferences::load(Path::new("no-such-options.json")),
            Preferences::default()
        );
    }
}
