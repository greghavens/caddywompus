//! The look of the window: theme colours, region sizes, fonts, canvas environments and
//! highlight colours (core-app-ui.md Appendix A; graphics-display-and-ui-framework.md
//! §13–§18). Sizes are logical pixels at 100% scale; the default density is the compact one.

use eframe::egui::Color32;

/// An RGBA colour from 8-bit channels and an alpha in 0..=1.
#[must_use]
pub fn rgba(r: u8, g: u8, b: u8, a: f32) -> Color32 {
    let alpha = (a.clamp(0.0, 1.0) * 255.0).round();
    // The clamp keeps the value in 0..=255.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    Color32::from_rgba_unmultiplied(r, g, b, alpha as u8)
}

/// A colour from `0xRRGGBB`.
#[must_use]
pub const fn hex(v: u32) -> Color32 {
    let [_, r, g, b] = v.to_be_bytes();
    Color32::from_rgb(r, g, b)
}

/// `top` drawn with alpha over the opaque `base`.
#[must_use]
pub fn over(base: Color32, top: Color32) -> Color32 {
    let a = f32::from(top.a()) / 255.0;
    let mix = |b: u8, t: u8| -> u8 {
        let v = f32::from(b).mul_add(1.0 - a, f32::from(t) * a).round();
        // The mix of two channel values stays in 0..=255.
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let out = v as u8;
        out
    };
    let top = top.to_srgba_unmultiplied();
    Color32::from_rgb(
        mix(base.r(), top[0]),
        mix(base.g(), top[1]),
        mix(base.b(), top[2]),
    )
}

/// The user-interface theme in use (the preference values 1 and 2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Theme {
    /// Light Gray.
    LightGray,
    /// Dark Blue.
    DarkBlue,
}

impl Theme {
    /// The theme for a `userInterfaceTheme` value after Match Device Theme is resolved
    /// (1 light gray, anything else dark blue).
    #[must_use]
    pub const fn from_preference(active: i32) -> Self {
        if active == 1 {
            Self::LightGray
        } else {
            Self::DarkBlue
        }
    }

    /// Whether the theme is dark.
    #[must_use]
    pub const fn is_dark(self) -> bool {
        matches!(self, Self::DarkBlue)
    }
}

/// The colours of a theme.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Palette {
    /// Surface 100: menus, lists, the context list.
    pub surface_100: Color32,
    /// Surface 200: the toolbar, the active document tab, palettes, the timeline, the
    /// navigation bar.
    pub surface_200: Color32,
    /// Surface 250.
    pub surface_250: Color32,
    /// Surface 300: the application bar and inactive document tabs.
    pub surface_300: Color32,
    /// Text.
    pub text: Color32,
    /// Icons.
    pub icon: Color32,
    /// The accent.
    pub accent: Color32,
    /// The light divider.
    pub divider_light: Color32,
    /// The strong divider (panel separators).
    pub divider_strong: Color32,
    /// The heavy divider (timeline lines).
    pub divider_heavy: Color32,
    /// Hover fill of rows and items.
    pub hover: Color32,
    /// Fill of a selected browser row.
    pub selected: Color32,
    /// Fill of a selected browser row under the pointer.
    pub selected_hover: Color32,
    /// Border of a selected browser row.
    pub selected_border: Color32,
    /// Fill of a hovered browser row.
    pub browser_hover: Color32,
    /// The workspace switcher outline.
    pub switcher_outline: Color32,
    /// The workspace switcher outline under the pointer.
    pub switcher_outline_hover: Color32,
    /// Tooltip background.
    pub tooltip: Color32,
    /// Tooltip text.
    pub tooltip_text: Color32,
    /// Disabled controls.
    pub disabled: Color32,
    /// The timeline history marker.
    pub marker: Color32,
}

/// Opacity of disabled controls.
pub const DISABLED_OPACITY: f32 = 0.4;

impl Palette {
    /// The colours of `theme`.
    #[must_use]
    pub fn of(theme: Theme) -> Self {
        match theme {
            Theme::LightGray => Self {
                surface_100: hex(0xFF_FFFF),
                surface_200: hex(0xF5_F5F5),
                surface_250: hex(0xEE_EEEE),
                surface_300: hex(0xD9_D9D9),
                text: hex(0x3C_3C3C),
                icon: hex(0x80_8080),
                accent: hex(0x06_96D7),
                divider_light: rgba(60, 60, 60, 0.1),
                divider_strong: rgba(60, 60, 60, 0.2),
                divider_heavy: rgba(60, 60, 60, 0.25),
                hover: rgba(128, 128, 128, 0.1),
                selected: rgba(205, 234, 247, 0.6),
                selected_hover: rgba(155, 213, 239, 0.7),
                selected_border: rgba(6, 150, 215, 0.5),
                browser_hover: rgba(128, 128, 128, 0.1),
                switcher_outline: rgba(128, 128, 128, 0.5),
                switcher_outline_hover: rgba(128, 128, 128, 0.8),
                tooltip: hex(0x53_5353),
                tooltip_text: hex(0xF5_F5F5),
                disabled: rgba(60, 60, 60, DISABLED_OPACITY),
                marker: hex(0x3C_3C3C),
            },
            Theme::DarkBlue => Self {
                surface_100: hex(0x45_4F61),
                surface_200: hex(0x3B_4453),
                surface_250: hex(0x2E_3440),
                surface_300: hex(0x22_2933),
                text: hex(0xF5_F5F5),
                icon: hex(0xA2_A6B0),
                accent: hex(0x38_ABDF),
                divider_light: rgba(188, 211, 238, 0.1),
                divider_strong: rgba(188, 211, 238, 0.2),
                divider_heavy: rgba(188, 211, 238, 0.25),
                hover: rgba(128, 128, 128, 0.1),
                selected: rgba(56, 171, 223, 0.15),
                selected_hover: rgba(56, 171, 223, 0.3),
                selected_border: rgba(56, 171, 223, 0.5),
                browser_hover: rgba(34, 41, 51, 0.3),
                switcher_outline: rgba(188, 211, 238, 0.5),
                switcher_outline_hover: rgba(188, 211, 238, 0.8),
                tooltip: hex(0xF5_F5F5),
                tooltip_text: hex(0x53_5353),
                disabled: hex(0x59_616E),
                marker: hex(0xD0_D2D7),
            },
        }
    }

    /// The border of palettes (browser, comments): Surface 200 with the light divider.
    #[must_use]
    pub fn palette_border(&self) -> Color32 {
        over(self.surface_200, self.divider_light)
    }

    /// The vertical separator between toolbar panels.
    #[must_use]
    pub fn panel_separator(&self) -> Color32 {
        over(self.surface_200, self.divider_strong)
    }

    /// Hover fill of an inactive document tab: Surface 300 with half-white over it.
    #[must_use]
    pub fn tab_hover(&self) -> Color32 {
        over(self.surface_300, rgba(255, 255, 255, 0.5))
    }
}

/// Region sizes.
pub mod size {
    /// Application bar height.
    pub const APP_BAR: f32 = 32.0;
    /// Left margin of the quick-access toolbar.
    pub const QAT_LEFT: f32 = 8.0;
    /// Quick-access toolbar cell.
    pub const QAT_CELL: f32 = 32.0;
    /// Quick-access toolbar icon.
    pub const QAT_ICON: f32 = 16.0;
    /// Width a drop-down arrow adds to a quick-access button.
    pub const QAT_ARROW: f32 = 10.0;
    /// Pitch of the right-hand quick-access items.
    pub const QAT_RIGHT_PITCH: f32 = 28.0;
    /// Top of document tabs within the application bar.
    pub const DOC_TAB_TOP: f32 = 4.0;
    /// Document tab height.
    pub const DOC_TAB_HEIGHT: f32 = 28.0;
    /// Smallest document tab width.
    pub const DOC_TAB_MIN_WIDTH: f32 = 174.0;
    /// Room reserved for the new-tab button.
    pub const NEW_TAB_ROOM: f32 = 28.0;
    /// New-tab button width.
    pub const NEW_TAB_WIDTH: f32 = 24.0;
    /// Room for the tab overflow button.
    pub const TAB_OVERFLOW: f32 = 26.0;
    /// Command toolbar height.
    pub const TOOLBAR: f32 = 85.0;
    /// Workspace switcher width.
    pub const SWITCHER_WIDTH: f32 = 111.0;
    /// Workspace switcher height.
    pub const SWITCHER_HEIGHT: f32 = 63.0;
    /// Gap between the switcher and the first tab caption.
    pub const SWITCHER_GAP: f32 = 16.0;
    /// Top of the tab caption text in the toolbar.
    pub const TAB_TEXT_TOP: f32 = 7.0;
    /// Selected-tab underline thickness.
    pub const TAB_UNDERLINE: f32 = 2.0;
    /// Gap between a tab caption and its underline.
    pub const TAB_UNDERLINE_GAP: f32 = 3.0;
    /// Spacing between tab captions.
    pub const TAB_SPACING: f32 = 24.0;
    /// Toolbar command icon.
    pub const TOOL_ICON: f32 = 32.0;
    /// Pitch of promoted buttons in a panel.
    pub const TOOL_PITCH: f32 = 41.0;
    /// Top of the panel separators.
    pub const PANEL_SEPARATOR_TOP: f32 = 26.0;
    /// Height of the panel separators.
    pub const PANEL_SEPARATOR_HEIGHT: f32 = 51.0;
    /// Smallest panel width.
    pub const PANEL_MIN_WIDTH: f32 = 60.0;
    /// Gap between a panel caption and the toolbar bottom.
    pub const PANEL_CAPTION_BOTTOM: f32 = 7.0;
    /// Inner padding of the canvas.
    pub const CANVAS_PADDING: f32 = 4.0;
    /// Browser width.
    pub const BROWSER_WIDTH: f32 = 300.0;
    /// Browser default height.
    pub const BROWSER_HEIGHT: f32 = 450.0;
    /// Browser smallest width.
    pub const BROWSER_MIN_WIDTH: f32 = 150.0;
    /// Palette title bar height (border included).
    pub const PALETTE_TITLE: f32 = 25.0;
    /// Browser row height.
    pub const ROW: f32 = 24.0;
    /// Browser indent per level.
    pub const INDENT: f32 = 18.0;
    /// Browser expand caret.
    pub const CARET: f32 = 10.0;
    /// Browser icons (eye and node).
    pub const ROW_ICON: f32 = 16.0;
    /// Comments bar height.
    pub const COMMENTS: f32 = 25.0;
    /// Navigation bar height.
    pub const NAV_BAR: f32 = 24.0;
    /// Navigation bar distance from the canvas bottom.
    pub const NAV_BAR_BOTTOM: f32 = 6.0;
    /// Navigation bar icon pitch.
    pub const NAV_PITCH: f32 = 26.0;
    /// Message tray size.
    pub const MESSAGE_TRAY: f32 = 24.0;
    /// Gap between the canvas and the timeline.
    pub const TIMELINE_GAP: f32 = 4.0;
    /// Timeline height.
    pub const TIMELINE: f32 = 50.0;
    /// Left padding of the timeline controls.
    pub const TIMELINE_LEFT: f32 = 11.0;
    /// Pitch of the timeline controls.
    pub const TIMELINE_PITCH: f32 = 25.0;
    /// Gap between the controls and the first item.
    pub const TIMELINE_ITEMS_GAP: f32 = 20.0;
    /// Timeline item size.
    pub const TIMELINE_ITEM: f32 = 24.0;
    /// History marker height.
    pub const MARKER_HEIGHT: f32 = 32.0;
    /// History marker width.
    pub const MARKER_WIDTH: f32 = 2.0;
    /// Distance of the timeline settings gear from the right edge.
    pub const TIMELINE_GEAR_RIGHT: f32 = 12.0;
}

/// Font sizes (compact density).
pub mod font {
    /// Body text, labels and menus.
    pub const BODY: f32 = 12.0;
    /// Toolbar tab captions.
    pub const TAB: f32 = 12.0;
    /// Panel captions and palette title bars.
    pub const CAPTION: f32 = 11.0;
    /// The browser tree.
    pub const TREE: f32 = 12.0;
    /// Buttons.
    pub const BUTTON: f32 = 12.0;
    /// The timeline.
    pub const TIMELINE: f32 = 11.0;
    /// Message box title.
    pub const MESSAGE_TITLE: f32 = 16.0;
    /// Headings.
    pub const H1: f32 = 24.0;
    /// Headings.
    pub const H2: f32 = 20.0;
    /// Headings.
    pub const H3: f32 = 16.0;
}

/// A canvas display environment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Environment {
    /// The id used by the Environment menu.
    pub id: &'static str,
    /// The canvas background.
    pub background: Color32,
    /// Grid line colour (opacity included).
    pub grid: Color32,
    /// Work plane fill (opacity included).
    pub work_plane: Color32,
    /// Sketch curves.
    pub sketch_line: Color32,
    /// Sketch profile fill (opacity included).
    pub sketch_profile: Color32,
    /// The rubber band of a sketch tool.
    pub sketch_preview: Color32,
}

/// A colour from 0–1 channels.
fn unit_rgba(r: f32, g: f32, b: f32, a: f32) -> Color32 {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let c = |v: f32| (v * 255.0).round() as u8;
    rgba(c(r), c(g), c(b), a)
}

/// Photo Booth: the light theme's environment.
pub const PHOTO_BOOTH: &str = "PhotoBooth";
/// River Rubicon: the dark-blue theme's environment.
pub const RIVER_RUBICON: &str = "RiverRubicon";

/// The canvas environments in menu order: the theme-optimized ones, then the others.
#[must_use]
pub fn environments() -> [Environment; 6] {
    let light_plane = rgba(0xFF, 0xA5, 0x00, 0.3);
    [
        Environment {
            id: PHOTO_BOOTH,
            background: hex(0xFF_FFFF),
            grid: rgba(0x33, 0x33, 0x33, 0.08),
            work_plane: light_plane,
            sketch_line: unit_rgba(0.02, 0.59, 0.84, 1.0),
            sketch_profile: unit_rgba(0.02, 0.59, 0.84, 0.2),
            sketch_preview: unit_rgba(0.5, 0.09, 0.16, 1.0),
        },
        Environment {
            id: RIVER_RUBICON,
            background: hex(0x2E_3440),
            grid: rgba(0xE6, 0xE6, 0xE6, 0.15),
            work_plane: rgba(0xF5, 0xB5, 0x87, 0.375),
            sketch_line: unit_rgba(0.22, 0.67, 0.87, 1.0),
            sketch_profile: unit_rgba(0.42, 0.75, 0.91, 0.2),
            sketch_preview: unit_rgba(0.92, 0.33, 0.33, 1.0),
        },
        Environment {
            id: "DarkSky",
            background: hex(0x2A_2A2A),
            grid: rgba(0xCC, 0xCC, 0xCC, 0.1),
            work_plane: rgba(0xF5, 0xB5, 0x87, 0.375),
            sketch_line: unit_rgba(0.02, 0.59, 0.84, 1.0),
            sketch_profile: unit_rgba(0.42, 0.75, 0.91, 0.2),
            sketch_preview: unit_rgba(0.92, 0.33, 0.33, 1.0),
        },
        Environment {
            id: "GreyRoom",
            background: hex(0x81_8181),
            grid: rgba(0xCC, 0xCC, 0xCC, 0.1),
            work_plane: light_plane,
            sketch_line: unit_rgba(0.416, 0.753, 0.906, 1.0),
            sketch_profile: unit_rgba(0.416, 0.753, 0.906, 0.2),
            sketch_preview: unit_rgba(1.0, 0.0, 0.0, 1.0),
        },
        Environment {
            id: "InfinityPool",
            background: hex(0xFF_FFFF),
            grid: rgba(0x33, 0x33, 0x33, 0.08),
            work_plane: light_plane,
            sketch_line: unit_rgba(0.416, 0.753, 0.906, 1.0),
            sketch_profile: unit_rgba(0.416, 0.753, 0.906, 0.2),
            sketch_preview: unit_rgba(1.0, 0.0, 0.0, 1.0),
        },
        Environment {
            id: "TranquilityBlue",
            background: hex(0x00_54A6),
            grid: rgba(0xE6, 0xE6, 0xE6, 0.15),
            work_plane: rgba(0xF5, 0xB5, 0x87, 0.375),
            sketch_line: unit_rgba(0.416, 0.753, 0.906, 1.0),
            sketch_profile: unit_rgba(0.416, 0.753, 0.906, 0.2),
            sketch_preview: unit_rgba(1.0, 0.0, 0.0, 1.0),
        },
    ]
}

/// The environment with `id`; an empty or unknown id follows the theme (Match Theme).
#[must_use]
pub fn environment(id: &str, theme: Theme) -> Environment {
    let all = environments();
    all.iter()
        .find(|e| e.id == id)
        .copied()
        .unwrap_or(match theme {
            Theme::LightGray => all[0],
            Theme::DarkBlue => all[1],
        })
}

/// Highlight colours and widths in the canvas.
pub mod highlight {
    use super::{Color32, hex, rgba};

    /// Face fill under the pointer.
    #[must_use]
    pub fn hover_fill() -> Color32 {
        rgba(255, 255, 255, 0.3)
    }
    /// Edges under the pointer.
    pub const HOVER_EDGE: Color32 = Color32::BLACK;
    /// Width of edges under the pointer.
    pub const HOVER_EDGE_WIDTH: f32 = 2.0;
    /// Halo under the pointer.
    #[must_use]
    pub fn hover_halo() -> Color32 {
        rgba(255, 255, 255, 0.5)
    }
    /// Halo width under the pointer.
    pub const HOVER_HALO_WIDTH: f32 = 3.0;
    /// Selected face fill.
    #[must_use]
    pub fn selected_fill() -> Color32 {
        rgba(0x00, 0x66, 0xFF, 0.5)
    }
    /// Selected back-face fill.
    #[must_use]
    pub fn selected_back_fill() -> Color32 {
        rgba(0x00, 0x66, 0xFF, 0.15)
    }
    /// Selected edges.
    pub const SELECTED_EDGE: Color32 = hex(0x00_80FF);
    /// Width of selected edges.
    pub const SELECTED_EDGE_WIDTH: f32 = 2.0;
    /// Selected halo.
    #[must_use]
    pub fn selected_halo() -> Color32 {
        rgba(255, 255, 255, 0.5)
    }
    /// Selected halo width.
    pub const SELECTED_HALO_WIDTH: f32 = 2.0;
    /// Selected components.
    #[must_use]
    pub fn component_fill() -> Color32 {
        rgba(0xA8, 0xCC, 0xFF, 0.6)
    }
    /// Selected sketch geometry.
    pub const SKETCH: Color32 = hex(0x2F_6DC6);
    /// Window selection (left to right) fill.
    #[must_use]
    pub fn window_fill() -> Color32 {
        rgba(0xFF, 0x80, 0x00, 0.25)
    }
    /// Window selection (left to right) border, solid.
    #[must_use]
    pub fn window_border() -> Color32 {
        rgba(0x00, 0x00, 0xFF, 0.75)
    }
    /// Crossing selection (right to left) fill.
    #[must_use]
    pub fn crossing_fill() -> Color32 {
        rgba(0xFF, 0xFF, 0x00, 0.2)
    }
    /// Crossing selection (right to left) border, dashed.
    #[must_use]
    pub fn crossing_border() -> Color32 {
        rgba(0x00, 0x40, 0xBF, 0.9)
    }
    /// Origin X axis.
    pub const AXIS_X: Color32 = hex(0xFF_0000);
    /// Origin Y axis.
    pub const AXIS_Y: Color32 = hex(0x00_FF00);
    /// Origin Z axis.
    pub const AXIS_Z: Color32 = hex(0x00_00FF);
}

/// The view cube.
pub mod view_cube {
    use super::{Color32, hex};

    /// Sizes in pixels for the size setting (Tiny, Small, Normal, Large).
    pub const SIZES: [f32; 4] = [35.0, 70.0, 120.0, 170.0];
    /// Automatic size: this share of the shorter canvas side...
    pub const AUTO_SHARE: f32 = 0.17;
    /// ...kept within these bounds.
    pub const AUTO_MIN: f32 = 70.0;
    /// Upper bound of the automatic size.
    pub const AUTO_MAX: f32 = 170.0;
    /// Face colour.
    pub const FACE: Color32 = hex(0xE3_E3E3);
    /// Fill of the part under the pointer.
    pub const HOVER: Color32 = hex(0xB5_D6F2);
    /// Outline of the part under the pointer.
    pub const HOVER_OUTLINE: Color32 = hex(0x00_61BF);
    /// Outlines.
    pub const OUTLINE: Color32 = hex(0x70_7070);
    /// A pressed part blends toward this.
    pub const PRESSED: Color32 = hex(0xBD_C4CF);
    /// Opacity while the pointer is away.
    pub const IDLE_OPACITY: f32 = 0.5;
    /// View transition time in seconds.
    pub const TRANSITION: f32 = 0.5;

    /// The cube size for a setting (0 Automatic, 1 Tiny, 2 Small, 3 Normal, 4 Large) and
    /// the shorter canvas side.
    #[must_use]
    pub fn size(setting: i32, shorter_side: f32) -> f32 {
        match setting {
            1..=4 => SIZES[usize::try_from(setting - 1).unwrap_or(0)],
            _ => (shorter_side * AUTO_SHARE).clamp(AUTO_MIN, AUTO_MAX),
        }
    }
}

/// The free font families tried, in order, in place of the reference font.
pub const FONT_FAMILIES: [&str; 2] = ["Open Sans", "Noto Sans"];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn palettes_hold_the_theme_surfaces() {
        let light = Palette::of(Theme::LightGray);
        assert_eq!(light.surface_200, hex(0xF5_F5F5));
        assert_eq!(light.accent, hex(0x06_96D7));
        let dark = Palette::of(Theme::DarkBlue);
        assert_eq!(dark.surface_300, hex(0x22_2933));
        assert_eq!(dark.text, hex(0xF5_F5F5));
        assert!(Theme::from_preference(2).is_dark());
        assert!(!Theme::from_preference(1).is_dark());
    }

    #[test]
    fn colours_mix_over_a_surface() {
        assert_eq!(hex(0x12_3456), Color32::from_rgb(0x12, 0x34, 0x56));
        assert_eq!(over(Color32::BLACK, rgba(255, 255, 255, 0.5)).r(), 128);
        assert_eq!(over(Color32::WHITE, Color32::BLACK), Color32::BLACK);
        assert_eq!(rgba(1, 2, 3, 2.0).a(), 255);
    }

    #[test]
    fn environments_follow_the_theme() {
        assert_eq!(environment("", Theme::LightGray).id, PHOTO_BOOTH);
        assert_eq!(environment("", Theme::DarkBlue).id, RIVER_RUBICON);
        assert_eq!(
            environment("GreyRoom", Theme::LightGray).background,
            hex(0x81_8181)
        );
        assert_eq!(environments().len(), 6);
    }

    #[test]
    fn view_cube_sizes() {
        assert!((view_cube::size(0, 300.0) - 70.0).abs() < f32::EPSILON);
        assert!((view_cube::size(0, 800.0) - 136.0).abs() < 0.01);
        assert!((view_cube::size(0, 2000.0) - 170.0).abs() < f32::EPSILON);
        assert!((view_cube::size(3, 100.0) - 120.0).abs() < f32::EPSILON);
    }
}
