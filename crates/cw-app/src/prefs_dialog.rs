//! The Preferences dialog (core-app-ui.md §5.7): a modal window with the category tree on
//! the left, the page heading above a framed two-column page on the right, and Restore
//! Defaults, Apply, OK and Cancel along the bottom. Changes go to a working copy; Apply and
//! OK make them the application's preferences.

use eframe::egui::{self, Align, Layout, RichText, Ui, vec2};

use cw_design::preferences::{AutoLookAtSketch, DefaultDesignTypeOption};

use crate::chrome::BOLD;
use crate::preferences::Preferences;
use crate::shell::Shell;
use crate::theme::font;

/// The category tree: (depth, page).
pub const CATEGORIES: [(usize, &str); 24] = [
    (0, "General"),
    (1, "Design"),
    (2, "PMI"),
    (2, "Feature Rule"),
    (1, "Drawing"),
    (1, "Electronics"),
    (1, "Manufacture"),
    (1, "Simulation"),
    (1, "API"),
    (1, "Render"),
    (0, "Tokens"),
    (0, "Material"),
    (0, "Graphics"),
    (0, "Network"),
    (0, "Data Collection and Use"),
    (0, "Unit and Value Display"),
    (1, "Simulation and Generative Design"),
    (0, "Default Units"),
    (1, "Design"),
    (1, "Manufacture"),
    (1, "Simulation and Generative Design"),
    (0, "Preview Features"),
    (1, "Fusion Insider"),
    (0, "Compatibility & Troubleshooting"),
];

/// The pages that need the vendor's cloud services.
const CLOUD_PAGES: [&str; 4] = [
    "Tokens",
    "Network",
    "Data Collection and Use",
    "Fusion Insider",
];

/// The theme choices: (preference value, text). Dark Gray is behind a feature switch in
/// the reference and not offered.
pub const THEMES: [(i32, &str); 3] = [
    (1, "Light Gray"),
    (2, "Dark Blue"),
    (4, "Match Device Theme"),
];

/// The languages in list order, each as "English name | native name".
pub const LANGUAGES: [&str; 15] = [
    "German | Deutsch",
    "English | English",
    "Spanish | Español",
    "Czech | Čeština",
    "French | Français",
    "Hungarian | Magyar",
    "Italian | Italiano",
    "Japanese | 日本語",
    "Korean | 한국어",
    "Polish | Polski",
    "Portuguese (Brazil) | Português (Brasil)",
    "Russian | Русский",
    "Chinese (Simplified) | 简体中文",
    "Chinese (Traditional) | 繁體中文",
    "Turkish | Türkçe",
];

/// The mouse setups for pan, zoom and orbit.
pub const MOUSE_SETUPS: [&str; 6] = [
    "Fusion",
    "Alias",
    "Inventor",
    "PowerMill",
    "SOLIDWORKS",
    "Tinkercad",
];

/// The view cube sizes the preference offers: (value, text).
pub const VIEW_CUBE_SIZES: [(i32, &str); 4] =
    [(0, "Automatic"), (2, "Small"), (3, "Normal"), (4, "Large")];

/// The dialog's state while it is open.
#[derive(Clone, Debug, PartialEq)]
pub struct PrefsDialog {
    /// The working copy.
    pub draft: Preferences,
    /// The chosen page (index into [`CATEGORIES`]).
    pub page: usize,
    /// Whether the working copy differs from what was last applied.
    pub dirty: bool,
}

impl PrefsDialog {
    /// The dialog over the current preferences, on the General page.
    #[must_use]
    pub fn open(current: &Preferences) -> Self {
        Self {
            draft: current.clone(),
            page: 0,
            dirty: false,
        }
    }

    /// Restore Defaults: the working copy of the shown page's group goes back to defaults.
    pub fn restore_defaults(&mut self) {
        let d = Preferences::default();
        if let Some(items) = crate::pref_pages::page(&page_key(self.page)) {
            crate::pref_pages::restore(items, &mut self.draft.pages);
            self.dirty = true;
            return;
        }
        match CATEGORIES[self.page].1 {
            "PMI" => self.draft.pmi = d.pmi,
            "Graphics" => self.draft.graphics = d.graphics,
            "Unit and Value Display" => self.draft.units = d.units,
            "API" => self.draft.api = d.api,
            "Compatibility & Troubleshooting" => self.draft.compatibility = d.compatibility,
            "Network" => self.draft.network = d.network,
            "Design" if self.page == 18 => self.draft.default_units = d.default_units,
            "Design" => self.draft.design = d.design,
            _ => self.draft.general = d.general,
        }
        self.dirty = true;
    }
}

fn row(ui: &mut Ui, text: &str, add: impl FnOnce(&mut Ui) -> bool) -> bool {
    ui.label(text);
    let changed = ui
        .with_layout(Layout::left_to_right(Align::Center), |ui| {
            ui.set_min_width(250.0);
            add(ui)
        })
        .inner;
    ui.end_row();
    changed
}

fn combo(ui: &mut Ui, id: &str, value: &mut i32, items: &[(i32, &str)]) -> bool {
    let shown = items
        .iter()
        .find(|(v, _)| v == value)
        .map_or("", |(_, t)| *t);
    let mut changed = false;
    egui::ComboBox::from_id_salt(id)
        .width(250.0)
        .selected_text(shown)
        .show_ui(ui, |ui| {
            for (v, t) in items {
                changed |= ui.selectable_value(value, *v, *t).changed();
            }
        });
    changed
}

fn indexed<'a>(items: &[&'a str]) -> Vec<(i32, &'a str)> {
    items
        .iter()
        .enumerate()
        .map(|(i, t)| (i32::try_from(i).unwrap_or(0), *t))
        .collect()
}

fn check(ui: &mut Ui, text: &str, on: &mut bool) -> bool {
    row(ui, text, |ui| ui.checkbox(on, "").changed())
}

#[allow(clippy::too_many_lines)]
fn general_page(ui: &mut Ui, p: &mut Preferences, zoom_window_view: &mut bool) -> bool {
    let g = &mut p.general;
    let mut c = false;
    let mut theme = g.user_interface_theme();
    c |= row(ui, "User Interface Theme", |ui| {
        combo(ui, "theme", &mut theme, &THEMES)
    });
    let _ = g.set_user_interface_theme(theme);
    let mut lang = g.user_language();
    c |= row(ui, "User language", |ui| {
        combo(ui, "language", &mut lang, &indexed(&LANGUAGES))
    });
    let _ = g.set_user_language(lang);
    let mut days = g.offline_cache_period();
    c |= row(ui, "Offline cache time period (days)", |ui| {
        ui.add(egui::DragValue::new(&mut days).range(1.0..=30.0))
            .changed()
    });
    let _ = g.set_offline_cache_period(days);
    c |= check(
        ui,
        "Automatic version on close",
        &mut g.is_automatic_save_on_close_enabled,
    );
    c |= check(
        ui,
        "Automatic versioning",
        &mut g.is_automatic_versioning_enabled,
    );
    let mut minutes = g.automate_versioning_time_interval();
    c |= row(ui, "Time interval (min)", |ui| {
        ui.add_enabled(
            g.is_automatic_versioning_enabled,
            egui::DragValue::new(&mut minutes).range(15..=120).speed(5),
        )
        .changed()
    });
    let _ = g.set_automate_versioning_time_interval(minutes - minutes % 5);
    let mut backup = g.automatic_recovery_backup_interval();
    c |= row(ui, "Automatic recovery backup interval (minutes)", |ui| {
        ui.add(egui::DragValue::new(&mut backup).range(5..=120))
            .changed()
    });
    let _ = g.set_automatic_recovery_backup_interval(backup);
    c |= check(
        ui,
        "Show Recover Documents on startup",
        &mut g.is_show_recover_documents_on_startup,
    );
    let mut orient = g.default_modeling_orientation();
    c |= row(ui, "Default modeling orientation", |ui| {
        combo(ui, "orientation", &mut orient, &[(0, "Y up"), (1, "Z up")])
    });
    let _ = g.set_default_modeling_orientation(orient);
    let mut mouse = g.pan_zoom_orbit_shortcuts();
    c |= row(ui, "Pan, zoom, orbit shortcuts", |ui| {
        combo(ui, "mouse", &mut mouse, &indexed(&MOUSE_SETUPS))
    });
    let _ = g.set_pan_zoom_orbit_shortcuts(mouse);
    let mut orbit = g.default_orbit();
    c |= row(ui, "Default Orbit type", |ui| {
        combo(
            ui,
            "orbit",
            &mut orbit,
            &[(0, "Constrained Orbit"), (1, "Free Orbit")],
        )
    });
    let _ = g.set_default_orbit(orbit);
    c |= check(ui, "Zoom Window View", zoom_window_view);
    c |= check(
        ui,
        "Reverse zoom direction",
        &mut g.is_zoom_direction_reversed,
    );
    c |= check(ui, "Enable camera pivot", &mut g.is_camera_pivot_enabled);
    c |= check(
        ui,
        "Use gesture-based view navigation",
        &mut g.is_gesture_based_view_navigation_used,
    );
    c |= check(ui, "Show tooltips", &mut g.are_tooltips_shown);
    c |= check(ui, "Show command prompt", &mut g.is_command_prompt_shown);
    c |= check(ui, "Show default measure", &mut g.is_default_measure_shown);
    c |= check(
        ui,
        "Show in-command errors and warnings",
        &mut g.are_in_command_errors_and_warnings_shown,
    );
    c |= check(
        ui,
        "Show Fusion Hub notifications",
        &mut g.are_notifications_shown,
    );
    let mut bar = g.selection_bar_hide_behavior();
    c |= row(ui, "Selection Bar hide behavior", |ui| {
        combo(
            ui,
            "selbar",
            &mut bar,
            &[(0, "Immediate mode"), (1, "Selection-based hide")],
        )
    });
    let _ = g.set_selection_bar_hide_behavior(bar);
    let mut cube = g.view_cube_size();
    c |= row(ui, "ViewCube size", |ui| {
        combo(ui, "cube", &mut cube, &VIEW_CUBE_SIZES)
    });
    let _ = g.set_view_cube_size(cube);
    c |= check(
        ui,
        "Spacebar repeats last command",
        &mut g.is_spacebar_repeats_last_command_enabled,
    );
    c
}

fn design_page(ui: &mut Ui, p: &mut Preferences, timeline: &mut (bool, bool, bool, bool)) -> bool {
    let d = &mut p.design;
    let mut c = false;
    let mut mode = d.default_design_type as i32;
    c |= row(ui, "Default Modeling Mode", |ui| {
        combo(
            ui,
            "mode",
            &mut mode,
            &[(2, "Parametric"), (1, "Direct"), (0, "Prompt")],
        )
    });
    d.default_design_type = match mode {
        0 => DefaultDesignTypeOption::Prompt,
        1 => DefaultDesignTypeOption::Direct,
        _ => DefaultDesignTypeOption::Parametric,
    };
    let mut look = d.auto_look_at_sketch != AutoLookAtSketch::Off;
    if check(ui, "Auto look at sketch", &mut look) {
        c = true;
        d.auto_look_at_sketch = if look {
            AutoLookAtSketch::UserCamera
        } else {
            AutoLookAtSketch::Off
        };
    }
    c |= check(
        ui,
        "Auto project geometry on active sketch plane",
        &mut d.is_auto_project_geometry,
    );
    c |= check(
        ui,
        "Edit dimension when created",
        &mut d.is_dimension_edited_when_created,
    );
    c |= check(
        ui,
        "Show ghosted result body",
        &mut d.is_ghosted_result_body_shown,
    );
    c |= check(
        ui,
        "Auto hide sketch on feature creation",
        &mut d.is_auto_hide_sketch_on_feature_creation,
    );
    c |= check(
        ui,
        "Scale entire sketch at first dimension",
        &mut d.is_sketch_scaled_with_first_dimension,
    );
    c |= check(ui, "Allow Component Drag", &mut timeline.0);
    c |= check(ui, "Show timeline window", &mut timeline.1);
    c |= check(
        ui,
        "Hide All Inactive Features In Timeline",
        &mut timeline.2,
    );
    c |= check(ui, "Component Color Swatch", &mut timeline.3);
    c
}

fn graphics_page(ui: &mut Ui, p: &mut Preferences) -> bool {
    let g = &mut p.graphics;
    let mut c = false;
    let mut preset = g.graphics_preset() as i32;
    c |= row(ui, "Graphics Preset", |ui| {
        combo(
            ui,
            "preset",
            &mut preset,
            &[(0, "Performance"), (1, "Quality"), (2, "Custom")],
        )
    });
    let _ = g.set_graphics_preset(preset);
    let custom = preset == 2;
    let mut animate = g.settings().is_animate_view_transitions;
    c |= row(ui, "Animate view transitions", |ui| {
        ui.add_enabled(custom, egui::Checkbox::new(&mut animate, ""))
            .changed()
    });
    let _ = g.set_is_animate_view_transitions(animate);
    let mut transparency = g.settings().transparency_effects;
    c |= row(ui, "Transparency effect", |ui| {
        ui.add_enabled_ui(custom, |ui| {
            combo(
                ui,
                "transparency",
                &mut transparency,
                &[
                    (0, "Automatic"),
                    (1, "Better Performance"),
                    (2, "Better Display"),
                ],
            )
        })
        .inner
    });
    let _ = g.set_transparency_effects(transparency);
    c
}

/// The SpaceMouse driver choices: (latest driver, text).
const SPACE_MOUSE_DRIVERS: [(i32, &str); 2] = [(1, "Latest"), (0, "Legacy")];

fn compatibility_page(ui: &mut Ui, p: &mut Preferences) -> bool {
    let k = &mut p.compatibility;
    let mut c = check(
        ui,
        "High-DPI Application Scaling",
        &mut k.is_high_dpi_scaling,
    );
    let mut disable = !k.is_accelerated_data_transfer;
    if check(ui, "Disable data transfer acceleration", &mut disable) {
        k.is_accelerated_data_transfer = !disable;
        c = true;
    }
    c |= check(
        ui,
        "Legacy data transfer compatibility",
        &mut k.is_compatible_legacy_data_transfer,
    );
    c |= check(
        ui,
        "Event performance logging",
        &mut k.is_event_performance_logged,
    );
    c |= check(
        ui,
        "Cache graphics on document save",
        &mut k.is_cache_graphics_on_document_save,
    );
    let mut driver = i32::from(k.is_use_latest_space_mouse_driver);
    if row(ui, "SpaceMouse driver", |ui| {
        combo(ui, "spacemouse", &mut driver, &SPACE_MOUSE_DRIVERS)
    }) {
        k.is_use_latest_space_mouse_driver = driver == 1;
        c = true;
    }
    c |= check(
        ui,
        "Enforce window parenting for command palettes",
        &mut k.is_window_parenting_for_palettes_enforced,
    );
    c |= check(
        ui,
        "Override Chromium GPU Workarounds",
        &mut k.is_override_gpu_workarounds,
    );
    let mut log = k.stored_log_http_bodies();
    if check(ui, "Log HTTP Request and Response Bodies", &mut log) {
        k.set_is_log_http_request_and_response_bodies(log);
        c = true;
    }
    let mut scan = k.recover_save_scan_frequency();
    if row(ui, "Recovery Save Scan Frequency", |ui| {
        ui.add(egui::DragValue::new(&mut scan).range(1..=u64::from(u32::MAX >> 1)))
            .changed()
    }) {
        let _ = k.set_recover_save_scan_frequency(scan);
        c = true;
    }
    c
}

/// The Default units for new design choices: (unit system, text).
const DESIGN_UNIT_SYSTEMS: [(i32, &str); 6] = [
    (1, "mm"),
    (2, "cm"),
    (3, "m"),
    (4, "in"),
    (5, "ft"),
    (0, "Custom"),
];

/// The custom length units offered, in order.
const CUSTOM_LENGTHS: [cw_units::DistanceUnits; 10] = {
    use cw_units::DistanceUnits as D;
    [
        D::Millimeter,
        D::Centimeter,
        D::Meter,
        D::Inch,
        D::Foot,
        D::Yard,
        D::Micron,
        D::Hectometer,
        D::Mile,
        D::NauticalMile,
    ]
};

/// The custom mass units offered, in order.
const CUSTOM_MASSES: [cw_units::MassUnits; 6] = {
    use cw_units::MassUnits as M;
    [M::Gram, M::Kilogram, M::Pound, M::Ounce, M::Ton, M::Slug]
};

fn default_units_design_page(ui: &mut Ui, p: &mut Preferences) -> bool {
    let u = &mut p.default_units;
    let mut c = false;
    let mut system = u.default_unit_system() as i32;
    if row(ui, "Default units for new design", |ui| {
        combo(ui, "design-units", &mut system, &DESIGN_UNIT_SYSTEMS)
    }) && let Some(sys) = cw_units::UnitSystem::from_api(system)
    {
        let custom = (u.distance_display_units(), u.mass_display_units());
        *u = cw_design::units::DefaultUnitsPreferences::with_system(sys);
        if sys == cw_units::UnitSystem::Custom {
            u.set_distance_display_units(custom.0);
            u.set_mass_display_units(custom.1);
        }
        c = true;
    }
    if u.default_unit_system() == cw_units::UnitSystem::Custom {
        let lengths: Vec<(i32, String)> = CUSTOM_LENGTHS
            .iter()
            .map(|d| (*d as i32, d.unit().to_string()))
            .collect();
        let items: Vec<(i32, &str)> = lengths.iter().map(|(v, t)| (*v, t.as_str())).collect();
        let mut length = u.distance_display_units() as i32;
        if row(ui, "Length", |ui| {
            combo(ui, "custom-length", &mut length, &items)
        }) && let Some(d) = cw_units::DistanceUnits::from_api(length)
        {
            u.set_distance_display_units(d);
            c = true;
        }
        let masses: Vec<(i32, String)> = CUSTOM_MASSES
            .iter()
            .map(|m| (*m as i32, m.unit().to_string()))
            .collect();
        let items: Vec<(i32, &str)> = masses.iter().map(|(v, t)| (*v, t.as_str())).collect();
        let mut mass = u.mass_display_units() as i32;
        if row(ui, "Mass", |ui| combo(ui, "custom-mass", &mut mass, &items))
            && let Some(m) = cw_units::MassUnits::from_api(mass)
        {
            u.set_mass_display_units(m);
            c = true;
        }
    }
    c
}

fn api_page(ui: &mut Ui, p: &mut Preferences) -> bool {
    let a = &mut p.api;
    let mut c = check(ui, "Developer Tools", &mut a.is_developer_tools_enabled);
    let mut port = a.debugging_port();
    if row(ui, "Debugging Port", |ui| {
        ui.add(egui::DragValue::new(&mut port).range(0..=65535))
            .changed()
    }) {
        let _ = a.set_debugging_port(port);
        c = true;
    }
    c
}

/// The data key of the category at `index`: its name, prefixed by its parent's name
/// (`Parent/Page`) when it is nested.
#[must_use]
pub fn page_key(index: usize) -> String {
    let (depth, name) = CATEGORIES[index];
    if depth == 0 {
        return name.to_owned();
    }
    CATEGORIES[..index]
        .iter()
        .rev()
        .find(|(d, _)| *d < depth)
        .map_or_else(|| name.to_owned(), |(_, parent)| format!("{parent}/{name}"))
}

/// The PMI standards: stored value and shown name.
const PMI_STANDARDS: [(&str, &str); 3] = [
    ("ISOStandard", "ISO"),
    ("ASMEStandard", "ASME"),
    ("InferStandard", "Infer from Units"),
];

/// The general note sizes in order.
const NOTE_SIZES: [(i32, &str); 4] = [(0, "Small"), (1, "Medium"), (2, "Large"), (3, "Custom")];

fn pmi_page(ui: &mut Ui, p: &mut Preferences) -> bool {
    let unit = p.default_units.distance_display_units();
    let decimal_period = p.units.is_period_decimal_point;
    let one = unit.unit().to_internal(1.0);
    let m = &mut p.pmi;
    let mut c = false;
    // A stored value matching no choice (the default is empty) shows the first choice,
    // as the product's list does; the empty value still infers the standard.
    let mut standard = PMI_STANDARDS
        .iter()
        .position(|(v, _)| *v == m.standard)
        .map_or(0, |i| i32::try_from(i).unwrap_or(0));
    let items: Vec<(i32, &str)> = PMI_STANDARDS
        .iter()
        .enumerate()
        .map(|(i, (_, t))| (i32::try_from(i).unwrap_or(0), *t))
        .collect();
    if row(ui, "Default Standard for PMI", |ui| {
        combo(ui, "pmi-standard", &mut standard, &items)
    }) && let Some((v, _)) = usize::try_from(standard)
        .ok()
        .and_then(|i| PMI_STANDARDS.get(i))
    {
        (*v).clone_into(&mut m.standard);
        c = true;
    }
    c |= check(ui, "Use Automatic Size for PMI", &mut m.use_automatic_size);
    let mut size = m.size_cm / one;
    let auto = m.use_automatic_size;
    if row(ui, "Default Size for PMI", |ui| {
        ui.add_enabled(
            !auto,
            egui::DragValue::new(&mut size)
                .range(0.0..=f64::MAX)
                .suffix(format!(" {}", unit.unit())),
        )
        .changed()
    }) {
        m.size_cm = size * one;
        c = true;
    }
    c |= row(ui, "Default Size for General Notes", |ui| {
        combo(ui, "pmi-note-size", &mut m.general_note_size, &NOTE_SIZES)
    });
    let custom = m.general_note_size == 3;
    c |= row(ui, "Custom Default Size for General Notes", |ui| {
        ui.add_enabled(
            custom,
            egui::DragValue::new(&mut m.custom_general_note_size).range(0.0..=1000.0),
        )
        .changed()
    });
    let mut tol = m.tolerance_cm / one;
    if row(ui, "Default Tolerance for PMI", |ui| {
        ui.add(
            egui::DragValue::new(&mut tol)
                .speed(0.01)
                .range(0.0..=f64::MAX)
                .suffix(format!(" {}", unit.unit())),
        )
        .changed()
    }) {
        m.tolerance_cm = tol * one;
        c = true;
    }
    // The product's labels: "0", then "0", the decimal point and the first n digits of
    // "123456789".
    let point = if decimal_period { '.' } else { ',' };
    let precisions: Vec<(i32, String)> = (0..10)
        .map(|i| {
            let n = usize::try_from(i).unwrap_or(0);
            let text = if n == 0 {
                "0".to_owned()
            } else {
                format!("0{point}{}", &"123456789"[..n])
            };
            (i, text)
        })
        .collect();
    let items: Vec<(i32, &str)> = precisions.iter().map(|(i, t)| (*i, t.as_str())).collect();
    c |= row(ui, "Default Precision for PMI", |ui| {
        combo(ui, "pmi-precision", &mut m.precision, &items)
    });
    c |= check(ui, "Default Leading Zero for PMI", &mut m.leading_zero);
    c |= check(ui, "Default Trailing Zero for PMI", &mut m.trailing_zero);
    c
}

fn units_page(ui: &mut Ui, p: &mut Preferences) -> bool {
    let u = &mut p.units;
    let mut c = false;
    let mut prec = u.general_precision();
    c |= row(ui, "General precision", |ui| {
        ui.add(egui::DragValue::new(&mut prec).range(0..=9))
            .changed()
    });
    let _ = u.set_general_precision(prec);
    let mut ang = u.angular_precision();
    c |= row(ui, "Angular precision", |ui| {
        ui.add(egui::DragValue::new(&mut ang).range(0..=9))
            .changed()
    });
    let _ = u.set_angular_precision(ang);
    c |= check(
        ui,
        "Period as decimal point",
        &mut u.is_period_decimal_point,
    );
    c |= check(ui, "Hide trailing zeros", &mut u.are_trailing_zeros_hidden);
    c
}

impl Shell {
    /// Draws the Preferences dialog while it is open.
    pub(crate) fn preferences_window(&mut self, ctx: &egui::Context) {
        if !self.show_preferences {
            self.prefs = None;
            self.mcp_prefs = None;
            return;
        }
        if self.prefs.is_none() {
            self.mcp_prefs = self
                .services
                .as_ref()
                .map(|s| crate::mcp_prefs::McpPrefs::open(s));
        }
        let (services, mcp_prefs) = (&mut self.services, &mut self.mcp_prefs);
        let mut dialog = self
            .prefs
            .take()
            .unwrap_or_else(|| PrefsDialog::open(&self.app.preferences));
        let mut timeline = (
            self.chrome.component_drag,
            self.chrome.timeline_window,
            self.chrome.hide_inactive_features,
            self.chrome.component_color_swatch,
        );
        let mut zoom_window_view = self.chrome.zoom_window_view;
        let (mut ok, mut apply, mut cancel) = (false, false, false);
        let modal = egui::Modal::new(egui::Id::unique("preferences")).show(ctx, |ui| {
            ui.set_min_size(vec2(760.0, 560.0));
            ui.label(RichText::new("Preferences").font(egui::FontId::new(
                font::MESSAGE_TITLE,
                egui::FontFamily::Name(BOLD.into()),
            )));
            ui.separator();
            ui.horizontal_top(|ui| {
                // The category tree, fully expanded.
                ui.vertical(|ui| {
                    ui.set_width(230.0);
                    for (i, (depth, name)) in CATEGORIES.iter().enumerate() {
                        ui.horizontal(|ui| {
                            #[allow(clippy::cast_precision_loss)]
                            ui.add_space(*depth as f32 * 16.0);
                            if ui.selectable_label(dialog.page == i, *name).clicked() {
                                dialog.page = i;
                            }
                        });
                    }
                });
                ui.separator();
                ui.vertical(|ui| {
                    let name = CATEGORIES[dialog.page].1;
                    ui.vertical_centered(|ui| {
                        ui.label(RichText::new(name).font(egui::FontId::new(
                            font::H3,
                            egui::FontFamily::Name(BOLD.into()),
                        )));
                    });
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.set_min_size(vec2(480.0, 420.0));
                        egui::ScrollArea::vertical().show(ui, |ui| {
                            egui::Grid::new("page").num_columns(2).spacing(vec2(16.0, 8.0)).show(ui, |ui| {
                                let p = &mut dialog.draft;
                                let changed = match (dialog.page, name) {
                                    (0, _) => general_page(ui, p, &mut zoom_window_view),
                                    (1, _) => design_page(ui, p, &mut timeline),
                                    (_, "Graphics") => graphics_page(ui, p),
                                    (_, "Unit and Value Display") => units_page(ui, p),
                                    (_, "Compatibility & Troubleshooting") => compatibility_page(ui, p),
                                    (_, "API") => {
                                        let mut c = api_page(ui, p);
                                        if let (Some(m), Some(s)) = (mcp_prefs.as_mut(), services.as_mut()) {
                                            c |= m.ui(ui, s);
                                        }
                                        c
                                    }
                                    (18, _) => default_units_design_page(ui, p),
                                    (i, _) if crate::pref_pages::page(&page_key(i)).is_some() => {
                                        let items = crate::pref_pages::page(&page_key(i)).unwrap_or(&[]);
                                        crate::pref_pages::draw(ui, items, &mut p.pages)
                                    }
                                    (2, _) => pmi_page(ui, p),
                                    (_, n) if CLOUD_PAGES.contains(&n) => {
                                        ui.label("These settings belong to the vendor's cloud services, which this application does not use.");
                                        ui.end_row();
                                        false
                                    }
                                    _ => {
                                        ui.label("This page has no settings yet.");
                                        ui.end_row();
                                        false
                                    }
                                };
                                dialog.dirty |= changed;
                            });
                        });
                    });
                });
            });
            ui.separator();
            ui.horizontal(|ui| {
                if ui.button("Restore Defaults").clicked() {
                    dialog.restore_defaults();
                }
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    cancel |= ui.button("Cancel").clicked();
                    ok |= ui.button("OK").clicked();
                    apply |= ui.add_enabled(dialog.dirty, egui::Button::new("Apply")).clicked();
                });
            });
        });
        if modal.should_close() {
            cancel = true;
        }
        if let (Some(m), Some(s)) = (self.mcp_prefs.as_mut(), self.services.as_mut()) {
            if ok || apply {
                m.commit(s);
            } else if cancel {
                m.cancel(s);
            }
        }
        if ok || apply {
            self.app.preferences = dialog.draft.clone();
            (
                self.chrome.component_drag,
                self.chrome.timeline_window,
                self.chrome.hide_inactive_features,
                self.chrome.component_color_swatch,
            ) = timeline;
            self.chrome.zoom_window_view = zoom_window_view;
            self.app.apply_preferences();
            self.chrome.styled = None;
            dialog.dirty = false;
            if let Err(e) = self.app.store_user_files() {
                self.status = format!("Preferences were not saved: {e}");
            }
        }
        if ok || cancel {
            self.show_preferences = false;
        } else {
            self.prefs = Some(dialog);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn restore_defaults_resets_the_shown_group() {
        let mut d = PrefsDialog::open(&Preferences::default());
        d.draft.general.is_zoom_direction_reversed = true;
        d.restore_defaults();
        assert!(!d.draft.general.is_zoom_direction_reversed);
        assert!(d.dirty);
        d.page = CATEGORIES.iter().position(|c| c.1 == "Graphics").unwrap();
        let _ = d.draft.graphics.set_graphics_preset(0);
        d.restore_defaults();
        assert_eq!(d.draft.graphics, Preferences::default().graphics);
    }

    #[test]
    fn categories_start_with_general() {
        assert_eq!(CATEGORIES[0], (0, "General"));
        assert_eq!(THEMES[2], (4, "Match Device Theme"));
        assert_eq!(LANGUAGES.len(), 15);
    }
}
