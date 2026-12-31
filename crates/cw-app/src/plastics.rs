//! Plastic part features in the design workspace.
use crate::{
    documents::DocId,
    edit_feature::{Inputs, body_pick, curve_pick, entry_of, point_pick, profile_pick},
    selection::Selection,
    shell::Shell,
};
use cw_design::{
    Design, EntryKey, HoleEntry,
    plastic_rules::{PlasticRule, PlasticRuleLibraryStore, PlasticRules},
    plastics::{BossDraft, BossWall, BossWebs, Landing, PilotEnd, Rim, SnapStyle},
};
use eframe::egui;

const BOSS: &str = "FusionBossCommand";
#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Seat {
    #[default]
    Plain,
    Flat,
    Cone,
}
#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Stop {
    #[default]
    Through,
    Depth,
    Wall,
}

struct Side {
    enabled: bool,
    diameter: String,
    clearance: String,
    draft: BossDraft<String>,
    drill: bool,
    bore: String,
    stop: Stop,
    depth: String,
    seat: Seat,
    major: String,
    shoulder: String,
    angle: String,
    reinforce: bool,
    count: String,
    length: String,
    width: String,
    recess: String,
    turn: String,
    sweep: String,
}

fn field(ui: &mut egui::Ui, label: &str, text: &mut String) {
    ui.label(label);
    ui.text_edit_singleline(text);
    ui.end_row();
}
fn measure(s: &str, unit: &str) -> String {
    if s.trim().parse::<f64>().is_ok() {
        format!("{} {unit}", s.trim())
    } else {
        s.to_owned()
    }
}
impl Side {
    fn new(enabled: bool) -> Self {
        Self {
            enabled,
            diameter: "8 mm".into(),
            clearance: "0 mm".into(),
            draft: BossDraft::default(),
            drill: false,
            bore: "3 mm".into(),
            stop: Stop::Through,
            depth: "2 mm".into(),
            seat: Seat::Plain,
            major: "6 mm".into(),
            shoulder: "1 mm".into(),
            angle: "90 deg".into(),
            reinforce: false,
            count: "4".into(),
            length: "7 mm".into(),
            width: "1 mm".into(),
            recess: "0 mm".into(),
            turn: "0 deg".into(),
            sweep: "360 deg".into(),
        }
    }
    /// The side a boss feature has, from its parameters (`Boss1…` or `Boss2…`).
    fn of(inputs: &mut Inputs, index: usize) -> Self {
        const ROLES: [[&str; 17]; 2] = [
            [
                "Boss1Diameter",
                "Boss1Clearance",
                "Boss1HoleDiameter",
                "Boss1Depth",
                "Boss1Wall",
                "Boss1SeatDiameter",
                "Boss1SeatDepth",
                "Boss1SeatAngle",
                "Boss1RibCount",
                "Boss1RibLength",
                "Boss1RibThickness",
                "Boss1RibOffset",
                "Boss1RibRotation",
                "Boss1RibAngle",
                "Boss1DraftAngle",
                "Boss1HoleDraftAngle",
                "Boss1SeatDraftAngle",
            ],
            [
                "Boss2Diameter",
                "Boss2Clearance",
                "Boss2HoleDiameter",
                "Boss2Depth",
                "Boss2Wall",
                "Boss2SeatDiameter",
                "Boss2SeatDepth",
                "Boss2SeatAngle",
                "Boss2RibCount",
                "Boss2RibLength",
                "Boss2RibThickness",
                "Boss2RibOffset",
                "Boss2RibRotation",
                "Boss2RibAngle",
                "Boss2DraftAngle",
                "Boss2HoleDraftAngle",
                "Boss2SeatDraftAngle",
            ],
        ];
        let roles = &ROLES[index];
        let mut side = Self::new(inputs.has(roles[0]));
        side.drill = inputs.has(roles[2]);
        side.stop = if inputs.has(roles[4]) {
            Stop::Wall
        } else if inputs.has(roles[3]) {
            Stop::Depth
        } else {
            Stop::Through
        };
        side.seat = if inputs.has(roles[7]) {
            Seat::Cone
        } else if inputs.has(roles[6]) {
            Seat::Flat
        } else {
            Seat::Plain
        };
        side.reinforce = inputs.has(roles[8]);
        let mut wall = String::new();
        for (role, field) in roles.iter().zip([
            &mut side.diameter,
            &mut side.clearance,
            &mut side.bore,
            &mut side.depth,
            &mut wall,
            &mut side.major,
            &mut side.shoulder,
            &mut side.angle,
            &mut side.count,
            &mut side.length,
            &mut side.width,
            &mut side.recess,
            &mut side.turn,
            &mut side.sweep,
            &mut side.draft.shank,
            &mut side.draft.pilot,
            &mut side.draft.seat,
        ]) {
            inputs.fill(field, role);
        }
        if side.stop == Stop::Wall {
            side.depth = wall;
        }
        side
    }
    fn form(&mut self, ui: &mut egui::Ui, receiver: bool) {
        field(ui, "Diameter", &mut self.diameter);
        field(ui, "Clearance", &mut self.clearance);
        field(ui, "Draft angle", &mut self.draft.shank);
        ui.label("Hole");
        ui.checkbox(&mut self.drill, "");
        ui.end_row();
        if self.drill {
            field(ui, "Hole diameter", &mut self.bore);
            field(ui, "Hole draft", &mut self.draft.pilot);
            if receiver {
                ui.label("Extent");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.stop, Stop::Through, "Through");
                    ui.selectable_value(&mut self.stop, Stop::Depth, "Depth");
                    ui.selectable_value(&mut self.stop, Stop::Wall, "Wall");
                });
                ui.end_row();
                if self.stop != Stop::Through {
                    field(
                        ui,
                        if self.stop == Stop::Depth {
                            "Depth"
                        } else {
                            "Wall thickness"
                        },
                        &mut self.depth,
                    );
                }
            }
            ui.label("Seat");
            ui.horizontal(|ui| {
                ui.selectable_value(&mut self.seat, Seat::Plain, "None");
                ui.selectable_value(&mut self.seat, Seat::Flat, "Counterbore");
                ui.selectable_value(&mut self.seat, Seat::Cone, "Countersink");
            });
            ui.end_row();
            if self.seat != Seat::Plain {
                field(ui, "Seat diameter", &mut self.major);
                field(ui, "Seat draft", &mut self.draft.seat);
                if self.seat == Seat::Flat {
                    field(ui, "Seat depth", &mut self.shoulder);
                } else {
                    field(ui, "Angle", &mut self.angle);
                }
            }
        }
        ui.label("Ribs");
        ui.checkbox(&mut self.reinforce, "");
        ui.end_row();
        if self.reinforce {
            for (label, s) in [
                ("Count", &mut self.count),
                ("Length", &mut self.length),
                ("Thickness", &mut self.width),
                ("Recess", &mut self.recess),
                ("Rotation", &mut self.turn),
                ("Sweep", &mut self.sweep),
            ] {
                field(ui, label, s);
            }
        }
    }
    fn wall(&mut self, unit: &str) -> Option<BossWall<'_>> {
        if !self.enabled {
            return None;
        }
        for v in [
            &mut self.diameter,
            &mut self.clearance,
            &mut self.bore,
            &mut self.depth,
            &mut self.major,
            &mut self.shoulder,
            &mut self.length,
            &mut self.width,
            &mut self.recess,
        ] {
            *v = measure(v, unit);
        }
        for v in [
            &mut self.angle,
            &mut self.turn,
            &mut self.sweep,
            &mut self.draft.shank,
            &mut self.draft.pilot,
            &mut self.draft.seat,
        ] {
            *v = measure(v, "deg");
        }
        let (end, seat) = if self.drill {
            let end = match self.stop {
                Stop::Through => PilotEnd::Through,
                Stop::Wall => PilotEnd::Wall(&self.depth),
                Stop::Depth => PilotEnd::Depth(&self.depth),
            };
            let seat = match self.seat {
                Seat::Plain => HoleEntry::Simple,
                Seat::Flat => HoleEntry::Counterbore {
                    diameter: &self.major,
                    depth: &self.shoulder,
                },
                Seat::Cone => HoleEntry::Countersink {
                    diameter: &self.major,
                    angle: &self.angle,
                },
            };
            (end, seat)
        } else {
            (PilotEnd::Through, HoleEntry::Simple)
        };
        fn expression(s: &str) -> Option<&str> {
            (!s.trim().is_empty()).then_some(s)
        }
        Some(BossWall {
            draft: BossDraft {
                shank: expression(&self.draft.shank),
                pilot: expression(&self.draft.pilot),
                seat: expression(&self.draft.seat),
            },
            diameter: &self.diameter,
            clearance: &self.clearance,
            hole: self.drill.then_some(self.bore.as_str()),
            end,
            seat,
            ribs: self.reinforce.then_some(BossWebs {
                count: &self.count,
                length: &self.length,
                thickness: &self.width,
                offset: &self.recess,
                rotation: &self.turn,
                sweep: &self.sweep,
            }),
        })
    }
}
struct BossDialog {
    offset: String,
    flip: bool,
    sides: [Side; 2],
    tab: usize,
}
impl BossDialog {
    fn apply(
        &mut self,
        d: &mut Design,
        selected: &[(EntryKey, usize)],
        unit: &str,
    ) -> Result<(), String> {
        let (owner, ids) = positions(selected)?;
        let [first, second] = &mut self.sides;
        d.add_boss(
            owner,
            &ids,
            &measure(&self.offset, unit),
            self.flip,
            [first.wall(unit), second.wall(unit)],
        )
        .map(drop)
        .map_err(|e| e.message().to_owned())
    }
    fn rows(&mut self, ui: &mut egui::Ui, count: usize) {
        ui.label("Sketch points");
        ui.label(count.to_string());
        ui.end_row();
        field(ui, "Offset", &mut self.offset);
        ui.label("Flip direction");
        ui.checkbox(&mut self.flip, "");
        ui.end_row();
        ui.label("Sides");
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.tab, 0, "Head");
            ui.selectable_value(&mut self.tab, 1, "Receiver");
        });
        ui.end_row();
        let side = &mut self.sides[self.tab];
        ui.label("Create");
        ui.checkbox(&mut side.enabled, "");
        ui.end_row();
        if side.enabled {
            side.form(ui, self.tab == 1);
        }
    }
}
const REST: &str = "FusionRestCommand";
const LIP: &str = "FusionLipCommand";
const SNAP: &str = "FusionSnapFitCommand";

const MANAGE: &str = "FusionManagePlasticRuleCommand";
const ASSIGN: &str = "FusionAssignPlasticRuleCommand";
#[derive(Clone, Copy, PartialEq, Eq)]
enum RuleAction {
    Assign,
    Edit,
    CopyToDesign,
    CopyToProfile,
    Delete,
    SetDefault,
}

struct Choice {
    name: String,
    rule: PlasticRule,
    id: Option<u64>,
}
struct Presets {
    manage: bool,
    options: Vec<Choice>,
    at: usize,
    library: PlasticRules,
    action: RuleAction,
    name: String,
    low: String,
    high: String,
    draft: String,
}
fn mm(value: f64) -> String {
    format!("{} mm", value * 10.)
}
fn angle(radians: f64) -> String {
    format!("{} deg", radians.to_degrees())
}
impl Presets {
    fn open(d: &Design, library: PlasticRules, manage: bool) -> Result<Self, String> {
        let local = d.plastic_rules().map_err(|e| e.message().to_owned())?;
        let active = d
            .active_plastic_rule(d.active_component())
            .map_err(|e| e.message().to_owned())?;
        let mut options = Vec::new();
        for i in 0..local.collection().count() {
            if let Some(rule) = local.collection().item(i) {
                options.push(Choice {
                    name: format!("Design · {}", rule.name()),
                    id: local.serial(i),
                    rule,
                });
            }
        }
        for i in 0..library.count() {
            if let Some(rule) = library.item(i) {
                options.push(Choice {
                    name: format!("Library · {}", rule.name()),
                    id: None,
                    rule,
                });
            }
        }
        let at = options
            .iter()
            .position(|c| c.id.is_some() && c.id == active)
            .or_else(|| {
                options
                    .iter()
                    .position(|c| c.id.is_none() && c.rule.is_default().unwrap_or(false))
            })
            .or_else(|| (!options.is_empty()).then_some(0))
            .ok_or("No plastic definitions available")?;
        let mut dialog = Self {
            manage,
            options,
            library,
            at,
            action: RuleAction::Assign,
            name: String::new(),
            low: String::new(),
            high: String::new(),
            draft: String::new(),
        };
        dialog.select(at);
        Ok(dialog)
    }
    fn select(&mut self, index: usize) {
        self.at = index;
        let item = &self.options[index];
        self.name = item.rule.name();
        self.low = mm(item.rule.minimum_thickness());
        self.high = mm(item.rule.maximum_thickness());
        self.draft = angle(item.rule.minimum_draft_angle());
        self.action = if self.manage {
            if item.id.is_none() {
                RuleAction::CopyToDesign
            } else {
                RuleAction::Edit
            }
        } else {
            RuleAction::Assign
        };
    }
    fn rows(&mut self, ui: &mut egui::Ui) {
        let mut at = self.at;
        ui.label("Rule");
        egui::ComboBox::from_id_salt("plastic-rule")
            .selected_text(&self.options[at].name)
            .show_ui(ui, |ui| {
                for (i, item) in self.options.iter().enumerate() {
                    ui.selectable_value(&mut at, i, &item.name);
                }
            });
        ui.end_row();
        if at != self.at {
            self.select(at);
        }
        let entry = &self.options[at];
        let rule = &entry.rule;
        if self.manage {
            ui.label("Operation");
            let op = |a| match a {
                RuleAction::Edit => "Edit",
                RuleAction::Delete => "Delete",
                RuleAction::CopyToDesign => "Copy to design",
                RuleAction::CopyToProfile => "Copy to library",
                RuleAction::SetDefault => "Set default",
                RuleAction::Assign => "Assign",
            };
            egui::ComboBox::from_id_salt(MANAGE)
                .selected_text(op(self.action))
                .show_ui(ui, |ui| {
                    for a in [
                        RuleAction::Edit,
                        RuleAction::CopyToDesign,
                        RuleAction::CopyToProfile,
                        RuleAction::SetDefault,
                        RuleAction::Delete,
                    ] {
                        if a != RuleAction::SetDefault || entry.id.is_none() {
                            ui.selectable_value(&mut self.action, a, op(a));
                        }
                    }
                });
            ui.end_row();
            if matches!(
                self.action,
                RuleAction::Edit | RuleAction::CopyToDesign | RuleAction::CopyToProfile
            ) {
                field(ui, "Name", &mut self.name);
            }
            if self.action == RuleAction::Edit {
                field(ui, "Minimum thickness", &mut self.low);
                field(ui, "Maximum thickness", &mut self.high);
                field(ui, "Minimum draft angle", &mut self.draft);
            }
        }
        if let Some(material) = rule.material() {
            ui.label("Material");
            ui.label(material.name);
            ui.end_row();
        }
        for (label, v) in [
            ("Thickness", rule.thickness()),
            ("Draft angle", rule.draft_angle()),
            ("Nominal radius", rule.nominal_radius()),
            ("Clearance", rule.clearance()),
        ] {
            ui.label(label);
            ui.label(v.expression());
            ui.end_row();
        }
    }

    fn apply(&self, d: &mut Design, unit: &str) -> Result<(), String> {
        let component = d.active_component();
        let record = &self.options[self.at];
        let rule = &record.rule;
        if !rule.is_valid() {
            return Err("Rule has been deleted".into());
        }
        let error = |e: cw_design::DesignError| e.message().to_owned();
        let kernel = |e: cw_design::plastic_rules::SheetMetalError| e.message();
        if self.name.trim().is_empty() || self.name.contains(char::is_control) {
            return Err("Enter a rule name".into());
        }
        match self.action {
            RuleAction::Assign => match record.id {
                None => d
                    .import_plastic_preset(component, rule)
                    .map(drop)
                    .map_err(error),
                Some(id) => d.assign_plastic_rule(component, id).map_err(error),
            },
            RuleAction::CopyToDesign => d
                .copy_plastic_rule(rule, &self.name)
                .map(drop)
                .map_err(error),
            RuleAction::CopyToProfile => self
                .library
                .add_by_copy(Some(rule), &self.name)
                .map(drop)
                .map_err(kernel),
            RuleAction::SetDefault => rule.set_is_default(true).map_err(kernel),
            RuleAction::Delete => match record.id {
                Some(id) => d
                    .edit_plastic_rule(id, |r| r.delete_me().map(drop))
                    .map_err(error),
                None => rule.delete_me().map(drop).map_err(kernel),
            },
            RuleAction::Edit => {
                let low = d
                    .evaluate_expression(&measure(&self.low, unit), "cm")
                    .map_err(error)?;
                let high = d
                    .evaluate_expression(&measure(&self.high, unit), "cm")
                    .map_err(error)?;
                let draft = d
                    .evaluate_expression(&measure(&self.draft, "deg"), "rad")
                    .map_err(error)?;
                if !low.is_finite()
                    || !high.is_finite()
                    || low <= 0.
                    || high <= low
                    || !draft.is_finite()
                {
                    return Err(
                        "Enter an ordered positive thickness range and a valid draft".into(),
                    );
                }
                let update = |r: &PlasticRule| {
                    if high <= r.minimum_thickness() {
                        r.set_minimum_thickness(low)?;
                        r.set_maximum_thickness(high)?;
                    } else {
                        r.set_maximum_thickness(high)?;
                        r.set_minimum_thickness(low)?;
                    }
                    r.set_minimum_draft_angle(draft)?;
                    if self.name != r.name() {
                        r.set_name(&self.name)?;
                    }
                    Ok(())
                };
                if let Some(id) = record.id {
                    d.edit_plastic_rule(id, update).map_err(error)
                } else {
                    update(rule).map_err(kernel)
                }
            }
        }
    }
}

pub(crate) struct PlasticDialog {
    document: DocId,
    form: Form,
}

enum Form {
    Rules(Box<Presets>),
    Boss(Box<BossDialog>),
    Rest([String; 6]),
    Lip {
        values: [String; 6],
        groove: bool,
        flip: bool,
    },
    Snap {
        style: SnapStyle,
        flip: bool,
        values: Vec<String>,
    },
}
struct Picks {
    sites: Vec<(EntryKey, usize)>,
    profiles: Vec<(EntryKey, usize)>,
    path: Vec<(EntryKey, usize)>,
    stock: Vec<usize>,
}
impl Picks {
    fn capture(shell: &Shell) -> Self {
        let mut stock = shell.selected_bodies();
        if stock.is_empty()
            && let Some(doc) = shell.app.documents.active()
        {
            let d = doc.design();
            let mut choices = d
                .solid_body_components()
                .into_iter()
                .enumerate()
                .filter_map(|(i, owner)| (owner == d.active_component()).then_some(i));
            if let Some(i) = choices.next()
                && choices.next().is_none()
            {
                stock.push(i);
            }
        }
        Self {
            sites: shell.selected_sketch_points(),
            profiles: shell.selected_profiles(),
            path: shell.selected_sketch_path(),
            stock,
        }
    }
    fn stock(&self) -> Result<usize, String> {
        match self.stock.as_slice() {
            [slot] => Ok(*slot),
            _ => Err("Select one target body or face".into()),
        }
    }
}
fn snap_values(style: SnapStyle) -> Vec<String> {
    let values: &[&str] = match style {
        SnapStyle::Cantilever => &[
            "0 deg", "30 mm", "10 mm", "10 mm", "5 mm", "3 mm", "6 mm", "2 mm", "2 mm", "90 deg",
            "45 deg",
        ],
        SnapStyle::Clip => &[
            "0 deg", "30 mm", "20 mm", "4 mm", "2 mm", "10 mm", "2.5 mm", "10 mm",
        ],
        SnapStyle::Catch => &["0 deg", "5 mm", "1 mm", "45 deg", "10 mm", "1 mm"],
        SnapStyle::Across => &["0 deg", "5 mm", "10 mm", "1 mm", "0 mm", "0 deg", "4 mm"],
        SnapStyle::Along => &[
            "0 deg", "30 mm", "3 mm", "6 mm", "2 mm", "1 mm", "12 mm", "1 mm", "1 mm",
        ],
    };
    values.iter().map(|s| (*s).to_owned()).collect()
}
fn selection_row(ui: &mut egui::Ui, label: &str, count: usize) {
    ui.label(label);
    ui.label(count.to_string());
    ui.end_row();
}
fn positions(selected: &[(EntryKey, usize)]) -> Result<(EntryKey, Vec<usize>), String> {
    let Some(&(owner, _)) = selected.first() else {
        return Err("Select sketch points or circle centers".into());
    };
    if selected.iter().any(|(k, _)| *k != owner) {
        return Err("Select points in one sketch".into());
    }
    Ok((owner, selected.iter().map(|&(_, id)| id).collect()))
}
fn flip_row(ui: &mut egui::Ui, flip: &mut bool) {
    ui.label("Flip direction");
    ui.checkbox(flip, "");
    ui.end_row();
}
impl Form {
    fn seed(&mut self, r: &PlasticRule) {
        let thickness = mm(r.thickness().value());
        let draft = angle(r.minimum_draft_angle().max(r.draft_angle().value()));
        match self {
            Self::Rest(v) => {
                v[1] = thickness.clone();
                v[2] = thickness;
                v[3] = draft.clone();
                v[4] = draft;
            }
            Self::Lip { values, .. } => {
                values[1] = mm(r.nominal_radius().value());
                values[2] = thickness;
                values[3] = draft.clone();
                values[4] = draft;
                values[5] = mm(r.clearance().value());
            }
            Self::Boss(dialog) => {
                for side in &mut dialog.sides {
                    side.width = mm(0.5 * r.thickness().value());
                }
            }
            Self::Snap { style, values, .. } => {
                for (&key, v) in style.roles().iter().zip(values) {
                    match key {
                        "WallThickness" => v.clone_from(&thickness),
                        "TipThickness" => *v = mm(r.thickness().value() * 0.75),
                        _ => (),
                    }
                }
            }
            Self::Rules(_) => (),
        }
    }
    fn command(&self) -> &'static str {
        match self {
            Self::Rules(settings) => {
                if settings.manage {
                    MANAGE
                } else {
                    ASSIGN
                }
            }
            Self::Boss(_) => BOSS,
            Self::Rest(_) => REST,
            Self::Lip { .. } => LIP,
            Self::Snap { .. } => SNAP,
        }
    }
    fn rows(&mut self, ui: &mut egui::Ui, p: &Picks) {
        if let Self::Rules(rules) = self {
            return rules.rows(ui);
        }
        if let Self::Boss(form) = self {
            return form.rows(ui, p.sites.len());
        }
        selection_row(ui, "Target body", p.stock.len());
        match self {
            Self::Rules(_) | Self::Boss(_) => unreachable!(),
            Self::Rest(values) => {
                selection_row(ui, "Profile", p.profiles.len());
                for (name, input) in [
                    "Height",
                    "Platform thickness",
                    "Wall thickness",
                    "Platform draft",
                    "Clearance draft",
                    "Offset",
                ]
                .into_iter()
                .zip(values)
                {
                    field(ui, name, input);
                }
            }
            Self::Lip {
                values,
                groove,
                flip,
            } => {
                selection_row(ui, "Sketch curves", p.path.len());
                ui.label("Groove");
                ui.checkbox(groove, "");
                ui.end_row();
                flip_row(ui, flip);
                for (label, input) in [
                    "Height",
                    "Width",
                    "Shoulder",
                    "Inside angle",
                    "Outside angle",
                    "Clearance",
                ]
                .into_iter()
                .zip(values)
                {
                    if label != "Clearance" || *groove {
                        field(ui, label, input);
                    }
                }
            }
            Self::Snap {
                style,
                flip,
                values,
            } => {
                selection_row(ui, "Sketch points", p.sites.len());
                flip_row(ui, flip);
                let old = *style;
                ui.label("Type");
                let name = |s| match s {
                    SnapStyle::Cantilever => "Cantilever",
                    SnapStyle::Clip => "Clip",
                    SnapStyle::Catch => "Catch",
                    SnapStyle::Across => "Perpendicular groove",
                    SnapStyle::Along => "Parallel groove",
                };
                egui::ComboBox::from_id_salt(SNAP)
                    .selected_text(name(*style))
                    .show_ui(ui, |ui| {
                        for variant in [
                            SnapStyle::Cantilever,
                            SnapStyle::Clip,
                            SnapStyle::Catch,
                            SnapStyle::Across,
                            SnapStyle::Along,
                        ] {
                            ui.selectable_value(style, variant, name(variant));
                        }
                    });
                ui.end_row();
                if old != *style {
                    *values = snap_values(*style);
                }
                for (role, input) in style.roles().iter().zip(values) {
                    let mut label = String::new();
                    for c in role.chars() {
                        if c.is_ascii_uppercase() && !label.is_empty() {
                            label.push(' ');
                        }
                        label.push(c);
                    }
                    field(ui, &label, input);
                }
            }
        }
    }
    fn apply(&mut self, d: &mut Design, p: &Picks, unit: &str) -> Result<(), String> {
        let result = match self {
            Self::Rules(rules) => return rules.apply(d, unit),
            Self::Boss(dialog) => return dialog.apply(d, &p.sites, unit),
            Self::Rest(fields) => {
                let &[(owner, i)] = p.profiles.as_slice() else {
                    return Err("Select a sketch profile".into());
                };
                let [h, t, w, a, b, o] = fields;
                d.add_rest(
                    p.stock()?,
                    owner,
                    i,
                    Landing {
                        height: &measure(h, unit),
                        thickness: &measure(t, unit),
                        wall: &measure(w, unit),
                        platform_draft: &measure(a, "deg"),
                        clearance_draft: &measure(b, "deg"),
                        offset: &measure(o, unit),
                    },
                )
            }
            Self::Lip {
                values,
                groove,
                flip,
            } => {
                let chain = match p.path.as_slice() {
                    [(owner, seed)] => d
                        .sketch_path(*owner, *seed, true)
                        .map_err(|e| e.message().to_owned())?
                        .into_iter()
                        .map(|i| (*owner, i))
                        .collect(),
                    other => other.to_vec(),
                };
                let [h, w, s, a, b, c] = values;
                let gap = measure(c, unit);
                d.add_lip(
                    p.stock()?,
                    &chain,
                    Rim {
                        height: &measure(h, unit),
                        width: &measure(w, unit),
                        shoulder: &measure(s, unit),
                        inside_angle: &measure(a, "deg"),
                        outside_angle: &measure(b, "deg"),
                        clearance: groove.then_some(gap.as_str()),
                        reverse: *flip,
                    },
                )
            }
            Self::Snap {
                style,
                flip,
                values,
            } => {
                let (owner, ids) = positions(&p.sites)?;
                let dims = style
                    .roles()
                    .iter()
                    .zip(values)
                    .map(|(key, v)| {
                        measure(
                            v,
                            if key.ends_with("Angle") || key.ends_with("Rotation") {
                                "deg"
                            } else {
                                unit
                            },
                        )
                    })
                    .collect::<Vec<_>>();
                let text = dims.iter().map(String::as_str).collect::<Vec<_>>();
                d.add_snap_fit(p.stock()?, owner, &ids, *style, *flip, &text)
            }
        };
        result.map(drop).map_err(|e| e.message().to_owned())
    }
}
impl PlasticDialog {
    pub(crate) fn uses_positions(&self) -> bool {
        matches!(self.form, Form::Boss(_) | Form::Snap { .. })
    }
}
/// Whether an id is one of the plastic part commands.
pub(crate) fn is_command(id: &str) -> bool {
    matches!(id, MANAGE | ASSIGN | BOSS | REST | LIP | SNAP)
}
impl Shell {
    /// Applies a plastic dialog to the selection; the selection clears when it succeeds.
    /// While a feature is being edited the dialog changes that feature.
    pub(crate) fn apply_plastic_dialog(
        &mut self,
        dialog: &mut PlasticDialog,
    ) -> Result<(), String> {
        let picks = Picks::capture(self);
        let unit = crate::grid_dialogs::active_unit(self).unit().to_string();
        let keep = self.kept_roles();
        let doc = self.app.documents.active_mut().ok_or("Open a design")?;
        doc.design_mut()
            .redefine_feature(&keep, |d| dialog.form.apply(d, &picks, &unit))?;
        doc.selection.clear();
        Ok(())
    }

    /// Opens the plastic dialog with the inputs of a plastic feature: the entities it was
    /// made from, or `None` for geometry that is not a plastic feature's.
    pub(crate) fn refill_plastic(
        &mut self,
        geometry: &cw_design::geometry::FeatureGeometry,
        inputs: &mut Inputs,
    ) -> Result<Option<Vec<Selection>>, String> {
        use cw_design::geometry::FeatureGeometry as G;
        let doc = self.app.documents.active().ok_or("Open a design")?;
        let document = doc.id();
        let sketch = |index| entry_of(doc.design(), index);
        let mut text = |role: &'static str| inputs.text(role).unwrap_or_default();
        let (form, picks) = match geometry {
            G::Boss {
                sketch: k,
                points,
                reverse,
            } => {
                let k = sketch(*k)?;
                let offset = text("BossOffset");
                let sides = [Side::of(inputs, 0), Side::of(inputs, 1)];
                (
                    Form::Boss(Box::new(BossDialog {
                        offset,
                        flip: *reverse,
                        sides,
                        tab: 0,
                    })),
                    points.iter().map(|p| point_pick(k, *p)).collect::<Vec<_>>(),
                )
            }
            G::Rest {
                body,
                sketch: k,
                profile,
            } => (
                Form::Rest(
                    [
                        "RestHeight",
                        "PlatformThickness",
                        "WallThickness",
                        "PlatformDraft",
                        "ClearanceDraft",
                        "RestOffset",
                    ]
                    .map(&mut text),
                ),
                vec![
                    body_pick(inputs.body(*body)?),
                    profile_pick(sketch(*k)?, *profile),
                ],
            ),
            G::Lip {
                body,
                path,
                groove,
                reverse,
            } => {
                let mut values = [
                    "LipHeight",
                    "LipWidth",
                    "Shoulder",
                    "LipInsideAngle",
                    "LipOutsideAngle",
                    "GrooveClearance",
                ]
                .map(&mut text);
                if values[5].is_empty() {
                    values[5] = "0.1 mm".into();
                }
                let mut picks = vec![body_pick(inputs.body(*body)?)];
                for (k, i) in path {
                    picks.push(curve_pick(sketch(*k)?, *i));
                }
                (
                    Form::Lip {
                        values,
                        groove: *groove,
                        flip: *reverse,
                    },
                    picks,
                )
            }
            G::SnapFit {
                body,
                sketch: k,
                points,
                style,
                reverse,
            } => {
                let values = style.roles().iter().map(|r| text(r)).collect();
                // The roles of the other styles go when the style changes.
                let mut picks = vec![body_pick(inputs.body(*body)?)];
                let k = sketch(*k)?;
                picks.extend(points.iter().map(|p| point_pick(k, *p)));
                (
                    Form::Snap {
                        style: *style,
                        flip: *reverse,
                        values,
                    },
                    picks,
                )
            }
            _ => return Ok(None),
        };
        self.plastic_dialog = Some(PlasticDialog { document, form });
        Ok(Some(picks))
    }

    pub(crate) fn run_plastic_command(&mut self, id: &str) -> bool {
        if !is_command(id) {
            return false;
        }
        let Some(doc) = self.app.documents.active() else {
            return true;
        };
        let d = doc.design();
        let mut form = match id {
            MANAGE | ASSIGN => {
                let library = match &self.services {
                    Some(host) => match host.manager.borrow().plastic_library(doc.name()) {
                        Ok(book) => book,
                        Err(e) => {
                            self.status = e;
                            return true;
                        }
                    },
                    None => PlasticRules::library(&PlasticRuleLibraryStore::new(), doc.name()),
                };
                match Presets::open(d, library, id == MANAGE) {
                    Ok(p) => Form::Rules(Box::new(p)),
                    Err(e) => {
                        self.status = e;
                        return true;
                    }
                }
            }
            BOSS => Form::Boss(Box::new(BossDialog {
                offset: "0 mm".into(),
                flip: false,
                sides: [Side::new(true), Side::new(false)],
                tab: 0,
            })),
            REST => {
                Form::Rest(["10 mm", "2 mm", "2 mm", "0 deg", "0 deg", "0 mm"].map(String::from))
            }
            LIP => Form::Lip {
                values: ["2 mm", "1 mm", "1 mm", "0 deg", "0 deg", "0.1 mm"].map(String::from),
                groove: false,
                flip: false,
            },
            SNAP => Form::Snap {
                style: SnapStyle::Cantilever,
                flip: false,
                values: snap_values(SnapStyle::Cantilever),
            },
            _ => return false,
        };
        if !matches!(form, Form::Rules(_))
            && let Ok(Some(key)) = d.active_plastic_rule(d.active_component())
            && let Ok(book) = d.plastic_rules()
            && let Some(definition) = book.get(key)
        {
            form.seed(&definition);
        }
        if !self.in_flat_pattern()
            && let Some(document) = self.app.documents.active_id()
        {
            self.plastic_dialog = Some(PlasticDialog { document, form });
        }
        true
    }
    pub(crate) fn plastic_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.plastic_dialog.take() else {
            return;
        };
        if self.app.documents.active_id() != Some(dialog.document)
            || ctx.input(|i| i.key_pressed(egui::Key::Escape))
        {
            return;
        }
        let picks = Picks::capture(self);
        let command = dialog.form.command();
        let title = crate::labels::label(command);
        let heading = self.dialog_heading(&title);
        let mut cancel = false;
        let mut accept = false;
        egui::Window::new(egui::RichText::new(heading).size(11.))
            .id(egui::Id::unique(command))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324., canvas.top() + 4.))
            .default_width(320.)
            .show(ctx, |ui| {
                ui.spacing_mut().text_edit_width = 150.;
                egui::Grid::new(command)
                    .num_columns(2)
                    .show(ui, |ui| dialog.form.rows(ui, &picks));
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    cancel = ui.button("Cancel").clicked();
                    accept = ui.button("OK").clicked();
                });
            });
        if cancel {
            return;
        }
        if accept {
            match self.apply_plastic_dialog(&mut dialog) {
                Ok(()) => return,
                Err(e) => self.status = format!("{title}: {e}"),
            }
        }
        self.plastic_dialog = Some(dialog);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{app::Application, selection::Selection};
    use cw_design::geometry::SketchPlane;

    #[test]
    fn active_component_preset_seeds_new_landings_and_can_be_managed_by_identity() {
        let mut shell = Shell::new(Application::start(None));
        assert!(shell.run_plastic_command(ASSIGN));
        let mut panel = shell.plastic_dialog.take().unwrap();
        let owner = shell
            .app
            .documents
            .active()
            .unwrap()
            .design()
            .active_component();
        let Form::Rules(presets) = &mut panel.form else {
            unreachable!()
        };
        presets.select(1);
        let expected = presets.options[1].rule.thickness().value();
        assert!(expected > 0.);
        let picks = Picks::capture(&shell);
        let d = shell.app.documents.active_mut().unwrap().design_mut();
        panel.form.apply(d, &picks, "mm").unwrap();
        let key = d.active_plastic_rule(owner).unwrap().unwrap();
        assert!(shell.run_plastic_command(REST));
        let Form::Rest(values) = shell.plastic_dialog.take().unwrap().form else {
            unreachable!()
        };
        let d = shell.app.documents.active().unwrap().design();
        assert!((d.evaluate_expression(&values[2], "cm").unwrap() - expected).abs() < 1e-7);
        assert!(shell.run_plastic_command(MANAGE));
        let mut panel = shell.plastic_dialog.take().unwrap();
        let Form::Rules(presets) = &mut panel.form else {
            unreachable!()
        };
        assert_eq!(presets.options[presets.at].id, Some(key));
        let d = shell.app.documents.active_mut().unwrap().design_mut();
        presets.name = "Housing".into();
        presets.low = "4 mm".into();
        presets.high = "3 mm".into();
        assert!(presets.apply(d, "mm").is_err());
        assert_ne!(
            d.component_plastic_rule(owner).unwrap().as_deref(),
            Some("Housing")
        );
        presets.low = "0.8 mm".into();
        presets.apply(d, "mm").unwrap();
        assert_eq!(
            d.component_plastic_rule(owner).unwrap().as_deref(),
            Some("Housing")
        );
        d.undo().unwrap();
        d.undo().unwrap();
        assert!(d.active_plastic_rule(owner).unwrap().is_none());
    }
    #[test]
    fn commands_apply_to_selected_profile_path_and_position() {
        let mut shell = Shell::new(Application::start(None));
        let d = shell.app.documents.active_mut().unwrap().design_mut();
        let mut plane = SketchPlane::XY;
        plane.origin[2] = -1.;
        let wall = d.add_sketch_on_frame(None, plane).unwrap();
        d.add_sketch_two_point_rectangle(wall, [-5., -3.], [5., 3.])
            .unwrap();
        d.add_extrude_simple(wall, 0, "1 cm", 3).unwrap();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [-2., -2.], [2., 2.])
            .unwrap();
        let path = d
            .add_sketch_line(sketch, [-2., -2.5, 0.], [2., -2.5, 0.])
            .unwrap();
        let p = d.add_sketch_point(sketch, [1., 1., 0.]).unwrap();
        let before = d.timeline_count().unwrap();
        for id in [REST, LIP, SNAP] {
            assert!(shell.run_plastic_command(id));
            let mut cmd = shell.plastic_dialog.take().unwrap();
            assert_eq!(cmd.form.command(), id);
            let mut picks = Picks::capture(&shell);
            let d = shell.app.documents.active_mut().unwrap().design_mut();
            assert!(cmd.form.apply(d, &picks, "mm").is_err());
            picks.profiles = vec![(sketch, 0)];
            picks.path = vec![(sketch, path)];
            picks.sites = vec![(sketch, p)];
            cmd.form.apply(d, &picks, "mm").unwrap();
            assert_eq!(d.timeline_count().unwrap(), before + 1);
            assert!(d.solid_bodies()[0].volume(1e-7).unwrap() > 60.);
            d.undo().unwrap();
        }
    }

    #[test]
    fn command_consumes_selected_sketch_points_with_active_lengths() {
        let mut shell = Shell::new(Application::start(None));
        assert!(shell.run_plastic_command(BOSS));
        let doc = shell.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let mut plane = SketchPlane::XY;
        plane.origin[2] = 2.;
        let plate = d.add_sketch_on_frame(None, plane).unwrap();
        d.add_sketch_two_point_rectangle(plate, [-5., -3.], [5., 3.])
            .unwrap();
        d.add_extrude_simple(plate, 0, "1 cm", 3).unwrap();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        let p = d.add_sketch_point(sketch, [1., 1., 0.]).unwrap();
        let (k, id, marker) = crate::modeling::plastic_positions(d)
            .into_iter()
            .find(|(k, id, _)| *k == sketch && *id == p)
            .unwrap();
        doc.selection
            .add(Selection::new(marker.entity.unwrap(), None));
        let picks = Picks::capture(&shell);
        assert_eq!(picks.sites, [(k, id)]);
        let mut cmd = shell.plastic_dialog.take().unwrap();
        let doc = shell.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let Form::Boss(form) = &mut cmd.form else {
            unreachable!()
        };
        form.sides[0].diameter = "10".into();
        cmd.form.apply(d, &picks, "mm").unwrap();
        let vol = d.solid_bodies()[0].volume(1e-7).unwrap();
        assert!((vol - 60. - std::f64::consts::FRAC_PI_2).abs() < 1e-6);
        d.undo().unwrap();
        let Form::Boss(form) = &mut cmd.form else {
            unreachable!()
        };
        form.sides[0].draft.shank = "3".into();
        cmd.form.apply(d, &picks, "mm").unwrap();
        let end = 0.5 + 2. * 3_f64.to_radians().tan();
        let goal = 60. + std::f64::consts::TAU * (0.25 + 0.5 * end + end * end) / 3.;
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - goal).abs() < 1e-6);
        d.undo().unwrap();
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - 60.).abs() < 1e-6);
    }
}
