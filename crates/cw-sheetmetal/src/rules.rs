//! §4 Sheet-metal rules: the two collections, the rules, the value objects with the §4.3
//! set-time checks, the built-in library (six materials with their fixed GUIDs) and the
//! fail-safe rule.
//!
//! Ownership model: a collection owns its rules (`Rc<RefCell<RuleData>>`); a [`SheetMetalRule`]
//! is a cloneable handle holding the rule data plus a weak back-reference to the owning
//! collection (design vs library, name uniqueness, the library default preference). A
//! [`SheetMetalRuleValue`] is a handle to one value of a rule plus the value's kind.
//!
//! A rule setter writes the rule only after every check passed, so a failed set changes
//! nothing; each write bumps a change counter (no API member reads it).
//!
//! `addByCopyFromALP` is not modelled: its checks run on a library item of the owning design
//! layer (`cw-f3d`), which this crate does not depend on (§4.1 marks the member hidden).

use std::cell::RefCell;
use std::path::{Path, PathBuf};
use std::rc::{Rc, Weak};

use cw_expr::{Variable, VariableKind, VariableResolver, VariableValues, evaluate_expression};
use cw_units::{ComplexUnit, SimpleUnit, UnitContext, UnitSystem};

use crate::enums::{
    BendReliefShapes, ThreeBendReliefShapes, TwoBendReliefPlacements, TwoBendReliefShapes,
    two_bend_placement_from_internal, two_bend_placement_to_internal,
};
use crate::error::{SheetMetalError, fmt6};
use crate::timeline::Timeline;
use crate::value::api;

/// The library has no rule at that index.
const BAD_LIBRARY_INDEX_MSG: &str = "the library has no rule at that index";
/// The design has no rule at that index.
const BAD_DESIGN_INDEX_MSG: &str = "the design has no rule at that index";
/// A rule of that name already exists.
const NAME_TAKEN_MSG: &str = "a rule of that name already exists";
/// A rule name cannot be empty.
const EMPTY_NAME_MSG: &str = "the rule could not be updated: its name cannot be blank";
/// The K factor must lie between 0 and 1.
const K_FACTOR_RANGE_MSG: &str = "the K factor must lie between 0 and 1";
/// Unknown bend relief shape.
const RELIEF_SHAPE_MSG: &str = "unknown bend relief shape";
/// Unknown two-bend corner relief shape.
const TWO_BEND_SHAPE_MSG: &str = "unknown two-bend corner relief shape";
/// Unknown two-bend corner relief placement.
const TWO_BEND_PLACEMENT_MSG: &str = "unknown two-bend corner relief placement";
/// A square two-bend corner relief sits only at the intersection or the vertex.
const SQUARE_PLACEMENT_MSG: &str =
    "a square two-bend corner relief sits only at the intersection or the vertex";
/// Unknown three-bend corner relief shape.
const THREE_BEND_SHAPE_MSG: &str = "unknown three-bend corner relief shape";
/// Only a library rule can be the default.
const DESIGN_DEFAULT_GET_MSG: &str = "only a library rule can be the default";
/// Only a library rule can be made the default.
const DESIGN_DEFAULT_SET_MSG: &str = "only a library rule can be made the default";
/// Only a design rule can be in use.
const LIBRARY_IS_USED_MSG: &str = "only a design rule can be in use";
/// The library default rule cannot be deleted.
const DELETE_DEFAULT_MSG: &str = "the library default rule cannot be deleted";
/// A rule a component uses cannot be deleted.
pub(crate) const DELETE_USED_MSG: &str = "a rule a component uses cannot be deleted";
/// The thickness cannot be given in terms of itself.
const THICKNESS_SELF_REFERENCE_MSG: &str = "the thickness cannot be given in terms of itself";
/// The expression does not evaluate to a length.
const INVALID_EXPRESSION_MSG: &str = "the expression does not evaluate to a length";
/// A round bend relief must be at least half as deep as it is wide.
const ROUND_RELIEF_MSG: &str = "a round bend relief must be at least half as deep as it is wide";

/// The internal failure of a rule whose collection is gone.
const NO_COLLECTION: &str = "the rule has no collection";

/// The eight length values of a rule (§4.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RuleValueKind {
    /// Thickness.
    Thickness,
    /// Inside bend radius.
    BendRadius,
    /// Bend relief width.
    ReliefWidth,
    /// Bend relief depth.
    ReliefDepth,
    /// Bend relief minimum remnant.
    ReliefRemnant,
    /// Two-bend corner relief size.
    TwoBendSize,
    /// Three-bend corner relief radius.
    ThreeBendRadius,
    /// Gap (miters, rips and seams).
    Gap,
}

impl RuleValueKind {
    /// Every kind, thickness first.
    const ALL: [Self; 8] = [
        Self::Thickness,
        Self::BendRadius,
        Self::ReliefWidth,
        Self::ReliefDepth,
        Self::ReliefRemnant,
        Self::TwoBendSize,
        Self::ThreeBendRadius,
        Self::Gap,
    ];

    /// The index of this kind in [`RuleData::values`].
    const fn index(self) -> usize {
        match self {
            Self::Thickness => 0,
            Self::BendRadius => 1,
            Self::ReliefWidth => 2,
            Self::ReliefDepth => 3,
            Self::ReliefRemnant => 4,
            Self::TwoBendSize => 5,
            Self::ThreeBendRadius => 6,
            Self::Gap => 7,
        }
    }
}

/// The name a bound failure gives each kind, and the kind's lower bound in cm (§4.3).
fn bound_of(kind: RuleValueKind) -> (&'static str, f64) {
    match kind {
        RuleValueKind::Thickness => ("thickness", 1e-6),
        RuleValueKind::BendRadius => ("bend radius", 0.001),
        RuleValueKind::ReliefWidth => ("bend relief width", 1e-5),
        RuleValueKind::ReliefDepth => ("bend relief depth", 0.0),
        RuleValueKind::ReliefRemnant => ("bend relief remnant", 0.0),
        RuleValueKind::TwoBendSize => ("two-bend corner relief size", 1e-5),
        RuleValueKind::ThreeBendRadius => ("three-bend corner relief radius", 1e-5),
        RuleValueKind::Gap => ("gap", 1e-5),
    }
}

/// The per-kind bound check of §4.3 step 3. Every value fails when it is **at or below**
/// its bound, except the bend radius, which also accepts values within 1e-6 of 0.001 (so
/// 0.001 cm itself is accepted).
fn check_bound(kind: RuleValueKind, value: f64) -> Result<(), SheetMetalError> {
    let (name, min) = bound_of(kind);
    let rejected = if kind == RuleValueKind::BendRadius {
        value <= min && (value - min).abs() > 1e-6
    } else {
        value <= min
    };
    if rejected {
        Err(SheetMetalError::ValueBelowMin { name, value, min })
    } else {
        Ok(())
    }
}

/// The default K factor of the linear unfold method (§4.2): the `kFactor`
/// getter returns it when the rule has no unfold-method record.
pub const DEFAULT_K_FACTOR: f64 = 0.44;
/// The spline factor stored with a newly created linear unfold method (§4.2).
pub const DEFAULT_SPLINE_FACTOR: f64 = 0.5;
/// The unfold-method `type` value of the linear K-factor method (§4.2 JSON: type 1 = linear).
pub const LINEAR_UNFOLD_METHOD: i32 = 1;

/// The unfold-method record of a rule (§4.2). The JSON keys are `type`, `kFactor`,
/// `splineFactor`; only the linear method is reachable, so the spline factor is stored but
/// never used.
#[derive(Clone, Debug, PartialEq)]
pub struct UnfoldMethod {
    /// The method type; 1 is the linear K-factor method.
    pub method_type: i32,
    /// The K factor (unitless).
    pub k_factor: f64,
    /// The spline factor (unitless), 0.5 for a rule created without a method record.
    pub spline_factor: f64,
}

/// The dependent-parameter check order of the thickness refresh:
/// gap, bend radius, relief depth, relief width, remnant, then the two corner-relief
/// sizes. The first violation short-circuits and its message becomes the report.
const REFRESH_CHECK_ORDER: [RuleValueKind; 7] = [
    RuleValueKind::Gap,
    RuleValueKind::BendRadius,
    RuleValueKind::ReliefDepth,
    RuleValueKind::ReliefWidth,
    RuleValueKind::ReliefRemnant,
    RuleValueKind::TwoBendSize,
    RuleValueKind::ThreeBendRadius,
];

/// Everything a rule stores. Cloning produces an independent copy (`addByCopy`, §4.1).
#[derive(Clone, Debug)]
struct RuleData {
    name: String,
    /// The display units, `"mm"` or `"in"`; fixed at creation (§4.2), stored as loaded.
    units: String,
    /// The fixed identity GUID of a built-in rule (§4.4); no API member exposes it.
    guid: Option<String>,
    /// The eight value expressions in [`RuleValueKind::index`] order.
    values: [String; 8],
    /// The value of each expression in cm, worked out when the expression was written;
    /// the `value` getter reads it without evaluating anything.
    cached: [f64; 8],
    relief_shape: BendReliefShapes,
    two_bend_shape: TwoBendReliefShapes,
    /// The two-bend placement as stored internally (Intersection 0, Tangent 1, Vertex 2);
    /// the rule stores shape and placement independently with no cross-check (§4.2).
    two_bend_placement: u8,
    three_bend_shape: ThreeBendReliefShapes,
    /// The unfold-method record; `None` makes the `kFactor` getter return [`DEFAULT_K_FACTOR`].
    unfold_method: Option<UnfoldMethod>,
    /// The components using the rule (§4.2 `isUsed`, `deleteMe`): one entry per
    /// rule binding that holds the rule; an entry whose binding is gone no longer counts.
    users: Vec<Weak<()>>,
    /// Set by `deleteMe`: the rule has left its collection.
    deleted: bool,
    /// Bumped by every successful rule setter in place of the change-identity refresh
    /// (§4.2); no API member exposes it.
    change_version: u64,
}

impl RuleData {
    fn new(name: &str, units: &str, thickness: &str) -> Self {
        Self {
            name: name.to_owned(),
            units: units.to_owned(),
            guid: None,
            values: [
                thickness.to_owned(),
                String::new(),
                String::new(),
                String::new(),
                String::new(),
                String::new(),
                String::new(),
                String::new(),
            ],
            cached: [0.0; 8],
            relief_shape: BendReliefShapes::Straight,
            two_bend_shape: TwoBendReliefShapes::TrimToBend,
            two_bend_placement: 0,
            three_bend_shape: ThreeBendReliefShapes::NoReplacement,
            unfold_method: None,
            users: Vec::new(),
            deleted: false,
            change_version: 0,
        }
    }

    /// Works out the value of every expression again after a write. An expression that
    /// does not evaluate keeps the value it had.
    fn refresh_cache(&mut self) {
        for kind in RuleValueKind::ALL {
            if let Ok(value) = evaluate(self, kind) {
                self.cached[kind.index()] = value;
            }
        }
    }
}

/// The evaluation scope of one rule: the `Thickness` variable (§4.3) and nothing else.
/// The name is case-sensitive; a lower-case `thickness` in an expression does not resolve
/// and fails the expression (§22.1).
struct RuleScope {
    thickness: f64,
}

const THICKNESS_VARIABLE_ID: u32 = 0;

impl VariableResolver for RuleScope {
    fn resolve(&self, name: &str) -> Option<Variable> {
        (name == "Thickness").then(|| Variable {
            id: THICKNESS_VARIABLE_ID,
            // A length; the internal unit is cm and the value below is in cm.
            kind: VariableKind::Number(ComplexUnit::simple(SimpleUnit::Meter)),
            configured: false,
            value: Some(self.thickness),
        })
    }
}

impl VariableValues for RuleScope {
    fn number(&self, id: u32) -> f64 {
        if id == THICKNESS_VARIABLE_ID {
            self.thickness
        } else {
            0.0
        }
    }
}

fn unit_context() -> UnitContext {
    // Bare numbers take the rule's units (the `units` argument of the evaluation), never the
    // context default; the context only anchors the internal unit (cm).
    UnitContext::for_system(UnitSystem::CentimeterGram)
}

/// Evaluates one value expression against an explicit thickness, in cm. The set-time checks
/// and the thickness refresh keep every stored expression evaluatable, so a failure here is
/// an internal inconsistency (code 2).
fn eval_with(text: &str, units: &str, thickness: f64) -> Result<f64, SheetMetalError> {
    let scope = RuleScope { thickness };
    // `evaluate_expression` returns the value in internal units (cm); bare numbers read in
    // `units` (the rule's `"mm"` / `"in"`), explicit units win.
    evaluate_expression(text, units, &unit_context(), &scope)
        .map_err(|_| SheetMetalError::InternalValidation("a stored rule value no longer evaluates"))
}

/// Evaluates a rule value expression against the rule's current thickness, in cm.
fn evaluate(rule: &RuleData, kind: RuleValueKind) -> Result<f64, SheetMetalError> {
    if kind == RuleValueKind::Thickness {
        // The thickness expression never references `Thickness` (§4.3 pre-rejection), so the
        // scope value is irrelevant here.
        return eval_with(&rule.values[0], &rule.units, 0.0);
    }
    let thickness = evaluate(rule, RuleValueKind::Thickness)?;
    eval_with(&rule.values[kind.index()], &rule.units, thickness)
}

/// Evaluates one value against an explicit thickness — the whole-rule Round check with a new
/// thickness already in the rule copy (§4.3 step 4).
fn evaluate_with(
    rule: &RuleData,
    kind: RuleValueKind,
    thickness: f64,
) -> Result<f64, SheetMetalError> {
    eval_with(&rule.values[kind.index()], &rule.units, thickness)
}

/// The shared value-set routine (§4.3), used by the `expression` setter and the `value`
/// setter alike.
fn set_rule_value(
    rule: &SheetMetalRule,
    kind: RuleValueKind,
    text: &str,
) -> Result<(), SheetMetalError> {
    // 1. The rule's collection must exist (code 2).
    if rule.collection.upgrade().is_none() {
        return Err(SheetMetalError::InternalValidation(NO_COLLECTION));
    }

    // Thickness self-reference pre-rejection: before evaluation, the text is longer than
    // eight characters and contains the word `Thickness` (§4.3 thickness row).
    if kind == RuleValueKind::Thickness && text.len() > 8 && text.contains("Thickness") {
        return Err(SheetMetalError::BadApi(THICKNESS_SELF_REFERENCE_MSG));
    }

    let mut data = rule.data.borrow_mut();

    // 2. Evaluate with the rule's units and the rule's current thickness.
    let thickness = {
        let scope = RuleScope {
            thickness: evaluate(&data, RuleValueKind::Thickness)?,
        };
        evaluate_expression(text, &data.units, &unit_context(), &scope)
            .map_err(|_| SheetMetalError::BadApi(INVALID_EXPRESSION_MSG))?
    };

    // 3. The per-kind lower bound on the evaluated value in cm.
    check_bound(kind, thickness)?;

    // 4. The thickness refresh (§4.3 thickness row) re-evaluates every dependent expression
    //    against the new thickness and re-checks each evaluated value against its bound,
    //    short-circuiting at the first violation, which fails the set and names that
    //    value. The refresh bounds are strict (`value < min` fails), unlike the at-or-below set-time check, and the bend radius additionally
    //    rejects values within 1e-6 of its 0.001 bound. On success the re-evaluated values are
    //    written back with the new thickness. A failure fails the call and changes nothing.
    if kind == RuleValueKind::Thickness {
        for &dependent in &REFRESH_CHECK_ORDER {
            let value = evaluate_with(&data, dependent, thickness)?;
            let (name, min) = bound_of(dependent);
            let below = if dependent == RuleValueKind::BendRadius {
                value < min || (value - min).abs() <= 1e-6
            } else {
                value < min
            };
            if below {
                return Err(SheetMetalError::ThicknessUpdateFailed(format!(
                    "the {name} would drop to {} cm, below its {} cm bound",
                    fmt6(value),
                    fmt6(min)
                )));
            }
        }
    }

    // 5. The whole-rule Round relief check (§4.3 step 5) runs for every kind after the
    //    kind-specific work — for a
    //    thickness set, after the refresh above. With the new value in the rule, a Round relief
    //    needs depth >= 0.5 * width (equality allowed), whichever value is being set. For a
    //    thickness set, the dependent values are evaluated against the **new** thickness (the
    //    copy carries it).
    if data.relief_shape == BendReliefShapes::Round {
        let scope_thickness = if kind == RuleValueKind::Thickness {
            thickness
        } else {
            evaluate(&data, RuleValueKind::Thickness)?
        };
        let width = if kind == RuleValueKind::ReliefWidth {
            thickness
        } else {
            evaluate_with(&data, RuleValueKind::ReliefWidth, scope_thickness)?
        };
        let depth = if kind == RuleValueKind::ReliefDepth {
            thickness
        } else {
            evaluate_with(&data, RuleValueKind::ReliefDepth, scope_thickness)?
        };
        if depth < 0.5 * width {
            return Err(SheetMetalError::BadApi(ROUND_RELIEF_MSG));
        }
    }

    // Commit: every check passed, so the value is written.
    data.values[kind.index()] = text.to_owned();
    data.refresh_cache();
    data.change_version += 1;
    Ok(())
}

/// What the owning collection is: the design's rules or the user's local library (§4.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollectionMode {
    /// `Design.designSheetMetalRules`.
    Design,
    /// `Design.librarySheetMetalRules`.
    Library,
}

#[derive(Debug)]
struct CollectionShared {
    mode: CollectionMode,
    /// The design's name for the `parentDesign` getter; `None` for the library (§4.2).
    design_name: Option<String>,
    rules: Vec<Rc<RefCell<RuleData>>>,
    /// The library default: a single preference string holding the rule **name** (§4.2).
    active_rule_name: Option<String>,
    /// The profile file a library is kept in, and the text last written to it.
    file: Option<(PathBuf, String)>,
}

impl CollectionShared {
    /// Writes the library to its profile file when it changed since the last write.
    fn persist(&mut self) -> Result<(), SheetMetalError> {
        let text = library_text(self);
        let Some((path, saved)) = &mut self.file else {
            return Ok(());
        };
        if *saved == text {
            return Ok(());
        }
        let partial = path.with_extension("partial");
        std::fs::write(&partial, &text)
            .and_then(|()| std::fs::rename(&partial, &*path))
            .map_err(|error| SheetMetalError::Storage(error.to_string()))?;
        *saved = text;
        Ok(())
    }
}

/// The first line of a rule-library profile file.
const LIBRARY_FILE_HEADER: &str = "caddywompus sheet-metal rule library 1";

/// The profile-file text of a library: the header, the default rule's name, then each rule
/// as `key value` lines between `rule` and `end`.
fn library_text(shared: &CollectionShared) -> String {
    use std::fmt::Write as _;
    let mut text = format!("{LIBRARY_FILE_HEADER}\n");
    let _ = writeln!(
        text,
        "default {}",
        shared.active_rule_name.as_deref().unwrap_or("")
    );
    for rule in &shared.rules {
        let rule = rule.borrow();
        let _ = writeln!(text, "rule\nname {}\nunits {}", rule.name, rule.units);
        if let Some(guid) = &rule.guid {
            let _ = writeln!(text, "guid {guid}");
        }
        for (index, value) in rule.values.iter().enumerate() {
            let _ = writeln!(text, "value{index} {value}");
        }
        let _ = writeln!(
            text,
            "relief {}\ntwo_bend {}\nplacement {}\nthree_bend {}",
            rule.relief_shape as i32,
            rule.two_bend_shape as i32,
            rule.two_bend_placement,
            rule.three_bend_shape as i32
        );
        if let Some(method) = &rule.unfold_method {
            let _ = writeln!(
                text,
                "unfold {} {:?} {:?}",
                method.method_type, method.k_factor, method.spline_factor
            );
        }
        text.push_str("end\n");
    }
    text
}

/// A library read from its profile file: the rules and the default name.
type ParsedLibrary = (Vec<Rc<RefCell<RuleData>>>, Option<String>);

/// Reads a library profile file's text: the rules and the default name.
fn parse_library(text: &str) -> Option<ParsedLibrary> {
    let mut lines = text.lines();
    if lines.next()? != LIBRARY_FILE_HEADER {
        return None;
    }
    let default = lines.next()?.strip_prefix("default ")?;
    let default = (!default.is_empty()).then(|| default.to_owned());
    let mut rules = Vec::new();
    while let Some(line) = lines.next() {
        if line != "rule" {
            return None;
        }
        let mut data = RuleData::new("", "", "");
        loop {
            let line = lines.next()?;
            if line == "end" {
                break;
            }
            let (key, value) = line.split_once(' ').unwrap_or((line, ""));
            match key {
                "name" => data.name = value.to_owned(),
                "units" => data.units = value.to_owned(),
                "guid" => data.guid = Some(value.to_owned()),
                "relief" => data.relief_shape = BendReliefShapes::from_i32(value.parse().ok()?)?,
                "two_bend" => {
                    data.two_bend_shape = TwoBendReliefShapes::from_i32(value.parse().ok()?)?;
                }
                "placement" => data.two_bend_placement = value.parse().ok()?,
                "three_bend" => {
                    data.three_bend_shape = ThreeBendReliefShapes::from_i32(value.parse().ok()?)?;
                }
                "unfold" => {
                    let mut parts = value.split(' ');
                    data.unfold_method = Some(UnfoldMethod {
                        method_type: parts.next()?.parse().ok()?,
                        k_factor: parts.next()?.parse().ok()?,
                        spline_factor: parts.next()?.parse().ok()?,
                    });
                }
                _ => {
                    let index: usize = key.strip_prefix("value")?.parse().ok()?;
                    *data.values.get_mut(index)? = value.to_owned();
                }
            }
        }
        if data.name.is_empty() || !matches!(data.units.as_str(), "mm" | "in") {
            return None;
        }
        data.refresh_cache();
        rules.push(Rc::new(RefCell::new(data)));
    }
    Some((rules, default))
}

/// A sheet-metal rule collection: `Design.designSheetMetalRules` or
/// `Design.librarySheetMetalRules` (§4.1).
#[derive(Clone, Debug)]
pub struct SheetMetalRules {
    shared: Rc<RefCell<CollectionShared>>,
}

/// The user's local rule library as stored (§4.1, §4.4): the rules and the active-rule
/// preference. Every collection opened on the same store with
/// [`SheetMetalRules::open_library`] reads and edits the same rules, so an edit made through
/// one opened collection — a rename, a value, a new default, a copy, a deletion — is there
/// when the library is opened again. A store opened on a profile file
/// ([`RuleLibraryStore::open`]) writes every change to that file, so the library and its
/// default survive the process. A new store holds the clean-profile state: the six built-in
/// rules with the first as the default (§4.4).
#[derive(Clone, Debug)]
pub struct RuleLibraryStore {
    shared: Rc<RefCell<CollectionShared>>,
}

impl Default for RuleLibraryStore {
    fn default() -> Self {
        Self::new()
    }
}

impl RuleLibraryStore {
    /// A store in the clean-profile state.
    #[must_use]
    pub fn new() -> Self {
        Self {
            shared: Rc::new(RefCell::new(CollectionShared {
                mode: CollectionMode::Library,
                design_name: None,
                rules: built_in_rules(),
                active_rule_name: Some(BUILT_IN_NAMES[0].to_owned()),
                file: None,
            })),
        }
    }

    /// The library kept in the profile file at `path`: the rules and the default as the
    /// file holds them, or the clean-profile state (written there) when there is no file
    /// yet. Every later change made through a collection opened on the store is written
    /// back to the file.
    ///
    /// # Errors
    /// [`SheetMetalError::Storage`] when the file cannot be read or written, or does not
    /// hold a rule library.
    pub fn open(path: &Path) -> Result<Self, SheetMetalError> {
        let store = Self::new();
        match std::fs::read_to_string(path) {
            Ok(text) => {
                let (rules, default) = parse_library(&text).ok_or_else(|| {
                    SheetMetalError::Storage(format!(
                        "{} does not hold a sheet-metal rule library",
                        path.display()
                    ))
                })?;
                let mut shared = store.shared.borrow_mut();
                shared.rules = rules;
                shared.active_rule_name = default;
                shared.file = Some((path.to_owned(), text));
            }
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
                let mut shared = store.shared.borrow_mut();
                shared.file = Some((path.to_owned(), String::new()));
                shared.persist()?;
            }
            Err(error) => return Err(SheetMetalError::Storage(error.to_string())),
        }
        Ok(store)
    }
}

impl SheetMetalRules {
    /// Whether two handles refer to the same live collection.
    #[must_use]
    pub fn same_collection(&self, other: &Self) -> bool {
        Rc::ptr_eq(&self.shared, &other.shared)
    }

    /// Restore a document-owned rule collection without opening a user profile.
    ///
    /// # Errors
    /// Invalid rule data or a library preference inside a design.
    pub fn restore_design(name: &str, text: &str) -> Result<Self, SheetMetalError> {
        let Some((rules, None)) = parse_library(text) else {
            return Err(SheetMetalError::Storage("invalid document rules".into()));
        };
        let collection = Self::design(name);
        collection.shared.borrow_mut().rules = rules;
        Ok(collection)
    }

    /// Capture all rule expressions, units, relief settings and unfold methods.
    ///
    /// # Errors
    /// Profile libraries have their own storage. A line break in a field
    /// cannot be represented in this record format.
    pub fn design_record(&self) -> Result<String, SheetMetalError> {
        let shared = self.shared.borrow();
        if shared.file.is_some()
            || shared.design_name.is_none()
            || shared.rules.iter().any(|r| {
                let data = r.borrow();
                data.name.is_empty()
                    || data.name.contains(['\r', '\n'])
                    || data.values.iter().any(|expr| expr.contains(['\r', '\n']))
            })
        {
            return Err(SheetMetalError::Storage("invalid document rule".into()));
        }
        Ok(library_text(&shared))
    }

    /// An empty design collection named `design_name` (the name feeds `parentDesign`).
    #[must_use]
    pub fn design(design_name: &str) -> Self {
        Self {
            shared: Rc::new(RefCell::new(CollectionShared {
                mode: CollectionMode::Design,
                design_name: Some(design_name.to_owned()),
                rules: Vec::new(),
                active_rule_name: None,
                file: None,
            })),
        }
    }

    /// The local rule library with the six built-in rules (§4.4) in file order, opened on a
    /// fresh store. The clean-profile end state is modelled directly: the active-rule
    /// preference names the first built-in rule (§4.4).
    #[must_use]
    pub fn library() -> Self {
        Self::open_library(&RuleLibraryStore::new())
    }

    /// The local rule library opened on `store`: the rules and the default as the store
    /// holds them, including every edit made through an earlier opening.
    #[must_use]
    pub fn open_library(store: &RuleLibraryStore) -> Self {
        Self {
            shared: Rc::clone(&store.shared),
        }
    }

    /// Which collection this is.
    #[must_use]
    pub fn mode(&self) -> CollectionMode {
        self.shared.borrow().mode
    }

    /// `count` (§4.1).
    #[must_use]
    pub fn count(&self) -> usize {
        self.shared.borrow().rules.len()
    }

    /// `item(index)` (§4.1): 0-based; null with last error 3 when out of range, with one
    /// message for the library collection and another for a design collection (§1.10).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<SheetMetalRule> {
        api(|| {
            let shared = self.shared.borrow();
            if index >= shared.rules.len() {
                return Err(if shared.mode == CollectionMode::Library {
                    SheetMetalError::BadApi(BAD_LIBRARY_INDEX_MSG)
                } else {
                    SheetMetalError::BadApi(BAD_DESIGN_INDEX_MSG)
                });
            }
            Ok(self.handle(shared.rules[index].clone()))
        })
        .ok()
    }

    /// `itemByName(name)` (§4.1): exact match against the displayed name; null when nothing
    /// matches, with no error recorded (§22.1: a lower-case lookup of a mixed-case name
    /// gives null and 0). The Rust signature cannot carry a null name, and an empty string
    /// finds nothing (§1.10).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<SheetMetalRule> {
        let shared = self.shared.borrow();
        let found = shared
            .rules
            .iter()
            .find(|rule| rule.borrow().name == name)
            .cloned();
        found.map(|data| self.handle(data))
    }

    /// `addByCopy(existingSheetMetalRule, name)` (§4.1): copies an existing rule (library or
    /// design) into **this** collection under `name`, independent of the source (the
    /// same values, expressions, shapes and units). Fails when the name is taken
    /// (`NAME_TAKEN_MSG`, code 3); there is no empty-name check at this
    /// layer (§1.10). A source rule deleted from its collection fails with the
    /// deleted-object error first.
    pub fn add_by_copy(
        &self,
        source: &SheetMetalRule,
        name: &str,
    ) -> Result<SheetMetalRule, SheetMetalError> {
        api(|| {
            if source.data.borrow().deleted {
                return Err(SheetMetalError::Deleted);
            }
            let mut shared = self.shared.borrow_mut();
            if shared.rules.iter().any(|rule| rule.borrow().name == name) {
                return Err(SheetMetalError::BadApi(NAME_TAKEN_MSG));
            }
            let mut copy = source.data.borrow().clone();
            copy.users.clear();
            copy.name = name.to_owned();
            copy.change_version += 1;
            let data = Rc::new(RefCell::new(copy));
            shared.rules.push(Rc::clone(&data));
            shared.persist()?;
            Ok(self.handle(data))
        })
    }

    /// `getUniqueDesignRuleName` (§4.4): the base name unchanged when no rule of this
    /// collection has it, otherwise `<base>(1)`, `<base>(2)`, ... — no space before the
    /// parenthesis.
    #[must_use]
    pub fn unique_design_rule_name(&self, base: &str) -> String {
        let shared = self.shared.borrow();
        let taken = |name: &str| shared.rules.iter().any(|rule| rule.borrow().name == name);
        if !taken(base) {
            return base.to_owned();
        }
        let mut counter = 1u32;
        loop {
            let candidate = format!("{base}({counter})");
            if !taken(&candidate) {
                return candidate;
            }
            counter += 1;
        }
    }

    /// The library default rule (§4.4 `defaultRule`: the stored rule; the pending Preferences
    /// dialog edit has no model here). `None` for a design collection and for a library whose
    /// active name is stale or empty.
    #[must_use]
    pub fn default_rule(&self) -> Option<SheetMetalRule> {
        let shared = self.shared.borrow();
        if shared.mode != CollectionMode::Library {
            return None;
        }
        let name = shared.active_rule_name.as_deref()?;
        shared
            .rules
            .iter()
            .find(|rule| rule.borrow().name == name)
            .cloned()
            .map(|data| self.handle(data))
    }

    /// The active-rule name of a library collection (the preference slot, §4.2).
    #[must_use]
    pub fn active_rule_name(&self) -> Option<String> {
        let shared = self.shared.borrow();
        (shared.mode == CollectionMode::Library)
            .then(|| shared.active_rule_name.clone())
            .flatten()
    }

    fn handle(&self, data: Rc<RefCell<RuleData>>) -> SheetMetalRule {
        SheetMetalRule {
            data,
            collection: Rc::downgrade(&self.shared),
        }
    }
}

/// A sheet-metal rule (§4.2). Cloneable handle into the owning collection.
#[derive(Clone, Debug)]
pub struct SheetMetalRule {
    data: Rc<RefCell<RuleData>>,
    collection: Weak<RefCell<CollectionShared>>,
}

impl SheetMetalRule {
    /// Handles to a renamed definition keep referring to the same data.
    #[must_use]
    pub fn same_rule(&self, other: &Self) -> bool {
        Rc::ptr_eq(&self.data, &other.data)
    }
    /// Deleted handles remain invalid even if a new rule reuses the name.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        !self.data.borrow().deleted
    }

    /// The API boundary of a rule member: a rule deleted from its collection fails with
    /// the deleted-object error before the member runs, so a stale handle cannot edit the
    /// detached rule; after a member that succeeds, a library kept in a profile file is
    /// written back when it changed.
    fn api<R>(
        &self,
        member: impl FnOnce() -> Result<R, SheetMetalError>,
    ) -> Result<R, SheetMetalError> {
        api(|| {
            if self.data.borrow().deleted {
                return Err(SheetMetalError::Deleted);
            }
            let result = member()?;
            if let Some(shared) = self.collection.upgrade() {
                shared.borrow_mut().persist()?;
            }
            Ok(result)
        })
    }

    /// The fail-safe rule (§4.4): equals the first built-in rule — the same name
    /// and GUID, mild steel, thickness `2.50 mm`, Straight relief, and so on. Built when the
    /// library cannot supply a rule; detached from any collection here.
    #[must_use]
    pub fn fail_safe() -> Self {
        let mut data = built_in_rules()
            .into_iter()
            .next()
            .expect("the built-in library is never empty")
            .borrow()
            .clone();
        data.change_version = 0;
        Self {
            data: Rc::new(RefCell::new(data)),
            collection: Weak::new(),
        }
    }

    /// `name` (§4.2).
    #[must_use]
    pub fn name(&self) -> String {
        self.data.borrow().name.clone()
    }

    /// `name` setter (§4.2, §1.10). The checks run in this order: a name already used by
    /// **any** rule of the owning collection, itself included, fails with
    /// `NAME_TAKEN_MSG` (code 3; renaming a rule to its own name fails too); then the rule
    /// update runs, and a name that is empty or made only of spaces cannot be stored, so
    /// the update fails with `EMPTY_NAME_MSG` (code 3) and the name is kept. A name with
    /// spaces around other text is stored as given. Renaming a rule never moves the
    /// library default: the default is kept by **name**, so after renaming the default
    /// rule `defaultRule` reads None.
    ///
    /// # Errors
    /// Code 2 when the rule has no collection; code 3 for a duplicate or blank name.
    pub fn set_name(&self, name: &str) -> Result<(), SheetMetalError> {
        self.api(|| {
            let Some(shared) = self.collection.upgrade() else {
                return Err(SheetMetalError::InternalValidation(NO_COLLECTION));
            };
            let duplicate = shared
                .borrow()
                .rules
                .iter()
                .any(|rule| rule.borrow().name == name);
            if duplicate {
                return Err(SheetMetalError::BadApi(NAME_TAKEN_MSG));
            }
            if name.chars().all(|c| c == ' ') {
                return Err(SheetMetalError::BadApi(EMPTY_NAME_MSG));
            }
            let mut data = self.data.borrow_mut();
            data.name = name.to_owned();
            data.change_version += 1;
            Ok(())
        })
    }

    /// `units` (§4.2): the stored unit string, `"mm"` or `"in"`; fixed at creation, get-only.
    #[must_use]
    pub fn units(&self) -> String {
        self.data.borrow().units.clone()
    }

    /// `parentDesign` (§4.2): the owning design's name, or `None` for a library rule. The
    /// design layer's `Design` object is not a dependency of this crate, so the design is
    /// identified by the name its collection was created with.
    #[must_use]
    pub fn parent_design(&self) -> Option<String> {
        self.collection
            .upgrade()
            .and_then(|shared| shared.borrow().design_name.clone())
    }

    /// Whether this rule lives in the library collection.
    #[must_use]
    pub fn is_library(&self) -> bool {
        self.collection
            .upgrade()
            .is_none_or(|shared| shared.borrow().mode == CollectionMode::Library)
    }

    fn value(&self, kind: RuleValueKind) -> SheetMetalRuleValue {
        SheetMetalRuleValue {
            rule: self.clone(),
            kind,
        }
    }

    /// `thickness` (§4.2).
    #[must_use]
    pub fn thickness(&self) -> SheetMetalRuleValue {
        self.value(RuleValueKind::Thickness)
    }
    /// `bendRadius` (§4.2): the inside bend radius.
    #[must_use]
    pub fn bend_radius(&self) -> SheetMetalRuleValue {
        self.value(RuleValueKind::BendRadius)
    }
    /// `reliefWidth` (§4.2).
    #[must_use]
    pub fn relief_width(&self) -> SheetMetalRuleValue {
        self.value(RuleValueKind::ReliefWidth)
    }
    /// `reliefDepth` (§4.2).
    #[must_use]
    pub fn relief_depth(&self) -> SheetMetalRuleValue {
        self.value(RuleValueKind::ReliefDepth)
    }
    /// `reliefRemnant` (§4.2).
    #[must_use]
    pub fn relief_remnant(&self) -> SheetMetalRuleValue {
        self.value(RuleValueKind::ReliefRemnant)
    }
    /// `gap` (§4.2): the miter gap for miters, rips and seams (the built-in XML calls it
    /// `MiterGap`).
    #[must_use]
    pub fn gap(&self) -> SheetMetalRuleValue {
        self.value(RuleValueKind::Gap)
    }
    /// `twoBendReliefSize` (§4.2): used only when the shape is Round or Square.
    #[must_use]
    pub fn two_bend_relief_size(&self) -> SheetMetalRuleValue {
        self.value(RuleValueKind::TwoBendSize)
    }
    /// `threeBendReliefRadius` (§4.2): used only for `RoundWithRadiusThreeBendReliefShape`.
    #[must_use]
    pub fn three_bend_relief_radius(&self) -> SheetMetalRuleValue {
        self.value(RuleValueKind::ThreeBendRadius)
    }

    /// `kFactor` getter (§4.2): the unfold-method record's K, or [`DEFAULT_K_FACTOR`] (0.44)
    /// when the rule has no record.
    #[must_use]
    pub fn k_factor(&self) -> f64 {
        self.data
            .borrow()
            .unfold_method
            .as_ref()
            .map_or(DEFAULT_K_FACTOR, |method| method.k_factor)
    }

    /// `kFactor` setter (§4.2, §1.10): accepts exactly `0 <= x <= 1` (both ends included;
    /// NaN fails); setting K on a rule without a method record creates a linear method with
    /// that K and a spline factor of 0.5.
    pub fn set_k_factor(&self, value: f64) -> Result<(), SheetMetalError> {
        self.api(|| {
            if !(0.0..=1.0).contains(&value) {
                return Err(SheetMetalError::BadApi(K_FACTOR_RANGE_MSG));
            }
            let mut data = self.data.borrow_mut();
            match &mut data.unfold_method {
                Some(method) => method.k_factor = value,
                None => {
                    data.unfold_method = Some(UnfoldMethod {
                        method_type: LINEAR_UNFOLD_METHOD,
                        k_factor: value,
                        spline_factor: DEFAULT_SPLINE_FACTOR,
                    });
                }
            }
            data.change_version += 1;
            Ok(())
        })
    }

    /// The internal K setter: **no** range
    /// check; used by the compute layer, which enforces the range itself (§12.6,
    /// `FOLD_K_FACTOR_OUT_OF_RANGE`). Unused until the fold layer (§12) lands.
    #[allow(dead_code)]
    pub(crate) fn set_k_factor_internal(&self, value: f64) {
        let mut data = self.data.borrow_mut();
        match &mut data.unfold_method {
            Some(method) => method.k_factor = value,
            None => {
                data.unfold_method = Some(UnfoldMethod {
                    method_type: LINEAR_UNFOLD_METHOD,
                    k_factor: value,
                    spline_factor: DEFAULT_SPLINE_FACTOR,
                });
            }
        }
        data.change_version += 1;
    }

    /// The unfold-method record, when the rule has one (§4.2).
    #[must_use]
    pub fn unfold_method(&self) -> Option<UnfoldMethod> {
        self.data.borrow().unfold_method.clone()
    }

    /// `reliefShape` getter (§4.2).
    #[must_use]
    pub fn relief_shape(&self) -> BendReliefShapes {
        self.data.borrow().relief_shape
    }

    /// `reliefShape` setter (§4.2): the typed value is always in range; no relief
    /// cross-check runs here (the whole-rule Round check runs on value sets, §4.3).
    pub fn set_relief_shape(&self, shape: BendReliefShapes) -> Result<(), SheetMetalError> {
        self.api(|| {
            self.data.borrow_mut().relief_shape = shape;
            self.data.borrow_mut().change_version += 1;
            Ok(())
        })
    }

    /// The raw-layer `reliefShape` setter: an out-of-range enum value throws
    /// `RELIEF_SHAPE_MSG` (§1.10).
    pub fn set_relief_shape_i32(&self, value: i32) -> Result<(), SheetMetalError> {
        self.api(|| match BendReliefShapes::from_i32(value) {
            Some(shape) => self.set_relief_shape(shape),
            None => Err(SheetMetalError::BadApi(RELIEF_SHAPE_MSG)),
        })
    }

    /// `twoBendReliefShape` getter (§4.2).
    #[must_use]
    pub fn two_bend_relief_shape(&self) -> TwoBendReliefShapes {
        self.data.borrow().two_bend_shape
    }

    /// `twoBendReliefShape` setter (§4.2): maps the seven API shapes one to one. **No**
    /// side effect on the placement: the stored placement survives shape changes (§22.1
    /// geometry matrix, which supersedes §4.2's "shape setter resets placement to
    /// Intersection"); the getter masks it to `No` for other shapes.
    pub fn set_two_bend_relief_shape(
        &self,
        shape: TwoBendReliefShapes,
    ) -> Result<(), SheetMetalError> {
        self.api(|| {
            let mut data = self.data.borrow_mut();
            data.two_bend_shape = shape;
            data.change_version += 1;
            Ok(())
        })
    }

    /// The raw-layer `twoBendReliefShape` setter: an out-of-range enum value throws
    /// `TWO_BEND_SHAPE_MSG` (§1.10).
    pub fn set_two_bend_relief_shape_i32(&self, value: i32) -> Result<(), SheetMetalError> {
        self.api(|| match TwoBendReliefShapes::from_i32(value) {
            Some(shape) => self.set_two_bend_relief_shape(shape),
            None => Err(SheetMetalError::BadApi(TWO_BEND_SHAPE_MSG)),
        })
    }

    /// `twoBendReliefPlacement` getter (§4.2, §1.10): every shape other than
    /// Round and Square reads back `NoTwoBendReliefPlacement`; otherwise the stored 0, 1, 2
    /// map back to Intersection, Tangent, Vertex.
    #[must_use]
    pub fn two_bend_relief_placement(&self) -> TwoBendReliefPlacements {
        let data = self.data.borrow();
        match data.two_bend_shape {
            TwoBendReliefShapes::Round | TwoBendReliefShapes::Square => {
                two_bend_placement_from_internal(data.two_bend_placement)
            }
            _ => TwoBendReliefPlacements::No,
        }
    }

    /// `twoBendReliefPlacement` setter (§1.10): while the shape is Round,
    /// Intersection, Tangent and Vertex are accepted (stored internally 0, 1, 2) and `No`
    /// throws `TWO_BEND_PLACEMENT_MSG`; while Square, only Intersection and
    /// Vertex are accepted and Tangent or `No` throws the Square-specific message; any other
    /// integer (negative, or above 3) is rejected the same way for Round and for Square. For
    /// any other shape the call does nothing and returns true.
    pub fn set_two_bend_relief_placement(
        &self,
        placement: TwoBendReliefPlacements,
    ) -> Result<(), SheetMetalError> {
        self.api(|| self.set_two_bend_relief_placement_i32(placement as i32))
    }

    /// The raw-integer form of the `twoBendReliefPlacement` setter (§1.10).
    pub fn set_two_bend_relief_placement_i32(&self, value: i32) -> Result<(), SheetMetalError> {
        self.api(|| {
            let mut data = self.data.borrow_mut();
            match data.two_bend_shape {
                TwoBendReliefShapes::Round => match value {
                    1 => {
                        data.two_bend_placement =
                            two_bend_placement_to_internal(TwoBendReliefPlacements::Intersection)
                    }
                    2 => {
                        data.two_bend_placement =
                            two_bend_placement_to_internal(TwoBendReliefPlacements::Tangent)
                    }
                    3 => {
                        data.two_bend_placement =
                            two_bend_placement_to_internal(TwoBendReliefPlacements::Vertex)
                    }
                    _ => {
                        return Err(SheetMetalError::BadApi(TWO_BEND_PLACEMENT_MSG));
                    }
                },
                TwoBendReliefShapes::Square => match value {
                    1 => {
                        data.two_bend_placement =
                            two_bend_placement_to_internal(TwoBendReliefPlacements::Intersection)
                    }
                    3 => {
                        data.two_bend_placement =
                            two_bend_placement_to_internal(TwoBendReliefPlacements::Vertex)
                    }
                    _ => {
                        return Err(SheetMetalError::BadApi(SQUARE_PLACEMENT_MSG));
                    }
                },
                // Any other shape: the call is ignored and returns true (§1.10).
                _ => {}
            }
            data.change_version += 1;
            Ok(())
        })
    }

    /// `threeBendReliefShape` getter (§4.2).
    #[must_use]
    pub fn three_bend_relief_shape(&self) -> ThreeBendReliefShapes {
        self.data.borrow().three_bend_shape
    }

    /// `threeBendReliefShape` setter (§4.2).
    pub fn set_three_bend_relief_shape(
        &self,
        shape: ThreeBendReliefShapes,
    ) -> Result<(), SheetMetalError> {
        self.api(|| {
            self.data.borrow_mut().three_bend_shape = shape;
            self.data.borrow_mut().change_version += 1;
            Ok(())
        })
    }

    /// The raw-layer `threeBendReliefShape` setter: an out-of-range enum value throws
    /// `THREE_BEND_SHAPE_MSG` (§1.10).
    pub fn set_three_bend_relief_shape_i32(&self, value: i32) -> Result<(), SheetMetalError> {
        self.api(|| match ThreeBendReliefShapes::from_i32(value) {
            Some(shape) => self.set_three_bend_relief_shape(shape),
            None => Err(SheetMetalError::BadApi(THREE_BEND_SHAPE_MSG)),
        })
    }

    /// `isDefault` getter (§4.2, §1.10): library rules only — true when this rule's
    /// name is the active-rule preference; on a design rule it throws
    /// `DESIGN_DEFAULT_GET_MSG` (code 3).
    pub fn is_default(&self) -> Result<bool, SheetMetalError> {
        self.api(|| {
            let Some(shared) = self.collection.upgrade() else {
                return Err(SheetMetalError::InternalValidation(NO_COLLECTION));
            };
            if shared.borrow().mode != CollectionMode::Library {
                return Err(SheetMetalError::BadApi(DESIGN_DEFAULT_GET_MSG));
            }
            let name = self.data.borrow().name.clone();
            Ok(shared.borrow().active_rule_name.as_deref() == Some(name.as_str()))
        })
    }

    /// `isDefault(value)` setter (§4.2, §1.10): library rules only; on a design rule it
    /// throws `DESIGN_DEFAULT_SET_MSG` (code 3). The boolean is
    /// **ignored**: the setter looks this rule up by exact name among all library rules and
    /// writes its name into the single preference slot (so setting a new default clears the
    /// previous one). It returns false when no library rule carries the name (a rule
    /// deleted from the library).
    pub fn set_is_default(&self, _value: bool) -> Result<bool, SheetMetalError> {
        self.api(|| {
            let Some(shared) = self.collection.upgrade() else {
                return Err(SheetMetalError::InternalValidation(NO_COLLECTION));
            };
            if shared.borrow().mode != CollectionMode::Library {
                return Err(SheetMetalError::BadApi(DESIGN_DEFAULT_SET_MSG));
            }
            let name = self.data.borrow().name.clone();
            let mut shared = shared.borrow_mut();
            let found = shared.rules.iter().any(|rule| rule.borrow().name == name);
            if !found {
                return Ok(false);
            }
            shared.active_rule_name = Some(name);
            Ok(true)
        })
    }

    /// `isUsed` getter (§4.2, §1.10): design rules only — true while some component uses the
    /// rule (a feature collection holds it as its active rule, its rule binding); on a library rule it throws
    /// `LIBRARY_IS_USED_MSG` (code 3, §1.10 supersedes the
    /// "expected: false" of §4.2).
    pub fn is_used(&self) -> Result<bool, SheetMetalError> {
        self.api(|| {
            let Some(shared) = self.collection.upgrade() else {
                return Err(SheetMetalError::InternalValidation(NO_COLLECTION));
            };
            if shared.borrow().mode == CollectionMode::Library {
                return Err(SheetMetalError::BadApi(LIBRARY_IS_USED_MSG));
            }
            Ok(self.in_use())
        })
    }

    /// Whether some component's rule binding holds the rule.
    fn in_use(&self) -> bool {
        self.data
            .borrow()
            .users
            .iter()
            .any(|user| user.strong_count() > 0)
    }

    /// `deleteMe` (§4.2, §1.10): removes the rule from its collection. Fails for the library
    /// default (`DELETE_DEFAULT_MSG`) and for a design rule a
    /// component uses (`DELETE_USED_MSG`),
    /// both code 3.
    pub fn delete_me(&self) -> Result<(), SheetMetalError> {
        self.api(|| {
            let Some(shared) = self.collection.upgrade() else {
                return Err(SheetMetalError::InternalValidation(NO_COLLECTION));
            };
            let name = self.data.borrow().name.clone();
            {
                let shared = shared.borrow();
                if shared.mode == CollectionMode::Library {
                    if shared.active_rule_name.as_deref() == Some(name.as_str()) {
                        return Err(SheetMetalError::BadApi(DELETE_DEFAULT_MSG));
                    }
                } else if self.in_use() {
                    return Err(SheetMetalError::BadApi(DELETE_USED_MSG));
                }
            }
            let mut shared = shared.borrow_mut();
            shared.rules.retain(|rule| !Rc::ptr_eq(rule, &self.data));
            self.data.borrow_mut().deleted = true;
            Ok(())
        })
    }

    /// The stored identity GUID of a built-in rule (§4.4); `None` for design rules and
    /// copies. No API member exposes it; kept so rules map correctly in imported files.
    #[must_use]
    pub fn guid(&self) -> Option<String> {
        self.data.borrow().guid.clone()
    }
}

/// A sheet-metal rule value (§4.3): one of the eight length values of a rule, edited through
/// `expression` or `value`.
#[derive(Debug)]
pub struct SheetMetalRuleValue {
    rule: SheetMetalRule,
    kind: RuleValueKind,
}

impl SheetMetalRuleValue {
    /// The kind bit of this value (§4.3).
    #[must_use]
    pub fn kind(&self) -> RuleValueKind {
        self.kind
    }

    /// The owning rule.
    #[must_use]
    pub fn rule(&self) -> &SheetMetalRule {
        &self.rule
    }

    /// `expression` getter (§4.3): the expression text, which may reference `Thickness` and
    /// may carry length units (`Thickness / 2 + 1 mm`).
    #[must_use]
    pub fn expression(&self) -> String {
        self.rule.data.borrow().values[self.kind.index()].clone()
    }

    /// `expression` setter (§4.3, §1.10): runs the shared set-time routine
    /// (existence, evaluation, per-kind bound, thickness refresh, whole-rule
    /// Round check, then the write). A failure records its message and code as the
    /// thread's last error.
    pub fn set_expression(&self, text: &str) -> Result<(), SheetMetalError> {
        self.rule
            .api(|| set_rule_value(&self.rule, self.kind, text))
    }

    /// `value` getter (§4.3): the value in **cm** worked out when the expression was last
    /// written. Reading it evaluates nothing, so an expression that no longer evaluates
    /// still reads its last value without an error.
    ///
    /// # Errors
    /// Code 2 when the rule has left its collection.
    pub fn value(&self) -> Result<f64, SheetMetalError> {
        self.rule
            .api(|| Ok(self.rule.data.borrow().cached[self.kind.index()]))
    }

    /// `value` setter (§4.3): replaces the expression with a constant **in cm** — the number
    /// in the default float formatting (six significant digits, [`fmt6`]), a space, then
    /// `cm`. Measured (§22.1): `0.1234567891234` reads back
    /// `0.123457 cm` and `0.123457`; `12.34567891` reads back `12.3457 cm`.
    pub fn set_value(&self, value: f64) -> Result<(), SheetMetalError> {
        self.rule
            .api(|| set_rule_value(&self.rule, self.kind, &format!("{} cm", fmt6(value))))
    }
}

/// A component's hold on its active rule (§4.2 `isUsed`): the feature collections keep
/// their active rule in one of these. While a binding holds a rule, the rule's `isUsed`
/// reads true and its `deleteMe` is refused; replacing the rule or dropping the binding
/// releases it.
#[derive(Debug, Default)]
pub struct RuleBinding {
    user: Rc<()>,
    rule: Option<SheetMetalRule>,
}

impl RuleBinding {
    /// The bound rule.
    pub(crate) const fn rule(&self) -> Option<&SheetMetalRule> {
        self.rule.as_ref()
    }

    /// The rule the features validate against: the bound rule, or the fail-safe rule.
    pub(crate) fn effective(&self) -> SheetMetalRule {
        self.rule.clone().unwrap_or_else(SheetMetalRule::fail_safe)
    }

    /// Brings the effective rule into the design of `timeline`: its hidden `Thickness`
    /// parameter takes a number the first time, and `Thickness` in an expression reads the
    /// rule's thickness. Returns that thickness in cm.
    ///
    /// # Errors
    /// The rule's thickness does not evaluate (code 2).
    pub(crate) fn enter_design(&self, timeline: &Timeline) -> Result<f64, SheetMetalError> {
        let rule = self.effective();
        let thickness = rule.thickness();
        let value = thickness.value()?;
        // The fail-safe rule stands for the design's default rule: one key for all of it.
        let key = self
            .rule
            .as_ref()
            .map_or(0, |rule| Rc::as_ptr(&rule.data) as usize);
        timeline.use_rule(key, &thickness.expression(), value);
        Ok(value)
    }

    /// Binds `rule` in place of the current one.
    pub fn set(&mut self, rule: Option<SheetMetalRule>) {
        if let Some(old) = self.rule.take() {
            old.data
                .borrow_mut()
                .users
                .retain(|user| !std::ptr::eq(user.as_ptr(), Rc::as_ptr(&self.user)));
        }
        if let Some(new) = &rule {
            new.data.borrow_mut().users.push(Rc::downgrade(&self.user));
        }
        self.rule = rule;
    }
}

impl Clone for RuleBinding {
    /// Another holder of the same rule (a copied collection uses the rule too).
    fn clone(&self) -> Self {
        let mut binding = Self::default();
        binding.set(self.rule.clone());
        binding
    }
}

impl Drop for RuleBinding {
    fn drop(&mut self) {
        self.set(None);
    }
}

/// The names of the six built-in library rules (§4.4), in library order: the material,
/// then the units. The fail-safe rule carries the first name.
const BUILT_IN_NAMES: [&str; 6] = [
    "Mild steel, mm",
    "Stainless steel, mm",
    "Aluminium, mm",
    "Mild steel, inch",
    "Stainless steel, inch",
    "Aluminium, inch",
];

/// The fixed GUIDs of the built-in rules, in the same order as [`BUILT_IN_NAMES`].
const BUILT_IN_GUIDS: [&str; 6] = [
    "A0AC8638-FB78-48F9-B894-3DA3EC82E96F",
    "D6B78F12-0C86-4EBD-94E5-F331AB9733CB",
    "92D8C048-38A2-4768-9201-411F29FA781A",
    "A1D2B1EC-F496-4123-BEC0-6A98DAAD4BA8",
    "9D102826-A749-420A-978D-887254D41E70",
    "3B0B16D3-3D62-4135-9DB0-7643530EE6A0",
];

fn built_in_rule(index: usize) -> Rc<RefCell<RuleData>> {
    let units = if index < 3 { "mm" } else { "in" };
    let thickness = match index {
        0 | 1 => "2.50 mm",
        2 => "2.00 mm",
        3 | 4 => "0.10 in",
        _ => "0.08 in",
    };
    let mut data = RuleData::new(BUILT_IN_NAMES[index], units, thickness);
    data.guid = Some(BUILT_IN_GUIDS[index].to_owned());
    // Gap and bend radius: Thickness.
    data.values[RuleValueKind::Gap.index()] = "Thickness".to_owned();
    data.values[RuleValueKind::BendRadius.index()] = "Thickness".to_owned();
    // Bend relief: Straight (mm rules) / Round (in rules); width Thickness, depth
    // Thickness * 0.5, remnant Thickness * 2.0.
    data.relief_shape = if index < 3 {
        BendReliefShapes::Straight
    } else {
        BendReliefShapes::Round
    };
    data.values[RuleValueKind::ReliefWidth.index()] = "Thickness".to_owned();
    data.values[RuleValueKind::ReliefDepth.index()] = "Thickness * 0.5".to_owned();
    data.values[RuleValueKind::ReliefRemnant.index()] = "Thickness * 2.0".to_owned();
    // Two-bend corner: Trim to Bend (mm) / Round with size Thickness * 4.0 and placement
    // Intersection (in). The size fallback for a missing field is Thickness * 4.0 (§4.4).
    data.values[RuleValueKind::TwoBendSize.index()] = "Thickness * 4.0".to_owned();
    if index >= 3 {
        data.two_bend_shape = TwoBendReliefShapes::Round;
        data.two_bend_placement =
            two_bend_placement_to_internal(TwoBendReliefPlacements::Intersection);
    }
    // Three-bend corner: Round with Radius, radius Thickness.
    data.three_bend_shape = ThreeBendReliefShapes::RoundWithRadius;
    data.values[RuleValueKind::ThreeBendRadius.index()] = "Thickness".to_owned();
    // K factor 0.44 (linear unfold method).
    data.unfold_method = Some(UnfoldMethod {
        method_type: LINEAR_UNFOLD_METHOD,
        k_factor: DEFAULT_K_FACTOR,
        spline_factor: DEFAULT_SPLINE_FACTOR,
    });
    data.refresh_cache();
    Rc::new(RefCell::new(data))
}

fn built_in_rules() -> Vec<Rc<RefCell<RuleData>>> {
    (0..6).map(built_in_rule).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::{FeatureErrorCode, get_last_error};

    #[test]
    fn every_member_call_leaves_a_consistent_last_error() {
        let library = SheetMetalRules::library();
        let rule = library.item(0).expect("first built-in rule");
        // A failure records its message.
        rule.set_k_factor(2.0).expect_err("out of range");
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(get_last_error().message(), K_FACTOR_RANGE_MSG);
        // A later successful member clears it.
        rule.set_k_factor(0.5).expect("in range");
        assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
        assert_eq!(get_last_error().message(), "");
        // A different failure replaces it, and so does a failing item lookup.
        rule.set_relief_shape_i32(99).expect_err("bad shape");
        assert_eq!(get_last_error().message(), RELIEF_SHAPE_MSG);
        assert!(library.item(99).is_none());
        assert_eq!(get_last_error().message(), BAD_LIBRARY_INDEX_MSG);
        // A successful lookup clears it again.
        assert!(library.item(1).is_some());
        assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
        // A value failure followed by a rule failure: the later failure is the record.
        rule.thickness()
            .set_expression("-1 mm")
            .expect_err("below min");
        let below_min = get_last_error().message().to_owned();
        assert!(below_min.starts_with("the thickness must be above"));
        rule.set_relief_shape_i32(-1).expect_err("bad shape");
        assert_eq!(get_last_error().message(), RELIEF_SHAPE_MSG);
    }

    #[test]
    fn built_in_library_shape() {
        let library = SheetMetalRules::library();
        assert_eq!(library.count(), 6);
        let rule1 = library.item(0).expect("first built-in rule");
        assert_eq!(rule1.name(), "Mild steel, mm");
        assert_eq!(rule1.units(), "mm");
        assert_eq!(
            rule1.guid().as_deref(),
            Some("A0AC8638-FB78-48F9-B894-3DA3EC82E96F")
        );
        assert_eq!(rule1.k_factor(), DEFAULT_K_FACTOR);
        // Thickness 2.50 mm = 0.25 cm.
        assert!((rule1.thickness().value().expect("evaluates") - 0.25).abs() < 1e-12);
        // Round rules read back their placement as Intersection; Straight/Tear shapes mask.
        let rule4 = library.item(3).expect("built-in rule 4");
        assert_eq!(rule4.units(), "in");
        assert_eq!(rule4.relief_shape(), BendReliefShapes::Round);
        assert_eq!(rule4.two_bend_relief_shape(), TwoBendReliefShapes::Round);
        assert_eq!(
            rule4.two_bend_relief_placement(),
            TwoBendReliefPlacements::Intersection
        );
        let rule3 = library.item(2).expect("built-in rule 3");
        assert_eq!(
            rule3.two_bend_relief_placement(),
            TwoBendReliefPlacements::No
        );
        // The clean-profile default is the first built-in rule (§4.4).
        assert_eq!(
            library.active_rule_name().as_deref(),
            Some("Mild steel, mm")
        );
        assert_eq!(
            library.default_rule().expect("default").name(),
            "Mild steel, mm"
        );
    }

    #[test]
    fn value_set_roundtrip_and_formatting() {
        let library = SheetMetalRules::library();
        let rule = library.item(0).expect("first built-in rule");
        let thickness = rule.thickness();
        // §22.1: 0.1234567891234 reads back 0.123457 cm and 0.123457.
        thickness.set_value(0.1234567891234).expect("in range");
        assert_eq!(thickness.expression(), "0.123457 cm");
        assert!((thickness.value().expect("evaluates") - 0.123457).abs() < 1e-12);
        // 12.34567891 reads back 12.3457 cm.
        thickness.set_value(12.34567891).expect("in range");
        assert_eq!(thickness.expression(), "12.3457 cm");
    }

    #[test]
    fn thickness_self_reference_is_rejected() {
        let library = SheetMetalRules::library();
        let rule = library.item(0).expect("first built-in rule");
        let err = rule
            .thickness()
            .set_expression("Thickness / 2")
            .expect_err("self-reference rejected");
        assert_eq!(err.message(), THICKNESS_SELF_REFERENCE_MSG);
        // The old value survives.
        assert_eq!(rule.thickness().expression(), "2.50 mm");
        // Lower-case `thickness` does not resolve; the expression fails instead.
        let err = rule
            .thickness()
            .set_expression("thickness / 2")
            .expect_err("unresolved variable");
        assert_eq!(err.message(), INVALID_EXPRESSION_MSG);
    }

    #[test]
    fn bound_failures_carry_their_messages() {
        let library = SheetMetalRules::library();
        let rule = library.item(0).expect("first built-in rule");
        let err = rule.bend_radius().set_value(0.0).expect_err("below min");
        assert_eq!(
            err.message(),
            "the bend radius must be above 0.001 cm, not 0 cm"
        );
        // 0.001 cm itself is accepted (within 1e-6 of the bound).
        rule.bend_radius()
            .set_value(0.001)
            .expect("the bound itself");
        let err = rule
            .relief_width()
            .set_value(1e-5)
            .expect_err("at the bound");
        assert_eq!(
            err.message(),
            "the bend relief width must be above 1e-05 cm, not 1e-05 cm"
        );
        let err = rule.gap().set_value(0.0).expect_err("below min");
        assert_eq!(err.message(), "the gap must be above 1e-05 cm, not 0 cm");
    }

    #[test]
    fn round_relief_whole_rule_check() {
        let library = SheetMetalRules::library();
        let rule = library.item(3).expect("built-in rule 4: Round relief");
        // Width Thickness, depth Thickness * 0.5: equality passes (0.127 >= 0.5 * 0.254).
        // Raise the depth so a later width increase trips the check.
        rule.relief_depth().set_value(1.0).expect("depth raised");
        // Setting either value keeps depth >= 0.5 * width on the rule copy: 0.127 < 1.5.
        let err = rule
            .relief_width()
            .set_value(3.0)
            .expect_err("depth below half width");
        assert_eq!(err.message(), ROUND_RELIEF_MSG);
        // The rejected set changed nothing: the width expression survived.
        assert_eq!(rule.relief_width().expression(), "Thickness");
        // A width that keeps depth >= 0.5 * width passes.
        rule.relief_width()
            .set_value(0.1)
            .expect("small width passes");
        // A thickness set runs the same check against the **new** thickness; the constant
        // width 0.1 cm keeps the check satisfied.
        rule.thickness().set_value(0.3).expect("thickness set");
    }

    #[test]
    fn two_bend_placement_rules() {
        let library = SheetMetalRules::library();
        let rule = library.item(3).expect("built-in rule 4: Round two-bend");
        // Round accepts Intersection/Tangent/Vertex; No throws.
        rule.set_two_bend_relief_placement(TwoBendReliefPlacements::Vertex)
            .expect("Vertex accepted");
        assert_eq!(
            rule.two_bend_relief_placement(),
            TwoBendReliefPlacements::Vertex
        );
        let err = rule
            .set_two_bend_relief_placement(TwoBendReliefPlacements::No)
            .expect_err("No throws");
        assert_eq!(err.message(), TWO_BEND_PLACEMENT_MSG);
        // The stored placement survives shape changes (§22.1 geometry matrix): the getter
        // masks it to No for other shapes, but the value is kept.
        rule.set_two_bend_relief_shape(TwoBendReliefShapes::Tear)
            .expect("shape set");
        assert_eq!(
            rule.two_bend_relief_placement(),
            TwoBendReliefPlacements::No
        );
        rule.set_two_bend_relief_shape(TwoBendReliefShapes::Round)
            .expect("shape set");
        assert_eq!(
            rule.two_bend_relief_placement(),
            TwoBendReliefPlacements::Vertex,
            "the stored placement survives the shape change"
        );
        // Square accepts Intersection/Vertex; Tangent gets the Square message.
        rule.set_two_bend_relief_shape(TwoBendReliefShapes::Square)
            .expect("shape set");
        let err = rule
            .set_two_bend_relief_placement_i32(2)
            .expect_err("Tangent rejected");
        assert_eq!(err.message(), SQUARE_PLACEMENT_MSG);
        // Other shapes: the call is ignored and returns true; the getter masks to No.
        rule.set_two_bend_relief_shape(TwoBendReliefShapes::Tear)
            .expect("shape set");
        rule.set_two_bend_relief_placement_i32(99).expect("ignored");
        assert_eq!(
            rule.two_bend_relief_placement(),
            TwoBendReliefPlacements::No
        );
    }

    #[test]
    fn k_factor_bounds() {
        let library = SheetMetalRules::library();
        let rule = library.item(0).expect("first built-in rule");
        rule.set_k_factor(0.0).expect("lower bound allowed");
        rule.set_k_factor(1.0).expect("upper bound allowed");
        let err = rule.set_k_factor(1.5).expect_err("above range");
        assert_eq!(err.message(), K_FACTOR_RANGE_MSG);
        assert!(rule.set_k_factor(f64::NAN).is_err(), "NaN rejected");
        assert_eq!(rule.k_factor(), 1.0, "the failed sets changed nothing");
        // The fail-safe rule carries a copy of the the first built-in rule record (K 0.44), not a
        // record-less rule; a record-less rule reads DEFAULT_K_FACTOR (§4.2 getter).
        let detached = SheetMetalRule::fail_safe();
        assert_eq!(detached.k_factor(), DEFAULT_K_FACTOR);
    }

    #[test]
    fn document_rules_keep_expressions_and_independent_usage() {
        let design = SheetMetalRules::design("Panel");
        let rule = design
            .add_by_copy(&SheetMetalRules::library().item(0).unwrap(), "Form")
            .unwrap();
        rule.bend_radius().set_expression("2 * Thickness").unwrap();
        let mut user = RuleBinding::default();
        user.set(Some(rule.clone()));
        let other = design.add_by_copy(&rule, "Independent").unwrap();
        assert!(!other.is_used().unwrap());
        assert!(rule.delete_me().is_err());
        let saved = design.design_record().unwrap();
        let reopened = SheetMetalRules::restore_design("New", &saved).unwrap();
        let first = reopened.item(0).unwrap();
        assert_eq!(first.parent_design().as_deref(), Some("New"));
        first.thickness().set_value(0.3).unwrap();
        assert!((first.bend_radius().value().unwrap() - 0.6).abs() < 1e-8);
        assert_ne!(first.thickness().value(), rule.thickness().value());
        first.set_name("bad\nend").unwrap();
        assert!(reopened.design_record().is_err());
    }

    #[test]
    fn collection_item_and_copy() {
        let library = SheetMetalRules::library();
        assert!(library.item(6).is_none());
        let record = cw_features::get_last_error();
        assert_eq!(
            record.code(),
            cw_features::FeatureErrorCode::BadApiCallError
        );
        assert_eq!(record.message(), BAD_LIBRARY_INDEX_MSG);

        let design = SheetMetalRules::design("TestDesign");
        assert!(design.item(0).is_none());
        let record = cw_features::get_last_error();
        assert_eq!(record.message(), BAD_DESIGN_INDEX_MSG);

        let rule1 = library.item(0).expect("first built-in rule");
        let copy = design.add_by_copy(&rule1, "MyRule").expect("unique name");
        assert_eq!(copy.name(), "MyRule");
        assert_eq!(copy.units(), "mm");
        assert_eq!(copy.thickness().expression(), "2.50 mm");
        assert_eq!(copy.parent_design().as_deref(), Some("TestDesign"));
        // A taken name fails.
        let err = design
            .add_by_copy(&rule1, "MyRule")
            .expect_err("taken name");
        assert_eq!(err.message(), NAME_TAKEN_MSG);
        // itemByName: exact match; a lower-case lookup finds nothing (§22.1).
        assert!(design.item_by_name("myrule").is_none());
        assert_eq!(design.count(), 1);
        // The unique design-rule name: <base>(n), no space (§4.4).
        assert_eq!(design.unique_design_rule_name("Fresh"), "Fresh");
        design.add_by_copy(&rule1, "Fresh").expect("added");
        assert_eq!(design.unique_design_rule_name("Fresh"), "Fresh(1)");
        design.add_by_copy(&rule1, "Fresh(1)").expect("added");
        assert_eq!(design.unique_design_rule_name("Fresh"), "Fresh(2)");
    }

    #[test]
    fn default_and_used_and_delete() {
        let library = SheetMetalRules::library();
        let rule1 = library.item(0).expect("first built-in rule");
        assert!(rule1.is_default().expect("library getter"));
        // Setting a new default clears the previous one (a single preference).
        let rule2 = library.item(1).expect("built-in rule 2");
        assert!(rule2.set_is_default(true).expect("library setter"));
        assert!(!rule1.is_default().expect("library getter"));
        assert!(rule2.is_default().expect("library getter"));
        // The default cannot be deleted; a non-default library rule can.
        assert_eq!(
            rule2.delete_me().expect_err("default").message(),
            DELETE_DEFAULT_MSG
        );
        let rule3 = library.item(2).expect("built-in rule 3");
        rule3.delete_me().expect("non-default library rule");
        assert_eq!(library.count(), 5);
        // isUsed on a library rule throws (§1.10).
        let err = rule1.is_used().expect_err("library isUsed");
        assert_eq!(err.message(), LIBRARY_IS_USED_MSG);

        // Design rules: isDefault get and set throw; isUsed works; deleteMe fails in use.
        let design = SheetMetalRules::design("TestDesign");
        let rule = design.add_by_copy(&rule1, "R").expect("added");
        assert_eq!(
            rule.is_default().expect_err("design getter").message(),
            DESIGN_DEFAULT_GET_MSG
        );
        assert_eq!(
            rule.set_is_default(true)
                .expect_err("design setter")
                .message(),
            DESIGN_DEFAULT_SET_MSG
        );
        assert!(!rule.is_used().expect("design isUsed"));
        let mut binding = RuleBinding::default();
        binding.set(Some(rule.clone()));
        assert!(rule.is_used().expect("design isUsed"));
        assert_eq!(
            rule.delete_me().expect_err("in use").message(),
            DELETE_USED_MSG
        );
        binding.set(None);
        rule.delete_me().expect("not in use");
        assert_eq!(design.count(), 0);
    }

    #[test]
    fn a_component_binding_marks_the_rule_used_until_released() {
        let library = SheetMetalRules::library();
        let design = SheetMetalRules::design("TestDesign");
        let source = library.item(0).expect("first built-in rule");
        let rule = design.add_by_copy(&source, "R").expect("added");
        let other = design.add_by_copy(&source, "S").expect("added");
        let mut first = RuleBinding::default();
        let mut second = RuleBinding::default();
        first.set(Some(rule.clone()));
        second.set(Some(rule.clone()));
        assert!(rule.is_used().unwrap());
        // Moving one component to another rule leaves the rule used by the other.
        first.set(Some(other.clone()));
        assert!(rule.is_used().unwrap());
        assert!(other.is_used().unwrap());
        // Dropping the last binding releases it.
        drop(second);
        assert!(!rule.is_used().unwrap());
        rule.delete_me().expect("no longer used");
        assert_eq!(
            other.delete_me().expect_err("in use").message(),
            DELETE_USED_MSG
        );
        assert_eq!(design.count(), 1);
    }

    #[test]
    fn a_deleted_rule_handle_cannot_edit_the_detached_rule() {
        let design = SheetMetalRules::design("TestDesign");
        let library = SheetMetalRules::library();
        let source = library.item(0).expect("first built-in rule");
        let rule = design.add_by_copy(&source, "R").expect("added");
        let stale = rule.clone();
        rule.delete_me().expect("deleted");
        let k = stale.k_factor();
        for err in [
            stale.set_name("Q").expect_err("rename"),
            stale.set_k_factor(0.3).expect_err("k"),
            stale
                .set_relief_shape(BendReliefShapes::Round)
                .expect_err("shape"),
            stale.set_relief_shape_i32(99).expect_err("raw shape"),
            stale.thickness().set_expression("3 mm").expect_err("value"),
            stale.thickness().set_value(0.3).expect_err("value"),
            stale.is_used().expect_err("isUsed"),
            stale.delete_me().expect_err("second delete"),
        ] {
            assert_eq!(err, SheetMetalError::Deleted);
            assert_eq!(err.code(), FeatureErrorCode::UnderlyingObjectDeletedError);
        }
        assert_eq!(stale.name(), "R");
        assert_eq!(stale.k_factor(), k);
        assert_eq!(stale.relief_shape(), BendReliefShapes::Straight);
        // The deleted rule cannot be copied either.
        assert_eq!(
            design.add_by_copy(&stale, "Copy").expect_err("copy"),
            SheetMetalError::Deleted
        );
        assert_eq!(design.count(), 0);
    }

    #[test]
    fn library_edits_survive_reopening_the_library() {
        let store = RuleLibraryStore::new();
        {
            let library = SheetMetalRules::open_library(&store);
            let rule = library.item(1).expect("built-in rule 2");
            rule.set_name("Mine").expect("renamed");
            rule.thickness().set_expression("3 mm").expect("thickness");
            assert!(rule.set_is_default(true).expect("default"));
            library
                .item(5)
                .expect("built-in rule 6")
                .delete_me()
                .expect("deleted");
        }
        let reopened = SheetMetalRules::open_library(&store);
        assert_eq!(reopened.count(), 5);
        let rule = reopened.item_by_name("Mine").expect("renamed rule");
        assert_eq!(rule.thickness().expression(), "3 mm");
        assert!(rule.is_default().expect("default"));
        assert_eq!(reopened.active_rule_name().as_deref(), Some("Mine"));
        assert!(reopened.item_by_name("Aluminium, inch").is_none());
        // A fresh store is the clean profile again.
        assert_eq!(SheetMetalRules::library().count(), 6);
    }

    #[test]
    fn a_library_kept_in_a_profile_file_survives_the_process() {
        let dir = std::env::temp_dir().join(format!(
            "cw-sheetmetal-rules-{}-{:?}",
            std::process::id(),
            std::thread::current().id()
        ));
        std::fs::create_dir_all(&dir).expect("scratch directory");
        let path = dir.join("rules.txt");
        let _ = std::fs::remove_file(&path);
        {
            // No file yet: the clean profile, written out at once.
            let store = RuleLibraryStore::open(&path).expect("opened");
            assert!(path.exists());
            let library = SheetMetalRules::open_library(&store);
            assert_eq!(library.count(), 6);
            let rule = library.item(1).expect("second built-in");
            rule.set_name("Mine").expect("renamed");
            rule.bend_radius()
                .set_expression("Thickness * 2")
                .expect("radius");
            rule.set_k_factor(0.3).expect("k");
            rule.set_relief_shape(BendReliefShapes::Tear)
                .expect("shape");
            assert!(rule.set_is_default(true).expect("default"));
            let copy = library.add_by_copy(&rule, "Mine copy").expect("copy");
            copy.thickness().set_value(0.3).expect("thickness");
            library
                .item(5)
                .expect("last built-in")
                .delete_me()
                .expect("deleted");
        }
        // A new process opens the same file.
        let store = RuleLibraryStore::open(&path).expect("reopened");
        let library = SheetMetalRules::open_library(&store);
        assert_eq!(library.count(), 6);
        assert_eq!(library.active_rule_name().as_deref(), Some("Mine"));
        let rule = library.default_rule().expect("the default survives");
        assert_eq!(rule.name(), "Mine");
        assert_eq!(rule.bend_radius().expression(), "Thickness * 2");
        assert_eq!(rule.k_factor(), 0.3);
        assert_eq!(rule.relief_shape(), BendReliefShapes::Tear);
        assert_eq!(rule.guid(), library.item(1).unwrap().guid());
        let copy = library
            .item_by_name("Mine copy")
            .expect("the copy survives");
        assert_eq!(copy.thickness().expression(), "0.3 cm");
        assert!(copy.guid().is_some());
        assert!(library.item_by_name(BUILT_IN_NAMES[5]).is_none());
        // A file that does not hold a library is refused.
        std::fs::write(&path, "something else").expect("overwritten");
        let err = RuleLibraryStore::open(&path).expect_err("not a library");
        assert_eq!(err.code(), FeatureErrorCode::OperationFailed);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn name_setter_rules() {
        let design = SheetMetalRules::design("TestDesign");
        let library = SheetMetalRules::library();
        let rule1 = library.item(0).expect("first built-in rule");
        let rule = design.add_by_copy(&rule1, "R").expect("added");
        let other = design.add_by_copy(&rule1, "R2").expect("added");
        // A name taken by another rule of the collection fails.
        let err = rule.set_name("R2").expect_err("taken by another");
        assert_eq!(err.message(), NAME_TAKEN_MSG);
        assert_eq!(rule.name(), "R");
        // Renaming a rule to its own name fails like any other taken name.
        let err = rule.set_name("R").expect_err("rename-to-self fails");
        assert_eq!(err.message(), NAME_TAKEN_MSG);
        assert_eq!(rule.name(), "R");
        // An empty or all-space name fails with code 3 and keeps the name.
        for blank in ["", "   "] {
            let err = rule.set_name(blank).expect_err("blank");
            assert_eq!(err.code(), cw_features::FeatureErrorCode::BadApiCallError);
            assert_eq!(err.message(), EMPTY_NAME_MSG);
            assert_eq!(rule.name(), "R");
        }
        // Spaces around other text are kept.
        rule.set_name(" R3 ").expect("padded name");
        assert_eq!(rule.name(), " R3 ");
        drop(other);
    }

    #[test]
    fn thickness_refresh_runs_on_thickness_sets() {
        let library = SheetMetalRules::library();
        let rule = library.item(0).expect("first built-in rule");
        // A dependent expression survives a thickness change.
        rule.bend_radius()
            .set_expression("Thickness / 2")
            .expect("valid expression");
        rule.thickness().set_value(0.5).expect("thickness set");
        assert!((rule.bend_radius().value().expect("evaluates") - 0.25).abs() < 1e-12);
        // The thickness expression itself cannot self-reference.
        assert!(rule.thickness().set_expression("Thickness").is_err());
    }

    #[test]
    fn fail_safe_rule_is_the_first_built_in_rule() {
        let fail_safe = SheetMetalRule::fail_safe();
        assert_eq!(fail_safe.name(), "Mild steel, mm");
        assert_eq!(fail_safe.units(), "mm");
        assert_eq!(
            fail_safe.guid().as_deref(),
            Some("A0AC8638-FB78-48F9-B894-3DA3EC82E96F")
        );
        assert_eq!(fail_safe.thickness().expression(), "2.50 mm");
        assert_eq!(fail_safe.relief_shape(), BendReliefShapes::Straight);
        assert_eq!(fail_safe.k_factor(), DEFAULT_K_FACTOR);
    }
}
