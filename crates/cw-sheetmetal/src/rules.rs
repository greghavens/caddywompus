//! §4 Sheet-metal rules: the two collections, the rules, the value objects with the §4.3
//! set-time checks, the built-in library (BuiltInRule1–6 with their fixed GUIDs) and the
//! fail-safe rule.
//!
//! Ownership model: a collection owns its rules (`Rc<RefCell<RuleData>>`); a [`SheetMetalRule`]
//! is a cloneable handle holding the rule data plus a weak back-reference to the owning
//! collection (design vs library, name uniqueness, the library default preference). A
//! [`SheetMetalRuleValue`] is a handle to one value of a rule plus the value's kind.
//!
//! C++ commits every successful rule setter as "copy the rule, change the copy, commit through
//! one rule-update request" and re-reads the result; the observable effect is the changed rule,
//! so this model writes in place after all checks pass (and bumps an internal change counter
//! in place of the `updateGuid` refresh, which has no API member).
//!
//! `addByCopyFromALP` is not modelled: its checks run on a `core::ALPLibraryItem`, a type of
//! the owning design layer (`cw-f3d`), which this crate does not depend on (§4.1 marks the
//! member hidden).

use std::cell::RefCell;
use std::rc::{Rc, Weak};

use cw_expr::{Variable, VariableKind, VariableResolver, VariableValues, evaluate_expression};
use cw_features::log_error;
use cw_units::{ComplexUnit, SimpleUnit, UnitContext, UnitSystem};

use crate::enums::{
    BendReliefShapes, ThreeBendReliefShapes, TwoBendReliefPlacements, TwoBendReliefShapes,
    two_bend_placement_from_internal, two_bend_placement_to_internal,
};
use crate::error::{SheetMetalError, fmt6};

/// The internal value-kind bits of §4.3 (the switch of `FUN_18075c480`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RuleValueKind {
    /// Thickness (0x2).
    Thickness,
    /// Inside bend radius (0x4).
    BendRadius,
    /// Bend relief width (0x20).
    ReliefWidth,
    /// Bend relief depth (0x40).
    ReliefDepth,
    /// Bend relief minimum remnant (0x80).
    ReliefRemnant,
    /// Two-bend corner relief size (0x200).
    TwoBendSize,
    /// Three-bend corner relief radius (0x1000).
    ThreeBendRadius,
    /// Miter gap (0x2000).
    Gap,
}

impl RuleValueKind {
    /// The internal kind bit (§4.3 table).
    #[must_use]
    pub const fn bits(self) -> u32 {
        match self {
            Self::Thickness => 0x2,
            Self::BendRadius => 0x4,
            Self::ReliefWidth => 0x20,
            Self::ReliefDepth => 0x40,
            Self::ReliefRemnant => 0x80,
            Self::TwoBendSize => 0x200,
            Self::ThreeBendRadius => 0x1000,
            Self::Gap => 0x2000,
        }
    }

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

/// The bound-failure name of each kind (§4.3 message table; the message body is
/// `"<name> set failed: <value> < <min> min"`, the thickness site repeating the name).
fn bound_of(kind: RuleValueKind) -> (&'static str, f64) {
    match kind {
        RuleValueKind::Thickness => ("Thickness", 1e-6),
        RuleValueKind::BendRadius => ("Bend Radius", 0.001),
        RuleValueKind::ReliefWidth => ("Bend Relief Width", 1e-5),
        RuleValueKind::ReliefDepth => ("Bend Relief Depth", 0.0),
        RuleValueKind::ReliefRemnant => ("Bend Relief Min Remnant", 0.0),
        RuleValueKind::TwoBendSize => ("Corner Relief 2-Bend Size", 1e-5),
        RuleValueKind::ThreeBendRadius => ("Corner Relief 3-Bend Radius Size", 1e-5),
        RuleValueKind::Gap => ("Miter Gap", 1e-5),
    }
}

/// The per-kind bound check of §4.3 step 3, as the decompiled switch on the kind bit. Every
/// test fails when the value is **at or below** the bound, except the bend radius, which also
/// accepts values within 1e-6 of 0.001 (so 0.001 cm itself is accepted).
fn check_bound(kind_bits: u32, value: f64) -> Result<(), SheetMetalError> {
    let (name, min) = match kind_bits {
        0x2 => bound_of(RuleValueKind::Thickness),
        0x4 => bound_of(RuleValueKind::BendRadius),
        0x20 => bound_of(RuleValueKind::ReliefWidth),
        0x40 => bound_of(RuleValueKind::ReliefDepth),
        0x80 => bound_of(RuleValueKind::ReliefRemnant),
        0x200 => bound_of(RuleValueKind::TwoBendSize),
        0x1000 => bound_of(RuleValueKind::ThreeBendRadius),
        0x2000 => bound_of(RuleValueKind::Gap),
        // "any other kind" (§4.3): InternalValidationError : 0, code 2.
        _ => return Err(SheetMetalError::InternalValidation("0")),
    };
    let rejected = if kind_bits == 0x4 {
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

/// The default K factor (`LinearUnfoldMethodData::kDefaultKFactor`, §4.2): the `kFactor`
/// getter returns it when the rule has no unfold-method record.
pub const DEFAULT_K_FACTOR: f64 = 0.44;
/// The spline factor stored with a newly created linear unfold method (§4.2).
pub const DEFAULT_SPLINE_FACTOR: f64 = 0.5;
/// The unfold-method `type` value of the linear K-factor method (§4.2 JSON: type 1 = linear).
pub const LINEAR_UNFOLD_METHOD: i32 = 1;

/// The unfold-method record of a rule (§4.2). The JSON keys are `type`, `kFactor`,
/// `splineFactor`; only the linear method is modelled (UNCERTAIN.md SM-2).
#[derive(Clone, Debug, PartialEq)]
pub struct UnfoldMethod {
    /// The method type; 1 is the linear K-factor method.
    pub method_type: i32,
    /// The K factor (unitless).
    pub k_factor: f64,
    /// The spline factor (unitless), 0.5 for a rule created without a method record.
    pub spline_factor: f64,
}

/// Fallback report for the refresh's evaluation-failure branch. The settled body of
/// `updateSMRuleParametersForThicknessChangeWithChecks` carries one dynamic report per
/// dependent parameter — `"<name> %1% < %2% min"` at the first bound violation — and no
/// literal for an evaluation failure; every stored expression is evaluatable by construction
/// (set-time checks evaluate every write), so this branch is unreachable through the public
/// API (UNCERTAIN.md SM-11, settled 2026-12-21).
const THICKNESS_REFRESH_REPORT: &str = "dependent rule parameters failed to update";

/// The dependent-parameter check order of `updateSMRuleParametersForThicknessChangeWithChecks`:
/// miter gap, bend radius, relief depth, relief width, remnant, then the two corner-relief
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
    /// The eight evaluated values in **cm**, stored together with their expressions: the set
    /// routine evaluates through `RuleParameterizer::checkAndEvaluateExpression` and stores the
    /// resulting `ParameterValue<double>`, the thickness refresh writes the re-evaluated
    /// dependents back, and the read path returns the stored value without evaluating
    /// (§4.3, UNCERTAIN.md SM-16). Filled at construction by `store_evaluated_numbers`.
    numbers: [f64; 8],
    relief_shape: BendReliefShapes,
    two_bend_shape: TwoBendReliefShapes,
    /// The two-bend placement as stored internally (Intersection 0, Tangent 1, Vertex 2);
    /// the rule stores shape and placement independently with no cross-check (§4.2).
    two_bend_placement: u8,
    three_bend_shape: ThreeBendReliefShapes,
    /// The unfold-method record; `None` makes the `kFactor` getter return [`DEFAULT_K_FACTOR`].
    unfold_method: Option<UnfoldMethod>,
    /// Design rules: true once some component uses the rule (§4.2 `isUsed`, `deleteMe`).
    in_use: bool,
    /// Bumped by every successful rule setter in place of the `updateGuid` change-GUID
    /// refresh (§4.2); no API member exposes it.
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
            // Placeholder until the expressions are complete; the only constructor caller
            // (`built_in_rule`) finishes the values and calls `store_evaluated_numbers`.
            numbers: [0.0; 8],
            relief_shape: BendReliefShapes::Straight,
            two_bend_shape: TwoBendReliefShapes::TrimToBend,
            two_bend_placement: 0,
            three_bend_shape: ThreeBendReliefShapes::NoReplacement,
            unfold_method: None,
            in_use: false,
            change_version: 0,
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

/// Stores the evaluated value (cm) of every kind, evaluating each expression against the
/// stored thickness — the product's set routine does this at every write and the thickness
/// refresh at every thickness change, so a freshly built rule carries evaluated parameters
/// from the start (§4.3, UNCERTAIN.md SM-16). The built-in expressions are fixed constants
/// that always evaluate; a failure here is a crate bug, not a runtime condition.
fn store_evaluated_numbers(data: &mut RuleData) {
    let thickness = evaluate_expression(
        &data.values[RuleValueKind::Thickness.index()],
        &data.units,
        &unit_context(),
        // The thickness expression never references `Thickness` (the set-time pre-rejection
        // rejects every text containing it), so the scope value is irrelevant here.
        &RuleScope { thickness: 0.0 },
    )
    .expect("the built-in thickness expression evaluates");
    for (index, text) in data.values.iter().enumerate() {
        data.numbers[index] = if index == RuleValueKind::Thickness.index() {
            thickness
        } else {
            evaluate_expression(text, &data.units, &unit_context(), &RuleScope { thickness })
                .expect("the built-in value expressions evaluate")
        };
    }
}

/// The shared value-set routine `FUN_18075c480` (§4.3), used by the `expression` setter and
/// the `value` setter alike.
fn set_rule_value(
    rule: &SheetMetalRule,
    kind: RuleValueKind,
    text: &str,
) -> Result<(), SheetMetalError> {
    // 1. The rule and its parent collection must exist (code 2). The parentRules member is
    //    the same owning collection in this model.
    let Some(shared) = rule.collection.upgrade() else {
        return Err(SheetMetalError::InternalValidation("rule_"));
    };
    let _parent_rules = &shared;

    // Thickness self-reference pre-rejection: before evaluation, the text is longer than
    // eight characters and contains the word `Thickness` (§4.3 thickness row).
    if kind == RuleValueKind::Thickness && text.len() > 8 && text.contains("Thickness") {
        return Err(SheetMetalError::BadApi(
            "\"Thickness\" cannot be used in Thickness param",
        ));
    }

    let mut data = rule.data.borrow_mut();

    // 2. Evaluate with the rule's units and the rule's current thickness (the stored value —
    //    the read path never evaluates, so no evaluation runs before this write).
    let new_value = {
        let scope = RuleScope {
            thickness: data.numbers[RuleValueKind::Thickness.index()],
        };
        evaluate_expression(text, &data.units, &unit_context(), &scope)
            .map_err(|_| SheetMetalError::BadApi("Invalid expression"))?
    };

    // 3. The per-kind lower bound on the evaluated value in cm.
    check_bound(kind.bits(), new_value)?;

    // 4. The thickness refresh (§4.3 thickness row): `updateSMRuleParametersForThicknessChangeWithChecks`
    //    re-evaluates every dependent expression against the new thickness and re-checks each
    //    evaluated value against its bound, short-circuiting at the first violation. The report
    //    is that parameter's `"<name> %1% < %2% min"` message; a non-empty report fails the set
    //    with `"Thickness set failed: " + report`. The refresh bounds are strict (`value < min`
    //    fails), unlike the at-or-below set-time check, and the bend radius additionally
    //    rejects values within 1e-6 of its 0.001 bound. On success the re-evaluated values are
    //    collected and written back with the commit below; a failure fails the call and changes
    //    nothing.
    let mut refreshed: Vec<(RuleValueKind, f64)> = Vec::new();
    if kind == RuleValueKind::Thickness {
        let scope = RuleScope {
            thickness: new_value,
        };
        for &dependent in &REFRESH_CHECK_ORDER {
            let Ok(value) = evaluate_expression(
                &data.values[dependent.index()],
                &data.units,
                &unit_context(),
                &scope,
            ) else {
                return Err(SheetMetalError::ThicknessUpdateFailed(
                    THICKNESS_REFRESH_REPORT.to_owned(),
                ));
            };
            let (name, min) = bound_of(dependent);
            let below = if dependent == RuleValueKind::BendRadius {
                value < min || (value - min).abs() <= 1e-6
            } else {
                value < min
            };
            if below {
                return Err(SheetMetalError::ThicknessUpdateFailed(format!(
                    "{name} {} < {} min",
                    fmt6(value),
                    fmt6(min)
                )));
            }
            refreshed.push((dependent, value));
        }
    }

    // 5. The whole-rule Round relief check (§4.3 step 5, validateRoundBendReliefInputs): the
    //    decompiled switch runs it for every kind after the kind-specific work — for a
    //    thickness set, after the refresh above. With the new value in the rule, a Round relief
    //    needs depth >= 0.5 * width (equality allowed), whichever value is being set. The check
    //    reads the stored parameters — the product reads the stored `ParameterValue<double>`s
    //    here and runs no evaluation — so a thickness set uses the refreshed width/depth and
    //    every other kind reads the values stored against the current thickness.
    if data.relief_shape == BendReliefShapes::Round {
        let width = if kind == RuleValueKind::ReliefWidth {
            new_value
        } else if kind == RuleValueKind::Thickness {
            refreshed
                .iter()
                .find(|&&(dep, _)| dep == RuleValueKind::ReliefWidth)
                .map(|&(_, value)| value)
                .expect("the refresh covers every dependent")
        } else {
            data.numbers[RuleValueKind::ReliefWidth.index()]
        };
        let depth = if kind == RuleValueKind::ReliefDepth {
            new_value
        } else if kind == RuleValueKind::Thickness {
            refreshed
                .iter()
                .find(|&&(dep, _)| dep == RuleValueKind::ReliefDepth)
                .map(|&(_, value)| value)
                .expect("the refresh covers every dependent")
        } else {
            data.numbers[RuleValueKind::ReliefDepth.index()]
        };
        if depth < 0.5 * width {
            return Err(SheetMetalError::BadApi("Invalid bend relief inputs"));
        }
    }

    // Commit: one rule-update request (§4.3 step 5); in this model the checked in-place write.
    // The commit stores the expression and its evaluated value together (§4.3: the set routine
    // stores the `ParameterValue<double>`), and a successful refresh writes the re-evaluated
    // dependents back with it.
    data.values[kind.index()] = text.to_owned();
    data.numbers[kind.index()] = new_value;
    for (dependent, value) in refreshed {
        data.numbers[dependent.index()] = value;
    }
    data.change_version += 1;
    Ok(())
}

/// Logs a failure the way the XLayer catch handlers do (`Xl::Utils::logError`): the
/// thread-local last-error record takes the message and code.
fn log(err: &SheetMetalError) {
    log_error(err.message(), err.code());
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
    /// The library default: a single preference string holding the rule **name** (§4.2,
    /// `SheetMetalPrefRulesMgr::getActiveRuleName`). Per user profile in Fusion; one slot
    /// per library instance in this model.
    active_rule_name: Option<String>,
}

/// A sheet-metal rule collection: `Design.designSheetMetalRules` or
/// `Design.librarySheetMetalRules` (§4.1).
#[derive(Clone, Debug)]
pub struct SheetMetalRules {
    shared: Rc<RefCell<CollectionShared>>,
}

impl SheetMetalRules {
    /// An empty design collection named `design_name` (the name feeds `parentDesign`).
    #[must_use]
    pub fn design(design_name: &str) -> Self {
        Self {
            shared: Rc::new(RefCell::new(CollectionShared {
                mode: CollectionMode::Design,
                design_name: Some(design_name.to_owned()),
                rules: Vec::new(),
                active_rule_name: None,
            })),
        }
    }

    /// The local rule library with the six built-in rules (§4.4) in file order. The
    /// clean-profile end state is modelled directly: the active-rule preference is filled
    /// with the first rule read successfully, BuiltInRule1 (§4.4, U-19).
    #[must_use]
    pub fn library() -> Self {
        Self {
            shared: Rc::new(RefCell::new(CollectionShared {
                mode: CollectionMode::Library,
                design_name: None,
                rules: built_in_rules(),
                active_rule_name: Some(BUILT_IN_NAMES[0].to_owned()),
            })),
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

    /// `item(index)` (§4.1): 0-based; null with last error 3 when out of range. The three
    /// distinct messages of §1.10: the library collection rejects with `"Bad index
    /// parameter"`, the design collection with `"Invalid index, greater than number of
    /// design rules"` (a negative index wraps to a huge `size_t` and lands here too); the
    /// third message (`"Invalid index"`, a null strong ref) is an internal state this model
    /// cannot reach.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<SheetMetalRule> {
        let shared = self.shared.borrow();
        if index >= shared.rules.len() {
            let err = if shared.mode == CollectionMode::Library {
                SheetMetalError::BadApi("Bad index parameter")
            } else {
                SheetMetalError::BadApi("Invalid index, greater than number of design rules")
            };
            log(&err);
            return None;
        }
        Some(self.handle(shared.rules[index].clone()))
    }

    /// `itemByName(name)` (§4.1): exact match against the displayed name; null when nothing
    /// matches, with no error recorded (§22.1: a lower-case lookup of a mixed-case name
    /// gives null and 0). A null name would throw `"Invalid sheetmetalrule name"` (code 3);
    /// the Rust signature cannot carry null, and an empty string finds nothing (§1.10).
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
    /// design) into **this** collection under `name`, independent of the source (U-67
    /// expected: same values, expressions, shapes and units). Fails when the name is taken
    /// (`"Invalid name, rule already exists"`, code 3); there is no empty-name check at this
    /// layer (§1.10).
    pub fn add_by_copy(
        &self,
        source: &SheetMetalRule,
        name: &str,
    ) -> Result<SheetMetalRule, SheetMetalError> {
        let mut shared = self.shared.borrow_mut();
        if shared.rules.iter().any(|rule| rule.borrow().name == name) {
            let err = SheetMetalError::BadApi("Invalid name, rule already exists");
            log(&err);
            return Err(err);
        }
        let mut copy = source.data.borrow().clone();
        copy.name = name.to_owned();
        copy.change_version += 1;
        let data = Rc::new(RefCell::new(copy));
        shared.rules.push(Rc::clone(&data));
        Ok(self.handle(data))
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
    /// The fail-safe rule (§4.4 `getFailSafeExampleRule`): equals BuiltInRule1 — the same name
    /// and GUID, Steel, thickness `2.50 mm`, Straight relief, and so on. Built when the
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

    /// `name` setter (§4.2, §1.10): rejects a name already used by **any** rule of the
    /// owning collection, itself included (`"Invalid name, rule already exists"`, code 3;
    /// the duplicate check is a pure name lookup with no self-exclusion — UNCERTAIN.md
    /// SM-14). The product also rejects a NULL name pointer (`"Invalid name"`, code 3),
    /// but that is unreachable from this `&str` API; an empty rename is therefore accepted
    /// and the rule takes the empty name (UNCERTAIN.md SM-12, settled 2026-12-22).
    /// Renaming a rule never moves the library
    /// default preference: it is stored by **name**, so after renaming the rule the
    /// preference still names the old name and `defaultRule` reads None (UNCERTAIN.md
    /// SM-13, settled 2026-12-21).
    pub fn set_name(&self, name: &str) -> Result<(), SheetMetalError> {
        let Some(shared) = self.collection.upgrade() else {
            let err = SheetMetalError::InternalValidation("parentRuleCollection_");
            log(&err);
            return Err(err);
        };
        // The product rejects a NULL name pointer here ("Invalid name", code 3), but a
        // &str is never NULL, so an empty name flows through the duplicate lookup below.
        // The duplicate check is the collection's name lookup (`itemByName`): a pure name
        // match with no self-exclusion, so renaming a rule to its own name fails
        // (UNCERTAIN.md SM-14, settled 2026-12-21). The check runs before the write, as in
        // the decompiled order.
        let duplicate = shared
            .borrow()
            .rules
            .iter()
            .any(|rule| rule.borrow().name == name);
        if duplicate {
            let err = SheetMetalError::BadApi("Invalid name, rule already exists");
            log(&err);
            return Err(err);
        }
        let mut data = self.data.borrow_mut();
        data.name = name.to_owned();
        data.change_version += 1;
        Ok(())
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
        if !(0.0..=1.0).contains(&value) {
            let err = SheetMetalError::BadApi("Invalid value for kFactor, must be >= 0 and <= 1");
            log(&err);
            return Err(err);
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
    }

    /// The internal K setter (`SheetMetalRule::kFactor` setter): **no** range
    /// check; used by the compute layer, which enforces the range itself (§12.6,
    /// `FOLD_INVALID_K_FACTOR`). Unused until the fold layer (§12) lands.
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
        self.data.borrow_mut().relief_shape = shape;
        self.data.borrow_mut().change_version += 1;
        Ok(())
    }

    /// The raw-layer `reliefShape` setter: an out-of-range enum value throws
    /// `"Invalid Bend Relief Shape type"` (§1.10).
    pub fn set_relief_shape_i32(&self, value: i32) -> Result<(), SheetMetalError> {
        match BendReliefShapes::from_i32(value) {
            Some(shape) => self.set_relief_shape(shape),
            None => {
                let err = SheetMetalError::BadApi("Invalid Bend Relief Shape type");
                log(&err);
                Err(err)
            }
        }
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
        let mut data = self.data.borrow_mut();
        data.two_bend_shape = shape;
        data.change_version += 1;
        Ok(())
    }

    /// The raw-layer `twoBendReliefShape` setter: an out-of-range enum value throws
    /// `"Invalid 2-Bend Relief Shape type"` (§1.10).
    pub fn set_two_bend_relief_shape_i32(&self, value: i32) -> Result<(), SheetMetalError> {
        match TwoBendReliefShapes::from_i32(value) {
            Some(shape) => self.set_two_bend_relief_shape(shape),
            None => {
                let err = SheetMetalError::BadApi("Invalid 2-Bend Relief Shape type");
                log(&err);
                Err(err)
            }
        }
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

    /// `twoBendReliefPlacement` setter (§1.10, U-13 resolved): while the shape is Round,
    /// Intersection, Tangent and Vertex are accepted (stored internally 0, 1, 2) and `No`
    /// throws `"Invalid 2-Bend Relief Placement type"`; while Square, only Intersection and
    /// Vertex are accepted and Tangent or `No` throws the Square-specific message; any other
    /// integer (negative, or above 3) is rejected the same way for Round and for Square. For
    /// any other shape the call does nothing and returns true.
    pub fn set_two_bend_relief_placement(
        &self,
        placement: TwoBendReliefPlacements,
    ) -> Result<(), SheetMetalError> {
        self.set_two_bend_relief_placement_i32(placement as i32)
    }

    /// The raw-integer form of the `twoBendReliefPlacement` setter (§1.10).
    pub fn set_two_bend_relief_placement_i32(&self, value: i32) -> Result<(), SheetMetalError> {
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
                    let err = SheetMetalError::BadApi("Invalid 2-Bend Relief Placement type");
                    log(&err);
                    return Err(err);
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
                    let err = SheetMetalError::BadApi(
                        "Intersection and Vertex are the only valid 2-Bend Relief Placement types for Square 2-Bend Shape",
                    );
                    log(&err);
                    return Err(err);
                }
            },
            // Any other shape: the call is ignored and returns true (§1.10).
            _ => {}
        }
        data.change_version += 1;
        Ok(())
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
        self.data.borrow_mut().three_bend_shape = shape;
        self.data.borrow_mut().change_version += 1;
        Ok(())
    }

    /// The raw-layer `threeBendReliefShape` setter: an out-of-range enum value throws
    /// `"Invalid 3-Bend Relief Shape type"` (§1.10).
    pub fn set_three_bend_relief_shape_i32(&self, value: i32) -> Result<(), SheetMetalError> {
        match ThreeBendReliefShapes::from_i32(value) {
            Some(shape) => self.set_three_bend_relief_shape(shape),
            None => {
                let err = SheetMetalError::BadApi("Invalid 3-Bend Relief Shape type");
                log(&err);
                Err(err)
            }
        }
    }

    /// `isDefault` getter (§4.2, §1.10 U-14): library rules only — true when this rule's
    /// name is the active-rule preference; on a design rule it throws
    /// `"Cannot get default for a design sheet metal rule"` (code 3).
    pub fn is_default(&self) -> Result<bool, SheetMetalError> {
        let Some(shared) = self.collection.upgrade() else {
            let err = SheetMetalError::InternalValidation("parentRuleCollection_");
            log(&err);
            return Err(err);
        };
        if shared.borrow().mode != CollectionMode::Library {
            let err = SheetMetalError::BadApi("Cannot get default for a design sheet metal rule");
            log(&err);
            return Err(err);
        }
        let name = self.data.borrow().name.clone();
        Ok(shared.borrow().active_rule_name.as_deref() == Some(name.as_str()))
    }

    /// `isDefault(value)` setter (§4.2, §1.10 U-14): library rules only; on a design rule it
    /// throws `"Cannot set default for a design sheet metal rule"` (code 3). The boolean is
    /// **ignored**: the setter looks this rule up by exact name among all library rules and
    /// writes its name into the single preference slot (so setting a new default clears the
    /// previous one, U-14). It returns false when no library rule carries the name (a rule
    /// deleted from the library).
    pub fn set_is_default(&self, _value: bool) -> Result<bool, SheetMetalError> {
        let Some(shared) = self.collection.upgrade() else {
            let err = SheetMetalError::InternalValidation("parentRuleCollection_");
            log(&err);
            return Err(err);
        };
        if shared.borrow().mode != CollectionMode::Library {
            let err = SheetMetalError::BadApi("Cannot set default for a design sheet metal rule");
            log(&err);
            return Err(err);
        }
        let name = self.data.borrow().name.clone();
        let mut shared = shared.borrow_mut();
        let found = shared.rules.iter().any(|rule| rule.borrow().name == name);
        if !found {
            return Ok(false);
        }
        shared.active_rule_name = Some(name);
        Ok(true)
    }

    /// `isUsed` getter (§4.2, §1.10): design rules only — true once some component uses the
    /// rule (the feature layer of later steps sets it); on a library rule it throws
    /// `"isUsed is only valid for rules in a design"` (code 3, §1.10 supersedes the
    /// "expected: false" of §4.2).
    pub fn is_used(&self) -> Result<bool, SheetMetalError> {
        let Some(shared) = self.collection.upgrade() else {
            let err = SheetMetalError::InternalValidation("parentRuleCollection_");
            log(&err);
            return Err(err);
        };
        if shared.borrow().mode == CollectionMode::Library {
            let err = SheetMetalError::BadApi("isUsed is only valid for rules in a design");
            log(&err);
            return Err(err);
        }
        Ok(self.data.borrow().in_use)
    }

    /// Marks a design rule used by a component (the hook the feature layer uses for
    /// `isUsed` and `deleteMe`). Unused until the feature layer (§6+) lands.
    #[allow(dead_code)]
    pub(crate) fn set_in_use(&self, used: bool) {
        self.data.borrow_mut().in_use = used;
    }

    /// `deleteMe` (§4.2, §1.10): removes the rule from its collection. Fails for the library
    /// default (`"Cannot delete default library sheet metal rule"`) and for a design rule a
    /// component uses (`"Cannot delete sheet metal rule that is being used by a component"`),
    /// both code 3.
    pub fn delete_me(&self) -> Result<(), SheetMetalError> {
        let Some(shared) = self.collection.upgrade() else {
            let err = SheetMetalError::InternalValidation("parentRuleCollection_");
            log(&err);
            return Err(err);
        };
        let name = self.data.borrow().name.clone();
        {
            let shared = shared.borrow();
            if shared.mode == CollectionMode::Library {
                if shared.active_rule_name.as_deref() == Some(name.as_str()) {
                    let err =
                        SheetMetalError::BadApi("Cannot delete default library sheet metal rule");
                    log(&err);
                    return Err(err);
                }
            } else if self.data.borrow().in_use {
                let err = SheetMetalError::BadApi(
                    "Cannot delete sheet metal rule that is being used by a component",
                );
                log(&err);
                return Err(err);
            }
        }
        let mut shared = shared.borrow_mut();
        shared.rules.retain(|rule| !Rc::ptr_eq(rule, &self.data));
        Ok(())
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
    /// `FUN_18075c480` (existence, evaluation, per-kind bound, thickness refresh, whole-rule
    /// Round check, one rule-update request). A failure logs its message and code to the
    /// thread's last-error record.
    pub fn set_expression(&self, text: &str) -> Result<(), SheetMetalError> {
        set_rule_value(&self.rule, self.kind, text).inspect_err(log)
    }

    /// `value` getter (§4.3): the value in **cm**. The product's set routine evaluates the
    /// expression and stores the `ParameterValue<double>` (value plus expression), and this
    /// getter returns the stored evaluated value — the product's read path never evaluates
    /// (UNCERTAIN.md SM-16, settled 2026-12-22). The read path's own failure literals —
    /// `"InternalValidationError : rule_"` (value object without a rule) and
    /// `"InternalValidationError : 0"` (unknown kind) — are unrepresentable in this model, so
    /// the `Err` arm is never constructed.
    pub fn value(&self) -> Result<f64, SheetMetalError> {
        Ok(self.rule.data.borrow().numbers[self.kind.index()])
    }

    /// `value` setter (§4.3): replaces the expression with a constant **in cm** — the number
    /// written through `boost::format` with the pattern `%1% ` (stream default float, six
    /// significant digits) followed by `cm`. Measured (§22.1): `0.1234567891234` reads back
    /// `0.123457 cm` and `0.123457`; `12.34567891` reads back `12.3457 cm`.
    pub fn set_value(&self, value: f64) -> Result<(), SheetMetalError> {
        set_rule_value(&self.rule, self.kind, &format!("{} cm", fmt6(value))).inspect_err(log)
    }
}

/// The six built-in library rules (§4.4, the built-in rule file, schema version 2), in file
/// order. The display names are our own: the rules are identified by their fixed GUIDs, and
/// localized names, when present, come from resources read at run time (§4.4).
const BUILT_IN_NAMES: [&str; 6] = [
    "BuiltInRule1",
    "BuiltInRule2",
    "BuiltInRule3",
    "BuiltInRule4",
    "BuiltInRule5",
    "BuiltInRule6",
];

/// The fixed GUIDs of the built-in rules (§4.4), in the same order as [`BUILT_IN_NAMES`].
const BUILT_IN_GUIDS: [&str; 6] = [
    "D7B2304B-A962-4456-BB4A-ACA9AF1E440F",
    "E4239F3C-8FD1-4EA5-9C31-F23668DAA89A",
    "3516723B-A934-4A07-8CE1-5FA5AB5E686F",
    "EE48DE0B-BD9B-4529-A38A-B7EB1B39D506",
    "D66F019A-B752-43ED-AC13-387E64149E46",
    "81C2C694-DA43-4CCC-978C-F47E3B528B85",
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
    // The rule carries evaluated parameters from the start (§4.3, UNCERTAIN.md SM-16).
    store_evaluated_numbers(&mut data);
    // K factor 0.44 (linear unfold method).
    data.unfold_method = Some(UnfoldMethod {
        method_type: LINEAR_UNFOLD_METHOD,
        k_factor: DEFAULT_K_FACTOR,
        spline_factor: DEFAULT_SPLINE_FACTOR,
    });
    Rc::new(RefCell::new(data))
}

fn built_in_rules() -> Vec<Rc<RefCell<RuleData>>> {
    (0..6).map(built_in_rule).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn built_in_library_shape() {
        let library = SheetMetalRules::library();
        assert_eq!(library.count(), 6);
        let rule1 = library.item(0).expect("BuiltInRule1");
        assert_eq!(rule1.name(), "BuiltInRule1");
        assert_eq!(rule1.units(), "mm");
        assert_eq!(
            rule1.guid().as_deref(),
            Some("D7B2304B-A962-4456-BB4A-ACA9AF1E440F")
        );
        assert_eq!(rule1.k_factor(), DEFAULT_K_FACTOR);
        // Thickness 2.50 mm = 0.25 cm.
        assert!((rule1.thickness().value().expect("evaluates") - 0.25).abs() < 1e-12);
        // Round rules read back their placement as Intersection; Straight/Tear shapes mask.
        let rule4 = library.item(3).expect("BuiltInRule4");
        assert_eq!(rule4.units(), "in");
        assert_eq!(rule4.relief_shape(), BendReliefShapes::Round);
        assert_eq!(rule4.two_bend_relief_shape(), TwoBendReliefShapes::Round);
        assert_eq!(
            rule4.two_bend_relief_placement(),
            TwoBendReliefPlacements::Intersection
        );
        let rule3 = library.item(2).expect("BuiltInRule3");
        assert_eq!(
            rule3.two_bend_relief_placement(),
            TwoBendReliefPlacements::No
        );
        // The clean-profile default is BuiltInRule1 (§4.4, U-19).
        assert_eq!(library.active_rule_name().as_deref(), Some("BuiltInRule1"));
        assert_eq!(
            library.default_rule().expect("default").name(),
            "BuiltInRule1"
        );
    }

    #[test]
    fn value_set_roundtrip_and_formatting() {
        let library = SheetMetalRules::library();
        let rule = library.item(0).expect("BuiltInRule1");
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
        let rule = library.item(0).expect("BuiltInRule1");
        let err = rule
            .thickness()
            .set_expression("Thickness / 2")
            .expect_err("self-reference rejected");
        assert_eq!(
            err.message(),
            "\"Thickness\" cannot be used in Thickness param"
        );
        // The old value survives.
        assert_eq!(rule.thickness().expression(), "2.50 mm");
        // Lower-case `thickness` does not resolve; the expression fails instead.
        let err = rule
            .thickness()
            .set_expression("thickness / 2")
            .expect_err("unresolved variable");
        assert_eq!(err.message(), "Invalid expression");
    }

    #[test]
    fn bound_failures_carry_the_verbatim_messages() {
        let library = SheetMetalRules::library();
        let rule = library.item(0).expect("BuiltInRule1");
        let err = rule.bend_radius().set_value(0.0).expect_err("below min");
        assert_eq!(err.message(), "Bend Radius set failed: 0 < 0.001 min");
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
            "Bend Relief Width set failed: 1e-05 < 1e-05 min"
        );
        let err = rule.gap().set_value(0.0).expect_err("below min");
        assert_eq!(err.message(), "Miter Gap set failed: 0 < 1e-05 min");
    }

    #[test]
    fn round_relief_whole_rule_check() {
        let library = SheetMetalRules::library();
        let rule = library.item(3).expect("BuiltInRule4: Round relief");
        // Width Thickness, depth Thickness * 0.5: equality passes (0.127 >= 0.5 * 0.254).
        // Raise the depth so a later width increase trips the check.
        rule.relief_depth().set_value(1.0).expect("depth raised");
        // Setting either value keeps depth >= 0.5 * width on the rule copy: 0.127 < 1.5.
        let err = rule
            .relief_width()
            .set_value(3.0)
            .expect_err("depth below half width");
        assert_eq!(err.message(), "Invalid bend relief inputs");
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
        let rule = library.item(3).expect("BuiltInRule4: Round two-bend");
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
        assert_eq!(err.message(), "Invalid 2-Bend Relief Placement type");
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
        assert_eq!(
            err.message(),
            "Intersection and Vertex are the only valid 2-Bend Relief Placement types for Square 2-Bend Shape"
        );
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
        let rule = library.item(0).expect("BuiltInRule1");
        rule.set_k_factor(0.0).expect("lower bound allowed");
        rule.set_k_factor(1.0).expect("upper bound allowed");
        let err = rule.set_k_factor(1.5).expect_err("above range");
        assert_eq!(
            err.message(),
            "Invalid value for kFactor, must be >= 0 and <= 1"
        );
        assert!(rule.set_k_factor(f64::NAN).is_err(), "NaN rejected");
        assert_eq!(rule.k_factor(), 1.0, "the failed sets changed nothing");
        // The fail-safe rule carries a copy of the BuiltInRule1 record (K 0.44), not a
        // record-less rule; a record-less rule reads DEFAULT_K_FACTOR (§4.2 getter).
        let detached = SheetMetalRule::fail_safe();
        assert_eq!(detached.k_factor(), DEFAULT_K_FACTOR);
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
        assert_eq!(record.message(), "Bad index parameter");

        let design = SheetMetalRules::design("TestDesign");
        assert!(design.item(0).is_none());
        let record = cw_features::get_last_error();
        assert_eq!(
            record.message(),
            "Invalid index, greater than number of design rules"
        );

        let rule1 = library.item(0).expect("BuiltInRule1");
        let copy = design.add_by_copy(&rule1, "MyRule").expect("unique name");
        assert_eq!(copy.name(), "MyRule");
        assert_eq!(copy.units(), "mm");
        assert_eq!(copy.thickness().expression(), "2.50 mm");
        assert_eq!(copy.parent_design().as_deref(), Some("TestDesign"));
        // A taken name fails.
        let err = design
            .add_by_copy(&rule1, "MyRule")
            .expect_err("taken name");
        assert_eq!(err.message(), "Invalid name, rule already exists");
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
        let rule1 = library.item(0).expect("BuiltInRule1");
        assert!(rule1.is_default().expect("library getter"));
        // Setting a new default clears the previous one (single preference slot, U-14).
        let rule2 = library.item(1).expect("BuiltInRule2");
        assert!(rule2.set_is_default(true).expect("library setter"));
        assert!(!rule1.is_default().expect("library getter"));
        assert!(rule2.is_default().expect("library getter"));
        // The default cannot be deleted; a non-default library rule can.
        assert_eq!(
            rule2.delete_me().expect_err("default").message(),
            "Cannot delete default library sheet metal rule"
        );
        rule1.delete_me().expect("non-default library rule");
        assert_eq!(library.count(), 5);
        // isUsed on a library rule throws (§1.10).
        let err = rule1.is_used().expect_err("library isUsed");
        assert_eq!(err.message(), "isUsed is only valid for rules in a design");

        // Design rules: isDefault get and set throw; isUsed works; deleteMe fails in use.
        let design = SheetMetalRules::design("TestDesign");
        let rule = design.add_by_copy(&rule1, "R").expect("added");
        assert_eq!(
            rule.is_default().expect_err("design getter").message(),
            "Cannot get default for a design sheet metal rule"
        );
        assert_eq!(
            rule.set_is_default(true)
                .expect_err("design setter")
                .message(),
            "Cannot set default for a design sheet metal rule"
        );
        assert!(!rule.is_used().expect("design isUsed"));
        rule.set_in_use(true);
        assert!(rule.is_used().expect("design isUsed"));
        assert_eq!(
            rule.delete_me().expect_err("in use").message(),
            "Cannot delete sheet metal rule that is being used by a component"
        );
        rule.set_in_use(false);
        rule.delete_me().expect("not in use");
        assert_eq!(design.count(), 0);
    }

    #[test]
    fn name_setter_rules() {
        let design = SheetMetalRules::design("TestDesign");
        let library = SheetMetalRules::library();
        let rule1 = library.item(0).expect("BuiltInRule1");
        let rule = design.add_by_copy(&rule1, "R").expect("added");
        let other = design.add_by_copy(&rule1, "R2").expect("added");
        // A name taken by another rule of the collection fails.
        let err = rule.set_name("R2").expect_err("taken by another");
        assert_eq!(err.message(), "Invalid name, rule already exists");
        assert_eq!(rule.name(), "R");
        // Renaming to the same name: the uniqueness check is a pure name lookup with no
        // self-exclusion, so it fails with the duplicate literal (UNCERTAIN.md SM-14).
        let err = rule.set_name("R").expect_err("rename-to-self fails");
        assert_eq!(err.message(), "Invalid name, rule already exists");
        assert_eq!(rule.name(), "R");
        // An empty rename is accepted: the product's only name rejection is the NULL
        // pointer gate ("Invalid name"), which a &str never hits; "" flows through the
        // duplicate lookup (no empty-named rule exists) and the rule takes "".
        rule.set_name("").expect("empty rename accepted");
        assert_eq!(rule.name(), "");
        drop(other);
    }

    #[test]
    fn thickness_refresh_runs_on_thickness_sets() {
        let library = SheetMetalRules::library();
        let rule = library.item(0).expect("BuiltInRule1");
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
    fn fail_safe_rule_equals_built_in_rule1() {
        let fail_safe = SheetMetalRule::fail_safe();
        assert_eq!(fail_safe.name(), "BuiltInRule1");
        assert_eq!(fail_safe.units(), "mm");
        assert_eq!(
            fail_safe.guid().as_deref(),
            Some("D7B2304B-A962-4456-BB4A-ACA9AF1E440F")
        );
        assert_eq!(fail_safe.thickness().expression(), "2.50 mm");
        assert_eq!(fail_safe.relief_shape(), BendReliefShapes::Straight);
        assert_eq!(fail_safe.k_factor(), DEFAULT_K_FACTOR);
    }
}
