//! Model parameters: the named values (`d1`, `d2`, ...) that sheet-metal features own,
//! and the scope feature expressions are evaluated in.
//!
//! **Numbering.** A design gives out parameter numbers from one counter, in the order the
//! parameters are created; a number is never given out twice, and deleting a parameter
//! does not renumber the others. A sheet-metal rule that enters the design takes one
//! number for its hidden `Thickness` parameter, so the first feature parameter of a new
//! design is `d2`.
//!
//! **Owners.** Every feature parameter belongs to one feature node and has a role (the
//! value it holds, such as `FlangeHeight` or `HemGap`). A feature creates its parameters
//! when it is added, in its own fixed order; later edits keep the parameter of a role the
//! feature still uses (same name, new expression), create parameters for roles it now
//! needs and delete those it no longer uses. Deleting the feature deletes its parameters.
//!
//! **Listing.** [`crate::Timeline::all_parameters`] lists the parameters of every feature
//! in timeline order; within a feature they follow the feature's listing order, which can
//! differ from the creation order. A rule's `Thickness` and a few feature parameters are
//! never listed.
//!
//! **Scope.** A feature expression may name the active rule's `Thickness` (exact case) and
//! any listed or unlisted feature parameter by its `dN` name. A parameter that refers back
//! to itself, directly or through others, does not evaluate.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::fmt;

use cw_expr::{Variable, VariableKind, VariableResolver, VariableValues, evaluate_expression};
use cw_features::ValueInput;
use cw_units::{ComplexUnit, SimpleUnit, UnitContext, UnitSystem};

use crate::error::SheetMetalError;
use crate::timeline::Timeline;
use crate::value::{ANGLE, LENGTH, LOFT_LENGTH, UNITLESS};

/// What a parameter measures, which fixes the unit its expression must evaluate to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Quantity {
    /// A length; the value is in cm.
    Length,
    /// An angle; the value is in radians.
    Angle,
    /// A count or a fraction.
    Unitless,
}

impl Quantity {
    fn unit(self) -> ComplexUnit {
        match self {
            Self::Length => ComplexUnit::simple(SimpleUnit::Meter),
            Self::Angle => ComplexUnit::simple(SimpleUnit::Radian),
            Self::Unitless => ComplexUnit::UNITLESS,
        }
    }

    /// The unit string `ModelParameter.unit` reports: the design's display unit of the
    /// quantity (millimetres and degrees), empty for a count or a fraction.
    pub(crate) const fn unit_name(self) -> &'static str {
        match self {
            Self::Length => "mm",
            Self::Angle => "deg",
            Self::Unitless => "",
        }
    }
}

/// Who owns a parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Owner {
    /// A sheet-metal rule in the design, by its identity.
    Rule(usize),
    /// A feature, by its timeline node.
    Node(usize),
}

/// One stored parameter.
#[derive(Clone, Debug)]
pub(crate) struct Entry {
    pub(crate) role: &'static str,
    pub(crate) quantity: Quantity,
    /// The unit a bare number in the expression reads in.
    pub(crate) units: &'static str,
    pub(crate) expression: String,
    pub(crate) owner: Owner,
    /// The parameter's place in its feature's listing; `None` keeps it out of every listing.
    pub(crate) rank: Option<u32>,
}

/// The parameters of one design.
#[derive(Clone, Debug, Default)]
pub(crate) struct ParameterStore {
    /// The last number given out.
    last: u64,
    entries: BTreeMap<u64, Entry>,
    /// The thickness (cm) of the rule the design last used: `Thickness` in an expression
    /// when the caller gives no rule of its own.
    thickness: Option<f64>,
}

impl ParameterStore {
    /// Stores a new parameter under the next number and returns that number.
    pub(crate) fn allocate(&mut self, entry: Entry) -> u64 {
        self.last = self
            .last
            .checked_add(1)
            .expect("the parameter counter of a design cannot run out");
        self.entries.insert(self.last, entry);
        self.last
    }

    /// Notes the design's current rule thickness (cm).
    pub(crate) const fn set_thickness(&mut self, thickness: f64) {
        self.thickness = Some(thickness);
    }

    /// The number of the `Thickness` parameter of the rule `key`, created on first use.
    pub(crate) fn rule_parameter(&mut self, key: usize, thickness: &str) -> u64 {
        if let Some((&number, _)) = self
            .entries
            .iter()
            .find(|(_, entry)| entry.owner == Owner::Rule(key))
        {
            return number;
        }
        self.allocate(Entry {
            role: "Thickness",
            quantity: Quantity::Length,
            units: LENGTH,
            expression: thickness.to_owned(),
            owner: Owner::Rule(key),
            rank: None,
        })
    }

    /// The parameter `number`, when it exists.
    pub(crate) fn get(&self, number: u64) -> Option<&Entry> {
        self.entries.get(&number)
    }

    /// The parameter `number` for an edit, when it exists.
    pub(crate) fn get_mut(&mut self, number: u64) -> Option<&mut Entry> {
        self.entries.get_mut(&number)
    }

    /// Deletes the parameter `number`; its number is not given out again.
    pub(crate) fn remove(&mut self, number: u64) {
        self.entries.remove(&number);
    }

    /// Deletes every parameter of `owner`.
    pub(crate) fn remove_owned_by(&mut self, owner: Owner) {
        self.entries.retain(|_, entry| entry.owner != owner);
    }

    /// The listed parameters of `node`, in listing order.
    pub(crate) fn listed(&self, node: usize) -> Vec<u64> {
        let mut listed: Vec<(u32, u64)> = self
            .entries
            .iter()
            .filter(|(_, entry)| entry.owner == Owner::Node(node))
            .filter_map(|(&number, entry)| entry.rank.map(|rank| (rank, number)))
            .collect();
        listed.sort_unstable();
        listed.into_iter().map(|(_, number)| number).collect()
    }

    /// The scope feature expressions evaluate in: every feature parameter of the design,
    /// and `Thickness` set to `thickness` (cm), or else to the design's current rule
    /// thickness.
    pub(crate) fn scope(&self, thickness: Option<f64>) -> Scope {
        Scope {
            thickness: thickness.or(self.thickness),
            parameters: self
                .entries
                .iter()
                .filter(|(_, entry)| matches!(entry.owner, Owner::Node(_)))
                .map(|(&number, entry)| {
                    let value = Stored {
                        quantity: entry.quantity,
                        units: entry.units,
                        expression: entry.expression.clone(),
                    };
                    (number, value)
                })
                .collect(),
            visiting: RefCell::new(Vec::new()),
        }
    }
}

/// The name of feature parameter `number`.
pub(crate) fn parameter_name(number: u64) -> String {
    format!("d{number}")
}

/// The number in a feature parameter name `dN` (no leading zeros); `None` for any other text.
pub(crate) fn parameter_number(name: &str) -> Option<u64> {
    let digits = name.strip_prefix('d')?;
    if digits.is_empty() || digits.starts_with('0') || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    digits.parse().ok()
}

/// A feature's `ModelParameter`: a handle onto one parameter of a design, by number. The
/// handle stays the same parameter while the feature keeps it; once the parameter is
/// deleted (its feature dropped the role, or the feature was deleted) the handle is
/// invalid and its getters read nothing.
#[derive(Clone, Debug)]
pub struct SheetMetalParameter {
    timeline: Timeline,
    number: u64,
}

impl PartialEq for SheetMetalParameter {
    fn eq(&self, other: &Self) -> bool {
        self.timeline.ptr_eq(&other.timeline) && self.number == other.number
    }
}

impl SheetMetalParameter {
    pub(crate) const fn new(timeline: Timeline, number: u64) -> Self {
        Self { timeline, number }
    }

    fn entry(&self) -> Option<Entry> {
        self.timeline
            .with_parameters(|store| store.get(self.number).cloned())
    }

    /// `name`: `d` followed by the parameter's number.
    #[must_use]
    pub fn name(&self) -> String {
        parameter_name(self.number)
    }

    /// `isValid`: the parameter still exists.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.entry().is_some()
    }

    /// `role`: what the parameter holds for its feature (`FlangeHeight`, `HemGap`, ...).
    #[must_use]
    pub fn role(&self) -> Option<&'static str> {
        self.entry().map(|entry| entry.role)
    }

    /// `expression`: the parameter's expression text.
    #[must_use]
    pub fn expression(&self) -> Option<String> {
        self.entry().map(|entry| entry.expression)
    }

    /// `unit`: the display unit of the value (`mm`, `deg`, or empty for a count or a
    /// fraction); the value itself is in internal units.
    #[must_use]
    pub fn unit(&self) -> Option<&'static str> {
        self.entry().map(|entry| entry.quantity.unit_name())
    }

    /// `value`: the evaluated expression in internal units; `None` when it does not
    /// evaluate.
    #[must_use]
    pub fn value(&self) -> Option<f64> {
        let entry = self.entry()?;
        self.timeline
            .scope(None)
            .evaluate(&ValueInput::Expression(self.name()), entry.units)
    }

    /// `expression` setter: a new expression for the parameter, applied at once (the
    /// timeline is recomputed; no roll-back is needed). A bare number reads in the display
    /// unit (`mm` for a length, `deg` for an angle). The expression may name `Thickness`
    /// and other parameters.
    ///
    /// # Errors
    /// Code 3, with nothing changed, when the parameter no longer exists or the
    /// expression does not evaluate to a finite value of the parameter's kind: a parse
    /// error, an unknown name, the wrong unit kind, a reference back to the parameter
    /// itself (directly or through others), or a non-finite result.
    pub fn set_expression(&self, expression: &str) -> Result<bool, SheetMetalError> {
        crate::value::api(|| {
            let entry = self
                .entry()
                .ok_or(SheetMetalError::BadApi(PARAMETER_DELETED_MSG))?;
            let display = match entry.quantity {
                Quantity::Length => Some("mm"),
                Quantity::Angle => Some("deg"),
                Quantity::Unitless => None,
            };
            let text = with_unit(expression, display);
            let candidate = self.timeline.with_parameters(|store| {
                let mut copy = store.clone();
                if let Some(edited) = copy.get_mut(self.number) {
                    edited.expression.clone_from(&text);
                }
                copy
            });
            candidate
                .scope(None)
                .evaluate(&ValueInput::Expression(self.name()), entry.units)
                .ok_or(SheetMetalError::BadApi(INVALID_EXPRESSION_MSG))?;
            self.timeline.with_parameters(|store| {
                if let Some(edited) = store.get_mut(self.number) {
                    edited.expression = text;
                }
            });
            self.timeline.recompute();
            Ok(true)
        })
    }
}

/// A parameter edit on a parameter that no longer exists (code 3).
const PARAMETER_DELETED_MSG: &str = "the parameter no longer exists";
/// A parameter expression that does not evaluate to a value of the parameter's kind
/// (code 3).
const INVALID_EXPRESSION_MSG: &str =
    "the expression does not evaluate to a finite value of the parameter's kind";

/// `text` with `unit` written after it when it is a bare number; otherwise as given.
fn with_unit(text: &str, unit: Option<&str>) -> String {
    let trimmed = text.trim();
    let bare = !trimmed.is_empty()
        && trimmed
            .bytes()
            .all(|byte| byte.is_ascii_digit() || matches!(byte, b'.' | b'-' | b'+' | b'e' | b'E'))
        && trimmed.parse::<f64>().is_ok();
    match unit {
        Some(unit) if bare => format!("{trimmed} {unit}"),
        _ => text.to_owned(),
    }
}

impl Display {
    /// The unit a bare number reads in, and is written with, for this role.
    pub(crate) const fn units(self) -> &'static str {
        match self {
            Self::Millimetres => LENGTH,
            Self::Centimetres => LOFT_LENGTH,
            Self::Radians => ANGLE,
            Self::Bare => UNITLESS,
        }
    }
}

/// The unit a value of a role is written in when it becomes a parameter's expression.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Display {
    /// A length written in millimetres.
    Millimetres,
    /// A length written in centimetres.
    Centimetres,
    /// An angle written in radians.
    Radians,
    /// A count or a fraction: the bare number.
    Bare,
}

/// `number` at seven decimals with the trailing zeros dropped down to two decimals
/// (measured: 2 cm is written `20.00 mm`, 1/3 cm `3.3333333 mm`).
fn seven_decimals(number: f64) -> String {
    let mut text = format!("{number:.7}");
    while text.ends_with('0') && text.len() - text.find('.').unwrap_or(text.len()) > 3 {
        text.pop();
    }
    if text
        .trim_start_matches('-')
        .bytes()
        .all(|b| b == b'0' || b == b'.')
    {
        text = text.trim_start_matches('-').to_owned();
    }
    text
}

/// `number` at 17 significant digits, as short as that allows.
fn seventeen_digits(number: f64) -> String {
    let rounded: f64 = format!("{number:.16e}").parse().unwrap_or(number);
    format!("{rounded}")
}

/// The expression text a real becomes: the number in the role's unit at seven decimals
/// with the unit shown, or a count at full precision. The parameter's value is read back
/// from this text, so it carries that rounding.
pub(crate) fn real_text(number: f64, display: Display) -> String {
    match display {
        Display::Millimetres => format!("{} mm", seven_decimals(number * 10.0)),
        Display::Centimetres => format!("{} cm", seven_decimals(number)),
        Display::Radians => format!("{} rad", seven_decimals(number)),
        Display::Bare => seventeen_digits(number),
    }
}

/// The expression text a value becomes: a real as [`real_text`]; a string as given, with
/// the role's unit written after a bare number.
pub(crate) fn expression_text(value: &ValueInput, display: Display) -> String {
    match value {
        ValueInput::Expression(text) => {
            let unit = display.units();
            with_unit(text, (!unit.is_empty()).then_some(unit))
        }
        ValueInput::Real(number) => real_text(*number, display),
    }
}

/// Writes every slot's value as the expression text its parameter will hold, so the
/// feature computes with the value the parameter will have.
pub(crate) fn normalize(slots: Vec<Slot<'_>>) {
    for slot in slots {
        *slot.value = ValueInput::Expression(expression_text(slot.value, slot.display));
    }
}

/// One value of a feature that is held by a parameter.
pub(crate) struct Slot<'a> {
    /// The parameter's role.
    pub(crate) role: &'static str,
    /// Which one of the role's parameters this is, when a feature has several (one per
    /// edge or bend line); 0 otherwise.
    pub(crate) ordinal: usize,
    pub(crate) quantity: Quantity,
    pub(crate) display: Display,
    /// The place in the feature's listing; `None` keeps the parameter unlisted.
    pub(crate) rank: Option<u32>,
    /// The feature's value; it is left naming its parameter.
    pub(crate) value: &'a mut ValueInput,
}

/// The parameters a feature holds, by role and ordinal.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct Numbers(Vec<((&'static str, usize), u64)>);

impl Numbers {
    /// The number of the parameter for `role` and `ordinal`.
    pub(crate) fn get(&self, role: &'static str, ordinal: usize) -> Option<u64> {
        self.0
            .iter()
            .find(|(key, _)| *key == (role, ordinal))
            .map(|&(_, number)| number)
    }

    /// The parameter for `role` and `ordinal`, as a handle.
    pub(crate) fn parameter(
        &self,
        timeline: &Timeline,
        role: &'static str,
        ordinal: usize,
    ) -> Option<SheetMetalParameter> {
        self.get(role, ordinal)
            .map(|number| SheetMetalParameter::new(timeline.clone(), number))
    }

    /// Brings the feature's parameters in line with the values it now holds. `slots` lists
    /// those values in creation order. A role and ordinal the feature already has keeps
    /// its parameter, whose expression becomes the slot's value unless the slot still
    /// names it; a new one gets the next number; a parameter whose role the feature no
    /// longer holds is deleted. Every slot is left naming its parameter.
    pub(crate) fn reconcile(&mut self, timeline: &Timeline, node: usize, slots: Vec<Slot<'_>>) {
        timeline.with_parameters(|store| {
            let mut kept = Vec::with_capacity(slots.len());
            for slot in slots {
                let key = (slot.role, slot.ordinal);
                let existing = self.get(slot.role, slot.ordinal);
                let names_itself = matches!(
                    (&*slot.value, existing),
                    (ValueInput::Expression(text), Some(number)) if *text == parameter_name(number)
                );
                let number =
                    match existing.and_then(|number| store.get_mut(number).map(|e| (number, e))) {
                        Some((number, entry)) => {
                            if !names_itself {
                                entry.expression = expression_text(slot.value, slot.display);
                            }
                            entry.rank = slot.rank;
                            number
                        }
                        None => store.allocate(Entry {
                            role: slot.role,
                            quantity: slot.quantity,
                            units: slot.display.units(),
                            expression: expression_text(slot.value, slot.display),
                            owner: Owner::Node(node),
                            rank: slot.rank,
                        }),
                    };
                *slot.value = ValueInput::Expression(parameter_name(number));
                kept.push((key, number));
            }
            for &(key, number) in &self.0 {
                if !kept.iter().any(|&(kept_key, _)| kept_key == key) {
                    store.remove(number);
                }
            }
            self.0 = kept;
        });
    }
}

/// The variable id of `Thickness`; feature parameters use their number, which starts at 1.
const THICKNESS_ID: u32 = 0;

/// A feature parameter as a scope sees it.
#[derive(Clone, Debug)]
struct Stored {
    quantity: Quantity,
    units: &'static str,
    expression: String,
}

/// The names a feature expression can use, with their values.
pub(crate) struct Scope {
    thickness: Option<f64>,
    parameters: BTreeMap<u64, Stored>,
    /// The parameters being evaluated, to stop a reference cycle.
    visiting: RefCell<Vec<u64>>,
}

impl fmt::Debug for Scope {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Scope")
            .field("thickness", &self.thickness)
            .field("parameters", &self.parameters)
            .finish_non_exhaustive()
    }
}

impl Scope {
    /// A scope with no names in it.
    #[cfg(test)]
    pub(crate) fn empty() -> Self {
        Self {
            thickness: None,
            parameters: BTreeMap::new(),
            visiting: RefCell::new(Vec::new()),
        }
    }

    /// The value of `value` in internal units, or `None` when it does not evaluate in the
    /// `units` context (wrong dimension, unknown name, a reference cycle, a parse error) or
    /// is not finite.
    pub(crate) fn evaluate(&self, value: &ValueInput, units: &str) -> Option<f64> {
        let number = match value {
            ValueInput::Real(number) => *number,
            ValueInput::Expression(text) => self.evaluate_text(text, units)?,
        };
        number.is_finite().then_some(number)
    }

    fn evaluate_text(&self, text: &str, units: &str) -> Option<f64> {
        let context = UnitContext::for_system(UnitSystem::CentimeterGram);
        evaluate_expression(text, units, &context, self)
            .ok()
            .filter(|number| number.is_finite())
    }

    /// The value of feature parameter `number`; NaN when it does not evaluate.
    fn parameter_value(&self, number: u64) -> f64 {
        let Some(stored) = self.parameters.get(&number) else {
            return f64::NAN;
        };
        if self.visiting.borrow().contains(&number) {
            return f64::NAN;
        }
        self.visiting.borrow_mut().push(number);
        let value = self.evaluate_text(&stored.expression, stored.units);
        self.visiting.borrow_mut().pop();
        value.unwrap_or(f64::NAN)
    }
}

impl VariableResolver for Scope {
    fn resolve(&self, name: &str) -> Option<Variable> {
        if name == "Thickness" {
            return self.thickness.map(|thickness| Variable {
                id: THICKNESS_ID,
                kind: VariableKind::Number(Quantity::Length.unit()),
                configured: false,
                value: Some(thickness),
            });
        }
        let number = parameter_number(name)?;
        let id = u32::try_from(number).ok()?;
        let stored = self.parameters.get(&number)?;
        Some(Variable {
            id,
            kind: VariableKind::Number(stored.quantity.unit()),
            configured: false,
            value: Some(self.parameter_value(number)),
        })
    }
}

impl VariableValues for Scope {
    fn number(&self, id: u32) -> f64 {
        if id == THICKNESS_ID {
            self.thickness.unwrap_or(f64::NAN)
        } else {
            self.parameter_value(u64::from(id))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feature(role: &'static str, quantity: Quantity, expression: &str, rank: u32) -> Entry {
        let units = match quantity {
            Quantity::Length => LENGTH,
            Quantity::Angle => ANGLE,
            Quantity::Unitless => UNITLESS,
        };
        Entry {
            role,
            quantity,
            units,
            expression: expression.to_owned(),
            owner: Owner::Node(0),
            rank: Some(rank),
        }
    }

    fn text(text: &str) -> ValueInput {
        ValueInput::Expression(text.to_owned())
    }

    #[test]
    fn numbers_are_never_given_out_twice() {
        let mut store = ParameterStore::default();
        assert_eq!(store.rule_parameter(7, "2.5 mm"), 1);
        // The same rule keeps its one parameter.
        assert_eq!(store.rule_parameter(7, "2.5 mm"), 1);
        let a = store.allocate(feature("FlangeHeight", Quantity::Length, "20 mm", 0));
        let b = store.allocate(feature("FlangeAngle", Quantity::Angle, "90 deg", 1));
        assert_eq!((a, b), (2, 3));
        store.remove(b);
        assert_eq!(
            store.allocate(feature("FlangeAngle", Quantity::Angle, "45 deg", 1)),
            4
        );
        store.remove_owned_by(Owner::Node(0));
        assert!(store.get(a).is_none());
        assert_eq!(store.rule_parameter(8, "2 mm"), 5);
    }

    #[test]
    fn listing_follows_rank_and_skips_unlisted_parameters() {
        let mut store = ParameterStore::default();
        store.rule_parameter(1, "2.5 mm");
        let mut gap = feature("HemGap", Quantity::Length, "1 mm", 0);
        let length = store.allocate(feature("HemLength", Quantity::Length, "2 cm", 1));
        gap.rank = Some(0);
        let gap = store.allocate(gap);
        let mut hidden = feature("ToObjectOffset", Quantity::Length, "0", 9);
        hidden.rank = None;
        store.allocate(hidden);
        assert_eq!(store.listed(0), vec![gap, length]);
    }

    #[test]
    fn expressions_reach_thickness_and_other_parameters() {
        let mut store = ParameterStore::default();
        store.rule_parameter(1, "2.5 mm");
        let height = store.allocate(feature("FlangeHeight", Quantity::Length, "20 mm", 0));
        let angle = store.allocate(feature("FlangeAngle", Quantity::Angle, "90 deg", 1));
        let scope = store.scope(Some(0.25));
        assert!((scope.evaluate(&text("Thickness / 2"), LENGTH).unwrap() - 0.125).abs() < 1e-12);
        let twice = format!("{} * 2", parameter_name(height));
        assert!((scope.evaluate(&text(&twice), LENGTH).unwrap() - 4.0).abs() < 1e-12);
        let half = format!("{} / 2", parameter_name(angle));
        assert!(
            (scope.evaluate(&text(&half), ANGLE).unwrap() - std::f64::consts::FRAC_PI_4).abs()
                < 1e-12
        );
        // The names are case-sensitive, and a length parameter is not an angle.
        assert_eq!(scope.evaluate(&text("thickness"), LENGTH), None);
        assert_eq!(scope.evaluate(&text(&parameter_name(height)), ANGLE), None);
        // The rule's own number is not a feature parameter name, and leading zeros are
        // not names.
        assert_eq!(scope.evaluate(&text("d1"), LENGTH), None);
        assert_eq!(scope.evaluate(&text("d02"), LENGTH), None);
        // Without a rule there is no Thickness.
        assert_eq!(store.scope(None).evaluate(&text("Thickness"), LENGTH), None);
    }

    fn slot<'a>(
        role: &'static str,
        rank: u32,
        display: Display,
        value: &'a mut ValueInput,
    ) -> Slot<'a> {
        let quantity = if display == Display::Radians {
            Quantity::Angle
        } else {
            Quantity::Length
        };
        Slot {
            role,
            ordinal: 0,
            quantity,
            display,
            rank: Some(rank),
            value,
        }
    }

    #[test]
    fn reals_become_expressions_in_their_display_unit() {
        let real = ValueInput::Real;
        assert_eq!(
            expression_text(&real(2.0), Display::Millimetres),
            "20.00 mm"
        );
        assert_eq!(
            expression_text(&real(0.07), Display::Millimetres),
            "0.70 mm"
        );
        assert_eq!(expression_text(&real(2.0), Display::Centimetres), "2.00 cm");
        // Seven decimals: an angle stays in radians and loses the rest.
        assert_eq!(
            expression_text(&real(std::f64::consts::FRAC_PI_2), Display::Radians),
            "1.5707963 rad"
        );
        assert_eq!(
            expression_text(&real(-std::f64::consts::FRAC_PI_2), Display::Radians),
            "-1.5707963 rad"
        );
        assert_eq!(
            expression_text(&real(0.012345678), Display::Millimetres),
            "0.1234568 mm"
        );
        // A count keeps full precision.
        assert_eq!(expression_text(&real(-0.5), Display::Bare), "-0.5");
        assert_eq!(
            expression_text(&real(0.1 + 0.2), Display::Bare),
            "0.30000000000000004"
        );
        assert_eq!(expression_text(&real(0.0), Display::Millimetres), "0.00 mm");
        assert_eq!(
            expression_text(&real(-1e-9), Display::Millimetres),
            "0.00 mm"
        );
        // A string is kept as given.
        assert_eq!(
            expression_text(&text("Thickness / 2"), Display::Millimetres),
            "Thickness / 2"
        );
    }

    #[test]
    fn reconcile_keeps_shared_roles_and_numbers_new_ones() {
        let timeline = Timeline::new();
        timeline.use_rule(1, "2.5 mm", 0.25);
        let mut numbers = Numbers::default();
        let mut length = ValueInput::Real(2.0);
        numbers.reconcile(
            &timeline,
            0,
            vec![slot("HemLength", 0, Display::Millimetres, &mut length)],
        );
        assert_eq!(length, text("d2"));
        let parameter = numbers.parameter(&timeline, "HemLength", 0).unwrap();
        assert_eq!(parameter.name(), "d2");
        assert_eq!(parameter.expression().as_deref(), Some("20.00 mm"));
        // The value is read back from the text.
        assert!((parameter.value().unwrap() - 2.0).abs() < 1e-12);
        assert_eq!(parameter.unit(), Some("mm"));
        // A redefine that adds a gap keeps the length's number and gives the gap the next.
        let mut gap = text("Thickness");
        numbers.reconcile(
            &timeline,
            0,
            vec![
                slot("HemGap", 0, Display::Millimetres, &mut gap),
                slot("HemLength", 1, Display::Millimetres, &mut length),
            ],
        );
        assert_eq!(gap, text("d3"));
        assert_eq!(parameter.expression().as_deref(), Some("20.00 mm"));
        let names: Vec<String> = timeline
            .with_parameters(|store| store.listed(0).into_iter().map(parameter_name).collect());
        assert_eq!(names, ["d3", "d2"]);
        let gap = numbers.parameter(&timeline, "HemGap", 0).unwrap();
        assert!((gap.value().unwrap() - 0.25).abs() < 1e-12);
        // A new value for a kept role edits that parameter in place.
        let mut length = ValueInput::Real(3.0);
        numbers.reconcile(
            &timeline,
            0,
            vec![slot("HemLength", 0, Display::Millimetres, &mut length)],
        );
        assert_eq!(length, text("d2"));
        assert_eq!(parameter.expression().as_deref(), Some("30.00 mm"));
        // The dropped gap is gone, and its number stays used.
        assert!(timeline.parameter_by_name("d3").is_none());
        let mut angle = ValueInput::Real(1.0);
        numbers.reconcile(
            &timeline,
            0,
            vec![
                slot("HemLength", 0, Display::Millimetres, &mut length),
                slot("HemAngle", 1, Display::Radians, &mut angle),
            ],
        );
        assert_eq!(angle, text("d4"));
    }

    #[test]
    fn a_reference_cycle_does_not_evaluate() {
        let mut store = ParameterStore::default();
        let a = store.allocate(feature("EdgeWidth_1", Quantity::Length, "d2", 0));
        let b = store.allocate(feature("EdgeWidth_2", Quantity::Length, "d1 + 1", 1));
        assert_eq!((a, b), (1, 2));
        let scope = store.scope(None);
        assert_eq!(scope.evaluate(&text("d1"), LENGTH), None);
        assert_eq!(scope.evaluate(&text("d2 * 2"), LENGTH), None);
        // A non-finite real never evaluates either.
        assert_eq!(scope.evaluate(&ValueInput::Real(f64::NAN), LENGTH), None);
    }
}
