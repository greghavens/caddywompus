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

use crate::value::{ANGLE, LENGTH, UNITLESS};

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
    /// The evaluation context of this quantity: the unit of a bare number.
    pub(crate) const fn units(self) -> &'static str {
        match self {
            Self::Length => LENGTH,
            Self::Angle => ANGLE,
            Self::Unitless => UNITLESS,
        }
    }

    fn unit(self) -> ComplexUnit {
        match self {
            Self::Length => ComplexUnit::simple(SimpleUnit::Meter),
            Self::Angle => ComplexUnit::simple(SimpleUnit::Radian),
            Self::Unitless => ComplexUnit::UNITLESS,
        }
    }

    /// The unit string `ModelParameter.unit` reports.
    pub(crate) const fn unit_name(self) -> &'static str {
        match self {
            Self::Length => "cm",
            Self::Angle => "rad",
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
    /// and `Thickness` when `thickness` (cm) is given.
    pub(crate) fn scope(&self, thickness: Option<f64>) -> Scope {
        Scope {
            thickness,
            parameters: self
                .entries
                .iter()
                .filter(|(_, entry)| matches!(entry.owner, Owner::Node(_)))
                .map(|(&number, entry)| (number, (entry.quantity, entry.expression.clone())))
                .collect(),
            visiting: RefCell::new(Vec::new()),
        }
    }
}

/// The name of feature parameter `number`.
pub(crate) fn parameter_name(number: u64) -> String {
    format!("d{number}")
}

/// The variable id of `Thickness`; feature parameters use their number, which starts at 1.
const THICKNESS_ID: u32 = 0;

/// The names a feature expression can use, with their values.
pub(crate) struct Scope {
    thickness: Option<f64>,
    parameters: BTreeMap<u64, (Quantity, String)>,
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
    pub(crate) fn empty() -> Self {
        Self {
            thickness: None,
            parameters: BTreeMap::new(),
            visiting: RefCell::new(Vec::new()),
        }
    }

    /// The same parameters with `Thickness` set to `thickness` (cm).
    #[must_use]
    pub(crate) fn with_thickness(mut self, thickness: f64) -> Self {
        self.thickness = Some(thickness);
        self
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
        let Some((quantity, expression)) = self.parameters.get(&number) else {
            return f64::NAN;
        };
        if self.visiting.borrow().contains(&number) {
            return f64::NAN;
        }
        self.visiting.borrow_mut().push(number);
        let value = self.evaluate_text(expression, quantity.units());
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
        let digits = name.strip_prefix('d')?;
        if digits.starts_with('0') || !digits.bytes().all(|byte| byte.is_ascii_digit()) {
            return None;
        }
        let number: u64 = digits.parse().ok()?;
        let id = u32::try_from(number).ok()?;
        let (quantity, _) = self.parameters.get(&number)?;
        Some(Variable {
            id,
            kind: VariableKind::Number(quantity.unit()),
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
        Entry {
            role,
            quantity,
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
