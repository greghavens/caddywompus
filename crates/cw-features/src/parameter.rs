//! The parameter model (U-GEN4, settled): features own [`ModelParameter`]s, auto-named
//! `d1`, `d2`, ... in the feature's fixed source order.
//!
//! Each modeling class creates its parameters in a fixed source order read from the `Dc*::make`
//! routines (features-a-l.md §24.6); name allocation follows that order. The numbering is a
//! monotonic counter per component:
//!
//! - deleting a parameter does **not** compact the numbering — the box fixture keeps d1
//!   AlongDistance, d2 TaperAngle, d3 HoleDepth, d4 HoleDiameter, d5 TipAngle; switching a
//!   hole target removes d3 **without** compacting d4–d7 (U-GEN4);
//! - deleting the first of two extrusions preserves the later parameters' names, and the next
//!   extrusion allocated d5 and d6 — numbers are never reused.
//!
//! A parameter holds its expression text; [`ModelParameter::value`] evaluates it through
//! `cw-expr`/`cw-units` with the expected unit of its role (lengths in cm, angles in rad,
//! counts/weights unitless — the internal units of §1.7). Editing a parameter expression
//! needs no roll-back (§1.6): it edits the expression and the compute layer recomputes the
//! features after it.
//!
//! The role→quantity mapping below is read off the role names of §24.6; the two roles the
//! section does not pin down (`MidParams`, `Revolutions`) are registered in `UNCERTAIN.md`.

use std::fmt;

use cw_expr::{NoVariables, evaluate_expression};
use cw_units::UnitContext;

use crate::component::ComponentId;
use crate::error::FeatureError;

/// A parameter of a feature, addressed by this id. Ids are allocation-ordered and carry
/// the id of the owning component (finding 2: owner-qualified handles).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ParamId(pub(crate) ComponentId, pub(crate) u32);

impl ParamId {
    /// The raw allocation index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u32 {
        self.1
    }

    /// The component that allocated this id.
    #[inline]
    #[must_use]
    pub const fn component(self) -> ComponentId {
        self.0
    }
}

/// One `ModelParameter`: a named, role-tagged expression owned by a feature.
///
/// The name is the auto-generated `d1`, `d2`, ... label (§24.6); the role is the internal
/// identifier the modeling layer attaches when it creates the parameter (the custom-feature
/// header names two extrude roles and a fillet radius role as examples).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelParameter {
    name: String,
    role: &'static str,
    expression: String,
    comment: Option<String>,
}

impl ModelParameter {
    pub(crate) fn new(name: String, role: &'static str, expression: String) -> Self {
        Self {
            name,
            role,
            expression,
            comment: None,
        }
    }

    /// The auto-generated name (`d1`, `d2`, ...).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The role identifier the modeling layer attached at creation.
    #[must_use]
    pub const fn role(&self) -> &'static str {
        self.role
    }

    /// The parameter expression text.
    #[must_use]
    pub fn expression(&self) -> &str {
        &self.expression
    }

    /// The comment, when one is set.
    #[must_use]
    pub fn comment(&self) -> Option<&str> {
        self.comment.as_deref()
    }

    /// Sets the comment.
    pub fn set_comment(&mut self, comment: Option<&str>) {
        self.comment = comment.map(str::to_owned);
    }

    /// Edits the expression. Editing through a `ModelParameter` needs no roll-back (§1.6):
    /// the expression is replaced and the compute layer recomputes the features after it.
    pub fn set_expression(&mut self, expression: &str) {
        self.expression = expression.to_owned();
    }

    /// The expected unit string of this parameter's role: `cm` for lengths, `rad` for
    /// angles, empty for unitless counts and weights.
    #[must_use]
    pub fn units(&self) -> &'static str {
        role_units(self.role)
    }

    /// Evaluates the expression to a value in internal units (cm for lengths, rad for
    /// angles), with a bare number read in the role's unit (§1.7).
    ///
    /// # Errors
    /// [`FeatureError::InternalValidation`] for a role outside the §24.6 table;
    /// [`FeatureError::Expression`] (code 6) when the expression fails to parse, type-check
    /// or evaluate.
    pub fn value(&self, context: &UnitContext) -> Result<f64, FeatureError> {
        let units = self.units();
        evaluate_expression(&self.expression, units, context, &NoVariables)
            .map_err(|e| FeatureError::Expression(e.to_string()))
    }
}

impl fmt::Display for ModelParameter {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} = {}", self.name, self.expression)
    }
}

/// Roles created unitless by the modeling layer (§24.6): tangency weights, pattern counts.
/// `Revolutions` (coil) is a count but its unitless-ness is a capture item (`UNCERTAIN.md`).
/// (The same set is encoded in [`role_units`]; the table exists for documentation reads.)
pub const UNITLESS_ROLES: &[&str] = &["countU", "TangencyWeight", "Start Weight", "End Weight"];

/// The expected unit string of a role: `cm` for lengths, `rad` for angles, `""` for
/// unitless counts and weights. Read off the §24.6 role list; roles the section does not
/// pin down (`MidParams`) are registered in `UNCERTAIN.md`.
#[must_use]
pub fn role_units(role: &str) -> &'static str {
    match role {
        // Angles (radians internally).
        "TaperAngle"
        | "Side2TaperAngle"
        | "TipAngle"
        | "CSAngle"
        | "Rotate Angle"
        | "Rotation Angle"
        | "Start TakeOff Angle"
        | "End TakeOff Angle"
        | "Angle1"
        | "Angle2"
        | "TotalAngle" => "rad",
        // Unitless counts and weights.
        "countU" | "TangencyWeight" | "Start Weight" | "End Weight" => "",
        // Everything else in the §24.6 list is a length (cm internally), including the
        // chamfer labels that contain a space exactly as §24.6 shows them.
        _ => "cm",
    }
}

/// The component-scoped parameter registry: the monotonic `d1, d2, ...` name allocator and
/// the parameter store. Numbers are never reused and never compacted (U-GEN4).
#[derive(Debug)]
pub struct ParameterRegistry {
    /// The owning component (finding 2: parameter handles are owner-qualified — the
    /// registry allocates them with this id and rejects ids from another component).
    owner: ComponentId,
    /// The next `dN` number to allocate; grows monotonically, never decremented. Starts
    /// at 1: the box fixture's first parameter is `d1` (AlongDistance).
    next: u64,
    /// Parameters by allocation index; `None` marks a deleted parameter (its name stays
    /// burned — deleting one does not compact the numbering).
    params: Vec<Option<ModelParameter>>,
}

impl ParameterRegistry {
    /// An empty registry owned by `owner`.
    #[must_use]
    pub fn new(owner: ComponentId) -> Self {
        Self {
            owner,
            next: 1,
            params: Vec::new(),
        }
    }
    /// Allocates the next parameter name and stores a parameter with the given role and
    /// expression. The name is `d{next}` with `next` incremented; later allocations never
    /// reuse a deleted parameter's number.
    pub fn allocate(&mut self, role: &'static str, expression: &str) -> ParamId {
        let name = format!("d{}", self.next);
        self.next += 1;
        self.params
            .push(Some(ModelParameter::new(name, role, expression.to_owned())));
        ParamId(self.owner, (self.params.len() - 1) as u32)
    }

    /// The parameter with this id, when it is live. Foreign handles resolve to nothing
    /// here (finding 2).
    #[must_use]
    pub fn get(&self, id: ParamId) -> Option<&ModelParameter> {
        if id.component() != self.owner {
            return None;
        }
        self.params
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the parameter with this id, when it is live. Foreign handles
    /// resolve to nothing here (finding 2).
    pub fn get_mut(&mut self, id: ParamId) -> Option<&mut ModelParameter> {
        if id.component() != self.owner {
            return None;
        }
        self.params
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Deletes a parameter. The slot becomes empty and its name is **not** reclaimed: the
    /// numbering is never compacted, so a later allocation continues from the high-water
    /// mark (U-GEN4: deleting d3 leaves d4–d7 with their names). A foreign handle deletes
    /// nothing here (finding 2).
    pub fn remove(&mut self, id: ParamId) -> Option<ModelParameter> {
        if id.component() != self.owner {
            return None;
        }
        let slot = self.params.get_mut(id.index() as usize)?;
        slot.take()
    }

    /// Every live parameter in allocation order (the order `Component.modelParameters`
    /// lists them after an `add`).
    pub fn live(&self) -> impl Iterator<Item = (ParamId, &ModelParameter)> {
        self.params
            .iter()
            .enumerate()
            .filter_map(|(i, p)| p.as_ref().map(|p| (ParamId(self.owner, i as u32), p)))
    }

    /// The number of live parameters.
    #[must_use]
    pub fn len(&self) -> usize {
        self.live().count()
    }

    /// Whether no parameter is live.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;
    use cw_units::{UnitContext, UnitSystem};

    fn ctx() -> UnitContext {
        UnitContext::for_system(UnitSystem::CentimeterGram)
    }

    #[test]
    fn names_are_allocated_d1_d2_in_order() {
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let a = reg.allocate("AlongDistance", "1");
        let b = reg.allocate("TaperAngle", "0");
        assert_eq!(reg.get(a).unwrap().name(), "d1");
        assert_eq!(reg.get(b).unwrap().name(), "d2");
        assert_eq!(reg.get(a).unwrap().role(), "AlongDistance");
    }

    #[test]
    fn deleting_does_not_compact_the_numbering() {
        // U-GEN4 box fixture: d1 AlongDistance, d2 TaperAngle, d3 HoleDepth, d4 HoleDiameter,
        // d5 TipAngle; switching the hole target removes d3 without compacting d4–d7.
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let mut ids = Vec::new();
        for role in [
            "AlongDistance",
            "TaperAngle",
            "HoleDepth",
            "HoleDiameter",
            "TipAngle",
            "CSDiameter",
            "CSAngle",
        ] {
            ids.push(reg.allocate(role, "1"));
        }
        assert_eq!(reg.get(ids[2]).unwrap().name(), "d3");
        reg.remove(ids[2]); // HoleDepth goes away
        assert_eq!(reg.get(ids[3]).unwrap().name(), "d4");
        assert_eq!(reg.get(ids[4]).unwrap().name(), "d5");
        assert_eq!(reg.get(ids[5]).unwrap().name(), "d6");
        assert_eq!(reg.get(ids[6]).unwrap().name(), "d7");
        // The next allocation continues past the high-water mark: never d3 again.
        let next = reg.allocate("Revolutions", "2");
        assert_eq!(reg.get(next).unwrap().name(), "d8");
    }

    #[test]
    fn deleting_the_first_extrusion_preserves_later_names() {
        // U-GEN4 F: two extrusions used d1–d4; deleting the first preserved d3 and d4; a
        // third extrusion allocated d5 and d6.
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let first = [
            reg.allocate("AlongDistance", "1"),
            reg.allocate("TaperAngle", "0"),
        ];
        let second = [
            reg.allocate("AlongDistance", "2"),
            reg.allocate("TaperAngle", "0"),
        ];
        reg.remove(first[0]);
        reg.remove(first[1]);
        assert_eq!(reg.get(second[0]).unwrap().name(), "d3");
        assert_eq!(reg.get(second[1]).unwrap().name(), "d4");
        let third = reg.allocate("AlongDistance", "3");
        assert_eq!(reg.get(third).unwrap().name(), "d5");
    }

    #[test]
    fn values_evaluate_in_internal_units() {
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let len = reg.allocate("AlongDistance", "10 mm");
        let angle = reg.allocate("TaperAngle", "30 deg");
        let bare_len = reg.allocate("HoleDiameter", "2");
        let bare_angle = reg.allocate("TipAngle", "45");
        let weight = reg.allocate("TangencyWeight", "1");
        // mm converts to the internal cm value.
        assert!((reg.get(len).unwrap().value(&ctx()).unwrap() - 1.0).abs() < 1e-9);
        assert!(
            (reg.get(angle).unwrap().value(&ctx()).unwrap() - std::f64::consts::FRAC_PI_6).abs()
                < 1e-9
        );
        // A bare number is read in the role's internal unit (cm / rad): a bare angle is
        // already radians (the API's real numbers are radians).
        assert!((reg.get(bare_len).unwrap().value(&ctx()).unwrap() - 2.0).abs() < 1e-9);
        assert!((reg.get(bare_angle).unwrap().value(&ctx()).unwrap() - 45.0).abs() < 1e-9);
        assert!((reg.get(weight).unwrap().value(&ctx()).unwrap() - 1.0).abs() < 1e-9);
    }

    #[test]
    fn editing_a_parameter_needs_no_roll_back_and_replaces_the_expression() {
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let id = reg.allocate("AlongDistance", "1");
        reg.get_mut(id).unwrap().set_expression("2.5");
        assert_eq!(reg.get(id).unwrap().expression(), "2.5");
        assert!((reg.get(id).unwrap().value(&ctx()).unwrap() - 2.5).abs() < 1e-9);
    }

    #[test]
    fn a_bad_expression_reports_code_6() {
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let id = reg.allocate("AlongDistance", "1 +*");
        let err = reg.get(id).unwrap().value(&ctx()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
    }

    #[test]
    fn chamfer_roles_keep_the_spaces() {
        assert_eq!(role_units("Distance 1"), "cm");
        assert_eq!(role_units("Rotate Angle"), "rad");
        assert_eq!(role_units("Distance"), "cm");
    }
}
