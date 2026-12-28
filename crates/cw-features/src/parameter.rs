//! The parameter model (U-GEN4, settled): features own [`ModelParameter`]s, auto-named
//! `d1`, `d2`, ... in the feature's fixed source order.
//!
//! Each modeling class creates its parameters in a fixed source order read from the
//! modeling classes (features-a-l.md §24.6); name allocation follows that order. The numbering is a
//! monotonic counter per component:
//!
//! - deleting a parameter does **not** compact the numbering — the box fixture keeps d1
//!   AlongDistance, d2 TaperAngle, d3 HoleDepth, d4 HoleDiameter, d5 TipAngle; switching a
//!   hole target removes d3 **without** compacting d4–d7 (U-GEN4);
//! - deleting the first of two extrusions preserves the later parameters' names, and the next
//!   extrusion allocated d5 and d6 — numbers are never reused.
//!
//! A parameter holds its expression text; expressions may reference other parameters of
//! the same component by name (`d1 * 2`, finding 10): [`ParameterRegistry::value`]
//! evaluates through `cw-expr`/`cw-units` with the expected unit of the role (lengths in
//! cm, angles in rad, counts/weights unitless — the internal units of §1.7) and the
//! registry's other live parameters as the variable scope, with dimension and cycle
//! checks. [`ModelParameter::value`] evaluates a standalone expression with no variables
//! — use the registry for expressions that reference parameters. Editing a parameter
//! expression needs no roll-back (§1.6): [`ParameterRegistry::set_expression`] validates
//! the edit and re-evaluates every dependent parameter.
//!
//! The role→quantity mapping below is read off the role names of §24.6: the fillet
//! mid-point position (`MidParams`) and the coil `Revolutions` are unitless.

use std::collections::HashMap;
use std::fmt;

use cw_expr::{
    CompileOptions, ErrorKind, Expected, ExprError, Expression, NoVariables, ResultType, Variable,
    VariableKind, VariableResolver, evaluate_expression, expected_from_units,
};
use cw_units::{ComplexUnit, UnitContext};

use crate::component::{ComponentId, arena_index, counter_next};
use crate::error::FeatureError;

/// A parameter of a feature, addressed by this id. Ids are allocation-ordered and carry
/// the id of the owning component (finding 2: owner-qualified handles). The allocation
/// index is wide (u64) and checked on allocation (finding 14).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ParamId(pub(crate) ComponentId, pub(crate) u64);

impl ParamId {
    /// The raw allocation index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u64 {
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
#[derive(Clone, Debug, PartialEq)]
pub struct ModelParameter {
    name: String,
    role: &'static str,
    expression: String,
    comment: Option<String>,
    /// The exact value (internal units) of a parameter written from a real input:
    /// the expression shows it at the display precision, the value keeps every digit.
    /// Any expression edit drops it.
    exact: Option<f64>,
    /// The unit this parameter is created with when it differs from its role's (a
    /// sweep's path fractions share the extrude distance roles but carry no unit).
    units: Option<&'static str>,
}

impl ModelParameter {
    pub(crate) fn new(name: String, role: &'static str, expression: String) -> Self {
        Self {
            name,
            role,
            expression,
            comment: None,
            exact: None,
            units: None,
        }
    }

    /// Gives the parameter its own unit (`cm`, `rad` or empty), in place of its role's.
    pub(crate) const fn set_units(&mut self, units: &'static str) {
        self.units = Some(units);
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

    /// Gives the parameter another role (an edit that reuses a parameter record
    /// for a different value, such as a chamfer set changing kind).
    pub(crate) const fn set_role(&mut self, role: &'static str) {
        self.role = role;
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
    /// This raw edit stays ungated; `Component::set_parameter_expression` applies the
    /// §1.6 volumetric exception (the two to-mesh role parameters are rollTo-gated) on
    /// top of it.
    pub fn set_expression(&mut self, expression: &str) {
        self.expression = expression.to_owned();
        self.exact = None;
    }

    /// Writes a real value: the display text as the expression, the exact value
    /// (internal units) as the value.
    pub(crate) fn set_real(&mut self, text: &str, value: f64) {
        self.expression = text.to_owned();
        self.exact = Some(value);
    }

    /// The exact value of a parameter written from a real input.
    #[must_use]
    pub(crate) const fn exact(&self) -> Option<f64> {
        self.exact
    }

    /// The expected unit string of this parameter's role: `cm` for lengths, `rad` for
    /// angles, empty for unitless counts and weights.
    #[must_use]
    pub fn units(&self) -> &'static str {
        match self.units {
            Some(units) => units,
            None => role_units(self.role),
        }
    }

    /// Evaluates a **standalone** expression (no parameter references) to a value in
    /// internal units (cm for lengths, rad for angles), with a bare number read in the
    /// role's unit (§1.7).
    ///
    /// An expression that references other parameters (`d1 * 2`) cannot resolve here —
    /// there is no scope: evaluate it through [`ParameterRegistry::value`], which brings
    /// the component's live parameters as the variable scope (finding 10).
    ///
    /// # Errors
    /// [`FeatureError::InternalValidation`] for a role outside the §24.6 table;
    /// [`FeatureError::Expression`] (code 6) when the expression fails to parse, type-check
    /// or evaluate.
    pub fn value(&self, context: &UnitContext) -> Result<f64, FeatureError> {
        if let Some(v) = self.exact {
            return Ok(v);
        }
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
/// `MidParams` (the fillet mid-point position) and `Revolutions` (coil) are unitless.
/// `CountV` is the rectangular pattern's second count.
/// (The same set is encoded in [`role_units`]; the table exists for documentation reads.)
pub const UNITLESS_ROLES: &[&str] = &[
    "countU",
    "CountV",
    "TangencyWeight",
    "Start Weight",
    "End Weight",
    "MidParams",
    "Revolutions",
    "DistanceOne",
    "DistanceTwo",
    "ScaleFactor",
    "ScaleX",
    "ScaleY",
    "ScaleZ",
];

/// The expected unit string of a role: `cm` for lengths, `rad` for angles, `""` for
/// unitless counts and weights. Read off the §24.6 role list. The sketch-driven families
/// (M-Z §9) have no §24.6 row; their roles are the stored system names of the
/// parameters: `AlongAngle`/`AgainstAngle`, `ruledAngle` and `DraftAngle` (Web keeps
/// `rDraftAngle`) are angles, `ScaleFactor`/`ScaleX`/`ScaleY`/`ScaleZ` unitless.
#[must_use]
pub fn role_units(role: &str) -> &'static str {
    match role {
        // Angles (radians internally).
        "TaperAngle"
        | "Side2TaperAngle"
        | "TipAngle"
        | "CSAngle"
        | "Rotate Angle"
        | "RotateAngle"
        | "Rotation Angle"
        | "Start TakeOff Angle"
        | "End TakeOff Angle"
        | "Angle1"
        | "Angle2"
        | "TotalAngle"
        | "AlongAngle"
        | "AgainstAngle"
        | "ruledAngle"
        | "DraftAngle"
        | "rDraftAngle"
        | "BendAngle"
        | "TwistAngle"
        | "SnapRotation"
        | "RetentionAngle"
        | "InsertionAngle"
        | "RampAngle"
        | "CatchAngle"
        | "PlatformDraft"
        | "ClearanceDraft"
        | "LipInsideAngle"
        | "LipOutsideAngle"
        | "FacetAngle"
        | "Boss1DraftAngle"
        | "Boss2DraftAngle"
        | "Boss1HoleDraftAngle"
        | "Boss2HoleDraftAngle"
        | "Boss1SeatDraftAngle"
        | "Boss2SeatDraftAngle"
        | "Boss1SeatAngle"
        | "Boss2SeatAngle"
        | "Boss1RibRotation"
        | "Boss2RibRotation"
        | "Boss1RibAngle"
        | "Boss2RibAngle" => "rad",
        "Boss1RibCount" | "Boss2RibCount" => "",
        // Unitless counts, weights and scale factors.
        "countU" | "CountV" | "TangencyWeight" | "Start Weight" | "End Weight" | "MidParams"
        | "Revolutions" | "DistanceOne" | "DistanceTwo" => "",
        "FacetCount" | "KFactor" | "Overlap" | "ScaleFactor" | "ScaleX" | "ScaleY" | "ScaleZ" => "",
        // Everything else in the §24.6 list is a length (cm internally), including the
        // chamfer labels that contain a space exactly as §24.6 shows them.
        _ => "cm",
    }
}

/// The expression text a real input value becomes when it is written into a parameter of
/// this role. A length or angle role is written in the document's unit for its quantity
/// ([`format_value_with_unit`]: in a millimetre document 1 cm reads `10.00 mm`); a unitless
/// role is written as the shortest number text that reads back to the same value
/// ([`format_bare_value`]: `1`, `2.5`, `0.123456`).
#[must_use]
pub fn format_role_value(
    value: f64,
    role: &str,
    context: &UnitContext,
    settings: &cw_units::DisplaySettings,
) -> String {
    format_units_value(value, role_units(role), context, settings)
}

/// [`format_role_value`] for a parameter of the given unit (`cm`, `rad` or empty).
#[must_use]
pub fn format_units_value(
    value: f64,
    units: &str,
    context: &UnitContext,
    settings: &cw_units::DisplaySettings,
) -> String {
    match units {
        "cm" => format_value_with_unit(value, &context.length, settings),
        "rad" => format_value_with_unit(value, &context.angle, settings),
        _ => format_bare_value(value),
    }
}

/// Decimals a real value is written with when it carries a unit (degrees use the angular
/// precision instead).
pub const UNIT_VALUE_DECIMALS: u32 = 7;

/// A value in a unit, at or below this magnitude (but not zero), is written as zero rather
/// than in scientific form.
const SCIENTIFIC_FLOOR: f64 = 1e-10;
/// A value in a unit below this magnitude is written in scientific form.
const SCIENTIFIC_BELOW: f64 = 1e-4;
/// A value in a unit above this magnitude is written in scientific form.
const SCIENTIFIC_ABOVE: f64 = 99_999.999_9;
/// A value in a unit at or above this magnitude is always written in scientific form.
const SCIENTIFIC_ALWAYS: f64 = 2_147_483_646.0;
/// The bias added to the magnitude before it is rounded to the fixed decimals.
const ROUNDING_BIAS: f64 = 1e-10;

/// A real value written in `unit`: converted from internal units, then written with
/// [`UNIT_VALUE_DECIMALS`] decimals (degrees with the angular precision), trailing zeros
/// hidden down to the minimum precision of `settings` (the point is dropped when only
/// zeros were left), one space and the unit text. With scientific notation on, a value
/// whose magnitude in the unit lies between 1e-10 and 1e-4, above 99999.9999, or at or
/// above 2147483646 is written as a mantissa with the scientific precision, a capital
/// `E` and a signed two-digit exponent (`1.000E-08 mm`), without hiding zeros.
#[must_use]
pub fn format_value_with_unit(
    value: f64,
    unit: &cw_units::ComplexUnit,
    settings: &cw_units::DisplaySettings,
) -> String {
    let v = unit.from_internal(value);
    let is_degree = unit
        .as_simple()
        .filter(|factor| factor.prefix.is_none())
        .is_some_and(|factor| factor.unit == cw_units::SimpleUnit::Degree);
    let decimals = if is_degree {
        settings
            .angular_precision
            .min(cw_units::display::MAX_PRECISION)
    } else {
        UNIT_VALUE_DECIMALS
    };
    let magnitude = v.abs();
    let scientific = settings.scientific_notation
        && v.is_finite()
        && ((magnitude > SCIENTIFIC_FLOOR && magnitude < SCIENTIFIC_BELOW)
            || magnitude > SCIENTIFIC_ABOVE
            || magnitude >= SCIENTIFIC_ALWAYS);
    let mut out = if scientific {
        format_scientific(
            v,
            settings
                .scientific_precision
                .min(cw_units::display::MAX_PRECISION),
        )
    } else {
        let biased = if v.is_finite() {
            v + ROUNDING_BIAS.copysign(v)
        } else {
            v
        };
        let mut text = format!("{biased:.prec$}", prec = decimals as usize);
        hide_trailing_zeros(&mut text, settings.minimum_precision.min(decimals));
        drop_negative_zero(&mut text);
        text
    };
    if !unit.is_unitless() {
        let start = out.len();
        out.push_str(cw_units::display::VALUE_UNIT_SEPARATOR);
        let text_start = out.len();
        cw_units::display::write_unit_text(&mut out, unit, settings);
        if cw_units::display::unit_text_is_attached(&out[text_start..]) {
            out.replace_range(start..text_start, "");
        }
    }
    out
}

/// A real value written without a unit: the shortest number text that reads back to
/// exactly the same value (`1`, `2.5`, `0.123456`); zero is `0`.
#[must_use]
pub fn format_bare_value(value: f64) -> String {
    if value == 0.0 {
        return "0".to_owned();
    }
    format!("{value}")
}

/// The expression a parameter gets when it is created without one: the value with the
/// general precision of `settings`, trailing zeros hidden down to none, and no unit
/// (`1`, `0.5`, `0.123`).
#[must_use]
pub fn format_generated_value(value: f64, settings: &cw_units::DisplaySettings) -> String {
    let decimals = settings
        .general_precision
        .min(cw_units::display::MAX_PRECISION);
    let mut text = format!("{value:.prec$}", prec = decimals as usize);
    hide_trailing_zeros(&mut text, 0);
    drop_negative_zero(&mut text);
    text
}

/// `v` as a mantissa with `precision` decimals, a capital `E` and a signed exponent of at
/// least two digits.
fn format_scientific(v: f64, precision: u32) -> String {
    let text = format!("{v:.prec$e}", prec = precision as usize);
    let Some((mantissa, exponent)) = text.split_once('e') else {
        return text;
    };
    let exponent: i32 = exponent.parse().unwrap_or(0);
    let sign = if exponent < 0 { '-' } else { '+' };
    format!("{mantissa}E{sign}{:02}", exponent.unsigned_abs())
}

/// Removes trailing zeros after the decimal point, keeping at least `minimum` decimals;
/// the point goes when no decimal is left.
fn hide_trailing_zeros(text: &mut String, minimum: u32) {
    let Some(dot) = text.find('.') else {
        return;
    };
    let keep = dot + 1 + minimum as usize;
    while text.len() > keep && text.ends_with('0') {
        text.pop();
    }
    if text.len() == dot + 1 {
        text.pop();
    }
}

/// A value that rounded to zero is written without its minus sign.
fn drop_negative_zero(text: &mut String) {
    if text.starts_with('-') && text[1..].bytes().all(|b| b == b'0' || b == b'.') {
        text.remove(0);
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
        // A number whose name is already taken (by a user parameter named like a model
        // parameter) is skipped and stays used.
        let name = loop {
            let candidate = format!("d{}", self.next);
            // The numbering is checked: an exhausted counter reports before it is
            // written, so no allocation can truncate or reissue an existing number.
            self.next = counter_next(self.next, "parameter number");
            if !self.is_name_taken(&candidate) {
                break candidate;
            }
        };
        self.push(ModelParameter::new(name, role, expression.to_owned()))
    }

    /// Adds a user parameter with a chosen name. Creating it uses up one number of the
    /// shared counter, so the next model parameter starts one higher. An empty or taken
    /// name is a caller mistake (code 3).
    pub fn add_user(&mut self, name: &str, expression: &str) -> Result<ParamId, FeatureError> {
        if name.is_empty() || self.is_name_taken(name) {
            return Err(FeatureError::InvalidArgument("name"));
        }
        self.next = counter_next(self.next, "parameter number");
        Ok(self.push(ModelParameter::new(
            name.to_owned(),
            "",
            expression.to_owned(),
        )))
    }

    /// Whether a live parameter already carries this name.
    #[must_use]
    pub fn is_name_taken(&self, name: &str) -> bool {
        self.live().any(|(_, p)| p.name() == name)
    }

    fn push(&mut self, parameter: ModelParameter) -> ParamId {
        let index = arena_index(self.params.len());
        self.params.push(Some(parameter));
        ParamId(self.owner, index)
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
            .filter_map(|(i, p)| p.as_ref().map(|p| (ParamId(self.owner, i as u64), p)))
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

    /// The value of parameter `id` in internal units, with the registry's other live
    /// parameters as the variable scope (finding 10): an expression may reference
    /// parameters by name (`d1 * 2`). References resolve against the live parameters;
    /// the expected unit of the role gives the dimension check; a self reference or a
    /// cycle through other parameters is refused.
    ///
    /// # Errors
    /// [`FeatureError::InternalValidation`] for a foreign or unknown handle;
    /// [`FeatureError::Expression`] (code 6) when a referenced name does not resolve, a
    /// dimension does not match, the expression references itself, the dependency graph
    /// contains a cycle, or evaluation fails.
    pub fn value(&self, id: ParamId, context: &UnitContext) -> Result<f64, FeatureError> {
        let mut visiting = Vec::new();
        let mut memo = HashMap::new();
        self.value_rec(id, context, &mut visiting, &mut memo)
    }

    /// One step of [`ParameterRegistry::value`]: `visiting` holds the parameter indices
    /// on the current evaluation path (a repeat is the cycle), `memo` the settled values.
    fn value_rec(
        &self,
        id: ParamId,
        context: &UnitContext,
        visiting: &mut Vec<u64>,
        memo: &mut HashMap<u64, f64>,
    ) -> Result<f64, FeatureError> {
        if id.component() != self.owner {
            return Err(FeatureError::InternalValidation(
                "value of a foreign parameter",
            ));
        }
        if let Some(v) = memo.get(&id.index()) {
            return Ok(*v);
        }
        let p = self.get(id).ok_or(FeatureError::Expression(
            "reference to a deleted or unknown parameter".to_owned(),
        ))?;
        if let Some(v) = p.exact() {
            memo.insert(id.index(), v);
            return Ok(v);
        }
        if visiting.contains(&id.index()) {
            return Err(FeatureError::Expression(format!(
                "circular parameter reference through {}",
                p.name()
            )));
        }
        visiting.push(id.index());
        // Compile: name resolution against the live parameters, dimension check against
        // the role's unit, self reference refused (SameVariableUsed).
        let expected = expected_from_units(p.units(), context)
            .map_err(|e| FeatureError::Expression(e.to_string()))?;
        let opts = CompileOptions {
            context: context.clone(),
            expected,
            self_name: Some(p.name()),
            ..CompileOptions::default()
        };
        let scope = RegistryScope { reg: self, context };
        let compiled = Expression::compile(p.expression(), &opts, &scope)
            .map_err(|e| FeatureError::Expression(e.to_string()))?;
        // Every referenced parameter settles first (recursive, cycle-checked), then this
        // one evaluates against their values.
        let mut values = vec![f64::NAN; self.params.len()];
        for var in compiled.variables() {
            // cw-expr's Variable.id is a settled u32 (external): resolve guarantees it
            // carries a real parameter index (finding 14), so widening it is lossless.
            let v = self.value_rec(ParamId(self.owner, var.id as u64), context, visiting, memo)?;
            values[var.id as usize] = v;
        }
        visiting.pop();
        let v = compiled
            .evaluate(&values)
            .map_err(|e| FeatureError::Expression(e.to_string()))?;
        memo.insert(id.index(), v);
        Ok(v)
    }

    /// Evaluates a free-standing expression (one not stored in the registry, such as
    /// an add-time feature input) in internal units, with the registry's live
    /// parameters as the variable scope: `text` may reference them by name
    /// (`d1 * 2`). A bare number reads in `units`; the dimension of the result must
    /// match `units`. Each referenced parameter settles through
    /// [`ParameterRegistry::value`] (its own cycle check applies).
    ///
    /// # Errors
    /// [`FeatureError::Expression`] (code 6) when a referenced name does not resolve,
    /// a dimension does not match, a referenced parameter does not evaluate, or the
    /// expression does not parse or evaluate.
    pub fn evaluate(
        &self,
        text: &str,
        units: &str,
        context: &UnitContext,
    ) -> Result<f64, FeatureError> {
        let expected = expected_from_units(units, context)
            .map_err(|e| FeatureError::Expression(e.to_string()))?;
        let opts = CompileOptions {
            context: context.clone(),
            expected,
            ..CompileOptions::default()
        };
        let scope = RegistryScope { reg: self, context };
        let compiled = Expression::compile(text, &opts, &scope)
            .map_err(|e| FeatureError::Expression(e.to_string()))?;
        // A text result has no numeric value (the shared evaluator's rule).
        if compiled.result_type() == ResultType::Text {
            return Err(FeatureError::Expression(
                ExprError::new(ErrorKind::UnitMismatch).to_string(),
            ));
        }
        let mut values = vec![f64::NAN; self.params.len()];
        for var in compiled.variables() {
            // resolve guarantees a real parameter index (see `value_rec`).
            values[var.id as usize] = self.value(ParamId(self.owner, var.id as u64), context)?;
        }
        compiled
            .evaluate(&values)
            .map_err(|e| FeatureError::Expression(e.to_string()))
    }

    /// Edits the expression of `id` and propagates the change (finding 10): the new
    /// expression is validated against the registry scope — names resolve, dimensions
    /// match, no self reference, no cycle — and every parameter that (transitively)
    /// depends on it is re-evaluated. Editing needs no roll-back (§1.6). On failure the
    /// previous expression is restored and nothing changes.
    ///
    /// # Errors
    /// As [`ParameterRegistry::value`], plus [`FeatureError::InternalValidation`] for a
    /// foreign or unknown handle; the error of a dependent that no longer evaluates.
    pub fn set_expression(
        &mut self,
        id: ParamId,
        expression: &str,
        context: &UnitContext,
    ) -> Result<(), FeatureError> {
        if id.component() != self.owner || self.get(id).is_none() {
            return Err(FeatureError::InternalValidation(
                "set_expression of a foreign or unknown parameter",
            ));
        }
        let old = self
            .get(id)
            .expect("live just checked")
            .expression()
            .to_owned();
        // The affected set: every parameter whose expression references `id`,
        // transitively — computed before the edit (an expression edit changes no other
        // expression, so the pre-edit graph is the affected set).
        let affected = self.affected_by(id, context);
        self.get_mut(id).expect("live").set_expression(expression);
        let result = (|| -> Result<(), FeatureError> {
            self.value(id, context)?;
            for dep in &affected {
                self.value(*dep, context)?;
            }
            Ok(())
        })();
        match result {
            Ok(()) => Ok(()),
            Err(e) => {
                self.get_mut(id).expect("live").set_expression(&old);
                Err(e)
            }
        }
    }

    /// The parameters that (transitively) reference `id`, in discovery order: the BFS
    /// runs backwards along the reference graph from `id`.
    fn affected_by(&self, id: ParamId, context: &UnitContext) -> Vec<ParamId> {
        let graph = self.reference_graph(context);
        let mut affected = Vec::new();
        let mut seen = vec![false; graph.len()];
        let mut stack = vec![id.index()];
        while let Some(current) = stack.pop() {
            for (i, deps) in graph.iter().enumerate() {
                if !seen[i] && deps.contains(&current) {
                    seen[i] = true;
                    affected.push(ParamId(self.owner, i as u64));
                    stack.push(i as u64);
                }
            }
        }
        affected
    }

    /// Per-parameter reference lists (allocation index → the parameters its expression
    /// references): each live expression compiled against the registry scope. A
    /// parameter whose expression does not compile (a reference to a deleted parameter)
    /// contributes no edges.
    fn reference_graph(&self, context: &UnitContext) -> Vec<Vec<u64>> {
        self.params
            .iter()
            .map(|slot| {
                let Some(p) = slot.as_ref() else {
                    return Vec::new();
                };
                let expected = match expected_from_units(p.units(), context) {
                    Ok(e) => e,
                    Err(_) => return Vec::new(),
                };
                let opts = CompileOptions {
                    context: context.clone(),
                    expected,
                    self_name: Some(p.name()),
                    ..CompileOptions::default()
                };
                let scope = RegistryScope { reg: self, context };
                match Expression::compile(p.expression(), &opts, &scope) {
                    Ok(compiled) => compiled.variables().iter().map(|v| v.id as u64).collect(),
                    Err(_) => Vec::new(),
                }
            })
            .collect()
    }
}

/// The compile-time scope of a registry-backed expression (finding 10): names resolve
/// against the live parameters, exact match, case-sensitive; the kind carries the role's
/// internal unit so the dimension check works.
struct RegistryScope<'a> {
    reg: &'a ParameterRegistry,
    context: &'a UnitContext,
}

impl VariableResolver for RegistryScope<'_> {
    fn resolve(&self, name: &str) -> Option<Variable> {
        let (index, p) = self
            .reg
            .params
            .iter()
            .enumerate()
            .filter_map(|(i, p)| p.as_ref().map(|p| (i, p)))
            .find(|(_, p)| p.name() == name)?;
        let kind = match expected_from_units(p.units(), self.context) {
            Ok(Expected::Unit(u)) => VariableKind::Number(u),
            _ => VariableKind::Number(ComplexUnit::UNITLESS),
        };
        Some(Variable {
            // cw-expr's Variable.id is a settled u32 (external): a parameter index
            // beyond it cannot be addressed by an expression — report the exhaustion
            // rather than silently aliasing two parameters onto one variable (finding
            // 14). Unreachable while the registry holds fewer than 2^32 parameters.
            id: u32::try_from(index).expect("parameter index exceeds a u32 variable id"),
            kind,
            configured: false,
            // The current value is needed only when a variable is the exponent of a
            // dimensioned value; the evaluation settles values in dependency order.
            value: None,
        })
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

    #[test]
    fn sketch_driven_roles_carry_their_kinds() {
        // Angles read a bare number in radians.
        for role in [
            "AlongAngle",
            "AgainstAngle",
            "ruledAngle",
            "DraftAngle",
            "rDraftAngle",
        ] {
            assert_eq!(role_units(role), "rad", "{role}");
        }
        // The scale factors are unitless.
        for role in ["ScaleFactor", "ScaleX", "ScaleY", "ScaleZ"] {
            assert_eq!(role_units(role), "", "{role}");
            assert!(UNITLESS_ROLES.contains(&role));
        }
        // Lengths stay centimetres.
        for role in [
            "ruledDistance",
            "Thickness",
            "Depth",
            "FilletRadius",
            "innerThickness",
            "outerThickness",
            "rDistance",
            "rThickness",
            "rDepth",
            "rFilletRadius",
            "rParamInnerThickness",
            "rParamOuterThickness",
        ] {
            assert_eq!(role_units(role), "cm", "{role}");
        }
        // A bare number in an angle role reads in radians, in a factor role
        // as a plain number.
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let angle = reg.allocate("AlongAngle", "1.5");
        assert!((reg.value(angle, &ctx()).unwrap() - 1.5).abs() < 1e-12);
        let factor = reg.allocate("ScaleFactor", "2");
        assert!((reg.value(factor, &ctx()).unwrap() - 2.0).abs() < 1e-12);
    }

    #[test]
    fn expressions_reference_other_parameters() {
        // Finding 10: `d1 * 2` evaluates through the registry scope — the review's
        // fixture failed because evaluation always used NoVariables.
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let d1 = reg.allocate("AlongDistance", "3");
        let d2 = reg.allocate("AlongDistance", "d1 * 2");
        assert!((reg.value(d2, &ctx()).unwrap() - 6.0).abs() < 1e-9);
        // The referenced parameter keeps its own value.
        assert!((reg.value(d1, &ctx()).unwrap() - 3.0).abs() < 1e-9);
    }

    #[test]
    fn a_dimension_mismatch_is_refused() {
        // Finding 10: the expected unit of the role is the dimension check — a length
        // referenced from an angle parameter does not fit.
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        reg.allocate("AlongDistance", "5");
        let angle = reg.allocate("TaperAngle", "d1");
        let err = reg.value(angle, &ctx()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
    }

    #[test]
    fn free_expressions_evaluate_against_the_registry_scope() {
        // A free-standing expression (an add-time feature input) resolves named
        // parameters like a stored one: `d1 * 2` with d1 = 3 reads 6; an angle
        // expression references an angle parameter; an unknown name, a dimension
        // mismatch and a text result fail code 6.
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        reg.allocate("AlongDistance", "3");
        reg.allocate("TaperAngle", "90 deg");
        assert!((reg.evaluate("d1 * 2", "cm", &ctx()).unwrap() - 6.0).abs() < 1e-9);
        assert!(
            (reg.evaluate("d2 / 2", "rad", &ctx()).unwrap() - std::f64::consts::FRAC_PI_4).abs()
                < 1e-9
        );
        for bad in ["nope * 2", "d2 + 1 cm", "'text'"] {
            let err = reg.evaluate(bad, "rad", &ctx()).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::ExpressionError, "{bad}");
        }
    }

    #[test]
    fn a_cycle_is_refused() {
        // Finding 10: d1 → d2 → d1 is a cycle, refused with code 6.
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let d1 = reg.allocate("AlongDistance", "d2 * 2");
        let d2 = reg.allocate("AlongDistance", "d1 + 1");
        let err = reg.value(d1, &ctx()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
        assert!(err.message().contains("circular"));
        // The other end of the cycle fails the same way.
        let err = reg.value(d2, &ctx()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
    }

    #[test]
    fn a_self_reference_is_refused_and_the_edit_restores() {
        // Finding 10: an edit whose expression references its own parameter is refused
        // (SameVariableUsed) and the previous expression survives.
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let d1 = reg.allocate("AlongDistance", "2");
        let err = reg.set_expression(d1, "d1 * 2", &ctx()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
        assert_eq!(reg.get(d1).unwrap().expression(), "2");
    }

    #[test]
    fn an_edit_propagates_to_dependents_without_roll_back() {
        // Finding 10: editing d1 re-evaluates d2 (the dependent) — the dependency change
        // propagates, and no roll-back is needed (§1.6).
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let d1 = reg.allocate("AlongDistance", "2");
        let d2 = reg.allocate("AlongDistance", "d1 * 3");
        assert!((reg.value(d2, &ctx()).unwrap() - 6.0).abs() < 1e-9);
        reg.set_expression(d1, "5", &ctx()).unwrap();
        assert!((reg.value(d2, &ctx()).unwrap() - 15.0).abs() < 1e-9);
    }

    #[test]
    fn an_edit_that_breaks_a_dependent_restores_the_previous_expression() {
        // Finding 10: routing d1 through d2 closes a cycle — the edit is refused, the
        // dependent keeps evaluating, and nothing changed.
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let d1 = reg.allocate("AlongDistance", "2");
        let d2 = reg.allocate("AlongDistance", "d1 * 3");
        let err = reg.set_expression(d1, "d2 * 2", &ctx()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
        assert_eq!(reg.get(d1).unwrap().expression(), "2");
        assert!((reg.value(d2, &ctx()).unwrap() - 6.0).abs() < 1e-9);
    }

    #[test]
    fn a_reference_to_a_deleted_parameter_fails() {
        // Finding 10: names resolve against live parameters only — deleting the
        // referenced parameter breaks the expression (code 6), it does not silently
        // evaluate to zero.
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let d1 = reg.allocate("AlongDistance", "3");
        let d2 = reg.allocate("AlongDistance", "d1 * 2");
        reg.remove(d1);
        let err = reg.value(d2, &ctx()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
    }

    #[test]
    fn a_foreign_handle_cannot_be_edited_or_evaluated() {
        // Finding 2 owner scoping holds for the registry-backed path too.
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        let d1 = reg.allocate("AlongDistance", "3");
        let foreign = ParamId(ComponentId(9999), d1.index());
        assert!(reg.value(foreign, &ctx()).is_err());
        assert!(reg.set_expression(foreign, "1", &ctx()).is_err());
    }

    #[test]
    #[should_panic(expected = "parameter number counter exhausted")]
    fn the_parameter_counter_reports_exhaustion() {
        // Finding 14: the monotonic dN numbering is checked — an exhausted counter
        // reports instead of wrapping and reissuing a number.
        let mut reg = ParameterRegistry::new(ComponentId::NULL);
        reg.next = u64::MAX;
        reg.allocate("AlongDistance", "0");
    }
}
