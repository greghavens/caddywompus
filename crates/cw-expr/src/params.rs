//! A table of named parameters whose expressions reference each other: name rules, dependency
//! tracking, cycle detection, all-or-nothing edits and recompute in dependency order.

use std::collections::HashMap;

use cw_units::{
    ComplexUnit, DisplaySettings, FootAndInchDisplay, UnitContext, format_internal_value,
    parse_unit,
};

use crate::ast::{NodeId, NodeKind};
use crate::compile::{
    CompileOptions, Expected, Expression, Variable, VariableKind, VariableResolver, lookup_in,
};
use crate::error::{ErrorKind, ExprError, PARAMETER_REFERENCED_BY_OTHER_PARAMETER_ERROR};
use crate::functions::{Constant, Function};
use crate::lexer::{LexOptions, Tok, tokenize};
use crate::parser::{Lookup, ParseOptions, parse_with, unit_name};
use crate::policy;
use crate::text::literal_text_to_expression;
use crate::vm::VariableValues;

/// Index of a parameter in a [`ParameterTable`]; stable for the parameter's lifetime.
pub type ParamId = u32;

/// Marks a parameter without an edit in a batch.
const NO_EDIT: u32 = u32::MAX;

/// Who owns a parameter.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ParameterKind {
    /// Created by the user.
    User,
    /// Created by a feature, sketch dimension, joint or other object.
    Model,
}

/// The value type of a parameter.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ParameterUnit {
    /// A number in this unit (the unitless unit for a unitless parameter).
    Number(ComplexUnit),
    /// Text.
    Text,
}

/// A failed parameter-table operation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ParameterError {
    /// The name is not a valid parameter name.
    InvalidName,
    /// Another parameter already has the name.
    DuplicateName,
    /// No parameter has this id.
    NotFound,
    /// The unit string is not a unit.
    BadUnit,
    /// The expression failed (parse, compile, unit, cycle or evaluation error).
    Expression(ExprError),
    /// Other parameters reference the parameter, so it cannot be deleted.
    Referenced,
    /// A numeric operation on a text parameter.
    NotNumeric,
    /// A text operation on a numeric parameter.
    NotText,
}

impl ParameterError {
    /// The API error code of a parameter setter (expression, value or batch): 200 for a
    /// deletion blocked by references, 3 (bad API call) for every other failure, cyclic and
    /// self references included.
    #[must_use]
    pub fn api_code(&self) -> i32 {
        match self {
            ParameterError::Referenced => PARAMETER_REFERENCED_BY_OTHER_PARAMETER_ERROR,
            _ => 3,
        }
    }

    /// The API error code of a failed parameter creation from text with unit text `unit`: an
    /// expression that does not parse or evaluate is an expression error (6) when a unit is
    /// given; an empty expression and every name or unit failure is a bad API call (3).
    #[must_use]
    pub fn add_api_code(&self, unit: &str) -> i32 {
        match self {
            ParameterError::Expression(e)
                if !unit.is_empty() && e.kind != ErrorKind::ExpressionIsEmpty =>
            {
                cw_units::EXPRESSION_ERROR_CODE
            }
            _ => 3,
        }
    }

    /// The API error code of a batch edit that fails: a bad API call (3) whatever the cause.
    #[must_use]
    pub const fn batch_api_code(&self) -> i32 {
        3
    }
}

impl core::fmt::Display for ParameterError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            ParameterError::InvalidName => f.write_str("invalid parameter name"),
            ParameterError::DuplicateName => f.write_str("parameter name already used"),
            ParameterError::NotFound => f.write_str("no such parameter"),
            ParameterError::BadUnit => f.write_str("invalid unit"),
            ParameterError::Expression(e) => write!(f, "{e}"),
            ParameterError::Referenced => f.write_str("parameter is referenced by others"),
            ParameterError::NotNumeric => f.write_str("parameter is not numeric"),
            ParameterError::NotText => f.write_str("parameter is not text"),
        }
    }
}

impl std::error::Error for ParameterError {}

impl From<ExprError> for ParameterError {
    fn from(e: ExprError) -> Self {
        ParameterError::Expression(e)
    }
}

/// Whether a name may be used for a new parameter: one bare word (no whitespace or
/// punctuation; `_`, `°`, `$`, `µ` and `"` count as name characters; it does not start with a
/// digit) that is not a unit spelling (prefixed units included, so `mm` is not a valid name),
/// a function or a numeric constant. `and` and `or` are operators, not words; `true`, `false`
/// and `xor` are valid names.
#[must_use]
pub fn is_valid_parameter_name(name: &str) -> bool {
    let toks = tokenize(name, LexOptions::default());
    let [first, end] = toks.as_slice() else {
        return false;
    };
    first.tok == Tok::Name
        && end.tok == Tok::End
        && first.start == 0
        && first.end as usize == name.len()
        && Function::from_name(name).is_none()
        && Constant::from_name(name).is_none()
        && unit_name(name).is_none()
}

/// One parameter.
#[derive(Debug, Clone)]
pub struct Parameter {
    name: String,
    kind: ParameterKind,
    unit_text: String,
    unit: ParameterUnit,
    expression: String,
    compiled: Option<Expression>,
    error: Option<ExprError>,
    comment: String,
    favorite: bool,
    configured: bool,
    deps: Vec<ParamId>,
    /// The unit bare numbers of the expression are read in (`None` for text).
    bare_unit: Option<ComplexUnit>,
    version: u32,
}

impl Parameter {
    /// The name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// User or model parameter.
    #[must_use]
    pub fn kind(&self) -> ParameterKind {
        self.kind
    }

    /// The unit text as given (`""` for unitless, `"Text"` for text).
    #[must_use]
    pub fn unit_text(&self) -> &str {
        &self.unit_text
    }

    /// The value type and unit.
    #[must_use]
    pub fn unit(&self) -> ParameterUnit {
        self.unit.clone()
    }

    /// The expression text: the rebuilt form of the text last set, or the text as given when
    /// it does not compile.
    #[must_use]
    pub fn expression(&self) -> &str {
        &self.expression
    }

    /// The compiled expression, `None` while the text does not compile.
    #[must_use]
    pub fn compiled(&self) -> Option<&Expression> {
        self.compiled.as_ref()
    }

    /// Why the parameter is in error: its text does not compile, or its last evaluation
    /// failed. `None` when its value is current.
    #[must_use]
    pub fn error(&self) -> Option<&ExprError> {
        self.error.as_ref()
    }

    /// The expression-language version the text is read with.
    #[must_use]
    pub fn version(&self) -> u32 {
        self.version
    }

    /// The comment.
    #[must_use]
    pub fn comment(&self) -> &str {
        &self.comment
    }

    /// Whether the parameter is a favorite.
    #[must_use]
    pub fn is_favorite(&self) -> bool {
        self.favorite
    }

    /// Whether a configuration table drives the parameter.
    #[must_use]
    pub fn is_configured(&self) -> bool {
        self.configured
    }

    /// The parameters this one references directly.
    #[must_use]
    pub fn dependencies(&self) -> &[ParamId] {
        &self.deps
    }
}

/// An edit in a batch.
#[derive(Debug, Clone, PartialEq)]
pub enum ParameterEdit {
    /// New expression text.
    Expression(String),
    /// New value in internal units (written as an expression in the parameter's unit).
    Value(f64),
    /// New text value (written as a quoted literal).
    TextValue(String),
}

/// Parameters with expressions, values in internal units, and the dependency graph between
/// them.
///
/// An edit is refused, changing nothing, when the edited text does not parse, does not fit the
/// parameter's unit, names a missing parameter or forms a cycle. Otherwise it is accepted and
/// everything downstream recomputes; a parameter that then fails to evaluate (a non-finite
/// value, a division by zero) keeps its text and its last good value and is marked in error
/// ([`Parameter::error`]) until a later recompute succeeds.
#[derive(Debug, Clone)]
pub struct ParameterTable {
    context: UnitContext,
    settings: DisplaySettings,
    slots: Vec<Option<Parameter>>,
    by_name: HashMap<String, ParamId>,
    values: Vec<f64>,
    texts: Vec<Option<String>>,
    order: Vec<ParamId>,
}

/// Name lookup and values of a table, with values that may be tentative.
struct Scope<'a> {
    table: &'a ParameterTable,
    values: &'a [f64],
    texts: &'a [Option<String>],
    /// Tentative text values that replace those in `texts`.
    text_overrides: &'a [(ParamId, Option<String>)],
}

impl VariableResolver for Scope<'_> {
    fn resolve(&self, name: &str) -> Option<Variable> {
        let id = *self.table.by_name.get(name)?;
        let p = self.table.slots[id as usize].as_ref()?;
        Some(Variable {
            id,
            kind: match p.unit {
                ParameterUnit::Number(ref u) => VariableKind::Number(u.clone()),
                ParameterUnit::Text => VariableKind::Text,
            },
            configured: p.configured,
            value: self.values.get(id as usize).copied(),
        })
    }
}

impl VariableValues for Scope<'_> {
    fn number(&self, id: u32) -> f64 {
        self.values.get(id as usize).copied().unwrap_or(f64::NAN)
    }

    fn text(&self, id: u32) -> Option<&str> {
        match self.text_overrides.iter().rev().find(|(i, _)| *i == id) {
            Some((_, t)) => t.as_deref(),
            None => self.texts.get(id as usize)?.as_deref(),
        }
    }
}

impl VariableResolver for ParameterTable {
    fn resolve(&self, name: &str) -> Option<Variable> {
        self.scope().resolve(name)
    }
}

impl VariableValues for ParameterTable {
    fn number(&self, id: u32) -> f64 {
        self.values.get(id as usize).copied().unwrap_or(f64::NAN)
    }

    fn text(&self, id: u32) -> Option<&str> {
        self.texts.get(id as usize)?.as_deref()
    }
}

fn parse_parameter_unit(unit: &str) -> Result<ParameterUnit, ParameterError> {
    if unit == policy::TEXT_UNIT {
        return Ok(ParameterUnit::Text);
    }
    parse_unit(unit)
        .map(ParameterUnit::Number)
        .map_err(|_| ParameterError::BadUnit)
}

/// What to compile a parameter's text as.
#[derive(Clone)]
struct Target<'n> {
    name: &'n str,
    unit: ParameterUnit,
    bare_unit: Option<ComplexUnit>,
    version: u32,
}

impl ParameterTable {
    /// An empty table in a unit context.
    #[must_use]
    pub fn new(context: UnitContext) -> Self {
        Self {
            context,
            settings: DisplaySettings::default(),
            slots: Vec::new(),
            by_name: HashMap::new(),
            values: Vec::new(),
            texts: Vec::new(),
            order: Vec::new(),
        }
    }

    /// The unit context.
    #[must_use]
    pub fn context(&self) -> &UnitContext {
        &self.context
    }

    /// Display settings: the decimal mark and unit names of rebuilt expression text, and
    /// whether a lone `N/D` is one number (fractional length display).
    #[must_use]
    pub fn display_settings(&self) -> &DisplaySettings {
        &self.settings
    }

    /// Sets the display settings and recomputes.
    pub fn set_display_settings(&mut self, settings: DisplaySettings) {
        self.settings = settings;
        self.recompute_all();
    }

    fn scope(&self) -> Scope<'_> {
        Scope {
            table: self,
            values: &self.values,
            texts: &self.texts,
            text_overrides: &[],
        }
    }

    /// Number of parameters.
    #[must_use]
    pub fn len(&self) -> usize {
        self.by_name.len()
    }

    /// Whether the table is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.by_name.is_empty()
    }

    /// A parameter.
    #[must_use]
    pub fn get(&self, id: ParamId) -> Option<&Parameter> {
        self.slots.get(id as usize)?.as_ref()
    }

    fn get_or(&self, id: ParamId) -> Result<&Parameter, ParameterError> {
        self.get(id).ok_or(ParameterError::NotFound)
    }

    /// The id of the parameter with this exact name.
    #[must_use]
    pub fn id_by_name(&self, name: &str) -> Option<ParamId> {
        self.by_name.get(name).copied()
    }

    /// Ids of all parameters in creation order.
    pub fn ids(&self) -> impl Iterator<Item = ParamId> + '_ {
        self.slots
            .iter()
            .enumerate()
            .filter(|(_, s)| s.is_some())
            .map(|(i, _)| i as ParamId)
    }

    /// The parameters in evaluation order (every parameter after the ones it references).
    #[must_use]
    pub fn evaluation_order(&self) -> &[ParamId] {
        &self.order
    }

    /// Values in internal units, indexed by id (NaN for text and deleted parameters).
    #[must_use]
    pub fn values(&self) -> &[f64] {
        &self.values
    }

    /// The value in internal units: the last value that evaluated, 0 if none ever did.
    ///
    /// # Errors
    /// [`ParameterError::NotFound`], [`ParameterError::NotNumeric`] for a text parameter.
    pub fn value(&self, id: ParamId) -> Result<f64, ParameterError> {
        let p = self.get_or(id)?;
        if p.unit == ParameterUnit::Text {
            return Err(ParameterError::NotNumeric);
        }
        Ok(self.values[id as usize])
    }

    /// The value of a text parameter.
    ///
    /// # Errors
    /// [`ParameterError::NotFound`], [`ParameterError::NotText`] for a numeric parameter.
    pub fn text_value(&self, id: ParamId) -> Result<&str, ParameterError> {
        let p = self.get_or(id)?;
        if p.unit != ParameterUnit::Text {
            return Err(ParameterError::NotText);
        }
        Ok(self.texts[id as usize].as_deref().unwrap_or(""))
    }

    /// The parameters that reference this one directly.
    #[must_use]
    pub fn dependents(&self, id: ParamId) -> Vec<ParamId> {
        self.ids()
            .filter(|&o| {
                self.slots[o as usize]
                    .as_ref()
                    .is_some_and(|p| p.deps.contains(&id))
            })
            .collect()
    }

    /// Whether the parameter can be deleted: nothing references it.
    #[must_use]
    pub fn is_deletable(&self, id: ParamId) -> bool {
        self.get(id).is_some() && self.dependents(id).is_empty()
    }

    /// The unit bare numbers are read in: a user parameter's own unit; for a model parameter a
    /// simple unit is replaced by the document's active unit of that kind.
    fn bare_unit_of(&self, kind: ParameterKind, unit: ParameterUnit) -> Option<ComplexUnit> {
        match (kind, unit) {
            (_, ParameterUnit::Text) => None,
            (ParameterKind::User, ParameterUnit::Number(u)) => Some(u),
            (ParameterKind::Model, ParameterUnit::Number(u)) => {
                Some(policy::model_bare_number_unit(&u, &self.context))
            }
        }
    }

    fn compile_options<'n>(&self, t: &Target<'n>) -> CompileOptions<'n> {
        let expected = match (t.unit.clone(), t.bare_unit.clone()) {
            (ParameterUnit::Text, _) => Expected::Text,
            (ParameterUnit::Number(_), Some(b)) => Expected::Unit(b),
            (ParameterUnit::Number(u), None) => Expected::Unit(u),
        };
        CompileOptions {
            context: self.context.clone(),
            expected,
            self_name: Some(t.name),
            allow_configured: true,
            version: t.version,
            fractional_lengths: self.settings.length_display != FootAndInchDisplay::Decimal,
        }
    }

    /// Compiles a parameter's text as it is.
    fn compile(
        &self,
        t: &Target<'_>,
        text: &str,
        scope: &Scope<'_>,
    ) -> Result<Expression, ExprError> {
        Expression::compile(text, &self.compile_options(t), scope)
    }

    /// Compiles a parameter's new text and rebuilds it: the stored text is the rebuilt form
    /// (`5` on an inch parameter is stored as `5 in`).
    fn compile_rebuilt(
        &self,
        t: &Target<'_>,
        text: &str,
        scope: &Scope<'_>,
    ) -> Result<Expression, ExprError> {
        let e = self.compile(t, text, scope)?;
        let mut rebuilt = String::new();
        e.write_standardized_with(&mut rebuilt, &self.settings);
        if rebuilt == text || rebuilt.is_empty() {
            return Ok(e);
        }
        Ok(self.compile(t, &rebuilt, scope).unwrap_or(e))
    }

    fn evaluate_into(
        &self,
        e: &Expression,
        unit: ParameterUnit,
        scope: &Scope<'_>,
    ) -> Result<(f64, Option<String>), ExprError> {
        match unit {
            ParameterUnit::Text => Ok((f64::NAN, Some(e.evaluate_text(scope)?))),
            ParameterUnit::Number(_) => Ok((e.evaluate(scope)?, None)),
        }
    }

    /// The text the value setter writes: the value in the parameter's unit with 7 decimals and
    /// trailing zeros hidden, then the unit (`25.4 mm`, `5 / s`); a unitless value with 17
    /// significant digits.
    fn value_text(&self, value: f64, u: &ComplexUnit) -> Result<String, ParameterError> {
        let mut expr = String::new();
        if u.is_unitless() {
            format_internal_value(value, "", true, &self.settings, &self.context, &mut expr)
        } else {
            // The canonical unit text reads back as the same unit (`1 / s` as `/ s`).
            let mut canonical = String::new();
            let _ = u.write_canonical(&mut canonical);
            let fixed = DisplaySettings {
                general_precision: policy::VALUE_TEXT_PRECISION,
                minimum_precision: 0,
                scientific_notation: false,
                hide_trailing_zeros: true,
                decimal_point_is_full_stop: true,
                ..self.settings
            };
            format_internal_value(value, &canonical, false, &fixed, &self.context, &mut expr)
                .map(|()| crate::format::write_unit_after_number(&mut expr, u))
        }
        .map_err(|_| ParameterError::BadUnit)?;
        Ok(expr)
    }

    /// Adds a user parameter (the parameter table's add entry with a string value).
    ///
    /// `unit` is a unit string, `""` for a unitless parameter or `"Text"` for a text parameter
    /// (whose expression must be text, such as a quoted literal). Bare numbers are read in
    /// `unit` (an empty unit stays unitless), and the expression is stored in its rebuilt form,
    /// so `"5"` in inches is stored as `5 in`. A unitless parameter is created even when its
    /// text does not compile or evaluate: it is then in error with value 0.
    ///
    /// # Errors
    /// [`ParameterError::InvalidName`], [`ParameterError::DuplicateName`],
    /// [`ParameterError::BadUnit`], or the expression's error (a parameter with a unit).
    pub fn add(
        &mut self,
        name: &str,
        expression: &str,
        unit: &str,
        comment: &str,
    ) -> Result<ParamId, ParameterError> {
        self.add_with_kind(ParameterKind::User, name, expression, unit, comment)
    }

    /// Adds a user parameter from a value in internal units of the unit's type (5 with any
    /// length unit is 5 cm), written as the value setter writes it.
    ///
    /// # Errors
    /// As [`ParameterTable::add`]; [`ParameterError::NotNumeric`] for a text unit.
    pub fn add_value(
        &mut self,
        name: &str,
        value: f64,
        unit: &str,
        comment: &str,
    ) -> Result<ParamId, ParameterError> {
        let ParameterUnit::Number(u) = parse_parameter_unit(unit)? else {
            return Err(ParameterError::NotNumeric);
        };
        let expr = self.value_text(value, &u)?;
        self.add_with_version(
            ParameterKind::User,
            name,
            &expr,
            unit,
            comment,
            policy::CURRENT_VERSION,
        )
    }

    /// Adds a parameter of the given kind with the current expression-language version.
    ///
    /// # Errors
    /// As [`ParameterTable::add`].
    pub fn add_with_kind(
        &mut self,
        kind: ParameterKind,
        name: &str,
        expression: &str,
        unit: &str,
        comment: &str,
    ) -> Result<ParamId, ParameterError> {
        self.add_with_version(
            kind,
            name,
            expression,
            unit,
            comment,
            policy::CURRENT_VERSION,
        )
    }

    /// Adds a parameter whose text is read with an expression-language version (a parameter
    /// loaded from a file keeps the version it was saved with; [`policy::LEGACY_VERSION`] when
    /// the file has none). Editing never changes the version.
    ///
    /// # Errors
    /// As [`ParameterTable::add`].
    pub fn add_with_version(
        &mut self,
        kind: ParameterKind,
        name: &str,
        expression: &str,
        unit: &str,
        comment: &str,
        version: u32,
    ) -> Result<ParamId, ParameterError> {
        if !is_valid_parameter_name(name) {
            return Err(ParameterError::InvalidName);
        }
        if self.by_name.contains_key(name) {
            return Err(ParameterError::DuplicateName);
        }
        let punit = parse_parameter_unit(unit)?;
        let target = Target {
            name,
            unit: punit.clone(),
            bare_unit: self.bare_unit_of(kind, punit.clone()),
            version,
        };
        let unitless = matches!(punit, ParameterUnit::Number(ref u) if u.is_unitless());
        let scope = self.scope();
        let (compiled, value, text, error) = match self.compile_rebuilt(&target, expression, &scope)
        {
            Ok(e) => match self.evaluate_into(&e, punit.clone(), &scope) {
                Ok((v, t)) => (Some(e), v, t, None),
                Err(err) if unitless => (Some(e), 0.0, None, Some(err)),
                Err(err) => return Err(err.into()),
            },
            Err(err) if unitless && expression.trim() != "" => (None, 0.0, None, Some(err)),
            Err(err) => return Err(err.into()),
        };
        let (expression, deps) = match &compiled {
            Some(e) => (
                e.source().to_owned(),
                e.variables().iter().map(|v| v.id).collect(),
            ),
            None => (expression.to_owned(), self.names_in(expression, version)),
        };
        let id = self.slots.len() as ParamId;
        self.slots.push(Some(Parameter {
            name: name.to_owned(),
            kind,
            unit_text: unit.to_owned(),
            unit: punit.clone(),
            expression,
            compiled,
            error,
            comment: comment.to_owned(),
            favorite: false,
            configured: false,
            deps,
            bare_unit: target.bare_unit,
            version,
        }));
        self.values.push(if punit == ParameterUnit::Text {
            f64::NAN
        } else {
            value
        });
        self.texts.push(text);
        self.by_name.insert(name.to_owned(), id);
        // A new parameter references only existing ones, so appending keeps the order valid.
        self.order.push(id);
        Ok(id)
    }

    /// The existing parameters a text that does not compile names, as far as it parses.
    fn names_in(&self, text: &str, version: u32) -> Vec<ParamId> {
        let opts = ParseOptions {
            version,
            fractional_lengths: false,
        };
        let Ok(ast) = parse_with(text, &opts, &mut |_| Ok(Lookup::Unchecked)) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for (i, node) in ast.nodes().iter().enumerate() {
            if node.kind == NodeKind::Name
                && let Some(&r) = self.by_name.get(ast.text(i as NodeId))
                && !out.contains(&r)
            {
                out.push(r);
            }
        }
        out
    }

    /// Replaces a parameter's expression and recomputes everything that depends on it.
    ///
    /// # Errors
    /// The expression's error ([`ErrorKind::SameVariableUsed`] for a self reference,
    /// [`ErrorKind::CyclicDependentVariable`] for a cycle, a parse or unit error). Nothing
    /// changes on error. A dependent that no longer evaluates does not fail the edit: it is
    /// marked in error.
    pub fn set_expression(&mut self, id: ParamId, expression: &str) -> Result<(), ParameterError> {
        self.modify(&[(id, ParameterEdit::Expression(expression.to_owned()))])
    }

    /// Sets a numeric parameter's value in internal units; the expression becomes the value in
    /// the parameter's unit, with 7 decimals and trailing zeros hidden (2.54 on an inch
    /// parameter is `1 in`, on a millimetre parameter `25.4 mm`).
    ///
    /// # Errors
    /// As [`ParameterTable::modify`]; [`ParameterError::NotNumeric`] for a text parameter.
    pub fn set_value(&mut self, id: ParamId, value: f64) -> Result<(), ParameterError> {
        self.modify(&[(id, ParameterEdit::Value(value))])
    }

    /// Sets a text parameter's value; the expression becomes the quoted literal.
    ///
    /// # Errors
    /// As [`ParameterTable::modify`].
    pub fn set_text_value(&mut self, id: ParamId, text: &str) -> Result<(), ParameterError> {
        self.modify(&[(id, ParameterEdit::TextValue(text.to_owned()))])
    }

    /// Sets the comment.
    ///
    /// # Errors
    /// [`ParameterError::NotFound`].
    pub fn set_comment(&mut self, id: ParamId, comment: &str) -> Result<(), ParameterError> {
        let p = self.slot_mut(id)?;
        comment.clone_into(&mut p.comment);
        Ok(())
    }

    /// Sets the favorite flag.
    ///
    /// # Errors
    /// [`ParameterError::NotFound`].
    pub fn set_favorite(&mut self, id: ParamId, favorite: bool) -> Result<(), ParameterError> {
        self.slot_mut(id)?.favorite = favorite;
        Ok(())
    }

    /// Marks the parameter as driven by a configuration table.
    ///
    /// # Errors
    /// [`ParameterError::NotFound`].
    pub fn set_configured(&mut self, id: ParamId, configured: bool) -> Result<(), ParameterError> {
        self.slot_mut(id)?.configured = configured;
        Ok(())
    }

    fn slot_mut(&mut self, id: ParamId) -> Result<&mut Parameter, ParameterError> {
        self.slots
            .get_mut(id as usize)
            .and_then(Option::as_mut)
            .ok_or(ParameterError::NotFound)
    }

    /// Applies several edits at once, all or nothing, then recomputes once. Edits apply in
    /// order: each must be accepted in the state the earlier ones leave (so a cycle formed by
    /// two edits is refused, and an edit replaced by a later edit of the same parameter must
    /// still be valid). An edited parameter or dependent that then fails to evaluate is marked
    /// in error and keeps its last good value.
    ///
    /// # Errors
    /// The first refused edit's error; nothing changes.
    pub fn modify(&mut self, edits: &[(ParamId, ParameterEdit)]) -> Result<(), ParameterError> {
        if edits.is_empty() {
            // An empty batch changes no parameter but still runs its one recompute.
            self.recompute_all();
            return Ok(());
        }
        // A parameter edited twice: apply the edits in runs without repeats, in order, on a
        // copy, and keep the copy only when every run succeeds.
        let mut seen = vec![false; self.slots.len()];
        let mut runs: Vec<&[(ParamId, ParameterEdit)]> = Vec::new();
        let mut start = 0;
        for (k, (id, _)) in edits.iter().enumerate() {
            let Some(s) = seen.get_mut(*id as usize) else {
                return Err(ParameterError::NotFound);
            };
            if core::mem::replace(s, true) {
                runs.push(&edits[start..k]);
                seen.fill(false);
                seen[*id as usize] = true;
                start = k;
            }
        }
        if runs.is_empty() {
            return self.modify_distinct(edits);
        }
        runs.push(&edits[start..]);
        let mut scratch = self.clone();
        for run in runs {
            scratch.modify_distinct(run)?;
        }
        *self = scratch;
        Ok(())
    }

    /// The same as [`ParameterTable::modify`]: a dependent that fails always keeps its last
    /// good value.
    ///
    /// # Errors
    /// As [`ParameterTable::modify`].
    pub fn modify_keeping_failed_dependents(
        &mut self,
        edits: &[(ParamId, ParameterEdit)],
    ) -> Result<(), ParameterError> {
        self.modify(edits)
    }

    /// [`ParameterTable::modify`] for edits of distinct parameters.
    fn modify_distinct(
        &mut self,
        edits: &[(ParamId, ParameterEdit)],
    ) -> Result<(), ParameterError> {
        let n = self.slots.len();
        // 1. New expression texts. `edit_of[id]` is the index of the parameter's edit in
        //    `texts`.
        let mut edit_of: Vec<u32> = vec![NO_EDIT; n];
        let mut texts: Vec<(ParamId, String)> = Vec::with_capacity(edits.len());
        for (id, edit) in edits {
            let p = self.get_or(*id)?;
            let text = match (edit, p.unit.clone()) {
                (ParameterEdit::Expression(s), _) => s.clone(),
                (ParameterEdit::Value(v), ParameterUnit::Number(u)) => self.value_text(*v, &u)?,
                (ParameterEdit::Value(_), ParameterUnit::Text) => {
                    return Err(ParameterError::NotNumeric);
                }
                (ParameterEdit::TextValue(t), ParameterUnit::Text) => literal_text_to_expression(t),
                (ParameterEdit::TextValue(_), ParameterUnit::Number(_)) => {
                    return Err(ParameterError::NotText);
                }
            };
            edit_of[*id as usize] = texts.len() as u32;
            texts.push((*id, text));
        }
        // 2. The references of the new texts, read from their names (a self reference and a
        //    missing name are refused here). Types and units are checked in step 4 against
        //    the new values: a unit can depend on the value of another parameter edited in the
        //    same batch (`(3 cm)^n`).
        let mut new_deps: Vec<Vec<ParamId>> = Vec::with_capacity(texts.len());
        for (id, text) in &texts {
            new_deps.push(self.references_in(*id, text)?);
        }
        let deps_of = |i: usize| match edit_of[i] {
            NO_EDIT => self.slots[i]
                .as_ref()
                .map_or(&[][..], |p| p.deps.as_slice()),
            k => new_deps[k as usize].as_slice(),
        };
        // 3. Order with the new references; a parameter left out is on a cycle. When no edit
        //    changes what its parameter references, the graph and its order are unchanged.
        let same_graph = texts.iter().zip(&new_deps).all(|((id, _), d)| {
            let old = self.slots[*id as usize]
                .as_ref()
                .map_or(&[][..], |p| p.deps.as_slice());
            old.len() == d.len() && d.iter().all(|x| old.contains(x))
        });
        let new_order = if same_graph {
            None
        } else {
            Some(topo_order(&self.slots, deps_of).map_err(|cyclic| {
                let named = texts
                    .iter()
                    .map(|(i, _)| *i)
                    .find(|&i| on_cycle(i, n, deps_of))
                    .or_else(|| cyclic.first().copied())
                    .unwrap_or(0);
                let name = self.slots[named as usize]
                    .as_ref()
                    .map_or("", |p| p.name.as_str());
                ParameterError::Expression(ExprError::named(
                    ErrorKind::CyclicDependentVariable,
                    name,
                ))
            })?)
        };
        let order = new_order.as_deref().unwrap_or(&self.order);
        // 4. Recompute the edited parameters and everything downstream, on scratch values.
        //    An edited text that does not compile refuses the batch; any other failure marks
        //    its parameter in error.
        let mut affected = vec![false; n];
        for (id, _) in &texts {
            affected[*id as usize] = true;
        }
        for &id in order {
            if !affected[id as usize] && deps_of(id as usize).iter().any(|d| affected[*d as usize])
            {
                affected[id as usize] = true;
            }
        }
        let mut values = self.values.clone();
        // Tentative text values of the affected text parameters.
        let mut text_overrides: Vec<(ParamId, Option<String>)> = Vec::new();
        // New compiled expression (if any) and error of each affected parameter.
        let mut outcomes: Vec<(ParamId, Option<Expression>, Option<ExprError>)> = Vec::new();
        for &id in order {
            if !affected[id as usize] {
                continue;
            }
            let p = self.slots[id as usize]
                .as_ref()
                .ok_or(ParameterError::NotFound)?;
            let edit = edit_of[id as usize];
            let target = Target {
                name: &p.name,
                unit: p.unit.clone(),
                bare_unit: p.bare_unit.clone(),
                version: p.version,
            };
            let scope = Scope {
                table: self,
                values: &values,
                texts: &self.texts,
                text_overrides: &text_overrides,
            };
            // A dependent re-evaluates its stored program: units are judged when a text is
            // compiled and not checked again (`(3 mm)^n` follows `n`). A text that did not
            // compile is compiled again.
            let (e, result) = match (edit, &p.compiled) {
                (NO_EDIT, Some(c)) => (None, self.evaluate_into(c, p.unit.clone(), &scope)),
                (NO_EDIT, None) => match self.compile(&target, &p.expression, &scope) {
                    Ok(e) => {
                        let r = self.evaluate_into(&e, p.unit.clone(), &scope);
                        (Some(e), r)
                    }
                    Err(err) => (None, Err(err)),
                },
                (k, _) => {
                    let e = self.compile_rebuilt(&target, &texts[k as usize].1, &scope)?;
                    let r = self.evaluate_into(&e, p.unit.clone(), &scope);
                    (Some(e), r)
                }
            };
            match result {
                Ok((v, t)) => {
                    values[id as usize] = v;
                    if p.unit == ParameterUnit::Text {
                        text_overrides.push((id, t));
                    }
                    outcomes.push((id, e, None));
                }
                Err(err) => outcomes.push((id, e, Some(err))),
            }
        }
        // 5. Commit.
        for (id, e, err) in outcomes {
            let k = edit_of[id as usize];
            let p = self.slots[id as usize]
                .as_mut()
                .ok_or(ParameterError::NotFound)?;
            if k != NO_EDIT {
                p.expression = match &e {
                    Some(e) => e.source().to_owned(),
                    None => core::mem::take(&mut texts[k as usize].1),
                };
            }
            if let Some(e) = &e {
                p.deps = e.variables().iter().map(|v| v.id).collect();
            } else if k != NO_EDIT {
                p.deps.clone_from(&new_deps[k as usize]);
            }
            if e.is_some() {
                p.compiled = e;
            }
            p.error = err;
        }
        self.values = values;
        for (id, t) in text_overrides {
            self.texts[id as usize] = t;
        }
        if let Some(o) = new_order {
            self.order = o;
        }
        Ok(())
    }

    /// The parameters a new expression of `id` references, read from the names in it.
    ///
    /// # Errors
    /// Parse errors; [`ErrorKind::SameVariableUsed`] when it names `id` itself (checked before
    /// whether a name exists); [`ErrorKind::InvalidVariable`] for a missing name.
    fn references_in(&self, id: ParamId, text: &str) -> Result<Vec<ParamId>, ExprError> {
        let p = self.slots[id as usize]
            .as_ref()
            .ok_or_else(|| ExprError::new(ErrorKind::InvalidVariable))?;
        let opts = ParseOptions {
            version: p.version,
            fractional_lengths: self.settings.length_display != FootAndInchDisplay::Decimal,
        };
        let ast = parse_with(text, &opts, &mut |name| {
            lookup_in(self, Some(p.name.as_str()), name)
        })?;
        let mut out = Vec::new();
        for (i, node) in ast.nodes().iter().enumerate() {
            if node.kind == NodeKind::Name
                && let Some(&r) = self.by_name.get(ast.text(i as NodeId))
                && !out.contains(&r)
            {
                out.push(r);
            }
        }
        Ok(out)
    }

    /// Renames a parameter and rewrites every expression that references it.
    ///
    /// # Errors
    /// [`ParameterError::NotFound`], [`ParameterError::InvalidName`],
    /// [`ParameterError::DuplicateName`], or the error of a rewritten expression that no longer
    /// compiles. Nothing changes on error.
    pub fn rename(&mut self, id: ParamId, new_name: &str) -> Result<(), ParameterError> {
        let old = self.get_or(id)?.name.clone();
        if old == new_name {
            return Ok(());
        }
        if !is_valid_parameter_name(new_name) {
            return Err(ParameterError::InvalidName);
        }
        if self.by_name.contains_key(new_name) {
            return Err(ParameterError::DuplicateName);
        }
        let dependents = self.dependents(id);
        let mut rewritten: Vec<(ParamId, String)> = Vec::with_capacity(dependents.len());
        for &d in &dependents {
            let p = self.get_or(d)?;
            let opts = ParseOptions {
                version: p.version,
                fractional_lengths: self.settings.length_display != FootAndInchDisplay::Decimal,
            };
            let mut spans: Vec<(usize, usize)> =
                match parse_with(&p.expression, &opts, &mut |_| Ok(Lookup::Unchecked)) {
                    Ok(ast) => ast
                        .nodes()
                        .iter()
                        .enumerate()
                        .filter(|(i, n)| n.kind == NodeKind::Name && ast.text(*i as NodeId) == old)
                        .map(|(_, n)| (n.start as usize, n.end as usize))
                        .collect(),
                    Err(_) => Vec::new(),
                };
            spans.sort_unstable();
            let mut text = p.expression.clone();
            for &(s, en) in spans.iter().rev() {
                text.replace_range(s..en, new_name);
            }
            rewritten.push((d, text));
        }
        self.by_name.remove(&old);
        self.by_name.insert(new_name.to_owned(), id);
        new_name.clone_into(&mut self.slot_mut(id)?.name);
        // Compile every rewritten expression before changing any of them; on failure the
        // rename is undone and nothing changes. A dependent that did not compile before
        // stays uncompiled.
        let mut compiled = Vec::with_capacity(rewritten.len());
        let mut failure = None;
        {
            let scope = self.scope();
            for (d, text) in &rewritten {
                let p = self.get_or(*d)?;
                let target = Target {
                    name: &p.name,
                    unit: p.unit.clone(),
                    bare_unit: p.bare_unit.clone(),
                    version: p.version,
                };
                match self.compile(&target, text, &scope) {
                    Ok(e) => compiled.push(Some(e)),
                    Err(_) if p.compiled.is_none() => compiled.push(None),
                    Err(e) => {
                        failure = Some(e);
                        break;
                    }
                }
            }
        }
        if let Some(e) = failure {
            self.by_name.remove(new_name);
            self.by_name.insert(old.clone(), id);
            self.slot_mut(id)?.name = old;
            return Err(ParameterError::Expression(e));
        }
        for ((d, text), e) in rewritten.into_iter().zip(compiled) {
            let p = self.slot_mut(d)?;
            p.expression = text;
            if e.is_some() {
                p.compiled = e;
            }
        }
        Ok(())
    }

    /// Deletes a parameter that nothing references.
    ///
    /// The user-parameter API's delete call reports success even when it refuses because the
    /// parameter is referenced; an API layer reproducing that returns `true` on
    /// [`ParameterError::Referenced`].
    ///
    /// # Errors
    /// [`ParameterError::NotFound`], [`ParameterError::Referenced`].
    pub fn delete(&mut self, id: ParamId) -> Result<(), ParameterError> {
        let name = self.get_or(id)?.name.clone();
        if !self.dependents(id).is_empty() {
            return Err(ParameterError::Referenced);
        }
        self.slots[id as usize] = None;
        self.values[id as usize] = f64::NAN;
        self.texts[id as usize] = None;
        self.by_name.remove(&name);
        self.order.retain(|&o| o != id);
        Ok(())
    }

    /// Re-evaluates every parameter in dependency order. Numeric parameters evaluate their
    /// stored program without allocation (units are not checked again, so `(3 cm)^n` follows
    /// `n`); a text that did not compile is compiled again (it recovers once, say, the
    /// parameter it names exists). A parameter that fails keeps its last good value and is
    /// marked in error; the number of failures is returned.
    pub fn recompute_all(&mut self) -> usize {
        // A text that does not compile may name parameters created after it: refresh its
        // references and the order.
        let mut refreshed = false;
        for i in 0..self.slots.len() {
            let Some(p) = self.slots[i].as_ref() else {
                continue;
            };
            if p.compiled.is_none() {
                let d = self.names_in(&p.expression, p.version);
                if let Some(p) = self.slots[i].as_mut()
                    && p.deps != d
                {
                    p.deps = d;
                    refreshed = true;
                }
            }
        }
        let mut cyclic = Vec::new();
        if refreshed {
            match topo_order(&self.slots, |i| {
                self.slots[i]
                    .as_ref()
                    .map_or(&[][..], |p| p.deps.as_slice())
            }) {
                Ok(o) => self.order = o,
                Err(c) => cyclic = c,
            }
        }
        let mut failures = 0;
        for k in 0..self.order.len() {
            let id = self.order[k];
            let Some(p) = self.slots[id as usize].as_ref() else {
                continue;
            };
            if p.compiled.is_none() && cyclic.contains(&id) {
                let e = ExprError::named(ErrorKind::CyclicDependentVariable, &p.name);
                failures += 1;
                if let Some(p) = self.slots[id as usize].as_mut() {
                    p.error = Some(e);
                }
                continue;
            }
            let scope = self.scope();
            let stored = p.compiled.as_ref().map(|c| match p.unit {
                ParameterUnit::Number(_) if c.is_bytecode() => {
                    // Numbers only: no text values needed, no allocation.
                    c.evaluate(self.values.as_slice()).map(|v| (v, None))
                }
                // A number computed from text (`if(label == 'a'; 1; 2)`), or text.
                _ => self.evaluate_into(c, p.unit.clone(), &scope),
            });
            let (r, recompiled) = match stored {
                Some(r) => (r, None),
                None => {
                    let target = Target {
                        name: &p.name,
                        unit: p.unit.clone(),
                        bare_unit: p.bare_unit.clone(),
                        version: p.version,
                    };
                    match self.compile(&target, &p.expression, &scope) {
                        Ok(c) => (self.evaluate_into(&c, p.unit.clone(), &scope), Some(c)),
                        Err(e) => (Err(e), None),
                    }
                }
            };
            let deps = recompiled
                .as_ref()
                .map(|c| c.variables().iter().map(|v| v.id).collect::<Vec<_>>());
            match r {
                Ok((v, t)) => {
                    self.values[id as usize] = v;
                    if t.is_some() {
                        self.texts[id as usize] = t;
                    }
                    if let Some(p) = self.slots[id as usize].as_mut() {
                        p.error = None;
                    }
                }
                Err(e) => {
                    failures += 1;
                    if let Some(p) = self.slots[id as usize].as_mut() {
                        p.error = Some(e);
                    }
                }
            }
            if let (Some(c), Some(p)) = (recompiled, self.slots[id as usize].as_mut()) {
                p.compiled = Some(c);
                if let Some(d) = deps {
                    p.deps = d;
                }
            }
        }
        failures
    }

    /// All parameters that reference this one directly or through others.
    #[must_use]
    pub fn transitive_dependents(&self, id: ParamId) -> Vec<ParamId> {
        let mut mark = vec![false; self.slots.len()];
        if let Some(m) = mark.get_mut(id as usize) {
            *m = true;
        }
        let mut out = Vec::new();
        for &o in &self.order {
            if o == id {
                continue;
            }
            if let Some(p) = self.slots[o as usize].as_ref()
                && p.deps.iter().any(|d| mark[*d as usize])
            {
                mark[o as usize] = true;
                out.push(o);
            }
        }
        out
    }
}

/// Whether `id` reaches itself through references; `deps(i)` gives the references of `i` and
/// `n` is the number of slots.
fn on_cycle<'a>(id: ParamId, n: usize, deps: impl Fn(usize) -> &'a [ParamId]) -> bool {
    let mut seen = vec![false; n];
    let mut stack: Vec<ParamId> = deps(id as usize).to_vec();
    while let Some(x) = stack.pop() {
        if x == id {
            return true;
        }
        if !core::mem::replace(&mut seen[x as usize], true) {
            stack.extend_from_slice(deps(x as usize));
        }
    }
    false
}

/// Kahn's algorithm over the live slots; `deps(i)` gives the references of `i`. On a cycle,
/// returns the ids that could not be ordered.
fn topo_order<'a>(
    slots: &[Option<Parameter>],
    deps: impl Fn(usize) -> &'a [ParamId],
) -> Result<Vec<ParamId>, Vec<ParamId>> {
    let n = slots.len();
    let mut indegree = vec![0u32; n];
    let mut users: Vec<Vec<ParamId>> = vec![Vec::new(); n];
    for (i, slot) in slots.iter().enumerate() {
        if slot.is_none() {
            continue;
        }
        for &x in deps(i) {
            indegree[i] += 1;
            users[x as usize].push(i as ParamId);
        }
    }
    let mut queue: Vec<ParamId> = (0..n as ParamId)
        .filter(|&i| slots[i as usize].is_some() && indegree[i as usize] == 0)
        .collect();
    // Process in id order for a stable result.
    queue.reverse();
    let mut order = Vec::with_capacity(n);
    let mut ready = Vec::new();
    while let Some(i) = queue.pop() {
        order.push(i);
        for &u in &users[i as usize] {
            indegree[u as usize] -= 1;
            if indegree[u as usize] == 0 {
                ready.push(u);
            }
        }
        ready.sort_unstable_by(|a, b| b.cmp(a));
        queue.append(&mut ready);
    }
    let live = slots.iter().filter(|s| s.is_some()).count();
    if order.len() == live {
        Ok(order)
    } else {
        let mut placed = vec![false; n];
        for &i in &order {
            placed[i as usize] = true;
        }
        Err((0..n as ParamId)
            .filter(|&i| slots[i as usize].is_some() && !placed[i as usize])
            .collect())
    }
}

#[cfg(test)]
mod name_rule_tests {
    use super::is_valid_parameter_name;

    /// Which names the reference accepts for a new user parameter, as recorded.
    const RECORDED: &[(&str, bool)] = &[
        ("c", false),
        ("C", false),
        ("m", false),
        ("M", true),
        ("mm", false),
        ("MM", true),
        ("in", false),
        ("IN", false),
        ("ft", false),
        ("Ft", false),
        ("FT", false),
        ("x", true),
        ("s", false),
        ("deg", false),
        ("pi", true),
        ("PI", false),
        ("e", true),
        ("kg", false),
        ("km", false),
        ("Hz", false),
        ("dam", false),
        ("abc", true),
        ("b", true),
        ("c2", true),
        ("c3", true),
        ("f", false),
        ("F", false),
        ("t", true),
        ("T", false),
        ("g", false),
        ("G", true),
        ("a", true),
        ("A", false),
        ("h", true),
        ("H", false),
        ("n", true),
        ("N", false),
        ("v", true),
        ("V", false),
        ("k", true),
        ("K", false),
        ("inch", false),
        ("INCH", false),
        ("Inch", false),
        ("grad", false),
        ("Grad", false),
        ("hr", false),
        ("hR", false),
        ("HR", false),
        ("mm2", true),
        ("E", false),
        ("Pi", true),
        ("pI", true),
        ("sec", true),
        ("day", true),
        ("rad", false),
        ("Rad", false),
        ("um", true),
        ("kmm", true),
        ("N2", true),
        ("w", true),
        ("W", false),
        ("l", false),
        ("L", true),
        ("j", true),
        ("J", false),
        ("R", false),
        ("r", false),
        ("S", false),
        ("acre", false),
        ("Acre", false),
        ("mil", false),
        ("Mil", false),
    ];

    #[test]
    fn names_follow_the_recorded_rule() {
        let wrong: Vec<_> = RECORDED
            .iter()
            .filter(|(n, ok)| is_valid_parameter_name(n) != *ok)
            .collect();
        assert!(wrong.is_empty(), "{wrong:?}");
    }
}
