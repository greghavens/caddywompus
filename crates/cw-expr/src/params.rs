//! A table of named parameters whose expressions reference each other: name rules, dependency
//! tracking, cycle detection, all-or-nothing edits and recompute in dependency order.

use std::collections::HashMap;

use cw_units::{ComplexUnit, DisplaySettings, UnitContext, parse_unit, resolve_name};

use crate::ast::{NodeId, NodeKind};
use crate::compile::{
    CompileOptions, Expected, Expression, Variable, VariableKind, VariableResolver,
};
use crate::error::{
    CYCLIC_PARAMETER_REFERENCE_ERROR, ErrorKind, ExprError,
    PARAMETER_REFERENCED_BY_OTHER_PARAMETER_ERROR,
};
use crate::functions::{Constant, Function, KEYWORDS};
use crate::lexer::char_index;
use crate::parser::parse;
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
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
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
    /// The API error code: 200 for a cyclic reference and for a deletion blocked by
    /// references, 6 for other expression errors, 3 (bad API call) otherwise.
    #[must_use]
    pub fn api_code(&self) -> i32 {
        match self {
            ParameterError::Expression(e) if e.kind == ErrorKind::CyclicDependentVariable => {
                CYCLIC_PARAMETER_REFERENCE_ERROR
            }
            ParameterError::Expression(e) => e.api_code(),
            ParameterError::Referenced => PARAMETER_REFERENCED_BY_OTHER_PARAMETER_ERROR,
            _ => 3,
        }
    }

    /// The API error code of a batch edit that fails (`Design.modifyParameters`): the whole
    /// batch is submitted as one change request, and a failing request is reported as a bad
    /// API call (3) whatever the cause, cyclic references included.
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

/// Whether a name may be used for a parameter: it starts with a letter or `_`, continues with
/// letters, digits or `_`, and is not a keyword, function, constant or unit (prefixed units
/// included, so `mm` is not a valid name).
#[must_use]
pub fn is_valid_parameter_name(name: &str) -> bool {
    let mut cs = name.chars();
    let Some(first) = cs.next() else {
        return false;
    };
    if !policy::is_name_start(first) || !cs.all(policy::is_name_continue) {
        return false;
    }
    !(KEYWORDS.contains(&name)
        || Function::from_name(name).is_some()
        || Constant::from_name(name).is_some()
        || resolve_name(name).is_some())
}

/// One parameter.
#[derive(Debug, Clone)]
pub struct Parameter {
    name: String,
    kind: ParameterKind,
    unit_text: String,
    unit: ParameterUnit,
    expression: String,
    compiled: Expression,
    comment: String,
    favorite: bool,
    configured: bool,
    deps: Vec<ParamId>,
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
        self.unit
    }

    /// The expression text.
    #[must_use]
    pub fn expression(&self) -> &str {
        &self.expression
    }

    /// The compiled expression.
    #[must_use]
    pub fn compiled(&self) -> &Expression {
        &self.compiled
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
/// them. Every parameter in the table always has a valid expression: an edit that would break
/// one (bad expression, unit mismatch, cycle, evaluation error in a dependent) is refused and
/// changes nothing.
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
}

impl VariableResolver for Scope<'_> {
    fn resolve(&self, name: &str) -> Option<Variable> {
        let id = *self.table.by_name.get(name)?;
        let p = self.table.slots[id as usize].as_ref()?;
        Some(Variable {
            id,
            kind: match p.unit {
                ParameterUnit::Number(u) => VariableKind::Number(u),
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
        self.texts.get(id as usize)?.as_deref()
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

    /// Display settings used to format numbers inside text parameters.
    #[must_use]
    pub fn display_settings(&self) -> &DisplaySettings {
        &self.settings
    }

    /// Sets the display settings and re-evaluates text parameters.
    pub fn set_display_settings(&mut self, settings: DisplaySettings) {
        self.settings = settings;
        self.recompute_all();
    }

    fn scope(&self) -> Scope<'_> {
        Scope {
            table: self,
            values: &self.values,
            texts: &self.texts,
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

    /// The value in internal units.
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

    fn compile(
        &self,
        name: &str,
        unit: ParameterUnit,
        expression: &str,
        scope: &Scope<'_>,
    ) -> Result<Expression, ExprError> {
        let expected = match unit {
            ParameterUnit::Text => Expected::Text,
            ParameterUnit::Number(u) => {
                Expected::Unit(policy::parameter_bare_number_unit(&u, &self.context))
            }
        };
        let opts = CompileOptions {
            context: self.context,
            expected,
            self_name: Some(name),
            allow_configured: true,
        };
        Expression::compile(expression, &opts, scope)
    }

    fn evaluate_into(
        &self,
        e: &Expression,
        unit: ParameterUnit,
        scope: &Scope<'_>,
    ) -> Result<(f64, Option<String>), ExprError> {
        match unit {
            ParameterUnit::Text => Ok((f64::NAN, Some(e.evaluate_text(scope, &self.settings)?))),
            ParameterUnit::Number(_) => Ok((e.evaluate(scope)?, None)),
        }
    }

    /// Adds a user parameter.
    ///
    /// `unit` is a unit string, `""` for a unitless parameter or `"Text"` for a text parameter
    /// (whose expression must be text, such as a quoted literal).
    ///
    /// # Errors
    /// [`ParameterError::InvalidName`], [`ParameterError::DuplicateName`],
    /// [`ParameterError::BadUnit`], or the expression's error.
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
    /// length unit is 5 cm).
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
        let mut expr = String::new();
        policy::value_expression(value, &u, &mut expr);
        self.add(name, &expr, unit, comment)
    }

    /// Adds a parameter of the given kind.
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
        if !is_valid_parameter_name(name) {
            return Err(ParameterError::InvalidName);
        }
        if self.by_name.contains_key(name) {
            return Err(ParameterError::DuplicateName);
        }
        let punit = parse_parameter_unit(unit)?;
        let scope = self.scope();
        let compiled = self.compile(name, punit, expression, &scope)?;
        let (value, text) = self.evaluate_into(&compiled, punit, &scope)?;
        let id = self.slots.len() as ParamId;
        let deps = compiled.variables().iter().map(|v| v.id).collect();
        self.slots.push(Some(Parameter {
            name: name.to_owned(),
            kind,
            unit_text: unit.to_owned(),
            unit: punit,
            expression: expression.to_owned(),
            compiled,
            comment: comment.to_owned(),
            favorite: false,
            configured: false,
            deps,
        }));
        self.values.push(value);
        self.texts.push(text);
        self.by_name.insert(name.to_owned(), id);
        // A new parameter references only existing ones, so appending keeps the order valid.
        self.order.push(id);
        Ok(id)
    }

    /// Replaces a parameter's expression and recomputes everything that depends on it.
    ///
    /// # Errors
    /// The expression's error ([`ErrorKind::SameVariableUsed`] for a self reference,
    /// [`ErrorKind::CyclicDependentVariable`] for a cycle), or the error of a dependent that no
    /// longer evaluates. Nothing changes on error.
    pub fn set_expression(&mut self, id: ParamId, expression: &str) -> Result<(), ParameterError> {
        self.modify(&[(id, ParameterEdit::Expression(expression.to_owned()))])
    }

    /// Sets a numeric parameter's value in internal units; the expression becomes the value in
    /// the parameter's unit.
    ///
    /// # Errors
    /// As [`ParameterTable::modify`].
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

    /// Applies several edits at once, all or nothing, then recomputes once. Earlier edits are
    /// visible to later ones' dependency checks (a cycle formed by two edits is refused).
    ///
    /// # Errors
    /// The first failing edit's error; nothing changes.
    pub fn modify(&mut self, edits: &[(ParamId, ParameterEdit)]) -> Result<(), ParameterError> {
        if edits.is_empty() {
            // An empty batch changes no parameter but still runs its one recompute.
            self.recompute_all();
            return Ok(());
        }
        let n = self.slots.len();
        // 1. New expression texts. `edit_of[id]` is the index of the parameter's new text in
        //    `texts`; a later edit of the same parameter replaces an earlier one.
        let mut edit_of: Vec<u32> = vec![NO_EDIT; n];
        let mut texts: Vec<(ParamId, String)> = Vec::with_capacity(edits.len());
        for (id, edit) in edits {
            let p = self.get_or(*id)?;
            let text = match (edit, p.unit) {
                (ParameterEdit::Expression(s), _) => s.clone(),
                (ParameterEdit::Value(v), ParameterUnit::Number(u)) => {
                    let mut s = String::new();
                    policy::value_expression(*v, &u, &mut s);
                    s
                }
                (ParameterEdit::Value(_), ParameterUnit::Text) => {
                    return Err(ParameterError::NotNumeric);
                }
                (ParameterEdit::TextValue(t), ParameterUnit::Text) => literal_text_to_expression(t),
                (ParameterEdit::TextValue(_), ParameterUnit::Number(_)) => {
                    return Err(ParameterError::NotText);
                }
            };
            match edit_of[*id as usize] {
                NO_EDIT => {
                    edit_of[*id as usize] = texts.len() as u32;
                    texts.push((*id, text));
                }
                k => texts[k as usize].1 = text,
            }
        }
        // 2. The references of the new texts, read from their names. Types and units are
        //    checked in step 4 against the new values: a unit can depend on the value of
        //    another parameter edited in the same batch (`(3 cm)^n`).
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
        // 3. Order with the new references; a parameter left out is on a cycle.
        let order = topo_order(&self.slots, deps_of).map_err(|cyclic| {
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
                0,
                name,
            ))
        })?;
        // 4. Recompute the edited parameters and everything downstream, on scratch values.
        let mut affected = vec![false; n];
        for (id, _) in &texts {
            affected[*id as usize] = true;
        }
        for &id in &order {
            if !affected[id as usize] && deps_of(id as usize).iter().any(|d| affected[*d as usize])
            {
                affected[id as usize] = true;
            }
        }
        let mut values = self.values.clone();
        // Text values are copied only when a text parameter can change.
        let mut tvals: Option<Vec<Option<String>>> = order
            .iter()
            .any(|&id| {
                affected[id as usize]
                    && self.slots[id as usize]
                        .as_ref()
                        .is_some_and(|p| p.unit == ParameterUnit::Text)
            })
            .then(|| self.texts.clone());
        let mut compiled: Vec<(ParamId, Expression)> = Vec::new();
        for &id in &order {
            if !affected[id as usize] {
                continue;
            }
            let p = self.slots[id as usize]
                .as_ref()
                .ok_or(ParameterError::NotFound)?;
            let edited = edit_of[id as usize] != NO_EDIT;
            let (v, t, e) = {
                let scope = Scope {
                    table: self,
                    values: &values,
                    texts: tvals.as_deref().unwrap_or(&self.texts),
                };
                if !edited && !p.compiled.has_value_dependent_unit() {
                    // Units cannot have changed: re-evaluate the stored program.
                    let (v, t) = self.evaluate_into(&p.compiled, p.unit, &scope)?;
                    (v, t, None)
                } else {
                    let text = match edit_of[id as usize] {
                        NO_EDIT => p.expression.as_str(),
                        k => texts[k as usize].1.as_str(),
                    };
                    let e = self.compile(&p.name, p.unit, text, &scope)?;
                    let (v, t) = self.evaluate_into(&e, p.unit, &scope)?;
                    (v, t, Some(e))
                }
            };
            values[id as usize] = v;
            if let Some(tv) = tvals.as_mut() {
                tv[id as usize] = t;
            }
            if let Some(e) = e {
                compiled.push((id, e));
            }
        }
        // 5. Commit.
        for (id, e) in compiled {
            let k = edit_of[id as usize];
            let p = self.slots[id as usize]
                .as_mut()
                .ok_or(ParameterError::NotFound)?;
            if k != NO_EDIT {
                p.expression.clone_from(&texts[k as usize].1);
            }
            p.deps = e.variables().iter().map(|v| v.id).collect();
            p.compiled = e;
        }
        self.values = values;
        if let Some(tv) = tvals {
            self.texts = tv;
        }
        self.order = order;
        Ok(())
    }

    /// The parameters a new expression of `id` references, read from the names in it.
    ///
    /// # Errors
    /// Parse errors; [`ErrorKind::SameVariableUsed`] when it names `id` itself.
    fn references_in(&self, id: ParamId, text: &str) -> Result<Vec<ParamId>, ExprError> {
        let ast = parse(text)?;
        let mut out = Vec::new();
        for (i, node) in ast.nodes().iter().enumerate() {
            if node.kind != NodeKind::Name {
                continue;
            }
            let name = ast.text(i as NodeId);
            if let Some(&r) = self.by_name.get(name) {
                if r == id {
                    return Err(ExprError::named(
                        ErrorKind::SameVariableUsed,
                        char_index(text, node.start as usize),
                        name,
                    ));
                }
                if !out.contains(&r) {
                    out.push(r);
                }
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
            let e = &p.compiled;
            let mut spans: Vec<(usize, usize)> = e
                .ast
                .nodes
                .iter()
                .enumerate()
                .filter(|(i, n)| n.kind == NodeKind::Name && e.ann[*i].var == Some(id))
                .map(|(_, n)| (n.start as usize, n.end as usize))
                .collect();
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
        // rename is undone and nothing changes.
        let mut compiled = Vec::with_capacity(rewritten.len());
        let mut failure = None;
        {
            let scope = self.scope();
            for (d, text) in &rewritten {
                let p = self.get_or(*d)?;
                match self.compile(&p.name, p.unit, text, &scope) {
                    Ok(e) => compiled.push(e),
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
            p.compiled = e;
        }
        Ok(())
    }

    /// Deletes a parameter that nothing references.
    ///
    /// Fusion's user-parameter `deleteMe` reports success even when it refuses because the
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

    /// Re-evaluates every parameter in dependency order with the stored compiled expressions.
    /// Numeric parameters evaluate without allocation. A parameter that fails keeps its
    /// previous value; the number of failures is returned (0 normally: a variable exponent
    /// whose value moved is the only way to fail).
    pub fn recompute_all(&mut self) -> usize {
        let mut failures = 0;
        for &id in &self.order {
            let Some(p) = self.slots[id as usize].as_ref() else {
                continue;
            };
            match p.unit {
                ParameterUnit::Number(_) => {
                    let r = if p.compiled.is_bytecode() {
                        // Numbers only: no text values needed, no allocation.
                        p.compiled.evaluate(self.values.as_slice())
                    } else {
                        // A number computed from text (`if(label == 'a'; 1; 2)`).
                        let scope = Scope {
                            table: self,
                            values: &self.values,
                            texts: &self.texts,
                        };
                        p.compiled.evaluate(&scope)
                    };
                    match r {
                        Ok(v) => self.values[id as usize] = v,
                        Err(_) => failures += 1,
                    }
                }
                ParameterUnit::Text => {
                    let r = {
                        let scope = Scope {
                            table: self,
                            values: &self.values,
                            texts: &self.texts,
                        };
                        p.compiled.evaluate_text(&scope, &self.settings)
                    };
                    match r {
                        Ok(t) => self.texts[id as usize] = Some(t),
                        Err(_) => failures += 1,
                    }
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
