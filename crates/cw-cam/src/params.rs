//! CAM parameters: `CAMParameters`, `CAMParameter` and the typed `ParameterValue` family.
//!
//! Every parameter stores an expression in the CAM expression language ([`crate::expr`]).
//! Typed values are given in the fixed internal unit of their value type (length cm, angle
//! rad, linear velocity mm/min, rotational velocity rpm, time s, weight kg, power W, flow
//! l/min, area cm^2, volume cm^3, temperature degrees C) regardless of document units. The
//! expression language itself evaluates lengths in mm and angles in degrees; the conversion to
//! the internal unit happens here.

use crate::enums::cam_enum;
use crate::error::{CamError, CamResult};
use crate::expr::table::{Table, evaluate_in_chain};
use crate::expr::units::{DEG_TO_RAD, RAD_TO_DEG, Unit};
use crate::expr::{ExprCode, Value};
use crate::model::EntityRef;
use crate::selection::{
    ArrangeSelections, CurveSelections, MachineAvoidGroups, ScratchPolygonSelections,
};

cam_enum! {
    /// Internal unit system of a float parameter (`FloatParameterValueTypes`).
    FloatParameterValueTypes {
        /// No unit.
        UnspecifiedValueType = 0,
        /// Length, cm.
        LengthValueType = 1,
        /// Angle, rad.
        AngleValueType = 2,
        /// Linear velocity, mm/min.
        LinearVelocityValueType = 3,
        /// Rotational velocity, rpm.
        RotationalVelocityValueType = 4,
        /// Time, s.
        TimeValueType = 5,
        /// Weight, kg.
        WeightValueType = 6,
        /// Power, W.
        PowerValueType = 7,
        /// Flow rate, l/min.
        FlowRateValueType = 8,
        /// Area, cm^2.
        AreaValueType = 9,
        /// Volume, cm^3.
        VolumeValueType = 10,
        /// Temperature, degrees C.
        TemperatureValueType = 11,
    }
}

impl FloatParameterValueTypes {
    /// Converts a value in the expression language's base unit to the API internal unit
    /// (lengths are evaluated in mm and given in cm; angles evaluated in degrees and given in
    /// radians; every other type shares its unit).
    #[must_use]
    pub fn to_internal(self, base: f64) -> f64 {
        match self {
            FloatParameterValueTypes::LengthValueType => base / 10.0,
            FloatParameterValueTypes::AngleValueType => base * DEG_TO_RAD,
            _ => base,
        }
    }

    /// Converts an internal value back to the base unit (inverse of [`Self::to_internal`]).
    #[must_use]
    pub fn to_base(self, internal: f64) -> f64 {
        match self {
            FloatParameterValueTypes::LengthValueType => internal * 10.0,
            FloatParameterValueTypes::AngleValueType => internal * RAD_TO_DEG,
            _ => internal,
        }
    }

    /// The expression-language unit a typed value is written in when set through the API.
    #[must_use]
    pub fn base_unit(self) -> Option<Unit> {
        Some(match self {
            FloatParameterValueTypes::UnspecifiedValueType => return None,
            FloatParameterValueTypes::LengthValueType => Unit::Mm,
            FloatParameterValueTypes::AngleValueType => Unit::Deg,
            FloatParameterValueTypes::LinearVelocityValueType => Unit::MmPerMin,
            FloatParameterValueTypes::RotationalVelocityValueType => Unit::Rpm,
            FloatParameterValueTypes::TimeValueType => Unit::S,
            FloatParameterValueTypes::WeightValueType => Unit::Kg,
            FloatParameterValueTypes::PowerValueType => Unit::W,
            FloatParameterValueTypes::FlowRateValueType => Unit::LPerMin,
            FloatParameterValueTypes::AreaValueType => Unit::Cm2,
            FloatParameterValueTypes::VolumeValueType => Unit::Cm3,
            FloatParameterValueTypes::TemperatureValueType => Unit::Celsius,
        })
    }
}

/// One choice of an enumeration parameter: display name and value string.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq, Eq)]
pub struct Choice {
    /// Display name.
    pub name: String,
    /// Value string stored in the expression.
    pub value: String,
}

impl Choice {
    /// A choice whose display name equals its value.
    pub fn plain(value: &str) -> Choice {
        Choice {
            name: value.to_string(),
            value: value.to_string(),
        }
    }
}

/// Value kind of a parameter.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub enum ParameterKind {
    /// `BooleanParameterValue`.
    Boolean,
    /// `IntegerParameterValue`.
    Integer,
    /// `FloatParameterValue` with its internal unit system.
    Float(FloatParameterValueTypes),
    /// `StringParameterValue`.
    String,
    /// `ChoiceParameterValue` (value type 8, enumeration).
    Choice(Vec<Choice>),
    /// `CadObjectParameterValue`.
    CadObject,
    /// `CadContours2dParameterValue`.
    CadContours2d,
    /// `CadMachineAvoidGroupsParameterValue`.
    CadMachineAvoidGroups,
    /// `CadScratchPolygonsParameterValue`.
    CadScratchPolygons,
    /// `CAMArrangeParameterValue`.
    Arrange,
}

impl ParameterKind {
    /// True for the geometry kinds, whose value lives in a selection payload instead of an
    /// expression.
    #[must_use]
    pub fn is_geometry(&self) -> bool {
        matches!(
            self,
            ParameterKind::CadObject
                | ParameterKind::CadContours2d
                | ParameterKind::CadMachineAvoidGroups
                | ParameterKind::CadScratchPolygons
                | ParameterKind::Arrange
        )
    }
}

/// Static definition of a parameter.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct ParameterDef {
    /// Internal name (e.g. `tolerance`, `job_programName`).
    pub name: String,
    /// Title shown in the UI (our own wording).
    pub title: String,
    /// Value kind.
    pub kind: ParameterKind,
    /// System default expression.
    pub default_expression: String,
    /// Reading allowed, writing fails.
    pub is_deprecated: bool,
    /// Not writable through the API.
    pub is_api_read_only: bool,
    /// Visible in the UI.
    pub is_visible: bool,
    /// Supports stored user defaults.
    pub supports_user_default: bool,
}

impl ParameterDef {
    /// A visible, writable parameter.
    pub fn new(name: &str, title: &str, kind: ParameterKind, default_expression: &str) -> Self {
        ParameterDef {
            name: name.to_string(),
            title: title.to_string(),
            kind,
            default_expression: default_expression.to_string(),
            is_deprecated: false,
            is_api_read_only: false,
            is_visible: true,
            supports_user_default: true,
        }
    }

    /// A length parameter (cm internally) with a default given in mm.
    pub fn length(name: &str, title: &str, default_mm: &str) -> Self {
        Self::new(
            name,
            title,
            ParameterKind::Float(FloatParameterValueTypes::LengthValueType),
            &format!("{default_mm}mm"),
        )
    }

    /// A float of another value type with a default expression.
    pub fn float(name: &str, title: &str, ty: FloatParameterValueTypes, default: &str) -> Self {
        Self::new(name, title, ParameterKind::Float(ty), default)
    }

    /// A boolean parameter.
    pub fn boolean(name: &str, title: &str, default: bool) -> Self {
        Self::new(
            name,
            title,
            ParameterKind::Boolean,
            if default { "true" } else { "false" },
        )
    }

    /// An integer parameter.
    pub fn integer(name: &str, title: &str, default: i32) -> Self {
        Self::new(name, title, ParameterKind::Integer, &default.to_string())
    }

    /// A string parameter (default given as plain text).
    pub fn string(name: &str, title: &str, default: &str) -> Self {
        Self::new(name, title, ParameterKind::String, &quote(default))
    }

    /// An enumeration parameter (default given as one of the values).
    pub fn choice(name: &str, title: &str, values: &[&str], default: &str) -> Self {
        Self::new(
            name,
            title,
            ParameterKind::Choice(values.iter().map(|v| Choice::plain(v)).collect()),
            &quote(default),
        )
    }

    /// A geometry parameter of the given kind.
    pub fn geometry(name: &str, title: &str, kind: ParameterKind) -> Self {
        let mut d = Self::new(name, title, kind, "");
        d.supports_user_default = false;
        d
    }

    /// Marks the parameter deprecated.
    #[must_use]
    pub fn deprecated(mut self) -> Self {
        self.is_deprecated = true;
        self
    }

    /// Marks the parameter read-only through the API.
    #[must_use]
    pub fn api_read_only(mut self) -> Self {
        self.is_api_read_only = true;
        self
    }

    /// Marks the parameter hidden.
    #[must_use]
    pub fn hidden(mut self) -> Self {
        self.is_visible = false;
        self
    }
}

/// Quotes text as a CAM string literal.
#[must_use]
pub fn quote(text: &str) -> String {
    let mut s = String::from("'");
    for c in text.chars() {
        match c {
            '\'' => s.push_str("\\'"),
            '\\' => s.push_str("\\\\"),
            '\n' => s.push_str("\\n"),
            '\r' => s.push_str("\\r"),
            '\t' => s.push_str("\\t"),
            _ => s.push(c),
        }
    }
    s.push('\'');
    s
}

/// Geometry payload of a geometry parameter.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub enum GeometryValue {
    /// Plain entities (`CadObjectParameterValue`).
    Objects(Vec<EntityRef>),
    /// Curve selections.
    Contours(CurveSelections),
    /// Machine/avoid groups.
    MachineAvoid(MachineAvoidGroups),
    /// Scratch polygons.
    Scratch(ScratchPolygonSelections),
    /// Arrange selections.
    Arrange(ArrangeSelections),
}

impl GeometryValue {
    /// Reference paths of directly selected entities (templates keep geometry only by name);
    /// selections built from curves, groups or polygons give none.
    #[must_use]
    pub fn entity_names(&self) -> Vec<String> {
        match self {
            GeometryValue::Objects(list) => list.iter().map(|e| e.path.clone()).collect(),
            _ => Vec::new(),
        }
    }
}

/// A typed parameter value in internal units.
#[derive(Clone, Debug, PartialEq)]
pub enum ParameterValue {
    /// Boolean.
    Boolean(bool),
    /// Integer.
    Integer(i32),
    /// Float with its value type.
    Float {
        /// Value in internal units.
        value: f64,
        /// Value type.
        value_type: FloatParameterValueTypes,
    },
    /// String.
    String(String),
    /// Choice: the selected value string.
    Choice(String),
    /// Geometry payload.
    Geometry(GeometryValue),
}

/// One parameter of an object or input.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct CamParameter {
    def: ParameterDef,
    expression: String,
    /// Enabled given other parameter values.
    pub is_enabled: bool,
    /// Active error message for the current value (empty when none).
    pub error: String,
    /// Active warning message (empty when none).
    pub warning: String,
    geometry: Option<GeometryValue>,
}

impl CamParameter {
    fn new(def: ParameterDef) -> Self {
        let geometry = match def.kind {
            ParameterKind::CadObject => Some(GeometryValue::Objects(Vec::new())),
            ParameterKind::CadContours2d => Some(GeometryValue::Contours(CurveSelections::new())),
            ParameterKind::CadMachineAvoidGroups => {
                Some(GeometryValue::MachineAvoid(MachineAvoidGroups::new(false)))
            }
            ParameterKind::CadScratchPolygons => {
                Some(GeometryValue::Scratch(ScratchPolygonSelections::default()))
            }
            ParameterKind::Arrange => Some(GeometryValue::Arrange(ArrangeSelections::default())),
            _ => None,
        };
        CamParameter {
            expression: def.default_expression.clone(),
            def,
            is_enabled: true,
            error: String::new(),
            warning: String::new(),
            geometry,
        }
    }

    /// Internal name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.def.name
    }

    /// Title.
    #[must_use]
    pub fn title(&self) -> &str {
        &self.def.title
    }

    /// Value kind.
    #[must_use]
    pub fn kind(&self) -> &ParameterKind {
        &self.def.kind
    }

    /// Definition.
    #[must_use]
    pub fn def(&self) -> &ParameterDef {
        &self.def
    }

    /// Current expression.
    #[must_use]
    pub fn expression(&self) -> &str {
        &self.expression
    }

    /// System default expression.
    #[must_use]
    pub fn system_default_expression(&self) -> &str {
        &self.def.default_expression
    }

    /// Deprecated flag.
    #[must_use]
    pub fn is_deprecated(&self) -> bool {
        self.def.is_deprecated
    }

    /// Writable through the API.
    #[must_use]
    pub fn is_editable(&self) -> bool {
        !self.def.is_api_read_only && !self.def.is_deprecated
    }

    /// Visible in the UI.
    #[must_use]
    pub fn is_visible(&self) -> bool {
        self.def.is_visible
    }

    /// Geometry payload (geometry kinds only).
    #[must_use]
    pub fn geometry(&self) -> Option<&GeometryValue> {
        self.geometry.as_ref()
    }
}

/// Stored user defaults (a user preference store, not document data).
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct UserDefaults {
    values: std::collections::BTreeMap<(String, String), String>,
}

impl UserDefaults {
    /// The stored user default of `parameter` for objects of kind `scope`.
    #[must_use]
    pub fn get(&self, scope: &str, parameter: &str) -> Option<&str> {
        self.values
            .get(&(scope.to_string(), parameter.to_string()))
            .map(String::as_str)
    }

    /// Stores a user default.
    pub fn set(&mut self, scope: &str, parameter: &str, expression: &str) {
        self.values.insert(
            (scope.to_string(), parameter.to_string()),
            expression.to_string(),
        );
    }
}

/// Where a parameter edit comes from.
#[derive(Clone, Copy, Debug, Default)]
pub struct EditContext<'a> {
    /// The owning object is (effectively) protected.
    pub owner_protected: bool,
    /// Parent tables for evaluation (setup, document).
    pub parents: &'a [&'a Table],
}

/// The parameters of one object or input (`CAMParameters`).
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct CamParameters {
    items: Vec<CamParameter>,
    #[serde(skip)]
    table: Table,
    /// Attached to a document object (edits are evaluated); false for inputs.
    attached: bool,
    /// Owner kind used as the user-default scope (e.g. a strategy name, `setup`).
    scope: String,
    /// Owner is an NC program (user defaults unsupported).
    is_nc_program: bool,
}

fn not_found(name: &str) -> CamError {
    CamError::bad_call(format!("there is no parameter named '{name}'"))
}

impl CamParameters {
    /// Parameters from definitions, initialized from the system defaults, overridden by stored
    /// user defaults when given.
    #[must_use]
    pub fn new(scope: &str, defs: Vec<ParameterDef>, user: Option<&UserDefaults>) -> Self {
        let mut items: Vec<CamParameter> = defs.into_iter().map(CamParameter::new).collect();
        if let Some(u) = user {
            for p in &mut items {
                if let Some(e) = u.get(scope, p.name()) {
                    p.expression = e.to_string();
                }
            }
        }
        let mut s = CamParameters {
            items,
            table: Table::new(),
            attached: false,
            scope: scope.to_string(),
            is_nc_program: scope == "ncprogram",
        };
        s.rebuild_table();
        s
    }

    pub(crate) fn rebuild_table(&mut self) {
        let mut t = Table::new();
        t.flags = std::mem::take(&mut self.table.flags);
        for p in &self.items {
            if !p.def.kind.is_geometry() {
                t.set(p.name(), &p.expression, &default_unit_name(&p.def.kind));
            }
        }
        self.table = t;
    }

    /// Marks the parameters as attached to a document object (edits are then evaluated).
    pub fn attach(&mut self) {
        self.attached = true;
    }

    /// True when attached to a document object.
    #[must_use]
    pub fn is_attached(&self) -> bool {
        self.attached
    }

    /// The user-default scope.
    #[must_use]
    pub fn scope(&self) -> &str {
        &self.scope
    }

    /// Apply the current local feature settings to all expressions in this owner.
    pub fn set_feature_flags(&mut self, flags: &cw_platform::flags::Flags) {
        self.table.set_feature_flags(flags.snapshot());
    }

    /// The expression table (for evaluation chains).
    #[must_use]
    pub fn table(&self) -> &Table {
        &self.table
    }

    /// Number of parameters.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// Parameter at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item(&self, index: usize) -> CamResult<&CamParameter> {
        self.items.get(index).ok_or_else(|| {
            CamError::bad_call(format!(
                "parameter index {index} is out of range (count {})",
                self.items.len()
            ))
        })
    }

    /// Parameter by internal name (`None` without error when absent).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&CamParameter> {
        self.items.iter().find(|p| p.name() == name)
    }

    fn index_of(&self, name: &str) -> CamResult<usize> {
        self.items
            .iter()
            .position(|p| p.name() == name)
            .ok_or_else(|| not_found(name))
    }

    /// All parameters in order.
    pub fn iter(&self) -> impl Iterator<Item = &CamParameter> {
        self.items.iter()
    }

    /// Sets the expression of `name` with the setter's checks in order: owner protected,
    /// deprecated, API read-only, enumeration value. Detached parameters (inputs) are stored
    /// without evaluation; attached ones are evaluated and a failed evaluation is code 3 with the
    /// new expression left stored (nothing restores the previous one).
    ///
    /// # Errors
    /// Code 3 for each failed check.
    pub fn set_expression(
        &mut self,
        name: &str,
        expression: &str,
        ctx: EditContext<'_>,
    ) -> CamResult<()> {
        let i = self.index_of(name)?;
        let p = &self.items[i];
        if ctx.owner_protected {
            return Err(CamError::bad_call(
                "the owning operation is protected and cannot be edited",
            ));
        }
        if p.def.is_deprecated {
            return Err(CamError::bad_call(format!(
                "parameter '{name}' is deprecated"
            )));
        }
        if p.def.is_api_read_only {
            return Err(CamError::bad_call(format!(
                "parameter '{name}' is read-only through the API"
            )));
        }
        if p.def.kind.is_geometry() {
            return Err(CamError::bad_call(format!(
                "parameter '{name}' holds geometry; apply a selection instead"
            )));
        }
        if let ParameterKind::Choice(choices) = &p.def.kind {
            let v = evaluate_in_chain(&[], expression, None);
            let ok = matches!(&v, Value::Str(s) if choices.iter().any(|c| &c.value == s));
            if !ok {
                return Err(CamError::bad_call(format!(
                    "'{expression}' is not a valid value of parameter '{name}'"
                )));
            }
        }
        self.items[i].expression = expression.to_string();
        let unit = default_unit_name(&self.items[i].def.kind);
        self.table.set(name, expression, &unit);
        if !self.attached {
            return Ok(());
        }
        match self.evaluate(name, ctx.parents) {
            Ok(_) => {
                self.items[i].error.clear();
                Ok(())
            }
            Err(e) => {
                self.items[i].error = e.message.clone();
                Err(CamError::bad_call(format!(
                    "the expression of parameter '{name}' could not be evaluated: {}",
                    e.message
                )))
            }
        }
    }

    /// Evaluates `name` to a typed value in internal units.
    ///
    /// # Errors
    /// Code 3 for an unknown name, a geometry kind without typed value, an evaluation failure
    /// or a value of the wrong type.
    pub fn evaluate(&self, name: &str, parents: &[&Table]) -> CamResult<ParameterValue> {
        let i = self.index_of(name)?;
        let p = &self.items[i];
        if let Some(g) = &p.geometry {
            return Ok(ParameterValue::Geometry(g.clone()));
        }
        let mut chain: Vec<&Table> = vec![&self.table];
        chain.extend_from_slice(parents);
        let v = crate::expr::table::value_in_chain(&chain, name);
        typed(&p.def.kind, &v).ok_or_else(|| {
            let why = match v.error_code() {
                Some(c) => match v.missing_symbol_name() {
                    Some(sym) => format!("{} ({sym})", c.name()),
                    None => c.name().to_string(),
                },
                None => ExprCode::IncompatibleTypes.name().to_string(),
            };
            CamError::bad_call(format!("parameter '{name}' has no valid value: {why}"))
        })
    }

    /// Convenience: a float parameter in internal units.
    #[must_use]
    pub fn float(&self, name: &str, parents: &[&Table]) -> Option<f64> {
        match self.evaluate(name, parents) {
            Ok(ParameterValue::Float { value, .. }) => Some(value),
            Ok(ParameterValue::Integer(i)) => Some(f64::from(i)),
            _ => None,
        }
    }

    /// Convenience: a boolean parameter.
    #[must_use]
    pub fn boolean(&self, name: &str, parents: &[&Table]) -> Option<bool> {
        match self.evaluate(name, parents) {
            Ok(ParameterValue::Boolean(b)) => Some(b),
            _ => None,
        }
    }

    /// Convenience: an integer parameter.
    #[must_use]
    pub fn integer(&self, name: &str, parents: &[&Table]) -> Option<i32> {
        match self.evaluate(name, parents) {
            Ok(ParameterValue::Integer(i)) => Some(i),
            _ => None,
        }
    }

    /// Convenience: a string or choice parameter.
    #[must_use]
    pub fn text(&self, name: &str, parents: &[&Table]) -> Option<String> {
        match self.evaluate(name, parents) {
            Ok(ParameterValue::String(s)) | Ok(ParameterValue::Choice(s)) => Some(s),
            _ => None,
        }
    }

    /// Sets a typed value: written back as an expression in the value type's base unit.
    ///
    /// # Errors
    /// As [`CamParameters::set_expression`], plus code 3 for a value of the wrong kind or a
    /// choice outside the list.
    pub fn set_value(
        &mut self,
        name: &str,
        value: ParameterValue,
        ctx: EditContext<'_>,
    ) -> CamResult<()> {
        let i = self.index_of(name)?;
        if let ParameterValue::Geometry(g) = value {
            if ctx.owner_protected || !self.items[i].is_editable() {
                return Err(CamError::bad_call("the geometry selection is read-only"));
            }
            return self.apply_geometry(name, g);
        }
        let expression = match (&self.items[i].def.kind, value) {
            (ParameterKind::Boolean, ParameterValue::Boolean(b)) => b.to_string(),
            (ParameterKind::Integer, ParameterValue::Integer(v)) => v.to_string(),
            (ParameterKind::Float(ty), ParameterValue::Float { value, .. }) => {
                let base = ty.to_base(value);
                match ty.base_unit() {
                    Some(u) => format!("{base:?} {}", u.short_name()),
                    None => format!("{base:?}"),
                }
            }
            (ParameterKind::String, ParameterValue::String(s)) => quote(&s),
            (ParameterKind::Choice(_), ParameterValue::Choice(s)) => quote(&s),
            _ => {
                return Err(CamError::bad_call(format!(
                    "the value does not match the type of parameter '{name}'"
                )));
            }
        };
        self.set_expression(name, &expression, ctx)
    }

    /// Mutable geometry payload of a geometry parameter (for the parameter value's apply).
    ///
    /// # Errors
    /// Code 3 for an unknown name or a non-geometry parameter.
    pub fn geometry_mut(&mut self, name: &str) -> CamResult<&mut GeometryValue> {
        let i = self.index_of(name)?;
        self.items[i]
            .geometry
            .as_mut()
            .ok_or_else(|| CamError::bad_call(format!("parameter '{name}' holds no geometry")))
    }

    /// Replaces the geometry payload (the `apply...` of a geometry parameter value).
    ///
    /// # Errors
    /// Code 3 for an unknown name, a non-geometry parameter or a payload of another kind.
    pub fn apply_geometry(&mut self, name: &str, value: GeometryValue) -> CamResult<()> {
        let slot = self.geometry_mut(name)?;
        if std::mem::discriminant(slot) != std::mem::discriminant(&value) {
            return Err(CamError::bad_call(format!(
                "the selection kind does not match parameter '{name}'"
            )));
        }
        *slot = value;
        Ok(())
    }

    /// Resets every parameter to its system default; true on success.
    pub fn reset_to_system_defaults(&mut self) -> bool {
        for p in &mut self.items {
            p.expression = p.def.default_expression.clone();
            p.error.clear();
        }
        self.rebuild_table();
        true
    }

    /// The stored user default of `name`, falling back to the system default.
    ///
    /// # Errors
    /// Code 3 when the owner has no user-default support (NC programs, geometry parameters).
    pub fn user_default_expression(&self, name: &str, user: &UserDefaults) -> CamResult<String> {
        let i = self.index_of(name)?;
        let p = &self.items[i];
        if self.is_nc_program || !p.def.supports_user_default {
            return Err(CamError::bad_call(
                "this parameter does not support user defaults",
            ));
        }
        Ok(user
            .get(&self.scope, name)
            .unwrap_or(&p.def.default_expression)
            .to_string())
    }

    /// Stores the current expression as the user default.
    ///
    /// # Errors
    /// Code 3 for a deprecated parameter or one without user-default support.
    pub fn save_expression_as_user_default(
        &self,
        name: &str,
        user: &mut UserDefaults,
    ) -> CamResult<bool> {
        let i = self.index_of(name)?;
        let p = &self.items[i];
        if p.def.is_deprecated {
            return Err(CamError::bad_call(format!(
                "parameter '{name}' is deprecated"
            )));
        }
        if self.is_nc_program || !p.def.supports_user_default {
            return Err(CamError::bad_call(
                "this parameter does not support user defaults",
            ));
        }
        user.set(&self.scope, name, &p.expression);
        Ok(true)
    }
}

fn default_unit_name(kind: &ParameterKind) -> String {
    match kind {
        ParameterKind::Float(ty) => ty
            .base_unit()
            .map(|u| u.short_name().to_string())
            .unwrap_or_default(),
        _ => String::new(),
    }
}

/// Converts an evaluated value to the parameter's typed value.
fn typed(kind: &ParameterKind, v: &Value) -> Option<ParameterValue> {
    Some(match (kind, v) {
        (ParameterKind::Boolean, Value::Bool(b)) => ParameterValue::Boolean(*b),
        (ParameterKind::Integer, Value::Int(i)) => ParameterValue::Integer(*i),
        (ParameterKind::Integer, Value::Double(d)) if d.fract() == 0.0 && d.abs() < 2.1e9 => {
            ParameterValue::Integer(*d as i32)
        }
        (ParameterKind::Float(ty), v) => ParameterValue::Float {
            value: ty.to_internal(v.as_f64()?),
            value_type: *ty,
        },
        (ParameterKind::String, Value::Str(s)) => ParameterValue::String(s.clone()),
        (ParameterKind::Choice(choices), Value::Str(s))
            if choices.iter().any(|c| &c.value == s) =>
        {
            ParameterValue::Choice(s.clone())
        }
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorCode;

    #[test]
    fn strategy_features_survive_table_rebuild() {
        let mut flags = cw_platform::flags::Flags::parse(
            br#"{"featureFlags":[{"name":"custom","type":"OPTIONAL_FEATURE"}]}"#,
            "linux",
        )
        .unwrap();
        let def = ParameterDef::new(
            "visible",
            "Visible",
            ParameterKind::Boolean,
            "Util.featureFlagEnabled('custom') && Util.featureFlagEnabled('reusable-selections')",
        );
        let mut params = CamParameters::new("setup", vec![def], None);
        assert_eq!(params.boolean("visible", &[]), Some(false));
        flags.options.insert("custom".into(), true);
        params.set_feature_flags(&flags);
        params.reset_to_system_defaults();
        assert_eq!(params.boolean("visible", &[]), Some(true));
    }

    fn sample() -> CamParameters {
        CamParameters::new(
            "contour2d",
            vec![
                ParameterDef::length("tool_diameter", "Tool diameter", "6"),
                ParameterDef::length("stepover", "Stepover", "1"),
                ParameterDef::float(
                    "tool_feedCutting",
                    "Cutting feed",
                    FloatParameterValueTypes::LinearVelocityValueType,
                    "1000",
                ),
                ParameterDef::float(
                    "angle",
                    "Angle",
                    FloatParameterValueTypes::AngleValueType,
                    "90",
                ),
                ParameterDef::boolean("doRamp", "Ramp", true),
                ParameterDef::integer("numberOfStepdowns", "Stepdowns", 3),
                ParameterDef::choice(
                    "compensationType",
                    "Compensation",
                    &["computer", "control", "wear"],
                    "computer",
                ),
                ParameterDef::string("operation-comment", "Comment", "a 'quoted' note"),
                ParameterDef::length("old", "Old", "1").deprecated(),
                ParameterDef::length("locked", "Locked", "1").api_read_only(),
                ParameterDef::geometry("contours", "Contours", ParameterKind::CadContours2d),
            ],
            None,
        )
    }

    #[test]
    fn typed_values_use_internal_units() {
        let p = sample();
        assert_eq!(p.float("tool_diameter", &[]), Some(0.6));
        assert_eq!(p.float("tool_feedCutting", &[]), Some(1000.0));
        assert!((p.float("angle", &[]).unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
        assert_eq!(p.boolean("doRamp", &[]), Some(true));
        assert_eq!(p.integer("numberOfStepdowns", &[]), Some(3));
        assert_eq!(p.text("compensationType", &[]).as_deref(), Some("computer"));
        assert_eq!(
            p.text("operation-comment", &[]).as_deref(),
            Some("a 'quoted' note")
        );
        assert_eq!(p.item(99).unwrap_err().code, ErrorCode::BadApiCall);
        assert!(p.item_by_name("nope").is_none());
    }

    #[test]
    fn expressions_reference_other_parameters_and_parents() {
        let mut p = sample();
        p.attach();
        p.set_expression("stepover", "tool_diameter * 0.4", EditContext::default())
            .unwrap();
        assert!((p.float("stepover", &[]).unwrap() - 0.24).abs() < 1e-12);
        let mut setup = Table::new();
        setup.set("stockSides", "2", "mm");
        p.set_expression(
            "stepover",
            "stockSides + 1",
            EditContext {
                owner_protected: false,
                parents: &[&setup],
            },
        )
        .unwrap();
        assert!((p.float("stepover", &[&setup]).unwrap() - 0.3).abs() < 1e-12);
    }

    #[test]
    fn setter_checks_in_order() {
        let mut p = sample();
        p.attach();
        let protected = EditContext {
            owner_protected: true,
            parents: &[],
        };
        assert_eq!(
            p.set_expression("old", "1", protected).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        assert!(
            p.set_expression("old", "1", EditContext::default())
                .unwrap_err()
                .message
                .contains("deprecated")
        );
        assert!(
            p.set_expression("locked", "1", EditContext::default())
                .unwrap_err()
                .message
                .contains("read-only")
        );
        assert!(
            p.set_expression("compensationType", "'bogus'", EditContext::default())
                .is_err()
        );
        p.set_expression("compensationType", "'wear'", EditContext::default())
            .unwrap();
        // An attached parameter whose expression fails to evaluate is code 3, stays stored.
        let e = p
            .set_expression("stepover", "nope * 2", EditContext::default())
            .unwrap_err();
        assert_eq!(e.code, ErrorCode::BadApiCall);
        assert_eq!(p.item_by_name("stepover").unwrap().expression(), "nope * 2");
        assert!(!p.item_by_name("stepover").unwrap().error.is_empty());
    }

    #[test]
    fn detached_inputs_store_without_evaluating() {
        let mut p = sample();
        p.set_expression("stepover", "nope * 2", EditContext::default())
            .unwrap();
        assert!(p.float("stepover", &[]).is_none());
        assert!(p.reset_to_system_defaults());
        assert_eq!(p.float("stepover", &[]), Some(0.1));
    }

    #[test]
    fn set_value_writes_base_unit_expressions() {
        let mut p = sample();
        p.attach();
        p.set_value(
            "tool_diameter",
            ParameterValue::Float {
                value: 1.27,
                value_type: FloatParameterValueTypes::LengthValueType,
            },
            EditContext::default(),
        )
        .unwrap();
        assert_eq!(
            p.item_by_name("tool_diameter").unwrap().expression(),
            "12.7 mm"
        );
        assert!((p.float("tool_diameter", &[]).unwrap() - 1.27).abs() < 1e-12);
        assert!(
            p.set_value("doRamp", ParameterValue::Integer(1), EditContext::default())
                .is_err()
        );
        p.set_value(
            "compensationType",
            ParameterValue::Choice("control".into()),
            EditContext::default(),
        )
        .unwrap();
    }

    #[test]
    fn user_defaults() {
        let mut user = UserDefaults::default();
        let mut p = sample();
        p.attach();
        p.set_expression("stepover", "2mm", EditContext::default())
            .unwrap();
        assert_eq!(p.user_default_expression("stepover", &user).unwrap(), "1mm");
        assert!(
            p.save_expression_as_user_default("stepover", &mut user)
                .unwrap()
        );
        assert_eq!(p.user_default_expression("stepover", &user).unwrap(), "2mm");
        assert!(p.save_expression_as_user_default("old", &mut user).is_err());
        let fresh = CamParameters::new(
            "contour2d",
            vec![ParameterDef::length("stepover", "S", "1")],
            Some(&user),
        );
        assert_eq!(fresh.item_by_name("stepover").unwrap().expression(), "2mm");
        let nc = CamParameters::new(
            "ncprogram",
            vec![ParameterDef::string("nc_program_name", "N", "1001")],
            None,
        );
        assert!(
            nc.user_default_expression("nc_program_name", &user)
                .is_err()
        );
    }

    #[test]
    fn geometry_parameters_apply_whole_payloads() {
        let mut p = sample();
        assert!(
            p.set_expression("contours", "1", EditContext::default())
                .is_err()
        );
        let mut sel = CurveSelections::new();
        sel.create_new_chain_selection();
        p.apply_geometry("contours", GeometryValue::Contours(sel))
            .unwrap();
        match p.evaluate("contours", &[]).unwrap() {
            ParameterValue::Geometry(GeometryValue::Contours(c)) => assert_eq!(c.count(), 1),
            other => panic!("unexpected {other:?}"),
        }
        assert!(
            p.apply_geometry("contours", GeometryValue::Objects(vec![]))
                .is_err()
        );
    }
}
