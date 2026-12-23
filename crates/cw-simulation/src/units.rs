//! Units (§14): the document's units state, the default-units copy
//! (`SimDefaultUnits`), the units manager (`SimUnitsManager`) and the simulation
//! internal unit set (§1.2).
//!
//! # Internal units (§1.2, §14.2)
//!
//! Internal values are SI except that length is cm, which carries into the derived
//! units: force is kg·cm/s² (1.0 = 0.01 N), moment kg·cm²/s² (1.0 = 1e-4 N·m),
//! pressure and modulus kg/(cm·s²) (1.0 = 100 Pa), density kg/cm³ and acceleration
//! cm/s². Base internal units: length cm, mass kg, time s, angle rad, temperature K.
//! Setters and getters never convert to display units; [`SimUnitsManager`] is the only
//! conversion facility.
//!
//! # Copy semantics (§14.1)
//!
//! `SimDefaultUnits` holds a copy of the document's default simulation units.
//! `unitSystem` is not part of the copy: it reads and writes the document directly and
//! no assignment back is needed. Setting Metric SI or Imperial immediately changes
//! every default unit to match the system and discards any staged custom changes.
//! `forceUnit` is staged in the copy and commits by assigning the object back; on
//! commit the active unit system first becomes Custom, unless the staged choice is
//! identical to the active force unit, and then only the force unit changes.
//!
//! # Unit sets (§14.1)
//!
//! Each system has a default unit per [`UnitQuantity`]: Metric SI and Imperial use
//! fixed sets, Custom activates the document's stored custom set, so committed
//! custom values come back after a switch away and back.

use cw_expr::{
    NoVariables, evaluate_expression, is_valid_expression, standardize_error_code,
    standardize_expression,
};
use cw_units::{UnitContext, UnitError, UnitSystem, convert, force_unit_string, parse_unit};

use crate::enums::{ForceUnits, SimulationUnitSystems};
use crate::error::{ErrorCode, SimError, internal_validation_message};

/// The internal force unit kg·cm/s² in newtons: 1.0 internal force = 0.01 N (§1.2).
pub const INTERNAL_FORCE_TO_NEWTON: f64 = 0.01;
/// The internal moment unit kg·cm²/s² in newton-metres: 1.0 = 1e-4 N·m (§1.2).
pub const INTERNAL_MOMENT_TO_NM: f64 = 1e-4;
/// The internal pressure and modulus unit kg/(cm·s²) in pascals: 1.0 = 100 Pa (§1.2).
pub const INTERNAL_PRESSURE_TO_PA: f64 = 100.0;

/// Converts an internal force (kg·cm/s²) to newtons.
#[must_use]
pub fn internal_force_to_newton(value: f64) -> f64 {
    value * INTERNAL_FORCE_TO_NEWTON
}

/// Converts an internal moment (kg·cm²/s²) to newton-metres.
#[must_use]
pub fn internal_moment_to_nm(value: f64) -> f64 {
    value * INTERNAL_MOMENT_TO_NM
}

/// Converts an internal pressure or modulus (kg/(cm·s²)) to pascals.
#[must_use]
pub fn internal_pressure_to_pa(value: f64) -> f64 {
    value * INTERNAL_PRESSURE_TO_PA
}

/// The quantities of a simulation unit set (§14.1), in table order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum UnitQuantity {
    /// Length.
    Length,
    /// Mass.
    Mass,
    /// Time.
    Time,
    /// Force.
    Force,
    /// Pressure.
    Pressure,
    /// Temperature.
    Temperature,
    /// Energy.
    Energy,
    /// Power.
    Power,
    /// Acceleration.
    Acceleration,
    /// Flow rate.
    FlowRate,
    /// Angle.
    Angle,
    /// Velocity.
    Velocity,
    /// Viscosity.
    Viscosity,
    /// Voltage.
    Voltage,
    /// Electric current.
    Current,
    /// Electric resistance.
    Resistance,
}

impl UnitQuantity {
    /// Every quantity, in table order.
    pub const ALL: [Self; 16] = [
        Self::Length,
        Self::Mass,
        Self::Time,
        Self::Force,
        Self::Pressure,
        Self::Temperature,
        Self::Energy,
        Self::Power,
        Self::Acceleration,
        Self::FlowRate,
        Self::Angle,
        Self::Velocity,
        Self::Viscosity,
        Self::Voltage,
        Self::Current,
        Self::Resistance,
    ];

    /// The position in a unit set.
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }
}

/// The Metric SI default units (§14.1), per [`UnitQuantity`].
pub const METRIC_SI_UNITS: [&str; 16] = [
    "mm", "kg", "s", "N", "MPa", "K", "J", "W", "m/s^2", "CMH", "deg", "m/s", "N*s/m^2", "V", "A",
    "ohm",
];

/// The Imperial default units (§14.1), per [`UnitQuantity`].
pub const IMPERIAL_UNITS: [&str; 16] = [
    "in",
    "lbmass",
    "s",
    "lbforce",
    "psi",
    "F",
    "Btu",
    "Btu/s",
    "ft/s^2",
    "CFM",
    "deg",
    "ft/s",
    "lbforce*s/ft^2",
    "V",
    "A",
    "ohm",
];

/// The custom unit set a new document starts with, per [`UnitQuantity`].
pub const INITIAL_CUSTOM_UNITS: [&str; 16] = [
    "mm", "kg", "s", "N", "MPa", "degC", "J", "W", "m/s^2", "m^3/h", "deg", "m/s", "N*s/m^2", "V",
    "A", "ohm",
];

/// The force unit a unit string names, if it is one of the [`ForceUnits`].
#[must_use]
pub fn force_unit_of(unit: &str) -> Option<ForceUnits> {
    [
        ForceUnits::NewtonForceUnit,
        ForceUnits::DyneForceUnit,
        ForceUnits::PoundForceUnit,
        ForceUnits::OunceForceUnit,
        ForceUnits::TonForceUnit,
    ]
    .into_iter()
    .find(|f| force_unit_name(*f) == Some(unit))
}

/// The unit string of a concrete force unit; `None` for the default alias
/// and the unknown value.
#[must_use]
pub fn force_unit_name(unit: ForceUnits) -> Option<&'static str> {
    cw_units::ForceUnits::from_api(unit.api_value()).and_then(cw_units::ForceUnits::unit_string)
}

/// The document's units state: the active simulation unit system and the
/// document's stored custom unit set.
///
/// Metric SI and Imperial use their fixed unit sets. Custom activates the
/// stored custom set: each quantity keeps whatever unit it holds there, so
/// committed custom values come back after a switch away and back. A new
/// document's custom set is [`INITIAL_CUSTOM_UNITS`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SimUnitsState {
    pub(crate) system: SimulationUnitSystems,
    pub(crate) custom: [String; 16],
}

impl SimUnitsState {
    /// A fresh document: Metric SI, with the initial custom set stored.
    #[must_use]
    pub fn new() -> Self {
        Self {
            system: SimulationUnitSystems::MetricSIUnitSystem,
            custom: INITIAL_CUSTOM_UNITS.map(str::to_owned),
        }
    }

    /// `unitSystem`: the active simulation unit system.
    #[must_use]
    pub const fn unit_system(&self) -> SimulationUnitSystems {
        self.system
    }

    /// Sets the unit system directly; an invalid value fails with code 3
    /// (§14.1). The stored custom set is untouched; Custom activates it.
    pub fn set_unit_system(&mut self, value: i32) -> Result<(), SimError> {
        self.system = SimulationUnitSystems::from_api(value)
            .ok_or_else(|| bad_api("the unit system value is not a valid SimulationUnitSystems"))?;
        Ok(())
    }

    /// The active default unit of a quantity.
    #[must_use]
    pub fn unit(&self, quantity: UnitQuantity) -> &str {
        match self.system {
            SimulationUnitSystems::MetricSIUnitSystem => METRIC_SI_UNITS[quantity.index()],
            SimulationUnitSystems::ImperialUnitSystem => IMPERIAL_UNITS[quantity.index()],
            SimulationUnitSystems::CustomUnitSystem => &self.custom[quantity.index()],
        }
    }

    /// The stored custom unit of a quantity (active only under Custom).
    #[must_use]
    pub fn custom_unit(&self, quantity: UnitQuantity) -> &str {
        &self.custom[quantity.index()]
    }

    /// The document's active force unit; `None` when the active force unit
    /// string names none of the [`ForceUnits`] (then `getForceUnitString`
    /// fails with code 2).
    #[must_use]
    pub fn active_force_unit(&self) -> Option<ForceUnits> {
        force_unit_of(self.unit(UnitQuantity::Force))
    }

    /// The document's default **length** unit, the units manager's default
    /// unit parameter (§14.2): the active set's length unit.
    #[must_use]
    pub fn default_length_unit(&self) -> &str {
        self.unit(UnitQuantity::Length)
    }

    /// The expression context of the active system: the design unit system
    /// whose length and mass units match (Metric SI maps to metre-kilogram,
    /// Imperial to foot-pound); Custom uses the custom set's length and mass
    /// units, falling back to centimetre and gram for a unit the parser does
    /// not know.
    #[must_use]
    pub fn unit_context(&self) -> UnitContext {
        match self.system {
            SimulationUnitSystems::MetricSIUnitSystem => {
                UnitContext::for_system(UnitSystem::MeterKilogram)
            }
            SimulationUnitSystems::ImperialUnitSystem => {
                UnitContext::for_system(UnitSystem::FootPound)
            }
            SimulationUnitSystems::CustomUnitSystem => {
                let base = UnitContext::for_system(UnitSystem::Custom);
                UnitContext::custom(
                    parse_unit(self.custom_unit(UnitQuantity::Length)).unwrap_or(base.length),
                    parse_unit(self.custom_unit(UnitQuantity::Mass)).unwrap_or(base.mass),
                )
            }
        }
    }
}

impl Default for SimUnitsState {
    fn default() -> Self {
        Self::new()
    }
}

/// Builds a code-3 (bad API call) error.
fn bad_api(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

/// A copy of the document's default simulation units (`SimDefaultUnits`, §14.1).
///
/// The copy carries the document state it was read from; `set_unit_system` updates
/// that state directly (no assignment back is needed), and `commit` applies the staged
/// force unit when the copy is assigned back to `Simulations.simulationDefaultUnits`.
#[derive(Debug, Clone, PartialEq)]
pub struct SimDefaultUnits {
    doc: SimUnitsState,
    /// The staged force unit; `None` is the read-only `DefaultForceUnit` alias.
    staged_force_unit: Option<ForceUnits>,
    /// The copy was read from a closed document (the orphan case): setting a unit
    /// system on it fails.
    closed_document: bool,
}

impl SimDefaultUnits {
    /// Reads the copy from the document's units state; `None` models
    /// `Simulations.simulationDefaultUnits(null)` and fails with code 3 (§14.1).
    pub fn read(doc: Option<&SimUnitsState>) -> Result<Self, SimError> {
        let Some(doc) = doc else {
            return Err(bad_api(
                "simulationDefaultUnits(null) is not a valid document units object",
            ));
        };
        Ok(Self {
            doc: doc.clone(),
            staged_force_unit: None,
            closed_document: false,
        })
    }

    /// The orphan case: a copy obtained from a closed document. Setting a unit system
    /// on it fails (test `SimUnits`).
    #[must_use]
    pub fn from_closed_document(doc: &SimUnitsState) -> Self {
        Self {
            doc: doc.clone(),
            staged_force_unit: None,
            closed_document: true,
        }
    }

    /// `unitSystem`: reads the document directly; no assignment back is needed.
    #[must_use]
    pub const fn unit_system(&self) -> SimulationUnitSystems {
        self.doc.unit_system()
    }

    /// Sets `unitSystem` directly on the document (§14.1):
    ///
    /// * on a copy from a closed document it fails with code 3;
    /// * an invalid value fails with code 3;
    /// * Metric SI or Imperial immediately change every default unit to match the
    ///   system and discard any staged custom changes in the copy;
    /// * Custom applies immediately and activates the document's stored custom
    ///   set; unlike Metric SI and Imperial, staged edits in the copy are kept.
    pub fn set_unit_system(&mut self, value: i32) -> Result<(), SimError> {
        if self.closed_document {
            return Err(bad_api(
                "the unit system cannot be set on a copy from a closed document",
            ));
        }
        let system = SimulationUnitSystems::from_api(value)
            .ok_or_else(|| bad_api("the unit system value is not a valid SimulationUnitSystems"))?;
        self.doc.set_unit_system(value)?;
        if matches!(
            system,
            SimulationUnitSystems::MetricSIUnitSystem | SimulationUnitSystems::ImperialUnitSystem
        ) {
            // Every default unit changes to match the system: staged custom changes
            // are discarded.
            self.staged_force_unit = None;
        }
        Ok(())
    }

    /// `forceUnit`: the staged choice, or the read-only `DefaultForceUnit` alias when
    /// nothing is staged.
    #[must_use]
    pub const fn force_unit(&self) -> ForceUnits {
        match self.staged_force_unit {
            Some(f) => f,
            None => ForceUnits::DefaultForceUnit,
        }
    }

    /// Sets the staged force unit. `DefaultForceUnit` is read-only and `UnknownForceUnit`
    /// names no unit; both are rejected with code 3, each with its own message (§14.1).
    pub fn set_force_unit(&mut self, value: ForceUnits) -> Result<(), SimError> {
        match value {
            ForceUnits::DefaultForceUnit => Err(bad_api(
                "DefaultForceUnit is read-only and means the document's active force unit",
            )),
            ForceUnits::UnknownForceUnit => {
                Err(bad_api("UnknownForceUnit does not name a force unit"))
            }
            _ => {
                self.staged_force_unit = Some(value);
                Ok(())
            }
        }
    }

    /// The commit rule of §14.1: assigns the staged force unit to the document state.
    ///
    /// Nothing changes when the staged choice is identical to the active force
    /// unit. Otherwise the active unit system first becomes `CustomUnitSystem`
    /// (activating the stored custom set), then only the force unit of that set
    /// changes. With nothing staged the document state is unchanged.
    pub fn commit(&self, target: &mut SimUnitsState) {
        let Some(staged) = self.staged_force_unit else {
            return;
        };
        if target.active_force_unit() == Some(staged) {
            return;
        }
        let Some(name) = force_unit_name(staged) else {
            return;
        };
        target.system = SimulationUnitSystems::CustomUnitSystem;
        target.custom[UnitQuantity::Force.index()] = name.to_owned();
    }

    /// The document state the copy currently reflects (the state written directly by
    /// `set_unit_system`, before any commit).
    #[must_use]
    pub const fn doc_state(&self) -> &SimUnitsState {
        &self.doc
    }
}

/// `SimUnitsManager` (§14.2), deriving the core units manager: the force-unit strings
/// and the inherited expression members (`evaluateExpression`, `isValidExpression`,
/// `standardizeExpression`, `convert`).
///
/// The inherited members' optional unit parameter defaults to the document's default
/// **length** unit, so callers must pass an explicit unit for anything else. A failed
/// numeric member returns [`cw_units::API_FAILURE_VALUE`] (−1.0) and records its code
/// as the last error; the members here return the error instead, and the API layer
/// maps it to the zero value.
#[derive(Debug, Clone, PartialEq)]
pub struct SimUnitsManager<'a> {
    state: &'a SimUnitsState,
}

impl<'a> SimUnitsManager<'a> {
    /// A manager over the document's units state.
    #[must_use]
    pub const fn new(state: &'a SimUnitsState) -> Self {
        Self { state }
    }

    /// The units state the manager resolves against.
    #[must_use]
    pub const fn state(&self) -> &'a SimUnitsState {
        self.state
    }

    /// `getForceUnitString(units)`: the unit string for a `ForceUnits` value, which can
    /// then be passed to `evaluateExpression` / `convert` / `formatValue`.
    ///
    /// `DefaultForceUnit` (0, also the default argument) resolves the active unit
    /// system's force unit; values 2 to 6 map to the unit objects Newton, Dyne,
    /// LbForce, OunceForce and TonForce and return that unit's abbreviation. With no
    /// argument it returns the string for the document's default force unit.
    ///
    /// # Errors
    /// Code 2 (`InternalValidationError`) — although a caller can trigger it — for
    /// `UnknownForceUnit` (1), any value outside 0..6, `DefaultForceUnit` with no
    /// active unit system, or a missing active unit system.
    pub fn get_force_unit_string(&self, units: i32) -> Result<&'static str, SimError> {
        let active = self
            .state
            .active_force_unit()
            .and_then(|f| cw_units::ForceUnits::from_api(f.api_value()));
        match force_unit_string(units, active) {
            Ok(s) => Ok(s),
            Err(UnitError::Internal) => Err(SimError::new(
                ErrorCode::InternalValidation,
                internal_validation_message(&format!("getForceUnitString({units})")),
            )),
            Err(other) => Err(SimError::new(
                ErrorCode::from_api(other.api_code()).unwrap_or(ErrorCode::InternalValidation),
                internal_validation_message(&format!("getForceUnitString({units})")),
            )),
        }
    }

    /// `evaluateExpression(expression[, units])`: evaluates to a value in internal
    /// units; a bare number is read in `units` (the document's default length unit by
    /// default).
    ///
    /// # Errors
    /// Code 6 (`ExpressionError`) for an unknown unit name, a dimensionally wrong unit
    /// or a sum of incompatible units; the API layer returns −1.0 with that last error.
    pub fn evaluate_expression(
        &self,
        expression: &str,
        units: Option<&str>,
    ) -> Result<f64, SimError> {
        let units = units.unwrap_or_else(|| self.state.default_length_unit());
        let context = self.state.unit_context();
        evaluate_expression(expression, units, &context, &NoVariables)
            .map_err(|e| expression_error(&e))
    }

    /// `isValidExpression(expression[, units])`: whether the expression evaluates and
    /// its dimension matches `units`; false for an empty or non-numeric expression.
    #[must_use]
    pub fn is_valid_expression(&self, expression: &str, units: Option<&str>) -> bool {
        let units = units.unwrap_or_else(|| self.state.default_length_unit());
        let context = self.state.unit_context();
        is_valid_expression(expression, units, &context, &NoVariables)
    }

    /// `standardizeExpression(expression[, units])`: the canonical text of the
    /// expression.
    ///
    /// # Errors
    /// Code 3 (`BadApiCallError`) for empty text and the expression-error code 6 for
    /// every other failure.
    pub fn standardize_expression(
        &self,
        expression: &str,
        units: Option<&str>,
    ) -> Result<String, SimError> {
        let units = units.unwrap_or_else(|| self.state.default_length_unit());
        let context = self.state.unit_context();
        standardize_expression(expression, units, &context, &NoVariables).map_err(|e| {
            let code = standardize_error_code(expression, &e);
            SimError::new(
                ErrorCode::from_api(code).unwrap_or(ErrorCode::Expression),
                e.to_string(),
            )
        })
    }

    /// `convert(value, from, to[, context])`: converts between two unit strings
    /// through the internal units.
    ///
    /// # Errors
    /// The unit error's code: 6 for a bad unit string or a dimension mismatch, 3 for
    /// an out-of-range argument, 2 for missing state.
    pub fn convert(&self, value: f64, from: &str, to: &str) -> Result<f64, SimError> {
        let context = self.state.unit_context();
        convert(value, from, to, Some(&context)).map_err(|e| {
            SimError::new(
                ErrorCode::from_api(e.api_code()).unwrap_or(ErrorCode::Expression),
                e.to_string(),
            )
        })
    }
}

/// Maps an expression error to the code-6 error the API records.
fn expression_error(e: &cw_expr::ExprError) -> SimError {
    SimError::new(
        ErrorCode::from_api(e.api_code()).unwrap_or(ErrorCode::Expression),
        e.to_string(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The internal unit set: force kg·cm/s² = 0.01 N, moment kg·cm²/s² = 1e-4 N·m,
    /// pressure kg/(cm·s²) = 100 Pa.
    #[test]
    fn internal_unit_conversions() {
        assert_eq!(internal_force_to_newton(1.0), 0.01);
        assert_eq!(internal_force_to_newton(250.0), 2.5);
        assert_eq!(internal_moment_to_nm(1.0), 1e-4);
        assert_eq!(internal_pressure_to_pa(1.0), 100.0);
        // 1 MPa = 1e6 Pa = 1e4 internal pressure units.
        assert_eq!(internal_pressure_to_pa(1e4), 1e6);
        assert_eq!(INTERNAL_FORCE_TO_NEWTON, 0.01);
        assert_eq!(INTERNAL_MOMENT_TO_NM, 1e-4);
        assert_eq!(INTERNAL_PRESSURE_TO_PA, 100.0);
    }

    /// A fresh document is Metric SI with the newton; the default length unit is mm.
    #[test]
    fn fresh_document_state() {
        let state = SimUnitsState::new();
        assert_eq!(
            state.unit_system(),
            SimulationUnitSystems::MetricSIUnitSystem
        );
        assert_eq!(state.active_force_unit(), Some(ForceUnits::NewtonForceUnit));
        assert_eq!(state.default_length_unit(), "mm");
    }

    /// `getForceUnitString`: 2 to 6 give the abbreviations, `Default` resolves the
    /// active force unit, `Unknown` and out-of-range values fail with code 2, and a
    /// missing active unit system also fails with code 2.
    #[test]
    fn force_unit_strings() {
        let state = SimUnitsState::new();
        let mgr = SimUnitsManager::new(&state);
        assert_eq!(mgr.get_force_unit_string(2).unwrap(), "N");
        assert_eq!(mgr.get_force_unit_string(3).unwrap(), "dyne");
        assert_eq!(mgr.get_force_unit_string(4).unwrap(), "lbforce");
        assert_eq!(mgr.get_force_unit_string(5).unwrap(), "ounceforce");
        assert_eq!(mgr.get_force_unit_string(6).unwrap(), "tonforce");
        // Default (0) resolves the active unit system's force unit.
        assert_eq!(mgr.get_force_unit_string(0).unwrap(), "N");
        // UnknownForceUnit (1) and out-of-enum values: code 2.
        for bad in [1, 7, -1, 100] {
            let err = mgr.get_force_unit_string(bad).unwrap_err();
            assert_eq!(err.code(), ErrorCode::InternalValidation, "value {bad}");
            assert!(
                err.message()
                    .starts_with(crate::error::INTERNAL_VALIDATION_TAG)
            );
        }
        // A Custom system with no force unit: Default fails with code 2 too.
        let mut custom = SimUnitsState::new();
        custom.system = SimulationUnitSystems::CustomUnitSystem;
        custom.custom[UnitQuantity::Force.index()] = "kN".to_owned();
        let mgr2 = SimUnitsManager::new(&custom);
        assert_eq!(
            mgr2.get_force_unit_string(0).unwrap_err().code(),
            ErrorCode::InternalValidation
        );
        // An explicit unit still works with no active unit system.
        assert_eq!(mgr2.get_force_unit_string(2).unwrap(), "N");
    }

    /// The Imperial system resolves the force unit to pound-force; the test fixes
    /// 1 lbforce ≈ 4.44822 N and back ≈ 0.22481.
    #[test]
    fn imperial_force_unit_and_conversion() {
        let mut state = SimUnitsState::new();
        state.set_unit_system(1).unwrap();
        assert_eq!(
            state.unit_system(),
            SimulationUnitSystems::ImperialUnitSystem
        );
        assert_eq!(state.active_force_unit(), Some(ForceUnits::PoundForceUnit));
        assert_eq!(state.default_length_unit(), "in");
        let mgr = SimUnitsManager::new(&state);
        assert_eq!(mgr.get_force_unit_string(0).unwrap(), "lbforce");
        let to_n = mgr.convert(1.0, "lbforce", "N").unwrap();
        assert!(
            (to_n - 4.44822).abs() < 1e-4,
            "1 lbforce ≈ 4.44822 N, got {to_n}"
        );
        let back = mgr.convert(1.0, "N", "lbforce").unwrap();
        assert!(
            (back - 0.22481).abs() < 1e-4,
            "1 N ≈ 0.22481 lbforce, got {back}"
        );
    }

    /// `simulationDefaultUnits(null)` fails with code 3; a fresh copy reads Metric SI
    /// and the read-only Default force unit.
    #[test]
    fn default_units_read_and_null() {
        let err = SimDefaultUnits::read(None).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        let state = SimUnitsState::new();
        let copy = SimDefaultUnits::read(Some(&state)).unwrap();
        assert_eq!(
            copy.unit_system(),
            SimulationUnitSystems::MetricSIUnitSystem
        );
        assert_eq!(copy.force_unit(), ForceUnits::DefaultForceUnit);
    }

    /// `DefaultForceUnit` and `UnknownForceUnit` are rejected with code 3, each with
    /// its own message; a real unit stages.
    #[test]
    fn force_unit_setter_rejections() {
        let state = SimUnitsState::new();
        let mut copy = SimDefaultUnits::read(Some(&state)).unwrap();
        let e1 = copy
            .set_force_unit(ForceUnits::DefaultForceUnit)
            .unwrap_err();
        let e2 = copy
            .set_force_unit(ForceUnits::UnknownForceUnit)
            .unwrap_err();
        assert_eq!(e1.code(), ErrorCode::BadApiCall);
        assert_eq!(e2.code(), ErrorCode::BadApiCall);
        assert_ne!(e1.message(), e2.message(), "two distinct messages");
        assert!(copy.set_force_unit(ForceUnits::DyneForceUnit).is_ok());
        assert_eq!(copy.force_unit(), ForceUnits::DyneForceUnit);
    }

    /// The commit rule: committing a force unit identical to the active system's force
    /// unit keeps the system; any other staged choice makes it Custom. With nothing
    /// staged the document state is unchanged.
    #[test]
    fn commit_rule() {
        let state = SimUnitsState::new();
        // Metric SI + Newton staged: identical, system stays Metric SI.
        let mut copy = SimDefaultUnits::read(Some(&state)).unwrap();
        copy.set_force_unit(ForceUnits::NewtonForceUnit).unwrap();
        let mut target = state.clone();
        copy.commit(&mut target);
        assert_eq!(
            target.unit_system(),
            SimulationUnitSystems::MetricSIUnitSystem
        );
        assert_eq!(
            target.active_force_unit(),
            Some(ForceUnits::NewtonForceUnit)
        );
        // Dyne staged: not identical, system becomes Custom.
        let mut copy = SimDefaultUnits::read(Some(&state)).unwrap();
        copy.set_force_unit(ForceUnits::DyneForceUnit).unwrap();
        let mut target = state.clone();
        copy.commit(&mut target);
        assert_eq!(
            target.unit_system(),
            SimulationUnitSystems::CustomUnitSystem
        );
        assert_eq!(target.active_force_unit(), Some(ForceUnits::DyneForceUnit));
        // Nothing staged: unchanged.
        let copy = SimDefaultUnits::read(Some(&state)).unwrap();
        let mut target = state.clone();
        copy.commit(&mut target);
        assert_eq!(target, state);
    }

    /// Setting Metric SI or Imperial discards staged custom changes; an invalid unit
    /// system value fails with code 3; setting on a closed-document copy fails.
    #[test]
    fn unit_system_switch_discards_staged() {
        let state = SimUnitsState::new();
        let mut copy = SimDefaultUnits::read(Some(&state)).unwrap();
        copy.set_force_unit(ForceUnits::DyneForceUnit).unwrap();
        assert_eq!(copy.force_unit(), ForceUnits::DyneForceUnit);
        // Switching to Imperial discards the staged choice.
        copy.set_unit_system(1).unwrap();
        assert_eq!(
            copy.unit_system(),
            SimulationUnitSystems::ImperialUnitSystem
        );
        assert_eq!(copy.force_unit(), ForceUnits::DefaultForceUnit);
        assert_eq!(
            copy.doc_state().active_force_unit(),
            Some(ForceUnits::PoundForceUnit)
        );
        // Invalid value: code 3.
        assert_eq!(
            copy.set_unit_system(999).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // Closed-document copy: setting fails.
        let mut orphan = SimDefaultUnits::from_closed_document(&state);
        assert_eq!(
            orphan.set_unit_system(0).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    /// Custom applies immediately, activates the stored custom set and keeps the
    /// staged choice.
    #[test]
    fn custom_system_applies_immediately() {
        let state = SimUnitsState::new();
        let mut copy = SimDefaultUnits::read(Some(&state)).unwrap();
        copy.set_force_unit(ForceUnits::TonForceUnit).unwrap();
        copy.set_unit_system(2).unwrap();
        assert_eq!(copy.unit_system(), SimulationUnitSystems::CustomUnitSystem);
        assert_eq!(copy.force_unit(), ForceUnits::TonForceUnit, "staged kept");
        let doc = copy.doc_state();
        for q in UnitQuantity::ALL {
            assert_eq!(doc.unit(q), INITIAL_CUSTOM_UNITS[q.index()]);
        }
        assert_eq!(doc.unit(UnitQuantity::Temperature), "degC");
        assert_eq!(doc.unit(UnitQuantity::FlowRate), "m^3/h");
        assert_eq!(doc.active_force_unit(), Some(ForceUnits::NewtonForceUnit));
        assert_eq!(doc.default_length_unit(), "mm");
    }

    /// The fixed sets of Metric SI and Imperial, and the initial custom set.
    #[test]
    fn system_unit_sets() {
        let mut state = SimUnitsState::new();
        assert_eq!(state.unit(UnitQuantity::Pressure), "MPa");
        assert_eq!(state.unit(UnitQuantity::Temperature), "K");
        assert_eq!(state.unit(UnitQuantity::Resistance), "ohm");
        state.set_unit_system(1).unwrap();
        assert_eq!(state.unit(UnitQuantity::Length), "in");
        assert_eq!(state.unit(UnitQuantity::Viscosity), "lbforce*s/ft^2");
        assert_eq!(state.unit(UnitQuantity::FlowRate), "CFM");
        assert_eq!(state.default_length_unit(), "in");
        // The cw-units table agrees on the 13 shared quantities.
        for (i, (_, metric, imperial)) in
            cw_units::system::SIMULATION_SYSTEM_UNITS.iter().enumerate()
        {
            assert_eq!(METRIC_SI_UNITS[i], *metric, "{i}");
            assert_eq!(IMPERIAL_UNITS[i], *imperial, "{i}");
        }
        // The custom context reads the custom length and mass units.
        state.set_unit_system(2).unwrap();
        let ctx = state.unit_context();
        assert_eq!(ctx.length, parse_unit("mm").unwrap());
        assert_eq!(ctx.mass, parse_unit("kg").unwrap());
    }

    /// Committing one changed unit switches to Custom first, then changes only
    /// that unit; committed custom values come back after switching away.
    #[test]
    fn commit_switches_to_custom_and_keeps_custom_values() {
        let mut doc = SimUnitsState::new();
        doc.set_unit_system(1).unwrap();
        let mut copy = SimDefaultUnits::read(Some(&doc)).unwrap();
        copy.set_force_unit(ForceUnits::DyneForceUnit).unwrap();
        copy.commit(&mut doc);
        assert_eq!(doc.unit_system(), SimulationUnitSystems::CustomUnitSystem);
        // Only the force unit changed: the other units are the custom set's, not
        // the Imperial ones the document had before.
        assert_eq!(doc.unit(UnitQuantity::Force), "dyne");
        assert_eq!(doc.unit(UnitQuantity::Length), "mm");
        assert_eq!(doc.unit(UnitQuantity::Temperature), "degC");
        doc.set_unit_system(0).unwrap();
        assert_eq!(doc.unit(UnitQuantity::Force), "N");
        doc.set_unit_system(2).unwrap();
        assert_eq!(doc.active_force_unit(), Some(ForceUnits::DyneForceUnit));
        // Under Custom, staging the custom force unit again changes nothing.
        let mut same = SimDefaultUnits::read(Some(&doc)).unwrap();
        same.set_force_unit(ForceUnits::DyneForceUnit).unwrap();
        let before = doc.clone();
        same.commit(&mut doc);
        assert_eq!(doc, before);
    }

    /// `evaluateExpression`: a bare number is read in the units parameter (default the
    /// document's default length unit); `"1"` with `"mm"` gives 0.1 cm and
    /// `"1cm + 1in"` gives 3.54 cm. Failures carry code 6.
    #[test]
    fn evaluate_expression_bare_numbers_and_units() {
        let state = SimUnitsState::new();
        let mgr = SimUnitsManager::new(&state);
        assert_eq!(mgr.evaluate_expression("1", Some("mm")).unwrap(), 0.1);
        let v = mgr.evaluate_expression("1cm + 1in", Some("cm")).unwrap();
        assert!((v - 3.54).abs() < 1e-12, "1cm + 1in = 3.54 cm, got {v}");
        // The default unit parameter is the document's default length unit (mm):
        // a bare number is read in mm, giving 0.1 cm.
        assert_eq!(mgr.evaluate_expression("1", None).unwrap(), 0.1);
        // Unknown unit name: code 6.
        let err = mgr.evaluate_expression("1 foo", Some("cm")).unwrap_err();
        assert_eq!(err.code(), ErrorCode::Expression);
        // Dimensionally wrong unit: code 6.
        let err = mgr
            .evaluate_expression("1 N + 1 mm", Some("N"))
            .unwrap_err();
        assert_eq!(err.code(), ErrorCode::Expression);
        // Sum of incompatible units: code 6.
        let err = mgr
            .evaluate_expression("1 N + 1 kg", Some("N"))
            .unwrap_err();
        assert_eq!(err.code(), ErrorCode::Expression);
        // The API failure value the zero-value return uses.
        assert_eq!(cw_units::API_FAILURE_VALUE, -1.0);
    }

    /// `isValidExpression` is false for an empty or non-numeric expression and true
    /// for a well-formed one.
    #[test]
    fn is_valid_expression_rules() {
        let state = SimUnitsState::new();
        let mgr = SimUnitsManager::new(&state);
        assert!(!mgr.is_valid_expression("", None));
        assert!(!mgr.is_valid_expression("abc", None));
        assert!(!mgr.is_valid_expression("1 N + 1 mm", Some("N")));
        assert!(mgr.is_valid_expression("1 mm", None));
        assert!(mgr.is_valid_expression("2 + 3", Some("cm")));
    }

    /// `standardizeExpression`: empty text fails with code 3; a well-formed expression
    /// standardizes; other failures carry code 6.
    #[test]
    fn standardize_expression_codes() {
        let state = SimUnitsState::new();
        let mgr = SimUnitsManager::new(&state);
        let err = mgr.standardize_expression("", None).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        let ok = mgr.standardize_expression("10 mm", Some("cm")).unwrap();
        assert!(!ok.is_empty());
        let err = mgr.standardize_expression("1 foo", Some("cm")).unwrap_err();
        assert_eq!(err.code(), ErrorCode::Expression);
    }

    /// `convert` maps a dimension mismatch to code 6 and a bad unit string to code 6.
    #[test]
    fn convert_error_codes() {
        let state = SimUnitsState::new();
        let mgr = SimUnitsManager::new(&state);
        assert_eq!(
            mgr.convert(2.0, "in", "internalUnits").unwrap(),
            5.08,
            "2 in = 5.08 cm"
        );
        assert_eq!(
            mgr.convert(18.0, "in", "ft").unwrap(),
            1.5,
            "18 in = 1.5 ft"
        );
        assert_eq!(
            mgr.convert(1.0, "mm", "deg").unwrap_err().code(),
            ErrorCode::Expression
        );
    }
}
