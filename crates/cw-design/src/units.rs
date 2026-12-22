//! The design's units (`FusionUnitsManager`, design-structure.md §4.3) and the
//! default-units preferences for new designs (§4.6).
//!
//! All values crossing the API are in internal units (cm, rad, kg); the design's display
//! units only decide how a bare number in an expression is read. The unit system API value
//! maps to the persisted system id by exact string (`Custom` 0, `MmMKS` 1, `CmMKS` 2,
//! `MMKS` 3, `InchImperial` 4, `Imperial` 5). Selecting a predefined system sets both
//! display units; setting a display unit switches the system to Custom. Selecting Custom
//! before the design has a custom system first creates one in its own undo step, so that
//! selection can take two undo steps.

use cw_units::{DistanceUnits, MassUnits, UnitContext, UnitSystem};

use crate::error::{DesignError, DesignResult};

/// The units of one design. The fields are typed, so a design never holds a unit value
/// outside the known systems and display units: values from the API or a saved history are
/// checked when they are converted (an unknown value is refused there).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DesignUnits {
    /// The active system.
    system: UnitSystem,
    /// The distance display unit.
    distance: DistanceUnits,
    /// The mass display unit.
    mass: MassUnits,
    /// Whether the design's unit-system set already holds a custom system.
    custom_defined: bool,
}

impl DesignUnits {
    /// The units of a new design created under `preferences`.
    #[must_use]
    pub fn for_new_design(preferences: &DefaultUnitsPreferences) -> Self {
        Self {
            system: preferences.default_unit_system,
            distance: preferences.distance_display_units,
            mass: preferences.mass_display_units,
            custom_defined: preferences.default_unit_system == UnitSystem::Custom,
        }
    }

    /// The active unit system.
    #[must_use]
    pub const fn system(&self) -> UnitSystem {
        self.system
    }

    /// The distance display unit.
    #[must_use]
    pub const fn distance(&self) -> DistanceUnits {
        self.distance
    }

    /// The mass display unit.
    #[must_use]
    pub const fn mass(&self) -> MassUnits {
        self.mass
    }

    /// Whether a custom system exists in the design's unit-system set.
    #[must_use]
    pub const fn custom_defined(&self) -> bool {
        self.custom_defined
    }

    /// The unit context expressions of this design are read in. A custom system is
    /// defined by its distance and mass display units, the only units a design's custom
    /// system sets (§4.3); every other quantity keeps its base unit.
    #[must_use]
    pub fn context(&self) -> UnitContext {
        if self.system == UnitSystem::Custom {
            UnitContext::custom(self.distance.unit(), self.mass.unit())
        } else {
            UnitContext::for_system(self.system)
        }
    }

    /// Adds the custom system to the design's set (its own undo step).
    pub(crate) fn create_custom(&mut self) {
        self.custom_defined = true;
    }

    /// Makes `system` active; a predefined system sets both display units.
    pub(crate) fn activate(&mut self, system: UnitSystem) {
        self.system = system;
        if system == UnitSystem::Custom {
            self.custom_defined = true;
            return;
        }
        if let Some(d) = distance_of(system) {
            self.distance = d;
        }
        if let Some(m) = mass_of(system) {
            self.mass = m;
        }
    }

    /// Sets the distance display unit; the system becomes Custom.
    pub(crate) fn set_distance(&mut self, units: DistanceUnits) {
        self.distance = units;
        self.system = UnitSystem::Custom;
        self.custom_defined = true;
    }

    /// Sets the mass display unit; the system becomes Custom.
    pub(crate) fn set_mass(&mut self, units: MassUnits) {
        self.mass = units;
        self.system = UnitSystem::Custom;
        self.custom_defined = true;
    }
}

/// The distance unit of a predefined system.
fn distance_of(system: UnitSystem) -> Option<DistanceUnits> {
    match system {
        UnitSystem::Custom => None,
        UnitSystem::MillimeterGram => Some(DistanceUnits::Millimeter),
        UnitSystem::CentimeterGram => Some(DistanceUnits::Centimeter),
        UnitSystem::MeterKilogram => Some(DistanceUnits::Meter),
        UnitSystem::InchOunce => Some(DistanceUnits::Inch),
        UnitSystem::FootPound => Some(DistanceUnits::Foot),
    }
}

/// The mass unit of a predefined system.
fn mass_of(system: UnitSystem) -> Option<MassUnits> {
    match system {
        UnitSystem::Custom => None,
        UnitSystem::MillimeterGram | UnitSystem::CentimeterGram => Some(MassUnits::Gram),
        UnitSystem::MeterKilogram => Some(MassUnits::Kilogram),
        UnitSystem::InchOunce => Some(MassUnits::Ounce),
        UnitSystem::FootPound => Some(MassUnits::Pound),
    }
}

/// Validates a unit-system value for the setter: the units of a sheet-metal flat pattern
/// cannot be set on their own (they follow the design that owns the pattern), then a value
/// outside 0..=5 is refused. Both are code 3.
pub(crate) fn check_unit_system(value: i32, flat_pattern: bool) -> DesignResult<UnitSystem> {
    if flat_pattern {
        return Err(DesignError::bad_call(
            "a flat pattern takes its units from the design it belongs to",
        ));
    }
    UnitSystem::from_api(value)
        .ok_or_else(|| DesignError::bad_call(format!("unit system value {value} out of range")))
}

/// The persisted id of a system API value; an unknown id maps to nothing (the getter's
/// code-3 path).
#[must_use]
pub fn unit_system_from_id(id: &str) -> Option<UnitSystem> {
    UnitSystem::from_id(id)
}

/// `FusionDefaultUnitsPreferences`: the units of **new** designs (application preferences,
/// never saved in a design file). Setting either display unit switches the default system
/// to Custom.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DefaultUnitsPreferences {
    distance_display_units: DistanceUnits,
    mass_display_units: MassUnits,
    default_unit_system: UnitSystem,
}

impl Default for DefaultUnitsPreferences {
    /// The out-of-box preference: millimetre and gram.
    fn default() -> Self {
        Self::with_system(DEFAULT_NEW_DESIGN_SYSTEM)
    }
}

/// The unit system of a new design under the out-of-box preferences.
pub const DEFAULT_NEW_DESIGN_SYSTEM: UnitSystem = UnitSystem::MillimeterGram;

impl DefaultUnitsPreferences {
    /// Preferences selecting a predefined system (Custom keeps centimetre and gram).
    #[must_use]
    pub fn with_system(system: UnitSystem) -> Self {
        Self {
            distance_display_units: distance_of(system).unwrap_or(DistanceUnits::Centimeter),
            mass_display_units: mass_of(system).unwrap_or(MassUnits::Gram),
            default_unit_system: system,
        }
    }

    /// The distance display unit of new designs.
    #[must_use]
    pub const fn distance_display_units(&self) -> DistanceUnits {
        self.distance_display_units
    }

    /// The mass display unit of new designs.
    #[must_use]
    pub const fn mass_display_units(&self) -> MassUnits {
        self.mass_display_units
    }

    /// The unit system of new designs.
    #[must_use]
    pub const fn default_unit_system(&self) -> UnitSystem {
        self.default_unit_system
    }

    /// Sets the distance unit; the default system becomes Custom.
    pub fn set_distance_display_units(&mut self, units: DistanceUnits) {
        self.distance_display_units = units;
        self.default_unit_system = UnitSystem::Custom;
    }

    /// Sets the mass unit; the default system becomes Custom.
    pub fn set_mass_display_units(&mut self, units: MassUnits) {
        self.mass_display_units = units;
        self.default_unit_system = UnitSystem::Custom;
    }

    /// Selects a system; a predefined system sets both units.
    pub fn set_default_unit_system(&mut self, system: UnitSystem) {
        if system == UnitSystem::Custom {
            self.default_unit_system = UnitSystem::Custom;
        } else {
            *self = Self::with_system(system);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn predefined_systems_set_both_display_units() {
        let mut u = DesignUnits::for_new_design(&DefaultUnitsPreferences::default());
        assert_eq!(u.system(), UnitSystem::MillimeterGram);
        u.activate(UnitSystem::FootPound);
        assert_eq!(u.distance(), DistanceUnits::Foot);
        assert_eq!(u.mass(), MassUnits::Pound);
        u.activate(UnitSystem::MeterKilogram);
        assert_eq!(u.distance(), DistanceUnits::Meter);
        assert_eq!(u.mass(), MassUnits::Kilogram);
    }

    #[test]
    fn a_display_unit_switches_to_custom_and_keeps_the_other_unit() {
        let mut u = DesignUnits::for_new_design(&DefaultUnitsPreferences::with_system(
            UnitSystem::InchOunce,
        ));
        assert!(!u.custom_defined());
        u.set_mass(MassUnits::Kilogram);
        assert_eq!(u.system(), UnitSystem::Custom);
        assert_eq!(u.distance(), DistanceUnits::Inch);
        assert!(u.custom_defined());
        let ctx = u.context();
        assert_eq!(ctx.length, DistanceUnits::Inch.unit());
        assert_eq!(ctx.mass, MassUnits::Kilogram.unit());
    }

    #[test]
    fn setter_checks_flat_pattern_before_the_range() {
        assert_eq!(
            check_unit_system(9, true).unwrap_err().code(),
            crate::error::ErrorCode::BadApiCall
        );
        assert!(check_unit_system(6, false).is_err());
        assert!(check_unit_system(-1, false).is_err());
        assert_eq!(check_unit_system(4, false).unwrap(), UnitSystem::InchOunce);
    }

    #[test]
    fn system_ids_map_exactly() {
        for (id, v) in [
            ("Custom", 0),
            ("MmMKS", 1),
            ("CmMKS", 2),
            ("MMKS", 3),
            ("InchImperial", 4),
            ("Imperial", 5),
        ] {
            assert_eq!(unit_system_from_id(id).unwrap().api_value(), v);
        }
        assert!(unit_system_from_id("mmmks").is_none());
    }

    #[test]
    fn preferences_switch_to_custom_on_a_unit_edit() {
        let mut p = DefaultUnitsPreferences::default();
        p.set_distance_display_units(DistanceUnits::Inch);
        assert_eq!(p.default_unit_system(), UnitSystem::Custom);
        assert_eq!(p.mass_display_units(), MassUnits::Gram);
        p.set_default_unit_system(UnitSystem::CentimeterGram);
        assert_eq!(p.distance_display_units(), DistanceUnits::Centimeter);
    }
}
