//! Operation strategies: names, the retired enum mapping, classification flags and the setup
//! kinds each strategy may be created in.
//!
//! The strategy names are the kernel identifiers used by `Operations.createInput` and
//! `OperationBase.strategy`. Classification flags not pinned by the specification follow the
//! strategy family (UNCERTAIN.md item 8 lists the authoritative check: the original's
//! `compatibleStrategies` and the flags of each `OperationStrategy`).

use crate::enums::{OperationStrategyTypes, OperationTypes};
use crate::error::{CamError, CamResult};

/// Strategy family, which decides the flags, the parameter schema and the generator.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Family {
    /// 2D milling clearing (adaptive2d, pocket2d).
    Clearing2D,
    /// 2D milling profile (contour2d, chamfer2d, trace, engrave, slot).
    Profile2D,
    /// Facing.
    Facing,
    /// Hole making (drill, bore, circular, thread).
    Hole,
    /// 3D roughing (adaptive, pocket_new).
    Roughing3D,
    /// 3D finishing.
    Finishing3D,
    /// Multi-axis milling.
    MultiAxis,
    /// Turning.
    Turning,
    /// Jet cutting.
    Jet,
    /// Probing and inspection.
    Probing,
    /// Additive.
    Additive,
    /// Container pseudo-strategies (`setup`, `folder`, `pattern`).
    Container,
}

/// One strategy of the catalogue.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Strategy {
    /// Kernel name.
    pub name: &'static str,
    /// Retired enum member, when there is one.
    pub retired: Option<OperationStrategyTypes>,
    /// Family.
    pub family: Family,
}

macro_rules! strategies {
    ($( $name:literal => $retired:expr, $family:ident ;)+) => {
        /// Every strategy known to this build, in catalogue order.
        pub const CATALOGUE: &[Strategy] = &[
            $(Strategy { name: $name, retired: $retired, family: Family::$family }),+
        ];
    };
}

use OperationStrategyTypes as T;

strategies! {
    "adaptive2d" => Some(T::AdaptiveClearing2D), Clearing2D;
    "pocket2d" => Some(T::Pocket2D), Clearing2D;
    "face" => Some(T::Face), Facing;
    "contour2d" => Some(T::Contour2D), Profile2D;
    "slot" => Some(T::Slot), Profile2D;
    "trace" => Some(T::Trace), Profile2D;
    "thread" => Some(T::Thread), Hole;
    "bore" => Some(T::Bore), Hole;
    "circular" => Some(T::Circular), Hole;
    "engrave" => Some(T::Engrave), Profile2D;
    "adaptive" => Some(T::AdaptiveClearing), Roughing3D;
    "pocket_new" => Some(T::PocketClearing), Roughing3D;
    "parallel_new" => Some(T::Parallel), Finishing3D;
    "contour_new" => Some(T::Contour), Finishing3D;
    "ramp" => Some(T::Ramp), Finishing3D;
    "horizontal_new" => Some(T::Horizontal), Finishing3D;
    "pencil_new" => Some(T::Pencil), Finishing3D;
    "scallop_new" => Some(T::Scallop), Finishing3D;
    "spiral_new" => Some(T::Spiral), Finishing3D;
    "radial_new" => Some(T::Radial), Finishing3D;
    "morphed_spiral" => Some(T::MorphedSpiral), Finishing3D;
    "project" => Some(T::Projection), Finishing3D;
    "drill" => Some(T::Drilling), Hole;
    "jet2d" => Some(T::Jet2D), Jet;
    "turning_chamfer" => Some(T::TurningChamfer), Turning;
    "turning_face" => Some(T::TurningFace), Turning;
    "turning_single_groove" => Some(T::TurningGroove), Turning;
    "turning_part" => Some(T::TurningPart), Turning;
    "turning_profile" => Some(T::TurningProfile), Turning;
    "turning_profile_roughing" => Some(T::TurningProfile), Turning;
    "turning_profile_finishing" => Some(T::TurningProfile), Turning;
    "turning_profile_groove" => Some(T::TurningProfileGroove), Turning;
    "turning_groove_roughing" => Some(T::TurningProfileGroove), Turning;
    "turning_groove_finishing" => Some(T::TurningProfileGroove), Turning;
    "turning_stock_transfer" => Some(T::TurningStockTransfer), Turning;
    "turning_thread" => Some(T::TurningThread), Turning;
    "steep_and_shallow" => Some(T::SteepAndShallow), Finishing3D;
    "flow" => Some(T::Flow), MultiAxis;
    "rotary_finishing" => Some(T::RotaryFinishing), MultiAxis;
    "chamfer2d" => Some(T::Chamfer2D), Profile2D;
    "morph" => Some(T::Morph), Finishing3D;
    "multiAxisContour" => Some(T::MultiAxisContour), MultiAxis;
    "multiAxisMorph" => Some(T::MultiAxisMorph), MultiAxis;
    "rest_finishing" => Some(T::RestFinishing), Finishing3D;
    "swarf5d" => Some(T::Swarf), MultiAxis;
    "probe" => Some(T::ProbeWCS), Probing;
    "probe_geometry" => Some(T::ProbeGeometry), Probing;
    "part_alignment" => Some(T::PartAlignment), Probing;
    "turning_adaptive_roughing" => None, Turning;
    "turning_trace" => None, Turning;
    "additive_arrange_strategy" => None, Additive;
    "additive_subnest_strategy" => None, Additive;
    "additive_support" => None, Additive;
    "additive_optimize_orientation" => None, Additive;
    "additive_interference_analysis" => None, Additive;
    "additive_buildstrategy" => None, Additive;
    "setup" => None, Container;
    "folder" => None, Container;
    "pattern" => None, Container;
}

/// Strategies a hole template may contain (2D adaptive, 2D chamfer, 2D contour, 2D pocket,
/// bore, circular, drill, thread).
pub const HOLE_TEMPLATE_STRATEGIES: &[&str] = &[
    "adaptive2d",
    "chamfer2d",
    "contour2d",
    "pocket2d",
    "bore",
    "circular",
    "drill",
    "thread",
];

impl Strategy {
    /// Looks a strategy up by name (`OperationStrategy.createFromString`).
    ///
    /// # Errors
    /// Code 3 for an empty or unknown name.
    pub fn from_name(name: &str) -> CamResult<Strategy> {
        if name.is_empty() {
            return Err(CamError::bad_call("a strategy name is required"));
        }
        CATALOGUE
            .iter()
            .copied()
            .find(|s| s.name == name)
            .ok_or_else(|| CamError::bad_call(format!("'{name}' is not a known strategy")))
    }

    /// The retired enum value (`Operation.strategyType`).
    ///
    /// # Errors
    /// Code 3 for a strategy with no member of the retired enum.
    pub fn strategy_type(&self) -> CamResult<OperationStrategyTypes> {
        self.retired.ok_or_else(|| {
            CamError::bad_call(format!(
                "strategy '{}' has no retired enum value; use the strategy name",
                self.name
            ))
        })
    }

    /// True for the container pseudo-strategies.
    #[must_use]
    pub fn is_container(&self) -> bool {
        self.family == Family::Container
    }

    /// Milling strategy.
    #[must_use]
    pub fn is_milling(&self) -> bool {
        matches!(
            self.family,
            Family::Clearing2D
                | Family::Profile2D
                | Family::Facing
                | Family::Hole
                | Family::Roughing3D
                | Family::Finishing3D
                | Family::MultiAxis
        )
    }

    /// Turning strategy.
    #[must_use]
    pub fn is_turning(&self) -> bool {
        self.family == Family::Turning
    }

    /// Rotary strategy.
    #[must_use]
    pub fn is_rotary(&self) -> bool {
        matches!(self.name, "rotary_finishing")
    }

    /// Drilling strategy.
    #[must_use]
    pub fn is_drilling(&self) -> bool {
        self.name == "drill"
    }

    /// Cutting (jet) strategy.
    #[must_use]
    pub fn is_cutting(&self) -> bool {
        self.family == Family::Jet
    }

    /// 2D strategy.
    #[must_use]
    pub fn is_2d(&self) -> bool {
        matches!(
            self.family,
            Family::Clearing2D | Family::Profile2D | Family::Facing | Family::Hole | Family::Jet
        )
    }

    /// 3D strategy.
    #[must_use]
    pub fn is_3d(&self) -> bool {
        matches!(self.family, Family::Roughing3D | Family::Finishing3D)
    }

    /// Finishing strategy.
    #[must_use]
    pub fn is_finishing(&self) -> bool {
        matches!(self.family, Family::Finishing3D | Family::Profile2D)
            || self.name.ends_with("_finishing")
    }

    /// Additive strategy.
    #[must_use]
    pub fn is_additive(&self) -> bool {
        self.family == Family::Additive
    }

    /// Support strategy.
    #[must_use]
    pub fn is_support(&self) -> bool {
        self.name == "additive_support"
    }

    /// Whether objects of this strategy can be suppressed (additive arrange and containers
    /// that are additive cannot).
    #[must_use]
    pub fn is_suppressible(&self) -> bool {
        !matches!(
            self.name,
            "additive_arrange_strategy" | "additive_buildstrategy"
        )
    }

    /// Whether the strategy produces a toolpath.
    #[must_use]
    pub fn is_toolpath_strategy(&self) -> bool {
        !matches!(self.family, Family::Container)
            && !matches!(
                self.name,
                "additive_arrange_strategy"
                    | "additive_subnest_strategy"
                    | "additive_optimize_orientation"
                    | "additive_interference_analysis"
                    | "additive_buildstrategy"
            )
    }

    /// Whether a reference (rest-machining) tool is supported.
    #[must_use]
    pub fn supports_reference_tool(&self) -> bool {
        matches!(self.name, "adaptive" | "pocket_new" | "rest_finishing" | "adaptive2d")
    }

    /// Whether the strategy may be part of a hole template.
    #[must_use]
    pub fn is_hole_template_strategy(&self) -> bool {
        HOLE_TEMPLATE_STRATEGIES.contains(&self.name)
    }

    /// Whether the strategy may be created in a setup of `setup_type`.
    #[must_use]
    pub fn is_allowed_in(&self, setup_type: OperationTypes) -> bool {
        match setup_type {
            OperationTypes::MillingOperation => self.is_milling() || self.family == Family::Probing,
            OperationTypes::TurningOperation => {
                self.is_turning() || matches!(self.name, "drill" | "thread" | "bore")
            }
            OperationTypes::JetOperation => self.family == Family::Jet,
            OperationTypes::AdditiveOperation => self.is_additive(),
        }
    }
}

/// Strategies allowed in a setup of the given kind (`Operations.compatibleStrategies`).
#[must_use]
pub fn compatible_strategies(setup_type: OperationTypes) -> Vec<Strategy> {
    CATALOGUE
        .iter()
        .copied()
        .filter(|s| !s.is_container() && s.is_allowed_in(setup_type))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorCode;

    #[test]
    fn lookup_and_retired_enum() {
        let s = Strategy::from_name("adaptive2d").unwrap();
        assert_eq!(s.strategy_type().unwrap(), T::AdaptiveClearing2D);
        assert_eq!(Strategy::from_name("").unwrap_err().code, ErrorCode::BadApiCall);
        assert_eq!(Strategy::from_name("nope").unwrap_err().code, ErrorCode::BadApiCall);
        let t = Strategy::from_name("turning_adaptive_roughing").unwrap();
        assert_eq!(t.strategy_type().unwrap_err().code, ErrorCode::BadApiCall);
        assert_eq!(
            Strategy::from_name("turning_profile_finishing").unwrap().retired,
            Some(T::TurningProfile)
        );
    }

    #[test]
    fn every_retired_name_in_the_table_maps_once_or_to_a_family() {
        let names: Vec<&str> = CATALOGUE.iter().map(|s| s.name).collect();
        let mut sorted = names.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), names.len(), "duplicate strategy names");
    }

    #[test]
    fn compatibility_by_setup_type() {
        let milling = compatible_strategies(OperationTypes::MillingOperation);
        assert!(milling.iter().any(|s| s.name == "face"));
        assert!(!milling.iter().any(|s| s.name == "turning_face"));
        let jet = compatible_strategies(OperationTypes::JetOperation);
        assert_eq!(jet.len(), 1);
        let additive = compatible_strategies(OperationTypes::AdditiveOperation);
        assert!(additive.iter().all(Strategy::is_additive));
        assert!(!milling.iter().any(Strategy::is_container));
    }

    #[test]
    fn hole_template_set() {
        assert!(Strategy::from_name("drill").unwrap().is_hole_template_strategy());
        assert!(!Strategy::from_name("face").unwrap().is_hole_template_strategy());
        assert_eq!(HOLE_TEMPLATE_STRATEGIES.len(), 8);
    }
}
