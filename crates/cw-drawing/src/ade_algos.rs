//! The dimension engine's steps: their names, phases and default settings, the settings a
//! recipe or the whole engine overrides them with, and the run of every step of a recipe.

use std::collections::HashMap;

use crate::ade_aligned::{AlignedSettings, run_aligned_step};
use crate::ade_aligned_priority::{run_aligned_dir_and_length, run_aligned_end_points_in_line};
use crate::ade_angular::{AngularSettings, run_angular_step};
use crate::ade_chamfer::{CHAMFER_PRIORITY, run_chamfer_step};
use crate::ade_circular::{CircularSettings, run_circular_step};
use crate::ade_constraint::DimensionRecipe;
use crate::ade_engine::EngineViewData;
use crate::ade_hole_note::{HOLE_NOTE_PRIORITY, run_hole_note_step};
use crate::ade_interloop::{INTER_LOOP_PRIORITY, run_inter_loop_step};
use crate::ade_interview::run_inter_view_fungibility;
use crate::ade_linear::{
    HORIZONTAL_BASELINE, HORIZONTAL_CHAIN, VERTICAL_BASELINE, VERTICAL_CHAIN, run_axis_step,
    run_edge_step, run_tangency_step,
};
use crate::ade_modifiers::{
    CHAMFER_DIM_PRIORITY, DIFFERENT_XY_PRIORITY, UNIQUE_SECTION_PRIORITY,
    run_chamfer_dim_priority, run_different_xy, run_move_chamfers_to_yellow,
    run_priority_by_strategy, run_projected_3d_length_check, run_relatively_small,
    run_same_circular_fungibility, run_similar_holes, run_small_dimension_priority,
    run_symmetry_fungibility, run_tangency_point_priority, run_unique_section_priority,
};
use crate::ade_ordinate::{
    ORDINATE_PRIORITY, SYMMETRIC_ORDINATE_PRIORITY, run_ordinate_step,
    run_symmetric_with_ordinate_step,
};
use crate::ade_overall::{OverallSettings, run_overall_step};
use crate::ade_redundant::{REDUNDANT_PRIORITY, run_redundant_dimension_removal};
use crate::ade_region::dimension_region_based_filter;
use crate::ade_symmetric::{
    SYMMETRIC_BASELINE_PRIORITY, SYMMETRIC_PRIORITY, SymmetricSettings, SymmetricStrategy,
    run_symmetric_step, run_symmetric_with_baseline_step,
};
use crate::ade_three_edges::{THREE_EDGES_PRIORITY, run_three_edges};
use crate::ade_zone_moves::{
    run_angle_merging, run_no_common_edge, run_small_arcs, run_user_deleted,
};

/// A step of the engine, in the order the engine keeps them (by phase, then by the order
/// they were registered).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[allow(missing_docs)]
pub enum Algo {
    DimensionPointGenerator,
    DimPointModifier,
    CellMapBasedLoopGenerator,
    UniqueSectionGenerator,
    CenterMarkDataPopulator,
    ExistingDimGenerator,
    SymmetricRecipeSetting,
    CircularCenterMarkPatternDimGen,
    HorizontalChainDimGen,
    HorizontalBaseLineDimGen,
    VerticalChainDimGen,
    VerticalBaseLineDimGen,
    CircularDimGen,
    TangencyPointDimGen,
    EdgeDimGen,
    InterLoopDimGenerator,
    SymmetricDimsGenerator,
    OverallDimsGenerator,
    ChamferDimGen,
    HoleAndThreadNoteGenerator,
    SymmetricWithBaselineDimsGenerator,
    AngularDimGen,
    AlignedDimGen,
    OrdinateDimGen,
    SymmetricWithOrdinateDimGen,
    CenterMarkDimGen,
    ProjecteAnd3dLengthCheck,
    TangencyPointPriority,
    SameCircularDimFungibility,
    DimensionPriorityModifierByStrategy,
    SmallDimPriorityModifier,
    SymmetryDimFungibility,
    DiffenentXYPriorityReducing,
    UniqueSectionPriorityReducing,
    ChamferDimPriority,
    MoveChamferDimsToYellowZone,
    SimilarHoleIdentifier,
    RelativelySmallDimWithDifferentXorY,
    InterViewDimensionFungible,
    AlignedDimDirAndLengthSamePriority,
    AlignedDimSameLengthAndEndPointsWithSameXorYPriority,
    ThreeEdgesIntersectionDimPriority,
    MoveDimsWithNoCommonEdgeAndDifferentZToYellowZone,
    MoveRadialDimsWithSmallArcLengthAndAngleToYellowZone,
    AngularDimensionsWithSameMeasuringAngleMerging,
    MoveUserDeletedConstraintsToRedZone,
    CircularCenterMarkPatternPriorityModifier,
    DimensionRegionBasedFilter,
    RedundantDimensionRemoval,
}

impl Algo {
    /// Every step, in the engine's order.
    pub const ALL: [Algo; 49] = [
        Algo::DimensionPointGenerator,
        Algo::DimPointModifier,
        Algo::CellMapBasedLoopGenerator,
        Algo::UniqueSectionGenerator,
        Algo::CenterMarkDataPopulator,
        Algo::ExistingDimGenerator,
        Algo::SymmetricRecipeSetting,
        Algo::CircularCenterMarkPatternDimGen,
        Algo::HorizontalChainDimGen,
        Algo::HorizontalBaseLineDimGen,
        Algo::VerticalChainDimGen,
        Algo::VerticalBaseLineDimGen,
        Algo::CircularDimGen,
        Algo::TangencyPointDimGen,
        Algo::EdgeDimGen,
        Algo::InterLoopDimGenerator,
        Algo::SymmetricDimsGenerator,
        Algo::OverallDimsGenerator,
        Algo::ChamferDimGen,
        Algo::HoleAndThreadNoteGenerator,
        Algo::SymmetricWithBaselineDimsGenerator,
        Algo::AngularDimGen,
        Algo::AlignedDimGen,
        Algo::OrdinateDimGen,
        Algo::SymmetricWithOrdinateDimGen,
        Algo::CenterMarkDimGen,
        Algo::ProjecteAnd3dLengthCheck,
        Algo::TangencyPointPriority,
        Algo::SameCircularDimFungibility,
        Algo::DimensionPriorityModifierByStrategy,
        Algo::SmallDimPriorityModifier,
        Algo::SymmetryDimFungibility,
        Algo::DiffenentXYPriorityReducing,
        Algo::UniqueSectionPriorityReducing,
        Algo::ChamferDimPriority,
        Algo::MoveChamferDimsToYellowZone,
        Algo::SimilarHoleIdentifier,
        Algo::RelativelySmallDimWithDifferentXorY,
        Algo::InterViewDimensionFungible,
        Algo::AlignedDimDirAndLengthSamePriority,
        Algo::AlignedDimSameLengthAndEndPointsWithSameXorYPriority,
        Algo::ThreeEdgesIntersectionDimPriority,
        Algo::MoveDimsWithNoCommonEdgeAndDifferentZToYellowZone,
        Algo::MoveRadialDimsWithSmallArcLengthAndAngleToYellowZone,
        Algo::AngularDimensionsWithSameMeasuringAngleMerging,
        Algo::MoveUserDeletedConstraintsToRedZone,
        Algo::CircularCenterMarkPatternPriorityModifier,
        Algo::DimensionRegionBasedFilter,
        Algo::RedundantDimensionRemoval,
    ];

    /// The step's name, as settings and the disabled-steps list name it.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Algo::DimensionPointGenerator => "DimensionPointGeneratorAlgorithm",
            Algo::DimPointModifier => "DimPointModifierAlgorithm",
            Algo::CellMapBasedLoopGenerator => "CellMapBasedLoopGeneratorAlgorithm",
            Algo::UniqueSectionGenerator => "UniqueSectionGeneratorAlgorithm",
            Algo::CenterMarkDataPopulator => "CenterMarkDataPopulatorAlgorithm",
            Algo::ExistingDimGenerator => "ExistingDimGeneratorAlgorithm",
            Algo::SymmetricRecipeSetting => "SymmetricRecipeSettingAlgo",
            Algo::CircularCenterMarkPatternDimGen => "CircularCenterMarkPatternDimGenAlgo",
            Algo::HorizontalChainDimGen => "HorizontalChainDimGenAlgorithm",
            Algo::HorizontalBaseLineDimGen => "HorizontalBaseLineDimGenAlgorithm",
            Algo::VerticalChainDimGen => "VerticalChainDimGenAlgorithm",
            Algo::VerticalBaseLineDimGen => "VerticalBaseLineDimGenAlgorithm",
            Algo::CircularDimGen => "CircularDimGenAlgorithm",
            Algo::TangencyPointDimGen => "TangencyPointDimGenAlgorithm",
            Algo::EdgeDimGen => "EdgeDimGenAlgo",
            Algo::InterLoopDimGenerator => "InterLoopDimGenerator",
            Algo::SymmetricDimsGenerator => "SymmetricDimsGenerator",
            Algo::OverallDimsGenerator => "OverallDimsGeneratorAlgo",
            Algo::ChamferDimGen => "ChamferDimGenAlgo",
            Algo::HoleAndThreadNoteGenerator => "HoleAndThreadNoteGeneratorAlgo",
            Algo::SymmetricWithBaselineDimsGenerator => "SymmetricWithBaselineDimsGenerator",
            Algo::AngularDimGen => "AngularDimGenAlgo",
            Algo::AlignedDimGen => "AlignedDimGenAlgo",
            Algo::OrdinateDimGen => "OrdinateDimGenAlgorithm",
            Algo::SymmetricWithOrdinateDimGen => "SymmetricWithOrdinateDimGenAlgorithm",
            Algo::CenterMarkDimGen => "CenterMarkDimGenAlgo",
            Algo::ProjecteAnd3dLengthCheck => "ProjecteAnd3dLengthCheckAlgorithm",
            Algo::TangencyPointPriority => "TangencyPointPriorityAlgo",
            Algo::SameCircularDimFungibility => "SameCircularDimFungibilityAlgo",
            Algo::DimensionPriorityModifierByStrategy => "DimensionPriorityModifierByStrategyAlgo",
            Algo::SmallDimPriorityModifier => "SmallDimPriorityModifierAlgo",
            Algo::SymmetryDimFungibility => "SymmetryDimFungibilityAlgo",
            Algo::DiffenentXYPriorityReducing => "DiffenentXYPriorityReducingAlgo",
            Algo::UniqueSectionPriorityReducing => "UniqueSectionPriorityReducingAlgo",
            Algo::ChamferDimPriority => "ChamferDimPriorityAlgo",
            Algo::MoveChamferDimsToYellowZone => "MoveChamferDimsToYellowZoneAlgo",
            Algo::SimilarHoleIdentifier => "SimilarHoleIdentifierAlgo",
            Algo::RelativelySmallDimWithDifferentXorY => {
                "RelativelySmallDimWithDifferentXorYAlgo"
            }
            Algo::InterViewDimensionFungible => "InterViewDimensionFungibleAlgorithm",
            Algo::AlignedDimDirAndLengthSamePriority => "AlignedDimDirAndLengthSamePriorityAlgo",
            Algo::AlignedDimSameLengthAndEndPointsWithSameXorYPriority => {
                "AlignedDimSameLengthAndEndPointsWithSameXorYPriorityAlgo"
            }
            Algo::ThreeEdgesIntersectionDimPriority => "ThreeEdgesIntersectionDimPriorityAlgo",
            Algo::MoveDimsWithNoCommonEdgeAndDifferentZToYellowZone => {
                "MoveDimsWithNoCommonEdgeAndDifferentZToYellowZone"
            }
            Algo::MoveRadialDimsWithSmallArcLengthAndAngleToYellowZone => {
                "MoveRadialDimsWithSmallArcLengthAndAngleToYellowZoneAlgo"
            }
            Algo::AngularDimensionsWithSameMeasuringAngleMerging => {
                "AngularDimensionsWithSameMeasuringAngleMergingAlgo"
            }
            Algo::MoveUserDeletedConstraintsToRedZone => "MoveUserDeletedConstraintsToRedZoneAlgo",
            Algo::CircularCenterMarkPatternPriorityModifier => {
                "CircularCenterMarkPatternPriorityModifierAlgo"
            }
            Algo::DimensionRegionBasedFilter => "DimensionRegionBasedFilterAlgorithm",
            Algo::RedundantDimensionRemoval => "RedundantDimensionRemovalAlgorithm",
        }
    }

    /// The step of a name.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Algo> {
        Algo::ALL.into_iter().find(|a| a.name() == name)
    }

    /// The phase the step runs in: below 0xd before any recipe, the others once per recipe.
    #[must_use]
    pub fn phase(self) -> u32 {
        match self {
            Algo::DimensionPointGenerator => 2,
            Algo::DimPointModifier => 3,
            Algo::CellMapBasedLoopGenerator => 5,
            Algo::UniqueSectionGenerator => 7,
            Algo::CenterMarkDataPopulator | Algo::ExistingDimGenerator => 8,
            Algo::SymmetricRecipeSetting => 9,
            Algo::CircularCenterMarkPatternDimGen => 0xe,
            Algo::HorizontalChainDimGen
            | Algo::HorizontalBaseLineDimGen
            | Algo::VerticalChainDimGen
            | Algo::VerticalBaseLineDimGen
            | Algo::CircularDimGen
            | Algo::TangencyPointDimGen
            | Algo::EdgeDimGen
            | Algo::InterLoopDimGenerator
            | Algo::SymmetricDimsGenerator
            | Algo::OverallDimsGenerator
            | Algo::ChamferDimGen
            | Algo::HoleAndThreadNoteGenerator
            | Algo::SymmetricWithBaselineDimsGenerator
            | Algo::AngularDimGen
            | Algo::AlignedDimGen
            | Algo::OrdinateDimGen
            | Algo::SymmetricWithOrdinateDimGen
            | Algo::CenterMarkDimGen => 0xf,
            Algo::DimensionRegionBasedFilter => 0x11,
            Algo::RedundantDimensionRemoval => 0x12,
            _ => 0x10,
        }
    }

    /// Whether the step proposes dimensions (it leaves a footprint bit of its own).
    #[must_use]
    pub fn is_generator(self) -> bool {
        self.phase() == 0xf
    }

    /// The settings the step runs with when nothing overrides them.
    #[must_use]
    pub fn default_settings(self) -> AlgoSettings {
        let priority = match self {
            Algo::HorizontalChainDimGen
            | Algo::HorizontalBaseLineDimGen
            | Algo::VerticalChainDimGen
            | Algo::VerticalBaseLineDimGen => 100,
            Algo::CircularDimGen => 2000,
            Algo::TangencyPointDimGen => 1100,
            Algo::EdgeDimGen => 1200,
            Algo::InterLoopDimGenerator => INTER_LOOP_PRIORITY,
            Algo::SymmetricDimsGenerator => SYMMETRIC_PRIORITY,
            Algo::OverallDimsGenerator => 4000,
            Algo::ChamferDimGen => CHAMFER_PRIORITY,
            Algo::HoleAndThreadNoteGenerator => HOLE_NOTE_PRIORITY,
            Algo::SymmetricWithBaselineDimsGenerator => SYMMETRIC_BASELINE_PRIORITY,
            Algo::AngularDimGen => crate::ade_angular::ANGULAR_PRIORITY,
            Algo::AlignedDimGen => crate::ade_aligned::ALIGNED_PRIORITY,
            Algo::OrdinateDimGen => ORDINATE_PRIORITY,
            Algo::SymmetricWithOrdinateDimGen => SYMMETRIC_ORDINATE_PRIORITY,
            Algo::DiffenentXYPriorityReducing => DIFFERENT_XY_PRIORITY,
            Algo::UniqueSectionPriorityReducing => UNIQUE_SECTION_PRIORITY,
            Algo::ChamferDimPriority => CHAMFER_DIM_PRIORITY,
            Algo::ThreeEdgesIntersectionDimPriority => THREE_EDGES_PRIORITY,
            Algo::RedundantDimensionRemoval => REDUNDANT_PRIORITY,
            _ => 1,
        };
        let extra = match self {
            Algo::CircularDimGen => 3000,
            Algo::OverallDimsGenerator => 1,
            _ => 0,
        };
        AlgoSettings {
            enabled: true,
            priority,
            point_tolerance: 1e-6,
            vector_tolerance: 1e-4,
            extra,
        }
    }

    /// The settings a recipe turns the step on with.
    #[must_use]
    pub fn turn_on(self) -> AlgoSettings {
        AlgoSettings {
            enabled: true,
            priority: 1,
            point_tolerance: 1e-6,
            vector_tolerance: 1e-4,
            extra: i64::from(self == Algo::CircularDimGen),
        }
    }

    /// The settings a recipe turns the step off with.
    #[must_use]
    pub fn turn_off(self) -> AlgoSettings {
        AlgoSettings {
            enabled: false,
            ..self.turn_on()
        }
    }
}

/// The settings one step runs with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AlgoSettings {
    /// Whether the step runs.
    pub enabled: bool,
    /// The priority the step gives or takes.
    pub priority: i64,
    /// The tolerance points are equal within.
    pub point_tolerance: f64,
    /// The tolerance directions are equal within.
    pub vector_tolerance: f64,
    /// The step's own extra value: the priority of a full circle for the circular step, the
    /// whole-view priority of the overall step, the move-to-yellow switch of the tangency
    /// priority step, the strategy of the symmetric step.
    pub extra: i64,
}

/// Settings that replace the defaults of some steps.
pub type AlgoOverrides = HashMap<Algo, AlgoSettings>;

/// The settings a step runs with in a recipe: the recipe's own, else the engine's, else the
/// step's defaults.
#[must_use]
pub fn settings_for(algo: Algo, recipe: &AlgoOverrides, engine: &AlgoOverrides) -> AlgoSettings {
    recipe
        .get(&algo)
        .or_else(|| engine.get(&algo))
        .copied()
        .unwrap_or_else(|| algo.default_settings())
}

/// Run one per-recipe step with its settings.
pub fn run_recipe_step(
    algo: Algo,
    s: AlgoSettings,
    views: &[EngineViewData],
    recipe: &mut DimensionRecipe,
) {
    let p = s.priority;
    match algo {
        Algo::HorizontalChainDimGen => run_axis_step(views, recipe, HORIZONTAL_CHAIN, p),
        Algo::HorizontalBaseLineDimGen => run_axis_step(views, recipe, HORIZONTAL_BASELINE, p),
        Algo::VerticalChainDimGen => run_axis_step(views, recipe, VERTICAL_CHAIN, p),
        Algo::VerticalBaseLineDimGen => run_axis_step(views, recipe, VERTICAL_BASELINE, p),
        Algo::CircularDimGen => run_circular_step(
            views,
            recipe,
            CircularSettings {
                arc_priority: p,
                circle_priority: s.extra,
            },
        ),
        Algo::TangencyPointDimGen => run_tangency_step(views, recipe, p),
        Algo::EdgeDimGen => run_edge_step(views, recipe, p),
        Algo::InterLoopDimGenerator => run_inter_loop_step(views, recipe, p),
        Algo::SymmetricDimsGenerator => run_symmetric_step(
            views,
            recipe,
            SymmetricSettings {
                enabled: s.enabled,
                priority: p,
                strategy: match s.extra {
                    0 => SymmetricStrategy::EndToEnd,
                    1 => SymmetricStrategy::EndToCenter,
                    2 => SymmetricStrategy::CenterToEnd,
                    _ => SymmetricStrategy::CenterToEndWithSymmetryConstraint,
                },
            },
        ),
        Algo::OverallDimsGenerator => run_overall_step(
            views,
            recipe,
            OverallSettings {
                enabled: s.enabled,
                priority: p,
                extent_priority: s.extra,
                tolerance: s.point_tolerance,
            },
        ),
        Algo::ChamferDimGen => run_chamfer_step(views, recipe, p),
        Algo::HoleAndThreadNoteGenerator => run_hole_note_step(views, recipe, p),
        Algo::SymmetricWithBaselineDimsGenerator => {
            run_symmetric_with_baseline_step(views, recipe, p);
        }
        Algo::AngularDimGen => run_angular_step(
            views,
            recipe,
            AngularSettings {
                priority: p,
                tolerance: cw_math::Tolerance {
                    equal_point: s.point_tolerance,
                    equal_vector: s.vector_tolerance,
                },
            },
        ),
        Algo::AlignedDimGen => run_aligned_step(
            views,
            recipe,
            AlignedSettings {
                priority: p,
                ..AlignedSettings::default()
            },
        ),
        Algo::OrdinateDimGen => run_ordinate_step(views, recipe, p),
        Algo::SymmetricWithOrdinateDimGen => run_symmetric_with_ordinate_step(views, recipe, p),
        Algo::ProjecteAnd3dLengthCheck => run_projected_3d_length_check(views, recipe),
        Algo::TangencyPointPriority => run_tangency_point_priority(views, recipe, s.extra != 0),
        Algo::SameCircularDimFungibility => {
            run_same_circular_fungibility(views, recipe, s.point_tolerance);
        }
        Algo::DimensionPriorityModifierByStrategy => run_priority_by_strategy(recipe),
        Algo::SmallDimPriorityModifier => run_small_dimension_priority(views, recipe),
        Algo::SymmetryDimFungibility => run_symmetry_fungibility(views, recipe),
        Algo::DiffenentXYPriorityReducing => run_different_xy(views, recipe, p),
        Algo::UniqueSectionPriorityReducing => run_unique_section_priority(views, recipe, p),
        Algo::ChamferDimPriority => run_chamfer_dim_priority(views, recipe, p),
        Algo::MoveChamferDimsToYellowZone => run_move_chamfers_to_yellow(recipe),
        Algo::SimilarHoleIdentifier => run_similar_holes(views, recipe),
        Algo::RelativelySmallDimWithDifferentXorY => run_relatively_small(views, recipe),
        Algo::InterViewDimensionFungible => run_inter_view_fungibility(views, recipe),
        Algo::AlignedDimDirAndLengthSamePriority => run_aligned_dir_and_length(views, recipe),
        Algo::AlignedDimSameLengthAndEndPointsWithSameXorYPriority => {
            run_aligned_end_points_in_line(views, recipe);
        }
        Algo::ThreeEdgesIntersectionDimPriority => run_three_edges(views, recipe, p),
        Algo::MoveDimsWithNoCommonEdgeAndDifferentZToYellowZone => {
            run_no_common_edge(views, recipe);
        }
        Algo::MoveRadialDimsWithSmallArcLengthAndAngleToYellowZone => {
            run_small_arcs(views, recipe);
        }
        Algo::AngularDimensionsWithSameMeasuringAngleMerging => {
            run_angle_merging(views, recipe, s.vector_tolerance);
        }
        Algo::MoveUserDeletedConstraintsToRedZone => run_user_deleted(views, recipe),
        Algo::DimensionRegionBasedFilter => dimension_region_based_filter(views, recipe),
        Algo::RedundantDimensionRemoval => run_redundant_dimension_removal(views, recipe),
        // The steps run before the recipes, and the centre-mark steps, are run by the engine
        // itself.
        _ => {}
    }
}
