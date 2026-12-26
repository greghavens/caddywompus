//! Operation strategies: public and internal names, the retired enum mapping, default-name
//! titles, classification flags and the setup kinds each strategy may be created in.
//!
//! The public name is what `Operations.createInput` takes and `OperationBase.strategy`
//! returns; the internal name is what templates and documents store.

use crate::enums::{OperationStrategyTypes, OperationTypes};
use crate::error::{CamError, CamResult};

/// Strategy family, which picks the simplified toolpath generator.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Family {
    /// 2D milling clearing.
    Clearing2D,
    /// 2D milling profiles.
    Profile2D,
    /// Facing.
    Facing,
    /// Hole making.
    Hole,
    /// 3D roughing.
    Roughing3D,
    /// 3D finishing.
    Finishing3D,
    /// Multi-axis and rotary milling.
    MultiAxis,
    /// Turning.
    Turning,
    /// Jet cutting.
    Jet,
    /// Probing and inspection.
    Probing,
    /// Additive and supports.
    Additive,
    /// Operations without a toolpath (manual NC, hole recognition, hole machining).
    Manual,
    /// Folders.
    Container,
}

/// Classification flags.
pub mod flags {
    /// Milling.
    pub const MILLING: u16 = 1;
    /// Turning.
    pub const TURNING: u16 = 1 << 1;
    /// Rotary.
    pub const ROTARY: u16 = 1 << 2;
    /// Drilling.
    pub const DRILLING: u16 = 1 << 3;
    /// Cutting (jet).
    pub const CUTTING: u16 = 1 << 4;
    /// 2D.
    pub const TWO_D: u16 = 1 << 5;
    /// 3D.
    pub const THREE_D: u16 = 1 << 6;
    /// Finishing.
    pub const FINISHING: u16 = 1 << 7;
    /// Additive.
    pub const ADDITIVE: u16 = 1 << 8;
    /// Additive support.
    pub const SUPPORT: u16 = 1 << 9;
    /// Can be suppressed.
    pub const SUPPRESSIBLE: u16 = 1 << 10;
    /// Produces a toolpath.
    pub const TOOLPATH: u16 = 1 << 11;
}

use flags as f;

/// One strategy of the catalogue.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Strategy {
    /// Public name.
    pub name: &'static str,
    /// Internal name (templates and documents).
    pub internal: &'static str,
    /// Retired enum member, when there is one.
    pub retired: Option<OperationStrategyTypes>,
    /// English title used for default names.
    pub title: &'static str,
    /// Family.
    pub family: Family,
    /// Classification flags.
    pub flags: u16,
}

const fn s(
    name: &'static str,
    internal: &'static str,
    retired: Option<OperationStrategyTypes>,
    title: &'static str,
    family: Family,
    flags: u16,
) -> Strategy {
    Strategy {
        name,
        internal,
        retired,
        title,
        family,
        flags,
    }
}

use OperationStrategyTypes as T;

/// Every strategy exposed to the API, in catalogue order.
pub const CATALOGUE: &[Strategy] = &[
    s(
        "adaptive",
        "adaptive",
        Some(T::AdaptiveClearing),
        "3D Adaptive Roughing",
        Family::Roughing3D,
        f::MILLING | f::THREE_D | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "adaptive2d",
        "adaptive2d",
        Some(T::AdaptiveClearing2D),
        "2D Adaptive Roughing",
        Family::Clearing2D,
        f::MILLING | f::ROTARY | f::TWO_D | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "blend",
        "blend",
        None,
        "Blend",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "bore",
        "bore",
        Some(T::Bore),
        "Bore",
        Family::Hole,
        f::MILLING | f::TWO_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "chamfer",
        "chamfer",
        None,
        "3D Chamfer",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "chamfer2d",
        "chamfer2d",
        Some(T::Chamfer2D),
        "2D Chamfer",
        Family::Profile2D,
        f::MILLING | f::TWO_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "circular",
        "circular",
        Some(T::Circular),
        "Circular",
        Family::Hole,
        f::MILLING | f::TWO_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "contour2d",
        "contour2d",
        Some(T::Contour2D),
        "2D Contour",
        Family::Profile2D,
        f::MILLING | f::ROTARY | f::TWO_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "pocket2d",
        "pocket2d",
        Some(T::Pocket2D),
        "2D Offset Roughing",
        Family::Clearing2D,
        f::MILLING | f::ROTARY | f::TWO_D | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "drill",
        "drill",
        Some(T::Drilling),
        "Drill",
        Family::Hole,
        f::DRILLING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "engrave",
        "engrave",
        Some(T::Engrave),
        "Engrave",
        Family::Profile2D,
        f::MILLING | f::ROTARY | f::TWO_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "face",
        "face",
        Some(T::Face),
        "Face",
        Family::Facing,
        f::MILLING | f::TWO_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "flat",
        "flat",
        None,
        "Flat",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "flow",
        "flow",
        Some(T::Flow),
        "Flow (Old)",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "flow2",
        "flow2",
        Some(T::Flow2),
        "Flow",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "folder",
        "folder",
        None,
        "Folder",
        Family::Container,
        f::SUPPRESSIBLE,
    ),
    s(
        "hole_recognition",
        "holerecog",
        None,
        "Hole Recognition",
        Family::Manual,
        f::SUPPRESSIBLE,
    ),
    s(
        "inclined_walls",
        "inclined_walls",
        None,
        "Wall",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "inspect_surface",
        "inspectSurface",
        Some(T::SurfaceInspection),
        "Inspect",
        Family::Probing,
        f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "profile2d",
        "jet2d",
        Some(T::Jet2D),
        "2D Profile",
        Family::Jet,
        f::CUTTING | f::TWO_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "hole_machining",
        "machineholes",
        None,
        "Hole Machining",
        Family::Manual,
        f::SUPPRESSIBLE,
    ),
    s(
        "manual",
        "manual",
        None,
        "Manual NC",
        Family::Manual,
        f::SUPPRESSIBLE,
    ),
    s(
        "model_area_clearance",
        "model_area_clearance",
        None,
        "Model Area Clearance",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "rotary_contour",
        "moduleworks_4axis_finishing",
        None,
        "Rotary Contour",
        Family::MultiAxis,
        f::MILLING | f::ROTARY | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "rotary_pocket",
        "moduleworks_4axis_roughing",
        None,
        "Rotary Offset Roughing",
        Family::MultiAxis,
        f::MILLING | f::ROTARY | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "deburr",
        "moduleworks_automatic_deburring",
        None,
        "Deburr",
        Family::MultiAxis,
        f::MILLING | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "geodesic",
        "moduleworks_geodesic",
        None,
        "Geodesic",
        Family::MultiAxis,
        f::MILLING | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "multiaxis_finishing",
        "moduleworks_multiaxis_finishing",
        None,
        "Multi-Axis Finishing",
        Family::MultiAxis,
        f::MILLING | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "multiaxis_roughing",
        "moduleworks_multiaxis_roughing",
        None,
        "Multi-Axis Roughing",
        Family::MultiAxis,
        f::MILLING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "advanced_swarf",
        "moduleworks_swarf",
        None,
        "Advanced Swarf",
        Family::MultiAxis,
        f::MILLING | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "three_plus_two",
        "moduleworks_three_plus_two",
        None,
        "3+2 Roughing",
        Family::MultiAxis,
        f::MILLING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "morph",
        "morph",
        Some(T::Morph),
        "Morph",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "morphed_spiral",
        "morphed_spiral",
        Some(T::MorphedSpiral),
        "Morphed Spiral",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "multi_axis_contour",
        "multiAxisContour",
        Some(T::MultiAxisContour),
        "Multi-Axis Contour",
        Family::MultiAxis,
        f::MILLING | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "multi_axis_morph",
        "multiAxisMorph",
        Some(T::MultiAxisMorph),
        "Multi-Axis Morph",
        Family::MultiAxis,
        f::MILLING | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "contour3d",
        "contour_new",
        Some(T::Contour),
        "3D Contour",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "pocket_clearing",
        "pocket_new",
        Some(T::PocketClearing),
        "3D Offset Roughing",
        Family::Roughing3D,
        f::MILLING | f::THREE_D | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "horizontal",
        "horizontal_new",
        Some(T::Horizontal),
        "Horizontal",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "parallel",
        "parallel_new",
        Some(T::Parallel),
        "Parallel",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "pencil",
        "pencil_new",
        Some(T::Pencil),
        "Pencil",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "radial",
        "radial_new",
        Some(T::Radial),
        "Radial",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "scallop",
        "scallop_new",
        Some(T::Scallop),
        "Scallop",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "spiral",
        "spiral_new",
        Some(T::Spiral),
        "Spiral",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "probe",
        "probe",
        Some(T::ProbeWCS),
        "Probe WCS",
        Family::Probing,
        f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "probe_geometry",
        "probe_geometry",
        Some(T::ProbeGeometry),
        "Probe Geometry",
        Family::Probing,
        f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "project",
        "project",
        Some(T::Projection),
        "Project",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "ramp",
        "ramp",
        Some(T::Ramp),
        "Ramp",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "corner",
        "rest_finishing",
        Some(T::RestFinishing),
        "Corner",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "rib",
        "rib",
        None,
        "Rib",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "rotary_finishing",
        "rotary_finishing",
        Some(T::RotaryFinishing),
        "Rotary Parallel",
        Family::MultiAxis,
        f::MILLING | f::ROTARY | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "slot",
        "slot",
        Some(T::Slot),
        "Slot",
        Family::Profile2D,
        f::MILLING | f::ROTARY | f::TWO_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "steep_and_shallow",
        "steep_and_shallow",
        Some(T::SteepAndShallow),
        "Steep and Shallow",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "swarf",
        "swarf5d",
        Some(T::Swarf),
        "Swarf",
        Family::MultiAxis,
        f::MILLING | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "thread",
        "thread",
        Some(T::Thread),
        "Thread",
        Family::Hole,
        f::MILLING | f::TWO_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "trace",
        "path3d",
        Some(T::Trace),
        "Trace",
        Family::Profile2D,
        f::MILLING | f::TWO_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "valley",
        "valley",
        None,
        "Valley",
        Family::Finishing3D,
        f::MILLING | f::THREE_D | f::FINISHING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_adaptive_roughing",
        "turningAdaptiveRoughing",
        None,
        "Adaptive Roughing",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "bar_pull",
        "turningSecondarySpindlePull",
        None,
        "Bar Pull",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_chamfer",
        "turningChamfer",
        Some(T::TurningChamfer),
        "Chamfer",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_face",
        "turningFace",
        Some(T::TurningFace),
        "Face",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_single_groove",
        "turningGroove",
        Some(T::TurningGroove),
        "Single Groove",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_groove_finishing",
        "turningGrooveFinishing",
        None,
        "Groove Finishing",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_groove_roughing",
        "turningGrooveRoughing",
        None,
        "Groove Roughing",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_part",
        "turningPart",
        Some(T::TurningPart),
        "Part",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_profile",
        "turningRoughing",
        Some(T::TurningProfile),
        "Profile",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_profile_finishing",
        "turningProfileFinishing",
        None,
        "Profile Finishing",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_profile_groove",
        "turningProfileGroove",
        Some(T::TurningProfileGroove),
        "Groove",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_profile_roughing",
        "turningProfileRoughing",
        None,
        "Profile Roughing",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_stock_transfer",
        "turningStockTransfer",
        Some(T::TurningStockTransfer),
        "Stock Transfer",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "subspindle_grab",
        "turningSecondarySpindleGrab",
        None,
        "Subspindle Grab",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "subspindle_return",
        "turningSecondarySpindleReturn",
        None,
        "Subspindle Return",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_thread",
        "turningThread",
        Some(T::TurningThread),
        "Thread",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "turning_trace",
        "turningTrace",
        None,
        "Trace",
        Family::Turning,
        f::TURNING | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "solid_bar_support",
        "areabar_additive_fff_support",
        None,
        "Solid Bar Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "bar_support",
        "areabar_additive_support",
        None,
        "Bar Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "polyline_support",
        "areapolyline_additive_support",
        None,
        "Polyline Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "solid_volume_support",
        "areavolume_additive_fff_support",
        None,
        "Solid Volume Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "volume_support",
        "areavolume_additive_support",
        None,
        "Volume Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "baseplate_support",
        "baseplate_additive_support",
        None,
        "Base Plate Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "cluster_contour_polyline_support",
        "clustercontourpolyline_additive_support",
        None,
        "Cluster Contour with Polyline Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "delete_supports",
        "delete_additive_supports",
        None,
        "Delete Supports",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "down_point_bar_support",
        "downoriented_additive_support",
        None,
        "Down Oriented Point Bar Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "edge_bar_support",
        "edgebar_additive_support",
        None,
        "Edge with Bar Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "edge_polyline_support",
        "edgepolyline_additive_support",
        None,
        "Edge with Polyline Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "lateral_support",
        "lateral_additive_support",
        None,
        "Lateral Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "lattice_additive_support",
        "lattice_additive_support",
        None,
        "Lattice Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "setter_support",
        "setter_additive_support",
        None,
        "Setter Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "medial_axis_polyline_support",
        "skeletonpolyline_additive_support",
        None,
        "Medial Axis with Polyline Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "surround_volume_polyline_support",
        "surroundvolumepolyline_additive_support",
        None,
        "Surround Volume by Polyline Support",
        Family::Additive,
        f::ADDITIVE | f::SUPPORT | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "additive_3mf_exportstrategy",
        "additive_3mf_exportstrategy",
        None,
        "3mf scene export",
        Family::Additive,
        f::ADDITIVE | f::TOOLPATH,
    ),
    s(
        "additive_arrange",
        "additive_arrange_strategy",
        None,
        "Additive Arrange",
        Family::Additive,
        f::ADDITIVE | f::TOOLPATH,
    ),
    s(
        "additive_buildstyle",
        "additive_buildstyle",
        None,
        "Additive Toolpath",
        Family::Additive,
        f::ADDITIVE | f::TOOLPATH,
    ),
    s(
        "additive_exportstrategy",
        "additive_exportstrategy",
        None,
        "Create build file",
        Family::Additive,
        f::ADDITIVE | f::TOOLPATH,
    ),
    s(
        "additive_formlabs_exportstrategy",
        "additive_formlabs_exportstrategy",
        None,
        "Create Machine Build File",
        Family::Additive,
        f::ADDITIVE | f::TOOLPATH,
    ),
    s(
        "additive_importedbuildstyle",
        "additive_importedbuildstyle",
        None,
        "Imported Additive Toolpath",
        Family::Additive,
        f::ADDITIVE | f::TOOLPATH,
    ),
    s(
        "additive_individual_strategies",
        "additive_individual_strategies",
        None,
        "Individual Strategies ",
        Family::Additive,
        f::ADDITIVE,
    ),
    s(
        "additive_interference",
        "additive_interference_analysis",
        None,
        "Interference",
        Family::Additive,
        f::ADDITIVE | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
    s(
        "automatic_orientation",
        "additive_optimize_orientation",
        None,
        "Automatic Orientation",
        Family::Additive,
        f::ADDITIVE | f::TOOLPATH,
    ),
    s(
        "additive_process_simulation",
        "AdditiveProcessSimulation",
        None,
        "Study",
        Family::Additive,
        f::ADDITIVE | f::TOOLPATH,
    ),
    s(
        "additive_process_sim_results",
        "AdditiveProcessSimResults",
        None,
        "Results",
        Family::Additive,
        f::ADDITIVE | f::TOOLPATH,
    ),
    s(
        "additivesimulation",
        "additivesimulation",
        None,
        "Additive Simulation",
        Family::Additive,
        f::ADDITIVE | f::TOOLPATH,
    ),
    s(
        "feature_construction",
        "feature_construction",
        None,
        "Feature Construction",
        Family::Additive,
        f::ADDITIVE | f::SUPPRESSIBLE | f::TOOLPATH,
    ),
];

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

/// Strategies created in milling and turning setups besides the milling strategies.
const SHARED_MACHINING: &[&str] = &[
    "drill",
    "hole_recognition",
    "hole_machining",
    "inspect_surface",
    "probe",
    "probe_geometry",
    "profile2d",
    "folder",
    "manual",
];

impl Strategy {
    /// Looks a strategy up by public name (`OperationStrategy.createFromString`).
    ///
    /// # Errors
    /// Code 3 for an empty or unknown name.
    pub fn from_name(name: &str) -> CamResult<Strategy> {
        // The exchange strategy exists on imported operations only.
        if name == "cldToolpath" {
            return Ok(s(
                "cldToolpath",
                "cldToolpath",
                None,
                "Imported Toolpath",
                Family::MultiAxis,
                f::MILLING | f::SUPPRESSIBLE | f::TOOLPATH,
            ));
        }
        if name.is_empty() {
            return Err(CamError::bad_call("a strategy name is required"));
        }
        CATALOGUE
            .iter()
            .copied()
            .find(|s| s.name == name)
            .ok_or_else(|| CamError::bad_call(format!("'{name}' is not a known strategy")))
    }

    /// Looks a strategy up by its internal (template and document) name.
    #[must_use]
    pub fn from_internal(internal: &str) -> Option<Strategy> {
        CATALOGUE.iter().copied().find(|s| s.internal == internal)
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

    fn has(&self, flag: u16) -> bool {
        self.flags & flag != 0
    }

    /// True for folders.
    #[must_use]
    pub fn is_container(&self) -> bool {
        self.family == Family::Container
    }

    /// Milling strategy.
    #[must_use]
    pub fn is_milling(&self) -> bool {
        self.has(f::MILLING)
    }

    /// Turning strategy.
    #[must_use]
    pub fn is_turning(&self) -> bool {
        self.has(f::TURNING)
    }

    /// Rotary strategy.
    #[must_use]
    pub fn is_rotary(&self) -> bool {
        self.has(f::ROTARY)
    }

    /// Drilling strategy.
    #[must_use]
    pub fn is_drilling(&self) -> bool {
        self.has(f::DRILLING)
    }

    /// Cutting (jet) strategy.
    #[must_use]
    pub fn is_cutting(&self) -> bool {
        self.has(f::CUTTING)
    }

    /// 2D strategy.
    #[must_use]
    pub fn is_2d(&self) -> bool {
        self.has(f::TWO_D)
    }

    /// 3D strategy.
    #[must_use]
    pub fn is_3d(&self) -> bool {
        self.has(f::THREE_D)
    }

    /// Finishing strategy.
    #[must_use]
    pub fn is_finishing(&self) -> bool {
        self.has(f::FINISHING)
    }

    /// Additive strategy.
    #[must_use]
    pub fn is_additive(&self) -> bool {
        self.has(f::ADDITIVE)
    }

    /// Additive support strategy.
    #[must_use]
    pub fn is_support(&self) -> bool {
        self.has(f::SUPPORT)
    }

    /// Whether objects of this strategy can be suppressed.
    #[must_use]
    pub fn is_suppressible(&self) -> bool {
        self.has(f::SUPPRESSIBLE)
    }

    /// Whether the strategy produces a toolpath.
    #[must_use]
    pub fn is_toolpath_strategy(&self) -> bool {
        self.has(f::TOOLPATH)
    }

    /// Whether a reference (rest-machining) tool is supported: the strategies whose rest
    /// material can come from a reference tool (2D adaptive, 2D pocket, 2D contour).
    #[must_use]
    pub fn supports_reference_tool(&self) -> bool {
        matches!(self.name, "adaptive2d" | "pocket2d" | "contour2d")
    }

    /// Whether the strategy may be part of a hole template.
    #[must_use]
    pub fn is_hole_template_strategy(&self) -> bool {
        HOLE_TEMPLATE_STRATEGIES.contains(&self.name)
    }

    /// True when default names carry no number (additive arrange).
    #[must_use]
    pub fn is_named_without_number(&self) -> bool {
        self.name == "additive_arrange"
    }

    /// Whether the strategy may be created in a setup of `setup_type`. Additive strategies
    /// other than feature construction need a setup with an additive-capable machine
    /// (`additive_ready`).
    #[must_use]
    pub fn is_allowed_in(&self, setup_type: OperationTypes, additive_ready: bool) -> bool {
        match setup_type {
            OperationTypes::MillingOperation => {
                self.is_milling()
                    || SHARED_MACHINING.contains(&self.name)
                    || self.name == "feature_construction"
            }
            OperationTypes::TurningOperation => {
                self.is_milling() || SHARED_MACHINING.contains(&self.name) || self.is_turning()
            }
            OperationTypes::JetOperation => matches!(self.name, "profile2d" | "folder" | "manual"),
            OperationTypes::AdditiveOperation => {
                self.name == "feature_construction" || (self.is_additive() && additive_ready)
            }
        }
    }
}

/// Strategies listed for a setup of the given kind (`Operations.compatibleStrategies`).
/// Valley is allowed in milling setups but never listed here.
#[must_use]
pub fn compatible_strategies(setup_type: OperationTypes, additive_ready: bool) -> Vec<Strategy> {
    CATALOGUE
        .iter()
        .copied()
        .filter(|s| s.name != "valley" && s.is_allowed_in(setup_type, additive_ready))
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
        assert_eq!(
            Strategy::from_name("").unwrap_err().code,
            ErrorCode::BadApiCall
        );
        assert_eq!(
            Strategy::from_name("nope").unwrap_err().code,
            ErrorCode::BadApiCall
        );
        // Internal names are not public names.
        assert!(Strategy::from_name("contour_new").is_err());
        assert_eq!(
            Strategy::from_internal("contour_new").unwrap().name,
            "contour3d"
        );
        let t = Strategy::from_name("turning_adaptive_roughing").unwrap();
        assert_eq!(t.strategy_type().unwrap_err().code, ErrorCode::BadApiCall);
        for (name, v) in [
            ("turning_chamfer", 24),
            ("turning_face", 25),
            ("turning_single_groove", 26),
            ("turning_part", 27),
            ("turning_profile", 28),
            ("turning_profile_groove", 29),
            ("turning_stock_transfer", 30),
            ("turning_thread", 31),
            ("inspect_surface", 42),
            ("corner", 40),
            ("profile2d", 23),
        ] {
            assert_eq!(
                Strategy::from_name(name)
                    .unwrap()
                    .strategy_type()
                    .unwrap()
                    .value(),
                v,
                "{name}"
            );
        }
        for name in [
            "turning_profile_finishing",
            "bar_pull",
            "subspindle_grab",
            "turning_trace",
            "valley",
        ] {
            assert!(
                Strategy::from_name(name).unwrap().strategy_type().is_err(),
                "{name}"
            );
        }
    }

    #[test]
    fn names_are_unique() {
        let mut names: Vec<&str> = CATALOGUE.iter().map(|s| s.name).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), CATALOGUE.len());
        let mut internal: Vec<&str> = CATALOGUE.iter().map(|s| s.internal).collect();
        internal.sort_unstable();
        internal.dedup();
        assert_eq!(internal.len(), CATALOGUE.len());
        assert_eq!(CATALOGUE.iter().filter(|s| s.is_turning()).count(), 17);
        assert_eq!(CATALOGUE.iter().filter(|s| s.is_support()).count(), 16);
    }

    #[test]
    fn flags() {
        let a = Strategy::from_name("adaptive2d").unwrap();
        assert!(
            a.is_milling()
                && a.is_rotary()
                && a.is_2d()
                && !a.is_finishing()
                && a.is_toolpath_strategy()
        );
        let j = Strategy::from_name("profile2d").unwrap();
        assert!(j.is_cutting() && j.is_2d() && j.is_finishing() && !j.is_milling());
        assert!(Strategy::from_name("drill").unwrap().is_drilling());
        let m = Strategy::from_name("manual").unwrap();
        assert!(m.is_suppressible() && !m.is_toolpath_strategy());
        let arrange = Strategy::from_name("additive_arrange").unwrap();
        assert!(
            arrange.is_additive()
                && !arrange.is_suppressible()
                && arrange.is_named_without_number()
        );
        assert!(
            !Strategy::from_name("additive_individual_strategies")
                .unwrap()
                .is_toolpath_strategy()
        );
        assert!(Strategy::from_name("bar_support").unwrap().is_support());
        assert!(Strategy::from_name("probe").unwrap().is_toolpath_strategy());
    }

    #[test]
    fn compatibility_by_setup_type() {
        let names = |t, ready| {
            compatible_strategies(t, ready)
                .iter()
                .map(|s| s.name)
                .collect::<Vec<_>>()
        };
        let milling = names(OperationTypes::MillingOperation, false);
        assert!(
            milling.contains(&"face")
                && milling.contains(&"feature_construction")
                && milling.contains(&"folder")
        );
        assert!(!milling.contains(&"turning_face"));
        assert!(!milling.contains(&"valley"), "valley is never listed");
        assert!(
            Strategy::from_name("valley")
                .unwrap()
                .is_allowed_in(OperationTypes::MillingOperation, false)
        );
        let turning = names(OperationTypes::TurningOperation, false);
        assert!(turning.contains(&"turning_face") && turning.contains(&"adaptive"));
        assert!(!turning.contains(&"feature_construction"));
        assert_eq!(turning.len(), milling.len() - 1 + 17);
        let mut jet = names(OperationTypes::JetOperation, false);
        jet.sort_unstable();
        assert_eq!(jet, ["folder", "manual", "profile2d"]);
        assert_eq!(
            names(OperationTypes::AdditiveOperation, false),
            ["feature_construction"]
        );
        let ready = names(OperationTypes::AdditiveOperation, true);
        assert!(ready.contains(&"bar_support") && ready.contains(&"additive_arrange"));
        assert!(!ready.contains(&"folder") && !ready.contains(&"manual"));
    }

    #[test]
    fn hole_template_set() {
        assert!(
            Strategy::from_name("drill")
                .unwrap()
                .is_hole_template_strategy()
        );
        assert!(
            !Strategy::from_name("face")
                .unwrap()
                .is_hole_template_strategy()
        );
        assert_eq!(HOLE_TEMPLATE_STRATEGIES.len(), 8);
    }
}
