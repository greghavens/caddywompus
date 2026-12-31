//! Solver front ends and the local packing engines.
//!
//! The 3D solver packs axis-aligned part boxes into the usable region of one box envelope
//! with the voxel engine ([`super::voxel`]); it works in millimetres (centimetre values ×
//! 10) and keeps every part's orientation, using only the translation the engine returns.
//! The 2D solvers nest part footprints or outlines onto sheets ([`super::packer`]). The
//! derivation of the engine
//! parameters, the usable region, the sheet estimate and the rectangularity test are fixed
//! rules; the placements are whatever the engine returns.

use cw_math::{Tolerance, Vector3};

use super::shapenest::shape::ShapeSegment;

/// The validation and solve keys reported on a feature (error-table keys).
pub mod keys {
    /// A plane envelope's length, width or height is not a number.
    pub const ENVELOPE_LEN_WIDTH: &str = "ARRANGE_ERROR_ENVELOPELENWIDTH";
    /// A body envelope yields no envelope face.
    pub const ENVELOPE_BODY_FACE: &str = "ARRANGE_ERROR_ENVELOPEBODYFACE";
    /// An envelope of an unsupported kind, or one that no longer resolves.
    pub const ENVELOPE_TYPE_INVALID: &str = "ARRANGE_ERROR_ENVELOPETYPEINVALID";
    /// A rectangular-solver envelope that is not an axis-aligned rectangle.
    pub const ENVELOPE_INVALID_RECTANGULAR: &str = "ARRANGE_ERROR_ENVELOPE_INVALIDRECTANGULAR";
    /// A 2D item with no body, sketch or mesh.
    pub const NO_GEOMETRY_2D: &str = "ARRANGE_2D_NO_GEOMETRY";
    /// A 2D item whose geometry cannot be nested.
    pub const INVALID_GEOMETRY: &str = "ARRANGE_ERROR_INVALID_GEOMETRY";
    /// Not every 2D item could be placed.
    pub const NO_ROOM: &str = "ARRANGE_ERROR_NO_ROOM";
    /// Nothing at all was arranged.
    pub const NOT_ARRANGED: &str = "ARRANGE_ERROR_NOT_ARRANGED";
    /// A 3D item with no valid body.
    pub const BODY_MISSING_3D: &str = "ARRANGE_3D_BODY_MISSING";
    /// A 3D item the packing engine rejected.
    pub const BODY_INVALID_MESH_3D: &str = "ARRANGE_3D_BODY_INVALIDMESH";
    /// The 3D solver has no envelope.
    pub const MISSING_ENVELOPE_3D: &str = "ARRANGE_3D_MISSING_ENVELOPE";
    /// Not enough room for every 3D item.
    pub const NOT_ENOUGH_ROOM_3D: &str = "ARRANGE_3D_NOT_ENOUGH_ROOM";
    /// Not enough room for one named 3D item.
    pub const ITEM_DOES_NOT_FIT_3D: &str = "ARRANGE_3D_ITEM_DOES_NOT_FIT";
    /// A length, width or height that is not above 0.
    pub const INVALID_PARAMETER_NOT_POSITIVE: &str = "INVALID_PARAMETER_NEGATIVE_NUMBER_AND_ZERO";
    /// A spacing, frame width or ceiling clearance below 0.
    pub const INVALID_PARAMETER_NEGATIVE: &str = "INVALID_PARAMETER_NEGATIVE_NUMBER";
    /// A quantity that is neither a whole number above 0 nor −1.
    pub const INVALID_PARAMETER_COUNT: &str = "INVALID_PARAMETER_NEGATIVE_NUMBER_ZERO_AND_NEGATIVE";
    /// No component to arrange, or every component excluded.
    pub const NO_SHAPES: &str = "ARRANGE_2D_NO_SHAPES";
    /// A 2D component face that is not planar.
    pub const MISSING_FACE: &str = "ARRANGE_ERROR_MISSING_FACE";
    /// A component whose quantity is 0 received no placement (information only).
    pub const ITEM_QUANTITY_ZERO: &str = "ARRANGE_ITEM_QTY_0";
}

/// The two numbers the 3D engine receives, derived from `objectSpacing`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EngineParameters {
    /// Part-to-part spacing, mm (32-bit).
    pub spacing: f32,
    /// Voxel resolution, mm (32-bit), within 1..5.
    pub resolution: f32,
}

/// Derives the 3D engine parameters from `objectSpacing` (cm): `s = (f32)(spacing × 10)`,
/// `r = s / 2` clamped to 1..5 by two comparisons that both test `s / 2`, so a NaN spacing
/// gives 5, +∞ gives 5 and −∞ gives 1.
#[must_use]
pub fn engine_parameters(object_spacing_cm: f64) -> EngineParameters {
    let s = (object_spacing_cm * 10.0) as f32;
    let half = s * 0.5;
    let mut r = half;
    if !(1.0 <= half) {
        r = 1.0;
    }
    if !(half <= 5.0) {
        r = 5.0;
    }
    EngineParameters {
        spacing: s,
        resolution: r,
    }
}

/// The usable region of a box envelope in envelope-local millimetres: inset by the frame
/// width on X and Y (both sides), lifted by the placement clearance from the floor and
/// lowered by the ceiling clearance from the top. Inputs in cm.
#[must_use]
pub fn usable_region(
    length: f64,
    width: f64,
    height: f64,
    frame_width: f64,
    placement_clearance: f64,
    ceiling_clearance: f64,
) -> ([f64; 3], [f64; 3]) {
    let f = frame_width * 10.0;
    (
        [f, f, placement_clearance * 10.0],
        [
            length * 10.0 - f,
            width * 10.0 - f,
            height * 10.0 - ceiling_clearance * 10.0,
        ],
    )
}

/// Whether the engine runs for a region: `max − min > 0` strictly on X, Y and Z.
#[must_use]
pub fn region_is_usable(min: [f64; 3], max: [f64; 3]) -> bool {
    (0..3).all(|a| max[a] - min[a] > 0.0)
}

/// One part submitted to the 3D engine: its box in the current placement, mm.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxPart {
    /// Index of the item in the solve.
    pub item: usize,
    /// Box minimum, mm.
    pub min: [f64; 3],
    /// Box maximum, mm.
    pub max: [f64; 3],
}

impl BoxPart {
    /// Extent on each axis, mm.
    #[must_use]
    pub fn size(&self) -> [f64; 3] {
        [
            self.max[0] - self.min[0],
            self.max[1] - self.min[1],
            self.max[2] - self.min[2],
        ]
    }
}

/// A 3D packing job.
#[derive(Clone, Debug, PartialEq)]
pub struct BoxPackingJob {
    /// The accepted parts in input order.
    pub parts: Vec<BoxPart>,
    /// Region minimum, mm.
    pub region_min: [f64; 3],
    /// Region maximum, mm.
    pub region_max: [f64; 3],
    /// Spacing and resolution.
    pub params: EngineParameters,
}

/// A 3D packing engine.
pub trait BoxPackingEngine {
    /// Whether the engine accepts a part; a rejected part is reported as an invalid body.
    fn accepts(&self, part: &BoxPart) -> bool {
        part.size().iter().all(|v| v.is_finite() && *v >= 0.0)
    }
    /// Packs the parts; returns `(item, translation mm)` for each placed part.
    fn pack(&mut self, job: &BoxPackingJob) -> Vec<(usize, [f64; 3])>;
}

/// An axis-aligned rectangle (cm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rect2 {
    /// Minimum X.
    pub x: f64,
    /// Minimum Y.
    pub y: f64,
    /// Extent along X.
    pub length: f64,
    /// Extent along Y.
    pub width: f64,
}

/// A part submitted to the 2D engine.
#[derive(Clone, Debug, PartialEq)]
pub struct SheetPart {
    /// Footprint along the zero direction, cm.
    pub length: f64,
    /// Footprint across it, cm.
    pub width: f64,
    /// Copies wanted.
    pub quantity: i32,
    /// The outline and its holes (cm), the footprint's minimum corner at the origin; empty
    /// for the footprint itself. Used by the true-shape solver.
    pub outline: Vec<Vec<ShapeSegment>>,
    /// The part's angle from the sheet's X (radians): it is turned back by it to begin with.
    pub angle: f64,
    /// Whether it may be turned 90, 180 and 270 degrees from there.
    pub may_turn: [bool; 3],
    /// Placement priority; lower goes first, negative last.
    pub priority: i32,
}

/// Sheets of one size.
#[derive(Clone, Debug, PartialEq)]
pub struct SheetStock {
    /// Size along X, cm.
    pub length: f64,
    /// Size along Y, cm.
    pub width: f64,
    /// How many there are; `None` for no limit.
    pub quantity: Option<usize>,
    /// The outline of a sheet that is no rectangle (cm); empty for a plain one.
    pub outline: Vec<Vec<ShapeSegment>>,
}

/// A 2D packing job.
#[derive(Clone, Debug, PartialEq)]
pub struct SheetPackingJob {
    /// The available sheets in order.
    pub sheets: Vec<SheetStock>,
    /// Margin kept at the sheets' edges, cm.
    pub frame: f64,
    /// Gap between parts, cm.
    pub spacing: f64,
    /// The direction of the grain, radians (true shape).
    pub grain: f64,
    /// Whether sheets are filled from another corner than the nester likes (true shape); a
    /// flipped envelope asks for it.
    pub fill_from_far_corner: bool,
    /// Whether parts are nested by their outlines, not their footprints.
    pub true_shape: bool,
    /// The parts.
    pub parts: Vec<SheetPart>,
}

/// One placed 2D part copy.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SheetPlacement {
    /// Index of the part.
    pub part: usize,
    /// The sheet, counting every sheet of every stock in order.
    pub sheet: usize,
    /// Where the part's origin (its footprint's minimum corner) goes on the sheet, cm.
    pub x: f64,
    /// See [`Self::x`].
    pub y: f64,
    /// The turn about the origin, radians, counter-clockwise.
    pub turn: f64,
}

/// A 2D packing engine.
pub trait SheetPackingEngine {
    /// Packs the parts; returns one placement per placed copy.
    ///
    /// # Errors
    /// When the engine cannot work the job out.
    fn pack(&mut self, job: &SheetPackingJob) -> Result<Vec<SheetPlacement>, String>;
}

/// The sheet estimate handed to the 2D engine: starting from the total part area, each
/// stock entry `(length, width, quantity)` in order contributes `n = ceil(A / (L·W))`,
/// capped by a non-negative quantity, and removes `n·L·W` from the area; the walk stops
/// once the area is used up. An entry with a NaN length adds one and ends the walk.
#[must_use]
pub fn sheet_estimate(total_area: f64, stock: &[(f64, f64, i64)]) -> i64 {
    let mut area = total_area;
    let mut estimate: i64 = 0;
    for &(l, w, q) in stock {
        if !(area > 0.0) {
            break;
        }
        if l.is_nan() {
            estimate += 1;
            break;
        }
        let mut n = (area / (l * w)).ceil() as i64;
        if q >= 0 && q < n {
            n = q;
        }
        estimate += n;
        area -= n as f64 * l * w;
    }
    estimate
}

/// The rectangularity test of a rectangular-solver envelope: exactly one loop of exactly
/// four straight coedges, edges 0–1, 1–2 and 2–3 pairwise perpendicular, and edge 0 or
/// edge 1 parallel to the world X, Y or Z axis, all under the global vector tolerance.
/// `loops` holds per loop the edge vectors (end − start, coedge order) with straightness.
#[must_use]
pub fn is_rectangular(loops: Option<&[Vec<(Vector3, bool)>]>) -> bool {
    let Some(loops) = loops else { return false };
    let [edges] = loops else { return false };
    if edges.len() != 4 || edges.iter().any(|(_, straight)| !straight) {
        return false;
    }
    let tol = Tolerance::GLOBAL;
    let v: Vec<Vector3> = edges.iter().map(|(v, _)| *v).collect();
    let perpendicular = (0..3).all(|i| v[i].is_perpendicular_to_with(v[i + 1], tol));
    if !perpendicular {
        return false;
    }
    let axes = [
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
    ];
    v[..2]
        .iter()
        .any(|e| axes.iter().any(|a| e.is_parallel_to_with(*a, tol)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn engine_parameters_follow_the_two_comparisons() {
        let p = engine_parameters(0.4);
        assert_eq!(p.spacing, 4.0f32);
        assert_eq!(p.resolution, 2.0f32);
        assert_eq!(engine_parameters(0.0).resolution, 1.0);
        assert_eq!(engine_parameters(0.1).resolution, 1.0);
        assert_eq!(engine_parameters(2.0).resolution, 5.0);
        assert_eq!(engine_parameters(f64::NAN).resolution, 5.0);
        assert_eq!(engine_parameters(f64::INFINITY).resolution, 5.0);
        assert_eq!(engine_parameters(f64::NEG_INFINITY).resolution, 1.0);
        // The spacing is narrowed to 32 bits before halving.
        assert_eq!(engine_parameters(0.123).spacing, 1.23f32);
    }

    #[test]
    fn usable_region_insets_in_millimetres() {
        let (min, max) = usable_region(10.0, 20.0, 30.0, 1.0, 0.5, 2.0);
        assert_eq!(min, [10.0, 10.0, 5.0]);
        assert_eq!(max, [90.0, 190.0, 280.0]);
        assert!(region_is_usable(min, max));
        let (min, max) = usable_region(2.0, 20.0, 30.0, 1.0, 0.0, 0.0);
        assert!(!region_is_usable(min, max));
        let (min, max) = usable_region(f64::NAN, 20.0, 30.0, 0.0, 0.0, 0.0);
        assert!(!region_is_usable(min, max));
    }

    #[test]
    fn sheet_estimate_walks_the_stock() {
        assert_eq!(sheet_estimate(250.0, &[(10.0, 10.0, -1)]), 3);
        assert_eq!(
            sheet_estimate(250.0, &[(10.0, 10.0, 1), (5.0, 5.0, -1)]),
            1 + 6
        );
        assert_eq!(sheet_estimate(0.0, &[(10.0, 10.0, -1)]), 0);
        assert_eq!(
            sheet_estimate(50.0, &[(f64::NAN, 10.0, -1), (1.0, 1.0, -1)]),
            1
        );
        assert_eq!(sheet_estimate(500.0, &[(10.0, 10.0, 2)]), 2);
    }

    #[test]
    fn rectangularity_test() {
        let x = Vector3::new(2.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let rect = vec![vec![(x, true), (y, true), (-x, true), (-y, true)]];
        assert!(is_rectangular(Some(&rect)));
        assert!(!is_rectangular(None));
        let curved = vec![vec![(x, true), (y, false), (-x, true), (-y, true)]];
        assert!(!is_rectangular(Some(&curved)));
        let two_loops = vec![rect[0].clone(), rect[0].clone()];
        assert!(!is_rectangular(Some(&two_loops)));
        let tri = vec![vec![(x, true), (y, true), (-x - y, true)]];
        assert!(!is_rectangular(Some(&tri)));
        // A rectangle turned in its plane: neither of the first two edges is axis-parallel.
        let a = Vector3::new(1.0, 1.0, 0.0);
        let b = Vector3::new(-1.0, 1.0, 0.0);
        let turned = vec![vec![(a, true), (b, true), (-a, true), (-b, true)]];
        assert!(!is_rectangular(Some(&turned)));
        // A parallelogram fails the perpendicular test.
        let skew = Vector3::new(1.0, 1.0, 0.0);
        let para = vec![vec![(x, true), (skew, true), (-x, true), (-skew, true)]];
        assert!(!is_rectangular(Some(&para)));
    }
}
