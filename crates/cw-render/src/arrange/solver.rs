//! Solver front ends and the local packing engines.
//!
//! The 3D solver packs axis-aligned part boxes into the usable region of one box envelope;
//! it works in millimetres (centimetre values × 10) and keeps every part's orientation,
//! using only the translation the engine returns. The 2D solvers nest part footprints onto
//! sheets. The derivation of the engine parameters, the usable region, the sheet estimate
//! and the rectangularity test are fixed rules; the placements are whatever the engine
//! returns. The local engines are deterministic greedy packers (`UNCERTAIN.md` U-ARR-13,
//! U-ARR-16).

use cw_math::{Tolerance, Vector3};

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
    pub const INVALID_PARAMETER_NOT_POSITIVE: &str =
        "INVALID_PARAMETER_NEGATIVE_NUMBER_AND_ZERO";
    /// A spacing, frame width or ceiling clearance below 0.
    pub const INVALID_PARAMETER_NEGATIVE: &str = "INVALID_PARAMETER_NEGATIVE_NUMBER";
    /// A quantity that is neither a whole number above 0 nor −1.
    pub const INVALID_PARAMETER_COUNT: &str =
        "INVALID_PARAMETER_NEGATIVE_NUMBER_ZERO_AND_NEGATIVE";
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

/// The local 3D engine: greedy placement on extreme points, lowest top first, then lowest
/// Y, then lowest X. Part extents are rounded up to whole voxels of the resolution and
/// parts keep the spacing between each other (not to the region border).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GreedyBoxPacker;

impl BoxPackingEngine for GreedyBoxPacker {
    fn pack(&mut self, job: &BoxPackingJob) -> Vec<(usize, [f64; 3])> {
        let s = f64::from(job.params.spacing).max(0.0);
        let r = f64::from(job.params.resolution);
        let tol = 1e-9;
        let mut placed: Vec<([f64; 3], [f64; 3])> = Vec::new();
        let mut points = vec![job.region_min];
        let mut out = Vec::new();
        for part in &job.parts {
            let size = part.size().map(|v| (v / r).ceil() * r);
            let mut best: Option<[f64; 3]> = None;
            for p in &points {
                let fits = (0..3).all(|a| p[a] + size[a] <= job.region_max[a] + tol);
                if !fits {
                    continue;
                }
                let clear = placed.iter().all(|(qmin, qmax)| {
                    (0..3).any(|a| p[a] >= qmax[a] + s - tol || qmin[a] >= p[a] + size[a] + s - tol)
                });
                if !clear {
                    continue;
                }
                let key = |q: &[f64; 3]| (q[2] + size[2], q[1], q[0]);
                if best.is_none_or(|b| key(p) < key(&b)) {
                    best = Some(*p);
                }
            }
            let Some(p) = best else { continue };
            let max = [p[0] + size[0], p[1] + size[1], p[2] + size[2]];
            placed.push((p, max));
            points.retain(|q| q != &p);
            points.push([max[0] + s, p[1], p[2]]);
            points.push([p[0], max[1] + s, p[2]]);
            points.push([p[0], p[1], max[2] + s]);
            out.push((
                part.item,
                [p[0] - part.min[0], p[1] - part.min[1], p[2] - part.min[2]],
            ));
        }
        out
    }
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

/// One part copy submitted to the 2D engine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SheetPart {
    /// Index of the item copy in the solve.
    pub item: usize,
    /// Footprint along the zero direction, cm.
    pub length: f64,
    /// Footprint across it, cm.
    pub width: f64,
    /// Whether a quarter turn is allowed.
    pub may_turn: bool,
    /// Placement priority; higher goes first.
    pub priority: i32,
}

/// A 2D packing job: the sheets in order (usable areas after the frame) and the parts.
#[derive(Clone, Debug, PartialEq)]
pub struct SheetPackingJob {
    /// The available sheets in order.
    pub sheets: Vec<Rect2>,
    /// Whether the last sheet may be repeated without limit.
    pub repeat_last: bool,
    /// Gap between parts, cm.
    pub spacing: f64,
    /// The part copies.
    pub parts: Vec<SheetPart>,
}

/// One placed 2D part copy.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SheetPlacement {
    /// Index of the item copy.
    pub item: usize,
    /// Sheet index (sheets past the listed ones repeat the last).
    pub sheet: usize,
    /// Position of the footprint's minimum corner on the sheet, cm.
    pub x: f64,
    /// Position of the footprint's minimum corner on the sheet, cm.
    pub y: f64,
    /// Whether the part was turned a quarter turn.
    pub turned: bool,
}

/// A 2D packing engine.
pub trait SheetPackingEngine {
    /// Packs the parts; returns one placement per placed part.
    fn pack(&mut self, job: &SheetPackingJob) -> Vec<SheetPlacement>;
}

/// The local 2D engine: shelf packing of footprints, higher priority first (input order
/// among equal priorities), first fit over the open sheets, then a new shelf, then a new
/// sheet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ShelfSheetPacker;

#[derive(Clone, Debug)]
struct OpenSheet {
    area: Rect2,
    /// (y, height, next free x) per shelf.
    shelves: Vec<(f64, f64, f64)>,
    next_y: f64,
}

impl OpenSheet {
    fn new(area: Rect2) -> Self {
        Self {
            area,
            shelves: Vec::new(),
            next_y: area.y,
        }
    }

    fn try_place(&mut self, l: f64, w: f64, gap: f64) -> Option<(f64, f64)> {
        let tol = 1e-9;
        let right = self.area.x + self.area.length;
        let top = self.area.y + self.area.width;
        for shelf in &mut self.shelves {
            if w <= shelf.1 + tol && shelf.2 + l <= right + tol {
                let at = (shelf.2, shelf.0);
                shelf.2 += l + gap;
                return Some(at);
            }
        }
        if self.next_y + w <= top + tol && self.area.x + l <= right + tol {
            let at = (self.area.x, self.next_y);
            self.shelves.push((self.next_y, w, self.area.x + l + gap));
            self.next_y += w + gap;
            return Some(at);
        }
        None
    }
}

impl SheetPackingEngine for ShelfSheetPacker {
    fn pack(&mut self, job: &SheetPackingJob) -> Vec<SheetPlacement> {
        let mut order: Vec<&SheetPart> = job.parts.iter().collect();
        order.sort_by_key(|p| std::cmp::Reverse(p.priority));
        let mut open: Vec<OpenSheet> = Vec::new();
        let mut out = Vec::new();
        let gap = job.spacing.max(0.0);
        for part in order {
            let orientations: &[bool] = if part.may_turn {
                &[false, true]
            } else {
                &[false]
            };
            let mut done = false;
            'sheets: for (index, sheet) in open.iter_mut().enumerate() {
                for &turned in orientations {
                    let (l, w) = if turned {
                        (part.width, part.length)
                    } else {
                        (part.length, part.width)
                    };
                    if let Some((x, y)) = sheet.try_place(l, w, gap) {
                        out.push(SheetPlacement {
                            item: part.item,
                            sheet: index,
                            x,
                            y,
                            turned,
                        });
                        done = true;
                        break 'sheets;
                    }
                }
            }
            // Open further sheets in order. A listed sheet stays open even when this part
            // does not fit it (a later, smaller part may); a repeated sheet is opened only
            // for a part that fits it, since every later repeat is the same.
            while !done {
                let next = open.len();
                let (area, listed) = match job.sheets.get(next) {
                    Some(a) => (*a, true),
                    None if job.repeat_last && !job.sheets.is_empty() => {
                        (*job.sheets.last().expect("non-empty"), false)
                    }
                    None => break,
                };
                let mut sheet = OpenSheet::new(area);
                let mut placed = None;
                for &turned in orientations {
                    let (l, w) = if turned {
                        (part.width, part.length)
                    } else {
                        (part.length, part.width)
                    };
                    if let Some((x, y)) = sheet.try_place(l, w, gap) {
                        placed = Some((x, y, turned));
                        break;
                    }
                }
                match placed {
                    Some((x, y, turned)) => {
                        open.push(sheet);
                        out.push(SheetPlacement {
                            item: part.item,
                            sheet: next,
                            x,
                            y,
                            turned,
                        });
                        done = true;
                    }
                    None if listed => open.push(sheet),
                    None => break,
                }
            }
        }
        out
    }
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
    fn greedy_box_packer_fills_lowest_first_and_keeps_spacing() {
        let job = BoxPackingJob {
            parts: vec![
                BoxPart {
                    item: 0,
                    min: [5.0, 5.0, 5.0],
                    max: [45.0, 45.0, 25.0],
                },
                BoxPart {
                    item: 1,
                    min: [0.0, 0.0, 0.0],
                    max: [40.0, 40.0, 20.0],
                },
                BoxPart {
                    item: 2,
                    min: [0.0, 0.0, 0.0],
                    max: [40.0, 40.0, 20.0],
                },
            ],
            region_min: [0.0, 0.0, 0.0],
            region_max: [100.0, 50.0, 100.0],
            params: engine_parameters(1.0),
        };
        let out = GreedyBoxPacker.pack(&job);
        assert_eq!(out.len(), 3);
        // First part moves its minimum corner to the region minimum.
        assert_eq!(out[0], (0, [-5.0, -5.0, -5.0]));
        // Second sits beside it on the floor, 10 mm apart.
        assert_eq!(out[1], (1, [50.0, 0.0, 0.0]));
        // Third does not fit on the floor (X would end at 140), so it stacks on top.
        assert_eq!(out[2].0, 2);
        assert_eq!(out[2].1[2], 30.0);
    }

    #[test]
    fn greedy_box_packer_skips_parts_that_cannot_fit() {
        let job = BoxPackingJob {
            parts: vec![BoxPart {
                item: 0,
                min: [0.0; 3],
                max: [200.0, 10.0, 10.0],
            }],
            region_min: [0.0; 3],
            region_max: [100.0, 100.0, 100.0],
            params: engine_parameters(0.0),
        };
        assert!(GreedyBoxPacker.pack(&job).is_empty());
        let bad = BoxPart {
            item: 0,
            min: [0.0; 3],
            max: [f64::NAN, 1.0, 1.0],
        };
        assert!(!GreedyBoxPacker.accepts(&bad));
    }

    #[test]
    fn shelf_packer_opens_sheets_and_turns_parts() {
        let sheet = Rect2 {
            x: 0.0,
            y: 0.0,
            length: 10.0,
            width: 4.0,
        };
        let job = SheetPackingJob {
            sheets: vec![sheet],
            repeat_last: true,
            spacing: 0.0,
            parts: vec![
                SheetPart {
                    item: 0,
                    length: 6.0,
                    width: 4.0,
                    may_turn: false,
                    priority: 2,
                },
                SheetPart {
                    item: 1,
                    length: 4.0,
                    width: 6.0,
                    may_turn: true,
                    priority: 2,
                },
                SheetPart {
                    item: 2,
                    length: 6.0,
                    width: 4.0,
                    may_turn: false,
                    priority: 2,
                },
            ],
        };
        let out = ShelfSheetPacker.pack(&job);
        assert_eq!(out.len(), 3);
        assert_eq!(
            out[0],
            SheetPlacement {
                item: 0,
                sheet: 0,
                x: 0.0,
                y: 0.0,
                turned: false
            }
        );
        assert_eq!(
            out[1],
            SheetPlacement {
                item: 1,
                sheet: 1,
                x: 0.0,
                y: 0.0,
                turned: true
            }
        );
        assert_eq!(
            out[2],
            SheetPlacement {
                item: 2,
                sheet: 2,
                x: 0.0,
                y: 0.0,
                turned: false
            }
        );
    }

    #[test]
    fn shelf_packer_respects_a_finite_sheet_list_and_priorities() {
        let sheet = Rect2 {
            x: 1.0,
            y: 1.0,
            length: 5.0,
            width: 5.0,
        };
        let job = SheetPackingJob {
            sheets: vec![sheet],
            repeat_last: false,
            spacing: 1.0,
            parts: vec![
                SheetPart {
                    item: 0,
                    length: 4.0,
                    width: 4.0,
                    may_turn: true,
                    priority: 0,
                },
                SheetPart {
                    item: 1,
                    length: 3.0,
                    width: 3.0,
                    may_turn: true,
                    priority: 4,
                },
                SheetPart {
                    item: 2,
                    length: 9.0,
                    width: 1.0,
                    may_turn: true,
                    priority: 4,
                },
            ],
        };
        let out = ShelfSheetPacker.pack(&job);
        // The high-priority 3×3 goes first; the 9×1 fits no way; the 4×4 no longer fits.
        assert_eq!(
            out,
            vec![SheetPlacement {
                item: 1,
                sheet: 0,
                x: 1.0,
                y: 1.0,
                turned: false
            }]
        );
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
