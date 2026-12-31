//! The 2D packing engine: the rectangular nester for parts taken by their footprints and the
//! shape nester for parts taken by their outlines.

use super::rectnest::{RectPart, RectSheet, nest_sheets};
use super::shapenest::run::{
    Remnant, ShapePart, ShapeSettings, ShapeSheet, SheetChoice, nest_shapes,
};
use super::shapenest::shape::ShapeSegment;
use super::solver::{SheetPackingEngine, SheetPackingJob, SheetPlacement, SheetStock};

/// Millimetres in a centimetre.
const MM: f64 = 10.0;
/// Sheets handed to the engine for a stock without a limit.
const PLENTY: i32 = 999;
/// The corner the shape nester fills sheets from.
const CORNER: i32 = 2;

/// The local 2D engine.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NestingSheetPacker;

fn rectangle(length: f64, width: f64) -> Vec<Vec<ShapeSegment>> {
    let p = [(0.0, 0.0), (length, 0.0), (length, width), (0.0, width)];
    let side = |k: usize| ShapeSegment::Line {
        from: p[k],
        to: p[(k + 1) % 4],
    };
    vec![(0..4).map(side).collect()]
}

fn quantity(stock: &SheetStock) -> i32 {
    stock
        .quantity
        .map_or(PLENTY, |q| i32::try_from(q).unwrap_or(i32::MAX))
}

/// Hands out the sheets of each stock in order: `next(stock)` is the number of the next one.
struct Sheets {
    first: Vec<usize>,
    used: Vec<usize>,
}

impl Sheets {
    fn new(job: &SheetPackingJob) -> Self {
        let mut first = Vec::new();
        let mut at = 0;
        for s in &job.sheets {
            first.push(at);
            at += s.quantity.unwrap_or(0);
        }
        Self {
            used: vec![0; first.len()],
            first,
        }
    }

    fn next(&mut self, stock: usize) -> usize {
        self.used[stock] += 1;
        self.first[stock] + self.used[stock] - 1
    }
}

/// Nests the parts' footprints. Every part keeps the spacing from its neighbours and the
/// frame from the sheet's edges.
fn pack_footprints(job: &SheetPackingJob) -> Vec<SheetPlacement> {
    let mut parts: Vec<RectPart> = job
        .parts
        .iter()
        .map(|p| {
            let (l, w) = ((p.length * MM) as f32, (p.width * MM) as f32);
            RectPart {
                bbox: [l, w, 0.0, 0.0],
                quantity: p.quantity,
                priority: p.priority,
                may_turn: p.may_turn[0] || p.may_turn[2],
                group: 0,
                area: l * w,
            }
        })
        .collect();
    let (gap, frame) = (job.spacing.max(0.0) * MM, job.frame.max(0.0) * MM);
    let mut sheets = Sheets::new(job);
    let mut out = Vec::new();
    for (k, stock) in job.sheets.iter().enumerate() {
        let spec = RectSheet {
            length: (stock.length * MM) as f32,
            width: (stock.width * MM) as f32,
            kerf: gap as f32,
            // The nester grows parts by the gap and shrinks the sheet by it.
            frame: (frame - gap) as f32,
            strategy: b'1',
            min_remnant_length: 1.0,
            min_remnant_width: 1.0,
            filler: None,
            quantity: quantity(stock),
        };
        for layout in nest_sheets(&mut parts, &spec) {
            for _ in 0..layout.repeats.max(1) {
                let sheet = sheets.next(k);
                for p in &layout.placements {
                    // A turned part lies on its side, clockwise; its origin is then at the top
                    // left of the room it takes, where the nester already puts it.
                    let turn = if p.turned {
                        -std::f64::consts::FRAC_PI_2
                    } else {
                        0.0
                    };
                    out.push(SheetPlacement {
                        part: p.part,
                        sheet,
                        x: (f64::from(p.x) + gap * 0.5) / MM,
                        y: (f64::from(p.y) + gap * 0.5) / MM,
                        turn,
                    });
                }
            }
        }
    }
    out
}

/// Nests the parts' outlines, each turned back by its own angle to begin with.
fn pack_outlines(job: &SheetPackingJob) -> Result<Vec<SheetPlacement>, String> {
    let scaled = |contours: &[Vec<ShapeSegment>]| -> Vec<Vec<ShapeSegment>> {
        contours
            .iter()
            .map(|c| c.iter().map(|s| s.scaled(MM)).collect())
            .collect()
    };
    let parts: Vec<ShapePart> = job
        .parts
        .iter()
        .map(|p| ShapePart {
            contours: if p.outline.is_empty() {
                rectangle(p.length * MM, p.width * MM)
            } else {
                scaled(&p.outline)
            },
            quantity: p.quantity,
            turn: -p.angle.to_degrees(),
            may_turn: p.may_turn,
            priority: p.priority,
        })
        .collect();
    let stock: Vec<ShapeSheet> = job
        .sheets
        .iter()
        .map(|s| ShapeSheet {
            length: s.length * MM,
            width: s.width * MM,
            quantity: quantity(s),
            cost: 0.0,
            trims: [0.0; 4],
            roll: false,
            contours: scaled(&s.outline),
        })
        .collect();
    let settings = ShapeSettings {
        separation: job.spacing.max(0.0) * MM,
        frame: job.frame.max(0.0) * MM,
        thickness: 1.0,
        grain_turns: [true; 3],
        grain: Some(-job.grain.to_degrees()),
        choice: SheetChoice::AsListed,
        corner: if job.fill_from_far_corner { CORNER } else { 0 },
        desired_yield: 0.0,
        remnant: Remnant::Length,
        stack: 1,
        run_time: RUN_TIME,
    };
    let mut sheets = Sheets::new(job);
    let mut out = Vec::new();
    for nest in nest_shapes(&parts, &stock, &settings)? {
        for _ in 0..nest.copies.max(1) {
            let sheet = sheets.next(nest.sheet);
            for p in &nest.parts {
                out.push(SheetPlacement {
                    part: p.part,
                    sheet,
                    x: p.x / MM,
                    y: p.y / MM,
                    turn: p.turn.to_radians(),
                });
            }
        }
    }
    Ok(out)
}

/// The least and most seconds spent on a sheet.
const RUN_TIME: (i32, i32) = (60, 300);

impl SheetPackingEngine for NestingSheetPacker {
    fn pack(&mut self, job: &SheetPackingJob) -> Result<Vec<SheetPlacement>, String> {
        if job.parts.is_empty() || job.sheets.is_empty() {
            return Ok(Vec::new());
        }
        if job.true_shape {
            pack_outlines(job)
        } else {
            Ok(pack_footprints(job))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::solver::SheetPart;
    use super::*;

    fn part(length: f64, width: f64, quantity: i32) -> SheetPart {
        SheetPart {
            length,
            width,
            quantity,
            outline: Vec::new(),
            angle: 0.0,
            may_turn: [true; 3],
            priority: 500,
        }
    }

    fn stock(length: f64, width: f64, quantity: Option<usize>) -> SheetStock {
        SheetStock {
            length,
            width,
            quantity,
            outline: Vec::new(),
        }
    }

    fn job(true_shape: bool, sheets: Vec<SheetStock>, parts: Vec<SheetPart>) -> SheetPackingJob {
        SheetPackingJob {
            sheets,
            frame: 0.5,
            spacing: 0.2,
            grain: 0.0,
            fill_from_far_corner: false,
            true_shape,
            parts,
        }
    }

    /// The corners of a placed part's footprint.
    fn corners(j: &SheetPackingJob, p: &SheetPlacement) -> [(f64, f64); 4] {
        let q = &j.parts[p.part];
        let (s, c) = p.turn.sin_cos();
        [
            (0.0, 0.0),
            (q.length, 0.0),
            (q.length, q.width),
            (0.0, q.width),
        ]
        .map(|(x, y)| (x * c - y * s + p.x, x * s + y * c + p.y))
    }

    fn reach(v: [(f64, f64); 4]) -> [f64; 4] {
        let at = |f: fn(f64, f64) -> f64, k: fn(&(f64, f64)) -> f64| {
            v.iter().map(k).reduce(f).expect("corners")
        };
        [
            at(f64::min, |p| p.0),
            at(f64::min, |p| p.1),
            at(f64::max, |p| p.0),
            at(f64::max, |p| p.1),
        ]
    }

    /// Every upright part keeps the frame and the spacing.
    fn check(j: &SheetPackingJob, out: &[SheetPlacement]) {
        let tol = 1e-3;
        let boxes: Vec<_> = out
            .iter()
            .map(|p| (p.sheet, reach(corners(j, p))))
            .collect();
        let (l, w) = (j.sheets[0].length, j.sheets[0].width);
        for (i, (sheet, a)) in boxes.iter().enumerate() {
            assert!(
                a[0] >= j.frame - tol
                    && a[1] >= j.frame - tol
                    && a[2] <= l - j.frame + tol
                    && a[3] <= w - j.frame + tol,
                "{a:?}"
            );
            for (other, b) in &boxes[..i] {
                let gap = |lo: usize, hi: usize| (a[lo] - b[hi]).max(b[lo] - a[hi]);
                assert!(
                    sheet != other || gap(0, 2).max(gap(1, 3)) >= j.spacing - tol,
                    "{a:?} {b:?}"
                );
            }
        }
    }

    #[test]
    fn both_nesters_keep_the_frame_and_the_spacing() {
        for true_shape in [false, true] {
            let j = job(
                true_shape,
                vec![stock(20.0, 12.0, None)],
                vec![part(7.0, 3.0, 5), part(4.0, 4.0, 4)],
            );
            let out = NestingSheetPacker.pack(&j).expect("nests");
            assert_eq!(out.len(), 9, "true shape: {true_shape}");
            check(&j, &out);
        }
    }

    #[test]
    fn sheets_run_out_and_lower_priorities_go_first() {
        for true_shape in [false, true] {
            // The shape nester leaves out a part that would only just fit.
            let mut late = part(8.0, 8.0, 1);
            late.priority = 900;
            let j = job(
                true_shape,
                vec![stock(10.0, 10.0, Some(2))],
                vec![late, part(8.0, 8.0, 2)],
            );
            let out = NestingSheetPacker.pack(&j).expect("nests");
            let mut placed: Vec<_> = out.iter().map(|p| (p.part, p.sheet)).collect();
            placed.sort_unstable();
            assert_eq!(placed, [(1, 0), (1, 1)], "true shape: {true_shape}");
        }
    }

    #[test]
    fn a_long_stock_is_used_to_the_last_sheet() {
        for true_shape in [false, true] {
            let j = job(
                true_shape,
                vec![stock(10.0, 10.0, Some(1000))],
                vec![part(6.0, 6.0, 1000)],
            );
            let out = NestingSheetPacker.pack(&j).expect("nests");
            assert_eq!(out.len(), 1000, "true shape: {true_shape}");
            assert_eq!(out.iter().map(|p| p.sheet).max(), Some(999));
        }
    }

    #[test]
    fn a_part_only_turns_when_it_may() {
        for true_shape in [false, true] {
            let mut p = part(9.0, 3.0, 1);
            let sheet = vec![stock(5.0, 11.0, None)];
            let j = job(true_shape, sheet.clone(), vec![p.clone()]);
            let out = NestingSheetPacker.pack(&j).expect("nests");
            assert_eq!(out.len(), 1);
            check(&j, &out);
            p.may_turn = [false; 3];
            let j = job(true_shape, sheet, vec![p]);
            assert!(NestingSheetPacker.pack(&j).expect("nests").is_empty());
        }
    }

    #[test]
    fn outlines_nest_into_each_other() {
        // Two L shapes fit a sheet their footprints do not.
        let p = [
            (0.0, 0.0),
            (6.0, 0.0),
            (6.0, 2.0),
            (2.0, 2.0),
            (2.0, 6.0),
            (0.0, 6.0),
        ];
        let mut l = part(6.0, 6.0, 2);
        l.outline = vec![
            (0..6)
                .map(|k| ShapeSegment::Line {
                    from: p[k],
                    to: p[(k + 1) % 6],
                })
                .collect(),
        ];
        let j = job(true, vec![stock(9.5, 9.5, Some(1))], vec![l]);
        let out = NestingSheetPacker.pack(&j).expect("nests");
        assert_eq!(out.len(), 2);
        let boxes = out.iter().map(|p| reach(corners(&j, p)));
        for b in boxes {
            assert!(b[0] > 0.499 && b[1] > 0.499 && b[2] < 9.001 && b[3] < 9.001);
        }
    }

    #[test]
    fn a_part_starts_turned_back_by_its_angle() {
        let mut p = part(4.0, 2.0, 1);
        p.angle = std::f64::consts::FRAC_PI_2;
        p.may_turn = [false; 3];
        let j = job(true, vec![stock(10.0, 10.0, None)], vec![p]);
        let out = NestingSheetPacker.pack(&j).expect("nests");
        let turn = out[0].turn.to_degrees().rem_euclid(360.0);
        assert!((turn - 270.0).abs() < 1e-3, "{turn}");
        check(&j, &out);
    }
}
