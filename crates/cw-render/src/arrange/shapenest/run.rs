//! Nesting parts of any shape on sheets.

use super::engine::Engine;
use super::engine::job::{Kit, Options, Sheet};
use super::engine::results::Nest;
use super::shape::{ShapeSegment, arranged};

/// A part to nest.
#[derive(Clone, Debug)]
pub struct ShapePart {
    /// Its contours (millimetres), closed, in any order and direction: outer ones and, inside
    /// them, holes.
    pub contours: Vec<Vec<ShapeSegment>>,
    /// Copies wanted.
    pub quantity: i32,
    /// The turn it starts from, in degrees.
    pub turn: f64,
    /// Whether it may be turned 90, 180 and 270 degrees from there.
    pub may_turn: [bool; 3],
    /// Parts of lower priority numbers go first.
    pub priority: i32,
}

/// A size of sheet parts are nested on.
#[derive(Clone, Debug)]
pub struct ShapeSheet {
    /// Size along x and y (millimetres).
    pub length: f64,
    /// See [`Self::length`].
    pub width: f64,
    /// How many there are; 999 for a negative number.
    pub quantity: i32,
    /// What one costs, a square metre.
    pub cost: f64,
    /// Strips kept clear at the left, top, right and bottom (millimetres).
    pub trims: [f64; 4],
    /// Whether it comes off a roll.
    pub roll: bool,
    /// The contours of a sheet that is no rectangle, in its own coordinates (millimetres),
    /// `length` and `width` being those of its box; empty for a plain sheet.
    pub contours: Vec<Vec<ShapeSegment>>,
}

/// How the next size of sheet is chosen.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SheetChoice {
    /// In the order they are listed.
    #[default]
    AsListed,
    /// The size that is used best, for every sheet.
    BestMix,
    /// The one size the whole job is used best on.
    BestSize,
}

/// What the unused rest of a sheet is kept for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Remnant {
    /// Nothing in particular.
    #[default]
    Any,
    /// The least length used, the rest cut off over the full width.
    Length,
    /// The least width used, the rest cut off over the full length.
    Width,
    /// The least length and width used, the rest cut off in steps.
    Both,
}

/// The settings of a nest.
#[derive(Clone, Debug)]
pub struct ShapeSettings {
    /// Gap kept between parts (millimetres).
    pub separation: f64,
    /// Margin kept at the sheet's edges (millimetres).
    pub frame: f64,
    /// Thickness of the material (millimetres).
    pub thickness: f64,
    /// Whether the material may be turned 90, 180 and 270 degrees against its grain.
    pub grain_turns: [bool; 3],
    /// The direction of the grain in degrees; `None` when it is not minded. Only whole degrees
    /// count: one that still has a fraction when written with six digits is taken as 0.
    pub grain: Option<f64>,
    /// How sheets are chosen.
    pub choice: SheetChoice,
    /// The corner sheets are filled from: 0 as the nester likes, else 1 to 4.
    pub corner: i32,
    /// The share of a sheet that must be used (0 to 1).
    pub desired_yield: f64,
    /// What the unused rest is kept for.
    pub remnant: Remnant,
    /// Sheets cut together.
    pub stack: i32,
    /// The least and most seconds spent on a sheet: no more orders and cost rules are tried
    /// once the most is reached. A most below the least has each order and rule tried on the
    /// whole job by itself first.
    pub run_time: (i32, i32),
}

/// A nest: a sheet and the parts on it.
#[derive(Clone, Debug, PartialEq)]
pub struct ShapeNest {
    /// The sheet it is on.
    pub sheet: usize,
    /// How many sheets are cut alike.
    pub copies: i32,
    /// The parts.
    pub parts: Vec<ShapePlaced>,
}

/// A part placed: mirrored about the y axis when it is, turned about its origin, then moved.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShapePlaced {
    /// The part.
    pub part: usize,
    /// Its place (millimetres).
    pub x: f64,
    /// See [`Self::x`].
    pub y: f64,
    /// Its turn in degrees, counter-clockwise.
    pub turn: f64,
    /// Whether it is mirrored.
    pub mirrored: bool,
}

/// Whole seconds since the first call.
fn seconds() -> i32 {
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    START
        .get_or_init(std::time::Instant::now)
        .elapsed()
        .as_secs()
        .try_into()
        .unwrap_or(i32::MAX)
}

/// Sheets counted for a stock without a limit.
const PLENTY: i32 = 999;

/// A grain angle as the nester takes it: written with six digits, half a digit rounded away
/// from zero, and read as a whole number. One with a fraction left, or written with an
/// exponent, is not; that is none.
fn whole_degrees(angle: f64) -> f64 {
    let written = format!("{:.40e}", angle.abs());
    let Some((digits, power)) = written.split_once('e') else {
        return 0.0;
    };
    let digits: Vec<u32> = digits.chars().filter_map(|c| c.to_digit(10)).collect();
    let (Ok(power), true) = (power.parse::<i32>(), digits.len() > 6) else {
        return 0.0;
    };
    let kept = digits[..6].iter().fold(0, |n, d| 10 * n + d) + u32::from(digits[6] > 4);
    let whole = match power {
        5 if kept < 1_000_000 => kept,
        0..5 => {
            let unit = 10_u32.pow(power.abs_diff(5));
            if !kept.is_multiple_of(unit) {
                return 0.0;
            }
            kept / unit
        }
        -1 if kept == 1_000_000 => 1,
        _ => return 0.0,
    };
    f64::from(whole).copysign(angle)
}

fn turns(v: [bool; 3]) -> i32 {
    v.iter()
        .enumerate()
        .map(|(k, on)| i32::from(*on) << k)
        .sum()
}

/// The nests of a job that ran, or why it could not be finished.
fn outcome(e: &mut Engine) -> Result<Vec<Nest>, String> {
    let nests = e.nests();
    if let Some(fault) = e.fault.take() {
        return Err(fault);
    }
    if e.ran_out_of_points() {
        return Err("an outline has too many points to nest".into());
    }
    Ok(nests)
}

/// Nests `parts` on `sheets`: every order of the parts and every cost rule is tried for each
/// sheet and the best result kept. Parts that find no room are left out.
///
/// # Errors
/// When there is nothing to nest or on, a part has no closed outline, or the nester runs out
/// of its working space.
pub fn nest_shapes(
    parts: &[ShapePart],
    sheets: &[ShapeSheet],
    settings: &ShapeSettings,
) -> Result<Vec<ShapeNest>, String> {
    if parts.is_empty() || sheets.is_empty() {
        return Err("nothing to nest".into());
    }
    let mut shapes: Vec<Vec<Vec<Vec<ShapeSegment>>>> = Vec::new();
    let mut kits = Vec::new();
    for p in parts {
        if p.contours.iter().all(Vec::is_empty) {
            return Err("a part has no outline".into());
        }
        let pieces = arranged(&p.contours);
        // Parts of one shape share its name, and with it the regions worked out for it.
        let shape = shapes.iter().position(|s| *s == pieces);
        let shape = shape.unwrap_or_else(|| {
            shapes.push(pieces.clone());
            shapes.len() - 1
        });
        kits.push(Kit {
            pieces,
            name: format!("shape {}", shape + 1),
            quantity: p.quantity,
            turn: p.turn as f32,
            deviation: 0.0,
            increment: 0.0,
            turns: turns(p.may_turn),
            priority: p.priority,
        });
    }
    let most = |f: fn(&ShapeSheet) -> f64| sheets.iter().map(f).fold(0.0, f64::max) as i32;
    let min_offcut = match settings.remnant {
        Remnant::Width => [most(|s| s.length), 1, 1],
        Remnant::Length => [1, most(|s| s.width), 1],
        Remnant::Any | Remnant::Both => [1; 3],
    };
    let sheets: Vec<Sheet> = sheets
        .iter()
        .map(|s| Sheet {
            length: s.length as f32,
            width: s.width as f32,
            quantity: if s.quantity < 0 { PLENTY } else { s.quantity },
            cost: s.cost as f32,
            trims: s.trims.map(|v| v as f32),
            edge: match (s.roll, settings.remnant) {
                (true, _) => 4,
                (false, Remnant::Both) => 2,
                (false, _) => 1,
            },
            pieces: arranged(&s.contours),
        })
        .collect();
    let options = Options {
        separation: settings.separation as f32,
        frame: settings.frame as f32,
        thickness: settings.thickness as f32,
        turns: turns(settings.grain_turns),
        grain_turn: whole_degrees(settings.grain.unwrap_or(0.0)) as f32,
        grain_control: settings.grain.is_some(),
        sheet_choice: match settings.choice {
            SheetChoice::AsListed => 1,
            SheetChoice::BestMix => 2,
            SheetChoice::BestSize => 3,
        },
        corner: settings.corner,
        sheet_use: (settings.desired_yield * 100.0) as i32,
        min_offcut,
        stack: settings.stack,
        min_time: settings.run_time.0,
        max_time: settings.run_time.1,
        ..Options::default()
    };
    let mut e = Engine::new();
    e.set_up(&kits, &sheets, &options);
    e.clock = Some(seconds);
    e.run_job();
    let nests = outcome(&mut e)?;
    Ok(nests
        .into_iter()
        .map(|n| ShapeNest {
            sheet: n.sheet,
            copies: n.copies,
            parts: n
                .picks
                .into_iter()
                .map(|p| ShapePlaced {
                    part: p.part,
                    x: f64::from(p.x),
                    y: f64::from(p.y),
                    turn: f64::from(p.turn),
                    mirrored: p.mirrored,
                })
                .collect(),
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn polygon(points: &[(f64, f64)]) -> Vec<ShapeSegment> {
        let n = points.len();
        (0..n)
            .map(|k| ShapeSegment::Line {
                from: points[k],
                to: points[(k + 1) % n],
            })
            .collect()
    }

    fn rectangle(l: f64, w: f64) -> Vec<ShapeSegment> {
        polygon(&[(0.0, 0.0), (l, 0.0), (l, w), (0.0, w)])
    }

    /// A polygon with `n` corners on a circle of radius `r`.
    fn round(n: u32, r: f64) -> Vec<ShapeSegment> {
        let at = |k: u32| {
            let a = std::f64::consts::TAU * f64::from(k) / f64::from(n);
            (r * a.cos(), r * a.sin())
        };
        polygon(&(0..n).map(at).collect::<Vec<_>>())
    }

    fn part(contour: Vec<ShapeSegment>, quantity: i32) -> ShapePart {
        ShapePart {
            contours: vec![contour],
            quantity,
            turn: 0.0,
            may_turn: [false; 3],
            priority: 1,
        }
    }

    fn sheet(l: f64, w: f64, quantity: i32) -> ShapeSheet {
        ShapeSheet {
            length: l,
            width: w,
            quantity,
            cost: 0.0,
            trims: [0.0; 4],
            roll: false,
            contours: Vec::new(),
        }
    }

    fn settings() -> ShapeSettings {
        ShapeSettings {
            separation: 2.0,
            frame: 2.0,
            thickness: 1.0,
            grain_turns: [true; 3],
            grain: None,
            choice: SheetChoice::AsListed,
            corner: 0,
            desired_yield: 0.0,
            remnant: Remnant::Any,
            stack: 1,
            run_time: (60, 300),
        }
    }

    fn copies(nests: &[ShapeNest]) -> i32 {
        nests
            .iter()
            .map(|n| n.copies * i32::try_from(n.parts.len()).expect("few parts"))
            .sum()
    }

    #[test]
    fn a_grain_angle_with_a_fraction_is_none() {
        for (grain, turn) in [
            (0.5, 0.0),
            (-30.25, 0.0),
            (90.0, 270.0),
            (89.999_999_99, 270.0),
        ] {
            let nests = nest_shapes(
                &[part(rectangle(50.0, 20.0), 1)],
                &[sheet(200.0, 200.0, 1)],
                &ShapeSettings {
                    grain: Some(grain),
                    ..settings()
                },
            )
            .expect("nests");
            let got = nests[0].parts[0].turn.rem_euclid(360.0);
            assert!((got - turn).abs() < 1e-3, "{grain}: {got}");
        }
    }

    #[test]
    fn grain_angles_are_written_with_six_digits() {
        for (angle, whole) in [
            (0.0, 0.0),
            (15.0, 15.0),
            (-90.0, -90.0),
            (0.5, 0.0),
            (359.999, 0.0),
            (359.999_999, 360.0),
            (0.999_999_9, 1.0),
            (100_000.5, 100_001.0),
            (100_001.499, 100_001.0),
            (999_999.5, 0.0),
            (1e6, 0.0),
            (1e-9, 0.0),
            (f64::NAN, 0.0),
        ] {
            assert_eq!(whole_degrees(angle), whole, "{angle}");
        }
    }

    #[test]
    fn sheets_below_none_never_run_out() {
        let parts = [part(rectangle(80.0, 80.0), 3)];
        let nests = nest_shapes(&parts, &[sheet(100.0, 100.0, -1)], &settings()).expect("nests");
        assert_eq!(copies(&nests), 3);
    }

    #[test]
    fn copies_count_in_sixteen_bits() {
        let nests = |quantity: i32| {
            let parts = [
                part(rectangle(80.0, 80.0), quantity),
                part(rectangle(70.0, 70.0), i32::MAX),
                part(rectangle(60.0, 60.0), i32::MAX),
            ];
            let sheets = [sheet(100.0, 100.0, 5)];
            copies(&nest_shapes(&parts, &sheets, &settings()).expect("nests"))
        };
        assert_eq!(nests(65_537), 1);
        assert_eq!(nests(2), 2);
    }

    #[test]
    fn a_job_may_hold_more_points_than_sixteen_bits_count() {
        let parts: Vec<ShapePart> = (0..34)
            .map(|k| part(round(1023, 40.0 + 0.01 * f64::from(k)), 1))
            .collect();
        let one = ShapeSettings {
            run_time: (0, 1),
            ..settings()
        };
        let nests = nest_shapes(&parts, &[sheet(90.0, 90.0, 2)], &one).expect("nests");
        assert_eq!(copies(&nests), 2);
    }

    #[test]
    fn a_job_that_ran_out_of_points_is_an_error() {
        let mut e = Engine::new();
        let kit = Kit {
            pieces: arranged(&[rectangle(50.0, 20.0)]),
            name: "shape 1".into(),
            quantity: 1,
            turn: 0.0,
            deviation: 0.0,
            increment: 0.0,
            turns: 0,
            priority: 1,
        };
        let stock = Sheet {
            length: 200.0,
            width: 200.0,
            quantity: 1,
            cost: 0.0,
            trims: [0.0; 4],
            edge: 1,
            pieces: Vec::new(),
        };
        e.set_up(&[kit], &[stock], &Options::default());
        e.run_job();
        assert_eq!(outcome(&mut e).expect("nests").len(), 1);
        e.set_i(crate::arrange::shapenest::engine::layout::POINT_OVERFLOW, 1);
        assert!(outcome(&mut e).is_err());
    }

    #[test]
    #[ignore = "half a minute"]
    fn an_outline_too_long_to_nest_is_an_error() {
        // Two of them placed side by side merge into one outline.
        let nests = |points: u32| {
            // Teeth all round keep the merged outline long.
            let mut comb = Vec::new();
            for k in 0..points {
                let a = std::f64::consts::TAU * f64::from(k) / f64::from(points);
                let r = if k % 2 == 0 { 100.0 } else { 80.0 };
                comb.push((r * a.cos(), r * a.sin()));
            }
            let parts = [part(polygon(&comb), 2)];
            let quick = ShapeSettings {
                run_time: (0, 1),
                ..settings()
            };
            nest_shapes(&parts, &[sheet(2000.0, 206.0, 1)], &quick)
        };
        assert_eq!(copies(&nests(40).expect("nests")), 2);
        let long = nests(300);
        assert!(long.is_err(), "{:?}", long.map(|n| copies(&n)));
    }

    #[test]
    fn every_order_and_rule_is_tried_alone_when_the_times_are_swapped() {
        let parts = [
            part(rectangle(70.0, 30.0), 5),
            part(rectangle(40.0, 45.0), 6),
        ];
        let sheets = [sheet(160.0, 120.0, 9)];
        let nests = |run_time| {
            let s = ShapeSettings {
                run_time,
                ..settings()
            };
            nest_shapes(&parts, &sheets, &s).expect("nests")
        };
        let (plain, swapped) = (nests((60, 300)), nests((300, 60)));
        assert_eq!(copies(&swapped), 11);
        assert!(swapped.len() <= plain.len());
    }
}
