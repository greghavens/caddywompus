//! Nesting parts of any shape on sheets.

use super::engine::Engine;
use super::engine::job::{Kit, Options, Sheet};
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
    /// How many there are.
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
    /// The direction of the grain in degrees; `None` when it is not minded.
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
    /// once the most is reached.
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

fn turns(v: [bool; 3]) -> i32 {
    v.iter()
        .enumerate()
        .map(|(k, on)| i32::from(*on) << k)
        .sum()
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
            quantity: s.quantity,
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
        grain_turn: settings.grain.unwrap_or(0.0) as f32,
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
    if let Some(fault) = e.fault.take() {
        return Err(fault);
    }
    Ok(e.nests()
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
