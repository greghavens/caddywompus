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
#[derive(Clone, Copy, Debug)]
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
    let sheets: Vec<Sheet> = sheets
        .iter()
        .map(|s| Sheet {
            length: s.length as f32,
            width: s.width as f32,
            quantity: s.quantity,
            cost: s.cost as f32,
            trims: s.trims.map(|v| v as f32),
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
        ..Options::default()
    };
    let mut e = Engine::new();
    e.set_up(&kits, &sheets, &options);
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
