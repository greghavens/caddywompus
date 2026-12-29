//! Drawing sketches and sketch symbols (spec §17).
//!
//! Sketch coordinates are in the drawing length unit (millimetres on ISO drawings, inches on
//! ASME drawings) and are used as given; symbol geometry is relative to the symbol origin.

use cw_math::Point2;
use serde::{Deserialize, Serialize};

use crate::datafile::DataFile;
use crate::drawing::{Drawing, EntityId, SheetId};
use crate::error::{DrawingError, DrawingResult, EngineStatus, check_status, rejected_index};
use crate::geometry2d::{ViewGeometry, circle_through};
use crate::title_block::ILLEGAL_NAME_CHARACTERS;
use crate::units::drawing_length_unit_mm;

/// Kinds of sketch geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SketchGeometryKind {
    /// Connected line chains.
    Line,
    /// Axis-aligned rectangles.
    Rectangle,
    /// Circles.
    Circle,
    /// Three-point arcs.
    Arc,
    /// Ellipses.
    Ellipse,
    /// Splines.
    Spline,
}

/// One sketch entity, in the drawing length unit.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum SketchEntity {
    /// A connected chain through the points.
    Line {
        /// Chain points.
        #[serde(with = "crate::serde_util::vec_p2")]
        points: Vec<Point2>,
    },
    /// A rectangle from two opposite corners.
    Rectangle {
        /// First corner.
        #[serde(with = "crate::serde_util::p2")]
        corner_one: Point2,
        /// Opposite corner.
        #[serde(with = "crate::serde_util::p2")]
        corner_two: Point2,
    },
    /// A circle.
    Circle {
        /// Centre.
        #[serde(with = "crate::serde_util::p2")]
        center: Point2,
        /// Radius.
        radius: f64,
    },
    /// An arc through three points.
    Arc {
        /// Start.
        #[serde(with = "crate::serde_util::p2")]
        start: Point2,
        /// A point between start and end.
        #[serde(with = "crate::serde_util::p2")]
        through: Point2,
        /// End.
        #[serde(with = "crate::serde_util::p2")]
        end: Point2,
    },
    /// An ellipse.
    Ellipse {
        /// Centre.
        #[serde(with = "crate::serde_util::p2")]
        center: Point2,
        /// End of the major semi-axis.
        #[serde(with = "crate::serde_util::p2")]
        major_axis_point: Point2,
        /// A point whose distance from the major axis line gives the minor semi-axis.
        #[serde(with = "crate::serde_util::p2")]
        point: Point2,
    },
    /// A spline: its curve, kept as it was given (a periodic one in its compact form).
    Spline {
        /// The curve.
        nurbs: crate::geometry2d::PlaneNurbs,
    },
}

/// The segments a sketch spline is drawn with, evenly spaced in its parameter, as a view's
/// spline edge is.
const SPLINE_SEGMENTS: usize = 64;

impl SketchEntity {
    /// The kind.
    #[must_use]
    pub fn kind(&self) -> SketchGeometryKind {
        match self {
            SketchEntity::Line { .. } => SketchGeometryKind::Line,
            SketchEntity::Rectangle { .. } => SketchGeometryKind::Rectangle,
            SketchEntity::Circle { .. } => SketchGeometryKind::Circle,
            SketchEntity::Arc { .. } => SketchGeometryKind::Arc,
            SketchEntity::Ellipse { .. } => SketchGeometryKind::Ellipse,
            SketchEntity::Spline { .. } => SketchGeometryKind::Spline,
        }
    }

    /// The entity as geometry in paper millimetres, scaled by `unit_mm` and moved by
    /// `origin` (paper mm).
    #[must_use]
    pub fn geometry(&self, unit_mm: f64, origin: Point2) -> Option<ViewGeometry> {
        let p = |q: Point2| origin + q.as_vector() * unit_mm;
        Some(match self {
            SketchEntity::Line { points } => {
                if points.len() == 2 {
                    ViewGeometry::Line {
                        start: p(points[0]),
                        end: p(points[1]),
                    }
                } else {
                    ViewGeometry::Polyline {
                        points: points.iter().map(|q| p(*q)).collect(),
                    }
                }
            }
            SketchEntity::Rectangle {
                corner_one,
                corner_two,
            } => {
                let (a, b) = (p(*corner_one), p(*corner_two));
                ViewGeometry::Polyline {
                    points: vec![a, Point2::new(b.x, a.y), b, Point2::new(a.x, b.y), a],
                }
            }
            SketchEntity::Circle { center, radius } => ViewGeometry::Circle {
                center: p(*center),
                radius: radius * unit_mm,
            },
            SketchEntity::Arc {
                start,
                through,
                end,
            } => {
                let (a, m, b) = (p(*start), p(*through), p(*end));
                let (c, r) = circle_through(a, m, b)?;
                let ang = |q: Point2| (q.y - c.y).atan2(q.x - c.x);
                let (sa, ma, ea) = (ang(a), ang(m), ang(b));
                let tau = std::f64::consts::TAU;
                // Counter-clockwise from start to end must pass the middle point; else swap.
                let ccw_end = sa + (ea - sa).rem_euclid(tau);
                let ccw_mid = sa + (ma - sa).rem_euclid(tau);
                let (s, e) = if ccw_mid <= ccw_end {
                    (sa, ccw_end)
                } else {
                    (ea, ea + (sa - ea).rem_euclid(tau))
                };
                ViewGeometry::Arc {
                    center: c,
                    radius: r,
                    start_angle: s,
                    end_angle: e,
                }
            }
            SketchEntity::Ellipse {
                center,
                major_axis_point,
                point,
            } => {
                let c = p(*center);
                let major = p(*major_axis_point) - c;
                let len = major.length();
                if len <= 0.0 {
                    return None;
                }
                let dir = major / len;
                let q = p(*point) - c;
                let minor = (q.x * dir.y - q.y * dir.x).abs();
                if minor <= 0.0 {
                    return None;
                }
                let (major, ratio) = if minor > len {
                    (dir.perp() * minor, len / minor)
                } else {
                    (major, minor / len)
                };
                ViewGeometry::Ellipse {
                    center: c,
                    major,
                    ratio,
                    start: 0.0,
                    end: std::f64::consts::TAU,
                }
            }
            SketchEntity::Spline { nurbs } => {
                let n = nurbs.mapped(p);
                let c = n.curve()?;
                let r = c.parameter_range();
                if r.start.is_nan() || r.end.is_nan() || r.end <= r.start {
                    return None;
                }
                let points: Vec<Point2> = (0..=SPLINE_SEGMENTS)
                    .map(|i| {
                        let t = r.start + (r.end - r.start) * i as f64 / SPLINE_SEGMENTS as f64;
                        let q = c.eval_at(t, 0)[0];
                        Point2::new(q[0], q[1])
                    })
                    .collect();
                if !points.iter().all(|q| q.x.is_finite() && q.y.is_finite()) {
                    return None;
                }
                ViewGeometry::Spline {
                    points,
                    center: None,
                    fit: None,
                    nurbs: Some(Box::new(n)),
                }
            }
        })
    }
}

/// The base of default sketch-symbol names.
pub const DEFAULT_SYMBOL_NAME: &str = "Sketch Symbol";

/// The longest sketch-symbol name the symbol store keeps (characters).
pub const MAX_SYMBOL_NAME_CHARS: usize = 132;

/// `base` when `used` says it is free, otherwise `base(<n>)` with the smallest free `n >= 1`.
fn free_name(base: &str, used: impl Fn(&str) -> bool) -> String {
    if !used(base) {
        return base.to_string();
    }
    (1..)
        .map(|n| format!("{base}({n})"))
        .find(|c| !used(c))
        .unwrap_or_default()
}

impl SketchEntity {
    /// The entity with every coordinate and length multiplied by `factor`.
    #[must_use]
    pub fn scaled(&self, factor: f64) -> SketchEntity {
        let p = |q: &Point2| Point2::ORIGIN + q.as_vector() * factor;
        match self {
            SketchEntity::Line { points } => SketchEntity::Line {
                points: points.iter().map(p).collect(),
            },
            SketchEntity::Rectangle {
                corner_one,
                corner_two,
            } => SketchEntity::Rectangle {
                corner_one: p(corner_one),
                corner_two: p(corner_two),
            },
            SketchEntity::Circle { center, radius } => SketchEntity::Circle {
                center: p(center),
                radius: radius * factor,
            },
            SketchEntity::Arc {
                start,
                through,
                end,
            } => SketchEntity::Arc {
                start: p(start),
                through: p(through),
                end: p(end),
            },
            SketchEntity::Ellipse {
                center,
                major_axis_point,
                point,
            } => SketchEntity::Ellipse {
                center: p(center),
                major_axis_point: p(major_axis_point),
                point: p(point),
            },
            SketchEntity::Spline { nurbs } => SketchEntity::Spline {
                nurbs: nurbs.mapped(|q| p(&q)),
            },
        }
    }
}

/// A drawing sketch on a sheet.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DrawingSketch {
    pub(crate) name: String,
    pub(crate) entities: Vec<SketchEntity>,
}

impl DrawingSketch {
    /// The name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The entities in creation order.
    #[must_use]
    pub fn entities(&self) -> &[SketchEntity] {
        &self.entities
    }
}

/// A sketch symbol definition (drawing level).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SketchSymbol {
    pub(crate) name: String,
    pub(crate) entities: Vec<SketchEntity>,
}

impl SketchSymbol {
    /// The name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The entities, relative to the symbol origin.
    #[must_use]
    pub fn entities(&self) -> &[SketchEntity] {
        &self.entities
    }
}

/// A placed sketch symbol.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SketchSymbolInstance {
    pub(crate) id: EntityId,
    pub(crate) symbol: String,
    /// Insertion point (paper mm).
    #[serde(with = "crate::serde_util::p2")]
    pub(crate) position: Point2,
}

impl SketchSymbolInstance {
    /// The symbol name.
    #[must_use]
    pub fn symbol(&self) -> &str {
        &self.symbol
    }
}

/// Owner of sketch geometry: a sheet's sketch or a drawing-level symbol.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SketchOwner {
    /// A sketch, by sheet and name.
    Sketch(SheetId, String),
    /// A sketch symbol, by name.
    Symbol(String),
}

fn check_point_count(points: &[Point2]) -> DrawingResult<()> {
    if points.len() < 2 {
        return Err(DrawingError::bad_call("a line needs at least two points"));
    }
    Ok(())
}

impl Drawing {
    /// The sketches of a sheet.
    pub fn sketches(&self, sheet: SheetId) -> DrawingResult<&[DrawingSketch]> {
        Ok(&self.sheet(sheet)?.content.sketches)
    }

    /// Number of sketches on a sheet.
    pub fn sketch_count(&self, sheet: SheetId) -> DrawingResult<usize> {
        Ok(self.sketches(sheet)?.len())
    }

    /// The name of the sketch at an index.
    pub fn sketch_item(&self, sheet: SheetId, index: usize) -> DrawingResult<String> {
        self.sketches(sheet)?
            .get(index)
            .map(|s| s.name.clone())
            .ok_or_else(rejected_index)
    }

    /// A sketch by exact (case-sensitive) name.
    pub fn sketch_by_name(
        &self,
        sheet: SheetId,
        name: &str,
    ) -> DrawingResult<Option<&DrawingSketch>> {
        Ok(self.sketches(sheet)?.iter().find(|s| s.name == name))
    }

    /// The number and name the next default sketch name takes: the drawing's sketch counter
    /// plus one, moved on past every number whose `Sketch<n>` is already used by a sketch on
    /// any sheet (exact comparison).
    fn next_sketch_number(&self) -> (u64, String) {
        let mut n = self.sketch_counter;
        loop {
            n += 1;
            let candidate = format!("Sketch{n}");
            let used = self
                .sheets
                .iter()
                .any(|s| s.content.sketches.iter().any(|k| k.name == candidate));
            if !used {
                return (n, candidate);
            }
        }
    }

    /// The name a new sketch with no given name takes. The counter behind it is kept with
    /// the drawing and never goes back, so numbers of deleted sketches are not reused.
    pub fn next_sketch_name(&self, sheet: SheetId) -> DrawingResult<String> {
        self.sheet(sheet)?;
        Ok(self.next_sketch_number().1)
    }

    /// Adds a sketch. An empty name takes [`next_sketch_name`](Self::next_sketch_name); a
    /// given name that already names a sketch of the sheet (exact match) is refused.
    pub fn add_sketch(&mut self, sheet: SheetId, name: &str) -> DrawingResult<String> {
        self.sheet(sheet)?;
        let name = if name.is_empty() {
            let (n, name) = self.next_sketch_number();
            self.sketch_counter = n;
            name
        } else {
            name.to_string()
        };
        if self.sketch_by_name(sheet, &name)?.is_some() {
            return Err(DrawingError::bad_call(
                "a sketch with this name already exists",
            ));
        }
        self.sheet_mut(sheet)?.content.sketches.push(DrawingSketch {
            name: name.clone(),
            entities: Vec::new(),
        });
        Ok(name)
    }

    /// Deletes a sketch.
    pub fn delete_sketch(&mut self, sheet: SheetId, name: &str) -> DrawingResult<bool> {
        let s = self.sheet_mut(sheet)?;
        let Some(i) = s.content.sketches.iter().position(|k| k.name == name) else {
            return Err(DrawingError::deleted());
        };
        s.content.sketches.remove(i);
        Ok(true)
    }

    fn owner_entities(&mut self, owner: &SketchOwner) -> DrawingResult<&mut Vec<SketchEntity>> {
        match owner {
            SketchOwner::Sketch(sheet, name) => self
                .sheet_mut(*sheet)?
                .content
                .sketches
                .iter_mut()
                .find(|s| &s.name == name)
                .map(|s| &mut s.entities)
                .ok_or_else(DrawingError::deleted),
            SketchOwner::Symbol(name) => self
                .sketch_symbols
                .iter_mut()
                .find(|s| &s.name == name)
                .map(|s| &mut s.entities)
                .ok_or_else(DrawingError::deleted),
        }
    }

    fn owner_entities_ref(&self, owner: &SketchOwner) -> DrawingResult<&[SketchEntity]> {
        match owner {
            SketchOwner::Sketch(sheet, name) => self
                .sketch_by_name(*sheet, name)?
                .map(|s| s.entities.as_slice())
                .ok_or_else(DrawingError::deleted),
            SketchOwner::Symbol(name) => self
                .sketch_symbols
                .iter()
                .find(|s| &s.name == name)
                .map(|s| s.entities.as_slice())
                .ok_or_else(DrawingError::deleted),
        }
    }

    /// Number of entities of one kind.
    pub fn sketch_geometry_count(
        &self,
        owner: &SketchOwner,
        kind: SketchGeometryKind,
    ) -> DrawingResult<usize> {
        Ok(self
            .owner_entities_ref(owner)?
            .iter()
            .filter(|e| e.kind() == kind)
            .count())
    }

    /// The entity of one kind at an index.
    pub fn sketch_geometry_item(
        &self,
        owner: &SketchOwner,
        kind: SketchGeometryKind,
        index: usize,
    ) -> DrawingResult<&SketchEntity> {
        self.owner_entities_ref(owner)?
            .iter()
            .filter(|e| e.kind() == kind)
            .nth(index)
            .ok_or_else(rejected_index)
    }

    fn push_entity(&mut self, owner: &SketchOwner, e: SketchEntity) -> DrawingResult<()> {
        self.owner_entities(owner)?.push(e);
        Ok(())
    }

    /// Adds a connected line chain (at least two points).
    pub fn add_sketch_lines(
        &mut self,
        owner: &SketchOwner,
        points: &[Point2],
    ) -> DrawingResult<()> {
        check_point_count(points)?;
        self.push_entity(
            owner,
            SketchEntity::Line {
                points: points.to_vec(),
            },
        )
    }

    /// Adds a rectangle from two opposite corners; equal X or equal Y (exactly) is refused.
    pub fn add_sketch_rectangle(
        &mut self,
        owner: &SketchOwner,
        one: Point2,
        two: Point2,
    ) -> DrawingResult<()> {
        #[allow(clippy::float_cmp)]
        if one.x == two.x || one.y == two.y {
            return Err(DrawingError::bad_call(
                "the rectangle corners have an equal X or an equal Y coordinate",
            ));
        }
        self.push_entity(
            owner,
            SketchEntity::Rectangle {
                corner_one: one,
                corner_two: two,
            },
        )
    }

    /// Adds a circle; the radius must be positive.
    pub fn add_sketch_circle(
        &mut self,
        owner: &SketchOwner,
        center: Point2,
        radius: f64,
    ) -> DrawingResult<()> {
        if radius <= 0.0 {
            return Err(DrawingError::bad_call("the circle radius must be positive"));
        }
        self.push_entity(owner, SketchEntity::Circle { center, radius })
    }

    /// Adds an arc through three points; collinear points fail.
    pub fn add_sketch_arc(
        &mut self,
        owner: &SketchOwner,
        start: Point2,
        through: Point2,
        end: Point2,
    ) -> DrawingResult<()> {
        if circle_through(start, through, end).is_none() {
            return Err(DrawingError::bad_call("the arc could not be created"));
        }
        self.push_entity(
            owner,
            SketchEntity::Arc {
                start,
                through,
                end,
            },
        )
    }

    /// Adds a spline given by its curve (a periodic one in its compact form, as the CAD
    /// geometry library stores it); a curve that cannot be evaluated, or whose points are
    /// not finite, fails.
    pub fn add_sketch_spline(
        &mut self,
        owner: &SketchOwner,
        nurbs: crate::geometry2d::PlaneNurbs,
    ) -> DrawingResult<()> {
        let e = SketchEntity::Spline { nurbs };
        if e.geometry(1.0, Point2::ORIGIN).is_none() {
            return Err(DrawingError::bad_call("the spline could not be created"));
        }
        self.push_entity(owner, e)
    }

    /// Adds an ellipse; a degenerate one fails.
    pub fn add_sketch_ellipse(
        &mut self,
        owner: &SketchOwner,
        center: Point2,
        major_axis_point: Point2,
        point: Point2,
    ) -> DrawingResult<()> {
        let e = SketchEntity::Ellipse {
            center,
            major_axis_point,
            point,
        };
        if e.geometry(1.0, Point2::ORIGIN).is_none() {
            return Err(DrawingError::bad_call("the ellipse could not be created"));
        }
        self.push_entity(owner, e)
    }

    /// The sketch symbol definitions.
    #[must_use]
    pub fn sketch_symbols(&self) -> &[SketchSymbol] {
        &self.sketch_symbols
    }

    /// A sketch symbol by exact name; an empty name is an error.
    pub fn sketch_symbol_by_name(&self, name: &str) -> DrawingResult<Option<&SketchSymbol>> {
        if name.is_empty() {
            return Err(DrawingError::bad_call("the sketch symbol name is empty"));
        }
        Ok(self.sketch_symbols.iter().find(|s| s.name == name))
    }

    /// Name checks of a new or renamed symbol, in order: an exact duplicate, a character
    /// that is not allowed, then what the symbol store refuses: names longer than
    /// [`MAX_SYMBOL_NAME_CHARS`] and names equal to another symbol's ignoring letter case
    /// (the store compares case-insensitively).
    fn check_symbol_name(&self, name: &str, ignore: Option<&str>, op: &str) -> DrawingResult<()> {
        let others = || {
            self.sketch_symbols
                .iter()
                .filter(move |s| Some(s.name.as_str()) != ignore)
        };
        if others().any(|s| s.name == name) {
            return Err(DrawingError::bad_call(
                "a sketch symbol with this name already exists",
            ));
        }
        if name
            .chars()
            .any(|c| ILLEGAL_NAME_CHARACTERS.contains(&c) || c == '\r' || c == '\n')
        {
            return Err(DrawingError::bad_call(
                "the sketch symbol name contains a character that is not allowed",
            ));
        }
        if name.chars().count() > MAX_SYMBOL_NAME_CHARS
            || others().any(|s| s.name.to_lowercase() == name.to_lowercase())
        {
            return check_status(EngineStatus::Failed, op);
        }
        Ok(())
    }

    /// The default name of a new sketch symbol: `Sketch Symbol` when free, otherwise
    /// `Sketch Symbol(<n>)` with the smallest free `n >= 1` (exact comparison).
    #[must_use]
    pub fn next_sketch_symbol_name(&self) -> String {
        free_name(DEFAULT_SYMBOL_NAME, |c| {
            self.sketch_symbols.iter().any(|s| s.name == c)
        })
    }

    /// Adds an empty sketch symbol definition. An empty name takes
    /// [`next_sketch_symbol_name`](Self::next_sketch_symbol_name).
    pub fn add_sketch_symbol(&mut self, name: &str) -> DrawingResult<String> {
        let name = if name.is_empty() {
            self.next_sketch_symbol_name()
        } else {
            name.to_string()
        };
        self.check_symbol_name(&name, None, "sketch symbol creation")?;
        self.sketch_symbols.push(SketchSymbol {
            name: name.clone(),
            entities: Vec::new(),
        });
        Ok(name)
    }

    /// Renames a sketch symbol; placed instances follow. The current name returns true at
    /// once.
    pub fn rename_sketch_symbol(&mut self, name: &str, new_name: &str) -> DrawingResult<bool> {
        if new_name.is_empty() {
            return Err(DrawingError::bad_call("the sketch symbol name is empty"));
        }
        if !self.sketch_symbols.iter().any(|s| s.name == name) {
            return Err(DrawingError::bad_call("the sketch symbol does not exist"));
        }
        if name == new_name {
            return Ok(true);
        }
        self.check_symbol_name(new_name, Some(name), "sketch symbol rename")?;
        for s in &mut self.sketch_symbols {
            if s.name == name {
                s.name = new_name.to_string();
            }
        }
        for sheet in &mut self.sheets {
            for i in &mut sheet.content.symbol_instances {
                if i.symbol == name {
                    i.symbol = new_name.to_string();
                }
            }
        }
        Ok(true)
    }

    /// Imports every sketch symbol of a local drawing or template file, in the source's
    /// order. A name already used here (ignoring letter case) is imported as
    /// `<name>(<n>)` with the smallest free `n >= 1`. Geometry of a source with the other
    /// drawing length unit (mm against inch) is converted. A source without symbols is an
    /// error. Returns the names the new symbols got, in import order.
    pub fn import_sketch_symbols(&mut self, file: &DataFile) -> DrawingResult<Vec<String>> {
        let source = match file.file_extension().as_str() {
            "f2t" => crate::persistence::open_source_file(file, "f2t")?,
            _ => crate::persistence::open_source_file(file, "f2d")?,
        };
        if source.sketch_symbols.is_empty() {
            return check_status(EngineStatus::Failed, "sketch symbol import").map(|()| Vec::new());
        }
        let factor =
            drawing_length_unit_mm(source.standard()) / drawing_length_unit_mm(self.standard());
        let mut names = Vec::new();
        for s in source.sketch_symbols {
            let taken = |c: &str| {
                self.sketch_symbols
                    .iter()
                    .any(|x| x.name.to_lowercase() == c.to_lowercase())
            };
            let name = if taken(&s.name) {
                (1..)
                    .map(|n| format!("{}({n})", s.name))
                    .find(|c| !taken(c))
                    .unwrap_or_default()
            } else {
                s.name.clone()
            };
            let entities = s.entities.iter().map(|e| e.scaled(factor)).collect();
            names.push(name.clone());
            self.sketch_symbols.push(SketchSymbol { name, entities });
        }
        Ok(names)
    }

    /// Places a sketch symbol on a sheet; the position is in the drawing length unit.
    pub fn insert_sketch_symbol(
        &mut self,
        sheet: SheetId,
        symbol: &str,
        position: Point2,
    ) -> DrawingResult<bool> {
        if symbol.is_empty() {
            return Err(DrawingError::bad_call("the sketch symbol name is empty"));
        }
        self.sheet(sheet)?;
        if !self.sketch_symbols.iter().any(|s| s.name == symbol) {
            return Err(DrawingError::bad_call(
                "the sketch symbol does not belong to this drawing",
            ));
        }
        let unit = drawing_length_unit_mm(self.standard());
        let id = EntityId(self.next());
        self.sheet_mut(sheet)?
            .content
            .symbol_instances
            .push(SketchSymbolInstance {
                id,
                symbol: symbol.to_string(),
                position: Point2::ORIGIN + position.as_vector() * unit,
            });
        Ok(true)
    }

    /// The placed geometry (paper mm) of every sketch and symbol instance on a sheet.
    /// The sheet's sketch geometry by layer: each sketch on a layer named like the sketch,
    /// then the placed sketch symbols, each symbol on its own layer
    /// ([`sketch_symbol_layer`]).
    pub(crate) fn sheet_sketch_geometry(
        &self,
        sheet: SheetId,
    ) -> DrawingResult<Vec<(String, Vec<ViewGeometry>)>> {
        let s = self.sheet(sheet)?;
        let unit = drawing_length_unit_mm(self.standard());
        let mut out: Vec<(String, Vec<ViewGeometry>)> = Vec::new();
        for k in &s.content.sketches {
            out.push((
                k.name.clone(),
                k.entities
                    .iter()
                    .filter_map(|e| e.geometry(unit, Point2::ORIGIN))
                    .collect(),
            ));
        }
        // Placed sketch symbols: each symbol's instances on the layer named after it.
        for i in &s.content.symbol_instances {
            if let Some(def) = self.sketch_symbols.iter().find(|d| d.name == i.symbol) {
                let layer = sketch_symbol_layer(&def.name);
                let geometry = def
                    .entities
                    .iter()
                    .filter_map(|e| e.geometry(unit, i.position));
                match out.iter_mut().find(|(n, _)| *n == layer) {
                    Some((_, g)) => g.extend(geometry),
                    None => out.push((layer, geometry.collect())),
                }
            }
        }
        Ok(out)
    }
}

/// The layer (and block) name of a sketch symbol's placed instances.
#[must_use]
pub fn sketch_symbol_layer(symbol: &str) -> String {
    format!("FD_SKETCH_SYMBOL_{symbol}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes};

    #[test]
    fn sketches_are_named_exactly_and_hold_geometry() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        assert_eq!(d.add_sketch(s, "").unwrap(), "Sketch1");
        assert_eq!(d.add_sketch(s, "").unwrap(), "Sketch2");
        assert!(d.add_sketch(s, "Sketch1").is_err());
        d.add_sketch(s, "sketch1").unwrap();
        assert!(d.sketch_by_name(s, "SKETCH1").unwrap().is_none());
        let o = SketchOwner::Sketch(s, "Sketch1".into());
        assert!(d.add_sketch_lines(&o, &[Point2::new(0.0, 0.0)]).is_err());
        d.add_sketch_lines(
            &o,
            &[
                Point2::new(0.0, 0.0),
                Point2::new(10.0, 0.0),
                Point2::new(10.0, 5.0),
            ],
        )
        .unwrap();
        assert!(
            d.add_sketch_rectangle(&o, Point2::new(1.0, 1.0), Point2::new(1.0, 4.0))
                .is_err()
        );
        d.add_sketch_rectangle(&o, Point2::new(1.0, 1.0), Point2::new(3.0, 4.0))
            .unwrap();
        assert!(d.add_sketch_circle(&o, Point2::new(0.0, 0.0), 0.0).is_err());
        d.add_sketch_circle(&o, Point2::new(0.0, 0.0), 2.0).unwrap();
        assert!(
            d.add_sketch_arc(
                &o,
                Point2::new(0.0, 0.0),
                Point2::new(1.0, 0.0),
                Point2::new(2.0, 0.0)
            )
            .is_err()
        );
        d.add_sketch_arc(
            &o,
            Point2::new(1.0, 0.0),
            Point2::new(0.0, 1.0),
            Point2::new(-1.0, 0.0),
        )
        .unwrap();
        d.add_sketch_ellipse(
            &o,
            Point2::new(0.0, 0.0),
            Point2::new(4.0, 0.0),
            Point2::new(1.0, 2.0),
        )
        .unwrap();
        assert_eq!(
            d.sketch_geometry_count(&o, SketchGeometryKind::Line)
                .unwrap(),
            1
        );
        assert!(
            d.sketch_geometry_item(&o, SketchGeometryKind::Circle, 1)
                .is_err()
        );
        let g: Vec<ViewGeometry> = d
            .sheet_sketch_geometry(s)
            .unwrap()
            .into_iter()
            .flat_map(|(_, g)| g)
            .collect();
        assert_eq!(g.len(), 5);
        let ViewGeometry::Arc {
            start_angle,
            end_angle,
            radius,
            ..
        } = g[3]
        else {
            panic!()
        };
        assert!((radius - 1.0).abs() < 1e-12);
        assert!(start_angle.abs() < 1e-12 && (end_angle - std::f64::consts::PI).abs() < 1e-12);
        let ViewGeometry::Ellipse { ratio, .. } = g[4] else {
            panic!()
        };
        assert!((ratio - 0.5).abs() < 1e-12);
        assert!(d.delete_sketch(s, "Sketch2").unwrap());
        assert_eq!(d.sketch_count(s).unwrap(), 2);
    }

    /// A sketch spline keeps its curve, is drawn through points on it (a periodic one in
    /// its compact form round to its start), scales with the drawing, survives saving, and
    /// a curve that cannot be evaluated is refused.
    #[test]
    fn sketch_splines_keep_their_curve() {
        use crate::geometry2d::PlaneNurbs;
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        d.add_sketch(s, "").unwrap();
        let o = SketchOwner::Sketch(s, "Sketch1".into());
        let square = PlaneNurbs {
            degree: 3,
            knots: vec![0.0, 1.0, 2.0, 3.0, 4.0],
            control_points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(10.0, 0.0),
                Point2::new(10.0, 10.0),
                Point2::new(0.0, 10.0),
            ],
            weights: Vec::new(),
            periodic: true,
            entity: None,
        };
        d.add_sketch_spline(&o, square.clone()).unwrap();
        let e = d.sketches(s).unwrap()[0].entities()[0].clone();
        assert_eq!(e.kind(), SketchGeometryKind::Spline);
        let Some(ViewGeometry::Spline {
            points,
            center: None,
            fit: None,
            nurbs: Some(n),
        }) = e.geometry(2.0, Point2::new(100.0, 50.0))
        else {
            panic!("{e:?}");
        };
        assert_eq!(points.len(), SPLINE_SEGMENTS + 1);
        assert!(points[0].distance_to(points[SPLINE_SEGMENTS]) < 1e-9);
        assert_eq!(n.control_points[1], Point2::new(120.0, 50.0));
        assert_eq!(n.knots, square.knots);
        assert!(n.periodic);
        let SketchEntity::Spline { nurbs } = e.scaled(0.5) else {
            panic!()
        };
        assert_eq!(nurbs.control_points[2], Point2::new(5.0, 5.0));
        let saved = d.to_bytes(crate::persistence::FileKind::Drawing).unwrap();
        let (back, _) = Drawing::from_bytes(&saved).unwrap();
        assert_eq!(back.sketches(s).unwrap()[0].entities(), [e]);
        let broken = PlaneNurbs {
            knots: vec![0.0, 1.0],
            ..square.clone()
        };
        assert!(d.add_sketch_spline(&o, broken).is_err());
        // a curve that evaluates, but not to finite points
        let mut unbounded = square.clone();
        unbounded.control_points[1] = Point2::new(f64::INFINITY, 0.0);
        assert!(unbounded.curve().is_some());
        assert!(d.add_sketch_spline(&o, unbounded).is_err());
        assert_eq!(d.sketches(s).unwrap()[0].entities().len(), 1);
    }

    #[test]
    fn sketch_symbols_rename_and_insert_in_drawing_units() {
        let mut d = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let s = d.active_sheet();
        assert_eq!(d.add_sketch_symbol("").unwrap(), "Sketch Symbol");
        assert_eq!(d.add_sketch_symbol("").unwrap(), "Sketch Symbol(1)");
        d.rename_sketch_symbol("Sketch Symbol(1)", "Sketch Symbol1")
            .unwrap();
        assert!(d.add_sketch_symbol("Sketch Symbol1").is_err());
        assert!(d.add_sketch_symbol("a/b").is_err());
        let o = SketchOwner::Symbol("Sketch Symbol1".into());
        d.add_sketch_circle(&o, Point2::new(0.0, 0.0), 0.5).unwrap();
        assert!(
            d.rename_sketch_symbol("Sketch Symbol1", "Sketch Symbol1")
                .unwrap()
        );
        assert!(d.rename_sketch_symbol("Sketch Symbol1", "").is_err());
        assert!(
            d.insert_sketch_symbol(s, "Missing", Point2::new(1.0, 1.0))
                .is_err()
        );
        assert!(
            d.insert_sketch_symbol(s, "Sketch Symbol1", Point2::new(1.0, 2.0))
                .unwrap()
        );
        assert!(
            d.rename_sketch_symbol("Sketch Symbol1", "Weld Mark")
                .unwrap()
        );
        let layers = d.sheet_sketch_geometry(s).unwrap();
        assert!(
            layers
                .iter()
                .any(|(n, g)| n == "FD_SKETCH_SYMBOL_Weld Mark" && !g.is_empty())
        );
        let g: Vec<ViewGeometry> = layers.into_iter().flat_map(|(_, g)| g).collect();
        let ViewGeometry::Circle { center, radius } = g[0] else {
            panic!()
        };
        assert!((center.x - 25.4).abs() < 1e-9 && (center.y - 50.8).abs() < 1e-9);
        assert!((radius - 12.7).abs() < 1e-9);
        assert!(d.sketch_symbol_by_name("").is_err());
        assert!(d.sketch_symbol_by_name("weld mark").unwrap().is_none());
    }

    #[test]
    fn default_sketch_names_count_up_across_sheets_and_never_reuse() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s1 = d.active_sheet();
        assert_eq!(d.add_sketch(s1, "").unwrap(), "Sketch1");
        let s2 = d.add_sheet(&crate::drawing::SheetInput::default()).unwrap();
        d.add_sketch(s2, "Sketch2").unwrap();
        // Sketch2 is taken on another sheet, so the counter moves past it.
        assert_eq!(d.next_sketch_name(s1).unwrap(), "Sketch3");
        assert_eq!(d.add_sketch(s1, "").unwrap(), "Sketch3");
        assert!(d.delete_sketch(s1, "Sketch3").unwrap());
        // A deleted number is not handed out again.
        assert_eq!(d.add_sketch(s1, "").unwrap(), "Sketch4");
        // A given name only has to be free on its own sheet.
        d.add_sketch(s1, "Sketch2").unwrap();
    }

    #[test]
    fn symbol_name_checks_run_in_order() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.add_sketch_symbol("Flag").unwrap();
        // Exact duplicate first.
        let dup = d.add_sketch_symbol("Flag").unwrap_err();
        assert!(dup.message().contains("already exists"));
        // Illegal characters next, including line breaks.
        for bad in ["a=b", "a,b", "a$b", "a`b", "a\nb", "a\rb"] {
            let e = d.add_sketch_symbol(bad).unwrap_err();
            assert!(e.message().contains("not allowed"), "{bad:?}");
        }
        // The store refuses a case-only variant and an over-long name.
        let case = d.add_sketch_symbol("FLAG").unwrap_err();
        assert!(case.message().ends_with("sketch symbol creation."));
        assert!(d.add_sketch_symbol(&"x".repeat(133)).is_err());
        d.add_sketch_symbol(&"x".repeat(132)).unwrap();
    }

    #[test]
    fn importing_symbols_renames_clashes_and_converts_units() {
        let dir = std::env::temp_dir().join(format!("cw-drawing-sym-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut src = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        src.add_sketch_symbol("Flag").unwrap();
        src.add_sketch_symbol("Arrow").unwrap();
        src.add_sketch_circle(
            &SketchOwner::Symbol("Flag".into()),
            Point2::new(1.0, 0.0),
            0.5,
        )
        .unwrap();
        let path = dir.join("symbols.f2d");
        src.save(&path).unwrap();
        let empty = dir.join("empty.f2d");
        Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter)
            .save(&empty)
            .unwrap();

        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.add_sketch_symbol("flag").unwrap();
        let names = d.import_sketch_symbols(&DataFile::new(&path)).unwrap();
        assert_eq!(names, vec!["Flag(1)".to_string(), "Arrow".to_string()]);
        let flag = d.sketch_symbol_by_name("Flag(1)").unwrap().unwrap();
        let SketchEntity::Circle { center, radius } = flag.entities()[0] else {
            panic!()
        };
        assert!((center.x - 25.4).abs() < 1e-9 && (radius - 12.7).abs() < 1e-9);
        // Importing again renames both.
        let again = d.import_sketch_symbols(&DataFile::new(&path)).unwrap();
        assert_eq!(again, vec!["Flag(2)".to_string(), "Arrow(1)".to_string()]);
        assert!(d.import_sketch_symbols(&DataFile::new(&empty)).is_err());
        assert!(
            d.import_sketch_symbols(&DataFile::new(dir.join("missing.f2d")))
                .is_err()
        );
        std::fs::remove_dir_all(&dir).ok();
    }
}
