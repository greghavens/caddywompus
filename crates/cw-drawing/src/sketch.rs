//! Drawing sketches and sketch symbols (spec §17).
//!
//! Sketch coordinates are in the drawing length unit (millimetres on ISO drawings, inches on
//! ASME drawings) and are used as given; symbol geometry is relative to the symbol origin.

use cw_math::Point2;
use serde::{Deserialize, Serialize};

use crate::datafile::DataFile;
use crate::drawing::{Drawing, EntityId, SheetId};
use crate::error::{DrawingError, DrawingResult, rejected_index};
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
}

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
        })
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

    /// The name a new sketch takes: `Sketch<n>` with the smallest `n >= 1` not in use on the
    /// sheet.
    pub fn next_sketch_name(&self, sheet: SheetId) -> DrawingResult<String> {
        let sketches = self.sketches(sheet)?;
        Ok((1..)
            .map(|n| format!("Sketch{n}"))
            .find(|c| !sketches.iter().any(|s| &s.name == c))
            .unwrap_or_default())
    }

    /// Adds a sketch. An empty name takes [`next_sketch_name`](Self::next_sketch_name); an
    /// existing name (exact match) is refused.
    pub fn add_sketch(&mut self, sheet: SheetId, name: &str) -> DrawingResult<String> {
        let name = if name.is_empty() {
            self.next_sketch_name(sheet)?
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

    fn check_symbol_name(&self, name: &str, ignore: Option<&str>) -> DrawingResult<()> {
        if name.chars().any(|c| ILLEGAL_NAME_CHARACTERS.contains(&c)) {
            return Err(DrawingError::bad_call(
                "the sketch symbol name contains a character that is not allowed",
            ));
        }
        if self
            .sketch_symbols
            .iter()
            .any(|s| s.name == name && Some(s.name.as_str()) != ignore)
        {
            return Err(DrawingError::bad_call(
                "a sketch symbol with this name already exists",
            ));
        }
        Ok(())
    }

    /// Adds an empty sketch symbol definition. An empty name takes `Sketch Symbol<n>` with
    /// the smallest unused `n >= 1`.
    pub fn add_sketch_symbol(&mut self, name: &str) -> DrawingResult<String> {
        let name = if name.is_empty() {
            (1..)
                .map(|n| format!("Sketch Symbol{n}"))
                .find(|c| !self.sketch_symbols.iter().any(|s| &s.name == c))
                .unwrap_or_default()
        } else {
            name.to_string()
        };
        self.check_symbol_name(&name, None)?;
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
        self.check_symbol_name(new_name, Some(name))?;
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

    /// Imports the sketch symbols of a local drawing file; names that already exist are
    /// skipped. Returns the imported names.
    pub fn import_sketch_symbols(&mut self, file: &DataFile) -> DrawingResult<Vec<String>> {
        let source = crate::persistence::open_source_file(file, "f2d")
            .or_else(|_| crate::persistence::open_source_file(file, "f2t"))?;
        let mut names = Vec::new();
        for s in source.sketch_symbols {
            if self.sketch_symbols.iter().any(|x| x.name == s.name) {
                continue;
            }
            names.push(s.name.clone());
            self.sketch_symbols.push(s);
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
    pub(crate) fn sheet_sketch_geometry(&self, sheet: SheetId) -> DrawingResult<Vec<ViewGeometry>> {
        let s = self.sheet(sheet)?;
        let unit = drawing_length_unit_mm(self.standard());
        let mut out = Vec::new();
        for k in &s.content.sketches {
            out.extend(
                k.entities
                    .iter()
                    .filter_map(|e| e.geometry(unit, Point2::ORIGIN)),
            );
        }
        for i in &s.content.symbol_instances {
            if let Some(def) = self.sketch_symbols.iter().find(|d| d.name == i.symbol) {
                out.extend(
                    def.entities
                        .iter()
                        .filter_map(|e| e.geometry(unit, i.position)),
                );
            }
        }
        Ok(out)
    }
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
        let g = d.sheet_sketch_geometry(s).unwrap();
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

    #[test]
    fn sketch_symbols_rename_and_insert_in_drawing_units() {
        let mut d = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let s = d.active_sheet();
        assert_eq!(d.add_sketch_symbol("").unwrap(), "Sketch Symbol1");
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
        let g = d.sheet_sketch_geometry(s).unwrap();
        let ViewGeometry::Circle { center, radius } = g[0] else {
            panic!()
        };
        assert!((center.x - 25.4).abs() < 1e-9 && (center.y - 50.8).abs() < 1e-9);
        assert!((radius - 12.7).abs() < 1e-9);
        assert!(d.sketch_symbol_by_name("").is_err());
        assert!(d.sketch_symbol_by_name("weld mark").unwrap().is_none());
    }
}
