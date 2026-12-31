//! Synchronous nesting requests. Prepare the document, compute into a snapshot,
//! then publish all targeted nests in one undoable transaction.
use super::model::*;
use super::sheet_model::polyline;
use cw_render::arrange::rectnest::{RectPart, RectSheet, nest_sheets};
use cw_render::arrange::shapenest::run::{
    Remnant, ShapePart, ShapeSettings, ShapeSheet, SheetChoice, nest_shapes,
};
use cw_render::arrange::shapenest::shape::ShapeSegment;
use std::{collections::BTreeMap, time::Instant};

/// Completed local generation, for either a whole study or one material.
#[derive(Clone, Debug, PartialEq)]
pub struct NestGenerateFuture {
    /// Index of the parent study.
    pub study: usize,
    /// Target nest for single-nest requests.
    pub nest: Option<usize>,
    /// Empty on success.
    pub error: String,
}
impl NestGenerateFuture {
    /// Local requests have finished when returned.
    pub fn is_generation_completed(&self) -> bool {
        true
    }
    /// Percent, including on failure.
    pub fn progress(&self) -> f64 {
        100.
    }
    /// No warning is reported separately.
    pub fn warning(&self) -> &str {
        ""
    }
    /// Live study results, including non-targeted nests.
    pub fn result<'a>(&self, asset: &'a NestingAsset) -> Option<&'a StudyRecord> {
        if self.error.is_empty() {
            asset.studies.get(self.study)
        } else {
            None
        }
    }
}

fn quantity(study: &StudyRecord, c: &StudyComponent, src: &NestSource) -> Result<i32, String> {
    let jobs = if study.single_job_quantity {
        study.props.get("jobQuantity").copied().unwrap_or(1.) as i32
    } else {
        c.job_quantity
    };
    let requested = c
        .quantity_override
        .filter(|&q| q > 0)
        .unwrap_or(src.quantity);
    if jobs < 0 || requested < 1 {
        return Err("invalid nesting quantity".into());
    }
    requested
        .checked_mul(jobs.max(1))
        .ok_or_else(|| "nesting quantity overflow".into())
}
/// The segments a source is cut along: its profile, or else its outline's edges.
fn profile(source: &NestSource) -> Vec<NestSegment> {
    if !source.segments.is_empty() {
        return source.segments.clone();
    }
    outline_segments(source)
}

/// The edges of a source's outline (a closing point equal to the first dropped).
fn outline_segments(source: &NestSource) -> Vec<NestSegment> {
    let mut points = source.outline.as_slice();
    if points.len() > 1 && points.first() == points.last() {
        points = &points[..points.len() - 1];
    }
    let n = points.len();
    (0..n)
        .map(|i| NestSegment::Line {
            start: points[i],
            end: points[(i + 1) % n],
            layer: 1,
            pen: 1,
        })
        .collect()
}

fn rectangle(source: &NestSource, quantity: i32) -> Result<RectPart, String> {
    let mut bbox = [
        f32::NEG_INFINITY,
        f32::NEG_INFINITY,
        f32::INFINITY,
        f32::INFINITY,
    ];
    let mut area = 0.;
    for (&(x, y), &(u, v)) in source
        .outline
        .iter()
        .zip(source.outline.iter().cycle().skip(1))
    {
        let (a, b) = (x as f32, y as f32);
        if !a.is_finite() || !b.is_finite() {
            return Err("invalid outline coordinates".into());
        }
        bbox[0] = bbox[0].max(a);
        bbox[1] = bbox[1].max(b);
        bbox[2] = bbox[2].min(a);
        bbox[3] = bbox[3].min(b);
        area += x * v - y * u;
    }
    let area = (area.abs() * 0.5) as f32;
    if !area.is_finite() || area <= 0. || bbox[0] <= bbox[2] || bbox[1] <= bbox[3] {
        return Err("empty nesting outline".into());
    }
    Ok(RectPart {
        bbox,
        area,
        quantity,
        priority: 100,
        may_turn: true,
        group: 1,
    })
}
fn new_nest(material_id: &str, s: &StudyRecord) -> NestRecord {
    NestRecord {
        label: String::new(),
        material_id: material_id.into(),
        props: s.props.clone(),
        comment: String::new(),
        packagings: s
            .packagings
            .iter()
            .filter(|p| p.material_id == material_id)
            .cloned()
            .collect(),
        sheets: Vec::new(),
        report: None,
        compute_status: 3,
        out_of_date: true,
        autonest: false,
    }
}

impl NestingAsset {
    /// Adds a nest for each material of the study's nested components that has none, in
    /// component order; returns how many were added.
    pub(super) fn add_missing_nests(&self, study: &mut StudyRecord) -> Result<usize, String> {
        let mut added = 0;
        for i in 0..study.components.len() {
            let url = &study.components[i].url;
            if study.ignored_shapes.contains(url) {
                continue;
            }
            let m = &self.source(url).ok_or("missing source")?.material_id;
            if !study.nests.iter().any(|n| n.material_id == *m) {
                let nest = new_nest(m, study);
                study.nests.push(nest);
                added += 1;
            }
        }
        Ok(added)
    }

    /// Adds the study's nests without calculating them, one per material of its nested
    /// components that has none; returns how many were added.
    ///
    /// # Errors
    /// A reason when the study or a component's source is missing.
    pub fn create_study_nests(&mut self, study: usize) -> Result<usize, String> {
        let mut snapshot = self
            .studies
            .get(study)
            .ok_or("missing nesting study")?
            .clone();
        let added = self.add_missing_nests(&mut snapshot)?;
        if added > 0 {
            self.transact("Create Nests", |asset| {
                asset.studies[study] = snapshot;
                asset.label_new_nests(study);
                Some(())
            })
            .ok_or("could not create the nests")?;
        }
        Ok(added)
    }

    /// The number of parts the study nests: each nested component's quantity times the job
    /// quantity (at least one); a component whose quantity is invalid counts none.
    #[must_use]
    pub fn parts_to_nest(&self, study: &StudyRecord) -> i64 {
        study
            .components
            .iter()
            .filter(|c| !study.ignored_shapes.contains(&c.url))
            .filter_map(|c| quantity(study, c, self.source(&c.url)?).ok())
            .map(i64::from)
            .sum()
    }

    /// Generate all materials of a study.
    pub fn generate_study(&mut self, study: usize) -> NestGenerateFuture {
        self.generate_request(study, None)
    }
    /// Regenerate one nest without changing other materials.
    pub fn generate_nest(&mut self, study: usize, nest: usize) -> NestGenerateFuture {
        self.generate_request(study, Some(nest))
    }
    fn generate_request(&mut self, study: usize, nest: Option<usize>) -> NestGenerateFuture {
        let error = self
            .prepare()
            .and_then(|()| self.solve(study, nest))
            .err()
            .unwrap_or_default();
        NestGenerateFuture { study, nest, error }
    }

    fn solve(&mut self, study: usize, target: Option<usize>) -> Result<(), String> {
        // the study's nests are calculated as they stand: a material whose nest was removed
        // is not nested again
        let mut snapshot = self
            .studies
            .get(study)
            .ok_or("missing nesting study")?
            .clone();
        let targets = target.map_or_else(
            || (0..snapshot.nests.len()).collect::<Vec<_>>(),
            |i| vec![i],
        );
        if targets.is_empty() {
            return Err("no target nests".into());
        }
        for index in targets {
            let nest = snapshot.nests.get(index).ok_or("missing nest")?;
            snapshot.nests[index] = self.solve_material(&snapshot, nest)?;
        }
        if snapshot.sheet_count() == 0 {
            return Err("no nesting sheets".into());
        }
        snapshot.compute_status = if snapshot.nests.iter().any(|n| n.out_of_date) {
            3
        } else {
            0
        };
        self.transact("SaveNestFeatureProcessorResults", |asset| {
            asset.studies[study] = snapshot;
            asset.label_new_nests(study);
            Some(())
        })
        .ok_or_else(|| "could not save nesting results".into())
    }

    fn solve_material(&self, study: &StudyRecord, nest: &NestRecord) -> Result<NestRecord, String> {
        let start = Instant::now();
        let material = self
            .material(&nest.material_id)
            .ok_or("missing nest material")?;
        let mut parts = Vec::new();
        let mut sources = Vec::new();
        for c in &study.components {
            if study.ignored_shapes.contains(&c.url) {
                continue;
            }
            let src = self.source(&c.url).ok_or("missing nest source")?;
            if src.material_id != nest.material_id {
                continue;
            }
            parts.push(rectangle(src, quantity(study, c, src)?)?);
            sources.push(src);
        }
        if parts.is_empty() {
            return Err("no parts for nest material".into());
        }
        let mut packages = nest.packagings.clone();
        if packages.is_empty() {
            packages.extend(
                study
                    .packagings
                    .iter()
                    .filter(|p| p.material_id == nest.material_id)
                    .cloned(),
            );
        }
        if packages.is_empty() {
            packages.extend(
                self.packagings
                    .iter()
                    .filter(|p| {
                        p.material_id == nest.material_id
                            && p.is_active
                            && !study.ignored_packagings.iter().any(|(name, material)| {
                                *name == p.name && *material == p.material_id
                            })
                    })
                    .map(|p| PackagingEntry {
                        name: p.name.clone(),
                        material_id: p.material_id.clone(),
                        length: p.length,
                        width: p.width,
                        inventory: UNLIMITED_INVENTORY,
                    }),
            );
        }
        let prop = |name: &str| nest.props.get(name).copied().unwrap_or_default();
        // a parameter the nest follows its study in
        let linked = |name: &str| {
            let of = if prop("overrideNestStudyParams") == 1. {
                &nest.props
            } else {
                &study.props
            };
            let default = STUDY_DEFAULTS.iter().find(|(n, _)| *n == name);
            of.get(name)
                .copied()
                .unwrap_or_else(|| default.map_or(0., |(_, v)| *v))
        };
        let mut frame = prop("frameWidth");
        let mut gap = prop("itemSeparation");
        let grain = material.nesting.unwrap_or_default();
        if prop("overrideMaterialParams") != 1. && material.nesting.is_some() {
            frame = grain.frame_width;
            gap = grain.item_separation;
        }
        if ![frame, gap, material.thickness]
            .iter()
            .all(|v| (*v as f32).is_finite() && *v >= 0.)
        {
            return Err("invalid material dimensions".into());
        }
        let corner = linked("cornerPosition") as i32;
        let limit = (prop("stackSize") as i32).max(1);
        let mut stocks = Vec::new();
        for p in packages {
            if p.material_id != nest.material_id || p.inventory == 0 {
                continue;
            }
            if p.inventory < 0
                || ![p.length, p.width]
                    .iter()
                    .all(|v| (*v as f32).is_finite() && *v > 0.)
            {
                return Err("invalid packaging".into());
            }
            let stock = self
                .packagings
                .iter()
                .find(|v| v.name == p.name && v.material_id == p.material_id)
                .cloned();
            let stock = Stock::new(p, stock, frame);
            if stock.length > 0. && stock.width > 0. {
                stocks.push(stock);
            }
        }
        // the rectangle nester takes only parts that are rectangles along the sheet
        let rectangles = parts.iter().zip(&sources).all(|(p, s)| {
            let [x, y, u, v] = p.bbox;
            ((x - u) * (y - v) - p.area).abs() <= 1e-5 * p.area && s.grain == 0.
        });
        let layouts = if prop("nestAlgorithm") == 1. && rectangles {
            for p in &mut parts {
                p.may_turn = grain.grain_90 || grain.grain_270;
            }
            rectangle_layouts(&mut parts, &sources, &stocks, gap, corner)
        } else if stocks.is_empty() {
            Vec::new()
        } else {
            let settings = ShapeSettings {
                separation: gap,
                frame,
                thickness: material.thickness,
                grain_turns: [grain.grain_90, grain.grain_180, grain.grain_270],
                grain: Some(-grain.grain_orientation.to_degrees()),
                choice: match prop("packagingUsageRule") as i32 {
                    0 => SheetChoice::AsListed,
                    1 => SheetChoice::BestMix,
                    _ => SheetChoice::BestSize,
                },
                corner,
                desired_yield: linked("desiredYield"),
                remnant: match linked("requestedMinimization") as i32 {
                    1 => Remnant::Length,
                    2 => Remnant::Width,
                    3 => Remnant::Both,
                    _ => Remnant::Any,
                },
                stack: limit,
                run_time: (linked("minRunTime") as i32, linked("maxRunTime") as i32),
            };
            shape_layouts(&mut parts, &sources, &stocks, &settings)?
        };
        let mut output = nest.clone();
        output.sheets.clear();
        let mut report = NestReport::default();
        let mut nested_area = 0.;
        let mut usable = 0.;
        for layout in layouts {
            let stock = &stocks[layout.stock];
            let p = &stock.entry;
            for placed in &layout.items {
                let area = f64::from(parts[placed.0].area);
                nested_area += area * f64::from(layout.repeats);
                report.number_of_parts = report
                    .number_of_parts
                    .checked_add(layout.repeats)
                    .ok_or("too many parts")?;
            }
            report.number_of_sheets = report
                .number_of_sheets
                .checked_add(layout.repeats)
                .ok_or("too many sheets")?;
            report.total_plate_area += p.length * p.width * f64::from(layout.repeats);
            usable += stock.length * stock.width * f64::from(layout.repeats);
            // each item's shape: its profile's segments, placed
            let shapes: Vec<Vec<_>> = layout
                .items
                .iter()
                .map(|(part, item)| {
                    profile(sources[*part])
                        .into_iter()
                        .map(|g| {
                            g.placed(item.position.0, item.position.1, item.angle, item.mirrored)
                        })
                        .collect()
                })
                .collect();
            let result_file = serde_json::to_string(&shapes).map_err(|e| e.to_string())?;
            let items: Vec<PlacedItem> = layout.items.into_iter().map(|(_, item)| item).collect();
            let costs = BTreeMap::from([
                (1, stock.record.as_ref().map_or(0., |v| v.cost)),
                (4, stock.record.as_ref().map_or(0., |v| v.remnant_value)),
            ]);
            let (repeats, limit) = (layout.repeats as u32, limit as u32);
            for (stack, quantity) in [(limit, repeats / limit), (repeats % limit, 1)] {
                if stack == 0 || quantity == 0 {
                    continue;
                }
                let sheet = ResultSheet {
                    label: format!("{}-{}", p.name, output.sheets.len() + 1),
                    packaging: p.name.clone(),
                    lower: (0., 0., 0.),
                    upper: (p.length, p.width, material.thickness),
                    thickness: material.thickness,
                    stack,
                    quantity,
                    costs: costs.clone(),
                    items: items.clone(),
                    result_file: result_file.clone(),
                    working_model: None,
                    model_by_command: false,
                };
                report.total_cost += sheet.total_cost();
                report.total_nested_cost += sheet.total_nested_cost();
                output.sheets.push(sheet);
            }
        }
        if output.sheets.is_empty() {
            return Err("no part fits the available stock".into());
        }
        report.actual_efficiency = nested_area / report.total_plate_area;
        report.nesting_efficiency = nested_area / usable;
        report.total_remnant_cost = report.total_cost - report.total_nested_cost;
        report.nesting_time = start.elapsed().as_secs_f64();
        output.compute_status = if parts.iter().any(|p| p.quantity > 0) {
            2
        } else {
            0
        };
        output.out_of_date = false;
        output.report = Some(report);
        Ok(output)
    }
}

/// Whether a corner position pushes the parts to the right and to the top of the sheet (`None`:
/// the nester chooses).
pub(super) fn pushed_to(corner: i32) -> Option<(bool, bool)> {
    match corner {
        1 => Some((true, true)),
        2 => Some((false, true)),
        3 => Some((false, false)),
        4 => Some((true, false)),
        _ => None,
    }
}

/// A size of sheet to nest on.
struct Stock {
    entry: PackagingEntry,
    /// The document's packaging it is.
    record: Option<DocumentPackaging>,
    /// The strips kept clear at the left, top, right and bottom: the trims, and nowhere less
    /// than the frame.
    clear: [f64; 4],
    /// The size left for parts.
    length: f64,
    width: f64,
}

impl Stock {
    fn new(entry: PackagingEntry, record: Option<DocumentPackaging>, frame: f64) -> Self {
        let clear = record.as_ref().map_or([0.; 4], trims).map(|t| t.max(frame));
        let [left, top, right, bottom] = clear;
        Self {
            length: entry.length - left - right,
            width: entry.width - top - bottom,
            clear,
            entry,
            record,
        }
    }
}

/// The left, top, right and bottom trims of a packaging.
fn trims(p: &DocumentPackaging) -> [f64; 4] {
    let d = &p.details;
    [d.left_trim, d.top_trim, d.right_trim, d.bottom_trim]
}

/// The layout of a sheet: the stock it is on, the items with the parts they are, and how many
/// sheets are cut alike.
struct Layout {
    stock: usize,
    items: Vec<(usize, PlacedItem)>,
    repeats: i32,
}

/// The parts' inventory number of a sheet that never runs out.
const PLENTY: i32 = 999;

/// The sheets of a stock, as many as the nesters are told of.
const fn in_stock(stock: &Stock) -> i32 {
    if stock.entry.inventory == UNLIMITED_INVENTORY {
        PLENTY
    } else {
        stock.entry.inventory
    }
}

/// Nests parts of any shape; takes the copies placed off the parts' quantities.
fn shape_layouts(
    parts: &mut [RectPart],
    sources: &[&NestSource],
    stocks: &[Stock],
    settings: &ShapeSettings,
) -> Result<Vec<Layout>, String> {
    let shapes: Vec<ShapePart> = parts
        .iter()
        .zip(sources)
        .map(|(p, s)| ShapePart {
            contours: contours(s),
            quantity: p.quantity,
            turn: -s.grain.to_degrees(),
            may_turn: [true; 3],
            priority: p.priority,
        })
        .collect();
    let sheets: Vec<ShapeSheet> = stocks
        .iter()
        .map(|s| ShapeSheet {
            length: s.entry.length,
            width: s.entry.width,
            quantity: in_stock(s),
            // a square metre's
            cost: s.record.as_ref().map_or(0., |r| r.cost) / (s.entry.length * s.entry.width) * 1e6,
            trims: s.record.as_ref().map_or([0.; 4], trims),
            roll: s
                .record
                .as_ref()
                .is_some_and(|r| r.details.form == PackagingForm::Roll),
            contours: Vec::new(),
        })
        .collect();
    let mut layouts = Vec::new();
    for nest in nest_shapes(&shapes, &sheets, settings)? {
        if nest.parts.is_empty() || nest.copies < 1 {
            continue;
        }
        let items = nest
            .parts
            .iter()
            .map(|p| {
                parts[p.part].quantity -= nest.copies;
                let item = PlacedItem {
                    url: sources[p.part].url.clone(),
                    position: (p.x, p.y, 0.),
                    angle: p.turn.to_radians(),
                    mirrored: p.mirrored,
                };
                (p.part, item)
            })
            .collect();
        layouts.push(Layout {
            stock: nest.sheet,
            items,
            repeats: nest.copies,
        });
    }
    Ok(layouts)
}

/// Nests rectangles on each stock in turn; takes the copies placed off the parts' quantities.
fn rectangle_layouts(
    parts: &mut [RectPart],
    sources: &[&NestSource],
    stocks: &[Stock],
    gap: f64,
    corner: i32,
) -> Vec<Layout> {
    let (to_right, to_top) = pushed_to(corner).unwrap_or_default();
    let mut layouts = Vec::new();
    for (index, stock) in stocks.iter().enumerate() {
        if parts.iter().all(|p| p.quantity <= 0) {
            break;
        }
        let [left, _, _, bottom] = stock.clear;
        let spec = RectSheet {
            length: stock.length as f32,
            width: stock.width as f32,
            kerf: gap as f32,
            // The solver expands parts by a gap and shrinks stock by a gap.
            frame: -gap as f32,
            strategy: b'1',
            min_remnant_length: 1.,
            min_remnant_width: 1.,
            filler: None,
            quantity: in_stock(stock),
        };
        for layout in nest_sheets(parts, &spec) {
            let items = layout
                .placements
                .iter()
                .map(|placed| {
                    let [x1, y1, x0, y0] = parts[placed.part].bbox.map(f64::from);
                    let (xmin, xmax, ymin, ymax) = if placed.turned {
                        (y0, y1, -x1, -x0)
                    } else {
                        (x0, x1, y0, y1)
                    };
                    let mut x = f64::from(placed.x) + gap * 0.5;
                    let mut y = f64::from(placed.y) + gap * 0.5;
                    if to_right {
                        x = stock.length - x - xmin - xmax;
                    }
                    if to_top {
                        y = stock.width - y - ymin - ymax;
                    }
                    let item = PlacedItem {
                        url: sources[placed.part].url.clone(),
                        position: (x + left, y + bottom, 0.),
                        angle: if placed.turned {
                            -std::f64::consts::FRAC_PI_2
                        } else {
                            0.
                        },
                        mirrored: false,
                    };
                    (placed.part, item)
                })
                .collect();
            layouts.push(Layout {
                stock: index,
                items,
                repeats: layout.repeats,
            });
        }
    }
    layouts
}

/// How far apart (mm) the ends of two segments of one contour may be.
const JOINED: f64 = 0.01;
/// How far (mm) contours may be from the box of the outline they go round.
const AROUND: f64 = 0.1;

/// The closed contours a source is cut along, for nesting: its profile's cut segments joined
/// end to end, or its outline when they do not close around it. Marks (segments on other
/// layers than the first) and open runs are left out.
fn contours(source: &NestSource) -> Vec<Vec<ShapeSegment>> {
    let mut pool = profile(source);
    pool.retain(|s| s.layer() == 1);
    let near = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) <= JOINED;
    let mut closed: Vec<Vec<NestSegment>> = Vec::new();
    while !pool.is_empty() {
        let first = pool.remove(0);
        let start = first.ends().0;
        let mut contour = vec![first];
        loop {
            let last = &contour[contour.len() - 1];
            let end = last.ends().1;
            let whole = contour.len() > 1 || !matches!(last, NestSegment::Line { .. });
            if whole && near(start, end) {
                closed.push(contour);
                break;
            }
            let meets = |s: &NestSegment| near(s.ends().0, end) || near(s.ends().1, end);
            let Some(next) = pool.iter().position(meets) else {
                break;
            };
            let next = pool.remove(next);
            contour.push(if near(next.ends().0, end) {
                next
            } else {
                next.reversed()
            });
        }
    }
    let reach = |segments: &mut dyn Iterator<Item = &NestSegment>| {
        let mut b = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
        for (x, y) in segments.flat_map(polyline) {
            b = [b[0].min(x), b[1].min(y), b[2].max(x), b[3].max(y)];
        }
        b
    };
    let outline = outline_segments(source);
    let covered = reach(&mut outline.iter());
    let found = reach(&mut closed.iter().flatten());
    if !covered
        .iter()
        .zip(found)
        .all(|(a, b)| (a - b).abs() <= AROUND)
    {
        closed = vec![outline];
    }
    closed
        .into_iter()
        .map(|c| c.into_iter().map(nester_segment).collect())
        .collect()
}

/// A segment as the nester takes it.
fn nester_segment(segment: NestSegment) -> ShapeSegment {
    match segment {
        NestSegment::Line { start, end, .. } => ShapeSegment::Line {
            from: start,
            to: end,
        },
        NestSegment::Arc {
            start,
            end,
            center,
            clockwise,
            ..
        } => ShapeSegment::Arc {
            from: start,
            to: end,
            center,
            clockwise,
        },
        NestSegment::Spline {
            start, end, points, ..
        } => ShapeSegment::Curve {
            from: start,
            to: end,
            between: points,
        },
    }
}

fn fields(r: &NestReport) -> BTreeMap<&'static str, f64> {
    BTreeMap::from([
        ("actualEfficiency", r.actual_efficiency * 100.),
        ("nestingEfficiency", r.nesting_efficiency * 100.),
        (
            "actualRemnantEfficiency",
            r.actual_remnant_efficiency * 100.,
        ),
        (
            "nestingRemnantEfficiency",
            r.nesting_remnant_efficiency * 100.,
        ),
        ("nestingTime", r.nesting_time),
        ("numberOfParts", f64::from(r.number_of_parts)),
        ("numberOfSheets", f64::from(r.number_of_sheets)),
        ("numberOfRemnants", f64::from(r.number_of_remnants)),
        ("remnantAreaLeft", r.remnant_area_left * 0.01),
        ("totalCost", r.total_cost),
        ("totalPlateArea", r.total_plate_area * 0.01),
        ("totalNestedCost", r.total_nested_cost),
        ("totalRemnantCost", r.total_remnant_cost),
    ])
}
fn json(fields: BTreeMap<&str, String>) -> String {
    let pairs = fields
        .into_iter()
        .map(|(k, v)| format!("\"{k}\":{v}"))
        .collect::<Vec<_>>();
    format!("{{{}}}", pairs.join(","))
}

impl StudyRecord {
    /// Compact study and per-material statistics in API units. Efficiencies are weighted
    /// by each report's positive plate area.
    pub fn statistics_json(&self) -> String {
        use cw_render::arrange::format_number;
        let mut totals = BTreeMap::new();
        let mut weight = 0.;
        let mut nests = Vec::new();
        for (i, n) in self.nests.iter().enumerate() {
            let Some(r) = &n.report else { continue };
            let area = r.total_plate_area.max(0.);
            weight += area;
            let mut entry = BTreeMap::new();
            for (key, value) in fields(r) {
                *totals.entry(key).or_insert(0.) += if key.ends_with("Efficiency") {
                    value * area
                } else {
                    value
                };
                entry.insert(key, format_number(value));
            }
            entry.insert("index", i.to_string());
            nests.push(json(entry));
        }
        if nests.is_empty() {
            return String::new();
        }
        let mut result = BTreeMap::new();
        for (key, v) in totals {
            let normalized = if key.ends_with("Efficiency") && weight > 0. {
                v / weight
            } else {
                v
            };
            result.insert(key, format_number(normalized));
        }
        result.insert("numberOfNests", self.nests.len().to_string());
        result.insert("nests", format!("[{}]", nests.join(",")));
        json(result)
    }
}
impl NestingAsset {
    /// Part quantities left unplaced across the live study's sheets.
    pub fn unused_items(&self, index: usize) -> Result<Vec<StudyComponent>, String> {
        let study = self.studies.get(index).ok_or("missing study")?;
        let mut counts = BTreeMap::new();
        for sheet in study.nests.iter().flat_map(|n| &n.sheets) {
            for item in &sheet.items {
                let v = counts.entry(&item.url).or_insert(0u64);
                *v = v.saturating_add(u64::from(sheet.quantity) * u64::from(sheet.stack));
            }
        }
        let mut unused = Vec::new();
        for c in &study.components {
            let requested = quantity(study, c, self.source(&c.url).ok_or("missing source")?)?;
            let placed = counts.entry(&c.url).or_insert(0);
            let used = (*placed).min(requested as u64);
            *placed -= used;
            if used < requested as u64 {
                unused.push(StudyComponent {
                    quantity_override: Some(requested - used as i32),
                    job_quantity: 1,
                    ..c.clone()
                });
            }
        }
        Ok(unused)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn asset() -> NestingAsset {
        let mut a = NestingAsset::default();
        a.materials.push(NestMaterial {
            id: "m".into(),
            material_type: "m".into(),
            thickness: 2.,
            nesting: Some(MaterialNesting {
                frame_width: 2.,
                item_separation: 1.,
                ..Default::default()
            }),
            details: MaterialDetails::default(),
        });
        a.sources.push(NestSource {
            label: String::new(),
            url: "p".into(),
            occurrence: None,
            data_file: None,
            material_id: "m".into(),
            kind: SourceKind::Body,
            outline: vec![(1., 2.), (11., 2.), (11., 22.), (1., 22.)],
            segments: Vec::new(),
            quantity: 2,
            grain: 0.0,
        });
        a.packagings.push(DocumentPackaging {
            name: "stock".into(),
            material_id: "m".into(),
            length: 25.,
            width: 15.,
            is_active: true,
            cost: 5.,
            remnant_value: 1.,
            details: PackagingDetails::default(),
        });
        a.studies.push(StudyRecord {
            label: "study".into(),
            props: BTreeMap::from([("jobQuantity".into(), 2.)]),
            comment: String::new(),
            single_job_quantity: true,
            components: vec![StudyComponent {
                url: "p".into(),
                quantity_override: None,
                authored_type: None,
                job_quantity: 1,
            }],
            packagings: vec![],
            nests: vec![],
            compute_status: 3,
            ignored_shapes: vec![],
            ignored_packagings: vec![],
        });
        a
    }
    /// [`asset`] ready for generation, with its study's nest.
    fn ready() -> NestingAsset {
        let mut a = asset();
        a.manufacture_ready = true;
        assert_eq!(a.create_study_nests(0), Ok(1));
        a
    }
    #[test]
    fn rotated_stock_and_partial_inventory() {
        let mut a = asset();
        let f = a.generate_study(0);
        assert!(f.is_generation_completed() && f.result(&a).is_none());
        assert_eq!(f.progress(), 100.);
        a.manufacture_ready = true;
        // a study without nests has nothing to calculate
        assert!(a.generate_study(0).result(&a).is_none());
        assert_eq!(a.create_study_nests(0), Ok(1));
        let f = a.generate_study(0);
        assert!(f.error.is_empty(), "{}", f.error);
        let study = f.result(&a).unwrap();
        let s = &study.nests[0].sheets[0];
        assert_eq!(s.quantity, 4);
        assert_eq!(s.total_nested_cost(), 16.);
        let item = &s.items[0];
        assert_eq!(item.angle, std::f64::consts::FRAC_PI_2);
        assert_eq!(item.position, (24., 1., 0.));
        assert!(a.unused_items(0).unwrap().is_empty());
        let stats: serde_json::Value = serde_json::from_str(&study.statistics_json()).unwrap();
        assert_eq!(stats["numberOfParts"], 4);
        assert_eq!(stats["totalPlateArea"], 15.);
        a.studies[0].nests[0].packagings.push(PackagingEntry {
            name: "stock".into(),
            material_id: "m".into(),
            length: 25.,
            width: 15.,
            inventory: 1,
        });
        let prior = a.studies.clone();
        let f = a.generate_nest(0, 0);
        assert!(f.result(&a).is_some());
        assert_eq!(a.unused_items(0).unwrap()[0].quantity_override, Some(3));
        assert!(a.undo());
        assert_eq!(a.studies, prior);
        a.studies[0].nests[0].packagings[0].inventory = 0;
        let before = a.studies.clone();
        assert!(a.generate_nest(0, 0).result(&a).is_none());
        assert_eq!(a.studies, before);
    }
    #[test]
    fn nests_are_added_uncalculated_and_ignored_inputs_are_left_out() {
        let mut a = asset();
        a.manufacture_ready = true;
        let mut q = a.sources[0].clone();
        q.url = "q".into();
        q.material_id = "n".into();
        a.sources.push(q);
        a.materials.push(NestMaterial {
            id: "n".into(),
            material_type: "n".into(),
            thickness: 1.,
            nesting: None,
            details: MaterialDetails::default(),
        });
        let mut c = a.studies[0].components[0].clone();
        c.url = "q".into();
        a.studies[0].components.push(c);
        // an ignored shape gets no nest
        a.studies[0].ignored_shapes.push("q".into());
        assert_eq!(a.create_study_nests(0), Ok(1));
        let nest = &a.studies[0].nests[0];
        assert_eq!(
            (nest.label.as_str(), nest.material_id.as_str()),
            ("Nest.1", "m")
        );
        assert!(nest.sheets.is_empty() && nest.report.is_none() && nest.out_of_date);
        assert_eq!(nest.compute_status, 3);
        assert_eq!(
            a.transactions.last().map(String::as_str),
            Some("Create Nests")
        );
        // nothing more to add: no change is made
        let depth = a.undo_depth();
        assert_eq!(a.create_study_nests(0), Ok(0));
        assert_eq!(a.undo_depth(), depth);
        assert!(a.create_study_nests(1).is_err());
        // the shape back in, its material gets a nest too
        a.studies[0].ignored_shapes.clear();
        assert_eq!(a.create_study_nests(0), Ok(1));
        let nest = &a.studies[0].nests[1];
        assert_eq!(
            (nest.label.as_str(), nest.material_id.as_str()),
            ("Nest.2", "n")
        );
        // a generation calculates the nests as they stand: a removed nest is not made again
        a.studies[0].nests.truncate(1);
        a.studies[0].props.insert("jobQuantity".into(), 1.);
        a.packagings.push(DocumentPackaging {
            name: "n stock".into(),
            material_id: "n".into(),
            length: 25.,
            width: 15.,
            is_active: true,
            cost: 1.,
            remnant_value: 0.,
            details: PackagingDetails::default(),
        });
        let result = a.generate_study(0).result(&a).unwrap();
        assert_eq!(result.nests.len(), 1);
        assert_eq!(result.nests[0].material_id, "m");
        assert_eq!(a.label_counters.get("MAGNestFeature"), Some(&2));
        assert_eq!(a.parts_to_nest(&a.studies[0]), 4);
        a.studies[0].ignored_shapes.push("q".into());
        assert_eq!(a.parts_to_nest(&a.studies[0]), 2);
        a.studies[0].ignored_shapes.clear();
        // an ignored shape is not nested, even in a nested material
        a.studies[0].nests.truncate(1);
        a.sources[1].material_id = "m".into();
        a.studies[0].ignored_shapes.push("q".into());
        a.studies[0].props.insert("jobQuantity".into(), 1.);
        let result = a.generate_study(0).result(&a).unwrap();
        assert_eq!(result.nests.len(), 1);
        assert_eq!(result.nests[0].report.as_ref().unwrap().number_of_parts, 2);
        // a packaging taken out of the study is not used
        a.studies[0]
            .ignored_packagings
            .push(("stock".into(), "m".into()));
        assert!(a.generate_study(0).result(&a).is_none());
    }
    #[test]
    fn two_triangles_share_an_envelope() {
        let mut a = ready();
        a.sources[0].outline = vec![(0., 0.), (20., 0.), (0., 10.)];
        a.materials[0].nesting.as_mut().unwrap().item_separation = 0.;
        let f = a.generate_study(0);
        let s = &f.result(&a).unwrap().nests[0].sheets[0];
        assert_eq!(s.items.len(), 2);
        assert_eq!(s.quantity, 2);
        let turn = (s.items[1].angle - s.items[0].angle).abs();
        assert!((turn - std::f64::consts::PI).abs() < 1e-9);
        a.materials[0].nesting.as_mut().unwrap().item_separation = 3.;
        assert_eq!(
            a.generate_nest(0, 0).result(&a).unwrap().nests[0].sheets[0]
                .items
                .len(),
            1
        );
    }
    #[test]
    fn stack_remainder_and_costs() {
        let mut a = ready();
        a.studies[0].nests[0].props.insert("stackSize".into(), 3.);
        let result = a.generate_study(0).result(&a).unwrap();
        let sheets = &result.nests[0].sheets;
        assert_eq!(sheets.len(), 2);
        assert_eq!((sheets[0].stack, sheets[1].stack), (3, 1));
        assert_eq!(sheets.iter().map(ResultSheet::total_cost).sum::<f64>(), 20.);
        assert!(a.unused_items(0).unwrap().is_empty());
    }

    /// A source cut along arcs keeps them: placed with its item, a circle comes out as a
    /// `CIRCLE` and an arc as an `ARC` about the placed centre.
    #[test]
    fn dxf_writes_a_profile_s_arcs_and_circles() {
        use crate::nesting::dxf::NestDxfExportOptions;
        use cw_units::UnitSystem;
        let mut a = ready();
        let edges = [(1., 2.), (11., 2.), (11., 22.), (1., 22.)];
        let mut segments: Vec<NestSegment> = (0..4)
            .map(|i| NestSegment::Line {
                start: edges[i],
                end: edges[(i + 1) % 4],
                layer: 1,
                pen: 1,
            })
            .collect();
        // a hole of radius 2 about (6, 12), and a quarter arc of radius 2 about (6, 18)
        // marked on layer 2 with pen 5
        segments.push(NestSegment::Arc {
            start: (8., 12.),
            end: (8., 12.),
            center: (6., 12.),
            clockwise: false,
            layer: 1,
            pen: 1,
        });
        segments.push(NestSegment::Arc {
            start: (8., 18.),
            end: (6., 20.),
            center: (6., 18.),
            clockwise: true,
            layer: 2,
            pen: 5,
        });
        a.sources[0].segments = segments;
        a.generate_study(0);
        let study = &mut a.studies[0];
        let dir = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        let options = NestDxfExportOptions::create();
        options.set_directory_path(&dir.to_string_lossy());
        let files = study
            .export_dxf(&options, Some(false), UnitSystem::MillimeterGram)
            .unwrap();
        let text = std::fs::read_to_string(&files[0]).unwrap();
        // the item is turned a quarter counter-clockwise and moved by (24, 1), as its
        // outline's first edge from (22, 2) shows
        assert!(
            text.contains("0\nLINE\n8\n1\n62\n1\n10\n22.0000\n20\n2.0000\n"),
            "{text}"
        );
        assert_eq!(text.matches("0\nLINE\n").count(), 4, "{text}");
        assert!(
            text.contains(
                "0\nCIRCLE\n8\n1\n62\n1\n10\n12.0000\n20\n7.0000\n30\n0.0000\n40\n2.0000\n"
            ),
            "{text}"
        );
        assert!(
            text.contains("0\nARC\n8\n2\n62\n5\n10\n6.0000\n20\n7.0000\n30\n0.0000\n40\n2.0000\n"),
            "{text}"
        );
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn dxf_keeps_earlier_sheets_and_reads_saved_outlines() {
        use crate::nesting::dxf::NestDxfExportOptions;
        use cw_units::UnitSystem;
        let mut a = ready();
        a.studies[0].nests[0].props.insert("stackSize".into(), 3.);
        a.generate_study(0);
        a.sources.clear();
        let study = &mut a.studies[0];
        for s in &mut study.nests[0].sheets {
            s.label = "sheet 1".into();
        }
        let dir = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        let options = NestDxfExportOptions::create();
        options.set_directory_path(&dir.to_string_lossy());
        options
            .layer_mappings()
            .item(1)
            .unwrap()
            .set_dxf_layer_name("CUT");
        let mm = UnitSystem::MillimeterGram;
        assert!(study.export_dxf(&options, None, mm).is_err());
        let files = study.export_dxf(&options, Some(false), mm).unwrap();
        assert_eq!(files[1], dir.join("sheet_1_2.dxf"));
        let text = std::fs::read_to_string(&files[0]).unwrap();
        // an R12 text file with LF endings, the outline's edges as lines on the mapped layer
        assert!(
            text.starts_with(
                "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n"
            )
        );
        assert!(!text.contains('\r'));
        assert!(
            text.contains("0\nLAYER\n2\nCUT\n70\n0\n62\n1\n6\nCONTINUOUS\n"),
            "{text}"
        );
        assert_eq!(
            text.matches("0\nLINE\n8\nCUT\n62\n1\n").count(),
            4,
            "{text}"
        );
        assert!(
            text.contains("0\nLINE\n8\nCUT\n62\n1\n10\n2.0000\n20\n12.0000\n30\n0.0000\n"),
            "{text}"
        );
        assert!(text.ends_with("0\nENDSEC\n0\nEOF\n"));
        // in inches, every length is scaled
        let inch = study
            .export_dxf(&options, Some(false), UnitSystem::InchOunce)
            .unwrap();
        let text = std::fs::read_to_string(&inch[0]).unwrap();
        assert!(text.contains("$INSUNITS\n70\n1\n"), "{text}");
        assert!(
            text.contains("10\n0.0787\n20\n0.4724\n30\n0.0000\n"),
            "{text}"
        );
        study.nests[0].sheets[1].result_file.clear();
        std::fs::remove_file(&files[0]).unwrap();
        assert!(study.export_dxf(&options, Some(false), mm).is_err());
        assert!(files[0].exists());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn a_design_body_nests_with_its_through_hole_cut_as_a_circle() {
        use crate::nesting::dxf::NestDxfExportOptions;
        use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::{Point3, Vector3};
        use cw_units::UnitSystem;
        // A 10 x 20 x 2 mm plate with a round through hole of radius 2 mm (centimetre model).
        let m = TemporaryBRepManager::get();
        let obb =
            OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 1.0, 2.0, 0.2)
                .expect("a valid box");
        let mut plate = m.create_box(&obb).expect("the box builds");
        let rod = m
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.5, -1.0),
                0.2,
                Point3::new(0.0, 0.5, 1.0),
                0.2,
            )
            .expect("the cylinder builds");
        m.boolean_operation(Some(&mut plate), Some(&rod), 0)
            .expect("the cut succeeds");
        let mut a = ready();
        a.sources[0] =
            NestSource::from_body("p".into(), None, "m".into(), 2, &plate, None, false, true)
                .expect("the body has a nest shape");
        assert_eq!(a.sources[0].outline.len(), 4);
        a.generate_study(0);
        let study = &mut a.studies[0];
        assert!(!study.nests.is_empty());
        let dir = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        let options = NestDxfExportOptions::create();
        options.set_directory_path(&dir.to_string_lossy());
        let files = study
            .export_dxf(&options, Some(false), UnitSystem::MillimeterGram)
            .unwrap();
        let text = std::fs::read_to_string(&files[0]).unwrap();
        // One plate fits the 24 x 14 stock: its four edges and its hole.
        assert_eq!(text.matches("0\nLINE\n").count(), 4, "{text}");
        assert_eq!(text.matches("0\nCIRCLE\n").count(), 1, "{text}");
        assert_eq!(text.matches("\n40\n2.0000\n").count(), 1, "{text}");
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn an_elliptical_hole_is_cut_as_one_polyline() {
        use crate::nesting::dxf::NestDxfExportOptions;
        use cw_brep::TemporaryBRepManager;
        use cw_geom::{Curve3D, Ellipse3D, Line3D};
        use cw_math::{Point3, Vector3};
        use cw_units::UnitSystem;
        // A 10 x 20 mm sheet with a 3 x 2 mm elliptical hole (centimetre model).
        let m = TemporaryBRepManager::get();
        let corners = [(-0.5, -1.0), (0.5, -1.0), (0.5, 1.0), (-0.5, 1.0)];
        let sides: Vec<Curve3D> = (0..4)
            .map(|i| {
                let (a, b) = (corners[i], corners[(i + 1) % 4]);
                Curve3D::Line(
                    Line3D::create(Point3::new(a.0, a.1, 0.0), Point3::new(b.0, b.1, 0.0))
                        .expect("a line"),
                )
            })
            .collect();
        let hole = Curve3D::Ellipse(
            Ellipse3D::create(Point3::new(0.0, 0.5, 0.0), Vector3::Z, Vector3::Y, 0.3, 0.2)
                .expect("an ellipse"),
        );
        let outer = m.create_wire_from_curves(&sides, false).expect("a wire").0;
        let inner = m.create_wire_from_curves(&[hole], false).expect("a wire").0;
        let sheet = m
            .create_face_from_planar_wires(&[outer, inner])
            .expect("the face builds");
        let mut a = ready();
        a.sources[0] =
            NestSource::from_body("p".into(), None, "m".into(), 2, &sheet, None, false, true)
                .expect("the body has a nest shape");
        a.generate_study(0);
        let study = &mut a.studies[0];
        let dir = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        let options = NestDxfExportOptions::create();
        options.set_directory_path(&dir.to_string_lossy());
        let files = study
            .export_dxf(&options, Some(false), UnitSystem::MillimeterGram)
            .unwrap();
        let text = std::fs::read_to_string(&files[0]).unwrap();
        // the four edges as lines, the hole as one closed polyline: a 0.3 cm major radius
        // within 0.001 cm takes 39 steps a turn, 40 vertices
        assert_eq!(text.matches("0\nLINE\n").count(), 4, "{text}");
        assert_eq!(text.matches("0\nPOLYLINE\n").count(), 1, "{text}");
        assert!(text.contains("66\n1\n70\n1\n"), "{text}");
        assert_eq!(text.matches("0\nVERTEX\n").count(), 40, "{text}");
        assert_eq!(text.matches("0\nSEQEND\n").count(), 1, "{text}");
        std::fs::remove_dir_all(dir).unwrap();
    }

    /// Checks that a sheet's parts keep `clear` (left, top, right, bottom) from its edges and
    /// `gap` from each other, within `slack`; returns the box they reach.
    fn check_sheet(sheet: &ResultSheet, clear: [f64; 4], gap: f64) -> [f64; 4] {
        use cw_clipper::clipper::{
            ClipType, Clipper, ClipperOffset, EndType, IntPoint, JoinType, PolyFillType, PolyType,
            area,
        };
        const SLACK: f64 = 0.02;
        let shapes: Vec<Vec<NestSegment>> = serde_json::from_str(&sheet.result_file).unwrap();
        let mut reach = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
        let mut grown = Vec::new();
        for shape in &shapes {
            let points: Vec<_> = shape.iter().flat_map(polyline).collect();
            for &(x, y) in &points {
                reach = [
                    reach[0].min(x),
                    reach[1].min(y),
                    reach[2].max(x),
                    reach[3].max(y),
                ];
            }
            let mut path = Vec::new();
            for (x, y) in points {
                path.push(IntPoint::new((x * 1e4) as i64, (y * 1e4) as i64));
            }
            if area(&path) < 0. {
                path.reverse();
            }
            // half the gap round each part, less the slack
            let mut offset = ClipperOffset::new(2., 0.25);
            offset.add_path(&path, JoinType::Round, EndType::ClosedPolygon);
            grown.push(offset.execute((gap * 0.5 - SLACK) * 1e4).unwrap());
        }
        let [left, top, right, bottom] = clear;
        assert!(
            reach[0] >= left - SLACK
                && reach[1] >= bottom - SLACK
                && reach[2] <= sheet.upper.0 - right + SLACK
                && reach[3] <= sheet.upper.1 - top + SLACK,
            "{reach:?} {clear:?}"
        );
        for (i, a) in grown.iter().enumerate() {
            for b in &grown[..i] {
                let mut clip = Clipper::new(0);
                clip.add_paths(a, PolyType::Subject, true).unwrap();
                clip.add_paths(b, PolyType::Clip, true).unwrap();
                let common = clip
                    .execute(
                        ClipType::Intersection,
                        PolyFillType::NonZero,
                        PolyFillType::NonZero,
                    )
                    .unwrap()
                    .unwrap();
                assert!(common.is_empty(), "two parts are closer than {gap}");
            }
        }
        reach
    }

    /// A job of L-shaped and triangular parts on one 300 x 200 mm stock.
    fn mixed() -> NestingAsset {
        let mut a = ready();
        a.sources[0].outline = vec![
            (5., -3.),
            (65., -3.),
            (65., 17.),
            (25., 17.),
            (25., 47.),
            (5., 47.),
        ];
        a.sources[0].quantity = 5;
        let mut q = a.sources[0].clone();
        q.url = "q".into();
        q.outline = vec![(-10., 0.), (40., 0.), (-10., 35.)];
        q.quantity = 6;
        a.sources.push(q);
        let mut c = a.studies[0].components[0].clone();
        c.url = "q".into();
        a.studies[0].components.push(c);
        a.studies[0].props.insert("jobQuantity".into(), 1.);
        (a.packagings[0].length, a.packagings[0].width) = (300., 200.);
        a
    }

    fn solved(a: &mut NestingAsset) -> &NestRecord {
        let f = a.generate_study(0);
        assert_eq!(f.error, "");
        &a.studies[0].nests[0]
    }

    #[test]
    fn parts_of_any_shape_lie_inside_the_frame_and_apart() {
        let mut a = mixed();
        for (corner, right, top) in [
            (1., true, true),
            (2., false, true),
            (3., false, false),
            (4., true, false),
        ] {
            a.studies[0].props.insert("cornerPosition".into(), corner);
            let nest = solved(&mut a);
            assert_eq!(nest.compute_status, 0);
            assert_eq!(nest.sheets.len(), 1);
            let r = check_sheet(&nest.sheets[0], [2.; 4], 1.);
            // the parts are pushed to the corner
            assert!(((r[2] - 298.).abs() < 0.1) == right, "{corner} {r:?}");
            assert!(((r[0] - 2.).abs() < 0.1) != right, "{corner} {r:?}");
            assert!(
                ((r[3] - 198.).abs() < 0.1) == top || r[3] - r[1] > 195.,
                "{corner} {r:?}"
            );
        }
    }

    #[test]
    fn trims_are_kept_where_they_are_more_than_the_frame() {
        let mut a = mixed();
        a.studies[0].props.insert("cornerPosition".into(), 3.);
        let d = &mut a.packagings[0].details;
        (d.left_trim, d.top_trim, d.right_trim, d.bottom_trim) = (20., 1., 30., 9.);
        let nest = solved(&mut a);
        assert_eq!(nest.compute_status, 0);
        for sheet in &nest.sheets {
            let r = check_sheet(sheet, [20., 2., 30., 9.], 1.);
            assert!((r[0] - 20.).abs() < 0.1 && (r[1] - 9.).abs() < 0.1, "{r:?}");
        }
    }

    #[test]
    fn the_usage_rule_picks_the_sheet() {
        let used = |rule: f64| {
            let mut a = mixed();
            // the large sheet is listed first; the job fills the small one well
            (a.packagings[0].length, a.packagings[0].width) = (2000., 1000.);
            let mut small = a.packagings[0].clone();
            // at one price a square metre
            a.packagings[0].cost = 200.;
            small.cost = 6.;
            small.name = "small".into();
            (small.length, small.width) = (300., 200.);
            a.packagings.push(small);
            a.studies[0].nests[0]
                .props
                .insert("packagingUsageRule".into(), rule);
            let nest = solved(&mut a);
            assert_eq!(nest.sheets.len(), 1);
            check_sheet(&nest.sheets[0], [2.; 4], 1.);
            nest.sheets[0].packaging.clone()
        };
        assert_eq!(used(0.), "stock");
        assert_eq!(used(1.), "small");
        assert_eq!(used(2.), "small");
    }

    #[test]
    fn the_grain_limits_how_parts_are_turned() {
        let angles = |turns: [bool; 3], grain: f64| {
            let mut a = mixed();
            let m = a.materials[0].nesting.as_mut().unwrap();
            [m.grain_90, m.grain_180, m.grain_270] = turns;
            for s in &mut a.sources {
                s.grain = grain;
            }
            let nest = solved(&mut a);
            let mut all: Vec<i64> = Vec::new();
            for sheet in &nest.sheets {
                check_sheet(sheet, [2.; 4], 1.);
                for item in &sheet.items {
                    let turn = item.angle.to_degrees().rem_euclid(360.);
                    all.push(turn.round() as i64 % 360);
                }
            }
            all.sort_unstable();
            all.dedup();
            all
        };
        assert_eq!(angles([false; 3], 0.), [0]);
        let half = angles([false, true, false], 0.);
        assert!(half.iter().all(|t| [0, 180].contains(t)), "{half:?}");
        assert!(angles([true; 3], 0.).len() > 1);
        // a part whose grain runs along its y axis is laid with it along the sheet
        assert_eq!(angles([false; 3], std::f64::consts::FRAC_PI_2), [270]);
    }

    #[test]
    fn a_part_nests_in_the_hole_of_another_but_not_in_a_mark() {
        let nested = |layer: i16| {
            let mut a = mixed();
            let square = |lo: f64, hi: f64| vec![(lo, lo), (hi, lo), (hi, hi), (lo, hi)];
            let edges = |points: Vec<(f64, f64)>, layer: i16| {
                (0..4)
                    .map(|i| NestSegment::Line {
                        start: points[i],
                        end: points[(i + 1) % 4],
                        layer,
                        pen: 1,
                    })
                    .collect::<Vec<_>>()
            };
            a.sources[0].outline = square(0., 190.);
            a.sources[0].segments = edges(square(0., 190.), 1);
            // the segments of the hole come in no order
            let mut hole = edges(square(40., 150.), layer);
            hole.swap(1, 3);
            a.sources[0].segments.extend(hole);
            a.sources[0].quantity = 1;
            a.sources[1].outline = square(0., 95.);
            a.sources[1].quantity = 1;
            (a.packagings[0].length, a.packagings[0].width) = (200., 200.);
            solved(&mut a).sheets.len()
        };
        assert_eq!(nested(1), 1);
        assert_eq!(nested(2), 2);
    }

    #[test]
    fn rectangles_can_be_nested_by_the_rectangle_nester_in_every_corner() {
        let mut a = ready();
        (a.packagings[0].length, a.packagings[0].width) = (100., 60.);
        a.studies[0].nests[0]
            .props
            .insert("nestAlgorithm".into(), 1.);
        for (corner, x, y) in [(1., 98., 58.), (2., 2., 58.), (3., 2., 2.), (4., 98., 2.)] {
            a.studies[0].props.insert("cornerPosition".into(), corner);
            let nest = solved(&mut a);
            assert_eq!(nest.compute_status, 0);
            let r = check_sheet(&nest.sheets[0], [2.; 4], 1.);
            let at = (
                if x > 50. { r[2] } else { r[0] },
                if y > 30. { r[3] } else { r[1] },
            );
            assert!((at.0 - x).abs() < 0.01 && (at.1 - y).abs() < 0.01, "{r:?}");
        }
    }

    #[test]
    fn unlimited_stock_never_runs_out_for_either_nester() {
        for algorithm in [0., 1.] {
            let mut a = ready();
            (a.packagings[0].length, a.packagings[0].width) = (100., 60.);
            a.studies[0].nests[0]
                .props
                .insert("nestAlgorithm".into(), algorithm);
            for p in &mut a.studies[0].nests[0].packagings {
                p.inventory = UNLIMITED_INVENTORY;
            }
            let nest = solved(&mut a);
            assert_eq!(nest.compute_status, 0, "algorithm {algorithm}");
            assert!(!nest.sheets.is_empty());
        }
    }
}
