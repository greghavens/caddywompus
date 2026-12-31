//! Synchronous nesting requests. Prepare the document, compute into a snapshot,
//! then publish all targeted nests in one undoable transaction.
use super::model::*;
use super::sheet_model::polyline;
use cw_render::arrange::rectnest::{
    RectChoice, RectJob, RectPart, RectStock, Rest, RestCut, RestShape, nest_on_stocks, sheet_rest,
};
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
        let mut turns = Vec::new();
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
            turns.push(c.may_turn);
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
        let rectangular = prop("nestAlgorithm") == 1.;
        // The rectangle nester takes any part by the box round it, turned by whole quarters
        // only: everything starts at the lower left and the corner is left aside. It adds the
        // gap to its margin, which is therefore the frame less the gap.
        let (corner, margin) = if rectangular {
            (0, frame - gap)
        } else {
            (linked("cornerPosition") as i32, frame)
        };
        let remnant = match linked("requestedMinimization") as i32 {
            1 => Remnant::Length,
            2 => Remnant::Width,
            3 => Remnant::Both,
            _ => Remnant::Any,
        };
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
            let stock = Stock::new(p, stock, remnant);
            if stock.has_room(frame) {
                stocks.push(stock);
            }
        }
        let allowed = [grain.grain_90, grain.grain_180, grain.grain_270];
        let plates: Vec<RectStock> = stocks.iter().map(|s| s.plate).collect();
        let most = |f: fn(&RectStock) -> f32| plates.iter().map(f).fold(0., f32::max) as i32;
        let least_rest = match remnant {
            Remnant::Width => [most(|p| p.length), 1, 1],
            Remnant::Length => [1, most(|p| p.width), 1],
            Remnant::Any | Remnant::Both => [1; 3],
        };
        let rule = prop("packagingUsageRule") as i32;
        let layouts = if rectangular {
            for (p, turns) in parts.iter_mut().zip(&turns) {
                p.may_turn = turns_a_quarter([0, 1, 2].map(|k| turns[k] && allowed[k]));
            }
            let job = RectJob {
                kerf: gap as f32,
                frame: margin as f32,
                choice: match rule {
                    0 => RectChoice::AsListed,
                    1 => RectChoice::BestMix,
                    _ => RectChoice::BestSize,
                },
                stack: limit,
                least_rest,
            };
            rectangle_layouts(&mut parts, &sources, &plates, &job)
        } else if stocks.is_empty() {
            Vec::new()
        } else {
            let settings = ShapeSettings {
                separation: gap,
                frame,
                thickness: material.thickness,
                grain_turns: allowed,
                grain: Some(-grain.grain_orientation.to_degrees()),
                choice: match rule {
                    0 => SheetChoice::AsListed,
                    1 => SheetChoice::BestMix,
                    _ => SheetChoice::BestSize,
                },
                corner,
                desired_yield: linked("desiredYield"),
                remnant,
                stack: limit,
                run_time: (linked("minRunTime") as i32, linked("maxRunTime") as i32),
            };
            shape_layouts(&mut parts, &sources, &turns, &stocks, &settings)?
        };
        let mut output = nest.clone();
        output.sheets.clear();
        let mut report = NestReport::default();
        let areas: Vec<(f64, f64)> = sources.iter().map(|s| covered_areas(s)).collect();
        let (mut covered, mut cut_out) = (0., 0.);
        let pushed = pushed_to(corner);
        let kerf = if rectangular { gap } else { 0. };
        for layout in layouts {
            let stock = &stocks[layout.stock];
            let p = &stock.entry;
            let copies = f64::from(layout.repeats);
            for placed in &layout.items {
                let (whole, holes) = areas[placed.0];
                covered += whole * copies;
                cut_out += holes * copies;
                report.number_of_parts = report
                    .number_of_parts
                    .checked_add(layout.repeats)
                    .ok_or("too many parts")?;
            }
            report.number_of_sheets = report
                .number_of_sheets
                .checked_add(layout.repeats)
                .ok_or("too many sheets")?;
            // of the sheet as the nesters take it, as the area left over is measured on that
            let plate = &stock.plate;
            report.total_plate_area += f64::from(plate.length) * f64::from(plate.width) * copies;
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
            let size = extent(shapes.iter().flatten());
            let rest = sheet_rest(
                &stock.plate,
                size,
                frame as f32,
                margin as f32,
                pushed,
                least_rest,
                plates.iter().any(|p| p.cut == RestCut::Roll),
            );
            if let Some(rest) = &rest {
                report.number_of_remnants += layout.repeats;
                report.remnant_area_left +=
                    rest.area(stock.plate.length, stock.plate.width, kerf as f32) * copies;
            }
            let marks = sheet_marks(&stock.plate, rest.as_ref());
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
                    marks: marks.clone(),
                    // the margin the nester was given, as its result records it
                    frame: Some(margin),
                    pushed_to: Some(pushed),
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
        report.nesting_efficiency = covered / report.total_plate_area;
        report.actual_efficiency = (covered - cut_out) / report.total_plate_area;
        if report.number_of_remnants > 0 {
            let used = report.total_plate_area - report.remnant_area_left;
            report.nesting_remnant_efficiency = covered / used;
            report.actual_remnant_efficiency = (covered - cut_out) / used;
        }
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

/// Whether a corner position pushes the parts to the right and to the top of the sheet; one
/// left to the nester is the lower left.
pub(super) fn pushed_to(corner: i32) -> (bool, bool) {
    (matches!(corner, 1 | 4), matches!(corner, 1 | 2))
}

/// Whether the rectangle nester may lay a part on its side, when it may be turned 90, 180 and
/// 270 degrees. (180 and 270 alone it takes for 90 and 180 from the other end.)
fn turns_a_quarter(turns: [bool; 3]) -> bool {
    turns[0] || turns[2]
}

/// A size of sheet to nest on.
struct Stock {
    entry: PackagingEntry,
    /// The document's packaging it is.
    record: Option<DocumentPackaging>,
    /// It as the nesters take it.
    plate: RectStock,
}

impl Stock {
    fn new(entry: PackagingEntry, record: Option<DocumentPackaging>, remnant: Remnant) -> Self {
        let form = record.as_ref().map(|r| r.details.form);
        let cost = record.as_ref().map_or(0., |r| r.cost);
        let plate = RectStock {
            length: entry.length as f32,
            width: entry.width as f32,
            quantity: if entry.inventory == UNLIMITED_INVENTORY {
                PLENTY
            } else {
                entry.inventory
            },
            // a square metre's
            cost: (cost / (entry.length * entry.width) * 1e6) as f32,
            trims: record.as_ref().map_or([0.; 4], trims).map(|t| t as f32),
            cut: match (form, remnant) {
                (Some(PackagingForm::Roll), _) => RestCut::Roll,
                (_, Remnant::Both) => RestCut::Steps,
                _ => RestCut::Straight,
            },
        };
        Self {
            entry,
            record,
            plate,
        }
    }

    /// Whether the trims and a frame leave room for parts.
    fn has_room(&self, frame: f64) -> bool {
        let [left, top, right, bottom] = self.plate.trims.map(|t| f64::from(t).max(frame));
        self.entry.length > left + right && self.entry.width > top + bottom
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

/// Nests parts of any shape; takes the copies placed off the parts' quantities.
fn shape_layouts(
    parts: &mut [RectPart],
    sources: &[&NestSource],
    turns: &[[bool; 3]],
    stocks: &[Stock],
    settings: &ShapeSettings,
) -> Result<Vec<Layout>, String> {
    let shapes: Vec<ShapePart> = parts
        .iter()
        .zip(sources)
        .zip(turns)
        .map(|((p, s), turns)| ShapePart {
            contours: contours(s),
            quantity: p.quantity,
            turn: -s.grain.to_degrees(),
            may_turn: *turns,
            priority: p.priority,
        })
        .collect();
    let sheets: Vec<ShapeSheet> = stocks
        .iter()
        .map(|s| ShapeSheet {
            length: s.entry.length,
            width: s.entry.width,
            quantity: s.plate.quantity,
            cost: f64::from(s.plate.cost),
            trims: s.plate.trims.map(f64::from),
            roll: s.plate.cut == RestCut::Roll,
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

/// Nests the parts by the rectangles round them; takes the copies placed off the parts'
/// quantities.
fn rectangle_layouts(
    parts: &mut [RectPart],
    sources: &[&NestSource],
    plates: &[RectStock],
    job: &RectJob,
) -> Vec<Layout> {
    nest_on_stocks(parts, plates, job)
        .into_iter()
        .map(|nest| Layout {
            stock: nest.stock,
            items: nest
                .placements
                .iter()
                .map(|p| {
                    let item = PlacedItem {
                        url: sources[p.part].url.clone(),
                        position: (f64::from(p.x), f64::from(p.y), 0.),
                        angle: if p.turned {
                            -std::f64::consts::FRAC_PI_2
                        } else {
                            0.
                        },
                        mirrored: false,
                    };
                    (p.part, item)
                })
                .collect(),
            repeats: nest.copies,
        })
        .collect()
}

/// The length and width of the box round some segments.
fn extent<'a>(segments: impl Iterator<Item = &'a NestSegment>) -> (f32, f32) {
    let (mut low, mut high) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
    for (x, y) in segments.filter(|s| s.layer() == 1).flat_map(polyline) {
        low = (low.0.min(x), low.1.min(y));
        high = (high.0.max(x), high.1.max(y));
    }
    ((high.0 - low.0) as f32, (high.1 - low.1) as f32)
}

/// The result layer of what is drawn of the sheet itself.
const MARKS_LAYER: i16 = 251;
/// The pens the sheet's rest, its outline and its trims are drawn with.
const REST_PEN: i16 = 11;
const SHEET_PEN: i16 = 9;
const TRIM_PEN: i16 = 14;

/// What is drawn of a sheet beside its parts: the rest that can be kept, the sheet's outline
/// and a line there and back along every trim.
fn sheet_marks(plate: &RectStock, rest: Option<&Rest>) -> Vec<NestSegment> {
    let (w, h) = (f64::from(plate.length), f64::from(plate.width));
    let mut marks = Vec::new();
    let mut ring = |points: &[(f64, f64)], pen: i16| {
        for (i, &start) in points.iter().enumerate() {
            marks.push(NestSegment::Line {
                start,
                end: points[(i + 1) % points.len()],
                layer: MARKS_LAYER,
                pen,
            });
        }
    };
    if let Some(r) = rest {
        let (x0, y0) = (f64::from(r.low.0), f64::from(r.low.1));
        let (x1, y1) = (f64::from(r.high.0), f64::from(r.high.1));
        if r.shape == RestShape::Around {
            ring(&[(x1, 0.), (x1, h), (x0, h), (x0, 0.)], REST_PEN);
            ring(&[(0., y1), (0., y0), (w, y0), (w, y1)], REST_PEN);
        } else {
            ring(&[(x1, y1), (x1, y0), (x0, y0), (x0, y1)], REST_PEN);
        }
    }
    ring(&[(0., 0.), (0., h), (w, h), (w, 0.)], SHEET_PEN);
    let [left, top, right, bottom] = plate.trims.map(f64::from);
    for (trim, line) in [
        (left, [(left, 0.), (left, h)]),
        (top, [(0., h - top), (w, h - top)]),
        (right, [(w - right, 0.), (w - right, h)]),
        (bottom, [(0., bottom), (w, bottom)]),
    ] {
        if trim > 0. {
            ring(&line, TRIM_PEN);
        }
    }
    marks
}

/// How far apart (mm) the ends of two segments of one contour may be.
const JOINED: f64 = 0.01;
/// How far (mm) contours may be from the box of the outline they go round.
const AROUND: f64 = 0.1;

/// The closed contours a source is cut along, for nesting: its profile's cut segments joined
/// end to end, or its outline when they do not close around it. Marks (segments on other
/// layers than the first) and open runs are left out.
fn contours(source: &NestSource) -> Vec<Vec<ShapeSegment>> {
    closed_contours(source)
        .into_iter()
        .map(|c| c.into_iter().map(nester_segment).collect())
        .collect()
}

/// [`contours`] as the source has them.
fn closed_contours(source: &NestSource) -> Vec<Vec<NestSegment>> {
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
}

/// The area (mm²) a source's outer contours enclose, and the area of the holes in it.
fn covered_areas(source: &NestSource) -> (f64, f64) {
    let closed = closed_contours(source);
    let rings: Vec<Vec<(f64, f64)>> = closed
        .iter()
        .map(|c| c.iter().flat_map(polyline).collect())
        .collect();
    let inside = |(x, y): (f64, f64), ring: &[(f64, f64)]| {
        let next = ring.iter().cycle().skip(1);
        let crossed = ring.iter().zip(next).filter(|(a, b)| {
            (a.1 > y) != (b.1 > y) && x < a.0 + (y - a.1) / (b.1 - a.1) * (b.0 - a.0)
        });
        crossed.count() % 2 == 1
    };
    let (mut whole, mut holes) = (0., 0.);
    for (i, contour) in closed.iter().enumerate() {
        let around = |(j, ring): &(usize, &Vec<(f64, f64)>)| *j != i && inside(rings[i][0], ring);
        let depth = rings.iter().enumerate().filter(around).count();
        let area = contour_area(contour);
        match depth {
            0 => whole += area,
            d if d % 2 == 1 => holes += area,
            _ => holes -= area,
        }
    }
    (whole, holes)
}

/// The area (mm²) a contour encloses.
fn contour_area(contour: &[NestSegment]) -> f64 {
    let run = |a: (f64, f64), b: (f64, f64)| a.0 * b.1 - b.0 * a.1;
    let twice: f64 = contour
        .iter()
        .map(|s| match s {
            NestSegment::Arc {
                start,
                end,
                center,
                clockwise,
                ..
            } => {
                let angle = |p: &(f64, f64)| (p.1 - center.1).atan2(p.0 - center.0);
                let turn = std::f64::consts::TAU;
                let sweep = if (start.0 - end.0).hypot(start.1 - end.1) < 1e-9 {
                    turn
                } else if *clockwise {
                    (angle(start) - angle(end)).rem_euclid(turn)
                } else {
                    (angle(end) - angle(start)).rem_euclid(turn)
                };
                let r = (start.0 - center.0).hypot(start.1 - center.1);
                let bow = r * r * (sweep - sweep.sin());
                run(*start, *end) + if *clockwise { -bow } else { bow }
            }
            _ => polyline(s).windows(2).map(|w| run(w[0], w[1])).sum(),
        })
        .sum();
    (twice * 0.5).abs()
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
                may_turn: [true; 3],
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
        assert_eq!(a.label_counters.get("Nest"), Some(&2));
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
        assert_eq!(text.matches("0\nLINE\n8\n1\n").count(), 4, "{text}");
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
        assert_eq!(text.matches("0\nLINE\n8\n1\n").count(), 4, "{text}");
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
        assert_eq!(text.matches("0\nLINE\n8\n1\n").count(), 4, "{text}");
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

    fn by_rectangles(a: &mut NestingAsset) {
        let props = &mut a.studies[0].nests[0].props;
        props.insert("nestAlgorithm".into(), 1.);
    }

    #[test]
    fn the_rectangle_nester_takes_the_box_of_any_part_from_the_lower_left() {
        let mut a = mixed();
        by_rectangles(&mut a);
        a.materials[0].nesting.as_mut().unwrap().item_separation = 3.;
        a.studies[0].props.insert("cornerPosition".into(), 1.);
        for s in &mut a.sources {
            s.grain = 0.3;
        }
        let nest = solved(&mut a);
        assert_eq!(nest.compute_status, 0);
        let mut boxes = Vec::new();
        for sheet in &nest.sheets {
            // the frame is kept at the edges
            let r = check_sheet(sheet, [2.; 4], 3.);
            assert!(
                (r[0] - 2.).abs() < 0.01 && (r[1] - 2.).abs() < 0.01,
                "{r:?}"
            );
            assert_eq!(
                (sheet.frame, sheet.pushed_to),
                (Some(-1.), Some((false, false)))
            );
            let shapes: Vec<Vec<NestSegment>> = serde_json::from_str(&sheet.result_file).unwrap();
            for (item, shape) in sheet.items.iter().zip(&shapes) {
                assert!([0., -std::f64::consts::FRAC_PI_2].contains(&item.angle));
                let p: Vec<_> = shape.iter().flat_map(polyline).collect();
                let least = |f: fn(&(f64, f64)) -> f64| p.iter().map(f).fold(f64::MAX, f64::min);
                let most = |f: fn(&(f64, f64)) -> f64| p.iter().map(f).fold(f64::MIN, f64::max);
                boxes.push([least(|p| p.0), least(|p| p.1), most(|p| p.0), most(|p| p.1)]);
            }
        }
        // no part reaches into the box of another: a triangle leaves half of its own empty
        assert_eq!((nest.sheets.len(), boxes.len()), (1, 11));
        for (i, a) in boxes.iter().enumerate() {
            for b in &boxes[..i] {
                let apart = a[0].max(b[0]) - a[2].min(b[2]);
                let above = a[1].max(b[1]) - a[3].min(b[3]);
                assert!(apart.max(above) > 2.99, "{a:?} {b:?}");
            }
        }
    }

    #[test]
    fn the_usage_rule_picks_the_sheet_of_rectangles_too() {
        let used = |rule: f64| {
            let mut a = mixed();
            by_rectangles(&mut a);
            (a.packagings[0].length, a.packagings[0].width) = (2000., 1000.);
            let mut small = a.packagings[0].clone();
            a.packagings[0].cost = 200.;
            small.cost = 6.;
            small.name = "small".into();
            (small.length, small.width) = (300., 200.);
            a.packagings.push(small);
            a.studies[0].nests[0]
                .props
                .insert("packagingUsageRule".into(), rule);
            solved(&mut a).sheets[0].packaging.clone()
        };
        assert_eq!(used(0.), "stock");
        assert_eq!(used(1.), "small");
        assert_eq!(used(2.), "small");
    }

    #[test]
    fn a_part_is_only_turned_as_it_allows() {
        for algorithm in [0., 1.] {
            // the part fits only on its side
            let mut a = ready();
            a.studies[0].nests[0]
                .props
                .insert("nestAlgorithm".into(), algorithm);
            (a.packagings[0].length, a.packagings[0].width) = (40., 17.);
            assert_eq!(a.generate_study(0).error, "");
            a.studies[0].components[0].may_turn = [false, true, false];
            assert_ne!(a.generate_study(0).error, "");
            // nor does the part's leave help when the material gives none
            a.studies[0].components[0].may_turn = [true; 3];
            let m = a.materials[0].nesting.as_mut().unwrap();
            (m.grain_90, m.grain_270) = (false, false);
            assert_ne!(a.generate_study(0).error, "");
        }
    }

    /// One plate on a 1000 x 500 mm sheet as recorded: 60 x 100 mm less a 20 x 20 mm corner and
    /// an elliptical hole of 353.43 mm², with a 10 mm frame.
    #[test]
    fn a_sheet_is_reported_and_drawn_as_recorded() {
        let mut a = ready();
        a.sources[0].outline = vec![
            (0., 0.),
            (100., 0.),
            (100., 40.),
            (80., 40.),
            (80., 60.),
            (0., 60.),
        ];
        a.sources[0].quantity = 1;
        let mut segments = profile(&a.sources[0]);
        let at = |k: i32| {
            let t = std::f64::consts::TAU * f64::from(k) / 720.;
            (60. + 15. * t.cos(), 30. + 7.5 * t.sin())
        };
        segments.push(NestSegment::Spline {
            start: at(0),
            end: at(0),
            points: (1..720).map(at).collect(),
            layer: 1,
            pen: 1,
        });
        a.sources[0].segments = segments;
        a.studies[0].props.insert("jobQuantity".into(), 1.);
        (a.packagings[0].length, a.packagings[0].width) = (1000., 500.);
        let m = a.materials[0].nesting.as_mut().unwrap();
        (m.frame_width, m.item_separation) = (10., 5.);
        let nest = solved(&mut a);
        let r = nest.report.as_ref().unwrap();
        assert_eq!(
            (r.number_of_parts, r.number_of_sheets, r.number_of_remnants),
            (1, 1, 1)
        );
        assert_eq!((r.total_plate_area, r.remnant_area_left), (5e5, 4.6e5));
        for (got, want) in [
            (r.nesting_efficiency, 0.011_2),
            (r.actual_efficiency, 0.010_493_14),
            (r.nesting_remnant_efficiency, 0.14),
            (r.actual_remnant_efficiency, 0.131_164_26),
        ] {
            assert!((got - want).abs() < 1e-6, "{got} {want}");
        }
        let marks: Vec<_> = nest.sheets[0]
            .marks
            .iter()
            .map(|s| match s {
                NestSegment::Line {
                    start,
                    end,
                    layer: 251,
                    pen,
                } => (*start, *end, *pen),
                _ => panic!("not a line on the marks' layer"),
            })
            .collect();
        assert_eq!(
            marks,
            [
                ((1000., 500.), (1000., 0.), 11),
                ((1000., 0.), (80., 0.), 11),
                ((80., 0.), (80., 500.), 11),
                ((80., 500.), (1000., 500.), 11),
                ((0., 0.), (0., 500.), 9),
                ((0., 500.), (1000., 500.), 9),
                ((1000., 500.), (1000., 0.), 9),
                ((1000., 0.), (0., 0.), 9),
            ]
        );
        // the file starts with them
        let dir = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("sheet.dxf");
        nest.sheets[0]
            .export_dxf(&path, cw_units::UnitSystem::MillimeterGram)
            .unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        std::fs::remove_dir_all(dir).unwrap();
        assert!(text.contains(
            "ENTITIES\n0\nLINE\n8\n251\n62\n11\n10\n1000.0000\n20\n500.0000\n30\n0.0000\n11\n1000.0000\n\
             21\n0.0000\n31\n0.0000\n0\nLINE\n8\n251\n62\n11\n10\n1000.0000\n20\n0.0000\n"
        ));
        assert!(text.contains("0\nLAYER\n2\n251\n70\n0\n62\n251\n6\nCONTINUOUS\n"));
    }

    #[test]
    fn a_sheet_s_trims_and_stepped_rest_are_drawn() {
        let plate = RectStock {
            length: 400.,
            width: 250.,
            quantity: 1,
            cost: 0.,
            trims: [9., 20., 7., 30.],
            cut: RestCut::Steps,
        };
        let rest = sheet_rest(&plate, (80., 162.), 24., 12., (false, false), [1; 3], false);
        let marks = sheet_marks(&plate, rest.as_ref());
        let ends: Vec<_> = marks.iter().map(NestSegment::ends).collect();
        assert_eq!(marks.len(), 8 + 4 + 8);
        // round the nest: beside it over the full width, and above it over the full length
        assert_eq!(ends[0], ((400., 0.), (400., 250.)));
        assert_eq!(ends[1], ((400., 250.), (128., 250.)));
        assert_eq!(ends[5].1.0, 400.);
        assert_eq!(ends[12], ((9., 0.), (9., 250.)));
        assert_eq!(ends[13], ((9., 250.), (9., 0.)));
        assert_eq!(ends[14], ((0., 230.), (400., 230.)));
        assert_eq!(ends[16], ((393., 0.), (393., 250.)));
        assert_eq!(ends[18], ((0., 30.), (400., 30.)));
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

    #[test]
    fn the_rest_round_a_nest_loses_the_gap_once() {
        let mut a = mixed();
        by_rectangles(&mut a);
        a.sources.truncate(1);
        a.studies[0].components.truncate(1);
        a.sources[0].segments.clear();
        a.sources[0].outline = vec![(0., 0.), (80., 0.), (80., 100.), (0., 100.)];
        a.sources[0].quantity = 1;
        (a.packagings[0].length, a.packagings[0].width) = (400., 250.);
        let m = a.materials[0].nesting.as_mut().unwrap();
        (m.frame_width, m.item_separation) = (24., 12.);
        let props = &mut a.studies[0].props;
        props.insert("requestedMinimization".into(), 3.);
        let nest = solved(&mut a);
        let report = nest.report.as_ref().unwrap();
        assert_eq!(report.number_of_remnants, 1);
        assert!(
            (report.remnant_area_left - 85_400.).abs() < 1.,
            "{}",
            report.remnant_area_left
        );
    }

    #[test]
    fn a_tiny_part_on_a_large_sheet_has_an_efficiency() {
        for side in [5000., 5000.22, 4999.87] {
            let mut a = mixed();
            by_rectangles(&mut a);
            a.sources.truncate(1);
            a.studies[0].components.truncate(1);
            a.sources[0].segments.clear();
            a.sources[0].outline = vec![(0., 0.), (1., 0.), (1., 1.), (0., 1.)];
            a.sources[0].quantity = 1;
            (a.packagings[0].length, a.packagings[0].width) = (side, side);
            let m = a.materials[0].nesting.as_mut().unwrap();
            (m.frame_width, m.item_separation) = (0., 0.);
            let props = &mut a.studies[0].props;
            props.insert("requestedMinimization".into(), 3.);
            let nest = solved(&mut a);
            let report = nest.report.as_ref().unwrap();
            assert!(
                report.remnant_area_left < report.total_plate_area,
                "{}",
                report.remnant_area_left
            );
            for v in [
                report.nesting_remnant_efficiency,
                report.actual_remnant_efficiency,
            ] {
                assert!(v.is_finite() && v > 0. && v <= 1.000_001, "{side}: {v}");
            }
        }
    }
}
