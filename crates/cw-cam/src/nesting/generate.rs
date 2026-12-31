//! Synchronous nesting requests. Prepare the document, compute into a snapshot,
//! then publish all targeted nests in one undoable transaction.
use super::{model::*, shape};
use cw_render::arrange::rectnest::{RectPart, RectSheet, nest_sheets};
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
/// The segments a source is cut along: its profile, or else its outline's edges (a closing
/// point equal to the first dropped).
fn profile(source: &NestSource) -> Vec<NestSegment> {
    if !source.segments.is_empty() {
        return source.segments.clone();
    }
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
        priority: 1,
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
        let mut frame = prop("frameWidth");
        let mut gap = prop("itemSeparation");
        if prop("overrideMaterialParams") != 1.
            && let Some(ext) = material.nesting
        {
            frame = ext.frame_width;
            gap = ext.item_separation;
        }
        if ![frame, gap, material.thickness]
            .iter()
            .all(|v| (*v as f32).is_finite() && *v >= 0.)
        {
            return Err("invalid material dimensions".into());
        }
        let corner = if prop("overrideNestStudyParams") == 1. {
            prop("cornerPosition")
        } else {
            study
                .props
                .get("cornerPosition")
                .copied()
                .unwrap_or_default()
        } as i32;
        let (to_right, to_top) = pushed_to(corner);
        let mut output = nest.clone();
        output.sheets.clear();
        let mut report = NestReport::default();
        let mut nested_area = 0.;
        let mut usable = 0.;
        for p in &packages {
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
            // Parts keep the frame's distance from each edge of the sheet, or the edge's trim
            // when that is more: the sheet is packed without the strips the trims take beyond
            // the frame, then the layouts are moved past the left and bottom ones.
            let stock = self
                .packagings
                .iter()
                .find(|v| v.material_id == p.material_id && v.name == p.name);
            let trims = stock.map(|v| &v.details);
            let strip = |trim: f64| (trim - frame).max(0.);
            let [left, right, top, bottom] = trims.map_or([0.; 4], |t| {
                [t.left_trim, t.right_trim, t.top_trim, t.bottom_trim].map(strip)
            });
            let sheet = p;
            let p = &PackagingEntry {
                length: sheet.length - left - right,
                width: sheet.width - top - bottom,
                ..sheet.clone()
            };
            if p.length <= 2. * frame || p.width <= 2. * frame {
                continue;
            }
            let spec = RectSheet {
                length: p.length as f32,
                width: p.width as f32,
                kerf: gap as f32,
                // The solver expands parts by a gap and shrinks stock by a gap.
                frame: (frame - gap) as f32,
                strategy: b'1',
                min_remnant_length: 1.,
                min_remnant_width: 1.,
                filler: None,
                quantity: p.inventory,
            };
            let costs = BTreeMap::from([
                (1, stock.map_or(0., |v| v.cost)),
                (4, stock.map_or(0., |v| v.remnant_value)),
            ]);
            let non_rectangular = parts.iter().any(|p| {
                let [x, y, u, v] = p.bbox;
                ((x - u) * (y - v) - p.area).abs() > 1e-5 * p.area
            });
            let layouts = if prop("nestAlgorithm") != 1. && non_rectangular {
                shape::pack(&mut parts, &sources, p, frame, gap, corner)?
            } else {
                nest_sheets(&mut parts, &spec)
                    .into_iter()
                    .map(|layout| {
                        let placements = layout
                            .placements
                            .into_iter()
                            .map(|placed| {
                                let part = &parts[placed.part];
                                let [x1, y1, x0, y0] = part.bbox.map(f64::from);
                                let (xmin, xmax, ymin, ymax) = if placed.turned {
                                    (y0, y1, -x1, -x0)
                                } else {
                                    (x0, x1, y0, y1)
                                };
                                let mut x = f64::from(placed.x) + gap * 0.5;
                                let mut y = f64::from(placed.y) + gap * 0.5;
                                if to_right {
                                    x = p.length - x - xmin - xmax
                                }
                                if to_top {
                                    y = p.width - y - ymin - ymax
                                }
                                shape::Placement {
                                    part: placed.part,
                                    x,
                                    y,
                                    angle: if placed.turned {
                                        -std::f64::consts::FRAC_PI_2
                                    } else {
                                        0.
                                    },
                                }
                            })
                            .collect();
                        shape::Layout {
                            placements,
                            repeats: layout.repeats,
                        }
                    })
                    .collect()
            };
            for layout in layouts {
                let mut items = Vec::new();
                for placed in layout.placements {
                    let part = &parts[placed.part];
                    items.push(PlacedItem {
                        url: sources[placed.part].url.clone(),
                        position: (placed.x + left, placed.y + bottom, 0.),
                        angle: placed.angle,
                        mirrored: false,
                    });
                    nested_area += f64::from(part.area) * f64::from(layout.repeats);
                    report.number_of_parts = report
                        .number_of_parts
                        .checked_add(layout.repeats)
                        .ok_or("too many parts")?;
                }
                report.number_of_sheets = report
                    .number_of_sheets
                    .checked_add(layout.repeats)
                    .ok_or("too many sheets")?;
                report.total_plate_area += sheet.length * sheet.width * f64::from(layout.repeats);
                usable +=
                    (p.length - 2. * frame) * (p.width - 2. * frame) * f64::from(layout.repeats);
                // each item's shape: its profile's segments, placed
                let shapes = items
                    .iter()
                    .map(|item| {
                        let source = self.source(&item.url).expect("source used for packing");
                        profile(source)
                            .into_iter()
                            .map(|g| {
                                g.placed(
                                    item.position.0,
                                    item.position.1,
                                    item.angle,
                                    item.mirrored,
                                )
                            })
                            .collect::<Vec<_>>()
                    })
                    .collect::<Vec<_>>();
                let result_file = serde_json::to_string(&shapes).map_err(|e| e.to_string())?;
                let repeats = layout.repeats as u32;
                let limit = (prop("stackSize") as u32).max(1);
                for (stack, quantity) in [(limit, repeats / limit), (repeats % limit, 1)] {
                    if stack == 0 || quantity == 0 {
                        continue;
                    }
                    let sheet = ResultSheet {
                        label: format!("{}-{}", p.name, output.sheets.len() + 1),
                        packaging: p.name.clone(),
                        lower: (0., 0., 0.),
                        upper: (sheet.length, sheet.width, material.thickness),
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
            if parts.iter().all(|p| p.quantity <= 0) {
                break;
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

/// Whether the solver pushes the parts to the right and to the top of the sheet for a corner
/// position.
pub(super) fn pushed_to(corner: i32) -> (bool, bool) {
    (corner & 1 != 0, corner & 2 != 0)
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
        });
        a.packagings.push(DocumentPackaging {
            name: "stock".into(),
            material_id: "m".into(),
            length: 24.,
            width: 14.,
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
        assert_eq!(item.angle, -std::f64::consts::FRAC_PI_2);
        assert_eq!(item.position, (0., 13., 0.));
        assert!(a.unused_items(0).unwrap().is_empty());
        let stats: serde_json::Value = serde_json::from_str(&study.statistics_json()).unwrap();
        assert_eq!(stats["numberOfParts"], 4);
        assert_eq!(stats["totalPlateArea"], 13.44);
        a.studies[0].nests[0].packagings.push(PackagingEntry {
            name: "stock".into(),
            material_id: "m".into(),
            length: 24.,
            width: 14.,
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
            length: 24.,
            width: 14.,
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
        assert_eq!(s.items[1].angle, -std::f64::consts::PI);
        a.materials[0].nesting.as_mut().unwrap().item_separation = 1.;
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
        // the item is turned a quarter clockwise and moved by (0, 13), as its outline's
        // first edge from (2, 12) shows
        assert!(
            text.contains("0\nLINE\n8\n1\n62\n1\n10\n2.0000\n20\n12.0000\n"),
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
            text.contains("0\nARC\n8\n2\n62\n5\n10\n18.0000\n20\n7.0000\n30\n0.0000\n40\n2.0000\n"),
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
}
