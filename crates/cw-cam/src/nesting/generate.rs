//! Synchronous nesting requests. Prepare the document, compute into a snapshot,
//! then publish all targeted nests in one undoable transaction.
use super::model::*;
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
        group: 0,
    })
}
fn new_nest(material_id: &str, s: &StudyRecord) -> NestRecord {
    NestRecord {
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
        let mut snapshot = self
            .studies
            .get(study)
            .ok_or("missing nesting study")?
            .clone();
        if target.is_none() {
            for component in &snapshot.components {
                let m = &self
                    .source(&component.url)
                    .ok_or("missing source")?
                    .material_id;
                if !snapshot.nests.iter().any(|n| n.material_id == *m) {
                    snapshot.nests.push(new_nest(m, &snapshot));
                }
            }
        }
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
                    .filter(|p| p.material_id == nest.material_id && p.is_active)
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
            if p.length <= 2. * frame || p.width <= 2. * frame {
                continue;
            }
            let spec = RectSheet {
                length: p.length as f32,
                width: p.width as f32,
                kerf: gap as f32,
                frame: (frame - gap * 0.5) as f32,
                strategy: b'1',
                min_remnant_length: 1.,
                min_remnant_width: 1.,
                filler: None,
                quantity: p.inventory,
            };
            let cost = self
                .packagings
                .iter()
                .find(|v| v.material_id == p.material_id && v.name == p.name);
            let costs = BTreeMap::from([
                (1, cost.map_or(0., |v| v.cost)),
                (4, cost.map_or(0., |v| v.remnant_value)),
            ]);
            for layout in nest_sheets(&mut parts, &spec) {
                let mut items = Vec::new();
                for placed in layout.placements {
                    let part = &parts[placed.part];
                    let [x1, y1, x0, y0] = part.bbox.map(f64::from);
                    let (xmin, xmax, ymin, ymax) = if placed.turned {
                        (y0, y1, -x1, -x0)
                    } else {
                        (x0, x1, y0, y1)
                    };
                    let mut x = f64::from(placed.x) + gap * 0.5;
                    let mut y = f64::from(placed.y) + gap * 0.5;
                    if corner & 1 != 0 {
                        x = p.length - x - xmin - xmax
                    }
                    if corner & 2 != 0 {
                        y = p.width - y - ymin - ymax
                    }
                    items.push(PlacedItem {
                        url: sources[placed.part].url.clone(),
                        position: (x, y, 0.),
                        angle: if placed.turned {
                            -std::f64::consts::FRAC_PI_2
                        } else {
                            0.
                        },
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
                report.total_plate_area += p.length * p.width * f64::from(layout.repeats);
                usable +=
                    (p.length - 2. * frame) * (p.width - 2. * frame) * f64::from(layout.repeats);
                let sheet = ResultSheet {
                    label: format!("{}-{}", p.name, output.sheets.len() + 1),
                    packaging: p.name.clone(),
                    lower: (0., 0., 0.),
                    upper: (p.length, p.width, material.thickness),
                    thickness: material.thickness,
                    stack: 1,
                    quantity: layout.repeats as u32,
                    costs: costs.clone(),
                    items,
                    result_file: String::new(),
                    working_model: None,
                };
                report.total_cost += sheet.total_cost();
                report.total_nested_cost += sheet.total_nested_cost();
                output.sheets.push(sheet);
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
