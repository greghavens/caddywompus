//! Versioned per-body history and document-wide custom materials.
use super::*;
use crate::{Design, attributes::AttributeTarget, types::BodyKey};
use serde_json::{Value, json};
use std::collections::BTreeSet;

const GROUP: &str = "GravityClimate-ManufacturingSustainabilityInsights";
const META: &str = "GravityClimate-ManufacturingSustainabilityInsights-FileMetadata";
const LIMIT: usize = 500;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Quantity {
    pub mass_in_kgs: f64,
    pub material: Material,
    pub manufacturing_type: Option<String>,
    pub manufacturing_region: Option<String>,
    pub manufacturing_process: Option<Process>,
    pub bounding_box: Option<Stock>,
    pub final_volume_in_cm3: Option<f64>,
    pub custom_material: Option<String>,
    pub billet_volume_ovr: Option<f64>,
    #[serde(default)]
    pub is_energy_recycled: bool,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Computed {
    pub billet_mass_in_kgs: Option<f64>,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Fingerprint {
    pub fp_mass: f64,
    pub fp_volume: f64,
    pub fp_bbox_x: f64,
    pub fp_bbox_y: f64,
    pub fp_bbox_z: f64,
    pub fp_material: String,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Lookup {
    pub quantity: Quantity,
    pub computed_fields: Computed,
    pub emissions: Emissions,
    pub timestamp: String,
    #[serde(default = "no_overrides")]
    pub was_overriden: String,
    pub body_fingerprint: Option<Fingerprint>,
}
fn no_overrides() -> String {
    "[]".into()
}

#[derive(Debug, Serialize, Deserialize)]
struct Page {
    version: String,
    id: Value,
    next: Option<String>,
    lookups: Vec<Value>,
}
fn invalid(e: impl std::fmt::Display) -> DesignError {
    DesignError::bad_call(e.to_string())
}
fn read(
    d: &Design,
    target: &AttributeTarget,
    group: &str,
    name: &str,
) -> DesignResult<Option<String>> {
    d.attribute_by_name(target, group, name)?
        .map(|k| d.attribute_value(k))
        .transpose()
}
fn pages(d: &Design, body: BodyKey) -> DesignResult<Vec<(String, Page)>> {
    let mut pages = vec![];
    let mut key = "emissions_0".to_string();
    let mut visited = BTreeSet::new();
    loop {
        if !visited.insert(key.clone())
            || !key
                .strip_prefix("emissions_")
                .is_some_and(|n| n.parse::<usize>().is_ok())
        {
            return Err(invalid("invalid history chain"));
        }
        let Some(data) = read(d, &AttributeTarget::Body(body), GROUP, &key)? else {
            break;
        };
        let page: Page = serde_json::from_str(&data).map_err(invalid)?;
        if !matches!(page.version.as_str(), "0" | "1" | "2") {
            return Err(invalid(format!("unknown history version {}", page.version)));
        }
        let next = page.next.clone();
        pages.push((key, page));
        let Some(n) = next else { break };
        key = n;
    }
    Ok(pages)
}
pub fn history(d: &Design, body: BodyKey) -> DesignResult<Vec<Lookup>> {
    let mut out = vec![];
    for (_, page) in pages(d, body)? {
        for value in page.lookups {
            let mut lookup: Lookup = serde_json::from_value(value).map_err(invalid)?;
            if page.version == "0"
                && lookup.quantity.manufacturing_region.as_deref() == Some("China")
            {
                lookup.quantity.manufacturing_region = Some("Asia".into());
            }
            out.push(lookup);
        }
    }
    Ok(out)
}

fn stamp(d: &mut Design, now: f64) -> DesignResult<()> {
    d.add_attribute(
        &AttributeTarget::Design,
        META,
        "metadata",
        &json!({"latest_plugin_version":"1","last_written_timestamp":now}).to_string(),
    )?;
    Ok(())
}
pub fn append(d: &mut Design, body: BodyKey, rows: &[Lookup], now: f64) -> DesignResult<()> {
    if rows.is_empty() {
        return Ok(());
    }
    let mut chain = pages(d, body)?;
    let mut index = chain.len();
    let mut page = None;
    let target = AttributeTarget::Body(body);
    if let Some((name, mut last)) = chain.pop() {
        let current = name["emissions_".len()..]
            .parse::<usize>()
            .map_err(invalid)?;
        index = current
            .checked_add(1)
            .ok_or_else(|| invalid("history index overflow"))?;
        if last.version == "2" && last.lookups.len() < LIMIT {
            index = current;
            page = Some(last);
        } else if last.next.is_none() {
            last.next = Some(format!("emissions_{index}"));
            d.add_attribute(
                &target,
                GROUP,
                &name,
                &serde_json::to_string(&last).map_err(invalid)?,
            )?;
        } else if last.next.as_deref() != Some(&format!("emissions_{index}")) {
            return Err(invalid("unexpected history successor"));
        }
    }
    let mut remaining = rows;
    while !remaining.is_empty() {
        let mut current = page.take().unwrap_or_else(|| Page {
            version: "2".into(),
            id: json!(index),
            next: None,
            lookups: vec![],
        });
        let (chunk, rest) = remaining.split_at(remaining.len().min(LIMIT - current.lookups.len()));
        current.lookups.extend(chunk.iter().map(|row| json!(row)));
        let name = format!("emissions_{index}");
        index = index
            .checked_add(1)
            .ok_or_else(|| invalid("history index overflow"))?;
        current.next = Some(format!("emissions_{index}"));
        d.add_attribute(
            &target,
            GROUP,
            &name,
            &serde_json::to_string(&current).map_err(invalid)?,
        )?;
        remaining = rest;
    }
    stamp(d, now)
}
pub fn materials(d: &Design) -> DesignResult<Vec<CustomMaterial>> {
    let Some(data) = read(d, &AttributeTarget::Design, GROUP, "material_store_0")? else {
        return Ok(vec![]);
    };
    serde_json::from_str(&data).map_err(invalid)
}
pub fn save_materials(d: &mut Design, materials: &[CustomMaterial], now: f64) -> DesignResult<()> {
    d.add_attribute(
        &AttributeTarget::Design,
        GROUP,
        "material_store_0",
        &serde_json::to_string(materials).map_err(invalid)?,
    )?;
    stamp(d, now)
}

/// Merge pending proxy records after resolving each occurrence to its native body.
pub fn migrate(
    d: &mut Design,
    proxies: impl IntoIterator<Item = (BodyKey, Lookup)>,
    now: f64,
) -> DesignResult<usize> {
    let since = read(d, &AttributeTarget::Design, META, "metadata")?
        .map(|text| serde_json::from_str::<Value>(&text))
        .transpose()
        .map_err(invalid)?
        .and_then(|v| v["last_written_timestamp"].as_f64())
        .unwrap_or(0.);
    let mut groups = std::collections::HashMap::<BodyKey, Vec<_>>::new();
    for (body, row) in proxies {
        let time = chrono::DateTime::parse_from_rfc3339(&row.timestamp)
            .map(|t| t.timestamp_micros())
            .or_else(|_| {
                chrono::NaiveDateTime::parse_from_str(&row.timestamp, "%Y-%m-%dT%H:%M:%S%.f")
                    .map(|t| t.and_utc().timestamp_micros())
            })
            .map_err(invalid)?;
        if time as f64 / 1e6 > since {
            groups.entry(body).or_default().push((time, row));
        }
    }
    let mut count = 0;
    for (body, mut rows) in groups {
        rows.sort_by_key(|(time, _)| *time);
        let rows: Vec<_> = rows.into_iter().map(|(_, row)| row).collect();
        append(d, body, &rows, now)?;
        count += rows.len();
    }
    Ok(count)
}
