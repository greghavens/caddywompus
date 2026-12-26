//! CSV interchange for local process measurements and custom materials.
use super::{history::*, *};
use crate::csv::{parse_rows, write_field};
use chrono::{DateTime, NaiveDateTime};
use std::collections::HashSet;

fn bad() -> DesignError {
    DesignError::bad_call("invalid impact CSV")
}
fn read(bytes: &[u8], skip_spaces: bool) -> DesignResult<Vec<Vec<String>>> {
    let decoded = match std::str::from_utf8(bytes) {
        Ok(text) => text.into(),
        Err(e) if e.valid_up_to() >= 8192 => return Err(bad()),
        Err(_) => {
            if bytes
                .iter()
                .take(8192)
                .any(|b| matches!(b, 0x81 | 0x8d | 0x8f | 0x90 | 0x9d))
            {
                std::borrow::Cow::Owned(bytes.iter().copied().map(char::from).collect())
            } else {
                encoding_rs::WINDOWS_1252
                    .decode_without_bom_handling(bytes)
                    .0
            }
        }
    };
    parse_rows(&decoded, skip_spaces).ok_or_else(bad)
}
fn line(out: &mut String, cells: impl IntoIterator<Item = String>) {
    for (i, value) in cells.into_iter().enumerate() {
        if i != 0 {
            out.push(',');
        }
        write_field(out, &value);
    }
    out.push_str("\r\n");
}

pub fn custom_csv(materials: &[CustomMaterial]) -> String {
    let mut out = "name,co2e_per_kg,most_resembling_material,density\r\n".to_string();
    if materials.is_empty() {
        out.push_str("Dummy_material,1.0000,Steel,2.0000\r\n");
    }
    for m in materials {
        line(
            &mut out,
            [
                m.name.clone(),
                format!("{:.4}", m.co2e_per_kg),
                format!("{:?}", m.most_resembling_material),
                format!("{:.4}", m.density),
            ],
        );
    }
    out
}
pub fn import_custom(bytes: &[u8], list: &mut Vec<CustomMaterial>) -> DesignResult<Option<usize>> {
    let records = read(bytes, true)?;
    let Some(header) = records.first() else {
        return Ok(None);
    };
    if header.len() == 1 && header[0].is_empty() {
        return Ok(None);
    }
    if header.len() < 4 {
        return Err(bad());
    }
    let mut columns = [None; 4];
    for (i, field) in header.iter().enumerate() {
        let field = field.to_lowercase();
        let k = if field.contains("nam") {
            0
        } else if field.contains("co2") {
            1
        } else if ["mos", "mst", "resem", "material"]
            .iter()
            .any(|v| field.contains(v))
        {
            2
        } else if field.contains("dens") {
            3
        } else {
            return Err(bad());
        };
        columns[k] = Some(i);
    }
    let before = list.len();
    let [Some(name), Some(co2), Some(like), Some(density)] = columns else {
        return Ok(Some(0));
    };
    for record in &records[1..] {
        let get = |i: usize| record.get(i).map_or("", |v| v.trim());
        let (Ok(co2e_per_kg), Ok(density)) = (get(co2).parse::<f64>(), get(density).parse::<f64>())
        else {
            continue;
        };
        if get(name).is_empty()
            || ![co2e_per_kg, density]
                .into_iter()
                .all(|v| (0.01..=100.).contains(&v))
        {
            continue;
        }
        let mut value = get(like).to_string();
        let mut material = None;
        for m in Material::ALL {
            let key = format!("{m:?}");
            if value.to_lowercase().contains(&key.to_lowercase()) {
                value = key;
                material = Some(m);
            }
        }
        let Some(most_resembling_material) = material else {
            continue;
        };
        let base = get(name);
        let mut name = base.to_string();
        let mut n = 1;
        while list.iter().any(|m| m.name == name) {
            name = format!("{base} ({n})");
            n += 1;
        }
        let id = list
            .iter()
            .map(|m| m.id)
            .max()
            .unwrap_or(0)
            .checked_add(1)
            .ok_or_else(bad)?;
        list.push(CustomMaterial {
            id,
            name,
            co2e_per_kg,
            most_resembling_material,
            density,
        });
    }
    list.sort_by(|a, b| a.name.cmp(&b.name));
    Ok(Some(list.len() - before))
}

fn range(s: &str) -> (f64, f64) {
    if s.is_empty() || s == "< 0.01" {
        return (0., 0.009);
    }
    let text = s.replace('—', "-");
    let split: Vec<_> = text.split('-').collect();
    if let [a, b] = split.as_slice() {
        return a
            .trim()
            .parse()
            .ok()
            .zip(b.trim().parse().ok())
            .unwrap_or_default();
    }
    let v = s.parse().unwrap_or(0.);
    (v, v)
}
fn time(s: &str) -> Option<NaiveDateTime> {
    DateTime::parse_from_rfc3339(s)
        .ok()
        .map(|t| t.naive_local())
        .or_else(|| {
            [
                "%m/%d/%y %H:%M:%S",
                "%Y-%m-%dT%H:%M:%S%.f",
                "%Y-%m-%d %H:%M:%S",
                "%m/%d/%Y %H:%M:%S",
                "%d/%m/%Y %H:%M:%S",
            ]
            .iter()
            .find_map(|fmt| NaiveDateTime::parse_from_str(s, fmt).ok())
        })
}
const PROCESSES: [(Process, &str); 10] = [
    (Process::CNCMilling, "CNC Milling"),
    (Process::CNCTurning, "CNC Turning"),
    (Process::DED, "Directed Energy Deposition"),
    (Process::FFF, "Fused Filament Fabrication"),
    (Process::LPBF, "Laser Powder Bed Fusion"),
    (Process::MetalBinderJetting, "Metal Binder Jetting"),
    (
        Process::PolymerInjectionMolding,
        "Polymer Injection Molding",
    ),
    (Process::SLA, "Stereolithography"),
    (Process::SLS, "Selective Laser Sintering"),
    (Process::SheetMetalFabrication, "Sheet Metal Fabrication"),
];
fn signature(values: [f64; 3]) -> [String; 3] {
    values.map(|v| format!("{v:.6}"))
}
fn material_name(m: Material) -> String {
    if m == Material::StainlessSteel {
        "Stainless Steel".into()
    } else {
        format!("{m:?}")
    }
}

pub fn import_history(
    bytes: &[u8],
    existing: &[Lookup],
    now: NaiveDateTime,
) -> DesignResult<Vec<Lookup>> {
    let rows = read(bytes, false)?;
    if rows.first().is_none_or(|h| h.len() < 10) {
        return Err(bad());
    }
    let mut seen: HashSet<_> = existing
        .iter()
        .map(|row| {
            signature([
                row.quantity.mass_in_kgs,
                row.emissions.min_co2e_in_kgs,
                row.emissions.max_co2e_in_kgs,
            ])
        })
        .collect();
    let mut pending = vec![];
    for cells in rows.iter().skip(1).filter(|r| r.len() >= 10) {
        let get = |i: usize| cells[i].trim();
        let Ok(mass) = get(1).parse::<f64>() else {
            continue;
        };
        let (min, max) = range(get(2));
        if ![mass, min, max].iter().all(|v| v.is_finite())
            || !seen.insert(signature([mass, min, max]))
        {
            continue;
        }
        let process = PROCESSES
            .iter()
            .find(|(p, n)| *n == get(3) || format!("{p:?}") == get(3))
            .map(|x| x.0);
        let material = if get(7).is_empty() {
            Material::Unknown
        } else {
            Material::ALL
                .into_iter()
                .find(|m| material_name(*m) == get(7))
                .unwrap_or(Material::Custom)
        };
        let region = get(8).replace(' ', "");
        let flags = get(9).to_lowercase();
        let mut names = vec![];
        if flags.contains("stock") {
            names.push("'Stock'");
        }
        if flags.contains("recycling") {
            names.push("'Recycling_Policy'");
        }
        let number = |i| get(i).parse::<f64>().ok().filter(|v| v.is_finite());
        let breakdowns = process
            .into_iter()
            .map(|manufacturing_process| Breakdown {
                manufacturing_process,
                material_emissions: number(5).unwrap_or(0.),
                processing_emissions: number(4),
                transportation_emissions: number(6),
            })
            .collect();
        pending.push(Lookup {
            quantity: Quantity {
                mass_in_kgs: mass,
                material,
                manufacturing_type: process.map(|p| p.category().to_string()),
                manufacturing_region: (!matches!(region.as_str(), "" | "-")).then_some(region),
                manufacturing_process: process,
                bounding_box: None,
                final_volume_in_cm3: None,
                custom_material: (material == Material::Custom).then(|| get(7).into()),
                billet_volume_ovr: None,
                is_energy_recycled: false,
            },
            computed_fields: Computed {
                billet_mass_in_kgs: None,
            },
            emissions: Emissions {
                min_co2e_in_kgs: min,
                max_co2e_in_kgs: max,
                process_breakdowns: breakdowns,
            },
            timestamp: time(get(0))
                .unwrap_or(now)
                .format("%Y-%m-%dT%H:%M:%S%.f")
                .to_string(),
            was_overriden: format!("[{}]", names.join(", ")),
            body_fingerprint: None,
        });
    }
    Ok(pending)
}

const HEADER: [&str; 10] = [
    "Timestamp",
    "Mass (kg)",
    "Impact (kg CO2e)",
    "Process",
    "Processing (kg CO2e)",
    "Material (kg CO2e)",
    "Transport (kg CO2e)",
    "Material",
    "Region",
    "Overrides",
];

fn fields(row: &Lookup) -> [String; 10] {
    let q = &row.quantity;
    let e = &row.emissions;
    let process = q.manufacturing_process;
    let b = e
        .process_breakdowns
        .iter()
        .find(|r| Some(r.manufacturing_process) == process);
    let number = |v: Option<f64>| v.map_or_else(|| "-".into(), |n| format!("{n:.4}"));
    let label = PROCESSES
        .iter()
        .find(|(p, _)| Some(*p) == process)
        .map_or("-", |(_, n)| *n);
    let material = match q.material {
        Material::Custom => q.custom_material.clone().unwrap_or("-".into()),
        Material::Unknown => "-".into(),
        m => material_name(m),
    };
    [
        time(&row.timestamp).map_or_else(
            || row.timestamp.clone(),
            |t| t.format("%m/%d/%y %H:%M:%S").to_string(),
        ),
        number(Some(q.mass_in_kgs)),
        format!("{:.5} — {:.5}", e.min_co2e_in_kgs, e.max_co2e_in_kgs),
        label.into(),
        number(b.and_then(|r| r.processing_emissions)),
        number(b.map(|r| r.material_emissions)),
        number(b.and_then(|r| r.transportation_emissions)),
        material,
        q.manufacturing_region.clone().unwrap_or("-".into()),
        row.was_overriden.clone(),
    ]
}
pub fn history_csv(rows: &[Lookup]) -> String {
    let mut out = String::new();
    line(&mut out, HEADER.map(String::from));
    for row in rows {
        line(&mut out, fields(row));
    }
    out
}
pub fn assembly_csv(rows: &[([String; 3], Lookup)]) -> String {
    let mut out = String::new();
    line(
        &mut out,
        ["First component", "Last component", "Body"]
            .into_iter()
            .chain(HEADER)
            .map(String::from),
    );
    for (path, row) in rows {
        line(&mut out, path.iter().cloned().chain(fields(row)));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn custom_names_validation_and_legacy_encoding() {
        let mut list = vec![];
        let data=b"Material Name,CO2 per kg,Resembling,Dens\r\n \"A,B\",1,StainlessSteel,2\r\n\"A,B\",1,ABS,3\r\nBad,101,Steel,5\r\nCaf\xe9,3,Nylon,1\r\n";
        assert_eq!(import_custom(data, &mut list).unwrap(), Some(3));
        assert_eq!(list[0].name, "A,B");
        assert_eq!(list[0].most_resembling_material, Material::Steel);
        assert_eq!(list[1].name, "A,B (1)");
        assert_eq!(list[2].name, "Café");
        let mut restored = vec![];
        import_custom(custom_csv(&list).as_bytes(), &mut restored).unwrap();
        assert_eq!(restored, list);
        assert_eq!(import_custom(b"", &mut restored).unwrap(), None);
        assert!(import_custom(b"name,co2e,material,unknown", &mut restored).is_err());
    }
    #[test]
    fn history_deduplication_and_assembly() {
        let now = time("2026-01-01T01:02:03").unwrap();
        let input = "a,b,c,d,e,f,g,h,i,j\ninvalid,1.5,1 — 5,CNC Milling,1,,3,-,North America,Recycling Stock\n,1.5000001,1-5,x,,,,,,\nshort\n,3,< 0.01,-,,,,,,";
        let data = import_history(input.as_bytes(), &[], now).unwrap();
        assert_eq!(data.len(), 2);
        assert_eq!(
            data[0].quantity.manufacturing_type.as_deref(),
            Some("Subtractive")
        );
        assert_eq!(data[0].quantity.custom_material.as_deref(), Some("-"));
        assert_eq!(data[0].was_overriden, "['Stock', 'Recycling_Policy']");
        assert_eq!(data[1].emissions.max_co2e_in_kgs, 0.009);
        assert_eq!(range("-5"), (0., 0.));
        let text = history_csv(&data);
        assert!(
            import_history(text.as_bytes(), &data, now)
                .unwrap()
                .is_empty()
        );
        let restored = import_history(text.as_bytes(), &[], now).unwrap();
        assert_eq!(restored[0].timestamp, data[0].timestamp);
        let text = assembly_csv(&[(
            ["Root".into(), "End".into(), "Body, 1".into()],
            data[0].clone(),
        )]);
        let rows = read(text.as_bytes(), false).unwrap();
        assert_eq!(rows[1].len(), 13);
        assert_eq!(rows[1][2], "Body, 1");
    }
}
