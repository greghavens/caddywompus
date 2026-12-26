//! Turning Materials API assets back into library-package records: used when an asset is
//! written into a writable package (the favourites library).
//!
//! An asset becomes one package asset per stored record: the asset itself under the id it
//! is given, then every asset it links, depth first in link order. A linked asset's id is
//! the linking asset's id without its `:` part, then `_`, the linking property's id, `_n`
//! for the n-th link of that property (none for the first), `:` and the linked asset's own
//! id without its `:` part. A material's `physmat_aspects` links follow its stored aspect
//! order.
//!
//! Each record lists the declarations of the asset's schema chain (see
//! [`crate::libpackage::record_properties`]). The header declarations take the asset's
//! header: `UIName` the name, `keyword` and `category` the lists, `description`,
//! `thumbnail` the stored paths, `VersionGUID` and `Hidden`. Every other declaration takes
//! the asset property with its id, converted to the declaration's kind: text kinds store
//! their text, `TextureURI` its path (none when empty), `Boolean`, `Integer`, `Choice`,
//! `Color` and `Vector3` their values, `Float` and `Distance` their value with the code of
//! the property's unit when the declaration has a unit. Multi-valued declarations store
//! every value. A connection is stored when it is enabled or links an asset.

use std::collections::BTreeMap;

use super::asset::{ApiAsset, ApiProperty, Aspect, PropValue};
use super::native::schema_type;
use crate::error::{MaterialsError, Result};
use crate::libpackage::{PackageAsset, TocEntry, record_properties};
use crate::store::{Connection, Schema, SchemaProperty, StoreProperty, StoreValue};

fn bad(msg: String) -> MaterialsError {
    MaterialsError::MalformedDocument(msg)
}

fn own_id(id: &str) -> &str {
    id.rsplit(':').next().unwrap_or(id)
}

fn prefix(id: &str) -> &str {
    id.split(':').next().unwrap_or(id)
}

fn link_id(owner: &str, property: &str, n: usize, child: &str) -> String {
    let nth = if n == 0 {
        String::new()
    } else {
        format!("_{n}")
    };
    format!("{}_{property}{nth}:{}", prefix(owner), own_id(child))
}

fn text_list(l: &[String]) -> StoreValue {
    StoreValue::Multi(l.iter().cloned().map(StoreValue::Text).collect())
}

fn value_of(p: &ApiProperty, d: &SchemaProperty) -> Result<Option<StoreValue>> {
    let many = |v: Vec<StoreValue>| -> StoreValue {
        if d.is_multiple() {
            StoreValue::Multi(v)
        } else {
            v.into_iter()
                .next()
                .unwrap_or(StoreValue::Multi(Vec::new()))
        }
    };
    let unit = || -> Result<u32> {
        let name = p.unit.as_deref().unwrap_or("");
        cw_units::material::unit_by_global_name(name)
            .map(|u| u.id())
            .ok_or_else(|| bad(format!("property {}: unknown unit {name:?}", p.id)))
    };
    let mismatch = || bad(format!("property {}: value does not fit {}", p.id, d.kind));
    Ok(Some(match (d.kind.as_str(), &p.value) {
        ("Reference", _) => return Ok(None),
        ("TextureURI", PropValue::Str(s)) => StoreValue::PackageTexture(if s.is_empty() {
            Vec::new()
        } else {
            vec![s.clone()]
        }),
        ("String" | "URL" | "Uuid" | "ui" | "implementation", PropValue::Str(s)) => {
            many(vec![StoreValue::Text(s.clone())])
        }
        ("String" | "URL" | "Uuid" | "ui" | "implementation", PropValue::None) => {
            many(vec![StoreValue::Text(String::new())])
        }
        ("Boolean", PropValue::Bool(b)) => StoreValue::Bool(u8::from(*b)),
        ("Integer", PropValue::Ints(v)) => many(
            v.iter()
                .map(|i| {
                    i32::try_from(*i)
                        .map(StoreValue::Int)
                        .map_err(|_| mismatch())
                })
                .collect::<Result<_>>()?,
        ),
        ("Choice", PropValue::Choice(c)) => {
            StoreValue::Int(i32::try_from(*c).map_err(|_| mismatch())?)
        }
        ("Float" | "Distance", PropValue::Floats(v)) => {
            let code = if d.has_unit() { Some(unit()?) } else { None };
            many(
                v.iter()
                    .map(|f| match code {
                        Some(unit) => StoreValue::Measured { unit, value: *f },
                        None => StoreValue::Number(*f),
                    })
                    .collect(),
            )
        }
        ("Color", PropValue::Colors(v)) => many(v.iter().map(|c| StoreValue::Color(*c)).collect()),
        ("Vector3", PropValue::Vectors(v)) => {
            many(v.iter().map(|c| StoreValue::Vector(*c)).collect())
        }
        _ => return Err(mismatch()),
    }))
}

/// Convert `asset`, stored under `id`, and every asset it links into package assets, in the
/// order described in the module documentation.
///
/// # Errors
/// A schema of the chain is missing, or a property does not fit its declaration.
pub fn package_assets(
    asset: &ApiAsset,
    id: &str,
    schemas: &BTreeMap<String, Schema>,
) -> Result<Vec<PackageAsset>> {
    let mut out = Vec::new();
    push(asset, id, schemas, &mut out)?;
    Ok(out)
}

fn push(
    a: &ApiAsset,
    id: &str,
    schemas: &BTreeMap<String, Schema>,
    out: &mut Vec<PackageAsset>,
) -> Result<()> {
    let schema = format!("{}Schema", a.schema);
    let (def, inst) = record_properties(schemas, &schema)?;
    let at = out.len();
    out.push(PackageAsset {
        entry: TocEntry {
            id: id.to_owned(),
            kind: schema_type(schemas, &schema),
            definition_block: u32::MAX,
            instance_block: u32::MAX,
            schema: schema.clone(),
        },
        definition: Vec::new(),
        instance: Vec::new(),
    });
    let mut children: Vec<(String, &ApiAsset)> = Vec::new();
    let mut record = |decls: &[&SchemaProperty]| -> Result<Vec<StoreProperty>> {
        let mut props = Vec::new();
        for d in decls {
            let header = match d.id.as_str() {
                "UIName" => Some(StoreValue::Text(a.name.to_string_lossy())),
                "keyword" => Some(text_list(&a.keywords)),
                "category" => Some(text_list(&a.categories)),
                "description" => Some(StoreValue::Text(a.description.clone())),
                "thumbnail" => Some(text_list(&a.thumbnail_paths)),
                "VersionGUID" => Some(StoreValue::Text(a.version_guid.clone())),
                "Hidden" => Some(StoreValue::Bool(u8::from(a.hidden))),
                _ => None,
            };
            if let Some(v) = header {
                props.push(StoreProperty {
                    id: d.id.clone(),
                    value: Some(v),
                    connection: None,
                });
                continue;
            }
            let p = a
                .property(&d.id)
                .ok_or_else(|| bad(format!("asset {id}: no property {}", d.id)))?;
            let value = value_of(p, d)?;
            let connection = if !d.allows_connections() {
                None
            } else if d.id == "physmat_aspects" {
                let linked: Vec<&ApiAsset> = if a.aspects.is_empty() {
                    a.appearance
                        .as_deref()
                        .into_iter()
                        .chain(&a.parts)
                        .chain(&a.other_aspects)
                        .collect()
                } else {
                    a.aspects
                        .iter()
                        .filter_map(|x| match x {
                            Aspect::Appearance => a.appearance.as_deref(),
                            Aspect::Part(i) => a.parts.get(*i),
                            Aspect::Other(i) => a.other_aspects.get(*i),
                        })
                        .collect()
                };
                let names = linked
                    .iter()
                    .enumerate()
                    .map(|(n, c)| {
                        let cid = link_id(id, &d.id, n, &c.id);
                        children.push((cid.clone(), c));
                        cid
                    })
                    .collect::<Vec<_>>();
                (!names.is_empty()).then_some(Connection {
                    enabled: 1,
                    assets: names,
                })
            } else {
                match &p.connection {
                    Some(c) if c.enabled || !c.assets.is_empty() => Some(Connection {
                        enabled: u8::from(c.enabled),
                        assets: c
                            .assets
                            .iter()
                            .enumerate()
                            .map(|(n, t)| {
                                let cid = link_id(id, &d.id, n, &t.id);
                                children.push((cid.clone(), t));
                                cid
                            })
                            .collect(),
                    }),
                    _ => None,
                }
            };
            props.push(StoreProperty {
                id: d.id.clone(),
                value,
                connection,
            });
        }
        Ok(props)
    };
    let definition = record(&def)?;
    let instance = record(&inst)?;
    out[at].definition = definition;
    out[at].instance = instance;
    for (cid, c) in children {
        push(c, &cid, schemas, out)?;
    }
    Ok(())
}
