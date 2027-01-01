//! Reads AP242 semantic PMI back into semantic extension data on each part: shape
//! aspects (with the faces their usages name), datum features, datums, dimensional
//! sizes and locations with values and tolerances, geometric tolerances with datum
//! systems and zones, and semantic-text notes. Ids are the file name, a hyphen and the
//! entity number; `ID_ATTRIBUTE`s are not read.

use std::collections::HashMap;

use super::super::p21::{Exchange, Param};
use super::super::write::pmi::{LOCATION_NAMES, SIZE_NAMES, zone_form_of};
use super::{Links, Reader, rep_items, shape_product};
use crate::atf::extension::{ExtensionData, ExtensionDataContent};
use crate::atf::model::Universe;
use crate::ext::pmi::{
    AreaUnit, AreaUnitKind, GeometricTolerance, Measure, MeasureWithTolerance, PlusMinusTolerance,
    PmiObject, PmiObjectKind, ProjectedToleranceZone, SemanticExtensionData, SubEntityRef,
    ToleranceCharacteristic,
};
use crate::units::AtfUnit;

/// The unit of a measure: a length unit matched by its size, or a plane-angle unit.
fn measure_unit(ex: &Exchange, unit: u64) -> Option<AtfUnit> {
    if ex.is(unit, "PLANE_ANGLE_UNIT") {
        let f = super::angle_factor(ex, unit)?;
        return [AtfUnit::Radian, AtfUnit::Degree]
            .into_iter()
            .find(|u| (u.factor_to(AtfUnit::Radian) - f).abs() <= 1e-9 * f.abs().max(1.0));
    }
    let f = super::length_factor(ex, unit)?;
    [
        AtfUnit::Millimeter,
        AtfUnit::Centimeter,
        AtfUnit::Meter,
        AtfUnit::Inch,
        AtfUnit::Foot,
    ]
    .into_iter()
    .find(|u| (u.factor_to(AtfUnit::Centimeter) - f).abs() <= 1e-9 * f)
}

/// The measure of a measure-with-unit instance (value and unit; the value stays in
/// its own unit).
fn measure(ex: &Exchange, id: u64) -> Option<Measure> {
    let r = ex
        .get(id)?
        .iter()
        .find(|r| r.name.ends_with("MEASURE_WITH_UNIT") && !r.params.is_empty())?;
    Some(Measure {
        nominal: r.params.first()?.as_f64()?,
        unit: r
            .params
            .get(1)
            .and_then(Param::as_ref)
            .and_then(|u| measure_unit(ex, u)),
    })
}

fn opt_measure(ex: &Exchange, p: Option<&Param>) -> Option<Measure> {
    measure(ex, p?.as_ref()?)
}

struct Ctx<'e> {
    ex: &'e Exchange,
    key: &'e str,
    faces: &'e HashMap<u64, (String, String)>,
}

impl Ctx<'_> {
    fn id(&self, entity: u64) -> String {
        format!("{}-{entity}", self.key)
    }

    /// The faces a usage of `aspect` names (specific or identified usages).
    fn usage(&self, aspect: u64) -> Option<(u64, Vec<SubEntityRef>)> {
        for kind in [
            "GEOMETRIC_ITEM_SPECIFIC_USAGE",
            "ITEM_IDENTIFIED_REPRESENTATION_USAGE",
        ] {
            for u in self.ex.all(kind) {
                let Some(r) = self.ex.record(u, kind) else {
                    continue;
                };
                if r.params.get(2).and_then(Param::as_ref) != Some(aspect) {
                    continue;
                }
                let items: Vec<u64> = match r.params.get(4) {
                    Some(Param::Ref(i)) => vec![*i],
                    Some(Param::List(l)) => l.iter().filter_map(Param::as_ref).collect(),
                    _ => Vec::new(),
                };
                let refs = items
                    .iter()
                    .filter_map(|i| self.faces.get(i))
                    .map(|(body, sub)| SubEntityRef {
                        path: vec![body.clone()],
                        sub_entity_id: sub.clone(),
                    })
                    .collect();
                return Some((u, refs));
            }
        }
        None
    }

    /// The product definition a shape aspect's `of_shape` stands for.
    fn product_of(&self, aspect: u64) -> Option<u64> {
        let r = self.ex.get(aspect)?.iter().find(|r| {
            matches!(
                r.name.as_str(),
                "SHAPE_ASPECT" | "DATUM" | "DATUM_FEATURE" | "COMPOSITE_GROUP_SHAPE_ASPECT"
            ) || r.name.ends_with("SHAPE_ASPECT")
        })?;
        shape_product(self.ex, r.params.get(2)?.as_ref()?)
    }

    fn text(r: &super::super::p21::Record, i: usize) -> String {
        r.params
            .get(i)
            .and_then(Param::as_str)
            .unwrap_or_default()
            .to_string()
    }

    /// The nominal value and tolerance of a size or location.
    fn value(&self, dim: u64) -> MeasureWithTolerance {
        let mut value = Measure {
            nominal: 0.0,
            unit: None,
        };
        for dcr in self.ex.all("DIMENSIONAL_CHARACTERISTIC_REPRESENTATION") {
            let Some(r) = self
                .ex
                .record(dcr, "DIMENSIONAL_CHARACTERISTIC_REPRESENTATION")
            else {
                continue;
            };
            if r.params.first().and_then(Param::as_ref) != Some(dim) {
                continue;
            }
            let Some(rep) = r.params.get(1).and_then(Param::as_ref) else {
                continue;
            };
            for it in rep_items(self.ex, rep) {
                let named = self
                    .ex
                    .record(it, "REPRESENTATION_ITEM")
                    .and_then(|r| r.params.first())
                    .and_then(Param::as_str);
                if named == Some("nominal value")
                    && let Some(m) = measure(self.ex, it)
                {
                    value = m;
                }
            }
        }
        let tolerance = self
            .ex
            .all("PLUS_MINUS_TOLERANCE")
            .into_iter()
            .find_map(|t| {
                let r = self.ex.record(t, "PLUS_MINUS_TOLERANCE")?;
                if r.params.get(1).and_then(Param::as_ref) != Some(dim) {
                    return None;
                }
                let tv = self
                    .ex
                    .record(r.params.first()?.as_ref()?, "TOLERANCE_VALUE")?;
                Some(PlusMinusTolerance {
                    lower: opt_measure(self.ex, tv.params.first())?.nominal,
                    upper: opt_measure(self.ex, tv.params.get(1))?.nominal,
                })
            });
        MeasureWithTolerance { value, tolerance }
    }
}

/// Reads the semantic PMI of the file and attaches it to the part nodes.
pub(super) fn attach(
    u: &mut Universe,
    rd: &Reader<'_>,
    links: &Links<'_>,
    faces: &HashMap<u64, (String, String)>,
    key: &str,
) {
    let ex = rd.ex;
    let c = Ctx { ex, key, faces };
    let mut per_pd: Vec<(u64, SemanticExtensionData)> = Vec::new();
    let mut add = |pd: Option<u64>, o: PmiObject| {
        let Some(pd) = pd else {
            return;
        };
        match per_pd.iter_mut().find(|(p, _)| *p == pd) {
            Some((_, d)) => d.add_object(o),
            None => {
                let mut d = SemanticExtensionData::default();
                d.add_object(o);
                per_pd.push((pd, d));
            }
        }
    };
    let base = |id: String, name: String, description: String, kind| PmiObject {
        id,
        name,
        description,
        attributes: Vec::new(),
        kind,
    };
    for &e in &ex.order {
        let Some(recs) = ex.get(e) else {
            continue;
        };
        let first = recs[0].name.as_str();
        let r = &recs[0];
        if recs.len() == 1 && first.ends_with("SHAPE_ASPECT") {
            let items = c.usage(e).map(|(_, f)| f).unwrap_or_default();
            add(
                c.product_of(e),
                base(
                    c.id(e),
                    Ctx::text(r, 0),
                    Ctx::text(r, 1),
                    PmiObjectKind::ShapeAspect {
                        items,
                        whole_component: false,
                    },
                ),
            );
        } else if first == "DATUM_FEATURE" {
            let pd = c.product_of(e);
            let target_id = match c.usage(e) {
                Some((u, items)) => {
                    // The faces become a shape aspect named after the usage.
                    add(
                        pd,
                        base(
                            c.id(u),
                            String::new(),
                            String::new(),
                            PmiObjectKind::ShapeAspect {
                                items,
                                whole_component: false,
                            },
                        ),
                    );
                    c.id(u)
                }
                None => String::new(),
            };
            add(
                pd,
                base(
                    c.id(e),
                    Ctx::text(r, 0),
                    Ctx::text(r, 1),
                    PmiObjectKind::DatumFeature { target_id },
                ),
            );
        } else if first == "DATUM" {
            let feature_id = ex
                .all("SHAPE_ASPECT_RELATIONSHIP")
                .into_iter()
                .find_map(|s| {
                    let sr = ex.record(s, "SHAPE_ASPECT_RELATIONSHIP")?;
                    let relating = sr.params.get(2)?.as_ref()?;
                    (sr.params.get(3)?.as_ref()? == e && ex.is(relating, "DATUM_FEATURE"))
                        .then(|| c.id(relating))
                })
                .unwrap_or_default();
            add(
                c.product_of(e),
                base(
                    c.id(e),
                    Ctx::text(r, 0),
                    Ctx::text(r, 1),
                    PmiObjectKind::Datum {
                        label: Ctx::text(r, 4),
                        feature_id,
                    },
                ),
            );
        } else if let Some(size) = ex
            .record(e, "DIMENSIONAL_SIZE")
            .or_else(|| ex.record(e, "DIMENSIONAL_SIZE_WITH_PATH"))
            .or_else(|| ex.record(e, "ANGULAR_SIZE"))
        {
            let Some(target) = size.params.first().and_then(Param::as_ref) else {
                continue;
            };
            let sname = Ctx::text(size, 1);
            let subtype = SIZE_NAMES
                .iter()
                .position(|n| *n == sname)
                .and_then(|k| i32::try_from(k).ok());
            add(
                c.product_of(target),
                base(
                    c.id(e),
                    sname,
                    String::new(),
                    PmiObjectKind::DimensionalSize {
                        subtype,
                        target_id: c.id(target),
                        value: c.value(e),
                    },
                ),
            );
        } else if let Some(loc) = ex
            .record(e, "DIMENSIONAL_LOCATION")
            .or_else(|| ex.record(e, "DIMENSIONAL_LOCATION_WITH_PATH"))
            .or_else(|| ex.record(e, "DIRECTED_DIMENSIONAL_LOCATION"))
            .or_else(|| ex.record(e, "ANGULAR_LOCATION"))
        {
            let (Some(a), Some(b)) = (
                loc.params.get(2).and_then(Param::as_ref),
                loc.params.get(3).and_then(Param::as_ref),
            ) else {
                continue;
            };
            let lname = Ctx::text(loc, 0);
            let subtype = LOCATION_NAMES
                .iter()
                .position(|n| *n == lname)
                .filter(|&k| k > 0)
                .and_then(|k| i32::try_from(k).ok());
            add(
                c.product_of(a),
                base(
                    c.id(e),
                    lname,
                    Ctx::text(loc, 1),
                    PmiObjectKind::DimensionalLocation {
                        subtype,
                        relating_id: c.id(a),
                        related_id: c.id(b),
                        value: c.value(e),
                        in_hole_pattern: false,
                    },
                ),
            );
        } else if let Some(gt) = ex.record(e, "GEOMETRIC_TOLERANCE") {
            let Some(characteristic) = ToleranceCharacteristic::ALL
                .into_iter()
                .find(|k| ex.is(e, k.step_entity()))
            else {
                continue;
            };
            let Some(target) = gt.params.get(3).and_then(Param::as_ref) else {
                continue;
            };
            let datum_references = ex
                .record(e, "GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE")
                .and_then(|d| d.params.first())
                .and_then(Param::as_list)
                .and_then(|l| l.first())
                .and_then(Param::as_ref)
                .and_then(|ds| ex.record(ds, "DATUM_SYSTEM"))
                .and_then(|ds| ds.params.get(4))
                .and_then(Param::as_list)
                .map(|cs| {
                    cs.iter()
                        .filter_map(Param::as_ref)
                        .filter_map(|cmp| {
                            ex.record(cmp, "DATUM_REFERENCE_COMPARTMENT")
                                .or_else(|| ex.record(cmp, "DATUM_REFERENCE_ELEMENT"))?
                                .params
                                .get(4)?
                                .as_ref()
                        })
                        .map(|d| c.id(d))
                        .collect()
                })
                .unwrap_or_default();
            let length_unit = opt_measure(
                ex,
                ex.record(e, "GEOMETRIC_TOLERANCE_WITH_DEFINED_UNIT")
                    .and_then(|r| r.params.first()),
            );
            let area_unit = ex
                .record(e, "GEOMETRIC_TOLERANCE_WITH_DEFINED_AREA_UNIT")
                .map(|a| AreaUnit {
                    kind: match a.params.first().and_then(Param::as_enum) {
                        Some("RECTANGULAR") => AreaUnitKind::Rectangular,
                        Some("CIRCULAR") => AreaUnitKind::Circular,
                        _ => AreaUnitKind::Square,
                    },
                    size: length_unit,
                    second_size: opt_measure(ex, a.params.get(1)),
                });
            let zone = ex.all("TOLERANCE_ZONE").into_iter().find(|z| {
                ex.record(*z, "TOLERANCE_ZONE")
                    .and_then(|r| r.params.get(4))
                    .and_then(Param::as_list)
                    .is_some_and(|l| l.iter().any(|p| p.as_ref() == Some(e)))
            });
            let zone_form = zone
                .and_then(|z| ex.record(z, "TOLERANCE_ZONE")?.params.get(5)?.as_ref())
                .and_then(|f| ex.record(f, "TOLERANCE_ZONE_FORM"))
                .and_then(|f| zone_form_of(&Ctx::text(f, 0)));
            let projected = zone.and_then(|z| {
                ex.all("PROJECTED_ZONE_DEFINITION")
                    .into_iter()
                    .find_map(|p| {
                        let r = ex.record(p, "PROJECTED_ZONE_DEFINITION")?;
                        (r.params.first()?.as_ref()? == z).then(|| ProjectedToleranceZone {
                            length: opt_measure(ex, r.params.get(3)),
                            origin_id: r
                                .params
                                .get(2)
                                .and_then(Param::as_ref)
                                .map(|a| c.id(a))
                                .unwrap_or_default(),
                        })
                    })
            });
            let g = GeometricTolerance {
                characteristic,
                magnitude: opt_measure(ex, gt.params.get(2)),
                max_upper: opt_measure(
                    ex,
                    ex.record(e, "GEOMETRIC_TOLERANCE_WITH_MAXIMUM_TOLERANCE")
                        .and_then(|r| r.params.first()),
                ),
                displacement: opt_measure(
                    ex,
                    ex.record(e, "UNEQUALLY_DISPOSED_GEOMETRIC_TOLERANCE")
                        .and_then(|r| r.params.first()),
                ),
                length_unit: if area_unit.is_some() {
                    None
                } else {
                    length_unit
                },
                area_unit,
                zone_form,
                projected,
                toleranced_id: c.id(target),
                datum_references,
            };
            add(
                c.product_of(target),
                base(
                    c.id(e),
                    Ctx::text(gt, 0),
                    Ctx::text(gt, 1),
                    PmiObjectKind::GeometricTolerance(g),
                ),
            );
        } else if first == "PROPERTY_DEFINITION" && Ctx::text(r, 0) == "semantic text" {
            let Some(def) = r.params.get(2).and_then(Param::as_ref) else {
                continue;
            };
            // The part: the definition itself, or the part of the PMI entity.
            let (pd, target_id) = if super::product_definition(ex, def).is_some() {
                (Some(def), String::new())
            } else {
                let pd = c.product_of(def).or_else(|| {
                    // Sizes, locations and tolerances: the part of their aspect.
                    let rr = ex.get(def)?.iter().find_map(|x| match x.name.as_str() {
                        "DIMENSIONAL_SIZE" => x.params.first()?.as_ref(),
                        "DIMENSIONAL_LOCATION" => x.params.get(2)?.as_ref(),
                        "GEOMETRIC_TOLERANCE" => x.params.get(3)?.as_ref(),
                        _ => None,
                    })?;
                    c.product_of(rr)
                });
                (pd, c.id(def))
            };
            let texts: Vec<(u64, String)> = ex
                .all("PROPERTY_DEFINITION_REPRESENTATION")
                .into_iter()
                .filter_map(|pdr| {
                    let x = ex.record(pdr, "PROPERTY_DEFINITION_REPRESENTATION")?;
                    (x.params.first()?.as_ref()? == e).then_some(x.params.get(1)?.as_ref()?)
                })
                .flat_map(|rep| rep_items(ex, rep))
                .filter_map(|it| {
                    let d = ex.record(it, "DESCRIPTIVE_REPRESENTATION_ITEM")?;
                    Some((it, Ctx::text(d, 1)))
                })
                .collect();
            match texts.as_slice() {
                [] => {}
                [(_, t)] => add(
                    pd,
                    base(
                        c.id(e),
                        String::new(),
                        String::new(),
                        PmiObjectKind::SimpleNote {
                            text: t.clone(),
                            target_id,
                            anchor: cw_math::Point3::new(0.0, 0.0, 0.0),
                        },
                    ),
                ),
                many => {
                    let mut items = Vec::new();
                    for (it, t) in many {
                        items.push(c.id(*it));
                        add(
                            pd,
                            base(
                                c.id(*it),
                                String::new(),
                                String::new(),
                                PmiObjectKind::SimpleNote {
                                    text: t.clone(),
                                    target_id: target_id.clone(),
                                    anchor: cw_math::Point3::new(0.0, 0.0, 0.0),
                                },
                            ),
                        );
                    }
                    add(
                        pd,
                        base(
                            c.id(e),
                            String::new(),
                            String::new(),
                            PmiObjectKind::GeneralNote { items },
                        ),
                    );
                }
            }
        }
    }
    for (pd, data) in per_pd {
        let Some(&node) = links.parts.get(&pd) else {
            continue;
        };
        u.node_mut(node).extensions.push(ExtensionDataContent::new(
            SemanticExtensionData::TYPE_ID,
            data.to_bytes(),
        ));
    }
}
