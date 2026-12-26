//! AP242 semantic PMI: shape aspects with their face usages, datums, datum features
//! and datum systems, dimensional sizes and locations with their values and plus/minus
//! tolerances, geometric tolerances with their zones, and notes as semantic text
//! properties. Every PMI entity carries its PMI id as an `ID_ATTRIBUTE`; generated
//! datum systems and relationships are numbered file-wide from 1.

use std::collections::HashMap;

use super::Out;
use crate::ext::pmi::{
    AreaUnitKind, GeometricTolerance, Measure, MeasureWithTolerance, PmiObject, PmiObjectKind,
    SemanticExtensionData, ToleranceZoneForm, validate_for_step,
};
use crate::formats::step::p21::{r, real, refs, string};
use crate::units::{AtfUnit, UnitKind};

/// The names of the dimensional-size subtypes by code (a size without subtype uses 0).
pub const SIZE_NAMES: [&str; 14] = [
    "curve length",
    "diameter",
    "spherical diameter",
    "radius",
    "spherical radius",
    "toroidal minor diameter",
    "toroidal major diameter",
    "toroidal minor radius",
    "toroidal major radius",
    "toroidal high major diameter",
    "toroidal low major diameter",
    "toroidal high major radius",
    "toroidal low major radius",
    "thickness",
];

/// The names of the dimensional-location subtypes by code (0 for a plain location).
pub const LOCATION_NAMES: [&str; 10] = [
    "linear distance",
    "linear distance centre outer",
    "linear distance centre inner",
    "linear distance outer centre",
    "linear distance outer outer",
    "linear distance outer inner",
    "linear distance inner centre",
    "linear distance inner outer",
    "linear distance inner inner",
    "curved distance",
];

/// The most datum reference compartments a datum system holds.
pub const MAX_COMPARTMENTS: usize = 3;

/// A face the PMI may refer to: the body key (the body node's persistent id, else its
/// name), the face's sub-entity id, the face entity and the representation of its body.
#[derive(Clone, Debug)]
pub(super) struct FaceRef {
    pub key: String,
    pub sub: String,
    pub face: u64,
    pub rep: u64,
}

/// The file-wide counters and caches of the PMI writer.
#[derive(Debug, Default)]
pub(super) struct Counters {
    datum_systems: u32,
    relationships: u32,
    units: HashMap<i32, u64>,
}

struct Pmi<'d, 'f> {
    data: &'d SemanticExtensionData,
    pd: u64,
    pds: u64,
    faces: &'f [FaceRef],
    done: HashMap<String, u64>,
    systems: Vec<(Vec<String>, u64)>,
    skipped: std::collections::HashSet<String>,
}

/// The unit entity of a measure unit (length or plane angle); units STEP has no
/// entity for here are `None` (the value is then converted, see [`measure`]).
fn unit_entity(o: &mut Out<'_>, c: &mut Counters, unit: AtfUnit) -> Option<u64> {
    if let Some(&u) = c.units.get(&unit.code()) {
        return Some(u);
    }
    let id = match unit {
        AtfUnit::Millimeter
        | AtfUnit::Centimeter
        | AtfUnit::Meter
        | AtfUnit::Inch
        | AtfUnit::Foot => super::length_unit(&mut o.w, unit),
        AtfUnit::Radian => {
            o.w.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))")
        }
        AtfUnit::Degree => {
            let rad =
                o.w.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
            let m = o.w.add(format!(
                "PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE({}),{})",
                real(std::f64::consts::PI / 180.0),
                r(rad)
            ));
            let d = o.w.add("DIMENSIONAL_EXPONENTS(0.,0.,0.,0.,0.,0.,0.)");
            o.w.add(format!(
                "(CONVERSION_BASED_UNIT('DEGREE',{})NAMED_UNIT({})PLANE_ANGLE_UNIT())",
                r(m),
                r(d)
            ))
        }
        _ => return None,
    };
    c.units.insert(unit.code(), id);
    Some(id)
}

/// The value, measure type and unit entity of a measure in its own unit: lengths in a
/// unit without an entity go in centimetres, a measure without a unit in the file's
/// length unit.
fn measure(o: &mut Out<'_>, c: &mut Counters, m: &Measure) -> (f64, &'static str, u64) {
    let unit = m.unit.unwrap_or(o.unit);
    let angle = unit.kind() == UnitKind::Angle;
    let kind = if angle {
        "PLANE_ANGLE_MEASURE"
    } else {
        "LENGTH_MEASURE"
    };
    if let Some(u) = unit_entity(o, c, unit) {
        return (m.nominal, kind, u);
    }
    if angle {
        let rad = unit_entity(o, c, AtfUnit::Radian).unwrap_or_default();
        return (m.nominal * unit.factor_to(AtfUnit::Radian), kind, rad);
    }
    let cm = unit_entity(o, c, AtfUnit::Centimeter).unwrap_or_default();
    (m.nominal * unit.factor_to(AtfUnit::Centimeter), kind, cm)
}

/// A `LENGTH_MEASURE_WITH_UNIT` (or plane-angle) entity.
fn measure_with_unit(o: &mut Out<'_>, c: &mut Counters, m: &Measure) -> u64 {
    let (v, kind, u) = measure(o, c, m);
    o.w.add(format!("{kind}_WITH_UNIT({kind}({}),{})", real(v), r(u)))
}

/// A complex instance from its records, in the alphabetical order the exchange
/// structure requires.
fn complex(mut records: Vec<String>) -> String {
    records.sort();
    format!("({})", records.concat())
}

impl Pmi<'_, '_> {
    fn object(&self, id: &str) -> Option<&PmiObject> {
        self.data.query_object(id)
    }

    /// The faces of a shape aspect's items that were written.
    fn faces_of(&self, id: &str) -> Vec<&FaceRef> {
        let Some(PmiObjectKind::ShapeAspect { items, .. }) = self.object(id).map(|o| &o.kind)
        else {
            return Vec::new();
        };
        items
            .iter()
            .filter_map(|it| {
                self.faces.iter().find(|f| {
                    f.sub == it.sub_entity_id && it.path.last().is_none_or(|k| *k == f.key)
                })
            })
            .collect()
    }

    /// The usage tying an aspect to its faces: a specific usage for one face, an
    /// identified usage for several.
    fn usage(o: &mut Out<'_>, aspect: u64, faces: &[&FaceRef]) {
        match faces {
            [] => {}
            [f] => {
                o.w.add(format!(
                    "GEOMETRIC_ITEM_SPECIFIC_USAGE('','',{},{},{})",
                    r(aspect),
                    r(f.rep),
                    r(f.face)
                ));
            }
            many => {
                let ids: Vec<u64> = many.iter().map(|f| f.face).collect();
                o.w.add(format!(
                    "ITEM_IDENTIFIED_REPRESENTATION_USAGE('','',{},{},{})",
                    r(aspect),
                    r(many[0].rep),
                    refs(&ids)
                ));
            }
        }
    }

    fn id_attribute(o: &mut Out<'_>, value: &str, item: u64) {
        o.w.add(format!("ID_ATTRIBUTE({},{})", string(value), r(item)));
    }

    /// The entity of the object `id`, written on first use; `None` for objects that
    /// are not written (unknown, skipped by validation, or without an entity).
    fn entity(&mut self, o: &mut Out<'_>, c: &mut Counters, id: &str) -> Option<u64> {
        if let Some(&e) = self.done.get(id) {
            return Some(e);
        }
        if self.skipped.contains(id) {
            return None;
        }
        let obj = self.object(id)?.clone();
        let name = string(&obj.name);
        let descr = string(&obj.description);
        let pds = r(self.pds);
        let e = match &obj.kind {
            PmiObjectKind::ShapeAspect { .. } => {
                let e = o.w.add(format!("SHAPE_ASPECT({name},{descr},{pds},.T.)"));
                let faces = self.faces_of(id);
                Self::usage(o, e, &faces);
                e
            }
            PmiObjectKind::DatumFeature { target_id } => {
                let e = o.w.add(format!("DATUM_FEATURE({name},{descr},{pds},.T.)"));
                let faces = self.faces_of(target_id);
                Self::usage(o, e, &faces);
                e
            }
            PmiObjectKind::Datum { label, feature_id } => {
                let e =
                    o.w.add(format!("DATUM('',{descr},{pds},.F.,{})", string(label)));
                self.done.insert(id.to_string(), e);
                Self::id_attribute(o, &obj.id, e);
                if let Some(f) = self.entity(o, c, feature_id) {
                    c.relationships += 1;
                    o.w.add(format!(
                        "SHAPE_ASPECT_RELATIONSHIP({},{descr},{},{})",
                        string(&format!("ShapeAspectRelationship.{}", c.relationships)),
                        r(f),
                        r(e)
                    ));
                }
                return Some(e);
            }
            PmiObjectKind::DimensionalSize {
                subtype,
                target_id,
                value,
            } => {
                let target = self.entity(o, c, target_id)?;
                let code = subtype.unwrap_or(0);
                let sname = usize::try_from(code)
                    .ok()
                    .and_then(|k| SIZE_NAMES.get(k))
                    .copied()
                    .unwrap_or(SIZE_NAMES[0]);
                let e =
                    o.w.add(format!("DIMENSIONAL_SIZE({},{})", r(target), string(sname)));
                self.value(o, c, e, value);
                e
            }
            PmiObjectKind::DimensionalLocation {
                subtype,
                relating_id,
                related_id,
                value,
                ..
            } => {
                let relating = self.entity(o, c, relating_id)?;
                let related = self.entity(o, c, related_id)?;
                let lname = subtype
                    .and_then(|k| usize::try_from(k).ok())
                    .and_then(|k| LOCATION_NAMES.get(k))
                    .copied()
                    .unwrap_or(LOCATION_NAMES[0]);
                let e = o.w.add(format!(
                    "DIMENSIONAL_LOCATION({},{descr},{},{})",
                    string(lname),
                    r(relating),
                    r(related)
                ));
                self.value(o, c, e, value);
                e
            }
            PmiObjectKind::GeometricTolerance(g) => self.tolerance(o, c, &obj, g)?,
            // Notes are written by `notes`; surface textures are not written.
            PmiObjectKind::SimpleNote { .. }
            | PmiObjectKind::GeneralNote { .. }
            | PmiObjectKind::SurfaceTexture { .. } => return None,
        };
        self.done.insert(id.to_string(), e);
        Self::id_attribute(o, &obj.id, e);
        Some(e)
    }

    /// The value of a size or location: the nominal value in a shape dimension
    /// representation, and the plus/minus tolerance when there is one.
    fn value(&self, o: &mut Out<'_>, c: &mut Counters, dim: u64, v: &MeasureWithTolerance) {
        let (x, kind, u) = measure(o, c, &v.value);
        let item = o.w.add(complex(vec![
            format!("{kind}_WITH_UNIT()"),
            "MEASURE_REPRESENTATION_ITEM()".into(),
            format!("MEASURE_WITH_UNIT({kind}({}),{})", real(x), r(u)),
            "REPRESENTATION_ITEM('nominal value')".into(),
        ]));
        let sdr = o.w.add(format!(
            "SHAPE_DIMENSION_REPRESENTATION('',({}),{})",
            r(item),
            r(o.ctx)
        ));
        o.w.add(format!(
            "DIMENSIONAL_CHARACTERISTIC_REPRESENTATION({},{})",
            r(dim),
            r(sdr)
        ));
        if let Some(t) = v.tolerance {
            let bound = |o: &mut Out<'_>, c: &mut Counters, b: f64| {
                measure_with_unit(
                    o,
                    c,
                    &Measure {
                        nominal: b,
                        unit: v.value.unit,
                    },
                )
            };
            let lo = bound(o, c, t.lower);
            let hi = bound(o, c, t.upper);
            let tv = o.w.add(format!("TOLERANCE_VALUE({},{})", r(lo), r(hi)));
            o.w.add(format!("PLUS_MINUS_TOLERANCE({},{})", r(tv), r(dim)));
        }
    }

    /// The datum system of a list of datum references, made once per distinct list.
    fn datum_system(
        &mut self,
        o: &mut Out<'_>,
        c: &mut Counters,
        datums: &[String],
    ) -> Option<u64> {
        if let Some((_, s)) = self.systems.iter().find(|(k, _)| k == datums) {
            return Some(*s);
        }
        let mut compartments = Vec::new();
        for d in datums.iter().take(MAX_COMPARTMENTS) {
            let Some(de) = self.entity(o, c, d) else {
                continue;
            };
            compartments.push(o.w.add(format!(
                "DATUM_REFERENCE_COMPARTMENT('',$,{},.F.,{},$)",
                r(self.pds),
                r(de)
            )));
        }
        if compartments.is_empty() {
            return None;
        }
        c.datum_systems += 1;
        let name = format!("DatumSystem.{}", c.datum_systems);
        let s = o.w.add(format!(
            "DATUM_SYSTEM({},'',{},.F.,{})",
            string(&name),
            r(self.pds),
            refs(&compartments)
        ));
        Self::id_attribute(o, &name, s);
        self.systems.push((datums.to_vec(), s));
        Some(s)
    }

    fn tolerance(
        &mut self,
        o: &mut Out<'_>,
        c: &mut Counters,
        obj: &PmiObject,
        g: &GeometricTolerance,
    ) -> Option<u64> {
        let target = self.entity(o, c, &g.toleranced_id)?;
        let magnitude = g
            .magnitude
            .map_or_else(|| "$".to_string(), |m| r(measure_with_unit(o, c, &m)));
        let mut records = vec![
            format!("{}()", g.characteristic.step_entity()),
            format!(
                "GEOMETRIC_TOLERANCE({},{},{magnitude},{})",
                string(&obj.name),
                string(&obj.description),
                r(target)
            ),
        ];
        if !g.datum_references.is_empty()
            && let Some(ds) = self.datum_system(o, c, &g.datum_references)
        {
            records.push(format!(
                "GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE(({}))",
                r(ds)
            ));
        }
        let unit_size = g.length_unit.or_else(|| g.area_unit.and_then(|a| a.size));
        if let Some(m) = unit_size {
            let u = measure_with_unit(o, c, &m);
            records.push(format!("GEOMETRIC_TOLERANCE_WITH_DEFINED_UNIT({})", r(u)));
        }
        if g.length_unit.is_none()
            && let Some(a) = g.area_unit
        {
            let kind = match a.kind {
                AreaUnitKind::Square => ".SQUARE.",
                AreaUnitKind::Circular => ".CIRCULAR.",
                AreaUnitKind::Rectangular => ".RECTANGULAR.",
            };
            let second = a
                .second_size
                .map_or_else(|| "$".to_string(), |m| r(measure_with_unit(o, c, &m)));
            records.push(format!(
                "GEOMETRIC_TOLERANCE_WITH_DEFINED_AREA_UNIT({kind},{second})"
            ));
        }
        if let Some(m) = g.max_upper {
            let u = measure_with_unit(o, c, &m);
            records.push("GEOMETRIC_TOLERANCE_WITH_MODIFIERS((.MAXIMUM_UPPER_TOLERANCE.))".into());
            records.push(format!(
                "GEOMETRIC_TOLERANCE_WITH_MAXIMUM_TOLERANCE({})",
                r(u)
            ));
        }
        if let Some(m) = g.displacement {
            let u = measure_with_unit(o, c, &m);
            records.push(format!("UNEQUALLY_DISPOSED_GEOMETRIC_TOLERANCE({})", r(u)));
        }
        let e = o.w.add(complex(records));
        if let Some(form) = g.zone_form {
            let f =
                o.w.add(format!("TOLERANCE_ZONE_FORM({})", string(form.literal())));
            let zone = o.w.add(format!(
                "TOLERANCE_ZONE('','',{},.F.,({}),{})",
                r(self.pds),
                r(e),
                r(f)
            ));
            if let Some(p) = &g.projected
                && let Some(len) = p.length
                && let Some(end) = self.entity(o, c, &p.origin_id)
            {
                let l = measure_with_unit(o, c, &len);
                o.w.add(format!(
                    "PROJECTED_ZONE_DEFINITION({},(),{},{})",
                    r(zone),
                    r(end),
                    r(l)
                ));
            }
        }
        Some(e)
    }

    /// The definition a note is a property of: the entity of its target, else the
    /// product definition.
    fn note_target(&mut self, o: &mut Out<'_>, c: &mut Counters, target: &str) -> Option<u64> {
        if target.is_empty() {
            return None;
        }
        self.entity(o, c, target)
    }

    /// Writes a note: a general property "semantic text" on the definition, valued by
    /// a representation of one descriptive item per text.
    fn note(&self, o: &mut Out<'_>, definition: u64, texts: &[&str]) {
        let gp = o.w.add("GENERAL_PROPERTY('','semantic text','')");
        let pdef = o.w.add(format!(
            "PROPERTY_DEFINITION('semantic text','',{})",
            r(definition)
        ));
        o.w.add(format!(
            "GENERAL_PROPERTY_ASSOCIATION('','',{},{})",
            r(gp),
            r(pdef)
        ));
        let items: Vec<u64> = texts
            .iter()
            .map(|t| {
                o.w.add(format!("DESCRIPTIVE_REPRESENTATION_ITEM('',{})", string(t)))
            })
            .collect();
        let rep =
            o.w.add(format!("REPRESENTATION('',{},{})", refs(&items), r(o.ctx)));
        o.w.add(format!(
            "PROPERTY_DEFINITION_REPRESENTATION({},{})",
            r(pdef),
            r(rep)
        ));
    }
}

/// Writes the semantic PMI of one part. Objects failing the writer's validation are
/// skipped with one warning per issue.
pub(super) fn write(
    o: &mut Out<'_>,
    c: &mut Counters,
    data: &SemanticExtensionData,
    pd: u64,
    pds: u64,
    faces: &[FaceRef],
) {
    let mut p = Pmi {
        data,
        pd,
        pds,
        faces,
        done: HashMap::new(),
        systems: Vec::new(),
        skipped: std::collections::HashSet::new(),
    };
    for issue in validate_for_step(data) {
        o.events.warning(format!(
            "PMI object {} is not written: {:?}",
            issue.id, issue.problem
        ));
        p.skipped.insert(issue.id);
    }
    let ids: Vec<String> = data.objects().map(|x| x.id.clone()).collect();
    for id in &ids {
        p.entity(o, c, id);
    }
    // Notes: simple notes that belong to a general note are written with it.
    let in_general: Vec<String> = data
        .objects()
        .filter_map(|x| match &x.kind {
            PmiObjectKind::GeneralNote { items } => Some(items.clone()),
            _ => None,
        })
        .flatten()
        .collect();
    for x in data.objects() {
        match &x.kind {
            PmiObjectKind::SimpleNote {
                text, target_id, ..
            } if !in_general.contains(&x.id) => {
                let def = p.note_target(o, c, target_id).unwrap_or(p.pd);
                p.note(o, def, &[text]);
            }
            PmiObjectKind::GeneralNote { items } => {
                let subs: Vec<(&str, &str)> = items
                    .iter()
                    .filter_map(|i| match data.query_object(i).map(|s| &s.kind) {
                        Some(PmiObjectKind::SimpleNote {
                            text, target_id, ..
                        }) => Some((text.as_str(), target_id.as_str())),
                        _ => None,
                    })
                    .collect();
                if subs.is_empty() {
                    continue;
                }
                let def = subs
                    .iter()
                    .find_map(|(_, t)| p.note_target(o, c, t))
                    .unwrap_or(p.pd);
                let texts: Vec<&str> = subs.iter().map(|(t, _)| *t).collect();
                p.note(o, def, &texts);
            }
            _ => {}
        }
    }
}

/// The zone-form code of a literal (`None` for an unknown literal).
#[must_use]
pub fn zone_form_of(literal: &str) -> Option<ToleranceZoneForm> {
    ToleranceZoneForm::ALL
        .into_iter()
        .find(|f| f.literal() == literal)
}
