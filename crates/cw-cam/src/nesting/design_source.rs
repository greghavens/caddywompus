//! What nesting takes from a design component: its type, the body and nesting face it is
//! nested by, its authored sketches, and whether it or its descendants have anything to nest.
//!
//! A component's nest authoring is kept as an entity value on the component; the authored
//! body, nesting face and sketches carry their own marks.

use cw_brep::{BRepBody, BRepEntity, TemporaryBRepManager};
use cw_design::attributes::AttributeTarget;
use cw_design::types::{BodyKey, ComponentKey, EntryKey};
use cw_design::{Design, DesignResult, EntryKind};
use cw_topology::FaceId;

use super::authoring::{ComponentContents, NestAuthoring, NestComponentType, detected_type};
use super::model::{NestMaterial, NestSource, NestingAsset, SourceKind};
use super::nest_shape::ShapeFrame;
use super::nesting_face::largest_area_planar_face;
use super::sketch_shape::sketch_shape;
use cw_math::{Matrix4, Point3};

/// The key of a component's nest authoring, and the mark of an authored sketch.
pub const AUTHORING_KEY: &str = "nest.authoring";
/// The mark of a component's authored body.
pub const BODY_MARK: &str = "nest.body";
/// The mark of an authored body's nesting face.
pub const FACE_MARK: &str = "nest.face";

/// A body nesting takes: a design body, or a flat pattern's flat body.
#[derive(Clone, Debug)]
pub struct NestBody {
    /// The design body (`None` for a flat body).
    pub key: Option<BodyKey>,
    /// Its exact shape.
    pub brep: BRepBody,
}

/// The component's nest authoring (none when it has none or it cannot be read).
#[must_use]
pub fn authoring(design: &Design, component: ComponentKey) -> NestAuthoring {
    design
        .entity_value(&AttributeTarget::Component(component), AUTHORING_KEY)
        .ok()
        .flatten()
        .map_or_else(NestAuthoring::default, |t| NestAuthoring::parse(&t))
}

/// The component's sketches that exist at the marker, in timeline order.
#[must_use]
pub fn sketches(design: &Design, component: ComponentKey) -> Vec<EntryKey> {
    design
        .component_entries(component)
        .unwrap_or_default()
        .into_iter()
        .filter(|&e| {
            design.entry_kind(e) == Some(EntryKind::Sketch)
                && !design.is_rolled_back(e).unwrap_or(true)
        })
        .collect()
}

/// The component's distinct descendant components, each once: every child in occurrence
/// order, each new one followed by its own descendants.
#[must_use]
pub fn descendants(design: &Design, component: ComponentKey) -> Vec<ComponentKey> {
    fn walk(design: &Design, component: ComponentKey, found: &mut Vec<ComponentKey>) {
        for o in design.component_occurrences(component).unwrap_or_default() {
            if let Ok(child) = design.occurrence_component(o)
                && !found.contains(&child)
            {
                found.push(child);
                walk(design, child, found);
            }
        }
    }
    let mut found = Vec::new();
    walk(design, component, &mut found);
    found
}

/// A body's exact shape.
pub(super) fn body_shape(design: &Design, body: BodyKey) -> Option<BRepBody> {
    let index = design
        .solid_body_keys()
        .into_iter()
        .find_map(|(i, k)| (k == body).then_some(i))?;
    design.solid_bodies().get(index).cloned()
}

/// The flat body of the component's flat pattern, when it has one that builds (only a sheet
/// of the component's has one).
fn flat_body(design: &Design, component: ComponentKey) -> Option<BRepBody> {
    let pattern = design.component_flat_pattern(component).ok()??;
    Some(pattern.flat_body().clone())
}

/// What the component holds, for detecting its type.
#[must_use]
pub fn contents(design: &Design, component: ComponentKey) -> ComponentContents {
    let root = design.root_component_key();
    let has_children = !design
        .component_occurrences(component)
        .unwrap_or_default()
        .is_empty();
    let root_has_children = !design
        .component_occurrences(root)
        .unwrap_or_default()
        .is_empty();
    ComponentContents {
        sheet_metal_with_flat: flat_body(design, component).is_some(),
        has_body: !design
            .component_bodies(component)
            .unwrap_or_default()
            .is_empty(),
        has_sketch: !sketches(design, component).is_empty(),
        has_children,
        is_root: component == root,
        aggregated_under_root: component != root && root_has_children,
    }
}

/// The type the component is nested as.
#[must_use]
pub fn effective_type(design: &Design, component: ComponentKey) -> NestComponentType {
    authoring(design, component).effective_type(detected_type(&contents(design, component)))
}

/// The body nesting takes when nothing is authored: a sheet-metal component's flat body, or
/// else the first of the component's bodies (none for a sketch component).
#[must_use]
pub fn automatic_body(design: &Design, component: ComponentKey) -> Option<NestBody> {
    match effective_type(design, component) {
        NestComponentType::SheetMetal => {
            flat_body(design, component).map(|brep| NestBody { key: None, brep })
        }
        NestComponentType::Sketch => None,
        _ => {
            let key = *design.component_bodies(component).ok()?.first()?;
            Some(NestBody {
                key: Some(key),
                brep: body_shape(design, key)?,
            })
        }
    }
}

/// The authored body: the first of the component's bodies that carries the body mark, when
/// the authoring records one.
#[must_use]
pub fn authored_body(design: &Design, component: ComponentKey) -> Option<NestBody> {
    if !authoring(design, component).has_body() {
        return None;
    }
    let key = design
        .component_bodies(component)
        .ok()?
        .into_iter()
        .find(|&b| {
            design
                .entity_value(&AttributeTarget::Body(b), BODY_MARK)
                .ok()
                .flatten()
                .is_some()
        })?;
    Some(NestBody {
        key: Some(key),
        brep: body_shape(design, key)?,
    })
}

/// Whether the component's own authoring names its type.
fn is_authored(design: &Design, component: ComponentKey) -> bool {
    authoring(design, component).component_type() != NestComponentType::Automatic
}

/// The body the component is nested by: the authored body for a component authored as a
/// body, or else the automatic body.
#[must_use]
pub fn effective_body(design: &Design, component: ComponentKey) -> Option<NestBody> {
    if effective_type(design, component) == NestComponentType::Body
        && is_authored(design, component)
    {
        authored_body(design, component)
    } else {
        automatic_body(design, component)
    }
}

/// The authored nesting face: the authored body's face that carries the face mark, when the
/// authoring records one.
#[must_use]
pub fn authored_face(design: &Design, component: ComponentKey) -> Option<(NestBody, FaceId)> {
    if !authoring(design, component).has_face() {
        return None;
    }
    let body = authored_body(design, component)?;
    let key = body.key?;
    let face = body.brep.faces().into_iter().find(|f| {
        design
            .entity_value(
                &AttributeTarget::Face {
                    body: key,
                    id: f.index(),
                },
                FACE_MARK,
            )
            .ok()
            .flatten()
            .is_some()
    })?;
    Some((body, face))
}

/// The face the component is nested on: for a component authored as a body, the authored
/// face, or else the authored body's largest planar face; otherwise the automatic body's
/// largest planar face.
#[must_use]
pub fn effective_face(
    design: &Design,
    component: ComponentKey,
    z_up: bool,
) -> Option<(NestBody, FaceId)> {
    let body = if effective_type(design, component) == NestComponentType::Body
        && is_authored(design, component)
    {
        if let Some(found) = authored_face(design, component) {
            return Some(found);
        }
        authored_body(design, component)?
    } else {
        automatic_body(design, component)?
    };
    let face = largest_area_planar_face(&body.brep, z_up)?;
    Some((body, face))
}

/// The component's authored sketches: its sketches that carry the authoring mark, in
/// timeline order.
#[must_use]
pub fn authored_sketches(design: &Design, component: ComponentKey) -> Vec<EntryKey> {
    sketches(design, component)
        .into_iter()
        .filter(|&s| {
            design
                .entity_value(&AttributeTarget::Entry(s), AUTHORING_KEY)
                .ok()
                .flatten()
                .is_some()
        })
        .collect()
}

/// The sketch the component is nested by when it has no face to nest by: a sketch
/// component's first sketch; for a body component, the first authored sketch when its type is
/// authored, or else its first sketch.
///
/// A component nested by a face is nested by its body's profile alone: sketches authored
/// beside the body are no part of the nested shape.
#[must_use]
pub fn effective_sketch(design: &Design, component: ComponentKey) -> Option<EntryKey> {
    match effective_type(design, component) {
        NestComponentType::Sketch => sketches(design, component).first().copied(),
        NestComponentType::Body if is_authored(design, component) => {
            authored_sketches(design, component).first().copied()
        }
        NestComponentType::Body => sketches(design, component).first().copied(),
        _ => None,
    }
}

/// Whether the component has something to nest: a body component with a nesting face, an
/// authored sketch, or a body and a sketch; a sheet-metal component with a flat body; a
/// sketch component with a sketch.
#[must_use]
pub fn has_nestable_geometry(design: &Design, component: ComponentKey, z_up: bool) -> bool {
    match effective_type(design, component) {
        NestComponentType::Body => {
            effective_face(design, component, z_up).is_some()
                || !authored_sketches(design, component).is_empty()
                || (effective_body(design, component).is_some()
                    && !sketches(design, component).is_empty())
        }
        NestComponentType::SheetMetal => automatic_body(design, component).is_some(),
        NestComponentType::Sketch => !sketches(design, component).is_empty(),
        _ => false,
    }
}

/// Whether the component or any of its descendants has something to nest.
#[must_use]
pub fn has_nestable_geometry_in_descendants(
    design: &Design,
    component: ComponentKey,
    z_up: bool,
) -> bool {
    has_nestable_geometry(design, component, z_up) || is_assembly(design, component, z_up)
}

/// Whether any of the component's descendants has something to nest.
#[must_use]
pub fn is_assembly(design: &Design, component: ComponentKey, z_up: bool) -> bool {
    descendants(design, component)
        .into_iter()
        .any(|c| has_nestable_geometry(design, c, z_up))
}

/// Records the component's nest authoring as one undo step named `label`; an empty
/// authoring removes it.
///
/// # Errors
/// As [`Design::set_entity_value`].
pub fn set_authoring(
    design: &mut Design,
    label: &str,
    component: ComponentKey,
    authoring: &NestAuthoring,
) -> DesignResult<()> {
    let text = (!authoring.is_empty()).then(|| authoring.to_text());
    design.set_entity_value(
        label,
        &AttributeTarget::Component(component),
        AUTHORING_KEY,
        text.as_deref(),
    )
}

/// A design component a new nest study takes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StudySource {
    /// The component.
    pub component: ComponentKey,
    /// The names of the occurrences on the path to its first occurrence, from the root
    /// (empty for the root itself).
    pub first_path: Vec<String>,
    /// The number of its occurrences in the design.
    pub quantity: i32,
}

/// The components a new nest study takes: the root alone when it has something to nest;
/// otherwise every distinct descendant that has, in descendant order, each with the path
/// to its first occurrence and its quantity. Each occurrence of a component counts one; a
/// component with an authored quantity override counts the override instead, once for each
/// instance of the component it is placed in.
#[must_use]
pub fn study_sources(design: &Design, z_up: bool) -> Vec<StudySource> {
    let root = design.root_component_key();
    if has_nestable_geometry(design, root, z_up) {
        return vec![StudySource {
            component: root,
            first_path: Vec::new(),
            quantity: 1,
        }];
    }
    // every occurrence path, depth first in occurrence order
    fn walk(
        design: &Design,
        component: ComponentKey,
        path: &mut Vec<String>,
        seen: &mut Vec<(ComponentKey, Vec<String>, i32)>,
    ) {
        // within one instance of `component`, an overridden child counts its override once
        let mut overridden: Vec<ComponentKey> = Vec::new();
        for o in design.component_occurrences(component).unwrap_or_default() {
            let Ok(child) = design.occurrence_component(o) else {
                continue;
            };
            path.push(design.occurrence_name(o).unwrap_or_default());
            let authored = authoring(design, child);
            let add = if !authored.is_quantity_override() {
                1
            } else if overridden.contains(&child) {
                0
            } else {
                overridden.push(child);
                authored.override_quantity()
            };
            match seen.iter_mut().find(|(c, ..)| *c == child) {
                Some((_, _, count)) => *count += add,
                None => seen.push((child, path.clone(), add)),
            }
            walk(design, child, path, seen);
            path.pop();
        }
    }
    let mut seen = Vec::new();
    walk(design, root, &mut Vec::new(), &mut seen);
    descendants(design, root)
        .into_iter()
        .filter(|&c| has_nestable_geometry(design, c, z_up))
        .filter_map(|c| {
            let (_, first_path, quantity) = seen.iter().find(|(k, ..)| *k == c)?.clone();
            Some(StudySource {
                component: c,
                first_path,
                quantity,
            })
        })
        .collect()
}

/// The thickness (mm) nesting gives the component: the authored thickness when the
/// authoring says so, or else the extent of its nesting body along its nesting face's
/// normal; 25.4 when neither is known.
#[must_use]
pub fn effective_thickness(design: &Design, component: ComponentKey, z_up: bool) -> f64 {
    use super::authoring::ThicknessType;
    let a = authoring(design, component);
    let mut thickness = f64::NAN;
    if a.thickness_type() == ThicknessType::Authored {
        thickness = evaluated(design, &a.thickness(), "cm") * 10.0;
    }
    if thickness.is_nan()
        && let Some(extent) = automatic_thickness(design, component, z_up)
    {
        thickness = extent * 10.0;
    }
    if thickness.is_nan() { 25.4 } else { thickness }
}

/// The direction (radians) of the component's grain in its nested shape: the authored one for
/// an authored component, or else 0.
#[must_use]
pub fn effective_grain(design: &Design, component: ComponentKey) -> f64 {
    let a = authoring(design, component);
    if a.component_type() == NestComponentType::Automatic {
        return 0.0;
    }
    let grain = evaluated(design, &a.grain_orientation(), "rad");
    if grain.is_nan() { 0.0 } else { grain }
}

/// An authored value as nesting reads it: its expression evaluated against the design in
/// `units`, or the stored value when there is no expression or it does not evaluate.
fn evaluated(design: &Design, value: &super::authoring::AuthoredValue, units: &str) -> f64 {
    match value.expression.as_deref().filter(|e| !e.is_empty()) {
        Some(e) => design.evaluate_expression(e, units).unwrap_or(value.value),
        None => value.value,
    }
}

/// The extent (cm) of the component's nesting body along its nesting face's normal, for a
/// body or sheet-metal component.
fn automatic_thickness(design: &Design, component: ComponentKey, z_up: bool) -> Option<f64> {
    if !matches!(
        effective_type(design, component),
        NestComponentType::Body | NestComponentType::SheetMetal
    ) {
        return None;
    }
    let (body, face) = effective_face(design, component, z_up)?;
    let (x, y, normal) = ShapeFrame::of_face(&body.brep, face)?.axes();
    // a copy turned so the normal is the z axis: its exact extent along z is the thickness
    let manager = TemporaryBRepManager::get();
    let mut turned = manager.copy(BRepEntity::Body(&body.brep)).ok()?;
    let to_frame = Matrix4::from_coordinate_system(Point3::ORIGIN, x, y, normal).inverse();
    manager.transform(Some(&mut turned), Some(to_frame)).ok()?;
    let b = turned.bounding_box();
    Some(b.max.z - b.min.z)
}

/// The material a component is nested in: the nesting body's material (the component's for
/// a flat pattern), at the component's effective thickness (mm), with the id a new
/// document material takes: `<name> - <thickness>mm`, the thickness written with six
/// significant digits.
#[must_use]
pub fn nest_material(design: &Design, component: ComponentKey, z_up: bool) -> NestMaterial {
    let name = effective_body(design, component)
        .and_then(|b| b.key)
        .and_then(|k| design.body_material(k).ok())
        .or_else(|| design.component_material(component).ok())
        .unwrap_or_default();
    let thickness = effective_thickness(design, component, z_up);
    let mut material = NestMaterial {
        material_type: name,
        thickness,
        ..NestMaterial::new_default()
    };
    material.update_id();
    material
}

/// Whether a document material is the one a design material at a thickness is nested in:
/// the same name, and thicknesses less than 0.001 mm apart.
#[must_use]
pub fn same_material(a: &NestMaterial, b: &NestMaterial) -> bool {
    a.material_type == b.material_type && (a.thickness - b.thickness).abs() < 0.001
}

/// The URL that names a component as a nest source: the design's own (its root
/// component's persistent id) with the component's persistent id as `componentId`, so a
/// renamed or moved component stays the same source.
#[must_use]
pub fn source_url(design: &Design, component: ComponentKey) -> String {
    let id = |c| design.component_id(c).unwrap_or_default();
    format!(
        "{}?componentId={}",
        id(design.root_component_key()),
        id(component)
    )
}

/// The nest sources of a design, as [`study_sources`] lists them, each by its nesting face or
/// else its [`effective_sketch`], and with the material it is nested in (the two lists run
/// in step). A source is named by [`source_url`] and shown by the path of its first
/// occurrence from the design's own occurrence (`<root>:1`); a component with no shape to
/// nest is left out.
#[must_use]
pub fn nest_sources(design: &Design, z_up: bool) -> (Vec<NestSource>, Vec<NestMaterial>) {
    let root = design.root_component_key();
    let top = format!("{}:1", design.component_name(root).unwrap_or_default());
    let mut sources = Vec::new();
    let mut materials: Vec<NestMaterial> = Vec::new();
    for s in study_sources(design, z_up) {
        let material = nest_material(design, s.component, z_up);
        let kind = effective_type(design, s.component);
        let url = source_url(design, s.component);
        let occurrence = if s.first_path.is_empty() {
            top.clone()
        } else {
            s.first_path.join("+")
        };
        let source = if let Some((body, face)) = effective_face(design, s.component, z_up) {
            let flipped = kind != NestComponentType::SheetMetal
                && authoring(design, s.component).is_flipped();
            NestSource::from_body(
                url,
                Some(occurrence),
                material.id.clone(),
                s.quantity,
                &body.brep,
                Some(face),
                z_up,
                flipped,
            )
        } else {
            effective_sketch(design, s.component)
                .and_then(|sketch| sketch_shape(design, sketch))
                .map(|shape| NestSource {
                    label: String::new(),
                    url,
                    occurrence: Some(occurrence),
                    data_file: None,
                    material_id: material.id.clone(),
                    kind: SourceKind::Body,
                    outline: shape.outline,
                    segments: shape.segments,
                    quantity: s.quantity,
                    grain: 0.0,
                })
        };
        if let Some(mut source) = source {
            source.grain = effective_grain(design, s.component);
            source.kind = match kind {
                NestComponentType::SheetMetal => SourceKind::SheetMetalWithFlatPattern,
                NestComponentType::Sketch => SourceKind::Sketch,
                _ => SourceKind::Body,
            };
            sources.push(source);
            materials.push(material);
        }
    }
    (sources, materials)
}

/// Brings the asset's design sources in line with the design: the sources of earlier
/// design components are replaced by [`nest_sources`] (file sources are kept), each nested
/// in the document material it matches, made when there is none. Nesting can then be
/// prepared.
pub fn synchronize(asset: &mut NestingAsset, design: &Design, z_up: bool) {
    let (sources, materials) = nest_sources(design, z_up);
    apply(asset, sources, materials);
}

/// The key an earlier version named a design source by: its design's own occurrence
/// (`<root>:1`), followed for a descendant by the path of its first occurrence.
fn legacy_url(top: &str, occurrence: &str) -> String {
    if occurrence == top {
        top.to_owned()
    } else {
        format!("{top}+{occurrence}")
    }
}

/// The occurrence numbers along a key an earlier version made of occurrence names
/// (`Name:N`), which a rename leaves as they are.
fn legacy_shape(url: &str) -> Vec<&str> {
    url.split('+')
        .map(|segment| segment.rsplit_once(':').map_or("", |(_, n)| n))
        .collect()
}

/// Renames the design sources an earlier version keyed by occurrence path to the key of the
/// source now at that path, everywhere the asset names them (studies, their left-out shapes
/// and placed items), so a study saved then still finds its components. A key whose path no
/// longer exists, because an occurrence or the design was renamed since, goes to a source
/// not yet taken whose path has the same depth and occurrence numbers: the keys of such a
/// shape and its sources pair up in order when there are as many of each.
fn upgrade_legacy_urls(asset: &mut NestingAsset, sources: &[NestSource]) {
    let mut renames: Vec<(String, String)> = Vec::new();
    let mut unresolved = Vec::new();
    for old in &asset.sources {
        if old.data_file.is_some() || old.url.contains("?componentId=") {
            continue;
        }
        let top = old.url.split('+').next().unwrap_or_default();
        let Some(new) = sources.iter().find(|s| {
            s.occurrence
                .as_deref()
                .is_some_and(|o| legacy_url(top, o) == old.url)
        }) else {
            unresolved.push(old.url.as_str());
            continue;
        };
        renames.push((old.url.clone(), new.url.clone()));
    }
    // Keys of one shape pair up, in order, with the sources of that shape not yet taken: a
    // rename leaves the order the design lists its sources in, which the saved ones follow.
    let mut shapes: Vec<Vec<&str>> = Vec::new();
    for &first in &unresolved {
        let shape = legacy_shape(first);
        if shapes.contains(&shape) {
            continue;
        }
        shapes.push(shape.clone());
        let olds: Vec<&str> = unresolved
            .iter()
            .copied()
            .filter(|other| legacy_shape(other) == shape)
            .collect();
        let candidates: Vec<&NestSource> = sources
            .iter()
            .filter(|s| {
                // the root's own source is keyed by the design's occurrence alone, whatever the
                // design is called now
                let root = s
                    .url
                    .split_once("?componentId=")
                    .is_some_and(|(r, c)| r == c);
                !renames.iter().any(|(_, new)| *new == s.url)
                    && s.occurrence.as_deref().is_some_and(|o| {
                        let current = if root {
                            o.to_owned()
                        } else {
                            format!("top:1+{o}")
                        };
                        legacy_shape(&current) == shape
                    })
            })
            .collect();
        if olds.len() == candidates.len() {
            for (old, new) in olds.into_iter().zip(candidates) {
                renames.push((old.to_owned(), new.url.clone()));
            }
        }
    }
    if renames.is_empty() {
        return;
    }
    let rename = |url: &mut String| {
        if let Some((_, new)) = renames.iter().find(|(old, _)| old == url) {
            url.clone_from(new);
        }
    };
    for source in &mut asset.sources {
        rename(&mut source.url);
    }
    for study in &mut asset.studies {
        study.components.iter_mut().for_each(|c| rename(&mut c.url));
        study.ignored_shapes.iter_mut().for_each(rename);
        for nest in &mut study.nests {
            for sheet in &mut nest.sheets {
                sheet.items.iter_mut().for_each(|i| rename(&mut i.url));
            }
        }
    }
}

/// [`synchronize`] with the design's sources and their materials (in step) already listed.
/// A source is nested in the document material that is [`same_material`] as its own, under
/// that material's id; when there is none its own is added, with a default packaging. A
/// source keeps the label it had; a new one is labelled `Source File.<n>` by the source
/// class's counter. A source an earlier version keyed by occurrence path is first renamed,
/// wherever the asset names it, to the key of the source now at that path.
///
/// The first time a document is set up for nesting, its default stock (see
/// [`NestingAsset::initialize`]) is made before any material's, and takes the first packaging
/// number.
pub fn apply(asset: &mut NestingAsset, mut sources: Vec<NestSource>, materials: Vec<NestMaterial>) {
    asset.initialize();
    upgrade_legacy_urls(asset, &sources);
    for (s, m) in sources.iter_mut().zip(materials) {
        match asset.materials.iter().find(|n| same_material(n, &m)) {
            Some(n) => s.material_id.clone_from(&n.id),
            None => asset.add_material(m),
        }
    }
    let mut moved = Vec::new();
    for s in &mut sources {
        s.label = match asset.source(&s.url) {
            Some(old) if !old.label.is_empty() => old.label.clone(),
            _ => asset.next_label("MAGNestSourceFile", "Source File"),
        };
        if let Some(old) = asset.source(&s.url)
            && old.material_id != s.material_id
        {
            moved.push((
                s.url.clone(),
                old.material_id.clone(),
                s.material_id.clone(),
            ));
        }
    }
    asset.sources.retain(|s| s.data_file.is_some());
    asset.sources.extend(sources);
    asset.move_to_material_nests(&moved);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nesting::authoring::IGNORE_SKETCH;
    use cw_design::geometry::{PrimitiveShape, SketchPlane};
    use cw_design::sheet_metal::SheetSide;
    use cw_design::types::{OccurrenceKey, translation};

    /// A new component under `parent`, made active.
    fn component(d: &mut Design, parent: ComponentKey) -> (OccurrenceKey, ComponentKey) {
        let o = d
            .add_new_component(parent, translation(0., 0., 0.))
            .unwrap();
        let c = d.occurrence_component(o).unwrap();
        d.activate_occurrence(o).unwrap();
        (o, c)
    }

    fn block(d: &mut Design, size: &[&str; 3]) {
        d.add_primitive(PrimitiveShape::Box, SketchPlane::XY, size, 3)
            .unwrap();
    }

    fn sketch(d: &mut Design) -> EntryKey {
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(k, [0., 0.], [1., 1.])
            .unwrap();
        k
    }

    fn author(d: &mut Design, c: ComponentKey, f: impl FnOnce(&mut NestAuthoring)) {
        let mut a = authoring(d, c);
        f(&mut a);
        set_authoring(d, "Nest", c, &a).unwrap();
    }

    fn mark(d: &mut Design, target: AttributeTarget, key: &str) {
        d.set_entity_value("Mark", &target, key, Some("")).unwrap();
    }

    #[test]
    fn components_are_typed_by_what_they_hold_and_sketches_are_ignored_by_default() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        // a root that holds only a body is nested as a body
        block(&mut d, &["2 cm", "3 cm", "1 cm"]);
        assert_eq!(effective_type(&d, root), NestComponentType::Body);
        assert!(has_nestable_geometry(&d, root, false));
        let (_, part) = component(&mut d, root);
        block(&mut d, &["2 cm", "3 cm", "1 cm"]);
        let (_, drawn) = component(&mut d, root);
        sketch(&mut d);
        let (_, empty) = component(&mut d, root);
        // with children the root is left out; its children are typed by what they hold
        assert_eq!(effective_type(&d, root), NestComponentType::Ignore);
        assert_eq!(effective_type(&d, part), NestComponentType::Body);
        assert_eq!(effective_type(&d, empty), NestComponentType::Automatic);
        assert!(!has_nestable_geometry(&d, empty, false));
        // a sketch component is detected, then ignored by the default flags
        assert_eq!(
            detected_type(&contents(&d, drawn)),
            NestComponentType::Sketch
        );
        assert_eq!(effective_type(&d, drawn), NestComponentType::Ignore);
        assert!(!has_nestable_geometry(&d, drawn, false));
        author(&mut d, drawn, |a| a.set_ignored_automatic_types(0));
        assert_eq!(effective_type(&d, drawn), NestComponentType::Sketch);
        assert!(has_nestable_geometry(&d, drawn, false));
        assert_eq!(automatic_body(&d, drawn).map(|b| b.key), None);
        author(&mut d, drawn, |a| {
            a.set_ignored_automatic_types(IGNORE_SKETCH)
        });
        assert!(!has_nestable_geometry(&d, drawn, false));
        // undoing the authoring restores the flags it replaced
        d.undo().unwrap();
        assert!(has_nestable_geometry(&d, drawn, false));
    }

    #[test]
    fn an_assembly_has_nestable_geometry_in_its_descendants() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (a, asm) = component(&mut d, root);
        let (s, sub) = component(&mut d, asm);
        let (p, part) = component(&mut d, sub);
        assert!(!is_assembly(&d, asm, false));
        // the part is edited through its path from the root
        let s = d.create_occurrence_for_assembly_context(s, a).unwrap();
        let p = d
            .create_occurrence_for_assembly_context(p, s.clone())
            .unwrap();
        d.activate_occurrence(p).unwrap();
        block(&mut d, &["2 cm", "3 cm", "1 cm"]);
        assert_eq!(d.component_bodies(part).unwrap().len(), 1);
        assert!(d.component_bodies(root).unwrap().is_empty());
        assert_eq!(descendants(&d, asm), [sub, part]);
        // the part two levels down makes both of its ancestors assemblies
        for c in [asm, sub] {
            assert!(is_assembly(&d, c, false));
            assert!(!has_nestable_geometry(&d, c, false));
            assert!(has_nestable_geometry_in_descendants(&d, c, false));
        }
        assert!(!is_assembly(&d, part, false));
        assert!(has_nestable_geometry_in_descendants(&d, part, false));
        // a component placed twice is one descendant; each child is followed by its own
        d.add_existing_component(sub, part, translation(5., 0., 0.))
            .unwrap();
        let (_, other) = component(&mut d, asm);
        d.add_existing_component(other, part, translation(5., 0., 0.))
            .unwrap();
        assert_eq!(descendants(&d, asm), [sub, part, other]);
        assert_eq!(descendants(&d, root), [asm, sub, part, other]);
        // a body beside children is left out, the root having children
        d.activate_occurrence(s).unwrap();
        block(&mut d, &["2 cm", "3 cm", "1 cm"]);
        assert_eq!(d.component_bodies(sub).unwrap().len(), 1);
        assert_eq!(effective_type(&d, sub), NestComponentType::Ignore);
        assert!(!has_nestable_geometry(&d, sub, false));
    }

    #[test]
    fn an_authored_body_and_face_override_the_automatic_ones() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (_, c) = component(&mut d, root);
        block(&mut d, &["2 cm", "3 cm", "1 cm"]);
        block(&mut d, &["4 cm", "5 cm", "1 cm"]);
        let bodies = d.component_bodies(c).unwrap();
        assert_eq!(effective_body(&d, c).unwrap().key, Some(bodies[0]));
        // marks count only once the authoring records them, and only for a body component
        mark(&mut d, AttributeTarget::Body(bodies[1]), BODY_MARK);
        assert_eq!(effective_body(&d, c).unwrap().key, Some(bodies[0]));
        author(&mut d, c, |a| a.set_has_body(true));
        assert_eq!(effective_body(&d, c).unwrap().key, Some(bodies[0]));
        author(&mut d, c, |a| a.set_component_type(NestComponentType::Body));
        let body = effective_body(&d, c).unwrap();
        assert_eq!(body.key, Some(bodies[1]));
        let largest = largest_area_planar_face(&body.brep, false).unwrap();
        let (on, face) = effective_face(&d, c, false).unwrap();
        assert_eq!((on.key, face), (Some(bodies[1]), largest));
        // a marked face of the authored body, once the authoring records it
        let other = body
            .brep
            .faces()
            .into_iter()
            .find(|&f| f != largest)
            .unwrap();
        mark(
            &mut d,
            AttributeTarget::Face {
                body: bodies[1],
                id: other.index(),
            },
            FACE_MARK,
        );
        assert_eq!(effective_face(&d, c, false).unwrap().1, largest);
        author(&mut d, c, |a| a.set_has_face(true));
        assert_eq!(effective_face(&d, c, false).unwrap().1, other);
        // an authored body that is gone leaves nothing
        author(&mut d, c, |a| a.set_has_body(false));
        assert!(effective_body(&d, c).is_none());
        assert!(effective_face(&d, c, false).is_none());
        assert!(!has_nestable_geometry(&d, c, false));
    }

    #[test]
    fn a_body_without_a_planar_face_is_nestable_only_with_a_sketch() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (_, c) = component(&mut d, root);
        d.add_primitive(PrimitiveShape::Sphere, SketchPlane::XY, &["2 cm"], 3)
            .unwrap();
        assert!(effective_body(&d, c).is_some());
        assert!(effective_face(&d, c, false).is_none());
        assert!(!has_nestable_geometry(&d, c, false));
        sketch(&mut d);
        assert!(has_nestable_geometry(&d, c, false));
        // authored as sketches, the component is nested by its sketches and no body
        author(&mut d, c, |a| {
            a.set_component_type(NestComponentType::Sketch)
        });
        assert!(automatic_body(&d, c).is_none() && effective_body(&d, c).is_none());
        assert!(has_nestable_geometry(&d, c, false));
    }

    #[test]
    fn a_body_component_with_a_sketch_or_an_authored_sketch_is_nestable() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (_, c) = component(&mut d, root);
        let s = sketch(&mut d);
        let t = sketch(&mut d);
        assert_eq!(sketches(&d, c), [s, t]);
        author(&mut d, c, |a| a.set_component_type(NestComponentType::Body));
        assert!(!has_nestable_geometry(&d, c, false));
        mark(&mut d, AttributeTarget::Entry(t), AUTHORING_KEY);
        assert_eq!(authored_sketches(&d, c), [t]);
        assert!(has_nestable_geometry(&d, c, false));
        // a rolled back sketch is not the component's
        d.roll_to(t, true).unwrap();
        assert_eq!(sketches(&d, c), [s]);
        assert!(authored_sketches(&d, c).is_empty());
    }

    #[test]
    fn a_sheet_metal_component_is_nested_by_its_flat_body() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])
            .unwrap();
        d.add_base_flange(k, 0, "2 mm", "2 mm", SheetSide::Positive)
            .unwrap();
        // sheet metal without a flat pattern is a body
        assert_eq!(effective_type(&d, root), NestComponentType::Body);
        let sheet = d.component_bodies(root).unwrap()[0];
        d.create_flat_pattern(sheet, None).unwrap();
        assert_eq!(effective_type(&d, root), NestComponentType::SheetMetal);
        let flat = automatic_body(&d, root).unwrap();
        assert_eq!(flat.key, None);
        assert!(has_nestable_geometry(&d, root, false));
        let (_, face) = effective_face(&d, root, false).unwrap();
        assert_eq!(largest_area_planar_face(&flat.brep, false), Some(face));
        author(&mut d, root, |a| {
            a.set_ignored_automatic_types(crate::nesting::authoring::IGNORE_SHEET_METAL);
        });
        assert_eq!(effective_type(&d, root), NestComponentType::Ignore);
    }
    fn named(d: &mut Design, o: OccurrenceKey, name: &str) -> ComponentKey {
        let c = d.occurrence_component(o).unwrap();
        d.set_component_name(c, name).unwrap();
        c
    }

    fn source(c: ComponentKey, path: &[&str], quantity: i32) -> StudySource {
        StudySource {
            component: c,
            first_path: path.iter().map(|p| (*p).to_owned()).collect(),
            quantity,
        }
    }

    #[test]
    fn a_study_takes_the_root_alone_or_its_nestable_descendants_counted() {
        // a body at the root: the root, once
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        block(&mut d, &["4 cm", "3 cm", "0.5 cm"]);
        assert_eq!(study_sources(&d, false), [source(root, &[], 1)]);
        // with a child the root's own body is left out
        let (o, _) = component(&mut d, root);
        let plate = named(&mut d, o, "Plate");
        block(&mut d, &["5 cm", "2 cm", "0.5 cm"]);
        assert_eq!(study_sources(&d, false), [source(plate, &["Plate:1"], 1)]);
        let (o, _) = component(&mut d, root);
        let other = named(&mut d, o, "Other");
        block(&mut d, &["5 cm", "2 cm", "0.5 cm"]);
        assert_eq!(
            study_sources(&d, false),
            [
                source(plate, &["Plate:1"], 1),
                source(other, &["Other:1"], 1)
            ]
        );

        // a part placed twice in an assembly, beside a sketch-only component
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (a, _) = component(&mut d, root);
        let asm = named(&mut d, a, "Asm");
        let (p, _) = component(&mut d, asm);
        let part = named(&mut d, p, "Part");
        let p = d.create_occurrence_for_assembly_context(p, a).unwrap();
        d.activate_occurrence(p).unwrap();
        block(&mut d, &["3 cm", "2 cm", "0.4 cm"]);
        d.add_existing_component(asm, part, translation(0., 0., 0.))
            .unwrap();
        let (s, _) = component(&mut d, asm);
        named(&mut d, s, "SketchOnly");
        let s = d.create_occurrence_for_assembly_context(s, a).unwrap();
        d.activate_occurrence(s).unwrap();
        sketch(&mut d);
        assert_eq!(
            study_sources(&d, false),
            [source(part, &["Asm:1", "Part:1"], 2)]
        );
        // the assembly placed twice doubles the count
        d.add_existing_component(root, asm, translation(0., 0., 0.))
            .unwrap();
        assert_eq!(
            study_sources(&d, false),
            [source(part, &["Asm:1", "Part:1"], 4)]
        );
        // an override counts once for each instance of the assembly it is placed in,
        // whatever its occurrences there
        author(&mut d, part, |a| a.set_override_quantity(Some(5)));
        assert_eq!(
            study_sources(&d, false),
            [source(part, &["Asm:1", "Part:1"], 10)]
        );
        author(&mut d, part, |a| a.set_override_quantity(None));
        assert_eq!(
            study_sources(&d, false),
            [source(part, &["Asm:1", "Part:1"], 4)]
        );

        // a part placed twice beside an empty component; a sketch-only design gives nothing
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (p, _) = component(&mut d, root);
        let part = named(&mut d, p, "Part");
        block(&mut d, &["3 cm", "2 cm", "0.4 cm"]);
        d.add_existing_component(root, part, translation(0., 0., 0.))
            .unwrap();
        let (e, _) = component(&mut d, root);
        named(&mut d, e, "Empty");
        assert_eq!(study_sources(&d, false), [source(part, &["Part:1"], 2)]);
        // a part placed twice with an override of five: five
        author(&mut d, part, |a| a.set_override_quantity(Some(5)));
        assert_eq!(study_sources(&d, false), [source(part, &["Part:1"], 5)]);
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (s, _) = component(&mut d, root);
        named(&mut d, s, "SketchOnly");
        sketch(&mut d);
        assert!(study_sources(&d, false).is_empty());
    }

    #[test]
    fn the_thickness_is_authored_or_the_body_extent_along_the_face_normal() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (_, c) = component(&mut d, root);
        block(&mut d, &["4 cm", "3 cm", "0.5 cm"]);
        assert!((effective_thickness(&d, c, false) - 5.0).abs() < 1e-9);
        // an authored thickness counts for an authored component that says so
        author(&mut d, c, |a| {
            a.set_thickness(&crate::nesting::authoring::AuthoredValue {
                value: 0.3,
                expression: None,
            });
            a.set_thickness_type(crate::nesting::authoring::ThicknessType::Authored);
        });
        assert!((effective_thickness(&d, c, false) - 5.0).abs() < 1e-9);
        author(&mut d, c, |a| a.set_component_type(NestComponentType::Body));
        assert!((effective_thickness(&d, c, false) - 3.0).abs() < 1e-9);
        // an authored expression is evaluated against the design as it is now
        let t = d
            .add_user_parameter("t", &cw_design::ValueInput::Real(0.4), "cm", "")
            .unwrap();
        let expression = |e: &str| crate::nesting::authoring::AuthoredValue {
            value: 0.3,
            expression: Some(e.into()),
        };
        author(&mut d, c, |a| a.set_thickness(&expression("t")));
        assert!((effective_thickness(&d, c, false) - 4.0).abs() < 1e-9);
        d.set_parameter_expression(t, "6 mm").unwrap();
        assert!((effective_thickness(&d, c, false) - 6.0).abs() < 1e-9);
        // one that does not evaluate, or is empty, leaves the stored value
        author(&mut d, c, |a| a.set_thickness(&expression("nosuch * 2")));
        assert!((effective_thickness(&d, c, false) - 3.0).abs() < 1e-9);
        author(&mut d, c, |a| a.set_thickness(&expression("")));
        assert!((effective_thickness(&d, c, false) - 3.0).abs() < 1e-9);
        // a body component that is ignored is not measured
        let (_, left) = component(&mut d, root);
        block(&mut d, &["4 cm", "3 cm", "0.5 cm"]);
        author(&mut d, left, |a| {
            a.set_ignored_automatic_types(crate::nesting::authoring::IGNORE_BODY);
        });
        assert_eq!(effective_thickness(&d, left, false), 25.4);
        // nothing to measure
        let (_, ball) = component(&mut d, root);
        d.add_primitive(PrimitiveShape::Sphere, SketchPlane::XY, &["2 cm"], 3)
            .unwrap();
        assert_eq!(effective_thickness(&d, ball, false), 25.4);
        // a plate stood on its side is measured across its largest face
        let (_, side) = component(&mut d, root);
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane {
                origin: [0., 0., 0.],
                x_axis: [0., 1., 0.],
                y_axis: [0.6, 0., 0.8],
            },
            &["4 cm", "3 cm", "0.7 cm"],
            3,
        )
        .unwrap();
        assert!((effective_thickness(&d, side, false) - 7.0).abs() < 1e-9);
    }
    fn area(outline: &[(f64, f64)]) -> f64 {
        let n = outline.len();
        (0..n)
            .map(|i| {
                let (a, b) = (outline[i], outline[(i + 1) % n]);
                a.0 * b.1 - a.1 * b.0
            })
            .sum::<f64>()
            .abs()
            / 2.0
    }

    #[test]
    fn the_design_gives_one_source_per_nestable_component_with_its_material() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let top = format!("{}:1", d.component_name(root).unwrap());
        let (a, _) = component(&mut d, root);
        let asm = named(&mut d, a, "Asm");
        let (p, _) = component(&mut d, asm);
        let part = named(&mut d, p, "Part");
        let p = d.create_occurrence_for_assembly_context(p, a).unwrap();
        d.activate_occurrence(p).unwrap();
        block(&mut d, &["4 cm", "3 cm", "0.5 cm"]);
        // a tab on one side, so a mirror shows
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane {
                origin: [3., 0., 0.],
                x_axis: [1., 0., 0.],
                y_axis: [0., 1., 0.],
            },
            &["2 cm", "1 cm", "0.5 cm"],
            0,
        )
        .unwrap();
        d.add_existing_component(asm, part, translation(0., 0., 0.))
            .unwrap();
        d.activate_occurrence(a).unwrap();
        let (t, _) = component(&mut d, root);
        let thick = named(&mut d, t, "Thick");
        block(&mut d, &["2 cm", "1 cm", "0.8 cm"]);
        let (sources, materials) = nest_sources(&d, false);
        assert_eq!(sources.len(), 2);
        let (s, other) = (&sources[0], &sources[1]);
        let root_id = d.component_id(root).unwrap();
        let id = |c| d.component_id(c).unwrap();
        assert_eq!(s.url, format!("{root_id}?componentId={}", id(part)));
        assert_eq!(s.occurrence.as_deref(), Some("Asm:1+Part:1"));
        assert_eq!((s.quantity, s.kind), (2, SourceKind::Body));
        assert!((area(&s.outline) - 1400.0).abs() < 1e-6);
        assert_eq!(other.url, format!("{root_id}?componentId={}", id(thick)));
        // each source with its material, named by its thickness
        assert_eq!(materials.len(), 2);
        assert_eq!(
            (s.material_id.as_str(), materials[0].thickness),
            ("Steel - 5mm", 5.0)
        );
        assert_eq!(other.material_id, "Steel - 8mm");
        assert_eq!(
            (
                materials[1].material_type.as_str(),
                materials[1].id.as_str()
            ),
            ("Steel", "Steel - 8mm")
        );
        assert!((materials[1].thickness - 8.0).abs() < 1e-9);
        // a body's own material is used
        let body = d.component_bodies(thick).unwrap()[0];
        d.set_body_material(body, "Aluminum").unwrap();
        let (sources, _) = nest_sources(&d, false);
        assert_eq!(sources[1].material_id, "Aluminum - 8mm");
        // the thickness is written with six significant digits
        let mut m = materials[1].clone();
        for (t, text) in [
            (2.54, "2.54"),
            (1.23456, "1.23456"),
            (12.3456789, "12.3457"),
        ] {
            m.thickness = t;
            assert_eq!(crate::sim::format::format_g(m.thickness, 6), text, "{t}");
        }
        // a component left unflipped is seen from its face's side
        let (body, face) = effective_face(&d, part, false).unwrap();
        let seen = |flipped: bool| {
            NestSource::from_body(
                String::new(),
                None,
                String::new(),
                1,
                &body.brep,
                Some(face),
                false,
                flipped,
            )
            .unwrap()
            .outline
        };
        assert_ne!(seen(true), seen(false));
        assert_eq!(sources[0].outline, seen(true));
        author(&mut d, part, |a| a.set_flipped(false));
        let (sources, _) = nest_sources(&d, false);
        assert_eq!(sources[0].outline, seen(false));
        // the root alone, shown by the design's own occurrence
        let mut d = Design::new_parametric();
        block(&mut d, &["4 cm", "3 cm", "0.5 cm"]);
        let (sources, _) = nest_sources(&d, false);
        let root = d.root_component_key();
        let root_id = d.component_id(root).unwrap();
        assert_eq!(sources[0].url, format!("{root_id}?componentId={root_id}"));
        assert_eq!(sources[0].occurrence.as_deref(), Some(top.as_str()));
    }

    #[test]
    fn a_renamed_component_is_still_the_same_source() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (o, _) = component(&mut d, root);
        let plate = named(&mut d, o, "Plate");
        block(&mut d, &["4 cm", "3 cm", "0.2 cm"]);
        let mut asset = NestingAsset::default();
        synchronize(&mut asset, &d, false);
        asset.create_study().unwrap();
        d.set_component_name(plate, "Panel").unwrap();
        synchronize(&mut asset, &d, false);
        let url = &asset.studies[0].components[0].url;
        let source = asset.source(url).unwrap();
        assert_eq!(source.occurrence.as_deref(), Some("Panel:1"));
        assert_eq!(asset.sources.len(), 1);
    }
    #[test]
    fn a_managed_study_follows_a_live_thickness_change() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let t = d
            .add_user_parameter("t", &cw_design::ValueInput::Real(0.4), "cm", "")
            .unwrap();
        let (o, plate) = component(&mut d, root);
        named(&mut d, o, "Plate");
        block(&mut d, &["4 cm", "3 cm", "0.4 cm"]);
        let body = d.component_bodies(plate).unwrap()[0];
        mark(&mut d, AttributeTarget::Body(body), BODY_MARK);
        let (o, _) = component(&mut d, root);
        named(&mut d, o, "Other");
        block(&mut d, &["5 cm", "2 cm", "0.4 cm"]);
        author(&mut d, plate, |a| {
            a.set_component_type(NestComponentType::Body);
            a.set_has_body(true);
            a.set_thickness_type(crate::nesting::authoring::ThicknessType::Authored);
            a.set_thickness(&crate::nesting::authoring::AuthoredValue {
                value: 0.4,
                expression: Some("t".into()),
            });
        });
        let mut asset = NestingAsset::default();
        synchronize(&mut asset, &d, false);
        let managed = asset.create_study_with(true, |_| {}).unwrap();
        let fixed = asset.create_study().unwrap();
        let plate_url = source_url(&d, plate);
        let plate_material = |a: &NestingAsset| a.source(&plate_url).unwrap().material_id.clone();
        let materials = |a: &NestingAsset, s: usize| {
            a.studies[s]
                .nests
                .iter()
                .map(|n| n.material_id.clone())
                .collect::<Vec<_>>()
        };
        assert_eq!(materials(&asset, managed).len(), 1);
        let four = materials(&asset, managed)[0].clone();
        assert!(asset.generate_study(managed).error.is_empty());
        // a synchronization that changes no material leaves the studies as they are
        let studies = asset.studies.clone();
        synchronize(&mut asset, &d, false);
        assert_eq!(asset.studies, studies);
        // the plate goes to 6 mm while the other part stays at 4 mm: the managed study nests
        // it in a new nest of its new material
        d.set_parameter_expression(t, "6 mm").unwrap();
        synchronize(&mut asset, &d, false);
        let six = plate_material(&asset);
        assert_ne!(six, four);
        assert_eq!(materials(&asset, managed), [four.clone(), six.clone()]);
        let f = asset.generate_study(managed);
        assert!(f.error.is_empty(), "{}", f.error);
        // the study that does not manage its nests keeps its one nest
        assert_eq!(materials(&asset, fixed), std::slice::from_ref(&four));
        // back at 4 mm, the plate returns to the 4 mm nest and the 6 mm nest, left empty,
        // is removed
        d.set_parameter_expression(t, "4 mm").unwrap();
        synchronize(&mut asset, &d, false);
        assert_eq!(plate_material(&asset), four);
        assert_eq!(materials(&asset, managed), std::slice::from_ref(&four));
        assert!(asset.generate_study(managed).error.is_empty());
    }

    #[test]
    fn a_study_saved_with_occurrence_path_keys_finds_its_sources() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (o, _) = component(&mut d, root);
        named(&mut d, o, "Plate");
        block(&mut d, &["4 cm", "3 cm", "0.2 cm"]);
        let (o, _) = component(&mut d, root);
        named(&mut d, o, "Other");
        block(&mut d, &["5 cm", "2 cm", "0.2 cm"]);
        let mut asset = NestingAsset::default();
        synchronize(&mut asset, &d, false);
        asset.create_study().unwrap();
        assert!(asset.generate_study(0).error.is_empty());
        let current: Vec<String> = asset.sources.iter().map(|s| s.url.clone()).collect();
        let labels: Vec<String> = asset.sources.iter().map(|s| s.label.clone()).collect();
        // as an earlier version saved it: sources keyed by occurrence path
        let top = format!("{}:1", d.component_name(root).unwrap());
        let legacy = |url: &str| {
            let i = current.iter().position(|u| u == url).unwrap();
            let occ = ["Plate:1", "Other:1"][i];
            format!("{top}+{occ}")
        };
        for s in &mut asset.sources {
            s.url = legacy(&s.url);
        }
        let study = &mut asset.studies[0];
        for c in &mut study.components {
            c.url = legacy(&c.url);
        }
        study.ignored_shapes = vec![legacy(&current[1])];
        for sheet in study.nests.iter_mut().flat_map(|n| &mut n.sheets) {
            for item in &mut sheet.items {
                item.url = legacy(&item.url);
            }
        }
        // a file source and an unknown path are left alone
        let mut file = asset.sources[0].clone();
        file.url = format!("{top}+Plate:1");
        file.data_file = Some("file:///plate.dxf".into());
        let mut gone = asset.sources[0].clone();
        gone.url = format!("{top}+Gone:1");
        synchronize(&mut asset, &d, false);
        let study = &asset.studies[0];
        let urls: Vec<&str> = study.components.iter().map(|c| c.url.as_str()).collect();
        assert_eq!(urls, [current[0].as_str(), current[1].as_str()]);
        assert_eq!(study.ignored_shapes, [current[1].clone()]);
        assert!(
            study
                .nests
                .iter()
                .flat_map(|n| &n.sheets)
                .flat_map(|s| &s.items)
                .all(|i| current.contains(&i.url))
        );
        let kept: Vec<&str> = asset.sources.iter().map(|s| s.label.as_str()).collect();
        assert_eq!(kept, [labels[0].as_str(), labels[1].as_str()]);
        assert!(asset.generate_study(0).error.is_empty());
        // the root's own body was keyed by the design's occurrence alone
        assert_eq!(legacy_url(&top, &top), top);
        // a path no current source has the shape of is left alone
        let mut a = NestingAsset::default();
        gone.url = format!("{top}+Gone:2");
        a.sources = vec![file.clone(), gone.clone()];
        let mut renamed = asset.sources[0].clone();
        renamed.occurrence = Some("Plate:1".into());
        upgrade_legacy_urls(&mut a, std::slice::from_ref(&renamed));
        assert_eq!(a.sources[0].url, file.url);
        assert_eq!(a.sources[1].url, gone.url);
        // a renamed occurrence is the one source not taken with its path's shape
        gone.url = format!("{top}+Gone:1");
        a.sources = vec![file.clone(), gone.clone()];
        upgrade_legacy_urls(&mut a, std::slice::from_ref(&renamed));
        assert_eq!(a.sources[1].url, renamed.url);
        // but not when two such keys, or two such sources, could be it
        let mut twin = gone.clone();
        twin.url = format!("{top}+Twin:1");
        a.sources = vec![gone.clone(), twin.clone()];
        upgrade_legacy_urls(&mut a, std::slice::from_ref(&renamed));
        assert_eq!(a.sources[0].url, gone.url);
        assert_eq!(a.sources[1].url, twin.url);
        let mut other = asset.sources[1].clone();
        other.occurrence = Some("Other:1".into());
        a.sources = vec![gone.clone()];
        upgrade_legacy_urls(&mut a, &[renamed.clone(), other.clone()]);
        assert_eq!(a.sources[0].url, gone.url);
        // a source the exact path took is not taken again
        let mut plate = gone.clone();
        plate.url = format!("{top}+Plate:1");
        a.sources = vec![plate, gone.clone()];
        upgrade_legacy_urls(&mut a, &[renamed.clone(), other.clone()]);
        assert_eq!(a.sources[0].url, renamed.url);
        assert_eq!(a.sources[1].url, other.url);
    }

    #[test]
    fn a_study_saved_with_occurrence_path_keys_survives_a_rename() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (o, plate) = component(&mut d, root);
        named(&mut d, o, "Plate");
        block(&mut d, &["4 cm", "3 cm", "0.2 cm"]);
        let mut asset = NestingAsset::default();
        synchronize(&mut asset, &d, false);
        asset.create_study().unwrap();
        let current = asset.sources[0].url.clone();
        // as an earlier version saved it while the design had another name; the occurrence
        // renamed since
        let legacy = "Untitled:1+Plate:1".to_string();
        assert_ne!(d.component_name(root).unwrap(), "Untitled");
        asset.sources[0].url.clone_from(&legacy);
        asset.studies[0].components[0].url.clone_from(&legacy);
        d.set_component_name(plate, "Board").unwrap();
        synchronize(&mut asset, &d, false);
        assert_eq!(asset.studies[0].components[0].url, current);
        assert!(asset.generate_study(0).error.is_empty());
        // the root's own body, keyed by the design's occurrence alone
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        block(&mut d, &["4 cm", "3 cm", "0.2 cm"]);
        let mut asset = NestingAsset::default();
        synchronize(&mut asset, &d, false);
        asset.create_study().unwrap();
        let current = asset.sources[0].url.clone();
        assert_ne!(d.component_name(root).unwrap(), "Untitled");
        let legacy = "Untitled:1".to_string();
        asset.sources[0].url.clone_from(&legacy);
        asset.studies[0].components[0].url.clone_from(&legacy);
        synchronize(&mut asset, &d, false);
        assert_eq!(asset.studies[0].components[0].url, current);
        // two first occurrences both renamed: their keys share a shape and pair up with
        // the sources in the order the design lists them
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let mut parts = Vec::new();
        for (name, size) in [("A", "0.2 cm"), ("B", "0.3 cm")] {
            let (o, c) = component(&mut d, root);
            named(&mut d, o, name);
            block(&mut d, &["4 cm", "3 cm", size]);
            parts.push(c);
        }
        let mut asset = NestingAsset::default();
        synchronize(&mut asset, &d, false);
        asset.create_study().unwrap();
        let current: Vec<String> = asset.sources.iter().map(|s| s.url.clone()).collect();
        for (i, legacy) in ["Untitled:1+A:1", "Untitled:1+B:1"].into_iter().enumerate() {
            asset.sources[i].url = legacy.into();
            asset.studies[0].components[i].url = legacy.into();
        }
        d.set_component_name(parts[0], "X").unwrap();
        d.set_component_name(parts[1], "Y").unwrap();
        synchronize(&mut asset, &d, false);
        let urls: Vec<String> = asset.studies[0]
            .components
            .iter()
            .map(|c| c.url.clone())
            .collect();
        assert_eq!(urls, current);
        assert!(asset.generate_study(0).error.is_empty());
    }

    #[test]
    fn a_sheet_metal_source_is_its_flat_pattern_never_flipped() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        let l = [[0., 0.], [10., 0.], [10., 2.], [4., 2.], [4., 6.], [0., 6.]];
        for i in 0..l.len() {
            let (a, b) = (l[i], l[(i + 1) % l.len()]);
            d.add_sketch_line(k, [a[0], a[1], 0.], [b[0], b[1], 0.])
                .unwrap();
        }
        d.add_base_flange(k, 0, "2 mm", "2 mm", SheetSide::Positive)
            .unwrap();
        let sheet = d.component_bodies(root).unwrap()[0];
        d.create_flat_pattern(sheet, None).unwrap();
        let (sources, materials) = nest_sources(&d, false);
        assert_eq!(sources.len(), 1);
        assert_eq!(sources[0].kind, SourceKind::SheetMetalWithFlatPattern);
        assert!((materials[0].thickness - 2.0).abs() < 1e-9);
        let (flat, face) = effective_face(&d, root, false).unwrap();
        let seen = |flipped: bool| {
            NestSource::from_body(
                String::new(),
                None,
                String::new(),
                1,
                &flat.brep,
                Some(face),
                false,
                flipped,
            )
            .unwrap()
            .outline
        };
        assert_ne!(seen(true), seen(false));
        assert_eq!(sources[0].outline, seen(false));
    }

    #[test]
    fn synchronizing_replaces_design_sources_and_keeps_file_sources() {
        let mut d = Design::new_parametric();
        block(&mut d, &["4 cm", "3 cm", "0.5 cm"]);
        let mut asset = NestingAsset::default();
        let file = NestSource {
            label: String::new(),
            url: "file".into(),
            occurrence: None,
            data_file: Some("file".into()),
            material_id: "Steel".into(),
            kind: SourceKind::Body,
            outline: vec![(0., 0.), (1., 0.), (1., 1.)],
            segments: Vec::new(),
            quantity: 1,
            grain: 0.0,
        };
        asset.sources.push(file.clone());
        // a document material of the same name within 0.001 mm is used under its own id
        asset.materials.push(NestMaterial {
            id: "Plate stock".into(),
            material_type: "Steel".into(),
            thickness: 5.0009,
            nesting: None,
            details: Default::default(),
        });
        synchronize(&mut asset, &d, false);
        assert!(asset.manufacture_ready);
        assert_eq!(asset.sources.len(), 2);
        assert_eq!(asset.sources[0], file);
        assert_eq!(asset.sources[1].material_id, "Plate stock");
        assert_eq!(asset.sources[1].label, "Source File.1");
        // the first setup made the default stock
        assert_eq!(asset.materials.len(), 2);
        assert_eq!(asset.materials[1].id, "Generic - 0.5mm");
        assert_eq!(asset.packagings.len(), 1);
        // a second pass does not repeat the design's source, which keeps its label
        synchronize(&mut asset, &d, false);
        assert_eq!(asset.sources.len(), 2);
        assert_eq!(asset.sources[1].label, "Source File.1");
        assert_eq!(asset.create_study(), Some(0));
        assert_eq!(asset.studies[0].components.len(), 2);
        // another thickness is another material, made with its sheet
        let mut d = Design::new_parametric();
        block(&mut d, &["4 cm", "3 cm", "0.3 cm"]);
        synchronize(&mut asset, &d, false);
        assert_eq!(asset.materials.len(), 3);
        assert_eq!(asset.materials[2].id, "Steel - 3mm");
        assert_eq!(asset.sources[1].material_id, "Steel - 3mm");
        assert_eq!(asset.sources[1].label, "Source File.2");
        assert_eq!(
            asset
                .packagings
                .iter()
                .map(|p| (p.name.as_str(), p.material_id.as_str(), p.is_active))
                .collect::<Vec<_>>(),
            [
                ("Packaging.1", "Generic - 0.5mm", true),
                ("Packaging.2", "Steel - 3mm", true)
            ]
        );
        // and not made again
        synchronize(&mut asset, &d, false);
        assert_eq!((asset.materials.len(), asset.packagings.len()), (3, 2));
    }

    #[test]
    fn a_sketch_component_is_nested_by_its_first_sketch() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (_, drawn) = component(&mut d, root);
        let first = d.add_sketch_on_frame(None, SketchPlane::XZ).unwrap();
        d.add_sketch_two_point_rectangle(first, [0., 0.], [4., 3.])
            .unwrap();
        d.add_sketch_circle(first, [2., 1., 0.], 0.5).unwrap();
        let second = sketch(&mut d);
        assert!(nest_sources(&d, false).0.is_empty());
        author(&mut d, drawn, |a| {
            a.set_component_type(NestComponentType::Sketch)
        });
        assert_eq!(effective_sketch(&d, drawn), Some(first));
        let (sources, materials) = nest_sources(&d, false);
        assert_eq!(sources.len(), 1);
        assert_eq!(sources[0].kind, SourceKind::Sketch);
        assert_eq!(sources[0].kind.type_number(), 3);
        assert_eq!(sources[0].segments.len(), 5);
        assert!((area(&sources[0].outline) - 1200.).abs() < 1e-6);
        // no body to measure: the thickness is an inch
        assert_eq!(materials[0].thickness, 25.4);
        // it nests and exports like any other source
        let mut asset = NestingAsset::default();
        apply(&mut asset, sources, materials);
        let study = asset
            .create_study_with(true, |s| {
                s.props.insert("jobQuantity".into(), 1.);
            })
            .unwrap();
        assert_eq!(asset.generate_study(study).error, "");
        let dir = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("sheet.dxf");
        asset.studies[study].nests[0].sheets[0]
            .export_dxf(&path, d.unit_system())
            .unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        std::fs::remove_dir_all(dir).unwrap();
        assert_eq!(text.matches("0\nCIRCLE\n").count(), 1);
        assert_eq!(text.matches("0\nLINE\n8\n1\n").count(), 4);
        // with an authored body type and no body, only an authored sketch is nested
        author(&mut d, drawn, |a| {
            a.set_component_type(NestComponentType::Body)
        });
        assert_eq!(effective_sketch(&d, drawn), None);
        assert!(nest_sources(&d, false).0.is_empty());
        mark(&mut d, AttributeTarget::Entry(second), AUTHORING_KEY);
        let (sources, _) = nest_sources(&d, false);
        assert_eq!(sources[0].kind, SourceKind::Body);
        assert!((area(&sources[0].outline) - 100.).abs() < 1e-6);
    }

    #[test]
    fn a_body_without_a_planar_face_is_nested_by_its_first_sketch() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (_, ball) = component(&mut d, root);
        d.add_primitive(PrimitiveShape::Sphere, SketchPlane::XY, &["2 cm"], 3)
            .unwrap();
        assert!(nest_sources(&d, false).0.is_empty());
        let k = sketch(&mut d);
        assert_eq!(effective_sketch(&d, ball), Some(k));
        let (sources, _) = nest_sources(&d, false);
        assert!((area(&sources[0].outline) - 100.).abs() < 1e-6);
    }

    #[test]
    fn a_sketch_authored_beside_a_plate_is_no_part_of_its_shape() {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let (_, plate) = component(&mut d, root);
        block(&mut d, &["4 cm", "3 cm", "1 cm"]);
        let plain = nest_sources(&d, false).0;
        let k = sketch(&mut d);
        mark(&mut d, AttributeTarget::Entry(k), AUTHORING_KEY);
        assert_eq!(authored_sketches(&d, plate), [k]);
        let with_sketch = nest_sources(&d, false).0;
        assert_eq!(with_sketch[0].segments, plain[0].segments);
        assert_eq!(with_sketch[0].outline, plain[0].outline);
    }
}
