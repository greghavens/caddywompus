//! Local history bundles containing an SMB body list and a JSON construction recipe.
use crate::{
    Design, DesignError, DesignResult, OccurrenceKey,
    assets::AppearanceOwner,
    geometry::{BodyOperation, boxes_meet, combine_imports},
    types::IDENTITY,
};
use cw_brep::BRepBody;
use serde::Deserialize;
use std::collections::{BTreeMap, HashMap, HashSet};

#[derive(Debug)]
pub struct Import {
    pub name: String,
    pub design: Design,
}
#[derive(Deserialize)]
struct Recipe {
    features: Vec<Node>,
    recipe: Vec<Vec<serde_json::Value>>,
}
#[derive(Deserialize)]
struct Node {
    id: String,
    #[serde(rename = "type")]
    kind: String,
    #[serde(default)]
    data: Data,
}
#[derive(Default, Deserialize)]
#[serde(rename_all = "camelCase")]
struct Data {
    index: Option<usize>,
    color: Option<[f64; 4]>,
    solids: Option<Vec<String>>,
    #[serde(default)]
    holes: Vec<Option<String>>,
    is_multicolor: Option<bool>,
}
fn invalid() -> DesignError {
    DesignError::bad_call("invalid body construction recipe")
}
fn failure(error: impl std::fmt::Display) -> DesignError {
    DesignError::bad_call(error.to_string())
}

/// Take the last top-level member of each supported type, without extracting paths.
pub fn import_zip(bytes: &[u8]) -> DesignResult<Import> {
    let archive = cw_zip::ZipArchive::new(bytes).map_err(failure)?;
    let mut bodies = None;
    let mut recipe = None;
    let mut name = String::new();
    for entry in archive.entries() {
        let key = entry.decoded_name();
        if key.contains(['/', '\\']) {
            continue;
        }
        if key.ends_with(".smb") {
            name = key.replace(".smb", "");
            bodies = Some(entry);
        }
        if key.ends_with(".json") {
            recipe = Some(entry);
        }
    }
    let data = archive.read(bodies.ok_or_else(invalid)?).map_err(failure)?;
    let transient = cw_brep::bodies_from_bytes(&data).map_err(failure)?;
    let source = archive.read(recipe.ok_or_else(invalid)?).map_err(failure)?;
    Ok(Import {
        name,
        design: rebuild(&source, &transient)?,
    })
}

type Nodes<'a> = HashMap<&'a str, &'a Node>;
fn visit<'a>(
    id: &'a str,
    nodes: &Nodes<'a>,
    visiting: &mut HashSet<&'a str>,
    done: &mut HashSet<&'a str>,
    order: &mut Vec<&'a str>,
) -> DesignResult<()> {
    if done.contains(id) {
        return Ok(());
    }
    if visiting.len() >= 256 || !visiting.insert(id) {
        return Err(invalid());
    }
    let data = &nodes.get(id).ok_or_else(invalid)?.data;
    if let Some(solids) = &data.solids {
        for child in solids.iter().chain(data.holes.iter().flatten()) {
            visit(child, nodes, visiting, done, order)?;
        }
    }
    visiting.remove(id);
    done.insert(id);
    order.push(id);
    Ok(())
}
/// Count visits through shared subgraphs, even though construction is memoized.
fn hole_counts<'a>(roots: &[&'a str], nodes: &Nodes<'a>) -> DesignResult<HashMap<&'a str, usize>> {
    let mut order = Vec::new();
    let mut visiting = HashSet::new();
    let mut done = HashSet::new();
    let mut visits = HashMap::<&str, usize>::new();
    for &root in roots {
        visit(root, nodes, &mut visiting, &mut done, &mut order)?;
        *visits.entry(root).or_default() += 1;
    }
    let mut counts = HashMap::<&str, usize>::new();
    for id in order.into_iter().rev() {
        let weight = visits[id];
        let data = &nodes[id].data;
        if let Some(solids) = &data.solids {
            for key in solids.iter().chain(data.holes.iter().flatten()) {
                let count = visits.entry(key).or_default();
                *count = count.checked_add(weight).ok_or_else(invalid)?;
            }
            for key in data.holes.iter().flatten() {
                let count = counts.entry(key).or_default();
                *count = count.checked_add(weight).ok_or_else(invalid)?;
            }
        }
    }
    Ok(counts)
}

struct Builder<'a> {
    design: Design,
    nodes: Nodes<'a>,
    source: &'a [BRepBody],
    originals: HashMap<usize, u64>,
    groups: HashMap<&'a str, Vec<u64>>,
    remaining: HashMap<&'a str, usize>,
    bodies: BTreeMap<u64, BRepBody>,
    owners: HashMap<u64, OccurrenceKey>,
}
impl<'a> Builder<'a> {
    fn color(&mut self, id: u64, rgba: [u8; 4]) -> DesignResult<()> {
        let name = format!("#{:08x}", u32::from_be_bytes(rgba));
        self.design
            .set_appearance(&AppearanceOwner::Body(id, 0), Some(&name))?;
        Ok(())
    }
    fn combine(
        &mut self,
        target: u64,
        tools: &[u64],
        operation: BodyOperation,
        keep: bool,
    ) -> DesignResult<()> {
        if tools.is_empty() {
            return Ok(());
        }
        let result = combine_imports(&self.bodies, target, tools, operation).ok_or_else(invalid)?;
        self.design.activate_occurrence(self.owners[&target])?;
        self.design
            .combine_imports(target, tools.to_vec(), operation, keep)?;
        self.bodies.insert(target, result);
        if !keep {
            for tool in tools {
                self.bodies.remove(tool);
            }
        }
        Ok(())
    }
    fn cut(&mut self, solids: &[u64], tools: &[u64], consume: bool) -> DesignResult<()> {
        for (position, target) in solids.iter().copied().enumerate() {
            let keep = !consume || position + 1 < solids.len();
            let body = self.bodies.get(&target).ok_or_else(invalid)?;
            if keep
                && !tools
                    .iter()
                    .any(|key| self.bodies.get(key).is_some_and(|t| boxes_meet(body, t)))
            {
                continue;
            }
            self.combine(target, tools, BodyOperation::Cut, keep)?;
        }
        Ok(())
    }
    fn build(
        &mut self,
        id: &'a str,
        owner: OccurrenceKey,
        inherited: Option<[u8; 4]>,
        depth: usize,
    ) -> DesignResult<Vec<u64>> {
        if depth >= 256 {
            return Err(invalid());
        }
        if let Some(result) = self.groups.get(id) {
            return Ok(result.clone());
        }
        let node = *self.nodes.get(id).ok_or_else(invalid)?;
        let data = &node.data;
        let color = inherited
            .or_else(|| data.color.map(|v| v.map(|c| (c * 255.) as u8)))
            .unwrap_or([128, 128, 128, 255]);
        if node.kind == "importedBody" {
            let index = data.index.ok_or_else(invalid)?;
            if let Some(&key) = self.originals.get(&index) {
                return Ok(vec![key]);
            }
            let body = self.source.get(index).ok_or_else(invalid)?;
            self.design.activate_occurrence(owner)?;
            let key = self.design.add_imported_body(body)?.index();
            self.originals.insert(index, key);
            self.bodies.insert(key, body.clone());
            self.owners.insert(key, owner);
            self.color(key, color)?;
            return Ok(vec![key]);
        }
        if node.kind != "group" {
            return Ok(Vec::new());
        }
        let uniform = !data.is_multicolor.ok_or_else(invalid)?;
        let pass = uniform.then_some(color);
        let mut solids = Vec::new();
        for child in data.solids.as_ref().ok_or_else(invalid)? {
            solids.extend(self.build(child, owner, pass, depth + 1)?);
        }
        let mut holes = Vec::new();
        for child in data.holes.iter().flatten() {
            holes.extend(self.build(child, owner, pass, depth + 1)?);
        }
        let mut retained = Vec::new();
        let mut consumed = Vec::new();
        for (i, tool) in holes.into_iter().enumerate() {
            let name = data
                .holes
                .get(i)
                .and_then(Option::as_ref)
                .ok_or_else(invalid)?;
            let remaining = self.remaining.get_mut(name.as_str()).ok_or_else(invalid)?;
            *remaining = remaining.checked_sub(1).ok_or_else(invalid)?;
            if *remaining > 0 {
                retained.push(tool)
            } else {
                consumed.push(tool)
            }
        }
        self.cut(&solids, &retained, false)?;
        self.cut(&solids, &consumed, true)?;
        let mut unique = HashSet::new();
        solids.retain(|key| unique.insert(*key));
        if solids.iter().any(|key| !self.bodies.contains_key(key)) {
            return Err(invalid());
        }
        if solids.iter().enumerate().any(|(i, a)| {
            solids[..i]
                .iter()
                .any(|b| boxes_meet(&self.bodies[a], &self.bodies[b]))
        }) {
            self.combine(solids[0], &solids[1..], BodyOperation::Join, false)?;
            solids.truncate(1);
        }
        if uniform {
            for &key in &solids {
                self.color(key, color)?
            }
        }
        self.groups.insert(id, solids.clone());
        Ok(solids)
    }
}

pub fn rebuild(recipe: &[u8], source: &[BRepBody]) -> DesignResult<Design> {
    let recipe: Recipe = serde_json::from_slice(recipe).map_err(failure)?;
    let mut nodes = Nodes::new();
    for node in &recipe.features {
        nodes.entry(&node.id).or_insert(node);
    }
    let roots: Vec<_> = recipe
        .recipe
        .iter()
        .filter_map(|row| row.first())
        .map(|value| value.as_str().ok_or_else(invalid))
        .collect::<DesignResult<_>>()?;
    let remaining = hole_counts(&roots, &nodes)?;
    let mut builder = Builder {
        design: Design::new_parametric(),
        source,
        nodes,
        remaining,
        originals: HashMap::new(),
        groups: HashMap::new(),
        bodies: BTreeMap::new(),
        owners: HashMap::new(),
    };
    builder
        .design
        .set_distance_display_units(cw_units::DistanceUnits::Millimeter as i32)?;
    let root = builder.design.root_component_key();
    for id in roots {
        builder.design.activate_root_component()?;
        let occurrence = builder.design.add_new_component(root, IDENTITY)?;
        builder.build(id, occurrence, None, 0)?;
    }
    builder.design.activate_root_component()?;
    Ok(builder.design)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::FeatureGeometry;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Point3, Vector3};
    use serde_json::json;

    fn block(x: f64, size: f64) -> BRepBody {
        let bounds = OrientedBoundingBox3D::create(
            Point3::new(x, 0., 0.),
            Vector3::X,
            Vector3::Y,
            size,
            size,
            size,
        )
        .unwrap();
        TemporaryBRepManager::get().create_box(&bounds).unwrap()
    }
    fn recipe(roots: serde_json::Value) -> Vec<u8> {
        serde_json::to_vec(&json!({"features":[
            {"id":"left","type":"importedBody","data":{"index":0,"color":[0,0,1,1]}},
            {"id":"right","type":"importedBody","data":{"index":1}},
            {"id":"hole","type":"importedBody","data":{"index":2}},
            {"id":"one","type":"group","data":{"isMulticolor":false,"color":[1,0.5,0,0.75],"solids":["left"],"holes":["hole"]}},
            {"id":"two","type":"group","data":{"isMulticolor":true,"solids":["right"],"holes":["hole"]}},
            {"id":"pair","type":"group","data":{"isMulticolor":true,"solids":["one","two"]}}
        ],"recipe":roots})).unwrap()
    }
    fn combines(design: &Design) -> Vec<(BodyOperation, bool)> {
        design
            .entries()
            .into_iter()
            .filter_map(|entry| match design.feature_geometry(entry).ok()? {
                Some(FeatureGeometry::ImportedCombine {
                    operation,
                    keep_tools,
                    ..
                }) => Some((operation, keep_tools)),
                _ => None,
            })
            .collect()
    }
    #[test]
    fn shared_tool_is_consumed_on_last_root_and_replayed() {
        let bodies = [block(0., 4.), block(0., 6.), block(0., 2.)];
        let data = recipe(json!([[], ["one", 42], ["two"]]));
        let mut zip = cw_zip::ArchiveBuilder::new();
        zip.add_file("first.smb", b"ignored").unwrap();
        zip.add_file(
            "part.smb.copy.smb",
            &cw_brep::bodies_to_bytes(&bodies).unwrap(),
        )
        .unwrap();
        zip.add_file("recipe.json", &data).unwrap();
        zip.add_file("extra/other.json", b"ignored").unwrap();
        let archive = zip.to_vec(Default::default()).unwrap();
        let imported = import_zip(&archive).unwrap();
        assert_eq!(imported.name, "part.copy");
        let d = imported.design;
        assert_eq!(d.all_components().len(), 3);
        assert_eq!(
            combines(&d),
            [(BodyOperation::Cut, true), (BodyOperation::Cut, false)]
        );
        let copy =
            crate::document::import_f3d_bytes(&crate::document::export_f3d_bytes(&d).unwrap())
                .unwrap();
        for design in [&d, &copy] {
            let solids = design.solid_bodies();
            assert_eq!(solids.len(), 2);
            for (body, expected) in solids.iter().zip([56., 208.]) {
                let volume = body.volume(1e-6).unwrap();
                assert!((volume - expected).abs() < 1e-6, "{volume}");
            }
            let component = design.solid_body_components()[0];
            let keys = design.component_bodies(component).unwrap();
            assert_eq!(keys.len(), 1);
            assert_eq!(
                design
                    .appearance(&AppearanceOwner::Body(keys[0].source(), 0))
                    .unwrap()
                    .as_deref(),
                Some("#ff7f00bf")
            );
        }
    }
    #[test]
    fn repeated_group_retains_tool_and_disjoint_solids_skip_join() {
        let bodies = [block(0., 4.), block(12., 4.), block(0., 2.)];
        let design = rebuild(&recipe(json!([["one"], ["one"]])), &bodies).unwrap();
        assert_eq!(combines(&design), [(BodyOperation::Cut, true)]);
        assert_eq!(design.solid_bodies().len(), 2);
        let design = rebuild(&recipe(json!([["pair"]])), &bodies).unwrap();
        assert_eq!(
            combines(&design),
            [(BodyOperation::Cut, true), (BodyOperation::Cut, false)]
        );
        assert_eq!(design.solid_bodies().len(), 2);
    }
    #[test]
    fn joining_overlaps_and_rejecting_cycles() {
        let source=br#"{"features":[{"id":"a","type":"importedBody","data":{"index":0}},{"id":"b","type":"importedBody","data":{"index":1}},{"id":"g","type":"group","data":{"solids":["a","b"],"isMulticolor":true}}],"recipe":[["g"]]}"#;
        let d = rebuild(source, &[block(0., 2.), block(1., 2.)]).unwrap();
        assert_eq!(combines(&d), [(BodyOperation::Join, false)]);
        assert_eq!(d.solid_bodies().len(), 1);
        assert!((d.solid_bodies()[0].volume(1e-6).unwrap() - 12.).abs() < 1e-6);
        assert!(rebuild(br#"{"features":[{"id":"g","type":"group","data":{"solids":["g"],"isMulticolor":true}}],"recipe":[["g"]]}"#,&[]).is_err());
    }
}
