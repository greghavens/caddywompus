//! Resolve the component paths, mesh occurrences and views of a local design.

use super::{
    Node, Package, Stream,
    geometry::{self, Bounds},
    pack::{PACK_FILE, PackTransform, PackWriter},
    properties,
};
use crate::{
    atf::{model::Rgba, settings::TessellationSettings},
    error::{Result, TranslatorError},
    neutron::{BodyGeometry, LocalDesign},
    tess,
};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use uuid::Uuid;

fn stream() -> PackWriter {
    PackWriter::new(PACK_FILE)
}

fn material(color: Option<Rgba>) -> Value {
    let c = color.unwrap_or(Rgba {
        r: 185,
        g: 185,
        b: 185,
        a: 255,
    });
    let channel = |v| f64::from(v) / 255.;
    let diffuse = json!({"r":channel(c.r),"g":channel(c.g),"b":channel(c.b),"a":1});
    json!({"version":2,"userassets":["0"],"materials":{"0":{"definition":"SimplePhong","properties":{
        "integers":{"mode":4},"booleans":{"generic_is_metal":false,"generic_backface_cull":false},
        "scalars":{"generic_transparency":{"units":"","values":[1.-channel(c.a)]}},
        "colors":{"generic_diffuse":{"values":[diffuse]}}}}}})
}

fn child(nodes: &mut Vec<Node>, parent: usize, name: &str) -> usize {
    let index = nodes.len();
    nodes[parent].children.push(index);
    nodes.push(Node::new(name.into(), Some(parent)));
    index
}

fn tree(w: &mut PackWriter, nodes: &[Node], index: usize, views: u32) {
    let node = &nodes[index];
    w.transform(&PackTransform::None);
    w.u8(u8::from(node.fragment.is_some()));
    w.u8(1);
    w.u32v(if index == 0 { 0 } else { index as u32 + 1 });
    if let Some(fragment) = node.fragment {
        w.u32v(1);
        w.u32v(fragment);
    } else {
        w.u32v(node.children.len() as u32 + if index == 0 { views } else { 0 });
        for &c in &node.children {
            tree(w, nodes, c, views)
        }
    }
    if index == 0 {
        for i in 0..views {
            w.transform(&PackTransform::None);
            w.bytes(&[2, 1, 0, 1]);
            w.u32(i);
        }
    }
}

fn cameras(package: &mut Package, design: &LocalDesign, bounds: Bounds) -> Result<Vec<Value>> {
    let mut definitions = stream();
    let mut instances = stream();
    let mut views = vec![];
    let center = bounds.center();
    let span = (0..3)
        .map(|i| bounds.max[i] - bounds.min[i])
        .fold(0.0, f64::max)
        .max(1e-6);
    let home = [1., -1., 1.];
    for (i, (name, dir)) in [
        ("", home),
        ("TOP", [0., 0., 1.]),
        ("FRONT", [0., -1., 0.]),
        ("RIGHT", [1., 0., 0.]),
        ("HOME", home),
    ]
    .into_iter()
    .enumerate()
    {
        let mut eye = std::array::from_fn(|j| center[j] + 2. * span * dir[j]);
        let mut target = center;
        let mut up = if i == 1 { [0., 1., 0.] } else { [0., 0., 1.] };
        let mut ortho = true;
        let mut angle = 45.;
        if (i == 0 || i == 4)
            && let Some(c) = &design.camera
        {
            eye = [c.eye.x, c.eye.y, c.eye.z].map(|v| v * 10.);
            target = [c.target.x, c.target.y, c.target.z].map(|v| v * 10.);
            up = [c.up.x, c.up.y, c.up.z];
            ortho = !c.perspective;
            angle = c.field_of_view.to_degrees();
        }
        Stream::Camera.begin(&mut definitions);
        definitions.u8(u8::from(ortho));
        let mut camera = vec![];
        for x in eye
            .into_iter()
            .chain(target)
            .chain(up)
            .chain([1., angle, span * 1.8])
        {
            definitions.f32(x as f32);
            camera.push(x);
        }
        camera.push(f64::from(u8::from(ortho)));
        Stream::Instance.begin(&mut instances);
        instances.u8(1);
        instances.u32(i as u32);
        instances.transform(&PackTransform::None);
        instances.path_id(&[i as u32 + 1]);
        if i > 0 {
            views.push(json!({"type":"view","role":"3d","name":name,"guid":Uuid::new_v4().to_string(),"camera":camera,"status":"success"}));
        }
    }
    package.pack("CameraDefinitions.bin", Stream::Camera, definitions)?;
    package.pack("CameraList.bin", Stream::Instance, instances)?;
    Ok(views)
}

pub(super) fn build(design: &LocalDesign) -> Result<Package> {
    let mut nodes = vec![Node::new(design.name.clone(), None)];
    let root = child(&mut nodes, 0, &design.root().name);
    let mut paths = BTreeMap::new();
    let mut world = Bounds::empty();
    let mut topology = vec![];
    let mut materials = json!({});
    let mut geometry = stream();
    let mut metadata = stream();
    let mut fragments = stream();
    let settings = TessellationSettings {
        face_mesh_segment: true,
        ..Default::default()
    };
    for occurrence in design.body_occurrences(true) {
        let body = &design.components[occurrence.component].bodies[occurrence.body];
        let mesh = match &body.geometry {
            BodyGeometry::Brep(b) => {
                tess::tessellate_body(b, &settings)?.transformed(&occurrence.world)
            }
            BodyGeometry::Mesh(m) | BodyGeometry::TSpline(m) => m.transformed(&occurrence.world),
        };
        if mesh.is_empty() {
            continue;
        }
        let mut parent = root;
        let mut component = 0;
        let mut path = vec![0];
        for &i in &occurrence.path {
            let item = &design.components[component].occurrences[i];
            component = item.component;
            let (node, step) = *paths.entry((parent, i)).or_insert_with(|| {
                let step = nodes[parent].children.len() as u32;
                (child(&mut nodes, parent, &item.name), step)
            });
            path.push(step);
            parent = node;
        }
        path.push(nodes[parent].children.len() as u32);
        let id = child(&mut nodes, parent, &body.name);
        let index = fragments.entry_count() as u32;
        nodes[id].fragment = Some(index);
        nodes[id].material.clone_from(&body.material);
        materials[index.to_string()] = material(body.appearance);
        let g = geometry::write(&mesh, &mut geometry, &mut metadata)?;
        topology.push(g.topology);
        Stream::Fragment.begin(&mut fragments);
        fragments.u8(u8::from(occurrence.visible));
        fragments.u32v(index);
        fragments.u32v(index);
        // Local coordinates are centimetres. Bounds in the fragment are
        // relative to its origin, scaled to the scene's millimetres.
        fragments.transform(&PackTransform::UniformScaleRotationTranslation(
            10.,
            [0., 0., 0., 1.],
            g.translation,
        ));
        for p in [g.bounds.min, g.bounds.max] {
            fragments.vec3f(p.map(|v| (10. * v) as f32));
            world.add(std::array::from_fn(|j| g.translation[j] + p[j] * 10.));
        }
        fragments.u32v(id as u32 + 1);
        fragments.path_id(&path);
    }
    if fragments.entry_count() == 0 {
        return Err(TranslatorError::invalid("no SVF geometry"));
    }
    let mut package = Package::default();
    properties::write(&mut package, &nodes)?;
    let colors =
        json!({"version":"1.0","scene":{"SceneUnit":8206,"YIsUp":0},"materials":materials});
    package.json_asset("Materials.json.gz", "ProteinMaterials", colors.clone())?;
    package.json_asset("ProteinMaterials.json.gz", "ProteinMaterials", colors)?;
    let views = cameras(&mut package, design, world)?;
    package.pack("LightDefinitions.bin", Stream::Light, stream())?;
    package.pack("0.pf", Stream::Geometry, geometry)?;
    package.pack("GeometryMetadata.pf", Stream::Metadata, metadata)?;
    package.pack("FragmentList.pack", Stream::Fragment, fragments)?;
    package.pack("LightList.bin", Stream::Instance, stream())?;
    let mut instances = stream();
    tree(&mut instances, &nodes, 0, views.len() as u32 + 1);
    package.pack("InstanceTree.bin", Stream::Tree, instances)?;
    package.json_asset("Topology.json.gz", "Topology", json!(topology))?;
    package.pack("Set.bin", Stream::Set, stream())?;
    package.archive(json!({"version":"1.0","metadata":{
        "double sided geometry":{"value":true},"world bounding box":{"minXYZ":world.min,"maxXYZ":world.max},
        "world up vector":{"XYZ":[0,0,1]},"world front vector":{"XYZ":[0,1,0]},"world north vector":{"XYZ":[0,0,1]},
        "distance unit":{"value":"millimeter"},"default display unit":{"value":"millimeter"},"default camera":{"index":4}
    }}),views)?;
    Ok(package)
}
