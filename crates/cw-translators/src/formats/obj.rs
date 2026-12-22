//! OBJ output and input (ui-commands-file-io.md §10.4, `atf_obj_consumer`).

use std::fmt::Write as _;
use std::path::PathBuf;

use super::mesh::{MeshCollector, MeshItem, cm_to, per_body_path, unique_names};
use crate::atf::model::{AtfData, AtfMesh, AtfNode, Rgba, Universe};
use crate::atf::processor::{ConsumeContext, Consumer, ConsumptionReturn, EventManager, Producer};
use crate::atf::settings::TessellationSettings;
use crate::error::{Result, TranslatorError};
use crate::options::{ObjConsumerOptions, ObjProducerOptions};
use crate::units::AtfUnit;

/// The attribute the importer tags imported meshes with.
pub const IMPORTED_MESH_ATTRIBUTE: &str = "netfabb.mesh_body";

/// The material name of a colour.
#[must_use]
pub fn material_name(c: Rgba) -> String {
    format!("color_{:02x}{:02x}{:02x}", c.r, c.g, c.b)
}

/// The OBJ text and, when any item has a colour, the companion MTL text. `mtl_file` is
/// the MTL file name referenced by `mtllib`.
#[must_use]
pub fn write(
    items: &[MeshItem],
    scale: f64,
    keep_face_segments: bool,
    normalize_normals: bool,
    mtl_file: &str,
) -> (String, Option<String>) {
    let names = unique_names(items);
    let colors: Vec<Rgba> = {
        let mut v: Vec<Rgba> = Vec::new();
        for c in items.iter().filter_map(|i| i.color) {
            if !v.contains(&c) {
                v.push(c);
            }
        }
        v
    };
    let mut s = String::from("# OBJ written by caddywompus\n");
    if !colors.is_empty() {
        let _ = writeln!(s, "mtllib {mtl_file}");
    }
    let mut base = 1usize;
    for (it, name) in items.iter().zip(&names) {
        let m = &it.mesh;
        let _ = writeln!(s, "o {name}");
        for p in &m.positions {
            let _ = writeln!(s, "v {} {} {}", p.x * scale, p.y * scale, p.z * scale);
        }
        let normals = if m.normals.len() == m.positions.len() {
            m.normals.clone()
        } else {
            m.computed_normals()
        };
        for n in &normals {
            let n = if normalize_normals {
                n.try_normalized().unwrap_or(*n)
            } else {
                *n
            };
            let _ = writeln!(s, "vn {} {} {}", n.x, n.y, n.z);
        }
        if let Some(c) = it.color {
            let _ = writeln!(s, "usemtl {}", material_name(c));
        }
        let segments = keep_face_segments && m.face_segments.len() == m.triangles.len();
        let mut current = None;
        for (k, t) in m.triangles.iter().enumerate() {
            if segments && current != Some(m.face_segments[k]) {
                current = Some(m.face_segments[k]);
                let _ = writeln!(s, "g {name}_face{}", m.face_segments[k]);
            }
            let [a, b, c] = t.map(|i| i as usize + base);
            let _ = writeln!(s, "f {a}//{a} {b}//{b} {c}//{c}");
        }
        base += m.positions.len();
    }
    let mtl = (!colors.is_empty()).then(|| {
        let mut t = String::from("# MTL written by caddywompus\n");
        for c in &colors {
            let [r, g, b, a] = c.to_unit();
            let _ = writeln!(t, "newmtl {}\nKd {r} {g} {b}\nd {a}\n", material_name(*c));
        }
        t
    });
    (s, mtl)
}

/// `ATF::OBJConsumer`.
#[derive(Debug)]
pub struct ObjConsumer {
    path: PathBuf,
    options: ObjConsumerOptions,
    unit: AtfUnit,
    collector: MeshCollector,
    written: Vec<PathBuf>,
}

impl ObjConsumer {
    /// A consumer writing to `path` in `unit`.
    #[must_use]
    pub fn new(path: impl Into<PathBuf>, options: ObjConsumerOptions, unit: AtfUnit) -> Self {
        let settings = options
            .tessellation
            .unwrap_or_else(TessellationSettings::mesh_export_defaults);
        Self {
            path: path.into(),
            options,
            unit,
            collector: MeshCollector::new(settings),
            written: Vec::new(),
        }
    }

    /// The files written by the last run.
    #[must_use]
    pub fn written(&self) -> &[PathBuf] {
        &self.written
    }

    fn emit(&mut self, path: PathBuf, items: &[MeshItem]) -> Result<()> {
        let mtl_path = path.with_extension("mtl");
        let mtl_name = mtl_path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        let (obj, mtl) = write(
            items,
            cm_to(self.unit),
            self.options.want_keep_face_segments,
            self.options.want_normalized_mesh_normal,
            &mtl_name,
        );
        std::fs::write(&path, obj).map_err(|e| TranslatorError::io(&path, &e, true))?;
        self.written.push(path);
        if let Some(m) = mtl {
            std::fs::write(&mtl_path, m).map_err(|e| TranslatorError::io(&mtl_path, &e, true))?;
            self.written.push(mtl_path);
        }
        Ok(())
    }
}

impl Consumer for ObjConsumer {
    fn begin_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
        self.collector.items.clear();
        self.written.clear();
        Ok(())
    }

    fn consume(
        &mut self,
        u: &Universe,
        ctx: &ConsumeContext,
        events: &mut EventManager,
    ) -> ConsumptionReturn {
        self.collector.consume(u, ctx, events);
        ConsumptionReturn::Continue
    }

    fn end_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
        let items = std::mem::take(&mut self.collector.items);
        if items.is_empty() {
            return Err(
                TranslatorError::failed("nothing to export").with_message_id("ExportMeshEmpty")
            );
        }
        if self.options.file_save_mode == 1 {
            let names = unique_names(&items);
            for (it, name) in items.iter().zip(&names) {
                let p = per_body_path(&self.path, name, "_");
                self.emit(p, std::slice::from_ref(it))?;
            }
            Ok(())
        } else {
            let p = self.path.clone();
            self.emit(p, &items)
        }
    }
}

/// `ATF::OBJProducer`: one polygon mesh per OBJ group, each tagged as an imported mesh.
#[derive(Debug)]
pub struct ObjProducer {
    bytes: Vec<u8>,
    name: String,
    options: ObjProducerOptions,
    unit: AtfUnit,
}

impl ObjProducer {
    /// A producer over the file bytes, coordinates in `unit`.
    #[must_use]
    pub fn new(
        bytes: Vec<u8>,
        name: impl Into<String>,
        options: ObjProducerOptions,
        unit: AtfUnit,
    ) -> Self {
        Self {
            bytes,
            name: name.into(),
            options,
            unit,
        }
    }

    /// The options.
    #[must_use]
    pub fn options(&self) -> &ObjProducerOptions {
        &self.options
    }
}

impl Producer for ObjProducer {
    fn load_universe(&mut self, _e: &mut EventManager) -> Result<Universe> {
        let scale = if self.unit.is_length() {
            self.unit.factor_to(AtfUnit::Centimeter)
        } else {
            1.0
        };
        let bodies = cw_mesh::readers::obj::read(&self.bytes, scale)
            .map_err(|e| TranslatorError::parse(e.to_string()))?;
        let mut u = Universe::new(self.name.clone(), Some(self.unit), false);
        for b in &bodies {
            let pm = b.mesh();
            let mut mesh = AtfMesh {
                positions: pm.node_coordinates(),
                ..AtfMesh::default()
            };
            for t in pm.triangle_node_indices().as_chunks::<3>().0 {
                mesh.triangles
                    .push(t.map(|i| u32::try_from(i).unwrap_or(0)));
            }
            let name = if b.name().is_empty() {
                self.name.clone()
            } else {
                b.name().to_string()
            };
            let mut node = AtfNode::new(name, AtfData::PolygonMesh(mesh));
            node.attributes
                .push((IMPORTED_MESH_ATTRIBUTE.to_string(), "true".to_string()));
            u.add_child(u.root(), node);
        }
        Ok(u)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Point3;

    fn tri_item(color: Option<Rgba>) -> MeshItem {
        MeshItem {
            name: "Body1".into(),
            instance_names: Vec::new(),
            node: 0,
            mesh: AtfMesh {
                positions: vec![
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(1.0, 0.0, 0.0),
                    Point3::new(0.0, 1.0, 0.0),
                ],
                triangles: vec![[0, 1, 2]],
                face_segments: vec![4],
                ..AtfMesh::default()
            },
            color,
        }
    }

    #[test]
    fn obj_text_with_groups_and_material() {
        let red = Rgba {
            r: 255,
            g: 0,
            b: 0,
            a: 255,
        };
        let (obj, mtl) = write(
            &[tri_item(Some(red)), tri_item(None)],
            10.0,
            true,
            false,
            "m.mtl",
        );
        assert!(obj.contains("mtllib m.mtl\n"));
        assert!(obj.contains("o Body1\n") && obj.contains("o Body1 (2)\n"));
        assert!(obj.contains("v 10 0 0\n"));
        assert!(obj.contains("g Body1_face4\n"));
        assert!(obj.contains("f 1//1 2//2 3//3\n") && obj.contains("f 4//4 5//5 6//6\n"));
        assert!(obj.contains("usemtl color_ff0000\n"));
        assert!(mtl.unwrap().contains("newmtl color_ff0000\nKd 1 0 0\n"));
        let (_, none) = write(&[tri_item(None)], 1.0, false, false, "m.mtl");
        assert!(none.is_none());
    }

    #[test]
    fn producer_reads_back_and_tags() {
        let (obj, _) = write(&[tri_item(None)], 1.0, false, false, "x.mtl");
        let mut p = ObjProducer::new(
            obj.into_bytes(),
            "x",
            ObjProducerOptions::default(),
            AtfUnit::Millimeter,
        );
        let u = p.load_universe(&mut EventManager::default()).unwrap();
        let occ = u.occurrences();
        assert_eq!(occ.len(), 1);
        let n = u.node(occ[0].node);
        assert_eq!(n.attributes[0].0, IMPORTED_MESH_ATTRIBUTE);
        let AtfData::PolygonMesh(m) = &n.data else {
            panic!()
        };
        assert_eq!(m.triangles.len(), 1);
        assert!((m.positions[1].x - 0.1).abs() < 1e-6);
    }
}
