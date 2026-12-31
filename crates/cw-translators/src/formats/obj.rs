//! OBJ output and input (ui-commands-file-io.md §10.4, `atf_obj_consumer`).

use std::fmt::Write as _;
use std::path::PathBuf;

use super::mesh::{MeshCollector, MeshItem, cm_to, per_body_file};
use crate::atf::model::{AtfData, AtfMesh, AtfNode, Rgba, Universe};
use crate::atf::processor::{ConsumeContext, Consumer, ConsumptionReturn, EventManager, Producer};
use crate::atf::settings::TessellationSettings;
use crate::error::{Result, TranslatorError};
use crate::options::{ObjConsumerOptions, ObjProducerOptions};
use crate::units::AtfUnit;

/// The attribute the importer tags imported meshes with.
pub const IMPORTED_MESH_ATTRIBUTE: &str = "netfabb.mesh_body";

/// The material name of a colour-only style: `R,G,B` in 0–255.
#[must_use]
pub fn material_name(c: Rgba) -> String {
    format!("{},{},{}", c.r, c.g, c.b)
}

/// The material written for a face that has no style after one that had.
pub const NO_MATERIAL: &str = "MATERIAL_NOT_DEFINED";

/// Mesh names made unique case-insensitively: a repeat gets `:` and its count
/// (`Body1`, `Body1:2`); an empty name becomes the mesh's running number (from 1).
#[must_use]
pub fn group_names(items: &[MeshItem]) -> Vec<String> {
    let mut seen: Vec<(String, usize)> = Vec::new();
    let mut out = Vec::with_capacity(items.len());
    for (k, it) in items.iter().enumerate() {
        let base = if it.name.is_empty() {
            (k + 1).to_string()
        } else {
            it.name.clone()
        };
        let key = base.to_lowercase();
        let name = match seen.iter_mut().find(|e| e.0 == key) {
            Some(e) => {
                e.1 += 1;
                format!("{base}:{}", e.1)
            }
            None => {
                seen.push((key, 1));
                base
            }
        };
        out.push(name);
    }
    out
}

/// The OBJ text and, when any item has a colour, the companion MTL text. `mtl_file` is
/// the MTL file name `mtllib` refers to. Numbers are C's `%f`; normals come from the
/// meshes (normalised when `normalize_normals`); with `face_segments` each mesh is an
/// `o` object and each face segment a `g` group numbered from 0 across the file,
/// otherwise each mesh is one `g` group.
#[must_use]
pub fn write(
    items: &[MeshItem],
    scale: f64,
    face_segments: bool,
    normalize_normals: bool,
    mtl_file: &str,
) -> (String, Option<String>) {
    use super::c_fixed as f;
    let names = group_names(items);
    let mut colors: Vec<Rgba> = Vec::new();
    for c in items.iter().filter_map(|i| i.color) {
        if !colors.contains(&c) {
            colors.push(c);
        }
    }
    let mut s = format!("# Wavefront OBJ file written by {}\n\n", super::TOOLKIT);
    if !colors.is_empty() {
        let _ = writeln!(s, "mtllib {mtl_file}\n");
    }
    let (mut nv, mut nvt, mut nvn, mut nf, mut ngroups) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut current_material: Option<String> = None;
    let mut segment_number = 0usize;
    for (it, name) in items.iter().zip(&names) {
        let m = &it.mesh;
        if face_segments {
            let _ = writeln!(s, "o {name}\n");
        } else {
            let _ = writeln!(s, "g {name}\n");
            ngroups += 1;
        }
        for p in &m.positions {
            let _ = writeln!(
                s,
                "v {} {} {}",
                f(p.x * scale),
                f(p.y * scale),
                f(p.z * scale)
            );
        }
        let has_uv = m.uvs.len() == m.positions.len() && !m.uvs.is_empty();
        if has_uv {
            for uv in &m.uvs {
                let _ = writeln!(s, "vt {} {} {}", f(uv[0]), f(uv[1]), f(0.0));
            }
        }
        let has_n = m.normals.len() == m.positions.len() && !m.normals.is_empty();
        if has_n {
            for n in &m.normals {
                let n = if normalize_normals {
                    n.try_normalized().unwrap_or(*n)
                } else {
                    *n
                };
                let _ = writeln!(s, "vn {} {} {}", f(n.x), f(n.y), f(n.z));
            }
        }
        let material = match it.color {
            Some(c) => Some(material_name(c)),
            None if current_material.is_some() => Some(NO_MATERIAL.to_string()),
            None => None,
        };
        if let Some(mat) = material
            && current_material.as_deref() != Some(mat.as_str())
        {
            let _ = writeln!(s, "usemtl {mat}");
            current_material = Some(mat);
        }
        let segmented = face_segments && m.face_segments.len() == m.triangles.len();
        let mut current = None;
        // Polygons are written as they are; plain meshes triangle by triangle.
        let faces: Vec<(usize, Vec<u32>)> = match m.polygons() {
            Some(polys) => {
                let mut first = 0;
                polys
                    .into_iter()
                    .map(|p| {
                        let at = first;
                        first += p.len() - 2;
                        (at, p)
                    })
                    .collect()
            }
            None => m
                .triangles
                .iter()
                .enumerate()
                .map(|(k, t)| (k, t.to_vec()))
                .collect(),
        };
        for (k, t) in &faces {
            let k = *k;
            if segmented && current != Some(m.face_segments[k]) {
                current = Some(m.face_segments[k]);
                let _ = writeln!(s, "g {segment_number}");
                segment_number += 1;
                ngroups += 1;
            }
            let refs: Vec<String> = t
                .iter()
                .map(|&i| {
                    let v = i as usize + 1 + nv;
                    let vt = i as usize + 1 + nvt;
                    let vn = i as usize + 1 + nvn;
                    match (has_uv, has_n) {
                        (false, false) => format!("{v}"),
                        (true, false) => format!("{v}/{vt}"),
                        (false, true) => format!("{v}//{vn}"),
                        (true, true) => format!("{v}/{vt}/{vn}"),
                    }
                })
                .collect();
            let _ = writeln!(s, "f {}", refs.join(" "));
        }
        s.push('\n');
        nv += m.positions.len();
        if has_uv {
            nvt += m.uvs.len();
        }
        if has_n {
            nvn += m.normals.len();
        }
        nf += faces.len();
    }
    let _ = writeln!(s, "# {nv} vertices");
    let _ = writeln!(s, "# {nvt} texture coordinates");
    let _ = writeln!(s, "# {nvn} normals");
    let _ = writeln!(s, "# {nf} facets");
    if face_segments {
        let _ = writeln!(s, "# {} objects", items.len());
    }
    let _ = writeln!(s, "# {ngroups} groups");
    let mtl = (!colors.is_empty()).then(|| {
        let mut t = format!("# Wavefront MTL file written by {}\n\n", super::TOOLKIT);
        for c in &colors {
            let [r, g, b, a] = c.to_unit();
            let _ = writeln!(
                t,
                "newmtl {}\nKd {} {} {}\nNs {}\nd {}\n",
                material_name(*c),
                f(r),
                f(g),
                f(b),
                f(0.0),
                f(a)
            );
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
        let mtl_path = mtl_path(&path);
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

/// The material file of an OBJ file: its path up to the last '.', plus ".mtl".
#[must_use]
pub fn mtl_path(obj: &std::path::Path) -> PathBuf {
    let t = obj.to_string_lossy();
    let base = match (t.rfind('.'), t.rfind(['/', '\\'])) {
        (Some(d), Some(sep)) if d > sep => &t[..d],
        (Some(d), None) => &t[..d],
        _ => &t[..],
    };
    PathBuf::from(format!("{base}.mtl"))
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
        ConsumptionReturn::Release
    }

    fn end_process(&mut self, u: &Universe, _e: &mut EventManager) -> Result<()> {
        let items = std::mem::take(&mut self.collector.items);
        if items.is_empty() {
            return Err(
                TranslatorError::failed("nothing to export").with_message_id("ExportMeshEmpty")
            );
        }
        if self.options.file_save_mode == 1 {
            for it in &items {
                let occurrence = it.instance_names.last().map_or("", String::as_str);
                let p = per_body_file(&self.path, &u.file.name, occurrence, &it.name, "obj");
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

/// One OBJ file read for the producer: the vertex positions, every face in file order
/// (vertex indices from 0), and the groups and objects with the faces each holds.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ObjFile {
    /// Vertex positions as written.
    pub positions: Vec<cw_math::Point3>,
    /// Faces as vertex index lists.
    pub faces: Vec<Vec<u32>>,
    /// Groups (`g`): name and face indices.
    pub groups: Vec<(String, Vec<usize>)>,
    /// Objects (`o`): name, its own face indices, and the groups started while it was
    /// current.
    pub objects: Vec<(String, Vec<usize>, Vec<usize>)>,
}

/// Reads the OBJ text under a hierarchy mode (`RespectHierarchy`): 0 ignores `g` and
/// `o`, 1 reads groups only, 2 reads groups and objects; other values read neither.
///
/// A `g` names its group with the rest of the line, words joined by single spaces; a
/// name already used makes that group current again. In mode 2 a group started while an
/// object is current belongs to the object. An `o` without a name is called `Object: `
/// and the number of objects before it. A face belongs to the global list, to the
/// current group and to the current object. Indices count from 1; negative ones count
/// back from the last vertex.
///
/// # Errors
/// Text that is not UTF-8, or a face index out of range.
pub fn read_obj(bytes: &[u8], mode: i32) -> Result<ObjFile> {
    let text = std::str::from_utf8(bytes)
        .map_err(|e| TranslatorError::parse(format!("OBJ: not UTF-8: {e}")))?;
    let groups_on = mode == 1 || mode == 2;
    let objects_on = mode == 2;
    let mut f = ObjFile::default();
    let mut group: Option<usize> = None;
    let mut object: Option<usize> = None;
    for line in text.lines() {
        let mut words = line.split_ascii_whitespace();
        let Some(key) = words.next() else { continue };
        match key {
            "v" => {
                let v: Vec<f64> = words.take(3).filter_map(|t| t.parse().ok()).collect();
                if v.len() == 3 {
                    f.positions.push(cw_math::Point3::new(v[0], v[1], v[2]));
                }
            }
            "f" => {
                let count = f.positions.len() as i64;
                let mut face = Vec::new();
                for w in words {
                    let first = w.split('/').next().unwrap_or("");
                    let Ok(i) = first.parse::<i64>() else {
                        continue;
                    };
                    let k = if i < 0 { count + i } else { i - 1 };
                    if k < 0 || k >= count {
                        return Err(TranslatorError::parse(format!(
                            "OBJ: face vertex {i} out of range"
                        )));
                    }
                    face.push(u32::try_from(k).unwrap_or(u32::MAX));
                }
                if face.len() >= 3 {
                    let id = f.faces.len();
                    f.faces.push(face);
                    if let Some(g) = group {
                        f.groups[g].1.push(id);
                    }
                    if let Some(o) = object {
                        f.objects[o].1.push(id);
                    }
                }
            }
            "g" if groups_on => {
                let name = words.collect::<Vec<_>>().join(" ");
                if let Some(k) = f.groups.iter().position(|g| g.0 == name) {
                    group = Some(k);
                    continue;
                }
                f.groups.push((name, Vec::new()));
                let k = f.groups.len() - 1;
                group = Some(k);
                if objects_on && let Some(o) = object {
                    f.objects[o].2.push(k);
                }
            }
            "o" if objects_on => {
                let name = words.collect::<Vec<_>>().join(" ");
                let name = if name.is_empty() {
                    format!("Object: {}", f.objects.len())
                } else {
                    name
                };
                f.objects.push((name, Vec::new(), Vec::new()));
                object = Some(f.objects.len() - 1);
            }
            _ => {}
        }
    }
    Ok(f)
}

impl ObjFile {
    /// The meshes the producer makes under a hierarchy mode, as (name, faces): mode 1 one
    /// per group that has faces, mode 2 one per object that has faces (its groups' faces,
    /// or its own when it started no group; with no object, every group's faces as one
    /// mesh named `file`), and otherwise (or with neither groups nor objects) every face
    /// as one mesh named `file`.
    #[must_use]
    pub fn meshes(&self, mode: i32, file: &str) -> Vec<(String, Vec<usize>)> {
        let whole = || vec![(file.to_string(), (0..self.faces.len()).collect())];
        if mode == 0 || (self.groups.is_empty() && self.objects.is_empty()) {
            return whole();
        }
        match mode {
            1 => self
                .groups
                .iter()
                .filter(|g| !g.1.is_empty())
                .map(|g| (g.0.clone(), g.1.clone()))
                .collect(),
            2 if self.objects.is_empty() => {
                let all: Vec<usize> = self.groups.iter().flat_map(|g| g.1.clone()).collect();
                if all.is_empty() {
                    Vec::new()
                } else {
                    vec![(file.to_string(), all)]
                }
            }
            2 => self
                .objects
                .iter()
                .filter_map(|(name, own, groups)| {
                    let faces: Vec<usize> = if groups.is_empty() {
                        own.clone()
                    } else {
                        groups
                            .iter()
                            .flat_map(|&g| self.groups[g].1.clone())
                            .collect()
                    };
                    (!faces.is_empty()).then(|| (name.clone(), faces))
                })
                .collect(),
            _ => Vec::new(),
        }
    }

    /// The mesh of a face list, with only the vertices it uses (in first-use order),
    /// coordinates multiplied by `scale`.
    #[must_use]
    pub fn mesh(&self, faces: &[usize], scale: f64) -> AtfMesh {
        let mut remap: std::collections::HashMap<u32, u32> = std::collections::HashMap::new();
        let mut positions = Vec::new();
        let mut polygons = Vec::with_capacity(faces.len());
        for &k in faces {
            let poly: Vec<u32> = self.faces[k]
                .iter()
                .map(|&i| {
                    *remap.entry(i).or_insert_with(|| {
                        let p = self.positions[i as usize];
                        positions.push(cw_math::Point3::new(p.x * scale, p.y * scale, p.z * scale));
                        u32::try_from(positions.len() - 1).unwrap_or(u32::MAX)
                    })
                })
                .collect();
            polygons.push(poly);
        }
        let mut mesh = AtfMesh {
            positions,
            ..AtfMesh::default()
        };
        mesh.set_polygons(&polygons);
        mesh
    }
}

impl Producer for ObjProducer {
    fn load_universe(&mut self, _e: &mut EventManager) -> Result<Universe> {
        let scale = if self.unit.is_length() {
            self.unit.factor_to(AtfUnit::Centimeter)
        } else {
            1.0
        };
        let mode = self.options.respect_hierarchy;
        let file = read_obj(&self.bytes, mode)?;
        let mut u = Universe::new(self.name.clone(), Some(self.unit), false);
        for (name, faces) in file.meshes(mode, &self.name) {
            let mut mesh = file.mesh(&faces, scale);
            if self.options.polygon_mode != 2 {
                mesh.polygon_sizes.clear();
            }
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
            world: cw_math::Matrix4::IDENTITY,
            style: None,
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
            false,
            false,
            "m.mtl",
        );
        assert!(obj.starts_with("# Wavefront OBJ file written by caddywompus"));
        assert!(obj.contains("\n\nmtllib m.mtl\n\n"));
        assert!(obj.contains("g Body1\n\n") && obj.contains("g Body1:2\n\n"));
        assert!(obj.contains("v 10.000000 0.000000 0.000000\n"));
        assert!(obj.contains("f 1 2 3\n") && obj.contains("f 4 5 6\n"));
        assert!(obj.contains("usemtl 255,0,0\n"));
        assert!(obj.contains("usemtl MATERIAL_NOT_DEFINED\n"));
        assert!(obj.ends_with(
            "# 6 vertices\n# 0 texture coordinates\n# 0 normals\n# 2 facets\n# 2 groups\n"
        ));
        let mtl = mtl.unwrap();
        assert!(
            mtl.contains(
                "newmtl 255,0,0\nKd 1.000000 0.000000 0.000000\nNs 0.000000\nd 1.000000\n"
            )
        );
        // Face segments: objects per mesh, groups numbered across the file; normals.
        let mut n = tri_item(None);
        n.mesh.normals = vec![cw_math::Vector3::new(0.0, 0.0, 2.0); 3];
        let (seg, none) = write(&[n.clone(), n], 1.0, true, true, "m.mtl");
        assert!(none.is_none() && !seg.contains("mtllib"));
        assert!(seg.contains("o Body1\n") && seg.contains("o Body1:2\n"));
        assert!(seg.contains("g 0\n") && seg.contains("g 1\n"));
        assert!(seg.contains("vn 0.000000 0.000000 1.000000\n"));
        assert!(seg.contains("f 4//4 5//5 6//6\n"));
        assert!(seg.contains("# 2 objects\n"));
        let mut e = tri_item(None);
        e.name.clear();
        assert_eq!(
            group_names(&[tri_item(None), e, tri_item(None)]),
            vec!["Body1", "2", "Body1:2"]
        );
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

    /// The hierarchy modes: 0 one mesh for the file, 1 one per group, 2 one per object
    /// (made of its groups, or its own faces when it started none).
    #[test]
    fn hierarchy_modes_split_by_group_or_object() {
        let obj = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 1 0\n\
                   f 1 2 3\n\
                   o A\ng red\nf 1 2 3\ng blue  dot\nf 2 4 3\n\
                   o\nf 1 2 4\n\
                   g red\nf -4 -3 -2\n";
        let names = |mode: i32| -> Vec<(String, usize)> {
            let f = read_obj(obj.as_bytes(), mode).unwrap();
            f.meshes(mode, "file")
                .into_iter()
                .map(|(n, faces)| (n, faces.len()))
                .collect()
        };
        assert_eq!(names(0), [("file".to_string(), 5)]);
        // Groups: the face before any group is in none, an ignored `o` leaves the group
        // current, and "red" is current again later.
        assert_eq!(
            names(1),
            [("red".to_string(), 2), ("blue dot".to_string(), 2)]
        );
        // Objects: A holds its two groups (with the faces added to them later); the
        // unnamed object started no group and holds its own two faces.
        assert_eq!(
            names(2),
            [("A".to_string(), 4), ("Object: 1".to_string(), 2)]
        );
        // Another mode reads neither and makes nothing beyond the whole file.
        assert_eq!(names(5), [("file".to_string(), 5)]);
    }

    #[test]
    fn quads_and_polygons_are_read_and_written() {
        // A triangle, a quad and a pentagon.
        let obj = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 2 0 0\nv 3 1 0\nv 2 2 0\n\
                   f 1 2 3\nf 1 2 3 4\nf 2 5 6 7 3\n"
            .to_string();
        let read = |mode: i32| {
            let mut p = ObjProducer::new(
                obj.clone().into_bytes(),
                "x",
                ObjProducerOptions {
                    polygon_mode: mode,
                    ..ObjProducerOptions::default()
                },
                AtfUnit::Centimeter,
            );
            let u = p.load_universe(&mut EventManager::default()).unwrap();
            let occ = u.occurrences();
            let AtfData::PolygonMesh(m) = &u.node(occ[0].node).data else {
                panic!()
            };
            m.clone()
        };
        // Split into triangles: 1 + 2 + 3, nothing dropped.
        let tri = read(0);
        assert_eq!(tri.triangles.len(), 6);
        assert!(tri.polygon_sizes.is_empty());
        // Kept: the same fans with their sizes.
        let kept = read(2);
        assert_eq!(kept.triangles, tri.triangles);
        assert_eq!(kept.polygon_sizes, [3, 4, 5]);
        assert_eq!(
            kept.polygons().unwrap(),
            [vec![0, 1, 2], vec![0, 1, 2, 3], vec![1, 4, 5, 6, 2]]
        );
        // The writer gives the polygons back as they were.
        let item = MeshItem {
            name: "P".into(),
            instance_names: Vec::new(),
            node: 0,
            world: cw_math::Matrix4::IDENTITY,
            style: None,
            mesh: kept,
            color: None,
        };
        let (text, _) = write(std::slice::from_ref(&item), 1.0, false, false, "x.mtl");
        let faces: Vec<&str> = text.lines().filter(|l| l.starts_with("f ")).collect();
        assert_eq!(faces, ["f 1 2 3", "f 1 2 3 4", "f 2 5 6 7 3"]);
        assert!(text.contains("# 3 facets"));
        let (text, _) = write(
            &[MeshItem { mesh: tri, ..item }],
            1.0,
            false,
            false,
            "x.mtl",
        );
        assert_eq!(text.lines().filter(|l| l.starts_with("f ")).count(), 6);
    }
}
