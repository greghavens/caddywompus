//! 3MF export of placed setup geometry and optional generated layer stacks.
use super::{slice::SliceStack, support::Mesh};
use crate::{
    document::{CamDocument, ObjectId, ObjectKind},
    enums::{CAM3MFSupportInclusionType as Inclusion, OperationTypes},
    error::{CamError, CamResult},
    model::DesignModel,
};
use cw_translators::formats::tmf::{CORE_NS, package};
use std::{collections::BTreeMap, fmt::Write, path::Path};
use xml::escape::escape_str_attribute as escape;

/// Standard model metadata. Empty fields are omitted.
#[derive(Clone, Debug, Default)]
pub struct Metadata {
    pub title: String,
    pub designer: String,
    pub description: String,
    pub copyright: String,
    pub license_terms: String,
    pub creation_date: String,
    pub modification_date: String,
}
/// Naming and component hierarchy derived from the plus-separated entity path.
#[derive(Clone, Debug)]
pub struct Structure {
    pub encapsulate_body: bool,
    pub start_at_root: bool,
    pub mesh_parents: i32,
    pub component_parents: i32,
    pub separator: String,
}
impl Default for Structure {
    fn default() -> Self {
        Self {
            encapsulate_body: false,
            start_at_root: false,
            mesh_parents: 1,
            component_parents: 0,
            separator: "+".into(),
        }
    }
}
impl Structure {
    fn name(&self, path: &[&str], parents: i32) -> String {
        let start = if parents < 0 {
            0
        } else {
            path.len().saturating_sub(parents as usize + 1)
        };
        path[start..].join(&self.separator)
    }
}
/// Optional metadata is enabled by default. Slices must come from an existing build.
#[derive(Clone, Debug)]
pub struct ExportOptions {
    pub supports: Inclusion,
    pub slices: bool,
    pub metadata: Option<Metadata>,
    pub structure: Structure,
}
impl Default for ExportOptions {
    fn default() -> Self {
        Self {
            supports: Inclusion::NotIncluded,
            slices: false,
            metadata: Some(Metadata::default()),
            structure: Structure::default(),
        }
    }
}
fn write_stack(out: &mut String, id: usize, stack: &SliceStack) {
    let bottom = stack.first - 1;
    write!(
        out,
        r#"<s:slicestack id="{id}" zbottom="{}">"#,
        bottom as f64 * stack.height as f64
    )
    .unwrap();
    for (i, l) in stack.layers.iter().enumerate() {
        write!(
            out,
            r#"<s:slice ztop="{}">"#,
            (stack.first as f64 + i as f64) * stack.height as f64
        )
        .unwrap();
        let chains = || l.contours.iter().filter(|c| c.points.len() >= 2);
        if chains().next().is_some() {
            out.push_str("<s:vertices>");
            for c in chains() {
                for [x, y] in &c.points {
                    write!(out, r#"<s:vertex x="{x}" y="{y}"/>"#).unwrap()
                }
            }
            out.push_str("</s:vertices>");
            let mut first = 0;
            for c in chains() {
                write!(out, r#"<s:polygon startv="{first}">"#).unwrap();
                let end = first + c.points.len();
                for v in (first + 1..end).chain(c.closed.then_some(first)) {
                    write!(out, r#"<s:segment v2="{v}"/>"#).unwrap()
                }
                out.push_str("</s:polygon>");
                first = end;
            }
        }
        out.push_str("</s:slice>");
    }
    out.push_str("</s:slicestack>");
}
#[derive(Default)]
struct Resources {
    xml: String,
    last: usize,
}
impl Resources {
    fn mesh(
        &mut self,
        mesh: &Mesh,
        name: &str,
        support: bool,
        slices: Option<&SliceStack>,
    ) -> CamResult<usize> {
        let mut link = String::new();
        if let Some(stack) = slices {
            self.last += 1;
            write_stack(&mut self.xml, self.last, stack);
            link = format!(r#" s:slicestackid="{}""#, self.last);
        }
        self.last += 1;
        let out = &mut self.xml;
        let kind = if support { "support" } else { "model" };
        write!(
            out,
            r#"<object id="{}" type="{kind}" name="{}"{link}><mesh><vertices>"#,
            self.last,
            escape(name)
        )
        .unwrap();
        for p in &mesh.nodes {
            let [x, y, z] = [p.x, p.y, p.z].map(|v| v * 10.);
            if ![x, y, z].iter().all(|v| v.is_finite()) {
                return Err(CamError::bad_call("invalid vertex"));
            }
            write!(out, r#"<vertex x="{x}" y="{y}" z="{z}"/>"#).unwrap()
        }
        out.push_str("</vertices><triangles>");
        if mesh.faces.is_empty() {
            return Err(CamError::bad_call("empty mesh"));
        }
        for &[a, b, c] in &mesh.faces {
            if a.max(b).max(c) >= mesh.nodes.len() || a == b || a == c || b == c {
                return Err(CamError::bad_call("invalid triangle"));
            }
            write!(out, r#"<triangle v1="{a}" v2="{b}" v3="{c}"/>"#).unwrap()
        }
        out.push_str("</triangles></mesh></object>");
        Ok(self.last)
    }
    fn group(&mut self, name: &str, children: &[usize]) -> usize {
        self.last += 1;
        write!(
            self.xml,
            r#"<object id="{}" name="{}"><components>"#,
            self.last,
            escape(name)
        )
        .unwrap();
        for id in children {
            write!(self.xml, r#"<component objectid="{id}"/>"#).unwrap()
        }
        self.xml.push_str("</components></object>");
        self.last
    }
}

impl ExportOptions {
    /// Serialize one additive setup, retaining each mesh in its world placement.
    pub fn model_xml(
        &self,
        doc: &CamDocument,
        setup: ObjectId,
        model: &dyn DesignModel,
    ) -> CamResult<String> {
        let obj = doc.object(setup)?;
        let st = &self.structure;
        if obj.kind != ObjectKind::Setup(OperationTypes::AdditiveOperation)
            || obj.models.is_empty()
            || st.mesh_parents < -1
            || st.component_parents < -1
        {
            return Err(CamError::bad_call("invalid additive export"));
        }
        let build = if self.slices {
            Some(
                doc.all_operations(Some(setup))
                    .into_iter()
                    .rev()
                    .find_map(|op| doc.current_build(op, model).map(|b| (op, b)))
                    .ok_or_else(|| CamError::bad_call("generate slices before export"))?,
            )
        } else {
            None
        };
        let supports = if self.supports == Inclusion::NotIncluded {
            Vec::new()
        } else {
            doc.active_supports(Some(setup), build.map(|(id, _)| id), model)?
        };
        let mut out = format!(
            r#"<?xml version="1.0" encoding="UTF-8"?><model xmlns="{CORE_NS}" unit="millimeter" xml:lang="en-US""#
        );
        if self.slices {
            out.push_str(r#" xmlns:s="http://schemas.microsoft.com/3dmanufacturing/slice/2015/07""#)
        }
        out.push('>');
        if let Some(m) = &self.metadata {
            for (key, value) in [
                ("Title", &m.title),
                ("Designer", &m.designer),
                ("Description", &m.description),
                ("Copyright", &m.copyright),
                ("LicenseTerms", &m.license_terms),
                ("CreationDate", &m.creation_date),
                ("ModificationDate", &m.modification_date),
            ] {
                if !value.is_empty() {
                    write!(
                        out,
                        r#"<metadata name="{key}">{}</metadata>"#,
                        escape(value)
                    )
                    .unwrap()
                }
            }
        }
        let mut res = Resources::default();
        let mut groups = BTreeMap::<Vec<&str>, Vec<usize>>::new();
        let paths: Vec<Vec<_>> = obj
            .models
            .iter()
            .map(|p| p.path.split('+').collect())
            .collect();
        let mut common = 0;
        if !st.start_at_root {
            while paths
                .iter()
                .all(|p| p.len() > common + 1 && p[common] == paths[0][common])
            {
                common += 1
            }
        }
        for (i, (part, path)) in obj.models.iter().zip(&paths).enumerate() {
            let (mesh, _) = model
                .print_mesh(part)
                .ok_or_else(|| CamError::bad_call("missing print mesh"))?;
            let stack = |idx| -> CamResult<Option<&SliceStack>> {
                build
                    .map(|(_, b)| {
                        b.0.get(idx)
                            .filter(|(p, _)| p == part)
                            .map(|(_, s)| s)
                            .ok_or_else(|| CamError::bad_call("mismatched build"))
                    })
                    .transpose()
            };
            let name = st.name(path, st.mesh_parents);
            let mut ids = vec![res.mesh(&mesh, &name, false, stack(i)?)?];
            for (j, (parent, support)) in supports.iter().enumerate() {
                if parent == part {
                    ids.push(res.mesh(
                        support,
                        &format!("{name} Support"),
                        self.supports == Inclusion::IncludeAsSupportType,
                        stack(obj.models.len() + j)?,
                    )?)
                }
            }
            if st.encapsulate_body {
                ids = vec![res.group(path.last().unwrap(), &ids)]
            }
            let key = path[..path.len() - 1].to_vec();
            for n in common..key.len() {
                groups.entry(key[..n].to_vec()).or_default();
            }
            groups.entry(key).or_default().extend(ids);
        }
        let mut items = Vec::new();
        while let Some((mut path, ids)) = groups.pop_last() {
            if path.len() == common {
                items.extend(ids);
                continue;
            }
            let id = res.group(&st.name(&path, st.component_parents), &ids);
            path.pop();
            groups.get_mut(&path).unwrap().push(id);
        }
        if st.start_at_root {
            items = vec![res.group(&obj.name, &items)]
        }
        out.push_str("<resources>");
        out.push_str(&res.xml);
        out.push_str("</resources><build>");
        for id in items {
            write!(out, r#"<item objectid="{id}"/>"#).unwrap()
        }
        out.push_str("</build></model>");
        Ok(out)
    }
    /// Package the model with an optional PNG thumbnail before opening the target.
    pub fn export(
        &self,
        doc: &CamDocument,
        setup: ObjectId,
        model: &dyn DesignModel,
        path: &Path,
        thumbnail: Option<&[u8]>,
    ) -> CamResult<()> {
        let xml = self.model_xml(doc, setup, model)?;
        let bytes = package(&xml, thumbnail).map_err(|e| CamError::bad_call(e.to_string()))?;
        std::fs::write(path, bytes).map_err(|e| CamError::bad_call(e.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        additive::slice::BuildSettings,
        machine::{MachineDefinition, mch::tests::SAMPLE},
        model::InMemoryModel,
    };
    use cw_math::Point3;
    #[test]
    fn package_layers_and_supports() {
        let mut model = InMemoryModel::new();
        let part = model.add_box_body(
            "A:1+B:1+C:2+Part",
            Point3::new(0., 0., 1.),
            Point3::new(1., 1., 2.),
        );
        let mut doc = CamDocument::new();
        let mut input = doc.create_setup_input(OperationTypes::AdditiveOperation);
        input.machine = Some(
            MachineDefinition::from_json_text(&SAMPLE.replace("milling", "additive")).unwrap(),
        );
        input.models = vec![part];
        let s = doc.add_setup(input).unwrap();
        doc.add_operation(
            s,
            doc.create_operation_input("volume_support").unwrap(),
            &model,
        )
        .unwrap();
        let b = doc
            .add_operation(
                s,
                doc.create_operation_input("additive_buildstyle").unwrap(),
                &model,
            )
            .unwrap();
        doc.set_build_settings(
            b,
            BuildSettings {
                height: 1.,
                hatch: None,
            },
        )
        .unwrap();
        let mut opt = ExportOptions::default();
        let basic = opt.model_xml(&doc, s, &model).unwrap();
        assert!(basic.contains("name=\"C:2+Part\""));
        assert_eq!(basic.matches("<mesh>").count(), 1);
        assert!(!basic.contains("xmlns:s="));
        opt.metadata.as_mut().unwrap().title = "A & B".into();
        opt.structure.start_at_root = true;
        opt.structure.encapsulate_body = true;
        opt.structure.mesh_parents = -1;
        opt.structure.component_parents = 1;
        opt.supports = Inclusion::IncludeAsSupportType;
        opt.slices = true;
        assert!(opt.model_xml(&doc, s, &model).is_err());
        doc.generate_toolpath(&[s], &model).unwrap();
        let path = std::env::temp_dir().join(format!("{}.3mf", uuid::Uuid::new_v4()));
        let thumb = b"\x89PNG\r\n\x1a\n";
        opt.export(&doc, s, &model, &path, Some(thumb)).unwrap();
        let bytes = std::fs::read(&path).unwrap();
        std::fs::remove_file(path).unwrap();
        let archive = cw_zip::ZipArchive::new(&bytes).unwrap();
        let entry = |name| archive.read(archive.by_name(name).unwrap()).unwrap();
        assert_eq!(entry("Metadata/thumbnail.png").as_ref(), thumb);
        let xml = String::from_utf8(entry("3D/3dmodel.model").into_owned()).unwrap();
        for event in xml::reader::EventReader::from_str(&xml) {
            event.unwrap();
        }
        assert!(xml.contains("A &amp; B"));
        assert!(xml.contains("name=\"A:1+B:1+C:2+Part\""));
        assert!(xml.contains("name=\"B:1+C:2\""));
        assert!(xml.contains("z=\"20\""));
        assert!(xml.contains("type=\"support\""));
        assert!(xml.contains("s:slicestackid=\"3\""));
        assert!(xml.contains("zbottom=\"10\"><s:slice ztop=\"11\""));
        assert_eq!(xml.matches("<s:slice ").count(), 20);
        assert_eq!(xml.matches("<s:segment v2=\"0\"").count(), 20);
        assert_eq!(xml.matches("<item ").count(), 1);
        model.add_box_body("other", Point3::new(0., 0., 0.), Point3::new(1., 1., 1.));
        assert!(opt.model_xml(&doc, s, &model).is_err());
    }
}
