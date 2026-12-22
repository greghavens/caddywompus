//! 3MF output and input (translators-and-derivatives.md §6.3, ui-commands-file-io.md §10.5).

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use cw_zip::{Method, WriterOptions, ZipWriter};

use super::mesh::{MeshCollector, MeshItem, cm_to, unique_names};
use crate::atf::model::{AtfData, AtfMesh, AtfNode, FileProperties, Rgba, Universe};
use crate::atf::processor::{
    ConsumeContext, Consumer, ConsumptionReturn, EventManager, Producer, Severity,
};
use crate::atf::settings::TessellationSettings;
use crate::error::{Result, TranslatorError};
use crate::options::{C3mfConsumerOptions, C3mfProducerOptions};
use crate::units::AtfUnit;

/// The core 3MF namespace.
pub const CORE_NS: &str = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02";
/// The model part.
pub const MODEL_PART: &str = "3D/3dmodel.model";
/// The thumbnail part.
pub const THUMBNAIL_PART: &str = "Metadata/thumbnail.png";

/// The lib3mf error name of a code (the names the ATF log uses).
#[must_use]
pub fn lib3mf_error_name(code: i32) -> &'static str {
    match code {
        0 => "SUCCESS",
        1 => "NOTIMPLEMENTED",
        2 => "INVALIDPARAM",
        3 => "INVALIDCAST",
        4 => "BUFFERTOOSMALL",
        5 => "GENERICEXCEPTION",
        6 => "COULDNOTLOADLIBRARY",
        7 => "COULDNOTFINDLIBRARYEXPORT",
        8 => "INCOMPATIBLEBINARYVERSION",
        10 => "CALCULATIONABORTED",
        11 => "SHOULDNOTBECALLED",
        100 => "READERCLASSUNKNOWN",
        101 => "WRITERCLASSUNKNOWN",
        102 => "ITERATORINVALIDINDEX",
        103 => "INVALIDMODELRESOURCE",
        104 => "RESOURCENOTFOUND",
        105 => "INVALIDMODEL",
        106 => "INVALIDOBJECT",
        107 => "INVALIDMESHOBJECT",
        108 => "INVALIDCOMPONENTSOBJECT",
        109 => "INVALIDCOMPONENT",
        110 => "INVALIDBUILDITEM",
        111 => "INVALIDBASEMATERIALGROUP",
        112 => "INVALIDSLICESTACKRESOURCE",
        113 => "INVALIDTEXTURERESOURCE",
        114 => "INVALIDCOLORGROUP",
        115 => "INVALIDTEXTURE2DGROUP",
        116 => "INVALIDCOMPOSITEMATERIALS",
        117 => "INVALIDMULTIPROPERTYGROUP",
        120 => "INVALIDRESOURCEINDEX",
        121 => "ATTACHMENTNOTFOUND",
        130 => "FORBIDDENCYCLICREFERENCE",
        131 => "INVALIDATTACHMENTSTREAM",
        132 => "INVALIDPROPERTYCOUNT",
        140 => "UNKOWNPROGRESSIDENTIFIER",
        141 => "ELEMENTCOUNTEXCEEDSLIMIT",
        142 => "INVALIDRESOURCE",
        2000 => "BEAMLATTICE_INVALID_OBJECTTYPE",
        3000 => "INVALIDKEYSTORE",
        3001 => "INVALIDKEYSTORECONSUMER",
        3002 => "KEYSTORECONSUMERNOTFOUND",
        3003 => "KEYSTORERESOURCEDATANOTFOUND",
        3004 => "SECURECONTEXTNOTREGISTERED",
        3005 => "INVALIDKEYSIZE",
        _ => "UNKNOWN",
    }
}

/// The status `SetOverrideLib3mfPath` returns for a caught binder error code: 6 → 2,
/// 7 → 3, 8 → 4, any other → 1 (0 is success).
#[must_use]
pub const fn override_path_status(code: i32) -> i32 {
    match code {
        0 => 0,
        6 => 2,
        7 => 3,
        8 => 4,
        _ => 1,
    }
}

/// The tessellation settings of a `ResolutionType`: the presets 0 (low), 1 (medium)
/// and 2 (high) replace surface tolerance, normal tolerance, maximum edge length (all
/// absolute, cm) and grid aspect ratio; 3 (custom, the default) keeps `supplied` as it
/// is; any other value sets the four fields to 0.00001, 0.01, 0.00001 and 0.01.
#[must_use]
pub fn resolution_settings(
    resolution_type: i32,
    supplied: TessellationSettings,
) -> TessellationSettings {
    let (surface, normal, edge, grid) = match resolution_type {
        0 => (0.0004, 30.0, 1.0, 21.5),
        1 => (0.00016, 15.0, 1.0, 21.5),
        2 => (0.00005, 10.0, 1.0, 21.5),
        3 => return supplied,
        _ => (0.00001, 0.01, 0.00001, 0.01),
    };
    TessellationSettings {
        surface_tolerance: surface,
        surface_tolerance_relative: false,
        normal_tolerance: normal,
        max_edge_length: edge,
        max_edge_length_relative: false,
        grid_aspect_ratio: grid,
        ..supplied
    }
}

/// The library binder's version check: major 2, minor at least 3; otherwise code 8.
#[must_use]
pub const fn check_library_version(major: u32, minor: u32) -> i32 {
    if major == 2 && minor >= 3 { 0 } else { 8 }
}

/// The 3MF `unit` attribute of a length unit (`None` for units 3MF cannot express).
#[must_use]
pub fn unit_name(unit: AtfUnit) -> Option<&'static str> {
    Some(match unit {
        AtfUnit::Micrometer => "micron",
        AtfUnit::Millimeter => "millimeter",
        AtfUnit::Centimeter => "centimeter",
        AtfUnit::Inch => "inch",
        AtfUnit::Foot => "foot",
        AtfUnit::Meter => "meter",
        _ => return None,
    })
}

fn xml_escape(s: &str) -> String {
    let mut o = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '&' => o.push_str("&amp;"),
            '<' => o.push_str("&lt;"),
            '>' => o.push_str("&gt;"),
            '"' => o.push_str("&quot;"),
            '\'' => o.push_str("&apos;"),
            _ => o.push(c),
        }
    }
    o
}

fn hex_color(c: Rgba) -> String {
    format!("#{:02X}{:02X}{:02X}{:02X}", c.r, c.g, c.b, c.a)
}

/// The metadata entries written from the file properties (`Designer` is read only).
#[must_use]
pub fn metadata(props: &FileProperties, application: &str) -> Vec<(&'static str, String)> {
    let mut m = Vec::new();
    for (k, v) in [
        ("Title", &props.title),
        ("Copyright", &props.copyright),
        ("Description", &props.description),
        ("LicenseTerms", &props.license_terms),
    ] {
        if !v.is_empty() {
            m.push((k, v.clone()));
        }
    }
    if !application.is_empty() {
        m.push(("Application", application.to_string()));
    }
    m
}

/// The model part XML for the items in `unit`. With `components`, each item becomes a
/// mesh object wrapped by a components object per instance path root; otherwise every
/// item is its own build item.
#[must_use]
pub fn model_xml(
    items: &[MeshItem],
    unit: AtfUnit,
    meta: &[(&str, String)],
    want_color: bool,
    components: bool,
) -> String {
    let scale = cm_to(unit);
    let names = unique_names(items);
    let mut colors: Vec<Rgba> = Vec::new();
    if want_color {
        for c in items.iter().filter_map(|i| i.color) {
            if !colors.contains(&c) {
                colors.push(c);
            }
        }
    }
    let mut s = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    let _ = writeln!(
        s,
        "<model unit=\"{}\" xml:lang=\"en-US\" xmlns=\"{CORE_NS}\">",
        unit_name(unit).unwrap_or("millimeter")
    );
    for (k, v) in meta {
        let _ = writeln!(s, " <metadata name=\"{k}\">{}</metadata>", xml_escape(v));
    }
    s.push_str(" <resources>\n");
    let material_id = 1;
    if !colors.is_empty() {
        let _ = writeln!(s, "  <basematerials id=\"{material_id}\">");
        for c in &colors {
            let _ = writeln!(
                s,
                "   <base name=\"{}\" displaycolor=\"{}\"/>",
                hex_color(*c),
                hex_color(*c)
            );
        }
        s.push_str("  </basematerials>\n");
    }
    let mut next_id = if colors.is_empty() { 1 } else { 2 };
    let mut object_ids = Vec::with_capacity(items.len());
    for (it, name) in items.iter().zip(&names) {
        let id = next_id;
        next_id += 1;
        object_ids.push(id);
        let mut attrs = format!("id=\"{id}\" type=\"model\" name=\"{}\"", xml_escape(name));
        if let Some(c) = it.color.filter(|_| want_color) {
            let idx = colors.iter().position(|x| *x == c).unwrap_or(0);
            let _ = write!(attrs, " pid=\"{material_id}\" pindex=\"{idx}\"");
        }
        let _ = writeln!(s, "  <object {attrs}>\n   <mesh>\n    <vertices>");
        for p in &it.mesh.positions {
            let _ = writeln!(
                s,
                "     <vertex x=\"{}\" y=\"{}\" z=\"{}\"/>",
                (p.x * scale) as f32,
                (p.y * scale) as f32,
                (p.z * scale) as f32
            );
        }
        s.push_str("    </vertices>\n    <triangles>\n");
        for t in &it.mesh.triangles {
            let _ = writeln!(
                s,
                "     <triangle v1=\"{}\" v2=\"{}\" v3=\"{}\"/>",
                t[0], t[1], t[2]
            );
        }
        s.push_str("    </triangles>\n   </mesh>\n  </object>\n");
    }
    let mut build_ids = Vec::new();
    if components {
        // One components object per top-level instance (or the whole file).
        let mut groups: Vec<(String, Vec<usize>)> = Vec::new();
        for (k, it) in items.iter().enumerate() {
            let key = it.instance_names.first().cloned().unwrap_or_default();
            match groups.iter_mut().find(|g| g.0 == key) {
                Some(g) => g.1.push(k),
                None => groups.push((key, vec![k])),
            }
        }
        for (key, members) in groups {
            let id = next_id;
            next_id += 1;
            let name = if key.is_empty() {
                "Components".to_string()
            } else {
                key
            };
            let _ = writeln!(
                s,
                "  <object id=\"{id}\" type=\"model\" name=\"{}\">\n   <components>",
                xml_escape(&name)
            );
            for k in members {
                let _ = writeln!(s, "    <component objectid=\"{}\"/>", object_ids[k]);
            }
            s.push_str("   </components>\n  </object>\n");
            build_ids.push(id);
        }
    } else {
        build_ids = object_ids;
    }
    s.push_str(" </resources>\n <build>\n");
    for id in build_ids {
        let _ = writeln!(s, "  <item objectid=\"{id}\"/>");
    }
    s.push_str(" </build>\n</model>\n");
    s
}

/// The `[Content_Types].xml` part.
#[must_use]
pub fn content_types(thumbnail: bool) -> String {
    let mut s = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">\n <Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>\n <Default Extension=\"model\" ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>\n",
    );
    if thumbnail {
        s.push_str(" <Default Extension=\"png\" ContentType=\"image/png\"/>\n");
    }
    s.push_str("</Types>\n");
    s
}

/// The `_rels/.rels` part.
#[must_use]
pub fn root_rels(thumbnail: bool) -> String {
    let mut s = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n <Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n",
    );
    if thumbnail {
        s.push_str(" <Relationship Target=\"/Metadata/thumbnail.png\" Id=\"rel1\" Type=\"http://schemas.openxmlformats.org/package/2006/relationships/metadata/thumbnail\"/>\n");
    }
    s.push_str("</Relationships>\n");
    s
}

/// The whole package.
///
/// # Errors
/// A ZIP writing failure.
pub fn package(model: &str, thumbnail: Option<&[u8]>) -> Result<Vec<u8>> {
    let mut z = ZipWriter::new(Vec::new(), WriterOptions::default());
    let zerr = |e: cw_zip::ZipError| TranslatorError::failed(format!("3MF package: {e}"));
    z.add_file_with_method(
        "[Content_Types].xml",
        content_types(thumbnail.is_some()).as_bytes(),
        Method::Deflated,
    )
    .map_err(zerr)?;
    z.add_file_with_method(
        "_rels/.rels",
        root_rels(thumbnail.is_some()).as_bytes(),
        Method::Deflated,
    )
    .map_err(zerr)?;
    z.add_file_with_method(MODEL_PART, model.as_bytes(), Method::Deflated)
        .map_err(zerr)?;
    if let Some(t) = thumbnail {
        z.add_file_with_method(THUMBNAIL_PART, t, Method::Stored)
            .map_err(zerr)?;
    }
    z.finish().map_err(zerr)
}

/// `ATF::C3MFConsumer`.
#[derive(Debug)]
pub struct C3mfConsumer {
    path: PathBuf,
    options: C3mfConsumerOptions,
    collector: MeshCollector,
    written: Vec<PathBuf>,
}

impl C3mfConsumer {
    /// A consumer writing to `path`.
    #[must_use]
    pub fn new(path: impl Into<PathBuf>, options: C3mfConsumerOptions) -> Self {
        let settings = resolution_settings(
            options.resolution_type,
            options
                .tessellation
                .unwrap_or_else(TessellationSettings::mesh_export_defaults),
        );
        Self {
            path: path.into(),
            options,
            collector: MeshCollector::new(settings),
            written: Vec::new(),
        }
    }

    /// The files written by the last run.
    #[must_use]
    pub fn written(&self) -> &[PathBuf] {
        &self.written
    }

    /// The output unit: the unit-scale target when set, else the file's unit, else mm.
    fn unit(&self, u: &Universe) -> AtfUnit {
        let file_unit = u.file.length_unit.unwrap_or(AtfUnit::Millimeter);
        self.options
            .unit_scale
            .and_then(|s| s.output_unit(Some(file_unit)))
            .filter(|x| unit_name(*x).is_some())
            .unwrap_or(if unit_name(file_unit).is_some() {
                file_unit
            } else {
                AtfUnit::Millimeter
            })
    }

    fn emit(
        &mut self,
        path: &Path,
        items: &[MeshItem],
        u: &Universe,
        events: &mut EventManager,
    ) -> Result<()> {
        let meta = metadata(&u.file.properties, &u.file.properties.originating_system);
        let model = model_xml(
            items,
            self.unit(u),
            &meta,
            self.options.want_color,
            self.options.want_3mf_component_structure,
        );
        let thumb = if self.options.path_to_thumbnail.is_empty() {
            None
        } else {
            match std::fs::read(&self.options.path_to_thumbnail) {
                Ok(b) => Some(b),
                Err(e) => {
                    // A thumbnail failure is logged and does not abort the export.
                    events.warning(format!("thumbnail not written: {e}"));
                    None
                }
            }
        };
        let bytes = package(&model, thumb.as_deref())?;
        std::fs::write(path, bytes).map_err(|e| TranslatorError::io(path, &e, true))?;
        self.written.push(path.to_path_buf());
        Ok(())
    }
}

impl Consumer for C3mfConsumer {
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

    fn end_process(&mut self, u: &Universe, events: &mut EventManager) -> Result<()> {
        let items = std::mem::take(&mut self.collector.items);
        if items.is_empty() && !self.options.want_export_if_no_mesh {
            events.object(Severity::Warning, None, "no mesh to export");
            return Ok(());
        }
        // One package per run; the one-file-per-body mode of the export command runs the
        // consumer once per body.
        let p = self.path.clone();
        self.emit(&p, &items, u, events)
    }
}

/// `ATF::C3MFProducer`: reads a 3MF package into polygon-mesh parts.
#[derive(Debug)]
pub struct C3mfProducer {
    bytes: Vec<u8>,
    name: String,
    options: C3mfProducerOptions,
}

impl C3mfProducer {
    /// A producer over the package bytes.
    #[must_use]
    pub fn new(bytes: Vec<u8>, name: impl Into<String>, options: C3mfProducerOptions) -> Self {
        Self {
            bytes,
            name: name.into(),
            options,
        }
    }
}

/// The unit of a 3MF model part (`millimeter` when absent or unknown).
#[must_use]
pub fn model_unit(bytes: &[u8]) -> AtfUnit {
    let Ok(archive) = cw_zip::ZipArchive::new(bytes) else {
        return AtfUnit::Millimeter;
    };
    let Some(e) = archive.by_name(MODEL_PART) else {
        return AtfUnit::Millimeter;
    };
    let Ok(data) = archive.read(e) else {
        return AtfUnit::Millimeter;
    };
    let text = String::from_utf8_lossy(&data);
    let unit = text
        .find("unit=\"")
        .and_then(|i| text[i + 6..].split('"').next().map(str::to_string))
        .unwrap_or_default();
    match unit.as_str() {
        "micron" => AtfUnit::Micrometer,
        "centimeter" => AtfUnit::Centimeter,
        "inch" => AtfUnit::Inch,
        "foot" => AtfUnit::Foot,
        "meter" => AtfUnit::Meter,
        _ => AtfUnit::Millimeter,
    }
}

impl Producer for C3mfProducer {
    fn load_universe(&mut self, _e: &mut EventManager) -> Result<Universe> {
        let unit = model_unit(&self.bytes);
        let bodies = cw_mesh::readers::tmf::read(&self.bytes)
            .map_err(|e| TranslatorError::parse(e.to_string()))?;
        let mut u = Universe::new(self.name.clone(), Some(unit), false);
        let mut merged = AtfMesh::default();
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
            // The reader already applies the model unit: positions are centimetres.
            if self.options.want_merge_model {
                merged.append(&mesh);
            } else {
                u.add_child(
                    u.root(),
                    AtfNode::new(b.name().to_string(), AtfData::PolygonMesh(mesh)),
                );
            }
        }
        if self.options.want_merge_model && !merged.is_empty() {
            u.add_child(
                u.root(),
                AtfNode::new(self.name.clone(), AtfData::PolygonMesh(merged)),
            );
        }
        Ok(u)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Point3;

    fn item(name: &str, color: Option<Rgba>, top: &str) -> MeshItem {
        MeshItem {
            name: name.into(),
            instance_names: if top.is_empty() {
                vec![]
            } else {
                vec![top.into()]
            },
            node: 0,
            mesh: AtfMesh {
                positions: vec![
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(1.0, 0.0, 0.0),
                    Point3::new(0.0, 1.0, 0.0),
                    Point3::new(0.0, 0.0, 1.0),
                ],
                triangles: vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]],
                ..AtfMesh::default()
            },
            color,
        }
    }

    #[test]
    fn tables_and_units() {
        assert_eq!(lib3mf_error_name(140), "UNKOWNPROGRESSIDENTIFIER");
        assert_eq!(lib3mf_error_name(9), "UNKNOWN");
        assert_eq!([6, 7, 8, 5].map(override_path_status), [2, 3, 4, 1]);
        assert_eq!(check_library_version(2, 3), 0);
        assert_eq!(check_library_version(2, 2), 8);
        assert_eq!(check_library_version(3, 0), 8);
        assert_eq!(unit_name(AtfUnit::Millimeter), Some("millimeter"));
        assert_eq!(unit_name(AtfUnit::Kilometer), None);
        let custom = TessellationSettings::mesh_export_defaults();
        assert_eq!(resolution_settings(3, custom), custom);
        let low = resolution_settings(0, custom);
        assert_eq!(
            (
                low.surface_tolerance,
                low.normal_tolerance,
                low.max_edge_length,
                low.grid_aspect_ratio
            ),
            (0.0004, 30.0, 1.0, 21.5)
        );
        assert!(!low.surface_tolerance_relative && !low.max_edge_length_relative);
        assert_eq!(resolution_settings(2, custom).normal_tolerance, 10.0);
        assert_eq!(resolution_settings(9, custom).grid_aspect_ratio, 0.01);
    }

    #[test]
    fn model_xml_structure_and_round_trip() {
        let red = Rgba {
            r: 255,
            g: 0,
            b: 0,
            a: 255,
        };
        let props = FileProperties {
            title: "T&C".into(),
            ..FileProperties::default()
        };
        let meta = metadata(&props, "app");
        let xml = model_xml(
            &[item("A", Some(red), "Asm"), item("B", None, "Asm")],
            AtfUnit::Millimeter,
            &meta,
            true,
            true,
        );
        assert!(xml.contains("unit=\"millimeter\""));
        assert!(xml.contains("<metadata name=\"Title\">T&amp;C</metadata>"));
        assert!(xml.contains("<base name=\"#FF0000FF\" displaycolor=\"#FF0000FF\"/>"));
        assert!(xml.contains("pid=\"1\" pindex=\"0\""));
        assert!(xml.contains("<vertex x=\"10\" y=\"0\" z=\"0\"/>"));
        assert!(
            xml.contains("<component objectid=\"2\"/>")
                && xml.contains("<component objectid=\"3\"/>")
        );
        assert_eq!(xml.matches("<item ").count(), 1);
        // The mesh reader resolves plain build items (its components handling is the
        // mesh crate's own); round-trip the flat structure.
        let flat = model_xml(
            &[item("A", Some(red), "")],
            AtfUnit::Millimeter,
            &meta,
            true,
            false,
        );
        assert_eq!(flat.matches("<item ").count(), 1);
        let pkg = package(&flat, Some(&[1, 2, 3])).unwrap();
        assert_eq!(model_unit(&pkg), AtfUnit::Millimeter);
        let mut p = C3mfProducer::new(pkg, "x", C3mfProducerOptions::default());
        let u = p.load_universe(&mut EventManager::default()).unwrap();
        let occ = u.occurrences();
        assert!(!occ.is_empty());
        let AtfData::PolygonMesh(m) = &u.node(occ[0].node).data else {
            panic!()
        };
        // 10 mm read back as 1 cm.
        let bb = m.bounding_box().unwrap();
        assert!((bb.max.x - 1.0).abs() < 1e-6);
    }
}
