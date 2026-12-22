//! USD output (translators-and-derivatives.md §6.5, ui-commands-file-io.md §10.6): the
//! suffix dispatch, the export path checks, a USDA stage writer and the USDZ packager.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use super::mesh::{MeshCollector, MeshItem};
use crate::atf::model::{Rgba, Universe};
use crate::atf::processor::{ConsumeContext, Consumer, ConsumptionReturn, EventManager};
use crate::error::{FileErrorCode, Result, TranslatorError};
use crate::options::UsdConsumerOptions;
use crate::units::AtfUnit;

/// Posted when the target path has a forbidden character or a missing parent folder.
pub const NON_ALNUM_PATH_MESSAGE: &str = "NonAlnumStringForExportUsdError";
/// Posted when the USD runtime folder fails the same check.
pub const NON_ALNUM_INSTALL_PATH_MESSAGE: &str = "NonAlnumStringInstallPathForExportUsdError";
/// Posted for any later export failure.
pub const USD_EXPORT_ERROR: &str = "CollectComponentsForExportUsdError";

/// The reporter number of the unknown-suffix file error.
pub const UNKNOWN_SUFFIX_REPORTER: u32 = 3;

/// The output format selected by the target suffix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UsdFormat {
    /// `.usdz` (0): a package.
    Usdz = 0,
    /// `.usda` (1): text.
    Usda = 1,
    /// `.usdc` (2): crate (binary).
    Usdc = 2,
    /// `.usd` (3).
    Usd = 3,
}

/// The suffix dispatch: the lower-cased suffix selects the format; anything else is
/// file error 9.
///
/// # Errors
/// An unknown suffix.
pub fn format_for(path: &Path) -> Result<UsdFormat> {
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().to_lowercase())
        .unwrap_or_default();
    match ext.as_str() {
        "usdz" => Ok(UsdFormat::Usdz),
        "usda" => Ok(UsdFormat::Usda),
        "usdc" => Ok(UsdFormat::Usdc),
        "usd" => Ok(UsdFormat::Usd),
        _ => Err(TranslatorError::file(
            FileErrorCode::UnsupportedSuffix,
            format!(
                "unsupported USD suffix (reporter {UNKNOWN_SUFFIX_REPORTER}): {}",
                path.display()
            ),
        )),
    }
}

/// The nine bytes the file-name check rejects.
pub const FORBIDDEN: [char; 9] = ['<', '>', ':', '"', '/', '\\', '|', '?', '*'];

/// `hasFileNameValidAsciiChars`: false for an empty input; otherwise the final path
/// component (after the last `/` or `\`) must not contain a forbidden character; an
/// empty final component passes.
#[must_use]
pub fn has_file_name_valid_ascii_chars(path: &str) -> bool {
    if path.is_empty() {
        return false;
    }
    let last = path.rsplit(['/', '\\']).next().unwrap_or("");
    !last.chars().any(|c| FORBIDDEN.contains(&c))
}

/// `isValidPathName`: a parent folder that does not exist fails; then the file-name
/// check of the whole path.
#[must_use]
pub fn is_valid_path_name(path: &Path) -> bool {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
        && !parent.is_dir()
    {
        return false;
    }
    has_file_name_valid_ascii_chars(&path.to_string_lossy())
}

/// A valid USD prim name from `name`: letters, digits and `_`, not starting with a
/// digit; empty names become `_`.
#[must_use]
pub fn prim_name(name: &str) -> String {
    let mut s: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if s.is_empty() || s.starts_with(|c: char| c.is_ascii_digit()) {
        s.insert(0, '_');
    }
    s
}

fn color_key(c: Rgba) -> String {
    format!("Color_{:02X}{:02X}{:02X}", c.r, c.g, c.b)
}

/// A USDA stage of the items: Z up, `metersPerUnit` of `unit`, a root `Xform` named after
/// the document as the default prim, one `Mesh` per item (points in `unit`, vertex
/// normals) and one `UsdPreviewSurface` material per distinct colour.
#[must_use]
pub fn write_usda(items: &[MeshItem], root_name: &str, unit: AtfUnit) -> String {
    let scale = super::mesh::cm_to(unit);
    let root = prim_name(root_name);
    let mut s = String::from("#usda 1.0\n(\n");
    let _ = writeln!(s, "    defaultPrim = \"{root}\"");
    let _ = writeln!(s, "    metersPerUnit = {}", unit.meters_per_unit());
    s.push_str("    upAxis = \"Z\"\n)\n\n");
    let _ = writeln!(s, "def Xform \"{root}\"\n{{");
    let mut colors: Vec<Rgba> = Vec::new();
    for c in items.iter().filter_map(|i| i.color) {
        if !colors.contains(&c) {
            colors.push(c);
        }
    }
    if !colors.is_empty() {
        s.push_str("    def Scope \"Materials\"\n    {\n");
        for c in &colors {
            let [r, g, b, a] = c.to_unit();
            let k = color_key(*c);
            let _ = writeln!(
                s,
                "        def Material \"{k}\"\n        {{\n            token outputs:surface.connect = </{root}/Materials/{k}/Surface.outputs:surface>\n\n            def Shader \"Surface\"\n            {{\n                uniform token info:id = \"UsdPreviewSurface\"\n                color3f inputs:diffuseColor = ({r}, {g}, {b})\n                float inputs:opacity = {a}\n                token outputs:surface\n            }}\n        }}"
            );
        }
        s.push_str("    }\n");
    }
    let names = super::mesh::unique_names(items);
    let mut used: Vec<String> = Vec::new();
    for (it, name) in items.iter().zip(&names) {
        let mut p = prim_name(name);
        let base = p.clone();
        let mut n = 1;
        while used.contains(&p) {
            n += 1;
            p = format!("{base}_{n}");
        }
        used.push(p.clone());
        let m = &it.mesh;
        let _ = writeln!(s, "\n    def Mesh \"{p}\"");
        if it.color.is_some() {
            s.push_str("    (\n        prepend apiSchemas = [\"MaterialBindingAPI\"]\n    )\n");
        }
        s.push_str("    {\n");
        let counts = vec!["3"; m.triangles.len()].join(", ");
        let _ = writeln!(s, "        int[] faceVertexCounts = [{counts}]");
        let idx: Vec<String> = m
            .triangles
            .iter()
            .flat_map(|t| t.iter().map(u32::to_string))
            .collect();
        let _ = writeln!(s, "        int[] faceVertexIndices = [{}]", idx.join(", "));
        if let Some(c) = it.color {
            let _ = writeln!(
                s,
                "        rel material:binding = </{root}/Materials/{}>",
                color_key(c)
            );
        }
        let normals = if m.normals.len() == m.positions.len() {
            m.normals.clone()
        } else {
            m.computed_normals()
        };
        let ns: Vec<String> = normals
            .iter()
            .map(|n| format!("({}, {}, {})", n.x as f32, n.y as f32, n.z as f32))
            .collect();
        let _ = writeln!(
            s,
            "        normal3f[] normals = [{}] (\n            interpolation = \"vertex\"\n        )",
            ns.join(", ")
        );
        let ps: Vec<String> = m
            .positions
            .iter()
            .map(|q| {
                format!(
                    "({}, {}, {})",
                    (q.x * scale) as f32,
                    (q.y * scale) as f32,
                    (q.z * scale) as f32
                )
            })
            .collect();
        let _ = writeln!(s, "        point3f[] points = [{}]", ps.join(", "));
        s.push_str("        uniform token subdivisionScheme = \"none\"\n    }\n");
    }
    s.push_str("}\n");
    s
}

/// A USDZ package: stored (uncompressed) ZIP members whose data starts on a 64-byte
/// boundary (the local header's extra field pads it), the root layer first.
#[must_use]
pub fn package_usdz(members: &[(&str, &[u8])]) -> Vec<u8> {
    let mut out: Vec<u8> = Vec::new();
    let mut central: Vec<u8> = Vec::new();
    for (name, data) in members {
        let offset = out.len() as u32;
        let crc = crc32fast::hash(data);
        let header_len = 30 + name.len();
        let mut pad = (64 - (out.len() + header_len + 4) % 64) % 64;
        // An extra-field record needs at least its 4-byte header.
        let extra_len = 4 + pad;
        if extra_len > u16::MAX as usize {
            pad = 0;
        }
        let le16 = |v: u16| v.to_le_bytes();
        let le32 = |v: u32| v.to_le_bytes();
        out.extend_from_slice(&le32(0x0403_4b50));
        out.extend_from_slice(&le16(10));
        out.extend_from_slice(&le16(0));
        out.extend_from_slice(&le16(0)); // stored
        out.extend_from_slice(&le16(0));
        out.extend_from_slice(&le16(0x21)); // 1980-01-01
        out.extend_from_slice(&le32(crc));
        out.extend_from_slice(&le32(data.len() as u32));
        out.extend_from_slice(&le32(data.len() as u32));
        out.extend_from_slice(&le16(name.len() as u16));
        out.extend_from_slice(&le16((4 + pad) as u16));
        out.extend_from_slice(name.as_bytes());
        // A private padding record (id 0x1986).
        out.extend_from_slice(&le16(0x1986));
        out.extend_from_slice(&le16(pad as u16));
        out.extend(std::iter::repeat_n(0u8, pad));
        out.extend_from_slice(data);
        central.extend_from_slice(&le32(0x0201_4b50));
        central.extend_from_slice(&le16(20));
        central.extend_from_slice(&le16(10));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le16(0x21));
        central.extend_from_slice(&le32(crc));
        central.extend_from_slice(&le32(data.len() as u32));
        central.extend_from_slice(&le32(data.len() as u32));
        central.extend_from_slice(&le16(name.len() as u16));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le32(0));
        central.extend_from_slice(&le32(offset));
        central.extend_from_slice(name.as_bytes());
    }
    let cd_offset = out.len() as u32;
    let n = members.len() as u16;
    out.extend_from_slice(&central);
    out.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    out.extend_from_slice(&[0, 0, 0, 0]);
    out.extend_from_slice(&n.to_le_bytes());
    out.extend_from_slice(&n.to_le_bytes());
    out.extend_from_slice(&(central.len() as u32).to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&[0, 0]);
    out
}

/// `ATF::USDConsumer`: collects the bodies as meshes and writes the stage in the format
/// the suffix selects.
#[derive(Debug)]
pub struct UsdConsumer {
    path: PathBuf,
    options: UsdConsumerOptions,
    collector: MeshCollector,
}

impl UsdConsumer {
    /// A consumer writing to `path`.
    ///
    /// # Errors
    /// An unknown suffix (file error 9).
    pub fn new(path: impl Into<PathBuf>, options: UsdConsumerOptions) -> Result<Self> {
        let path = path.into();
        format_for(&path)?;
        let settings = options.tessellation;
        Ok(Self {
            path,
            options,
            collector: MeshCollector::new(settings),
        })
    }

    fn unit(&self, u: &Universe) -> AtfUnit {
        self.options
            .unit_scale
            .output_unit(u.file.length_unit)
            .or(u.file.length_unit)
            .unwrap_or(AtfUnit::Centimeter)
    }
}

impl Consumer for UsdConsumer {
    fn begin_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
        self.collector.items.clear();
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
        let stage = write_usda(&items, &u.file.name, self.unit(u));
        let bytes = match format_for(&self.path)? {
            UsdFormat::Usdz => {
                let stem = self
                    .path
                    .file_stem()
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_else(|| "model".into());
                let root = format!("{stem}.usda");
                package_usdz(&[(root.as_str(), stage.as_bytes())])
            }
            UsdFormat::Usda | UsdFormat::Usd => stage.into_bytes(),
            UsdFormat::Usdc => {
                return Err(TranslatorError::unsupported(
                    "the binary USD crate layout is not written",
                )
                .with_message_id(USD_EXPORT_ERROR));
            }
        };
        std::fs::write(&self.path, bytes).map_err(|e| {
            TranslatorError::io(&self.path, &e, true).with_message_id(USD_EXPORT_ERROR)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atf::model::AtfMesh;
    use cw_math::Point3;

    #[test]
    fn suffixes_and_path_checks() {
        assert_eq!(format_for(Path::new("a.USDZ")).unwrap(), UsdFormat::Usdz);
        assert_eq!(format_for(Path::new("a.usd")).unwrap() as i32, 3);
        let e = format_for(Path::new("a.obj")).unwrap_err();
        assert_eq!(
            e.kind,
            crate::error::ErrorKind::File(FileErrorCode::UnsupportedSuffix)
        );
        assert!(!has_file_name_valid_ascii_chars(""));
        assert!(has_file_name_valid_ascii_chars("dir/"));
        assert!(has_file_name_valid_ascii_chars("d:/x/my model-1_ä.v2.usdz"));
        for c in FORBIDDEN {
            if c == '/' || c == '\\' {
                continue;
            }
            assert!(
                !has_file_name_valid_ascii_chars(&format!("dir/a{c}b.usdz")),
                "{c}"
            );
        }
        assert!(!is_valid_path_name(Path::new(
            "/definitely/not/here/x.usdz"
        )));
        assert_eq!(prim_name("Body 1"), "Body_1");
        assert_eq!(prim_name("1x"), "_1x");
    }

    #[test]
    fn stage_and_aligned_package() {
        let item = MeshItem {
            name: "Body1".into(),
            instance_names: vec![],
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
                ..AtfMesh::default()
            },
            color: Some(Rgba {
                r: 255,
                g: 0,
                b: 0,
                a: 255,
            }),
        };
        let s = write_usda(&[item], "My Design", AtfUnit::Centimeter);
        assert!(s.starts_with("#usda 1.0\n"));
        assert!(
            s.contains("defaultPrim = \"My_Design\"")
                && s.contains("upAxis = \"Z\"")
                && s.contains("metersPerUnit = 0.01")
        );
        assert!(s.contains("int[] faceVertexIndices = [0, 1, 2]"));
        assert!(s.contains("rel material:binding = </My_Design/Materials/Color_FF0000>"));
        assert!(s.contains("info:id = \"UsdPreviewSurface\""));
        let data = b"abc".to_vec();
        let pkg = package_usdz(&[("model.usda", s.as_bytes()), ("tex/a.png", &data)]);
        let z = cw_zip::ZipArchive::new(&pkg).unwrap();
        assert_eq!(z.len(), 2);
        for e in z.entries() {
            let raw = z.raw_data(e).unwrap();
            let off = raw.as_ptr() as usize - pkg.as_ptr() as usize;
            assert_eq!(off % 64, 0);
        }
        assert_eq!(&*z.read(z.by_name("tex/a.png").unwrap()).unwrap(), b"abc");
    }
}
