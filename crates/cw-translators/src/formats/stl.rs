//! STL output and input (ui-commands-file-io.md §10.3, `atf_stl_consumer/producer`).

use std::path::{Path, PathBuf};

use cw_math::Point3;

use super::mesh::{MeshCollector, MeshItem, cm_to, per_body_file};
use crate::atf::model::{AtfData, AtfMesh, AtfNode, Rgba, Universe};
use crate::atf::processor::{ConsumeContext, Consumer, ConsumptionReturn, EventManager, Producer};
use crate::atf::settings::TessellationSettings;
use crate::error::{Result, TranslatorError};
use crate::options::{StlConsumerOptions, StlProducerOptions};
use crate::units::AtfUnit;

/// The 80-byte binary header: `STLB`, a space, the writing program and a space; with a
/// part colour, `COLOR=` and its four bytes R, G, B, A follow (cut at the first zero
/// byte, as the header is assembled as text); spaces fill the rest.
#[must_use]
pub fn binary_header(color: Option<Rgba>) -> [u8; 80] {
    let mut text: Vec<u8> = format!("STLB {} ", super::TOOLKIT).into_bytes();
    if let Some(c) = color {
        text.extend_from_slice(b"COLOR=");
        for v in [c.r, c.g, c.b, c.a] {
            if v == 0 {
                break;
            }
            text.push(v);
        }
    }
    let mut h = [b' '; 80];
    let n = text.len().min(80);
    h[..n].copy_from_slice(&text[..n]);
    h
}

/// The attribute word of a facet: red in bits 0–4, green in 5–9, blue in 10–14, each
/// `int(fraction × 31 + 0.001)`; bit 15 clear marks the colour present. No colour is
/// `0x8000`.
#[must_use]
pub fn facet_attribute(c: Option<Rgba>) -> u16 {
    match c {
        None => 0x8000,
        Some(c) => {
            let q = |v: u8| ((f64::from(v) / 255.0 * 31.0 + 0.001) as u16).min(31);
            q(c.r) | (q(c.g) << 5) | (q(c.b) << 10)
        }
    }
}

/// The colour of an attribute word under `schema`: 0 (Materialise Magics) reads red from
/// bits 0–4 and takes bit 15 clear as "this facet has its own colour", falling back to
/// `header` otherwise; 1 (VisCAM/SolidView) reads red from bits 10–14 and takes bit 15 set
/// as "valid". Each channel is `n / 31 × 255`.
#[must_use]
pub fn facet_color(attr: u16, schema: i32, header: Option<Rgba>) -> Option<Rgba> {
    let e = |v: u16| ((f64::from(v & 0x1f) / 31.0 * 255.0) + 0.5) as u8;
    let (lo, mid, hi) = (attr & 0x1f, (attr >> 5) & 0x1f, (attr >> 10) & 0x1f);
    if schema == 0 {
        if attr & 0x8000 != 0 {
            return header;
        }
        Some(Rgba {
            r: e(lo),
            g: e(mid),
            b: e(hi),
            a: 255,
        })
    } else {
        if attr & 0x8000 == 0 {
            return None;
        }
        Some(Rgba {
            r: e(hi),
            g: e(mid),
            b: e(lo),
            a: 255,
        })
    }
}

/// The `COLOR=` colour of a binary header.
#[must_use]
pub fn header_color(header: &[u8]) -> Option<Rgba> {
    let i = header.windows(6).position(|w| w == b"COLOR=")?;
    let c = header.get(i + 6..i + 10)?;
    Some(Rgba {
        r: c[0],
        g: c[1],
        b: c[2],
        a: c[3],
    })
}

fn facet_normal(a: Point3, b: Point3, c: Point3) -> [f32; 3] {
    let n = (b - a).cross(c - a);
    let l = n.length();
    if l > 0.0 {
        [(n.x / l) as f32, (n.y / l) as f32, (n.z / l) as f32]
    } else {
        [0.0, 0.0, 0.0]
    }
}

/// Writes the items as one binary STL, scaled by `scale` (cm → file unit).
#[must_use]
pub fn write_binary(
    items: &[MeshItem],
    scale: f64,
    want_color: bool,
    part_color: Option<Rgba>,
) -> Vec<u8> {
    let count: usize = items.iter().map(|i| i.mesh.triangles.len()).sum();
    let mut out = Vec::with_capacity(84 + count * 50);
    out.extend_from_slice(&binary_header(part_color.filter(|_| want_color)));
    out.extend_from_slice(&u32::try_from(count).unwrap_or(u32::MAX).to_le_bytes());
    for it in items {
        let m = &it.mesh;
        for (k, t) in m.triangles.iter().enumerate() {
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            for v in facet_normal(a, b, c) {
                out.extend_from_slice(&v.to_le_bytes());
            }
            for p in [a, b, c] {
                for v in [p.x, p.y, p.z] {
                    out.extend_from_slice(&((v * scale) as f32).to_le_bytes());
                }
            }
            let color = if want_color {
                m.triangle_colors.get(k).copied().or(it.color)
            } else {
                None
            };
            out.extend_from_slice(&facet_attribute(color).to_le_bytes());
        }
    }
    out
}

/// Writes the items as one ASCII STL: `solid ASCII`, every facet of every body, and a
/// bare `endsolid`; numbers as C's `%e`.
#[must_use]
pub fn write_ascii(items: &[MeshItem], scale: f64) -> String {
    use super::c_exp;
    let mut s = String::from("solid ASCII\n");
    for it in items {
        let m = &it.mesh;
        for t in &m.triangles {
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            let n = facet_normal(a, b, c);
            s.push_str(&format!(
                "  facet normal {} {} {}\n    outer loop\n",
                c_exp(f64::from(n[0]), 6),
                c_exp(f64::from(n[1]), 6),
                c_exp(f64::from(n[2]), 6)
            ));
            for p in [a, b, c] {
                s.push_str(&format!(
                    "      vertex   {} {} {}\n",
                    c_exp(f64::from((p.x * scale) as f32), 6),
                    c_exp(f64::from((p.y * scale) as f32), 6),
                    c_exp(f64::from((p.z * scale) as f32), 6)
                ));
            }
            s.push_str("    endloop\n  endfacet\n");
        }
    }
    s.push_str("endsolid\n");
    s
}

/// `ATF::STLConsumer`: collects the bodies and writes one file, or one file per body
/// when `FileSaveMode` is 1, in `unit`.
#[derive(Debug)]
pub struct StlConsumer {
    path: PathBuf,
    options: StlConsumerOptions,
    unit: AtfUnit,
    collector: MeshCollector,
    written: Vec<PathBuf>,
}

impl StlConsumer {
    /// A consumer writing to `path` in `unit`.
    #[must_use]
    pub fn new(path: impl Into<PathBuf>, options: StlConsumerOptions, unit: AtfUnit) -> Self {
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

    fn encode(&self, items: &[MeshItem], part_color: Option<Rgba>) -> Vec<u8> {
        let scale = cm_to(self.unit);
        if self.options.want_binary {
            write_binary(items, scale, self.options.want_color, part_color)
        } else {
            write_ascii(items, scale).into_bytes()
        }
    }
}

fn write_file(path: &Path, bytes: &[u8]) -> Result<()> {
    std::fs::write(path, bytes).map_err(|e| TranslatorError::io(path, &e, true))
}

impl Consumer for StlConsumer {
    fn begin_process(&mut self, _u: &Universe, _events: &mut EventManager) -> Result<()> {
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

    fn end_process(&mut self, u: &Universe, _events: &mut EventManager) -> Result<()> {
        let items = std::mem::take(&mut self.collector.items);
        if items.is_empty() {
            return Err(
                TranslatorError::failed("nothing to export").with_message_id("ExportMeshEmpty")
            );
        }
        if self.options.file_save_mode == 1 {
            for it in &items {
                let occurrence = it.instance_names.last().map_or("", String::as_str);
                let p = per_body_file(&self.path, &u.file.name, occurrence, &it.name, "stl");
                write_file(&p, &self.encode(std::slice::from_ref(it), it.color))?;
                self.written.push(p);
            }
        } else {
            // The header carries a colour only when all bodies share one.
            let first = items.first().and_then(|i| i.color);
            let shared = first.filter(|c| items.iter().all(|i| i.color == Some(*c)));
            let bytes = self.encode(&items, shared);
            write_file(&self.path, &bytes)?;
            self.written.push(self.path.clone());
        }
        Ok(())
    }
}

/// `ATF::STLProducer`: reads a text or binary STL into one polygon-mesh part. Facet
/// colours are kept when `WantColor` is on.
#[derive(Debug)]
pub struct StlProducer {
    bytes: Vec<u8>,
    name: String,
    options: StlProducerOptions,
    unit: AtfUnit,
}

impl StlProducer {
    /// A producer over the file bytes; coordinates are read in `unit`.
    #[must_use]
    pub fn new(
        bytes: Vec<u8>,
        name: impl Into<String>,
        options: StlProducerOptions,
        unit: AtfUnit,
    ) -> Self {
        Self {
            bytes,
            name: name.into(),
            options,
            unit,
        }
    }
}

/// Parses STL bytes into a mesh in centimetres (vertices merged by exact position).
///
/// # Errors
/// Bytes that are neither text nor binary STL.
pub fn read(bytes: &[u8], unit: AtfUnit, want_color: bool, schema: i32) -> Result<AtfMesh> {
    let cm = AtfUnit::Centimeter;
    let scale = if unit.is_length() {
        unit.factor_to(cm)
    } else {
        1.0
    };
    // A well-formed file with no facets reads as an empty mesh (the caller reports it).
    let empty_binary = bytes.len() == 84 && bytes[80..84] == [0, 0, 0, 0];
    let empty_text =
        looks_text(bytes) && !bytes.windows(5).any(|w| w.eq_ignore_ascii_case(b"facet"));
    if empty_binary || empty_text {
        return Ok(AtfMesh::default());
    }
    let bodies = cw_mesh::readers::stl::read(bytes, scale)
        .map_err(|e| TranslatorError::parse(e.to_string()))?;
    let mut mesh = AtfMesh::default();
    for b in &bodies {
        let pm = b.mesh();
        let base = mesh.positions.len() as u32;
        mesh.positions.extend(pm.node_coordinates());
        let idx = pm.triangle_node_indices();
        for t in idx.as_chunks::<3>().0 {
            mesh.triangles
                .push([base + t[0] as u32, base + t[1] as u32, base + t[2] as u32]);
        }
    }
    if want_color && bytes.len() >= 84 && !looks_text(bytes) {
        let n = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        if bytes.len() == 84 + n * 50 && n == mesh.triangles.len() {
            let header = if schema == 0 {
                header_color(&bytes[..80])
            } else {
                None
            };
            let colors: Vec<Option<Rgba>> = (0..n)
                .map(|i| {
                    let o = 84 + i * 50 + 48;
                    facet_color(u16::from_le_bytes([bytes[o], bytes[o + 1]]), schema, header)
                })
                .collect();
            if colors.iter().any(Option::is_some) {
                mesh.triangle_colors = colors
                    .into_iter()
                    .map(|c| {
                        c.unwrap_or(Rgba {
                            r: 255,
                            g: 255,
                            b: 255,
                            a: 255,
                        })
                    })
                    .collect();
            }
        }
    }
    Ok(mesh)
}

fn looks_text(bytes: &[u8]) -> bool {
    let head = &bytes[..bytes.len().min(5)];
    head.eq_ignore_ascii_case(b"solid")
        && bytes.len()
            != 84 + {
                if bytes.len() >= 84 {
                    u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize * 50
                } else {
                    0
                }
            }
}

impl Producer for StlProducer {
    fn load_universe(&mut self, _events: &mut EventManager) -> Result<Universe> {
        let mesh = read(
            &self.bytes,
            self.unit,
            self.options.want_color,
            self.options.color_schema,
        )?;
        if mesh.triangles.is_empty() {
            return Err(TranslatorError::file(
                crate::error::FileErrorCode::EmptyFile,
                "the STL file has no facets",
            ));
        }
        let mut u = Universe::new(self.name.clone(), Some(self.unit), false);
        u.add_child(
            u.root(),
            AtfNode::new(self.name.clone(), AtfData::PolygonMesh(mesh)),
        );
        Ok(u)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atf::filter::ProcessorOptions;
    use crate::atf::processor::{HostProductInfo, TranslationProcessor};
    use crate::tess;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::Vector3;

    fn cube_mesh() -> AtfMesh {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.5, 0.5, 0.5),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            1.0,
        )
        .unwrap();
        let b = TemporaryBRepManager::get().create_box(&obb).unwrap();
        tess::tessellate_body(&b, &TessellationSettings::default()).unwrap()
    }

    fn item(mesh: AtfMesh, color: Option<Rgba>) -> MeshItem {
        MeshItem {
            name: "Body1".into(),
            instance_names: Vec::new(),
            node: 0,
            world: cw_math::Matrix4::IDENTITY,
            style: None,
            mesh,
            color,
        }
    }

    #[test]
    fn binary_layout_units_and_colour() {
        let red = Rgba {
            r: 255,
            g: 0,
            b: 0,
            a: 255,
        };
        let b = write_binary(&[item(cube_mesh(), Some(red))], 10.0, true, Some(red));
        assert_eq!(b.len(), 84 + 12 * 50);
        assert!(b.starts_with(b"STLB caddywompus translators "));
        // The zero green byte cuts the colour short.
        let text = String::from_utf8_lossy(&b[..80]).into_owned();
        assert!(text.contains("COLOR=\u{fffd}") || b[..80].windows(7).any(|w| w == b"COLOR=\xff"));
        assert_eq!(b[79], b' ');
        assert_eq!(u32::from_le_bytes([b[80], b[81], b[82], b[83]]), 12);
        let attr = u16::from_le_bytes([b[84 + 48], b[84 + 49]]);
        assert_eq!(attr, 0x001f);
        assert_eq!(facet_attribute(None), 0x8000);
        assert_eq!(facet_color(attr, 0, None), Some(red));
        // The same word under the VisCAM layout has bit 15 clear: no colour.
        assert_eq!(facet_color(attr, 1, None), None);
        assert_eq!(
            facet_color(0x8000 | 0x7c00, 1, None).map(|c| c.r),
            Some(255)
        );
        let grey = Rgba {
            r: 128,
            g: 128,
            b: 128,
            a: 255,
        };
        assert_eq!(facet_color(0x8000, 0, Some(grey)), Some(grey));
        assert_eq!(
            header_color(b"x COLOR=\x01\x02\x03\x04 "),
            Some(Rgba {
                r: 1,
                g: 2,
                b: 3,
                a: 4
            })
        );
        let back = read(&b, AtfUnit::Millimeter, true, 0).unwrap();
        assert_eq!(back.triangles.len(), 12);
        let bb = back.bounding_box().unwrap();
        assert!((bb.max.x - 1.0).abs() < 1e-6);
        assert_eq!(back.triangle_colors[0], red);
    }

    #[test]
    fn ascii_round_trip() {
        let s = write_ascii(&[item(cube_mesh(), None)], 1.0);
        assert!(s.starts_with("solid ASCII\n") && s.ends_with("endsolid\n"));
        assert_eq!(s.matches("facet normal").count(), 12);
        assert!(s.contains("      vertex   0.000000e+00 "));
        let back = read(s.as_bytes(), AtfUnit::Centimeter, false, 0).unwrap();
        let mut empty = StlProducer::new(
            b"solid x\nendsolid x\n".to_vec(),
            "x",
            StlProducerOptions::default(),
            AtfUnit::Centimeter,
        );
        let e = empty
            .load_universe(&mut EventManager::default())
            .unwrap_err();
        assert_eq!(
            e.kind,
            crate::error::ErrorKind::File(crate::error::FileErrorCode::EmptyFile)
        );
        assert_eq!(back.triangles.len(), 12);
    }

    #[test]
    fn consumer_writes_single_and_per_body_files() {
        let dir = std::env::temp_dir().join(format!("cw-stl-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut u = Universe::new("doc", Some(AtfUnit::Centimeter), false);
        u.add_child(
            u.root(),
            AtfNode::new("A", AtfData::PolygonMesh(cube_mesh())),
        );
        u.add_child(
            u.root(),
            AtfNode::new("B", AtfData::PolygonMesh(cube_mesh())),
        );
        struct Once(Option<Universe>);
        impl Producer for Once {
            fn load_universe(&mut self, _: &mut EventManager) -> Result<Universe> {
                self.0.take().ok_or_else(|| TranslatorError::failed("once"))
            }
        }
        for mode in [0, 1] {
            let mut c = StlConsumer::new(
                dir.join("out.stl"),
                StlConsumerOptions {
                    file_save_mode: mode,
                    ..StlConsumerOptions::default()
                },
                AtfUnit::Millimeter,
            );
            let mut p = Once(Some(u.clone()));
            let mut proc = TranslationProcessor::new(
                HostProductInfo::new("t"),
                &mut p,
                &mut c,
                ProcessorOptions::default(),
            );
            assert!(proc.process());
            drop(proc);
            assert_eq!(c.written().len(), if mode == 0 { 1 } else { 2 });
            for f in c.written() {
                assert!(std::fs::metadata(f).unwrap().len() > 84);
            }
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
