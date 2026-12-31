//! SAT / SMT output and input (ui-commands-file-io.md §10.2, `atf_sat_consumer`): the
//! version rules of the ATF layer on top of the ACIS text writer and reader in
//! [`super::acis`].

use std::path::{Path, PathBuf};

use cw_brep::{BRepBody, TemporaryBRepManager};
use cw_geom::Curve3D;
use cw_math::Point3;
use cw_sab::acis::entities::form::XBody;

use super::acis;
use crate::atf::model::{AtfData, AtfNode, RenderStyle, Rgba, Universe};
use crate::atf::processor::{
    ConsumeContext, Consumer, ConsumptionReturn, EventManager, Producer, Severity,
};
use crate::error::{Result, TranslatorError};
use crate::options::{SatConsumerOptions, SatProducerOptions};
use crate::units::AtfUnit;

/// The `SATVersionEnum` values: each equals the ASM major version number.
pub const SAT_VERSIONS: [i32; 16] = [
    7, 218, 219, 220, 221, 222, 223, 224, 225, 226, 227, 228, 229, 230, 231, 232,
];

/// The ASM version of the running kernel (the latest table entry).
pub const CURRENT_ASM_VERSION: i32 = 232;

/// The message id of a `.sat` export with a version other than 7 (with its trailing
/// space).
pub const INVALID_SAT_VERSION_MESSAGE: &str = "CollectComponentsForExportSatError_InvalidVersion ";
/// The message id of other `.sat` export failures.
pub const SAT_EXPORT_ERROR: &str = "CollectComponentsForExportSatError";
/// The message id of `.smt` export failures.
pub const SMT_EXPORT_ERROR: &str = "CollectComponentsForExportSmtError";

/// `ConvertATFVersionToASMVersionNumber`: the ASM number of an enum value.
///
/// # Errors
/// A value outside the table (invalid version enum).
pub fn atf_to_asm_version(version: i32) -> Result<i32> {
    if SAT_VERSIONS.contains(&version) {
        Ok(version)
    } else {
        Err(TranslatorError::invalid(format!(
            "invalid SAT version enum {version}"
        )))
    }
}

/// `ConvertASMVersionToATFVersion`: the enum value of an ASM version number.
///
/// # Errors
/// A version newer than the running kernel, or an unknown older version (the table is
/// out of date) — two different failures.
pub fn asm_to_atf_version(asm: i32) -> Result<i32> {
    if asm > CURRENT_ASM_VERSION {
        Err(TranslatorError::unsupported(format!(
            "ASM version {asm} is newer than the running kernel"
        )))
    } else if SAT_VERSIONS.contains(&asm) {
        Ok(asm)
    } else {
        Err(TranslatorError::invalid(format!(
            "ASM version {asm} is not in the version table"
        )))
    }
}

/// The export check of the Na layer: a `.sat` target must use version 7 (else the
/// invalid-version message); `.smt` accepts every valid version; other extensions fail.
///
/// # Errors
/// As described, with the message id attached.
pub fn check_export(path: &Path, version: i32) -> Result<()> {
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default();
    match ext.as_str() {
        "sat" if version != 7 => Err(TranslatorError::invalid(
            "a .sat file must use SAT version 7; use the .smt extension for later versions",
        )
        .with_message_id(INVALID_SAT_VERSION_MESSAGE)),
        "sat" => Ok(()),
        "smt" => atf_to_asm_version(version)
            .map(|_| ())
            .map_err(|e| e.with_message_id(SMT_EXPORT_ERROR)),
        _ => Err(TranslatorError::file(
            crate::error::FileErrorCode::UnsupportedSuffix,
            path.display().to_string(),
        )),
    }
}

/// The message id of a failed export to `path`.
#[must_use]
pub fn export_error_message(path: &Path) -> &'static str {
    let smt = path
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("smt"));
    if smt {
        SMT_EXPORT_ERROR
    } else {
        SAT_EXPORT_ERROR
    }
}

/// `ATF::SATConsumer`: collects the B-Rep bodies in world space and writes them. Curves and
/// points, a sketch's among them, go out as wire bodies, one each.
#[derive(Debug)]
pub struct SatConsumer {
    path: PathBuf,
    options: SatConsumerOptions,
    bodies: Vec<Saved>,
}

/// One body of the output, in the order it was met.
#[derive(Debug)]
enum Saved {
    /// A body with faces.
    Body(Box<BRepBody>),
    /// A wire body: a curve, or a point.
    Wire(Box<XBody>),
}

impl SatConsumer {
    /// A consumer writing to `path`.
    #[must_use]
    pub fn new(path: impl Into<PathBuf>, options: SatConsumerOptions) -> Self {
        Self {
            path: path.into(),
            options,
            bodies: Vec::new(),
        }
    }

    /// Keeps a curve as a wire body in world space; one of no length is left out.
    fn curve(&mut self, c: &Curve3D, ctx: &ConsumeContext, events: &mut EventManager) {
        let mut c = c.clone();
        let placed = c.transform_by(&ctx.world).is_ok();
        if !placed || matches!(c, Curve3D::Polyline(_)) {
            events.object(Severity::Error, Some(ctx.node), "a curve cannot be written");
            return;
        }
        let wire = XBody::wire(&c).map(|x| Saved::Wire(Box::new(x)));
        self.bodies.extend(wire);
    }

    /// Keeps a point as a wire body in world space.
    fn point(&mut self, p: Point3, ctx: &ConsumeContext) {
        let wire = XBody::wire_point(ctx.world.transform_point(p));
        self.bodies.extend(wire.map(|x| Saved::Wire(Box::new(x))));
    }
}

impl Consumer for SatConsumer {
    fn begin_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
        self.bodies.clear();
        check_export(&self.path, self.options.sat_version)
    }

    fn consume(
        &mut self,
        u: &Universe,
        ctx: &ConsumeContext,
        events: &mut EventManager,
    ) -> ConsumptionReturn {
        let node = u.node(ctx.node);
        match &node.data {
            AtfData::Sketch { curves, points, .. } => {
                for c in curves {
                    self.curve(c, ctx, events);
                }
                for p in points {
                    self.point(*p, ctx);
                }
            }
            AtfData::Curve(c) => self.curve(c, ctx, events),
            AtfData::Point(p) => self.point(*p, ctx),
            _ => {}
        }
        if let AtfData::Brep { body, .. } = &node.data {
            let mut b = (**body).clone();
            if ctx.world != cw_math::Matrix4::IDENTITY
                && let Err(e) = TemporaryBRepManager::get().transform(Some(&mut b), Some(ctx.world))
            {
                events.object(Severity::Error, Some(ctx.node), e.to_string());
                return ConsumptionReturn::Release;
            }
            self.bodies.push(Saved::Body(Box::new(b)));
        }
        ConsumptionReturn::Release
    }

    fn end_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
        let fail = |e: String| {
            TranslatorError::failed(e).with_message_id(export_error_message(&self.path))
        };
        let options = acis::SaveOptions::now(self.options.sat_version);
        let forms: Vec<XBody> = self
            .bodies
            .iter()
            .map(|b| match b {
                Saved::Body(b) => acis::from_body(b),
                Saved::Wire(x) => Ok((**x).clone()),
            })
            .collect::<Result<_>>()
            .map_err(|e| fail(e.to_string()))?;
        let text = acis::sat_text_of_forms(&forms, &options).map_err(|e| fail(e.to_string()))?;
        std::fs::write(&self.path, text).map_err(|e| fail(format!("{}: {e}", self.path.display())))
    }
}

/// `ATF::SATProducer`: one B-Rep node per body in the file, in file order.
#[derive(Debug)]
pub struct SatProducer {
    path: PathBuf,
    options: SatProducerOptions,
}

impl SatProducer {
    /// A producer reading `path`.
    #[must_use]
    pub fn new(path: impl Into<PathBuf>, options: SatProducerOptions) -> Self {
        Self {
            path: path.into(),
            options,
        }
    }

    /// The part length unit: the override when set, else the backup unit (13 = cm).
    #[must_use]
    pub fn length_unit(&self) -> Option<AtfUnit> {
        let code = if self.options.override_length_unit != 0 {
            self.options.override_length_unit
        } else {
            self.options.backup_part_length_unit
        };
        AtfUnit::from_code(code)
    }
}

impl Producer for SatProducer {
    fn load_universe(&mut self, events: &mut EventManager) -> Result<Universe> {
        let data = std::fs::read(&self.path)
            .map_err(|e| TranslatorError::parse(format!("{}: {e}", self.path.display())))?;
        // The coordinates are in the header's unit; a header that states none leaves the
        // file in the backup unit, and an override stands before both.
        let mut decoded = acis::decode(&data)?;
        let of =
            |code: i32| AtfUnit::from_code(code).map_or(10.0, |u| u.factor_to(AtfUnit::Millimeter));
        if self.options.override_length_unit != 0 {
            decoded.header.units = of(self.options.override_length_unit);
        } else if !(decoded.header.units.is_finite() && decoded.header.units > 0.0) {
            decoded.header.units = of(self.options.backup_part_length_unit);
        }
        let (bodies, wires) = acis::colored_bodies(&decoded)?;
        if wires > 0 {
            events.object(
                Severity::Error,
                None,
                format!("the wires of {wires} bodies are not read"),
            );
        }
        if bodies.is_empty() {
            return Err(TranslatorError::file(
                crate::error::FileErrorCode::EmptyFile,
                "the file holds no bodies",
            ));
        }
        let name = self
            .path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let mut u = Universe::new(name, self.length_unit(), false);
        for (i, read) in bodies.into_iter().enumerate() {
            let b = read.body;
            let solid = b.topology().is_solid(b.body_id()).unwrap_or(false);
            let mut node = AtfNode::new(
                format!("Body{}", i + 1),
                AtfData::Brep {
                    body: Box::new(b),
                    solid,
                },
            );
            if let Some(c) = read.color {
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let [r, g, b, a] = c.map(|v| (v * 255.0).round() as u8);
                let style = RenderStyle {
                    color: Rgba { r, g, b, a },
                    texture: None,
                };
                node.style = Some(u.add(AtfNode::new("colour", AtfData::RenderStyle(style))));
            }
            u.add_child(u.root(), node);
        }
        Ok(u)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atf::filter::ProcessorOptions;
    use crate::atf::processor::{HostProductInfo, TranslationProcessor};
    use cw_brep::OrientedBoundingBox3D;
    use cw_math::{Point3, Vector3};

    #[test]
    fn version_rules() {
        assert!(check_export(Path::new("a.SAT"), 7).is_ok());
        let e = check_export(Path::new("a.sat"), 228).unwrap_err();
        assert_eq!(e.message_id, Some(INVALID_SAT_VERSION_MESSAGE));
        assert!(check_export(Path::new("a.smt"), 228).is_ok());
        assert_eq!(
            check_export(Path::new("a.smt"), 8).unwrap_err().message_id,
            Some(SMT_EXPORT_ERROR)
        );
        assert!(check_export(Path::new("a.step"), 7).is_err());
        assert_eq!(atf_to_asm_version(232).unwrap(), 232);
        assert!(atf_to_asm_version(217).is_err());
        let newer = asm_to_atf_version(233).unwrap_err();
        let stale = asm_to_atf_version(100).unwrap_err();
        assert_ne!(newer.kind, stale.kind);
    }

    #[test]
    fn export_and_reimport_a_placed_box() {
        let dir = std::env::temp_dir().join(format!("cw-sat-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            1.0,
        )
        .unwrap();
        let body = TemporaryBRepManager::get().create_box(&obb).unwrap();
        let mut u = Universe::new("d", Some(AtfUnit::Centimeter), true);
        let part = u.add(AtfNode::new("P", AtfData::Part { children: vec![] }));
        u.add_child(
            part,
            AtfNode::new(
                "B",
                AtfData::Brep {
                    body: Box::new(body),
                    solid: true,
                },
            ),
        );
        u.add_child(
            u.root(),
            AtfNode::new(
                "I",
                AtfData::Instance {
                    target: part,
                    transform: cw_math::Matrix4::from_translation(Vector3::new(5.0, 0.0, 0.0)),
                },
            ),
        );
        struct Once(Option<Universe>);
        impl Producer for Once {
            fn load_universe(&mut self, _: &mut EventManager) -> Result<Universe> {
                self.0.take().ok_or_else(|| TranslatorError::failed("once"))
            }
        }
        let path = dir.join("box.sat");
        let mut c = SatConsumer::new(&path, SatConsumerOptions::default());
        let mut p = Once(Some(u));
        let mut proc = TranslationProcessor::new(
            HostProductInfo::new("t"),
            &mut p,
            &mut c,
            ProcessorOptions::default(),
        );
        assert!(proc.process());
        drop(proc);
        let mut back = SatProducer::new(&path, SatProducerOptions::default());
        assert_eq!(back.length_unit(), Some(AtfUnit::Centimeter));
        let u2 = back.load_universe(&mut EventManager::default()).unwrap();
        let occ = u2.occurrences();
        assert_eq!(occ.len(), 1);
        let AtfData::Brep { body, solid } = &u2.node(occ[0].node).data else {
            panic!()
        };
        assert!(*solid);
        assert!((body.bounding_box().min.x - 4.5).abs() < 1e-9);
        // A .sat target with version 228 fails before anything is written.
        let mut bad = SatConsumer::new(
            dir.join("x.sat"),
            SatConsumerOptions {
                sat_version: 228,
                ..SatConsumerOptions::default()
            },
        );
        let e = bad
            .begin_process(
                &Universe::new("x", None, false),
                &mut EventManager::default(),
            )
            .unwrap_err();
        assert_eq!(e.message_id, Some(INVALID_SAT_VERSION_MESSAGE));
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
