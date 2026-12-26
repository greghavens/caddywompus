//! The STEP consumer and producer (`ATF::STEPConsumer`, `ATF::STEPProducer`): the
//! translation-run side of the writer and reader, the compressed (`step-zip`) form and
//! the reader's detection of compressed input.

use std::borrow::Cow;
use std::collections::HashSet;
use std::io::Read;
use std::path::PathBuf;

use super::read::{ReadOptions, read_with_options};
use super::write::write_admitted;
use crate::atf::extension::{ExtensionData, ExtensionIdSet};
use crate::atf::model::{NodeId, Universe};
use crate::atf::processor::{
    ConsumeContext, Consumer, ConsumptionReturn, EventManager, Producer, Severity,
};
use crate::clock::LocalTime;
use crate::error::{FileErrorCode, Result, TranslatorError};
use crate::options::{StepConsumerOptions, StepProducerOptions};

/// The member a compressed STEP archive holds.
pub const STEP_ZIP_MEMBER: &str = "ISO-10303-21.txt";
/// The members the reader looks for in an archive after [`STEP_ZIP_MEMBER`], before
/// falling back to the first member.
pub const STEP_ZIP_ALTERNATES: [&str; 2] = ["ISO-10303-28.xml", "iso_10303_28.xml"];

/// The file name extensions the STEP toolkit reads: plain, zipped and gzipped.
pub const STEP_EXTENSIONS: [&str; 8] = ["stp", "step", "p21", "ifc", "stpZ", "ifcZIP", "zip", "gz"];

/// Wraps exchange-structure text in the compressed form: a ZIP archive with one deflated
/// member (`member`, normally [`STEP_ZIP_MEMBER`]) stamped with `stamp`.
///
/// # Errors
/// A time stamp outside the ZIP date range or an archive failure.
pub fn compress(text: &[u8], member: &str, stamp: &LocalTime) -> Result<Vec<u8>> {
    let narrow = |v: u32| u8::try_from(v).unwrap_or(0);
    let modified = u16::try_from(stamp.year)
        .ok()
        .and_then(|y| {
            cw_zip::DosDateTime::new(
                y,
                narrow(stamp.month),
                narrow(stamp.day),
                narrow(stamp.hour),
                narrow(stamp.minute),
                narrow(stamp.second),
            )
            .ok()
        })
        .unwrap_or_default();
    let fail = |e: cw_zip::ZipError| TranslatorError::failed(format!("step-zip: {e}"));
    let mut z = cw_zip::ZipWriter::new(
        Vec::new(),
        cw_zip::WriterOptions {
            clock: cw_zip::Clock::Fixed(modified),
            ..cw_zip::WriterOptions::default()
        },
    );
    z.add_file_with_method(member, text, cw_zip::Method::Deflated)
        .map_err(fail)?;
    z.finish().map_err(fail)
}

/// The exchange-structure text of a file: a ZIP archive (detected by its `PK\3\4`
/// signature) gives its STEP member, a gzip stream its content, anything else is the
/// text itself.
///
/// # Errors
/// A broken archive or stream (file error 4).
pub fn decompress(bytes: &[u8]) -> Result<Cow<'_, [u8]>> {
    let bad = |m: String| TranslatorError::file(FileErrorCode::InvalidFile, m);
    if bytes.starts_with(b"PK\x03\x04") {
        let z = cw_zip::ZipArchive::new(bytes).map_err(|e| bad(format!("step-zip: {e}")))?;
        let entry = std::iter::once(STEP_ZIP_MEMBER)
            .chain(STEP_ZIP_ALTERNATES)
            .find_map(|n| z.by_name(n))
            .or_else(|| z.entries().iter().find(|e| !e.is_dir()))
            .ok_or_else(|| bad("step-zip archive without members".into()))?;
        let data = z
            .read(entry)
            .map_err(|e| bad(format!("step-zip member: {e}")))?;
        return Ok(Cow::Owned(data.into_owned()));
    }
    if bytes.starts_with(&[0x1F, 0x8B]) {
        let mut out = Vec::new();
        flate2::read::GzDecoder::new(bytes)
            .read_to_end(&mut out)
            .map_err(|e| bad(format!("gzip stream: {e}")))?;
        return Ok(Cow::Owned(out));
    }
    Ok(Cow::Borrowed(bytes))
}

/// `ATF::STEPConsumer`: records the objects the run admits and writes them at the end.
#[derive(Debug)]
pub struct StepConsumer {
    path: PathBuf,
    options: StepConsumerOptions,
    admitted: HashSet<NodeId>,
    stamp: Option<LocalTime>,
}

impl StepConsumer {
    /// A consumer writing to `path`.
    #[must_use]
    pub fn new(path: impl Into<PathBuf>, options: StepConsumerOptions) -> Self {
        Self {
            path: path.into(),
            options,
            admitted: HashSet::new(),
            stamp: None,
        }
    }

    /// Uses a fixed header time stamp instead of the current local time.
    #[must_use]
    pub fn with_stamp(mut self, stamp: LocalTime) -> Self {
        self.stamp = Some(stamp);
        self
    }
}

impl Consumer for StepConsumer {
    /// The semantic, targeted-object, dimensioning-standard and PMI-target ids when semantic
    /// PMI is wanted, then always the physical-material id.
    fn supported_extensions(&self) -> ExtensionIdSet {
        let mut set = ExtensionIdSet::new();
        if self.options.want_semantic_pmi {
            for id in &crate::neutron::EXT_PMI[..4] {
                set.insert(id);
            }
        }
        set.insert(crate::ext::physical_material::PHYSICAL_MATERIAL_TYPE_ID);
        set
    }

    fn begin_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
        self.admitted.clear();
        Ok(())
    }

    fn consume(
        &mut self,
        _u: &Universe,
        ctx: &ConsumeContext,
        _events: &mut EventManager,
    ) -> ConsumptionReturn {
        self.admitted.insert(ctx.node);
        // Every kind, written or not, may be released once consumed.
        ConsumptionReturn::Release
    }

    fn end_process(&mut self, u: &Universe, events: &mut EventManager) -> Result<()> {
        if u.file.length_unit.is_none() {
            events.warning("the file has no length unit; centimetres are written");
        }
        let stamp = self.stamp.unwrap_or_else(crate::clock::now);
        let name = self
            .path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        let text = write_admitted(
            u,
            Some(&self.admitted),
            &name,
            &self.options,
            u.file.length_unit,
            &stamp.iso8601(),
            events,
        )?;
        let bytes = if self.options.want_compression {
            compress(text.as_bytes(), STEP_ZIP_MEMBER, &stamp)?
        } else {
            text.into_bytes()
        };
        let mut file = match std::fs::File::create(&self.path) {
            Ok(f) => f,
            Err(e) => {
                // A target that cannot be opened is skipped without failing the run.
                events.object(
                    Severity::Warning,
                    None,
                    format!("{} not written: {e}", self.path.display()),
                );
                return Ok(());
            }
        };
        std::io::Write::write_all(&mut file, &bytes).map_err(|e| {
            TranslatorError::file(
                FileErrorCode::Unknown,
                format!("{}: {e}", self.path.display()),
            )
        })
    }
}

/// `ATF::STEPProducer`: reads a plain or compressed STEP file.
#[derive(Debug)]
pub struct StepProducer {
    path: PathBuf,
    options: StepProducerOptions,
    accepted: ExtensionIdSet,
}

impl StepProducer {
    /// A producer reading `path`.
    #[must_use]
    pub fn new(path: impl Into<PathBuf>, options: StepProducerOptions) -> Self {
        Self {
            path: path.into(),
            options,
            accepted: ExtensionIdSet::new(),
        }
    }

    /// The options.
    #[must_use]
    pub fn options(&self) -> &StepProducerOptions {
        &self.options
    }
}

impl Producer for StepProducer {
    fn startup(&mut self, accepted: &ExtensionIdSet) -> Result<()> {
        self.accepted = accepted.clone();
        Ok(())
    }

    fn load_universe(&mut self, events: &mut EventManager) -> Result<Universe> {
        let bytes =
            std::fs::read(&self.path).map_err(|e| TranslatorError::io(&self.path, &e, false))?;
        let text = decompress(&bytes)?;
        let name = self
            .path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let options = ReadOptions {
            validation_properties: self
                .accepted
                .contains(crate::ext::step::VALIDATION_PROPERTIES_TYPE_ID),
            user_defined_attributes: self.options.want_user_defined_attributes,
            semantic_pmi: self.options.want_constructive_geometry
                && self
                    .accepted
                    .contains(crate::ext::pmi::SemanticExtensionData::TYPE_ID),
            physical_material: self
                .accepted
                .contains(crate::ext::physical_material::PHYSICAL_MATERIAL_TYPE_ID),
        };
        read_with_options(&text, &name, &options, events)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atf::filter::ProcessorOptions;
    use crate::atf::model::{AtfData, AtfNode};
    use crate::atf::processor::{HostProductInfo, TranslationProcessor};
    use crate::units::AtfUnit;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Point3, Vector3};

    struct Once(Option<Universe>);
    impl Producer for Once {
        fn load_universe(&mut self, _: &mut EventManager) -> Result<Universe> {
            self.0.take().ok_or_else(|| TranslatorError::failed("once"))
        }
    }

    fn boxes(unit: Option<AtfUnit>) -> Universe {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            1.0,
        )
        .unwrap();
        let mut u = Universe::new("Design", unit, false);
        let root = u.root();
        for (name, visible) in [("A", true), ("B", false)] {
            let mut n = AtfNode::new(
                name,
                AtfData::Brep {
                    body: Box::new(TemporaryBRepManager::get().create_box(&obb).unwrap()),
                    solid: true,
                },
            );
            n.visible = visible;
            u.add_child(root, n);
        }
        u
    }

    fn stamp() -> LocalTime {
        crate::clock::at_offset(1_766_400_000, 3600)
    }

    /// A run with invisible objects filtered out, as the export requests set it.
    fn run(u: Universe, c: &mut StepConsumer) -> bool {
        let mut p = Once(Some(u));
        let mut opts = ProcessorOptions::default();
        opts.set_want_invisible(false);
        let mut proc = TranslationProcessor::new(HostProductInfo::new("t"), &mut p, c, opts);
        proc.process()
    }

    #[test]
    fn plain_and_compressed_runs() {
        let dir = std::env::temp_dir().join(format!("cw-step-run-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let plain = dir.join("d.stp");
        let mut c = StepConsumer::new(&plain, StepConsumerOptions::default()).with_stamp(stamp());
        assert!(run(boxes(Some(AtfUnit::Millimeter)), &mut c));
        let text = std::fs::read_to_string(&plain).unwrap();
        assert!(text.starts_with("ISO-10303-21;"));
        assert!(text.contains("FILE_NAME('d.stp','2025-12-22T11:40:00+01:00'"));
        // Without invisible objects the hidden body is left out.
        assert_eq!(text.matches("MANIFOLD_SOLID_BREP(").count(), 1);

        let zipped = dir.join("d.stpZ");
        let mut c = StepConsumer::new(
            &zipped,
            StepConsumerOptions {
                want_compression: true,
                ..StepConsumerOptions::default()
            },
        )
        .with_stamp(stamp());
        assert!(run(boxes(Some(AtfUnit::Millimeter)), &mut c));
        let bytes = std::fs::read(&zipped).unwrap();
        assert!(bytes.starts_with(b"PK\x03\x04"));
        let z = cw_zip::ZipArchive::new(&bytes).unwrap();
        let e = z.by_name(STEP_ZIP_MEMBER).unwrap();
        assert_eq!(e.method(), Some(cw_zip::Method::Deflated));
        // The same exchange structure, naming the compressed file in its header.
        assert_eq!(
            String::from_utf8_lossy(&z.read(e).unwrap()),
            text.replace("'d.stp'", "'d.stpZ'")
        );

        // The producer reads both forms, and gzip.
        for p in [&plain, &zipped] {
            let mut prod = StepProducer::new(p, StepProducerOptions::default());
            let u = prod.load_universe(&mut EventManager::default()).unwrap();
            assert_eq!(u.occurrences().len(), 1);
        }
        let gz = dir.join("d.stp.gz");
        let mut enc = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
        std::io::Write::write_all(&mut enc, text.as_bytes()).unwrap();
        std::fs::write(&gz, enc.finish().unwrap()).unwrap();
        let mut prod = StepProducer::new(&gz, StepProducerOptions::default());
        assert_eq!(
            prod.load_universe(&mut EventManager::default())
                .unwrap()
                .occurrences()
                .len(),
            1
        );
        let mut missing = StepProducer::new(dir.join("none.stp"), StepProducerOptions::default());
        assert_eq!(
            missing
                .load_universe(&mut EventManager::default())
                .unwrap_err()
                .kind,
            crate::error::ErrorKind::File(FileErrorCode::InvalidFile)
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn hidden_bodies_unwritable_targets_and_missing_units() {
        let dir = std::env::temp_dir().join(format!("cw-step-hid-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        // With invisible objects admitted, the hidden body is written and marked.
        let path = dir.join("h.stp");
        let mut c = StepConsumer::new(&path, StepConsumerOptions::default()).with_stamp(stamp());
        let mut p = Once(Some(boxes(None)));
        let mut opts = ProcessorOptions::default();
        opts.set_want_invisible(true);
        let mut proc = TranslationProcessor::new(HostProductInfo::new("t"), &mut p, &mut c, opts);
        assert!(proc.process());
        // No length unit: a warning, and centimetres.
        assert!(
            proc.events()
                .iter()
                .any(|e| e.message.contains("no length unit"))
        );
        drop(proc);
        let text = std::fs::read_to_string(&path).unwrap();
        assert_eq!(text.matches("MANIFOLD_SOLID_BREP(").count(), 2);
        assert!(text.contains("INVISIBILITY("));
        assert!(text.contains("SI_UNIT(.CENTI.,.METRE.)"));
        // A target in a missing folder is skipped without failing the run.
        let mut c = StepConsumer::new(dir.join("no").join("x.stp"), StepConsumerOptions::default());
        assert!(run(boxes(Some(AtfUnit::Millimeter)), &mut c));
        assert!(!dir.join("no").exists());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
