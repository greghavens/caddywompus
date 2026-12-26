//! Opening native part and assembly files of two other CAD systems: Creo (Pro/E) and
//! SolidWorks (ui-commands-file-io.md §10.8).
//!
//! Both are import-only readers: they open such a file as a new design and never write
//! one. What this module holds is everything around the geometry reader: the file types
//! each reader is registered for, the design-side options of the run, the processor
//! setting, and the link the opened design keeps to its source file. The geometry readers
//! themselves are not part of this build, so [`NativeCadFormat::reader_available`] is
//! false and no file type here is offered for opening; a caller that has a reader passes
//! it to [`open_native_cad`] as a [`Producer`].
//!
//! The run:
//! 1. The design-side consumer is marked as a linked ("any CAD") import and does not wrap
//!    the result for insertion.
//! 2. When the target component already carries [`ASSOCIATE_EXTERNAL_FILE_PATH`], the run
//!    is an incremental re-import.
//! 3. Free curves and points land in a sketch; the processor runs single-threaded.
//! 4. After a run that was not a re-import, [`ASSOCIATE_EXTERNAL_FILE_PATH`] is set on the
//!    target component to the file name of the source (see [`associated_file_value`]).
//!
//! The SolidWorks reader additionally produces one file per component, does not use its
//! legacy toolkit, and switches on direct ("jump") translation of linked files.

use std::path::Path;

use crate::atf::filter::ProcessorOptions;
use crate::atf::processor::{HostProductInfo, Producer, TranslationProcessor};
use crate::error::{FileErrorCode, Result, TranslatorError};
use crate::neutron::{LocalDesign, NeutronConsumer, NeutronConsumerOptions};
use crate::requests::HOST_PRODUCT;

/// The component attribute that links a design to the native file it was opened from.
pub const ASSOCIATE_EXTERNAL_FILE_PATH: &str = "ASSOCIATE_EXTERNAL_FILE_PATH";

/// A native CAD file type with a registered reader.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum NativeCadFormat {
    /// Creo / Pro/E parts, assemblies, Granite and neutral files.
    Creo,
    /// SolidWorks parts and assemblies.
    SolidWorks,
}

/// The reader-side options of the SolidWorks reader.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SolidWorksReaderOptions {
    /// Produce one file per component.
    pub produce_file_for_component: bool,
    /// Use the reader's legacy toolkit.
    pub use_legacy_toolkit: bool,
    /// The general option that turns on direct translation of linked files.
    pub enable_anycad_jump_translation: bool,
}

impl NativeCadFormat {
    /// Both formats, in registration order.
    pub const ALL: [NativeCadFormat; 2] = [Self::Creo, Self::SolidWorks];

    /// The registered file filter patterns, `;`-separated.
    #[must_use]
    pub const fn file_filter_extensions(self) -> &'static str {
        match self {
            Self::Creo => "*.prt;*.asm;*.g;*.neu",
            Self::SolidWorks => "*.prt;*.sldprt;*.asm;*.sldasm",
        }
    }

    /// The patterns shown in the file dialog's filter group: Creo's carry the revision
    /// suffix of versioned file names (`part.prt.3`).
    #[must_use]
    pub const fn file_dialog_patterns(self) -> &'static str {
        match self {
            Self::Creo => "*.prt* *.asm* *.g *.neu*",
            Self::SolidWorks => "*.prt *.sldprt *.asm *.sldasm",
        }
    }

    /// Opening is supported.
    #[must_use]
    pub const fn supports_import(self) -> bool {
        true
    }

    /// Writing is not.
    #[must_use]
    pub const fn supports_export(self) -> bool {
        false
    }

    /// Whether the geometry reader is part of this build: it is not, for either format.
    #[must_use]
    pub const fn reader_available(self) -> bool {
        false
    }

    /// The formats whose registered patterns match a file name (compared without regard
    /// to case). A `.prt` or `.asm` file matches both: which reader takes it is decided
    /// by the reader sniffing the content, not by the name.
    #[must_use]
    pub fn candidates(path: &Path) -> Vec<Self> {
        let Some(name) = path.file_name().map(|n| n.to_string_lossy().to_lowercase()) else {
            return Vec::new();
        };
        Self::ALL
            .into_iter()
            .filter(|f| {
                f.file_filter_extensions()
                    .split(';')
                    .any(|pat| pat.strip_prefix('*').is_some_and(|ext| name.ends_with(ext)))
            })
            .collect()
    }

    /// The SolidWorks reader's options; `None` for Creo, whose reader takes its defaults.
    #[must_use]
    pub const fn solidworks_options(self) -> Option<SolidWorksReaderOptions> {
        match self {
            Self::Creo => None,
            Self::SolidWorks => Some(SolidWorksReaderOptions {
                produce_file_for_component: true,
                use_legacy_toolkit: false,
                enable_anycad_jump_translation: true,
            }),
        }
    }
}

/// The design-side options of an open: a linked import, not wrapped for insertion, free
/// curves and points in a sketch; an incremental re-import when the target already links
/// to a file.
#[must_use]
pub fn consumer_options(reimport: bool) -> NeutronConsumerOptions {
    NeutronConsumerOptions {
        is_anycad_import: true,
        insert_import: false,
        is_incremental_reimport: reimport,
        want_wireframe_sketch: true,
        ..NeutronConsumerOptions::default()
    }
}

/// The value written to [`ASSOCIATE_EXTERNAL_FILE_PATH`]: the file name of the source
/// path with `/` as separator. A path that ends in separators after a name gives `.`; a
/// path that is only a root gives that root.
#[must_use]
pub fn associated_file_value(path: &str) -> String {
    let is_sep = |c: char| c == '/' || c == '\\';
    let chars: Vec<char> = path.chars().collect();
    let root_end = root_name_end(&chars);
    let mut end = chars.len();
    if end > root_end && is_sep(chars[end - 1]) {
        while end > root_end && is_sep(chars[end - 1]) {
            end -= 1;
        }
        if end == root_end {
            // Only a root: its directory separator.
            return generic(&chars[root_end..=root_end]);
        }
        return ".".to_owned();
    }
    let mut start = end;
    while start > root_end && !is_sep(chars[start - 1]) {
        start -= 1;
    }
    generic(&chars[start..end])
}

/// The end of a path's root name (`C:` or `//server`), 0 when there is none.
fn root_name_end(chars: &[char]) -> usize {
    let is_sep = |c: char| c == '/' || c == '\\';
    if chars.len() >= 2 && chars[1] == ':' && chars[0].is_ascii_alphabetic() {
        return 2;
    }
    if chars.len() > 2 && is_sep(chars[0]) && is_sep(chars[1]) && !is_sep(chars[2]) {
        let mut i = 2;
        while i < chars.len() && !is_sep(chars[i]) {
            i += 1;
        }
        return i;
    }
    0
}

/// Text with `\` written as `/`.
fn generic(chars: &[char]) -> String {
    chars
        .iter()
        .map(|&c| if c == '\\' { '/' } else { c })
        .collect()
}

/// The result of an open.
#[derive(Debug)]
pub struct NativeCadOpen {
    /// The opened design.
    pub design: LocalDesign,
    /// The value to set on the target component's [`ASSOCIATE_EXTERNAL_FILE_PATH`]
    /// attribute; `None` after an incremental re-import (the attribute is left as is).
    pub associate: Option<String>,
}

/// Opens a native CAD file with `reader`, the format's geometry reader. `linked` is the
/// target component's current [`ASSOCIATE_EXTERNAL_FILE_PATH`] value, if any.
///
/// # Errors
/// A path no reader is registered for; a failed translation.
pub fn open_native_cad(
    path: &Path,
    format: NativeCadFormat,
    reader: &mut dyn Producer,
    linked: Option<&str>,
) -> Result<NativeCadOpen> {
    if !NativeCadFormat::candidates(path).contains(&format) {
        return Err(TranslatorError::file(
            FileErrorCode::UnsupportedSuffix,
            path.display().to_string(),
        ));
    }
    let reimport = linked.is_some();
    let mut consumer = NeutronConsumer::new(consumer_options(reimport));
    let mut p = TranslationProcessor::new(
        HostProductInfo::new(HOST_PRODUCT),
        reader,
        &mut consumer,
        ProcessorOptions::default(),
    );
    p.disable_multi_thread(true);
    if !p.process() {
        let detail = p
            .events()
            .iter()
            .map(|e| e.message.as_str())
            .find(|m| !m.is_empty())
            .unwrap_or("the translation failed")
            .to_owned();
        return Err(TranslatorError::failed(detail));
    }
    drop(p);
    let design = consumer
        .take_design()
        .ok_or_else(|| TranslatorError::failed("the file gave no design"))?;
    Ok(NativeCadOpen {
        design,
        associate: (!reimport).then(|| associated_file_value(&path.to_string_lossy())),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atf::model::Universe;
    use crate::atf::processor::EventManager;

    struct Once(Option<Universe>);
    impl Producer for Once {
        fn load_universe(&mut self, _: &mut EventManager) -> Result<Universe> {
            self.0
                .take()
                .ok_or_else(|| TranslatorError::failed("nothing to read"))
        }
    }

    #[test]
    fn registration() {
        for f in NativeCadFormat::ALL {
            assert!(f.supports_import() && !f.supports_export());
            assert!(!f.reader_available());
        }
        assert_eq!(
            NativeCadFormat::candidates(Path::new("dir/Part.SLDPRT")),
            [NativeCadFormat::SolidWorks]
        );
        assert_eq!(
            NativeCadFormat::candidates(Path::new("a.prt")),
            [NativeCadFormat::Creo, NativeCadFormat::SolidWorks]
        );
        assert_eq!(
            NativeCadFormat::candidates(Path::new("a.neu")),
            [NativeCadFormat::Creo]
        );
        assert!(NativeCadFormat::candidates(Path::new("a.step")).is_empty());
        assert!(NativeCadFormat::Creo.solidworks_options().is_none());
        let o = NativeCadFormat::SolidWorks.solidworks_options().unwrap();
        assert!(o.produce_file_for_component && !o.use_legacy_toolkit);
        assert!(o.enable_anycad_jump_translation);
    }

    #[test]
    fn design_side_options() {
        let o = consumer_options(false);
        assert!(o.is_anycad_import && !o.insert_import && o.want_wireframe_sketch);
        assert!(!o.is_incremental_reimport);
        assert!(consumer_options(true).is_incremental_reimport);
    }

    #[test]
    fn link_value_is_the_generic_file_name() {
        assert_eq!(
            associated_file_value("C:\\work\\bracket.sldprt"),
            "bracket.sldprt"
        );
        assert_eq!(associated_file_value("/data/x/a.prt.3"), "a.prt.3");
        assert_eq!(associated_file_value("a.prt"), "a.prt");
        assert_eq!(associated_file_value("C:/work/dir/"), ".");
        assert_eq!(associated_file_value("C:\\"), "/");
        assert_eq!(associated_file_value("/"), "/");
        assert_eq!(associated_file_value("C:"), "");
        assert_eq!(associated_file_value("//server/share.prt"), "share.prt");
    }

    #[test]
    fn open_links_unless_reimporting() {
        let path = Path::new("bracket.sldprt");
        let mut reader = Once(Some(Universe::new("bracket", None, false)));
        let r = open_native_cad(path, NativeCadFormat::SolidWorks, &mut reader, None).unwrap();
        assert_eq!(r.associate.as_deref(), Some("bracket.sldprt"));
        let mut reader = Once(Some(Universe::new("bracket", None, false)));
        let r = open_native_cad(
            path,
            NativeCadFormat::SolidWorks,
            &mut reader,
            Some("bracket.sldprt"),
        )
        .unwrap();
        assert!(r.associate.is_none());
        // A failed read; a name the format is not registered for.
        let mut empty = Once(None);
        assert!(open_native_cad(path, NativeCadFormat::SolidWorks, &mut empty, None).is_err());
        let mut reader = Once(Some(Universe::new("x", None, false)));
        let e = open_native_cad(path, NativeCadFormat::Creo, &mut reader, None).unwrap_err();
        assert_eq!(
            e.kind,
            crate::ErrorKind::File(FileErrorCode::UnsupportedSuffix)
        );
    }
}
