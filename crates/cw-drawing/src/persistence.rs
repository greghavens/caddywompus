//! Drawing and template files (`.f2d`, `.f2t`) in caddywompus's own format: a ZIP archive
//! with one JSON member describing the whole document (settings, sheets with views and
//! annotations, title-block and sketch-symbol definitions) and the embedded image files.
//!
//! View geometry is stored as computed, so a drawing opens without its design. The design
//! is bound again with [`Drawing::rebind_model_reference`]; a design that changed since the
//! drawing was saved is picked up by [`Drawing::update_all_references`].

use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::datafile::DataFile;
use crate::drawing::{Drawing, ModelReference, ModelSourceKey, Sheet, SheetId};
use crate::error::{DrawingError, DrawingResult};
use crate::model::ModelRef;
use crate::settings::DocumentSettings;
use crate::title_block::TitleBlockDefinition;

/// Name of the JSON member.
pub const DOCUMENT_MEMBER: &str = "drawing.json";
/// Format tag written into every file.
pub const FORMAT_TAG: &str = "caddywompus-drawing";
/// Current format version.
pub const FORMAT_VERSION: u32 = 1;

/// What a file holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum FileKind {
    /// A drawing (`.f2d`).
    Drawing,
    /// A template (`.f2t`).
    Template,
}

#[derive(Debug, Serialize, Deserialize)]
struct ModelInfo {
    name: String,
    #[serde(
        default,
        rename = "source_identity",
        skip_serializing_if = "Option::is_none"
    )]
    source_key: Option<ModelSourceKey>,
    configuration: Option<String>,
    revision: u64,
}

#[derive(Debug, Serialize, Deserialize)]
struct DrawingFile {
    format: String,
    version: u32,
    kind: FileKind,
    name: String,
    settings: DocumentSettings,
    sheets: Vec<Sheet>,
    active: SheetId,
    title_blocks: Vec<TitleBlockDefinition>,
    sketch_symbols: Vec<crate::sketch::SketchSymbol>,
    #[serde(default)]
    sketch_counter: u64,
    #[serde(default)]
    author: String,
    #[serde(default)]
    created: Option<i64>,
    #[serde(default)]
    modified: Option<i64>,
    #[serde(default)]
    automation: crate::preferences::AutomationPreferences,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    presentation: Vec<crate::model::PresentationPose>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    added_scales: Vec<(String, f64)>,
    model: Option<ModelInfo>,
    next_id: u64,
}

fn io_error(what: &str) -> DrawingError {
    DrawingError::bad_call(format!("the drawing file could not be {what}"))
}

impl Drawing {
    /// The document as file bytes.
    pub fn to_bytes(&self, kind: FileKind) -> DrawingResult<Vec<u8>> {
        let file = DrawingFile {
            format: FORMAT_TAG.to_string(),
            version: FORMAT_VERSION,
            kind,
            name: self.name.clone(),
            settings: self.settings.clone(),
            sheets: self.sheets.clone(),
            active: self.active,
            title_blocks: self.title_blocks.clone(),
            sketch_symbols: self.sketch_symbols.clone(),
            sketch_counter: self.sketch_counter,
            author: self.author.clone(),
            created: self.created,
            modified: self.modified,
            automation: self.automation.clone(),
            presentation: self.presentation.clone(),
            added_scales: self.added_scales.clone(),
            model: self
                .reference
                .as_ref()
                .map(|r| ModelInfo {
                    name: self
                        .model_link
                        .as_ref()
                        .map_or_else(|| r.model.name(), |(_, name)| name.clone()),
                    source_key: self.model_source_key().cloned(),
                    configuration: r.configuration.clone(),
                    revision: r.revision,
                })
                .or_else(|| {
                    self.stored_model
                        .as_ref()
                        .map(|(name, configuration, revision)| ModelInfo {
                            name: name.clone(),
                            source_key: self.model_source_key().cloned(),
                            configuration: configuration.clone(),
                            revision: *revision,
                        })
                }),
            next_id: self.next_id,
        };
        let json = serde_json::to_vec_pretty(&file).map_err(|_| io_error("written"))?;
        let mut builder = cw_zip::ArchiveBuilder::new();
        builder
            .add_file(DOCUMENT_MEMBER, &json)
            .map_err(|_| io_error("written"))?;
        builder
            .to_vec(cw_zip::WriterOptions::default())
            .map_err(|_| io_error("written"))
    }

    /// Reads a document from file bytes.
    pub fn from_bytes(bytes: &[u8]) -> DrawingResult<(Drawing, FileKind)> {
        let archive = cw_zip::ZipArchive::new(bytes).map_err(|_| io_error("read"))?;
        let entry = archive
            .by_name(DOCUMENT_MEMBER)
            .ok_or_else(|| io_error("read"))?;
        let data = archive.read(entry).map_err(|_| io_error("read"))?;
        let file: DrawingFile = serde_json::from_slice(&data).map_err(|_| io_error("read"))?;
        if file.format != FORMAT_TAG || file.version > FORMAT_VERSION {
            return Err(io_error("read"));
        }
        let mut d = Drawing::new(file.settings.standard(), file.settings.units());
        d.name = file.name;
        d.settings = file.settings;
        d.sheets = file.sheets;
        for v in d.sheets.iter_mut().flat_map(|s| s.content.views.iter_mut()) {
            v.adopt_legacy_breaks();
        }
        // no design is bound yet: each view keeps its geometry as opened to draw again from
        for v in d.sheets.iter_mut().flat_map(|s| s.content.views.iter_mut()) {
            v.opened = Some(Box::new(crate::view::OpenedGeometry::of(v)));
        }
        d.active = file.active;
        d.title_blocks = file.title_blocks;
        d.sketch_symbols = file.sketch_symbols;
        d.sketch_counter = file.sketch_counter;
        d.author = file.author;
        d.created = file.created;
        d.modified = file.modified;
        d.automation = file.automation;
        d.next_id = file.next_id;
        d.presentation = file.presentation;
        d.added_scales = file.added_scales;
        if let Some(m) = file.model {
            d.model_link = m.source_key.map(|key| (key, m.name.clone()));
            d.stored_model = Some((m.name, m.configuration, m.revision));
        }
        if d.sheets.is_empty() || d.sheet(d.active).is_err() {
            return Err(io_error("read"));
        }
        Ok((d, file.kind))
    }

    /// Saves to a path; a `.f2t` extension writes a template. The modified date becomes
    /// the time of saving.
    pub fn save(&mut self, path: &Path) -> DrawingResult<()> {
        self.modified = crate::drawing::now_seconds();
        let kind = if path.extension().is_some_and(|e| e == "f2t") {
            FileKind::Template
        } else {
            FileKind::Drawing
        };
        let bytes = self.to_bytes(kind)?;
        std::fs::write(path, bytes).map_err(|_| io_error("written"))
    }

    /// Opens a drawing or template file.
    pub fn open(path: &Path) -> DrawingResult<(Drawing, FileKind)> {
        let bytes = std::fs::read(path).map_err(|_| io_error("read"))?;
        Self::from_bytes(&bytes)
    }

    /// The local host's persistent identifier for the referenced model.
    #[must_use]
    pub fn model_source_key(&self) -> Option<&ModelSourceKey> {
        self.model_link.as_ref().map(|(key, _)| key)
    }

    /// The latest source label, including a rename since projection.
    #[must_use]
    pub fn model_source_name(&self) -> Option<&str> {
        self.model_link.as_ref().map(|(_, name)| name.as_str())
    }

    /// Record the source after creation or Save As without changing view geometry
    /// or advancing the revision that was last projected.
    pub fn set_model_source(&mut self, key: &ModelSourceKey, name: &str) {
        self.model_link = Some((key.to_owned(), name.to_owned()));
        if let Some((stored, _, _)) = &mut self.stored_model {
            name.clone_into(stored);
        }
    }

    /// The design name, configuration and revision recorded in an opened file.
    #[must_use]
    pub fn stored_model(&self) -> Option<&(String, Option<String>, u64)> {
        self.stored_model.as_ref()
    }

    /// Binds the design of an opened drawing without recomputing its views. When the
    /// design's revision differs from the saved one,
    /// [`update_all_references`](Self::update_all_references) recomputes them.
    pub fn rebind_model_reference(&mut self, model: ModelRef) {
        let (configuration, revision) = if let Some(current) = &self.reference {
            (current.configuration.clone(), current.revision)
        } else if let Some((_, c, r)) = &self.stored_model {
            (c.clone(), *r)
        } else {
            (None, model.revision())
        };
        let current = model.revision() == revision;
        self.reference = Some(ModelReference {
            model,
            configuration,
            revision,
        });
        if current {
            self.restore_missing_shading();
        }
    }
}

/// Opens a local source file (title-block and sketch-symbol imports). The file must exist
/// and be a drawing file of the expected extension.
pub fn open_source_file(file: &DataFile, expected_extension: &str) -> DrawingResult<Drawing> {
    if file.file_extension() != expected_extension || !file.path().is_file() {
        return Err(DrawingError::bad_call(
            "the source file could not be resolved",
        ));
    }
    Drawing::open(file.path())
        .map(|(d, _)| d)
        .map_err(|_| DrawingError::bad_call("the source file could not be read"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::SheetInput;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes, SheetSizes};

    #[test]
    fn resaving_with_a_closed_design_keeps_the_reference() {
        let mut drawing = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let source = crate::model::StaticModel::new("Bracket").into_ref();
        drawing.set_model_reference(source, Some("Heavy".into()));
        let mut expected = None;
        for _ in 0..2 {
            let bytes = drawing.to_bytes(FileKind::Drawing).unwrap();
            drawing = Drawing::from_bytes(&bytes).unwrap().0;
            let info = drawing.stored_model().unwrap();
            assert_eq!(info.0, "Bracket");
            assert_eq!(info.1.as_deref(), Some("Heavy"));
            if let Some(revision) = expected {
                assert_eq!(info.2, revision);
            }
            expected = Some(info.2);
        }
    }

    #[test]
    fn the_annotation_format_option_is_saved_and_defaults_from_the_standard() {
        let mut drawing = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        assert_eq!(drawing.document_settings().annotation_format(), "ISO");
        // an unset option is not written, so it keeps following the standard
        let bytes = drawing.to_bytes(FileKind::Drawing).unwrap();
        let back = Drawing::from_bytes(&bytes).unwrap().0;
        assert_eq!(back.document_settings().annotation_format(), "ISO");
        // a set option is saved as given
        drawing
            .document_settings_mut()
            .set_annotation_format("ANSI");
        let bytes = drawing.to_bytes(FileKind::Drawing).unwrap();
        let back = Drawing::from_bytes(&bytes).unwrap().0;
        assert_eq!(back.document_settings().annotation_format(), "ANSI");
        assert_eq!(back.standard(), DrawingStandardTypes::Iso);
    }

    #[test]
    fn round_trip_keeps_sheets_settings_and_title_blocks() {
        let mut d = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let b = d
            .add_sheet(&SheetInput {
                name: "Details".into(),
            })
            .unwrap();
        d.set_sheet_size(b, SheetSizes::DAsme).unwrap();
        d.document_settings_mut()
            .border
            .set_line_width(0.5)
            .unwrap();
        let mut input = d.create_title_block_input();
        input.origin_title_block = "ANSI_TITLEBLOCK".into();
        input.name = "Shop".into();
        d.add_title_block(&input).unwrap();
        let bytes = d.to_bytes(FileKind::Drawing).unwrap();
        let (back, kind) = Drawing::from_bytes(&bytes).unwrap();
        assert_eq!(kind, FileKind::Drawing);
        assert_eq!(back.sheet_count(), 2);
        assert_eq!(back.active_sheet(), b);
        assert_eq!(back.sheet(b).unwrap().sheet_size(), SheetSizes::DAsme);
        assert_eq!(back.document_settings().border.line_width(), 0.5);
        assert!(back.title_block_by_name("shop").unwrap().is_some());
        assert_eq!(back.standard(), DrawingStandardTypes::Asme);
        // Ids continue after the saved ones.
        let mut back = back;
        let c = back.add_sheet(&SheetInput::default()).unwrap();
        assert!(c.0 > b.0);
        assert!(Drawing::from_bytes(b"not a zip").is_err());
    }

    #[test]
    fn source_files_must_exist_with_the_right_extension() {
        let dir = std::env::temp_dir().join(format!("cw-drawing-src-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("shop.f2t");
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let mut input = d.create_title_block_input();
        input.origin_title_block = "ISO_TITLEBLOCK".into();
        input.name = "Shop".into();
        d.add_title_block(&input).unwrap();
        d.save(&path).unwrap();
        assert!(open_source_file(&DataFile::new(&path), "f2d").is_err());
        assert!(open_source_file(&DataFile::new(dir.join("missing.f2t")), "f2t").is_err());
        let t = open_source_file(&DataFile::new(&path), "f2t").unwrap();
        assert!(t.title_block_by_name("Shop").unwrap().is_some());
        // Import into another ISO drawing.
        let mut target = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let mut imp = target.create_title_block_input();
        imp.source = crate::enums::TitleBlockSourceTypes::Reference;
        imp.reference_template_data_file = Some(DataFile::new(&path));
        assert_eq!(target.add_title_block(&imp).unwrap(), "Shop");
        // A second import collides: nothing imported.
        assert!(target.add_title_block(&imp).is_err());
        assert_eq!(target.title_block_count(), 2);
        // Another standard: nothing compatible.
        let mut asme = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        assert!(asme.add_title_block(&imp).is_err());
        imp.origin_title_block = "Shop".into();
        assert!(
            asme.add_title_block(&imp)
                .unwrap_err()
                .message()
                .contains("standard")
        );
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn round_trip_keeps_annotations_tables_symbols_and_images() {
        use crate::model::{ModelBody, StaticModel};
        use crate::view::DrawingPoint;
        use cw_math::Point2;
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let model = StaticModel::new("P").with_body(ModelBody::new(
            "b",
            "c",
            crate::test_support::block(4.0, 2.0, 1.0),
        ));
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(150.0, 150.0)));
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        let mut ad = d.create_auto_dimension_input(s).unwrap();
        ad.set_view(Some(v)).unwrap();
        d.auto_dimension(s, Some(&ad)).unwrap();
        d.auto_break(s, Some(&[Some(v)])).unwrap();
        let mut ct = d.create_custom_table_input();
        ct.row_count = 1;
        ct.column_count = 1;
        let t = d.add_custom_table(s, Some(&ct)).unwrap();
        d.set_custom_table_cell(t, 0, 0, "kept").unwrap();
        let mut di = d.create_datum_identifier_input();
        di.base
            .set_view_curve(Some(d.view_curve_item(v, 0).unwrap()))
            .unwrap();
        let pts = [
            Some(DrawingPoint::create(Point2::new(100.0, 100.0))),
            Some(DrawingPoint::create(Point2::new(110.0, 110.0))),
        ];
        di.base.set_leader_points(Some(&pts)).unwrap();
        di.base
            .set_placement_point(Some(DrawingPoint::create(Point2::new(120.0, 120.0))))
            .unwrap();
        d.add_datum_identifier(s, Some(&di)).unwrap();
        let dir = std::env::temp_dir().join(format!("cw-drawing-rt-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let png = dir.join("i.png");
        std::fs::write(&png, crate::image::tests::tiny_png()).unwrap();
        let mut ii = d.create_image_insert_input();
        ii.set_image_file_path(png.to_str());
        d.insert_image(s, Some(&ii)).unwrap();
        let bytes = d.to_bytes(FileKind::Drawing).unwrap();
        let (back, _) = Drawing::from_bytes(&bytes).unwrap();
        let a = &d.sheet(s).unwrap().content;
        let b = &back.sheet(s).unwrap().content;
        assert_eq!(a.dimensions().len(), b.dimensions().len());
        assert_eq!(a.tables(), b.tables());
        assert_eq!(a.symbols(), b.symbols());
        assert_eq!(a.images, b.images);
        assert_eq!(a.views()[0].breaks(), b.views()[0].breaks());
        assert_eq!(back.custom_table_cell(t, 0, 0), "kept");
        std::fs::remove_dir_all(&dir).ok();
    }
}
