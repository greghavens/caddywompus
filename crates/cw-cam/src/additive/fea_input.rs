//! The Additive FEA operation input (`AdditiveFEAOperationInput`) and the solver files of an
//! Additive FEA operation (`AdditiveFEAOperation`).
//!
//! Applying a deck turns its cards into solver input text. A thermal deck makes one thermal
//! pass, a mechanical deck one mechanical pass, and a thermo-mechanical deck a thermal pass
//! (kept internally as the dependent thermal study) followed by a mechanical pass whose text
//! becomes the input's text. Solver files added through
//! [`FeaOperationInput::add_solver_file_content`] are written into the working directory at
//! once.

use std::path::{Path, PathBuf};

use super::fea::{DeckBuilder, format_f};
use crate::error::{CamError, CamResult};
use crate::extended_enums::{AdditiveFEAAnalysisType, AdditiveFEAGenerationType};

/// First line of every generated deck.
const HEADER: &str = "# This is a comment\n";
/// Stem of the thermal study file.
const THERMAL_STEM: &str = "pan_thermal";
/// Stem of the mechanical study file.
const MECHANICAL_STEM: &str = "pan_mechanical";

/// Decodes base64 text the way the solver-file writer does.
///
/// The input is read in groups of four characters from `A-Z a-z 0-9 + /`; any other
/// character (whitespace included) or a length that is not a multiple of four makes the input
/// invalid, and invalid input decodes to nothing. `xx==` yields one byte and `xxx=` two; a
/// padded group ends decoding and whatever follows it is ignored. Leftover padding bits are
/// not checked. Returns the bytes and whether the input was valid.
#[must_use]
pub fn decode_base64(text: &str) -> (Vec<u8>, bool) {
    fn sextet(c: u8) -> Option<u32> {
        match c {
            b'A'..=b'Z' => Some(u32::from(c - b'A')),
            b'a'..=b'z' => Some(u32::from(c - b'a') + 26),
            b'0'..=b'9' => Some(u32::from(c - b'0') + 52),
            b'+' => Some(62),
            b'/' => Some(63),
            _ => None,
        }
    }
    let bytes = text.as_bytes();
    if !bytes.len().is_multiple_of(4) {
        return (Vec::new(), false);
    }
    let mut out = Vec::with_capacity(bytes.len() / 4 * 3);
    for g in bytes.as_chunks::<4>().0 {
        let (Some(c0), Some(c1)) = (sextet(g[0]), sextet(g[1])) else {
            return (Vec::new(), false);
        };
        match (sextet(g[2]), sextet(g[3]), g[2], g[3]) {
            (Some(c2), Some(c3), _, _) => {
                let v = (((c0 << 6 | c1) << 6 | c2) << 6) | c3;
                out.extend_from_slice(&[(v >> 16) as u8, (v >> 8) as u8, v as u8]);
            }
            (None, None, b'=', b'=') => {
                out.push(((c0 << 6 | c1) >> 4) as u8);
                return (out, true);
            }
            (Some(c2), None, _, b'=') => {
                let v = (c0 << 6 | c1) << 6 | c2;
                out.extend_from_slice(&[(v >> 10) as u8, (v >> 2) as u8]);
                return (out, true);
            }
            _ => return (Vec::new(), false),
        }
    }
    (out, true)
}

/// Encodes bytes as standard base64 with `=` padding.
#[must_use]
pub fn encode_base64(bytes: &[u8]) -> String {
    const ALPHABET: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        let b = [
            chunk[0],
            chunk.get(1).copied().unwrap_or(0),
            chunk.get(2).copied().unwrap_or(0),
        ];
        let v = u32::from(b[0]) << 16 | u32::from(b[1]) << 8 | u32::from(b[2]);
        for i in 0..4 {
            if i <= chunk.len() {
                out.push(ALPHABET[(v >> (18 - 6 * i) & 63) as usize] as char);
            } else {
                out.push('=');
            }
        }
    }
    out
}

/// The input of a new Additive FEA operation (`AdditiveFEAOperationInput`).
#[derive(Clone, Debug)]
pub struct FeaOperationInput {
    analysis_type: i32,
    generation_type: i32,
    text: String,
    thermal_text: Option<String>,
    study_file_name: String,
    dependent_thermal_study: Option<String>,
    work_directory: PathBuf,
    deck_applied: bool,
}

impl FeaOperationInput {
    /// A new input: thermal analysis, full-result generation, no text, study file
    /// `pan_thermal.in`, and a fresh working directory `<temp>/<guid>/<guid>` (one GUID used
    /// twice) that is created only when a solver file is written.
    #[must_use]
    pub fn new() -> Self {
        let guid = uuid::Uuid::new_v4().to_string();
        FeaOperationInput::with_work_directory(std::env::temp_dir().join(&guid).join(&guid))
    }

    /// A new input with the given solver working directory.
    #[must_use]
    pub fn with_work_directory(work_directory: PathBuf) -> Self {
        FeaOperationInput {
            analysis_type: AdditiveFEAAnalysisType::Thermal.value(),
            generation_type: AdditiveFEAGenerationType::Result.value(),
            text: String::new(),
            thermal_text: None,
            study_file_name: format!("{THERMAL_STEM}.in"),
            dependent_thermal_study: None,
            work_directory,
            deck_applied: false,
        }
    }

    /// The analysis type of the last applied deck (thermal before any).
    #[must_use]
    pub fn analysis_type(&self) -> i32 {
        self.analysis_type
    }

    /// The text generated by the last [`FeaOperationInput::apply_deck`], `""` before it.
    #[must_use]
    pub fn text(&self) -> &str {
        &self.text
    }

    /// The thermal-pass text of a thermo-mechanical deck (kept internally; never the input's
    /// text).
    #[must_use]
    pub fn thermal_text(&self) -> Option<&str> {
        self.thermal_text.as_deref()
    }

    /// The study file name: `pan_thermal.in`, or `pan_mechanical.in` once a mechanical or
    /// thermo-mechanical deck was applied.
    #[must_use]
    pub fn study_file_name(&self) -> &str {
        &self.study_file_name
    }

    /// The thermal study a thermo-mechanical deck's mechanical pass depends on.
    #[must_use]
    pub fn dependent_thermal_study(&self) -> Option<&str> {
        self.dependent_thermal_study.as_deref()
    }

    /// Run a separately authored thermal study before this mechanical study.
    /// Snapshot its deck. Both passes use the mechanical input's working directory.
    pub fn link_dependent_thermal_input(&mut self, thermal: &Self) -> CamResult<()> {
        if !self.deck_applied
            || !thermal.deck_applied
            || self.analysis_type != AdditiveFEAAnalysisType::Mechanical.value()
            || thermal.analysis_type != AdditiveFEAAnalysisType::Thermal.value()
            || thermal.generation_type != AdditiveFEAGenerationType::Result.value()
        {
            return Err(CamError::bad_call(
                "expected mechanical and thermal studies",
            ));
        }
        self.thermal_text = Some(thermal.text.clone());
        self.dependent_thermal_study = Some(thermal.study_file_name.clone());
        Ok(())
    }

    /// The solver working directory.
    #[must_use]
    pub fn work_directory(&self) -> &Path {
        &self.work_directory
    }

    /// The study file name as the API exposes it (`internalStudyName`): a preview member.
    ///
    /// # Errors
    /// Always code 5.
    pub fn internal_study_name(&self) -> CamResult<String> {
        Err(CamError::not_implemented(
            "internalStudyName is a preview member",
        ))
    }

    /// The working directory as the API exposes it (`workDirectory`): a preview member.
    ///
    /// # Errors
    /// Always code 5.
    pub fn work_directory_name(&self) -> CamResult<String> {
        Err(CamError::not_implemented(
            "workDirectory is a preview member",
        ))
    }

    /// What generation produces (`generationType`).
    #[must_use]
    pub fn generation_type(&self) -> i32 {
        self.generation_type
    }

    /// Sets what generation produces. Any value is stored.
    ///
    /// # Errors
    /// Code 3 for PRM generation once a deck was applied.
    pub fn set_generation_type(&mut self, value: i32) -> CamResult<()> {
        if self.deck_applied && value == AdditiveFEAGenerationType::PRM.value() {
            return Err(CamError::bad_call(
                "PRM generation cannot be chosen after a deck was applied",
            ));
        }
        self.generation_type = value;
        Ok(())
    }

    /// Generates the solver text of the deck (`applyDeck`), replacing the previous text.
    /// `*END` is not added.
    ///
    /// # Errors
    /// Code 3 for a missing deck or a deck without cards.
    pub fn apply_deck(&mut self, deck: Option<&DeckBuilder>) -> CamResult<()> {
        let deck = deck.ok_or_else(|| CamError::bad_call("no deck to apply"))?;
        if deck.cards().is_empty() {
            return Err(CamError::bad_call("the deck has no cards"));
        }
        let analysis = deck.analysis_type();
        self.analysis_type = analysis;
        self.thermal_text = None;
        self.dependent_thermal_study = None;
        if analysis == AdditiveFEAAnalysisType::Thermal.value() {
            self.study_file_name = format!("{THERMAL_STEM}.in");
            self.text = self.generate(deck, false);
        } else {
            if analysis == AdditiveFEAAnalysisType::ThermoMechanical.value() {
                self.thermal_text = Some(self.generate(deck, false));
                self.dependent_thermal_study = Some(format!("{THERMAL_STEM}.in"));
            }
            self.study_file_name = format!("{MECHANICAL_STEM}.in");
            self.text = self.generate(deck, true);
        }
        self.deck_applied = true;
        Ok(())
    }

    fn generate(&self, deck: &DeckBuilder, mechanical: bool) -> String {
        let mut out = String::from(HEADER);
        if self.generation_type == AdditiveFEAGenerationType::PRM.value() {
            out.push_str("*GTAB\n\"prm-output.prm\"\n");
        }
        let relaxation = deck.mechanical_relaxation();
        for card in deck.cards() {
            let name = card.name();
            let mut value = card.string_value();
            match name.as_str() {
                "*ANTP" => value = if mechanical { "4" } else { "2" }.to_string(),
                "*RELA" if mechanical => {
                    if let Some((iterations, scaling)) = relaxation {
                        value = format!("{iterations}, {}", format_f(scaling));
                    }
                }
                _ => {}
            }
            out.push_str(&name);
            out.push('\n');
            if !value.is_empty() {
                out.push_str(&value);
                out.push('\n');
            }
            if mechanical && name == "*ANTP" {
                out.push_str("*DEPE\n\"");
                out.push_str(THERMAL_STEM);
                out.push_str("\"\n");
            }
        }
        out
    }

    /// Decodes base64 content and writes it at once to `<working directory>/<name>`,
    /// replacing an existing file. Invalid base64 writes an empty file; a file that cannot be
    /// opened is skipped without an error.
    ///
    /// # Errors
    /// Code 1 when the working directory cannot be created.
    pub fn add_solver_file_content(&self, dest_file_name: &str, base64: &str) -> CamResult<()> {
        let (bytes, _valid) = decode_base64(base64);
        std::fs::create_dir_all(&self.work_directory)
            .map_err(|e| CamError::unexpected(e.to_string()))?;
        let _ = std::fs::write(self.work_directory.join(dest_file_name), bytes);
        Ok(())
    }

    /// The operation's solver log (`logFileContents`): the study file with extension `.out`.
    #[must_use]
    pub fn log_file_contents(&self) -> String {
        self.read_with_extension("out")
    }

    /// The operation's signal file (`signalFileContents`): the study file with extension
    /// `.simsignal`, one JSON object per line.
    #[must_use]
    pub fn signal_file_contents(&self) -> String {
        self.read_with_extension("simsignal")
    }

    fn read_with_extension(&self, extension: &str) -> String {
        let path = self
            .work_directory
            .join(Path::new(&self.study_file_name).with_extension(extension));
        std::fs::read_to_string(path).unwrap_or_default()
    }
}

impl super::print_setting_doc::PrintSetting {
    /// Return the selected process parameter file or the embedded parameter data.
    /// Treat the payload as opaque solver input.
    pub fn base64_prm_data(&self) -> CamResult<String> {
        let missing = || CamError::bad_call("no process parameter data in the print setting");
        let bytes = if let Some(file) = &self.prm_file {
            std::fs::read(file).map_err(|e| CamError::unexpected(e.to_string()))?
        } else {
            let text = self
                .process_block
                .as_ref()
                .ok_or_else(missing)?
                .get("base64prmdata");
            let (data, valid) = decode_base64(text);
            if !valid {
                return Err(missing());
            }
            data
        };
        if bytes.is_empty() {
            return Err(missing());
        }
        Ok(encode_base64(&bytes))
    }
}

impl Default for FeaOperationInput {
    fn default() -> Self {
        FeaOperationInput::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorCode;
    use crate::extended_enums::AdditiveFEACard as C;

    fn scratch(tag: &str) -> PathBuf {
        std::env::temp_dir().join(format!("cw-cam-fea-{tag}-{}", std::process::id()))
    }

    #[test]
    fn base64_follows_the_writer_rules() {
        assert_eq!(decode_base64(""), (Vec::new(), true));
        assert_eq!(decode_base64("TWFu"), (b"Man".to_vec(), true));
        assert_eq!(decode_base64("TWE="), (b"Ma".to_vec(), true));
        assert_eq!(decode_base64("TQ=="), (b"M".to_vec(), true));
        // A padded group ends decoding.
        assert_eq!(decode_base64("TQ==TWFu"), (b"M".to_vec(), true));
        // Leftover padding bits are not checked.
        assert_eq!(decode_base64("TR=="), (b"M".to_vec(), true));
        for bad in ["TWF", "TW u", "TWFu\n", "=WFu", "T=Fu", "TW=u", "TWF\u{e9}"] {
            assert_eq!(decode_base64(bad), (Vec::new(), false), "{bad:?}");
        }
        for bytes in [&b""[..], b"M", b"Ma", b"Man", b"\x00\xff\x10\x80"] {
            assert_eq!(decode_base64(&encode_base64(bytes)), (bytes.to_vec(), true));
        }
        assert_eq!(encode_base64(b"Ma"), "TWE=");
    }

    fn deck(antp: &str) -> DeckBuilder {
        let b = DeckBuilder::create();
        b.append(Some(
            &b.create_string_card(C::TitleCard.value(), "t").unwrap(),
        ))
        .unwrap();
        b.append(Some(&b.create_generic_card("*ANTP", antp)))
            .unwrap();
        b.append(Some(&b.create_relaxation_card(3, 0.5))).unwrap();
        b.append(Some(&b.create_void_card(C::EndCard.value()).unwrap()))
            .unwrap();
        b
    }

    #[test]
    fn thermal_deck_makes_one_thermal_pass() {
        let mut i = FeaOperationInput::with_work_directory(scratch("t"));
        assert_eq!(i.text(), "");
        assert_eq!(i.generation_type(), 2);
        assert_eq!(i.study_file_name(), "pan_thermal.in");
        assert_eq!(i.apply_deck(None).unwrap_err().code, ErrorCode::BadApiCall);
        let empty = DeckBuilder::create();
        assert_eq!(
            i.apply_deck(Some(&empty)).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        i.apply_deck(Some(&deck("2"))).unwrap();
        assert_eq!(
            i.text(),
            "# This is a comment\n*TITL\nt\n*ANTP\n2\n*RELA\n3, 0.500000\n*END\n"
        );
        assert_eq!(i.study_file_name(), "pan_thermal.in");
        assert!(i.thermal_text().is_none());
    }

    #[test]
    fn mechanical_pass_rewrites_antp_and_relaxation() {
        let b = deck("4");
        let _ = b.create_mechanical_relaxation_card(1, 7, 0.25);
        let mut i = FeaOperationInput::with_work_directory(scratch("m"));
        i.apply_deck(Some(&b)).unwrap();
        assert_eq!(
            i.text(),
            "# This is a comment\n*TITL\nt\n*ANTP\n4\n*DEPE\n\"pan_thermal\"\n\
             *RELA\n7, 0.250000\n*END\n"
        );
        assert_eq!(i.study_file_name(), "pan_mechanical.in");
        assert!(i.dependent_thermal_study().is_none());
    }

    #[test]
    fn thermo_mechanical_deck_keeps_the_thermal_pass() {
        let b = deck("24");
        let _ = b.create_mechanical_relaxation_card(1, 7, 0.25);
        let mut i = FeaOperationInput::with_work_directory(scratch("tm"));
        i.set_generation_type(1).unwrap();
        i.apply_deck(Some(&b)).unwrap();
        assert_eq!(i.analysis_type(), 24);
        assert_eq!(
            i.thermal_text().unwrap(),
            "# This is a comment\n*GTAB\n\"prm-output.prm\"\n*TITL\nt\n*ANTP\n2\n\
             *RELA\n3, 0.500000\n*END\n"
        );
        assert!(
            i.text()
                .contains("*ANTP\n4\n*DEPE\n\"pan_thermal\"\n*RELA\n7, 0.250000\n")
        );
        assert_eq!(i.study_file_name(), "pan_mechanical.in");
        assert_eq!(i.dependent_thermal_study(), Some("pan_thermal.in"));
        // PRM cannot be chosen after a deck was applied; other types can.
        assert_eq!(
            i.set_generation_type(1).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        i.set_generation_type(0).unwrap();
        i.set_generation_type(77).unwrap();
        assert_eq!(i.generation_type(), 77);
        // A second apply replaces the text.
        i.apply_deck(Some(&deck("2"))).unwrap();
        assert!(i.thermal_text().is_none());
        assert_eq!(i.study_file_name(), "pan_thermal.in");
        assert!(i.text().ends_with("*ANTP\n2\n*RELA\n3, 0.500000\n*END\n"));
    }

    #[test]
    fn unrecognised_antp_values_are_written_for_the_pass() {
        let mut i = FeaOperationInput::with_work_directory(scratch("u"));
        i.apply_deck(Some(&deck("7"))).unwrap();
        assert_eq!(i.analysis_type(), 2);
        assert!(i.text().contains("*ANTP\n2\n*RELA\n3, 0.500000\n"));
    }

    #[test]
    fn preview_members_are_code_5() {
        let i = FeaOperationInput::new();
        assert_eq!(
            i.internal_study_name().unwrap_err().code,
            ErrorCode::NotImplemented
        );
        assert_eq!(
            i.work_directory_name().unwrap_err().code,
            ErrorCode::NotImplemented
        );
        let dir = i.work_directory();
        assert_eq!(dir.file_name(), dir.parent().unwrap().file_name());
        assert!(!dir.exists());
    }

    #[test]
    fn solver_files_are_written_at_once_and_read_back() {
        let dir = scratch("files");
        let i = FeaOperationInput::with_work_directory(dir.join("a").join("b"));
        assert_eq!(i.log_file_contents(), "");
        i.add_solver_file_content("x.prm", "TWFu").unwrap();
        assert_eq!(
            std::fs::read(i.work_directory().join("x.prm")).unwrap(),
            b"Man"
        );
        i.add_solver_file_content("x.prm", "TQ==").unwrap();
        assert_eq!(
            std::fs::read(i.work_directory().join("x.prm")).unwrap(),
            b"M"
        );
        i.add_solver_file_content("bad.prm", "!!!!").unwrap();
        assert!(
            std::fs::read(i.work_directory().join("bad.prm"))
                .unwrap()
                .is_empty()
        );
        std::fs::write(i.work_directory().join("pan_thermal.out"), "log").unwrap();
        std::fs::write(i.work_directory().join("pan_thermal.simsignal"), "{}\n").unwrap();
        assert_eq!(i.log_file_contents(), "log");
        assert_eq!(i.signal_file_contents(), "{}\n");
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn unwritable_working_directory_is_code_1() {
        let dir = scratch("blocked");
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("file");
        std::fs::write(&file, "").unwrap();
        let i = FeaOperationInput::with_work_directory(file.join("sub"));
        assert_eq!(
            i.add_solver_file_content("x", "TWFu").unwrap_err().code,
            ErrorCode::Unexpected
        );
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn linked_inputs_and_opaque_parameters() {
        let mut mech = FeaOperationInput::new();
        let mut thermal = FeaOperationInput::new();
        mech.apply_deck(Some(&deck("4"))).unwrap();
        assert!(mech.link_dependent_thermal_input(&thermal).is_err());
        thermal.apply_deck(Some(&deck("2"))).unwrap();
        mech.link_dependent_thermal_input(&thermal).unwrap();
        assert_eq!(mech.thermal_text(), Some(thermal.text()));
        assert_eq!(
            mech.dependent_thermal_study(),
            Some(thermal.study_file_name())
        );
        assert!(thermal.link_dependent_thermal_input(&mech).is_err());
        let xml = r#"<printsetting xmlns="http://example.org/xml/2019/printsetting"><name>Metal</name><technology>SLM</technology><SLM-Parameter><base64prmdata>AAEC</base64prmdata></SLM-Parameter></printsetting>"#;
        let mut setting =
            crate::additive::print_setting_doc::PrintSetting::from_xml(xml, None).unwrap();
        assert_eq!(setting.base64_prm_data().unwrap(), "AAEC");
        setting.process_block = None;
        assert!(setting.base64_prm_data().is_err());
    }
}
