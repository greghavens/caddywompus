//! Server and extension configuration, feature packs and data files
//! (GEN §22).
//!
//! §22.1: each add-in manifest (`*10.xml`) declares one native add-in
//! module (`DllName` + the extension), the add-in's `Identifier` and the
//! add-ins it needs loaded first (`NeededAddIns`); the host loads in a
//! dependency-respecting (topological) order and the order among
//! add-ins with no dependency between them is not specified by the
//! manifests. The Rust manifest loader keeps the literal attributes —
//! including the stray space in `AppName ="Simulation"` that several
//! files carry — rather than the flag summaries. `Sim360.xml` declares
//! the "Simulation" application, which needs `Fusion360`. The deployed
//! copies under `Applications/Simulation/**/*.xml` are the same set
//! minus five identifiers (30 manifests, plus `Sim360.xml`,
//! `SimFatigueMaterials.xml` and `material.json` = 33 files), and are
//! byte-identical (`cmp`) to their sources.
//!
//! §22.2: two feature packs — `simulation` (preview False, the
//! `new-sim-results-ui` feature with its private-preview flag and custom
//! visibility check, which turns on the new "Dora" results experience
//! for Linear Static Stress, Thermal and Thermal Stress) and
//! `sim-unlimited-extension` (preview not set, the
//! `sim-unlimited-extension-solve` entitlement; without it solving uses
//! per-use tokens or cloud credits). The entitlement pack describes
//! per-use versus subscription billing only; it does not fix the amount
//! a solve costs.
//!
//! §22.3: 54 fatigue-capable physical materials map to
//! `ProteinMaterialId`s running contiguously from `MaterialSim-200` to
//! `MaterialSim-253`, in file order.
//!
//! §22.4: the injection-molding default material is a single Moldflow-
//! style record ("Generic PP", supplier GENERIC, material id 16972,
//! grade code CM16972, crystalline) whose structure is a lossless
//! read/write contract: 131 Tcode records, dates stored as both text and
//! epoch milliseconds, values stored flat and row-major. The default
//! process settings come from tcodes 11002 (melt 493.15 K) and 11108
//! (mold 323.15 K).
//!
//! §22.5: the string tables (`StringTable/<locale>/<Module>.xml`) carry
//! the user-visible messages; a missing key or an empty translation
//! returns the caller's English default, a translation whose highest
//! placeholder number exceeds the default's is stale (warning logged,
//! English default used) and one whose highest placeholder is lower is
//! not caught. The 12 locale folders hold 388 Sim files in total; the
//! key set of a module is identical in every locale. The setup rules
//! stated by the messages are catalogued below.
//!
//! # Config loaders (§22)
//!
//! Each configuration file has a loader: the add-in manifests
//! ([`ManifestDoc::parse`], keeping the literal attributes including the
//! stray-space spelling), the dependency-respecting load order
//! ([`manifest_load_order`]), the application configuration
//! ([`AppConfig::parse`]), the feature packs ([`parse_feature_packs`]),
//! the fatigue materials ([`parse_fatigue_materials`]), the string tables
//! ([`StringTable::parse`] and [`StringTable::get_localized_string`], the
//! §22.5 lookup rules) and the injection-molding material document
//! ([`MaterialDoc`], read and written losslessly per §22.4).
//!
//! The string-table schema (`<Resource>` root, `<label>` children with
//! `commandName`/`devLabel`/`translation`, escaped-HTML markup) and the
//! material.json shape are fixed by §22.5/§22.4 and validated strictly.
//! The manifest, application, feature-pack and fatigue grammars are not
//! fixed beyond the attribute names the spec quotes; each loader
//! documents its fixture grammar and validates every fact the spec does
//! fix. The loaders parse file text; reading the files is the host's job.

use crate::error::{ErrorCode, SimError};
use std::collections::HashMap;

/// A malformed configuration file.
fn config_err(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::Unexpected, message)
}

/// One manifest row of the §22.1 table: the identifier, the flag
/// shorthand and the needed add-ins in declared load order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ManifestRow {
    /// The add-in `Identifier` (the module file is this plus `10` and the
    /// extension).
    pub identifier: &'static str,
    /// The flag shorthand from the table ("server", "UI, application
    /// add-in", …).
    pub flags: &'static str,
    /// The needed add-ins, in load order as declared (empty for
    /// `SimAPITests`).
    pub needed: &'static [&'static str],
}

/// The manifest flag names and their meanings (§22.1).
pub const MANIFEST_FLAGS: [(&str, &str); 7] = [
    ("IsCoreAddIn", "a core add-in"),
    ("IsUIAddIn", "has UI"),
    ("IsApplicationAddIn", "loaded with the application"),
    (
        "IsAppExtension",
        "an extension of the app named in AppName, here \"Simulation\"",
    ),
    ("IsServerAddIn", "a server add-in"),
    ("IsProducerAddIn", "a producer add-in"),
    ("IsTranslatorAddIn", "a translator add-in"),
];

/// The stray-space literal several manifest files carry (§22.1): the
/// loader keeps it rather than the summary.
pub const APP_NAME_ATTR_LITERAL: &str = "AppName =\"Simulation\"";

/// The application configuration file (§22.1).
pub const APP_CONFIG_FILE: &str = "Application/Configuration/Sim360.xml";

/// The application the configuration file declares (§22.1).
pub const SIM_APP_NAME: &str = "Simulation";

/// The add-in the Simulation application needs (§22.1).
pub const SIM_APP_NEEDS: [&str; 1] = ["Fusion360"];

/// `SimLMVProducer` flag facts (§22.1): it sets `IsServerAddIn="1"` and
/// `IsProducerAddIn="1"` and has no `AppName` and no `IsCoreAddIn`.
pub const LMV_PRODUCER_IS_SERVER_ADD_IN: bool = true;
pub const LMV_PRODUCER_IS_PRODUCER_ADD_IN: bool = true;
pub const LMV_PRODUCER_HAS_APP_NAME: bool = false;
pub const LMV_PRODUCER_IS_CORE_ADD_IN: bool = false;

/// `TypeScript_Sim` sets `IsCoreAddIn="1"` (§22.1).
pub const TYPESCRIPT_SIM_IS_CORE_ADD_IN: bool = true;

/// the common simulation layer asset-type registration (§22.1): it registers the asset
/// type `SimStudiesAssetType` (localized display name not reproduced;
/// base server `Neutron3DAssetType`, default doc type `FusionDocType`);
/// a `SimCaseAssetType` declaration is commented out.
pub const SIM_COMMON_ASSET_TYPE: &str = "SimStudiesAssetType";
pub const BASE_SERVER_ASSET_TYPE: &str = "Neutron3DAssetType";
pub const DEFAULT_DOC_TYPE: &str = "FusionDocType";
pub const COMMENTED_OUT_ASSET_TYPE: &str = "SimCaseAssetType";

/// the API layer extension attributes (§22.1).
pub const SIM_X_LAYER_APP_EXT_NAME: &str = "the API layer";
pub const SIM_X_LAYER_EXTENDED_APPS: &str = "Simulation";

/// `SimTranslator` facts (§22.1): file filter `*.simpkg` (with a
/// localized description string) with import and export supported, and
/// supported asset types `FusionAssetType`, `SimStudiesAssetType` and
/// `SimCaseAssetType`. The import/export is a file-format parity item
/// (U-26).
pub const SIM_TRANSLATOR_FILTER: &str = "*.simpkg";
pub const SIM_TRANSLATOR_IMPORT_SUPPORTED: bool = true;
pub const SIM_TRANSLATOR_EXPORT_SUPPORTED: bool = true;
pub const SIM_TRANSLATOR_ASSET_TYPES: [&str; 3] =
    ["FusionAssetType", "SimStudiesAssetType", "SimCaseAssetType"];

/// The identifiers the deployed copies omit (§22.1).
pub const DEPLOYED_EXCLUDED: [&str; 5] = [
    "SimTemplate",
    "SimTemplateUI",
    "SimLMVProducer",
    "SimTranslator",
    "TypeScript_Sim",
];

/// The deployed manifest count and the deployed total file count
/// (§22.1): 30 manifests, plus `Sim360.xml`, `SimFatigueMaterials.xml`
/// and `material.json` = 33 files, byte-identical (`cmp`) to their
/// sources.
pub const DEPLOYED_MANIFEST_COUNT: usize = 30;
pub const DEPLOYED_TOTAL_FILES: usize = 33;
pub const DEPLOYED_BYTE_IDENTICAL: bool = true;

/// One feature of a feature pack (§22.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Feature {
    /// The feature name.
    pub name: &'static str,
    /// The `Default` value (None when not set).
    pub default: Option<bool>,
    /// The `Preview` value (None when not set).
    pub preview: Option<bool>,
    /// The `FeatureFlag` value (None when not set).
    pub feature_flag: Option<&'static str>,
    /// The `CustomVisibilityCheck` value (None when not set).
    pub custom_visibility_check: Option<&'static str>,
}

/// One feature pack (§22.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FeaturePack {
    /// The pack name.
    pub name: &'static str,
    /// The pack `Preview` value (None when not set).
    pub preview: Option<bool>,
    /// The pack's features.
    pub features: &'static [Feature],
}

/// The two feature packs (§22.2). The `new-sim-results-ui` feature is
/// presumably the newer results viewer that the API requires for
/// `Study.showResults()` and `Study.safetyFactorThresholds`; whether the
/// flag alone decides availability for a given account and study is
/// unverified (diff-test with the feature toggled).
pub const FEATURE_PACKS: &[FeaturePack] = &[
    FeaturePack {
        name: "simulation",
        preview: Some(false),
        features: &[Feature {
            name: "new-sim-results-ui",
            default: Some(true),
            preview: Some(false),
            feature_flag: Some("sim-fea-results-on-dora-as-private-preview"),
            custom_visibility_check: Some("ResultsOnDoraFlagEnabled"),
        }],
    },
    FeaturePack {
        name: "sim-unlimited-extension",
        preview: None,
        features: &[Feature {
            name: "sim-unlimited-extension-solve",
            default: None,
            preview: Some(false),
            feature_flag: None,
            custom_visibility_check: None,
        }],
    },
];

/// One fatigue material mapping (§22.3): the physical material name and
/// its `ProteinMaterialId`.
pub type FatigueMaterial = (&'static str, &'static str);

/// The contiguous id range of the fatigue materials (§22.3): the ids run
/// contiguously from `MaterialSim-200` to `MaterialSim-253`, in file
/// order.
pub const FATIGUE_ID_FIRST: u32 = 200;
pub const FATIGUE_ID_LAST: u32 = 253;

/// One index row of the material.json Tcode table (§22.4): the Tcode
/// ids, the meaning and the value column as given in the spec index.
/// The JSON file itself is the authoritative fixture (order of records,
/// `Description`/`Labels`/`Units` text and every value must round-trip
/// byte-for-byte).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TcodeRow {
    /// The Tcode ids the row covers (ranges expanded).
    pub codes: &'static [u32],
    /// The meaning column.
    pub meaning: &'static str,
    /// The value column.
    pub values: &'static str,
}

/// The material.json root facts (§22.4).
pub const TSET_ID: u32 = 21000;
pub const TSET_SUB_ID: u32 = 16972;
pub const TSET_ROOT_TYPE: &str = "tset";
pub const TCODE_RECORD_TYPE: &str = "tcode";

/// The number of Tcode records in material.json (§22.4).
pub const TCODE_RECORD_COUNT: usize = 131;

/// The default material facts (§22.4): "Generic PP", a polypropylene
/// from supplier GENERIC, crystalline structure.
pub const DEFAULT_MATERIAL_NAME: &str = "Generic PP";
pub const DEFAULT_MATERIAL_CLASS: &str = "polypropylene";
pub const DEFAULT_MATERIAL_SUPPLIER: &str = "GENERIC";
pub const DEFAULT_MATERIAL_GRADE_CODE: &str = "CM16972";
pub const DEFAULT_MATERIAL_STRUCTURE: &str = "crystalline";

/// The `attributes.Description` join (§22.4): the trade name and the
/// manufacturer joined by a spaced colon; the literal values are taken
/// from the file as a fixture.
pub const DESCRIPTION_JOIN: &str = ": ";

/// The Tcode attribute shape (§22.4): `Description` (a string, which can
/// hold a date such as "22-JUN-20" or a text value), optional `Name`,
/// optional `Labels` (string array), optional `Units` (string array) and
/// optional `Values` (number array, stored flat and row-major for
/// tabular data).
pub const TCODE_ATTRIBUTES: [&str; 5] = ["Description", "Name", "Labels", "Units", "Values"];
pub const TCODE_OPTIONAL_ATTRIBUTES: [&str; 4] = ["Name", "Labels", "Units", "Values"];

/// Dates are stored as both text and epoch milliseconds (§22.4): for
/// example 1592784000000 for 22-JUN-20.
pub const EPOCH_MS_22JUN20: i64 = 1_592_784_000_000;
pub const EPOCH_MS_01JUL32: i64 = 1_972_252_800_000;

/// Convert a "DD-MMM-YY" date text to epoch milliseconds UTC (§22.4):
/// the month is matched case-insensitively and the two-digit year maps
/// into the 2000s.
#[must_use]
pub fn date_text_to_epoch_ms(text: &str) -> Option<i64> {
    const MONTHS: [&str; 12] = [
        "JAN", "FEB", "MAR", "APR", "MAY", "JUN", "JUL", "AUG", "SEP", "OCT", "NOV", "DEC",
    ];
    let mut parts = text.split('-');
    let day: i64 = parts.next()?.parse().ok()?;
    let month_text = parts.next()?.to_ascii_uppercase();
    let year: i64 = parts.next()?.parse().ok()?;
    if parts.next().is_some() {
        return None;
    }
    let month = MONTHS.iter().position(|m| *m == month_text)? as i64 + 1;
    if !(1..=31).contains(&day) || !(1..=12).contains(&month) {
        return None;
    }
    let year = 2000 + year;
    Some(days_from_civil(year, month, day) * 86_400_000)
}

/// Days from the Unix epoch to a civil date (the standard algorithm).
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = y - era * 400;
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

/// Convert epoch milliseconds UTC back to a civil date (§22.4).
#[must_use]
pub fn epoch_ms_to_ymd(ms: i64) -> (i64, i64, i64) {
    let days = ms.div_euclid(86_400_000);
    let z = days + 719468;
    let era = if z >= 0 { z } else { z - 146096 } / 146097;
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// The default process settings tcodes (§22.4): melt temperature 11002
/// at 493.15 K (220 C) and mold surface temperature 11108 at 323.15 K
/// (50 C). These are what the injection-molding report shows under
/// Process Settings.
pub const MELT_TCODE: u32 = 11002;
pub const MELT_K: f64 = 493.15;
pub const MOLD_TCODE: u32 = 11108;
pub const MOLD_K: f64 = 323.15;
pub const KELVIN_OFFSET: f64 = 273.15;

/// Kelvin to Celsius.
#[must_use]
pub const fn kelvin_to_celsius(k: f64) -> f64 {
    k - KELVIN_OFFSET
}

/// The byte-identical copy of material.json (§22.4).
pub const MATERIAL_JSON_COPY: &str =
    "Applications/Simulation/Extensions/InjectionMoldingExt/material.json";

/// One setup rule stated by the string-table messages (§22.5): the
/// area, the paraphrased rule and the string keys it reports (wildcards
/// as given).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetupRule {
    /// The rule area ("Loads", "Thermal", …).
    pub area: &'static str,
    /// The rule text.
    pub rule: &'static str,
    /// The string keys the rule reports.
    pub keys: &'static [&'static str],
}

/// The string-table label attributes (§22.5): `commandName` (the lookup
/// key), `devLabel` (the English source text) and `translation` (empty
/// in `en-US`, the localized text elsewhere).
pub const LABEL_ATTRIBUTES: [&str; 3] = ["commandName", "devLabel", "translation"];

/// The placeholder forms (§22.5): Boost-format positional markers
/// (`%1%`, `%2%`, `%1$.3f`), a `%s%` marker, or a bare printf-style
/// `%s`; a literal percent sign is written `%%` in some strings.
pub const PLACEHOLDER_FORMS: [&str; 6] = ["%1%", "%2%", "%1$.3f", "%s%", "%s", "%%"];

/// The lookup outcome (§22.5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LookupOutcome {
    /// Start-up is still running: the default is returned without a
    /// lookup.
    EnglishDefaultNoLookup,
    /// A missing key: the caller's English default.
    EnglishDefault,
    /// An empty translation with the flag set: another string kept in
    /// the table entry (probably the table's own source text).
    TableSourceText,
    /// An empty translation without the flag: the caller's English
    /// default.
    EmptyTranslationEnglishDefault,
    /// A stale translation (highest placeholder number larger than the
    /// default's): a warning is logged and the English default is used.
    StaleWarningEnglishDefault,
    /// The translation is used.
    Translation,
}

/// The string-table lookup (§22.5): a missing key or an empty
/// translation returns the caller's English default (with the flag set
/// and an empty translation, the string kept in the table entry
/// instead); a translation whose highest placeholder number is larger
/// than the English default's is stale (warning logged, English default
/// used) and one whose highest placeholder is lower is not caught;
/// while start-up is still running the default is returned without a
/// lookup.
#[must_use]
pub const fn string_lookup(
    startup_running: bool,
    key_missing: bool,
    translation_empty: bool,
    flag_set: bool,
    translation_highest: i32,
    default_highest: i32,
) -> LookupOutcome {
    if startup_running {
        return LookupOutcome::EnglishDefaultNoLookup;
    }
    if key_missing {
        return LookupOutcome::EnglishDefault;
    }
    if translation_empty {
        if flag_set {
            return LookupOutcome::TableSourceText;
        }
        return LookupOutcome::EmptyTranslationEnglishDefault;
    }
    if translation_highest > default_highest {
        return LookupOutcome::StaleWarningEnglishDefault;
    }
    LookupOutcome::Translation
}

/// The highest positional placeholder number in a text (§22.5): `%1%`,
/// `%2%` and `%1$.3f` style markers contribute their number; `%s%`,
/// bare `%s` and `%%` contribute none.
#[must_use]
pub fn highest_placeholder(text: &str) -> i32 {
    let bytes = text.as_bytes();
    let mut i = 0;
    let mut highest = 0i32;
    while i < bytes.len() {
        if bytes[i] == b'%' {
            if i + 1 < bytes.len() && bytes[i + 1] == b'%' {
                i += 2;
                continue;
            }
            let mut j = i + 1;
            let mut value = 0i32;
            let mut digits = 0;
            while j < bytes.len() && bytes[j].is_ascii_digit() {
                value = value * 10 + i32::from(bytes[j] - b'0');
                digits += 1;
                j += 1;
            }
            if digits > 0 && value > highest {
                highest = value;
            }
            i = j;
            continue;
        }
        i += 1;
    }
    highest
}

/// The formatting facts (§22.5): formatting is Boost.Format with `%N%`
/// placeholders; the format objects enable every exception, so a
/// translation with too few placeholders for the arguments supplied, or
/// a malformed one, throws, and no handler was found around these
/// calls. The bare `%s` strings were not traced to a printf call.
pub const FORMAT_EXCEPTIONS_ENABLED: bool = true;
pub const FORMAT_THROWS_ON_TOO_FEW_PLACEHOLDERS: bool = true;
pub const FORMAT_ERROR_HANDLER_FOUND: bool = false;

/// The 12 locale folders (§22.5).
pub const LOCALE_FOLDERS: [&str; 12] = [
    "de-DE", "en-US", "es-ES", "fr-FR", "hr-HR", "it-IT", "ja-JP", "ko-KR", "pl-PL", "pt-BR",
    "tr-TR", "zh-CN",
];

/// The locales with 33 Sim modules per locale and the locales with 38
/// (§22.5); `hr-HR` has none. The extra five in the 38-module locales
/// are the CFD modules, for which no manifest or binary exists in the
/// install: stale data, not loaded.
pub const MODULE_LOCALES_33: [&str; 6] = ["en-US", "es-ES", "ko-KR", "pl-PL", "pt-BR", "tr-TR"];
pub const MODULE_LOCALES_38: [&str; 5] = ["de-DE", "fr-FR", "it-IT", "ja-JP", "zh-CN"];
pub const EMPTY_LOCALE: &str = "hr-HR";
pub const EXTRA_CFD_MODULES: [&str; 5] = [
    "the CFD module",
    "the CFDAttributes module",
    "the CFDAttributesUI module",
    "the CFDController module",
    "the CFDUI module",
];

/// The Sim file total and the per-locale label totals (§22.5): 388 Sim
/// files in total; 8,201 labels per 33-module locale, 8,583 per
/// 38-module locale.
pub const TOTAL_SIM_FILES: usize = 388;
pub const LABELS_PER_33_LOCALE: usize = 8_201;
pub const LABELS_PER_38_LOCALE: usize = 8_583;

/// The study and model name keys (§22.5): the eight API study types,
/// plus the additional case names. Each study format has one `%1%` (the
/// running number).
pub const API_CASE_NAME_KEYS: [&str; 8] = [
    "SimCaseNameLSS",
    "SimCaseNameModalFreq",
    "SimCaseNameFluidDynamics",
    "SimCaseNameThermal",
    "SimCaseNameThermalStress",
    "SimCaseNameBuckling",
    "SimCaseNameInjectionMoldingSimulation",
    "SimCaseNameGenerative",
];
pub const EXTRA_CASE_NAME_KEYS: [&str; 13] = [
    "SimCaseNameNLLSS",
    "SimCaseNameExplicit",
    "SimCaseNameExplicitDynamic",
    "SimCaseNameExplicitQuasiStatic",
    "SimCaseNameFreqResponse",
    "SimCaseNameRTSS",
    "SimCaseNameTopOpt",
    "SimCaseNameTransientStructural",
    "SimCaseNameThermalTransient",
    "SimCaseNameFatigue",
    "SimCaseNameImportedCFD",
    "SimCaseNameGenerativeFluids",
    "SimCaseNameTemplate",
];
pub const MODEL_NAME_KEYS: [&str; 3] = [
    "SimulationModelName",
    "GenerativeModelName",
    "SimplifyModelName",
];

/// The scientific-notation threshold choices of the base simulation layer (§22.5):
/// the above/below value and precision keys, each with a `b`
/// comma-decimal variant, plus the capacity-management option (load only
/// the active model and study).
#[must_use]
pub fn scientific_notation_keys() -> Vec<String> {
    let mut base = Vec::new();
    for i in 1..=8 {
        base.push(format!("ScientificAboveValue{i}"));
    }
    for i in 1..=8 {
        base.push(format!("ScientificBelowValue{i}"));
    }
    for i in 0..=9 {
        base.push(format!("ScientificPrecisionValue{i}"));
    }
    let mut keys = base.clone();
    for key in base {
        keys.push(format!("{key}b"));
    }
    keys
}

/// The report-key facts (§22.5): 474 distinct `SimReport*` keys
/// (494 definitions; some keys are defined in several modules) name the
/// report sections and items (`SimReportItem*`), warnings embedded in
/// reports and the report dialog options. Which key fills which template
/// slot is decided by the FEACS fillers (study-type-specific rows) and
/// the generic engine.
pub const REPORT_KEY_DISTINCT: usize = 474;
pub const REPORT_KEY_DIALOG_OPTIONS: [&str; 5] = [
    "SimReportFormatDynamicCheck",
    "SimReportFormatHTMLEmbededImages",
    "SimReportImageSize",
    "SimReportLogoCheck",
    "SimReportMiddleName",
];
pub const REPORT_ITEM_PREFIX: &str = "SimReportItem";
pub const REPORT_OUT_OF_DATE_WARNING: &str = "SimReportResultOutOfDateWarning";

/// The 35 manifest rows of the §22.1 table: identifier, flag shorthand
/// and the needed add-ins in declared load order.
pub const MANIFEST_ROWS: &[ManifestRow] = &[
    ManifestRow {
        identifier: "the base simulation layer",
        flags: "server",
        needed: &[
            "Scene",
            "CommonData",
            "Component",
            "EntityTracking",
            "ScalarisDataModel",
        ],
    },
    ManifestRow {
        identifier: "the common simulation layer",
        flags: "server, application add-in. Registers the asset type SimStudiesAssetType (localized display name not reproduced; base server Neutron3DAssetType, default doc type FusionDocType). A SimCaseAssetType declaration is commented out.",
        needed: &[
            "Scene",
            "CommonData",
            "Body",
            "Component",
            "EntityTracking",
            "Fusion",
            "ScalarisDataModel",
            "the base simulation layer",
            "NeutronProducer",
        ],
    },
    ManifestRow {
        identifier: "SimStructuralAttributes",
        flags: "server",
        needed: &[
            "Scene",
            "CommonData",
            "Component",
            "EntityTracking",
            "ScalarisDataModel",
            "the base simulation layer",
            "the common simulation layer",
        ],
    },
    ManifestRow {
        identifier: "SimThermalAttributes",
        flags: "server",
        needed: &[
            "Scene",
            "CommonData",
            "Component",
            "EntityTracking",
            "ScalarisDataModel",
            "the base simulation layer",
            "the common simulation layer",
        ],
    },
    ManifestRow {
        identifier: "SimVTKExt",
        flags: "server",
        needed: &[
            "Scene",
            "CommonData",
            "Component",
            "EntityTracking",
            "the base simulation layer",
            "the common simulation layer",
        ],
    },
    ManifestRow {
        identifier: "SimPostProcessing",
        flags: "server",
        needed: &[
            "Scene",
            "CommonData",
            "Component",
            "EntityTracking",
            "ScalarisDataModel",
            "the base simulation layer",
            "the common simulation layer",
            "SimVTKExt",
        ],
    },
    ManifestRow {
        identifier: "SimDesignVariations",
        flags: "server, application add-in",
        needed: &[
            "Scene",
            "CommonData",
            "Body",
            "Component",
            "EntityTracking",
            "Fusion",
            "DesignVariations",
            "the base simulation layer",
            "the common simulation layer",
            "SimPostProcessing",
        ],
    },
    ManifestRow {
        identifier: "the solver setup objects",
        flags: "server (Shared extension)",
        needed: &[
            "Scene",
            "CommonData",
            "Component",
            "EntityTracking",
            "Fusion",
            "BaseCloudAPIService",
            "ScalarisDataModel",
            "the base simulation layer",
            "the common simulation layer",
            "SimPostProcessing",
            "SimStructuralAttributes",
            "SimThermalAttributes",
        ],
    },
    ManifestRow {
        identifier: "SimLinearAnalysisController",
        flags: "server",
        needed: &[
            "Scene",
            "CommonData",
            "Body",
            "Component",
            "EntityTracking",
            "ScalarisDataModel",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimThermalAttributes",
            "the solver setup objects",
        ],
    },
    ManifestRow {
        identifier: "SimLinearStaticStress",
        flags: "app extension",
        needed: &[
            "Scene",
            "CommonData",
            "Body",
            "Component",
            "EntityTracking",
            "ScalarisDataModel",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimPostProcessing",
            "SimLinearAnalysisController",
            "the solver setup objects",
            "SimDesignVariations",
        ],
    },
    ManifestRow {
        identifier: "SimThermalSteady",
        flags: "app extension",
        needed: &[
            "Scene",
            "CommonData",
            "Body",
            "Component",
            "EntityTracking",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimThermalAttributes",
            "SimPostProcessing",
            "the solver setup objects",
        ],
    },
    ManifestRow {
        identifier: "SimThermalStress",
        flags: "app extension",
        needed: &[
            "Scene",
            "CommonData",
            "Body",
            "Component",
            "EntityTracking",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimThermalAttributes",
            "SimPostProcessing",
            "the solver setup objects",
        ],
    },
    ManifestRow {
        identifier: "SimThermalTransient",
        flags: "app extension",
        needed: &[
            "Scene",
            "CommonData",
            "Body",
            "Component",
            "EntityTracking",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimThermalAttributes",
            "SimPostProcessing",
            "the solver setup objects",
        ],
    },
    ManifestRow {
        identifier: "SimFluidDynamics",
        flags: "app extension",
        needed: &[
            "Scene",
            "CommonData",
            "Body",
            "Component",
            "EntityTracking",
            "ScalarisDataModel",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimThermalAttributes",
            "SimPostProcessing",
            "the solver setup objects",
        ],
    },
    ManifestRow {
        identifier: "InjectionMolding",
        flags: "app extension",
        needed: &[
            "Scene",
            "CommonData",
            "Body",
            "Component",
            "EntityTracking",
            "ScalarisDataModel",
            "the common simulation layer",
        ],
    },
    ManifestRow {
        identifier: "SimTemplate",
        flags: "app extension (sample)",
        needed: &[
            "Scene",
            "CommonData",
            "Body",
            "Component",
            "EntityTracking",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimThermalAttributes",
            "SimPostProcessing",
            "the solver setup objects",
        ],
    },
    ManifestRow {
        identifier: "the API layer",
        flags: "app extension (AppExtName=the API layer, ExtendedApps=Simulation)",
        needed: &[
            "the base simulation layer",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimLinearStaticStress",
            "the solver setup objects",
            "SimFluidDynamics",
            "SimThermalAttributes",
            "Fusion",
            "XLayer",
            "FusionXLayer",
        ],
    },
    ManifestRow {
        identifier: "SimBaseUI",
        flags: "UI",
        needed: &["Scene", "NuCommands", "the base simulation layer"],
    },
    ManifestRow {
        identifier: "SimCommonUI",
        flags: "UI, application add-in",
        needed: &[
            "Scene",
            "NuCommands",
            "ClientComponents",
            "NuComponents",
            "Fusion",
            "FusionCompanion",
            "FusionUI",
            "ScalarisDataModel",
            "the base simulation layer",
            "the common simulation layer",
            "the solver setup objects",
            "SimBaseUI",
        ],
    },
    ManifestRow {
        identifier: "SimStructuralAttributesUI",
        flags: "UI",
        needed: &[
            "Scene",
            "ScalarisDataModel",
            "NuCommands",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimBaseUI",
            "SimCommonUI",
            "the solver setup objects",
        ],
    },
    ManifestRow {
        identifier: "SimThermalAttributesUI",
        flags: "UI",
        needed: &[
            "Scene",
            "NuCommands",
            "the common simulation layer",
            "SimThermalAttributes",
            "SimBaseUI",
            "SimCommonUI",
        ],
    },
    ManifestRow {
        identifier: "SimPostProcessingUI",
        flags: "UI",
        needed: &["Scene", "SimPostProcessing", "SimCommonUI"],
    },
    ManifestRow {
        identifier: "SimDesignVariationsUI",
        flags: "UI, application add-in",
        needed: &[
            "Scene",
            "NuCommands",
            "ClientComponents",
            "NuComponents",
            "Fusion",
            "DesignVariations",
            "the base simulation layer",
            "the common simulation layer",
            "SimDesignVariations",
            "FusionUI",
            "DesignVariationsUI",
            "SimBaseUI",
            "SimCommonUI",
            "SimPostProcessingUI",
        ],
    },
    ManifestRow {
        identifier: "the solver setup UI",
        flags: "UI",
        needed: &[
            "Scene",
            "CommonData",
            "Component",
            "EntityTracking",
            "ScalarisDataModel",
            "NuBase",
            "NuCommands",
            "the base simulation layer",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimStructuralAttributesUI",
            "SimBaseUI",
            "SimCommonUI",
            "SimPostProcessingUI",
            "the solver setup objects",
        ],
    },
    ManifestRow {
        identifier: "SimLinearStaticStressUI",
        flags: "UI app extension",
        needed: &[
            "Scene",
            "NuCommands",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimPostProcessing",
            "the solver setup objects",
            "SimLinearStaticStress",
            "SimBaseUI",
            "SimCommonUI",
            "SimStructuralAttributesUI",
            "SimPostProcessingUI",
            "the solver setup UI",
        ],
    },
    ManifestRow {
        identifier: "SimThermalSteadyUI",
        flags: "UI app extension",
        needed: &[
            "Scene",
            "NuCommands",
            "the common simulation layer",
            "SimThermalAttributes",
            "SimPostProcessing",
            "SimThermalSteady",
            "SimBaseUI",
            "SimCommonUI",
            "SimThermalAttributesUI",
            "the solver setup objects",
            "the solver setup UI",
            "SimPostProcessingUI",
        ],
    },
    ManifestRow {
        identifier: "SimThermalStressUI",
        flags: "UI app extension",
        needed: &[
            "Scene",
            "ScalarisDataModel",
            "NuCommands",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimThermalAttributes",
            "SimPostProcessing",
            "SimThermalStress",
            "SimBaseUI",
            "SimCommonUI",
            "SimStructuralAttributesUI",
            "SimThermalAttributesUI",
            "the solver setup objects",
            "the solver setup UI",
            "SimPostProcessingUI",
        ],
    },
    ManifestRow {
        identifier: "SimThermalTransientUI",
        flags: "UI app extension",
        needed: &[
            "Scene",
            "NuCommands",
            "the common simulation layer",
            "SimStructuralAttributes",
            "SimThermalAttributes",
            "SimThermalTransient",
            "SimBaseUI",
            "SimCommonUI",
            "the solver setup objects",
            "the solver setup UI",
            "SimPostProcessingUI",
        ],
    },
    ManifestRow {
        identifier: "SimFluidDynamicsUI",
        flags: "UI app extension",
        needed: &[
            "Scene",
            "ScalarisDataModel",
            "NuCommands",
            "the common simulation layer",
            "SimThermalAttributes",
            "SimPostProcessing",
            "SimFluidDynamics",
            "SimBaseUI",
            "SimCommonUI",
            "SimThermalAttributesUI",
            "the solver setup objects",
            "the solver setup UI",
            "SimPostProcessingUI",
        ],
    },
    ManifestRow {
        identifier: "InjectionMoldingUI",
        flags: "UI app extension",
        needed: &[
            "Scene",
            "NuCommands",
            "the common simulation layer",
            "SimCommonUI",
            "InjectionMolding",
            "the solver setup UI",
        ],
    },
    ManifestRow {
        identifier: "SimTemplateUI",
        flags: "UI app extension (sample)",
        needed: &[
            "Scene",
            "NuCommands",
            "the common simulation layer",
            "SimThermalAttributes",
            "SimPostProcessing",
            "SimTemplate",
            "SimBaseUI",
            "SimCommonUI",
            "SimThermalAttributesUI",
            "the solver setup objects",
            "the solver setup UI",
            "SimPostProcessingUI",
        ],
    },
    ManifestRow {
        identifier: "SimAPITests",
        flags: "UI, application add-in",
        needed: &[],
    },
    ManifestRow {
        identifier: "TypeScript_Sim",
        flags: "core",
        needed: &["TypeScript_Core"],
    },
    ManifestRow {
        identifier: "SimLMVProducer",
        flags: "server producer add-in (no AppName)",
        needed: &["CommonData", "Component", "Body"],
    },
    ManifestRow {
        identifier: "SimTranslator",
        flags: "translator add-in",
        needed: &[
            "Body",
            "CommonData",
            "Component",
            "ScalarisDataModel",
            "the common simulation layer",
        ],
    },
];

/// The 54 fatigue material mappings (§22.3), in file order.
pub const FATIGUE_MATERIALS: &[FatigueMaterial] = &[
    ("5083_87_COLD_FORMED", "MaterialSim-200"),
    ("5052_H32", "MaterialSim-201"),
    ("5454_0_COLD_FORMED", "MaterialSim-202"),
    ("6061_T6_80_HOT_FORMED", "MaterialSim-203"),
    ("6061_T6_0_COLD_FORMED", "MaterialSim-204"),
    ("7175_T73_0_HOT_FORMED", "MaterialSim-205"),
    ("MANTEN", "MaterialSim-206"),
    ("RQC100", "MaterialSim-207"),
    ("SAE1006_85_HR", "MaterialSim-208"),
    ("SAE1006_85B_HR", "MaterialSim-209"),
    ("SAE1008_91_HR", "MaterialSim-210"),
    ("SAE1015_80_NORM", "MaterialSim-211"),
    ("SAE1018_106_HR", "MaterialSim-212"),
    ("SAE1018_118_QT", "MaterialSim-213"),
    ("SAE1018_209_QT", "MaterialSim-214"),
    ("SAE1020_107_HR", "MaterialSim-215"),
    ("SAE1020_108_ANLD", "MaterialSim-216"),
    ("SAE1030_128_HR", "MaterialSim-217"),
    ("SAE1030_128A_HR", "MaterialSim-218"),
    ("SAE1045_225_ANLD", "MaterialSim-219"),
    ("SAE1045_390_QT", "MaterialSim-220"),
    ("SAE1045_450_QT", "MaterialSim-221"),
    ("SAE1045_500_QT", "MaterialSim-222"),
    ("SAE1045_595_QT", "MaterialSim-223"),
    ("SAE1045_705_QT", "MaterialSim-224"),
    ("SAE1045_HV_HR", "MaterialSim-225"),
    ("SAE1080_371_QT", "MaterialSim-226"),
    ("SAE1080_410_QT", "MaterialSim-227"),
    ("SAE1080_421_AUST", "MaterialSim-228"),
    ("SAE1522_289_HR", "MaterialSim-229"),
    ("SAE1522_304_HR", "MaterialSim-230"),
    ("SAE1541_362_QT", "MaterialSim-231"),
    ("SAE1561_234_HR", "MaterialSim-232"),
    ("SAE4130_259_QT", "MaterialSim-233"),
    ("SAE4130_366_QT", "MaterialSim-234"),
    ("SAE4142_380_QT", "MaterialSim-235"),
    ("SAE4142_400_QT", "MaterialSim-236"),
    ("SAE4142_450_QT", "MaterialSim-237"),
    ("SAE4142_450A_QT", "MaterialSim-238"),
    ("SAE4142_475_QT", "MaterialSim-239"),
    ("SAE4142_475A_QT", "MaterialSim-240"),
    ("SAE4142_560_QT", "MaterialSim-241"),
    ("SAE4142_670_QT", "MaterialSim-242"),
    ("SAE4340_242_HR", "MaterialSim-243"),
    ("SAE4340_350A_QT", "MaterialSim-244"),
    ("SAE4340_350B_QT", "MaterialSim-245"),
    ("SAE4340_350C_QT", "MaterialSim-246"),
    ("SAE4340_409_QT", "MaterialSim-247"),
    ("SAE5160_434_QT", "MaterialSim-248"),
    ("SAE5210_517_H", "MaterialSim-249"),
    ("SAE8630_254_NORM", "MaterialSim-250"),
    ("SAE8640_361_QT", "MaterialSim-251"),
    ("SAE9262_260_NORM", "MaterialSim-252"),
    ("SAE9262_271_QT", "MaterialSim-253"),
];

/// The material.json Tcode index (§22.4). The JSON file itself is the
/// authoritative fixture.
pub const TCODE_INDEX: &[TcodeRow] = &[
    TcodeRow {
        codes: &[622],
        meaning: "coefficient of interaction (Ci)",
        values: "0.002",
    },
    TcodeRow {
        codes: &[623],
        meaning: "thickness moment of interaction (Dz)",
        values: "0.01",
    },
    TcodeRow {
        codes: &[632],
        meaning: "fiber orientation calculation (midplane / dual domain) option",
        values: "0",
    },
    TcodeRow {
        codes: &[633],
        meaning: "coefficient of interaction",
        values: "1.0",
    },
    TcodeRow {
        codes: &[638],
        meaning: "reduced strain closure factor (RSC)",
        values: "0.05",
    },
    TcodeRow {
        codes: &[1000],
        meaning: "melt density",
        values: "737.5447 kg/m^3",
    },
    TcodeRow {
        codes: &[1001],
        meaning: "solid density",
        values: "894.1497 kg/m^3",
    },
    TcodeRow {
        codes: &[1004],
        meaning: "2-domain modified Tait pvT coefficients b5, b6, b1m, b2m, b3m, b4m, b1s, b2s, b3s, b4s, b7, b8, b9",
        values: "443.15 K; 1.12e-07 K/Pa; 0.001304; 1.037e-06; 84851800 Pa; 0.00635; 0.001171; 3.631e-07; 208383000; 0.002403; 0.0001322; 0.05777; 1.146e-08",
    },
    TcodeRow {
        codes: &[1010, 1011, 1012, 1015],
        meaning: "pvT provenance: modified, source, method (indirect dilatometry), tested 08-AUG-12",
        values: "dates in epoch ms",
    },
    TcodeRow {
        codes: &[1043, 1044],
        meaning: "(unnamed)",
        values: "1.0; 70.0",
    },
    TcodeRow {
        codes: &[1140],
        meaning: "specific heat table (T K, Cp J/kg-K, rate K/s), 12 rows",
        values: "(T, Cp) rows: 305.15/1786, 347.15/2130, 381.15/2531, 392.15/3033, 395.15/3704, 399.15/11723, 402.15/19706, 404.15/5834, 407.15/2614, 415.15/2547, 436.15/2622, 533.15/2887; rate -0.333 in every row",
    },
    TcodeRow {
        codes: &[1141, 1142, 1143, 1146],
        meaning: "Cp provenance (DSC cooling scan)",
        values: "",
    },
    TcodeRow {
        codes: &[1240],
        meaning: "thermal conductivity table (T K, k W/m-K, rate K/s), 12 rows",
        values: "(T, k) rows: 309.95/0.1889, 319.95/0.1898, 339.95/0.1915, 360.15/0.1901, 380.35/0.1894, 400.65/0.1886, 439.65/0.1717, 458.85/0.1731, 478.55/0.1726, 498.65/0.1726, 518.95/0.1759, 539.15/0.1752; rate 0.0 in every row",
    },
    TcodeRow {
        codes: &[1241, 1242, 1243, 1246, 1247],
        meaning: "k provenance (line source method); measurement type 0",
        values: "",
    },
    TcodeRow {
        codes: &[1310],
        meaning: "viscosity model selector",
        values: "1.0",
    },
    TcodeRow {
        codes: &[1313],
        meaning: "Cross-WLF n, Tau*, D1, D2, D3, A1, A2~",
        values: "0.3083; 16834.4 Pa; 6.72666e13 Pa-s; 263.15 K; 0; 30.441; 51.6 K",
    },
    TcodeRow {
        codes: &[1314, 1315, 1316, 1320],
        meaning: "viscosity provenance (capillary rheometer)",
        values: "",
    },
    TcodeRow {
        codes: &[1325],
        meaning: "Moldflow second-order viscosity A to F, min and max shear rate",
        values: "11.76127, -0.4416959, -0.02857691, -0.02578201, 0.001046927, 2.73581e-05, 0.1, 1e6 1/s",
    },
    TcodeRow {
        codes: &[1328],
        meaning: "Moldflow viscosity index",
        values: "'VI(240)0050'",
    },
    TcodeRow {
        codes: &[1330],
        meaning: "MFR (T C, load kg, MFR g/10min)",
        values: "230, 2.16, 14",
    },
    TcodeRow {
        codes: &[1331, 1332, 1333, 1336],
        meaning: "MFR provenance",
        values: "",
    },
    TcodeRow {
        codes: &[1360],
        meaning: "juncture loss c1, c2",
        values: "0.0035, 1.7",
    },
    TcodeRow {
        codes: &[1504],
        meaning: "ejection temperature",
        values: "397.15 K",
    },
    TcodeRow {
        codes: &[1507, 1508, 1509, 1511],
        meaning: "ejection-temperature provenance",
        values: "",
    },
    TcodeRow {
        codes: &[1550],
        meaning: "transition temperature",
        values: "404.15 K",
    },
    TcodeRow {
        codes: &[1554],
        meaning: "(unnamed)",
        values: "404.15",
    },
    TcodeRow {
        codes: &[1555, 1556, 1557, 1559],
        meaning: "transition-temperature provenance",
        values: "",
    },
    TcodeRow {
        codes: &[1602],
        meaning: "mechanical properties E1, E2, v12, v23, G12",
        values: "1574770048.0 Pa, 1530860032.0 Pa, 0.3580000102519989, 0.4399999976158142, 523900000.0 Pa (stored as these exact doubles)",
    },
    TcodeRow {
        codes: &[1633],
        meaning: "data source text",
        values: "",
    },
    TcodeRow {
        codes: &[1670],
        meaning: "average elastic modulus",
        values: "1552815040 Pa",
    },
    TcodeRow {
        codes: &[1682],
        meaning: "(unnamed)",
        values: "0",
    },
    TcodeRow {
        codes: &[1683, 1684, 1685, 1688],
        meaning: "mechanical provenance",
        values: "",
    },
    TcodeRow {
        codes: &[1702],
        meaning: "transversely isotropic CTE alpha1, alpha2",
        values: "0.00010869999823626131, 0.00015389999316539615 1/K (exact stored doubles)",
    },
    TcodeRow {
        codes: &[1800],
        meaning: "recommended melt temperature range",
        values: "453.15 to 533.15 K",
    },
    TcodeRow {
        codes: &[1801],
        meaning: "absolute maximum melt temperature",
        values: "573.15 K",
    },
    TcodeRow {
        codes: &[1804],
        meaning: "maximum shear stress",
        values: "250000 Pa",
    },
    TcodeRow {
        codes: &[1806],
        meaning: "maximum shear rate",
        values: "100000 1/s",
    },
    TcodeRow {
        codes: &[1808],
        meaning: "recommended mold temperature range",
        values: "293.15 to 353.15 K",
    },
    TcodeRow {
        codes: &[1890],
        meaning: "supplemented tcodes",
        values: "1804, 1806, 4105",
    },
    TcodeRow {
        codes: &[1897, 1898, 1899],
        meaning: "tested, modified, data status (text fixture)",
        values: "",
    },
    TcodeRow {
        codes: &[1900],
        meaning: "(unnamed)",
        values: "0",
    },
    TcodeRow {
        codes: &[1901],
        meaning: "extension viscosity A, B",
        values: "13.98603, 2806.512",
    },
    TcodeRow {
        codes: &[1930],
        meaning: "resin identification code",
        values: "5",
    },
    TcodeRow {
        codes: &[1931],
        meaning: "energy usage indicator",
        values: "2",
    },
    TcodeRow {
        codes: &[1932],
        meaning: "energy usage indicator data",
        values: "6064260.5, 5.126011848449707, 509885.78125, 31.900163650512695, 6035393.5, 4.964806079864502, 546990.6875, 30.349769592285156",
    },
    TcodeRow {
        codes: &[1933, 1934, 1935],
        meaning: "quality indicators for filling, packing, warpage",
        values: "3, 3, 3",
    },
    TcodeRow {
        codes: &[1940, 1941, 1942, 1943, 1944, 1945],
        meaning: "data-detail flags (viscosity, Cp, k, pvT, mechanical, shrinkage)",
        values: "flag arrays",
    },
    TcodeRow {
        codes: &[1991, 1992, 1993, 1994, 1995, 1996, 1997, 1998, 1999],
        meaning: "identity: material id 16972, then the family name, grade code, supplier, structure class, link, manufacturer, trade name and family abbreviation of a generic polypropylene record (text values are fixtures read from the file)",
        values: "",
    },
    TcodeRow {
        codes: &[2000],
        meaning: "hidden data source tag",
        values: "",
    },
    TcodeRow {
        codes: &[2001, 2002, 2003],
        meaning: "expiry dates for filling, packing, warpage",
        values: "'01-Jul-32' (1972252800000)",
    },
    TcodeRow {
        codes: &[2010],
        meaning: "(unnamed)",
        values: "493.15, 1.8e8, 1.0",
    },
    TcodeRow {
        codes: &[2014],
        meaning: "(unnamed)",
        values: "323.15",
    },
    TcodeRow {
        codes: &[2016],
        meaning: "(unnamed)",
        values: "0.02, 1471399",
    },
    TcodeRow {
        codes: &[2100, 2101, 2102],
        meaning: "32-hex-digit checksums (Description only)",
        values: "",
    },
    TcodeRow {
        codes: &[3622, 3624, 3626],
        meaning: "MRD 3D fiber parameters: Ci 0.0015; D1, D2, D3 = 1, 0.5, 0.3; method 7",
        values: "",
    },
    TcodeRow {
        codes: &[3653, 3654, 3655, 3656],
        meaning: "orthotropic-closure Ci 0.002, RSC 0.1; Ci and Di option flags 1, 1",
        values: "",
    },
    TcodeRow {
        codes: &[4003],
        meaning: "shrinkage model selector (midplane / dual domain)",
        values: "4 zeros, with a version-list Description",
    },
    TcodeRow {
        codes: &[4008, 4009],
        meaning: "shrinkage machine and mold type",
        values: "empty",
    },
    TcodeRow {
        codes: &[4010, 4011],
        meaning: "3D shrinkage model selector",
        values: "1, 1",
    },
    TcodeRow {
        codes: &[4105],
        meaning: "average nominal shrinkage",
        values: "1.261408 %",
    },
    TcodeRow {
        codes: &[4601, 4603, 4604],
        meaning: "biodegradable, recycling method, recycled source",
        values: "3, 5, 5",
    },
    TcodeRow {
        codes: &[9500, 9550],
        meaning: "stress-strain (tension / compression)",
        values: "headers only",
    },
    TcodeRow {
        codes: &[11002],
        meaning: "melt temperature",
        values: "493.15 K",
    },
    TcodeRow {
        codes: &[11108],
        meaning: "mold surface temperature",
        values: "323.15 K",
    },
    TcodeRow {
        codes: &[14202, 14204, 14206, 14208, 14210],
        meaning: "N2 gas parameters: surface tension 0.04716 N/m, 1/TC 0.0010941; viscosity 1, -58.381, 3520; solubility 1.45e-09, 0; diffusion 6e-09, 0; nucleation 1.75e-23, 0.0008",
        values: "",
    },
    TcodeRow {
        codes: &[14232, 14234, 14236, 14238, 14240],
        meaning: "CO2 gas parameters: same as N2 except viscosity 1, -17.135, 186.95",
        values: "",
    },
];

/// The labels per English module (§22.5).
pub const LABELS_PER_MODULE: &[(&str, usize)] = &[
    ("the injection-molding layer", 210),
    ("the injection-molding UI", 325),
    ("the base simulation layer", 215),
    ("the BaseUI module", 55),
    ("the common simulation layer", 560),
    ("the common simulation UI", 1195),
    ("the reference unit tests", 1),
    ("the DesignVariations module", 8),
    ("the DesignVariationsUI module", 91),
    ("the solver setup objects", 956),
    ("the solver setup UI", 861),
    ("the fluid layer", 93),
    ("the FluidDynamicsUI module", 209),
    ("the local controller", 29),
    ("the static stress layer", 308),
    ("the static stress UI", 532),
    ("the viewer producer", 35),
    ("the post-processing layer", 125),
    ("the post-processing UI", 380),
    ("the structural attributes layer", 320),
    ("the StructuralAttributesUI module", 851),
    ("the Template module", 39),
    ("the TemplateUI module", 111),
    ("the thermal attributes layer", 90),
    ("the ThermalAttributesUI module", 147),
    ("the ThermalSteady module", 43),
    ("the ThermalSteadyUI module", 72),
    ("the ThermalStress module", 97),
    ("the thermal stress UI", 114),
    ("the ThermalTransient module", 32),
    ("the ThermalTransientUI module", 59),
    ("the package translator", 2),
    ("the API layer", 36),
];

/// The report-key definitions per module (§22.5).
pub const REPORT_KEY_MODULE_COUNTS: &[(&str, usize)] = &[
    ("the solver setup objects", 292),
    ("the solver setup UI", 84),
    ("the common simulation layer", 40),
    ("the injection-molding UI", 39),
    ("the common simulation UI", 21),
    ("the structural attributes layer", 9),
    ("the thermal attributes layer", 5),
    ("the static stress UI", 2),
    ("the injection-molding layer", 1),
    ("the thermal stress UI", 1),
];

/// The setup rules stated by the messages (§22.5), keyed by the string
/// id they report.
pub const SETUP_RULES: &[SetupRule] = &[
    SetupRule {
        area: "Loads",
        rule: "Only one load of a kind marked single may exist per load case",
        keys: &[
            "SimBodyLoadAlreadyExists",
            "SimBodyLoadAlreadyExistsWarning",
        ],
    },
    SetupRule {
        area: "Loads",
        rule: "A study type that allows only one active gravity load suppresses the others when one is activated; clone/unsuppress of single-only loads suppresses the duplicates",
        keys: &[
            "SimOnlyOneGravityAllowed",
            "SimCloneLCOnlyOneAttributeAllowed",
            "SimUnsuppressOnlyOneAttributeAllowed",
        ],
    },
    SetupRule {
        area: "Loads",
        rule: "Load magnitude must be non-zero; point mass must be finite and > 0",
        keys: &["SimLoadMagnitudeMustBeNonZero", "SimPointMassInvalidMass"],
    },
    SetupRule {
        area: "Structural pre-check",
        rule: "At least one structural constraint per load case; loads acting only on fully fixed entities block the solve; missing loads is an incomplete setup (gravity must be on when point masses exist); partially constrained groups give a warning; at least one direction per constraint",
        keys: &[
            "SimNoStructuralConstraintDefined",
            "SimNoStructuralConstraintInLoadCaseError",
            "SimLoadsOnFixedContraints",
            "SimNoLoadEquivalent",
            "SimPartiallyConstrainedGroups",
            "SimConstraintNoDirectionConstrained",
        ],
    },
    SetupRule {
        area: "Thermal",
        rule: "Temperature finite and >= 0; convection coefficient finite and > 0; at least one temperature-based load; overlapping temperature loads keep one and warn",
        keys: &[
            "SimThermalLoadInvalidTemperature",
            "SimThermalLoadNegativeTemperature",
            "SimThermalLoadInvalidConvectionCoefficient",
            "SimThermalLoadNonPositiveConvectionCoefficient",
            "SimNoThermalLoad",
            "SimThermalLoadHierarchy",
        ],
    },
    SetupRule {
        area: "Thermal stress",
        rule: "Linked parent study must be thermal",
        keys: &["SimLinkedCaseDiffer"],
    },
    SetupRule {
        area: "Modal",
        rule: "Preloaded modes need structural loads and constraints",
        keys: &["SimNoStructuralLoadInModal"],
    },
    SetupRule {
        area: "Electronics cooling",
        rule: "Heat loads positive and present; a body cannot carry two of heat load / fan / heat sink, nor two fans or two heat sinks; missing temperature thresholds warn",
        keys: &[
            "SimInternalHeatAttributeNegative",
            "SimNoFDInternalHeatAttribute",
            "SimFDHeat*AssignedToSamePart",
            "SimFDMultiple*AssignedToSamePart",
            "SimNoCriticalTemperaturesDefined",
        ],
    },
    SetupRule {
        area: "Event / drop test",
        rule: "Drop height non-negative and required when initial velocity is off; velocity needs gravity; gravity or velocity required; high-speed impacts refused; independent bodies need contacts or connectors; long durations warn (12-hour run limit)",
        keys: &[
            "SimDropTest*",
            "SimEventNoContactInAssembly",
            "SimEventSimTooLongDuration",
            "SimExplicitNoResultSelected",
        ],
    },
    SetupRule {
        area: "Generative (EXCLUDED, reference only)",
        rule: "At least one preserve (two recommended; one gives a warning); at least one manufacturing method; at least one material per method and at most 7; valid material properties; preserves must not interfere with obstacles; starting shape must touch every preserve; preserve/obstacle/starting-shape geometry must be symmetric about symmetry planes; buckling together with rigid-body-mode removal is refused; loads and constraints applied to only one body block generation",
        keys: &[
            "SimGenNoPreserves",
            "SimGenInsufficientPreserves",
            "SimGenNoManufacturingMethod",
            "SimGenEmptyMaterialList",
            "SimGenExceededMaterialLimit",
            "AddStudyMaterialAmountError",
            "SimGenInvalidMaterial",
            "SimObstacleInterferesPreserveErrorGen",
            "SimGenDisjoinedStartingShape",
            "SimCallInvalid*SymmetryPlanes",
            "SimGenBucklingInertiaRelief",
            "SimAgdJobErrorLoadsConstraintsOneBody",
        ],
    },
    SetupRule {
        area: "Generative fluids (blocking; EXCLUDED, reference only)",
        rule: "Two preserves; single load case; a flow source per load case; a fluid pressure or an opening per load case; one boundary condition per body",
        keys: &[
            "SimGenFluidLessThanTwoPreserves",
            "SimGenFluidsMultipleLoadCase",
            "SimGenFluidMissingFlowSource",
            "SimGenFluidMissingFluidPressureOrFlowOpening",
            "SimGenFluidMultipleBCPerOneBody",
        ],
    },
    SetupRule {
        area: "Generative fluids (warnings; EXCLUDED, reference only)",
        rule: "A load case without an opening and a study without a starting shape produce warnings, not blocking errors (precedence against the blocking pressure-or-opening rule: not pursued, EXCLUDED)",
        keys: &[
            "SimGenFluidMissingFlowOpening",
            "SimGenFluidsNoStartingShape",
        ],
    },
    SetupRule {
        area: "Generative fluids, structural objective branch (EXCLUDED, reference only)",
        rule: "Structural-load diagnostics that apply when the fluid study also carries a structural objective (emitted per load case: both messages are gated by one StructuralLoadValidationOptions field and by two flags that the function computes while walking the load case's loads; the stop-fail and the only-gravity warning are the two arms of one test on the first flag. The string-table text ties the stop-fail to fluid boundary conditions under the minimize-mass and maximize-stiffness objectives. What each flag means in this very long function is not decoded, so confirm with a diff test of a fluid study with and without structural loads)",
        keys: &[
            "SimGenFluidNoStructuralLoads",
            "SimGenFluidOnlyGravityExistsLoads",
        ],
    },
    SetupRule {
        area: "Shape optimization",
        rule: "Single body only; target required; mass and stiffness objectives required",
        keys: &[
            "SimOnlyOneBodyInTO",
            "SimTargetTO",
            "SimOptimizationSettingsDOFError",
        ],
    },
    SetupRule {
        area: "Injection molding",
        rule: "A solid target body and at least one unsuppressed, healthy injection location on it; aesthetic faces on the target body",
        keys: &[
            "ImNoBodies",
            "ImNoInjectionBodies",
            "ImNoInjectionPoints",
            "ImNonsolidInjectionBodies",
            "ImSickInjectionBodies",
            "ImSickInjectionPoints",
            "ImSuppressedInjectionPoints",
            "InjectionPointRequestNotOnBody",
            "VisualFaceRequestNotOnBody",
        ],
    },
    SetupRule {
        area: "Fatigue",
        rule: "Fatigue material per component; input study must be static stress or thermal stress",
        keys: &[
            "SimFatigueFailedOverrideMaterial*",
            "SimFatigueLinkedCaseValidateError",
            "SimFatigueNoLinkedStudy",
        ],
    },
    SetupRule {
        area: "Materials (UI)",
        rule: "Poisson's ratio in [-1.0, 0.5]; Young's modulus, yield and ultimate strength, specific heat and thermal expansion >= 0; conductivity > 0; hyperelastic curve points ratio > 0 and stress >= 0; elastic curve slopes non-negative and points in the first or third quadrant; plastic curve in the first quadrant",
        keys: &[
            "PoissonsRatioRangeErrorMessage",
            "YoungsModulusRangeErrorMessage",
            "YieldStrengthRangeErrorMessage",
            "UltimateStrengthRangeErrorMessage",
            "SpecificHeatRangeErrorMessage",
            "ThermalExpansionRangeErrorMessage",
            "ThermalConductivityRangeErrorMessage",
            "*TensionRangeErrorMessage",
            "PureShearRangeErrorMessage",
            "PureVolumetricRangeErrorMessage",
            "Nonlinear_*",
        ],
    },
    SetupRule {
        area: "Mesh",
        rule: "Local refinement needs at least one selection and may not combine a body with its own faces/edges; mesher limits on element/node counts; a warning below 3% average size",
        keys: &[
            "SimMeshRefinementNoSelections",
            "SimMeshRefinementBodyAndEntityOverlap",
            "Sim_IDS_TOO_MANY_ELEMENTS",
            "Sim_IDS_TOO_MANY_NODES",
            "Sim_IDS_SERVER_ERR711",
            "SimSmallMeshSize",
            "SimJobLimit*MeshSizeExceeded",
        ],
    },
    SetupRule {
        area: "Results UI",
        rule: "Compare views hold up to four results (generative outcomes in compare are EXCLUDED); animation has at most 100 steps; slice planes are limited by the hardware",
        keys: &[
            "CompareCommandDesc2",
            "lclzExploreOutcomeProfileCompare*",
            "SimAnimateTipsAndTricksDesc",
            "SimClippingPlanesCountExceededError",
        ],
    },
    SetupRule {
        area: "Cloud (OUT-OF-SCOPE)",
        rule: "Entitlement, term expiry, basic access, credits/tokens charged only on success, offline cancel refused, legacy cloud solve retired, result download retries",
        keys: &[
            "simSolveDlg*",
            "SimStudyNotEntitled",
            "SimCloudCreditsInfo",
            "SimTokensInfo",
            "SimCannotCancelJobWhileOffline",
            "SimJobCannotScheduleLegacyCloudSolve",
            "SimFEACSV2Download*",
        ],
    },
];

// ---------------------------------------------------------------------------
// Config loaders (§22)
// ---------------------------------------------------------------------------

mod xml {
    //! A minimal XML scanner for the §22 configuration files: elements,
    //! attributes with their literal source preserved, character
    //! references and comments. No DTD processing (an internal subset is
    //! refused), no namespaces and no CDATA sections; the grammars at
    //! each loader document what the scanners accept.

    use super::{SimError, config_err};

    /// Nesting deeper than this is rejected; the config files are one or
    /// two levels deep.
    pub const MAX_DEPTH: usize = 64;

    /// One parsed attribute. `raw` is the literal source text from the
    /// attribute name through the closing quote, so spellings such as
    /// `AppName ="Simulation"` (§22.1) survive the parse.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub struct Attr {
        /// The attribute name.
        pub name: String,
        /// The attribute value with character references decoded.
        pub value: String,
        /// The literal attribute source.
        pub raw: String,
    }

    /// One parsed element.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub struct Node {
        /// The element name.
        pub name: String,
        /// The attributes in document order.
        pub attrs: Vec<Attr>,
        /// The child elements in document order.
        pub children: Vec<Node>,
    }

    impl Node {
        /// The first attribute with this name.
        #[must_use]
        pub fn attr(&self, name: &str) -> Option<&Attr> {
            self.attrs.iter().find(|a| a.name == name)
        }

        /// The decoded value of the first attribute with this name.
        #[must_use]
        pub fn value(&self, name: &str) -> Option<&str> {
            self.attr(name).map(|a| a.value.as_str())
        }

        /// The literal source of the first attribute with this name.
        #[must_use]
        pub fn raw(&self, name: &str) -> Option<&str> {
            self.attr(name).map(|a| a.raw.as_str())
        }

        /// The child elements with this name, in document order.
        #[must_use]
        pub fn children_named(&self, name: &str) -> Vec<&Node> {
            self.children.iter().filter(|c| c.name == name).collect()
        }
    }

    struct Scanner<'a> {
        bytes: &'a [u8],
        pos: usize,
    }

    impl Scanner<'_> {
        fn peek(&self) -> Option<u8> {
            self.bytes.get(self.pos).copied()
        }

        fn starts_with(&self, prefix: &[u8]) -> bool {
            self.bytes[self.pos..].starts_with(prefix)
        }

        fn eat(&mut self, byte: u8) -> Result<(), SimError> {
            if self.peek() == Some(byte) {
                self.pos += 1;
                Ok(())
            } else {
                Err(config_err(format!(
                    "expected '{}' at byte {}",
                    byte as char, self.pos
                )))
            }
        }

        fn skip_ws(&mut self) {
            while matches!(
                self.peek(),
                Some(b' ') | Some(b'\t') | Some(b'\r') | Some(b'\n')
            ) {
                self.pos += 1;
            }
        }

        /// Skip whitespace, comments, processing instructions and the
        /// doctype; an internal DTD subset is refused.
        fn skip_trivia(&mut self) -> Result<(), SimError> {
            loop {
                self.skip_ws();
                if self.starts_with(b"<!--") {
                    self.scan_until(b"-->")?;
                } else if self.starts_with(b"<?") {
                    self.scan_until(b"?>")?;
                } else if self.starts_with(b"<!") {
                    if self.bytes[self.pos..].starts_with(b"<!DOCTYPE")
                        || self.bytes[self.pos..].starts_with(b"<!doctype")
                    {
                        let rest = &self.bytes[self.pos + 2..];
                        let bracket = rest.iter().position(|&b| b == b'[');
                        let gt = rest.iter().position(|&b| b == b'>');
                        if bracket.is_some_and(|b| gt.is_some_and(|g| b < g)) {
                            return Err(config_err("internal DTD subsets are not supported"));
                        }
                    }
                    self.scan_until(b">")?;
                } else {
                    return Ok(());
                }
            }
        }

        /// Advance past `terminator`, erroring at end of input.
        fn scan_until(&mut self, terminator: &[u8]) -> Result<(), SimError> {
            if let Some(offset) = self.bytes[self.pos..]
                .windows(terminator.len())
                .position(|w| w == terminator)
            {
                self.pos += offset + terminator.len();
                Ok(())
            } else {
                Err(config_err("unterminated comment, instruction or doctype"))
            }
        }

        fn name(&mut self) -> Result<String, SimError> {
            let start = self.pos;
            while let Some(c) = self.peek() {
                if c.is_ascii_alphanumeric() || matches!(c, b'-' | b'_' | b'.' | b':') {
                    self.pos += 1;
                } else {
                    break;
                }
            }
            if self.pos == start {
                return Err(config_err(format!("expected a name at byte {}", self.pos)));
            }
            std::str::from_utf8(&self.bytes[start..self.pos])
                .map(str::to_owned)
                .map_err(|_| config_err("invalid name"))
        }

        fn attribute(&mut self) -> Result<Attr, SimError> {
            let start = self.pos;
            let name = {
                let name_start = self.pos;
                while let Some(c) = self.peek() {
                    if c.is_ascii_whitespace() || matches!(c, b'=' | b'/' | b'>') {
                        break;
                    }
                    self.pos += 1;
                }
                if self.pos == name_start {
                    return Err(config_err(format!(
                        "expected an attribute name at byte {}",
                        self.pos
                    )));
                }
                std::str::from_utf8(&self.bytes[name_start..self.pos])
                    .map(str::to_owned)
                    .map_err(|_| config_err("invalid attribute name"))?
            };
            self.skip_ws();
            self.eat(b'=')?;
            self.skip_ws();
            let quote = self
                .peek()
                .ok_or_else(|| config_err("unterminated attribute"))?;
            if quote != b'"' && quote != b'\'' {
                return Err(config_err("attribute value must be quoted"));
            }
            self.pos += 1;
            let value_start = self.pos;
            loop {
                match self.peek() {
                    None => return Err(config_err("unterminated attribute value")),
                    Some(c) if c == quote => {
                        self.pos += 1;
                        break;
                    }
                    Some(_) => self.pos += 1,
                }
            }
            let value = decode_refs(
                std::str::from_utf8(&self.bytes[value_start..self.pos - 1])
                    .map_err(|_| config_err("invalid attribute value"))?,
            );
            let raw = std::str::from_utf8(&self.bytes[start..self.pos])
                .map(str::to_owned)
                .map_err(|_| config_err("invalid attribute source"))?;
            Ok(Attr { name, value, raw })
        }

        fn element(&mut self, depth: usize) -> Result<Node, SimError> {
            if depth > MAX_DEPTH {
                return Err(config_err("nesting deeper than the supported maximum"));
            }
            self.eat(b'<')?;
            let name = self.name()?;
            let mut attrs = Vec::new();
            loop {
                self.skip_ws();
                match self.peek() {
                    Some(b'/') => {
                        self.pos += 1;
                        self.eat(b'>')?;
                        return Ok(Node {
                            name,
                            attrs,
                            children: Vec::new(),
                        });
                    }
                    Some(b'>') => {
                        self.pos += 1;
                        break;
                    }
                    None => return Err(config_err(format!("unterminated <{name}>"))),
                    _ => attrs.push(self.attribute()?),
                }
            }
            let mut children = Vec::new();
            loop {
                if self.starts_with(b"</") {
                    break;
                }
                if self.peek().is_none() {
                    return Err(config_err(format!("unclosed <{name}>")));
                }
                if self.starts_with(b"<!--") {
                    self.scan_until(b"-->")?;
                } else if self.starts_with(b"<?") {
                    self.scan_until(b"?>")?;
                } else if self.peek() == Some(b'<') {
                    children.push(self.element(depth + 1)?);
                } else {
                    // Text content: skip it byte-wise; '<' is ASCII, so
                    // multi-byte UTF-8 sequences are never split.
                    while let Some(c) = self.peek() {
                        if c == b'<' {
                            break;
                        }
                        self.pos += 1;
                    }
                }
            }
            self.pos += 1; // '<'
            self.eat(b'/')?;
            let close_name = self.name()?;
            if close_name != name {
                return Err(config_err(format!("</{close_name}> closes <{name}>")));
            }
            self.skip_ws();
            self.eat(b'>')?;
            Ok(Node {
                name,
                attrs,
                children,
            })
        }
    }

    /// Decode the character references the config files use: the five
    /// named ones and decimal/hex numeric references. Unknown references
    /// pass through as written.
    fn decode_refs(text: &str) -> String {
        let mut out = String::with_capacity(text.len());
        let mut rest = text;
        while let Some(amp) = rest.find('&') {
            out.push_str(&rest[..amp]);
            let after = &rest[amp + 1..];
            let Some(semi) = after.find(';') else {
                out.push('&');
                rest = after;
                continue;
            };
            let entity = &after[..semi];
            match entity {
                "lt" => out.push('<'),
                "gt" => out.push('>'),
                "amp" => out.push('&'),
                "quot" => out.push('"'),
                "apos" => out.push('\''),
                _ => {
                    let numeric = entity
                        .strip_prefix("#x")
                        .or_else(|| entity.strip_prefix("#X"))
                        .and_then(|digits| u32::from_str_radix(digits, 16).ok())
                        .or_else(|| entity.strip_prefix('#').and_then(|d| d.parse::<u32>().ok()))
                        .and_then(char::from_u32);
                    match numeric {
                        Some(c) => out.push(c),
                        None => {
                            out.push('&');
                            out.push_str(entity);
                            out.push(';');
                        }
                    }
                    rest = &after[semi + 1..];
                    continue;
                }
            }
            rest = &after[semi + 1..];
        }
        out.push_str(rest);
        out
    }

    /// Parse a document: prolog trivia, one root element, trailing
    /// trivia.
    pub fn parse_document(text: &str) -> Result<Node, SimError> {
        let mut scanner = Scanner {
            bytes: text.as_bytes(),
            pos: 0,
        };
        scanner.skip_trivia()?;
        if scanner.peek() != Some(b'<') {
            return Err(config_err("expected the root element"));
        }
        let root = scanner.element(0)?;
        scanner.skip_trivia()?;
        if scanner.pos != scanner.bytes.len() {
            return Err(config_err("content after the root element"));
        }
        Ok(root)
    }
}

/// One parsed add-in manifest (§22.1).
///
/// The fixture grammar: any root element carrying the manifest
/// attributes — `Identifier` (required), `DllName`, `AppName` (the
/// stray-space spelling preserved in [`ManifestDoc::app_name_raw`]), the
/// seven flag attributes, `NeededAddIns` (comma-separated in the
/// fixture; the separator is not fixed by the spec), `AppExtName` and
/// `ExtendedApps`. Child content beyond the attributes is outside the
/// loader contract; the asset-type and translator facts are the
/// constants above.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ManifestDoc {
    /// The `Identifier`.
    pub identifier: String,
    /// The `DllName`, when present.
    pub dll_name: Option<String>,
    /// The decoded `AppName`, when present.
    pub app_name: Option<String>,
    /// The literal `AppName` attribute source, stray space included
    /// (§22.1: several files carry `AppName ="Simulation"`).
    pub app_name_raw: Option<String>,
    /// The flag attributes seen, in document order, with the values as
    /// written (`"1"`/`"0"`).
    pub flags: Vec<(String, String)>,
    /// The `NeededAddIns`, split on the fixture separator.
    pub needed_add_ins: Vec<String>,
    /// The `AppExtName`, when present.
    pub app_ext_name: Option<String>,
    /// The `ExtendedApps`, when present.
    pub extended_apps: Option<String>,
}

impl ManifestDoc {
    /// Parse one manifest.
    pub fn parse(text: &str) -> Result<Self, SimError> {
        let root = xml::parse_document(text)?;
        let identifier = root
            .value("Identifier")
            .map(str::to_owned)
            .ok_or_else(|| config_err("manifest without an Identifier"))?;
        let flags = root
            .attrs
            .iter()
            .filter(|a| MANIFEST_FLAGS.iter().any(|(name, _)| *name == a.name))
            .map(|a| (a.name.clone(), a.value.clone()))
            .collect();
        Ok(Self {
            identifier,
            dll_name: root.value("DllName").map(str::to_owned),
            app_name: root.value("AppName").map(str::to_owned),
            app_name_raw: root.raw("AppName").map(str::to_owned),
            flags,
            needed_add_ins: split_list(root.value("NeededAddIns").unwrap_or("")),
            app_ext_name: root.value("AppExtName").map(str::to_owned),
            extended_apps: root.value("ExtendedApps").map(str::to_owned),
        })
    }

    /// One of the seven flag attributes (§22.1): `"1"` is true, `"0"` is
    /// false and any other value, or an absent flag, is `None`.
    #[must_use]
    pub fn flag(&self, name: &str) -> Option<bool> {
        let value = &self.flags.iter().find(|(n, _)| n == name)?.1;
        match value.as_str() {
            "1" => Some(true),
            "0" => Some(false),
            _ => None,
        }
    }
}

/// Split a list attribute on the fixture separator (comma), trimming
/// whitespace and dropping empty items.
fn split_list(value: &str) -> Vec<String> {
    value
        .split(',')
        .map(str::trim)
        .filter(|item| !item.is_empty())
        .map(str::to_owned)
        .collect()
}

/// The dependency-respecting load order (§22.1): a topological order
/// over the manifests' `NeededAddIns`, keeping the declared order among
/// add-ins with no dependency between them. A needed name that is not
/// one of the given manifests is treated as loaded elsewhere by the
/// host. Duplicate identifiers and dependency cycles are contract
/// violations.
pub fn manifest_load_order(manifests: &[ManifestDoc]) -> Result<Vec<String>, SimError> {
    let mut positions: HashMap<&str, usize> = HashMap::new();
    for (i, manifest) in manifests.iter().enumerate() {
        if positions.insert(manifest.identifier.as_str(), i).is_some() {
            return Err(config_err(format!(
                "duplicate manifest identifier {}",
                manifest.identifier
            )));
        }
    }
    let mut placed = vec![false; manifests.len()];
    let mut order: Vec<String> = Vec::with_capacity(manifests.len());
    while order.len() < manifests.len() {
        let mut progress = false;
        for (i, manifest) in manifests.iter().enumerate() {
            if placed[i] {
                continue;
            }
            let waiting = manifest
                .needed_add_ins
                .iter()
                .any(|need| positions.get(need.as_str()).is_some_and(|&j| !placed[j]));
            if waiting {
                continue;
            }
            placed[i] = true;
            order.push(manifest.identifier.clone());
            progress = true;
        }
        if !progress {
            let stuck: Vec<&str> = manifests
                .iter()
                .enumerate()
                .filter(|(i, _)| !placed[*i])
                .map(|(_, m)| m.identifier.as_str())
                .collect();
            return Err(config_err(format!(
                "manifest dependency cycle among {stuck:?}"
            )));
        }
    }
    Ok(order)
}

/// The parsed application configuration (§22.1).
///
/// The fixture grammar for `Sim360.xml`: a root element (any name) with
/// a `Name` and a `NeededAddIns` attribute (comma-separated in the
/// fixture); the element name is the port's choice.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AppConfig {
    /// The declared application name.
    pub name: String,
    /// The needed add-ins.
    pub needed_add_ins: Vec<String>,
}

impl AppConfig {
    /// Parse an application configuration file.
    pub fn parse(text: &str) -> Result<Self, SimError> {
        let root = xml::parse_document(text)?;
        let name = root
            .value("Name")
            .map(str::to_owned)
            .ok_or_else(|| config_err("application configuration without a Name"))?;
        Ok(Self {
            name,
            needed_add_ins: split_list(root.value("NeededAddIns").unwrap_or("")),
        })
    }
}

/// One feature of a parsed feature pack (§22.2).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeatureDoc {
    /// The feature `Name`.
    pub name: String,
    /// `Default`, when set.
    pub default: Option<bool>,
    /// `Preview`, when set.
    pub preview: Option<bool>,
    /// `FeatureFlag`, when set.
    pub feature_flag: Option<String>,
    /// `CustomVisibilityCheck`, when set.
    pub custom_visibility_check: Option<String>,
}

/// One parsed feature pack (§22.2).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeaturePackDoc {
    /// The pack `Name`.
    pub name: String,
    /// The pack `Preview`, when set.
    pub preview: Option<bool>,
    /// The pack's features, in document order.
    pub features: Vec<FeatureDoc>,
}

/// Parse a boolean attribute value; `True`/`False` parse
/// case-insensitively and any other value is an error.
fn parse_bool(text: &str) -> Result<bool, SimError> {
    match text.to_ascii_lowercase().as_str() {
        "true" => Ok(true),
        "false" => Ok(false),
        _ => Err(config_err(format!(
            "'{text}' is not a True/False attribute value"
        ))),
    }
}

/// Parse the feature packs (§22.2).
///
/// The fixture grammar: a root element (any name) with `<FeaturePack>`
/// children carrying `Name` and an optional `Preview`, each with
/// `<Feature>` children carrying `Name` and optional `Default`,
/// `Preview`, `FeatureFlag` and `CustomVisibilityCheck`; unknown child
/// elements are ignored.
pub fn parse_feature_packs(text: &str) -> Result<Vec<FeaturePackDoc>, SimError> {
    let root = xml::parse_document(text)?;
    let mut packs = Vec::new();
    for pack in root.children_named("FeaturePack") {
        let name = pack
            .value("Name")
            .map(str::to_owned)
            .ok_or_else(|| config_err("feature pack without a Name"))?;
        let preview = pack.value("Preview").map(parse_bool).transpose()?;
        let mut features = Vec::new();
        for feature in pack.children_named("Feature") {
            let feature_name = feature
                .value("Name")
                .map(str::to_owned)
                .ok_or_else(|| config_err("feature without a Name"))?;
            features.push(FeatureDoc {
                name: feature_name,
                default: feature.value("Default").map(parse_bool).transpose()?,
                preview: feature.value("Preview").map(parse_bool).transpose()?,
                feature_flag: feature.value("FeatureFlag").map(str::to_owned),
                custom_visibility_check: feature.value("CustomVisibilityCheck").map(str::to_owned),
            });
        }
        packs.push(FeaturePackDoc {
            name,
            preview,
            features,
        });
    }
    Ok(packs)
}

/// One parsed fatigue material mapping (§22.3).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FatigueMaterialDoc {
    /// The physical material name.
    pub name: String,
    /// The `ProteinMaterialId`.
    pub protein_material_id: String,
}

/// Parse the fatigue materials (§22.3).
///
/// The fixture grammar: a root element (any name) with `<Material>`
/// children carrying `Name` and `ProteinMaterialId`; unknown child
/// elements are ignored. The loader enforces the §22.3 contract on top
/// of the grammar: every id is a `MaterialSim-<number>` and the ids run
/// contiguously upward in file order.
pub fn parse_fatigue_materials(text: &str) -> Result<Vec<FatigueMaterialDoc>, SimError> {
    let root = xml::parse_document(text)?;
    let mut materials = Vec::new();
    for material in root.children_named("Material") {
        materials.push(FatigueMaterialDoc {
            name: material
                .value("Name")
                .map(str::to_owned)
                .ok_or_else(|| config_err("fatigue material without a Name"))?,
            protein_material_id: material
                .value("ProteinMaterialId")
                .map(str::to_owned)
                .ok_or_else(|| config_err("fatigue material without a ProteinMaterialId"))?,
        });
    }
    let mut expected: Option<u32> = None;
    for material in &materials {
        let number = material
            .protein_material_id
            .strip_prefix("MaterialSim-")
            .and_then(|digits| digits.parse::<u32>().ok())
            .ok_or_else(|| {
                config_err(format!(
                    "bad ProteinMaterialId '{}'",
                    material.protein_material_id
                ))
            })?;
        if let Some(previous) = expected.filter(|&previous| number != previous + 1) {
            return Err(config_err(format!(
                "fatigue ids must run contiguously: {} follows {}",
                number, previous
            )));
        }
        expected = Some(number);
    }
    Ok(materials)
}

/// One entry of a parsed string table (§22.5).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StringEntry {
    /// The `commandName` lookup key.
    pub command_name: String,
    /// The `devLabel` English source text.
    pub dev_label: String,
    /// The `translation` localized text (empty in `en-US`).
    pub translation: String,
}

/// A parsed `StringTable/<locale>/<Module>.xml` file (§22.5).
#[derive(Debug)]
pub struct StringTable {
    entries: Vec<StringEntry>,
    index: HashMap<String, usize>,
    startup_running: bool,
}

impl StringTable {
    /// Parse a string table. The schema is fixed by §22.5: a `<Resource>`
    /// root whose children are all `<label>` elements carrying
    /// `commandName`, `devLabel` and `translation` (escaped-HTML markup
    /// decoded by the scanner); a later duplicate `commandName` replaces
    /// the earlier entry.
    pub fn parse(text: &str) -> Result<Self, SimError> {
        let root = xml::parse_document(text)?;
        if root.name != "Resource" {
            return Err(config_err(format!(
                "expected a <Resource> root, found <{}>",
                root.name
            )));
        }
        let mut table = Self {
            entries: Vec::new(),
            index: HashMap::new(),
            startup_running: false,
        };
        for child in &root.children {
            if child.name != "label" {
                return Err(config_err(format!(
                    "unexpected <{}> in the string table",
                    child.name
                )));
            }
            let entry = StringEntry {
                command_name: child
                    .value("commandName")
                    .map(str::to_owned)
                    .ok_or_else(|| config_err("string entry without a commandName"))?,
                dev_label: child
                    .value("devLabel")
                    .map(str::to_owned)
                    .ok_or_else(|| config_err("string entry without a devLabel"))?,
                translation: child
                    .value("translation")
                    .map(str::to_owned)
                    .ok_or_else(|| config_err("string entry without a translation"))?,
            };
            match table.index.get(&entry.command_name).copied() {
                Some(previous) => table.entries[previous] = entry,
                None => {
                    table
                        .index
                        .insert(entry.command_name.clone(), table.entries.len());
                    table.entries.push(entry);
                }
            }
        }
        Ok(table)
    }

    /// Whether start-up is still running (§22.5): while it is, the
    /// default is returned without a lookup.
    #[must_use]
    pub fn startup_running(&self) -> bool {
        self.startup_running
    }

    /// Set the start-up-running state.
    pub fn set_startup_running(&mut self, running: bool) {
        self.startup_running = running;
    }

    /// The entry for a key.
    #[must_use]
    pub fn entry(&self, key: &str) -> Option<&StringEntry> {
        self.index.get(key).map(|&i| &self.entries[i])
    }

    /// The §22.5 lookup applied to the parsed entries: while start-up is
    /// running the default is returned without a lookup; a missing key
    /// returns the caller's English default; an empty translation
    /// returns the table entry's own source text with the flag set and
    /// the default otherwise; a translation whose highest placeholder
    /// number exceeds the default's is stale (the host logs the warning)
    /// and returns the default; anything else returns the translation.
    #[must_use]
    pub fn get_localized_string(&self, key: &str, english_default: &str, flag_set: bool) -> String {
        let entry = self.entry(key);
        let outcome = string_lookup(
            self.startup_running,
            entry.is_none(),
            entry.is_some_and(|e| e.translation.is_empty()),
            flag_set,
            entry.map_or(0, |e| highest_placeholder(&e.translation)),
            highest_placeholder(english_default),
        );
        match outcome {
            LookupOutcome::Translation => entry.map_or_else(String::new, |e| e.translation.clone()),
            LookupOutcome::TableSourceText => {
                entry.map_or_else(String::new, |e| e.dev_label.clone())
            }
            _ => english_default.to_string(),
        }
    }
}

mod json {
    //! A minimal lossless JSON reader and writer for §22.4: object member
    //! order, string literals (escapes included) and number literals are
    //! preserved verbatim, so a parsed document writes back byte-for-byte
    //! apart from inter-token whitespace. Object keys are re-encoded with
    //! the standard minimal escapes.

    use super::{SimError, config_err};

    /// Nesting deeper than this is rejected; the material document is
    /// three levels deep.
    pub const MAX_DEPTH: usize = 64;

    /// A parsed JSON value.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub enum Json {
        /// The null literal.
        Null,
        /// A boolean.
        Bool(bool),
        /// A number, kept as the literal text.
        Number(String),
        /// A string, kept as the literal source including quotes and
        /// escapes.
        StringLit(String),
        /// An array.
        Array(Vec<Json>),
        /// An object, members in document order.
        Object(Vec<(String, Json)>),
    }

    impl Json {
        /// Object member lookup by key.
        #[must_use]
        pub fn get(&self, key: &str) -> Option<&Json> {
            match self {
                Json::Object(members) => members.iter().find(|(k, _)| k == key).map(|(_, v)| v),
                _ => None,
            }
        }

        /// The array items when this is an array.
        #[must_use]
        pub fn as_array(&self) -> Option<&[Json]> {
            match self {
                Json::Array(items) => Some(items),
                _ => None,
            }
        }

        /// The decoded text of a string literal.
        #[must_use]
        pub fn text(&self) -> Option<String> {
            match self {
                Json::StringLit(literal) => Some(decode_string_literal(literal)),
                _ => None,
            }
        }

        /// The value as `i64` when the number literal is an integer.
        #[must_use]
        pub fn as_i64(&self) -> Option<i64> {
            match self {
                Json::Number(literal) => literal.parse().ok(),
                _ => None,
            }
        }

        /// The value as `f64`.
        #[must_use]
        pub fn as_f64(&self) -> Option<f64> {
            match self {
                Json::Number(literal) => literal.parse().ok(),
                _ => None,
            }
        }
    }

    /// Decode a string literal's escapes (`\"`, `\\`, `\/`, `\b`, `\f`,
    /// `\n`, `\r`, `\t` and `\uXXXX` with surrogate pairs); unknown
    /// escapes pass through as written.
    fn decode_string_literal(literal: &str) -> String {
        let bytes = literal.as_bytes();
        let mut out = String::with_capacity(literal.len());
        let mut i = 1; // skip the opening quote
        while i < bytes.len() {
            match bytes[i] {
                b'"' => break,
                b'\\' => {
                    i += 1;
                    if i >= bytes.len() {
                        break;
                    }
                    match bytes[i] {
                        b'"' => out.push('"'),
                        b'\\' => out.push('\\'),
                        b'/' => out.push('/'),
                        b'b' => out.push('\u{8}'),
                        b'f' => out.push('\u{c}'),
                        b'n' => out.push('\n'),
                        b'r' => out.push('\r'),
                        b't' => out.push('\t'),
                        b'u' => {
                            if let Some((c, consumed)) = decode_unicode_escape(bytes, i + 1) {
                                out.push(c);
                                i += consumed;
                            }
                        }
                        _ => {
                            out.push('\\');
                            out.push(bytes[i] as char);
                        }
                    }
                }
                // Raw UTF-8: copy the whole sequence (continuation bytes
                // are >= 0x80).
                _ if bytes[i] >= 0x80 => {
                    let start = i;
                    i += 1;
                    while i < bytes.len() && bytes[i] >= 0x80 {
                        i += 1;
                    }
                    if let Ok(slice) = std::str::from_utf8(&bytes[start..i]) {
                        out.push_str(slice);
                    }
                }
                _ => out.push(bytes[i] as char),
            }
            i += 1;
        }
        out
    }

    /// Decode the `\uXXXX` escape starting at `pos` (the four hex
    /// digits), joining a surrogate pair when one follows; the returned
    /// count is the number of escape bytes consumed after the `u`.
    fn decode_unicode_escape(bytes: &[u8], pos: usize) -> Option<(char, usize)> {
        let hi = hex4(bytes, pos)?;
        let lo = hex4(bytes, pos + 6).filter(|&lo| {
            (0xD800..0xDC00).contains(&hi)
                && bytes.get(pos + 4) == Some(&b'\\')
                && bytes.get(pos + 5) == Some(&b'u')
                && (0xDC00..0xE000).contains(&lo)
        });
        if let Some(lo) = lo {
            let combined = 0x10000 + ((u32::from(hi) - 0xD800) << 10) + (u32::from(lo) - 0xDC00);
            return char::from_u32(combined).map(|c| (c, 10));
        }
        Some((char::from_u32(u32::from(hi)).unwrap_or('\u{fffd}'), 4))
    }

    fn hex4(bytes: &[u8], pos: usize) -> Option<u16> {
        let mut value = 0u16;
        for &b in bytes.get(pos..pos + 4)? {
            let digit = match b {
                b'0'..=b'9' => b - b'0',
                b'a'..=b'f' => b - b'a' + 10,
                b'A'..=b'F' => b - b'A' + 10,
                _ => return None,
            };
            value = value * 16 + u16::from(digit);
        }
        Some(value)
    }

    /// Encode an object key with the standard minimal escapes.
    fn encode_key(key: &str) -> String {
        let mut out = String::with_capacity(key.len() + 2);
        out.push('"');
        for c in key.chars() {
            match c {
                '"' => out.push_str("\\\""),
                '\\' => out.push_str("\\\\"),
                '\u{8}' => out.push_str("\\b"),
                '\u{c}' => out.push_str("\\f"),
                '\n' => out.push_str("\\n"),
                '\r' => out.push_str("\\r"),
                '\t' => out.push_str("\\t"),
                c if u32::from(c) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
                c => out.push(c),
            }
        }
        out.push('"');
        out
    }

    /// Serialize a value; string and number literals are written
    /// verbatim.
    #[must_use]
    pub fn to_text(value: &Json) -> String {
        let mut out = String::new();
        write_value(value, &mut out);
        out
    }

    fn write_value(value: &Json, out: &mut String) {
        match value {
            Json::Null => out.push_str("null"),
            Json::Bool(true) => out.push_str("true"),
            Json::Bool(false) => out.push_str("false"),
            Json::Number(literal) => out.push_str(literal),
            Json::StringLit(literal) => out.push_str(literal),
            Json::Array(items) => {
                out.push('[');
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    write_value(item, out);
                }
                out.push(']');
            }
            Json::Object(members) => {
                out.push('{');
                for (i, (key, item)) in members.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    out.push_str(&encode_key(key));
                    out.push(':');
                    write_value(item, out);
                }
                out.push('}');
            }
        }
    }

    struct Scanner<'a> {
        bytes: &'a [u8],
        pos: usize,
    }

    impl Scanner<'_> {
        fn peek(&self) -> Option<u8> {
            self.bytes.get(self.pos).copied()
        }

        fn skip_ws(&mut self) {
            while matches!(
                self.peek(),
                Some(b' ') | Some(b'\t') | Some(b'\r') | Some(b'\n')
            ) {
                self.pos += 1;
            }
        }

        fn literal(&mut self, word: &str) -> Result<(), SimError> {
            if self.bytes[self.pos..].starts_with(word.as_bytes()) {
                self.pos += word.len();
                Ok(())
            } else {
                Err(config_err("invalid JSON literal"))
            }
        }

        fn value(&mut self, depth: usize) -> Result<Json, SimError> {
            if depth > MAX_DEPTH {
                return Err(config_err("nesting deeper than the supported maximum"));
            }
            match self.peek() {
                Some(b'{') => self.object(depth),
                Some(b'[') => self.array(depth),
                Some(b'"') => Ok(Json::StringLit(self.string_literal()?)),
                Some(b't') => {
                    self.literal("true")?;
                    Ok(Json::Bool(true))
                }
                Some(b'f') => {
                    self.literal("false")?;
                    Ok(Json::Bool(false))
                }
                Some(b'n') => {
                    self.literal("null")?;
                    Ok(Json::Null)
                }
                Some(b'-') | Some(b'0'..=b'9') => self.number(),
                _ => Err(config_err(
                    "unexpected character where a JSON value belongs",
                )),
            }
        }

        fn object(&mut self, depth: usize) -> Result<Json, SimError> {
            self.pos += 1; // '{'
            let mut members = Vec::new();
            self.skip_ws();
            if self.peek() == Some(b'}') {
                self.pos += 1;
                return Ok(Json::Object(members));
            }
            loop {
                self.skip_ws();
                if self.peek() != Some(b'"') {
                    return Err(config_err("object key must be a string"));
                }
                let key = decode_string_literal(&self.string_literal()?);
                self.skip_ws();
                if self.peek() != Some(b':') {
                    return Err(config_err("expected ':' between object key and value"));
                }
                self.pos += 1;
                self.skip_ws();
                let value = self.value(depth + 1)?;
                members.push((key, value));
                self.skip_ws();
                match self.peek() {
                    Some(b',') => self.pos += 1,
                    Some(b'}') => {
                        self.pos += 1;
                        return Ok(Json::Object(members));
                    }
                    _ => return Err(config_err("expected ',' or '}' in object")),
                }
            }
        }

        fn array(&mut self, depth: usize) -> Result<Json, SimError> {
            self.pos += 1; // '['
            let mut items = Vec::new();
            self.skip_ws();
            if self.peek() == Some(b']') {
                self.pos += 1;
                return Ok(Json::Array(items));
            }
            loop {
                self.skip_ws();
                items.push(self.value(depth + 1)?);
                self.skip_ws();
                match self.peek() {
                    Some(b',') => self.pos += 1,
                    Some(b']') => {
                        self.pos += 1;
                        return Ok(Json::Array(items));
                    }
                    _ => return Err(config_err("expected ',' or ']' in array")),
                }
            }
        }

        fn number(&mut self) -> Result<Json, SimError> {
            let start = self.pos;
            if self.peek() == Some(b'-') {
                self.pos += 1;
            }
            while let Some(c) = self.peek() {
                let continues = c.is_ascii_digit()
                    || c == b'.'
                    || matches!(c, b'e' | b'E')
                    || (matches!(c, b'+' | b'-')
                        && matches!(self.bytes.get(self.pos - 1), Some(b'e' | b'E')));
                if !continues {
                    break;
                }
                self.pos += 1;
            }
            let text = std::str::from_utf8(&self.bytes[start..self.pos])
                .map_err(|_| config_err("invalid JSON number"))?;
            text.parse::<f64>()
                .map(|_| Json::Number(text.to_owned()))
                .map_err(|_| config_err("invalid JSON number"))
        }

        /// Scan one string literal, keeping the source slice including
        /// the quotes and escapes.
        fn string_literal(&mut self) -> Result<String, SimError> {
            let start = self.pos;
            self.pos += 1; // opening quote
            loop {
                let c = self
                    .peek()
                    .ok_or_else(|| config_err("unterminated JSON string"))?;
                self.pos += 1;
                match c {
                    b'"' => {
                        return std::str::from_utf8(&self.bytes[start..self.pos])
                            .map(str::to_owned)
                            .map_err(|_| config_err("invalid JSON string"));
                    }
                    b'\\' => {
                        let e = self
                            .peek()
                            .ok_or_else(|| config_err("unterminated escape"))?;
                        self.pos += 1;
                        if e == b'u' {
                            for _ in 0..4 {
                                let digit = self
                                    .peek()
                                    .ok_or_else(|| config_err("truncated \\u escape"))?;
                                if !digit.is_ascii_hexdigit() {
                                    return Err(config_err("invalid hex digit in \\u escape"));
                                }
                                self.pos += 1;
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
    }

    /// Parse a JSON document.
    pub fn parse(text: &str) -> Result<Json, SimError> {
        let mut scanner = Scanner {
            bytes: text.as_bytes(),
            pos: 0,
        };
        scanner.skip_ws();
        let value = scanner.value(0)?;
        scanner.skip_ws();
        if scanner.pos != scanner.bytes.len() {
            return Err(config_err("content after the JSON document"));
        }
        Ok(value)
    }
}

/// One `tcode` record of the material document (§22.4), viewed over the
/// lossless tree.
#[derive(Debug, Clone, PartialEq)]
pub struct MaterialTcode {
    /// The `TcodeId`.
    pub tcode_id: i64,
    /// The `Description` text, which can hold a date such as "22-JUN-20"
    /// or a text value.
    pub description: Option<String>,
    /// The optional `Name`.
    pub name: Option<String>,
    /// The optional `Labels`.
    pub labels: Vec<String>,
    /// The optional `Units`.
    pub units: Vec<String>,
    /// The optional `Values`, stored flat and row-major for tabular
    /// data, parsed from the stored number literals.
    pub values: Vec<f64>,
}

/// The §22.4 injection-molding material document (`material.json`),
/// read and written losslessly: the tree is kept verbatim and the typed
/// views read over it. Parsing validates the shape §22.4 fixes — the
/// root is a `tset` with integer `TsetId`/`TsetSubId` and `attributes`
/// holding `Description`, `Name` and a `Tcodes` array of `tcode` records
/// with integer `TcodeId`s; unknown members are preserved.
#[derive(Debug, Clone, PartialEq)]
pub struct MaterialDoc {
    tree: json::Json,
    tset_id: i64,
    tset_sub_id: i64,
    description: String,
    name: String,
    tcodes: Vec<MaterialTcode>,
}

impl MaterialDoc {
    /// Parse and shape-check `material.json`.
    pub fn parse(text: &str) -> Result<Self, SimError> {
        let tree = json::parse(text)?;
        let tset_id = tree
            .get("TsetId")
            .and_then(json::Json::as_i64)
            .ok_or_else(|| config_err("the material root needs an integer TsetId"))?;
        let tset_sub_id = tree
            .get("TsetSubId")
            .and_then(json::Json::as_i64)
            .ok_or_else(|| config_err("the material root needs an integer TsetSubId"))?;
        if tree.get("type").and_then(json::Json::text).as_deref() != Some(TSET_ROOT_TYPE) {
            return Err(config_err("the material root type must be \"tset\""));
        }
        let attributes = tree
            .get("attributes")
            .ok_or_else(|| config_err("the material root needs an attributes object"))?;
        let description = attributes
            .get("Description")
            .and_then(json::Json::text)
            .ok_or_else(|| config_err("attributes.Description must be a string"))?;
        let name = attributes
            .get("Name")
            .and_then(json::Json::text)
            .ok_or_else(|| config_err("attributes.Name must be a string"))?;
        let records = attributes
            .get("Tcodes")
            .and_then(json::Json::as_array)
            .ok_or_else(|| config_err("attributes.Tcodes must be an array"))?;
        let mut tcodes = Vec::with_capacity(records.len());
        for record in records {
            let tcode_id = record
                .get("TcodeId")
                .and_then(json::Json::as_i64)
                .ok_or_else(|| config_err("every tcode needs an integer TcodeId"))?;
            if record.get("type").and_then(json::Json::text).as_deref() != Some(TCODE_RECORD_TYPE) {
                return Err(config_err("every tcode record type must be \"tcode\""));
            }
            let attrs = record
                .get("attributes")
                .ok_or_else(|| config_err("every tcode needs an attributes object"))?;
            tcodes.push(MaterialTcode {
                tcode_id,
                description: optional_text(attrs, "Description")?,
                name: optional_text(attrs, "Name")?,
                labels: optional_string_array(attrs, "Labels")?,
                units: optional_string_array(attrs, "Units")?,
                values: optional_number_array(attrs, "Values")?,
            });
        }
        Ok(Self {
            tree,
            tset_id,
            tset_sub_id,
            description,
            name,
            tcodes,
        })
    }

    /// Serialize losslessly: member order, key text, string escapes and
    /// number literals are preserved; inter-token whitespace is
    /// normalized.
    #[must_use]
    pub fn to_text(&self) -> String {
        json::to_text(&self.tree)
    }

    /// The root `TsetId`.
    #[must_use]
    pub fn tset_id(&self) -> i64 {
        self.tset_id
    }

    /// The root `TsetSubId`.
    #[must_use]
    pub fn tset_sub_id(&self) -> i64 {
        self.tset_sub_id
    }

    /// The `attributes.Description`: the trade name and the manufacturer
    /// joined by a spaced colon (§22.4).
    #[must_use]
    pub fn description(&self) -> &str {
        &self.description
    }

    /// The `attributes.Name`: the fixed generic label naming the
    /// thermoplastics material class (§22.4).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The Tcode records, in file order.
    #[must_use]
    pub fn tcodes(&self) -> &[MaterialTcode] {
        &self.tcodes
    }

    /// The record with this `TcodeId`.
    #[must_use]
    pub fn find_tcode(&self, tcode_id: i64) -> Option<&MaterialTcode> {
        self.tcodes.iter().find(|t| t.tcode_id == tcode_id)
    }
}

/// An optional string attribute of a tcode record.
fn optional_text(attrs: &json::Json, key: &str) -> Result<Option<String>, SimError> {
    match attrs.get(key) {
        None => Ok(None),
        Some(value) => value
            .text()
            .map(Some)
            .ok_or_else(|| config_err(format!("{key} must be a string"))),
    }
}

/// An optional string-array attribute of a tcode record.
fn optional_string_array(attrs: &json::Json, key: &str) -> Result<Vec<String>, SimError> {
    match attrs.get(key) {
        None => Ok(Vec::new()),
        Some(json::Json::Array(items)) => items
            .iter()
            .map(|item| {
                item.text()
                    .ok_or_else(|| config_err(format!("{key} must hold strings")))
            })
            .collect(),
        Some(_) => Err(config_err(format!("{key} must be an array"))),
    }
}

/// An optional number-array attribute of a tcode record.
fn optional_number_array(attrs: &json::Json, key: &str) -> Result<Vec<f64>, SimError> {
    match attrs.get(key) {
        None => Ok(Vec::new()),
        Some(json::Json::Array(items)) => items
            .iter()
            .map(|item| {
                item.as_f64()
                    .ok_or_else(|| config_err(format!("{key} must hold numbers")))
            })
            .collect(),
        Some(_) => Err(config_err(format!("{key} must be an array"))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn manifest_table_is_a_dag_over_known_names() {
        // Every needed name is either another manifest identifier or a
        // known external add-in.
        let known_external: [&str; 21] = [
            "Scene",
            "CommonData",
            "Component",
            "Body",
            "EntityTracking",
            "ScalarisDataModel",
            "Fusion",
            "NeutronProducer",
            "BaseCloudAPIService",
            "NuCommands",
            "ClientComponents",
            "NuComponents",
            "FusionCompanion",
            "FusionUI",
            "NuBase",
            "DesignVariations",
            "DesignVariationsUI",
            "XLayer",
            "FusionXLayer",
            "TypeScript_Core",
            "Fusion360",
        ];
        for row in MANIFEST_ROWS {
            for need in row.needed {
                let in_table = MANIFEST_ROWS.iter().any(|r| r.identifier == *need);
                let external = known_external.contains(need);
                assert!(in_table || external, "{need}");
            }
        }
        // No self-dependency and no cycle (DFS over the declared needs).
        for row in MANIFEST_ROWS {
            assert!(!row.needed.contains(&row.identifier));
        }
        let mut state = std::collections::HashMap::<&str, u8>::new();
        fn visit<'a>(
            id: &'a str,
            state: &mut std::collections::HashMap<&'a str, u8>,
        ) -> Result<(), ()> {
            match state.get(id) {
                Some(1) => return Err(()),
                Some(2) => return Ok(()),
                None => {}
                _ => unreachable!(),
            }
            state.insert(id, 1);
            if let Some(row) = MANIFEST_ROWS.iter().find(|r| r.identifier == id) {
                for need in row.needed {
                    visit(need, state)?;
                }
            }
            state.insert(id, 2);
            Ok(())
        }
        for row in MANIFEST_ROWS {
            assert!(visit(row.identifier, &mut state).is_ok());
        }
    }

    #[test]
    fn manifest_special_cases() {
        // SimAPITests needs nothing.
        let api = MANIFEST_ROWS
            .iter()
            .find(|r| r.identifier == "SimAPITests")
            .unwrap();
        assert!(api.needed.is_empty());
        // SimLMVProducer: server producer add-in, no AppName, no
        // IsCoreAddIn.
        let lmv = MANIFEST_ROWS
            .iter()
            .find(|r| r.identifier == "SimLMVProducer")
            .unwrap();
        assert!(lmv.flags.contains("producer"));
        assert!(lmv.flags.contains("no AppName"));
        assert_eq!(lmv.needed, ["CommonData", "Component", "Body"]);
        // the API layer extension attributes.
        assert_eq!(SIM_X_LAYER_APP_EXT_NAME, "the API layer");
        assert_eq!(SIM_X_LAYER_EXTENDED_APPS, "Simulation");
        // The stray-space literal is kept.
        assert_eq!(APP_NAME_ATTR_LITERAL, "AppName =\"Simulation\"");
    }

    #[test]
    fn app_config_facts() {
        assert_eq!(APP_CONFIG_FILE, "Application/Configuration/Sim360.xml");
        assert_eq!(SIM_APP_NAME, "Simulation");
        assert_eq!(SIM_APP_NEEDS, ["Fusion360"]);
        assert_eq!(SIM_COMMON_ASSET_TYPE, "SimStudiesAssetType");
        assert_eq!(BASE_SERVER_ASSET_TYPE, "Neutron3DAssetType");
        assert_eq!(DEFAULT_DOC_TYPE, "FusionDocType");
        assert_eq!(COMMENTED_OUT_ASSET_TYPE, "SimCaseAssetType");
    }

    #[test]
    fn deployed_copy_counts() {
        // The deployed set is the full set minus the five excluded
        // identifiers: 30 manifests, plus the three extra files = 33.
        assert_eq!(MANIFEST_ROWS.len(), 35);
        assert_eq!(DEPLOYED_EXCLUDED.len(), 5);
        assert_eq!(
            MANIFEST_ROWS.len() - DEPLOYED_EXCLUDED.len(),
            DEPLOYED_MANIFEST_COUNT
        );
        assert_eq!(DEPLOYED_TOTAL_FILES, DEPLOYED_MANIFEST_COUNT + 3);
        // The excluded identifiers are all present in the full set.
        for id in DEPLOYED_EXCLUDED {
            assert!(MANIFEST_ROWS.iter().any(|r| r.identifier == id));
        }
    }

    #[test]
    fn feature_pack_structure() {
        assert_eq!(FEATURE_PACKS.len(), 2);
        let sim = &FEATURE_PACKS[0];
        assert_eq!(sim.name, "simulation");
        assert_eq!(sim.preview, Some(false));
        let results = &sim.features[0];
        assert_eq!(results.name, "new-sim-results-ui");
        assert_eq!(results.default, Some(true));
        assert_eq!(results.preview, Some(false));
        assert_eq!(
            results.feature_flag,
            Some("sim-fea-results-on-dora-as-private-preview")
        );
        assert_eq!(
            results.custom_visibility_check,
            Some("ResultsOnDoraFlagEnabled")
        );
        let ent = &FEATURE_PACKS[1];
        assert_eq!(ent.name, "sim-unlimited-extension");
        assert_eq!(ent.preview, None);
        assert_eq!(ent.features[0].name, "sim-unlimited-extension-solve");
        assert_eq!(ent.features[0].default, None);
        assert_eq!(ent.features[0].preview, Some(false));
    }

    #[test]
    fn fatigue_materials_are_contiguous_in_file_order() {
        assert_eq!(FATIGUE_MATERIALS.len(), 54);
        assert_eq!(
            FATIGUE_MATERIALS.len() as u32,
            FATIGUE_ID_LAST - FATIGUE_ID_FIRST + 1
        );
        // The first and last mappings, and the contiguity of the ids in
        // file order.
        assert_eq!(
            FATIGUE_MATERIALS[0],
            ("5083_87_COLD_FORMED", "MaterialSim-200")
        );
        assert_eq!(FATIGUE_MATERIALS[53], ("SAE9262_271_QT", "MaterialSim-253"));
        for (i, (_, id)) in FATIGUE_MATERIALS.iter().enumerate() {
            let n: u32 = id.strip_prefix("MaterialSim-").unwrap().parse().unwrap();
            assert_eq!(n, FATIGUE_ID_FIRST + i as u32);
        }
    }

    #[test]
    fn date_epoch_round_trips() {
        // The spec's two example dates.
        assert_eq!(date_text_to_epoch_ms("22-JUN-20"), Some(EPOCH_MS_22JUN20));
        assert_eq!(date_text_to_epoch_ms("01-Jul-32"), Some(EPOCH_MS_01JUL32));
        // The reverse conversion lands on the same civil dates.
        assert_eq!(epoch_ms_to_ymd(EPOCH_MS_22JUN20), (2020, 6, 22));
        assert_eq!(epoch_ms_to_ymd(EPOCH_MS_01JUL32), (2032, 7, 1));
        // The month match is case-insensitive; malformed input fails.
        assert_eq!(
            date_text_to_epoch_ms("22-Jun-20"),
            date_text_to_epoch_ms("22-JUN-20")
        );
        assert_eq!(date_text_to_epoch_ms("22-JUNX-20"), None);
        assert_eq!(date_text_to_epoch_ms("22-JUN-20-00"), None);
        assert_eq!(date_text_to_epoch_ms("32-JUN-20"), None);
    }

    #[test]
    fn default_process_settings() {
        // Melt 493.15 K is 220 C; mold 323.15 K is 50 C.
        assert_eq!(MELT_TCODE, 11002);
        assert_eq!(MOLD_TCODE, 11108);
        assert_eq!(kelvin_to_celsius(MELT_K), 220.0);
        assert_eq!(kelvin_to_celsius(MOLD_K), 50.0);
    }

    #[test]
    fn tcode_index_rows() {
        // The index covers ranges expanded; the 1940-1945 data-detail
        // flags row expands to six codes.
        let flags_row = TCODE_INDEX
            .iter()
            .find(|r| r.codes.first() == Some(&1940))
            .unwrap();
        assert_eq!(flags_row.codes.len(), 6);
        // The process-setting tcodes are indexed.
        assert!(TCODE_INDEX.iter().any(|r| r.codes.contains(&MELT_TCODE)));
        assert!(TCODE_INDEX.iter().any(|r| r.codes.contains(&MOLD_TCODE)));
        // The identity row starts at material id 16972 (tcodes 1991-1999).
        let identity = TCODE_INDEX
            .iter()
            .find(|r| r.codes.first() == Some(&1991))
            .unwrap();
        assert_eq!(identity.codes.len(), 9);
        assert!(identity.meaning.contains("16972"));
    }

    #[test]
    fn string_table_inventory_arithmetic() {
        // 6 locales with 33 modules plus 5 locales with 38 modules =
        // 388 files; hr-HR has none.
        assert_eq!(LOCALE_FOLDERS.len(), 12);
        assert_eq!(MODULE_LOCALES_33.len() + MODULE_LOCALES_38.len() + 1, 12);
        assert_eq!(
            MODULE_LOCALES_33.len() * 33 + MODULE_LOCALES_38.len() * 38,
            TOTAL_SIM_FILES
        );
        assert_eq!(EXTRA_CFD_MODULES.len(), 5);
        assert_eq!(38 - 33, EXTRA_CFD_MODULES.len());
        assert_eq!(EMPTY_LOCALE, "hr-HR");
    }

    #[test]
    fn labels_per_module_sum_to_the_locale_total() {
        assert_eq!(LABELS_PER_MODULE.len(), 33);
        let total: usize = LABELS_PER_MODULE.iter().map(|(_, n)| n).sum();
        assert_eq!(total, LABELS_PER_33_LOCALE);
        // Spot checks against the spec counts.
        assert!(LABELS_PER_MODULE.contains(&("the common simulation UI", 1195)));
        assert!(LABELS_PER_MODULE.contains(&("the solver setup objects", 956)));
        assert!(LABELS_PER_MODULE.contains(&("the reference unit tests", 1)));
        assert!(LABELS_PER_MODULE.contains(&("the package translator", 2)));
        // The 38-module locales add 382 labels (8,583 − 8,201).
        assert_eq!(LABELS_PER_38_LOCALE - LABELS_PER_33_LOCALE, 382);
    }

    #[test]
    fn label_attributes_and_placeholders() {
        assert_eq!(LABEL_ATTRIBUTES, ["commandName", "devLabel", "translation"]);
        assert_eq!(PLACEHOLDER_FORMS.len(), 6);
        assert!(PLACEHOLDER_FORMS.contains(&"%1$.3f"));
        assert!(PLACEHOLDER_FORMS.contains(&"%%"));
        // The highest placeholder number.
        assert_eq!(highest_placeholder("%1% and %2%"), 2);
        assert_eq!(highest_placeholder("%1$.3f"), 1);
        assert_eq!(highest_placeholder("%3% then %1$"), 3);
        assert_eq!(highest_placeholder("%s%"), 0);
        assert_eq!(highest_placeholder("%s"), 0);
        assert_eq!(highest_placeholder("100%% done"), 0);
        assert_eq!(highest_placeholder("plain"), 0);
    }

    #[test]
    fn lookup_rule_precedence() {
        // Start-up running: default without a lookup.
        assert_eq!(
            string_lookup(true, true, true, true, 5, 1),
            LookupOutcome::EnglishDefaultNoLookup
        );
        // Missing key: English default.
        assert_eq!(
            string_lookup(false, true, false, false, 0, 0),
            LookupOutcome::EnglishDefault
        );
        // Empty translation: table source text with the flag, default
        // without it.
        assert_eq!(
            string_lookup(false, false, true, true, 0, 0),
            LookupOutcome::TableSourceText
        );
        assert_eq!(
            string_lookup(false, false, true, false, 0, 0),
            LookupOutcome::EmptyTranslationEnglishDefault
        );
        // Stale: highest placeholder number larger than the default's.
        assert_eq!(
            string_lookup(false, false, false, false, 2, 1),
            LookupOutcome::StaleWarningEnglishDefault
        );
        // Lower is not caught: the translation is used.
        assert_eq!(
            string_lookup(false, false, false, false, 1, 2),
            LookupOutcome::Translation
        );
        assert_eq!(
            string_lookup(false, false, false, false, 1, 1),
            LookupOutcome::Translation
        );
    }

    #[test]
    fn case_and_model_name_keys() {
        assert_eq!(API_CASE_NAME_KEYS.len(), 8);
        assert_eq!(EXTRA_CASE_NAME_KEYS.len(), 13);
        assert!(API_CASE_NAME_KEYS.contains(&"SimCaseNameLSS"));
        assert!(API_CASE_NAME_KEYS.contains(&"SimCaseNameGenerative"));
        assert!(EXTRA_CASE_NAME_KEYS.contains(&"SimCaseNameRTSS"));
        assert_eq!(MODEL_NAME_KEYS.len(), 3);
        assert!(MODEL_NAME_KEYS.contains(&"SimulationModelName"));
        // Each study format has one %1% (the running number).
        assert_eq!(highest_placeholder("%1%"), 1);
    }

    #[test]
    fn scientific_notation_key_set() {
        let keys = scientific_notation_keys();
        // 8 above + 8 below + 10 precision base keys, each with a `b`
        // comma-decimal variant.
        assert_eq!(keys.len(), 52);
        assert!(keys.contains(&"ScientificAboveValue1".to_owned()));
        assert!(keys.contains(&"ScientificAboveValue8".to_owned()));
        assert!(keys.contains(&"ScientificBelowValue8".to_owned()));
        assert!(keys.contains(&"ScientificPrecisionValue0".to_owned()));
        assert!(keys.contains(&"ScientificPrecisionValue9".to_owned()));
        assert!(keys.contains(&"ScientificAboveValue1b".to_owned()));
        assert!(keys.contains(&"ScientificPrecisionValue0b".to_owned()));
        // No duplicates.
        let mut sorted = keys.clone();
        sorted.sort();
        let before = sorted.len();
        sorted.dedup();
        assert_eq!(before, sorted.len());
    }

    #[test]
    fn setup_rules_cover_the_areas() {
        assert!(!SETUP_RULES.is_empty());
        let areas: Vec<&str> = SETUP_RULES.iter().map(|r| r.area).collect();
        for area in [
            "Loads",
            "Structural pre-check",
            "Thermal",
            "Modal",
            "Materials (UI)",
            "Mesh",
        ] {
            assert!(areas.contains(&area), "{area}");
        }
        // The single-load-per-kind rule and its keys.
        let loads = SETUP_RULES
            .iter()
            .find(|r| r.rule.starts_with("Only one load of a kind"))
            .unwrap();
        assert!(loads.keys.contains(&"SimBodyLoadAlreadyExists"));
        assert!(loads.keys.contains(&"SimBodyLoadAlreadyExistsWarning"));
        // The generative rows are reference-only; their keys are kept.
        assert!(
            SETUP_RULES
                .iter()
                .any(|r| r.keys.contains(&"SimGenNoPreserves"))
        );
        // The wildcard keys are kept verbatim.
        assert!(
            SETUP_RULES
                .iter()
                .any(|r| r.keys.contains(&"SimFDHeat*AssignedToSamePart"))
        );
        assert!(SETUP_RULES.iter().any(|r| r.keys.contains(&"Nonlinear_*")));
    }

    #[test]
    fn report_key_counts() {
        // 494 definitions across the ten modules; 474 distinct keys.
        let total: usize = REPORT_KEY_MODULE_COUNTS.iter().map(|(_, n)| n).sum();
        assert_eq!(total, 494);
        assert_eq!(REPORT_KEY_MODULE_COUNTS.len(), 10);
        assert_eq!(REPORT_KEY_DISTINCT, 474);
        assert!(REPORT_KEY_MODULE_COUNTS.contains(&("the solver setup objects", 292)));
        assert!(REPORT_KEY_MODULE_COUNTS.contains(&("the solver setup UI", 84)));
        // The dialog options keep the file's spelling.
        assert_eq!(REPORT_KEY_DIALOG_OPTIONS.len(), 5);
        assert!(REPORT_KEY_DIALOG_OPTIONS.contains(&"SimReportFormatHTMLEmbededImages"));
        assert_eq!(REPORT_ITEM_PREFIX, "SimReportItem");
        assert_eq!(
            REPORT_OUT_OF_DATE_WARNING,
            "SimReportResultOutOfDateWarning"
        );
    }

    // -- Config loaders (§22) ------------------------------------------------

    #[test]
    fn xml_keeps_literal_attribute_spelling() {
        // §22.1: several files carry the stray-space spelling; the
        // loader keeps the literal rather than the summary.
        let doc = ManifestDoc::parse(
            r#"<?xml version="1.0" encoding="utf-8"?><!-- generated -->
               <AddIn Identifier="SimLinearStaticStress"
                      AppName ="Simulation"
                      IsAppExtension="1"/>"#,
        )
        .unwrap();
        assert_eq!(doc.app_name_raw.as_deref(), Some(APP_NAME_ATTR_LITERAL));
        assert_eq!(doc.app_name.as_deref(), Some("Simulation"));
        assert_eq!(doc.flag("IsAppExtension"), Some(true));

        // Character references decode; unknown ones pass through.
        let root = xml::parse_document(
            r#"<R A="&lt;b&gt;&#10;&amp;&quot;&apos;&#65;&#x42;&unknown;" B='single'/>"#,
        )
        .unwrap();
        assert_eq!(
            root.value("A"),
            Some(
                "<b>\n&\"'AB&unknown;" /* trailing ; is part of the pass-through */
            )
        );
        assert_eq!(root.value("B"), Some("single"));

        // A doctype with an internal subset is refused; a plain one is
        // skipped.
        assert!(xml::parse_document("<!DOCTYPE R [ <!ATTLIST R A CDATA #IMPLIED> ]><R/>").is_err());
        assert!(xml::parse_document("<!DOCTYPE R><R/>").is_ok());

        // Malformed input fails cleanly.
        assert!(xml::parse_document(r#"<AddIn Identifier="x""#).is_err());
        assert!(xml::parse_document("<A><B></C></A>").is_err());
        assert!(xml::parse_document("<R/><trailing/>").is_err());
    }

    #[test]
    fn manifest_parse_keeps_spec_facts() {
        // SimLMVProducer (§22.1): IsServerAddIn="1" and
        // IsProducerAddIn="1", no AppName and no IsCoreAddIn.
        let lmv = ManifestDoc::parse(
            r#"<AddIn DllName="the viewer producer" Identifier="SimLMVProducer"
                      IsServerAddIn="1" IsProducerAddIn="1"
                      NeededAddIns="CommonData, Component, Body"/>"#,
        )
        .unwrap();
        assert_eq!(
            lmv.flag("IsServerAddIn"),
            Some(LMV_PRODUCER_IS_SERVER_ADD_IN)
        );
        assert_eq!(
            lmv.flag("IsProducerAddIn"),
            Some(LMV_PRODUCER_IS_PRODUCER_ADD_IN)
        );
        assert_eq!(lmv.flag("IsCoreAddIn"), None);
        assert_eq!(lmv.app_name, None);
        assert_eq!(lmv.dll_name.as_deref(), Some("the viewer producer"));
        assert_eq!(
            lmv.needed_add_ins,
            vec!["CommonData".to_owned(), "Component".into(), "Body".into()]
        );

        // TypeScript_Sim sets IsCoreAddIn="1"; an absent flag and a
        // non-binary value read as None.
        let ts =
            ManifestDoc::parse(r#"<AddIn Identifier="TypeScript_Sim" IsCoreAddIn="1"/>"#).unwrap();
        assert_eq!(ts.flag("IsCoreAddIn"), Some(TYPESCRIPT_SIM_IS_CORE_ADD_IN));
        assert_eq!(ts.flag("IsUIAddIn"), None);
        let odd = ManifestDoc::parse(r#"<AddIn Identifier="X" IsUIAddIn="maybe"/>"#).unwrap();
        assert_eq!(odd.flag("IsUIAddIn"), None);

        // the API layer carries the extension attributes (§22.1).
        let xlayer = ManifestDoc::parse(
            r#"<AddIn Identifier="the API layer" IsAppExtension="1"
                      AppExtName="the API layer" ExtendedApps="Simulation"/>"#,
        )
        .unwrap();
        assert_eq!(
            xlayer.app_ext_name.as_deref(),
            Some(SIM_X_LAYER_APP_EXT_NAME)
        );
        assert_eq!(
            xlayer.extended_apps.as_deref(),
            Some(SIM_X_LAYER_EXTENDED_APPS)
        );

        // NeededAddIns splits on the fixture separator.
        let needed = ManifestDoc::parse(
            r#"<AddIn Identifier="SimBaseUI" NeededAddIns="Scene, NuCommands, the base simulation layer"/>"#,
        )
        .unwrap();
        assert_eq!(
            needed.needed_add_ins,
            vec![
                "Scene".to_owned(),
                "NuCommands".into(),
                "the base simulation layer".into()
            ]
        );

        // A manifest without an Identifier is a contract violation.
        let err =
            ManifestDoc::parse(r#"<AddIn DllName="the base simulation layer"/>"#).unwrap_err();
        assert_eq!(err.code(), ErrorCode::Unexpected);
    }

    #[test]
    fn manifest_load_order_is_topological_and_stable() {
        let doc = |identifier: &str, needed: &str| {
            ManifestDoc::parse(&format!(
                r#"<AddIn Identifier="{identifier}" NeededAddIns="{needed}"/>"#
            ))
            .unwrap()
        };
        // Dependencies come first; the declared order breaks ties.
        let manifests = vec![
            doc(
                "the common simulation layer",
                "Scene, the base simulation layer",
            ),
            doc("the base simulation layer", "Scene, CommonData"),
            doc("SimStructuralAttributes", "the common simulation layer"),
        ];
        assert_eq!(
            manifest_load_order(&manifests).unwrap(),
            vec![
                "the base simulation layer",
                "the common simulation layer",
                "SimStructuralAttributes"
            ]
            .into_iter()
            .map(str::to_owned)
            .collect::<Vec<_>>()
        );
        // Independent add-ins keep the declared order.
        let independent = vec![doc("SimA", ""), doc("SimB", "")];
        assert_eq!(
            manifest_load_order(&independent).unwrap(),
            vec!["SimA".to_owned(), "SimB".to_owned()]
        );
        // A cycle is a contract violation.
        let cyclic = vec![doc("A", "B"), doc("B", "A")];
        assert!(manifest_load_order(&cyclic).is_err());
        // Duplicate identifiers are a contract violation.
        let duplicate = vec![doc("A", ""), doc("A", "")];
        assert!(manifest_load_order(&duplicate).is_err());
    }

    #[test]
    fn app_config_matches_the_sim360_facts() {
        // §22.1: Sim360.xml declares the "Simulation" application,
        // which needs Fusion360.
        let config = AppConfig::parse(
            r#"<?xml version="1.0"?><Application Name="Simulation" NeededAddIns="Fusion360"/>"#,
        )
        .unwrap();
        assert_eq!(config.name, SIM_APP_NAME);
        assert_eq!(config.needed_add_ins, SIM_APP_NEEDS);
        assert_eq!(APP_CONFIG_FILE, "Application/Configuration/Sim360.xml");
        // A configuration without a Name is a contract violation.
        assert!(AppConfig::parse("<Application NeededAddIns=\"Fusion360\"/>").is_err());
    }

    #[test]
    fn feature_packs_parse_matches_the_spec_facts() {
        // The fixture grammar mirrors the §22.2 table; the parsed docs
        // must agree with the static table above.
        let packs = parse_feature_packs(
            r#"<?xml version="1.0"?><FeaturePacks>
                 <FeaturePack Name="simulation" Preview="False">
                   <Feature Name="new-sim-results-ui" Default="True" Preview="False"
                            FeatureFlag="sim-fea-results-on-dora-as-private-preview"
                            CustomVisibilityCheck="ResultsOnDoraFlagEnabled"/>
                 </FeaturePack>
                 <FeaturePack Name="sim-unlimited-extension">
                   <Feature Name="sim-unlimited-extension-solve" Preview="False"/>
                 </FeaturePack>
               </FeaturePacks>"#,
        )
        .unwrap();
        assert_eq!(packs.len(), FEATURE_PACKS.len());
        for (expected, parsed) in FEATURE_PACKS.iter().zip(&packs) {
            assert_eq!(parsed.name, expected.name);
            assert_eq!(parsed.preview, expected.preview);
            assert_eq!(parsed.features.len(), expected.features.len());
            for (want, got) in expected.features.iter().zip(&parsed.features) {
                assert_eq!(got.name, want.name);
                assert_eq!(got.default, want.default);
                assert_eq!(got.preview, want.preview);
                assert_eq!(got.feature_flag.as_deref(), want.feature_flag);
                assert_eq!(
                    got.custom_visibility_check.as_deref(),
                    want.custom_visibility_check
                );
            }
        }
        // A non-boolean attribute value is a contract violation.
        assert!(parse_feature_packs(
            r#"<FeaturePacks><FeaturePack Name="p"><Feature Name="f" Default="yes"/></FeaturePack></FeaturePacks>"#
        )
        .is_err());
        // A pack without a Name is a contract violation.
        assert!(parse_feature_packs(r#"<FeaturePacks><FeaturePack/></FeaturePacks>"#).is_err());
    }

    #[test]
    fn fatigue_materials_parse_and_check_contiguity() {
        // Build the fixture from the static table (§22.3) and check the
        // loader reproduces it: 54 materials, ids contiguous from
        // MaterialSim-200 to MaterialSim-253 in file order.
        let mut text = String::from("<FatigueMaterials>");
        for (name, id) in FATIGUE_MATERIALS {
            text.push_str(&format!(
                r#"<Material Name="{name}" ProteinMaterialId="{id}"/>"#
            ));
        }
        text.push_str("</FatigueMaterials>");
        let materials = parse_fatigue_materials(&text).unwrap();
        assert_eq!(materials.len(), FATIGUE_MATERIALS.len());
        assert_eq!(materials.len(), 54);
        for (expected, parsed) in FATIGUE_MATERIALS.iter().zip(&materials) {
            assert_eq!(parsed.name, expected.0);
            assert_eq!(parsed.protein_material_id, expected.1);
        }
        let first_number: u32 = materials
            .first()
            .unwrap()
            .protein_material_id
            .strip_prefix("MaterialSim-")
            .unwrap()
            .parse()
            .unwrap();
        let last_number: u32 = materials
            .last()
            .unwrap()
            .protein_material_id
            .strip_prefix("MaterialSim-")
            .unwrap()
            .parse()
            .unwrap();
        assert_eq!(first_number, FATIGUE_ID_FIRST);
        assert_eq!(last_number, FATIGUE_ID_LAST);

        // A gap or a foreign id prefix breaks the §22.3 contract.
        let gapped = "<FatigueMaterials><Material Name=\"A\" ProteinMaterialId=\"MaterialSim-200\"/><Material Name=\"B\" ProteinMaterialId=\"MaterialSim-202\"/></FatigueMaterials>";
        assert!(parse_fatigue_materials(gapped).is_err());
        let foreign = "<FatigueMaterials><Material Name=\"A\" ProteinMaterialId=\"MaterialX-200\"/></FatigueMaterials>";
        assert!(parse_fatigue_materials(foreign).is_err());
    }

    fn string_table_fixture() -> String {
        String::from(
            r#"<?xml version="1.0" encoding="utf-8"?>
<Resource>
  <label commandName="SimNoStructuralConstraintDefined"
         devLabel="At least one &lt;b&gt;constraint&lt;/b&gt; is required for load case %1%."
         translation="Mindestens eine constraint für Lastfall %1%."/>
  <label commandName="SimLoadMagnitudeMustBeNonZero"
         devLabel="The magnitude must be non-zero."
         translation=""/>
  <label commandName="SimPointMassInvalidMass"
         devLabel="Enter %1% or a larger mass."
         translation="Gib %2% ein."/>
  <label commandName="SimOnlyOneGravityAllowed"
         devLabel="Only one gravity load is allowed."
         translation="Nur eine Schwerkraftlast erlaubt."/>
</Resource>"#,
        )
    }

    #[test]
    fn string_table_parse_decodes_markup() {
        let table = StringTable::parse(&string_table_fixture()).unwrap();
        // The escaped-HTML markup and the line-feed reference decode.
        let entry = table.entry("SimNoStructuralConstraintDefined").unwrap();
        assert_eq!(
            entry.dev_label,
            "At least one <b>constraint</b> is required for load case %1%."
        );
        assert_eq!(
            entry.translation,
            "Mindestens eine constraint für Lastfall %1%."
        );
        // Numeric character references decode too.
        let numeric = StringTable::parse(
            r#"<Resource><label commandName="K" devLabel="a&#10;b&#x41;c" translation=""/></Resource>"#,
        )
        .unwrap();
        assert_eq!(numeric.entry("K").unwrap().dev_label, "a\nbAc");
        // A later duplicate key replaces the earlier entry.
        let duplicated = StringTable::parse(
            r#"<Resource>
                 <label commandName="K" devLabel="first" translation="one"/>
                 <label commandName="K" devLabel="second" translation="two"/>
               </Resource>"#,
        )
        .unwrap();
        assert_eq!(duplicated.entry("K").unwrap().dev_label, "second");

        // The schema is fixed by §22.5: anything else is an error.
        assert!(
            StringTable::parse(
                r#"<Labels><label commandName="K" devLabel="d" translation="t"/></Labels>"#
            )
            .is_err()
        );
        assert!(
            StringTable::parse(
                r#"<Resource><string commandName="K" devLabel="d" translation="t"/></Resource>"#
            )
            .is_err()
        );
        assert!(
            StringTable::parse(r#"<Resource><label commandName="K" devLabel="d"/></Resource>"#)
                .is_err()
        );
    }

    #[test]
    fn string_table_lookup_follows_the_spec_rules() {
        let mut table = StringTable::parse(&string_table_fixture()).unwrap();
        // While start-up is still running the default is returned
        // without a lookup.
        table.set_startup_running(true);
        assert!(table.startup_running());
        assert_eq!(
            table.get_localized_string(
                "SimPointMassInvalidMass",
                "Enter %1% or a larger mass.",
                false
            ),
            "Enter %1% or a larger mass."
        );
        table.set_startup_running(false);

        // A missing key returns the caller's English default.
        assert_eq!(
            table.get_localized_string("SimNoSuchKey", "The default.", false),
            "The default."
        );
        // A fresh translation (same highest placeholder number) is used.
        assert_eq!(
            table.get_localized_string(
                "SimNoStructuralConstraintDefined",
                "At least one constraint for load case %1%.",
                false
            ),
            "Mindestens eine constraint für Lastfall %1%."
        );
        // A stale translation (highest placeholder number larger than
        // the default's) falls back to the default.
        assert_eq!(
            table.get_localized_string(
                "SimPointMassInvalidMass",
                "Enter %1% or a larger mass.",
                false
            ),
            "Enter %1% or a larger mass."
        );
        // A translation whose highest placeholder is lower is not
        // caught.
        assert_eq!(
            string_lookup(false, false, false, false, 1, 2),
            LookupOutcome::Translation
        );
        // An empty translation returns the default, and with the flag
        // set the string kept in the table entry instead.
        assert_eq!(
            table.get_localized_string(
                "SimLoadMagnitudeMustBeNonZero",
                "A different default.",
                false
            ),
            "A different default."
        );
        assert_eq!(
            table.get_localized_string(
                "SimLoadMagnitudeMustBeNonZero",
                "A different default.",
                true
            ),
            "The magnitude must be non-zero."
        );
        // The en-US table has empty translations everywhere.
        let english = StringTable::parse(
            r#"<Resource><label commandName="K" devLabel="The default." translation=""/></Resource>"#,
        )
        .unwrap();
        assert_eq!(
            english.get_localized_string("K", "The default.", true),
            "The default."
        );
    }

    /// A compact material.json fixture built from the §22.4 facts: the
    /// root record plus representative Tcodes (a plain value, units, a
    /// date as text and epoch milliseconds, an e-notation value, the
    /// exact stored doubles, a quoted Description and the two default
    /// process-settings tcodes).
    fn material_fixture() -> String {
        String::from(
            r#"{"TsetId":21000,"TsetSubId":16972,"type":"tset","attributes":{"Description":"Generic PP: GENERIC","Name":"Thermoplastic","Tcodes":[{"TcodeId":622,"type":"tcode","attributes":{"Description":"coefficient of interaction (Ci)","Values":[0.002]}},{"TcodeId":1000,"type":"tcode","attributes":{"Description":"melt density","Units":["kg/m^3"],"Values":[737.5447]}},{"TcodeId":1004,"type":"tcode","attributes":{"Description":"2-domain modified Tait pvT coefficients","Values":[443.15,1.12e-07,0.001304,1.037e-06,84851800,0.00635,0.001171,3.631e-07,208383000,0.002403,0.0001322,0.05777,1.146e-08]}},{"TcodeId":1010,"type":"tcode","attributes":{"Description":"22-JUN-20","Values":[1592784000000]}},{"TcodeId":1140,"type":"tcode","attributes":{"Description":"specific heat table","Labels":["Temperature","Cp"],"Units":["K","J/kg-K","K/s"],"Values":[305.15,1786.0,-0.333]}},{"TcodeId":1602,"type":"tcode","attributes":{"Description":"mechanical properties E1, E2, v12, v23, G12","Values":[1574770048.0,1530860032.0,0.3580000102519989,0.4399999976158142,523900000.0]}},{"TcodeId":1633,"type":"tcode","attributes":{"Description":"data source \"text\""}},{"TcodeId":11002,"type":"tcode","attributes":{"Description":"melt temperature","Units":["K"],"Values":[493.15]}},{"TcodeId":11108,"type":"tcode","attributes":{"Description":"mold surface temperature","Units":["K"],"Values":[323.15]}}]}}"#,
        )
    }

    #[test]
    fn material_doc_round_trips_losslessly() {
        // §22.4: the structure is a lossless read/write contract; the
        // values, order, text and escapes must round-trip byte-for-byte.
        let fixture = material_fixture();
        let doc = MaterialDoc::parse(&fixture).unwrap();
        assert_eq!(doc.to_text(), fixture);
        // Re-parsing the written text yields the same document.
        let again = MaterialDoc::parse(&doc.to_text()).unwrap();
        assert_eq!(again, doc);
        assert_eq!(again.to_text(), doc.to_text());

        // The root facts.
        assert_eq!(doc.tset_id(), i64::from(TSET_ID));
        assert_eq!(doc.tset_sub_id(), i64::from(TSET_SUB_ID));
        assert_eq!(doc.description(), "Generic PP: GENERIC");
        assert!(doc.description().contains(DESCRIPTION_JOIN));
        assert_eq!(doc.name(), "Thermoplastic");

        // Number literals survive verbatim, including the e-notation
        // and the exact stored doubles.
        assert!(doc.to_text().contains("1.146e-08"));
        assert!(doc.to_text().contains("0.3580000102519989"));
        let tait = doc.find_tcode(1004).unwrap();
        assert_eq!(tait.values.len(), 13);
        assert_eq!(tait.values[1], 1.12e-07);
        let mechanical = doc.find_tcode(1602).unwrap();
        assert_eq!(mechanical.values[2], 0.3580000102519989);

        // Dates are stored as both text and epoch milliseconds.
        let date = doc.find_tcode(1010).unwrap();
        assert_eq!(date.description.as_deref(), Some("22-JUN-20"));
        assert_eq!(date.values[0] as i64, EPOCH_MS_22JUN20);
        assert_eq!(date_text_to_epoch_ms("22-JUN-20"), Some(EPOCH_MS_22JUN20));

        // Optional attributes: Labels/Units decode, absent ones are
        // empty, and a quoted Description round-trips.
        let heat = doc.find_tcode(1140).unwrap();
        assert_eq!(heat.labels, vec!["Temperature", "Cp"]);
        assert_eq!(heat.units.len(), 3);
        let plain = doc.find_tcode(622).unwrap();
        assert!(plain.labels.is_empty());
        assert!(plain.units.is_empty());
        assert_eq!(
            doc.find_tcode(1633).unwrap().description.as_deref(),
            Some("data source \"text\"")
        );
        assert!(doc.to_text().contains(r#"data source \"text\""#));

        // The default process settings (§22.4): melt 493.15 K, mold
        // 323.15 K.
        assert_eq!(
            doc.find_tcode(i64::from(MELT_TCODE)).unwrap().values,
            vec![MELT_K]
        );
        assert_eq!(
            doc.find_tcode(i64::from(MOLD_TCODE)).unwrap().values,
            vec![MOLD_K]
        );
        assert_eq!(kelvin_to_celsius(MELT_K), 220.0);
        assert_eq!(kelvin_to_celsius(MOLD_K), 50.0);
        assert_eq!(doc.tcodes().len(), 9);
    }

    #[test]
    fn material_doc_rejects_bad_shapes() {
        // The shape §22.4 fixes is validated strictly.
        let bad_type = material_fixture().replace(r#""type":"tset""#, r#""type":"TSET""#);
        assert!(MaterialDoc::parse(&bad_type).is_err());
        let missing_id = material_fixture().replace(r#""TsetId":21000,"#, "");
        assert!(MaterialDoc::parse(&missing_id).is_err());
        let string_id =
            material_fixture().replace(r#""TsetSubId":16972"#, r#""TsetSubId":"16972""#);
        assert!(MaterialDoc::parse(&string_id).is_err());
        let no_tcode_id = material_fixture().replace(r#""TcodeId":622,"#, "");
        assert!(MaterialDoc::parse(&no_tcode_id).is_err());
        let values_object = material_fixture().replace(r#""Values":[0.002]"#, r#""Values":{}"#);
        assert!(MaterialDoc::parse(&values_object).is_err());
        let no_description =
            material_fixture().replace(r#""Description":"Generic PP: GENERIC","#, "");
        assert!(MaterialDoc::parse(&no_description).is_err());
        // A tcode record of the wrong type is rejected.
        let wrong_record = material_fixture().replace(
            r#"{"TcodeId":622,"type":"tcode","#,
            r#"{"TcodeId":622,"type":"other","#,
        );
        assert!(MaterialDoc::parse(&wrong_record).is_err());
        // Unknown members are preserved by the lossless tree.
        let unknown = material_fixture().replace(
            r#""Name":"Thermoplastic","#,
            r#""Name":"Thermoplastic","Extra":true,"#,
        );
        let doc = MaterialDoc::parse(&unknown).unwrap();
        assert!(doc.to_text().contains(r#""Extra":true"#));
    }
}
