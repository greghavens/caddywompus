//! The Scalaris data model (ext §4 and Appendices A and B).
//!
//! Scalaris is the neutral, solver-independent simulation data model: a
//! folder of JSON documents (plus binary sidecar files) describing a
//! simulation project, its geometry references, materials, loads,
//! constraints, meshes, solver settings, solver outputs and results. The
//! simulation side writes it, the local solver reads it and the export
//! command writes it for other tools.
//!
//! # Folder layout (§4.2)
//!
//! * `project.json`: the project root document. A folder without it is
//!   rejected ("folder does not contain project.json").
//! * `modelMapping.json`: the mapping between design entities and Scalaris
//!   geometry ids, kept as JSON.
//! * `<id>.json`: one object document per object. Ids are strings even when
//!   the file stems are numeric.
//! * `<owner>.relationships.json`: the related objects of one owner, as a
//!   `relationships` member whose `data` is an array of `{ "id", "type" }`
//!   entries. A missing member or a non-array is a syntax error. The owner
//!   stem is the owning object's id, or `project` for the root (port
//!   convention: the spec fixes the document shape, not the stem).
//! * `<id>.file.<extension>` or `<id>.file`: an object's external file.
//!   The reader uses `attributes.extension` to form the `.file.<extension>`
//!   suffix and also handles a bare `.file`.
//!
//! Each object document holds a `data` member with the quoted `type` and
//! `id`, then `attributes`; file-backed data can add `datafileattributes`.
//! The single-file form ([`Project::to_single_document`]) holds the root
//! under `data` and the objects under `included`, each with its
//! relationships inline.
//!
//! # Reading rules (§4.2)
//!
//! Every outcome carries a code of the status table ([`ReaderKind`]):
//! zero and the positive codes are successes or warnings, the negative codes
//! failures.
//!
//! * The root's `attributes` is searched for `Version`; a root without one
//!   is accepted unchecked. The value is taken as text (null is empty, a
//!   Boolean `true`/`false`, a number its literal), split at dots into
//!   exactly three fields, each through signed base-10 conversion
//!   ([`parse_version`]: leading white space skipped, a digit prefix read,
//!   the signed 32-bit range enforced). A field count other than three
//!   gives all components −1. Negative components, a field without digits
//!   and an array or object value fail the format check (−9991); a higher
//!   major fails (−9992); an equal major with a higher minor is a warning
//!   (2); a higher patch alone is silent.
//! * A relationship member holds `data`: one `{ "id", "type" }` entry or an
//!   array of them. A `relationships` member is either one such member or
//!   an object of named ones. A missing `data`, a `data` that is neither
//!   and an entry without its id or type are syntax failures (−9995). A
//!   member as read is written back unchanged while its entries are
//!   unchanged.
//! * An object whose type is unknown to this library version is a future
//!   object. When a known base type can hold it, the data is carried
//!   forward unchanged for re-saving (3, [`ReaderKind::FutureObjectLoaded`]);
//!   otherwise it is skipped (1000, [`ReaderKind::ReadingFutureObject`]).
//!   A base type can hold it when the type name ends with the family stem
//!   of a known `*Base` type (`ThermalShockLoad` has the base `LoadBase`).
//! * A related object whose type does not match the type the relationship
//!   names is skipped with a warning (−9987), not an error.
//! * Attribute values of a known type are checked against the kinds of its
//!   field table; a mismatch is a warning and the value is kept as read.
//! * A binary serializer object can be loaded and saved directly, not only
//!   through a project ([`read_object_document`],
//!   [`write_object_document`]).
//!
//! # Value encoding
//!
//! Doubles are written with 17 significant digits and floats with 9, both
//! in a real form (`1.0`); NaN is `null` and either infinity is written as
//! the largest finite double ([`double_value`], [`float_value`]). Strings
//! escape backspace, tab, line feed, form feed, carriage return, the
//! quotation mark and the backslash only ([`string_value`]). Times are UTC
//! `YYYY-MM-DDTHH:MM:SSZ` ([`time_value`]).

use std::collections::BTreeMap;
use std::fmt;
use std::fs;
use std::path::Path;

use crate::json::{self, Json};

/// Declares the status table: each kind with its numeric code and its name.
macro_rules! status_table {
    ($($kind:ident = $code:expr, $name:literal;)*) => {
        /// The reader and writer status kinds with their numeric codes. Zero
        /// and the positive codes are successes or warnings; the negative
        /// codes are failures.
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub enum ReaderKind {
            $(
                #[doc = concat!("`", $name, "` (", stringify!($code), ").")]
                $kind,
            )*
        }

        impl ReaderKind {
            /// The numeric code.
            #[must_use]
            pub const fn code(self) -> i32 {
                match self {
                    $(Self::$kind => $code,)*
                }
            }

            /// The status name.
            #[must_use]
            pub const fn name(self) -> &'static str {
                match self {
                    $(Self::$kind => $name,)*
                }
            }

            /// The kind of a numeric code; `None` for a code outside the
            /// table.
            #[must_use]
            pub const fn from_code(code: i32) -> Option<Self> {
                match code {
                    $($code => Some(Self::$kind),)*
                    _ => None,
                }
            }
        }
    };
}

status_table! {
    Ok = 0, "Ok";
    OperationSuccessful = 1, "OperationSuccessful";
    HigherVersionWarning = 2, "HigherVersion";
    FutureObjectLoaded = 3, "FutureObjectLoaded";
    ReadingFutureObject = 1000, "ReadingFutureObject";
    ExternalFileNotFound = 1001, "ExternalFileNotFound";
    ScaTextFileNotSaved = 1002, "ScaTextFileNotSaved";
    UnknownObject = -10000, "UnknownObject";
    UnknownPropertyType = -9999, "UnknownPropertyType";
    EmptyName = -9998, "EmptyName";
    PrimitiveTypeWithMode = -9997, "PrimitiveTypeWithMode";
    ReadingJson = -9996, "ReadingJson";
    JsonSyntax = -9995, "JsonSyntax";
    PathNotFound = -9994, "PathNotFound";
    CannotCreateDir = -9993, "CannotCreateDir";
    HigherVersion = -9992, "HigherVersion";
    BadVersionFormat = -9991, "BadVersionFormat";
    NullObject = -9990, "NullObject";
    ReadingFile = -9989, "ReadingFile";
    WritingFile = -9988, "WritingFile";
    ReadingObject = -9987, "ReadingObject";
    PathNotDirectory = -9986, "PathNotDirectory";
    CannotCreateFile = -9985, "CannotCreateFile";
    PathNotFile = -9984, "PathNotFile";
    CannotDeleteFile = -9983, "CannotDeleteFile";
    NameNotFound = -9982, "NameNotFound";
    NameNotUnique = -9981, "NameNotUnique";
    CopyingFile = -9980, "CopyingFile";
    RenamingFile = -9979, "RenamingFile";
    InvalidId = -9978, "InvalidId";
    MoreThanOneObjectFound = -9977, "MoreThanOneObjectFound";
    NotFullyLoaded = -9976, "NotFullyLoaded";
    JsonValueOutOfRange = -9975, "JsonValueOutOfRange";
    JsonValueNotConvertibleToReal = -9974, "JsonValueNotConvertibleToReal";
    WritingJson = -9973, "WritingJson";
    ObjectNotFound = -9972, "ObjectNotFound";
    EmptyPath = -9971, "EmptyPath";
    EmptyVector = -9970, "EmptyVector";
    InvalidType = -9969, "InvalidType";
    UndefinedId = -9968, "UndefinedId";
    InconsistentId = -9967, "InconsistentId";
}

/// The library version (§4.2).
pub const LIBRARY_VERSION: &str = "14.160.6";

/// The format-check failure code: negative components fail with it (§4.2).
pub const NEGATIVE_COMPONENT_CODE: i32 = ReaderKind::BadVersionFormat.code();

/// The higher-major failure code (§4.2).
pub const HIGHER_MAJOR_CODE: i32 = ReaderKind::HigherVersion.code();

/// The higher-minor warning code (§4.2).
pub const HIGHER_MINOR_WARNING: i32 = ReaderKind::HigherVersionWarning.code();

/// A version-component parse failure (§4.2): a field without digits raises
/// `invalid_argument`; signed 32-bit overflow raises `out_of_range`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VersionParseError {
    /// A field without digits (`invalid_argument`).
    InvalidArgument,
    /// Signed 32-bit overflow (`out_of_range`).
    OutOfRange,
}

/// One version field through signed base-10 conversion (§4.2): leading
/// white space (space, tab, line feed, vertical tab, form feed, carriage
/// return) is skipped, then an optional sign and the decimal prefix (a
/// prefix suffices even with trailing text); a field without digits raises
/// `invalid_argument` and a value outside the signed 32-bit range raises
/// `out_of_range`.
fn parse_signed_base10(field: &str) -> Result<i64, VersionParseError> {
    let bytes = field.as_bytes();
    let mut i = 0;
    while i < bytes.len() && matches!(bytes[i], b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r') {
        i += 1;
    }
    let mut negative = false;
    if i < bytes.len() && (bytes[i] == b'-' || bytes[i] == b'+') {
        negative = bytes[i] == b'-';
        i += 1;
    }
    let start = i;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        i += 1;
    }
    if i == start {
        return Err(VersionParseError::InvalidArgument);
    }
    let digits = &field[start..i];
    let mut value: i64 = 0;
    for b in digits.bytes() {
        value = value * 10 + i64::from(b - b'0');
        // A value outside the signed 32-bit range raises out_of_range.
        if value > i64::from(i32::MAX) + i64::from(negative) {
            return Err(VersionParseError::OutOfRange);
        }
    }
    Ok(if negative { -value } else { value })
}

/// Split a `Version` at dots into exactly three fields and pass each through
/// signed base-10 conversion (§4.2). A field count other than three sets all
/// components to −1.
pub fn parse_version(version: &str) -> Result<[i64; 3], VersionParseError> {
    let parts: Vec<&str> = version.split('.').collect();
    if parts.len() != 3 {
        return Ok([-1, -1, -1]);
    }
    let mut out = [0i64; 3];
    for (i, part) in parts.iter().enumerate() {
        out[i] = parse_signed_base10(part)?;
    }
    Ok(out)
}

/// The format check (§4.2): negative components fail with −9991.
#[must_use]
pub fn version_format_ok(components: [i64; 3]) -> bool {
    components.iter().all(|&c| c >= 0)
}

/// The version-comparison outcome (§4.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VersionCheck {
    /// The newer-version check is accepted.
    Ok,
    /// A higher major fails with −9992.
    MajorFailure,
    /// A lower major bypasses the newer-version check.
    Bypassed,
    /// An equal major with a higher minor generates the warning (2).
    MinorWarning,
}

/// Compare versions (§4.2): major first. A higher major fails (−9992), a
/// lower one bypasses the newer-version check. At equal major a higher minor
/// generates a warning (2); a higher patch alone does not issue that warning.
#[must_use]
pub fn check_version(file: [i64; 3], library: [i64; 3]) -> VersionCheck {
    if file[0] > library[0] {
        VersionCheck::MajorFailure
    } else if file[0] < library[0] {
        VersionCheck::Bypassed
    } else if file[1] > library[1] {
        VersionCheck::MinorWarning
    } else {
        VersionCheck::Ok
    }
}

/// The value kind of one field (Appendix B). The nine named kinds are
/// checked by the reader; the other kinds are accepted as any JSON value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FieldKind {
    /// A string.
    String,
    /// A nested value (an object).
    Nested,
    /// A collection (an array).
    Collection,
    /// An enumerated value, written as a string.
    Enum,
    /// A Boolean flag.
    Boolean,
    /// A double.
    Double,
    /// An object pointer: an id string, an inline object or null.
    ObjectPointer,
    /// An id string.
    Id,
    /// A version string.
    Version,
    /// Any other kind, by its table number.
    Other(u32),
}

impl FieldKind {
    /// The kind of a table number.
    #[must_use]
    pub const fn from_code(code: u32) -> Self {
        match code {
            1 => Self::String,
            2 => Self::Nested,
            3 => Self::Collection,
            4 => Self::Enum,
            5 => Self::Boolean,
            15 => Self::Double,
            16 => Self::ObjectPointer,
            21 => Self::Id,
            22 => Self::Version,
            other => Self::Other(other),
        }
    }

    /// Whether `value` has this kind.
    #[must_use]
    pub const fn accepts(self, value: &Json) -> bool {
        match self {
            Self::String | Self::Enum | Self::Id | Self::Version => {
                matches!(value, Json::StringLit(_))
            }
            Self::Nested => matches!(value, Json::Object(_)),
            Self::Collection => matches!(value, Json::Array(_)),
            Self::Boolean => matches!(value, Json::Bool(_)),
            Self::Double => matches!(value, Json::Number(_)),
            Self::ObjectPointer => {
                matches!(value, Json::StringLit(_) | Json::Object(_) | Json::Null)
            }
            Self::Other(_) => true,
        }
    }
}

/// One field descriptor of a default type (Appendix B): the JSON key and the
/// kind number ([`FieldKind::from_code`]). Two keys end in one ASCII space
/// (`Attributes ` and `Magnitude `); the space is preserved.
pub type FieldDescriptor = (&'static str, u32);

/// One default type and its local field table (Appendix B). An empty field
/// list means no local fields are named for the type; base fields come from
/// the base type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DefaultType {
    /// The default type name.
    pub name: &'static str,
    /// The named field descriptors in table order.
    pub fields: &'static [FieldDescriptor],
}

/// The 241 default types with their 771 named field entries (Appendix B).
pub const DEFAULT_TYPES: &[DefaultType] = &[
    DefaultType {
        name: "AdaptiveMeshRefinementSettings",
        fields: &[
            ("MaxNumberOfMeshRefinements", 13),
            ("AdaptiveMeshRefinementThreshold", 15),
            ("RefinementThreshold", 15),
            ("TargetResultComponent", 4),
            ("GlobalRefinement", 5),
            ("Mode", 11),
        ],
    },
    DefaultType {
        name: "AngularAcceleration",
        fields: &[
            ("Magnitude", 15),
            ("DirectionUnitVector", 2),
            ("AxisLocation", 2),
        ],
    },
    DefaultType {
        name: "AngularVelocity",
        fields: &[
            ("Magnitude", 15),
            ("DirectionUnitVector", 2),
            ("AxisLocation", 2),
        ],
    },
    DefaultType {
        name: "ApplicationData",
        fields: &[
            ("Name", 1),
            ("ApplicationName", 1),
            ("Version", 1),
            ("Data", 3),
        ],
    },
    DefaultType {
        name: "ApplicationDataItem",
        fields: &[("Name", 1), ("Value", 17)],
    },
    DefaultType {
        name: "Attribute",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "AttributeAssignment",
        fields: &[("GeometryId", 21), ("Attributes", 3)],
    },
    DefaultType {
        name: "AttributeGeometryAssignment",
        fields: &[("AttributeId", 21), ("GeometryReferences", 3)],
    },
    DefaultType {
        name: "BearingLoad",
        fields: &[("Magnitude", 15), ("Angle", 15), ("DirectionUnitVector", 2)],
    },
    DefaultType {
        name: "BoltConnector",
        fields: &[
            ("BoltHeadLocation", 2),
            ("BoltType", 4),
            ("BoltDiameter", 15),
            ("BoltLength", 15),
            ("HasHeadWasher", 5),
            ("HeadWasherHeight", 15),
            ("HeadWasherDiameter", 15),
            ("NutLocation", 2),
            ("HasNutWasher", 5),
            ("NutWasherHeight", 15),
            ("NutWasherDiameter", 15),
            ("ThreadsLocation", 2),
            ("ThreadLength", 15),
            ("PreloadType", 4),
            ("PreloadValue", 15),
            ("TorqueCoefficient", 15),
            ("Material", 1),
            ("ElasticModulus", 15),
            ("PoissonRatio", 15),
            ("ThermalExpansionCoefficient", 15),
            ("Density", 15),
        ],
    },
    DefaultType {
        name: "Box",
        fields: &[("Center", 2), ("Lengths", 2), ("XAxis", 2), ("ZAxis", 2)],
    },
    DefaultType {
        name: "CircleIdealization",
        fields: &[("Center", 2), ("Radius", 15), ("Normal", 2)],
    },
    DefaultType {
        name: "ComponentMessage",
        fields: &[
            ("MessageId", 1),
            ("MessageType", 4),
            ("MessageSource", 4),
            ("Severity", 4),
            ("Parameters", 3),
            ("DebugInfo", 1),
        ],
    },
    DefaultType {
        name: "ComponentMessageParameterBase",
        fields: &[("Description", 1)],
    },
    DefaultType {
        name: "ConnectorBase",
        fields: &[("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "Constraint",
        fields: &[
            ("UX", 4),
            ("UY", 4),
            ("UZ", 4),
            ("RX", 4),
            ("RY", 4),
            ("RZ", 4),
            ("CoordinateSystem", 4),
        ],
    },
    DefaultType {
        name: "ConstraintBase",
        fields: &[
            ("ConstraintType", 4),
            ("Name", 1),
            ("Description", 1),
            ("LoadCaseId", 21),
            ("IsVariant", 5),
        ],
    },
    DefaultType {
        name: "ConstraintVariation",
        fields: &[("ConstraintId", 21), ("VariantConstraintId", 3)],
    },
    DefaultType {
        name: "Contact",
        fields: &[
            ("Name", 1),
            ("ContactType", 4),
            ("PenetrationType", 4),
            ("PrimaryGeometryAssignments", 2),
            ("SecondaryGeometryAssignments", 2),
            ("Friction", 15),
            ("ActivationDistance", 15),
            ("CapTolerance", 15),
            ("UseMaxActivationDistance", 5),
            ("StiffnessScalingFactor", 15),
            ("MaxRadialActivationDistance", 15),
            ("MaxNormalActivationDistance", 15),
            ("MaxAllowablePenetrationDistance", 15),
            ("MaxPenetrationSurfaceOffset", 15),
            ("FrictionalStiffness", 15),
            ("ThermalConductance", 15),
            ("MaxAllowableAdjustmentRatio", 15),
            ("FractionOfMaxAllowablePenetration", 15),
            ("MaxAllowableSlip", 15),
        ],
    },
    DefaultType {
        name: "ConvectionLoad",
        fields: &[("Convection", 15), ("AmbientTemperature", 15)],
    },
    DefaultType {
        name: "ConvergenceTable",
        fields: &[("Columns", 3), ("Data", 3)],
    },
    DefaultType {
        name: "CriticalComponentTemperature",
        fields: &[("CriticalComponentTemperature", 15)],
    },
    DefaultType {
        name: "CylinderIdealization",
        fields: &[("Radius", 15), ("AxisStart", 2), ("AxisEnd", 2)],
    },
    DefaultType {
        name: "DampingSettings",
        fields: &[
            ("DampingType", 4),
            ("RayleighDampingMassProportionalAlpha", 15),
            ("RayleighDampingStiffnessProportionalBeta", 15),
        ],
    },
    DefaultType {
        name: "DerivedUnstructuredMesh",
        fields: &[("Parent", 21)],
    },
    DefaultType {
        name: "DesignOutcome",
        fields: &[
            ("SolverVersion", 1),
            ("Geometry", 3),
            ("Meshes", 3),
            ("IsVisible", 5),
        ],
    },
    DefaultType {
        name: "DesignOutcomeBase",
        fields: &[
            ("Type", 4),
            ("Name", 1),
            ("Version", 22),
            ("Description", 1),
            ("SolutionStateVariables", 16),
            ("CreationTime", 23),
        ],
    },
    DefaultType {
        name: "DesignOutcomeExternalFileNameReference",
        fields: &[("FileType", 4), ("FileName", 1)],
    },
    DefaultType {
        name: "DesignOutcomeExternalReferenceBase",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "DesignOutcomeSimulation",
        fields: &[
            ("SequenceNumber", 11),
            ("Plots", 3),
            ("Meshes", 3),
            ("SolveStates", 3),
            ("ExternalReferences", 3),
        ],
    },
    DefaultType {
        name: "Designation",
        fields: &[("DesignationType", 4), ("GeometryReferences", 3)],
    },
    DefaultType {
        name: "DesignationAssignment",
        fields: &[("GeometryId", 21), ("Designations", 3)],
    },
    DefaultType {
        name: "DesignationGDGeometryFluid",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "DesignationGenerativeDesignGeometry",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "DesignationSimulationGeometry",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "Dim3Int64",
        fields: &[("I", 12), ("J", 12), ("K", 12)],
    },
    DefaultType {
        name: "ElementDeletionCriteria",
        fields: &[
            ("Name", 1),
            ("ElementDeletionCriteriaType", 4),
            ("Value", 15),
        ],
    },
    DefaultType {
        name: "EventSimulation",
        fields: &[
            ("SolveType", 13),
            ("NumberOfQuasiStaticSteps", 13),
            ("TotalEventDuration", 15),
            ("NumberOfResultIntervals", 13),
            ("NumberOfSaveHistoryIntervals", 13),
            ("NumberOfSaveHistoryRestartIntervals", 13),
            ("Heartbeat", 13),
            ("TimeStepReductionFactor", 15),
        ],
    },
    DefaultType {
        name: "FlowVelocityLoad",
        fields: &[("Magnitude", 15), ("DirectionUnitVector", 2)],
    },
    DefaultType {
        name: "ForceLoad",
        fields: &[
            ("Magnitude", 15),
            ("DirectionUnitVector", 2),
            ("ActAlongNormal", 5),
            ("LimitTarget", 16),
            ("PerEntity", 5),
        ],
    },
    DefaultType {
        name: "Geometry",
        fields: &[
            ("Name", 1),
            ("Description", 1),
            ("Filename", 1),
            ("Component", 18),
            ("ExternalGeometry", 20),
            ("Mesh", 16),
            ("ParentGeometry", 3),
        ],
    },
    DefaultType {
        name: "GeometryAssignment",
        fields: &[("GeometryId", 21), ("GeometryComponents", 3)],
    },
    DefaultType {
        name: "GeometryIdealizationBase",
        fields: &[],
    },
    DefaultType {
        name: "GeometryParameters",
        fields: &[("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "GeometryParent",
        fields: &[("GeometryId", 21), ("Data", 16)],
    },
    DefaultType {
        name: "GeometryParentDataBase",
        fields: &[],
    },
    DefaultType {
        name: "GeometryParentThickenData",
        fields: &[("Thickness", 15), ("Surfaces", 3), ("Body", 12)],
    },
    DefaultType {
        name: "GeometryReference",
        fields: &[
            ("Type", 4),
            ("GeometryComponentId", 13),
            ("Idealization", 16),
        ],
    },
    DefaultType {
        name: "GeometryReferenceEdge",
        fields: &[("EdgePoints", 3)],
    },
    DefaultType {
        name: "GeometryReferencePoint",
        fields: &[("Point", 2)],
    },
    DefaultType {
        name: "GeometryReferenceUV",
        fields: &[("U", 14), ("V", 14)],
    },
    DefaultType {
        name: "GeometryVariation",
        fields: &[("TransformationsIds", 3)],
    },
    DefaultType {
        name: "GravityLoad",
        fields: &[("IsOn", 5), ("Magnitude", 15), ("DirectionUnitVector", 2)],
    },
    DefaultType {
        name: "HeatPowerLoad",
        fields: &[("Magnitude", 15)],
    },
    DefaultType {
        name: "HeatSink",
        fields: &[
            ("DirectionUnitVector", 2),
            ("FinGapSize", 15),
            ("Simplify", 5),
        ],
    },
    DefaultType {
        name: "HeatSourceLoad",
        fields: &[("Heat", 15)],
    },
    DefaultType {
        name: "HydrostaticPressureLoad",
        fields: &[("FluidName", 1), ("FluidDensity", 15), ("Location", 2)],
    },
    DefaultType {
        name: "IndependentVariable",
        fields: &[("Name", 4), ("Unit", 1), ("Value", 14)],
    },
    DefaultType {
        name: "InjectionLocation",
        fields: &[
            ("MaterialTsetId", 21),
            ("MaterialId", 21),
            ("Attributes", 3),
        ],
    },
    DefaultType {
        name: "InjectionLocationRealised",
        fields: &[("XYZ", 2), ("Normal", 2)],
    },
    DefaultType {
        name: "InjectionMoldingMessageParameter",
        fields: &[("UnitCategory", 4), ("DataString", 1), ("DataNumber", 15)],
    },
    DefaultType {
        name: "InjectionMoldingParameterBase",
        fields: &[("InjectionMoldingParameterType", 4)],
    },
    DefaultType {
        name: "InjectionMoldingProcessSetting",
        fields: &[("SettingType", 4), ("Value", 15)],
    },
    DefaultType {
        name: "InjectionMoldingProfile",
        fields: &[("InjectionMoldingProfileType", 4), ("Profile", 3)],
    },
    DefaultType {
        name: "InternalHeatLoad",
        fields: &[("Heat", 15), ("TemperatureDependent", 3)],
    },
    DefaultType {
        name: "LinearAcceleration",
        fields: &[("Magnitude", 15), ("DirectionUnitVector", 2)],
    },
    DefaultType {
        name: "LinearBuckling",
        fields: &[("NumberOfModes", 13)],
    },
    DefaultType {
        name: "LinearStaticStress",
        fields: &[("IsRigidBody", 5)],
    },
    DefaultType {
        name: "LinearVelocity",
        fields: &[("VelocityComponents", 2)],
    },
    DefaultType {
        name: "LoadBase",
        fields: &[
            ("Name", 1),
            ("Description", 1),
            ("LoadCaseId", 21),
            ("LoadType", 4),
            ("IsVariant", 5),
        ],
    },
    DefaultType {
        name: "LoadCase",
        fields: &[("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "LoadVariation",
        fields: &[("OriginalLoadId", 21), ("VariantLoadIds", 3)],
    },
    DefaultType {
        name: "LocalMeshRefinement",
        fields: &[("Name", 1), ("AverageSize", 15)],
    },
    DefaultType {
        name: "LocalStateVariableBase",
        fields: &[("Name", 1), ("Description", 1), ("OptimizationLimitId", 21)],
    },
    DefaultType {
        name: "LocalStateVariableDisplacement",
        fields: &[("DisplacementVector", 2)],
    },
    DefaultType {
        name: "MassParticipationFactors",
        fields: &[
            ("Mode", 3),
            ("Frequency", 3),
            ("MassParticipationFactorX", 3),
            ("MassParticipationFactorY", 3),
            ("MassParticipationFactorZ", 3),
        ],
    },
    DefaultType {
        name: "Material",
        fields: &[
            ("Name", 1),
            ("Description", 1),
            ("Mechanical", 2),
            ("Thermal", 2),
            ("Specific", 16),
            ("Appearance", 16),
            ("Fluid", 16),
            ("EnglishName", 1),
            ("Manufacturing", 16),
            ("TemperatureDependant", 16),
            ("Physical", 16),
        ],
    },
    DefaultType {
        name: "MaterialAppearance",
        fields: &[
            ("LibraryId", 1),
            ("ProteinId", 1),
            ("ExternalAppearance", 20),
        ],
    },
    DefaultType {
        name: "MaterialFluid",
        fields: &[("Behavior", 16)],
    },
    DefaultType {
        name: "MaterialFluidBehaviorBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialFluidBehaviorIsotropic",
        fields: &[
            ("DynamicViscosity", 15),
            ("GasConstant", 15),
            ("DensityCorrelationCoefficients", 3),
        ],
    },
    DefaultType {
        name: "MaterialManufacturing",
        fields: &[("ProcessConditionsTypes", 3)],
    },
    DefaultType {
        name: "MaterialMechanical",
        fields: &[("Behavior", 16)],
    },
    DefaultType {
        name: "MaterialMechanicalBehaviorBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialMechanicalBehaviorIsotropic",
        fields: &[
            ("Density", 15),
            ("YoungModulus", 15),
            ("PoissonRatio", 15),
            ("ShearModulus", 15),
        ],
    },
    DefaultType {
        name: "MaterialMechanicalBehaviorOrthotropic",
        fields: &[
            ("Density", 15),
            ("YoungModulusX", 15),
            ("YoungModulusY", 15),
            ("YoungModulusZ", 15),
            ("PoissonRatioX", 15),
            ("PoissonRatioY", 15),
            ("PoissonRatioZ", 15),
            ("ShearModulusX", 15),
            ("ShearModulusY", 15),
            ("ShearModulusZ", 15),
        ],
    },
    DefaultType {
        name: "MaterialPhysical",
        fields: &[("Advanced", 16), ("AssetId", 1), ("LibraryId", 1)],
    },
    DefaultType {
        name: "MaterialPhysicalAdvancedBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialPhysicalAdvancedIsotropicBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialPhysicalElastic",
        fields: &[("StrainStressData", 3)],
    },
    DefaultType {
        name: "MaterialPhysicalElastoplastic",
        fields: &[
            ("TangentModulus", 15),
            ("HardeningRule", 4),
            ("YieldCriterion", 4),
            ("InitialYieldStress", 15),
            ("InternalFrictionAngle", 15),
        ],
    },
    DefaultType {
        name: "MaterialPhysicalHyperelastic",
        fields: &[
            ("ExperimentalDataType", 4),
            ("ConstantA01", 15),
            ("ConstantA10", 15),
            ("ConstantD1", 15),
            ("IsSimpleTensionCompression", 5),
            ("SimpleTensionCompressionData", 3),
            ("IsPureVolumetricCompression", 5),
            ("PureVolumetricCompressionData", 3),
            ("IsSimpleShear", 5),
            ("SimpleShearData", 3),
            ("IsPureShear", 5),
            ("PureShearData", 3),
            ("IsEquibiaxialTensor", 5),
            ("EquibiaxialTensorData", 3),
        ],
    },
    DefaultType {
        name: "MaterialPhysicalPlastic",
        fields: &[
            ("StrainStressData", 3),
            ("HardeningRule", 4),
            ("YieldCriterion", 4),
            ("InitialYieldStress", 15),
            ("InternalFrictionAngle", 15),
        ],
    },
    DefaultType {
        name: "MaterialSpecificBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialSpecificConcrete",
        fields: &[
            ("Compression", 15),
            ("ShearStressModification", 15),
            ("Lightweight", 5),
            ("YieldStrength", 15),
            ("TensileStrength", 15),
        ],
    },
    DefaultType {
        name: "MaterialSpecificMetal",
        fields: &[
            ("YieldStrength", 15),
            ("TensileStrength", 15),
            ("ThermallyTreated", 5),
        ],
    },
    DefaultType {
        name: "MaterialSpecificThermoplastic",
        fields: &[
            ("Attributes", 3),
            ("MinimumMoldTemperature", 15),
            ("MaximumMoldTemperature", 15),
            ("RecommendedMoldTemperature", 15),
            ("MinimumMeltTemperature", 15),
            ("MaximumMeltTemperature", 15),
            ("RecommendedMeltTemperature", 15),
            ("EnergyIndicator", 10),
            ("FillingQuality", 10),
            ("PackingQuality", 10),
            ("WarpageQuality", 10),
            ("FamilyName", 1),
            ("GradeCode", 1),
            ("Supplier", 1),
            ("Structure", 1),
            ("Manufacturer", 1),
            ("TradeName", 1),
            ("FamilyAbbreviation", 1),
            ("Filler", 1),
        ],
    },
    DefaultType {
        name: "MaterialTemperatureDependant",
        fields: &[("Behavior", 16)],
    },
    DefaultType {
        name: "MaterialTemperatureDependantBehaviorBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialTemperatureDependantBehaviorIsotropic",
        fields: &[
            ("Density", 3),
            ("SpecificHeat", 3),
            ("ThermalConductivity", 3),
            ("ThermalExpansionCoefficient", 3),
            ("YoungModulus", 3),
            ("PoissonRatio", 3),
            ("YieldStrength", 3),
            ("UltimateTensileStrength", 3),
            ("ShearModulus", 3),
        ],
    },
    DefaultType {
        name: "MaterialThermal",
        fields: &[
            ("ExpansionCoeficient", 15),
            ("TransmitsLight", 5),
            ("Behavior", 16),
            ("StressFreeReferenceTemperature", 15),
        ],
    },
    DefaultType {
        name: "MaterialThermalBehaviorBase",
        fields: &[],
    },
    DefaultType {
        name: "MaterialThermalBehaviorIsotropic",
        fields: &[
            ("ThermalConductivity", 15),
            ("SpecificHeat", 15),
            ("Emissivity", 15),
            ("Permeability", 15),
            ("Porosity", 15),
            ("Reflectivity", 15),
            ("ElectricalResistivity", 15),
        ],
    },
    DefaultType {
        name: "MaterialThermalBehaviorOrthotropic",
        fields: &[
            ("ThermalConductivityX", 15),
            ("ThermalConductivityY", 15),
            ("ThermalConductivityZ", 15),
            ("SpecificHeat", 15),
            ("Emissivity", 15),
            ("Permeability", 15),
            ("Porosity", 15),
            ("Reflectivity", 15),
            ("ElectricalResistivity", 15),
        ],
    },
    DefaultType {
        name: "MaterialVariation",
        fields: &[("MaterialId", 21)],
    },
    DefaultType {
        name: "MeshBase",
        fields: &[("MeshType", 4), ("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "MeshBlock",
        fields: &[
            ("Name", 1),
            ("Description", 1),
            ("BlockType", 4),
            ("Components", 12),
            ("StartIndex", 12),
            ("NumberOfTuples", 12),
            ("Fields", 3),
        ],
    },
    DefaultType {
        name: "MeshEncodingBase",
        fields: &[("EncodingType", 4)],
    },
    DefaultType {
        name: "MeshField",
        fields: &[
            ("Name", 1),
            ("Description", 1),
            ("FieldType", 4),
            ("Components", 12),
            ("DataType", 4),
            ("Data", 19),
            ("TopologyType", 4),
            ("Encoding", 16),
            ("NumberOfTuples", 12),
            ("DataLocation", 10),
            ("UnitCategory", 4),
        ],
    },
    DefaultType {
        name: "MeshRunLengthEncoding",
        fields: &[("DataType", 4), ("DataRuns", 19)],
    },
    DefaultType {
        name: "MeshSet",
        fields: &[("GeometryReference", 21)],
    },
    DefaultType {
        name: "MeshSettingsVariablesBase",
        fields: &[("Type", 4), ("Data", 17)],
    },
    DefaultType {
        name: "MeshSettingsVariablesFEACS",
        fields: &[
            ("AbsoluteSize", 15),
            ("ConformingShellMeshAtContacts", 11),
            ("GenerateQuadMeshForShells", 5),
            ("GenerateMixedMesh", 5),
            ("GenerateHexMesh", 5),
            ("EnablePartBased", 5),
            ("GradingFactor", 15),
            ("MeshElementOrderType", 4),
            ("KeepElementsCurved", 5),
            ("MaxAspectRatio", 15),
            ("MaxTurnAngle", 15),
            ("MeshSizeFraction", 15),
            ("MeshSizeFractionInShells", 15),
            ("MinSizeFraction", 15),
        ],
    },
    DefaultType {
        name: "MeshSparseEncoding",
        fields: &[("DefaultValue", 15), ("DataType", 4), ("Data", 19)],
    },
    DefaultType {
        name: "ModalFrequencies",
        fields: &[
            ("IsNumberOfModesOn", 5),
            ("NumberOfModes", 13),
            ("FrequencyRangeUpper", 15),
            ("FrequencyRangeLower", 15),
            ("IsComputePreloadedModes", 5),
        ],
    },
    DefaultType {
        name: "MomentLoad",
        fields: &[("Magnitude", 15), ("DirectionUnitVector", 2)],
    },
    DefaultType {
        name: "MultiBlockMesh",
        fields: &[("Nodes", 2), ("Elements", 2), ("Blocks", 3), ("Fields", 3)],
    },
    DefaultType {
        name: "NonlinearStaticStress",
        fields: &[("NumberOfSteps", 13), ("IsRigidBodyModes", 5)],
    },
    DefaultType {
        name: "OptimizationBucklingSafetyFactorLimit",
        fields: &[("SafetyFactor", 15)],
    },
    DefaultType {
        name: "OptimizationDisplacementLimit",
        fields: &[
            ("HasMaximumX", 5),
            ("HasMaximumY", 5),
            ("HasMaximumZ", 5),
            ("MaximumX", 15),
            ("MaximumY", 15),
            ("MaximumZ", 15),
            ("DisplacementType", 4),
        ],
    },
    DefaultType {
        name: "OptimizationLimitBase",
        fields: &[("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "OptimizationModalFrequencyLimit",
        fields: &[("MinimumFrequency", 15)],
    },
    DefaultType {
        name: "OptimizationObjectiveBase",
        fields: &[("OptimizationLimits", 3)],
    },
    DefaultType {
        name: "OptimizationObjectiveMassTarget",
        fields: &[
            ("SafetyFactor", 15),
            ("TargetMassReductionPercentage", 15),
            ("TargetMass", 15),
        ],
    },
    DefaultType {
        name: "OptimizationObjectiveMaximizeStiffness",
        fields: &[
            ("SafetyFactor", 15),
            ("TargetMassReductionPercentage", 15),
            ("TargetMass", 15),
        ],
    },
    DefaultType {
        name: "OptimizationObjectiveMinimizeFluidVolume",
        fields: &[("TargetPressureDrop", 15)],
    },
    DefaultType {
        name: "OptimizationObjectiveMinimizeMass",
        fields: &[("SafetyFactor", 15)],
    },
    DefaultType {
        name: "OptimizationObjectiveMinimizePressureDrop",
        fields: &[
            ("TargetVolumeReductionPercentage", 15),
            ("TargetVolume", 15),
        ],
    },
    DefaultType {
        name: "OptimizationVariation",
        fields: &[("OptimizationObjectiveId", 21)],
    },
    DefaultType {
        name: "PairFloat64",
        fields: &[("First", 15), ("Second", 15)],
    },
    DefaultType {
        name: "Plane3d",
        fields: &[("Distance", 15), ("Normal", 2)],
    },
    DefaultType {
        name: "Point2d",
        fields: &[("X", 15), ("Y", 15)],
    },
    DefaultType {
        name: "Point3d",
        fields: &[("X", 15), ("Y", 15), ("Z", 15)],
    },
    DefaultType {
        name: "PointMass",
        fields: &[
            ("Mass", 15),
            ("Distance", 2),
            ("Bodies", 3),
            ("Name", 1),
            ("PointMassType", 4),
        ],
    },
    DefaultType {
        name: "PointVectorsPlane3d",
        fields: &[("Centroid", 2), ("XAxis", 2), ("ZAxis", 2)],
    },
    DefaultType {
        name: "PortTransition",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "PortTransitionVariation",
        fields: &[("PortTransitionId", 21)],
    },
    DefaultType {
        name: "PrescribedDisplacementConstraint",
        fields: &[("Displacement", 2)],
    },
    DefaultType {
        name: "PrescribedRotationConstraint",
        fields: &[
            ("PrescribedRotationType", 4),
            ("Angle", 2),
            ("RotationalVelocity", 2),
            ("RotationalAcceleration", 2),
            ("MultiplierCurveData", 3),
        ],
    },
    DefaultType {
        name: "PrescribedTranslationConstraint",
        fields: &[
            ("PrescribedTranslationType", 4),
            ("Velocity", 2),
            ("Acceleration", 2),
            ("MultiplierCurveData", 3),
        ],
    },
    DefaultType {
        name: "PreserveBoundary",
        fields: &[("Name", 1), ("PreserveType", 16)],
    },
    DefaultType {
        name: "PressureLoad",
        fields: &[("Magnitude", 15)],
    },
    DefaultType {
        name: "ProblemDefinitionStudy",
        fields: &[
            ("ShapeGenerationSetup", 2),
            ("VariationSpecification", 2),
            ("StudyOptimizationData", 2),
        ],
    },
    DefaultType {
        name: "ProblemDefinitionStudyBase",
        fields: &[
            ("Type", 4),
            ("Name", 1),
            ("Description", 1),
            ("Version", 22),
            ("SolverStudies", 3),
            ("SolutionParameters", 3),
            ("AttributesAssignment", 3),
            ("DesignationsAssignment", 3),
            ("Attributes ", 3),
        ],
    },
    DefaultType {
        name: "ProblemDefinitionStudySimulation",
        fields: &[
            ("Loads", 3),
            ("LoadCases", 3),
            ("GravityLoad", 2),
            ("Constraints", 3),
            ("Materials", 3),
            ("MeshSettingsVariables", 16),
            ("VolumetricModels", 3),
        ],
    },
    DefaultType {
        name: "ProcessConditions",
        fields: &[
            ("MinimumWallThickness", 15),
            ("MaximumOverhangAngle", 15),
            ("MakeDirection", 2),
        ],
    },
    DefaultType {
        name: "ProcessConditionsAdditive",
        fields: &[],
    },
    DefaultType {
        name: "ProcessConditionsBase",
        fields: &[("Type", 4), ("ProductionVolume", 13)],
    },
    DefaultType {
        name: "ProcessConditionsCutting",
        fields: &[("CuttingDirection", 2)],
    },
    DefaultType {
        name: "ProcessConditionsDieCasting",
        fields: &[
            ("DieCastingDraftAngle", 15),
            ("DieCastingEjectionDirections", 3),
            ("DieCastingMinimumThickness", 15),
            ("DieCastingMaximumThickness", 15),
            ("DieCastingDraftType", 4),
            ("DieCastingMaxThicknessType", 4),
        ],
    },
    DefaultType {
        name: "ProcessConditionsFrame",
        fields: &[],
    },
    DefaultType {
        name: "ProcessConditionsMilling",
        fields: &[
            ("MillingType", 4),
            ("ToolDiameter", 15),
            ("HeadDiameter", 15),
            ("ToolLength", 15),
            ("MillingDirections", 3),
            ("ToolCornerRadius", 15),
            ("MinimumMaterialThickness", 15),
        ],
    },
    DefaultType {
        name: "ProcessConditionsUnrestricted",
        fields: &[],
    },
    DefaultType {
        name: "ProcessConditionsVariation",
        fields: &[("ProcessConditionsId", 21)],
    },
    DefaultType {
        name: "Project",
        fields: &[],
    },
    DefaultType {
        name: "ProjectBase",
        fields: &[
            ("Type", 4),
            ("Name", 1),
            ("Description", 1),
            ("Version", 22),
            ("ProblemDefinitionStudies", 3),
            ("Geometry", 3),
            ("ApplicationData", 3),
            ("Thumbnail", 20),
        ],
    },
    DefaultType {
        name: "ProjectSimulation",
        fields: &[],
    },
    DefaultType {
        name: "RadiationLoad",
        fields: &[
            ("Absorptivity", 15),
            ("Emissivity", 15),
            ("AmbientTemperature", 15),
        ],
    },
    DefaultType {
        name: "RemoteConstraint",
        fields: &[("Position", 2)],
    },
    DefaultType {
        name: "RemoteForceLoad",
        fields: &[
            ("Magnitude", 15),
            ("DirectionUnitVector", 2),
            ("Position", 2),
        ],
    },
    DefaultType {
        name: "RemoteMomentLoad",
        fields: &[("Position", 2)],
    },
    DefaultType {
        name: "RequestedResults",
        fields: &[("Results", 3)],
    },
    DefaultType {
        name: "ResultMeshField",
        fields: &[
            ("ParentMesh", 21),
            ("SummaryData", 14),
            ("NullValue", 14),
            ("Layers", 10),
        ],
    },
    DefaultType {
        name: "RigidBody",
        fields: &[],
    },
    DefaultType {
        name: "RigidBodyConnector",
        fields: &[
            ("ConnectorType", 4),
            ("GridPoint", 2),
            ("Entities", 3),
            ("UX", 4),
            ("UY", 4),
            ("UZ", 4),
            ("RX", 4),
            ("RY", 4),
            ("RZ", 4),
        ],
    },
    DefaultType {
        name: "ScalarisUniqueObject",
        fields: &[("Id", 1)],
    },
    DefaultType {
        name: "ShapeGenerationSetup",
        fields: &[
            ("Loads", 3),
            ("LoadCases", 3),
            ("GravityLoad", 2),
            ("Constraints", 3),
            ("Materials", 3),
            ("Transformations", 3),
            ("OptimizationObjectives", 3),
            ("ProcessesConditions", 3),
            ("PortTransitions", 3),
        ],
    },
    DefaultType {
        name: "ShapeOptimization",
        fields: &[
            ("OptimizationIterationTolerance", 15),
            ("IsRigidBodyModes", 5),
            ("MassTarget", 15),
            ("VolumeFraction", 15),
            ("MaximizeStiffness", 5),
            ("IsPreserveLCEntityBoundaries", 5),
            ("MinimumMemberSize", 15),
        ],
    },
    DefaultType {
        name: "ShapeOptimizationSymmetryPlanes",
        fields: &[("Name", 1), ("PlaneTypes", 3), ("PlaneCenterAndAxis", 2)],
    },
    DefaultType {
        name: "ShellSettings",
        fields: &[("Thickness", 15)],
    },
    DefaultType {
        name: "SimulationParameterBase",
        fields: &[("SimulationParameterType", 4)],
    },
    DefaultType {
        name: "SimulationPlot",
        fields: &[("TimeSeries", 5), ("Time", 14)],
    },
    DefaultType {
        name: "SimulationPlotBase",
        fields: &[
            ("Name", 1),
            ("Meshes", 3),
            ("Results", 3),
            ("DisplayTypes", 3),
            ("IndependentVariables", 3),
        ],
    },
    DefaultType {
        name: "SimulationPlotSegmented",
        fields: &[
            ("NumberOfLevels", 11),
            ("DescriptionsOfLevels", 3),
            ("PercentagesOfLevels", 3),
            ("AdviceStrings", 3),
            ("PercentagesOfAdviceStrings", 3),
        ],
    },
    DefaultType {
        name: "SolutionStateVariablesBase",
        fields: &[("Type", 4), ("Data", 17)],
    },
    DefaultType {
        name: "SolutionStateVariablesBeamer",
        fields: &[
            ("MinimumMemberDiameter", 15),
            ("MaximumMemberDiameter", 15),
            ("MinimumMemberLength", 15),
            ("MaximumMemberLength", 15),
            ("MinimumBucklingFactorOfSafety", 15),
            ("FrameDensity", 15),
        ],
    },
    DefaultType {
        name: "SolutionStateVariablesCFD",
        fields: &[
            ("MaximumTemperature", 15),
            ("Temperatures", 3),
            ("MaximumTemperaturePerBody", 3),
            ("AnalysisStopCriterion", 4),
            ("NumberOfSolvedIterations", 10),
            ("GlobalMassBalance", 15),
        ],
    },
    DefaultType {
        name: "SolutionStateVariablesDreamer",
        fields: &[],
    },
    DefaultType {
        name: "SolutionStateVariablesFluid",
        fields: &[
            ("Material", 1),
            ("Volume", 15),
            ("PressureDrop", 15),
            ("MinimalPressure", 15),
            ("MaximalPressure", 15),
            ("MinimalVelocity", 15),
            ("MaximalVelocity", 15),
            ("VorticityPercentage", 15),
        ],
    },
    DefaultType {
        name: "SolutionStateVariablesFreezer",
        fields: &[],
    },
    DefaultType {
        name: "SolutionStateVariablesLS3",
        fields: &[
            ("BucklingSafetyFactor", 15),
            ("BucklingCriticalLoadCases", 3),
            ("Frequency", 15),
            ("MaximumGlobalDisplacementX", 15),
            ("MaximumGlobalDisplacementY", 15),
            ("MaximumGlobalDisplacementZ", 15),
            ("LocalStateVariables", 3),
        ],
    },
    DefaultType {
        name: "SolutionStateVariablesLS3Fluid",
        fields: &[],
    },
    DefaultType {
        name: "SolutionStateVariablesNastranTO",
        fields: &[
            ("Frequency", 15),
            ("MaximumGlobalDisplacementX", 15),
            ("MaximumGlobalDisplacementY", 15),
            ("MaximumGlobalDisplacementZ", 15),
            ("BucklingSafetyFactor", 15),
        ],
    },
    DefaultType {
        name: "SolutionStateVariablesStructural",
        fields: &[
            ("Mass", 15),
            ("MinimumFactorOfSafety", 15),
            ("Material", 1),
            ("Volume", 15),
            ("MaximumVonMisesStress", 15),
            ("MaximumDisplacement", 15),
            ("MaximumOverhangAngle", 15),
            ("MinimumMemberThickness", 15),
        ],
    },
    DefaultType {
        name: "Solver",
        fields: &[("SolverParameters", 3)],
    },
    DefaultType {
        name: "SolverBase",
        fields: &[("Name", 1)],
    },
    DefaultType {
        name: "SolverBeamer",
        fields: &[
            ("NodesDensity", 15),
            ("MinimumDiameter", 15),
            ("SectionType", 4),
            ("MaterialId", 21),
        ],
    },
    DefaultType {
        name: "SolverCFD",
        fields: &[
            ("NumberOfIterations", 10),
            ("AnalysisType", 4),
            ("ResolutionType", 4),
            ("Resolution", 15),
            ("EnvironmentTemperature", 15),
            ("MaterialId", 21),
            ("BoundingBoxType", 4),
            ("BoundingBoxPercent", 15),
            ("BoundingBoxMin", 10),
            ("GPU", 5),
        ],
    },
    DefaultType {
        name: "SolverDreamer",
        fields: &[
            ("Resolution", 15),
            ("ResolutionType", 4),
            ("MaterialId", 21),
            ("SymmetryPlanes", 3),
        ],
    },
    DefaultType {
        name: "SolverFreezer",
        fields: &[
            ("Resolution", 15),
            ("ResolutionType", 4),
            ("MaterialId", 21),
            ("SymmetryPlanes", 3),
            ("SolverType", 4),
        ],
    },
    DefaultType {
        name: "SolverInjectionMolding",
        fields: &[("AnalysisType", 4), ("ProcessParameters", 3)],
    },
    DefaultType {
        name: "SolverLS3",
        fields: &[
            ("Resolution", 15),
            ("ResolutionType", 4),
            ("MaterialId", 21),
            ("SymmetryPlanes", 3),
            ("WorkflowType", 4),
            ("PreventRigidBodyMotion", 5),
            ("PortTransitionId", 21),
            ("MaterialReductionOnly", 5),
        ],
    },
    DefaultType {
        name: "SolverNastranTO",
        fields: &[
            ("Resolution", 15),
            ("ResolutionType", 4),
            ("MaterialId", 21),
            ("PreventRigidBodyMotion", 5),
            ("SymmetryPlanes", 3),
        ],
    },
    DefaultType {
        name: "SolverParameterAlternativeOutcomes",
        fields: &[("GenerateMultipleOutcomes", 5)],
    },
    DefaultType {
        name: "SolverParameterBase",
        fields: &[("Type", 4)],
    },
    DefaultType {
        name: "SolverParameterCFDAnalysis",
        fields: &[("AnalysisType", 4)],
    },
    DefaultType {
        name: "SolverParameterEnvironmentTemperature",
        fields: &[("Value", 15)],
    },
    DefaultType {
        name: "SolverParameterFreezerAnalysis",
        fields: &[("SolverType", 4)],
    },
    DefaultType {
        name: "SolverParameterInertialRelief",
        fields: &[("Value", 5)],
    },
    DefaultType {
        name: "SolverParameterInjectionMoldingAnalysis",
        fields: &[("AnalysisType", 4), ("ProcessParameters", 3)],
    },
    DefaultType {
        name: "SolverParameterMaterialId",
        fields: &[("MaterialId", 21)],
    },
    DefaultType {
        name: "SolverParameterMaterialReductionOnly",
        fields: &[("Value", 5)],
    },
    DefaultType {
        name: "SolverParameterMaximumElementLength",
        fields: &[("Value", 15)],
    },
    DefaultType {
        name: "SolverParameterNodesDensity",
        fields: &[("NodesDensity", 15)],
    },
    DefaultType {
        name: "SolverParameterNumberOfIterations",
        fields: &[("NumberOfIterations", 10)],
    },
    DefaultType {
        name: "SolverParameterResolution",
        fields: &[("Resolution", 15), ("ResolutionType", 4)],
    },
    DefaultType {
        name: "SolverParameterSectionDiameters",
        fields: &[("OuterDiametersPreferred", 3), ("OuterDiametersAll", 3)],
    },
    DefaultType {
        name: "SolverParameterTypeOfSection",
        fields: &[("SectionType", 4)],
    },
    DefaultType {
        name: "SolverStudy",
        fields: &[
            ("OptimizationObjective", 16),
            ("ProcessConditions", 16),
            ("PortTransitions", 3),
        ],
    },
    DefaultType {
        name: "SolverStudyBase",
        fields: &[
            ("Type", 4),
            ("Name", 1),
            ("Description", 1),
            ("Version", 22),
            ("DesignOutcomes", 3),
        ],
    },
    DefaultType {
        name: "SolverStudyInjectionMolding",
        fields: &[("SdyFile", 20)],
    },
    DefaultType {
        name: "SolverStudySimulation",
        fields: &[
            ("GeneratorVersion", 1),
            ("Geometry", 3),
            ("Transformations", 3),
            ("Loads", 3),
            ("LoadCases", 3),
            ("GravityLoad", 2),
            ("Constraints", 3),
            ("Materials", 3),
            ("SolutionParameters", 3),
            ("AttributesAssignment", 3),
            ("DesignationsAssignment", 3),
            ("Status", 4),
            ("ErrorMessage", 1),
            ("Attributes", 3),
            ("SolverMessages", 3),
            ("Convergence", 16),
            ("MassParticipationFactors", 16),
        ],
    },
    DefaultType {
        name: "Sphere",
        fields: &[("Radius", 15), ("Center", 2)],
    },
    DefaultType {
        name: "SteadyThermal",
        fields: &[("GlobalInitialTemperature", 15)],
    },
    DefaultType {
        name: "StructuralSimulationPlot",
        fields: &[
            ("LoadCaseId", 21),
            ("StepSeries", 5),
            ("Step", 11),
            ("MinimumValue", 15),
            ("MaximumValue", 15),
        ],
    },
    DefaultType {
        name: "StructuredMesh",
        fields: &[
            ("Origin", 2),
            ("Dimension", 2),
            ("Spacing", 2),
            ("ElementType", 4),
            ("NodesPerElement", 12),
            ("Fields", 3),
        ],
    },
    DefaultType {
        name: "StudyOptimizationData",
        fields: &[("InitialShapeVolume", 15)],
    },
    DefaultType {
        name: "SurfaceContactSettings",
        fields: &[("Tolerance", 15), ("ShellGapToleranceRatio", 15)],
    },
    DefaultType {
        name: "SurfaceMesh",
        fields: &[("Nodes", 2), ("Elements", 2), ("Fields", 3)],
    },
    DefaultType {
        name: "Tcode",
        fields: &[("TcodeId", 11), ("Description", 1), ("Values", 3)],
    },
    DefaultType {
        name: "TcodeEdit",
        fields: &[
            ("Name", 1),
            ("Units", 3),
            ("Labels", 3),
            ("DisplayFormats", 3),
            ("Defaults", 3),
            ("MinimumValue", 3),
            ("MinimumValueLessThanEqualTo", 3),
            ("MaximumValue", 3),
            ("MaximumValueGreaterThanEqualTo", 3),
        ],
    },
    DefaultType {
        name: "Temperature",
        fields: &[("Temperature", 15)],
    },
    DefaultType {
        name: "TemperatureLoad",
        fields: &[("Temperature", 15)],
    },
    DefaultType {
        name: "ThermalStress",
        fields: &[
            ("DefaultStressFreeReferenceTemperature", 15),
            ("IsRigidBodyModes", 5),
        ],
    },
    DefaultType {
        name: "TotalHeatGenerationLoad",
        fields: &[("Magnitude ", 15), ("TemperatureDependent", 3)],
    },
    DefaultType {
        name: "TransformationBase",
        fields: &[("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "TransformationOffset",
        fields: &[("Value", 15)],
    },
    DefaultType {
        name: "TransformationSymmetryPlane",
        fields: &[("SymmetryPlane", 2)],
    },
    DefaultType {
        name: "TransformationTranslation",
        fields: &[("Vector", 2)],
    },
    DefaultType {
        name: "TransientForceLoad",
        fields: &[("MultiplierCurveData", 3)],
    },
    DefaultType {
        name: "TransientPressureLoad",
        fields: &[("MultiplierCurveData", 3)],
    },
    DefaultType {
        name: "Tset",
        fields: &[
            ("TsetId", 11),
            ("TsetSubId", 11),
            ("Description", 1),
            ("Name", 1),
            ("Tcodes", 3),
        ],
    },
    DefaultType {
        name: "UnstructuredMesh",
        fields: &[("Nodes", 2), ("Elements", 2), ("Fields", 3)],
    },
    DefaultType {
        name: "Variation",
        fields: &[("Name", 1), ("Description", 1)],
    },
    DefaultType {
        name: "VariationSpecification",
        fields: &[
            ("GeometryVariations", 3),
            ("LoadVariations", 3),
            ("ConstraintVariations", 3),
            ("MaterialVariations", 3),
            ("OptimizationVariations", 3),
            ("ProcessConditionsVariations", 3),
            ("PortTransitionVariations", 3),
        ],
    },
    DefaultType {
        name: "Vector3d",
        fields: &[("X", 15), ("Y", 15), ("Z", 15)],
    },
    DefaultType {
        name: "Vent",
        fields: &[("PassRatio", 15), ("GapSize", 15), ("Simplify", 5)],
    },
    DefaultType {
        name: "VisualSurface",
        fields: &[("Attributes", 3)],
    },
    DefaultType {
        name: "VolumetricFlowSource",
        fields: &[
            ("FlowRate", 15),
            ("Simplify", 5),
            ("DirectionUnitVector", 2),
        ],
    },
    DefaultType {
        name: "VolumetricModel",
        fields: &[("FileEncodingType", 4), ("File", 20)],
    },
    DefaultType {
        name: "VolumetricModelBase",
        fields: &[
            ("ModelType", 4),
            ("Name", 1),
            ("Description", 1),
            ("Version", 1),
        ],
    },
];

/// The object types this library version knows besides the default types
/// (Appendix A): the remaining type and value names of the format's
/// vocabulary.
pub const EXTRA_KNOWN_TYPES: &[&str] = &[
    "Acceleration",
    "Additive",
    "Advice",
    "AllIterationsSolved",
    "AlternativeOutcomes",
    "Angle",
    "AppliedForce",
    "AppliedMoment",
    "Area",
    "Assembly",
    "AssemblyIds",
    "Attributes",
    "Automatic",
    "Axial",
    "Band",
    "Bearing",
    "Bitmap",
    "Bodies",
    "Body",
    "BodyIds",
    "Bonded",
    "Bool",
    "Buckling",
    "CalculatedThickness",
    "Canceled",
    "Cancelled",
    "Center",
    "CFDAnalysisType",
    "ColorMap",
    "Colors",
    "CombinedIsotropicKinematic",
    "Complete",
    "Conductivity",
    "Connector",
    "Constants",
    "ContactForce",
    "ContactPressure",
    "Convection",
    "Cool",
    "CoolIntermediateResultsNumber",
    "Created",
    "Curvature",
    "Curves",
    "Cutting",
    "Data",
    "Density",
    "DerivedKeepIn",
    "DerivedKeepOut",
    "Description",
    "DesignSpace",
    "DieCasting",
    "Displacement",
    "Displacements",
    "Done",
    "DruckerPrager",
    "Ecooling",
    "Edge",
    "EdgeIds",
    "EdgeLoop",
    "EffectiveStrain",
    "ElasticModulus",
    "ElectricalCurrentDensity",
    "Element",
    "ElementIds",
    "ElementThickness",
    "ElementTypes",
    "Energy",
    "EnvironmentTemperature",
    "EquivalentPlasticStrain",
    "EquivalentStrain",
    "Error",
    "Explicit",
    "ExplicitQuasiStatic",
    "ExtensionRate",
    "ExternalData",
    "Factor",
    "Failed",
    "FAME",
    "FEACSBulkResults",
    "FEACSStdOutStdErr",
    "FEACSStructuredMessageJson",
    "FiberLengthWeightedDistribution",
    "FiberOrientationTensor",
    "Filename",
    "Fill",
    "FillComplete",
    "FillFlowVsShotProfile",
    "FillInjectionFlowRate",
    "FillInjectionTime",
    "FillIntermediateResultsNumber",
    "FillPack",
    "FillPackWarp",
    "FillRegion",
    "FillSpeedVsStrokeProfile",
    "FirstPrincipalStrain",
    "FirstPrincipalStress",
    "FiveAxis",
    "Fixed",
    "Float32",
    "Float64",
    "Flow",
    "FlowAndTemperature",
    "FlowFieldScalarsConverged",
    "FlowVelocity",
    "FluctuationsConverged",
    "Fluid",
    "Force",
    "FourAxis",
    "Frame",
    "Free",
    "Frequency",
    "Frictionless",
    "FrozenLayerFraction",
    "FrozenLayerPercentage",
    "GenerativeDesign",
    "GenerativeDesignGeometry",
    "GenerativeDesignGeometryFluid",
    "Generic",
    "GeometryIds",
    "Global",
    "GlobalMaximumTemperatureConverged",
    "Glyph",
    "Gravity",
    "HeatFlux",
    "HeatPower",
    "HeatSource",
    "Hexahedron",
    "Hybrid",
    "HydrostaticPressure",
    "InertialRelief",
    "Information",
    "InjectionMolding",
    "InjectionMoldingAnalysis",
    "InjectionMoldingBase",
    "InjectionMoldingEnd",
    "InjectionMoldingFatal",
    "InjectionMoldingFlow",
    "InjectionMoldingGenerate",
    "InjectionMoldingGeometry",
    "InjectionMoldingInjectionLocation",
    "InjectionMoldingMaterial",
    "InjectionMoldingMesh",
    "InjectionMoldingParameter",
    "InjectionMoldingPrePipeline",
    "InjectionMoldingSimplify",
    "InjectionMoldingWarp",
    "Inlet",
    "Int32",
    "InternalHeat",
    "Interpolated",
    "Isotropic",
    "JsonWithCachedReferences",
    "JsonWithLightReferences",
    "JsonWithMixedReferences",
    "KeepIn",
    "KeepOut",
    "Kinematic",
    "Labels",
    "Lattice",
    "Length",
    "LevelSet",
    "Line",
    "Linear",
    "LinearStress",
    "Load",
    "Local",
    "LocalCylindrical",
    "LS3WorkflowType",
    "MagneticVectorPotential",
    "Manual",
    "Mass",
    "MassFlowRate",
    "MaterialId",
    "MaterialReductionOnly",
    "MaxAllowedTemperature",
    "MaximumElementLength",
    "MaximumTemperaturesConverged",
    "MaxPrincipalStrain",
    "MaxPrincipalStress",
    "MeltTemperature",
    "Mesh",
    "Meshes",
    "MeshingScaleFactor",
    "MeshLayers",
    "Milling",
    "MinPrincipalStrain",
    "MinPrincipalStress",
    "Mixed",
    "Modal",
    "MohrCoulomb",
    "MoldTemperature",
    "Moment",
    "MultiBlock",
    "Name",
    "NanoscopicLength",
    "Nastran",
    "NegativeVolume",
    "Node",
    "Node2D",
    "Node3D",
    "NodeIds",
    "NodeLayerNumber",
    "NodesDensity",
    "None",
    "Nonlinear",
    "NormalizedThickness",
    "Normals",
    "NormalXXStrain",
    "NormalXXStress",
    "NormalYYStrain",
    "NormalYYStress",
    "NormalZZStrain",
    "NormalZZStress",
    "NucleiNumberDensity",
    "Number",
    "NumberOfIterations",
    "OffsetBonded",
    "OptimizationLimit",
    "OriginalIds",
    "Outlet",
    "Pack",
    "PackComplete",
    "PackingPercentage",
    "PackIntermediateResultsNumber",
    "Parabolic",
    "Part",
    "PartIds",
    "Pending",
    "Percentage",
    "PercentageVsTimePackingProfile",
    "Persistent",
    "PlasticStrain",
    "PoissonRatio",
    "PolyEdge",
    "Polygon",
    "PolyLine",
    "Power",
    "PowerDensity",
    "PrescribedRotation",
    "PrescribedTranslation",
    "Preserve",
    "PreserveType",
    "PreserveVoxelCount",
    "PreserveVoxelSize",
    "Pressure",
    "PressureVsTimePackingProfile",
    "PrincipalStrain",
    "Pyramid",
    "Quadrangle",
    "QuadraticEdge",
    "QuadraticHexahedron",
    "QuadraticQuadrangle",
    "QuadraticTetrahedron",
    "QuadraticTriangle",
    "Radiation",
    "Ratio",
    "Rayleigh",
    "ReactionForce",
    "ReactionMoment",
    "ReferencePoint",
    "Release",
    "Remote",
    "RemoteForce",
    "RemoteMoment",
    "Resolution",
    "Rotation",
    "RotationalAcceleration",
    "RotationalVelocity",
    "Rough",
    "RunLength",
    "Running",
    "SafetyFactor",
    "ScalarisUniqueId",
    "SectionDiameters",
    "SectionType",
    "Seed",
    "Segmented",
    "SensitivityFiltering",
    "Separation",
    "SERA",
    "SetEdgeIds",
    "SetElementIds",
    "SetFaceIds",
    "SetNodeIds",
    "ShapeSensitivity",
    "ShearModulus",
    "ShearRate",
    "ShearStressWall",
    "ShearXYStrain",
    "ShearXYStress",
    "ShearXZStrain",
    "ShearXZStress",
    "ShearYZStrain",
    "ShearYZStress",
    "ShrinkageCompensationFactor",
    "SignedDistance",
    "Simulation",
    "SimulationGeometry",
    "SimulationParameter",
    "SingleColor",
    "Sliding",
    "Smooth",
    "SmoothedGlobalMaximumTemperatureConverged",
    "SolidAngle",
    "SolutionParameters",
    "SolverFreezerType",
    "SolverWorkerLog",
    "SourceIds",
    "SourceIdsMap",
    "SpecificHeat",
    "Specified",
    "StableFluid",
    "Standard",
    "Status",
    "SteadyState",
    "Stiffness",
    "Strain",
    "StrainEnergy",
    "Stress",
    "StressTensor",
    "Structural",
    "Structured",
    "Surface",
    "SurfaceIds",
    "Symmetric",
    "SymmetryPlane",
    "System",
    "SystemIds",
    "Table",
    "Target",
    "Tcodes",
    "Tesla",
    "Tetrahedron",
    "Texture",
    "Thermal",
    "ThermalDiffusivity",
    "ThermalExpansion",
    "ThermalGradient",
    "ThirdPrincipalStrain",
    "ThirdPrincipalStress",
    "ThreadedHole",
    "ThreeAxis",
    "Time",
    "TopoOpt",
    "Torque",
    "TotalHeatGeneration",
    "Traction",
    "Transformation",
    "Transient",
    "TransientForce",
    "TransientPressure",
    "Tresca",
    "Triangle",
    "TriangleStrip",
    "Tube",
    "TwoAxis",
    "TwoPointFiveAxis",
    "Type",
    "UInt64",
    "Undefined",
    "UndercutDepth",
    "UndercutLength",
    "Units",
    "Unknown",
    "Unresolved",
    "Unrestricted",
    "Unstructured",
    "Unsymmetric",
    "Values",
    "Velocity",
    "VelocityToPressureTransfer",
    "Version",
    "Vertex",
    "VESA",
    "Viscosity",
    "VMStress",
    "Voltage",
    "Volume",
    "VolumeConcentration",
    "VolumeFlowRate",
    "VolumeMap",
    "VolumetricFlowRate",
    "VolumetricShrinkage",
    "VolumetricStrain",
    "VonMises",
    "Voxel",
    "Warning",
    "Warp",
    "WarpComplete",
    "Wedge",
    "WeldLineDirection",
    "WithNut",
];

/// The default type of a type name.
#[must_use]
pub fn default_type(name: &str) -> Option<&'static DefaultType> {
    DEFAULT_TYPES.iter().find(|t| t.name == name)
}

/// Whether a type name is known to this library version.
#[must_use]
pub fn is_known_type(name: &str) -> bool {
    default_type(name).is_some() || EXTRA_KNOWN_TYPES.contains(&name)
}

/// The known base type a future type can be created as (port rule): the
/// longest `*Base` default type whose family stem ends the type name.
#[must_use]
pub fn base_type_for(name: &str) -> Option<&'static str> {
    DEFAULT_TYPES
        .iter()
        .filter_map(|t| {
            let stem = t.name.strip_suffix("Base")?;
            (!stem.is_empty() && name.ends_with(stem) && name != stem).then_some((t.name, stem))
        })
        .max_by_key(|(_, stem)| stem.len())
        .map(|(base, _)| base)
}

// ---------------------------------------------------------------------------
// the object model
// ---------------------------------------------------------------------------

/// The file stem of the root's relationships document.
pub const ROOT_RELATIONSHIPS_STEM: &str = "project";
/// The project root document.
pub const PROJECT_FILE: &str = "project.json";
/// The model-mapping document.
pub const MODEL_MAPPING_FILE: &str = "modelMapping.json";
/// The relationships document suffix.
pub const RELATIONSHIPS_SUFFIX: &str = ".relationships.json";
/// The message of a folder without the root document.
pub const MISSING_PROJECT_MESSAGE: &str = "folder does not contain project.json";

/// One related object: its id and the type the relationship names.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RelationshipEntry {
    /// The related object's id.
    pub id: String,
    /// The type the relationship names.
    pub type_name: String,
}

/// An object's external file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExternalFile {
    /// The extension after `.file.`, or `None` for a bare `.file`.
    pub extension: Option<String>,
    /// The file bytes.
    pub bytes: Vec<u8>,
}

impl ExternalFile {
    /// The file name of this external file for the object `id`.
    #[must_use]
    pub fn file_name(&self, id: &str) -> String {
        match &self.extension {
            Some(ext) => format!("{id}.file.{ext}"),
            None => format!("{id}.file"),
        }
    }
}

/// One Scalaris object: the `data` member of a document.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ScalarisObject {
    /// The id.
    pub id: String,
    /// The type name.
    pub type_name: String,
    /// The `attributes` object.
    pub attributes: Json,
    /// The `datafileattributes` object of file-backed data.
    pub data_file_attributes: Option<Json>,
    /// The related objects, in document order.
    pub relationships: Vec<RelationshipEntry>,
    /// The other members of `data`, kept for re-saving.
    pub extra: Vec<(String, Json)>,
    /// The type is unknown to this library version; the data was carried
    /// forward unchanged.
    pub future: bool,
    /// The `relationships` member as read: written back unchanged while the
    /// entries it gives are still [`ScalarisObject::relationships`], so the
    /// named relationships of a read document keep their names and shapes.
    pub relationships_source: Option<Json>,
    /// The external file, when the object has one.
    pub external: Option<ExternalFile>,
}

impl ScalarisObject {
    /// A new object with empty attributes.
    #[must_use]
    pub fn new(id: &str, type_name: &str) -> Self {
        Self {
            id: id.to_owned(),
            type_name: type_name.to_owned(),
            attributes: Json::Object(Vec::new()),
            data_file_attributes: None,
            relationships: Vec::new(),
            extra: Vec::new(),
            future: false,
            relationships_source: None,
            external: None,
        }
    }

    /// One attribute.
    #[must_use]
    pub fn attribute(&self, key: &str) -> Option<&Json> {
        self.attributes.get(key)
    }

    /// Sets one attribute, in place when it exists.
    pub fn set_attribute(&mut self, key: &str, value: Json) {
        self.attributes.set(key, value);
    }

    /// Adds a related object.
    pub fn relate(&mut self, id: &str, type_name: &str) {
        self.relationships.push(RelationshipEntry {
            id: id.to_owned(),
            type_name: type_name.to_owned(),
        });
    }

    /// The `data` member: `type`, `id`, `attributes`, then
    /// `datafileattributes`, the kept members and, with `inline`, the
    /// relationships.
    #[must_use]
    pub fn data_member(&self, inline_relationships: bool) -> Json {
        let mut members = vec![
            ("type".to_owned(), Json::string(&self.type_name)),
            ("id".to_owned(), Json::string(&self.id)),
            ("attributes".to_owned(), self.attributes.clone()),
        ];
        if let Some(dfa) = &self.data_file_attributes {
            members.push(("datafileattributes".to_owned(), dfa.clone()));
        }
        members.extend(self.extra.iter().cloned());
        if inline_relationships && !self.relationships.is_empty() {
            members.push(("relationships".to_owned(), self.relationships_json()));
        }
        Json::Object(members)
    }

    /// The `relationships` member to write: the member as read while it
    /// still gives the current entries, otherwise every entry under one
    /// `data` array.
    #[must_use]
    pub fn relationships_json(&self) -> Json {
        if let Some(source) = &self.relationships_source
            && relationships_of(Some(source), &self.id).is_ok_and(|e| e == self.relationships)
        {
            return source.clone();
        }
        relationships_member(&self.relationships)
    }

    /// The object document text: `{"data": ...}`.
    #[must_use]
    pub fn document_text(&self) -> String {
        json::to_text(&Json::Object(vec![(
            "data".to_owned(),
            self.data_member(false),
        )]))
    }
}

/// The `{"data": [{id, type}, ...]}` relationships member.
fn relationships_member(entries: &[RelationshipEntry]) -> Json {
    Json::Object(vec![(
        "data".to_owned(),
        Json::Array(
            entries
                .iter()
                .map(|e| {
                    Json::Object(vec![
                        ("id".to_owned(), Json::string(&e.id)),
                        ("type".to_owned(), Json::string(&e.type_name)),
                    ])
                })
                .collect(),
        ),
    )])
}

/// A Scalaris project: the root object and every other object.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Project {
    /// The root object (`project.json`).
    pub root: ScalarisObject,
    /// The other objects, in id order (numeric ids by value first).
    pub objects: Vec<ScalarisObject>,
    /// The model-mapping document.
    pub model_mapping: Option<Json>,
}

impl Project {
    /// A new project with a `Project` root of this id, stamped with the
    /// library version.
    #[must_use]
    pub fn new(root_id: &str) -> Self {
        let mut root = ScalarisObject::new(root_id, "Project");
        root.set_attribute("Version", Json::string(LIBRARY_VERSION));
        Self {
            root,
            objects: Vec::new(),
            model_mapping: None,
        }
    }

    /// The object with an id (the root included).
    #[must_use]
    pub fn object(&self, id: &str) -> Option<&ScalarisObject> {
        if self.root.id == id {
            return Some(&self.root);
        }
        self.objects.iter().find(|o| o.id == id)
    }

    /// Adds an object, keeping the id order. A repeated id fails.
    ///
    /// # Errors
    /// [`ReadError`] with [`ReaderKind::ReadingObject`] for a repeated or
    /// unusable id.
    pub fn add(&mut self, object: ScalarisObject) -> Result<(), ReadError> {
        check_id(&object.id)?;
        if self.object(&object.id).is_some() {
            return Err(ReadError::new(
                ReaderKind::ReadingObject,
                format!("duplicate object id {}", object.id),
            ));
        }
        let pos = self
            .objects
            .partition_point(|o| id_order(&o.id, &object.id).is_lt());
        self.objects.insert(pos, object);
        Ok(())
    }

    /// The single-file form: the root under `data`, the objects under
    /// `included` with their relationships inline, and the model mapping
    /// under `modelMapping`. External files are not part of it.
    #[must_use]
    pub fn to_single_document(&self) -> String {
        let mut members = vec![
            ("data".to_owned(), self.root.data_member(true)),
            (
                "included".to_owned(),
                Json::Array(self.objects.iter().map(|o| o.data_member(true)).collect()),
            ),
        ];
        if let Some(mapping) = &self.model_mapping {
            members.push(("modelMapping".to_owned(), mapping.clone()));
        }
        json::to_text(&Json::Object(members))
    }

    /// Reads the single-file form, with the reading rules of the folder
    /// reader.
    ///
    /// # Errors
    /// [`ReadError`] for a syntax error or a rejected version.
    pub fn from_single_document(text: &str) -> Result<ReadOutcome, ReadError> {
        let doc = parse_json(text, "the single document")?;
        let mut diags = Vec::new();
        let root_data = doc
            .get("data")
            .ok_or_else(|| syntax("the single document has no data member"))?;
        let mut root = object_from_data(root_data, None, "the single document")?;
        root.relationships = inline_relationships(root_data, &root.id)?;
        root.relationships_source = root_data.get("relationships").cloned();
        check_root_version(&root, &mut diags)?;
        let mut project = Project {
            root,
            objects: Vec::new(),
            model_mapping: doc.get("modelMapping").cloned(),
        };
        if let Some(included) = doc.get("included") {
            let items = included
                .as_array()
                .ok_or_else(|| syntax("included is not an array"))?;
            for item in items {
                let mut object = object_from_data(item, None, "the single document")?;
                object.relationships = inline_relationships(item, &object.id)?;
                object.relationships_source = item.get("relationships").cloned();
                if let Some(object) = admit(object, &mut diags) {
                    project.add(object)?;
                }
            }
        }
        check_relationship_types(&mut project, &mut diags);
        Ok(ReadOutcome {
            project,
            diagnostics: diags,
        })
    }
}

/// The id order: numeric ids by value first, then the others by text.
fn id_order(a: &str, b: &str) -> std::cmp::Ordering {
    match (a.parse::<u64>(), b.parse::<u64>()) {
        (Ok(x), Ok(y)) => x.cmp(&y),
        (Ok(_), Err(_)) => std::cmp::Ordering::Less,
        (Err(_), Ok(_)) => std::cmp::Ordering::Greater,
        (Err(_), Err(_)) => a.cmp(b),
    }
}

/// An id must be a usable file stem: non-empty, without path separators,
/// not `.`/`..`, not the root relationships stem and not ending in a
/// reserved suffix.
fn check_id(id: &str) -> Result<(), ReadError> {
    let bad = id.is_empty()
        || id == "."
        || id == ".."
        || id.contains(['/', '\\', '\0'])
        || id == ROOT_RELATIONSHIPS_STEM
        || id == "modelMapping"
        || id.ends_with(".relationships")
        || id.contains(".file");
    if bad {
        return Err(ReadError::new(
            ReaderKind::ReadingObject,
            format!("the id {id:?} cannot name an object document"),
        ));
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// diagnostics and errors
// ---------------------------------------------------------------------------

/// How serious a diagnostic is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Severity {
    /// Informational: the read went on as specified.
    Information,
    /// A warning: something was skipped or kept as read.
    Warning,
}

/// One reader diagnostic.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Diagnostic {
    /// The kind.
    pub kind: ReaderKind,
    /// The severity.
    pub severity: Severity,
    /// The status code of the kind.
    pub code: i32,
    /// The message.
    pub message: String,
}

impl Diagnostic {
    fn warning(kind: ReaderKind, message: impl Into<String>) -> Self {
        Self {
            kind,
            severity: Severity::Warning,
            code: kind.code(),
            message: message.into(),
        }
    }
}

/// A fatal reader or writer failure.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReadError {
    /// The kind.
    pub kind: ReaderKind,
    /// The status code of the kind.
    pub code: i32,
    /// The message.
    pub message: String,
}

impl ReadError {
    fn new(kind: ReaderKind, message: impl Into<String>) -> Self {
        Self {
            kind,
            code: kind.code(),
            message: message.into(),
        }
    }
}

impl fmt::Display for ReadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?} ({}): {}", self.kind, self.code, self.message)
    }
}

impl std::error::Error for ReadError {}

fn syntax(message: impl Into<String>) -> ReadError {
    ReadError::new(ReaderKind::JsonSyntax, message)
}

/// A read project and the diagnostics of the read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReadOutcome {
    /// The project.
    pub project: Project,
    /// The diagnostics, in reading order.
    pub diagnostics: Vec<Diagnostic>,
}

// ---------------------------------------------------------------------------
// value encoding
// ---------------------------------------------------------------------------

/// `value` in the C `%.{precision}g` form: `precision` significant digits,
/// scientific notation when the decimal exponent is below −4 or not below
/// `precision`, trailing zeros (and a bare decimal point) removed, and an
/// exponent of at least two digits with its sign.
fn format_g(value: f64, precision: usize) -> String {
    if value == 0.0 {
        return if value.is_sign_negative() { "-0" } else { "0" }.to_owned();
    }
    let scientific = format!("{:.*e}", precision - 1, value);
    let (mantissa, exponent) = scientific.split_once('e').unwrap_or((&scientific, "0"));
    let exponent: i32 = exponent.parse().unwrap_or(0);
    let strip = |text: &str| -> String {
        if text.contains('.') {
            text.trim_end_matches('0').trim_end_matches('.').to_owned()
        } else {
            text.to_owned()
        }
    };
    let digits = i32::try_from(precision).unwrap_or(i32::MAX);
    if exponent < -4 || exponent >= digits {
        let sign = if exponent < 0 { '-' } else { '+' };
        format!("{}e{sign}{:02}", strip(mantissa), exponent.unsigned_abs())
    } else {
        let decimals = usize::try_from(digits - 1 - exponent).unwrap_or(0);
        strip(&format!("{value:.decimals$}"))
    }
}

/// Appends `.0` to a number text with neither a decimal point nor an
/// exponent, so it reads back as a real.
fn as_real_text(mut text: String) -> String {
    if !text.contains(['.', 'e', 'E']) {
        text.push_str(".0");
    }
    text
}

/// A double attribute value: 17 significant digits, a real form always
/// (`1.0`, never `1`), NaN as `null` and either infinity as the largest
/// finite double.
#[must_use]
pub fn double_value(value: f64) -> Json {
    if value.is_nan() {
        return Json::Null;
    }
    let value = if value.is_infinite() { f64::MAX } else { value };
    Json::Number(as_real_text(format_g(value, 17)))
}

/// A single-precision attribute value: 9 significant digits, otherwise as
/// [`double_value`] (an infinity becomes the largest finite double, printed
/// with 9 digits).
#[must_use]
pub fn float_value(value: f32) -> Json {
    if value.is_nan() {
        return Json::Null;
    }
    let value = if value.is_infinite() {
        f64::MAX
    } else {
        f64::from(value)
    };
    Json::Number(as_real_text(format_g(value, 9)))
}

/// A string attribute value. Backspace, tab, line feed, form feed, carriage
/// return, the quotation mark and the backslash are escaped; every other
/// character is written as is. The text ends at its first NUL.
#[must_use]
pub fn string_value(text: &str) -> Json {
    let text = text.split('\0').next().unwrap_or_default();
    let mut out = String::with_capacity(text.len() + 2);
    out.push('"');
    for c in text.chars() {
        match c {
            '\u{8}' => out.push_str("\\b"),
            '\t' => out.push_str("\\t"),
            '\n' => out.push_str("\\n"),
            '\u{c}' => out.push_str("\\f"),
            '\r' => out.push_str("\\r"),
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c => out.push(c),
        }
    }
    out.push('"');
    Json::StringLit(out)
}

/// A time attribute value from seconds since the Unix epoch, in UTC as
/// `YYYY-MM-DDTHH:MM:SSZ`.
#[must_use]
pub fn time_value(unix_seconds: i64) -> Json {
    let days = unix_seconds.div_euclid(86_400);
    let secs = unix_seconds.rem_euclid(86_400);
    // Civil date from days since 1970-01-01 (proleptic Gregorian).
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    string_value(&format!(
        "{year:04}-{month:02}-{day:02}T{:02}:{:02}:{:02}Z",
        secs / 3600,
        secs % 3600 / 60,
        secs % 60
    ))
}

// ---------------------------------------------------------------------------
// the reader
// ---------------------------------------------------------------------------

fn parse_json(text: &str, document: &str) -> Result<Json, ReadError> {
    json::parse(text).map_err(|e| syntax(format!("{document}: {}", e.message())))
}

fn read_text(path: &Path) -> Result<String, ReadError> {
    let bytes = fs::read(path)
        .map_err(|e| ReadError::new(ReaderKind::ReadingFile, format!("{}: {e}", path.display())))?;
    String::from_utf8(bytes).map_err(|_| {
        ReadError::new(
            ReaderKind::ReadingJson,
            format!("{} is not UTF-8 text", path.display()),
        )
    })
}

/// Builds an object from a `data` member. `stem` is the document's file
/// stem, used as the id when `data` carries none.
fn object_from_data(
    data: &Json,
    stem: Option<&str>,
    document: &str,
) -> Result<ScalarisObject, ReadError> {
    let members = data
        .as_object()
        .ok_or_else(|| syntax(format!("{document}: data is not an object")))?;
    let type_name = data
        .get("type")
        .and_then(Json::text)
        .ok_or_else(|| syntax(format!("{document}: data has no type")))?;
    let id = match data.get("id") {
        Some(Json::Number(n)) => n.clone(),
        Some(value) => value
            .text()
            .ok_or_else(|| syntax(format!("{document}: the id is not a string")))?,
        None => stem
            .map(str::to_owned)
            .ok_or_else(|| syntax(format!("{document}: data has no id")))?,
    };
    let attributes = match data.get("attributes") {
        Some(a @ Json::Object(_)) => a.clone(),
        Some(_) => return Err(syntax(format!("{document}: attributes is not an object"))),
        None => Json::Object(Vec::new()),
    };
    let extra = members
        .iter()
        .filter(|(k, _)| {
            !matches!(
                k.as_str(),
                "type" | "id" | "attributes" | "datafileattributes" | "relationships"
            )
        })
        .cloned()
        .collect();
    Ok(ScalarisObject {
        id,
        type_name,
        attributes,
        data_file_attributes: data.get("datafileattributes").cloned(),
        relationships: Vec::new(),
        extra,
        future: false,
        relationships_source: None,
        external: None,
    })
}

/// The entries of one relationship member of `owner`: its `data` is one
/// `{ "id", "type" }` entry (a single related object) or an array of them.
/// A member without `data` is a syntax error, so is a `data` that is
/// neither and an entry without its `id` or `type`; each message names the
/// owner id.
fn relationship_entries(member: &Json, owner: &str) -> Result<Vec<RelationshipEntry>, ReadError> {
    let Some(data) = member.get("data") else {
        return Err(syntax(format!(
            "the relationships of {owner} are malformed"
        )));
    };
    let entry = |item: &Json| {
        let id = item.get("id").and_then(Json::text);
        let type_name = item.get("type").and_then(Json::text);
        match (id, type_name) {
            (Some(id), Some(type_name)) => Ok(RelationshipEntry { id, type_name }),
            _ => Err(syntax(format!(
                "a relationship entry of {owner} lacks its id or type"
            ))),
        }
    };
    match data {
        Json::Object(_) => Ok(vec![entry(data)?]),
        Json::Array(items) => items.iter().map(entry).collect(),
        _ => Err(syntax(format!(
            "a relationship of {owner} has a data member that is neither an entry nor an array"
        ))),
    }
}

/// The entries of the inline `relationships` member of `data`: each member
/// of it is one named relationship.
fn inline_relationships(data: &Json, owner: &str) -> Result<Vec<RelationshipEntry>, ReadError> {
    relationships_of(data.get("relationships"), owner)
}

/// The entries of every named relationship of a `relationships` member.
fn relationships_of(
    member: Option<&Json>,
    owner: &str,
) -> Result<Vec<RelationshipEntry>, ReadError> {
    let Some(member) = member else {
        return Ok(Vec::new());
    };
    // The written form keeps every entry under one `data` member; a member
    // of named relationships holds one `data` member each.
    if member.get("data").is_some() {
        return relationship_entries(member, owner);
    }
    let Some(named) = member.as_object() else {
        return Err(syntax(format!(
            "the relationships of {owner} are malformed"
        )));
    };
    let mut out = Vec::new();
    for (_, relation) in named {
        out.extend(relationship_entries(relation, owner)?);
    }
    Ok(out)
}

/// The message of every version-format failure.
pub const BAD_VERSION_FORMAT_MESSAGE: &str =
    "the Version is not three non-negative numbers major.minor.patch";

/// The version rules on the root's `Version` attribute.
fn check_root_version(root: &ScalarisObject, diags: &mut Vec<Diagnostic>) -> Result<(), ReadError> {
    // The root's `attributes` is searched for `Version`; a root without one
    // is accepted unchecked. The value is taken as text the way a JSON value
    // converts to a string: null is empty, a Boolean is `true`/`false`, a
    // number is its literal.
    let Some(value) = root.attribute("Version") else {
        return Ok(());
    };
    let bad_format = || ReadError::new(ReaderKind::BadVersionFormat, BAD_VERSION_FORMAT_MESSAGE);
    let text = match value {
        Json::Null => String::new(),
        Json::Bool(b) => b.to_string(),
        Json::Number(literal) => literal.clone(),
        Json::StringLit(_) => value.text().unwrap_or_default(),
        // An array or object does not convert to text; conversion failures
        // are reported as the format failure.
        Json::Array(_) | Json::Object(_) => return Err(bad_format()),
    };
    let components = parse_version(&text).map_err(|_| bad_format())?;
    if !version_format_ok(components) {
        return Err(bad_format());
    }
    let library = parse_version(LIBRARY_VERSION).unwrap_or([0, 0, 0]);
    match check_version(components, library) {
        VersionCheck::MajorFailure => Err(ReadError::new(
            ReaderKind::HigherVersion,
            format!(
                "the project's version {text} has a newer major than this reader's \
                 {LIBRARY_VERSION}"
            ),
        )),
        VersionCheck::MinorWarning => {
            diags.push(Diagnostic::warning(
                ReaderKind::HigherVersionWarning,
                format!(
                    "the project's version {text} has a newer minor than this reader's \
                     {LIBRARY_VERSION}"
                ),
            ));
            Ok(())
        }
        VersionCheck::Ok | VersionCheck::Bypassed => Ok(()),
    }
}

/// The future-object outcome (§4.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FutureObjectOutcome {
    /// The type is known: not a future object.
    KnownType,
    /// The unknown data is carried forward for re-saving: a known base
    /// type can be created.
    CarriedForward,
    /// Skipped with a warning: no base type can be created.
    SkippedWithWarning,
}

/// The future-object handling of a type name (§4.2).
#[must_use]
pub fn future_object_outcome(type_name: &str) -> FutureObjectOutcome {
    if is_known_type(type_name) {
        FutureObjectOutcome::KnownType
    } else if base_type_for(type_name).is_some() {
        FutureObjectOutcome::CarriedForward
    } else {
        FutureObjectOutcome::SkippedWithWarning
    }
}

/// Applies the future-object and field-kind rules; `None` when the object
/// is skipped.
fn admit(mut object: ScalarisObject, diags: &mut Vec<Diagnostic>) -> Option<ScalarisObject> {
    match future_object_outcome(&object.type_name) {
        FutureObjectOutcome::KnownType => {
            check_field_kinds(&object, diags);
            Some(object)
        }
        FutureObjectOutcome::CarriedForward => {
            diags.push(Diagnostic {
                kind: ReaderKind::FutureObjectLoaded,
                severity: Severity::Information,
                code: ReaderKind::FutureObjectLoaded.code(),
                message: format!(
                    "object {} has the type {}, unknown to reader version {LIBRARY_VERSION}; it \
                     is kept as a {} and its unknown data is written back unchanged",
                    object.id,
                    object.type_name,
                    base_type_for(&object.type_name).unwrap_or_default()
                ),
            });
            object.future = true;
            Some(object)
        }
        FutureObjectOutcome::SkippedWithWarning => {
            diags.push(Diagnostic::warning(
                ReaderKind::ReadingFutureObject,
                format!(
                    "object {} has the type {}, unknown to reader version {LIBRARY_VERSION}, \
                     and no known base type can hold it; skipped",
                    object.id, object.type_name
                ),
            ));
            None
        }
    }
}

/// Checks the attributes of a known type against its field table.
fn check_field_kinds(object: &ScalarisObject, diags: &mut Vec<Diagnostic>) {
    let Some(table) = default_type(&object.type_name) else {
        return;
    };
    for (key, code) in table.fields {
        let Some(value) = object.attribute(key) else {
            continue;
        };
        let kind = FieldKind::from_code(*code);
        if kind == FieldKind::Double {
            if let Json::Number(_) = value {
                if value.as_f64().is_none_or(|v| !v.is_finite()) {
                    diags.push(Diagnostic::warning(
                        ReaderKind::JsonValueOutOfRange,
                        format!("{}.{key} is out of range for a double", object.id),
                    ));
                }
                continue;
            }
            diags.push(Diagnostic::warning(
                ReaderKind::JsonValueNotConvertibleToReal,
                format!("{}.{key} is not convertible to a real", object.id),
            ));
            continue;
        }
        if !kind.accepts(value) {
            diags.push(Diagnostic::warning(
                ReaderKind::ReadingObject,
                format!("{}.{key} does not have the kind {kind:?}", object.id),
            ));
        }
    }
}

/// Drops the relationship entries whose type does not match the related
/// object's type, with a warning each.
fn check_relationship_types(project: &mut Project, diags: &mut Vec<Diagnostic>) {
    let types: BTreeMap<String, String> = std::iter::once(&project.root)
        .chain(project.objects.iter())
        .map(|o| (o.id.clone(), o.type_name.clone()))
        .collect();
    for owner in std::iter::once(&mut project.root).chain(project.objects.iter_mut()) {
        owner
            .relationships
            .retain(|entry| match types.get(&entry.id) {
                Some(actual) if *actual != entry.type_name => {
                    diags.push(Diagnostic::warning(
                        ReaderKind::ReadingObject,
                        format!(
                            "a relationship names {} as a {}, but its document holds a \
                             {actual}; skipped",
                            entry.id, entry.type_name
                        ),
                    ));
                    false
                }
                _ => true,
            });
    }
}

/// The document kinds of a folder entry name.
enum Entry {
    Project,
    ModelMapping,
    Relationships(String),
    External {
        stem: String,
        extension: Option<String>,
    },
    Object(String),
    Other,
}

fn classify(name: &str) -> Entry {
    if name == PROJECT_FILE {
        return Entry::Project;
    }
    if name == MODEL_MAPPING_FILE {
        return Entry::ModelMapping;
    }
    if let Some(stem) = name.strip_suffix(RELATIONSHIPS_SUFFIX) {
        return Entry::Relationships(stem.to_owned());
    }
    if let Some(stem) = name.strip_suffix(".file") {
        return Entry::External {
            stem: stem.to_owned(),
            extension: None,
        };
    }
    if let Some((stem, ext)) = name.split_once(".file.") {
        return Entry::External {
            stem: stem.to_owned(),
            extension: Some(ext.to_owned()),
        };
    }
    if let Some(stem) = name.strip_suffix(".json") {
        return Entry::Object(stem.to_owned());
    }
    Entry::Other
}

/// Reads one object document and its external file directly (the direct
/// load of a binary serializer). The id defaults to the file stem; the
/// external file is `<id>.file.<attributes.extension>`, else `<id>.file`,
/// next to the document. No future-object handling applies: the object is
/// returned as read.
///
/// # Errors
/// [`ReadError`] for an unreadable file or a syntax error.
pub fn read_object_document(path: &Path) -> Result<ScalarisObject, ReadError> {
    let text = read_text(path)?;
    let name = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or_default();
    let stem = name.strip_suffix(".json").unwrap_or(name);
    let doc = parse_json(&text, name)?;
    let data = doc
        .get("data")
        .ok_or_else(|| syntax(format!("{name}: no data member")))?;
    let mut object = object_from_data(data, Some(stem), name)?;
    let dir = path.parent().unwrap_or_else(|| Path::new("."));
    let extension = object.attribute("extension").and_then(Json::text);
    let candidates = [
        extension.clone().map(|ext| ExternalFile {
            extension: Some(ext),
            bytes: Vec::new(),
        }),
        Some(ExternalFile {
            extension: None,
            bytes: Vec::new(),
        }),
    ];
    for candidate in candidates.into_iter().flatten() {
        let file = dir.join(candidate.file_name(&object.id));
        if file.is_file() {
            let bytes = fs::read(&file).map_err(|e| {
                ReadError::new(ReaderKind::ReadingFile, format!("{}: {e}", file.display()))
            })?;
            object.external = Some(ExternalFile {
                extension: candidate.extension,
                bytes,
            });
            break;
        }
    }
    Ok(object)
}

/// Writes one object document and its external file directly into `dir`
/// (the direct save of a binary serializer).
///
/// # Errors
/// [`ReadError`] for an unusable id or a write failure.
pub fn write_object_document(dir: &Path, object: &ScalarisObject) -> Result<(), ReadError> {
    check_id(&object.id)?;
    write_file(
        &dir.join(format!("{}.json", object.id)),
        object.document_text().as_bytes(),
    )?;
    if let Some(external) = &object.external {
        write_file(&dir.join(external.file_name(&object.id)), &external.bytes)?;
    }
    Ok(())
}

fn write_file(path: &Path, bytes: &[u8]) -> Result<(), ReadError> {
    fs::write(path, bytes)
        .map_err(|e| ReadError::new(ReaderKind::ReadingFile, format!("{}: {e}", path.display())))
}

/// Reads a project folder (§4.2).
///
/// # Errors
/// [`ReadError`]: [`ReaderKind::PathNotDirectory`] when `dir` is not a
/// directory, [`ReaderKind::ReadingFile`] when `project.json` is missing
/// or a file cannot be read, [`ReaderKind::JsonSyntax`] for a syntax error
/// or a malformed relationships document, and the version failures.
pub fn read_project(dir: &Path) -> Result<ReadOutcome, ReadError> {
    if !dir.is_dir() {
        return Err(ReadError::new(
            ReaderKind::PathNotDirectory,
            format!("{} is not a directory", dir.display()),
        ));
    }
    let project_path = dir.join(PROJECT_FILE);
    if !project_path.is_file() {
        return Err(ReadError::new(
            ReaderKind::ReadingFile,
            MISSING_PROJECT_MESSAGE,
        ));
    }
    let mut diags = Vec::new();
    let root_doc = parse_json(&read_text(&project_path)?, PROJECT_FILE)?;
    let root_data = root_doc
        .get("data")
        .ok_or_else(|| syntax("project.json has no data member"))?;
    let root = object_from_data(root_data, None, PROJECT_FILE)?;
    check_root_version(&root, &mut diags)?;
    let mut project = Project {
        root,
        objects: Vec::new(),
        model_mapping: None,
    };

    let mut names: Vec<String> = fs::read_dir(dir)
        .map_err(|e| ReadError::new(ReaderKind::ReadingFile, format!("{}: {e}", dir.display())))?
        .filter_map(Result::ok)
        .filter(|e| e.path().is_file())
        .filter_map(|e| e.file_name().into_string().ok())
        .collect();
    names.sort();

    let mut relationships = Vec::new();
    let mut externals = Vec::new();
    for name in &names {
        let path = dir.join(name);
        match classify(name) {
            Entry::Project | Entry::Other => {}
            Entry::ModelMapping => {
                project.model_mapping = Some(parse_json(&read_text(&path)?, name)?);
            }
            Entry::Relationships(owner) => relationships.push((owner, path)),
            Entry::External { stem, extension } => externals.push((stem, extension, path)),
            Entry::Object(stem) => {
                let doc = parse_json(&read_text(&path)?, name)?;
                let Some(data) = doc.get("data") else {
                    diags.push(Diagnostic::warning(
                        ReaderKind::ReadingObject,
                        format!("{name} has no data member; skipped"),
                    ));
                    continue;
                };
                let object = object_from_data(data, Some(&stem), name)?;
                if object.id != stem {
                    diags.push(Diagnostic::warning(
                        ReaderKind::ReadingObject,
                        format!("{name} holds the id {}; read under that id", object.id),
                    ));
                }
                if let Some(object) = admit(object, &mut diags) {
                    if project.object(&object.id).is_some() {
                        diags.push(Diagnostic::warning(
                            ReaderKind::ReadingObject,
                            format!("{name} repeats the id {}; skipped", object.id),
                        ));
                        continue;
                    }
                    let pos = project
                        .objects
                        .partition_point(|o| id_order(&o.id, &object.id).is_lt());
                    project.objects.insert(pos, object);
                }
            }
        }
    }

    for (owner, path) in relationships {
        let name = path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or_default()
            .to_owned();
        let doc = parse_json(&read_text(&path)?, &name)?;
        let owner_id = if owner == ROOT_RELATIONSHIPS_STEM {
            project.root.id.clone()
        } else {
            owner.clone()
        };
        let member = doc
            .get("relationships")
            .ok_or_else(|| syntax(format!("the relationships of {owner_id} are malformed")))?;
        let entries = relationships_of(Some(member), &owner_id)?;
        let target = if owner == ROOT_RELATIONSHIPS_STEM {
            Some(&mut project.root)
        } else {
            project.objects.iter_mut().find(|o| o.id == owner)
        };
        match target {
            Some(object) => {
                object.relationships.extend(entries);
                object.relationships_source = Some(member.clone());
            }
            None => diags.push(Diagnostic::warning(
                ReaderKind::ReadingObject,
                format!("{name} names no object of this project; skipped"),
            )),
        }
    }

    for (stem, extension, path) in externals {
        let Some(object) = project.objects.iter_mut().find(|o| o.id == stem) else {
            diags.push(Diagnostic::warning(
                ReaderKind::ReadingFile,
                format!("{} belongs to no object; skipped", path.display()),
            ));
            continue;
        };
        let wanted = object.attribute("extension").and_then(Json::text);
        if wanted.is_some() && wanted != extension {
            diags.push(Diagnostic::warning(
                ReaderKind::ReadingFile,
                format!(
                    "{} does not match the extension of object {stem}; skipped",
                    path.display()
                ),
            ));
            continue;
        }
        if object.external.is_some() {
            continue;
        }
        let bytes = fs::read(&path).map_err(|e| {
            ReadError::new(ReaderKind::ReadingFile, format!("{}: {e}", path.display()))
        })?;
        object.external = Some(ExternalFile { extension, bytes });
    }

    for object in &project.objects {
        if object.data_file_attributes.is_some() && object.external.is_none() {
            diags.push(Diagnostic::warning(
                ReaderKind::ReadingFile,
                format!(
                    "object {} is file-backed but its file is missing",
                    object.id
                ),
            ));
        }
    }

    check_relationship_types(&mut project, &mut diags);
    Ok(ReadOutcome {
        project,
        diagnostics: diags,
    })
}

/// Writes a project folder in the separated form (§4.2): `project.json`,
/// one `<id>.json` per object, one `<owner>.relationships.json` per owner
/// with relationships, the external files and `modelMapping.json`. The
/// folder is created when missing; existing files of the same names are
/// replaced.
///
/// # Errors
/// [`ReadError`] for an unusable id or a write failure.
pub fn write_project(project: &Project, dir: &Path) -> Result<(), ReadError> {
    fs::create_dir_all(dir)
        .map_err(|e| ReadError::new(ReaderKind::ReadingFile, format!("{}: {e}", dir.display())))?;
    write_file(
        &dir.join(PROJECT_FILE),
        project.root.document_text().as_bytes(),
    )?;
    let relationships_doc = |object: &ScalarisObject| {
        json::to_text(&Json::Object(vec![(
            "relationships".to_owned(),
            object.relationships_json(),
        )]))
    };
    if !project.root.relationships.is_empty() {
        write_file(
            &dir.join(format!("{ROOT_RELATIONSHIPS_STEM}{RELATIONSHIPS_SUFFIX}")),
            relationships_doc(&project.root).as_bytes(),
        )?;
    }
    for object in &project.objects {
        write_object_document(dir, object)?;
        if !object.relationships.is_empty() {
            write_file(
                &dir.join(format!("{}{RELATIONSHIPS_SUFFIX}", object.id)),
                relationships_doc(object).as_bytes(),
            )?;
        }
    }
    if let Some(mapping) = &project.model_mapping {
        write_file(
            &dir.join(MODEL_MAPPING_FILE),
            json::to_text(mapping).as_bytes(),
        )?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn find(name: &str) -> &'static DefaultType {
        DEFAULT_TYPES.iter().find(|t| t.name == name).unwrap()
    }

    #[test]
    fn table_counts_match_the_inventory() {
        // 241 default types with 771 named entries across the tables.
        assert_eq!(DEFAULT_TYPES.len(), 241);
        let total: usize = DEFAULT_TYPES.iter().map(|t| t.fields.len()).sum();
        assert_eq!(total, 771);
    }

    #[test]
    fn space_ending_keys_are_preserved() {
        // ProblemDefinitionStudyBase carries `Attributes ` (kind 3) with its
        // trailing space before the equals sign.
        let pdb = find("ProblemDefinitionStudyBase");
        assert!(pdb.fields.contains(&("Attributes ", 3)));
        assert!(pdb.fields.contains(&("DesignationsAssignment", 3)));
        // TotalHeatGenerationLoad carries `Magnitude ` (kind 15).
        let thgl = find("TotalHeatGenerationLoad");
        assert!(thgl.fields.contains(&("Magnitude ", 15)));
        assert!(thgl.fields.contains(&("TemperatureDependent", 3)));
        // No other field name ends in a space.
        for t in DEFAULT_TYPES {
            for (name, _) in t.fields {
                assert!(
                    name.ends_with(' ') == matches!(*name, "Attributes " | "Magnitude "),
                    "{name}"
                );
            }
        }
    }

    #[test]
    fn selected_field_tables() {
        // ForceLoad: Magnitude, DirectionUnitVector, ActAlongNormal,
        // LimitTarget, PerEntity.
        let force = find("ForceLoad");
        assert_eq!(
            force.fields,
            &[
                ("Magnitude", 15),
                ("DirectionUnitVector", 2),
                ("ActAlongNormal", 5),
                ("LimitTarget", 16),
                ("PerEntity", 5),
            ]
        );
        // A pressure load has only the numeric Magnitude locally; the LoadBase
        // metadata is supplied separately.
        assert_eq!(find("PressureLoad").fields, &[("Magnitude", 15)]);
        // Vector3d: X, Y and Z share the Magnitude kind (doubles).
        let v3 = find("Vector3d");
        assert_eq!(v3.fields, &[("X", 15), ("Y", 15), ("Z", 15)]);
        // A type without local fields has an empty list.
        assert!(find("GeometryIdealizationBase").fields.is_empty());
        assert!(find("Project").fields.is_empty());
        assert!(find("ProjectSimulation").fields.is_empty());
        assert!(find("RigidBody").fields.is_empty());
    }

    #[test]
    fn library_version_parses_to_three_components() {
        assert_eq!(parse_version(LIBRARY_VERSION).unwrap(), [14, 160, 6]);
    }

    #[test]
    fn version_split_needs_exactly_three_fields() {
        // A field count other than three sets all components to −1.
        assert_eq!(parse_version("14.160").unwrap(), [-1, -1, -1]);
        assert_eq!(parse_version("14.160.6.1").unwrap(), [-1, -1, -1]);
        // And the −1 components fail the format check.
        assert!(!version_format_ok([-1, -1, -1]));
        assert!(version_format_ok([14, 160, 6]));
        // Negative components fail the format check with −9991.
        let negative = parse_version("-5.1.2").unwrap();
        assert_eq!(negative, [-5, 1, 2]);
        assert!(!version_format_ok(negative));
        assert_eq!(NEGATIVE_COMPONENT_CODE, -9991);
    }

    #[test]
    fn version_fields_use_signed_prefix_parsing() {
        // A decimal prefix suffices even with trailing text.
        assert_eq!(parse_version("14.160.6beta").unwrap(), [14, 160, 6]);
        assert_eq!(parse_version("14.160beta.6").unwrap(), [14, 160, 6]);
        // A field without digits raises invalid_argument.
        assert_eq!(
            parse_version("14.x.6"),
            Err(VersionParseError::InvalidArgument)
        );
        assert_eq!(
            parse_version("14.x9.6"),
            Err(VersionParseError::InvalidArgument)
        );
        // Signed 32-bit overflow raises out_of_range.
        assert_eq!(
            parse_version("9999999999.1.2"),
            Err(VersionParseError::OutOfRange)
        );
        assert_eq!(parse_version("2147483647.1.2").unwrap(), [2147483647, 1, 2]);
    }

    #[test]
    fn version_comparison_is_major_first() {
        let library = [14, 160, 6];
        // A higher major fails with −9992.
        assert_eq!(
            check_version([15, 0, 0], library),
            VersionCheck::MajorFailure
        );
        assert_eq!(HIGHER_MAJOR_CODE, -9992);
        // A lower major bypasses the newer-version check.
        assert_eq!(
            check_version([13, 999, 999], library),
            VersionCheck::Bypassed
        );
        // An equal major with a higher minor generates the warning (2).
        assert_eq!(
            check_version([14, 161, 0], library),
            VersionCheck::MinorWarning
        );
        assert_eq!(HIGHER_MINOR_WARNING, 2);
        // A higher patch alone does not issue that warning.
        assert_eq!(check_version([14, 160, 7], library), VersionCheck::Ok);
        assert_eq!(check_version([14, 160, 6], library), VersionCheck::Ok);
    }

    /// A fresh, empty scratch folder for one test.
    fn scratch(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "cw-simulation-scalaris-{}-{name}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// The project with the as-read relationship members dropped, for
    /// comparing a read project with a built one.
    fn without_sources(mut project: Project) -> Project {
        project.root.relationships_source = None;
        for object in &mut project.objects {
            object.relationships_source = None;
        }
        project
    }

    #[test]
    fn status_table_codes_and_names() {
        assert_eq!(ReaderKind::Ok.code(), 0);
        assert_eq!(ReaderKind::OperationSuccessful.code(), 1);
        assert_eq!(ReaderKind::HigherVersionWarning.code(), 2);
        assert_eq!(ReaderKind::HigherVersionWarning.name(), "HigherVersion");
        assert_eq!(ReaderKind::FutureObjectLoaded.code(), 3);
        assert_eq!(ReaderKind::ReadingFutureObject.code(), 1000);
        assert_eq!(ReaderKind::ScaTextFileNotSaved.code(), 1002);
        assert_eq!(ReaderKind::UnknownObject.code(), -10_000);
        assert_eq!(ReaderKind::ReadingJson.code(), -9996);
        assert_eq!(ReaderKind::JsonSyntax.code(), -9995);
        assert_eq!(ReaderKind::HigherVersion.code(), -9992);
        assert_eq!(ReaderKind::BadVersionFormat.code(), -9991);
        assert_eq!(ReaderKind::ReadingObject.code(), -9987);
        assert_eq!(ReaderKind::InvalidId.code(), -9978);
        assert_eq!(ReaderKind::InvalidType.code(), -9969);
        assert_eq!(ReaderKind::InconsistentId.code(), -9967);
        // Every code from −10000 to −9967 is in the table, once.
        for code in -10_000..=-9967 {
            let kind = ReaderKind::from_code(code).expect("in the table");
            assert_eq!(kind.code(), code);
        }
        assert_eq!(ReaderKind::from_code(-9966), None);
        assert_eq!(ReaderKind::from_code(4), None);
    }

    #[test]
    fn version_fields_convert_like_signed_base10() {
        assert_eq!(parse_version(" 14.\t160.\n6").unwrap(), [14, 160, 6]);
        assert_eq!(parse_version("1x.2y.3z").unwrap(), [1, 2, 3]);
        assert_eq!(
            parse_version("-2147483648.0.0").unwrap(),
            [-2_147_483_648, 0, 0]
        );
        assert_eq!(
            parse_version("2147483648.0.0"),
            Err(VersionParseError::OutOfRange)
        );
        assert_eq!(
            parse_version("1..3"),
            Err(VersionParseError::InvalidArgument)
        );
    }

    #[test]
    fn version_attribute_of_other_json_kinds() {
        let doc = |version: &str| {
            format!(
                r#"{{"data":{{"type":"Project","id":"p","attributes":{{"Version":{version}}}}}}}"#
            )
        };
        // A number converts to its literal: one field, so the format fails.
        let err = Project::from_single_document(&doc("14")).unwrap_err();
        assert_eq!((err.kind, err.code), (ReaderKind::BadVersionFormat, -9991));
        assert_eq!(err.message, BAD_VERSION_FORMAT_MESSAGE);
        // Null converts to the empty text: one field.
        let err = Project::from_single_document(&doc("null")).unwrap_err();
        assert_eq!(err.code, -9991);
        let err = Project::from_single_document(&doc("[1]")).unwrap_err();
        assert_eq!(err.code, -9991);
        // A higher minor is a warning with code 2 that names both versions.
        let outcome = Project::from_single_document(&doc("\"14.161.0\"")).unwrap();
        assert_eq!(outcome.diagnostics.len(), 1);
        let warning = &outcome.diagnostics[0];
        assert_eq!(
            (warning.kind, warning.code),
            (ReaderKind::HigherVersionWarning, 2)
        );
        assert!(warning.message.contains("14.161.0") && warning.message.contains(LIBRARY_VERSION));
        // A higher patch alone is silent.
        let outcome = Project::from_single_document(&doc("\"14.160.99\"")).unwrap();
        assert_eq!(outcome.diagnostics, []);
    }

    #[test]
    fn doubles_use_seventeen_significant_digits_in_real_form() {
        let text = |v: f64| json::to_text(&double_value(v));
        assert_eq!(text(1.0), "1.0");
        assert_eq!(text(-0.0), "-0.0");
        assert_eq!(text(0.1), "0.10000000000000001");
        assert_eq!(text(12.5), "12.5");
        assert_eq!(text(1e17), "1e+17");
        assert_eq!(text(1e16), "10000000000000000.0");
        assert_eq!(text(1.5e-5), "1.5e-05");
        assert_eq!(text(0.0001), "0.0001");
        assert_eq!(text(f64::NAN), "null");
        assert_eq!(text(f64::INFINITY), "1.7976931348623157e+308");
        assert_eq!(text(f64::NEG_INFINITY), "1.7976931348623157e+308");
        assert_eq!(text(1e300), "1.0000000000000001e+300");
    }

    #[test]
    fn floats_use_nine_significant_digits() {
        let text = |v: f32| json::to_text(&float_value(v));
        assert_eq!(text(1.0), "1.0");
        assert_eq!(text(0.1), "0.100000001");
        assert_eq!(text(f32::INFINITY), "1.79769313e+308");
        assert_eq!(text(f32::NAN), "null");
    }

    #[test]
    fn strings_escape_the_seven_characters_only() {
        let text = |s: &str| json::to_text(&string_value(s));
        assert_eq!(text("a\"b\\c"), r#""a\"b\\c""#);
        assert_eq!(text("\u{8}\t\n\u{c}\r"), r#""\b\t\n\f\r""#);
        // Other control characters and the solidus are written as is.
        assert_eq!(text("\u{1}/"), "\"\u{1}/\"");
        // The text ends at its first NUL.
        assert_eq!(text("ab\0cd"), r#""ab""#);
    }

    #[test]
    fn times_are_utc_iso_seconds() {
        assert_eq!(json::to_text(&time_value(0)), r#""1970-01-01T00:00:00Z""#);
        assert_eq!(
            json::to_text(&time_value(951_782_400 + 86_399)),
            r#""2000-02-29T23:59:59Z""#
        );
        assert_eq!(json::to_text(&time_value(-1)), r#""1969-12-31T23:59:59Z""#);
    }

    #[test]
    fn relationship_members_single_named_and_malformed() {
        let doc = |rel: &str| {
            format!(
                r#"{{"data":{{"type":"Project","id":"p","attributes":{{}},"relationships":{rel}}},
                   "included":[{{"type":"LoadCase","id":"lc","attributes":{{}}}},
                               {{"type":"Mesh","id":"m","attributes":{{}}}}]}}"#
            )
        };
        // Named relationships: one entry object and one array.
        let named = r#"{"loadcases":{"data":[{"id":"lc","type":"LoadCase"}]},
                        "mesh":{"data":{"id":"m","type":"Mesh"}}}"#;
        let outcome = Project::from_single_document(&doc(named)).unwrap();
        let ids: Vec<&str> = outcome
            .project
            .root
            .relationships
            .iter()
            .map(|e| e.id.as_str())
            .collect();
        assert_eq!(ids, ["lc", "m"]);
        // Written back unchanged while the entries are unchanged.
        let written = outcome.project.to_single_document();
        assert!(written.contains(r#""mesh":{"data":{"id":"m","type":"Mesh"}}"#));
        let mut edited = outcome.project.clone();
        edited.root.relationships.pop();
        assert!(!edited.to_single_document().contains(r#""mesh""#));
        for bad in [
            r#"{"mesh":{"id":"m"}}"#,
            r#"{"mesh":{"data":3}}"#,
            r#"{"mesh":{"data":{"id":"m"}}}"#,
            "7",
        ] {
            let err = Project::from_single_document(&doc(bad)).unwrap_err();
            assert_eq!(
                (err.kind, err.code),
                (ReaderKind::JsonSyntax, -9995),
                "{bad}"
            );
            assert!(err.message.contains('p'), "{bad}: {}", err.message);
        }
    }

    fn sample_project() -> Project {
        let mut project = Project::new("p");
        let mut load = ScalarisObject::new("0", "ForceLoad");
        load.set_attribute("Magnitude", Json::number(12.5));
        load.set_attribute("ActAlongNormal", Json::Bool(false));
        let mut geometry = ScalarisObject::new("1", "Geometry");
        geometry.set_attribute("extension", Json::string("smt"));
        geometry.data_file_attributes =
            Some(Json::Object(vec![("size".to_owned(), Json::integer(5))]));
        geometry.external = Some(ExternalFile {
            extension: Some("smt".to_owned()),
            bytes: b"solid".to_vec(),
        });
        let lc = ScalarisObject::new("lc", "LoadCase");
        project.root.relate("lc", "LoadCase");
        project.add(lc).unwrap();
        project.add(geometry).unwrap();
        project.add(load).unwrap();
        project.objects[2].relate("0", "ForceLoad");
        project.model_mapping = Some(json::parse(r#"{"body1":"1"}"#).unwrap());
        project
    }

    #[test]
    fn field_kinds_check_values() {
        assert_eq!(FieldKind::from_code(15), FieldKind::Double);
        assert_eq!(FieldKind::from_code(13), FieldKind::Other(13));
        assert!(FieldKind::Double.accepts(&Json::number(1.0)));
        assert!(!FieldKind::Double.accepts(&Json::string("1")));
        assert!(FieldKind::ObjectPointer.accepts(&Json::Null));
        assert!(FieldKind::Other(13).accepts(&Json::string("x")));
        assert!(!FieldKind::Boolean.accepts(&Json::integer(1)));
    }

    #[test]
    fn known_types_and_base_types() {
        assert!(is_known_type("ForceLoad"));
        assert!(is_known_type("Body"));
        assert!(!is_known_type("ThermalShockLoad"));
        assert_eq!(base_type_for("ThermalShockLoad"), Some("LoadBase"));
        // The longest family stem wins.
        assert_eq!(base_type_for("FancySolverStudy"), Some("SolverStudyBase"));
        assert_eq!(base_type_for("Gizmo"), None);
        assert_eq!(
            future_object_outcome("ThermalShockLoad"),
            FutureObjectOutcome::CarriedForward
        );
        assert_eq!(
            future_object_outcome("Gizmo"),
            FutureObjectOutcome::SkippedWithWarning
        );
        assert_eq!(
            future_object_outcome("Body"),
            FutureObjectOutcome::KnownType
        );
    }

    #[test]
    fn folder_round_trip() {
        let dir = scratch("round-trip");
        let project = sample_project();
        write_project(&project, &dir).unwrap();
        for name in [
            "project.json",
            "project.relationships.json",
            "0.json",
            "1.json",
            "1.file.smt",
            "lc.json",
            "lc.relationships.json",
            "modelMapping.json",
        ] {
            assert!(dir.join(name).is_file(), "{name}");
        }
        assert_eq!(
            fs::read_to_string(dir.join("0.json")).unwrap(),
            r#"{"data":{"type":"ForceLoad","id":"0","attributes":{"Magnitude":12.5,"ActAlongNormal":false}}}"#
        );
        assert_eq!(
            fs::read_to_string(dir.join("lc.relationships.json")).unwrap(),
            r#"{"relationships":{"data":[{"id":"0","type":"ForceLoad"}]}}"#
        );
        let outcome = read_project(&dir).unwrap();
        assert_eq!(outcome.diagnostics, []);
        assert_eq!(without_sources(outcome.project.clone()), project);
        // Numeric ids come first, by value.
        let ids: Vec<&str> = outcome
            .project
            .objects
            .iter()
            .map(|o| o.id.as_str())
            .collect();
        assert_eq!(ids, ["0", "1", "lc"]);
    }

    #[test]
    fn single_document_round_trip() {
        let mut project = sample_project();
        let text = project.to_single_document();
        assert!(text.starts_with(r#"{"data":{"type":"Project","id":"p","attributes":{"Version":"14.160.6"},"relationships":"#));
        let outcome = Project::from_single_document(&text).unwrap();
        // External files are not part of the single-file form.
        project.objects[1].external = None;
        assert_eq!(without_sources(outcome.project), project);
    }

    #[test]
    fn folder_rejections() {
        let dir = scratch("rejections");
        let err = read_project(&dir.join("absent")).unwrap_err();
        assert_eq!(err.kind, ReaderKind::PathNotDirectory);
        let err = read_project(&dir).unwrap_err();
        assert_eq!(err.kind, ReaderKind::ReadingFile);
        assert_eq!(err.message, MISSING_PROJECT_MESSAGE);
        fs::write(dir.join("project.json"), "{\"data\":").unwrap();
        assert_eq!(read_project(&dir).unwrap_err().kind, ReaderKind::JsonSyntax);
        fs::write(
            dir.join("project.json"),
            r#"{"data":{"type":"Project","id":"p","attributes":{}}}"#,
        )
        .unwrap();
        fs::write(dir.join("project.relationships.json"), r#"{"other":1}"#).unwrap();
        assert_eq!(read_project(&dir).unwrap_err().kind, ReaderKind::JsonSyntax);
        fs::write(
            dir.join("project.relationships.json"),
            r#"{"relationships":{"data":{"id":"0"}}}"#,
        )
        .unwrap();
        assert_eq!(read_project(&dir).unwrap_err().kind, ReaderKind::JsonSyntax);
    }

    #[test]
    fn version_rules_on_read() {
        let doc = |version: &str| {
            format!(
                r#"{{"data":{{"type":"Project","id":"p","attributes":{{"Version":"{version}"}}}}}}"#
            )
        };
        let err = Project::from_single_document(&doc("15.0.0")).unwrap_err();
        assert_eq!((err.kind, err.code), (ReaderKind::HigherVersion, -9992));
        let err = Project::from_single_document(&doc("14.1")).unwrap_err();
        assert_eq!((err.kind, err.code), (ReaderKind::BadVersionFormat, -9991));
        let err = Project::from_single_document(&doc("14.x.0")).unwrap_err();
        assert_eq!(err.kind, ReaderKind::BadVersionFormat);
        let warn = Project::from_single_document(&doc("14.161.0")).unwrap();
        assert_eq!(warn.diagnostics.len(), 1);
        assert_eq!(warn.diagnostics[0].code, 2);
        assert_eq!(warn.diagnostics[0].severity, Severity::Warning);
        for fine in ["14.160.9", "13.999.0", "14.0.0"] {
            assert_eq!(
                Project::from_single_document(&doc(fine))
                    .unwrap()
                    .diagnostics,
                []
            );
        }
    }

    #[test]
    fn future_objects_and_type_mismatches() {
        let text = r#"{"data":{"type":"Project","id":"p","attributes":{},
            "relationships":{"data":[{"id":"0","type":"PressureLoad"},{"id":"2","type":"ThermalShockLoad"}]}},
          "included":[
            {"type":"ForceLoad","id":"0","attributes":{"Magnitude":"heavy","ActAlongNormal":1}},
            {"type":"Gizmo","id":"1","attributes":{}},
            {"type":"ThermalShockLoad","id":"2","attributes":{"Peak":3},"extraMember":[1]}
          ]}"#;
        let outcome = Project::from_single_document(text).unwrap();
        let kinds: Vec<ReaderKind> = outcome.diagnostics.iter().map(|d| d.kind).collect();
        assert_eq!(
            kinds,
            [
                ReaderKind::JsonValueNotConvertibleToReal,
                ReaderKind::ReadingObject,
                ReaderKind::ReadingFutureObject,
                ReaderKind::FutureObjectLoaded,
                ReaderKind::ReadingObject,
            ]
        );
        let p = &outcome.project;
        // The unknown type without a base is skipped.
        assert!(p.object("1").is_none());
        // The future object is carried forward unchanged.
        let future = p.object("2").unwrap();
        assert!(future.future);
        assert_eq!(
            future.extra,
            [("extraMember".to_owned(), json::parse("[1]").unwrap())]
        );
        // The mismatched relationship entry is dropped, the other kept.
        assert_eq!(
            p.root.relationships,
            [RelationshipEntry {
                id: "2".to_owned(),
                type_name: "ThermalShockLoad".to_owned()
            }]
        );
        // A mismatched value is kept as read.
        assert_eq!(
            p.object("0").unwrap().attribute("Magnitude"),
            Some(&Json::string("heavy"))
        );
    }

    #[test]
    fn external_file_suffix_rules() {
        let dir = scratch("external");
        fs::write(
            dir.join("7.json"),
            r#"{"data":{"type":"BinarySerializer","attributes":{}}}"#,
        )
        .unwrap();
        fs::write(dir.join("7.file"), b"raw").unwrap();
        let object = read_object_document(&dir.join("7.json")).unwrap();
        // The id defaults to the numeric stem, as a string.
        assert_eq!(object.id, "7");
        assert_eq!(
            object.external,
            Some(ExternalFile {
                extension: None,
                bytes: b"raw".to_vec()
            })
        );
        let out = scratch("external-out");
        write_object_document(&out, &object).unwrap();
        assert_eq!(fs::read(out.join("7.file")).unwrap(), b"raw");
        let again = read_object_document(&out.join("7.json")).unwrap();
        assert_eq!(again, object);
        // attributes.extension picks the .file.<extension> suffix.
        fs::write(
            dir.join("8.json"),
            r#"{"data":{"type":"Geometry","id":"8","attributes":{"extension":"smt"}}}"#,
        )
        .unwrap();
        fs::write(dir.join("8.file.smt"), b"smt").unwrap();
        fs::write(dir.join("8.file"), b"bare").unwrap();
        let geometry = read_object_document(&dir.join("8.json")).unwrap();
        assert_eq!(geometry.external.unwrap().bytes, b"smt");
    }

    #[test]
    fn unusable_ids_are_refused() {
        let mut project = Project::new("p");
        for id in ["", "a/b", "..", "project", "x.relationships", "y.file"] {
            assert!(
                project.add(ScalarisObject::new(id, "Body")).is_err(),
                "{id:?}"
            );
        }
        project.add(ScalarisObject::new("a", "Body")).unwrap();
        assert!(project.add(ScalarisObject::new("a", "Body")).is_err());
    }
}
