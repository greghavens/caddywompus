//! `cw-simulation`: the local Linux simulation kernel.
//!
//! This crate reconstructs the simulation API surface and the local solve pipeline as
//! settled by the reference specification: the study model (studies, load cases, futures,
//! pre-check, solve details, safety-factor thresholds), the full settled setup objects
//! (settings, constraints, loads, contacts, connectors, point masses, local mesh controls,
//! material assignments, units), the enumerations, the local solve pipeline
//! (command line, solve folder, error file, progress pipe, job XML), result
//! post-processing, the mouldability engine, the Scalaris data model,
//! Design Variations and the persistence contract of the Simulations
//! product.
//!
//! Cloud behaviour (solve target 3, credits, job organizer, result download, generative
//! design) is out of scope and not implemented; open spec questions are reported with the
//! build rather than kept in the crate.
//!
//! # Conventions
//!
//! Internal units are centimetre-kilogram-second-radian-kelvin: length cm, mass kg, time s,
//! angle rad, temperature K, force kg*cm/s^2 (1.0 = 0.01 N). API setters and getters never
//! convert to display units; [`units::SimUnitsManager`] is the only conversion facility.
//!
//! Every failed API member returns its zero value and records a [`error::SimError`] as the
//! thread's last error, following the precedence rules of [`error::LastError`].

mod cadmesh;
pub mod cmdline;
pub mod config;
pub mod connectors;
pub mod constraints;
pub mod contacts;
pub mod design;
pub mod document;
pub mod edgemesh;
pub mod eigen;
pub mod enums;
pub mod errfile;
pub mod error;
pub mod fem;
pub mod heat;
pub mod insolve;
pub mod jobxml;
pub mod json;
pub mod lightmesh;
pub mod loadcase;
pub mod loads;
pub mod localsolve;
pub mod materials;
pub mod meshcontrols;
pub mod meshsize;
pub mod mouldcheck;
pub mod persist;
pub mod pointmass;
pub mod precheck;
pub mod progress;
pub mod ranges;
pub mod reference;
pub mod report;
pub mod results;
pub mod scalaris;
pub mod settings;
pub mod simpkg;
pub mod solve;
pub mod solvefolder;
pub mod study;
#[cfg(test)]
mod testdir;
pub mod tet10;
pub mod tetmesh;
pub mod transient;
pub mod units;
pub mod values;
pub mod variations;
pub mod voxeliser;
pub mod vtkio;

pub use connectors::{
    BoltConnectorDefinition, Connector, ConnectorInput, Connectors, PreloadDefinition,
};
pub use constraints::{Constraint, ConstraintInput, Constraints, OwnerId};
pub use contacts::{AutoContactPair, Contact, ContactInput, Contacts, IsolationState};
pub use document::{Document, SimulationModel, SimulationModels, Simulations, Studies};
pub use enums::*;
pub use error::{
    BAD_API_CALL_ERROR_CODE, EXPRESSION_ERROR_CODE, ErrorCode, INTERNAL_VALIDATION_ERROR_CODE,
    INTERNAL_VALIDATION_TAG, LastError, NOT_IMPLEMENTED_MESSAGE, OPERATION_FAILED_ERROR_CODE,
    SimError, UNDERLYING_OBJECT_DELETED_ERROR_CODE, UNEXPECTED_ERROR_CODE,
};
pub use jobxml::{
    CLIENT_NAME, CONTACTS_OUTPUT_FILE, CONTACTS_SETTINGS_FILE, MESH_SETTINGS_FILE,
    MODEL_ATTRIBS_FILE, RESULTS_ATTRIBS_FILE, SOLVER_CONTACTS_FILE, write_analysis_setup,
    write_auto_contacts, write_contact_settings, write_mesh_settings, write_model_attributes,
    write_solver_contacts,
};
pub use loadcase::{ActiveLoadCase, LoadCase, LoadCases};
pub use localsolve::{ERROR_FILE, LocalSolver};
pub use materials::{Material, MaterialAssignment, MaterialAssignments};
pub use meshcontrols::{
    LocalMeshControl, LocalMeshControlInput, LocalMeshControls, size_type_from_raw,
};
pub use mouldcheck::{
    DesignAdvice, Engine, EngineResults, EntityGroup, InspectorConfig, MouldInput, MouldResultsExt,
    RuleBase, RuleCollection, RuleInput, RulesManager, RunResult, ThicknessSampleGroup,
    UndercutScan, VoxelGrid, execute_rules, mould_rules,
};
pub use pointmass::{PointMass, PointMassInput, PointMasses};
pub use ranges::{BoundKind, DblRange, IntRange};
pub use reference::{
    EntityKind, EntityRef, EntityRegistry, FaceSurface, object_health, resolve_health,
};
pub use results::{
    BinaryFile, BlobsZip, Domain, DomainPoint, Field, FieldKind, FieldValues,
    MESH_FRAGMENT_BLOB_EXTENSION, MESH_PREVIEW_MANIFEST_FILE, Mesh, MeshDb, MeshFragment,
    PostProcessingSettings, SamplePoint, VALUES_FRAGMENT_BLOB_EXTENSION, ValuesFragment,
    blobs_zip_name, check_mesh_preview_manifest,
};
pub use settings::{
    ADAPTIVE_PRESETS, AdaptiveMeshRefinementSettings, GeneralSettings, MAX_TURN_ANGLE_DEFAULT,
    MeshSettings, Settings, SolveSettings,
};
pub use solve::{CostFuture, MeshFuture, SolveFuture};
pub use study::{
    PrecheckMessage, SafetyFactorThresholds, SolveDetails, SolveDetailsMessage, Study, StudyFuture,
};
pub use units::{
    INTERNAL_FORCE_TO_NEWTON, INTERNAL_MOMENT_TO_NM, INTERNAL_PRESSURE_TO_PA, SimDefaultUnits,
    SimUnitsManager, SimUnitsState, UnitQuantity,
};
pub use values::{AxisMaskDefinition, AxisSelectionDefinition, OptionalDouble};
pub use vtkio::{
    PolyData, UnstructuredGrid, read_pd, read_pd_from_file, read_ug, read_ug_from_file,
    save_mesh_vtu, save_results_vtu, vtu_path_for, write_pd, write_pd_to_file, write_ug,
    write_ug_to_file, write_vtu,
};
