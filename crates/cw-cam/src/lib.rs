//! `cw-cam`: the Manufacture (CAM) core of caddywompus.
//!
//! Everything here runs locally and works on files the user owns:
//!
//! - [`error`]: the failure model of the CAM API layer (every argument or state failure is
//!   code 3, broken internal invariants are code 2, declared-but-unimplemented members are
//!   code 5).
//!
//! - [`expr`]: the CAM expression language (grammar, units, functions, tables).
//! - [`model`]: the design geometry CAM references (the seam with the design layer).
//! - [`nesting`]: sheet nesting studies, results and their DXF export.
//! - [`holes`]: hole recognition, the Hole Manager, hole machining and hole filters.
//! - [`library`]: the CAM manager, library manager and the local asset libraries.
//! - [`machining_plan`]: Automated CAM machining plans.
//! - [`inspection`]: inspection and PMI schema validation, metrology fitting, probing results.
//! - [`selection`]: curve selections, machine/avoid groups, arrange and scratch selections.
//! - [`params`]: CAM parameters and their typed values in internal units.
//! - [`strategy`]: the strategy catalogue and its classification.
//! - [`metaparams`]: custom-strategy metaparameter files (reusable parameter groups).
//! - [`tool`]: tools, presets and JSON tool libraries.
//! - [`tool_xml`]: the tool XML of templates and XML tool libraries.
//! - [`sim`]: the machine-simulation stream format, reader and writer.
//! - [`sim_model`]: the hidden simulation-model asset of a CAM document ("CAM Component").
//! - [`machine`]: post kinematics, machine definition files, overtravel and the solver.
//! - [`xml`]: the XML element tree shared by machine files, templates and documents.
//! - [`toolpath`]: toolpath data, simplified generators and machining time.
//! - [`nci`]: the Compact NCI intermediate stream writer and reader.
//! - [`pockets`]: pocket recognition.
//! - [`post`]: post engine command line, option parser, exit codes and properties.
//! - [`sandvik`]: the Sandvik Coromant integration hooks (settings, stock material, events).
//! - [`additive`]: build platform, arranging, and support generation.
//! - [`adflow`]: the ADFlow plug-in contract (plug-in identification, node parameter schemas).
//! - [`document`]: the CAM product tree, generation, validity and machining time.
//! - [`template`]: CAM templates and their XML.
//! - [`enums`]: the public CAM enumerations with their integer values.
//! - [`extended_enums`]: the enumerations of the extended areas (Additive FEA, Automated CAM,
//!   holes, pockets, nesting, nest DXF export, print settings).
//!
//! Units follow the CAM conventions: lengths in centimetres, angles in radians, except where a
//! value type says otherwise (feed rates are mm/min, spindle speeds rpm; see
//! [`params::FloatValueType`]).

pub mod additive;
pub mod adflow;
pub mod adflow_toolpath;
pub mod cld;
pub mod document;
pub mod enums;
pub mod fabrication;
pub mod error;
pub mod expr;
pub mod extended_enums;
pub mod holes;
pub mod inspection;
pub mod library;
pub mod machine;
pub mod machining_plan;
pub mod metaparams;
pub mod model;
pub mod nci;
pub mod nesting;
pub mod params;
pub mod pockets;
pub mod post;
pub mod sandvik;
pub mod selection;
pub mod setup_sheet;
pub mod sim;
pub mod sim_model;
pub mod spun_profile;
pub mod stock;
pub mod strategy;
pub mod template;
pub mod tool;
pub mod tool_xml;
pub mod toolpath;
pub mod xml;

pub use error::{CamError, CamResult, ErrorCode};
