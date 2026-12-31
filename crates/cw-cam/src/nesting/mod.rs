//! Sheet nesting (`CAM.nestingManager`): nest studies, their components, job quantities and
//! packagings, generation, results (nests, sheets, placed items, statistics) and the DXF
//! export of a result.

pub mod authoring;
pub mod design_source;
pub mod dxf;
mod export;
pub mod generate;
pub mod library;
pub mod model;
pub mod nest_shape;
pub mod nesting_face;
pub mod post;
pub mod settings;
mod shape;
pub mod sheet_model;
pub mod sketch_shape;
