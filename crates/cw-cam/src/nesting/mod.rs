//! Sheet nesting (`CAM.nestingManager`): nest studies, their components, job quantities and
//! packagings, generation, results (nests, sheets, placed items, statistics) and the DXF
//! export of a result.

pub mod dxf;
mod export;
pub mod generate;
pub mod model;
mod shape;
pub mod post;
