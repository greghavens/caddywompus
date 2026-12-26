//! ODB++ output of a board: the product model directory (or archive) with the
//! layer matrix, the `pcb` step, its layers' features, the component layers,
//! the EDA data and the CAD netlist.
//!
//! - [`job`]: the ODB++ section of a CAM job;
//! - [`names`]: entity and object name rules.

pub mod job;
pub mod names;
