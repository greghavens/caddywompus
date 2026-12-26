//! ODB++ output of a board: the product model directory (or archive) with the
//! layer matrix, the `pcb` step, its layers' features, the component layers,
//! the EDA data and the CAD netlist.
//!
//! - [`job`]: the ODB++ section of a CAM job;
//! - [`names`]: entity and object name rules.

pub mod job;
pub mod names;

mod features;

use super::{E, Point, Result, drill, err, gerber};
use crate::eagle::plot::{Plot, Shape, n};
use job::{OdbHeader, OdbLayerConfig, OdbLayerType as Kind, OdbUnits};
use std::fmt::Write as _;

impl OdbHeader {
    fn measure(&self, x: f64) -> f64 {
        if self.units == OdbUnits::Metric {
            x
        } else {
            x / 25.4
        }
    }
    fn point(&self, p: Point) -> String {
        format!("{:.7} {:.7}", self.measure(p.0), self.measure(p.1))
    }
    fn units_line(&self) -> String {
        if !self.export_unit {
            String::new()
        } else if self.units == OdbUnits::Metric {
            "UNITS=MM\n".into()
        } else {
            "UNITS=INCH\n".into()
        }
    }
}
