//! The CAM expression language.
//!
//! CAM parameter expressions (`CAMParameter.expression`, template and preset expressions, the
//! `tool_*` / `stock*` references inside operation parameters) use their own language, which
//! shares nothing with the design-parameter expressions: its own grammar and operator
//! precedence, its own unit table with a fixed base unit per quantity, its own function library
//! (`Math.*`, `Util.*`) and its own error codes.

pub mod eval;
pub mod parse;
pub mod table;
pub mod units;
pub mod value;

pub use table::Table;
pub use units::{Quantity, Unit};
pub use value::{ExprCode, Value};
