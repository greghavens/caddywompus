//! Law expressions: functions written as text (`SIN(X)*2`, `CUR(EDGE1)`) over data items, used
//! by sweeps, variable fillets, offsets and the binary body format.
//!
//! * [`str_to_law`] reads expression text with its data items into a [`Law`], as the kernel's
//!   parser does, reporting problems to a [`Problems`].
//! * [`Law`] gives a law's input and output sizes.

#[allow(dead_code)] // the spline build and hull test that use it are ported next
mod approx;
mod base;
mod build;
mod copy;
mod cyclide;
pub mod data;
mod deriv;
mod domain;
mod draft;
mod eval;
pub mod fit;
#[allow(dead_code)] // used by the curve approximator, ported next
mod fmax;
mod frame;
mod geometry;
mod hull;
pub mod interval;
mod inverse;
pub mod law;
pub mod lawcur;
pub mod lawfit;
mod make;
mod minrot;
mod multicur;
mod ndiff;
mod nmin;
mod nroot;
pub mod parcur;
pub mod parse;
mod poly;
pub mod problem;
mod props;
mod qsort;
pub mod registry;
mod roots;
mod same;
mod simplify;
pub mod singular;
pub mod transf;

pub use data::{DataKind, LawData};
pub use eval::{evaluate, evaluate_with};
pub use law::Law;
pub use parse::str_to_law;
pub use problem::{LATEST_VERSION, LawError, PROBLEM_CODE, Problems, Result, Session};
pub use registry::{CLASSES, Category, Class, ClassInfo};
