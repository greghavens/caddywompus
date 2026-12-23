//! Faceting: turning a body's faces into triangles the way the kernel's faceter does.

pub mod calculator;
pub mod discontinuity;
pub mod edge;
pub mod grid;
pub mod mesh;
pub mod refinement;
pub mod spline_grid;
pub mod stdsort;
pub mod subdivide;

pub use calculator::{FaceterSettings, TriangleMeshCalculator};
pub use refinement::Refinement;
