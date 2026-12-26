//! Faceting: turning a body's faces into triangles the way the kernel's faceter does.

pub mod boundary;
pub mod calculator;
pub mod cell_grid;
pub mod closure;
pub mod degenerate;
pub mod discontinuity;
pub mod edge;
pub mod face;
pub mod flip;
pub mod grid;
pub mod grid_lines;
pub mod grid_split;
pub mod mesh;
pub mod refinement;
pub mod seam;
pub mod smooth;
pub mod spline_grid;
pub mod split;
pub use cw_geom::stdsort;
pub mod subdivide;
pub mod triangulate;
pub mod unsplit;

pub use calculator::{FaceterSettings, TriangleMeshCalculator};
pub use refinement::Refinement;
