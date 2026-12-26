//! Physical properties, area properties and interference (design-structure.md §14).
//!
//! The modelling layer reports each body's solid ([`solid::BodySolid`]); this module
//! accumulates mass properties over components, occurrences and bodies the way the
//! reference does, computes the area properties of planar regions, and finds the
//! interference between bodies.

pub mod area;
pub mod brep;
pub mod inertia;
pub mod interference;
pub mod physical;
pub mod region;
pub mod solid;
