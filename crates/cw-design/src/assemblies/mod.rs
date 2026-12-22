//! Assemblies (design-structure.md §10–§13): joint geometry and joint origins, joints
//! with their motions and limits, as-built joints, rigid groups, motion links, tangent
//! relationships, contact sets and assembly constraints.

pub mod align;
pub mod api;
pub mod constraint;
pub mod constraint_api;
pub mod constraint_record;
pub mod constraint_solve;
pub mod contact;
pub mod frame;
pub mod geometry;
pub mod input;
pub mod motion;
pub mod record;
pub mod solve;
pub mod store;
