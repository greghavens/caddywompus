//! The local ray tracer: a physically based path tracer that renders a scene of triangle
//! meshes with the appearance shaders, image-based lighting, a ground and scene lights, and
//! tone maps the result for the image writers.

pub mod bsdf;
pub mod bvh;
pub mod denoise;
pub mod emitter;
pub mod env;
pub(crate) mod ies;
pub mod integrator;
pub mod material;
pub mod prism;
pub mod render;
pub mod rng;
pub mod scene;
pub mod subsurface;
pub mod tonemap;
pub mod vec;
pub mod wood;
