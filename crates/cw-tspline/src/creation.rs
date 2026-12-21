//! The creation layer (§5): the six shape inputs, the primitive cage
//! builders behind `addByShapeInput`, and the `TSplineBodies` collection.
//!
//! Every shape input is a plain record of the settled properties (§5.1
//! `create*Input`): the origin and the two direction vectors plus the shape's
//! own sizes. The direction vectors are **not** validated here — the
//! perpendicularity and length checks run when the body is built
//! (`addByShapeInput`, §5.1), never in the input constructors or the property
//! setters. Sizes are validated at set time (§5.3): every size/radius setter
//! refuses non-positive values (code 3) and every face-count setter refuses
//! values below its minimum; the kernel's own limits (radius ≤ 1e8 cm and
//! friends) are applied at build time.
//!
//! A shape input stores the caller's vectors **by reference** (§5.2): the
//! input keeps the objects the caller passed, so mutating a direction after
//! assigning it changes what the input carries. This crate's model keeps the
//! values; the by-reference aliasing behaviour is an implementation-layer
//! detail confirmed under Wine (UNCERTAIN pin).

use crate::cage::{CageGripId, CageVertexId};
use cw_math::Point3;

/// A corner of an `addFace` input (§6.7): a cage vertex, a cage grip, or a
/// point in the body's space. An input carries at least three corners (the
/// factory refuses fewer, code 3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FaceCorner {
    /// An existing cage vertex (§4.4).
    Vertex(CageVertexId),
    /// An existing cage grip (§4.5).
    Grip(CageGripId),
    /// A point in the body's space — not an existing entity; the kernel
    /// creates the corner it needs.
    Point(Point3),
}
