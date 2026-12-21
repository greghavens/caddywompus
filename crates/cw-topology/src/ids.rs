//! Typed entity identifiers.
//!
//! Every entity collection of a [`Topology`](crate::Topology) is addressed by
//! one of these newtypes over a raw `u32` index. They carry no validity: an id
//! may dangle (the entity was never added or the topology was rebuilt from
//! stored parts), which [`validity::check`](crate::validity::check) reports.

macro_rules! entity_id {
    ($(#[$meta:meta])* $name:ident) => {
        $(#[$meta])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name(u32);

        impl $name {
            /// Wraps a raw collection index.
            #[inline]
            #[must_use]
            pub const fn new(index: u32) -> Self {
                Self(index)
            }

            /// The raw collection index.
            #[inline]
            #[must_use]
            pub const fn index(self) -> u32 {
                self.0
            }
        }

        impl From<usize> for $name {
            #[inline]
            fn from(value: usize) -> Self {
                Self(value as u32)
            }
        }
    };
}

entity_id!(
    /// A body id.
    BodyId
);
entity_id!(
    /// A lump id.
    LumpId
);
entity_id!(
    /// A shell id.
    ShellId
);
entity_id!(
    /// A face id.
    FaceId
);
entity_id!(
    /// A loop id.
    LoopId
);
entity_id!(
    /// A co-edge id.
    CoEdgeId
);
entity_id!(
    /// An edge id.
    EdgeId
);
entity_id!(
    /// A vertex id.
    VertexId
);
