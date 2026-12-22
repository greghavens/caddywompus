//! Object identity (§2.7).
//!
//! `EcadObject.id` is a run-time sequence number: one counter shared by every open
//! board, schematic and library of the process, incremented before use, never reset
//! and never reused, so the first id handed out is 1 and ids are unique across all
//! documents. Ids are not persistent: a reloaded document draws new numbers.
//!
//! Every object of the electronics model carries its id, and every reference between
//! objects is held by id, never by table position. Deleting an object therefore never
//! invalidates a reference to any other object, and undoing a delete (restoring a
//! snapshot) brings the object back with the same id.

use std::sync::atomic::{AtomicU64, Ordering};

static NEXT_OBJECT_ID: AtomicU64 = AtomicU64::new(0);

/// Draws the next run-time sequence number (1, 2, 3, … for the whole process).
#[must_use]
pub fn next_object_id() -> u64 {
    NEXT_OBJECT_ID.fetch_add(1, Ordering::Relaxed) + 1
}

macro_rules! object_id {
    ($(#[$doc:meta] $name:ident),* $(,)?) => {$(
        #[$doc]
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name(pub(crate) u64);

        impl $name {
            /// Draws a fresh id from the process-wide counter.
            #[must_use]
            pub(crate) fn fresh() -> Self {
                Self(next_object_id())
            }

            /// The numeric `EcadObject.id`.
            #[must_use]
            pub fn value(self) -> u64 {
                self.0
            }
        }
    )*};
}

object_id! {
    /// Id of a sheet (schematic or module sheet).
    SheetId,
    /// Id of a part.
    PartId,
    /// Id of a placed gate instance.
    InstanceId,
    /// Id of an instance pin.
    PinId,
    /// Id of a net.
    NetId,
    /// Id of a bus.
    BusId,
    /// Id of a bus definition.
    BusDefinitionId,
    /// Id of a segment (the per-sheet connected piece of a net or bus).
    SegmentId,
    /// Id of a schematic wire.
    WireId,
    /// Id of a junction dot.
    JunctionId,
    /// Id of a label.
    LabelId,
    /// Id of a no-connect mark.
    UnconnectMarkId,
    /// Id of a module.
    ModuleId,
    /// Id of a placed module instance.
    ModuleInstanceId,
    /// Id of a module port.
    PortId,
    /// Id of a port instance (one per port per module instance).
    PortInstanceId,
    /// Id of an assembly variant definition.
    VariantDefId,
    /// Id of one part's settings for one variant.
    VariantId,
    /// Id of a board element.
    ElementId,
    /// Id of a drawing frame.
    FrameId,
    /// Id of a circle.
    CircleId,
    /// Id of a rectangle.
    RectangleId,
    /// Id of a non-plated hole.
    HoleId,
    /// Id of a text.
    TextId,
    /// Id of a filled polygon shape.
    PolyShapeId,
    /// Id of a polygon cutout.
    PolyCutoutId,
    /// Id of a spline.
    SplineId,
    /// Id of a dimension.
    DimensionId,
    /// Id of a library.
    LibraryId,
    /// Id of a library symbol.
    SymbolId,
    /// Id of a library package.
    PackageId,
    /// Id of a pad (through-hole contact).
    PadId,
    /// Id of an SMD contact.
    SmdId,
    /// Id of a device set.
    DeviceSetId,
    /// Id of a device.
    DeviceId,
    /// Id of a gate.
    GateId,
    /// Id of a 3D package.
    Package3dId,
    /// Id of a board signal.
    SignalId,
    /// Id of a via.
    ViaId,
    /// Id of a copper pour.
    PolyPourId,
    /// Id of an attribute.
    AttributeId,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_are_increasing_and_never_reused() {
        let a = SheetId::fresh();
        let b = NetId::fresh();
        let c = SheetId::fresh();
        // One counter for every kind: each draw is strictly larger than the last.
        assert!(b.value() > a.value());
        assert!(c.value() > b.value());
        assert!(a.value() >= 1);
    }
}
