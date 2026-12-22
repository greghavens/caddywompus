//! User coordinate systems: a placement in a component that owns an origin point, three
//! axes and three planes.

use std::collections::BTreeMap;

use crate::state::State;

/// One user coordinate system.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct UcsRecord {
    /// The owning component.
    pub component: u64,
    /// The name.
    pub name: String,
    /// Whether it is a timeline feature.
    pub parametric: bool,
    /// The light bulb.
    pub light_bulb: bool,
}

/// The user coordinate systems of a design by index.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct UcsStore {
    /// The records by index.
    pub records: BTreeMap<u64, UcsRecord>,
}

impl State {
    /// Whether user coordinate system `index` exists at the marker.
    pub(crate) fn ucs_live(&self, index: u64) -> bool {
        let Some(r) = self.construction.ucs.records.get(&index) else {
            return false;
        };
        if !self.component_live(r.component) {
            return false;
        }
        !(r.parametric && (self.entry(index).is_none() || self.is_rolled_back(index)))
    }

    /// The light bulb of a user coordinate system (off when it is gone).
    pub(crate) fn ucs_bulb(&self, index: u64) -> bool {
        self.construction
            .ucs
            .records
            .get(&index)
            .is_some_and(|r| r.light_bulb)
    }
}
