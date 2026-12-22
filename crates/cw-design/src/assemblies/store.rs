//! The design-side store of the assembly objects that are timeline entries: joint
//! origins, joints, as-built joints, rigid groups, motion links, tangent relationships and
//! assembly constraint sets.
//!
//! Every object has a design-local index from the design's one index counter; in a
//! parametric design the index is also its timeline entry.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use super::geometry::GeometrySpec;
use super::motion::{JointMotionType, Limits, MotionSpec};
use crate::construction::definition::RefSpec;
use crate::types::Transform;

/// What an assembly timeline entry is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum AssemblyKind {
    /// A joint origin.
    JointOrigin,
    /// A joint.
    Joint,
    /// An as-built joint.
    AsBuiltJoint,
    /// A rigid group.
    RigidGroup,
    /// A motion link.
    MotionLink,
    /// A tangent relationship.
    TangentRelationship,
    /// An assembly constraint set.
    ConstraintSet,
}

/// One side of a stored joint.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum SideSpec {
    /// A joint geometry.
    Geometry(GeometrySpec),
    /// A joint origin, seen through an occurrence path.
    Origin {
        /// The joint origin's index.
        index: u64,
        /// The occurrence path (empty for a native origin).
        context: Vec<u64>,
    },
}

/// One degree of freedom of a joint: its limits, its current (driven) value and its home.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DofState {
    /// The limits.
    pub limits: Limits,
    /// The current value (rad or cm).
    pub value: f64,
}

/// A joint origin.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct JointOriginRecord {
    pub component: u64,
    pub name: String,
    pub geometry: GeometrySpec,
    /// The `OffsetX`, `OffsetY`, `OffsetZ` and `AngleZ` parameters.
    pub params: [u64; 4],
    /// The two reorientation values of a non-planar geometry.
    pub orient: [f64; 2],
    pub is_flipped: bool,
    pub x_axis: Option<RefSpec>,
    pub z_axis: Option<RefSpec>,
    pub light_bulb: bool,
    /// The last good placement in the owning component's space.
    pub placement: Option<Transform>,
}

/// A joint or an as-built joint.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct JointRecord {
    pub component: u64,
    pub name: String,
    pub as_built: bool,
    /// The sides (an as-built joint has at most a geometry on side one).
    pub one: Option<SideSpec>,
    pub two: Option<SideSpec>,
    /// The occurrence paths of the two sides (relative to the owning component).
    pub occurrence_one: Vec<u64>,
    pub occurrence_two: Vec<u64>,
    pub motion: MotionSpec,
    /// The alignment parameters (`alignAngleX`, `alignAngleY`, `alignAngle`,
    /// `alignOffsetX`, `alignOffsetY`, `alignOffsetZ`); empty for an as-built joint.
    pub params: Vec<u64>,
    pub is_flipped: bool,
    pub x_flipped: bool,
    pub locked: bool,
    pub light_bulb: bool,
    pub dofs: Vec<DofState>,
    /// The last good joint frames of the two sides in the owning component's space.
    pub frames: Option<(Transform, Transform)>,
}

/// A rigid group.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RigidGroupRecord {
    pub component: u64,
    pub name: String,
    pub occurrences: Vec<Vec<u64>>,
    pub include_children: bool,
}

/// A motion link.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct MotionLinkRecord {
    pub component: u64,
    pub name: String,
    pub joint_one: u64,
    pub joint_two: Option<u64>,
    pub motion_one: JointMotionType,
    pub motion_two: JointMotionType,
    /// The `valueOne` and `valueTwo` parameters.
    pub params: [u64; 2],
    pub reversed: bool,
}

/// A tangent relationship (retired).
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct TangentRecord {
    pub component: u64,
    pub name: String,
    pub face_one: RefSpec,
    pub tangent_faces: RefSpec,
}

/// The assembly objects of a design.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct AssemblyStore {
    pub origins: BTreeMap<u64, JointOriginRecord>,
    pub joints: BTreeMap<u64, JointRecord>,
    pub rigid_groups: BTreeMap<u64, RigidGroupRecord>,
    pub links: BTreeMap<u64, MotionLinkRecord>,
    pub tangents: BTreeMap<u64, TangentRecord>,
    /// The placements each assembly entry's solve gave, by occurrence path in the root
    /// context.
    pub solved: BTreeMap<u64, Vec<(Vec<u64>, Transform)>>,
}

impl AssemblyStore {
    /// The kind of an object.
    pub fn kind(&self, index: u64) -> Option<AssemblyKind> {
        if self.origins.contains_key(&index) {
            return Some(AssemblyKind::JointOrigin);
        }
        if let Some(j) = self.joints.get(&index) {
            return Some(if j.as_built {
                AssemblyKind::AsBuiltJoint
            } else {
                AssemblyKind::Joint
            });
        }
        if self.rigid_groups.contains_key(&index) {
            return Some(AssemblyKind::RigidGroup);
        }
        if self.links.contains_key(&index) {
            return Some(AssemblyKind::MotionLink);
        }
        if self.tangents.contains_key(&index) {
            return Some(AssemblyKind::TangentRelationship);
        }
        None
    }

    /// The name of an object.
    pub fn name(&self, index: u64) -> Option<&str> {
        self.origins
            .get(&index)
            .map(|r| r.name.as_str())
            .or_else(|| self.joints.get(&index).map(|r| r.name.as_str()))
            .or_else(|| self.rigid_groups.get(&index).map(|r| r.name.as_str()))
            .or_else(|| self.links.get(&index).map(|r| r.name.as_str()))
            .or_else(|| self.tangents.get(&index).map(|r| r.name.as_str()))
    }

    /// Renames an object.
    pub fn rename(&mut self, index: u64, name: &str) {
        let n = name.to_owned();
        if let Some(r) = self.origins.get_mut(&index) {
            r.name = n;
        } else if let Some(r) = self.joints.get_mut(&index) {
            r.name = n;
        } else if let Some(r) = self.rigid_groups.get_mut(&index) {
            r.name = n;
        } else if let Some(r) = self.links.get_mut(&index) {
            r.name = n;
        } else if let Some(r) = self.tangents.get_mut(&index) {
            r.name = n;
        }
    }

    /// Forgets an object whose entry was deleted.
    pub fn forget(&mut self, index: u64) {
        self.origins.remove(&index);
        self.joints.remove(&index);
        self.rigid_groups.remove(&index);
        self.links.remove(&index);
        self.tangents.remove(&index);
        self.solved.remove(&index);
    }
}
