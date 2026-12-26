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
#[allow(clippy::large_enum_variant)]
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
    /// The model parameters of the enabled minimum, maximum and rest values.
    #[serde(default)]
    pub limit_params: [Option<u64>; 3],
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
    /// The creation number of the default name.
    pub number: u64,
    /// Whether the name was set explicitly; otherwise it follows the joint type.
    pub named: bool,
    pub as_built: bool,
    /// The sides of a joint; an as-built joint keeps its optional geometry on side one.
    pub one: Option<SideSpec>,
    pub two: Option<SideSpec>,
    /// The occurrence paths of the two sides relative to the owning component (empty:
    /// the owning component itself).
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
    /// The joint frame of each side in its occurrence's own space, as last resolved: a
    /// lost side keeps using it.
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
    /// The value offset taken from the joints' values when the link was computed, so
    /// nothing jumps.
    pub offset: f64,
}

/// A tangent relationship (retired).
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct TangentRecord {
    pub component: u64,
    pub name: String,
    pub face_one: RefSpec,
    pub tangent_faces: RefSpec,
}

/// One side of a stored centered definition.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum StoredCentered {
    /// The midplane of two planes, with its secondary bias point.
    Midplane {
        /// `planeOne`.
        one: RefSpec,
        /// `planeTwo`.
        two: RefSpec,
        /// The secondary bias point.
        bias: Option<[f64; 3]>,
    },
    /// A single entity.
    Single(RefSpec),
}

impl StoredCentered {
    /// The reference whose occurrence the side is on.
    #[must_use]
    pub const fn first(&self) -> &RefSpec {
        match self {
            Self::Midplane { one, .. } => one,
            Self::Single(r) => r,
        }
    }
}

/// The stored form of an assembly constraint definition.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum StoredDefinition {
    /// Align.
    Align {
        /// `entityOne`.
        one: RefSpec,
        /// `entityTwo`.
        two: RefSpec,
    },
    /// Angle.
    Angle {
        /// `entityOne`.
        one: RefSpec,
        /// `entityTwo`.
        two: RefSpec,
        /// `angleReferenceEntity`.
        reference: Option<RefSpec>,
    },
    /// Centered.
    Centered {
        /// `componentOneGeometry`.
        one: StoredCentered,
        /// `componentTwoGeometry`.
        two: StoredCentered,
    },
    /// Tangent.
    Tangent {
        /// `entityOne`.
        one: RefSpec,
        /// `entityTwo`.
        two: RefSpec,
        /// `isAllFaces`.
        all_faces: bool,
    },
}

impl StoredDefinition {
    /// The references whose occurrences are sides one and two.
    #[must_use]
    pub const fn sides(&self) -> (&RefSpec, &RefSpec) {
        match self {
            Self::Align { one, two }
            | Self::Angle { one, two, .. }
            | Self::Tangent { one, two, .. } => (one, two),
            Self::Centered { one, two } => (one.first(), two.first()),
        }
    }
}

/// The limits of a stored constraint: the flags and the limit parameters.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct ConstraintLimits {
    pub minimum_enabled: bool,
    pub maximum_enabled: bool,
    pub rest: bool,
    pub minimum: Option<u64>,
    pub maximum: Option<u64>,
}

/// One assembly constraint of a set.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ConstraintRecord {
    /// The id within the set.
    pub id: u64,
    pub name: String,
    pub definition: StoredDefinition,
    pub flipped: bool,
    pub suppressed: bool,
    pub light_bulb: bool,
    /// The `Offset` or `Angle` parameter.
    pub value: Option<u64>,
    pub limits: ConstraintLimits,
    /// The bias points given at creation.
    pub bias: Option<([f64; 3], [f64; 3])>,
}

/// An assembly constraint set.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ConstraintSetRecord {
    pub component: u64,
    pub name: String,
    pub constraints: Vec<ConstraintRecord>,
    /// The next constraint id.
    pub next_id: u64,
    pub light_bulb: bool,
}

/// The assembly objects of a design.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct AssemblyStore {
    pub origins: BTreeMap<u64, JointOriginRecord>,
    pub joints: BTreeMap<u64, JointRecord>,
    pub rigid_groups: BTreeMap<u64, RigidGroupRecord>,
    pub links: BTreeMap<u64, MotionLinkRecord>,
    pub tangents: BTreeMap<u64, TangentRecord>,
    pub sets: BTreeMap<u64, ConstraintSetRecord>,
    /// What each assembly entry's solve gave.
    pub solved: BTreeMap<u64, Solved>,
    /// Joint values driven since the last position capture (parametric designs).
    pub pending_values: BTreeMap<u64, Vec<f64>>,
    /// The last number of the shared relationship counter of each component (joints,
    /// as-built joints, rigid groups, motion links, tangent relationships, constraint
    /// sets); numbers are never reused.
    pub relation_counter: BTreeMap<u64, u64>,
    /// The last joint-origin number of each component.
    pub origin_counter: BTreeMap<u64, u64>,
    /// The joint values each position snapshot captured, by snapshot entry.
    pub captured_values: BTreeMap<u64, Vec<(u64, Vec<f64>)>>,
    /// A digest of what each assembly entry's last compute read.
    pub signatures: BTreeMap<u64, u64>,
}

/// The outcome of one assembly solve kept by its entry: placements in the form a position
/// snapshot keeps them, and the joint values.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Solved {
    /// The placements of top-level occurrences.
    pub captured: Vec<(u64, Transform)>,
    /// The position overrides of nested occurrence paths.
    pub paths: Vec<(Vec<u64>, Transform)>,
    /// The degree-of-freedom values of each joint.
    pub values: Vec<(u64, Vec<f64>)>,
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
        if self.sets.contains_key(&index) {
            return Some(AssemblyKind::ConstraintSet);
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
            .or_else(|| self.sets.get(&index).map(|r| r.name.as_str()))
    }

    /// Renames an object.
    pub fn rename(&mut self, index: u64, name: &str) {
        let n = name.to_owned();
        if let Some(r) = self.origins.get_mut(&index) {
            r.name = n;
        } else if let Some(r) = self.joints.get_mut(&index) {
            r.name = n;
            r.named = true;
        } else if let Some(r) = self.rigid_groups.get_mut(&index) {
            r.name = n;
        } else if let Some(r) = self.links.get_mut(&index) {
            r.name = n;
        } else if let Some(r) = self.tangents.get_mut(&index) {
            r.name = n;
        } else if let Some(r) = self.sets.get_mut(&index) {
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
        self.sets.remove(&index);
        self.solved.remove(&index);
    }
}
