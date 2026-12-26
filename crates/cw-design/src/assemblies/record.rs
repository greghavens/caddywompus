//! The history operations of the assembly objects and their computes
//! (design-structure.md §10.2, §11, §12.1–§12.4).
//!
//! Joint origins, joints, as-built joints, rigid groups, motion links and tangent
//! relationships are timeline entries in a parametric design and plain records in a
//! direct design. A joint origin computes its placement from its geometry and values. Every
//! other relationship entry computes by solving the assembly as it stands at the entry: the
//! live relationships up to and including the entry, the occurrence placements the
//! timeline gives before it, grounded and ground-to-parent occurrences held. The solved
//! placements and joint values are kept by the entry, like a position snapshot keeps its
//! placements, and apply from it onward. A failed solve leaves the placements as they were
//! with an error; a solve that cannot meet every relation keeps the closest placements
//! with a warning. In a direct design the same solve runs at once and writes the
//! placements and values into the model.

use std::collections::{BTreeMap, BTreeSet};
use std::hash::{Hash, Hasher};

use serde::{Deserialize, Serialize};

use super::align::{self, Alignment};
use super::frame::Frame;
use super::geometry::{GeometrySpec, spec_context};
use super::motion::{Direction, DofKind, JointMotionType, Limits, MotionSpec};
use super::solve::{FRAME_ROWS, Relation, SolveState, System, frame_mismatch};
use super::store::{
    AssemblyKind, DofState, JointOriginRecord, JointRecord, MotionLinkRecord, RigidGroupRecord,
    SideSpec, Solved, TangentRecord,
};
use crate::components::ROOT;
use crate::construction::definition::RefSpec;
use crate::error::{DesignError, DesignResult};
use crate::events::DesignEvent;
use crate::health::ComputeStatus;
use crate::matrix;
use crate::properties::solid::unit;
use crate::state::{EntryData, State};
use crate::types::{IDENTITY, Transform};

/// The roles of a joint's alignment parameters, in creation order.
pub const JOINT_ROLES: [&str; 6] = [
    "alignAngleX",
    "alignAngleY",
    "alignAngle",
    "alignOffsetX",
    "alignOffsetY",
    "alignOffsetZ",
];

/// The roles of a joint origin's parameters, in creation order.
pub const ORIGIN_ROLES: [&str; 4] = ["OffsetX", "OffsetY", "OffsetZ", "AngleZ"];

/// The roles of a motion link's parameters.
pub const LINK_ROLES: [&str; 2] = ["Value1", "Value2"];

/// The health identifier of a solve that broke down.
pub const JOINT_FAILURE: &str = "JOINT_SOLVE_FAILURE";
/// The health identifier of a solve that cannot meet every relation.
pub const JOINT_INCONSISTENT: &str = "JOINT_SOLVE_INCONSISTENT";
/// The health identifiers of a joint side whose geometry no longer resolves.
pub const JOINT_LOST: [&str; 2] = ["JOINT_LOST_ORIGIN1", "JOINT_LOST_ORIGIN2"];

/// The internal unit of an assembly parameter role.
#[must_use]
pub fn role_unit(role: &str) -> Option<&'static str> {
    match role {
        "alignAngleX" | "alignAngleY" | "alignAngle" | "AngleZ" => Some("rad"),
        "alignOffsetX" | "alignOffsetY" | "alignOffsetZ" | "OffsetX" | "OffsetY" | "OffsetZ" => {
            Some("cm")
        }
        _ => None,
    }
}

/// Whether a role is an angle.
fn is_angle_role(role: &str) -> bool {
    role_unit(role) == Some("rad")
}

/// A new joint origin.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AddOrigin {
    /// The owning component.
    pub component: u64,
    /// The geometry.
    pub geometry: GeometrySpec,
    /// The expressions of `OffsetX`, `OffsetY`, `OffsetZ` and `AngleZ`.
    pub expressions: [String; 4],
    /// The two reorientation values (rad or a surface parameter).
    pub orient: [f64; 2],
    /// `isFlipped`.
    pub flipped: bool,
    /// `xAxisEntity`.
    pub x_axis: Option<RefSpec>,
    /// `zAxisEntity`.
    pub z_axis: Option<RefSpec>,
}

/// A new joint or as-built joint.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AddJoint {
    /// The owning component.
    pub component: u64,
    /// Whether it is an as-built joint.
    pub as_built: bool,
    /// Side one (an as-built joint: its optional geometry).
    pub one: Option<SideSpec>,
    /// Side two (none for an as-built joint).
    pub two: Option<SideSpec>,
    /// The occurrence paths of the two sides relative to the owning component.
    pub occurrence_one: Vec<u64>,
    /// See `occurrence_one`.
    pub occurrence_two: Vec<u64>,
    /// The motion.
    pub motion: MotionSpec,
    /// The expressions of the alignment parameters in [`JOINT_ROLES`] order (empty for
    /// an as-built joint).
    pub expressions: Vec<String>,
    /// `isFlipped`.
    pub flipped: bool,
    /// `isXAxisAlignmentFlipped`.
    pub x_flipped: bool,
}

/// A joint redefinition (the roll-back-first setters).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RedefineJoint {
    /// The joint.
    pub index: u64,
    /// The new sides (an as-built joint: its geometry on side one).
    pub one: Option<SideSpec>,
    /// See `one`.
    pub two: Option<SideSpec>,
    /// The occurrence paths of the sides.
    pub occurrence_one: Vec<u64>,
    /// See `occurrence_one`.
    pub occurrence_two: Vec<u64>,
    /// The motion.
    pub motion: MotionSpec,
    /// `isFlipped`.
    pub flipped: bool,
    /// `isXAxisAlignmentFlipped`.
    pub x_flipped: bool,
}

/// A new motion link.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AddLink {
    /// The owning component.
    pub component: u64,
    /// The first joint.
    pub joint_one: u64,
    /// The second joint (none: two motions of the first).
    pub joint_two: Option<u64>,
    /// `motionOne`.
    pub motion_one: JointMotionType,
    /// `motionTwo`.
    pub motion_two: JointMotionType,
    /// The expressions of `valueOne` and `valueTwo`.
    pub values: [String; 2],
    /// `isReversed`.
    pub reversed: bool,
}

/// The assembly operations of the history.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum AssemblyOp {
    /// Creates a joint origin.
    AddOrigin(Box<AddOrigin>),
    /// Replaces a joint origin's geometry, flip and axis entities.
    RedefineOrigin {
        /// The origin.
        index: u64,
        /// The geometry.
        geometry: Box<GeometrySpec>,
        /// `isFlipped`.
        flipped: bool,
        /// `xAxisEntity`.
        x_axis: Option<RefSpec>,
        /// `zAxisEntity`.
        z_axis: Option<RefSpec>,
    },
    /// Creates a joint or an as-built joint.
    AddJoint(Box<AddJoint>),
    /// Redefines a joint.
    RedefineJoint(Box<RedefineJoint>),
    /// Locks or unlocks every degree of freedom of a joint.
    SetLocked(u64, bool),
    /// Replaces the limits of one degree of freedom.
    SetLimits(u64, usize, Limits),
    /// Drives one degree of freedom of a joint to a value.
    Drive(u64, usize, f64),
    /// Creates a rigid group.
    AddRigidGroup {
        /// The owning component.
        component: u64,
        /// The member occurrence paths.
        occurrences: Vec<Vec<u64>>,
        /// Whether children of the members are included.
        include_children: bool,
    },
    /// Replaces a rigid group's members.
    SetRigidGroup {
        /// The group.
        index: u64,
        /// The member occurrence paths.
        occurrences: Vec<Vec<u64>>,
        /// Whether children of the members are included.
        include_children: bool,
    },
    /// Creates a motion link.
    AddLink(Box<AddLink>),
    /// Redefines a motion link's motions, values and reversal.
    SetLinkData {
        /// The link.
        index: u64,
        /// `motionOne`.
        motion_one: JointMotionType,
        /// `motionTwo`.
        motion_two: JointMotionType,
        /// The expressions of the two values.
        values: [String; 2],
        /// `isReversed`.
        reversed: bool,
    },
    /// Creates a tangent relationship.
    AddTangent {
        /// The owning component.
        component: u64,
        /// `faceOne`.
        face_one: RefSpec,
        /// `tangentFaces`.
        tangent_faces: RefSpec,
    },
    /// Replaces a tangent relationship's faces.
    SetTangent {
        /// The relationship.
        index: u64,
        /// `faceOne`.
        face_one: RefSpec,
        /// `tangentFaces`.
        tangent_faces: RefSpec,
    },
    /// Switches the light bulb of a joint origin or joint.
    SetLightBulb(u64, bool),
    /// Renames an object without history.
    Rename(u64, String),
    /// Suppresses an object without history.
    Delete(u64),
    /// An operation on an assembly constraint set.
    Constraint(super::constraint_record::ConstraintOp),
}

/// One relation of an assembly solve, in terms of solve slots.
enum Rel {
    /// A joint: side frames in their slots' spaces.
    Joint {
        slots: [Option<usize>; 2],
        frames: [Transform; 2],
        motion: MotionSpec,
        custom: align::CustomDirections,
        alignment: Alignment,
        scalars: Vec<usize>,
    },
}

/// The occurrence path a side moves: the side's path, or, for an occurrence grounded to
/// its parent, the nearest ancestor that is not.
fn moving_path(state: &State, path: &[u64]) -> Vec<u64> {
    let mut p = path.to_vec();
    while let Some(last) = p.last() {
        if p.len() > 1
            && state
                .occurrences
                .get(last)
                .is_some_and(|o| o.ground_to_parent)
        {
            p.pop();
        } else {
            break;
        }
    }
    p
}

/// The occurrence paths in the root context of every instance of a component (one empty
/// path for the root component).
fn instance_paths(state: &State, component: u64) -> Vec<Vec<u64>> {
    if component == ROOT {
        return vec![Vec::new()];
    }
    state
        .all_paths(ROOT)
        .into_iter()
        .filter(|p| {
            p.last()
                .and_then(|o| state.occurrences.get(o))
                .is_some_and(|o| o.component == component)
        })
        .collect()
}

/// The vector of a custom direction entity: a line's direction, a plane's normal or an
/// axis of revolution.
pub(crate) fn entity_direction(state: &State, r: &RefSpec) -> Option<[f64; 3]> {
    let g = state.resolve_ref(r, None)?;
    if let Some(l) = g.line() {
        return unit(l.direction);
    }
    if let Some(p) = g.plane() {
        return unit(p.normal());
    }
    if let crate::construction::compute::Geo::Face { surface, .. } = &g {
        return surface.axis().and_then(|a| unit(a.direction));
    }
    if let crate::construction::compute::Geo::Curve(c) = &g {
        return c.conic_axis().and_then(|a| unit(a.direction));
    }
    None
}

/// A joint frame with the occurrence path whose space it is in.
type PlacedFrame = (Vec<u64>, Transform);

/// The motion word of a degree of freedom in its limit parameters' names.
fn limit_word(motion: &MotionSpec, dof: usize) -> Option<&'static str> {
    let words: &[&'static str] = match motion {
        MotionSpec::Rigid => &[],
        MotionSpec::Revolute { .. } => &["Rotate"],
        MotionSpec::Slider { .. } => &["Slide"],
        MotionSpec::Cylindrical { .. } | MotionSpec::PinSlot { .. } => &["Rotate", "Slide"],
        MotionSpec::Planar { .. } => &["Rotate", "Slide", "Slide"],
        MotionSpec::Ball { .. } => &["Pitch", "Yaw", "Roll"],
    };
    words.get(dof).copied()
}

/// The role of a limit parameter: the motion word and Minimum, Maximum or Rest.
fn limit_role(word: &str, which: usize) -> &'static str {
    const ROLES: [(&str, [&str; 3]); 5] = [
        ("Rotate", ["RotateMinimum", "RotateMaximum", "RotateRest"]),
        ("Slide", ["SlideMinimum", "SlideMaximum", "SlideRest"]),
        ("Pitch", ["PitchMinimum", "PitchMaximum", "PitchRest"]),
        ("Yaw", ["YawMinimum", "YawMaximum", "YawRest"]),
        ("Roll", ["RollMinimum", "RollMaximum", "RollRest"]),
    ];
    ROLES
        .iter()
        .find(|(w, _)| *w == word)
        .map_or("RotateMinimum", |(_, r)| r[which.min(2)])
}

/// A number with at most `decimals` decimals and no trailing zeros.
pub(crate) fn trimmed(v: f64, decimals: usize) -> String {
    let mut t = format!("{v:.decimals$}");
    if t.contains('.') {
        while t.ends_with('0') {
            t.pop();
        }
        if t.ends_with('.') {
            t.pop();
        }
    }
    if t == "-0" { "0".to_owned() } else { t }
}

/// The text a real value (internal units) gives an assembly parameter: the design's
/// length unit with at most seven decimals, or degrees with `angle_decimals` decimals,
/// trailing zeros hidden.
pub(crate) fn real_text(
    state: &State,
    x: f64,
    unit: crate::construction::definition::SlotUnit,
    angle_decimals: usize,
) -> String {
    use crate::construction::definition::SlotUnit;
    match unit {
        SlotUnit::Angle => format!("{} deg", trimmed(x.to_degrees(), angle_decimals)),
        SlotUnit::Unitless => trimmed(x, 7),
        SlotUnit::Length => {
            let (display, factor) = length_factor(state);
            format!("{} {display}", trimmed(x / factor, 7))
        }
    }
}

/// The design's display length unit and its size in cm.
pub(crate) fn length_factor(state: &State) -> (String, f64) {
    let display = crate::state::role_display_unit("AlongDistance", &state.units.context());
    let factor = cw_expr::evaluate_expression(
        &format!("1 {display}"),
        "cm",
        &state.units.context(),
        state.params.table(),
    )
    .ok()
    .filter(|f| *f != 0.0)
    .unwrap_or(1.0);
    (display, factor)
}

impl State {
    /// The live, unsuppressed assembly entries before position `end` (all of them in a
    /// direct design), in timeline order.
    fn live_relations(&self, end: usize) -> Vec<u64> {
        if !self.parametric() {
            let mut v: Vec<u64> = self.assemblies.joints.keys().copied().collect();
            v.extend(self.assemblies.rigid_groups.keys());
            v.extend(self.assemblies.links.keys());
            v.extend(self.assemblies.tangents.keys());
            v.extend(self.assemblies.sets.keys());
            v.sort_unstable();
            return v;
        }
        self.entries
            .iter()
            .take(end)
            .filter(|e| !e.suppressed && matches!(e.data, EntryData::Assembly { .. }))
            .map(|e| e.index)
            .collect()
    }

    /// The current degree-of-freedom values of a joint: a driven value not yet captured,
    /// else the values of the latest live solve or capture, else the stored ones.
    pub(crate) fn joint_values(&self, joint: u64) -> Vec<f64> {
        let Some(r) = self.assemblies.joints.get(&joint) else {
            return Vec::new();
        };
        let stored: Vec<f64> = r.dofs.iter().map(|d| d.value).collect();
        if !self.parametric() {
            return stored;
        }
        if let Some(v) = self.assemblies.pending_values.get(&joint) {
            return v.clone();
        }
        self.values_before(joint, self.marker).unwrap_or(stored)
    }

    /// The values of a joint the timeline gives before position `end`.
    fn values_before(&self, joint: u64, end: usize) -> Option<Vec<f64>> {
        let mut out = None;
        for e in self.entries.iter().take(end) {
            if e.suppressed {
                continue;
            }
            let values = match &e.data {
                EntryData::Assembly { .. } => {
                    self.assemblies.solved.get(&e.index).map(|s| &s.values)
                }
                EntryData::Snapshot { .. } => self.assemblies.captured_values.get(&e.index),
                _ => None,
            };
            if let Some((_, v)) = values.into_iter().flatten().find(|(j, _)| *j == joint) {
                out = Some(v.clone());
            }
        }
        out
    }

    /// The placement of a joint origin in its component's space from its geometry and
    /// values. `None` when the geometry cannot be read.
    pub(crate) fn origin_placement(&self, r: &JointOriginRecord) -> Option<Transform> {
        let local = self.spec_local_frame(&r.geometry)?;
        let ctx = spec_context(&r.geometry.entity_one);
        let geometry = if ctx.is_empty() {
            local
        } else {
            local.transformed(&self.path_transform(&ctx)?)
        };
        let v = |k: usize| self.params.value(r.params[k]).unwrap_or(0.0);
        let to_world = |e: &Option<RefSpec>| e.as_ref().and_then(|x| entity_direction(self, x));
        let f = align::origin_frame(
            &geometry,
            to_world(&r.z_axis),
            to_world(&r.x_axis),
            v(3),
            r.is_flipped,
            [v(0), v(1), v(2)],
        )?;
        Some(f.to_transform())
    }

    /// The joint frame of a side in the space of its occurrence path (root context).
    fn side_world_frame(&self, side: &SideSpec) -> Option<(Vec<u64>, Transform)> {
        match side {
            SideSpec::Geometry(g) => {
                let ctx = spec_context(&g.entity_one);
                let local = self.spec_local_frame(g)?;
                Some((ctx, local.to_transform()))
            }
            SideSpec::Origin { index, context } => {
                let r = self.assemblies.origins.get(index)?;
                let live = self
                    .entry(*index)
                    .is_none_or(|e| !e.suppressed && !self.is_rolled_back(*index));
                if !live {
                    return None;
                }
                let placement = self.origin_placement(r).or(r.placement)?;
                Some((context.clone(), placement))
            }
        }
    }

    /// Builds the solve of the relations `relations`, with `fixed_joint` (a joint whose
    /// values stay as they are) and an optional driven value. Returns the system, the slot
    /// paths and the scalar slots of each joint.
    fn build_solve(
        &mut self,
        relations: &[u64],
        new_joint: Option<u64>,
        drive: Option<(u64, usize, f64)>,
        statuses: &mut Vec<ComputeStatus>,
    ) -> (System, Vec<Vec<u64>>, BTreeMap<u64, Vec<usize>>) {
        let mut slots: Vec<Vec<u64>> = Vec::new();
        let slot_of = |p: &[u64], slots: &mut Vec<Vec<u64>>| -> Option<usize> {
            if p.is_empty() {
                return None;
            }
            Some(slots.iter().position(|s| s == p).unwrap_or_else(|| {
                slots.push(p.to_vec());
                slots.len() - 1
            }))
        };
        let mut rels = Vec::new();
        let mut joint_scalars: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
        let mut scalar_starts: Vec<(f64, bool)> = Vec::new();
        let mut groups: Vec<Vec<usize>> = Vec::new();
        let mut links: Vec<(u64, usize, u64, usize, f64, bool, f64)> = Vec::new();
        let mut constraint_rels: Vec<super::constraint_record::ConstraintRelation> = Vec::new();
        for &index in relations {
            if let Some(j) = self.assemblies.joints.get(&index).cloned() {
                let Some((f1, f2)) = self.refresh_joint_frames(index, statuses) else {
                    continue;
                };
                let values = self.joint_values(index);
                let custom = self.custom_directions(&j, f2.1);
                let alignment = self.joint_alignment(&j);
                for owner in instance_paths(self, j.component) {
                    let mut ends = [None, None];
                    let mut frames = [IDENTITY; 2];
                    for (k, (path, frame)) in [&f1, &f2].into_iter().enumerate() {
                        let full: Vec<u64> = owner.iter().chain(path).copied().collect();
                        let moving = moving_path(self, &full);
                        ends[k] = slot_of(&moving, &mut slots);
                        // The frame in the moving occurrence's space.
                        let world = match self.path_transform(&full) {
                            Some(t) if !full.is_empty() => matrix::multiply(&t, frame),
                            _ => *frame,
                        };
                        frames[k] = match moving.is_empty() {
                            true => world,
                            false => match self
                                .path_transform(&moving)
                                .and_then(|t| matrix::inverse(&t))
                            {
                                Some(inv) => matrix::multiply(&inv, &world),
                                None => world,
                            },
                        };
                    }
                    let locked = j.locked;
                    let scalars: Vec<usize> = j
                        .dofs
                        .iter()
                        .enumerate()
                        .map(|(k, _)| {
                            let mut start = values.get(k).copied().unwrap_or(0.0);
                            let mut fixed = locked || new_joint == Some(index);
                            if let Some((dj, dk, dv)) = drive
                                && dj == index
                                && dk == k
                            {
                                start = dv;
                                fixed = true;
                            }
                            scalar_starts.push((start, fixed));
                            scalar_starts.len() - 1
                        })
                        .collect();
                    joint_scalars
                        .entry(index)
                        .or_insert_with(|| scalars.clone());
                    rels.push(Rel::Joint {
                        slots: ends,
                        frames,
                        motion: j.motion.clone(),
                        custom,
                        alignment,
                        scalars,
                    });
                }
            } else if let Some(g) = self.assemblies.rigid_groups.get(&index) {
                for owner in instance_paths(self, g.component) {
                    let mut members = Vec::new();
                    for m in &g.occurrences {
                        let full: Vec<u64> = owner.iter().chain(m).copied().collect();
                        let moving = moving_path(self, &full);
                        if let Some(s) = slot_of(&moving, &mut slots) {
                            members.push(s);
                        }
                        if g.include_children {
                            let component = full
                                .last()
                                .and_then(|o| self.occurrences.get(o))
                                .map(|o| o.component);
                            if let Some(c) = component {
                                for child in self.all_paths(c) {
                                    let p: Vec<u64> = full.iter().chain(&child).copied().collect();
                                    let moving = moving_path(self, &p);
                                    if let Some(s) = slot_of(&moving, &mut slots) {
                                        members.push(s);
                                    }
                                }
                            }
                        }
                    }
                    groups.push(members);
                }
            } else if let Some(set) = self.assemblies.sets.get(&index) {
                let owners = instance_paths(self, set.component);
                let mut slot = |p: &[u64]| slot_of(p, &mut slots);
                let mut scalar = |v: f64| {
                    scalar_starts.push((v, false));
                    scalar_starts.len() - 1
                };
                constraint_rels.extend(self.constraint_relations(
                    index,
                    &owners,
                    &mut slot,
                    &mut scalar,
                    statuses,
                ));
            } else if let Some(l) = self.assemblies.links.get(&index) {
                let (_, k1) = l.motion_one.slot();
                let (_, k2) = l.motion_two.slot();
                let two = l.joint_two.unwrap_or(l.joint_one);
                let v1 = self.params.value(l.params[0]).unwrap_or(1.0);
                let v2 = self.params.value(l.params[1]).unwrap_or(1.0);
                let ratio = if v2 == 0.0 { 0.0 } else { v1 / v2 };
                links.push((l.joint_one, k1, two, k2, ratio, l.reversed, l.offset));
            }
        }
        let mut start = Vec::new();
        for p in &slots {
            start.push(self.path_transform(p).unwrap_or(IDENTITY));
        }
        let mut system = System::new(start);
        for (start, fixed) in &scalar_starts {
            system.add_scalar(*start, *fixed, 1.0);
        }
        for (k, p) in slots.iter().enumerate() {
            if self.slot_held(p) {
                system.fix(k);
            }
        }
        for g in &groups {
            for w in g.windows(2) {
                system.join(w[0], w[1]);
            }
        }
        for rel in rels {
            let Rel::Joint {
                slots: ends,
                frames,
                motion,
                custom,
                alignment,
                scalars,
                ..
            } = rel;
            system.add(Relation {
                rows: FRAME_ROWS,
                residual: Box::new(move |placements, values, out| {
                    let place = |k: usize| match ends[k] {
                        Some(s) => matrix::multiply(&placements[s], &frames[k]),
                        None => frames[k],
                    };
                    let v: Vec<f64> = scalars.iter().map(|i| values[*i]).collect();
                    let m = align::motion_transform(&motion, &v, &custom).unwrap_or(IDENTITY);
                    let target = matrix::multiply(&place(1), &align::joint_offset(&m, &alignment));
                    frame_mismatch(&place(0), &target, out);
                }),
            });
        }
        for rel in constraint_rels {
            system.add(Relation {
                rows: rel.rows(),
                residual: Box::new(move |placements, values, out| {
                    rel.residual(placements, values, out)
                }),
            });
        }
        for (j1, k1, j2, k2, ratio, reversed, offset) in links {
            let (Some(a), Some(b)) = (
                joint_scalars.get(&j1).and_then(|s| s.get(k1)).copied(),
                joint_scalars.get(&j2).and_then(|s| s.get(k2)).copied(),
            ) else {
                continue;
            };
            let sign = if reversed { -1.0 } else { 1.0 };
            system.add(Relation {
                rows: 1,
                residual: Box::new(move |_, values, out| {
                    out[0] = values[a] - sign * ratio * values[b] - offset;
                }),
            });
        }
        (system, slots, joint_scalars)
    }

    /// Whether a slot is held: a grounded top-level occurrence or one grounded to its
    /// parent.
    fn slot_held(&self, path: &[u64]) -> bool {
        let Some(last) = path.last() else {
            return true;
        };
        let o = self.occurrences.get(last);
        (path.len() == 1 && self.is_grounded(*last)) || o.is_some_and(|o| o.ground_to_parent)
    }

    /// The custom direction vectors of a joint's motion in side two's frame axes.
    fn custom_directions(&self, j: &JointRecord, frame_two: Transform) -> align::CustomDirections {
        let f = Frame::from_transform(&frame_two);
        let local = |r: Option<&RefSpec>| -> Option<[f64; 3]> {
            let v = entity_direction(self, r?)?;
            Some(align::into_frame(&f, v))
        };
        let custom = |d: &Direction| local(d.custom());
        match &j.motion {
            MotionSpec::Rigid => [None, None],
            MotionSpec::Revolute { axis } | MotionSpec::Cylindrical { axis } => {
                [custom(axis), None]
            }
            MotionSpec::Slider { direction } => [custom(direction), None],
            MotionSpec::PinSlot { axis, slide } => [custom(axis), custom(slide)],
            MotionSpec::Planar { normal, primary } => [custom(normal), local(primary.as_deref())],
            MotionSpec::Ball { pitch, yaw } => [custom(pitch), custom(yaw)],
        }
    }

    /// A joint's alignment values.
    fn joint_alignment(&self, j: &JointRecord) -> Alignment {
        let v = |k: usize| {
            j.params
                .get(k)
                .and_then(|p| self.params.value(*p))
                .unwrap_or(0.0)
        };
        Alignment {
            offset: [v(3), v(4), v(5)],
            angle: [v(0), v(1), v(2)],
            flipped: j.is_flipped,
            x_flipped: j.x_flipped,
        }
    }

    /// Resolves the side frames of a joint, keeping the last good frame of a lost side
    /// with a warning. `None` when a side never resolved.
    fn refresh_joint_frames(
        &mut self,
        index: u64,
        statuses: &mut Vec<ComputeStatus>,
    ) -> Option<(PlacedFrame, PlacedFrame)> {
        let j = self.assemblies.joints.get(&index)?.clone();
        if j.as_built {
            let (a, b) = j.frames?;
            return Some(((j.occurrence_one.clone(), a), (j.occurrence_two.clone(), b)));
        }
        let mut out = [None, None];
        for (k, side) in [&j.one, &j.two].into_iter().enumerate() {
            let resolved = side.as_ref().and_then(|s| self.side_world_frame(s));
            out[k] = match resolved {
                Some(x) => Some(x),
                None => {
                    statuses.push(ComputeStatus::warning(JOINT_LOST[k]));
                    let path = if k == 0 {
                        &j.occurrence_one
                    } else {
                        &j.occurrence_two
                    };
                    j.frames
                        .map(|(a, b)| (path.clone(), if k == 0 { a } else { b }))
                }
            };
        }
        let [Some(a), Some(b)] = out else {
            return None;
        };
        if let Some(r) = self.assemblies.joints.get_mut(&index) {
            r.frames = Some((a.1, b.1));
        }
        Some((a, b))
    }

    /// Runs a solve and returns its outcome in the form an entry keeps it.
    fn run_solve(
        &mut self,
        relations: &[u64],
        new_joint: Option<u64>,
        drive: Option<(u64, usize, f64)>,
        statuses: &mut Vec<ComputeStatus>,
    ) -> (SolveState, Solved) {
        let (mut system, slots, scalars) = self.build_solve(relations, new_joint, drive, statuses);
        // A drive of a joint whose solve group holds nothing holds side two.
        if let Some((dj, _, _)) = drive
            && let Some(j) = self.assemblies.joints.get(&dj)
        {
            let two = moving_path(self, &j.occurrence_two);
            if let Some(s) = slots.iter().position(|p| *p == two)
                && !slots.iter().enumerate().any(|(k, _)| system.is_fixed(k))
            {
                system.fix(s);
            }
        }
        let solution = system.solve();
        let mut solved = Solved::default();
        if solution.state == SolveState::Failed {
            return (solution.state, solved);
        }
        for (p, w) in slots.iter().zip(&solution.placements) {
            if p.len() == 1 {
                solved.captured.push((p[0], *w));
            } else if let Some(o) = self.override_for(p, w) {
                solved.paths.push((p.clone(), o));
            }
        }
        for (j, s) in scalars {
            solved
                .values
                .push((j, s.iter().map(|i| solution.scalars[*i]).collect()));
        }
        (solution.state, solved)
    }

    /// Computes an assembly entry at its own place in the timeline.
    pub(crate) fn compute_assembly(&mut self, index: u64) -> Vec<ComputeStatus> {
        let mut statuses = Vec::new();
        let Some(pos) = self.pos(index) else {
            return statuses;
        };
        // The entry sees the timeline as it stands before it, without pending moves.
        let marker = std::mem::replace(&mut self.marker, pos);
        let pending: Vec<(u64, Option<Transform>)> = self
            .occurrences
            .iter_mut()
            .map(|(i, o)| (*i, o.pending.take()))
            .collect();
        let pending_paths = std::mem::take(&mut self.pending_paths);
        let pending_values = std::mem::take(&mut self.assemblies.pending_values);
        self.compute_assembly_here(index, pos, &mut statuses);
        self.marker = marker;
        for (i, p) in pending {
            if let Some(o) = self.occurrences.get_mut(&i) {
                o.pending = p;
            }
        }
        self.pending_paths = pending_paths;
        self.assemblies.pending_values = pending_values;
        statuses
    }

    fn compute_assembly_here(&mut self, index: u64, pos: usize, statuses: &mut Vec<ComputeStatus>) {
        if let Some(r) = self.assemblies.origins.get(&index).cloned() {
            match self.origin_placement(&r) {
                Some(t) => {
                    if let Some(r) = self.assemblies.origins.get_mut(&index) {
                        r.placement = Some(t);
                    }
                }
                None => statuses.push(ComputeStatus::warning(JOINT_LOST[0])),
            }
            return;
        }
        if let Some(l) = self.assemblies.links.get(&index).cloned() {
            // The offset comes from the joints' values as the link is computed.
            let (_, k1) = l.motion_one.slot();
            let (_, k2) = l.motion_two.slot();
            let a = self
                .joint_values(l.joint_one)
                .get(k1)
                .copied()
                .unwrap_or(0.0);
            let b = self
                .joint_values(l.joint_two.unwrap_or(l.joint_one))
                .get(k2)
                .copied()
                .unwrap_or(0.0);
            let v1 = self.params.value(l.params[0]).unwrap_or(1.0);
            let v2 = self.params.value(l.params[1]).unwrap_or(1.0);
            let ratio = if v2 == 0.0 { 0.0 } else { v1 / v2 };
            let sign = if l.reversed { -1.0 } else { 1.0 };
            if let Some(r) = self.assemblies.links.get_mut(&index) {
                r.offset = a - sign * ratio * b;
            }
        }
        let mut relations = self.live_relations(pos);
        relations.push(index);
        let new_joint = self.assemblies.joints.contains_key(&index).then_some(index);
        let (state, solved) = self.run_solve(&relations, new_joint, None, statuses);
        match state {
            SolveState::Failed => {
                statuses.push(ComputeStatus::error(JOINT_FAILURE));
                self.assemblies.solved.remove(&index);
            }
            SolveState::Inconsistent => {
                statuses.push(ComputeStatus::warning(JOINT_INCONSISTENT));
                self.assemblies.solved.insert(index, solved);
            }
            SolveState::Solved => {
                self.assemblies.solved.insert(index, solved);
            }
        }
    }

    /// Solves a direct design's assembly at once and writes the result into the model.
    fn solve_direct(
        &mut self,
        new_joint: Option<u64>,
        drive: Option<(u64, usize, f64)>,
    ) -> SolveState {
        let relations = self.live_relations(0);
        let mut statuses = Vec::new();
        let (state, solved) = self.run_solve(&relations, new_joint, drive, &mut statuses);
        if state != SolveState::Failed && self.drive_within_limits(&solved, drive) {
            self.write_solution(&solved, false);
        }
        state
    }

    /// Whether every solved joint value lies inside its enabled limits (a drive outside
    /// them is not carried out).
    fn drive_within_limits(&self, solved: &Solved, drive: Option<(u64, usize, f64)>) -> bool {
        if drive.is_none() {
            return true;
        }
        solved.values.iter().all(|(j, v)| {
            self.assemblies.joints.get(j).is_none_or(|r| {
                r.locked
                    || v.iter()
                        .enumerate()
                        .all(|(k, x)| self.dof_limits(*j, k).is_none_or(|l| l.admits(*x)))
            })
        })
    }

    /// Writes a solve's placements and values: as the model in a direct design, as
    /// pending moves in a parametric one.
    fn write_solution(&mut self, solved: &Solved, pending: bool) {
        for (o, t) in &solved.captured {
            if let Some(x) = self.occurrences.get_mut(o) {
                if pending {
                    x.pending = Some(*t);
                } else {
                    x.base = *t;
                }
            }
        }
        for (p, t) in &solved.paths {
            if pending {
                self.pending_paths.insert(p.clone(), *t);
            } else {
                self.path_overrides.insert(p.clone(), *t);
            }
        }
        for (j, v) in &solved.values {
            if pending {
                self.assemblies.pending_values.insert(*j, v.clone());
            } else if let Some(r) = self.assemblies.joints.get_mut(j) {
                for (d, x) in r.dofs.iter_mut().zip(v) {
                    d.value = *x;
                }
            }
        }
    }

    /// The next default name from a component's shared relationship counter.
    fn next_relation_number(&mut self, component: u64) -> u64 {
        let n = self
            .assemblies
            .relation_counter
            .entry(component)
            .or_insert(0);
        *n += 1;
        *n
    }

    /// Creates an object's entry (parametric) or index (direct).
    fn new_assembly_index(
        &mut self,
        kind: AssemblyKind,
        component: u64,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<u64> {
        if !self.components.contains_key(&component) {
            return Err(DesignError::internal(
                "assembly object in an unknown component",
            ));
        }
        if self.parametric() {
            let index = self.insert_at_marker(EntryData::Assembly { kind }, events)?;
            if let Some(e) = self.entry_mut(index) {
                e.component = component;
            }
            Ok(index)
        } else {
            Ok(self.alloc())
        }
    }

    /// Creates the model parameters of an object owned by `entry`, in order.
    fn assembly_parameters(
        &mut self,
        entry: u64,
        roles: &[(&'static str, &str, bool)],
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<Vec<u64>> {
        use crate::construction::definition::SlotUnit;
        let mut out = Vec::new();
        for (role, expression, angle) in roles {
            let unit = if *angle {
                SlotUnit::Angle
            } else {
                SlotUnit::Length
            };
            out.push(self.new_model_parameter(entry, role, expression, unit, events)?);
        }
        self.write_through();
        Ok(out)
    }

    /// Keeps the limit parameters of one degree of freedom in step with its limits
    /// (parametric designs): each enabled minimum, maximum and rest value has a model
    /// parameter named by the motion and the limit ("RotateMinimum", "SlideRest" ...),
    /// added after the existing ones; a disabled value loses its parameter. A rotation
    /// with exactly one of minimum and maximum enabled leaves its parameters as they are.
    fn update_limit_parameters(
        &mut self,
        joint: u64,
        dof: usize,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        use crate::construction::definition::SlotUnit;
        if self.entry(joint).is_none() {
            return Ok(());
        }
        let Some(j) = self.assemblies.joints.get(&joint) else {
            return Ok(());
        };
        let kinds = j.motion.dofs();
        let rotation = kinds.get(dof) == Some(&super::motion::DofKind::Rotation);
        let Some(word) = limit_word(&j.motion, dof) else {
            return Ok(());
        };
        let Some(d) = j.dofs.get(dof).copied() else {
            return Ok(());
        };
        let l = d.limits;
        if rotation && l.minimum_enabled != l.maximum_enabled {
            return Ok(());
        }
        let unit = if rotation {
            SlotUnit::Angle
        } else {
            SlotUnit::Length
        };
        let wanted = [
            (l.minimum_enabled, l.minimum),
            (l.maximum_enabled, l.maximum),
            (l.rest_enabled, l.rest),
        ];
        let mut params = d.limit_params;
        for (k, (on, value)) in wanted.into_iter().enumerate() {
            match (on, params[k]) {
                (true, None) => {
                    let text = real_text(self, value, unit, 1);
                    params[k] = Some(self.new_model_parameter(
                        joint,
                        limit_role(word, k),
                        &text,
                        unit,
                        events,
                    )?);
                }
                (true, Some(p)) => {
                    // A value set through the limits replaces the parameter's text.
                    if self
                        .params
                        .value(p)
                        .is_none_or(|v| (v - value).abs() > 1e-12)
                    {
                        let text = real_text(self, value, unit, 1);
                        self.params
                            .modify(&[(p, crate::journal::ParamEdit::Expression(text))])
                            .map_err(|e| crate::params::request_error(&e))?;
                    }
                }
                (false, Some(p)) => {
                    self.drop_model_parameter(p);
                    params[k] = None;
                }
                (false, None) => {}
            }
        }
        if let Some(d) = self
            .assemblies
            .joints
            .get_mut(&joint)
            .and_then(|j| j.dofs.get_mut(dof))
        {
            d.limit_params = params;
        }
        self.write_through();
        Ok(())
    }

    /// The live joints whose sides are placed through an occurrence.
    pub(crate) fn relations_referencing(&self, occurrence: u64) -> Vec<u64> {
        self.assemblies
            .joints
            .iter()
            .filter(|(i, j)| {
                self.entry(**i).is_none_or(|e| !e.suppressed)
                    && (j.occurrence_one.contains(&occurrence)
                        || j.occurrence_two.contains(&occurrence))
            })
            .map(|(i, _)| *i)
            .collect()
    }

    /// Deletes a model parameter with its registry slot.
    fn drop_model_parameter(&mut self, p: u64) {
        let registry = match self.params.record(p).map(|r| &r.owner) {
            Some(crate::params::ParamOwner::Model { registry, .. }) => *registry,
            _ => None,
        };
        if self.params.delete(p).is_ok()
            && let Some(pid) = registry
        {
            self.component.remove_param(pid);
        }
    }

    /// The limits of a degree of freedom with the values of its limit parameters.
    pub(crate) fn dof_limits(&self, joint: u64, dof: usize) -> Option<Limits> {
        let d = self.assemblies.joints.get(&joint)?.dofs.get(dof)?;
        let mut l = d.limits;
        let read = |p: Option<u64>, fallback: f64| {
            p.and_then(|p| self.params.value(p)).unwrap_or(fallback)
        };
        l.minimum = read(d.limit_params[0], l.minimum);
        l.maximum = read(d.limit_params[1], l.maximum);
        l.rest = read(d.limit_params[2], l.rest);
        Some(l)
    }

    pub(crate) fn apply_assembly_op(
        &mut self,
        op: &AssemblyOp,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let missing = || DesignError::internal("the assembly object does not exist");
        match op {
            AssemblyOp::AddOrigin(a) => {
                let index =
                    self.new_assembly_index(AssemblyKind::JointOrigin, a.component, events)?;
                let n = self
                    .assemblies
                    .origin_counter
                    .entry(a.component)
                    .or_insert(0);
                *n += 1;
                let name = format!("Joint Origin{n}");
                let roles: Vec<(&'static str, &str, bool)> = ORIGIN_ROLES
                    .iter()
                    .zip(&a.expressions)
                    .map(|(r, e)| (*r, e.as_str(), is_angle_role(r)))
                    .collect();
                let params = self.assembly_parameters(index, &roles, events)?;
                let mut record = JointOriginRecord {
                    component: a.component,
                    name,
                    geometry: a.geometry.clone(),
                    params: [params[0], params[1], params[2], params[3]],
                    orient: a.orient,
                    is_flipped: a.flipped,
                    x_axis: a.x_axis.clone(),
                    z_axis: a.z_axis.clone(),
                    light_bulb: true,
                    placement: None,
                };
                record.placement = self.origin_placement(&record);
                self.assemblies.origins.insert(index, record);
                self.mark_assembly(index);
            }
            AssemblyOp::RedefineOrigin {
                index,
                geometry,
                flipped,
                x_axis,
                z_axis,
            } => {
                let r = self.assemblies.origins.get_mut(index).ok_or_else(missing)?;
                r.geometry = (**geometry).clone();
                r.is_flipped = *flipped;
                r.x_axis.clone_from(x_axis);
                r.z_axis.clone_from(z_axis);
                self.mark_assembly(*index);
            }
            AssemblyOp::AddJoint(a) => self.apply_add_joint(a, events)?,
            AssemblyOp::RedefineJoint(r) => {
                let j = self.assemblies.joints.get(&r.index).ok_or_else(missing)?;
                if j.motion.dofs() != r.motion.dofs() {
                    // The limits start afresh, so their parameters go.
                    let old: Vec<u64> = j
                        .dofs
                        .iter()
                        .flat_map(|d| d.limit_params)
                        .flatten()
                        .collect();
                    for p in old {
                        self.drop_model_parameter(p);
                    }
                }
                let j = self
                    .assemblies
                    .joints
                    .get_mut(&r.index)
                    .ok_or_else(missing)?;
                let kinds_changed = j.motion.dofs() != r.motion.dofs();
                j.one.clone_from(&r.one);
                j.two.clone_from(&r.two);
                j.occurrence_one.clone_from(&r.occurrence_one);
                j.occurrence_two.clone_from(&r.occurrence_two);
                j.is_flipped = r.flipped;
                j.x_flipped = r.x_flipped;
                if j.motion != r.motion {
                    // A new motion type starts its values and limits afresh and clears
                    // the lock.
                    if kinds_changed {
                        j.dofs = vec![DofState::default(); r.motion.dofs().len()];
                        j.locked = false;
                    }
                    j.motion = r.motion.clone();
                    // A default name follows the joint type and keeps its number.
                    if !j.named {
                        j.name = format!("{} {}", j.motion.joint_type().word(), j.number);
                    }
                }
                if j.as_built {
                    j.frames = None;
                    self.capture_as_built_frames(r.index);
                }
                self.mark_assembly(r.index);
            }
            AssemblyOp::SetLocked(index, on) => {
                self.assemblies
                    .joints
                    .get_mut(index)
                    .ok_or_else(missing)?
                    .locked = *on;
                self.resolve_after_change();
                events.push(DesignEvent::PositionsChanged);
            }
            AssemblyOp::SetLimits(index, dof, limits) => {
                let j = self.assemblies.joints.get_mut(index).ok_or_else(missing)?;
                let d = j.dofs.get_mut(*dof).ok_or_else(missing)?;
                d.limits = *limits;
                self.update_limit_parameters(*index, *dof, events)?;
            }
            AssemblyOp::Drive(index, dof, value) => {
                self.apply_drive(*index, *dof, *value);
                events.push(DesignEvent::PositionsChanged);
            }
            AssemblyOp::AddRigidGroup {
                component,
                occurrences,
                include_children,
            } => {
                let index =
                    self.new_assembly_index(AssemblyKind::RigidGroup, *component, events)?;
                let n = self.next_relation_number(*component);
                self.assemblies.rigid_groups.insert(
                    index,
                    RigidGroupRecord {
                        component: *component,
                        name: format!("Rigid Group {n}"),
                        occurrences: occurrences.clone(),
                        include_children: *include_children,
                    },
                );
                self.after_relation_added(index, None);
            }
            AssemblyOp::SetRigidGroup {
                index,
                occurrences,
                include_children,
            } => {
                let g = self
                    .assemblies
                    .rigid_groups
                    .get_mut(index)
                    .ok_or_else(missing)?;
                g.occurrences.clone_from(occurrences);
                g.include_children = *include_children;
                self.mark_assembly(*index);
            }
            AssemblyOp::AddLink(a) => {
                let index =
                    self.new_assembly_index(AssemblyKind::MotionLink, a.component, events)?;
                let n = self.next_relation_number(a.component);
                let angle = |m: JointMotionType| self.motion_kind(m) == DofKind::Rotation;
                let roles = [
                    (LINK_ROLES[0], a.values[0].as_str(), angle(a.motion_one)),
                    (LINK_ROLES[1], a.values[1].as_str(), angle(a.motion_two)),
                ];
                let params = self.assembly_parameters(index, &roles, events)?;
                self.assemblies.links.insert(
                    index,
                    MotionLinkRecord {
                        component: a.component,
                        name: format!("Motion Link {n}"),
                        joint_one: a.joint_one,
                        joint_two: a.joint_two,
                        motion_one: a.motion_one,
                        motion_two: a.motion_two,
                        params: [params[0], params[1]],
                        reversed: a.reversed,
                        offset: 0.0,
                    },
                );
                if !self.parametric() {
                    self.set_link_offset(index);
                }
                self.after_relation_added(index, None);
            }
            AssemblyOp::SetLinkData {
                index,
                motion_one,
                motion_two,
                values,
                reversed,
            } => {
                let l = self.assemblies.links.get_mut(index).ok_or_else(missing)?;
                l.motion_one = *motion_one;
                l.motion_two = *motion_two;
                l.reversed = *reversed;
                let params = l.params;
                let edits: Vec<(u64, crate::journal::ParamEdit)> = params
                    .iter()
                    .zip(values)
                    .map(|(p, e)| (*p, crate::journal::ParamEdit::Expression(e.clone())))
                    .collect();
                self.params
                    .modify(&edits)
                    .map_err(|e| crate::params::request_error(&e))?;
                for p in params {
                    self.edited.insert(crate::state::Node::Param(p));
                }
                self.write_through();
                if !self.parametric() {
                    self.set_link_offset(*index);
                }
                self.mark_assembly(*index);
            }
            AssemblyOp::AddTangent {
                component,
                face_one,
                tangent_faces,
            } => {
                let index =
                    self.new_assembly_index(AssemblyKind::TangentRelationship, *component, events)?;
                let n = self.next_relation_number(*component);
                self.assemblies.tangents.insert(
                    index,
                    TangentRecord {
                        component: *component,
                        name: format!("TangentRelationship{n}"),
                        face_one: face_one.clone(),
                        tangent_faces: tangent_faces.clone(),
                    },
                );
                self.mark_assembly(index);
            }
            AssemblyOp::SetTangent {
                index,
                face_one,
                tangent_faces,
            } => {
                let t = self
                    .assemblies
                    .tangents
                    .get_mut(index)
                    .ok_or_else(missing)?;
                t.face_one = face_one.clone();
                t.tangent_faces = tangent_faces.clone();
                self.mark_assembly(*index);
            }
            AssemblyOp::SetLightBulb(index, on) => {
                if let Some(r) = self.assemblies.origins.get_mut(index) {
                    r.light_bulb = *on;
                } else {
                    self.assemblies
                        .joints
                        .get_mut(index)
                        .ok_or_else(missing)?
                        .light_bulb = *on;
                }
                events.push(DesignEvent::DisplayChanged);
            }
            AssemblyOp::Rename(index, name) => {
                if self.assemblies.kind(*index).is_none() {
                    return Err(missing());
                }
                self.assemblies.rename(*index, name);
            }
            AssemblyOp::Delete(index) => {
                if self.assemblies.kind(*index).is_none() {
                    return Err(missing());
                }
                self.forget_assembly_params(*index, events);
                self.assemblies.forget(*index);
            }
            AssemblyOp::Constraint(c) => self.apply_constraint_op(c, events)?,
        }
        Ok(())
    }

    /// A new assembly object's index (its timeline entry in a parametric design).
    pub(crate) fn new_relation_index(
        &mut self,
        kind: AssemblyKind,
        component: u64,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<u64> {
        self.new_assembly_index(kind, component, events)
    }

    /// The next number of the component's shared relationship counter.
    pub(crate) fn relation_number(&mut self, component: u64) -> u64 {
        self.next_relation_number(component)
    }

    /// Computes a new relationship: marked in a parametric design, solved at once in a
    /// direct one.
    pub(crate) fn relation_added(&mut self, index: u64) {
        self.after_relation_added(index, None);
    }

    /// Recomputes a changed relationship: its entry in a parametric design, the whole
    /// assembly in a direct one.
    pub(crate) fn relation_changed(&mut self, index: u64) {
        if self.parametric() {
            self.mark_assembly(index);
        } else {
            self.solve_direct(None, None);
        }
    }

    /// Deletes an assembly object's model parameter.
    pub(crate) fn drop_assembly_parameter(&mut self, p: u64) {
        self.drop_model_parameter(p);
    }

    /// The occurrence path a side moves (see [`moving_path`]).
    pub(crate) fn moving_path_of(&self, path: &[u64]) -> Vec<u64> {
        moving_path(self, path)
    }

    /// The kind of a motion's degree of freedom.
    fn motion_kind(&self, m: JointMotionType) -> DofKind {
        match m {
            JointMotionType::CylindricalSlide
            | JointMotionType::PinSlotSlide
            | JointMotionType::PlanarSlideOne
            | JointMotionType::PlanarSlideTwo
            | JointMotionType::SliderSlide => DofKind::Translation,
            _ => DofKind::Rotation,
        }
    }

    /// Sets a direct design's link offset from the joints' current values.
    fn set_link_offset(&mut self, index: u64) {
        let Some(l) = self.assemblies.links.get(&index).cloned() else {
            return;
        };
        let (_, k1) = l.motion_one.slot();
        let (_, k2) = l.motion_two.slot();
        let a = self
            .joint_values(l.joint_one)
            .get(k1)
            .copied()
            .unwrap_or(0.0);
        let b = self
            .joint_values(l.joint_two.unwrap_or(l.joint_one))
            .get(k2)
            .copied()
            .unwrap_or(0.0);
        let v1 = self.params.value(l.params[0]).unwrap_or(1.0);
        let v2 = self.params.value(l.params[1]).unwrap_or(1.0);
        let ratio = if v2 == 0.0 { 0.0 } else { v1 / v2 };
        let sign = if l.reversed { -1.0 } else { 1.0 };
        if let Some(r) = self.assemblies.links.get_mut(&index) {
            r.offset = a - sign * ratio * b;
        }
    }

    /// Deletes the parameters a direct object owns.
    fn forget_assembly_params(&mut self, index: u64, events: &mut Vec<DesignEvent>) {
        for p in self.params.release_owner(index) {
            events.push(DesignEvent::ParameterDeleted {
                name: format!("#{p}"),
            });
        }
    }

    fn apply_add_joint(&mut self, a: &AddJoint, events: &mut Vec<DesignEvent>) -> DesignResult<()> {
        let kind = if a.as_built {
            AssemblyKind::AsBuiltJoint
        } else {
            AssemblyKind::Joint
        };
        let index = self.new_assembly_index(kind, a.component, events)?;
        let n = self.next_relation_number(a.component);
        let name = format!("{} {n}", a.motion.joint_type().word());
        let params = if a.as_built {
            Vec::new()
        } else {
            let roles: Vec<(&'static str, &str, bool)> = JOINT_ROLES
                .iter()
                .zip(&a.expressions)
                .map(|(r, e)| (*r, e.as_str(), is_angle_role(r)))
                .collect();
            self.assembly_parameters(index, &roles, events)?
        };
        self.assemblies.joints.insert(
            index,
            JointRecord {
                component: a.component,
                name,
                number: n,
                named: false,
                as_built: a.as_built,
                one: a.one.clone(),
                two: a.two.clone(),
                occurrence_one: a.occurrence_one.clone(),
                occurrence_two: a.occurrence_two.clone(),
                motion: a.motion.clone(),
                params,
                is_flipped: a.flipped,
                x_flipped: a.x_flipped,
                locked: false,
                light_bulb: true,
                dofs: vec![DofState::default(); a.motion.dofs().len()],
                frames: None,
            },
        );
        if a.as_built {
            self.capture_as_built_frames(index);
        }
        self.after_relation_added(index, Some(index));
        Ok(())
    }

    /// Fixes an as-built joint's side frames at the occurrences' current placements: the
    /// geometry's frame seen from each occurrence, or for a rigid joint without geometry
    /// occurrence two's placement seen from occurrence one, and identity.
    fn capture_as_built_frames(&mut self, index: u64) {
        let Some(j) = self.assemblies.joints.get(&index).cloned() else {
            return;
        };
        let world = |s: &Self, p: &[u64]| -> Transform {
            if p.is_empty() {
                IDENTITY
            } else {
                s.path_transform(p).unwrap_or(IDENTITY)
            }
        };
        let w1 = world(self, &j.occurrence_one);
        let w2 = world(self, &j.occurrence_two);
        let frames = match j.one.as_ref().and_then(|s| self.side_world_frame(s)) {
            Some((ctx, local)) => {
                let geometry = matrix::multiply(&world(self, &ctx), &local);
                let inv1 = matrix::inverse(&w1).unwrap_or(IDENTITY);
                let inv2 = matrix::inverse(&w2).unwrap_or(IDENTITY);
                (
                    matrix::multiply(&inv1, &geometry),
                    matrix::multiply(&inv2, &geometry),
                )
            }
            None => (
                matrix::multiply(&matrix::inverse(&w1).unwrap_or(IDENTITY), &w2),
                IDENTITY,
            ),
        };
        if let Some(r) = self.assemblies.joints.get_mut(&index) {
            r.frames = Some(frames);
        }
    }

    /// After a relation is created: a parametric design computes it with the next
    /// recompute; a direct design solves at once.
    fn after_relation_added(&mut self, index: u64, new_joint: Option<u64>) {
        if self.parametric() {
            self.mark_assembly(index);
        } else {
            self.solve_direct(new_joint, None);
        }
    }

    /// Marks an assembly entry for computing (parametric designs).
    fn mark_assembly(&mut self, index: u64) {
        if self.parametric() && self.entry(index).is_some() {
            self.edited.insert(crate::state::Node::Entry(index));
        }
    }

    /// Re-solves after a lock change: a parametric design solves the current assembly
    /// into pending moves, a direct one into the model.
    fn resolve_after_change(&mut self) {
        if self.parametric() {
            let relations = self.live_relations(self.marker);
            let mut statuses = Vec::new();
            let (state, solved) = self.run_solve(&relations, None, None, &mut statuses);
            if state != SolveState::Failed {
                self.write_solution(&solved, true);
            }
        } else {
            self.solve_direct(None, None);
        }
    }

    /// Drives a degree of freedom: the value is held while the rest of the assembly
    /// follows. A drive the solve cannot carry out, or one that would leave a value
    /// outside its enabled limits, changes nothing.
    fn apply_drive(&mut self, joint: u64, dof: usize, value: f64) {
        if self.parametric() {
            let relations = self.live_relations(self.marker);
            let mut statuses = Vec::new();
            let (state, solved) =
                self.run_solve(&relations, None, Some((joint, dof, value)), &mut statuses);
            if state != SolveState::Failed
                && self.drive_within_limits(&solved, Some((joint, dof, value)))
            {
                self.write_solution(&solved, true);
            }
        } else {
            self.solve_direct(None, Some((joint, dof, value)));
        }
    }

    /// Recomputes the assembly entries whose inputs changed since their last compute, in
    /// timeline order, after the other entries computed.
    pub(crate) fn refresh_assemblies(&mut self, events: &mut Vec<DesignEvent>) {
        if !self.parametric() {
            return;
        }
        let order: Vec<(usize, u64)> = self
            .entries
            .iter()
            .enumerate()
            .filter(|(p, e)| {
                *p < self.marker && !e.suppressed && matches!(e.data, EntryData::Assembly { .. })
            })
            .map(|(p, e)| (p, e.index))
            .collect();
        for (pos, index) in order {
            let signature = self.assembly_signature(index, pos);
            let edited = self.edited.contains(&crate::state::Node::Entry(index));
            if !edited && self.assemblies.signatures.get(&index) == Some(&signature) {
                continue;
            }
            let statuses = self.compute_assembly(index);
            // The signature is taken again: computing the entry may refresh its frames.
            let signature = self.assembly_signature(index, pos);
            self.assemblies.signatures.insert(index, signature);
            let values = self.entry_parameters(index);
            let r = self.results.entry(index).or_default();
            r.statuses = statuses;
            r.values = values;
            r.computations += 1;
            self.edited.remove(&crate::state::Node::Entry(index));
            events.push(DesignEvent::EntryComputed {
                entry: self.entry_key(index),
                health: self.entry_health(index),
            });
        }
    }

    /// A digest of what an assembly entry's compute reads: the live relations before it,
    /// their definitions and values, and the placements and grounding of the occurrences.
    fn assembly_signature(&self, index: u64, pos: usize) -> u64 {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        let mut text = String::new();
        let mut relations = self.live_relations(pos);
        relations.push(index);
        for r in &relations {
            text.push_str(&format!("{r}:"));
            if let Some(j) = self.assemblies.joints.get(r) {
                text.push_str(&format!(
                    "{:?}{:?}{:?}{:?}",
                    j.one, j.two, j.motion, j.locked
                ));
                text.push_str(&format!("{:?}{:?}", j.is_flipped, j.x_flipped));
            }
            if let Some(o) = self.assemblies.origins.get(r) {
                text.push_str(&format!(
                    "{:?}{:?}{:?}{:?}",
                    o.geometry, o.is_flipped, o.x_axis, o.z_axis
                ));
            }
            if let Some(g) = self.assemblies.rigid_groups.get(r) {
                text.push_str(&format!("{:?}{}", g.occurrences, g.include_children));
            }
            if let Some(l) = self.assemblies.links.get(r) {
                text.push_str(&format!(
                    "{:?}{:?}{}",
                    l.motion_one, l.motion_two, l.reversed
                ));
            }
            for p in self.params.owned_by(*r) {
                text.push_str(&format!("{:?}", self.params.value(p)));
            }
        }
        // The placements and grounding the timeline gives before the entry.
        let before: BTreeSet<u64> = self.occurrences.keys().copied().collect();
        for o in before {
            let x = &self.occurrences[&o];
            text.push_str(&format!(
                "{o}{:?}{}{}",
                x.base, x.grounded, x.ground_to_parent
            ));
        }
        for e in self.entries.iter().take(pos) {
            if e.suppressed {
                continue;
            }
            match &e.data {
                EntryData::Snapshot {
                    captured, paths, ..
                } => {
                    text.push_str(&format!("{captured:?}{paths:?}"));
                }
                EntryData::Ground {
                    occurrence,
                    grounded,
                    ..
                } => {
                    text.push_str(&format!("g{occurrence}{grounded}"));
                }
                EntryData::Assembly { .. } => {
                    if let Some(s) = self.assemblies.solved.get(&e.index) {
                        text.push_str(&format!("{:?}{:?}{:?}", s.captured, s.paths, s.values));
                    }
                }
                _ => {}
            }
        }
        text.hash(&mut h);
        h.finish()
    }

    /// Forgets the captured joint values of a snapshot, and captures the pending ones
    /// into a new snapshot.
    pub(crate) fn capture_pending_values(&mut self, snapshot: u64) {
        let values: Vec<(u64, Vec<f64>)> = std::mem::take(&mut self.assemblies.pending_values)
            .into_iter()
            .collect();
        if !values.is_empty() {
            self.assemblies.captured_values.insert(snapshot, values);
        }
    }
}
