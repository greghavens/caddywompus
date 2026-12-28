//! Kinematic model and linear solver of the machine simulation.
//!
//! The model is the `.mch` part tree. Every part's transform from the base is its parent's
//! transform from the base, then the parent's attach frame (identity when it has none), then
//! the part's own axis motion: a linear part translates by (value − value as modelled) along
//! its normalized direction, a rotary part turns by (value − value as modelled) degrees about
//! the line through its axis point along its normalized direction. The head frame is the head
//! part's transform from the base followed by its own attach frame, and likewise the table
//! frame; either is the identity when the controller names no such part. The tool tip in
//! table coordinates is the inverse table frame applied to the head frame applied to the
//! origin of the tool reference frame.
//!
//! Axis values are held per part: lengths in the machine's length unit, rotary values in
//! degrees. The machine starts at home (the controller's per-part home, else the part's home,
//! else 0). The post's axis ordering maps value slots to parts by part id; an unknown id empties
//! the ordering. A whole-pose move is refused unless it has exactly one value per ordering
//! slot.
//!
//! The solver flavour comes from the number of linear driven, secondary and manual axes on the
//! head-to-base and table-to-base chains: two make a lathe solver, three or more the three-axis
//! solver, fewer no solver at all. The solve drives ordering slots 0..2 (0..1 on a lathe) and
//! holds every other slot at its current value. With those slots at zero the tip is recorded,
//! then with each slot at one in turn; the differences are the columns of the Jacobian, whose
//! inverse is applied to (target − tip at zero). A lathe takes the normalized cross product of
//! its two columns as the third column and keeps the first two results; the third is the
//! distance out of the lathe plane. The machine keeps the solved values, then the solve fails
//! only when one of the kept values is not finite.

use super::mch::{MachineDefinition, Part, PartType};
use super::overtravel::AxisLimit;
use super::range::{Actuator, Range};
use crate::sim::Frame;

/// Solver flavour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolverKind {
    /// Three linear axes (any further linear axes are held).
    ThreeLinear,
    /// Two linear axes (lathe).
    TwoLinear,
}

/// Why building or running the solver failed.
#[derive(Clone, Debug, PartialEq)]
pub enum SolveError {
    /// The controller names a head or table part id that the part tree does not contain.
    MissingPart(String),
    /// The controller's head part id names a part with no head below it.
    NoHead(String),
    /// A solved linear value is not finite.
    NotFinite,
}

impl std::fmt::Display for SolveError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SolveError::MissingPart(id) => {
                write!(f, "the machine has no part with the id '{id}'")
            }
            SolveError::NoHead(id) => write!(f, "no head part is found at or below '{id}'"),
            SolveError::NotFinite => {
                f.write_str("the solver failed: the linear axes cannot reach the position")
            }
        }
    }
}

/// A rigid transform `p ↦ r·p + t` (`r` by rows).
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct Rigid {
    /// Rotation rows.
    pub r: [[f64; 3]; 3],
    /// Translation.
    pub t: [f64; 3],
}

impl Rigid {
    /// The identity.
    pub const IDENTITY: Rigid = Rigid {
        r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: [0.0; 3],
    };

    /// The transform taking frame-local coordinates to the frame's parent coordinates.
    #[must_use]
    pub fn from_frame(f: &Frame) -> Rigid {
        let (x, y, z) = (f.x, f.y(), f.z);
        Rigid {
            r: [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]],
            t: f.origin,
        }
    }

    /// A translation.
    #[must_use]
    pub fn translation(t: [f64; 3]) -> Rigid {
        Rigid {
            t,
            ..Rigid::IDENTITY
        }
    }

    /// A turn by `angle` radians about the line through `point` along the unit `axis`.
    #[must_use]
    pub fn rotation_about(point: [f64; 3], axis: [f64; 3], angle: f64) -> Rigid {
        let (s, c) = angle.sin_cos();
        let k = 1.0 - c;
        let [x, y, z] = axis;
        let r = [
            [c + x * x * k, x * y * k - z * s, x * z * k + y * s],
            [y * x * k + z * s, c + y * y * k, y * z * k - x * s],
            [z * x * k - y * s, z * y * k + x * s, c + z * z * k],
        ];
        let rp = mul(&r, point);
        Rigid {
            r,
            t: sub(point, rp),
        }
    }

    /// Applies the transform to a point.
    #[must_use]
    pub fn apply(&self, p: [f64; 3]) -> [f64; 3] {
        add(mul(&self.r, p), self.t)
    }

    /// Applies the rotation only (to a direction).
    #[must_use]
    pub fn apply_vector(&self, v: [f64; 3]) -> [f64; 3] {
        mul(&self.r, v)
    }

    /// `self ∘ other`: `other` first.
    #[must_use]
    pub fn then_inner(&self, other: &Rigid) -> Rigid {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = (0..3).map(|k| self.r[i][k] * other.r[k][j]).sum();
            }
        }
        Rigid {
            r,
            t: self.apply(other.t),
        }
    }

    /// The inverse transform.
    #[must_use]
    pub fn inverse(&self) -> Rigid {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = self.r[j][i];
            }
        }
        let t = mul(&r, self.t);
        Rigid {
            r,
            t: [-t[0], -t[1], -t[2]],
        }
    }
}

fn mul(r: &[[f64; 3]; 3], p: [f64; 3]) -> [f64; 3] {
    [
        r[0][0] * p[0] + r[0][1] * p[1] + r[0][2] * p[2],
        r[1][0] * p[0] + r[1][1] * p[1] + r[1][2] * p[2],
        r[2][0] * p[0] + r[2][1] * p[1] + r[2][2] * p[2],
    ]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn unit(a: [f64; 3]) -> [f64; 3] {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    [a[0] / l, a[1] / l, a[2] / l]
}

/// The motion an axis part adds.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Motion {
    Fixed,
    Linear([f64; 3]),
    Rotary { point: [f64; 3], axis: [f64; 3] },
}

/// Sort priority of a part: linear driven 0, linear secondary 1, linear manual 2, rotary
/// driven 3, rotary secondary 4, rotary manual 5, linear ancillary 6, rotary ancillary 7,
/// linear subordinate 8, rotary subordinate 9, linear link 10, rotary link 11, any other axis
/// 12, a part without an axis 13.
#[must_use]
pub fn sort_priority(kind: PartType, control: Option<&str>) -> u8 {
    let rotary = match kind {
        PartType::Linear => 0,
        PartType::Rotary => 1,
        _ => return 13,
    };
    let base = match control {
        Some("driven") => 0,
        Some("secondary") => 2,
        Some("manual") => 4,
        Some("ancillary") => 6,
        Some("subordinate") => 8,
        Some("link") => 10,
        _ => return 12,
    };
    // The first three linear controls come before the rotaries of the same controls.
    if base < 6 {
        base / 2 + 3 * rotary
    } else {
        base + rotary
    }
}

#[derive(Clone, Debug)]
struct ModelPart {
    id: String,
    name: String,
    parent: Option<usize>,
    motion: Motion,
    priority: u8,
    modelled: f64,
    home: f64,
    range: Option<(f64, f64)>,
    attach: Option<Rigid>,
    has_spindle: bool,
}

/// The machine model with its current pose and the linear solver.
#[derive(Clone, Debug)]
pub struct MachineSolver {
    parts: Vec<ModelPart>,
    head: Option<usize>,
    table: Option<usize>,
    kind: SolverKind,
    values: Vec<f64>,
    ordering: Vec<usize>,
    ordering_names: Vec<String>,
    tool_tip: [f64; 3],
}

/// Result of a successful solve.
#[derive(Clone, Debug, PartialEq)]
pub struct Solved {
    /// The full pose in ordering order.
    pub values: Vec<f64>,
    /// Lathe: the target's distance out of the lathe plane; 0 for the three-axis solver.
    pub distance: f64,
}

impl MachineSolver {
    /// Builds the model of `definition` with the named controller configuration (else
    /// `default`, else the first one) and its solver; `Ok(None)` when the head and table chains
    /// carry fewer than two linear driven, secondary or manual axes.
    ///
    /// # Errors
    /// The controller names a head or table part id that is not in the part tree, or a head id
    /// with no head part at or below it.
    pub fn new(
        definition: &MachineDefinition,
        controller: Option<&str>,
    ) -> Result<Option<MachineSolver>, SolveError> {
        let ctrl = controller
            .and_then(|c| definition.controllers.get(c))
            .or_else(|| definition.controllers.get("default"))
            .or_else(|| definition.controllers.values().next());
        let mut parts = Vec::new();
        let mut kinds = Vec::new();
        fn walk(
            p: &Part,
            parent: Option<usize>,
            out: &mut Vec<ModelPart>,
            kinds: &mut Vec<PartType>,
        ) {
            let motion = match p.kind {
                PartType::Linear => Motion::Linear(unit(p.direction.unwrap_or([0.0; 3]))),
                PartType::Rotary => {
                    let (point, dir) = p.axis_of_rotation.unwrap_or(([0.0; 3], [0.0; 3]));
                    Motion::Rotary {
                        point,
                        axis: unit(dir),
                    }
                }
                _ => Motion::Fixed,
            };
            out.push(ModelPart {
                id: p.id.clone(),
                name: p.name.clone(),
                parent,
                motion,
                priority: sort_priority(p.kind, p.control.as_deref()),
                modelled: p.value_as_modelled,
                home: p.home.unwrap_or(0.0),
                range: p.min.zip(p.max),
                attach: p.attach_frame.as_ref().map(Rigid::from_frame),
                has_spindle: p.spindle.is_some(),
            });
            kinds.push(p.kind);
            let me = out.len() - 1;
            for c in &p.children {
                walk(c, Some(me), out, kinds);
            }
        }
        for p in &definition.parts {
            walk(p, None, &mut parts, &mut kinds);
        }
        let find = |id: &str| {
            parts
                .iter()
                .position(|p| p.id == id)
                .ok_or_else(|| SolveError::MissingPart(id.to_string()))
        };
        // The head is the first head part found from the named part down; the table is exactly
        // the named part.
        let head = match ctrl.and_then(|c| c.head_info_part_id.as_deref()) {
            Some(id) => {
                let start = find(id)?;
                let below = |i: usize| {
                    let mut j = Some(i);
                    while let Some(k) = j {
                        if k == start {
                            return true;
                        }
                        j = parts[k].parent;
                    }
                    false
                };
                Some(
                    (start..parts.len())
                        .find(|&i| kinds[i] == PartType::Head && below(i))
                        .ok_or_else(|| SolveError::NoHead(id.to_string()))?,
                )
            }
            None => None,
        };
        let table = match ctrl.and_then(|c| c.table_part_id.as_deref()) {
            Some(id) => Some(find(id)?),
            None => None,
        };
        if let Some(c) = ctrl {
            for p in &mut parts {
                if let Some(h) = c.parts.get(&p.id).and_then(|cp| cp.home) {
                    p.home = h;
                }
            }
        }
        let chain_count = |end: Option<usize>| {
            let mut n = 0;
            let mut j = end;
            while let Some(k) = j {
                if parts[k].priority < 3 {
                    n += 1;
                }
                j = parts[k].parent;
            }
            n
        };
        let kind = match chain_count(head) + chain_count(table) {
            0 | 1 => return Ok(None),
            2 => SolverKind::TwoLinear,
            _ => SolverKind::ThreeLinear,
        };
        let values = parts
            .iter()
            .map(|p| {
                if p.motion == Motion::Fixed {
                    0.0
                } else {
                    p.home
                }
            })
            .collect();
        Ok(Some(MachineSolver {
            parts,
            head,
            table,
            kind,
            values,
            ordering: Vec::new(),
            ordering_names: Vec::new(),
            tool_tip: [0.0; 3],
        }))
    }

    /// The solver flavour.
    #[must_use]
    pub fn kind(&self) -> SolverKind {
        self.kind
    }

    /// Number of solved slots.
    fn solved_slots(&self) -> usize {
        match self.kind {
            SolverKind::ThreeLinear => 3,
            SolverKind::TwoLinear => 2,
        }
    }

    /// Applies the post's axis ordering ((name, part id) pairs); an unknown part id empties
    /// the ordering.
    pub fn set_ordering(&mut self, ordering: &[(String, String)]) {
        let slots: Option<Vec<usize>> = ordering
            .iter()
            .map(|(_, id)| self.parts.iter().position(|p| &p.id == id))
            .collect();
        self.ordering_names = if slots.is_some() {
            ordering.iter().map(|(n, _)| n.clone()).collect()
        } else {
            Vec::new()
        };
        self.ordering = slots.unwrap_or_default();
    }

    /// Ordering slot of an axis name as the post's ordering names it.
    #[must_use]
    pub fn slot_of_name(&self, name: &str) -> Option<usize> {
        self.ordering_names.iter().position(|n| n == name)
    }

    /// The value of every part (a whole machine pose, ordering aside).
    #[must_use]
    pub fn part_values(&self) -> Vec<f64> {
        self.values.clone()
    }

    /// Restores a whole machine pose taken by [`MachineSolver::part_values`]; ignored when its
    /// length does not match.
    pub fn set_part_values(&mut self, values: &[f64]) {
        if values.len() == self.values.len() {
            self.values.copy_from_slice(values);
        }
    }

    /// Number of ordering slots the solver drives.
    #[must_use]
    pub fn solved_slot_count(&self) -> usize {
        self.solved_slots()
    }

    /// True when the leading ordering slots the solver drives are all linear axes.
    #[must_use]
    pub fn is_compatible(&self) -> bool {
        let n = self.solved_slots();
        self.ordering.len() >= n
            && self.ordering[..n]
                .iter()
                .all(|&i| matches!(self.parts[i].motion, Motion::Linear(_)))
    }

    /// Moves to a whole pose in ordering order; refused (false) unless the count matches.
    pub fn move_to(&mut self, values: &[f64]) -> bool {
        if values.len() != self.ordering.len() {
            return false;
        }
        for (&i, v) in self.ordering.iter().zip(values) {
            self.values[i] = *v;
        }
        true
    }

    /// The current pose in ordering order.
    #[must_use]
    pub fn axis_values(&self) -> Vec<f64> {
        self.ordering.iter().map(|&i| self.values[i]).collect()
    }

    /// Limits of each ordered axis (non-range without both limits).
    #[must_use]
    pub fn limits(&self) -> Vec<AxisLimit> {
        self.ordering
            .iter()
            .map(|&i| {
                let p = &self.parts[i];
                let actuator = match p.motion {
                    Motion::Rotary { .. } => Actuator::Rotational,
                    _ => Actuator::Linear,
                };
                AxisLimit {
                    name: p.name.clone(),
                    part_id: p.id.clone(),
                    range: p
                        .range
                        .map_or_else(Range::default, |(a, b)| Range::new(a, b, actuator)),
                }
            })
            .collect()
    }

    /// Limits of the slots the solver drives.
    #[must_use]
    pub fn solved_limits(&self) -> Vec<AxisLimit> {
        let mut l = self.limits();
        l.truncate(self.solved_slots());
        l
    }

    /// Sets the tool tip (origin of the tool reference frame, in the head frame).
    pub fn set_tool_tip(&mut self, tip: [f64; 3]) {
        self.tool_tip = tip;
    }

    fn base_to_part(&self, i: usize) -> Rigid {
        let p = &self.parts[i];
        let outer = match p.parent {
            Some(q) => {
                let fb = self.base_to_part(q);
                match &self.parts[q].attach {
                    Some(a) => fb.then_inner(a),
                    None => fb,
                }
            }
            None => Rigid::IDENTITY,
        };
        let d = self.values[i] - p.modelled;
        let own = match p.motion {
            Motion::Fixed => return outer,
            Motion::Linear(u) => Rigid::translation([u[0] * d, u[1] * d, u[2] * d]),
            Motion::Rotary { point, axis } => {
                Rigid::rotation_about(point, axis, d * std::f64::consts::PI / 180.0)
            }
        };
        outer.then_inner(&own)
    }

    fn frame_of(&self, part: Option<usize>) -> Rigid {
        match part {
            Some(i) => {
                let fb = self.base_to_part(i);
                match &self.parts[i].attach {
                    Some(a) => fb.then_inner(a),
                    None => fb,
                }
            }
            None => Rigid::IDENTITY,
        }
    }

    /// The part id of the table's spindle axis. Walking up from the table part, the table
    /// or a non-axis part on the way must define a spindle; the first axis part reached decides:
    /// it must be rotary, and its axis (in machine coordinates at the current pose) parallel to
    /// the z axis of the table's attach frame (|dot| > 0.999999999). `None` otherwise.
    #[must_use]
    pub fn table_spindle_part_id(&self) -> Option<String> {
        let table = self.table?;
        let mut seen = false;
        let mut j = Some(table);
        while let Some(k) = j {
            let p = &self.parts[k];
            match p.motion {
                Motion::Fixed => {
                    seen |= p.has_spindle;
                    j = p.parent;
                }
                Motion::Linear(_) => return None,
                Motion::Rotary { axis, .. } => {
                    if !seen {
                        return None;
                    }
                    let dir = self.base_to_part(k).apply_vector(axis);
                    let z = self.frame_of(Some(table)).apply_vector([0.0, 0.0, 1.0]);
                    let dot = dir[0] * z[0] + dir[1] * z[1] + dir[2] * z[2];
                    if dot.abs() <= 0.999_999_999 {
                        return None;
                    }
                    return Some(p.id.clone());
                }
            }
        }
        None
    }

    /// Head frame expressed in table coordinates.
    #[must_use]
    pub fn head_in_table(&self) -> Rigid {
        self.frame_of(self.table)
            .inverse()
            .then_inner(&self.frame_of(self.head))
    }

    /// The tool tip in table coordinates at the current pose.
    #[must_use]
    pub fn tool_tip_in_table(&self) -> [f64; 3] {
        self.head_in_table().apply(self.tool_tip)
    }

    /// The tool axis (the head's z axis) in table coordinates at the current pose.
    #[must_use]
    pub fn tool_axis_in_table(&self) -> [f64; 3] {
        self.head_in_table().apply_vector([0.0, 0.0, 1.0])
    }

    fn set_slot(&mut self, slot: usize, v: f64) {
        if let Some(&i) = self.ordering.get(slot) {
            self.values[i] = v;
        }
    }

    /// Solves the driven ordering slots so the tool tip reaches `target` (table
    /// coordinates), holding every other slot. The machine keeps the solved values even when
    /// they are not finite.
    ///
    /// # Errors
    /// [`SolveError::NotFinite`] when a kept value is NaN or infinite.
    pub fn solve(&mut self, target: [f64; 3]) -> Result<Solved, SolveError> {
        let n = self.solved_slots();
        for s in 0..n {
            self.set_slot(s, 0.0);
        }
        let p0 = self.tool_tip_in_table();
        let mut cols = [[0.0; 3]; 3];
        for (s, col) in cols.iter_mut().enumerate().take(n) {
            self.set_slot(s, 1.0);
            *col = sub(self.tool_tip_in_table(), p0);
            self.set_slot(s, 0.0);
        }
        if n == 2 {
            let c = cross(cols[0], cols[1]);
            let l = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt();
            cols[2] = if l > 0.0 {
                [c[0] / l, c[1] / l, c[2] / l]
            } else {
                c
            };
        }
        let x = apply_inverse(cols, sub(target, p0));
        for (s, v) in x.iter().enumerate().take(n) {
            self.set_slot(s, *v);
        }
        if x[..n].iter().any(|v| !v.is_finite()) {
            return Err(SolveError::NotFinite);
        }
        Ok(Solved {
            values: self.axis_values(),
            distance: if n == 2 { x[2] } else { 0.0 },
        })
    }
}

/// Applies the inverse of the matrix with columns `c` to `b`: the determinant is taken once,
/// its reciprocal scales the adjugate, and the first result sums its terms in y, x, z order.
fn apply_inverse(c: [[f64; 3]; 3], b: [f64; 3]) -> [f64; 3] {
    // m[i][j] = column j, row i.
    let m = |i: usize, j: usize| c[j][i];
    let det = 0.0 + m(0, 0) * (m(1, 1) * m(2, 2) - m(1, 2) * m(2, 1))
        - m(0, 1) * (m(1, 0) * m(2, 2) - m(1, 2) * m(2, 0))
        + m(0, 2) * (m(1, 0) * m(2, 1) - m(1, 1) * m(2, 0));
    let k = 1.0 / det;
    let inv = [
        [
            (m(1, 1) * m(2, 2) - m(1, 2) * m(2, 1)) * k,
            (m(0, 2) * m(2, 1) - m(0, 1) * m(2, 2)) * k,
            (m(0, 1) * m(1, 2) - m(0, 2) * m(1, 1)) * k,
        ],
        [
            (m(1, 2) * m(2, 0) - m(1, 0) * m(2, 2)) * k,
            (m(0, 0) * m(2, 2) - m(0, 2) * m(2, 0)) * k,
            (m(0, 2) * m(1, 0) - m(0, 0) * m(1, 2)) * k,
        ],
        [
            (m(1, 0) * m(2, 1) - m(1, 1) * m(2, 0)) * k,
            (m(0, 1) * m(2, 0) - m(0, 0) * m(2, 1)) * k,
            (m(0, 0) * m(1, 1) - m(0, 1) * m(1, 0)) * k,
        ],
    ];
    [
        inv[0][1] * b[1] + inv[0][0] * b[0] + inv[0][2] * b[2],
        inv[1][0] * b[0] + inv[1][1] * b[1] + inv[1][2] * b[2],
        inv[2][0] * b[0] + inv[2][1] * b[1] + inv[2][2] * b[2],
    ]
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A trunnion machine: X carries Y, Y carries A, A carries C and the table; Z carries the
    /// head. The controller names the head and the table.
    pub(crate) const TRUNNION: &str = r#"{
      "general": {"vendor": "Acme", "model": "T5", "capabilities": ["milling"]},
      "kinematics": {"default": {
        "units": {"length": "mm", "angle": "degrees"},
        "parts": [{"id": "base", "type": "static", "parts": [
          {"id": "x", "type": "linear", "name": "X", "control": "driven", "direction": [2,0,0], "min": -300, "max": 300, "parts": [
            {"id": "y", "type": "linear", "name": "Y", "control": "driven", "direction": [0,1,0], "min": -200, "max": 200, "parts": [
              {"id": "a", "type": "rotary", "name": "A", "control": "driven", "axis_of_rotation": {"point": [0,0,0], "direction": [-1,0,0]}, "min": -120, "max": 120, "parts": [
                {"id": "c", "type": "rotary", "name": "C", "control": "driven", "axis_of_rotation": {"point": [10,0,0], "direction": [0,0,-1]}, "parts": [
                  {"id": "table", "type": "table"}]}]}]}]},
          {"id": "z", "type": "linear", "name": "Z", "control": "driven", "direction": [0,0,1], "min": -400, "max": 0, "home": -5, "parts": [
            {"id": "head", "type": "head"}]}]}]
      }},
      "controller": {"default": {"head_info_part_id": "z", "table_part_id": "table", "parts": {"z": {"home": -10}}}}
    }"#;

    fn ordering(names: &[(&str, &str)]) -> Vec<(String, String)> {
        names
            .iter()
            .map(|(n, i)| (n.to_string(), i.to_string()))
            .collect()
    }

    pub(crate) fn trunnion() -> MachineSolver {
        let d = MachineDefinition::from_json_text(TRUNNION).unwrap();
        let mut s = MachineSolver::new(&d, None).unwrap().unwrap();
        s.set_ordering(&ordering(&[
            ("X", "x"),
            ("Y", "y"),
            ("Z", "z"),
            ("A", "a"),
            ("C", "c"),
        ]));
        s
    }

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
    }

    #[test]
    fn table_spindle_axis_is_the_first_parallel_rotary_above_a_spindle() {
        let spindle = r#"{"id": "table", "type": "table", "spindle": {"min_speed": 0, "max_speed": 2000, "peak_torque_speed": 500}}"#;
        let with = TRUNNION.replace(r#"{"id": "table", "type": "table"}"#, spindle);
        let solver = |t: &str| {
            let d = MachineDefinition::from_json_text(t).unwrap();
            MachineSolver::new(&d, None).unwrap().unwrap()
        };
        assert_eq!(solver(&with).table_spindle_part_id().as_deref(), Some("c"));
        // No spindle on the table or a static part below the axis.
        assert_eq!(solver(TRUNNION).table_spindle_part_id(), None);
        // The first axis above the table decides: a C across the table z axis is no spindle.
        let across = with.replace(
            r#""point": [10,0,0], "direction": [0,0,-1]"#,
            r#""point": [10,0,0], "direction": [0,1,0]"#,
        );
        assert_eq!(solver(&across).table_spindle_part_id(), None);
    }

    #[test]
    fn priorities_follow_the_control_table() {
        let l = |c| sort_priority(PartType::Linear, Some(c));
        let r = |c| sort_priority(PartType::Rotary, Some(c));
        assert_eq!(
            [
                l("driven"),
                l("secondary"),
                l("manual"),
                r("driven"),
                r("secondary")
            ],
            [0, 1, 2, 3, 4]
        );
        assert_eq!([r("manual"), l("ancillary"), r("ancillary")], [5, 6, 7]);
        assert_eq!(
            [l("subordinate"), r("subordinate"), l("link"), r("link")],
            [8, 9, 10, 11]
        );
        assert_eq!(sort_priority(PartType::Linear, Some("other")), 12);
        assert_eq!(sort_priority(PartType::Head, None), 13);
    }

    #[test]
    fn starts_at_home_with_the_controller_override() {
        let s = trunnion();
        assert_eq!(s.kind(), SolverKind::ThreeLinear);
        assert_eq!(s.axis_values(), vec![0.0, 0.0, -10.0, 0.0, 0.0]);
        assert!(s.is_compatible());
    }

    #[test]
    fn three_axis_solve_through_the_table_chain() {
        let mut s = trunnion();
        // Table linear axes move the part: X +1 moves the tip by −1 in table coordinates.
        assert!(s.move_to(&[1.0, 0.0, 0.0, 0.0, 0.0]));
        assert!(close(s.tool_tip_in_table(), [-1.0, 0.0, 0.0]));
        let r = s.solve([1.0, 2.0, -3.0]).unwrap();
        assert!(close(
            [r.values[0], r.values[1], r.values[2]],
            [-1.0, -2.0, -3.0]
        ));
        assert!(close(s.tool_tip_in_table(), [1.0, 2.0, -3.0]));
        assert_eq!(r.distance, 0.0);
        // The rotaries are held at the current pose: C at 90 degrees about x = 10.
        assert!(s.move_to(&[0.0, 0.0, 0.0, 0.0, 90.0]));
        let r = s.solve([0.0, 0.0, 0.0]).unwrap();
        assert_eq!(r.values[4], 90.0);
        assert!(close(s.tool_tip_in_table(), [0.0, 0.0, 0.0]));
        // The tool axis turns with A.
        assert!(s.move_to(&[0.0, 0.0, 0.0, 90.0, 0.0]));
        let a = s.tool_axis_in_table();
        assert!(close(a, [0.0, -1.0, 0.0]) || close(a, [0.0, 1.0, 0.0]));
    }

    #[test]
    fn interleaved_chain_order_matters() {
        let mut s = trunnion();
        // Y rides on X but A rides on Y: turning A with Y moved differs from Y applied after A.
        assert!(s.move_to(&[0.0, 5.0, 0.0, 90.0, 0.0]));
        let tip = s.tool_tip_in_table();
        // Part coordinates: inverse(Y then A) on the tool at the origin (Z is at 0).
        let expect = Rigid::rotation_about([0.0; 3], [-1.0, 0.0, 0.0], std::f64::consts::FRAC_PI_2)
            .inverse()
            .apply([0.0, -5.0, 0.0]);
        assert!(close(tip, expect));
    }

    #[test]
    fn modelled_value_and_unit_direction() {
        let text = TRUNNION.replace(
            "\"name\": \"A\", ",
            "\"name\": \"A\", \"value_as_modelled\": 90, ",
        );
        let d = MachineDefinition::from_json_text(&text).unwrap();
        let mut s = MachineSolver::new(&d, None).unwrap().unwrap();
        s.set_ordering(&ordering(&[
            ("X", "x"),
            ("Y", "y"),
            ("Z", "z"),
            ("A", "a"),
            ("C", "c"),
        ]));
        // A at its modelled value does not turn; X (direction length 2) moves one unit per unit.
        assert!(s.move_to(&[3.0, 0.0, 0.0, 90.0, 0.0]));
        assert!(close(s.tool_tip_in_table(), [-3.0, 0.0, 0.0]));
    }

    #[test]
    fn missing_rotaries_are_refused_and_failures_keep_the_values() {
        let mut s = trunnion();
        assert!(s.move_to(&[0.0, 0.0, 0.0, 0.0, 30.0]));
        // A short pose is refused: C stays at 30.
        assert!(!s.move_to(&[1.0, 2.0, 3.0]));
        assert_eq!(s.axis_values()[4], 30.0);
        let r = s.solve([f64::NAN, 0.0, 0.0]);
        assert_eq!(r.unwrap_err(), SolveError::NotFinite);
        assert!(s.axis_values()[0].is_nan());
        assert_eq!(s.axis_values()[4], 30.0);
    }

    #[test]
    fn ordering_rules() {
        let mut s = trunnion();
        // An unknown part id empties the ordering; a solve then fails as singular.
        s.set_ordering(&ordering(&[("X", "x"), ("Q", "nope")]));
        assert!(s.axis_values().is_empty());
        assert!(!s.is_compatible());
        assert_eq!(s.solve([1.0, 0.0, 0.0]).unwrap_err(), SolveError::NotFinite);
        // Leading rotaries are still driven as if linear, in degrees.
        s.set_ordering(&ordering(&[
            ("C", "c"),
            ("A", "a"),
            ("Z", "z"),
            ("X", "x"),
            ("Y", "y"),
        ]));
        assert!(!s.is_compatible());
        assert_eq!(s.slot_of_name("Z"), Some(2));
        assert_eq!(s.slot_of_name("W"), None);
        // Names are the ones the post's ordering gives, not the machine part names.
        s.set_ordering(&ordering(&[("U", "x"), ("V", "y")]));
        assert_eq!(s.slot_of_name("V"), Some(1));
        assert_eq!(s.slot_of_name("Y"), None);
        // Whole poses round-trip.
        let pose = s.part_values();
        assert!(s.move_to(&[4.0, 5.0]));
        s.set_part_values(&pose);
        assert_eq!(s.axis_values(), vec![0.0, 0.0]);
    }

    #[test]
    fn solver_choice_counts_primary_linear_axes() {
        // Without head and table ids both frames are identity and nothing is counted.
        let text = TRUNNION.replace(
            "\"head_info_part_id\": \"z\", \"table_part_id\": \"table\", ",
            "",
        );
        let d = MachineDefinition::from_json_text(&text).unwrap();
        assert!(MachineSolver::new(&d, None).unwrap().is_none());
        // A missing named part is an error.
        let text = TRUNNION.replace("\"table_part_id\": \"table\"", "\"table_part_id\": \"t9\"");
        let d = MachineDefinition::from_json_text(&text).unwrap();
        assert_eq!(
            MachineSolver::new(&d, None).unwrap_err(),
            SolveError::MissingPart("t9".into())
        );
        // A linked Y no longer counts: two linear axes make a lathe solver.
        let text = TRUNNION.replace(
            "\"name\": \"Y\", \"control\": \"driven\"",
            "\"name\": \"Y\", \"control\": \"link\"",
        );
        let d = MachineDefinition::from_json_text(&text).unwrap();
        assert_eq!(
            MachineSolver::new(&d, None).unwrap().unwrap().kind(),
            SolverKind::TwoLinear
        );
    }

    #[test]
    fn lathe_keeps_two_results_and_the_plane_distance() {
        let lathe = r#"{
          "general": {"vendor": "Acme", "model": "L2", "capabilities": ["turning"]},
          "kinematics": {"default": {"units": {"length": "mm", "angle": "degrees"},
            "parts": [{"id": "base", "type": "static", "parts": [
              {"id": "x", "type": "linear", "name": "X", "control": "driven", "direction": [1,0,0], "parts": [
                {"id": "z", "type": "linear", "name": "Z", "control": "driven", "direction": [0,0,1], "parts": [
                  {"id": "head", "type": "head"}]}]},
              {"id": "c", "type": "rotary", "name": "C", "control": "driven", "axis_of_rotation": {"point": [0,0,0], "direction": [0,0,1]}, "parts": [
                {"id": "table", "type": "table"}]}]}]}},
          "controller": {"default": {"head_info_part_id": "x", "table_part_id": "table", "parts": {}}}
        }"#;
        let d = MachineDefinition::from_json_text(lathe).unwrap();
        let mut s = MachineSolver::new(&d, None).unwrap().unwrap();
        assert_eq!(s.kind(), SolverKind::TwoLinear);
        s.set_ordering(&ordering(&[("X", "x"), ("Z", "z"), ("C", "c")]));
        let r = s.solve([3.0, 7.0, -4.0]).unwrap();
        // X is a plain displacement; the out-of-plane part is the distance.
        assert!((r.values[0] - 3.0).abs() < 1e-12 && (r.values[1] + 4.0).abs() < 1e-12);
        assert!((r.distance.abs() - 7.0).abs() < 1e-12);
        assert_eq!(r.values[2], 0.0);
    }

    #[test]
    fn inverse_matches_a_direct_solve() {
        let c = [[2.0, 0.0, 1.0], [0.0, 3.0, 0.0], [1.0, 0.0, 4.0]];
        let x = apply_inverse(c, [5.0, 6.0, 9.0]);
        // c0·x0 + c1·x1 + c2·x2 = b.
        for i in 0..3 {
            let b = c[0][i] * x[0] + c[1][i] * x[1] + c[2][i] * x[2];
            assert!((b - [5.0, 6.0, 9.0][i]).abs() < 1e-12);
        }
        assert!(apply_inverse([[1.0, 0.0, 0.0]; 3], [1.0, 0.0, 0.0])[0].is_nan());
    }
}
