//! The refiner behind exact edits: it keeps, for every control point, the
//! blending functions it stood for before the edit, and refines the mesh
//! and splits those functions until each matches a control point of the
//! new mesh. The new control points are then the weighted sums of the old
//! ones the functions carry, so the surface keeps its shape.
//!
//! One pass compares every pending function with the knot vectors its
//! control point now has:
//!
//! * a mark that differs at a knot between two zero spans is copied;
//! * a span the mesh no longer has is dropped;
//! * a span longer than the mesh's is cut at the mesh's knot by knot
//!   insertion, and the cut-off piece moves to the control point at its
//!   centre;
//! * a span shorter than the mesh's asks for a mesh split at the function's
//!   knot.
//!
//! The queued changes are then applied in a fixed order; passes repeat
//! while any function changed. A function that matches settles.

#[path = "rebuild.rs"]
mod rebuild;

use std::collections::BTreeMap;

use crate::cage::Cage;
use crate::error::TsplineError;
use crate::grip_walker::{Groups, sector_form};
use crate::irregular::non_tensor_neighbours;
use crate::knots::KnotMesh;
use crate::patch::{NonTensorFill, NonTensorRecord, PatchMesh, build, non_tensor_record};
use crate::refine::{DIRECTIONS, RecordVectors};
use crate::tsm::{TsmSurface, VertexDirection, encode_cage};
use crate::walker::{AT_VERTEX, Links, Walker};
use cw_math::Point3;

/// The knot direction of each ring offset.
const DIRECTION_OF_OFFSET: [usize; 4] = [0, 3, 2, 1];

/// The direction the kernel gives a home spoke past the fourth: no
/// parameter direction. Its tables are read past their end there, so
/// nothing is written for it.
const OFF_TABLE: usize = 6;

/// One recorded blending function: its knot vectors and its weights over
/// the old control points, ascending by grip.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Record {
    pub kv: RecordVectors,
    pub weights: Vec<(i32, f64)>,
    /// The local patch of a non-tensor control point's function, when it
    /// has one.
    pub nt: Option<NonTensorRecord>,
}

impl Record {
    fn scale(&mut self, factor: f64) {
        if factor == 0.0 {
            self.weights.clear();
        } else {
            for w in &mut self.weights {
                w.1 *= factor;
            }
        }
    }

    /// Adds another record's weights, grip by grip.
    fn add_weights(&mut self, other: &[(i32, f64)]) {
        for &(g, w) in other {
            match self.weights.binary_search_by_key(&g, |&(x, _)| x) {
                Ok(i) => self.weights[i].1 += w,
                Err(i) => self.weights.insert(i, (g, w)),
            }
        }
    }
}

/// A queued mark fix: the stored mark of knot `bit` along `axis` (1 `u`,
/// 2 `v`) becomes `value`.
#[derive(Clone, Copy, Debug)]
struct FlagFix {
    grip: i32,
    record: usize,
    along_u: bool,
    bit: usize,
    value: bool,
}

/// A queued span fix.
#[derive(Clone, Copy, Debug)]
struct SpanFix {
    grip: i32,
    record: usize,
    dir: usize,
    k: usize,
    value: f64,
}

/// A queued record split.
#[derive(Clone, Copy, Debug)]
struct RecordSplit {
    grip: i32,
    record: usize,
    k: usize,
    distance: f64,
    target: i32,
    dir: usize,
    turns: i32,
}

impl RecordSplit {
    fn key(&self) -> (u32, u32, u32, i32, f64, u8, i32) {
        (
            self.grip as u32,
            self.record as u32,
            self.target as u32,
            self.k as i32,
            self.distance,
            self.dir as u8,
            self.turns,
        )
    }
}

/// The mesh as one pass sees it: the encoded tables and the cage slots of
/// their records.
struct View {
    surface: TsmSurface,
    grip_slots: BTreeMap<i32, u32>,
    edge_slots: BTreeMap<i32, u32>,
}

impl View {
    fn new(cage: &Cage, meta: &TsmSurface) -> Self {
        View {
            surface: encode_cage(cage, meta),
            grip_slots: cage
                .grips()
                .map(|g| (g.record() as i32, g.id().index()))
                .collect(),
            edge_slots: cage
                .edges()
                .map(|e| (e.record() as i32, e.id().index()))
                .collect(),
        }
    }
}

/// The refinement state of one exact edit.
pub(crate) struct Refiner {
    meta: TsmSurface,
    tol: f64,
    tensor_grid: bool,
    active: BTreeMap<i32, Vec<Record>>,
    done: BTreeMap<i32, Vec<Record>>,
    flag_fixes: Vec<FlagFix>,
    span_fixes: Vec<SpanFix>,
    record_splits: Vec<RecordSplit>,
    edge_splits: Vec<(i32, f64)>,
    face_splits: Vec<(i32, i32, f64)>,
    extensions: Vec<(i32, usize, i32)>,
    split_records: Vec<(i32, usize)>,
    /// Functions whose non-tensor patch is to be rebuilt.
    rebuilds: Vec<(i32, usize)>,
    view: View,
}

fn unsupported(what: &str) -> TsplineError {
    TsplineError::status(format!("the exact edit could not be refined: {what}"))
}

/// Whether `a` is `b` or within `tol` of it.
fn close(a: f64, b: f64, tol: f64) -> bool {
    a == b || (a <= b + tol && b - tol <= a)
}

impl Refiner {
    /// Starts a refinement on the cage as it stands: every control point
    /// stands for its own blending function.
    pub(crate) fn seed(cage: &Cage, meta: &TsmSurface) -> Result<Self, TsplineError> {
        let view = View::new(cage, meta);
        // A raw quad grid can have four ring positions at every vertex,
        // including virtual positions at its open corners. It needs no
        // extraordinary patch even when its boundary lacks grip groups.
        let links = Links::new(&view.surface);
        let tensor_grid = cage.faces().all(|f| f.side_count() == 4)
            && cage
                .vertices()
                .all(|v| links.is_regular(v.record() as i32) && v.grips().len() == 1)
            && !cage.edges().any(|e| e.is_creased());
        let mut refiner = Refiner {
            tensor_grid,
            meta: meta.clone(),
            tol: meta.tol,
            active: BTreeMap::new(),
            done: BTreeMap::new(),
            flag_fixes: Vec::new(),
            span_fixes: Vec::new(),
            record_splits: Vec::new(),
            edge_splits: Vec::new(),
            face_splits: Vec::new(),
            extensions: Vec::new(),
            split_records: Vec::new(),
            rebuilds: Vec::new(),
            view,
        };
        let grips: Vec<i32> = refiner.view.grip_slots.keys().copied().collect();
        for g in grips {
            let record = refiner.identity(g)?;
            refiner.active.insert(g, vec![record]);
        }
        Ok(refiner)
    }

    fn knots(&self, grip: i32) -> Option<RecordVectors> {
        KnotMesh::new(&self.view.surface)
            .knot_vectors(grip)
            .map(|k| RecordVectors::from_knots(&k))
    }

    /// A control point's own blending function on the current mesh: its
    /// knot vectors (none at an extraordinary point) and, for a control
    /// point the extraordinary points near it take out of the tensor
    /// form, its local patch. A patch that could not be built leaves the
    /// function without weights; a patch whose home node is not seated
    /// keeps the knot vectors alone; a patch with no weight at its home
    /// node clears the function.
    fn identity(&self, grip: i32) -> Result<Record, TsplineError> {
        let mesh = KnotMesh::new(&self.view.surface);
        let knots = mesh.knot_vectors(grip);
        let mut record = Record {
            kv: knots
                .as_ref()
                .map_or_else(RecordVectors::empty, RecordVectors::from_knots),
            weights: Vec::new(),
            nt: None,
        };
        let groups = Groups::new(&self.view.surface);
        if !self.tensor_grid
            && let Some((irregular, other)) = non_tensor_neighbours(&groups, grip)
        {
            let Some(patch) = build(&groups, grip, &irregular, &other, knots.as_ref())
                .filter(|p| !p.nodes.is_empty() || !p.faces.is_empty())
            else {
                return Ok(record);
            };
            let home = usize::try_from(patch.home)
                .ok()
                .and_then(|n| patch.nodes.get(n))
                .map(|n| n.half_edge);
            let fill = home.map_or(NonTensorFill::Unseated, |h| {
                non_tensor_record(&patch, h, patch.slot)
            });
            match fill {
                NonTensorFill::Unseated => {}
                NonTensorFill::Cleared => record.kv = RecordVectors::empty(),
                NonTensorFill::Filled(nt) => {
                    let nt = *nt;
                    record.kv.collapse();
                    if let Some(kv) = &nt.kv {
                        record.kv = RecordVectors::from_knots(kv);
                    }
                    if nt.patch.is_some() {
                        record.nt = Some(nt);
                    }
                }
            }
        }
        record.weights = vec![(grip, 1.0)];
        Ok(record)
    }

    /// Re-reads the mesh after a cage edit.
    pub(crate) fn refresh(&mut self, cage: &Cage) {
        self.view = View::new(cage, &self.meta);
    }

    /// Brings the refiner up to the edits made since its last hook: the grip
    /// rows are lined up across the edges, and every grip that creates
    /// starts with no function of its own.
    pub(crate) fn sync(&mut self, cage: &mut Cage) -> Result<(), TsplineError> {
        let created = crate::grip_rows::line_up(cage, &self.meta)?;
        self.refresh(cage);
        for slot in created {
            let g = cage.raw_grip(slot).expect("live grip").record() as i32;
            if !self.active.contains_key(&g) && !self.done.contains_key(&g) {
                self.done.insert(g, Vec::new());
            }
        }
        Ok(())
    }

    /// Registers the grips of a vertex an edit created: they start with no
    /// function of their own.
    pub(crate) fn new_vertex(&mut self, cage: &Cage, vertex: u32) {
        let grips: Vec<i32> = cage
            .raw_vertex(vertex)
            .expect("live vertex")
            .grips()
            .into_iter()
            .map(|g| cage.grip(g).expect("live grip").record() as i32)
            .collect();
        for g in grips {
            if !self.active.contains_key(&g) && !self.done.contains_key(&g) {
                self.done.insert(g, Vec::new());
            }
        }
    }

    /// Makes a grip's list pending: a settled list returns, an unknown grip
    /// gets its own function.
    fn make_pending(&mut self, grip: i32) -> Result<(), TsplineError> {
        if self.active.contains_key(&grip) {
            return Ok(());
        }
        if let Some(list) = self.done.remove(&grip) {
            self.active.insert(grip, list);
            return Ok(());
        }
        let record = self.identity(grip)?;
        self.active.insert(grip, vec![record]);
        Ok(())
    }

    /// Gives a function to a grip: merged into an equal one there, or
    /// appended.
    fn add_record(&mut self, grip: i32, piece: Record) -> Result<usize, TsplineError> {
        self.make_pending(grip)?;
        let tol = self.tol;
        let list = self.active.get_mut(&grip).expect("pending");
        for (i, r) in list.iter_mut().enumerate() {
            // Equal spans alone do not identify a non-tensor function.
            if r.nt.is_none() && piece.nt.is_none() && r.kv.same_as(&piece.kv, tol) {
                r.add_weights(&piece.weights);
                return Ok(i);
            }
        }
        list.push(piece);
        Ok(list.len() - 1)
    }

    /// The edge a walker stands on and its distance from the edge's start.
    pub(crate) fn edge_point(links: &Links<'_>, w: &Walker) -> Option<(i32, f64)> {
        if !w.valid || w.param == AT_VERTEX {
            return None;
        }
        let edge = links.edge(w.link);
        if edge == -1 {
            return None;
        }
        let surface = links.surface();
        let (origin, interval) = surface.edges[edge as usize].expect("live edge");
        let offset = if links.vertex(w.link) == links.vertex(origin) {
            w.param
        } else {
            interval - w.param
        };
        Some((edge, offset))
    }

    /// Queues the split of a record in direction `dir` at span `k`: the
    /// cut-off piece goes to the grip one step along `dir` in the vertex's
    /// group, or to the vertex the walk reaches (or nowhere); a walk that
    /// stops on an edge asks for that edge to be split instead.
    fn queue_record_split(
        &mut self,
        grip: i32,
        record: usize,
        dir: usize,
        k: usize,
        distance: f64,
    ) {
        let groups = Groups::new(&self.view.surface);
        let links = groups.links();
        let v = groups.owner(grip);
        let n = links.positions(v);
        let (s, mut a, mut b) = groups.offsets_of(grip);
        let q = s.rem_euclid(4) as usize;
        let dir_of = |i: usize| DIRECTION_OF_OFFSET[i % 4];
        if dir == dir_of(q) {
            a += 1;
        } else if dir == dir_of(q + 1) {
            b += 1;
        } else if dir == dir_of(q + 2) {
            a -= 1;
        } else if dir == dir_of(q + 3) {
            b -= 1;
        }
        let (s2, a2, b2) = sector_form(s, a, b, n);
        let (target, turns) = if groups.grip_exists(v, s2, a2, b2) {
            (groups.grip_at(v, s2, a2, b2), 0)
        } else {
            let mut w = Walker::at_vertex(links, v, 0, dir as u8);
            let r0 = w.heading_position(links, 2);
            w.advance(links);
            if !w.valid {
                (-1, 0)
            } else if w.param >= 0.0 {
                if let Some(point) = Self::edge_point(links, &w) {
                    self.edge_splits.push(point);
                }
                return;
            } else {
                let u = links.vertex(w.link);
                let turns = r0 - w.heading_position(links, 2);
                if links.positions(u) == 4 && links.vertex_record(u).1 != VertexDirection::Invalid {
                    (u, turns)
                } else {
                    (-1, 0)
                }
            }
        };
        self.record_splits.push(RecordSplit {
            grip,
            record,
            k,
            distance,
            target,
            dir,
            turns,
        });
    }

    /// Asks for the mesh to gain a knot at distance `total` from the grip
    /// along `dir`.
    fn request_mesh_split(
        &mut self,
        grip: i32,
        dir: usize,
        total: f64,
    ) -> Result<(), TsplineError> {
        let tol = self.tol;
        let groups = Groups::new(&self.view.surface);
        let links = groups.links();
        let v = groups.owner(grip);
        if links.positions(v) != 4 || links.vertex_record(v).1 == VertexDirection::Invalid {
            return Ok(());
        }
        let mut w = Walker::at_vertex(links, v, 0, dir as u8);
        let mut walked = 0.0;
        let mut before = 0.0;
        let mut saved = w;
        while w.valid {
            if total - tol <= walked {
                break;
            }
            saved = w;
            w.advance(links);
            before = walked;
            walked += w.value;
        }
        if total + tol < walked {
            w = saved;
            walked = before;
        }
        if !w.valid {
            return Ok(());
        }
        let r = total - walked;
        if close(r, 0.0, tol) && w.more {
            if w.param == AT_VERTEX {
                return Err(unsupported("a vertex extension"));
            }
            if w.param >= 0.0
                && let Some(point) = Self::edge_point(links, &w)
            {
                self.edge_splits.push(point);
            }
            return Ok(());
        }
        if w.turn == 0 {
            let edge = links.edge(w.link);
            let surface = links.surface();
            let (origin, interval) = surface.edges[edge as usize].expect("live edge");
            let start = links.vertex(origin);
            let from = if w.valid && w.param == AT_VERTEX {
                links.vertex(w.link)
            } else {
                -1
            };
            let offset = if start == from { r } else { interval - r };
            self.edge_splits.push((edge, offset));
            return Ok(());
        }
        let mut far = w;
        far.advance(links);
        if far.param != AT_VERTEX {
            return Ok(());
        }
        if w.param == AT_VERTEX {
            self.face_splits.push((
                groups.position_grip(links.vertex(w.link)),
                w.heading_position(links, 0),
                r,
            ));
            Ok(())
        } else {
            Err(unsupported("a split inside a face"))
        }
    }

    /// One detection pass; `true` when any function needed work.
    fn detect(&mut self) -> Result<bool, TsplineError> {
        let tol = self.tol;
        let mut any = false;
        let mut settled = Vec::new();
        let grips: Vec<i32> = self.active.keys().copied().collect();
        for g in grips {
            let owner = Groups::new(&self.view.surface).owner(g);
            if g == -1 || owner == -1 {
                any = true;
                continue;
            }
            let rebuilt = self.knots(g).unwrap_or_else(RecordVectors::empty);
            let mut acted = false;
            let count = self.active[&g].len();
            for ri in 0..count {
                if let Some(patch) = self.active[&g][ri]
                    .nt
                    .as_ref()
                    .and_then(|n| n.patch.clone())
                {
                    if self.detect_non_tensor(g, ri, &patch)? {
                        acted = true;
                    }
                    continue;
                }
                let stored = self.active[&g][ri].kv.clone();
                if stored.is_empty() {
                    return Err(unsupported("a function without knot vectors"));
                }
                // Marks, `v` then `u`, at knots between two zero spans.
                let mut flagged = false;
                for along_u in [false, true] {
                    let (s_axis, s_marks) = if along_u {
                        (&stored.u, stored.u_marks)
                    } else {
                        (&stored.v, stored.v_marks)
                    };
                    let (k_axis, k_marks) = if along_u {
                        (&rebuilt.u, rebuilt.u_marks)
                    } else {
                        (&rebuilt.v, rebuilt.v_marks)
                    };
                    let n = k_axis.len();
                    if n <= 1 {
                        continue;
                    }
                    for j in 0..n - 1 {
                        let at = |axis: &Vec<f64>, i: usize| axis.get(i).copied().unwrap_or(0.0);
                        let k_flag = k_marks >> j & 1 != 0;
                        let k_zero =
                            close(at(k_axis, j), 0.0, tol) && close(at(k_axis, j + 1), 0.0, tol);
                        let s_flag = s_marks >> j & 1 != 0;
                        let s_zero =
                            close(at(s_axis, j), 0.0, tol) && close(at(s_axis, j + 1), 0.0, tol);
                        if s_zero && k_zero && s_flag != k_flag {
                            flagged = true;
                            self.flag_fixes.push(FlagFix {
                                grip: g,
                                record: ri,
                                along_u,
                                bit: j,
                                value: k_flag,
                            });
                        }
                    }
                }
                if flagged {
                    acted = true;
                    continue;
                }
                for d in 0..DIRECTIONS {
                    let mut walked = 0.0;
                    let mut done = false;
                    for i in 0..2 {
                        if done {
                            break;
                        }
                        if i != 0 && stored.is_marked(d, i) && rebuilt.is_marked(d, i) {
                            break;
                        }
                        let s = stored.span(d, i);
                        let k = rebuilt.span(d, i);
                        if s == -1.0 {
                            let fs = stored.is_marked(d, i);
                            let fk = rebuilt.is_marked(d, i);
                            if i != 0 && close(k, 0.0, tol) && fs && !fk {
                                done = true;
                                let distance = stored.span(d, i - 1);
                                self.queue_record_split(g, ri, d, i - 1, distance);
                            }
                        } else if k == -1.0 {
                            self.span_fixes.push(SpanFix {
                                grip: g,
                                record: ri,
                                dir: d,
                                k: i,
                                value: -1.0,
                            });
                            done = true;
                        } else {
                            walked += s;
                            if s < k - tol {
                                done = true;
                                self.request_mesh_split(g, d, walked)?;
                            } else if k + tol < s {
                                done = true;
                                self.queue_record_split(g, ri, d, i, k);
                            } else if i == 1 && close(s, 0.0, tol) {
                                let fs = stored.is_marked(d, 1);
                                let fk = rebuilt.is_marked(d, 1);
                                if fs != fk {
                                    acted = true;
                                    if fs {
                                        let distance = rebuilt.span(d, 0);
                                        self.queue_record_split(g, ri, d, 0, distance);
                                    } else {
                                        return Err(unsupported("a vertex extension"));
                                    }
                                }
                            }
                        }
                    }
                    if done {
                        acted = true;
                    }
                }
            }
            if acted {
                any = true;
            } else {
                settled.push(g);
            }
        }
        for g in settled {
            if let Some(list) = self.active.remove(&g) {
                self.done.insert(g, list);
            }
        }
        Ok(any)
    }

    /// Detection for a function with a non-tensor patch; `true` when it
    /// needed work. A patch the surface has moved away from is rebuilt;
    /// otherwise each home span the surface disagrees with asks for a mesh
    /// split where the surface span is longer, and for a span fix (the
    /// surface walk ended) or a record split where it is shorter. A
    /// difference on a real patch edge, or on a first span, needs the
    /// patch rebuilt instead.
    fn detect_non_tensor(
        &mut self,
        grip: i32,
        record: usize,
        patch: &PatchMesh,
    ) -> Result<bool, TsplineError> {
        let tol = self.tol;
        let groups = Groups::new(&self.view.surface);
        if !patch.matches_surface(&groups, tol) {
            self.rebuilds.push((grip, record));
            return Ok(true);
        }
        let mut differences = Vec::new();
        if patch.span_differences(&groups, tol, &mut differences) {
            return Ok(false);
        }
        let mut acted = false;
        let mut rebuild = false;
        for e in differences {
            // A cut in the original support propagates to its whole patch.
            // Once distributed, a virtual outer span can split independently.
            if !e.ended
                && (e.span == 0
                    || patch.get_span(e.spoke, 0) >= 0
                    || (e.patch > e.surface && self.active[&grip][record].weights == [(grip, 1.)]))
            {
                rebuild = true;
                continue;
            }
            let dir = usize::try_from(e.spoke)
                .ok()
                .and_then(|j| DIRECTION_OF_OFFSET.get(j).copied())
                .unwrap_or(OFF_TABLE);
            if e.patch < e.surface {
                let total = patch.span_value(e.spoke, 0) + e.patch;
                self.request_mesh_split(grip, dir, total)?;
            } else if e.ended {
                self.span_fixes.push(SpanFix {
                    grip,
                    record,
                    dir,
                    k: e.span as usize,
                    value: e.surface,
                });
            } else {
                self.queue_record_split(grip, record, dir, e.span as usize, e.surface);
            }
            acted = true;
        }
        if rebuild {
            self.rebuilds.push((grip, record));
            acted = true;
        }
        Ok(acted)
    }

    /// The grip of a vertex best placed to carry a function: the fewest
    /// mismatched knot structures, then the fewest missing zero spans, then
    /// the nearest to the vertex's position grip, preferring `start`.
    fn target_grip(&self, start: i32, kv: &RecordVectors) -> i32 {
        let tol = self.tol;
        let groups = Groups::new(&self.view.surface);
        let v = groups.owner(start);
        let mask = |x: &RecordVectors, along_u: bool| -> u32 {
            let (axis, marks) = if along_u {
                (&x.u, x.u_marks)
            } else {
                (&x.v, x.v_marks)
            };
            let mut m = 0u32;
            for j in 0..axis.len().saturating_sub(1) {
                let zero = close(axis[j], 0.0, tol) && close(axis[j + 1], 0.0, tol);
                if marks >> j & 1 != 0 || zero {
                    m |= 1 << j;
                }
            }
            m
        };
        let leading_zeros = |x: &RecordVectors, d: usize| -> i32 {
            let n = if d == 0 || d == 2 {
                x.v.len()
            } else {
                x.u.len()
            };
            let mut z = 0;
            for i in 0..n.div_ceil(2) {
                if x.span(d, i) != 0.0 {
                    break;
                }
                z += 1;
            }
            z
        };
        let wanted = [mask(kv, false), mask(kv, true)];
        let zr: Vec<i32> = (0..DIRECTIONS).map(|d| leading_zeros(kv, d)).collect();
        let mut best = -1;
        let mut best_score = i64::from(i32::MAX);
        for c in groups.grips_of(v) {
            let k = self.knots(c).unwrap_or_else(RecordVectors::empty);
            let mut score: i64 = 0;
            if mask(&k, false) != wanted[0] {
                score += 0x0100_0000;
            }
            if mask(&k, true) != wanted[1] {
                score += 0x0100_0000;
            }
            for (d, &want) in zr.iter().enumerate() {
                let z = leading_zeros(&k, d);
                if z < want {
                    score += i64::from(want - z) * 0x1_0000;
                }
            }
            let (_, a, b) = groups.offsets_of(c);
            score += 2 * i64::from(a + b);
            if c != start {
                score += 1;
            }
            if score < best_score {
                best_score = score;
                best = c;
            }
        }
        best
    }

    /// Drops queued splits at vertices that are being fixed otherwise, and
    /// sorts the rest.
    fn normalize(&mut self) {
        self.extensions.sort_by_key(|e| e.0);
        self.extensions.dedup_by_key(|e| e.0);
        let groups = Groups::new(&self.view.surface);
        let mut blocked: Vec<i32> = self.extensions.iter().map(|e| e.0).collect();
        blocked.extend(self.flag_fixes.iter().map(|f| groups.owner(f.grip)));
        let mut i = 0;
        while i < self.record_splits.len() {
            let s = self.record_splits[i];
            if blocked.contains(&s.target) || blocked.contains(&groups.owner(s.grip)) {
                self.record_splits.swap_remove(i);
            } else {
                i += 1;
            }
        }
        self.record_splits
            .sort_by(|a, b| a.key().partial_cmp(&b.key()).expect("finite keys"));
        self.rebuilds.sort_unstable();
    }

    fn record_mut(&mut self, grip: i32, record: usize) -> &mut Record {
        &mut self.active.get_mut(&grip).expect("pending grip")[record]
    }

    fn apply_flag_fixes(&mut self) {
        for f in std::mem::take(&mut self.flag_fixes) {
            let kv = &mut self.record_mut(f.grip, f.record).kv;
            let marks = if f.along_u {
                &mut kv.u_marks
            } else {
                &mut kv.v_marks
            };
            if f.value {
                *marks |= 1 << f.bit;
            } else {
                *marks &= !(1 << f.bit);
            }
        }
    }

    fn apply_span_fixes(&mut self) {
        for f in std::mem::take(&mut self.span_fixes) {
            if f.dir >= DIRECTIONS {
                continue;
            }
            let record = self.record_mut(f.grip, f.record);
            record.kv.set_span(f.dir, f.k, f.value);
            if f.k == 0 {
                record.kv.set_span(f.dir, 1, -1.0);
            }
            if let Some(patch) = record.nt.as_mut().and_then(|n| n.patch.as_mut()) {
                // The spoke of the direction: the table is its own inverse.
                let j = DIRECTION_OF_OFFSET[f.dir] as i32;
                patch.set_span_value(j, f.k as i32, f.value, -1);
                if f.k == 0 {
                    patch.set_span_value(j, 1, -1.0, -1);
                }
            }
        }
    }

    fn apply_record_splits(&mut self) -> Result<(), TsplineError> {
        let tol = self.tol;
        for s in std::mem::take(&mut self.record_splits) {
            if s.dir >= DIRECTIONS {
                // A spoke past the fourth: the kernel reads past its tables.
                continue;
            }
            self.split_records.push((s.grip, s.record));
            let record = self.record_mut(s.grip, s.record);
            let (kept, moved, mut kv) = record.kv.insert_knot(s.dir, s.k, s.distance, tol);
            let mut piece = Record {
                kv: RecordVectors::empty(),
                weights: record.weights.clone(),
                nt: None,
            };
            piece.scale(moved);
            record.scale(kept);
            // The patch takes the record's new spans where it has no real
            // edge.
            let kv_now = record.kv.clone();
            if let Some(patch) = record.nt.as_mut().and_then(|n| n.patch.as_mut()) {
                for (j, &dir) in DIRECTION_OF_OFFSET.iter().enumerate() {
                    for i in 0..2 {
                        let value = kv_now.span(dir, i);
                        if 0.0 <= value && patch.get_span(j as i32, i as i32) < 0 {
                            let mark = i32::from(kv_now.is_marked(dir, i));
                            patch.set_span_value(j as i32, i as i32, value, mark);
                        }
                    }
                }
            }
            kv.rotate(i64::from(s.turns));
            piece.kv = kv;
            if s.target != -1 {
                let groups = Groups::new(&self.view.surface);
                let start = groups.position_grip(s.target);
                let t = self.target_grip(start, &piece.kv);
                self.add_record(t, piece)?;
            }
        }
        Ok(())
    }

    /// Splits an edge at `offset` from its start the way the kernel does:
    /// the pieces take `offset` and the rest of the interval, and the new
    /// vertex sits between the ends in proportion. Returns the new vertex
    /// and the new edge (the piece from the new vertex to the old end).
    pub(crate) fn split_edge(
        &mut self,
        cage: &mut Cage,
        slot: u32,
        offset: f64,
    ) -> Option<(u32, u32)> {
        let tol = self.tol;
        let e = cage.raw_edge(slot).expect("live edge");
        let interval = e.knot_interval();
        let (start, end) = (e.start().index(), e.end().index());
        if close(offset, 0.0, tol) || close(offset, interval, tol) {
            return None;
        }
        // Past the end the kernel carries on along the rail; the queued
        // splits are all filtered to lie inside their edge first.
        if offset < 0.0 || offset > interval + tol {
            return None;
        }
        let mut rest = interval - offset;
        if close(rest, 0.0, tol) {
            rest = 0.0;
        }
        if rest < 0.0 || close(rest, 0.0, tol) {
            return None;
        }
        let t = (offset * interval) / (offset + rest);
        let weight_of = |x: f64| {
            if interval == 0.0 {
                0.5
            } else {
                x * (1.0 / interval)
            }
        };
        let grip_record = |cage: &Cage, v: u32| {
            let g = cage.raw_vertex(v).expect("live").grips()[0];
            let grip = cage.grip(g).expect("live grip");
            (grip.record(), grip.position(), grip.weight())
        };
        let mut terms = [
            (grip_record(cage, start), weight_of(interval - t)),
            (grip_record(cage, end), weight_of(t)),
        ];
        terms.sort_by_key(|((record, _, _), _)| *record);
        let mut sum = [0.0f64; 4];
        for &((_, p, w0), w) in &terms {
            for (acc, x) in sum.iter_mut().zip([p.x, p.y, p.z, w0]) {
                *acc += w * x;
            }
        }
        let (middle, tail) = cage.split_edge(slot, offset / interval);
        cage.set_knot_interval(slot, offset);
        cage.set_knot_interval(tail, rest);
        let g = cage.raw_vertex(middle).expect("live").grips()[0].index();
        cage.place_grip(g, Point3::new(sum[0], sum[1], sum[2]), sum[3]);
        self.refresh(cage);
        self.new_vertex(cage, middle);
        Some((middle, tail))
    }

    /// Applies the queued vertex extensions, vertex by vertex: a vertex with
    /// a single grip line toward the extension grows a grip row there, its
    /// new grips starting without a function, and then each function of the
    /// vertex's grips moves to the grip whose knot vectors it fits best,
    /// one move at a time.
    fn apply_extensions(&mut self, cage: &mut Cage) -> Result<(), TsplineError> {
        let list = std::mem::take(&mut self.extensions);
        for (vertex, dir, _) in list {
            let pos = DIRECTION_OF_OFFSET[dir] as i32;
            let single = Groups::new(&self.view.surface).line_count(vertex, pos) == 1;
            if single {
                let created = crate::grip_rows::grow_rows(cage, &self.meta, vertex, pos, 1)?;
                self.refresh(cage);
                for slot in created {
                    let g = cage.raw_grip(slot).expect("live grip").record() as i32;
                    if !self.active.contains_key(&g) && !self.done.contains_key(&g) {
                        self.done.insert(g, Vec::new());
                    }
                }
            }
            let grips = Groups::new(&self.view.surface).grips_of(vertex);
            for g in grips {
                while let Some(list) = self.active.get(&g) {
                    let mut moved = None;
                    for (i, r) in list.iter().enumerate() {
                        let t = self.target_grip(g, &r.kv);
                        if t != g {
                            moved = Some((i, t));
                            break;
                        }
                    }
                    let Some((i, t)) = moved else {
                        break;
                    };
                    let record = self.active.get_mut(&g).expect("pending").swap_remove(i);
                    self.add_record(t, record)?;
                }
            }
        }
        Ok(())
    }

    fn apply_edge_splits(&mut self, cage: &mut Cage) -> Result<(), TsplineError> {
        let tol = self.tol;
        let mut splits = std::mem::take(&mut self.edge_splits);
        splits.sort_by(|a, b| {
            a.0.cmp(&b.0)
                .then(b.1.partial_cmp(&a.1).expect("finite offsets"))
        });
        for (edge, offset) in splits {
            let Some(&slot) = self.view.edge_slots.get(&edge) else {
                continue;
            };
            let interval = cage.raw_edge(slot).expect("live edge").knot_interval();
            if offset < interval - tol {
                if offset > interval + tol {
                    return Err(unsupported("a split past the end of an edge"));
                }
                if let Some((v, _)) = self.split_edge(cage, slot, offset) {
                    for f in cage.raw_vertex_faces(v) {
                        cage.mark_t_junction(f, v);
                    }
                    self.refresh(cage);
                }
                if self.meta.end_conditions == 1 {
                    return Err(unsupported("a split on a clamped border"));
                }
            }
        }
        Ok(())
    }

    /// Merge functions a split left on the same grip.
    fn merge_duplicates(&mut self) {
        let tol = self.tol;
        let mut list = std::mem::take(&mut self.split_records);
        list.sort_unstable();
        for (g, i) in list {
            let Some(records) = self.active.get_mut(&g) else {
                continue;
            };
            if i >= records.len() {
                continue;
            }
            for j in 0..records.len() {
                if j == i
                    || records[i].nt.is_some()
                    || records[j].nt.is_some()
                    || !records[i].kv.same_as(&records[j].kv, tol)
                {
                    continue;
                }
                let (lo, hi) = (i.min(j), i.max(j));
                let moved = records[hi].weights.clone();
                records[lo].add_weights(&moved);
                records.swap_remove(hi);
                break;
            }
        }
    }

    /// Runs passes until every function matches the mesh, then writes the
    /// new control points.
    pub(crate) fn run(&mut self, cage: &mut Cage) -> Result<(), TsplineError> {
        let mut last: Option<usize> = None;
        let irregular = self.active.values().flatten().any(|r| r.nt.is_some());
        if irregular {
            // Place the opposite ends of extensions before rebuilding.
            let groups = Groups::new(&self.view.surface);
            let links = groups.links();
            for (&g, records) in &self.done {
                if !records.is_empty() {
                    continue;
                }
                for d in 0..4 {
                    let mut w = Walker::at_vertex(links, groups.owner(g), 0, d);
                    if w.turn != 0 {
                        w.advance(links);
                        if let Some(x) = Self::edge_point(links, &w) {
                            self.edge_splits.push(x);
                        }
                    }
                }
            }
            self.apply_edge_splits(cage)?;
        }
        loop {
            self.refresh(cage);
            let n = self.view.grip_slots.len();
            if last == Some(n) {
                break;
            }
            let more = self.detect()?;
            self.normalize();
            let quiet = self.flag_fixes.is_empty()
                && self.span_fixes.is_empty()
                && self.record_splits.is_empty()
                && self.split_records.is_empty()
                && self.rebuilds.is_empty();
            self.apply_flag_fixes();
            self.apply_span_fixes();
            self.apply_record_splits()?;
            self.apply_edge_splits(cage)?;
            for (g, d, len) in std::mem::take(&mut self.face_splits) {
                self.map_step(cage, g, d, len)?;
            }
            self.apply_extensions(cage)?;
            let changed = !self.rebuilds.is_empty();
            self.apply_rebuilds(cage)?;
            if irregular && (changed || n != self.view.grip_slots.len()) {
                self.join_extensions(cage);
            }
            if irregular && n != self.view.grip_slots.len() {
                self.active.append(&mut self.done);
            }
            self.merge_duplicates();
            last = if quiet { Some(n) } else { None };
            if !more {
                break;
            }
        }
        self.refresh(cage);
        if !self.active.is_empty() {
            // Grips still pending settle with what they hold.
            let pending = std::mem::take(&mut self.active);
            self.done.extend(pending);
        }
        self.blend(cage);
        Ok(())
    }

    /// Writes every touched control point as the weighted sum its
    /// functions give over the old points.
    fn blend(&self, cage: &mut Cage) {
        let position = |g: i32| -> [f64; 4] {
            let slot = self.view.grip_slots[&g];
            let grip = cage.raw_grip(slot).expect("live grip");
            let p = grip.position();
            [p.x, p.y, p.z, grip.weight()]
        };
        let mut writes = Vec::new();
        for (&g, records) in &self.done {
            if g == -1 {
                continue;
            }
            let weights: Vec<(i32, f64)> = match records.len() {
                0 => vec![(g, 1.0)],
                1 => records[0].weights.clone(),
                _ => {
                    let mut merged = Record {
                        kv: RecordVectors::empty(),
                        weights: Vec::new(),
                        nt: None,
                    };
                    for r in records {
                        merged.add_weights(&r.weights);
                    }
                    merged.weights
                }
            };
            if weights.is_empty() {
                continue;
            }
            let mut sum = [0.0f64; 4];

            for (h, w) in weights {
                let x = position(h);
                for (acc, xi) in sum.iter_mut().zip(x) {
                    *acc += w * xi;
                }
            }
            writes.push((self.view.grip_slots[&g], sum));
        }
        for (slot, [x, y, z, w]) in writes {
            cage.place_grip(slot, Point3::new(x, y, z), w);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::creation::{PlaneInput, build_plane_cage};
    use crate::enums::FormEdgeInsertionSide;
    use crate::ops::insert_edges;
    use cw_math::Vector3;

    fn plane(n: u32) -> Cage {
        let mut input = PlaneInput::new(
            Some(Point3::ORIGIN),
            Some(Vector3::X),
            Some(Vector3::Y),
            f64::from(n),
            f64::from(n),
        )
        .unwrap();
        input.x_face_count = n;
        input.y_face_count = n;
        build_plane_cage(&input)
    }

    fn vertex_at(cage: &Cage, x: f64, y: f64) -> u32 {
        cage.vertices()
            .find(|v| v.position().distance_to(Point3::new(x, y, 0.0)) < 1e-9)
            .expect("vertex")
            .id()
            .index()
    }

    #[test]
    fn exact_insertion_across_a_plane_runs() {
        let mut cage = plane(6);
        let chain: Vec<u32> = (0..6)
            .map(|i| {
                let a = vertex_at(&cage, f64::from(i), 3.0);
                let b = vertex_at(&cage, f64::from(i + 1), 3.0);
                cage.find_edge(a, b).unwrap()
            })
            .collect();
        let before = Evaluator::new(&cage);
        let result = insert_edges(&mut cage, &chain, FormEdgeInsertionSide::Single, 0.5, true);
        let result = result.unwrap();
        assert_eq!(result.vertices.len(), 7);
        let after = Evaluator::new(&cage);
        for i in 1..12 {
            for j in 1..12 {
                let (u, v) = (f64::from(i) / 12.0, f64::from(j) / 12.0);
                let (p, q) = (before.at(u, v), after.at(u, v));
                assert!(p.distance_to(q) <= 1e-9, "the surface moved at ({u}, {v})");
            }
        }
    }

    /// A plain evaluator for tests on flat cages: every grip's cubic blending
    /// function from its knot vectors, anchored at its vertex's parameter.
    pub(crate) struct Evaluator {
        functions: Vec<([f64; 5], [f64; 5], Point3)>,
    }

    impl Evaluator {
        pub(crate) fn new(cage: &Cage) -> Self {
            use std::collections::VecDeque;
            let surface = encode_cage(cage, &TsmSurface::new());
            let mesh = KnotMesh::new(&surface);
            // Vertex parameters from the cage's straight rows and columns.
            let start = cage
                .vertices()
                .min_by(|a, b| {
                    let (p, q) = (a.position(), b.position());
                    (p.x + p.y).partial_cmp(&(q.x + q.y)).unwrap()
                })
                .unwrap()
                .id()
                .index();
            let mut param: BTreeMap<u32, (f64, f64)> = BTreeMap::new();
            param.insert(start, (0.0, 0.0));
            let mut queue = VecDeque::from([start]);
            while let Some(v) = queue.pop_front() {
                let (pu, pv) = param[&v];
                for e in cage.edges() {
                    let (a, b) = (e.start().index(), e.end().index());
                    let other = if a == v {
                        b
                    } else if b == v {
                        a
                    } else {
                        continue;
                    };
                    if param.contains_key(&other) {
                        continue;
                    }
                    let d = cage.position_of(other) - cage.position_of(v);
                    let t = e.knot_interval();
                    let next = if d.x.abs() > d.y.abs() {
                        (pu + t * d.x.signum(), pv)
                    } else {
                        (pu, pv + t * d.y.signum())
                    };
                    param.insert(other, next);
                    queue.push_back(other);
                }
            }
            let mut functions = Vec::new();
            for g in cage.grips() {
                let Some(k) = mesh.knot_vectors(g.record() as i32) else {
                    continue;
                };
                let s = |d: usize, i: usize| k.spans[d][i].max(0.0);
                let (au, av) = param[&g.vertex().index()];
                let u = [
                    au - s(3, 0) - s(3, 1),
                    au - s(3, 0),
                    au,
                    au + s(1, 0),
                    au + s(1, 0) + s(1, 1),
                ];
                let v = [
                    av - s(2, 0) - s(2, 1),
                    av - s(2, 0),
                    av,
                    av + s(0, 0),
                    av + s(0, 0) + s(0, 1),
                ];
                functions.push((u, v, g.position()));
            }
            Evaluator { functions }
        }

        fn basis(t: &[f64; 5], x: f64) -> f64 {
            let mut n = [0.0f64; 4];
            for i in 0..4 {
                n[i] = if t[i] <= x && x < t[i + 1] { 1.0 } else { 0.0 };
            }
            for p in 1..4 {
                for i in 0..4 - p {
                    let a = if t[i + p] > t[i] {
                        (x - t[i]) / (t[i + p] - t[i]) * n[i]
                    } else {
                        0.0
                    };
                    let b = if t[i + p + 1] > t[i + 1] {
                        (t[i + p + 1] - x) / (t[i + p + 1] - t[i + 1]) * n[i + 1]
                    } else {
                        0.0
                    };
                    n[i] = a + b;
                }
            }
            n[0]
        }

        pub(crate) fn at(&self, u: f64, v: f64) -> Point3 {
            let (mut sum, mut total) = (cw_math::Vector3::ZERO, 0.0);
            for (ku, kv, p) in &self.functions {
                let b = Self::basis(ku, u) * Self::basis(kv, v);
                sum += (*p - Point3::ORIGIN) * b;
                total += b;
            }
            Point3::ORIGIN + sum * (1.0 / total)
        }
    }
}
