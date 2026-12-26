//! Transfer a subdivided blending function to the edited cage. Walk the
//! patch and surface together, cutting crossing edges before joining the
//! vertices that delimit each new face.

use super::*;
use crate::grip_walker::GripWalker;
use crate::patch::subdivide::Rules;
use std::collections::{BTreeSet, VecDeque};

#[derive(Clone, Copy, Debug)]
struct Seat {
    grip: i32,
    spoke: i32,
    slot: i32,
}

impl Refiner {
    /// Close extensions that meet another T-junction on the opposite rail.
    pub(super) fn join_extensions(&mut self, cage: &mut Cage) {
        loop {
            let mut joins = vec![];
            let groups = Groups::new(&self.view.surface);
            let links = groups.links();
            for f in cage.faces() {
                if f.raw_t_junctions().len() < 2 {
                    continue;
                }
                'outer: for &a in f.raw_t_junctions() {
                    let v = cage.raw_vertex(a).unwrap().record() as i32;
                    for d in 0..4 {
                        let mut w = Walker::at_vertex(links, v, 0, d);
                        if w.turn == 0 {
                            continue;
                        }
                        w.advance(links);
                        if !w.valid || w.param != AT_VERTEX {
                            continue;
                        }
                        for &b in f.raw_t_junctions() {
                            if a != b
                                && cage.raw_vertex(b).unwrap().record() as i32
                                    == links.vertex(w.link)
                            {
                                joins.push((f.id().index(), a, b, w.value));
                                break 'outer;
                            }
                        }
                    }
                }
            }
            if joins.is_empty() {
                break;
            }
            for (f, a, b, len) in joins {
                let (e, _) = cage.connect(f, a, b);
                cage.set_knot_interval(e, len);
            }
            self.refresh(cage);
        }
    }
    fn vertex_slot(&self, cage: &Cage, g: i32) -> u32 {
        cage.raw_grip(self.view.grip_slots[&g])
            .unwrap()
            .vertex()
            .index()
    }
    fn cut(&mut self, cage: &mut Cage, edge: u32, at: f64) -> Result<u32, TsplineError> {
        let (v, _) = self
            .split_edge(cage, edge, at)
            .ok_or_else(|| unsupported("a patch cut outside its rail"))?;
        for f in cage.raw_vertex_faces(v) {
            cage.mark_t_junction(f, v);
        }
        self.refresh(cage);
        Ok(v)
    }
    fn common(cage: &Cage, a: u32, b: u32) -> Option<u32> {
        cage.raw_vertex_faces(a)
            .into_iter()
            .find(|&f| cage.raw_face(f).unwrap().raw_vertices().contains(&b))
    }
    pub(super) fn map_step(
        &mut self,
        cage: &mut Cage,
        g: i32,
        d: i32,
        len: f64,
    ) -> Result<Option<(i32, i32)>, TsplineError> {
        let (mut g, mut d, mut len) = (g, d, len);
        let mut visited = BTreeSet::new();
        while visited.insert((g, d, cage.edge_count())) {
            let groups = Groups::new(&self.view.surface);
            let links = groups.links();
            let mut w = GripWalker::new(&groups, g, d);
            let start = w.inner;
            w.step(&groups);
            let other = w.grip_here(&groups);
            if close(w.value, len, self.tol) {
                if other < 0 {
                    return Ok(None);
                }
                return Ok(Some((other, w.direction(&groups, 2))));
            }
            if w.value < len {
                if other < 0 || !w.inner.valid {
                    return Ok(None);
                }
                len -= w.value;
                g = other;
                d = w.direction(&groups, 0);
                continue;
            }
            let a = self.vertex_slot(cage, g);
            if start.turn == 0 {
                let edge = self.view.edge_slots[&links.edge(start.link)];
                let e = cage.raw_edge(edge).unwrap();
                let at = if e.start().index() == a {
                    len
                } else {
                    e.knot_interval() - len
                };
                self.cut(cage, edge, at)?;
            } else {
                let b = if other >= 0 {
                    self.vertex_slot(cage, other)
                } else {
                    let (edge, t) = Self::edge_point(links, &w.inner)
                        .ok_or_else(|| unsupported("a missing opposite rail"))?;
                    self.cut(cage, self.view.edge_slots[&edge], t)?
                };
                let f = Self::common(cage, a, b)
                    .ok_or_else(|| unsupported("a patch crossing with no common face"))?;
                let (edge, _) = cage.connect(f, a, b);
                cage.set_knot_interval(edge, w.value);
                self.refresh(cage);
            }
        }
        Err(unsupported("an unresolved patch span"))
    }
    /// Walk both sides of every patch edge in breadth-first order. The far
    /// end of an extension can be reached from the other side later.
    fn map_patch(
        &mut self,
        cage: &mut Cage,
        q: &PatchMesh,
    ) -> Result<BTreeMap<i32, Seat>, TsplineError> {
        let h = q.nodes[q.home as usize].half_edge;
        let mut seats = BTreeMap::from([(
            q.home,
            Seat {
                grip: q.grip,
                spoke: h,
                slot: q.slot,
            },
        )]);
        let mut queue = VecDeque::from([h]);
        let mut seen = BTreeSet::new();
        let mut pending = vec![];
        while let Some(h) = queue.pop_front() {
            if !seen.insert(h >> 1) {
                continue;
            }
            let t = PatchMesh::twin(h);
            let (a, b) = (q.node_of(h), q.node_of(t));
            let len = q.edges[(h >> 1) as usize].length;
            pending.push((a, b, len));
            for i in [h, t] {
                if q.face_of(i) >= 0 {
                    queue.push_back(q.next(i));
                }
            }
            let (a, b, h, t) = if !seats.contains_key(&a) && seats.contains_key(&b) {
                (b, a, t, h)
            } else {
                (a, b, h, t)
            };
            if seats.contains_key(&b) {
                continue;
            }
            let Some(&seat) = seats.get(&a) else { continue };
            let spokes = q.spoke_list_from(seat.spoke);
            let k = spokes
                .iter()
                .position(|x| x.0 == h)
                .ok_or_else(|| unsupported("missing spoke"))?;
            let dir = (seat.slot - k as i32).rem_euclid(spokes.len() as i32);
            if let Some((grip, slot)) = self.map_step(cage, seat.grip, dir, len)? {
                seats.insert(
                    b,
                    Seat {
                        grip,
                        slot,
                        spoke: t,
                    },
                );
            }
        }
        let mut joins = vec![];
        for (a, b, len) in pending {
            let (Some(x), Some(y)) = (seats.get(&a), seats.get(&b)) else {
                continue;
            };
            let (a, b) = (
                self.vertex_slot(cage, x.grip),
                self.vertex_slot(cage, y.grip),
            );
            if a != b && cage.find_edge(a, b).is_none() {
                let Some(f) = Self::common(cage, a, b) else {
                    continue;
                };
                joins.push((f, a, b, len));
            }
        }
        joins.sort_by_key(|j| j.0);
        for (_, a, b, len) in joins {
            let f = Self::common(cage, a, b)
                .ok_or_else(|| unsupported("a patch edge crossing another join"))?;
            let (edge, _) = cage.connect(f, a, b);
            cage.set_knot_interval(edge, len);
        }
        self.refresh(cage);
        Ok(seats)
    }
    pub(super) fn apply_rebuilds(&mut self, cage: &mut Cage) -> Result<(), TsplineError> {
        for (g, i) in std::mem::take(&mut self.rebuilds) {
            let Some(list) = self.active.get_mut(&g).filter(|r| i < r.len()) else {
                continue;
            };
            let mut r = list.swap_remove(i);
            let Some(mut q) = r.nt.take().and_then(|nt| nt.patch) else {
                continue;
            };
            q.refine_step(
                Rules {
                    star_rule: self.meta.star_knot_rule,
                    behavior_version: self.meta.behavior_version,
                },
                self.tol,
            );
            let seats = self.map_patch(cage, &q)?;
            for (n, node) in q.nodes.iter().enumerate() {
                if node.value.abs() <= 2.0f64.powi(-20) {
                    continue;
                }
                let seat = seats
                    .get(&(n as i32))
                    .ok_or_else(|| unsupported("unmapped coefficient"))?;
                let mut piece = Record {
                    kv: RecordVectors::empty(),
                    weights: r.weights.clone(),
                    nt: None,
                };
                piece.scale(node.value);
                q.grip = seat.grip;
                let groups = Groups::new(&self.view.surface);
                q.positions = groups.links().positions(groups.owner(q.grip));
                if let NonTensorFill::Filled(nt) = non_tensor_record(&q, seat.spoke, seat.slot) {
                    if let Some(kv) = &nt.kv {
                        piece.kv = RecordVectors::from_knots(kv)
                    }
                    if nt.patch.is_some() {
                        piece.nt = Some(*nt);
                    }
                    self.add_record(q.grip, piece)?;
                }
            }
        }
        Ok(())
    }
}
