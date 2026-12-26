use super::*;
use std::collections::BTreeMap;

impl BRepBody {
    /// Dissolve the shared boundary of adjacent faces on the same oriented
    /// surface. The first handle survives. Returns None for incompatible faces.
    #[must_use]
    pub fn merge_faces(&self, keep: FaceId, drop: FaceId) -> Option<Self> {
        let a = self.face(keep)?;
        let b = self.face(drop)?;
        if keep == drop
            || a.shell != b.shell
            || a.surface != b.surface
            || a.reversed != b.reversed
            || a.sides != b.sides
        {
            return None;
        }
        let old: Vec<_> = a.loops.iter().chain(&b.loops).copied().collect();
        let mut next = BTreeMap::new();
        let mut seams = Vec::new();
        let mut ends = Vec::new();
        for &l in &old {
            let ring = self.topo.loop_coedges(l);
            for (&c, &after) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                next.insert(c, after);
                if !a.loops.contains(&l) {
                    continue;
                }
                let side = self.topo.coedge(c)?;
                let uses = self.topo.edge_coedges(side.edge);
                for &other in uses {
                    let opposite = self.topo.coedge(other)?;
                    if matches!(opposite.owner, CoEdgeOwner::Loop(id) if b.loops.contains(&id)) {
                        if uses.len() != 2 || opposite.forward == side.forward {
                            return None;
                        }
                        seams.push((c, other));
                        let e = self.edge(side.edge)?;
                        ends.extend([e.start, e.end]);
                    }
                }
            }
        }
        if seams.is_empty() {
            return None;
        }
        // Cross to the opposite loop at each seam. Following the original
        // traversal preserves the winding of holes and periodic boundaries.
        for (left, right) in seams {
            let l = next.remove(&left)?;
            let r = next.remove(&right)?;
            for n in next.values_mut() {
                if *n == left {
                    *n = r;
                } else if *n == right {
                    *n = l;
                }
            }
        }
        let mut out = self.clone();
        let slot = self.face_slot(keep)?;
        while let Some((&start, _)) = next.first_key_value() {
            let id = out.topo.add_loop(slot).ok()?;
            let parts = out.topo.parts_mut();
            let mut c = start;
            loop {
                parts.coedges[c.index() as usize].owner = CoEdgeOwner::Loop(id);
                parts.loops[id.index() as usize].coedges.push(c);
                c = next.remove(&c)?;
                if c == start {
                    break;
                }
            }
        }
        let shell = a.shell.index() as usize;
        out.remove_boundaries(&[drop], &old);
        out.topo.parts_mut().shells[shell].closed = self.topo.parts().shells[shell].closed;
        ends.sort_unstable();
        ends.dedup();
        for v in ends {
            out.rejoin_trims(out.face_slot(keep)?, v);
        }
        let out = crate::heal::compact(out);
        cw_topology::validity::check(&out.topo)
            .is_empty()
            .then_some(out)
    }

    // A cut may have divided an existing edge. Rejoin only consecutive
    // trims of the very same curve whose only branch was the removed seam.
    fn rejoin_trims(&mut self, slot: FaceId, v: VertexId) {
        let live: Vec<_> = self
            .edges()
            .into_iter()
            .filter(|e| {
                let edge = &self.topo.parts().edges[e.index() as usize];
                (edge.start == v || edge.end == v) && !self.topo.edge_coedges(*e).is_empty()
            })
            .collect();
        let &[mut first, mut second] = live.as_slice() else {
            return;
        };
        if self.topo.parts().edges[first.index() as usize].start == v {
            std::mem::swap(&mut first, &mut second);
        }
        let a = &self.topo.parts().edges[first.index() as usize];
        let b = &self.topo.parts().edges[second.index() as usize];
        let (Some(mut range), Some(other)) = (a.range, b.range) else {
            return;
        };
        if a.end != v
            || b.start != v
            || a.curve.is_none()
            || a.curve != b.curve
            || a.reversed != b.reversed
        {
            return;
        }
        if a.reversed && range.start == other.end {
            range.start = other.start;
        } else if !a.reversed && range.end == other.start {
            range.end = other.end;
        } else {
            return;
        }
        let end = b.end;
        let users = self.topo.edge_coedges(second).to_vec();
        let kept = self.topo.edge_coedges(first).to_vec();
        if kept.len() != users.len()
            || users.iter().any(|&c| {
                let u = &self.topo.parts().coedges[c.index() as usize];
                !matches!(u.owner, CoEdgeOwner::Loop(_))
                    || !kept.iter().any(|k| {
                        let t = &self.topo.parts().coedges[k.index() as usize];
                        t.owner == u.owner && t.forward == u.forward
                    })
            })
        {
            return;
        }
        // Reuse the loop deletion remap for the redundant coedges.
        let Ok(discard) = self.topo.add_loop(slot) else {
            return;
        };
        let parts = self.topo.parts_mut();
        for c in users {
            parts.coedges[c.index() as usize].owner = CoEdgeOwner::Loop(discard);
        }
        for c in kept {
            parts.coedges[c.index() as usize].pcurve = None;
        }
        let edge = &mut parts.edges[first.index() as usize];
        edge.end = end;
        edge.range = Some(range);
        edge.stored_parameters = None;
        let edges = &mut parts.vertices[end.index() as usize].edges;
        edges.retain(|e| *e != second);
        if !edges.contains(&first) {
            edges.push(first);
        }
        self.remove_boundaries(&[], &[discard]);
    }
}
