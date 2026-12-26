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
        let out = crate::heal::compact(out);
        cw_topology::validity::check(&out.topo)
            .is_empty()
            .then_some(out)
    }
}
