//! Sew the limit surface at exact shared parameter curves. No tessellation
//! or coordinate welding participates in the identity of a sewn edge.
use crate::{cage::Cage, error::TsplineError, limit};
use cw_brep::BRepBody;
use cw_geom::{Curve3D, Surface};
use cw_math::Point3;
use cw_nurbs::{Direction, NurbsSurface};
use cw_topology::{EdgeId, ShellId, Topology, VertexId};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Corner {
    Control(u32),
    Half(u32, u32),
    Centre(u32),
}
fn halfway(a: u32, b: u32) -> Corner {
    Corner::Half(a.min(b), a.max(b))
}

#[derive(Default)]
struct Sewing {
    vertices: BTreeMap<Corner, (VertexId, Point3)>,
    sides: BTreeMap<(Corner, Corner), (EdgeId, bool, bool)>,
}

impl Sewing {
    fn vertex(&mut self, model: &mut Topology, key: Corner, p: Point3) -> Option<VertexId> {
        if let Some(&(id, point)) = self.vertices.get(&key) {
            return (point.distance_to(p) < 1e-7).then_some(id);
        }
        let id = model.add_vertex(p);
        self.vertices.insert(key, (id, p));
        Some(id)
    }
    fn patch(
        &mut self,
        model: &mut Topology,
        shell: ShellId,
        patch: NurbsSurface,
        keys: [Corner; 4],
    ) -> Option<()> {
        use Direction::{U, V};
        let range = |knots: &[f64]| Some((*knots.first()?, *knots.last()?));
        let (u0, u1) = range(patch.knots_u())?;
        let (v0, v1) = range(patch.knots_v())?;
        let mut joint = Vec::new();
        for (i, (axis, at, back)) in [(V, v0, false), (U, u1, false), (V, v1, true), (U, u0, true)]
            .into_iter()
            .enumerate()
        {
            let from = keys[i];
            let to = keys[(i + 1) % 4];
            let mut curve = patch.iso_curve(axis, at).ok()?;
            if back {
                curve.reverse();
            }
            let points = curve.control_points();
            let a = self.vertex(model, from, *points.first()?)?;
            let b = self.vertex(model, to, *points.last()?)?;
            let key = (from.min(to), from.max(to));
            let forward = from < to;
            if let Some((id, direction, paired)) = self.sides.get_mut(&key) {
                if *paired || *direction == forward {
                    return None;
                }
                *paired = true;
                joint.push((*id, false));
            } else {
                let id = model.add_edge(Curve3D::Nurbs(curve), a, b).ok()?;
                self.sides.insert(key, (id, forward, false));
                joint.push((id, true));
            }
        }
        let face = model.add_face(Surface::Nurbs(patch), shell).ok()?;
        let boundary = model.add_loop(face).ok()?;
        for (edge, along) in joint {
            model.add_coedge(edge, boundary, along).ok()?;
        }
        Some(())
    }
}

/// Append quadrants in loop order only when a star face requires split boundaries.
fn emit_face(
    cage: &Cage,
    index: u32,
    split: bool,
    model: &mut Topology,
    shell: ShellId,
    sewing: &mut Sewing,
) -> Option<()> {
    let corners = cage.raw_face(index)?.raw_vertices();
    let n = corners.len();
    if n < 3 {
        return None;
    }
    let mut surfaces = limit::face_patches(cage, index);
    if !split {
        let keys = std::array::from_fn(|i| Corner::Control(corners[i]));
        return sewing.patch(model, shell, surfaces.pop()?, keys);
    }
    for i in 0..n {
        let a = corners[i];
        let b = corners[(i + 1) % n];
        let c = corners[(i + n - 1) % n];
        let keys = [
            Corner::Control(a),
            halfway(a, b),
            Corner::Centre(index),
            halfway(c, a),
        ];
        if n == 4 {
            // Keep the patch's natural u,v parameter directions.
            let (u, v) = [(0., 0.), (0.5, 0.), (0.5, 0.5), (0., 0.5)][i];
            let mut rotated = keys;
            rotated.rotate_right(i);
            let trimmed = surfaces[0].extract(u, u + 0.5, v, v + 0.5).ok()?;
            sewing.patch(model, shell, trimmed, rotated)?;
        } else {
            sewing.patch(model, shell, surfaces.get(i)?.clone(), keys)?;
        }
    }
    Some(())
}
impl Cage {
    /// Sew the current control cage's limit patches into a native sheet or solid.
    /// Boundary edges remain open on a sheet. Adjacent faces share one model edge.
    ///
    /// # Errors
    /// The cage is empty, has multiple disconnected sheets or has
    /// inconsistent or degenerate patch boundaries.
    pub fn limit_brep(&self) -> Result<BRepBody, TsplineError> {
        let mut pending: Vec<_> = self.faces().take(1).map(|f| f.id()).collect();
        let mut visited = std::collections::BTreeSet::new();
        while let Some(id) = pending.pop() {
            if visited.insert(id)
                && let Some(face) = self.face(id)
            {
                for edge in face.edges().into_iter().filter_map(|e| self.edge(e)) {
                    pending.extend(edge.faces());
                }
            }
        }
        if visited.is_empty() || visited.len() != self.face_count() {
            return Err(TsplineError::validation_message(
                "expected a connected control net",
            ));
        }
        let split = self.faces().any(|f| f.vertices().len() != 4);
        let closed = self.edges().all(|edge| edge.faces().len() == 2);
        let mut topology = Topology::new();
        let body = topology.add_body();
        let lump = topology
            .add_lump(body)
            .map_err(|_| TsplineError::internal("missing lump"))?;
        let shell = topology
            .add_shell(lump, closed)
            .map_err(|_| TsplineError::internal("missing shell"))?;
        let mut sewing = Sewing::default();
        for face in self.live_face_indices() {
            emit_face(self, face, split, &mut topology, shell, &mut sewing)
                .ok_or_else(|| TsplineError::validation_message("inconsistent limit patches"))?;
        }
        if closed && sewing.sides.values().any(|v| !v.2)
            || !cw_topology::validity::check(&topology).is_empty()
        {
            return Err(TsplineError::validation_message("invalid surface boundary"));
        }
        Ok(BRepBody::from_built_topology(topology))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::creation::build_box_cage;
    #[test]
    fn creased_block_shares_twelve_analytic_boundaries_and_encloses_stock() {
        let mut cage = build_box_cage([1; 3], Point3::ORIGIN, Point3::new(2., 3., 4.));
        let soft = cage.limit_brep().unwrap();
        assert_eq!(soft.faces().len(), 6);
        assert_eq!(soft.edges().len(), 12);
        let volume = soft.volume(1e-6).unwrap();
        assert!(volume > 0. && volume < 24., "{volume}");
        for e in cage.live_edge_indices() {
            cage.set_edge_creased(e, true);
        }
        let solid = cage.limit_brep().unwrap();
        assert!((solid.volume(1e-6).unwrap() - 24.).abs() < 1e-5);
        assert_eq!(solid.vertices().len(), 8);
        for e in solid.edges() {
            assert_eq!(solid.topology().edge_faces(e).len(), 2);
        }
        assert!(
            solid
                .faces()
                .iter()
                .all(|&f| matches!(solid.face(f).unwrap().surface, Surface::Nurbs(_)))
        );
    }

    #[test]
    fn a_partial_row_ends_at_a_sewn_vertex() {
        let mut cage = Cage::new();
        let v = [
            [0., 0.],
            [2., 0.],
            [2., 1.],
            [1., 1.],
            [0., 1.],
            [0., 2.],
            [1., 2.],
            [2., 2.],
        ]
        .map(|[x, y]| cage.add_vertex(Point3::new(x, y, x * y / 10.)).unwrap());
        let wide = cage.add_face(&v[..5]).unwrap();
        cage.add_face(&[v[4], v[3], v[6], v[5]]).unwrap();
        cage.add_face(&[v[3], v[2], v[7], v[6]]).unwrap();
        cage.mark_t_junction(wide.index(), v[3].index());
        let sheet = cage.limit_brep().unwrap();
        assert_eq!(sheet.faces().len(), 13);
        assert_eq!(sheet.edges().len(), 33);
        assert_eq!(
            sheet
                .edges()
                .iter()
                .filter(|&&e| sheet.topology().edge_faces(e).len() == 1)
                .count(),
            14
        );
    }

    #[test]
    fn an_open_star_and_adjacent_quad_share_both_exact_half_curves() {
        let mut c = Cage::new();
        let ids = [
            [0., 0., 0.],
            [2., 0., 0.],
            [2., 2., 1.],
            [0., 2., 0.],
            [1., -2., 2.],
        ]
        .map(|[x, y, z]| c.add_vertex(Point3::new(x, y, z)).unwrap());
        c.add_face(&ids[..4]).unwrap();
        c.add_face(&[ids[1], ids[0], ids[4]]).unwrap();
        let body = c.limit_brep().unwrap();
        assert_eq!(body.faces().len(), 7);
        assert_eq!(body.edges().len(), 19);
        assert_eq!(
            body.edges()
                .into_iter()
                .filter(|&e| body.topology().edge_faces(e).len() == 1)
                .count(),
            10
        );
        assert!(body.faces().into_iter().all(|id| body.is_double_sided(id)));
    }
}
