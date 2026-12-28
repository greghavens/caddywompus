//! Conical entry on the complete round rim of a cylindrical bore.
use super::*;
use crate::conventions::{KERNEL_POINT_TOL, points_equal};
use cw_geom::{Circle3D, Cone, Curve3D, Surface};
use cw_math::{Point3, Vector3};

impl BRepBody {
    /// Widen a complete bore opening with a conical seat. The drill points
    /// into the material; the angle is the included angle in radians.
    /// Returns `None` if the seat would run past the straight wall or
    /// intersect another loop of the planar entry face.
    #[must_use]
    pub fn countersink(
        &self,
        entry: Point3,
        direction: Vector3,
        bore_radius: f64,
        outer_radius: f64,
        angle: f64,
    ) -> Option<Self> {
        if outer_radius <= bore_radius {
            return None;
        }
        self.taper_bore(entry, direction, bore_radius, outer_radius, angle)
    }

    /// Also allow a narrowing opening where the drill point breaks out.
    pub(crate) fn taper_bore(
        &self,
        entry: Point3,
        direction: Vector3,
        bore_radius: f64,
        outer_radius: f64,
        angle: f64,
    ) -> Option<Self> {
        if !((outer_radius - bore_radius).abs() > KERNEL_POINT_TOL
            && outer_radius > KERNEL_POINT_TOL
            && bore_radius > KERNEL_POINT_TOL
            && angle > KERNEL_POINT_TOL
            && angle < std::f64::consts::PI)
        {
            return None;
        }
        let d = direction.try_normalized()?;
        let height = (outer_radius - bore_radius).abs() / (0.5 * angle).tan();
        let shoulder = entry + d * height;
        let mut topo = self.topology().clone();
        let (slot, ring, other) =
            topo.parts()
                .faces
                .iter()
                .enumerate()
                .find_map(|(slot, face)| {
                    let Surface::Cylinder(side) = &face.surface else {
                        return None;
                    };
                    if (side.radius() - bore_radius).abs() > KERNEL_POINT_TOL
                        || face.loops.len() != 2
                    {
                        return None;
                    }
                    let [a, b] = [face.loops[0], face.loops[1]].map(|id| ring_at(&topo, id));
                    let (a, b) = (a?, b?);
                    if points_equal(a, entry) && (b - shoulder).dot(d) > KERNEL_POINT_TOL {
                        Some((slot, face.loops[0], b))
                    } else if points_equal(b, entry) && (a - shoulder).dot(d) > KERNEL_POINT_TOL {
                        Some((slot, face.loops[1], a))
                    } else {
                        None
                    }
                })?;
        if (other - entry).cross(d).length() > KERNEL_POINT_TOL {
            return None;
        }
        let co = topo.coedge(topo.loop_coedges(ring)[0])?;
        let (rim, forward) = (co.edge, co.forward);
        let side = FaceId::new(u32::try_from(slot).ok()?);
        let cap = topo.edge_faces(rim).into_iter().find(|&f| f != side)?;
        let face = topo.face(cap)?;
        if !matches!(face.surface, Surface::Plane(_)) {
            return None;
        }
        for &boundary in &face.loops {
            for &co in topo.loop_coedges(boundary) {
                let e = topo.coedge(co)?.edge;
                if e == rim {
                    continue;
                }
                let edge = topo.edge(e)?;
                let distance = match &edge.curve {
                    Some(Curve3D::Line(_)) => {
                        let a = topo.vertex(edge.start)?.point;
                        let b = topo.vertex(edge.end)?.point;
                        let segment = b - a;
                        let at = (entry - a).dot(segment) / segment.dot(segment);
                        (entry - (a + segment * at.clamp(0., 1.))).length()
                    }
                    Some(Curve3D::Circle(c)) => ((entry - c.center()).length() - c.radius()).abs(),
                    _ => return None,
                };
                if distance <= outer_radius + KERNEL_POINT_TOL {
                    return None;
                }
            }
        }

        // Keep the entry ring shared with the planar cap. Its original
        // wall loop now belongs to the conical face.
        let face = &topo.parts().faces[slot];
        let shell = face.shell;
        let mut loops = face.loops.clone();
        let slope = (bore_radius - outer_radius).atan2(height);
        let cone = Cone::create(entry, d, outer_radius, slope).ok()?;
        let seat = topo.add_face(Surface::Cone(cone), shell).ok()?;
        topo.set_face_reversed(seat, true).ok()?;
        topo.parts_mut().loops[ring.index() as usize].face = seat;
        topo.parts_mut().faces[seat.index() as usize]
            .loops
            .push(ring);

        let edge = topo.edge(rim)?;
        let Some(Curve3D::Circle(mut circle)) = edge.curve.clone() else {
            return None;
        };
        let vertex = edge.start;
        let normal = circle.normal();
        let radial = (topo.vertex(vertex)?.point - entry).try_normalized()?;
        circle.set_radius(outer_radius).ok()?;
        topo.parts_mut().vertices[vertex.index() as usize].point = entry + radial * outer_radius;
        topo.parts_mut().edges[rim.index() as usize].curve = Some(Curve3D::Circle(circle));
        let waist = Circle3D::create_proper(shoulder, normal, bore_radius).ok()?;
        let v = topo.add_vertex(shoulder + waist.reference_vector() * bore_radius);
        let e = topo.add_edge(Curve3D::Circle(waist), v, v).ok()?;
        let lower = topo.add_loop(seat).ok()?;
        topo.add_coedge(e, lower, !forward).ok()?;
        let join = topo.add_loop(side).ok()?;
        topo.add_coedge(e, join, forward).ok()?;
        let parts = topo.parts_mut();
        loops.retain(|q| *q != ring);
        loops.push(join);
        parts.faces[slot].loops = loops;
        topo.rebuild_index();
        let result = self.with_edited_topology(topo);
        result.validate().is_empty().then_some(result)
    }
}

fn ring_at(t: &Topology, id: LoopId) -> Option<Point3> {
    let [co] = t.loop_coedges(id) else {
        return None;
    };
    match &t.edge(t.coedge(*co)?.edge)?.curve {
        Some(Curve3D::Circle(c)) => Some(c.center()),
        _ => None,
    }
}
