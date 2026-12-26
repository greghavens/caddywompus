//! `brep_build.rs`: a general boundary builder for the sketch-driven
//! computes whose results carry curved faces (M-Z §9.1 revolve, §9.4 shell,
//! §9.5 ruled surface).
//!
//! The caller creates vertices, edges with their curves, shells and faces
//! with loops of oriented edge uses; vertices closer than the point
//! tolerance are merged. [`BodyBuilder::finish`] runs the structural checks
//! of `cw-topology` on the result.

use cw_geom::{Arc3D, Circle3D, Curve3D, Line3D, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};
use cw_topology::{EdgeId, FaceId, LumpId, ShellId, Topology, VertexId, validity};

use crate::error::FeatureError;
use crate::polyhedral::POINT_TOL;

/// The builder: one body with one lump.
pub(crate) struct BodyBuilder {
    topo: Topology,
    lump: LumpId,
    vertices: Vec<(Point3, VertexId)>,
}

fn failed(what: &'static str) -> FeatureError {
    FeatureError::InternalValidation(what)
}

impl BodyBuilder {
    /// A builder holding one empty body.
    pub(crate) fn new() -> Result<Self, FeatureError> {
        let mut topo = Topology::new();
        let body = topo.add_body();
        let lump = topo
            .add_lump(body)
            .map_err(|_| failed("the built body has no lump slot"))?;
        Ok(Self {
            topo,
            lump,
            vertices: Vec::new(),
        })
    }

    /// The vertex at `p` (merged with an existing one under the point
    /// tolerance).
    pub(crate) fn vertex(&mut self, p: Point3) -> VertexId {
        if let Some((_, id)) = self
            .vertices
            .iter()
            .find(|(q, _)| (*q - p).length() <= POINT_TOL * 10.0)
        {
            return *id;
        }
        let id = self.topo.add_vertex(p);
        self.vertices.push((p, id));
        id
    }

    /// An edge along `curve` from `a` to `b` (the curve runs from `a` to
    /// `b`; a closed curve uses one vertex at both ends).
    pub(crate) fn edge(
        &mut self,
        curve: Curve3D,
        a: VertexId,
        b: VertexId,
    ) -> Result<EdgeId, FeatureError> {
        self.topo
            .add_edge(curve, a, b)
            .map_err(|_| failed("a built edge failed"))
    }

    /// A degenerate edge (no curve) with `v` at both ends, as at a cone apex.
    pub(crate) fn degenerate_edge(&mut self, v: VertexId) -> Result<EdgeId, FeatureError> {
        self.topo
            .add_degenerate_edge(v)
            .map_err(|_| failed("a built edge failed"))
    }

    /// A straight edge between two points.
    pub(crate) fn line(&mut self, a: Point3, b: Point3) -> Result<EdgeId, FeatureError> {
        let curve = line_curve(a, b)?;
        let (va, vb) = (self.vertex(a), self.vertex(b));
        self.edge(curve, va, vb)
    }

    /// A circular arc edge about `center` and `axis` from `a` to `b`,
    /// counter-clockwise about `axis`.
    pub(crate) fn arc(
        &mut self,
        center: Point3,
        axis: Vector3,
        a: Point3,
        b: Point3,
    ) -> Result<EdgeId, FeatureError> {
        let curve = arc_curve(center, axis, a, b)?;
        let (va, vb) = (self.vertex(a), self.vertex(b));
        self.edge(curve, va, vb)
    }

    /// A full circle edge about `center` and `axis`; returns the edge and
    /// its start point.
    pub(crate) fn circle(
        &mut self,
        center: Point3,
        axis: Vector3,
        radius: f64,
    ) -> Result<(EdgeId, Point3), FeatureError> {
        let (curve, start) = circle_curve(center, axis, radius)?;
        let v = self.vertex(start);
        Ok((self.edge(curve, v, v)?, start))
    }

    /// A full circle edge through `start` about `center` and `axis`.
    pub(crate) fn circle_through(
        &mut self,
        center: Point3,
        axis: Vector3,
        start: Point3,
    ) -> Result<EdgeId, FeatureError> {
        let curve = arc_curve_full(center, axis, start)?;
        let v = self.vertex(start);
        self.edge(curve, v, v)
    }

    /// A shell of the body.
    pub(crate) fn shell(&mut self, closed: bool, void: bool) -> Result<ShellId, FeatureError> {
        let shell = self
            .topo
            .add_shell(self.lump, closed)
            .map_err(|_| failed("the built lump has no shell slot"))?;
        if void {
            self.topo.parts_mut().shells[shell.index() as usize].void = true;
        }
        Ok(shell)
    }

    /// A face on `surface` with loops of oriented edge uses (`true` runs
    /// along the edge's curve).
    pub(crate) fn face(
        &mut self,
        shell: ShellId,
        surface: Surface,
        loops: &[Vec<(EdgeId, bool)>],
    ) -> Result<FaceId, FeatureError> {
        let face = self
            .topo
            .add_face(surface, shell)
            .map_err(|_| failed("a built face failed"))?;
        for l in loops {
            let loop_id = self
                .topo
                .add_loop(face)
                .map_err(|_| failed("a built loop failed"))?;
            for &(edge, forward) in l {
                self.topo
                    .add_coedge(edge, loop_id, forward)
                    .map_err(|_| failed("a built co-edge failed"))?;
            }
        }
        Ok(face)
    }

    /// The topology built so far.
    pub(crate) fn topology(&self) -> &Topology {
        &self.topo
    }

    /// Record the radius needed by a merged seam before checking the body.
    pub(crate) fn vertex_gap(&mut self, vertex: VertexId, gap: f64) {
        if gap > validity::RESOLUTION {
            let radius = &mut self.topo.parts_mut().vertices[vertex.index() as usize].tolerance;
            *radius = Some(radius.unwrap_or(0.).max(gap));
        }
    }

    pub(crate) fn edge_gap(&mut self, edge: EdgeId, gap: f64) {
        if gap > validity::RESOLUTION {
            self.topo.parts_mut().edges[edge.index() as usize].tolerance = Some(gap);
        }
    }

    /// Marks `face` as running against its surface's normal.
    pub(crate) fn reverse_face(&mut self, face: FaceId) -> Result<(), FeatureError> {
        self.topo
            .set_face_reversed(face, true)
            .map_err(|_| failed("a built face failed"))
    }

    /// The built topology, after the structural checks.
    ///
    /// # Errors
    /// Code 2 when the result fails structural validity.
    pub(crate) fn finish(self) -> Result<Topology, FeatureError> {
        // A sphere, a torus or a surface of revolution closed in both
        // directions closes on itself: a face covering all of it
        // has no boundary and so no loops, and a shell of such faces is
        // closed without edges.
        let whole = |face: &cw_topology::Face| {
            face.loops.is_empty()
                && matches!(
                    face.surface,
                    Surface::Sphere(_) | Surface::Torus(_) | Surface::Nurbs(_)
                )
        };
        let parts = self.topo.parts();
        let problems: Vec<_> = validity::check(&self.topo)
            .into_iter()
            .filter(|p| match p {
                cw_topology::TopologyError::FaceWithoutLoops { index } => {
                    !parts.faces.get(*index as usize).is_some_and(whole)
                }
                cw_topology::TopologyError::ClosedShellWithBoundary { index } => {
                    !parts.shells.get(*index as usize).is_some_and(|shell| {
                        !shell.faces.is_empty()
                            && shell
                                .faces
                                .iter()
                                .all(|f| parts.faces.get(f.index() as usize).is_some_and(whole))
                    })
                }
                _ => true,
            })
            .collect();
        if !problems.is_empty() {
            debug_assert!(problems.is_empty(), "{problems:?}");
            return Err(failed("the built body failed structural validity"));
        }
        Ok(self.topo)
    }

    /// A face without loops: a whole sphere, torus or doubly closed surface.
    pub(crate) fn closed_face(
        &mut self,
        shell: ShellId,
        surface: Surface,
    ) -> Result<FaceId, FeatureError> {
        self.topo
            .add_face(surface, shell)
            .map_err(|_| failed("a built face failed"))
    }

    /// The topology without the checks (for diagnostics in tests).
    #[cfg(test)]
    pub(crate) fn problems(&self) -> Vec<cw_topology::TopologyError> {
        validity::check(&self.topo)
    }
}

/// A straight curve from `a` to `b`.
pub(crate) fn line_curve(a: Point3, b: Point3) -> Result<Curve3D, FeatureError> {
    Line3D::create(a, b)
        .map(Curve3D::Line)
        .map_err(|_| failed("a built line edge failed"))
}

/// The counter-clockwise angle about `axis` from `u` to `w`, in (0, 2π].
pub(crate) fn ccw_angle(axis: Vector3, u: Vector3, w: Vector3) -> f64 {
    let mut a = axis.dot(u.cross(w)).atan2(u.dot(w));
    if a <= 1e-12 {
        a += std::f64::consts::TAU;
    }
    a
}

/// The arc about `center` and `axis` from `a` to `b`, counter-clockwise
/// about `axis`.
pub(crate) fn arc_curve(
    center: Point3,
    axis: Vector3,
    a: Point3,
    b: Point3,
) -> Result<Curve3D, FeatureError> {
    let axis = axis
        .try_normalized()
        .ok_or(failed("an arc axis has no direction"))?;
    let ra = a - center;
    let radius = ra.length();
    let reference = ra.try_normalized().ok_or(failed("an arc has no radius"))?;
    let sweep = ccw_angle(axis, ra, b - center);
    Arc3D::create_by_center(center, axis, reference, radius, 0.0, sweep)
        .map(Curve3D::Arc)
        .map_err(|_| failed("a built arc edge failed"))
}

/// A full circle about `center` and `axis` starting at `start` (an arc of a
/// whole turn).
pub(crate) fn arc_curve_full(
    center: Point3,
    axis: Vector3,
    start: Point3,
) -> Result<Curve3D, FeatureError> {
    let axis = axis
        .try_normalized()
        .ok_or(failed("a circle axis has no direction"))?;
    let r = start - center;
    let radius = r.length();
    let reference = r.try_normalized().ok_or(failed("a circle has no radius"))?;
    Arc3D::create_by_center(center, axis, reference, radius, 0.0, std::f64::consts::TAU)
        .map(Curve3D::Arc)
        .map_err(|_| failed("a built circle edge failed"))
}

/// A full circle about `center` and `axis` with its start point: half a turn from the
/// circle's reference direction, where the reference modeller's full circles start
/// (their parameters run from −π to π; an extruded circle's vertex lies there).
pub(crate) fn circle_curve(
    center: Point3,
    axis: Vector3,
    radius: f64,
) -> Result<(Curve3D, Point3), FeatureError> {
    let circle = Circle3D::create_by_center(center, axis, radius)
        .map_err(|_| failed("a built circle edge failed"))?
        .with_range_start(-std::f64::consts::PI);
    let curve = Curve3D::Circle(circle);
    let start = curve
        .point_at(curve.parameter_range().start)
        .map_err(|_| failed("a built circle does not evaluate"))?;
    Ok((curve, start))
}

/// Rotates `p` about the line through `origin` along unit `axis` by `angle`
/// (right-handed).
pub(crate) fn rotate_about(p: Point3, origin: Point3, axis: Vector3, angle: f64) -> Point3 {
    let v = p - origin;
    let (s, c) = angle.sin_cos();
    let along = axis * v.dot(axis);
    let rotated = along + (v - along) * c + axis.cross(v) * s;
    origin + rotated
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::eval::CurveEvaluator;

    /// The start and end points of a curve.
    pub(crate) fn curve_ends(curve: &Curve3D) -> Option<(Point3, Point3)> {
        let range = curve.parameter_range();
        Some((
            curve.point_at(range.start).ok()?,
            curve.point_at(range.end).ok()?,
        ))
    }
    use cw_geom::{Cylinder, Plane};

    #[test]
    fn a_closed_cylinder_builds_from_two_circles() {
        let mut b = BodyBuilder::new().unwrap();
        let z = Vector3::new(0.0, 0.0, 1.0);
        let bottom = b
            .circle_through(Point3::new(0.0, 0.0, 0.0), z, Point3::new(1.0, 0.0, 0.0))
            .unwrap();
        let top = b
            .circle_through(Point3::new(0.0, 0.0, 2.0), z, Point3::new(1.0, 0.0, 2.0))
            .unwrap();
        let shell = b.shell(true, false).unwrap();
        let cyl = Cylinder::create(Point3::new(0.0, 0.0, 0.0), z, 1.0).unwrap();
        b.face(
            shell,
            Surface::Cylinder(cyl),
            &[vec![(bottom, true)], vec![(top, false)]],
        )
        .unwrap();
        b.face(
            shell,
            Surface::Plane(Plane::create(Point3::new(0.0, 0.0, 0.0), -z).unwrap()),
            &[vec![(bottom, false)]],
        )
        .unwrap();
        b.face(
            shell,
            Surface::Plane(Plane::create(Point3::new(0.0, 0.0, 2.0), z).unwrap()),
            &[vec![(top, true)]],
        )
        .unwrap();
        assert!(b.problems().is_empty(), "{:?}", b.problems());
    }

    #[test]
    fn rotation_is_right_handed() {
        let p = rotate_about(
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            std::f64::consts::FRAC_PI_2,
        );
        assert!((p - Point3::new(0.0, 1.0, 0.0)).length() < 1e-12);
        let arc = arc_curve(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let (a, b) = curve_ends(&arc).unwrap();
        assert!((a - Point3::new(1.0, 0.0, 0.0)).length() < 1e-12);
        assert!((b - Point3::new(0.0, 1.0, 0.0)).length() < 1e-12);
    }
}
