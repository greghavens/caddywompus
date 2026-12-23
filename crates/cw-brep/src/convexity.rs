//! Edge convexity (`BRepBody.concaveEdges` / `BRepBody.convexEdges`) and the dihedral
//! angle between an edge's two faces, as the kernel classifies them.
//!
//! At a point of the edge the kernel takes the unit normals `n1` of the face of the
//! edge's first co-edge and `n2` of the face of its partner (each on the face's own
//! side), and the unit tangent `t` along which the first co-edge runs. The triple
//! product `f = (n1 × n2)·t` is the sine of the dihedral turn: within the tangent
//! tolerance (the sine of one degree) the faces meet tangentially when the normals agree
//! and fold back on each other (a knife edge) when they oppose; otherwise the edge is
//! convex where `f` is positive and concave where it is negative. An edge whose class is
//! the same all along has that class; one whose class changes along it is mixed; an
//! edge without exactly two faces has no convexity.

use cw_math::Vector3;
use cw_math::eval::{CurveEvaluator, EvalError, SurfaceEvaluator};
use cw_topology::{EdgeId, FaceId};

use crate::body::BRepBody;

/// The kernel's default tangent tolerance: the sine of one degree.
pub const TANGENT_TOLERANCE: f64 = 0.017_452_406_437_283_51;

/// Points along the edge at which its class is evaluated.
const CONVEXITY_SAMPLES: usize = 16;

/// The convexity class of an edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeConvexity {
    /// The edge does not join exactly two faces.
    Unknown,
    /// The class changes along the edge.
    Mixed,
    /// The faces meet tangentially all along the edge.
    Tangent,
    /// The faces fold back on each other all along the edge.
    Knife,
    /// The faces meet convexly all along the edge.
    Convex,
    /// The faces meet concavely all along the edge.
    Concave,
}

/// The two faces of an edge with the co-edge directions: the first co-edge's face and
/// whether it runs along the edge, and the partner's face.
fn edge_sides(body: &BRepBody, edge: EdgeId) -> Option<(FaceId, bool, FaceId)> {
    let topo = body.topology();
    let coedges = topo.edge_coedges(edge);
    if coedges.len() != 2 {
        return None;
    }
    let first = topo.coedge(coedges[0])?;
    let second = topo.coedge(coedges[1])?;
    let f1 = topo.loop_(first.in_loop)?.face;
    let f2 = topo.loop_(second.in_loop)?.face;
    Some((f1, first.forward, f2))
}

impl BRepBody {
    /// The unit normal of the face in topology slot `slot` at a point on it, on the
    /// face's own side.
    fn face_side_normal(&self, slot: FaceId, p: cw_math::Point3) -> Result<Vector3, EvalError> {
        let face = self.topology().face(slot).ok_or(EvalError::NoSolution)?;
        let n = face.surface.normal_at_point(p)?.normalized();
        Ok(if self.slot_is_param_reversed(slot) {
            -n
        } else {
            n
        })
    }

    /// `(n1 × n2)·t` and `n1·n2` at curve parameter `t` of the edge, or `None` for an
    /// edge without exactly two faces.
    fn edge_turn(&self, edge: EdgeId, t: f64) -> Result<Option<(f64, f64)>, EvalError> {
        let Some((f1, forward, f2)) = edge_sides(self, edge) else {
            return Ok(None);
        };
        let curve = &self
            .topology()
            .edge(edge)
            .ok_or(EvalError::NoSolution)?
            .curve;
        let c = curve.evaluate(t, 1)?;
        let tangent = c.d1.normalized();
        let tangent = if forward { tangent } else { -tangent };
        let n1 = self.face_side_normal(f1, c.point)?;
        let n2 = self.face_side_normal(f2, c.point)?;
        Ok(Some((n1.cross(n2).dot(tangent), n1.dot(n2))))
    }

    /// The dihedral turn between the edge's two faces at curve parameter `t`, in
    /// radians: `atan2((n1 × n2)·t, n1·n2)`, positive where the edge is convex, zero
    /// where the faces meet tangentially; `None` for an edge without exactly two faces.
    ///
    /// # Errors
    /// An evaluation failure of the edge curve or a face surface.
    pub fn edge_dihedral_angle(&self, edge: EdgeId, t: f64) -> Result<Option<f64>, EvalError> {
        Ok(self.edge_turn(edge, t)?.map(|(sine, cosine)| {
            if sine == 0.0 && cosine == 0.0 {
                0.0
            } else {
                sine.atan2(cosine)
            }
        }))
    }

    /// The convexity class of an edge (see the module notes).
    ///
    /// # Errors
    /// An evaluation failure of the edge curve or a face surface.
    pub fn edge_convexity(&self, edge: EdgeId) -> Result<EdgeConvexity, EvalError> {
        let Some(e) = self.topology().edge(edge) else {
            return Ok(EdgeConvexity::Unknown);
        };
        if e.is_degenerate() || edge_sides(self, edge).is_none() {
            return Ok(EdgeConvexity::Unknown);
        }
        let range = e.curve.parameter_range();
        let mut class: Option<EdgeConvexity> = None;
        for k in 0..CONVEXITY_SAMPLES {
            let t = range.start
                + (range.end - range.start) * (k as f64 + 0.5) / CONVEXITY_SAMPLES as f64;
            let Some((sine, cosine)) = self.edge_turn(edge, t)? else {
                return Ok(EdgeConvexity::Unknown);
            };
            let here = if sine.abs() <= TANGENT_TOLERANCE {
                if cosine > 0.0 {
                    EdgeConvexity::Tangent
                } else {
                    EdgeConvexity::Knife
                }
            } else if sine > 0.0 {
                EdgeConvexity::Convex
            } else {
                EdgeConvexity::Concave
            };
            match class {
                None => class = Some(here),
                Some(c) if c == here => {}
                Some(_) => return Ok(EdgeConvexity::Mixed),
            }
        }
        Ok(class.unwrap_or(EdgeConvexity::Unknown))
    }

    /// `BRepBody.concaveEdges`: the edges that join two faces concavely all along, in
    /// the body's edge order.
    #[must_use]
    pub fn concave_edges(&self) -> Vec<EdgeId> {
        self.edges_of_class(EdgeConvexity::Concave)
    }

    /// `BRepBody.convexEdges`: the edges that join two faces convexly all along, in the
    /// body's edge order.
    #[must_use]
    pub fn convex_edges(&self) -> Vec<EdgeId> {
        self.edges_of_class(EdgeConvexity::Convex)
    }

    fn edges_of_class(&self, class: EdgeConvexity) -> Vec<EdgeId> {
        self.edges()
            .into_iter()
            .filter(|&e| self.edge_convexity(e).is_ok_and(|c| c == class))
            .collect()
    }
}
