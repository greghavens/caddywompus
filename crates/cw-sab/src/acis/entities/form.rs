//! The neutral body form the ACIS records are written from and read into: a body
//! flattened to vertex, edge and face arrays with face senses and loop directions
//! stated explicitly.
//!
//! Conventions of the form: a face's material normal is its surface normal when
//! `same_sense` is true and the opposite otherwise; every loop runs with the face on its
//! left seen against the material normal (the outer loop counter-clockwise, holes
//! clockwise).

use cw_geom::{Curve3D, Surface};
use cw_math::Point3;
use cw_math::eval::CurveEvaluator;

/// An edge: its curve and the indices of its end vertices. The edge runs from `start`
/// to `end` along the curve's increasing parameter.
#[derive(Clone, Debug, PartialEq)]
pub struct XEdge {
    /// The curve.
    pub curve: Curve3D,
    /// The start vertex.
    pub start: usize,
    /// The end vertex.
    pub end: usize,
    /// A zero-length pole edge (the curve is a stand-in).
    pub degenerate: bool,
    /// The parameters the stored edge gives its `start` and `end` vertex, when the
    /// file records them.
    pub params: Option<(f64, f64)>,
    /// The discontinuities the stored curve records (parameter and order, 1 to 3), when it
    /// records them: an intersection curve's own, which its fitted approximation's knots
    /// need not show.
    pub discontinuities: Option<Vec<(f64, u8)>>,
}

/// One use of an edge in a loop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct XCoedge {
    /// The edge index.
    pub edge: usize,
    /// True when the loop runs along the edge.
    pub forward: bool,
}

/// A face.
#[derive(Clone, Debug, PartialEq)]
pub struct XFace {
    /// The surface.
    pub surface: Surface,
    /// True when the material normal is the surface normal.
    pub same_sense: bool,
    /// The loops, outer first; each runs with the face on its left.
    pub loops: Vec<Vec<XCoedge>>,
    /// The exact parameterization of a rolling-ball blend whose surface is its fitted
    /// spline, when the face was read from a stored body that records one.
    pub blend: Option<cw_geom::blend::RollingBall>,
}

/// A shell.
#[derive(Clone, Debug, PartialEq)]
pub struct XShell {
    /// The faces.
    pub faces: Vec<XFace>,
    /// True for a closed shell.
    pub closed: bool,
}

/// A body in exchange form.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct XBody {
    /// The vertex positions.
    pub vertices: Vec<Point3>,
    /// The edges.
    pub edges: Vec<XEdge>,
    /// The lumps, each a list of shells (the first one outer).
    pub lumps: Vec<Vec<XShell>>,
    /// The wires: chains of edges that bound no face, each in a lump of its own.
    pub wires: Vec<Vec<XCoedge>>,
}

impl XBody {
    /// A body of one wire along `curve`; `None` for a curve without ends, or one of no
    /// length.
    #[must_use]
    pub fn wire(curve: &Curve3D) -> Option<Self> {
        if matches!(curve, Curve3D::InfiniteLine(_)) {
            return None;
        }
        let r = curve.parameter_range();
        let at = |t: f64| curve.evaluate(t, 0).ok().map(|d| d.point);
        let (a, b) = (at(r.start)?, at(r.end)?);
        // Ends closer than the kernel's resolution are one vertex.
        let closed = a.distance_to(b) <= 1e-6;
        // A closed curve may pass its start again on the way: its length tells it from a
        // point.
        if closed
            && curve
                .length_between(r.start, r.end)
                .is_ok_and(|length| length <= 1e-6)
        {
            return None;
        }
        Some(Self {
            vertices: if closed { vec![a] } else { vec![a, b] },
            edges: vec![XEdge {
                curve: curve.clone(),
                start: 0,
                end: usize::from(!closed),
                degenerate: false,
                params: None,
                discontinuities: None,
            }],
            lumps: Vec::new(),
            wires: vec![vec![XCoedge {
                edge: 0,
                forward: true,
            }]],
        })
    }

    /// A body of one wire that stands on a single point: an edge without a curve.
    #[must_use]
    pub fn wire_point(p: Point3) -> Option<Self> {
        let along = cw_geom::Line3D::create(p, p + cw_math::Vector3::new(1.0, 0.0, 0.0)).ok()?;
        Some(Self {
            vertices: vec![p],
            edges: vec![XEdge {
                curve: Curve3D::Line(along),
                start: 0,
                end: 0,
                degenerate: true,
                params: None,
                discontinuities: None,
            }],
            lumps: Vec::new(),
            wires: vec![vec![XCoedge {
                edge: 0,
                forward: true,
            }]],
        })
    }

    /// True when every shell is closed.
    #[must_use]
    pub fn is_solid(&self) -> bool {
        !self.lumps.is_empty() && self.lumps.iter().flatten().all(|s| s.closed)
    }

    /// The points of a face for sizing a surface patch: its vertices and samples of
    /// its edges.
    #[must_use]
    pub fn face_points(&self, face: &XFace) -> Vec<Point3> {
        let mut pts = Vec::new();
        for c in face.loops.iter().flatten() {
            let e = &self.edges[c.edge];
            pts.push(self.vertices[e.start]);
            pts.push(self.vertices[e.end]);
            if !e.degenerate {
                pts.extend(sample_edge(e, &self.vertices));
            }
        }
        pts
    }
}

/// The curve parameters of an edge's start and end vertex, the end past the start (a
/// closed edge spans one period); `None` when a vertex is off the curve.
#[must_use]
pub fn edge_span(e: &XEdge, vertices: &[Point3]) -> Option<(f64, f64)> {
    let c = &e.curve;
    let (p0, p1) = (vertices[e.start], vertices[e.end]);
    let (Ok(mut t0), Ok(mut t1)) = (c.parameter_at_point(p0), c.parameter_at_point(p1)) else {
        return None;
    };
    if let Some(period) = c.period() {
        if e.start == e.end {
            t0 = c.parameter_range().start;
            t1 = t0 + period;
        } else if t1 <= t0 {
            t1 += period;
        }
    } else if e.start == e.end {
        let r = c.parameter_range();
        (t0, t1) = (r.start, r.end);
    }
    Some((t0, t1))
}

/// Points along an edge between its vertices.
pub(crate) fn sample_edge(e: &XEdge, vertices: &[Point3]) -> Vec<Point3> {
    let c = &e.curve;
    let Some((t0, t1)) = edge_span(e, vertices) else {
        return Vec::new();
    };
    (1..8)
        .filter_map(|k| {
            let t = t0 + (t1 - t0) * f64::from(k) / 8.0;
            c.evaluate(t, 0).ok().map(|d| d.point)
        })
        .collect()
}
