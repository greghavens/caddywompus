//! The curves of a sheet-metal flat pattern for 2D export: the outline of the flat body
//! seen from above, split into its outer profile and its inner profiles, and the bend
//! centre and bend extent lines, all on the XY plane (translators-and-derivatives.md
//! §11.2).
//!
//! The outline is what a top view of the whole body shows as the boundary of its
//! shadow: every edge is projected onto the XY plane, edges that project onto the same
//! curve count once, and a projected edge belongs to the outline when the body's shadow
//! lies on one side of it only. The outline pieces must close into the loops of exactly
//! one region: its outer loop gives the outer profile, every other loop an inner one.

use cw_brep::BRepBody;
use cw_geom::{Curve3D, Line3D};
use cw_math::{CurveEvaluator, Matrix4, Point3, Vector3};
use cw_nurbs::NurbsCurve3;

use super::exchange::{XBody, XEdge, edge_span, from_body, trim_curve};
use crate::error::{Result, TranslatorError};

/// The distance (cm) within which two points are the same: the kernel's resolution.
pub const RESOLUTION: f64 = 1e-6;

/// The curves of a flat pattern, on the XY plane, in centimetres.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FlatPatternCurves {
    /// The outer profile, in loop order.
    pub outer: Vec<Curve3D>,
    /// The inner profiles, loop after loop.
    pub inner: Vec<Curve3D>,
    /// The bend centre lines.
    pub bend_centre: Vec<Curve3D>,
    /// The bend extent lines.
    pub bend_extent: Vec<Curve3D>,
    /// The text of the pattern's sketches, as outline curves.
    pub text: Vec<Curve3D>,
}

impl FlatPatternCurves {
    /// The curves of a flat body with its bend centre and extent line bodies, and the
    /// text curves of the pattern's sketches (each list with its sketch transform).
    ///
    /// # Errors
    /// The outline cannot be found (see [`outline_profiles`]) or a curve cannot be
    /// projected.
    pub fn extract(
        flat_body: &BRepBody,
        bend_bodies: &[&BRepBody],
        extent_bodies: &[&BRepBody],
        text: &[(Matrix4, Vec<Curve3D>)],
    ) -> Result<Self> {
        let (outer, inner) = outline_profiles(flat_body)?;
        let lines = |bodies: &[&BRepBody]| -> Result<Vec<Curve3D>> {
            let mut all = Vec::new();
            for b in bodies {
                for id in b.edges() {
                    let Some(e) = b.edge(id) else {
                        continue;
                    };
                    let (Some(v0), Some(v1)) = (b.vertex(e.start), b.vertex(e.end)) else {
                        continue;
                    };
                    let Some(curve) = e.curve.as_ref() else {
                        continue;
                    };
                    let c = trim_curve(curve, v0.point, v1.point, e.start == e.end)?;
                    if let Some(c) = project_to_xy(&c) {
                        all.push(c);
                    }
                }
            }
            Ok(dedupe(all))
        };
        let mut text_curves = Vec::new();
        for (m, curves) in text {
            for c in curves {
                let mut c = c.clone();
                c.transform_by(m)
                    .map_err(|e| TranslatorError::failed(format!("sketch text: {e}")))?;
                if let Some(p) = project_to_xy(&c) {
                    text_curves.push(p);
                }
            }
        }
        Ok(Self {
            outer,
            inner,
            bend_centre: lines(bend_bodies)?,
            bend_extent: lines(extent_bodies)?,
            text: text_curves,
        })
    }

    /// The curves of a sheet-metal flat pattern: its flat body, bend lines body and
    /// extent lines body.
    ///
    /// # Errors
    /// The pattern has no flat body, or as for [`FlatPatternCurves::extract`].
    pub fn from_flat_pattern(
        pattern: &cw_sheetmetal::flatpattern::FlatPattern,
        text: &[(Matrix4, Vec<Curve3D>)],
    ) -> Result<Self> {
        let body = pattern
            .flat_body()
            .ok_or_else(|| TranslatorError::invalid("the flat pattern has no flat body"))?;
        let bends: Vec<&BRepBody> = pattern.bend_lines_body().into_iter().collect();
        let extents: Vec<&BRepBody> = pattern.extent_lines_body().into_iter().collect();
        Self::extract(body, &bends, &extents, text)
    }
}

/// The bounded curve of an edge between its vertices; `None` for a pole edge.
fn edge_curve(e: &XEdge, x: &XBody) -> Result<Option<Curve3D>> {
    if e.degenerate {
        return Ok(None);
    }
    let closed = e.start == e.end;
    trim_curve(&e.curve, x.vertices[e.start], x.vertices[e.end], closed).map(Some)
}

/// Points along a bounded curve, both ends included.
fn samples(c: &Curve3D, n: usize) -> Vec<Point3> {
    let r = c.parameter_range();
    (0..=n)
        .filter_map(|k| {
            let t = r.start + (r.end - r.start) * k as f64 / n as f64;
            c.evaluate(t, 0).ok().map(|d| d.point)
        })
        .collect()
}

fn flat(p: Point3) -> Point3 {
    Point3::new(p.x, p.y, 0.0)
}

/// The orthogonal projection of a bounded curve onto the XY plane; `None` when it
/// shrinks to a point (an edge seen end-on). Curves in planes parallel to XY keep their
/// kind; others become NURBS with flattened control points.
#[must_use]
pub fn project_to_xy(c: &Curve3D) -> Option<Curve3D> {
    let pts = samples(c, 16);
    let first = flat(*pts.first()?);
    if pts
        .iter()
        .all(|p| flat(*p).distance_to(first) <= RESOLUTION)
    {
        return None;
    }
    let level = |normal: Vector3| normal.x.abs() <= 1e-12 && normal.y.abs() <= 1e-12;
    let shift = |c: &Curve3D, z: f64| {
        let mut c = c.clone();
        c.transform_by(&Matrix4::from_translation(Vector3::new(0.0, 0.0, -z)))
            .ok()
            .map(|()| c)
    };
    match c {
        Curve3D::Line(l) => Line3D::create(flat(l.start_point()), flat(l.end_point()))
            .ok()
            .map(Curve3D::Line),
        Curve3D::Arc(a) if level(a.normal()) => shift(c, a.center().z),
        Curve3D::Circle(a) if level(a.normal()) => shift(c, a.center().z),
        Curve3D::Ellipse(a) if level(a.normal()) => shift(c, a.center().z),
        Curve3D::EllipticalArc(a) if level(a.normal()) => shift(c, a.center().z),
        Curve3D::Polyline(p) => {
            cw_geom::Polyline3D::create(p.points().iter().map(|q| flat(*q)).collect::<Vec<_>>())
                .ok()
                .map(Curve3D::Polyline)
        }
        _ => {
            let n = c.as_nurbs_curve().ok()?;
            let cps: Vec<Point3> = n.control_points().iter().map(|q| flat(*q)).collect();
            let nc = match n.weights() {
                Some(w) => {
                    NurbsCurve3::create_rational(&cps, n.degree(), n.knots(), &w, false).ok()?
                }
                None => {
                    NurbsCurve3::create_non_rational(&cps, n.degree(), n.knots(), false).ok()?
                }
            };
            Some(Curve3D::Nurbs(nc))
        }
    }
}

fn ends(c: &Curve3D) -> (Point3, Point3, Point3) {
    let r = c.parameter_range();
    let at = |t: f64| c.evaluate(t, 0).map_or(Point3::ORIGIN, |d| d.point);
    (at(r.start), at(r.end), at(0.5 * (r.start + r.end)))
}

/// Drops every curve whose ends (either way round) and midpoint match an earlier one.
fn dedupe(curves: Vec<Curve3D>) -> Vec<Curve3D> {
    let mut kept: Vec<(Curve3D, (Point3, Point3, Point3))> = Vec::new();
    for c in curves {
        let (a, b, m) = ends(&c);
        let same = |p: Point3, q: Point3| p.distance_to(q) <= RESOLUTION;
        if kept.iter().any(|(_, (ka, kb, km))| {
            same(m, *km) && ((same(a, *ka) && same(b, *kb)) || (same(a, *kb) && same(b, *ka)))
        }) {
            continue;
        }
        kept.push((c, (a, b, m)));
    }
    kept.into_iter().map(|(c, _)| c).collect()
}

/// A polygon on the XY plane for inside tests.
type Ring = Vec<(f64, f64)>;

fn inside(rings: &[Ring], x: f64, y: f64) -> bool {
    let mut odd = false;
    for r in rings {
        let n = r.len();
        for i in 0..n {
            let (x0, y0) = r[i];
            let (x1, y1) = r[(i + 1) % n];
            if (y0 > y) != (y1 > y) && x < x0 + (y - y0) / (y1 - y0) * (x1 - x0) {
                odd = !odd;
            }
        }
    }
    odd
}

fn signed_area(r: &Ring) -> f64 {
    let n = r.len();
    (0..n)
        .map(|i| {
            let (x0, y0) = r[i];
            let (x1, y1) = r[(i + 1) % n];
            x0 * y1 - x1 * y0
        })
        .sum::<f64>()
        / 2.0
}

/// The shadow of the body: the regions of its faces that lie flat (parallel to XY),
/// each as the rings of its loops.
fn shadow(x: &XBody) -> Vec<Vec<Ring>> {
    let mut regions = Vec::new();
    for face in x.lumps.iter().flatten().flat_map(|s| &s.faces) {
        let pts = x.face_points(face);
        let Some(z0) = pts.first().map(|p| p.z) else {
            continue;
        };
        if pts.iter().any(|p| (p.z - z0).abs() > RESOLUTION) {
            continue;
        }
        let mut rings = Vec::new();
        for lp in &face.loops {
            let mut ring = Ring::new();
            for c in lp {
                let e = &x.edges[c.edge];
                if e.degenerate {
                    continue;
                }
                let Some((t0, t1)) = edge_span(e, &x.vertices) else {
                    continue;
                };
                let mut ts: Vec<f64> = (0..32)
                    .map(|k| t0 + (t1 - t0) * f64::from(k) / 32.0)
                    .collect();
                if !c.forward {
                    ts = (1..=32)
                        .map(|k| t1 - (t1 - t0) * f64::from(k) / 32.0)
                        .collect();
                }
                ring.extend(
                    ts.into_iter()
                        .filter_map(|t| e.curve.evaluate(t, 0).ok())
                        .map(|d| (d.point.x, d.point.y)),
                );
            }
            if ring.len() >= 3 {
                rings.push(ring);
            }
        }
        if !rings.is_empty() {
            regions.push(rings);
        }
    }
    regions
}

/// A projected outline piece with its ends.
#[derive(Clone, Debug)]
struct Piece {
    curve: Curve3D,
    a: Point3,
    b: Point3,
}

/// The outer and inner profiles of a body seen from above (+Z): the outline pieces in
/// loop order, the outer loop counter-clockwise and the inner loops clockwise, each
/// starting from its piece that comes first in the body's edge order.
///
/// # Errors
/// The body has no flat faces or no outline, the outline does not close, or its loops
/// do not bound exactly one region.
pub fn outline_profiles(body: &BRepBody) -> Result<(Vec<Curve3D>, Vec<Curve3D>)> {
    outline_of(&from_body(body)?)
}

/// [`outline_profiles`] of a body in exchange form.
fn outline_of(x: &XBody) -> Result<(Vec<Curve3D>, Vec<Curve3D>)> {
    let regions = shadow(x);
    if regions.is_empty() {
        return Err(TranslatorError::failed("the flat body has no flat faces"));
    }
    let in_shadow = |px: f64, py: f64| regions.iter().any(|rings| inside(rings, px, py));
    let mut projected = Vec::new();
    for e in &x.edges {
        if let Some(c) = edge_curve(e, x)?.and_then(|c| project_to_xy(&c)) {
            projected.push(c);
        }
    }
    let mut pieces = Vec::new();
    for c in dedupe(projected) {
        let r = c.parameter_range();
        let tm = 0.5 * (r.start + r.end);
        let (Ok(d), (a, b, _)) = (c.evaluate(tm, 1), ends(&c)) else {
            continue;
        };
        let t = Vector3::new(d.d1.x, d.d1.y, 0.0);
        let len = t.length();
        if len <= 1e-15 {
            continue;
        }
        let n = Vector3::new(-t.y / len, t.x / len, 0.0);
        let eps = 1e-4;
        let m = d.point;
        let left = in_shadow(m.x + n.x * eps, m.y + n.y * eps);
        let right = in_shadow(m.x - n.x * eps, m.y - n.y * eps);
        if left != right {
            pieces.push(Piece { curve: c, a, b });
        }
    }
    if pieces.is_empty() {
        return Err(TranslatorError::failed("the flat body has no outline"));
    }
    // Join the pieces into loops.
    let same = |p: Point3, q: Point3| p.distance_to(q) <= RESOLUTION;
    let mut used = vec![false; pieces.len()];
    let mut loops: Vec<Vec<(usize, bool)>> = Vec::new();
    for first in 0..pieces.len() {
        if used[first] {
            continue;
        }
        used[first] = true;
        let start = pieces[first].a;
        let mut at = pieces[first].b;
        let mut lp = vec![(first, true)];
        while !same(at, start) {
            let next = (0..pieces.len())
                .find(|&i| !used[i] && (same(pieces[i].a, at) || same(pieces[i].b, at)));
            let Some(i) = next else {
                return Err(TranslatorError::failed(
                    "the flat pattern outline does not close",
                ));
            };
            used[i] = true;
            let forward = same(pieces[i].a, at);
            at = if forward { pieces[i].b } else { pieces[i].a };
            lp.push((i, forward));
        }
        loops.push(lp);
    }
    // The rings of the loops in their running direction.
    let rings: Vec<Ring> = loops
        .iter()
        .map(|lp| {
            let mut ring = Ring::new();
            for &(i, forward) in lp {
                let mut pts = samples(&pieces[i].curve, 32);
                if !forward {
                    pts.reverse();
                }
                pts.pop();
                ring.extend(pts.into_iter().map(|p| (p.x, p.y)));
            }
            ring
        })
        .collect();
    let outer = (0..loops.len())
        .max_by(|&i, &j| {
            signed_area(&rings[i])
                .abs()
                .total_cmp(&signed_area(&rings[j]).abs())
        })
        .unwrap_or(0);
    // One region: every other loop lies inside the outer one and outside the rest.
    for i in 0..loops.len() {
        if i == outer {
            continue;
        }
        let (px, py) = rings[i][0];
        let probe = |r: &Ring| {
            // A point of loop i strictly off loop r's line: use a ring vertex.
            inside(std::slice::from_ref(r), px, py)
        };
        if !probe(&rings[outer])
            || (0..loops.len()).any(|j| j != i && j != outer && probe(&rings[j]))
        {
            return Err(TranslatorError::failed(
                "the flat pattern outline does not bound exactly one region",
            ));
        }
    }
    let ordered = |k: usize, ccw: bool| -> Vec<Curve3D> {
        let mut lp = loops[k].clone();
        if (signed_area(&rings[k]) > 0.0) != ccw {
            lp.reverse();
            for s in &mut lp {
                s.1 = !s.1;
            }
            // Start again from the piece that came first.
            let lead = lp.iter().position(|s| s.0 == loops[k][0].0).unwrap_or(0);
            lp.rotate_left(lead);
        }
        lp.into_iter()
            .map(|(i, _)| pieces[i].curve.clone())
            .collect()
    };
    let outer_curves = ordered(outer, true);
    let mut inner = Vec::new();
    for k in 0..loops.len() {
        if k != outer {
            inner.extend(ordered(k, false));
        }
    }
    Ok((outer_curves, inner))
}

#[cfg(test)]
mod tests {
    use super::super::exchange::{XCoedge, XFace, XShell};
    use super::*;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_geom::Surface;

    fn line(a: (f64, f64, f64), b: (f64, f64, f64)) -> Curve3D {
        Curve3D::Line(
            Line3D::create(Point3::new(a.0, a.1, a.2), Point3::new(b.0, b.1, b.2)).unwrap(),
        )
    }

    /// A plate `w` x `h` x `t` on z = 0..t with a round hole of radius `r` at
    /// `(cx, cy)`: its edges and its top and bottom faces (the side faces add nothing
    /// to a view from above).
    fn plate(w: f64, h: f64, t: f64, hole: Option<(f64, f64, f64)>) -> XBody {
        let mut vertices = Vec::new();
        for z in [0.0, t] {
            for (x, y) in [(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)] {
                vertices.push(Point3::new(x, y, z));
            }
        }
        let mut edges = Vec::new();
        let mut edge = |curve: Curve3D, start: usize, end: usize| {
            edges.push(XEdge {
                curve,
                start,
                end,
                degenerate: false,
            });
            edges.len() - 1
        };
        let p = |i: usize| {
            let v = vertices[i];
            (v.x, v.y, v.z)
        };
        let mut bottom = Vec::new();
        let mut top = Vec::new();
        for k in 0..4 {
            let (a, b) = (k, (k + 1) % 4);
            bottom.push(edge(line(p(a), p(b)), a, b));
            top.push(edge(line(p(a + 4), p(b + 4)), a + 4, b + 4));
        }
        for k in 0..4 {
            edge(line(p(k), p(k + 4)), k, k + 4);
        }
        let mut holes = (Vec::new(), Vec::new());
        if let Some((cx, cy, r)) = hole {
            let base = vertices.len();
            vertices.push(Point3::new(cx + r, cy, 0.0));
            vertices.push(Point3::new(cx + r, cy, t));
            for (k, z) in [0.0, t].into_iter().enumerate() {
                let c = cw_geom::Circle3D::create_by_center(Point3::new(cx, cy, z), Vector3::Z, r)
                    .unwrap();
                let i = edge(Curve3D::Circle(c), base + k, base + k);
                if k == 0 {
                    holes.0.push(XCoedge {
                        edge: i,
                        forward: true,
                    });
                } else {
                    holes.1.push(XCoedge {
                        edge: i,
                        forward: false,
                    });
                }
            }
            edge(line((cx + r, cy, 0.0), (cx + r, cy, t)), base, base + 1);
        }
        let plane = |z: f64, n: f64| {
            Surface::Plane(
                cw_geom::Plane::create(Point3::new(0.0, 0.0, z), Vector3::new(0.0, 0.0, n))
                    .unwrap(),
            )
        };
        let mut bottom_loops = vec![
            bottom
                .iter()
                .rev()
                .map(|&e| XCoedge {
                    edge: e,
                    forward: false,
                })
                .collect::<Vec<_>>(),
        ];
        let mut top_loops = vec![
            top.iter()
                .map(|&e| XCoedge {
                    edge: e,
                    forward: true,
                })
                .collect::<Vec<_>>(),
        ];
        if !holes.0.is_empty() {
            bottom_loops.push(holes.0);
            top_loops.push(holes.1);
        }
        XBody {
            vertices,
            edges,
            lumps: vec![vec![XShell {
                faces: vec![
                    XFace {
                        surface: plane(0.0, -1.0),
                        same_sense: true,
                        loops: bottom_loops,
                    },
                    XFace {
                        surface: plane(t, 1.0),
                        same_sense: true,
                        loops: top_loops,
                    },
                ],
                closed: true,
            }]],
        }
    }

    /// The signed area of a loop of curves taken in list order, each piece run from
    /// the end that meets the piece before it.
    fn signed(curves: &[Curve3D]) -> f64 {
        let mut ring: Vec<Point3> = Vec::new();
        for (k, c) in curves.iter().enumerate() {
            let mut pts = samples(c, 64);
            let join = if k == 0 {
                let (a, b, _) = ends(&curves[curves.len() - 1]);
                let first = pts[0];
                if curves.len() > 1 && first.distance_to(a) > 1e-9 && first.distance_to(b) > 1e-9 {
                    pts.reverse();
                }
                None
            } else {
                ring.last().copied()
            };
            if let Some(j) = join
                && pts[0].distance_to(j) > 1e-9
            {
                pts.reverse();
            }
            ring.extend(pts);
        }
        let n = ring.len();
        (0..n)
            .map(|i| ring[i].x * ring[(i + 1) % n].y - ring[(i + 1) % n].x * ring[i].y)
            .sum::<f64>()
            / 2.0
    }

    #[test]
    fn projection_keeps_level_curves_and_flattens_others() {
        let l = line((0.0, 0.0, 2.0), (1.0, 1.0, 5.0));
        let Some(Curve3D::Line(p)) = project_to_xy(&l) else {
            panic!()
        };
        assert_eq!(
            (p.start_point(), p.end_point()),
            (Point3::ORIGIN, Point3::new(1.0, 1.0, 0.0))
        );
        // Seen end-on: nothing.
        assert!(project_to_xy(&line((1.0, 1.0, 0.0), (1.0, 1.0, 5.0))).is_none());
        let a = cw_geom::Arc3D::create_by_center(
            Point3::new(1.0, 2.0, 3.0),
            Vector3::new(0.0, 0.0, -1.0),
            Vector3::X,
            2.0,
            0.0,
            1.0,
        )
        .unwrap();
        let Some(Curve3D::Arc(p)) = project_to_xy(&Curve3D::Arc(a)) else {
            panic!()
        };
        assert_eq!(p.center(), Point3::new(1.0, 2.0, 0.0));
        assert_eq!(p.normal(), Vector3::new(0.0, 0.0, -1.0));
        // A tilted circle becomes a flat NURBS with the same shadow.
        let c = cw_geom::Circle3D::create_by_center(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 1.0).normalized(),
            1.0,
        )
        .unwrap();
        let Some(Curve3D::Nurbs(n)) = project_to_xy(&Curve3D::Circle(c)) else {
            panic!()
        };
        assert!(n.control_points().iter().all(|p| p.z == 0.0));
        let flat = Curve3D::Nurbs(n);
        let area = signed(std::slice::from_ref(&flat)).abs();
        assert!(
            (area - std::f64::consts::PI / 2f64.sqrt()).abs() < 1e-2,
            "{area}"
        );
    }

    #[test]
    fn plate_outline_with_a_hole() {
        let (outer, inner) = outline_of(&plate(10.0, 6.0, 0.2, Some((3.0, 3.0, 1.0)))).unwrap();
        // The top and bottom edges project onto each other and count once; the vertical
        // edges vanish.
        assert_eq!(outer.len(), 4);
        assert!(outer.iter().all(|c| matches!(c, Curve3D::Line(_))));
        assert!((signed(&outer) - 60.0).abs() < 1e-9);
        // The pieces join end to end in running order.
        for k in 0..4 {
            let (_, b0, _) = ends(&outer[k]);
            let (a1, b1, _) = ends(&outer[(k + 1) % 4]);
            assert!(b0.distance_to(a1) < 1e-9 || b0.distance_to(b1) < 1e-9);
        }
        assert_eq!(inner.len(), 1);
        let Curve3D::Circle(c) = &inner[0] else {
            panic!()
        };
        assert_eq!((c.center(), c.radius()), (Point3::new(3.0, 3.0, 0.0), 1.0));
    }

    #[test]
    fn kernel_box_and_failures() {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(2.0, 1.0, 0.05),
            Vector3::X,
            Vector3::Y,
            4.0,
            2.0,
            0.1,
        )
        .unwrap();
        let body = TemporaryBRepManager::get().create_box(&obb).unwrap();
        let (outer, inner) = outline_profiles(&body).unwrap();
        assert_eq!((outer.len(), inner.len()), (4, 0));
        assert!((signed(&outer) - 8.0).abs() < 1e-9);
        // A body with no flat face casts no shadow.
        let sphere = TemporaryBRepManager::get()
            .create_sphere(Point3::ORIGIN, 1.0)
            .unwrap();
        assert!(outline_profiles(&sphere).is_err());
        // Two separate plates are two regions.
        let mut two = plate(1.0, 1.0, 0.1, None);
        let other = plate(1.0, 1.0, 0.1, None);
        let shift = two.vertices.len();
        let edge_shift = two.edges.len();
        two.vertices.extend(
            other
                .vertices
                .iter()
                .map(|p| Point3::new(p.x + 5.0, p.y, p.z)),
        );
        for e in other.edges {
            let mut c = e.curve;
            c.transform_by(&Matrix4::from_translation(Vector3::new(5.0, 0.0, 0.0)))
                .unwrap();
            two.edges.push(XEdge {
                curve: c,
                start: e.start + shift,
                end: e.end + shift,
                degenerate: false,
            });
        }
        let mut shells = other.lumps;
        for f in &mut shells[0][0].faces {
            for lp in &mut f.loops {
                for c in lp {
                    c.edge += edge_shift;
                }
            }
        }
        two.lumps.extend(shells);
        assert!(outline_of(&two).is_err());
    }

    #[test]
    fn bend_lines_and_text() {
        let kept = dedupe(vec![
            line((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
            line((1.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            line((0.0, 1.0, 0.0), (1.0, 1.0, 0.0)),
        ]);
        assert_eq!(kept.len(), 2);
        let obb = OrientedBoundingBox3D::create(
            Point3::new(2.5, 1.0, 0.1),
            Vector3::X,
            Vector3::Y,
            5.0,
            2.0,
            0.2,
        )
        .unwrap();
        let body = TemporaryBRepManager::get().create_box(&obb).unwrap();
        let (wire, _) = TemporaryBRepManager::get()
            .create_wire_from_curves(
                &[
                    line((0.0, 1.0, 0.2), (5.0, 1.0, 0.2)),
                    line((5.0, 1.0, 0.2), (5.0, 1.0, 0.0)),
                    line((5.0, 1.0, 0.0), (0.0, 1.0, 0.0)),
                ],
                false,
            )
            .unwrap();
        let m = Matrix4::from_translation(Vector3::new(1.0, 0.0, 3.0));
        let fp = FlatPatternCurves::extract(
            &body,
            &[&wire],
            &[],
            &[(m, vec![line((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))])],
        )
        .unwrap();
        // The two levels project onto one line; the vertical piece vanishes.
        assert_eq!(fp.bend_centre.len(), 1);
        let (a, b, _) = ends(&fp.bend_centre[0]);
        assert_eq!((a.z, b.z), (0.0, 0.0));
        assert!(fp.bend_extent.is_empty());
        let (a, b, _) = ends(&fp.text[0]);
        assert_eq!(
            (a, b),
            (Point3::new(1.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0))
        );
    }
}
