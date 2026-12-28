//! Vertical drop-cutter contact against world-space triangles.

use super::{Builder, GenerationError as Error, GenerationInput, Toolpath, movement, validate};
use crate::additive::support::Mesh;
use cw_math::{BoundingBox3, Point3, Vector3};

#[derive(Clone, Copy)]
struct Cutter {
    radius: f64,
    ball: bool,
}

impl Cutter {
    /// Greatest possible tip height at contact with an edge inside the
    /// cutter disk. Parameterise by XY arclength about the closest point.
    fn edge(self, a: Vector3, b: Vector3) -> f64 {
        let v = b - a;
        let len = v.x.hypot(v.y);
        let r = self.radius;
        if len == 0. {
            let d = a.x.hypot(a.y);
            if d > r {
                return f64::NEG_INFINITY;
            }
            return a.z.max(b.z)
                + if self.ball {
                    ((r - d) * (r + d)).sqrt() - r
                } else {
                    0.
                };
        }
        let along = -(a.x * v.x + a.y * v.y) / len;
        let distance = (a.x * v.y - a.y * v.x).abs() / len;
        if distance > r {
            return f64::NEG_INFINITY;
        }
        let half = ((r - distance) * (r + distance)).sqrt();
        let lo = (-along).max(-half);
        let hi = (len - along).min(half);
        if lo > hi {
            return f64::NEG_INFINITY;
        }
        // Along a ball the height contribution is a semicircle added to
        // a line. Its stationary point has tangent opposite to the edge.
        let offset = if self.ball {
            (half * v.z / len.hypot(v.z)).clamp(lo, hi)
        } else if v.z > 0. {
            hi
        } else {
            lo
        };
        let z = a.z + v.z * ((along + offset) / len);
        if self.ball {
            z + ((half - offset) * (half + offset)).max(0.).sqrt() - r
        } else {
            z
        }
    }

    fn face(self, [a, b, c]: [Vector3; 3]) -> f64 {
        let mut best = self.edge(a, b).max(self.edge(b, c)).max(self.edge(c, a));
        let mut n = (b - a).cross(c - a);
        if n.z == 0. {
            return best;
        }
        if n.z < 0. {
            n = -n;
        }
        // An interior maximum on the plane is the support point of
        // the sphere, or the uphill rim of the flat mill.
        let scale = if self.ball {
            n.length()
        } else {
            n.x.hypot(n.y)
        };
        let k = if scale > 0. { -self.radius / scale } else { 0. };
        let x = n.x * k;
        let y = n.y * k;
        let side = |p: Vector3, q: Vector3| (q.x - p.x) * (y - p.y) - (q.y - p.y) * (x - p.x);
        let tests = [side(a, b), side(b, c), side(c, a)];
        if tests.iter().all(|d| *d >= 0.) || tests.iter().all(|d| *d <= 0.) {
            // Barycentric height avoids cancellation on nearly vertical
            // facets where the plane intercept is very far from the hit.
            let z = (tests[1] * a.z + tests[2] * b.z + tests[0] * c.z) / tests.iter().sum::<f64>();
            best = best.max(if self.ball {
                z + self.radius * (n.z / scale - 1.)
            } else {
                z
            });
        }
        best
    }

    /// In the moving cutter frame a triangle sweeps a triangular prism.
    /// Its highest contact lies on one of the two caps or three side faces,
    /// including for sloping moves and thin ridges between sampled points.
    fn lift(self, triangle: [Point3; 3], start: Point3, end: Point3) -> f64 {
        let a = triangle.map(|p| p - start);
        let mut h = self.face(a);
        if start == end {
            return h;
        }
        let b = triangle.map(|p| p - end);
        h = h.max(self.face(b));
        for (j, k) in [(0, 1), (1, 2), (2, 0)] {
            h = h
                .max(self.face([a[j], a[k], b[k]]))
                .max(self.face([a[j], b[k], b[j]]));
        }
        h
    }
}

/// A triangle and its XY range. Restrict each subdivision to faces the
/// cutter can still reach, including at the ends of the pass.
struct Patch {
    vertices: [Point3; 3],
    bounds: BoundingBox3,
}

struct Surface {
    cutter: Cutter,
    bottom: f64,
    allowance: f64,
    tolerance: f64,
}

struct Contact {
    point: Point3,
    // Additional height required by the incoming chord.
    lift: f64,
}

impl Surface {
    fn path(
        &self,
        faces: &[&Patch],
        from: Point3,
        to: Point3,
        out: &mut Vec<Contact>,
        depth: u32,
    ) -> Result<(), Error> {
        let r = self.cutter.radius;
        let overlaps = |t: &&Patch| {
            t.bounds.min.x <= from.x.max(to.x) + r
                && t.bounds.max.x >= from.x.min(to.x) - r
                && t.bounds.min.y <= from.y.max(to.y) + r
                && t.bounds.max.y >= from.y.min(to.y) - r
        };
        let nearby: Vec<_> = faces.iter().copied().filter(overlaps).collect();
        let lift = |a, b| {
            nearby
                .iter()
                .map(|t| self.cutter.lift(t.vertices, a, b))
                .fold(f64::NEG_INFINITY, f64::max)
                + self.allowance
        };
        let mid = from + (to - from) * 0.5;
        let excess = lift(from, to);
        let actual = mid.z + lift(mid, mid);
        let gap = mid.z - actual.max(self.bottom);
        // Test the entire proposed chord, not just the endpoints. A chord
        // over a valley is safe but must also reach the surface to tolerance.
        if excess > self.tolerance || gap > self.tolerance {
            if depth < 32 && (to.x - from.x).hypot(to.y - from.y) > self.tolerance * 0.25 {
                let mid = Point3::new(mid.x, mid.y, actual.max(self.bottom));
                self.path(&nearby, from, mid, out, depth + 1)?;
                return self.path(&nearby, mid, to, out, depth + 1);
            }
            let z = from.z.max(to.z).max(lift(
                Point3::new(from.x, from.y, 0.),
                Point3::new(to.x, to.y, 0.),
            ));
            out.push(Contact {
                point: Point3::new(from.x, from.y, z),
                lift: 0.,
            });
            out.push(Contact {
                point: Point3::new(to.x, to.y, z),
                lift: 0.,
            });
            out.push(Contact {
                point: to,
                lift: 0.,
            });
        } else {
            out.push(Contact {
                point: to,
                lift: excess.max(0.),
            });
        }
        if out.len() > 1_000_000 {
            return Err(Error::InvalidParameter("tolerance"));
        }
        Ok(())
    }

    fn flush(
        &self,
        path: &mut Vec<Contact>,
        i: &GenerationInput,
        b: &mut Builder,
    ) -> Result<(), Error> {
        let Some(first) = path.first() else {
            return Ok(());
        };
        b.reposition(
            [first.point.x, first.point.y],
            i.clearance_height,
            i.retract_height,
        );
        // Both ends receive the chord correction. Shared vertices take the
        // larger correction, so joining adjacent chords cannot lower either.
        for (k, c) in path.iter().enumerate() {
            let mut p = c.point;
            p.z += c.lift.max(path.get(k + 1).map_or(0., |n| n.lift));
            let (feed, m) = if p.x == b.pos[0] && p.y == b.pos[1] && p.z < b.pos[2] {
                (i.plunge_feed, movement::PLUNGE)
            } else {
                (i.cutting_feed, movement::CUTTING)
            };
            b.feed(p.as_array(), feed, m);
        }

        b.rapid([b.pos[0], b.pos[1], i.clearance_height]);
        path.clear();
        if b.tp.moves.len() > 2_000_000 {
            return Err(Error::InvalidParameter("stepover"));
        }
        Ok(())
    }

    /// Evaluate successive chords of a planar tool-centre path. End a
    /// cutting run whenever there is a gap in the projected model.
    fn trace(
        &self,
        faces: &[&Patch],
        points: impl IntoIterator<Item = Point3>,
        i: &GenerationInput,
        b: &mut Builder,
    ) -> Result<(), Error> {
        let mut path = Vec::<Contact>::new();
        let mut points = points.into_iter();
        let Some(mut start) = points.next() else {
            return Ok(());
        };
        for end in points {
            let length = start.distance_to(end);
            if length <= 1e-12 {
                continue;
            }
            let direction = (end - start) * (1. / length);
            for (a, c) in spans(faces, start, direction, length) {
                let from = self.height(
                    faces,
                    if a <= 1e-12 {
                        start
                    } else {
                        start + direction * a
                    },
                );
                let to = self.height(
                    faces,
                    if c >= length - 1e-12 {
                        end
                    } else {
                        start + direction * c
                    },
                );
                if path.last().is_some_and(|last| last.point != from) {
                    self.flush(&mut path, i, b)?;
                }
                if path.is_empty() {
                    path.push(Contact {
                        point: from,
                        lift: 0.,
                    });
                }
                self.path(faces, from, to, &mut path, 0)?;
            }
            start = end;
        }
        self.flush(&mut path, i, b)
    }

    fn polar(
        &self,
        faces: &[Patch],
        bounds: BoundingBox3,
        i: &GenerationInput,
        b: &mut Builder,
    ) -> Result<(), Error> {
        use std::f64::consts::{PI, TAU};
        let centre = Point3::new(
            bounds.min.x + bounds.size().x * 0.5,
            bounds.min.y + bounds.size().y * 0.5,
            0.,
        );
        let r = bounds.size().x.hypot(bounds.size().y) * 0.5;
        let turns = r / i.stepover;
        if turns > 30_000. || r <= 0. {
            return Err(Error::InvalidParameter("stepover"));
        }
        let active: Vec<_> = faces.iter().collect();
        if i.strategy.name == "radial" {
            // One diameter cuts two opposite rays. Set angular spacing
            // at the outer extent to bound the largest gap on the surface.
            let count = (PI * turns).ceil().max(2.) as usize;
            for k in 0..count {
                let (sin, cos) = (k as f64 * PI / count as f64).sin_cos();
                let d = Vector3::new(r * cos, r * sin, 0.);
                let mut line = [centre - d, centre + d];
                if k % 2 == 1 {
                    line.reverse();
                }
                self.trace(&active, line, i, b)?;
            }
        } else {
            // Archimedean spiral. For a pitch per radian h, the second
            // derivative of the XY position has magnitude hypot(r,2h).
            // The chord interpolation error is at most max|p''| * dt²/8.
            let h = i.stepover / TAU;
            let angle = (8. * self.tolerance / r.hypot(2. * h)).sqrt().min(PI / 8.);
            let total = TAU * (turns + 1.);
            let count = (total / angle).ceil();
            if !count.is_finite() || count > 1_000_000. {
                return Err(Error::InvalidParameter("tolerance"));
            }
            let count = count as usize;
            let path = (0..=count).map(|k| {
                let t = total * (k as f64 / count as f64);
                let (sin, cos) = t.sin_cos();
                centre + Vector3::new(cos, sin, 0.) * (h * t)
            });
            self.trace(&active, path, i, b)?;
        }
        Ok(())
    }

    fn height(&self, faces: &[&Patch], mut p: Point3) -> Point3 {
        p.z = 0.;
        let h = faces
            .iter()
            .map(|t| self.cutter.lift(t.vertices, p, p))
            .fold(f64::NEG_INFINITY, f64::max);
        p.z = (h + self.allowance).max(self.bottom);
        p
    }
}

/// Clip the pass to the union of the projected machining surfaces. Keep
/// holes and gaps between parts as separate clearance links.
fn spans(faces: &[&Patch], start: Point3, direction: Vector3, length: f64) -> Vec<(f64, f64)> {
    let mut spans = Vec::new();
    for t in faces {
        let projected = t.vertices.map(|p| {
            let v = p - start;
            (v.dot(direction), direction.x * v.y - direction.y * v.x)
        });
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        let mut add = |x: f64| {
            lo = lo.min(x);
            hi = hi.max(x);
        };
        for j in 0..3 {
            let (a, h) = projected[j];
            let (b, k) = projected[(j + 1) % 3];
            if h.abs() < 1e-10 {
                add(a);
            }
            if (h < 0. && k > 0.) || (h > 0. && k < 0.) {
                add(a + (b - a) * (h / (h - k)));
            }
        }
        if hi.min(length) > lo.max(0.) {
            spans.push((lo.max(0.), hi.min(length)));
        }
    }
    spans.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    let mut merged = Vec::<(f64, f64)>::new();
    for (a, b) in spans {
        if let Some(last) = merged.last_mut()
            && a <= last.1 + 1e-10
        {
            last.1 = last.1.max(b);
        } else {
            merged.push((a, b));
        }
    }
    merged
}

pub(crate) fn parallel(
    i: &GenerationInput,
    meshes: &[Mesh],
    ball: bool,
    tolerance: f64,
) -> Result<Toolpath, Error> {
    validate(i)?;
    if !i.plunge_feed.is_finite() || i.plunge_feed <= 0. {
        return Err(Error::InvalidParameter("tool_feedPlunge"));
    }
    if !tolerance.is_finite() || tolerance <= 0. {
        return Err(Error::InvalidParameter("tolerance"));
    }
    if !i.stock_to_leave.is_finite() || i.stock_to_leave < 0. {
        return Err(Error::InvalidParameter("stockToLeave"));
    }
    let cutter = Cutter {
        radius: 0.5 * i.tool_diameter + i.stock_to_leave,
        ball,
    };
    let surface = Surface {
        cutter,
        bottom: i.bottom_height,
        allowance: i.stock_to_leave,
        tolerance,
    };
    let mut triangles = vec![];
    for mesh in meshes {
        for &[a, b, c] in &mesh.faces {
            let vertex = |k| mesh.nodes.get(k).copied().ok_or(Error::NoGeometry);
            let vertices = [vertex(a)?, vertex(b)?, vertex(c)?];
            if vertices
                .iter()
                .any(|p| p.as_array().iter().any(|v| !v.is_finite()))
            {
                return Err(Error::NoGeometry);
            }
            let bounds = BoundingBox3::from_points(&vertices).ok_or(Error::NoGeometry)?;
            triangles.push(Patch { vertices, bounds });
        }
    }
    let mut bounds = triangles.first().ok_or(Error::NoGeometry)?.bounds;
    for t in &triangles {
        bounds.combine(&t.bounds);
    }
    if (bounds.max.z + i.stock_to_leave).max(i.bottom_height) + tolerance > i.retract_height {
        return Err(Error::InvalidParameter("retractHeight"));
    }
    let rows = (bounds.size().y / i.stepover).ceil().max(1.);
    if rows > 100_000. || bounds.size().x <= 0. {
        return Err(Error::InvalidParameter("stepover"));
    }
    let rows = rows as usize;
    let mut b = Builder::new(
        [bounds.min.x, bounds.min.y, i.clearance_height],
        i.tool_axis,
        i.spindle_speed,
    );
    if matches!(i.strategy.name, "radial" | "spiral") {
        surface.polar(&triangles, bounds, i, &mut b)?;
    } else {
        triangles.sort_unstable_by(|a, b| a.bounds.min.y.total_cmp(&b.bounds.min.y));
        let mut pending = triangles.iter().peekable();
        let mut active = Vec::<&Patch>::new();
        for row in 0..=rows {
            let y = bounds.min.y + bounds.size().y * (row as f64 / rows as f64);
            active.retain(|t| t.bounds.max.y >= y - cutter.radius);
            while pending
                .peek()
                .is_some_and(|t| t.bounds.min.y <= y + cutter.radius)
            {
                active.push(pending.next().expect("peeked"));
            }
            let mut start = Point3::new(bounds.min.x, y, 0.);
            let mut end = Point3::new(bounds.max.x, y, 0.);
            if row % 2 == 1 {
                std::mem::swap(&mut start, &mut end);
            }
            surface.trace(&active, [start, end], i, &mut b)?;
        }
    }
    if b.tp.moves.is_empty() {
        return Err(Error::EmptyToolpath);
    }
    Ok(b.tp)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn radial_spans_and_spiral_chords_stay_on_the_actual_ramp() {
        use crate::toolpath::{MoveKind, movement};
        let plane = Mesh {
            nodes: vec![
                Point3::new(1., 0., 0.),
                Point3::new(5., 0., 2.),
                Point3::new(1., 4., 0.),
                Point3::new(5., 4., 2.),
            ],
            faces: vec![[0, 1, 2], [1, 3, 2]],
        };
        for strategy in ["radial", "spiral"] {
            let mut input = super::super::tests::input(strategy);
            input.top_height = 2.;
            input.retract_height = 3.;
            input.stepover = 0.4;
            input.tool_diameter = 0.4;
            let tp = parallel(&input, std::slice::from_ref(&plane), false, 0.002).unwrap();
            let mut last = tp.start;
            let mut diagonal = 0;
            let mut plunges = 0;
            for m in &tp.moves {
                let [x, y, z] = m.target;
                if m.movement == movement::PLUNGE {
                    plunges += 1;
                }
                if m.kind == MoveKind::Linear {
                    assert!(
                        (1. - 1e-8..=5. + 1e-8).contains(&x) && (-1e-8..=4. + 1e-8).contains(&y)
                    );
                    assert!(z >= 0.5 * (x - 1.) - 1e-8);
                    if (x - last[0]).abs() > 1e-5 && (y - last[1]).abs() > 1e-5 {
                        diagonal += 1;
                    }
                }
                last = m.target;
            }
            assert!(diagonal > 10);
            if strategy == "radial" {
                assert_eq!(plunges, 23);
            } else {
                assert!(plunges < 20);
            }
        }
    }

    #[test]
    fn disconnected_parts_are_linked_at_clearance() {
        let mut input = super::super::tests::input("parallel");
        input.stepover = 0.5;
        let plane = |x: f64| Mesh {
            nodes: vec![
                Point3::new(x, 0., 0.),
                Point3::new(x + 1., 0., 0.),
                Point3::new(x, 1., 0.),
                Point3::new(x + 1., 1., 0.),
            ],
            faces: vec![[0, 1, 2], [2, 1, 3]],
        };
        let tp = parallel(&input, &[plane(0.), plane(5.)], false, 0.001).unwrap();
        let mut last = tp.start;
        let mut crossings = 0;
        for m in &tp.moves {
            if (m.target[0] - last[0]).abs() > 3. {
                crossings += 1;
                assert_eq!(
                    (last[2], m.target[2]),
                    (input.clearance_height, input.clearance_height)
                );
                assert_eq!(m.kind, crate::toolpath::MoveKind::Rapid);
            }
            last = m.target;
        }
        assert_eq!(crossings, 3);
    }

    #[test]
    fn parallel_tracks_a_ramp_and_a_narrow_ridge() {
        let mut i = super::super::tests::input("parallel");
        i.tool_diameter = 0.4;
        i.stepover = 0.2;
        i.top_height = 1.;
        let mut mesh = Mesh::default();
        for (x, z) in [
            (0., -1.),
            (1., 0.),
            (1.45, 0.),
            (1.45, 0.7),
            (1.5, 0.7),
            (1.5, 0.),
            (4., 0.),
        ] {
            mesh.nodes
                .extend([Point3::new(x, 0., z), Point3::new(x, 1., z)]);
            let n = mesh.nodes.len();
            if n > 2 {
                mesh.faces
                    .extend([[n - 4, n - 2, n - 1], [n - 4, n - 1, n - 3]]);
            }
        }
        for ball in [true, false] {
            let tp = parallel(&i, std::slice::from_ref(&mesh), ball, 0.001).unwrap();
            let mut prev = tp.start;
            let mut crosses = 0;
            let mut ramp = false;
            for m in &tp.moves {
                if m.movement == movement::CUTTING {
                    if (prev[0] - 1.47) * (m.target[0] - 1.47) < 0. {
                        assert!(prev[2].min(m.target[2]) >= 0.7 - 1e-9);
                        crosses += 1;
                    }
                    // Independent dense sampling of each move against all
                    // mesh vertices, including on the two sides of the rib.
                    for k in 0..=30 {
                        let p = Point3::from(prev)
                            + (Point3::from(m.target) - Point3::from(prev)) * (f64::from(k) / 30.);
                        if (0.2..0.65).contains(&p.x) {
                            let expected =
                                p.x - 1. + if ball { 0.2 * (2f64.sqrt() - 1.) } else { 0.2 };
                            assert!((p.z - expected).abs() < 0.00101, "{p:?}");
                            ramp = true;
                        }
                        for q in &mesh.nodes {
                            let d = (p.x - q.x).hypot(p.y - q.y);
                            if d < 0.2 {
                                let rise = if ball {
                                    0.2 - (0.04 - d * d).sqrt()
                                } else {
                                    0.
                                };
                                assert!(p.z + rise >= q.z - 1e-8);
                            }
                        }
                    }
                }
                prev = m.target;
            }
            assert!(ramp);
            assert_eq!(crosses, 6);
        }
    }

    #[test]
    fn inclined_facet_support_depends_on_the_cutter_profile() {
        let slope = [
            Point3::new(-5., -4., -5.),
            Point3::new(5., -4., 5.),
            Point3::new(0., 5., 0.),
        ];
        let origin = Point3::new(0., 0., 0.);
        for (ball, expected) in [(false, 1.), (true, 2f64.sqrt() - 1.)] {
            let tool = Cutter { radius: 1., ball };
            let z = tool.lift(slope, origin, origin);
            assert!((z - expected).abs() < 1e-12);
            let from = Point3::new(-1., 0., z - 1.);
            let to = Point3::new(1., 0., z + 1.);
            assert!(tool.lift(slope, from, to).abs() < 1e-12);
        }
    }

    #[test]
    fn continuous_sweep_catches_a_wall_between_clear_ends() {
        let wall = [
            Point3::new(0., -1., 0.),
            Point3::new(0., 1., 0.),
            Point3::new(0., 0., 3.),
        ];
        let from = Point3::new(-2., 0., 1.);
        let to = Point3::new(2., 0., 1.);
        for ball in [false, true] {
            let tool = Cutter { radius: 0.2, ball };
            assert!(tool.lift(wall, from, from) < 0.);
            assert!(tool.lift(wall, to, to) < 0.);
            assert!((tool.lift(wall, from, to) - 2.).abs() < 1e-12);
        }
    }

    #[test]
    fn ball_rides_an_edge_and_a_corner() {
        let tool = Cutter {
            radius: 1.,
            ball: true,
        };
        let a = Vector3::new(-1., 0.6, 1.);
        let b = Vector3::new(1., 0.6, 3.);
        assert!((tool.edge(a, b) - (1. + 0.8 * 2f64.sqrt())).abs() < 1e-12);
        let corner = Vector3::new(0., 0.6, 2.);
        assert!((tool.edge(corner, Vector3::new(2., 0.6, 1.)) - 1.8).abs() < 1e-12);
    }
}
