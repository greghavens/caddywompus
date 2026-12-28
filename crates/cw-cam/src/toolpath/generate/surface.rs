//! Vertical drop-cutter contact against world-space triangles.

use cw_math::{Point3, Vector3};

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
            let z = (n.dot(a) + self.radius * scale) / n.z;
            best = best.max(if self.ball { z - self.radius } else { z });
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

#[cfg(test)]
mod tests {
    use super::*;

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
