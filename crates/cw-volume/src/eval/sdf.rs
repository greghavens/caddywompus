//! The five SDF primitive evaluators.
//!
//! Sign convention: every built-in SDF node is **negative inside and positive outside**.
//!
//! All lengths are in the internal unit (centimetres); the node values are not rescaled.

use crate::types::Point3D;

/// `SphereSDF`: value `sqrt((dy² + dx²) + dz²) − radius` with `d = p − center`. Defaults:
/// `radius` 1, `center` (0, 0, 0).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SphereSdf {
    /// The sphere radius (default 1).
    pub radius: f64,
    /// The sphere centre (default (0, 0, 0)).
    pub center: Point3D,
}

impl Default for SphereSdf {
    fn default() -> Self {
        Self {
            radius: 1.0,
            center: Point3D::new(0.0, 0.0, 0.0),
        }
    }
}

impl SphereSdf {
    /// Evaluates `|p − center| − radius`.
    #[must_use]
    pub fn evaluate(&self, p: Point3D) -> f64 {
        let (dx, dy, dz) = (
            p.x - self.center.x,
            p.y - self.center.y,
            p.z - self.center.z,
        );
        (dy * dy + dx * dx + dz * dz).sqrt() - self.radius
    }
}

/// `BoxSDF`. Defaults: `radius` 0, `center` (0.5, 0.5, 0.5), `dimensions` (1, 1, 1),
/// `wireframe` false, `edge thickness` 0.1. With `h` half of `dimensions`:
///
/// - solid (`wireframe` false): per axis `q = |p − center| − (h − radius)`, the value is
///   `length(max(q, 0)) + min(max(qx, qy, qz), 0) − radius` — the box keeps its dimensions
///   and `radius` rounds its edges;
/// - `wireframe`: the edges of the box as square bars of `edge thickness`; `radius` is not
///   used. Per axis `q = |p − center| − h` and `w = |q + e| − e` (`e` the edge thickness);
///   the value is the least of the three bar terms over `(wx, wy, qz)`, `(wx, qy, wz)` and
///   `(qx, wy, wz)`, each `length(max(v, 0)) + min(max(v), 0)`.
///
/// The positive parts are summed x, y, z in order, NaN components count as not positive, and a
/// NaN maximum gives a zero inner term.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxSdf {
    /// The box radius (default 0): rounds and grows the box.
    pub radius: f64,
    /// The box centre (default (0.5, 0.5, 0.5)).
    pub center: Point3D,
    /// The box dimensions (default (1, 1, 1)); `h` is half of it.
    pub dimensions: crate::types::Vector3D,
    /// The wireframe flag (default false): the distance to the box edges.
    pub wireframe: bool,
    /// The edge thickness (default 0.1) of the wireframe bars.
    pub edge_thickness: f64,
}

impl Default for BoxSdf {
    fn default() -> Self {
        Self {
            radius: 0.0,
            center: Point3D::new(0.5, 0.5, 0.5),
            dimensions: crate::types::Vector3D::new(1.0, 1.0, 1.0),
            wireframe: false,
            edge_thickness: 0.1,
        }
    }
}

impl BoxSdf {
    /// Evaluates the box distance.
    #[must_use]
    pub fn evaluate(&self, p: Point3D) -> f64 {
        let d = [
            (p.x - self.center.x).abs(),
            (p.y - self.center.y).abs(),
            (p.z - self.center.z).abs(),
        ];
        let h = [
            self.dimensions.x * 0.5,
            self.dimensions.y * 0.5,
            self.dimensions.z * 0.5,
        ];
        if !self.wireframe {
            let r = self.radius;
            let q = [d[0] - (h[0] - r), d[1] - (h[1] - r), d[2] - (h[2] - r)];
            return box_term(q) - r;
        }
        let e = self.edge_thickness;
        let q = [d[0] - h[0], d[1] - h[1], d[2] - h[2]];
        let w = [
            (e + q[0]).abs() - e,
            (e + q[1]).abs() - e,
            (e + q[2]).abs() - e,
        ];
        let a = box_term([w[0], w[1], q[2]]);
        let b = box_term([w[0], q[1], w[2]]);
        let c = box_term([q[0], w[1], w[2]]);
        let bc = if c <= b { c } else { b };
        if bc <= a { bc } else { a }
    }
}

/// `length(max(v, 0)) + min(max(v), 0)`: the positive parts summed x, y, z (a NaN component
/// counts as not positive), the maximum taken as `vz ≤ vy ? vy : vz`, then `vx < m ? m : vx`,
/// and the inner term `m ≤ 0 ? m : 0`.
fn box_term(v: [f64; 3]) -> f64 {
    let mut sum = 0.0;
    for c in v {
        if 0.0 < c {
            sum += c * c;
        }
    }
    let m1 = if v[2] <= v[1] { v[1] } else { v[2] };
    let m = if v[0] < m1 { m1 } else { v[0] };
    let inner = if m <= 0.0 { m } else { 0.0 };
    sum.sqrt() + inner
}

/// `TorusSDF`: the axis is local Z; `q = sqrt(dy² + dx²) − ring radius`, value
/// `sqrt(dz² + q²) − tube radius` (summed in that order). Defaults: `center` (0, 0, 0), `ring radius` 0.4,
/// `tube radius` 0.1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TorusSdf {
    /// The torus centre (default (0, 0, 0)).
    pub center: Point3D,
    /// The ring radius (default 0.4).
    pub ring_radius: f64,
    /// The tube radius (default 0.1).
    pub tube_radius: f64,
}

impl Default for TorusSdf {
    fn default() -> Self {
        Self {
            center: Point3D::new(0.0, 0.0, 0.0),
            ring_radius: 0.4,
            tube_radius: 0.1,
        }
    }
}

impl TorusSdf {
    /// Evaluates the torus distance (axis local Z).
    #[must_use]
    pub fn evaluate(&self, p: Point3D) -> f64 {
        let d = p - self.center;
        let q = (d.y * d.y + d.x * d.x).sqrt() - self.ring_radius;
        (d.z * d.z + q * q).sqrt() - self.tube_radius
    }
}

/// `PlaneSDF`: defaults `origin` (0, 0, 0), `normal` (0, 0, 1).
///
/// The value is the signed distance `dot(p − origin, n′)` with `n′ = normal · (1/|normal|)`,
/// positive on the side the normal points to. A zero-length normal gives `n′ = 0`, so the
/// value is exactly 0; a NaN normal gives NaN.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneSdf {
    /// The plane origin (default (0, 0, 0)).
    pub origin: Point3D,
    /// The plane normal (default (0, 0, 1)).
    pub normal: crate::types::Vector3D,
}

impl Default for PlaneSdf {
    fn default() -> Self {
        Self {
            origin: Point3D::new(0.0, 0.0, 0.0),
            normal: crate::types::Vector3D::new(0.0, 0.0, 1.0),
        }
    }
}

impl PlaneSdf {
    /// Evaluates the signed plane distance along the normalised normal.
    #[must_use]
    pub fn evaluate(&self, p: Point3D) -> f64 {
        let n = self.normal;
        let len = ((n.y * n.y + n.x * n.x) + n.z * n.z).sqrt();
        let (nx, ny, nz) = if len != 0.0 {
            let inv = 1.0 / len;
            (n.x * inv, n.y * inv, n.z * inv)
        } else {
            (0.0, 0.0, 0.0)
        };
        ((p.y - self.origin.y) * ny + (p.x - self.origin.x) * nx) + (p.z - self.origin.z) * nz
    }
}

/// The cylinder cap styles of the `cap style` property.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CapStyle {
    /// No caps (style 0): the side distance with the unclamped blend radius.
    Open = 0,
    /// Flat caps (style 1): a cone distance and a cap distance combined.
    Flat = 1,
    /// Round caps (style 2 and any other value): spherical end regions.
    Round = 2,
}

/// `CylinderSDF`. Defaults: `start point` (0, 0, 0), `end point` (0, 0, 1), both radii
/// 0.1, `cap style` 2 (round).
///
/// With `L = |end − start|`, the unit axis `u = (end − start)/L`, `d = p − start`, the axial
/// length `t = d·u`, the axis fraction `s = t/L`, the radial distance `radial = |d − u·t|` and
/// the blend `blend(x) = (1 − x)·start radius + x·end radius`:
///
/// - **no caps (0)**: `radial − blend(s)` (s not clamped);
/// - **flat caps (1)**: `sc` is `s` clamped to `[0, 1]` (NaN becomes 1), the cone distance
///   `radial − blend(sc)` and the cap distance `(|s − 0.5| − 0.5)·L`; when both are positive
///   the value is their Euclidean norm, otherwise the larger (a tie gives the cone distance);
/// - **round caps (any other style)**: `t < 0` → `|d| − start radius`; `t > L` →
///   `|p − end| − end radius`; otherwise `radial − blend(s)`.
///
/// A degenerate axis (`start == end`) gives NaN.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylinderSdf {
    /// The start point (default (0, 0, 0)).
    pub start: Point3D,
    /// The end point (default (0, 0, 1)).
    pub end: Point3D,
    /// The start radius (default 0.1).
    pub start_radius: f64,
    /// The end radius (default 0.1).
    pub end_radius: f64,
    /// The cap style (default 2, round).
    pub cap_style: CapStyle,
}

impl Default for CylinderSdf {
    fn default() -> Self {
        Self {
            start: Point3D::new(0.0, 0.0, 0.0),
            end: Point3D::new(0.0, 0.0, 1.0),
            start_radius: 0.1,
            end_radius: 0.1,
            cap_style: CapStyle::Round,
        }
    }
}

impl CylinderSdf {
    /// Evaluates the cylinder distance for the configured cap style.
    #[must_use]
    pub fn evaluate(&self, p: Point3D) -> f64 {
        let axis = self.end - self.start;
        let len = axis.length();
        let u = axis * (1.0 / len);
        let d = p - self.start;
        let t = d.dot(u);
        let s = t / len;
        let radial = (d - u * t).length();
        let blend = |x: f64| (1.0 - x) * self.start_radius + x * self.end_radius;
        match self.cap_style {
            CapStyle::Open => radial - blend(s),
            CapStyle::Flat => {
                let sc = if s.is_nan() { 1.0 } else { s.clamp(0.0, 1.0) };
                let cone = radial - blend(sc);
                let cap = ((s - 0.5).abs() - 0.5) * len;
                if cap > 0.0 && cone > 0.0 {
                    (cap * cap + cone * cone).sqrt()
                } else if cap > cone {
                    cap
                } else {
                    cone
                }
            }
            CapStyle::Round => {
                if t < 0.0 {
                    d.length() - self.start_radius
                } else if t > len {
                    (p - self.end).length() - self.end_radius
                } else {
                    radial - blend(s)
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sphere_defaults_and_sign_convention() {
        let s = SphereSdf::default();
        assert_eq!(s.radius, 1.0);
        assert_eq!(s.center, Point3D::new(0.0, 0.0, 0.0));
        // Negative inside, positive outside.
        assert_eq!(s.evaluate(Point3D::new(0.0, 0.0, 0.0)), -1.0);
        assert_eq!(s.evaluate(Point3D::new(2.0, 0.0, 0.0)), 1.0);
        assert!(s.evaluate(Point3D::new(0.5, 0.0, 0.0)) < 0.0);
    }

    #[test]
    fn box_defaults_and_formula() {
        let b = BoxSdf::default();
        assert_eq!(b.radius, 0.0);
        assert_eq!(b.center, Point3D::new(0.5, 0.5, 0.5));
        assert_eq!(b.dimensions, crate::types::Vector3D::new(1.0, 1.0, 1.0));
        assert!(!b.wireframe);
        assert_eq!(b.edge_thickness, 0.1);
        // Centre: dx = dy = dz = −0.5 → length(max(d,0)) = 0, min(max(d),0) = −0.5.
        assert_eq!(b.evaluate(Point3D::new(0.5, 0.5, 0.5)), -0.5);
        // Along +x beyond the face: excess 1.5 on x only.
        assert_eq!(b.evaluate(Point3D::new(2.5, 0.5, 0.5)), 1.5);
        // The radius rounds the edges and keeps the dimensions.
        let mut rounded = b;
        rounded.radius = 0.25;
        assert_eq!(rounded.evaluate(Point3D::new(0.5, 0.5, 0.5)), -0.5);
        assert_eq!(rounded.evaluate(Point3D::new(2.5, 0.5, 0.5)), 1.5);
        assert_eq!(
            rounded.evaluate(Point3D::new(1.5, 1.5, 0.5)),
            1.125f64.sqrt() - 0.25
        );
        // NaN coordinates count as not positive and give a zero inner term.
        assert_eq!(b.evaluate(Point3D::new(f64::NAN, 0.5, 0.5)), 0.0);
    }

    #[test]
    fn wireframe_box_measures_to_the_edge_bars() {
        let mut b = BoxSdf {
            wireframe: true,
            ..BoxSdf::default()
        };
        // The centre: every bar term is length(w, w, 0) with w = |0.1 − 0.5| − 0.1.
        let w = (0.1f64 - 0.5).abs() - 0.1;
        assert_eq!(
            b.evaluate(Point3D::new(0.5, 0.5, 0.5)),
            (w * w + w * w).sqrt()
        );
        // On an edge.
        assert_eq!(b.evaluate(Point3D::new(0.0, 0.0, 0.5)), 0.0);
        // Inside a bar: the depth to its nearest side.
        let inside = b.evaluate(Point3D::new(0.0625, 0.0625, 0.5));
        assert!((inside - (-0.0625)).abs() < 1e-15, "{inside}");
        // The radius is not used.
        b.radius = 0.3;
        assert_eq!(b.evaluate(Point3D::new(0.0, 0.0, 0.5)), 0.0);
    }

    #[test]
    fn torus_defaults_and_ring_point() {
        let t = TorusSdf::default();
        assert_eq!(t.ring_radius, 0.4);
        assert_eq!(t.tube_radius, 0.1);
        // A point on the ring circle is inside the tube: q = 0, dz = 0 → −tube radius.
        assert_eq!(t.evaluate(Point3D::new(0.4, 0.0, 0.0)), -0.1);
        // Far away: positive.
        assert!(t.evaluate(Point3D::new(10.0, 0.0, 0.0)) > 0.0);
        // On the axis through the hole: q = −0.4, value sqrt(0.16 + dz²) − 0.1.
        let at_origin = t.evaluate(Point3D::new(0.0, 0.0, 0.0));
        assert!((at_origin - 0.3).abs() < 1e-9, "{at_origin}");
    }

    #[test]
    fn plane_defaults_and_crate_formula() {
        let p = PlaneSdf::default();
        assert_eq!(p.origin, Point3D::new(0.0, 0.0, 0.0));
        assert_eq!(p.normal, crate::types::Vector3D::new(0.0, 0.0, 1.0));
        // Signed distance along the normal.
        assert_eq!(p.evaluate(Point3D::new(1.0, 2.0, 3.0)), 3.0);
        assert_eq!(p.evaluate(Point3D::new(1.0, 2.0, -3.0)), -3.0);
        // A tilted normal is normalised.
        let mut tilted = p;
        tilted.normal = crate::types::Vector3D::new(0.0, 2.0, 0.0);
        assert_eq!(tilted.evaluate(Point3D::new(0.0, 5.0, 0.0)), 5.0);
    }

    #[test]
    fn cylinder_defaults_and_round_caps() {
        let c = CylinderSdf::default();
        assert_eq!(c.start, Point3D::new(0.0, 0.0, 0.0));
        assert_eq!(c.end, Point3D::new(0.0, 0.0, 1.0));
        assert_eq!(c.start_radius, 0.1);
        assert_eq!(c.end_radius, 0.1);
        assert_eq!(c.cap_style, CapStyle::Round);
        // On the axis inside: side distance −radius.
        assert_eq!(c.evaluate(Point3D::new(0.0, 0.0, 0.5)), -0.1);
        // Radially outside at mid height.
        assert_eq!(c.evaluate(Point3D::new(0.5, 0.0, 0.5)), 0.4);
        // Below the start: start cap region.
        assert_eq!(c.evaluate(Point3D::new(0.0, 0.0, -1.0)), 0.9);
        // Above the end: end cap region.
        assert_eq!(c.evaluate(Point3D::new(0.0, 0.0, 2.0)), 0.9);
    }

    #[test]
    fn cylinder_cap_styles_branch() {
        // Flat caps: inside → cone distance; beyond the start cap along the axis → cap
        // distance; the corner region → Euclidean norm (both positive).
        let c = CylinderSdf {
            cap_style: CapStyle::Flat,
            ..CylinderSdf::default()
        };
        assert_eq!(c.evaluate(Point3D::new(0.0, 0.0, 0.5)), -0.1);
        // On the axis extension the projection is the point itself: cone = −0.1 (inside
        // the cone), cap = 1 · 1 = 1 → their maximum.
        assert_eq!(c.evaluate(Point3D::new(0.0, 0.0, -1.0)), 1.0);
        // Off-axis beyond the cap: cone = 0.5 − 0.1, cap = 1 → sqrt(0.4² + 1²).
        let corner = c.evaluate(Point3D::new(0.5, 0.0, -1.0));
        assert!(
            (corner - (0.4f64 * 0.4 + 1.0).sqrt()).abs() < 1e-9,
            "{corner}"
        );
        // No caps: the side expression only.
        let nocaps = CylinderSdf {
            cap_style: CapStyle::Open,
            ..CylinderSdf::default()
        };
        assert_eq!(nocaps.evaluate(Point3D::new(0.0, 0.0, 0.5)), -0.1);
        // Degenerate axis (start == end): NaN.
        let base = CylinderSdf::default();
        let deg = CylinderSdf {
            end: base.start,
            ..base
        };
        assert!(deg.evaluate(Point3D::new(0.3, 0.0, 0.0)).is_nan());
    }

    #[test]
    fn cylinder_cap_style_table() {
        // (point, [cap 0, cap 1, cap 2] for radii 0.1/0.1, then for radii 0.1/0.3).
        let rows: [(Point3D, [f64; 3], [f64; 3]); 4] = [
            (
                Point3D::new(0.0, 0.0, 1.5),
                [-0.1, 0.5, 0.4],
                [-0.4, 0.5, 0.2],
            ),
            (
                Point3D::new(0.3, 0.0, -0.4),
                [0.2, 0.4472135954999579, 0.4],
                [0.28, 0.4472135954999579, 0.4],
            ),
            (
                Point3D::new(0.05, 0.0, 0.02),
                [-0.05, -0.02, -0.05],
                [-0.054, -0.02, -0.054],
            ),
            (
                Point3D::new(0.3, 0.0, 1.2),
                [0.2, 0.28284271247461895, 0.26055512754639887],
                [-0.04, 0.2, 0.06055512754639891],
            ),
        ];
        let styles = [CapStyle::Open, CapStyle::Flat, CapStyle::Round];
        for (p, equal, tapered) in rows {
            for (k, style) in styles.into_iter().enumerate() {
                let c = CylinderSdf {
                    cap_style: style,
                    ..CylinderSdf::default()
                };
                let v = c.evaluate(p);
                assert!((v - equal[k]).abs() < 1e-12, "{p:?} {style:?}: {v}");
                let c = CylinderSdf {
                    end_radius: 0.3,
                    ..c
                };
                let v = c.evaluate(p);
                assert!(
                    (v - tapered[k]).abs() < 1e-12,
                    "{p:?} {style:?} tapered: {v}"
                );
            }
        }
    }

    #[test]
    fn plane_normal_is_normalised_and_zero_normal_gives_zero() {
        let p = PlaneSdf::default();
        assert_eq!(p.evaluate(Point3D::new(1.0, 2.0, 3.0)), 3.0);
        let mut tilted = p;
        tilted.normal = crate::types::Vector3D::new(1.0, 0.0, 0.0);
        assert_eq!(tilted.evaluate(Point3D::new(1.0, 2.0, 3.0)), 1.0);
        // A non-unit normal is normalised.
        let mut scaled = p;
        scaled.normal = crate::types::Vector3D::new(0.0, 2.0, 0.0);
        assert_eq!(scaled.evaluate(Point3D::new(0.0, 5.0, 0.0)), 5.0);
        let mut oblique = p;
        oblique.normal = crate::types::Vector3D::new(3.0, 0.0, 4.0);
        assert_eq!(
            oblique.evaluate(Point3D::new(1.0, 1.0, 1.0)),
            1.4000000000000001
        );
        let mut diagonal = p;
        diagonal.normal = crate::types::Vector3D::new(1.0, 1.0, 1.0);
        assert!(
            (diagonal.evaluate(Point3D::new(1.0, 2.0, 3.0)) - 3.4641016151377553).abs() < 1e-15
        );
        // A zero-length normal gives exactly 0; a NaN normal gives NaN.
        let mut zero = p;
        zero.normal = crate::types::Vector3D::new(0.0, 0.0, 0.0);
        assert_eq!(zero.evaluate(Point3D::new(1.0, 2.0, 3.0)), 0.0);
        let mut nan = p;
        nan.normal = crate::types::Vector3D::new(f64::NAN, 0.0, 1.0);
        assert!(nan.evaluate(Point3D::new(1.0, 2.0, 3.0)).is_nan());
    }
}
