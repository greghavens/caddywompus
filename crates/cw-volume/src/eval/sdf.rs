//! The five SDF primitive evaluators (the `avkmodel::AVK*` SDF classes).
//!
//! Sign convention [N, settled]: every built-in SDF node is **negative inside and positive
//! outside**. Defaults and formulas of the five primitives are settled (section 10); the
//! individual per-term expressions of the cylinder's cap-style branches and the `PlaneSDF`
//! formula are UNCERTAIN-84 / registered in the crate's UNCERTAIN register and pinned by
//! `uncertain_plane_sdf` and the cylinder branch test below.
//!
//! All values are in AVK's own length units; how the host scales them to centimetres is not
//! settled (the crate treats them as cm).

use crate::types::Point3D;

/// `SphereSDF`: value `|p − center| − radius`. Defaults: `radius` 1, `center` (0, 0, 0).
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
        (p - self.center).length() - self.radius
    }
}

/// `BoxSDF`: with per-axis excess `d = |p − center| − h` (`h` half of `dimensions`), the
/// value is `length(max(d, 0)) + min(max(dx, dy, dz), 0) − radius`, so `radius` rounds and
/// grows the box. Defaults: `radius` 0, `center` (0.5, 0.5, 0.5), `dimensions` (1, 1, 1),
/// `wireframe` false, `edge thickness` 0.1.
///
/// The settled formula uses neither `wireframe` nor `edge thickness`; the crate stores them
/// and leaves their effect (rendering-side, presumably) open.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxSdf {
    /// The box radius (default 0): rounds and grows the box.
    pub radius: f64,
    /// The box centre (default (0.5, 0.5, 0.5)).
    pub center: Point3D,
    /// The box dimensions (default (1, 1, 1)); `h` is half of it [I].
    pub dimensions: crate::types::Vector3D,
    /// The wireframe flag (default false); no effect on the settled formula.
    pub wireframe: bool,
    /// The edge thickness (default 0.1); no effect on the settled formula.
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
    /// Evaluates the settled box formula.
    #[must_use]
    pub fn evaluate(&self, p: Point3D) -> f64 {
        let h = self.dimensions * 0.5;
        let dx = (p.x - self.center.x).abs() - h.x;
        let dy = (p.y - self.center.y).abs() - h.y;
        let dz = (p.z - self.center.z).abs() - h.z;
        let outside =
            (dx.max(0.0) * dx.max(0.0) + dy.max(0.0) * dy.max(0.0) + dz.max(0.0) * dz.max(0.0))
                .sqrt();
        let inside = dx.max(dy).max(dz).min(0.0);
        outside + inside - self.radius
    }
}

/// `TorusSDF`: the axis is local Z; `q = sqrt(dx² + dy²) − ring radius`, value
/// `sqrt(q² + dz²) − tube radius`. Defaults: `center` (0, 0, 0), `ring radius` 0.4,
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
    /// Evaluates the settled torus formula (axis local Z).
    #[must_use]
    pub fn evaluate(&self, p: Point3D) -> f64 {
        let d = p - self.center;
        let q = (d.x * d.x + d.y * d.y).sqrt() - self.ring_radius;
        (q * q + d.z * d.z).sqrt() - self.tube_radius
    }
}

/// `PlaneSDF`: defaults `origin` (0, 0, 0), `normal` (0, 0, 1).
///
/// The evaluation formula is settled (UNCERTAIN register item 15): the original evaluator is a
/// plain dot product `dot(p − origin, normal)` with no normalization (function address
/// recorded in the registry). The crate
/// normalizes, `dot(p − origin, normal/|normal|)`, so it matches the original only for unit
/// normals. A zero-length normal is not refused by the crate; the division yields NaN (the
/// original returns 0).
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
    /// Evaluates the crate's signed plane distance (normalized; see UNCERTAIN item 15).
    #[must_use]
    pub fn evaluate(&self, p: Point3D) -> f64 {
        let d = p - self.origin;
        let n = self.normal;
        let len = (n.x * n.x + n.y * n.y + n.z * n.z).sqrt();
        if len == 0.0 {
            return f64::NAN;
        }
        (d.x * n.x + d.y * n.y + d.z * n.z) / len
    }
}

/// The cylinder cap styles of the `cap style` property.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CapStyle {
    /// No caps (style 0): its own expression (a crate stand-in, UNCERTAIN-84).
    NoCaps = 0,
    /// Flat caps (style 1): clamp t and combine a cap distance and a cone distance.
    FlatCaps = 1,
    /// Round caps (style 2): three region expressions selected from the unclamped t.
    RoundCaps = 2,
}

/// `CylinderSDF`: the formula writer projects the point onto the axis (parameter t, 0 at
/// the start point and 1 at the end point) and blends the two radii linearly, then branches
/// on `cap style` (the writer sequence recorded in the registry). Defaults: `start point` (0, 0, 0), `end point` (0, 0, 1), both radii
/// 0.1, `cap style` 2 (round).
///
/// The projection, the linear radius blend and the branch structure are settled; the
/// individual expressions are UNCERTAIN-84 (term-by-term reading of the writer still
/// needed). The crate implements documented stand-ins:
///
/// - **round caps (2)**: `t < 0` → `|p − start| − start radius` (start cap region);
///   `0 ≤ t ≤ 1` → the side `radial − blended radius`; `t > 1` → `|p − end| − end radius`.
/// - **flat caps (1)**: the cone distance and the axial excess beyond the slab (negative
///   inside the slab), combined as the settled text says: Euclidean norm of the two when
///   both are positive, otherwise their maximum.
/// - **no caps (0)**: the side expression with the clamped blend radius.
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
            cap_style: CapStyle::RoundCaps,
        }
    }
}

impl CylinderSdf {
    /// Evaluates the projected-point expression for the configured cap style.
    #[must_use]
    pub fn evaluate(&self, p: Point3D) -> f64 {
        let axis = self.end - self.start;
        let axis_sq = axis.length_squared();
        // Projection parameter: 0 at the start point, 1 at the end point. A degenerate
        // axis (start == end) projects to t = 0.
        let t = if axis_sq == 0.0 {
            0.0
        } else {
            ((p - self.start).x * axis.x
                + (p - self.start).y * axis.y
                + (p - self.start).z * axis.z)
                / axis_sq
        };
        let axis_len = axis_sq.sqrt();
        let radial_point = Point3D::new(
            self.start.x + t * axis.x,
            self.start.y + t * axis.y,
            self.start.z + t * axis.z,
        );
        let radial = (p - radial_point).length();
        let blend = |tc: f64| self.start_radius + (self.end_radius - self.start_radius) * tc;
        match self.cap_style {
            CapStyle::RoundCaps => {
                if t < 0.0 {
                    (p - self.start).length() - self.start_radius
                } else if t > 1.0 {
                    (p - self.end).length() - self.end_radius
                } else {
                    radial - blend(t)
                }
            }
            CapStyle::FlatCaps => {
                let tc = t.clamp(0.0, 1.0);
                let cone = radial - blend(tc);
                let cap = if t < 0.0 {
                    -t * axis_len
                } else if t > 1.0 {
                    (t - 1.0) * axis_len
                } else {
                    // Inside the slab the cap distance is a stand-in that always loses
                    // to the cone distance (UNCERTAIN-84).
                    cone - 1.0 - radial
                };
                if cone > 0.0 && cap > 0.0 {
                    (cone * cone + cap * cap).sqrt()
                } else {
                    cone.max(cap)
                }
            }
            CapStyle::NoCaps => radial - blend(t.clamp(0.0, 1.0)),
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
    fn box_defaults_and_settled_formula() {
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
        // Radius grows the box.
        let mut grown = b;
        grown.radius = 0.25;
        assert_eq!(grown.evaluate(Point3D::new(0.5, 0.5, 0.5)), -0.75);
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
        // Crate stand-in: signed distance along the normal.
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
        assert_eq!(c.cap_style, CapStyle::RoundCaps);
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
            cap_style: CapStyle::FlatCaps,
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
            cap_style: CapStyle::NoCaps,
            ..CylinderSdf::default()
        };
        assert_eq!(nocaps.evaluate(Point3D::new(0.0, 0.0, 0.5)), -0.1);
        // Degenerate axis (start == end): t = 0, radial from the point.
        let base = CylinderSdf::default();
        let deg = CylinderSdf {
            end: base.start,
            ..base
        };
        let dv = deg.evaluate(Point3D::new(0.3, 0.0, 0.0));
        assert!((dv - 0.2).abs() < 1e-9, "{dv}");
    }

    #[test]
    fn uncertain_plane_sdf() {
        // UNCERTAIN register item 15 (resolved 2026-12-21): the original evaluator is a plain
        // dot product dot(p − origin, normal) with no normalization (function address
        // recorded in the registry). The crate
        // normalizes, so the two agree for unit normals and diverge otherwise.
        let p = PlaneSdf::default();
        assert_eq!(p.evaluate(Point3D::new(1.0, 2.0, 3.0)), 3.0);
        let mut tilted = p;
        tilted.normal = crate::types::Vector3D::new(1.0, 0.0, 0.0);
        // Crate: dot((1,2,3),(1,0,0))/1 = 1.
        assert_eq!(tilted.evaluate(Point3D::new(1.0, 2.0, 3.0)), 1.0);
        // Divergence: a non-unit normal is used as-is by the original (raw dot product),
        // normalised by the crate.
        let mut scaled = p;
        scaled.normal = crate::types::Vector3D::new(0.0, 2.0, 0.0);
        assert_eq!(scaled.evaluate(Point3D::new(0.0, 5.0, 0.0)), 5.0);
        // Divergence: a zero-length normal yields the raw dot product 0 in the original;
        // the crate divides by the zero length and yields NaN.
        let mut zero = p;
        zero.normal = crate::types::Vector3D::new(0.0, 0.0, 0.0);
        assert!(zero.evaluate(Point3D::new(1.0, 2.0, 3.0)).is_nan());
    }
}
