//! A face's initial grid: how many lines the kernel's faceter lays across each parameter
//! direction of an analytic surface before the grid is cut by the face's boundary.
//!
//! Each surface gets a scale record: per direction, the speed of the surface along it
//! (length per parameter unit), the turn rate of its normal, and its radius of
//! curvature. The count along a direction is the largest of: 1, the steps of the maximum
//! edge length, the steps of the surface's own angle step (π/4 down a sphere, π/2 round
//! a sphere, a torus or a cone), the steps of the normal tolerance, and the steps whose
//! chord height stays within the surface tolerance; at least the minimum lines, at most
//! the grid limit (which a minimum edge length lowers).

use cw_geom::Surface;

use super::refinement::Refinement;
use cw_math::Point2;
use cw_math::eval::{EvalError, SurfaceEvaluator};

/// The kernel's absolute (distance) tolerance.
const RESABS: f64 = 1e-6;

/// A face's box in parameter space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UvBox {
    /// Whether the box is empty.
    pub empty: bool,
    /// The low corner.
    pub u0: f64,
    /// The low corner.
    pub v0: f64,
    /// The high corner.
    pub u1: f64,
    /// The high corner.
    pub v1: f64,
}

impl UvBox {
    /// The range along `dir` (1 for u, 2 for v): `None` when empty or inverted.
    fn range(&self, dir: Direction) -> Option<(f64, f64)> {
        let (lo, hi) = match dir {
            Direction::U => (self.u0, self.u1),
            Direction::V => (self.v0, self.v1),
        };
        (!self.empty && lo <= hi).then_some((lo, hi))
    }
}

/// A parameter direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Along u.
    U,
    /// Along v.
    V,
}

/// The kernel's surface kinds, as its faceter numbers them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfaceKind {
    /// A plane.
    Plane = 1,
    /// A cone or cylinder (circular or elliptical).
    Cone = 2,
    /// A sphere.
    Sphere = 3,
    /// A torus.
    Torus = 4,
    /// A spline surface.
    Spline = 5,
}

/// A surface's scale record and angle steps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridScale {
    /// The ten scale values, in the kernel's order.
    pub s: [f64; 10],
    /// The angle step down u (0 when none).
    pub step_u: f64,
    /// The angle step along v (0 when none).
    pub step_v: f64,
    /// The surface kind.
    pub kind: SurfaceKind,
}

impl GridScale {
    /// Per direction: speed, normal-turn scale, radius of curvature, normal radius.
    fn along(&self, dir: Direction) -> (f64, f64, f64, f64) {
        let s = &self.s;
        match dir {
            Direction::U => (s[4], s[2], s[7], s[1]),
            Direction::V => (s[5], s[3], s[6], s[0]),
        }
    }
}

/// The kind of a surface.
#[must_use]
pub fn kind_of(surface: &Surface) -> SurfaceKind {
    match surface {
        Surface::Plane(_) => SurfaceKind::Plane,
        Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::EllipticalCylinder(_)
        | Surface::EllipticalCone(_) => SurfaceKind::Cone,
        Surface::Sphere(_) => SurfaceKind::Sphere,
        Surface::Torus(_) => SurfaceKind::Torus,
        _ => SurfaceKind::Spline,
    }
}

fn dist(a: cw_math::Point3, b: cw_math::Point3) -> f64 {
    let (x, y, z) = (a.x - b.x, a.y - b.y, a.z - b.z);
    (x * x + y * y + z * z).sqrt()
}

/// A cone's record: its radii at both ends of the face's axial range (measured across
/// four quarter-turn points) and its speed along the axis.
fn cone_scale(surface: &Surface, b: &UvBox) -> Result<[f64; 10], EvalError> {
    let (u0, u1) = match b.range(Direction::U) {
        Some((lo, hi)) => (lo, hi),
        None => (1.0, 0.0),
    };
    let v0 = match b.range(Direction::V) {
        Some((lo, _)) => lo,
        _ => 1.0,
    };
    let quarter = [
        0.0,
        std::f64::consts::FRAC_PI_2,
        std::f64::consts::PI,
        4.71238898038469,
    ];
    let at = |u: f64, k: usize| -> Result<cw_math::Point3, EvalError> {
        Ok(surface.evaluate(Point2::new(u, v0 + quarter[k]), 0)?.point)
    };
    let p: Vec<_> = (0..4).map(|k| at(u0, k)).collect::<Result<_, _>>()?;
    let q: Vec<_> = (0..4).map(|k| at(u1, k)).collect::<Result<_, _>>()?;
    let half = |a, c| dist(a, c) * 0.5;
    let (pa, qa) = (half(p[0], p[2]), half(q[0], q[2]));
    let da = if pa <= qa { qa } else { pa };
    let (pb, qb) = (half(p[1], p[3]), half(q[1], q[3]));
    let db = if pb <= qb { qb } else { pb };
    let (rmax, rmin) = if da < db { (db, da) } else { (da, db) };
    let g0 = dist(q[0], p[0]);
    let g1 = dist(q[1], p[1]);
    let generator = if g0 <= g1 { g1 } else { g0 };
    let du = u1 - u0;
    let sp = if du.abs() <= RESABS {
        1.0
    } else {
        generator / du.abs()
    };
    Ok([rmin, 0.0, sp, rmax, sp, rmax, rmin, 0.0, sp, rmax])
}

/// The scale record of an analytic surface over the face's box; `None` for a spline
/// surface.
///
/// # Errors
/// An evaluation failure.
pub fn analytic_scale(surface: &Surface, b: &UvBox) -> Result<Option<GridScale>, EvalError> {
    let half_pi = std::f64::consts::FRAC_PI_2;
    let kind = kind_of(surface);
    let g = match surface {
        Surface::Sphere(sp) => {
            let r = sp.radius().abs();
            GridScale {
                s: [r; 10],
                step_u: std::f64::consts::FRAC_PI_4,
                step_v: half_pi,
                kind,
            }
        }
        Surface::Torus(t) => {
            let minor = t.minor_radius().abs();
            let outer = (minor + t.major_radius()).abs();
            GridScale {
                s: [
                    outer, minor, minor, outer, minor, outer, outer, minor, minor, outer,
                ],
                step_u: half_pi,
                step_v: half_pi,
                kind,
            }
        }
        Surface::Plane(_) => {
            let d = surface.evaluate(Point2::new(0.0, 0.0), 1)?;
            let su = d.du.length();
            GridScale {
                s: [0.0, 0.0, 1.0, 1.0, su, su, 0.0, 0.0, 1.0, 1.0],
                step_u: 0.0,
                step_v: 0.0,
                kind,
            }
        }
        Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::EllipticalCylinder(_)
        | Surface::EllipticalCone(_) => GridScale {
            s: cone_scale(surface, b)?,
            step_u: 0.0,
            step_v: half_pi,
            kind,
        },
        _ => return Ok(None),
    };
    Ok(Some(g))
}

/// The face settings the grid counts use.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridSettings {
    /// The surface tolerance (cm); 0 or below when unset.
    pub surface_tol: f64,
    /// The maximum edge length (cm); 0 when unlimited.
    pub max_edge_length: f64,
    /// The normal tolerance (degrees, at least 1 when set); 0 or below when unset.
    pub normal_tol: f64,
    /// The most grid lines per direction.
    pub max_grid_lines: i32,
    /// The fewest lines along u and along v.
    pub min_u_lines: i32,
    /// The fewest lines along v.
    pub min_v_lines: i32,
    /// The minimum edge length (cm); 0 when unset.
    pub min_edge_length: f64,
}

impl GridSettings {
    /// The settings a face's grid is made with, read from its refinement, and the grid
    /// aspect ratio. A surface tolerance of exactly −1 means the dynamic surface tolerance.
    /// A normal tolerance between 0 and 1 degree is raised to 1. With no grid limit the
    /// limit is `face_lines` but at least 512 and at most 4096; a helix surface's limit is
    /// 4096; a limit of exactly 512 is raised to `face_lines` when that is larger. The
    /// working face starts with −1 face lines.
    #[must_use]
    pub fn for_face(r: &Refinement, face_lines: i32, helix: bool) -> (Self, f64) {
        let mut surface_tol = r.surface_tol();
        if surface_tol == -1.0 {
            surface_tol = r.dynamic_surface_tol();
        }
        let mut normal_tol = r.normal_tol();
        if 0.0 < normal_tol && normal_tol < 1.0 {
            normal_tol = 1.0;
        }
        let mut max_grid_lines = r.max_grid_lines();
        if max_grid_lines == 0 {
            max_grid_lines = face_lines.clamp(512, 4096);
        } else if helix {
            max_grid_lines = 4096;
        } else if max_grid_lines == 512 {
            max_grid_lines = face_lines.max(512);
        }
        (
            Self {
                surface_tol,
                max_edge_length: r.max_edge_length(),
                normal_tol,
                max_grid_lines,
                min_u_lines: r.min_u_grid_lines(),
                min_v_lines: r.min_v_grid_lines(),
                min_edge_length: r.min_edge_length(),
            },
            r.grid_aspect_ratio(),
        )
    }
}

/// Truncates like the kernel's conversion of a double to an int.
pub(crate) fn trunc(x: f64) -> i32 {
    if x.is_finite() && x > f64::from(i32::MIN) - 1.0 && x < f64::from(i32::MAX) + 1.0 {
        x as i32
    } else {
        i32::MIN
    }
}

fn asin_clamped(x: f64) -> f64 {
    if 1.0 < x {
        std::f64::consts::FRAC_PI_2
    } else if x < -1.0 {
        -std::f64::consts::FRAC_PI_2
    } else {
        x.asin()
    }
}

/// The intervals along `dir`. `extra` carries the torus's arc step from u to v.
fn line_count(
    b: &UvBox,
    g: &GridScale,
    dir: Direction,
    step: f64,
    min_lines: i32,
    s: &GridSettings,
    extra: &mut f64,
) -> i32 {
    let (len, k, r, nrad) = g.along(dir);
    let span = match b.range(dir) {
        Some((lo, hi)) => hi - lo,
        None => 0.0 - 1.0,
    };
    let a = span.abs();
    let mut n: i32 = 1;
    if 0.0 < s.max_edge_length && s.max_edge_length < len * a {
        n = trunc((len * a) / s.max_edge_length + 0.9).max(1);
    }
    if 0.0 < step {
        n = n.max(trunc(a / step + 0.9));
    }
    if 0.0 < nrad && 0.0 < k && 0.0 < s.normal_tol {
        let mut st = ((s.normal_tol * std::f64::consts::PI) / 180.0) * nrad;
        st = if RESABS * k <= st { st / k } else { RESABS };
        n = n.max(trunc(a / st + 0.9));
    }
    if 0.0 < r && 0.0 < len && 0.0 < s.surface_tol {
        let c = (1.0 - s.surface_tol / r).max(0.0);
        let ang = if c <= 1.0 {
            if -1.0 <= c {
                c.acos()
            } else {
                std::f64::consts::PI
            }
        } else {
            0.0
        };
        let mut st = (ang + ang) * r;
        st = if RESABS * len <= st { st / len } else { RESABS };
        n = n.max(trunc(a / st + 0.9));
    }
    let mut cap = s.max_grid_lines;
    let mel = s.min_edge_length;
    if 1e-11 < nrad && 0.0 < mel {
        match g.kind {
            SurfaceKind::Sphere => {
                let q = mel / nrad;
                cap = if q <= 0.0 {
                    trunc(a / 0.0)
                } else {
                    trunc(a / q.sqrt())
                };
            }
            SurfaceKind::Cone => {
                let t = asin_clamped((mel * 0.5) / nrad);
                cap = trunc(a / (t + t));
            }
            SurfaceKind::Torus => {
                let s1 = g.s[1];
                let d = g.s[0] - s1;
                match dir {
                    Direction::U => {
                        let t = asin_clamped((mel * 0.5) / s1.abs());
                        cap = trunc(a / (t + t));
                    }
                    Direction::V => {
                        if RESABS + s1.abs() < d {
                            let t = asin_clamped((mel * 0.5) / (d - s1.abs()));
                            cap = trunc(a / (t + t));
                        }
                        let e = *extra;
                        let root = |w: f64| {
                            let q = (s1 * s1 * 4.0 - e * e) * w * ((s1 + s1) - w);
                            if 0.0 < q { q.sqrt() } else { 0.0 }
                        };
                        if 1e-11 < d && d <= s1.abs() - RESABS {
                            let den = ((((s1 - d) * e + root(d)) * e) / (s1 * s1 + s1 * s1)).abs();
                            let t = asin_clamped((mel * 0.5) / den);
                            cap = trunc(a / (t + t));
                        }
                        if d < 0.0 {
                            let w = d.abs();
                            let den = (((root(w) - (s1 - w) * e) * e) / (s1 * s1 + s1 * s1)).abs();
                            let t = asin_clamped((mel * 0.5) / den);
                            cap = trunc(a / (t + t));
                        }
                    }
                }
            }
            _ => {}
        }
    }
    if n <= min_lines {
        n = min_lines;
    }
    if 0 < cap && cap <= n {
        n = cap;
    }
    if 1e-11 < nrad && 0.0 < mel && g.kind == SurfaceKind::Torus && dir == Direction::U {
        *extra = (a * g.s[1]) / f64::from(n);
    }
    n
}

/// The initial grid's intervals along u and along v. Along u the fewest lines are the
/// refinement's v minimum and along v its u minimum, as the kernel pairs them; v is laid
/// first unless a minimum edge length is set.
#[must_use]
pub fn grid_counts(b: &UvBox, g: &GridScale, s: &GridSettings) -> (i32, i32) {
    let mut extra = 0.0;
    if s.min_edge_length <= 0.0 {
        let nv = line_count(b, g, Direction::V, g.step_v, s.min_u_lines, s, &mut extra);
        let nu = line_count(b, g, Direction::U, g.step_u, s.min_v_lines, s, &mut extra);
        (nu, nv)
    } else {
        let nu = line_count(b, g, Direction::U, g.step_u, s.min_v_lines, s, &mut extra);
        let nv = line_count(b, g, Direction::V, g.step_v, s.min_u_lines, s, &mut extra);
        (nu, nv)
    }
}

/// One direction's grid lines: `n` equal intervals from `lo` to `hi`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ladder {
    /// The intervals.
    pub n: i32,
    /// The first line.
    pub lo: f64,
    /// The last line.
    pub hi: f64,
    /// The spacing (1 when there is no interval or no range).
    pub spacing: f64,
}

impl Ladder {
    fn new(n: i32, a: f64, b: f64) -> Self {
        let (lo, hi) = if b < a { (b, a) } else { (a, b) };
        let mut l = Self {
            n,
            lo,
            hi,
            spacing: 1.0,
        };
        if n != 0 && hi != lo {
            l.spacing = (hi - lo) / f64::from(n);
        }
        l
    }

    /// Resets the intervals to `n` (at most `max` when that is positive).
    fn set(&mut self, n: i32, max: i32) {
        if 0 < n {
            let n = if max < n && 0 < max { max } else { n };
            self.n = n;
            self.spacing = if self.hi != self.lo {
                (self.hi - self.lo) / f64::from(n)
            } else {
                1.0
            };
        }
    }

    /// The parameter of every line, first to last.
    #[must_use]
    pub fn lines(&self) -> Vec<f64> {
        (0..=self.n.max(0))
            .map(|i| self.lo + f64::from(i) * self.spacing)
            .collect()
    }
}

/// A face's initial grid and the parameter scaling its triangulation works in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceGrid {
    /// The lines along u.
    pub u: Ladder,
    /// The lines along v.
    pub v: Ladder,
    /// The factors u and v are multiplied by.
    pub scale: (f64, f64),
}

/// The initial grid of a face on an analytic surface: the line counts, rebalanced so no
/// cell is longer than `aspect` times its width (when `aspect` is positive), and the
/// scaling that makes the cells' sides comparable.
#[must_use]
pub fn face_grid(b: &UvBox, g: &GridScale, s: &GridSettings, aspect: f64) -> FaceGrid {
    let (nu, nv) = grid_counts(b, g, s);
    let mut u = Ladder::new(nu, b.u0, b.u1);
    let mut v = Ladder::new(nv, b.v0, b.v1);
    let v_first = s.min_edge_length <= 0.0;
    if 0.0 < aspect && (1 < nu || 1 < nv) {
        let a = if aspect < 1.0 { 1.0 / aspect } else { aspect };
        let (s9, s8) = (g.s[9], g.s[8]);
        let (g0, g1) = if v_first {
            (&mut v, &mut u)
        } else {
            (&mut u, &mut v)
        };
        let d0 = s9 * g0.spacing;
        let d1 = s8 * g1.spacing;
        let lim1 = d1.abs() * a;
        if d0.abs() <= lim1 || d1.abs() <= RESABS {
            let lim0 = d0.abs() * a;
            if lim0 < d1.abs() && RESABS < d0.abs() {
                let n = ((g1.hi - g1.lo).abs() * s8 / lim0 + 0.9) as i32;
                g1.set(n, s.max_grid_lines);
            }
        } else {
            let n = ((g0.hi - g0.lo).abs() * s9 / lim1 + 0.9) as i32;
            g0.set(n, s.max_grid_lines);
        }
    }
    let (s4, s5) = (g.s[4], g.s[5]);
    let mut scale = (1.0, 1.0);
    if s4 != 0.0 && s5 != 0.0 {
        let (first, second) = if v_first { (v, u) } else { (u, v) };
        let r = (first.spacing * s5) / (second.spacing * s4);
        if r != 0.0 {
            scale = (1.0 / (r * s4), 1.0 / s5);
        }
    }
    FaceGrid { u, v, scale }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_geom::Plane;
    use cw_math::{Point3, Vector3};

    /// The render settings Fusion meshes a 4 × 3 × 2 cm box with (level 13: the surface
    /// tolerance is the box diagonal over 2¹³, the edge limit 5% of it, the normal
    /// tolerance 30°) give its flat faces the grids its captured render mesh has:
    /// 15 × 12, 15 × 8 and 12 × 8 cells, two triangles each, 1,584 in all.
    #[test]
    fn box_faces_get_the_recorded_render_grids() {
        let diag = (4.0f64 * 4.0 + 3.0 * 3.0 + 2.0 * 2.0).sqrt();
        let s = GridSettings {
            surface_tol: diag / 8192.0,
            max_edge_length: diag * 0.05,
            normal_tol: 30.0,
            max_grid_lines: 512,
            min_u_lines: 0,
            min_v_lines: 0,
            min_edge_length: 0.0,
        };
        let plane = Surface::Plane(Plane::create(Point3::ORIGIN, Vector3::Z).expect("plane"));
        let mut triangles = 0;
        for (w, h, want) in [
            (4.0, 3.0, (15, 12)),
            (4.0, 2.0, (15, 8)),
            (3.0, 2.0, (12, 8)),
        ] {
            let b = UvBox {
                empty: false,
                u0: 0.0,
                v0: 0.0,
                u1: w,
                v1: h,
            };
            let g = analytic_scale(&plane, &b).expect("eval").expect("analytic");
            let grid = face_grid(&b, &g, &s, 0.0);
            assert_eq!((grid.u.n, grid.v.n), want, "{w} × {h}");
            triangles += 2 * 2 * grid.u.n * grid.v.n;
        }
        assert_eq!(triangles, 1584);
    }
}
