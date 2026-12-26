//! A face's boundary in the faceter's parameter space: every faceted edge point of every
//! loop becomes a half-edge use, the loops are closed up where the surface is closed, and
//! the face's parameter box is set from what they enclose.

use cw_geom::{Curve3D, Surface};
use cw_math::eval::SurfaceEvaluator;
use cw_math::{Point2, Point3};

use super::closure::{closure, same_point, singular_positions};
use super::edge::EdgePoint;
use super::grid::{SurfaceKind, UvBox, kind_of};
use super::mesh::{AT_VERTEX, Link, ON_BOX, SEAM_SIDE, SINGULAR, UseId, UseSet};
use super::refinement::Refinement;
use super::seam;

/// The kernel's absolute (distance) tolerance.
pub const RESABS: f64 = 1e-6;
/// The kernel's parameter tolerance.
pub const RESNOR: f64 = 1e-10;

/// One coedge of a face loop, as the boundary walk reads it.
#[derive(Clone, Copy, Debug)]
pub struct BoundaryCoedge<'a> {
    /// The coedge's index in the face's coedge order.
    pub index: usize,
    /// The edge's index.
    pub edge: usize,
    /// Whether the coedge runs with its edge.
    pub forward: bool,
    /// The edge's faceted points, in the edge's direction; `None` for an edge without
    /// geometry (a pole).
    pub points: Option<&'a [EdgePoint]>,
    /// The start vertex of the edge (its only vertex for a pole).
    pub edge_start: Point3,
    /// The coedge's start vertex.
    pub start: Point3,
    /// Whether another coedge of the same edge lies on this face (a seam).
    pub seam: bool,
    /// Whether the edge's other coedge lies in the same loop.
    pub partner_in_loop: bool,
    /// The edge's curve (none for an edge without geometry).
    pub curve: Option<&'a Curve3D>,
}

/// A face being faceted.
#[derive(Clone, Debug)]
pub struct WorkingFace<'a> {
    /// The face's surface.
    pub surface: &'a Surface,
    /// The exact parameterization of a rolling-ball blend whose surface is its fitted
    /// spline: boundary points take their parameters from it, as the kernel's do.
    pub blend: Option<&'a cw_geom::blend::RollingBall>,
    /// +1, or −1 when the parameters are flipped along u (a left-handed surface or a
    /// reversed face, not both).
    pub sense: i32,
    /// The working parameter box.
    pub uv_box: UvBox,
    /// The surface's u range the box covers.
    pub u_range: (f64, f64),
    /// The surface's v range the box covers.
    pub v_range: (f64, f64),
    /// The u period (0 when not periodic).
    pub u_period: f64,
    /// The v period (0 when not periodic).
    pub v_period: f64,
    /// Whether the face needs a grid.
    pub needs_grid: bool,
    /// The refinement in force.
    pub refinement: Refinement,
    /// The working mesh.
    pub mesh: UseSet,
    /// How many sides of the box are singular.
    pub singular_sides: i32,
    /// Each coedge's end parameter on its edge, by coedge index.
    pub coedge_end: Vec<f64>,
    /// Whether each coedge, by coedge index, is a seam of the face.
    pub coedge_seam: Vec<bool>,
    /// Whether each coedge, by coedge index, is in a loop of more than one coedge whose
    /// every coedge has its edge's other coedge in the same loop.
    pub coedge_doubled_loop: Vec<bool>,
    /// Whether the face is reversed against its surface.
    pub reversed: bool,
    /// Whether a loop of the face bounds it from outside.
    pub has_periphery: bool,
    /// Whether a loop of the face is a hole.
    pub has_hole: bool,
    /// The face's area, measured to 128 times the absolute resolution.
    pub face_area: f64,
    /// The points of the face's vertices.
    pub vertex_points: Vec<Point3>,
    /// Each coedge's edge curve, by coedge index (none for an edge without geometry).
    pub coedge_curve: Vec<Option<&'a Curve3D>>,
    /// Whether a face of the body grids to its edges, so seam splits move onto edge curves.
    pub project_splits: bool,
    /// How many edges seam splitting has split.
    pub split_count: u32,
}

impl<'a> WorkingFace<'a> {
    /// A working face on `surface`, reversed or not, with the surface's whole range as its
    /// box.
    pub fn new(surface: &'a Surface, reversed: bool, refinement: Refinement) -> Self {
        let left = left_handed(surface);
        let mut sense = if left { -1 } else { 1 };
        if reversed {
            sense = -sense;
        }
        let ur = surface.u_range();
        let vr = surface.v_range();
        let mut wf = Self {
            surface,
            blend: None,
            sense,
            uv_box: UvBox {
                empty: true,
                u0: 1.0,
                v0: 1.0,
                u1: 0.0,
                v1: 0.0,
            },
            u_range: (ur.start, ur.end),
            v_range: (vr.start, vr.end),
            u_period: surface.period_u().unwrap_or(0.0),
            v_period: surface.period_v().unwrap_or(0.0),
            needs_grid: false,
            refinement,
            mesh: UseSet::default(),
            singular_sides: 0,
            coedge_end: Vec::new(),
            coedge_seam: Vec::new(),
            coedge_doubled_loop: Vec::new(),
            reversed,
            has_periphery: false,
            has_hole: false,
            face_area: 0.0,
            vertex_points: Vec::new(),
            coedge_curve: Vec::new(),
            project_splits: false,
            split_count: 0,
        };
        let a = wf.forward(Point2::new(ur.start, vr.start));
        let b = wf.forward(Point2::new(ur.end, vr.end));
        wf.uv_box = UvBox {
            empty: false,
            u0: a.x.min(b.x),
            v0: a.y.min(b.y),
            u1: a.x.max(b.x),
            v1: a.y.max(b.y),
        };
        wf
    }

    /// Surface parameters to working parameters.
    pub fn forward(&self, uv: Point2) -> Point2 {
        if self.sense < 0 {
            Point2::new(-uv.x, uv.y)
        } else {
            uv
        }
    }

    /// Working parameters to surface parameters.
    pub fn inverse(&self, uv: Point2) -> Point2 {
        self.forward(uv)
    }

    /// The working parameters of a point on the surface. A spline surface takes its
    /// closest point: an edge on it (a loft's profile, say) may lie off the surface by up
    /// to the fit tolerance.
    pub fn uv_of(&self, p: Point3) -> Point2 {
        let uv = match self.surface {
            Surface::Nurbs(n) => {
                let near = n.closest_parameters(p);
                // A rolling-ball blend's points take their true parameters, which run
                // past the fitted spline's range by its fit error near the blend's edges.
                let r = self
                    .blend
                    .and_then(|b| b.parameters(p, Some(near)))
                    .unwrap_or(near);
                Some(r)
            }
            s => s.parameter_at_point(p).ok(),
        }
        .unwrap_or(Point2::new(0.0, 0.0));
        self.forward(adjust_periodic(self, uv))
    }

    /// Whether the surface is singular at u (surface parameters).
    pub fn singular_u(&self, u: f64) -> bool {
        self.surface
            .singularities_u()
            .as_slice()
            .iter()
            .any(|s| (u - s).abs() <= RESNOR)
    }

    /// Whether the surface is singular at v (surface parameters).
    pub fn singular_v(&self, v: f64) -> bool {
        self.surface
            .singularities_v()
            .as_slice()
            .iter()
            .any(|s| (v - s).abs() <= RESNOR)
    }

    /// The box's u ends, flipped back to surface parameters.
    fn box_u_ends(&self) -> (f64, f64) {
        let b = &self.uv_box;
        let (mut a, mut c) = if b.empty || b.u1 < b.u0 {
            (1.0, 0.0)
        } else {
            (b.u0, b.u1)
        };
        if self.sense < 0 {
            a = -a;
            c = -c;
        }
        (a, c)
    }

    /// Whether the surface is singular at the low and the high u end of the box.
    pub fn singular_u_ends(&self) -> (bool, bool) {
        let (mut a, mut b) = self.box_u_ends();
        let cone = match self.surface {
            Surface::Cone(c) => Some((c.half_angle(), c.u_range())),
            Surface::EllipticalCone(c) => Some((c.half_angle(), c.u_range())),
            _ => None,
        };
        if let Some((half, r)) = cone
            && RESNOR <= half.sin().abs()
        {
            let apex = if 0.0 < half { r.start } else { r.end };
            if 2.0 * (a - apex).abs() < RESABS {
                a = apex;
            }
            if 2.0 * (b - apex).abs() < RESABS {
                b = apex;
            }
        }
        let (mut lo, mut hi) = (self.singular_u(a), self.singular_u(b));
        if let Surface::Torus(t) = self.surface
            && super::closure::vortex(t.major_radius(), t.minor_radius())
            && (!lo || !hi)
        {
            // A tube touching its axis: an end is singular when a vertex of the face
            // sits at the apex just off the centre on that side.
            let d = (RESABS * t.major_radius().abs() * 0.5).sqrt();
            let (c, ax) = (t.origin(), t.axis());
            let up = c + ax * d;
            let down = c - ax * d;
            let (top, bottom) = if self.sense < 0 {
                (&mut lo, &mut hi)
            } else {
                (&mut hi, &mut lo)
            };
            for &p in &self.vertex_points {
                if !*top && same_point(p, up, RESABS) {
                    *top = true;
                }
                if !*bottom && same_point(p, down, RESABS) {
                    *bottom = true;
                }
            }
        }
        (lo, hi)
    }

    /// The box's v ends.
    pub fn box_v_ends(&self) -> (f64, f64) {
        let b = &self.uv_box;
        if b.empty || b.v1 < b.v0 {
            (0.0, 0.0)
        } else {
            (b.v0, b.v1)
        }
    }
}

/// Whether `surface`'s parameters run left-handed about its normal.
pub fn left_handed(surface: &Surface) -> bool {
    let ur = surface.u_range();
    let vr = surface.v_range();
    let mid = |a: f64, b: f64| {
        if a.is_finite() && b.is_finite() && a.abs() < f64::MAX && b.abs() < f64::MAX {
            0.5 * (a + b)
        } else if a.is_finite() && a.abs() < f64::MAX {
            a + 1.0
        } else if b.is_finite() && b.abs() < f64::MAX {
            b - 1.0
        } else {
            0.0
        }
    };
    let uv = Point2::new(mid(ur.start, ur.end), mid(vr.start, vr.end));
    let (Ok(d), Ok(n)) = (surface.evaluate(uv, 1), surface.normal_at_parameter(uv)) else {
        return false;
    };
    d.du.cross(d.dv).dot(n) < 0.0
}

/// The kernel's range mapping: `x` moved by whole periods until it lies in `[lo, hi]`.
pub fn map_into_range(lo: f64, hi: f64, x: &mut f64, p: f64) {
    if *x < lo {
        *x += p;
        if *x < lo {
            *x += ((lo - *x) / p).ceil() * p;
        }
    }
    if *x > hi {
        *x -= p;
        if *x > hi {
            *x -= ((*x - hi) / p).ceil() * p;
        }
    }
}

/// The kernel's mapping of `x` to the period nearest `t`.
pub fn map_near_target(t: f64, x: &mut f64, p: f64) {
    map_into_range(t - p * 0.5, p * 0.5 + t, x, p);
}

/// Brings surface parameters into the face's ranges by whole periods.
pub fn adjust_periodic(wf: &WorkingFace<'_>, uv: Point2) -> Point2 {
    let (mut u, mut v) = (uv.x, uv.y);
    let fix = |x: &mut f64, lo: f64, hi: f64, p: f64, clamp_always: bool| {
        let out = |x: f64| RESNOR + x < lo || hi + RESNOR < x;
        if out(*x) {
            map_into_range(lo - RESNOR, RESNOR + hi, x, p);
        }
        let mut inside_branch = false;
        if out(*x) {
            inside_branch = true;
            if lo <= *x + RESNOR {
                if (p + lo) - *x < *x - hi {
                    *x -= p;
                }
            } else if (p + *x) - hi < lo - *x {
                *x += p;
            }
        }
        if clamp_always || inside_branch {
            if *x < RESNOR + lo {
                *x = lo;
            }
            if hi < RESNOR + *x {
                *x = hi;
            }
        }
    };
    if wf.u_period > RESNOR {
        fix(&mut u, wf.u_range.0, wf.u_range.1, wf.u_period, true);
    }
    if wf.v_period > RESNOR {
        fix(&mut v, wf.v_range.0, wf.v_range.1, wf.v_period, false);
    }
    Point2::new(u, v)
}

/// Whether the coedge starts where the surface collapses: a sphere pole, or the apex of
/// a cone or torus.
fn starts_at_singularity(wf: &WorkingFace<'_>, c: &BoundaryCoedge<'_>) -> bool {
    match wf.surface {
        Surface::Sphere(_) => wf
            .surface
            .parameter_at_point(c.start)
            .is_ok_and(|uv| (uv.x.abs() - std::f64::consts::FRAC_PI_2).abs() < 1e-11),
        Surface::Cone(k) => k.apex() == c.start,
        Surface::Torus(_) => wf
            .surface
            .parameter_at_point(c.start)
            .ok()
            .and_then(|uv| wf.surface.normal_at_parameter(uv).ok())
            .is_some_and(|n| n.x == 0.0 && n.y == 0.0 && n.z == 0.0),
        _ => false,
    }
}

/// Builds the face's boundary into `wf.mesh` and returns its loops (one use of each).
pub fn build_boundary<'a>(
    wf: &mut WorkingFace<'a>,
    loops_in: &[Vec<BoundaryCoedge<'a>>],
) -> Vec<UseId> {
    let mut loop_starts: Vec<UseId> = Vec::new();
    let mut some_first_not_seam = false;
    for coedges in loops_in {
        if coedges.is_empty() {
            continue;
        }
        if !some_first_not_seam {
            some_first_not_seam = !coedges[0].seam;
        }
        let doubled = coedges.len() > 1 && coedges.iter().all(|c| c.partner_in_loop);
        let mut cur: Option<UseId> = None;
        let mut first_of_loop = true;
        for c in coedges {
            if wf.coedge_end.len() <= c.index {
                wf.coedge_end.resize(c.index + 1, 0.0);
                wf.coedge_seam.resize(c.index + 1, false);
            }
            wf.coedge_seam[c.index] = c.seam;
            if wf.coedge_doubled_loop.len() <= c.index {
                wf.coedge_doubled_loop.resize(c.index + 1, false);
            }
            wf.coedge_doubled_loop[c.index] = doubled;
            if wf.coedge_curve.len() <= c.index {
                wf.coedge_curve.resize(c.index + 1, None);
            }
            wf.coedge_curve[c.index] = c.curve;
            wf.coedge_end[c.index] = match c.points {
                Some(p) if !p.is_empty() => {
                    if c.forward {
                        p[p.len() - 1].parameter
                    } else {
                        p[0].parameter
                    }
                }
                _ => 0.0,
            };
            let Some(points) = c.points else {
                pole_use(wf, c, &mut cur, &mut first_of_loop, &mut loop_starts);
                continue;
            };
            if points.is_empty() {
                continue;
            }
            let order: Vec<usize> = if c.forward {
                (0..points.len() - 1).collect()
            } else {
                (1..points.len()).rev().collect()
            };
            for (k, &i) in order.iter().enumerate() {
                let p = points[i];
                let (a, b) = wf.mesh.add_edge(&mut cur);
                wf.mesh.get_mut(b).link = Link::EdgePoint(c.edge, i);
                wf.mesh.get_mut(a).link = Link::Coedge(c.index);
                if k == 0 {
                    wf.mesh.set_flag(a, SEAM_SIDE, false);
                }
                let uv = wf.uv_of(p.point);
                wf.mesh.get_mut(a).set_uv(uv);
                wf.mesh.get_mut(b).set_uv(Point2::new(0.0, p.parameter));
                if k == 0 {
                    if starts_at_singularity(wf, c) {
                        wf.mesh.set_flag(a, SINGULAR, true);
                        wf.mesh.set_flag(b, SINGULAR, true);
                    }
                    wf.mesh.set_flag(b, AT_VERTEX, true);
                    if wf.needs_grid {
                        wf.mesh.record_vertex(b);
                        if first_of_loop {
                            loop_starts.push(a);
                        }
                        first_of_loop = false;
                    }
                }
                wf.mesh.set_flag(a, ON_BOX, false);
                wf.mesh.set_flag(b, ON_BOX, false);
                for id in [a, b] {
                    let u = wf.mesh.get_mut(id);
                    u.position = p.point;
                    u.position_stale = false;
                }
                cur = Some(a);
            }
        }
    }
    let mut loops = if wf.needs_grid {
        loop_starts
    } else {
        wf.mesh.loops()
    };
    finish(wf, &mut loops, !some_first_not_seam);
    loops
}

/// A coedge whose edge has no geometry: one use pair at its vertex, on the box.
fn pole_use(
    wf: &mut WorkingFace<'_>,
    c: &BoundaryCoedge<'_>,
    cur: &mut Option<UseId>,
    first_of_loop: &mut bool,
    loop_starts: &mut Vec<UseId>,
) {
    let (a, b) = wf.mesh.add_edge(cur);
    let uv = wf.uv_of(c.edge_start);
    for id in [a, b] {
        let u = wf.mesh.get_mut(id);
        u.set_uv(uv);
        u.position = c.edge_start;
        u.position_stale = false;
        u.flags |= ON_BOX;
    }
    wf.mesh.set_flag(b, AT_VERTEX, true);
    if wf.needs_grid {
        wf.mesh.record_vertex(b);
        if *first_of_loop {
            loop_starts.push(a);
        }
        *first_of_loop = false;
    }
}

/// Closes the loops where the surface is closed, then sets the box from the loops.
fn finish(wf: &mut WorkingFace<'_>, loops: &mut Vec<UseId>, all_first_seam: bool) {
    let kind = kind_of(wf.surface);
    if kind == SurfaceKind::Cone
        && let Some((u0, v0, u1, v1)) = wf.mesh.uv_box(loops)
    {
        let b = &mut wf.uv_box;
        if b.empty {
            *b = UvBox {
                empty: false,
                u0,
                v0,
                u1,
                v1,
            };
        } else {
            b.u0 = b.u0.min(u0);
            b.v0 = b.v0.min(v0);
            b.u1 = if b.u1 < u1 { u1 } else { b.u1 };
            b.v1 = if b.v1 < v1 { v1 } else { b.v1 };
        }
    }
    let cl = closure(wf.surface);
    let mut closed_u = cl.closed_u;
    let mut closed_v = cl.closed_v;
    if cl.closed_u && cl.closed_v {
        let mut poles_v = false;
        if cl.periodic_u && !cl.periodic_v {
            let (v0, v1) = seam::pole_box_ends(&wf.uv_box, false);
            if wf.singular_v(v0) && wf.singular_v(v1) {
                poles_v = true;
                closed_v = false;
            }
        }
        if cl.periodic_v && !cl.periodic_u && {
            let (a, b) = wf.singular_u_ends();
            a && b
        } {
            closed_u = false;
            seam::pole_pair(wf, loops);
        } else if poles_v {
            seam::pole_pair(wf, loops);
        } else {
            let sp = singular_positions(wf.surface);
            if sp.len() == 2 && same_point(sp[0], sp[1], RESABS) {
                seam::pole_pair(wf, loops);
            }
        }
    }
    seam::fit_single_loop(wf, loops);
    if loops.is_empty() || wf.mesh.all_on_box(loops) {
        if closed_v {
            if closed_u {
                seam::box_loop_both(wf);
            } else {
                let (a, b) = wf.singular_u_ends();
                seam::box_loop_v(wf, a, b);
            }
            *loops = wf.mesh.loops();
        }
    } else if !closed_u {
        if closed_v {
            let (a, b) = wf.singular_u_ends();
            let mut set = seam::SeamSet::new(wf, true, a, b);
            let before = wf.mesh.uses.len();
            let flag = wf.refinement.grid_mode() == 2 && wf.refinement.triangulation_mode() == 0;
            seam::split_loops(wf, loops, &mut set, flag);
            if !wf.needs_grid || wf.mesh.uses.len() != before {
                *loops = wf.mesh.loops();
            }
        } else {
            seam::split_poles(wf, loops);
        }
    } else {
        let (v0, v1) = wf.box_v_ends();
        let (s0, s1) = (wf.singular_v(v0), wf.singular_v(v1));
        let before = wf.mesh.uses.len();
        if closed_v {
            let mut a = seam::SeamSet::new(wf, false, s0, s1);
            let (p, q) = wf.singular_u_ends();
            let mut b = seam::SeamSet::new(wf, true, p, q);
            seam::split_loops_both(wf, loops, &mut a, &mut b);
        } else {
            let mut set = seam::SeamSet::new(wf, false, s0, s1);
            seam::split_loops(wf, loops, &mut set, false);
        }
        if !wf.needs_grid || wf.mesh.uses.len() != before {
            *loops = wf.mesh.loops();
        }
    }
    if all_first_seam
        && matches!(kind, SurfaceKind::Sphere | SurfaceKind::Torus)
        && wf.mesh.area(loops) < RESABS * RESABS
        && closed_v
    {
        if closed_u {
            seam::box_loop_both(wf);
        } else {
            let (a, b) = wf.singular_u_ends();
            let bx = wf.uv_box;
            seam::box_loop_v_split(wf, &bx, 2, 4, a, b);
        }
        *loops = wf.mesh.loops();
    }
    if let Some((u0, v0, u1, v1)) = wf.mesh.uv_box(loops)
        && u0 + 1e-11 <= u1
        && v0 + 1e-11 <= v1
    {
        wf.uv_box = UvBox {
            empty: false,
            u0,
            v0,
            u1,
            v1,
        };
    }
}
