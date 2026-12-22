//! The modelling kernel's plane × cone section through the apex, reproduced operation for
//! operation so the results match the reference bit for bit.
//!
//! The kernel holds a cone as its base ellipse (centre, unit normal, major-axis vector and
//! minor/major ratio) with the sine and cosine of the half-angle; a plane as a root point and a
//! unit normal. Every helper below keeps the kernel's order of floating-point operations.

use cw_math::{Point3, Vector3};
use std::cmp::Ordering;

/// The kernel's normal tolerance.
const RESNOR: f64 = 1e-10;

/// A unit vector as the kernel normalises it: divided by `√(x² + y² + z²)` when the squared
/// length is at least `1e-20`, the zero vector otherwise.
pub(crate) fn unit(x: f64, y: f64, z: f64) -> Vector3 {
    let l2 = x * x + y * y + z * z;
    if l2 >= 1e-20 {
        let l = l2.sqrt();
        Vector3::new(x / l, y / l, z / l)
    } else {
        Vector3::ZERO
    }
}

fn len(v: Vector3) -> f64 {
    (v.x * v.x + v.y * v.y + v.z * v.z).sqrt()
}

/// A plane: root point and unit normal.
#[derive(Clone, Copy, Debug)]
pub(crate) struct KPlane {
    pub root: Point3,
    pub normal: Vector3,
}

/// An ellipse: centre, unit normal, major-axis vector (its length the major radius) and the
/// minor/major radius ratio.
#[derive(Clone, Copy, Debug)]
pub(crate) struct KEllipse {
    pub centre: Point3,
    pub normal: Vector3,
    pub major: Vector3,
    pub ratio: f64,
}

/// A cone: its base ellipse and the sine and cosine of the half-angle.
#[derive(Clone, Copy, Debug)]
pub(crate) struct KCone {
    pub base: KEllipse,
    pub sin: f64,
    pub cos: f64,
}

impl KCone {
    /// The apex: `root − axis·(|M|·c/s)`; the origin when `|s|` is below the normal tolerance.
    pub fn apex(&self) -> Point3 {
        let s = self.sin;
        if RESNOR <= s.abs() {
            let d = (len(self.base.major) * self.cos) / s;
            let n = self.base.normal;
            let off = Vector3::new(n.x * d, n.y * d, d * n.z);
            self.base.centre - off
        } else {
            Point3::ORIGIN
        }
    }
}

/// The foot of the perpendicular from `p` onto `plane`.
fn point_perp(plane: &KPlane, p: Point3) -> Point3 {
    let (r, n) = (plane.root, plane.normal);
    let d = (r.y - p.y) * n.y + (r.x - p.x) * n.x + (r.z - p.z) * n.z;
    Point3::new(d * n.x + p.x, d * n.y + p.y, d * n.z + p.z)
}

/// The line where two planes meet (root and unit direction), or `None` when they are
/// parallel. The root is the point of the line closest to the midpoint of the two roots
/// projected onto the first plane.
fn plane_plane(p1: &KPlane, p2: &KPlane) -> Option<(Point3, Vector3)> {
    let (a, b) = (p1.normal, p2.normal);
    let cz = a.x * b.y - b.x * a.y;
    let cy = a.z * b.x - b.z * a.x;
    let cx = b.z * a.y - a.z * b.y;
    if 1e-20 > cx * cx + cy * cy + cz * cz {
        return None;
    }
    let dir = unit(cx, cy, cz);
    let (r1, r2) = (p1.root, p2.root);
    let h = ((r1.x - r2.x) * a.x + (r1.y - r2.y) * a.y + (r1.z - r2.z) * a.z) * 0.5;
    let mut pz = r2.z * 0.5 + r1.z * 0.5 + h * a.z;
    let mut py = r2.y * 0.5 + r1.y * 0.5 + h * a.y;
    let mut px = r2.x * 0.5 + r1.x * 0.5 + h * a.x;
    let e = (r2.y - py) * b.y + (r2.x - px) * b.x + (r2.z - pz) * b.z;
    let wz = e * b.z;
    let wy = e * b.y;
    let wx = e * b.x;
    let inv = 1.0 / (cy * cy + cx * cx + cz * cz);
    let qz = wx * a.y - wy * a.x;
    let qx = wz * a.x - wx * a.z;
    let qy = wy * a.z - wz * a.y;
    px += (qz * a.y - qx * a.z) * inv;
    py += (qy * a.z - qz * a.x) * inv;
    pz += (qx * a.x - qy * a.y) * inv;
    Some((Point3::new(px, py, pz), dir))
}

/// One point where an ellipse meets a plane.
#[derive(Clone, Copy, Debug)]
pub(crate) struct EllHit {
    pub pos: Point3,
    pub param: f64,
    /// 1: the crossing that leaves the line's first side; 2: the other; 3, 4: a tangency.
    pub rel: u8,
}

/// The ellipse parameter of a point near it (the angle from the major axis).
fn ellipse_param(e: &KEllipse, p: Point3) -> f64 {
    let r = len(e.major);
    let x = e.major * (1.0 / r);
    let y = e.normal.cross(x);
    let w = p - e.centre;
    (w.dot(y) / e.ratio).atan2(w.dot(x))
}

/// The points where `e` meets `plane`, in ascending ellipse parameter; `None` when they do
/// not meet or the ellipse lies in the plane.
fn ell_pla(e: &KEllipse, plane: &KPlane, tol: f64) -> Option<Vec<EllHit>> {
    let (en, pn) = (e.normal, plane.normal);
    let crs = Vector3::new(
        pn.z * en.y - en.z * pn.y,
        en.z * pn.x - pn.z * en.x,
        en.x * pn.y - pn.x * en.y,
    );
    let mj = e.major;
    let ml2 = mj.x * mj.x + mj.y * mj.y + mj.z * mj.z;
    let cl2 = crs.x * crs.x + crs.y * crs.y + crs.z * crs.z;
    if ml2 * cl2 < tol * tol {
        return None;
    }
    let (root, d) = plane_plane(
        &KPlane {
            root: e.centre,
            normal: en,
        },
        plane,
    )?;
    let c = e.centre;
    let mut vz = c.z - root.z;
    let mut vy = c.y - root.y;
    let mut vx = c.x - root.x;
    let mut du = d;
    let r_major = len(mj);
    let ratio = e.ratio;
    let scaled = ratio != 1.0;
    let (mut ax, mut ay, mut az, mut bx, mut by, mut bz) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    if scaled {
        az = mj.z / r_major;
        ay = mj.y / r_major;
        ax = mj.x / r_major;
        bz = en.x * ay - en.y * ax;
        by = en.z * ax - en.x * az;
        bx = en.y * az - en.z * ay;
        let t = (by * vy + vx * bx + bz * vz) / ratio;
        let s = ax * vx + vy * ay + vz * az;
        vx = ax * s + t * bx;
        vy = ay * s + by * t;
        vz = az * s + bz * t;
        let t2 = (by * d.y + d.x * bx + bz * d.z) / ratio;
        let s2 = ax * d.x + ay * d.y + az * d.z;
        du = unit(ax * s2 + t2 * bx, ay * s2 + by * t2, az * s2 + bz * t2);
    }
    let t = vx * du.x + vy * du.y + vz * du.z;
    let mut px = vx - t * du.x;
    let mut py = vy - t * du.y;
    let mut pz = vz - t * du.z;
    let dist = len(Vector3::new(px, py, pz));
    let mut sx = r_major * du.x;
    let mut sy = r_major * du.y;
    let mut sz = r_major * du.z;
    let mut perp_len = dist;
    let mut along_len = r_major;
    if scaled {
        let q = (bx * px + by * py + bz * pz) * ratio;
        let s = ax * px + ay * py + az * pz;
        px = ax * s + bx * q;
        py = ay * s + by * q;
        pz = az * s + bz * q;
        let q2 = (by * sy + sx * bx + bz * sz) * ratio;
        let s2 = ay * sy + sx * ax + az * sz;
        sx = ax * s2 + bx * q2;
        sy = ay * s2 + by * q2;
        sz = az * s2 + bz * q2;
        let pv = Vector3::new(px, py, pz);
        if !(pv.x.abs() <= 1e-6 && pv.y.abs() <= 1e-6 && pv.z.abs() <= 1e-6) {
            perp_len = len(pv);
            along_len = len(Vector3::new(sx, sy, sz));
        }
    }
    let foot = Point3::new(c.x - px, c.y - py, c.z - pz);
    let mut tl = tol;
    let cross_len = len(crs);
    if RESNOR < cross_len.abs() {
        tl /= cross_len.abs();
    }
    if perp_len.partial_cmp(&(tl + along_len)) != Some(Ordering::Less) {
        return None;
    }
    if perp_len <= along_len - tl {
        let h = (r_major * r_major - dist * dist).sqrt();
        let mut ox = h * du.x;
        let mut oy = h * du.y;
        let mut oz = h * du.z;
        if scaled {
            let q = (oy * by + bx * ox + oz * bz) * ratio;
            let s = oy * ay + ax * ox + oz * az;
            ox = ax * s + bx * q;
            oy = ay * s + by * q;
            oz = az * s + bz * q;
        }
        let p1 = Point3::new(foot.x - ox, foot.y - oy, foot.z - oz);
        let p2 = Point3::new(foot.x + ox, foot.y + oy, foot.z + oz);
        let h1 = EllHit {
            pos: p1,
            param: ellipse_param(e, p1),
            rel: 1,
        };
        let h2 = EllHit {
            pos: p2,
            param: ellipse_param(e, p2),
            rel: 2,
        };
        Some(if h2.param <= h1.param {
            vec![h2, h1]
        } else {
            vec![h1, h2]
        })
    } else {
        let side =
            (c.y - plane.root.y) * pn.y + (c.x - plane.root.x) * pn.x + (c.z - plane.root.z) * pn.z;
        Some(vec![EllHit {
            pos: foot,
            param: ellipse_param(e, foot),
            rel: if 0.0 < side { 4 } else { 3 },
        }])
    }
}

/// True when the plane passes through the cone's apex as the kernel decides it: the offset of
/// the base centre from the plane, times the sine, matches `|M|·c·(n·a)` within
/// `max(1e-10, |s|·tol)`.
pub(crate) fn through_apex(plane: &KPlane, cone: &KCone, tol: f64) -> bool {
    let (c, p, n) = (cone.base.centre, plane.root, plane.normal);
    let a = cone.base.normal;
    let s = cone.sin;
    let dp = ((c.y - p.y) * n.y + (c.x - p.x) * n.x + (c.z - p.z) * n.z) * s;
    let da = len(cone.base.major) * ((n.y * a.y + n.x * a.x) + n.z * a.z) * cone.cos;
    let t = RESNOR.max(s.abs() * tol);
    t.partial_cmp(&(dp - da).abs()) != Some(Ordering::Less)
}

/// The section of a cone by a plane through its apex: the generators through the points where
/// the plane meets the base ellipse (translated so that the apex lies on the plane), each an
/// unbounded line through its base point along the generator, pointing away from the apex
/// except at the crossing with relation 1; in descending base parameter.
pub(crate) fn apex_section(plane: &KPlane, cone: &KCone, tol: f64) -> Vec<(Point3, Vector3)> {
    let mut base = cone.base;
    if RESNOR <= cone.sin.abs() {
        let apex = cone.apex();
        let foot = point_perp(plane, apex);
        let shift = Vector3::new(foot.x - apex.x, foot.y - apex.y, foot.z - apex.z);
        base.centre += shift;
    }
    let Some(hits) = ell_pla(&base, plane, tol) else {
        return Vec::new();
    };
    let (s, c) = (cone.sin, cone.cos);
    let ml = len(base.major);
    let a = base.normal;
    let mut out = Vec::with_capacity(hits.len());
    for h in &hits {
        let p = h.pos;
        let mut dz = (p.z - base.centre.z) * s + a.z * ml * c;
        let mut dy = (p.y - base.centre.y) * s + a.y * ml * c;
        let mut dx = a.x * ml * c + (p.x - base.centre.x) * s;
        if h.rel == 1 {
            dx = -dx;
            dy = -dy;
            dz = -dz;
        }
        out.push((p, unit(dx, dy, dz)));
    }
    out.reverse();
    out
}
