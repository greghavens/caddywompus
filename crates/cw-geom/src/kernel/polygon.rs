//! The kernel's parameter-space polygon of a face loop: points sampled along each coedge in
//! the surface's parameters, used to tell a loop that bounds the face from outside from a
//! hole and from a loop that goes round a closed surface.
//!
//! - **Closed directions:** a parameter in a closed direction is mapped into the surface's
//!   range, and one within `resabs` of the top taken down a period. Walking the ring, each
//!   point is moved by whole periods to within half a period of the one before; a step of
//!   just under half a period goes the way that keeps it on the side of the other
//!   parameter's middle.
//! - **Area:** the shoelace sum over the ring, summed four terms at a time, halved.

use super::interval::Interval;
use super::surface::map_into_interval;

/// The absolute resolution, the tolerance a polygon is built to.
const RESABS: f64 = 1e-6;

/// One point of the ring: its parameters, the coedge parameter it came from and its kind.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct PsLoc {
    pub uv: [f64; 2],
    pub t: f64,
    pub kind: i32,
}

/// The polygon's view of its surface: which directions close and repeat, and the ranges.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct PsFrame {
    pub closed_u: bool,
    pub closed_v: bool,
    pub periodic_u: bool,
    pub periodic_v: bool,
    pub u_range: Interval,
    pub v_range: Interval,
    pub tol: f64,
}

impl PsFrame {
    /// Takes a parameter pair into the surface's range in each closed direction.
    pub(crate) fn adjust_closed_param(&self, uv: &mut [f64; 2]) {
        if self.closed_u {
            let l = self.u_range.length();
            map_into_interval(self.u_range.lo, self.u_range.hi, &mut uv[0], l);
            if (uv[0] - self.u_range.hi).abs() < self.tol {
                uv[0] -= l;
            }
        }
        if self.closed_v {
            let l = self.v_range.length();
            map_into_interval(self.v_range.lo, self.v_range.hi, &mut uv[1], l);
            if (uv[1] - self.v_range.hi).abs() < self.tol {
                uv[1] -= l;
            }
        }
    }

    /// As [`Self::adjust_closed_param`] in each periodic direction.
    pub(crate) fn adjust_for_period(&self, uv: [f64; 2]) -> [f64; 2] {
        let mut r = uv;
        if self.periodic_u {
            let l = self.u_range.length();
            map_into_interval(self.u_range.lo, self.u_range.hi, &mut r[0], l);
            if (r[0] - self.u_range.hi).abs() < self.tol {
                r[0] -= l;
            }
        }
        if self.periodic_v {
            let l = self.v_range.length();
            map_into_interval(self.v_range.lo, self.v_range.hi, &mut r[1], l);
            if (r[1] - self.v_range.hi).abs() < self.tol {
                r[1] -= l;
            }
        }
        r
    }

    /// Makes the ring continuous across closed directions (`along`), or takes every point back
    /// into the surface's range (not `along`).
    pub(crate) fn adjust_ring(&self, ring: &mut [PsLoc], along: bool) {
        if ring.is_empty() {
            return;
        }
        if along {
            for k in [0usize, 1] {
                let (closed, range, other) = if k == 0 {
                    (self.closed_u, &self.u_range, &self.v_range)
                } else {
                    (self.closed_v, &self.v_range, &self.u_range)
                };
                if !closed {
                    continue;
                }
                let mut prev = 0usize;
                let mut i = 0usize;
                loop {
                    let mut d = ring[i].uv[k] - ring[prev].uv[k];
                    let l = range.length().abs();
                    let h = l * 0.5;
                    if d.abs() <= self.tol + h {
                        if h - self.tol < d.abs() {
                            let side = ring[prev].uv[1 - k] <= other.mid_pt();
                            let up = if k == 0 { side } else { !side };
                            if up {
                                if d < 0.0 {
                                    ring[i].uv[k] += l;
                                }
                            } else if 0.0 < d {
                                ring[i].uv[k] -= l;
                            }
                        }
                    } else {
                        map_into_interval(-h, h, &mut d, l);
                        ring[i].uv[k] = d + ring[prev].uv[k];
                    }
                    prev = i;
                    i += 1;
                    if i == ring.len() {
                        break;
                    }
                }
            }
        } else {
            for k in [0usize, 1] {
                let (closed, range) = if k == 0 {
                    (self.closed_u, &self.u_range)
                } else {
                    (self.closed_v, &self.v_range)
                };
                if !closed {
                    continue;
                }
                let l = range.length().abs();
                for p in ring.iter_mut() {
                    map_into_interval(range.lo, range.hi, &mut p.uv[k], l);
                    if (p.uv[k] - range.hi).abs() < self.tol {
                        p.uv[k] -= l;
                    }
                }
            }
        }
    }
}

/// `acos`, 0 above 1 and π below −1.
fn safe_acos(c: f64) -> f64 {
    if 1.0 < c {
        0.0
    } else if c < -1.0 {
        std::f64::consts::PI
    } else {
        c.acos()
    }
}

/// An angle snapped to π within `tol` of ±π and to 0 within `tol` of 0 (strict).
fn snap_angle(a: f64, tol: f64) -> f64 {
    let pi = std::f64::consts::PI;
    if 0.0 < tol {
        if (a - pi).abs() < tol || (a + pi).abs() < tol {
            return pi;
        }
        if a.abs() < tol {
            return 0.0;
        }
    }
    a
}

/// The signed turn from the unit direction `a` to `b`: negative when `a × b` is below
/// `−tol`, snapped to π and 0 within `tol`.
pub(crate) fn turn_angle(a: [f64; 3], b: [f64; 3], tol: f64) -> f64 {
    let cross = a[0] * b[1] - b[0] * a[1];
    let dot = b[0] * a[0] + b[1] * a[1] + a[2] * b[2];
    let c = if -1.0 <= dot { dot } else { -1.0 };
    let c = if c <= 1.0 { c } else { 1.0 };
    let pi = std::f64::consts::PI;
    let ang = if cross.abs() <= 1e-11 || 0.0 <= cross {
        if c <= 1.0 {
            if -1.0 <= c { c.acos() } else { pi }
        } else {
            0.0
        }
    } else if c <= 1.0 {
        if -1.0 <= c { -c.acos() } else { -pi }
    } else {
        -0.0
    };
    snap_angle(ang, tol)
}

/// The signed turn from `a` to the next point's direction `b` for a point of `kind`. Unless
/// asked to `follow` the cross product (or the kind is 0) and not at a kind 3 or 4 point, the
/// sign is the kind's (negative for kind 2) unless the cross product passes 0.1. Otherwise
/// the sign is the cross product's (negative below `−1e-11`); `straight` is set when the turn
/// is a half-turn (past `π − 1e-11`) with the cross product under `1e-11`. Snapped as
/// [`turn_angle`] within `tol`.
pub(crate) fn turn_angle_of_kind(
    a: [f64; 3],
    b: [f64; 3],
    follow: bool,
    kind: i32,
    tol: f64,
    straight: Option<&mut bool>,
) -> f64 {
    let dot = (b[1] * a[1] + a[0] * b[0]) + a[2] * b[2];
    let c = dot.clamp(-1.0, 1.0);
    let ang = if (!follow || kind != 0) && !(3..=4).contains(&kind) {
        let cross = a[0] * b[1] - b[0] * a[1];
        let mut neg = kind == 2;
        if cross.abs() > 0.1 {
            neg = 0.0 > cross;
        }
        let r = safe_acos(c);
        if neg { -r } else { r }
    } else {
        let cross = a[0] * b[1] - b[0] * a[1];
        let pi = std::f64::consts::PI;
        let r = if -1e-11 > cross {
            if c > 1.0 {
                -0.0
            } else if -1.0 > c {
                -pi
            } else {
                -c.acos()
            }
        } else if c > 1.0 {
            0.0
        } else if -1.0 > c {
            pi
        } else {
            c.acos()
        };
        if let Some(s) = straight
            && r.abs() > 3.141592653579793
            && 1e-11 > cross.abs()
        {
            *s = true;
        }
        r
    };
    snap_angle(ang, tol)
}

/// Twice-halved shoelace area of the closed ring of `x` and `y`, summed four terms at a time.
pub(crate) fn shoelace(x: &[f64], y: &[f64]) -> f64 {
    let n = x.len();
    let next = |i: usize| if i + 1 == n { 0 } else { i + 1 };
    let term = |i: usize| x[i] * y[next(i)] - y[i] * x[next(i)];
    let mut s = 0.0;
    let mut i = 0;
    while n > 3 && i + 3 < n {
        s += ((term(i) + term(i + 1)) + term(i + 2)) + term(i + 3);
        i += 4;
    }
    while i < n {
        s += term(i);
        i += 1;
    }
    s * 0.5
}

/// The signed area of the ring in parameter space, the ring made continuous first and, when
/// `restore`, taken back into the surface's range after.
pub(crate) fn area_of_polygon(frame: &PsFrame, ring: &mut [PsLoc], restore: bool) -> f64 {
    if ring.len() < 2 {
        return 0.0;
    }
    frame.adjust_ring(ring, true);
    let x: Vec<f64> = ring.iter().map(|p| p.uv[0]).collect();
    let y: Vec<f64> = ring.iter().map(|p| p.uv[1]).collect();
    let a = shoelace(&x, &y);
    if restore {
        frame.adjust_ring(ring, false);
    }
    a
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame() -> PsFrame {
        PsFrame {
            closed_u: false,
            closed_v: true,
            periodic_u: false,
            periodic_v: true,
            u_range: Interval::new(0.0, 1.0),
            v_range: Interval::new(-std::f64::consts::PI, std::f64::consts::PI),
            tol: RESABS,
        }
    }

    fn loc(u: f64, v: f64) -> PsLoc {
        PsLoc {
            uv: [u, v],
            t: 0.0,
            kind: 0,
        }
    }

    #[test]
    fn square_area_is_signed() {
        let f = frame();
        let mut ring = vec![loc(0.0, 0.0), loc(1.0, 0.0), loc(1.0, 1.0), loc(0.0, 1.0)];
        assert_eq!(area_of_polygon(&f, &mut ring, true), 1.0);
        ring.reverse();
        assert_eq!(area_of_polygon(&f, &mut ring, true), -1.0);
    }

    #[test]
    fn top_of_a_closed_range_goes_down_a_period() {
        let f = frame();
        let mut uv = [0.5, std::f64::consts::PI];
        f.adjust_closed_param(&mut uv);
        assert_eq!(uv[1], -std::f64::consts::PI);
    }

    #[test]
    fn ring_is_made_continuous_across_the_seam() {
        let f = frame();
        let mut ring = vec![loc(0.0, 3.0), loc(0.0, -3.0)];
        f.adjust_ring(&mut ring, true);
        assert!((ring[1].uv[1] - (std::f64::consts::TAU - 3.0)).abs() < 1e-12);
        f.adjust_ring(&mut ring, false);
        assert!((ring[1].uv[1] + 3.0).abs() < 1e-12);
    }
}
