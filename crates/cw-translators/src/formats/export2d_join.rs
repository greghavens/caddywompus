//! The join the 2D export makes of the pieces one spline becomes.
//!
//! When the modeler splits a spline into several edges, the drawing gets one entity per
//! edge. If two or more of them are lines or arcs, the first line or arc becomes a 2D
//! polyline and the others are joined to it as the drawing library joins entities to a
//! polyline; if that joins nothing, the first line or arc becomes a 3D polyline and the
//! others are joined to that instead. A join that took something replaces the first line
//! or arc and the pieces it took; when neither does, every piece is written as it is.
//!
//! The 2D join takes each line or arc in turn, in passes, until a pass takes nothing or the
//! polyline closes. A piece is taken when both its ends lie at the polyline's elevation
//! (within `1e-6`, a line measured in the polyline's plane, an arc by its own centre's
//! height) and one of its ends meets an end of the polyline: within `1e-10`, or failing
//! that within `1e-10` of the largest coordinate compared (or `1e-15` of it when the
//! polyline's ends lie beyond `1e8`). The 3D join converts each piece to a 3D polyline and
//! takes the first that meets either end of the chain, starting again after each, then
//! gathers the vertices in chain order, dropping each shared point, and closes the result
//! when its last point is its first.

use cw_geom::span_eval::Curve;
use cw_math::libm::{cos, sin, tan};

type V3 = [f64; 3];

/// A full turn, as the drawing library adds it to a negative sweep.
const TURN: f64 = std::f64::consts::TAU;

/// The tolerance two drawing points are one within.
const EQUAL_POINT: f64 = 1e-10;

/// A piece of the split spline as the drawing holds it.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Piece {
    /// A line from `start` to `end` (world).
    Line { start: V3, end: V3 },
    /// An arc: its centre in the coordinate system of its plane, radius, stored angles and
    /// stored unit normal.
    Arc {
        centre: V3,
        radius: f64,
        start: f64,
        end: f64,
        normal: V3,
    },
    /// Any other open curve, as the 3D polyline the drawing library converts it to (`None`
    /// when it refuses).
    Other(Option<Vec<V3>>),
    /// A closed curve, which no join takes.
    Closed,
}

/// A polyline vertex in the plane of a 2D polyline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Vertex {
    pub x: f64,
    pub y: f64,
    pub bulge: f64,
}

/// What the join made.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Joined {
    /// A 2D polyline.
    Flat {
        normal: V3,
        elevation: f64,
        vertices: Vec<Vertex>,
        closed: bool,
    },
    /// A 3D polyline.
    Space { points: Vec<V3>, closed: bool },
}

/// The result: the polyline, which piece it started from and which others it took (indices
/// into the pieces).
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct JoinResult {
    pub joined: Joined,
    pub first: usize,
    pub taken: Vec<usize>,
}

/// The drawing library's test of two points against a tolerance: the squared distance
/// against the squared tolerance, the tolerance scaled by the largest coordinate (at
/// least 1) when relative.
fn equal2(a: [f64; 2], b: [f64; 2], tol: f64, relative: bool) -> bool {
    let dy = a[1] - b[1];
    let dx = a[0] - b[0];
    let t = if relative {
        let mut m = if a[0].abs() <= 1.0 { 1.0 } else { a[0].abs() };
        if a[1].abs() > m {
            m = a[1].abs();
        }
        if b[0].abs() > m {
            m = b[0].abs();
        }
        if b[1].abs() > m {
            m = b[1].abs();
        }
        m * tol
    } else {
        tol
    };
    dy * dy + dx * dx <= t * t
}

/// The same test in space, always absolute here.
fn equal3(a: V3, b: V3, tol: f64) -> bool {
    let dy = a[1] - b[1];
    let dx = a[0] - b[0];
    let dz = a[2] - b[2];
    dy * dy + dx * dx + dz * dz <= tol * tol
}

/// Within `1e-6` of zero, strictly.
fn near_zero(d: f64) -> bool {
    d < 1e-6 && -1e-6 < d
}

/// The normal a 2D polyline reports for the normal `n` it was given: +Z itself when `n` lies
/// along +Z (its X and Y within `1e-10` of zero), otherwise `n` made a unit vector.
fn kept_normal(n: V3) -> V3 {
    let near = |v: f64| -1e-10 < v && v < 1e-10;
    if near(n[0]) && near(n[1]) && 0.0 < n[2] {
        [0.0, 0.0, 1.0]
    } else {
        cw_geom::spline_out::normalize(n)
    }
}

/// The elevation a 2D polyline reports for the elevation `e` it was given: zero when within
/// `1e-10` of it.
fn kept_elevation(e: f64) -> f64 {
    if -1e-10 < e && e < 1e-10 { 0.0 } else { e }
}

/// A 2D polyline being joined.
struct Flat {
    normal: V3,
    elevation: f64,
    vertices: Vec<Vertex>,
    closed: bool,
}

impl Flat {
    /// Which ends of the polyline the points `p` and `q` meet: 1 when `p` meets the first
    /// vertex, 2 the last, 4 and 8 the same for `q`.
    fn ends_met(&self, p: [f64; 2], q: [f64; 2]) -> u32 {
        let f = [self.vertices[0].x, self.vertices[0].y];
        let l = self.vertices[self.vertices.len() - 1];
        let l = [l.x, l.y];
        let flags = |tol: f64, rel: bool| {
            let mut b = u32::from(equal2(p, f, tol, rel));
            if equal2(p, l, tol, rel) {
                b |= 2;
            }
            if equal2(q, f, tol, rel) {
                b |= 4;
            }
            if equal2(q, l, tol, rel) {
                b |= 8;
            }
            b
        };
        let b = flags(EQUAL_POINT, false);
        if b != 0 {
            return b;
        }
        let mut m = if f[0].abs() <= 1.0 { 1.0 } else { f[0].abs() };
        if f[1].abs() > m {
            m = f[1].abs();
        }
        if l[0].abs() > m {
            m = l[0].abs();
        }
        if l[1].abs() > m {
            m = l[1].abs();
        }
        let tol = if 100_000_000.0 < m {
            EQUAL_POINT * 1e-5
        } else {
            EQUAL_POINT
        };
        flags(tol, true)
    }

    /// Adds the piece from `p` to `q` of bulge `bulge` at the ends `flags` says it meets.
    fn add(&mut self, flags: u32, p: [f64; 2], q: [f64; 2], bulge: f64) {
        let (mut p, mut q, mut bulge, mut flags) = (p, q, bulge, flags);
        if flags & 9 != 0 {
            std::mem::swap(&mut p, &mut q);
            bulge = -bulge;
            // The polyline keeps no bulge for a straight piece, so a reversed one reads
            // back as zero.
            if bulge == 0.0 {
                bulge = 0.0;
            }
            flags = ((flags >> 2) & 0x3fff_ffff) | flags.wrapping_mul(4);
        }
        let last = self.vertices.len() - 1;
        if flags & 6 == 6 {
            self.vertices[last].bulge = bulge;
            self.closed = true;
        } else if flags & 4 == 0 {
            self.vertices[last].bulge = bulge;
            self.vertices.push(Vertex {
                x: q[0],
                y: q[1],
                bulge: 0.0,
            });
        } else {
            self.vertices.insert(
                0,
                Vertex {
                    x: p[0],
                    y: p[1],
                    bulge,
                },
            );
        }
    }

    /// Joins a piece, returning the drawing library's status (0 when taken); `None` for a
    /// piece the 2D join does not try.
    fn join(&mut self, piece: &Piece) -> Option<u32> {
        self.try_join(piece)
    }

    fn try_join(&mut self, piece: &Piece) -> Option<u32> {
        match piece {
            Piece::Line { start, end } => {
                let p = super::export2d_curves::world_to_plane(self.normal, *start);
                let q = super::export2d_curves::world_to_plane(self.normal, *end);
                if !near_zero(p[2] - self.elevation) || !near_zero(q[2] - self.elevation) {
                    return Some(152);
                }
                let flags = self.ends_met([p[0], p[1]], [q[0], q[1]]);
                if flags == 0 {
                    return Some(2);
                }
                self.add(flags, [p[0], p[1]], [q[0], q[1]], 0.0);
                Some(0)
            }
            Piece::Arc {
                centre,
                radius,
                start,
                end,
                ..
            } => {
                let p = [
                    cos(*start) * radius + centre[0],
                    sin(*start) * radius + centre[1],
                ];
                let q = [
                    cos(*end) * radius + centre[0],
                    sin(*end) * radius + centre[1],
                ];
                if !near_zero(centre[2] - self.elevation) {
                    return Some(152);
                }
                let mut sweep = end - start;
                if sweep < 0.0 {
                    sweep += TURN;
                }
                let flags = self.ends_met(p, q);
                if flags == 0 {
                    return Some(2);
                }
                self.add(flags, p, q, tan(sweep * 0.25));
                Some(0)
            }
            Piece::Other(_) | Piece::Closed => None,
        }
    }
}

/// The world centre of an arc from its stored centre and normal: the plane's frame (its
/// axes made unit vectors by multiplying by the reciprocal of their lengths, the X axis
/// twice) applied to the stored centre, each sum in the library's order.
fn arc_world_centre(normal: V3, c: V3) -> V3 {
    let unit_or = |v: V3| {
        let l = (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt();
        if 1e-12 < l {
            let r = 1.0 / l;
            [v[0] * r, v[1] * r, v[2] * r]
        } else {
            v
        }
    };
    let a0 = unit_or(normal);
    let (dx, dy, dz) = (a0[0], a0[1], a0[2] - 1.0);
    if (dy * dy + dx * dx + dz * dz).sqrt() <= 1e-12 {
        return [c[0] + 0.0, c[1] + 0.0, c[2] + 0.0];
    }
    let a = unit_or(normal);
    let x = unit_or(unit_or(cw_geom::spline_out::ortho(a)));
    let y = [
        a[1] * x[2] - a[2] * x[1],
        a[2] * x[0] - a[0] * x[2],
        a[0] * x[1] - a[1] * x[0],
    ];
    [
        (y[0] * c[1] + x[0] * c[0]) + a[0] * c[2] + 0.0,
        (x[1] * c[0] + y[1] * c[1]) + a[1] * c[2] + 0.0,
        (x[2] * c[0] + y[2] * c[1]) + a[2] * c[2] + 0.0,
    ]
}

/// The 2D polyline the drawing library converts a line or arc to.
fn to_flat(piece: &Piece) -> Option<Flat> {
    match piece {
        Piece::Line { start, end } => {
            let n = [0.0, 0.0, 1.0];
            let p = super::export2d_curves::world_to_plane(n, *start);
            let q = super::export2d_curves::world_to_plane(n, *end);
            let elevation = if near_zero(p[2] - q[2]) { p[2] } else { 0.0 };
            Some(Flat {
                normal: kept_normal(n),
                elevation: kept_elevation(elevation),
                vertices: vec![
                    Vertex {
                        x: p[0],
                        y: p[1],
                        bulge: 0.0,
                    },
                    Vertex {
                        x: q[0],
                        y: q[1],
                        bulge: 0.0,
                    },
                ],
                closed: false,
            })
        }
        Piece::Arc {
            centre,
            radius,
            start,
            end,
            normal,
        } => {
            let c =
                super::export2d_curves::world_to_plane(*normal, arc_world_centre(*normal, *centre));
            let mut sweep = end - start;
            if sweep < 0.0 {
                sweep += TURN;
            }
            Some(Flat {
                normal: kept_normal(*normal),
                elevation: kept_elevation(c[2]),
                vertices: vec![
                    Vertex {
                        x: cos(*start) * radius + c[0],
                        y: sin(*start) * radius + c[1],
                        bulge: tan(sweep * 0.25),
                    },
                    Vertex {
                        x: cos(*end) * radius + c[0],
                        y: sin(*end) * radius + c[1],
                        bulge: 0.0,
                    },
                ],
                closed: false,
            })
        }
        Piece::Other(_) | Piece::Closed => None,
    }
}

/// The 3D polyline the drawing library converts a piece to (`None` when it refuses).
pub(crate) fn to_space(piece: &Piece) -> Option<Vec<V3>> {
    match piece {
        // A negative zero coordinate comes back as zero.
        Piece::Line { start, end } => Some(vec![start.map(|v| v + 0.0), end.map(|v| v + 0.0)]),
        Piece::Arc {
            centre,
            radius,
            start,
            end,
            normal,
        } => {
            let a = cw_geom::arc_spline::arc_spline(
                arc_world_centre(*normal, *centre),
                *normal,
                *radius,
                *start,
                *end,
            )?;
            let curve = Curve {
                degree: 2,
                knots: a.knots,
                knot_tolerance: 1e-9,
                stored: a.stored,
                weights: a.weights,
                rational: true,
                periodic: false,
            };
            Some(cw_geom::spline_polyline::vertices(&curve))
        }
        Piece::Other(points) => points.clone(),
        Piece::Closed => None,
    }
}

/// The 2D join of `others` to the polyline `flat`: the indices taken, in order, and the
/// status (0 when something was taken).
fn join_flat(flat: &mut Flat, others: &[(usize, &Piece)]) -> (Vec<usize>, u32) {
    let mut status = 2;
    let mut taken = Vec::new();
    let mut left: Vec<(usize, &Piece)> = others.to_vec();
    let mut count = 1;
    while !flat.closed && count != 0 {
        count = 0;
        let mut now = Vec::new();
        for &(i, piece) in &left {
            if flat.closed {
                break;
            }
            let Some(st) = flat.join(piece) else {
                continue;
            };
            status = st;
            if status == 0 {
                taken.push(i);
                now.push(i);
                count += 1;
            }
        }
        left.retain(|(i, _)| !now.contains(i));
    }
    let status = if taken.is_empty() { status } else { 0 };
    (taken, status)
}

/// The 3D join of `others` to the 3D polyline `first`.
fn join_space(first: Vec<V3>, others: &[(usize, &Piece)]) -> Option<(Vec<V3>, bool, Vec<usize>)> {
    if first.is_empty() {
        return None;
    }
    let mut ends = [first[0], first[first.len() - 1]];
    let mut chain = vec![first];
    let mut flags: Vec<u32> = Vec::new();
    let mut taken = Vec::new();
    let mut left: Vec<(usize, &Piece)> = others.to_vec();
    'scan: loop {
        for k in 0..left.len() {
            let (i, piece) = left[k];
            if *piece == Piece::Closed {
                continue;
            }
            // A piece the library cannot convert ends the join.
            let points = to_space(piece)?;
            if points.is_empty() {
                continue;
            }
            let (s, e) = (points[0], points[points.len() - 1]);
            let flag = if equal3(s, ends[0], EQUAL_POINT) {
                ends[0] = e;
                2
            } else if equal3(s, ends[1], EQUAL_POINT) {
                ends[1] = e;
                1
            } else if equal3(e, ends[0], EQUAL_POINT) {
                ends[0] = s;
                0
            } else if equal3(e, ends[1], EQUAL_POINT) {
                ends[1] = s;
                3
            } else {
                continue;
            };
            flags.push(flag);
            chain.push(points);
            taken.push(i);
            left.remove(k);
            continue 'scan;
        }
        break;
    }
    if flags.is_empty() {
        return None;
    }
    let n = flags.len() as i64;
    let mut positions = vec![n + 1];
    let (mut lo, mut hi) = (n + 1, n + 1);
    for &f in &flags {
        let p = if f & 1 == 0 {
            lo -= 1;
            lo
        } else {
            hi += 1;
            hi
        };
        positions.push(if f & 2 != 0 { -p } else { p });
    }
    let mut slots = vec![0i64; positions.len()];
    for (k, &p) in positions.iter().enumerate() {
        if p < 0 {
            slots[(-p - lo) as usize] = -(k as i64);
        } else {
            slots[(p - lo) as usize] = k as i64;
        }
    }
    let mut points: Vec<V3> = Vec::new();
    let mut count = 0usize;
    for &s in &slots {
        let poly = &chain[s.unsigned_abs() as usize];
        let skip = usize::from(count != 0);
        count += poly.len();
        if s < 0 {
            for q in poly[..poly.len() - skip].iter().rev() {
                points.push(*q);
            }
        } else {
            points.extend_from_slice(&poly[skip..]);
        }
    }
    if points.is_empty() {
        return None;
    }
    let mut closed = false;
    if 1 < points.len() && equal3(points[0], points[points.len() - 1], EQUAL_POINT) {
        closed = true;
        points.pop();
    }
    Some((points, closed, taken))
}

/// The join the export makes of `pieces` (see the module documentation); `None` when the
/// pieces are written as they are.
pub(crate) fn join(pieces: &[Piece]) -> Option<JoinResult> {
    let joinable = |p: &Piece| matches!(p, Piece::Line { .. } | Piece::Arc { .. });
    if pieces.iter().filter(|p| joinable(p)).count() < 2 {
        return None;
    }
    let first = pieces.iter().position(joinable)?;
    let others: Vec<(usize, &Piece)> = pieces
        .iter()
        .enumerate()
        .filter(|(i, _)| *i != first)
        .collect();
    if let Some(mut flat) = to_flat(&pieces[first]) {
        let (taken, status) = join_flat(&mut flat, &others);
        if status == 0 {
            return Some(JoinResult {
                joined: Joined::Flat {
                    normal: flat.normal,
                    elevation: flat.elevation,
                    vertices: flat.vertices,
                    closed: flat.closed,
                },
                first,
                taken,
            });
        }
    }
    let start = to_space(&pieces[first])?;
    let (points, closed, taken) = join_space(start, &others)?;
    Some(JoinResult {
        joined: Joined::Space { points, closed },
        first,
        taken,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(s, 16).unwrap())
    }

    /// Arcs the drawing library was given (an arc entity from a world centre, normal, radius
    /// and angles), with the spline it made of each and the 3D polyline it converted that to:
    /// the
    /// export's conversion gives the same spline and the same vertices, bit for bit. Arcs about
    /// +Z, about -Z and on tilted planes.
    #[test]
    fn arcs_convert_as_the_drawing_library_converts_them() {
        let text = include_str!("export2d_arc_vectors.txt");
        let mut cases = 0;
        let mut kinds = [0; 3];
        for line in text.lines().filter(|l| !l.starts_with('#')) {
            let t: Vec<&str> = line.split(' ').collect();
            let d: Vec<f64> = t[..9].iter().map(|s| hex(s)).collect();
            assert_eq!(t[9], "S");
            let ncp: usize = t[10].parse().unwrap();
            let cps: Vec<V3> = (0..ncp)
                .map(|i| [hex(t[11 + 3 * i]), hex(t[12 + 3 * i]), hex(t[13 + 3 * i])])
                .collect();
            let ws: Vec<f64> = (0..ncp).map(|i| hex(t[11 + 3 * ncp + i])).collect();
            let nk: usize = t[11 + 4 * ncp].parse().unwrap();
            let ks: Vec<f64> = (0..nk).map(|i| hex(t[12 + 4 * ncp + i])).collect();
            let v0 = 12 + 4 * ncp + nk;
            assert_eq!(t[v0], "V");
            let nv: usize = t[v0 + 1].parse().unwrap();
            let want: Vec<V3> = (0..nv)
                .map(|i| {
                    [
                        hex(t[v0 + 2 + 3 * i]),
                        hex(t[v0 + 3 + 3 * i]),
                        hex(t[v0 + 4 + 3 * i]),
                    ]
                })
                .collect();
            let input_normal = [d[3], d[4], d[5]];
            let normal =
                cw_geom::spline_out::normalize(cw_geom::spline_out::normalize(input_normal));
            // The recorded centre is the world point the arc was made with; the drawing keeps it
            // in its plane's system.
            let centre = super::super::export2d_curves::world_to_plane(normal, [d[0], d[1], d[2]]);
            let radius = d[6];
            let start = cw_geom::arc_spline::normalized_angle(d[7]);
            let end = cw_geom::arc_spline::normalized_angle(d[8]);
            let a = cw_geom::arc_spline::arc_spline(
                arc_world_centre(normal, centre),
                normal,
                radius,
                start,
                end,
            )
            .unwrap();
            let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
            assert_eq!(bits(&a.knots), bits(&ks), "case {cases}: knots");
            assert_eq!(bits(&a.weights), bits(&ws), "case {cases}: weights");
            assert_eq!(a.points.len(), ncp, "case {cases}");
            for (p, q) in a.points.iter().zip(&cps) {
                assert_eq!(bits(p), bits(q), "case {cases}: control point");
            }
            let got = to_space(&Piece::Arc {
                centre,
                radius,
                start,
                end,
                normal,
            })
            .unwrap();
            assert_eq!(got.len(), want.len(), "case {cases}: vertex count");
            for (p, q) in got.iter().zip(&want) {
                assert_eq!(bits(p), bits(q), "case {cases}: vertex");
            }
            let k = if input_normal == [0.0, 0.0, 1.0] {
                0
            } else if input_normal == [0.0, 0.0, -1.0] {
                1
            } else {
                2
            };
            kinds[k] += 1;
            cases += 1;
        }
        assert_eq!(cases, 191);
        assert!(kinds.iter().all(|&k| k >= 60), "{kinds:?}");
    }

    /// Lines and arcs the drawing library was asked to join (a flat polyline first, then a
    /// 3D one), with what it made: which pieces it took, and the polyline's normal,
    /// elevation, closure and vertices. Each record holds the pieces (`E 0` a line by its
    /// ends, `E 1` an arc by centre, radius, angles and normal) and the library's passes
    /// (`PASS 1` flat, `PASS 2` 3D; status `J 0` when the join stood).
    #[test]
    fn joins_match_the_recorded_drawing_library() {
        let text = include_str!("export2d_join_vectors.txt");
        let same = |a: f64, b: f64| a.to_bits() == b.to_bits();
        let mut kinds = [0; 3];
        for line in text.lines() {
            let t: Vec<&str> = line.split(' ').collect();
            let id = t[1];
            let mut k = 2;
            let mut pieces = Vec::new();
            while k < t.len() && t[k] == "E" {
                if t[k + 1] == "1" {
                    let d: Vec<f64> = (0..9).map(|j| hex(t[k + 2 + j])).collect();
                    pieces.push(Piece::Arc {
                        centre: [d[0], d[1], d[2]],
                        radius: d[3],
                        start: d[4],
                        end: d[5],
                        normal: [d[6], d[7], d[8]],
                    });
                    k += 11;
                } else {
                    let d: Vec<f64> = (0..6).map(|j| hex(t[k + 2 + j])).collect();
                    pieces.push(Piece::Line {
                        start: [d[0], d[1], d[2]],
                        end: [d[3], d[4], d[5]],
                    });
                    k += 8;
                }
            }
            let rest = t[k..].join(" ");
            let stood = rest
                .split("PASS ")
                .filter(|p| !p.is_empty())
                .find(|p| p.split(' ').nth(4) == Some("0"));
            let got = join(&pieces);
            let Some(want) = stood else {
                assert!(got.is_none(), "case {id}: joined where the library did not");
                kinds[0] += 1;
                continue;
            };
            let got = got.unwrap_or_else(|| panic!("case {id}: not joined"));
            let w: Vec<&str> = want.split_whitespace().collect();
            let ji: usize = w[6].parse().unwrap();
            let taken: Vec<usize> = (0..ji).map(|j| w[7 + j].parse().unwrap()).collect();
            let got_taken: Vec<usize> = got.taken.iter().map(|&i| i - 1).collect();
            assert_eq!(got_taken, taken, "case {id}: pieces taken");
            let b = 7 + ji;
            let points: Vec<Vec<f64>> = want
                .split('|')
                .skip(1)
                .map(|g| g.split_whitespace().map(hex).collect())
                .collect();
            match (&got.joined, w[0]) {
                (
                    Joined::Flat {
                        normal,
                        elevation,
                        vertices,
                        closed,
                    },
                    "1",
                ) => {
                    let n = [hex(w[b + 3]), hex(w[b + 4]), hex(w[b + 5])];
                    assert!(
                        normal.iter().zip(&n).all(|(a, b)| same(*a, *b)),
                        "case {id}: normal"
                    );
                    assert!(same(*elevation, hex(w[b + 7])), "case {id}: elevation");
                    assert_eq!(*closed, w[b + 9] == "1", "case {id}: closed");
                    assert_eq!(vertices.len(), points.len(), "case {id}: vertices");
                    for (v, q) in vertices.iter().zip(&points) {
                        assert!(
                            same(v.x, q[0]) && same(v.y, q[1]) && same(v.bulge, q[2]),
                            "case {id}: vertex"
                        );
                    }
                    kinds[1] += 1;
                }
                (
                    Joined::Space {
                        points: got_points,
                        closed,
                    },
                    "2",
                ) => {
                    let cl = w[b + 3] == "1";
                    let mut points = points;
                    if cl {
                        points.pop();
                    }
                    assert_eq!(*closed, cl, "case {id}: closed");
                    assert_eq!(got_points.len(), points.len(), "case {id}: points");
                    for (a, q) in got_points.iter().zip(&points) {
                        assert!(
                            a.iter().zip(q).all(|(x, y)| same(*x, *y)),
                            "case {id}: point"
                        );
                    }
                    kinds[2] += 1;
                }
                _ => panic!("case {id}: joined the other way"),
            }
        }
        assert_eq!(kinds.iter().sum::<usize>(), 95);
        assert!(kinds.iter().all(|&k| k >= 25), "{kinds:?}");
    }
}
