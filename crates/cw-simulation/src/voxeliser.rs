//! The mould-inspection voxeliser: surface marking, the inside/outside fill
//! and the per-voxel wall thickness (ext §2.7).
//!
//! Coordinates are in voxel units, `q = (p − origin) / h`; a point lies in
//! the voxel `trunc(q)`. The codes are
//!
//! * `0` — not yet classified (none remain after a successful fill),
//! * `1` — outside,
//! * [`SOLID`] (`0xF0`) — interior,
//! * [`SURFACE`] (`0xFB`) — a voxel a triangle passes through,
//! * [`FIN`] (`0xFA`) — a surface voxel the thickness pass found to be a
//!   one-voxel fin.
//!
//! Every surface voxel keeps the list of triangle planes that marked it; the
//! thickness is measured by marching from each surface voxel along the
//! inward normal of each of its planes until the opposite wall is reached.

use crate::error::{ErrorCode, SimError};

/// The interior code.
pub const SOLID: u8 = 0xF0;
/// The surface code.
pub const SURFACE: u8 = 0xFB;
/// The fin code: a surface voxel of a one-voxel fin.
pub const FIN: u8 = 0xFA;
/// The outside code.
pub const OUTSIDE: u8 = 1;

/// Edge sampling density, samples per voxel edge length.
const SAMPLE_DENSITY: f64 = 1.5;
/// Two plane records closer than this (sum of absolute differences of the
/// normal and the offset) are one record.
const PLANE_RECORD_TOLERANCE: f64 = 0.001;
/// Two planes of one voxel closer than this (sum of absolute normal
/// differences) are one plane.
const VOXEL_PLANE_TOLERANCE: f64 = 0.01;
/// The cosine above which two planes oppose each other (30°).
const OPPOSING_COS: f64 = 0.866_025_403_784_438_6;
/// The dominant-axis threshold of the fin test (1/√3).
const DOMINANT_AXIS: f64 = 0.577;
/// The most solid voxels the 5×5×5 block of a fin may hold.
const FIN_BLOCK_MAX_SOLID: usize = 84;
/// The step limit of one thickness march.
const MAX_STEPS: i32 = 100;
/// The initial thickness of every voxel.
const UNSET: f32 = 1e38;

/// One triangle plane in voxel units: `n·q + d = 0`, `n` pointing into the
/// material.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    /// The unit normal, into the material.
    pub n: [f64; 3],
    /// The offset.
    pub d: f64,
}

impl Plane {
    fn at(&self, q: [f64; 3]) -> f64 {
        dot(self.n, q) + self.d
    }
}

/// The voxeliser output.
#[derive(Debug, Clone, PartialEq)]
pub struct Voxels {
    /// Divisions per axis (x fastest).
    pub n: [usize; 3],
    /// The voxel codes.
    pub codes: Vec<u8>,
    /// The planes of every surface voxel, as indices into [`Voxels::planes`].
    pub voxel_planes: Vec<Vec<u32>>,
    /// The plane records.
    pub planes: Vec<Plane>,
    /// The thickness of every voxel in voxel units (0 where not solid after
    /// the final pass).
    pub thickness: Vec<f32>,
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn length(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

/// The number of segments an edge of length `l` (metres) is sampled with.
fn segments(l: f64, h: f64) -> usize {
    let s = l * SAMPLE_DENSITY / h;
    if s >= 1.0 { (s + 1.0) as usize } else { 1 }
}

impl Voxels {
    fn index(&self, x: i64, y: i64, z: i64) -> Option<usize> {
        let [nx, ny, nz] = self.n.map(|v| v as i64);
        if x < 0 || y < 0 || z < 0 || x >= nx || y >= ny || z >= nz {
            return None;
        }
        Some((x + nx * (y + ny * z)) as usize)
    }

    fn code(&self, c: [i64; 3]) -> u8 {
        self.index(c[0], c[1], c[2])
            .map_or(OUTSIDE, |i| self.codes[i])
    }

    fn coords(&self, i: usize) -> [i64; 3] {
        let (nx, ny) = (self.n[0], self.n[1]);
        [
            (i % nx) as i64,
            (i / nx % ny) as i64,
            (i / (nx * ny)) as i64,
        ]
    }

    fn thickness_at(&self, c: [i64; 3]) -> f32 {
        self.index(c[0], c[1], c[2])
            .map_or(UNSET, |i| self.thickness[i])
    }

    /// Marks the voxel of the voxel-unit point `q` as surface and adds the
    /// plane unless the voxel already holds it or a plane within the
    /// normal tolerance.
    fn mark(&mut self, q: [f64; 3], plane: Option<u32>) {
        let c = q.map(|v| v.trunc() as i64);
        let Some(i) = self.index(c[0], c[1], c[2]) else {
            return;
        };
        self.codes[i] = SURFACE;
        let Some(p) = plane else {
            return;
        };
        let new = self.planes[p as usize];
        let duplicate = self.voxel_planes[i].iter().any(|&k| {
            let old = self.planes[k as usize];
            k == p
                || (0..3).map(|a| (old.n[a] - new.n[a]).abs()).sum::<f64>() < VOXEL_PLANE_TOLERANCE
        });
        if !duplicate {
            self.voxel_planes[i].push(p);
        }
    }
}

/// Voxelise the metre-space triangles (nine coordinates each) into a grid
/// of `n` voxels of edge `h` from `origin`, then measure the thickness with
/// the nominal thickness `nominal` (metres).
///
/// # Errors
/// [`ErrorCode::OperationFailed`] when no voxel away from the low faces of
/// the grid ends up solid.
pub fn voxelise(
    tris: &[[f64; 9]],
    origin: [f64; 3],
    h: f64,
    n: [usize; 3],
    nominal: f64,
) -> Result<Voxels, SimError> {
    let total = n[0] * n[1] * n[2];
    let mut v = Voxels {
        n,
        codes: vec![0; total],
        voxel_planes: vec![Vec::new(); total],
        planes: Vec::new(),
        thickness: vec![UNSET; total],
    };
    if total == 0 || h.is_nan() || h <= 0.0 {
        return Err(no_voxel_mesh());
    }
    mark_surface(&mut v, tris, origin, h);
    fill(&mut v)?;
    measure_thickness(&mut v, nominal / h);
    Ok(v)
}

fn no_voxel_mesh() -> SimError {
    SimError::new(
        ErrorCode::OperationFailed,
        "the voxel mesh could not be built",
    )
}

// ---------------------------------------------------------------------------
// surface marking
// ---------------------------------------------------------------------------

/// The signed volume of the closed triangle mesh.
fn signed_volume(tris: &[[f64; 9]]) -> f64 {
    tris.iter()
        .map(|t| {
            let a = [t[0], t[1], t[2]];
            let b = [t[3], t[4], t[5]];
            let c = [t[6], t[7], t[8]];
            dot(a, cross(b, c)) / 6.0
        })
        .sum()
}

fn mark_surface(v: &mut Voxels, tris: &[[f64; 9]], origin: [f64; 3], h: f64) {
    let flip = signed_volume(tris) >= 0.0;
    let to_q = |p: [f64; 3]| scale(sub(p, origin), 1.0 / h);
    for t in tris {
        let p = [[t[0], t[1], t[2]], [t[3], t[4], t[5]], [t[6], t[7], t[8]]];
        let e01 = sub(p[1], p[0]);
        let e12 = sub(p[2], p[1]);
        let c = cross(e01, e12);
        let area2 = length(c);
        let maxlen = length(e01).max(length(e12));
        let mut plane = None;
        if maxlen > 0.0 && (area2 / maxlen > 0.1 * h || area2 / maxlen > 0.01 * maxlen) {
            let mut nrm = scale(c, 1.0 / area2);
            if flip {
                nrm = scale(nrm, -1.0);
            }
            let d = -dot(nrm, sub(p[0], origin)) / h;
            let differs = v.planes.last().is_none_or(|last| {
                (0..3).map(|a| (last.n[a] - nrm[a]).abs()).sum::<f64>() + (last.d - d).abs()
                    > PLANE_RECORD_TOLERANCE
            });
            if differs {
                v.planes.push(Plane { n: nrm, d });
            }
            plane = Some((v.planes.len() - 1) as u32);
        }
        let q = p.map(to_q);
        mark_triangle(v, q, plane, h);
    }
}

/// Marks the vertices, the edge samples and, when every edge has at least
/// two segments, the interior of one triangle (voxel units).
fn mark_triangle(v: &mut Voxels, q: [[f64; 3]; 3], plane: Option<u32>, h: f64) {
    // Segment counts use the metre length: voxel length times h.
    let segs = |a: [f64; 3], b: [f64; 3]| segments(length(sub(b, a)) * h, h);
    for p in q {
        v.mark(p, plane);
    }
    let mut m = [0usize; 3];
    for j in 0..3 {
        let (a, b) = (q[j], q[(j + 1) % 3]);
        m[j] = segs(a, b);
        mark_edge_interior(v, a, b, m[j], plane);
    }
    if m.iter().any(|&k| k < 2) {
        return;
    }
    // The sliding fill: shrink the triangle one step at a time across its
    // longest edge, marking that edge after every step.
    let step = [
        scale(sub(q[1], q[0]), 1.0 / m[0] as f64),
        scale(sub(q[2], q[1]), 1.0 / m[1] as f64),
        scale(sub(q[0], q[2]), 1.0 / m[2] as f64),
    ];
    let mut w = q;
    let mut remaining = m;
    let limit = 4 * (m[0] + m[1] + m[2]) + 16;
    for _ in 0..limit {
        if remaining.iter().copied().min().unwrap_or(0) <= 1 {
            break;
        }
        let mut j = 0;
        for k in 1..3 {
            if remaining[k] > remaining[j] {
                j = k;
            }
        }
        let next = (j + 1) % 3;
        let prev = (j + 2) % 3;
        // Vertex j+1 moves one step forward along its edge, vertex j one
        // step back along the edge that ends at it.
        w[next] = add(w[next], step[next]);
        w[j] = sub(w[j], step[prev]);
        remaining[next] -= 1;
        remaining[prev] -= 1;
        let mj = segs(w[j], w[next]);
        remaining[j] = mj;
        v.mark(w[j], plane);
        v.mark(w[next], plane);
        mark_edge_interior(v, w[j], w[next], mj, plane);
    }
}

fn mark_edge_interior(v: &mut Voxels, a: [f64; 3], b: [f64; 3], m: usize, plane: Option<u32>) {
    if m < 2 {
        return;
    }
    let d = scale(sub(b, a), 1.0 / m as f64);
    for k in 1..m {
        v.mark(add(a, scale(d, k as f64)), plane);
    }
}

// ---------------------------------------------------------------------------
// inside/outside fill
// ---------------------------------------------------------------------------

fn fill(v: &mut Voxels) -> Result<(), SimError> {
    let [nx, ny, nz] = v.n.map(|k| k as i64);
    let at = |v: &Voxels, x, y, z| v.index(x, y, z).map_or(OUTSIDE, |i| v.codes[i]);
    // (1) The low boundary layers start outside.
    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                if (z == 0 || y == 0 || x == 0)
                    && let Some(i) = v.index(x, y, z)
                    && v.codes[i] == 0
                {
                    v.codes[i] = OUTSIDE;
                }
            }
        }
    }
    // (2) A sweep spreading outside forward, with a backward fill from each
    // newly outside voxel.
    for z in 1..nz {
        for y in 1..ny {
            for x in 1..nx {
                let i = v.index(x, y, z).unwrap_or(0);
                if v.codes[i] != 0 {
                    continue;
                }
                let back = [[x - 1, y, z], [x, y - 1, z], [x, y, z - 1]];
                if back.iter().any(|c| at(v, c[0], c[1], c[2]) == OUTSIDE) {
                    v.codes[i] = OUTSIDE;
                    for c in back {
                        if at(v, c[0], c[1], c[2]) == 0 {
                            backward_fill(v, c);
                        }
                    }
                }
            }
        }
    }
    // (3) A forward-only sweep; the first voxel still unclassified starts
    // the region pass.
    let mut first = None;
    for z in 1..nz {
        for y in 1..ny {
            for x in 1..nx {
                let i = v.index(x, y, z).unwrap_or(0);
                if v.codes[i] != 0 {
                    continue;
                }
                let back = [[x - 1, y, z], [x, y - 1, z], [x, y, z - 1]];
                if back.iter().any(|c| at(v, c[0], c[1], c[2]) == OUTSIDE) {
                    v.codes[i] = OUTSIDE;
                } else if first.is_none() {
                    first = Some(i);
                }
            }
        }
    }
    // (4) Every remaining region gets one code.
    if let Some(start) = first {
        for i in start..v.codes.len() {
            if v.codes[i] != 0 {
                continue;
            }
            let c = v.coords(i);
            let code = region_code(v, c);
            flood(v, c, code);
        }
    }
    let solid = (0..v.codes.len()).any(|i| {
        let c = v.coords(i);
        v.codes[i] >= SOLID && c.iter().all(|&k| k >= 1)
    });
    if solid { Ok(()) } else { Err(no_voxel_mesh()) }
}

/// Sets `start` and its unclassified backward neighbours outside: `-x`, then
/// `-y`, stepping `-z` while unclassified.
fn backward_fill(v: &mut Voxels, start: [i64; 3]) {
    let mut stack = vec![start];
    while let Some(c) = stack.pop() {
        let Some(i) = v.index(c[0], c[1], c[2]) else {
            continue;
        };
        if v.codes[i] != 0 {
            continue;
        }
        v.codes[i] = OUTSIDE;
        // Pushed in reverse so -x is visited first, then -y, then -z.
        stack.push([c[0], c[1], c[2] - 1]);
        stack.push([c[0], c[1] - 1, c[2]]);
        stack.push([c[0] - 1, c[1], c[2]]);
    }
}

/// The code of the unclassified region containing `c`.
fn region_code(v: &Voxels, c: [i64; 3]) -> u8 {
    if v.code([c[0], c[1], c[2] - 1]) == OUTSIDE {
        return OUTSIDE;
    }
    let mut has_outside = false;
    let mut has_solid = false;
    for dz in -2..=2 {
        for dy in -2..=2 {
            for dx in -2..=2 {
                if let Some(i) = v.index(c[0] + dx, c[1] + dy, c[2] + dz) {
                    match v.codes[i] {
                        OUTSIDE => has_outside = true,
                        SOLID => has_solid = true,
                        _ => {}
                    }
                }
            }
        }
    }
    if has_outside {
        SOLID
    } else if has_solid {
        // A void enclosed in solid material.
        OUTSIDE
    } else {
        SOLID
    }
}

/// Floods the 6-connected unclassified region of `start` with `code`, in
/// the neighbour order -x, +x, -y, +y, -z, +z.
fn flood(v: &mut Voxels, start: [i64; 3], code: u8) {
    let mut stack = vec![start];
    while let Some(c) = stack.pop() {
        let Some(i) = v.index(c[0], c[1], c[2]) else {
            continue;
        };
        if v.codes[i] != 0 {
            continue;
        }
        v.codes[i] = code;
        for d in [
            [0, 0, 1],
            [0, 0, -1],
            [0, 1, 0],
            [0, -1, 0],
            [1, 0, 0],
            [-1, 0, 0],
        ] {
            stack.push([c[0] + d[0], c[1] + d[1], c[2] + d[2]]);
        }
    }
}

// ---------------------------------------------------------------------------
// thickness
// ---------------------------------------------------------------------------

/// The outcome of one march along one plane.
#[derive(Debug, Clone, Copy)]
struct March {
    value: f64,
    found: bool,
}

/// The fractional part of `d` folded into a half-voxel offset.
fn frac_offset(d: f64) -> f64 {
    let f = d.fract();
    if f >= 0.0 { f + 0.5 } else { 0.5 - f }
}

fn centre(c: [i64; 3]) -> [f64; 3] {
    [c[0] as f64 + 0.5, c[1] as f64 + 0.5, c[2] as f64 + 0.5]
}

fn ci(c: [i64; 3]) -> [f64; 3] {
    [c[0] as f64, c[1] as f64, c[2] as f64]
}

struct Thickness<'a> {
    v: &'a mut Voxels,
    nominal: f64,
    mark_fins: bool,
}

impl Thickness<'_> {
    fn planes_of(&self, c: [i64; 3]) -> Vec<Plane> {
        self.v.index(c[0], c[1], c[2]).map_or_else(Vec::new, |i| {
            self.v.voxel_planes[i]
                .iter()
                .map(|&k| self.v.planes[k as usize])
                .collect()
        })
    }

    /// The value of a hit on the far wall at `c`, reached along `p` with the
    /// step offset `o`; the flag says it may be written along the path.
    fn evaluate(&self, c: [i64; 3], p: Plane, o: [f64; 3], best: f64) -> (f64, bool) {
        let a_pt = sub(ci(c), scale(o, 0.5));
        let a = p.at(a_pt);
        let planes = self.planes_of(c);
        if planes.is_empty() {
            return (p.at(ci(c)) - 0.75, false);
        }
        let opposing: Vec<&Plane> = planes
            .iter()
            .filter(|q| -dot(q.n, p.n) > OPPOSING_COS)
            .collect();
        if !opposing.is_empty() {
            let sum = opposing
                .iter()
                .map(|q| q.at(a_pt) + a)
                .fold(f64::NEG_INFINITY, f64::max);
            return (sum, sum >= 0.5);
        }
        let mut e = planes
            .iter()
            .map(|q| q.at(ci(c)) + p.at(ci(c)))
            .fold(f64::NEG_INFINITY, f64::max);
        let t = f64::from(self.v.thickness_at(c));
        if t < f64::from(UNSET) && t > e.min(best) && t < e.max(best) {
            e = t;
        }
        (e, false)
    }

    /// One march from the surface voxel `v0` along plane `p`.
    fn march(&mut self, v0: [i64; 3], p: Plane, pass: u32, several: bool) -> March {
        let vplanes = self.planes_of(v0);
        let mut limit = MAX_STEPS;
        let mut best = f64::from(UNSET);
        let mut crossed = false;
        let mut path: Vec<usize> = Vec::new();
        let mut prev = v0;
        let mut s = 1;
        while s <= limit {
            let off = scale(p.n, f64::from(s));
            let c = [
                v0[0] + off[0].trunc() as i64,
                v0[1] + off[1].trunc() as i64,
                v0[2] + off[2].trunc() as i64,
            ];
            if pass >= 2 {
                let t = f64::from(self.v.thickness_at(c));
                if t > 1.0 && t < best {
                    best = t;
                    limit = limit.min((t + 0.5).trunc() as i32);
                }
            }
            let code = self.v.code(c);
            if code == SOLID {
                crossed = true;
                if let Some(i) = self.v.index(c[0], c[1], c[2]) {
                    path.push(i);
                }
            } else if code > SOLID {
                if crossed {
                    let (e, flagged) = self.evaluate(c, p, p.n, best);
                    if flagged {
                        for &i in &path {
                            let cur = self.v.thickness[i];
                            self.v.thickness[i] = cur.min(e as f32);
                        }
                        return March {
                            value: e,
                            found: true,
                        };
                    }
                    if e > 1.0 && e < best {
                        return March {
                            value: e,
                            found: true,
                        };
                    }
                }
            } else {
                // Outside.
                if s == 1 && several {
                    for q in &vplanes {
                        if -dot(q.n, p.n) > OPPOSING_COS {
                            let sum = q.at(centre(v0)) + p.at(centre(v0));
                            if sum > 0.01 {
                                return March {
                                    value: sum,
                                    found: true,
                                };
                            }
                        }
                    }
                    return March {
                        value: frac_offset(p.d),
                        found: false,
                    };
                }
                for base in [c, prev] {
                    for d in [
                        [1, 0, 0],
                        [-1, 0, 0],
                        [0, 1, 0],
                        [0, -1, 0],
                        [0, 0, -1],
                        [0, 0, 1],
                    ] {
                        let nb = [base[0] + d[0], base[1] + d[1], base[2] + d[2]];
                        if self.v.code(nb) > SOLID {
                            let (e, flagged) = self.evaluate(nb, p, p.n, best);
                            return March {
                                value: if flagged { e } else { -e },
                                found: flagged,
                            };
                        }
                    }
                }
                let f = p.d.fract();
                let value = if s < 2 {
                    -(f + 1.0).min(1.0 - f)
                } else {
                    -(p.at(ci(c)) + 0.5)
                };
                return March {
                    value,
                    found: false,
                };
            }
            prev = c;
            s += 1;
        }
        March {
            value: best,
            found: best < f64::from(UNSET),
        }
    }

    /// The thickness of the surface voxel `v0`: every plane marched, the
    /// results combined.
    fn measure(&mut self, v0: [i64; 3], pass: u32) -> Option<f64> {
        let planes = self.planes_of(v0);
        let several = planes.len() > 1;
        let mut found: Option<f64> = None;
        let mut fallback: Option<f64> = None;
        let mut negative: Option<f64> = None;
        for p in planes {
            let r = self.march(v0, p, pass, several);
            if r.found {
                found = Some(found.map_or(r.value, |f| f.min(r.value)));
            } else if r.value >= 0.0 {
                if found.is_none() {
                    fallback = Some(fallback.map_or(r.value, |f| f.min(r.value)));
                }
            } else if negative
                .is_none_or(|n| (r.value + self.nominal).abs() < (n + self.nominal).abs())
            {
                negative = Some(r.value);
            }
        }
        found.or(fallback).or(negative)
    }

    /// The fin test of a surface voxel with one plane.
    fn is_fin(&self, v0: [i64; 3], p: Plane, best: f64) -> bool {
        let Some(axis) = (0..3).find(|&a| p.n[a].abs() > DOMINANT_AXIS) else {
            return false;
        };
        let q = add(ci(v0), p.n);
        for c in (0..3).filter(|&c| c != axis) {
            let mut e = [0.0; 3];
            e[c] = 1.0;
            let u = sub(e, scale(p.n, p.n[c]));
            let len = length(u);
            if len == 0.0 {
                return false;
            }
            let u = scale(u, best / len);
            for side in [add(q, u), sub(q, u)] {
                let cell = side.map(|k| k.trunc() as i64);
                if self.v.code(cell) < SOLID {
                    return false;
                }
            }
        }
        let mut solid = 0;
        for dz in -2..=2 {
            for dy in -2..=2 {
                for dx in -2..=2 {
                    if self.v.code([v0[0] + dx, v0[1] + dy, v0[2] + dz]) >= SOLID {
                        solid += 1;
                    }
                }
            }
        }
        solid <= FIN_BLOCK_MAX_SOLID
    }

    /// The neighbourhood average of `v0` within `[lo, hi]`.
    fn average(&self, v0: [i64; 3], mut hi: f64, lo: f64) -> f64 {
        let mut avg = self.nominal;
        for round in 0.. {
            let mut sum = 0.0;
            let mut count = 0usize;
            let mut block_max = f64::NEG_INFINITY;
            for dz in -1..=1 {
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        let t =
                            f64::from(self.v.thickness_at([v0[0] + dx, v0[1] + dy, v0[2] + dz]));
                        if t >= lo && t <= hi {
                            sum += t;
                            count += 1;
                            block_max = block_max.max(t);
                        }
                    }
                }
            }
            if count == 0 {
                return if round == 0 { self.nominal } else { avg };
            }
            avg = sum / count as f64;
            if self.v.code(v0) == SOLID || round >= 5 || block_max <= 1.5 * avg || hi <= 1.5 * avg {
                return avg;
            }
            hi = 1.5 * avg;
        }
        avg
    }

    /// Refines the surface voxel `v0` within `(lo, hi)`.
    fn refine(&mut self, i: usize, hi: f64, lo: f64) {
        let v0 = self.v.coords(i);
        let t = self.measure(v0, 2);
        let planes = self.planes_of(v0);
        if self.mark_fins && planes.len() == 1 {
            let p = planes[0];
            let first_far = {
                let off = scale(p.n, 1.0);
                let c = [
                    v0[0] + off[0].trunc() as i64,
                    v0[1] + off[1].trunc() as i64,
                    v0[2] + off[2].trunc() as i64,
                ];
                f64::from(self.v.thickness_at(c)) > 1.0
            };
            if first_far && self.is_fin(v0, p, t.unwrap_or(self.nominal)) {
                self.v.codes[i] = FIN;
            }
        }
        let value = match t {
            Some(t) if t > lo && t < hi => t,
            _ => self.average(v0, hi, lo),
        };
        self.v.thickness[i] = value as f32;
    }
}

fn measure_thickness(v: &mut Voxels, nominal: f64) {
    // Interior surface voxels (all six neighbours solid) become interior.
    let mut surface = Vec::new();
    for i in 0..v.codes.len() {
        if v.codes[i] <= SOLID {
            continue;
        }
        let c = v.coords(i);
        let six = [
            [1, 0, 0],
            [-1, 0, 0],
            [0, 1, 0],
            [0, -1, 0],
            [0, 0, 1],
            [0, 0, -1],
        ];
        if six
            .iter()
            .all(|d| v.code([c[0] + d[0], c[1] + d[1], c[2] + d[2]]) >= SOLID)
        {
            v.codes[i] = SOLID;
        } else {
            surface.push(i);
        }
    }
    let mut th = Thickness {
        v,
        nominal,
        mark_fins: false,
    };
    // Pass 1: raw marches; found results only.
    for &i in &surface {
        let c = th.v.coords(i);
        let planes = th.planes_of(c);
        let several = planes.len() > 1;
        let mut found: Option<f64> = None;
        for p in planes {
            let r = th.march(c, p, 1, several);
            if r.found {
                found = Some(found.map_or(r.value, |f| f.min(r.value)));
            }
        }
        if let Some(t) = found {
            th.v.thickness[i] = t as f32;
        }
    }
    // Pass 2: refine every surface voxel, marking fins.
    th.mark_fins = true;
    for &i in &surface {
        th.refine(i, 10.0 * nominal, 0.5 * nominal);
    }
    th.mark_fins = false;
    // Pass 3: interior outliers averaged, surface voxels refined, and the
    // voxels outside [0.3, 3] nominal listed.
    let (hi3, lo3) = (1.224 * nominal, nominal / 1.224);
    let (list_hi, list_lo) = (3.0 * nominal, 0.3 * nominal);
    let mut listed = Vec::new();
    for i in 0..th.v.codes.len() {
        let code = th.v.codes[i];
        if code == SOLID {
            let t = f64::from(th.v.thickness[i]);
            if t > hi3 || t < 0.5 * nominal {
                let c = th.v.coords(i);
                th.v.thickness[i] = th.average(c, 10.0 * nominal, 0.5 * nominal) as f32;
                let t = f64::from(th.v.thickness[i]);
                if !(list_lo..=list_hi).contains(&t) {
                    listed.push(i);
                }
            }
        } else if code > SOLID {
            th.refine(i, hi3, lo3);
            let t = f64::from(th.v.thickness[i]);
            if t > list_hi || t < list_lo {
                listed.push(i);
            }
        }
    }
    // Pass 4: the listed voxels refined within (0.3, 3) nominal.
    for i in listed {
        if th.v.codes[i] > SOLID {
            th.refine(i, list_hi, list_lo);
        } else {
            let c = th.v.coords(i);
            th.v.thickness[i] = th.average(c, list_hi, list_lo) as f32;
        }
    }
    // Pass 5: two smoothing passes over the solid voxels.
    let solid: Vec<usize> = (0..th.v.codes.len())
        .filter(|&i| th.v.codes[i] >= SOLID)
        .collect();
    let (mut lo_obs, mut hi_obs) = (f32::MAX, f32::MIN);
    for &i in &solid {
        lo_obs = lo_obs.min(th.v.thickness[i]);
        hi_obs = hi_obs.max(th.v.thickness[i]);
    }
    for _ in 0..2 {
        for &i in &solid {
            let c = th.v.coords(i);
            let mut nb_min = f32::MAX;
            for d in [
                [1, 0, 0],
                [-1, 0, 0],
                [0, 1, 0],
                [0, -1, 0],
                [0, 0, 1],
                [0, 0, -1],
            ] {
                let nb = [c[0] + d[0], c[1] + d[1], c[2] + d[2]];
                if th.v.code(nb) >= SOLID {
                    nb_min = nb_min.min(th.v.thickness_at(nb));
                }
            }
            let t = th.v.thickness[i];
            let s = t.min(1.0 + nb_min).clamp(lo_obs, hi_obs);
            if t > nb_min + 1.0 {
                th.v.thickness[i] = s;
            }
        }
    }
    // Pass 6: non-solid voxels carry no thickness.
    for i in 0..th.v.codes.len() {
        if th.v.codes[i] < SOLID {
            th.v.thickness[i] = 0.0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The twelve triangles of an axis-aligned box, outward wound.
    fn box_tris(min: [f64; 3], max: [f64; 3]) -> Vec<[f64; 9]> {
        let c = |x: usize, y: usize, z: usize| {
            [
                if x == 0 { min[0] } else { max[0] },
                if y == 0 { min[1] } else { max[1] },
                if z == 0 { min[2] } else { max[2] },
            ]
        };
        let quads = [
            [c(0, 0, 0), c(0, 1, 0), c(1, 1, 0), c(1, 0, 0)],
            [c(0, 0, 1), c(1, 0, 1), c(1, 1, 1), c(0, 1, 1)],
            [c(0, 0, 0), c(1, 0, 0), c(1, 0, 1), c(0, 0, 1)],
            [c(0, 1, 0), c(0, 1, 1), c(1, 1, 1), c(1, 1, 0)],
            [c(0, 0, 0), c(0, 0, 1), c(0, 1, 1), c(0, 1, 0)],
            [c(1, 0, 0), c(1, 1, 0), c(1, 1, 1), c(1, 0, 1)],
        ];
        let mut out = Vec::new();
        for q in quads {
            for t in [[q[0], q[1], q[2]], [q[0], q[2], q[3]]] {
                let mut row = [0.0; 9];
                for k in 0..3 {
                    row[k * 3..k * 3 + 3].copy_from_slice(&t[k]);
                }
                out.push(row);
            }
        }
        out
    }

    #[test]
    fn segment_counts() {
        assert_eq!(segments(0.0, 1.0), 1);
        assert_eq!(segments(0.5, 1.0), 1);
        // 1.5 samples per voxel: one voxel length gives two segments.
        assert_eq!(segments(1.0, 1.0), 2);
        assert_eq!(segments(2.0, 1.0), 4);
    }

    #[test]
    fn plate_is_filled_and_measured() {
        // A 1 mm plate, 10 mm square, voxels of 0.2 mm.
        let h = 0.0002;
        let tris = box_tris([0.001, 0.001, 0.001], [0.011, 0.011, 0.002]);
        let n = [62, 62, 16];
        let v = voxelise(&tris, [0.0, 0.0, 0.0], h, n, 0.001).unwrap();
        let idx = |x: usize, y: usize, z: usize| x + n[0] * (y + n[1] * z);
        // The low corner and a point above the plate are outside.
        assert_eq!(v.codes[idx(0, 0, 0)], OUTSIDE);
        assert_eq!(v.codes[idx(30, 30, 14)], OUTSIDE);
        // The plate's top and bottom are surface, its middle solid.
        assert!(v.codes[idx(30, 30, 5)] >= SOLID);
        assert!(v.codes[idx(30, 30, 7)] >= SOLID);
        assert!(v.codes[idx(30, 30, 10)] >= SOLID);
        // The measured thickness in the middle of the plate is about the
        // nominal 5 voxels.
        let t = v.thickness[idx(30, 30, 7)];
        assert!((3.5..=7.0).contains(&t), "thickness {t}");
        // Outside voxels carry no thickness.
        assert_eq!(v.thickness[idx(30, 30, 14)], 0.0);
    }

    #[test]
    fn planes_point_into_the_material() {
        let h = 0.0005;
        let tris = box_tris([0.001, 0.001, 0.001], [0.005, 0.005, 0.005]);
        let v = voxelise(&tris, [0.0, 0.0, 0.0], h, [14, 14, 14], 0.004).unwrap();
        // The bottom face's normal points up (+z), into the box.
        let bottom = v
            .planes
            .iter()
            .find(|p| p.n[2].abs() > 0.99 && (p.d + 2.0).abs() < 1e-9)
            .expect("bottom plane");
        assert!(bottom.n[2] > 0.0);
        // Equal consecutive planes are one record: twelve triangles, six
        // planes.
        assert_eq!(v.planes.len(), 6);
    }

    #[test]
    fn empty_or_degenerate_grids_fail() {
        let tris = box_tris([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        assert!(voxelise(&tris, [0.0; 3], 0.1, [0, 0, 0], 1.0).is_err());
        assert!(voxelise(&tris, [0.0; 3], 0.0, [4, 4, 4], 1.0).is_err());
        // A body outside the grid leaves no solid voxel.
        let far = box_tris([10.0, 10.0, 10.0], [11.0, 11.0, 11.0]);
        assert!(voxelise(&far, [0.0; 3], 0.1, [8, 8, 8], 1.0).is_err());
    }

    #[test]
    fn enclosed_voids_stay_outside() {
        // A hollow box: outer 0..10, inner 3..7 wound inward.
        let h = 1.0;
        let mut tris = box_tris([1.0, 1.0, 1.0], [11.0, 11.0, 11.0]);
        for mut t in box_tris([4.0, 4.0, 4.0], [8.0, 8.0, 8.0]) {
            // Reverse the winding so the inner shell faces the void.
            let tmp = [t[3], t[4], t[5]];
            t[3] = t[6];
            t[4] = t[7];
            t[5] = t[8];
            t[6] = tmp[0];
            t[7] = tmp[1];
            t[8] = tmp[2];
            tris.push(t);
        }
        let n = [14, 14, 14];
        let v = voxelise(&tris, [0.0; 3], h, n, 3.0).unwrap();
        let idx = |x: usize, y: usize, z: usize| x + n[0] * (y + n[1] * z);
        assert_eq!(v.codes[idx(6, 6, 6)], OUTSIDE);
        assert!(v.codes[idx(2, 6, 6)] >= SOLID);
    }
}
