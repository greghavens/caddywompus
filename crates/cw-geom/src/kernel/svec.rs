//! The kernel's surface point cache: a point of a bounded surface with its parameters, the
//! derivatives and normals worked out so far, and the Newton relaxation that moves it onto the
//! foot of a perpendicular.
//!
//! Derivatives are kept order by order, from the pure `u` derivative to the pure `v`
//! derivative; an order is evaluated only when it is first needed and kept afterwards, so a
//! value written by a normal routine (the sphere and cone write their points and derivatives
//! from their normals) is not replaced by a later evaluation.

use super::cvec::{NULL_VALUE, RESABS, RESNOR, is_zero, len_sq};
use super::interval::Interval;
use super::surface::KernelSurface;

/// The squared offset below which a relaxation step ignores a collapsed derivative.
const SMALL_OFFSET_SQ: f64 = 9.999_999_999_999_999e-23;

/// The kernel's large value, the starting size of a relaxation step.
const LARGE_VALUE: f64 = f64::from_bits(0x43C5_F155_6383_BEAE);

type V = [f64; 3];

fn len(a: V) -> f64 {
    len_sq(a).sqrt()
}

/// A surface with the parameter box its points are taken in.
pub(crate) struct BoundedSurface<'a> {
    pub surf: KernelSurface<'a>,
    pub u: Interval,
    pub v: Interval,
    /// How many of the box's sides are boundaries (0 or 4).
    pub sides: usize,
    /// The typical size of `Pu × Pv`.
    typical: f64,
}

impl<'a> BoundedSurface<'a> {
    pub(crate) fn new(surf: KernelSurface<'a>, u: Interval, v: Interval, sides: usize) -> Self {
        let mut b = Self {
            surf,
            u,
            v,
            sides,
            typical: NULL_VALUE,
        };
        b.typical = b.typical_pu_x_pv();
        b
    }

    /// The kernel's typical size of `Pu × Pv`: from the radii of the analytic surfaces, and
    /// for a spline the largest of the squares at three points along the box's diagonal (at
    /// least `1e-11`), square-rooted.
    fn typical_pu_x_pv(&self) -> f64 {
        match &self.surf {
            KernelSurface::Sphere { radius, .. } => radius * radius,
            KernelSurface::Plane { u_deriv: u, .. } => u[0] * u[0] + u[1] * u[1] + u[2] * u[2],
            KernelSurface::Torus {
                major_radius,
                minor_radius,
                ..
            } => (minor_radius * major_radius).abs(),
            KernelSurface::Cone {
                major,
                ratio,
                cosine,
                ..
            } => {
                let r2 = ratio * ratio;
                let s = ((1.0 - r2) * cosine * cosine + r2).sqrt();
                s * (major[0] * major[0] + major[1] * major[1] + major[2] * major[2])
            }
            KernelSurface::Spline { .. } => {
                let mut ru = self.surf.param_range_u();
                if ru.empty() {
                    ru = self.u;
                }
                let mut rv = self.surf.param_range_v();
                if rv.empty() {
                    rv = self.v;
                }
                let mut best = 1e-11;
                let mut t = 0.2;
                loop {
                    let v = (1.0 - t) * rv.lo + t * rv.hi;
                    let u = (1.0 - t) * ru.lo + t * ru.hi;
                    let mut sv = Svec::new(self, Some([u, v]), 99, 99);
                    if sv.level > 0 || sv.get_data(1) > 0 {
                        let (pu, pv) = (sv.d[0], sv.d[1]);
                        let z = pu[0] * pv[1] - pv[0] * pu[1];
                        let y = pu[2] * pv[0] - pv[2] * pu[0];
                        let x = pv[2] * pu[1] - pu[2] * pv[1];
                        let s = x * x + y * y + z * z;
                        if best < s {
                            best = s;
                        }
                    }
                    t += 0.3;
                    if t >= 1.0 {
                        break;
                    }
                }
                best.sqrt()
            }
        }
    }

    /// How many of the box's sides collapse to a point.
    pub(crate) fn degenerate_boundaries(&self) -> usize {
        if self.sides == 0 {
            return 0;
        }
        let s = &self.surf;
        [
            s.singular_u(self.u.hi),
            s.singular_v(self.v.hi),
            s.singular_u(self.u.lo),
            s.singular_v(self.v.lo),
        ]
        .iter()
        .take(self.sides)
        .filter(|&&b| b)
        .count()
    }
}

/// The index of the derivative `∂ⁿ/∂uⁿ⁻ʲ∂vʲ` of order `n ≥ 1` in the flat list.
fn di(n: usize, j: usize) -> usize {
    n * (n + 1) / 2 - 1 + j
}

/// A point of a bounded surface and what is known about it.
pub(crate) struct Svec<'b, 'a> {
    pub bs: &'b BoundedSurface<'a>,
    /// The parameters, `None` until known.
    pub uv: Option<[f64; 2]>,
    /// The sides the point is evaluated from in `u` and `v` (−1, 0, 1).
    pub side: [i32; 2],
    /// The kernel's evaluation quadrant.
    pub quadrant: i32,
    pub p: V,
    /// Derivatives, order by order (see [`di`]).
    pub d: Vec<V>,
    /// The highest order of derivatives known, −1 when not even the point is.
    pub level: i32,
    /// The normal and its derivatives, order by order from index 0.
    pub n: Vec<V>,
    /// The highest order of normal derivatives known, −1 when not even the normal is.
    pub nlevel: i32,
    /// 0 unknown, 1 regular, 2 to 5 the kinds of singular point.
    pub status: i32,
}

impl<'b, 'a> Svec<'b, 'a> {
    pub(crate) fn new(bs: &'b BoundedSurface<'a>, uv: Option<[f64; 2]>, su: i32, sv: i32) -> Self {
        let mut s = Self {
            bs,
            uv: None,
            side: [0, 0],
            quadrant: 0,
            p: [0.0; 3],
            d: Vec::new(),
            level: -1,
            n: Vec::new(),
            nlevel: -1,
            status: 0,
        };
        s.overwrite(uv, su, sv);
        s
    }

    fn quadrant_of(su: i32, sv: i32) -> i32 {
        match (su, sv) {
            (0, 0) => 4,
            (-1, -1) => 2,
            (-1, _) => 1,
            (_, -1) => 3,
            _ => 0,
        }
    }

    /// The kernel's side of a parameter `t` in `[lo, hi]` when asked for automatically: 0
    /// unset, +1 at the low end, −1 at the high end, 0 inside.
    fn auto_side(t: Option<f64>, lo: f64, hi: f64) -> i32 {
        match t {
            None => 0,
            Some(t) if t < lo + RESNOR => 1,
            Some(t) if t <= hi - RESNOR => 0,
            Some(_) => -1,
        }
    }

    /// Moves the point to `uv` seen from the sides `su`, `sv` (99 for automatic). What was
    /// known is forgotten unless the parameters are the same and each side given is 0 or the
    /// one already set (so an automatic side always forgets).
    pub(crate) fn overwrite(&mut self, uv: Option<[f64; 2]>, su: i32, sv: i32) {
        let changed = match (self.uv, uv) {
            (None, _) | (Some(_), None) => true,
            (Some(a), Some(b)) => a[0] != b[0] || a[1] != b[1],
        } || (su != 0 && su != self.side[0])
            || (sv != 0 && sv != self.side[1]);
        if changed {
            self.uv = uv;
            self.level = -1;
            self.nlevel = -1;
            self.status = 0;
            self.d.clear();
            self.n.clear();
        }
        let su = if su == 99 {
            Self::auto_side(uv.map(|p| p[0]), self.bs.u.lo, self.bs.u.hi)
        } else {
            su
        };
        let sv = if sv == 99 {
            Self::auto_side(uv.map(|p| p[1]), self.bs.v.lo, self.bs.v.hi)
        } else {
            sv
        };
        self.side = [su, sv];
        self.quadrant = Self::quadrant_of(su, sv);
    }

    /// Moves the point to the position `pos` with its parameters unknown.
    pub(crate) fn overwrite_pos(&mut self, pos: V, su: i32, sv: i32) {
        self.overwrite(None, su, sv);
        self.p = pos;
        self.level = 0;
        self.nlevel = -1;
    }

    /// Evaluates the derivatives up to order `n` (at most 6) that are not yet known; returns
    /// the highest order known, −1 when the point cannot be evaluated.
    pub(crate) fn get_data(&mut self, n: i32) -> i32 {
        if n < 0 {
            return -1;
        }
        let n = n.min(6);
        let Some(uv) = self.uv else {
            return -1;
        };
        let Some((e, got)) = self.bs.surf.evaluate(uv, n as usize) else {
            return -1;
        };
        if self.level < 0 {
            self.p = e.point;
        }
        let got = got as i32;
        for order in 1..=got as usize {
            if (order as i32) <= self.level {
                continue;
            }
            for (j, &v) in e.derivs[order - 1].iter().enumerate().take(order + 1) {
                let i = di(order, j);
                if self.d.len() <= i {
                    self.d.resize(i + 1, [0.0; 3]);
                }
                self.d[i] = v;
            }
        }
        self.level = got;
        got
    }

    /// The point, evaluating it when not yet known.
    pub(crate) fn point(&mut self) -> Option<V> {
        if self.level < 0 && self.get_data(0) < 0 {
            return None;
        }
        Some(self.p)
    }

    fn set_n(&mut self, i: usize, v: V) {
        if self.n.len() <= i {
            self.n.resize(i + 1, [0.0; 3]);
        }
        self.n[i] = v;
    }

    fn set_d(&mut self, i: usize, v: V) {
        if self.d.len() <= i {
            self.d.resize(i + 1, [0.0; 3]);
        }
        self.d[i] = v;
    }

    /// Works out the normal and its derivatives up to order `n` (at most 1 here); returns the
    /// highest order known, −1 at a point where the normal is not defined.
    pub(crate) fn get_normals(&mut self, n: i32) -> i32 {
        let n = n.min(4);
        let Some(uv) = self.uv else {
            return -1;
        };
        match self.bs.surf.clone() {
            KernelSurface::Plane {
                root,
                normal,
                u_deriv,
                reverse_v,
            } => {
                let want = n.max(2);
                if self.level < want {
                    if self.level < 1 {
                        let pu = u_deriv;
                        let mut pv = [
                            pu[2] * normal[1] - pu[1] * normal[2],
                            pu[0] * normal[2] - pu[2] * normal[0],
                            pu[1] * normal[0] - pu[0] * normal[1],
                        ];
                        if reverse_v {
                            pv = [-pv[0], -pv[1], -pv[2]];
                        }
                        self.set_d(0, pu);
                        self.set_d(1, pv);
                        if self.level < 0 {
                            let (u, v) = (uv[0], uv[1]);
                            self.p = [
                                u * pu[0] + root[0] + v * pv[0],
                                u * pu[1] + root[1] + v * pv[1],
                                u * pu[2] + root[2] + v * pv[2],
                            ];
                        }
                    }
                    let last = di(want as usize, want as usize);
                    for i in 2..=last {
                        self.set_d(i, [0.0; 3]);
                    }
                    self.level = want;
                }
                self.set_n(0, normal);
                let count = ((n + 1) * (n + 2) / 2) as usize;
                for i in 1..count {
                    self.set_n(i, [0.0; 3]);
                }
                self.nlevel = n;
                self.status = 1;
                n
            }
            KernelSurface::Cone {
                centre,
                normal: ax,
                major: m,
                ratio: 1.0,
                sine,
                cosine,
                scale,
                reverse_u,
            } => {
                let r = self.cone_normals(n, uv, centre, ax, m, sine, cosine, scale, reverse_u);
                self.nlevel = r;
                if self.level < r {
                    self.level = r;
                }
                r
            }
            KernelSurface::Sphere {
                centre,
                radius,
                uv_oridir,
                pole_dir,
                reverse_v,
            } => {
                let r = self.sphere_normals(n, uv, centre, radius, uv_oridir, pole_dir, reverse_v);
                self.nlevel = r;
                if self.level < r {
                    self.level = r;
                }
                r
            }
            _ => self.generic_normals(n),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn sphere_normals(
        &mut self,
        n: i32,
        uv: [f64; 2],
        c: V,
        radius: f64,
        o: V,
        z: V,
        rev: bool,
    ) -> i32 {
        let mut w = [
            o[2] * z[1] - o[1] * z[2],
            o[0] * z[2] - o[2] * z[0],
            o[1] * z[0] - o[0] * z[1],
        ];
        if rev {
            w = [-w[0], -w[1], -w[2]];
        }
        let (mut su, mut cu) = (cw_math::libm::sin(uv[0]), cw_math::libm::cos(uv[0]));
        let (sv, cv) = (cw_math::libm::sin(uv[1]), cw_math::libm::cos(uv[1]));
        if radius < 0.0 {
            su = -su;
            cu = -cu;
        }
        let ex = w[0] * sv + o[0] * cv;
        let ey = w[1] * sv + o[1] * cv;
        let ez = o[2] * cv + w[2] * sv;
        let (cx, cy, cz) = (cu * ex, ey * cu, ez * cu);
        if self.nlevel < 0 {
            self.set_n(0, [su * z[0] + cx, su * z[1] + cy, su * z[2] + cz]);
        }
        if self.level < 0 {
            let nn = self.n[0];
            self.p = [
                radius * nn[0] + c[0],
                radius * nn[1] + c[1],
                radius * nn[2] + c[2],
            ];
        }
        let dx = w[0] * cv - sv * o[0];
        let dy = w[1] * cv - sv * o[1];
        let dz = w[2] * cv - sv * o[2];
        let (sx, sy, sz) = (ex * su, ey * su, ez * su);
        if self.nlevel < 1 {
            self.set_n(1, [cu * z[0] - sx, cu * z[1] - sy, cu * z[2] - sz]);
            self.set_n(2, [dx * cu, dy * cu, dz * cu]);
        }
        if self.level < 1 {
            let (a, b) = (self.n[1], self.n[2]);
            self.set_d(0, [radius * a[0], radius * a[1], radius * a[2]]);
            self.set_d(1, [radius * b[0], radius * b[1], radius * b[2]]);
        }
        if self.status == 0 {
            self.status = if is_zero(self.d[1], RESABS) { 4 } else { 1 };
        }
        // Higher orders are not needed by the callers ported so far.
        n.clamp(0, 1)
    }

    #[allow(clippy::too_many_arguments)]
    fn cone_normals(
        &mut self,
        n: i32,
        uv: [f64; 2],
        c: V,
        ax: V,
        m: V,
        sine0: f64,
        cosine0: f64,
        scale0: f64,
        rev: bool,
    ) -> i32 {
        let (sv, cv) = (cw_math::libm::sin(uv[1]), cw_math::libm::cos(uv[1]));
        let w = [
            ax[1] * m[2] - ax[2] * m[1],
            ax[2] * m[0] - ax[0] * m[2],
            ax[0] * m[1] - m[0] * ax[1],
        ];
        let mut l = len(m);
        if sine0.abs() < RESNOR {
            // The cylinder's normals are not needed by the callers ported so far.
            return -1;
        }
        let k = scale0 / l;
        let (mut s, mut co, mut scale) = (sine0, cosine0, scale0);
        if co < 0.0 {
            co = -co;
            l = -l;
            s = -s;
        }
        if rev {
            scale = -scale;
            s = -s;
        }
        let rx = m[0] * cv + w[0] * sv;
        let ry = m[1] * cv + w[1] * sv;
        let rz = m[2] * cv + w[2] * sv;
        let tx = w[0] * cv + m[0] * -sv;
        let ty = m[1] * -sv + w[1] * cv;
        let tz = m[2] * -sv + w[2] * cv;
        let mut rc = co / l;
        let f = s * uv[0] * k + 1.0;
        let big = l * f;
        self.status = if big.abs() > RESABS { 1 } else { 4 };
        let q = if 0.0 <= f || self.status != 1 {
            sine0
        } else {
            rc = -rc;
            -sine0
        };
        if self.level < 0 {
            let h = scale * uv[0] * co;
            self.p = [
                rx * f + c[0] + h * ax[0],
                ry * f + c[1] + h * ax[1],
                rz * f + c[2] + h * ax[2],
            ];
        }
        if self.nlevel < 0 {
            self.set_n(
                0,
                [
                    rx * rc - q * ax[0],
                    ry * rc - q * ax[1],
                    rz * rc - q * ax[2],
                ],
            );
        }
        if n < 1 {
            return 0;
        }
        if self.level < 1 {
            let a = co * scale;
            let b = s * k;
            self.set_d(
                0,
                [rx * b + a * ax[0], a * ax[1] + ry * b, a * ax[2] + rz * b],
            );
            self.set_d(1, [tx * f, ty * f, tz * f]);
        }
        if self.nlevel < 1 {
            self.set_n(1, [0.0; 3]);
            self.set_n(2, [tx * rc, ty * rc, tz * rc]);
        }
        1
    }

    /// The normal from the derivatives (the torus, the elliptical cone and the spline).
    fn generic_normals(&mut self, n: i32) -> i32 {
        let mut n0: Option<V> = None;
        let bs = self.bs;
        if (n == 0 || self.nlevel < 0)
            && !bs.surf.parametric()
            && !matches!(bs.surf, KernelSurface::Cone { .. })
            && bs.degenerate_boundaries() == 0
        {
            let Some(p) = self.point() else {
                return -1;
            };
            let v = bs.surf.point_normal(p);
            n0 = Some(v);
            if n == 0 {
                self.set_n(0, v);
                if !is_zero(v, RESABS) {
                    self.status = 1;
                    self.nlevel = 0;
                    return 0;
                }
            }
        }
        let want = n + 1;
        let have = if self.level < want {
            self.get_data(want)
        } else {
            want
        };
        if have < 1 {
            self.set_n(0, [0.0; 3]);
            return -1;
        }
        let d = &self.d;
        let (pu, pv) = (d[0], d[1]);
        let cx = pv[2] * pu[1] - pv[1] * pu[2];
        let cy = pv[0] * pu[2] - pv[2] * pu[0];
        let cz = pv[1] * pu[0] - pv[0] * pu[1];
        let mut l = len([cx, cy, cz]);
        if l <= bs.typical * 1e-9 {
            // Singular points take their normals from the boundary; not ported yet.
            self.set_n(0, [0.0; 3]);
            return -1;
        }
        self.status = 1;
        if bs.surf.left_handed_uv() {
            l = -l;
        }
        if self.nlevel < 0 {
            self.set_n(0, [cx / l, cy / l, cz / l]);
            self.nlevel = 0;
        }
        if let Some(v) = n0
            && !is_zero(v, RESABS)
        {
            self.set_n(0, v);
        }
        if n == 0 {
            return 0;
        }
        if have > 1 {
            let d = &self.d;
            let (puu, puv, pvv) = (d[2], d[3], d[4]);
            let cu = [
                (pv[2] * puu[1] - puu[2] * pv[1]) + (puv[2] * pu[1] - puv[1] * pu[2]),
                (puu[2] * pv[0] - pv[2] * puu[0]) + (puv[0] * pu[2] - puv[2] * pu[0]),
                (puu[0] * pv[1] - pv[0] * puu[1]) + (puv[1] * pu[0] - puv[0] * pu[1]),
            ];
            let cv = [
                (pv[2] * puv[1] - pv[1] * puv[2]) + (pvv[2] * pu[1] - pvv[1] * pu[2]),
                (pv[0] * puv[2] - pv[2] * puv[0]) + (pvv[0] * pu[2] - pvv[2] * pu[0]),
                (pv[1] * puv[0] - pv[0] * puv[1]) + (pvv[1] * pu[0] - pvv[0] * pu[1]),
            ];
            let nn = self.n[0];
            let ku = cu[0] * nn[0] + cu[1] * nn[1] + cu[2] * nn[2];
            let kv = cv[0] * nn[0] + nn[1] * cv[1] + nn[2] * cv[2];
            if self.nlevel < 1 {
                self.set_n(
                    1,
                    [
                        (cu[0] - ku * nn[0]) / l,
                        (cu[1] - ku * nn[1]) / l,
                        (cu[2] - ku * nn[2]) / l,
                    ],
                );
                self.set_n(
                    2,
                    [
                        (cv[0] - kv * nn[0]) / l,
                        (cv[1] - kv * nn[1]) / l,
                        (cv[2] - kv * nn[2]) / l,
                    ],
                );
                self.nlevel = 1;
            }
            return 1;
        }
        self.nlevel
    }

    fn ensure_normals(&mut self, n: i32) -> Option<()> {
        if self.nlevel < n && self.get_normals(n) < n {
            return None;
        }
        Some(())
    }

    /// The kernel's orthonormal frame at the point for the relaxation: the unit tangent `A`
    /// along `u` (along the first non-vanishing mixed derivative at a singular point), the
    /// unit `D = N × A`, and their derivatives along `u` (`B`, `E`) and `v` (`C`, `F`).
    pub(crate) fn uv_vecs(&mut self) -> Option<[V; 6]> {
        if self.level < 2 && self.get_data(2) < 2 {
            return None;
        }
        let d = self.d.clone();
        let l = len(d[0]);
        let (a, b, w, s);
        if RESNOR < l {
            let pu = d[0];
            a = [pu[0] / l, pu[1] / l, pu[2] / l];
            let puu = d[2];
            let dot = puu[1] * a[1] + puu[0] * a[0] + puu[2] * a[2];
            b = [
                (puu[0] - a[0] * dot) / l,
                (puu[1] - a[1] * dot) / l,
                (puu[2] - a[2] * dot) / l,
            ];
            w = d[3];
            s = l;
        } else {
            // At a singular point the frame comes from the mixed derivatives, oriented by the
            // boundary the point lies on; not ported yet.
            return None;
        }
        let dot = w[0] * a[0] + w[1] * a[1] + w[2] * a[2];
        let c = [
            (w[0] - a[0] * dot) / s,
            (w[1] - a[1] * dot) / s,
            (w[2] - a[2] * dot) / s,
        ];
        self.ensure_normals(1)?;
        let nn = self.n[0];
        let dp = [
            nn[1] * a[2] - nn[2] * a[1],
            nn[2] * a[0] - nn[0] * a[2],
            nn[0] * a[1] - nn[1] * a[0],
        ];
        let dl = len(dp);
        if dl.abs() <= RESNOR {
            return None;
        }
        let dd = [dp[0] / dl, dp[1] / dl, dp[2] / dl];
        let (nu, nv) = (self.n[1], self.n[2]);
        let e = [
            (nn[1] * b[2] - nn[2] * b[1]) + (a[2] * nu[1] - a[1] * nu[2]),
            (b[0] * nn[2] - nn[0] * b[2]) + (a[0] * nu[2] - a[2] * nu[0]),
            (nn[0] * b[1] - b[0] * nn[1]) + (a[1] * nu[0] - a[0] * nu[1]),
        ];
        let f = [
            (a[2] * nv[1] - a[1] * nv[2]) + (nn[1] * c[2] - nn[2] * c[1]),
            (a[0] * nv[2] - a[2] * nv[0]) + (c[0] * nn[2] - nn[0] * c[2]),
            (a[1] * nv[0] - a[0] * nv[1]) + (nn[0] * c[1] - c[0] * nn[1]),
        ];
        Some([a, b, c, dd, e, f])
    }

    /// The lengths of the parameter ranges, from the box where a range is unbounded, 1 where
    /// one is too short.
    fn uv_range_length(&self) -> (f64, f64) {
        let mut lu = self.bs.surf.param_range_u().length();
        let mut lv = self.bs.surf.param_range_v().length();
        if lu < 0.0 {
            lu = self.bs.u.length();
        }
        if lv < 0.0 {
            lv = self.bs.v.length();
        }
        if lu < 1e-11 {
            lu = 1.0;
        }
        if lv < 1e-11 {
            lv = 1.0;
        }
        (lu, lv)
    }

    /// The kernel's Newton relaxation of the point towards the foot of the perpendicular from
    /// `pos`; `keep_side` halves steps that would flip the normal. Returns whether `pos` ends
    /// within the absolute tolerance of the surface normal line.
    #[allow(clippy::while_let_loop)]
    pub(crate) fn relax(&mut self, pos: V, keep_side: bool) -> bool {
        let (lu, lv) = self.uv_range_length();
        let (mut lim_u, mut lim_v) = (lu * 0.1, lv * 0.1);
        let (cap_u, cap_v) = (lu * 20.0, lv * 20.0);
        let Some(mut uv0) = self.uv else {
            return false;
        };
        let tol = RESNOR;
        let mut iter = 0;
        let mut nprev = [0.0; 3];
        let (mut su, mut sv) = (LARGE_VALUE, LARGE_VALUE);
        let mut prev_d2 = LARGE_VALUE;
        let resabs2 = RESABS * RESABS;
        loop {
            let Some([a, b, c, dd, e, f]) = self.uv_vecs() else {
                break;
            };
            let Some(p) = self.point() else {
                return false;
            };
            let dx = pos[0] - p[0];
            let dy = pos[1] - p[1];
            let dz = pos[2] - p[2];
            let du0 = a[1] * dy + a[0] * dx + a[2] * dz;
            let dv0 = dd[1] * dy + dd[0] * dx + dd[2] * dz;
            let d2 = dv0 * dv0 + du0 * du0;
            let terminate = |s: &mut Self, iter: i32, uv0: [f64; 2]| {
                if iter > 99 {
                    s.overwrite(Some(uv0), 99, 99);
                }
                d2 < resabs2
            };
            if d2 == 0.0 {
                return terminate(self, iter, uv0);
            }
            if iter > 0 && su.abs() <= (tol * lu).abs() && sv.abs() <= (tol * lv).abs() {
                if prev_d2 < d2 {
                    let cur = self.uv.unwrap_or(uv0);
                    self.overwrite(Some([cur[0] - su, cur[1] - sv]), 99, 99);
                }
                return terminate(self, iter, uv0);
            }
            if iter >= 1 && prev_d2 < d2 {
                let r = prev_d2 / (prev_d2 + d2);
                let k = if 0.1 <= r { r } else { 0.1 };
                su *= k;
                sv *= k;
                self.overwrite(Some([uv0[0] + su, uv0[1] + sv]), 99, 99);
                iter += 1;
                if iter > 99 {
                    self.overwrite(Some(uv0), 99, 99);
                    return d2 < resabs2;
                }
                continue;
            }
            if keep_side && iter > 0 {
                if self.ensure_normals(0).is_none() {
                    return false;
                }
                let nn = self.n[0];
                if nprev[1] * nn[1] + nprev[0] * nn[0] + nprev[2] * nn[2] < 0.0 {
                    su *= 0.5;
                    sv *= 0.5;
                    self.overwrite(Some([su + uv0[0], sv + uv0[1]]), 99, 99);
                    iter += 1;
                    if iter > 99 {
                        self.overwrite(Some(uv0), 99, 99);
                        return d2 < resabs2;
                    }
                    continue;
                }
            }
            let cur = self.uv.unwrap_or(uv0);
            if keep_side {
                if self.ensure_normals(0).is_none() {
                    return false;
                }
                nprev = self.n[0];
            }
            let (pu, pv) = (self.d[0], self.d[1]);
            let a11 =
                (b[1] * dy + b[0] * dx + b[2] * dz) - (a[0] * pu[0] + a[1] * pu[1] + a[2] * pu[2]);
            let a12 =
                (c[1] * dy + c[0] * dx + c[2] * dz) - (pv[0] * a[0] + pv[1] * a[1] + pv[2] * a[2]);
            let a21 = (e[1] * dy + e[0] * dx + e[2] * dz)
                - (dd[0] * pu[0] + dd[1] * pu[1] + dd[2] * pu[2]);
            let a22 = (f[1] * dy + f[0] * dx + f[2] * dz)
                - (pv[0] * dd[0] + pv[1] * dd[1] + pv[2] * dd[2]);
            let det = a22 * a11 - a21 * a12;
            let nu = a12 * dv0 - a22 * du0;
            let nv = a21 * du0 - a11 * dv0;
            let lu2 = pu[0] * pu[0] + pu[1] * pu[1] + pu[2] * pu[2];
            let lv2 = pv[0] * pv[0] + pv[1] * pv[1] + pv[2] * pv[2];
            let dsq = dy * dy + dx * dx + dz * dz;
            // The step, or `None` to stop.
            let scale = |x: f64, y: f64, lim_u: f64, lim_v: f64| -> Option<(f64, f64)> {
                if x == 0.0 && y == 0.0 {
                    return None;
                }
                let g = if x.abs() * lim_v <= y.abs() * lim_u {
                    lim_v / y
                } else {
                    lim_u / x
                };
                let g = g.abs() * if 0.0 <= det { 1.0 } else { -1.0 };
                Some((x * g, y * g))
            };
            let step: Option<(f64, f64)> = if lv2 * 0.0001 * 0.0001 <= lu2 || SMALL_OFFSET_SQ <= dsq
            {
                if lu2 * 0.0001 * 0.0001 <= lv2 || SMALL_OFFSET_SQ <= dsq {
                    let adet = det.abs();
                    if adet <= tol * tol || adet * lim_u <= nu.abs() || adet * lim_v <= nv.abs() {
                        let (b11, b12) = (tol < a11.abs(), tol < a12.abs());
                        let (b21, b22) = (tol < a21.abs(), tol < a22.abs());
                        if b11 || b12 {
                            if b21 {
                                if b22 || b12 {
                                    scale(nu, nv, lim_u, lim_v)
                                } else {
                                    let mut x = if a11 == 0.0 { 0.0 } else { -du0 / a11 };
                                    let y = if a21 == 0.0 { 0.0 } else { -dv0 / a21 };
                                    if x != -y {
                                        x = (x + y) * 0.5;
                                    }
                                    if (a11 == 0.0 && a21 == 0.0) || lim_u < x.abs() {
                                        Some((if 0.0 <= x { lim_u } else { -lim_u }, 0.0))
                                    } else {
                                        Some((x, 0.0))
                                    }
                                }
                            } else if b22 {
                                if b11 {
                                    scale(nu, nv, lim_u, lim_v)
                                } else {
                                    let mut x = if a12 == 0.0 { 0.0 } else { -du0 / a12 };
                                    let y = if a22 == 0.0 { 0.0 } else { -dv0 / a22 };
                                    if x != -y {
                                        x = (x + y) * 0.5;
                                    }
                                    if (a12 == 0.0 && a22 == 0.0) || lim_v < x.abs() {
                                        Some((0.0, if 0.0 <= x { lim_v } else { -lim_v }))
                                    } else {
                                        Some((0.0, x))
                                    }
                                }
                            } else {
                                let x = if b11 { -du0 / a11 } else { 0.0 };
                                let y = if b12 { -du0 / a12 } else { 0.0 };
                                if (x == 0.0 && y == 0.0) || lim_u < x.abs() || lim_v < y.abs() {
                                    scale(x, y, lim_u, lim_v)
                                } else {
                                    Some((x, y))
                                }
                            }
                        } else {
                            let x = if b21 { -dv0 / a21 } else { 0.0 };
                            let y = if b22 { -dv0 / a22 } else { 0.0 };
                            if (x == 0.0 && y == 0.0) || lim_u < x.abs() || lim_v < y.abs() {
                                scale(x, y, lim_u, lim_v)
                            } else {
                                Some((x, y))
                            }
                        }
                    } else {
                        Some((nu / det, nv / det))
                    }
                } else {
                    let x = if a11.abs() <= tol { 0.0 } else { -du0 / a11 };
                    if x == 0.0 {
                        None
                    } else if lim_u < x.abs() {
                        scale(x, 0.0, lim_u, lim_v)
                    } else {
                        Some((x, 0.0))
                    }
                }
            } else if tol < a22.abs() {
                let y = -dv0 / a22;
                if y != 0.0 && y.abs() <= lim_v {
                    Some((0.0, y))
                } else {
                    scale(0.0, y, lim_u, lim_v)
                }
            } else {
                None
            };
            let Some((x, y)) = step else {
                uv0 = cur;
                return terminate(self, iter, uv0);
            };
            su = x;
            sv = y;
            if su.abs() <= cap_u && sv.abs() <= cap_v {
                lim_u *= 1.5;
                lim_v *= 1.5;
                uv0 = cur;
                prev_d2 = d2;
                self.overwrite(Some([su + cur[0], sv + cur[1]]), 99, 99);
                iter += 1;
                if iter > 99 {
                    self.overwrite(Some(uv0), 99, 99);
                    return d2 < resabs2;
                }
                continue;
            }
            uv0 = cur;
            return terminate(self, iter, uv0);
        }
        if self.ensure_normals(0).is_none() {
            return false;
        }
        let Some(p) = self.point() else {
            return false;
        };
        let nn = self.n[0];
        let (dx, dy, dz) = (pos[0] - p[0], pos[1] - p[1], pos[2] - p[2]);
        let x = nn[2] * dy - nn[1] * dz;
        let y = nn[0] * dz - nn[2] * dx;
        let z = nn[1] * dx - nn[0] * dy;
        y * y + x * x + z * z < resabs2
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface::{Surface, Torus};
    use cw_math::{Point3, Vector3};

    #[test]
    fn relaxation_finds_the_foot_on_a_torus() {
        let s = Surface::Torus(
            Torus::create(
                Point3::new(1.0, -2.0, 0.5),
                Vector3::new(0.0, 0.6, 0.8),
                5.0,
                1.5,
            )
            .unwrap(),
        );
        let k = KernelSurface::from_surface(&s);
        let bs = BoundedSurface::new(
            k.clone(),
            Interval::new(-std::f64::consts::PI, std::f64::consts::PI),
            Interval::new(-std::f64::consts::PI, std::f64::consts::PI),
            0,
        );
        let target = [0.4, 1.1];
        let (e, _) = k.evaluate(target, 0).unwrap();
        let nrm = k.point_normal(e.point);
        let pos = [
            e.point[0] + 0.2 * nrm[0],
            e.point[1] + 0.2 * nrm[1],
            e.point[2] + 0.2 * nrm[2],
        ];
        let mut sv = Svec::new(&bs, Some([0.3, 1.0]), 99, 99);
        assert!(sv.relax(pos, false));
        let uv = sv.uv.unwrap();
        assert!(
            (uv[0] - target[0]).abs() < 1e-9 && (uv[1] - target[1]).abs() < 1e-9,
            "{uv:?}"
        );
    }
}
