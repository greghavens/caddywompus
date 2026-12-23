//! The cyclide laws: CYCLIDE (a Dupin cyclide over two angles), CYCLIDE_PERP (the angles of
//! the point of a cyclide nearest a position) and DCYCLIDE (a derivative of the cyclide).
//!
//! Their arguments are constants: `a`, `b` and `d`, with `c = sqrt(a² - b²)`, read by
//! evaluating each argument at 0 as the kernel's constructors do.

use crate::eval::{PAST_INPUTS, eval1, hard};
use crate::law::Law;
use crate::problem::{Problems, Result, truncate};
use crate::roots::quartic;

/// The resabs the cyclide laws compare against.
const RESABS: f64 = 1e-6;

const PI: f64 = std::f64::consts::PI;
const TWO_PI: f64 = std::f64::consts::TAU;

/// A cyclide's constants.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Cyc {
    pub(crate) a: f64,
    pub(crate) b: f64,
    pub(crate) c: f64,
    pub(crate) d: f64,
}

impl Cyc {
    fn new(a: f64, b: f64, d: f64) -> Self {
        Self {
            a,
            b,
            c: (a * a - b * b).sqrt(),
            d,
        }
    }

    /// The constants of a cyclide law's first three arguments.
    pub(crate) fn of(p: &mut dyn Problems, subs: &[Option<Law>]) -> Result<Self> {
        let mut value = |i: usize| -> Result<f64> {
            eval1(
                p,
                subs.get(i).and_then(Option::as_ref).ok_or(PAST_INPUTS)?,
                0.0,
            )
        };
        Ok(Self::new(value(0)?, value(1)?, value(2)?))
    }

    /// The cyclide's point at the angles `(u, v)`.
    pub(crate) fn point(&self, x: &[f64]) -> Result<[f64; 3]> {
        let (a, b, c, d) = (self.a, self.b, self.c, self.d);
        let u = *x.first().ok_or(PAST_INPUTS)?;
        let v = *x.get(1).ok_or(PAST_INPUTS)?;
        let cv = v.cos();
        let cu = u.cos();
        let w = 1.0 / (a - cu * b * cv);
        Ok([
            ((b - cu * a * cv) * d + c * c * cu) * w,
            u.sin() * c * (a - cv * d) * w,
            v.sin() * c * (cu * b - d) * w,
        ])
    }

    /// Whether `p` lies on the cyclide, within resabs of its implicit equation.
    fn holds(&self, p: &[f64; 3]) -> bool {
        let (a, b, c, d) = (self.a, self.b, self.c, self.d);
        let c2 = c * c;
        let t = p[0] * a - d * b;
        let s = (c2 - d * d) + p[0] * p[0] + p[1] * p[1] + p[2] * p[2];
        let f = s * s - (c2 * p[1] * p[1] + t * t) * 4.0;
        f.abs() < RESABS
    }

    /// The offset `m` of the cyclide through `p` of the family of this one: the real root of
    /// the family's quartic nearest `d`.
    fn offset_through(&self, p: &[f64; 3]) -> Result<f64> {
        let (a, b, c, d) = (self.a, self.b, self.c, self.d);
        let s = p[0] * p[0] + p[1] * p[1] + p[2] * p[2] + c * c;
        let r = quartic(
            (s * s - a * 4.0 * a * p[0] * p[0]) - c * 4.0 * c * p[1] * p[1],
            b * a * 8.0 * p[0],
            s * -2.0 - b * 4.0 * b,
            0.0,
            1.0,
        )?;
        let real = |z: (f64, f64)| z.1.abs() < RESABS;
        let mut idx = -1;
        let mut best = -1.0;
        let mut m = d;
        if real(r[0]) {
            m = r[0].0;
            idx = 0;
            best = (m - d).abs();
        }
        for (k, z) in r.iter().enumerate().take(3).skip(1) {
            if real(*z) && (idx == -1 || (z.0 - d).abs() < best) {
                m = z.0;
                idx = k as i32;
                best = (m - d).abs();
            }
        }
        if !real(r[3]) || (idx != -1 && best <= (r[3].0 - d).abs()) {
            if idx == -1 {
                return Err(hard(96000));
            }
            return Ok(m);
        }
        Ok(r[3].0)
    }
}

fn dist2(p: [f64; 3], x: &[f64; 3]) -> f64 {
    (p[0] - x[0]) * (p[0] - x[0])
        + 0.0
        + (p[1] - x[1]) * (p[1] - x[1])
        + (p[2] - x[2]) * (p[2] - x[2])
}

/// CYCLIDE_PERP: the angles of the point of the cyclide nearest `x`. With more than three
/// arguments the point is taken on the law's own cyclide, else on the cyclide of its family
/// through `x`.
pub(crate) fn perp(k: &Cyc, own: bool, x: &[f64]) -> Result<[f64; 2]> {
    let p = [
        *x.first().ok_or(PAST_INPUTS)?,
        *x.get(1).ok_or(PAST_INPUTS)?,
        *x.get(2).ok_or(PAST_INPUTS)?,
    ];
    let (m, cyc) = if own || k.holds(&p) {
        (k.d, *k)
    } else {
        let m = k.offset_through(&p)?;
        (m, Cyc::new(k.a, k.b, m))
    };
    let t1 = p[0] * k.a - m * k.b;
    let (u, u2) = if RESABS <= t1.abs() {
        let mut u = ((p[1] * k.c) / t1).atan();
        let u2 = u + PI;
        if u < 0.0 {
            u += TWO_PI;
        }
        (u, u2)
    } else {
        (TWO_PI, 9.42477796076938)
    };
    let t2 = k.b * p[0] - m * k.a;
    let (v, v2) = if RESABS <= t2.abs() {
        let s = (k.c * p[2]) / t2;
        if s <= 1.0 {
            let val = if -1.0 <= s {
                s.asin()
            } else {
                -std::f64::consts::FRAC_PI_2
            };
            let v2 = if -1.0 <= s {
                PI - val
            } else {
                4.71238898038469
            };
            if -1.0 <= s && 0.0 <= val {
                (val, v2)
            } else {
                (val + TWO_PI, v2)
            }
        } else {
            (std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2)
        }
    } else {
        (0.0, PI)
    };
    let mut out = [u, v];
    let mut e = dist2(cyc.point(&out)?, &p);
    if RESABS <= e {
        let mut best = out;
        out[1] = v2;
        let e2 = dist2(cyc.point(&out)?, &p);
        if RESABS <= e2 {
            if e2 < e {
                best = out;
                e = e2;
            }
            out[0] = u2;
            let e3 = dist2(cyc.point(&out)?, &p);
            if RESABS <= e3 {
                if e3 < e {
                    best = out;
                    e = e3;
                }
                out[1] = v;
                let e4 = dist2(cyc.point(&out)?, &p);
                if RESABS <= e4 {
                    if !own {
                        return Err(hard(96000));
                    }
                    if e < e4 {
                        out = best;
                    }
                }
            }
        }
    }
    Ok(out)
}

/// DCYCLIDE's orders: its fourth and fifth arguments at 0, truncated.
pub(crate) fn orders(p: &mut dyn Problems, subs: &[Option<Law>]) -> Result<(i32, i32)> {
    let mut value = |i: usize| -> Result<f64> {
        eval1(
            p,
            subs.get(i).and_then(Option::as_ref).ok_or(PAST_INPUTS)?,
            0.0,
        )
    };
    Ok((truncate(value(3)?), truncate(value(4)?)))
}

/// DCYCLIDE: a derivative of the cyclide, by the orders `n1` (along u) and `n2` (along v).
#[allow(
    unused_parens,
    unused_assignments,
    unused_mut,
    non_snake_case,
    clippy::all
)]
pub(crate) fn dcyclide(k: &Cyc, n1_: i32, n2_: i32, x: &[f64]) -> Result<[f64; 3]> {
    let (a_, b_, c_, d_) = (k.a, k.b, k.c, k.d);
    let (a2_, b2_, c2_) = (k.a * k.a, k.b * k.b, k.a * k.a - k.b * k.b);
    let mut out = [0.0f64; 3];
    let mut plVar1: f64 = 0.0;
    let mut dVar10: f64 = 0.0;
    let mut dVar11: f64 = 0.0;
    let mut dVar12: f64 = 0.0;
    let mut dVar13: f64 = 0.0;
    let mut dVar14: f64 = 0.0;
    let mut dVar15: f64 = 0.0;
    let mut dVar16: f64 = 0.0;
    let mut dVar17: f64 = 0.0;
    let mut dVar18: f64 = 0.0;
    let mut dVar19: f64 = 0.0;
    let mut dVar2: f64 = 0.0;
    let mut dVar20: f64 = 0.0;
    let mut dVar21: f64 = 0.0;
    let mut dVar22: f64 = 0.0;
    let mut dVar23: f64 = 0.0;
    let mut dVar24: f64 = 0.0;
    let mut dVar25: f64 = 0.0;
    let mut dVar26: f64 = 0.0;
    let mut dVar3: f64 = 0.0;
    let mut dVar5: f64 = 0.0;
    let mut dVar6: f64 = 0.0;
    let mut dVar8: f64 = 0.0;
    let mut dVar9: f64 = 0.0;

    let _ = x.get(1).ok_or(PAST_INPUTS)?;
    dVar8 = x[1].sin();
    dVar9 = x[0].sin();
    dVar10 = x[1].cos();
    dVar6 = dVar10 * dVar10;
    dVar11 = x[0].cos();
    let iVar4 = n1_;
    let iVar7 = n2_.wrapping_add(iVar4);
    dVar5 = dVar11 * dVar11;
    if (iVar7 == 1) {
        plVar1 = a_;
        dVar14 = a2_;
        dVar2 = b_;
        dVar19 = b2_;
        dVar17 = d_;
        dVar3 = c2_;
        dVar25 =
            1.0 / ((dVar14 - (plVar1 + plVar1) * dVar2 * dVar11 * dVar10) + dVar19 * dVar5 * dVar6);
        dVar14 = dVar17 * dVar14;
        if (iVar4 == 1) {
            out[0] =
                ((dVar14 * dVar10 - dVar3 * plVar1) - dVar19 * dVar10 * dVar17) * dVar9 * dVar25;
            plVar1 = a_;
            dVar5 = b_;
            dVar14 = d_;
            out[1] = (((dVar11 * a2_ - plVar1 * dVar5 * dVar10)
                - plVar1 * dVar14 * dVar11 * dVar10)
                + dVar14 * dVar6 * dVar5)
                * c_
                * dVar25;
            out[2] = (a_ - dVar10 * d_) * -c_ * dVar8 * b_ * dVar9 * dVar25;
        } else {
            out[0] =
                ((dVar14 - dVar17 * dVar19) - dVar3 * dVar2 * dVar11) * dVar11 * dVar8 * dVar25;
            out[1] = -c_ * dVar9 * dVar8 * a_ * (dVar11 * b_ - d_) * dVar25;
            dVar6 = d_;
            dVar8 = b_;
            plVar1 = a_;
            out[2] = (((dVar8 * dVar6 * dVar11 - dVar10 * dVar6 * plVar1)
                + plVar1 * dVar8 * dVar11 * dVar10)
                - dVar5 * b2_)
                * c_
                * dVar25;
        }
    } else if (iVar7 == 2) {
        dVar14 = a2_;
        dVar2 = b_;
        plVar1 = a_;
        dVar19 = b2_;
        dVar17 = dVar14 * plVar1;
        dVar3 = dVar19 * dVar2;
        dVar25 = 1.0
            / (((dVar17 - dVar14 * 3.0 * dVar2 * dVar11 * dVar10)
                + plVar1 * 3.0 * dVar19 * dVar5 * dVar6)
                - dVar5 * dVar11 * dVar3 * dVar6 * dVar10);
        if (iVar4 == 2) {
            dVar12 = d_;
            dVar13 = c2_;
            out[0] = ((((((((dVar14 * dVar12 * dVar6 * dVar2 * dVar5
                + dVar12 * dVar17 * dVar10 * dVar11)
                - (dVar12 + dVar12) * dVar14 * dVar6 * dVar2)
                - dVar14 * dVar13 * dVar11)
                - plVar1 * dVar13 * dVar2 * dVar5 * dVar10)
                + (dVar13 + dVar13) * plVar1 * dVar2 * dVar10)
                - dVar19 * dVar10 * dVar12 * dVar11 * plVar1)
                - dVar3 * dVar6 * dVar12 * dVar5)
                + (dVar19 + dVar19) * dVar2 * dVar6 * dVar12)
                * dVar25;
            dVar14 = a2_;
            dVar2 = d_;
            plVar1 = a_;
            dVar19 = b_;
            dVar3 = b2_;
            out[1] = (((((dVar17 - dVar14 * dVar2 * dVar10) + dVar14 * dVar19 * dVar11 * dVar10)
                - (plVar1 + plVar1) * dVar3 * dVar6)
                - dVar2 * dVar6 * plVar1 * dVar19 * dVar11)
                + (dVar3 + dVar3) * dVar6 * dVar10 * dVar2)
                * -c_
                * dVar9
                * dVar25;
            dVar9 = b_;
            plVar1 = a_;
            dVar14 = d_;
            out[2] = (((((plVar1 * dVar9 * dVar5 * dVar10 + dVar11 * a2_)
                - (plVar1 + plVar1) * dVar9 * dVar10)
                - plVar1 * dVar14 * dVar11 * dVar10)
                - dVar14 * dVar6 * dVar9 * dVar5)
                + (dVar14 + dVar14) * dVar6 * dVar9)
                * -c_
                * dVar8
                * dVar9
                * dVar25;
        } else {
            dVar12 = d_;
            if (iVar4 == 1) {
                out[0] = ((((dVar2 * dVar12 * dVar11 * dVar10 * dVar14 + dVar12 * dVar17)
                    - (plVar1 + plVar1) * dVar2 * dVar11 * c2_)
                    - plVar1 * dVar12 * dVar19)
                    - dVar3 * dVar11 * dVar10 * dVar12)
                    * -dVar9
                    * dVar8
                    * dVar25;
                plVar1 = a_;
                dVar14 = d_;
                dVar2 = b_;
                out[1] = ((((-dVar14 * plVar1 * dVar11 - dVar2 * plVar1)
                    + (plVar1 + plVar1) * dVar2 * dVar5
                    + (dVar14 + dVar14) * dVar10 * dVar2)
                    - dVar2 * dVar5 * dVar10 * dVar14)
                    - dVar11 * b2_ * dVar10)
                    * -c_
                    * dVar8
                    * plVar1
                    * dVar25;
                plVar1 = a_;
                dVar5 = b_;
                dVar8 = d_;
                out[2] = ((((dVar10 * a2_ - (dVar5 + dVar5) * plVar1 * dVar11)
                    + plVar1 * dVar5 * dVar11 * dVar6
                    + plVar1 * dVar8)
                    - (plVar1 + plVar1) * dVar8 * dVar6)
                    + dVar5 * dVar11 * dVar10 * dVar8)
                    * -c_
                    * dVar5
                    * dVar9
                    * dVar25;
            } else {
                dVar13 = c2_;
                out[0] = ((((((((dVar14 * dVar12 * dVar2 * dVar11 * dVar6
                    + dVar12 * dVar17 * dVar10)
                    - dVar14 * (dVar12 + dVar12) * dVar11 * dVar2)
                    - dVar19 * dVar12 * dVar10 * plVar1)
                    - dVar3 * dVar12 * dVar11 * dVar6)
                    + (dVar12 + dVar12) * dVar3 * dVar11)
                    - dVar2 * dVar13 * dVar11 * dVar10 * plVar1)
                    - dVar19 * dVar13 * dVar5 * dVar6)
                    + (dVar19 + dVar19) * dVar13 * dVar5)
                    * dVar11
                    * dVar25;
                dVar14 = d_;
                plVar1 = a_;
                dVar2 = b_;
                dVar19 = b2_;
                out[1] = (((((plVar1 * dVar2 * dVar11 * dVar10 + dVar19 * dVar5 * dVar6)
                    - (dVar19 + dVar19) * dVar5)
                    - dVar14 * dVar10 * plVar1)
                    - dVar14 * dVar2 * dVar11 * dVar6)
                    + (dVar14 + dVar14) * dVar2 * dVar11)
                    * -c_
                    * dVar9
                    * plVar1
                    * dVar25;
                dVar6 = d_;
                dVar9 = a2_;
                dVar14 = b_;
                dVar2 = b2_;
                plVar1 = a_;
                out[2] = (((((dVar9 * dVar11 * dVar14 - dVar9 * dVar6)
                    + dVar2 * dVar5 * plVar1 * dVar10)
                    - plVar1 * dVar6 * dVar14 * dVar11 * dVar10)
                    + (dVar2 + dVar2) * dVar5 * dVar6)
                    - (dVar3 + dVar3) * dVar5 * dVar11)
                    * -c_
                    * dVar8
                    * dVar25;
            }
        }
    } else if (iVar7 == 3) {
        dVar14 = a2_;
        plVar1 = a_;
        dVar2 = b2_;
        dVar12 = dVar14 * plVar1;
        dVar20 = dVar5 * dVar11;
        dVar19 = b_;
        dVar3 = dVar2 * dVar19;
        dVar21 = dVar20 * dVar11;
        dVar23 = dVar6 * dVar10;
        dVar26 = dVar3 * dVar19;
        dVar22 = dVar23 * dVar10;
        dVar15 = dVar14 * 6.0 * dVar2;
        dVar25 = dVar12 * plVar1;
        dVar17 = plVar1 * 4.0;
        dVar13 = 1.0
            / ((((dVar25 - dVar19 * 4.0 * dVar11 * dVar10 * dVar12) + dVar15 * dVar5 * dVar6)
                - dVar17 * dVar3 * dVar20 * dVar23)
                + dVar21 * dVar26 * dVar22);
        if (iVar4 == 0) {
            dVar19 = d_;
            dVar15 = c2_;
            dVar16 = a2_ * dVar19 * dVar2;
            dVar22 = dVar3 * 6.0 * dVar20;
            out[0] = ((((((((((dVar19 * 4.0 * b_ * dVar11 * dVar10 * dVar12
                + dVar19 * dVar25)
                - dVar14 * 6.0 * dVar5 * dVar2 * dVar19)
                - b_ * dVar14 * dVar11 * dVar15)
                + dVar16 * dVar5 * dVar6)
                - dVar16)
                - dVar2 * dVar17 * dVar5 * dVar15 * dVar10)
                - dVar17 * dVar19 * dVar3 * dVar11 * dVar10)
                + dVar5 * 6.0 * dVar26 * dVar19
                + dVar20 * 6.0 * dVar3 * dVar15)
                - dVar3 * dVar20 * dVar15 * dVar6)
                - dVar26 * dVar19 * dVar5 * dVar6)
                * -dVar11
                * dVar8
                * dVar13;
            dVar14 = a2_;
            dVar2 = d_;
            dVar19 = b_;
            plVar1 = a_;
            dVar17 = b2_;
            out[1] = ((((((dVar14 * dVar19 * dVar11 - dVar14 * dVar2)
                - dVar2 * 4.0 * plVar1 * dVar19 * dVar11 * dVar10)
                + dVar17 * 4.0 * dVar5 * plVar1 * dVar10)
                - dVar22)
                - dVar17 * dVar2 * dVar5 * dVar6)
                + dVar17 * 6.0 * dVar5 * dVar2
                + dVar3 * dVar20 * dVar6)
                * dVar9
                * c_
                * plVar1
                * dVar8
                * dVar13;
            dVar8 = a2_;
            dVar9 = d_;
            dVar14 = b2_;
            dVar2 = b_;
            plVar1 = a_;
            dVar19 = dVar9 * 4.0;
            dVar17 = dVar19 * dVar8 * dVar2 * dVar11;
            out[2] = ((((((((((((dVar2 * dVar11 * dVar10 * dVar12
                - dVar9 * dVar12 * dVar10)
                + dVar17)
                - dVar17 * dVar6)
                - dVar14 * 4.0 * dVar5 * dVar8)
                + dVar8 * 4.0 * dVar14 * dVar5 * dVar6)
                - dVar3 * 4.0 * dVar20 * plVar1 * dVar10)
                + dVar19 * dVar14 * dVar5 * plVar1 * dVar10)
                - dVar9 * dVar23 * plVar1 * dVar14 * dVar5)
                + dVar3 * plVar1 * dVar20 * dVar23
                + dVar26 * 6.0 * dVar21)
                - dVar26 * 4.0 * dVar21 * dVar6)
                - dVar22 * dVar9)
                + dVar19 * dVar3 * dVar20 * dVar6)
                * -c_
                * dVar13;
        } else {
            dVar14 = d_;
            dVar21 = c2_;
            if (iVar4 == 1) {
                dVar19 = a2_;
                dVar16 = dVar12 * 4.0 * dVar14;
                dVar15 = b_;
                dVar22 = d_;
                dVar24 = dVar14 * dVar17 * dVar3 * dVar11;
                out[0] = (((((((((((dVar16 * dVar6 * dVar15 * dVar11
                    + dVar14 * dVar10 * dVar25)
                    - dVar15 * dVar16 * dVar11)
                    + dVar19 * dVar14 * dVar23 * dVar2 * dVar5)
                    - dVar15 * (dVar19 + dVar19) * dVar11 * dVar21 * dVar10)
                    - dVar22 * (dVar19 + dVar19) * dVar2 * dVar5 * dVar10)
                    - dVar2 * dVar19 * dVar14 * dVar10)
                    - dVar24 * dVar6)
                    + a_ * 6.0 * dVar2 * dVar5 * dVar21
                    + dVar24)
                    - dVar2 * dVar17 * dVar5 * dVar21 * dVar6)
                    - dVar22 * dVar26 * dVar23 * dVar5)
                    + (dVar22 + dVar22) * dVar26 * dVar5 * dVar10)
                    * -dVar9
                    * dVar13;
                plVar1 = a_;
                dVar14 = b2_;
                dVar21 = plVar1 * 4.0;
                dVar2 = d_;
                dVar19 = b_;
                dVar17 = a2_;
                dVar15 = dVar14 * dVar21 * dVar6;
                dVar25 = dVar19 * dVar21 * dVar2 * dVar6;
                out[1] = ((((((((((((((dVar25 - dVar25 * dVar5) - dVar15 * dVar11)
                    + dVar15 * dVar20)
                    - dVar17 * dVar19 * dVar10)
                    + (dVar17 + dVar17) * dVar19 * dVar5 * dVar10
                    + dVar2 * dVar21 * dVar19 * dVar5
                    + (dVar2 + dVar2) * dVar14 * dVar20 * dVar10)
                    - dVar17 * dVar11 * dVar2 * dVar10)
                    - dVar14 * dVar20 * dVar23 * dVar2)
                    - plVar1 * 6.0 * dVar14 * dVar20)
                    - dVar11 * 4.0 * dVar14 * dVar10 * dVar2)
                    + (dVar3 + dVar3) * dVar5 * dVar10)
                    - dVar3 * dVar23 * dVar5)
                    + (dVar14 + dVar14) * dVar2 * dVar23 * dVar11)
                    - (plVar1 + plVar1) * dVar19 * dVar2)
                    + dVar14 * dVar21 * dVar11)
                    * -c_
                    * plVar1
                    * dVar13;
                dVar14 = d_;
                dVar2 = b_;
                plVar1 = a_;
                dVar19 = a2_;
                dVar17 = b2_;
                out[2] = (((((dVar12 - dVar14 * 4.0 * dVar19 * dVar10)
                    + dVar19 * 4.0 * dVar2 * dVar11 * dVar10)
                    - plVar1 * 6.0 * dVar17 * dVar5)
                    - (dVar14 + dVar14) * dVar6 * plVar1 * dVar2 * dVar11)
                    + plVar1 * 4.0 * dVar2 * dVar11 * dVar14
                    + dVar17 * plVar1 * dVar5 * dVar6
                    + (dVar17 + dVar17) * dVar5 * dVar14 * dVar10)
                    * dVar8
                    * c_
                    * dVar2
                    * dVar9
                    * dVar13;
            } else {
                dVar16 = a2_;
                dVar24 = dVar16 * 4.0 * b_;
                if (iVar4 == 2) {
                    dVar15 = d_;
                    dVar22 = dVar15 * dVar19 * 4.0 * dVar10 * dVar12;
                    dVar18 = dVar17 * dVar3 * dVar10 * dVar15;
                    dVar19 = a2_;
                    plVar1 = a_;
                    out[0] = ((((((((((((dVar15 * dVar11 * dVar25 - dVar22)
                        + dVar22 * dVar5)
                        - dVar24 * dVar5 * c2_)
                        - dVar2 * (dVar16 + dVar16) * d_ * dVar6 * dVar11)
                        + dVar19 * dVar20 * d_ * dVar2 * dVar6
                        + b_ * (dVar16 + dVar16) * dVar21)
                        - dVar19 * dVar11 * dVar14 * dVar2)
                        - (plVar1 + plVar1) * dVar2 * dVar20 * dVar21 * dVar10)
                        + dVar18)
                        - dVar18 * dVar5)
                        + dVar2 * dVar17 * dVar11 * dVar10 * dVar21)
                        - dVar26 * dVar20 * dVar6 * dVar14)
                        + (dVar26 + dVar26) * dVar6 * dVar14 * dVar11)
                        * -dVar8
                        * dVar13;
                    dVar14 = a2_;
                    plVar1 = a_;
                    dVar2 = d_;
                    dVar19 = b2_;
                    dVar17 = b_;
                    out[1] = (((((((dVar14 * 4.0 * dVar17 * dVar11 - dVar14 * dVar2)
                        + (dVar19 + dVar19) * dVar5 * plVar1 * dVar10)
                        - dVar2 * 4.0 * plVar1 * dVar17 * dVar11 * dVar10)
                        - plVar1 * 4.0 * dVar19 * dVar10)
                        + dVar19 * 6.0 * dVar6 * dVar2)
                        - dVar19 * dVar2 * dVar5 * dVar6)
                        - (dVar3 + dVar3) * dVar6 * dVar11)
                        * dVar8
                        * c_
                        * plVar1
                        * dVar9
                        * dVar13;
                    dVar8 = a2_;
                    dVar9 = b_;
                    dVar14 = d_;
                    plVar1 = a_;
                    dVar2 = b2_;
                    dVar19 = dVar8 * dVar9 * 4.0 * dVar6;
                    dVar17 = plVar1 * dVar9 * 4.0 * dVar14 * dVar10;
                    out[2] = (((((((((((((dVar11 * dVar10 * dVar12
                        - (dVar8 + dVar8) * dVar11 * dVar14 * dVar6)
                        - dVar19)
                        + dVar19 * dVar5
                        + (dVar9 + dVar9) * dVar8)
                        - dVar8 * 4.0 * dVar9 * dVar5)
                        + dVar8 * dVar11 * dVar14)
                        - plVar1 * 4.0 * dVar14 * dVar23 * dVar9 * dVar5)
                        - plVar1 * (dVar2 + dVar2) * dVar23 * dVar11)
                        + plVar1 * dVar20 * dVar23 * dVar9 * dVar9)
                        - (plVar1 + plVar1) * dVar2 * dVar20 * dVar10)
                        - dVar17)
                        + dVar17 * dVar5
                        + dVar9 * 6.0 * plVar1 * dVar23 * dVar14
                        + dVar2 * 4.0 * plVar1 * dVar11 * dVar10)
                        - dVar14 * (dVar2 + dVar2) * dVar6 * dVar11)
                        + dVar2 * dVar20 * dVar6 * dVar14)
                        * -c_
                        * dVar9
                        * dVar13;
                } else {
                    dVar19 = c_;
                    plVar1 = a_;
                    dVar21 = d_;
                    out[0] = ((((((((((dVar14 * dVar10 * dVar25 - c2_ * dVar12)
                        + d_ * dVar12 * 4.0 * dVar6 * b_ * dVar11)
                        - dVar24 * dVar11 * c2_ * dVar10)
                        - dVar15 * dVar23 * d_)
                        - dVar2 * dVar16 * dVar14 * dVar10)
                        + dVar16 * dVar14 * dVar23 * dVar2 * dVar5
                        + plVar1 * 6.0 * dVar2 * dVar6 * dVar19 * dVar19)
                        - dVar17 * dVar21 * dVar3 * dVar11 * dVar6)
                        - dVar2 * plVar1 * dVar5 * c2_ * dVar6)
                        - dVar21 * dVar26 * dVar23 * dVar5)
                        + dVar26 * 6.0 * dVar23 * dVar21)
                        * -dVar9
                        * dVar13;
                    dVar14 = d_;
                    dVar2 = a2_;
                    plVar1 = a_;
                    dVar19 = b2_;
                    dVar17 = b_;
                    dVar15 = dVar14 * 4.0 * dVar2 * dVar6 * dVar17;
                    dVar17 = dVar17 * dVar12 * 4.0 * dVar10;
                    out[1] = (((((((((((((dVar25 * dVar11 - dVar17) + dVar17 * dVar5)
                        - dVar14 * dVar12 * dVar10 * dVar11)
                        + dVar15)
                        - dVar15 * dVar5)
                        - dVar2 * 4.0 * dVar11 * dVar19 * dVar6)
                        + dVar2 * dVar20 * dVar19 * dVar6)
                        - plVar1 * 4.0 * dVar3 * dVar23 * dVar5)
                        + plVar1 * 4.0 * dVar11 * dVar19 * dVar23 * dVar14)
                        - dVar19 * plVar1 * dVar20 * dVar23 * dVar14)
                        + plVar1 * 6.0 * dVar3 * dVar23)
                        - dVar3 * 6.0 * dVar22 * dVar14)
                        + dVar3 * 4.0 * dVar22 * dVar14 * dVar5)
                        * -c_
                        * dVar13;
                    dVar14 = a2_;
                    dVar2 = d_;
                    dVar19 = b_;
                    plVar1 = a_;
                    dVar17 = b2_;
                    out[2] = (((((((dVar12 - dVar14 * dVar2 * dVar10)
                        + dVar14 * 4.0 * dVar19 * dVar11 * dVar10)
                        - dVar2 * 4.0 * dVar6 * plVar1 * dVar19 * dVar11)
                        - plVar1 * 6.0 * dVar17 * dVar6)
                        + dVar17 * plVar1 * dVar5 * dVar6)
                        - dVar2 * dVar23 * dVar17 * dVar5)
                        + dVar17 * 6.0 * dVar23 * dVar2)
                        * dVar8
                        * c_
                        * dVar19
                        * dVar9
                        * dVar13;
                }
            }
        }
    } else {
        return Err(hard(0x17701));
    }

    Ok(out)
}
