//! The kernel's law polynomials: a law written as a sum of powers of one base law, used to
//! tell whether two laws are multiples of each other.
//!
//! The kernel's sum and difference have a flaw: a pair of terms that cancel steps the output
//! back one place, so the next term overwrites the one before it, a first term that cancels
//! writes before the output, and the last place is left unset. Those cases read or write
//! memory that is not the polynomial, and are reported as such.

use crate::eval::eval1;
use crate::law::{Kind, Law, need};
use crate::problem::{LawError, Problems, Result, truncate};
use crate::props;
use crate::registry::Class;
use crate::same::law_eq;

const UNSET: LawError = LawError::Crash("a polynomial sum leaves a term unset");

/// A polynomial in `base`: `sum of coefs[i] * base^exps[i]`, or a constant when there is no
/// base. A negative degree marks two polynomials in different bases.
#[derive(Clone)]
pub(crate) struct Poly {
    pub(crate) degree: i32,
    pub(crate) coefs: Vec<f64>,
    pub(crate) exps: Vec<i32>,
    pub(crate) base: Option<Law>,
}

impl Poly {
    /// The law itself, to the first power.
    fn of(law: &Law) -> Self {
        Self {
            degree: 1,
            coefs: vec![1.0],
            exps: vec![1],
            base: Some(law.clone()),
        }
    }

    fn mismatch() -> Self {
        Self {
            degree: -1,
            coefs: Vec::new(),
            exps: Vec::new(),
            base: None,
        }
    }

    /// The base the result of combining `self` with `other` has, or `None` (as `Err(())`)
    /// when both have bases that differ.
    fn joined_base(&self, p: &mut dyn Problems, other: &Self) -> Result<Option<Option<Law>>> {
        match (&other.base, &self.base) {
            (None, b) => Ok(Some(b.clone())),
            (Some(o), None) => Ok(Some(Some(o.clone()))),
            (Some(o), Some(s)) => {
                if law_eq(p, o, s)? {
                    Ok(Some(Some(s.clone())))
                } else {
                    Ok(None)
                }
            }
        }
    }

    /// `-self`.
    fn neg(&self) -> Self {
        Self {
            degree: self.degree,
            coefs: self.coefs.iter().map(|c| -c).collect(),
            exps: self.exps.clone(),
            base: self.base.clone(),
        }
    }

    /// `self * other`: every product of terms, then terms of one power merged into the first
    /// of them and zero terms dropped. The degree is the sum of the two degrees.
    fn mul(&self, p: &mut dyn Problems, other: &Self) -> Result<Self> {
        let Some(base) = self.joined_base(p, other)? else {
            return Ok(Self::mismatch());
        };
        let (n1, n2) = (self.coefs.len(), other.coefs.len());
        let mut exps = vec![0; n1 * n2];
        let mut coefs = vec![0.0; n1 * n2];
        for i in 0..n1 {
            for j in 0..n2 {
                exps[n2 * i + j] = self.exps[i] + other.exps[j];
                coefs[i * n2 + j] = self.coefs[i] * other.coefs[j];
            }
        }
        let n = exps.len();
        for i in 0..n {
            for j in i + 1..n {
                if exps[i] == exps[j] {
                    coefs[i] += coefs[j];
                    coefs[j] = 0.0;
                }
            }
        }
        let mut out_e = Vec::new();
        let mut out_c = Vec::new();
        for i in 0..n {
            if coefs[i] != 0.0 {
                out_e.push(exps[i]);
                out_c.push(coefs[i]);
            }
        }
        Ok(Self {
            degree: other.degree + self.degree,
            coefs: out_c,
            exps: out_e,
            base,
        })
    }

    /// `self + other` (`sign` 1) or `self - other` (`sign` -1), with the kernel's term
    /// placement.
    fn add(&self, p: &mut dyn Problems, other: &Self, sign: f64) -> Result<Self> {
        let Some(base) = self.joined_base(p, other)? else {
            return Ok(Self::mismatch());
        };
        let cancels = |o: f64, s: f64| if sign > 0.0 { o == -s } else { o == s };
        let n1 = self.coefs.len();
        let mut count = i64::try_from(n1).map_err(|_| UNSET)?;
        for j in 0..other.coefs.len() {
            match self.exps.iter().position(|e| *e == other.exps[j]) {
                Some(k) => {
                    if cancels(other.coefs[j], self.coefs[k]) {
                        count -= 1;
                    }
                }
                None => count += 1,
            }
        }
        let size = usize::try_from(count).map_err(|_| UNSET)?;
        let mut slots: Vec<Option<(i32, f64)>> = vec![None; size];
        let mut cursor: i64 = 0;
        let put = |slots: &mut Vec<Option<(i32, f64)>>, cursor: i64, e: i32, c: f64| {
            let i = usize::try_from(cursor).map_err(|_| UNSET)?;
            let slot = slots.get_mut(i).ok_or(UNSET)?;
            *slot = Some((e, c));
            Ok::<(), LawError>(())
        };
        for j in 0..other.coefs.len() {
            match self.exps.iter().position(|e| *e == other.exps[j]) {
                Some(k) => {
                    if cancels(other.coefs[j], self.coefs[k]) {
                        cursor -= 1;
                        continue;
                    }
                    let c = if sign > 0.0 {
                        self.coefs[k] + other.coefs[j]
                    } else {
                        self.coefs[k] - other.coefs[j]
                    };
                    put(&mut slots, cursor, other.exps[j], c)?;
                    cursor += 1;
                }
                None => {
                    put(&mut slots, cursor, other.exps[j], sign * other.coefs[j])?;
                    cursor += 1;
                }
            }
        }
        for i in 0..n1 {
            if other.exps.contains(&self.exps[i]) {
                continue;
            }
            put(&mut slots, cursor, self.exps[i], self.coefs[i])?;
            cursor += 1;
        }
        let mut degree = 0;
        let mut exps = Vec::with_capacity(size);
        let mut coefs = Vec::with_capacity(size);
        for s in slots {
            let (e, c) = s.ok_or(UNSET)?;
            if degree < e {
                degree = e;
            }
            exps.push(e);
            coefs.push(c);
        }
        Ok(Self {
            degree,
            coefs,
            exps,
            base,
        })
    }

    /// `self ^ n` by the kernel's repeated squaring; `n` below 1 gives the mismatch mark.
    fn pow(&self, p: &mut dyn Problems, n: i32) -> Result<Self> {
        if n < 1 {
            return Ok(Self::mismatch());
        }
        let k = ((f64::from(n) + 0.5).ln() / 2f64.ln()) as i32;
        if k < 1 {
            return Err(LawError::Crash("a polynomial power writes past its table"));
        }
        let mut table = vec![self.mul(p, self)?];
        for i in 1..usize::try_from(k).unwrap_or(0) {
            let sq = table[i - 1].mul(p, &table[i - 1])?;
            table.push(sq);
        }
        let mut result: Option<Self> = None;
        let mut rest = n;
        let mut i = k;
        while i > 0 {
            if rest >> i != 0 {
                let t = &table[usize::try_from(i - 1).unwrap_or(0)];
                result = Some(match result {
                    None => t.clone(),
                    Some(r) => r.mul(p, t)?,
                });
                rest -= 1 << i;
            }
            i -= 1;
        }
        if rest == 0 {
            return result.ok_or(LawError::Crash("a polynomial power is left unset"));
        }
        Ok(match result {
            None => self.clone(),
            Some(r) => r.mul(p, self)?,
        })
    }
}

/// The kernel's polynomial of `law`: constants and sums, differences, products, negations and
/// integer powers of them combine; anything else is the law itself to the first power.
pub(crate) fn polynomial(p: &mut dyn Problems, law: &Law) -> Result<Poly> {
    use Class as C;
    match law.kind() {
        Kind::Constant { value, .. } => Ok(Poly {
            degree: 0,
            coefs: vec![*value],
            exps: vec![0],
            base: None,
        }),
        Kind::Unary {
            class: C::Negate,
            sub,
        } => {
            let r = polynomial(p, need(sub)?)?.neg();
            Ok(if r.degree < 0 { Poly::of(law) } else { r })
        }
        Kind::Binary { class, left, right } => match class {
            C::Plus | C::Minus | C::Times => {
                let a = polynomial(p, need(left)?)?;
                let b = polynomial(p, need(right)?)?;
                let r = match class {
                    C::Plus => a.add(p, &b, 1.0)?,
                    C::Minus => a.add(p, &b, -1.0)?,
                    _ => a.mul(p, &b)?,
                };
                Ok(if r.degree < 0 { Poly::of(law) } else { r })
            }
            C::Exponent => {
                let g = need(right)?;
                if !props::integer(p, g)? {
                    return Ok(Poly::of(law));
                }
                let n = truncate(eval1(p, g, 1.0)?);
                let base = polynomial(p, need(left)?)?;
                if n >= 2 {
                    let r = base.pow(p, n)?;
                    return Ok(if r.degree < 0 { Poly::of(law) } else { r });
                }
                if n == 1 { Ok(base) } else { Ok(Poly::of(law)) }
            }
            _ => Ok(Poly::of(law)),
        },
        _ => Ok(Poly::of(law)),
    }
}

/// The kernel's ratio of two polynomials: `b`'s coefficients over `a`'s, when every term of
/// `a` has a term of the same power in `b` and the ratios agree to 1e-15; otherwise 0.
pub(crate) fn ratio(p: &mut dyn Problems, a: &Poly, b: &Poly) -> Result<f64> {
    if a.degree != b.degree || a.coefs.len() != b.coefs.len() {
        return Ok(0.0);
    }
    if let (Some(x), Some(y)) = (&a.base, &b.base)
        && !law_eq(p, x, y)?
    {
        return Ok(0.0);
    }
    let n = a.coefs.len();
    let mut have = false;
    let mut r = 0.0;
    for i in 0..n {
        let mut found = false;
        for j in 0..n {
            if a.exps[i] == b.exps[j] {
                found = true;
                let q = b.coefs[j] / a.coefs[i];
                if have {
                    if 1e-15 < (q - r).abs() {
                        return Ok(0.0);
                    }
                } else {
                    have = true;
                    r = q;
                }
            }
        }
        if !found {
            return Ok(0.0);
        }
    }
    Ok(r)
}
