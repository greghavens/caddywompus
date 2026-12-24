//! Elementary functions with a fixed, platform-independent rounding.
//!
//! The standard library's transcendental functions call the platform's C library, whose
//! results can differ in the last bit between systems. The functions here are the fdlibm
//! algorithms (as kept in FreeBSD's msun and musl) written out in Rust, so they give the
//! same bits everywhere; geometry that must reproduce recorded results uses them.
//!
//! The algorithms carry this notice:
//!
//! > Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
//! >
//! > Developed at SunSoft, a Sun Microsystems, Inc. business.
//! > Permission to use, copy, modify, and distribute this
//! > software is freely granted, provided that this notice
//! > is preserved.

/// `(2^-120)`, added to results at the ends of a range so they round as fdlibm does.
const TINY: f64 = f64::from_bits(0x3870_0000_0000_0000);

const PIO2_HI: f64 = f64::from_bits(0x3FF921FB54442D18);
const PIO2_LO: f64 = f64::from_bits(0x3C91A62633145C07);

/// The rational approximation of `(asin(√z)/√z − 1)/z` that `acos` uses.
fn acos_rational(z: f64) -> f64 {
    const P0: f64 = f64::from_bits(0x3FC5555555555555);
    const P1: f64 = f64::from_bits(0xBFD4D61203EB6F7D);
    const P2: f64 = f64::from_bits(0x3FC9C1550E884455);
    const P3: f64 = f64::from_bits(0xBFA48228B5688F3B);
    const P4: f64 = f64::from_bits(0x3F49EFE07501B288);
    const P5: f64 = f64::from_bits(0x3F023DE10DFDF709);
    const Q1: f64 = f64::from_bits(0xC0033A271C8A2D4B);
    const Q2: f64 = f64::from_bits(0x40002AE59C598AC8);
    const Q3: f64 = f64::from_bits(0xBFE6066C1B8D0159);
    const Q4: f64 = f64::from_bits(0x3FB3B8C5B12E9282);
    let p = z * (P0 + z * (P1 + z * (P2 + z * (P3 + z * (P4 + z * P5)))));
    let q = 1.0 + z * (Q1 + z * (Q2 + z * (Q3 + z * Q4)));
    p / q
}

/// Arc cosine in `[0, π]`; NaN outside `[−1, 1]`.
#[must_use]
pub fn acos(x: f64) -> f64 {
    let hx = (x.to_bits() >> 32) as u32;
    let ix = hx & 0x7fff_ffff;
    let negative = hx >> 31 != 0;
    if ix >= 0x3ff0_0000 {
        let lx = x.to_bits() as u32;
        if ((ix - 0x3ff0_0000) | lx) == 0 {
            return if negative { 2.0 * PIO2_HI + TINY } else { 0.0 };
        }
        // Outside [−1, 1] (and NaN): no angle.
        return f64::NAN;
    }
    if ix < 0x3fe0_0000 {
        if ix <= 0x3c60_0000 {
            return PIO2_HI + TINY;
        }
        return PIO2_HI - (x - (PIO2_LO - x * acos_rational(x * x)));
    }
    if negative {
        let z = (1.0 + x) * 0.5;
        let s = z.sqrt();
        let w = acos_rational(z) * s - PIO2_LO;
        return 2.0 * (PIO2_HI - (s + w));
    }
    let z = (1.0 - x) * 0.5;
    let s = z.sqrt();
    let df = f64::from_bits(s.to_bits() & 0xffff_ffff_0000_0000);
    let c = (z - df * df) / (s + df);
    let w = acos_rational(z) * s + c;
    2.0 * (df + w)
}

#[cfg(test)]
mod tests {
    use super::acos;

    #[test]
    fn acos_ends_and_middle() {
        assert_eq!(acos(1.0), 0.0);
        assert_eq!(acos(-1.0), std::f64::consts::PI);
        assert_eq!(acos(0.0), std::f64::consts::FRAC_PI_2);
        assert!(acos(1.5).is_nan());
        for i in -100..=100 {
            let x = f64::from(i) / 100.0;
            assert!(
                (acos(x) - x.acos()).abs() <= 2.0 * f64::EPSILON * 4.0,
                "{x}"
            );
        }
    }
}
