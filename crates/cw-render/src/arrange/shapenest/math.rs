//! Elementary functions with the exact rounding the nester's layouts depend on.
//!
//! The nester's angles come from extended-precision x87 evaluation: the argument is widened,
//! the x87 instruction computes the result, and the result is rounded to double and then to
//! single precision. Layout ties are decided by exact comparisons, so the same instructions
//! are used here; on other architectures the closest standard functions stand in.

/// x87 control word in effect: round to nearest, double-precision mantissa, all exceptions
/// masked.
#[cfg(target_arch = "x86_64")]
const X87_CONTROL: u16 = 0x027f;

/// `sin(x)` (double result) as the x87 `fsin` gives it, with `fprem1` reduction by 2π when
/// the argument is out of the instruction's range.
#[cfg(target_arch = "x86_64")]
pub(crate) fn sin_d(x: f64) -> f64 {
    let mut v = x;
    let cw = X87_CONTROL;
    let mut saved: u16 = 0;
    // SAFETY: only x87 state is touched; the control word is restored and the stack is left
    // empty.
    unsafe {
        std::arch::asm!(
            "fnstcw word ptr [{s}]",
            "fldcw word ptr [{c}]",
            "fld qword ptr [{p}]",
            "fsin",
            "fnstsw ax",
            "test ax, 0x400",
            "jz 3f",
            "fldpi",
            "fadd st(0), st(0)",
            "fxch st(1)",
            "2:",
            "fprem1",
            "fnstsw ax",
            "test ax, 0x400",
            "jnz 2b",
            "fstp st(1)",
            "fsin",
            "3:",
            "fstp qword ptr [{p}]",
            "fldcw word ptr [{s}]",
            p = in(reg) &raw mut v,
            c = in(reg) &raw const cw,
            s = in(reg) &raw mut saved,
            out("ax") _,
            out("st(0)") _, out("st(1)") _, out("st(2)") _, out("st(3)") _,
            out("st(4)") _, out("st(5)") _, out("st(6)") _, out("st(7)") _,
        );
    }
    v
}

/// `cos(x)` (double result) as the x87 `fcos` gives it.
#[cfg(target_arch = "x86_64")]
pub(crate) fn cos_d(x: f64) -> f64 {
    let mut v = x;
    let cw = X87_CONTROL;
    let mut saved: u16 = 0;
    // SAFETY: as in `sin_d`.
    unsafe {
        std::arch::asm!(
            "fnstcw word ptr [{s}]",
            "fldcw word ptr [{c}]",
            "fld qword ptr [{p}]",
            "fcos",
            "fnstsw ax",
            "test ax, 0x400",
            "jz 3f",
            "fldpi",
            "fadd st(0), st(0)",
            "fxch st(1)",
            "2:",
            "fprem1",
            "fnstsw ax",
            "test ax, 0x400",
            "jnz 2b",
            "fstp st(1)",
            "fcos",
            "3:",
            "fstp qword ptr [{p}]",
            "fldcw word ptr [{s}]",
            p = in(reg) &raw mut v,
            c = in(reg) &raw const cw,
            s = in(reg) &raw mut saved,
            out("ax") _,
            out("st(0)") _, out("st(1)") _, out("st(2)") _, out("st(3)") _,
            out("st(4)") _, out("st(5)") _, out("st(6)") _, out("st(7)") _,
        );
    }
    v
}

/// `atan2(y, x)` (double result) as the x87 `fpatan` gives it.
#[cfg(target_arch = "x86_64")]
pub(crate) fn atan2_d(y: f64, x: f64) -> f64 {
    let mut v = y;
    let xv = x;
    let cw = X87_CONTROL;
    let mut saved: u16 = 0;
    // SAFETY: as in `sin_d`.
    unsafe {
        std::arch::asm!(
            "fnstcw word ptr [{s}]",
            "fldcw word ptr [{c}]",
            "fld qword ptr [{p}]",
            "fld qword ptr [{q}]",
            "fpatan",
            "fstp qword ptr [{p}]",
            "fldcw word ptr [{s}]",
            p = in(reg) &raw mut v,
            q = in(reg) &raw const xv,
            c = in(reg) &raw const cw,
            s = in(reg) &raw mut saved,
            out("st(0)") _, out("st(1)") _, out("st(2)") _, out("st(3)") _,
            out("st(4)") _, out("st(5)") _, out("st(6)") _, out("st(7)") _,
        );
    }
    v
}

/// `asin(x)` in single precision as `atan2(x, sqrt(1 - x²))` evaluated on the x87 stack.
#[cfg(target_arch = "x86_64")]
pub(crate) fn asin_f(x: f32) -> f32 {
    let mut v = x;
    let cw = X87_CONTROL;
    let mut saved: u16 = 0;
    // SAFETY: as in `sin_d`.
    unsafe {
        std::arch::asm!(
            "fnstcw word ptr [{s}]",
            "fldcw word ptr [{c}]",
            "fld dword ptr [{p}]",
            "fld st(0)",
            "fmul st(0), st(0)",
            "fld1",
            "fsubrp st(1), st(0)",
            "fsqrt",
            "fpatan",
            "fstp dword ptr [{p}]",
            "fldcw word ptr [{s}]",
            p = in(reg) &raw mut v,
            c = in(reg) &raw const cw,
            s = in(reg) &raw mut saved,
            out("st(0)") _, out("st(1)") _, out("st(2)") _, out("st(3)") _,
            out("st(4)") _, out("st(5)") _, out("st(6)") _, out("st(7)") _,
        );
    }
    v
}

/// `(sin(x), cos(x))` (double results) as one x87 `fsincos` gives them, with the same
/// `fprem1` reduction as [`sin_d`].
#[cfg(target_arch = "x86_64")]
pub(crate) fn sincos_d(x: f64) -> (f64, f64) {
    let mut s = x;
    let mut c = 0.0_f64;
    let cw = X87_CONTROL;
    let mut saved: u16 = 0;
    // SAFETY: only x87 state is touched; the control word is restored and the stack is left
    // empty.
    unsafe {
        std::arch::asm!(
            "fnstcw word ptr [{sv}]",
            "fldcw word ptr [{cw}]",
            "fld qword ptr [{s}]",
            "fsincos",
            "fnstsw ax",
            "test ax, 0x400",
            "jz 3f",
            "fldpi",
            "fadd st(0), st(0)",
            "fxch st(1)",
            "2:",
            "fprem1",
            "fnstsw ax",
            "test ax, 0x400",
            "jnz 2b",
            "fstp st(1)",
            "fsincos",
            "3:",
            "fstp qword ptr [{c}]",
            "fstp qword ptr [{s}]",
            "fldcw word ptr [{sv}]",
            s = in(reg) &raw mut s,
            c = in(reg) &raw mut c,
            cw = in(reg) &raw const cw,
            sv = in(reg) &raw mut saved,
            out("ax") _,
            out("st(0)") _, out("st(1)") _, out("st(2)") _, out("st(3)") _,
            out("st(4)") _, out("st(5)") _, out("st(6)") _, out("st(7)") _,
        );
    }
    (s, c)
}

#[cfg(not(target_arch = "x86_64"))]
pub(crate) fn sincos_d(x: f64) -> (f64, f64) {
    (x.sin(), x.cos())
}

#[cfg(not(target_arch = "x86_64"))]
pub(crate) fn sin_d(x: f64) -> f64 {
    x.sin()
}
#[cfg(not(target_arch = "x86_64"))]
pub(crate) fn cos_d(x: f64) -> f64 {
    x.cos()
}
#[cfg(not(target_arch = "x86_64"))]
pub(crate) fn atan2_d(y: f64, x: f64) -> f64 {
    y.atan2(x)
}
#[cfg(not(target_arch = "x86_64"))]
pub(crate) fn asin_f(x: f32) -> f32 {
    x.asin()
}

/// Single-precision sine: the double result rounded to single.
pub(crate) fn sinf(x: f32) -> f32 {
    sin_d(f64::from(x)) as f32
}

/// Single-precision cosine: the double result rounded to single.
pub(crate) fn cosf(x: f32) -> f32 {
    cos_d(f64::from(x)) as f32
}

/// Single-precision arctangent: the double result rounded to single.
pub(crate) fn atanf(x: f32) -> f32 {
    atan2_d(f64::from(x), 1.0) as f32
}

/// Single-precision two-argument arctangent: the double result rounded to single.
pub(crate) fn atan2f(y: f32, x: f32) -> f32 {
    atan2_d(f64::from(y), f64::from(x)) as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn functions_agree_with_the_standard_ones() {
        for &x in &[0.1_f32, 0.5, -0.7, 1.2, 3.0, -2.5] {
            assert!((sinf(x) - x.sin()).abs() <= f32::EPSILON * 2.0);
            assert!((cosf(x) - x.cos()).abs() <= f32::EPSILON * 2.0);
            assert!((atanf(x) - x.atan()).abs() <= f32::EPSILON * 2.0);
            assert!((atan2f(x, 0.3) - x.atan2(0.3)).abs() <= f32::EPSILON * 4.0);
        }
        for &x in &[0.0_f32, 0.25, 0.5, -0.9, 0.999] {
            assert!((asin_f(x) - x.asin()).abs() <= f32::EPSILON * 4.0, "{x}");
        }
    }
}
