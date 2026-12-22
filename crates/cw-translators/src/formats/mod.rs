//! The format engines (translators-and-derivatives.md §6, ui-commands-file-io.md §10).

pub mod construct;
pub mod exchange;
pub mod iges;
pub mod mesh;
pub mod obj;
pub mod pc3;
pub mod pdf;
pub mod sat;
pub mod step;
pub mod stl;
pub mod tmf;
pub mod ttf;
pub mod usd;
pub mod usdc;

/// The name and version this crate writes where a file records the program that wrote it.
pub const TOOLKIT: &str = concat!("caddywompus translators ", env!("CARGO_PKG_VERSION"));

/// A number as C's `%.<precision>e` prints it: mantissa, `e`, sign and an exponent of at
/// least two digits (`1.000000e+00`).
#[must_use]
pub fn c_exp(v: f64, precision: usize) -> String {
    if !v.is_finite() {
        return if v.is_nan() {
            "nan".into()
        } else if v > 0.0 {
            "inf".into()
        } else {
            "-inf".into()
        };
    }
    let s = format!("{v:.precision$e}");
    let (m, e) = s.split_once('e').unwrap_or((&s, "0"));
    let e: i32 = e.parse().unwrap_or(0);
    format!("{m}e{}{:02}", if e < 0 { '-' } else { '+' }, e.abs())
}

/// A number as C's `%f` prints it (six decimals).
#[must_use]
pub fn c_fixed(v: f64) -> String {
    format!("{v:.6}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn c_number_formats() {
        assert_eq!(c_exp(1.0, 6), "1.000000e+00");
        assert_eq!(c_exp(-0.00123, 6), "-1.230000e-03");
        assert_eq!(c_exp(1e100, 2), "1.00e+100");
        assert_eq!(c_fixed(0.5), "0.500000");
    }
}
