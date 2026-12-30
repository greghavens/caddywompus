//! The format engines (translators-and-derivatives.md §6, ui-commands-file-io.md §10).

pub mod acis;
pub mod cad;
pub mod construct;
pub mod drawing;
pub mod drawing_cad;
pub mod drawing_read;
pub mod dwg;
pub mod dwg_read;
pub mod dxf;
mod dxf_fit;
pub(crate) mod dxf_groups;
pub(crate) mod dxf_nurbs;
pub(crate) mod dxf_spline;
pub mod exchange;
pub mod export2d;
pub(crate) mod export2d_closed_arc;
pub(crate) mod export2d_curves;
pub mod export2d_dxf;
pub(crate) mod export2d_simplify;
#[cfg(test)]
mod export2d_tests;
pub mod flat_pattern;
pub mod flat_pattern_dxf;
pub mod fst;
pub mod iges;
pub mod mesh;
pub mod native_cad;
pub mod obj;
pub mod pc3;
pub mod pdf;
pub(crate) mod periodic_fit;
pub mod preview;
pub mod raster;
pub mod sat;
pub mod sketch_dxf;
pub mod sketch_save_dxf;
pub mod step;
pub mod stl;
pub mod svf;
pub mod system_fonts;
pub mod thumbnail;
pub mod tmf;
pub mod ttf;
pub mod usd;
pub mod usdc;
pub mod view_styles;
pub mod visual_styles;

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

/// The inverse of a placement matrix; `None` for a singular one (the matrix inverse
/// itself never fails but gives non-finite cells then).
#[must_use]
pub fn invert(m: &cw_math::Matrix4) -> Option<cw_math::Matrix4> {
    if m.determinant().abs() <= f64::MIN_POSITIVE {
        return None;
    }
    let inv = m.inverse();
    inv.m.iter().flatten().all(|v| v.is_finite()).then_some(inv)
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

    #[test]
    fn singular_placements_have_no_inverse() {
        let mut m = cw_math::Matrix4::IDENTITY;
        m.m[0][3] = 2.0;
        let inv = invert(&m).unwrap();
        assert_eq!(inv.m[0][3], -2.0);
        m.m[1][1] = 0.0;
        assert!(invert(&m).is_none());
    }
}
pub(crate) mod export2d_join;
