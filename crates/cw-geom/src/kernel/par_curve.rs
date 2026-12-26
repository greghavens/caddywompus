//! The kernel's evaluation of a curve on a surface (`par_int_cur::evaluate_surfs`): the
//! parameter-space point `(u, v)` and its derivatives, the surface's derivatives there, and
//! the chain rule summed in the kernel's order:
//!
//! - `C′ = S_u·u′ + S_v·v′`;
//! - `C″ = S_uv·(v′u′ + v′u′) + S_uu·u′² + S_vv·v′² + S_u·u″ + S_v·v″`.

use super::spline_curve::Bs3;
use super::surface::KernelSurface;

type V = [f64; 3];

/// The point of the parameter-space curve `bs2` (its points' `z` ignored) carried onto
/// `surface` at `t`, from `side` (`-1`, `0` or `1`), and its first `nd` (at most 2)
/// derivatives; none where the surface cannot be evaluated.
#[must_use]
pub fn evaluate(
    surface: &KernelSurface<'_>,
    bs2: &Bs3,
    t: f64,
    side: i32,
    nd: usize,
) -> Option<(V, Vec<V>)> {
    let nd = nd.min(2);
    let b = bs2.evaluate_sided(t, nd, side.signum() as i8);
    let s = surface.eval([b[0][0], b[0][1]], nd)?;
    let mut derivs = Vec::new();
    if nd >= 1 {
        let (du, dv) = (b[1][0], b[1][1]);
        let (su, sv) = (s.derivs[0][0], s.derivs[0][1]);
        derivs.push(std::array::from_fn(|i| su[i] * du + sv[i] * dv));
        if nd >= 2 {
            let (ddu, ddv) = (b[2][0], b[2][1]);
            let uu = du * du;
            let vv = dv * dv;
            let uv = dv * du;
            let uv2 = uv + uv;
            let r = &s.derivs[1];
            derivs.push(std::array::from_fn(|i| {
                r[1][i] * uv2 + r[0][i] * uu + r[2][i] * vv + su[i] * ddu + sv[i] * ddv
            }));
        }
    }
    Some((s.point, derivs))
}
