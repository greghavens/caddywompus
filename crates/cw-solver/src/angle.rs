//! The angle between two vectors: one constraint class carrying a type, a value and a mode.
//!
//! Types: [`AngleType::Unsigned`] compares the unsigned angle between the vectors with the
//! value's magnitude; [`AngleType::EitherSense`] does the same but also accepts the
//! opposite sense at a multiple of π (parallel or antiparallel); [`AngleType::Directed`]
//! asks the directed angle from the first vector to the second to equal the value. A
//! creation with type 1 is stored as unsigned with the second vector reversed. A bound
//! (mode at most or at least) other than a directed one is stored as either-sense, and an
//! at-most bound of a zero value as an equality ([`normalise`]).
//!
//! The error measure ([`error`]), the met test ([`met`]) and the equation row
//! ([`row_vectors`]) follow the class's own rules, listed on each function; the angle
//! helpers they share ([`wrap_two_pi`], [`wrap_pi`], [`angle_to`], ...) round the way the
//! reference does (`fmod`, then a shift into range).

use std::f64::consts::{PI, TAU};

use crate::geom::V2;

/// How an angle constraint compares the vectors' angle with its value.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum AngleType {
    /// The unsigned angle between the vectors equals the value's magnitude (type 0).
    Unsigned,
    /// Either sense: at a multiple of π, parallel and antiparallel vectors both meet it
    /// (type 2).
    EitherSense,
    /// The directed angle from the first vector to the second equals the value (type 3).
    Directed,
}

impl AngleType {
    /// The type's code: 0, 2 or 3.
    #[must_use]
    pub fn code(self) -> u8 {
        match self {
            Self::Unsigned => 0,
            Self::EitherSense => 2,
            Self::Directed => 3,
        }
    }
}

/// How an angle constraint holds its value.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum AngleMode {
    /// The angle equals the value (mode 0).
    Equal,
    /// The angle is at most the value (mode 1).
    AtMost,
    /// The angle is at least the value (mode 2).
    AtLeast,
    /// A directed angle equals the value exactly, through the error measure (mode 3).
    Exact,
}

impl AngleMode {
    /// The mode for code `m` (codes above 3 read as exact, which no rule tells apart).
    #[must_use]
    pub fn from_code(m: u8) -> Self {
        match m {
            0 => Self::Equal,
            1 => Self::AtMost,
            2 => Self::AtLeast,
            _ => Self::Exact,
        }
    }

    /// The mode's code.
    #[must_use]
    pub fn code(self) -> u8 {
        match self {
            Self::Equal => 0,
            Self::AtMost => 1,
            Self::AtLeast => 2,
            Self::Exact => 3,
        }
    }
}

/// The stored type and mode of an angle created with type code `t`, value `value` and
/// mode code `mode`, and whether its second vector is reversed. Type 1 becomes unsigned
/// with the second vector reversed; then (unless the type is directed) an at-most bound of
/// a zero value becomes an equality; then any bound that is not directed becomes
/// either-sense. Type codes other than 1, 2 and 3 behave as unsigned.
#[must_use]
pub fn normalise(t: u8, value: f64, mode: u8) -> (AngleType, AngleMode, bool) {
    let reverse = t == 1;
    let mut ty = match t {
        2 => AngleType::EitherSense,
        3 => AngleType::Directed,
        _ => AngleType::Unsigned,
    };
    let mut mode = mode;
    if ty != AngleType::Directed && value == 0.0 && mode == 1 {
        mode = 0;
    }
    if mode != 0 && ty != AngleType::Directed {
        ty = AngleType::EitherSense;
    }
    (ty, AngleMode::from_code(mode), reverse)
}

/// `x` wrapped into [0, 2π) the reference's way: `fmod` by 2π, a negative remainder
/// replaced by 2π minus its magnitude.
#[must_use]
pub fn wrap_two_pi(x: f64) -> f64 {
    let d = x % TAU;
    if d < 0.0 { TAU - d.abs() } else { d }
}

/// `x` wrapped into (−π, π]: [`wrap_two_pi`], then less 2π above π.
#[must_use]
pub fn wrap_pi(x: f64) -> f64 {
    let d = wrap_two_pi(x);
    if d > PI { d - TAU } else { d }
}

/// Whether `x` is within `tol` of a multiple of `period` (`fmod` by the period, then the
/// remainder or its magnitude less the period strictly inside the tolerance).
fn near_multiple(x: f64, period: f64, tol: f64) -> bool {
    let d = x % period;
    d.abs() < tol || (d.abs() - period).abs() < tol
}

/// Whether `x` is within `tol` of a multiple of 2π.
#[must_use]
pub fn near_full_turn(x: f64, tol: f64) -> bool {
    near_multiple(x, TAU, tol)
}

/// Whether `x` is within `tol` of a multiple of π.
#[must_use]
pub fn near_half_turn(x: f64, tol: f64) -> bool {
    near_multiple(x, PI, tol)
}

/// Whether angles `a` and `b` agree within `tol` once each is wrapped into [0, 2π) (a
/// wrapped angle within `tol` of 2π reading 0).
#[must_use]
pub fn same_angle(a: f64, b: f64, tol: f64) -> bool {
    let snap = |x: f64| {
        let w = wrap_two_pi(x);
        if (w - TAU).abs() < tol { 0.0 } else { w }
    };
    (snap(a) - snap(b)).abs() < tol
}

/// Whether the magnitudes of `a` and `b`, each first wrapped into (−π, π], agree within
/// `tol` (as [`same_angle`]).
#[must_use]
pub fn same_magnitude(a: f64, b: f64, tol: f64) -> bool {
    same_angle(wrap_pi(a).abs(), wrap_pi(b).abs(), tol)
}

/// The unit vector of `v` (zero stays zero): each coordinate times the reciprocal length.
#[must_use]
pub fn normal(v: V2<f64>) -> V2<f64> {
    let l = (v.y * v.y + v.x * v.x).sqrt();
    let k = if l != 0.0 { 1.0 / l } else { 0.0 };
    V2::new(v.x * k, v.y * k)
}

/// The angle from `a` to `b`: the unsigned angle (`acos` of the cosine, π below −1 and 0
/// above 1), or with `signed` the counter-clockwise angle in [0, 2π). Zero when either
/// vector is shorter than `lin`.
#[must_use]
pub fn angle_to(a: V2<f64>, b: V2<f64>, signed: bool, lin: f64) -> f64 {
    let la = (a.y * a.y + a.x * a.x).sqrt();
    let lb = (b.y * b.y + b.x * b.x).sqrt();
    if lin > la.abs() || lin > lb.abs() {
        return 0.0;
    }
    let c = (b.y * a.y + b.x * a.x) / (lb * la);
    let t = if c > 1.0 {
        0.0
    } else if c < -1.0 {
        PI
    } else {
        c.acos()
    };
    if signed && a.x * b.y - a.y * b.x < 0.0 {
        TAU - t
    } else {
        t
    }
}

/// Whether `a` and `b` are parallel within `tol`: the unit vectors, the second reversed
/// when they point apart, differ by at most `tol`.
#[must_use]
pub fn is_parallel_to(a: V2<f64>, b: V2<f64>, tol: f64) -> bool {
    let inv = |v: V2<f64>| {
        let l = (v.y * v.y + v.x * v.x).sqrt();
        if l == 0.0 { 0.0 } else { 1.0 / l }
    };
    let (ka, kb) = (inv(a), inv(b));
    let (mut bx, mut by) = (b.x * kb, b.y * kb);
    if bx * a.x * ka + by * a.y * ka < 0.0 {
        bx = -bx;
        by = -by;
    }
    let (dx, dy) = (a.x * ka - bx, a.y * ka - by);
    (dy * dy + dx * dx).sqrt() <= tol
}

/// The angle an angle constraint measures between world vectors `v1` and `v2`: the
/// counter-clockwise angle for a directed one, else the unsigned angle, wrapped into
/// (−π, π].
#[must_use]
pub fn measure(ty: AngleType, v1: V2<f64>, v2: V2<f64>, lin: f64) -> f64 {
    wrap_pi(angle_to(
        normal(v1),
        normal(v2),
        ty == AngleType::Directed,
        lin,
    ))
}

/// The cosine of the unit vectors' angle, clamped into [−1, 1].
fn clamped_cos(u1: V2<f64>, u2: V2<f64>) -> f64 {
    (u2.y * u1.y + u2.x * u1.x).clamp(-1.0, 1.0)
}

/// What one angle constraint holds, for its measures.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AngleSpec {
    /// The type.
    pub ty: AngleType,
    /// The mode.
    pub mode: AngleMode,
    /// The value.
    pub value: f64,
    /// The value of the paired limit, for a directed band.
    pub partner: Option<f64>,
}

/// The error of an angle constraint with world vectors `v1` and `v2` (normalised here).
///
/// An equality: the magnitude of the value wrapped into (−π, π] against the unsigned
/// angle; an either-sense one also measures the angle's distance to π when the value is
/// within `lin` of zero, or the angle itself when the value is within `lin` of π, and
/// keeps the smaller; a directed one whose vectors turn the other way than the value (by
/// a cross product beyond `lin`) measures the angle plus the value's magnitude, folded
/// below π.
///
/// A bound: a directed one reads the counter-clockwise angle in [0, 2π) against the
/// wrapped value; mode exact gives their difference unless they agree within `ang`; an
/// at-most or at-least limit gives, outside the band its pair allows, the distance to the
/// nearer limit (zero without a pair). Any other bound reads the unsigned angle against
/// the value's magnitude.
#[must_use]
pub fn error(spec: &AngleSpec, v1: V2<f64>, v2: V2<f64>, lin: f64, ang: f64) -> f64 {
    let (u1, u2) = (normal(v1), normal(v2));
    let AngleSpec {
        ty,
        mode,
        value,
        partner,
    } = *spec;
    if mode == AngleMode::Equal {
        let t = wrap_pi(value);
        let a = wrap_pi(clamped_cos(u1, u2).acos());
        let mut e = (t.abs() - a.abs()).abs();
        match ty {
            AngleType::EitherSense => {
                let alt = if lin <= value.abs() {
                    if (value - PI).abs() < lin {
                        a.abs()
                    } else {
                        999_999_999.0
                    }
                } else {
                    (PI - a.abs()).abs()
                };
                if alt <= e {
                    e = alt;
                }
            }
            AngleType::Directed => {
                let cr = u1.x * u2.y - u1.y * u2.x;
                if cr.abs() > lin && ((t >= 0.0 && cr < 0.0) || (t < 0.0 && cr > 0.0)) {
                    e = a.abs() + t.abs();
                    if e > PI {
                        e = TAU - e;
                    }
                }
            }
            AngleType::Unsigned => {}
        }
        return e;
    }
    if ty == AngleType::Directed {
        let th = wrap_two_pi(angle_to(u1, u2, true, lin));
        let w = wrap_two_pi(value);
        if mode == AngleMode::Exact {
            return if same_angle(th, w, ang) {
                0.0
            } else {
                (th - w).abs()
            };
        }
        let Some(p) = partner else {
            return 0.0;
        };
        let apart = 0.0 > p * value;
        let pw = wrap_two_pi(p);
        // `lo` and `hi` bound the allowed arc from the limit at its lower end to the one
        // at its upper end (this limit's own value is the upper end of an at-most limit,
        // the lower end of an at-least one).
        let (lo, hi) = if mode == AngleMode::AtMost {
            (pw, w)
        } else {
            (w, pw)
        };
        return band_error(th, lo, hi, apart);
    }
    let a = angle_to(u1, u2, false, lin);
    let av = value.abs();
    match mode {
        AngleMode::AtMost => {
            if a > av {
                a - av
            } else {
                0.0
            }
        }
        AngleMode::AtLeast => {
            if av > a {
                av - a
            } else {
                0.0
            }
        }
        _ => {
            if same_angle(a, av, ang) {
                0.0
            } else {
                (a - av).abs()
            }
        }
    }
}

/// The error of a directed angle `th` (in [0, 2π)) against a band of allowed angles from
/// `lo` to `hi` (both wrapped). With the limits' values of opposite signs (`apart`) the
/// allowed angles are `[lo, 2π]` and `[0, hi]`; otherwise `[lo, hi]` (an upper end of zero
/// reading 2π). Outside, the error is the distance to the nearer end, measured across zero
/// where the band does not wrap.
fn band_error(th: f64, lo: f64, hi: f64, apart: bool) -> f64 {
    if apart {
        if th >= lo && TAU >= th {
            return 0.0;
        }
        if hi >= th && th >= 0.0 {
            return 0.0;
        }
        let to_lo = (lo - th).abs();
        let to_hi = (th - hi).abs();
        return if to_hi > to_lo { to_lo } else { to_hi };
    }
    let hi = if hi == 0.0 { TAU } else { hi };
    if th >= lo && hi >= th {
        return 0.0;
    }
    let (to_hi, to_lo) = if th > hi && TAU >= th {
        (th - hi, lo + (TAU - th))
    } else if th >= 0.0 && lo >= th {
        (th + (TAU - hi), lo - th)
    } else {
        return 0.0;
    };
    let (to_hi, to_lo) = (to_hi.abs(), to_lo.abs());
    if to_lo > to_hi { to_hi } else { to_lo }
}

/// The met test of an angle constraint with world vectors `v1` and `v2`.
///
/// An equality is met when the magnitudes of the value and the unsigned angle agree within
/// `ang` (each wrapped into (−π, π]); an either-sense one is also met when both the value
/// and the angle are within `ang` of a multiple of π; a directed one is not met when its
/// vectors (not parallel within `ang`) turn the other way than the value. An at-most or
/// at-least bound is met when its error is within `ang` of a multiple of 2π; an exact one
/// always reads met here.
#[must_use]
pub fn met(spec: &AngleSpec, v1: V2<f64>, v2: V2<f64>, lin: f64, ang: f64) -> bool {
    let (u1, u2) = (normal(v1), normal(v2));
    match spec.mode {
        AngleMode::Equal => {
            let a = clamped_cos(u1, u2).acos();
            let hv = spec.value;
            if !same_magnitude(hv, a, ang) {
                return spec.ty == AngleType::EitherSense
                    && near_half_turn(hv, ang)
                    && near_half_turn(a, ang);
            }
            if spec.ty == AngleType::Directed && !is_parallel_to(u1, u2, ang) {
                let cr = u1.x * u2.y - u1.y * u2.x;
                let hs = wrap_pi(hv);
                if (hs > 0.0 && cr < 0.0) || (hs < 0.0 && cr > 0.0) {
                    return false;
                }
            }
            true
        }
        AngleMode::AtMost | AngleMode::AtLeast => {
            near_full_turn(error(spec, v1, v2, lin, ang), ang)
        }
        AngleMode::Exact => true,
    }
}

/// The fixed direction an equation row puts in place of the first vector when the two
/// vectors it would compare are parallel (normalised where used).
#[must_use]
pub fn parallel_stand_in() -> V2<f64> {
    normal(V2::new(
        f64::from_bits(0x3fd4_0585_7afe_a3df),
        f64::from_bits(0x3fc9_5fe5_42e5_57de),
    ))
}

/// How the equation row of an angle reads its vectors: the row is the cosine of the
/// angle between `first` (on the first body) and `second` (on the second body), both
/// body-local, minus the cosine of `target`. `None` when the row is empty (a bound whose
/// error is zero).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RowVectors {
    /// The first body's local vector.
    pub first: V2<f64>,
    /// The second body's local vector.
    pub second: V2<f64>,
    /// The target angle.
    pub target: f64,
}

/// The equation row's vectors and target for an angle with local vectors `l1`, `l2` and
/// world vectors `w1`, `w2` (the first body first).
///
/// A bound with zero error has no row. The target is the value wrapped into [0, 2π).
/// Where the value is a multiple of π: an either-sense angle, or one whose vectors already
/// lie on the value's side (cosine beyond `ang` toward it), compares the first vector with
/// the second turned a quarter turn at a target of π/2 (the cross product); otherwise the
/// second vector turns by π/20 and the target by as much. A directed angle whose vectors
/// turn the wrong way (cross product beyond `lin`) turns the first vector a quarter turn
/// toward the right side and targets π/20. Every other angle compares the vectors as they
/// are with the target.
#[must_use]
pub fn row_vectors(
    spec: &AngleSpec,
    l: [V2<f64>; 2],
    w: [V2<f64>; 2],
    lin: f64,
    ang: f64,
) -> Option<RowVectors> {
    if spec.mode != AngleMode::Equal && error(spec, w[0], w[1], lin, ang) == 0.0 {
        return None;
    }
    let t = wrap_two_pi(spec.value);
    let quarter = |second: V2<f64>| RowVectors {
        first: l[0],
        second: V2::new(-second.y, second.x),
        target: std::f64::consts::FRAC_PI_2,
    };
    if spec.ty != AngleType::EitherSense && near_half_turn(t, ang) {
        let dn = {
            let (a, b) = (normal(w[0]), normal(w[1]));
            b.y * a.y + b.x * a.x
        };
        let full = near_full_turn(t, ang);
        if (dn > ang && full) || (dn < -ang && !full) {
            return Some(quarter(l[1]));
        }
        let step = PI / 20.0;
        let (s, c) = step.sin_cos();
        let second = V2::new(c * l[1].x - s * l[1].y, s * l[1].x + c * l[1].y);
        return Some(RowVectors {
            first: l[0],
            second,
            target: t + step,
        });
    }
    if spec.ty == AngleType::EitherSense && near_half_turn(t, ang) {
        return Some(quarter(l[1]));
    }
    if spec.ty == AngleType::Directed {
        let cr = w[0].x * w[1].y - w[0].y * w[1].x;
        if cr.abs() > lin && ((t < PI && cr < 0.0) || (t > PI && cr > 0.0)) {
            let turn = if 0.0 > cr { 1.0 } else { -1.0 } * PI * 0.5;
            let (s, c) = turn.sin_cos();
            let first = V2::new(c * l[0].x - s * l[0].y, s * l[0].x + c * l[0].y);
            return Some(RowVectors {
                first,
                second: l[1],
                target: PI / 20.0,
            });
        }
    }
    Some(RowVectors {
        first: l[0],
        second: l[1],
        target: t,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIN: f64 = 1e-5;
    const ANG: f64 = 1e-4;

    fn v(deg: f64) -> V2<f64> {
        let r = deg.to_radians();
        V2::new(r.cos(), r.sin())
    }

    fn spec(ty: AngleType, mode: AngleMode, value: f64, partner: Option<f64>) -> AngleSpec {
        AngleSpec {
            ty,
            mode,
            value,
            partner,
        }
    }

    #[test]
    fn creation_rules() {
        assert_eq!(
            normalise(1, 0.5, 0),
            (AngleType::Unsigned, AngleMode::Equal, true)
        );
        assert_eq!(
            normalise(0, 0.0, 1),
            (AngleType::Unsigned, AngleMode::Equal, false)
        );
        assert_eq!(
            normalise(0, 0.3, 1),
            (AngleType::EitherSense, AngleMode::AtMost, false)
        );
        assert_eq!(
            normalise(3, 0.0, 1),
            (AngleType::Directed, AngleMode::AtMost, false)
        );
    }

    #[test]
    fn wraps_follow_fmod() {
        assert_eq!(wrap_two_pi(-0.5), TAU - 0.5);
        assert!((wrap_pi(1.5 * PI) + 0.5 * PI).abs() < 1e-15);
        assert_eq!(wrap_pi(PI), PI);
    }

    #[test]
    fn a_directed_right_angle_tells_the_sides_apart() {
        let s = spec(AngleType::Directed, AngleMode::Equal, -PI / 2.0, None);
        assert!(met(&s, v(0.0), v(-90.0), LIN, ANG));
        assert!(!met(&s, v(0.0), v(90.0), LIN, ANG));
        assert!(error(&s, v(0.0), v(90.0), LIN, ANG) > 3.0);
    }

    #[test]
    fn either_sense_accepts_antiparallel() {
        let s = spec(AngleType::EitherSense, AngleMode::Equal, 0.0, None);
        assert!(met(&s, v(10.0), v(190.0), LIN, ANG));
        assert!(error(&s, v(10.0), v(190.0), LIN, ANG) < 1e-12);
        let u = spec(AngleType::Unsigned, AngleMode::Equal, 0.0, None);
        assert!(!met(&u, v(10.0), v(190.0), LIN, ANG));
    }

    #[test]
    fn a_band_measures_to_the_nearer_limit() {
        let tol = 10.0 * ANG;
        let upper = spec(
            AngleType::Directed,
            AngleMode::AtMost,
            PI - tol,
            Some(tol - PI),
        );
        assert_eq!(error(&upper, v(0.0), v(90.0), LIN, ANG), 0.0);
        let e = error(&upper, v(0.0), v(180.0), LIN, ANG);
        assert!((e - tol).abs() < 1e-9, "{e}");
    }

    #[test]
    fn a_met_bound_has_no_row() {
        let s = spec(AngleType::EitherSense, AngleMode::AtMost, 1.0, None);
        let l = [v(0.0), v(30.0)];
        assert!(row_vectors(&s, l, l, LIN, ANG).is_none());
        let r = row_vectors(&s, [v(0.0), v(80.0)], [v(0.0), v(80.0)], LIN, ANG).unwrap();
        assert_eq!(r.target, 1.0);
    }

    #[test]
    fn a_parallel_row_is_the_cross_product() {
        let s = spec(AngleType::EitherSense, AngleMode::Equal, 0.0, None);
        let r = row_vectors(&s, [v(0.0), v(5.0)], [v(0.0), v(5.0)], LIN, ANG).unwrap();
        assert_eq!(r.target, PI / 2.0);
        assert!((r.second.x + v(5.0).y).abs() < 1e-15);
    }
}
