//! Moving a periodic parameter into a range by whole periods, as the kernel does it.
//!
//! Each move adds or takes away whole periods: one first, then as many more as
//! `ceil(distance / period)` says, so the result is the kernel's to the last bit. The
//! returned value is the number of periods moved (negative when moved down).

/// How a parameter is moved into `[lo, hi]`: which ends count as inside, and which way it is
/// moved first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]

pub enum MapSetting {
    /// Up past `lo` (onto `lo` counts as below), then down to `hi`.
    AboveLoOpen = 0,
    /// Up to `lo`, then down to `hi`.
    Closed = 1,
    /// Up to `lo`, then down past `hi` (onto `hi` counts as above).
    HiOpen = 2,
    /// Only when outside: up past an open `lo`, or down to `hi`.
    OutsideLoOpen = 3,
    /// Only when outside: up to `lo`, or down to `hi`.
    Outside = 4,
    /// Only when outside: up to `lo`, or down past an open `hi`.
    OutsideHiOpen = 5,
    /// Down to `hi`, then up to `lo`.
    DownClosed = 6,
    /// Down to `hi`, then up past an open `lo`.
    DownLoOpen = 7,
    /// Down past an open `hi`, then up to `lo`.
    DownHiOpen = 8,
    /// Down past an open `hi`, then up past an open `lo`.
    DownOpen = 9,
    /// Only when outside, `hi` first: down to `hi`, or up to `lo`.
    OutsideDown = 10,
    /// Only when outside, `hi` first: down past an open `hi`, or up to `lo`.
    OutsideDownHiOpen = 11,
    /// Only when outside, `hi` first: down to `hi`, or up past an open `lo`.
    OutsideDownLoOpen = 12,
    /// Up past an open `lo`, then down past an open `hi`; left below `lo` it is set to `lo`.
    Open = 13,
}

/// `a / b`, which the kernel reports as an error when the quotient is not finite.
fn safe_divide(a: f64, b: f64) -> Option<f64> {
    let q = a / b;
    q.is_finite().then_some(q)
}

/// Moves `*p` up by whole periods until it is at least `lo` (the kernel's
/// `map_above_target`).
pub(crate) fn up_to(lo: f64, p: &mut f64, per: f64) -> Option<f64> {
    if lo <= *p {
        return Some(0.0);
    }
    let v = *p + per;
    *p = v;
    if v < lo {
        let n = safe_divide(lo - v, per)?.ceil();
        *p += n * per;
        return Some(n + 1.0);
    }
    Some(1.0)
}

/// Moves `*p` up by whole periods until it is above `lo`.
fn up_past(lo: f64, p: &mut f64, per: f64) -> Option<f64> {
    let mut n = up_to(lo, p, per)?;
    if *p == lo {
        n += 1.0;
        *p += per;
    }
    Some(n)
}

/// Moves `*p` down by whole periods until it is at most `hi` (the kernel's
/// `map_below_target`).
pub(crate) fn down_to(hi: f64, p: &mut f64, per: f64) -> Option<f64> {
    if *p <= hi {
        return Some(0.0);
    }
    let v = *p - per;
    *p = v;
    if hi < v {
        let n = safe_divide(v - hi, per)?.ceil();
        *p += -n * per;
        return Some(-n - 1.0);
    }
    Some(-1.0)
}

/// Moves `*p` down by whole periods until it is below `hi`.
fn down_past(hi: f64, p: &mut f64, per: f64) -> Option<f64> {
    let mut n = down_to(hi, p, per)?;
    if *p == hi {
        n += -1.0;
        *p -= per;
    }
    Some(n)
}

/// Moves `*p` into `[lo, hi]` by whole periods `per`, following `setting`. When nothing
/// moves, `*p` is left as it was (except under [`MapSetting::Open`], see there). Returns the
/// number of periods moved; `None` when the kernel would report a non-finite division.
pub fn map_into_range(lo: f64, hi: f64, p: &mut f64, per: f64, setting: MapSetting) -> Option<f64> {
    use MapSetting::*;
    let v = *p;
    let moved = match setting {
        AboveLoOpen => {
            let a = up_past(lo, p, per)?;
            down_to(hi, p, per)? + (a + 0.0)
        }
        Closed => {
            let a = up_to(lo, p, per)? + 0.0;
            down_to(hi, p, per)? + a
        }
        HiOpen => {
            let a = up_to(lo, p, per)? + 0.0;
            down_past(hi, p, per)? + a
        }
        OutsideLoOpen => {
            if lo < v {
                if v <= hi {
                    0.0
                } else {
                    down_to(hi, p, per)? + 0.0
                }
            } else {
                up_past(lo, p, per)? + 0.0
            }
        }
        Outside => {
            if v < lo {
                up_to(lo, p, per)? + 0.0
            } else if v <= hi {
                0.0
            } else {
                down_to(hi, p, per)? + 0.0
            }
        }
        OutsideHiOpen => {
            if v < lo {
                up_to(lo, p, per)? + 0.0
            } else if v < hi {
                0.0
            } else {
                down_past(hi, p, per)? + 0.0
            }
        }
        DownClosed => {
            let a = down_to(hi, p, per)? + 0.0;
            up_to(lo, p, per)? + a
        }
        DownLoOpen => {
            let a = down_to(hi, p, per)? + 0.0;
            up_past(lo, p, per)? + a
        }
        DownHiOpen => {
            let a = down_past(hi, p, per)? + 0.0;
            up_to(lo, p, per)? + a
        }
        DownOpen => {
            let a = down_past(hi, p, per)? + 0.0;
            up_past(lo, p, per)? + a
        }
        OutsideDown => {
            if hi < v {
                down_to(hi, p, per)? + 0.0
            } else if lo <= v {
                0.0
            } else {
                up_to(lo, p, per)? + 0.0
            }
        }
        OutsideDownHiOpen => {
            if hi <= v {
                down_past(hi, p, per)? + 0.0
            } else if lo <= v {
                0.0
            } else {
                up_to(lo, p, per)? + 0.0
            }
        }
        OutsideDownLoOpen => {
            if v <= hi {
                if lo < v {
                    0.0
                } else {
                    up_past(lo, p, per)? + 0.0
                }
            } else {
                down_to(hi, p, per)? + 0.0
            }
        }
        Open => {
            let a = up_past(lo, p, per)? + 0.0;
            down_past(hi, p, per)? + a
        }
    };
    if moved != 0.0 {
        return Some(moved);
    }
    *p = v;
    if setting == Open && v < lo {
        *p = lo;
    }
    Some(moved)
}

/// Moves `*p` by whole periods into `[lo, hi]`; returns whether it ends inside. A move up by
/// one period that lands further above `hi` than the start lay below `lo` (or a move down by
/// one that lands further below `lo`) is undone; a longer such move is taken back by one
/// period.
pub(crate) fn map_into_interval(lo: f64, hi: f64, p: &mut f64, per: f64) -> Option<bool> {
    let orig = *p;
    if lo <= orig && orig <= hi {
        return Some(true);
    }
    let mut moved = 0.0;
    let mut keep = false;
    if lo <= orig {
        if hi < orig {
            moved = down_to(hi, p, per)? + 0.0;
            keep = moved != 0.0;
        }
    } else {
        moved = up_to(lo, p, per)? + 0.0;
        keep = moved != 0.0;
    }
    if !keep {
        *p = orig;
    }
    if 0.0 < moved {
        let v = *p;
        if v - hi <= (lo - v) + per {
            return Some(v <= hi);
        }
        *p = if moved != 1.0 { v - per } else { orig };
        return Some(false);
    }
    if 0.0 <= moved {
        return Some(true);
    }
    let v = *p;
    if lo - v <= (v + per) - hi {
        return Some(lo <= v);
    }
    *p = if moved != -1.0 { v + per } else { orig };
    Some(false)
}

/// Moves `*p` by whole periods into the period centred on `target`.
pub fn map_near_target(target: f64, p: &mut f64, per: f64, setting: MapSetting) -> Option<f64> {
    map_into_range(target - per * 0.5, per * 0.5 + target, p, per, setting)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    #[test]
    fn moves_by_whole_periods() {
        let mut p = 7.0;
        assert_eq!(
            map_into_range(0.0, TAU, &mut p, TAU, MapSetting::DownClosed),
            Some(-1.0)
        );
        assert_eq!(p, 7.0 - TAU);
        let mut q = -20.0;
        assert_eq!(
            map_into_range(0.0, TAU, &mut q, TAU, MapSetting::DownClosed),
            Some(4.0)
        );
        assert_eq!(q, 3.0 * TAU + (-20.0 + TAU));
    }

    #[test]
    fn open_ends_move_past_the_end() {
        let mut p = 0.0;
        map_into_range(0.0, TAU, &mut p, TAU, MapSetting::AboveLoOpen);
        assert_eq!(p, TAU);
        let mut q = 0.0;
        map_into_range(0.0, TAU, &mut q, TAU, MapSetting::Closed);
        assert_eq!(q, 0.0);
    }

    #[test]
    fn near_target_centres_the_period() {
        let mut p = 6.0;
        map_near_target(0.0, &mut p, TAU, MapSetting::DownClosed);
        assert_eq!(p, 6.0 - TAU);
    }

    #[test]
    fn a_zero_period_is_a_kernel_error() {
        let mut p = 1.0;
        assert_eq!(
            map_into_range(2.0, 3.0, &mut p, 0.0, MapSetting::Closed),
            None
        );
    }
}
