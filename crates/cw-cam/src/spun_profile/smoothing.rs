//! Profile smoothing: merging runs of short pieces of a closed profile into longer lines and
//! arcs that stay within a tolerance of the original corner points.

use super::subdivision::ProfileEntity;

type V2 = [f64; 2];

/// True when every start point of `p[first..=last]` lies within `tol` of the chord from the
/// start of `p[first]` to the start of `p[last]`.
#[must_use]
pub fn line_fits_points(p: &[ProfileEntity], first: usize, last: usize, tol: f64) -> bool {
    let a = p[first].start();
    let b = p[last].start();
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let mut i = first;
    loop {
        let q = p[i].start();
        let t = ((q[1] - a[1]) * dy + (q[0] - a[0]) * dx) / (dx * dx + dy * dy);
        let f: V2 = [dx * t + a[0], dy * t + a[1]];
        let (ux, uy) = (a[0] - f[0], a[1] - f[1]);
        let d = if uy * uy + ux * ux <= 0.0
            || (b[1] - f[1]) * (b[1] - f[1]) + (b[0] - f[0]) * (b[0] - f[0]) <= 0.0
            || 0.0 <= (f[1] - b[1]) * uy + (f[0] - b[0]) * ux
        {
            ((f[1] - q[1]) * (f[1] - q[1]) + (f[0] - q[0]) * (f[0] - q[0])).sqrt()
        } else {
            let da = ((a[1] - q[1]) * (a[1] - q[1]) + (a[0] - q[0]) * (a[0] - q[0])).sqrt();
            let db = ((b[1] - q[1]) * (b[1] - q[1]) + (b[0] - q[0]) * (b[0] - q[0])).sqrt();
            if db <= da { db } else { da }
        };
        if tol < d {
            return false;
        }
        if i == last {
            return true;
        }
        i += 1;
    }
}

/// Replace each longest run of straight pieces whose corners stay within `tol` of a single
/// chord by that chord; arcs are kept.
pub fn fit_lines(p: &mut Vec<ProfileEntity>, tol: f64) {
    let n = p.len();
    let mut out = Vec::with_capacity(n);
    let is_arc = |e: &ProfileEntity| matches!(e, ProfileEntity::Arc { .. });
    let mut i = 0;
    while i < n {
        if is_arc(&p[i]) || i + 1 == n {
            out.push(p[i]);
            i += 1;
            continue;
        }
        let mut last = i;
        let mut k = i + 1;
        while !is_arc(&p[last]) {
            if !line_fits_points(p, i, k, tol) {
                break;
            }
            last = k;
            k += 1;
            if k == n {
                break;
            }
        }
        if last == i {
            out.push(p[i]);
            i += 1;
        } else {
            out.push(ProfileEntity::Line {
                start: p[i].start(),
                end: p[last].start(),
            });
            i = last;
        }
    }
    *p = out;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(a: V2, b: V2) -> ProfileEntity {
        ProfileEntity::Line { start: a, end: b }
    }

    #[test]
    fn nearly_collinear_corners_merge_into_one_chord() {
        let mut p = vec![
            line([0.0, 0.0], [1.0, 0.0005]),
            line([1.0, 0.0005], [2.0, 0.0]),
            line([2.0, 0.0], [2.0, 1.0]),
            line([2.0, 1.0], [0.0, 0.0]),
        ];
        fit_lines(&mut p, 0.001);
        assert_eq!(
            p,
            vec![
                line([0.0, 0.0], [2.0, 0.0]),
                line([2.0, 0.0], [2.0, 1.0]),
                line([2.0, 1.0], [0.0, 0.0]),
            ]
        );
    }
}
