//! The C runtime's `qsort`, which the kernel sorts with. It is not stable: where the comparison
//! finds two elements equal, their order afterwards is the order this algorithm leaves them in,
//! so a port has to follow it step for step.
//!
//! Ranges of more than eight elements are split around the median of their first, middle and
//! last elements; smaller ranges are sorted by repeatedly moving the largest element to the end.

use std::cmp::Ordering;

/// Ranges this long or shorter are sorted by selection.
const CUTOFF: usize = 8;

/// Sorts `v` as the C runtime's `qsort` does with the comparison `cmp`.
pub(crate) fn qsort<T>(v: &mut [T], mut cmp: impl FnMut(&T, &T) -> Ordering) {
    if v.len() < 2 {
        return;
    }
    let mut stack: Vec<(usize, usize)> = Vec::new();
    let mut lo = 0usize;
    let mut hi = v.len() - 1;
    loop {
        let size = hi - lo + 1;
        if size <= CUTOFF {
            shortsort(v, lo, hi, &mut cmp);
        } else {
            let mut mid = lo + size / 2;
            if cmp(&v[lo], &v[mid]) == Ordering::Greater {
                v.swap(lo, mid);
            }
            if cmp(&v[lo], &v[hi]) == Ordering::Greater {
                v.swap(lo, hi);
            }
            if cmp(&v[mid], &v[hi]) == Ordering::Greater {
                v.swap(mid, hi);
            }
            let mut loguy = lo;
            // Signed: the runtime's pointer can step one element below `lo`.
            let mut higuy = hi as isize;
            let at = |i: isize| usize::try_from(i).unwrap_or(0);
            loop {
                if mid > loguy {
                    loop {
                        loguy += 1;
                        if !(loguy < mid && cmp(&v[loguy], &v[mid]) != Ordering::Greater) {
                            break;
                        }
                    }
                }
                if mid <= loguy {
                    loop {
                        loguy += 1;
                        if !(loguy <= hi && cmp(&v[loguy], &v[mid]) != Ordering::Greater) {
                            break;
                        }
                    }
                }
                loop {
                    higuy -= 1;
                    if !(higuy > mid as isize && cmp(&v[at(higuy)], &v[mid]) == Ordering::Greater) {
                        break;
                    }
                }
                if higuy < loguy as isize {
                    break;
                }
                v.swap(loguy, at(higuy));
                if mid as isize == higuy {
                    mid = loguy;
                }
            }
            higuy += 1;
            if (mid as isize) < higuy {
                loop {
                    higuy -= 1;
                    if !(higuy > mid as isize && cmp(&v[at(higuy)], &v[mid]) == Ordering::Equal) {
                        break;
                    }
                }
            }
            if mid as isize >= higuy {
                loop {
                    higuy -= 1;
                    if !(higuy > lo as isize && cmp(&v[at(higuy)], &v[mid]) == Ordering::Equal) {
                        break;
                    }
                }
            }
            let left = higuy - lo as isize;
            let right = hi as isize - loguy as isize;
            if left >= right {
                if (lo as isize) < higuy {
                    stack.push((lo, at(higuy)));
                }
                if loguy < hi {
                    lo = loguy;
                    continue;
                }
            } else {
                if loguy < hi {
                    stack.push((loguy, hi));
                }
                if (lo as isize) < higuy {
                    hi = at(higuy);
                    continue;
                }
            }
        }
        match stack.pop() {
            Some((l, h)) => {
                lo = l;
                hi = h;
            }
            None => return,
        }
    }
}

/// Moves the largest element of `v[lo..=hi]` to the end, then repeats on the rest.
fn shortsort<T>(v: &mut [T], lo: usize, mut hi: usize, cmp: &mut impl FnMut(&T, &T) -> Ordering) {
    while hi > lo {
        let mut max = lo;
        for p in lo + 1..=hi {
            if cmp(&v[p], &v[max]) == Ordering::Greater {
                max = p;
            }
        }
        v.swap(max, hi);
        hi -= 1;
    }
}

#[cfg(test)]
mod tests {
    use super::qsort;

    #[test]
    fn sorts_like_any_sort_by_value() {
        let mut seed = 12345u64;
        for n in 0..200 {
            let mut v: Vec<i64> = (0..n)
                .map(|_| {
                    seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                    ((seed >> 33) % 17) as i64
                })
                .collect();
            let mut w = v.clone();
            qsort(&mut v, |a, b| a.cmp(b));
            w.sort();
            assert_eq!(v, w);
        }
    }

    #[test]
    fn small_ranges_move_the_largest_to_the_end() {
        // Selection keeps the first of equal largest elements as `max`, so equal elements end
        // up reversed relative to each other.
        let mut v = [(1, 'a'), (1, 'b'), (0, 'c')];
        qsort(&mut v, |a, b| a.0.cmp(&b.0));
        assert_eq!(v, [(0, 'c'), (1, 'b'), (1, 'a')]);
    }
}
