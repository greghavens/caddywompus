//! Unstable sorting with a fixed, documented element order.
//!
//! Several results of this crate depend on how a sort orders elements that
//! compare equal (polygon clipping event order, router pin order). Rust's
//! `sort_unstable_by` gives no such guarantee, so this module implements one
//! specific introsort and uses it wherever tie order is observable:
//!
//! * ranges of 32 or fewer elements are sorted by insertion sort, which keeps
//!   equal elements in input order;
//! * larger ranges are partitioned around a median guess (median of three, or
//!   Tukey's ninther above 40 elements) into less / equal / greater parts, and
//!   the smaller side is recursed into;
//! * after 1.5·log2(n) partitioning rounds a range falls back to heap sort.
//!
//! `less(a, b)` must be a strict weak ordering ("a sorts before b").

/// Sorts `v` in place with the introsort described in the module docs.
pub fn sort_by<T, F>(v: &mut [T], mut less: F)
where
    F: FnMut(&T, &T) -> bool,
{
    let n = v.len() as isize;
    sort_range(v, 0, v.len(), n, &mut less);
}

const ISORT_MAX: usize = 32;

fn sort_range<T, F>(v: &mut [T], mut first: usize, mut last: usize, mut ideal: isize, less: &mut F)
where
    F: FnMut(&T, &T) -> bool,
{
    loop {
        if last - first <= ISORT_MAX {
            insertion_sort(v, first, last, less);
            return;
        }
        if ideal <= 0 {
            heap_sort(v, first, last, less);
            return;
        }
        let (mid_first, mid_last) = partition_by_median_guess(v, first, last, less);
        ideal = (ideal >> 1) + (ideal >> 2);
        if mid_first - first < last - mid_last {
            sort_range(v, first, mid_first, ideal, less);
            first = mid_last;
        } else {
            sort_range(v, mid_last, last, ideal, less);
            last = mid_first;
        }
    }
}

fn insertion_sort<T, F>(v: &mut [T], first: usize, last: usize, less: &mut F)
where
    F: FnMut(&T, &T) -> bool,
{
    if first == last {
        return;
    }
    let mut mid = first + 1;
    while mid != last {
        if less(&v[mid], &v[first]) {
            // New earliest element: rotate it to the front.
            v[first..=mid].rotate_right(1);
        } else {
            let mut hole = mid;
            while less(&v[hole], &v[hole - 1]) {
                v.swap(hole, hole - 1);
                hole -= 1;
            }
        }
        mid += 1;
    }
}

fn med3<T, F>(v: &mut [T], first: usize, mid: usize, last: usize, less: &mut F)
where
    F: FnMut(&T, &T) -> bool,
{
    if less(&v[mid], &v[first]) {
        v.swap(mid, first);
    }
    if less(&v[last], &v[mid]) {
        v.swap(last, mid);
        if less(&v[mid], &v[first]) {
            v.swap(mid, first);
        }
    }
}

fn guess_median<T, F>(v: &mut [T], first: usize, mid: usize, last: usize, less: &mut F)
where
    F: FnMut(&T, &T) -> bool,
{
    let count = last - first;
    if 40 < count {
        let step = (count + 1) >> 3;
        let two_step = step << 1;
        med3(v, first, first + step, first + two_step, less);
        med3(v, mid - step, mid, mid + step, less);
        med3(v, last - two_step, last - step, last, less);
        med3(v, first + step, mid, last - step, less);
    } else {
        med3(v, first, mid, last, less);
    }
}

/// Three-way partition; returns the `[pfirst, plast)` range of elements equal
/// to the pivot.
fn partition_by_median_guess<T, F>(
    v: &mut [T],
    first: usize,
    last: usize,
    less: &mut F,
) -> (usize, usize)
where
    F: FnMut(&T, &T) -> bool,
{
    let mid = first + ((last - first) >> 1);
    guess_median(v, first, mid, last - 1, less);
    let mut pfirst = mid;
    let mut plast = pfirst + 1;

    while first < pfirst && !less(&v[pfirst - 1], &v[pfirst]) && !less(&v[pfirst], &v[pfirst - 1]) {
        pfirst -= 1;
    }
    while plast < last && !less(&v[plast], &v[pfirst]) && !less(&v[pfirst], &v[plast]) {
        plast += 1;
    }

    let mut gfirst = plast;
    let mut glast = pfirst;

    loop {
        while gfirst < last {
            if less(&v[pfirst], &v[gfirst]) {
            } else if less(&v[gfirst], &v[pfirst]) {
                break;
            } else if plast != gfirst {
                v.swap(plast, gfirst);
                plast += 1;
            } else {
                plast += 1;
            }
            gfirst += 1;
        }
        while first < glast {
            if less(&v[glast - 1], &v[pfirst]) {
            } else if less(&v[pfirst], &v[glast - 1]) {
                break;
            } else {
                pfirst -= 1;
                if pfirst != glast - 1 {
                    v.swap(pfirst, glast - 1);
                }
            }
            glast -= 1;
        }
        if glast == first && gfirst == last {
            return (pfirst, plast);
        }
        if glast == first {
            // No room at the bottom: rotate the pivot upward.
            if plast != gfirst {
                v.swap(pfirst, plast);
            }
            plast += 1;
            v.swap(pfirst, gfirst);
            pfirst += 1;
            gfirst += 1;
        } else if gfirst == last {
            // No room at the top: rotate the pivot downward.
            glast -= 1;
            pfirst -= 1;
            if glast != pfirst {
                v.swap(glast, pfirst);
            }
            plast -= 1;
            v.swap(pfirst, plast);
        } else {
            glast -= 1;
            v.swap(gfirst, glast);
            gfirst += 1;
        }
    }
}

/// Moves the hole at `hole` down to the larger child chain, then pushes
/// `val` (held at index `val_at` outside `[first, first + bottom)`) back up.
fn pop_heap_hole_by_index<T, F>(
    v: &mut [T],
    first: usize,
    mut hole: usize,
    bottom: usize,
    val: T,
    less: &mut F,
) where
    F: FnMut(&T, &T) -> bool,
    T: Clone,
{
    let top = hole;
    let mut idx = hole;
    let max_non_leaf = if bottom == 0 { 0 } else { (bottom - 1) >> 1 };
    while idx < max_non_leaf {
        idx = 2 * idx + 2;
        if less(&v[first + idx], &v[first + idx - 1]) {
            idx -= 1;
        }
        v[first + hole] = v[first + idx].clone();
        hole = idx;
    }
    if idx == max_non_leaf && bottom.is_multiple_of(2) {
        v[first + hole] = v[first + bottom - 1].clone();
        hole = bottom - 1;
    }
    push_heap_by_index(v, first, hole, top, val, less);
}

fn push_heap_by_index<T, F>(
    v: &mut [T],
    first: usize,
    mut hole: usize,
    top: usize,
    val: T,
    less: &mut F,
) where
    F: FnMut(&T, &T) -> bool,
    T: Clone,
{
    while top < hole {
        let idx = (hole - 1) >> 1;
        if !less(&v[first + idx], &val) {
            break;
        }
        v[first + hole] = v[first + idx].clone();
        hole = idx;
    }
    v[first + hole] = val;
}

/// Runs make_heap followed by sort_heap over `v[first..last]` by permuting
/// indices, then applies the permutation.
fn heap_sort<T, F>(v: &mut [T], first: usize, last: usize, less: &mut F)
where
    F: FnMut(&T, &T) -> bool,
{
    let len = last - first;
    let mut perm: Vec<usize> = (first..last).collect();
    {
        let mut ilt = |a: &usize, b: &usize| less(&v[*a], &v[*b]);
        // make_heap
        let bottom = len;
        let mut hole = bottom >> 1;
        while 0 < hole {
            hole -= 1;
            let val = perm[hole];
            pop_heap_hole_by_index(&mut perm, 0, hole, bottom, val, &mut ilt);
        }
        // sort_heap
        let mut l = len;
        while l >= 2 {
            l -= 1;
            let val = perm[l];
            perm[l] = perm[0];
            pop_heap_hole_by_index(&mut perm, 0, 0, l, val, &mut ilt);
        }
    }
    apply_permutation(v, first, &perm);
}

/// Reorders `v[first..first+perm.len()]` so position `i` receives the element
/// that was at `perm[i]`.
fn apply_permutation<T>(v: &mut [T], first: usize, perm: &[usize]) {
    let mut src_of: Vec<usize> = perm.iter().map(|p| p - first).collect();
    for i in 0..src_of.len() {
        if src_of[i] == usize::MAX {
            continue;
        }
        let mut cur = i;
        loop {
            let src = src_of[cur];
            src_of[cur] = usize::MAX;
            if src == i {
                break;
            }
            v.swap(first + cur, first + src);
            cur = src;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sorted_with_tags(keys: &[i32]) -> Vec<(i32, usize)> {
        let mut v: Vec<(i32, usize)> = keys.iter().copied().zip(0..).collect();
        sort_by(&mut v, |a, b| a.0 < b.0);
        v
    }

    #[test]
    fn small_ranges_keep_equal_elements_in_input_order() {
        let v = sorted_with_tags(&[3, 1, 3, 2, 1, 3]);
        assert_eq!(v, vec![(1, 1), (1, 4), (2, 3), (3, 0), (3, 2), (3, 5)]);
    }

    #[test]
    fn large_ranges_are_sorted() {
        let keys: Vec<i32> = (0..1000).map(|i| i * 7919 % 97).collect();
        let v = sorted_with_tags(&keys);
        for w in v.windows(2) {
            assert!(w[0].0 <= w[1].0);
        }
        let mut tags: Vec<usize> = v.iter().map(|x| x.1).collect();
        tags.sort();
        assert_eq!(tags, (0..1000).collect::<Vec<_>>());
    }

    #[test]
    fn a_33_element_range_partitions_around_the_median_of_three() {
        // 33 equal keys: the three-way partition puts every element in the
        // "equal" band without moving any, so input order survives.
        let v = sorted_with_tags(&[5; 33]);
        assert_eq!(
            v.iter().map(|x| x.1).collect::<Vec<_>>(),
            (0..33).collect::<Vec<_>>()
        );
        // Two keys, 33 elements: the pivot is the median of v[0], v[16], v[32].
        let keys: Vec<i32> = (0..33).map(|i| if i % 2 == 0 { 1 } else { 0 }).collect();
        let v = sorted_with_tags(&keys);
        assert!(v[..16].iter().all(|x| x.0 == 0));
        assert!(v[16..].iter().all(|x| x.0 == 1));
    }

    #[test]
    fn the_heap_fallback_sorts_and_keeps_every_element() {
        let mut v: Vec<(i32, usize)> = (0..200).map(|i| ((200 - i) % 13, i as usize)).collect();
        heap_sort(&mut v, 0, 200, &mut |a: &(i32, usize), b: &(i32, usize)| {
            a.0 < b.0
        });
        for w in v.windows(2) {
            assert!(w[0].0 <= w[1].0);
        }
        let mut tags: Vec<usize> = v.iter().map(|x| x.1).collect();
        tags.sort();
        assert_eq!(tags, (0..200).collect::<Vec<_>>());
    }
}
