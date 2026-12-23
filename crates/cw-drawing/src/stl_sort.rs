//! The unstable introsort and the stable merge sort the engine orders its lists with.
//!
//! Where the order of equal elements is observable (actions that start together, explode
//! leaves with equal keys) the result must match element for element, so this is a direct
//! port of the C++ standard-library `sort` and `stable_sort` of the Microsoft toolchain (Apache-2.0 WITH
//! LLVM-exception): insertion sort for ranges of at most 32 elements, otherwise quicksort
//! with a median-of-three pivot (a ninther above 40 elements) and three-way partitioning,
//! recursing into the smaller side, with a heap-sort fallback once the division budget
//! (`n`, then `budget/2 + budget/4` per level) runs out.

/// Ranges of at most this many elements are insertion-sorted (stable).
const INSERTION_MAX: usize = 32;

/// Sorts `v` so that `less` holds between neighbours, reproducing the reference sort's
/// placement of equal elements exactly.
pub fn sort_by<T, F: FnMut(&T, &T) -> bool>(v: &mut [T], mut less: F) {
    let n = v.len();
    sort_range(v, 0, n, n as isize, &mut less);
}

fn sort_range<T, F: FnMut(&T, &T) -> bool>(
    v: &mut [T],
    mut first: usize,
    mut last: usize,
    mut ideal: isize,
    less: &mut F,
) {
    loop {
        if last - first <= INSERTION_MAX {
            insertion_sort(v, first, last, less);
            return;
        }
        if ideal <= 0 {
            make_heap(v, first, last, less);
            sort_heap(v, first, last, less);
            return;
        }
        let (mid_first, mid_last) = partition(v, first, last, less);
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

fn insertion_sort<T, F: FnMut(&T, &T) -> bool>(
    v: &mut [T],
    first: usize,
    last: usize,
    less: &mut F,
) {
    if first == last {
        return;
    }
    for mid in first + 1..last {
        if less(&v[mid], &v[first]) {
            v[first..=mid].rotate_right(1);
        } else {
            let mut hole = mid;
            while less(&v[hole], &v[hole - 1]) {
                v.swap(hole, hole - 1);
                hole -= 1;
            }
        }
    }
}

fn med3<T, F: FnMut(&T, &T) -> bool>(v: &mut [T], a: usize, b: usize, c: usize, less: &mut F) {
    if less(&v[b], &v[a]) {
        v.swap(b, a);
    }
    if less(&v[c], &v[b]) {
        v.swap(c, b);
        if less(&v[b], &v[a]) {
            v.swap(b, a);
        }
    }
}

fn guess_median<T, F: FnMut(&T, &T) -> bool>(
    v: &mut [T],
    first: usize,
    mid: usize,
    last: usize,
    less: &mut F,
) {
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

/// Three-way partition of `[first, last)` around a guessed median; returns the range of
/// elements equal to the pivot.
fn partition<T, F: FnMut(&T, &T) -> bool>(
    v: &mut [T],
    first: usize,
    last: usize,
    less: &mut F,
) -> (usize, usize) {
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
            if plast != gfirst {
                v.swap(pfirst, plast);
            }
            plast += 1;
            v.swap(pfirst, gfirst);
            pfirst += 1;
            gfirst += 1;
        } else if gfirst == last {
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

/// Moves the hole at `hole` (relative to `base`) up towards `top` until `val` fits there.
fn push_heap_by_index<T, F: FnMut(&T, &T) -> bool>(
    v: &mut [T],
    base: usize,
    mut hole: usize,
    top: usize,
    less: &mut F,
) {
    // The value to place sits at `hole`; it is moved up by swapping with its parents.
    while top < hole {
        let idx = (hole - 1) >> 1;
        if !less(&v[base + idx], &v[base + hole]) {
            break;
        }
        v.swap(base + idx, base + hole);
        hole = idx;
    }
}

/// Percolates the hole at `hole` down to the bottom of a heap of `bottom` elements, always
/// following the larger child, then pushes the held value back up. The held value is the
/// element at `hole` on entry.
fn pop_heap_hole_by_index<T, F: FnMut(&T, &T) -> bool>(
    v: &mut [T],
    base: usize,
    mut hole: usize,
    bottom: usize,
    less: &mut F,
) {
    let top = hole;
    let mut idx = hole;
    let max_non_leaf = if bottom == 0 { 0 } else { (bottom - 1) >> 1 };
    while idx < max_non_leaf {
        idx = 2 * idx + 2;
        if less(&v[base + idx], &v[base + idx - 1]) {
            idx -= 1;
        }
        v.swap(base + hole, base + idx);
        hole = idx;
    }
    if idx == max_non_leaf && bottom.is_multiple_of(2) && bottom > 0 {
        v.swap(base + hole, base + bottom - 1);
        hole = bottom - 1;
    }
    push_heap_by_index(v, base, hole, top, less);
}

fn make_heap<T, F: FnMut(&T, &T) -> bool>(v: &mut [T], first: usize, last: usize, less: &mut F) {
    let bottom = last - first;
    let mut hole = bottom >> 1;
    while 0 < hole {
        hole -= 1;
        pop_heap_hole_by_index(v, first, hole, bottom, less);
    }
}

fn sort_heap<T, F: FnMut(&T, &T) -> bool>(
    v: &mut [T],
    first: usize,
    mut last: usize,
    less: &mut F,
) {
    while 2 <= last - first {
        last -= 1;
        // The last element is held; the top moves to the end, then the held value is
        // percolated in from the top.
        v.swap(first, last);
        pop_heap_hole_by_index(v, first, 0, last - first, less);
    }
}

/// Sorts `v` with the reference stable sort: insertion sort for at most 32 elements,
/// otherwise each half (the first one rounded up) is sorted by insertion-sorting runs of 32
/// and merging runs pairwise through a buffer of half the length, and the halves are then
/// merged in place through that buffer. Only the comparisons the reference makes are made,
/// so a `less` that is not a strict weak order gives the same result as there.
pub fn stable_sort_by<T: Clone, F: FnMut(&T, &T) -> bool>(v: &mut [T], mut less: F) {
    let n = v.len();
    if n <= INSERTION_MAX {
        insertion_sort(v, 0, n, &mut less);
        return;
    }
    let half = n / 2;
    let mid = n - half;
    let mut temp = Vec::with_capacity(mid);
    buffered_merge_sort(v, 0, mid, &mut temp, &mut less);
    buffered_merge_sort(v, mid, n, &mut temp, &mut less);
    inplace_merge(v, 0, mid, n, &mut temp, &mut less);
}

/// Insertion-sorts runs of 32, then merges runs pairwise into the buffer and back until one
/// run is left; the passes always come in pairs, so the result ends up in `v`.
fn buffered_merge_sort<T: Clone, F: FnMut(&T, &T) -> bool>(
    v: &mut [T],
    first: usize,
    last: usize,
    temp: &mut Vec<T>,
    less: &mut F,
) {
    let count = last - first;
    let mut start = first;
    while last - start > INSERTION_MAX {
        insertion_sort(v, start, start + INSERTION_MAX, less);
        start += INSERTION_MAX;
    }
    insertion_sort(v, start, last, less);
    if count <= INSERTION_MAX {
        return;
    }
    let mut chunk = INSERTION_MAX;
    loop {
        let merged = chunked_merge(&v[first..last], chunk, less);
        temp.clear();
        temp.extend(merged);
        chunk *= 2;
        let back = chunked_merge(temp, chunk, less);
        v[first..last].clone_from_slice(&back);
        chunk *= 2;
        if count <= chunk {
            return;
        }
    }
}

/// One merge pass: adjacent runs of `chunk` merged pairwise, a trailing single run copied.
fn chunked_merge<T: Clone, F: FnMut(&T, &T) -> bool>(
    src: &[T],
    chunk: usize,
    less: &mut F,
) -> Vec<T> {
    let mut out = Vec::with_capacity(src.len());
    let mut first = 0;
    let mut count = src.len();
    while chunk < count {
        let mid = first + chunk;
        let end = mid + chunk.min(count - chunk);
        let (mut l, mut r) = (first, mid);
        loop {
            if less(&src[r], &src[l]) {
                out.push(src[r].clone());
                r += 1;
                if r == end {
                    out.extend_from_slice(&src[l..mid]);
                    break;
                }
            } else {
                out.push(src[l].clone());
                l += 1;
                if l == mid {
                    out.extend_from_slice(&src[r..end]);
                    break;
                }
            }
        }
        count -= end - first;
        first = end;
    }
    out.extend_from_slice(&src[first..]);
    out
}

/// Merges the sorted `[first, mid)` and `[mid, last)` in place: leading elements already in
/// place and trailing ones above the left run's highest are skipped, a single element left on
/// either side is rotated into place, otherwise the shorter run (the left one on a tie) goes
/// through the buffer.
fn inplace_merge<T: Clone, F: FnMut(&T, &T) -> bool>(
    v: &mut [T],
    mut first: usize,
    mid: usize,
    mut last: usize,
    temp: &mut Vec<T>,
    less: &mut F,
) {
    if mid == last {
        return;
    }
    loop {
        if first == mid {
            return;
        }
        if less(&v[mid], &v[first]) {
            break;
        }
        first += 1;
    }
    let highest = mid - 1;
    loop {
        last -= 1;
        if mid == last {
            v[first..=mid].rotate_right(1);
            return;
        }
        if less(&v[last], &v[highest]) {
            break;
        }
    }
    last += 1;
    let (count1, count2) = (mid - first, last - mid);
    if count1 == 1 {
        v[first..last].rotate_left(1);
    } else if count1 <= count2 {
        merge_buffer_left(v, first, mid, last, temp, less);
    } else {
        merge_buffer_right(v, first, mid, last, temp, less);
    }
}

/// The left run goes to the buffer and is merged forwards; the right run's first element is
/// known to come first.
fn merge_buffer_left<T: Clone, F: FnMut(&T, &T) -> bool>(
    v: &mut [T],
    first: usize,
    mut mid: usize,
    last: usize,
    temp: &mut Vec<T>,
    less: &mut F,
) {
    temp.clear();
    temp.extend_from_slice(&v[first..mid]);
    let mut out = first;
    let mut left = 0;
    v[out] = v[mid].clone();
    out += 1;
    mid += 1;
    while mid != last {
        if less(&v[mid], &temp[left]) {
            v[out] = v[mid].clone();
            mid += 1;
        } else {
            v[out] = temp[left].clone();
            left += 1;
            if left == temp.len() {
                return;
            }
        }
        out += 1;
    }
    v[out..last].clone_from_slice(&temp[left..]);
}

/// The right run goes to the buffer and is merged backwards; the left run's highest element
/// is known to come last, and once one buffered element is left it goes to the front
/// unasked.
fn merge_buffer_right<T: Clone, F: FnMut(&T, &T) -> bool>(
    v: &mut [T],
    first: usize,
    mid: usize,
    last: usize,
    temp: &mut Vec<T>,
    less: &mut F,
) {
    temp.clear();
    temp.extend_from_slice(&v[mid..last]);
    let mut dest = last - 1;
    v[dest] = v[mid - 1].clone();
    let mut left = mid - 2;
    let mut right = temp.len() - 1;
    loop {
        if less(&temp[right], &v[left]) {
            dest -= 1;
            v[dest] = v[left].clone();
            if left == first {
                v[first..dest].clone_from_slice(&temp[..=right]);
                return;
            }
            left -= 1;
        } else {
            dest -= 1;
            v[dest] = temp[right].clone();
            right -= 1;
            if right == 0 {
                for i in (first..=left).rev() {
                    v[i + 1] = v[i].clone();
                }
                v[first] = temp[0].clone();
                return;
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn small_ranges_keep_equal_elements_in_order() {
        let mut v: Vec<(i32, usize)> = (0..32).map(|i| (i % 3, i as usize)).collect();
        sort_by(&mut v, |a, b| a.0 < b.0);
        for w in v.windows(2) {
            assert!(w[0].0 < w[1].0 || (w[0].0 == w[1].0 && w[0].1 < w[1].1));
        }
    }

    #[test]
    fn large_ranges_are_sorted() {
        let mut seed = 12345u64;
        let mut v: Vec<u32> = (0..5000)
            .map(|_| {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
                (seed >> 40) as u32 % 97
            })
            .collect();
        let mut expected = v.clone();
        expected.sort_unstable();
        sort_by(&mut v, |a, b| a < b);
        assert_eq!(v, expected);
    }

    #[test]
    fn equal_keys_above_the_insertion_limit_follow_the_partition() {
        // 33 equal keys: one partition step gathers everything into the pivot range and
        // leaves the order unchanged.
        let mut v: Vec<(u8, usize)> = (0..33).map(|i| (0, i)).collect();
        sort_by(&mut v, |a, b| a.0 < b.0);
        assert_eq!(
            v.iter().map(|x| x.1).collect::<Vec<_>>(),
            (0..33).collect::<Vec<_>>()
        );
    }

    #[test]
    fn heap_fallback_sorts() {
        let mut v: Vec<i32> = (0..100).rev().collect();
        make_heap(&mut v, 0, 100, &mut |a: &i32, b: &i32| a < b);
        sort_heap(&mut v, 0, 100, &mut |a: &i32, b: &i32| a < b);
        assert_eq!(v, (0..100).collect::<Vec<_>>());
    }
}
