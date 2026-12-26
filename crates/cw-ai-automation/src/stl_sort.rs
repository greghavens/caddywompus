//! The unstable introsort the original's sort calls run: insertion sort for runs of up
//! to 32 elements, a median-of-three (ninther above 40 elements) three-way partition,
//! and a heap sort once the recursion budget is spent. Items that compare equal end up
//! in the order this algorithm leaves them, so a list of equal-keyed items matches the
//! original only when it is sorted the same way.

/// The longest run sorted by insertion.
const INSERTION_MAX: usize = 32;

/// Sorts `items` by `less` (a strict weak order).
pub fn sort<T, F: FnMut(&T, &T) -> bool>(items: &mut Vec<T>, mut less: F) {
    let n = items.len();
    let mut order: Vec<usize> = (0..n).collect();
    {
        let mut lt = |a: usize, b: usize| less(&items[a], &items[b]);
        sort_range(&mut order, 0, n, n as isize, &mut lt);
    }
    let mut slots: Vec<Option<T>> = items.drain(..).map(Some).collect();
    items.extend(
        order
            .into_iter()
            .map(|i| slots[i].take().expect("each index once")),
    );
}

fn sort_range<F: FnMut(usize, usize) -> bool>(
    v: &mut [usize],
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

fn insertion_sort<F: FnMut(usize, usize) -> bool>(
    v: &mut [usize],
    first: usize,
    last: usize,
    less: &mut F,
) {
    if first == last {
        return;
    }
    let mut mid = first + 1;
    while mid != last {
        let val = v[mid];
        if less(val, v[first]) {
            v.copy_within(first..mid, first + 1);
            v[first] = val;
        } else {
            let mut hole = mid;
            while less(val, v[hole - 1]) {
                v[hole] = v[hole - 1];
                hole -= 1;
            }
            v[hole] = val;
        }
        mid += 1;
    }
}

fn med3<F: FnMut(usize, usize) -> bool>(
    v: &mut [usize],
    a: usize,
    b: usize,
    c: usize,
    less: &mut F,
) {
    if less(v[b], v[a]) {
        v.swap(b, a);
    }
    if less(v[c], v[b]) {
        v.swap(c, b);
        if less(v[b], v[a]) {
            v.swap(b, a);
        }
    }
}

/// `last` is the last element (inclusive).
fn guess_median<F: FnMut(usize, usize) -> bool>(
    v: &mut [usize],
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

fn partition_by_median_guess<F: FnMut(usize, usize) -> bool>(
    v: &mut [usize],
    first: usize,
    last: usize,
    less: &mut F,
) -> (usize, usize) {
    let mid = first + ((last - first) >> 1);
    guess_median(v, first, mid, last - 1, less);
    let mut pfirst = mid;
    let mut plast = pfirst + 1;
    while first < pfirst && !less(v[pfirst - 1], v[pfirst]) && !less(v[pfirst], v[pfirst - 1]) {
        pfirst -= 1;
    }
    while plast < last && !less(v[plast], v[pfirst]) && !less(v[pfirst], v[plast]) {
        plast += 1;
    }
    let mut gfirst = plast;
    let mut glast = pfirst;
    loop {
        while gfirst < last {
            if less(v[pfirst], v[gfirst]) {
            } else if less(v[gfirst], v[pfirst]) {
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
            let prev = glast - 1;
            if less(v[prev], v[pfirst]) {
            } else if less(v[pfirst], v[prev]) {
                break;
            } else {
                pfirst -= 1;
                if pfirst != prev {
                    v.swap(pfirst, prev);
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

fn push_heap_by_index<F: FnMut(usize, usize) -> bool>(
    v: &mut [usize],
    first: usize,
    mut hole: usize,
    top: usize,
    val: usize,
    less: &mut F,
) {
    while top < hole {
        let idx = (hole - 1) >> 1;
        if !less(v[first + idx], val) {
            break;
        }
        v[first + hole] = v[first + idx];
        hole = idx;
    }
    v[first + hole] = val;
}

fn pop_heap_hole_by_index<F: FnMut(usize, usize) -> bool>(
    v: &mut [usize],
    first: usize,
    mut hole: usize,
    bottom: usize,
    val: usize,
    less: &mut F,
) {
    let top = hole;
    let mut idx = hole;
    let max_non_leaf = bottom.saturating_sub(1) >> 1;
    while idx < max_non_leaf {
        idx = 2 * idx + 2;
        if less(v[first + idx], v[first + idx - 1]) {
            idx -= 1;
        }
        v[first + hole] = v[first + idx];
        hole = idx;
    }
    if idx == max_non_leaf && bottom.is_multiple_of(2) {
        v[first + hole] = v[first + bottom - 1];
        hole = bottom - 1;
    }
    push_heap_by_index(v, first, hole, top, val, less);
}

fn make_heap<F: FnMut(usize, usize) -> bool>(
    v: &mut [usize],
    first: usize,
    last: usize,
    less: &mut F,
) {
    let bottom = last - first;
    let mut hole = bottom >> 1;
    while hole > 0 {
        hole -= 1;
        let val = v[first + hole];
        pop_heap_hole_by_index(v, first, hole, bottom, val, less);
    }
}

fn sort_heap<F: FnMut(usize, usize) -> bool>(
    v: &mut [usize],
    first: usize,
    mut last: usize,
    less: &mut F,
) {
    while last - first >= 2 {
        last -= 1;
        let val = v[last];
        v[last] = v[first];
        pop_heap_hole_by_index(v, first, 0, last - first, val, less);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn short_runs_keep_equal_items_in_their_order() {
        let mut v: Vec<(i32, usize)> = vec![(-1, 0), (3, 1), (-1, 2), (7, 3), (-1, 4)];
        sort(&mut v, |a, b| a.0 > b.0);
        assert_eq!(v, vec![(7, 3), (3, 1), (-1, 0), (-1, 2), (-1, 4)]);
    }

    #[test]
    fn long_and_budget_exhausted_runs_end_sorted() {
        let mut seed = 7u32;
        for n in [33usize, 41, 100, 500] {
            let mut v: Vec<i32> = (0..n)
                .map(|_| {
                    seed = seed.wrapping_mul(1103515245).wrapping_add(12345);
                    ((seed >> 16) % 50) as i32
                })
                .collect();
            let mut expected = v.clone();
            expected.sort();
            sort(&mut v, |a, b| a < b);
            assert_eq!(v, expected);
        }
        let mut v: Vec<usize> = (0..200).rev().collect();
        let mut order: Vec<usize> = (0..200).collect();
        let mut lt = |a: usize, b: usize| v[a] < v[b];
        make_heap(&mut order, 0, 200, &mut lt);
        sort_heap(&mut order, 0, 200, &mut lt);
        let sorted: Vec<usize> = order.iter().map(|&i| v[i]).collect();
        v.sort();
        assert_eq!(sorted, v);
    }
}
