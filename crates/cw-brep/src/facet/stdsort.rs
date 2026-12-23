//! The introsort the faceter's grid-line cap uses to order spans. Elements that compare
//! equal keep the order this particular algorithm leaves them in, and the cap's result
//! depends on that order, so it is reproduced step by step: insertion sort for up to 32
//! elements, otherwise quicksort partitions around a median-of-three (a ninther above 40
//! elements), falling back to heap sort once the division budget is spent.

const INSERTION_MAX: usize = 32;

/// Sorts `v` ascending under the strict ordering `less`.
pub fn sort_by<T: Copy>(v: &mut [T], less: &impl Fn(&T, &T) -> bool) {
    let n = v.len() as isize;
    sort_range(v, 0, v.len(), n, less);
}

fn sort_range<T: Copy>(
    v: &mut [T],
    mut first: usize,
    mut last: usize,
    mut ideal: isize,
    less: &impl Fn(&T, &T) -> bool,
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

fn insertion_sort<T: Copy>(v: &mut [T], first: usize, last: usize, less: &impl Fn(&T, &T) -> bool) {
    if first == last {
        return;
    }
    let mut mid = first + 1;
    while mid != last {
        let val = v[mid];
        if less(&val, &v[first]) {
            v.copy_within(first..mid, first + 1);
            v[first] = val;
        } else {
            let mut hole = mid;
            while less(&val, &v[hole - 1]) {
                v[hole] = v[hole - 1];
                hole -= 1;
            }
            v[hole] = val;
        }
        mid += 1;
    }
}

fn med3<T: Copy>(v: &mut [T], a: usize, b: usize, c: usize, less: &impl Fn(&T, &T) -> bool) {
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

fn guess_median<T: Copy>(
    v: &mut [T],
    first: usize,
    mid: usize,
    last: usize,
    less: &impl Fn(&T, &T) -> bool,
) {
    let count = last - first;
    if count > 40 {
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

fn partition<T: Copy>(
    v: &mut [T],
    first: usize,
    last: usize,
    less: &impl Fn(&T, &T) -> bool,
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

fn push_heap_by_index<T: Copy>(
    v: &mut [T],
    first: usize,
    mut hole: usize,
    top: usize,
    val: T,
    less: &impl Fn(&T, &T) -> bool,
) {
    while top < hole {
        let idx = (hole - 1) >> 1;
        if !less(&v[first + idx], &val) {
            break;
        }
        v[first + hole] = v[first + idx];
        hole = idx;
    }
    v[first + hole] = val;
}

fn pop_heap_hole_by_index<T: Copy>(
    v: &mut [T],
    first: usize,
    mut hole: usize,
    bottom: usize,
    val: T,
    less: &impl Fn(&T, &T) -> bool,
) {
    let top = hole;
    let mut idx = hole;
    let max_non_leaf = (bottom.wrapping_sub(1)) >> 1;
    while bottom > 0 && idx < max_non_leaf {
        idx = 2 * idx + 2;
        if less(&v[first + idx], &v[first + idx - 1]) {
            idx -= 1;
        }
        v[first + hole] = v[first + idx];
        hole = idx;
    }
    if bottom > 0 && idx == max_non_leaf && bottom.is_multiple_of(2) {
        v[first + hole] = v[first + bottom - 1];
        hole = bottom - 1;
    }
    push_heap_by_index(v, first, hole, top, val, less);
}

fn make_heap<T: Copy>(v: &mut [T], first: usize, last: usize, less: &impl Fn(&T, &T) -> bool) {
    let bottom = last - first;
    let mut hole = bottom >> 1;
    while hole > 0 {
        hole -= 1;
        let val = v[first + hole];
        pop_heap_hole_by_index(v, first, hole, bottom, val, less);
    }
}

fn sort_heap<T: Copy>(v: &mut [T], first: usize, mut last: usize, less: &impl Fn(&T, &T) -> bool) {
    while last - first >= 2 {
        last -= 1;
        let val = v[last];
        v[last] = v[first];
        pop_heap_hole_by_index(v, first, 0, last - first, val, less);
    }
}
