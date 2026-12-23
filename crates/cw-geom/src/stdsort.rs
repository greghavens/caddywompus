//! The introsort and merge sort the kernel and faceter use to order items. Elements that
//! compare equal keep the order these particular algorithms leave them in, and results
//! depend on that order, so it is reproduced step by step: insertion sort for up to 32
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

/// Insertion-sorts `v[a..b]` the way the stable sort's small-range pass does.
fn insertion<T: Copy>(v: &mut [T], a: usize, b: usize, less: &impl Fn(&T, &T) -> bool) {
    if a == b {
        return;
    }
    for i in a + 1..b {
        let e = v[i];
        if less(&e, &v[a]) {
            v.copy_within(a..i, a + 1);
            v[a] = e;
        } else {
            let mut j = i;
            while less(&e, &v[j - 1]) {
                v[j] = v[j - 1];
                j -= 1;
            }
            v[j] = e;
        }
    }
}

/// Merges neighbouring sorted runs of `chunk` from `src` into `dst`, the left run winning
/// ties; a run left without a partner is copied as it is.
fn chunked_merge<T: Copy>(src: &[T], dst: &mut [T], chunk: usize, less: &impl Fn(&T, &T) -> bool) {
    let mut count = src.len();
    let mut s = 0;
    let mut d = 0;
    while chunk < count {
        let mid = s + chunk;
        count -= chunk;
        let c2 = chunk.min(count);
        count -= c2;
        let end = mid + c2;
        let (mut l, mut r) = (s, mid);
        loop {
            if !less(&src[r], &src[l]) {
                dst[d] = src[l];
                d += 1;
                l += 1;
                if l == mid {
                    let n = end - r;
                    dst[d..d + n].copy_from_slice(&src[r..end]);
                    d += n;
                    break;
                }
            } else {
                dst[d] = src[r];
                d += 1;
                r += 1;
                if r == end {
                    let n = mid - l;
                    dst[d..d + n].copy_from_slice(&src[l..mid]);
                    d += n;
                    break;
                }
            }
        }
        s = end;
    }
    let n = src.len() - s;
    dst[d..d + n].copy_from_slice(&src[s..]);
}

/// Sorts `v` with the buffer `buf` (at least as long as `v`): runs of 32 by insertion,
/// then merges back and forth between the two.
fn buffered_merge_sort<T: Copy>(v: &mut [T], buf: &mut [T], less: &impl Fn(&T, &T) -> bool) {
    let n = v.len();
    let mut a = 0;
    while INSERTION_MAX < n - a {
        insertion(v, a, a + INSERTION_MAX, less);
        a += INSERTION_MAX;
    }
    insertion(v, a, n, less);
    if n <= INSERTION_MAX {
        return;
    }
    let buf = &mut buf[..n];
    chunked_merge(v, buf, INSERTION_MAX, less);
    chunked_merge(buf, v, INSERTION_MAX * 2, less);
    let mut chunk = INSERTION_MAX * 4;
    if n <= chunk {
        return;
    }
    loop {
        chunked_merge(v, buf, chunk, less);
        chunked_merge(buf, v, chunk * 2, less);
        chunk *= 4;
        if n <= chunk {
            break;
        }
    }
}

/// Merges the sorted `v[..mid]` and `v[mid..]` using `buf`.
fn inplace_merge<T: Copy>(
    v: &mut [T],
    mid: usize,
    buf: &mut Vec<T>,
    less: &impl Fn(&T, &T) -> bool,
) {
    let (mut first, mut last) = (0, v.len());
    if mid == last || first == mid {
        return;
    }
    let mut count1 = mid;
    let mut count2 = last - mid;
    while !less(&v[mid], &v[first]) {
        first += 1;
        count1 -= 1;
        if first == mid {
            return;
        }
    }
    loop {
        let l = last - 1;
        if mid == l {
            let e = v[mid];
            v.copy_within(first..mid, first + 1);
            v[first] = e;
            return;
        }
        if less(&v[l], &v[mid - 1]) {
            break;
        }
        last = l;
        count2 -= 1;
    }
    if count1 == 1 {
        let e = v[first];
        v.copy_within(mid..last, first);
        v[first + (last - mid)] = e;
        return;
    }
    if count2 < count1 {
        buf.clear();
        buf.extend_from_slice(&v[mid..last]);
        v[last - 1] = v[mid - 1];
        let mut b = buf.len() - 1;
        let mut l = mid - 2;
        let mut cur = last - 1;
        loop {
            loop {
                let filled = cur;
                cur = filled - 1;
                if !less(&buf[b], &v[l]) {
                    break;
                }
                v[cur] = v[l];
                if l == first {
                    let at = cur - 1;
                    v[at] = buf[b];
                    v[at - b..at].copy_from_slice(&buf[..b]);
                    return;
                }
                l -= 1;
            }
            v[cur] = buf[b];
            b -= 1;
            if b == 0 {
                break;
            }
        }
        let at = cur - 1;
        v[at] = v[l];
        v.copy_within(first..l, at - (l - first));
        v[first] = buf[0];
    } else {
        buf.clear();
        buf.extend_from_slice(&v[first..mid]);
        v[first] = v[mid];
        let blast = buf.len() - 1;
        let (mut out, mut r, mut b) = (first, mid + 1, 0);
        loop {
            loop {
                let next = out + 1;
                if !less(&v[r], &buf[b]) {
                    v[next] = buf[b];
                    out = next;
                    b += 1;
                    break;
                }
                v[next] = v[r];
                out = next;
                r += 1;
                if r == last {
                    let n = buf.len() - b;
                    v[out + 1..out + 1 + n].copy_from_slice(&buf[b..]);
                    return;
                }
            }
            if b == blast {
                break;
            }
        }
        let n = last - r;
        v.copy_within(r..last, out + 1);
        v[out + 1 + n] = buf[blast];
    }
}

/// The standard library's stable sort as the faceter's crossing sort runs it: up to 32
/// elements by insertion, otherwise both halves merge-sorted through a buffer of half the
/// length (rounded up), then merged. That buffer always covers either half, so the
/// divide-and-conquer fallbacks for a short buffer are never taken.
pub fn stable_sort_by<T: Copy>(v: &mut [T], less: impl Fn(&T, &T) -> bool) {
    let n = v.len();
    if n <= INSERTION_MAX {
        insertion(v, 0, n, &less);
        return;
    }
    let half = n >> 1;
    let mid = n - half;
    let mut buf: Vec<T> = v[..mid].to_vec();
    buffered_merge_sort(&mut v[..mid], &mut buf, &less);
    buffered_merge_sort(&mut v[mid..], &mut buf, &less);
    inplace_merge(v, mid, &mut buf, &less);
}
