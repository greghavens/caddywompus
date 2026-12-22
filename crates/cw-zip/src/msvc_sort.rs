// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
// A port of `std::sort` from the Microsoft C++ Standard Library (microsoft/STL, `<algorithm>` and
// `<__msvc_heap_algorithms.hpp>`), Copyright (c) Microsoft Corporation, licensed under the Apache
// License v2.0 with LLVM Exceptions (https://llvm.org/LICENSE.txt).

//! `std::sort` as the Microsoft C++ library implements it: introsort with an insertion sort for
//! ranges of 32 elements or fewer, a median-of-three (Tukey's ninther above 40 elements) pivot
//! guess, a partition that gathers the elements equal to the pivot around it, and a heap sort
//! once the division budget of 1.5 log2(n) is spent.
//!
//! The sort is not stable; this port reproduces the exact order it leaves elements that compare
//! equal in, which the package reader depends on (see [`crate::package`]).

/// Sort `v` with the strict weak order `less`, leaving equal elements where the Microsoft
/// `std::sort` leaves them.
pub(crate) fn sort<T: Clone>(v: &mut [T], less: &mut impl FnMut(&T, &T) -> bool) {
    let len = v.len() as isize;
    sort_range(v, 0, len as usize, len, less);
}

const ISORT_MAX: usize = 32;

fn sort_range<T: Clone>(
    v: &mut [T],
    mut first: usize,
    mut last: usize,
    mut ideal: isize,
    less: &mut impl FnMut(&T, &T) -> bool,
) {
    loop {
        if last - first <= ISORT_MAX {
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

fn insertion_sort<T: Clone>(
    v: &mut [T],
    first: usize,
    last: usize,
    less: &mut impl FnMut(&T, &T) -> bool,
) {
    if first == last {
        return;
    }
    let mut mid = first + 1;
    while mid != last {
        let val = v[mid].clone();
        if less(&val, &v[first]) {
            // New earliest element: move [first, mid) up by one and put it first.
            v[first..=mid].rotate_right(1);
        } else {
            let mut hole = mid;
            while less(&val, &v[hole - 1]) {
                v[hole] = v[hole - 1].clone();
                hole -= 1;
            }
            v[hole] = val;
        }
        mid += 1;
    }
}

fn med3<T>(
    v: &mut [T],
    first: usize,
    mid: usize,
    last: usize,
    less: &mut impl FnMut(&T, &T) -> bool,
) {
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

fn guess_median<T>(
    v: &mut [T],
    first: usize,
    mid: usize,
    last: usize,
    less: &mut impl FnMut(&T, &T) -> bool,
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

fn partition_by_median_guess<T>(
    v: &mut [T],
    first: usize,
    last: usize,
    less: &mut impl FnMut(&T, &T) -> bool,
) -> (usize, usize) {
    let mid = first + ((last - first) >> 1);
    guess_median(v, first, mid, last - 1, less);
    partition_by_pivot(v, first, mid, last, less)
}

/// Partition `[first, last)` around the pivot at `pfirst`; returns the range of the elements
/// equal to it.
fn partition_by_pivot<T>(
    v: &mut [T],
    first: usize,
    mut pfirst: usize,
    last: usize,
    less: &mut impl FnMut(&T, &T) -> bool,
) -> (usize, usize) {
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
            let prev = glast - 1;
            if less(&v[prev], &v[pfirst]) {
            } else if less(&v[pfirst], &v[prev]) {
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
            // No room at the bottom: rotate the pivot range upward.
            if plast != gfirst {
                v.swap(pfirst, plast);
            }
            plast += 1;
            v.swap(pfirst, gfirst);
            pfirst += 1;
            gfirst += 1;
        } else if gfirst == last {
            // No room at the top: rotate the pivot range downward.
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

/// Percolate the hole at `hole` (relative to `first`) up to `top` or to where `val` belongs.
fn push_heap_by_index<T: Clone>(
    v: &mut [T],
    first: usize,
    mut hole: usize,
    top: usize,
    val: T,
    less: &mut impl FnMut(&T, &T) -> bool,
) {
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

/// Percolate the hole at `hole` down to the bottom of a heap of `bottom` elements, then push
/// `val`.
fn pop_heap_hole_by_index<T: Clone>(
    v: &mut [T],
    first: usize,
    mut hole: usize,
    bottom: usize,
    val: T,
    less: &mut impl FnMut(&T, &T) -> bool,
) {
    let top = hole;
    let mut idx = hole;
    let max_non_leaf = (bottom - 1) >> 1;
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

fn make_heap<T: Clone>(
    v: &mut [T],
    first: usize,
    last: usize,
    less: &mut impl FnMut(&T, &T) -> bool,
) {
    let bottom = last - first;
    let mut hole = bottom >> 1;
    while hole > 0 {
        hole -= 1;
        let val = v[first + hole].clone();
        pop_heap_hole_by_index(v, first, hole, bottom, val, less);
    }
}

fn sort_heap<T: Clone>(
    v: &mut [T],
    first: usize,
    mut last: usize,
    less: &mut impl FnMut(&T, &T) -> bool,
) {
    while last - first >= 2 {
        // Pop the top to `last - 1` and reheap the rest.
        last -= 1;
        let val = v[last].clone();
        v[last] = v[first].clone();
        pop_heap_hole_by_index(v, first, 0, last - first, val, less);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A deterministic sequence of `n` small keys, so many compare equal.
    fn keys(n: usize, seed: u32) -> Vec<(u32, usize)> {
        let mut state = seed | 1;
        (0..n)
            .map(|i| {
                state ^= state << 13;
                state ^= state >> 17;
                state ^= state << 5;
                (state % 7, i)
            })
            .collect()
    }

    #[test]
    fn sorts_every_size_and_path() {
        // Sizes on both sides of the insertion-sort and ninther thresholds, and large enough for
        // the heap-sort fallback to be reachable.
        for n in [0, 1, 2, 31, 32, 33, 40, 41, 100, 1000, 5000] {
            for seed in [1, 7, 12345] {
                let mut v = keys(n, seed);
                let mut expected = v.clone();
                expected.sort_by_key(|k| k.0);
                sort(&mut v, &mut |a, b| a.0 < b.0);
                let got: Vec<u32> = v.iter().map(|k| k.0).collect();
                let want: Vec<u32> = expected.iter().map(|k| k.0).collect();
                assert_eq!(got, want, "n={n} seed={seed}");
                // A permutation of the input.
                let mut ids: Vec<usize> = v.iter().map(|k| k.1).collect();
                ids.sort_unstable();
                assert_eq!(ids, (0..n).collect::<Vec<_>>());
            }
        }
        // Already sorted and reversed input, and the heap-sort path forced by many equal keys.
        let mut v: Vec<(u32, usize)> = (0..2000).map(|i| ((i % 3) as u32, i)).collect();
        sort(&mut v, &mut |a, b| a.0 < b.0);
        assert!(v.windows(2).all(|w| w[0].0 <= w[1].0));
        let mut v: Vec<(u32, usize)> = (0..2000).rev().map(|i| (i as u32, i)).collect();
        sort(&mut v, &mut |a, b| a.0 < b.0);
        assert!(v.windows(2).all(|w| w[0].0 < w[1].0));
    }

    /// FNV-1a 64 of the original positions, in sorted order.
    fn permutation_hash(v: &[(u32, usize)]) -> u64 {
        v.iter().fold(0xcbf2_9ce4_8422_2325, |h, k| {
            (h ^ k.1 as u64).wrapping_mul(0x0000_0100_0000_01b3)
        })
    }

    #[test]
    fn equal_elements_end_where_the_microsoft_sort_leaves_them() {
        // (seed, n, key range, hash of the resulting permutation), from the C++ original run on
        // the same inputs.
        let expected: [(u32, usize, u32, u64); 56] = [
            (1, 33, 2, 5927423819325089487),
            (5, 33, 2, 5638297547842920775),
            (1, 33, 3, 12242621798485742011),
            (5, 33, 3, 18031475099540113613),
            (1, 33, 7, 6162431379871839759),
            (5, 33, 7, 13047814558064438665),
            (1, 33, 1000, 7869557018483276059),
            (5, 33, 1000, 17494131249040487313),
            (1, 41, 2, 5571805724319479673),
            (5, 41, 2, 2114641168171407197),
            (1, 41, 3, 7379159994887751293),
            (5, 41, 3, 10902306231478050347),
            (1, 41, 7, 6397703864020921031),
            (5, 41, 7, 12429974655859775317),
            (1, 41, 1000, 16068127069961212571),
            (5, 41, 1000, 15416750751989553735),
            (1, 64, 2, 5741872783392526539),
            (5, 64, 2, 5504957073847384141),
            (1, 64, 3, 6122076994839937797),
            (5, 64, 3, 4465827458871517461),
            (1, 64, 7, 8108845296298326365),
            (5, 64, 7, 11537523527768378403),
            (1, 64, 1000, 2914534670608499141),
            (5, 64, 1000, 10489535437589898967),
            (1, 100, 2, 10879242146396355125),
            (5, 100, 2, 8987452035515921461),
            (1, 100, 3, 11515071796741841349),
            (5, 100, 3, 12181316145627862153),
            (1, 100, 7, 12894076392943917117),
            (5, 100, 7, 6728928427603278963),
            (1, 100, 1000, 14939804057684242043),
            (5, 100, 1000, 9930032916430473063),
            (1, 257, 2, 200317294183792773),
            (5, 257, 2, 17042046680176304053),
            (1, 257, 3, 5240158976731683875),
            (5, 257, 3, 7458760387073540563),
            (1, 257, 7, 8571337622154953543),
            (5, 257, 7, 13864213253449194551),
            (1, 257, 1000, 10651026953238327067),
            (5, 257, 1000, 16238044060662861031),
            (1, 1000, 2, 17790341973124605115),
            (5, 1000, 2, 12491222396179323641),
            (1, 1000, 3, 11912496545813306789),
            (5, 1000, 3, 867618537276090511),
            (1, 1000, 7, 3351252307107947317),
            (5, 1000, 7, 13847185543947690915),
            (1, 1000, 1000, 2426064023299577161),
            (5, 1000, 1000, 11151203675457607151),
            (1, 5000, 2, 3951038260665806909),
            (5, 5000, 2, 9571190586426745037),
            (1, 5000, 3, 17329524513365227719),
            (5, 5000, 3, 11906986933673213),
            (1, 5000, 7, 12816055861219295625),
            (5, 5000, 7, 14245255846459507789),
            (1, 5000, 1000, 11047258768231355447),
            (5, 5000, 1000, 9971683039665499889),
        ];
        for (seed, n, range, hash) in expected {
            let mut state = seed | 1;
            let mut v: Vec<(u32, usize)> = (0..n)
                .map(|i| {
                    state ^= state << 13;
                    state ^= state >> 17;
                    state ^= state << 5;
                    (state % range, i)
                })
                .collect();
            sort(&mut v, &mut |a, b| a.0 < b.0);
            assert_eq!(
                permutation_hash(&v),
                hash,
                "seed {seed}, n {n}, range {range}"
            );
        }
    }

    #[test]
    fn small_ranges_keep_equal_elements_in_order() {
        // Insertion sort, used up to 32 elements, is stable.
        let mut v = keys(32, 99);
        sort(&mut v, &mut |a, b| a.0 < b.0);
        assert!(
            v.windows(2)
                .all(|w| w[0].0 < w[1].0 || (w[0].0 == w[1].0 && w[0].1 < w[1].1))
        );
    }
}
