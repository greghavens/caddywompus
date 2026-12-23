//! The faceter's sorts: the introsort the grid-line cap uses and the stable sort that
//! orders seam crossings.

use cw_brep::facet::stdsort::{sort_by, stable_sort_by};

/// A small deterministic generator, so the cases repeat exactly.
fn next(state: &mut u64) -> u64 {
    *state ^= *state << 13;
    *state ^= *state >> 7;
    *state ^= *state << 17;
    *state
}

#[test]
fn stable_sort_keeps_equal_keys_in_order() {
    let mut state = 0x9e37_79b9_7f4a_7c15;
    for n in [
        0usize, 1, 2, 5, 31, 32, 33, 34, 63, 64, 65, 100, 127, 128, 129, 200, 257, 513, 1000, 2049,
    ] {
        for keys in [3u64, 17, 1000] {
            let v: Vec<(u64, usize)> = (0..n).map(|i| (next(&mut state) % keys, i)).collect();
            let mut ours = v.clone();
            stable_sort_by(&mut ours, |a, b| a.0 < b.0);
            let mut expect = v;
            expect.sort_by_key(|e| e.0);
            assert_eq!(ours, expect, "length {n}, {keys} keys");
        }
    }
}

#[test]
fn stable_sort_handles_runs_already_in_order_or_reversed() {
    for n in [40usize, 100, 300, 1000] {
        let mut up: Vec<(usize, usize)> = (0..n).map(|i| (i / 3, i)).collect();
        let expect = up.clone();
        stable_sort_by(&mut up, |a, b| a.0 < b.0);
        assert_eq!(up, expect);
        let mut down: Vec<(usize, usize)> = (0..n).map(|i| ((n - i) / 3, i)).collect();
        let mut expect = down.clone();
        expect.sort_by_key(|e| e.0);
        stable_sort_by(&mut down, |a, b| a.0 < b.0);
        assert_eq!(down, expect);
    }
}

#[test]
fn introsort_sorts() {
    let mut state = 0x2545_f491_4f6c_dd1d;
    for n in [0usize, 1, 2, 32, 33, 40, 41, 100, 1000] {
        let mut v: Vec<u64> = (0..n).map(|_| next(&mut state) % 50).collect();
        let mut expect = v.clone();
        expect.sort_unstable();
        sort_by(&mut v, &|a: &u64, b: &u64| a < b);
        assert_eq!(v, expect);
    }
}
