//! JavaScript `Array.prototype.sort` as the V8 engine runs it: TimSort with V8's run
//! detection, binary insertion, merge collapse and galloping, comparing elements in the
//! same order. With a comparator that is not a consistent order (the original's journal
//! file comparator is not), only the very same sequence of comparisons gives the same
//! result, so this reproduces it step by step. Arrays shorter than 8 elements are sorted by
//! binary insertion alone.

const MIN_GALLOP_WINS: usize = 7;
const SMALL_ARRAY: usize = 8;

struct State<'a, T, F> {
    work: &'a mut [T],
    cmp: F,
    min_gallop: usize,
    runs: Vec<(usize, usize)>,
}

/// Sorts `items` as V8's `Array.prototype.sort` does with comparator `cmp` (negative: the
/// first argument goes first).
pub fn v8_sort<T: Clone, F: FnMut(&T, &T) -> i32>(items: &mut [T], cmp: F) {
    let n = items.len();
    if n < 2 {
        return;
    }
    let mut s = State {
        work: items,
        cmp,
        min_gallop: MIN_GALLOP_WINS,
        runs: Vec::new(),
    };
    if n < SMALL_ARRAY {
        s.binary_insertion_sort(0, 0, n);
        return;
    }
    let min_run = min_run_length(n);
    let mut low = 0;
    let mut remaining = n;
    while remaining != 0 {
        let mut run = s.count_and_make_run(low, low + remaining);
        if run < min_run {
            let forced = min_run.min(remaining);
            s.binary_insertion_sort(low, low + run, low + forced);
            run = forced;
        }
        s.runs.push((low, run));
        s.merge_collapse();
        low += run;
        remaining -= run;
    }
    s.merge_force_collapse();
}

fn min_run_length(mut n: usize) -> usize {
    let mut r = 0;
    while n >= 64 {
        r |= n & 1;
        n >>= 1;
    }
    n + r
}

enum Src {
    Work,
    Temp,
}

impl<T: Clone, F: FnMut(&T, &T) -> i32> State<'_, T, F> {
    fn c(&mut self, a: &T, b: &T) -> i32 {
        (self.cmp)(a, b)
    }

    fn binary_insertion_sort(&mut self, low: usize, start: usize, high: usize) {
        let mut start = if low == start { start + 1 } else { start };
        while start < high {
            let mut left = low;
            let mut right = start;
            let pivot = self.work[start].clone();
            while left < right {
                let mid = left + ((right - left) >> 1);
                let m = self.work[mid].clone();
                if self.c(&pivot, &m) < 0 {
                    right = mid;
                } else {
                    left = mid + 1;
                }
            }
            let mut p = start;
            while p > left {
                self.work[p] = self.work[p - 1].clone();
                p -= 1;
            }
            self.work[left] = pivot;
            start += 1;
        }
    }

    fn count_and_make_run(&mut self, low_arg: usize, high: usize) -> usize {
        let low = low_arg + 1;
        if low == high {
            return 1;
        }
        let mut run = 2;
        let element_low = self.work[low].clone();
        let element_pre = self.work[low - 1].clone();
        let descending = self.c(&element_low, &element_pre) < 0;
        let mut previous = element_low;
        for idx in low + 1..high {
            let current = self.work[idx].clone();
            let order = self.c(&current, &previous);
            if descending {
                if order >= 0 {
                    break;
                }
            } else if order < 0 {
                break;
            }
            previous = current;
            run += 1;
        }
        if descending {
            self.work[low_arg..low_arg + run].reverse();
        }
        run
    }

    fn established(&self, n: usize) -> bool {
        if n < 2 {
            return true;
        }
        self.runs[n - 2].1 > self.runs[n - 1].1 + self.runs[n].1
    }

    fn merge_collapse(&mut self) {
        while self.runs.len() > 1 {
            let mut n = self.runs.len() - 2;
            if !self.established(n + 1) || !self.established(n) {
                if n > 0 && self.runs[n - 1].1 < self.runs[n + 1].1 {
                    n -= 1;
                }
                self.merge_at(n);
            } else if self.runs[n].1 <= self.runs[n + 1].1 {
                self.merge_at(n);
            } else {
                break;
            }
        }
    }

    fn merge_force_collapse(&mut self) {
        while self.runs.len() > 1 {
            let mut n = self.runs.len() - 2;
            if n > 0 && self.runs[n - 1].1 < self.runs[n + 1].1 {
                n -= 1;
            }
            self.merge_at(n);
        }
    }

    fn merge_at(&mut self, i: usize) {
        let (mut base_a, mut len_a) = self.runs[i];
        let (base_b, mut len_b) = self.runs[i + 1];
        self.runs[i].1 = len_a + len_b;
        self.runs.remove(i + 1);
        let key = self.work[base_b].clone();
        let k = self.gallop_right(Src::Work, &[], &key, base_a, len_a, 0);
        base_a += k;
        len_a -= k;
        if len_a == 0 {
            return;
        }
        let key = self.work[base_a + len_a - 1].clone();
        len_b = self.gallop_left(Src::Work, &[], &key, base_b, len_b, len_b - 1);
        if len_b == 0 {
            return;
        }
        if len_a <= len_b {
            self.merge_low(base_a, len_a, base_b, len_b);
        } else {
            self.merge_high(base_a, len_a, base_b, len_b);
        }
    }

    fn at(&self, src: &Src, temp: &[T], i: usize) -> T {
        match src {
            Src::Work => self.work[i].clone(),
            Src::Temp => temp[i].clone(),
        }
    }

    fn gallop_left(
        &mut self,
        src: Src,
        temp: &[T],
        key: &T,
        base: usize,
        length: usize,
        hint: usize,
    ) -> usize {
        let mut last = 0usize;
        let mut offset = 1usize;
        let h = self.at(&src, temp, base + hint);
        if self.c(&h, key) < 0 {
            let max = length - hint;
            while offset < max {
                let e = self.at(&src, temp, base + hint + offset);
                if self.c(&e, key) >= 0 {
                    break;
                }
                last = offset;
                offset = (offset << 1) + 1;
            }
            offset = offset.min(max);
            last += hint;
            offset += hint;
        } else {
            let max = hint + 1;
            while offset < max {
                let e = self.at(&src, temp, base + hint - offset);
                if self.c(&e, key) < 0 {
                    break;
                }
                last = offset;
                offset = (offset << 1) + 1;
            }
            offset = offset.min(max);
            let tmp = last;
            // `hint - offset` may be -1; keep it shifted by one.
            last = hint + 1 - offset;
            offset = hint - tmp;
            return self.gallop_left_finish(src, temp, key, base, last, offset);
        }
        self.gallop_left_finish(src, temp, key, base, last + 1, offset)
    }

    /// The binary search of a left gallop over `[lo, hi)`, where `lo` already includes the
    /// `+1` step.
    fn gallop_left_finish(
        &mut self,
        src: Src,
        temp: &[T],
        key: &T,
        base: usize,
        mut lo: usize,
        mut hi: usize,
    ) -> usize {
        while lo < hi {
            let m = lo + ((hi - lo) >> 1);
            let e = self.at(&src, temp, base + m);
            if self.c(&e, key) < 0 {
                lo = m + 1;
            } else {
                hi = m;
            }
        }
        hi
    }

    fn gallop_right(
        &mut self,
        src: Src,
        temp: &[T],
        key: &T,
        base: usize,
        length: usize,
        hint: usize,
    ) -> usize {
        let mut last = 0usize;
        let mut offset = 1usize;
        let h = self.at(&src, temp, base + hint);
        let (lo, hi) = if self.c(key, &h) < 0 {
            let max = hint + 1;
            while offset < max {
                let e = self.at(&src, temp, base + hint - offset);
                if self.c(key, &e) >= 0 {
                    break;
                }
                last = offset;
                offset = (offset << 1) + 1;
            }
            offset = offset.min(max);
            (hint + 1 - offset, hint - last)
        } else {
            let max = length - hint;
            while offset < max {
                let e = self.at(&src, temp, base + hint + offset);
                if self.c(key, &e) < 0 {
                    break;
                }
                last = offset;
                offset = (offset << 1) + 1;
            }
            offset = offset.min(max);
            (last + hint + 1, offset + hint)
        };
        let (mut lo, mut hi) = (lo, hi);
        while lo < hi {
            let m = lo + ((hi - lo) >> 1);
            let e = self.at(&src, temp, base + m);
            if self.c(key, &e) < 0 {
                hi = m;
            } else {
                lo = m + 1;
            }
        }
        hi
    }

    fn merge_low(&mut self, base_a: usize, mut len_a: usize, base_b: usize, mut len_b: usize) {
        let temp: Vec<T> = self.work[base_a..base_a + len_a].to_vec();
        let mut dest = base_a;
        let mut ct = 0usize;
        let mut cb = base_b;
        self.work[dest] = self.work[cb].clone();
        dest += 1;
        cb += 1;
        enum End {
            Succeed,
            CopyB,
        }
        let end = 'outer: {
            len_b -= 1;
            if len_b == 0 {
                break 'outer End::Succeed;
            }
            if len_a == 1 {
                break 'outer End::CopyB;
            }
            let mut min_gallop = self.min_gallop;
            loop {
                let mut wins_a = 0usize;
                let mut wins_b = 0usize;
                loop {
                    let b = self.work[cb].clone();
                    if self.c(&b, &temp[ct]) < 0 {
                        self.work[dest] = b;
                        dest += 1;
                        cb += 1;
                        wins_b += 1;
                        len_b -= 1;
                        wins_a = 0;
                        if len_b == 0 {
                            break 'outer End::Succeed;
                        }
                        if wins_b >= min_gallop {
                            break;
                        }
                    } else {
                        self.work[dest] = temp[ct].clone();
                        dest += 1;
                        ct += 1;
                        wins_a += 1;
                        len_a -= 1;
                        wins_b = 0;
                        if len_a == 1 {
                            break 'outer End::CopyB;
                        }
                        if wins_a >= min_gallop {
                            break;
                        }
                    }
                }
                min_gallop += 1;
                let mut first = true;
                while wins_a >= MIN_GALLOP_WINS || wins_b >= MIN_GALLOP_WINS || first {
                    first = false;
                    min_gallop = min_gallop.saturating_sub(1).max(1);
                    self.min_gallop = min_gallop;
                    let key = self.work[cb].clone();
                    wins_a = self.gallop_right(Src::Temp, &temp, &key, ct, len_a, 0);
                    if wins_a > 0 {
                        for k in 0..wins_a {
                            self.work[dest + k] = temp[ct + k].clone();
                        }
                        dest += wins_a;
                        ct += wins_a;
                        len_a -= wins_a;
                        if len_a == 1 {
                            break 'outer End::CopyB;
                        }
                        if len_a == 0 {
                            break 'outer End::Succeed;
                        }
                    }
                    self.work[dest] = self.work[cb].clone();
                    dest += 1;
                    cb += 1;
                    len_b -= 1;
                    if len_b == 0 {
                        break 'outer End::Succeed;
                    }
                    let key = temp[ct].clone();
                    wins_b = self.gallop_left(Src::Work, &[], &key, cb, len_b, 0);
                    if wins_b > 0 {
                        for k in 0..wins_b {
                            self.work[dest + k] = self.work[cb + k].clone();
                        }
                        dest += wins_b;
                        cb += wins_b;
                        len_b -= wins_b;
                        if len_b == 0 {
                            break 'outer End::Succeed;
                        }
                    }
                    self.work[dest] = temp[ct].clone();
                    dest += 1;
                    ct += 1;
                    len_a -= 1;
                    if len_a == 1 {
                        break 'outer End::CopyB;
                    }
                }
                min_gallop += 1;
                self.min_gallop = min_gallop;
            }
        };
        match end {
            End::Succeed => {
                for k in 0..len_a {
                    self.work[dest + k] = temp[ct + k].clone();
                }
            }
            End::CopyB => {
                for k in 0..len_b {
                    self.work[dest + k] = self.work[cb + k].clone();
                }
                self.work[dest + len_b] = temp[ct].clone();
            }
        }
    }

    fn merge_high(&mut self, base_a: usize, mut len_a: usize, base_b: usize, mut len_b: usize) {
        let temp: Vec<T> = self.work[base_b..base_b + len_b].to_vec();
        // Cursors are kept one above their position so that "-1" is representable.
        let mut dest = base_b + len_b;
        let mut ct = len_b;
        let mut ca = base_a + len_a;
        self.work[dest - 1] = self.work[ca - 1].clone();
        dest -= 1;
        ca -= 1;
        enum End {
            Succeed,
            CopyA,
        }
        let end = 'outer: {
            len_a -= 1;
            if len_a == 0 {
                break 'outer End::Succeed;
            }
            if len_b == 1 {
                break 'outer End::CopyA;
            }
            let mut min_gallop = self.min_gallop;
            loop {
                let mut wins_a = 0usize;
                let mut wins_b = 0usize;
                loop {
                    let a = self.work[ca - 1].clone();
                    if self.c(&temp[ct - 1], &a) < 0 {
                        self.work[dest - 1] = a;
                        dest -= 1;
                        ca -= 1;
                        wins_a += 1;
                        len_a -= 1;
                        wins_b = 0;
                        if len_a == 0 {
                            break 'outer End::Succeed;
                        }
                        if wins_a >= min_gallop {
                            break;
                        }
                    } else {
                        self.work[dest - 1] = temp[ct - 1].clone();
                        dest -= 1;
                        ct -= 1;
                        wins_b += 1;
                        len_b -= 1;
                        wins_a = 0;
                        if len_b == 1 {
                            break 'outer End::CopyA;
                        }
                        if wins_b >= min_gallop {
                            break;
                        }
                    }
                }
                min_gallop += 1;
                let mut first = true;
                while wins_a >= MIN_GALLOP_WINS || wins_b >= MIN_GALLOP_WINS || first {
                    first = false;
                    min_gallop = min_gallop.saturating_sub(1).max(1);
                    self.min_gallop = min_gallop;
                    let key = temp[ct - 1].clone();
                    let k = self.gallop_right(Src::Work, &[], &key, base_a, len_a, len_a - 1);
                    wins_a = len_a - k;
                    if wins_a > 0 {
                        dest -= wins_a;
                        ca -= wins_a;
                        for j in (0..wins_a).rev() {
                            self.work[dest + j] = self.work[ca + j].clone();
                        }
                        len_a -= wins_a;
                        if len_a == 0 {
                            break 'outer End::Succeed;
                        }
                    }
                    self.work[dest - 1] = temp[ct - 1].clone();
                    dest -= 1;
                    ct -= 1;
                    len_b -= 1;
                    if len_b == 1 {
                        break 'outer End::CopyA;
                    }
                    let key = self.work[ca - 1].clone();
                    let k = self.gallop_left(Src::Temp, &temp, &key, 0, len_b, len_b - 1);
                    wins_b = len_b - k;
                    if wins_b > 0 {
                        dest -= wins_b;
                        ct -= wins_b;
                        for j in 0..wins_b {
                            self.work[dest + j] = temp[ct + j].clone();
                        }
                        len_b -= wins_b;
                        if len_b == 1 {
                            break 'outer End::CopyA;
                        }
                        if len_b == 0 {
                            break 'outer End::Succeed;
                        }
                    }
                    self.work[dest - 1] = self.work[ca - 1].clone();
                    dest -= 1;
                    ca -= 1;
                    len_a -= 1;
                    if len_a == 0 {
                        break 'outer End::Succeed;
                    }
                }
                min_gallop += 1;
                self.min_gallop = min_gallop;
            }
        };
        match end {
            End::Succeed => {
                if len_b > 0 {
                    let start = dest - len_b;
                    for j in 0..len_b {
                        self.work[start + j] = temp[j].clone();
                    }
                }
            }
            End::CopyA => {
                dest -= len_a;
                ca -= len_a;
                for j in (0..len_a).rev() {
                    self.work[dest + j] = self.work[ca + j].clone();
                }
                self.work[dest - 1] = temp[ct - 1].clone();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn newer(a: u32, b: u32) -> bool {
        match (a, b) {
            (1, 999) => true,
            (999, 1) => false,
            _ => a > b,
        }
    }

    /// Cases sorted by Node (V8) itself: mode, input, output, comparison count. Mode `j` is
    /// the journal comparator (`-1` when the first is newer, else `1`), mode `c` is `a - b`.
    #[test]
    fn matches_node_results_and_comparison_counts() {
        let fixture = include_str!("../testdata/v8_sort.txt");
        let parse = |s: &str| -> Vec<u32> { s.split(',').map(|x| x.parse().unwrap()).collect() };
        let mut cases = 0;
        for line in fixture.lines() {
            let f: Vec<&str> = line.split(' ').collect();
            let mut items = parse(f[1]);
            let want = parse(f[2]);
            let want_calls: usize = f[3].parse().unwrap();
            let mut calls = 0;
            if f[0] == "j" {
                v8_sort(&mut items, |a, b| {
                    calls += 1;
                    if newer(*a, *b) { -1 } else { 1 }
                });
            } else {
                v8_sort(&mut items, |a, b| {
                    calls += 1;
                    (*a as i32 - *b as i32).signum()
                });
            }
            assert_eq!(items, want, "{line}");
            assert_eq!(calls, want_calls, "{line}");
            cases += 1;
        }
        assert!(cases > 250);
    }

    #[test]
    fn short_arrays_use_binary_insertion() {
        let mut v = vec![1u32, 500, 999];
        v8_sort(&mut v, |a, b| if newer(*a, *b) { -1 } else { 1 });
        assert_eq!(v, [500, 1, 999]);
    }
}
