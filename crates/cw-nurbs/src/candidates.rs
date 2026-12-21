//! A small fixed-capacity list of projection seeds that keeps one seed per basin.

/// Up to `N` seeds sorted by squared distance. A new seed that neighbours a kept one (as
/// decided by the caller) replaces it only when it is closer, so the list holds the best
/// sample of up to `N` separate regions rather than `N` samples of one region.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Candidates<T: Copy, const N: usize> {
    items: [(f64, T); N],
    len: usize,
}

impl<T: Copy, const N: usize> Candidates<T, N> {
    /// An empty list; `fill` is a placeholder value for unused slots.
    #[inline]
    pub fn new(fill: T) -> Self {
        Self {
            items: [(f64::INFINITY, fill); N],
            len: 0,
        }
    }

    /// Offers a seed. Ties never replace (the first seed found wins).
    #[inline]
    pub fn offer(&mut self, d2: f64, item: T, neighbours: impl Fn(&T) -> bool) {
        if !d2.is_finite() {
            return;
        }
        if let Some(k) = self.items[..self.len]
            .iter()
            .position(|(_, it)| neighbours(it))
        {
            if d2 >= self.items[k].0 {
                return;
            }
            // Remove the neighbour, then insert below.
            self.items.copy_within(k + 1..self.len, k);
            self.len -= 1;
        } else if self.len == N && d2 >= self.items[N - 1].0 {
            return;
        }
        let mut k = self.len.min(N - 1);
        if self.len < N {
            self.len += 1;
        }
        while k > 0 && d2 < self.items[k - 1].0 {
            self.items[k] = self.items[k - 1];
            k -= 1;
        }
        self.items[k] = (d2, item);
    }

    /// The kept seeds, closest first.
    #[inline]
    pub fn as_slice(&self) -> &[(f64, T)] {
        &self.items[..self.len]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_one_per_region() {
        let mut c: Candidates<f64, 3> = Candidates::new(0.0);
        for (d, t) in [
            (5.0, 0.0),
            (4.0, 0.1),
            (3.0, 0.2),
            (9.0, 0.5),
            (1.0, 0.9),
            (8.0, 0.6),
        ] {
            c.offer(d, t, |&o| (o - t).abs() <= 0.15);
        }
        let v: Vec<(f64, f64)> = c.as_slice().to_vec();
        assert_eq!(v, vec![(1.0, 0.9), (3.0, 0.2), (8.0, 0.6)]);
    }
}
