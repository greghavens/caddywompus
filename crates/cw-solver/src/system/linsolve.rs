//! The dense linear solve of one Newton step, `J dx = −r`.
//!
//! The normal path scales every row, reduces the matrix to echelon form with row pivoting
//! only (the columns keep the unknown order), drops the rows that turn out dependent
//! (whatever their right-hand side: this is not a least-squares fit, the independent rows
//! taken in pivot order are met exactly) and completes the rank with filler rows, each a
//! null vector of the rows before it, so the step is the minimum-norm solution of the
//! independent rows. A column with no entry gets a zero step.
//!
//! When the probe ([`near_singular`]) finds a scaled pivot below [`NEAR_SINGULAR`], the
//! whole Newton call uses the column-pivoting path instead ([`solve_column_pivoting`]),
//! which also returns the minimum-norm solution, through an orthonormal null-space basis.

/// Entries below this size do not count as significant (2D systems).
pub const TOL1: f64 = 1e-12;
/// A row is empty unless an entry from its leading column on reaches this size.
pub const TOL2: f64 = 1e-12;
/// A scaled pivot below this size switches a Newton call to the column-pivoting path; the
/// column-pivoting path accepts the first column with an entry above it.
pub const NEAR_SINGULAR: f64 = 1e-5;

/// Why a linear solve failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinearFailure {
    /// A filler row came out numerically zero.
    DegenerateFiller,
    /// A non-finite entry.
    NonFinite,
}

/// One row: coefficients, right-hand side and its significant span.
#[derive(Clone, Debug)]
struct Row {
    a: Vec<f64>,
    rhs: f64,
    /// The leading column (`None` = empty row).
    lead: Option<usize>,
}

impl Row {
    /// Recomputes the span: the leading column is the first entry of size at least
    /// `t1` ([`TOL1`] by default), and the row is empty unless an entry from there on reaches `t2`.
    fn respan(&mut self, t1: f64, t2: f64) {
        let first = self.a.iter().position(|v| v.abs() >= t1);
        self.lead = first.filter(|&f| self.a[f..].iter().any(|v| v.abs() >= t2));
    }

    /// Divides the row (right-hand side included) by `max(max |a|, |rhs|)` when its
    /// largest coefficient is at least `t1`.
    fn scale(&mut self, t1: f64) {
        let m = self.a.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        if m >= t1 {
            let s = m.max(self.rhs.abs());
            self.a.iter_mut().for_each(|v| *v /= s);
            self.rhs /= s;
        }
    }
}

fn rows_of(a: &[f64], b: &[f64], rows: usize, cols: usize, t1: f64, t2: f64) -> Vec<Row> {
    (0..rows)
        .map(|i| {
            let mut r = Row {
                a: a[i * cols..(i + 1) * cols].to_vec(),
                rhs: b[i],
                lead: None,
            };
            r.scale(t1);
            r.respan(t1, t2);
            r
        })
        .collect()
}

/// Echelon elimination with row pivoting: at each step the remaining row with the smallest
/// leading column (ties to the strictly larger leading coefficient, else the first found)
/// becomes the pivot and that column is eliminated from every later row leading there.
/// Returns the pivot rows, in order of increasing leading column.
fn echelon(mut rows: Vec<Row>, t1: f64, t2: f64) -> Vec<Row> {
    let k = echelon_keep(&mut rows, t1, t2);
    rows.truncate(k);
    rows
}

/// The scaled pivots of the normal path: whether one is below [`NEAR_SINGULAR`] in size
/// (the probe that sends a Newton call down the column-pivoting path).
#[must_use]
pub fn near_singular(a: &[f64], rows: usize, cols: usize) -> bool {
    let mut pivots = echelon(
        rows_of(a, &vec![0.0; rows], rows, cols, TOL1, TOL2),
        TOL1,
        TOL2,
    );
    if pivots.len() < cols {
        pivots.iter_mut().for_each(|r| r.scale(TOL1));
    }
    pivots
        .iter()
        .any(|r| r.lead.is_some_and(|l| r.a[l].abs() < NEAR_SINGULAR))
}

/// The normal path: the minimum-norm solution of the independent rows of `a x = b`
/// (row-major `rows × cols`).
///
/// # Errors
/// [`LinearFailure`] when a filler row degenerates or an entry is not finite.
pub fn solve(a: &[f64], b: &[f64], rows: usize, cols: usize) -> Result<Vec<f64>, LinearFailure> {
    solve_with(a, b, rows, cols, TOL1, TOL2)
}

/// [`solve`] with its two tolerances given: `t1` in place of [`TOL1`] (the size an entry
/// needs to lead a row, the scaling and filler floors) and `t2` in place of [`TOL2`].
///
/// # Errors
/// As [`solve`].
pub fn solve_with(
    a: &[f64],
    b: &[f64],
    rows: usize,
    cols: usize,
    t1: f64,
    t2: f64,
) -> Result<Vec<f64>, LinearFailure> {
    if a.iter().chain(b).any(|v| !v.is_finite()) {
        return Err(LinearFailure::NonFinite);
    }
    let has_entries: Vec<bool> = (0..cols)
        .map(|c| (0..rows).any(|r| a[r * cols + c] != 0.0))
        .collect();
    let mut piv = echelon(rows_of(a, b, rows, cols, t1, t2), t1, t2);
    if piv.len() < cols {
        piv.iter_mut().for_each(|r| r.scale(t1));
    }
    // Rank completion: one filler row per missing rank, at the first gap column.
    while piv.len() < cols {
        let g = first_gap(&piv);
        let mut v = vec![0.0; cols];
        v[g] = 1.0;
        if has_entries[g] {
            for r in piv.iter().rev() {
                let lead = r.lead.unwrap_or(0);
                if lead >= g {
                    continue;
                }
                let mut s = 0.0;
                for (j, vj) in v.iter().enumerate().take(g + 1).skip(lead + 1) {
                    s += r.a[j] * vj;
                }
                v[lead] = -s / r.a[lead];
            }
            let m = v.iter().fold(0.0f64, |m, x| m.max(x.abs()));
            if m < t1 {
                return Err(LinearFailure::DegenerateFiller);
            }
            v.iter_mut().for_each(|x| *x /= m);
        }
        let mut row = Row {
            a: v,
            rhs: 0.0,
            lead: None,
        };
        // Eliminate the pivot columns before the gap, keeping the echelon form.
        for p in &piv {
            let Some(l) = p.lead else { continue };
            if l >= g {
                break;
            }
            let f = -row.a[l] / p.a[l];
            if f != 0.0 {
                for (x, q) in row.a.iter_mut().zip(&p.a) {
                    *x += f * q;
                }
                row.rhs += f * p.rhs;
            }
            row.a[l] = 0.0;
        }
        row.lead = Some(g);
        let at = piv
            .iter()
            .position(|p| p.lead > Some(g))
            .unwrap_or(piv.len());
        piv.insert(at, row);
    }
    // Back-substitution on the square triangle.
    let mut x = vec![0.0; cols];
    for r in piv.iter().rev() {
        let l = r.lead.unwrap_or(0);
        let mut s = r.rhs;
        for j in (l + 1)..cols {
            s -= r.a[j] * x[j];
        }
        x[l] = s / r.a[l];
    }
    if x.iter().any(|v| !v.is_finite()) {
        return Err(LinearFailure::NonFinite);
    }
    Ok(x)
}

/// What [`classify`] found.
#[derive(Clone, Debug, PartialEq)]
pub enum Determined {
    /// A dependent row keeps a right-hand side above `1e-8`.
    Inconsistent,
    /// Fewer independent rows than columns.
    Under,
    /// One solution.
    Unique(Vec<f64>),
}

/// Whether `a x = b` (row-major `rows × cols`) determines `x`: the rows are scaled and
/// reduced as on the normal path (tolerances `t1`, `t2`); a dependent row whose
/// right-hand side is above `1e-8` in size makes the system inconsistent, fewer
/// independent rows than columns leave it under-determined, and a full rank is solved
/// by back-substitution (a zero pivot gives a zero component).
#[must_use]
pub fn classify(a: &[f64], b: &[f64], rows: usize, cols: usize, t1: f64, t2: f64) -> Determined {
    let mut all = rows_of(a, b, rows, cols, t1, t2);
    let rank = echelon_keep(&mut all, t1, t2);
    if all[rank..].iter().any(|r| r.rhs.abs() > 1e-8) {
        return Determined::Inconsistent;
    }
    if rank < cols {
        return Determined::Under;
    }
    let mut x = vec![0.0; cols];
    for (i, r) in all[..rank].iter().enumerate().rev() {
        let Some(l) = r.lead else {
            x[i] = 0.0;
            continue;
        };
        let mut s = r.rhs;
        for j in (l + 1)..cols {
            s -= r.a[j] * x[j];
        }
        x[i] = if r.a[l] == 0.0 { 0.0 } else { s / r.a[l] };
    }
    Determined::Unique(x)
}

/// The elimination of [`echelon`], keeping the dependent rows after the pivots; returns
/// the rank.
fn echelon_keep(rows: &mut Vec<Row>, t1: f64, t2: f64) -> usize {
    let mut work = std::mem::take(rows);
    let n = work.len();
    let mut k = 0;
    while k < n {
        let mut best = k;
        for i in (k + 1)..n {
            let better = match (work[i].lead, work[best].lead) {
                (Some(li), Some(lb)) => {
                    li < lb || (li == lb && work[i].a[li].abs() > work[best].a[lb].abs())
                }
                (Some(_), None) => true,
                _ => false,
            };
            if better {
                best = i;
            }
        }
        work.swap(k, best);
        let Some(lead) = work[k].lead else {
            break;
        };
        let (head, tail) = work.split_at_mut(k + 1);
        let pivot = &head[k];
        for r in tail.iter_mut().filter(|r| r.lead == Some(lead)) {
            let f = -r.a[lead] / pivot.a[lead];
            for (x, p) in r.a.iter_mut().zip(&pivot.a) {
                *x += f * p;
            }
            r.rhs += f * pivot.rhs;
            r.respan(t1, t2);
        }
        k += 1;
    }
    *rows = work;
    k
}

/// The first column without a pivot.
fn first_gap(piv: &[Row]) -> usize {
    let leads: Vec<usize> = piv.iter().filter_map(|r| r.lead).collect();
    match leads.first() {
        None => 0,
        Some(&f) if f > 0 => 0,
        Some(_) => leads
            .windows(2)
            .find(|w| w[1] - w[0] > 1)
            .map_or(leads[leads.len() - 1] + 1, |w| w[0] + 1),
    }
}

/// The column-pivoting path: rows scaled, then at each step the first column (from the
/// step on) holding an entry above [`NEAR_SINGULAR`] in size pivots on its largest entry
/// (when none does, the largest entry seen, and the elimination stops when even that is
/// at most [`TOL1`]). Dependent rows are dropped; a full rank is solved directly, otherwise
/// the particular solution loses its components along an orthonormal basis of the null
/// space (the minimum-norm solution; terms below [`TOL1`] are skipped, and a failed
/// orthonormalisation keeps the particular solution).
///
/// # Errors
/// [`LinearFailure::NonFinite`] on a non-finite entry.
pub fn solve_column_pivoting(
    a: &[f64],
    b: &[f64],
    rows: usize,
    cols: usize,
) -> Result<Vec<f64>, LinearFailure> {
    if a.iter().chain(b).any(|v| !v.is_finite()) {
        return Err(LinearFailure::NonFinite);
    }
    let mut m: Vec<Row> = rows_of(a, b, rows, cols, TOL1, TOL2);
    let mut perm: Vec<usize> = (0..cols).collect();
    let mut rank = 0;
    for k in 0..rows.min(cols) {
        let mut pick: Option<(usize, usize)> = None;
        let mut best: Option<(usize, usize, f64)> = None;
        for c in k..cols {
            let mut col_best: Option<(usize, f64)> = None;
            for (r, row) in m.iter().enumerate().skip(k) {
                let v = row.a[c].abs();
                if col_best.is_none_or(|(_, b)| v > b) {
                    col_best = Some((r, v));
                }
            }
            let Some((r, v)) = col_best else { continue };
            if best.is_none_or(|(_, _, b)| v > b) {
                best = Some((r, c, v));
            }
            if best.is_some_and(|(_, _, b)| b > NEAR_SINGULAR) {
                pick = best.map(|(r, c, _)| (r, c));
                break;
            }
        }
        let (r, c) = match (pick, best) {
            (Some(p), _) => p,
            (None, Some((r, c, v))) if v > TOL1 => (r, c),
            _ => break,
        };
        m.swap(k, r);
        if c != k {
            for row in &mut m {
                row.a.swap(k, c);
            }
            perm.swap(k, c);
        }
        let (head, tail) = m.split_at_mut(k + 1);
        let p = &head[k];
        for row in tail.iter_mut() {
            let f = -row.a[k] / p.a[k];
            if f != 0.0 {
                for (x, q) in row.a.iter_mut().zip(&p.a) {
                    *x += f * q;
                }
                row.rhs += f * p.rhs;
            }
            row.a[k] = 0.0;
        }
        rank = k + 1;
    }
    m.truncate(rank);
    if rank < cols {
        m.iter_mut().for_each(|r| r.scale(TOL1));
    }
    // Back-substitution over the pivot block, the free columns at zero.
    let back = |rhs: &dyn Fn(usize) -> f64, free: Option<usize>| -> Vec<f64> {
        let mut x = vec![0.0; cols];
        if let Some(f) = free {
            x[f] = 1.0;
        }
        for i in (0..rank).rev() {
            let mut s = rhs(i);
            for j in (i + 1)..cols {
                s -= m[i].a[j] * x[j];
            }
            x[i] = s / m[i].a[i];
        }
        x
    };
    let mut x = back(&|i| m[i].rhs, None);
    if rank < cols {
        let mut basis: Vec<Vec<f64>> = Vec::new();
        let mut ok = true;
        for f in rank..cols {
            let mut z = back(&|_| 0.0, Some(f));
            for q in &basis {
                let d: f64 = z.iter().zip(q).map(|(a, b)| a * b).sum();
                z.iter_mut().zip(q).for_each(|(a, b)| *a -= d * b);
            }
            let n = z.iter().map(|v| v * v).sum::<f64>().sqrt();
            if n.is_nan() || n <= TOL1 {
                ok = false;
                break;
            }
            z.iter_mut().for_each(|v| *v /= n);
            basis.push(z);
        }
        if ok {
            for z in &basis {
                let d: f64 = z.iter().zip(&x).map(|(a, b)| a * b).sum();
                if d.abs() >= TOL1 {
                    x.iter_mut().zip(z).for_each(|(a, b)| *a -= d * b);
                }
            }
        }
    }
    let mut out = vec![0.0; cols];
    for (i, &p) in perm.iter().enumerate() {
        out[p] = x[i];
    }
    if out.iter().any(|v| !v.is_finite()) {
        return Err(LinearFailure::NonFinite);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: &[f64], b: &[f64]) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12)
    }

    #[test]
    fn underdetermined_rows_take_the_minimum_norm() {
        // x + y = 2: (1, 1), not (2, 0).
        let x = solve(&[1.0, 1.0], &[2.0], 1, 2).unwrap();
        assert!(close(&x, &[1.0, 1.0]), "{x:?}");
        let x = solve_column_pivoting(&[1.0, 1.0], &[2.0], 1, 2).unwrap();
        assert!(close(&x, &[1.0, 1.0]), "{x:?}");
        // x + 2y + 3z = 14 and y - z = 0: the minimum-norm point of the solution line.
        let a = [1.0, 2.0, 3.0, 0.0, 1.0, -1.0];
        let x = solve(&a, &[14.0, 0.0], 2, 3).unwrap();
        // Solutions (14 − 5t, t, t); minimum norm at t = 70/27.
        let t = 70.0 / 27.0;
        assert!(close(&x, &[14.0 - 5.0 * t, t, t]), "{x:?}");
        let y = solve_column_pivoting(&a, &[14.0, 0.0], 2, 3).unwrap();
        assert!(close(&y, &x), "{y:?}");
    }

    #[test]
    fn dependent_rows_are_dropped_not_fitted() {
        // x = 1 and x = 3: the first row is kept (equal leading coefficients), the
        // second dropped — a least-squares fit would give 2.
        let x = solve(&[1.0, 0.0, 1.0, 0.0], &[1.0, 3.0], 2, 2).unwrap();
        assert!(close(&x, &[1.0, 0.0]), "{x:?}");
        // Ties go to the strictly larger SCALED leading coefficient: x = 3 scales to
        // [1/3 | 1] and 2x = 1 to [1 | 1/2], so the second row wins.
        let x = solve(&[1.0, 2.0], &[3.0, 1.0], 2, 1).unwrap();
        assert!(close(&x, &[0.5]), "{x:?}");
    }

    #[test]
    fn a_column_without_entries_gets_no_step() {
        let x = solve(&[0.0, 1.0], &[5.0], 1, 2).unwrap();
        assert!(close(&x, &[0.0, 5.0]), "{x:?}");
        let x = solve(&[], &[], 0, 3).unwrap();
        assert_eq!(x, vec![0.0; 3]);
    }

    #[test]
    fn square_systems_solve_exactly() {
        let a = [2.0, 1.0, 1.0, 3.0];
        let x = solve(&a, &[3.0, 5.0], 2, 2).unwrap();
        assert!(close(&x, &[0.8, 1.4]), "{x:?}");
        let y = solve_column_pivoting(&a, &[3.0, 5.0], 2, 2).unwrap();
        assert!(close(&y, &x), "{y:?}");
    }

    #[test]
    fn the_probe_flags_small_scaled_pivots() {
        assert!(!near_singular(&[1.0, 0.0, 0.0, 1.0], 2, 2));
        // The second pivot is 1e-7 after scaling.
        assert!(near_singular(&[1.0, 1.0, 1.0, 1.0 + 1e-7], 2, 2));
    }

    #[test]
    fn non_finite_input_fails() {
        assert_eq!(
            solve(&[f64::NAN], &[1.0], 1, 1),
            Err(LinearFailure::NonFinite)
        );
        assert_eq!(
            solve_column_pivoting(&[1.0], &[f64::INFINITY], 1, 1),
            Err(LinearFailure::NonFinite)
        );
    }
}
