//! Set operations and comparison on a common stock grid.

use super::{DexelStock, subtract, union};
use crate::{CamError, CamResult};

/// Per-ray material outside and missing from a target. Both maps keep
/// disjoint depth intervals, including internal voids and undercuts.
#[derive(Clone, Debug, PartialEq)]
pub struct Comparison {
    /// Unmachined material outside the target.
    pub excess: DexelStock,
    /// Missing target material.
    pub gouges: DexelStock,
}

impl DexelStock {
    fn combine_rays(
        &self,
        other: &Self,
        combine: impl Fn(&[(f64, f64)], &[(f64, f64)]) -> Vec<(f64, f64)>,
    ) -> CamResult<Self> {
        if self.origin != other.origin
            || self.cell != other.cell
            || self.nx != other.nx
            || self.ny != other.ny
            || self.rays.len() != other.rays.len()
            || self.nx.checked_mul(self.ny) != Some(self.rays.len())
        {
            return Err(CamError::bad_call("stock grids must coincide"));
        }
        let rays = self
            .rays
            .iter()
            .zip(&other.rays)
            .map(|(a, b)| combine(a, b))
            .collect();
        Ok(Self { rays, ..*self })
    }

    /// Combine two solids without double counting overlapping material.
    ///
    /// # Errors
    /// Requires identical XY grids.
    pub fn union(&self, other: &Self) -> CamResult<Self> {
        self.combine_rays(other, |a, b| union(a.iter().chain(b).copied().collect()))
    }

    /// Retain material common to both solids.
    ///
    /// # Errors
    /// Requires identical XY grids.
    pub fn intersection(&self, other: &Self) -> CamResult<Self> {
        self.combine_rays(other, |mut a, mut b| {
            let mut out = Vec::new();
            while let (Some(&(lo, hi)), Some(&(bottom, top))) = (a.first(), b.first()) {
                let start = lo.max(bottom);
                let end = hi.min(top);
                if start < end {
                    out.push((start, end));
                }
                if hi <= top {
                    a = &a[1..];
                }
                if hi >= top {
                    b = &b[1..];
                }
            }
            out
        })
    }

    /// Retain material outside another solid.
    ///
    /// # Errors
    /// Requires identical XY grids.
    pub fn difference(&self, other: &Self) -> CamResult<Self> {
        self.combine_rays(other, |a, b| {
            let mut out = a.to_vec();
            for &interval in b {
                subtract(&mut out, interval);
            }
            out
        })
    }

    /// Compare the machined stock with the desired solid. A positive axial
    /// tolerance ignores deviations within that distance of a material interval
    /// on the same ray. Volumes remain available separately on both maps.
    ///
    /// # Errors
    /// Rejects different grids and negative or nonfinite tolerances.
    pub fn compare(&self, target: &Self, tolerance: f64) -> CamResult<Comparison> {
        if tolerance < 0. || !tolerance.is_finite() {
            return Err(CamError::bad_call("invalid stock tolerance"));
        }
        let outside = |a: &[(f64, f64)], b: &[(f64, f64)]| {
            let mut out = a.to_vec();
            for &(lo, hi) in b {
                subtract(&mut out, (lo - tolerance, hi + tolerance));
            }
            out
        };
        Ok(Comparison {
            excess: self.combine_rays(target, outside)?,
            gouges: target.combine_rays(self, outside)?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn comparison_keeps_both_signs_and_internal_gaps() -> CamResult<()> {
        let mut stock = DexelStock::from_box([0.; 3], [1., 1., 6.], 1.);
        stock.rays[0] = vec![(0., 2.), (3., 4.), (5., 6.)];
        let target = DexelStock::from_box([0., 0., 1.], [1., 1., 5.5], 1.);
        let diff = stock.compare(&target, 0.)?;
        assert_eq!(diff.excess.rays[0], [(0., 1.), (5.5, 6.)]);
        assert_eq!(diff.gouges.rays[0], [(2., 3.), (4., 5.)]);
        assert_eq!(diff.gouges, target.difference(&stock)?);
        assert_eq!(stock.intersection(&target)?.volume(), 2.5);
        assert_eq!(stock.union(&target)?.rays[0], [(0., 6.)]);
        let diff = stock.compare(&target, 0.25)?;
        assert_eq!(diff.excess.volume(), 1.);
        assert_eq!(diff.gouges.volume(), 1.);
        assert!(stock.compare(&target, f64::NAN).is_err());
        Ok(())
    }

    #[test]
    fn target_mesh_uses_stock_origin_and_pitch() -> CamResult<()> {
        let stock = DexelStock::from_box([-1.; 3], [2.; 3], 0.25);
        let target = DexelStock::from_box([0.; 3], [1.; 3], 0.5);
        assert!(stock.union(&target).is_err());
        let sampled = stock.mesh_on_grid(&target.to_mesh());
        let diff = stock.compare(&sampled, 0.)?;
        assert_eq!(diff.gouges.volume(), 0.);
        assert_eq!(diff.excess.volume(), 26.);
        assert_eq!(stock.intersection(&sampled)?, sampled);
        Ok(())
    }
}
