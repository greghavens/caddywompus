//! Non-rational B-splines with any number of coordinates per control value.

use super::{Geometry, LawData};
use crate::{LawError, Result};
use cw_nurbs::basis::basis_function_derivatives;
use std::rc::Rc;

/// The spline and derivative order carried by a spline law.
#[derive(Debug, Clone, PartialEq)]
pub struct SplineData {
    degree: usize,
    width: usize,
    knots: Rc<[f64]>,
    values: Rc<[f64]>,
    derivative: usize,
}

impl LawData {
    /// Builds a clamped spline from a full knot vector and control values in
    /// point-major order. Each control value has `width` coordinates.
    /// Returns `None` for inconsistent sizes, non-finite entries or invalid knots.
    pub fn with_spline(
        degree: usize,
        width: usize,
        knots: Vec<f64>,
        values: Vec<f64>,
    ) -> Option<Self> {
        let size = i32::try_from(width).ok()?;
        let order = degree.checked_add(1)?;
        if width == 0
            || !values.len().is_multiple_of(width)
            || !values.iter().all(|v| v.is_finite())
        {
            return None;
        }
        let n = values.len() / width;
        if n < order
            || n.checked_add(order)? != knots.len()
            || !knots.iter().all(|k| k.is_finite())
            || !knots.is_sorted()
            || knots[0] != knots[degree]
            || knots[n] != knots[n + degree]
            || knots.windows(order + 1).any(|w| w[0] == w[order])
        {
            return None;
        }
        Some(Self {
            range: (knots[degree], knots[n]),
            geometry: Some(Geometry::Spline(Rc::new(SplineData {
                degree,
                width,
                knots: knots.into(),
                values: values.into(),
                derivative: 0,
            }))),
            ..Self::spline(size)
        })
    }

    pub(crate) fn spline_data(&self) -> Result<&SplineData> {
        match self.geometry() {
            Some(Geometry::Spline(data)) => Ok(data),
            _ => Err(LawError::Crash("a spline item has no control values")),
        }
    }

    pub(crate) fn differentiated_spline(&self) -> Result<Self> {
        let mut data = self.spline_data()?.clone();
        data.derivative = data.derivative.saturating_add(1);
        Ok(Self {
            geometry: Some(Geometry::Spline(Rc::new(data))),
            ..self.fresh_copy(None)
        })
    }
}

impl SplineData {
    pub(crate) fn singularities(&self) -> impl Iterator<Item = (f64, i32)> + '_ {
        let order = self.degree + 1;
        self.knots[order..self.knots.len() - order]
            .chunk_by(|a, b| a == b)
            .filter_map(move |group| {
                let kind = order - group.len();
                (kind < 5).then_some((group[0], kind as i32))
            })
    }

    fn inside(&self, t: f64, side: i32, d: usize) -> Vec<f64> {
        let mut out = vec![0.; self.width];
        if d > self.degree {
            return out;
        }
        let order = self.degree + 1;
        let n = self.values.len() / self.width;
        let split = self
            .knots
            .partition_point(|&x| x < t || (side > 0 && x == t));
        let span = split.saturating_sub(1).clamp(self.degree, n - 1);
        let mut basis = vec![0.; order * (d + 1)];
        basis_function_derivatives(self.degree, &self.knots, span, t, d, &mut basis);
        for (i, &factor) in basis[d * order..].iter().enumerate() {
            let start = (span - self.degree + i) * self.width;
            for (v, &control) in out.iter_mut().zip(&self.values[start..]) {
                *v += factor * control;
            }
        }
        out
    }

    pub(crate) fn evaluate(&self, t: f64, side: i32) -> Vec<f64> {
        let lo = self.knots[self.degree];
        let hi = self.knots[self.knots.len() - self.degree - 1];
        let end = if t < lo || (t == lo && side == -1) {
            lo
        } else if t > hi || (t == hi && side == 1) {
            hi
        } else {
            return self.inside(t, side, self.derivative);
        };
        // The law continues along the endpoint tangent outside the knot interval.
        match self.derivative {
            0 => {
                let mut v = self.inside(end, 0, 0);
                for (x, slope) in v.iter_mut().zip(self.inside(end, 0, 1)) {
                    *x += (t - end) * slope;
                }
                v
            }
            1 => self.inside(end, 0, 1),
            _ => vec![0.; self.width],
        }
    }
}
