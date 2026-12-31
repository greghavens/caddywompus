//! The shadow a body casts along a direction, told point by point from its exact faces.

use cw_geom::intersect::CurveMeets;
use cw_geom::{Curve3D, Line3D};
use cw_math::{BoundingBox3, Point3, Vector3};

use super::model::Solid;
use super::sheet::Place;
use crate::body::BRepBody;
use crate::error::BRepError;

/// A body prepared for asking whether lines along one direction meet it.
#[derive(Clone, Debug)]
pub struct Shadow {
    solid: Solid,
    bounds: BoundingBox3,
    view: Vector3,
}

impl BRepBody {
    /// The body's shadow along `view`.
    ///
    /// # Errors
    /// An internal error (code 2) when a face or an edge of the body does not evaluate; a
    /// validation failure for a `view` without a direction.
    pub fn shadow(&self, view: Vector3) -> Result<Shadow, BRepError> {
        let view = view
            .try_normalized()
            .ok_or_else(|| BRepError::validation("viewDirection"))?;
        let solid = Solid::of(self)?;
        let mut bounds = BoundingBox3::EMPTY;
        for f in &solid.faces {
            bounds.combine(&f.bounds);
        }
        Ok(Shadow {
            solid,
            bounds,
            view,
        })
    }
}

impl Shadow {
    /// Whether the line through `p` along the direction meets the body.
    ///
    /// # Errors
    /// An internal error (code 2) when the line cannot be placed against a face.
    pub fn covers(&self, p: Point3) -> Result<bool, BRepError> {
        if self.bounds.is_empty() {
            return Ok(false);
        }
        let size = self.bounds.size().length() + 1.0;
        let middle = p + self.view * (self.bounds.center() - p).dot(self.view);
        let (a, b) = (middle - self.view * size, middle + self.view * size);
        let line = Curve3D::Line(Line3D::create(a, b)?);
        // The part of the line's box across the direction is a point: only faces whose own
        // box the line passes can be met.
        for face in &self.solid.faces {
            if !crosses(&face.bounds, a, self.view) {
                continue;
            }
            // A face the line runs along shows as an edge of its neighbours.
            let CurveMeets::At(ts) = face.meets(&line, 1e-10) else {
                continue;
            };
            for t in ts {
                let q = a + (b - a) * t;
                if face.bounds.contains(q) && face.locate(q, 0.0)? != Place::Outside {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }
}

/// Whether a line passes through a box.
fn crosses(b: &BoundingBox3, o: Point3, d: Vector3) -> bool {
    let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
    for (o, d, a, z) in [
        (o.x, d.x, b.min.x, b.max.x),
        (o.y, d.y, b.min.y, b.max.y),
        (o.z, d.z, b.min.z, b.max.z),
    ] {
        if d.abs() < 1e-12 {
            if o < a || o > z {
                return false;
            }
            continue;
        }
        let (s, t) = ((a - o) / d, (z - o) / d);
        lo = lo.max(s.min(t));
        hi = hi.min(s.max(t));
    }
    hi >= lo
}
