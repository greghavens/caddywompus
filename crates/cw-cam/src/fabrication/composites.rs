//! Composite layups and planar ply geometry.

use super::wireframe::Axes;
use crate::{CamError, CamResult};
use cw_math::{Point3, Vector3};

/// Material of an individual layer.
#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    /// Material library identifier.
    pub id: String,
    /// Display name.
    pub name: String,
    /// Thickness of one ply (cm).
    pub thickness: f64,
    /// Density in grams per cubic centimetre.
    pub density: f64,
}

/// One ply or subdivided region, represented in model coordinates.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Shape {
    /// Output shape name.
    pub name: String,
    /// Closed contours, including cut-outs, without a required repeated start.
    pub boundaries: Vec<Vec<Point3>>,
    /// Optional flattened contours.
    pub flat_pattern: Vec<Vec<Point3>>,
    /// Seed curve, in layup direction.
    pub seed_curve: Vec<Point3>,
    /// Starting point of the reference course.
    pub seed: Option<Point3>,
}

/// A composite ply, including material and fibre orientation.
#[derive(Clone, Debug, PartialEq)]
pub struct Ply {
    /// Overall ply.
    pub shape: Shape,
    /// Subdivision regions, if any.
    pub subplies: Vec<Shape>,
    /// Fibre reference frame.
    pub rosette: Option<Axes>,
    /// Signed fibre angle from local X, in degrees.
    pub orientation: f64,
    /// Applied material.
    pub material: Material,
}

/// Plies laid down in order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Sequence {
    /// Sequence name.
    pub name: String,
    /// Ordered plies.
    pub plies: Vec<Ply>,
}

/// The ordered material stack on a support.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Layup {
    /// Layup name.
    pub name: String,
    /// Negative layup direction.
    pub reversed: bool,
    /// Ordered sequences.
    pub sequences: Vec<Sequence>,
}

impl Ply {
    /// Return the active shapes, substituting subdivision regions for their parent.
    #[must_use]
    pub fn regions(&self) -> &[Shape] {
        if self.subplies.is_empty() {
            std::slice::from_ref(&self.shape)
        } else {
            &self.subplies
        }
    }

    /// Resolve the in-plane fibre direction.
    ///
    /// # Errors
    /// Rejects an absent rosette or nonfinite orientation.
    pub fn direction(&self) -> CamResult<Vector3> {
        let axes = self
            .rosette
            .ok_or_else(|| CamError::bad_call("missing rosette"))?;
        if !self.orientation.is_finite() {
            return Err(CamError::bad_call("invalid fibre orientation"));
        }
        let (s, c) = self.orientation.to_radians().sin_cos();
        Ok(axes.x * c + axes.y * s)
    }
}

impl Layup {
    /// Sum ply thickness at a position projected onto each planar rosette.
    /// A shared edge of two sub-plies contributes only once.
    ///
    /// # Errors
    /// Rejects incomplete boundaries, missing rosettes or invalid thickness.
    pub fn thickness_at(&self, point: Point3) -> CamResult<f64> {
        let mut total = 0.;
        for ply in self.sequences.iter().flat_map(|s| &s.plies) {
            let axes = ply
                .rosette
                .ok_or_else(|| CamError::bad_call("missing rosette"))?;
            let t = ply.material.thickness;
            if !t.is_finite() || t <= 0. || !point.as_array().into_iter().all(f64::is_finite) {
                return Err(CamError::bad_call("invalid thickness input"));
            }
            let mut covered = false;
            for shape in ply.regions() {
                let mut inside = false;
                let mut boundary = false;
                if shape.boundaries.is_empty() {
                    return Err(CamError::bad_call("missing ply boundary"));
                }
                for ring in &shape.boundaries {
                    if ring.len() < 3 {
                        return Err(CamError::bad_call("incomplete ply boundary"));
                    }
                    let local = |p: Point3| ((p - point).dot(axes.x), (p - point).dot(axes.y));
                    let (mut x, mut y) = local(ring[ring.len() - 1]);
                    for &p in ring {
                        let (u, v) = local(p);
                        if !u.is_finite() || !v.is_finite() {
                            return Err(CamError::bad_call("invalid ply vertex"));
                        }
                        let det = x * v - u * y;
                        if det.abs() <= 1e-10 * (x - u).hypot(y - v) && x * u + y * v <= 0. {
                            boundary = true;
                        }
                        if (y > 0.) != (v > 0.) && det / (v - y) > 0. {
                            inside = !inside;
                        }
                        (x, y) = (u, v);
                    }
                }
                covered |= inside || boundary;
            }
            if covered {
                total += t;
            }
        }
        Ok(total)
    }
}
