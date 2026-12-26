//! Raised landing platforms on plastic parts.

use crate::body_ops::{is_solid_body, measure};
use crate::csg::{CsgOp, body_polygons, csg, polygons_to_solid};
use crate::error::FeatureError::{self, RequestFailed as Fail};
use crate::extrude_solid::{Section, SideTool, build_single, miters, ring_keeps_shape};
use crate::polyhedral::newell;
use cw_brep::BRepBody;

fn combine(a: &BRepBody, b: &BRepBody, op: CsgOp) -> Result<BRepBody, FeatureError> {
    let left = body_polygons(a.topology(), a.body_id())?;
    let right = body_polygons(b.topology(), b.body_id())?;
    let solid = polygons_to_solid(&csg(left, right, op))?;
    Ok(BRepBody::from_built_topology(solid.topology))
}
use cw_math::{Point3, Vector3, tolerance::kernel};

/// A platform raised from a planar footprint. Positive draft narrows the top.
/// Lengths are centimetres and angles are radians.
#[derive(Clone, Copy, Debug)]
pub struct Rest {
    pub height: f64,
    pub thickness: f64,
    pub wall_thickness: f64,
    pub platform_draft: f64,
    pub clearance_draft: f64,
    /// Outward displacement of the outer wall from the sketched outline.
    pub offset: f64,
}

impl Rest {
    #[must_use]
    pub fn new(height: f64, thickness: f64) -> Self {
        Self {
            height,
            thickness,
            wall_thickness: thickness,
            platform_draft: 0.,
            clearance_draft: 0.,
            offset: 0.,
        }
    }

    /// Build the outer wall and the recess under the landing.
    pub fn tool(self, profile: &[Point3], normal: Vector3) -> Result<BRepBody, FeatureError> {
        let eps = kernel::resabs();
        if !self.height.is_finite() || self.height.abs() <= eps {
            return Err(Fail("zero rest distance"));
        }
        let height = self.height.abs();
        if !self.thickness.is_finite()
            || self.thickness <= eps
            || self.thickness >= height - eps
            || !self.wall_thickness.is_finite()
            || self.wall_thickness <= eps
            || !self.offset.is_finite()
        {
            return Err(Fail("invalid rest thickness"));
        }
        if [self.platform_draft, self.clearance_draft]
            .iter()
            .any(|a| !a.is_finite() || a.abs() >= std::f64::consts::FRAC_PI_2 - kernel::resnor())
        {
            return Err(Fail("invalid rest draft"));
        }
        let dir =
            normal.try_normalized().ok_or(Fail("invalid rest normal"))? * self.height.signum();
        if profile.len() < 3
            || profile.iter().any(|p| {
                let z = (*p - profile[0]).dot(dir);
                !z.is_finite() || z.abs() > eps
            })
        {
            return Err(Fail("rest needs a planar profile"));
        }
        let mut base = profile.to_vec();
        if newell(&base).dot(dir) < 0. {
            base.reverse();
        }
        let corners = miters(&base, dir)?;
        let solid = |w: f64, reach: f64, draft: f64| {
            let points: Vec<_> = base
                .iter()
                .zip(&corners)
                .map(|(&p, &m)| p + m * w)
                .collect();
            if !ring_keeps_shape(&base, &points, dir) {
                return Err(Fail("rest wall closes the profile"));
            }
            let built = build_single(
                &Section::Polygon { points },
                &SideTool {
                    dir,
                    reach,
                    end_plane: None,
                    taper: -draft,
                    wall: None,
                },
            )?;
            Ok(BRepBody::from_built_topology(built.topology))
        };
        let inside = height - self.thickness;
        if self.wall_thickness + inside * (self.clearance_draft.tan() - self.platform_draft.tan())
            <= eps
        {
            return Err(Fail("rest drafts cross"));
        }
        let outer = solid(self.offset, height, self.platform_draft)?;
        let cut = solid(
            self.offset - self.wall_thickness,
            inside,
            self.clearance_draft,
        )?;
        combine(&outer, &cut, CsgOp::Subtract)
    }

    /// Join the platform and its supporting walls to the target.
    pub fn apply(
        self,
        target: &BRepBody,
        profile: &[Point3],
        normal: Vector3,
    ) -> Result<BRepBody, FeatureError> {
        let tool = self.tool(profile, normal)?;
        let part = combine(target, &tool, CsgOp::Union)?;
        if !is_solid_body(&part)
            || part.topology().parts().lumps.len() != target.topology().parts().lumps.len()
            || measure(&part)?.volume <= measure(target)?.volume
        {
            return Err(Fail("rest does not extend the target"));
        }
        Ok(part)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    fn profile() -> [Point3; 4] {
        [
            Point3::ORIGIN,
            Point3::new(4., 0., 0.),
            Point3::new(4., 4., 0.),
            Point3::new(0., 4., 0.),
        ]
    }

    #[test]
    fn platform_thickness_and_wall_volume() {
        let m = TemporaryBRepManager::get();
        let base = m
            .create_box(
                &OrientedBoundingBox3D::create(
                    Point3::new(2., 2., -0.5),
                    Vector3::X,
                    Vector3::Y,
                    6.,
                    6.,
                    1.,
                )
                .unwrap(),
            )
            .unwrap();
        let rest = Rest::new(2., 0.5);
        let body = rest.apply(&base, &profile(), Vector3::Z).unwrap();
        assert!((body.volume(1e-7).unwrap() - (36. + 32. - 9. * 1.5)).abs() < 1e-6);
    }

    #[test]
    fn draft_and_inverted_direction() {
        let mut rest = Rest::new(-2., 0.5);
        rest.platform_draft = 0.25_f64.atan();
        let body = rest.tool(&profile(), Vector3::Z).unwrap();
        let expected = 2. * (16. + 12. + 9.) / 3. - 9. * 1.5;
        assert!((body.volume(1e-7).unwrap() - expected).abs() < 1e-6);
        rest.platform_draft = 0.4_f64.atan();
        assert!(rest.tool(&profile(), Vector3::Z).is_err());
    }

    #[test]
    fn reject_warped_and_collapsed_profiles() {
        let mut shape = profile();
        assert!(Rest::new(4., 2.1).tool(&shape, Vector3::Z).is_err());
        shape[2].z = 0.1;
        assert!(Rest::new(2., 0.2).tool(&shape, Vector3::Z).is_err());
    }
}
