//! Plastic bosses connecting a sketch plane to the closest participant on each side.

use crate::body_ops::{boolean, is_solid_body};
use crate::error::FeatureError::{self, InternalValidation as Invalid};
use crate::ray::ray_hits;
use cw_brep::{BRepBody, BooleanType, TemporaryBRepManager};
use cw_math::{Point3, Vector3};

const EPS: f64 = 1e-6;

/// Depth measured from the parting face or back from the outside wall.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum HoleExtent {
    #[default]
    Through,
    BlindDepth(f64),
    BlindFull(f64),
}

/// A round shank and its optional axial opening. Dimensions are in centimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BossSide {
    pub diameter: f64,
    pub clearance: f64,
    pub hole_diameter: Option<f64>,
    pub counterbore: Option<(f64, f64)>,
    pub extent: HoleExtent,
}

impl BossSide {
    #[must_use]
    pub fn blank(diameter: f64) -> Self {
        Self {
            diameter,
            clearance: 0.,
            hole_diameter: None,
            counterbore: None,
            extent: HoleExtent::Through,
        }
    }

    #[must_use]
    pub fn simple(diameter: f64, hole_diameter: f64) -> Self {
        Self {
            hole_diameter: Some(hole_diameter),
            ..Self::blank(diameter)
        }
    }

    #[must_use]
    pub fn counterbored(
        diameter: f64,
        hole_diameter: f64,
        major_diameter: f64,
        depth: f64,
    ) -> Self {
        Self {
            counterbore: Some((major_diameter, depth)),
            ..Self::simple(diameter, hole_diameter)
        }
    }
}

/// Points on one sketch, with the normal directed toward the screw head by default.
#[derive(Clone, Debug)]
pub struct BossFeatureInput {
    pub points: Vec<Point3>,
    pub normal: Vector3,
    pub offset: f64,
    pub is_default_direction: bool,
    pub side1: Option<BossSide>,
    pub side2: Option<BossSide>,
}

/// The positions on a given side that met the same participant.
#[derive(Clone, Debug, PartialEq)]
pub struct BossFeature {
    pub participant: usize,
    pub is_geometry_opposite: bool,
    pub positions: Vec<usize>,
}

impl BossFeatureInput {
    #[must_use]
    pub fn new(points: Vec<Point3>, normal: Vector3) -> Self {
        Self {
            points,
            normal,
            offset: 0.,
            is_default_direction: true,
            side1: None,
            side2: None,
        }
    }

    /// Build all sides on copies and publish them together on success.
    pub fn add_to(&self, participants: &mut [BRepBody]) -> Result<Vec<BossFeature>, FeatureError> {
        if self.points.is_empty()
            || !self.offset.is_finite()
            || !self.normal.length().is_finite()
            || self.normal.length() <= EPS
            || participants.iter().any(|b| !is_solid_body(b))
        {
            return Err(Invalid("invalid boss inputs"));
        }
        let axis = self.normal.normalized() * if self.is_default_direction { 1. } else { -1. };
        let mut results = participants.to_vec();
        let mut features: Vec<BossFeature> = Vec::new();
        for (opposite, side) in [(false, self.side1), (true, self.side2)] {
            let Some(side) = side else { continue };
            if !opposite && side.extent != HoleExtent::Through {
                return Err(Invalid("the screw head needs a through hole"));
            }
            let dir = if opposite { -axis } else { axis };
            for (index, &point) in self.points.iter().enumerate() {
                let origin = point + axis * self.offset + dir * side.clearance;
                let (target, near, far) = participants
                    .iter()
                    .enumerate()
                    .filter_map(|(id, body)| {
                        let mut hits = ray_hits(body.topology(), origin, dir, -EPS);
                        hits.sort_by(f64::total_cmp);
                        hits.dedup_by(|a, b| (*a - *b).abs() <= EPS);
                        match hits.as_slice() {
                            [a, b, ..] => Some((id, a.max(0.), *b)),
                            _ => None,
                        }
                    })
                    .min_by(|a, b| a.1.total_cmp(&b.1))
                    .ok_or(Invalid("no participant along the boss axis"))?;
                let body = &mut results[target];
                side.build(body, origin, dir, near, far)?;
                if let Some(f) = features
                    .iter_mut()
                    .find(|f| f.participant == target && f.is_geometry_opposite == opposite)
                {
                    f.positions.push(index);
                } else {
                    features.push(BossFeature {
                        participant: target,
                        is_geometry_opposite: opposite,
                        positions: vec![index],
                    });
                }
            }
        }
        if features.is_empty() {
            return Err(Invalid("a boss needs at least one side"));
        }
        participants.swap_with_slice(&mut results);
        Ok(features)
    }
}

impl BossSide {
    fn build(
        self,
        body: &mut BRepBody,
        p: Point3,
        d: Vector3,
        near: f64,
        far: f64,
    ) -> Result<(), FeatureError> {
        let valid = |x: f64| x.is_finite() && x > EPS;
        if !valid(self.diameter) || !self.clearance.is_finite() || !valid(far - near) {
            return Err(Invalid("invalid boss dimensions"));
        }
        let mut cylinder =
            |diameter: f64, depth: f64, op: BooleanType| -> Result<(), FeatureError> {
                let tool = TemporaryBRepManager::get()
                    .create_cylinder_or_cone(p, diameter / 2., p + d * depth, diameter / 2.)
                    .map_err(|_| Invalid("invalid boss cylinder"))?;
                let result =
                    boolean(body, &tool, op)?.ok_or(Invalid("boss removed the participant"))?;
                if !is_solid_body(&result)
                    || result.topology().parts().lumps.len() != body.topology().parts().lumps.len()
                {
                    return Err(Invalid("boss would split the participant"));
                }
                *body = result;
                Ok(())
            };
        if near > EPS {
            cylinder(self.diameter, near, BooleanType::Union)?;
        }
        let Some(hole) = self.hole_diameter else {
            return if self.counterbore.is_none() {
                Ok(())
            } else {
                Err(Invalid("counterbore needs a bore"))
            };
        };
        let depth = match self.extent {
            HoleExtent::Through => far,
            HoleExtent::BlindDepth(value) => value,
            HoleExtent::BlindFull(wall) => far - wall,
        };
        if !valid(hole) || hole >= self.diameter || !valid(depth) || depth > far {
            return Err(Invalid("invalid boss hole"));
        }
        cylinder(hole, depth, BooleanType::Difference)?;
        if let Some((major, height)) = self.counterbore {
            if !valid(major)
                || major <= hole
                || major >= self.diameter
                || !valid(height)
                || height >= depth
            {
                return Err(Invalid("invalid counterbore"));
            }
            cylinder(major, height, BooleanType::Difference)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_brep::OrientedBoundingBox3D;
    use std::f64::consts::PI;

    fn plate(z: f64) -> BRepBody {
        let shape = OrientedBoundingBox3D::create(
            Point3::new(0., 0., z),
            Vector3::X,
            Vector3::Y,
            10.,
            6.,
            1.,
        )
        .unwrap();
        TemporaryBRepManager::get().create_box(&shape).unwrap()
    }
    fn volume(b: &BRepBody) -> f64 {
        b.volume(1e-7).unwrap()
    }

    #[test]
    fn two_sides_pick_nearest_plate_and_group_points() {
        let mut bodies = [plate(5.), plate(2.5), plate(-2.5)];
        let mut input =
            BossFeatureInput::new(vec![Point3::ORIGIN, Point3::new(2., 0., 0.)], Vector3::Z);
        input.side1 = Some(BossSide::simple(1., 0.4));
        input.side2 = Some(BossSide::blank(1.));
        let features = input.add_to(&mut bodies).unwrap();
        assert_eq!(features.len(), 2);
        assert_eq!(features[0].positions, [0, 1]);
        assert!(features[1].is_geometry_opposite);
        assert!((volume(&bodies[0]) - 60.).abs() < 1e-6);
        assert!((volume(&bodies[1]) - 60. - 2. * PI * (0.5 - 0.04 * 3.)).abs() < 1e-6);
        assert!((volume(&bodies[2]) - 60. - PI).abs() < 1e-6);
    }

    #[test]
    fn counterbore_and_blind_depth() {
        let mut bodies = [plate(-2.5)];
        let mut input = BossFeatureInput::new(vec![Point3::ORIGIN], Vector3::Z);
        input.side2 = Some(BossSide {
            extent: HoleExtent::BlindFull(0.5),
            ..BossSide::counterbored(1., 0.4, 0.8, 0.25)
        });
        input.add_to(&mut bodies).unwrap();
        assert!((volume(&bodies[0]) - 60. - PI * (0.5 - 0.04 * 2.5 - 0.12 * 0.25)).abs() < 1e-6);
    }

    #[test]
    fn failed_second_side_does_not_modify_the_first() {
        let mut bodies = [plate(2.5)];
        let mut input = BossFeatureInput::new(vec![Point3::ORIGIN], Vector3::Z);
        input.side1 = Some(BossSide::blank(1.));
        input.side2 = Some(BossSide::blank(1.));
        assert!(input.add_to(&mut bodies).is_err());
        assert!((volume(&bodies[0]) - 60.).abs() < 1e-6);
    }
}
