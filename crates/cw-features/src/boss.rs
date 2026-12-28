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

/// Straight reinforcing webs radiating from a boss axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BossRibs {
    pub count: u32,
    /// Distance from the axis to each outer edge.
    pub length: f64,
    pub thickness: f64,
    /// Recess from the parting end of the shank.
    pub offset: f64,
    /// Sketch X axis before rotation.
    pub reference: Vector3,
    pub rotation: f64,
    pub total_angle: f64,
}

impl BossRibs {
    fn build(
        self,
        body: &mut BRepBody,
        p: Point3,
        d: Vector3,
        near: f64,
        radius: f64,
    ) -> Result<(), FeatureError> {
        use std::f64::consts::TAU;
        if self.count == 0 {
            return Ok(());
        }
        let height = near - self.offset;
        let x = self.reference - d * self.reference.dot(d);
        if ![
            self.length,
            self.thickness,
            self.offset,
            self.rotation,
            self.total_angle,
            x.length(),
        ]
        .into_iter()
        .all(f64::is_finite)
            || x.length() <= EPS
            || height <= EPS
            || self.offset < 0.
            || self.length <= radius
            || self.thickness <= EPS
            || self.total_angle <= 0.
            || self.total_angle > TAU + EPS
        {
            return Err(Invalid("invalid boss ribs"));
        }
        let x = x.normalized();
        let y = d.cross(x);
        let intervals = if (self.total_angle - TAU).abs() <= EPS {
            self.count
        } else {
            (self.count - 1).max(1)
        };
        for index in 0..self.count {
            let angle = self.rotation + self.total_angle * f64::from(index) / f64::from(intervals);
            let radial = x * angle.cos() + y * angle.sin();
            let center = p + radial * (self.length * 0.5) + d * (self.offset + height * 0.5);
            let bounds = cw_brep::OrientedBoundingBox3D::create(
                center,
                radial,
                d.cross(radial),
                self.length,
                self.thickness,
                height,
            )
            .map_err(|_| Invalid("invalid boss rib outline"))?;
            let tool = TemporaryBRepManager::get()
                .create_box(&bounds)
                .map_err(|_| Invalid("invalid boss rib"))?;
            *body = boolean(body, &tool, BooleanType::Union)?
                .ok_or(Invalid("rib could not join the shank"))?;
        }
        Ok(())
    }
}

/// Independent signed draft angles measured from the boss axis. A positive
/// angle adds stock toward the participant, both inside and outside the wall.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct BossDraft<T = f64> {
    /// Outside wall.
    pub shank: T,
    /// Pilot bore.
    pub pilot: T,
    /// Major opening above the shoulder.
    pub seat: T,
}

/// A round shank and its optional axial opening. Dimensions are in centimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BossSide {
    pub diameter: f64,
    pub clearance: f64,
    pub draft: BossDraft,
    pub ribs: Option<BossRibs>,
    pub hole_diameter: Option<f64>,
    pub counterbore: Option<(f64, f64)>,
    /// Included angle in radians. When set, the major bore ends in a taper.
    pub countersink_angle: Option<f64>,
    pub extent: HoleExtent,
}

impl BossSide {
    #[must_use]
    pub fn blank(diameter: f64) -> Self {
        Self {
            diameter,
            clearance: 0.,
            draft: BossDraft::default(),
            ribs: None,
            hole_diameter: None,
            counterbore: None,
            countersink_angle: None,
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
    pub fn countersunk(
        diameter: f64,
        hole_diameter: f64,
        major_diameter: f64,
        depth: f64,
        angle: Option<f64>,
    ) -> Self {
        Self {
            countersink_angle: Some(angle.unwrap_or(std::f64::consts::FRAC_PI_2)),
            ..Self::counterbored(diameter, hole_diameter, major_diameter, depth)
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
        let mut tapers = Vec::new();
        let mut drafts = Vec::new();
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
                if side.draft != BossDraft::default() {
                    drafts.push((target, origin, dir, near, far, side));
                }
                if let Some(angle) = side.countersink_angle {
                    let (major, height) = side
                        .counterbore
                        .ok_or(Invalid("missing countersink dimensions"))?;
                    let hole = side.hole_diameter.ok_or(Invalid("missing bore"))?;
                    if !angle.is_finite() || angle <= EPS || angle >= std::f64::consts::PI - EPS {
                        return Err(Invalid("invalid countersink angle"));
                    }
                    let slope = (angle * 0.5).tan();
                    let shoulder = major * 0.5 - height * side.draft.seat.tan();
                    let pilot = hole * 0.5 - height * side.draft.pilot.tan();
                    let run = (shoulder - pilot) / (slope - side.draft.pilot.tan());
                    if shoulder <= pilot + EPS {
                        return Err(Invalid("draft consumes the countersink shoulder"));
                    }
                    if !run.is_finite() || run <= EPS || height + run >= side.depth(far) - EPS {
                        return Err(Invalid("countersink exceeds bore depth"));
                    }
                    tapers.push((
                        target,
                        origin + dir * height,
                        dir,
                        shoulder,
                        pilot,
                        run,
                        pilot - run * side.draft.pilot.tan(),
                    ));
                }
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
        // Complete the prismatic cuts before replacing the annular shoulders.
        for (id, p, d, near, far, side) in drafts {
            side.apply_draft(&mut results[id], p, d, near, far)?;
        }
        for (id, center, dir, outer, inner, run, tip) in tapers {
            taper(&mut results[id], center, dir, outer, inner, run, tip)?;
        }
        if features
            .iter()
            .any(|part| !results[part.participant].validate().is_empty())
        {
            return Err(Invalid("boss topology is invalid"));
        }
        participants.swap_with_slice(&mut results);
        Ok(features)
    }
}

impl BossSide {
    fn apply_draft(
        self,
        body: &mut BRepBody,
        p: Point3,
        d: Vector3,
        near: f64,
        far: f64,
    ) -> Result<(), FeatureError> {
        use cw_geom::{Cone, Surface};
        let mut changes = Vec::new();
        let outside = self.diameter / 2.;
        let mut wall = |radius: f64,
                        angle: f64,
                        start: f64,
                        end: f64,
                        inside: bool|
         -> Result<(), FeatureError> {
            if !angle.is_finite() || angle.abs() >= std::f64::consts::FRAC_PI_2 - EPS {
                return Err(Invalid("invalid boss draft angle"));
            }
            let slope = if inside { -angle.tan() } else { angle.tan() };
            if [start, end].into_iter().any(|z| {
                let r = radius + z * slope;
                r <= EPS || inside && r >= outside + self.draft.shank.tan() * z.min(near) - EPS
            }) {
                return Err(Invalid("draft closes or breaks through the boss"));
            }
            if slope.abs() < EPS {
                return Ok(());
            }
            let mut seen = false;
            let cone = Cone::create(p, if slope > 0. { d } else { -d }, radius, angle.abs())
                .map_err(|_| Invalid("invalid boss cone"))?;
            for face in body.faces() {
                let Some(Surface::Cylinder(c)) = body.face(face).map(|f| &f.surface) else {
                    continue;
                };
                let (axis, normal, r) = c.get_data();
                if (r - radius).abs() > EPS
                    || normal.cross(d).length() > EPS
                    || (axis - p).cross(d).length() > EPS
                {
                    continue;
                }
                let probe = crate::tweak::face_probe(body, face)
                    .ok_or(Invalid("missing cylindrical wall"))?;
                let z = (probe - p).dot(d);
                if z >= start - EPS && z <= end + EPS {
                    changes.push((face, Surface::Cone(cone)));
                    seen = true;
                }
            }
            if !seen {
                return Err(Invalid("draft needs an unbroken boss wall"));
            }
            Ok(())
        };
        if near > EPS {
            wall(outside, self.draft.shank, 0., near, false)?;
        }
        if let Some(bore) = self.hole_diameter {
            let depth = self.depth(far);
            let mut begin = 0.;
            if let Some((major, h)) = self.counterbore {
                wall(major / 2., self.draft.seat, 0., h, true)?;
                if major / 2. - h * self.draft.seat.tan()
                    <= bore / 2. - h * self.draft.pilot.tan() + EPS
                {
                    return Err(Invalid("draft removes the shoulder"));
                }
                begin = h;
            }
            wall(bore / 2., self.draft.pilot, begin, depth, true)?;
        }
        if !changes.is_empty() {
            *body = crate::tweak::tweak_faces(body, &changes)
                .map_err(|_| Invalid("draft would change the boss topology"))?;
        }
        Ok(())
    }
    fn depth(self, far: f64) -> f64 {
        match self.extent {
            HoleExtent::Through => far,
            HoleExtent::BlindDepth(value) => value,
            HoleExtent::BlindFull(wall) => far - wall,
        }
    }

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
        let cylinder = |body: &mut BRepBody,
                        diameter: f64,
                        depth: f64,
                        op: BooleanType|
         -> Result<(), FeatureError> {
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
            cylinder(body, self.diameter, near, BooleanType::Union)?;
        }
        if let Some(ribs) = self.ribs {
            ribs.build(body, p, d, near, self.diameter / 2.)?;
        }
        let Some(hole) = self.hole_diameter else {
            return if self.counterbore.is_none() {
                Ok(())
            } else {
                Err(Invalid("counterbore needs a bore"))
            };
        };
        let depth = self.depth(far);
        if !valid(hole) || hole >= self.diameter || !valid(depth) || depth > far {
            return Err(Invalid("invalid boss hole"));
        }
        cylinder(body, hole, depth, BooleanType::Difference)?;
        if let Some((major, height)) = self.counterbore {
            if !valid(major)
                || major <= hole
                || major >= self.diameter
                || !valid(height)
                || height >= depth
            {
                return Err(Invalid("invalid counterbore"));
            }
            cylinder(body, major, height, BooleanType::Difference)?;
        }
        Ok(())
    }
}

/// Move the small rim down the pilot bore. The existing edge is shared
/// with its cylindrical wall, so both faces retain the same trim.
fn taper(
    body: &mut BRepBody,
    center: Point3,
    dir: Vector3,
    outer: f64,
    inner: f64,
    run: f64,
    tip: f64,
) -> Result<(), FeatureError> {
    use cw_geom::{Cone, Curve3D, Surface};
    let mut topo = body.topology().clone();
    let parts = topo.parts_mut();
    let rim = |lp: cw_topology::LoopId, r: f64| {
        let [co] = parts.loops[lp.index() as usize].coedges.as_slice() else {
            return None;
        };
        let id = parts.coedges[co.index() as usize].edge.index() as usize;
        let edge = &parts.edges[id];
        let (position, radius) = match edge.curve.as_ref()? {
            Curve3D::Circle(c) => (c.center(), c.radius()),
            Curve3D::Arc(a) => (a.center(), a.radius()),
            Curve3D::Ellipse(e) if (e.major_radius() - e.minor_radius()).abs() < EPS => {
                (e.center(), e.major_radius())
            }
            _ => return None,
        };
        (edge.start == edge.end && position.distance_to(center) < EPS && (radius - r).abs() < EPS)
            .then_some(id)
    };
    let (face, id) = parts
        .faces
        .iter()
        .enumerate()
        .find_map(|(index, f)| {
            if !matches!(f.surface, Surface::Plane(_))
                || f.loops.len() != 2
                || !f.loops.iter().any(|&lp| rim(lp, outer).is_some())
            {
                return None;
            }
            f.loops
                .iter()
                .find_map(|&lp| rim(lp, inner))
                .map(|id| (index, id))
        })
        .ok_or(Invalid("countersink needs an intact annular shoulder"))?;
    let edge = &mut parts.edges[id];
    let normal = match &edge.curve {
        Some(Curve3D::Circle(c)) => c.normal(),
        Some(Curve3D::Arc(a)) => a.normal(),
        Some(Curve3D::Ellipse(e)) => e.normal(),
        _ => return Err(Invalid("invalid countersink rim")),
    };
    let vertex = &mut parts.vertices[edge.start.index() as usize];
    let radial = (vertex.point - center)
        .try_normalized()
        .ok_or(Invalid("missing pilot seam"))?;
    vertex.point = center + dir * run + radial * tip;
    edge.curve = Some(crate::brep_build::arc_curve_full(
        center + dir * run,
        normal,
        vertex.point,
    )?);
    parts.faces[face].surface = Surface::Cone(
        Cone::create(center, dir, outer, ((tip - outer) / run).atan())
            .map_err(|_| Invalid("invalid countersink cone"))?,
    );
    parts.faces[face].reversed = true;
    *body = body.with_edited_topology(topo);
    Ok(())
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
    fn radial_webs_are_trimmed_to_the_shank() {
        let mut bodies = [plate(2.5)];
        let mut input = BossFeatureInput::new(vec![Point3::ORIGIN], Vector3::Z);
        input.side1 = Some(BossSide {
            ribs: Some(BossRibs {
                count: 4,
                length: 1.,
                thickness: 0.2,
                offset: 0.25,
                reference: Vector3::X,
                rotation: 0.,
                total_angle: 2. * PI,
            }),
            ..BossSide::simple(1., 0.4)
        });
        input.add_to(&mut bodies).unwrap();
        let overlap = 0.1 * 0.24_f64.sqrt() + 0.25 * 0.2_f64.asin();
        let expected = 60. + PI * (0.5 - 0.04 * 3.) + 4. * 1.75 * (0.2 - overlap);
        assert!(
            (volume(&bodies[0]) - expected).abs() < 1e-6,
            "{}",
            volume(&bodies[0])
        );
    }

    #[test]
    fn countersink_replaces_the_shoulder_with_a_cone() {
        let mut bodies = [plate(2.5)];
        let mut input = BossFeatureInput::new(vec![Point3::ORIGIN], Vector3::Z);
        input.side1 = Some(BossSide::countersunk(1., 0.4, 0.8, 0.25, None));
        input.add_to(&mut bodies).unwrap();
        let removed = PI * (0.16 * 0.25 + 0.2 * (0.16 + 0.08 + 0.04) / 3. + 0.04 * 2.55);
        assert!(
            (volume(&bodies[0]) - 60. - PI * 0.5 + removed).abs() < 1e-6,
            "{}",
            volume(&bodies[0])
        );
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
    fn drafted_shank_and_pilot_use_the_sketch_end_as_neutral_plane() {
        let mut bodies = [plate(2.5)];
        let mut input = BossFeatureInput::new(vec![Point3::ORIGIN], Vector3::Z);
        let mut side = BossSide::simple(1., 0.4);
        side.draft = BossDraft {
            shank: 0.05,
            pilot: 0.02,
            seat: 0.,
        };
        input.side1 = Some(side);
        input.add_to(&mut bodies).unwrap();
        let frustum = |r: f64, k: f64, h: f64| PI * h * (r * r + r * k * h + (k * h).powi(2) / 3.);
        let expected = 60. + frustum(0.5, 0.05_f64.tan(), 2.) - frustum(0.2, -0.02_f64.tan(), 3.);
        assert!(
            (volume(&bodies[0]) - expected).abs() < 1e-6,
            "{} vs {expected}",
            volume(&bodies[0])
        );
        assert_eq!(
            bodies[0]
                .faces()
                .into_iter()
                .filter(|&f| matches!(
                    bodies[0].face(f).unwrap().surface,
                    cw_geom::Surface::Cone(_)
                ))
                .count(),
            2
        );
        side.draft.pilot = 0.2;
        input.side1 = Some(side);
        let mut rejected = [plate(2.5)];
        assert!(input.add_to(&mut rejected).is_err());
        assert!((volume(&rejected[0]) - 60.).abs() < 1e-6);
    }

    #[test]
    fn drafted_countersink_keeps_the_included_angle_and_meets_both_cones() {
        let mut parts = [plate(2.5)];
        let mut set = BossFeatureInput::new(vec![Point3::ORIGIN], Vector3::Z);
        let mut side = BossSide::countersunk(1., 0.4, 0.8, 0.25, None);
        side.draft = BossDraft {
            shank: 0.,
            pilot: 0.015,
            seat: 0.025,
        };
        set.side1 = Some(side);
        set.add_to(&mut parts).unwrap();
        let major = 0.4 - 0.25 * 0.025_f64.tan();
        let run = (major - 0.2 + 0.25 * 0.015_f64.tan()) / (1. - 0.015_f64.tan());
        let section = |a: f64, b: f64, h: f64| PI * h * (a * a + a * b + b * b) / 3.;
        let hole = section(0.4, major, 0.25)
            + section(major, major - run, run)
            + section(major - run, 0.2 - 3. * 0.015_f64.tan(), 2.75 - run);
        let expected = 60. + PI * 0.5 - hole;
        assert!(
            (volume(&parts[0]) - expected).abs() < 1e-6,
            "{} vs {expected}",
            volume(&parts[0])
        );
        assert!(parts[0].validate().is_empty());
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
