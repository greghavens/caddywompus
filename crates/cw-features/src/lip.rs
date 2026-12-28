//! Tapered lips and matching grooves along planar polygonal paths.

use crate::body_ops::{boolean, is_solid_body, measure};
use crate::error::FeatureError::{self, RequestFailed as Fail};
use crate::polyhedral::{PlanarFace, ShellSpec, build_topology, newell};
use cw_brep::{BRepBody, BooleanType};
use cw_math::{Point3, Vector3, tolerance::kernel};
use std::f64::consts::FRAC_PI_2;

/// Lengths in centimetres, taper angles in radians.
#[derive(Clone, Copy, Debug)]
pub struct Lip {
    pub height: f64,
    pub width: f64,
    pub shoulder: f64,
    pub inside_angle: f64,
    pub outside_angle: f64,
    pub groove: bool,
    /// Clearance on each side of the lip and above its tip when cutting a groove.
    pub clearance: f64,
}

impl Lip {
    #[must_use]
    pub fn new(height: f64, width: f64) -> Self {
        Self {
            height,
            width,
            shoulder: 0.,
            inside_angle: 0.,
            outside_angle: 0.,
            groove: false,
            clearance: 0.,
        }
    }

    /// A narrow shoulder is a warning, not a failed operation.
    #[must_use]
    pub fn knife_edge(self, threshold: f64) -> bool {
        !self.groove
            && self.shoulder > kernel::resabs()
            && self.shoulder < threshold - kernel::resabs()
    }

    fn section(self) -> Result<[(f64, f64); 4], FeatureError> {
        let eps = kernel::resabs();
        let fit = kernel::resfit();
        if [self.inside_angle, self.outside_angle]
            .iter()
            .any(|a| !(0.0..=FRAC_PI_2 - 10. * eps).contains(a))
        {
            return Err(Fail("invalid lip taper"));
        }
        if !self.height.is_finite() || self.height <= eps {
            return Err(Fail("invalid lip height"));
        }
        if !self.width.is_finite() || self.width <= eps {
            return Err(Fail("invalid lip width"));
        }
        if !self.shoulder.is_finite() || !self.clearance.is_finite() {
            return Err(Fail("invalid lip dimensions"));
        }
        let gap = if self.groove {
            self.clearance.max(0.)
        } else {
            0.
        };
        let a = self.shoulder.max(0.) - gap;
        let b = a + self.width + 2. * gap;
        let h = self.height + gap;
        let tip_a = a + h * self.inside_angle.tan();
        let tip_b = b - h * self.outside_angle.tan();
        if tip_b - tip_a <= fit || (tip_a - a).hypot(h) <= fit || (tip_b - b).hypot(h) <= fit {
            return Err(Fail("lip tapers close the section"));
        }
        Ok([(a, 0.), (b, 0.), (tip_b, h), (tip_a, h)])
    }

    /// The pull points out of the part. The shoulder is to the left of the directed
    /// path as seen from that side. Repeat the first point to close a path.
    pub fn tool(self, path: &[Point3], pull: Vector3) -> Result<BRepBody, FeatureError> {
        let eps = kernel::resabs();
        if path.len() < 2 {
            return Err(Fail("missing lip path"));
        }
        if !pull.length().is_finite() || pull.length() <= eps {
            return Err(Fail("invalid lip pull direction"));
        }
        let n = pull.normalized();
        let section = self.section()?;
        let closed = path[0].distance_to(path[path.len() - 1]) <= eps;
        if closed && path.len() < 4 {
            return Err(Fail("invalid closed lip path"));
        }
        let mut directions = Vec::new();
        for pair in path.windows(2) {
            let d = pair[1] - pair[0];
            if !d.length().is_finite()
                || d.length() <= eps
                || (pair[1] - path[0]).dot(n).abs() > eps
            {
                return Err(Fail("invalid lip path segment"));
            }
            directions.push(d.normalized());
        }
        let count = directions.len();
        let mut rings = Vec::new();
        for (i, &p) in path
            .iter()
            .take(if closed { count } else { count + 1 })
            .enumerate()
        {
            let before = if i > 0 {
                directions[i - 1]
            } else if closed {
                directions[count - 1]
            } else {
                directions[0]
            };
            let after = if i < count { directions[i] } else { before };
            let denom = 1. + before.dot(after);
            if denom <= kernel::resnor() {
                return Err(Fail("lip path doubles back"));
            }
            let across = n.cross(before + after) * (1. / denom);
            let up = if self.groove { -n } else { n };
            let mut ring = section.map(|(x, z)| p + across * x + up * z);
            if self.groove {
                ring.reverse();
            }
            rings.push(ring);
        }
        let mut faces = Vec::new();
        let mut face = |vertices: Vec<Point3>| {
            let normal = newell(&vertices).normalized();
            faces.push(PlanarFace::polygon(normal, vec![vertices]));
        };
        if !closed {
            face(rings[0].into_iter().rev().collect());
            face(rings[count].to_vec());
        }
        for (i, &dir) in directions.iter().enumerate() {
            let (a, b) = (&rings[i], &rings[(i + 1) % rings.len()]);
            for j in 0..4 {
                if (b[j] - a[j]).dot(dir) <= eps {
                    return Err(Fail("lip mitres overlap"));
                }
                let k = (j + 1) % 4;
                face(vec![a[j], a[k], b[k], b[j]]);
            }
        }
        let topo = build_topology(&[ShellSpec {
            faces,
            closed: true,
            void: false,
        }])?;
        Ok(BRepBody::from_built_topology(topo))
    }

    /// Join the raised lip or remove the groove from a solid.
    pub fn apply(
        self,
        body: &BRepBody,
        path: &[Point3],
        pull: Vector3,
    ) -> Result<BRepBody, FeatureError> {
        let tool = self.tool(path, pull)?;
        let op = if self.groove {
            BooleanType::Difference
        } else {
            BooleanType::Union
        };
        let result = boolean(body, &tool, op)?.ok_or(Fail("lip removed the part"))?;
        if !is_solid_body(&result)
            || (!self.groove && !crate::body_ops::attached(body, &result))
            || result.topology().parts().lumps.len() != body.topology().parts().lumps.len()
        {
            return Err(Fail("lip must meet the part"));
        }
        if self.groove && measure(&result)?.volume >= measure(body)?.volume {
            return Err(Fail("groove misses the part"));
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    #[test]
    fn tapered_section_and_mitred_ring() {
        let a = Point3::ORIGIN;
        let b = Point3::new(4., 0., 0.);
        let path = [a, b, Point3::new(4., 4., 0.), Point3::new(0., 4., 0.), a];
        let mut lip = Lip::new(0.5, 0.4);
        let ring = lip.tool(&path, Vector3::Z).unwrap();
        assert!((ring.volume(1e-7).unwrap() - 0.5 * (16. - 3.2 * 3.2)).abs() < 1e-6);
        lip.inside_angle = 0.2_f64.atan();
        let raised = lip.tool(&path[..2], Vector3::Z).unwrap();
        assert!((raised.volume(1e-7).unwrap() - 0.7).abs() < 1e-6);
        lip.outside_angle = 0.7_f64.atan();
        assert!(lip.tool(&path, Vector3::Z).is_err());
    }
    #[test]
    fn lip_and_groove_change_opposite_sides_of_a_plate() {
        let m = TemporaryBRepManager::get();
        let b = m
            .create_box(
                &OrientedBoundingBox3D::create(
                    Point3::new(0., 0., -0.5),
                    Vector3::X,
                    Vector3::Y,
                    6.,
                    4.,
                    1.,
                )
                .unwrap(),
            )
            .unwrap();
        let path = [Point3::new(-2., 0., 0.), Point3::new(2., 0., 0.)];
        let mut lip = Lip::new(0.5, 0.4);
        lip.groove = true;
        let outside = path.map(|point| point + Vector3::Y * 5.);
        assert!(lip.apply(&b, &outside, Vector3::Z).is_err());
        for (groove, expected) in [(false, 24.8), (true, 23.2)] {
            lip.groove = groove;
            let part = lip.apply(&b, &path, Vector3::Z).unwrap();
            assert!((part.volume(1e-7).unwrap() - expected).abs() < 1e-6);
        }
    }
}
