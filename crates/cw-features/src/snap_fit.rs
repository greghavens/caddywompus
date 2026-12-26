//! Planar snap-fit tools oriented in a local frame at the mounting wall.

use crate::body_ops::{is_solid_body, measure};
use crate::csg::{CsgOp, combine};
use crate::error::FeatureError::{self, RequestFailed as Fail};
use crate::extrude_solid::{Section, SideTool, build_single};
use crate::polyhedral::{PlanarFace, ShellSpec, build_topology, newell};
use cw_brep::BRepBody;
use cw_math::{Point3, Vector3, tolerance::kernel};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug)]
pub struct SnapFrame {
    origin: Point3,
    along: Vector3,
    out: Vector3,
    across: Vector3,
}

impl SnapFrame {
    /// Locate the centre of the beam's back edge and the direction of its barb.
    pub fn new(origin: Point3, axis: Vector3, hook: Vector3) -> Result<Self, FeatureError> {
        let along = axis.try_normalized().ok_or(Fail("invalid snap axis"))?;
        let across = along
            .cross(hook)
            .try_normalized()
            .ok_or(Fail("hook parallel to snap axis"))?;
        let out = across.cross(along);
        if !along.length().is_finite()
            || !across.length().is_finite()
            || !origin.distance_to(Point3::ORIGIN).is_finite()
        {
            return Err(Fail("invalid snap frame"));
        }
        Ok(Self {
            origin,
            along,
            out,
            across,
        })
    }

    fn point(self, x: f64, y: f64, z: f64) -> Point3 {
        self.origin + self.along * x + self.out * y + self.across * z
    }

    fn prism(self, profile: &[(f64, f64)], width: f64) -> Result<BRepBody, FeatureError> {
        positive(&[width])?;
        let points = profile
            .iter()
            .map(|&(x, y)| self.point(x, y, -width / 2.))
            .collect();
        let built = build_single(
            &Section::Polygon { points },
            &SideTool {
                dir: self.across,
                reach: width,
                end_plane: None,
                taper: 0.,
                wall: None,
            },
        )?;
        Ok(BRepBody::from_built_topology(built.topology))
    }
}

fn positive(values: &[f64]) -> Result<(), FeatureError> {
    if values
        .iter()
        .all(|v| v.is_finite() && *v >= kernel::resabs())
    {
        Ok(())
    } else {
        Err(Fail("invalid snap dimension"))
    }
}

fn nonnegative(values: &[f64]) -> Result<(), FeatureError> {
    if values.iter().all(|v| v.is_finite() && *v >= 0.) {
        Ok(())
    } else {
        Err(Fail("invalid snap clearance"))
    }
}

/// Cantilever with independently tapered width and thickness.
#[derive(Clone, Copy, Debug)]
pub struct Beam {
    pub length: f64,
    pub wall_width: f64,
    pub end_width: f64,
    pub wall_thickness: f64,
    pub end_thickness: f64,
}

/// Retaining and insertion angles are measured in radians from the beam.
#[derive(Clone, Copy, Debug)]
pub struct Hook {
    pub length: f64,
    pub undercut: f64,
    pub tip: f64,
    pub retention_angle: f64,
    pub insertion_angle: f64,
}

impl Beam {
    fn stem(self, frame: SnapFrame) -> Result<BRepBody, FeatureError> {
        positive(&[
            self.length,
            self.wall_width,
            self.end_width,
            self.wall_thickness,
            self.end_thickness,
        ])?;
        let ring = |x, w: f64, h| {
            [
                frame.point(x, 0., -w / 2.),
                frame.point(x, h, -w / 2.),
                frame.point(x, h, w / 2.),
                frame.point(x, 0., w / 2.),
            ]
        };
        let a = ring(0., self.wall_width, self.wall_thickness);
        let b = ring(self.length, self.end_width, self.end_thickness);
        let mut faces = Vec::new();
        let mut add =
            |p: Vec<Point3>| faces.push(PlanarFace::polygon(newell(&p).normalized(), vec![p]));
        add(a.into_iter().rev().collect());
        add(b.to_vec());
        for i in 0..4 {
            let j = (i + 1) % 4;
            add(vec![a[i], a[j], b[j], b[i]]);
        }
        let topo = build_topology(&[ShellSpec {
            faces,
            closed: true,
            void: false,
        }])?;
        Ok(BRepBody::from_built_topology(topo))
    }

    /// A solid comprising the tapered beam and retaining hook.
    pub fn tool(self, frame: SnapFrame, hook: Hook) -> Result<BRepBody, FeatureError> {
        positive(&[hook.length, hook.undercut])?;
        nonnegative(&[hook.tip, hook.insertion_angle])?;
        let tol = kernel::resnor();
        if !(tol..=PI - tol).contains(&hook.retention_angle) || hook.insertion_angle > PI - tol {
            return Err(Fail("invalid hook angles"));
        }
        let stem = self.stem(frame)?;
        let x = self.length;
        let end = x + hook.length;
        let y = self.end_thickness;
        let peak = y + hook.undercut;
        let heel = x + hook.undercut / hook.retention_angle.tan();
        let toe = heel + hook.tip;
        let nose = peak - (end - toe) * hook.insertion_angle.tan();
        if heel < 0. || toe > end || nose < 0. || nose > peak + kernel::resabs() {
            return Err(Fail("hook ramps cross"));
        }
        let mut profile = vec![
            (x, 0.),
            (end, 0.),
            (end, nose),
            (toe, peak),
            (heel, peak),
            (x, y),
        ];
        profile.dedup_by(|a, b| (a.0 - b.0).hypot(a.1 - b.1) < kernel::resabs());
        let head = frame.prism(&profile, self.end_width)?;
        combine(&stem, &head, CsgOp::Union)
    }
}

/// A rectangular receiving pocket with clearance at the back and both ends.
#[derive(Clone, Copy, Debug)]
pub struct ParallelGroove {
    pub depth: f64,
    pub width: f64,
    pub back_clearance: f64,
    pub length_clearance: f64,
}

impl ParallelGroove {
    pub fn tool(self, frame: SnapFrame, beam: Beam, hook: Hook) -> Result<BRepBody, FeatureError> {
        positive(&[
            beam.length,
            beam.end_thickness,
            hook.length,
            hook.undercut,
            self.width,
        ])?;
        nonnegative(&[self.depth, self.back_clearance, self.length_clearance])?;
        let a = beam.length - self.length_clearance;
        let b = beam.length + hook.length + self.length_clearance;
        let low = beam.end_thickness - self.back_clearance;
        let high = beam.end_thickness + hook.undercut + self.depth;
        frame.prism(&[(a, low), (b, low), (b, high), (a, high)], self.width)
    }
}

/// Join a hook or cut its receiving pocket on a planar part.
pub fn apply(body: &BRepBody, tool: &BRepBody, cut: bool) -> Result<BRepBody, FeatureError> {
    let op = if cut { CsgOp::Subtract } else { CsgOp::Union };
    let result = combine(body, tool, op)?;
    let change = measure(&result)?.volume - measure(body)?.volume;
    if !is_solid_body(&result)
        || result.topology().parts().lumps.len() != body.topology().parts().lumps.len()
        || (if cut { -change } else { change }) <= kernel::resabs().powi(3)
    {
        return Err(Fail("snap fit does not modify the target"));
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> (SnapFrame, Beam, Hook) {
        (
            SnapFrame::new(Point3::ORIGIN, Vector3::X, Vector3::Y).unwrap(),
            Beam {
                length: 3.,
                wall_width: 1.,
                end_width: 1.,
                wall_thickness: 0.5,
                end_thickness: 0.3,
            },
            Hook {
                length: 0.6,
                undercut: 0.2,
                tip: 0.2,
                retention_angle: PI / 2.,
                insertion_angle: PI / 4.,
            },
        )
    }
    #[test]
    fn beam_and_hook_volumes() {
        let (f, mut b, h) = fixture();
        let v = b.tool(f, h).unwrap().volume(1e-6).unwrap();
        assert!((v - 1.42).abs() < 1e-6, "{v}");
        b.wall_width = 2.;
        let v = b.tool(f, h).unwrap().volume(1e-6).unwrap();
        assert!((v - 2.07).abs() < 1e-6, "{v}");
    }

    #[test]
    fn groove_clearance_and_validation() {
        let (f, b, mut h) = fixture();
        let groove = ParallelGroove {
            depth: 0.2,
            width: 1.2,
            back_clearance: 0.1,
            length_clearance: 0.2,
        };
        assert!((groove.tool(f, b, h).unwrap().volume(1e-6).unwrap() - 0.6).abs() < 1e-6);
        h.retention_angle = 0.;
        assert!(b.tool(f, h).is_err());
        assert!(SnapFrame::new(Point3::ORIGIN, Vector3::X, Vector3::X).is_err());
    }
}
