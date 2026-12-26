//! Composite laser projection paths. Geometry is in model coordinates (cm).

pub mod dxf;

use cw_math::Point3;

/// Projector trail on a named layer.
#[derive(Clone, Debug, PartialEq)]
pub struct Trail {
    /// Layer name in the output.
    pub layer: String,
    /// Ordered points in cm.
    pub points: Vec<Point3>,
    /// Include the final segment back to the start.
    pub closed: bool,
}

use super::composites::{Layup, Ply, Sequence, Shape};
use crate::{CamError, CamResult};
use std::collections::BTreeSet;

/// Projector output format IDs in file order. Recognizing an ID does not
/// imply that the corresponding writer is installed.
pub const OUTPUT_FORMATS: [&str; 13] = [
    "Virtek",
    "LPT",
    "FARO",
    "LAP",
    "SL",
    "Assembly Guidance",
    "Aligned Vision",
    "General Scanning",
    "APT",
    "APT_2",
    "SL APT",
    "DXF",
    "TruNest",
];

/// Projection source flags, independent of output format IDs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Source {
    /// Additional contours, parameters, or text.
    Extra = 1,
    /// Fibre reference geometry.
    Rosette = 2,
    /// Seed curve.
    Seed = 4,
}

/// Registration targets and operator comment.
#[derive(Clone, Debug)]
pub struct Projector {
    targets: Vec<Point3>,
    /// Operator comment.
    pub comment: String,
}

impl Projector {
    /// Create a projector with finite registration targets.
    ///
    /// # Errors
    /// Rejects missing or malformed registration points.
    pub fn new(targets: Vec<Point3>, comment: String) -> CamResult<Self> {
        if targets.is_empty()
            || targets
                .iter()
                .any(|p| !p.as_array().into_iter().all(f64::is_finite))
        {
            return Err(CamError::bad_call("invalid projector targets"));
        }
        Ok(Self { targets, comment })
    }

    /// Registration points in acquisition order.
    #[must_use]
    pub fn targets(&self) -> &[Point3] {
        &self.targets
    }
}

/// The shape and all its enclosing names for parameter evaluation.
#[derive(Debug, Clone, Copy)]
pub struct Context<'a> {
    /// Originating file.
    pub source: &'a str,
    /// Part label.
    pub part: &'a str,
    /// Current stack.
    pub layup: &'a Layup,
    /// Enclosing sequence.
    pub sequence: &'a Sequence,
    /// Material-bearing ply.
    pub ply: &'a Ply,
    /// Effective region.
    pub shape: &'a Shape,
}

impl Context<'_> {
    /// Expand known percent-delimited fields once. Preserve unknown tokens.
    #[must_use]
    pub fn evaluate(&self, text: &str) -> String {
        let mut result = String::new();
        let mut rest = text;
        while let Some(i) = rest.find('%') {
            result.push_str(&rest[..i]);
            rest = &rest[i..];
            let Some(j) = rest[1..].find('%') else { break };
            if j == 0 {
                result.push('%');
                rest = &rest[1..];
                continue;
            }
            let key = &rest[1..=j];
            let angle = self.ply.orientation.to_string();
            result.push_str(match key {
                "SOURCE" => self.source,
                "PART" => self.part,
                "SEQ" => &self.sequence.name,
                "LAYUP" => &self.layup.name,
                "PLY" => &self.ply.shape.name,
                "SUBPLY" if self.ply.subplies.is_empty() => "",
                "SUBPLY" => &self.shape.name,
                "MAT" => &self.ply.material.name,
                "MAT_ID" => &self.ply.material.id,
                "ORI" => &angle,
                _ => &rest[..j + 2],
            });
            rest = &rest[j + 2..];
        }
        result.push_str(rest);
        result
    }
}

/// Per-shape projection diagnostics, in sequence and ply order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Problem {
    /// No output name.
    EmptyName,
    /// Repeated output name.
    DuplicateName,
    /// No complete contour.
    MissingContour,
    /// No reference frame.
    MissingRosette,
    /// No seed point.
    MissingSeed,
    /// No seed path.
    MissingSeedCurve,
}

/// Result of scanning a layup. Diagnostic indices count effective shapes from zero.
#[derive(Debug, Default, PartialEq)]
pub struct Projection {
    /// Ordered paths.
    pub trails: Vec<Trail>,
    /// Missing inputs and name collisions.
    pub problems: Vec<(usize, Problem)>,
}

impl Layup {
    /// Read effective shapes in stack order. The template supplies DXF layer
    /// names. Optional seed paths follow the same direction as their ply.
    #[must_use]
    pub fn projection(
        &self,
        source: &str,
        part: &str,
        template: &str,
        flat: bool,
        include_seed: bool,
    ) -> Projection {
        let mut result = Projection::default();
        let mut names = BTreeSet::new();
        let mut index = 0;
        for sequence in &self.sequences {
            for ply in &sequence.plies {
                for shape in ply.regions() {
                    let context = Context {
                        source,
                        part,
                        layup: self,
                        sequence,
                        ply,
                        shape,
                    };
                    let layer = context.evaluate(template);
                    let contours = if flat {
                        &shape.flat_pattern
                    } else {
                        &shape.boundaries
                    };
                    let valid = !contours.is_empty() && contours.iter().all(|c| c.len() >= 3);
                    let empty = layer.trim().is_empty();
                    for (missing, problem) in [
                        (empty, Problem::EmptyName),
                        (
                            !empty && !names.insert(layer.clone()),
                            Problem::DuplicateName,
                        ),
                        (!valid, Problem::MissingContour),
                        (ply.rosette.is_none(), Problem::MissingRosette),
                        (shape.seed.is_none(), Problem::MissingSeed),
                        (shape.seed_curve.len() < 2, Problem::MissingSeedCurve),
                    ] {
                        if missing {
                            result.problems.push((index, problem));
                        }
                    }
                    index += 1;
                    if !valid || empty {
                        continue;
                    }
                    let mut emit = |path: &[Point3], closed| {
                        let mut points = path.to_vec();
                        if self.reversed {
                            points.reverse();
                        }
                        result.trails.push(Trail {
                            layer: layer.clone(),
                            points,
                            closed,
                        });
                    };
                    for contour in contours {
                        emit(contour, true);
                    }
                    if include_seed && shape.seed_curve.len() >= 2 {
                        emit(&shape.seed_curve, false);
                    }
                }
            }
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fabrication::{composites::Material, wireframe::Axes};
    use cw_math::Vector3;

    #[test]
    fn subdivision_names_orientation_and_holes_reach_output() -> CamResult<()> {
        let p = |x, y| Point3::new(x, y, 0.);
        let ring = |r: f64| vec![p(-r, -r), p(r, -r), p(r, r), p(-r, r)];
        let mut sub = Shape {
            name: "A".into(),
            boundaries: vec![ring(2.), ring(1.)],
            seed: Some(p(1., 0.)),
            seed_curve: vec![p(1., 0.), p(2., 0.)],
            ..Shape::default()
        };
        let a = sub.clone();
        sub.name = "B".into();
        let ply = Ply {
            shape: Shape {
                name: "base".into(),
                ..Shape::default()
            },
            subplies: vec![a, sub],
            rosette: Some(Axes::new(Point3::ORIGIN, Vector3::Z, Vector3::X, false)?),
            orientation: 45.,
            material: Material {
                id: "CF".into(),
                name: "carbon".into(),
                thickness: 0.125,
                density: 1.6,
            },
        };
        let stack = Layup {
            name: "shell".into(),
            reversed: true,
            sequences: vec![Sequence {
                name: "outer".into(),
                plies: vec![ply],
            }],
        };
        assert_eq!(stack.thickness_at(p(0., 0.))?, 0.);
        assert_eq!(stack.thickness_at(p(1.5, 0.))?, 0.125);
        let result = stack.projection(
            "src",
            "wing",
            "%PART%-%PLY%-%SUBPLY%-%MAT_ID%-%ORI%",
            false,
            true,
        );
        assert!(result.problems.is_empty());
        assert_eq!(result.trails.len(), 6);
        assert_eq!(result.trails[0].layer, "wing-base-A-CF-45");
        assert_eq!(result.trails[2].points, [p(2., 0.), p(1., 0.)]);
        assert_eq!(
            dxf::read(dxf::write(&result.trails)?.as_bytes())?,
            result.trails
        );
        assert_eq!(
            stack.projection("", "", "%PLY%", false, false).problems,
            [(1, Problem::DuplicateName)]
        );
        assert!(Projector::new(Vec::new(), String::new()).is_err());
        Ok(())
    }
}
