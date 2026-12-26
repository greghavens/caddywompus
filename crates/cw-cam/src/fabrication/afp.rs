//! Fibre-placement machine definitions and forward kinematics.

pub mod wrist;
use super::courses::Procedure;
use crate::{
    CamError, CamResult,
    machine::solver::Rigid,
    xml::{self, Element},
};
use cw_math::Vector3;
use std::collections::BTreeMap;

/// A controller variable, in the machine definition's units.
#[derive(Debug, Clone, PartialEq)]
pub struct Variable {
    /// Controller name.
    pub name: String,
    /// Rotation rather than translation.
    pub rotary: bool,
    /// Inclusive travel limits. An absent bound is infinite.
    pub limits: [f64; 2],
    /// Speed limit.
    pub speed: f64,
    /// Acceleration limit.
    pub acceleration: f64,
}

/// One joint in parent-before-child order.
#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    /// Joint identifier.
    pub name: String,
    /// Parent index, absent at the base.
    pub parent: Option<usize>,
    /// Parent attachment.
    pub parent_label: String,
    /// Driving variable index.
    pub variable: usize,
    /// Unit vector.
    pub axis: Vector3,
    /// Rotation centre in the parent frame.
    pub pivot: Option<[f64; 3]>,
    /// Low, medium or high.
    pub priority: String,
}

/// Physical head data.
#[derive(Debug, Clone, PartialEq)]
pub struct Head {
    /// Allowed tow slots, indexed from zero internally.
    pub mask: Vec<bool>,
    /// Roller radius.
    pub radius: f64,
    /// Material variable index.
    pub material: usize,
    /// Tow width.
    pub width: f64,
    /// Distance to the add point.
    pub add: f64,
    /// Pinch distance.
    pub pinch: f64,
    /// Cut distance.
    pub cut: f64,
    /// Slide travel.
    pub travel: f64,
}

/// Parsed AFP machine and controller settings.
#[derive(Debug, Clone, PartialEq)]
pub struct Machine {
    /// Axis variables.
    pub variables: Vec<Variable>,
    /// Ordered axes.
    pub joints: Vec<Joint>,
    /// Head definition.
    pub head: Head,
    /// Configured solver.
    pub solver: String,
    /// Surface normal tolerance, when specified.
    pub normal_tolerance: Option<f64>,
    /// Wrist references and tool tip.
    pub references: BTreeMap<String, [f64; 3]>,
    /// Controller configuration.
    pub nc_config: String,
}

fn required<'a>(node: &'a Element, key: &str) -> CamResult<&'a str> {
    node.get(key)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .ok_or_else(|| CamError::bad_call(format!("missing {key}")))
}
fn scalar(value: &str) -> CamResult<f64> {
    value
        .trim()
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .ok_or_else(|| CamError::bad_call("invalid machine value"))
}
fn triple(value: &str) -> CamResult<[f64; 3]> {
    let mut items = value.split(',');
    let mut result = [0.; 3];
    for entry in &mut result {
        *entry = scalar(items.next().unwrap_or(""))?;
    }
    if items.next().is_some() {
        return Err(CamError::bad_call("expected three coordinates"));
    }
    Ok(result)
}
fn child<'a>(node: &'a Element, key: &str) -> CamResult<&'a Element> {
    node.find(key)
        .ok_or_else(|| CamError::bad_call(format!("missing {key}")))
}

impl Machine {
    /// Load a machine XML document. Joint references must resolve to
    /// previously declared parents.
    ///
    /// # Errors
    /// Rejects missing equipment, malformed axes, incompatible references,
    /// invalid dimensions and unknown controller options.
    pub fn parse(text: &str) -> CamResult<Self> {
        let root = xml::parse(text).map_err(CamError::bad_call)?;
        if required(&root, "type")? != "AFP" || required(&root, "ncformat")? != "IngersollAFPGCode"
        {
            return Err(CamError::bad_call("unsupported machine or NC format"));
        }
        let mut names = BTreeMap::new();
        let mut variables = Vec::new();
        for v in child(&root, "variables")?.find_all("variable") {
            let name = required(v, "name")?.to_owned();
            let min = v
                .get("minimum")
                .map(scalar)
                .transpose()?
                .unwrap_or(f64::NEG_INFINITY);
            let max = v
                .get("maximum")
                .map(scalar)
                .transpose()?
                .unwrap_or(f64::INFINITY);
            if min > max || names.insert(name.clone(), variables.len()).is_some() {
                return Err(CamError::bad_call("invalid or repeated variable"));
            }
            variables.push(Variable {
                name,
                rotary: match v.get("type").unwrap_or("linear") {
                    "rotary" => true,
                    "linear" => false,
                    _ => return Err(CamError::bad_call("invalid variable type")),
                },
                limits: [min, max],
                speed: scalar(required(v, "max-speed")?)?,
                acceleration: scalar(required(v, "max-accel")?)?,
            });
        }
        let lookup = |key: &str| {
            names
                .get(key)
                .copied()
                .ok_or_else(|| CamError::bad_call("unknown machine variable"))
        };
        let mut joints = Vec::new();
        let mut parents = BTreeMap::new();
        for j in child(&root, "joints")?.find_all("joint") {
            let name = required(j, "name")?.to_owned();
            let parent = j
                .get("parent")
                .filter(|v| !v.is_empty())
                .map(|p| {
                    parents
                        .get(p)
                        .copied()
                        .ok_or_else(|| CamError::bad_call("unknown joint parent"))
                })
                .transpose()?;
            if parents.insert(name.clone(), joints.len()).is_some() {
                return Err(CamError::bad_call("duplicate joint"));
            }
            let variable = lookup(required(j, "variables")?)?;
            let pivot = match required(j, "type")? {
                "rotation" if variables[variable].rotary => Some(triple(required(j, "pivot")?)?),
                "translation" if !variables[variable].rotary => None,
                _ => return Err(CamError::bad_call("incompatible joint and variable")),
            };
            let [x, y, z] = triple(required(j, "vector")?)?;
            let axis = Vector3::new(x, y, z);
            if axis.length() <= 1e-12 || !axis.length().is_finite() {
                return Err(CamError::bad_call("invalid joint axis"));
            }
            let priority = j.get("priority").unwrap_or("medium");
            if !matches!(priority, "low" | "medium" | "high") {
                return Err(CamError::bad_call("unknown joint priority"));
            }
            joints.push(Joint {
                name,
                parent,
                parent_label: j.get("parentLabel").unwrap_or_default().to_owned(),
                variable,
                axis: axis / axis.length(),
                pivot,
                priority: priority.to_owned(),
            });
        }
        let mask = child(&root, "mask")?;
        let count = required(mask, "numTows")?
            .parse::<usize>()
            .map_err(|_| CamError::bad_call("invalid tow count"))?;
        if count == 0 || count > i16::MAX as usize {
            return Err(CamError::bad_call("invalid tow count"));
        }
        let mut allowed = vec![false; count];
        let slot = |s: &str| {
            s.trim()
                .parse::<usize>()
                .ok()
                .filter(|&n| n > 0 && n <= count)
                .ok_or_else(|| CamError::bad_call("invalid tow number"))
        };
        for range in mask.text.split(',') {
            let (start, end) = range.split_once('-').unwrap_or((range, range));
            let (start, end) = (slot(start)?, slot(end)?);
            if start > end {
                return Err(CamError::bad_call("reversed tow range"));
            }
            allowed[start - 1..end].fill(true);
        }
        let mask = allowed;
        let length = |key: &str| -> CamResult<f64> {
            let n = scalar(required(&root, key)?)?;
            if n > 0. || (key == "add-pinch" && n == 0.) {
                Ok(n)
            } else {
                Err(CamError::bad_call(format!("invalid {key}")))
            }
        };
        let head = Head {
            mask,
            radius: length("roller-radius")?,
            material: lookup(required(&root, "material-axis")?)?,
            width: length("tow-width")?,
            add: length("add-distance")?,
            pinch: length("add-pinch")?,
            cut: length("cut-distance")?,
            travel: length("head-travel")?,
        };
        let mut normal_tolerance = None;
        let mut references = BTreeMap::new();
        for entry in root
            .get("solver-config")
            .unwrap_or("")
            .split(';')
            .filter(|s| !s.trim().is_empty())
        {
            let (key, value) = entry
                .split_once(':')
                .ok_or_else(|| CamError::bad_call("invalid solver option"))?;
            match key.trim() {
                "normal-tolerance" => normal_tolerance = Some(scalar(value)?),
                k @ ("first-roll-reference"
                | "second-roll-reference"
                | "bend-reference"
                | "tip-point") => {
                    references.insert(k.to_owned(), triple(value)?);
                }
                _ => return Err(CamError::bad_call("unknown solver option")),
            }
        }
        Ok(Self {
            variables,
            joints,
            head,
            solver: root.get("solver").unwrap_or_default().into(),
            normal_tolerance,
            references,
            nc_config: root.get("nc-config").unwrap_or_default().into(),
        })
    }

    /// Evaluate joint-to-base transforms. Rotations and corresponding
    /// variable limits are interpreted in radians.
    ///
    /// # Errors
    /// Rejects nonfinite or out-of-travel positions and broken joint references.
    pub fn forward(&self, values: &[f64]) -> CamResult<Vec<Rigid>> {
        if values.len() != self.variables.len()
            || values
                .iter()
                .zip(&self.variables)
                .any(|(&v, var)| !v.is_finite() || v < var.limits[0] || v > var.limits[1])
        {
            return Err(CamError::bad_call("invalid machine position"));
        }
        let mut poses: Vec<Rigid> = Vec::new();
        for j in &self.joints {
            let &v = values
                .get(j.variable)
                .ok_or_else(|| CamError::bad_call("unknown variable"))?;
            let local = if let Some(p) = j.pivot {
                Rigid::rotation_about(p, j.axis.as_array(), v)
            } else {
                Rigid::translation((j.axis * v).as_array())
            };
            poses.push(if let Some(parent) = j.parent {
                poses
                    .get(parent)
                    .ok_or_else(|| CamError::bad_call("unknown parent"))?
                    .then_inner(&local)
            } else {
                local
            });
        }
        Ok(poses)
    }

    /// Check deposition commands against the head mask.
    ///
    /// # Errors
    /// Reports the first course and segment requesting a disabled or missing slot.
    pub fn validate_tows(&self, job: &Procedure) -> CamResult<()> {
        for (i, course) in job.courses.iter().enumerate() {
            for (j, segment) in course.iter().enumerate() {
                if segment
                    .slots
                    .iter()
                    .any(|&k| self.head.mask.get(k) != Some(&true))
                {
                    return Err(CamError::bad_call(format!(
                        "incompatible tow mask at course {i}, segment {j}"
                    )));
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::super::courses::Segment;
    use super::*;
    use cw_math::Point3;

    const SAMPLE: &str = r#"<machine type="AFP" ncformat="IngersollAFPGCode"
        roller-radius="2" tow-width="0.25" material-axis="feed"
        head-travel="10" cut-distance="0.5" add-distance="1" add-pinch="0"
        solver-config="tip-point:0,0,2; normal-tolerance:0.01">
        <mask numTows="5">1-3, 5</mask>
        <variables>
          <variable name="feed" max-speed="10" max-accel="5"/>
          <variable name="x" max-speed="12" max-accel="4" minimum="-3" maximum="8"/>
          <variable name="r" type="rotary" max-speed="3" max-accel="5"/>
        </variables>
        <joints>
          <joint name="slide" type="translation" variables="x" vector="2,0,0"/>
          <joint name="turn" type="rotation" variables="r" vector="0,0,1" pivot="1,0,0" parent="slide"/>
        </joints>
    </machine>"#;

    #[test]
    fn composed_pivot_and_one_based_tow_ranges() -> CamResult<()> {
        let machine = Machine::parse(SAMPLE)?;
        assert_eq!(machine.head.mask, [true, true, true, false, true]);
        assert_eq!(machine.references["tip-point"], [0., 0., 2.]);
        let transforms = machine.forward(&[0., 4., std::f64::consts::FRAC_PI_2])?;
        let p = transforms[1].apply([2., 0., 0.]);
        assert!((p[0] - 5.).abs() < 1e-12 && (p[1] - 1.).abs() < 1e-12);
        assert!(machine.forward(&[0., 9., 0.]).is_err());
        let mut job = Procedure {
            courses: vec![vec![Segment {
                ends: [Point3::ORIGIN, Point3::new(1., 0., 0.)],
                slots: vec![0, 2, 4],
            }]],
            links: vec![],
        };
        machine.validate_tows(&job)?;
        job.courses[0][0].slots.push(3);
        assert!(machine.validate_tows(&job).is_err());
        Ok(())
    }

    #[test]
    fn invalid_head_joints_and_options() {
        for (from, to) in [
            ("1-3, 5", "0"),
            ("1-3, 5", "1-6"),
            ("tip-point:", "unknown:"),
            ("0,0,2;", "0,0;"),
            ("pivot=", "p="),
            ("parent=\"slide\"", "parent=\"missing\""),
            ("minimum=\"-3\"", "minimum=\"9\""),
            ("type=\"rotary\"", "type=\"linear\""),
            ("add-pinch=\"0\"", "add-pinch=\"-1\""),
        ] {
            assert!(Machine::parse(&SAMPLE.replace(from, to)).is_err(), "{to}");
        }
    }
}
