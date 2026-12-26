//! Inverse kinematics of a three-slide, roll–bend–roll placement head.

use super::{Joint, Machine, Variable};
use crate::{CamError, CamResult, machine::solver::Rigid};
use cw_math::Vector3;
use std::f64::consts::TAU;

fn vector([x, y, z]: [f64; 3]) -> Vector3 {
    Vector3::new(x, y, z)
}

fn rotation(j: &Joint, q: f64) -> Rigid {
    Rigid::rotation_about(j.pivot.unwrap_or_default(), j.axis.as_array(), q)
}

// Select the closest equivalent angle without crossing a travel stop.
fn wrap(value: f64, previous: f64, var: &Variable) -> Option<f64> {
    let [min, max] = var.limits;
    let lo = ((min - value) / TAU).ceil();
    let hi = ((max - value) / TAU).floor();
    if lo > hi {
        return None;
    }
    Some(value + TAU * ((previous - value) / TAU).round().clamp(lo, hi))
}

fn angle(v: Vector3, w: Vector3, axis: Vector3) -> f64 {
    axis.dot(v.cross(w))
        .atan2(v.dot(w) - v.dot(axis) * w.dot(axis))
}

/// Validated serial path to one machine head.
#[derive(Debug)]
pub struct Wrist<'a> {
    machine: &'a Machine,
    slides: [&'a Joint; 3],
    turns: [&'a Joint; 3],
    end: usize,
    tip: [f64; 3],
}

impl Machine {
    /// Resolve a terminal joint's serial chain. Slides precede wrist rotations.
    ///
    /// # Errors
    /// Rejects invalid links, repeated variables, missing axes and degenerate slides.
    pub fn wrist(&self, end: usize) -> CamResult<Wrist<'_>> {
        let mut chain = Vec::new();
        let mut next = Some(end);
        let mut used = std::collections::BTreeSet::new();
        while let Some(i) = next {
            let j = self
                .joints
                .get(i)
                .ok_or_else(|| CamError::bad_call("unknown joint"))?;
            if j.variable >= self.variables.len() || !used.insert(j.variable) {
                return Err(CamError::bad_call("invalid joint chain"));
            }
            chain.push(j);
            next = j.parent;
        }
        chain.reverse();
        let [x, y, z, a, b, c] = chain.as_slice() else {
            return Err(CamError::bad_call("expected six independent axes"));
        };
        let slides = [*x, *y, *z];
        let turns = [*a, *b, *c];
        if slides.iter().any(|j| j.pivot.is_some())
            || turns.iter().any(|j| j.pivot.is_none())
            || x.axis.dot(y.axis.cross(z.axis)).abs() < 1e-10
            || a.axis.cross(b.axis).length() < 1e-10
            || b.axis.cross(c.axis).length() < 1e-10
        {
            return Err(CamError::bad_call("invalid wrist axes"));
        }
        Ok(Wrist {
            machine: self,
            slides,
            turns,
            end,
            tip: self
                .references
                .get("tip-point")
                .copied()
                .unwrap_or_default(),
        })
    }
}

impl Wrist<'_> {
    /// Solve a desired tip frame in base coordinates, choosing the valid
    /// solution with the shortest squared travel in axis coordinates.
    /// At an aligned wrist the first roll retains its previous angle.
    ///
    /// # Errors
    /// Rejects invalid prior positions and unreachable frames.
    pub fn solve(&self, target: Rigid, previous: &[f64]) -> CamResult<Vec<f64>> {
        let machine = self.machine;
        machine.forward(previous)?;
        if !target
            .r
            .iter()
            .flatten()
            .chain(&target.t)
            .all(|v| v.is_finite())
        {
            return Err(CamError::bad_call("nonfinite target"));
        }
        let [a, b, c] = self.turns;
        let desired = vector(target.apply_vector(c.axis.as_array()));
        // The final turn leaves its own axis fixed. The first preserves
        // its projection onto the first axis. This isolates the bend.
        let constant = a.axis.dot(b.axis) * b.axis.dot(c.axis);
        let cosine = a.axis.dot(c.axis) - constant;
        let sine = a.axis.dot(b.axis.cross(c.axis));
        let ratio = (a.axis.dot(desired) - constant) / cosine.hypot(sine);
        if !ratio.is_finite() || ratio.abs() > 1. + 1e-10 {
            return Err(CamError::bad_call("unreachable orientation"));
        }
        let phase = sine.atan2(cosine);
        let offset = ratio.clamp(-1., 1.).acos();
        let mut best = None;
        let mut cost = f64::INFINITY;
        for bend in [phase + offset, phase - offset] {
            let mid = rotation(b, bend);
            let v = vector(mid.apply_vector(c.axis.as_array()));
            let roll = if a.axis.cross(v).length() < 1e-9 {
                previous[a.variable]
            } else {
                angle(v, desired, a.axis)
            };
            let partial = rotation(a, roll).then_inner(&mid);
            let remaining = partial.inverse().then_inner(&target);
            let perp = c.axis.arbitrary_perpendicular();
            let last = angle(
                perp,
                vector(remaining.apply_vector(perp.as_array())),
                c.axis,
            );
            let mut values = previous.to_vec();
            let mut valid = true;
            for (j, q) in self.turns.into_iter().zip([roll, bend, last]) {
                let i = j.variable;
                if let Some(value) = wrap(q, previous[i], &machine.variables[i]) {
                    values[i] = value;
                } else {
                    valid = false;
                    break;
                }
            }
            if !valid {
                continue;
            }
            let wrist = partial.then_inner(&rotation(c, last));
            let delta = vector(target.t) - vector(wrist.apply(self.tip));
            let [x, y, z] = self.slides.map(|j| j.axis);
            let det = x.dot(y.cross(z));
            for (j, dual) in self
                .slides
                .into_iter()
                .zip([y.cross(z), z.cross(x), x.cross(y)])
            {
                values[j.variable] = dual.dot(delta) / det;
            }
            let Ok(poses) = machine.forward(&values) else {
                continue;
            };
            let pose = poses[self.end];
            if (vector(pose.apply(self.tip)) - vector(target.t)).length() > 1e-7
                || pose
                    .r
                    .iter()
                    .flatten()
                    .zip(target.r.iter().flatten())
                    .any(|(x, y)| (x - y).abs() > 1e-7)
            {
                continue;
            }
            let distance = values
                .iter()
                .zip(previous)
                .map(|(x, y)| (x - y).powi(2))
                .sum::<f64>();
            if distance < cost {
                cost = distance;
                best = Some(values);
            }
        }
        best.ok_or_else(|| CamError::bad_call("no wrist solution within travel"))
    }
}

#[cfg(test)]
mod tests {
    use super::super::Head;
    use super::*;
    use std::collections::BTreeMap;

    fn machine() -> Machine {
        let axes = [
            Vector3::X,
            Vector3::Y,
            Vector3::Z,
            Vector3::Z,
            Vector3::Y,
            Vector3::Z,
        ];
        let mut variables = Vec::new();
        let mut joints = Vec::new();
        for (i, axis) in axes.into_iter().enumerate() {
            let name = i.to_string();
            variables.push(Variable {
                name: name.clone(),
                rotary: i >= 3,
                limits: [-10., 10.],
                speed: 1.,
                acceleration: 1.,
            });
            joints.push(Joint {
                name,
                parent: i.checked_sub(1),
                parent_label: String::new(),
                variable: i,
                axis,
                pivot: (i >= 3).then_some([0.1, 0.2, 0.5]),
                priority: "medium".into(),
            });
        }
        Machine {
            variables,
            joints,
            head: Head {
                mask: vec![true],
                radius: 1.,
                material: 0,
                width: 1.,
                add: 1.,
                pinch: 0.,
                cut: 1.,
                travel: 1.,
            },
            solver: String::new(),
            normal_tolerance: None,
            references: BTreeMap::from([("tip-point".into(), [0., 0., 2.])]),
            nc_config: String::new(),
        }
    }

    #[test]
    fn inverse_matches_both_bend_branches_and_repeated_rolls() -> CamResult<()> {
        let m = machine();
        let wrist = m.wrist(5)?;
        for bend in [-1.1, 0., 0.5, std::f64::consts::PI] {
            let expected = [2., 1., -0.4, 6.7, bend, -2.];
            let mut pose = m.forward(&expected)?[5];
            pose.t = pose.apply(wrist.tip);
            let solution = wrist.solve(pose, &expected)?;
            for (v, want) in solution.into_iter().zip(expected) {
                assert!((v - want).abs() < 1e-7, "{v} vs {want}");
            }
        }
        assert!(wrist.solve(Rigid::translation([99.; 3]), &[0.; 6]).is_err());
        assert!(m.wrist(4).is_err());
        Ok(())
    }
}
