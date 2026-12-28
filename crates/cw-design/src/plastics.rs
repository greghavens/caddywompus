//! Plastic features authored on sketches. The geometry kernel consumes
//! evaluated model parameters each time the timeline is replayed.
use crate::design::Design;
use crate::design_geometry::HoleEntry;
use crate::error::{DesignError, DesignResult, api};
use crate::geometry::{DrillLocations, FeatureGeometry};
use crate::types::EntryKey;
use cw_features::{
    FeatureClass,
    boss::{BossFeatureInput, BossRibs, BossSide, HoleExtent},
};
use cw_math::{Point3, Vector3};

/// End of the receiving side's pilot.
#[derive(Debug, Clone, Copy, Default)]
pub enum PilotEnd<'a> {
    /// Open at the outer wall.
    #[default]
    Through,
    /// Depth measured from the parting end.
    Depth(&'a str),
    /// Material remaining at the far side.
    Wall(&'a str),
}

/// A radial rib pattern, referenced to the sketch X direction.
#[derive(Debug, Clone, Copy)]
pub struct BossWebs<'a> {
    /// Number of webs.
    pub count: &'a str,
    /// Reach from the axis.
    pub length: &'a str,
    /// Width of each reinforcing web.
    pub thickness: &'a str,
    /// Recess from the parting end.
    pub offset: &'a str,
    /// Initial azimuth.
    pub rotation: &'a str,
    /// Pattern sweep.
    pub sweep: &'a str,
}

/// One side of a boss, with an optional axial bore, screw seat and ribs.
#[derive(Debug, Clone, Copy)]
pub struct BossWall<'a> {
    /// Outside diameter.
    pub diameter: &'a str,
    /// Setback from the sketch plane plus the common offset.
    pub clearance: &'a str,
    /// Pilot diameter, or a solid shank.
    pub hole: Option<&'a str>,
    /// Hole termination on the receiving side.
    pub end: PilotEnd<'a>,
    /// Flat, countersunk or counterbored entry.
    pub seat: HoleEntry<'a>,
    /// Reinforcement pattern.
    pub ribs: Option<BossWebs<'a>>,
}
impl<'a> BossWall<'a> {
    /// A straight solid cylinder with its end on the parting plane.
    #[must_use]
    pub fn solid(diameter: &'a str) -> Self {
        Self {
            diameter,
            clearance: "0 cm",
            hole: None,
            end: PilotEnd::Through,
            seat: HoleEntry::Simple,
            ribs: None,
        }
    }
    fn parameters(
        self,
        fields: &mut Vec<&'static str>,
        inputs: &mut Vec<&'a str>,
        side: usize,
    ) -> DesignResult<()> {
        const NAMES: [[&str; 14]; 2] = [
            [
                "Boss1Diameter",
                "Boss1Clearance",
                "Boss1HoleDiameter",
                "Boss1Depth",
                "Boss1Wall",
                "Boss1SeatDiameter",
                "Boss1SeatDepth",
                "Boss1SeatAngle",
                "Boss1RibCount",
                "Boss1RibLength",
                "Boss1RibThickness",
                "Boss1RibOffset",
                "Boss1RibRotation",
                "Boss1RibAngle",
            ],
            [
                "Boss2Diameter",
                "Boss2Clearance",
                "Boss2HoleDiameter",
                "Boss2Depth",
                "Boss2Wall",
                "Boss2SeatDiameter",
                "Boss2SeatDepth",
                "Boss2SeatAngle",
                "Boss2RibCount",
                "Boss2RibLength",
                "Boss2RibThickness",
                "Boss2RibOffset",
                "Boss2RibRotation",
                "Boss2RibAngle",
            ],
        ];
        let mut put = |i: usize, v: &'a str| {
            fields.push(NAMES[side][i]);
            inputs.push(v);
        };
        put(0, self.diameter);
        put(1, self.clearance);
        if let Some(d) = self.hole {
            put(2, d);
        } else if !matches!(self.seat, HoleEntry::Simple) || !matches!(self.end, PilotEnd::Through)
        {
            return Err(DesignError::bad_call("a pilot diameter is required"));
        }
        match self.end {
            PilotEnd::Through => (),
            PilotEnd::Depth(depth) => put(3, depth),
            PilotEnd::Wall(wall) => put(4, wall),
        }
        match self.seat {
            HoleEntry::Simple => (),
            HoleEntry::Counterbore { diameter, depth } => {
                put(5, diameter);
                put(6, depth);
            }
            HoleEntry::Countersink { diameter, angle } => {
                put(5, diameter);
                put(7, angle);
            }
        }
        if let Some(w) = self.ribs {
            for (i, v) in [
                w.count,
                w.length,
                w.thickness,
                w.offset,
                w.rotation,
                w.sweep,
            ]
            .into_iter()
            .enumerate()
            {
                put(8 + i, v);
            }
        }
        Ok(())
    }
}

fn count(n: f64) -> Option<u32> {
    if !n.is_finite() || n < 1.0 || n.fract() != 0. || n > f64::from(u32::MAX) {
        return None;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    Some(n as u32)
}
fn wall(values: &[(String, f64)], prefix: &str, reference: Vector3) -> Option<BossSide> {
    let get = |name: &str| {
        values
            .iter()
            .find(|(s, _)| s.strip_prefix(prefix) == Some(name))
            .map(|(_, v)| *v)
    };
    let mut side = BossSide::blank(get("Diameter")?);
    side.clearance = get("Clearance")?;
    side.hole_diameter = get("HoleDiameter");
    side.extent = if let Some(d) = get("Depth") {
        HoleExtent::BlindDepth(d)
    } else if let Some(w) = get("Wall") {
        HoleExtent::BlindFull(w)
    } else {
        HoleExtent::Through
    };
    if let Some(major) = get("SeatDiameter") {
        side.countersink_angle = get("SeatAngle");
        let depth = match side.countersink_angle {
            Some(angle) => (major - side.hole_diameter?) / (2. * (angle / 2.).tan()),
            None => get("SeatDepth")?,
        };
        side.counterbore = Some((major, depth));
    }
    if let Some(n) = get("RibCount") {
        side.ribs = Some(BossRibs {
            count: count(n)?,
            length: get("RibLength")?,
            thickness: get("RibThickness")?,
            offset: get("RibOffset")?,
            reference,
            rotation: get("RibRotation")?,
            total_angle: get("RibAngle")?,
        });
    }
    Some(side)
}
pub(crate) fn bosses(
    points: &DrillLocations,
    reverse: bool,
    params: &[(String, f64)],
    stock: &mut [cw_brep::BRepBody],
) -> Option<Vec<usize>> {
    let mut input = BossFeatureInput::new(
        points
            .centers
            .iter()
            .map(|&[x, y, z]| Point3::new(x, y, z))
            .collect(),
        Vector3::from(points.normal),
    );
    input.offset = params.iter().find(|(r, _)| r == "BossOffset")?.1;
    input.is_default_direction = !reverse;
    for (prefix, out) in [("Boss1", &mut input.side1), ("Boss2", &mut input.side2)] {
        if params.iter().any(|(label, _)| label.starts_with(prefix)) {
            *out = Some(wall(params, prefix, Vector3::from(points.x_axis))?);
        }
    }
    let features = input.add_to(stock).ok()?;
    Some(
        features
            .into_iter()
            .map(|f| f.participant)
            .collect::<std::collections::BTreeSet<_>>()
            .into_iter()
            .collect(),
    )
}

impl Design {
    /// Form the nearest housing wall on either or both sides of the selected
    /// points. The first side faces the fastener head. A second side can
    /// retain a blind bottom for the thread. One edit owns the whole group.
    ///
    /// # Errors
    /// A missing point or participant, an invalid seat, or a failing union.
    pub fn add_boss(
        &mut self,
        owner: EntryKey,
        points: &[usize],
        offset: &str,
        reverse: bool,
        sides: [Option<BossWall<'_>>; 2],
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let sketch = self.section_sketch(owner)?;
            if points.is_empty()
                || points
                    .iter()
                    .collect::<std::collections::BTreeSet<_>>()
                    .len()
                    != points.len()
                || sides.iter().all(Option::is_none)
            {
                return Err(DesignError::bad_call(
                    "select distinct boss locations and a side",
                ));
            }
            let locations = self
                .state
                .drill_locations(sketch, points)
                .ok_or_else(|| DesignError::bad_call("missing boss position"))?;
            let mut roles = vec!["BossOffset"];
            let mut expressions = vec![offset];
            for (i, side) in sides.into_iter().enumerate() {
                if let Some(side) = side {
                    side.parameters(&mut roles, &mut expressions, i)?;
                }
            }
            let parameters = roles
                .iter()
                .zip(&expressions)
                .map(|(&r, v)| {
                    Ok((
                        r.to_owned(),
                        self.evaluate_expression(v, cw_features::role_units(r))?,
                    ))
                })
                .collect::<DesignResult<Vec<_>>>()?;
            let mut stock: Vec<_> = self
                .solid_bodies()
                .iter()
                .zip(self.solid_body_components())
                .filter(|(_, c)| *c == self.active_component())
                .map(|(b, _)| b.clone())
                .collect();
            if bosses(&locations, reverse, &parameters, &mut stock).is_none_or(|t| t.is_empty()) {
                return Err(DesignError::bad_call(
                    "boss dimensions or participants are invalid",
                ));
            }
            self.add_feature_with_geometry(
                FeatureClass::Boss,
                &roles,
                &expressions,
                FeatureGeometry::Boss {
                    sketch,
                    points: points.to_vec(),
                    reverse,
                },
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::document::{export_f3d_bytes, import_f3d_bytes};
    use crate::geometry::SketchPlane;

    fn plate(d: &mut Design, z: f64) -> DesignResult<()> {
        let mut frame = SketchPlane::XY;
        frame.origin[2] = z;
        let sketch = d.add_sketch_on_frame(None, frame)?;
        d.add_sketch_two_point_rectangle(sketch, [-5., -3.], [5., 3.])?;
        d.add_extrude_simple(sketch, 0, "1 cm", 3)?;
        Ok(())
    }
    fn volume(d: &Design, slot: usize) -> f64 {
        d.solid_bodies()[slot].volume(1e-7).unwrap()
    }

    #[test]
    fn paired_boss_selects_nearest_walls_and_updates_both_locations() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        plate(&mut d, 4.)?;
        plate(&mut d, 2.)?;
        plate(&mut d, -3.)?;
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        let a = d.add_sketch_point(sketch, [0.; 3])?;
        let b = d.add_sketch_point(sketch, [2., 0., 0.])?;
        let miss = d.add_sketch_point(sketch, [12., 0., 0.])?;
        let head = BossWall {
            hole: Some("4 mm"),
            ..BossWall::solid("10 mm")
        };
        let sides = [Some(head), Some(BossWall::solid("1 cm"))];
        let before = d.timeline_count()?;
        for bad in [[a, miss], [a, a]] {
            assert!(d.add_boss(sketch, &bad, "0 cm", false, sides).is_err());
        }
        assert_eq!(before, d.timeline_count()?);
        let boss = d.add_boss(sketch, &[a, b], "0 cm", false, sides)?;
        let keys = d.solid_body_keys();
        assert_eq!(d.feature_input_bodies(boss)?, [keys[&1], keys[&2]]);
        let check = |doc: &Design, rad: f64| {
            assert_eq!(doc.solid_bodies().len(), 3);
            for (i, extra) in [0., 2. * (2. * rad * rad - 3. * 0.04), 1.]
                .into_iter()
                .enumerate()
            {
                let actual = volume(doc, i);
                assert!(
                    (actual - 60. - std::f64::consts::PI * extra).abs() < 1e-6,
                    "{i}: {actual}"
                );
            }
        };
        check(&d, 0.5);
        d.set_parameter_expression(d.entry_parameters(boss)[1], "12 mm")?;
        check(&d, 0.6);
        let restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        check(&restored, 0.6);
        d.undo()?;
        check(&d, 0.5);
        d.undo()?;
        assert!((volume(&d, 1) - 60.).abs() < 1e-6);
        Ok(())
    }

    #[test]
    fn reversed_receiver_accepts_a_blind_pilot_and_reinforcing_webs() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        plate(&mut d, 2.)?;
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        let p = d.add_sketch_point(sketch, [0.; 3])?;
        let mut wall = BossWall {
            hole: Some("4 mm"),
            end: PilotEnd::Wall("5 mm"),
            seat: HoleEntry::Counterbore {
                diameter: "8 mm",
                depth: "0.25 cm",
            },
            ..BossWall::solid("10 mm")
        };
        let sides = |v| [None, Some(v)];
        d.add_boss(sketch, &[p], "0 cm", true, sides(wall))?;
        let bare = volume(&d, 0);
        assert!(
            (bare - 60. - std::f64::consts::PI * (0.5 - 0.04 * 2.5 - 0.12 * 0.25)).abs() < 1e-5
        );
        d.undo()?;
        let webs = BossWebs {
            count: "4",
            length: "1 cm",
            thickness: "2 mm",
            offset: "0 cm",
            rotation: "0 deg",
            sweep: "360 deg",
        };
        wall.ribs = Some(BossWebs {
            count: "1.5",
            ..webs
        });
        assert!(d.add_boss(sketch, &[p], "0 cm", true, sides(wall)).is_err());
        wall.ribs = Some(webs);
        d.add_boss(sketch, &[p], "0 cm", true, sides(wall))?;
        assert!(volume(&d, 0) > bare);
        Ok(())
    }
}
