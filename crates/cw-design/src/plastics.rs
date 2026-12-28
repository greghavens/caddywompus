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
            let parameters = self.plastic_values(&roles, &expressions)?;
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

/// Dimensions of a hollow landing. The sign of height controls direction.
#[derive(Debug, Clone, Copy)]
pub struct Landing<'a> {
    /// Rise above the sketch.
    pub height: &'a str,
    /// Top material thickness.
    pub thickness: &'a str,
    /// Side wall thickness.
    pub wall: &'a str,
    /// Taper of the outside wall.
    pub platform_draft: &'a str,
    /// Taper of the inner wall.
    pub clearance_draft: &'a str,
    /// Expansion of the outline.
    pub offset: &'a str,
}
/// A rim or a matching groove, referenced to the left side of a directed path.
#[derive(Debug, Clone, Copy)]
pub struct Rim<'a> {
    /// Projection above the wall.
    pub height: &'a str,
    /// Width at the base.
    pub width: &'a str,
    /// Shoulder setback.
    pub shoulder: &'a str,
    /// Taper of the inside surface.
    pub inside_angle: &'a str,
    /// Taper of the outside surface.
    pub outside_angle: &'a str,
    /// Side and top clearance for a mating groove. Omit to join a lip.
    pub clearance: Option<&'a str>,
    /// Switch the pull direction.
    pub reverse: bool,
}

pub(crate) fn platform(
    body: &cw_brep::BRepBody,
    plane: &crate::geometry::SketchPlane,
    profile: &crate::geometry::SketchProfile,
    params: &[(String, f64)],
) -> Option<cw_brep::BRepBody> {
    let crate::geometry::ProfileLoop::Polygon(outline) = &profile.outer else {
        return None;
    };
    if !profile.voids.is_empty() {
        return None;
    }
    let points = outline
        .iter()
        .map(|&p| Point3::from(plane.to_world(p)))
        .collect::<Vec<_>>();
    let get = |id: &str| params.iter().find(|(r, _)| r == id).map(|(_, v)| *v);
    let rest = cw_features::rest::Rest {
        height: get("RestHeight")?,
        thickness: get("PlatformThickness")?,
        wall_thickness: get("WallThickness")?,
        platform_draft: get("PlatformDraft")?,
        clearance_draft: get("ClearanceDraft")?,
        offset: get("RestOffset")?,
    };
    rest.apply(body, &points, Vector3::from(plane.normal()))
        .ok()
}

pub(crate) fn rim(
    body: &cw_brep::BRepBody,
    path: &[crate::geometry::PathSegment],
    groove: bool,
    reverse: bool,
    params: &[(String, f64)],
) -> Option<cw_brep::BRepBody> {
    let mut points: Vec<Point3> = Vec::new();
    let mut pull = Vector3::from(path.first()?.plane.normal());
    if reverse {
        pull = -pull;
    }
    for seg in path {
        seg.line_axis()?;
        let (a, b) = seg.endpoints();
        if points.is_empty() {
            points.extend([a, b]);
            continue;
        }
        let near = |p: Point3, q: Point3| p.distance_to(q) < 1e-7;
        if points.len() == 2 && (near(points[0], a) || near(points[0], b)) {
            points.reverse();
        }
        let last = *points.last()?;
        if near(last, a) {
            points.push(b);
        } else if near(last, b) {
            points.push(a);
        } else {
            return None;
        }
    }
    let get = |id: &str| params.iter().find(|(r, _)| r == id).map(|(_, v)| *v);
    let lip = cw_features::lip::Lip {
        height: get("LipHeight")?,
        width: get("LipWidth")?,
        shoulder: get("Shoulder")?,
        inside_angle: get("LipInsideAngle")?,
        outside_angle: get("LipOutsideAngle")?,
        groove,
        clearance: get("GrooveClearance").unwrap_or(0.),
    };
    lip.apply(body, &points, pull).ok()
}
impl Design {
    fn plastic_target(&self, body: usize) -> DesignResult<usize> {
        let slot = self.local_body(body)?;
        if self.solid_body_components()[body] != self.active_component() {
            return Err(DesignError::bad_call(
                "select a body in the active component",
            ));
        }
        Ok(slot)
    }
    fn plastic_values(&self, fields: &[&str], values: &[&str]) -> DesignResult<Vec<(String, f64)>> {
        fields
            .iter()
            .zip(values)
            .map(|(&field, text)| {
                Ok((
                    field.to_owned(),
                    self.evaluate_expression(text, cw_features::role_units(field))?,
                ))
            })
            .collect()
    }

    /// Form a wall-supported platform from a sketch region on a housing.
    ///
    /// # Errors
    /// Missing stock or profile, invalid draft or a platform that misses the housing.
    pub fn add_rest(
        &mut self,
        target: usize,
        owner: EntryKey,
        profile: usize,
        size: Landing<'_>,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let sketch = self.section_sketch(owner)?;
            let body = self.plastic_target(target)?;
            let source = self.sketch_shapes(owner)?;
            let region = source
                .profiles
                .get(profile)
                .ok_or_else(|| DesignError::bad_call("select a closed footprint"))?;
            let roles = [
                "RestHeight",
                "PlatformThickness",
                "WallThickness",
                "PlatformDraft",
                "ClearanceDraft",
                "RestOffset",
            ];
            let values = [
                size.height,
                size.thickness,
                size.wall,
                size.platform_draft,
                size.clearance_draft,
                size.offset,
            ];
            let params = self.plastic_values(&roles, &values)?;
            platform(&self.solid_bodies()[target], &source.plane, region, &params).ok_or_else(
                || {
                    DesignError::bad_call(
                        "the profile and dimensions cannot form a rest on this body",
                    )
                },
            )?;
            self.add_feature_with_geometry(
                FeatureClass::Rest,
                &roles,
                &values,
                FeatureGeometry::Rest {
                    body,
                    sketch,
                    profile,
                },
            )
        })
    }

    /// Create a lip or cut the receiving groove along a sketch chain.
    ///
    /// # Errors
    /// Invalid selections, disconnected curves, collapsed walls or missing stock.
    pub fn add_lip(
        &mut self,
        target: usize,
        chain: &[(EntryKey, usize)],
        spec: Rim<'_>,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let body = self.plastic_target(target)?;
            let path = chain
                .iter()
                .map(|&(key, i)| Ok((self.section_sketch(key)?, i)))
                .collect::<DesignResult<Vec<_>>>()?;
            let segments = self
                .state
                .path_segments(&path)
                .ok_or_else(|| DesignError::bad_call("missing path segment"))?;
            let mut roles = vec![
                "LipHeight",
                "LipWidth",
                "Shoulder",
                "LipInsideAngle",
                "LipOutsideAngle",
            ];
            let mut values = vec![
                spec.height,
                spec.width,
                spec.shoulder,
                spec.inside_angle,
                spec.outside_angle,
            ];
            if let Some(gap) = spec.clearance {
                roles.push("GrooveClearance");
                values.push(gap);
            }
            let params = self.plastic_values(&roles, &values)?;
            let groove = spec.clearance.is_some();
            let reverse = spec.reverse;
            rim(
                &self.solid_bodies()[target],
                &segments,
                groove,
                reverse,
                &params,
            )
            .ok_or_else(|| {
                DesignError::bad_call("select a connected planar path that meets the part")
            })?;
            self.add_feature_with_geometry(
                FeatureClass::Lip,
                &roles,
                &values,
                FeatureGeometry::Lip {
                    body,
                    path,
                    groove,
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
    fn raised_platform_keeps_a_pocket_below_the_landing() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        plate(&mut d, -1.)?;
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [-2., -2.], [2., 2.])?;
        let sizes = Landing {
            height: "2 cm",
            thickness: "5 mm",
            wall: "5 mm",
            platform_draft: "0 deg",
            clearance_draft: "0 deg",
            offset: "0 mm",
        };
        assert!(
            d.add_rest(
                0,
                k,
                0,
                Landing {
                    wall: "5 cm",
                    ..sizes
                }
            )
            .is_err()
        );
        let id = d.add_rest(0, k, 0, sizes)?;
        assert_eq!(d.feature_input_bodies(id)?, [d.solid_body_keys()[&0]]);
        assert!((volume(&d, 0) - 78.5).abs() < 1e-6);
        d.set_parameter_expression(d.entry_parameters(id)[0], "3 cm")?;
        assert!((volume(&d, 0) - 85.5).abs() < 1e-6);
        let loaded = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        assert!((volume(&loaded, 0) - 85.5).abs() < 1e-6);
        Ok(())
    }

    #[test]
    fn raised_lip_and_recessed_groove_share_the_same_live_path() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        plate(&mut d, -1.)?;
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        let path = d.add_sketch_line(k, [-2., 0., 0.], [2., 0., 0.])?;
        let refs = [(k, path)];
        let lip = Rim {
            height: "5 mm",
            width: "4 mm",
            shoulder: "0 mm",
            inside_angle: "0 deg",
            outside_angle: "0 deg",
            clearance: None,
            reverse: false,
        };
        assert!(d.add_lip(0, &[], lip).is_err());
        d.add_lip(0, &refs, lip)?;
        assert!((volume(&d, 0) - 60.8).abs() < 1e-6);
        d.undo()?;
        let key = d.add_lip(
            0,
            &refs,
            Rim {
                clearance: Some("0 mm"),
                ..lip
            },
        )?;
        assert!((volume(&d, 0) - 59.2).abs() < 1e-6);
        d.set_parameter_expression(d.entry_parameters(key)[5], "0.5 mm")?;
        let loaded = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        assert!((volume(&loaded, 0) - 58.9).abs() < 1e-6);
        Ok(())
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
