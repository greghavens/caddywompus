//! Plastic features authored on sketches. The geometry kernel consumes
//! evaluated model parameters each time the timeline is replayed.
use crate::design::Design;
use crate::design_geometry::HoleEntry;
use crate::error::{DesignError, DesignResult, api};
use crate::geometry::{DrillLocations, FeatureGeometry};
use crate::types::EntryKey;
pub use cw_features::boss::BossDraft;
use cw_features::{
    FeatureClass,
    boss::{BossFeature, BossFeatureInput, BossRibs, BossSide, HoleExtent},
};
use cw_math::{Point3, Vector3};

/// Authored references retained by the complete boss group.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BossSelection {
    /// Parting sketch.
    pub sketch: EntryKey,
    /// Ordered driving sketch points.
    pub points: Vec<usize>,
    /// Swap head and receiver.
    pub reverse: bool,
    /// Explicit participant selection, empty for automatic search.
    pub participants: Vec<crate::types::BodyKey>,
}

/// One side of a connection on a single participant, resolved during rebuild.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BossPart {
    /// Sketch owning the mating positions.
    pub sketch: EntryKey,
    /// Point entity ids on this participant.
    pub points: Vec<usize>,
    /// Receiving side of the connection.
    pub opposite: bool,
    /// Stock modified by this side.
    pub body: crate::types::BodyKey,
}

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

/// Shared settings for the two sides of a boss connection.
#[derive(Debug, Clone, Copy)]
pub struct BossConnection<'a> {
    /// Axial shift of the parting plane.
    pub offset: &'a str,
    /// Use the opposite sketch normal.
    pub reverse: bool,
    /// Head and receiving walls.
    pub sides: [Option<BossWall<'a>>; 2],
    /// Cylindrical recess before each conical seat. Without an explicit
    /// recess, the angle and diameters determine the shoulder depth.
    pub recesses: [Option<&'a str>; 2],
    /// Eligible solid indices, or all component stock when empty.
    pub participants: &'a [usize],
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
    /// Angular expressions for the outside wall, drilled pilot and major opening.
    pub draft: BossDraft<Option<&'a str>>,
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
            draft: BossDraft::default(),
            ribs: None,
        }
    }
    fn parameters(
        self,
        fields: &mut Vec<&'static str>,
        inputs: &mut Vec<&'a str>,
        side: usize,
        recess: Option<&'a str>,
    ) -> DesignResult<()> {
        const NAMES: [[&str; 17]; 2] = [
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
                "Boss1DraftAngle",
                "Boss1HoleDraftAngle",
                "Boss1SeatDraftAngle",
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
                "Boss2DraftAngle",
                "Boss2HoleDraftAngle",
                "Boss2SeatDraftAngle",
            ],
        ];
        let mut put = |i: usize, v: &'a str| {
            fields.push(NAMES[side][i]);
            inputs.push(v);
        };
        put(0, self.diameter);
        put(1, self.clearance);
        if let Some(v) = self.draft.shank {
            put(14, v);
        }
        if let Some(v) = self.draft.pilot
            && self.hole.is_some()
        {
            put(15, v);
        }
        if let Some(v) = self.draft.seat
            && !matches!(self.seat, HoleEntry::Simple)
        {
            put(16, v);
        }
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
                if let Some(depth) = recess {
                    put(6, depth);
                }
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
    side.draft = BossDraft {
        shank: get("DraftAngle").unwrap_or_default(),
        pilot: get("HoleDraftAngle").unwrap_or_default(),
        seat: get("SeatDraftAngle").unwrap_or_default(),
    };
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
            Some(angle) if get("SeatDepth").is_none() => {
                (major - side.hole_diameter?) / (2. * (angle / 2.).tan())
            }
            _ => get("SeatDepth")?,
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
    candidates: Option<&[usize]>,
) -> Option<Vec<BossFeature>> {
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
    let Some(slots) = candidates else {
        return input.add_to(stock).ok();
    };
    let mut selected = slots
        .iter()
        .map(|&i| stock.get(i).cloned())
        .collect::<Option<Vec<_>>>()?;
    let mut parts = input.add_to(&mut selected).ok()?;
    for part in &mut parts {
        part.participant = slots[part.participant];
    }
    for (i, result) in slots.iter().zip(selected) {
        stock[*i] = result;
    }
    Some(parts)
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
        self.add_boss_connection(
            owner,
            points,
            BossConnection {
                offset,
                reverse,
                sides,
                recesses: [None; 2],
                participants: &[],
            },
        )
    }

    /// Limit a boss connection to selected solid indices. An empty selection
    /// searches every solid in the current component.
    ///
    /// # Errors
    /// Repeated, missing or foreign bodies, invalid positions or dimensions.
    pub fn add_boss_connection(
        &mut self,
        owner: EntryKey,
        points: &[usize],
        connection: BossConnection<'_>,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let (roles, expressions, spec) = self.prepare_boss(owner, points, connection)?;
            self.add_feature_with_geometry(FeatureClass::Boss, &roles, &expressions, spec)
        })
    }

    /// Revise both sides as one edit, keeping the entry and matching parameters.
    ///
    /// # Errors
    /// Roll back immediately before the connection. Invalid points, stock and
    /// dimensions are rejected before the history changes.
    pub fn edit_boss(
        &mut self,
        key: EntryKey,
        owner: EntryKey,
        points: &[usize],
        connection: BossConnection<'_>,
    ) -> DesignResult<()> {
        api(|| {
            self.edit_gate(key)?;
            let entry = self.entry_index(key)?;
            if self
                .state
                .entries
                .get(self.state.marker)
                .is_none_or(|e| e.index != entry || e.component != self.state.active_component())
            {
                return Err(DesignError::bad_call(
                    "roll immediately before the active boss",
                ));
            }
            let (roles, expressions, spec) = self.prepare_boss(owner, points, connection)?;
            let dimensions = roles
                .into_iter()
                .zip(expressions)
                .map(|(role, expr)| (role.to_owned(), expr.to_owned()))
                .collect();
            self.commit(
                "edit boss",
                true,
                vec![crate::journal::Op::SetBoss {
                    entry,
                    spec,
                    dimensions,
                }],
            )
        })
    }

    fn prepare_boss<'a>(
        &self,
        owner: EntryKey,
        points: &[usize],
        connection: BossConnection<'a>,
    ) -> DesignResult<(Vec<&'static str>, Vec<&'a str>, FeatureGeometry)> {
        let BossConnection {
            offset,
            reverse,
            sides,
            participants,
            recesses,
        } = connection;
        let sketch = self.section_sketch(owner)?;
        let bodies = participants
            .iter()
            .map(|&i| self.plastic_target(i))
            .collect::<DesignResult<Vec<_>>>()?;
        if bodies
            .iter()
            .collect::<std::collections::BTreeSet<_>>()
            .len()
            != bodies.len()
        {
            return Err(DesignError::bad_call("duplicate boss body"));
        }
        let locations = self.plastic_points(sketch, points)?;
        if sides.iter().all(Option::is_none) {
            return Err(DesignError::bad_call("select at least one boss side"));
        }
        let mut roles = vec!["BossOffset"];
        let mut expressions = vec![offset];
        for (i, side) in sides.into_iter().enumerate() {
            if let Some(side) = side {
                side.parameters(&mut roles, &mut expressions, i, recesses[i])?;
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
        let candidates = (!bodies.is_empty()).then_some(bodies.as_slice());
        if bosses(&locations, reverse, &parameters, &mut stock, candidates)
            .is_none_or(|t| t.is_empty())
        {
            return Err(DesignError::bad_call(
                "boss dimensions or participants are invalid",
            ));
        }
        let spec = if bodies.is_empty() {
            FeatureGeometry::Boss {
                sketch,
                points: points.to_vec(),
                reverse,
            }
        } else {
            FeatureGeometry::SelectedBoss {
                sketch,
                points: points.to_vec(),
                reverse,
                bodies,
            }
        };
        Ok((roles, expressions, spec))
    }

    fn boss_stock(&self, id: u64) -> DesignResult<Vec<crate::types::BodyKey>> {
        let pos = self
            .state
            .entries
            .iter()
            .position(|e| e.index == id)
            .ok_or_else(|| DesignError::bad_call("missing boss"))?;
        let component = self.state.entries[pos].component;
        let stock = self.state.history_bodies_before(pos);
        let keys = stock
            .iter()
            .filter(|b| b.component == component)
            .map(|b| self.body_key(b.source, b.ordinal))
            .collect::<Vec<_>>();
        Ok(keys)
    }

    /// The original sketch positions, direction and explicit participants.
    ///
    /// # Errors
    /// Missing feature or participant.
    pub fn boss_selection(&self, key: EntryKey) -> DesignResult<BossSelection> {
        api(|| {
            let id = self.entry_index(key)?;
            let (sketch, points, reverse, slots) = match self.state.feature_geometry.get(&id) {
                Some(FeatureGeometry::Boss {
                    sketch,
                    points,
                    reverse,
                }) => (sketch, points, reverse, &[][..]),
                Some(FeatureGeometry::SelectedBoss {
                    sketch,
                    points,
                    reverse,
                    bodies,
                }) => (sketch, points, reverse, bodies.as_slice()),
                _ => return Err(DesignError::bad_call("expected a boss")),
            };
            let stock = self.boss_stock(id)?;
            let participants = slots
                .iter()
                .map(|&i| {
                    stock
                        .get(i)
                        .copied()
                        .ok_or_else(|| DesignError::bad_call("missing boss body"))
                })
                .collect::<DesignResult<_>>()?;
            Ok(BossSelection {
                sketch: self.state.entry_key(*sketch),
                points: points.clone(),
                reverse: *reverse,
                participants,
            })
        })
    }

    /// The sides of a boss connection grouped by their current mating bodies.
    ///
    /// # Errors
    /// Missing feature, input stock or sketch positions.
    pub fn boss_parts(&self, key: EntryKey) -> DesignResult<Vec<BossPart>> {
        api(|| {
            let id = self.entry_index(key)?;
            let Some(
                FeatureGeometry::Boss { sketch, points, .. }
                | FeatureGeometry::SelectedBoss { sketch, points, .. },
            ) = self.state.feature_geometry.get(&id)
            else {
                return Err(DesignError::bad_call("expected a boss"));
            };
            let keys = self.boss_stock(id)?;
            let mut parts: Vec<BossPart> = Vec::new();
            let replay = self.state.built_solids();
            for edit in replay.changes.get(&id).into_iter().flatten() {
                let crate::geometry::BodyChange::BossPoint(slot, opposite, index) = *edit else {
                    continue;
                };
                let body = *keys
                    .get(slot)
                    .ok_or_else(|| DesignError::bad_call("missing boss body"))?;
                let point = *points
                    .get(index)
                    .ok_or_else(|| DesignError::bad_call("missing boss position"))?;
                if let Some(part) = parts
                    .last_mut()
                    .filter(|p| p.body == body && p.opposite == opposite)
                {
                    part.points.push(point);
                } else {
                    parts.push(BossPart {
                        sketch: self.state.entry_key(*sketch),
                        points: vec![point],
                        opposite,
                        body,
                    });
                }
            }
            Ok(parts)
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
    fn plastic_points(&self, sketch: u64, points: &[usize]) -> DesignResult<DrillLocations> {
        if points.is_empty()
            || points
                .iter()
                .collect::<std::collections::BTreeSet<_>>()
                .len()
                != points.len()
        {
            return Err(DesignError::bad_call(
                "select distinct positions in one sketch",
            ));
        }
        let locations = self
            .state
            .drill_locations(sketch, points)
            .ok_or_else(|| DesignError::bad_call("missing sketch point"))?;
        Ok(locations)
    }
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

/// Beam, windowed clip, catch or a matching clearance cut.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum SnapStyle {
    /// Cantilever beam with a ramp and retaining face.
    Cantilever,
    /// Windowed beam.
    Clip,
    /// Hook with optional centre reinforcement.
    Catch,
    /// Receiver in a wall perpendicular to the beam.
    Across,
    /// Receiver in a wall parallel to the beam.
    Along,
}
impl SnapStyle {
    /// The parameter roles of this feature, in input order. Rotation is
    /// measured from sketch X about the selected pull axis.
    #[must_use]
    pub const fn roles(self) -> &'static [&'static str] {
        match self {
            Self::Cantilever => &[
                "SnapRotation",
                "BeamLength",
                "WallWidth",
                "TipWidth",
                "WallThickness",
                "TipThickness",
                "HookLength",
                "HookDepth",
                "HookTip",
                "RetentionAngle",
                "InsertionAngle",
            ],
            Self::Clip => &[
                "SnapRotation",
                "ClipLength",
                "ClipWidth",
                "WallThickness",
                "TopThickness",
                "WindowLength",
                "SideRail",
                "TopRail",
            ],
            Self::Catch => &[
                "SnapRotation",
                "CatchDepth",
                "CatchTip",
                "CatchAngle",
                "CatchWidth",
                "RibThickness",
            ],
            Self::Across => &[
                "SnapRotation",
                "GrooveLength",
                "GrooveWidth",
                "HookClearance",
                "RampSize",
                "RampAngle",
                "HookDepth",
            ],
            Self::Along => &[
                "SnapRotation",
                "BeamLength",
                "TipThickness",
                "HookLength",
                "HookDepth",
                "GrooveDepth",
                "GrooveWidth",
                "BackClearance",
                "LengthClearance",
            ],
        }
    }

    fn tool(
        self,
        frame: cw_features::snap_fit::SnapFrame,
        p: &[(String, f64)],
    ) -> Option<cw_brep::BRepBody> {
        use cw_features::snap_fit::{Beam, Catch, Clip, Hook, ParallelGroove, PerpendicularGroove};
        let get = |name: &str| p.iter().find(|(r, _)| r == name).map(|(_, v)| *v);
        match self {
            Self::Cantilever => {
                let beam = Beam {
                    length: get("BeamLength")?,
                    wall_width: get("WallWidth")?,
                    end_width: get("TipWidth")?,
                    wall_thickness: get("WallThickness")?,
                    end_thickness: get("TipThickness")?,
                };
                let hook = Hook {
                    length: get("HookLength")?,
                    undercut: get("HookDepth")?,
                    tip: get("HookTip")?,
                    retention_angle: get("RetentionAngle")?,
                    insertion_angle: get("InsertionAngle")?,
                };
                beam.tool(frame, hook)
            }
            Self::Clip => Clip {
                length: get("ClipLength")?,
                width: get("ClipWidth")?,
                wall_thickness: get("WallThickness")?,
                top_thickness: get("TopThickness")?,
                window_length: get("WindowLength")?,
                side_rail: get("SideRail")?,
                top_rail: get("TopRail")?,
            }
            .tool(frame),
            Self::Catch => {
                let rib = get("RibThickness")?;
                Catch {
                    depth: get("CatchDepth")?,
                    tip: get("CatchTip")?,
                    angle: get("CatchAngle")?,
                    width: get("CatchWidth")?,
                    rib_thickness: (rib != 0.).then_some(rib),
                }
                .tool(frame)
            }
            Self::Across => PerpendicularGroove {
                length: get("GrooveLength")?,
                width: get("GrooveWidth")?,
                hook_clearance: get("HookClearance")?,
                ramp_size: get("RampSize")?,
                ramp_angle: get("RampAngle")?,
            }
            .tool(frame, get("HookDepth")?),
            Self::Along => {
                let tip = get("TipThickness")?;
                let slot = ParallelGroove {
                    depth: get("GrooveDepth")?,
                    width: get("GrooveWidth")?,
                    back_clearance: get("BackClearance")?,
                    length_clearance: get("LengthClearance")?,
                };
                let beam = Beam {
                    length: get("BeamLength")?,
                    wall_width: slot.width,
                    end_width: slot.width,
                    wall_thickness: tip,
                    end_thickness: tip,
                };
                let hook = Hook {
                    length: get("HookLength")?,
                    undercut: get("HookDepth")?,
                    tip: 0.,
                    retention_angle: 0.,
                    insertion_angle: 0.,
                };
                slot.tool(frame, beam, hook)
            }
        }
        .ok()
    }
    pub(crate) fn form(
        self,
        stock: &cw_brep::BRepBody,
        sites: &DrillLocations,
        reverse: bool,
        parameters: &[(String, f64)],
    ) -> Option<cw_brep::BRepBody> {
        use cw_features::snap_fit::{SnapFrame, apply};
        let mut normal = Vector3::from(sites.normal);
        if reverse {
            normal = -normal;
        }
        let reference = Vector3::from(sites.x_axis);
        let (sin, cos) = parameters
            .iter()
            .find(|(r, _)| r == "SnapRotation")?
            .1
            .sin_cos();
        let hook = reference * cos + normal.cross(reference) * sin;
        let cut = matches!(self, Self::Along | Self::Across);
        let mut current = stock.clone();
        for p in &sites.centers {
            let frame = SnapFrame::new(Point3::from(*p), normal, hook).ok()?;
            let tool = self.tool(frame, parameters)?;
            current = apply(&current, &tool, cut).ok()?;
        }
        Some(current)
    }
}

impl Design {
    /// Place a group of snaps on a participant at live sketch points. Supply
    /// one dimensional expression for each entry of [`SnapStyle::roles`].
    ///
    /// # Errors
    /// Missing, repeated or invalid positions and tools that miss the stock.
    pub fn add_snap_fit(
        &mut self,
        target: usize,
        owner: EntryKey,
        points: &[usize],
        style: SnapStyle,
        reverse: bool,
        expressions: &[&str],
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let sketch = self.section_sketch(owner)?;
            let body = self.plastic_target(target)?;
            let roles = style.roles();
            if expressions.len() != roles.len() {
                return Err(DesignError::bad_call("incomplete snap fit dimensions"));
            }
            let locations = self.plastic_points(sketch, points)?;
            let params = self.plastic_values(roles, expressions)?;
            style
                .form(&self.solid_bodies()[target], &locations, reverse, &params)
                .ok_or_else(|| DesignError::bad_call("invalid snap fit or participant"))?;
            self.add_feature_with_geometry(
                FeatureClass::SnapFit,
                roles,
                expressions,
                FeatureGeometry::SnapFit {
                    body,
                    sketch,
                    points: points.to_owned(),
                    style,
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
    fn rotated_multiple_cantilevers_have_one_history_step_and_one_participant() -> DesignResult<()>
    {
        let mut d = Design::new_parametric();
        plate(&mut d, -1.)?;
        let sk = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        let a = d.add_sketch_point(sk, [-2., 0., 0.])?;
        let b = d.add_sketch_point(sk, [2., 0., 0.])?;
        let miss = d.add_sketch_point(sk, [8., 0., 0.])?;
        let dims = [
            "90 deg", "30 mm", "1 cm", "1 cm", "5 mm", "3 mm", "6 mm", "2 mm", "2 mm", "90 deg",
            "45 deg",
        ];
        let mark = d.timeline_count()?;
        for ids in [[a, miss], [a, a]] {
            assert!(
                d.add_snap_fit(0, sk, &ids, SnapStyle::Cantilever, false, &dims)
                    .is_err()
            );
        }
        assert_eq!(mark, d.timeline_count()?);
        let key = d.add_snap_fit(0, sk, &[a, b], SnapStyle::Cantilever, false, &dims)?;
        assert_eq!(d.feature_input_bodies(key)?, [d.solid_body_keys()[&0]]);
        assert!((volume(&d, 0) - 62.84).abs() < 1e-6);
        d.set_parameter_expression(d.entry_parameters(key)[1], "4 cm")?;
        let restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        assert!((volume(&restored, 0) - 63.64).abs() < 1e-6);
        d.undo()?;
        assert!((volume(&d, 0) - 62.84).abs() < 1e-6);
        d.undo()?;
        assert!((volume(&d, 0) - 60.).abs() < 1e-6);
        Ok(())
    }

    #[test]
    fn windows_catches_and_receivers_modify_only_the_selected_body() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        plate(&mut d, 4.)?;
        plate(&mut d, -1.)?;
        let sk = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        let p = d.add_sketch_point(sk, [0.; 3])?;
        for (style, values, increment) in [
            (
                SnapStyle::Clip,
                &[
                    "0 deg", "30 mm", "20 mm", "4 mm", "2 mm", "10 mm", "2.5 mm", "10 mm",
                ][..],
                1.35,
            ),
            (
                SnapStyle::Catch,
                &["0 deg", "5 mm", "1 mm", "45 deg", "10 mm", "1 mm"][..],
                0.2,
            ),
            (
                SnapStyle::Along,
                &[
                    "0 deg", "3 mm", "3 mm", "2 mm", "2 mm", "1 mm", "12 mm", "1 mm", "1 mm",
                ][..],
                -0.192,
            ),
            (
                SnapStyle::Across,
                &["0 deg", "5 mm", "1 cm", "1 mm", "0 mm", "0 deg", "4 mm"][..],
                -0.25,
            ),
        ] {
            d.add_snap_fit(
                1,
                sk,
                &[p],
                style,
                matches!(style, SnapStyle::Along | SnapStyle::Across),
                values,
            )?;
            assert!(
                (volume(&d, 1) - 60. - increment).abs() < 1e-6,
                "{style:?}: {}",
                volume(&d, 1)
            );
            assert!((volume(&d, 0) - 60.).abs() < 1e-6);
            d.undo()?;
        }
        Ok(())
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
        let outside = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(outside, [10., -2.], [14., 2.])?;
        assert!(d.add_rest(0, outside, 0, sizes).is_err());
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
    fn boss_revision_retains_the_entry_and_shared_dimensions() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        plate(&mut d, 2.)?;
        plate(&mut d, -3.)?;
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        let pt = d.add_sketch_point(sketch, [0.; 3])?;
        let wall = BossWall::solid("10 mm");
        let boss = d.add_boss(sketch, &[pt], "0 cm", false, [Some(wall), None])?;
        let diameter = d.entry_parameters(boss)[1];
        let changed = BossConnection {
            offset: "0 cm",
            reverse: true,
            participants: &[],
            sides: [
                Some(BossWall {
                    hole: Some("3 mm"),
                    ..BossWall::solid("12 mm")
                }),
                Some(wall),
            ],
            recesses: [None; 2],
        };
        assert!(d.edit_boss(boss, sketch, &[pt], changed).is_err());
        d.roll_to(boss, true)?;
        assert!(
            d.edit_boss(
                boss,
                sketch,
                &[pt],
                BossConnection {
                    offset: "5 cm",
                    ..changed
                }
            )
            .is_err()
        );
        d.edit_boss(boss, sketch, &[pt], changed)?;
        assert_eq!(d.entry_parameters(boss)[1], diameter);
        assert!((d.parameter_value(diameter)? - 1.2).abs() < 1e-9);
        d.move_to_end()?;
        assert_eq!(d.boss_parts(boss)?.len(), 2);
        let copy = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        for i in 0..2 {
            assert!((volume(&copy, i) - volume(&d, i)).abs() < 1e-6);
        }
        d.undo()?;
        d.undo()?;
        assert!(!d.boss_selection(boss)?.reverse);
        assert_eq!(d.entry_parameters(boss).len(), 3);
        assert!((d.parameter_value(diameter)? - 1.).abs() < 1e-9);
        d.redo()?;
        d.redo()?;
        assert_eq!(d.boss_parts(boss)?.len(), 2);
        Ok(())
    }

    #[test]
    fn boss_selection_replays_only_the_chosen_mating_body() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        plate(&mut d, 4.)?;
        plate(&mut d, 2.)?;
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        let a = d.add_sketch_point(sketch, [0.; 3])?;
        let b = d.add_sketch_point(sketch, [2., 0., 0.])?;
        let selection = BossConnection {
            sides: [Some(BossWall::solid("10 mm")), None],
            offset: "0 cm",
            reverse: false,
            recesses: [None; 2],
            participants: &[0],
        };
        assert!(
            d.add_boss_connection(
                sketch,
                &[a],
                BossConnection {
                    participants: &[0, 0],
                    ..selection
                }
            )
            .is_err()
        );
        let boss = d.add_boss_connection(sketch, &[a, b], selection)?;
        let keys = d.solid_body_keys();
        assert_eq!(d.feature_input_bodies(boss)?, [keys[&0]]);
        assert_eq!(
            d.boss_parts(boss)?,
            [BossPart {
                sketch,
                points: vec![a, b],
                opposite: false,
                body: keys[&0]
            }]
        );
        let copy = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        assert!((volume(&copy, 0) - 60. - 2. * std::f64::consts::PI).abs() < 1e-6);
        assert!((volume(&copy, 1) - 60.).abs() < 1e-6);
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
