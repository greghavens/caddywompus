//! The design members that place sketches, draw their curves, add extrudes, holes and
//! circular patterns with their geometry, and read the solid bodies the timeline builds.

use std::cell::RefCell;
use std::collections::BTreeMap;

use cw_brep::BRepBody;
use cw_features::FeatureClass;

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::geometry::{
    BlendEdge, BodyOperation, FeatureGeometry, LiveFeature, PrimitiveShape, SketchPlane,
    SketchProfile, SketchShapes, build_bodies, curve_shape, exceeds, profiles_of,
};
use crate::journal::Op;
use crate::sketch_geometry::SketchOp;
use crate::state::EntryData;
use crate::types::EntryKey;

/// A fixed world-space axis or the live line defining a revolve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RevolveAxisInput {
    /// A point in cm and a nonzero direction.
    Fixed([f64; 3], [f64; 3]),
    /// Owner sketch and curve creation index.
    Line(EntryKey, usize),
}

/// One reference for positioning a solid array or mirror.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PatternInput {
    /// An origin axis or construction plane in the feature component.
    Construction(crate::construction::ConstructionKey),
    /// A placed straight line as sketch and curve creation index.
    Line(EntryKey, usize),
}

/// One equal-distance chamfer or constant-radius fillet selection.
#[derive(Clone, Debug)]
pub struct EdgeGroup {
    /// Pairs of design solid position and edge position in the input solid.
    pub slots: Vec<(usize, usize)>,
    /// Length expression for this set.
    pub size: String,
    /// Follow tangent neighbours.
    pub tangent: bool,
}

/// Entrance of a sketch-positioned hole, with dimensions given as unit expressions.
#[derive(Clone, Copy, Debug, Default)]
pub enum HoleEntry<'a> {
    /// Plain bore.
    #[default]
    Simple,
    /// A conical seat for a flat head screw.
    Countersink {
        /// Diameter at the opening.
        diameter: &'a str,
        /// Included angle.
        angle: &'a str,
    },
    /// Flat-bottomed enlarged seat.
    Counterbore {
        /// Outside diameter.
        diameter: &'a str,
        /// Axial height of the enlargement.
        depth: &'a str,
    },
}

/// Dimensions of a group of holes in one sketch.
#[derive(Clone, Copy, Debug)]
pub struct SketchDrill<'a> {
    /// Shank diameter.
    pub diameter: &'a str,
    /// Depth before the point, or through all.
    pub depth: Option<&'a str>,
    /// Included tip angle.
    pub tip: &'a str,
    /// Drill along the sketch normal when true.
    pub reverse: bool,
    /// Entrance shape.
    pub entry: HoleEntry<'a>,
}

/// Built bodies of one design state: the design uid, the state revision, the bodies and
/// the component index each body belongs to.
#[derive(Clone)]
pub(crate) struct BuiltSolids {
    bodies: std::rc::Rc<Vec<BRepBody>>,
    owners: std::rc::Rc<Vec<u64>>,
    pub changes: std::rc::Rc<crate::geometry::BodyChanges>,
    sources: std::rc::Rc<BTreeMap<usize, (u64, u32)>>,
    /// The places of the bodies of each feature that has them recorded.
    places: std::rc::Rc<BTreeMap<u64, Vec<usize>>>,
}
type CachedBodies = (u64, u64, BuiltSolids);

thread_local! {
    /// The bodies last built.
    static BODIES: RefCell<Vec<CachedBodies>> = const { RefCell::new(Vec::new()) };
}

impl crate::state::State {
    pub(crate) fn drill_locations(
        &self,
        key: u64,
        ids: &[usize],
    ) -> Option<crate::geometry::DrillLocations> {
        if self.is_rolled_back(key) || self.entry(key)?.suppressed {
            return None;
        }
        let g = self.sketches.sketches.get(&key)?;
        let centers = ids
            .iter()
            .map(|&id| {
                let cw_sketch::SketchEntity::Point(p) = g.sketch.entity_by_id(id)? else {
                    return None;
                };
                let q = g.sketch.sketch_to_model_space(p.geometry());
                Some([q.x, q.y, q.z])
            })
            .collect::<Option<Vec<_>>>()?;
        let plane: SketchPlane = g.frame.into();
        Some(crate::geometry::DrillLocations {
            centers,
            normal: plane.normal(),
            x_axis: plane.x_axis,
        })
    }

    pub(crate) fn path_segments(
        &self,
        refs: &[(u64, usize)],
    ) -> Option<Vec<crate::geometry::PathSegment>> {
        refs.iter()
            .map(|&(k, i)| {
                if self.is_rolled_back(k) || self.entry(k)?.suppressed {
                    return None;
                }
                crate::geometry::path_segment(self.sketches.sketches.get(&k)?, i)
            })
            .collect()
    }
}

impl Design {
    /// Adds a sketch at the marker placed on a plane given by its frame (a planar face's
    /// plane): sketch X along the plane's X axis, sketch Y along its Y axis.
    ///
    /// # Errors
    /// Code 3 in a direct design or for an empty explicit name.
    pub fn add_sketch_on_frame(
        &mut self,
        name: Option<&str>,
        plane: SketchPlane,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            if name.is_some_and(str::is_empty) {
                return Err(DesignError::bad_call("a sketch name must not be empty"));
            }
            let sketch = self.state.next_index;
            self.commit(
                "create sketch",
                true,
                vec![
                    Op::AddSketch(name.map(str::to_owned)),
                    Op::Sketch(SketchOp::Place {
                        sketch,
                        plane_entry: None,
                        frame: plane.into(),
                        target: None,
                    }),
                ],
            )?;
            Ok(self.state.entry_key(sketch))
        })
    }

    /// `SketchLines.addTwoPointRectangle` with two opposite sketch-space corners: the four
    /// lines, bottom, right, top and left from the first corner, as one undo step (the
    /// product draws a rectangle as one sketch request). The creation index of the first
    /// line.
    ///
    /// # Errors
    /// Code 3 for a stale handle, a sketch without a plane or corners that make no area.
    pub fn add_sketch_two_point_rectangle(
        &mut self,
        sketch: EntryKey,
        a: [f64; 2],
        b: [f64; 2],
    ) -> DesignResult<usize> {
        api(|| {
            if !exceeds((b[0] - a[0]).abs(), 1e-9) || !exceeds((b[1] - a[1]).abs(), 1e-9) {
                return Err(DesignError::bad_call("the rectangle has no area"));
            }
            let c = [[a[0], a[1]], [b[0], a[1]], [b[0], b[1]], [a[0], b[1]]];
            self.closed_lines(sketch, &c, "create rectangle")
        })
    }

    /// Sketch lines and circles in sketch space, as one undo step: the creation index of
    /// the first.
    ///
    /// # Errors
    /// Code 3 for a stale handle, a sketch without a plane, no curves, a polyline, or
    /// curves the sketch refuses.
    pub fn add_sketch_curves(
        &mut self,
        sketch: EntryKey,
        curves: &[crate::geometry::SketchCurve],
    ) -> DesignResult<usize> {
        use crate::geometry::SketchCurve;
        api(|| {
            let index = self.entry_index(sketch)?;
            let first = self
                .state
                .sketches
                .sketches
                .get(&index)
                .ok_or_else(|| DesignError::bad_call("the sketch has no plane"))?
                .curves
                .len();
            if curves.is_empty() {
                return Err(DesignError::bad_call("no curves to add"));
            }
            let mut ops = Vec::with_capacity(curves.len());
            for c in curves {
                ops.push(Op::Sketch(match c {
                    SketchCurve::Line { start, end } => SketchOp::Line {
                        sketch: index,
                        start: [start[0], start[1], 0.0],
                        end: [end[0], end[1], 0.0],
                    },
                    SketchCurve::Circle { center, radius } => SketchOp::Circle {
                        sketch: index,
                        center: [center[0], center[1], 0.0],
                        radius: *radius,
                    },
                    SketchCurve::Polyline(_) => {
                        return Err(DesignError::bad_call("a polyline is not a sketch curve"));
                    }
                }));
            }
            self.commit("create curves", true, ops)?;
            Ok(first)
        })
    }

    /// A closed chain of sketch lines through sketch-space corners in order (a rectangle
    /// or polygon), as one undo step: the creation index of the first line.
    ///
    /// # Errors
    /// Code 3 for a stale handle, a sketch without a plane, fewer than three corners or
    /// two that coincide.
    pub fn add_sketch_closed_polyline(
        &mut self,
        sketch: EntryKey,
        corners: &[[f64; 2]],
    ) -> DesignResult<usize> {
        api(|| self.closed_lines(sketch, corners, "create polygon"))
    }

    fn closed_lines(
        &mut self,
        sketch: EntryKey,
        corners: &[[f64; 2]],
        label: &str,
    ) -> DesignResult<usize> {
        let index = self.entry_index(sketch)?;
        let first = self
            .state
            .sketches
            .sketches
            .get(&index)
            .ok_or_else(|| DesignError::bad_call("the sketch has no plane"))?
            .curves
            .len();
        let n = corners.len();
        if n < 3 {
            return Err(DesignError::bad_call("a closed chain needs three corners"));
        }
        for i in 0..n {
            let (s, e) = (corners[i], corners[(i + 1) % n]);
            if !exceeds((e[0] - s[0]).hypot(e[1] - s[1]), 1e-9) {
                return Err(DesignError::bad_call("two corners coincide"));
            }
        }
        let ops = vec![Op::Sketch(SketchOp::ClosedLines {
            sketch: index,
            corners: corners.to_vec(),
        })];
        self.commit(label, true, ops)?;
        Ok(first)
    }

    /// The plane, curve shapes and profile shapes of a placed sketch, in sketch space.
    ///
    /// # Errors
    /// Code 3 for a stale handle or a sketch without a plane.
    pub fn sketch_shapes(&self, sketch: EntryKey) -> DesignResult<SketchShapes> {
        api(|| {
            let index = self.entry_index(sketch)?;
            let g = self
                .state
                .sketches
                .sketches
                .get(&index)
                .ok_or_else(|| DesignError::bad_call("the sketch has no plane"))?;
            let curves = g
                .curves
                .iter()
                // A removed curve keeps its place as an empty polyline, so indexes stay
                // creation indexes.
                .map(|id| match g.sketch.entity_by_id(*id) {
                    Some(cw_sketch::SketchEntity::Curve(c)) => curve_shape(c.geometry()),
                    _ => crate::geometry::SketchCurve::Polyline(Vec::new()),
                })
                .collect();
            Ok(SketchShapes {
                plane: g.frame.into(),
                curves,
                profiles: profiles_of(&g.sketch),
            })
        })
    }

    /// Adds a simple hole at a point, drilled along a direction: one undo step.
    ///
    /// # Errors
    /// Code 3 for a zero direction or expressions that do not evaluate to lengths.
    pub fn add_hole(
        &mut self,
        point: [f64; 3],
        direction: [f64; 3],
        diameter: &str,
        depth: &str,
    ) -> DesignResult<EntryKey> {
        self.add_hole_on(None, point, direction, diameter, depth)
    }

    /// [`Self::add_hole`] on a face, given as its body in [`Self::solid_bodies`] and its
    /// place in that body, which the hole keeps.
    ///
    /// # Errors
    /// As [`Self::add_hole`].
    pub fn add_hole_on(
        &mut self,
        face: Option<(usize, usize)>,
        point: [f64; 3],
        direction: [f64; 3],
        diameter: &str,
        depth: &str,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            if !exceeds(direction.iter().map(|c| c * c).sum::<f64>(), 1e-24) {
                return Err(DesignError::bad_call("the hole direction has no length"));
            }
            self.add_feature_with_geometry(
                FeatureClass::Hole,
                &["HoleDepth", "HoleDiameter", "TipAngle"],
                &[depth, diameter, "118 deg"],
                FeatureGeometry::Hole {
                    point,
                    direction,
                    // A face of another component's body has no place here.
                    face: face.and_then(|(b, f)| Some((self.local_body(b).ok()?, f))),
                },
            )
        })
    }

    /// Drill a set of points from the same sketch as a single hole feature.
    /// Distances are in the document's length units, with an absent depth
    /// meaning through all. The default direction is opposite the sketch normal.
    ///
    /// # Errors
    /// Rejects missing stock, stale or repeated positions and invalid sizes.
    pub fn add_sketch_holes(
        &mut self,
        owner: EntryKey,
        points: &[usize],
        diameter: &str,
        depth: Option<&str>,
        tip: &str,
        reverse: bool,
    ) -> DesignResult<EntryKey> {
        self.add_drill_group(
            owner,
            points,
            SketchDrill {
                diameter,
                depth,
                tip,
                reverse,
                entry: HoleEntry::Simple,
            },
        )
    }

    /// A pattern of bores with one parameter set, one timeline step and optional seats.
    ///
    /// # Errors
    /// Rejects a stale sketch, an invalid cutter or a position that misses the stock.
    pub fn add_drill_group(
        &mut self,
        owner: EntryKey,
        points: &[usize],
        drill: SketchDrill<'_>,
    ) -> DesignResult<EntryKey> {
        let SketchDrill {
            diameter,
            depth,
            tip,
            reverse,
            entry,
        } = drill;
        api(|| {
            self.timeline_check()?;
            let sketch = self.section_sketch(owner)?;
            if points.is_empty()
                || points
                    .iter()
                    .collect::<std::collections::BTreeSet<_>>()
                    .len()
                    != points.len()
            {
                return Err(DesignError::bad_call(
                    "expected distinct points from this sketch",
                ));
            }
            let positions = self
                .state
                .drill_locations(sketch, points)
                .ok_or_else(|| DesignError::bad_call("missing hole centre"))?;
            let angle = self.evaluate_expression(tip, "rad")?;
            let width = self.evaluate_expression(diameter, "cm")?;
            let distance = depth
                .map(|expr| self.evaluate_expression(expr, "cm"))
                .transpose()?;
            if !exceeds(width, 1e-9)
                || !exceeds(angle, 1e-12)
                || angle > std::f64::consts::PI + 1e-12
                || distance.is_some_and(|t| !exceeds(t, 1e-9))
            {
                return Err(DesignError::bad_call("invalid hole dimensions"));
            }
            let mut roles = Vec::new();
            let mut values = Vec::new();
            if let Some(length) = depth {
                roles.push("HoleDepth");
                values.push(length);
            }
            roles.extend(["HoleDiameter", "TipAngle"]);
            values.extend([diameter, tip]);
            let seat = match entry {
                HoleEntry::Simple => None,
                HoleEntry::Countersink { diameter, angle } => {
                    let outer = self.evaluate_expression(diameter, "cm")?;
                    let included = self.evaluate_expression(angle, "rad")?;
                    let height = 0.5 * (outer - width) / (included * 0.5).tan();
                    if !exceeds(outer, width)
                        || !exceeds(included, 1e-12)
                        || included >= std::f64::consts::PI
                        || distance.is_some_and(|n| !exceeds(n, height))
                    {
                        return Err(DesignError::bad_call("invalid countersink dimensions"));
                    }
                    roles.extend(["CSDiameter", "CSAngle"]);
                    values.extend([diameter, angle]);
                    Some(crate::geometry::DrillSeat::Conical(outer, included))
                }
                HoleEntry::Counterbore { diameter, depth } => {
                    let outer = self.evaluate_expression(diameter, "cm")?;
                    let amount = self.evaluate_expression(depth, "cm")?;
                    if !exceeds(outer, width)
                        || !exceeds(amount, 1e-9)
                        || distance.is_some_and(|l| !exceeds(l, amount))
                    {
                        return Err(DesignError::bad_call("invalid counterbore dimensions"));
                    }
                    roles.extend(["CBDepth", "CBDiameter"]);
                    values.extend([depth, diameter]);
                    Some(crate::geometry::DrillSeat::Flat(outer, amount))
                }
            };
            let mut stock = self
                .solid_bodies()
                .iter()
                .zip(self.solid_body_components())
                .filter_map(|(b, c)| (c == self.active_component()).then_some(b))
                .cloned()
                .collect();
            if !positions.can_cut(&mut stock, reverse, width, distance, angle, seat) {
                return Err(DesignError::bad_call(
                    "a drill does not cut the selected component",
                ));
            }
            let geo = FeatureGeometry::SketchHoles {
                sketch,
                points: points.to_vec(),
                reverse,
                through: depth.is_none(),
            };
            self.add_feature_with_geometry(FeatureClass::Hole, &roles, &values, geo)
        })
    }

    /// Adds a box, cylinder, sphere or torus on a plane: `values` give its parameters in
    /// the order of [`PrimitiveShape::roles`]; one undo step.
    ///
    /// # Errors
    /// Code 3 in a direct design, for a count of values that does not match the roles,
    /// or for an expression that does not evaluate.
    pub fn add_primitive(
        &mut self,
        shape: PrimitiveShape,
        plane: SketchPlane,
        values: &[&str],
        operation: i32,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let roles = shape.roles();
            if values.len() != roles.len() {
                return Err(DesignError::bad_call(
                    "one expression is needed for each parameter",
                ));
            }
            let class = match shape {
                PrimitiveShape::Box => FeatureClass::Box,
                PrimitiveShape::Cylinder => FeatureClass::Cylinder,
                PrimitiveShape::Sphere => FeatureClass::Sphere,
                PrimitiveShape::Torus => FeatureClass::Torus,
            };
            self.add_feature_with_geometry(
                class,
                roles,
                values,
                FeatureGeometry::Primitive {
                    shape,
                    plane,
                    operation: BodyOperation::from_api(operation),
                },
            )
        })
    }

    /// Adds a constant-radius fillet (`chamfer` false, `size` the radius) or an
    /// equal-distance chamfer (`size` the distance) of straight edges between planar
    /// faces, as one edge set: one undo step. `tokens` name the edges for the blend's
    /// definition.
    ///
    /// # Errors
    /// Code 3 in a direct design, for no edges, or for a size that does not evaluate.
    pub fn add_edge_blend(
        &mut self,
        chamfer: bool,
        edges: Vec<BlendEdge>,
        tokens: Vec<String>,
        size: &str,
    ) -> DesignResult<EntryKey> {
        use crate::blends::{
            BlendDef, BlendOp, ChamferDef, ChamferEdgeSetDef, FilletBody, FilletDef,
            FilletEdgeSetDef, FilletEdgeSetKind,
        };
        api(|| {
            self.timeline_check()?;
            if edges.is_empty() {
                return Err(DesignError::bad_call("a blend needs edges"));
            }
            let (class, roles, expressions, def) = if chamfer {
                (
                    FeatureClass::Chamfer,
                    vec!["Distance"],
                    vec![size.to_owned()],
                    BlendDef::Chamfer(ChamferDef {
                        edge_sets: vec![ChamferEdgeSetDef {
                            edges: tokens,
                            is_tangent_chain: true,
                        }],
                    }),
                )
            } else {
                (
                    FeatureClass::Fillet,
                    vec!["TangencyWeight", "Radius"],
                    vec!["1".to_owned(), size.to_owned()],
                    BlendDef::Fillet(FilletDef {
                        is_rolling_ball_corner: true,
                        body: FilletBody::EdgeSets(vec![FilletEdgeSetDef {
                            kind: FilletEdgeSetKind::ConstantRadius,
                            edges: tokens,
                            is_tangent_chain: true,
                            continuity: 1,
                            is_flipped: false,
                            mid_count: 0,
                        }]),
                    }),
                )
            };
            let feature = self.state.next_index;
            self.commit(
                &format!("create {}", class.default_name()),
                true,
                vec![
                    Op::AddFeature {
                        class: class.index(),
                        roles: roles.iter().map(|r| (*r).to_owned()).collect(),
                        expressions,
                    },
                    Op::Blend(BlendOp::Define { feature, def }),
                    Op::AttachGeometry(FeatureGeometry::EdgeBlend { chamfer, edges }),
                ],
            )?;
            Ok(self.state.entry_key(feature))
        })
    }

    /// Round or bevel selected edges across solids in one undo step.
    ///
    /// # Errors
    /// Missing, repeated or unsupported edges, invalid sizes, or a failed cut.
    pub fn blend_solid_edges(
        &mut self,
        groups: &[EdgeGroup],
        chamfer: bool,
        rolling: bool,
    ) -> DesignResult<EntryKey> {
        use crate::blends::{
            BlendDef, BlendOp, ChamferDef, ChamferEdgeSetDef, FilletBody, FilletDef,
            FilletEdgeSetDef, FilletEdgeSetKind,
        };
        api(|| {
            self.timeline_check()?;
            let solids = self.solid_bodies();
            let owners = self.solid_body_components();
            let owned: Vec<_> = solids
                .iter()
                .zip(&owners)
                .filter(|(_, owner)| **owner == self.active_component())
                .map(|(b, _)| b.clone())
                .collect();
            let mut slots = std::collections::BTreeSet::new();
            let mut groups_in = Vec::new();
            let mut sizes = Vec::new();
            let mut expressions = Vec::new();
            let mut bevels = Vec::new();
            let mut rounds = Vec::new();
            for group in groups {
                if group.slots.is_empty() || group.slots.iter().any(|i| !slots.insert(*i)) {
                    return Err(DesignError::bad_call("select distinct edges"));
                }
                let mut which = Vec::new();
                for &(body, edge) in &group.slots {
                    which.push((self.local_body(body)?, edge));
                }
                groups_in.push(which);
                sizes.push(self.evaluate_expression(&group.size, "cm")?);
                let edges = group
                    .slots
                    .iter()
                    .map(|(body, slot)| format!("edge:{body}:{slot}"))
                    .collect();
                if chamfer {
                    bevels.push(ChamferEdgeSetDef {
                        edges,
                        is_tangent_chain: group.tangent,
                    });
                } else {
                    expressions.push("1".to_owned());
                    rounds.push(FilletEdgeSetDef {
                        kind: FilletEdgeSetKind::ConstantRadius,
                        edges,
                        is_tangent_chain: group.tangent,
                        continuity: 1,
                        is_flipped: false,
                        mid_count: 0,
                    });
                }
                expressions.push(group.size.clone());
            }
            if crate::geometry::stage_blends(&owned, &groups_in, &sizes, chamfer).is_none() {
                return Err(DesignError::bad_call(
                    "the selection cannot be blended at that size",
                ));
            }
            let (class, definition, roles) = if chamfer {
                (
                    FeatureClass::Chamfer,
                    BlendDef::Chamfer(ChamferDef { edge_sets: bevels }),
                    vec!["Distance"; groups.len()],
                )
            } else {
                let def = FilletDef {
                    is_rolling_ball_corner: rolling,
                    body: FilletBody::EdgeSets(rounds),
                };
                let roles = def.roles();
                (FeatureClass::Fillet, BlendDef::Fillet(def), roles)
            };
            let feature = self.state.next_index;
            self.commit(
                &format!("create {}", class.default_name()),
                true,
                vec![
                    Op::AddFeature {
                        class: class.index(),
                        roles: roles.into_iter().map(str::to_owned).collect(),
                        expressions,
                    },
                    Op::Blend(BlendOp::Define {
                        feature,
                        def: definition,
                    }),
                    Op::AttachGeometry(FeatureGeometry::SolidBlend {
                        groups: groups_in,
                        chamfer,
                    }),
                ],
            )?;
            Ok(self.state.entry_key(feature))
        })
    }

    /// Shell a solid from selected opening faces. An empty selection leaves a closed shell.
    ///
    /// # Errors
    /// Foreign or missing body or face, invalid lengths, or a failed offset.
    pub fn shell_solid_faces(
        &mut self,
        body: usize,
        openings: &[usize],
        inside: &str,
        outside: &str,
        chain: bool,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let local = self.local_body(body)?;
            let a = self.evaluate_expression(inside, "cm")?;
            let b = self.evaluate_expression(outside, "cm")?;
            if openings
                .iter()
                .collect::<std::collections::BTreeSet<_>>()
                .len()
                != openings.len()
                || crate::feature_bridge::shell_slots(
                    &self.solid_bodies()[body],
                    openings,
                    a,
                    b,
                    chain,
                )
                .is_none()
            {
                return Err(DesignError::bad_call(
                    "these faces cannot be offset by the selected thickness",
                ));
            }
            self.add_feature_with_geometry(
                FeatureClass::Shell,
                &["InsideThickness", "OutsideThickness"],
                &[inside, outside],
                FeatureGeometry::SolidShell {
                    body: local,
                    openings: openings.to_vec(),
                    chain,
                },
            )
        })
    }

    /// Resolve a sketch line or construction entity in the active component
    /// to a persistent pattern input.
    ///
    /// # Errors
    /// Foreign, invalid, or unresolved entity.
    pub fn pattern_guide(
        &self,
        source: PatternInput,
    ) -> DesignResult<crate::geometry::PatternGuide> {
        use crate::geometry::PatternGuide;
        api(|| match source {
            PatternInput::Line(sketch, i) => {
                self.sketch_line_axis(sketch, i)?;
                Ok(PatternGuide::Line(self.section_sketch(sketch)?, i))
            }
            PatternInput::Construction(key) => {
                if key.is_proxy() || self.construction_component(&key)? != self.active_component() {
                    return Err(DesignError::bad_call(
                        "expected construction geometry of this component",
                    ));
                }
                Ok(PatternGuide::Construction(key.target))
            }
        })
    }

    /// Read a pattern's driving entity in the current design session: `None` for a
    /// direction that is not linked to one.
    ///
    /// # Errors
    /// A stale feature or a missing sketch or construction entity.
    pub fn pattern_input(&self, key: EntryKey, i: usize) -> DesignResult<Option<PatternInput>> {
        use crate::construction::ConstructionKind;
        use crate::geometry::{BodyPattern, PatternGuide};
        api(|| {
            let entry = self.entry_index(key)?;
            let Some(FeatureGeometry::BodyPattern { guides, layout, .. }) =
                self.state.feature_geometry.get(&entry)
            else {
                return Ok(None);
            };
            let Some(guide) = guides.get(i) else {
                return Ok(None);
            };
            Ok(Some(match guide {
                PatternGuide::Own => return Ok(None),
                PatternGuide::Construction(target) => {
                    let kind = if matches!(layout, BodyPattern::Reflection { .. }) {
                        ConstructionKind::Plane
                    } else {
                        ConstructionKind::Axis
                    };
                    PatternInput::Construction(self.construction_key(kind, *target))
                }
                PatternGuide::Line(sketch, line) => {
                    PatternInput::Line(self.state.entry_key(*sketch), *line)
                }
            }))
        })
    }

    /// Make a pattern of finished solids using one timeline operation. Circular
    /// arguments are quantity and angle. Rectangular arguments are the two
    /// quantities followed by the two distances. A mirror needs no expressions.
    ///
    /// # Errors
    /// Missing bodies, invalid expressions, singular directions, invalid element ids
    /// or an array that exceeds the solid replay limit.
    pub fn pattern_bodies(
        &mut self,
        selected: &[usize],
        layout: crate::geometry::BodyPattern,
        expressions: &[&str],
        suppressed: &[usize],
    ) -> DesignResult<EntryKey> {
        self.pattern_bodies_with_guides(selected, layout, expressions, suppressed, &[])
    }

    /// Add a solid pattern with associative sketch or construction directions.
    ///
    /// # Errors
    /// As for [`Self::pattern_bodies`], or an invalid guide for this pattern.
    pub fn pattern_bodies_with_guides(
        &mut self,
        selected: &[usize],
        layout: crate::geometry::BodyPattern,
        expressions: &[&str],
        suppressed: &[usize],
        guides: &[Option<PatternInput>],
    ) -> DesignResult<EntryKey> {
        use crate::geometry::BodyPattern;
        api(|| {
            self.timeline_check()?;
            let bodies = self.local_bodies(selected)?;
            if bodies
                .iter()
                .collect::<std::collections::BTreeSet<_>>()
                .len()
                != bodies.len()
            {
                return Err(DesignError::bad_call(
                    "select distinct bodies of the active component",
                ));
            }
            let (class, roles, units): (_, &[&str], &[&str]) = match &layout {
                BodyPattern::Circular { .. } => (
                    FeatureClass::CircularPattern,
                    &["countU", "TotalAngle"],
                    &["", "rad"],
                ),
                BodyPattern::Rectangular { .. } => (
                    FeatureClass::RectangularPattern,
                    &["countU", "CountV", "uSpaceDistance", "vSpaceDistance"],
                    &["", "", "cm", "cm"],
                ),
                BodyPattern::Reflection { .. } => (FeatureClass::Mirror, &[], &[]),
            };
            if roles.len() != expressions.len() {
                return Err(DesignError::bad_call("wrong number of pattern parameters"));
            }
            let parameters = roles
                .iter()
                .zip(expressions)
                .zip(units)
                .map(|((&role, expr), unit)| {
                    Ok((role.to_string(), self.evaluate_expression(expr, unit)?))
                })
                .collect::<DesignResult<Vec<_>>>()?;
            let linked = guides
                .iter()
                .rposition(Option::is_some)
                .map_or(0, |i| i + 1);
            let guides = guides[..linked]
                .iter()
                .cloned()
                .map(|input| match input {
                    Some(input) => self.pattern_guide(input),
                    None => Ok(crate::geometry::PatternGuide::Own),
                })
                .collect::<DesignResult<Vec<_>>>()?;
            let layout = self
                .state
                .pattern_layout(&layout, &guides)
                .ok_or_else(|| DesignError::bad_call("invalid pattern guide"))?;
            let placements = layout
                .placements(&parameters)
                .ok_or_else(|| DesignError::bad_call("invalid pattern dimensions"))?;
            if placements.len() < 2
                || placements.len().saturating_mul(bodies.len()) > 10000
                || suppressed.iter().any(|&i| i == 0 || i >= placements.len())
                || placements
                    .iter()
                    .any(|m| m.as_array().iter().any(|v| !v.is_finite()))
            {
                return Err(DesignError::bad_call("invalid pattern selection or size"));
            }
            let mut suppressed = suppressed.to_vec();
            suppressed.sort_unstable();
            suppressed.dedup();
            self.add_feature_with_geometry(
                class,
                roles,
                expressions,
                FeatureGeometry::BodyPattern {
                    bodies,
                    layout,
                    guides,
                    suppressed,
                },
            )
        })
    }

    /// The placement of every element including the seed and suppressed copies.
    ///
    /// # Errors
    /// Invalid entry, instance count, or direction.
    pub fn body_pattern_matrices(&self, feature: EntryKey) -> DesignResult<Vec<cw_math::Matrix4>> {
        api(|| {
            let id = self.entry_index(feature)?;
            let Some(FeatureGeometry::BodyPattern { layout, guides, .. }) =
                self.state.feature_geometry.get(&id)
            else {
                return Err(DesignError::bad_call("expected a body pattern"));
            };
            self.state
                .pattern_layout(layout, guides)
                .and_then(|layout| layout.placements(&self.state.entry_parameters(id)))
                .ok_or_else(|| DesignError::bad_call("invalid pattern dimensions"))
        })
    }

    /// Replace the disabled copies in one undo step, preserving other instances.
    ///
    /// # Errors
    /// A suppressed seed, an out-of-range id or a non-pattern feature.
    pub fn suppress_pattern_elements(
        &mut self,
        feature: EntryKey,
        ids: &[usize],
    ) -> DesignResult<bool> {
        api(|| {
            self.timeline_check()?;
            let entry = self.entry_index(feature)?;
            let count = self.body_pattern_matrices(feature)?.len();
            if ids.iter().any(|i| *i == 0 || *i >= count) {
                return Err(DesignError::bad_call("invalid pattern element"));
            }
            let mut elements = ids.to_vec();
            elements.sort_unstable();
            elements.dedup();
            if let Some(FeatureGeometry::BodyPattern { suppressed, .. }) =
                self.state.feature_geometry.get(&entry)
                && suppressed != &elements
            {
                self.commit(
                    "suppress pattern elements",
                    true,
                    vec![Op::SuppressPatternElements { entry, elements }],
                )?;
            }
            Ok(true)
        })
    }

    /// Adds a circular pattern of feature entries around an axis: one undo step.
    ///
    /// # Errors
    /// Code 3 for no features, a stale or non-feature entry, a zero axis, or expressions
    /// that do not evaluate.
    pub fn add_circular_pattern(
        &mut self,
        features: &[EntryKey],
        origin: [f64; 3],
        axis: [f64; 3],
        quantity: &str,
        angle: &str,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            if features.is_empty() {
                return Err(DesignError::bad_call("a pattern needs features"));
            }
            if !exceeds(axis.iter().map(|c| c * c).sum::<f64>(), 1e-24) {
                return Err(DesignError::bad_call("the pattern axis has no length"));
            }
            let mut indexes = Vec::with_capacity(features.len());
            for key in features {
                let index = self.entry_index(*key)?;
                if !matches!(
                    self.state.entry(index).map(|e| &e.data),
                    Some(EntryData::Feature { .. })
                ) {
                    return Err(DesignError::bad_call("the entry is not a feature"));
                }
                indexes.push(index);
            }
            self.add_feature_with_geometry(
                FeatureClass::CircularPattern,
                &["countU", "TotalAngle"],
                &[quantity, angle],
                FeatureGeometry::CircularPattern {
                    features: indexes,
                    origin,
                    axis,
                },
            )
        })
    }

    /// Adds a split of a body (by its index in [`Self::solid_bodies`]) by a plane: one
    /// undo step.
    ///
    /// # Errors
    /// Code 3 in a direct design, for an invalid selection or a plane missing the solid.
    pub fn add_split_body(
        &mut self,
        body: usize,
        origin: [f64; 3],
        normal: [f64; 3],
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let local = self.split_slots(&[body], origin, normal)?[0];
            self.add_feature_with_geometry(
                FeatureClass::SplitBody,
                &[],
                &[],
                FeatureGeometry::SplitBody {
                    body: local,
                    origin,
                    normal,
                },
            )
        })
    }

    fn split_slots(
        &self,
        selected: &[usize],
        origin: [f64; 3],
        normal: [f64; 3],
    ) -> DesignResult<Vec<usize>> {
        let slots = self.local_bodies(selected)?;
        let bodies = self.solid_bodies();
        if !origin.iter().chain(&normal).all(|x| x.is_finite())
            || !exceeds(normal.iter().map(|c| c * c).sum::<f64>(), 1e-24)
        {
            return Err(DesignError::bad_call(
                "invalid component or splitting plane",
            ));
        }
        let mut seen = std::collections::BTreeSet::new();
        for &index in selected {
            if !seen.insert(index)
                || crate::geometry::split_parts(&bodies[index], origin, normal).is_none()
            {
                return Err(DesignError::bad_call(
                    "the plane must divide each selected body",
                ));
            }
        }
        Ok(slots)
    }

    /// Split selected solids in one timeline step with a live construction plane.
    ///
    /// # Errors
    /// Invalid selections, a foreign plane or a plane missing a selected solid.
    pub fn split_with_plane(
        &mut self,
        selected: &[usize],
        plane: &crate::construction::ConstructionKey,
        extend: bool,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let frame = self.construction_plane_geometry(plane)?;
            if plane.is_proxy() || self.construction_component(plane)? != self.active_component() {
                return Err(DesignError::bad_call(
                    "the plane must belong to the active component",
                ));
            }
            let origin = frame.origin;
            let normal = frame.normal();
            let bodies = self.split_slots(selected, origin, normal)?;
            self.add_feature_with_geometry(
                FeatureClass::SplitBody,
                &[],
                &[],
                FeatureGeometry::PlaneSplit {
                    bodies,
                    plane: plane.target,
                    extend,
                    origin,
                    normal,
                },
            )
        })
    }

    /// The construction plane and extension setting of a plane split.
    ///
    /// # Errors
    /// Invalid feature or unavailable plane.
    pub fn split_plane(
        &self,
        feature: EntryKey,
    ) -> DesignResult<(crate::construction::ConstructionKey, bool)> {
        api(|| {
            let index = self.entry_index(feature)?;
            let Some(FeatureGeometry::PlaneSplit { plane, extend, .. }) =
                self.state.feature_geometry.get(&index)
            else {
                return Err(DesignError::bad_call("expected a construction plane split"));
            };
            let key = self.construction_key(crate::construction::ConstructionKind::Plane, *plane);
            self.construction_plane_geometry(&key)?;
            Ok((key, *extend))
        })
    }

    pub(crate) fn section_sketch(&self, key: EntryKey) -> DesignResult<u64> {
        let index = self.entry_index(key)?;
        if self.state.is_rolled_back(index)
            || self
                .state
                .entry(index)
                .is_none_or(|e| e.suppressed || e.component != self.state.active_component())
            || !self.state.sketches.sketches.contains_key(&index)
        {
            return Err(DesignError::bad_call("the sketch is unavailable"));
        }
        Ok(index)
    }

    /// Collect a chain from one sketch curve. Extend each end while
    /// exactly one other non-construction segment meets it. At a branch
    /// the selected path stops so another branch can be chosen explicitly.
    ///
    /// # Errors
    /// Rejects an unavailable, deleted or unsupported starting curve.
    pub fn sketch_path(
        &self,
        sketch: EntryKey,
        seed: usize,
        chain: bool,
    ) -> DesignResult<Vec<usize>> {
        api(|| {
            let key = self.section_sketch(sketch)?;
            let g = &self.state.sketches.sketches[&key];
            let mut candidates = std::collections::BTreeMap::new();
            for (_, i, _, construction) in self.sketch_curves(sketch)? {
                if (i == seed || chain && !construction)
                    && let Some(seg) = crate::geometry::path_segment(g, i)
                {
                    candidates.insert(i, seg.endpoints());
                }
            }
            let (mut head, mut tail) = candidates
                .remove(&seed)
                .ok_or_else(|| DesignError::bad_call("invalid path seed"))?;
            let mut path = std::collections::VecDeque::from([seed]);
            for front in [false, true] {
                while (head - tail).length() > 1e-6 {
                    let p = if front { head } else { tail };
                    let mut next = candidates.iter().filter_map(|(&id, &(a, b))| {
                        if (p - a).length() < 1e-6 {
                            Some((id, b))
                        } else if (p - b).length() < 1e-6 {
                            Some((id, a))
                        } else {
                            None
                        }
                    });
                    let Some((id, new_end)) = next.next() else {
                        break;
                    };
                    if next.next().is_some() {
                        break;
                    }
                    candidates.remove(&id);
                    if front {
                        head = new_end;
                        path.push_front(id);
                    } else {
                        tail = new_end;
                        path.push_back(id);
                    }
                }
            }
            Ok(path.into())
        })
    }

    fn add_path_solid(
        &mut self,
        path: &[(EntryKey, usize)],
        section: crate::geometry::PathSection,
        operation: BodyOperation,
        params: &[(&str, &str, &str)],
    ) -> DesignResult<EntryKey> {
        use crate::geometry::PathSection;
        let refs = path
            .iter()
            .map(|&(k, i)| Ok((self.section_sketch(k)?, i)))
            .collect::<DesignResult<Vec<_>>>()?;
        if refs.is_empty()
            || refs.iter().collect::<std::collections::BTreeSet<_>>().len() != refs.len()
        {
            return Err(DesignError::bad_call(
                "the path needs distinct sketch curves",
            ));
        }
        let segments = self
            .state
            .path_segments(&refs)
            .ok_or_else(|| DesignError::bad_call("invalid path curve"))?;
        let (class, region) = match section {
            PathSection::Profile(k, i) => {
                let g = self
                    .state
                    .sketches
                    .sketches
                    .get(&k)
                    .ok_or_else(|| DesignError::bad_call("missing profile sketch"))?;
                let profile = profiles_of(&g.sketch)
                    .into_iter()
                    .nth(i)
                    .ok_or_else(|| DesignError::bad_call("missing sweep profile"))?;
                (FeatureClass::Sweep, Some((g.frame.into(), profile)))
            }
            PathSection::Pipe(..) => (FeatureClass::Pipe, None),
        };
        let values = params
            .iter()
            .map(|&(name, text, unit)| Ok((name.to_owned(), self.evaluate_expression(text, unit)?)))
            .collect::<DesignResult<Vec<_>>>()?;
        crate::feature_bridge::path_body(&segments, &section, region.as_ref(), &values)
            .ok_or_else(|| DesignError::bad_call("the section cannot follow this path"))?;
        self.add_feature_with_geometry(
            class,
            &params.iter().map(|p| p.0).collect::<Vec<_>>(),
            &params.iter().map(|p| p.1).collect::<Vec<_>>(),
            FeatureGeometry::AlongPath {
                path: refs,
                section,
                operation,
            },
        )
    }

    /// Sweep a sketch region along an ordered chain of sketch curve creation
    /// indexes. Taper and twist are angle expressions.
    ///
    /// # Errors
    /// Rejects unavailable inputs, invalid angles and paths that cannot carry the section.
    pub fn add_sweep(
        &mut self,
        profile: (EntryKey, usize),
        path: &[(EntryKey, usize)],
        taper: &str,
        twist: &str,
        operation: BodyOperation,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let key = self.section_sketch(profile.0)?;
            self.add_path_solid(
                path,
                crate::geometry::PathSection::Profile(key, profile.1),
                operation,
                &[("TwistAngle", twist, "rad"), ("TaperAngle", taper, "rad")],
            )
        })
    }

    /// Make a pipe along a chain of sketch curve creation indexes. Size and
    /// optional wall thickness are length expressions.
    ///
    /// # Errors
    /// Rejects unavailable curves, invalid dimensions and unbuildable pipes.
    pub fn add_pipe(
        &mut self,
        path: &[(EntryKey, usize)],
        section: crate::geometry::PipeSection,
        size: &str,
        wall: Option<&str>,
        operation: BodyOperation,
    ) -> DesignResult<EntryKey> {
        self.add_pipe_with_extents(path, section, size, wall, ["1", "0"], operation)
    }

    /// Make a pipe trimmed by dimensionless fractions of the chain length.
    /// The reverse extent starts at a closed chain's seam.
    ///
    /// # Errors
    /// Rejects bad paths, extents and section dimensions before the timeline edit.
    pub fn add_pipe_with_extents(
        &mut self,
        path: &[(EntryKey, usize)],
        section: crate::geometry::PipeSection,
        size: &str,
        wall: Option<&str>,
        distances: [&str; 2],
        operation: BodyOperation,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let mut params = vec![
                ("SectionSize", size, "cm"),
                ("DistanceOne", distances[0], ""),
                ("DistanceTwo", distances[1], ""),
            ];
            if let Some(t) = wall {
                params.push(("SectionThickness", t, "cm"));
            }
            self.add_path_solid(
                path,
                crate::geometry::PathSection::Pipe(section, wall.is_some()),
                operation,
                &params,
            )
        })
    }

    /// Loft through the selected sketch profiles in order, as a single undo step.
    ///
    /// # Errors
    /// Rejects unavailable sections and combinations that cannot form a solid.
    pub fn add_loft(
        &mut self,
        sections: &[(EntryKey, usize)],
        operation: BodyOperation,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let mut refs = Vec::with_capacity(sections.len());
            let mut profiles = Vec::with_capacity(sections.len());
            for &(key, profile) in sections {
                let index = self.section_sketch(key)?;
                let sketch = self
                    .state
                    .sketches
                    .sketches
                    .get(&index)
                    .ok_or_else(|| DesignError::bad_call("the sketch has no plane"))?;
                let region = profiles_of(&sketch.sketch)
                    .into_iter()
                    .nth(profile)
                    .ok_or_else(|| DesignError::bad_call("the profile does not exist"))?;
                profiles.push((sketch.frame.into(), region));
                refs.push((index, profile));
            }
            crate::feature_bridge::loft_body(&profiles)
                .ok_or_else(|| DesignError::bad_call("the loft sections cannot form a solid"))?;
            self.add_feature_with_geometry(
                FeatureClass::Loft,
                &[],
                &[],
                FeatureGeometry::Loft {
                    sections: refs,
                    operation,
                },
            )
        })
    }

    /// Resolve the current origin and direction of a straight sketch line in model space.
    ///
    /// # Errors
    /// Rejects a missing line, a rolled back sketch or a degenerate direction.
    pub fn sketch_line_axis(
        &self,
        key: EntryKey,
        index: usize,
    ) -> DesignResult<([f64; 3], [f64; 3])> {
        api(|| {
            let reference = (self.section_sketch(key)?, index);
            self.state
                .path_segments(&[reference])
                .and_then(|list| list.first()?.line_axis())
                .ok_or_else(|| DesignError::bad_call("expected a straight sketch line"))
        })
    }

    /// Adds a revolve of a sketch profile about an axis by an angle: one undo step.
    ///
    /// # Errors
    /// Code 3 for a stale sketch, an unknown profile, a zero axis or an angle that does
    /// not evaluate.
    pub fn add_revolve(
        &mut self,
        sketch: EntryKey,
        profile: usize,
        origin: [f64; 3],
        axis: [f64; 3],
        angle: &str,
        operation: BodyOperation,
    ) -> DesignResult<EntryKey> {
        self.add_revolve_about(
            sketch,
            profile,
            RevolveAxisInput::Fixed(origin, axis),
            angle,
            None,
            operation,
        )
    }

    /// Revolve a profile through a forward angle and optionally an opposing angle.
    ///
    /// # Errors
    /// Rejects a stale profile, an invalid axis or an extent that cannot form a solid.
    pub fn add_revolve_about(
        &mut self,
        sketch: EntryKey,
        profile: usize,
        reference: RevolveAxisInput,
        angle: &str,
        against: Option<&str>,
        operation: BodyOperation,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let index = self.section_sketch(sketch)?;
            let (origin, axis, line) = match reference {
                RevolveAxisInput::Fixed(origin, axis) => (origin, axis, None),
                RevolveAxisInput::Line(key, i) => {
                    let id = (self.entry_index(key)?, i);
                    let (start, direction) = self.sketch_line_axis(key, i)?;
                    (start, direction, Some(id))
                }
            };
            if !origin.iter().chain(&axis).all(|v| v.is_finite())
                || !exceeds(axis.iter().map(|v| v * v).sum(), 1e-24)
            {
                return Err(DesignError::bad_call("invalid revolve axis"));
            }
            let g = &self.state.sketches.sketches[&index];
            let section = profiles_of(&g.sketch)
                .into_iter()
                .nth(profile)
                .ok_or_else(|| DesignError::bad_call("the profile does not exist"))?;
            let one = self.evaluate_expression(angle, "rad")?;
            let two = against
                .map(|expr| self.evaluate_expression(expr, "rad"))
                .transpose()?;
            crate::feature_bridge::revolve_body(&g.frame.into(), &section, origin, axis, one, two)
                .ok_or_else(|| {
                    DesignError::bad_call("the profile cannot revolve about this axis")
                })?;
            let geometry = FeatureGeometry::Revolve {
                sketch: index,
                profile,
                origin,
                axis,
                line,
                operation,
            };
            if let Some(second) = against {
                self.add_feature_with_geometry(
                    FeatureClass::Revolve,
                    &["AlongAngle", "AgainstAngle"],
                    &[angle, second],
                    geometry,
                )
            } else {
                self.add_feature_with_geometry(
                    FeatureClass::Revolve,
                    &["AlongAngle"],
                    &[angle],
                    geometry,
                )
            }
        })
    }

    /// Resolve a selection to the slot the feature will replay in its component.
    pub(crate) fn local_body(&self, body: usize) -> DesignResult<usize> {
        let (_, owners) = self.built_bodies();
        let component = *owners
            .get(body)
            .ok_or_else(|| DesignError::bad_call("the body does not exist"))?;
        if component != self.state.active_component() {
            return Err(DesignError::bad_call(
                "a selected body does not belong to the active component",
            ));
        }
        Ok(owners[..body].iter().filter(|c| **c == component).count())
    }

    fn local_bodies(&self, bodies: &[usize]) -> DesignResult<Vec<usize>> {
        if bodies.is_empty() {
            return Err(DesignError::bad_call("no bodies"));
        }
        bodies.iter().map(|&b| self.local_body(b)).collect()
    }

    /// Adds a shell of a body: the faces at the open points removed and the walls
    /// `thickness` thick inward; one undo step.
    ///
    /// # Errors
    /// Code 3 for an unknown body or a thickness that does not evaluate.
    pub fn add_shell(
        &mut self,
        body: usize,
        open: &[[f64; 3]],
        thickness: &str,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let local = self.local_body(body)?;
            self.add_feature_with_geometry(
                FeatureClass::Shell,
                &["InsideThickness"],
                &[thickness],
                FeatureGeometry::Shell {
                    body: local,
                    open: open.to_vec(),
                },
            )
        })
    }

    /// Moves bodies, or copies of them, by a row-major 4×4 transform: one undo step.
    ///
    /// # Errors
    /// Code 3 for no bodies, an unknown body or bodies of two components.
    pub fn add_move_bodies(
        &mut self,
        bodies: &[usize],
        matrix: [f64; 16],
        copy: bool,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let local = self.local_bodies(bodies)?;
            self.add_feature_with_geometry(
                FeatureClass::Move,
                &[],
                &[],
                FeatureGeometry::MoveBodies {
                    bodies: local,
                    matrix,
                    copy,
                },
            )
        })
    }

    /// Translate the selection by expression-driven offsets in centimetres.
    ///
    /// # Errors
    /// Unknown bodies, mixed components, direct design or invalid length expressions.
    pub fn translate_bodies(
        &mut self,
        bodies: &[usize],
        distances: [&str; 3],
        design_space: bool,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let bodies = self.local_bodies(bodies)?;
            self.add_feature_with_geometry(
                FeatureClass::Move,
                &["TranslateX", "TranslateY", "TranslateZ"],
                &distances,
                FeatureGeometry::TranslateBodies {
                    bodies,
                    design_space,
                },
            )
        })
    }

    /// Move by a signed distance along a line or rotate about it by a signed angle.
    ///
    /// # Errors
    /// Missing bodies, zero direction, invalid expression or unavailable sketch line.
    pub fn move_on_axis(
        &mut self,
        bodies: &[usize],
        axis_input: RevolveAxisInput,
        amount: &str,
        rotate: bool,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let bodies = self.local_bodies(bodies)?;
            let (origin, axis, line) = match axis_input {
                RevolveAxisInput::Fixed(origin, axis) => (origin, axis, None),
                RevolveAxisInput::Line(key, i) => {
                    let (origin, axis) = self.sketch_line_axis(key, i)?;
                    (origin, axis, Some((self.entry_index(key)?, i)))
                }
            };
            if !origin.iter().chain(&axis).all(|v| v.is_finite())
                || !exceeds(axis.iter().map(|v| v * v).sum(), 1e-24)
            {
                return Err(DesignError::bad_call(
                    "expected a finite axis with a direction",
                ));
            }
            let role = if rotate {
                "RotateAngle"
            } else {
                "TranslateDistance"
            };
            self.add_feature_with_geometry(
                FeatureClass::Move,
                &[role],
                &[amount],
                FeatureGeometry::AxisMove {
                    bodies,
                    origin,
                    axis,
                    line,
                    rotate,
                },
            )
        })
    }

    /// Scales bodies about a point: one undo step.
    ///
    /// # Errors
    /// Code 3 for no bodies, an unknown body, bodies of two components or a factor that
    /// does not evaluate.
    pub fn add_scale_bodies(
        &mut self,
        bodies: &[usize],
        origin: [f64; 3],
        factor: &str,
    ) -> DesignResult<EntryKey> {
        self.scale_selection(bodies, origin, None, &["ScaleFactor"], &[factor])
    }

    /// Scale about one point with an independent factor for each component axis.
    ///
    /// # Errors
    /// Invalid origins, factors, or body selections.
    pub fn scale_bodies_xyz(
        &mut self,
        bodies: &[usize],
        origin: [f64; 3],
        factors: [&str; 3],
    ) -> DesignResult<EntryKey> {
        self.scale_selection(
            bodies,
            origin,
            None,
            &["ScaleX", "ScaleY", "ScaleZ"],
            &factors,
        )
    }

    /// Scale solids about a persistent sketch point with either one or three unitless factors.
    ///
    /// # Errors
    /// Invalid sketch point, bodies, or factors.
    pub fn scale_about_sketch_point(
        &mut self,
        bodies: &[usize],
        sketch: EntryKey,
        point: usize,
        factors: &[&str],
    ) -> DesignResult<EntryKey> {
        api(|| {
            let roles: &[&str] = match factors.len() {
                1 => &["ScaleFactor"],
                3 => &["ScaleX", "ScaleY", "ScaleZ"],
                _ => return Err(DesignError::bad_call("a scale needs one or three factors")),
            };
            let index = self.section_sketch(sketch)?;
            let centre = self.sketch_to_model(
                sketch,
                self.sketch_point(sketch, point)?.geometry().as_array(),
            )?;
            self.scale_selection(bodies, centre, Some((index, point)), roles, factors)
        })
    }

    /// The driving sketch point of a solid scale.
    ///
    /// # Errors
    /// Unknown feature or deleted point.
    pub fn scale_centre_point(&self, key: EntryKey) -> DesignResult<Option<(EntryKey, usize)>> {
        api(|| {
            let id = self.entry_index(key)?;
            let Some(FeatureGeometry::ScaleAtPoint { sketch, point, .. }) =
                self.state.feature_geometry.get(&id)
            else {
                return Ok(None);
            };
            let k = self.state.entry_key(*sketch);
            self.sketch_point(k, *point)?;
            Ok(Some((k, *point)))
        })
    }

    fn scale_selection(
        &mut self,
        bodies: &[usize],
        origin: [f64; 3],
        pivot: Option<(u64, usize)>,
        roles: &[&str],
        factors: &[&str],
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let bodies = self.local_bodies(bodies)?;
            if !origin.iter().all(|v| v.is_finite()) {
                return Err(DesignError::bad_call("invalid scale centre"));
            }
            for expression in factors {
                let factor = self.evaluate_expression(expression, "")?;
                if !factor.is_finite() || factor <= 0.0 {
                    return Err(DesignError::bad_call("a scale factor must be positive"));
                }
            }
            self.add_feature_with_geometry(
                FeatureClass::Scale,
                roles,
                factors,
                if let Some((sketch, point)) = pivot {
                    FeatureGeometry::ScaleAtPoint {
                        bodies,
                        sketch,
                        point,
                    }
                } else {
                    FeatureGeometry::ScaleBodies { bodies, origin }
                },
            )
        })
    }

    /// Takes bodies out of the design (the timeline keeps a Remove): one undo step.
    ///
    /// # Errors
    /// Code 3 for no bodies, an unknown body or bodies of two components.
    pub fn add_remove_bodies(&mut self, bodies: &[usize]) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let local = self.local_bodies(bodies)?;
            self.add_feature_with_geometry(
                FeatureClass::Remove,
                &[],
                &[],
                FeatureGeometry::RemoveBodies { bodies: local },
            )
        })
    }

    /// Adds a mirror of feature entries across a plane: one undo step.
    ///
    /// # Errors
    /// Code 3 for no features, a stale or non-feature entry, or a zero normal.
    pub fn add_mirror(
        &mut self,
        features: &[EntryKey],
        origin: [f64; 3],
        normal: [f64; 3],
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            if features.is_empty() {
                return Err(DesignError::bad_call("a mirror needs features"));
            }
            if !exceeds(normal.iter().map(|c| c * c).sum::<f64>(), 1e-24) {
                return Err(DesignError::bad_call("the mirror plane has no normal"));
            }
            let mut indexes = Vec::with_capacity(features.len());
            for key in features {
                let index = self.entry_index(*key)?;
                if !matches!(
                    self.state.entry(index).map(|e| &e.data),
                    Some(EntryData::Feature { .. })
                ) {
                    return Err(DesignError::bad_call("the entry is not a feature"));
                }
                indexes.push(index);
            }
            self.add_feature_with_geometry(
                FeatureClass::Mirror,
                &[],
                &[],
                FeatureGeometry::Mirror {
                    features: indexes,
                    origin,
                    normal,
                },
            )
        })
    }

    /// Freeze the supplied transient body into a base feature of the active component.
    pub fn add_imported_body(&mut self, body: &BRepBody) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let bytes = cw_brep::bodies_to_bytes(std::slice::from_ref(body))
                .map_err(|e| DesignError::bad_call(e.to_string()))?;
            self.add_feature_with_geometry(
                FeatureClass::BaseFeature,
                &[],
                &[],
                FeatureGeometry::ImportedBody(bytes),
            )
        })
    }

    pub(crate) fn combine_imports(
        &mut self,
        target: u64,
        tools: Vec<u64>,
        operation: BodyOperation,
        keep_tools: bool,
    ) -> DesignResult<EntryKey> {
        self.add_feature_with_geometry(
            FeatureClass::Combine,
            &[],
            &[],
            FeatureGeometry::ImportedCombine {
                target,
                tools,
                operation,
                keep_tools,
            },
        )
    }

    /// Resolve component-local input indices immediately before a body operation.
    /// Consumed tools can be retrieved even after the marker advances past the cut.
    ///
    /// # Errors
    /// A stale entry, an unavailable input, or a feature without indexed body inputs.
    pub fn feature_input_bodies(
        &self,
        feature: EntryKey,
    ) -> DesignResult<Vec<crate::types::BodyKey>> {
        api(|| {
            let id = self.entry_index(feature)?;
            let pos = self
                .state
                .entries
                .iter()
                .position(|e| e.index == id)
                .ok_or_else(|| DesignError::bad_call("missing feature"))?;
            let owner = self.state.entries[pos].component;
            let at = self.state.history_bodies_before(pos);
            let keys: Vec<_> = at
                .iter()
                .filter(|b| b.component == owner)
                .map(|b| self.body_key(b.source, b.ordinal))
                .collect();
            let get = |idx: &usize| {
                keys.get(*idx)
                    .copied()
                    .ok_or_else(|| DesignError::bad_call("missing input body"))
            };
            if let Some(FeatureGeometry::JoinBend { body, mate, .. }) =
                self.state.feature_geometry.get(&id)
            {
                return Ok(vec![get(body)?, get(mate)?]);
            }
            if let Some((_, body)) = self
                .state
                .feature_geometry
                .get(&id)
                .and_then(FeatureGeometry::sheet_input)
            {
                return Ok(vec![get(&body)?]);
            }
            match self.state.feature_geometry.get(&id) {
                Some(FeatureGeometry::Boss { .. } | FeatureGeometry::SelectedBoss { .. }) => {
                    let modified = self.state.modified_bodies(id);
                    Ok(keys
                        .into_iter()
                        .filter(|key| modified.contains(&(key.source(), key.ordinal())))
                        .collect())
                }
                Some(FeatureGeometry::SolidBlend { groups, .. }) => groups
                    .iter()
                    .flatten()
                    .map(|e| e.0)
                    .collect::<std::collections::BTreeSet<_>>()
                    .iter()
                    .map(get)
                    .collect(),
                Some(FeatureGeometry::Combine { target, tools, .. }) => {
                    std::iter::once(target).chain(tools).map(get).collect()
                }
                Some(
                    FeatureGeometry::SnapFit { body, .. }
                    | FeatureGeometry::Rest { body, .. }
                    | FeatureGeometry::Lip { body, .. }
                    | FeatureGeometry::SplitBody { body, .. }
                    | FeatureGeometry::SolidShell { body, .. }
                    | FeatureGeometry::Shell { body, .. },
                ) => Ok(vec![get(body)?]),
                Some(
                    FeatureGeometry::BodyPattern { bodies, .. }
                    | FeatureGeometry::TranslateBodies { bodies, .. }
                    | FeatureGeometry::AxisMove { bodies, .. }
                    | FeatureGeometry::PlaneSplit { bodies, .. }
                    | FeatureGeometry::MoveBodies { bodies, .. }
                    | FeatureGeometry::ScaleAtPoint { bodies, .. }
                    | FeatureGeometry::ScaleBodies { bodies, .. }
                    | FeatureGeometry::RemoveBodies { bodies },
                ) => bodies.iter().map(get).collect(),
                _ => Err(DesignError::bad_call("a body operation is required")),
            }
        })
    }

    /// Edit a combine in place and rebuild downstream solids as one undo step.
    ///
    /// # Errors
    /// A stale feature, a non-boolean operation, or an unavailable operand.
    pub fn edit_combine(
        &mut self,
        feature: EntryKey,
        operation: BodyOperation,
        keep_tools: bool,
    ) -> DesignResult<bool> {
        api(|| {
            self.timeline_check()?;
            let entry = self.entry_index(feature)?;
            let Some(FeatureGeometry::Combine {
                operation: prior,
                keep_tools: kept,
                ..
            }) = self.state.feature_geometry.get(&entry)
            else {
                return Err(DesignError::bad_call("a combine feature is required"));
            };
            if operation == BodyOperation::NewBody {
                return Err(DesignError::bad_call("expected join, cut or intersect"));
            }
            self.feature_input_bodies(feature)?;
            if *prior != operation || *kept != keep_tools {
                self.commit(
                    "edit combine",
                    true,
                    vec![Op::EditCombine {
                        entry,
                        operation,
                        keep_tools,
                    }],
                )?;
            }
            Ok(true)
        })
    }

    /// Adds a combine of bodies by their indexes in [`Self::solid_bodies`] (all of one
    /// component): `operation` the API value (join 0, cut 1, intersect 2); one undo
    /// step.
    ///
    /// # Errors
    /// Code 3 in a direct design, for no tools, a body that does not exist, bodies of
    /// different components, or a tool that is the target.
    pub fn add_combine(
        &mut self,
        target: usize,
        tools: &[usize],
        operation: i32,
        keep_tools: bool,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            if tools.is_empty()
                || tools
                    .iter()
                    .collect::<std::collections::BTreeSet<_>>()
                    .len()
                    != tools.len()
            {
                return Err(DesignError::bad_call(
                    "a combine needs distinct tool bodies",
                ));
            }
            let (_, owners) = self.built_bodies();
            let owner = |i: usize| {
                owners
                    .get(i)
                    .copied()
                    .ok_or_else(|| DesignError::bad_call("the body does not exist"))
            };
            let component = owner(target)?;
            // Indexes within the component's own bodies.
            let local = |i: usize| owners[..i].iter().filter(|c| **c == component).count();
            let mut locals = Vec::with_capacity(tools.len());
            for t in tools {
                if *t == target {
                    return Err(DesignError::bad_call("a tool body is the target"));
                }
                if owner(*t)? != component {
                    return Err(DesignError::bad_call(
                        "the bodies belong to different components",
                    ));
                }
                locals.push(local(*t));
            }
            let operation = match operation {
                1 => BodyOperation::Cut,
                2 => BodyOperation::Intersect,
                _ => BodyOperation::Join,
            };
            self.add_feature_with_geometry(
                FeatureClass::Combine,
                &[],
                &[],
                FeatureGeometry::Combine {
                    target: local(target),
                    tools: locals,
                    operation,
                    keep_tools,
                },
            )
        })
    }

    /// Adds a rectangular pattern of feature entries along one or two directions (a zero
    /// second direction: one row): one undo step.
    ///
    /// # Errors
    /// Code 3 for no features, a stale or non-feature entry, a zero first direction, or
    /// expressions that do not evaluate.
    #[allow(clippy::too_many_arguments)]
    pub fn add_rectangular_pattern(
        &mut self,
        features: &[EntryKey],
        directions: [[f64; 3]; 2],
        quantity_one: &str,
        distance_one: &str,
        quantity_two: &str,
        distance_two: &str,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            if features.is_empty() {
                return Err(DesignError::bad_call("a pattern needs features"));
            }
            if !exceeds(directions[0].iter().map(|c| c * c).sum::<f64>(), 1e-24) {
                return Err(DesignError::bad_call("the pattern direction has no length"));
            }
            let mut indexes = Vec::with_capacity(features.len());
            for key in features {
                let index = self.entry_index(*key)?;
                if !matches!(
                    self.state.entry(index).map(|e| &e.data),
                    Some(EntryData::Feature { .. })
                ) {
                    return Err(DesignError::bad_call("the entry is not a feature"));
                }
                indexes.push(index);
            }
            self.add_feature_with_geometry(
                FeatureClass::RectangularPattern,
                &["countU", "CountV", "uSpaceDistance", "vSpaceDistance"],
                &[quantity_one, quantity_two, distance_one, distance_two],
                FeatureGeometry::RectangularPattern {
                    features: indexes,
                    directions,
                },
            )
        })
    }

    /// In-process identity of the current design state. Geometry consumers
    /// can discard cached selections and meshes after an edit or history change.
    #[must_use]
    pub const fn state_revision(&self) -> u64 {
        self.state.revision
    }

    /// The solid bodies the live timeline builds, in build order. Each component's
    /// features build its own bodies (the features of one component never combine with
    /// another's), the components in the order their first feature appears.
    #[must_use]
    pub fn solid_bodies(&self) -> std::rc::Rc<Vec<BRepBody>> {
        self.built_bodies().0
    }

    /// The component each of [`Self::solid_bodies`] belongs to, in the same order.
    #[must_use]
    pub fn solid_body_components(&self) -> Vec<crate::types::ComponentKey> {
        self.built_bodies()
            .1
            .iter()
            .map(|c| self.component_key(*c))
            .collect()
    }

    /// Body appearance overrides keyed by the same indices as solid_bodies.
    /// Skip components whose geometric and history body counts disagree.
    pub fn solid_body_appearances(&self) -> BTreeMap<usize, &str> {
        use crate::assets::AppearanceOwner;
        let names = &self.state().assets.appearance;
        let mut overrides = BTreeMap::new();
        if names.is_empty() {
            return overrides;
        }
        for (index, key) in self.solid_body_keys() {
            if let Some(name) = names.get(&AppearanceOwner::Body(key.source(), key.ordinal())) {
                overrides.insert(index, name.as_str());
            }
        }
        overrides
    }

    /// Creating feature and output ordinal for each evaluated solid. These
    /// also cover geometry without a scriptable history body, for example
    /// while a sibling feature failed to build. They are not body handles.
    #[must_use]
    pub fn evaluated_solid_sources(&self) -> std::rc::Rc<BTreeMap<usize, (u64, u32)>> {
        self.state.built_solids().sources
    }

    /// Indices in solid_bodies that can be matched to native history bodies.
    pub fn solid_body_keys(&self) -> BTreeMap<usize, crate::types::BodyKey> {
        let mut matched = BTreeMap::new();
        let mut positions = BTreeMap::<u64, Vec<usize>>::new();
        for (index, c) in self.built_bodies().1.iter().enumerate() {
            positions.entry(*c).or_default().push(index);
        }
        let mut keys = BTreeMap::<u64, Vec<_>>::new();
        for b in self.state().bodies() {
            keys.entry(b.component)
                .or_default()
                .push(self.body_key(b.source, b.ordinal));
        }
        for (component, indices) in positions {
            let Some(owners) = keys.get(&component) else {
                continue;
            };
            if owners.len() == indices.len() {
                for (index, key) in indices.into_iter().zip(owners) {
                    matched.insert(index, *key);
                }
            }
        }
        matched
    }

    fn built_bodies(&self) -> (std::rc::Rc<Vec<BRepBody>>, std::rc::Rc<Vec<u64>>) {
        let built = self.state.built_solids();
        (built.bodies, built.owners)
    }
}

impl crate::state::State {
    fn pattern_layout(
        &self,
        layout: &crate::geometry::BodyPattern,
        guides: &[crate::geometry::PatternGuide],
    ) -> Option<crate::geometry::BodyPattern> {
        use crate::construction::compute::Shape;
        use crate::geometry::{BodyPattern, PatternGuide};
        let mut current = layout.clone();
        for (i, guide) in guides.iter().enumerate() {
            let (point, unit) = match guide {
                // Each direction has or lacks its link by itself.
                PatternGuide::Own => continue,
                PatternGuide::Line(k, j) => {
                    self.path_segments(&[(*k, *j)])?.first()?.line_axis()?
                }
                PatternGuide::Construction(target) => match self.target_shape(*target)? {
                    Shape::Plane(frame) if matches!(layout, BodyPattern::Reflection { .. }) => {
                        (frame.origin, frame.normal())
                    }
                    Shape::Axis(line) if !matches!(layout, BodyPattern::Reflection { .. }) => {
                        (line.origin, line.direction)
                    }
                    _ => return None,
                },
            };
            match &mut current {
                BodyPattern::Circular { origin, axis, .. } if i == 0 => {
                    *origin = point;
                    *axis = unit;
                }
                BodyPattern::Rectangular { directions, .. } => *directions.get_mut(i)? = unit,
                BodyPattern::Reflection { origin, normal, .. }
                    if i == 0 && matches!(guide, PatternGuide::Construction(_)) =>
                {
                    *origin = point;
                    *normal = unit;
                }
                _ => return None,
            }
        }
        Some(current)
    }

    pub(crate) fn resolve_construction_inputs<'a>(
        &self,
        geometry: &'a FeatureGeometry,
    ) -> Option<std::borrow::Cow<'a, FeatureGeometry>> {
        use std::borrow::Cow;
        match geometry {
            FeatureGeometry::BodyPattern { guides, layout, .. } if !guides.is_empty() => {
                let current = self.pattern_layout(layout, guides)?;
                let mut updated = geometry.clone();
                if let FeatureGeometry::BodyPattern { layout, .. } = &mut updated {
                    *layout = current;
                }
                Some(Cow::Owned(updated))
            }
            FeatureGeometry::PlaneSplit { plane, .. } => {
                let crate::construction::compute::Shape::Plane(frame) =
                    self.target_shape(*plane)?
                else {
                    return None;
                };
                let mut updated = geometry.clone();
                if let FeatureGeometry::PlaneSplit { origin, normal, .. } = &mut updated {
                    *origin = frame.origin;
                    *normal = frame.normal();
                }
                Some(Cow::Owned(updated))
            }
            _ => Some(Cow::Borrowed(geometry)),
        }
    }

    // Match the final evaluated bodies to their surviving component-local
    // records, including any edited or reordered working-model inputs.
    pub(crate) fn freeze_solids(
        &mut self,
        records: &[crate::state::BodyRecord],
        changed: &std::collections::BTreeSet<(u64, u32)>,
    ) {
        let built = self.built_solids();
        let mut history = BTreeMap::<u64, Vec<_>>::new();
        for r in records {
            history
                .entry(r.component)
                .or_default()
                .push((r.source, r.ordinal));
        }
        let mut frozen = BTreeMap::new();
        let mut forms = BTreeMap::new();
        for (component, keys) in history {
            let geometry = built
                .bodies
                .iter()
                .zip(built.owners.iter())
                .filter(|(_, owner)| **owner == component)
                .map(|(b, _)| b);
            for (key, body) in keys.into_iter().zip(geometry) {
                frozen.insert(key, body.clone());
                if changed.contains(&key) {
                    continue;
                }
                let cage = match self.feature_geometry.get(&key.0) {
                    Some(FeatureGeometry::Form(stored)) => stored.get(key.1 as usize),
                    _ => self.frozen_forms.get(&key),
                };
                if let Some(net) = cage {
                    forms.insert(key, net.clone());
                }
            }
        }
        self.frozen = frozen;
        self.frozen_forms = forms;
    }

    pub(crate) fn frozen_solids(&self) -> BTreeMap<u64, Vec<BRepBody>> {
        self.frozen_outputs(&mut BTreeMap::new())
    }

    fn frozen_outputs(
        &self,
        sources: &mut BTreeMap<u64, Vec<(u64, u32)>>,
    ) -> BTreeMap<u64, Vec<BRepBody>> {
        let mut result = BTreeMap::<u64, Vec<_>>::new();
        let mut append = |key, owner| {
            if let Some(shape) = self.frozen.get(&key)
                && self.component_live(owner)
            {
                result.entry(owner).or_default().push(shape.clone());
                sources.entry(owner).or_default().push(key);
            }
        };
        if self.parametric() {
            for e in self
                .entries
                .iter()
                .take(self.marker)
                .filter(|e| !e.suppressed)
            {
                if let Some(records) = self.held_owners.get(&e.index) {
                    for (i, (owner, _)) in records.iter().enumerate() {
                        if let Ok(n) = u32::try_from(i) {
                            append((e.index, n), *owner);
                        }
                    }
                }
            }
        } else {
            for d in &self.direct_bodies {
                append((d.source, d.ordinal), d.component);
            }
        }
        result
    }

    /// The bodies built at an earlier revision are those of this one too.
    pub(crate) fn keep_solids(&self, earlier: u64) {
        BODIES.with(|cache| {
            for (uid, revision, _) in cache.borrow_mut().iter_mut() {
                if (*uid, *revision) == (self.uid, earlier) {
                    *revision = self.revision;
                }
            }
        });
    }

    /// Writes the places the bodies of the features have now into their geometry.
    pub(crate) fn settle_places(&mut self) {
        let places = self.built_solids().places;
        for (entry, now) in places.iter() {
            if let Some(geometry) = self.feature_geometry.get_mut(entry) {
                for (slot, place) in geometry.body_slots_mut().into_iter().zip(now) {
                    *slot = *place;
                }
            }
        }
    }

    pub(crate) fn built_solids(&self) -> BuiltSolids {
        let key = (self.uid, self.revision);
        if let Some(found) = BODIES.with(|cache| {
            cache
                .borrow()
                .iter()
                .find(|(u, r, _)| (*u, *r) == key)
                .map(|(_, _, built)| built.clone())
        }) {
            return found;
        }
        // A profile extrude's geometry comes from its profile input.
        let extrudes: BTreeMap<u64, FeatureGeometry> = self
            .sketches
            .profile_inputs
            .iter()
            .map(|(feature, p)| {
                (
                    *feature,
                    FeatureGeometry::Extrude {
                        sketch: p.sketch,
                        profile: p.profile,
                        operation: BodyOperation::from_api(p.operation),
                    },
                )
            })
            .collect();
        let resolved: BTreeMap<_, _> = self
            .feature_geometry
            .iter()
            .filter_map(|(id, g)| {
                self.resolve_construction_inputs(g)
                    .map(|feature| (*id, feature))
            })
            .collect();
        let live: Vec<(u64, LiveFeature<'_>)> = self
            .entries
            .iter()
            .take(self.marker)
            .filter(|e| !e.suppressed)
            .filter_map(|e| {
                let geometry = resolved
                    .get(&e.index)
                    .map(std::borrow::Cow::as_ref)
                    .or_else(|| extrudes.get(&e.index))?;
                Some((
                    e.component,
                    LiveFeature {
                        sheet_rules: self.assets.sheet_rules.as_deref(),
                        index: e.index,
                        geometry,
                        parameters: self.entry_parameters(e.index),
                        given: self.given_bodies.get(&e.index).map(Vec::as_slice),
                    },
                ))
            })
            .collect();
        let state = self;
        let lookup = |index: u64| -> Option<(SketchPlane, Vec<SketchProfile>)> {
            if state.is_rolled_back(index) || state.entry(index)?.suppressed {
                return None;
            }
            let g = state.sketches.sketches.get(&index)?;
            Some((g.frame.into(), profiles_of(&g.sketch)))
        };
        let imported =
            crate::geometry::imported_bodies(live.iter().map(|(_, f)| (f.index, f.geometry)));
        let mut components: Vec<u64> = state
            .derived_solids
            .keys()
            .copied()
            .filter(|c| state.component_live(*c))
            .collect();
        let mut base_sources = BTreeMap::new();
        let mut frozen = self.frozen_outputs(&mut base_sources);
        for b in &self.derived_bodies {
            base_sources
                .entry(b.component)
                .or_default()
                .push((b.source, b.ordinal));
        }
        let mut sources = BTreeMap::new();
        for c in frozen.keys() {
            if !components.contains(c) {
                components.push(*c)
            }
        }
        for (c, _) in &live {
            if !components.contains(c) {
                components.push(*c);
            }
        }
        let mut course = crate::geometry::Course::default();
        let mut all = Vec::new();
        let mut owners = Vec::new();
        for c in components {
            let features: Vec<LiveFeature<'_>> = live
                .iter()
                .filter(|(owner, _)| *owner == c)
                .map(|(_, f)| f.clone())
                .collect();
            let mut base = frozen.remove(&c).unwrap_or_default();
            base.extend(
                state
                    .derived_solids
                    .get(&c)
                    .map(|s| s.build())
                    .unwrap_or_default(),
            );
            let mut ids = base_sources.remove(&c).unwrap_or_default();
            let mut reliable = ids.len() == base.len();
            course.ids.clone_from(&ids);
            let built = build_bodies(
                base,
                &features,
                &imported,
                &lookup,
                &|_, refs| state.path_segments(refs),
                &|_, k, points| state.drill_locations(k, points),
                &mut course,
            );
            // Follow the actual kernel slots even if a failed feature has
            // left history and geometry with different body counts.
            for f in &features {
                if let Some(changes) = course.changes.get(&f.index) {
                    reliable &= crate::geometry::follow_changes(&mut ids, f.index, changes);
                }
            }
            if reliable && ids.len() == built.len() {
                sources.extend(
                    ids.into_iter()
                        .enumerate()
                        .map(|(i, id)| (all.len() + i, id)),
                );
            }
            for b in built {
                all.push(b);
                owners.push(c);
            }
        }
        let built = BuiltSolids {
            bodies: all.into(),
            owners: owners.into(),
            changes: course.changes.into(),
            places: course.places.into(),
            sources: sources.into(),
        };
        BODIES.with(|cache| {
            let mut cache = cache.borrow_mut();
            cache.retain(|(u, _, _)| *u != key.0);
            cache.push((key.0, key.1, built.clone()));
            // Only the designs drawn recently stay cached.
            if cache.len() > 8 {
                cache.remove(0);
            }
        });
        built
    }
}

impl Design {
    /// The geometric inputs of a feature entry, when it has them.
    ///
    /// # Errors
    /// Code 3 for a stale entry.
    pub fn feature_geometry(&self, entry: EntryKey) -> DesignResult<Option<FeatureGeometry>> {
        api(|| {
            let index = self.entry_index(entry)?;
            Ok(self.state.feature_geometry.get(&index).cloned())
        })
    }

    /// Adds a feature with its parameter roles and expressions and attaches its geometry,
    /// as one undo step; the new entry.
    pub(crate) fn add_feature_with_geometry(
        &mut self,
        class: FeatureClass,
        roles: &[&str],
        expressions: &[&str],
        geometry: FeatureGeometry,
    ) -> DesignResult<EntryKey> {
        let mut ops = self.sheet_seed_ops(&geometry)?;
        ops.extend([
            Op::AddFeature {
                class: class.index(),
                roles: roles.iter().map(|r| (*r).to_owned()).collect(),
                expressions: expressions.iter().map(|e| (*e).to_owned()).collect(),
            },
            Op::AttachGeometry(geometry),
        ]);
        self.commit(&format!("create {}", class.default_name()), true, ops)?;
        let index = self
            .state
            .marker
            .checked_sub(1)
            .and_then(|at| self.state.entries.get(at))
            .map(|e| e.index)
            .ok_or_else(|| DesignError::internal("the feature was not added"))?;
        Ok(self.state.entry_key(index))
    }
}

#[cfg(test)]
mod imported_body_tests {
    use super::*;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Point3, Vector3};
    #[test]
    fn a_multi_stock_chamfer_accepts_disjoint_dimensions_and_rejects_a_bad_group_before_commit()
    -> DesignResult<()> {
        let mut d = Design::new_parametric();
        for _ in 0..2 {
            d.add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["4 cm", "4 cm", "4 cm"],
                3,
            )?;
        }
        let edges = |body, slot, dim: &str| EdgeGroup {
            slots: vec![(body, slot)],
            size: dim.into(),
            tangent: false,
        };
        let count = d.timeline_count()?;
        assert!(
            d.blend_solid_edges(&[edges(1, 0, "5 mm"), edges(0, 80, "4 mm")], true, true)
                .is_err()
        );
        assert_eq!(d.timeline_count()?, count);
        let key = d.blend_solid_edges(&[edges(1, 0, "5 mm"), edges(0, 0, "1 cm")], true, true)?;
        assert_eq!(d.feature_bodies(key)?.len(), 2);
        assert_eq!(d.feature_input_bodies(key)?.len(), 2);
        let check = |d: &Design, values: [f64; 2]| {
            for (body, expected) in d.solid_bodies().iter().zip(values) {
                assert!((body.volume(1e-7).unwrap() - expected).abs() < 1e-6);
            }
        };
        check(&d, [62., 63.5]);
        d.set_parameter_expression(d.entry_parameters(key)[1], "1.5 cm")?;
        check(&d, [59.5, 63.5]);
        d.undo()?;
        d.undo()?;
        check(&d, [64., 64.]);
        Ok(())
    }

    #[test]
    fn displaced_prismatic_edges_keep_exact_quarter_rounds_in_every_direction() -> DesignResult<()>
    {
        let mut d = Design::new_parametric();
        let mut plane = SketchPlane::XY;
        plane.origin = [33., 2., 0.];
        d.add_primitive(PrimitiveShape::Box, plane, &["4 cm", "4 cm", "4 cm"], 3)?;
        let bodies = d.solid_bodies();
        let part = &bodies[0];
        for i in 0..part.edges().len() {
            let result = crate::geometry::blend_selected(part, &[vec![i]], &[0.5], false)
                .expect("valid edge");
            let expected = 63. + std::f64::consts::FRAC_PI_4;
            let volume = result.volume(1e-7).unwrap();
            assert!(
                (volume - expected).abs() < 1e-6,
                "edge {i}: {volume} vs {expected}"
            );
        }
        Ok(())
    }

    #[test]
    fn boundary_edits_act_only_on_the_selected_body_and_replay_their_dimensions() -> DesignResult<()>
    {
        for chamfer in [false, true] {
            let mut d = Design::new_parametric();
            for _ in 0..2 {
                d.add_primitive(
                    PrimitiveShape::Box,
                    SketchPlane::XY,
                    &["4 cm", "4 cm", "4 cm"],
                    3,
                )?;
            }
            let keys = d.component_bodies(d.root_component_key())?;
            let group = EdgeGroup {
                slots: vec![(1, 0)],
                size: "5 mm".into(),
                tangent: false,
            };
            let blend = d.blend_solid_edges(&[group], chamfer, true)?;
            assert_eq!(d.feature_bodies(blend)?, [keys[1]]);
            let check = |d: &Design, v: f64| {
                let parts = d.solid_bodies();
                assert!((parts[0].volume(1e-7).unwrap() - 64.).abs() < 1e-6);
                let actual = parts[1].volume(1e-7).unwrap();
                assert!((actual - v).abs() < 1e-5, "{actual} vs {v}");
            };
            let reduction = if chamfer {
                0.5
            } else {
                1. - std::f64::consts::FRAC_PI_4
            };
            check(&d, 64. - reduction);
            d.set_parameter_expression(*d.entry_parameters(blend).last().unwrap(), "1 cm")?;
            check(&d, 64. - 4. * reduction);
            d.undo()?;
            d.undo()?;
            let shell = d.shell_solid_faces(1, &[0], "5 mm", "0 cm", false)?;
            assert_eq!(d.feature_bodies(shell)?, [keys[1]]);
            check(&d, 64. - 3. * 3. * 3.5);
            d.set_parameter_expression(d.entry_parameters(shell)[0], "1 cm")?;
            check(&d, 64. - 2. * 2. * 3.);
        }
        Ok(())
    }

    #[test]
    fn circular_instances_follow_an_offset_line_and_its_undo() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        let line = d.add_sketch_line(sketch, [2., -1., 0.], [2., 1., 0.])?;
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["1 cm", "1 cm", "1 cm"],
            3,
        )?;
        let guide = PatternInput::Line(sketch, line);
        let ring = d.pattern_bodies_with_guides(
            &[0],
            crate::geometry::BodyPattern::Circular {
                origin: [0.; 3],
                axis: [0., 0., 1.],
                symmetric: false,
            },
            &["2", "180 deg"],
            &[],
            &[Some(guide.clone())],
        )?;
        assert_eq!(d.pattern_input(ring, 0)?, Some(guide));
        assert!((d.solid_bodies()[1].bounding_box().min.x - 3.5).abs() < 1e-6);
        d.delete_sketch_curves(sketch, &[line])?;
        assert_eq!(d.solid_bodies().len(), 1);
        assert!(d.body_pattern_matrices(ring).is_err());
        assert!(d.undo()?);
        assert!((d.solid_bodies()[1].bounding_box().min.x - 3.5).abs() < 1e-6);
        let copy = Design::from_history(*d.seed(), d.history().to_vec())?;
        assert_eq!(copy.solid_bodies().len(), 2);
        Ok(())
    }

    #[test]
    fn each_direction_of_a_grid_keeps_or_lacks_its_own_link() -> DesignResult<()> {
        use crate::geometry::{BodyPattern, PatternGuide};
        use crate::sketch_geometry::{SketchItem, SketchPointRef};
        for linked in [[true, true], [true, false], [false, true], [false, false]] {
            let mut d = Design::new_parametric();
            let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
            d.add_sketch_line(k, [0., -5., 0.], [3., -5., 0.])?;
            d.add_sketch_line(k, [0., -9., 0.], [0., -6., 0.])?;
            let small = &["1 cm", "1 cm", "1 cm"];
            d.add_primitive(PrimitiveShape::Box, SketchPlane::XY, small, 3)?;
            let guides = [0, 1].map(|i| linked[i].then_some(PatternInput::Line(k, i)));
            let grid = d.pattern_bodies_with_guides(
                &[0],
                BodyPattern::Rectangular {
                    directions: [[1., 0., 0.], [0., 1., 0.]],
                    spacing: true,
                    symmetric: [false; 2],
                },
                &["2", "2", "3 cm", "4 cm"],
                &[],
                &guides,
            )?;
            for (i, guide) in guides.iter().enumerate() {
                assert_eq!(d.pattern_input(grid, i)?.is_some(), guide.is_some());
            }
            // Both lines turn by a quarter: a linked direction goes with its own.
            let end = |i| SketchItem::Point(SketchPointRef::End(i));
            d.drag_sketch_item(k, end(0), [3., -5.], [0., -2.])?;
            d.drag_sketch_item(k, end(1), [0., -6.], [-3., -9.])?;
            let check = |d: &Design| -> DesignResult<()> {
                let at: Vec<[f64; 2]> = d
                    .body_pattern_matrices(d.entries()[2])?
                    .iter()
                    .map(|m| [m.as_array()[3], m.as_array()[7]])
                    .collect();
                let first = if linked[0] { [0., 3.] } else { [3., 0.] };
                let second = if linked[1] { [-4., 0.] } else { [0., 4.] };
                let both = [first[0] + second[0], first[1] + second[1]];
                for wanted in [[0., 0.], first, second, both] {
                    assert!(
                        at.iter()
                            .any(|q| (q[0] - wanted[0]).hypot(q[1] - wanted[1]) < 1e-9),
                        "{linked:?}: {at:?}"
                    );
                }
                Ok(())
            };
            check(&d)?;
            check(&Design::from_history(*d.seed(), d.history().to_vec())?)?;
        }
        // As files have them from before directions could be without a link among others:
        // none, the first, or both.
        let sketch = 7;
        for (text, guides) in [
            ("[]", vec![]),
            (r#"[{"Line":[7,0]}]"#, vec![PatternGuide::Line(sketch, 0)]),
            (
                r#"[{"Line":[7,0]},{"Line":[7,1]}]"#,
                vec![PatternGuide::Line(sketch, 0), PatternGuide::Line(sketch, 1)],
            ),
        ] {
            let read: Vec<PatternGuide> = serde_json::from_str(text).unwrap();
            assert_eq!(read, guides);
            assert_eq!(serde_json::to_string(&guides).unwrap(), text);
        }
        Ok(())
    }

    #[test]
    fn solid_patterns_duplicate_finished_seeds_and_respond_to_parameter_edits() -> DesignResult<()>
    {
        use crate::geometry::BodyPattern;
        let mut d = Design::new_parametric();
        let mut plane = SketchPlane::XY;
        plane.origin[0] = 4.;
        d.add_primitive(PrimitiveShape::Box, plane, &["2 cm", "2 cm", "3 cm"], 3)?;
        let key = d.component_bodies(d.root_component_key())?[0];
        let circle = d.pattern_bodies(
            &[0],
            BodyPattern::Circular {
                origin: [0.; 3],
                axis: [0., 0., 1.],
                symmetric: false,
            },
            &["4", "360 deg"],
            &[2],
        )?;
        assert_eq!(d.feature_input_bodies(circle)?, [key]);
        assert_eq!(d.body_pattern_matrices(circle)?.len(), 4);
        let copies = d.feature_bodies(circle)?;
        assert_eq!(copies.len(), 2);
        assert!(d.suppress_pattern_elements(circle, &[0]).is_err());
        d.suppress_pattern_elements(circle, &[1, 2])?;
        assert_eq!(d.feature_bodies(circle)?, [copies[1]]);
        assert_eq!(d.solid_body_keys().get(&1), Some(&copies[1]));
        assert_eq!(
            d.evaluated_solid_sources().get(&1),
            Some(&(copies[1].source(), copies[1].ordinal()))
        );
        d.undo()?;
        assert_eq!(d.feature_bodies(circle)?, copies);
        let grid = d.pattern_bodies(
            &[0, 1],
            BodyPattern::Rectangular {
                directions: [[1., 0., 0.], [0., 0., 1.]],
                spacing: false,
                symmetric: [true, false],
            },
            &["3", "2", "8 cm", "10 cm"],
            &[],
        )?;
        assert_eq!(d.feature_bodies(grid)?.len(), 10);
        let bb = d.solid_bodies()[3].bounding_box();
        assert!((bb.min.x + 5.).abs() < 1e-6);
        d.set_parameter_expression(d.entry_parameters(grid)[0], "2")?;
        assert_eq!(d.feature_bodies(grid)?.len(), 6);
        let mirror = d.pattern_bodies(
            &[0],
            BodyPattern::Reflection {
                origin: [0.; 3],
                normal: [1., 0., 0.],
                combine: false,
            },
            &[],
            &[],
        )?;
        assert_eq!(d.feature_bodies(mirror)?.len(), 1);
        let bytes = crate::document::export_f3d_bytes(&d)?;
        let loaded = crate::document::import_f3d_bytes(&bytes)?;
        let parts = loaded.solid_bodies();
        assert_eq!(parts.len(), 10);
        assert!((parts[9].bounding_box().min.x + 5.).abs() < 1e-6);
        assert!(
            parts
                .iter()
                .all(|b| (b.volume(1e-7).unwrap() - 12.).abs() < 1e-6)
        );
        Ok(())
    }

    #[test]
    fn inactive_bodies_cannot_alias_active_component_slots() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let add_box = |d: &mut Design| {
            d.add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["2 cm", "2 cm", "3 cm"],
                3,
            )
        };
        add_box(&mut d)?;
        let child = d.add_new_component(root, crate::types::translation(0., 0., 0.))?;
        d.activate_occurrence(child)?;
        add_box(&mut d)?;
        d.activate_root_component()?;
        let target = d
            .solid_body_components()
            .iter()
            .position(|c| *c != root)
            .unwrap();
        let history = d.history().len();
        let matrix = crate::types::translation(1., 0., 0.);
        assert!(d.add_move_bodies(&[target], matrix, true).is_err());
        assert!(
            d.translate_bodies(&[target], ["1 cm", "0 cm", "0 cm"], false)
                .is_err()
        );
        let axis = RevolveAxisInput::Fixed([0.; 3], [0., 0., 1.]);
        assert!(d.move_on_axis(&[target], axis, "30 deg", true).is_err());
        assert!(d.add_scale_bodies(&[target], [0.; 3], "2").is_err());
        assert!(d.add_shell(target, &[], "1 mm").is_err());
        assert!(d.add_remove_bodies(&[target]).is_err());
        assert_eq!(d.history().len(), history);
        d.activate_occurrence(child)?;
        d.add_scale_bodies(&[target], [0.; 3], "2")?;
        for (i, body) in d.solid_bodies().iter().enumerate() {
            let expected = if i == target { 96. } else { 12. };
            assert!((body.volume(1e-6).unwrap() - expected).abs() < 1e-6);
        }
        Ok(())
    }

    #[test]
    fn body_transforms_replay_lengths_angles_and_unitless_factors() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["2 cm", "2 cm", "3 cm"],
            3,
        )?;
        let original = d.component_bodies(root)?;
        let translation = d.translate_bodies(&[0], ["20 mm", "0 cm", "-3 cm"], true)?;
        let rotation = d.move_on_axis(
            &[0],
            RevolveAxisInput::Fixed([0.; 3], [0., 0., 4.]),
            "90 deg",
            true,
        )?;
        let along = d.move_on_axis(
            &[0],
            RevolveAxisInput::Fixed([0.; 3], [0., 0., 2.]),
            "5 mm",
            false,
        )?;
        assert!(d.scale_bodies_xyz(&[0], [0.; 3], ["0", "1", "1"]).is_err());
        let scale = d.scale_bodies_xyz(&[0], [0., 2., 0.], ["2", "3", "0.5"])?;
        for key in [translation, rotation, along, scale] {
            assert_eq!(d.feature_input_bodies(key)?, original);
            assert_eq!(d.feature_bodies(key)?, original);
        }
        let check = |d: &Design, volume: f64, y: f64| {
            let bodies = d.solid_bodies();
            let b = &bodies[0];
            let bb = b.bounding_box();
            assert!((b.volume(1e-7).unwrap() - volume).abs() < 1e-6);
            assert!((bb.min.y - y).abs() < 1e-6, "{}", bb.min.y);
            assert!((bb.max.x - volume / 18.).abs() < 1e-6);
            assert!((bb.min.z + 1.25).abs() < 1e-6);
        };
        check(&d, 36., -1.);
        d.set_parameter_expression(d.entry_parameters(translation)[0], "4 cm")?;
        d.set_parameter_expression(d.entry_parameters(scale)[0], "4")?;
        check(&d, 72., 5.);
        let bytes = crate::document::export_f3d_bytes(&d)?;
        let restored = crate::document::import_f3d_bytes(&bytes)?;
        check(&restored, 72., 5.);
        Ok(())
    }

    #[test]
    fn planar_split_keeps_inputs_and_rejects_empty_parts_atomically() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        for x in [0., 5.] {
            let mut plane = SketchPlane::XY;
            plane.origin = [x, 0., -1.];
            d.add_primitive(PrimitiveShape::Box, plane, &["2 cm", "2 cm", "2 cm"], 3)?;
        }
        let before = d.component_bodies(root)?;
        let count = d.timeline_count()?;
        for z in [-3., -1., 1., 5.] {
            assert!(d.add_split_body(0, [0., 0., z], [0., 0., 1.]).is_err());
            assert_eq!(d.timeline_count()?, count);
        }
        let tool = d.origin_construction(root, crate::construction::OriginItem::XyPlane)?;
        assert!(d.split_with_plane(&[0, 0], &tool, true).is_err());
        let split = d.split_with_plane(&[1, 0], &tool, true)?;
        assert_eq!(d.split_plane(split)?, (tool, true));
        assert_eq!(d.feature_input_bodies(split)?, [before[1], before[0]]);
        let keys = d.component_bodies(root)?;
        assert_eq!(keys.len(), 4);
        assert_eq!([keys[0], keys[2]], [before[0], before[1]]);
        assert_eq!(d.feature_bodies(split)?, keys);
        for body in d.solid_bodies().iter() {
            assert!((body.volume(1e-6).unwrap() - 4.).abs() < 1e-6);
        }
        d.undo()?;
        assert_eq!(d.component_bodies(root)?, before);
        Ok(())
    }

    #[test]
    fn profile_operations_track_survivors_and_do_not_create_phantom_bodies() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let make = |d: &mut Design, x, op| {
            let mut plane = SketchPlane::XY;
            plane.origin[0] = x;
            d.add_primitive(PrimitiveShape::Box, plane, &["2 cm", "2 cm", "2 cm"], op)
        };
        let first = make(&mut d, 0., 3)?;
        let second = make(&mut d, 10., 3)?;
        let original = d.component_bodies(root)?;
        let cut = make(&mut d, 1., 1)?;
        assert_eq!(d.component_bodies(root)?, original);
        assert_eq!(d.feature_bodies(cut)?, [original[0]]);
        let detached = make(&mut d, 20., 0)?;
        assert_eq!(d.feature_bodies(detached)?.len(), 1);
        let trim = make(&mut d, 10.5, 2)?;
        assert_eq!(d.component_bodies(root)?, [original[1]]);
        assert_eq!(d.feature_bodies(trim)?, [original[1]]);
        assert_eq!(d.feature_bodies(second)?, [original[1]]);
        assert!(d.feature_bodies(first)?.is_empty());
        assert!(d.feature_bodies(cut)?.is_empty());
        assert_eq!(d.solid_body_keys().get(&0), Some(&original[1]));
        d.undo()?;
        assert_eq!(d.solid_body_keys().get(&1), Some(&original[1]));
        assert_eq!(d.feature_bodies(cut)?, [original[0]]);
        Ok(())
    }

    #[test]
    fn combining_consumes_tools_and_retains_target_identity_across_replay() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        for sizes in [
            ["1 cm", "1 cm", "1 cm"],
            ["3 cm", "2 cm", "2 cm"],
            ["1 cm", "2 cm", "2 cm"],
        ] {
            d.add_primitive(PrimitiveShape::Box, SketchPlane::XY, &sizes, 3)?;
        }
        let before = d.component_bodies(root)?;
        assert!(d.add_combine(1, &[0, 0], 1, false).is_err());
        let cut = d.add_combine(1, &[0], 1, false)?;
        assert_eq!(d.component_bodies(root)?, [before[1], before[2]]);
        assert_eq!(d.feature_input_bodies(cut)?, [before[1], before[0]]);
        assert_eq!(d.feature_bodies(cut)?, [before[1]]);
        assert_eq!(d.solid_body_keys().get(&0), Some(&before[1]));
        assert!(d.body_name(before[0]).is_err());
        d.edit_combine(cut, BodyOperation::Intersect, true)?;
        assert_eq!(d.component_bodies(root)?, before);
        assert!(d.undo()?);
        assert_eq!(d.solid_bodies().len(), 2);
        assert!(d.undo()?);
        assert_eq!(d.component_bodies(root)?, before);
        Ok(())
    }

    #[test]
    fn imported_body_follows_marker_and_archive() {
        let mut design = Design::new_parametric();
        let bbox =
            OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2., 3., 4.)
                .unwrap();
        let body = TemporaryBRepManager::get().create_box(&bbox).unwrap();
        let feature = design.add_imported_body(&body).unwrap();
        assert_eq!(design.feature_bodies(feature).unwrap().len(), 1);
        assert_eq!(design.solid_bodies()[0].bounding_box(), body.bounding_box());
        design.set_marker_position(0).unwrap();
        assert!(design.solid_bodies().is_empty());
        design.set_marker_position(1).unwrap();
        let data = crate::document::export_f3d_bytes(&design).unwrap();
        let restored = crate::document::import_f3d_bytes(&data).unwrap();
        assert_eq!(
            restored.solid_bodies()[0].bounding_box(),
            body.bounding_box()
        );
    }
}

#[cfg(test)]
mod loft_tests {
    use super::*;

    #[test]
    fn a_countersink_preserves_the_cylindrical_pilot_and_the_conical_point() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [-3., -2.], [3., 2.])?;
        d.add_extrude_simple(k, 0, "5 cm", 3)?;
        let a = d.add_sketch_point(k, [-1.5, 0., 0.])?;
        let b = d.add_sketch_point(k, [1.5, 0., 0.])?;
        for depth in [None, Some("3 cm")] {
            let key = d.add_drill_group(
                k,
                &[a, b],
                SketchDrill {
                    diameter: "1 cm",
                    depth,
                    tip: "90 deg",
                    reverse: true,
                    entry: HoleEntry::Countersink {
                        diameter: "2 cm",
                        angle: "90 deg",
                    },
                },
            )?;
            let bodies = d.solid_bodies();
            let body = &bodies[0];
            assert!(body.validate().is_empty());
            let straight = if depth.is_some() { 2.5 } else { 4.5 };
            let tip = if depth.is_some() { 0.125 / 3. } else { 0. };
            let v = body.volume(1e-7).unwrap();
            let expected =
                120. - 2. * std::f64::consts::PI * (0.5 * 1.75 / 3. + 0.25 * straight + tip);
            assert!((v - expected).abs() < 1e-6, "{v} vs {expected}");
            assert!(d.entry_parameters(key).len() >= 4);
            assert!(d.undo()?);
        }
        Ok(())
    }

    #[test]
    fn counterbore_seat_has_independent_parameters_and_one_undo_step() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [-2., -2.], [2., 2.])?;
        d.add_extrude_simple(k, 0, "4 cm", 3)?;
        let a = d.add_sketch_point(k, [0.; 3])?;
        let make = |diameter| SketchDrill {
            diameter: "1 cm",
            depth: None,
            tip: "118 deg",
            reverse: true,
            entry: HoleEntry::Counterbore {
                diameter,
                depth: "1 cm",
            },
        };
        let before = d.timeline_count()?;
        assert!(d.add_drill_group(k, &[a], make("8 mm")).is_err());
        let key = d.add_drill_group(k, &[a], make("20 mm"))?;
        assert_eq!(d.timeline_count()?, before + 1);
        let measure = |d: &Design, v: f64| {
            let bodies = d.solid_bodies();
            assert!(bodies[0].validate().is_empty());
            let value = bodies[0].volume(1e-8).unwrap();
            assert!(
                (value - (64. - std::f64::consts::PI * v)).abs() < 1e-6,
                "{value}"
            );
        };
        measure(&d, 1.75);
        d.set_parameter_expression(d.entry_parameters(key)[2], "2 cm")?;
        measure(&d, 2.5);
        assert!(d.undo()?);
        assert!(d.undo()?);
        measure(&d, 0.);
        Ok(())
    }

    #[test]
    fn sketch_point_bores_share_diameter_undo_and_archive() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [-3., -2.], [3., 2.])?;
        d.add_extrude_simple(k, 0, "5 cm", 3)?;
        let a = d.add_sketch_point(k, [-1., 0., 0.])?;
        let b = d.add_sketch_point(k, [1., 0., 0.])?;
        let missed = d.add_sketch_point(k, [7., 0., 0.])?;
        let before = d.timeline_count()?;
        assert!(
            d.add_sketch_holes(k, &[a, missed], "1 cm", None, "118 deg", true)
                .is_err()
        );
        assert!(
            d.add_sketch_holes(k, &[a, b], "1 cm", Some("1 cm"), "118 deg", false)
                .is_err()
        );
        assert!(
            d.solid_bodies()[0]
                .volume(1e-7)
                .is_ok_and(|v| (v - 120.).abs() < 1e-6)
        );
        assert!(
            d.add_sketch_holes(k, &[a, a], "1 cm", None, "118 deg", true)
                .is_err()
        );
        assert_eq!(d.timeline_count()?, before);
        let group = d.add_sketch_holes(k, &[a, b], "1 cm", None, "118 deg", true)?;
        assert_eq!(d.timeline_count()?, before + 1);
        let measure = |d: &Design, r: f64| {
            let bodies = d.solid_bodies();
            let body = &bodies[0];
            assert!(body.validate().is_empty());
            let v = body.volume(1e-7).unwrap();
            let expected = 120. - 10. * std::f64::consts::PI * r * r;
            assert!((v - expected).abs() < 1e-6, "{v} vs {expected}");
        };
        measure(&d, 0.5);
        assert!(d.undo()?);
        measure(&d, 0.);
        assert!(d.redo()?);
        let params = d.entry_parameters(group);
        assert_eq!(params.len(), 2);
        d.set_parameter_expression(params[0], "12 mm")?;
        measure(&d, 0.6);
        let loaded = Design::from_history(*d.seed(), d.history().to_vec())?;
        measure(&loaded, 0.6);
        Ok(())
    }

    #[test]
    fn a_drill_breaking_out_at_the_tip_leaves_a_smaller_exit() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [-2., -2.], [2., 2.])?;
        d.add_extrude_simple(k, 0, "4 cm", 3)?;
        let a = d.add_sketch_point(k, [0.; 3])?;
        d.add_sketch_holes(k, &[a], "1 cm", Some("3.75 cm"), "90 deg", true)?;
        let bodies = d.solid_bodies();
        let body = &bodies[0];
        assert!(body.validate().is_empty());
        let v = body.volume(1e-7).unwrap();
        let exact =
            64. - std::f64::consts::PI * (3.75 * 0.25 + 0.25 * (0.25 + 0.125 + 0.0625) / 3.);
        assert!((v - exact).abs() < 1e-6, "{v} vs {exact}");
        Ok(())
    }

    #[test]
    fn a_blind_drill_includes_the_tip_beyond_the_specified_bore_depth() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [-2., -2.], [2., 2.])?;
        d.add_extrude_simple(k, 0, "5 cm", 3)?;
        let h = d.add_hole([0., 0., 5.], [0., 0., -1.], "10 mm", "20 mm")?;
        for degrees in [118., 90., 180.] {
            d.set_parameter_expression(d.entry_parameters(h)[2], &format!("{degrees} deg"))?;
            let height = 0.5 / (degrees * f64::to_radians(0.5)).tan();
            let expected = 80.0 - std::f64::consts::PI * 0.25 * (2.0 + height / 3.);
            let volume = d.solid_bodies()[0].volume(1e-7).unwrap();
            assert!(
                (volume - expected).abs() < 1e-6,
                "{degrees}: {volume} vs {expected}"
            );
        }
        Ok(())
    }

    #[test]
    fn revolve_tracks_a_separate_sketch_axis_and_both_angles() -> DesignResult<()> {
        use std::f64::consts::PI;
        let mut d = Design::new_parametric();
        let profile = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(profile, [1., 0.], [2., 3.])?;
        let axis = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        let line = d.add_sketch_line(axis, [-1., -3., 0.], [-1., 5., 0.])?;
        let reference = RevolveAxisInput::Line(axis, line);
        let feature = d.add_revolve_about(
            profile,
            0,
            reference,
            "30 deg",
            Some("60 deg"),
            BodyOperation::NewBody,
        )?;
        let check = |d: &Design, expected: f64| {
            let bodies = d.solid_bodies();
            assert_eq!(bodies.len(), 1);
            let volume = bodies[0].volume(1e-7).unwrap();
            assert!((volume - expected).abs() < 1e-6, "{volume} vs {expected}");
        };
        check(&d, 3.75 * PI);
        d.set_parameter_expression(d.entry_parameters(feature)[1], "150 deg")?;
        check(&d, 7.5 * PI);
        d.delete_sketch_curves(axis, &[line])?;
        assert!(d.solid_bodies().is_empty());
        assert!(d.undo()?);
        check(&d, 7.5 * PI);
        let reopened = Design::from_history(*d.seed(), d.history().to_vec())?;
        check(&reopened, 7.5 * PI);
        Ok(())
    }

    #[test]
    fn path_features_follow_original_geometry_parameters_and_undo() -> DesignResult<()> {
        use crate::geometry::PipeSection;
        let mut d = Design::new_parametric();
        let base = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(base, [-0.5, -0.5], [0.5, 0.5])?;
        let path = d.add_sketch_on_frame(None, SketchPlane::XZ)?;
        d.add_sketch_line(path, [0.; 3], [0., -3., 0.])?;
        let refs = [(path, 0)];
        let before = d.timeline_count()?;
        assert!(
            d.add_pipe(
                &[],
                PipeSection::Square,
                "1 cm",
                None,
                BodyOperation::NewBody
            )
            .is_err()
        );
        assert!(
            d.add_pipe(
                &refs,
                PipeSection::Circular,
                "1 cm",
                Some("1 cm"),
                BodyOperation::NewBody
            )
            .is_err()
        );
        assert_eq!(d.timeline_count()?, before);
        assert!(
            d.add_pipe(
                &[refs[0], refs[0]],
                PipeSection::Square,
                "1 cm",
                None,
                BodyOperation::NewBody
            )
            .is_err()
        );
        assert_eq!(d.timeline_count()?, before);
        let pipe = d.add_pipe(
            &refs,
            PipeSection::Square,
            "10 mm",
            Some("1 mm"),
            BodyOperation::NewBody,
        )?;
        let volume = |d: &Design, i: usize, expected: f64| {
            let bodies = d.solid_bodies();
            let v = bodies[i].volume(1e-6).unwrap();
            assert!((v - expected).abs() < 1e-5, "{v} vs {expected}");
        };
        volume(&d, 0, 1.08);
        let size = d.entry_parameters(pipe)[0];
        d.set_parameter_expression(size, "2 cm")?;
        volume(&d, 0, 2.28);
        let sweep = d.add_sweep((base, 0), &refs, "0 deg", "90 deg", BodyOperation::NewBody)?;
        assert_eq!(d.feature_bodies(sweep)?.len(), 1);
        volume(&d, 1, 3.);
        d.set_parameter_expression(d.entry_parameters(sweep)[0], "0 deg")?;
        volume(&d, 1, 3.);
        d.delete_sketch_curves(path, &[0])?;
        assert!(d.solid_bodies().is_empty());
        d.undo()?;
        volume(&d, 0, 2.28);
        let bytes = crate::document::export_f3d_bytes(&d)?;
        let loaded = crate::document::import_f3d_bytes(&bytes)?;
        volume(&loaded, 1, 3.);
        let derived = d.create_working_model(d.root_component_key())?;
        volume(&derived, 0, 2.28);
        volume(&derived, 1, 3.);
        Ok(())
    }

    #[test]
    fn chain_selection_stops_at_branches_and_respects_creation_indices() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let sk = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        for (a, b) in [(3., 2.), (1., 2.), (0., 1.), (3., 4.)] {
            d.add_sketch_line(sk, [a, 0., 0.], [b, 0., 0.])?;
        }
        assert_eq!(d.sketch_path(sk, 1, true)?, [2, 1, 0, 3]);
        assert_eq!(d.sketch_path(sk, 1, false)?, [1]);
        d.add_sketch_line(sk, [3., 0., 0.], [3., 1., 0.])?;
        assert_eq!(d.sketch_path(sk, 1, true)?, [2, 1, 0]);
        d.set_sketch_curve_construction(sk, 4, true)?;
        assert_eq!(d.sketch_path(sk, 1, true)?, [2, 1, 0, 3]);
        d.delete_sketch_curves(sk, &[0])?;
        assert_eq!(d.sketch_path(sk, 1, true)?, [2, 1]);
        assert!(d.sketch_path(sk, 0, true).is_err());
        Ok(())
    }
    #[test]
    fn pipe_distance_parameters_trim_from_either_side_of_a_closed_path() -> DesignResult<()> {
        use crate::geometry::PipeSection;
        let mut d = Design::new_parametric();
        let path = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_circle(path, [0.; 3], 4.)?;
        let id = d.add_pipe_with_extents(
            &[(path, 0)],
            PipeSection::Circular,
            "10 mm",
            None,
            ["0.25", "0.25"],
            BodyOperation::NewBody,
        )?;
        let expected = std::f64::consts::PI.powi(2);
        let m = d.solid_bodies();
        assert_eq!(m.len(), 1);
        assert!((m[0].volume(1e-6).unwrap() - expected).abs() < 1e-5);
        d.set_parameter_expression(d.entry_parameters(id)[2], "0")?;
        let m = d.solid_bodies();
        assert!((m[0].volume(1e-6).unwrap() - 0.5 * expected).abs() < 1e-5);
        Ok(())
    }

    #[test]
    fn curved_pipe_uses_the_analytic_arc_and_its_sketch_plane() -> DesignResult<()> {
        use crate::{geometry::PipeSection, sketch_edits::SketchCurveInput};
        let mut d = Design::new_parametric();
        let key = d.add_sketch_on_frame(None, SketchPlane::XZ)?;
        d.add_sketch_curve_inputs(
            key,
            &[SketchCurveInput::ArcCenterStartSweep {
                center: [0.; 3],
                start: [5., 0., 0.],
                sweep: std::f64::consts::FRAC_PI_2,
            }],
            "arc",
        )?;
        d.add_pipe(
            &[(key, 0)],
            PipeSection::Circular,
            "1 cm",
            None,
            BodyOperation::NewBody,
        )?;
        let body = &d.solid_bodies()[0];
        let expected = 0.625 * std::f64::consts::PI.powi(2);
        assert!((body.volume(1e-6).unwrap() - expected).abs() < 1e-5);
        assert!(body.bounding_box().min.z < -5. + 1e-6);
        Ok(())
    }

    #[test]
    fn annular_loft_keeps_the_bore_and_tracks_both_sketches() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let mut sections = Vec::new();
        for z in [0., 3.] {
            let key = d.add_sketch_on_frame(
                None,
                SketchPlane {
                    origin: [0., 0., z],
                    ..SketchPlane::XY
                },
            )?;
            d.add_sketch_circle(key, [0.; 3], 2.)?;
            d.add_sketch_circle(key, [0.; 3], 1.)?;
            let ring = (0..d.sketch_profile_count(key)?)
                .find(|&i| d.sketch_profile_area(key, i).unwrap() > 5.)
                .unwrap();
            sections.push((key, ring));
        }
        let feature = d.add_loft(&sections, BodyOperation::NewBody)?;
        let expected = 9. * std::f64::consts::PI;
        let solids = d.solid_bodies();
        assert!((solids[0].volume(1e-6).unwrap() - expected).abs() < 1e-5);
        for (key, _) in sections {
            assert!(
                d.state
                    .deps
                    .iter()
                    .any(|e| e.supplier == key.index && e.consumer == feature.index)
            );
            d.set_entry_suppressed(key, true)?;
            assert!(d.solid_bodies().is_empty());
            d.set_entry_suppressed(key, false)?;
            assert_eq!(d.solid_bodies().len(), 1);
        }
        Ok(())
    }

    #[test]
    fn loft_replays_ordered_sketch_sections_and_survives_archive() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let mut sections = Vec::new();
        for (z, r) in [(0., 2.), (3., 1.)] {
            let sketch = d.add_sketch_on_frame(
                None,
                SketchPlane {
                    origin: [0., 0., z],
                    ..SketchPlane::XY
                },
            )?;
            d.add_sketch_two_point_rectangle(sketch, [-r, -r], [r, r])?;
            sections.push((sketch, 0));
        }
        let before = d.timeline_count()?;
        assert!(d.add_loft(&sections[..1], BodyOperation::NewBody).is_err());
        assert_eq!(d.timeline_count()?, before);
        let id = d.add_loft(&sections, BodyOperation::NewBody)?;
        let check = |d: &Design| {
            let solids = d.solid_bodies();
            assert_eq!(solids.len(), 1);
            assert!((solids[0].volume(1e-6).unwrap() - 28.).abs() < 1e-6);
        };
        check(&d);
        assert_eq!(d.feature_bodies(id)?.len(), 1);
        assert!(d.undo()?);
        assert!(d.solid_bodies().is_empty());
        assert!(d.redo()?);
        check(&d);
        let bytes = crate::document::export_f3d_bytes(&d)?;
        check(&crate::document::import_f3d_bytes(&bytes)?);
        let model = d.create_working_model(d.root_component_key())?;
        check(&model);
        Ok(())
    }
}
