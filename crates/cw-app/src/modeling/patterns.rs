//! Capture pattern seeds separately from the selected direction and plane geometry.
use super::{FeatureDialog, PlaceOn, SketchPlane, curve_id, placed_sketches};
use crate::{shell::Shell, viewport};
use cw_design::{Design, EntryKey, PatternInput, geometry::BodyPattern};

#[derive(Clone)]
struct Direction {
    origin: [f64; 3],
    vector: [f64; 3],
    guide: Option<PatternInput>,
}

/// The selected axis: the point, the direction, and the sketch line it is, if one.
pub(super) fn selected_axis(shell: &Shell) -> Option<cw_design::RevolveAxisInput> {
    use cw_design::RevolveAxisInput as Axis;
    Selection::gather(shell)
        .directions
        .first()
        .map(|d| match d.guide {
            Some(PatternInput::Line(k, i)) => Axis::Line(k, i),
            _ => Axis::Fixed(d.origin, d.vector),
        })
}

/// The selected axes and directions.
pub(super) fn selected_axes(shell: &Shell) -> Vec<([f64; 3], [f64; 3])> {
    Selection::gather(shell)
        .directions
        .iter()
        .map(|d| (d.origin, d.vector))
        .collect()
}

/// The directions of the inputs `own` of an edited feature, given the ones selected. An
/// input keeps what it has while its selection is there, or while nothing shows it; what
/// else is selected goes to the inputs whose selection is gone, then to those nothing
/// shows. Without an edit the selected ones are the inputs.
fn assigned(
    own: &[crate::edit_feature::AxisInput],
    mut selected: Vec<(crate::selection::Selection, Direction)>,
) -> Vec<Direction> {
    let mut out: Vec<Option<Direction>> = Vec::new();
    for input in own {
        let shown = input
            .pick
            .as_ref()
            .and_then(|p| selected.iter().position(|(s, _)| s == p))
            .map(|i| selected.remove(i).1);
        // One that stands for stored coordinates gives those, and no link to itself.
        let stored = input.stored.map(|(origin, vector)| Direction {
            origin,
            vector,
            guide: None,
        });
        out.push(match (&input.pick, shown) {
            (_, Some(shown)) => Some(stored.unwrap_or(shown)),
            (None, None) => stored,
            (Some(_), None) => None,
        });
    }
    let mut new = selected.into_iter().map(|(_, d)| d);
    for slot in out.iter_mut().filter(|d| d.is_none()) {
        *slot = new.next();
    }
    for (slot, _) in out.iter_mut().zip(own).filter(|(_, i)| i.pick.is_none()) {
        if let Some(d) = new.next() {
            *slot = Some(d);
        }
    }
    out.extend(new.map(Some));
    // An input without a direction is to be picked: none after it takes its place.
    out.into_iter().map_while(|d| d).take(2).collect()
}

#[derive(Default)]
pub(super) struct Selection {
    features: Vec<EntryKey>,
    bodies: Vec<usize>,
    directions: Vec<Direction>,
    /// The options of the edited pattern the dialog does not show, and its left-out
    /// copies.
    held: Option<(BodyPattern, Vec<usize>)>,
}
impl Selection {
    pub(super) fn capture(shell: &Shell) -> Self {
        let mut picked = Self::gather(shell);
        picked.features = shell.selected_features();
        picked
    }
    fn gather(shell: &Shell) -> Self {
        let Some(doc) = shell.app.documents.active() else {
            return Self::default();
        };
        let design = doc.design();
        let mut picked = Self::default();
        let mut selected = Vec::new();
        let mut edges = None;
        let mut curves = None;
        for obj in doc.selection.iter() {
            let id = obj.entity.id();
            if let Some(n) = id
                .strip_prefix("body:")
                .and_then(|index| index.parse().ok())
            {
                picked.bodies.push(n);
                continue;
            }
            if id.starts_with("curve:") {
                let ids = curves.get_or_insert_with(|| {
                    let mut ids = std::collections::HashMap::new();
                    for key in placed_sketches(design) {
                        if let Ok(items) = design.sketch_curves(key) {
                            for (_, i, _, _) in items {
                                ids.insert(curve_id(key, i), (key, i));
                            }
                        }
                    }
                    ids
                });
                if let Some(&(key, i)) = ids.get(id)
                    && let Ok((origin, vector)) = design.sketch_line_axis(key, i)
                {
                    selected.push((
                        obj.clone(),
                        Direction {
                            origin,
                            vector,
                            guide: Some(PatternInput::Line(key, i)),
                        },
                    ));
                }
            } else if id.starts_with("edge:") {
                use cw_design::construction::{ConstructionEntity, CurveGeometry};
                let bodies = edges.get_or_insert_with(|| design.solid_bodies());
                if let Some(ConstructionEntity::Edge(e)) =
                    crate::construction_cmds::body_entity(bodies, id)
                    && let CurveGeometry::Line { start, end } = e.curve
                {
                    selected.push((
                        obj.clone(),
                        Direction {
                            origin: start,
                            vector: std::array::from_fn(|i| end[i] - start[i]),
                            guide: None,
                        },
                    ));
                }
            } else {
                if let Some(k) = viewport::construction_of(design, &obj.entity)
                    && let Ok(a) = design.construction_axis_geometry(&k)
                {
                    selected.push((
                        obj.clone(),
                        Direction {
                            origin: a.origin,
                            vector: a.direction,
                            guide: Some(PatternInput::Construction(k)),
                        },
                    ));
                }
            }
        }
        picked.directions = assigned(&shell.axis_inputs(), selected);
        picked.held = shell.held_pattern();
        picked
    }
    /// The copies the edited pattern leaves out, when the new pattern still has them.
    fn left_out(&self, count: usize) -> Vec<usize> {
        self.held
            .iter()
            .flat_map(|(_, list)| list)
            .copied()
            .filter(|i| *i < count)
            .collect()
    }
    pub(super) fn has_direction(&self, i: usize) -> bool {
        i < self.directions.len()
    }
    pub(super) fn count(&self) -> usize {
        self.features.len() + self.bodies.len()
    }
    pub(super) fn apply(
        &self,
        design: &mut Design,
        dialog: &FeatureDialog,
        plane: Option<PlaceOn>,
        placement: Option<SketchPlane>,
        with_unit: impl Fn(&str) -> String,
    ) -> Result<EntryKey, String> {
        if !self.features.is_empty() && !self.bodies.is_empty() {
            return Err("Select either bodies or features".into());
        }
        let selected = &self.features;
        let solid = !self.bodies.is_empty();
        let result = match dialog {
            FeatureDialog::Mirror => {
                let frame = placement.ok_or("Select a mirror plane")?;
                let normal = frame.normal();
                if solid {
                    let layout = BodyPattern::Reflection {
                        origin: frame.origin,
                        normal,
                        combine: matches!(
                            self.held,
                            Some((BodyPattern::Reflection { combine: true, .. }, _))
                        ),
                    };
                    let guides = match plane {
                        Some(PlaceOn::Plane(k)) => vec![PatternInput::Construction(k)],
                        _ => Vec::new(),
                    };
                    design.pattern_bodies_with_guides(
                        &self.bodies,
                        layout,
                        &[],
                        &self.left_out(2),
                        &guides,
                    )
                } else {
                    design.add_mirror(selected, frame.origin, normal)
                }
            }
            FeatureDialog::CircularPattern { quantity, angle } => {
                let line = self.directions.first().ok_or("Select an axis")?;
                let (origin, axis) = (line.origin, line.vector);
                if solid {
                    let layout = BodyPattern::Circular {
                        origin,
                        axis,
                        symmetric: matches!(
                            self.held,
                            Some((
                                BodyPattern::Circular {
                                    symmetric: true,
                                    ..
                                },
                                _
                            ))
                        ),
                    };
                    let count = pattern_count(design, &[quantity]);
                    design.pattern_bodies_with_guides(
                        &self.bodies,
                        layout,
                        &[quantity.trim(), angle],
                        &self.left_out(count),
                        line.guide.as_slice(),
                    )
                } else {
                    design.add_circular_pattern(selected, origin, axis, quantity.trim(), angle)
                }
            }
            FeatureDialog::RectangularPattern { quantity, distance } => {
                let first = self.directions.first().ok_or("Select a direction")?;
                let other = self.directions.get(1).map_or([0.; 3], |d| d.vector);
                let directions = [first.vector, other];
                let [u, v] = quantity.each_ref().map(|s| s.trim());
                let [dx, dy] = distance.each_ref().map(|s| with_unit(s));
                if solid {
                    // Guides map to leading dimensions. A straight solid edge supplies
                    // a fixed direction, so later picks keep their explicit vectors.
                    let guides: Vec<_> = self
                        .directions
                        .iter()
                        .map_while(|d| d.guide.clone())
                        .collect();
                    let (spacing, symmetric) = match &self.held {
                        Some((
                            BodyPattern::Rectangular {
                                spacing, symmetric, ..
                            },
                            _,
                        )) => (*spacing, *symmetric),
                        _ => (false, [false; 2]),
                    };
                    let layout = BodyPattern::Rectangular {
                        directions,
                        spacing,
                        symmetric,
                    };
                    let count = pattern_count(design, quantity);
                    design.pattern_bodies_with_guides(
                        &self.bodies,
                        layout,
                        &[u, v, &dx, &dy],
                        &self.left_out(count),
                        &guides,
                    )
                } else {
                    design.add_rectangular_pattern(selected, directions, u, &dx, v, &dy)
                }
            }
            _ => unreachable!(),
        };
        result.map_err(|e| e.message().to_owned())
    }
}

/// The elements a pattern with these quantities has.
fn pattern_count<S: AsRef<str>>(design: &Design, quantities: &[S]) -> usize {
    quantities
        .iter()
        .map(|q| {
            let n = design
                .evaluate_expression(q.as_ref().trim(), "")
                .unwrap_or(0.0);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let n = n.round().max(0.0) as usize;
            n
        })
        .product()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        app::Application,
        select_tools::body_selection,
        selection::{EntityRef, Selection as Pick},
    };
    use cw_design::geometry::PrimitiveShape;
    fn setup() -> Shell {
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        let x = d.add_sketch_line(k, [2., 0., 0.], [4., 0., 0.]).unwrap();
        let y = d.add_sketch_line(k, [2., 0., 0.], [2., 4., 0.]).unwrap();
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["1 cm", "1 cm", "1 cm"],
            3,
        )
        .unwrap();
        doc.selection.add(body_selection(0));
        for i in [y, x] {
            doc.selection.add(Pick::new(
                EntityRef::new("SketchLines", curve_id(k, i)),
                None,
            ));
        }
        ui
    }
    #[test]
    fn browser_body_is_the_same_seed_as_a_viewport_pick() {
        let mut ui = setup();
        let doc = ui.app.documents.active_mut().unwrap();
        let key = doc.design().solid_body_keys()[&0];
        let browser = crate::shell::BrowserEntities::new(doc.design());
        let entity = browser
            .resolve(&crate::browser::NodeKind::Body(key))
            .unwrap();
        assert_eq!(entity.id(), body_selection(0).entity.id());
        doc.selection.clear();
        doc.selection.add(Pick::new(entity, None));
        assert_eq!(Selection::capture(&ui).bodies, vec![0]);
        assert!(
            ui.selected_nodes()
                .iter()
                .any(|node| node.kind == crate::browser::NodeKind::Body(key))
        );
    }

    #[test]
    fn picked_solid_uses_sketch_directions_in_pick_order() {
        let mut ui = setup();
        let picks = Selection::capture(&ui);
        assert_eq!(picks.count(), 1);
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        let array = FeatureDialog::RectangularPattern {
            quantity: ["3".into(), "2".into()],
            distance: ["6".into(), "8".into()],
        };
        let grid = picks
            .apply(d, &array, None, None, |n| format!("{n} cm"))
            .unwrap();
        assert_eq!(d.solid_bodies().len(), 6);
        assert!(matches!(
            d.pattern_input(grid, 0).unwrap(),
            Some(PatternInput::Line(..))
        ));
        let bb = d.solid_bodies()[1].bounding_box();
        assert!((bb.min.y - 2.5).abs() < 1e-7);
        let bb = d.solid_bodies()[3].bounding_box();
        assert!((bb.min.x - 7.5).abs() < 1e-7);
    }
    #[test]
    fn picked_solid_can_rotate_or_reflect_independently_of_features() {
        let mut ui = setup();
        let picks = Selection::capture(&ui);
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        let ring = FeatureDialog::CircularPattern {
            quantity: "4".into(),
            angle: "360 deg".into(),
        };
        let key = picks.apply(d, &ring, None, None, str::to_owned).unwrap();
        assert_eq!(d.feature_bodies(key).unwrap().len(), 3);
        assert!(matches!(
            d.pattern_input(key, 0).unwrap(),
            Some(PatternInput::Line(..))
        ));
        let plane = SketchPlane {
            origin: [0., 0., 4.],
            ..SketchPlane::XY
        };
        let mirror = picks
            .apply(
                d,
                &FeatureDialog::Mirror,
                Some(PlaceOn::Face(plane)),
                Some(plane),
                str::to_owned,
            )
            .unwrap();
        assert_eq!(d.feature_bodies(mirror).unwrap().len(), 1);
        assert!((d.solid_bodies()[4].bounding_box().max.z - 8.).abs() < 1e-7);
    }
}
