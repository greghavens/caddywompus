//! Resolve native design solids into setup geometry at their assembly placements.
use super::{EntityKind as Kind, EntityRef as Ref, InMemoryModel, ModelEntity, PlanarLoop, Rigid};
use crate::nesting::sheet_model::SheetModel;
use cw_brep::{
    BRepBody,
    facet::face::{FaceSettings, edge_points},
};
use cw_design::{
    Design, DesignResult,
    geometry::{ProfileLoop, SketchCurve, SketchShapes},
    types::EntryKind,
};
use cw_geom::Surface;
use cw_math::{BoundingBox3, Point3, Vector3};
use std::collections::BTreeMap;

fn placement(m: &[f64; 16]) -> Rigid {
    Rigid {
        r: std::array::from_fn(|j| std::array::from_fn(|k| m[4 * j + k])),
        t: [m[3], m[7], m[11]],
    }
}

/// The start of the paths of nest sheets' models and their entities.
const SHEET_MODELS: &str = "manufacturing/";

/// The path of the model of a nest sheet.
fn sheet_model_path(id: &str) -> String {
    format!("{SHEET_MODELS}{id}")
}

/// The id of the nest sheet's model an entity belongs to (`None`: an entity of the design).
pub(crate) fn sheet_model_of(entity: &Ref) -> Option<&str> {
    entity.path.strip_prefix(SHEET_MODELS)?.split('/').next()
}

impl InMemoryModel {
    /// The current design in setup coordinates, including all instances of
    /// shared components. A selection stores the occurrence indices and
    /// creating feature, independent of display names and sibling order.
    ///
    /// # Errors
    /// A component occurrence cannot be resolved.
    pub fn from_design(design: &Design) -> DesignResult<Self> {
        let mut model = Self::new();
        let root = design.root_component_key();
        let keys = design.solid_body_keys();
        let owners = design.solid_body_components();
        let solids = design.solid_bodies();
        let mut placements = BTreeMap::new();
        placements.insert(root, vec![("root".to_string(), Rigid::IDENTITY)]);
        let mut groups = BTreeMap::<Ref, ModelEntity>::new();
        let mut ancestors = BTreeMap::new();
        for path in design.component_all_occurrences(root)? {
            let owner = design.occurrence_component(&path)?;
            let transform = placement(&design.occurrence_transform2(&path)?);
            let mut prefix = String::from("root");
            for n in path.indices() {
                prefix.push_str(&format!("/{n}"));
            }
            ancestors.insert(prefix.clone(), owner.index());
            placements
                .entry(owner)
                .or_default()
                .push((prefix, transform));
        }
        for (index, body) in solids.iter().enumerate() {
            let Some(owner) = owners.get(index) else {
                continue;
            };
            let Some(instances) = placements.get(owner) else {
                continue;
            };
            let source = keys.get(&index).map_or_else(
                || format!("solid-{index}"),
                |key| format!("{}-{}", key.source(), key.ordinal()),
            );
            for (prefix, transform) in instances {
                let path = format!("{prefix}/body/{source}");
                let r = model.add_placed_body(&path, body, *transform);
                model
                    .solid_instances
                    .entry(index)
                    .or_default()
                    .push(r.clone());
                let local = body.bounding_box();
                let corners = std::array::from_fn::<_, 8, _>(|idx| {
                    Point3::from(transform.apply(std::array::from_fn(|axis| {
                        if idx & (1 << axis) == 0 {
                            local.min.as_array()[axis]
                        } else {
                            local.max.as_array()[axis]
                        }
                    })))
                });
                model.entities.get_mut(&r).expect("registered").bounding_box =
                    BoundingBox3::from_points(&corners);
                let mut ancestor = prefix.as_str();
                while let Some((parent, _)) = ancestor.rsplit_once('/') {
                    groups
                        .entry(Ref::new(Kind::Occurrence, ancestor))
                        .or_default()
                        .bodies
                        .push(r.clone());
                    let component = ancestors[ancestor];
                    groups
                        .entry(Ref::new(Kind::Component, format!("component/{component}")))
                        .or_default()
                        .bodies
                        .push(r.clone());
                    ancestor = parent;
                }
                groups
                    .entry(Ref::new(Kind::Component, "root"))
                    .or_default()
                    .bodies
                    .push(r);
            }
        }
        for (owner, instances) in placements {
            for key in design.component_entries(owner)? {
                if design.entry_kind(key) != Some(EntryKind::Sketch)
                    || design.is_suppressed(key)?
                    || design.is_rolled_back(key)?
                {
                    continue;
                }
                let Ok(shapes) = design.sketch_shapes(key) else {
                    continue;
                };
                let curves = design.sketch_curves(key)?;
                for (prefix, pose) in &instances {
                    let path = format!("{prefix}/sketch/{}", key.index());
                    model.sketch_geometry(
                        &path,
                        &shapes,
                        *pose,
                        curves.iter().map(|&(id, index, _, _)| (id, index)),
                    );
                }
            }
        }
        model.entities.extend(groups);
        model.revision = design.state_revision();
        Ok(model)
    }

    /// Adds the manufacturing models of nest sheets: their bodies and sketches, and an entity
    /// for each whole model. They stand apart from the design's own entities.
    pub(crate) fn add_sheet_models(&mut self, design: &Design, sheets: &[SheetModel]) {
        for sheet in sheets {
            let root = sheet_model_path(&sheet.id);
            let geometry = sheet.geometry(design);
            let bodies: Vec<_> = geometry
                .bodies
                .iter()
                .enumerate()
                .map(|(i, (_, body))| self.add_brep_body(&format!("{root}/body/{i}"), body))
                .collect();
            for (i, (_, curves)) in geometry.sketches.iter().enumerate() {
                let path = format!("{root}/sketch/{i}");
                let points: Vec<_> = curves.iter().flatten().copied().collect();
                for (j, curve) in curves.iter().enumerate() {
                    self.insert(
                        Ref::new(Kind::SketchCurve, format!("{path}/curve/{j}")),
                        ModelEntity {
                            bounding_box: BoundingBox3::from_points(curve),
                            curve: curve.clone(),
                            ..Default::default()
                        },
                    );
                }
                self.insert(
                    Ref::new(Kind::Sketch, path),
                    ModelEntity {
                        bounding_box: BoundingBox3::from_points(&points),
                        ..Default::default()
                    },
                );
            }
            self.sheet_models
                .insert(sheet.id.clone(), std::sync::Arc::new(geometry));
            self.insert(
                Ref::new(Kind::ManufacturingModel, root),
                ModelEntity {
                    bodies,
                    ..Default::default()
                },
            );
        }
        self.revision = design.state_revision();
    }

    /// The evaluated geometry of a nest sheet's manufacturing model.
    #[must_use]
    pub fn sheet_model_geometry(
        &self,
        id: &str,
    ) -> Option<&std::sync::Arc<crate::nesting::sheet_model::ModelGeometry>> {
        self.sheet_models.get(id)
    }

    /// The bodies of a nest sheet's manufacturing model, in the order its geometry lists them.
    #[must_use]
    pub fn sheet_model_bodies(&self, id: &str) -> &[Ref] {
        self.entities
            .get(&Ref::new(Kind::ManufacturingModel, sheet_model_path(id)))
            .map_or(&[], |e| e.bodies.as_slice())
    }

    /// Placed manufacturing bodies corresponding to one slot in the evaluated
    /// design. Shared components can produce several candidates.
    #[must_use]
    pub fn solid_instances(&self, slot: usize) -> &[Ref] {
        self.solid_instances.get(&slot).map_or(&[], Vec::as_slice)
    }

    /// Resolve one viewport face or edge on a placed setup body.
    #[must_use]
    pub fn solid_boundary(&self, body: &Ref, kind: Kind, index: usize) -> Option<Ref> {
        if body.kind != Kind::BRepBody || !self.entities.contains_key(body) {
            return None;
        }
        let label = match kind {
            Kind::BRepFace => "face",
            Kind::BRepEdge => "edge",
            _ => return None,
        };
        let key = Ref::new(kind, format!("{}/{label}/{index}", body.path));
        self.entities.contains_key(&key).then_some(key)
    }

    /// References of the design available for setup models and geometry selections. The
    /// entities of nest sheets' models are left out.
    pub fn entities_of_kind(&self, kind: Kind) -> impl Iterator<Item = &Ref> {
        self.entities
            .keys()
            .filter(move |e| e.kind == kind && !e.path.starts_with(SHEET_MODELS))
    }

    // Sketch collections keep the original curve id across deletions. The
    // creation index is only used to look up the current sampled geometry.
    fn sketch_geometry(
        &mut self,
        path: &str,
        shapes: &SketchShapes,
        pose: Rigid,
        ids: impl Iterator<Item = (usize, usize)>,
    ) {
        let to_world = |xy| Point3::from(pose.apply(shapes.plane.to_world(xy)));
        let normal = Vector3::from(pose.apply_vector(shapes.plane.normal()));
        let mut bounds = None::<BoundingBox3>;
        for (id, slot) in ids {
            let Some(curve) = shapes.curves.get(slot) else {
                continue;
            };
            let points = match curve {
                SketchCurve::Line { start, end } => vec![*start, *end],
                SketchCurve::Polyline(ps) => ps.clone(),
                SketchCurve::Circle { center, radius } => {
                    let mut ps = ProfileLoop::Circle {
                        center: *center,
                        radius: *radius,
                    }
                    .points();
                    ps.push(ps[0]);
                    ps
                }
            };
            let curve: Vec<_> = points.into_iter().map(to_world).collect();
            let Some(bb) = BoundingBox3::from_points(&curve) else {
                continue;
            };
            if let Some(b) = &mut bounds {
                b.combine(&bb);
            } else {
                bounds = Some(bb);
            }
            self.insert(
                Ref::new(Kind::SketchCurve, format!("{path}/curve/{id}")),
                ModelEntity {
                    bounding_box: Some(bb),
                    curve,
                    ..Default::default()
                },
            );
        }
        // A shared profile edge has material on both sides. Keep the loops
        // of the bounded sketch regions only once, even for concentric profiles.
        let mut outlines = Vec::new();
        if normal.z.abs() > 1. - 1e-10 {
            // A nested profile is also the outer ring of the region inside it.
            // Visit holes first so their winding is independent of profile order.
            let mut unique = std::collections::BTreeSet::new();
            let holes = shapes
                .profiles
                .iter()
                .flat_map(|p| &p.voids)
                .map(|v| (v, false));
            for (ring, outer) in holes.chain(shapes.profiles.iter().map(|p| (&p.outer, true))) {
                let mut vertices = ring.points();
                if vertices.len() < 3 {
                    continue;
                }
                let mut key: Vec<_> = vertices.iter().map(|p| p.map(f64::to_bits)).collect();
                key.sort_unstable();
                if !unique.insert(key) {
                    continue;
                }
                let mut outline = PlanarLoop {
                    z: to_world(vertices[0]).z,
                    points: vertices
                        .drain(..)
                        .map(|p| {
                            let q = to_world(p);
                            (q.x, q.y)
                        })
                        .collect(),
                };
                if (outline.signed_area() > 0.) != outer {
                    outline.points.reverse();
                }
                outlines.push(outline);
            }
            outlines.sort_by(|a, b| b.signed_area().total_cmp(&a.signed_area()));
        }
        self.insert(
            Ref::new(Kind::Sketch, path),
            ModelEntity {
                bounding_box: bounds,
                loops: outlines,
                normal: Some(normal),
                ..Default::default()
            },
        );
    }

    pub(super) fn subentities(&mut self, body: &BRepBody, prefix: &str, pose: Rigid) {
        let topo = body.topology();
        let settings = FaceSettings {
            surface_tol: 0.001,
            normal_tol: 5.,
            max_edge_length: 0.,
            grid_aspect_ratio: 0.,
        };
        let Ok(edges) = edge_points(body, &settings) else {
            return;
        };
        let points: std::collections::HashMap<_, _> = edges
            .into_iter()
            .map(|(id, pts)| {
                (
                    id,
                    pts.into_iter()
                        .map(|p| Point3::from(pose.apply(p.point.as_array())))
                        .collect::<Vec<_>>(),
                )
            })
            .collect();
        for edge in body.edges() {
            let index = edge.index();
            let Some(curve) = points.get(&edge) else {
                continue;
            };
            self.insert(
                Ref::new(Kind::BRepEdge, format!("{prefix}/edge/{index}")),
                ModelEntity {
                    bounding_box: BoundingBox3::from_points(curve),
                    curve: curve.clone(),
                    ..ModelEntity::default()
                },
            );
        }
        for id in body.faces() {
            let index = id.index();
            let Some(face) = body.face(id) else {
                continue;
            };
            let Surface::Plane(plane) = &face.surface else {
                continue;
            };
            let sign = if body.is_param_reversed(id) { -1. } else { 1. };
            let normal = Vector3::from(pose.apply_vector((plane.normal() * sign).as_array()));
            let mut loops = Vec::new();
            let mut boundary = vec![];
            for &key in &face.loops {
                let mut ring = vec![];
                let mut complete = true;
                for &co in topo.loop_coedges(key) {
                    let Some(run) = topo.coedge(co) else {
                        complete = false;
                        break;
                    };
                    let Some(pts) = points.get(&run.edge) else {
                        if topo.edge(run.edge).is_some_and(|e| e.curve.is_none()) {
                            continue;
                        }
                        complete = false;
                        break;
                    };
                    if run.forward {
                        ring.extend(pts.iter().take(pts.len().saturating_sub(1)).copied());
                    } else {
                        ring.extend(pts.iter().rev().take(pts.len().saturating_sub(1)).copied());
                    }
                }
                if !complete || ring.len() < 3 {
                    loops.clear();
                    boundary.clear();
                    break;
                }
                boundary.extend_from_slice(&ring);
                if normal.z.abs() > 1. - 1e-10 {
                    let mut outline = PlanarLoop {
                        z: ring[0].z,
                        points: ring.iter().map(|p| (p.x, p.y)).collect(),
                    };
                    let outer = cw_topology::loops::loop_is_outer(topo, key);
                    if (outline.signed_area() > 0.) != outer {
                        outline.points.reverse();
                    }
                    loops.push(outline);
                }
            }
            loops.sort_by(|a, b| b.signed_area().total_cmp(&a.signed_area()));
            self.insert(
                Ref::new(Kind::BRepFace, format!("{prefix}/face/{index}")),
                ModelEntity {
                    normal: Some(normal),
                    loops,
                    bounding_box: BoundingBox3::from_points(&boundary),
                    ..ModelEntity::default()
                },
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::DesignModel;
    use cw_design::{
        geometry::{PrimitiveShape, SketchPlane},
        types::translation,
    };

    #[test]
    fn sketch_loops_and_curve_ids_follow_the_plane_and_timeline() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let frame = SketchPlane {
            origin: [5., 1., 2.],
            x_axis: [0., 1., 0.],
            y_axis: [-1., 0., 0.],
        };
        let key = d.add_sketch_on_frame(None, frame)?;
        d.add_sketch_two_point_rectangle(key, [0., 0.], [2., 4.])?;
        let m = InMemoryModel::from_design(&d)?;
        let sketch = m.entities_of_kind(Kind::Sketch).next().unwrap();
        let ring = &m.planar_loops(sketch).unwrap()[0];
        assert!((ring.z - 2.).abs() < 1e-9 && (ring.signed_area() - 8.).abs() < 1e-9);
        let id = d.sketch_curves(key)?[0].0;
        let first = &Ref::new(Kind::SketchCurve, format!("{}/curve/{id}", sketch.path));
        assert_eq!(
            m.curve_points(first).unwrap(),
            [Point3::new(5., 1., 2.), Point3::new(5., 3., 2.)]
        );
        assert_eq!(m.entities_of_kind(Kind::SketchCurve).count(), 4);
        d.undo()?;
        let before = InMemoryModel::from_design(&d)?;
        assert!(before.contains(sketch));
        assert!(!before.contains(first));
        d.redo()?;
        assert!(InMemoryModel::from_design(&d)?.contains(first));
        Ok(())
    }

    #[test]
    fn inner_profile_retains_its_winding_when_created_first() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let key = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_circle(key, [0.; 3], 1.)?;
        d.add_sketch_circle(key, [0.; 3], 2.)?;
        let m = InMemoryModel::from_design(&d)?;
        let sketch = m.entities_of_kind(Kind::Sketch).next().unwrap();
        let rings = m.planar_loops(sketch).unwrap();
        assert_eq!(rings.len(), 2);
        assert!(rings[0].signed_area() > 12. && rings[1].signed_area() < -3.);
        Ok(())
    }

    #[test]
    fn nested_occurrences_keep_separate_geometry_on_edit_and_undo() -> DesignResult<()> {
        let mut design = Design::new_parametric();
        let root = design.root_component_key();
        let first = design.add_new_component(root, translation(4., 0., 0.))?;
        let owner = design.occurrence_component(first)?;
        let inner = design.add_new_component(owner, translation(0., 2., 0.))?;
        design.activate_occurrence(design.create_occurrence_for_assembly_context(inner, first)?)?;
        let feature = design.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["2 cm", "3 cm", "4 cm"],
            3,
        )?;
        design.add_existing_component(root, owner, translation(14., 0., 0.))?;
        let m = InMemoryModel::from_design(&design)?;
        let bodies: Vec<_> = m.entities_of_kind(Kind::BRepBody).collect();
        assert_eq!(bodies.len(), 2);
        assert_eq!(m.bodies_of(&Ref::new(Kind::Component, "root")).len(), 2);
        assert_eq!(
            m.bodies_of(&Ref::new(
                Kind::Component,
                format!("component/{}", owner.index())
            ))
            .len(),
            2
        );
        let mut x = vec![];
        let occurrences = m.solid_instances(0);
        assert_eq!(occurrences.len(), 2);
        let first = m.entities_of_kind(Kind::BRepFace).next().unwrap();
        let face = first
            .path
            .rsplit('/')
            .next()
            .unwrap()
            .parse::<usize>()
            .unwrap();
        let one = m
            .solid_boundary(&occurrences[0], Kind::BRepFace, face)
            .unwrap();
        let two = m
            .solid_boundary(&occurrences[1], Kind::BRepFace, face)
            .unwrap();
        assert_ne!(one, two);
        assert!(
            m.solid_boundary(&occurrences[0], Kind::BRepFace, usize::MAX)
                .is_none()
        );
        assert!(m.solid_instances(1).is_empty());
        for body in &bodies {
            let bb = m.bounding_box(body).unwrap();
            x.push(bb.min.x);
            let (mesh, t) = m.print_mesh(body).unwrap();
            assert_eq!(mesh.faces.len(), 12);
            assert_eq!(t.t[1], 2.);
            let mesh_bounds = BoundingBox3::from_points(&mesh.nodes).unwrap();
            assert_eq!(mesh_bounds, bb);
        }
        assert!(((x[0] - x[1]).abs() - 10.).abs() < 1e-9);
        assert_eq!(m.entities_of_kind(Kind::BRepEdge).count(), 24);
        let mut top = 0;
        for face in m.entities_of_kind(Kind::BRepFace) {
            if m.planar_normal(face).unwrap().z > 0.99 {
                let outline = m.planar_loops(face).unwrap();
                assert!((outline[0].signed_area() - 6.).abs() < 1e-9);
                top += 1;
            }
        }
        assert_eq!(top, 2);
        design.set_parameter_value(design.entry_parameters(feature)[0], 5.)?;
        let changed = InMemoryModel::from_design(&design)?;
        assert_ne!(changed.revision(), m.revision());
        for body in &bodies {
            assert!((changed.bounding_box(body).unwrap().size().x - 5.).abs() < 1e-9);
        }
        design.undo()?;
        let restored = InMemoryModel::from_design(&design)?;
        for body in bodies {
            assert_eq!(restored.bounding_box(body), m.bounding_box(body));
        }
        Ok(())
    }
}
