//! The Inspect commands that read the bodies: Measure (the length of an edge, the area
//! of a face, the position of a vertex, and the distance between two of them), Center of
//! Mass (the volume and centroid of the selected bodies, or of all of them) and
//! Interference (the volume each pair of bodies shares). They run in the command dialog
//! palette and change nothing in the design.

use cw_brep::{BRepBody, BRepEntity, BooleanType, TemporaryBRepManager};
use cw_math::{Matrix4, Point3, Vector3};
use eframe::egui;

use crate::bodies::BodyMeshes;
use crate::shell::Shell;

/// The commands this module runs.
pub const IDS: [&str; 3] = [
    "MeasureCommand",
    "FusionCenterOfMassCommand",
    "InterferenceCheckCommand",
];

type Placements = Vec<Vec<[f64; 16]>>;
type Overlaps = Vec<(usize, usize, f64)>;

/// An interference computation belongs to one revision and one set of
/// placements. Camera changes can reuse it without rerunning the booleans.
#[derive(Clone, Debug)]
pub struct InterferenceReport {
    revision: u64,
    placements: Placements,
    overlaps: Overlaps,
}

#[derive(Clone, Debug)]
pub enum InspectDialog {
    Measure,
    CenterOfMass,
    Interference(Option<InterferenceReport>),
}

impl Shell {
    /// Opens the dialog of `id` when it is one of [`IDS`]; returns whether it was.
    pub(crate) fn run_inspect_command(&mut self, id: &str) -> bool {
        self.inspect_dialog = Some(match id {
            "MeasureCommand" => InspectDialog::Measure,
            "FusionCenterOfMassCommand" => InspectDialog::CenterOfMass,
            "InterferenceCheckCommand" => InspectDialog::Interference(None),
            _ => return false,
        });
        true
    }

    /// Draws the open inspect dialog in the command dialog palette.
    pub(crate) fn inspect_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.inspect_dialog.take() else {
            return;
        };
        let unit = crate::grid_dialogs::active_unit(self).unit();
        // Values are kept in centimetres; shown in the design's length unit.
        let per_cm = unit.from_internal(1.0);
        let len = |v: f64| format!("{} {unit}", short(v * per_cm));
        let area = |v: f64| format!("{} {unit}^2", short(v * per_cm * per_cm));
        let volume = |v: f64| format!("{} {unit}^3", short(v * per_cm * per_cm * per_cm));
        let point = |p: [f64; 3]| {
            format!(
                "{}, {}, {} {unit}",
                short(p[0] * per_cm),
                short(p[1] * per_cm),
                short(p[2] * per_cm)
            )
        };
        let picked: Vec<_> = self
            .app
            .documents
            .active()
            .map(|d| {
                d.selection
                    .iter()
                    .map(|s| (s.entity.id().to_owned(), s.point))
                    .collect()
            })
            .unwrap_or_default();
        let bodies = self.selected_bodies();
        let title = crate::labels::label(match dialog {
            InspectDialog::Measure => "MeasureCommand",
            InspectDialog::CenterOfMass => "FusionCenterOfMassCommand",
            InspectDialog::Interference(_) => "InterferenceCheckCommand",
        });
        let mut rows: Vec<(String, String)> = Vec::new();
        match &mut dialog {
            InspectDialog::Measure => {
                let meshes = self.body_meshes();
                let items: Vec<Item> = picked
                    .iter()
                    .filter_map(|(id, point)| item(&meshes, id, *point))
                    .take(2)
                    .collect();
                for (k, it) in items.iter().enumerate() {
                    let n = if items.len() > 1 {
                        format!(" {}", k + 1)
                    } else {
                        String::new()
                    };
                    match it {
                        Item::Edge(points) => {
                            rows.push((format!("Length{n}"), len(length(points))))
                        }
                        Item::Face(tris) => rows.push((format!("Area{n}"), area(tri_area(tris)))),
                        Item::Vertex(p) => rows.push((format!("Position{n}"), point(xyz(*p)))),
                    }
                }
                if let [a, b] = items.as_slice() {
                    rows.push(("Distance".to_owned(), len(min_distance(a, b))));
                }
            }
            InspectDialog::CenterOfMass => {
                let (v, c) = self.selection_properties(&bodies);
                rows.push(("Volume".to_owned(), volume(v)));
                if v > 0.0 {
                    rows.push(("Center of Mass".to_owned(), point(c)));
                }
            }
            InspectDialog::Interference(report) => {
                if report.as_ref().is_some_and(|r| !self.current(r)) {
                    *report = None;
                }
                if let Some(r) = report {
                    for &(a, b, v) in &r.overlaps {
                        rows.push((format!("Body {} / Body {}", a + 1, b + 1), volume(v)));
                    }
                    if rows.is_empty() {
                        rows.push(("Interference".to_owned(), "None".to_owned()));
                    }
                }
            }
        }
        let (mut close, mut compute) = (false, false);
        egui::Window::new(egui::RichText::new(title.to_uppercase()).size(11.0))
            .id(egui::Id::unique("inspect-dialog"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                egui::Grid::new("inspect-fields")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        ui.label("Selection");
                        ui.label(if picked.is_empty() {
                            "Select".to_owned()
                        } else {
                            format!("{} selected", picked.len())
                        });
                        ui.end_row();
                        for (k, v) in &rows {
                            ui.label(k);
                            ui.label(v);
                            ui.end_row();
                        }
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    close |= ui.button("Close").clicked();
                    if matches!(dialog, InspectDialog::Interference(_)) {
                        compute |= ui.button("Compute").clicked();
                    }
                });
            });
        if close || ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.inspect_dialog = None;
            return;
        }
        if compute {
            dialog = InspectDialog::Interference(self.interferences());
        }
        self.inspect_dialog = Some(dialog);
    }

    fn inspection_placements(&mut self) -> Placements {
        let paths: Vec<_> = self
            .selected_nodes()
            .into_iter()
            .filter_map(|n| match n.kind {
                crate::browser::NodeKind::Occurrence(p) => Some(p),
                _ => None,
            })
            .collect();
        let raw = self.raw_body_meshes();
        self.visible_placements(&raw, &paths)
    }

    /// Evaluate each source solid once. Rigid occurrences keep their prototype's
    /// volume and density, with the first moment transformed into assembly space.
    fn selection_properties(&mut self, selected: &[usize]) -> (f64, [f64; 3]) {
        let places = self.inspection_placements();
        let Some(doc) = self.app.documents.active() else {
            return (0., [0.; 3]);
        };
        let d = doc.design();
        let keys = d.solid_body_keys();
        let owners = d.solid_body_components();
        let mut total = 0.;
        let mut mass = 0.;
        let mut first = Vector3::ZERO;
        let mut densities = std::collections::BTreeMap::new();
        for (i, (body, poses)) in d.solid_bodies().iter().zip(places).enumerate() {
            if poses.is_empty() || (!selected.is_empty() && !selected.contains(&i)) {
                continue;
            }
            let Ok(properties) = body.mass_properties(1e-6) else {
                continue;
            };
            let volume = properties.volume.abs();
            if volume <= 0. {
                continue;
            }
            let material = keys
                .get(&i)
                .and_then(|k| d.body_material(*k).ok())
                .filter(|s| !s.is_empty())
                .or_else(|| d.component_material(owners[i]).ok())
                .unwrap_or_default();
            let density = *densities.entry(material.clone()).or_insert_with(|| {
                crate::materials::simulation_material(&material)
                    .map(|m| m.density())
                    .filter(|v| v.is_finite() && *v > 0.)
                    .unwrap_or(1.)
            });
            for pose in poses {
                let Ok(matrix) = Matrix4::from_array(&pose) else {
                    continue;
                };
                let center = matrix.transform_point(properties.centroid);
                let weight = volume * density;
                total += volume;
                mass += weight;
                first += (center - Point3::ORIGIN) * weight;
            }
        }
        (
            total,
            if mass > 0. {
                xyz(Point3::ORIGIN + first * (1. / mass))
            } else {
                [0.; 3]
            },
        )
    }

    /// The volume each pair of visible instances shares, in cubic centimetres.
    fn interferences(&mut self) -> Option<InterferenceReport> {
        let placements = self.inspection_placements();
        let doc = self.app.documents.active()?;
        let revision = doc.design().state_revision();
        let manager = TemporaryBRepManager::get();
        let solids = doc.design().solid_bodies();
        let mut bodies = Vec::new();
        for (solid, poses) in solids.iter().zip(&placements) {
            for pose in poses {
                let Ok(matrix) = Matrix4::from_array(pose) else {
                    continue;
                };
                let Ok(mut placed) = manager.copy(BRepEntity::Body(solid)) else {
                    continue;
                };
                if matrix == Matrix4::IDENTITY
                    || manager
                        .transform(Some(&mut placed), Some(matrix))
                        .unwrap_or(false)
                {
                    bodies.push(placed);
                }
            }
        }
        Some(InterferenceReport {
            revision,
            placements,
            overlaps: overlaps(&bodies),
        })
    }

    fn current(&mut self, report: &InterferenceReport) -> bool {
        self.app
            .documents
            .active()
            .is_some_and(|d| d.design().state_revision() == report.revision)
            && self.inspection_placements() == report.placements
    }
}
fn overlaps(bodies: &[BRepBody]) -> Vec<(usize, usize, f64)> {
    let bounds: Vec<_> = bodies.iter().map(BRepBody::bounding_box).collect();
    let mut out = Vec::new();
    for i in 0..bodies.len() {
        for j in i + 1..bodies.len() {
            if !bounds[i].intersects(&bounds[j]) {
                continue;
            }
            let mut shared = bodies[i].clone();
            if TemporaryBRepManager::get()
                .boolean_operation(
                    Some(&mut shared),
                    Some(&bodies[j]),
                    BooleanType::Intersection.to_raw(),
                )
                .is_err()
                || shared.faces().is_empty()
            {
                continue;
            }
            let Ok(v) = shared.volume(1e-6) else { continue };
            if v > 1e-9 {
                out.push((i, j, v));
            }
        }
    }
    out
}

/// A measured entity's geometry.
enum Item {
    Edge(Vec<Point3>),
    Face(Vec<[Point3; 3]>),
    Vertex(Point3),
}

fn item(meshes: &BodyMeshes, id: &str, pick: Option<[f64; 3]>) -> Option<Item> {
    let mut parts = id.split(':');
    let kind = parts.next()?;
    let b: usize = parts.next()?.parse().ok()?;
    let n: usize = parts.next()?.parse().ok()?;
    let candidates: Vec<_> = match kind {
        "edge" => meshes
            .edges
            .iter()
            .enumerate()
            .filter(|(i, _)| meshes.edge_bodies[*i] == b && meshes.edge_ids[*i] == n)
            .map(|(_, e)| Item::Edge(e.clone()))
            .collect(),
        "face" => meshes
            .faces
            .iter()
            .filter(|f| f.body == b && f.face == n)
            .map(|f| Item::Face(f.triangles.clone()))
            .collect(),
        "vertex" => meshes
            .vertices
            .iter()
            .enumerate()
            .filter(|(i, _)| meshes.vertex_bodies[*i] == b && meshes.vertex_ids[*i] == n)
            .map(|(_, p)| Item::Vertex(*p))
            .collect(),
        _ => return None,
    };
    if let Some([x, y, z]) = pick
        && candidates.len() > 1
    {
        let hit = Item::Vertex(Point3::new(x, y, z));
        return candidates
            .into_iter()
            .min_by(|a, b| min_distance(a, &hit).total_cmp(&min_distance(b, &hit)));
    }
    candidates.into_iter().next()
}

fn xyz(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn sub(a: Point3, b: Point3) -> Vector3 {
    Vector3::new(a.x - b.x, a.y - b.y, a.z - b.z)
}

fn length(points: &[Point3]) -> f64 {
    points.windows(2).map(|w| sub(w[1], w[0]).length()).sum()
}

fn tri_area(tris: &[[Point3; 3]]) -> f64 {
    tris.iter()
        .map(|t| sub(t[1], t[0]).cross(sub(t[2], t[0])).length() / 2.0)
        .sum()
}

/// Closest distance on the displayed polylines and triangles. The minimum
/// can be interior to an edge or a face even when every vertex is far away.
fn min_distance(a: &Item, b: &Item) -> f64 {
    let mut best = f64::INFINITY;
    for left in a.elements() {
        for right in b.elements() {
            best = best.min(left.distance(right));
            if best == 0. {
                return 0.;
            }
        }
    }
    best
}
#[derive(Clone, Copy)]
enum Element {
    Point(Point3),
    Segment([Point3; 2]),
    Triangle([Point3; 3]),
}
impl Item {
    fn elements(&self) -> impl Iterator<Item = Element> + '_ {
        let count = match self {
            Self::Vertex(_) => 1,
            Self::Edge(e) => e.len().saturating_sub(1),
            Self::Face(t) => t.len(),
        };
        (0..count).map(|i| match self {
            Self::Vertex(p) => Element::Point(*p),
            Self::Edge(e) => Element::Segment([e[i], e[i + 1]]),
            Self::Face(t) => Element::Triangle(t[i]),
        })
    }
}
impl Element {
    fn distance(self, other: Self) -> f64 {
        use Element::{Point, Segment, Triangle};
        match (self, other) {
            (Point(a), Point(b)) => a.distance_to(b),
            (Point(p), Segment(e)) | (Segment(e), Point(p)) => point_segment(p, e),
            (Point(p), Triangle(f)) | (Triangle(f), Point(p)) => point_triangle(p, f),
            (Segment(a), Segment(b)) => segment_pair(a, b),
            (Segment(e), Triangle(f)) | (Triangle(f), Segment(e)) => segment_face(e, f),
            (Triangle(a), Triangle(b)) => edges(a)
                .into_iter()
                .map(|e| segment_face(e, b))
                .chain(edges(b).into_iter().map(|e| segment_face(e, a)))
                .fold(f64::INFINITY, f64::min),
        }
    }
}
fn edges([a, b, c]: [Point3; 3]) -> [[Point3; 2]; 3] {
    [[a, b], [b, c], [c, a]]
}

fn point_segment(p: Point3, [a, b]: [Point3; 2]) -> f64 {
    let axis = b - a;
    let square = axis.length_squared();
    if square == 0. {
        return a.distance_to(p);
    }
    let t = ((p - a).dot(axis) / square).clamp(0., 1.);
    p.distance_to(a + axis * t)
}

fn segment_pair([a, b]: [Point3; 2], [c, d]: [Point3; 2]) -> f64 {
    let (u, v) = (b - a, d - c);
    let n = u.cross(v);
    let det = n.length_squared();
    if det > 0. {
        let delta = c - a;
        let s = delta.cross(v).dot(n) / det;
        let t = delta.cross(u).dot(n) / det;
        if (0.0..=1.).contains(&s) && (0.0..=1.).contains(&t) {
            return (a + u * s).distance_to(c + v * t);
        }
    }
    point_segment(a, [c, d])
        .min(point_segment(b, [c, d]))
        .min(point_segment(c, [a, b]))
        .min(point_segment(d, [a, b]))
}

fn point_triangle(p: Point3, face: [Point3; 3]) -> f64 {
    let [a, b, c] = face;
    let n = (b - a).cross(c - a);
    if n.length_squared() > 0.
        && edges(face)
            .iter()
            .all(|&[x, y]| (y - x).cross(p - x).dot(n) >= 0.)
    {
        return (p - a).dot(n).abs() / n.length();
    }
    edges(face)
        .into_iter()
        .map(|edge| point_segment(p, edge))
        .fold(f64::INFINITY, f64::min)
}

fn segment_face([a, b]: [Point3; 2], face: [Point3; 3]) -> f64 {
    if crate::bodies::ray_triangle(a, b - a, &face).is_some_and(|t| t <= 1.) {
        return 0.;
    }
    let ends = point_triangle(a, face).min(point_triangle(b, face));
    edges(face)
        .into_iter()
        .map(|edge| segment_pair([a, b], edge))
        .fold(ends, f64::min)
}

/// A value with at most three decimals and no trailing zeros.
fn short(v: f64) -> String {
    let s = format!("{v:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".to_owned()
    } else {
        s.to_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        app::Application,
        selection::{EntityRef, Selection},
    };
    use cw_design::{
        geometry::{BodyOperation, PrimitiveShape, SketchPlane},
        types::translation,
    };

    #[test]
    fn measure_includes_edge_and_face_interiors() {
        let p = Point3::new;
        let face = Item::Face(vec![[p(0., 0., 0.), p(4., 0., 0.), p(0., 4., 0.)]]);
        let above = Item::Vertex(p(0.25, 0.5, 3.));
        assert!((min_distance(&above, &face) - 3.).abs() < 1e-12);
        let chord = Item::Edge(vec![p(1., 1., -2.), p(1., 1., 3.)]);
        assert!(min_distance(&face, &chord) < 1e-12);
        let cross = Item::Edge(vec![p(-1., 1., 2.), p(3., 1., 2.)]);
        assert!(min_distance(&chord, &cross) < 1e-12);
        let skew = Item::Edge(vec![p(-1., 2., 1.), p(3., 2., 1.)]);
        assert!((min_distance(&chord, &skew) - 1.).abs() < 1e-12);
        let beyond = Item::Vertex(p(3., 3., 0.));
        assert!((min_distance(&beyond, &face) - 2_f64.sqrt()).abs() < 1e-12);
        let flat = Item::Face(vec![[p(0., 0., 0.), p(1., 0., 0.), p(1., 0., 0.)]]);
        assert!((min_distance(&flat, &above) - 9.25_f64.sqrt()).abs() < 1e-12);
    }

    #[test]
    fn mass_measurement_and_interference_use_the_picked_occurrence_frame() {
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let root = d.root_component_key();
        let a = d.add_new_component(root, translation(10., 0., 0.)).unwrap();
        d.activate_occurrence(a).unwrap();
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["2 cm", "2 cm", "1 cm"],
            BodyOperation::NewBody.api_value(),
        )
        .unwrap();
        d.activate_root_component().unwrap();
        let c = d.occurrence_component(a).unwrap();
        let b = d
            .add_existing_component(root, c, translation(11., 0., 0.))
            .unwrap();
        let (volume, center) = ui.selection_properties(&[]);
        assert!((volume - 8.).abs() < 1e-8 && (center[0] - 10.5).abs() < 1e-8);
        let result = ui.interferences().unwrap();
        assert!(ui.current(&result));
        let overlap = &result.overlaps;
        assert_eq!(overlap.len(), 1);
        assert!((overlap[0].2 - 2.).abs() < 1e-7);
        let meshes = ui.body_meshes();
        let picked = xyz(meshes.vertices[1]);
        let id = format!("vertex:0:{}", meshes.vertex_ids[1]);
        let Item::Vertex(v) = item(&meshes, &id, Some(picked)).unwrap() else {
            unreachable!()
        };
        assert_eq!(xyz(v), picked);
        let path = cw_design::OccurrencePath::from(b);
        let doc = ui.app.documents.active_mut().unwrap();
        doc.selection.add(Selection::new(
            EntityRef::new("Occurrences", format!("{path:?}")),
            None,
        ));
        let (volume, center) = ui.selection_properties(&[]);
        assert!((volume - 4.).abs() < 1e-7 && (center[0] - 11.).abs() < 1e-7);
        assert!(!ui.current(&result));
        assert!(ui.interferences().unwrap().overlaps.is_empty());
    }
}
