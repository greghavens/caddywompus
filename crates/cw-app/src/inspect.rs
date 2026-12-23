//! The Inspect commands that read the bodies: Measure (the length of an edge, the area
//! of a face, the position of a vertex, and the distance between two of them), Center of
//! Mass (the volume and centroid of the selected bodies, or of all of them) and
//! Interference (the volume each pair of bodies shares). They run in the command dialog
//! palette and change nothing in the design.

use cw_brep::{BooleanType, TemporaryBRepManager};
use cw_math::{Point3, Vector3};
use eframe::egui;

use crate::bodies::BodyMeshes;
use crate::shell::Shell;

/// The commands this module runs.
pub const IDS: [&str; 3] = [
    "MeasureCommand",
    "FusionCenterOfMassCommand",
    "InterferenceCheckCommand",
];

/// An open inspect dialog.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InspectDialog {
    /// Measure.
    Measure,
    /// Center of Mass.
    CenterOfMass,
    /// Interference, with whether it has been computed.
    Interference {
        /// Whether Compute was pressed.
        computed: bool,
    },
}

impl Shell {
    /// Opens the dialog of `id` when it is one of [`IDS`]; returns whether it was.
    pub(crate) fn run_inspect_command(&mut self, id: &str) -> bool {
        self.inspect_dialog = Some(match id {
            "MeasureCommand" => InspectDialog::Measure,
            "FusionCenterOfMassCommand" => InspectDialog::CenterOfMass,
            "InterferenceCheckCommand" => InspectDialog::Interference { computed: false },
            _ => return false,
        });
        true
    }

    /// Draws the open inspect dialog in the command dialog palette.
    pub(crate) fn inspect_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.inspect_dialog else {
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
        let meshes = self.raw_body_meshes();
        let picked: Vec<String> = self
            .app
            .documents
            .active()
            .map(|d| {
                d.selection
                    .iter()
                    .map(|s| s.entity.id().to_owned())
                    .collect()
            })
            .unwrap_or_default();
        let bodies = self.selected_bodies();
        let title = crate::labels::label(match dialog {
            InspectDialog::Measure => "MeasureCommand",
            InspectDialog::CenterOfMass => "FusionCenterOfMassCommand",
            InspectDialog::Interference { .. } => "InterferenceCheckCommand",
        });
        let mut rows: Vec<(String, String)> = Vec::new();
        match dialog {
            InspectDialog::Measure => {
                let items: Vec<Item> = picked
                    .iter()
                    .filter_map(|id| item(&meshes, id))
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
                let chosen: Vec<usize> = if bodies.is_empty() {
                    let mut all: Vec<usize> = meshes.faces.iter().map(|f| f.body).collect();
                    all.dedup();
                    all
                } else {
                    bodies.clone()
                };
                let (v, c) = mass_properties(&meshes, &chosen);
                rows.push(("Volume".to_owned(), volume(v)));
                if v > 0.0 {
                    rows.push(("Center of Mass".to_owned(), point(c)));
                }
            }
            InspectDialog::Interference { computed } => {
                if computed {
                    for (a, b, v) in self.interferences() {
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
                    if matches!(dialog, InspectDialog::Interference { .. }) {
                        compute |= ui.button("Compute").clicked();
                    }
                });
            });
        if close || ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.inspect_dialog = None;
            return;
        }
        if compute {
            dialog = InspectDialog::Interference { computed: true };
        }
        self.inspect_dialog = Some(dialog);
    }

    /// The volume each pair of overlapping bodies shares (cm³), by body index.
    fn interferences(&self) -> Vec<(usize, usize, f64)> {
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        let bodies = doc.design().solid_bodies();
        let mut out = Vec::new();
        for i in 0..bodies.len() {
            for j in i + 1..bodies.len() {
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
                let m = BodyMeshes::build(std::slice::from_ref(&shared));
                let (v, _) = mass_properties(&m, &[0]);
                if v > 1e-9 {
                    out.push((i, j, v));
                }
            }
        }
        out
    }
}

/// A measured entity's geometry.
enum Item {
    Edge(Vec<Point3>),
    Face(Vec<[Point3; 3]>),
    Vertex(Point3),
}

fn item(meshes: &BodyMeshes, id: &str) -> Option<Item> {
    let mut parts = id.split(':');
    let kind = parts.next()?;
    let b: usize = parts.next()?.parse().ok()?;
    let n: usize = parts.next()?.parse().ok()?;
    match kind {
        "edge" => (0..meshes.edges.len())
            .find(|i| meshes.edge_bodies[*i] == b && meshes.edge_ids[*i] == n)
            .map(|i| Item::Edge(meshes.edges[i].clone())),
        "face" => meshes
            .faces
            .iter()
            .find(|f| f.body == b && f.face == n)
            .map(|f| Item::Face(f.triangles.clone())),
        "vertex" => (0..meshes.vertices.len())
            .find(|i| meshes.vertex_bodies[*i] == b && meshes.vertex_ids[*i] == n)
            .map(|i| Item::Vertex(meshes.vertices[i])),
        _ => None,
    }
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

/// Sample points of a measured entity: edge points, triangle corners and centres, or the
/// vertex.
fn samples(it: &Item) -> Vec<Point3> {
    match it {
        Item::Edge(p) => p.clone(),
        Item::Vertex(p) => vec![*p],
        Item::Face(tris) => tris
            .iter()
            .flat_map(|t| {
                let c = Point3::new(
                    (t[0].x + t[1].x + t[2].x) / 3.0,
                    (t[0].y + t[1].y + t[2].y) / 3.0,
                    (t[0].z + t[1].z + t[2].z) / 3.0,
                );
                [t[0], t[1], t[2], c]
            })
            .collect(),
    }
}

/// The smallest distance between the sample points of two entities, also to the segments
/// of an edge.
fn min_distance(a: &Item, b: &Item) -> f64 {
    let (pa, pb) = (samples(a), samples(b));
    let mut best = f64::INFINITY;
    for p in &pa {
        for q in &pb {
            best = best.min(sub(*p, *q).length());
        }
    }
    let segment = |p: Point3, s: &[Point3]| {
        s.windows(2)
            .map(|w| {
                let d = sub(w[1], w[0]);
                let l2 = d.dot(d);
                let t = if l2 > 0.0 {
                    (sub(p, w[0]).dot(d) / l2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let x = Point3::new(w[0].x + d.x * t, w[0].y + d.y * t, w[0].z + d.z * t);
                sub(p, x).length()
            })
            .fold(f64::INFINITY, f64::min)
    };
    if let Item::Edge(e) = b {
        for p in &pa {
            best = best.min(segment(*p, e));
        }
    }
    if let Item::Edge(e) = a {
        for q in &pb {
            best = best.min(segment(*q, e));
        }
    }
    best
}

/// The volume (cm³) and centroid of bodies from their closed face meshes.
fn mass_properties(meshes: &BodyMeshes, bodies: &[usize]) -> (f64, [f64; 3]) {
    let (mut v, mut c) = (0.0, [0.0; 3]);
    for face in meshes.faces.iter().filter(|f| bodies.contains(&f.body)) {
        for t in &face.triangles {
            let (a, b, d) = (t[0], t[1], t[2]);
            // The signed volume of the tetrahedron from the origin.
            let w = (a.x * (b.y * d.z - b.z * d.y) - a.y * (b.x * d.z - b.z * d.x)
                + a.z * (b.x * d.y - b.y * d.x))
                / 6.0;
            v += w;
            c[0] += w * (a.x + b.x + d.x) / 4.0;
            c[1] += w * (a.y + b.y + d.y) / 4.0;
            c[2] += w * (a.z + b.z + d.z) / 4.0;
        }
    }
    if v.abs() > 1e-12 {
        c = c.map(|k| k / v);
    }
    (v.abs(), c)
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
