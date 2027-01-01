//! Edit Sketch, Edit Feature and Edit Profile Sketch: a finished sketch opens again, and
//! a feature's dialog opens again with the inputs the feature has.
//!
//! While a feature is edited the timeline stands just before it, so its inputs can be
//! picked. The dialog is the one that creates the feature: its fields hold the feature's
//! expressions as typed, and the selection holds the entities the feature was made from.
//! An input the design no longer shows as an entity (a plane or axis stored by its
//! coordinates, with nothing there now) stays in use until another one is selected. OK
//! changes the feature in place; Cancel, Escape or undo leave it as it was; starting
//! another command takes the inputs like OK when they are valid.

use cw_design::construction::ConstructionKind;
use cw_design::geometry::{
    BodyOperation, BodyPattern, FeatureGeometry, PathSection, PatternGuide, SketchPlane,
};
use cw_design::types::EntryKind;
use cw_design::{Design, EntryKey, PatternInput};

use crate::body_cmds::{BodyDialog, MoveType};
use crate::documents::DocId;
use crate::modeling::{FeatureDialog, curve_id, edge_id, face_id, profile_id};
use crate::selection::{EntityRef, Selection};
use crate::shell::{Shell, timeline_entity_id};
use crate::viewport::{self, Source};

/// The commands this module runs.
pub const IDS: [&str; 6] = [
    "SketchActivate",
    "ProfileSketchActivate",
    "FusionEditDcFeatureProfileCommand",
    "EditFeatureCommand",
    "FusionEditFeatureCommand",
    "FusionEditDcFeatureCommand",
];

/// What a feature stores of an input by its coordinates alone. The dialog shows the entity
/// that lies there, which may be any of several: the feature was not given that one.
#[derive(Clone, Copy, Debug)]
enum Stored {
    /// A plane, or the place and outward normal of a face.
    Plane(SketchPlane),
    /// A point.
    Point([f64; 3]),
}

/// An axis or direction input of the edited feature.
#[derive(Clone, Debug)]
pub(crate) struct AxisInput {
    /// The selection that shows it, when there is one.
    pub(crate) pick: Option<Selection>,
    /// The point and direction the feature stores, when it stores no link.
    pub(crate) stored: Option<([f64; 3], [f64; 3])>,
}

/// The feature edit the open dialog belongs to.
#[derive(Clone, Debug)]
pub(crate) struct EditSession {
    /// The document edited.
    document: DocId,
    /// The feature.
    entry: EntryKey,
    /// The roles of the parameters the dialog does not show.
    keep: Vec<String>,
    /// A plane input stored by its coordinates.
    plane: Option<SketchPlane>,
    /// The axis or direction inputs, in order.
    axes: Vec<AxisInput>,
    /// A point input stored by its coordinates.
    point: Option<[f64; 3]>,
    /// The selections shown for inputs the feature stores by coordinates, with those.
    stored: Vec<(Selection, Stored)>,
    /// The selection the dialog was filled with.
    picks: Vec<Selection>,
    /// The fields a body dialog was filled with.
    body_dialog: Option<BodyDialog>,
    /// The transform of a stored move.
    matrix: Option<[f64; 16]>,
    /// The pattern's options and left-out copies the dialog does not show.
    pattern: Option<(BodyPattern, Vec<usize>)>,
}

/// What a dialog is refilled from.
pub(crate) struct Inputs {
    /// The parameters: role and expression.
    values: Vec<(String, String)>,
    /// The body indexes of the feature's component, in the order its geometry numbers
    /// them.
    slots: Vec<usize>,
    /// The roles the dialog shows.
    shown: Vec<&'static str>,
}

impl Inputs {
    /// The expression of a role the dialog shows, when the feature has it.
    pub(crate) fn text(&mut self, role: &'static str) -> Option<String> {
        self.shown.push(role);
        self.values
            .iter()
            .find(|(r, _)| r == role)
            .map(|(_, e)| e.clone())
    }

    /// Whether the feature has a parameter.
    pub(crate) fn has(&self, role: &str) -> bool {
        self.values.iter().any(|(r, _)| r == role)
    }

    /// Sets a field to the expression of a role.
    pub(crate) fn fill(&mut self, field: &mut String, role: &'static str) {
        if let Some(text) = self.text(role) {
            *field = text;
        }
    }

    /// The body a feature names by its place in the component.
    pub(crate) fn body(&self, slot: usize) -> Result<usize, String> {
        self.slots
            .get(slot)
            .copied()
            .ok_or_else(|| "a body the feature uses is no longer there".to_owned())
    }
}

/// Selections of the entities a feature was made from.
pub(crate) fn body_pick(body: usize) -> Selection {
    crate::select_tools::body_selection(body)
}
pub(crate) fn face_pick(body: usize, face: usize) -> Selection {
    Selection::new(EntityRef::new("PlanarFaces", face_id(body, face)), None)
}
pub(crate) fn edge_pick(body: usize, edge: usize) -> Selection {
    Selection::new(EntityRef::new("LinearEdges", edge_id(body, edge)), None)
}
pub(crate) fn vertex_pick(body: usize, vertex: usize) -> Selection {
    Selection::new(
        EntityRef::new("Vertices", format!("vertex:{body}:{vertex}")),
        None,
    )
}
pub(crate) fn profile_pick(sketch: EntryKey, profile: usize) -> Selection {
    Selection::new(
        EntityRef::new("Profiles", profile_id(sketch, profile)),
        None,
    )
}
pub(crate) fn curve_pick(sketch: EntryKey, curve: usize) -> Selection {
    Selection::new(
        EntityRef::new("SketchCurves", curve_id(sketch, curve)),
        None,
    )
}
pub(crate) fn point_pick(sketch: EntryKey, point: usize) -> Selection {
    Selection::new(
        EntityRef::new("SketchPoints", format!("point:{sketch:?}:{point}")),
        None,
    )
}
fn entry_pick(entry: EntryKey) -> Selection {
    Selection::new(EntityRef::new("Features", timeline_entity_id(entry)), None)
}

/// The entry with an index a feature's geometry names.
pub(crate) fn entry_of(design: &Design, index: u64) -> Result<EntryKey, String> {
    design
        .entry_at_index(index)
        .ok_or_else(|| "an input of the feature is no longer there".to_owned())
}

fn close(a: [f64; 3], b: [f64; 3]) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() <= 1e-9)
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Whether a point of a triangle's plane lies in the triangle, its sides included.
fn in_triangle(p: [f64; 3], t: &[cw_math::Point3; 3], normal: [f64; 3]) -> bool {
    (0..3).all(|i| {
        let (a, b) = (t[i], t[(i + 1) % 3]);
        let side = [b.x - a.x, b.y - a.y, b.z - a.z];
        let to = [p[0] - a.x, p[1] - a.y, p[2] - a.z];
        let cross = [
            side[1] * to[2] - side[2] * to[1],
            side[2] * to[0] - side[0] * to[2],
            side[0] * to[1] - side[1] * to[0],
        ];
        dot(cross, normal) >= -1e-9
    })
}

impl EditSession {
    fn new(document: DocId, entry: EntryKey) -> Self {
        Self {
            document,
            entry,
            keep: Vec::new(),
            plane: None,
            axes: Vec::new(),
            point: None,
            stored: Vec::new(),
            matrix: None,
            picks: Vec::new(),
            body_dialog: None,
            pattern: None,
        }
    }
}

impl Shell {
    /// Runs the command `id` when it is one of [`IDS`]; returns whether it was. `argument`
    /// names the timeline item; without one the selection does.
    pub(crate) fn run_edit_command(&mut self, id: &str, argument: &str) -> bool {
        if !IDS.contains(&id) {
            return false;
        }
        let label = crate::labels::label(match id {
            "SketchActivate" => "SketchActivate",
            "ProfileSketchActivate" | "FusionEditDcFeatureProfileCommand" => {
                "ProfileSketchActivate"
            }
            _ => "FusionEditFeatureCommand",
        });
        let Some(entry) = self.edit_target(argument) else {
            self.status = format!(
                "{label}: select {}",
                if id == "SketchActivate" {
                    "a sketch"
                } else {
                    "a feature"
                }
            );
            return true;
        };
        let result = match id {
            "SketchActivate" => self.edit_sketch(entry),
            "ProfileSketchActivate" | "FusionEditDcFeatureProfileCommand" => self
                .app
                .documents
                .active()
                .and_then(|d| profile_sketch(d.design(), entry))
                .ok_or_else(|| "the feature has no profile sketch to edit".to_owned())
                .and_then(|sketch| self.edit_sketch(sketch)),
            _ => self.edit_entry(entry),
        };
        if let Err(message) = result {
            self.status = format!("{label}: {message}");
        }
        true
    }

    /// The timeline entry an edit command works on.
    fn edit_target(&self, argument: &str) -> Option<EntryKey> {
        let doc = self.app.documents.active()?;
        let entries = doc.design().entries();
        let named = |id: &str| {
            // A sketch curve, profile or point names its sketch.
            let owner = ["curve:", "profile:", "point:"]
                .iter()
                .find_map(|p| id.strip_prefix(p))
                .and_then(|rest| rest.rsplit_once(':'))
                .map_or(id, |(owner, _)| owner);
            entries
                .iter()
                .copied()
                .find(|k| timeline_entity_id(*k) == owner)
        };
        if argument.is_empty() {
            doc.selection.iter().find_map(|s| named(s.entity.id()))
        } else {
            named(argument)
        }
    }

    /// Opens a timeline entry for editing: a sketch, a form or a feature.
    fn edit_entry(&mut self, entry: EntryKey) -> Result<(), String> {
        let kind = self
            .app
            .documents
            .active()
            .and_then(|d| d.design().entry_kind(entry));
        match kind {
            Some(EntryKind::Sketch) => self.edit_sketch(entry),
            Some(EntryKind::Feature(cw_features::FeatureClass::Form)) => {
                if let Some(doc) = self.app.documents.active_mut() {
                    doc.selection.replace(entry_pick(entry));
                }
                self.run_form_command("TSplineBaseFeatureCreationCommand");
                Ok(())
            }
            Some(EntryKind::Feature(_) | EntryKind::Construction(_)) => self.edit_feature(entry),
            _ => Err("this item has no inputs to edit".to_owned()),
        }
    }

    /// Opens a feature's dialog with the inputs it has.
    fn edit_feature(&mut self, entry: EntryKey) -> Result<(), String> {
        self.leave_sketch();
        self.close_dialogs();
        let doc = self
            .app
            .documents
            .active_mut()
            .ok_or_else(|| "no design is open".to_owned())?;
        let text = |e: cw_design::DesignError| e.message().to_owned();
        let document = doc.id();
        let design = doc.design_mut();
        let geometry = design.feature_geometry(entry).map_err(text)?;
        let profile = design.feature_profile_input(entry).map_err(text)?;
        // Read now: a rolled back plane, axis or point does not give its definition.
        let construction = design
            .construction_of_entry(entry)
            .map(|k| design.construction_definition(&k))
            .transpose()
            .map_err(text)?;
        if geometry.is_none() && profile.is_none() && construction.is_none() {
            return Err("the feature has no inputs to edit".to_owned());
        }
        design.begin_feature_edit(entry).map_err(text)?;
        let component = design.entry_component(entry).map_err(text)?;
        let mut inputs = Inputs {
            values: design.feature_expressions(entry),
            slots: design.component_body_slots(component),
            shown: Vec::new(),
        };
        doc.selection.clear();
        self.feature_edit = Some(EditSession::new(document, entry));
        let picks = match (geometry, profile) {
            (Some(g), _) => self.refill(&g, &mut inputs),
            (None, Some((sketch, profile, operation))) => {
                let role = cw_features::FeatureClass::Extrude
                    .initial_parameter_roles()
                    .first()
                    .copied()
                    .unwrap_or_default();
                let mut distance = String::new();
                inputs.fill(&mut distance, role);
                self.feature_dialog = Some(FeatureDialog::Extrude {
                    distance,
                    operation: BodyOperation::from_api(operation),
                });
                Ok(vec![profile_pick(sketch, profile)])
            }
            (None, None) => match &construction {
                Some(definition) => self.refill_construction(&definition.setting),
                None => Err("the feature has no inputs to edit".to_owned()),
            },
        };
        let picks = match picks {
            Ok(picks) => picks,
            Err(message) => {
                self.abandon_feature_edit();
                return Err(message);
            }
        };
        if let Some(session) = self.feature_edit.as_mut() {
            session.keep = inputs
                .values
                .iter()
                .map(|(role, _)| role.clone())
                .filter(|role| !inputs.shown.contains(&role.as_str()))
                .collect();
        }
        if let Some(doc) = self.app.documents.active_mut() {
            for pick in picks {
                doc.selection.add(pick);
            }
            if let Some(session) = self.feature_edit.as_mut() {
                session.picks = doc.selection.iter().cloned().collect();
                session.body_dialog.clone_from(&self.body_dialog);
            }
        }
        Ok(())
    }

    /// Opens the dialog of a feature's kind with its values; the entities it selects.
    #[allow(clippy::too_many_lines)]
    fn refill(
        &mut self,
        geometry: &FeatureGeometry,
        inputs: &mut Inputs,
    ) -> Result<Vec<Selection>, String> {
        use FeatureGeometry as G;
        let unsupported = || Err("the dialog cannot show the inputs of this feature".to_owned());
        let entry = |shell: &Self, index: u64| {
            let doc = shell
                .app
                .documents
                .active()
                .ok_or_else(|| "no design is open".to_owned())?;
            entry_of(doc.design(), index)
        };
        let bodies = |inputs: &Inputs, slots: &[usize]| {
            slots
                .iter()
                .map(|s| inputs.body(*s).map(body_pick))
                .collect::<Result<Vec<_>, _>>()
        };
        let text = |inputs: &mut Inputs, role: &'static str| inputs.text(role).unwrap_or_default();
        match geometry {
            G::Hole {
                point,
                direction,
                face,
            } => {
                self.feature_dialog = Some(FeatureDialog::Hole {
                    diameter: text(inputs, "HoleDiameter"),
                    depth: text(inputs, "HoleDepth"),
                });
                let normal = direction.map(|c| -c);
                // A hole starts on a face, also where a construction plane lies on it.
                let pick = self.planar_face_pick(
                    face.and_then(|(slot, f)| Some((inputs.body(slot).ok()?, f))),
                    *point,
                    normal,
                );
                let plane = SketchPlane::from_normal(*point, normal);
                Ok(self
                    .show_stored(pick, plane.map(Stored::Plane))
                    .or_else(|| self.hold_plane(SketchPlane::from_normal(*point, normal)))
                    .into_iter()
                    .collect())
            }
            G::SolidBlend { chamfer, groups } => {
                let [edges] = groups.as_slice() else {
                    return unsupported();
                };
                self.feature_dialog = Some(if *chamfer {
                    FeatureDialog::Chamfer {
                        distance: text(inputs, "Distance"),
                    }
                } else {
                    FeatureDialog::Fillet {
                        radius: text(inputs, "Radius"),
                    }
                });
                edges
                    .iter()
                    .map(|(slot, edge)| Ok(edge_pick(inputs.body(*slot)?, *edge)))
                    .collect()
            }
            G::Primitive {
                shape,
                plane,
                operation,
            } => {
                self.feature_dialog = Some(FeatureDialog::Primitive {
                    shape: *shape,
                    values: shape.roles().iter().map(|r| text(inputs, r)).collect(),
                    operation: *operation,
                });
                Ok(self
                    .plane_pick(plane.origin, plane.normal(), Some(plane.x_axis))
                    .or_else(|| self.hold_plane(Some(*plane)))
                    .into_iter()
                    .collect())
            }
            G::Combine {
                target,
                tools,
                operation,
                keep_tools,
            } => {
                self.feature_dialog = Some(FeatureDialog::Combine {
                    operation: *operation,
                    keep_tools: *keep_tools,
                });
                let mut picks = bodies(inputs, &[*target])?;
                picks.extend(bodies(inputs, tools)?);
                Ok(picks)
            }
            G::SplitBody {
                body,
                origin,
                normal,
            } => {
                self.feature_dialog = Some(FeatureDialog::SplitBody);
                let mut picks = bodies(inputs, &[*body])?;
                picks.extend(
                    self.plane_pick(*origin, *normal, None)
                        .or_else(|| self.hold_plane(SketchPlane::from_normal(*origin, *normal))),
                );
                Ok(picks)
            }
            G::Mirror {
                features,
                origin,
                normal,
            } => {
                self.feature_dialog = Some(FeatureDialog::Mirror);
                let mut picks = features
                    .iter()
                    .map(|f| entry(self, *f).map(entry_pick))
                    .collect::<Result<Vec<_>, _>>()?;
                picks.extend(
                    self.plane_pick(*origin, *normal, None)
                        .or_else(|| self.hold_plane(SketchPlane::from_normal(*origin, *normal))),
                );
                Ok(picks)
            }
            G::RectangularPattern {
                features,
                directions,
            } => {
                self.rectangular_dialog(inputs);
                let mut picks = features
                    .iter()
                    .map(|f| entry(self, *f).map(entry_pick))
                    .collect::<Result<Vec<_>, _>>()?;
                let axes: Vec<_> = directions
                    .iter()
                    .filter(|d| dot(**d, **d) > 0.0)
                    .map(|d| (None, *d))
                    .collect();
                picks.extend(self.axis_picks(&axes));
                Ok(picks)
            }
            G::CircularPattern {
                features,
                origin,
                axis,
            } => {
                self.circular_dialog(inputs);
                let mut picks = features
                    .iter()
                    .map(|f| entry(self, *f).map(entry_pick))
                    .collect::<Result<Vec<_>, _>>()?;
                picks.extend(self.axis_picks(&[(Some(*origin), *axis)]));
                Ok(picks)
            }
            G::BodyPattern {
                bodies: seeds,
                layout,
                guides,
                suppressed,
            } => {
                let mut picks = bodies(inputs, seeds)?;
                // What a link names is shown, never something else that lies there; one
                // whose entity is gone is to be picked again.
                let guided = self.guide_picks(guides.len());
                match layout {
                    BodyPattern::Circular { origin, axis, .. } => {
                        self.circular_dialog(inputs);
                        picks.extend(if guides.is_empty() {
                            self.axis_picks(&[(Some(*origin), *axis)])
                        } else {
                            self.link_picks(guided)
                        });
                    }
                    BodyPattern::Rectangular { directions, .. } => {
                        self.rectangular_dialog(inputs);
                        let used = directions.iter().filter(|d| dot(**d, **d) > 0.0);
                        for (i, direction) in used.enumerate() {
                            picks.extend(match guides.get(i) {
                                None | Some(PatternGuide::Own) => {
                                    self.axis_picks(&[(None, *direction)])
                                }
                                Some(_) => self.link_picks(vec![guided[i].clone()]),
                            });
                        }
                    }
                    BodyPattern::Reflection { origin, normal, .. } => {
                        self.feature_dialog = Some(FeatureDialog::Mirror);
                        if guides.is_empty() {
                            picks.extend(self.plane_pick(*origin, *normal, None).or_else(|| {
                                self.hold_plane(SketchPlane::from_normal(*origin, *normal))
                            }));
                        } else {
                            picks.extend(guided.into_iter().flatten());
                        }
                    }
                }
                if let Some(session) = self.feature_edit.as_mut() {
                    session.pattern = Some((layout.clone(), suppressed.clone()));
                }
                Ok(picks)
            }
            G::Revolve {
                sketch,
                profile,
                origin,
                axis,
                line,
                operation,
            } => {
                self.body_dialog = Some(BodyDialog::Revolve {
                    angle: text(inputs, "AlongAngle"),
                    operation: *operation,
                });
                let mut picks = vec![profile_pick(entry(self, *sketch)?, *profile)];
                match line {
                    Some((k, i)) => {
                        let line = curve_pick(entry(self, *k)?, *i);
                        picks.extend(self.link_picks(vec![Some(line)]));
                    }
                    None => picks.extend(self.axis_picks(&[(Some(*origin), *axis)])),
                }
                Ok(picks)
            }
            G::Loft {
                sections,
                operation,
            } => {
                self.body_dialog = Some(BodyDialog::Loft {
                    operation: *operation,
                });
                sections
                    .iter()
                    .map(|(k, i)| Ok(profile_pick(entry(self, *k)?, *i)))
                    .collect()
            }
            G::AlongPath {
                path,
                section,
                operation,
            } => {
                let mut picks = Vec::new();
                self.body_dialog = Some(match section {
                    PathSection::Profile(k, i) => {
                        picks.push(profile_pick(entry(self, *k)?, *i));
                        BodyDialog::Sweep {
                            taper: text(inputs, "TaperAngle"),
                            twist: text(inputs, "TwistAngle"),
                            operation: *operation,
                        }
                    }
                    PathSection::Pipe(section, hollow) => BodyDialog::Pipe {
                        section: *section,
                        size: text(inputs, "SectionSize"),
                        hollow: *hollow,
                        wall: inputs
                            .text("SectionThickness")
                            .unwrap_or_else(|| "1 mm".to_owned()),
                        operation: *operation,
                    },
                });
                for (k, i) in path {
                    picks.push(curve_pick(entry(self, *k)?, *i));
                }
                Ok(picks)
            }
            G::SolidShell { body, openings, .. } => {
                self.body_dialog = Some(BodyDialog::Shell {
                    thickness: text(inputs, "InsideThickness"),
                });
                let body = inputs.body(*body)?;
                Ok(if openings.is_empty() {
                    vec![body_pick(body)]
                } else {
                    openings.iter().map(|f| face_pick(body, *f)).collect()
                })
            }
            G::TranslateBodies { bodies: moved, .. } => {
                self.body_dialog = Some(BodyDialog::Move {
                    kind: MoveType::Translate,
                    distance: ["TranslateX", "TranslateY", "TranslateZ"].map(|r| text(inputs, r)),
                    angle: "0 deg".to_owned(),
                    copy: false,
                });
                bodies(inputs, moved)
            }
            G::AxisMove {
                bodies: moved,
                origin,
                axis,
                line,
                rotate: true,
            } => {
                self.body_dialog = Some(BodyDialog::Move {
                    kind: MoveType::Rotate,
                    distance: ["0", "0", "0"].map(str::to_owned),
                    angle: text(inputs, "RotateAngle"),
                    copy: false,
                });
                let mut picks = bodies(inputs, moved)?;
                match line {
                    Some((k, i)) => {
                        let line = curve_pick(entry(self, *k)?, *i);
                        picks.extend(self.link_picks(vec![Some(line)]));
                    }
                    None => picks.extend(self.axis_picks(&[(Some(*origin), *axis)])),
                }
                Ok(picks)
            }
            G::MoveBodies {
                bodies: moved,
                matrix,
                copy,
            } => {
                let unit = crate::grid_dialogs::active_unit(self).unit();
                let (kind, distance, angle, axis) = crate::body_cmds::move_fields(matrix, unit);
                // The fields turn about an axis or shift, not both.
                let along = axis.map_or(0.0, |(_, d)| dot(d, [matrix[3], matrix[7], matrix[11]]));
                if along.abs() > 1e-9 {
                    return Err("the dialog cannot show a turn with a shift along its axis".into());
                }
                self.body_dialog = Some(BodyDialog::Move {
                    kind,
                    distance,
                    angle,
                    copy: *copy,
                });
                let mut picks = bodies(inputs, moved)?;
                if let Some((o, d)) = axis {
                    picks.extend(self.axis_picks(&[(Some(o), d)]));
                }
                if let Some(session) = self.feature_edit.as_mut() {
                    session.matrix = Some(*matrix);
                }
                Ok(picks)
            }
            G::ScaleBodies {
                bodies: scaled,
                origin,
            } if inputs.has("ScaleFactor") => {
                self.body_dialog = Some(BodyDialog::Scale {
                    factor: text(inputs, "ScaleFactor"),
                });
                let mut picks = bodies(inputs, scaled)?;
                let meshes = self.selectable_meshes();
                let vertex = (0..meshes.vertices.len()).find(|i| {
                    let p = meshes.vertices[*i];
                    close([p.x, p.y, p.z], *origin)
                });
                match vertex {
                    Some(i) => {
                        let pick = vertex_pick(meshes.vertex_bodies[i], meshes.vertex_ids[i]);
                        picks.extend(self.show_stored(Some(pick), Some(Stored::Point(*origin))));
                    }
                    None => {
                        if let Some(session) = self.feature_edit.as_mut() {
                            session.point = Some(*origin);
                        }
                    }
                }
                Ok(picks)
            }
            other => {
                if let Some(picks) = self.refill_sheet(other, inputs)? {
                    return Ok(picks);
                }
                if let Some(picks) = self.refill_plastic(other, inputs)? {
                    return Ok(picks);
                }
                unsupported()
            }
        }
    }

    fn rectangular_dialog(&mut self, inputs: &mut Inputs) {
        let mut text = |role| inputs.text(role).unwrap_or_default();
        self.feature_dialog = Some(FeatureDialog::RectangularPattern {
            quantity: ["countU", "CountV"].map(&mut text),
            distance: ["uSpaceDistance", "vSpaceDistance"].map(&mut text),
        });
    }

    fn circular_dialog(&mut self, inputs: &mut Inputs) {
        self.feature_dialog = Some(FeatureDialog::CircularPattern {
            quantity: inputs.text("countU").unwrap_or_default(),
            angle: inputs.text("TotalAngle").unwrap_or_default(),
        });
    }

    /// Keeps a plane input that no entity shows; selects nothing.
    fn hold_plane(&mut self, plane: Option<SketchPlane>) -> Option<Selection> {
        if let Some(session) = self.feature_edit.as_mut() {
            session.plane = plane;
        }
        None
    }

    /// The construction plane or planar face at a point with a normal (and, when given,
    /// the X axis a sketch or solid placed on it takes).
    fn plane_pick(
        &mut self,
        origin: [f64; 3],
        normal: [f64; 3],
        x_axis: Option<[f64; 3]>,
    ) -> Option<Selection> {
        let pick = self.find_plane(origin, normal, x_axis);
        let mut plane = SketchPlane::from_normal(origin, normal);
        if let (Some(p), Some(x)) = (&mut plane, x_axis) {
            p.x_axis = x;
            p.y_axis = [
                normal[1] * x[2] - normal[2] * x[1],
                normal[2] * x[0] - normal[0] * x[2],
                normal[0] * x[1] - normal[1] * x[0],
            ];
        }
        self.show_stored(pick, plane.map(Stored::Plane))
    }

    /// Notes that a selection stands for an input stored by its coordinates.
    fn show_stored(
        &mut self,
        pick: Option<Selection>,
        stored: Option<Stored>,
    ) -> Option<Selection> {
        if let (Some(pick), Some(stored), Some(session)) =
            (&pick, stored, self.feature_edit.as_mut())
        {
            session.stored.push((pick.clone(), stored));
        }
        pick
    }

    /// What the edited feature stores for a selection Edit Feature made by looking for it.
    fn stored(&self, pick: &Selection) -> Option<Stored> {
        self.edit_session()?
            .stored
            .iter()
            .find(|(s, _)| s == pick)
            .map(|(_, stored)| *stored)
    }

    /// The plane, or the place and normal on a face, a selection stands for.
    pub(crate) fn stored_plane(&self, pick: &Selection) -> Option<SketchPlane> {
        match self.stored(pick)? {
            Stored::Plane(p) => Some(p),
            _ => None,
        }
    }

    /// The point a selection stands for.
    pub(crate) fn stored_point(&self, pick: &Selection) -> Option<[f64; 3]> {
        match self.stored(pick)? {
            Stored::Point(p) => Some(p),
            _ => None,
        }
    }

    fn find_plane(
        &mut self,
        origin: [f64; 3],
        normal: [f64; 3],
        x_axis: Option<[f64; 3]>,
    ) -> Option<Selection> {
        let design = self.app.documents.active()?.design();
        let same = |plane: &SketchPlane| {
            close(plane.origin, origin)
                && close(plane.normal(), normal)
                && x_axis.is_none_or(|x| close(plane.x_axis, x))
        };
        for p in viewport::construction_scene(design) {
            let Source::Construction(k) = &p.source else {
                continue;
            };
            if k.kind() == ConstructionKind::Plane
                && let Ok(f) = design.construction_plane_geometry(k)
                && same(&f.into())
                && let Some(e) = p.entity
            {
                return Some(Selection::new(e, None));
            }
        }
        if !SketchPlane::from_normal(origin, normal).is_some_and(|p| same(&p)) {
            return None;
        }
        self.planar_face_pick(None, origin, normal)
    }

    /// The planar face at a point with a normal: the one `wanted` names (body and face), else
    /// one of its body, else any.
    fn planar_face_pick(
        &mut self,
        wanted: Option<(usize, usize)>,
        origin: [f64; 3],
        normal: [f64; 3],
    ) -> Option<Selection> {
        let meshes = self.selectable_meshes();
        // The face it was placed on, wherever that is now: the point goes with it.
        if let Some((body, face)) = wanted
            && let Some(f) = meshes
                .faces
                .iter()
                .find(|f| f.body == body && f.face == face)
            && let Some((on, n)) = f.plane
        {
            let plane = ([on.x, on.y, on.z], [n.x, n.y, n.z]);
            let (point, _) = cw_design::geometry::drill_on(&plane, origin);
            let mut pick = face_pick(body, face);
            pick.point = Some(point);
            return Some(pick);
        }
        let mut faces: Vec<_> = meshes.faces.iter().collect();
        if let Some((body, face)) = wanted {
            faces.sort_by_key(|f| (f.body != body, f.face != face));
        }
        faces.into_iter().find_map(|f| {
            let (on, n) = f.plane?;
            let n = [n.x, n.y, n.z];
            let off = [origin[0] - on.x, origin[1] - on.y, origin[2] - on.z];
            (close(n, normal)
                && dot(off, n).abs() <= 1e-7
                && f.triangles.iter().any(|t| in_triangle(origin, t, n)))
            .then(|| {
                let mut pick = face_pick(f.body, f.face);
                pick.point = Some(origin);
                pick
            })
        })
    }

    /// The entity each of a pattern's associative inputs names, when it is there.
    fn guide_picks(&self, count: usize) -> Vec<Option<Selection>> {
        let found = |i: usize| {
            let session = self.feature_edit.as_ref()?;
            let design = self.app.documents.active()?.design();
            Some(match design.pattern_input(session.entry, i).ok()?? {
                PatternInput::Line(k, j) => curve_pick(k, j),
                PatternInput::Construction(k) => {
                    Selection::new(viewport::construction_entity(&k), None)
                }
            })
        };
        (0..count).map(found).collect()
    }

    /// The construction axes, sketch lines or straight edges with these points and
    /// directions. Each input stays in use as it is stored, whether one is there or not.
    fn axis_picks(&mut self, axes: &[(Option<[f64; 3]>, [f64; 3])]) -> Vec<Selection> {
        let found = self.find_axes(axes);
        let mut picks = Vec::new();
        for ((origin, direction), found) in axes.iter().zip(found) {
            let at = origin
                .or(found.as_ref().map(|(at, _)| *at))
                .unwrap_or_default();
            let pick = found.map(|(_, pick)| pick);
            picks.extend(pick.clone());
            self.note_axis(pick, Some((at, *direction)));
        }
        picks
    }

    fn note_axis(&mut self, pick: Option<Selection>, stored: Option<([f64; 3], [f64; 3])>) {
        if let Some(session) = self.feature_edit.as_mut() {
            session.axes.push(AxisInput { pick, stored });
        }
    }

    /// The selections of the axis inputs that are links; one whose entity is gone has none
    /// and is to be picked again.
    fn link_picks(&mut self, links: Vec<Option<Selection>>) -> Vec<Selection> {
        for link in &links {
            self.note_axis(link.clone(), None);
        }
        links.into_iter().flatten().collect()
    }

    /// Where the lines with these points and directions start, and their selections.
    #[allow(clippy::type_complexity)]
    fn find_axes(
        &self,
        axes: &[(Option<[f64; 3]>, [f64; 3])],
    ) -> Vec<Option<([f64; 3], Selection)>> {
        use cw_design::construction::{ConstructionEntity, CurveGeometry};
        let Some(doc) = self.app.documents.active() else {
            return vec![None; axes.len()];
        };
        let design = doc.design();
        let mut lines: Vec<([f64; 3], [f64; 3], Selection)> = Vec::new();
        for p in viewport::construction_scene(design) {
            if let Source::Construction(k) = &p.source
                && let Ok(a) = design.construction_axis_geometry(k)
                && let Some(e) = p.entity
            {
                lines.push((a.origin, a.direction, Selection::new(e, None)));
            }
        }
        for sketch in crate::modeling::placed_sketches(design) {
            for (_, i, _, _) in design.sketch_curves(sketch).unwrap_or_default() {
                if let Ok((o, d)) = design.sketch_line_axis(sketch, i) {
                    lines.push((o, d, curve_pick(sketch, i)));
                }
            }
        }
        let bodies = design.solid_bodies();
        for (b, body) in bodies.iter().enumerate() {
            for e in 0..body.edges().len() {
                if let Some(ConstructionEntity::Edge(edge)) =
                    crate::construction_cmds::body_entity(&bodies, &edge_id(b, e))
                    && let CurveGeometry::Line { start, end } = edge.curve
                {
                    let d = std::array::from_fn(|i| end[i] - start[i]);
                    lines.push((start, d, edge_pick(b, e)));
                }
            }
        }
        axes.iter()
            .map(|(origin, direction)| {
                lines
                    .iter()
                    .find(|(o, d, _)| close(*d, *direction) && origin.is_none_or(|p| close(*o, p)))
                    .map(|(o, _, pick)| (*o, pick.clone()))
            })
            .collect()
    }

    /// The session of the feature being edited.
    fn edit_session(&self) -> Option<&EditSession> {
        let session = self.feature_edit.as_ref()?;
        let doc = self.app.documents.active()?;
        (doc.id() == session.document && doc.design().edited_feature() == Some(session.entry))
            .then_some(session)
    }

    /// The plane the edited feature uses while no other one is selected.
    pub(crate) fn held_plane(&self) -> Option<SketchPlane> {
        self.edit_session()?.plane
    }

    /// The axis or direction inputs of the edited feature, in order.
    pub(crate) fn axis_inputs(&self) -> Vec<AxisInput> {
        self.edit_session()
            .map(|s| s.axes.clone())
            .unwrap_or_default()
    }

    /// The transform of the edited move while the fields and the axis that show it are as
    /// Edit Feature filled them.
    pub(crate) fn held_move(&self, dialog: &BodyDialog) -> Option<[f64; 16]> {
        let session = self.edit_session()?;
        let fields = |d: &BodyDialog| match d {
            BodyDialog::Move {
                kind,
                distance,
                angle,
                ..
            } => Some((*kind, distance.clone(), angle.clone())),
            _ => None,
        };
        let same = fields(session.body_dialog.as_ref()?)? == fields(dialog)?;
        let axes = crate::modeling::selected_axes(self);
        let kept = session.axes.len() == axes.len()
            && session
                .axes
                .iter()
                .zip(&axes)
                .all(|(a, (o, d))| a.stored == Some((*o, *d)));
        session.matrix.filter(|_| same && kept)
    }

    /// The point the edited feature uses while no other one is selected.
    pub(crate) fn held_point(&self) -> Option<[f64; 3]> {
        self.edit_session()?.point
    }

    /// The options of the edited pattern its dialog does not show, and its left-out
    /// copies.
    pub(crate) fn held_pattern(&self) -> Option<(BodyPattern, Vec<usize>)> {
        self.edit_session()?.pattern.clone()
    }

    /// Whether a body dialog and its selection are as Edit Feature filled them: OK then
    /// leaves the feature as it is, which the fields may show only to rounding.
    pub(crate) fn is_untouched(&self, dialog: &BodyDialog) -> bool {
        self.edit_session().is_some_and(|s| {
            s.body_dialog.as_ref() == Some(dialog)
                && self
                    .app
                    .documents
                    .active()
                    .is_some_and(|d| d.selection.iter().eq(s.picks.iter()))
        })
    }

    /// The roles of the parameters the dialog of the edited feature does not show, for the
    /// dialog's OK. The feature also keeps the points, planes and directions it was given
    /// unless others were selected: the selection shows where they are now.
    pub(crate) fn kept_roles(&mut self) -> Vec<String> {
        let Some(session) = self.edit_session().cloned() else {
            return Vec::new();
        };
        if let Some(doc) = self.app.documents.active_mut() {
            let same = doc.selection.iter().eq(session.picks.iter());
            doc.design_mut().keep_feature_places(same);
        }
        session.keep
    }

    /// A feature dialog's title: its command's, or Edit Feature.
    pub(crate) fn dialog_heading(&self, title: &str) -> String {
        if self.edit_session().is_some() {
            crate::labels::label("FusionEditFeatureCommand").to_uppercase()
        } else {
            title.to_uppercase()
        }
    }

    /// Closes the feature dialogs without applying them.
    fn close_dialogs(&mut self) {
        self.feature_dialog = None;
        self.body_dialog = None;
        self.sheet_dialog = None;
        self.plastic_dialog = None;
        self.design_dialog = None;
        self.construction_dialog = None;
    }

    /// Cancels the feature edit in progress; false when there is none.
    pub(crate) fn abandon_feature_edit(&mut self) -> bool {
        let Some(session) = self.feature_edit.take() else {
            return false;
        };
        let Some(doc) = self.app.documents.get_mut(session.document) else {
            return false;
        };
        if doc.design().edited_feature() != Some(session.entry) {
            return false;
        }
        doc.selection.clear();
        let result = doc.design_mut().cancel_feature_edit();
        self.close_dialogs();
        if let Err(e) = result {
            self.status = e.message().to_owned();
        }
        true
    }

    /// Ends the feature edit in progress as another command does: the dialog's inputs
    /// apply when they are valid, else the edit is cancelled.
    pub(crate) fn complete_feature_edit(&mut self) {
        if self.edit_session().is_none() {
            self.abandon_feature_edit();
            return;
        }
        if let Some(dialog) = self.feature_dialog.take() {
            let _ = self.apply_feature_dialog(&dialog);
        } else if let Some(dialog) = self.body_dialog.take() {
            let _ = self.apply_body_dialog(&dialog);
        } else if let Some(mut dialog) = self.sheet_dialog.take() {
            let _ = self.apply_sheet_dialog(&mut dialog);
        } else if let Some(mut dialog) = self.plastic_dialog.take() {
            let _ = self.apply_plastic_dialog(&mut dialog);
        } else if let Some(dialog) = self.design_dialog.take() {
            let _ = self.apply_design_dialog(&dialog);
        } else if let Some(dialog) = self.construction_dialog.take() {
            let _ = self.apply_construction_dialog(&dialog);
        }
        self.abandon_feature_edit();
    }

    /// Follows the design: a feature edit whose dialog closed is cancelled, and the
    /// sketch session is the design's open sketch (undo and redo open and close it).
    pub(crate) fn settle_edits(&mut self) {
        if let Some(session) = &self.feature_edit {
            let open = self.edit_session().is_some()
                && (self.feature_dialog.is_some()
                    || self.body_dialog.is_some()
                    || self.sheet_dialog.is_some()
                    || self.plastic_dialog.is_some()
                    || self.design_dialog.is_some()
                    || self.construction_dialog.is_some());
            let done = self
                .app
                .documents
                .get(session.document)
                .is_none_or(|d| d.design().edited_feature() != Some(session.entry));
            if done {
                self.feature_edit = None;
            } else if !open {
                self.abandon_feature_edit();
            }
        }
        self.sync_sketch();
    }

    /// Prepares for a command: a feature edit ends, and the open sketch finishes before a
    /// command that works on the model. True when that is all the command does.
    pub(crate) fn before_command(&mut self, id: &str) -> bool {
        self.settle_edits();
        if self.feature_edit.is_some() {
            if id == "UndoCommand" {
                self.abandon_feature_edit();
                return true;
            }
            if self.starts_work(id) {
                self.complete_feature_edit();
            }
        }
        if finishes_sketch(id) {
            self.leave_sketch();
        }
        false
    }

    /// Whether a command does more than change the view, the selection or the window.
    fn starts_work(&self, id: &str) -> bool {
        IDS.contains(&id)
            || crate::modeling::IDS.contains(&id)
            || crate::modeling::forms::IDS.contains(&id)
            || crate::body_cmds::IDS.contains(&id)
            || crate::sketch_tools::IDS.contains(&id)
            || crate::sketch_constraints::IDS.contains(&id)
            || crate::construction_cmds::IDS.contains(&id)
            || crate::design_cmds::IDS.contains(&id)
            || crate::sheet_metal::is_command(id)
            || crate::plastics::is_command(id)
            || id == crate::params_dialog::ID
            || matches!(
                id,
                "NewDocumentCommand"
                    | "OpenDocumentCommand"
                    | "SaveCommand"
                    | "SaveAsCommand"
                    | "ExportCommand"
                    | "CloseCommand"
                    | "RedoCommand"
                    | "DeleteCommand"
                    | "FusionDeleteCommand"
                    | "FusionComputeAllCommand"
            )
    }

    /// Finishes the open sketch, keeping the selection.
    pub(crate) fn leave_sketch(&mut self) {
        if self.sketch.is_some() {
            self.finish_sketch();
        }
    }
}

/// Whether a command works on the model, so an open sketch finishes first.
fn finishes_sketch(id: &str) -> bool {
    matches!(
        id,
        "SketchCreate"
            | "Extrude"
            | "FusionHoleCommand"
            | "PatternCircular"
            | "PatternRectangular"
            | "FusionFilletEdgesCommand"
            | "FusionChamferCommand"
            | "PrimitiveBox"
            | "PrimitiveCylinder"
            | "PrimitiveSphere"
            | "PrimitiveTorus"
            | "FusionCombineCommand"
            | "MirrorCommand"
            | "FusionSplitBodyCommand"
    ) || crate::body_cmds::IDS.contains(&id)
        || crate::sheet_metal::is_command(id)
        || crate::plastics::is_command(id)
}

/// The sketch of a feature's profile, when it can be edited.
pub(crate) fn profile_sketch(design: &Design, feature: EntryKey) -> Option<EntryKey> {
    let index = match design.feature_geometry(feature).ok()? {
        Some(
            FeatureGeometry::Revolve { sketch, .. }
            | FeatureGeometry::BaseFlange { sketch, .. }
            | FeatureGeometry::ContourFlange { sketch, .. }
            | FeatureGeometry::Rest { sketch, .. },
        ) => sketch,
        Some(FeatureGeometry::AlongPath {
            section: PathSection::Profile(sketch, _),
            ..
        }) => sketch,
        Some(FeatureGeometry::Loft { sections, .. }) => sections.first()?.0,
        Some(_) => return None,
        None => {
            let (sketch, _, _) = design.feature_profile_input(feature).ok()??;
            return usable(design, sketch);
        }
    };
    usable(design, design.entry_at_index(index)?)
}

/// A sketch that is neither suppressed nor rolled back.
pub(crate) fn usable(design: &Design, sketch: EntryKey) -> Option<EntryKey> {
    (!design.is_suppressed(sketch).unwrap_or(true)
        && !design.is_rolled_back(sketch).unwrap_or(true))
    .then_some(sketch)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Application;
    use cw_design::geometry::{PipeSection, PrimitiveShape};
    use cw_design::sheet_metal::{HemSize, HemStyle, SheetSide};
    use cw_design::sketch_geometry::{SketchDimensionInput, SketchPointRef};

    struct NoAnswers;
    impl crate::documents::Prompter for NoAnswers {
        fn save_changes(&mut self, _: &str) -> crate::documents::SaveChoice {
            crate::documents::SaveChoice::Cancel
        }
        fn save_path(&mut self, _: &str) -> Option<std::path::PathBuf> {
            None
        }
    }

    fn shell() -> Shell {
        Shell::new(Application::start(None))
    }

    fn run(ui: &mut Shell, id: &str, argument: &str) {
        ui.run_command(id, argument, &mut NoAnswers);
    }

    fn design(ui: &mut Shell) -> &mut Design {
        ui.app.documents.active_mut().unwrap().design_mut()
    }

    fn volumes(ui: &mut Shell) -> Vec<f64> {
        design(ui)
            .solid_bodies()
            .iter()
            .map(|b| b.volume(1e-7).unwrap())
            .collect()
    }

    fn near(a: &[f64], b: &[f64]) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6)
    }

    /// OK in the open dialog.
    fn ok(ui: &mut Shell) -> Result<(), String> {
        let result = if let Some(d) = ui.feature_dialog.take() {
            ui.apply_feature_dialog(&d)
        } else if let Some(d) = ui.body_dialog.take() {
            ui.apply_body_dialog(&d)
        } else if let Some(mut d) = ui.sheet_dialog.take() {
            ui.apply_sheet_dialog(&mut d)
        } else if let Some(mut d) = ui.plastic_dialog.take() {
            ui.apply_plastic_dialog(&mut d)
        } else if let Some(d) = ui.design_dialog.take() {
            ui.apply_design_dialog(&d)
        } else if let Some(d) = ui.construction_dialog.take() {
            ui.apply_construction_dialog(&d)
        } else {
            Err(format!("no dialog is open: {}", ui.status))
        };
        ui.settle_edits();
        result
    }

    /// Selects a construction plane and creates a sketch on it, as the user does.
    fn create_sketch(ui: &mut Shell) -> EntryKey {
        let doc = ui.app.documents.active_mut().unwrap();
        let root = doc.design().root_component_key();
        let xy = doc
            .design()
            .origin_construction(root, cw_design::construction::OriginItem::XyPlane)
            .unwrap();
        let entity = crate::shell::BrowserEntities::new(doc.design())
            .resolve(&crate::browser::NodeKind::Construction(xy))
            .unwrap();
        doc.selection.replace(Selection::new(entity, None));
        run(ui, "SketchCreate", "");
        frame(ui);
        ui.sketch.as_ref().unwrap().sketch
    }

    /// One frame of the window.
    fn frame(ui: &mut Shell) {
        let ctx = eframe::egui::Context::default();
        let input = eframe::egui::RawInput {
            screen_rect: Some(eframe::egui::Rect::from_min_size(
                eframe::egui::Pos2::ZERO,
                eframe::egui::vec2(1280.0, 800.0),
            )),
            ..Default::default()
        };
        ctx.run_ui(input, |u| ui.draw(u)).textures_delta.clear();
    }

    fn select(ui: &mut Shell, picks: impl IntoIterator<Item = Selection>) {
        let doc = ui.app.documents.active_mut().unwrap();
        doc.selection.clear();
        for p in picks {
            doc.selection.add(p);
        }
    }

    /// A 2 x 2 x 1 block made with the commands: the sketch and the extrude.
    fn block(ui: &mut Shell) -> (EntryKey, EntryKey) {
        let sketch = create_sketch(ui);
        design(ui)
            .add_sketch_two_point_rectangle(sketch, [0., 0.], [2., 2.])
            .unwrap();
        run(ui, "SketchStop", "");
        select(ui, [profile_pick(sketch, 0)]);
        run(ui, "Extrude", "");
        let Some(FeatureDialog::Extrude { distance, .. }) = ui.feature_dialog.as_mut() else {
            panic!("no extrude dialog");
        };
        *distance = "10".to_owned();
        ok(ui).unwrap();
        let extrude = design(ui).entries()[1];
        (sketch, extrude)
    }

    #[test]
    fn a_reopened_sketch_changes_the_body_when_it_finishes() {
        let mut ui = shell();
        let (sketch, extrude) = block(&mut ui);
        assert!(near(&volumes(&mut ui), &[4.0]));
        assert!(ui.sketch.is_none());
        run(&mut ui, "SketchActivate", &timeline_entity_id(sketch));
        assert_eq!(ui.sketch.as_ref().unwrap().sketch, sketch);
        assert!(design(&mut ui).is_rolled_back(extrude).unwrap());
        assert!(volumes(&mut ui).is_empty());
        // Hold the rectangle and drive its first side to 3 cm: the body follows on Finish
        // Sketch.
        for side in 0..4 {
            select(&mut ui, [curve_pick(sketch, side)]);
            run(&mut ui, "ConstraintHorizontalVertical", "");
            assert_eq!(ui.status, "");
        }
        design(&mut ui)
            .add_sketch_dimension_between(
                sketch,
                SketchDimensionInput::Distance {
                    points: [SketchPointRef::Start(0), SketchPointRef::End(0)],
                    axis: cw_design::sketch_geometry::SketchDistanceAxis::Aligned,
                    text: [1., -1., 0.],
                },
                "30 mm",
            )
            .unwrap();
        run(&mut ui, "SketchStop", "");
        assert!(ui.sketch.is_none());
        assert!(!design(&mut ui).is_rolled_back(extrude).unwrap());
        assert!(near(&volumes(&mut ui), &[6.0]), "{:?}", volumes(&mut ui));
        // Undo returns to the sketch, then takes the dimension, then the opening.
        run(&mut ui, "UndoCommand", "");
        assert_eq!(ui.sketch.as_ref().unwrap().sketch, sketch);
        run(&mut ui, "UndoCommand", "");
        for _ in 0..4 {
            run(&mut ui, "UndoCommand", "");
            assert!(ui.sketch.is_some());
        }
        run(&mut ui, "UndoCommand", "");
        assert!(ui.sketch.is_none());
        assert!(near(&volumes(&mut ui), &[4.0]));
        for _ in 0..7 {
            run(&mut ui, "RedoCommand", "");
        }
        assert!(ui.sketch.is_none());
        assert!(near(&volumes(&mut ui), &[6.0]));
    }

    #[test]
    fn creating_a_sketch_is_one_undo_step_and_a_model_command_finishes_it() {
        let mut ui = shell();
        let steps = design(&mut ui).undo_labels().len();
        let sketch = create_sketch(&mut ui);
        assert_eq!(design(&mut ui).undo_labels().len(), steps + 1);
        run(&mut ui, "UndoCommand", "");
        assert!(ui.sketch.is_none() && design(&mut ui).entries().is_empty());
        run(&mut ui, "RedoCommand", "");
        assert_eq!(ui.sketch.as_ref().unwrap().sketch, sketch);
        design(&mut ui)
            .add_sketch_circle(sketch, [0.; 3], 1.0)
            .unwrap();
        select(&mut ui, [profile_pick(sketch, 0)]);
        run(&mut ui, "Extrude", "");
        assert!(ui.sketch.is_none());
        assert_eq!(ui.selected_profiles(), vec![(sketch, 0)]);
        assert_eq!(design(&mut ui).open_sketch(), None);
    }

    #[test]
    fn a_sketch_opens_from_its_selected_geometry_and_the_profile_of_a_feature() {
        let mut ui = shell();
        let (sketch, extrude) = block(&mut ui);
        select(&mut ui, [curve_pick(sketch, 1)]);
        run(&mut ui, "SketchActivate", "");
        assert!(ui.sketch.is_some());
        run(&mut ui, "SketchStop", "");
        run(
            &mut ui,
            "ProfileSketchActivate",
            &timeline_entity_id(extrude),
        );
        assert_eq!(ui.sketch.as_ref().unwrap().sketch, sketch);
        run(&mut ui, "SketchStop", "");
        select(&mut ui, []);
        run(&mut ui, "SketchActivate", "");
        assert!(ui.sketch.is_none() && ui.status.contains("select a sketch"));
        // The timeline's double-click runs Edit Feature on a sketch too.
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(sketch));
        assert!(ui.sketch.is_some());
    }

    #[test]
    fn a_reopened_extrude_shows_its_inputs_and_changes_in_place() {
        let mut ui = shell();
        let (sketch, extrude) = block(&mut ui);
        let p = design(&mut ui).entry_parameters(extrude)[0];
        design(&mut ui)
            .add_user_parameter(
                "deep",
                &cw_design::ValueInput::Expression("1 cm".to_owned()),
                "mm",
                "",
            )
            .unwrap();
        design(&mut ui)
            .set_parameter_expression(p, "deep * 2")
            .unwrap();
        let steps = design(&mut ui).undo_labels().len();
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(extrude));
        assert_eq!(
            ui.feature_dialog,
            Some(FeatureDialog::Extrude {
                distance: "deep * 2".to_owned(),
                operation: BodyOperation::NewBody,
            })
        );
        assert_eq!(ui.selected_profiles(), vec![(sketch, 0)]);
        assert!(volumes(&mut ui).is_empty());
        frame(&mut ui);
        assert!(ui.feature_dialog.is_some());
        // Cancel leaves everything as it was.
        run(&mut ui, "CancelCommand", "");
        assert!(ui.feature_dialog.is_none() && ui.feature_edit.is_none());
        assert_eq!(design(&mut ui).undo_labels().len(), steps);
        assert!(near(&volumes(&mut ui), &[8.0]));
        // A changed distance: one undo step on the same item.
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(extrude));
        if let Some(FeatureDialog::Extrude { distance, .. }) = ui.feature_dialog.as_mut() {
            *distance = "deep * 3".to_owned();
        }
        ok(&mut ui).unwrap();
        assert!(near(&volumes(&mut ui), &[12.0]));
        assert_eq!(design(&mut ui).undo_labels().len(), steps + 1);
        assert_eq!(design(&mut ui).entries().len(), 2);
        run(&mut ui, "UndoCommand", "");
        assert!(near(&volumes(&mut ui), &[8.0]));
        run(&mut ui, "RedoCommand", "");
        assert!(near(&volumes(&mut ui), &[12.0]));
    }

    #[test]
    fn a_changed_operation_joins_and_cuts_the_earlier_body() {
        let mut ui = shell();
        block(&mut ui);
        let sketch = create_sketch(&mut ui);
        design(&mut ui)
            .add_sketch_two_point_rectangle(sketch, [0.5, 0.5], [1.5, 1.5])
            .unwrap();
        run(&mut ui, "SketchStop", "");
        select(&mut ui, [profile_pick(sketch, 0)]);
        run(&mut ui, "Extrude", "");
        if let Some(FeatureDialog::Extrude {
            distance,
            operation,
        }) = ui.feature_dialog.as_mut()
        {
            *distance = "2 cm".to_owned();
            assert_eq!(*operation, BodyOperation::Join);
        }
        ok(&mut ui).unwrap();
        assert!(near(&volumes(&mut ui), &[5.0]));
        let second = design(&mut ui).entries()[3];
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(second));
        // The earlier body is there to see while the feature is edited.
        assert!(near(&volumes(&mut ui), &[4.0]));
        if let Some(FeatureDialog::Extrude { operation, .. }) = ui.feature_dialog.as_mut() {
            *operation = BodyOperation::Cut;
        }
        ok(&mut ui).unwrap();
        assert!(near(&volumes(&mut ui), &[3.0]));
    }

    #[test]
    fn another_command_takes_valid_inputs_and_drops_invalid_ones() {
        let mut ui = shell();
        let (_, extrude) = block(&mut ui);
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(extrude));
        if let Some(FeatureDialog::Extrude { distance, .. }) = ui.feature_dialog.as_mut() {
            *distance = "20".to_owned();
        }
        run(&mut ui, "PrimitiveBox", "");
        assert!(matches!(
            ui.feature_dialog,
            Some(FeatureDialog::Primitive { .. })
        ));
        assert!(near(&volumes(&mut ui), &[8.0]));
        ui.feature_dialog = None;
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(extrude));
        if let Some(FeatureDialog::Extrude { distance, .. }) = ui.feature_dialog.as_mut() {
            *distance = "no such name".to_owned();
        }
        run(&mut ui, "PrimitiveBox", "");
        assert!(near(&volumes(&mut ui), &[8.0]));
        ui.feature_dialog = None;
        // Undo during an edit only cancels it.
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(extrude));
        run(&mut ui, "UndoCommand", "");
        assert!(ui.feature_dialog.is_none());
        assert!(near(&volumes(&mut ui), &[8.0]));
        // A failed OK keeps the dialog's feature as it was.
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(extrude));
        select(&mut ui, []);
        assert!(ok(&mut ui).is_err());
        assert!(near(&volumes(&mut ui), &[8.0]));
    }

    /// Reopens a feature and presses OK: the feature, its values and the bodies stay the
    /// same, and nothing had to be kept as coordinates when `linked`.
    fn unchanged(ui: &mut Shell, name: &str, feature: EntryKey, linked: bool) {
        let before = (
            volumes(ui),
            design(ui).feature_geometry(feature).unwrap(),
            design(ui).feature_expressions(feature),
            design(ui).entries(),
        );
        run(ui, "EditFeatureCommand", &timeline_entity_id(feature));
        assert!(ui.feature_edit.is_some(), "{name}: {}", ui.status);
        let session = ui.feature_edit.clone().unwrap();
        assert_eq!(
            session.plane.is_none()
                && session.axes.iter().all(|a| a.pick.is_some())
                && session.point.is_none(),
            linked,
            "{name}: {session:?}"
        );
        frame(ui);
        ok(ui).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert!(near(&volumes(ui), &before.0), "{name}: bodies");
        assert_eq!(
            design(ui).feature_geometry(feature).unwrap(),
            before.1,
            "{name}"
        );
        assert_eq!(design(ui).feature_expressions(feature), before.2, "{name}");
        assert_eq!(design(ui).entries(), before.3, "{name}");
    }

    #[test]
    fn a_hole_reopens_with_its_face_where_a_plane_lies_on_it() {
        let mut ui = shell();
        block(&mut ui);
        let d = design(&mut ui);
        let root = d.root_component_key();
        let xy = d
            .origin_construction(root, cw_design::construction::OriginItem::XyPlane)
            .unwrap();
        let mut input = d.create_construction_plane_input(root, None).unwrap();
        input
            .set_by_offset(
                d,
                &cw_design::construction::ConstructionEntity::Construction(xy),
                &cw_design::ValueInput::Expression("10 mm".to_owned()),
            )
            .unwrap();
        let plane = d.add_construction_plane(&input).unwrap();
        let at = d.construction_plane_geometry(&plane).unwrap().origin;
        assert!(close(at, [0., 0., 1.]));
        // The plane's origin is a corner of the block: drill where both meet inside it.
        let hole = d.add_hole(at, [0., 0., -1.], "3 mm", "5 mm").unwrap();
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(hole));
        let doc = ui.app.documents.active().unwrap();
        let picks: Vec<_> = doc.selection.iter().collect();
        assert!(picks.len() == 1 && picks[0].entity.id().starts_with("face:"));
        if let Some(FeatureDialog::Hole { depth, .. }) = ui.feature_dialog.as_mut() {
            *depth = "6 mm".to_owned();
        }
        ok(&mut ui).unwrap();
        let depths = design(&mut ui).feature_expressions(hole);
        assert!(depths.iter().any(|(_, e)| e == "6 mm"), "{depths:?}");
    }

    #[test]
    fn a_pattern_keeps_its_hidden_directions() {
        use cw_design::construction::OriginItem;
        let mut ui = shell();
        block(&mut ui);
        let d = design(&mut ui);
        let root = d.root_component_key();
        let axes =
            [OriginItem::XAxis, OriginItem::YAxis].map(|a| d.origin_construction(root, a).unwrap());
        for a in &axes {
            d.set_construction_light_bulb(a, true).unwrap();
        }
        let mut picks = vec![body_pick(0)];
        picks.extend(
            axes.iter()
                .map(|a| Selection::new(viewport::construction_entity(a), None)),
        );
        select(&mut ui, picks);
        run(&mut ui, "PatternRectangular", "");
        let set = |ui: &mut Shell, by: &str| {
            let Some(FeatureDialog::RectangularPattern {
                quantity, distance, ..
            }) = ui.feature_dialog.as_mut()
            else {
                panic!("{}", ui.status)
            };
            *quantity = ["2".to_owned(), "2".to_owned()];
            *distance = [by.to_owned(), by.to_owned()];
        };
        set(&mut ui, "30");
        ok(&mut ui).unwrap();
        assert_eq!(volumes(&mut ui).len(), 4);
        let pattern = *design(&mut ui).entries().last().unwrap();
        design(&mut ui)
            .set_construction_light_bulb(&axes[1], false)
            .unwrap();
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(pattern));
        set(&mut ui, "50");
        ok(&mut ui).unwrap();
        assert_eq!(volumes(&mut ui).len(), 4);
        let far = design(&mut ui)
            .solid_bodies()
            .iter()
            .map(|b| b.bounding_box())
            .fold(0., |m: f64, b| m.max(b.max.y));
        assert!((far - 7.).abs() < 1e-6, "{far}");
    }

    #[test]
    fn features_keep_inputs_of_hidden_bodies_and_sketches() {
        let mut ui = shell();
        let (sketch, extrude) = block(&mut ui);
        let hide = |ui: &mut Shell, e: cw_design::Entity| {
            design(ui).set_light_bulb_on(&[e], false).unwrap();
        };
        hide(&mut ui, cw_design::Entity::Feature(sketch));
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(extrude));
        if let Some(FeatureDialog::Extrude { distance, .. }) = ui.feature_dialog.as_mut() {
            *distance = "20".to_owned();
        }
        ok(&mut ui).unwrap();
        assert!(near(&volumes(&mut ui), &[8.0]));
        // A hole in the top, by the face, while its body is hidden.
        let hole = design(&mut ui)
            .add_hole_on(Some((0, 1)), [0.5, 0.5, 2.], [0., 0., -1.], "3 mm", "5 mm")
            .unwrap();
        let before = design(&mut ui).feature_geometry(hole).unwrap();
        let key = design(&mut ui).solid_body_keys()[&0];
        hide(&mut ui, cw_design::Entity::Body(key));
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(hole));
        ok(&mut ui).unwrap();
        assert_eq!(design(&mut ui).feature_geometry(hole).unwrap(), before);
    }

    #[test]
    fn a_hole_goes_with_its_face_when_that_moves() {
        let mut ui = shell();
        let (_, extrude) = block(&mut ui);
        let meshes = ui.body_meshes();
        let top = meshes
            .faces
            .iter()
            .find(|f| f.plane.is_some_and(|(_, n)| n.z > 0.9))
            .unwrap();
        let mut pick = face_pick(top.body, top.face);
        pick.point = Some([0.9, 0.9, 1.]);
        select(&mut ui, [pick]);
        run(&mut ui, "FusionHoleCommand", "");
        let Some(FeatureDialog::Hole { diameter, depth }) = ui.feature_dialog.as_mut() else {
            panic!("{}", ui.status)
        };
        (*diameter, *depth) = ("2 mm".to_owned(), "3 mm".to_owned());
        ok(&mut ui).unwrap();
        let taken = 4. - volumes(&mut ui)[0];
        assert!(taken > 0.009, "{taken}");
        let hole = *design(&mut ui).entries().last().unwrap();
        let height = design(&mut ui).entry_parameters(extrude)[0];
        design(&mut ui)
            .set_parameter_expression(height, "20 mm")
            .unwrap();
        // Blind from the new top: the same amount taken, and an opening at the top.
        assert!((8. - volumes(&mut ui)[0] - taken).abs() < 1e-9);
        let deepest = |ui: &mut Shell| {
            let bodies = design(ui).solid_bodies();
            let at = bodies[0].vertices().len();
            let topo = bodies[0].topology();
            assert!(at > 8);
            bodies[0]
                .vertices()
                .into_iter()
                .filter_map(|v| topo.vertex(v))
                .map(|v| v.point.z)
                .filter(|z| *z > 1e-6)
                .fold(f64::MAX, f64::min)
        };
        assert!(deepest(&mut ui) > 1.5);
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(hole));
        let doc = ui.app.documents.active().unwrap();
        let picks: Vec<_> = doc.selection.iter().cloned().collect();
        assert_eq!(picks.len(), 1);
        assert!(close(picks[0].point.unwrap(), [0.9, 0.9, 2.]));
        ok(&mut ui).unwrap();
        assert!((8. - volumes(&mut ui)[0] - taken).abs() < 1e-9);
        assert!(deepest(&mut ui) > 1.5);
    }

    #[test]
    fn a_hole_goes_with_its_face_when_that_turns() {
        use cw_design::sketch_geometry::SketchItem;
        let mut ui = shell();
        let d = design(&mut ui);
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        let corners = [[0., 0.], [5., 0.], [-1., 5.]];
        d.add_sketch_closed_polyline(k, &corners).unwrap();
        d.add_extrude_simple(k, 0, "10 mm", 3).unwrap();
        let meshes = ui.body_meshes();
        let side = meshes
            .faces
            .iter()
            .find(|f| f.plane.is_some_and(|(_, n)| n.y < -0.9))
            .unwrap();
        let mut pick = face_pick(side.body, side.face);
        pick.point = Some([1.5, 0., 0.5]);
        select(&mut ui, [pick]);
        run(&mut ui, "FusionHoleCommand", "");
        let Some(FeatureDialog::Hole { diameter, depth }) = ui.feature_dialog.as_mut() else {
            panic!("{}", ui.status)
        };
        (*diameter, *depth) = ("1 mm".to_owned(), "1 mm".to_owned());
        let whole = volumes(&mut ui)[0];
        ok(&mut ui).unwrap();
        let taken = whole - volumes(&mut ui)[0];
        assert!(taken > 7e-4, "{taken}");
        let hole = *design(&mut ui).entries().last().unwrap();
        // The far end of the line along X turns it by 70 degrees.
        let d = design(&mut ui);
        d.edit_sketch_entry(k).unwrap();
        let corner = SketchItem::Point(SketchPointRef::End(0));
        assert!(
            d.drag_sketch_item(k, corner, [5., 0.], [1.71, 4.7])
                .unwrap()
        );
        d.finish_sketch().unwrap();
        let now = |ui: &mut Shell| design(ui).sketch_profile_area(k, 0).unwrap() - volumes(ui)[0];
        assert!((now(&mut ui) - taken).abs() < 1e-6, "{}", now(&mut ui));
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(hole));
        let doc = ui.app.documents.active().unwrap();
        let picks: Vec<_> = doc.selection.iter().cloned().collect();
        assert_eq!(picks.len(), 1);
        // On the turned line: 1.5 along X from its start, projected.
        let length = 1.71_f64.hypot(4.7);
        let (x, y) = (1.71 / length, 4.7 / length);
        let along = 1.5 * x;
        assert!(close(picks[0].point.unwrap(), [along * x, along * y, 0.5]));
        ok(&mut ui).unwrap();
        assert!((now(&mut ui) - taken).abs() < 1e-6);
    }

    /// Runs Edit Feature, changes the dialog and accepts it.
    fn edited(ui: &mut Shell, entry: EntryKey, change: impl FnOnce(&mut Shell)) {
        run(ui, "EditFeatureCommand", &timeline_entity_id(entry));
        assert!(ui.feature_edit.is_some(), "{}", ui.status);
        change(ui);
        ok(ui).unwrap();
    }

    #[test]
    fn a_hole_keeps_its_place_when_only_its_depth_changes() {
        use cw_design::sketch_geometry::SketchItem;
        let mut ui = shell();
        let d = design(&mut ui);
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_closed_polyline(k, &[[0., 0.], [5., 0.], [-1., 5.]])
            .unwrap();
        d.add_extrude_simple(k, 0, "10 mm", 3).unwrap();
        let meshes = ui.body_meshes();
        let side = meshes
            .faces
            .iter()
            .find(|f| f.plane.is_some_and(|(_, n)| n.y < -0.9))
            .unwrap();
        let mut pick = face_pick(side.body, side.face);
        pick.point = Some([1.5, 0., 0.5]);
        select(&mut ui, [pick]);
        run(&mut ui, "FusionHoleCommand", "");
        if let Some(FeatureDialog::Hole { diameter, depth }) = ui.feature_dialog.as_mut() {
            (*diameter, *depth) = ("1 mm".to_owned(), "1 mm".to_owned());
        }
        ok(&mut ui).unwrap();
        let hole = *design(&mut ui).entries().last().unwrap();
        let place = |ui: &mut Shell| match design(ui).feature_geometry(hole).unwrap() {
            Some(FeatureGeometry::Hole {
                point,
                direction,
                face,
            }) => (point, direction, face),
            other => panic!("{other:?}"),
        };
        let first = place(&mut ui);
        let turn = |ui: &mut Shell, from: [f64; 2], to: [f64; 2]| {
            let d = design(ui);
            d.edit_sketch_entry(k).unwrap();
            let corner = SketchItem::Point(SketchPointRef::End(0));
            assert!(d.drag_sketch_item(k, corner, from, to).unwrap());
            d.finish_sketch().unwrap();
        };
        turn(&mut ui, [5., 0.], [1.71, 4.7]);
        edited(&mut ui, hole, |ui| {
            if let Some(FeatureDialog::Hole { depth, .. }) = ui.feature_dialog.as_mut() {
                *depth = "2 mm".to_owned();
            }
        });
        assert_eq!(place(&mut ui), first);
        let depths = design(&mut ui).feature_expressions(hole);
        assert!(depths.iter().any(|(_, e)| e == "2 mm"), "{depths:?}");
        turn(&mut ui, [1.71, 4.7], [5., 0.]);
        // The opening is back at 15 mm: the rim lies about it.
        let rim = |ui: &mut Shell| {
            let bodies = design(ui).solid_bodies();
            let topo = bodies[0].topology();
            let on: Vec<f64> = bodies[0]
                .vertices()
                .into_iter()
                .filter_map(|v| topo.vertex(v))
                .map(|v| v.point)
                .filter(|p| p.y.abs() < 1e-9 && p.z > 0.1 && p.z < 0.9)
                .map(|p| p.x)
                .collect();
            assert!(!on.is_empty());
            on.iter().sum::<f64>() / on.len() as f64
        };
        assert!((rim(&mut ui) - 1.5).abs() < 0.051, "{}", rim(&mut ui));
        // Another place on the face is taken.
        edited(&mut ui, hole, |ui| {
            let mut pick = face_pick(side.body, side.face);
            pick.point = Some([3., 0., 0.5]);
            select(ui, [pick]);
        });
        assert!(close(place(&mut ui).0, [3., 0., 0.5]));
    }

    #[test]
    fn dialogs_keep_the_places_they_were_given() {
        let mut ui = shell();
        block(&mut ui);
        // Values a selection gives back only to rounding: each a hair off what is there.
        let hair = 4e-10;
        let d = design(&mut ui);
        let tilt = {
            let (s, c) = 0.3_f64.sin_cos();
            [
                c, -s, 0., 0.3, s, c, 0., 0.7, 0., 0., 1., 0., 0., 0., 0., 1.,
            ]
        };
        let made = [
            d.add_scale_bodies(&[0], [2., 2., hair], "1.5").unwrap(),
            d.add_mirror(&[d.entries()[1]], [0., 0., hair], [0., 0., 1.])
                .unwrap(),
            d.add_split_body(0, [0., 0., 0.4 + hair], [0., 0., 1.])
                .unwrap(),
            d.add_move_bodies(&[0], tilt, false).unwrap(),
            d.add_primitive(
                PrimitiveShape::Box,
                SketchPlane {
                    origin: [9., 9., hair],
                    ..SketchPlane::XY
                },
                &["1 cm", "2 cm", "3 cm"],
                3,
            )
            .unwrap(),
        ];
        for key in made {
            let before = design(&mut ui).feature_geometry(key).unwrap();
            edited(&mut ui, key, |ui| {
                if let Some(FeatureDialog::Primitive { values, .. }) = ui.feature_dialog.as_mut() {
                    values[0] = "2 cm".to_owned();
                }
                if let Some(BodyDialog::Scale { factor }) = ui.body_dialog.as_mut() {
                    *factor = "1.25".to_owned();
                }
            });
            assert_eq!(design(&mut ui).feature_geometry(key).unwrap(), before);
        }
        // A turn with a shift along its axis is not in the fields: it is not lost to them.
        let mut screw = tilt;
        screw[11] = 0.1;
        let key = design(&mut ui).add_move_bodies(&[0], screw, false).unwrap();
        let before = design(&mut ui).feature_geometry(key).unwrap();
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(key));
        assert!(ui.feature_edit.is_none() && ui.status.contains("shift along its axis"));
        assert_eq!(design(&mut ui).feature_geometry(key).unwrap(), before);
    }

    #[test]
    fn inputs_keep_their_references_beside_others_that_lie_there() {
        use cw_design::RevolveAxisInput as Axis;
        use cw_design::construction::OriginItem;
        let mut ui = shell();
        // The block's upright edge at the origin, two sketch lines on it and the Z axis.
        block(&mut ui);
        let d = design(&mut ui);
        let root = d.root_component_key();
        let [x, z] =
            [OriginItem::XAxis, OriginItem::ZAxis].map(|a| d.origin_construction(root, a).unwrap());
        for a in [&x, &z] {
            d.set_construction_light_bulb(a, true).unwrap();
        }
        let upright = |d: &mut Design| {
            let k = d.add_sketch_on_frame(None, SketchPlane::XZ).unwrap();
            let y = d.sketch_shapes(k).unwrap().plane.y_axis[2];
            d.add_sketch_line(k, [0.; 3], [0., y, 0.]).unwrap();
            k
        };
        let (decoy, own) = (upright(d), upright(d));
        let side = d.add_sketch_on_frame(None, SketchPlane::XZ).unwrap();
        d.add_sketch_two_point_rectangle(side, [5., 0.], [6., 1.])
            .unwrap();
        d.add_sketch_two_point_rectangle(side, [8., 0.], [9., 1.])
            .unwrap();
        let (o, up) = ([0.; 3], [0., 0., 1.]);
        let new = BodyOperation::NewBody;
        let circular = BodyPattern::Circular {
            origin: o,
            axis: up,
            symmetric: false,
        };
        let grid = BodyPattern::Rectangular {
            directions: [[1., 0., 0.], up],
            spacing: true,
            symmetric: [false; 2],
        };
        let flip = BodyPattern::Reflection {
            origin: [0., 0., 0.],
            normal: up,
            combine: false,
        };
        let on_x = PatternInput::Construction(x);
        let made = [
            d.add_revolve_about(side, 0, Axis::Fixed(o, up), "90 deg", None, new)
                .unwrap(),
            d.add_revolve_about(side, 0, Axis::Line(own, 0), "90 deg", None, new)
                .unwrap(),
            d.move_on_axis(&[1], Axis::Fixed(o, up), "10 deg", true)
                .unwrap(),
            d.move_on_axis(&[1], Axis::Line(own, 0), "10 deg", true)
                .unwrap(),
            d.pattern_bodies_with_guides(&[1], circular.clone(), &["3", "360 deg"], &[], &[])
                .unwrap(),
            d.pattern_bodies_with_guides(
                &[1],
                circular,
                &["3", "360 deg"],
                &[],
                &[Some(PatternInput::Line(own, 0))],
            )
            .unwrap(),
            d.pattern_bodies_with_guides(
                &[1],
                grid.clone(),
                &["2", "2", "3 cm", "4 cm"],
                &[],
                &[Some(on_x)],
            )
            .unwrap(),
            d.pattern_bodies_with_guides(&[1], grid, &["2", "2", "3 cm", "4 cm"], &[], &[])
                .unwrap(),
            d.pattern_bodies_with_guides(&[1], flip, &[], &[], &[])
                .unwrap(),
        ];
        let plane = design(&mut ui)
            .origin_construction(root, OriginItem::XyPlane)
            .unwrap();
        design(&mut ui)
            .set_construction_light_bulb(&plane, true)
            .unwrap();
        for (i, key) in made.into_iter().enumerate() {
            let before = design(&mut ui).feature_geometry(key).unwrap();
            edited(&mut ui, key, |ui| {
                if let Some(BodyDialog::Revolve { angle, .. } | BodyDialog::Move { angle, .. }) =
                    ui.body_dialog.as_mut()
                {
                    *angle = "45 deg".to_owned();
                }
                match ui.feature_dialog.as_mut() {
                    Some(FeatureDialog::CircularPattern { angle, .. }) => {
                        *angle = "180 deg".to_owned();
                    }
                    Some(FeatureDialog::RectangularPattern { distance, .. }) => {
                        distance[0] = "5 cm".to_owned();
                    }
                    _ => {}
                }
            });
            let after = design(&mut ui).feature_geometry(key).unwrap();
            assert_eq!(after, before, "feature {i}");
        }
        // Another profile is picked: the axis is still not one of the sketch lines.
        let revolve = made[0];
        edited(&mut ui, revolve, |ui| {
            let doc = ui.app.documents.active_mut().unwrap();
            let axis: Vec<_> = doc.selection.iter().skip(1).cloned().collect();
            assert_eq!(axis.len(), 1);
            doc.selection.replace(profile_pick(side, 1));
            for a in axis {
                doc.selection.add(a);
            }
        });
        let Some(FeatureGeometry::Revolve { profile, line, .. }) =
            design(&mut ui).feature_geometry(revolve).unwrap()
        else {
            panic!("a revolve")
        };
        assert_eq!((profile, line), (1, None));
        // The line that lay there can go.
        design(&mut ui).delete_object(decoy).unwrap();
        for key in [made[0], made[1], made[2]] {
            assert_eq!(
                design(&mut ui).health_state(key).unwrap(),
                cw_design::HealthState::HealthyFeatureHealthState
            );
        }
    }

    /// The fields, by path, in which two geometries differ.
    fn differing(a: &FeatureGeometry, b: &FeatureGeometry) -> Vec<String> {
        use serde_json::Value;
        fn walk(path: &str, a: &Value, b: &Value, out: &mut Vec<String>) {
            match (a, b) {
                (Value::Object(x), Value::Object(y)) => {
                    let keys: std::collections::BTreeSet<_> = x.keys().chain(y.keys()).collect();
                    for k in keys {
                        let of = |m: &serde_json::Map<String, Value>| {
                            m.get(k).cloned().unwrap_or_default()
                        };
                        walk(&format!("{path}.{k}"), &of(x), &of(y), out);
                    }
                }
                (Value::Array(x), Value::Array(y))
                    if x.len() == y.len() && x.iter().any(|v| !v.is_number()) =>
                {
                    for (i, (x, y)) in x.iter().zip(y).enumerate() {
                        walk(&format!("{path}.{i}"), x, y, out);
                    }
                }
                _ if a != b => out.push(path.to_owned()),
                _ => {}
            }
        }
        let mut out = Vec::new();
        let value = |g: &FeatureGeometry| serde_json::to_value(g).unwrap();
        walk("", &value(a), &value(b), &mut out);
        out
    }

    /// Edits a feature by taking one selection out and putting another in, and says which
    /// fields that changed; the feature is then as it was.
    fn swapped(
        ui: &mut Shell,
        name: &str,
        key: EntryKey,
        out: Option<Selection>,
        into: Selection,
    ) -> Vec<String> {
        let before = design(ui).feature_geometry(key).unwrap().unwrap();
        edited(ui, key, |ui| {
            let doc = ui.app.documents.active_mut().unwrap();
            if let Some(out) = &out {
                assert!(
                    doc.selection.remove(&out.entity),
                    "{name}: {out:?} is not shown"
                );
            }
            doc.selection.add(into);
        });
        let after = design(ui).feature_geometry(key).unwrap().unwrap();
        design(ui).undo().unwrap();
        assert_eq!(
            design(ui).feature_geometry(key).unwrap().as_ref(),
            Some(&before)
        );
        differing(&before, &after)
    }

    #[test]
    fn an_input_changed_alone_leaves_the_others() {
        use cw_design::RevolveAxisInput as Axis;
        use cw_design::construction::OriginItem;
        let mut ui = shell();
        let d = design(&mut ui);
        let boxes = [0., 20., 40.].map(|x| {
            let at = SketchPlane {
                origin: [x, 0., 0.],
                ..SketchPlane::XY
            };
            d.add_primitive(PrimitiveShape::Box, at, &["1 cm", "1 cm", "1 cm"], 3)
                .unwrap()
        });
        let root = d.root_component_key();
        let [z, xy] = [OriginItem::ZAxis, OriginItem::XyPlane]
            .map(|o| d.origin_construction(root, o).unwrap());
        for k in [&z, &xy] {
            d.set_construction_light_bulb(k, true).unwrap();
        }
        let (z, xy) = (
            Selection::new(viewport::construction_entity(&z), None),
            Selection::new(viewport::construction_entity(&xy), None),
        );
        let lines = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_line(lines, [-5., 0., 0.], [-5., 3., 0.])
            .unwrap();
        d.add_sketch_line(lines, [-7., 1., 0.], [-6., 3., 0.])
            .unwrap();
        let shapes = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        for y in [0., 5.] {
            d.add_sketch_two_point_rectangle(shapes, [-3., y], [-2., y + 1.])
                .unwrap();
        }
        let (one, two) = (curve_pick(lines, 0), curve_pick(lines, 1));
        // Places nothing in the design has any more.
        let (o, way) = ([0.37, -1.1, 0.2], [0.78, 1.04, 0.]);
        let new = BodyOperation::NewBody;
        let circular = BodyPattern::Circular {
            origin: o,
            axis: way,
            symmetric: false,
        };
        let grid = BodyPattern::Rectangular {
            directions: [[0., 3., 0.], way],
            spacing: true,
            symmetric: [false; 2],
        };
        let flip = BodyPattern::Reflection {
            origin: o,
            normal: [0.6, 0.8, 0.],
            combine: false,
        };
        let turn = {
            let (s, c) = 0.3_f64.sin_cos();
            [
                c, -s, 0., 0.3, s, c, 0., 0.7, 0., 0., 1., 0., 0., 0., 0., 1.,
            ]
        };
        let count = &["2", "2", "3 cm", "4 cm"];
        let grid = d
            .pattern_bodies_with_guides(
                &[0],
                grid,
                count,
                &[],
                &[Some(PatternInput::Line(lines, 0))],
            )
            .unwrap();
        let (b0, b1, b2) = (body_pick(0), body_pick(1), body_pick(2));
        let other = boxes.map(entry_pick);
        let mut wrong = Vec::new();
        let mut case = |ui: &mut Shell,
                        name: &str,
                        key: EntryKey,
                        out: Option<&Selection>,
                        into: &Selection,
                        fields: &[&str]| {
            let found = swapped(ui, name, key, out.cloned(), into.clone());
            if found != fields {
                wrong.push(format!("{name}: {found:?}, not {fields:?}"));
            }
        };
        let u = &mut ui;
        case(
            u,
            "grid seed",
            grid,
            Some(&b0),
            &b1,
            &[".BodyPattern.bodies"],
        );
        let first = [
            ".BodyPattern.guides.0.Line",
            ".BodyPattern.layout.Rectangular.directions.0",
        ];
        case(u, "grid first", grid, Some(&one), &two, &first);
        let second = [
            ".BodyPattern.guides",
            ".BodyPattern.layout.Rectangular.directions.1",
        ];
        case(u, "grid second", grid, None, &z, &second);
        design(u).undo().unwrap();

        let key = design(u)
            .pattern_bodies_with_guides(&[0], circular, &["3", "360 deg"], &[], &[])
            .unwrap();
        case(
            u,
            "ring seed",
            key,
            Some(&b0),
            &b1,
            &[".BodyPattern.bodies"],
        );
        let axis = [
            ".BodyPattern.guides",
            ".BodyPattern.layout.Circular.axis",
            ".BodyPattern.layout.Circular.origin",
        ];
        case(u, "ring axis", key, None, &one, &axis);
        design(u).undo().unwrap();

        let key = design(u)
            .pattern_bodies_with_guides(&[0], flip, &[], &[], &[])
            .unwrap();
        case(
            u,
            "mirror seed",
            key,
            Some(&b0),
            &b1,
            &[".BodyPattern.bodies"],
        );
        let plane = [
            ".BodyPattern.guides",
            ".BodyPattern.layout.Reflection.normal",
            ".BodyPattern.layout.Reflection.origin",
        ];
        case(u, "mirror plane", key, None, &xy, &plane);
        design(u).undo().unwrap();

        let key = design(u)
            .add_rectangular_pattern(&[boxes[0]], [[0., 0.7, 0.1], way], "2", "3 cm", "2", "4 cm")
            .unwrap();
        let features = [".RectangularPattern.features"];
        case(
            u,
            "feature grid",
            key,
            Some(&other[0]),
            &other[1],
            &features,
        );
        let first = [".RectangularPattern.directions.0"];
        case(u, "feature grid first", key, None, &one, &first);
        design(u).undo().unwrap();
        let key = design(u)
            .add_circular_pattern(&[boxes[0]], o, way, "3", "360 deg")
            .unwrap();
        let features = [".CircularPattern.features"];
        case(
            u,
            "feature ring",
            key,
            Some(&other[0]),
            &other[1],
            &features,
        );
        design(u).undo().unwrap();
        let key = design(u)
            .add_mirror(&[boxes[0]], o, [0.6, 0.8, 0.])
            .unwrap();
        case(
            u,
            "feature mirror",
            key,
            Some(&other[0]),
            &other[1],
            &[".Mirror.features"],
        );
        design(u).undo().unwrap();

        let (far, up) = ([-4.1, 0.3, 0.], [0., 1.7, 0.]);
        let key = design(u)
            .add_revolve_about(shapes, 0, Axis::Fixed(far, up), "90 deg", None, new)
            .unwrap();
        let (p0, p1) = (profile_pick(shapes, 0), profile_pick(shapes, 1));
        case(
            u,
            "revolve profile",
            key,
            Some(&p0),
            &p1,
            &[".Revolve.profile"],
        );
        let axis = [".Revolve.axis", ".Revolve.line", ".Revolve.origin"];
        case(u, "revolve axis", key, None, &one, &axis);
        design(u).undo().unwrap();

        let key = design(u)
            .move_on_axis(&[0], Axis::Fixed(o, way), "10 deg", true)
            .unwrap();
        case(u, "turn bodies", key, Some(&b0), &b1, &[".AxisMove.bodies"]);
        let axis = [".AxisMove.axis", ".AxisMove.line", ".AxisMove.origin"];
        case(u, "turn axis", key, None, &one, &axis);
        design(u).undo().unwrap();
        for copy in [false, true] {
            let key = design(u).add_move_bodies(&[0], turn, copy).unwrap();
            case(
                u,
                "move bodies",
                key,
                Some(&b0),
                &b1,
                &[".MoveBodies.bodies"],
            );
            design(u).undo().unwrap();
        }

        let key = design(u).add_scale_bodies(&[0], o, "1.5").unwrap();
        case(
            u,
            "scale bodies",
            key,
            Some(&b0),
            &b1,
            &[".ScaleBodies.bodies"],
        );
        let corner = vertex_pick(0, 0);
        case(
            u,
            "scale point",
            key,
            None,
            &corner,
            &[".ScaleBodies.origin"],
        );
        design(u).undo().unwrap();

        let key = design(u)
            .add_split_body(0, [0., 0.31, 0.43], [0.01, 0., 1.])
            .unwrap();
        case(u, "split body", key, Some(&b0), &b1, &[".SplitBody.body"]);
        design(u).undo().unwrap();

        // Both bodies of a combination, in the order they are picked.
        let key = design(u).add_combine(0, &[1], 0, false).unwrap();
        case(u, "combine tool", key, Some(&b1), &b2, &[".Combine.tools"]);
        design(u).undo().unwrap();

        // Sections and paths are links to sketches.
        let rail = design(u)
            .add_sketch_on_frame(None, SketchPlane::XZ)
            .unwrap();
        for z in [3., -2.] {
            design(u)
                .add_sketch_line(rail, [-2.5, 0., 0.], [-2.5, z, 0.])
                .unwrap();
        }
        let key = design(u)
            .add_sweep((shapes, 0), &[(rail, 0)], "0 deg", "0 deg", new)
            .unwrap();
        let path = (curve_pick(rail, 0), curve_pick(rail, 1));
        case(
            u,
            "sweep path",
            key,
            Some(&path.0),
            &path.1,
            &[".AlongPath.path.0"],
        );
        design(u).undo().unwrap();
        let over = SketchPlane {
            origin: [0., 0., 4.],
            ..SketchPlane::XY
        };
        let top = design(u).add_sketch_on_frame(None, over).unwrap();
        for x in [-3., -6.] {
            design(u)
                .add_sketch_two_point_rectangle(top, [x, 0.], [x + 1., 1.])
                .unwrap();
        }
        let key = design(u).add_loft(&[(shapes, 0), (top, 0)], new).unwrap();
        let tops = (profile_pick(top, 0), profile_pick(top, 1));
        case(
            u,
            "loft section",
            key,
            Some(&tops.0),
            &tops.1,
            &[".Loft.sections.1"],
        );
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    #[test]
    fn a_grid_keeps_a_direction_whose_edge_has_changed() {
        let mut ui = shell();
        let d = design(&mut ui);
        let plane = |x: f64| SketchPlane {
            origin: [x, 0., 0.],
            ..SketchPlane::XY
        };
        for x in [0., 20.] {
            d.add_primitive(PrimitiveShape::Box, plane(x), &["1 cm", "1 cm", "1 cm"], 3)
                .unwrap();
        }
        // The helper whose edge gives the second direction.
        let helper = d
            .add_primitive(
                PrimitiveShape::Box,
                plane(40.),
                &["3 cm", "2.5 cm", "2 cm"],
                3,
            )
            .unwrap();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_line(k, [0., 9., 0.], [2.2, 9., 0.]).unwrap();
        let (edge, ..) = straight_edges(d, 2)
            .into_iter()
            .find(|(_, a, b)| (a[1] - b[1]).abs() > 2.4)
            .unwrap();
        select(
            &mut ui,
            [body_pick(0), curve_pick(k, 0), edge_pick(2, edge)],
        );
        run(&mut ui, "PatternRectangular", "");
        let Some(FeatureDialog::RectangularPattern { quantity, distance }) =
            ui.feature_dialog.as_mut()
        else {
            panic!("{}", ui.status)
        };
        *quantity = ["2".to_owned(), "2".to_owned()];
        *distance = ["30".to_owned(), "40".to_owned()];
        ok(&mut ui).unwrap();
        let pattern = *design(&mut ui).entries().last().unwrap();
        for p in design(&mut ui).entry_parameters(helper) {
            design(&mut ui)
                .set_parameter_expression(p, "1.7 cm")
                .unwrap();
        }
        let found = swapped(&mut ui, "seed", pattern, Some(body_pick(0)), body_pick(1));
        assert_eq!(found, [".BodyPattern.bodies"]);
        // With a plain click the other picks go: the first direction is asked for again,
        // and the second does not take its place.
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(pattern));
        select(&mut ui, [body_pick(1)]);
        assert!(ok(&mut ui).unwrap_err().contains("direction"));
    }

    #[test]
    fn a_direction_taken_from_an_edge_leaves_the_link_of_the_other() {
        use cw_design::sketch_geometry::SketchItem;
        for replaced in [0, 1] {
            let mut ui = shell();
            let d = design(&mut ui);
            d.add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["1 cm", "1 cm", "1 cm"],
                3,
            )
            .unwrap();
            let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
            d.add_sketch_line(k, [0., -5., 0.], [3., -5., 0.]).unwrap();
            d.add_sketch_line(k, [0., -9., 0.], [0., -6., 0.]).unwrap();
            let pattern = d
                .pattern_bodies_with_guides(
                    &[0],
                    BodyPattern::Rectangular {
                        directions: [[3., 0., 0.], [0., 3., 0.]],
                        spacing: true,
                        symmetric: [false; 2],
                    },
                    &["2", "2", "3 cm", "4 cm"],
                    &[],
                    &[0, 1].map(|i| Some(PatternInput::Line(k, i))),
                )
                .unwrap();
            let (upright, ..) = straight_edges(d, 0)
                .into_iter()
                .find(|(_, a, b)| (a[2] - b[2]).abs() > 0.9)
                .unwrap();
            edited(&mut ui, pattern, |ui| {
                let doc = ui.app.documents.active_mut().unwrap();
                assert!(doc.selection.remove(&curve_pick(k, replaced).entity));
                doc.selection.add(edge_pick(0, upright));
            });
            let d = design(&mut ui);
            let kept = 1 - replaced;
            assert_eq!(d.pattern_input(pattern, replaced).unwrap(), None);
            assert_eq!(
                d.pattern_input(pattern, kept).unwrap(),
                Some(PatternInput::Line(k, kept))
            );
            // The line that is still linked turns, and the copies with it.
            let end = SketchItem::Point(SketchPointRef::End(kept));
            let (from, to) = [([3., -5.], [0., -2.]), ([0., -6.], [-3., -9.])][kept];
            assert!(d.drag_sketch_item(k, end, from, to).unwrap());
            let shift = [[0., 3., 0.], [-4., 0., 0.]][kept];
            let at: Vec<[f64; 3]> = d
                .body_pattern_matrices(pattern)
                .unwrap()
                .iter()
                .map(|m| m.as_array())
                .map(|m| [m[3], m[7], m[11]])
                .collect();
            assert!(at.iter().any(|q| close(*q, shift)), "{at:?}");
            // And it all shows again.
            edited(&mut ui, pattern, |ui| {
                let doc = ui.app.documents.active().unwrap();
                assert!(doc.selection.contains(&curve_pick(k, kept).entity));
                assert_eq!(doc.selection.count(), 3);
            });
            let d = design(&mut ui);
            assert_eq!(
                d.pattern_input(pattern, kept).unwrap(),
                Some(PatternInput::Line(k, kept))
            );
        }
    }

    #[test]
    fn a_hole_reopens_on_the_body_it_was_placed_on() {
        let mut ui = shell();
        block(&mut ui);
        let d = design(&mut ui);
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane {
                origin: [1., 1., 0.],
                ..SketchPlane::XY
            },
            &["2 cm", "2 cm", "1 cm"],
            3,
        )
        .unwrap();
        let meshes = ui.body_meshes();
        let tops: Vec<_> = meshes
            .faces
            .iter()
            .filter(|f| {
                f.plane
                    .is_some_and(|(p, n)| n.z > 0.9 && (p.z - 1.).abs() < 1e-9)
            })
            .map(|f| (f.body, f.face))
            .collect();
        assert_eq!(tops.len(), 2);
        for (body, face) in tops {
            let mut pick = face_pick(body, face);
            pick.point = Some([0.9, 0.9, 1.]);
            select(&mut ui, [pick]);
            run(&mut ui, "FusionHoleCommand", "");
            let Some(FeatureDialog::Hole { diameter, depth }) = ui.feature_dialog.as_mut() else {
                panic!("{}", ui.status)
            };
            (*diameter, *depth) = ("2 mm".to_owned(), "3 mm".to_owned());
            ok(&mut ui).unwrap();
            let hole = *design(&mut ui).entries().last().unwrap();
            run(&mut ui, "EditFeatureCommand", &timeline_entity_id(hole));
            let doc = ui.app.documents.active().unwrap();
            let picks: Vec<_> = doc.selection.iter().map(|s| s.entity.id()).collect();
            assert_eq!(picks, [face_id(body, face)]);
            run(&mut ui, "CancelCommand", "");
            design(&mut ui).undo().unwrap();
        }
    }

    #[test]
    fn a_plane_reopens_with_the_hidden_plane_it_comes_from() {
        let mut ui = shell();
        let d = design(&mut ui);
        let root = d.root_component_key();
        let xy = d
            .origin_construction(root, cw_design::construction::OriginItem::XyPlane)
            .unwrap();
        let offset = |d: &mut Design, from: &cw_design::construction::ConstructionKey, by: &str| {
            let mut input = d.create_construction_plane_input(root, None).unwrap();
            input
                .set_by_offset(
                    d,
                    &cw_design::construction::ConstructionEntity::Construction(from.clone()),
                    &cw_design::ValueInput::Expression(by.to_owned()),
                )
                .unwrap();
            d.add_construction_plane(&input).unwrap()
        };
        let first = offset(d, &xy, "10 mm");
        let second = offset(d, &first, "20 mm");
        d.set_construction_light_bulb(&first, false).unwrap();
        let entry = d.entries()[1];
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(entry));
        frame(&mut ui);
        let Some(crate::design_cmds::DesignDialog::OffsetPlane { distance }) =
            ui.design_dialog.as_mut()
        else {
            panic!("{}", ui.status)
        };
        *distance = "30 mm".to_owned();
        ok(&mut ui).unwrap();
        let d = design(&mut ui);
        let at = d.construction_plane_geometry(&second).unwrap().origin;
        assert!(close(at, [0., 0., 4.]), "{at:?}");
        assert!(!d.construction_is_visible(&first).unwrap());
    }

    #[test]
    fn every_solid_feature_reopens_with_the_inputs_it_has() {
        let mut ui = shell();
        block(&mut ui);
        let d = design(&mut ui);
        let hole = d
            .add_hole_on(Some((0, 1)), [0.5, 0.5, 1.], [0., 0., -1.], "3 mm", "5 mm")
            .unwrap();
        let fillet = d
            .blend_solid_edges(
                &[cw_design::EdgeGroup {
                    slots: vec![(0, 0)],
                    size: "1 mm".to_owned(),
                    tangent: true,
                }],
                false,
                true,
            )
            .unwrap();
        let ball = d
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane {
                    origin: [5., 5., 5.],
                    ..SketchPlane::XY
                },
                &["1 cm", "2 cm", "3 cm"],
                3,
            )
            .unwrap();
        let translate = d
            .translate_bodies(&[1], ["1 mm", "2 mm", "3 mm"], true)
            .unwrap();
        let matrix = {
            let (s, c) = 0.5_f64.sin_cos();
            [c, -s, 0., 1., s, c, 0., 2., 0., 0., 1., 0., 0., 0., 0., 1.]
        };
        let moved = d.add_move_bodies(&[1], matrix, true).unwrap();
        let scale = d.add_scale_bodies(&[1], [1., 1., 1.5], "1.5").unwrap();
        let split = d.add_split_body(1, [5., 5., 8.], [0., 0., 1.]).unwrap();
        let pattern = d
            .add_circular_pattern(&[hole], [1., 1., 0.], [0., 0., 1.], "4", "360 deg")
            .unwrap();
        let mirror = d.add_mirror(&[ball], [0., 0., -10.], [0., 0., 1.]).unwrap();
        for (name, key, linked) in [
            ("hole", hole, true),
            ("fillet", fillet, true),
            ("box", ball, false),
            ("translate", translate, true),
            ("scale", scale, false),
            ("split", split, false),
            ("circular pattern", pattern, false),
            ("mirror", mirror, false),
        ] {
            unchanged(&mut ui, name, key, linked);
        }
        // A copy's rotation is read back from its transform, to rounding.
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(moved));
        let before = {
            ok(&mut ui).unwrap();
            design(&mut ui).feature_geometry(moved).unwrap()
        };
        let Some(FeatureGeometry::MoveBodies { matrix: again, .. }) = before else {
            panic!("a move");
        };
        assert!(
            again.iter().zip(matrix).all(|(a, b)| (a - b).abs() < 1e-9),
            "{again:?}"
        );
    }

    #[test]
    fn sketch_based_features_reopen_with_their_profiles_and_paths() {
        let mut ui = shell();
        let d = design(&mut ui);
        let at = |z: f64| SketchPlane {
            origin: [0., 0., z],
            ..SketchPlane::XY
        };
        let base = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(base, [1., 0.], [2., 3.])
            .unwrap();
        let rail = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_line(rail, [-1., 0., 0.], [-1., 4., 0.])
            .unwrap();
        let revolve = d
            .add_revolve_about(
                base,
                0,
                cw_design::RevolveAxisInput::Line(rail, 0),
                "90 deg",
                None,
                BodyOperation::NewBody,
            )
            .unwrap();
        let path = d.add_sketch_on_frame(None, SketchPlane::XZ).unwrap();
        d.add_sketch_line(path, [20., 0., 0.], [20., -5., 0.])
            .unwrap();
        let section = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(section, [19.5, -0.5], [20.5, 0.5])
            .unwrap();
        let sweep = d
            .add_sweep(
                (section, 0),
                &[(path, 0)],
                "0 deg",
                "0 deg",
                BodyOperation::NewBody,
            )
            .unwrap();
        let pipe = d
            .add_pipe(
                &[(path, 0)],
                PipeSection::Square,
                "5 mm",
                Some("1 mm"),
                BodyOperation::NewBody,
            )
            .unwrap();
        let mut sections = Vec::new();
        for z in [10., 12.] {
            let k = d.add_sketch_on_frame(None, at(z)).unwrap();
            d.add_sketch_two_point_rectangle(k, [-1., -1.], [1., 1.])
                .unwrap();
            sections.push((k, 0));
        }
        let loft = d.add_loft(&sections, BodyOperation::NewBody).unwrap();
        let shell_slot = d.solid_bodies().len() - 1;
        let hollow = d
            .shell_solid_faces(shell_slot, &[0], "2 mm", "0 cm", true)
            .unwrap();
        let grid = d
            .pattern_bodies_with_guides(
                &[shell_slot],
                BodyPattern::Rectangular {
                    directions: [[0., 4., 0.], [0.; 3]],
                    spacing: true,
                    symmetric: [true, false],
                },
                &["3", "1", "40 mm", "0 mm"],
                &[2],
                &[Some(PatternInput::Line(rail, 0))],
            )
            .unwrap();
        let combine = d.add_combine(1, &[2], 0, true).unwrap();
        for (name, key) in [
            ("revolve", revolve),
            ("sweep", sweep),
            ("pipe", pipe),
            ("loft", loft),
            ("shell", hollow),
            ("body pattern", grid),
            ("combine", combine),
        ] {
            unchanged(&mut ui, name, key, true);
        }
        // A sketch hidden after use shows for the edit and hides again.
        design(&mut ui)
            .set_light_bulb_on(&[cw_design::Entity::Feature(base)], false)
            .unwrap();
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(revolve));
        assert_eq!(ui.selected_profiles(), vec![(base, 0)]);
        if let Some(BodyDialog::Revolve { angle, .. }) = ui.body_dialog.as_mut() {
            *angle = "180".to_owned();
        }
        ok(&mut ui).unwrap();
        assert!(!design(&mut ui).sketch_is_visible(base).unwrap());
        assert!((volumes(&mut ui)[0] - 7.5 * std::f64::consts::PI).abs() < 1e-6);
    }

    #[test]
    fn sheet_and_plastic_features_reopen_with_their_inputs() {
        let mut ui = shell();
        let d = design(&mut ui);
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(k, [0., 0.], [6., 4.])
            .unwrap();
        let base = d
            .add_base_flange(k, 0, "2 mm", "2 mm", SheetSide::Positive)
            .unwrap();
        // The top's far edge along X, found by its ends.
        let long = |d: &Design, y: f64| {
            let b = &d.solid_bodies()[0];
            (0..b.edges().len())
                .find(|i| {
                    let Some(cw_design::construction::ConstructionEntity::Edge(e)) =
                        crate::construction_cmds::body_entity(&d.solid_bodies(), &edge_id(0, *i))
                    else {
                        return false;
                    };
                    let cw_design::construction::CurveGeometry::Line { start, end } = e.curve
                    else {
                        return false;
                    };
                    (start[1] - y).abs() < 1e-9
                        && (end[1] - y).abs() < 1e-9
                        && start[2].abs() < 1e-9
                        && end[2].abs() < 1e-9
                })
                .unwrap()
        };
        let edge = long(d, 4.);
        let wall = d.add_edge_flange(base, &[edge], "15 mm", "80 deg", false);
        let wall = wall.unwrap();
        let edge = long(d, 0.);
        let hem = d
            .add_hem(
                wall,
                edge,
                HemSize {
                    style: HemStyle::Open,
                    length: "8 mm",
                    gap: "3 mm",
                    radius: "1 mm",
                    angle: "180 deg",
                    setback: "0 mm",
                    flipped: false,
                    tangent: false,
                },
            )
            .unwrap();
        for (name, key) in [("base flange", base), ("edge flange", wall), ("hem", hem)] {
            unchanged(&mut ui, name, key, true);
        }
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(base));
        assert!(near(&volumes(&mut ui), &[]));
        run(&mut ui, "CancelCommand", "");

        let mut ui = shell();
        let d = design(&mut ui);
        // A plate over the parting plane the point lies in.
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane {
                origin: [0., 0., 2.],
                ..SketchPlane::XY
            },
            &["10 cm", "6 cm", "1 cm"],
            3,
        )
        .unwrap();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        let point = d.add_sketch_point(k, [0.; 3]).unwrap();
        select(&mut ui, [point_pick(k, point)]);
        run(&mut ui, "FusionBossCommand", "");
        ok(&mut ui).unwrap();
        let boss = *design(&mut ui).entries().last().unwrap();
        unchanged(&mut ui, "boss", boss, true);
    }

    /// The ends of a body's straight edges, by edge slot.
    fn straight_edges(d: &Design, body: usize) -> Vec<(usize, [f64; 3], [f64; 3])> {
        use cw_design::construction::{ConstructionEntity, CurveGeometry};
        let solids = d.solid_bodies();
        (0..solids[body].edges().len())
            .filter_map(|i| {
                match crate::construction_cmds::body_entity(&solids, &edge_id(body, i))? {
                    ConstructionEntity::Edge(e) => match e.curve {
                        CurveGeometry::Line { start, end } => Some((i, start, end)),
                        _ => None,
                    },
                    _ => None,
                }
            })
            .collect()
    }

    /// A 10 x 6 cm sheet of 2 mm; the sketch and the flange.
    fn sheet(ui: &mut Shell, side: SheetSide) -> (EntryKey, EntryKey) {
        let d = design(ui);
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])
            .unwrap();
        let base = d.add_base_flange(k, 0, "2 mm", "2 mm", side).unwrap();
        (k, base)
    }

    #[test]
    fn the_other_sheet_features_reopen_with_their_inputs() {
        use cw_design::sheet_metal::{
            BendMode, CornerTreatment, LoftForm, LoftedSize, RipKind, SheetSection,
        };
        // Rounded corners.
        for kind in [CornerTreatment::Fillet, CornerTreatment::Chamfer] {
            let mut ui = shell();
            let (_, base) = sheet(&mut ui, SheetSide::Positive);
            let d = design(&mut ui);
            let corners: Vec<usize> = straight_edges(d, 0)
                .into_iter()
                .filter(|(_, a, b)| (a[2] - b[2]).abs() > 0.19 && a[0].abs() < 1e-8)
                .map(|(i, ..)| i)
                .collect();
            let cut = d.add_sheet_corners(base, &corners, kind, "5 mm").unwrap();
            unchanged(&mut ui, "corners", cut, true);
        }
        // Folds and a jog along a sketch line.
        for mode in [BendMode::Start, BendMode::Center, BendMode::Jog] {
            let mut ui = shell();
            let (_, base) = sheet(&mut ui, SheetSide::Negative);
            let top = crate::bodies::BodyMeshes::build(&design(&mut ui).solid_bodies())
                .faces
                .iter()
                .find(|f| f.plane.is_some_and(|(_, n)| n.z > 0.99))
                .unwrap()
                .face;
            let d = design(&mut ui);
            let marks = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
            let line = d
                .add_sketch_line(marks, [4., -1., 0.], [4., 7., 0.])
                .unwrap();
            let offset = (mode == BendMode::Jog).then_some("12 mm");
            let bend = d
                .add_sheet_bend(base, top, (marks, line), "80 deg", mode, offset)
                .unwrap();
            unchanged(&mut ui, "bend", bend, true);
        }
        // Two walls, then an unfold of one bend and a rip of the other.
        let mut ui = shell();
        let (_, base) = sheet(&mut ui, SheetSide::Positive);
        let d = design(&mut ui);
        let long: Vec<usize> = straight_edges(d, 0)
            .into_iter()
            .filter(|(_, a, b)| (a[0] - b[0]).abs() > 9.9 && a[2].abs() < 1e-7 && b[2].abs() < 1e-7)
            .map(|(i, ..)| i)
            .collect();
        let walls = d
            .add_edge_flange(base, &long, "20 mm", "90 deg", false)
            .unwrap();
        unchanged(&mut ui, "walls", walls, true);
        let meshes = crate::bodies::BodyMeshes::build(&design(&mut ui).solid_bodies());
        let flat = meshes
            .faces
            .iter()
            .find(|f| f.plane.is_some_and(|(_, n)| n.z.abs() > 0.99))
            .unwrap()
            .face;
        let bend = meshes
            .faces
            .iter()
            .find(|f| f.plane.is_none())
            .unwrap()
            .face;
        let open = design(&mut ui).add_unfold(walls, flat, &[bend]).unwrap();
        unchanged(&mut ui, "unfold", open, true);
        design(&mut ui).undo().unwrap();
        design(&mut ui).undo().unwrap();
        let rip = design(&mut ui)
            .add_sheet_rip(walls, RipKind::Face(bend), "", ["", ""])
            .unwrap();
        unchanged(&mut ui, "rip", rip, true);
        // A lofted flange between two circles.
        let mut ui = shell();
        let d = design(&mut ui);
        let mut sections = Vec::new();
        for (z, r) in [(0., 2.), (5., 1.)] {
            let k = d
                .add_sketch_on_frame(
                    None,
                    SketchPlane {
                        origin: [0., 0., z],
                        ..SketchPlane::XY
                    },
                )
                .unwrap();
            d.add_sketch_circle(k, [0.; 3], r).unwrap();
            sections.push((k, SheetSection::Profile(0)));
        }
        let loft = d
            .add_lofted_flange(
                sections.try_into().unwrap(),
                LoftedSize {
                    thickness: "1 mm",
                    radius: "1 mm",
                    side: SheetSide::Positive,
                    forming: LoftForm::Count,
                    limit: "8",
                },
            )
            .unwrap();
        unchanged(&mut ui, "lofted flange", loft, true);
        // A contour flange along an open chain.
        let mut ui = shell();
        let d = design(&mut ui);
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_line(k, [0.; 3], [5., 0., 0.]).unwrap();
        d.add_sketch_line(k, [5., 0., 0.], [5., 4., 0.]).unwrap();
        let contour = d
            .add_contour_flange(
                k,
                &[0, 1],
                cw_design::sheet_metal::ContourSize {
                    height: "3 cm",
                    thickness: "2 mm",
                    radius: "2 mm",
                    side: SheetSide::Negative,
                    symmetric: true,
                },
            )
            .unwrap();
        unchanged(&mut ui, "contour flange", contour, true);
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(contour));
        assert!(ui.sheet_dialog.is_some());
        run(&mut ui, "CancelCommand", "");
        assert!(ui.sheet_dialog.is_none());
    }

    #[test]
    fn rests_lips_and_snaps_reopen_with_their_inputs() {
        use cw_design::plastics::{Landing, Rim, SnapStyle};
        let mut ui = shell();
        let d = design(&mut ui);
        let below = SketchPlane {
            origin: [0., 0., -1.],
            ..SketchPlane::XY
        };
        let plate = d.add_sketch_on_frame(None, below).unwrap();
        d.add_sketch_two_point_rectangle(plate, [-5., -3.], [5., 3.])
            .unwrap();
        d.add_extrude_simple(plate, 0, "1 cm", 3).unwrap();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(k, [-2., -1.], [2., 1.])
            .unwrap();
        let path = d
            .add_sketch_line(k, [-2., -2.5, 0.], [2., -2.5, 0.])
            .unwrap();
        let p = d.add_sketch_point(k, [1., 1.5, 0.]).unwrap();
        let rest = d
            .add_rest(
                0,
                k,
                0,
                Landing {
                    height: "10 mm",
                    thickness: "2 mm",
                    wall: "2 mm",
                    platform_draft: "0 deg",
                    clearance_draft: "0 deg",
                    offset: "0 mm",
                },
            )
            .unwrap();
        unchanged(&mut ui, "rest", rest, true);
        design(&mut ui).undo().unwrap();
        design(&mut ui).undo().unwrap();
        let lip = design(&mut ui)
            .add_lip(
                0,
                &[(k, path)],
                Rim {
                    height: "2 mm",
                    width: "1 mm",
                    shoulder: "1 mm",
                    inside_angle: "0 deg",
                    outside_angle: "0 deg",
                    clearance: None,
                    reverse: false,
                },
            )
            .unwrap();
        unchanged(&mut ui, "lip", lip, true);
        design(&mut ui).undo().unwrap();
        design(&mut ui).undo().unwrap();
        select(&mut ui, [body_pick(0), point_pick(k, p)]);
        run(&mut ui, "FusionSnapFitCommand", "");
        ok(&mut ui).unwrap();
        let snap = *design(&mut ui).entries().last().unwrap();
        assert!(matches!(
            design(&mut ui).feature_geometry(snap).unwrap(),
            Some(FeatureGeometry::SnapFit {
                style: SnapStyle::Cantilever,
                ..
            })
        ));
        unchanged(&mut ui, "snap fit", snap, true);
    }

    #[test]
    fn construction_entities_reopen_with_their_inputs() {
        use cw_design::construction::OriginItem;
        let mut ui = shell();
        let d = design(&mut ui);
        d.add_primitive(
            PrimitiveShape::Cylinder,
            SketchPlane::XY,
            &["2 cm", "3 cm"],
            3,
        )
        .unwrap();
        let root = d.root_component_key();
        let origin = |ui: &mut Shell, item: OriginItem| {
            let d = design(ui);
            let k = d.origin_construction(root, item).unwrap();
            let entity = crate::shell::BrowserEntities::new(d)
                .resolve(&crate::browser::NodeKind::Construction(k))
                .unwrap();
            Selection::new(entity, None)
        };
        let xy = origin(&mut ui, OriginItem::XyPlane);
        let xz = origin(&mut ui, OriginItem::XzPlane);
        let cylinder = crate::bodies::BodyMeshes::build(&design(&mut ui).solid_bodies())
            .faces
            .iter()
            .find(|f| f.plane.is_none())
            .unwrap()
            .face;
        for (id, picks, value) in [
            (
                "ConstructionPlaneOffsetFromPlaneCommand",
                vec![xy.clone()],
                "25",
            ),
            (
                "ConstructionAxisFromTwoPlanesCommand",
                vec![xy.clone(), xz.clone()],
                "0",
            ),
            (
                "ConstructionAxisThroughCylinderCommand",
                vec![face_pick(0, cylinder)],
                "0",
            ),
            (
                "ConstructionTangentPlaneCommand",
                vec![face_pick(0, cylinder)],
                "30",
            ),
        ] {
            select(&mut ui, picks.clone());
            run(&mut ui, id, "");
            if let Some(crate::design_cmds::DesignDialog::OffsetPlane { distance }) =
                ui.design_dialog.as_mut()
            {
                *distance = value.to_owned();
            }
            if let Some(dialog) = ui.construction_dialog.as_mut() {
                dialog.set_value(value);
            }
            ok(&mut ui).unwrap();
            let entry = *design(&mut ui).entries().last().unwrap();
            let shape = |ui: &mut Shell| {
                let d = design(ui);
                let k = d.construction_of_entry(entry).unwrap();
                (
                    d.construction_plane_geometry(&k).ok(),
                    d.construction_axis_geometry(&k).ok(),
                )
            };
            let before = (shape(&mut ui), design(&mut ui).feature_expressions(entry));
            run(&mut ui, "EditFeatureCommand", &timeline_entity_id(entry));
            assert!(ui.feature_edit.is_some(), "{id}: {}", ui.status);
            let doc = ui.app.documents.active().unwrap();
            let picked: Vec<_> = doc.selection.iter().map(|s| s.entity.id()).collect();
            let wanted: Vec<_> = picks.iter().map(|s| s.entity.id()).collect();
            assert_eq!(picked, wanted, "{id}");
            ok(&mut ui).unwrap_or_else(|e| panic!("{id}: {e}"));
            let after = (shape(&mut ui), design(&mut ui).feature_expressions(entry));
            assert_eq!(after, before, "{id}");
        }
        // The offset plane moves, and what stands on it follows.
        let entry = design(&mut ui).entries()[1];
        let key = design(&mut ui).construction_of_entry(entry).unwrap();
        let sketch = design(&mut ui).add_sketch_on_plane(None, &key).unwrap();
        run(&mut ui, "EditFeatureCommand", &timeline_entity_id(entry));
        assert_eq!(
            ui.design_dialog,
            Some(crate::design_cmds::DesignDialog::OffsetPlane {
                distance: "25 mm".to_owned()
            })
        );
        ui.design_dialog = Some(crate::design_cmds::DesignDialog::OffsetPlane {
            distance: "40 mm".to_owned(),
        });
        ok(&mut ui).unwrap();
        let d = design(&mut ui);
        let at = d.construction_plane_geometry(&key).unwrap().origin;
        assert!((at[2] - 4.).abs() < 1e-9);
        let above = design(&mut ui).sketch_to_model(sketch, [0.; 3]).unwrap();
        assert!((above[2] - 4.).abs() < 1e-9, "{above:?}");
    }

    #[test]
    fn the_timeline_menu_offers_what_the_item_can_do() {
        use crate::canvas::{MenuContext, MenuSource, context_groups};
        let mut ui = shell();
        let (sketch, extrude) = block(&mut ui);
        let menu = |ui: &Shell, key: EntryKey| {
            let doc = ui.app.documents.active();
            let mut ctx = MenuContext::new(MenuSource::Timeline);
            ctx.picks.push(vec!["Features".to_owned()]);
            let kind = doc.unwrap().design().entry_kind(key);
            ctx.timeline_item(key, kind.as_ref(), doc);
            context_groups(&ctx).concat()
        };
        let of_sketch = menu(&ui, sketch);
        assert!(of_sketch.contains(&"SketchActivate"));
        assert!(!of_sketch.contains(&"FusionEditFeatureCommand"));
        let of_extrude = menu(&ui, extrude);
        assert!(!of_extrude.contains(&"SketchActivate"));
        assert!(of_extrude.contains(&"FusionEditFeatureCommand"));
        assert!(of_extrude.contains(&"ProfileSketchActivate"));
        design(&mut ui).set_marker_position(0).unwrap();
        assert!(!menu(&ui, sketch).contains(&"SketchActivate"));
        for id in IDS {
            assert!(ui.is_available(id), "{id}");
        }
    }
}
