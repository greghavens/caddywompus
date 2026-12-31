//! The manufacturing models of nest sheets in the desktop: made with the nests of a study that
//! creates them or by command, shown by the canvas in place of the design when chosen in the
//! browser, and machined by setups made while they are shown.

use super::browser::{selected_sheet_places, selected_sheets};
use super::{OpenDocument, WORKSPACE};
use crate::bodies::BodyMeshes;
use crate::browser::NodeKind;
use crate::viewport::{Primitive, Shape, Source};
use cw_cam::model::{EntityRef, InMemoryModel};
use cw_cam::nesting::sheet_model::{ModelGeometry, PartFrames, part_frames};
use std::rc::Rc;
use std::sync::Arc;

/// Create the manufacturing models of the sheets selected in the browser.
pub(crate) const CREATE: &str = "MSFNestShowSheetItemsCmd";

/// The opacity stock is drawn with.
const STOCK_OPACITY: u8 = 128;
/// The colour of bodies without one of their own.
const DEFAULT_COLOR: [f32; 3] = [0.63, 0.63, 0.63];

/// The model the canvas shows, with the meshes of its geometry once drawn.
#[derive(Debug)]
pub(crate) struct Shown {
    id: String,
    meshes: Option<(Arc<ModelGeometry>, Rc<BodyMeshes>)>,
}

fn frames(doc: &OpenDocument) -> PartFrames {
    part_frames(doc.design(), doc.scene.up == cw_math::Vector3::Z)
}

/// Runs an action that can change result sheets, then brings the manufacturing models in line
/// with them, whether it succeeded or not.
pub(super) fn synchronized(
    doc: &mut OpenDocument,
    action: impl FnOnce(&mut OpenDocument) -> Result<String, String>,
) -> Result<String, String> {
    let done = action(doc);
    let frames = frames(doc);
    let (cam, _) = doc.manufacturing().map_err(|e| e.message().to_owned())?;
    let in_use = cam.sheet_models_in_use();
    cam.nesting.synchronize_models(&frames, &in_use);
    done
}

/// Creates the models of the selected sheets that have none; the status line it reports.
pub(super) fn create_selected(doc: &mut OpenDocument) -> Result<String, String> {
    let frames = frames(doc);
    let selection: Vec<_> = doc.selection.iter().cloned().collect();
    let (cam, _) = doc.manufacturing().map_err(|e| e.message().to_owned())?;
    let places = selected_sheet_places(&cam.nesting, selection.iter());
    if places.is_empty() {
        return Err("select nest sheets in the browser".into());
    }
    let mut done = Vec::new();
    for place in places {
        let (study, nest, sheet) = place;
        let record = &cam.nesting.studies[study].nests[nest].sheets[sheet];
        if record.working_model.is_some() {
            continue;
        }
        let label = record.label.clone();
        let (_, note) = cam.nesting.create_sheet_model(place, &frames)?;
        done.push(note.map_or(label.clone(), |note| format!("{label}: {note}")));
    }
    if done.is_empty() {
        return Err("the selected sheets have a manufacturing model".into());
    }
    Ok(done.join(" · "))
}

/// The id of the model the canvas shows (`None`: it shows the design).
pub(crate) fn shown(doc: &mut OpenDocument) -> Option<String> {
    geometry(doc)?;
    doc.shown_model.as_ref().map(|s| s.id.clone())
}

/// The geometry of the model the canvas shows (`None`: it shows the design).
pub(crate) fn geometry(doc: &mut OpenDocument) -> Option<Arc<ModelGeometry>> {
    if doc.workspace != WORKSPACE {
        return None;
    }
    let id = doc.shown_model.as_ref()?.id.clone();
    let found = doc
        .manufacturing()
        .ok()
        .and_then(|(_, model)| model.sheet_model_geometry(&id).cloned());
    if found.is_none() {
        change(doc, None);
    }
    found
}

/// The meshes of the model the canvas shows (`None`: it shows the design).
pub(crate) fn meshes(doc: &mut OpenDocument) -> Option<Rc<BodyMeshes>> {
    let current = geometry(doc)?;
    let shown = doc.shown_model.as_mut()?;
    if let Some((of, meshes)) = &shown.meshes
        && Arc::ptr_eq(of, &current)
    {
        return Some(meshes.clone());
    }
    let bodies: Vec<_> = current.bodies.iter().map(|(_, b)| b.clone()).collect();
    let meshes = Rc::new(BodyMeshes::build(&bodies));
    shown.meshes = Some((current, meshes.clone()));
    Some(meshes)
}

/// The curves of a model's sketches.
pub(crate) fn sketch_scene(model: &ModelGeometry) -> Vec<Primitive> {
    model
        .sketches
        .iter()
        .flat_map(|(_, curves)| curves)
        .flat_map(|curve| curve.windows(2))
        .map(|w| Primitive {
            shape: Shape::Line(w[0], w[1]),
            source: Source::SheetModel,
            entity: None,
        })
        .collect()
}

/// The colour and opacity a body of a model is drawn with; its stock can be seen through.
pub(crate) fn color(
    model: &ModelGeometry,
    body: usize,
    base: Option<[f32; 3]>,
) -> Option<([f32; 3], u8)> {
    if model.stock == Some(body) {
        return Some((base.unwrap_or(DEFAULT_COLOR), STOCK_OPACITY));
    }
    base.map(|rgb| (rgb, 255))
}

/// The bodies of a model that are not its stock.
pub(super) fn parts(model: &InMemoryModel, id: &str) -> Vec<EntityRef> {
    let stock = model.sheet_model_geometry(id).and_then(|g| g.stock);
    model
        .sheet_model_bodies(id)
        .iter()
        .enumerate()
        .filter(|(i, _)| Some(*i) != stock)
        .map(|(_, body)| body.clone())
        .collect()
}

/// Whether the canvas, which shows the model `shown` or the design, shows what a body node of
/// the browser stands for: a body's slot means another body in each model and in the design.
pub(crate) fn is_shown(shown: Option<&str>, kind: &NodeKind) -> bool {
    match kind {
        NodeKind::SheetModelBody(id, _) => shown == Some(id),
        NodeKind::Body(_) => shown.is_none(),
        _ => true,
    }
}

/// Shows what a clicked browser node belongs to: a sheet's model, or the design for one of the
/// design's models. Other nodes change nothing.
pub(crate) fn show(doc: &mut OpenDocument, kind: &NodeKind) {
    if doc.workspace != WORKSPACE {
        return;
    }
    let target = match kind {
        NodeKind::SheetModel(id) | NodeKind::SheetModelBody(id, _) => Some(id.clone()),
        NodeKind::NestSheet(..) => {
            let picked =
                super::browser::entity(kind).map(|e| crate::selection::Selection::new(e, None));
            let Ok((cam, _)) = doc.manufacturing() else {
                return;
            };
            let model = selected_sheets(&cam.nesting, picked.iter())
                .first()
                .and_then(|s| s.working_model.clone());
            if model.is_none() {
                return;
            }
            model
        }
        NodeKind::Models
        | NodeKind::Document(_)
        | NodeKind::Body(_)
        | NodeKind::Occurrence(_)
        | NodeKind::Sketch(_) => None,
        _ => return,
    };
    change(doc, target);
}

/// Changes the model shown; what was selected on the bodies shown before is let go.
fn change(doc: &mut OpenDocument, target: Option<String>) {
    if doc.shown_model.as_ref().map(|s| &s.id) == target.as_ref() {
        return;
    }
    doc.shown_model = target.map(|id| Shown { id, meshes: None });
    doc.selection
        .retain(|e| crate::select_tools::body_of(e.id()).is_none());
}
