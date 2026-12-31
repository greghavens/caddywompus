//! The browser of the Manufacture workspace: the units, named views and origin, the design's
//! models, the manufacturing models with the nest studies, their nests and result sheets, and
//! the setups.
//!
//! Studies, nests and sheets are selected by label, which stays with the object when a
//! synchronization adds or removes others before it.

use crate::browser::{Node, NodeKind, add_component, add_occurrences};
use crate::selection::{EntityRef, Selection};
use cw_cam::document::{CamDocument, ObjectId};
use cw_cam::nesting::model::{NestingAsset, ResultSheet};
use cw_design::{ComponentFolder, Design};

use super::nesting::Target;

/// Separates the labels of a nest's path in its selection id.
const SEP: char = '\u{1f}';
/// The selection category of a nest study.
pub(crate) const STUDY: &str = "NestStudy";
/// The selection category of a nest.
pub(crate) const NEST: &str = "Nest";
/// The selection category of a result sheet.
pub(crate) const SHEET: &str = "NestSheet";

/// The entity that selects a nest study, nest or sheet node (`None`: another node).
pub(crate) fn entity(kind: &NodeKind) -> Option<EntityRef> {
    match kind {
        NodeKind::NestStudy(study) => Some(EntityRef::new(STUDY, format!("nest{SEP}{study}"))),
        NodeKind::Nest(study, nest) => {
            Some(EntityRef::new(NEST, format!("nest{SEP}{study}{SEP}{nest}")))
        }
        NodeKind::NestSheet(study, nest, sheet) => Some(EntityRef::new(
            SHEET,
            format!("nest{SEP}{study}{SEP}{nest}{SEP}{sheet}"),
        )),
        _ => None,
    }
}

/// The labels a selected nest study, nest or sheet is found by, from the study down.
fn labels(entity: &EntityRef) -> Option<Vec<&str>> {
    [STUDY, NEST, SHEET]
        .contains(&entity.category())
        .then(|| entity.id().split(SEP).skip(1).collect())
}

/// The selected nest studies and nests that are in the asset, in selection order.
pub(super) fn selected_targets<'a>(
    asset: &NestingAsset,
    selection: impl Iterator<Item = &'a Selection>,
) -> Vec<Target> {
    selection
        .filter_map(|s| {
            let path = labels(&s.entity)?;
            let study = asset.study_index_by_name(path.first()?)?;
            match path.get(1..)? {
                [] => Some(Target::Study(study)),
                [nest] => asset.studies[study]
                    .nests
                    .iter()
                    .position(|n| n.label == *nest)
                    .map(|n| Target::Nest(study, n)),
                _ => None,
            }
        })
        .collect()
}

/// The selected result sheets that are in the asset, in selection order.
pub(super) fn selected_sheets<'a, 'b>(
    asset: &'b NestingAsset,
    selection: impl Iterator<Item = &'a Selection>,
) -> Vec<&'b ResultSheet> {
    selection
        .filter_map(|s| {
            let path = labels(&s.entity)?;
            let &[study, nest, sheet] = path.as_slice() else {
                return None;
            };
            asset.studies[asset.study_index_by_name(study)?]
                .nests
                .iter()
                .find(|n| n.label == nest)?
                .sheets
                .iter()
                .find(|s| s.label == sheet)
        })
        .collect()
}

/// The commands of a node's right-click menu, top first.
pub(crate) fn menu(kind: &NodeKind) -> &'static [&'static str] {
    match kind {
        NodeKind::NestStudy(_) | NodeKind::Nest(..) => &[super::nesting::GENERATE],
        NodeKind::NestSheet(..) => &[super::nesting::EXPORT],
        _ => &[],
    }
}

/// Builds the Manufacture workspace's browser tree.
pub(crate) fn build(
    design: &Design,
    cam: &CamDocument,
    document_name: &str,
    units: &str,
    named_views: &[String],
) -> Node {
    let component = design.root_component_key();
    let mut root = Node {
        key: "cam".into(),
        label: "CAM Root".into(),
        kind: NodeKind::CamRoot,
        bulb: None,
        starts_open: true,
        children: Vec::new(),
    };
    let key = root.key.clone();
    root.children.push(Node::new(
        &key,
        "units",
        format!("Units: {units}"),
        NodeKind::Units,
        None,
    ));
    root.children
        .push(crate::browser::named_views_node(&key, named_views));
    // the origin is the root component's; its other folders are under the models
    let mut folders = Vec::new();
    add_component(design, component, true, &key, &mut folders);
    root.children.extend(folders.into_iter().filter(
        |n| matches!(n.kind, NodeKind::Folder(_, folder) if folder == ComponentFolder::Origin),
    ));
    let mut models = Node::new(&key, "models", "Models".into(), NodeKind::Models, None);
    let mut document = Node::new(
        &models.key,
        "doc",
        document_name.to_owned(),
        NodeKind::Document(component),
        None,
    );
    let document_key = document.key.clone();
    add_component(
        design,
        component,
        true,
        &document_key,
        &mut document.children,
    );
    add_occurrences(design, &document_key, &mut document.children);
    models.children.push(document);
    root.children.push(models);
    root.children.push(manufacturing_models(&key, &cam.nesting));
    let mut setups = Node::new(&key, "setups", "Setups".into(), NodeKind::Setups, None);
    for id in cam.setups() {
        add_object(cam, id, &mut setups);
    }
    root.children.push(setups);
    root
}

/// The manufacturing models folder: each nest study with its nests, calculated or not, and
/// the sheets each nest gave. New studies and nests start open.
fn manufacturing_models(parent: &str, asset: &NestingAsset) -> Node {
    let mut folder = Node::new(
        parent,
        "mfg",
        "Manufacturing Models".into(),
        NodeKind::ManufacturingModels,
        None,
    );
    folder.starts_open = true;
    for s in &asset.studies {
        let mut study = Node::new(
            &folder.key,
            &format!("study{}", s.label),
            s.label.clone(),
            NodeKind::NestStudy(s.label.clone()),
            None,
        );
        study.starts_open = true;
        for n in &s.nests {
            let mut nest = Node::new(
                &study.key,
                &format!("nest{}", n.label),
                n.label.clone(),
                NodeKind::Nest(s.label.clone(), n.label.clone()),
                None,
            );
            nest.starts_open = true;
            for sheet in &n.sheets {
                nest.children.push(Node::new(
                    &nest.key,
                    &format!("sheet{}", sheet.label),
                    sheet.label.clone(),
                    NodeKind::NestSheet(s.label.clone(), n.label.clone(), sheet.label.clone()),
                    None,
                ));
            }
            study.children.push(nest);
        }
        folder.children.push(study);
    }
    folder
}

fn add_object(cam: &CamDocument, id: ObjectId, parent: &mut Node) {
    let Ok(object) = cam.object(id) else {
        return;
    };
    let mut node = Node::new(
        &parent.key,
        &format!("cam{id}"),
        object.name.clone(),
        NodeKind::CamObject(id),
        None,
    );
    for &child in cam.children(id).unwrap_or_default() {
        add_object(cam, child, &mut node);
    }
    parent.children.push(node);
}

#[cfg(test)]
mod tests {
    use super::super::{Dialog, Request, WORKSPACE, browser_tree, nesting};
    use super::*;
    use crate::browser::BrowserView;
    use crate::documents::{Documents, OpenDocument};
    use cw_design::geometry::{PrimitiveShape, SketchPlane};

    /// A design with a 4 mm and a 6 mm plate and a nest study of them, not calculated.
    fn two_material_study() -> Documents {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        for size in [["4 cm", "3 cm", "4 mm"], ["5 cm", "2 cm", "6 mm"]] {
            let o = d
                .add_new_component(root, cw_design::types::translation(0., 0., 0.))
                .unwrap();
            d.activate_occurrence(o).unwrap();
            d.add_primitive(PrimitiveShape::Box, SketchPlane::XY, &size, 3)
                .unwrap();
        }
        let mut docs = Documents::new();
        docs.add(d);
        let doc = docs.active_mut().unwrap();
        doc.workspace = WORKSPACE.into();
        let mut create = Dialog::start(doc, nesting::CREATE).unwrap();
        let Request::Nest(nesting::Action::Create(dialog)) = &mut create.request else {
            panic!("not the study dialog");
        };
        dialog.study.props.insert("jobQuantity".into(), 1.);
        dialog.calculate = false;
        create.run(doc).unwrap();
        docs
    }

    fn tree(doc: &mut OpenDocument) -> Node {
        browser_tree(doc, "Doc", "mm", &[]).unwrap()
    }

    fn select(doc: &mut OpenDocument, label: &str) {
        let tree = tree(doc);
        let (_, node) = tree
            .walk()
            .into_iter()
            .find(|(_, n)| n.label == label && entity(&n.kind).is_some())
            .unwrap();
        doc.selection
            .add(Selection::new(entity(&node.kind).unwrap(), None));
    }

    #[test]
    fn the_browser_lists_nests_before_they_are_calculated() {
        let mut docs = two_material_study();
        let doc = docs.active_mut().unwrap();
        let tree = tree(doc);
        let top: Vec<_> = tree.children.iter().map(|n| n.label.as_str()).collect();
        assert_eq!(
            top,
            [
                "Units: mm",
                "Named Views",
                "Origin",
                "Models",
                "Manufacturing Models",
                "Setups"
            ]
        );
        // the study and its nests show without anything being opened by hand
        let mut view = BrowserView::new();
        view.meet(&tree);
        let rows: Vec<_> = view
            .rows(&tree)
            .iter()
            .map(|r| (r.depth, r.node.label.clone()))
            .collect();
        let at = rows
            .iter()
            .position(|(_, l)| l == "Manufacturing Models")
            .unwrap();
        assert_eq!(
            rows[at..at + 4],
            [
                (1, "Manufacturing Models".to_owned()),
                (2, "Nesting Study.1".to_owned()),
                (3, "Nest.1".to_owned()),
                (3, "Nest.2".to_owned()),
            ]
        );
        // a study closed by hand stays closed
        let study = &tree.children[4].children[0].key;
        view.toggle(study);
        view.meet(&tree);
        assert!(!view.is_expanded(study));
        assert_eq!(
            menu(&tree.children[4].children[0].kind),
            [nesting::GENERATE]
        );
        assert!(menu(&NodeKind::Setups).is_empty());
    }

    #[test]
    fn generate_calculates_what_is_selected_in_the_browser() {
        let mut docs = two_material_study();
        let doc = docs.active_mut().unwrap();
        let sheets = |doc: &mut OpenDocument| {
            doc.manufacturing().unwrap().0.nesting.studies[0]
                .nests
                .iter()
                .map(|n| n.sheets.len())
                .collect::<Vec<_>>()
        };
        // nothing selected: nothing is calculated
        assert!(nesting::generate_selected(doc).is_err());
        select(doc, "Nest.2");
        let status = nesting::generate_selected(doc).unwrap();
        assert_eq!(status, "Nest.2 · sheets: 1");
        assert_eq!(sheets(doc), [0, 1]);
        // the nest stays selected; its sheet, once replaced, does not
        let label = tree(doc).children[4].children[0].children[1].children[0]
            .label
            .clone();
        select(doc, &label);
        assert_eq!(doc.selection.count(), 2);
        let (cam, _) = doc.manufacturing.resolve(&doc.doc).unwrap();
        assert_eq!(
            selected_sheets(&cam.nesting, doc.selection.iter())
                .iter()
                .map(|s| s.label.clone())
                .collect::<Vec<_>>(),
            [label]
        );
        nesting::generate_selected(doc).unwrap();
        assert_eq!(doc.selection.count(), 1);
        assert_eq!(doc.selection.item(0).unwrap().entity.category(), NEST);
        // a selected study calculates all its nests
        doc.selection.clear();
        select(doc, "Nesting Study.1");
        let status = nesting::generate_selected(doc).unwrap();
        assert_eq!(status, "Nesting Study.1 · sheets: 2");
        assert_eq!(sheets(doc), [1, 1]);
        // a selection whose nest is gone selects nothing
        doc.selection.clear();
        select(doc, "Nest.2");
        doc.manufacturing().unwrap().0.nesting.studies[0]
            .nests
            .pop();
        assert!(nesting::generate_selected(doc).is_err());
    }

    #[test]
    fn selected_sheets_are_exported_as_dxf_files() {
        let mut docs = two_material_study();
        let doc = docs.active_mut().unwrap();
        nesting::generate(doc, &[Target::Study(0)]).unwrap();
        let folder = tempfile::tempdir().unwrap();
        let none = |_: Option<&std::path::Path>| -> Option<std::path::PathBuf> {
            panic!("one sheet is saved to a file")
        };
        // a nest is no sheet
        select(doc, "Nest.1");
        assert!(nesting::export_selected(doc, |_, _| panic!("no sheet"), none).is_err());
        doc.selection.clear();
        let sheets: Vec<String> = {
            let study = tree(doc).children[4].children[0].clone();
            study
                .children
                .iter()
                .map(|n| n.children[0].label.clone())
                .collect()
        };
        assert_eq!(
            menu(&NodeKind::NestSheet("S".into(), "N".into(), "P".into())),
            [nesting::EXPORT]
        );
        // one sheet: a file, offered under the sheet's name, in the document's units
        select(doc, &sheets[0]);
        let file = folder.path().join("one");
        let offered = format!("{}.dxf", sheets[0]);
        let status = nesting::export_selected(
            doc,
            |_, name| {
                assert_eq!(name, offered);
                Some(file.clone())
            },
            none,
        )
        .unwrap();
        let written = file.with_extension("dxf");
        assert_eq!(status, written.display().to_string());
        let text = std::fs::read_to_string(&written).unwrap();
        assert!(text.contains("$INSUNITS\n70\n4\n"), "{text}");
        assert_eq!(text.matches("0\nLINE\n").count(), 4);
        // cancelled: nothing is written
        assert!(nesting::export_selected(doc, |_, _| None, none).is_err());
        // several sheets: a folder, each sheet under its own name
        select(doc, &sheets[1]);
        nesting::export_selected(
            doc,
            |_, _| panic!("several sheets are saved in a folder"),
            |last| {
                assert_eq!(last, Some(folder.path()));
                Some(folder.path().to_path_buf())
            },
        )
        .unwrap();
        for label in &sheets {
            assert!(folder.path().join(format!("{label}.dxf")).is_file());
        }
    }

    #[test]
    fn a_plate_larger_than_the_default_sheet_is_nested_on_stock_from_the_library() {
        let mut d = Design::new_parametric();
        let size = ["120 cm", "60 cm", "4 mm"];
        d.add_primitive(PrimitiveShape::Box, SketchPlane::XY, &size, 3)
            .unwrap();
        let mut docs = Documents::new();
        docs.add(d);
        let doc = docs.active_mut().unwrap();
        let mut create = Dialog::start(doc, nesting::CREATE).unwrap();
        let Request::Nest(nesting::Action::Create(dialog)) = &mut create.request else {
            panic!("not the study dialog");
        };
        dialog.study.props.insert("jobQuantity".into(), 1.);
        dialog.calculate = false;
        create.run(doc).unwrap();
        select(doc, "Nest.1");
        assert!(nesting::generate_selected(doc).is_err());
        assert!(super::super::available(super::super::library::LIBRARY));
        let mut library = Dialog::start(doc, super::super::library::LIBRARY).unwrap();
        let Request::Nest(nesting::Action::Library(dialog)) = &mut library.request else {
            panic!("not the material library");
        };
        let steel = &mut dialog.library_mut().materials[1];
        assert_eq!(steel.material.id, "Steel - 4mm");
        let sheet = &mut steel.packagings[0].packaging;
        (sheet.length, sheet.width) = (2500., 1250.);
        library.run(doc).unwrap();
        assert!(doc.is_modified());
        assert_eq!(
            nesting::generate_selected(doc).unwrap(),
            "Nest.1 · sheets: 1"
        );
        let label = tree(doc).children[4].children[0].children[0].children[0]
            .label
            .clone();
        doc.selection.clear();
        select(doc, &label);
        let folder = tempfile::tempdir().unwrap();
        let file = folder.path().join("plate.dxf");
        nesting::export_selected(doc, |_, _| Some(file.clone()), |_| None).unwrap();
        let text = std::fs::read_to_string(&file).unwrap();
        // the plate, turned across the sheet, keeps the new material's 10 mm frame
        assert!(
            text.contains("$EXTMIN\n10\n10.0000\n20\n10.0000\n"),
            "{text}"
        );
        assert!(
            text.contains("$EXTMAX\n10\n610.0000\n20\n1210.0000\n"),
            "{text}"
        );
    }
}
