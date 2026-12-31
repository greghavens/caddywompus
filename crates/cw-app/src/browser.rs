//! The browser: the tree view of a design (core-app-ui.md §6.3; design-structure.md §4).
//!
//! The tree is rebuilt from the design whenever it is shown, so it always reflects the
//! design. The root node is the document; under it come the document settings and named
//! views, then the root component's folders and its occurrences. Each occurrence holds its
//! component's folders and child occurrences the same way.
//!
//! Folders appear in [`FOLDER_ORDER`]; Origin is always present, every other folder only
//! when it holds something. Nodes have a stable key built from their path, which the view
//! uses to remember what is expanded; new trees start with the root expanded.

use std::collections::BTreeSet;

use cw_design::construction::{ConstructionKey, ConstructionKind, OriginItem};
use cw_design::{
    BodyKey, ComponentFolder, ComponentKey, Design, Entity, EntryKey, EntryKind, OccurrencePath,
};

use crate::error::{AppResult, api};

/// The folders of a component in the order the browser lists them.
pub const FOLDER_ORDER: [ComponentFolder; 4] = [
    ComponentFolder::Origin,
    ComponentFolder::Bodies,
    ComponentFolder::Sketches,
    ComponentFolder::Construction,
];

/// The named views every design has, in browser order.
pub const DEFAULT_NAMED_VIEWS: [&str; 4] = ["TOP", "FRONT", "RIGHT", "HOME"];

/// The origin items in the order the Origin folder lists them.
pub const ORIGIN_ORDER: [OriginItem; 7] = [
    OriginItem::Point,
    OriginItem::XAxis,
    OriginItem::YAxis,
    OriginItem::ZAxis,
    OriginItem::XyPlane,
    OriginItem::XzPlane,
    OriginItem::YzPlane,
];

/// What a browser node shows.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum NodeKind {
    /// The document (the root component).
    Document(ComponentKey),
    /// The document settings (units).
    DocumentSettings,
    /// The units setting.
    Units,
    /// The design type setting (Part, Assembly or Hybrid Design).
    DesignType,
    /// The named views folder.
    NamedViews,
    /// A named view.
    NamedView(String),
    /// A folder of a component.
    Folder(ComponentKey, ComponentFolder),
    /// A body.
    Body(BodyKey),
    /// A sketch.
    Sketch(EntryKey),
    /// A construction plane, axis or point (origin ones included).
    Construction(ConstructionKey),
    /// An occurrence, by its path from the root.
    Occurrence(OccurrencePath),
    /// The flat pattern's Bend Lines group.
    BendLines,
    /// A bend-line body of a component's flat pattern: the extent lines when the flag is
    /// set, else the centre lines.
    FlatLines(ComponentKey, bool),
    /// The Manufacture workspace's root.
    CamRoot,
    /// The design's models in the Manufacture workspace.
    Models,
    /// The manufacturing models folder, which holds the nest studies.
    ManufacturingModels,
    /// A nest study, by its label.
    NestStudy(String),
    /// A nest, by its study's label and its own.
    Nest(String, String),
    /// A nest's result sheet, by its study's and nest's labels and its own.
    NestSheet(String, String, String),
    /// The manufacturing model of a sheet that is gone, by its id.
    SheetModel(String),
    /// A body of a nest sheet's manufacturing model, by the model's id and its place there.
    SheetModelBody(String, usize),
    /// The setups folder.
    Setups,
    /// A setup, folder or operation of the Manufacture workspace.
    CamObject(cw_cam::document::ObjectId),
}

/// The open flat pattern's bend-line bodies: its component and whether the centre-line
/// and extent-line bodies exist.
pub type FlatLines = Option<(ComponentKey, (bool, bool))>;

/// One node of the browser tree.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Node {
    /// The stable key (its path of labels and kinds).
    pub key: String,
    /// The text shown.
    pub label: String,
    /// What the node shows.
    pub kind: NodeKind,
    /// The light bulb, for nodes that have one.
    pub bulb: Option<bool>,
    /// Whether the node is expanded when it first appears.
    pub starts_open: bool,
    /// The children in display order.
    pub children: Vec<Self>,
}

impl Node {
    pub(crate) fn new(
        parent: &str,
        tag: &str,
        label: String,
        kind: NodeKind,
        bulb: Option<bool>,
    ) -> Self {
        Self {
            key: format!("{parent}/{tag}"),
            label,
            kind,
            bulb,
            starts_open: false,
            children: Vec::new(),
        }
    }

    /// The occurrence the node with `key` stands under, however deep; `None` for one that
    /// belongs to the root component.
    #[must_use]
    pub fn occurrence_above(&self, key: &str) -> Option<&OccurrencePath> {
        let mut found = None;
        let mut at = self;
        while let Some(next) = at.children.iter().find(|c| {
            key.strip_prefix(c.key.as_str())
                .is_some_and(|rest| rest.starts_with('/'))
        }) {
            if let NodeKind::Occurrence(p) = &next.kind {
                found = Some(p);
            }
            at = next;
        }
        found
    }

    /// Every node in display order (depth first), with its depth.
    #[must_use]
    pub fn walk(&self) -> Vec<(usize, &Self)> {
        let mut out = Vec::new();
        let mut stack = vec![(0usize, self)];
        while let Some((d, n)) = stack.pop() {
            out.push((d, n));
            for c in n.children.iter().rev() {
                stack.push((d + 1, c));
            }
        }
        out
    }
}

fn folder_label(folder: ComponentFolder) -> &'static str {
    match folder {
        ComponentFolder::Origin => "Origin",
        ComponentFolder::Construction => "Construction",
        ComponentFolder::Sketches => "Sketches",
        ComponentFolder::Joints => "Joints",
        ComponentFolder::JointOrigins => "Joint Origins",
        ComponentFolder::Bodies => "Bodies",
        ComponentFolder::Canvases => "Canvases",
        ComponentFolder::Decals => "Decals",
    }
}

/// Builds the browser tree of a design.
///
/// `document_name` labels the root, `units` the units setting, and `named_views` lists the
/// design's named views.
#[must_use]
pub fn build(
    design: &Design,
    document_name: &str,
    units: &str,
    named_views: &[String],
    flat: FlatLines,
) -> Node {
    let root = design.root_component_key();
    let mut node = Node {
        key: "doc".to_owned(),
        label: document_name.to_owned(),
        kind: NodeKind::Document(root),
        bulb: None,
        starts_open: true,
        children: Vec::new(),
    };
    let mut settings = Node::new(
        &node.key,
        "settings",
        "Document Settings".to_owned(),
        NodeKind::DocumentSettings,
        None,
    );
    settings.children.push(Node::new(
        &settings.key,
        "units",
        format!("Units: {units}"),
        NodeKind::Units,
        None,
    ));
    let design_type = match design.design_intent() {
        cw_design::DesignIntent::Part => "Part Design",
        cw_design::DesignIntent::Assembly => "Assembly Design",
        cw_design::DesignIntent::Hybrid => "Hybrid Design",
    };
    settings.children.push(Node::new(
        &settings.key,
        "type",
        design_type.to_owned(),
        NodeKind::DesignType,
        None,
    ));
    node.children.push(settings);
    node.children.push(named_views_node(&node.key, named_views));
    let key = node.key.clone();
    add_component(design, root, true, &key, &mut node.children);
    if let Some((component, (centre, extent))) = flat {
        let mut group = Node::new(
            &key,
            "bendlines",
            "Bend Lines".to_owned(),
            NodeKind::BendLines,
            None,
        );
        for (exists, is_extent, tag, label) in [
            (centre, false, "centre", "Center Lines"),
            (extent, true, "extent", "Extent Lines"),
        ] {
            if exists {
                let on = design
                    .flat_pattern_lines_light_bulb(component, is_extent)
                    .ok()
                    .flatten();
                group.children.push(Node::new(
                    &group.key,
                    tag,
                    label.to_owned(),
                    NodeKind::FlatLines(component, is_extent),
                    on,
                ));
            }
        }
        if !group.children.is_empty() {
            node.children.push(group);
        }
    }
    add_occurrences(design, &key, &mut node.children);
    node
}

/// The named views folder with its views.
pub(crate) fn named_views_node(parent: &str, named_views: &[String]) -> Node {
    let mut views = Node::new(
        parent,
        "views",
        "Named Views".to_owned(),
        NodeKind::NamedViews,
        None,
    );
    for (i, v) in named_views.iter().enumerate() {
        views.children.push(Node::new(
            &views.key,
            &format!("view{i}"),
            v.clone(),
            NodeKind::NamedView(v.clone()),
            None,
        ));
    }
    views
}

/// Adds the root component's occurrences.
pub(crate) fn add_occurrences(design: &Design, parent: &str, out: &mut Vec<Node>) {
    let root = design.root_component_key();
    for occ in design.component_occurrences(root).unwrap_or_default() {
        add_occurrence(design, OccurrencePath::from(occ), parent, out);
    }
}

/// Adds the folders of a component.
pub(crate) fn add_component(
    design: &Design,
    component: ComponentKey,
    is_root: bool,
    parent: &str,
    out: &mut Vec<Node>,
) {
    for folder in FOLDER_ORDER {
        let bulb = design.component_folder_light_bulb(component, folder).ok();
        let mut f = Node::new(
            parent,
            folder_label(folder),
            folder_label(folder).to_owned(),
            NodeKind::Folder(component, folder),
            bulb,
        );
        match folder {
            ComponentFolder::Origin => {
                for item in ORIGIN_ORDER {
                    if let Ok(k) = design.origin_construction(component, item) {
                        f.children.push(construction_node(design, &f.key, k));
                    }
                }
            }
            ComponentFolder::Bodies => {
                for (i, b) in design
                    .component_bodies(component)
                    .unwrap_or_default()
                    .into_iter()
                    .enumerate()
                {
                    let on = design.is_light_bulb_on(Entity::Body(b)).ok();
                    f.children.push(Node::new(
                        &f.key,
                        &format!("b{i}"),
                        design
                            .body_name(b)
                            .unwrap_or_else(|_| format!("Body{}", i + 1)),
                        NodeKind::Body(b),
                        on,
                    ));
                }
            }
            ComponentFolder::Sketches if is_root => {
                for e in design.entries() {
                    if design.entry_kind(e) == Some(EntryKind::Sketch) {
                        let name = design.entry_name(e).unwrap_or_default();
                        let on = design.is_light_bulb_on(Entity::Feature(e)).ok();
                        f.children.push(Node::new(
                            &f.key,
                            &format!("s{name}"),
                            name,
                            NodeKind::Sketch(e),
                            on,
                        ));
                    }
                }
            }
            ComponentFolder::Construction => {
                for kind in [
                    ConstructionKind::Plane,
                    ConstructionKind::Axis,
                    ConstructionKind::Point,
                ] {
                    for k in design.constructions(component, kind).unwrap_or_default() {
                        if ORIGIN_ORDER.iter().any(|o| {
                            design
                                .origin_construction(component, *o)
                                .is_ok_and(|ok| ok == k)
                        }) {
                            continue;
                        }
                        f.children.push(construction_node(design, &f.key, k));
                    }
                }
            }
            _ => {}
        }
        if folder == ComponentFolder::Origin || !f.children.is_empty() {
            out.push(f);
        }
    }
}

fn construction_node(design: &Design, parent: &str, k: ConstructionKey) -> Node {
    let name = design.construction_name(&k).unwrap_or_default();
    let on = design.construction_light_bulb(&k).ok();
    Node::new(
        parent,
        &format!("c{name}"),
        name,
        NodeKind::Construction(k),
        on,
    )
}

fn add_occurrence(design: &Design, path: OccurrencePath, parent: &str, out: &mut Vec<Node>) {
    let full = design
        .occurrence_full_path_name(path.clone())
        .unwrap_or_default();
    let label = full.rsplit('+').next().unwrap_or_default().to_owned();
    let on = design.occurrence_light_bulb(path.clone()).ok();
    let mut node = Node::new(
        parent,
        &format!("o{label}"),
        label,
        NodeKind::Occurrence(path.clone()),
        on,
    );
    if let Ok(component) = design.occurrence_component(path.clone()) {
        let key = node.key.clone();
        add_component(design, component, false, &key, &mut node.children);
    }
    for child in design
        .occurrence_child_occurrences(path)
        .unwrap_or_default()
    {
        let key = node.key.clone();
        add_occurrence(design, child, &key, &mut node.children);
    }
    out.push(node);
}

/// Turns the light bulb of a node on or off. Nodes without a bulb return false.
///
/// # Errors
/// The design's failure for a stale entity.
pub fn set_bulb(design: &mut Design, kind: &NodeKind, on: bool) -> AppResult<bool> {
    api(|| {
        Ok(match kind {
            NodeKind::Folder(c, f) => design.set_component_folder_light_bulb(*c, *f, on)?,
            NodeKind::Body(b) => design.set_light_bulb_on(&[Entity::Body(*b)], on)?,
            NodeKind::Sketch(e) => design.set_light_bulb_on(&[Entity::Feature(*e)], on)?,
            NodeKind::Construction(k) => design.set_construction_light_bulb(k, on)?,
            NodeKind::Occurrence(p) => design.set_occurrence_light_bulb(p.clone(), on)?,
            NodeKind::FlatLines(c, extent) => {
                design.set_flat_pattern_lines_light_bulb(*c, *extent, on)?
            }
            _ => false,
        })
    })
}

/// The browser view state: which nodes are expanded.
#[derive(Clone, Debug)]
pub struct BrowserView {
    expanded: BTreeSet<String>,
    /// The nodes that start open and have been shown.
    met: BTreeSet<String>,
}

impl Default for BrowserView {
    fn default() -> Self {
        Self {
            expanded: BTreeSet::from(["doc".to_owned()]),
            met: BTreeSet::from(["doc".to_owned()]),
        }
    }
}

/// One visible row of the browser.
#[derive(Clone, Copy, Debug)]
pub struct Row<'a> {
    /// The indentation level.
    pub depth: usize,
    /// The node.
    pub node: &'a Node,
    /// Whether the node is expanded.
    pub expanded: bool,
}

impl BrowserView {
    /// The root expanded, everything else collapsed.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Expands the nodes of `root` that start open and have not been shown before.
    pub fn meet(&mut self, root: &Node) {
        for (_, node) in root.walk() {
            if node.starts_open && self.met.insert(node.key.clone()) {
                self.expanded.insert(node.key.clone());
            }
        }
    }

    /// Whether the node with `key` is expanded.
    #[must_use]
    pub fn is_expanded(&self, key: &str) -> bool {
        self.expanded.contains(key)
    }

    /// Expands or collapses a node.
    pub fn set_expanded(&mut self, key: &str, on: bool) {
        if on {
            self.expanded.insert(key.to_owned());
        } else {
            self.expanded.remove(key);
        }
    }

    /// Flips a node.
    pub fn toggle(&mut self, key: &str) {
        let on = !self.is_expanded(key);
        self.set_expanded(key, on);
    }

    /// The visible rows: a node's children show only while it is expanded.
    #[must_use]
    pub fn rows<'a>(&self, root: &'a Node) -> Vec<Row<'a>> {
        let mut out = Vec::new();
        self.push_rows(root, 0, &mut out);
        out
    }

    fn push_rows<'a>(&self, node: &'a Node, depth: usize, out: &mut Vec<Row<'a>>) {
        let expanded = self.is_expanded(&node.key);
        out.push(Row {
            depth,
            node,
            expanded,
        });
        if expanded {
            for c in &node.children {
                self.push_rows(c, depth + 1, out);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_design_tree() {
        let d = Design::new_parametric();
        let t = build(&d, "Untitled", "mm", &[], None);
        let labels: Vec<&str> = t.children.iter().map(|n| n.label.as_str()).collect();
        assert_eq!(labels, ["Document Settings", "Named Views", "Origin"]);
        let origin = &t.children[2];
        assert_eq!(origin.children.len(), 7);
        assert_eq!(t.children[0].children[0].label, "Units: mm");
        let view = BrowserView::new();
        assert_eq!(view.rows(&t).len(), 4);
    }

    #[test]
    fn sketches_occurrences_and_bulbs() {
        let mut d = Design::new_parametric();
        let sk = d.add_sketch(None).unwrap();
        let root = d.root_component_key();
        d.add_new_component(root, cw_design::types::IDENTITY)
            .unwrap();
        let t = build(&d, "Doc", "mm", &["Front".to_owned()], None);
        let labels: Vec<&str> = t.children.iter().map(|n| n.label.as_str()).collect();
        assert_eq!(
            labels[..4],
            ["Document Settings", "Named Views", "Origin", "Sketches"]
        );
        assert_eq!(t.children[1].children[0].label, "Front");
        let occ = t.children.last().unwrap();
        assert!(matches!(occ.kind, NodeKind::Occurrence(_)));
        assert_eq!(occ.children[0].label, "Origin");
        let sketches = &t.children[3];
        assert_eq!(sketches.children[0].kind, NodeKind::Sketch(sk));
        assert_eq!(sketches.children[0].bulb, Some(true));
        assert!(set_bulb(&mut d, &sketches.children[0].kind, false).unwrap());
        let t2 = build(&d, "Doc", "mm", &[], None);
        let s = t2
            .walk()
            .into_iter()
            .find(|(_, n)| n.kind == NodeKind::Sketch(sk))
            .unwrap()
            .1;
        assert_eq!(s.bulb, Some(false));
        let mut view = BrowserView::new();
        let rows = view.rows(&t2).len();
        view.toggle(&t2.children[2].key);
        assert_eq!(view.rows(&t2).len(), rows + 7);
        view.toggle(&t2.children[2].key);
        assert_eq!(view.rows(&t2).len(), rows);
    }
}
