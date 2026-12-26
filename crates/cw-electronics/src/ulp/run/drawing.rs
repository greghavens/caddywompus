//! Index the drawing once. Each object keeps its source node and, for
//! geometry in a placed package or symbol, its instance transform.
use super::*;
use crate::eagle::{
    EagleFile,
    plot::{mirror, n, rot, transform, xy},
    xml::Element as E,
};
use ObjType as T;
use Value::{Int, Object, Real};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct Handle {
    pub node: usize,
    place: usize,
}
impl Handle {
    fn at(node: usize) -> Self {
        Self { node, place: 0 }
    }
}

#[derive(Default)]
struct Node {
    e: E,
    children: Vec<usize>,
    parent: usize,
}
#[derive(Default)]
pub(super) struct Drawing {
    nodes: Vec<Node>,
    root: usize,
    doc: usize,
    path: String,
    signals: BTreeMap<(String, String), usize>,
}
impl Drawing {
    pub fn new(file: Option<&EagleFile>, path: &str) -> Self {
        let mut d = Self {
            nodes: vec![Node::default()],
            path: path.into(),
            ..Self::default()
        };
        if let Some(root) = file.and_then(EagleFile::drawing) {
            d.root = d.insert(root, 0);
            d.doc = d.nodes[d.root]
                .children
                .iter()
                .copied()
                .find(|&i| matches!(d.e(i).name.as_str(), "board" | "schematic" | "library"))
                .unwrap_or(0);
            for (i, node) in d.nodes.iter().enumerate() {
                if node.e.name == "contactref" {
                    d.signals.insert(
                        (d.attr(i, "element").into(), d.attr(i, "pad").into()),
                        node.parent,
                    );
                }
            }
        }
        d
    }
    fn insert(&mut self, e: &E, parent: usize) -> usize {
        let id = self.nodes.len();
        let mut elem = E::new(&e.name);
        elem.attrs = e.attrs.clone();
        if matches!(e.name.as_str(), "text" | "description" | "attribute") {
            elem = elem.with_text(e.text())
        }
        self.nodes.push(Node {
            e: elem,
            parent,
            children: vec![],
        });
        let mut children = e
            .elements()
            .map(|el| self.insert(el, id))
            .collect::<Vec<_>>();
        if matches!(e.name.as_str(), "polygon" | "polygonshape" | "polygonpour") {
            let vertices = e.children_named("vertex").collect::<Vec<_>>();
            for (&a, &b) in vertices.iter().zip(vertices.iter().cycle().skip(1)) {
                let mut wire = E::new("wire");
                for (key, source, attr) in [
                    ("x1", a, "x"),
                    ("y1", a, "y"),
                    ("x2", b, "x"),
                    ("y2", b, "y"),
                    ("curve", a, "curve"),
                    ("layer", e, "layer"),
                    ("width", e, "width"),
                ] {
                    wire.set_attr(key, source.attr(attr).unwrap_or("0"))
                }
                children.push(self.insert(&wire, id))
            }
        }
        self.nodes[id].children = children;
        id
    }
    fn e(&self, id: usize) -> &E {
        &self.nodes[id].e
    }
    fn attr(&self, id: usize, key: &str) -> &str {
        self.e(id).attr(key).unwrap_or_default()
    }
    fn child(&self, id: usize, key: &str) -> usize {
        self.nodes[id]
            .children
            .iter()
            .copied()
            .find(|&k| self.e(k).name == key)
            .unwrap_or(0)
    }
    fn ancestor(&self, mut id: usize, tag: &str) -> usize {
        while id != 0 && self.e(id).name != tag {
            id = self.nodes[id].parent
        }
        id
    }
    fn list(&self, id: usize, tag: &str) -> &[usize] {
        &self.nodes[self.child(id, tag)].children
    }
    fn named(&self, id: usize, tag: &str, name: &str) -> usize {
        self.list(id, tag)
            .iter()
            .copied()
            .find(|&i| self.attr(i, "name") == name)
            .unwrap_or(0)
    }
    fn library(&self, id: usize) -> usize {
        let own = self.ancestor(id, "library");
        if own != 0 {
            own
        } else {
            self.named(self.doc, "libraries", self.attr(id, "library"))
        }
    }
    fn part(&self, id: usize) -> usize {
        self.named(self.doc, "parts", self.attr(id, "part"))
    }
    fn deviceset(&self, id: usize) -> usize {
        self.named(self.library(id), "devicesets", self.attr(id, "deviceset"))
    }
    fn gate(&self, id: usize) -> usize {
        self.named(
            self.deviceset(self.part(id)),
            "gates",
            self.attr(id, "gate"),
        )
    }
    fn package(&self, id: usize) -> usize {
        self.named(self.library(id), "packages", self.attr(id, "package"))
    }
    fn instance(&self, id: usize) -> usize {
        self.list(self.ancestor(id, "sheet"), "instances")
            .iter()
            .copied()
            .find(|&k| {
                self.attr(id, "part") == self.attr(k, "part")
                    && self.attr(id, "gate") == self.attr(k, "gate")
            })
            .unwrap_or(0)
    }
    pub fn context(&self, kind: ContextKind) -> Handle {
        Handle::at(match kind {
            ContextKind::Board => self.child(self.root, "board"),
            ContextKind::Schematic => self.child(self.root, "schematic"),
            ContextKind::Library => self.child(self.root, "library"),
            ContextKind::Sheet => self.child(self.child(self.doc, "sheets"), "sheet"),
            _ => 0,
        })
    }
    pub fn items(&self, h: Handle, m: &LoopMember, arg: Option<&Value>) -> Vec<Handle> {
        let id = h.node;
        if id == 0 {
            return vec![];
        }
        let tag = m.name;
        let root = match tag {
            "layers" => self.root,
            "gates" if self.e(id).name == "device" => self.ancestor(id, "deviceset"),
            "attributes" if self.e(id).name == "device" => self.named(
                id,
                "technologies",
                &arg.map(Value::text).unwrap_or_default(),
            ),
            _ => id,
        };
        let mut ids = Vec::new();
        let target = match tag {
            "footprints" => "packages",
            "busses" => "busses",
            "allparts" => "parts",
            "allnets" => "nets",
            _ => tag,
        };
        if target == "instances" && self.e(id).name == "part" {
            for &sheet in self.list(self.doc, "sheets") {
                ids.extend(
                    self.list(sheet, "instances")
                        .iter()
                        .filter(|&&i| self.attr(i, "part") == self.attr(id, "name"))
                        .copied(),
                )
            }
        } else if target == "nets" && self.e(id).name == "schematic" {
            for &sheet in self.list(id, "sheets") {
                ids.extend_from_slice(self.list(sheet, "nets"))
            }
        } else if target == "devices" && self.e(id).name == "library" {
            for &set in self.list(id, "devicesets") {
                ids.extend_from_slice(self.list(set, "devices"))
            }
        } else if matches!(tag, "pinrefs" | "portrefs") && self.e(id).name == "net" {
            for &seg in &self.nodes[id].children {
                ids.extend(
                    self.nodes[seg]
                        .children
                        .iter()
                        .filter(|&&k| self.e(k).name == tag.trim_end_matches('s'))
                        .copied(),
                )
            }
        } else if self.child(root, target) != 0 {
            ids.extend_from_slice(self.list(root, target))
        } else {
            let singular = match tag {
                "classes" => "class",
                "libraries" => "library",
                "busses" => "bus",
                "contours" => "wire",
                "polyPours" => "polygonpour",
                "polyShapes" => "polygonshape",
                _ => target.strip_suffix('s').unwrap_or(target),
            };
            for source in [root, self.child(root, "plain")] {
                for &i in &self.nodes[source].children {
                    let t = self.e(i).name.as_str();
                    if t == singular
                        || matches!(
                            (tag, t),
                            ("contacts", "pad" | "smd")
                                | ("polygons", "polygonshape" | "polygonpour")
                                | ("polyPours" | "polyShapes", "polygon")
                        )
                    {
                        ids.push(i)
                    }
                }
            }
        }
        ids.into_iter()
            .map(|node| Handle {
                node,
                place: h.place,
            })
            .collect()
    }
    fn relation(&self, h: Handle, t: T) -> Handle {
        let id = h.node;
        if id == 0 {
            return Handle::default();
        }
        let mut place = h.place;
        let n = match t {
            T::Footprint => {
                if self.e(id).name == "element" {
                    place = id
                }
                self.package(id)
            }
            T::Contact => {
                let el = self.named(self.doc, "elements", self.attr(id, "element"));
                place = el;
                self.nodes[self.package(el)]
                    .children
                    .iter()
                    .copied()
                    .find(|&i| {
                        matches!(self.e(i).name.as_str(), "pad" | "smd")
                            && self.attr(i, "name") == self.attr(id, "pad")
                    })
                    .unwrap_or(0)
            }
            T::Element => self.named(self.doc, "elements", self.attr(id, "element")),
            T::Pad if self.e(id).name == "pad" => id,
            T::Smd if self.e(id).name == "smd" => id,
            T::Class => {
                let k = self.e(id).attr("class").unwrap_or("0");
                self.list(self.doc, "classes")
                    .iter()
                    .copied()
                    .find(|&i| self.attr(i, "number") == k)
                    .unwrap_or(0)
            }
            T::Grid => self.child(self.root, "grid"),
            T::Arc if n(self.e(id), "curve") != 0. => id,
            T::Area => id,
            T::Part => self.part(id),
            T::Instance => self.instance(id),
            T::Gate => {
                place = id;
                self.gate(id)
            }
            T::DeviceSet => self.deviceset(id),
            T::Device => self.named(self.deviceset(id), "devices", self.attr(id, "device")),
            T::Symbol => self.named(self.library(id), "symbols", self.attr(id, "symbol")),
            T::Pin => {
                let instance = self.instance(id);
                place = instance;
                let gate = self.gate(instance);
                let symbol = self.named(self.library(gate), "symbols", self.attr(gate, "symbol"));
                self.nodes[symbol]
                    .children
                    .iter()
                    .copied()
                    .find(|&i| {
                        self.e(i).name == "pin" && self.attr(i, "name") == self.attr(id, "pin")
                    })
                    .unwrap_or(0)
            }
            _ => 0,
        };
        if n == 0 {
            Handle::default()
        } else {
            Handle { node: n, place }
        }
    }
}
