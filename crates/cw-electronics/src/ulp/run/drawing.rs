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
    bounds: [(f64, f64); 2],
    parent: usize,
}
#[derive(Default)]
pub(super) struct Drawing {
    nodes: Vec<Node>,
    root: usize,
    doc: usize,
    path: String,
    used: std::collections::BTreeSet<usize>,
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
        let mut bounds = [(0., 0.); 2];
        if matches!(e.name.as_str(), "board" | "sheet" | "package" | "symbol") {
            let plot = crate::eagle::plot::flatten(e, e, e);
            if matches!(e.name.as_str(), "board" | "sheet")
                || self.e(parent).name == "packages" && self.ancestor(parent, "board") == 0
            {
                self.used.extend(plot.iter().map(|p| p.0));
            }
            let (lo, hi) = crate::eagle::pdf::bounds(&plot);
            bounds = [lo, hi];
        }
        self.nodes.push(Node {
            bounds,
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
impl Drawing {
    pub fn field(&self, h: Handle, owner: Base, m: &DataMember, arg: Option<&Value>) -> Value {
        let id = h.node;
        if id == 0 {
            return Value::default_for(Ty::scalar(m.ty));
        }
        if let Base::Obj(t) = m.ty {
            return Object(self.relation(h, t));
        }
        let k = m.name;
        let e = self.e(id);
        let place = self.e(h.place);
        let placed = |p| transform(p, xy(place), rot(place), mirror(place));
        let unit = |x: f64| Int((x * crate::units::MM_U as f64).round() as i32);
        let flag = |x: bool| Int(i32::from(x));
        let attr = |k| self.attr(id, k);
        let a = attr(k);
        let kind = e.name.as_str();
        let point = |i| placed((n(e, &format!("x{i}")), n(e, &format!("y{i}"))));
        let flips = mirror(place);
        let curve = n(e, "curve") * if flips { -1. } else { 1. };
        if owner == Base::Obj(T::Area) {
            let [lo, hi] = self.nodes[id].bounds;
            let corners = [
                placed(lo),
                placed(hi),
                placed((lo.0, hi.1)),
                placed((hi.0, lo.1)),
            ];
            let coords = corners
                .into_iter()
                .map(|p| if k.starts_with('x') { p.0 } else { p.1 });
            return unit(if k.ends_with('1') {
                coords.fold(f64::INFINITY, f64::min)
            } else {
                coords.fold(f64::NEG_INFINITY, f64::max)
            });
        }
        if owner == Base::Obj(T::Arc) {
            let (mut p, mut q) = (point(1), point(2));
            if curve < 0. {
                std::mem::swap(&mut p, &mut q)
            }
            let f = 0.5 / (curve.abs().to_radians() / 2.).tan();
            let (u, v) = (
                (p.0 + q.0) / 2. - (q.1 - p.1) * f,
                (p.1 + q.1) / 2. + (q.0 - p.0) * f,
            );
            let start = (p.1 - v).atan2(p.0 - u).to_degrees().rem_euclid(360.);
            match k {
                "angle1" => return Real(start),
                "angle2" => return Real(start + curve.abs()),
                "radius" => return unit((p.0 - u).hypot(p.1 - v)),
                "xc" => return unit(u),
                "yc" => return unit(v),
                "x1" => return unit(p.0),
                "x2" => return unit(q.0),
                "y1" => return unit(p.1),
                "y2" => return unit(q.1),
                _ => (),
            }
        }
        match k {
            "used" if kind == "layer" => flag(self.used.contains(&(n(e, "number") as usize))),
            "name" if id == self.doc => Value::string(&self.path),
            "name" if kind == "instance" => Value::string(attr("part")),
            "value" if kind == "instance" => Value::string(self.attr(self.part(id), "value")),
            "value" if kind == "text" => Value::string(e.text()),
            "library" => Value::string(self.attr(self.library(id), "name")),
            "libraryurn" => Value::string(self.attr(self.library(id), "urn")),
            "attribute" => {
                let key = arg.map(Value::text).unwrap_or_default();
                let v = self.nodes[id]
                    .children
                    .iter()
                    .find(|&&i| self.e(i).name == "attribute" && self.attr(i, "name") == key)
                    .map(|&i| self.attr(i, "value"))
                    .unwrap_or_default();
                Value::string(v)
            }
            "headline" | "description" => {
                let desc = self.e(self.child(id, "description")).text();
                Value::string(if k == "headline" {
                    desc.lines().next().unwrap_or_default()
                } else {
                    &desc
                })
            }
            "signal" => {
                let net = self
                    .signals
                    .get(&(self.attr(h.place, "name").into(), attr("name").into()))
                    .copied()
                    .unwrap_or(0);
                Value::string(self.attr(net, "name"))
            }
            "number" if kind == "sheet" => Int(1 + self.nodes[self.nodes[id].parent]
                .children
                .iter()
                .position(|&i| i == id)
                .unwrap_or_default() as i32),
            "sheet" => {
                let sheet = self.ancestor(id, "sheet");
                Int(self
                    .list(self.doc, "sheets")
                    .iter()
                    .position(|&i| i == sheet)
                    .map_or(0, |i| 1 + i as i32))
            }
            "x" | "y" => {
                let p = placed(xy(e));
                unit(if k == "x" { p.0 } else { p.1 })
            }
            "x1" | "x2" | "y1" | "y2" | "x3" | "y3" => {
                let p = point((k.as_bytes()[1] - b'0') as i32);
                unit(if k.starts_with('x') { p.0 } else { p.1 })
            }
            "dx" | "dy" | "radius" | "width" | "size" | "drill" | "spacing" | "isolate"
            | "diameter" | "extlength" | "offset" => unit(n(e, k)),
            "angle" => Real((rot(place) + rot(e)).to_degrees().rem_euclid(360.)),
            "curve" => Real(curve),
            "mirror" => flag(flips ^ mirror(e)),
            "spin" => flag(attr("rot").contains('S')),
            "layer" if flips => Int(match n(e, k) as i32 {
                l @ 1..=16 => 17 - l,
                l @ (21..=42 | 51..=52) => {
                    if l % 2 == 0 {
                        l - 1
                    } else {
                        l + 1
                    }
                }
                l => l,
            }),
            "unit" | "unitdist" => Int(match a {
                "mm" => 1,
                "mil" => 2,
                "inch" => 3,
                _ => 0,
            }),
            "on" if kind == "grid" => flag(attr("display") == "yes"),
            "dots" => flag(attr("style") == "dots"),
            "shape" => Int(match a {
                "square" => 0,
                "octagon" => 2,
                "long" => 3,
                "offset" => 4,
                _ => 1,
            }),
            "flags" => Int(i32::from(attr("stop") != "no")
                | if kind != "via" && attr("thermals") != "no" {
                    4
                } else {
                    0
                }
                | if (kind == "smd" && attr("cream") != "no") || attr("first") == "yes" {
                    8
                } else {
                    0
                }),
            "style" => Int(match a {
                "longdash" => 1,
                "shortdash" => 2,
                "dashdot" => 3,
                _ => 0,
            }),
            "cap" => flag(a != "flat"),
            "route" => flag(a == "any"),
            "font" => Int(match a {
                "proportional" => 1,
                "fixed" => 2,
                _ => 0,
            }),
            "populate" | "visible" | "thermals" | "orphans" => flag(a != "no"),
            "start" | "end" if kind == "via" => Int(attr("extent")
                .split('-')
                .nth(usize::from(k == "end"))
                .and_then(|s| s.parse().ok())
                .unwrap_or_default()),
            _ if m.ty == Base::Str => Value::string(a),
            _ if m.ty == Base::Real => Real(n(e, k)),
            _ => Int(if a == "yes" { 1 } else { n(e, k) as i32 }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn eval(xml: &str, src: &[u8]) -> Vec<u8> {
        let file = EagleFile::parse(&format!("<eagle><drawing>{xml}</drawing></eagle>")).unwrap();
        run_drawing("probe", src, &mut Environment::default(), &file, "test")
            .unwrap()
            .stdout
    }
    #[test]
    fn placed_contacts_and_signal_backlinks() {
        let xml = r#"<layers><layer number="16"/><layer number="20"/></layers>
 <board><libraries><library name="parts"><packages><package name="pair">
 <smd name="A" x="1" y="2" layer="1" dx="0.4" dy="0.3"/>
 </package></packages></library></libraries>
 <elements><element name="IC2" library="parts" package="pair" x="6" y="3" rot="MR90"/></elements>
 <signals><signal name="CLK"><contactref element="IC2" pad="A"/></signal></signals></board>"#;
        let src=br#"board(b){
 b.layers(l) if(l.used)printf("%d ",l.number);
 b.elements(e)e.package.contacts(c)printf("%s %s %d %d %d %d ",c.name,c.signal,c.x,c.y,c.smd.layer,c.pad?1:0);
 b.signals(s)s.contactrefs(r)printf("%s %s %s",r.element.name,r.contact.name,r.contact.signal);
 }"#;
        assert_eq!(eval(xml, src), b"16 A CLK 2560000 1280000 16 0 IC2 A CLK")
    }
    #[test]
    fn schematic_hierarchy_and_library() {
        let xml = r#"<schematic><libraries><library name="logic">
 <symbols><symbol name="AND"><pin name="IN" x="1" y="0"/></symbol></symbols>
 <devicesets><deviceset name="AND2"><gates><gate name="A" symbol="AND"/></gates></deviceset></devicesets>
 </library></libraries>
 <parts><part name="G1" library="logic" deviceset="AND2" value="dual"/></parts>
 <sheets><sheet/><sheet><instances><instance part="G1" gate="A" x="3" y="0"/></instances>
 <nets><net name="x"><segment><pinref part="G1" gate="A" pin="IN"/></segment></net></nets></sheet></sheets></schematic>"#;
        assert_eq!(
            eval(
                xml,
                br#"schematic(s){
 s.parts(p)p.instances(i)printf("%s %d %s ",i.name,i.sheet,i.gate.symbol.name);
 s.nets(n)n.pinrefs(r)printf("%s %s %d",r.part.value,r.pin.name,r.pin.x);
 }"#
            ),
            b"G1 2 AND dual IN 1280000"
        );
        assert_eq!(
            eval(
                r#"<library><packages><package name="cap"/></packages></library>"#,
                br#"library(l) l.footprints(p) printf("%s",p.name);"#
            ),
            b"cap"
        )
    }
}
