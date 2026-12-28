//! Physical component and pin mapping when starting a board from a schematic.
mod hierarchy;
mod update;
use super::{
    DrawingKind, EagleFile,
    number::{mm_text_to_units, units_to_mm_text},
    xml::{Element, Node},
};
use crate::error::EcadError;
use std::collections::{HashMap, HashSet};

fn bad(s: impl Into<String>) -> EcadError {
    EcadError::caller(s)
}
fn find<'a>(parent: &'a Element, collection: &str, key: &str) -> Result<&'a Element, EcadError> {
    parent
        .child(collection)
        .and_then(|c| c.elements().find(|part| part.attr("name") == Some(key)))
        .ok_or_else(|| bad(format!("missing {collection} entry {key}")))
}
fn required<'a>(entity: &'a Element, field: &str) -> Result<&'a str, EcadError> {
    entity
        .attr(field)
        .filter(|s| !s.trim().is_empty())
        .ok_or_else(|| bad(format!("missing {} {field}", entity.name)))
}

struct Footprint<'a> {
    mapping: &'a Element,
    pads: HashSet<&'a str>,
}

fn place_parts<'a>(
    design: &'a Element,
    board: &mut Element,
) -> Result<HashMap<&'a str, Footprint<'a>>, EcadError> {
    let mut table = HashMap::new();
    let mut names = HashSet::new();
    let mut libraries = Element::new("libraries");
    let mut parts = Element::new("elements");
    let mut x = 0.;
    let mut y = 0.;
    let mut height: f64 = 0.;
    let distance = |v: f64| {
        mm_text_to_units(&v.to_string())
            .map(units_to_mm_text)
            .ok_or_else(|| bad("initial layout exceeds the supported coordinate range"))
    };
    for item in design
        .child("parts")
        .into_iter()
        .flat_map(|p| p.children_named("part"))
    {
        let name = required(item, "name")?;
        if table.contains_key(name) {
            return Err(bad(format!("duplicate part {name}")));
        }
        let library = required(item, "library")?;
        let lib = find(design, "libraries", library)?;
        let devices = find(lib, "devicesets", required(item, "deviceset")?)?;
        let device = find(devices, "devices", item.attr("device").unwrap_or_default())?;
        let Some(package) = device.attr("package").filter(|s| !s.is_empty()) else {
            continue;
        };
        let body = find(lib, "packages", package)?;
        if names.insert(library) {
            let mut projected = Element::new("library").with_attr("name", library);
            for tag in ["description", "packages", "packages3d"] {
                if let Some(list) = lib.child(tag) {
                    projected = projected.with_child(list.clone());
                }
            }
            libraries = libraries.with_child(projected);
        }
        let pins = body
            .elements()
            .filter(|p| matches!(p.name.as_str(), "smd" | "pad"))
            .filter_map(|p| p.attr("name"))
            .collect();
        table.insert(
            name,
            Footprint {
                mapping: device,
                pads: pins,
            },
        );
        let (a, b) = super::Page::bounds(&super::plot::flatten(body, body, body));
        let size = ((b.0 - a.0).max(1.), (b.1 - a.1).max(1.));
        if x > 0. && x + size.0 > 110. {
            x = 0.;
            y += height + 3.;
            height = 0.;
        }
        let mut element = Element::new("element")
            .with_attr("name", name)
            .with_attr("library", library)
            .with_attr("package", package)
            .with_attr("value", item.attr("value").unwrap_or_default())
            .with_attr("x", distance(x + 5. - a.0)?)
            .with_attr("y", distance(y + 5. - a.1)?);
        for child in item.children_named("variant") {
            element = element.with_child(child.clone());
        }
        if let Some(populate) = item.attr("populate") {
            element.set_attr("populate", populate);
        }
        x += size.0 + 3.;
        height = height.max(size.1);
        parts = parts.with_child(element);
    }
    if let Some(dest) = board.child_mut("libraries") {
        *dest = libraries;
    }
    if let Some(dest) = board.child_mut("elements") {
        *dest = parts;
    }
    Ok(table)
}

fn signals<'a>(
    design: &'a Element,
    parts: &HashMap<&'a str, Footprint<'a>>,
) -> Result<Element, EcadError> {
    let mut assigned = HashMap::new();
    let mut order = Vec::<Element>::new();
    let mut index = HashMap::new();
    for sheet in design
        .child("sheets")
        .into_iter()
        .flat_map(|s| s.children_named("sheet"))
    {
        for net in sheet
            .child("nets")
            .into_iter()
            .flat_map(|s| s.children_named("net"))
        {
            let name = required(net, "name")?;
            let id = *index.entry(name).or_insert_with(|| {
                let n = order.len();
                order.push(
                    Element::new("signal")
                        .with_attr("name", name)
                        .with_attr("class", net.attr("class").unwrap_or("0")),
                );
                n
            });
            for pin in net
                .children_named("segment")
                .flat_map(|l| l.children_named("pinref"))
            {
                let component = required(pin, "part")?;
                let Some(part) = parts.get(component) else {
                    find(design, "parts", component)?;
                    continue;
                };
                let gate = required(pin, "gate")?;
                let pin = required(pin, "pin")?;
                let Some(contacts) = part
                    .mapping
                    .child("connects")
                    .and_then(|c| {
                        c.children_named("connect")
                            .find(|x| x.attr("gate") == Some(gate) && x.attr("pin") == Some(pin))
                    })
                    .and_then(|x| x.attr("pad"))
                    .filter(|s| !s.trim().is_empty())
                else {
                    return Err(bad(format!(
                        "{component}.{gate}.{pin} has no package mapping"
                    )));
                };
                for key in contacts.split_whitespace() {
                    if !part.pads.contains(key) {
                        return Err(bad(format!("missing {component}.{key}")));
                    }
                    if let Some(prev) = assigned.insert((component, key), name) {
                        if prev != name {
                            return Err(bad(format!("{component}.{key} belongs to two signals")));
                        }
                        continue;
                    }
                    let reference = Element::new("contactref")
                        .with_attr("element", component)
                        .with_attr("pad", key);
                    order[id].children.push(Node::Element(reference));
                }
            }
        }
    }
    let mut signals = Element::new("signals");
    for signal in order.into_iter().filter(|s| !s.children.is_empty()) {
        signals = signals.with_child(signal);
    }
    Ok(signals)
}

impl EagleFile {
    /// Resolve schematic device variants, gate pins and package pads into a new board.
    /// Virtual devices without a physical package stay on the schematic. Initial
    /// component positions are in rows and can be changed before routing.
    ///
    /// # Errors
    /// Missing symbols or package links, conflicting assignments or invalid drawing type.
    pub fn new_board_from_schematic(&self) -> Result<Self, EcadError> {
        let design = self.schematic().ok_or_else(|| bad("select a schematic"))?;
        let design = hierarchy::flatten(design)?;
        let design = design.as_ref();
        let mut result = Self::blank(DrawingKind::Board);
        let board = result
            .drawing_mut()
            .and_then(|d| d.child_mut("board"))
            .ok_or_else(|| bad("no board root"))?;
        let parts = place_parts(design, board)?;
        for tag in ["attributes", "classes", "variantdefs"] {
            if let (Some(src), Some(dst)) = (design.child(tag), board.child_mut(tag)) {
                *dst = src.clone();
            }
        }
        let nets = signals(design, &parts)?;
        if let Some(dst) = board.child_mut("signals") {
            *dst = nets;
        }
        Ok(result)
    }
}
