//! Forward annotation against a placed board. All checks run on a copy.
use super::{
    EagleFile, EcadError, Element, Node, bad, find, mm_text_to_units, required, units_to_mm_text,
};
use std::collections::{BTreeSet, HashMap, HashSet};

fn section<'a>(root: &'a mut Element, tag: &str) -> &'a mut Element {
    if root.child(tag).is_none() {
        root.children.push(Node::Element(Element::new(tag)));
    }
    root.child_mut(tag).expect("present section")
}
fn named<'a>(root: &'a mut Element, tag: &str, name: &str) -> Option<&'a mut Element> {
    root.child_mut(tag)?
        .elements_mut()
        .find(|e| e.attr("name") == Some(name))
}
fn library(board: &mut Element, design: &Element) -> Result<(), EcadError> {
    for source in section_ref(design, "libraries") {
        let key = required(source, "name")?;
        let Some(existing) = named(board, "libraries", key) else {
            section(board, "libraries")
                .children
                .push(Node::Element(source.clone()));
            continue;
        };
        for tag in ["packages", "packages3d"] {
            for body in section_ref(source, tag) {
                let package = required(body, "name")?;
                if find(existing, tag, package).is_err() {
                    section(existing, tag)
                        .children
                        .push(Node::Element(body.clone()));
                }
            }
        }
    }
    Ok(())
}
fn section_ref<'a>(parent: &'a Element, tag: &str) -> impl Iterator<Item = &'a Element> {
    parent.child(tag).into_iter().flat_map(Element::elements)
}
fn coord(value: f64) -> Result<String, EcadError> {
    mm_text_to_units(&value.to_string())
        .map(units_to_mm_text)
        .ok_or_else(|| bad("position outside the board coordinate range"))
}
fn parts(board: &mut Element, design: &Element, shift: f64) -> Result<(), EcadError> {
    let mut seen = HashSet::new();
    for part in section_ref(design, "elements") {
        let key = required(part, "name")?;
        let lib = required(part, "library")?;
        let package = required(part, "package")?;
        if !seen.insert(key) {
            return Err(bad(format!("duplicate component {key}")));
        }
        let old = if let Some(old) = named(board, "elements", key) {
            old
        } else {
            let mut added = part.clone();
            let x = required(part, "x")?
                .parse::<f64>()
                .map_err(|_| bad("invalid component position"))?;
            added.set_attr("x", coord(x + shift)?);
            section(board, "elements")
                .children
                .push(Node::Element(added));
            continue;
        };
        if old.attr("library") != Some(lib) || old.attr("package") != Some(package) {
            return Err(bad(format!("resolve footprint change for {key}")));
        }
        old.set_attr("value", part.attr("value").unwrap_or_default());
        if let Some(v) = part.attr("populate") {
            old.set_attr("populate", v);
        }
        for variant in part.children_named("variant") {
            let name = required(variant, "name")?;
            if let Some(v) = old
                .elements_mut()
                .find(|v| v.name == "variant" && v.attr("name") == Some(name))
            {
                *v = variant.clone();
            } else {
                old.children.push(Node::Element(variant.clone()));
            }
        }
    }
    for part in section_ref(board, "elements") {
        let key = required(part, "name")?;
        if !seen.contains(key) {
            return Err(bad(format!("component {key} is absent from the schematic")));
        }
    }
    Ok(())
}
fn contacts(signal: &Element) -> Result<BTreeSet<(&str, &str)>, EcadError> {
    signal
        .children_named("contactref")
        .map(|p| Ok((required(p, "element")?, required(p, "pad")?)))
        .collect()
}
fn signals(board: &mut Element, design: &Element) -> Result<(), EcadError> {
    let mut pending = HashMap::new();
    for signal in section_ref(design, "signals") {
        pending.insert(required(signal, "name")?, signal);
        for (name, pad) in contacts(signal)? {
            let part = find(board, "elements", name)?;
            let library = find(board, "libraries", required(part, "library")?)?;
            let body = find(library, "packages", required(part, "package")?)?;
            if !body
                .elements()
                .any(|p| matches!(p.name.as_str(), "pad" | "smd") && p.attr("name") == Some(pad))
            {
                return Err(bad(format!("missing board contact {name}.{pad}")));
            }
        }
    }
    let used = section_ref(board, "signals")
        .filter_map(|n| n.attr("name").map(str::to_owned))
        .collect::<HashSet<_>>();
    let list = section(board, "signals");
    for old in list.elements_mut().filter(|n| n.name == "signal") {
        let name = required(old, "name")?;
        let previous = contacts(old)?;
        let replacement = pending.remove(name).or_else(|| {
            if previous.is_empty() {
                return None;
            }
            let key = pending
                .iter()
                .filter(|(k, _)| !used.contains(**k))
                .find(|(_, net)| contacts(net).is_ok_and(|c| c == previous))
                .map(|(&k, _)| k)?;
            pending.remove(key)
        });
        let routed = old.elements().any(|n| n.name != "contactref");
        let Some(net) = replacement else {
            if previous.is_empty() {
                continue;
            }
            if routed {
                return Err(bad(format!("remove routing before deleting signal {name}")));
            }
            old.children.clear();
            continue;
        };
        let next = contacts(net)?;
        if routed && !previous.is_subset(&next) {
            return Err(bad(format!(
                "remove routing before detaching pads from {name}"
            )));
        }
        let changed = previous != next;
        old.set_attr("name", required(net, "name")?);
        old.set_attr("class", net.attr("class").unwrap_or("0"));
        if changed {
            old.children
                .retain(|n| !matches!(n,Node::Element(e) if e.name=="contactref"));
            let pins = net.children_named("contactref").cloned().map(Node::Element);
            old.children.splice(0..0, pins);
        }
    }
    list.children
        .retain(|n| !matches!(n,Node::Element(e) if e.name=="signal" && e.children.is_empty()));
    for signal in section_ref(design, "signals") {
        if pending.contains_key(required(signal, "name")?) {
            list.children.push(Node::Element(signal.clone()));
        }
    }
    Ok(())
}

impl EagleFile {
    /// Return an updated layout with existing component positions, copper and board rules.
    /// Newly added parts start to the right of the current extents.
    ///
    /// # Errors
    /// Invalid input or a change requiring removal of existing board geometry.
    pub fn updated_from_schematic(&self, schematic: &Self) -> Result<Self, EcadError> {
        let projected = schematic.new_board_from_schematic()?;
        let source = projected.board().ok_or_else(|| bad("missing board"))?;
        let page = self
            .pages()
            .into_iter()
            .next()
            .filter(|p| p.element.name == "board")
            .ok_or_else(|| bad("choose a board"))?;
        let shift = super::super::Page::bounds(&page.geometry()).1.0.max(0.);
        let mut output = self.clone();
        let board = output
            .drawing_mut()
            .and_then(|d| d.child_mut("board"))
            .ok_or_else(|| bad("choose a board"))?;
        for tag in ["classes", "variantdefs"] {
            let field = if tag == "classes" { "number" } else { "name" };
            for item in section_ref(source, tag) {
                let key = required(item, field)?;
                let list = section(board, tag);
                if !list.elements().any(|v| v.attr(field) == Some(key)) {
                    list.children.push(Node::Element(item.clone()));
                }
            }
        }
        library(board, source)?;
        parts(board, source, shift)?;
        signals(board, source)?;
        Ok(output)
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn forward_annotation_keeps_placement_and_copper_and_rejects_disconnected_routes() {
        let text = r#"<eagle><drawing><schematic>
<libraries><library name="L"><packages><package name="P"><pad name="1" x="0" y="0" drill="1"/></package></packages>
<devicesets><deviceset name="T"><devices><device name="" package="P"><connects><connect gate="G" pin="X" pad="1"/></connects></device></devices></deviceset></devicesets></library></libraries>
<parts><part name="R1" library="L" deviceset="T" value="10"/></parts>
<sheets><sheet><nets><net name="A"><segment><pinref part="R1" gate="G" pin="X"/></segment></net></nets></sheet></sheets></schematic></drawing></eagle>"#;
        let schematic = EagleFile::parse(text).unwrap();
        let mut layout = schematic.new_board_from_schematic().unwrap();
        let board = layout.drawing_mut().unwrap().child_mut("board").unwrap();
        let r = named(board, "elements", "R1").unwrap();
        r.set_attr("x", "152");
        r.set_attr("rot", "MR90");
        let track = Element::new("wire")
            .with_attr("x1", "152")
            .with_attr("y1", "5")
            .with_attr("x2", "158")
            .with_attr("y2", "5")
            .with_attr("layer", "16")
            .with_attr("width", "0.2");
        named(board, "signals", "A")
            .unwrap()
            .children
            .push(Node::Element(track.clone()));
        let edited = text
            .replace("value=\"10\"", "value=\"20\"")
            .replace("name=\"A\"", "name=\"CLOCK\"")
            .replace(
                "</parts>",
                r#"<part name="C1" library="L" deviceset="T"/></parts>"#,
            );
        let next = EagleFile::parse(&edited).unwrap();
        let forwarded = layout.updated_from_schematic(&next).unwrap();
        let b = forwarded.board().unwrap();
        let r = find(b, "elements", "R1").unwrap();
        assert_eq!(r.attr("x"), Some("152"));
        assert_eq!(r.attr("rot"), Some("MR90"));
        assert_eq!(r.attr("value"), Some("20"));
        assert!(
            find(b, "elements", "C1")
                .unwrap()
                .attr("x")
                .unwrap()
                .parse::<f64>()
                .unwrap()
                > 158.
        );
        assert_eq!(
            find(b, "signals", "CLOCK").unwrap().child("wire"),
            Some(&track)
        );
        assert_eq!(forwarded.updated_from_schematic(&next).unwrap(), forwarded);
        let moved = EagleFile::parse(&edited.replace("part=\"R1\"", "part=\"C1\"")).unwrap();
        assert!(forwarded.updated_from_schematic(&moved).is_err());
        assert!(find(layout.board().unwrap(), "elements", "C1").is_err());
    }
}
