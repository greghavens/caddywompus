//! Project a module once per placement, resolving port connections in the parent scope.
use super::{EcadError, Element, Node, bad, find, required};
use crate::module::offset_part_name;
use std::{
    borrow::Cow,
    collections::{HashMap, HashSet},
};

fn sheets(scope: &Element) -> impl Iterator<Item = &Element> {
    scope
        .child("sheets")
        .into_iter()
        .flat_map(|s| s.children_named("sheet"))
}
fn instances(scope: &Element) -> impl Iterator<Item = &Element> {
    sheets(scope)
        .filter_map(|s| s.child("moduleinsts"))
        .flat_map(|s| s.children_named("moduleinst"))
}

#[derive(Default)]
struct Layout<'a> {
    path: Vec<(&'a str, i32)>,
    active: HashSet<&'a str>,
    parts: Element,
    nets: Element,
    refs: HashSet<String>,
}
impl<'a> Layout<'a> {
    fn qualify(&self, name: &str) -> String {
        self.path
            .iter()
            .rev()
            .fold(name.to_owned(), |name, (instance, offset)| {
                if *offset == 0 || name.contains(':') {
                    format!("{instance}:{name}")
                } else {
                    offset_part_name(&name, *offset)
                }
            })
    }
    fn collect(
        &mut self,
        design: &'a Element,
        scope: &'a Element,
        variant: Option<&str>,
        ports: &HashMap<&str, (String, String)>,
    ) -> Result<(), EcadError> {
        for item in scope
            .child("parts")
            .into_iter()
            .flat_map(|p| p.children_named("part"))
        {
            let name = self.qualify(required(item, "name")?);
            if !self.refs.insert(name.clone()) {
                return Err(bad(format!("duplicate component {name}")));
            }
            let mut part = item.clone();
            part.set_attr("name", name);
            if let Some(v) = variant.and_then(|key| {
                item.children_named("variant")
                    .find(|v| v.attr("name") == Some(key))
            }) {
                if let Some(value) = v.attr("value").filter(|s| !s.is_empty()) {
                    part.set_attr("value", value);
                }
                part.set_attr("populate", v.attr("populate").unwrap_or("yes"));
            }
            if !self.path.is_empty() {
                part.children
                    .retain(|v| !matches!(v,Node::Element(e) if e.name=="variant"));
            }
            self.parts.children.push(Node::Element(part));
        }
        let mut links = HashMap::<&str, HashMap<&str, (String, String)>>::new();
        for net in sheets(scope)
            .filter_map(|s| s.child("nets"))
            .flat_map(|n| n.children_named("net"))
        {
            let key = required(net, "name")?;
            let local = self.qualify(key);
            let (name, class) = ports
                .get(key)
                .map(|(n, c)| (n.as_str(), c.as_str()))
                .unwrap_or((&local, net.attr("class").unwrap_or("0")));
            let mut segment = Element::new("segment");
            for reference in net.children_named("segment").flat_map(Element::elements) {
                match reference.name.as_str() {
                    "pinref" => {
                        let mut pin = reference.clone();
                        pin.set_attr("part", self.qualify(required(reference, "part")?));
                        segment = segment.with_child(pin);
                    }
                    "portref" => {
                        let instance = required(reference, "moduleinst")?;
                        let port = required(reference, "port")?;
                        if let Some((prev, _)) = links
                            .entry(instance)
                            .or_default()
                            .insert(port, (name.to_owned(), class.to_owned()))
                        {
                            if prev != name {
                                return Err(bad(format!(
                                    "conflicting signals at {instance}:{port}"
                                )));
                            }
                        }
                    }
                    _ => {}
                }
            }
            self.nets.children.push(Node::Element(
                Element::new("net")
                    .with_attr("name", name)
                    .with_attr("class", class)
                    .with_child(segment),
            ));
        }
        let mut names = HashSet::new();
        for instance in instances(scope) {
            let name = required(instance, "name")?;
            let key = required(instance, "module")?;
            if !names.insert(name) {
                return Err(bad(format!("duplicate instance {name}")));
            }
            if !self.active.insert(key) {
                return Err(bad(format!("recursive module {key}")));
            }
            let definition = find(design, "modules", key)?;
            let offset = instance
                .attr("offset")
                .unwrap_or("0")
                .parse::<i32>()
                .map_err(|_| bad("invalid module offset"))?;
            if offset < 0 || offset % 100 != 0 || (offset > 0 && !self.path.is_empty()) {
                return Err(bad("invalid module offset"));
            }
            let connections = links.remove(name).unwrap_or_default();
            for port in connections.keys() {
                find(definition, "ports", port)?;
            }
            self.path.push((name, offset));
            self.collect(design, definition, instance.attr("variant"), &connections)?;
            self.path.pop();
            self.active.remove(key);
        }
        if let Some(name) = links.keys().next() {
            return Err(bad(format!("unknown module instance {name}")));
        }
        Ok(())
    }
}

pub(super) fn flatten(design: &Element) -> Result<Cow<'_, Element>, EcadError> {
    if instances(design).next().is_none() {
        return Ok(Cow::Borrowed(design));
    }
    let mut layout = Layout {
        parts: Element::new("parts"),
        nets: Element::new("nets"),
        ..Layout::default()
    };
    layout.collect(design, design, None, &HashMap::new())?;
    let mut flat = Element::new("schematic")
        .with_child(layout.parts)
        .with_child(
            Element::new("sheets").with_child(Element::new("sheet").with_child(layout.nets)),
        );
    for tag in ["libraries", "classes", "attributes", "variantdefs"] {
        if let Some(list) = design.child(tag) {
            flat = flat.with_child(list.clone());
        }
    }
    Ok(Cow::Owned(flat))
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::eagle::EagleFile;

    #[test]
    fn repeated_modules_project_pads_to_parent_and_local_nets() {
        let src = r#"<eagle><drawing><schematic>
<libraries><library name="io"><packages><package name="land"><pad name="1" x="0" y="0" drill="0.7"/></package></packages>
<devicesets><deviceset name="T"><devices><device name="" package="land"><connects><connect gate="G" pin="P" pad="1"/></connects></device></devices></deviceset></devicesets></library></libraries>
<modules><module name="AMP"><ports><port name="IN"/></ports><parts>
<part name="P1" library="io" deviceset="T" value="A"><variant name="fast" value="B" populate="no"/></part>
<part name="P2" library="io" deviceset="T"/></parts><sheets><sheet><nets>
<net name="IN"><segment><pinref part="P1" gate="G" pin="P"/></segment></net>
<net name="OUT"><segment><pinref part="P2" gate="G" pin="P"/></segment></net>
</nets></sheet></sheets></module></modules>
<sheets><sheet><moduleinsts><moduleinst name="A" module="AMP" variant="fast"/><moduleinst name="B" module="AMP" offset="100"/></moduleinsts>
<nets><net name="POWER" class="2"><segment><portref moduleinst="A" port="IN"/><portref moduleinst="B" port="IN"/></segment></net></nets>
</sheet></sheets></schematic></drawing></eagle>"#;
        let input = EagleFile::parse(src).unwrap();
        let out = input.new_board_from_schematic().unwrap();
        let board = out.board().unwrap();
        let a = find(board, "elements", "A:P1").unwrap();
        assert_eq!(a.attr("value"), Some("B"));
        assert_eq!(a.attr("populate"), Some("no"));
        assert_eq!(
            find(board, "elements", "P101").unwrap().attr("value"),
            Some("A")
        );
        let power = find(board, "signals", "POWER").unwrap();
        assert_eq!(power.attr("class"), Some("2"));
        assert_eq!(
            power
                .children_named("contactref")
                .map(|c| c.attr("element").unwrap())
                .collect::<Vec<_>>(),
            ["A:P1", "P101"]
        );
        for net in ["A:OUT", "OUT100"] {
            assert!(find(board, "signals", net).is_ok());
        }
        let cycle = src.replace(
            "<sheet><nets>",
            r#"<sheet><moduleinsts><moduleinst name="loop" module="AMP"/></moduleinsts><nets>"#,
        );
        assert!(
            EagleFile::parse(&cycle)
                .unwrap()
                .new_board_from_schematic()
                .is_err()
        );
    }
}
