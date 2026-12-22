//! The default user-interface layout data: toolbars, tabs, panels, controls and menus as
//! id trees (ui-commands-file-io.md §2.2, §4, Appendix G).
//!
//! `data/ui-tree.txt` holds one section per layout file, opened by a line `@<module>/<file>`.
//! Each following line is one element: its indentation gives the nesting, then the element
//! name and its `Name="value"` attributes. Only ids and structural attributes are kept (no
//! display text): the application's own labels are its own.

/// One element of a layout tree.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Node {
    /// The element name (`Tab`, `Panel`, `Button`, ...).
    pub element: String,
    /// The attributes in file order.
    pub attrs: Vec<(String, String)>,
    /// The nested elements.
    pub children: Vec<Node>,
}

impl Node {
    /// The value of an attribute.
    #[must_use]
    pub fn attr(&self, name: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|(k, _)| k == name)
            .map(|(_, v)| v.as_str())
    }

    /// The `Id` attribute, or "".
    #[must_use]
    pub fn id(&self) -> &str {
        self.attr("Id").unwrap_or("")
    }

    /// The elements of this subtree (itself included) in document order.
    pub fn walk(&self) -> Vec<&Self> {
        let mut out = vec![self];
        for c in &self.children {
            out.extend(c.walk());
        }
        out
    }

    /// The first direct child named `element`.
    #[must_use]
    pub fn child(&self, element: &str) -> Option<&Self> {
        self.children.iter().find(|c| c.element == element)
    }
}

/// One layout file: its key (`module/file`) and its top-level elements.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LayoutFile {
    /// `FusionUI/TabToolbars` and the like.
    pub key: String,
    /// The top-level elements.
    pub roots: Vec<Node>,
}

impl LayoutFile {
    /// Every element of the file in document order.
    pub fn walk(&self) -> impl Iterator<Item = &Node> {
        self.roots.iter().flat_map(Node::walk)
    }
}

/// The bundled default layout.
pub const DEFAULT_LAYOUT: &str = include_str!("../data/ui-tree.txt");

fn parse_attrs(text: &str) -> Vec<(String, String)> {
    let mut out = Vec::new();
    let mut rest = text;
    while let Some(eq) = rest.find("=\"") {
        let name = rest[..eq].trim().to_owned();
        let after = &rest[eq + 2..];
        let Some(close) = after.find('"') else {
            break;
        };
        out.push((name, after[..close].to_owned()));
        rest = &after[close + 1..];
    }
    out
}

/// Parses layout text into its files.
#[must_use]
pub fn parse(text: &str) -> Vec<LayoutFile> {
    let mut files: Vec<LayoutFile> = Vec::new();
    // The open elements of the current file: (indentation, node).
    let mut stack: Vec<(usize, Node)> = Vec::new();
    fn close_to(stack: &mut Vec<(usize, Node)>, indent: usize, roots: &mut Vec<Node>) {
        while stack.last().is_some_and(|(i, _)| *i >= indent) {
            let (_, node) = stack.pop().unwrap_or_else(|| unreachable!());
            match stack.last_mut() {
                Some((_, parent)) => parent.children.push(node),
                None => roots.push(node),
            }
        }
    }
    for line in text.lines() {
        if let Some(key) = line.strip_prefix('@') {
            if let Some(f) = files.last_mut() {
                close_to(&mut stack, 0, &mut f.roots);
            }
            files.push(LayoutFile {
                key: key.trim().to_owned(),
                roots: Vec::new(),
            });
            continue;
        }
        let body = line.trim_start();
        if body.is_empty() {
            continue;
        }
        let Some(f) = files.last_mut() else {
            continue;
        };
        let indent = line.len() - body.len();
        close_to(&mut stack, indent, &mut f.roots);
        let (element, attrs) = match body.find(' ') {
            Some(at) => (&body[..at], parse_attrs(&body[at..])),
            None => (body, Vec::new()),
        };
        stack.push((
            indent,
            Node {
                element: element.to_owned(),
                attrs,
                children: Vec::new(),
            },
        ));
    }
    if let Some(f) = files.last_mut() {
        close_to(&mut stack, 0, &mut f.roots);
    }
    files
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nesting_follows_indentation() {
        let files = parse(
            "@A/x\n  Toolbar Id=\"QAT\" Style=\"s\"\n    Button Id=\"b1\"\n    DropDownButton Id=\"d\"\n      DropDownItem Id=\"i\"\n    Separator\n  Toolbar Id=\"Nav\"\n@B/y\nMenu Id=\"m\"\n",
        );
        assert_eq!(files.len(), 2);
        assert_eq!(files[0].key, "A/x");
        let qat = &files[0].roots[0];
        assert_eq!(qat.id(), "QAT");
        assert_eq!(qat.attr("Style"), Some("s"));
        assert_eq!(qat.children.len(), 3);
        assert_eq!(qat.children[1].children[0].id(), "i");
        assert_eq!(qat.children[2].element, "Separator");
        assert_eq!(qat.children[2].id(), "");
        assert_eq!(files[0].roots[1].id(), "Nav");
        assert_eq!(files[1].roots[0].id(), "m");
        assert_eq!(files[0].walk().count(), 6);
        assert!(qat.child("DropDownButton").is_some());
    }

    #[test]
    fn bundled_layout_has_the_design_workspace() {
        let files = parse(DEFAULT_LAYOUT);
        let ui = files
            .iter()
            .find(|f| f.key == "FusionUI/TabToolbars")
            .expect("FusionUI layout");
        let solid = ui
            .walk()
            .find(|n| n.element == "Tab" && n.id() == "SolidTab")
            .expect("SolidTab");
        assert_eq!(solid.attr("Environment"), Some("FusionSolidEnvironment"));
        assert!(
            solid
                .attr("Panels")
                .is_some_and(|p| p.starts_with("SolidCreatePanel;SolidModifyPanel;"))
        );
        let create = ui
            .walk()
            .find(|n| n.element == "Panel" && n.id() == "SketchCreatePanel")
            .expect("SketchCreatePanel");
        let promoted: Vec<&str> = create
            .child("Controls")
            .map(|c| c.children.iter().map(Node::id).collect())
            .unwrap_or_default();
        assert_eq!(
            promoted,
            [
                "DrawPolyline",
                "ShapeRectangleTwoPoint",
                "CircleCenterRadius",
                "DrawSpline",
                "MirrorSketchCommand",
                "SketchDimension"
            ]
        );
        assert!(files.iter().any(|f| f.key == "Commands/Toolbars"));
        assert!(files.iter().any(|f| f.key == "Base/MenuBar"));
    }
}
