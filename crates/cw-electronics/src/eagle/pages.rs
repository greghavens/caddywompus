//! File-backed board, sheet and library views.
use super::{
    DrawingKind, EagleFile,
    plot::{self, Plot, Point},
    xml::{Element, XmlDocument},
};
use crate::layers::{DocumentKind, Layers, palette_index};

/// A board, schematic sheet, module sheet, symbol or package in an open drawing.
#[derive(Debug, Clone, Copy)]
pub struct Page<'a> {
    /// The selected sheet or geometry container.
    pub element: &'a Element,
    drawing: &'a Element,
    scope: &'a Element,
}

impl Page<'_> {
    /// Resolve package and gate placements into millimetre geometry in sheet space.
    #[must_use]
    pub fn geometry(&self) -> Plot {
        plot::flatten(self.drawing, self.scope, self.element)
    }
    /// Extents of a plot, accounting for stroke width and rotated text.
    #[must_use]
    pub fn bounds(plot: &Plot) -> (Point, Point) {
        super::pdf::bounds(plot)
    }
}

impl EagleFile {
    /// Create a local document with the corresponding standard layers and grid.
    #[must_use]
    pub fn blank(kind: DrawingKind) -> Self {
        let domain = match kind {
            DrawingKind::Board => DocumentKind::Board,
            DrawingKind::Schematic => DocumentKind::Schematic,
            DrawingKind::Library => DocumentKind::Library,
        };
        let mut list = Element::new("layers");
        for layer in Layers::new(domain).iter() {
            let binary = |b| if b { "yes" } else { "no" };
            list = list.with_child(
                Element::new("layer")
                    .with_attr("number", layer.number().to_string())
                    .with_attr("name", layer.name())
                    .with_attr("color", palette_index(layer.number()).to_string())
                    .with_attr("fill", layer.fill().value().to_string())
                    .with_attr("visible", binary(layer.visible()))
                    .with_attr("active", "yes"),
            );
        }
        let sections = |tag: &str, names: &[&str]| {
            names.iter().fold(Element::new(tag), |doc, &part| {
                doc.with_child(Element::new(part))
            })
        };
        let mut blank = match kind {
            DrawingKind::Board => sections(
                "board",
                &[
                    "plain",
                    "libraries",
                    "attributes",
                    "variantdefs",
                    "classes",
                    "designrules",
                    "autorouter",
                    "elements",
                    "signals",
                ],
            ),
            DrawingKind::Library => sections("library", &["packages", "symbols", "devicesets"]),
            DrawingKind::Schematic => sections(
                "schematic",
                &["libraries", "attributes", "variantdefs", "classes", "parts"],
            )
            .with_child(
                Element::new("sheets")
                    .with_child(sections("sheet", &["plain", "instances", "busses", "nets"])),
            ),
        };
        if let Some(classes) = blank.child_mut("classes") {
            *classes = Element::new("classes").with_child(
                Element::new("class")
                    .with_attr("number", "0")
                    .with_attr("name", "default")
                    .with_attr("width", "0")
                    .with_attr("drill", "0"),
            );
        }
        if let Some(rules) = blank.child_mut("designrules") {
            *rules = Element::new("designrules")
                .with_attr("name", "default")
                .with_child(
                    Element::new("param")
                        .with_attr("name", "layerSetup")
                        .with_attr("value", "(1*16)"),
                );
        }
        let grid = Element::new("grid")
            .with_attr(
                "distance",
                if kind == DrawingKind::Board {
                    "0.5"
                } else {
                    "2.54"
                },
            )
            .with_attr("unitdist", "mm")
            .with_attr("unit", "mm")
            .with_attr("style", "lines")
            .with_attr("multiple", "1")
            .with_attr("display", "yes");
        let drawing = Element::new("drawing")
            .with_child(grid)
            .with_child(list)
            .with_child(blank);
        Self {
            doc: XmlDocument::new(
                Element::new("eagle")
                    .with_attr("version", "9.6.2")
                    .with_child(drawing),
            ),
        }
    }

    /// The editor and print order, starting with the outer schematic, followed by its modules.
    #[must_use]
    pub fn pages(&self) -> Vec<Page<'_>> {
        if let Some(board) = self.board() {
            return vec![Page {
                drawing: board,
                scope: board,
                element: board,
            }];
        }
        if let Some(root) = self.schematic() {
            let mut pages = Vec::new();
            for scope in std::iter::once(root).chain(
                root.child("modules")
                    .into_iter()
                    .flat_map(Element::elements),
            ) {
                if let Some(sheets) = scope.child("sheets") {
                    for element in sheets.children_named("sheet") {
                        pages.push(Page {
                            drawing: root,
                            scope,
                            element,
                        });
                    }
                }
            }
            return pages;
        }
        let mut pages = Vec::new();
        if let Some(root) = self.library() {
            for folder in ["packages", "symbols"] {
                if let Some(items) = root.child(folder) {
                    for element in items.elements() {
                        pages.push(Page {
                            drawing: root,
                            scope: root,
                            element,
                        });
                    }
                }
            }
        }
        pages
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn blank_archives_have_standard_layers_and_the_right_edit_target() {
        for kind in [
            DrawingKind::Schematic,
            DrawingKind::Board,
            DrawingKind::Library,
        ] {
            let doc = EagleFile::blank(kind);
            let back = EagleFile::parse(&doc.to_text(super::super::REFERENCE_EOL)).unwrap();
            assert_eq!(back.kind(), Some(kind));
            assert!(!back.layers().is_empty());
            if kind != DrawingKind::Library {
                assert_eq!(back.pages().len(), 1);
                assert!(back.pages()[0].geometry().is_empty());
            }
        }
    }
    #[test]
    fn sheet_order_matches_the_pdf_filter_including_modules() {
        let file=EagleFile::parse(r#"<eagle><drawing><schematic><modules><module name="Head"><sheets><sheet><plain><circle x="12" y="6" radius="2" width="0" layer="94"/></plain></sheet></sheets></module></modules><sheets><sheet/><sheet/></sheets></schematic></drawing></eagle>"#).unwrap();
        let pages = file.pages();
        assert_eq!(pages.len(), 3);
        let geometry = pages[2].geometry();
        assert_eq!(Page::bounds(&geometry), ((10., 4.), (14., 8.)));
    }
}
