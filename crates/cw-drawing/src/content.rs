//! What a sheet holds: views and annotations, each in creation order.

use crate::center_mark::CenterMark;
use crate::view::View;

/// The content of one sheet.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct SheetContent {
    /// Drawing views.
    pub(crate) views: Vec<View>,
    /// Center marks.
    pub(crate) center_marks: Vec<CenterMark>,
    /// Text blocks.
    pub(crate) texts: Vec<crate::text::Text>,
    /// Drawing sketches.
    pub(crate) sketches: Vec<crate::sketch::DrawingSketch>,
    /// Placed sketch symbols.
    pub(crate) symbol_instances: Vec<crate::sketch::SketchSymbolInstance>,
    /// Dimensions.
    #[serde(default)]
    pub(crate) dimensions: Vec<crate::dimension::Dimension>,
    /// Automatic dimensions the user deleted: auto-dimension never adds them again.
    #[serde(default)]
    pub(crate) deleted_automatic: Vec<crate::dimension::Dimension>,
    /// Tables.
    #[serde(default)]
    pub(crate) tables: Vec<crate::table::Table>,
    /// Drawing symbols.
    #[serde(default)]
    pub(crate) symbols: Vec<crate::symbol::DrawingSymbol>,
    /// Images.
    #[serde(default)]
    pub(crate) images: Vec<crate::image::SheetImage>,
}

impl SheetContent {
    /// The views.
    #[must_use]
    pub fn views(&self) -> &[View] {
        &self.views
    }

    /// The text blocks.
    #[must_use]
    pub fn texts(&self) -> &[crate::text::Text] {
        &self.texts
    }

    /// The dimensions.
    #[must_use]
    pub fn dimensions(&self) -> &[crate::dimension::Dimension] {
        &self.dimensions
    }

    /// The tables.
    #[must_use]
    pub fn tables(&self) -> &[crate::table::Table] {
        &self.tables
    }

    /// The drawing symbols.
    #[must_use]
    pub fn symbols(&self) -> &[crate::symbol::DrawingSymbol] {
        &self.symbols
    }

    /// The center marks.
    #[must_use]
    pub fn center_marks(&self) -> &[CenterMark] {
        &self.center_marks
    }
}

impl crate::drawing::Drawing {
    /// Gives a copied sheet's views and entities fresh ids, keeping references between them.
    pub(crate) fn renumber_content(&mut self, sheet: &mut crate::drawing::Sheet) {
        use crate::drawing::{EntityId, ViewId};
        use std::collections::HashMap;
        let mut views: HashMap<ViewId, ViewId> = HashMap::new();
        for v in &mut sheet.content.views {
            let new = ViewId(self.next());
            views.insert(v.id, new);
            v.id = new;
        }
        for v in &mut sheet.content.views {
            if let Some(p) = v.parent {
                v.parent = views.get(&p).copied().or(Some(p));
            }
        }
        let map_view = |id: ViewId| views.get(&id).copied().unwrap_or(id);
        for t in &mut sheet.content.texts {
            t.id = EntityId(self.next());
        }
        for i in &mut sheet.content.symbol_instances {
            i.id = EntityId(self.next());
        }
        for d in &mut sheet.content.dimensions {
            d.id = EntityId(self.next());
            d.remap_view(&map_view);
        }
        for d in &mut sheet.content.deleted_automatic {
            d.remap_view(&map_view);
        }
        for t in &mut sheet.content.tables {
            t.id = EntityId(self.next());
            t.remap_view(&map_view);
        }
        for x in &mut sheet.content.symbols {
            x.id = EntityId(self.next());
            x.remap_view(&map_view);
        }
        for m in &mut sheet.content.center_marks {
            m.id = EntityId(self.next());
            m.curve.view = map_view(m.curve.view);
        }
    }
}
