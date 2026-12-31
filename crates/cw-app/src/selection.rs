//! Entities, selections and selection filters (core-app-ui.md §6.7).
//!
//! An [`EntityRef`] names one pickable thing of a design by the selection categories it
//! belongs to (its own category first, then the broader ones it implies: a planar face is
//! also a face, a solid body is also a body) and a stable id. A [`Selection`] is an entity
//! with the model point it was picked at. A [`Selections`] set is the ordered, duplicate
//! free list of what is selected.
//!
//! The 54 filter names are the ones `addSelectionFilter` and `selectEntity` accept; any
//! other name is refused with code 3.

use cw_design::OccurrencePath;

use crate::error::{AppError, AppResult, api};

/// The selection filter names, in the reference's declaration order.
pub const SELECTION_FILTERS: [&str; 54] = [
    "Bodies",
    "SolidBodies",
    "SurfaceBodies",
    "MeshBodies",
    "Faces",
    "SolidFaces",
    "SurfaceFaces",
    "PlanarFaces",
    "CylindricalFaces",
    "ConicalFaces",
    "SphericalFaces",
    "ToroidalFaces",
    "SplineFaces",
    "Edges",
    "LinearEdges",
    "CircularEdges",
    "EllipticalEdges",
    "TangentEdges",
    "NonTangentEdges",
    "Vertices",
    "RootComponents",
    "Occurrences",
    "Sketches",
    "SketchCurves",
    "SketchLines",
    "SketchCircles",
    "SketchPoints",
    "Texts",
    "ConstructionPoints",
    "ConstructionLines",
    "ConstructionPlanes",
    "Features",
    "Canvases",
    "Decals",
    "JointOrigins",
    "Joints",
    "SketchConstraints",
    "Profiles",
    "CustomGraphics",
    "FaceGroups",
    "VolumetricModel",
    "OperationBase",
    "Setup",
    "Operation",
    "NCProgram",
    "CAMFolder",
    "UserCoordinateSystems",
    "Dimensions",
    "PMI",
    "TSplineBodies",
    "TSplineEdges",
    "TSplineFaces",
    "TSplineVertices",
    "MeshFaces",
];

/// Whether `name` is one of the selection filter names (exact, case-sensitive).
#[must_use]
pub fn is_selection_filter(name: &str) -> bool {
    SELECTION_FILTERS.contains(&name)
}

/// The broader categories a category implies.
fn implied(category: &str) -> &'static [&'static str] {
    match category {
        "SolidBodies" | "SurfaceBodies" => &["Bodies"],
        "PlanarFaces" | "CylindricalFaces" | "ConicalFaces" | "SphericalFaces"
        | "ToroidalFaces" | "SplineFaces" | "SolidFaces" | "SurfaceFaces" => &["Faces"],
        "LinearEdges" | "CircularEdges" | "EllipticalEdges" | "TangentEdges"
        | "NonTangentEdges" => &["Edges"],
        "SketchLines" | "SketchCircles" => &["SketchCurves"],
        "Setup" | "Operation" | "NCProgram" | "CAMFolder" => &["OperationBase"],
        _ => &[],
    }
}

/// One pickable entity: its categories (most specific first) and a stable id.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct EntityRef {
    categories: Vec<String>,
    id: String,
}

impl EntityRef {
    /// An entity of `category` (one of the filter names) with `id`; the broader categories
    /// it implies are added.
    #[must_use]
    pub fn new(category: &str, id: impl Into<String>) -> Self {
        let mut categories = vec![category.to_owned()];
        for c in implied(category) {
            categories.push((*c).to_owned());
        }
        Self {
            categories,
            id: id.into(),
        }
    }

    /// Adds a further category (for example `SolidFaces` on a planar face of a solid).
    #[must_use]
    pub fn with_category(mut self, category: &str) -> Self {
        if !self.categories.iter().any(|c| c == category) {
            self.categories.push(category.to_owned());
            for c in implied(category) {
                if !self.categories.iter().any(|k| k == c) {
                    self.categories.push((*c).to_owned());
                }
            }
        }
        self
    }

    /// The most specific category.
    #[must_use]
    pub fn category(&self) -> &str {
        &self.categories[0]
    }

    /// Every category, most specific first.
    #[must_use]
    pub fn categories(&self) -> &[String] {
        &self.categories
    }

    /// The id.
    #[must_use]
    pub fn id(&self) -> &str {
        &self.id
    }

    /// Whether the entity passes the filter `name`.
    #[must_use]
    pub fn matches_filter(&self, name: &str) -> bool {
        self.categories.iter().any(|c| c == name)
    }
}

/// An entity with the model point it was picked at (cm).
#[derive(Clone, Debug, PartialEq)]
pub struct Selection {
    /// The entity.
    pub entity: EntityRef,
    /// The pick point, when the pick came from the canvas.
    pub point: Option<[f64; 3]>,
}

impl Selection {
    /// A selection of `entity` picked at `point`.
    #[must_use]
    pub const fn new(entity: EntityRef, point: Option<[f64; 3]>) -> Self {
        Self { entity, point }
    }
}

/// The active selection: an ordered list without duplicate entities.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Selections {
    items: Vec<Selection>,
    /// The occurrences whose browser rows an entity was picked in, by the entity's id: a
    /// body of a component that is placed twice has a row under each.
    rows: Vec<(String, OccurrencePath)>,
}

impl Selections {
    /// An empty set.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            items: Vec::new(),
            rows: Vec::new(),
        }
    }

    /// The number of selected entities.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// The selection at `index`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&Selection> {
        self.items.get(index)
    }

    /// The selections in order.
    pub fn iter(&self) -> impl Iterator<Item = &Selection> {
        self.items.iter()
    }

    /// Whether `entity` is selected.
    #[must_use]
    pub fn contains(&self, entity: &EntityRef) -> bool {
        self.items.iter().any(|s| &s.entity == entity)
    }

    /// The occurrences whose rows `entity` was picked in; none when it was picked elsewhere.
    pub fn rows_of<'a>(
        &'a self,
        entity: &'a EntityRef,
    ) -> impl Iterator<Item = &'a OccurrencePath> {
        self.rows
            .iter()
            .filter(|(id, _)| id == entity.id())
            .map(|(_, path)| path)
    }

    /// A click on the row of `selection` under an occurrence. Alone it replaces the set;
    /// `adding` it adds the row, or takes it out when it is in, and the entity is selected
    /// while any of its rows is.
    pub fn click_row(&mut self, selection: Selection, occurrence: OccurrencePath, adding: bool) {
        let row = (selection.entity.id().to_owned(), occurrence);
        if !adding {
            self.replace(selection);
            self.rows.push(row);
            return;
        }
        if let Some(k) = self.rows.iter().position(|r| *r == row) {
            self.rows.remove(k);
            if !self.rows.iter().any(|(id, _)| *id == row.0) {
                self.remove(&selection.entity);
            }
            return;
        }
        let elsewhere =
            self.contains(&selection.entity) && self.rows_of(&selection.entity).next().is_none();
        if elsewhere {
            // Picked in the view: the click takes it out, as on any selected row.
            self.remove(&selection.entity);
            return;
        }
        self.add(selection);
        self.rows.push(row);
    }

    /// Forgets the rows of entities no longer selected.
    fn drop_rows(&mut self) {
        let items = &self.items;
        self.rows
            .retain(|(id, _)| items.iter().any(|s| s.entity.id() == id));
    }

    /// Adds an entity at the end; an entity already selected stays where it is. Returns
    /// whether the set changed.
    pub fn add(&mut self, selection: Selection) -> bool {
        if self.contains(&selection.entity) {
            return false;
        }
        self.items.push(selection);
        true
    }

    /// Removes an entity; returns whether it was selected.
    pub fn remove(&mut self, entity: &EntityRef) -> bool {
        let before = self.items.len();
        self.items.retain(|s| &s.entity != entity);
        self.drop_rows();
        self.items.len() != before
    }

    /// Adds an entity that is not selected and removes one that is; returns true when the
    /// entity ends selected.
    pub fn toggle(&mut self, selection: Selection) -> bool {
        if self.remove(&selection.entity) {
            false
        } else {
            self.items.push(selection);
            true
        }
    }

    /// Replaces the whole set with one entity.
    pub fn replace(&mut self, selection: Selection) {
        self.items.clear();
        self.rows.clear();
        self.items.push(selection);
    }

    /// Removes every entity; returns whether anything was selected.
    pub fn clear(&mut self) -> bool {
        let any = !self.items.is_empty();
        self.items.clear();
        self.rows.clear();
        any
    }

    /// Removes the entities `keep` rejects (used when entities are deleted).
    pub fn retain(&mut self, mut keep: impl FnMut(&EntityRef) -> bool) {
        self.items.retain(|s| keep(&s.entity));
        self.drop_rows();
    }

    /// `Selections.add` of the API: adds an entity that passes `filters` (empty: any).
    ///
    /// # Errors
    /// Code 3 when the entity fails every filter.
    pub fn add_filtered(&mut self, selection: Selection, filters: &[String]) -> AppResult<bool> {
        api(|| {
            if !filters.is_empty() && !filters.iter().any(|f| selection.entity.matches_filter(f)) {
                return Err(AppError::bad_call("the entity does not pass the filter"));
            }
            self.add(selection);
            Ok(true)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn filter_names() {
        assert_eq!(SELECTION_FILTERS.len(), 54);
        assert!(is_selection_filter("PMI"));
        assert!(is_selection_filter("UserCoordinateSystems"));
        for bad in [
            "InvalidFilter",
            "BRepBodies",
            "All",
            "Meshes",
            "SketchArcs",
            "solidbodies",
        ] {
            assert!(!is_selection_filter(bad), "{bad}");
        }
        let mut sorted = SELECTION_FILTERS.to_vec();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), 54);
    }

    #[test]
    fn categories_imply_broader_ones() {
        let f = EntityRef::new("PlanarFaces", "f").with_category("SolidFaces");
        assert!(f.matches_filter("Faces"));
        assert!(f.matches_filter("SolidFaces"));
        assert!(!f.matches_filter("SurfaceFaces"));
        assert_eq!(f.category(), "PlanarFaces");
        let b = EntityRef::new("SolidBodies", "b");
        assert!(b.matches_filter("Bodies"));
        assert!(!EntityRef::new("MeshBodies", "m").matches_filter("Bodies"));
        assert!(EntityRef::new("SketchLines", "l").matches_filter("SketchCurves"));
        assert_eq!(b.id(), "b");
        assert_eq!(b.categories().len(), 2);
    }

    #[test]
    fn a_body_is_selected_while_a_row_of_it_is() {
        let mut d = cw_design::Design::new_parametric();
        let root = d.root_component_key();
        let mut at = || {
            OccurrencePath::from(
                d.add_new_component(root, cw_math::Matrix4::IDENTITY.as_array())
                    .unwrap(),
            )
        };
        let (first, second) = (at(), at());
        let body = Selection::new(EntityRef::new("SolidBodies", "b"), None);
        let mut s = Selections::new();
        let rows = |s: &Selections| s.rows_of(&body.entity).cloned().collect::<Vec<_>>();
        s.click_row(body.clone(), first.clone(), false);
        s.click_row(body.clone(), second.clone(), true);
        assert_eq!(
            (s.count(), rows(&s)),
            (1, vec![first.clone(), second.clone()])
        );
        s.click_row(body.clone(), first, true);
        assert_eq!((s.count(), rows(&s)), (1, vec![second.clone()]));
        s.click_row(body.clone(), second.clone(), true);
        assert_eq!((s.count(), rows(&s)), (0, vec![]));
        // Picked in the view it has no row, and nothing is left of rows once it goes.
        s.click_row(body.clone(), second, false);
        s.replace(body.clone());
        assert!(rows(&s).is_empty());
    }

    #[test]
    fn set_operations() {
        let a = Selection::new(EntityRef::new("Edges", "a"), None);
        let b = Selection::new(EntityRef::new("Edges", "b"), Some([1.0, 2.0, 3.0]));
        let mut s = Selections::new();
        assert!(s.add(a.clone()));
        assert!(!s.add(a.clone()));
        assert!(s.add(b.clone()));
        assert_eq!(s.count(), 2);
        assert!(!s.toggle(a.clone()));
        assert_eq!(s.item(0), Some(&b));
        assert!(s.toggle(a.clone()));
        assert_eq!(s.item(1), Some(&a));
        s.replace(b.clone());
        assert_eq!(s.count(), 1);
        assert!(s.remove(&b.entity));
        assert!(!s.remove(&b.entity));
        assert!(!s.clear());
        let filters = vec!["Faces".to_owned()];
        assert!(s.add_filtered(a.clone(), &filters).is_err());
        assert_eq!(crate::error::last_error().0, 3);
        assert!(s.add_filtered(a.clone(), &[]).unwrap());
        s.add(b.clone());
        s.retain(|e| e.id() != "a");
        assert_eq!(s.iter().count(), 1);
        assert!(s.contains(&b.entity));
    }
}
