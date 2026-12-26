//! The first text format of tracking recipes, which older documents still carry.
//!
//! An old recipe starts with a one-letter kind word: `F` (face), `E` (edge), `V` (vertex)
//! or `B` (body). Each kind holds its own naming information directly, and edges and
//! vertices nest the old recipes of their neighbours. Old recipes are only ever read:
//! [`restore_from_string_v0`] reads one and turns it into a current [`Recipe`], gathering
//! every naming entry into the recipe's two lists (an entry equal to one already listed
//! reuses its index) and pointing the new data at them.
//!
//! The version word decides what is present. Naming entries saved at versions 3 to 7
//! are read as version 2; the second naming entry is present above version 4; a vertex
//! has its parameter-direction orders above version 2 and its edges from version 4.

use std::collections::BTreeMap;

use crate::asm_interface::TextIn;
use crate::recipe::Recipe;
use crate::recipe_data::{
    BodyRecipeData, EdgeRecipeData, FaceRecipeData, IRECIPE_LATEST_VERSION, RecipeData,
    UvOrderData, VertexRecipeData,
};
use crate::restore_context::RestoreContext;
use crate::tag_info::TagInfo;
use crate::tags::TagError;

/// The version naming entries are read at for an old recipe saved at `version`.
fn tag_version(version: i32) -> i32 {
    if (version as u32).wrapping_sub(3) < 5 {
        2
    } else {
        version
    }
}

/// Reads the kind word and the version word.
fn read_head(t: &mut TextIn<'_>) -> i32 {
    let _ = t.token();
    let mut version = 0i32;
    t.read_i32(&mut version);
    version
}

fn read_count(t: &mut TextIn<'_>) -> i32 {
    let mut n = 0i32;
    t.read_i32(&mut n);
    n
}

/// Adds `info` to `list` and gives its index: -1 for no entries, the index of the first
/// equal one already listed, or else the index it is appended at.
fn add_tag(info: &TagInfo, list: &mut Vec<TagInfo>) -> i32 {
    if info.is_empty() {
        return -1;
    }
    if let Some(i) = list.iter().position(|l| l == info) {
        return i as i32;
    }
    list.push(info.clone());
    list.len() as i32 - 1
}

/// The naming lists a conversion fills.
#[derive(Default)]
struct Lists {
    tags: Vec<TagInfo>,
    lwd_tags: Vec<TagInfo>,
}

macro_rules! two_tag_recipe {
    ($(#[$doc:meta])* $name:ident, $kind:literal) => {
        $(#[$doc])*
        #[derive(Clone, Debug, Default, PartialEq)]
        pub struct $name {
            /// The entity's naming information.
            pub tags: TagInfo,
            /// The second naming information (present above version 4).
            pub lwd_tags: TagInfo,
        }

        impl $name {
            /// The type name.
            pub fn name(&self) -> &'static str {
                $kind
            }

            /// Reads the old text form.
            pub fn restore_from_string(
                &mut self,
                t: &mut TextIn<'_>,
                ctx: &mut RestoreContext,
            ) -> Result<(), TagError> {
                let version = read_head(t);
                let tv = tag_version(version);
                self.tags.restore_from_string(t, tv, ctx)?;
                if version > 4 {
                    self.lwd_tags.restore_from_string(t, tv, ctx)?;
                }
                Ok(())
            }
        }
    };
}

two_tag_recipe!(
    /// The old recipe of a face.
    FaceRecipe,
    "face_recipe"
);
two_tag_recipe!(
    /// The old recipe of a body.
    BodyRecipe,
    "body_recipe"
);

impl FaceRecipe {
    /// The face data of a neighbour: its own entry is listed, and so is its second entry,
    /// but the data does not point at the second one.
    fn convert_nested(&self, lists: &mut Lists) -> FaceRecipeData {
        let own = add_tag(&self.tags, &mut lists.tags);
        add_tag(&self.lwd_tags, &mut lists.lwd_tags);
        FaceRecipeData::new(own, -1)
    }
}

/// The old recipe of an edge, with the old recipes of its faces and vertices.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EdgeRecipe {
    /// The edge's naming information.
    pub tags: TagInfo,
    /// The second naming information (present above version 4).
    pub lwd_tags: TagInfo,
    /// The faces next to the edge.
    pub faces: Vec<FaceRecipe>,
    /// The edge's vertices.
    pub vertices: Vec<VertexRecipe>,
}

impl EdgeRecipe {
    /// The type name.
    pub fn name(&self) -> &'static str {
        "edge_recipe"
    }

    /// Reads the old text form: the naming information, the faces, the vertices, then
    /// the second naming information.
    pub fn restore_from_string(
        &mut self,
        t: &mut TextIn<'_>,
        ctx: &mut RestoreContext,
    ) -> Result<(), TagError> {
        let version = read_head(t);
        let tv = tag_version(version);
        self.tags.restore_from_string(t, tv, ctx)?;
        for _ in 0..read_count(t) {
            let mut f = FaceRecipe::default();
            f.restore_from_string(t, ctx)?;
            self.faces.push(f);
        }
        for _ in 0..read_count(t) {
            let mut v = VertexRecipe::default();
            v.restore_from_string(t, ctx)?;
            self.vertices.push(v);
        }
        if version > 4 {
            self.lwd_tags.restore_from_string(t, tv, ctx)?;
        }
        Ok(())
    }

    fn convert_nested(&self, lists: &mut Lists) -> EdgeRecipeData {
        let own = add_tag(&self.tags, &mut lists.tags);
        let lwd = add_tag(&self.lwd_tags, &mut lists.lwd_tags);
        let faces = self.faces.iter().map(|f| f.convert_nested(lists)).collect();
        let vertices = self
            .vertices
            .iter()
            .map(|v| v.convert_nested(lists))
            .collect();
        EdgeRecipeData::new(own, lwd, -1, faces, vertices)
    }
}

/// The old recipe of a vertex, with the old recipes of its faces and edges.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VertexRecipe {
    /// The vertex's naming information.
    pub tags: TagInfo,
    /// The faces at the vertex.
    pub faces: Vec<FaceRecipe>,
    /// The parameter-direction orders by face index (present above version 2); reading
    /// keeps the last value for an index.
    pub uv_orders: BTreeMap<i32, UvOrderData>,
    /// The edges (present from version 4).
    pub edges: Vec<EdgeRecipe>,
}

impl VertexRecipe {
    /// The type name.
    pub fn name(&self) -> &'static str {
        "vertex_recipe"
    }

    /// Reads the old text form.
    pub fn restore_from_string(
        &mut self,
        t: &mut TextIn<'_>,
        ctx: &mut RestoreContext,
    ) -> Result<(), TagError> {
        let version = read_head(t);
        self.tags
            .restore_from_string(t, tag_version(version), ctx)?;
        for _ in 0..read_count(t) {
            let mut f = FaceRecipe::default();
            f.restore_from_string(t, ctx)?;
            self.faces.push(f);
        }
        if version > 2 {
            for _ in 0..read_count(t) {
                let mut key = 0i32;
                t.read_i32(&mut key);
                let mut uv = UvOrderData::default();
                uv.restore_from_string(t);
                self.uv_orders.insert(key, uv);
            }
        }
        if version >= 4 {
            for _ in 0..read_count(t) {
                let mut e = EdgeRecipe::default();
                e.restore_from_string(t, ctx)?;
                self.edges.push(e);
            }
        }
        Ok(())
    }

    fn convert_nested(&self, lists: &mut Lists) -> VertexRecipeData {
        let own = add_tag(&self.tags, &mut lists.tags);
        let faces = self.faces.iter().map(|f| f.convert_nested(lists)).collect();
        let edges = self.edges.iter().map(|e| e.convert_nested(lists)).collect();
        VertexRecipeData::new(own, faces, edges, self.uv_orders.clone())
    }
}

/// An old recipe of whichever kind.
#[derive(Clone, Debug, PartialEq)]
pub enum LegacyRecipe {
    /// A face.
    Face(FaceRecipe),
    /// An edge.
    Edge(EdgeRecipe),
    /// A vertex.
    Vertex(VertexRecipe),
    /// A body.
    Body(BodyRecipe),
}

impl LegacyRecipe {
    /// The current recipe holding the same naming information.
    pub fn to_recipe(&self) -> Recipe {
        let mut lists = Lists::default();
        let data = match self {
            Self::Face(f) => {
                let own = add_tag(&f.tags, &mut lists.tags);
                let lwd = add_tag(&f.lwd_tags, &mut lists.lwd_tags);
                RecipeData::Face(FaceRecipeData::new(own, lwd))
            }
            Self::Body(b) => {
                // A body's own entry goes into both lists; its second entry is dropped.
                let own = add_tag(&b.tags, &mut lists.tags);
                let lwd = add_tag(&b.tags, &mut lists.lwd_tags);
                RecipeData::Body(BodyRecipeData::new(own, lwd))
            }
            Self::Edge(e) => RecipeData::Edge(e.convert_nested(&mut lists)),
            Self::Vertex(v) => RecipeData::Vertex(v.convert_nested(&mut lists)),
        };
        let mut r = Recipe::with(lists.tags, lists.lwd_tags, Some(data));
        r.set_version(IRECIPE_LATEST_VERSION);
        r
    }
}

/// Reads an old recipe from `text` (up to its first zero byte) and converts it. `None`
/// when the first word is not one of the four kind letters.
pub fn restore_from_string_v0(
    text: &[u8],
    ctx: &mut RestoreContext,
) -> Result<Option<Recipe>, TagError> {
    let end = text.iter().position(|&b| b == 0).unwrap_or(text.len());
    let text = &text[..end];
    let kind = TextIn::from_bytes(text).token();
    let mut t = TextIn::from_bytes(text);
    let legacy = match kind.as_deref() {
        Some("F") => {
            let mut r = FaceRecipe::default();
            r.restore_from_string(&mut t, ctx)?;
            LegacyRecipe::Face(r)
        }
        Some("E") => {
            let mut r = EdgeRecipe::default();
            r.restore_from_string(&mut t, ctx)?;
            LegacyRecipe::Edge(r)
        }
        Some("V") => {
            let mut r = VertexRecipe::default();
            r.restore_from_string(&mut t, ctx)?;
            LegacyRecipe::Vertex(r)
        }
        Some("B") => {
            let mut r = BodyRecipe::default();
            r.restore_from_string(&mut t, ctx)?;
            LegacyRecipe::Body(r)
        }
        _ => return Ok(None),
    };
    Ok(Some(legacy.to_recipe()))
}

/// Reads a current recipe from `text` with operation-id repair off.
pub fn restore_from_string(text: &[u8]) -> Result<Recipe, crate::recipe::RecipeError> {
    let mut ctx = RestoreContext::new();
    ctx.set_need_repair_oper_id_on_load(false);
    let mut r = Recipe::new();
    r.restore_text(text, &mut ctx)?;
    Ok(r)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tags::TagData;

    fn named(name: &str) -> TagInfo {
        TagInfo::from(vec![TagData::new(name.as_bytes(), 1, vec![5], 0)])
    }

    /// The version-2 text form of `named(name)` (no approach id).
    fn text_of(info: &TagInfo) -> String {
        let name = String::from_utf8(info[0].primary_id.clone()).unwrap();
        format!(" 1 1 {name} 1 1 5")
    }

    fn no_repair() -> RestoreContext {
        let mut c = RestoreContext::new();
        c.set_need_repair_oper_id_on_load(false);
        c
    }

    #[test]
    fn versions_three_to_seven_read_naming_entries_as_version_two() {
        assert_eq!(tag_version(2), 2);
        assert_eq!((3..=7).map(tag_version).collect::<Vec<_>>(), vec![2; 5]);
        assert_eq!(tag_version(8), 8);
        assert_eq!(tag_version(-1), -1);
    }

    #[test]
    fn an_equal_entry_reuses_its_index_and_an_empty_one_gets_none() {
        let mut list = Vec::new();
        assert_eq!(add_tag(&named("a"), &mut list), 0);
        assert_eq!(add_tag(&named("b"), &mut list), 1);
        assert_eq!(add_tag(&named("a"), &mut list), 0);
        assert_eq!(add_tag(&TagInfo::new(), &mut list), -1);
        assert_eq!(list.len(), 2);
    }

    #[test]
    fn an_old_face_reads_its_second_entry_only_above_version_four() {
        let text = format!("F 5{}{}", text_of(&named("a")), text_of(&named("b")));
        let mut f = FaceRecipe::default();
        f.restore_from_string(&mut TextIn::new(&text), &mut no_repair())
            .unwrap();
        assert_eq!(f.lwd_tags, named("b"));

        let text = format!("F 4{}", text_of(&named("a")));
        let mut f = FaceRecipe::default();
        f.restore_from_string(&mut TextIn::new(&text), &mut no_repair())
            .unwrap();
        assert!(f.lwd_tags.is_empty());
    }

    #[test]
    fn an_old_face_converts_to_face_data_over_both_lists() {
        let text = format!("F 5{}{}", text_of(&named("a")), text_of(&named("b")));
        let r = restore_from_string_v0(text.as_bytes(), &mut no_repair())
            .unwrap()
            .unwrap();
        assert_eq!(r.get_tags().unwrap(), &vec![named("a")]);
        assert_eq!(r.get_lwd_tags().unwrap(), &vec![named("b")]);
        let Some(RecipeData::Face(d)) = r.data() else {
            panic!("face data expected");
        };
        assert_eq!((d.base.tag_index, d.lwd_tag_index), (0, 0));
    }

    #[test]
    fn an_old_body_puts_its_own_entry_in_both_lists() {
        let text = format!("B 5{}{}", text_of(&named("a")), text_of(&named("b")));
        let r = restore_from_string_v0(text.as_bytes(), &mut no_repair())
            .unwrap()
            .unwrap();
        assert_eq!(r.get_tags().unwrap(), &vec![named("a")]);
        assert_eq!(r.get_lwd_tags().unwrap(), &vec![named("a")]);
        assert!(r.is_body_recipe());
    }

    #[test]
    fn an_old_edge_nests_faces_and_vertices_and_shares_equal_entries() {
        let face = format!(" F 5{}{}", text_of(&named("f")), text_of(&named("g")));
        let vertex = format!(" V 4{} 1{face} 0 0", text_of(&named("v")));
        let text = format!(
            "E 5{} 1{face} 1{vertex}{}",
            text_of(&named("e")),
            text_of(&named("l"))
        );
        let r = restore_from_string_v0(text.as_bytes(), &mut no_repair())
            .unwrap()
            .unwrap();
        // The edge, its face and its vertex; the vertex's face is the same face again.
        assert_eq!(
            r.get_tags().unwrap(),
            &vec![named("e"), named("f"), named("v")]
        );
        assert_eq!(r.get_lwd_tags().unwrap(), &vec![named("l"), named("g")]);
        let Some(RecipeData::Edge(e)) = r.data() else {
            panic!("edge data expected");
        };
        assert_eq!(
            (e.base.tag_index, e.lwd_tag_index, e.reference_face),
            (0, 0, -1)
        );
        assert_eq!(e.adjacent_faces[0], FaceRecipeData::new(1, -1));
        assert_eq!(e.adjacent_vertices[0].base.tag_index, 2);
        assert_eq!(
            e.adjacent_vertices[0].adjacent_faces[0],
            FaceRecipeData::new(1, -1)
        );
    }

    #[test]
    fn an_old_vertex_keeps_the_last_order_for_a_face_index() {
        let text = format!(
            "V 3{} 0 2 4 1 1 1 1 1 1 1 4 2 2 2 2 2 2 2",
            text_of(&named("v"))
        );
        let mut v = VertexRecipe::default();
        v.restore_from_string(&mut TextIn::new(&text), &mut no_repair())
            .unwrap();
        assert_eq!(v.uv_orders.len(), 1);
        assert_eq!(v.uv_orders[&4].order, 2);
        assert!(v.edges.is_empty());
    }

    #[test]
    fn other_first_words_are_not_old_recipes() {
        let mut ctx = RestoreContext::new();
        assert!(
            restore_from_string_v0(b"X 5 0", &mut ctx)
                .unwrap()
                .is_none()
        );
        assert!(
            restore_from_string_v0(b"FF 5 0", &mut ctx)
                .unwrap()
                .is_none()
        );
        assert!(restore_from_string_v0(b"", &mut ctx).unwrap().is_none());
    }

    #[test]
    fn current_recipes_read_through_the_plain_entry_point() {
        let r = Recipe::with(
            vec![named("a")],
            vec![],
            Some(RecipeData::Face(FaceRecipeData::new(0, -1))),
        );
        let back = restore_from_string(&r.save_text().unwrap()).unwrap();
        assert_eq!(back, r);
    }
}
