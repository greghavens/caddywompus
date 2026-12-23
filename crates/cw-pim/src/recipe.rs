//! The tracking recipe: what is needed to find an entity again after the model changes.
//!
//! A [`Recipe`] holds two lists of naming information (the tag list and a second list)
//! and one [`RecipeData`] object describing the entity and its neighbours. The data's tag
//! indexes point into the lists. A recipe made with [`Recipe::new`] has neither lists nor
//! data; restoring one gives it both lists, and data when the saved kind name is known.
//!
//! The stream form is: the naming-tag version, the tag list (count, then each entry), the
//! second list, the data's kind name (length, then bytes) and the data. The text form
//! has the same parts, each after a space.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use crate::asm_interface::TextIn;
use crate::recipe_data::{FaceRecipeData, IRECIPE_LATEST_VERSION, RecipeData};
use crate::restore_context::RestoreContext;
use crate::tag_info::{TagInfo, to_int_id};
use crate::tags::{GENERIC_TAG_ATTRIB_DEF_VERSION, IRecipeStream, TagData, TagError};

/// The size of the buffer the text form's kind name is read into, the end byte included.
pub const RECIPE_DATA_NAME_BUFFER: usize = 25;

/// Why a recipe could not be saved or restored.
#[derive(Clone, Debug, PartialEq)]
pub enum RecipeError {
    /// The recipe has no tag lists.
    NoTagLists,
    /// The recipe has no data.
    NoData,
    /// A stored kind-name length is negative.
    NameLength(i32),
    /// A naming entry failed to read.
    Tag(TagError),
}

impl std::fmt::Display for RecipeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoTagLists => f.write_str("the recipe has no tag lists"),
            Self::NoData => f.write_str("the recipe has no data"),
            Self::NameLength(n) => write!(f, "a recipe data name has a negative length ({n})"),
            Self::Tag(e) => write!(f, "a recipe tag failed to read: {e:?}"),
        }
    }
}

impl std::error::Error for RecipeError {}

impl From<TagError> for RecipeError {
    fn from(e: TagError) -> Self {
        Self::Tag(e)
    }
}

/// The two lists of naming information a recipe holds.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RecipeTags {
    /// The tag list.
    pub tags: Vec<TagInfo>,
    /// The second list.
    pub lwd_tags: Vec<TagInfo>,
}

/// A tracking recipe.
#[derive(Clone, Debug)]
pub struct Recipe {
    version: i32,
    storage: Option<RecipeTags>,
    data: Option<RecipeData>,
}

impl Default for Recipe {
    fn default() -> Self {
        Self::new()
    }
}

impl PartialEq for Recipe {
    /// Both recipes need tag lists. When both have data it must be equal (data on one side
    /// only is not compared); then both lists must be equal entry by entry.
    fn eq(&self, other: &Self) -> bool {
        let (Some(a), Some(b)) = (&self.storage, &other.storage) else {
            return false;
        };
        if let (Some(x), Some(y)) = (&self.data, &other.data)
            && !x.equals(y)
        {
            return false;
        }
        a.tags == b.tags && a.lwd_tags == b.lwd_tags
    }
}

impl Recipe {
    /// A recipe at the latest version with no tag lists and no data.
    pub fn new() -> Self {
        Self {
            version: IRECIPE_LATEST_VERSION,
            storage: None,
            data: None,
        }
    }

    /// A recipe with the two lists and the data.
    pub fn with(tags: Vec<TagInfo>, lwd_tags: Vec<TagInfo>, data: Option<RecipeData>) -> Self {
        Self {
            version: IRECIPE_LATEST_VERSION,
            storage: Some(RecipeTags { tags, lwd_tags }),
            data,
        }
    }

    /// The latest recipe version.
    pub fn get_latest_version() -> i32 {
        IRECIPE_LATEST_VERSION
    }

    /// The type name.
    pub fn name(&self) -> &'static str {
        "RECIPE"
    }

    /// The version.
    pub fn version(&self) -> i32 {
        self.version
    }

    /// Sets the version.
    pub fn set_version(&mut self, version: i32) {
        self.version = version;
    }

    /// The tag list, if the recipe has lists.
    pub fn get_tags(&self) -> Option<&Vec<TagInfo>> {
        self.storage.as_ref().map(|s| &s.tags)
    }

    /// The second list, if the recipe has lists.
    pub fn get_lwd_tags(&self) -> Option<&Vec<TagInfo>> {
        self.storage.as_ref().map(|s| &s.lwd_tags)
    }

    /// Both lists, for editing.
    pub fn storage_mut(&mut self) -> Option<&mut RecipeTags> {
        self.storage.as_mut()
    }

    /// The data.
    pub fn data(&self) -> Option<&RecipeData> {
        self.data.as_ref()
    }

    /// Replaces the data.
    pub fn set_data(&mut self, data: Option<RecipeData>) {
        self.data = data;
    }

    /// Drops the data and both lists.
    pub fn clear(&mut self) {
        self.data = None;
        self.storage = None;
    }

    /// Whether the data is body data.
    pub fn is_body_recipe(&self) -> bool {
        matches!(self.data, Some(RecipeData::Body(_)))
    }

    /// Whether the data is bounded-face data.
    pub fn is_bounded_face_recipe(&self) -> bool {
        matches!(self.data, Some(RecipeData::BoundedFace(_)))
    }

    /// Whether the data is edge data.
    pub fn is_edge_recipe(&self) -> bool {
        matches!(self.data, Some(RecipeData::Edge(_)))
    }

    /// Whether the data is face data; bounded-face data counts.
    pub fn is_face_recipe(&self) -> bool {
        self.data.as_ref().is_some_and(RecipeData::is_face)
    }

    /// Whether the data is vertex data.
    pub fn is_vertex_recipe(&self) -> bool {
        matches!(self.data, Some(RecipeData::Vertex(_)))
    }

    fn tag_index(&self) -> i32 {
        self.data.as_ref().map_or(-1, RecipeData::tag_index)
    }

    /// The operation ids of the recipe: into `ids` from the tag list, into `lwd_ids` from
    /// the second list. For a body the tag-list ids are the primary ids that read as
    /// numbers; for a bounded face they are the operation ids of its own entry only;
    /// otherwise they are the operation ids of every entry.
    pub fn get_operation_ids(&self, ids: &mut Vec<i32>, lwd_ids: &mut Vec<i32>) {
        let Some(s) = &self.storage else {
            return;
        };
        if self.is_body_recipe() {
            for info in &s.tags {
                for t in info.iter() {
                    let mut id = -1;
                    if to_int_id(t.get_primary_id(), &mut id) {
                        ids.push(id);
                    }
                }
            }
        } else if self.is_bounded_face_recipe() {
            if let Some(info) = usize::try_from(self.tag_index())
                .ok()
                .and_then(|i| s.tags.get(i))
            {
                info.get_all_operation_ids(ids);
            }
        } else {
            for info in &s.tags {
                info.get_all_operation_ids(ids);
            }
        }
        for info in &s.lwd_tags {
            info.get_all_operation_ids(lwd_ids);
        }
    }

    /// For a bounded face, the operation ids of every tag-list entry but its own.
    pub fn get_secondary_operation_ids(&self, ids: &mut Vec<i32>) {
        if !self.is_bounded_face_recipe() {
            return;
        }
        let Some(s) = &self.storage else {
            return;
        };
        let own = i64::from(self.tag_index());
        for (i, info) in s.tags.iter().enumerate() {
            if i as i64 != own {
                info.get_all_operation_ids(ids);
            }
        }
    }

    /// Puts `id` in front of the operation ids of every tag-list entry.
    pub fn prepend_operation_id(&mut self, id: i32) {
        if let Some(s) = &mut self.storage {
            for info in &mut s.tags {
                info.prepend_operation_id(id);
            }
        }
    }

    /// Puts `ids` in front of the operation ids of each tag-list entry that holds an
    /// operation id in `filter`, or of every entry when `filter` is empty. Whether any
    /// entry changed.
    pub fn prepend_operation_ids(&mut self, ids: &[i32], filter: &BTreeSet<i32>) -> bool {
        let Some(s) = &mut self.storage else {
            return false;
        };
        let mut changed = false;
        for info in &mut s.tags {
            let hit = filter.is_empty() || {
                let mut held = Vec::new();
                info.get_all_operation_ids(&mut held);
                held.iter().any(|id| filter.contains(id))
            };
            if hit {
                info.prepend_operation_ids(ids);
                changed = true;
            }
        }
        changed
    }

    /// For a body with its own entry: adds the naming entry (`id` as decimal text,
    /// `secondary_id`) to that entry, unless the same one is there, when `filter` is empty
    /// or one of the entry's primary ids reads as a number in `filter`. Whether it was
    /// added (or was already there).
    pub fn prepend_tag_data(&mut self, id: i32, secondary_id: i32, filter: &BTreeSet<i32>) -> bool {
        if !self.is_body_recipe() {
            return false;
        }
        let Ok(index) = usize::try_from(self.tag_index()) else {
            return false;
        };
        let Some(info) = self.storage.as_mut().and_then(|s| s.tags.get_mut(index)) else {
            return false;
        };
        let hit = filter.is_empty()
            || info.iter().any(|t| {
                let mut n = 0;
                to_int_id(t.get_primary_id(), &mut n) && filter.contains(&n)
            });
        if hit {
            let entry = TagData::new(id.to_string().as_bytes(), secondary_id, Vec::new(), 0);
            info.add_tag_data(entry, true);
        }
        hit
    }

    /// Removes `id` from the operation ids of every tag-list entry.
    pub fn strip_operation_id(&mut self, id: i32) {
        if let Some(s) = &mut self.storage {
            for info in &mut s.tags {
                info.strip_operation_id(id);
            }
        }
    }

    /// Removes `ids` from both lists; for a body the primary ids are matched too.
    pub fn strip_operation_ids(&mut self, ids: &BTreeSet<i32>) {
        let by_primary = self.is_body_recipe();
        if let Some(s) = &mut self.storage {
            for info in s.tags.iter_mut().chain(s.lwd_tags.iter_mut()) {
                info.strip_operation_ids(ids, by_primary);
            }
        }
    }

    /// Replaces operation id `from` with `to` in both lists.
    pub fn update_operation_id(&mut self, from: i32, to: i32) {
        if let Some(s) = &mut self.storage {
            for info in s.tags.iter_mut().chain(s.lwd_tags.iter_mut()) {
                info.update_operation_id(from, to);
            }
        }
    }

    /// Maps the operation ids of both lists through `map`. For a body, the tag-list
    /// primary ids that read as numbers are renamed too: each id whose magnitude is in the
    /// map becomes the mapped value with the id's sign. Nothing is renamed when every
    /// id is mapped to itself.
    pub fn update_operation_ids(&mut self, map: &BTreeMap<i32, i32>, keep_unmapped: bool) {
        let Some(s) = &mut self.storage else {
            return;
        };
        for info in s.tags.iter_mut().chain(s.lwd_tags.iter_mut()) {
            info.update_operation_ids(map, keep_unmapped);
        }
        if !self.is_body_recipe() {
            return;
        }
        let mut ids = Vec::new();
        let mut lwd = Vec::new();
        self.get_operation_ids(&mut ids, &mut lwd);
        let mut mapped = Vec::new();
        let mut pairs = Vec::new();
        for &id in &ids {
            if let Some(&to) = map.get(&id.wrapping_abs()) {
                let to = if id < 0 { to.wrapping_neg() } else { to };
                mapped.push(to);
                pairs.push((id.to_string().into_bytes(), to.to_string().into_bytes()));
            }
        }
        if mapped == ids {
            return;
        }
        if let Some(s) = &mut self.storage {
            for info in &mut s.tags {
                info.update_primary_id_pairs(&pairs);
            }
        }
    }

    /// Replaces primary id `from` with `to` in the tag list.
    pub fn update_primary_id(&mut self, from: &[u8], to: &[u8]) {
        if let Some(s) = &mut self.storage {
            for info in &mut s.tags {
                info.update_primary_id(from, to);
            }
        }
    }

    /// Writes the stream form.
    pub fn save(&self, stream: &mut dyn IRecipeStream) -> Result<(), RecipeError> {
        let s = self.storage.as_ref().ok_or(RecipeError::NoTagLists)?;
        let data = self.data.as_ref().ok_or(RecipeError::NoData)?;
        stream.write_int(GENERIC_TAG_ATTRIB_DEF_VERSION);
        for list in [&s.tags, &s.lwd_tags] {
            stream.write_int(list.len() as i32);
            for info in list {
                info.save_recipe(stream);
            }
        }
        let name = data.name().as_bytes();
        stream.write_int(name.len() as i32);
        stream.write_bytes(name);
        data.save(stream);
        Ok(())
    }

    /// Reads the stream form, replacing both lists and the data. An unknown kind name
    /// leaves the recipe without data.
    pub fn restore(&mut self, stream: &mut dyn IRecipeStream) -> Result<(), RecipeError> {
        let mut version = 0;
        stream.read_version(&mut version);
        let mut lists = RecipeTags::default();
        for list in [&mut lists.tags, &mut lists.lwd_tags] {
            let mut n = 0i32;
            stream.read_int(&mut n);
            for _ in 0..n.max(0) {
                let mut info = TagInfo::new();
                info.restore_recipe(stream);
                list.push(info);
            }
        }
        self.storage = Some(lists);
        let mut len = 0i32;
        stream.read_int(&mut len);
        if len < 0 {
            return Err(RecipeError::NameLength(len));
        }
        let mut name = vec![0u8; len as usize];
        stream.read_bytes(&mut name);
        let end = name.iter().position(|&b| b == 0).unwrap_or(name.len());
        self.data = RecipeData::make(&name[..end]);
        if let Some(d) = &mut self.data {
            d.restore(stream);
        }
        Ok(())
    }

    /// Appends the text form.
    pub fn save_to_string(&self, out: &mut Vec<u8>) -> Result<(), RecipeError> {
        let s = self.storage.as_ref().ok_or(RecipeError::NoTagLists)?;
        let data = self.data.as_ref().ok_or(RecipeError::NoData)?;
        out.extend_from_slice(format!(" {GENERIC_TAG_ATTRIB_DEF_VERSION}").as_bytes());
        for list in [&s.tags, &s.lwd_tags] {
            out.extend_from_slice(format!(" {}", list.len()).as_bytes());
            for info in list {
                info.save_to_string(out);
            }
        }
        out.push(b' ');
        out.extend_from_slice(data.name().as_bytes());
        data.save_to_string(out);
        Ok(())
    }

    /// Reads the text form, replacing both lists and the data. The naming entries are
    /// read at the version the text starts with. An unknown kind name leaves the recipe
    /// without data.
    pub fn restore_from_string(
        &mut self,
        t: &mut TextIn<'_>,
        ctx: &mut RestoreContext,
    ) -> Result<(), RecipeError> {
        let mut version = 0i32;
        t.read_i32(&mut version);
        let mut lists = RecipeTags::default();
        for list in [&mut lists.tags, &mut lists.lwd_tags] {
            let mut n = 0i32;
            t.read_i32(&mut n);
            for _ in 0..n.max(0) {
                let mut info = TagInfo::new();
                info.restore_from_string(t, version, ctx)?;
                list.push(info);
            }
        }
        self.storage = Some(lists);
        let name = t.token_bounded(RECIPE_DATA_NAME_BUFFER).unwrap_or_default();
        self.data = RecipeData::make(&name);
        if let Some(d) = &mut self.data {
            d.restore_from_string(t);
        }
        Ok(())
    }

    /// The text form on its own.
    pub fn save_text(&self) -> Result<Vec<u8>, RecipeError> {
        let mut out = Vec::new();
        self.save_to_string(&mut out)?;
        Ok(out)
    }

    /// Reads the text form from `text`, up to its first zero byte.
    pub fn restore_text(
        &mut self,
        text: &[u8],
        ctx: &mut RestoreContext,
    ) -> Result<(), RecipeError> {
        let end = text.iter().position(|&b| b == 0).unwrap_or(text.len());
        let mut t = TextIn::from_bytes(&text[..end]);
        self.restore_from_string(&mut t, ctx)
    }

    /// A diagnostic description.
    pub fn debug(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "recipe, version {}", self.version);
        if let Some(s) = &self.storage {
            for (label, list) in [("tags", &s.tags), ("second-list tags", &s.lwd_tags)] {
                let _ = writeln!(out, "{label} ({}):", list.len());
                for info in list {
                    let _ = writeln!(out, "  {}", info.debug());
                }
            }
        }
        if let Some(d) = &self.data {
            out.push_str(&d.debug());
        }
        out
    }

    /// Appends a compact description: the tag list (when not empty) with each naming
    /// information numbered, the second list (when not empty) likewise, then the data.
    pub fn debug_output(&self, out: &mut String) {
        if let Some(s) = &self.storage {
            if !s.tags.is_empty() {
                let _ = writeln!(out, "tags ({}):", s.tags.len());
                for (i, info) in s.tags.iter().enumerate() {
                    let _ = write!(out, "[{i}] ");
                    info.debug_output(out);
                }
            }
            if !s.lwd_tags.is_empty() {
                let _ = writeln!(out, "second-list tags ({}): {{", s.lwd_tags.len());
                for (i, info) in s.lwd_tags.iter().enumerate() {
                    let _ = write!(out, "**{i}");
                    info.debug_output(out);
                }
            }
        }
        if let Some(d) = &self.data {
            out.push_str(&d.debug());
        }
    }
}

/// The operation ids of a recipe's main and second tag lists; `false` without a recipe.
pub fn get_operation_ids_from_recipe(
    recipe: Option<&Recipe>,
    ids: &mut Vec<i32>,
    lwd_ids: &mut Vec<i32>,
) -> bool {
    match recipe {
        Some(r) => {
            r.get_operation_ids(ids, lwd_ids);
            true
        }
        None => false,
    }
}

/// The secondary operation ids of a recipe; nothing without a recipe.
pub fn get_secondary_operation_ids_from_recipe(recipe: Option<&Recipe>, ids: &mut Vec<i32>) {
    if let Some(r) = recipe {
        r.get_secondary_operation_ids(ids);
    }
}

/// Every entry of every naming information in the recipe's main tag list, in order.
pub fn get_tagdata_from_recipe(recipe: &Recipe, out: &mut Vec<TagData>) {
    for info in recipe.get_tags().into_iter().flatten() {
        out.extend(info.iter().cloned());
    }
}

/// Moves each entry's secondary id of the recipe's main tag list into its approach id and
/// clears the secondary id.
pub fn migrate_secondary_id_to_approach_id(recipe: &mut Recipe) {
    if let Some(s) = recipe.storage_mut() {
        for info in &mut s.tags {
            for entry in info.iter_mut() {
                entry.approach_id = entry.secondary_id;
                entry.secondary_id = 0;
            }
        }
    }
}

/// Prepends `id` to the operation ids of the recipe.
pub fn prepend_operation_id(recipe: &mut Recipe, id: i32) {
    recipe.prepend_operation_id(id);
}

/// Strips `id` from the operation ids of the recipe.
pub fn strip_operation_id(recipe: &mut Recipe, id: i32) {
    recipe.strip_operation_id(id);
}

/// Strips `ids` from the operation ids of the recipe; nothing without a recipe.
pub fn strip_operation_ids(recipe: Option<&mut Recipe>, ids: &BTreeSet<i32>) {
    if let Some(r) = recipe {
        r.strip_operation_ids(ids);
    }
}

/// Changes operation id `from` to `to` throughout the recipe.
pub fn update_operation_id(recipe: &mut Recipe, from: i32, to: i32) {
    recipe.update_operation_id(from, to);
}

/// Changes operation ids by `map` throughout the recipe; nothing without a recipe.
pub fn update_operation_ids(recipe: Option<&mut Recipe>, map: &BTreeMap<i32, i32>, keep: bool) {
    if let Some(r) = recipe {
        r.update_operation_ids(map, keep);
    }
}

/// Changes primary id `from` to `to` throughout the recipe.
pub fn update_primary_id(recipe: &mut Recipe, from: &[u8], to: &[u8]) {
    recipe.update_primary_id(from, to);
}

/// Whether `recipe` is a body recipe.
pub fn is_body_recipe(recipe: Option<&Recipe>) -> bool {
    recipe.is_some_and(Recipe::is_body_recipe)
}

/// Whether `recipe` is an edge recipe.
pub fn is_edge_recipe(recipe: Option<&Recipe>) -> bool {
    recipe.is_some_and(Recipe::is_edge_recipe)
}

/// Whether `recipe` is a face recipe.
pub fn is_face_recipe(recipe: Option<&Recipe>) -> bool {
    recipe.is_some_and(Recipe::is_face_recipe)
}

/// Whether `recipe` is a vertex recipe.
pub fn is_vertex_recipe(recipe: Option<&Recipe>) -> bool {
    recipe.is_some_and(Recipe::is_vertex_recipe)
}

/// The text form of `recipe` into `out`; without a recipe `out` is cleared and the answer
/// is `false`.
pub fn save_to_string(out: &mut Option<Vec<u8>>, recipe: Option<&Recipe>) -> bool {
    match recipe {
        Some(r) => {
            *out = r.save_text().ok();
            true
        }
        None => {
            *out = None;
            false
        }
    }
}

/// A recipe read from `text` without repairing operation ids. With text the answer is
/// `true` and a recipe comes back however much of it could be read; without text the
/// answer is `false`.
pub fn restore_from_string(text: Option<&[u8]>) -> (bool, Option<Recipe>) {
    let Some(text) = text else {
        return (false, None);
    };
    let mut ctx = RestoreContext::new();
    ctx.set_need_repair_oper_id_on_load(false);
    let mut recipe = Recipe::new();
    let _ = recipe.restore_text(text, &mut ctx);
    (true, Some(recipe))
}

/// Whether two recipes describe the same entity. `confidence` is set to how: 1 an exact
/// match, 2 an edge whose vertices matched, 3 a partial match of a face's naming
/// information or an edge's faces; it stays 0 when they are not the same. With
/// `positive_only`, face naming information compares positive operation ids only.
pub fn is_same_recipe(a: &Recipe, b: &Recipe, confidence: &mut i32, positive_only: bool) -> bool {
    *confidence = 0;
    let (Some(da), Some(db)) = (a.data(), b.data()) else {
        return false;
    };
    if std::mem::discriminant(da) != std::mem::discriminant(db) {
        return false;
    }
    let empty = Vec::new();
    let ta = a.get_tags().unwrap_or(&empty);
    let tb = b.get_tags().unwrap_or(&empty);
    same_recipe_data(ta, da, tb, db, Some(confidence), positive_only)
}

/// Whether the naming information at `ia` of `ta` and at `ib` of `tb` match fully.
fn tags_match_fully(ta: &[TagInfo], ia: i32, tb: &[TagInfo], ib: i32) -> bool {
    let (Some(x), Some(y)) = (ta.get(ia as usize), tb.get(ib as usize)) else {
        return false;
    };
    let n = x.match_tag_info(y, 7, false, false) as usize;
    n == x.get_number_of_tag_data() && n == y.get_number_of_tag_data()
}

/// The face part of recipe data, for faces and bounded faces.
fn face_part(d: &RecipeData) -> Option<&FaceRecipeData> {
    match d {
        RecipeData::Face(f) => Some(f),
        RecipeData::BoundedFace(b) => Some(&b.face),
        _ => None,
    }
}

fn same_recipe_data(
    ta: &[TagInfo],
    da: &RecipeData,
    tb: &[TagInfo],
    db: &RecipeData,
    confidence: Option<&mut i32>,
    positive_only: bool,
) -> bool {
    if std::mem::discriminant(da) != std::mem::discriminant(db) {
        return false;
    }
    if let (Some(fa), Some(fb)) = (face_part(da), face_part(db)) {
        let (Some(x), Some(y)) = (
            ta.get(fa.base.tag_index as usize),
            tb.get(fb.base.tag_index as usize),
        ) else {
            return false;
        };
        let n = x.match_tag_info(y, 7, positive_only, confidence.is_none()) as usize;
        if let Some(c) = confidence {
            if n == x.get_number_of_tag_data() && n == y.get_number_of_tag_data() {
                *c = 1;
            } else if n >= 1 {
                *c = 3;
            }
        }
        return n > 0;
    }
    match (da, db) {
        (RecipeData::Edge(ea), RecipeData::Edge(eb)) => {
            let (ia, ib) = (ea.base.tag_index, eb.base.tag_index);
            if ia != -1 && ib != -1 && !tags_match_fully(ta, ia, tb, ib) {
                return false;
            }
            if ea.adjacent_faces.len() != eb.adjacent_faces.len() {
                return false;
            }
            for fa in &ea.adjacent_faces {
                let fa = RecipeData::Face(fa.clone());
                if !eb.adjacent_faces.iter().any(|fb| {
                    same_recipe_data(
                        ta,
                        &fa,
                        tb,
                        &RecipeData::Face(fb.clone()),
                        None,
                        positive_only,
                    )
                }) {
                    return false;
                }
            }
            let mut confidence = confidence;
            if let Some(c) = confidence.as_deref_mut() {
                *c = 3;
            }
            let (va, vb) = (&ea.adjacent_vertices, &eb.adjacent_vertices);
            if !va.is_empty() && !vb.is_empty() {
                if va.len() != vb.len() {
                    return false;
                }
                for x in va {
                    let x = RecipeData::Vertex(x.clone());
                    if !vb.iter().any(|y| {
                        same_recipe_data(
                            ta,
                            &x,
                            tb,
                            &RecipeData::Vertex(y.clone()),
                            None,
                            positive_only,
                        )
                    }) {
                        return false;
                    }
                    if let Some(c) = confidence.as_deref_mut() {
                        *c = 2;
                    }
                }
            }
            if let Some(c) = confidence {
                *c = 1;
            }
            true
        }
        (RecipeData::Vertex(xa), RecipeData::Vertex(xb)) => {
            let (ia, ib) = (xa.base.tag_index, xb.base.tag_index);
            if ia != ib {
                return false;
            }
            if ia != -1 && ib != -1 && !tags_match_fully(ta, ia, tb, ib) {
                return false;
            }
            if xa.adjacent_faces.len() != xb.adjacent_faces.len() {
                return false;
            }
            for (fa, fb) in xa.adjacent_faces.iter().zip(&xb.adjacent_faces) {
                let (fa, fb) = (RecipeData::Face(fa.clone()), RecipeData::Face(fb.clone()));
                if !same_recipe_data(ta, &fa, tb, &fb, None, positive_only) {
                    return false;
                }
            }
            if xa.reference_edges.len() != xb.reference_edges.len() {
                return false;
            }
            for (ea, eb) in xa.reference_edges.iter().zip(&xb.reference_edges) {
                let (ea, eb) = (RecipeData::Edge(ea.clone()), RecipeData::Edge(eb.clone()));
                if !same_recipe_data(ta, &ea, tb, &eb, None, positive_only) {
                    return false;
                }
            }
            if let Some(c) = confidence {
                *c = 1;
            }
            true
        }
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recipe_data::{
        BodyRecipeData, BoundedFaceRecipeData, EdgeRecipeData, FaceRecipeData, VertexRecipeData,
    };

    #[derive(Default)]
    struct Stream {
        ints: Vec<i32>,
        bytes: Vec<u8>,
        pos: usize,
        bpos: usize,
    }

    impl IRecipeStream for Stream {
        fn read_int(&mut self, value: &mut i32) {
            if let Some(&v) = self.ints.get(self.pos) {
                *value = v;
            }
            self.pos += 1;
        }
        fn write_int(&mut self, value: i32) {
            self.ints.push(value);
        }
        fn read_bytes(&mut self, buf: &mut [u8]) -> bool {
            let end = self.bpos + buf.len();
            if end > self.bytes.len() {
                return false;
            }
            buf.copy_from_slice(&self.bytes[self.bpos..end]);
            self.bpos = end;
            true
        }
        fn write_bytes(&mut self, bytes: &[u8]) -> bool {
            self.bytes.extend_from_slice(bytes);
            true
        }
        fn version(&self) -> u32 {
            3
        }
    }

    fn entry(primary: &str, ops: &[i32]) -> TagData {
        TagData::new(primary.as_bytes(), 0, ops.to_vec(), 0)
    }

    fn info(entries: Vec<TagData>) -> TagInfo {
        TagInfo::from(entries)
    }

    fn face_recipe() -> Recipe {
        Recipe::with(
            vec![
                info(vec![entry("7", &[1, 2])]),
                info(vec![entry("8", &[3])]),
            ],
            vec![info(vec![entry("9", &[4])])],
            Some(RecipeData::Face(FaceRecipeData::new(0, 0))),
        )
    }

    #[test]
    fn a_new_recipe_has_no_lists_and_never_equals_anything() {
        let r = Recipe::new();
        assert_eq!(r.version(), 8);
        assert!(r.get_tags().is_none());
        assert!(r != Recipe::new());
        assert_eq!(r.save_text(), Err(RecipeError::NoTagLists));
    }

    #[test]
    fn the_stream_form_round_trips() {
        let r = face_recipe();
        let mut s = Stream::default();
        r.save(&mut s).unwrap();
        assert_eq!(s.ints[0], 3);
        assert!(s.bytes.ends_with(b"face_recipe_data"));
        let mut back = Recipe::new();
        back.restore(&mut s).unwrap();
        assert_eq!(back, r);
        assert!(back.is_face_recipe());
    }

    #[test]
    fn the_text_form_round_trips() {
        let r = face_recipe();
        let text = r.save_text().unwrap();
        assert!(text.starts_with(b" 3 2"));
        let tail: &[u8] = b" face_recipe_data F 8 0 0";
        assert!(text.ends_with(tail));
        let mut back = Recipe::new();
        back.restore_text(&text, &mut RestoreContext::new())
            .unwrap();
        assert_eq!(back, r);
    }

    #[test]
    fn an_unknown_kind_leaves_the_recipe_without_data() {
        let mut s = Stream {
            ints: vec![3, 0, 0, 5],
            bytes: b"plane".to_vec(),
            ..Default::default()
        };
        let mut r = Recipe::new();
        r.restore(&mut s).unwrap();
        assert!(r.data().is_none());
        assert!(r.get_tags().is_some_and(Vec::is_empty));
    }

    #[test]
    fn data_on_one_side_only_is_not_compared() {
        let a = face_recipe();
        let mut b = face_recipe();
        b.set_data(None);
        assert_eq!(a, b);
        b.set_data(Some(RecipeData::Face(FaceRecipeData::new(1, 0))));
        assert!(a != b);
    }

    #[test]
    fn operation_ids_depend_on_the_kind() {
        let mut ids = Vec::new();
        let mut lwd = Vec::new();
        face_recipe().get_operation_ids(&mut ids, &mut lwd);
        assert_eq!((ids, lwd), (vec![1, 2, 3], vec![4]));

        let mut bounded = face_recipe();
        bounded.set_data(Some(RecipeData::BoundedFace(BoundedFaceRecipeData {
            face: FaceRecipeData::new(1, 0),
            adjacent_edges: vec![],
        })));
        let mut ids = Vec::new();
        bounded.get_operation_ids(&mut ids, &mut Vec::new());
        assert_eq!(ids, vec![3]);
        let mut others = Vec::new();
        bounded.get_secondary_operation_ids(&mut others);
        assert_eq!(others, vec![1, 2]);

        let mut body = face_recipe();
        body.set_data(Some(RecipeData::Body(BodyRecipeData::new(0, 0))));
        let mut ids = Vec::new();
        body.get_operation_ids(&mut ids, &mut Vec::new());
        assert_eq!(ids, vec![7, 8]);
    }

    #[test]
    fn tag_data_is_prepended_only_to_a_body_matching_the_filter() {
        let mut body = face_recipe();
        body.set_data(Some(RecipeData::Body(BodyRecipeData::new(0, 0))));
        assert!(!body.prepend_tag_data(42, 5, &BTreeSet::from([99])));
        assert!(body.prepend_tag_data(42, 5, &BTreeSet::from([7])));
        let first = &body.get_tags().unwrap()[0];
        assert!(
            first
                .iter()
                .any(|t| t.get_primary_id() == b"42" && t.secondary_id == 5)
        );
        assert!(!face_recipe().prepend_tag_data(42, 5, &BTreeSet::new()));
    }

    #[test]
    fn body_primary_ids_follow_the_operation_map_with_their_sign() {
        let mut body = Recipe::with(
            vec![info(vec![entry("7", &[]), entry("x", &[])])],
            vec![],
            Some(RecipeData::Body(BodyRecipeData::new(0, -1))),
        );
        body.update_operation_ids(&BTreeMap::from([(7, 70)]), true);
        assert_eq!(body.get_tags().unwrap()[0][0].get_primary_id(), b"70");
    }

    #[test]
    fn filtered_prepends_touch_only_matching_entries() {
        let mut r = face_recipe();
        assert!(r.prepend_operation_ids(&[50], &BTreeSet::from([3])));
        let tags = r.get_tags().unwrap();
        assert_eq!(tags[0][0].operation_ids, vec![1, 2]);
        assert_eq!(tags[1][0].operation_ids, vec![3, 50]);
        assert!(!r.prepend_operation_ids(&[50], &BTreeSet::from([77])));
    }

    fn edge_recipe(faces: Vec<(&str, &[i32])>, vertex_tags: Vec<(&str, &[i32])>) -> Recipe {
        let mut tags = vec![info(vec![entry("e", &[1])])];
        let mut adjacent_faces = Vec::new();
        for (p, ops) in faces {
            adjacent_faces.push(FaceRecipeData::new(tags.len() as i32, -1));
            tags.push(info(vec![entry(p, ops)]));
        }
        let mut adjacent_vertices = Vec::new();
        for (p, ops) in vertex_tags {
            adjacent_vertices.push(VertexRecipeData::new(
                tags.len() as i32,
                Vec::new(),
                Vec::new(),
                BTreeMap::new(),
            ));
            tags.push(info(vec![entry(p, ops)]));
        }
        let data = EdgeRecipeData::new(0, -1, -1, adjacent_faces, adjacent_vertices);
        Recipe::with(tags, Vec::new(), Some(RecipeData::Edge(data)))
    }

    #[test]
    fn faces_are_the_same_fully_or_partly() {
        let a = face_recipe();
        let mut c = -1;
        assert!(is_same_recipe(&a, &face_recipe(), &mut c, false));
        assert_eq!(c, 1);
        let b = Recipe::with(
            vec![info(vec![entry("7", &[1, 2]), entry("x", &[9])])],
            Vec::new(),
            Some(RecipeData::Face(FaceRecipeData::new(0, 0))),
        );
        assert!(is_same_recipe(&a, &b, &mut c, false));
        assert_eq!(c, 3);
        let d = Recipe::with(
            vec![info(vec![entry("z", &[9])])],
            Vec::new(),
            Some(RecipeData::Face(FaceRecipeData::new(0, 0))),
        );
        assert!(!is_same_recipe(&a, &d, &mut c, false));
        assert_eq!(c, 0);
    }

    #[test]
    fn kinds_must_agree_and_bodies_are_never_the_same() {
        let mut c = 5;
        let e = edge_recipe(vec![("f", &[2])], vec![]);
        assert!(!is_same_recipe(&face_recipe(), &e, &mut c, false));
        assert_eq!(c, 0);
        let body = || {
            Recipe::with(
                vec![info(vec![entry("1", &[1])])],
                Vec::new(),
                Some(RecipeData::Body(BodyRecipeData::new(0, -1))),
            )
        };
        assert!(!is_same_recipe(&body(), &body(), &mut c, false));
        assert!(!is_same_recipe(
            &Recipe::new(),
            &Recipe::new(),
            &mut c,
            false
        ));
    }

    #[test]
    fn edges_match_faces_in_any_order_and_vertices_too() {
        let a = edge_recipe(
            vec![("f", &[2]), ("g", &[3])],
            vec![("v", &[4]), ("w", &[5])],
        );
        let b = edge_recipe(
            vec![("g", &[3]), ("f", &[2])],
            vec![("v", &[4]), ("w", &[5])],
        );
        let swapped = edge_recipe(
            vec![("f", &[2]), ("g", &[3])],
            vec![("w", &[5]), ("v", &[4])],
        );
        let mut c = 0;
        assert!(is_same_recipe(&a, &b, &mut c, false));
        assert_eq!(c, 1);
        // A vertex is only compared with the vertex at the same tag index.
        assert!(!is_same_recipe(&a, &swapped, &mut c, false));
        let fewer = edge_recipe(vec![("f", &[2])], vec![("v", &[4]), ("w", &[5])]);
        assert!(!is_same_recipe(&a, &fewer, &mut c, false));
        let no_vertices = edge_recipe(vec![("f", &[2]), ("g", &[3])], vec![]);
        assert!(is_same_recipe(&a, &no_vertices, &mut c, false));
        assert_eq!(c, 1);
        let other_vertex = edge_recipe(
            vec![("f", &[2]), ("g", &[3])],
            vec![("v", &[4]), ("q", &[6])],
        );
        assert!(!is_same_recipe(&a, &other_vertex, &mut c, false));
    }

    #[test]
    fn an_edge_whose_own_tag_differs_is_not_the_same() {
        let a = edge_recipe(vec![("f", &[2])], vec![]);
        let mut b = edge_recipe(vec![("f", &[2])], vec![]);
        if let Some(s) = b.storage_mut() {
            s.tags[0] = info(vec![entry("e", &[1]), entry("extra", &[8])]);
        }
        let mut c = 0;
        assert!(!is_same_recipe(&a, &b, &mut c, false));
    }

    #[test]
    fn the_free_functions_forward_and_handle_no_recipe() {
        let mut ids = Vec::new();
        let mut lwd = Vec::new();
        assert!(!get_operation_ids_from_recipe(None, &mut ids, &mut lwd));
        let r = face_recipe();
        assert!(get_operation_ids_from_recipe(Some(&r), &mut ids, &mut lwd));
        assert!(!ids.is_empty());
        let mut all = Vec::new();
        get_tagdata_from_recipe(&r, &mut all);
        assert_eq!(all.len(), 2);
        assert!(is_face_recipe(Some(&r)) && !is_face_recipe(None) && !is_edge_recipe(Some(&r)));
        let mut out = Some(b"stale".to_vec());
        assert!(!save_to_string(&mut out, None));
        assert!(out.is_none());
        assert!(save_to_string(&mut out, Some(&r)));
        let text = out.unwrap();
        let (ok, back) = restore_from_string(Some(&text));
        assert!(ok);
        assert_eq!(back.unwrap(), r);
        assert_eq!(restore_from_string(None), (false, None));
    }

    #[test]
    fn migrating_moves_secondary_ids_into_approach_ids() {
        let mut r = Recipe::with(
            vec![info(vec![TagData::new(b"7", 42, vec![1], 3)])],
            vec![info(vec![TagData::new(b"8", 9, vec![1], 0)])],
            Some(RecipeData::Face(FaceRecipeData::new(0, 0))),
        );
        migrate_secondary_id_to_approach_id(&mut r);
        let tags = r.get_tags().unwrap();
        assert_eq!((tags[0][0].secondary_id, tags[0][0].approach_id), (0, 42));
        assert_eq!(r.get_lwd_tags().unwrap()[0][0].secondary_id, 9);
    }

    #[test]
    fn the_compact_description_numbers_both_lists() {
        let mut out = String::new();
        face_recipe().debug_output(&mut out);
        assert!(
            out.starts_with("tags (2):\n[0] primary=7 secondary=0 approach=0 ops=[1,2,]\n[1] ")
        );
        assert!(out.contains("second-list tags (1): {\n**0primary=9 "));
        let mut empty = String::new();
        Recipe::new().debug_output(&mut empty);
        assert!(empty.is_empty());
    }
}
