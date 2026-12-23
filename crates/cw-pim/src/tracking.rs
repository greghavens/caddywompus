//! Making tracking recipes from model entities: the kernel bridge, the track context, the
//! trackables and the trackers.
//!
//! The trackers read the model through [`TrackingKernel`]: the attribute set on each
//! entity and the topology queries the recipe builders need. An entity's own naming
//! information is the first naming tag on it; its second naming information is the
//! first naming tag owned by its first naming-tag attribute (a naming tag can carry naming
//! tags of its own).
//!
//! Every builder lists naming information in the recipe's two lists with [`add_tag_info`]:
//! information without entries gets index -1, information equal to an entry already
//! listed reuses that index, and anything else is appended. One recipe build keeps the
//! face, edge and vertex data it has made so far, so shared neighbours are made once.

use std::collections::{BTreeMap, BTreeSet};

use crate::match_context::{MatchContext, RichMatchResult};
use crate::recipe::Recipe;
use crate::recipe_data::{
    BodyRecipeData, BoundedFaceRecipeData, EdgeRecipeData, FaceRecipeData, RecipeData, UvOrderData,
    VertexRecipeData,
};
use crate::tag_info::TagInfo;
use crate::tags::CustomAttribute;
use crate::tags::ReparentOperationIdsScope;
use crate::topology::AttributeSet;
use crate::uv_data::{FaceUvDataComputer, UvKernel};

/// The model queries the trackers use.
pub trait TrackingKernel: UvKernel {
    /// The attributes on an entity.
    fn attributes(&self, entity: Self::Entity) -> Option<&AttributeSet>;
    /// The faces an edge bounds, in the kernel's order.
    fn edge_faces(&self, edge: Self::Entity) -> Vec<Self::Entity>;
    /// The vertices of an edge, in the kernel's order.
    fn edge_vertices(&self, edge: Self::Entity) -> Vec<Self::Entity>;
    /// The start vertex of an edge.
    fn edge_start(&self, edge: Self::Entity) -> Self::Entity;
    /// The end vertex of an edge.
    fn edge_end(&self, edge: Self::Entity) -> Self::Entity;
    /// Whether an edge is closed.
    fn edge_is_closed(&self, edge: Self::Entity) -> bool;
    /// Whether a face is planar.
    fn face_is_planar(&self, face: Self::Entity) -> bool;
    /// The edges of a face, in the kernel's order.
    fn face_edges(&self, face: Self::Entity) -> Vec<Self::Entity>;
    /// The edges at a vertex, in the kernel's order.
    fn vertex_edges(&self, vertex: Self::Entity) -> Vec<Self::Entity>;
    /// The faces around a vertex, fan by fan, each fan in order around the vertex.
    fn vertex_face_fans(&self, vertex: Self::Entity) -> Vec<Vec<Self::Entity>>;
    /// The faces of a body, in the kernel's order.
    fn body_faces(&self, body: Self::Entity) -> Vec<Self::Entity>;
    /// The edges of a body, in the kernel's order.
    fn body_edges(&self, body: Self::Entity) -> Vec<Self::Entity>;
    /// The vertices of a body, in the kernel's order.
    fn body_vertices(&self, body: Self::Entity) -> Vec<Self::Entity>;
    /// The faces at a vertex, in the kernel's order.
    fn vertex_faces(&self, vertex: Self::Entity) -> Vec<Self::Entity>;
    /// The loops an edge lies in, in the kernel's order.
    fn edge_loops(&self, edge: Self::Entity) -> Vec<Self::Entity>;
    /// The edges of a loop, in the kernel's order.
    fn loop_edges(&self, lp: Self::Entity) -> Vec<Self::Entity>;
    /// What an entity is: 1 body, 2 face, 3 edge, 4 vertex, 0 anything else.
    fn entity_kind(&self, entity: Self::Entity) -> i32;
    /// The body an entity belongs to.
    fn entity_body(&self, entity: Self::Entity) -> Option<Self::Entity>;
}

/// The own naming information of an entity: that of the first naming tag on it.
pub fn entity_tag_info(attributes: &AttributeSet) -> Option<&TagInfo> {
    attributes.naming().map(|g| &g.tag_info)
}

/// The second naming information of an entity: that of the first naming tag owned by the
/// entity's first naming-tag attribute.
pub fn entity_lwd_tag_info(attributes: &AttributeSet) -> Option<&TagInfo> {
    let index = attributes
        .attributes
        .iter()
        .position(|a| matches!(a, CustomAttribute::GenericTag(_)))?;
    attributes.owned.get(&index)?.naming().map(|g| &g.tag_info)
}

/// Adds `info` to `list` and gives its index: -1 for no entries, the index of the first
/// equal one already listed, or else the index it is appended at.
pub fn add_tag_info(info: &TagInfo, list: &mut Vec<TagInfo>) -> i32 {
    if info.is_empty() {
        return -1;
    }
    if let Some(i) = list.iter().position(|l| l == info) {
        return i as i32;
    }
    list.push(info.clone());
    list.len() as i32 - 1
}

/// What recipe making runs under: the history the model lives in, a computer for
/// parameter-direction orders, and whether faces are tracked with their bounding edges.
#[derive(Debug)]
pub struct TrackContext<'a, E> {
    /// The history the model lives in; recipe making does not read it.
    pub history_stream: Option<u64>,
    /// The parameter-direction computer to use; without one each vertex uses a new one.
    pub uv_computer: Option<&'a mut FaceUvDataComputer<E>>,
    /// Whether faces are tracked together with their bounding edges.
    pub bounded_face_tracking: bool,
}

impl<E> Default for TrackContext<'_, E> {
    fn default() -> Self {
        Self {
            history_stream: None,
            uv_computer: None,
            bounded_face_tracking: false,
        }
    }
}

impl<'a, E> TrackContext<'a, E> {
    /// A context for the given history.
    pub fn with_history(history_stream: u64) -> Self {
        Self {
            history_stream: Some(history_stream),
            ..Self::default()
        }
    }

    /// Whether faces are tracked together with their bounding edges.
    pub fn enable_bounded_face_tracking(&self) -> bool {
        self.bounded_face_tracking
    }

    /// Sets whether faces are tracked together with their bounding edges.
    pub fn set_enable_bounded_face_tracking(&mut self, on: bool) {
        self.bounded_face_tracking = on;
    }

    /// Sets the parameter-direction computer.
    pub fn set_uv_computer(&mut self, computer: Option<&'a mut FaceUvDataComputer<E>>) {
        self.uv_computer = computer;
    }
}

/// The naming lists and the data made so far while one recipe is built.
#[derive(Debug)]
pub struct RecipeBuild<E: Ord> {
    /// The tag list.
    pub tags: Vec<TagInfo>,
    /// The second list.
    pub lwd_tags: Vec<TagInfo>,
    /// The face data made so far.
    pub faces: BTreeMap<E, FaceRecipeData>,
    /// The edge data made so far.
    pub edges: BTreeMap<E, EdgeRecipeData>,
    /// The vertex data made so far.
    pub vertices: BTreeMap<E, VertexRecipeData>,
}

impl<E: Ord> Default for RecipeBuild<E> {
    fn default() -> Self {
        Self {
            tags: Vec::new(),
            lwd_tags: Vec::new(),
            faces: BTreeMap::new(),
            edges: BTreeMap::new(),
            vertices: BTreeMap::new(),
        }
    }
}

impl<E: Ord> RecipeBuild<E> {
    /// The recipe of the build with `data`.
    fn into_recipe(self, data: RecipeData) -> Recipe {
        Recipe::with(self.tags, self.lwd_tags, Some(data))
    }
}

/// The index of `entity`'s own naming information and, when it has own information, of
/// its second naming information.
fn own_and_lwd<K: TrackingKernel>(
    kernel: &K,
    entity: K::Entity,
    tags: &mut Vec<TagInfo>,
    lwd_tags: &mut Vec<TagInfo>,
) -> Option<(i32, i32)> {
    let attrs = kernel.attributes(entity)?;
    let own = add_tag_info(entity_tag_info(attrs)?, tags);
    let lwd = entity_lwd_tag_info(attrs).map_or(-1, |l| add_tag_info(l, lwd_tags));
    Some((own, lwd))
}

/// Makes the face data of `face` unless it is made already. A face without own naming
/// information gets none. Whether the face has data.
pub fn build_face<K: TrackingKernel>(
    kernel: &K,
    face: K::Entity,
    build: &mut RecipeBuild<K::Entity>,
) -> bool {
    if build.faces.contains_key(&face) {
        return true;
    }
    let Some((own, lwd)) = own_and_lwd(kernel, face, &mut build.tags, &mut build.lwd_tags) else {
        return false;
    };
    build.faces.insert(face, FaceRecipeData::new(own, lwd));
    true
}

/// Makes the edge data of `edge` unless it is made already. Whether the edge has data.
///
/// A neighbour edge (`neighbour`) needs own naming information and gets only its two
/// indexes. Otherwise the edge lists the data of its faces (noting which is
/// `reference_face`) and of its vertices; it needs own naming information or at least
/// one face with data. A closed edge lists its vertices once for each non-planar face it
/// bounds; an open edge lists its start and end.
pub fn build_edge<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut TrackContext<'_, K::Entity>,
    edge: K::Entity,
    neighbour: bool,
    build: &mut RecipeBuild<K::Entity>,
    reference_face: Option<K::Entity>,
) -> bool {
    if build.edges.contains_key(&edge) {
        return true;
    }
    let (own, lwd) =
        own_and_lwd(kernel, edge, &mut build.tags, &mut build.lwd_tags).unwrap_or((-1, -1));
    if neighbour {
        if own == -1 {
            return false;
        }
        build.edges.insert(
            edge,
            EdgeRecipeData::new(own, lwd, -1, Vec::new(), Vec::new()),
        );
        return true;
    }
    let mut faces = Vec::new();
    let mut reference = -1;
    for face in kernel.edge_faces(edge) {
        if build_face(kernel, face, build) {
            faces.push(build.faces[&face].clone());
            if reference == -1 && Some(face) == reference_face {
                reference = faces.len() as i32 - 1;
            }
        }
    }
    if own == -1 && faces.is_empty() {
        return false;
    }
    let mut vertex_list = Vec::new();
    if kernel.edge_is_closed(edge) {
        for face in kernel.edge_faces(edge) {
            if !kernel.face_is_planar(face) {
                vertex_list.extend(kernel.edge_vertices(edge));
            }
        }
    } else {
        vertex_list.push(kernel.edge_start(edge));
        vertex_list.push(kernel.edge_end(edge));
    }
    let mut vertices = Vec::new();
    for vertex in vertex_list {
        if build_vertex(kernel, ctx, vertex, build) {
            vertices.push(build.vertices[&vertex].clone());
        }
    }
    build.edges.insert(
        edge,
        EdgeRecipeData::new(own, lwd, reference, faces, vertices),
    );
    true
}

/// Where the greatest face naming information sits, the first of equal ones: the search
/// moves to a later entry only when the current one is less.
fn greatest_face_index(faces: &[FaceRecipeData], tags: &[TagInfo]) -> usize {
    let n = faces.len();
    let (mut i, mut k) = (0usize, 1usize);
    while i + k < n {
        let a = &tags[faces[i].base.tag_index as usize];
        let b = &tags[faces[i + k].base.tag_index as usize];
        if a.less_than(b) {
            i += k;
            k = 1;
        } else {
            k += 1;
        }
    }
    i
}

/// Makes the vertex data of `vertex` unless it is made already. Whether the vertex has
/// data.
///
/// The vertex lists the data of the faces around it, fan by fan, turned so the face with
/// the greatest naming information comes first; the parameter-direction orders of each
/// non-planar face by its place in that list; and the neighbour data of its edges. It
/// needs own naming information or at least one face with data.
pub fn build_vertex<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut TrackContext<'_, K::Entity>,
    vertex: K::Entity,
    build: &mut RecipeBuild<K::Entity>,
) -> bool {
    if build.vertices.contains_key(&vertex) {
        return true;
    }
    let own = kernel
        .attributes(vertex)
        .and_then(entity_tag_info)
        .map_or(-1, |i| add_tag_info(i, &mut build.tags));
    let mut faces = Vec::new();
    let mut kept = Vec::new();
    for face in kernel.vertex_face_fans(vertex).into_iter().flatten() {
        if build_face(kernel, face, build) {
            faces.push(build.faces[&face].clone());
            kept.push(face);
        }
    }
    if own < 0 && faces.is_empty() {
        return false;
    }
    if faces.len() > 1 {
        let first = greatest_face_index(&faces, &build.tags);
        faces.rotate_left(first);
        kept.rotate_left(first);
    }
    let mut own_computer = FaceUvDataComputer::new();
    let computer = match ctx.uv_computer.as_deref_mut() {
        Some(c) => c,
        None => &mut own_computer,
    };
    let mut uv_orders = BTreeMap::new();
    for (j, &face) in kept.iter().enumerate() {
        if !kernel.face_is_planar(face) {
            let mut uv = UvOrderData::default();
            computer.compute_uv_data_for_vertex(kernel, vertex, face, &mut uv, false);
            uv_orders.insert(j as i32, uv);
        }
    }
    let mut edges = Vec::new();
    for edge in kernel.vertex_edges(vertex) {
        if build_edge(kernel, ctx, edge, true, build, None) {
            edges.push(build.edges[&edge].clone());
        }
    }
    build
        .vertices
        .insert(vertex, VertexRecipeData::new(own, faces, edges, uv_orders));
    true
}

/// Makes the bounded-face data of `face`: its own face data and the data of every edge
/// it is bounded by, skipping seams (edges whose two faces are the same face). A face
/// without own naming information gets none.
pub fn build_bounded_face<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut TrackContext<'_, K::Entity>,
    face: K::Entity,
    tags: &mut Vec<TagInfo>,
    lwd_tags: &mut Vec<TagInfo>,
) -> Option<BoundedFaceRecipeData> {
    let (own, lwd) = own_and_lwd(kernel, face, tags, lwd_tags)?;
    let mut build = RecipeBuild {
        tags: std::mem::take(tags),
        lwd_tags: std::mem::take(lwd_tags),
        ..RecipeBuild::default()
    };
    let mut edges = Vec::new();
    for edge in kernel.face_edges(face) {
        let around = kernel.edge_faces(edge);
        let seam = around.len() == 2 && around[0] == around[1];
        if !seam && build_edge(kernel, ctx, edge, false, &mut build, None) {
            edges.push(build.edges[&edge].clone());
        }
    }
    *tags = build.tags;
    *lwd_tags = build.lwd_tags;
    Some(BoundedFaceRecipeData {
        face: FaceRecipeData::new(own, lwd),
        adjacent_edges: edges,
    })
}

/// A body to make a recipe for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BodyTrackable<E> {
    /// The confidence the caller gives the tracking.
    pub confidence: u32,
    /// The body.
    pub body: Option<E>,
}

/// A face to make a recipe for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FaceTrackable<E> {
    /// The confidence the caller gives the tracking.
    pub confidence: u32,
    /// The face.
    pub face: Option<E>,
}

/// An edge to make a recipe for, seen from a reference face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EdgeTrackable<E> {
    /// The confidence the caller gives the tracking.
    pub confidence: u32,
    /// The edge.
    pub edge: Option<E>,
    /// The reference face, if any.
    pub ref_face: Option<E>,
}

/// A vertex to make a recipe for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VertexTrackable<E> {
    /// The confidence the caller gives the tracking.
    pub confidence: u32,
    /// The vertex.
    pub vertex: Option<E>,
}

macro_rules! trackable_common {
    ($t:ident, $field:ident, $getter:ident) => {
        impl<E: Copy> $t<E> {
            /// The confidence the caller gives the tracking.
            pub fn confidence(&self) -> u32 {
                self.confidence
            }

            /// The entity.
            pub fn $getter(&self) -> Option<E> {
                self.$field
            }
        }

        impl<E> Default for $t<E> {
            fn default() -> Self {
                Self {
                    confidence: 0,
                    $field: None,
                }
            }
        }
    };
}

trackable_common!(BodyTrackable, body, get_body_ptr);
trackable_common!(FaceTrackable, face, get_face_ptr);
trackable_common!(VertexTrackable, vertex, get_vertex_ptr);

impl<E: Copy> BodyTrackable<E> {
    /// A trackable for `body`.
    pub fn new(body: E, confidence: u32) -> Self {
        Self {
            confidence,
            body: Some(body),
        }
    }

    /// The recipe of the body.
    pub fn make_recipe<K: TrackingKernel<Entity = E>>(
        &self,
        kernel: &K,
        ctx: &mut TrackContext<'_, E>,
    ) -> Option<Recipe> {
        BodyTrackerV1.track(kernel, ctx, self)
    }
}

impl<E: Copy> FaceTrackable<E> {
    /// A trackable for `face`.
    pub fn new(face: E, confidence: u32) -> Self {
        Self {
            confidence,
            face: Some(face),
        }
    }

    /// The recipe of the face.
    pub fn make_recipe<K: TrackingKernel<Entity = E>>(
        &self,
        kernel: &K,
        ctx: &mut TrackContext<'_, E>,
    ) -> Option<Recipe> {
        FaceTrackerV1.track(kernel, ctx, self)
    }
}

impl<E: Copy> EdgeTrackable<E> {
    /// A trackable for `edge` seen from `ref_face`.
    pub fn new(edge: E, ref_face: Option<E>, confidence: u32) -> Self {
        Self {
            confidence,
            edge: Some(edge),
            ref_face,
        }
    }

    /// The confidence the caller gives the tracking.
    pub fn confidence(&self) -> u32 {
        self.confidence
    }

    /// The edge.
    pub fn get_edge_ptr(&self) -> Option<E> {
        self.edge
    }

    /// The reference face.
    pub fn get_ref_face_ptr(&self) -> Option<E> {
        self.ref_face
    }

    /// The recipe of the edge.
    pub fn make_recipe<K: TrackingKernel<Entity = E>>(
        &self,
        kernel: &K,
        ctx: &mut TrackContext<'_, E>,
    ) -> Option<Recipe> {
        EdgeTrackerV1.track(kernel, ctx, self)
    }
}

impl<E> Default for EdgeTrackable<E> {
    fn default() -> Self {
        Self {
            confidence: 0,
            edge: None,
            ref_face: None,
        }
    }
}

impl<E: Copy> VertexTrackable<E> {
    /// A trackable for `vertex`.
    pub fn new(vertex: E, confidence: u32) -> Self {
        Self {
            confidence,
            vertex: Some(vertex),
        }
    }

    /// The recipe of the vertex.
    pub fn make_recipe<K: TrackingKernel<Entity = E>>(
        &self,
        kernel: &K,
        ctx: &mut TrackContext<'_, E>,
    ) -> Option<Recipe> {
        VertexTrackerV1.track(kernel, ctx, self)
    }
}

/// Makes the recipes of bodies.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BodyTrackerV1;

impl BodyTrackerV1 {
    /// The recipe of a body: its own naming information in the tag list and its second
    /// naming information, if any, in the second list. A body without own naming
    /// information has no recipe.
    pub fn track<K: TrackingKernel>(
        &self,
        kernel: &K,
        _ctx: &mut TrackContext<'_, K::Entity>,
        trackable: &BodyTrackable<K::Entity>,
    ) -> Option<Recipe> {
        let body = trackable.body?;
        let mut tags = Vec::new();
        let mut lwd_tags = Vec::new();
        let (own, lwd) = own_and_lwd(kernel, body, &mut tags, &mut lwd_tags)?;
        Some(Recipe::with(
            tags,
            lwd_tags,
            Some(RecipeData::Body(BodyRecipeData::new(own, lwd))),
        ))
    }

    /// The bodies of `ctx` that `recipe` matches.
    ///
    /// The recipe's body information is matched against each body's own naming
    /// information, counting every matching entry with positive operation ids only. A body
    /// whose every entry matches, and whose entry count equals the recipe's, is an exact
    /// match with confidence 0. Of the partial matches, a body whose matched primary ids
    /// meet the context's primary operation ids is kept when it meets all of them; one
    /// meeting none is dropped; the rest are kept by their match count. With no exact
    /// match the result is every body meeting all primary operation ids, or if there is
    /// none, every partial match from the fewest matched entries up, each with
    /// confidence 4.
    pub fn match_recipe<K: TrackingKernel>(
        &self,
        kernel: &K,
        ctx: &mut MatchContext<K::Entity>,
        recipe: &Recipe,
    ) -> Vec<BodyTrackable<K::Entity>> {
        let _scope = ReparentOperationIdsScope::new(&ctx.reparent_operation_ids);
        ctx.tag_index_result_map.clear();
        let mut out = Vec::new();
        let Some(RecipeData::Body(body)) = recipe.data() else {
            return out;
        };
        let index = body.base.tag_index;
        if index == -1 {
            return out;
        }
        let Some(recipe_tag) = recipe.get_tags().and_then(|t| t.get(index as usize)) else {
            return out;
        };
        let primary_ops = ctx.primary_body_operation_ids.clone();
        let mut by_count: BTreeMap<i32, Vec<K::Entity>> = BTreeMap::new();
        let mut by_body: BTreeMap<K::Entity, usize> = BTreeMap::new();
        for b in ctx.bodies.clone() {
            let Some(own) = kernel.attributes(b).and_then(entity_tag_info) else {
                continue;
            };
            let mut matched = Vec::new();
            recipe_tag.match_tag_info_into(own, 7, true, &mut matched);
            let n = matched.len();
            if n == 0 {
                continue;
            }
            if n == recipe_tag.get_number_of_tag_data() && n == own.get_number_of_tag_data() {
                out.push(BodyTrackable::new(b, 0));
                continue;
            }
            let mut found: Vec<Vec<u8>> = Vec::new();
            let mut hits = 0usize;
            for entry in &matched {
                let id = entry.get_primary_id().to_vec();
                if found.contains(&id) {
                    continue;
                }
                for op in &primary_ops {
                    if *op == id {
                        hits += 1;
                        found.push(id.clone());
                    }
                }
            }
            if primary_ops.is_empty() || (hits != 0 && hits != primary_ops.len()) {
                by_count.entry(n as i32).or_default().push(b);
            } else if hits != 0 {
                by_body.insert(b, hits);
            }
        }
        if out.is_empty() {
            if !by_body.is_empty() {
                out.extend(by_body.keys().map(|&b| BodyTrackable::new(b, 4)));
            } else {
                out.extend(
                    by_count
                        .values()
                        .flatten()
                        .map(|&b| BodyTrackable::new(b, 4)),
                );
            }
        }
        out
    }
}

/// The host's lookup of naming tags: given naming information, the entities in a
/// history whose naming tags it may match. Matching asks it for candidates instead of
/// visiting every face of every body.
pub trait TagManagerCallback<E> {
    /// The entities in history `hs` whose naming tags may match `info`.
    fn find_entities(&self, hs: Option<u64>, info: &TagInfo) -> Vec<E>;
    /// Further entities in history `hs` that may match `info`, beyond `found`.
    fn find_more_entities(&self, hs: Option<u64>, info: &TagInfo, found: &[E]) -> Vec<E>;
}

/// Adds `e` to `set` unless it is there already.
fn push_unique<E: PartialEq>(set: &mut Vec<E>, e: E) {
    if !set.contains(&e) {
        set.push(e);
    }
}

/// Keeps the entities the host lookup returned that are of `kind`, sit in one of the
/// context's bodies, and are not in `main` yet; they go into `out`.
fn filter_candidates<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut MatchContext<K::Entity>,
    found: Vec<K::Entity>,
    kind: i32,
    main: &[K::Entity],
    out: &mut Vec<K::Entity>,
) {
    for e in found {
        let (body, k) = match ctx.find_entity_info(e) {
            Some(i) => i,
            None => {
                let k = kernel.entity_kind(e);
                let body = kernel.entity_body(e).unwrap_or(e);
                ctx.cache_entity_info(e, (body, k));
                (body, k)
            }
        };
        if k == kind && ctx.get_body_set().contains(&body) && !main.contains(&e) {
            push_unique(out, e);
        }
    }
}

/// The histories the host lookup is asked about: each body's history, or the context's
/// own history when no body has one.
fn lookup_histories<E: Ord + Copy>(ctx: &MatchContext<E>) -> Vec<Option<u64>> {
    if ctx.get_bodies_hs().is_empty() {
        vec![ctx.get_hs()]
    } else {
        ctx.get_bodies_hs().iter().map(|&h| Some(h)).collect()
    }
}

/// The candidates for `info` of `kind` the host lookup gives.
fn collect_candidates<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut MatchContext<K::Entity>,
    callback: &dyn TagManagerCallback<K::Entity>,
    info: &TagInfo,
    kind: i32,
) -> Vec<K::Entity> {
    let mut found = Vec::new();
    for hs in lookup_histories(ctx) {
        found.extend(callback.find_entities(hs, info));
    }
    let mut main = Vec::new();
    filter_candidates(kernel, ctx, found, kind, &[], &mut main);
    main
}

/// Further candidates for `info` of `kind` beyond `main`.
fn collect_more_candidates<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut MatchContext<K::Entity>,
    callback: &dyn TagManagerCallback<K::Entity>,
    info: &TagInfo,
    kind: i32,
    main: &[K::Entity],
) -> Vec<K::Entity> {
    let mut found = Vec::new();
    for hs in lookup_histories(ctx) {
        found.extend(callback.find_more_entities(hs, info, main));
    }
    let mut more = Vec::new();
    filter_candidates(kernel, ctx, found, kind, main, &mut more);
    more
}

/// How `info` matches the own naming information of `entity`: -1 for no match or no
/// information, 0 when every entry of both matches, 1 for a partial match.
pub fn match_score<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut MatchContext<K::Entity>,
    info: &TagInfo,
    entity: K::Entity,
    level: u32,
    positive_only: bool,
) -> i32 {
    let own = match ctx.find_entity_generic_tag_info(entity) {
        Some(i) => i.clone(),
        None => match kernel.attributes(entity).and_then(entity_tag_info) {
            Some(i) => {
                ctx.cache_entity_generic_tag_info(entity, i.clone());
                i.clone()
            }
            None => return -1,
        },
    };
    let stop = info.get_number_of_tag_data() != own.get_number_of_tag_data();
    let n = info.match_tag_info(&own, level, positive_only, stop) as usize;
    if n == 0 {
        return -1;
    }
    if n == info.get_number_of_tag_data() {
        return i32::from(n != own.get_number_of_tag_data());
    }
    1
}

/// Narrows `out` by negative operation ids (local modifiers): results whose own
/// information carries every negative id of `info` are kept, preferring exact and
/// level-5 results; with none of those, the results sharing the smallest of the other
/// negative ids are kept.
fn filter_by_negative_ids<K: TrackingKernel>(
    kernel: &K,
    ctx: &MatchContext<K::Entity>,
    negative: &[i32],
    out: &mut Vec<RichMatchResult<K::Entity>>,
) {
    if ctx.ignore_local_modifer() || negative.is_empty() || out.len() <= 1 {
        return;
    }
    let mut keep = Vec::new();
    let mut by_id: BTreeMap<i32, Vec<RichMatchResult<K::Entity>>> = BTreeMap::new();
    for r in out.iter() {
        let mut theirs = Vec::new();
        if let Some(i) = kernel.attributes(r.entity).and_then(entity_tag_info) {
            i.get_negative_operation_ids(&mut theirs);
        }
        if theirs.len() == negative.len() && negative.iter().all(|n| theirs.contains(n)) {
            keep.push(*r);
        } else {
            for &id in negative[1..].iter().rev() {
                if theirs.contains(&id) {
                    by_id.entry(id).or_default().push(*r);
                }
            }
        }
    }
    if by_id.is_empty() && keep.is_empty() {
        return;
    }
    out.clear();
    let mut strong = false;
    for r in keep {
        if r.confidence & 3 != 0 {
            if !strong {
                out.clear();
                strong = true;
            }
            out.push(r);
        } else if strong {
            out.push(r);
        }
    }
    if !strong && let Some(first) = by_id.into_values().next() {
        out.extend(first);
    }
}

/// The faces of the context that face data `data` of a recipe with tag list `tags`
/// matches: exact matches with confidence 1, partial ones with 4, and level-5 matches
/// with 2, narrowed by negative operation ids. The results are recorded in the context
/// for the face's naming information and reused when asked again.
pub fn match_face_data<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut MatchContext<K::Entity>,
    callback: Option<&dyn TagManagerCallback<K::Entity>>,
    tags: &[TagInfo],
    data: &FaceRecipeData,
) -> Vec<RichMatchResult<K::Entity>> {
    let index = data.base.tag_index;
    if index < 0 {
        return Vec::new();
    }
    let Some(info) = tags.get(index as usize) else {
        return Vec::new();
    };
    if let Some(cached) = ctx.find_tag_info_result_map(info) {
        return cached.to_vec();
    }
    let mut negative = Vec::new();
    info.get_negative_operation_ids(&mut negative);
    let main = match callback {
        None => {
            let mut faces = Vec::new();
            for b in ctx.get_bodies().to_vec() {
                for f in kernel.body_faces(b) {
                    push_unique(&mut faces, f);
                }
            }
            faces
        }
        Some(cb) => collect_candidates(kernel, ctx, cb, info, 2),
    };
    let result = |entity, confidence| RichMatchResult { entity, confidence };
    let mut exact = Vec::new();
    let mut partial = Vec::new();
    for &f in &main {
        let Some(own) = kernel.attributes(f).and_then(entity_tag_info) else {
            continue;
        };
        if callback.is_some() && own.get_number_of_tag_data() != info.get_number_of_tag_data() {
            partial.push(result(f, 4));
        }
        match match_score(kernel, ctx, info, f, 7, true) {
            0 => exact.push(result(f, 1)),
            s if s > 0 => partial.push(result(f, 4)),
            _ => {}
        }
    }
    let mut more = Vec::new();
    if exact.is_empty() {
        if let Some(cb) = callback {
            more = collect_more_candidates(kernel, ctx, cb, info, 2, &main);
        }
        for &f in &more {
            if kernel.attributes(f).and_then(entity_tag_info).is_none() {
                continue;
            }
            match match_score(kernel, ctx, info, f, 7, true) {
                0 => exact.push(result(f, 1)),
                s if s > 0 => partial.push(result(f, 4)),
                _ => {}
            }
        }
    }
    let mut out = Vec::new();
    if exact.is_empty() {
        out = partial;
        for &f in main.iter().chain(more.iter()) {
            if let Some(own) = kernel.attributes(f).and_then(entity_tag_info)
                && info.match_tag_info(own, 5, true, false) > 0
            {
                out.push(result(f, 2));
            }
        }
        filter_by_negative_ids(kernel, ctx, &negative, &mut out);
    } else if !negative.is_empty() {
        out = exact;
        filter_by_negative_ids(kernel, ctx, &negative, &mut out);
    } else {
        if exact.len() > 1 {
            for r in &exact {
                if match_score(kernel, ctx, info, r.entity, 7, false) == 0 {
                    out.push(*r);
                }
            }
        }
        if out.is_empty() {
            out.extend(exact.iter().map(|r| result(r.entity, 1)));
        }
    }
    if !info.is_empty() {
        ctx.record_tag_info_result_map(info, &out);
    }
    out
}
/// A result for `entity` with `confidence`.
fn rich<E>(entity: E, confidence: u32) -> RichMatchResult<E> {
    RichMatchResult { entity, confidence }
}

/// The first result for `entity` in `list`.
fn find_result<E: PartialEq + Copy>(
    list: &[RichMatchResult<E>],
    entity: E,
) -> Option<RichMatchResult<E>> {
    list.iter().find(|r| r.entity == entity).copied()
}

/// The entities of `list`, in order.
fn entities<E: Copy>(list: &[RichMatchResult<E>]) -> Vec<E> {
    list.iter().map(|r| r.entity).collect()
}

/// Removes repeats that follow each other, keeping the first.
fn unique_adjacent<E: PartialEq>(list: &mut Vec<E>) {
    list.dedup();
}

/// The vertices shared by an edge of `a` and a different edge of `b`, each once, in the
/// order found.
fn common_vertices<K: TrackingKernel>(
    kernel: &K,
    a: &[K::Entity],
    b: &[K::Entity],
) -> Vec<K::Entity> {
    let mut out = Vec::new();
    for &ea in a {
        for &eb in b {
            if ea == eb {
                continue;
            }
            let va = kernel.edge_vertices(ea);
            let vb = kernel.edge_vertices(eb);
            for v in va {
                if vb.contains(&v) && !out.contains(&v) {
                    out.push(v);
                }
            }
        }
    }
    out
}

/// The candidates the own naming information at `index` of `tags` gives for entities of
/// `kind` (3 edges, 4 vertices): exact matches with confidence 1, or, with none, the
/// partial ones with 4 followed by the level-5 matches with `loose`.
fn own_candidates<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut MatchContext<K::Entity>,
    callback: Option<&dyn TagManagerCallback<K::Entity>>,
    info: &TagInfo,
    kind: i32,
    loose: u32,
) -> Vec<RichMatchResult<K::Entity>> {
    let main = match callback {
        Some(cb) => collect_candidates(kernel, ctx, cb, info, kind),
        None if kind == 3 => {
            let mut all = Vec::new();
            for b in ctx.get_bodies().to_vec() {
                all.extend(kernel.body_edges(b));
            }
            all
        }
        None => {
            let mut all: Vec<K::Entity> = ctx
                .candidate_entities
                .iter()
                .copied()
                .filter(|&e| kernel.entity_kind(e) == 4)
                .collect();
            if all.is_empty() {
                for b in ctx.get_bodies().to_vec() {
                    all.extend(kernel.body_vertices(b));
                }
            }
            all
        }
    };
    let mut exact = Vec::new();
    let mut partial = Vec::new();
    for &e in &main {
        match match_score(kernel, ctx, info, e, 7, false) {
            0 => exact.push(rich(e, 1)),
            s if s > 0 => partial.push(rich(e, 4)),
            _ => {}
        }
    }
    if exact.is_empty() {
        exact = partial;
        for &e in &main {
            if find_result(&exact, e).is_none() && match_score(kernel, ctx, info, e, 5, false) >= 0
            {
                exact.push(rich(e, loose));
            }
        }
    }
    exact
}

/// The edges of the context that edge data `data` of a recipe with tag list `tags`
/// matches. The edge's own naming information gives the first candidates; the faces and
/// vertices next to it narrow them. When the faces next to the edge are matched, the
/// results for the reference face go into `extra`. The results are recorded in the
/// context for the edge's tag index and reused when asked again.
pub fn match_edge_data<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut MatchContext<K::Entity>,
    callback: Option<&dyn TagManagerCallback<K::Entity>>,
    tags: &[TagInfo],
    data: &EdgeRecipeData,
    extra: &mut Vec<RichMatchResult<K::Entity>>,
) -> Vec<RichMatchResult<K::Entity>> {
    let index = data.base.tag_index;
    if let Some(cached) = ctx.find_tag_index_result_map(index) {
        return cached.to_vec();
    }
    let mut out = Vec::new();
    let mut cands = Vec::new();
    let mut own_has_entries = false;
    if index != -1 {
        let Some(info) = tags.get(index as usize) else {
            return out;
        };
        own_has_entries = !info.is_empty();
        cands = own_candidates(kernel, ctx, callback, info, 3, 1);
    }
    let faces = &data.adjacent_faces;
    if cands.len() == 1 {
        out.push(cands[0]);
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    if faces.is_empty() {
        out = cands;
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    if cands.is_empty() && own_has_entries && faces.len() < 2 {
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    let mut list: Vec<RichMatchResult<K::Entity>> = Vec::new();
    if faces.len() == 1 {
        list = cands.clone();
        if list.is_empty() {
            let found = match_face_data(kernel, ctx, callback, tags, &faces[0]);
            for r in &found {
                for x in kernel.face_edges(r.entity) {
                    if find_result(&list, x).is_none() {
                        list.push(rich(x, 0));
                    }
                }
            }
            if data.reference_face == 0 {
                *extra = found;
            }
        }
    } else {
        let first = match_face_data(kernel, ctx, callback, tags, &faces[0]);
        if data.reference_face == 0 {
            *extra = first.clone();
        }
        let mut second = Vec::new();
        if !first.is_empty() {
            second = match_face_data(kernel, ctx, callback, tags, &faces[1]);
            if data.reference_face == 1 {
                *extra = second.clone();
            }
        }
        if !first.is_empty() && !second.is_empty() {
            let mut common = BTreeSet::new();
            for f0 in &first {
                fill_face_edges(kernel, ctx, f0.entity);
                for f1 in &second {
                    if f0.entity == f1.entity {
                        continue;
                    }
                    fill_face_edges(kernel, ctx, f1.entity);
                    let other = ctx.find_face_edges(f1.entity).clone();
                    let own = ctx.find_face_edges(f0.entity).clone();
                    common.extend(own.intersection(&other).copied());
                }
            }
            if common.len() == 1 {
                let only = *common.iter().next().expect("one edge");
                if cands.len() < 2 {
                    out.push(rich(only, 1));
                    ctx.record_tag_index_result_map(index, &out);
                    return out;
                }
                if let Some(c) = find_result(&cands, only) {
                    out.push(c);
                    ctx.record_tag_index_result_map(index, &out);
                    return out;
                }
            } else if cands.len() < 2 {
                list.extend(common.iter().map(|&e| rich(e, 1)));
            } else {
                for c in &cands {
                    if common.contains(&c.entity) {
                        list.push(*c);
                    }
                }
            }
        }
    }
    if list.len() < 2 {
        if let Some(&first) = list.first() {
            out.push(first);
        }
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    let verts = &data.adjacent_vertices;
    if verts.is_empty() {
        let first = match_face_data(kernel, ctx, callback, tags, &faces[0]);
        list.clear();
        for c in &cands {
            for f in kernel.edge_faces(c.entity) {
                if find_result(&first, f).is_some() {
                    list.push(*c);
                }
            }
        }
        if let Some(&first) = list.first() {
            out.push(first);
        }
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    if verts.len() == 1 {
        let closed: Vec<_> = list
            .iter()
            .copied()
            .filter(|r| kernel.edge_is_closed(r.entity))
            .collect();
        if !closed.is_empty() {
            list = closed.clone();
        }
        if closed.len() < 2 {
            out = list;
            ctx.record_tag_index_result_map(index, &out);
            return out;
        }
    }
    let mut at_start: Vec<K::Entity> = Vec::new();
    let mut at_end: Vec<K::Entity> = Vec::new();
    let mut rest: Vec<K::Entity> = Vec::new();
    for (i, vd) in verts.iter().enumerate() {
        let found = entities(&match_vertex_data(kernel, ctx, callback, tags, vd));
        match i {
            0 => at_start.extend(found),
            1 => at_end.extend(found),
            _ => rest.extend(found),
        }
    }
    unique_adjacent(&mut at_start);
    unique_adjacent(&mut at_end);
    let mut touch_start: Vec<K::Entity> = Vec::new();
    let mut touch_end: Vec<K::Entity> = Vec::new();
    let mut touching: Vec<RichMatchResult<K::Entity>> = Vec::new();
    for &a in &at_start.clone() {
        rest.push(a);
        if !at_end.contains(&a) {
            for &b in &at_end.clone() {
                if at_start.contains(&b) {
                    continue;
                }
                rest.push(b);
                for r in &list {
                    let (s, e) = (kernel.edge_start(r.entity), kernel.edge_end(r.entity));
                    if s == a && e == b {
                        out.push(rich(r.entity, r.confidence | 8));
                    } else if s == a || e == a {
                        touch_start.push(r.entity);
                        touching.push(rich(r.entity, r.confidence | 0x10));
                    } else if e == b || s == b {
                        touch_end.push(r.entity);
                        touching.push(rich(r.entity, r.confidence | 0x10));
                    }
                }
            }
        }
        at_end.retain(|&x| x != a);
    }
    unique_adjacent(&mut rest);
    if out.is_empty() {
        if let (Some(&e1), Some(&e2)) = (touch_start.first(), touch_end.first()) {
            for lp in kernel.edge_loops(e1) {
                let edges = kernel.loop_edges(lp);
                let has1 = edges.contains(&e1);
                let has2 = edges.contains(&e2);
                let mut in_loop = Vec::new();
                for &x in &edges {
                    for r in &list {
                        if r.entity == x {
                            in_loop.push(rich(r.entity, r.confidence | 0x10));
                        }
                    }
                }
                if has1 && has2 {
                    for r in in_loop {
                        if find_result(&touching, r.entity).is_none() {
                            touching.push(r);
                        }
                    }
                    break;
                }
            }
        }
        if !touching.is_empty() {
            out = touching;
        } else {
            let mut by_count: BTreeMap<usize, Vec<RichMatchResult<K::Entity>>> = BTreeMap::new();
            for r in &list {
                let vs = kernel.edge_vertices(r.entity);
                let n = rest.iter().filter(|x| vs.contains(x)).count();
                by_count.entry(n).or_default().push(*r);
            }
            if let Some((_, best)) = by_count.into_iter().next_back() {
                out = best;
            }
        }
    }
    ctx.record_tag_index_result_map(index, &out);
    out
}

/// Fills the context's edge set for `face` from the kernel when it is empty.
fn fill_face_edges<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut MatchContext<K::Entity>,
    face: K::Entity,
) {
    if ctx.find_face_edges(face).is_empty() {
        let edges = kernel.face_edges(face);
        ctx.find_face_edges(face).extend(edges);
    }
}

/// How one candidate vertex is chosen when it is the only one left: with fewer than two
/// candidates it is taken with confidence 0, otherwise its own candidate result is taken
/// when there is one.
fn choose_single<E: PartialEq + Copy>(
    cands: &[RichMatchResult<E>],
    vertex: E,
    out: &mut Vec<RichMatchResult<E>>,
) {
    if cands.len() < 2 {
        out.push(rich(vertex, 0));
    } else if let Some(c) = find_result(cands, vertex) {
        out.push(c);
    }
}

/// The vertices of the context that vertex data `data` of a recipe with tag list `tags`
/// matches. The vertex's own naming information gives the first candidates; the edges it
/// is referenced from, the faces next to it and its parameter-direction orders narrow
/// them. The results are recorded in the context for the vertex's tag index and reused
/// when asked again.
pub fn match_vertex_data<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut MatchContext<K::Entity>,
    callback: Option<&dyn TagManagerCallback<K::Entity>>,
    tags: &[TagInfo],
    data: &VertexRecipeData,
) -> Vec<RichMatchResult<K::Entity>> {
    let index = data.base.tag_index;
    if let Some(cached) = ctx.find_tag_index_result_map(index) {
        return cached.to_vec();
    }
    let mut out = Vec::new();
    let mut cands = Vec::new();
    if index != -1 {
        let Some(info) = tags.get(index as usize) else {
            return out;
        };
        cands = own_candidates(kernel, ctx, callback, info, 4, 4);
    }
    if cands.len() == 1 {
        out.push(cands[0]);
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    let refs = &data.reference_edges;
    let mut lists = Vec::new();
    for r in refs {
        let mut unused = Vec::new();
        let found = match_edge_data(kernel, ctx, callback, tags, r, &mut unused);
        if !found.is_empty() {
            lists.push(found);
        }
    }
    if lists.len() == 1 {
        for r in &lists[0] {
            for v in kernel.edge_vertices(r.entity) {
                cands.push(rich(v, 1));
            }
        }
    } else if lists.len() >= 2 {
        let first = entities(&lists[0]);
        let shared = common_vertices(kernel, &first, &entities(&lists[1]));
        cands.clear();
        let chosen = if lists.len() == 2 {
            shared
        } else {
            let mut more = Vec::new();
            for l in &lists[2..] {
                for z in common_vertices(kernel, &first, &entities(l)) {
                    if shared.is_empty() || shared.contains(&z) {
                        more.push(z);
                    }
                }
            }
            if more.is_empty() { shared } else { more }
        };
        cands.extend(chosen.into_iter().map(|v| rich(v, 1)));
    }
    if cands.len() == 1 {
        out.push(cands[0]);
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    let faces = &data.adjacent_faces;
    if faces.is_empty() {
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    if faces.len() < 2 && cands.len() < 2 && index != -1 && !refs.is_empty() {
        out = cands;
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    let mut by_face: BTreeMap<i32, BTreeSet<K::Entity>> = BTreeMap::new();
    for (k, fd) in faces.iter().enumerate() {
        let found: BTreeSet<_> = match_face_data(kernel, ctx, callback, tags, fd)
            .iter()
            .map(|r| r.entity)
            .collect();
        if !found.is_empty() {
            by_face.insert(k as i32, found);
        }
    }
    if by_face.is_empty() {
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    if faces.len() > 1 && by_face.len() < 2 {
        out = cands;
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    let mut allowed: Vec<K::Entity> = ctx
        .candidate_entities
        .iter()
        .copied()
        .filter(|&e| kernel.entity_kind(e) == 4)
        .collect();
    if allowed.is_empty() {
        allowed = entities(&cands);
    }
    let mut neighbours: BTreeMap<K::Entity, Vec<K::Entity>> = BTreeMap::new();
    let mut picked: Vec<K::Entity> = Vec::new();
    let first_set = by_face.values().next().expect("one face set").clone();
    for &f in &first_set {
        for x in kernel.face_vertices(f) {
            let mut around = kernel.vertex_faces(x);
            around.retain(|&g| g != f);
            if around.len() > 1 {
                neighbours.entry(x).or_insert(around);
            }
            if !picked.contains(&x) {
                if allowed.is_empty() {
                    picked.push(x);
                } else {
                    for &c in &allowed {
                        if c == x {
                            picked.push(x);
                        }
                    }
                }
            }
        }
    }
    if picked.is_empty() {
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    if picked.len() == 1 {
        choose_single(&cands, picked[0], &mut out);
        ctx.record_tag_index_result_map(index, &out);
        return out;
    }
    let wide = by_face.len() > 2;
    for set in by_face.values().skip(1) {
        let mut seen = BTreeSet::new();
        let mut closing: Vec<K::Entity> = Vec::new();
        let mut here: Vec<K::Entity> = Vec::new();
        for &f in set {
            for x in kernel.face_vertices(f) {
                if wide
                    && !seen.contains(&x)
                    && let Some(around) = neighbours.get_mut(&x)
                    && let Some(pos) = around.iter().position(|&g| g == f)
                {
                    seen.insert(x);
                    around.remove(pos);
                    if around.is_empty() && !closing.contains(&x) {
                        closing.push(x);
                    }
                }
                if !here.contains(&x) && (allowed.is_empty() || allowed.contains(&x)) {
                    here.push(x);
                }
            }
        }
        if !closing.is_empty() {
            picked = closing;
        }
        let kept: Vec<K::Entity> = picked
            .iter()
            .copied()
            .filter(|p| here.contains(p))
            .collect();
        if kept.len() == 1 {
            choose_single(&cands, kept[0], &mut out);
            ctx.record_tag_index_result_map(index, &out);
            return out;
        }
        if !kept.is_empty() {
            picked = kept;
        }
    }
    let mut sorted = picked;
    sorted.sort();
    sorted.dedup();
    let mut use_orders = !data.uv_orders.is_empty();
    if use_orders {
        let mut local = FaceUvDataComputer::new();
        let computer = match ctx.uv_computer.as_mut() {
            Some(c) => c,
            None => &mut local,
        };
        let mut counts: BTreeMap<K::Entity, usize> = BTreeMap::new();
        let mut by_code: BTreeMap<i32, Vec<K::Entity>> = BTreeMap::new();
        for &l in &sorted {
            for (k, set) in &by_face {
                let Some(stored) = data.uv_orders.get(k) else {
                    continue;
                };
                for &f in set {
                    let mut computed = UvOrderData::default();
                    computer.compute_uv_data_for_vertex(kernel, l, f, &mut computed, false);
                    let (fits, code) = stored.compare_with_computed(&computed);
                    if fits {
                        if code == 1 {
                            *counts.entry(l).or_insert(0) += 1;
                        } else {
                            by_code.entry(code).or_default().push(l);
                        }
                    }
                }
            }
        }
        if !counts.is_empty() {
            for (&l, &n) in &counts {
                if n == data.uv_orders.len() {
                    out.push(rich(l, 1));
                }
            }
            if out.is_empty() {
                out.extend(counts.keys().map(|&l| rich(l, 1)));
            }
        } else if let Some((_, best)) = by_code.into_iter().next() {
            out.extend(best.into_iter().map(|l| rich(l, 0)));
        } else {
            use_orders = false;
        }
    }
    if !use_orders {
        if sorted.len() == 1 {
            if cands.len() < 2 {
                out.push(rich(sorted[0], 1));
            } else if let Some(c) = find_result(&cands, sorted[0]) {
                out.push(c);
            }
        } else if sorted.len() < 2 || cands.len() < 2 {
            out.extend(sorted.iter().map(|&l| rich(l, 0)));
        } else {
            for &l in &sorted {
                if let Some(c) = find_result(&cands, l) {
                    out.push(c);
                }
            }
        }
    }
    ctx.record_tag_index_result_map(index, &out);
    out
}

/// The faces of the context that bounded face data `data` matches. The face part gives
/// the candidates; with several, each candidate face is scored by how many of its edges
/// (seams left out) match a different bounding edge of the recipe, and the face with the
/// most such edges, and of those the fewest others, is taken: with confidence 8 when
/// every bounding edge was met, otherwise 0x10.
pub fn match_bounded_face_data<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut MatchContext<K::Entity>,
    callback: Option<&dyn TagManagerCallback<K::Entity>>,
    tags: &[TagInfo],
    data: &BoundedFaceRecipeData,
) -> Vec<RichMatchResult<K::Entity>> {
    let faces = match_face_data(kernel, ctx, callback, tags, &data.face);
    if faces.len() < 2 || data.adjacent_edges.is_empty() {
        return faces;
    }
    let mut lists = Vec::new();
    for e in &data.adjacent_edges {
        let mut unused = Vec::new();
        let found = match_edge_data(kernel, ctx, callback, tags, e, &mut unused);
        if !found.is_empty() {
            lists.push(found);
        }
    }
    if lists.is_empty() {
        return faces;
    }
    let mut by_hits: BTreeMap<i32, BTreeMap<i32, K::Entity>> = BTreeMap::new();
    for f in &faces {
        let edges: Vec<K::Entity> = kernel
            .face_edges(f.entity)
            .into_iter()
            .filter(|&e| !is_seam(kernel, e))
            .collect();
        let mut used = BTreeSet::new();
        let mut hits = 0i32;
        for &e in &edges {
            for (i, l) in lists.iter().enumerate() {
                if used.contains(&i) {
                    continue;
                }
                if find_result(l, e).is_some() {
                    hits += 1;
                    used.insert(i);
                    break;
                }
            }
        }
        let misses = edges.len() as i32 - hits;
        by_hits
            .entry(hits)
            .or_default()
            .entry(misses)
            .or_insert(f.entity);
    }
    let mut out = Vec::new();
    if let Some((&hits, inner)) = by_hits.iter().next_back()
        && let Some((_, &face)) = inner.iter().next()
    {
        let confidence = if hits as usize == data.adjacent_edges.len() {
            8
        } else {
            0x10
        };
        out.push(rich(face, confidence));
    }
    out
}

/// Whether an edge is a seam: it bounds exactly two faces, and they are the same face.
fn is_seam<K: TrackingKernel>(kernel: &K, edge: K::Entity) -> bool {
    let faces = kernel.edge_faces(edge);
    faces.len() == 2 && faces[0] == faces[1]
}

/// Makes the recipes of faces.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FaceTrackerV1;

impl FaceTrackerV1 {
    /// The faces of the context the recipe's face or bounded face data matches, each with
    /// the confidence of its match. The reparent operation ids of the context apply while
    /// matching, and the results recorded per tag index are cleared first.
    pub fn match_recipe<K: TrackingKernel>(
        &self,
        kernel: &K,
        ctx: &mut MatchContext<K::Entity>,
        callback: Option<&dyn TagManagerCallback<K::Entity>>,
        recipe: &Recipe,
    ) -> Vec<FaceTrackable<K::Entity>> {
        let _scope = ReparentOperationIdsScope::new(&ctx.reparent_operation_ids);
        ctx.tag_index_result_map.clear();
        let tags = recipe.get_tags().cloned().unwrap_or_default();
        let found = match recipe.data() {
            Some(RecipeData::Face(f)) => match_face_data(kernel, ctx, callback, &tags, f),
            Some(RecipeData::BoundedFace(b)) => {
                match_bounded_face_data(kernel, ctx, callback, &tags, b)
            }
            _ => Vec::new(),
        };
        found
            .into_iter()
            .map(|r| FaceTrackable::new(r.entity, r.confidence))
            .collect()
    }

    /// The recipe of a face: with bounded-face tracking on, the face with its bounding
    /// edges; otherwise its own and second naming information. A face without own naming
    /// information has no recipe.
    pub fn track<K: TrackingKernel>(
        &self,
        kernel: &K,
        ctx: &mut TrackContext<'_, K::Entity>,
        trackable: &FaceTrackable<K::Entity>,
    ) -> Option<Recipe> {
        let face = trackable.face?;
        let mut tags = Vec::new();
        let mut lwd_tags = Vec::new();
        let data = if ctx.enable_bounded_face_tracking() {
            RecipeData::BoundedFace(build_bounded_face(
                kernel,
                ctx,
                face,
                &mut tags,
                &mut lwd_tags,
            )?)
        } else {
            let (own, lwd) = own_and_lwd(kernel, face, &mut tags, &mut lwd_tags)?;
            RecipeData::Face(FaceRecipeData::new(own, lwd))
        };
        Some(Recipe::with(tags, lwd_tags, Some(data)))
    }
}

/// Makes the recipes of edges.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EdgeTrackerV1;

impl EdgeTrackerV1 {
    /// The edges of the context the recipe's edge data matches. Each comes with the face
    /// it is seen from: the only face matched for the recipe's reference face, or, with
    /// several, the first face of the edge among them.
    pub fn match_recipe<K: TrackingKernel>(
        &self,
        kernel: &K,
        ctx: &mut MatchContext<K::Entity>,
        callback: Option<&dyn TagManagerCallback<K::Entity>>,
        recipe: &Recipe,
    ) -> Vec<EdgeTrackable<K::Entity>> {
        let _scope = ReparentOperationIdsScope::new(&ctx.reparent_operation_ids);
        ctx.tag_index_result_map.clear();
        let Some(RecipeData::Edge(data)) = recipe.data() else {
            return Vec::new();
        };
        let tags = recipe.get_tags().cloned().unwrap_or_default();
        let mut extra = Vec::new();
        let found = match_edge_data(kernel, ctx, callback, &tags, data, &mut extra);
        found
            .into_iter()
            .map(|r| {
                let ref_face = match extra.len() {
                    1 => Some(extra[0].entity),
                    n if n > 1 => kernel
                        .edge_faces(r.entity)
                        .into_iter()
                        .find(|&f| find_result(&extra, f).is_some()),
                    _ => None,
                };
                EdgeTrackable::new(r.entity, ref_face, r.confidence)
            })
            .collect()
    }

    /// The recipe of an edge seen from the trackable's reference face.
    pub fn track<K: TrackingKernel>(
        &self,
        kernel: &K,
        ctx: &mut TrackContext<'_, K::Entity>,
        trackable: &EdgeTrackable<K::Entity>,
    ) -> Option<Recipe> {
        let edge = trackable.edge?;
        let mut build = RecipeBuild::default();
        if !build_edge(kernel, ctx, edge, false, &mut build, trackable.ref_face) {
            return None;
        }
        let data = build.edges[&edge].clone();
        Some(build.into_recipe(RecipeData::Edge(data)))
    }
}

/// The tracker that reads a recipe of one kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ITracker {
    /// Faces and bounded faces.
    Face(FaceTrackerV1),
    /// Edges.
    Edge(EdgeTrackerV1),
    /// Vertices.
    Vertex(VertexTrackerV1),
    /// Bodies.
    Body(BodyTrackerV1),
}

impl Recipe {
    /// The tracker for this recipe's data, chosen by the data's kind name; none without
    /// data.
    pub fn make_tracker(&self) -> Option<ITracker> {
        match self.data()?.name() {
            "face_recipe_data" | "bounded_face_recipe_data" => Some(ITracker::Face(FaceTrackerV1)),
            "edge_recipe_data" => Some(ITracker::Edge(EdgeTrackerV1)),
            "vertex_recipe_data" => Some(ITracker::Vertex(VertexTrackerV1)),
            "body_recipe_data" => Some(ITracker::Body(BodyTrackerV1)),
            _ => None,
        }
    }
}

/// Which faces of an edge recipe [`match_edge_face_groups`] matches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeFaceGroup {
    /// One group per face next to the edge (code 0).
    EdgeFaces,
    /// One group per vertex of the edge, holding the faces at that vertex (any other code).
    VertexFaces,
}

impl EdgeFaceGroup {
    /// The group kind a code stands for.
    pub fn from_code(code: i32) -> Self {
        if code == 0 {
            Self::EdgeFaces
        } else {
            Self::VertexFaces
        }
    }
}

/// Matches the faces an edge recipe describes, one group of found faces per face (or per
/// vertex) in recipe order. `groups` is cleared first; a recipe without edge data leaves
/// it empty.
pub fn match_edge_face_groups<K: TrackingKernel>(
    kernel: &K,
    ctx: &mut MatchContext<K::Entity>,
    callback: Option<&dyn TagManagerCallback<K::Entity>>,
    recipe: &Recipe,
    group: EdgeFaceGroup,
    groups: &mut Vec<Vec<K::Entity>>,
) {
    groups.clear();
    let _scope = ReparentOperationIdsScope::new(&ctx.reparent_operation_ids);
    ctx.tag_index_result_map.clear();
    let Some(RecipeData::Edge(data)) = recipe.data() else {
        return;
    };
    let tags = recipe.get_tags().cloned().unwrap_or_default();
    let matched =
        |ctx: &mut MatchContext<K::Entity>, face: &FaceRecipeData, out: &mut Vec<K::Entity>| {
            out.extend(
                match_face_data(kernel, ctx, callback, &tags, face)
                    .into_iter()
                    .map(|r| r.entity),
            );
        };
    match group {
        EdgeFaceGroup::EdgeFaces => {
            for face in &data.adjacent_faces {
                let mut g = Vec::new();
                matched(ctx, face, &mut g);
                groups.push(g);
            }
        }
        EdgeFaceGroup::VertexFaces => {
            for vertex in &data.adjacent_vertices {
                let mut g = Vec::new();
                for face in &vertex.adjacent_faces {
                    matched(ctx, face, &mut g);
                }
                groups.push(g);
            }
        }
    }
}

/// Makes the recipes of vertices.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct VertexTrackerV1;

impl VertexTrackerV1 {
    /// The vertices of the context the recipe's vertex data matches, each with the
    /// confidence of its match.
    pub fn match_recipe<K: TrackingKernel>(
        &self,
        kernel: &K,
        ctx: &mut MatchContext<K::Entity>,
        callback: Option<&dyn TagManagerCallback<K::Entity>>,
        recipe: &Recipe,
    ) -> Vec<VertexTrackable<K::Entity>> {
        let _scope = ReparentOperationIdsScope::new(&ctx.reparent_operation_ids);
        ctx.tag_index_result_map.clear();
        let Some(RecipeData::Vertex(data)) = recipe.data() else {
            return Vec::new();
        };
        let tags = recipe.get_tags().cloned().unwrap_or_default();
        match_vertex_data(kernel, ctx, callback, &tags, data)
            .into_iter()
            .map(|r| VertexTrackable::new(r.entity, r.confidence))
            .collect()
    }

    /// The recipe of a vertex.
    pub fn track<K: TrackingKernel>(
        &self,
        kernel: &K,
        ctx: &mut TrackContext<'_, K::Entity>,
        trackable: &VertexTrackable<K::Entity>,
    ) -> Option<Recipe> {
        let vertex = trackable.vertex?;
        let mut build = RecipeBuild::default();
        if !build_vertex(kernel, ctx, vertex, &mut build) {
            return None;
        }
        let data = build.vertices[&vertex].clone();
        Some(build.into_recipe(RecipeData::Vertex(data)))
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::recipe_data::BaseRecipeData;
    use crate::tags::{GenericTagAttribDef, TagData};

    /// A small model: entities are numbers; adjacency is given by tables.
    #[derive(Default)]
    pub struct Model {
        pub attrs: BTreeMap<u32, AttributeSet>,
        pub edge_faces: BTreeMap<u32, Vec<u32>>,
        pub edge_verts: BTreeMap<u32, (u32, u32)>,
        pub closed: Vec<u32>,
        pub planar: Vec<u32>,
        pub face_edges: BTreeMap<u32, Vec<u32>>,
        pub face_verts: BTreeMap<u32, Vec<u32>>,
        pub params: BTreeMap<(u32, u32), (f64, f64)>,
        pub vertex_edges: BTreeMap<u32, Vec<u32>>,
        pub fans: BTreeMap<u32, Vec<Vec<u32>>>,
        pub body_faces: BTreeMap<u32, Vec<u32>>,
        pub body_edges: BTreeMap<u32, Vec<u32>>,
        pub body_verts: BTreeMap<u32, Vec<u32>>,
        pub vertex_faces: BTreeMap<u32, Vec<u32>>,
        pub edge_loops: BTreeMap<u32, Vec<u32>>,
        pub loop_edges: BTreeMap<u32, Vec<u32>>,
        pub kinds: BTreeMap<u32, i32>,
        pub bodies: BTreeMap<u32, u32>,
    }

    impl UvKernel for Model {
        type Entity = u32;
        fn face_vertices(&self, f: u32) -> Vec<u32> {
            self.face_verts.get(&f).cloned().unwrap_or_default()
        }
        fn vertex_param_on_face(&self, v: u32, f: u32) -> Option<(f64, f64)> {
            self.params.get(&(v, f)).copied()
        }
    }

    impl TrackingKernel for Model {
        fn attributes(&self, e: u32) -> Option<&AttributeSet> {
            self.attrs.get(&e)
        }
        fn edge_faces(&self, e: u32) -> Vec<u32> {
            self.edge_faces.get(&e).cloned().unwrap_or_default()
        }
        fn edge_vertices(&self, e: u32) -> Vec<u32> {
            self.edge_verts
                .get(&e)
                .map(|&(a, b)| if a == b { vec![a] } else { vec![a, b] })
                .unwrap_or_default()
        }
        fn edge_start(&self, e: u32) -> u32 {
            self.edge_verts[&e].0
        }
        fn edge_end(&self, e: u32) -> u32 {
            self.edge_verts[&e].1
        }
        fn edge_is_closed(&self, e: u32) -> bool {
            self.closed.contains(&e)
        }
        fn face_is_planar(&self, f: u32) -> bool {
            self.planar.contains(&f)
        }
        fn face_edges(&self, f: u32) -> Vec<u32> {
            self.face_edges.get(&f).cloned().unwrap_or_default()
        }
        fn vertex_edges(&self, v: u32) -> Vec<u32> {
            self.vertex_edges.get(&v).cloned().unwrap_or_default()
        }
        fn vertex_face_fans(&self, v: u32) -> Vec<Vec<u32>> {
            self.fans.get(&v).cloned().unwrap_or_default()
        }
        fn body_faces(&self, b: u32) -> Vec<u32> {
            self.body_faces.get(&b).cloned().unwrap_or_default()
        }
        fn body_edges(&self, b: u32) -> Vec<u32> {
            self.body_edges.get(&b).cloned().unwrap_or_default()
        }
        fn body_vertices(&self, b: u32) -> Vec<u32> {
            self.body_verts.get(&b).cloned().unwrap_or_default()
        }
        fn vertex_faces(&self, v: u32) -> Vec<u32> {
            self.vertex_faces.get(&v).cloned().unwrap_or_default()
        }
        fn edge_loops(&self, e: u32) -> Vec<u32> {
            self.edge_loops.get(&e).cloned().unwrap_or_default()
        }
        fn loop_edges(&self, l: u32) -> Vec<u32> {
            self.loop_edges.get(&l).cloned().unwrap_or_default()
        }
        fn entity_kind(&self, e: u32) -> i32 {
            self.kinds.get(&e).copied().unwrap_or(0)
        }
        fn entity_body(&self, e: u32) -> Option<u32> {
            self.bodies.get(&e).copied()
        }
    }

    pub fn info(name: &str) -> TagInfo {
        TagInfo::from(vec![TagData::new(name.as_bytes(), 0, vec![1], 0)])
    }

    pub fn naming(name: &str) -> CustomAttribute {
        let g = GenericTagAttribDef {
            tag_info: info(name),
            ..GenericTagAttribDef::default()
        };
        CustomAttribute::GenericTag(g)
    }

    /// Attributes with an own naming tag and, optionally, a second one carried on it.
    pub fn tagged(own: &str, lwd: Option<&str>) -> AttributeSet {
        let mut set = AttributeSet::new();
        set.attributes.push(naming(own));
        if let Some(l) = lwd {
            let mut carried = AttributeSet::new();
            carried.attributes.push(naming(l));
            set.owned.insert(0, carried);
        }
        set
    }

    /// Two faces 10 and 11 meeting along edge 20 from vertex 30 to vertex 31; face 10 is
    /// planar.
    fn two_faces() -> Model {
        let mut m = Model::default();
        for (e, n) in [(10, "fa"), (11, "fb"), (20, "e"), (30, "va"), (31, "vb")] {
            m.attrs.insert(e, tagged(n, None));
        }
        m.edge_faces.insert(20, vec![10, 11]);
        m.edge_verts.insert(20, (30, 31));
        m.planar.push(10);
        m.vertex_edges.insert(30, vec![20]);
        m.vertex_edges.insert(31, vec![20]);
        m.fans.insert(30, vec![vec![10, 11]]);
        m.fans.insert(31, vec![vec![11, 10]]);
        m.face_verts.insert(11, vec![30, 31]);
        m.params.insert((30, 11), (0.0, 0.0));
        m.params.insert((31, 11), (1.0, 0.0));
        m.face_edges.insert(10, vec![20]);
        m
    }

    #[test]
    fn the_second_naming_information_sits_on_the_first_naming_tag() {
        let set = tagged("a", Some("b"));
        assert_eq!(entity_tag_info(&set), Some(&info("a")));
        assert_eq!(entity_lwd_tag_info(&set), Some(&info("b")));
        assert!(entity_lwd_tag_info(&tagged("a", None)).is_none());
    }

    #[test]
    fn listing_reuses_equal_information_and_skips_empty_information() {
        let mut list = Vec::new();
        assert_eq!(add_tag_info(&info("a"), &mut list), 0);
        assert_eq!(add_tag_info(&info("b"), &mut list), 1);
        assert_eq!(add_tag_info(&info("a"), &mut list), 0);
        assert_eq!(add_tag_info(&TagInfo::new(), &mut list), -1);
    }

    #[test]
    fn a_body_recipe_holds_its_own_and_second_information() {
        let mut m = Model::default();
        m.attrs.insert(1, tagged("body", Some("second")));
        let r = BodyTrackable::new(1, 3)
            .make_recipe(&m, &mut TrackContext::default())
            .unwrap();
        assert_eq!(r.get_tags().unwrap(), &vec![info("body")]);
        assert_eq!(r.get_lwd_tags().unwrap(), &vec![info("second")]);
        assert_eq!(r.data(), Some(&RecipeData::Body(BodyRecipeData::new(0, 0))));
    }

    #[test]
    fn untagged_or_missing_entities_have_no_recipe() {
        let mut m = Model::default();
        m.attrs.insert(1, AttributeSet::new());
        let mut ctx = TrackContext::default();
        assert!(BodyTrackable::new(1, 0).make_recipe(&m, &mut ctx).is_none());
        assert!(BodyTrackable::default().make_recipe(&m, &mut ctx).is_none());
        assert!(FaceTrackable::new(1, 0).make_recipe(&m, &mut ctx).is_none());
    }

    #[test]
    fn a_face_recipe_holds_its_two_indexes() {
        let m = two_faces();
        let r = FaceTrackable::new(11, 0)
            .make_recipe(&m, &mut TrackContext::default())
            .unwrap();
        assert_eq!(
            r.data(),
            Some(&RecipeData::Face(FaceRecipeData::new(0, -1)))
        );
    }

    #[test]
    fn an_edge_recipe_lists_faces_vertices_and_the_reference_face() {
        let m = two_faces();
        let mut ctx = TrackContext::default();
        let r = EdgeTrackable::new(20, Some(11), 0)
            .make_recipe(&m, &mut ctx)
            .unwrap();
        let Some(RecipeData::Edge(e)) = r.data() else {
            panic!("edge data");
        };
        assert_eq!(e.base.tag_index, 0);
        assert_eq!(e.reference_face, 1);
        assert_eq!(e.adjacent_faces.len(), 2);
        assert_eq!(e.adjacent_vertices.len(), 2);
        // Each vertex lists the edge as a neighbour with only its indexes.
        let v = &e.adjacent_vertices[0];
        assert_eq!(v.reference_edges.len(), 1);
        assert!(v.reference_edges[0].adjacent_faces.is_empty());
        assert_eq!(v.reference_edges[0].reference_face, -1);
        // Only the non-planar face has orders, keyed by its place around the vertex.
        assert_eq!(v.uv_orders.len(), 1);
    }

    #[test]
    fn a_closed_edge_lists_its_vertices_once_per_non_planar_face() {
        let mut m = two_faces();
        m.closed.push(20);
        m.edge_verts.insert(20, (30, 30));
        let r = EdgeTrackable::new(20, None, 0)
            .make_recipe(&m, &mut TrackContext::default())
            .unwrap();
        let Some(RecipeData::Edge(e)) = r.data() else {
            panic!("edge data");
        };
        assert_eq!(e.adjacent_vertices.len(), 1);
        assert_eq!(e.reference_face, -1);
    }

    #[test]
    fn an_untagged_edge_without_tagged_faces_has_no_recipe() {
        let mut m = Model::default();
        m.edge_verts.insert(5, (1, 2));
        assert!(
            EdgeTrackable::new(5, None, 0)
                .make_recipe(&m, &mut TrackContext::default())
                .is_none()
        );
    }

    #[test]
    fn vertex_faces_start_at_the_greatest_naming_information() {
        let mut m = two_faces();
        // Make face 10's information greater: more entries order later.
        let mut big = tagged("fa", None);
        if let CustomAttribute::GenericTag(g) = &mut big.attributes[0] {
            g.tag_info = TagInfo::from(vec![
                TagData::new(b"fa", 0, vec![1], 0),
                TagData::new(b"fz", 0, vec![1], 0),
            ]);
        }
        m.attrs.insert(10, big);
        let r = VertexTrackable::new(31, 0)
            .make_recipe(&m, &mut TrackContext::default())
            .unwrap();
        let Some(RecipeData::Vertex(v)) = r.data() else {
            panic!("vertex data");
        };
        // Fan order is 11, 10; face 10 is greatest, so it comes first.
        let tags = r.get_tags().unwrap();
        assert_eq!(tags[v.adjacent_faces[0].base.tag_index as usize].len(), 2);
        // Face 11 is now second and non-planar.
        assert_eq!(v.uv_orders.keys().copied().collect::<Vec<_>>(), vec![1]);
        assert_eq!(v.uv_orders[&1].order, 2);
        assert_eq!(v.uv_orders[&1].u, 2);
    }

    #[test]
    fn a_shared_computer_is_used_when_given() {
        let m = two_faces();
        let mut computer = FaceUvDataComputer::new();
        let mut ctx = TrackContext::default();
        ctx.set_uv_computer(Some(&mut computer));
        assert!(
            VertexTrackable::new(30, 0)
                .make_recipe(&m, &mut ctx)
                .is_some()
        );
        let mut out = UvOrderData::default();
        computer.compute_uv_data_for_vertex(&m, 30, 11, &mut out, false);
        assert_eq!(out.u, 1);
    }

    /// Body 1 with faces 10, 11 and 12.
    fn faces_model(entries: &[(u32, &[(&str, i32)])]) -> Model {
        let mut m = Model::default();
        for &(f, e) in entries {
            m.attrs.insert(f, body_with(e));
            m.kinds.insert(f, 2);
            m.bodies.insert(f, 1);
            m.body_faces.entry(1).or_default().push(f);
        }
        m
    }

    fn face_info(entries: &[(&str, i32)]) -> Vec<TagInfo> {
        vec![body_with(entries).naming().unwrap().tag_info.clone()]
    }

    #[test]
    fn face_matching_prefers_exact_matches() {
        let m = faces_model(&[
            (10, &[("a", 1)]),
            (11, &[("a", 1), ("b", 2)]),
            (12, &[("z", 9)]),
        ]);
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        let tags = face_info(&[("a", 1)]);
        let out = match_face_data(&m, &mut ctx, None, &tags, &FaceRecipeData::new(0, -1));
        assert_eq!(
            out,
            vec![RichMatchResult {
                entity: 10,
                confidence: 1
            }]
        );
        // Asked again, the recorded results come back.
        assert_eq!(ctx.find_tag_info_result_map(&tags[0]).unwrap().len(), 1);
    }

    #[test]
    fn without_an_exact_match_partial_and_level_five_matches_come_back() {
        let m = faces_model(&[(11, &[("a", 1), ("b", 2)]), (12, &[("z", 9)])]);
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        let tags = face_info(&[("a", 1), ("c", 3)]);
        let out = match_face_data(&m, &mut ctx, None, &tags, &FaceRecipeData::new(0, -1));
        assert_eq!(
            out[0],
            RichMatchResult {
                entity: 11,
                confidence: 4
            }
        );
        assert!(out.iter().all(|r| r.entity == 11));
    }

    #[test]
    fn negative_operation_ids_narrow_several_results() {
        let m = faces_model(&[(10, &[("a", 1), ("m", -5)]), (11, &[("a", 1), ("n", -6)])]);
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        let tags = face_info(&[("a", 1), ("m", -5), ("c", 3)]);
        let out = match_face_data(&m, &mut ctx, None, &tags, &FaceRecipeData::new(0, -1));
        assert!(out.iter().all(|r| r.entity == 10), "{out:?}");
        let mut fresh = MatchContext::new(None, vec![1], 5, |_| None);
        fresh.set_ignore_local_modifer(true);
        let all = match_face_data(&m, &mut fresh, None, &tags, &FaceRecipeData::new(0, -1));
        assert!(all.iter().any(|r| r.entity == 11));
    }

    struct Lookup(Vec<u32>);

    impl TagManagerCallback<u32> for Lookup {
        fn find_entities(&self, _hs: Option<u64>, _info: &TagInfo) -> Vec<u32> {
            self.0.clone()
        }
        fn find_more_entities(&self, _hs: Option<u64>, _i: &TagInfo, _f: &[u32]) -> Vec<u32> {
            Vec::new()
        }
    }

    #[test]
    fn the_host_lookup_gives_the_candidates_of_the_right_kind_and_bodies() {
        let mut m = faces_model(&[(10, &[("a", 1)]), (11, &[("a", 1)])]);
        m.bodies.insert(11, 2);
        m.attrs.insert(20, body_with(&[("a", 1)]));
        m.kinds.insert(20, 3);
        m.bodies.insert(20, 1);
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        let tags = face_info(&[("a", 1)]);
        let cb = Lookup(vec![20, 11, 10]);
        let out = match_face_data(&m, &mut ctx, Some(&cb), &tags, &FaceRecipeData::new(0, -1));
        assert_eq!(
            out,
            vec![RichMatchResult {
                entity: 10,
                confidence: 1
            }]
        );
    }

    fn body_with(entries: &[(&str, i32)]) -> AttributeSet {
        let mut set = AttributeSet::new();
        let g = GenericTagAttribDef {
            tag_info: TagInfo::from(
                entries
                    .iter()
                    .map(|&(n, op)| TagData::new(n.as_bytes(), 0, vec![op], 0))
                    .collect::<Vec<_>>(),
            ),
            ..GenericTagAttribDef::default()
        };
        set.attributes.push(CustomAttribute::GenericTag(g));
        set
    }

    fn body_recipe(m: &Model, body: u32) -> Recipe {
        BodyTrackable::new(body, 0)
            .make_recipe(m, &mut TrackContext::default())
            .unwrap()
    }

    #[test]
    fn an_exact_body_match_wins_with_confidence_zero() {
        let mut m = Model::default();
        m.attrs.insert(1, body_with(&[("a", 1), ("b", 2)]));
        m.attrs.insert(2, body_with(&[("a", 1), ("b", 2)]));
        m.attrs.insert(3, body_with(&[("a", 1)]));
        let r = body_recipe(&m, 1);
        let mut ctx = MatchContext::new(None, vec![3, 2], 5, |_| None);
        let out = BodyTrackerV1.match_recipe(&m, &mut ctx, &r);
        assert_eq!(out, vec![BodyTrackable::new(2, 0)]);
    }

    #[test]
    fn partial_body_matches_come_back_fewest_matches_first() {
        let mut m = Model::default();
        m.attrs
            .insert(1, body_with(&[("a", 1), ("b", 2), ("c", 3)]));
        m.attrs.insert(2, body_with(&[("a", 1), ("b", 2)]));
        m.attrs.insert(3, body_with(&[("c", 3)]));
        m.attrs.insert(4, body_with(&[("z", 9)]));
        let r = body_recipe(&m, 1);
        let mut ctx = MatchContext::new(None, vec![2, 3, 4], 5, |_| None);
        let out = BodyTrackerV1.match_recipe(&m, &mut ctx, &r);
        assert_eq!(
            out,
            vec![BodyTrackable::new(3, 4), BodyTrackable::new(2, 4)]
        );
    }

    #[test]
    fn bodies_meeting_every_primary_operation_id_are_preferred() {
        let mut m = Model::default();
        m.attrs
            .insert(1, body_with(&[("a", 1), ("b", 2), ("c", 3)]));
        m.attrs.insert(2, body_with(&[("a", 1), ("b", 2)]));
        m.attrs.insert(3, body_with(&[("a", 1), ("c", 3)]));
        m.attrs.insert(4, body_with(&[("b", 2)]));
        let r = body_recipe(&m, 1);
        let mut ctx = MatchContext::new(None, vec![2, 3, 4], 5, |_| None);
        ctx.set_primary_body_operation_ids(vec![b"a".to_vec(), b"c".to_vec()]);
        let out = BodyTrackerV1.match_recipe(&m, &mut ctx, &r);
        // Body 3 meets both; body 2 meets one (kept by count only); body 4 meets none.
        assert_eq!(out, vec![BodyTrackable::new(3, 4)]);
        ctx.set_primary_body_operation_ids(vec![b"q".to_vec()]);
        assert!(BodyTrackerV1.match_recipe(&m, &mut ctx, &r).is_empty());
    }

    #[test]
    fn bounded_face_tracking_lists_bounding_edges_but_not_seams() {
        let mut m = two_faces();
        m.face_edges.insert(10, vec![20, 21]);
        m.edge_faces.insert(21, vec![10, 10]);
        m.edge_verts.insert(21, (30, 31));
        m.attrs.insert(21, tagged("seam", None));
        let mut ctx = TrackContext::default();
        ctx.set_enable_bounded_face_tracking(true);
        assert!(ctx.enable_bounded_face_tracking());
        let r = FaceTrackable::new(10, 0).make_recipe(&m, &mut ctx).unwrap();
        let Some(RecipeData::BoundedFace(b)) = r.data() else {
            panic!("bounded face data");
        };
        assert_eq!(b.face, FaceRecipeData::new(0, -1));
        assert_eq!(b.adjacent_edges.len(), 1);
        assert!(r.is_bounded_face_recipe());
    }

    fn r(entity: u32, confidence: u32) -> RichMatchResult<u32> {
        RichMatchResult { entity, confidence }
    }

    fn edge_data(
        index: i32,
        faces: Vec<FaceRecipeData>,
        verts: Vec<VertexRecipeData>,
    ) -> EdgeRecipeData {
        EdgeRecipeData {
            base: BaseRecipeData::new(index),
            adjacent_faces: faces,
            adjacent_vertices: verts,
            ..EdgeRecipeData::default()
        }
    }

    fn vertex_data(
        index: i32,
        faces: Vec<FaceRecipeData>,
        refs: Vec<EdgeRecipeData>,
    ) -> VertexRecipeData {
        VertexRecipeData::new(index, faces, refs, BTreeMap::new())
    }

    /// Body 1: faces 10 (edges 20, 21) and 11 (edges 21, 22); edge 20 runs 30 to 31, 21
    /// runs 31 to 32 and 22 runs 32 to 33. Entities in `named` carry an own tag.
    fn strip(named: &[(u32, &str)]) -> Model {
        let mut m = Model::default();
        for (f, es) in [(10, vec![20, 21]), (11, vec![21, 22])] {
            m.kinds.insert(f, 2);
            m.bodies.insert(f, 1);
            m.body_faces.entry(1).or_default().push(f);
            m.face_edges.insert(f, es);
        }
        for (e, a, b) in [(20, 30, 31), (21, 31, 32), (22, 32, 33)] {
            m.kinds.insert(e, 3);
            m.bodies.insert(e, 1);
            m.body_edges.entry(1).or_default().push(e);
            m.edge_verts.insert(e, (a, b));
        }
        m.edge_faces.insert(20, vec![10]);
        m.edge_faces.insert(21, vec![10, 11]);
        m.edge_faces.insert(22, vec![11]);
        m.face_verts.insert(10, vec![30, 31, 32]);
        m.face_verts.insert(11, vec![31, 32, 33]);
        for v in 30..34 {
            m.kinds.insert(v, 4);
            m.bodies.insert(v, 1);
            m.body_verts.entry(1).or_default().push(v);
        }
        for &(e, n) in named {
            m.attrs.insert(e, body_with(&[(n, 1)]));
        }
        m
    }

    fn names(list: &[&str]) -> Vec<TagInfo> {
        list.iter()
            .map(|n| face_info(&[(n, 1)])[0].clone())
            .collect()
    }

    #[test]
    fn an_edge_is_found_by_its_own_tag_and_recorded() {
        let m = strip(&[(21, "e")]);
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        let tags = names(&["e"]);
        let mut extra = Vec::new();
        let out = match_edge_data(
            &m,
            &mut ctx,
            None,
            &tags,
            &edge_data(0, vec![], vec![]),
            &mut extra,
        );
        assert_eq!(out, vec![r(21, 1)]);
        assert_eq!(ctx.find_tag_index_result_map(0), Some(&[r(21, 1)][..]));
    }

    #[test]
    fn an_edge_between_two_matched_faces_is_their_common_edge() {
        let m = strip(&[(10, "f"), (11, "g")]);
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        let tags = names(&["f", "g"]);
        let mut extra = Vec::new();
        let mut d = edge_data(
            -1,
            vec![FaceRecipeData::new(0, -1), FaceRecipeData::new(1, -1)],
            vec![],
        );
        d.reference_face = 1;
        let out = match_edge_data(&m, &mut ctx, None, &tags, &d, &mut extra);
        assert_eq!(out, vec![r(21, 1)]);
        assert_eq!(extra, vec![r(11, 1)]);
        // Index -1 is never recorded.
        assert!(ctx.find_tag_index_result_map(-1).is_none());
    }

    #[test]
    fn an_edge_on_one_face_is_picked_by_its_end_vertices() {
        let m = strip(&[(10, "f"), (30, "s"), (31, "t")]);
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        let tags = names(&["f", "s", "t"]);
        let mut extra = Vec::new();
        let mut d = edge_data(
            -1,
            vec![FaceRecipeData::new(0, -1)],
            vec![
                vertex_data(1, vec![], vec![]),
                vertex_data(2, vec![], vec![]),
            ],
        );
        d.reference_face = 0;
        let out = match_edge_data(&m, &mut ctx, None, &tags, &d, &mut extra);
        // Edge 20 runs from the first matched vertex to the second; edge 21 only touches
        // the second and is not returned once an exact pair is found.
        assert_eq!(out, vec![r(20, 8)]);
        assert_eq!(extra, vec![r(10, 1)]);
    }

    #[test]
    fn without_vertices_one_face_gives_no_edge_from_its_edge_list() {
        let m = strip(&[(10, "f")]);
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        let tags = names(&["f"]);
        let mut extra = Vec::new();
        let d = edge_data(-1, vec![FaceRecipeData::new(0, -1)], vec![]);
        // The face's edges are narrowed by the own candidates, of which there are none.
        assert!(match_edge_data(&m, &mut ctx, None, &tags, &d, &mut extra).is_empty());
    }

    #[test]
    fn a_vertex_is_found_by_its_own_tag_or_where_its_edges_meet() {
        let m = strip(&[(31, "v"), (20, "a"), (21, "b")]);
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        let tags = names(&["v", "a", "b"]);
        let own = match_vertex_data(&m, &mut ctx, None, &tags, &vertex_data(0, vec![], vec![]));
        assert_eq!(own, vec![r(31, 1)]);
        let mut fresh = MatchContext::new(None, vec![1], 5, |_| None);
        let refs = vec![edge_data(1, vec![], vec![]), edge_data(2, vec![], vec![])];
        let met = match_vertex_data(&m, &mut fresh, None, &tags, &vertex_data(-1, vec![], refs));
        assert_eq!(met, vec![r(31, 1)]);
    }

    #[test]
    fn a_vertex_on_two_matched_faces_is_one_of_their_shared_vertices() {
        let m = strip(&[(10, "f"), (11, "g")]);
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        let tags = names(&["f", "g"]);
        let d = vertex_data(
            -1,
            vec![FaceRecipeData::new(0, -1), FaceRecipeData::new(1, -1)],
            vec![],
        );
        let out = match_vertex_data(&m, &mut ctx, None, &tags, &d);
        // Both shared vertices are left; without orders they come back with confidence 0.
        assert_eq!(out, vec![r(31, 0), r(32, 0)]);
    }

    #[test]
    fn a_bounded_face_is_the_candidate_meeting_most_bounding_edges() {
        let mut m = strip(&[(20, "e")]);
        m.attrs.insert(10, body_with(&[("f", 1)]));
        m.attrs.insert(11, body_with(&[("f", 1)]));
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        let tags = names(&["f", "e"]);
        let d = BoundedFaceRecipeData {
            face: FaceRecipeData::new(0, -1),
            adjacent_edges: vec![edge_data(1, vec![], vec![])],
        };
        assert_eq!(
            match_bounded_face_data(&m, &mut ctx, None, &tags, &d),
            vec![r(10, 8)]
        );
        // Through the face tracker the same face comes back.
        let recipe = Recipe::with(tags.clone(), Vec::new(), Some(RecipeData::BoundedFace(d)));
        let mut fresh = MatchContext::new(None, vec![1], 5, |_| None);
        let found = FaceTrackerV1.match_recipe(&m, &mut fresh, None, &recipe);
        assert_eq!(found, vec![FaceTrackable::new(10, 8)]);
    }

    #[test]
    fn a_seam_is_an_edge_with_the_same_face_on_both_sides() {
        let mut m = strip(&[]);
        m.edge_faces.insert(20, vec![10, 10]);
        assert!(is_seam(&m, 20));
        assert!(!is_seam(&m, 21));
    }

    #[test]
    fn the_edge_and_vertex_trackers_return_trackables() {
        let m = strip(&[(10, "f"), (11, "g"), (31, "v")]);
        let tags = names(&["f", "g", "v"]);
        let mut d = edge_data(
            -1,
            vec![FaceRecipeData::new(0, -1), FaceRecipeData::new(1, -1)],
            vec![],
        );
        d.reference_face = 1;
        let recipe = Recipe::with(tags.clone(), Vec::new(), Some(RecipeData::Edge(d)));
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        // Stale per-index results are cleared before matching.
        ctx.record_tag_index_result_map(-2, &[r(99, 1)]);
        let edges = EdgeTrackerV1.match_recipe(&m, &mut ctx, None, &recipe);
        assert_eq!(edges, vec![EdgeTrackable::new(21, Some(11), 1)]);
        assert!(ctx.find_tag_index_result_map(-2).is_none());
        let vrec = Recipe::with(
            tags,
            Vec::new(),
            Some(RecipeData::Vertex(vertex_data(2, vec![], vec![]))),
        );
        let verts = VertexTrackerV1.match_recipe(&m, &mut ctx, None, &vrec);
        assert_eq!(verts, vec![VertexTrackable::new(31, 1)]);
    }

    #[test]
    fn edge_face_groups_follow_the_recipe_faces_or_vertices() {
        let m = strip(&[(10, "f"), (11, "g")]);
        let tags = names(&["f", "g", "none"]);
        let d = edge_data(
            -1,
            vec![FaceRecipeData::new(1, -1), FaceRecipeData::new(2, -1)],
            vec![
                vertex_data(-1, vec![FaceRecipeData::new(0, -1)], vec![]),
                vertex_data(
                    -1,
                    vec![FaceRecipeData::new(0, -1), FaceRecipeData::new(1, -1)],
                    vec![],
                ),
            ],
        );
        let recipe = Recipe::with(tags, Vec::new(), Some(RecipeData::Edge(d)));
        let mut ctx = MatchContext::new(None, vec![1], 5, |_| None);
        let mut groups = vec![vec![99]];
        match_edge_face_groups(
            &m,
            &mut ctx,
            None,
            &recipe,
            EdgeFaceGroup::EdgeFaces,
            &mut groups,
        );
        assert_eq!(groups, vec![vec![11], vec![]]);
        match_edge_face_groups(
            &m,
            &mut ctx,
            None,
            &recipe,
            EdgeFaceGroup::from_code(3),
            &mut groups,
        );
        assert_eq!(groups, vec![vec![10], vec![10, 11]]);
        let face = Recipe::with(
            names(&["f"]),
            Vec::new(),
            Some(RecipeData::Face(FaceRecipeData::new(0, -1))),
        );
        match_edge_face_groups(
            &m,
            &mut ctx,
            None,
            &face,
            EdgeFaceGroup::EdgeFaces,
            &mut groups,
        );
        assert!(groups.is_empty());
        assert_eq!(EdgeFaceGroup::from_code(0), EdgeFaceGroup::EdgeFaces);
    }

    #[test]
    fn each_recipe_kind_gets_its_tracker() {
        let with = |d: RecipeData| Recipe::with(names(&["f"]), Vec::new(), Some(d));
        let face = FaceRecipeData::new(0, -1);
        assert_eq!(
            with(RecipeData::Face(face.clone())).make_tracker(),
            Some(ITracker::Face(FaceTrackerV1))
        );
        let bounded = BoundedFaceRecipeData {
            face,
            adjacent_edges: Vec::new(),
        };
        assert_eq!(
            with(RecipeData::BoundedFace(bounded)).make_tracker(),
            Some(ITracker::Face(FaceTrackerV1))
        );
        assert_eq!(
            with(RecipeData::Edge(edge_data(0, vec![], vec![]))).make_tracker(),
            Some(ITracker::Edge(EdgeTrackerV1))
        );
        assert_eq!(
            with(RecipeData::Vertex(vertex_data(0, vec![], vec![]))).make_tracker(),
            Some(ITracker::Vertex(VertexTrackerV1))
        );
        assert_eq!(
            with(RecipeData::Body(BodyRecipeData::new(0, -1))).make_tracker(),
            Some(ITracker::Body(BodyTrackerV1))
        );
        assert_eq!(Recipe::new().make_tracker(), None);
    }
}
