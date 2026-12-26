//! The geometry part of a tracking recipe: what a recipe records about the entity it
//! tracks and that entity's neighbours.
//!
//! Each kind of entity has its own data type: [`VertexRecipeData`], [`EdgeRecipeData`],
//! [`FaceRecipeData`], [`BoundedFaceRecipeData`] (a face with its bounding edges) and
//! [`BodyRecipeData`]. They share [`BaseRecipeData`]: a version and the index of the
//! entity's own naming information in the recipe's tag list. Faces, bodies and edges also
//! hold an index into the recipe's second tag list.
//!
//! Every type has a stream form (through an [`IRecipeStream`]) and a text form (words
//! separated by spaces, read back with C++ stream rules through [`TextIn`]). The text form
//! of a data object starts with a short kind word, which reading skips without checking.
//! Equality compares content only: the version is never compared.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use crate::asm_interface::TextIn;
use crate::tags::IRecipeStream;

/// The latest recipe version; new recipes and recipe data carry it.
pub const IRECIPE_LATEST_VERSION: i32 = 8;

fn put(out: &mut Vec<u8>, args: std::fmt::Arguments<'_>) {
    let mut s = String::new();
    let _ = s.write_fmt(args);
    out.extend_from_slice(s.as_bytes());
}

/// Reads a count from a stream; zero or below reads as none.
fn read_count(stream: &mut dyn IRecipeStream) -> usize {
    let mut n = 0i32;
    stream.read_int(&mut n);
    n.max(0) as usize
}

/// Reads a count from text; a failed read leaves 0.
fn read_text_count(t: &mut TextIn<'_>) -> i32 {
    let mut n = 0i32;
    t.read_i32(&mut n);
    n
}

// ---------------------------------------------------------------------------
// Base
// ---------------------------------------------------------------------------

/// The part every recipe data type shares.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BaseRecipeData {
    /// The version: the latest version on construction. The text form writes it; reading
    /// the text form skips it, and the stream form does not carry it.
    pub version: i32,
    /// The index of the entity's own naming information in the recipe's tag list, or -1.
    pub tag_index: i32,
}

impl Default for BaseRecipeData {
    fn default() -> Self {
        Self::new(-1)
    }
}

impl BaseRecipeData {
    /// Data at the latest version for the naming information at `tag_index`.
    pub fn new(tag_index: i32) -> Self {
        Self {
            version: IRECIPE_LATEST_VERSION,
            tag_index,
        }
    }

    /// Whether the tag indexes agree.
    pub fn equals(&self, other: &Self) -> bool {
        self.tag_index == other.tag_index
    }

    /// Writes the tag index.
    pub fn save(&self, stream: &mut dyn IRecipeStream) {
        stream.write_int(self.tag_index);
    }

    /// Reads the tag index.
    pub fn restore(&mut self, stream: &mut dyn IRecipeStream) {
        stream.read_int(&mut self.tag_index);
    }

    /// Appends the version and the tag index, separated by a space.
    pub fn save_to_string(&self, out: &mut Vec<u8>) {
        put(out, format_args!("{} {}", self.version, self.tag_index));
    }

    /// Reads a version, which is dropped, then the tag index.
    pub fn restore_from_string(&mut self, t: &mut TextIn<'_>) {
        let mut dropped = 0i32;
        t.read_i32(&mut dropped);
        t.read_i32(&mut self.tag_index);
    }

    /// Appends a diagnostic description.
    pub fn debug(&self, out: &mut String) {
        let _ = write!(out, "version {} tag {} ", self.version, self.tag_index);
    }
}

// ---------------------------------------------------------------------------
// Body and face
// ---------------------------------------------------------------------------

macro_rules! indexed_data {
    ($(#[$doc:meta])* $name:ident, $word:literal, $label:literal) => {
        $(#[$doc])*
        #[derive(Clone, Debug)]
        pub struct $name {
            /// The shared part.
            pub base: BaseRecipeData,
            /// The index of the entity's naming information in the recipe's second tag
            /// list, or -1.
            pub lwd_tag_index: i32,
        }

        impl Default for $name {
            fn default() -> Self {
                Self::new(-1, -1)
            }
        }

        impl PartialEq for $name {
            fn eq(&self, other: &Self) -> bool {
                self.equals(other)
            }
        }

        impl $name {
            /// Data for the naming information at the two indexes.
            pub fn new(tag_index: i32, lwd_tag_index: i32) -> Self {
                Self {
                    base: BaseRecipeData::new(tag_index),
                    lwd_tag_index,
                }
            }

            /// Whether both indexes agree.
            pub fn equals(&self, other: &Self) -> bool {
                self.base.equals(&other.base) && self.lwd_tag_index == other.lwd_tag_index
            }

            /// Writes the tag index, then the second-list index.
            pub fn save(&self, stream: &mut dyn IRecipeStream) {
                self.base.save(stream);
                stream.write_int(self.lwd_tag_index);
            }

            /// Reads the tag index, then the second-list index.
            pub fn restore(&mut self, stream: &mut dyn IRecipeStream) {
                self.base.restore(stream);
                stream.read_int(&mut self.lwd_tag_index);
            }

            /// Appends the kind word, the shared part and the second-list index.
            pub fn save_to_string(&self, out: &mut Vec<u8>) {
                out.extend_from_slice(concat!(" ", $word, " ").as_bytes());
                self.base.save_to_string(out);
                put(out, format_args!(" {}", self.lwd_tag_index));
            }

            /// Skips the kind word, then reads the shared part and the second-list index.
            pub fn restore_from_string(&mut self, t: &mut TextIn<'_>) {
                let _ = t.token();
                self.base.restore_from_string(t);
                t.read_i32(&mut self.lwd_tag_index);
            }

            /// Appends a diagnostic description.
            pub fn debug(&self, out: &mut String) {
                out.push_str(concat!($label, ": "));
                self.base.debug(out);
                let _ = write!(out, "second-list tag {}", self.lwd_tag_index);
            }
        }
    };
}

indexed_data!(
    /// The recipe data of a body.
    BodyRecipeData,
    "B",
    "body"
);
indexed_data!(
    /// The recipe data of a face.
    FaceRecipeData,
    "F",
    "face"
);

// ---------------------------------------------------------------------------
// UV order
// ---------------------------------------------------------------------------

/// How a face's parameter directions run at a vertex: seven values, saved and compared
/// together.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct UvOrderData {
    /// The first value; diagnostics do not show it.
    pub order: i32,
    /// The u order.
    pub u: i32,
    /// The u order to the left.
    pub u_left: i32,
    /// The u order to the right.
    pub u_right: i32,
    /// The v order.
    pub v: i32,
    /// The v order to the left.
    pub v_left: i32,
    /// The v order to the right.
    pub v_right: i32,
}

impl UvOrderData {
    /// Compares this stored order with one computed for a candidate vertex. Returns
    /// whether the candidate fits and how: 1 same order and within the stored ranges, 2
    /// another order with one direction and its range equal, 3 another order with one
    /// direction and its range shifted by the order difference, 4 anything else.
    pub fn compare_with_computed(&self, c: &UvOrderData) -> (bool, i32) {
        let s = self;
        if s.order == 0 || s.u < 0 || s.v < 0 || c.order == 0 || c.u < 0 || c.v < 0 {
            return (false, 4);
        }
        if c.order == s.order {
            if c.u == s.u {
                if c.v == s.v {
                    return (true, 1);
                }
                if c.v < s.v_left {
                    return (false, 4);
                }
                return (true, if c.v > s.v_right { 4 } else { 1 });
            }
            if (c.v != s.v && (c.v < s.v_left || s.v_right < c.v)) || c.u < s.u_left {
                return (false, 4);
            }
            return (true, if c.u > s.u_right { 4 } else { 1 });
        }
        if c.u == s.u || c.v == s.v {
            if (c.u_left == s.u_left && c.u_right == s.u_right)
                || (c.v_left == s.v_left && c.v_right == s.v_right)
            {
                return (true, 2);
            }
            return (false, 4);
        }
        let fits = if c.order < s.order {
            let d = s.order - c.order;
            if c.u + d == s.u {
                c.u_left + d == s.u_left && c.u_right + d == s.u_right
            } else {
                c.v + d == s.v && c.v_left + d == s.v_left && c.v_right + d == s.v_right
            }
        } else {
            let d = c.order - s.order;
            let by_u = if s.u < c.u {
                (c.u == s.u + d).then(|| c.u_left == s.u_left + d && c.u_right == s.u_right + d)
            } else if s.u > c.u && c.u == s.u - d {
                Some(c.u_left == s.u_left - d && c.u_right == s.u_right - d)
            } else {
                None
            };
            match by_u {
                Some(f) => f,
                None if s.v < c.v => {
                    c.v == s.v + d && c.v_left == s.v_left + d && c.v_right == s.v_right + d
                }
                None => {
                    c.v < s.v
                        && c.v == s.v - d
                        && c.v_left == s.v_left - d
                        && c.v_right == s.v_right - d
                }
            }
        };
        if fits { (true, 3) } else { (false, 4) }
    }

    fn values_mut(&mut self) -> [&mut i32; 7] {
        [
            &mut self.order,
            &mut self.u,
            &mut self.u_left,
            &mut self.u_right,
            &mut self.v,
            &mut self.v_left,
            &mut self.v_right,
        ]
    }

    fn values(&self) -> [i32; 7] {
        [
            self.order,
            self.u,
            self.u_left,
            self.u_right,
            self.v,
            self.v_left,
            self.v_right,
        ]
    }

    /// Writes the seven values.
    pub fn save(&self, stream: &mut dyn IRecipeStream) {
        for v in self.values() {
            stream.write_int(v);
        }
    }

    /// Reads the seven values.
    pub fn restore(&mut self, stream: &mut dyn IRecipeStream) {
        for v in self.values_mut() {
            stream.read_int(v);
        }
    }

    /// Appends the seven values, each after a space.
    pub fn save_to_string(&self, out: &mut Vec<u8>) {
        for v in self.values() {
            put(out, format_args!(" {v}"));
        }
    }

    /// Reads the seven values.
    pub fn restore_from_string(&mut self, t: &mut TextIn<'_>) {
        for v in self.values_mut() {
            t.read_i32(v);
        }
    }

    /// Appends a diagnostic description (the first value is not shown).
    pub fn debug(&self, out: &mut String) {
        let _ = write!(
            out,
            "u {} left {} right {}, v {} left {} right {} ",
            self.u, self.u_left, self.u_right, self.v, self.v_left, self.v_right
        );
    }
}

// ---------------------------------------------------------------------------
// Edge and vertex
// ---------------------------------------------------------------------------

/// The recipe data of an edge: its faces and its vertices.
#[derive(Clone, Debug)]
pub struct EdgeRecipeData {
    /// The shared part.
    pub base: BaseRecipeData,
    /// The index of the edge's naming information in the recipe's second tag list, or -1.
    pub lwd_tag_index: i32,
    /// The index of the reference face, or -1.
    pub reference_face: i32,
    /// The faces next to the edge.
    pub adjacent_faces: Vec<FaceRecipeData>,
    /// The edge's vertices.
    pub adjacent_vertices: Vec<VertexRecipeData>,
}

impl Default for EdgeRecipeData {
    fn default() -> Self {
        Self {
            base: BaseRecipeData::default(),
            lwd_tag_index: -1,
            reference_face: -1,
            adjacent_faces: Vec::new(),
            adjacent_vertices: Vec::new(),
        }
    }
}

impl PartialEq for EdgeRecipeData {
    fn eq(&self, other: &Self) -> bool {
        self.equals(other)
    }
}

impl EdgeRecipeData {
    /// Edge data with all of its parts.
    pub fn new(
        tag_index: i32,
        lwd_tag_index: i32,
        reference_face: i32,
        adjacent_faces: Vec<FaceRecipeData>,
        adjacent_vertices: Vec<VertexRecipeData>,
    ) -> Self {
        Self {
            base: BaseRecipeData::new(tag_index),
            lwd_tag_index,
            reference_face,
            adjacent_faces,
            adjacent_vertices,
        }
    }

    /// Whether the indexes, the faces in order, the vertices in order and the reference
    /// face agree.
    pub fn equals(&self, other: &Self) -> bool {
        self.base.equals(&other.base)
            && self.lwd_tag_index == other.lwd_tag_index
            && self.adjacent_faces.len() == other.adjacent_faces.len()
            && self
                .adjacent_faces
                .iter()
                .zip(&other.adjacent_faces)
                .all(|(a, b)| a.equals(b))
            && self.adjacent_vertices.len() == other.adjacent_vertices.len()
            && self
                .adjacent_vertices
                .iter()
                .zip(&other.adjacent_vertices)
                .all(|(a, b)| a.equals(b))
            && self.reference_face == other.reference_face
    }

    /// Writes the tag index, the second-list index, the faces, the vertices and last the
    /// reference face.
    pub fn save(&self, stream: &mut dyn IRecipeStream) {
        self.base.save(stream);
        stream.write_int(self.lwd_tag_index);
        stream.write_int(self.adjacent_faces.len() as i32);
        for f in &self.adjacent_faces {
            f.save(stream);
        }
        stream.write_int(self.adjacent_vertices.len() as i32);
        for v in &self.adjacent_vertices {
            v.save(stream);
        }
        stream.write_int(self.reference_face);
    }

    /// Reads what [`Self::save`] writes, adding the faces and vertices after any held.
    pub fn restore(&mut self, stream: &mut dyn IRecipeStream) {
        self.base.restore(stream);
        stream.read_int(&mut self.lwd_tag_index);
        for _ in 0..read_count(stream) {
            let mut f = FaceRecipeData::default();
            f.restore(stream);
            self.adjacent_faces.push(f);
        }
        for _ in 0..read_count(stream) {
            let mut v = VertexRecipeData::default();
            v.restore(stream);
            self.adjacent_vertices.push(v);
        }
        stream.read_int(&mut self.reference_face);
    }

    /// Appends the kind word, the shared part, the second-list index, the reference face,
    /// then the faces and the vertices, each list after its count.
    pub fn save_to_string(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(b" E ");
        self.base.save_to_string(out);
        put(
            out,
            format_args!(" {} {}", self.lwd_tag_index, self.reference_face),
        );
        put(out, format_args!(" {}", self.adjacent_faces.len()));
        for f in &self.adjacent_faces {
            f.save_to_string(out);
        }
        put(out, format_args!(" {}", self.adjacent_vertices.len()));
        for v in &self.adjacent_vertices {
            v.save_to_string(out);
        }
    }

    /// Reads what [`Self::save_to_string`] writes.
    pub fn restore_from_string(&mut self, t: &mut TextIn<'_>) {
        let _ = t.token();
        self.base.restore_from_string(t);
        t.read_i32(&mut self.lwd_tag_index);
        t.read_i32(&mut self.reference_face);
        for _ in 0..read_text_count(t) {
            let mut f = FaceRecipeData::default();
            f.restore_from_string(t);
            self.adjacent_faces.push(f);
        }
        for _ in 0..read_text_count(t) {
            let mut v = VertexRecipeData::default();
            v.restore_from_string(t);
            self.adjacent_vertices.push(v);
        }
    }

    /// Appends a diagnostic description.
    pub fn debug(&self, out: &mut String) {
        out.push_str("edge: ");
        self.base.debug(out);
        let _ = write!(
            out,
            "second-list tag {} reference face {}",
            self.lwd_tag_index, self.reference_face
        );
        if !self.adjacent_faces.is_empty() {
            let _ = write!(out, " faces ({}):", self.adjacent_faces.len());
            for f in &self.adjacent_faces {
                out.push(' ');
                f.debug(out);
                out.push(';');
            }
            out.push('\n');
        }
        if !self.adjacent_vertices.is_empty() {
            let _ = writeln!(out, " vertices ({}):", self.adjacent_vertices.len());
            for v in &self.adjacent_vertices {
                v.debug(out);
                out.push('\n');
            }
        }
    }
}

/// The recipe data of a vertex: its faces, the edges it is referenced from and how each
/// face's parameter directions run there, by face.
#[derive(Clone, Debug, Default)]
pub struct VertexRecipeData {
    /// The shared part.
    pub base: BaseRecipeData,
    /// The faces at the vertex.
    pub adjacent_faces: Vec<FaceRecipeData>,
    /// The edges the vertex is referenced from.
    pub reference_edges: Vec<EdgeRecipeData>,
    /// The parameter-direction orders, by face index. Reading keeps the first value for
    /// an index.
    pub uv_orders: BTreeMap<i32, UvOrderData>,
}

impl PartialEq for VertexRecipeData {
    fn eq(&self, other: &Self) -> bool {
        self.equals(other)
    }
}

impl VertexRecipeData {
    /// Vertex data with all of its parts.
    pub fn new(
        tag_index: i32,
        adjacent_faces: Vec<FaceRecipeData>,
        reference_edges: Vec<EdgeRecipeData>,
        uv_orders: BTreeMap<i32, UvOrderData>,
    ) -> Self {
        Self {
            base: BaseRecipeData::new(tag_index),
            adjacent_faces,
            reference_edges,
            uv_orders,
        }
    }

    /// Whether the tag index, the faces in order, the edges in order and the orders agree.
    pub fn equals(&self, other: &Self) -> bool {
        self.base.equals(&other.base)
            && self.adjacent_faces.len() == other.adjacent_faces.len()
            && self
                .adjacent_faces
                .iter()
                .zip(&other.adjacent_faces)
                .all(|(a, b)| a.equals(b))
            && self.reference_edges.len() == other.reference_edges.len()
            && self
                .reference_edges
                .iter()
                .zip(&other.reference_edges)
                .all(|(a, b)| a.equals(b))
            && self.uv_orders == other.uv_orders
    }

    fn insert_uv(&mut self, key: i32, uv: UvOrderData) {
        self.uv_orders.entry(key).or_insert(uv);
    }

    /// Writes the tag index, the faces, the edges and the orders (count, then each face
    /// index and its seven values).
    pub fn save(&self, stream: &mut dyn IRecipeStream) {
        self.base.save(stream);
        stream.write_int(self.adjacent_faces.len() as i32);
        for f in &self.adjacent_faces {
            f.save(stream);
        }
        stream.write_int(self.reference_edges.len() as i32);
        for e in &self.reference_edges {
            e.save(stream);
        }
        stream.write_int(self.uv_orders.len() as i32);
        for (k, uv) in &self.uv_orders {
            stream.write_int(*k);
            uv.save(stream);
        }
    }

    /// Reads what [`Self::save`] writes; a face index that fails to read is -1.
    pub fn restore(&mut self, stream: &mut dyn IRecipeStream) {
        self.base.restore(stream);
        for _ in 0..read_count(stream) {
            let mut f = FaceRecipeData::default();
            f.restore(stream);
            self.adjacent_faces.push(f);
        }
        for _ in 0..read_count(stream) {
            let mut e = EdgeRecipeData::default();
            e.restore(stream);
            self.reference_edges.push(e);
        }
        for _ in 0..read_count(stream) {
            let mut key = -1i32;
            stream.read_int(&mut key);
            let mut uv = UvOrderData::default();
            uv.restore(stream);
            self.insert_uv(key, uv);
        }
    }

    /// Appends the kind word, the shared part, then the faces, the edges and the orders,
    /// each list after its count.
    pub fn save_to_string(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(b" V ");
        self.base.save_to_string(out);
        put(out, format_args!(" {}", self.adjacent_faces.len()));
        for f in &self.adjacent_faces {
            f.save_to_string(out);
        }
        put(out, format_args!(" {}", self.reference_edges.len()));
        for e in &self.reference_edges {
            e.save_to_string(out);
        }
        put(out, format_args!(" {}", self.uv_orders.len()));
        for (k, uv) in &self.uv_orders {
            put(out, format_args!(" {k}"));
            uv.save_to_string(out);
        }
    }

    /// Reads what [`Self::save_to_string`] writes; a face index that fails to read is 0.
    pub fn restore_from_string(&mut self, t: &mut TextIn<'_>) {
        let _ = t.token();
        self.base.restore_from_string(t);
        for _ in 0..read_text_count(t) {
            let mut f = FaceRecipeData::default();
            f.restore_from_string(t);
            self.adjacent_faces.push(f);
        }
        for _ in 0..read_text_count(t) {
            let mut e = EdgeRecipeData::default();
            e.restore_from_string(t);
            self.reference_edges.push(e);
        }
        for _ in 0..read_text_count(t) {
            let mut key = 0i32;
            t.read_i32(&mut key);
            let mut uv = UvOrderData::default();
            uv.restore_from_string(t);
            self.insert_uv(key, uv);
        }
    }

    /// Appends a diagnostic description.
    pub fn debug(&self, out: &mut String) {
        out.push_str("vertex: ");
        self.base.debug(out);
        if !self.adjacent_faces.is_empty() {
            let _ = write!(out, " faces ({}):", self.adjacent_faces.len());
            for f in &self.adjacent_faces {
                out.push(' ');
                f.debug(out);
                out.push(';');
            }
            out.push('\n');
        }
        if !self.reference_edges.is_empty() {
            let _ = write!(out, " edges ({}):", self.reference_edges.len());
            for e in &self.reference_edges {
                out.push(' ');
                e.debug(out);
                out.push(';');
            }
            out.push('\n');
        }
        if !self.uv_orders.is_empty() {
            let _ = write!(out, " orders ({}):", self.uv_orders.len());
            for uv in self.uv_orders.values() {
                out.push(' ');
                uv.debug(out);
                out.push(';');
            }
            out.push('\n');
        }
    }
}

// ---------------------------------------------------------------------------
// Bounded face
// ---------------------------------------------------------------------------

/// The recipe data of a face together with its bounding edges.
#[derive(Clone, Debug, Default)]
pub struct BoundedFaceRecipeData {
    /// The face part.
    pub face: FaceRecipeData,
    /// The bounding edges.
    pub adjacent_edges: Vec<EdgeRecipeData>,
}

impl PartialEq for BoundedFaceRecipeData {
    fn eq(&self, other: &Self) -> bool {
        self.equals(other)
    }
}

impl BoundedFaceRecipeData {
    /// Whether the face parts and the edges in order agree.
    pub fn equals(&self, other: &Self) -> bool {
        self.face.equals(&other.face)
            && self.adjacent_edges.len() == other.adjacent_edges.len()
            && self
                .adjacent_edges
                .iter()
                .zip(&other.adjacent_edges)
                .all(|(a, b)| a.equals(b))
    }

    /// Writes the face part, then the edges after their count.
    pub fn save(&self, stream: &mut dyn IRecipeStream) {
        self.face.save(stream);
        stream.write_int(self.adjacent_edges.len() as i32);
        for e in &self.adjacent_edges {
            e.save(stream);
        }
    }

    /// Reads what [`Self::save`] writes, adding the edges after any held.
    pub fn restore(&mut self, stream: &mut dyn IRecipeStream) {
        self.face.restore(stream);
        for _ in 0..read_count(stream) {
            let mut e = EdgeRecipeData::default();
            e.restore(stream);
            self.adjacent_edges.push(e);
        }
    }

    /// Appends its own kind word, the face part's text form, then the edges after their
    /// count.
    pub fn save_to_string(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(b" BF ");
        self.face.save_to_string(out);
        put(out, format_args!(" {}", self.adjacent_edges.len()));
        for e in &self.adjacent_edges {
            e.save_to_string(out);
        }
    }

    /// Reads what [`Self::save_to_string`] writes.
    pub fn restore_from_string(&mut self, t: &mut TextIn<'_>) {
        let _ = t.token();
        self.face.restore_from_string(t);
        let mut n = 0i32;
        t.read_i32(&mut n);
        for _ in 0..n.max(0) {
            let mut e = EdgeRecipeData::default();
            e.restore_from_string(t);
            self.adjacent_edges.push(e);
        }
    }

    /// Appends a diagnostic description.
    pub fn debug(&self, out: &mut String) {
        out.push_str("bounded ");
        self.face.debug(out);
        if !self.adjacent_edges.is_empty() {
            let _ = writeln!(out, " edges ({}):", self.adjacent_edges.len());
            for e in &self.adjacent_edges {
                e.debug(out);
                out.push('\n');
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Any kind
// ---------------------------------------------------------------------------

/// The data of a recipe, of whichever kind.
#[derive(Clone, Debug)]
pub enum RecipeData {
    /// A vertex.
    Vertex(VertexRecipeData),
    /// An edge.
    Edge(EdgeRecipeData),
    /// A face.
    Face(FaceRecipeData),
    /// A face with its bounding edges.
    BoundedFace(BoundedFaceRecipeData),
    /// A body.
    Body(BodyRecipeData),
}

impl PartialEq for RecipeData {
    fn eq(&self, other: &Self) -> bool {
        self.equals(other)
    }
}

impl RecipeData {
    /// The empty data of the kind named `name`, or `None` for an unknown name.
    pub fn make(name: &[u8]) -> Option<Self> {
        Some(match name {
            b"face_recipe_data" => Self::Face(FaceRecipeData::default()),
            b"edge_recipe_data" => Self::Edge(EdgeRecipeData::default()),
            b"vertex_recipe_data" => Self::Vertex(VertexRecipeData::default()),
            b"body_recipe_data" => Self::Body(BodyRecipeData::default()),
            b"bounded_face_recipe_data" => Self::BoundedFace(BoundedFaceRecipeData::default()),
            _ => return None,
        })
    }

    /// The kind name the saved forms carry.
    pub fn name(&self) -> &'static str {
        match self {
            Self::Vertex(_) => "vertex_recipe_data",
            Self::Edge(_) => "edge_recipe_data",
            Self::Face(_) => "face_recipe_data",
            Self::BoundedFace(_) => "bounded_face_recipe_data",
            Self::Body(_) => "body_recipe_data",
        }
    }

    /// The shared part.
    pub fn base(&self) -> &BaseRecipeData {
        match self {
            Self::Vertex(d) => &d.base,
            Self::Edge(d) => &d.base,
            Self::Face(d) => &d.base,
            Self::BoundedFace(d) => &d.face.base,
            Self::Body(d) => &d.base,
        }
    }

    /// The index of the entity's own naming information in the recipe's tag list.
    pub fn tag_index(&self) -> i32 {
        self.base().tag_index
    }

    /// Whether this is face data; a bounded face counts as a face.
    pub fn is_face(&self) -> bool {
        matches!(self, Self::Face(_) | Self::BoundedFace(_))
    }

    /// Whether both are the same kind with equal content.
    pub fn equals(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Vertex(a), Self::Vertex(b)) => a.equals(b),
            (Self::Edge(a), Self::Edge(b)) => a.equals(b),
            (Self::Face(a), Self::Face(b)) => a.equals(b),
            (Self::BoundedFace(a), Self::BoundedFace(b)) => a.equals(b),
            (Self::Body(a), Self::Body(b)) => a.equals(b),
            _ => false,
        }
    }

    /// Writes the stream form.
    pub fn save(&self, stream: &mut dyn IRecipeStream) {
        match self {
            Self::Vertex(d) => d.save(stream),
            Self::Edge(d) => d.save(stream),
            Self::Face(d) => d.save(stream),
            Self::BoundedFace(d) => d.save(stream),
            Self::Body(d) => d.save(stream),
        }
    }

    /// Reads the stream form.
    pub fn restore(&mut self, stream: &mut dyn IRecipeStream) {
        match self {
            Self::Vertex(d) => d.restore(stream),
            Self::Edge(d) => d.restore(stream),
            Self::Face(d) => d.restore(stream),
            Self::BoundedFace(d) => d.restore(stream),
            Self::Body(d) => d.restore(stream),
        }
    }

    /// Appends the text form.
    pub fn save_to_string(&self, out: &mut Vec<u8>) {
        match self {
            Self::Vertex(d) => d.save_to_string(out),
            Self::Edge(d) => d.save_to_string(out),
            Self::Face(d) => d.save_to_string(out),
            Self::BoundedFace(d) => d.save_to_string(out),
            Self::Body(d) => d.save_to_string(out),
        }
    }

    /// Reads the text form.
    pub fn restore_from_string(&mut self, t: &mut TextIn<'_>) {
        match self {
            Self::Vertex(d) => d.restore_from_string(t),
            Self::Edge(d) => d.restore_from_string(t),
            Self::Face(d) => d.restore_from_string(t),
            Self::BoundedFace(d) => d.restore_from_string(t),
            Self::Body(d) => d.restore_from_string(t),
        }
    }

    /// The text form on its own.
    pub fn save_text(&self) -> Vec<u8> {
        let mut out = Vec::new();
        self.save_to_string(&mut out);
        out
    }

    /// Reads the text form from `text`, up to its first zero byte.
    pub fn restore_text(&mut self, text: &[u8]) {
        let end = text.iter().position(|&b| b == 0).unwrap_or(text.len());
        let mut t = TextIn::from_bytes(&text[..end]);
        self.restore_from_string(&mut t);
    }

    /// A diagnostic description.
    pub fn debug(&self) -> String {
        let mut out = String::new();
        match self {
            Self::Vertex(d) => d.debug(&mut out),
            Self::Edge(d) => d.debug(&mut out),
            Self::Face(d) => d.debug(&mut out),
            Self::BoundedFace(d) => d.debug(&mut out),
            Self::Body(d) => d.debug(&mut out),
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn uvo(order: i32, u: [i32; 3], v: [i32; 3]) -> UvOrderData {
        UvOrderData {
            order,
            u: u[0],
            u_left: u[1],
            u_right: u[2],
            v: v[0],
            v_left: v[1],
            v_right: v[2],
        }
    }

    #[test]
    fn uv_orders_compare_by_order_range_and_shift() {
        let s = uvo(4, [1, 0, 2], [2, 1, 3]);
        assert_eq!(
            s.compare_with_computed(&uvo(0, [1, 0, 2], [2, 1, 3])),
            (false, 4)
        );
        assert_eq!(
            s.compare_with_computed(&uvo(4, [1, 9, 9], [2, 9, 9])),
            (true, 1)
        );
        assert_eq!(
            s.compare_with_computed(&uvo(4, [1, 0, 2], [0, 0, 0])),
            (false, 4)
        );
        assert_eq!(
            s.compare_with_computed(&uvo(4, [1, 0, 2], [5, 0, 0])),
            (true, 4)
        );
        assert_eq!(
            s.compare_with_computed(&uvo(4, [3, 0, 0], [2, 0, 0])),
            (true, 4)
        );
        assert_eq!(
            s.compare_with_computed(&uvo(4, [-1, 0, 0], [2, 0, 0])),
            (false, 4)
        );
        assert_eq!(
            s.compare_with_computed(&uvo(5, [1, 0, 2], [7, 7, 7])),
            (true, 2)
        );
        assert_eq!(
            s.compare_with_computed(&uvo(5, [1, 5, 2], [7, 7, 7])),
            (false, 4)
        );
        assert_eq!(
            s.compare_with_computed(&uvo(3, [0, -1, 1], [9, 9, 9])),
            (true, 3)
        );
        assert_eq!(
            s.compare_with_computed(&uvo(6, [3, 2, 4], [9, 9, 9])),
            (true, 3)
        );
        assert_eq!(
            s.compare_with_computed(&uvo(6, [8, 2, 4], [4, 3, 5])),
            (true, 3)
        );
        assert_eq!(
            s.compare_with_computed(&uvo(6, [8, 2, 4], [4, 3, 6])),
            (false, 4)
        );
    }

    #[derive(Default)]
    pub(crate) struct IntStream {
        pub items: Vec<i32>,
        pub bytes: Vec<u8>,
        pos: usize,
        bpos: usize,
    }

    impl IRecipeStream for IntStream {
        fn read_int(&mut self, value: &mut i32) {
            if let Some(&v) = self.items.get(self.pos) {
                *value = v;
            }
            self.pos += 1;
        }
        fn write_int(&mut self, value: i32) {
            self.items.push(value);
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

    fn uv(n: i32) -> UvOrderData {
        UvOrderData {
            order: n,
            u: n + 1,
            u_left: n + 2,
            u_right: n + 3,
            v: n + 4,
            v_left: n + 5,
            v_right: n + 6,
        }
    }

    fn sample_vertex() -> VertexRecipeData {
        let mut orders = BTreeMap::new();
        orders.insert(2, uv(10));
        VertexRecipeData::new(
            4,
            vec![FaceRecipeData::new(1, 0)],
            vec![EdgeRecipeData::new(
                3,
                1,
                7,
                vec![FaceRecipeData::new(5, -1)],
                vec![],
            )],
            orders,
        )
    }

    #[test]
    fn new_data_is_at_the_latest_version_with_no_indexes() {
        let f = FaceRecipeData::default();
        assert_eq!(f.base.version, 8);
        assert_eq!((f.base.tag_index, f.lwd_tag_index), (-1, -1));
        let e = EdgeRecipeData::default();
        assert_eq!((e.lwd_tag_index, e.reference_face), (-1, -1));
    }

    #[test]
    fn the_face_text_form_carries_the_version_but_reading_drops_it() {
        let mut f = FaceRecipeData::new(3, 2);
        f.base.version = 5;
        let mut out = Vec::new();
        f.save_to_string(&mut out);
        assert_eq!(out, b" F 5 3 2");
        let mut back = FaceRecipeData::default();
        back.restore_from_string(&mut TextIn::from_bytes(&out));
        assert_eq!(back.base.version, 8);
        assert_eq!((back.base.tag_index, back.lwd_tag_index), (3, 2));
        // Equality never looks at the version.
        assert!(back.equals(&f));
    }

    #[test]
    fn the_edge_stream_form_ends_with_the_reference_face() {
        let e = EdgeRecipeData::new(1, 2, 9, vec![FaceRecipeData::new(4, 5)], vec![]);
        let mut s = IntStream::default();
        e.save(&mut s);
        assert_eq!(s.items, vec![1, 2, 1, 4, 5, 0, 9]);
        let mut back = EdgeRecipeData::default();
        back.restore(&mut s);
        assert!(back.equals(&e));
    }

    #[test]
    fn the_edge_text_form_puts_the_reference_face_before_the_lists() {
        let e = EdgeRecipeData::new(1, 2, 9, vec![FaceRecipeData::new(4, 5)], vec![]);
        let mut out = Vec::new();
        e.save_to_string(&mut out);
        assert_eq!(out, b" E 8 1 2 9 1 F 8 4 5 0");
        let mut back = EdgeRecipeData::default();
        back.restore_from_string(&mut TextIn::from_bytes(&out));
        assert!(back.equals(&e));
    }

    #[test]
    fn a_vertex_round_trips_in_both_forms() {
        let v = sample_vertex();
        let mut s = IntStream::default();
        v.save(&mut s);
        let mut back = VertexRecipeData::default();
        back.restore(&mut s);
        assert!(back.equals(&v));

        let mut out = Vec::new();
        v.save_to_string(&mut out);
        assert_eq!(
            out,
            b" V 8 4 1 F 8 1 0 1 E 8 3 1 7 1 F 8 5 -1 0 1 2 10 11 12 13 14 15 16".to_vec()
        );
        let mut back = VertexRecipeData::default();
        back.restore_from_string(&mut TextIn::from_bytes(&out));
        assert!(back.equals(&v));
    }

    #[test]
    fn reading_orders_keeps_the_first_value_for_a_face_index() {
        // tag index, no faces, no edges, two orders for face 3.
        let mut s = IntStream {
            items: vec![0, 0, 0, 2, 3, 1, 1, 1, 1, 1, 1, 1, 3, 2, 2, 2, 2, 2, 2, 2],
            ..Default::default()
        };
        let mut v = VertexRecipeData::default();
        v.restore(&mut s);
        assert_eq!(v.uv_orders.len(), 1);
        assert_eq!(v.uv_orders[&3].order, 1);
    }

    #[test]
    fn negative_counts_read_nothing() {
        let mut s = IntStream {
            items: vec![0, -3, -1, -2],
            ..Default::default()
        };
        let mut v = VertexRecipeData::default();
        v.restore(&mut s);
        assert!(v.adjacent_faces.is_empty() && v.reference_edges.is_empty());
        assert!(v.uv_orders.is_empty());
    }

    #[test]
    fn a_bounded_face_writes_both_kind_words() {
        let b = BoundedFaceRecipeData {
            face: FaceRecipeData::new(0, 1),
            adjacent_edges: vec![EdgeRecipeData::new(2, -1, -1, vec![], vec![])],
        };
        let mut out = Vec::new();
        b.save_to_string(&mut out);
        assert_eq!(out, b" BF  F 8 0 1 1 E 8 2 -1 -1 0 0".to_vec());
        let mut back = BoundedFaceRecipeData::default();
        back.restore_from_string(&mut TextIn::from_bytes(&out));
        assert!(back.equals(&b));
    }

    #[test]
    fn kinds_never_equal_each_other_and_unknown_names_make_nothing() {
        let face = RecipeData::Face(FaceRecipeData::new(1, 1));
        let body = RecipeData::Body(BodyRecipeData::new(1, 1));
        assert!(!face.equals(&body));
        assert!(face.equals(&face.clone()));
        assert!(RecipeData::make(b"plane_recipe_data").is_none());
        for name in [
            "face_recipe_data",
            "edge_recipe_data",
            "vertex_recipe_data",
            "body_recipe_data",
            "bounded_face_recipe_data",
        ] {
            assert_eq!(RecipeData::make(name.as_bytes()).unwrap().name(), name);
        }
        assert!(RecipeData::BoundedFace(BoundedFaceRecipeData::default()).is_face());
    }
}
