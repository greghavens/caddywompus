//! The polygon meshes of an FBX file, as `addByTSMFile` converts them to
//! T-Spline bodies (§5.1, a `.fbx` file).
//!
//! The file is read as a node tree, binary or ASCII. The meshes are found
//! by a depth-first pre-order walk of the scene's model hierarchy: the root
//! first, then each node's children in the order the file connects them,
//! each node's own mesh before its children. A node counts when its
//! attribute is a polygon mesh, or a subdivision surface (whose base meshes
//! count). Nothing is triangulated.
//!
//! A mesh's positions are its raw control points: no node transform, unit
//! scale or axis conversion is applied, so the numbers are used as cm in
//! the file's own axes. Every control point becomes a cage vertex, used or
//! not, with weight 1; coincident points stay separate (no welding). Each
//! polygon becomes a face whose loop is its stored corner order, starting
//! at its first corner; polygons sharing a pair of control points share the
//! edge. Edge and vertex creases of the mesh are carried over.
//!
//! A mesh whose cage is not valid (a corner index out of range, fewer than
//! three corners, a repeated corner, an edge with three or more faces, or
//! neighbours wound against each other) gives no surface. A valid cage is
//! split into its connected pieces, in the order of their first face; a
//! piece without a face is skipped.

use std::collections::HashMap;
use std::io::Read;

use cw_math::Point3;
use flate2::read::ZlibDecoder;

use crate::cage::Cage;

/// The tag of a binary FBX file.
const BINARY_TAG: &[u8] = b"Kaydara FBX Binary  \0";

/// The largest array the reader accepts, in elements.
const MAX_ARRAY: usize = 1 << 28;

/// A failure to read an FBX file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FbxError {
    message: String,
}

impl FbxError {
    fn new(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
        }
    }

    /// The failure's text.
    #[must_use]
    pub fn message(&self) -> &str {
        &self.message
    }
}

fn bad(message: &str) -> FbxError {
    FbxError::new(message)
}

/// One property value of a node.
#[derive(Clone, Debug, PartialEq)]
enum Prop {
    Int(i64),
    Float(f64),
    Str(String),
    Ints(Vec<i64>),
    Floats(Vec<f64>),
    Raw,
}

impl Prop {
    fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s),
            _ => None,
        }
    }

    fn floats(&self) -> Option<Vec<f64>> {
        match self {
            Self::Floats(v) => Some(v.clone()),
            Self::Ints(v) => Some(v.iter().map(|&i| i as f64).collect()),
            Self::Float(f) => Some(vec![*f]),
            Self::Int(i) => Some(vec![*i as f64]),
            _ => None,
        }
    }

    fn ints(&self) -> Option<Vec<i64>> {
        match self {
            Self::Ints(v) => Some(v.clone()),
            Self::Int(i) => Some(vec![*i]),
            Self::Floats(v) if v.iter().all(|f| f.fract() == 0.0) => {
                Some(v.iter().map(|&f| f as i64).collect())
            }
            Self::Float(f) if f.fract() == 0.0 => Some(vec![*f as i64]),
            _ => None,
        }
    }
}

/// A node of the file's tree.
#[derive(Clone, Debug, Default, PartialEq)]
struct Node {
    name: String,
    props: Vec<Prop>,
    children: Vec<Node>,
}

impl Node {
    fn child(&self, name: &str) -> Option<&Node> {
        self.children.iter().find(|c| c.name == name)
    }

    /// The node's values as one list: its own properties, or, for the
    /// ASCII `*N { a: … }` array form, the properties of its `a` child.
    fn values(&self) -> Vec<Prop> {
        match self.child("a") {
            Some(a) => a.props.clone(),
            None => self
                .props
                .iter()
                .filter(|p| !matches!(p, Prop::Str(s) if s.starts_with('*')))
                .cloned()
                .collect(),
        }
    }

    fn floats(&self) -> Option<Vec<f64>> {
        let mut out = Vec::new();
        for p in self.values() {
            out.extend(p.floats()?);
        }
        Some(out)
    }

    fn ints(&self) -> Option<Vec<i64>> {
        let mut out = Vec::new();
        for p in self.values() {
            out.extend(p.ints()?);
        }
        Some(out)
    }
}

// ---------------------------------------------------------------------------
// Binary reader
// ---------------------------------------------------------------------------

struct Binary<'a> {
    bytes: &'a [u8],
    at: usize,
    wide: bool,
}

impl<'a> Binary<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8], FbxError> {
        let end = self
            .at
            .checked_add(n)
            .filter(|&e| e <= self.bytes.len())
            .ok_or_else(|| bad("the FBX file ends inside a record"))?;
        let out = &self.bytes[self.at..end];
        self.at = end;
        Ok(out)
    }

    fn u8(&mut self) -> Result<u8, FbxError> {
        Ok(self.take(1)?[0])
    }

    fn u32(&mut self) -> Result<u32, FbxError> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().expect("4")))
    }

    fn u64(&mut self) -> Result<u64, FbxError> {
        Ok(u64::from_le_bytes(self.take(8)?.try_into().expect("8")))
    }

    fn offset(&mut self) -> Result<u64, FbxError> {
        if self.wide {
            self.u64()
        } else {
            Ok(u64::from(self.u32()?))
        }
    }

    fn array<T>(&mut self, size: usize, read: impl Fn(&[u8]) -> T) -> Result<Vec<T>, FbxError> {
        let length = self.u32()? as usize;
        let encoding = self.u32()?;
        let stored = self.u32()? as usize;
        if length > MAX_ARRAY {
            return Err(bad("an FBX array is too large"));
        }
        let data = self.take(stored)?;
        let raw: Vec<u8> = match encoding {
            0 => data.to_vec(),
            1 => {
                let mut out = Vec::with_capacity(length * size);
                ZlibDecoder::new(data)
                    .take((length * size) as u64 + 1)
                    .read_to_end(&mut out)
                    .map_err(|_| bad("an FBX array does not inflate"))?;
                out
            }
            _ => return Err(bad("an FBX array has an unknown encoding")),
        };
        if raw.len() != length * size {
            return Err(bad("an FBX array has the wrong size"));
        }
        Ok(raw.chunks_exact(size).map(read).collect())
    }

    fn prop(&mut self) -> Result<Prop, FbxError> {
        let le = |b: &[u8]| -> [u8; 8] {
            let mut out = [0; 8];
            out[..b.len()].copy_from_slice(b);
            out
        };
        Ok(match self.u8()? {
            b'Y' => Prop::Int(i64::from(i16::from_le_bytes(
                self.take(2)?.try_into().expect("2"),
            ))),
            b'C' => Prop::Int(i64::from(self.u8()?)),
            b'I' => Prop::Int(i64::from(i32::from_le_bytes(
                self.take(4)?.try_into().expect("4"),
            ))),
            b'L' => Prop::Int(i64::from_le_bytes(self.take(8)?.try_into().expect("8"))),
            b'F' => Prop::Float(f64::from(f32::from_le_bytes(
                self.take(4)?.try_into().expect("4"),
            ))),
            b'D' => Prop::Float(f64::from_le_bytes(self.take(8)?.try_into().expect("8"))),
            b'f' => Prop::Floats(self.array(4, |b| {
                f64::from(f32::from_le_bytes(b.try_into().expect("4")))
            })?),
            b'd' => Prop::Floats(self.array(8, |b| f64::from_le_bytes(le(b)))?),
            b'l' => Prop::Ints(self.array(8, |b| i64::from_le_bytes(le(b)))?),
            b'i' => Prop::Ints(self.array(4, |b| {
                i64::from(i32::from_le_bytes(b.try_into().expect("4")))
            })?),
            b'b' => Prop::Ints(self.array(1, |b| i64::from(b[0]))?),
            b'S' => {
                let n = self.u32()? as usize;
                let text = self.take(n)?;
                // A binary name is `name\0\x01Class`; keep it as `Class::name`.
                let text = match text.windows(2).position(|w| w == [0, 1]) {
                    Some(i) => {
                        let (name, class) = (&text[..i], &text[i + 2..]);
                        let mut joined = class.to_vec();
                        joined.extend_from_slice(b"::");
                        joined.extend_from_slice(name);
                        joined
                    }
                    None => text.to_vec(),
                };
                Prop::Str(String::from_utf8_lossy(&text).into_owned())
            }
            b'R' => {
                let n = self.u32()? as usize;
                self.take(n)?;
                Prop::Raw
            }
            _ => return Err(bad("an FBX property has an unknown type")),
        })
    }

    /// One node record, or `None` at a null record.
    fn node(&mut self) -> Result<Option<Node>, FbxError> {
        let end = usize::try_from(self.offset()?).map_err(|_| bad("an FBX offset overflows"))?;
        let count = self.offset()?;
        let _list_length = self.offset()?;
        let name_length = self.u8()? as usize;
        let name = String::from_utf8_lossy(self.take(name_length)?).into_owned();
        if end == 0 {
            return Ok(None);
        }
        if end > self.bytes.len() || end < self.at {
            return Err(bad("an FBX record ends outside the file"));
        }
        let mut node = Node {
            name,
            ..Node::default()
        };
        for _ in 0..count {
            node.props.push(self.prop()?);
        }
        while self.at < end {
            match self.node()? {
                Some(child) => node.children.push(child),
                None => break,
            }
        }
        self.at = end;
        Ok(Some(node))
    }
}

fn read_binary(bytes: &[u8]) -> Result<Node, FbxError> {
    let version = u32::from_le_bytes(
        bytes
            .get(23..27)
            .ok_or_else(|| bad("the FBX header is cut short"))?
            .try_into()
            .expect("4"),
    );
    let mut reader = Binary {
        bytes,
        at: 27,
        wide: version >= 7500,
    };
    let header = if reader.wide { 25 } else { 13 };
    let mut root = Node::default();
    while reader.at + header <= bytes.len() {
        match reader.node()? {
            Some(node) => root.children.push(node),
            None => break,
        }
    }
    Ok(root)
}

// ---------------------------------------------------------------------------
// ASCII reader
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq)]
enum Token {
    Key(String),
    Word(String),
    Str(String),
    Comma,
    Open,
    Close,
}

fn tokens(text: &str) -> Result<Vec<Token>, FbxError> {
    let mut out = Vec::new();
    let mut chars = text.chars().peekable();
    while let Some(&c) = chars.peek() {
        match c {
            ';' => while chars.next_if(|&c| c != '\n').is_some() {},
            c if c.is_whitespace() => {
                chars.next();
            }
            ',' => {
                chars.next();
                out.push(Token::Comma);
            }
            '{' => {
                chars.next();
                out.push(Token::Open);
            }
            '}' => {
                chars.next();
                out.push(Token::Close);
            }
            '"' => {
                chars.next();
                let mut s = String::new();
                loop {
                    match chars.next() {
                        Some('"') => break,
                        Some(c) => s.push(c),
                        None => return Err(bad("an FBX string is not closed")),
                    }
                }
                out.push(Token::Str(s));
            }
            _ => {
                let mut s = String::new();
                while let Some(c) = chars.next_if(|&c| !c.is_whitespace() && !",{}:\";".contains(c))
                {
                    s.push(c);
                }
                if s.is_empty() {
                    // A stray `:`.
                    chars.next();
                    continue;
                }
                if chars.next_if_eq(&':').is_some() {
                    out.push(Token::Key(s));
                } else {
                    out.push(Token::Word(s));
                }
            }
        }
    }
    Ok(out)
}

fn word(s: &str) -> Prop {
    if let Ok(i) = s.parse::<i64>() {
        Prop::Int(i)
    } else if let Ok(f) = s.parse::<f64>() {
        Prop::Float(f)
    } else {
        Prop::Str(s.to_string())
    }
}

fn ascii_nodes(tokens: &[Token], at: &mut usize) -> Result<Vec<Node>, FbxError> {
    let mut nodes = Vec::new();
    while *at < tokens.len() {
        let name = match &tokens[*at] {
            Token::Close => return Ok(nodes),
            Token::Key(name) => name.clone(),
            _ => return Err(bad("an FBX node does not start with a name")),
        };
        *at += 1;
        let mut node = Node {
            name,
            ..Node::default()
        };
        // Values, separated by commas (a list may run over several lines).
        loop {
            match tokens.get(*at) {
                Some(Token::Word(w)) => node.props.push(word(w)),
                Some(Token::Str(s)) => node.props.push(Prop::Str(s.clone())),
                _ => break,
            }
            *at += 1;
            if tokens.get(*at) == Some(&Token::Comma) {
                *at += 1;
            } else {
                break;
            }
        }
        if tokens.get(*at) == Some(&Token::Open) {
            *at += 1;
            node.children = ascii_nodes(tokens, at)?;
            if tokens.get(*at) != Some(&Token::Close) {
                return Err(bad("an FBX node is not closed"));
            }
            *at += 1;
        }
        nodes.push(node);
    }
    Ok(nodes)
}

fn read_ascii(bytes: &[u8]) -> Result<Node, FbxError> {
    let text = String::from_utf8_lossy(bytes);
    let tokens = tokens(&text)?;
    let mut at = 0;
    let children = ascii_nodes(&tokens, &mut at)?;
    if at != tokens.len() {
        return Err(bad("an FBX node is closed without being opened"));
    }
    Ok(Node {
        children,
        ..Node::default()
    })
}

// ---------------------------------------------------------------------------
// Meshes
// ---------------------------------------------------------------------------

/// A polygon mesh read from the file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PolygonMesh {
    /// The control points, in file order.
    pub points: Vec<Point3>,
    /// The polygons, each its control-point indices in stored order.
    pub polygons: Vec<Vec<i64>>,
    /// The creased edges, as control-point index pairs.
    pub creased_edges: Vec<(i64, i64)>,
    /// The creased (sharp) control points.
    pub creased_points: Vec<i64>,
}

/// A node identity: a number (7.x files) or a `Class::name` (6.x files).
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
enum Key {
    Id(i64),
    Name(String),
}

fn key(prop: &Prop) -> Option<Key> {
    match prop {
        Prop::Int(i) => Some(Key::Id(*i)),
        Prop::Str(s) => Some(Key::Name(s.clone())),
        _ => None,
    }
}

/// The mesh data of a geometry node (or a 6.x mesh model).
fn mesh_of(node: &Node) -> Option<PolygonMesh> {
    let coordinates = node.child("Vertices")?.floats()?;
    let indices = node.child("PolygonVertexIndex")?.ints()?;
    let points = coordinates
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[x, y, z]| Point3::new(x, y, z))
        .collect();
    let mut polygons = Vec::new();
    let mut current = Vec::new();
    for index in &indices {
        if *index < 0 {
            current.push(!index);
            polygons.push(std::mem::take(&mut current));
        } else {
            current.push(*index);
        }
    }
    if !current.is_empty() {
        polygons.push(current);
    }
    let mut mesh = PolygonMesh {
        points,
        polygons,
        ..PolygonMesh::default()
    };
    // Edge creases are given per edge; each edge is named by the polygon
    // corner it starts at.
    if let (Some(edges), Some(layer)) = (
        node.child("Edges").and_then(Node::ints),
        node.child("LayerElementEdgeCrease"),
    ) && let Some(values) = layer.child("EdgeCrease").and_then(Node::floats)
    {
        let mut corner_edges = Vec::new();
        for polygon in &mesh.polygons {
            for i in 0..polygon.len() {
                corner_edges.push((polygon[i], polygon[(i + 1) % polygon.len()]));
            }
        }
        for (&edge, &value) in edges.iter().zip(&values) {
            if value > 0.0
                && let Some(&pair) = usize::try_from(edge).ok().and_then(|e| corner_edges.get(e))
            {
                mesh.creased_edges.push(pair);
            }
        }
    }
    if let Some(values) = node
        .child("LayerElementVertexCrease")
        .and_then(|l| l.child("VertexCrease"))
        .and_then(Node::floats)
    {
        mesh.creased_points = values
            .iter()
            .enumerate()
            .filter(|(_, v)| **v > 0.0)
            .map(|(i, _)| i as i64)
            .collect();
    }
    Some(mesh)
}

/// The class of an object node: its last string property (`Mesh`, `Null`,
/// `SubDiv`, …).
fn class_of(node: &Node) -> Option<&str> {
    node.props.iter().rev().find_map(Prop::as_str)
}

/// The meshes of a parsed file, in the walk order of the module docs.
fn meshes_of(root: &Node) -> Vec<PolygonMesh> {
    let Some(objects) = root.child("Objects") else {
        return Vec::new();
    };
    let objects_by_key: HashMap<Key, &Node> = objects
        .children
        .iter()
        .filter_map(|n| Some((key(n.props.first()?)?, n)))
        .collect();
    // Object → object connections, children in file order under each parent.
    let mut children: HashMap<Key, Vec<Key>> = HashMap::new();
    if let Some(connections) = root.child("Connections") {
        for c in connections
            .children
            .iter()
            .filter(|c| c.name == "C" || c.name == "Connect")
        {
            if c.props.first().and_then(Prop::as_str) != Some("OO") {
                continue;
            }
            if let (Some(child), Some(parent)) =
                (c.props.get(1).and_then(key), c.props.get(2).and_then(key))
            {
                children.entry(parent).or_default().push(child);
            }
        }
    }
    let is_model = |k: &Key| objects_by_key.get(k).is_some_and(|n| n.name == "Model");
    let geometry = |k: &Key| {
        objects_by_key
            .get(k)
            .copied()
            .filter(|n| n.name == "Geometry")
    };
    // A node's own meshes: connected mesh geometry (a subdivision surface
    // contributes its base meshes), or the 6.x mesh data in the model.
    let own = |model: &Key| -> Vec<PolygonMesh> {
        let mut out = Vec::new();
        if let Some(node) = objects_by_key.get(model)
            && let Some(mesh) = mesh_of(node)
        {
            out.push(mesh);
        }
        for child in children.get(model).into_iter().flatten() {
            let Some(g) = geometry(child) else { continue };
            match class_of(g) {
                Some("Mesh") => out.extend(mesh_of(g)),
                Some("SubDiv") => {
                    for base in children.get(child).into_iter().flatten() {
                        if let Some(b) = geometry(base).filter(|b| class_of(b) == Some("Mesh")) {
                            out.extend(mesh_of(b));
                        }
                    }
                }
                _ => {}
            }
        }
        out
    };
    let root_key = if objects_by_key.contains_key(&Key::Name("Model::Scene".to_string()))
        || children.contains_key(&Key::Name("Model::Scene".to_string()))
    {
        Key::Name("Model::Scene".to_string())
    } else {
        Key::Id(0)
    };
    let mut out = Vec::new();
    let mut stack = vec![root_key];
    let mut seen = std::collections::HashSet::new();
    while let Some(node) = stack.pop() {
        if !seen.insert(node.clone()) {
            continue;
        }
        out.extend(own(&node));
        let models: Vec<Key> = children
            .get(&node)
            .into_iter()
            .flatten()
            .filter(|k| is_model(k))
            .cloned()
            .collect();
        stack.extend(models.into_iter().rev());
    }
    out
}

/// Reads the polygon meshes of an FBX file's bytes, binary or ASCII.
pub fn read_fbx_meshes(bytes: &[u8]) -> Result<Vec<PolygonMesh>, FbxError> {
    let root = if bytes.starts_with(BINARY_TAG) {
        read_binary(bytes)?
    } else {
        read_ascii(bytes)?
    };
    Ok(meshes_of(&root))
}

/// The cages of a polygon mesh: the whole mesh as one cage, checked, then
/// split into its connected pieces (see the module docs). An invalid mesh
/// gives no cage.
#[must_use]
pub fn mesh_cages(mesh: &PolygonMesh) -> Vec<Cage> {
    let Some(cage) = whole_cage(mesh) else {
        return Vec::new();
    };
    pieces(mesh, &cage)
}

fn whole_cage(mesh: &PolygonMesh) -> Option<Cage> {
    if mesh
        .points
        .iter()
        .any(|p| !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()))
    {
        return None;
    }
    let mut cage = Cage::new();
    for &p in &mesh.points {
        cage.push_vertex(p);
    }
    let n = mesh.points.len() as i64;
    for polygon in &mesh.polygons {
        if polygon.iter().any(|&i| i < 0 || i >= n) {
            return None;
        }
        let raw: Vec<u32> = polygon.iter().map(|&i| i as u32).collect();
        cage.check_face_loop(&raw).ok()?;
        cage.push_face_loop(&raw);
    }
    for &(a, b) in &mesh.creased_edges {
        if let Some(edge) = cage.find_edge(a as u32, b as u32) {
            cage.set_edge_creased(edge, true);
        }
    }
    for &v in &mesh.creased_points {
        if (0..n).contains(&v) {
            cage.set_vertex_sharp(v as u32, true);
        }
    }
    Some(cage)
}

/// Splits a whole-mesh cage into its connected pieces, in the order of each
/// piece's first face. A single piece is the cage itself.
fn pieces(mesh: &PolygonMesh, whole: &Cage) -> Vec<Cage> {
    let n = mesh.points.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    for polygon in &mesh.polygons {
        let first = find(&mut parent, polygon[0] as usize);
        for &v in &polygon[1..] {
            let root = find(&mut parent, v as usize);
            parent[root] = first;
        }
    }
    let used: std::collections::HashSet<usize> = mesh
        .polygons
        .iter()
        .flatten()
        .map(|&v| find(&mut parent, v as usize))
        .collect();
    let roots: std::collections::HashSet<usize> = (0..n).map(|v| find(&mut parent, v)).collect();
    if roots.len() == 1 {
        return vec![whole.clone()];
    }
    let mut order: Vec<usize> = Vec::new();
    for polygon in &mesh.polygons {
        let root = find(&mut parent, polygon[0] as usize);
        if !order.contains(&root) {
            order.push(root);
        }
    }
    debug_assert!(order.iter().all(|r| used.contains(r)));
    order
        .into_iter()
        .map(|root| {
            let vertices: Vec<usize> = (0..n).filter(|&v| find(&mut parent, v) == root).collect();
            let piece = PolygonMesh {
                points: vertices.iter().map(|&v| mesh.points[v]).collect(),
                polygons: mesh
                    .polygons
                    .iter()
                    .filter(|p| find(&mut parent, p[0] as usize) == root)
                    .map(|p| {
                        p.iter()
                            .map(|&v| {
                                vertices.binary_search(&(v as usize)).expect("in piece") as i64
                            })
                            .collect()
                    })
                    .collect(),
                creased_edges: mesh
                    .creased_edges
                    .iter()
                    .filter_map(|&(a, b)| {
                        let a = vertices.binary_search(&(a as usize)).ok()?;
                        let b = vertices.binary_search(&(b as usize)).ok()?;
                        Some((a as i64, b as i64))
                    })
                    .collect(),
                creased_points: mesh
                    .creased_points
                    .iter()
                    .filter_map(|&v| vertices.binary_search(&(v as usize)).ok().map(|i| i as i64))
                    .collect(),
            };
            whole_cage(&piece).expect("a piece of a valid cage is valid")
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const CUBE_ASCII: &str = "; FBX 7.4.0 project file
FBXHeaderExtension:  {
\tFBXVersion: 7400
}
Objects:  {
\tGeometry: 100, \"Geometry::Cube\", \"Mesh\" {
\t\tVertices: *24 {
\t\t\ta: 0,0,0,1,0,0,1,1,0,0,1,0,0,0,1,1,0,1,1,1,1,0,1,1
\t\t}
\t\tPolygonVertexIndex: *24 {
\t\t\ta: 0,3,2,-2,4,5,6,-8,0,1,5,-5,1,2,6,-6,2,3,7,-7,3,0,4,-8
\t\t}
\t}
\tModel: 200, \"Model::Cube\", \"Mesh\" {
\t}
\tGeometry: 101, \"Geometry::Quad\", \"Mesh\" {
\t\tVertices: *12 {
\t\t\ta: 5,0,0,6,0,0,6,1,0,5,1,0
\t\t}
\t\tPolygonVertexIndex: *4 {
\t\t\ta: 0,1,2,-4
\t\t}
\t}
\tModel: 201, \"Model::Quad\", \"Mesh\" {
\t}
}
Connections:  {
\tC: \"OO\",201,0
\tC: \"OO\",200,0
\tC: \"OO\",100,200
\tC: \"OO\",101,201
}
";

    #[test]
    fn ascii_meshes_come_in_walk_order() {
        let meshes = read_fbx_meshes(CUBE_ASCII.as_bytes()).unwrap();
        assert_eq!(meshes.len(), 2);
        // The quad's model is connected to the root first.
        assert_eq!(meshes[0].points.len(), 4);
        assert_eq!(meshes[0].polygons, [vec![0, 1, 2, 3]]);
        assert_eq!(meshes[1].points.len(), 8);
        assert_eq!(meshes[1].polygons[0], [0, 3, 2, 1]);
        let cages = mesh_cages(&meshes[1]);
        assert_eq!(cages.len(), 1);
        let cage = &cages[0];
        assert_eq!(
            (cage.vertex_count(), cage.edge_count(), cage.face_count()),
            (8, 12, 6)
        );
        let first = cage.faces().next().unwrap();
        let loop_: Vec<u32> = first.vertices().iter().map(|v| v.index()).collect();
        assert_eq!(loop_, [0, 3, 2, 1]);
    }

    /// Writes one binary node record with its properties and children.
    fn record(out: &mut Vec<u8>, wide: bool, name: &str, props: &[Vec<u8>], children: &[Vec<u8>]) {
        let offset = |v: usize| -> Vec<u8> {
            if wide {
                (v as u64).to_le_bytes().to_vec()
            } else {
                (v as u32).to_le_bytes().to_vec()
            }
        };
        let base = out.len();
        let list: Vec<u8> = props.concat();
        let header = 3 * offset(0).len() + 1 + name.len();
        let nested: Vec<u8> = if children.is_empty() {
            Vec::new()
        } else {
            let mut n = Vec::new();
            for child in children {
                n.extend(child);
            }
            n.extend(vec![0; 3 * offset(0).len() + 1]);
            n
        };
        let end = base + header + list.len() + nested.len();
        out.extend(offset(end));
        out.extend(offset(props.len()));
        out.extend(offset(list.len()));
        out.push(name.len() as u8);
        out.extend(name.as_bytes());
        out.extend(list);
        out.extend(nested);
    }

    /// A binary file with the quad of the ASCII test, its index array
    /// zlib-compressed. Children are laid out at their final offsets.
    fn binary_quad(version: u32) -> Vec<u8> {
        use std::io::Write;
        let wide = version >= 7500;
        let string = |s: &[u8]| -> Vec<u8> {
            let mut p = vec![b'S'];
            p.extend((s.len() as u32).to_le_bytes());
            p.extend(s);
            p
        };
        let long = |v: i64| -> Vec<u8> {
            let mut p = vec![b'L'];
            p.extend(v.to_le_bytes());
            p
        };
        let doubles = |v: &[f64]| -> Vec<u8> {
            let mut p = vec![b'd'];
            p.extend((v.len() as u32).to_le_bytes());
            p.extend(0u32.to_le_bytes());
            p.extend(((v.len() * 8) as u32).to_le_bytes());
            for x in v {
                p.extend(x.to_le_bytes());
            }
            p
        };
        let ints_zlib = |v: &[i32]| -> Vec<u8> {
            let raw: Vec<u8> = v.iter().flat_map(|x| x.to_le_bytes()).collect();
            let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
            z.write_all(&raw).unwrap();
            let z = z.finish().unwrap();
            let mut p = vec![b'i'];
            p.extend((v.len() as u32).to_le_bytes());
            p.extend(1u32.to_le_bytes());
            p.extend((z.len() as u32).to_le_bytes());
            p.extend(z);
            p
        };
        // Records hold absolute end offsets, so each is written in place:
        // a child is built at the position it will occupy.
        let mut out = BINARY_TAG.to_vec();
        out.extend([0x1A, 0x00]);
        out.extend(version.to_le_bytes());
        let width = if wide { 8 } else { 4 };
        let header =
            |name: &str, props: &[Vec<u8>]| 3 * width + 1 + name.len() + props.concat().len();
        let build =
            |at: usize, name: &str, props: Vec<Vec<u8>>, kids: Vec<(&str, Vec<Vec<u8>>)>| {
                // Lay the children out after this record's header.
                let mut cursor = at + header(name, &props);
                let mut children = Vec::new();
                for (kid, kid_props) in kids {
                    let mut buf = vec![0; cursor];
                    record(&mut buf, wide, kid, &kid_props, &[]);
                    let bytes = buf.split_off(cursor);
                    cursor += bytes.len();
                    children.push(bytes);
                }
                let mut buf = vec![0; at];
                record(&mut buf, wide, name, &props, &children);
                buf.split_off(at)
            };
        let geometry_at = out.len() + header("Objects", &[]);
        let geometry = build(
            geometry_at,
            "Geometry",
            vec![long(101), string(b"Quad\0\x01Geometry"), string(b"Mesh")],
            vec![
                (
                    "Vertices",
                    vec![doubles(&[5., 0., 0., 6., 0., 0., 6., 1., 0., 5., 1., 0.])],
                ),
                ("PolygonVertexIndex", vec![ints_zlib(&[0, 1, 2, -4])]),
            ],
        );
        let model_at = geometry_at + geometry.len();
        let model = build(
            model_at,
            "Model",
            vec![long(201), string(b"Quad\0\x01Model"), string(b"Mesh")],
            vec![],
        );
        let at = out.len();
        let mut buf = vec![0; at];
        record(&mut buf, wide, "Objects", &[], &[geometry, model]);
        out.extend(buf.split_off(at));
        let connections = build(
            out.len(),
            "Connections",
            vec![],
            vec![
                ("C", vec![string(b"OO"), long(201), long(0)]),
                ("C", vec![string(b"OO"), long(101), long(201)]),
            ],
        );
        out.extend(connections);
        out.extend(vec![0; 3 * width + 1]);
        out
    }

    #[test]
    fn binary_meshes_read_in_both_record_widths() {
        for version in [7400, 7500] {
            let meshes = read_fbx_meshes(&binary_quad(version)).unwrap();
            assert_eq!(meshes.len(), 1, "{version}");
            assert_eq!(meshes[0].points[1], Point3::new(6.0, 0.0, 0.0));
            assert_eq!(meshes[0].polygons, [vec![0, 1, 2, 3]]);
        }
    }

    #[test]
    fn invalid_meshes_give_no_cage_and_pieces_split() {
        let quad = |o: f64| {
            vec![
                Point3::new(o, 0.0, 0.0),
                Point3::new(o + 1.0, 0.0, 0.0),
                Point3::new(o + 1.0, 1.0, 0.0),
                Point3::new(o, 1.0, 0.0),
            ]
        };
        let mut points = quad(0.0);
        points.extend(quad(5.0));
        // Two separate quads: two pieces, in face order.
        let mesh = PolygonMesh {
            points: points.clone(),
            polygons: vec![vec![4, 5, 6, 7], vec![0, 1, 2, 3]],
            ..PolygonMesh::default()
        };
        let cages = mesh_cages(&mesh);
        assert_eq!(cages.len(), 2);
        assert_eq!(cages[0].vertices().next().unwrap().position().x, 5.0);
        // An unused point is its own piece and is skipped.
        let mut lone = mesh.clone();
        lone.points.push(Point3::new(9.0, 9.0, 9.0));
        assert_eq!(mesh_cages(&lone).len(), 2);
        // One quad with an unused point: two pieces, the point skipped.
        let one = PolygonMesh {
            points: lone.points.clone(),
            polygons: vec![vec![0, 1, 2, 3]],
            ..PolygonMesh::default()
        };
        assert_eq!(mesh_cages(&one).len(), 1);
        for polygons in [
            vec![vec![0, 1, 9]],
            vec![vec![0, 1]],
            vec![vec![0, 1, 2, 0, 3]],
            vec![vec![0, 1, 2, 3], vec![1, 0, 4, 5], vec![1, 0, 6, 7]],
            vec![vec![0, 1, 2, 3], vec![0, 1, 5, 4]],
        ] {
            let bad = PolygonMesh {
                points: points.clone(),
                polygons: polygons.clone(),
                ..PolygonMesh::default()
            };
            assert!(mesh_cages(&bad).is_empty(), "{polygons:?}");
        }
    }

    #[test]
    fn a_file_without_meshes_has_none() {
        assert!(
            read_fbx_meshes(b"; FBX\nObjects: {\n}\n")
                .unwrap()
                .is_empty()
        );
        assert!(read_fbx_meshes(b"Objects: {").is_err());
    }
}
