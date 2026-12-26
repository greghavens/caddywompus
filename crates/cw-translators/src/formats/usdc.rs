//! The binary USD layer ("crate" files, `.usdc`), version 0.8.0: the root layer of a
//! `.usdz` package and the `.usdc`/`.usd` targets.
//!
//! Layout: an 88-byte bootstrap (`PXR-USDC`, version, table-of-contents offset), the
//! out-of-line values, then the six structural sections (tokens, strings, fields, field
//! sets, paths, specs) and the table of contents. Structural integer arrays use the
//! format's delta/width coding; every compressed block is a single LZ4 block of literals.

use std::collections::HashMap;

use super::usd::{Attribute, Layer, Prim, Specifier, Value};

/// The format version written.
pub const VERSION: [u8; 3] = [0, 8, 0];

// Value type numbers.
const T_BOOL: u64 = 1;
const T_INT: u64 = 3;
const T_FLOAT: u64 = 8;
const T_DOUBLE: u64 = 9;
const T_TOKEN: u64 = 11;
const T_ASSET: u64 = 12;
const T_MATRIX4D: u64 = 15;
const T_VEC2F: u64 = 20;
const T_VEC3F: u64 = 24;
const T_VEC4F: u64 = 28;
const T_TOKEN_LIST_OP: u64 = 32;
const T_PATH_LIST_OP: u64 = 34;
const T_REFERENCE_LIST_OP: u64 = 35;
const T_TOKEN_VECTOR: u64 = 41;
const T_SPECIFIER: u64 = 42;
const T_VARIABILITY: u64 = 44;

// Spec types.
const SPEC_ATTRIBUTE: i32 = 1;
const SPEC_PRIM: i32 = 6;
const SPEC_PSEUDO_ROOT: i32 = 7;
const SPEC_RELATIONSHIP: i32 = 8;

// List-op header bits.
const LIST_EXPLICIT: u8 = 1;
const LIST_HAS_EXPLICIT: u8 = 1 << 1;
const LIST_HAS_PREPENDED: u8 = 1 << 5;

const ARRAY_BIT: u64 = 1 << 63;
const INLINE_BIT: u64 = 1 << 62;

fn rep(ty: u64, inline: bool, payload: u64) -> u64 {
    (ty << 48) | if inline { INLINE_BIT } else { 0 } | (payload & ((1 << 48) - 1))
}

/// The bytes of an LZ4 block holding `data` as one run of literals.
fn lz4_literals(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len() + data.len() / 255 + 2);
    let n = data.len();
    if n < 15 {
        out.push((n as u8) << 4);
    } else {
        out.push(0xF0);
        let mut rest = n - 15;
        while rest >= 255 {
            out.push(255);
            rest -= 255;
        }
        out.push(rest as u8);
    }
    out.extend_from_slice(data);
    out
}

/// The format's fast-compression wrapper: a zero chunk-count byte, then one LZ4 block.
#[must_use]
pub fn fast_compress(data: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8];
    out.extend(lz4_literals(data));
    out
}

/// The integer coding of structural arrays: the most common delta between neighbours
/// (starting from 0), two-bit width codes (common, 8, 16 or 32 bits) four to a byte, then
/// the deltas that are not the common one.
#[must_use]
pub fn encode_ints(values: &[i32]) -> Vec<u8> {
    let mut deltas = Vec::with_capacity(values.len());
    let mut prev = 0i32;
    for &v in values {
        deltas.push(v.wrapping_sub(prev));
        prev = v;
    }
    let mut counts: HashMap<i32, usize> = HashMap::new();
    for &d in &deltas {
        *counts.entry(d).or_default() += 1;
    }
    let common = counts
        .iter()
        .max_by(|a, b| a.1.cmp(b.1).then(b.0.cmp(a.0)))
        .map_or(0, |(&d, _)| d);
    let mut out = common.to_le_bytes().to_vec();
    let mut codes = vec![0u8; values.len().div_ceil(4)];
    let mut vints = Vec::new();
    for (i, &d) in deltas.iter().enumerate() {
        let code = if d == common {
            0
        } else if i8::try_from(d).is_ok() {
            vints.push(d as i8 as u8);
            1
        } else if let Ok(v) = i16::try_from(d) {
            vints.extend_from_slice(&v.to_le_bytes());
            2
        } else {
            vints.extend_from_slice(&d.to_le_bytes());
            3
        };
        codes[i / 4] |= code << (2 * (i % 4));
    }
    out.extend(codes);
    out.extend(vints);
    out
}

/// A compressed integer array as it appears in a section: its compressed size, then the
/// compressed coding.
fn compressed_ints(out: &mut Vec<u8>, values: &[i32]) {
    let c = fast_compress(&encode_ints(values));
    out.extend_from_slice(&(c.len() as u64).to_le_bytes());
    out.extend(c);
}

#[derive(Default)]
struct Tables {
    tokens: Vec<String>,
    token_ix: HashMap<String, u32>,
    strings: Vec<u32>,
    fields: Vec<(u32, u64)>,
    field_ix: HashMap<(u32, u64), u32>,
    fieldsets: Vec<u32>,
    fieldset_ix: HashMap<Vec<u32>, u32>,
    /// Path tree in preorder: (parent preorder index, element token, is property).
    paths: Vec<(Option<usize>, u32, bool)>,
    specs: Vec<(u32, u32, i32)>,
    data: Vec<u8>,
}

impl Tables {
    fn token(&mut self, s: &str) -> u32 {
        if let Some(&i) = self.token_ix.get(s) {
            return i;
        }
        let i = self.tokens.len() as u32;
        self.tokens.push(s.into());
        self.token_ix.insert(s.into(), i);
        i
    }

    fn string(&mut self, s: &str) -> u32 {
        let t = self.token(s);
        if let Some(i) = self.strings.iter().position(|&x| x == t) {
            return i as u32;
        }
        self.strings.push(t);
        (self.strings.len() - 1) as u32
    }

    /// Writes out-of-line value bytes; returns their file offset.
    fn put(&mut self, bytes: &[u8]) -> u64 {
        let off = (BOOT_SIZE + self.data.len()) as u64;
        self.data.extend_from_slice(bytes);
        off
    }

    fn field(&mut self, name: &str, rep: u64) -> u32 {
        let key = (self.token(name), rep);
        if let Some(&i) = self.field_ix.get(&key) {
            return i;
        }
        let i = self.fields.len() as u32;
        self.fields.push(key);
        self.field_ix.insert(key, i);
        i
    }

    fn fieldset(&mut self, fields: Vec<u32>) -> u32 {
        if let Some(&i) = self.fieldset_ix.get(&fields) {
            return i;
        }
        let i = self.fieldsets.len() as u32;
        self.fieldsets.extend_from_slice(&fields);
        self.fieldsets.push(u32::MAX);
        self.fieldset_ix.insert(fields, i);
        i
    }

    fn path(&mut self, parent: Option<usize>, element: &str, property: bool) -> usize {
        let t = self.token(element);
        self.paths.push((parent, t, property));
        self.paths.len() - 1
    }

    fn token_vector(&mut self, items: &[&str]) -> u64 {
        let mut b = (items.len() as u64).to_le_bytes().to_vec();
        for s in items {
            let t = self.token(s);
            b.extend_from_slice(&t.to_le_bytes());
        }
        let off = self.put(&b);
        rep(T_TOKEN_VECTOR, false, off)
    }

    fn value(&mut self, v: &Value) -> u64 {
        fn f32s(v: &[f32]) -> Vec<u8> {
            v.iter().flat_map(|x| x.to_le_bytes()).collect()
        }
        let array = |t: &mut Self, ty: u64, count: usize, body: Vec<u8>| {
            let mut b = (count as u64).to_le_bytes().to_vec();
            b.extend(body);
            let off = t.put(&b);
            rep(ty, false, off) | ARRAY_BIT
        };
        match v {
            Value::Token(s) => {
                let i = self.token(s);
                rep(T_TOKEN, true, u64::from(i))
            }
            Value::Asset(s) => {
                let i = self.token(s);
                rep(T_ASSET, true, u64::from(i))
            }
            Value::Bool(b) => rep(T_BOOL, true, u64::from(*b)),
            Value::Int(v) => rep(T_INT, true, u64::from(*v as u32)),
            Value::Float4(v) => {
                let off = self.put(&f32s(v));
                rep(T_VEC4F, false, off)
            }
            Value::Float(f) => rep(T_FLOAT, true, u64::from(f.to_bits())),
            Value::Double(d) => {
                let off = self.put(&d.to_le_bytes());
                rep(T_DOUBLE, false, off)
            }
            Value::Color3f(c) => {
                let off = self.put(&f32s(c));
                rep(T_VEC3F, false, off)
            }
            Value::IntArray(a) => array(
                self,
                T_INT,
                a.len(),
                a.iter().flat_map(|x| x.to_le_bytes()).collect(),
            ),
            Value::Float3Array(a) | Value::Point3fArray(a) | Value::Normal3fArray(a) => {
                array(self, T_VEC3F, a.len(), f32s(a.as_flattened()))
            }
            Value::TexCoord2fArray(a) => array(self, T_VEC2F, a.len(), f32s(a.as_flattened())),
            Value::TokenArray(a) => {
                let body = a.iter().flat_map(|s| self.token(s).to_le_bytes()).collect();
                array(self, T_TOKEN, a.len(), body)
            }
            Value::Matrix4d(m) => {
                let b: Vec<u8> = m
                    .as_flattened()
                    .iter()
                    .flat_map(|x| x.to_le_bytes())
                    .collect();
                let off = self.put(&b);
                rep(T_MATRIX4D, false, off)
            }
        }
    }

    fn path_list_op(&mut self, path: u32) -> u64 {
        let mut b = vec![LIST_EXPLICIT | LIST_HAS_EXPLICIT];
        b.extend_from_slice(&1u64.to_le_bytes());
        b.extend_from_slice(&path.to_le_bytes());
        let off = self.put(&b);
        rep(T_PATH_LIST_OP, false, off)
    }
}

const BOOT_SIZE: usize = 88;

/// Path indices of a prim tree, resolved before the specs refer to them.
struct PathMap(HashMap<String, u32>);

fn collect_paths(t: &mut Tables, map: &mut PathMap, p: &Prim, parent: usize, parent_path: &str) {
    let path = format!("{parent_path}/{}", p.name);
    let me = t.path(Some(parent), &p.name, false);
    map.0.insert(path.clone(), me as u32);
    for a in &p.attributes {
        let i = t.path(Some(me), &a.name, true);
        map.0.insert(format!("{path}.{}", a.name), i as u32);
    }
    for (name, _) in &p.relationships {
        let i = t.path(Some(me), name, true);
        map.0.insert(format!("{path}.{name}"), i as u32);
    }
    for c in &p.children {
        collect_paths(t, map, c, me, &path);
    }
}

fn attribute_spec(t: &mut Tables, map: &PathMap, a: &Attribute, path: u32) {
    let mut f = Vec::new();
    let r = rep(T_TOKEN, true, u64::from(t.token(a.type_name)));
    f.push(t.field("typeName", r));
    if a.uniform {
        f.push(t.field("variability", rep(T_VARIABILITY, true, 1)));
    }
    if let Some(v) = &a.value {
        let r = t.value(v);
        f.push(t.field("default", r));
    }
    if let Some(src) = &a.connection {
        let target = map.0.get(src).copied().unwrap_or(0);
        let r = t.path_list_op(target);
        f.push(t.field("connectionPaths", r));
    }
    if let Some(i) = a.interpolation {
        let r = rep(T_TOKEN, true, u64::from(t.token(i)));
        f.push(t.field("interpolation", r));
    }
    let fs = t.fieldset(f);
    t.specs.push((path, fs, SPEC_ATTRIBUTE));
}

fn prim_spec(t: &mut Tables, map: &PathMap, p: &Prim, parent_path: &str) {
    let path = format!("{parent_path}/{}", p.name);
    let me = map.0[&path];
    let mut f = Vec::new();
    let spec = match p.specifier {
        Specifier::Def => 0,
        Specifier::Class => 2,
    };
    f.push(t.field("specifier", rep(T_SPECIFIER, true, spec)));
    let r = rep(T_TOKEN, true, u64::from(t.token(p.type_name)));
    f.push(t.field("typeName", r));
    if let Some(k) = p.kind {
        let r = rep(T_TOKEN, true, u64::from(t.token(k)));
        f.push(t.field("kind", r));
    }
    if !p.api_schemas.is_empty() {
        let mut b = vec![LIST_HAS_PREPENDED];
        b.extend_from_slice(&(p.api_schemas.len() as u64).to_le_bytes());
        for s in &p.api_schemas {
            b.extend_from_slice(&t.token(s).to_le_bytes());
        }
        let off = t.put(&b);
        f.push(t.field("apiSchemas", rep(T_TOKEN_LIST_OP, false, off)));
    }
    if !p.references.is_empty() {
        let mut b = vec![LIST_HAS_PREPENDED];
        b.extend_from_slice(&(p.references.len() as u64).to_le_bytes());
        for r in &p.references {
            // Asset path (empty: this layer), prim path, layer offset, custom data.
            b.extend_from_slice(&t.string("").to_le_bytes());
            b.extend_from_slice(&map.0.get(r).copied().unwrap_or(0).to_le_bytes());
            b.extend_from_slice(&0f64.to_le_bytes());
            b.extend_from_slice(&1f64.to_le_bytes());
            b.extend_from_slice(&0u64.to_le_bytes());
        }
        let off = t.put(&b);
        f.push(t.field("references", rep(T_REFERENCE_LIST_OP, false, off)));
    }
    let props: Vec<&str> = p
        .attributes
        .iter()
        .map(|a| a.name.as_str())
        .chain(p.relationships.iter().map(|r| r.0.as_str()))
        .collect();
    if !props.is_empty() {
        let r = t.token_vector(&props);
        f.push(t.field("properties", r));
    }
    if !p.children.is_empty() {
        let names: Vec<&str> = p.children.iter().map(|c| c.name.as_str()).collect();
        let r = t.token_vector(&names);
        f.push(t.field("primChildren", r));
    }
    let fs = t.fieldset(f);
    t.specs.push((me, fs, SPEC_PRIM));
    for a in &p.attributes {
        attribute_spec(t, map, a, map.0[&format!("{path}.{}", a.name)]);
    }
    for (name, target) in &p.relationships {
        let mut f = vec![t.field("variability", rep(T_VARIABILITY, true, 1))];
        let r = t.path_list_op(map.0.get(target).copied().unwrap_or(0));
        f.push(t.field("targetPaths", r));
        let fs = t.fieldset(f);
        t.specs
            .push((map.0[&format!("{path}.{name}")], fs, SPEC_RELATIONSHIP));
    }
    for c in &p.children {
        prim_spec(t, map, c, &path);
    }
}

/// The layer as a crate file.
#[must_use]
pub fn write_usdc(layer: &Layer) -> Vec<u8> {
    let mut t = Tables::default();
    // The empty token first; the pseudo-root's element is never read.
    t.token("");
    let root = t.path(None, "", false);
    let mut map = PathMap(HashMap::new());
    for p in &layer.prims {
        collect_paths(&mut t, &mut map, p, root, "");
    }
    // Connection and relationship targets may name property paths of other prims;
    // properties are already in the tree. A target outside it is an error of the caller.
    let mut f = Vec::new();
    let r = rep(T_TOKEN, true, u64::from(t.token(&layer.default_prim)));
    f.push(t.field("defaultPrim", r));
    let off = t.put(&layer.meters_per_unit.to_le_bytes());
    f.push(t.field("metersPerUnit", rep(T_DOUBLE, false, off)));
    if let Some(axis) = layer.up_axis {
        let r = rep(T_TOKEN, true, u64::from(t.token(axis)));
        f.push(t.field("upAxis", r));
    }
    let names: Vec<&str> = layer.prims.iter().map(|p| p.name.as_str()).collect();
    let r = t.token_vector(&names);
    f.push(t.field("primChildren", r));
    let fs = t.fieldset(f);
    t.specs.push((root as u32, fs, SPEC_PSEUDO_ROOT));
    for p in &layer.prims {
        prim_spec(&mut t, &map, p, "");
    }
    serialize(&t)
}

fn serialize(t: &Tables) -> Vec<u8> {
    let mut out = vec![0u8; BOOT_SIZE];
    out.extend_from_slice(&t.data);
    let mut sections: Vec<(&str, usize, usize)> = Vec::new();
    let mut section = |out: &mut Vec<u8>, name: &'static str, body: Vec<u8>| {
        sections.push((name, out.len(), body.len()));
        out.extend(body);
    };
    // Tokens: count, then the NUL-terminated strings, compressed.
    let mut chars = Vec::new();
    for s in &t.tokens {
        chars.extend_from_slice(s.as_bytes());
        chars.push(0);
    }
    let c = fast_compress(&chars);
    let mut b = (t.tokens.len() as u64).to_le_bytes().to_vec();
    b.extend_from_slice(&(chars.len() as u64).to_le_bytes());
    b.extend_from_slice(&(c.len() as u64).to_le_bytes());
    b.extend(c);
    section(&mut out, "TOKENS", b);
    let mut b = (t.strings.len() as u64).to_le_bytes().to_vec();
    for s in &t.strings {
        b.extend_from_slice(&s.to_le_bytes());
    }
    section(&mut out, "STRINGS", b);
    // Fields: token indices coded, value representations compressed raw.
    let mut b = (t.fields.len() as u64).to_le_bytes().to_vec();
    let toks: Vec<i32> = t.fields.iter().map(|f| f.0 as i32).collect();
    compressed_ints(&mut b, &toks);
    let reps: Vec<u8> = t.fields.iter().flat_map(|f| f.1.to_le_bytes()).collect();
    let c = fast_compress(&reps);
    b.extend_from_slice(&(c.len() as u64).to_le_bytes());
    b.extend(c);
    section(&mut out, "FIELDS", b);
    let mut b = (t.fieldsets.len() as u64).to_le_bytes().to_vec();
    let sets: Vec<i32> = t.fieldsets.iter().map(|&x| x as i32).collect();
    compressed_ints(&mut b, &sets);
    section(&mut out, "FIELDSETS", b);
    // Paths in preorder with their jumps: the offset to the next sibling when there are
    // both a child and a sibling, -1 child only, 0 sibling only, -2 neither.
    let n = t.paths.len();
    let mut children: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (i, p) in t.paths.iter().enumerate() {
        if let Some(parent) = p.0 {
            children[parent].push(i);
        }
    }
    let mut order = Vec::with_capacity(n);
    let mut jumps = vec![0i32; n];
    fn walk(
        i: usize,
        next_sibling: bool,
        children: &[Vec<usize>],
        order: &mut Vec<usize>,
        jumps: &mut [i32],
    ) {
        let at = order.len();
        order.push(i);
        let kids = &children[i];
        for (k, &c) in kids.iter().enumerate() {
            walk(c, k + 1 < kids.len(), children, order, jumps);
        }
        let has_child = !kids.is_empty();
        jumps[at] = match (has_child, next_sibling) {
            (true, true) => (order.len() - at) as i32,
            (true, false) => -1,
            (false, true) => 0,
            (false, false) => -2,
        };
    }
    walk(0, false, &children, &mut order, &mut jumps);
    let path_ix: Vec<i32> = order.iter().map(|&i| i as i32).collect();
    let elems: Vec<i32> = order
        .iter()
        .map(|&i| {
            let (_, tok, prop) = t.paths[i];
            if prop { -(tok as i32) } else { tok as i32 }
        })
        .collect();
    let mut b = (n as u64).to_le_bytes().to_vec();
    b.extend_from_slice(&(n as u64).to_le_bytes());
    compressed_ints(&mut b, &path_ix);
    compressed_ints(&mut b, &elems);
    compressed_ints(&mut b, &jumps);
    section(&mut out, "PATHS", b);
    let mut b = (t.specs.len() as u64).to_le_bytes().to_vec();
    let col = |f: fn(&(u32, u32, i32)) -> i32| t.specs.iter().map(f).collect::<Vec<i32>>();
    compressed_ints(&mut b, &col(|s| s.0 as i32));
    compressed_ints(&mut b, &col(|s| s.1 as i32));
    compressed_ints(&mut b, &col(|s| s.2));
    section(&mut out, "SPECS", b);
    let toc = out.len() as u64;
    out.extend_from_slice(&(sections.len() as u64).to_le_bytes());
    for (name, start, size) in &sections {
        let mut nm = [0u8; 16];
        nm[..name.len()].copy_from_slice(name.as_bytes());
        out.extend_from_slice(&nm);
        out.extend_from_slice(&(*start as u64).to_le_bytes());
        out.extend_from_slice(&(*size as u64).to_le_bytes());
    }
    out[..8].copy_from_slice(b"PXR-USDC");
    out[8..11].copy_from_slice(&VERSION);
    out[16..24].copy_from_slice(&toc.to_le_bytes());
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Reads back a literal-only LZ4 block behind the chunk-count byte.
    fn fast_decompress(c: &[u8]) -> Vec<u8> {
        assert_eq!(c[0], 0);
        let token = c[1];
        assert_eq!(token & 0x0F, 0);
        let mut len = usize::from(token >> 4);
        let mut i = 2;
        if len == 15 {
            loop {
                let b = c[i];
                i += 1;
                len += usize::from(b);
                if b != 255 {
                    break;
                }
            }
        }
        assert_eq!(c.len(), i + len);
        c[i..].to_vec()
    }

    fn decode_ints(b: &[u8], n: usize) -> Vec<i32> {
        let common = i32::from_le_bytes(b[..4].try_into().unwrap());
        let codes = &b[4..4 + n.div_ceil(4)];
        let mut v = &b[4 + n.div_ceil(4)..];
        let mut prev = 0i32;
        (0..n)
            .map(|i| {
                let d = match (codes[i / 4] >> (2 * (i % 4))) & 3 {
                    0 => common,
                    1 => {
                        let x = i32::from(v[0] as i8);
                        v = &v[1..];
                        x
                    }
                    2 => {
                        let x = i32::from(i16::from_le_bytes([v[0], v[1]]));
                        v = &v[2..];
                        x
                    }
                    _ => {
                        let x = i32::from_le_bytes(v[..4].try_into().unwrap());
                        v = &v[4..];
                        x
                    }
                };
                prev = prev.wrapping_add(d);
                prev
            })
            .collect()
    }

    #[test]
    fn integer_coding_and_literal_blocks_round_trip() {
        let vals = [0, 1, 2, 3, 4, -1, 300, 300, 70_000, -2, i32::MAX, 5];
        let enc = encode_ints(&vals);
        // The common delta here is 1.
        assert_eq!(&enc[..4], &1i32.to_le_bytes());
        assert_eq!(decode_ints(&enc, vals.len()), vals);
        for n in [0usize, 14, 15, 16, 269, 270, 600] {
            let data: Vec<u8> = (0..n).map(|i| i as u8).collect();
            assert_eq!(fast_decompress(&fast_compress(&data)), data);
        }
    }

    #[test]
    fn bootstrap_and_table_of_contents() {
        let layer = Layer {
            default_prim: "r".into(),
            meters_per_unit: 0.01,
            up_axis: Some("Z"),
            prims: vec![Prim::def("Xform", "r")],
        };
        let b = write_usdc(&layer);
        assert_eq!(&b[..8], b"PXR-USDC");
        assert_eq!(&b[8..11], &[0, 8, 0]);
        let toc = u64::from_le_bytes(b[16..24].try_into().unwrap()) as usize;
        assert_eq!(u64::from_le_bytes(b[toc..toc + 8].try_into().unwrap()), 6);
        let names: Vec<String> = (0..6)
            .map(|i| {
                let s = &b[toc + 8 + i * 32..toc + 8 + i * 32 + 16];
                String::from_utf8(s.iter().take_while(|&&c| c != 0).copied().collect()).unwrap()
            })
            .collect();
        assert_eq!(
            names,
            ["TOKENS", "STRINGS", "FIELDS", "FIELDSETS", "PATHS", "SPECS"]
        );
        // Tokens: "", "r", the field names and values in first-use order.
        let tok = toc + 8 + 16;
        let start = u64::from_le_bytes(b[tok..tok + 8].try_into().unwrap()) as usize;
        let count = u64::from_le_bytes(b[start..start + 8].try_into().unwrap()) as usize;
        let chars = fast_decompress(
            &b[start + 24..]
                [..u64::from_le_bytes(b[start + 16..start + 24].try_into().unwrap()) as usize],
        );
        let tokens: Vec<&[u8]> = chars.split(|&c| c == 0).take(count).collect();
        assert_eq!(&tokens[..2], &[b"".as_slice(), b"r".as_slice()]);
        assert!(tokens.contains(&b"defaultPrim".as_slice()));
        assert!(tokens.contains(&b"primChildren".as_slice()));
    }
}
