//! Pack files: the binary container every SVF scene stream uses.
//!
//! A pack file starts with its type name (a 32-bit length and the bytes) and the
//! container version 2. Each entry starts with the 32-bit index of its type in the
//! file's type table, followed by the entry's own fields. The file ends with the type
//! table (count, then class name, type name and version per type), the entry offsets
//! and two 32-bit words: the offset of the offset table and the offset of the type
//! table. The 64-bit variant writes the counts
//! as 64-bit variable integers and the offsets as 64-bit words.
//!
//! Integers are little-endian; the variable-length forms are base-128 with the high
//! bit marking a continuation, signed ones zig-zag encoded first.

/// The 32-bit pack file type.
pub const PACK_FILE: &str = "Autodesk.CloudPlatform.PackFile";
/// The 64-bit pack file type.
pub const PACK_FILE_64: &str = "Autodesk.CloudPlatform.PackFile64";
/// The container version written after the type name.
pub const PACK_FILE_VERSION: u32 = 2;

/// One entry type of a pack file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TypeSetEntry {
    /// The class identifier.
    pub class: String,
    /// The entry type identifier.
    pub kind: String,
    /// The entry version.
    pub version: u32,
}

/// A placement as a pack file stores it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PackTransform {
    /// No transform (kind 4).
    None,
    /// A translation (kind 0).
    Translation([f64; 3]),
    /// A rotation quaternion (x, y, z, w) and a translation (kind 1).
    RotationTranslation([f32; 4], [f64; 3]),
    /// A uniform scale, a rotation and a translation (kind 2).
    UniformScaleRotationTranslation(f32, [f32; 4], [f64; 3]),
    /// A 3 x 3 matrix (row by row) and a translation (kind 3).
    Affine([f32; 9], [f64; 3]),
}

/// A pack file being written in memory.
#[derive(Clone, Debug)]
pub struct PackWriter {
    buf: Vec<u8>,
    wide: bool,
    types: Vec<TypeSetEntry>,
    offsets: Vec<u64>,
}

impl PackWriter {
    /// A pack file of the given type (`PACK_FILE` or `PACK_FILE_64`).
    #[must_use]
    pub fn new(pack_type: &str) -> Self {
        let mut w = Self {
            buf: Vec::new(),
            wide: pack_type == PACK_FILE_64,
            types: Vec::new(),
            offsets: Vec::new(),
        };
        w.u32(u32::try_from(pack_type.len()).unwrap_or(u32::MAX));
        w.bytes(pack_type.as_bytes());
        w.u32(PACK_FILE_VERSION);
        w
    }

    /// The number of bytes written so far.
    #[must_use]
    pub fn len(&self) -> usize {
        self.buf.len()
    }

    /// Whether nothing was written (never: the header is written at once).
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }

    /// The number of entries begun.
    #[must_use]
    pub fn entry_count(&self) -> usize {
        self.offsets.len()
    }

    /// Starts an entry: records its offset and writes its type index, adding the type
    /// to the table on first use.
    pub fn begin_entry(&mut self, class: &str, kind: &str, version: u32) {
        self.offsets.push(self.buf.len() as u64);
        let index = match self
            .types
            .iter()
            .position(|t| t.class == class && t.kind == kind && t.version == version)
        {
            Some(i) => i,
            None => {
                self.types.push(TypeSetEntry {
                    class: class.to_owned(),
                    kind: kind.to_owned(),
                    version,
                });
                self.types.len() - 1
            }
        };
        self.u32(u32::try_from(index).unwrap_or(u32::MAX));
    }

    /// Raw bytes.
    pub fn bytes(&mut self, b: &[u8]) {
        self.buf.extend_from_slice(b);
    }

    /// An unsigned byte.
    pub fn u8(&mut self, v: u8) {
        self.buf.push(v);
    }

    /// A 16-bit word.
    pub fn u16(&mut self, v: u16) {
        self.bytes(&v.to_le_bytes());
    }

    /// A 32-bit word.
    pub fn u32(&mut self, v: u32) {
        self.bytes(&v.to_le_bytes());
    }

    /// A signed 32-bit word.
    pub fn i32(&mut self, v: i32) {
        self.bytes(&v.to_le_bytes());
    }

    /// A 64-bit word.
    pub fn u64(&mut self, v: u64) {
        self.bytes(&v.to_le_bytes());
    }

    /// A single-precision float.
    pub fn f32(&mut self, v: f32) {
        self.bytes(&v.to_le_bytes());
    }

    /// A double-precision float.
    pub fn f64(&mut self, v: f64) {
        self.bytes(&v.to_le_bytes());
    }

    /// A variable-length unsigned integer.
    pub fn u32v(&mut self, v: u32) {
        self.u64v(u64::from(v));
    }

    /// A variable-length unsigned 64-bit integer.
    pub fn u64v(&mut self, mut v: u64) {
        loop {
            let b = (v & 0x7f) as u8;
            v >>= 7;
            if v == 0 {
                self.u8(b);
                return;
            }
            self.u8(b | 0x80);
        }
    }

    /// A variable-length signed integer (zig-zag).
    pub fn i32v(&mut self, v: i32) {
        self.u32v(((v >> 31) ^ (v << 1)) as u32);
    }

    /// A string: its byte length as a variable integer, then the UTF-8 bytes.
    pub fn string(&mut self, s: &str) {
        self.u32v(u32::try_from(s.len()).unwrap_or(u32::MAX));
        self.bytes(s.as_bytes());
    }

    /// Three single-precision floats.
    pub fn vec3f(&mut self, v: [f32; 3]) {
        for c in v {
            self.f32(c);
        }
    }

    /// Three double-precision floats.
    pub fn vec3d(&mut self, v: [f64; 3]) {
        for c in v {
            self.f64(c);
        }
    }

    /// A placement: its kind byte, then its parts.
    pub fn transform(&mut self, t: &PackTransform) {
        match *t {
            PackTransform::None => self.u8(4),
            PackTransform::Translation(d) => {
                self.u8(0);
                self.vec3d(d);
            }
            PackTransform::RotationTranslation(q, d) => {
                self.u8(1);
                for c in q {
                    self.f32(c);
                }
                self.vec3d(d);
            }
            PackTransform::UniformScaleRotationTranslation(s, q, d) => {
                self.u8(2);
                self.f32(s);
                for c in q {
                    self.f32(c);
                }
                self.vec3d(d);
            }
            PackTransform::Affine(m, d) => {
                self.u8(3);
                for c in m {
                    self.f32(c);
                }
                self.vec3d(d);
            }
        }
    }

    /// A reference to an entry of another pack file: the file's name and the index.
    pub fn pack_reference(&mut self, file: &str, index: u32) {
        self.string(file);
        self.u32v(index);
    }

    /// An instance tree path: its length, then each step.
    pub fn path_id(&mut self, path: &[u32]) {
        self.u32v(u32::try_from(path.len()).unwrap_or(u32::MAX));
        for &p in path {
            self.u32v(p);
        }
    }

    /// Writes the type table, the offsets and the trailer and returns the file.
    #[must_use]
    pub fn finish(mut self) -> Vec<u8> {
        let types_offset = self.buf.len() as u64;
        let types = std::mem::take(&mut self.types);
        let offsets = std::mem::take(&mut self.offsets);
        if !types.is_empty() {
            if self.wide {
                self.u64v(types.len() as u64);
            } else {
                self.u32v(u32::try_from(types.len()).unwrap_or(u32::MAX));
            }
            for t in &types {
                self.string(&t.class);
                self.string(&t.kind);
                self.u32v(t.version);
            }
        }
        let offsets_offset = self.buf.len() as u64;
        if self.wide {
            self.u64v(offsets.len() as u64);
            for &o in &offsets {
                self.u64(o);
            }
            self.u64(offsets_offset);
            self.u64(types_offset);
        } else {
            self.u32v(u32::try_from(offsets.len()).unwrap_or(u32::MAX));
            for &o in &offsets {
                self.u32(o as u32);
            }
            self.u32(offsets_offset as u32);
            self.u32(types_offset as u32);
        }
        self.buf
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn variable_integers_are_base_128() {
        let mut w = PackWriter::new(PACK_FILE);
        let start = w.len();
        w.u32v(0);
        w.u32v(127);
        w.u32v(128);
        w.u32v(300);
        w.i32v(-1);
        w.i32v(1);
        let b = w.finish();
        assert_eq!(
            &b[start..start + 8],
            &[0, 0x7f, 0x80, 0x01, 0xac, 0x02, 1, 2]
        );
    }

    #[test]
    fn the_trailer_points_at_the_tables() {
        let mut w = PackWriter::new(PACK_FILE);
        assert_eq!(w.len(), 4 + PACK_FILE.len() + 4);
        w.begin_entry("A", "AData", 2);
        w.u8(7);
        w.begin_entry("A", "AData", 2);
        w.u8(8);
        let b = w.finish();
        let n = b.len();
        let offsets_at = u32::from_le_bytes(b[n - 8..n - 4].try_into().unwrap()) as usize;
        let types_at = u32::from_le_bytes(b[n - 4..].try_into().unwrap()) as usize;
        // One type: count, "A", "AData", version.
        assert_eq!(
            &b[types_at..offsets_at],
            &[1, 1, b'A', 5, b'A', b'D', b'a', b't', b'a', 2]
        );
        // Two entries, the second after the first's index word and byte.
        assert_eq!(b[offsets_at], 2);
        let first = u32::from_le_bytes(b[offsets_at + 1..offsets_at + 5].try_into().unwrap());
        let second = u32::from_le_bytes(b[offsets_at + 5..offsets_at + 9].try_into().unwrap());
        assert_eq!(first as usize, 4 + PACK_FILE.len() + 4);
        assert_eq!(second, first + 5);
    }
}
