//! Boost text archives (§2.8): the payload form of the geolocation and STEP extension
//! data.
//!
//! An archive is a run of tokens: the header (signature string and library version),
//! then the saved values. Objects of a class carry the class information (tracking and
//! version) the first time the class is met; pointers carry a class id first, and the
//! export name too the first time a polymorphic class is met. Tracked objects are
//! preceded by a line break and their object id. Strings are written as their byte
//! length, a space and the bytes; booleans as 0/1; doubles in scientific notation with
//! 17 digits after the point.

use crate::error::{Result, TranslatorError};

/// The archive signature.
pub const SIGNATURE: &str = "serialization::archive";

/// The library version the writers put in the header.
pub const LIBRARY_VERSION: u32 = 20;

/// The class id a null pointer is written as.
pub const NULL_POINTER: i64 = -1;

/// A double as the archive prints it: scientific notation with 17 digits after the
/// point and an exponent of at least two digits (`4.00000000000000000e+01`).
#[must_use]
pub fn double(v: f64) -> String {
    if !v.is_finite() {
        return if v.is_nan() {
            "nan".into()
        } else if v > 0.0 {
            "inf".into()
        } else {
            "-inf".into()
        };
    }
    let s = format!("{v:.17e}");
    let (m, e) = s.split_once('e').unwrap_or((&s, "0"));
    let e: i32 = e.parse().unwrap_or(0);
    format!("{m}e{}{:02}", if e < 0 { '-' } else { '+' }, e.abs())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Delimiter {
    None,
    LineBreak,
    Space,
}

/// One class met in an archive.
#[derive(Clone, Debug)]
struct Class {
    key: String,
    initialized: bool,
}

/// Writes a text archive.
#[derive(Debug)]
pub struct ArchiveWriter {
    out: String,
    delimiter: Delimiter,
    classes: Vec<Class>,
    objects: u64,
}

impl Default for ArchiveWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl ArchiveWriter {
    /// An archive with its header written.
    #[must_use]
    pub fn new() -> Self {
        let mut w = Self {
            out: String::new(),
            delimiter: Delimiter::None,
            classes: Vec::new(),
            objects: 0,
        };
        w.string(SIGNATURE);
        w.token(&LIBRARY_VERSION.to_string());
        w
    }

    fn token(&mut self, t: &str) {
        match self.delimiter {
            Delimiter::None => self.delimiter = Delimiter::Space,
            Delimiter::LineBreak => {
                self.out.push('\n');
                self.delimiter = Delimiter::Space;
            }
            Delimiter::Space => self.out.push(' '),
        }
        self.out.push_str(t);
    }

    /// The class id of `key`, registering it on first use; true when it is new.
    fn register(&mut self, key: &str) -> (usize, bool) {
        match self.classes.iter().position(|c| c.key == key) {
            Some(i) => (i, false),
            None => {
                self.classes.push(Class {
                    key: key.to_string(),
                    initialized: false,
                });
                (self.classes.len() - 1, true)
            }
        }
    }

    fn object_id(&mut self) {
        self.delimiter = Delimiter::LineBreak;
        let id = self.objects;
        self.objects += 1;
        self.token(&id.to_string());
    }

    /// The preamble of an object of class `key` saved by value (a member or a base
    /// part): the class information the first time, then the object id when the class
    /// is tracked.
    pub fn object(&mut self, key: &str, tracked: bool) {
        let (id, _) = self.register(key);
        if !self.classes[id].initialized {
            self.token(if tracked { "1" } else { "0" });
            self.token("0");
            self.classes[id].initialized = true;
        }
        if tracked {
            self.object_id();
        }
    }

    /// The preamble of a non-null pointer to an object of class `key`: the class id,
    /// the export name when the class is polymorphic and met for the first time, the
    /// class information the first time, then the object id when the class is tracked.
    pub fn pointer(&mut self, key: &str, polymorphic: bool, tracked: bool) {
        let (id, new) = self.register(key);
        self.token(&id.to_string());
        if !self.classes[id].initialized {
            if new && polymorphic {
                self.string(key);
            }
            self.token(if tracked { "1" } else { "0" });
            self.token("0");
            self.classes[id].initialized = true;
        }
        if tracked {
            self.object_id();
        }
    }

    /// A null pointer.
    pub fn null_pointer(&mut self) {
        self.token(&NULL_POINTER.to_string());
    }

    /// A signed integer.
    pub fn int(&mut self, v: i64) {
        self.token(&v.to_string());
    }

    /// An unsigned integer (counts, sizes).
    pub fn uint(&mut self, v: u64) {
        self.token(&v.to_string());
    }

    /// A boolean (0/1).
    pub fn boolean(&mut self, v: bool) {
        self.token(if v { "1" } else { "0" });
    }

    /// A double.
    pub fn double(&mut self, v: f64) {
        self.token(&double(v));
    }

    /// A string: byte length, a space, the bytes.
    pub fn string(&mut self, s: &str) {
        self.token(&s.len().to_string());
        self.token(s);
    }

    /// The start of a collection: the element count and the element version (0).
    pub fn collection(&mut self, count: usize) {
        self.uint(count as u64);
        self.uint(0);
    }

    /// The archive bytes.
    #[must_use]
    pub fn finish(self) -> Vec<u8> {
        self.out.into_bytes()
    }
}

/// What a pointer read from an archive refers to.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PointerTarget {
    /// A null pointer.
    Null,
    /// An object of the class with this key.
    Class(String),
}

/// Reads a text archive.
#[derive(Debug)]
pub struct ArchiveReader<'a> {
    text: &'a [u8],
    pos: usize,
    classes: Vec<(String, bool)>,
    /// The library version from the header.
    pub library_version: u32,
}

fn bad(msg: impl Into<String>) -> TranslatorError {
    TranslatorError::parse(msg)
}

impl<'a> ArchiveReader<'a> {
    /// Reads the header.
    ///
    /// # Errors
    /// Bytes that do not start with an archive header.
    pub fn new(text: &'a [u8]) -> Result<Self> {
        let mut r = Self {
            text,
            pos: 0,
            classes: Vec::new(),
            library_version: 0,
        };
        if r.string().ok().as_deref() != Some(SIGNATURE) {
            return Err(bad("not a Boost text archive"));
        }
        r.library_version = r.number("library version")?;
        Ok(r)
    }

    fn token(&mut self) -> Result<&'a str> {
        while self.pos < self.text.len() && self.text[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
        let start = self.pos;
        while self.pos < self.text.len() && !self.text[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
        if start == self.pos {
            return Err(bad("archive ends early"));
        }
        std::str::from_utf8(&self.text[start..self.pos]).map_err(|_| bad("archive token"))
    }

    fn number<T: std::str::FromStr>(&mut self, what: &str) -> Result<T> {
        let t = self.token()?;
        t.parse()
            .map_err(|_| bad(format!("bad archive {what} '{t}'")))
    }

    /// A signed integer.
    ///
    /// # Errors
    /// A missing or malformed token.
    pub fn int(&mut self) -> Result<i64> {
        self.number("integer")
    }

    /// An unsigned integer.
    ///
    /// # Errors
    /// A missing or malformed token.
    pub fn uint(&mut self) -> Result<u64> {
        self.number("count")
    }

    /// A boolean.
    ///
    /// # Errors
    /// A token other than 0 or 1.
    pub fn boolean(&mut self) -> Result<bool> {
        match self.token()? {
            "0" => Ok(false),
            "1" => Ok(true),
            t => Err(bad(format!("bad archive flag '{t}'"))),
        }
    }

    /// A double.
    ///
    /// # Errors
    /// A missing or malformed token.
    pub fn double(&mut self) -> Result<f64> {
        self.number("double")
    }

    /// A string.
    ///
    /// # Errors
    /// A bad length or text cut short.
    pub fn string(&mut self) -> Result<String> {
        let n: usize = self.number("string length")?;
        // One separator character, then the bytes.
        let start = self.pos + 1;
        let end = start
            .checked_add(n)
            .filter(|&e| e <= self.text.len())
            .ok_or_else(|| bad("archive string cut short"))?;
        if n == 0 {
            self.pos = start.min(self.text.len());
            return Ok(String::new());
        }
        self.pos = end;
        String::from_utf8(self.text[start..end].to_vec()).map_err(|_| bad("archive string"))
    }

    /// The start of a collection: the element count (the element version is skipped).
    ///
    /// # Errors
    /// A missing or malformed token.
    pub fn collection(&mut self) -> Result<usize> {
        let n = self.uint()?;
        self.uint()?;
        usize::try_from(n).map_err(|_| bad("archive count"))
    }

    fn object_id(&mut self) -> Result<()> {
        self.uint().map(|_| ())
    }

    /// The preamble of an object of class `key` saved by value.
    ///
    /// # Errors
    /// A missing or malformed token.
    pub fn object(&mut self, key: &str) -> Result<()> {
        let tracked = match self.classes.iter().find(|c| c.0 == key) {
            Some(c) => c.1,
            None => {
                let tracked = self.boolean()?;
                self.uint()?;
                self.classes.push((key.to_string(), tracked));
                tracked
            }
        };
        if tracked {
            self.object_id()?;
        }
        Ok(())
    }

    /// The preamble of a pointer. `key` names the class of a non-polymorphic pointer;
    /// `None` reads a polymorphic one, whose class comes from the archive.
    ///
    /// # Errors
    /// A missing or malformed token, or a class id out of order.
    pub fn pointer(&mut self, key: Option<&str>) -> Result<PointerTarget> {
        let id = self.int()?;
        if id == NULL_POINTER {
            return Ok(PointerTarget::Null);
        }
        let id = usize::try_from(id).map_err(|_| bad("bad archive class id"))?;
        let (name, tracked) = if id < self.classes.len() {
            self.classes[id].clone()
        } else if id == self.classes.len() {
            let name = match key {
                Some(k) => k.to_string(),
                None => self.string()?,
            };
            let tracked = self.boolean()?;
            self.uint()?;
            self.classes.push((name.clone(), tracked));
            (name, tracked)
        } else {
            return Err(bad("archive class id out of order"));
        };
        if tracked {
            self.object_id()?;
        }
        Ok(PointerTarget::Class(name))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tokens_classes_and_strings() {
        let mut w = ArchiveWriter::new();
        w.pointer("list", false, true);
        w.collection(2);
        w.pointer("Derived", true, false);
        w.object("Base", false);
        w.string("two words");
        w.pointer("Derived", true, false);
        w.object("Base", false);
        w.string("");
        w.boolean(true);
        w.double(0.5);
        let text = String::from_utf8(w.finish()).unwrap();
        assert_eq!(
            text,
            "22 serialization::archive 20 0 1 0\n0 2 0 1 7 Derived 0 0 0 0 9 two words 1 0  \
             1 5.00000000000000000e-01"
        );
        let mut r = ArchiveReader::new(text.as_bytes()).unwrap();
        assert_eq!(r.library_version, 20);
        assert_eq!(
            r.pointer(Some("list")).unwrap(),
            PointerTarget::Class("list".into())
        );
        assert_eq!(r.collection().unwrap(), 2);
        assert_eq!(
            r.pointer(None).unwrap(),
            PointerTarget::Class("Derived".into())
        );
        r.object("Base").unwrap();
        assert_eq!(r.string().unwrap(), "two words");
        assert_eq!(
            r.pointer(None).unwrap(),
            PointerTarget::Class("Derived".into())
        );
        r.object("Base").unwrap();
        assert_eq!(r.string().unwrap(), "");
        assert!(r.boolean().unwrap());
        assert_eq!(r.double().unwrap(), 0.5);
        assert!(r.int().is_err());

        let mut w = ArchiveWriter::new();
        w.null_pointer();
        let text = w.finish();
        assert_eq!(text, b"22 serialization::archive 20 -1");
        let mut r = ArchiveReader::new(&text).unwrap();
        assert_eq!(r.pointer(Some("x")).unwrap(), PointerTarget::Null);
        assert!(ArchiveReader::new(b"3 abc 1").is_err());
    }

    #[test]
    fn doubles() {
        assert_eq!(double(40.0), "4.00000000000000000e+01");
        assert_eq!(double(0.0), "0.00000000000000000e+00");
        assert_eq!(double(1.5e-107), "1.49999999999999985e-107");
    }
}
