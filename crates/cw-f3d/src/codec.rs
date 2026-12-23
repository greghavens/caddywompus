//! Primitive encodings shared by every container stream.
//!
//! All integers are little-endian and nothing is aligned or padded. Strings come in two forms:
//!
//! * a narrow string ([`NarrowString`]): `u32` byte count, then the bytes (ASCII in practice);
//! * a wide string ([`WideString`]): `u32` count of UTF-16 code units, then the units in
//!   little-endian order.
//!
//! Neither form has a terminator, neither may be longer than [`MAX_STRING_LEN`], and both keep
//! their content exactly as stored: identifiers
//! such as type ids are compared byte for byte and written back unchanged, case included.

use std::fmt;
use std::mem::size_of;

use crate::error::{F3dError, Result};

/// The longest string Fusion reads: a narrow string of more bytes, or a wide string of more
/// UTF-16 units, makes the stream unreadable (Fusion reports the file as corrupt).
pub const MAX_STRING_LEN: u32 = 2_097_152;

/// A narrow string: bytes with a `u32` length prefix. The content is kept verbatim; it is ASCII
/// in every document seen so far, but no encoding is enforced.
#[derive(Clone, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct NarrowString(Vec<u8>);

impl NarrowString {
    /// A string with exactly these bytes.
    #[must_use]
    pub fn from_bytes(bytes: impl Into<Vec<u8>>) -> Self {
        Self(bytes.into())
    }

    /// The stored bytes.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.0
    }

    /// The content as text, when it is valid UTF-8.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        std::str::from_utf8(&self.0).ok()
    }

    /// Number of bytes.
    #[must_use]
    pub fn len(&self) -> usize {
        self.0.len()
    }

    /// True for the empty string.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// Number of bytes this string occupies in a stream (prefix included).
    #[must_use]
    pub fn encoded_len(&self) -> usize {
        4 + self.0.len()
    }
}

impl From<&str> for NarrowString {
    fn from(s: &str) -> Self {
        Self(s.as_bytes().to_vec())
    }
}

impl From<String> for NarrowString {
    fn from(s: String) -> Self {
        Self(s.into_bytes())
    }
}

impl PartialEq<str> for NarrowString {
    fn eq(&self, other: &str) -> bool {
        self.0 == other.as_bytes()
    }
}

impl PartialEq<&str> for NarrowString {
    fn eq(&self, other: &&str) -> bool {
        self.0 == other.as_bytes()
    }
}

impl fmt::Display for NarrowString {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&String::from_utf8_lossy(&self.0))
    }
}

impl fmt::Debug for NarrowString {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(&String::from_utf8_lossy(&self.0), f)
    }
}

/// A wide string: UTF-16 code units with a `u32` count prefix. The units are kept verbatim, so
/// even ill-formed UTF-16 round-trips.
#[derive(Clone, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct WideString(Vec<u16>);

impl WideString {
    /// A string with exactly these code units.
    #[must_use]
    pub fn from_units(units: impl Into<Vec<u16>>) -> Self {
        Self(units.into())
    }

    /// The stored code units.
    #[must_use]
    pub fn units(&self) -> &[u16] {
        &self.0
    }

    /// The content as text, when it is well-formed UTF-16.
    #[must_use]
    pub fn to_string_checked(&self) -> Option<String> {
        String::from_utf16(&self.0).ok()
    }

    /// The content as text, with ill-formed units replaced by U+FFFD.
    #[must_use]
    pub fn to_string_lossy(&self) -> String {
        String::from_utf16_lossy(&self.0)
    }

    /// Number of code units.
    #[must_use]
    pub fn len(&self) -> usize {
        self.0.len()
    }

    /// True for the empty string.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// Number of bytes this string occupies in a stream (prefix included).
    #[must_use]
    pub fn encoded_len(&self) -> usize {
        4 + 2 * self.0.len()
    }
}

impl From<&str> for WideString {
    fn from(s: &str) -> Self {
        Self(s.encode_utf16().collect())
    }
}

impl From<String> for WideString {
    fn from(s: String) -> Self {
        Self::from(s.as_str())
    }
}

impl PartialEq<str> for WideString {
    fn eq(&self, other: &str) -> bool {
        self.0.iter().copied().eq(other.encode_utf16())
    }
}

impl PartialEq<&str> for WideString {
    fn eq(&self, other: &&str) -> bool {
        *self == **other
    }
}

impl fmt::Display for WideString {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.to_string_lossy())
    }
}

impl fmt::Debug for WideString {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(&self.to_string_lossy(), f)
    }
}

/// A cursor over one stream that decodes the primitive encodings.
#[derive(Clone, Debug)]
pub(crate) struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
    what: &'static str,
}

impl<'a> Reader<'a> {
    /// A reader at the start of `data`; `what` names the stream in errors.
    pub(crate) const fn new(data: &'a [u8], what: &'static str) -> Self {
        Self { data, pos: 0, what }
    }

    /// A reader at `pos` in `data`.
    pub(crate) const fn at(data: &'a [u8], pos: usize, what: &'static str) -> Self {
        Self { data, pos, what }
    }

    /// The current byte offset.
    pub(crate) const fn pos(&self) -> usize {
        self.pos
    }

    /// The number of bytes left.
    pub(crate) const fn remaining(&self) -> usize {
        self.data.len() - self.pos
    }

    /// The next `n` bytes.
    pub(crate) fn bytes(&mut self, n: usize) -> Result<&'a [u8]> {
        let end = self
            .pos
            .checked_add(n)
            .filter(|&end| end <= self.data.len())
            .ok_or(F3dError::Truncated {
                what: self.what,
                offset: self.pos,
            })?;
        let out = &self.data[self.pos..end];
        self.pos = end;
        Ok(out)
    }

    fn array<const N: usize>(&mut self) -> Result<[u8; N]> {
        let mut out = [0; N];
        out.copy_from_slice(self.bytes(N)?);
        Ok(out)
    }

    /// A `u8`.
    pub(crate) fn u8(&mut self) -> Result<u8> {
        Ok(self.array::<1>()?[0])
    }

    /// A little-endian `u32`.
    pub(crate) fn u32(&mut self) -> Result<u32> {
        Ok(u32::from_le_bytes(self.array()?))
    }

    /// A little-endian `u64`.
    pub(crate) fn u64(&mut self) -> Result<u64> {
        Ok(u64::from_le_bytes(self.array()?))
    }

    /// A `u32` element count, checked against the bytes left (each element needs at least
    /// `min_element_len` bytes) so that a corrupt count cannot trigger a huge allocation.
    pub(crate) fn count(&mut self, min_element_len: usize) -> Result<usize> {
        let at = self.pos;
        let n = self.u32()? as usize;
        let left = self.data.len() - self.pos;
        if n.saturating_mul(min_element_len.max(1)) > left {
            return Err(F3dError::Truncated {
                what: self.what,
                offset: at,
            });
        }
        Ok(n)
    }

    /// A string length prefix, refused above [`MAX_STRING_LEN`] as Fusion refuses it.
    fn string_len(&mut self) -> Result<usize> {
        let at = self.pos;
        let n = self.u32()?;
        if n > MAX_STRING_LEN {
            return Err(F3dError::invalid(
                self.what,
                Some(at),
                format!("string length {n} is above the limit of {MAX_STRING_LEN}"),
            ));
        }
        Ok(n as usize)
    }

    /// The bytes of a narrow string, borrowed.
    pub(crate) fn narrow_bytes(&mut self) -> Result<&'a [u8]> {
        let n = self.string_len()?;
        self.bytes(n)
    }

    /// A narrow string.
    pub(crate) fn narrow(&mut self) -> Result<NarrowString> {
        Ok(NarrowString(self.narrow_bytes()?.to_vec()))
    }

    /// A wide string.
    pub(crate) fn wide(&mut self) -> Result<WideString> {
        let n = self.string_len()?;
        let bytes = self.bytes(n.checked_mul(2).ok_or(F3dError::Truncated {
            what: self.what,
            offset: self.pos,
        })?)?;
        Ok(WideString(
            bytes
                .as_chunks::<2>()
                .0
                .iter()
                .map(|&u| u16::from_le_bytes(u))
                .collect(),
        ))
    }

    /// Fail unless every byte has been consumed.
    pub(crate) fn finish(&self) -> Result<()> {
        if self.pos == self.data.len() {
            Ok(())
        } else {
            Err(F3dError::TrailingData {
                what: self.what,
                offset: self.pos,
            })
        }
    }
}

/// The reservation count for a `Vec` filled from `n` wire entries decoded by [`Reader::count`]:
/// `Vec::with_capacity` multiplies by `size_of::<T>()` internally, and the product can overflow
/// (and panic) on 32-bit targets when the wire entries are smaller than the in-memory ones;
/// `isize::MAX` is the largest allocation the allocator accepts. The clamp keeps the product in
/// range; counts that fit are untouched.
pub(crate) fn capacity_for<T>(n: usize) -> usize {
    n.min(isize::MAX as usize / size_of::<T>())
}

/// Append a `u32`.
pub(crate) fn put_u32(out: &mut Vec<u8>, value: u32) {
    out.extend_from_slice(&value.to_le_bytes());
}

/// Append a `u64`.
pub(crate) fn put_u64(out: &mut Vec<u8>, value: u64) {
    out.extend_from_slice(&value.to_le_bytes());
}

/// Append a `u32` count.
///
/// # Errors
///
/// [`F3dError::Invalid`] when `n` does not fit in 32 bits.
pub(crate) fn put_count(out: &mut Vec<u8>, n: usize, what: &'static str) -> Result<()> {
    let n = u32::try_from(n).map_err(|_| F3dError::invalid(what, None, "count exceeds u32"))?;
    put_u32(out, n);
    Ok(())
}

/// Append a narrow string given as bytes.
pub(crate) fn put_narrow_bytes(out: &mut Vec<u8>, bytes: &[u8], what: &'static str) -> Result<()> {
    check_string_len(bytes.len(), what)?;
    put_count(out, bytes.len(), what)?;
    out.extend_from_slice(bytes);
    Ok(())
}

/// Refuse to write a string Fusion could not read back ([`MAX_STRING_LEN`]).
fn check_string_len(len: usize, what: &'static str) -> Result<()> {
    if len > MAX_STRING_LEN as usize {
        return Err(F3dError::invalid(
            what,
            None,
            format!("string length {len} is above the limit of {MAX_STRING_LEN}"),
        ));
    }
    Ok(())
}

/// Append a narrow string.
pub(crate) fn put_narrow(out: &mut Vec<u8>, s: &NarrowString, what: &'static str) -> Result<()> {
    put_narrow_bytes(out, &s.0, what)
}

/// Append a wide string.
pub(crate) fn put_wide(out: &mut Vec<u8>, s: &WideString, what: &'static str) -> Result<()> {
    check_string_len(s.0.len(), what)?;
    put_count(out, s.0.len(), what)?;
    out.reserve(2 * s.0.len());
    for unit in &s.0 {
        out.extend_from_slice(&unit.to_le_bytes());
    }
    Ok(())
}

/// A (module identifier, data version) pair of a module version table.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct ModuleVersion {
    /// Identifier of the add-in module that wrote data (for example `Application`).
    pub module: NarrowString,
    /// The data version that module wrote.
    pub version: u32,
}

/// A module version table: one entry per module that wrote data, in stored order. Lookups
/// treat it as a map; unknown modules are kept.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct ModuleVersions(pub Vec<ModuleVersion>);

impl ModuleVersions {
    /// The version recorded for `module`, if any.
    #[must_use]
    pub fn get(&self, module: &str) -> Option<u32> {
        self.0
            .iter()
            .find(|m| m.module == *module)
            .map(|m| m.version)
    }

    /// Set the version of `module`, replacing an existing entry in place or appending a new one.
    pub fn set(&mut self, module: &str, version: u32) {
        match self.0.iter_mut().find(|m| m.module == *module) {
            Some(m) => m.version = version,
            None => self.0.push(ModuleVersion {
                module: module.into(),
                version,
            }),
        }
    }

    /// Number of entries.
    #[must_use]
    pub fn len(&self) -> usize {
        self.0.len()
    }

    /// True when the table is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    pub(crate) fn read(r: &mut Reader<'_>) -> Result<Self> {
        let n = r.count(8)?;
        let mut entries = Vec::with_capacity(capacity_for::<ModuleVersion>(n));
        for _ in 0..n {
            let module = r.narrow()?;
            let version = r.u32()?;
            entries.push(ModuleVersion { module, version });
        }
        Ok(Self(entries))
    }

    pub(crate) fn write(&self, out: &mut Vec<u8>, what: &'static str) -> Result<()> {
        put_count(out, self.0.len(), what)?;
        for m in &self.0 {
            put_narrow(out, &m.module, what)?;
            put_u32(out, m.version);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Strings longer than the limit are refused on read (before their bytes are looked at)
    /// and on write; the limit itself is accepted.
    #[test]
    fn string_length_limit() {
        let limit = MAX_STRING_LEN as usize;
        let at_limit = vec![b'a'; limit];
        let mut out = Vec::new();
        put_narrow_bytes(&mut out, &at_limit, "t").unwrap();
        assert_eq!(Reader::new(&out, "t").narrow().unwrap().0.len(), limit);
        assert!(put_narrow_bytes(&mut Vec::new(), &vec![b'a'; limit + 1], "t").is_err());
        let wide = WideString(vec![u16::from(b'a'); limit + 1]);
        assert!(put_wide(&mut Vec::new(), &wide, "t").is_err());
        // A length prefix one above the limit fails even when the bytes are all there.
        let mut over = (MAX_STRING_LEN + 1).to_le_bytes().to_vec();
        over.resize(over.len() + 2 * (limit + 1), b'a');
        assert!(matches!(
            Reader::new(&over, "t").narrow(),
            Err(F3dError::Invalid { .. })
        ));
        assert!(matches!(
            Reader::new(&over, "t").wide(),
            Err(F3dError::Invalid { .. })
        ));
    }

    #[test]
    fn strings_round_trip() {
        let mut out = Vec::new();
        put_narrow(&mut out, &"Design".into(), "t").unwrap();
        put_wide(&mut out, &".f3d".into(), "t").unwrap();
        assert_eq!(out, b"\x06\0\0\0Design\x04\0\0\0.\0f\x003\0d\0".as_slice());
        let mut r = Reader::new(&out, "t");
        assert_eq!(r.narrow().unwrap(), "Design");
        assert_eq!(r.wide().unwrap(), ".f3d");
        r.finish().unwrap();
    }

    #[test]
    fn truncation_and_trailing_data_are_reported() {
        let mut r = Reader::new(b"\x05\0\0\0abc", "t");
        assert!(matches!(
            r.narrow(),
            Err(F3dError::Truncated { offset: 4, .. })
        ));
        let mut r = Reader::new(b"\x01\0\0\0", "t");
        r.u8().unwrap();
        assert!(matches!(
            r.finish(),
            Err(F3dError::TrailingData { offset: 1, .. })
        ));
    }

    #[test]
    fn ill_formed_utf16_is_kept() {
        let s = WideString::from_units(vec![0xD800, 0x41]);
        let mut out = Vec::new();
        put_wide(&mut out, &s, "t").unwrap();
        assert_eq!(Reader::new(&out, "t").wide().unwrap(), s);
        assert!(s.to_string_checked().is_none());
    }

    #[test]
    fn module_table_is_a_map() {
        let mut t = ModuleVersions::default();
        t.set("Application", 1);
        t.set("Server", 35);
        t.set("Application", 82);
        assert_eq!(t.get("Application"), Some(82));
        assert_eq!(t.get("CAM"), None);
        assert_eq!(t.len(), 2);
    }
}
