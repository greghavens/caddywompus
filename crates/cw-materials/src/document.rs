//! The atom-tokenised SPD document: tokeniser, atom table and element tree (§3.3–§3.4, §3.7
//! steps 4–5).
//!
//! Segments inflate to a literal skeleton —
//! `<?xml version="1.0" encoding="utf-8"?>` `<spdfile version="0.1"><spd>…</spd>`
//! `[<metaspd>…</metaspd>]` `<atom_table>…</atom_table></spdfile>` plus one NUL — where
//! everything inside `<spd>` / `<metaspd>` is encoded: every element name, attribute name,
//! attribute value and text run is an atom reference (see [`crate::atom`]). The atom table is
//! a sequence of literal `<a>text</a>` entries (XML-escaped); entry *n* is atom *n*.
//!
//! Because encoded names can start with a digit or `.`, the segment is not well-formed XML;
//! this module scans it with a hand-rolled tag/attribute/text tokeniser rather than an XML
//! parser. The skeleton tags (`<spd>`, `</spd>`, `<metaspd>`, …) are literal and are matched
//! as such; only the encoded region is atom-resolved. Encoded references use the 64-symbol
//! alphabet, which contains no `<` or `/`, so a literal skeleton close tag can never be
//! confused with encoded content.
//!
//! Empty values are not symmetric: an element with no
//! text run has empty text (no lookup), while an empty quoted attribute value is a
//! zero-digit reference and so resolves to atom 0 — except a property's `type`, which
//! stays empty, and an asset's `name`, which must be present and non-empty (the whole
//! document fails otherwise). The reference value [`atom::NO_STRING`] resolves to empty
//! text. A reference to any other index outside the table is an error
//! ([`DocumentError::AtomOutOfRange`]).
//!
//! [`encode`] is the writer: it serialises element trees through an [`AtomTable`] with the
//! shipped layout, so a parsed shipped segment re-encodes byte for byte.

use crate::atom;
use crate::model::{Asset, Library, Property, Unit, ValueType};

/// The tokeniser rejects elements nested deeper than this. Real asset records are flat; the
/// bound only stops a hostile segment from exhausting the stack before validation finishes.
const MAX_DEPTH: usize = 256;

/// A parsed SPD document: the atom table plus the element trees of `<spd>` and `<metaspd>`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AtomDocument {
    /// The atom table; entry *n* is the text of atom *n*.
    pub atoms: Vec<String>,
    /// The elements of the `<spd>` section (asset records, binary entries, …).
    pub spd: Vec<Element>,
    /// The elements of the `<metaspd>` section (empty when the document has none).
    pub metaspd: Vec<Element>,
}

/// One element of an encoded section, with every name, attribute and text resolved through
/// the atom table.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Element {
    /// Element name (atom-resolved).
    pub name: String,
    /// Attributes in document order (keys and values atom-resolved).
    pub attrs: Vec<(String, String)>,
    /// Text content (atom-resolved); empty when the element has child elements.
    pub text: String,
    /// Child elements in document order.
    pub children: Vec<Element>,
}

impl Element {
    /// The value of attribute `key`, if present.
    pub fn attr(&self, key: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }

    /// The first child element with the given name.
    pub fn child(&self, name: &str) -> Option<&Element> {
        self.children.iter().find(|c| c.name == name)
    }
}

/// A diagnostic emitted while converting a parsed document into a library.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Diagnostic {
    /// A `link` property targets a local asset name the library does not hold.
    UnresolvedLink {
        /// Owner asset name.
        owner: String,
        /// Link property identifier.
        property: String,
        /// The targeted asset name (without the leading `#`).
        target: String,
    },
    /// A `link` property targets an asset in another library; resolving it needs that
    /// library, which this document does not carry (informational, not an error).
    CrossLibraryLink {
        /// Owner asset name.
        owner: String,
        /// Link property identifier.
        property: String,
        /// The library name before the `#`.
        library: String,
        /// The targeted asset name.
        target: String,
    },
}

impl std::fmt::Display for Diagnostic {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::UnresolvedLink {
                owner,
                property,
                target,
            } => write!(
                f,
                "asset {owner}: link property {property} targets missing asset {target}"
            ),
            Self::CrossLibraryLink {
                owner,
                property,
                library,
                target,
            } => write!(
                f,
                "asset {owner}: link property {property} targets {library}#{target} in another library"
            ),
        }
    }
}

impl AtomDocument {
    /// Convert the `<spd>` asset section into a [`Library`], preserving asset and property
    /// document order, and report link diagnostics.
    ///
    /// Each top-level `<spd>` element is one asset record: its name is the class, its `name`
    /// attribute the asset name, and its children the properties — the `type` attribute gives
    /// the [`ValueType`], the optional `unit` attribute is kept verbatim even when unobserved,
    /// and the text content is the value. A property element without a `type` attribute keeps
    /// an empty [`ValueType::Other`] token; the shipped documents always carry one.
    ///
    /// Link diagnostics follow the stored grammar (section 2.1): a local link `#<asset name>`
    /// resolves only against this library and yields [`Diagnostic::UnresolvedLink`] when the
    /// name is absent; a cross-library link `<library>#<asset name>` yields
    /// [`Diagnostic::CrossLibraryLink`] (the other library is not part of this document).
    /// Both samples resolve every local link; prism_library.spdc additionally carries
    /// cross-library links into `ProteinLibrary`.
    #[must_use]
    pub fn to_library(&self) -> (Library, Vec<Diagnostic>) {
        let mut lib = Library::new();
        for element in &self.spd {
            let mut asset = Asset::new(
                element.name.clone(),
                element.attr("name").unwrap_or_default(),
            );
            for child in &element.children {
                let unit_token = child.attr("unit").map(str::to_string);
                asset.push(Property {
                    id: child.name.clone(),
                    value_type: child
                        .attr("type")
                        .map_or_else(|| ValueType::Other(String::new()), ValueType::from_token),
                    unit: unit_token.as_deref().and_then(Unit::from_token),
                    unit_token,
                    value: child.text.clone(),
                });
            }
            lib.push(asset);
        }
        let mut diagnostics = Vec::new();
        for asset in lib.assets() {
            for property in &asset.properties {
                let Some((library, target)) = property.link_target() else {
                    continue;
                };
                if library.is_empty() {
                    if lib.get(target).is_none() {
                        diagnostics.push(Diagnostic::UnresolvedLink {
                            owner: asset.name.clone(),
                            property: property.id.clone(),
                            target: target.to_string(),
                        });
                    }
                } else {
                    diagnostics.push(Diagnostic::CrossLibraryLink {
                        owner: asset.name.clone(),
                        property: property.id.clone(),
                        library: library.to_string(),
                        target: target.to_string(),
                    });
                }
            }
        }
        (lib, diagnostics)
    }
}

/// An error from tokenising an atom-encoded document.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DocumentError {
    /// A structural tag (`<spd>`, `<atom_table>`, …) is missing.
    Missing(&'static str),
    /// An element or close tag is malformed (unquoted attribute, missing `>`, …).
    Malformed(&'static str),
    /// An atom reference decodes to an index outside the table (other than
    /// [`atom::NO_STRING`]).
    AtomOutOfRange {
        /// The decoded index.
        index: u32,
        /// The number of atoms in the table.
        count: usize,
    },
    /// An atom reference contains a byte outside the alphabet.
    BadAtomReference(Vec<u8>),
    /// Resolving the atom references would hold more resolved text than the parse allows.
    /// Every resolved token clones its atom text, so many references to one large atom can
    /// amplify a small document far past its own size; the budget caps that.
    ResolvedTooLarge,
    /// The document is not valid UTF-8 (the shipped ones are).
    NotUtf8,
    /// A top-level `<spd>` record has no `name` attribute, or its name resolves to empty
    /// text: the whole document fails.
    AssetWithoutName,
    /// A numeric character reference in the atom table names no Unicode scalar value.
    BadCharacterReference(String),
}

impl std::fmt::Display for DocumentError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Missing(what) => write!(f, "SPD document missing {what}"),
            Self::Malformed(what) => write!(f, "malformed SPD document: {what}"),
            Self::AtomOutOfRange { index, count } => {
                write!(
                    f,
                    "atom reference {index} outside the {count}-entry atom table"
                )
            }
            Self::BadAtomReference(bytes) => {
                write!(f, "atom reference with non-alphabet bytes {:?}", bytes)
            }
            Self::ResolvedTooLarge => f.write_str("SPD document resolved text exceeds the budget"),
            Self::NotUtf8 => f.write_str("SPD document is not UTF-8"),
            Self::AssetWithoutName => f.write_str("SPD asset record without a name"),
            Self::BadCharacterReference(r) => {
                write!(f, "atom table character reference {r} is not a character")
            }
        }
    }
}

impl std::error::Error for DocumentError {}

/// Default cap on the total resolved atom text of one document, in bytes. Every resolved
/// token clones its atom text, so many references to one large atom amplify a small document
/// far past its own size; the cap bounds that amplification. It sits at the same scale as the
/// per-member read budget ([`crate::spd`]), so real libraries — whose largest shipped segment
/// inflates to well under 1 MiB — never approach it.
pub const DEFAULT_MAX_RESOLVED_BYTES: usize = 64 * 1024 * 1024;

/// Parse an inflated atom-encoded segment (§3.7 steps 4–5), capping the total resolved atom
/// text at [`DEFAULT_MAX_RESOLVED_BYTES`].
pub fn parse(payload: &[u8]) -> Result<AtomDocument, DocumentError> {
    parse_with_budget(payload, DEFAULT_MAX_RESOLVED_BYTES)
}

/// Parse an inflated atom-encoded segment with an explicit resolved-text budget.
///
/// `max_resolved_bytes` caps the total bytes resolved through the atom table across both
/// sections; a document that would exceed it yields [`DocumentError::ResolvedTooLarge`].
pub fn parse_with_budget(
    payload: &[u8],
    max_resolved_bytes: usize,
) -> Result<AtomDocument, DocumentError> {
    let text = std::str::from_utf8(payload).map_err(|_| DocumentError::NotUtf8)?;

    // Split at the atom table (§3.7 step 4). The table comes last; the encoded sections are
    // all before it. An empty table is written self-closing.
    let (atoms, table_start) = if let Some(start) = text.find("<atom_table>") {
        let end = text[start..]
            .find("</atom_table>")
            .ok_or(DocumentError::Missing("</atom_table>"))?
            + start;
        (
            parse_atom_table(&text[start + "<atom_table>".len()..end])?,
            start,
        )
    } else if let Some(start) = text.find("<atom_table/>") {
        (Vec::new(), start)
    } else {
        return Err(DocumentError::Missing("<atom_table>"));
    };
    let sections = &text[..table_start];

    // The `<spd>` section, possibly self-closing when empty. ("<spdfile" matches neither
    // form: both search strings include the character after the name.)
    let mut budget = max_resolved_bytes;
    let (spd, next) = match open_section(sections, 0, "spd") {
        Some(Section::Open(start)) => {
            tokenise_section(sections, start, "</spd>", &atoms, &mut budget)?
        }
        Some(Section::Empty(next)) => (Vec::new(), next),
        None => return Err(DocumentError::Missing("<spd>")),
    };
    for asset in &spd {
        if asset.attr("name").is_none_or(str::is_empty) {
            return Err(DocumentError::AssetWithoutName);
        }
    }

    // Optional `<metaspd>` between `</spd>` and the atom table (the writer always emits it,
    // self-closing when empty).
    let metaspd = match open_section(sections, next, "metaspd") {
        Some(Section::Open(start)) => {
            tokenise_section(sections, start, "</metaspd>", &atoms, &mut budget)?.0
        }
        Some(Section::Empty(_)) | None => Vec::new(),
    };

    Ok(AtomDocument {
        atoms,
        spd,
        metaspd,
    })
}

/// Where a literal skeleton section starts.
enum Section {
    /// `<name>` found; the encoded content starts at this position.
    Open(usize),
    /// `<name/>` found; the section is empty and the text continues at this position.
    Empty(usize),
}

/// Find the literal `<name>` or `<name/>` at or after `from`, whichever comes first.
fn open_section(text: &str, from: usize, name: &str) -> Option<Section> {
    let open = format!("<{name}>");
    let empty = format!("<{name}/>");
    let rest = &text[from..];
    match (rest.find(&open), rest.find(&empty)) {
        (Some(o), Some(e)) if e < o => Some(Section::Empty(from + e + empty.len())),
        (Some(o), _) => Some(Section::Open(from + o + open.len())),
        (None, Some(e)) => Some(Section::Empty(from + e + empty.len())),
        (None, None) => None,
    }
}

/// Parse the entries between the atom_table markers. Every child element counts as one
/// entry whatever its tag (`<a>text</a>` as written, `<a/>` for the empty string); the
/// five named entities and numeric character references are decoded.
fn parse_atom_table(region: &str) -> Result<Vec<String>, DocumentError> {
    let mut atoms = Vec::new();
    let mut rest = region;
    while let Some(open) = rest.find('<') {
        let after = &rest[open + 1..];
        let tag_end = after
            .find('>')
            .ok_or(DocumentError::Malformed("atom entry without '>'"))?;
        let tag = &after[..tag_end];
        if tag.ends_with('/') {
            atoms.push(String::new());
            rest = &after[tag_end + 1..];
            continue;
        }
        let name = tag.split_ascii_whitespace().next().unwrap_or_default();
        let body = &after[tag_end + 1..];
        let close = format!("</{name}>");
        let close_at = body
            .find(&close)
            .ok_or(DocumentError::Malformed("atom entry without close tag"))?;
        atoms.push(unescape_atom(&body[..close_at])?);
        rest = &body[close_at + close.len()..];
    }
    Ok(atoms)
}

/// Decode atom-table text: the five named entities and decimal / hexadecimal numeric
/// character references. A numeric reference beyond U+10FFFF (or a surrogate) is an error.
fn unescape_atom(text: &str) -> Result<String, DocumentError> {
    if !text.contains("&#") {
        return Ok(atom::xml_unescape(text));
    }
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(pos) = rest.find("&#") {
        out.push_str(&atom::xml_unescape(&rest[..pos]));
        let after = &rest[pos + 2..];
        let Some(semi) = after.find(';') else {
            out.push_str(&atom::xml_unescape(&rest[pos..]));
            return Ok(out);
        };
        let digits = &after[..semi];
        let value = match digits.strip_prefix(['x', 'X']) {
            Some(hex) => u32::from_str_radix(hex, 16),
            None => digits.parse::<u32>(),
        };
        let ch = value
            .ok()
            .and_then(char::from_u32)
            .ok_or_else(|| DocumentError::BadCharacterReference(format!("&#{digits};")))?;
        out.push(ch);
        rest = &after[semi + 1..];
    }
    out.push_str(&atom::xml_unescape(rest));
    Ok(out)
}

/// Tokenise encoded elements from `pos` until the literal close tag `close_tag`; returns the
/// elements and the position just past the close tag.
fn tokenise_section(
    text: &str,
    pos: usize,
    close_tag: &str,
    atoms: &[String],
    budget: &mut usize,
) -> Result<(Vec<Element>, usize), DocumentError> {
    let mut elements = Vec::new();
    let mut pos = pos;
    loop {
        if text[pos..].starts_with(close_tag) {
            return Ok((elements, pos + close_tag.len()));
        }
        let (element, next) = tokenise_element(text, pos, atoms, 1, budget)?;
        elements.push(element);
        pos = next;
    }
}

/// Tokenise one encoded element starting at `<` and return it plus the position after it.
/// `depth` counts nesting from the top-level element of a section; `budget` is the remaining
/// resolved-text allowance (see [`parse_with_budget`]).
fn tokenise_element(
    text: &str,
    pos: usize,
    atoms: &[String],
    depth: usize,
    budget: &mut usize,
) -> Result<(Element, usize), DocumentError> {
    if depth > MAX_DEPTH {
        return Err(DocumentError::Malformed(
            "element nesting deeper than the supported maximum",
        ));
    }
    let bytes = text.as_bytes();
    let mut i = pos;
    if bytes.get(i) != Some(&b'<') {
        return Err(DocumentError::Malformed("element does not start with '<'"));
    }
    i += 1;
    if bytes.get(i) == Some(&b'/') {
        return Err(DocumentError::Malformed(
            "close tag without a matching element",
        ));
    }
    // Element name: atom reference bytes only, up to whitespace, '>' or '/'.
    let name_start = i;
    while i < bytes.len() && !bytes[i].is_ascii_whitespace() && bytes[i] != b'>' && bytes[i] != b'/'
    {
        i += 1;
    }
    let name_bytes = &text[name_start..i];
    // An empty record name is a zero-digit reference (atom 0); an empty property name is
    // an empty identifier.
    let name = if name_bytes.is_empty() && depth > 1 {
        String::new()
    } else {
        resolve(name_bytes.as_bytes(), atoms, budget)?
    };

    // Attributes.
    let mut attrs = Vec::new();
    loop {
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        match bytes.get(i) {
            Some(b'>') => {
                i += 1;
                break;
            }
            Some(b'/') if bytes.get(i + 1) == Some(&b'>') => {
                // Self-closing: no text, no children.
                return Ok((
                    Element {
                        name,
                        attrs,
                        text: String::new(),
                        children: Vec::new(),
                    },
                    i + 2,
                ));
            }
            None => return Err(DocumentError::Malformed("unterminated element tag")),
            _ => {}
        }
        // Attribute name.
        let key_start = i;
        while i < bytes.len() && bytes[i] != b'=' && !bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if key_start == i && bytes.get(i) != Some(&b'=') {
            return Err(DocumentError::Malformed("attribute without a name"));
        }
        // An empty key is a zero-digit reference (atom 0).
        let key = resolve(&text.as_bytes()[key_start..i], atoms, budget)?;
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if bytes.get(i) != Some(&b'=') {
            return Err(DocumentError::Malformed("attribute without '='"));
        }
        i += 1;
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        let quote = *bytes
            .get(i)
            .ok_or(DocumentError::Malformed("unquoted attribute value"))?;
        if quote != b'"' && quote != b'\'' {
            return Err(DocumentError::Malformed("attribute value not quoted"));
        }
        i += 1;
        let value_start = i;
        while i < bytes.len() && bytes[i] != quote {
            i += 1;
        }
        if i >= bytes.len() {
            return Err(DocumentError::Malformed("unterminated attribute value"));
        }
        let raw = &text.as_bytes()[value_start..i];
        // An empty value is a zero-digit reference (atom 0), except a property's `type`,
        // which stays empty, and a record's `name`, which stays empty so the section check
        // can reject it.
        let value =
            if raw.is_empty() && ((depth > 1 && key == "type") || (depth == 1 && key == "name")) {
                String::new()
            } else {
                resolve(raw, atoms, budget)?
            };
        i += 1; // closing quote
        attrs.push((key, value));
    }

    // Content: text runs and child elements until the matching close tag.
    let mut out_text = String::new();
    let mut children = Vec::new();
    loop {
        if i >= bytes.len() {
            return Err(DocumentError::Malformed("element without close tag"));
        }
        if bytes[i] == b'<' && bytes.get(i + 1) == Some(&b'/') {
            // Close tag: parse the complete encoded token and require it to be the
            // opening tag's token, terminated by '>'. A prefix match would let a
            // different token starting with the same bytes close the element.
            let token_start = i + 2;
            let mut j = token_start;
            while j < bytes.len()
                && !bytes[j].is_ascii_whitespace()
                && bytes[j] != b'>'
                && bytes[j] != b'/'
            {
                j += 1;
            }
            if &text[token_start..j] != name_bytes {
                return Err(DocumentError::Malformed("close tag does not match element"));
            }
            if bytes.get(j) != Some(&b'>') {
                return Err(DocumentError::Malformed("unterminated close tag"));
            }
            return Ok((
                Element {
                    name,
                    attrs,
                    text: out_text,
                    children,
                },
                j + 1,
            ));
        }
        if bytes[i] == b'<' {
            let (child, next) = tokenise_element(text, i, atoms, depth + 1, budget)?;
            children.push(child);
            i = next;
            continue;
        }
        // Text run up to the next '<'.
        let run_start = i;
        while i < bytes.len() && bytes[i] != b'<' {
            i += 1;
        }
        out_text.push_str(&resolve(&text.as_bytes()[run_start..i], atoms, budget)?);
    }
}

/// Resolve encoded bytes through the atom table, charging the resolved text against the
/// remaining budget. Every resolved token clones its atom text, so the charge is the atom's
/// own length; a document that resolves past the budget yields [`DocumentError::ResolvedTooLarge`].
///
/// An empty reference is atom 0; [`atom::NO_STRING`] resolves to empty text.
fn resolve(encoded: &[u8], atoms: &[String], budget: &mut usize) -> Result<String, DocumentError> {
    let index =
        atom::decode(encoded).map_err(|_| DocumentError::BadAtomReference(encoded.to_vec()))?;
    if index == atom::NO_STRING {
        return Ok(String::new());
    }
    let text = atoms
        .get(index as usize)
        .cloned()
        .ok_or(DocumentError::AtomOutOfRange {
            index,
            count: atoms.len(),
        })?;
    *budget = budget
        .checked_sub(text.len())
        .ok_or(DocumentError::ResolvedTooLarge)?;
    Ok(text)
}

/// The four strings every atom table holds, in the order a new table starts with them.
pub const BUILTIN_ATOMS: [&str; 4] = ["name", "unit", "type", "tag"];

/// The writer's string table: atom *n* is the *n*-th string interned. Strings are assigned
/// an index when they first enter the table, never re-ordered or pruned, and the whole
/// table is written. The empty string is never interned.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AtomTable {
    atoms: Vec<String>,
    index: std::collections::HashMap<String, u32>,
}

impl Default for AtomTable {
    fn default() -> Self {
        Self::new()
    }
}

impl AtomTable {
    /// A new table holding `name`, `unit`, `type`, `tag` (atoms 0–3).
    #[must_use]
    pub fn new() -> Self {
        Self::from_loaded(Vec::new())
    }

    /// A table continuing a loaded document's: its entries in stored order (a duplicate
    /// text keeps its index, and lookups find its first occurrence), then whichever of
    /// `name`, `unit`, `type`, `tag` it lacks, appended in that order. Strings interned
    /// later are appended after them.
    #[must_use]
    pub fn from_loaded(atoms: Vec<String>) -> Self {
        let mut index = std::collections::HashMap::with_capacity(atoms.len());
        for (i, text) in atoms.iter().enumerate() {
            index.entry(text.clone()).or_insert(i as u32);
        }
        let mut table = Self { atoms, index };
        for builtin in BUILTIN_ATOMS {
            table.intern(builtin);
        }
        table
    }

    /// The index of `text`, appending it when it is not yet in the table. `None` for the
    /// empty string, which is never interned (it is written as nothing).
    pub fn intern(&mut self, text: &str) -> Option<u32> {
        if text.is_empty() {
            return None;
        }
        if let Some(&i) = self.index.get(text) {
            return Some(i);
        }
        let i = self.atoms.len() as u32;
        self.atoms.push(text.to_string());
        self.index.insert(text.to_string(), i);
        Some(i)
    }

    /// The table entries, atom 0 first.
    #[must_use]
    pub fn atoms(&self) -> &[String] {
        &self.atoms
    }
}

impl AtomDocument {
    /// Re-encode the document through a table continuing its own ([`AtomTable::from_loaded`]):
    /// a parsed shipped segment re-encodes byte for byte.
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut table = AtomTable::from_loaded(self.atoms.clone());
        encode(&self.spd, &self.metaspd, &mut table)
    }
}

/// Serialise an atom document (the inflated segment payload, trailing NUL included).
///
/// Before the sections are built, `name`, `type`, `unit` and `tag` are looked up (and
/// interned when missing) in that order. Every element name, attribute key, attribute
/// value and text is then interned in document order and written as its atom reference,
/// with no whitespace anywhere:
///
/// - an element with child elements writes only the children (any text is dropped);
/// - an element with neither text nor children is self-closing (`<code/>`), so is an
///   empty section (`<spd/>`, `<metaspd/>`) and an empty table entry (`<a/>`);
/// - every attribute is written as `key="value"`; an empty value writes `key=""`;
/// - the empty string is never interned and writes nothing.
///
/// The skeleton is literal: the XML declaration, `<spdfile version="0.1">`, the `<spd>`
/// and `<metaspd>` sections (both always present), the atom table with one `<a>` entry per
/// atom in index order (`&`, `<`, `>`, `"`, `'` escaped; every other byte, control
/// characters and non-ASCII included, copied as is), `</spdfile>` and one NUL byte.
pub fn encode(spd: &[Element], metaspd: &[Element], table: &mut AtomTable) -> Vec<u8> {
    for builtin in ["name", "type", "unit", "tag"] {
        table.intern(builtin);
    }
    let mut spd_bytes = Vec::new();
    for element in spd {
        encode_element(element, table, &mut spd_bytes);
    }
    let mut metaspd_bytes = Vec::new();
    for element in metaspd {
        encode_element(element, table, &mut metaspd_bytes);
    }
    let mut out = Vec::new();
    out.extend_from_slice(b"<?xml version=\"1.0\" encoding=\"utf-8\"?><spdfile version=\"0.1\">");
    write_section(&mut out, "spd", &spd_bytes);
    write_section(&mut out, "metaspd", &metaspd_bytes);
    let mut table_bytes = Vec::new();
    for text in table.atoms() {
        if text.is_empty() {
            table_bytes.extend_from_slice(b"<a/>");
        } else {
            table_bytes.extend_from_slice(b"<a>");
            escape_into(text, &mut table_bytes);
            table_bytes.extend_from_slice(b"</a>");
        }
    }
    write_section(&mut out, "atom_table", &table_bytes);
    out.extend_from_slice(b"</spdfile>\0");
    out
}

/// `<name>content</name>`, or `<name/>` when the content is empty.
fn write_section(out: &mut Vec<u8>, name: &str, content: &[u8]) {
    out.push(b'<');
    out.extend_from_slice(name.as_bytes());
    if content.is_empty() {
        out.extend_from_slice(b"/>");
        return;
    }
    out.push(b'>');
    out.extend_from_slice(content);
    out.extend_from_slice(b"</");
    out.extend_from_slice(name.as_bytes());
    out.push(b'>');
}

/// The reference of `text`, or nothing for the empty string.
fn write_ref(text: &str, table: &mut AtomTable, out: &mut Vec<u8>) {
    if let Some(i) = table.intern(text) {
        out.extend_from_slice(&atom::encode(i));
    }
}

fn encode_element(element: &Element, table: &mut AtomTable, out: &mut Vec<u8>) {
    let mut name = Vec::new();
    write_ref(&element.name, table, &mut name);
    out.push(b'<');
    out.extend_from_slice(&name);
    for (key, value) in &element.attrs {
        out.push(b' ');
        write_ref(key, table, out);
        out.extend_from_slice(b"=\"");
        write_ref(value, table, out);
        out.push(b'"');
    }
    if element.children.is_empty() && element.text.is_empty() {
        out.extend_from_slice(b"/>");
        return;
    }
    out.push(b'>');
    if element.children.is_empty() {
        write_ref(&element.text, table, out);
    } else {
        for child in &element.children {
            encode_element(child, table, out);
        }
    }
    out.extend_from_slice(b"</");
    out.extend_from_slice(&name);
    out.push(b'>');
}

/// Escape `&`, `<`, `>`, `"` and `'` as named entities; every other byte is copied.
fn escape_into(text: &str, out: &mut Vec<u8>) {
    for &byte in text.as_bytes() {
        match byte {
            b'&' => out.extend_from_slice(b"&amp;"),
            b'<' => out.extend_from_slice(b"&lt;"),
            b'>' => out.extend_from_slice(b"&gt;"),
            b'"' => out.extend_from_slice(b"&quot;"),
            b'\'' => out.extend_from_slice(b"&apos;"),
            _ => out.push(byte),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The encoded reference for atom index `v`.
    fn enc(v: u32) -> String {
        String::from_utf8(atom::encode(v)).unwrap()
    }

    /// The 8-atom table used by the tests below. Index 8 exists only for the order test's
    /// second, distinct asset.
    const ATOMS: [&str; 9] = [
        "name",
        "unit",
        "type",
        "tag",
        "Generic",
        "generic_diffuse",
        "vec4f",
        "0. 0. 0. 1.0",
        "Generic-01",
    ];

    /// `<spd>` section bytes for `<Generic name="0. 0. 0. 1.0"><generic_diffuse
    /// type="vec4f">0. 0. 0. 1.0</generic_diffuse></Generic>` (all indices).
    fn encoded_asset() -> String {
        let mut s = String::new();
        s.push_str(&format!("<{} {}=\"{}\">", enc(4), enc(0), enc(7)));
        s.push_str(&format!(
            "<{} {}=\"{}\">{}</{}>",
            enc(5),
            enc(2),
            enc(6),
            enc(7),
            enc(5)
        ));
        s.push_str(&format!("</{}>", enc(4)));
        s
    }

    /// Wrap encoded section bytes in the literal skeleton with the 8-atom table.
    fn document(spd_section: &str, metaspd_section: Option<&str>) -> Vec<u8> {
        let mut doc = String::new();
        doc.push_str("<?xml version=\"1.0\" encoding=\"utf-8\"?><spdfile version=\"0.1\"><spd>");
        doc.push_str(spd_section);
        doc.push_str("</spd>");
        if let Some(section) = metaspd_section {
            doc.push_str("<metaspd>");
            doc.push_str(section);
            doc.push_str("</metaspd>");
        }
        doc.push_str("<atom_table>");
        for a in ATOMS {
            doc.push_str(&format!("<a>{a}</a>"));
        }
        doc.push_str("</atom_table></spdfile>\0");
        doc.into_bytes()
    }

    #[test]
    fn parses_nested_element_with_attrs_and_text() {
        let parsed = parse(&document(&encoded_asset(), None)).expect("parse");
        assert_eq!(parsed.atoms, ATOMS.map(String::from));
        assert!(parsed.metaspd.is_empty());
        assert_eq!(parsed.spd.len(), 1);
        let asset = &parsed.spd[0];
        assert_eq!(asset.name, "Generic");
        assert_eq!(asset.attr("name"), Some("0. 0. 0. 1.0"));
        assert_eq!(asset.children.len(), 1);
        let prop = &asset.children[0];
        assert_eq!(prop.name, "generic_diffuse");
        assert_eq!(prop.attr("type"), Some("vec4f"));
        assert_eq!(prop.text, "0. 0. 0. 1.0");
        assert!(prop.children.is_empty());
    }

    /// `<spd>` section bytes for `<Generic-01 name="0. 0. 0. 1.0"/>` — a second asset with a
    /// distinct name (atom index 8), self-closing so it is trivially different from the
    /// first.
    fn encoded_asset_second() -> String {
        format!("<{} {}=\"{}\"/>", enc(8), enc(0), enc(7))
    }

    #[test]
    fn multiple_assets_keep_order() {
        // Two distinct assets: swapping them changes the parsed names, so the order
        // assertions below catch a reversed or lost record.
        let two = format!("{}{}", encoded_asset(), encoded_asset_second());
        let parsed = parse(&document(&two, None)).expect("parse");
        assert_eq!(parsed.spd.len(), 2);
        assert_eq!(parsed.spd[0].name, "Generic");
        assert_eq!(parsed.spd[1].name, "Generic-01");
        // The first asset keeps its child property; the second has none.
        assert_eq!(parsed.spd[0].children.len(), 1);
        assert!(parsed.spd[1].children.is_empty());
    }

    #[test]
    fn rejects_nesting_past_the_depth_bound() {
        // A chain of MAX_DEPTH nested elements parses; one level deeper is rejected.
        let mut at_bound = String::new();
        for _ in 0..MAX_DEPTH - 1 {
            at_bound.push_str(&format!("<{}>", enc(4)));
        }
        at_bound.push_str(&format!("<{}/>", enc(4)));
        for _ in 0..MAX_DEPTH - 1 {
            at_bound.push_str(&format!("</{}>", enc(4)));
        }
        parse(&document("", Some(&at_bound))).expect("parse at the bound");

        let mut over_bound = String::new();
        for _ in 0..MAX_DEPTH {
            over_bound.push_str(&format!("<{}>", enc(4)));
        }
        over_bound.push_str(&format!("<{}/>", enc(4)));
        for _ in 0..MAX_DEPTH {
            over_bound.push_str(&format!("</{}>", enc(4)));
        }
        assert!(matches!(
            parse(&document("", Some(&over_bound))),
            Err(DocumentError::Malformed(_))
        ));
    }

    #[test]
    fn metaspd_section_is_parsed() {
        // <internal_use_block name="Generic"><type>Generic</type></internal_use_block>
        let section = format!(
            "<{} {}=\"{}\"><{}>{}</{}></{}>",
            enc(4),
            enc(0),
            enc(4),
            enc(2),
            enc(4),
            enc(2),
            enc(4)
        );
        let parsed = parse(&document("", Some(&section))).expect("parse");
        assert_eq!(parsed.spd.len(), 0);
        assert_eq!(parsed.metaspd.len(), 1);
        assert_eq!(parsed.metaspd[0].name, "Generic");
        assert_eq!(parsed.metaspd[0].attr("name"), Some("Generic"));
        assert_eq!(parsed.metaspd[0].children[0].text, "Generic");
    }

    #[test]
    fn atom_table_entities_are_unescaped() {
        // The table is literal XML: entities in atom text are escaped.
        let mut doc = String::new();
        doc.push_str("<spd></spd><atom_table><a>a&amp;b</a><a>&lt;c&gt;</a></atom_table>");
        let parsed = parse(doc.as_bytes()).expect("parse");
        assert_eq!(parsed.atoms, vec!["a&b".to_string(), "<c>".to_string()]);
    }

    #[test]
    fn missing_sections_error() {
        assert!(matches!(
            parse(b"<spd></spd>"),
            Err(DocumentError::Missing("<atom_table>"))
        ));
        assert!(matches!(
            parse(b"<?xml version=\"1.0\"?><atom_table></atom_table>"),
            Err(DocumentError::Missing("<spd>"))
        ));
    }

    #[test]
    fn out_of_range_atom_errors() {
        // Reference "zz" = 63 + 63*64 = 4095, table has 1 atom.
        let mut doc = String::new();
        doc.push_str("<spd><");
        doc.push_str("zz");
        doc.push_str("></zz></spd><atom_table><a>only</a></atom_table>");
        match parse(doc.as_bytes()) {
            Err(DocumentError::AtomOutOfRange { index, count }) => {
                assert_eq!(index, 4095);
                assert_eq!(count, 1);
            }
            other => panic!("expected AtomOutOfRange, got {other:?}"),
        }
    }

    #[test]
    fn bad_atom_symbol_errors() {
        // An ASCII byte outside the alphabet is digit 255: `zz!` decodes far past the
        // one-entry table.
        let doc = "<spd/><metaspd><zz!></zz!></metaspd><atom_table><a>only</a></atom_table>";
        assert!(matches!(
            parse(doc.as_bytes()),
            Err(DocumentError::AtomOutOfRange {
                index: 1_048_575,
                count: 1
            })
        ));
        // A non-ASCII byte has no value at all.
        let doc =
            "<spd/><metaspd><z\u{e9}></z\u{e9}></metaspd><atom_table><a>only</a></atom_table>";
        assert!(matches!(
            parse(doc.as_bytes()),
            Err(DocumentError::BadAtomReference(_))
        ));
    }

    /// The document skeleton around raw section bytes and table entries.
    fn raw_doc(spd: &str, table: &[&str]) -> Vec<u8> {
        let mut doc = String::from("<spd>");
        doc.push_str(spd);
        doc.push_str("</spd><atom_table>");
        for a in table {
            doc.push_str(&format!("<a>{a}</a>"));
        }
        doc.push_str("</atom_table>");
        doc.into_bytes()
    }

    #[test]
    fn empty_values_follow_the_reader_rules() {
        // Atoms: 0 name, 1 unit, 2 type, 3 tag, 4 Generic, 5 A, 6 p, 7 float, 8 x.
        let table = [
            "name", "unit", "type", "tag", "Generic", "A", "p", "float", "x",
        ];
        // Property with empty text, empty unit, empty tag and empty type.
        let spd = format!(
            "<{g} {n}=\"{a}\" {x}=\"\"><{p} {t}=\"\" {u}=\"\" {tag}=\"\"></{p}></{g}>",
            g = enc(4),
            n = enc(0),
            a = enc(5),
            x = enc(8),
            p = enc(6),
            t = enc(2),
            u = enc(1),
            tag = enc(3)
        );
        let parsed = parse(&raw_doc(&spd, &table)).expect("parse");
        let asset = &parsed.spd[0];
        // An empty extra record attribute is atom 0.
        assert_eq!(asset.attr("x"), Some("name"));
        let prop = &asset.children[0];
        // Empty text: no lookup. Empty type: empty. Empty unit / tag: atom 0.
        assert_eq!(prop.text, "");
        assert_eq!(prop.attr("type"), Some(""));
        assert_eq!(prop.attr("unit"), Some("name"));
        assert_eq!(prop.attr("tag"), Some("name"));

        // An empty property name is an empty identifier; an empty record name is atom 0.
        let spd = format!("< {n}=\"{a}\"><></></>", n = enc(0), a = enc(5));
        let parsed = parse(&raw_doc(&spd, &table)).expect("parse");
        assert_eq!(parsed.spd[0].name, "name");
        assert_eq!(parsed.spd[0].children[0].name, "");

        // The no-string reference resolves to empty text wherever it appears.
        let spd = format!(
            "<{g} {n}=\"{a}\"><{p} {t}=\"{f}\">zzzzzz</{p}></{g}>",
            g = enc(4),
            n = enc(0),
            a = enc(5),
            p = enc(6),
            t = enc(2),
            f = enc(7)
        );
        let parsed = parse(&raw_doc(&spd, &table)).expect("parse");
        assert_eq!(parsed.spd[0].children[0].text, "");
        // An index equal to the table length is out of range.
        let spd = format!(
            "<{g} {n}=\"{a}\">{o}</{g}>",
            g = enc(4),
            n = enc(0),
            a = enc(5),
            o = enc(9)
        );
        assert!(matches!(
            parse(&raw_doc(&spd, &table)),
            Err(DocumentError::AtomOutOfRange { index: 9, count: 9 })
        ));
    }

    #[test]
    fn asset_records_need_a_non_empty_name() {
        let table = ["name", "unit", "type", "tag", "Generic", "A"];
        // Missing name attribute.
        let spd = format!("<{}/>", enc(4));
        assert!(matches!(
            parse(&raw_doc(&spd, &table)),
            Err(DocumentError::AssetWithoutName)
        ));
        // Present but empty.
        let spd = format!("<{} {}=\"\"/>", enc(4), enc(0));
        assert!(matches!(
            parse(&raw_doc(&spd, &table)),
            Err(DocumentError::AssetWithoutName)
        ));
        // Present, resolving to empty text through the no-string reference.
        let spd = format!("<{} {}=\"zzzzzz\"/>", enc(4), enc(0));
        assert!(matches!(
            parse(&raw_doc(&spd, &table)),
            Err(DocumentError::AssetWithoutName)
        ));
        // Named: fine.
        let spd = format!("<{} {}=\"{}\"/>", enc(4), enc(0), enc(5));
        assert!(parse(&raw_doc(&spd, &table)).is_ok());
    }

    #[test]
    fn atom_table_entries_of_any_tag_and_character_references() {
        let doc =
            "<spd/><atom_table><a>x</a><b/><a/><c>&#65;&#x42;&amp;</c><a>\u{e9}</a></atom_table>";
        let parsed = parse(doc.as_bytes()).expect("parse");
        assert_eq!(parsed.atoms, vec!["x", "", "", "AB&", "\u{e9}"]);
        assert!(parsed.spd.is_empty() && parsed.metaspd.is_empty());
        let bad = "<spd/><atom_table><a>&#x110000;</a></atom_table>";
        assert!(matches!(
            parse(bad.as_bytes()),
            Err(DocumentError::BadCharacterReference(_))
        ));
        // An empty table may be self-closing.
        let parsed = parse(b"<spd/><atom_table/>").expect("parse");
        assert!(parsed.atoms.is_empty());
    }

    fn el(name: &str, attrs: &[(&str, &str)], text: &str, children: Vec<Element>) -> Element {
        Element {
            name: name.to_string(),
            attrs: attrs
                .iter()
                .map(|(k, v)| (k.to_string(), v.to_string()))
                .collect(),
            text: text.to_string(),
            children,
        }
    }

    #[test]
    fn a_new_table_starts_with_the_four_builtins() {
        let mut table = AtomTable::new();
        assert_eq!(table.atoms(), ["name", "unit", "type", "tag"]);
        assert_eq!(table.intern("Generic"), Some(4));
        assert_eq!(table.intern("type"), Some(2));
        assert_eq!(table.intern(""), None);
        assert_eq!(table.atoms().len(), 5);
        // A loaded table keeps its order and gains the builtins it lacks, in order.
        let loaded = AtomTable::from_loaded(vec!["tag".into(), "x".into(), "name".into()]);
        assert_eq!(loaded.atoms(), ["tag", "x", "name", "unit", "type"]);
    }

    #[test]
    fn encoder_writes_the_reference_layout() {
        let spd = vec![el(
            "Generic",
            &[("name", "A&B")],
            "",
            vec![
                el("p", &[("type", "float"), ("unit", "mm")], "1.5", vec![]),
                el("q", &[("type", "string")], "", vec![]),
            ],
        )];
        let mut table = AtomTable::new();
        let bytes = encode(&spd, &[], &mut table);
        // Atoms in first-use order after the builtins: Generic 4, A&B 5, p 6, float 7,
        // mm 8, 1.5 9, q 10, string 11.
        let expected = format!(
            "<?xml version=\"1.0\" encoding=\"utf-8\"?><spdfile version=\"0.1\"><spd>\
             <{g} {n}=\"{ab}\"><{p} {t}=\"{f}\" {u}=\"{mm}\">{v}</{p}><{q} {t}=\"{s}\"/></{g}>\
             </spd><metaspd/><atom_table><a>name</a><a>unit</a><a>type</a><a>tag</a>\
             <a>Generic</a><a>A&amp;B</a><a>p</a><a>float</a><a>mm</a><a>1.5</a><a>q</a>\
             <a>string</a></atom_table></spdfile>\0",
            g = enc(4),
            n = enc(0),
            ab = enc(5),
            p = enc(6),
            t = enc(2),
            f = enc(7),
            u = enc(1),
            mm = enc(8),
            v = enc(9),
            q = enc(10),
            s = enc(11)
        );
        assert_eq!(String::from_utf8(bytes.clone()).unwrap(), expected);
        // And it reads back to the same trees.
        let parsed = parse(&bytes).expect("parse");
        assert_eq!(parsed.spd, spd);
        assert_eq!(parsed.encode(), bytes);
    }

    #[test]
    fn encoder_edge_cases() {
        // Empty sections are self-closing; empty attribute values write key="".
        let mut table = AtomTable::new();
        let bytes = encode(&[], &[], &mut table);
        assert!(
            String::from_utf8(bytes)
                .unwrap()
                .contains("<spd/><metaspd/><atom_table><a>name</a>")
        );
        let meta = vec![el("m", &[("k", "")], "", vec![])];
        let mut table = AtomTable::new();
        let bytes = String::from_utf8(encode(&[], &meta, &mut table)).unwrap();
        assert!(bytes.contains(&format!("<metaspd><{} {}=\"\"/></metaspd>", enc(4), enc(5))));
        // Text beside children is dropped; all five specials are escaped, other bytes kept.
        let meta = vec![el(
            "m",
            &[],
            "dropped",
            vec![el("c", &[], "<'\">\t", vec![])],
        )];
        let mut table = AtomTable::new();
        let bytes = String::from_utf8(encode(&[], &meta, &mut table)).unwrap();
        assert!(!bytes.contains("dropped"));
        assert!(bytes.contains("<a>&lt;&apos;&quot;&gt;\t</a>"));
        // An empty loaded table entry is written as <a/>.
        let mut table = AtomTable::from_loaded(vec!["name".into(), String::new()]);
        let bytes = String::from_utf8(encode(&[], &[], &mut table)).unwrap();
        assert!(bytes.contains("<atom_table><a>name</a><a/><a>unit</a>"));
    }

    #[test]
    fn self_closing_element() {
        // encode(1) is "0" (alphabet '.0123…': '0' is digit value 1). The metadata section
        // holds records without the asset `name` requirement.
        let mut doc = String::new();
        doc.push_str("<spd/><metaspd><");
        doc.push_str(&enc(1));
        doc.push_str("/></metaspd><atom_table><a>zero</a><a>one</a></atom_table>");
        let parsed = parse(doc.as_bytes()).expect("parse");
        assert!(parsed.spd.is_empty());
        assert_eq!(parsed.metaspd.len(), 1);
        assert_eq!(parsed.metaspd[0].name, "one");
        assert!(parsed.metaspd[0].children.is_empty());
        assert_eq!(parsed.metaspd[0].text, "");
    }

    #[test]
    fn unterminated_element_errors() {
        // Element with an encoded name and encoded attribute key (as in real documents), but
        // its close tag is replaced by the section's: the close tag does not match.
        let mut doc = String::new();
        doc.push_str("<spd><");
        doc.push_str(&enc(0));
        doc.push(' ');
        doc.push_str(&enc(0));
        doc.push_str("=\"");
        doc.push_str(&enc(0));
        doc.push_str("\"></spd><atom_table><a>name</a></atom_table>");
        assert!(matches!(
            parse(doc.as_bytes()),
            Err(DocumentError::Malformed(_))
        ));
    }

    #[test]
    fn close_tags_must_match_the_complete_token() {
        // A close token that only shares a prefix with the open token is a mismatch, not a
        // close: the old prefix match accepted it and skipped everything up to '>'.
        let doc = format!(
            "<spd><{}></{}X></spd><atom_table><a>zero</a></atom_table>",
            enc(0),
            enc(0)
        );
        assert!(matches!(
            parse(doc.as_bytes()),
            Err(DocumentError::Malformed(_))
        ));
        // The same close tag without its '>' terminator is unterminated. The token scan
        // stops at the section boundary (everything before <atom_table>).
        let doc = format!(
            "<spd><{}/></{}<atom_table><a>zero</a></atom_table>",
            enc(0),
            enc(0)
        );
        assert!(matches!(
            parse(doc.as_bytes()),
            Err(DocumentError::Malformed(_))
        ));
        // A nameless tag whose attribute has no '=' is rejected (the key scan runs to the
        // end of the sections and its reference falls outside the table).
        let doc = "<spd>< x></spd><atom_table><a>zero</a></atom_table>";
        assert!(parse(doc.as_bytes()).is_err());
        // A stray close tag where an element should start is malformed.
        let doc = "<spd></x></spd><atom_table><a>zero</a></atom_table>";
        assert!(matches!(
            parse(doc.as_bytes()),
            Err(DocumentError::Malformed(_))
        ));
        // An attribute with an empty key is a zero-digit reference: it resolves to atom 0.
        let doc = format!(
            "<spd/><metaspd><{} =\"{}\"/></metaspd><atom_table><a>zero</a><a>one</a></atom_table>",
            enc(0),
            enc(1)
        );
        let parsed = parse(doc.as_bytes()).expect("empty key parses");
        assert_eq!(
            parsed.metaspd[0].attrs,
            vec![("zero".to_string(), "one".to_string())]
        );
    }

    #[test]
    fn resolved_text_budget_caps_amplification() {
        // 100 self-closing elements, each resolving the 7-byte atom "Generic" through the
        // table: the resolved text is 700 bytes while the encoded section stays tiny. The
        // budget must bound exactly that amplification.
        let mut section = String::new();
        for _ in 0..100 {
            section.push_str(&format!("<{}/>", enc(4)));
        }
        let doc = document("", Some(&section));
        assert!(matches!(
            parse_with_budget(&doc, 500),
            Err(DocumentError::ResolvedTooLarge)
        ));
        // Exactly the resolved total is allowed.
        let parsed = parse_with_budget(&doc, 700).expect("exact budget parses");
        assert_eq!(parsed.metaspd.len(), 100);
        // A budget at or above the default leaves real documents untouched.
        assert!(parse_with_budget(&doc, DEFAULT_MAX_RESOLVED_BYTES).is_ok());
        assert!(parse(&doc).is_ok());
    }

    /// One property element, as the `<spd>` section carries them.
    fn prop(id: &str, type_: &str, unit: Option<&str>, value: &str) -> Element {
        let mut attrs = vec![("type".to_string(), type_.to_string())];
        if let Some(unit) = unit {
            attrs.push(("unit".to_string(), unit.to_string()));
        }
        Element {
            name: id.to_string(),
            attrs,
            text: value.to_string(),
            children: Vec::new(),
        }
    }

    /// One asset record, as the `<spd>` section carries them.
    fn asset(class: &str, name: &str, children: Vec<Element>) -> Element {
        Element {
            name: class.to_string(),
            attrs: vec![("name".to_string(), name.to_string())],
            text: String::new(),
            children,
        }
    }

    #[test]
    fn to_library_preserves_order_and_reports_links() {
        let doc = AtomDocument {
            atoms: Vec::new(),
            spd: vec![
                asset(
                    "Generic",
                    "Generic-001",
                    vec![
                        prop("generic_diffuse", "vec4f", None, "0. 0. 0. 1.0"),
                        prop("generic_bump_map", "link", None, "#Generic-002"),
                    ],
                ),
                asset(
                    "Appearance",
                    "Appearance-001",
                    vec![
                        // An unobserved unit token is kept verbatim.
                        prop("appearance_sheen", "float", Some("furlong"), "1.0"),
                        prop("appearance_link", "link", None, "ProteinLibrary#Wood-004"),
                    ],
                ),
            ],
            metaspd: Vec::new(),
        };
        let (lib, diagnostics) = doc.to_library();
        // Asset and property document order.
        let names: Vec<&str> = lib.assets().iter().map(|a| a.name.as_str()).collect();
        assert_eq!(names, ["Generic-001", "Appearance-001"]);
        let first = lib.get("Generic-001").unwrap();
        assert_eq!(first.class, "Generic");
        let ids: Vec<&str> = first.properties.iter().map(|p| p.id.as_str()).collect();
        assert_eq!(ids, ["generic_diffuse", "generic_bump_map"]);
        assert_eq!(first.properties[0].value_type, ValueType::Vec4f);
        // The unobserved unit token survives; the known ones parse.
        let second = lib.get("Appearance-001").unwrap();
        assert_eq!(second.properties[0].unit_token.as_deref(), Some("furlong"));
        assert_eq!(second.properties[0].unit, None);
        // Link diagnostics, in document order.
        assert_eq!(
            diagnostics,
            [
                Diagnostic::UnresolvedLink {
                    owner: "Generic-001".to_string(),
                    property: "generic_bump_map".to_string(),
                    target: "Generic-002".to_string(),
                },
                Diagnostic::CrossLibraryLink {
                    owner: "Appearance-001".to_string(),
                    property: "appearance_link".to_string(),
                    library: "ProteinLibrary".to_string(),
                    target: "Wood-004".to_string(),
                },
            ]
        );
    }

    #[test]
    fn to_library_resolves_local_links_and_handles_metaspd_free_input() {
        // A local link whose target is present in the library yields no diagnostic.
        let doc = AtomDocument {
            atoms: Vec::new(),
            spd: vec![
                asset("Generic", "Generic-001", vec![]),
                asset(
                    "Generic",
                    "Generic-002",
                    vec![prop("generic_diffuse", "link", None, "#Generic-001")],
                ),
            ],
            metaspd: Vec::new(),
        };
        let (lib, diagnostics) = doc.to_library();
        assert_eq!(lib.assets().len(), 2);
        assert!(diagnostics.is_empty(), "{diagnostics:?}");
        // An asset record without a `name` attribute keeps an empty name, and a property
        // without a `type` attribute keeps an empty Other token.
        let bare = AtomDocument {
            atoms: Vec::new(),
            spd: vec![Element {
                name: "Generic".to_string(),
                attrs: Vec::new(),
                text: String::new(),
                children: vec![Element {
                    name: "generic_diffuse".to_string(),
                    attrs: Vec::new(),
                    text: "0.5".to_string(),
                    children: Vec::new(),
                }],
            }],
            metaspd: Vec::new(),
        };
        let (lib, diagnostics) = bare.to_library();
        assert!(diagnostics.is_empty());
        let asset = lib.get("").unwrap();
        assert_eq!(
            asset.properties[0].value_type,
            ValueType::Other(String::new())
        );
    }
}
