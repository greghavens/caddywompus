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
    /// An atom reference decodes to an index outside the table. The shipped documents never
    /// do; how Fusion reacts is unsettled (U-AL-28), so the reader fails the document.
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

    // Split at <atom_table> … </atom_table> (§3.7 step 4). The table comes last; the encoded
    // sections are all before it.
    let table_start = text
        .find("<atom_table>")
        .ok_or(DocumentError::Missing("<atom_table>"))?;
    let table_end = text[table_start..]
        .find("</atom_table>")
        .ok_or(DocumentError::Missing("</atom_table>"))?
        + table_start;
    let atoms = parse_atom_table(&text[table_start + "<atom_table>".len()..table_end])?;
    let sections = &text[..table_start];

    // Skip the literal prologue up to and including <spd>. ("<spdfile" does not match: the
    // search string includes the closing '>'.)
    let spd_open = sections
        .find("<spd>")
        .ok_or(DocumentError::Missing("<spd>"))?;
    let mut budget = max_resolved_bytes;
    let (spd, next) = tokenise_section(
        sections,
        spd_open + "<spd>".len(),
        "</spd>",
        &atoms,
        &mut budget,
    )?;

    // Optional <metaspd> … </metaspd> between </spd> and <atom_table>.
    let mut metaspd = Vec::new();
    if let Some(metaspd_open) = sections[next..].find("<metaspd>") {
        let start = next + metaspd_open + "<metaspd>".len();
        let (elements, _) = tokenise_section(sections, start, "</metaspd>", &atoms, &mut budget)?;
        metaspd = elements;
    }

    Ok(AtomDocument {
        atoms,
        spd,
        metaspd,
    })
}

/// Parse the `<a>text</a>` entries between the atom_table markers, unescaping XML entities.
fn parse_atom_table(region: &str) -> Result<Vec<String>, DocumentError> {
    let mut atoms = Vec::new();
    let mut rest = region;
    while let Some(open) = rest.find("<a>") {
        let after = &rest[open + "<a>".len()..];
        let close = after
            .find("</a>")
            .ok_or(DocumentError::Malformed("atom entry without close tag"))?;
        atoms.push(atom::xml_unescape(&after[..close]));
        rest = &after[close + "</a>".len()..];
    }
    Ok(atoms)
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
    // Element name: atom reference bytes only, up to whitespace, '>' or '/'.
    let name_start = i;
    while i < bytes.len() && !bytes[i].is_ascii_whitespace() && bytes[i] != b'>' && bytes[i] != b'/'
    {
        i += 1;
    }
    if name_start == i {
        return Err(DocumentError::Malformed("element without a name"));
    }
    let name_bytes = &text[name_start..i];
    let name = resolve(name_bytes.as_bytes(), atoms, budget)?;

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
        if key_start == i {
            return Err(DocumentError::Malformed("attribute without a name"));
        }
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
        let value = resolve(&text.as_bytes()[value_start..i], atoms, budget)?;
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
fn resolve(encoded: &[u8], atoms: &[String], budget: &mut usize) -> Result<String, DocumentError> {
    if encoded.is_empty() {
        return Ok(String::new());
    }
    let index =
        atom::decode(encoded).map_err(|_| DocumentError::BadAtomReference(encoded.to_vec()))?;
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
        parse(&document(&at_bound, None)).expect("parse at the bound");

        let mut over_bound = String::new();
        for _ in 0..MAX_DEPTH {
            over_bound.push_str(&format!("<{}>", enc(4)));
        }
        over_bound.push_str(&format!("<{}/>", enc(4)));
        for _ in 0..MAX_DEPTH {
            over_bound.push_str(&format!("</{}>", enc(4)));
        }
        assert!(matches!(
            parse(&document(&over_bound, None)),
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
        let mut doc = String::new();
        doc.push_str("<spd><");
        doc.push_str("zz!");
        doc.push_str("></zz!></spd><atom_table><a>only</a></atom_table>");
        assert!(matches!(
            parse(doc.as_bytes()),
            Err(DocumentError::BadAtomReference(_))
        ));
    }

    #[test]
    fn self_closing_element() {
        // encode(1) is "0" (alphabet '.0123…': '0' is digit value 1).
        let mut doc = String::new();
        doc.push_str("<spd><");
        doc.push_str(&enc(1));
        doc.push_str("/></spd><atom_table><a>zero</a><a>one</a></atom_table>");
        let parsed = parse(doc.as_bytes()).expect("parse");
        assert_eq!(parsed.spd.len(), 1);
        assert_eq!(parsed.spd[0].name, "one");
        assert!(parsed.spd[0].children.is_empty());
        assert_eq!(parsed.spd[0].text, "");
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
        // An element without a name is rejected during grammar validation.
        let doc = "<spd>< x></spd><atom_table><a>zero</a></atom_table>";
        assert!(matches!(
            parse(doc.as_bytes()),
            Err(DocumentError::Malformed(_))
        ));
        // An attribute without a key is rejected as well.
        let doc = format!(
            "<spd><{} =\"v\"></{}></spd><atom_table><a>zero</a></atom_table>",
            enc(0),
            enc(0)
        );
        assert!(matches!(
            parse(doc.as_bytes()),
            Err(DocumentError::Malformed(_))
        ));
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
        let doc = document(&section, None);
        assert!(matches!(
            parse_with_budget(&doc, 500),
            Err(DocumentError::ResolvedTooLarge)
        ));
        // Exactly the resolved total is allowed.
        let parsed = parse_with_budget(&doc, 700).expect("exact budget parses");
        assert_eq!(parsed.spd.len(), 100);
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
