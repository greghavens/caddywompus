//! The localisation tables of a content store (`localization/<store>-<code>.xlf`).
//!
//! Each file is an XLIFF document holding one table for one language: every `trans-unit`
//! maps its `id` (the stored, untranslated text) to the text of its `target`. The `source`
//! element is not read. When an id occurs twice, the first unit is kept.

use std::collections::HashMap;

use crate::error::Result;
use crate::xmlmini::{self, Node};

/// The language codes a store ships tables for, in file-name form.
pub const LANGUAGE_CODES: [&str; 15] = [
    "chs", "cht", "csy", "deu", "eng", "esp", "fra", "hun", "ita", "jpn", "kor", "plk", "ptb",
    "rus", "trk",
];

/// The table file of `store` for `code` in a `localization` folder. The name is
/// `<store>-<code>.xlf`, matched without regard to ASCII case, as the stores were written
/// on a case-insensitive file system and ship mixed-case names.
///
/// # Errors
/// The folder cannot be listed.
pub fn find_table(
    dir: &std::path::Path,
    store: &str,
    code: &str,
) -> Result<Option<std::path::PathBuf>> {
    let wanted = format!("{store}-{code}.xlf");
    for entry in std::fs::read_dir(dir)? {
        let entry = entry?;
        if entry
            .file_name()
            .to_str()
            .is_some_and(|n| n.eq_ignore_ascii_case(&wanted))
        {
            return Ok(Some(entry.path()));
        }
    }
    Ok(None)
}

/// One language's table.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Localization {
    entries: HashMap<String, String>,
}

fn collect(node: &Node, entries: &mut HashMap<String, String>) {
    for child in &node.children {
        if child.name == "trans-unit" {
            if let Some(id) = child.attr("id") {
                let target = child
                    .children_named("target")
                    .map(|t| t.text.as_str())
                    .collect::<String>();
                entries.entry(id.to_owned()).or_insert(target);
            }
        } else {
            collect(child, entries);
        }
    }
}

impl Localization {
    /// Parse one `.xlf` file.
    ///
    /// # Errors
    /// The document is not well-formed.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let root = xmlmini::parse_document(data)?;
        let mut entries = HashMap::new();
        collect(&root, &mut entries);
        Ok(Self { entries })
    }

    /// Build a table from pairs; the first pair for an id is kept.
    #[must_use]
    pub fn from_pairs<I: IntoIterator<Item = (String, String)>>(pairs: I) -> Self {
        let mut entries = HashMap::new();
        for (k, v) in pairs {
            entries.entry(k).or_insert(v);
        }
        Self { entries }
    }

    /// The translation of `text`, if the table has one.
    #[must_use]
    pub fn get(&self, text: &str) -> Option<&str> {
        self.entries.get(text).map(String::as_str)
    }

    /// `text` translated, or unchanged when the table has no entry for it.
    #[must_use]
    pub fn translate<'a>(&'a self, text: &'a str) -> &'a str {
        self.get(text).unwrap_or(text)
    }

    /// The number of distinct ids.
    #[must_use]
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Whether the table is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// All entries, sorted by id.
    #[must_use]
    pub fn sorted(&self) -> Vec<(&str, &str)> {
        let mut v: Vec<_> = self
            .entries
            .iter()
            .map(|(k, v)| (k.as_str(), v.as_str()))
            .collect();
        v.sort_unstable();
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn first_unit_wins_and_source_is_ignored() {
        let doc = br#"<?xml version="1.0" encoding="utf-8"?>
<xliff version="1.2"><file><body>
<trans-unit id="A"><source>x</source><target>Eins</target></trans-unit>
<trans-unit id="A"><source>A</source><target>Zwei</target></trans-unit>
<trans-unit id="B &amp; C"><source>B</source><target>D</target></trans-unit>
</body></file></xliff>"#;
        let l = Localization::parse(doc).unwrap();
        assert_eq!(l.get("A"), Some("Eins"));
        assert_eq!(l.get("B & C"), Some("D"));
        assert_eq!(l.translate("missing"), "missing");
        assert_eq!(l.len(), 2);
    }
}
