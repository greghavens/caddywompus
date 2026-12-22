//! The product-data blob a design archive may carry.
//!
//! Local documents never get a new blob; only a blob already present in an opened archive
//! is kept. It is read as JSON when the archive opens and written back as compact JSON (no
//! whitespace) with its keys in their original order. Content that is not valid JSON is
//! kept as an empty blob.

/// The extension of the blob part.
pub const PIM_BLOB_EXTENSION: &str = ".pim";
/// The name of the blob folder in an archive.
pub const PIM_BLOB_FOLDER: &str = "PIM";

/// Whether an archive part name is a product-data blob.
pub fn is_pim_blob_part(part_name: &str) -> bool {
    part_name.ends_with(PIM_BLOB_EXTENSION)
}

/// A product-data blob kept from an opened archive.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PimBlob {
    compact: String,
}

impl PimBlob {
    /// Reads a blob part. Valid JSON is kept in compact form with its key order; anything
    /// else gives an empty blob.
    pub fn from_part_bytes(bytes: &[u8]) -> Self {
        let valid = serde_json::from_slice::<serde::de::IgnoredAny>(bytes).is_ok();
        let compact = match (valid, std::str::from_utf8(bytes)) {
            (true, Ok(text)) => minify_json(text),
            _ => String::new(),
        };
        Self { compact }
    }

    /// Whether the blob holds no JSON.
    pub fn is_empty(&self) -> bool {
        self.compact.is_empty()
    }

    /// The JSON text the blob holds.
    pub fn json(&self) -> &str {
        &self.compact
    }

    /// The bytes written back into the archive on save.
    pub fn to_part_bytes(&self) -> Vec<u8> {
        self.compact.as_bytes().to_vec()
    }
}

/// Removes every whitespace character outside string literals of valid JSON text, keeping
/// everything else (key order, number spelling, escapes) as it is.
pub fn minify_json(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut in_string = false;
    let mut escaped = false;
    for c in text.chars() {
        if in_string {
            out.push(c);
            if escaped {
                escaped = false;
            } else if c == '\\' {
                escaped = true;
            } else if c == '"' {
                in_string = false;
            }
        } else if c == '"' {
            in_string = true;
            out.push(c);
        } else if !matches!(c, ' ' | '\t' | '\n' | '\r') {
            out.push(c);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blob_is_compacted_with_key_order_and_strings_kept() {
        let text = "{\n  \"zeta\": 1,\n  \"alpha\": \"a b\\\" c\",\n  \"list\": [ 1.50, 2e3 ]\n}";
        let blob = PimBlob::from_part_bytes(text.as_bytes());
        assert_eq!(
            blob.json(),
            r#"{"zeta":1,"alpha":"a b\" c","list":[1.50,2e3]}"#
        );
        assert_eq!(
            PimBlob::from_part_bytes(&blob.to_part_bytes()),
            blob,
            "a second save writes the same bytes"
        );
    }

    #[test]
    fn invalid_content_becomes_an_empty_blob() {
        assert!(PimBlob::from_part_bytes(b"{\"open\": ").is_empty());
        assert!(PimBlob::from_part_bytes(&[0xff, 0xfe]).is_empty());
        assert!(PimBlob::from_part_bytes(b"").to_part_bytes().is_empty());
    }

    #[test]
    fn blob_parts_are_recognised_by_extension() {
        assert!(is_pim_blob_part("Asset/PIM.BlobParts/root.pim"));
        assert!(!is_pim_blob_part("Asset/Breps.BlobParts/BREP.1.smbh"));
    }
}
