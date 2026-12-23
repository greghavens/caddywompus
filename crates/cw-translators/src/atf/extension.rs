//! The extension-data mechanism (translators-and-derivatives.md §2.8).
//!
//! Format-specific information without a place in the neutral model travels as
//! [`ExtensionDataContent`] attached to a node: a type id (a GUID string), the serialized
//! payload bytes, an object path, a length unit, a transform and file references. Each
//! extension-data class implements [`ExtensionData`]: a static type id, serialization
//! (`AsExtensionDataContent`), deserialization (the constructor from content) and, usually,
//! `TransformBy` so the payload follows assembly transforms. The payload format is per
//! module (Boost text archive, proto3 or the class's own layout, §2.8).
//!
//! A consumer advertises the type ids it accepts (`IConsumer::SupportedExtensions`); the
//! processor hands that set to the producer before the run (§2.3).

use std::collections::BTreeSet;

use cw_math::Matrix4;

use crate::error::Result;
use crate::units::AtfUnit;

/// `ATF::ExtensionDataContent` (§2.8).
#[derive(Clone, Debug, PartialEq)]
pub struct ExtensionDataContent {
    /// The extension type id (a GUID string, compared case-insensitively).
    pub type_id: String,
    /// The serialized payload.
    pub data: Vec<u8>,
    /// The path of the object the data belongs to.
    pub object_path: String,
    /// The kind of `object_path`.
    pub object_path_type: i32,
    /// The length unit of the payload's coordinates, when it has any.
    pub length_unit: Option<AtfUnit>,
    /// The transform accumulated onto the payload.
    pub transform: Matrix4,
    /// Files the payload refers to (`FileReferenceCount` / `FileReferenceAt`).
    pub file_references: Vec<String>,
}

impl ExtensionDataContent {
    /// Content of `type_id` carrying `data`, with an identity transform and no path,
    /// unit or file references.
    pub fn new(type_id: impl Into<String>, data: Vec<u8>) -> Self {
        Self {
            type_id: type_id.into(),
            data,
            object_path: String::new(),
            object_path_type: 0,
            length_unit: None,
            transform: Matrix4::IDENTITY,
            file_references: Vec::new(),
        }
    }

    /// True when the content is of `type_id` (GUIDs compare case-insensitively: some ids
    /// are stored in mixed case, §5.2).
    #[must_use]
    pub fn is(&self, type_id: &str) -> bool {
        self.type_id.eq_ignore_ascii_case(type_id)
    }
}

/// One extension-data class.
pub trait ExtensionData: Sized {
    /// The static `kExtensionDataTypeId`.
    const TYPE_ID: &'static str;

    /// Serializes the payload (`AsExtensionDataContent`).
    fn to_bytes(&self) -> Vec<u8>;

    /// Deserializes a payload (the constructor from content).
    ///
    /// # Errors
    /// A malformed payload.
    fn from_bytes(bytes: &[u8]) -> Result<Self>;

    /// Applies an assembly transform to the payload (`TransformBy`). The default does
    /// nothing (payloads without geometry).
    fn transform_by(&mut self, _m: &Matrix4) {}

    /// The content object of this payload.
    fn to_content(&self) -> ExtensionDataContent {
        ExtensionDataContent::new(Self::TYPE_ID, self.to_bytes())
    }

    /// Reads the payload of `content`.
    ///
    /// # Errors
    /// A content of another type id, or a malformed payload.
    fn from_content(content: &ExtensionDataContent) -> Result<Self> {
        if !content.is(Self::TYPE_ID) {
            return Err(crate::error::TranslatorError::invalid(format!(
                "extension data of type {} is not {}",
                content.type_id,
                Self::TYPE_ID
            )));
        }
        Self::from_bytes(&content.data)
    }
}

/// The set of extension type ids a consumer accepts, normalised to upper case.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ExtensionIdSet(BTreeSet<String>);

impl ExtensionIdSet {
    /// An empty set.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds an id.
    pub fn insert(&mut self, id: &str) {
        self.0.insert(id.to_ascii_uppercase());
    }

    /// True when the id is in the set.
    #[must_use]
    pub fn contains(&self, id: &str) -> bool {
        self.0.contains(&id.to_ascii_uppercase())
    }

    /// The number of ids.
    #[must_use]
    pub fn len(&self) -> usize {
        self.0.len()
    }

    /// True when empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

impl<'a> FromIterator<&'a str> for ExtensionIdSet {
    fn from_iter<T: IntoIterator<Item = &'a str>>(iter: T) -> Self {
        let mut s = Self::new();
        for id in iter {
            s.insert(id);
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_compare_case_insensitively() {
        let c = ExtensionDataContent::new("620AE48A-82C0-4924-A7b4-D228A708F551", vec![]);
        assert!(c.is("620ae48a-82c0-4924-a7b4-d228a708f551"));
        let set: ExtensionIdSet = ["abc-def"].into_iter().collect();
        assert!(set.contains("ABC-DEF"));
        assert_eq!(set.len(), 1);
    }
}
