//! `atf_3mf_extension_data` (§5.7): the 3MF object type of a mesh resource, kept so a
//! read-modify-write preserves it.

use crate::atf::extension::ExtensionData;
use crate::error::{Result, TranslatorError};

/// The 3MF object types (`type` attribute of `<object>`, 3MF core specification).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ResourceObjectType {
    /// `model` (the default).
    #[default]
    Model,
    /// `support`.
    Support,
    /// `solidsupport`.
    SolidSupport,
    /// `surface`.
    Surface,
    /// `other`.
    Other,
}

impl ResourceObjectType {
    /// The attribute value.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Model => "model",
            Self::Support => "support",
            Self::SolidSupport => "solidsupport",
            Self::Surface => "surface",
            Self::Other => "other",
        }
    }

    /// Parses an attribute value; an absent attribute means `model`.
    ///
    /// # Errors
    /// An unknown value.
    pub fn parse(s: &str) -> Result<Self> {
        Ok(match s {
            "" | "model" => Self::Model,
            "support" => Self::Support,
            "solidsupport" => Self::SolidSupport,
            "surface" => Self::Surface,
            "other" => Self::Other,
            _ => {
                return Err(TranslatorError::parse(format!(
                    "unknown 3MF object type '{s}'"
                )));
            }
        })
    }
}

/// `ResourceObjectTypeExtensionData`. Its type id and payload layout are not recorded;
/// this crate stores the attribute value as UTF-8 under the class name (`UNCERTAIN.md`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ResourceObjectTypeExtensionData(pub ResourceObjectType);

impl ExtensionData for ResourceObjectTypeExtensionData {
    const TYPE_ID: &'static str = "C3MFExtensionData::ResourceObjectTypeExtensionData";

    fn to_bytes(&self) -> Vec<u8> {
        self.0.as_str().as_bytes().to_vec()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let s = std::str::from_utf8(bytes)
            .map_err(|_| TranslatorError::parse("3MF object type is not text"))?;
        ResourceObjectType::parse(s).map(Self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn object_types_round_trip() {
        for t in [
            ResourceObjectType::Model,
            ResourceObjectType::Support,
            ResourceObjectType::SolidSupport,
            ResourceObjectType::Surface,
            ResourceObjectType::Other,
        ] {
            let e = ResourceObjectTypeExtensionData(t);
            assert_eq!(
                ResourceObjectTypeExtensionData::from_bytes(&e.to_bytes()).unwrap(),
                e
            );
        }
        assert_eq!(
            ResourceObjectType::parse("").unwrap(),
            ResourceObjectType::Model
        );
        assert!(ResourceObjectType::parse("x").is_err());
    }
}
