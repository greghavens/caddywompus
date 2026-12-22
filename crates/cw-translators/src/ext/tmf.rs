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

impl ResourceObjectType {
    /// The extension's stored value: 1 model, 2 solid support, 3 support, 4 other.
    /// Surface has none (it is never written).
    #[must_use]
    pub const fn ext_value(self) -> Option<i32> {
        match self {
            Self::Model => Some(1),
            Self::SolidSupport => Some(2),
            Self::Support => Some(3),
            Self::Other => Some(4),
            Self::Surface => None,
        }
    }

    /// The type of a stored value; 0 (unset) and unknown values give `None` (the writer
    /// then keeps its default, model).
    #[must_use]
    pub const fn from_ext_value(v: i64) -> Option<Self> {
        match v {
            1 => Some(Self::Model),
            2 => Some(Self::SolidSupport),
            3 => Some(Self::Support),
            4 => Some(Self::Other),
            _ => None,
        }
    }

    /// The 3MF library's object-type number (other 0, model 1, support 2, solid
    /// support 3).
    #[must_use]
    pub const fn library_value(self) -> i32 {
        match self {
            Self::Other => 0,
            Self::Model => 1,
            Self::Support => 2,
            Self::SolidSupport => 3,
            Self::Surface => 4,
        }
    }
}

/// The extension type id of [`ResourceObjectTypeExtensionData`].
pub const RESOURCE_OBJECT_TYPE_ID: &str = "F380B0CE-D46F-42C0-A166-8B0F2D6838AF";

/// `ResourceObjectTypeExtensionData`: the payload is the compact JSON
/// `{"m_resObjType":N}` with N from [`ResourceObjectType::ext_value`] (0 = unset).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ResourceObjectTypeExtensionData(pub Option<ResourceObjectType>);

impl ExtensionData for ResourceObjectTypeExtensionData {
    const TYPE_ID: &'static str = RESOURCE_OBJECT_TYPE_ID;

    fn to_bytes(&self) -> Vec<u8> {
        let n = self.0.and_then(ResourceObjectType::ext_value).unwrap_or(0);
        format!("{{\"m_resObjType\":{n}}}").into_bytes()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let v: serde_json::Value = serde_json::from_slice(bytes)
            .map_err(|e| TranslatorError::parse(format!("3MF object type: {e}")))?;
        let n = v
            .get("m_resObjType")
            .and_then(serde_json::Value::as_i64)
            .ok_or_else(|| TranslatorError::parse("3MF object type: no m_resObjType"))?;
        Ok(Self(ResourceObjectType::from_ext_value(n)))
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
            ResourceObjectType::Other,
        ] {
            let e = ResourceObjectTypeExtensionData(Some(t));
            assert_eq!(
                ResourceObjectTypeExtensionData::from_bytes(&e.to_bytes()).unwrap(),
                e
            );
        }
        assert_eq!(
            ResourceObjectTypeExtensionData(Some(ResourceObjectType::Support)).to_bytes(),
            br#"{"m_resObjType":3}"#
        );
        assert_eq!(
            ResourceObjectTypeExtensionData(None).to_bytes(),
            br#"{"m_resObjType":0}"#
        );
        assert_eq!(
            ResourceObjectTypeExtensionData(Some(ResourceObjectType::Surface)).to_bytes(),
            br#"{"m_resObjType":0}"#
        );
        assert_eq!(
            ResourceObjectTypeExtensionData::from_bytes(br#"{"m_resObjType":0}"#)
                .unwrap()
                .0,
            None
        );
        assert_eq!(ResourceObjectType::SolidSupport.library_value(), 3);
        assert_eq!(
            ResourceObjectType::parse("").unwrap(),
            ResourceObjectType::Model
        );
        assert!(ResourceObjectType::parse("x").is_err());
    }
}
