//! `atf_fdx_extension_data` (§5.8): four single-purpose proto3 messages, all strings.

use super::proto::{Reader, Writer};
use crate::atf::extension::ExtensionData;
use crate::error::Result;

/// The two module ids not attached to an exported class.
pub const UNATTACHED_IDS: [&str; 2] = [
    "C346FB80-49A4-4444-B079-84CC4AB4CB87",
    "E0D7C9F7-6B7C-4FE0-98A9-984DABCFD168",
];

/// `FDXConnectorInfoExtensionData` (`FDXConnectorInfoExtensionDataImpl`, fields 1–4).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FdxConnectorInfo {
    /// `connector_name` (1).
    pub connector_name: String,
    /// `connector_version` (2).
    pub connector_version: String,
    /// `source_application_name` (3).
    pub source_application_name: String,
    /// `source_application_version` (4).
    pub source_application_version: String,
}

impl ExtensionData for FdxConnectorInfo {
    const TYPE_ID: &'static str = "A7C3F9D2-8E5B-4A1C-9F2D-6B8E4C1D7A3F";

    fn to_bytes(&self) -> Vec<u8> {
        let mut w = Writer::new();
        w.string(1, &self.connector_name);
        w.string(2, &self.connector_version);
        w.string(3, &self.source_application_name);
        w.string(4, &self.source_application_version);
        w.finish()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        for (f, v) in Reader::new(bytes).fields()? {
            let s = || v.as_str().map(str::to_string);
            match f {
                1 => out.connector_name = s()?,
                2 => out.connector_version = s()?,
                3 => out.source_application_name = s()?,
                4 => out.source_application_version = s()?,
                _ => {}
            }
        }
        Ok(out)
    }
}

macro_rules! single_string {
    ($name:ident, $id:literal, $doc:literal) => {
        #[doc = $doc]
        #[derive(Clone, Debug, Default, PartialEq, Eq)]
        pub struct $name(pub String);

        impl ExtensionData for $name {
            const TYPE_ID: &'static str = $id;

            fn to_bytes(&self) -> Vec<u8> {
                let mut w = Writer::new();
                w.string(1, &self.0);
                w.finish()
            }

            fn from_bytes(bytes: &[u8]) -> Result<Self> {
                let mut out = Self::default();
                for (f, v) in Reader::new(bytes).fields()? {
                    if f == 1 {
                        out.0 = v.as_str()?.to_string();
                    }
                }
                Ok(out)
            }
        }
    };
}

single_string!(
    FdxExternalId,
    "E84DB8E6-67EE-4652-ADE7-3CEDE0D0040E",
    "`FDXExternalIdExtensionData` (`externalId`, field 1)."
);
single_string!(
    FdxExternalRevision,
    "7C1A709A-3AC0-4234-B7F7-7F4D198B0D20",
    "`FDXExternalRevisionExtensionData` (`externalRevision`, field 1)."
);
single_string!(
    FdxSchemaId,
    "860CE5C3-AF25-486B-92E7-5D9FC01590AF",
    "`FDXSchemaIdExtensionData` (`schemaId`, field 1)."
);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fdx_round_trips() {
        let c = FdxConnectorInfo {
            connector_name: "a".into(),
            connector_version: String::new(),
            source_application_name: "b".into(),
            source_application_version: "1".into(),
        };
        let b = c.to_bytes();
        assert_eq!(&b[..3], &[0x0a, 0x01, b'a']);
        assert_eq!(FdxConnectorInfo::from_bytes(&b).unwrap(), c);
        let id = FdxExternalId("ext-1".into());
        let content = id.to_content();
        assert!(content.is("e84db8e6-67ee-4652-ade7-3cede0d0040e"));
        assert_eq!(FdxExternalId::from_content(&content).unwrap(), id);
        assert!(FdxSchemaId::from_content(&content).is_err());
    }
}
