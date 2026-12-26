//! Drawing exchange metadata carried by neutral-model objects.

use super::boost::{ArchiveReader, ArchiveWriter};
use crate::atf::extension::ExtensionData;
use crate::error::{Result, TranslatorError};

fn begin(key: &str) -> ArchiveWriter {
    let mut w = ArchiveWriter::new();
    for class in [key, "base", "object data"] {
        w.object(class, false);
    }
    w
}

fn read<'a>(bytes: &'a [u8], key: &str) -> Result<ArchiveReader<'a>> {
    let mut r = ArchiveReader::new(bytes)?;
    for class in [key, "base", "object data"] {
        r.object(class)?;
    }
    Ok(r)
}

/// Directory-entry switches independent of the underlying geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EntityFlags {
    /// Entity use, such as annotation or construction geometry.
    pub usage: u8,
    /// Attribute inheritance.
    pub hierarchy: u8,
    /// Physical and logical dependency bits.
    pub subordinate: u8,
}

impl ExtensionData for EntityFlags {
    const TYPE_ID: &'static str = "D41DE096-704B-4068-A5DC-EA274E1CE971";
    fn to_bytes(&self) -> Vec<u8> {
        let mut w = begin("flags");
        for v in [self.usage, self.hierarchy, self.subordinate] {
            w.int(i64::from(v));
        }
        w.finish()
    }
    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut r = read(bytes, "flags")?;
        let mut field = |max: u8| {
            u8::try_from(r.int()?)
                .ok()
                .filter(|&n| n <= max)
                .ok_or_else(|| TranslatorError::invalid("invalid drawing entity flag"))
        };
        Ok(Self {
            usage: field(6)?,
            hierarchy: field(2)?,
            subordinate: field(3)?,
        })
    }
}

/// Associativity group form: unordered or ordered, with or without back pointers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Group(pub i64);

impl ExtensionData for Group {
    const TYPE_ID: &'static str = "7F5F3FF1-C1A2-456E-A541-7FDEA6C2787D";
    fn to_bytes(&self) -> Vec<u8> {
        let mut w = begin("group");
        w.int(self.0);
        w.finish()
    }
    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let form = read(bytes, "group")?.int()?;
        match form {
            1 | 7 | 14 | 15 => Ok(Self(form)),
            _ => Err(TranslatorError::invalid("invalid drawing group form")),
        }
    }
}
