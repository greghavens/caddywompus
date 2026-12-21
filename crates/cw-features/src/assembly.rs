//! The assembly-context proxy model (§1.3, settled): a proxy object represents a feature
//! as it appears inside one occurrence of an assembly.
//!
//! - `nativeObject` returns the native object this proxy stands for, or `null` when the
//!   object is already native.
//! - `createForAssemblyContext(occurrence)` returns the proxy for an occurrence, or `null`
//!   when the object is not native (you cannot proxy a proxy); a null occurrence records
//!   code 3.
//! - `Feature.assemblyContext` returns the proxy's occurrence, or `null` for a native
//!   object.
//!
//! Which classes carry the proxy members is settled (§1.3): Box, Cylinder, Coil,
//! CopyPasteBody, CutPasteBody and FormFeature have none; Thread and Revolve are not in the
//! stated list (see `FeatureClass::is_proxyable`).

/// An assembly occurrence, addressed by this id.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct OccurrenceId(pub(crate) u32);

impl OccurrenceId {
    /// The raw allocation index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u32 {
        self.0
    }
}

/// The result of `createForAssemblyContext`: either the proxy's occurrence or the settled
/// failure when the object is not native (code 3) — the proxy itself is the native
/// feature's id; the caller keeps the mapping occurrence → feature.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProxyResult {
    /// The proxy for this occurrence.
    Proxy(OccurrenceId),
    /// `null`: the object is not native (already a proxy). Code 3 is recorded by the
    /// caller layer (`FeatureError::NullArgument`).
    NotNative,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn occurrence_ids_round_trip() {
        let occ = OccurrenceId(42);
        assert_eq!(occ.index(), 42);
    }

    #[test]
    fn proxy_result_variants() {
        assert_eq!(ProxyResult::NotNative, ProxyResult::NotNative);
    }
}
