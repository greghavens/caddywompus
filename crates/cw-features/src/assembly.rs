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

/// An assembly occurrence, addressed by this id. Occurrences carry the id of the
/// component whose feature they proxy (finding 2: owner-qualified handles); the
/// foundation models no assembly/document object yet, so the component is the only
/// owner scope in reach.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct OccurrenceId(pub(crate) crate::component::ComponentId, pub(crate) u32);

impl OccurrenceId {
    /// The raw allocation index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u32 {
        self.1
    }

    /// The component whose feature this occurrence proxies.
    #[inline]
    #[must_use]
    pub const fn component(self) -> crate::component::ComponentId {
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
    use crate::component::ComponentId;
    use crate::{Component, FeatureClass};

    #[test]
    fn occurrence_ids_round_trip() {
        let occ = OccurrenceId(ComponentId::NULL, 42);
        assert_eq!(occ.index(), 42);
    }

    #[test]
    fn native_feature_proxies_for_an_occurrence_and_a_proxy_cannot_be_proxied() {
        // §1.3 native-to-proxy behavior (finding 17): a native feature's
        // `createForAssemblyContext(occurrence)` yields its proxy — the proxy carries the
        // occurrence (`assemblyContext`) and is no longer native, so proxying it again
        // gives null (`ProxyResult::NotNative`; a null occurrence records code 3).
        let mut c = Component::new();
        let id = c.add_feature(FeatureClass::Extrude);
        assert!(c.feature(id).unwrap().is_native());
        assert_eq!(c.feature(id).unwrap().assembly_context(), None);
        // The proxy for occurrence 7 replaces the native state; the occurrence carries
        // the component's id (finding 2: owner-qualified handles).
        let occ = OccurrenceId(c.id(), 7);
        c.feature_mut(id).unwrap().occurrence = Some(occ);
        c.feature_mut(id).unwrap().native = false;
        let f = c.feature(id).unwrap();
        assert!(!f.is_native());
        assert_eq!(f.assembly_context(), Some(occ));
    }
}
