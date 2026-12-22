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
//! Which classes carry the proxy members is settled (§1.3, m-z §1.3): Box, Cylinder,
//! Coil, CopyPasteBody, CutPasteBody and FormFeature have none; SphereFeature and
//! TorusFeature have none either (m-z §1.3: they declare no class-specific members at
//! all); every other modelled class carries them, including the m-z classes Thread and
//! Revolve. RuleFilletFeature is the remaining m-z exception and is not modelled here
//! (see `FeatureClass::is_proxyable`).

use crate::feature::FeatureId;

/// An assembly occurrence, addressed by this id. Occurrences carry the id of the
/// component whose feature they proxy (finding 2: owner-qualified handles); the
/// foundation models no assembly/document object yet, so the component is the only
/// owner scope in reach. Occurrences are allocated by [`Component`](crate::component::Component)
/// — [`allocate_occurrence`](crate::component::Component::allocate_occurrence) — and a
/// proxy constructor resolves an occurrence only against its allocating component
/// (finding 9). The allocation index is wide (u64) and checked on allocation
/// (finding 14).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct OccurrenceId(pub(crate) crate::component::ComponentId, pub(crate) u64);

impl OccurrenceId {
    /// The raw allocation index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u64 {
        self.1
    }

    /// The component whose feature this occurrence proxies.
    #[inline]
    #[must_use]
    pub const fn component(self) -> crate::component::ComponentId {
        self.0
    }

    /// Builds an occurrence id from its component and raw allocation index
    /// (the same raw-constructor shape as the cw_topology id types).
    #[inline]
    #[must_use]
    pub const fn new(component: crate::component::ComponentId, index: u64) -> Self {
        Self(component, index)
    }
}

/// The handle of an assembly-context proxy (finding 9): the native feature the proxy
/// stands for (`nativeObject`) and the occurrence it is seen through
/// (`assemblyContext`). Resolving the handle goes through the owning component: the
/// native feature must still be live, and the occurrence must instance that component.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ProxyHandle {
    native: FeatureId,
    occurrence: OccurrenceId,
}

impl ProxyHandle {
    /// The handle for the native feature `native` seen through `occurrence`. The
    /// component's proxy constructor builds these (finding 9).
    #[inline]
    pub(crate) const fn new(native: FeatureId, occurrence: OccurrenceId) -> Self {
        Self { native, occurrence }
    }

    /// `nativeObject` of the proxy: the native feature it stands for.
    #[inline]
    #[must_use]
    pub const fn native_object(self) -> FeatureId {
        self.native
    }

    /// `assemblyContext` of the proxy: the occurrence it is seen through.
    #[inline]
    #[must_use]
    pub const fn occurrence(self) -> OccurrenceId {
        self.occurrence
    }
}

/// The result of `createForAssemblyContext`: either the proxy handle — carrying both
/// the native feature identity and the occurrence (finding 9) — or the settled failure
/// when the object is not native (code 3); you cannot proxy a proxy. A null occurrence
/// or an occurrence that does not instance the feature's component records code 3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProxyResult {
    /// The proxy for this occurrence.
    Proxy(ProxyHandle),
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
        // `createForAssemblyContext(occurrence)` yields its proxy — the handle carries
        // the native feature identity and the occurrence path (finding 9), the feature
        // is no longer native, so proxying it again gives null (code 3 at the caller
        // layer).
        let mut c = Component::new();
        let id = c.add_feature(FeatureClass::Extrude);
        assert!(c.feature(id).unwrap().is_native());
        assert_eq!(c.feature(id).unwrap().assembly_context(), None);
        let occ = c.allocate_occurrence();
        assert_eq!(occ.component(), c.id());
        let ProxyResult::Proxy(handle) = c.create_for_assembly_context(id, occ).unwrap() else {
            panic!("a native feature proxies");
        };
        assert_eq!(handle.native_object(), id);
        assert_eq!(handle.occurrence(), occ);
        let f = c.feature(id).unwrap();
        assert!(!f.is_native());
        assert_eq!(f.assembly_context(), Some(occ));
        // Proxying the proxy again: null.
        assert_eq!(
            c.create_for_assembly_context(id, occ).unwrap(),
            ProxyResult::NotNative
        );
    }

    #[test]
    fn proxy_constructor_validates_the_occurrence() {
        // Finding 9: the occurrence must instance the feature's component and must
        // have been allocated by it; a foreign or unallocated occurrence records code 3
        // (null), and a deleted feature cannot be proxied.
        let mut c = Component::new();
        let id = c.add_feature(FeatureClass::Extrude);
        let foreign = OccurrenceId(ComponentId::NULL, 0);
        assert_eq!(
            c.create_for_assembly_context(id, foreign)
                .unwrap_err()
                .code(),
            crate::error::FeatureErrorCode::BadApiCallError
        );
        let unallocated = OccurrenceId(c.id(), 99);
        assert_eq!(
            c.create_for_assembly_context(id, unallocated)
                .unwrap_err()
                .code(),
            crate::error::FeatureErrorCode::BadApiCallError
        );
        let occ = c.allocate_occurrence();
        c.delete_me(id).unwrap();
        assert_eq!(
            c.create_for_assembly_context(id, occ).unwrap_err().code(),
            crate::error::FeatureErrorCode::BadApiCallError
        );
    }
}
