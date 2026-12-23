//! M-Z §18: the Sphere and Torus primitives.
//!
//! - [`SphereFeature`] and [`TorusFeature`] have **no members** beyond
//!   [`Feature`](crate::feature::Feature): M-Z §1.3 settles that the two
//!   classes declare no class-specific members at all — they inherit only
//!   what `Feature` declares (including the `assemblyContext` base slot).
//!   They carry no `nativeObject` and no `createForAssemblyContext`, so
//!   [`FeatureClass::is_proxyable`](crate::feature::FeatureClass::is_proxyable)
//!   is `false` for both.
//! - [`SphereFeatures`] and [`TorusFeatures`] are **read-only** collections
//!   (`item`, `itemByName`, `count`, iteration; M-Z §18): **no `add`** — the
//!   API cannot create these primitives (the UI Sphere and Torus primitives
//!   produce them; M-Z directs fixture files with UI-made primitives for the
//!   oracle). The generic [`Component::add_feature`] class hook is this
//!   model's fixture path, exactly as for the Box, Cylinder and Coil
//!   primitives, which the API likewise cannot create.
//! - Iteration is the Rust form of the API's `copyTo`/`iterable_type`
//!   iteration (§1.2): [`SphereFeatures::iter`] and
//!   [`TorusFeatures::iter`] walk the live features in creation order.
//! - Dimension exposure stays OPEN (M-Z §18 UNCERTAIN): the two classes
//!   allocate no initial parameter roles
//!   ([`FeatureClass::initial_parameter_roles`] falls through to the empty
//!   list), and the open question is registered as CF-227 in `UNCERTAIN.md`
//!   with the pin `sphere_torus_dimension_exposure_open`.

use crate::component::Component;
use crate::error::FeatureError;
use crate::feature::{Feature, FeatureClass, FeatureId};

/// The live features of one class, in creation order (U-GEN1).
fn live_ids_of(comp: &Component, class: FeatureClass) -> Vec<FeatureId> {
    comp.iter_creation_order()
        .filter(|f| f.class() == class)
        .map(Feature::id)
        .collect()
}

// ---------------------------------------------------------------------------
// The marker feature views (M-Z §1.3: no members beyond Feature)
// ---------------------------------------------------------------------------

/// `SphereFeature` (M-Z §18): no members beyond [`Feature`].
#[derive(Clone, Copy, Debug)]
pub struct SphereFeature<'a> {
    comp: &'a Component,
    id: FeatureId,
}

impl<'a> SphereFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, id: FeatureId) -> Self {
        Self { comp, id }
    }

    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.id
    }

    /// The `classType` string (§1.10).
    #[must_use]
    pub const fn class_type(&self) -> &'static str {
        FeatureClass::Sphere.class_type()
    }

    /// The base [`Feature`] record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.id)
    }
}

/// `TorusFeature` (M-Z §18): no members beyond [`Feature`].
#[derive(Clone, Copy, Debug)]
pub struct TorusFeature<'a> {
    comp: &'a Component,
    id: FeatureId,
}

impl<'a> TorusFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, id: FeatureId) -> Self {
        Self { comp, id }
    }

    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.id
    }

    /// The `classType` string (§1.10).
    #[must_use]
    pub const fn class_type(&self) -> &'static str {
        FeatureClass::Torus.class_type()
    }

    /// The base [`Feature`] record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.id)
    }
}

// ---------------------------------------------------------------------------
// The read-only collections (§1.2 shared pattern; M-Z §18: no `add`)
// ---------------------------------------------------------------------------

/// `SphereFeatures` (M-Z §18): read-only (`item`, `itemByName`, `count`,
/// iteration). The API cannot create a sphere, so the collection has no
/// `add`.
#[derive(Clone, Copy, Debug)]
pub struct SphereFeatures<'a> {
    comp: &'a Component,
}

impl<'a> SphereFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// `item(index)`: the sphere feature at `index` in creation order.
    pub fn item(&self, index: usize) -> Result<SphereFeature<'a>, FeatureError> {
        let id = live_ids_of(self.comp, FeatureClass::Sphere)
            .get(index)
            .copied()
            .ok_or(FeatureError::BadIndex)?;
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(SphereFeature::new(self.comp, id))
    }

    /// `count`: the live sphere feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        live_ids_of(self.comp, FeatureClass::Sphere).len()
    }

    /// `itemByName(name)`.
    pub fn item_by_name(
        &self,
        name: Option<&str>,
    ) -> Result<Option<SphereFeature<'a>>, FeatureError> {
        let Some(name) = name else {
            return Err(FeatureError::NullName);
        };
        if name.is_empty() {
            return Ok(None);
        }
        for id in live_ids_of(self.comp, FeatureClass::Sphere) {
            if self.comp.feature(id).is_some_and(|f| f.name() == name) {
                return Ok(Some(SphereFeature::new(self.comp, id)));
            }
        }
        Ok(None)
    }

    /// Iteration over the live sphere features in creation order — the Rust
    /// form of the API's `copyTo`/`iterable_type` iteration (§1.2).
    pub fn iter(&self) -> impl Iterator<Item = SphereFeature<'a>> + 'a {
        let comp = self.comp;
        live_ids_of(comp, FeatureClass::Sphere)
            .into_iter()
            .filter_map(move |id| comp.feature(id).map(|_| SphereFeature::new(comp, id)))
    }
}

/// `TorusFeatures` (M-Z §18): read-only (`item`, `itemByName`, `count`,
/// iteration). The API cannot create a torus, so the collection has no
/// `add`.
#[derive(Clone, Copy, Debug)]
pub struct TorusFeatures<'a> {
    comp: &'a Component,
}

impl<'a> TorusFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// `item(index)`: the torus feature at `index` in creation order.
    pub fn item(&self, index: usize) -> Result<TorusFeature<'a>, FeatureError> {
        let id = live_ids_of(self.comp, FeatureClass::Torus)
            .get(index)
            .copied()
            .ok_or(FeatureError::BadIndex)?;
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(TorusFeature::new(self.comp, id))
    }

    /// `count`: the live torus feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        live_ids_of(self.comp, FeatureClass::Torus).len()
    }

    /// `itemByName(name)`.
    pub fn item_by_name(
        &self,
        name: Option<&str>,
    ) -> Result<Option<TorusFeature<'a>>, FeatureError> {
        let Some(name) = name else {
            return Err(FeatureError::NullName);
        };
        if name.is_empty() {
            return Ok(None);
        }
        for id in live_ids_of(self.comp, FeatureClass::Torus) {
            if self.comp.feature(id).is_some_and(|f| f.name() == name) {
                return Ok(Some(TorusFeature::new(self.comp, id)));
            }
        }
        Ok(None)
    }

    /// Iteration over the live torus features in creation order — the Rust
    /// form of the API's `copyTo`/`iterable_type` iteration (§1.2).
    pub fn iter(&self) -> impl Iterator<Item = TorusFeature<'a>> + 'a {
        let comp = self.comp;
        live_ids_of(comp, FeatureClass::Torus)
            .into_iter()
            .filter_map(move |id| comp.feature(id).map(|_| TorusFeature::new(comp, id)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::Component;
    use crate::error::FeatureErrorCode;

    /// M-Z §18: the two read-only collections enumerate only their own class,
    /// in creation order (U-GEN1); `itemByName` is case-sensitive; a null name
    /// fails with code 3; an unknown name reads null without error; iteration
    /// yields the same features in the same order. Neither class is proxyable
    /// (M-Z §1.3: no `nativeObject`/`createForAssemblyContext`).
    #[test]
    fn sphere_torus_collections_enumerate_their_class() {
        let mut comp = Component::new();
        let s1 = comp.add_feature(FeatureClass::Sphere);
        let t1 = comp.add_feature(FeatureClass::Torus);
        let s2 = comp.add_feature(FeatureClass::Sphere);

        let spheres = SphereFeatures::new(&comp);
        assert_eq!(spheres.count(), 2);
        assert_eq!(spheres.item(0).unwrap().id(), s1);
        assert_eq!(spheres.item(1).unwrap().id(), s2);
        assert_eq!(
            spheres.item(2).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );

        let tori = TorusFeatures::new(&comp);
        assert_eq!(tori.count(), 1);
        assert_eq!(tori.item(0).unwrap().id(), t1);

        // A sphere collection never sees a torus.
        let sphere_name = comp.feature(s1).unwrap().name().to_owned();
        assert_eq!(sphere_name, "SpherePrimitive1");

        // itemByName: exact case-sensitive match; null -> code 3; unknown -> null.
        assert_eq!(
            spheres
                .item_by_name(Some(&sphere_name))
                .unwrap()
                .unwrap()
                .id(),
            s1
        );
        assert!(
            spheres
                .item_by_name(Some(&sphere_name.to_uppercase()))
                .unwrap()
                .is_none()
        );
        assert_eq!(
            spheres.item_by_name(None).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        assert!(tori.item_by_name(Some(&sphere_name)).unwrap().is_none());

        // Iteration: same order as the indexed reads.
        let iterated: Vec<FeatureId> = spheres.iter().map(|f| f.id()).collect();
        assert_eq!(iterated, vec![s1, s2]);
        let torus_iterated: Vec<FeatureId> = tori.iter().map(|f| f.id()).collect();
        assert_eq!(torus_iterated, vec![t1]);

        // The marker views carry the settled classType strings (§1.10).
        assert_eq!(
            spheres.item(0).unwrap().class_type(),
            "cw::fusion::SphereFeature"
        );
        assert_eq!(
            tori.item(0).unwrap().class_type(),
            "cw::fusion::TorusFeature"
        );
        assert!(!FeatureClass::Sphere.is_proxyable());
        assert!(!FeatureClass::Torus.is_proxyable());
    }

    /// M-Z §18 UNCERTAIN (CF-227): the two classes allocate no initial
    /// parameter roles — the dimension exposure stays open. The fixture path
    /// (`add_feature`) records the feature with the default name and no
    /// parameters.
    #[test]
    fn sphere_torus_allocate_no_parameter_roles() {
        assert!(FeatureClass::Sphere.initial_parameter_roles().is_empty());
        assert!(FeatureClass::Torus.initial_parameter_roles().is_empty());

        let mut comp = Component::new();
        let id = comp.add_feature(FeatureClass::Sphere);
        assert_eq!(comp.feature(id).unwrap().name(), "SpherePrimitive1");
        // No role parameters were allocated for the fixture.
        assert!(comp.feature(id).unwrap().parameters().is_empty());
    }
}
