//! A design's own materials and appearances, their assignments to bodies, faces and
//! occurrences, the per-body texture mappings, and the undo history of all of it.
//!
//! Every registered asset gets a key from a running per-design counter. The key is the
//! asset's identity inside the design: several entries can share one asset id (copies keep
//! the id of their source), so nothing here is keyed by id. Collections list entries in
//! registration order.
//!
//! Every change (adding, copying, deleting, editing, assigning, changing a texture mapping)
//! is one undoable transaction; none of them is a timeline feature. An edit replaces the
//! entry's asset in place, so every entity using it sees the change and the key stays valid.

use super::asset::{ApiAsset, AssetKind};
use super::error::{ApiError, ApiResult};
use super::texmap::{BodyKind, TextureMapping};
use super::wide::Wide;

/// The key of a registered design asset.
pub type DesignKey = u64;

/// The id of a body, unique in the design.
pub type BodyId = u64;

/// An entity an appearance or material can be applied to.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Entity {
    /// A body.
    Body(BodyId),
    /// One face of a body.
    Face {
        /// Owning body.
        body: BodyId,
        /// Face id within the body.
        face: u64,
    },
    /// An occurrence, by its occurrence path.
    Occurrence(String),
}

/// One registered asset.
#[derive(Debug, Clone, PartialEq)]
pub struct DesignEntry {
    /// The entry's key.
    pub key: DesignKey,
    /// The asset, stored by value.
    pub asset: ApiAsset,
}

/// A body's material state.
#[derive(Debug, Clone, PartialEq)]
pub struct BodyRecord {
    /// The body.
    pub id: BodyId,
    /// The body-level appearance; `None` means inherited.
    pub appearance: Option<DesignKey>,
    /// The physical material.
    pub material: Option<DesignKey>,
    /// Face appearance overrides, in the order they were set.
    pub faces: Vec<(u64, DesignKey)>,
    /// Set while the body is being disposed of; such a body is left out of `usedBy`.
    pub disposed: bool,
    /// The body's texture mapping.
    pub mapping: TextureMapping,
}

/// Everything a transaction can change.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct DesignState {
    /// Registered assets in registration order.
    pub entries: Vec<DesignEntry>,
    /// The next key.
    pub next_key: DesignKey,
    /// Bodies in registration (creation or load) order.
    pub bodies: Vec<BodyRecord>,
    /// Occurrence appearance overrides, in the order they were set.
    pub occurrences: Vec<(String, DesignKey)>,
}

/// A design's material and appearance store with its undo history.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct DesignMaterials {
    state: DesignState,
    undo: Vec<DesignState>,
    redo: Vec<DesignState>,
}

fn name_arg(name: Option<&str>) -> ApiResult<&str> {
    name.filter(|s| !s.is_empty()).ok_or(ApiError::Invalid)
}

impl DesignMaterials {
    /// An empty design.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// A design restored from saved state (no undo history).
    #[must_use]
    pub fn from_state(state: DesignState) -> Self {
        Self {
            state,
            undo: Vec::new(),
            redo: Vec::new(),
        }
    }

    /// The current state.
    #[must_use]
    pub fn state(&self) -> &DesignState {
        &self.state
    }

    /// Run `change` as one undoable transaction; a failed change leaves the design as it was.
    ///
    /// # Errors
    /// Whatever `change` fails with.
    pub fn transact<T>(
        &mut self,
        change: impl FnOnce(&mut DesignState) -> ApiResult<T>,
    ) -> ApiResult<T> {
        let before = self.state.clone();
        match change(&mut self.state) {
            Ok(v) => {
                self.undo.push(before);
                self.redo.clear();
                Ok(v)
            }
            Err(e) => {
                self.state = before;
                Err(e)
            }
        }
    }

    /// Undo the last transaction; false when there is none.
    pub fn undo(&mut self) -> bool {
        match self.undo.pop() {
            Some(prev) => {
                let now = std::mem::replace(&mut self.state, prev);
                self.redo.push(now);
                true
            }
            None => false,
        }
    }

    /// Redo the last undone transaction; false when there is none.
    pub fn redo(&mut self) -> bool {
        match self.redo.pop() {
            Some(next) => {
                let now = std::mem::replace(&mut self.state, next);
                self.undo.push(now);
                true
            }
            None => false,
        }
    }

    /// The registered entries of one kind, in registration order.
    #[must_use]
    pub fn entries(&self, kind: AssetKind) -> Vec<&DesignEntry> {
        self.state
            .entries
            .iter()
            .filter(|e| e.asset.kind == kind)
            .collect()
    }

    /// The entry with this key.
    #[must_use]
    pub fn entry(&self, key: DesignKey) -> Option<&DesignEntry> {
        self.state.entries.iter().find(|e| e.key == key)
    }

    /// Number of entries of one kind.
    #[must_use]
    pub fn count(&self, kind: AssetKind) -> usize {
        self.entries(kind).len()
    }

    /// The `index`-th entry of one kind.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a negative index or one past the end.
    pub fn item(&self, kind: AssetKind, index: i64) -> ApiResult<DesignKey> {
        usize::try_from(index)
            .ok()
            .and_then(|i| self.entries(kind).get(i).map(|e| e.key))
            .ok_or(ApiError::Invalid)
    }

    /// The first entry of one kind with this display name (exact, case-sensitive).
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null or empty name.
    pub fn item_by_name(
        &self,
        kind: AssetKind,
        name: Option<&str>,
    ) -> ApiResult<Option<DesignKey>> {
        let name = name_arg(name)?;
        Ok(self
            .entries(kind)
            .into_iter()
            .find(|e| e.asset.name == name)
            .map(|e| e.key))
    }

    /// The first entry of one kind with this asset id.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null or empty id.
    pub fn item_by_id(&self, kind: AssetKind, id: Option<&str>) -> ApiResult<Option<DesignKey>> {
        let id = name_arg(id)?;
        Ok(self
            .entries(kind)
            .into_iter()
            .find(|e| e.asset.id == id)
            .map(|e| e.key))
    }

    fn name_taken(&self, kind: AssetKind, name: &str) -> bool {
        self.entries(kind).iter().any(|e| e.asset.name == name)
    }

    /// Register a new asset under a new key as its own transaction.
    ///
    /// # Errors
    /// None in practice; the signature follows [`Self::transact`].
    pub fn add_entry(&mut self, asset: ApiAsset) -> ApiResult<DesignKey> {
        self.transact(|s| Ok(insert(s, asset)))
    }

    /// `addByCopy`: copy `source` into the design under `name`. The copy is a full clone
    /// (properties, connected textures, a material's appearance link); only the display name
    /// changes and the id stays the source's.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null source, a null or empty name, or a name already used
    /// by a design entry of the same kind (exact, case-sensitive); [`ApiError::Internal`] when
    /// the source is not of the collection's kind.
    pub fn add_by_copy(
        &mut self,
        kind: AssetKind,
        source: Option<&ApiAsset>,
        name: Option<&str>,
    ) -> ApiResult<DesignKey> {
        let source = source.ok_or(ApiError::Invalid)?;
        let name = name_arg(name)?;
        if self.name_taken(kind, name) {
            return Err(ApiError::Invalid);
        }
        if source.kind != kind {
            return Err(ApiError::Internal);
        }
        let mut copy = source.clone();
        copy.name = Wide::from(name);
        self.add_entry(copy)
    }

    /// `Appearances.add`: register a new appearance built by the caller from the starter.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null or empty name or one already used by a design
    /// appearance.
    pub fn add_new_appearance(
        &mut self,
        name: Option<&str>,
        build: impl FnOnce(&str) -> ApiResult<ApiAsset>,
    ) -> ApiResult<DesignKey> {
        let name = name_arg(name)?;
        if self.name_taken(AssetKind::Appearance, name) {
            return Err(ApiError::Invalid);
        }
        let asset = build(name)?;
        self.add_entry(asset)
    }

    /// The retired `copyTo` with a design target: the source itself is added, not renamed.
    /// Nothing is added when the same instance or an equal asset is already registered. The
    /// result is the first entry with the source's id.
    ///
    /// # Errors
    /// [`ApiError::Internal`] when no entry with the source's id results.
    pub fn copy_in(&mut self, source: &ApiAsset) -> ApiResult<DesignKey> {
        if find_registered(&self.state, source).is_none() {
            self.add_entry(source.clone())?;
        }
        self.item_by_id(source.kind, Some(&source.id))?
            .ok_or(ApiError::Internal)
    }

    /// The registered entry for `asset` when one exists: the same instance (same version
    /// GUID) or an equal asset.
    #[must_use]
    pub fn find_registered(&self, asset: &ApiAsset) -> Option<DesignKey> {
        find_registered(&self.state, asset)
    }

    /// Edit an entry: `change` works on a copy that then replaces the entry's asset, in one
    /// transaction.
    ///
    /// # Errors
    /// [`ApiError::Internal`] when the entry is gone; otherwise whatever `change` fails with.
    pub fn edit<T>(
        &mut self,
        key: DesignKey,
        change: impl FnOnce(&mut ApiAsset) -> ApiResult<T>,
    ) -> ApiResult<T> {
        self.transact(|s| {
            let entry = s
                .entries
                .iter_mut()
                .find(|e| e.key == key)
                .ok_or(ApiError::Internal)?;
            let mut copy = entry.asset.clone();
            let out = change(&mut copy)?;
            entry.asset = copy;
            Ok(out)
        })
    }

    /// Whether some entity uses the entry.
    #[must_use]
    pub fn is_used(&self, key: DesignKey) -> bool {
        self.state.bodies.iter().any(|b| {
            b.appearance == Some(key)
                || b.material == Some(key)
                || b.faces.iter().any(|(_, k)| *k == key)
        }) || self.state.occurrences.iter().any(|(_, k)| *k == key)
    }

    /// The entities an appearance is applied to: bodies in registration order, each followed
    /// by its faces carrying the appearance, then occurrences carrying it. Bodies being
    /// disposed of are left out; a body that only inherits the appearance is not listed.
    #[must_use]
    pub fn used_by(&self, key: DesignKey) -> Vec<Entity> {
        let mut out = Vec::new();
        for b in self.state.bodies.iter().filter(|b| !b.disposed) {
            if b.appearance == Some(key) {
                out.push(Entity::Body(b.id));
            }
            for (face, k) in &b.faces {
                if *k == key {
                    out.push(Entity::Face {
                        body: b.id,
                        face: *face,
                    });
                }
            }
        }
        for (path, k) in &self.state.occurrences {
            if *k == key {
                out.push(Entity::Occurrence(path.clone()));
            }
        }
        out
    }

    /// `deleteMe` of a design entry.
    ///
    /// # Errors
    /// [`ApiError::Internal`] when the entry is gone; [`ApiError::Invalid`] when it is used.
    pub fn delete(&mut self, key: DesignKey) -> ApiResult<()> {
        if self.entry(key).is_none() {
            return Err(ApiError::Internal);
        }
        if self.is_used(key) {
            return Err(ApiError::Invalid);
        }
        self.transact(|s| {
            s.entries.retain(|e| e.key != key);
            Ok(())
        })
    }

    /// Add a body (creation or load order) with the default mapping for its kind.
    pub fn add_body(&mut self, id: BodyId, kind: BodyKind) {
        self.state.bodies.push(BodyRecord {
            id,
            appearance: None,
            material: None,
            faces: Vec::new(),
            disposed: false,
            mapping: TextureMapping::new(kind),
        });
    }

    /// Mark a body as being disposed of.
    pub fn dispose_body(&mut self, id: BodyId) {
        if let Some(b) = self.state.bodies.iter_mut().find(|b| b.id == id) {
            b.disposed = true;
        }
    }

    /// A body's record.
    #[must_use]
    pub fn body(&self, id: BodyId) -> Option<&BodyRecord> {
        self.state.bodies.iter().find(|b| b.id == id)
    }

    /// Change a body's texture mapping as one transaction.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] when the body (and with it the mapping) is gone; otherwise
    /// whatever `change` fails with.
    pub fn edit_mapping<T>(
        &mut self,
        body: BodyId,
        change: impl FnOnce(&mut TextureMapping) -> ApiResult<T>,
    ) -> ApiResult<T> {
        self.transact(|s| {
            let b = s
                .bodies
                .iter_mut()
                .find(|b| b.id == body)
                .ok_or(ApiError::Invalid)?;
            change(&mut b.mapping)
        })
    }

    /// Assign an appearance to an entity (`None` clears the override and returns to
    /// inheritance). An asset that is not yet registered is registered first: the same
    /// instance or an equal asset is reused, otherwise a new entry is added.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a body that does not exist.
    pub fn assign_appearance(
        &mut self,
        entity: &Entity,
        asset: Option<&ApiAsset>,
    ) -> ApiResult<Option<DesignKey>> {
        self.transact(|s| {
            let key = asset.map(|a| find_registered(s, a).unwrap_or_else(|| insert(s, a.clone())));
            match entity {
                Entity::Body(id) => body_mut(s, *id)?.appearance = key,
                Entity::Face { body, face } => {
                    let b = body_mut(s, *body)?;
                    b.faces.retain(|(f, _)| f != face);
                    if let Some(k) = key {
                        b.faces.push((*face, k));
                    }
                }
                Entity::Occurrence(path) => {
                    s.occurrences.retain(|(p, _)| p != path);
                    if let Some(k) = key {
                        s.occurrences.push((path.clone(), k));
                    }
                }
            }
            Ok(key)
        })
    }

    /// Assign a physical material to a body, registering it as for appearances.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a body that does not exist.
    pub fn assign_material(
        &mut self,
        body: BodyId,
        asset: Option<&ApiAsset>,
    ) -> ApiResult<Option<DesignKey>> {
        self.transact(|s| {
            let key = asset.map(|a| find_registered(s, a).unwrap_or_else(|| insert(s, a.clone())));
            body_mut(s, body)?.material = key;
            Ok(key)
        })
    }
}

fn body_mut(s: &mut DesignState, id: BodyId) -> ApiResult<&mut BodyRecord> {
    s.bodies
        .iter_mut()
        .find(|b| b.id == id && !b.disposed)
        .ok_or(ApiError::Invalid)
}

fn insert(s: &mut DesignState, asset: ApiAsset) -> DesignKey {
    let key = s.next_key;
    s.next_key += 1;
    s.entries.push(DesignEntry { key, asset });
    key
}

fn find_registered(s: &DesignState, asset: &ApiAsset) -> Option<DesignKey> {
    let same_instance = s.entries.iter().find(|e| {
        e.asset.kind == asset.kind
            && !asset.version_guid.is_empty()
            && e.asset.version_guid == asset.version_guid
            && e.asset == *asset
    });
    same_instance
        .or_else(|| s.entries.iter().find(|e| e.asset.equivalent(asset)))
        .map(|e| e.key)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn app(id: &str, name: &str) -> ApiAsset {
        let mut a = ApiAsset::new(AssetKind::Appearance, "PrismOpaque", id, name);
        a.version_guid = format!("{id}-{name}");
        a
    }

    #[test]
    fn add_by_copy_rules() {
        let mut d = DesignMaterials::new();
        let src = app("Prism-1", "Paint");
        let ap = AssetKind::Appearance;
        assert_eq!(d.add_by_copy(ap, None, Some("x")), Err(ApiError::Invalid));
        assert_eq!(
            d.add_by_copy(ap, Some(&src), Some("")),
            Err(ApiError::Invalid)
        );
        assert_eq!(d.add_by_copy(ap, Some(&src), None), Err(ApiError::Invalid));
        let k = d.add_by_copy(ap, Some(&src), Some("Mine")).unwrap();
        assert_eq!(d.entry(k).unwrap().asset.id, "Prism-1");
        assert_eq!(
            d.add_by_copy(ap, Some(&src), Some("Mine")),
            Err(ApiError::Invalid)
        );
        assert!(d.add_by_copy(ap, Some(&src), Some("mine")).is_ok());
        assert_eq!(
            d.add_by_copy(AssetKind::Material, Some(&src), Some("M")),
            Err(ApiError::Internal)
        );
        assert_eq!(d.count(ap), 2);
        assert!(d.undo());
        assert_eq!(d.count(ap), 1);
        assert!(d.redo());
        assert_eq!(d.count(ap), 2);
    }

    #[test]
    fn registration_reuses_instances_and_equal_assets() {
        let mut d = DesignMaterials::new();
        d.add_body(1, BodyKind::BRep);
        d.add_body(2, BodyKind::BRep);
        let lib = app("Prism-9", "Lib");
        let k1 = d.assign_appearance(&Entity::Body(1), Some(&lib)).unwrap();
        let k2 = d.assign_appearance(&Entity::Body(2), Some(&lib)).unwrap();
        assert_eq!(k1, k2);
        assert_eq!(d.count(AssetKind::Appearance), 1);
        assert_eq!(d.used_by(k1.unwrap()), [Entity::Body(1), Entity::Body(2)]);
        // Renaming the entry makes the library asset no longer equal: a second entry.
        d.edit(k1.unwrap(), |a| {
            a.name = "Renamed".into();
            a.version_guid = "edited".into();
            Ok(())
        })
        .unwrap();
        let k3 = d.assign_appearance(&Entity::Body(1), Some(&lib)).unwrap();
        assert_ne!(k3, k1);
        assert_eq!(d.count(AssetKind::Appearance), 2);
    }

    #[test]
    fn used_by_order_and_delete() {
        let mut d = DesignMaterials::new();
        d.add_body(1, BodyKind::BRep);
        d.add_body(2, BodyKind::BRep);
        d.add_body(3, BodyKind::BRep);
        let a = app("P", "A");
        let k = d
            .assign_appearance(&Entity::Occurrence("o1".into()), Some(&a))
            .unwrap()
            .unwrap();
        d.assign_appearance(&Entity::Face { body: 2, face: 7 }, Some(&a))
            .unwrap();
        d.assign_appearance(&Entity::Body(1), Some(&a)).unwrap();
        d.assign_appearance(&Entity::Body(3), Some(&a)).unwrap();
        d.dispose_body(3);
        assert_eq!(
            d.used_by(k),
            [
                Entity::Body(1),
                Entity::Face { body: 2, face: 7 },
                Entity::Occurrence("o1".into())
            ]
        );
        assert_eq!(d.delete(k), Err(ApiError::Invalid));
        let unused = d
            .add_by_copy(AssetKind::Appearance, Some(&a), Some("Free"))
            .unwrap();
        assert!(d.used_by(unused).is_empty());
        assert_eq!(d.delete(unused), Ok(()));
        assert_eq!(d.delete(unused), Err(ApiError::Internal));
        // Clearing returns to inheritance.
        d.assign_appearance(&Entity::Body(1), None).unwrap();
        assert!(!d.used_by(k).contains(&Entity::Body(1)));
    }

    #[test]
    fn edit_failure_rolls_back() {
        let mut d = DesignMaterials::new();
        let k = d.add_entry(app("P", "A")).unwrap();
        let r: ApiResult<()> = d.edit(k, |a| {
            a.name = "B".into();
            Err(ApiError::Internal)
        });
        assert_eq!(r, Err(ApiError::Internal));
        assert_eq!(d.entry(k).unwrap().asset.name, "A");
    }

    #[test]
    fn copy_in_adds_the_instance_once() {
        let mut d = DesignMaterials::new();
        let a = app("P", "A");
        let k = d.copy_in(&a).unwrap();
        assert_eq!(d.copy_in(&a), Ok(k));
        assert_eq!(d.count(AssetKind::Appearance), 1);
    }
}
