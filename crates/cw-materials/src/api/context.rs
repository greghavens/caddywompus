//! The Materials API entry point: libraries, favourites and the active design together, and
//! the members of `Material`, `Appearance` and their collections, with the rules that depend
//! on where an asset lives.
//!
//! | Place | Editable | Deletable | `addByCopy` target |
//! |---|---|---|---|
//! | A library (native or user) | no | no | no |
//! | Favourites | yes, written to the favourites file at once, not undoable | no | no |
//! | The design | yes, one undoable transaction per change | only when unused | yes |
//!
//! Wrappers are [`Handle`]s that are resolved again on every call: a library asset by
//! (library id, asset id), so it becomes invalid once its library is unloaded; a design
//! asset by its design key.

use std::collections::HashMap;

use super::appearance::{self, ImageSlot, TextureChange, TextureTemplates};
use super::asset::{ApiAsset, ApiProperty, AssetKind};
use super::builtin;
use super::design::{DesignKey, DesignMaterials, Entity};
use super::error::{ApiError, ApiResult};
use super::library::{LibraryContent, MaterialLibraries, collection};
use super::properties;
use super::starter::{self, SurfaceType};
use super::wide::Wide;

/// Where an asset wrapper points.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Handle {
    /// An asset of a library, the favourites library included.
    Library {
        /// Library id.
        library: String,
        /// Asset kind.
        kind: AssetKind,
        /// Asset id.
        id: String,
    },
    /// A design entry.
    Design {
        /// The entry's key.
        key: DesignKey,
    },
    /// The appearance linked from a material that has no equal design appearance.
    LinkedAppearance {
        /// The material.
        material: Box<Handle>,
    },
    /// The application's default appearance (a material without a linked appearance).
    DefaultAppearance,
}

/// The parent an asset reports.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Parent {
    /// A material library (also for favourites), by id.
    Library(String),
    /// The design document.
    Document,
}

/// A collection a member is called on.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Collection {
    /// A library's materials or appearances.
    Library(String),
    /// The favourites collections.
    Favorites,
    /// The design's own collections.
    Design,
}

/// The target of the retired `copyTo`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CopyTarget {
    /// A design.
    Design,
    /// The favourites collection of the matching kind.
    Favorites,
    /// Anything else.
    Other,
}

/// Writes the favourites library file.
pub trait FavoritesStore {
    /// Write the favourites library (creating the file when missing); false on failure.
    fn commit(&mut self, content: &LibraryContent) -> bool;
    /// A fresh id for a new favourites entry: an upper-case, hyphenated 8-4-4-4-12 GUID
    /// without braces.
    fn new_id(&mut self) -> String;
}

/// The Materials API state.
pub struct MaterialsApi {
    /// The open libraries.
    pub libraries: MaterialLibraries,
    /// The active design.
    pub design: DesignMaterials,
    /// The templates of new image textures.
    pub templates: TextureTemplates,
    /// The application's default appearance.
    pub default_appearance: Option<ApiAsset>,
    /// The assets of the appearance store the starters are chosen from.
    pub starter_store: Vec<ApiAsset>,
    starters: HashMap<SurfaceType, ApiAsset>,
    favorites: Box<dyn FavoritesStore>,
}

impl std::fmt::Debug for MaterialsApi {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MaterialsApi")
            .field("libraries", &self.libraries)
            .field("design", &self.design)
            .finish_non_exhaustive()
    }
}

fn non_empty(s: Option<&str>) -> ApiResult<&str> {
    s.filter(|v| !v.is_empty()).ok_or(ApiError::Invalid)
}

impl MaterialsApi {
    /// A new API state, with the built-in texture templates and starter appearances.
    #[must_use]
    pub fn new(
        libraries: MaterialLibraries,
        design: DesignMaterials,
        favorites: Box<dyn FavoritesStore>,
    ) -> Self {
        Self {
            libraries,
            design,
            templates: TextureTemplates {
                bitmap: Some(builtin::bitmap_template()),
                bump: Some(builtin::bump_template()),
            },
            default_appearance: None,
            starter_store: [
                SurfaceType::Opaque,
                SurfaceType::Metallic,
                SurfaceType::Transparent,
            ]
            .map(builtin::starter)
            .to_vec(),
            starters: HashMap::new(),
            favorites,
        }
    }

    /// The asset a handle points to, or `None` when the wrapper is no longer valid.
    #[must_use]
    pub fn resolve(&self, h: &Handle) -> Option<ApiAsset> {
        match h {
            Handle::Library { library, kind, id } => {
                collection::resolve(&self.libraries, library, *kind, id).cloned()
            }
            Handle::Design { key } => self.design.entry(*key).map(|e| e.asset.clone()),
            Handle::LinkedAppearance { material } => self.resolve(material)?.appearance.map(|a| *a),
            Handle::DefaultAppearance => self.default_appearance.clone(),
        }
    }

    /// `isValid`.
    #[must_use]
    pub fn is_valid(&self, h: &Handle) -> bool {
        self.resolve(h).is_some()
    }

    /// Whether the asset is read-only: library assets outside the favourites library are; an
    /// appearance reached through a material follows the material.
    #[must_use]
    pub fn is_read_only(&self, h: &Handle) -> bool {
        match h {
            Handle::Library { library, .. } => !self.libraries.is_writable(library),
            Handle::Design { .. } => false,
            Handle::LinkedAppearance { material } => self.is_read_only(material),
            Handle::DefaultAppearance => true,
        }
    }

    /// `parent`.
    #[must_use]
    pub fn parent(&self, h: &Handle) -> Parent {
        match h {
            Handle::Library { library, .. } => Parent::Library(library.clone()),
            Handle::Design { .. } | Handle::DefaultAppearance => Parent::Document,
            Handle::LinkedAppearance { material } => self.parent(material),
        }
    }

    /// Apply a change to the asset and commit it: one design transaction, or an immediate
    /// write of the favourites library (revision + 1).
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a read-only asset; [`ApiError::Internal`] when the asset is
    /// gone or the favourites file cannot be written; otherwise whatever `change` fails with.
    pub fn edit<T>(
        &mut self,
        h: &Handle,
        change: impl FnOnce(&mut ApiAsset) -> ApiResult<T>,
    ) -> ApiResult<T> {
        if self.is_read_only(h) {
            return Err(ApiError::Invalid);
        }
        match h {
            Handle::LinkedAppearance { material } => {
                let material = material.as_ref().clone();
                self.edit_stored(&material, |m| {
                    let app = m.appearance.as_deref_mut().ok_or(ApiError::Internal)?;
                    change(app)
                })
            }
            _ => self.edit_stored(h, change),
        }
    }

    /// Commit a change to an asset stored in the design or a library (not a linked one).
    fn edit_stored<T>(
        &mut self,
        h: &Handle,
        change: impl FnOnce(&mut ApiAsset) -> ApiResult<T>,
    ) -> ApiResult<T> {
        if self.is_read_only(h) {
            return Err(ApiError::Invalid);
        }
        match h {
            Handle::Design { key } => self.design.edit(*key, change),
            Handle::Library { library, kind, id } => {
                let lib = self.libraries.get_mut(library).ok_or(ApiError::Internal)?;
                let pos = lib
                    .content
                    .assets
                    .iter()
                    .position(|a| a.kind == *kind && a.id == *id)
                    .ok_or(ApiError::Internal)?;
                let mut copy = lib.content.assets[pos].clone();
                let out = change(&mut copy)?;
                copy.revision += 1;
                lib.content.assets[pos] = copy;
                let content = lib.content.clone();
                if self.favorites.commit(&content) {
                    Ok(out)
                } else {
                    Err(ApiError::Internal)
                }
            }
            Handle::LinkedAppearance { .. } | Handle::DefaultAppearance => Err(ApiError::Invalid),
        }
    }

    fn asset(&self, h: &Handle) -> ApiResult<ApiAsset> {
        self.resolve(h).ok_or(ApiError::Internal)
    }

    /// `name` getter.
    ///
    /// # Errors
    /// [`ApiError::Internal`] when the wrapper is no longer valid.
    pub fn name(&self, h: &Handle) -> ApiResult<Wide> {
        Ok(self.asset(h)?.name)
    }

    /// `name` setter: no duplicate check and no trimming.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null or empty name or a read-only asset.
    pub fn set_name(&mut self, h: &Handle, name: Option<&str>) -> ApiResult<()> {
        let name = Wide::from(non_empty(name)?);
        self.edit(h, |a| {
            a.name = name;
            Ok(())
        })
    }

    /// `description` getter ("" when none).
    ///
    /// # Errors
    /// [`ApiError::Internal`] when the wrapper is no longer valid.
    pub fn description(&self, h: &Handle) -> ApiResult<String> {
        Ok(self.asset(h)?.description)
    }

    /// `description` setter: empty text is accepted.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for null text or a read-only asset.
    pub fn set_description(&mut self, h: &Handle, text: Option<&str>) -> ApiResult<()> {
        let text = text.ok_or(ApiError::Invalid)?.to_string();
        self.edit(h, |a| {
            a.description = text;
            Ok(())
        })
    }

    /// `isUsed`: only design assets can be used.
    #[must_use]
    pub fn is_used(&self, h: &Handle) -> bool {
        match h {
            Handle::Design { key } => self.design.is_used(*key),
            _ => false,
        }
    }

    /// `usedBy`: never null; empty outside the design.
    #[must_use]
    pub fn used_by(&self, h: &Handle) -> Vec<Entity> {
        match h {
            Handle::Design { key } => self.design.used_by(*key),
            _ => Vec::new(),
        }
    }

    /// `deleteMe`: only unused design assets.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] outside the design or when used; [`ApiError::Internal`] when the
    /// entry is gone.
    pub fn delete(&mut self, h: &Handle) -> ApiResult<()> {
        match h {
            Handle::Design { key } => self.design.delete(*key),
            _ => Err(ApiError::Invalid),
        }
    }

    /// `Material.appearance`: the appearance linked from the material. In the design an
    /// equal design appearance is preferred; without a link the default appearance is used.
    ///
    /// # Errors
    /// [`ApiError::Internal`] when the material is gone or there is no appearance at all.
    pub fn material_appearance(&self, material: &Handle) -> ApiResult<Handle> {
        let m = self.asset(material)?;
        match m.appearance {
            Some(app) => {
                if matches!(material, Handle::Design { .. })
                    && let Some(key) = self.design.find_registered(&app)
                {
                    return Ok(Handle::Design { key });
                }
                Ok(Handle::LinkedAppearance {
                    material: Box::new(material.clone()),
                })
            }
            None if self.default_appearance.is_some() => Ok(Handle::DefaultAppearance),
            None => Err(ApiError::Internal),
        }
    }

    /// `addByCopy` on a collection.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null source, a null or empty name, a collection that is
    /// not the design's, or a name already used by a design asset of the kind;
    /// [`ApiError::Internal`] when the source cannot be resolved or is of another kind.
    pub fn add_by_copy(
        &mut self,
        target: &Collection,
        kind: AssetKind,
        source: Option<&Handle>,
        name: Option<&str>,
    ) -> ApiResult<Handle> {
        let source = source.ok_or(ApiError::Invalid)?;
        let name = non_empty(name)?;
        if *target != Collection::Design {
            return Err(ApiError::Invalid);
        }
        if self.design.item_by_name(kind, Some(name))?.is_some() {
            return Err(ApiError::Invalid);
        }
        let asset = self.asset(source)?;
        let key = self.design.add_by_copy(kind, Some(&asset), Some(name))?;
        Ok(Handle::Design { key })
    }

    /// `Appearances.add`: a new design appearance copied from the session's starter for the
    /// surface type (the surface value is never rejected).
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null or empty name, a collection that is not the
    /// design's, or a name already used by a design appearance; [`ApiError::Internal`] when
    /// no starter can be found.
    pub fn add_appearance(
        &mut self,
        target: &Collection,
        name: Option<&str>,
        surface: i64,
    ) -> ApiResult<Handle> {
        let name = non_empty(name)?;
        if *target != Collection::Design {
            return Err(ApiError::Invalid);
        }
        let surface = SurfaceType::from_api(surface);
        if !self.starters.contains_key(&surface) {
            let picked = starter::pick(&self.starter_store, surface)?.clone();
            self.starters.insert(surface, picked);
        }
        let start = self
            .starters
            .get(&surface)
            .cloned()
            .ok_or(ApiError::Internal)?;
        let key = self
            .design
            .add_new_appearance(Some(name), |n| Ok(starter::instantiate(&start, n)))?;
        Ok(Handle::Design { key })
    }

    fn favorites_items(&self, kind: AssetKind) -> ApiResult<Vec<&ApiAsset>> {
        if self.libraries.favorites_id.is_empty() {
            return Err(ApiError::Invalid);
        }
        Ok(self.libraries.assets(&self.libraries.favorites_id, kind))
    }

    /// Number of favourites of one kind (0 without a favourites library).
    #[must_use]
    pub fn favorites_count(&self, kind: AssetKind) -> usize {
        self.favorites_items(kind).map_or(0, |v| v.len())
    }

    fn favorite_handle(&self, kind: AssetKind, id: String) -> Handle {
        Handle::Library {
            library: self.libraries.favorites_id.clone(),
            kind,
            id,
        }
    }

    /// The `index`-th favourite.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a negative index or without a favourites library;
    /// [`ApiError::Internal`] for an index past the end.
    pub fn favorites_item(&self, kind: AssetKind, index: i64) -> ApiResult<Handle> {
        let items = self.favorites_items(kind)?;
        let i = usize::try_from(index).map_err(|_| ApiError::Invalid)?;
        let id = items
            .get(i)
            .map(|a| a.id.clone())
            .ok_or(ApiError::Internal)?;
        Ok(self.favorite_handle(kind, id))
    }

    /// The first favourite with this display name; a lookup that fails inside the library
    /// turns into [`ApiError::Internal`].
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null or empty name or without a favourites library;
    /// [`ApiError::Internal`] as described.
    pub fn favorites_item_by_name(
        &self,
        kind: AssetKind,
        name: Option<&str>,
    ) -> ApiResult<Option<Handle>> {
        let name = non_empty(name)?;
        self.favorites_items(kind)?;
        let fav = self.libraries.favorites_id.clone();
        let found = collection::item_by_name(&self.libraries, &fav, kind, Some(name))
            .map_err(|_| ApiError::Internal)?;
        Ok(found.map(|id| self.favorite_handle(kind, id)))
    }

    /// The first favourite with this id.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null or empty id or without a favourites library.
    pub fn favorites_item_by_id(
        &self,
        kind: AssetKind,
        id: Option<&str>,
    ) -> ApiResult<Option<Handle>> {
        let id = non_empty(id)?;
        self.favorites_items(kind)?;
        let fav = self.libraries.favorites_id.clone();
        let found = collection::item_by_id(&self.libraries, &fav, kind, Some(id))
            .map_err(|_| ApiError::Internal)?;
        Ok(found.map(|id| self.favorite_handle(kind, id)))
    }

    /// `FavoriteMaterials.add` / `FavoriteAppearances.add`: a deep copy of the source under
    /// a fresh id, name unchanged, written to the favourites file at once. Adding the same
    /// source twice gives two entries.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null source or one that is itself a favourites entry;
    /// [`ApiError::Internal`] when the source is not of the kind, there is no favourites
    /// library, or the file cannot be written.
    pub fn favorites_add(&mut self, kind: AssetKind, source: Option<&Handle>) -> ApiResult<Handle> {
        let source = source.ok_or(ApiError::Invalid)?;
        let asset = self
            .resolve(source)
            .filter(|a| a.kind == kind)
            .ok_or(ApiError::Internal)?;
        let fav = self.libraries.favorites_id.clone();
        if fav.is_empty() {
            return Err(ApiError::Internal);
        }
        let lib = self.libraries.get(&fav).ok_or(ApiError::Internal)?;
        if lib.content.assets.iter().any(|a| a.id == asset.id) {
            return Err(ApiError::Invalid);
        }
        let mut copy = asset;
        copy.id = self.favorites.new_id();
        copy.library_id.clone_from(&fav);
        let id = copy.id.clone();
        let lib = self.libraries.get_mut(&fav).ok_or(ApiError::Internal)?;
        lib.content.assets.push(copy);
        let content = lib.content.clone();
        if !self.favorites.commit(&content) {
            return Err(ApiError::Internal);
        }
        self.favorites_item_by_id(kind, Some(&id))?
            .ok_or(ApiError::Internal)
    }

    /// The retired `copyTo`.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null or unsupported target; otherwise as the design
    /// copy-in or [`Self::favorites_add`].
    pub fn copy_to(&mut self, source: &Handle, target: Option<&CopyTarget>) -> ApiResult<Handle> {
        match target.ok_or(ApiError::Invalid)? {
            CopyTarget::Design => {
                let asset = self.asset(source)?;
                let key = self.design.copy_in(&asset)?;
                Ok(Handle::Design { key })
            }
            CopyTarget::Favorites => {
                let kind = self.asset(source)?.kind;
                self.favorites_add(kind, Some(source))
            }
            CopyTarget::Other => Err(ApiError::Invalid),
        }
    }

    /// `Appearance.color` getter.
    ///
    /// # Errors
    /// [`ApiError::Internal`] when the wrapper is no longer valid.
    pub fn color(&self, h: &Handle) -> ApiResult<[u8; 4]> {
        Ok(appearance::color(&self.asset(h)?))
    }

    /// `Appearance.color` setter. Succeeds (and commits) even when the appearance has no
    /// main colour property.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null colour or a read-only appearance.
    pub fn set_color(&mut self, h: &Handle, rgba: Option<[u8; 4]>) -> ApiResult<()> {
        let rgba = rgba.ok_or(ApiError::Invalid)?;
        self.edit(h, |a| {
            appearance::set_color(a, rgba);
            Ok(())
        })
    }

    /// `Appearance.roughness` getter.
    ///
    /// # Errors
    /// [`ApiError::Internal`] when the wrapper is no longer valid.
    pub fn roughness(&self, h: &Handle) -> ApiResult<f64> {
        Ok(appearance::roughness(&self.asset(h)?))
    }

    /// `Appearance.roughness` setter: false without an error when there is no roughness
    /// property.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a read-only appearance.
    pub fn set_roughness(&mut self, h: &Handle, value: f64) -> ApiResult<bool> {
        if self.is_read_only(h) {
            return Err(ApiError::Invalid);
        }
        let asset = self.asset(h)?;
        if appearance::roughness_property_missing(&asset) {
            return Ok(false);
        }
        self.edit(h, |a| Ok(appearance::set_roughness(a, value)))
    }

    /// `hasTexture`.
    ///
    /// # Errors
    /// [`ApiError::Internal`] when the wrapper is no longer valid.
    pub fn has_texture(&self, h: &Handle) -> ApiResult<bool> {
        Ok(appearance::has_texture(&self.asset(h)?))
    }

    /// The texture getters.
    ///
    /// # Errors
    /// [`ApiError::Internal`] when the wrapper is no longer valid.
    pub fn texture(&self, h: &Handle, slot: ImageSlot) -> ApiResult<String> {
        Ok(appearance::texture_path(&self.asset(h)?, slot))
    }

    /// The texture setters. Connecting a roughness texture is followed by a second edit
    /// that sets the scalar roughness to 1.0.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null path or a read-only appearance;
    /// [`ApiError::Internal`] when the template is missing.
    pub fn set_texture(
        &mut self,
        h: &Handle,
        slot: ImageSlot,
        path: Option<&str>,
    ) -> ApiResult<bool> {
        let path = path.ok_or(ApiError::Invalid)?;
        if self.is_read_only(h) {
            return Err(ApiError::Invalid);
        }
        let mut probe = self.asset(h)?;
        let templates = self.templates.clone();
        if appearance::set_texture(&mut probe, slot, Some(path), &templates)?
            == TextureChange::NoSlot
        {
            return Ok(false);
        }
        let change = self.edit(h, |a| {
            appearance::set_texture(a, slot, Some(path), &templates)
        })?;
        if change == TextureChange::Connected && slot == ImageSlot::Roughness {
            return self.edit(h, |a| Ok(appearance::set_roughness(a, 1.0)));
        }
        Ok(true)
    }
}

impl MaterialsApi {
    /// The property list of an asset (`appearanceProperties`, `materialProperties`).
    ///
    /// # Errors
    /// [`ApiError::Internal`] when the wrapper is no longer valid.
    pub fn properties(&self, h: &Handle) -> ApiResult<Vec<properties::PropertyRef>> {
        Ok(properties::list(&self.asset(h)?))
    }

    /// One property of an asset.
    ///
    /// # Errors
    /// [`ApiError::Internal`] when the wrapper or the property is gone.
    pub fn property(&self, h: &Handle, r: properties::PropertyRef) -> ApiResult<ApiProperty> {
        properties::get(&self.asset(h)?, r)
            .cloned()
            .ok_or(ApiError::Internal)
    }

    /// Whether a property is read-only (its owner is, or it is declared so).
    ///
    /// # Errors
    /// [`ApiError::Internal`] when the wrapper or the property is gone.
    pub fn property_is_read_only(&self, h: &Handle, r: properties::PropertyRef) -> ApiResult<bool> {
        Ok(properties::is_read_only(
            &self.property(h, r)?,
            self.is_read_only(h),
        ))
    }

    /// Change one property through a typed setter of [`properties`] and commit it as one
    /// edit of the owning asset.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a read-only asset; [`ApiError::Internal`] when the property
    /// is gone; otherwise whatever `change` fails with.
    pub fn set_property<T>(
        &mut self,
        h: &Handle,
        r: properties::PropertyRef,
        change: impl FnOnce(&mut ApiProperty, bool) -> ApiResult<T>,
    ) -> ApiResult<T> {
        if self.is_read_only(h) {
            return Err(ApiError::Invalid);
        }
        self.edit(h, |a| {
            let p = properties::get_mut(a, r).ok_or(ApiError::Internal)?;
            change(p, false)
        })
    }

    /// `AppearanceTexture.changeTextureImage` for the texture connected to `slot` (the
    /// first connected texture, enabled or not). The image property is written and the
    /// appearance committed. The lock flags are cleared on a copy that is not committed: no
    /// effect in a design; in the favourites library the change lands with the next commit.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null path, a read-only appearance or slot, or a texture
    /// without an image property; [`ApiError::Internal`] when nothing is connected.
    pub fn change_texture_image(
        &mut self,
        h: &Handle,
        slot: &str,
        path: Option<&str>,
    ) -> ApiResult<()> {
        let path = path.ok_or(ApiError::Invalid)?;
        let asset = self.asset(h)?;
        let p = asset.property(slot).ok_or(ApiError::Internal)?;
        let read_only = self.is_read_only(h) || p.read_only;
        if read_only {
            return Err(ApiError::Invalid);
        }
        let mut probe = p
            .connection
            .as_ref()
            .and_then(|c| c.assets.first())
            .cloned()
            .ok_or(ApiError::Internal)?;
        appearance::change_texture_image(&mut probe, false, Some(path))?;
        let slot_id = slot.to_string();
        self.edit(h, |a| {
            let t = a
                .property_mut(&slot_id)
                .and_then(|p| p.connection.as_mut())
                .and_then(|c| c.assets.first_mut())
                .ok_or(ApiError::Internal)?;
            appearance::change_texture_image(t, false, Some(path))
        })?;
        if let Handle::Library { library, kind, id } = h
            && let Some(lib) = self.libraries.get_mut(library)
            && let Some(a) = lib
                .content
                .assets
                .iter_mut()
                .find(|a| a.kind == *kind && a.id == *id)
            && let Some(t) = a
                .property_mut(slot)
                .and_then(|p| p.connection.as_mut())
                .and_then(|c| c.assets.first_mut())
        {
            appearance::clear_locks(t);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::api::asset::{ApiProperty, PropKind, PropValue};
    use crate::api::library::ids;
    use crate::api::texmap::BodyKind;
    use std::cell::RefCell;
    use std::rc::Rc;

    #[derive(Default)]
    struct Store {
        commits: Rc<RefCell<usize>>,
        next: u32,
    }

    impl FavoritesStore for Store {
        fn commit(&mut self, _content: &LibraryContent) -> bool {
            *self.commits.borrow_mut() += 1;
            true
        }
        fn new_id(&mut self) -> String {
            self.next += 1;
            format!("0000000{}-0000-0000-0000-000000000000", self.next)
        }
    }

    fn opaque(id: &str, name: &str) -> ApiAsset {
        let mut a = ApiAsset::new(AssetKind::Appearance, "PrismOpaque", id, name);
        a.properties.push(
            ApiProperty::new(
                "opaque_albedo",
                PropKind::Color,
                PropValue::Colors(vec![[0.2176, 0.2176, 0.2176, 1.0]]),
            )
            .connectable(),
        );
        a.properties.push(
            ApiProperty::new(
                "surface_roughness",
                PropKind::Float,
                PropValue::Floats(vec![0.1225]),
            )
            .connectable(),
        );
        a.properties.push(ApiProperty::new(
            "opaque_emission",
            PropKind::Boolean,
            PropValue::Bool(false),
        ));
        a.properties.push(ApiProperty::new(
            "opaque_translucency",
            PropKind::Boolean,
            PropValue::Bool(false),
        ));
        a.properties.push(ApiProperty::new(
            "surface_anisotropy",
            PropKind::Float,
            PropValue::Floats(vec![0.0]),
        ));
        a
    }

    fn api() -> (MaterialsApi, Rc<RefCell<usize>>) {
        let mut libs = MaterialLibraries::new();
        libs.add_favorites(
            LibraryContent {
                id: "FAV".into(),
                display_name: "Favorites".into(),
                assets: vec![],
            },
            None,
        );
        let mut mat = ApiAsset::new(AssetKind::Material, "PhysMat", "PrismMaterial-018", "Steel");
        mat.appearance = Some(Box::new(opaque("Prism-1", "Steel look")));
        libs.add_native(
            LibraryContent {
                id: ids::APPEARANCE.into(),
                display_name: "Appearances".into(),
                assets: vec![opaque("Prism-1169", "Paint grey"), mat],
            },
            None,
            false,
        );
        let store = Store::default();
        let commits = store.commits.clone();
        let mut api = MaterialsApi::new(libs, DesignMaterials::new(), Box::new(store));
        api.starter_store[0] = opaque("Prism-1169", "Paint grey");
        (api, commits)
    }

    fn lib(kind: AssetKind, id: &str) -> Handle {
        Handle::Library {
            library: ids::APPEARANCE.into(),
            kind,
            id: id.into(),
        }
    }

    #[test]
    fn library_assets_are_read_only() {
        let (mut api, _) = api();
        let h = lib(AssetKind::Appearance, "Prism-1169");
        assert_eq!(api.parent(&h), Parent::Library(ids::APPEARANCE.into()));
        assert_eq!(api.set_name(&h, Some("x")), Err(ApiError::Invalid));
        assert_eq!(
            api.set_color(&h, Some([1, 2, 3, 255])),
            Err(ApiError::Invalid)
        );
        assert_eq!(api.set_roughness(&h, 0.5), Err(ApiError::Invalid));
        assert_eq!(
            api.set_texture(&h, ImageSlot::Color, Some("a")),
            Err(ApiError::Invalid)
        );
        assert_eq!(api.delete(&h), Err(ApiError::Invalid));
        assert!(!api.is_used(&h));
        assert!(api.used_by(&h).is_empty());
    }

    #[test]
    fn add_and_copy_into_the_design() {
        let (mut api, _) = api();
        let src = lib(AssetKind::Appearance, "Prism-1169");
        let ap = AssetKind::Appearance;
        assert_eq!(
            api.add_by_copy(&Collection::Design, ap, None, Some("a")),
            Err(ApiError::Invalid)
        );
        assert_eq!(
            api.add_by_copy(&Collection::Design, ap, Some(&src), Some("")),
            Err(ApiError::Invalid)
        );
        assert_eq!(
            api.add_by_copy(
                &Collection::Library(ids::APPEARANCE.into()),
                ap,
                Some(&src),
                Some("a")
            ),
            Err(ApiError::Invalid)
        );
        let copy = api
            .add_by_copy(&Collection::Design, ap, Some(&src), Some("Mine"))
            .unwrap();
        assert_eq!(api.parent(&copy), Parent::Document);
        assert_eq!(api.resolve(&copy).unwrap().id, "Prism-1169");
        let made = api
            .add_appearance(&Collection::Design, Some("New"), 99)
            .unwrap();
        // The built-in starters back the other surface types.
        let metal = api
            .add_appearance(&Collection::Design, Some("Metal"), 1)
            .unwrap();
        assert_eq!(api.color(&metal), Ok([232, 233, 235, 255]));
        assert_eq!(api.resolve(&metal).unwrap().id, "Prism-1171");
        assert_eq!(api.color(&made), Ok([55, 55, 55, 255]));
        assert_eq!(api.roughness(&made), Ok(0.1225));
        assert_eq!(
            api.add_appearance(&Collection::Design, Some("New"), 0),
            Err(ApiError::Invalid)
        );
        assert_eq!(
            api.add_appearance(&Collection::Favorites, Some("Z"), 0),
            Err(ApiError::Invalid)
        );
        assert!(
            api.add_appearance(&Collection::Design, Some("new"), 0)
                .is_ok()
        );
        // Edits are undoable.
        api.set_name(&made, Some("Renamed")).unwrap();
        assert!(api.design.undo());
        assert_eq!(api.name(&made), Ok("New".into()));
    }

    #[test]
    fn texture_and_roughness_members() {
        let (mut api, _) = api();
        let src = lib(AssetKind::Appearance, "Prism-1169");
        let h = api
            .add_by_copy(
                &Collection::Design,
                AssetKind::Appearance,
                Some(&src),
                Some("T"),
            )
            .unwrap();
        assert_eq!(
            api.set_texture(&h, ImageSlot::Roughness, Some("r.png")),
            Ok(true)
        );
        assert_eq!(api.roughness(&h), Ok(1.0));
        assert_eq!(api.texture(&h, ImageSlot::Roughness), Ok("r.png".into()));
        assert_eq!(api.set_roughness(&h, 0.7), Ok(true));
        assert_eq!(api.texture(&h, ImageSlot::Roughness), Ok("r.png".into()));
        assert_eq!(
            api.set_texture(&h, ImageSlot::Normal, Some("n.png")),
            Ok(false)
        );
        assert_eq!(
            api.set_texture(&h, ImageSlot::Roughness, Some("")),
            Ok(true)
        );
        assert_eq!(api.texture(&h, ImageSlot::Roughness), Ok(String::new()));
        assert_eq!(api.roughness(&h), Ok(0.7));
        let mut generic = ApiAsset::new(AssetKind::Appearance, "Generic", "G", "G");
        generic.version_guid = "g".into();
        let g = Handle::Design {
            key: api.design.add_entry(generic).unwrap(),
        };
        assert_eq!(api.set_roughness(&g, 0.2), Ok(false));
        assert_eq!(api.set_color(&g, Some([1, 1, 1, 1])), Ok(()));
        assert_eq!(api.color(&g), Ok([0, 0, 0, 255]));
    }

    #[test]
    fn property_edits_and_texture_image() {
        let (mut api, _) = api();
        let made = api
            .add_appearance(&Collection::Design, Some("P"), 0)
            .unwrap();
        let r = properties::item_by_id(&api.resolve(&made).unwrap(), Some("surface_roughness"))
            .unwrap()
            .unwrap();
        api.set_property(&made, r, |p, ro| properties::set_float(p, ro, 0.5))
            .unwrap();
        assert_eq!(api.property(&made, r).unwrap().float(), Some(0.5));
        assert!(api.design.undo());
        assert_eq!(api.property(&made, r).unwrap().float(), Some(0.1225));
        let lib_h = lib(AssetKind::Appearance, "Prism-1169");
        let lr = properties::item_by_id(&api.resolve(&lib_h).unwrap(), Some("opaque_albedo"))
            .unwrap()
            .unwrap();
        assert!(api.property_is_read_only(&lib_h, lr).unwrap());
        assert_eq!(
            api.set_property(&lib_h, lr, |p, ro| properties::set_color(
                p,
                ro,
                Some([1, 1, 1, 1])
            )),
            Err(ApiError::Invalid)
        );
        assert_eq!(
            api.change_texture_image(&made, "opaque_albedo", Some("x.png")),
            Err(ApiError::Internal)
        );
        api.set_texture(&made, ImageSlot::Color, Some("a.png"))
            .unwrap();
        assert_eq!(
            api.change_texture_image(&made, "opaque_albedo", None),
            Err(ApiError::Invalid)
        );
        api.change_texture_image(&made, "opaque_albedo", Some("b.png"))
            .unwrap();
        assert_eq!(api.texture(&made, ImageSlot::Color), Ok("b.png".into()));
    }

    #[test]
    fn favourites() {
        let (mut api, commits) = api();
        let src = lib(AssetKind::Appearance, "Prism-1169");
        let ap = AssetKind::Appearance;
        assert_eq!(api.favorites_add(ap, None), Err(ApiError::Invalid));
        assert_eq!(
            api.favorites_add(AssetKind::Material, Some(&src)),
            Err(ApiError::Internal)
        );
        let f1 = api.favorites_add(ap, Some(&src)).unwrap();
        let f2 = api.favorites_add(ap, Some(&src)).unwrap();
        assert_ne!(f1, f2);
        assert_eq!(*commits.borrow(), 2);
        assert_eq!(api.favorites_add(ap, Some(&f1)), Err(ApiError::Invalid));
        assert_eq!(api.parent(&f1), Parent::Library("FAV".into()));
        // Favourites are editable, written at once, and revision goes up.
        let before = api.resolve(&f1).unwrap().revision;
        api.set_name(&f1, Some("Fav")).unwrap();
        assert_eq!(*commits.borrow(), 3);
        assert_eq!(api.resolve(&f1).unwrap().revision, before + 1);
        assert!(!api.design.undo());
        assert_eq!(api.delete(&f1), Err(ApiError::Invalid));
        assert_eq!(api.favorites_count(ap), 2);
        assert_eq!(api.favorites_item(ap, -1), Err(ApiError::Invalid));
        assert_eq!(api.favorites_item(ap, 2), Err(ApiError::Internal));
        assert_eq!(
            api.favorites_item_by_name(ap, Some("missing")),
            Err(ApiError::Internal)
        );
        assert_eq!(
            api.favorites_item_by_name(ap, Some("")),
            Err(ApiError::Invalid)
        );
        assert_eq!(api.favorites_item_by_name(ap, Some("Fav")), Ok(Some(f1)));
        assert_eq!(
            api.favorites_item_by_id(AssetKind::Material, Some("x")),
            Ok(None)
        );
    }

    #[test]
    fn material_appearance_prefers_an_equal_design_appearance() {
        let (mut api, _) = api();
        let lm = lib(AssetKind::Material, "PrismMaterial-018");
        let m = api
            .add_by_copy(
                &Collection::Design,
                AssetKind::Material,
                Some(&lm),
                Some("Copy"),
            )
            .unwrap();
        assert_eq!(api.design.count(AssetKind::Appearance), 0);
        let linked = api.material_appearance(&m).unwrap();
        assert!(matches!(linked, Handle::LinkedAppearance { .. }));
        assert_eq!(api.name(&linked), Ok("Steel look".into()));
        api.set_roughness(&linked, 0.3).unwrap();
        assert_eq!(api.roughness(&linked), Ok(0.3));
        // Register an equal appearance: it is preferred.
        let app = api.resolve(&linked).unwrap();
        let key = api.design.add_entry(app).unwrap();
        assert_eq!(api.material_appearance(&m), Ok(Handle::Design { key }));
        // From a library material the linked appearance is read-only.
        let la = api.material_appearance(&lm).unwrap();
        assert_eq!(api.set_roughness(&la, 0.1), Err(ApiError::Invalid));
    }

    #[test]
    fn delete_and_copy_to() {
        let (mut api, _) = api();
        api.design.add_body(1, BodyKind::BRep);
        let src = lib(AssetKind::Appearance, "Prism-1169");
        let d = api.copy_to(&src, Some(&CopyTarget::Design)).unwrap();
        assert_eq!(api.copy_to(&src, Some(&CopyTarget::Design)), Ok(d.clone()));
        assert_eq!(api.copy_to(&src, None), Err(ApiError::Invalid));
        assert_eq!(
            api.copy_to(&src, Some(&CopyTarget::Other)),
            Err(ApiError::Invalid)
        );
        let asset = api.resolve(&d).unwrap();
        api.design
            .assign_appearance(&Entity::Body(1), Some(&asset))
            .unwrap();
        assert!(api.is_used(&d));
        assert_eq!(api.used_by(&d), [Entity::Body(1)]);
        assert_eq!(api.delete(&d), Err(ApiError::Invalid));
        api.design
            .assign_appearance(&Entity::Body(1), None)
            .unwrap();
        assert_eq!(api.delete(&d), Ok(()));
        assert!(!api.is_valid(&d));
    }
}
