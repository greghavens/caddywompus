//! Assembly variants (§11).
//!
//! Variant definitions belong to the schematic or to one module; the base variant is
//! implicit and never listed. A definition name is trimmed, not empty, not
//! `Base Variant`, and unique (case-insensitive) within its owner. The schematic has one
//! active variant (`None` = the base); module variants are never active — a module
//! instance chooses one of its module's variants instead.
//!
//! A part's settings for one variant ([`Variant`]) hold the populate flag and optional
//! value and technology overrides. References are by id, so renaming a definition
//! needs no propagation inside the schematic; deleting one removes the part settings
//! made for it, makes the base active if it was active, and sends module instances that
//! used it back to their module's base variant. The board's read-only copies are kept
//! in step by [`EcadDesign`](crate::document::EcadDesign).

use crate::error::EcadError;
use crate::ids::{ModuleId, PartId, VariantDefId, VariantId};
use crate::schematic::{Schematic, find, find_mut, keyed, no_object};

/// The name of the implicit base variant, refused as a definition name.
pub const BASE_VARIANT_NAME: &str = "Base Variant";

/// The technology text selecting the empty-named technology (two single quotes).
pub const EMPTY_TECHNOLOGY: &str = "''";

/// A variant definition.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct VariantDef {
    pub(crate) id: VariantDefId,
    pub(crate) owner: Option<ModuleId>,
    pub(crate) name: String,
}

impl VariantDef {
    /// The definition's id.
    #[must_use]
    pub fn id(&self) -> VariantDefId {
        self.id
    }

    /// The owning module (`None` = the schematic).
    #[must_use]
    pub fn owner(&self) -> Option<ModuleId> {
        self.owner
    }

    /// The name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
}

/// One part's settings for one variant definition.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Variant {
    pub(crate) id: VariantId,
    pub(crate) def: VariantDefId,
    pub(crate) populate: bool,
    pub(crate) value: String,
    pub(crate) technology: String,
}

impl Variant {
    /// The setting's id.
    #[must_use]
    pub fn id(&self) -> VariantId {
        self.id
    }

    /// `Variant.variantDef`.
    #[must_use]
    pub fn variant_def(&self) -> VariantDefId {
        self.def
    }

    /// Populated in this variant (false = do not populate).
    #[must_use]
    pub fn populate(&self) -> bool {
        self.populate
    }

    /// The value override; `""` = the part's own value.
    #[must_use]
    pub fn value(&self) -> &str {
        &self.value
    }

    /// The technology override; `""` = the part's own, `''` = the empty-named one.
    #[must_use]
    pub fn technology(&self) -> &str {
        &self.technology
    }
}

keyed!(VariantDef => VariantDefId, Variant => VariantId);

/// Trims and validates a definition name.
fn clean_name(name: &str) -> Result<String, EcadError> {
    let t = name.trim();
    if t.is_empty() {
        return Err(EcadError::caller("the variant name must not be empty"));
    }
    if t.eq_ignore_ascii_case(BASE_VARIANT_NAME) {
        return Err(EcadError::caller(format!(
            "{BASE_VARIANT_NAME:?} names the base variant"
        )));
    }
    Ok(t.to_owned())
}

impl Schematic {
    /// The variant definitions of `owner` in editor order (the base is not listed).
    #[must_use]
    pub fn variant_defs(&self, owner: Option<ModuleId>) -> Vec<&VariantDef> {
        self.variant_defs
            .iter()
            .filter(|d| d.owner == owner)
            .collect()
    }

    /// The definition with id `id`.
    #[must_use]
    pub fn variant_def(&self, id: VariantDefId) -> Option<&VariantDef> {
        find(&self.variant_defs, id)
    }

    /// `VariantDefs.itemByName` in `owner`'s scope (case-insensitive).
    #[must_use]
    pub fn variant_def_by_name(&self, owner: Option<ModuleId>, name: &str) -> Option<&VariantDef> {
        self.variant_defs
            .iter()
            .find(|d| d.owner == owner && d.name.eq_ignore_ascii_case(name.trim()))
    }

    /// The active schematic variant; `None` = the base.
    #[must_use]
    pub fn active_variant(&self) -> Option<VariantDefId> {
        self.active_variant
    }

    /// `VariantDef.active`: always false for module variants.
    #[must_use]
    pub fn variant_def_active(&self, id: VariantDefId) -> bool {
        self.active_variant == Some(id)
    }

    /// Makes a schematic variant (or the base, `None`) active.
    pub fn select_variant(&mut self, id: Option<VariantDefId>) -> Result<(), EcadError> {
        if let Some(d) = id {
            let def = self
                .variant_def(d)
                .ok_or_else(|| no_object("variant definition"))?;
            if def.owner.is_some() {
                return Err(EcadError::caller("module variants are never active"));
            }
        }
        self.active_variant = id;
        Ok(())
    }

    /// `VariantDefs.add(name)` in `owner`'s scope: appended last; every part stays
    /// populated with its own settings; the active variant does not change.
    pub fn add_variant_def(
        &mut self,
        owner: Option<ModuleId>,
        name: &str,
    ) -> Result<VariantDefId, EcadError> {
        if let Some(m) = owner
            && self.module(m).is_none()
        {
            return Err(no_object("module"));
        }
        let name = clean_name(name)?;
        if self.variant_def_by_name(owner, &name).is_some() {
            return Err(EcadError::caller(format!(
                "the variant {name:?} already exists"
            )));
        }
        let def = VariantDef {
            id: VariantDefId::fresh(),
            owner,
            name,
        };
        let id = def.id;
        self.variant_defs.push(def);
        Ok(id)
    }

    /// `VariantDef.name` (rw): the same rules as `add`; the active variant stays
    /// active and every reference follows.
    pub fn rename_variant_def(&mut self, id: VariantDefId, name: &str) -> Result<(), EcadError> {
        let owner = self
            .variant_def(id)
            .ok_or_else(|| no_object("variant definition"))?
            .owner;
        let name = clean_name(name)?;
        if self
            .variant_def_by_name(owner, &name)
            .is_some_and(|d| d.id != id)
        {
            return Err(EcadError::caller(format!(
                "the variant {name:?} already exists"
            )));
        }
        if let Some(d) = find_mut(&mut self.variant_defs, id) {
            d.name = name;
        }
        Ok(())
    }

    /// `VariantDef.deleteMe`: removes the part settings made for it; the base becomes
    /// active if it was active; module instances using it fall back to the module's
    /// base variant.
    pub fn delete_variant_def(&mut self, id: VariantDefId) -> Result<(), EcadError> {
        if self.variant_def(id).is_none() {
            return Err(no_object("variant definition"));
        }
        for part in &mut self.parts {
            part.variants.retain(|v| v.def != id);
        }
        if self.active_variant == Some(id) {
            self.active_variant = None;
        }
        for mi in &mut self.module_instances {
            if mi.module_variant == Some(id) {
                mi.module_variant = None;
            }
        }
        self.variant_defs.retain(|d| d.id != id);
        Ok(())
    }

    // ------------------------------------------------------- part settings --

    /// The setting with id `id` and the part holding it.
    #[must_use]
    pub fn part_variant(&self, id: VariantId) -> Option<(PartId, &Variant)> {
        self.parts
            .iter()
            .find_map(|p| p.variants.iter().find(|v| v.id == id).map(|v| (p.id, v)))
    }

    /// `Part.variants.itemByName`: the part's setting for the definition named `name`.
    #[must_use]
    pub fn part_variant_by_name(&self, part: PartId, name: &str) -> Option<&Variant> {
        let p = self.part(part)?;
        p.variants.iter().find(|v| {
            self.variant_def(v.def)
                .is_some_and(|d| d.name.eq_ignore_ascii_case(name.trim()))
        })
    }

    /// Resolves a technology override for `part`: `""` keeps the part's own, `''` is
    /// the empty-named technology, anything else must be a technology of the device
    /// (case-insensitive). Returns the stored text and the device value it brings.
    fn resolve_technology(
        &self,
        part: PartId,
        technology: &str,
    ) -> Result<(String, Option<String>), EcadError> {
        let p = self.part(part).ok_or_else(|| no_object("part"))?;
        if technology.is_empty() {
            return Ok((String::new(), None));
        }
        let wanted = if technology == EMPTY_TECHNOLOGY {
            ""
        } else {
            technology
        };
        let t = p
            .definition
            .technologies
            .iter()
            .find(|t| t.name.eq_ignore_ascii_case(wanted))
            .ok_or_else(|| {
                EcadError::caller(format!("the device has no technology {technology:?}"))
            })?;
        let stored = if t.name.is_empty() {
            EMPTY_TECHNOLOGY.to_owned()
        } else {
            crate::names::store_upper(&t.name)
        };
        Ok((stored, t.value.clone()))
    }

    /// `Part.variants.add(variantDef, populate, value, technology)`.
    ///
    /// The definition must belong to the scope holding the part; the part needs a
    /// package and no setting for that definition yet; a non-empty value needs a
    /// device set with a user value; the technology must exist. An empty value means
    /// the part's own value — or, with a technology that defines one, the device's
    /// value for that technology.
    pub fn add_part_variant(
        &mut self,
        part: PartId,
        def: VariantDefId,
        populate: bool,
        value: &str,
        technology: &str,
    ) -> Result<VariantId, EcadError> {
        let p = self.part(part).ok_or_else(|| no_object("part"))?;
        let d = self
            .variant_def(def)
            .ok_or_else(|| no_object("variant definition"))?;
        if self.part_scope(part) != Some(d.owner) {
            return Err(EcadError::caller(
                "the variant belongs to a different schematic or module than the part",
            ));
        }
        if p.definition.package.is_empty() {
            return Err(EcadError::caller(format!("part {} has no package", p.name)));
        }
        if p.variants.iter().any(|v| v.def == def) {
            return Err(EcadError::caller(format!(
                "part {} already has settings for variant {}",
                p.name, d.name
            )));
        }
        if !value.is_empty() && !p.definition.user_value {
            return Err(EcadError::caller(format!(
                "part {} has no user-definable value",
                p.name
            )));
        }
        let (technology, tech_value) = self.resolve_technology(part, technology)?;
        let value = if value.is_empty() {
            tech_value.unwrap_or_default()
        } else {
            value.to_owned()
        };
        let v = Variant {
            id: VariantId::fresh(),
            def,
            populate,
            value,
            technology,
        };
        let id = v.id;
        if let Some(p) = find_mut(&mut self.parts, part) {
            p.variants.push(v);
        }
        Ok(id)
    }

    fn variant_mut(&mut self, id: VariantId) -> Result<&mut Variant, EcadError> {
        self.parts
            .iter_mut()
            .find_map(|p| p.variants.iter_mut().find(|v| v.id == id))
            .ok_or_else(|| no_object("variant setting"))
    }

    /// `Variant.populate` (rw).
    pub fn set_part_variant_populate(
        &mut self,
        id: VariantId,
        populate: bool,
    ) -> Result<(), EcadError> {
        self.variant_mut(id)?.populate = populate;
        Ok(())
    }

    /// `Variant.value` (rw): `""` = the part's own; a non-empty value needs a user
    /// value.
    pub fn set_part_variant_value(&mut self, id: VariantId, value: &str) -> Result<(), EcadError> {
        let (part, _) = self
            .part_variant(id)
            .ok_or_else(|| no_object("variant setting"))?;
        let p = self.part(part).ok_or_else(|| no_object("part"))?;
        if !value.is_empty() && !p.definition.user_value {
            return Err(EcadError::caller(format!(
                "part {} has no user-definable value",
                p.name
            )));
        }
        self.variant_mut(id)?.value = value.to_owned();
        Ok(())
    }

    /// `Variant.technology` (rw): also sets the value to the device's value for that
    /// technology when the device defines one.
    pub fn set_part_variant_technology(
        &mut self,
        id: VariantId,
        technology: &str,
    ) -> Result<(), EcadError> {
        let (part, _) = self
            .part_variant(id)
            .ok_or_else(|| no_object("variant setting"))?;
        let (technology, tech_value) = self.resolve_technology(part, technology)?;
        let v = self.variant_mut(id)?;
        v.technology = technology;
        if let Some(value) = tech_value {
            v.value = value;
        }
        Ok(())
    }

    /// `Variant.deleteMe`: the part reverts to its own settings for that variant.
    pub fn delete_part_variant(&mut self, id: VariantId) -> Result<(), EcadError> {
        let (part, _) = self
            .part_variant(id)
            .ok_or_else(|| no_object("variant setting"))?;
        if let Some(p) = find_mut(&mut self.parts, part) {
            p.variants.retain(|v| v.id != id);
        }
        Ok(())
    }

    /// Whether `part` is populated in the active variant (the base populates every
    /// part).
    #[must_use]
    pub fn part_populated(&self, part: PartId) -> bool {
        let Some(active) = self.active_variant else {
            return true;
        };
        self.part(part)
            .and_then(|p| p.variants.iter().find(|v| v.def == active))
            .is_none_or(|v| v.populate)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schematic::fixtures::place;

    fn setup() -> (Schematic, PartId, PartId, PartId) {
        let mut sch = Schematic::new("v.sch");
        let s = sch.sheets()[0].id();
        let r = place(&mut sch, s, "R", 0, 0);
        let q = place(&mut sch, s, "QUAD", 0, 5_000_000);
        let x = place(&mut sch, s, "NOPKG", 0, 9_000_000);
        let r = sch.instance(r).unwrap().part();
        let q = sch.instance(q).unwrap().part();
        let x = sch.instance(x).unwrap().part();
        (sch, r, q, x)
    }

    #[test]
    fn definition_names() {
        let (mut sch, ..) = setup();
        let a = sch.add_variant_def(None, "  Lite  ").unwrap();
        assert_eq!(sch.variant_def(a).unwrap().name(), "Lite");
        assert!(sch.add_variant_def(None, "lite").is_err());
        assert!(sch.add_variant_def(None, "   ").is_err());
        assert!(sch.add_variant_def(None, "Base Variant").is_err());
        let b = sch.add_variant_def(None, "Full").unwrap();
        assert_eq!(
            sch.variant_defs(None)
                .iter()
                .map(|d| d.id())
                .collect::<Vec<_>>(),
            [a, b]
        );
        assert!(sch.rename_variant_def(b, "LITE").is_err());
        sch.rename_variant_def(b, "Pro").unwrap();
        assert_eq!(sch.variant_def_by_name(None, "pro").unwrap().id(), b);
    }

    #[test]
    fn active_variant_and_delete_fallback() {
        let (mut sch, r, ..) = setup();
        let a = sch.add_variant_def(None, "Lite").unwrap();
        assert_eq!(
            sch.active_variant(),
            None,
            "add does not change the active one"
        );
        sch.select_variant(Some(a)).unwrap();
        let v = sch.add_part_variant(r, a, false, "", "").unwrap();
        assert!(!sch.part_populated(r));
        sch.rename_variant_def(a, "Small").unwrap();
        assert!(sch.variant_def_active(a), "the active stays active");
        assert_eq!(sch.part_variant_by_name(r, "small").unwrap().id(), v);
        sch.delete_variant_def(a).unwrap();
        assert_eq!(sch.active_variant(), None);
        assert!(sch.part(r).unwrap().variants().is_empty());
        assert!(sch.part_populated(r));
    }

    #[test]
    fn part_settings_rules() {
        let (mut sch, r, q, x) = setup();
        let a = sch.add_variant_def(None, "A").unwrap();
        assert!(
            sch.add_part_variant(x, a, true, "", "").is_err(),
            "no package"
        );
        assert!(
            sch.add_part_variant(q, a, true, "74HC00", "").is_err(),
            "no user value"
        );
        assert!(
            sch.add_part_variant(q, a, true, "", "XX").is_err(),
            "unknown technology"
        );
        let v = sch.add_part_variant(q, a, true, "", "ls").unwrap();
        let (_, set) = sch.part_variant(v).unwrap();
        assert_eq!(set.technology(), "LS");
        assert_eq!(set.value(), "74LS00", "the technology's device value");
        assert!(
            sch.add_part_variant(q, a, false, "", "").is_err(),
            "already set"
        );
        sch.set_part_variant_technology(v, "''").unwrap();
        assert_eq!(sch.part_variant(v).unwrap().1.technology(), "''");
        let w = sch.add_part_variant(r, a, true, "1k", "").unwrap();
        sch.set_part_variant_value(w, "2k2").unwrap();
        assert!(sch.set_part_variant_value(v, "x").is_err());
        sch.set_part_variant_populate(w, false).unwrap();
        assert!(!sch.part_variant(w).unwrap().1.populate());
        sch.delete_part_variant(w).unwrap();
        assert!(sch.part_variant(w).is_none());
    }

    #[test]
    fn module_variants_are_scoped_and_never_active() {
        let (mut sch, r, ..) = setup();
        let m = sch.add_module("AMP", "", None, None).unwrap();
        let mv = sch.add_variant_def(Some(m), "Lite").unwrap();
        assert!(sch.add_variant_def(Some(m), "LITE").is_err());
        assert!(
            sch.add_variant_def(None, "Lite").is_ok(),
            "scopes are separate"
        );
        assert!(sch.select_variant(Some(mv)).is_err());
        assert!(
            sch.add_part_variant(r, mv, true, "", "").is_err(),
            "wrong owner"
        );
    }
}
