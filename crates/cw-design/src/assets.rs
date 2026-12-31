//! Physical materials, appearance overrides and the sheet-metal and plastic rules of
//! components (`Component.material`, `BRepBody.material`, `Occurrence.appearance`,
//! `BRepBody.appearance`, `Component.activeSheetMetalRule`), by name.
//!
//! A component's material defaults to `Steel`; a body without its own material uses its
//! component's. An appearance override that is absent means the appearance comes from the
//! physical material. Setting a material registers it in the design's material list. A
//! component has a sheet-metal or plastic rule only once one was assigned to it. These are
//! the values the configuration tables' appearance, material and rule columns drive.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::state::State;
use crate::types::{BodyKey, ComponentKey};

/// The physical material of a new component.
pub const DEFAULT_MATERIAL: &str = "Steel";

/// What an appearance override is held by.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum AppearanceOwner {
    /// The root component (its root occurrence).
    Root,
    /// An occurrence path from the root.
    Occurrence(Vec<u64>),
    /// A body by source entry and ordinal.
    Body(u64, u32),
}

/// A component owns one development of a live folded panel. These are stable
/// part coordinates, independent of the evaluated position in the solids list.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SheetPattern {
    pub(crate) serial: u64,
    pub(crate) source: u64,
    pub(crate) ordinal: u32,
    pub(crate) anchor: Option<usize>,
    /// The bend centre-line body's light bulb is off.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub(crate) centre_lines_hidden: bool,
    /// The bend extent-line body's light bulb is off.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub(crate) extent_lines_hidden: bool,
}

/// The assignments of a design.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct AssetStore {
    /// Materials set on components (others use [`DEFAULT_MATERIAL`]).
    pub component_material: BTreeMap<u64, String>,
    /// Materials set on bodies.
    pub body_material: BTreeMap<(u64, u32), String>,
    /// Appearance overrides.
    pub appearance: BTreeMap<AppearanceOwner, String>,
    /// The names bodies were given (others read as their default name).
    pub body_names: BTreeMap<(u64, u32), String>,
    /// Sheet-metal rules of components.
    pub sheet_metal: BTreeMap<u64, String>,
    pub sheet_rules: Option<String>,
    pub rule_ids: Vec<u64>,
    /// Plastic rules of components.
    pub plastic: BTreeMap<u64, String>,
    pub plastic_ids: Vec<u64>,
    pub plastic_rules: Option<String>,
    pub plastic_assignments: BTreeMap<u64, u64>,
    pub patterns: BTreeMap<u64, SheetPattern>,
    /// The materials registered in the design, in registration order.
    pub materials: Vec<String>,
}

/// The assignment operations of the history.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AssetOp {
    /// Sets a component's material.
    ComponentMaterial(u64, String),
    /// Sets (or clears) a body's own material.
    BodyMaterial(u64, u32, Option<String>),
    /// Sets (or clears) an appearance override.
    Appearance(AppearanceOwner, Option<String>),
    /// Names a body.
    BodyName(u64, u32, String),
    /// Sets a component's sheet-metal rule.
    SheetMetalRule(u64, String),
    /// Sets a component's plastic rule.
    PlasticRule(u64, String),
    /// Develop a sheet about a stationary face, or remove its pattern.
    FlatPattern(u64, Option<SheetPattern>),
    /// Rule definitions in creation order with their stable script handles.
    SheetRules {
        serials: Vec<u64>,
        record: String,
        renamed: Option<(String, String)>,
    },
    /// Stored plastic definitions and an optional change to a bound label.
    PlasticRules {
        serials: Vec<u64>,
        record: String,
        renamed: Option<(u64, String)>,
    },
    /// Link a specific document definition to an owner, even if names coincide.
    PlasticAssignment(u64, u64, String),
}

/// A body by source entry and ordinal.
type BodyId = (u64, u32);

impl AssetStore {
    /// Moves what is assigned to bodies over from their old keys to their new ones.
    pub(crate) fn rekey_bodies(&mut self, moved: &[(BodyId, BodyId)]) {
        for (old, new) in moved {
            if let Some(name) = self.body_names.remove(old) {
                self.body_names.insert(*new, name);
            }
            if let Some(material) = self.body_material.remove(old) {
                self.body_material.insert(*new, material);
            }
            if let Some(look) = self.appearance.remove(&AppearanceOwner::Body(old.0, old.1)) {
                self.appearance
                    .insert(AppearanceOwner::Body(new.0, new.1), look);
            }
        }
    }
}

impl State {
    fn register_material(&mut self, name: &str) {
        if !self.assets.materials.iter().any(|m| m == name) {
            self.assets.materials.push(name.to_owned());
        }
    }

    pub(crate) fn apply_asset(&mut self, op: &AssetOp) -> DesignResult<()> {
        match op {
            AssetOp::ComponentMaterial(c, m) => {
                if !self.components.contains_key(c) {
                    return Err(DesignError::internal("material of an unknown component"));
                }
                self.register_material(m);
                self.assets.component_material.insert(*c, m.clone());
            }
            AssetOp::BodyMaterial(s, o, m) => match m {
                Some(m) => {
                    self.register_material(m);
                    self.assets.body_material.insert((*s, *o), m.clone());
                }
                None => {
                    self.assets.body_material.remove(&(*s, *o));
                }
            },
            AssetOp::Appearance(owner, a) => match a {
                Some(a) => {
                    self.assets.appearance.insert(owner.clone(), a.clone());
                }
                None => {
                    self.assets.appearance.remove(owner);
                }
            },
            AssetOp::BodyName(source, ordinal, name) => {
                self.assets
                    .body_names
                    .insert((*source, *ordinal), name.clone());
            }
            AssetOp::SheetMetalRule(c, r) => {
                self.assets.sheet_metal.insert(*c, r.clone());
            }
            AssetOp::SheetRules {
                serials,
                record,
                renamed,
            } => {
                self.assets.sheet_rules = Some(record.clone());
                self.assets.rule_ids.clone_from(serials);
                if let Some((old, new)) = renamed {
                    for name in self.assets.sheet_metal.values_mut() {
                        if name == old {
                            name.clone_from(new);
                        }
                    }
                    use crate::geometry::FeatureGeometry;
                    for spec in self.feature_geometry.values_mut() {
                        if let FeatureGeometry::BaseFlange {
                            rule: Some(name), ..
                        }
                        | FeatureGeometry::ContourFlange {
                            rule: Some(name), ..
                        }
                        | FeatureGeometry::LoftedFlange {
                            rule: Some(name), ..
                        } = spec
                            && name == old
                        {
                            name.clone_from(new);
                        }
                    }
                }
            }
            AssetOp::FlatPattern(c, selection) => {
                if let Some(sheet) = selection {
                    self.assets.patterns.insert(*c, *sheet);
                } else {
                    self.assets.patterns.remove(c);
                }
            }
            AssetOp::PlasticRules {
                serials,
                record,
                renamed,
            } => {
                self.assets.plastic_rules = Some(record.clone());
                self.assets.plastic_ids.clone_from(serials);
                if let Some((serial, new)) = renamed {
                    for (&component, bound) in &self.assets.plastic_assignments {
                        if bound == serial {
                            self.assets.plastic.insert(component, new.clone());
                        }
                    }
                }
            }
            AssetOp::PlasticAssignment(c, id, name) => {
                self.assets.plastic_assignments.insert(*c, *id);
                self.assets.plastic.insert(*c, name.clone());
            }
            AssetOp::PlasticRule(c, r) => {
                self.assets.plastic_assignments.remove(c);
                self.assets.plastic.insert(*c, r.clone());
            }
        }
        Ok(())
    }

    /// A component's material.
    pub(crate) fn component_material(&self, c: u64) -> String {
        self.assets
            .component_material
            .get(&c)
            .cloned()
            .unwrap_or_else(|| DEFAULT_MATERIAL.to_owned())
    }

    /// A body's material: its own, or its component's.
    pub(crate) fn body_material(&self, source: u64, ordinal: u32) -> Option<String> {
        if let Some(m) = self.assets.body_material.get(&(source, ordinal)) {
            return Some(m.clone());
        }
        self.bodies()
            .into_iter()
            .find(|b| b.source == source && b.ordinal == ordinal)
            .map(|b| self.component_material(b.component))
    }
}

impl Design {
    fn body_live(&self, b: BodyKey) -> DesignResult<()> {
        if b.design != self.state().uid
            || !self
                .state()
                .bodies()
                .iter()
                .any(|x| x.source == b.source && x.ordinal == b.ordinal)
        {
            return Err(DesignError::bad_call("the body no longer exists"));
        }
        Ok(())
    }

    /// `Design.materials`: the materials registered in the design (the default material
    /// first).
    #[must_use]
    pub fn design_materials(&self) -> Vec<String> {
        let mut out = vec![DEFAULT_MATERIAL.to_owned()];
        for m in &self.state().assets.materials {
            if !out.contains(m) {
                out.push(m.clone());
            }
        }
        out
    }

    /// `Component.material`.
    ///
    /// # Errors
    /// Code 3 for a stale component.
    pub fn component_material(&self, component: ComponentKey) -> DesignResult<String> {
        api(|| {
            Ok(self
                .state()
                .component_material(self.component_index(component)?))
        })
    }

    /// `Component.material` setter.
    ///
    /// # Errors
    /// Code 3 for an empty name or a stale component.
    pub fn set_component_material(
        &mut self,
        component: ComponentKey,
        material: &str,
    ) -> DesignResult<bool> {
        api(|| {
            let c = self.component_index(component)?;
            if material.is_empty() {
                return Err(DesignError::bad_call("the material is not valid"));
            }
            if self.state().component_material(c) == material {
                return Ok(true);
            }
            self.commit(
                "material",
                true,
                vec![Op::Asset(AssetOp::ComponentMaterial(
                    c,
                    material.to_owned(),
                ))],
            )?;
            Ok(true)
        })
    }

    /// `BRepBody.material`.
    ///
    /// # Errors
    /// Code 3 for a body that no longer exists.
    pub fn body_material(&self, body: BodyKey) -> DesignResult<String> {
        api(|| {
            self.body_live(body)?;
            Ok(self
                .state()
                .body_material(body.source, body.ordinal)
                .unwrap_or_default())
        })
    }

    /// `BRepBody.material` setter.
    ///
    /// # Errors
    /// Code 3 for an empty name or a body that no longer exists.
    pub fn set_body_material(&mut self, body: BodyKey, material: &str) -> DesignResult<bool> {
        api(|| {
            self.body_live(body)?;
            if material.is_empty() {
                return Err(DesignError::bad_call("the material is not valid"));
            }
            if self
                .state()
                .assets
                .body_material
                .get(&(body.source, body.ordinal))
                .map(String::as_str)
                == Some(material)
            {
                return Ok(true);
            }
            self.commit(
                "material",
                true,
                vec![Op::Asset(AssetOp::BodyMaterial(
                    body.source,
                    body.ordinal,
                    Some(material.to_owned()),
                ))],
            )?;
            Ok(true)
        })
    }

    /// The appearance override of the root occurrence, an occurrence or a body
    /// (`Occurrence.appearance`, `BRepBody.appearance`); `None` when there is none.
    ///
    /// # Errors
    /// Code 3 for an owner that no longer exists.
    pub fn appearance(&self, owner: &AppearanceOwner) -> DesignResult<Option<String>> {
        api(|| {
            self.appearance_owner_check(owner)?;
            Ok(self.state().assets.appearance.get(owner).cloned())
        })
    }

    pub(crate) fn appearance_owner_check(&self, owner: &AppearanceOwner) -> DesignResult<()> {
        match owner {
            AppearanceOwner::Root => Ok(()),
            AppearanceOwner::Occurrence(p) => {
                if self.state().path_context(p).is_none() {
                    return Err(DesignError::bad_call("the occurrence no longer exists"));
                }
                Ok(())
            }
            AppearanceOwner::Body(s, o) => self.body_live(BodyKey {
                design: self.state().uid,
                source: *s,
                ordinal: *o,
            }),
        }
    }

    /// Sets or removes (with `None`) an appearance override.
    ///
    /// # Errors
    /// Code 3 for an empty name or an owner that no longer exists.
    pub fn set_appearance(
        &mut self,
        owner: &AppearanceOwner,
        appearance: Option<&str>,
    ) -> DesignResult<bool> {
        api(|| {
            self.appearance_owner_check(owner)?;
            if appearance == Some("") {
                return Err(DesignError::bad_call("the appearance is not valid"));
            }
            if self
                .state()
                .assets
                .appearance
                .get(owner)
                .map(String::as_str)
                == appearance
            {
                return Ok(true);
            }
            self.commit(
                "appearance",
                true,
                vec![Op::Asset(AssetOp::Appearance(
                    owner.clone(),
                    appearance.map(str::to_owned),
                ))],
            )?;
            Ok(true)
        })
    }

    /// `Component.activeSheetMetalRule` (`None` for a component that never had one).
    ///
    /// # Errors
    /// Code 3 for a stale component.
    pub fn component_sheet_metal_rule(
        &self,
        component: ComponentKey,
    ) -> DesignResult<Option<String>> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self.state().assets.sheet_metal.get(&c).cloned())
        })
    }

    /// `Component.activeSheetMetalRule` setter.
    ///
    /// # Errors
    /// Code 3 for an empty name or a stale component.
    pub fn set_component_sheet_metal_rule(
        &mut self,
        component: ComponentKey,
        rule: &str,
    ) -> DesignResult<bool> {
        api(|| {
            let c = self.component_index(component)?;
            if rule.is_empty() {
                return Err(DesignError::bad_call("the rule is not valid"));
            }
            self.commit("sheet metal rule", true, self.sheet_assignment(c, rule)?)?;
            Ok(true)
        })
    }

    /// A component's plastic rule (`None` for a component that never had one).
    ///
    /// # Errors
    /// Code 3 for a stale component.
    pub fn component_plastic_rule(&self, component: ComponentKey) -> DesignResult<Option<String>> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self.state().assets.plastic.get(&c).cloned())
        })
    }

    /// Assigns a component's plastic rule (the plastic-rule command's effect).
    ///
    /// # Errors
    /// Code 3 for an empty name or a stale component.
    pub fn set_component_plastic_rule(
        &mut self,
        component: ComponentKey,
        rule: &str,
    ) -> DesignResult<bool> {
        api(|| {
            let c = self.component_index(component)?;
            if rule.is_empty() {
                return Err(DesignError::bad_call("the rule is not valid"));
            }
            if self.state.assets.plastic_rules.is_some()
                && let Some((id, _)) = self.plastic_rules()?.find(rule)
            {
                self.assign_plastic_rule(component, id)?;
                return Ok(true);
            }
            self.commit(
                "plastic rule",
                true,
                vec![Op::Asset(AssetOp::PlasticRule(c, rule.to_owned()))],
            )?;
            Ok(true)
        })
    }
}
