//! The built-in theme tables of the top table (design-structure.md §17.6): appearance,
//! physical material, plastic rule and sheet-metal rule.
//!
//! A built-in table exists once its first column is added: it starts with one row,
//! `Theme 1`, and a theme column named after the table is appended to the top table with
//! every configuration pointing at that row. Appearance and material tables always hold
//! a root-component column first. Cells start with the entity's current value.

use super::api::{ConfigCellKey, ConfigColumnKey, ConfigTableKey};
use super::apply::ConfigOp;
use super::extra::asset_owner;
use super::table::{AssetTarget, Cell, TableKind, Target};
use crate::assets::AppearanceOwner;
use crate::components::ROOT;
use crate::design::Design;
use crate::document::random_guid;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::types::{BodyKey, ComponentKey, OccurrencePath};

/// What an appearance or material column is added for.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum AssetEntity {
    /// A component (an appearance column takes the root component as its root
    /// occurrence).
    Component(ComponentKey),
    /// An occurrence.
    Occurrence(OccurrencePath),
    /// A body.
    Body(BodyKey),
}

impl Design {
    fn builtin_kind(&self, k: &ConfigTableKey) -> DesignResult<TableKind> {
        let kind = self.config_table(k)?.kind;
        if !kind.is_builtin() {
            return Err(DesignError::bad_call("not a built-in theme table"));
        }
        Ok(kind)
    }

    /// Adds a column to a built-in table (making the table, and its root column when
    /// `root` is given and missing), or returns the existing column.
    fn add_builtin_column(
        &mut self,
        kind: TableKind,
        target: Target,
        root: Option<Target>,
    ) -> DesignResult<ConfigColumnKey> {
        let (id, _) = kind
            .builtin()
            .ok_or_else(|| DesignError::internal("not a built-in table"))?;
        if let Some(t) = self.configs().table(id)
            && let Some(c) = t.columns.iter().find(|c| c.target == target)
        {
            return Ok(ConfigColumnKey {
                design: self.state().uid,
                table: id.to_owned(),
                id: c.id.clone(),
            });
        }
        let mut ops = Vec::new();
        let exists = self.configs().table(id).is_some();
        if !exists {
            ops.push(Op::Config(ConfigOp::AddBuiltin {
                kind,
                row: random_guid(),
                column: random_guid(),
            }));
        }
        let has_root = |d: &Self, r: &Target| {
            d.configs()
                .table(id)
                .is_some_and(|t| t.columns.iter().any(|c| c.target == *r))
        };
        if let Some(r) = root
            && r != target
            && !has_root(self, &r)
        {
            ops.push(Op::Config(ConfigOp::AddColumn {
                table: id.to_owned(),
                id: random_guid(),
                target: r,
                snaps: Vec::new(),
                original: None,
            }));
        }
        let column = random_guid();
        ops.push(Op::Config(ConfigOp::AddColumn {
            table: id.to_owned(),
            id: column.clone(),
            target,
            snaps: Vec::new(),
            original: None,
        }));
        self.commit("configure", true, ops)?;
        Ok(ConfigColumnKey {
            design: self.state().uid,
            table: id.to_owned(),
            id: column,
        })
    }

    /// `ConfigurationAppearanceColumns.add(entity)`: the root component (as the root
    /// occurrence), an occurrence or a body.
    ///
    /// # Errors
    /// Code 3 without a top table, for a component other than the root, or an entity
    /// that no longer exists.
    pub fn add_config_appearance_column(
        &mut self,
        entity: &AssetEntity,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            if self.configs().top().is_none() {
                return Err(DesignError::bad_call(
                    "the design has no configuration table",
                ));
            }
            let target = match entity {
                AssetEntity::Component(c) => {
                    if self.component_index(*c)? != ROOT {
                        return Err(DesignError::bad_call(
                            "only the root component can be added",
                        ));
                    }
                    AssetTarget::Root
                }
                AssetEntity::Occurrence(p) => AssetTarget::Occurrence(self.path_indices(p)?),
                AssetEntity::Body(b) => {
                    self.appearance_owner_check(&AppearanceOwner::Body(b.source, b.ordinal))?;
                    if b.design != self.state().uid {
                        return Err(DesignError::bad_call("the body belongs to another design"));
                    }
                    AssetTarget::Body(b.source, b.ordinal)
                }
            };
            self.add_builtin_column(
                TableKind::Appearance,
                Target::Appearance(target),
                Some(Target::Appearance(AssetTarget::Root)),
            )
        })
    }

    /// `ConfigurationMaterialColumns.add(entity)`: the root component (an occurrence
    /// stands for its component, which must be the root) or a body.
    ///
    /// # Errors
    /// Code 3 without a top table, for a component other than the root, or an entity
    /// that no longer exists.
    pub fn add_config_material_column(
        &mut self,
        entity: &AssetEntity,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            if self.configs().top().is_none() {
                return Err(DesignError::bad_call(
                    "the design has no configuration table",
                ));
            }
            let target = match entity {
                AssetEntity::Component(c) => {
                    if self.component_index(*c)? != ROOT {
                        return Err(DesignError::bad_call(
                            "only the root component can be added",
                        ));
                    }
                    AssetTarget::Root
                }
                AssetEntity::Occurrence(p) => {
                    let path = self.path_indices(p)?;
                    let last = path[path.len() - 1];
                    if self.state().occurrences[&last].component != ROOT {
                        return Err(DesignError::bad_call(
                            "only the root component can be added",
                        ));
                    }
                    AssetTarget::Root
                }
                AssetEntity::Body(b) => {
                    if b.design != self.state().uid {
                        return Err(DesignError::bad_call("the body belongs to another design"));
                    }
                    self.appearance_owner_check(&AppearanceOwner::Body(b.source, b.ordinal))?;
                    AssetTarget::Body(b.source, b.ordinal)
                }
            };
            self.add_builtin_column(
                TableKind::Material,
                Target::Material(target),
                Some(Target::Material(AssetTarget::Root)),
            )
        })
    }

    /// `ConfigurationPlasticRuleColumns.add(component)` /
    /// `ConfigurationSheetMetalRuleColumns.add(component)`.
    ///
    /// # Errors
    /// Code 3 without a top table, for a stale component or one without such a rule.
    pub fn add_config_rule_column(
        &mut self,
        kind: TableKind,
        component: ComponentKey,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            if self.configs().top().is_none() {
                return Err(DesignError::bad_call(
                    "the design has no configuration table",
                ));
            }
            let c = self.component_index(component)?;
            let assets = &self.state().assets;
            let target = match kind {
                TableKind::PlasticRule if assets.plastic.contains_key(&c) => Target::PlasticRule(c),
                TableKind::SheetMetalRule if assets.sheet_metal.contains_key(&c) => {
                    Target::SheetMetalRule(c)
                }
                TableKind::PlasticRule | TableKind::SheetMetalRule => {
                    return Err(DesignError::bad_call("the component has no such rule"));
                }
                _ => return Err(DesignError::bad_call("not a rule table")),
            };
            self.add_builtin_column(kind, target, None)
        })
    }

    /// `clear()` of a built-in theme table: deletes its columns and its theme column.
    ///
    /// # Errors
    /// Code 2 for a table that holds nothing; code 3 for another kind of table.
    pub fn clear_builtin_table(&mut self, k: &ConfigTableKey) -> DesignResult<bool> {
        api(|| {
            let kind = self.builtin_kind(k)?;
            if self.configs().table(&k.id).is_none() {
                return Err(DesignError::internal("the table holds nothing"));
            }
            self.commit(
                "clear theme table",
                true,
                vec![Op::Config(ConfigOp::ClearBuiltin(kind))],
            )?;
            Ok(true)
        })
    }

    /// The entity of an appearance or material column (`entity`): the root component
    /// or a body; an occurrence column of the appearance table gives its occurrence.
    ///
    /// # Errors
    /// Code 3 for another kind of column; code 4 for a deleted column.
    pub fn config_column_asset_entity(&self, k: &ConfigColumnKey) -> DesignResult<AssetEntity> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            let a = match &t.columns[c].target {
                Target::Appearance(a) | Target::Material(a) => a.clone(),
                Target::PlasticRule(c) | Target::SheetMetalRule(c) => {
                    return Ok(AssetEntity::Component(self.component_key(*c)));
                }
                _ => return Err(DesignError::bad_call("not an asset column")),
            };
            Ok(match asset_owner(&a) {
                AppearanceOwner::Root => AssetEntity::Component(self.component_key(ROOT)),
                AppearanceOwner::Occurrence(path) => AssetEntity::Occurrence(OccurrencePath {
                    design: self.state().uid,
                    path,
                }),
                AppearanceOwner::Body(source, ordinal) => AssetEntity::Body(BodyKey {
                    design: self.state().uid,
                    source,
                    ordinal,
                }),
            })
        })
    }

    /// The value of an appearance, material, plastic-rule or sheet-metal-rule cell
    /// (`None`: an appearance inherited from the material).
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn config_cell_asset(&self, k: &ConfigCellKey) -> DesignResult<Option<String>> {
        api(|| {
            let (t, c) = self.config_column(&k.column)?;
            let p = t
                .row_pos(&k.row)
                .ok_or_else(|| DesignError::deleted("the row was deleted"))?;
            match &t.columns[c].cells[p] {
                Cell::Asset(v) => Ok(v.clone()),
                _ => Err(DesignError::bad_call("not an asset cell")),
            }
        })
    }

    /// Sets an appearance, material or rule cell. Only an appearance can be `None`
    /// (inherit from the material); a material is registered in the design.
    ///
    /// # Errors
    /// Code 3 for `None` or an empty name where not allowed, or another kind of cell;
    /// code 4 for a deleted row or column.
    pub fn set_config_cell_asset(
        &mut self,
        k: &ConfigCellKey,
        value: Option<&str>,
    ) -> DesignResult<bool> {
        api(|| {
            self.config_cell_asset(k)?;
            let (t, c) = self.config_column(&k.column)?;
            let appearance = matches!(t.columns[c].target, Target::Appearance(_));
            match value {
                None if !appearance => return Err(DesignError::bad_call("the value is not valid")),
                Some("") => return Err(DesignError::bad_call("the value is not valid")),
                _ => {}
            }
            self.set_config_cell(k, Cell::Asset(value.map(str::to_owned)))
        })
    }
}
