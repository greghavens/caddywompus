//! Joint snaps of a joint snap column (design-structure.md §17.7).
//!
//! A snap column holds the snaps of one joint side; it starts with one snap holding the
//! joint's geometry on that side when the column was made, whose stored name is empty (it
//! reads as `<joint name> Snap <side>`). Every row's cell names a snap, and activating a
//! row puts its snap on the joint. Adding, renaming and re-pointing snaps edit the joint
//! itself, so they need the timeline rolled back before the joint and the active row
//! using the snap the joint currently has.

use serde::{Deserialize, Serialize};

use super::api::ConfigColumnKey;
use super::apply::ConfigOp;
use super::table::{Cell, FeatureAspect, NEW_SNAP_NAME, Snap, Target, suffixed};
use crate::assemblies::geometry::JointGeometry;
use crate::assemblies::record::{AssemblyOp, RedefineJoint};
use crate::assemblies::store::SideSpec;
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::state::State;

/// A joint snap.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct JointSnapKey {
    pub(crate) column: ConfigColumnKey,
    pub(crate) id: String,
}

/// The snap operations of the history.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum SnapOp {
    /// Inserts a snap at a position of a column's list.
    Add {
        /// The column.
        column: String,
        /// The position.
        at: usize,
        /// The snap.
        snap: Snap,
    },
    /// Renames a snap.
    Rename {
        /// The column.
        column: String,
        /// The snap.
        id: String,
        /// The name.
        name: String,
    },
    /// Replaces a snap's joint side.
    SetSide {
        /// The column.
        column: String,
        /// The snap.
        id: String,
        /// The side.
        side: SideSpec,
    },
    /// Deletes a snap.
    Delete {
        /// The column.
        column: String,
        /// The snap.
        id: String,
    },
}

impl State {
    pub(crate) fn apply_snap(&mut self, op: &SnapOp) -> DesignResult<()> {
        let missing = || DesignError::internal("the snap does not exist");
        let column = match op {
            SnapOp::Add { column, .. }
            | SnapOp::Rename { column, .. }
            | SnapOp::SetSide { column, .. }
            | SnapOp::Delete { column, .. } => column,
        };
        let (t, c) = self.configs.find_column(column).ok_or_else(missing)?;
        let snaps = &mut self.configs.tables[t].columns[c].snaps;
        match op {
            SnapOp::Add { at, snap, .. } => snaps.insert((*at).min(snaps.len()), snap.clone()),
            SnapOp::Rename { id, name, .. } => {
                snaps
                    .iter_mut()
                    .find(|s| s.id == *id)
                    .ok_or_else(missing)?
                    .name = name.clone();
            }
            SnapOp::SetSide { id, side, .. } => {
                snaps
                    .iter_mut()
                    .find(|s| s.id == *id)
                    .ok_or_else(missing)?
                    .side = side.clone();
            }
            SnapOp::Delete { id, .. } => {
                let p = snaps.iter().position(|s| s.id == *id).ok_or_else(missing)?;
                snaps.remove(p);
            }
        }
        Ok(())
    }
}

impl Design {
    fn snap_column(&self, k: &ConfigColumnKey) -> DesignResult<(u64, FeatureAspect, Vec<Snap>)> {
        let (t, c) = self.config_column(k)?;
        let col = &t.columns[c];
        match col.target {
            Target::Aspect(j, a) if a.is_snap() => Ok((j, a, col.snaps.clone())),
            _ => Err(DesignError::bad_call("not a joint snap column")),
        }
    }

    fn snap_key(&self, column: &ConfigColumnKey, id: &str) -> JointSnapKey {
        JointSnapKey {
            column: column.clone(),
            id: id.to_owned(),
        }
    }

    fn snap_record(&self, k: &JointSnapKey) -> DesignResult<(u64, FeatureAspect, Snap)> {
        let (j, a, snaps) = self.snap_column(&k.column)?;
        let s = snaps
            .into_iter()
            .find(|s| s.id == k.id)
            .ok_or_else(|| DesignError::deleted("the snap was deleted"))?;
        Ok((j, a, s))
    }

    /// The name a snap shows: its own, or `<joint name> Snap <side>` when it has none.
    fn snap_name(&self, joint: u64, aspect: FeatureAspect, s: &Snap) -> String {
        if !s.name.is_empty() {
            return s.name.clone();
        }
        let joint_name = self
            .state()
            .assemblies
            .joints
            .get(&joint)
            .map(|r| r.name.clone())
            .unwrap_or_default();
        format!("{joint_name} {}", aspect.display_name())
    }

    /// The snap the joint uses on the column's side now.
    fn current_snap(&self, joint: u64, aspect: FeatureAspect, snaps: &[Snap]) -> Option<String> {
        let r = self.state().assemblies.joints.get(&joint)?;
        let side = if aspect == FeatureAspect::JointSnapOne {
            r.one.as_ref()
        } else {
            r.two.as_ref()
        }?;
        snaps.iter().find(|s| s.side == *side).map(|s| s.id.clone())
    }

    /// The edit gate of snap edits: the joint is rolled back and not suppressed, and the
    /// active row uses the snap the joint has now. Returns that snap's id.
    fn snap_gate(&self, k: &ConfigColumnKey) -> DesignResult<String> {
        let (j, a, snaps) = self.snap_column(k)?;
        self.edit_gate(self.state().entry_key(j))
            .map_err(|e| DesignError::bad_call(e.message()))?;
        let current = self
            .current_snap(j, a, &snaps)
            .ok_or_else(|| DesignError::bad_call("the joint does not use a snap of the column"))?;
        let (t, c) = self.config_column(k)?;
        let active = self
            .configs()
            .effective(
                self.configs()
                    .tables
                    .iter()
                    .position(|x| x.id == t.id)
                    .unwrap_or(0),
                c,
                &self.configs().active,
            )
            .cloned();
        if active != Some(Cell::Snap(current.clone())) {
            return Err(DesignError::bad_call(
                "the active configuration does not use the joint's snap",
            ));
        }
        Ok(current)
    }

    /// `ConfigurationJointSnapColumn.snaps` (`ConfigurationJointSnaps.item` / `count`).
    ///
    /// # Errors
    /// Code 3 for another kind of column; code 4 for a deleted column.
    pub fn config_snaps(&self, k: &ConfigColumnKey) -> DesignResult<Vec<JointSnapKey>> {
        api(|| {
            let (_, _, snaps) = self.snap_column(k)?;
            Ok(snaps.iter().map(|s| self.snap_key(k, &s.id)).collect())
        })
    }

    /// `ConfigurationJointSnaps.itemByName`.
    ///
    /// # Errors
    /// Code 2 for an empty name; code 3 for another kind of column; code 4 for a
    /// deleted column.
    pub fn config_snap_by_name(
        &self,
        k: &ConfigColumnKey,
        name: &str,
    ) -> DesignResult<Option<JointSnapKey>> {
        api(|| {
            if name.is_empty() {
                return Err(DesignError::internal("the name is empty"));
            }
            let (j, a, snaps) = self.snap_column(k)?;
            Ok(snaps
                .iter()
                .find(|s| self.snap_name(j, a, s) == name)
                .map(|s| self.snap_key(k, &s.id)))
        })
    }

    /// `ConfigurationJointSnaps.itemById`.
    ///
    /// # Errors
    /// Code 2 for an empty id; code 3 for another kind of column; code 4 for a deleted
    /// column.
    pub fn config_snap_by_id(
        &self,
        k: &ConfigColumnKey,
        id: &str,
    ) -> DesignResult<Option<JointSnapKey>> {
        api(|| {
            if id.is_empty() {
                return Err(DesignError::internal("the id is empty"));
            }
            let (_, _, snaps) = self.snap_column(k)?;
            Ok(snaps
                .iter()
                .find(|s| s.id == id)
                .map(|s| self.snap_key(k, &s.id)))
        })
    }

    /// A snap's geometry must lie in the occurrence the joint side uses.
    fn snap_geometry_check(
        &self,
        joint: u64,
        aspect: FeatureAspect,
        g: &JointGeometry,
    ) -> DesignResult<()> {
        let r = self
            .state()
            .assemblies
            .joints
            .get(&joint)
            .ok_or_else(|| DesignError::deleted("the joint was deleted"))?;
        let path = if aspect == FeatureAspect::JointSnapOne {
            &r.occurrence_one
        } else {
            &r.occurrence_two
        };
        if g.context() != *path {
            return Err(DesignError::bad_call(
                "the geometry is not in the occurrence the column targets",
            ));
        }
        Ok(())
    }

    /// `ConfigurationJointSnaps.add(name, jointGeometry)`: a new snap at the front of
    /// the list. An empty name means `New Snap` (made unique with ` (n)`); submitting a
    /// name and geometry identical to an existing snap returns that snap.
    ///
    /// # Errors
    /// Code 3 for a name another snap has, a joint that is suppressed or not rolled
    /// back, an active row not using the joint's snap, or geometry the joint cannot
    /// use; code 4 for a deleted column.
    pub fn add_config_snap(
        &mut self,
        k: &ConfigColumnKey,
        name: &str,
        geometry: &JointGeometry,
    ) -> DesignResult<JointSnapKey> {
        api(|| {
            let (j, a, snaps) = self.snap_column(k)?;
            self.snap_geometry_check(j, a, geometry)?;
            let side = SideSpec::Geometry(self.geometry_spec(geometry)?);
            if let Some(s) = snaps
                .iter()
                .find(|s| s.side == side && (name.is_empty() || self.snap_name(j, a, s) == name))
            {
                return Ok(self.snap_key(k, &s.id));
            }
            self.snap_gate(k)?;
            let taken = |n: &str| snaps.iter().any(|s| self.snap_name(j, a, s) == n);
            let name = if name.is_empty() {
                suffixed(NEW_SNAP_NAME, taken)
            } else if taken(name) {
                return Err(DesignError::bad_call("another snap has that name"));
            } else {
                name.to_owned()
            };
            let id = crate::document::random_guid();
            self.commit(
                "add snap",
                true,
                vec![Op::Config(ConfigOp::Snap(SnapOp::Add {
                    column: k.id.clone(),
                    at: 0,
                    snap: Snap {
                        id: id.clone(),
                        name,
                        side,
                    },
                }))],
            )?;
            Ok(self.snap_key(k, &id))
        })
    }

    /// `ConfigurationJointSnap.id`.
    ///
    /// # Errors
    /// Code 4 for a deleted snap.
    pub fn config_snap_id(&self, k: &JointSnapKey) -> DesignResult<String> {
        api(|| Ok(self.snap_record(k)?.2.id))
    }

    /// `ConfigurationJointSnap.name`.
    ///
    /// # Errors
    /// Code 4 for a deleted snap.
    pub fn config_snap_name(&self, k: &JointSnapKey) -> DesignResult<String> {
        api(|| {
            let (j, a, s) = self.snap_record(k)?;
            Ok(self.snap_name(j, a, &s))
        })
    }

    /// `ConfigurationJointSnap.jointGeometry` (`None` for a snap on a joint origin).
    ///
    /// # Errors
    /// Code 4 for a deleted snap.
    pub fn config_snap_geometry(&self, k: &JointSnapKey) -> DesignResult<Option<JointGeometry>> {
        api(|| {
            Ok(match self.snap_record(k)?.2.side {
                SideSpec::Geometry(g) => Some(self.geometry_of_spec(&g)),
                SideSpec::Origin { .. } => None,
            })
        })
    }

    /// `ConfigurationJointSnap.name` setter: only for the snap the joint uses.
    ///
    /// # Errors
    /// Code 3 for an empty name or one another snap has, another snap, or a joint that
    /// cannot be edited; code 4 for a deleted snap.
    pub fn set_config_snap_name(&mut self, k: &JointSnapKey, name: &str) -> DesignResult<bool> {
        api(|| {
            let (j, a, s) = self.snap_record(k)?;
            if self.snap_name(j, a, &s) == name {
                return Ok(true);
            }
            if name.is_empty() {
                return Err(DesignError::bad_call("the name is empty"));
            }
            if self.snap_gate(&k.column)? != k.id {
                return Err(DesignError::bad_call(
                    "only the joint's current snap can change",
                ));
            }
            let (_, _, snaps) = self.snap_column(&k.column)?;
            if snaps
                .iter()
                .any(|x| x.id != k.id && self.snap_name(j, a, x) == name)
            {
                return Err(DesignError::bad_call("another snap has that name"));
            }
            self.commit(
                "rename snap",
                true,
                vec![Op::Config(ConfigOp::Snap(SnapOp::Rename {
                    column: k.column.id.clone(),
                    id: k.id.clone(),
                    name: name.to_owned(),
                }))],
            )?;
            Ok(true)
        })
    }

    /// `ConfigurationJointSnap.jointGeometry` setter: only for the snap the joint uses;
    /// the joint's side follows.
    ///
    /// # Errors
    /// Code 3 for another snap, a joint that cannot be edited or geometry it cannot use;
    /// code 4 for a deleted snap.
    pub fn set_config_snap_geometry(
        &mut self,
        k: &JointSnapKey,
        geometry: &JointGeometry,
    ) -> DesignResult<bool> {
        api(|| {
            let (j, a, _) = self.snap_record(k)?;
            if self.snap_gate(&k.column)? != k.id {
                return Err(DesignError::bad_call(
                    "only the joint's current snap can change",
                ));
            }
            self.snap_geometry_check(j, a, geometry)?;
            let side = SideSpec::Geometry(self.geometry_spec(geometry)?);
            let r = &self.state().assemblies.joints[&j];
            let mut redefine = RedefineJoint {
                index: j,
                one: r.one.clone(),
                two: r.two.clone(),
                occurrence_one: r.occurrence_one.clone(),
                occurrence_two: r.occurrence_two.clone(),
                motion: r.motion.clone(),
                flipped: r.is_flipped,
                x_flipped: r.x_flipped,
            };
            if a == FeatureAspect::JointSnapOne {
                redefine.one = Some(side.clone());
            } else {
                redefine.two = Some(side.clone());
            }
            self.commit(
                "edit snap",
                true,
                vec![
                    Op::Config(ConfigOp::Snap(SnapOp::SetSide {
                        column: k.column.id.clone(),
                        id: k.id.clone(),
                        side,
                    })),
                    Op::Assembly(AssemblyOp::RedefineJoint(Box::new(redefine))),
                ],
            )
            .map_err(|e| DesignError::bad_call(e.message()))?;
            Ok(true)
        })
    }

    /// `ConfigurationJointSnap.deleteMe()`.
    ///
    /// # Errors
    /// Code 3 while a row's cell uses the snap; code 4 for a deleted snap.
    pub fn delete_config_snap(&mut self, k: &JointSnapKey) -> DesignResult<bool> {
        api(|| {
            self.snap_record(k)?;
            let (t, c) = self.config_column(&k.column)?;
            if t.columns[c].cells.contains(&Cell::Snap(k.id.clone())) {
                return Err(DesignError::bad_call("a configuration uses the snap"));
            }
            self.commit(
                "delete snap",
                true,
                vec![Op::Config(ConfigOp::Snap(SnapOp::Delete {
                    column: k.column.id.clone(),
                    id: k.id.clone(),
                }))],
            )?;
            Ok(true)
        })
    }

    /// `ConfigurationJointSnapCell.snap`.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn config_cell_snap(&self, k: &super::api::ConfigCellKey) -> DesignResult<JointSnapKey> {
        api(|| {
            let (t, c) = self.config_column(&k.column)?;
            let p = t
                .row_pos(&k.row)
                .ok_or_else(|| DesignError::deleted("the row was deleted"))?;
            match &t.columns[c].cells[p] {
                Cell::Snap(id) => Ok(self.snap_key(&k.column, id)),
                _ => Err(DesignError::bad_call("not a joint snap cell")),
            }
        })
    }

    /// `ConfigurationJointSnapCell.snap` setter: a snap of the cell's column.
    ///
    /// # Errors
    /// Code 3 for a snap of another column or another kind of cell; code 4 for a deleted
    /// row, column or snap.
    pub fn set_config_cell_snap(
        &mut self,
        k: &super::api::ConfigCellKey,
        snap: &JointSnapKey,
    ) -> DesignResult<bool> {
        api(|| {
            let current = self.config_cell_snap(k)?;
            // The snap the cell already holds succeeds before anything is checked.
            if current.id == snap.id && current.column == snap.column {
                return Ok(true);
            }
            if snap.column != k.column {
                return Err(DesignError::bad_call("the snap belongs to another column"));
            }
            // A snap the column no longer holds is an invalid input here, not a deleted
            // object.
            if self.snap_record(snap).is_err() {
                return Err(DesignError::bad_call("the input snap is invalid"));
            }
            self.set_config_cell(k, Cell::Snap(snap.id.clone()))
        })
    }
}
