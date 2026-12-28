//! The public component and occurrence API (design-structure.md §7, §8): component
//! properties, the `Occurrences` creation methods, and the assembly-context state of
//! occurrences (grounding, selectability, isolation, the edit target, light bulbs,
//! visibility, placement setters, deletion and moving between components).
//!
//! Failures follow the crate convention: code 2 for an internal failure (a component
//! handle that no longer resolves, an invalid occurrence path), code 3 for a bad
//! argument or a call in the wrong state.

use std::path::Path;

use crate::components::{NewComponentKind, ROOT, is_rigid, next_cycle_color, strip_version_suffix};
use crate::design::Design;
use crate::document::{Document, random_guid};
use crate::error::{DesignError, DesignResult, api};
use crate::journal::{Op, PasteMode};
use crate::matrix;
use crate::types::{
    BodyKey, Color, ComponentFolder, ComponentKey, DesignIntent, DesignType, EntryKey, IDENTITY,
    OccurrenceKey, OccurrencePath, Transform,
};

/// How `Occurrences.addByInsert` places a design file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InsertMode {
    /// A read-only reference to the file: its components stay inside it.
    Referenced,
    /// An embedded copy: the file's components become new local components.
    Embedded,
}

impl Design {
    // =================================================================== handles

    /// Resolves a component handle: another design's component is code 3, a component
    /// that no longer exists code 2.
    pub(crate) fn component_index(&self, key: ComponentKey) -> DesignResult<u64> {
        if key.design != self.state.uid {
            return Err(DesignError::bad_call(
                "the component belongs to another design",
            ));
        }
        if !self.state.components.contains_key(&key.index) || !self.state.component_live(key.index)
        {
            return Err(DesignError::internal("the component no longer exists"));
        }
        Ok(key.index)
    }

    /// The body handle of a source and ordinal.
    pub(crate) const fn body_key(&self, source: u64, ordinal: u32) -> BodyKey {
        BodyKey {
            design: self.state.uid,
            source,
            ordinal,
        }
    }

    fn writable_component(&self, key: ComponentKey) -> DesignResult<u64> {
        let c = self.component_index(key)?;
        if self.state.components[&c].kind.is_read_only() {
            return Err(DesignError::bad_call(
                "the component belongs to a referenced design",
            ));
        }
        Ok(c)
    }

    /// Resolves an occurrence path for a change: as [`Design::path_indices`], with a
    /// path the marker rolls back or that no longer chains reported as code 2.
    fn live_path(&self, occurrence: OccurrencePath) -> DesignResult<Vec<u64>> {
        let path = self.path_indices(&occurrence)?;
        if !path.iter().all(|o| self.state.occurrence_live(*o)) {
            return Err(DesignError::internal("the occurrence path is not valid"));
        }
        Ok(path)
    }

    /// The path made relative to the root: a path in the root's context as it is, any
    /// other path empty (it holds no occurrence that lives directly in the root).
    fn root_relative(&self, path: &[u64]) -> Vec<u64> {
        if self.state.path_context(path) == Some(ROOT) {
            path.to_vec()
        } else {
            Vec::new()
        }
    }

    // =================================================================== components

    /// The root component's persistent id.
    pub(crate) fn root_id(&self) -> String {
        self.state
            .components
            .get(&ROOT)
            .map(|c| c.id.clone())
            .unwrap_or_default()
    }

    /// Sets the root component's persistent id.
    pub(crate) fn set_root_id(&mut self, id: String) {
        if let Some(c) = self.state.components.get_mut(&ROOT) {
            c.id = id;
        }
    }

    /// The root component's handle.
    #[must_use]
    pub fn root_component_key(&self) -> ComponentKey {
        self.component_key(ROOT)
    }

    /// `Design.allComponents`: every component, the root first, then in creation order.
    #[must_use]
    pub fn all_components(&self) -> Vec<ComponentKey> {
        self.state
            .live_components()
            .into_iter()
            .map(|c| self.component_key(c))
            .collect()
    }

    /// `Components.itemByName`: the component with exactly this name.
    #[must_use]
    pub fn component_by_name(&self, name: &str) -> Option<ComponentKey> {
        self.state
            .live_components()
            .into_iter()
            .find(|c| self.state.component_name(*c) == name)
            .map(|c| self.component_key(c))
    }

    /// `Components.itemById`: the component with this persistent id.
    #[must_use]
    pub fn component_by_id(&self, id: &str) -> Option<ComponentKey> {
        self.state
            .live_components()
            .into_iter()
            .find(|c| self.state.components[c].id == id)
            .map(|c| self.component_key(c))
    }

    /// `Component.name`. A component created without a name reads as `Component<n>`;
    /// the root component reads as the document's name without its version suffix, or
    /// a placeholder while the design was never saved.
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn component_name(&self, component: ComponentKey) -> DesignResult<String> {
        api(|| Ok(self.state.component_name(self.component_index(component)?)))
    }

    /// `Component.name` setter. A name another component uses gets ` (N)` appended with
    /// the first free `N` from 1; the occurrences' names follow.
    ///
    /// # Errors
    /// Code 3 for the root component or an empty name; otherwise as
    /// [`Design::component_index`].
    pub fn set_component_name(
        &mut self,
        component: ComponentKey,
        name: &str,
    ) -> DesignResult<bool> {
        api(|| {
            let c = self.component_index(component)?;
            if c == ROOT {
                return Err(DesignError::bad_call(
                    "the root component cannot be renamed",
                ));
            }
            if name.is_empty() {
                return Err(DesignError::bad_call("a component name must not be empty"));
            }
            self.writable_component(component)?;
            if self.state.component_name(c) == name {
                return Ok(true);
            }
            self.commit(
                "rename",
                true,
                vec![Op::SetComponentName(c, name.to_owned())],
            )?;
            Ok(true)
        })
    }

    /// `Component.partNumber`: the stored part number, or the name while none was set.
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn component_part_number(&self, component: ComponentKey) -> DesignResult<String> {
        api(|| Ok(self.state.part_number(self.component_index(component)?)))
    }

    /// `Component.partNumber` setter: the value is stored as given (an empty one too)
    /// and no longer follows the name. Every call is an undo step.
    ///
    /// # Errors
    /// As [`Design::component_index`]; code 3 for a component of a referenced design.
    pub fn set_component_part_number(
        &mut self,
        component: ComponentKey,
        part_number: &str,
    ) -> DesignResult<bool> {
        api(|| {
            let c = self.writable_component(component)?;
            self.commit(
                "part number",
                true,
                vec![Op::SetPartNumber(c, part_number.to_owned())],
            )?;
            Ok(true)
        })
    }

    /// `Component.description` (empty by default).
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn component_description(&self, component: ComponentKey) -> DesignResult<String> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self.state.components[&c].description.clone())
        })
    }

    /// `Component.description` setter. Every call is an undo step.
    ///
    /// # Errors
    /// As [`Design::set_component_part_number`].
    pub fn set_component_description(
        &mut self,
        component: ComponentKey,
        description: &str,
    ) -> DesignResult<bool> {
        api(|| {
            let c = self.writable_component(component)?;
            self.commit(
                "description",
                true,
                vec![Op::SetDescription(c, description.to_owned())],
            )?;
            Ok(true)
        })
    }

    /// `Component.id`: the persistent id created with the component.
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn component_id(&self, component: ComponentKey) -> DesignResult<String> {
        api(|| {
            Ok(self.state.components[&self.component_index(component)?]
                .id
                .clone())
        })
    }

    /// `Component.revisionId`: changes with every committed change to the component and
    /// returns with undo.
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn component_revision_id(&self, component: ComponentKey) -> DesignResult<String> {
        api(|| {
            let c = &self.state.components[&self.component_index(component)?];
            Ok(crate::components::revision_id(&c.id, c.revision))
        })
    }

    /// `Component.opacity`: the stored single-precision value widened to double.
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn component_opacity(&self, component: ComponentKey) -> DesignResult<f64> {
        api(|| {
            Ok(f64::from(
                self.state.components[&self.component_index(component)?].opacity,
            ))
        })
    }

    /// `Component.opacity` setter: narrowed to single precision and stored without a
    /// range check (the root component included).
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn set_component_opacity(
        &mut self,
        component: ComponentKey,
        opacity: f64,
    ) -> DesignResult<bool> {
        api(|| {
            let c = self.component_index(component)?;
            #[allow(clippy::cast_possible_truncation)]
            let single = opacity as f32;
            self.commit("opacity", true, vec![Op::SetOpacity(c, single)])?;
            Ok(true)
        })
    }

    /// `Component.componentColor`: the colour assigned at creation, or the next colour of
    /// the cycle for a component that has none (taken once and stored).
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn component_color(&self, component: ComponentKey) -> DesignResult<Color> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self.state.components[&c]
                .color
                .unwrap_or_else(|| self.lazy_color(c)))
        })
    }

    fn lazy_color(&self, component: u64) -> Color {
        let mut cache = self.lazy_colors.borrow_mut();
        *cache.entry(component).or_insert_with(next_cycle_color)
    }

    /// `Component.componentColor` setter: an explicit colour is stored; `None` takes the
    /// next colour of the cycle (one more when that equals the current colour).
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn set_component_color(
        &mut self,
        component: ComponentKey,
        color: Option<Color>,
    ) -> DesignResult<bool> {
        api(|| {
            let c = self.component_index(component)?;
            let color = match color {
                Some(color) => color,
                None => {
                    let current = self.state.components[&c].color;
                    let mut next = next_cycle_color();
                    if Some(next) == current {
                        next = next_cycle_color();
                    }
                    next
                }
            };
            self.commit(
                "component color",
                true,
                vec![Op::SetComponentColor(c, color)],
            )?;
            Ok(true)
        })
    }

    /// A component folder's light bulb (on by default; it applies to every occurrence).
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn component_folder_light_bulb(
        &self,
        component: ComponentKey,
        folder: ComponentFolder,
    ) -> DesignResult<bool> {
        api(|| Ok(self.state.components[&self.component_index(component)?].folder_bulb(folder)))
    }

    /// Sets a component folder's light bulb: one undo step for a real change, nothing
    /// for the current value.
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn set_component_folder_light_bulb(
        &mut self,
        component: ComponentKey,
        folder: ComponentFolder,
        on: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let c = self.component_index(component)?;
            if self.state.components[&c].folder_bulb(folder) == on {
                return Ok(true);
            }
            self.commit(
                "change visibility",
                true,
                vec![Op::SetFolderBulb(c, folder, on)],
            )?;
            Ok(true)
        })
    }

    /// How a component was created (local, sheet metal, external, referenced).
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn component_kind(&self, component: ComponentKey) -> DesignResult<NewComponentKind> {
        api(|| {
            Ok(self.state.components[&self.component_index(component)?]
                .kind
                .clone())
        })
    }

    /// `Component.bRepBodies`: the component's bodies that exist at the marker.
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn component_bodies(&self, component: ComponentKey) -> DesignResult<Vec<BodyKey>> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self
                .state
                .bodies()
                .into_iter()
                .filter(|b| b.component == c)
                .map(|b| self.body_key(b.source, b.ordinal))
                .collect())
        })
    }

    /// `Feature.bodies`: the bodies a timeline entry produced that exist at the marker,
    /// in order.
    ///
    /// # Errors
    /// Code 3 for a stale handle.
    pub fn feature_bodies(&self, feature: EntryKey) -> DesignResult<Vec<BodyKey>> {
        api(|| {
            let index = self.entry_index(feature)?;
            let mut out: Vec<_> = self
                .state
                .bodies()
                .into_iter()
                .filter(|b| b.source == index)
                .map(|b| self.body_key(b.source, b.ordinal))
                .collect();
            if matches!(
                self.state.feature_geometry.get(&index),
                Some(
                    crate::geometry::FeatureGeometry::Combine { .. }
                        | crate::geometry::FeatureGeometry::SplitBody { .. }
                        | crate::geometry::FeatureGeometry::ScaleBodies { .. }
                        | crate::geometry::FeatureGeometry::MoveBodies { copy: false, .. }
                )
            ) && self.state.entry(index).is_some_and(|e| !e.suppressed)
                && !self.state.is_rolled_back(index)
            {
                let mut targets = self.feature_input_bodies(feature)?;
                if matches!(
                    self.state.feature_geometry.get(&index),
                    Some(crate::geometry::FeatureGeometry::Combine { .. })
                ) {
                    targets.truncate(1);
                }
                targets.retain(|&body| self.body_name(body).is_ok());
                targets.append(&mut out);
                return Ok(targets);
            }
            Ok(out)
        })
    }

    /// `BRepBody.name`: `Body` and the body's position among its component's bodies,
    /// counting from 1.
    ///
    /// # Errors
    /// Code 3 for a body of another design or one that no longer exists.
    pub fn body_name(&self, body: BodyKey) -> DesignResult<String> {
        api(|| {
            if body.design != self.state.uid {
                return Err(DesignError::bad_call(
                    "the object belongs to another design",
                ));
            }
            let bodies = self.state.bodies();
            let component = bodies
                .iter()
                .find(|b| b.source == body.source && b.ordinal == body.ordinal)
                .map(|b| b.component)
                .ok_or_else(|| DesignError::bad_call("the body no longer exists"))?;
            let n = bodies
                .iter()
                .filter(|b| b.component == component)
                .position(|b| b.source == body.source && b.ordinal == body.ordinal)
                .map_or(0, |p| p + 1);
            Ok(format!("Body{n}"))
        })
    }

    /// `Component.occurrences`: the native occurrences the component holds, in creation
    /// order.
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn component_occurrences(
        &self,
        component: ComponentKey,
    ) -> DesignResult<Vec<OccurrenceKey>> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self
                .state
                .child_occurrences(c)
                .into_iter()
                .map(|o| self.native_key(o))
                .collect())
        })
    }

    /// `Component.occurrencesByComponent(of)`: the native occurrences the component holds
    /// that place `of`.
    ///
    /// # Errors
    /// As [`Design::component_index`] for either handle.
    pub fn component_occurrences_by_component(
        &self,
        component: ComponentKey,
        of: ComponentKey,
    ) -> DesignResult<Vec<OccurrenceKey>> {
        api(|| {
            let c = self.component_index(component)?;
            let of = self.component_index(of)?;
            Ok(self
                .state
                .child_occurrences(c)
                .into_iter()
                .filter(|o| self.state.occurrences[o].component == of)
                .map(|o| self.native_key(o))
                .collect())
        })
    }

    /// `Component.allOccurrences`: every occurrence at any depth in the component's
    /// context, depth first.
    ///
    /// # Errors
    /// As [`Design::component_index`].
    pub fn component_all_occurrences(
        &self,
        component: ComponentKey,
    ) -> DesignResult<Vec<OccurrencePath>> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self
                .state
                .all_paths(c)
                .into_iter()
                .map(|p| OccurrencePath {
                    design: self.state.uid,
                    path: p,
                })
                .collect())
        })
    }

    /// `Component.allOccurrencesByComponent(of)`: the occurrences at any depth that place
    /// `of`.
    ///
    /// # Errors
    /// As [`Design::component_index`] for either handle.
    pub fn component_all_occurrences_by_component(
        &self,
        component: ComponentKey,
        of: ComponentKey,
    ) -> DesignResult<Vec<OccurrencePath>> {
        api(|| {
            let of = self.component_index(of)?;
            Ok(self
                .component_all_occurrences(component)?
                .into_iter()
                .filter(|p| {
                    p.path
                        .last()
                        .is_some_and(|o| self.state.occurrences[o].component == of)
                })
                .collect())
        })
    }

    /// Whether the body and its enclosing folders are shown within the
    /// component. Test occurrence visibility separately for each placement.
    ///
    /// # Errors
    /// The body does not belong to this design or no longer exists.
    pub fn body_shown_in_component(&self, body: BodyKey) -> DesignResult<bool> {
        api(|| {
            let record = self.body_record(body)?;
            Ok(self
                .state
                .body_shown(record.source, record.ordinal, record.component))
        })
    }

    /// `BRepBody.isVisible`: the body's own bulb, the bulb of every body group that
    /// encloses it, its component's bodies folder bulb, and every occurrence bulb on the
    /// first path from the root (depth first) to its component.
    ///
    /// # Errors
    /// Code 3 for a body of another design or one that no longer exists; code 2 when
    /// no occurrence places the body's component.
    pub fn body_is_visible(&self, body: BodyKey) -> DesignResult<bool> {
        api(|| {
            let record = self
                .state
                .bodies()
                .into_iter()
                .find(|b| {
                    body.design == self.state.uid
                        && b.source == body.source
                        && b.ordinal == body.ordinal
                })
                .ok_or_else(|| DesignError::bad_call("the body no longer exists"))?;
            let path = self
                .state
                .first_path_to(record.component)
                .ok_or_else(|| DesignError::internal("no occurrence places the component"))?;
            Ok(self.state.path_visible(&path)
                && self
                    .state
                    .body_shown(record.source, record.ordinal, record.component))
        })
    }

    /// `Sketch.isVisible`: the sketch's own bulb, the bulb of every sketch group that
    /// encloses it, its component's sketches folder bulb, and every occurrence bulb on
    /// the first path from the root to its component. The design's sketch display
    /// filter plays no part.
    ///
    /// # Errors
    /// Code 3 for an entry that is not a sketch; code 2 when no occurrence places the
    /// sketch's component.
    pub fn sketch_is_visible(&self, sketch: EntryKey) -> DesignResult<bool> {
        api(|| {
            let i = self.entry_index(sketch)?;
            let entry = self
                .state
                .entry(i)
                .ok_or_else(|| DesignError::bad_call("the sketch no longer exists"))?;
            let crate::state::EntryData::Sketch { light_bulb, .. } = entry.data else {
                return Err(DesignError::bad_call("the entity is not a sketch"));
            };
            let component = entry.component;
            let path = self
                .state
                .first_path_to(component)
                .ok_or_else(|| DesignError::internal("no occurrence places the component"))?;
            Ok(light_bulb
                && self.state.path_visible(&path)
                && self
                    .state
                    .enclosing_groups_on(crate::journal::GroupMember::Sketch(i))
                && self
                    .state
                    .components
                    .get(&component)
                    .is_some_and(|c| c.folder_bulb(ComponentFolder::Sketches)))
        })
    }

    // =================================================================== creation

    fn creation_checks(&self, transform: &Transform) -> DesignResult<()> {
        if self.state.intent == DesignIntent::Part {
            return Err(DesignError::bad_call(
                "a part design holds no other components",
            ));
        }
        if !is_rigid(transform) {
            return Err(DesignError::bad_call(
                "the placement must be a rigid transformation",
            ));
        }
        Ok(())
    }

    fn add_component(
        &mut self,
        parent: ComponentKey,
        transform: Transform,
        name: Option<String>,
        kind: NewComponentKind,
    ) -> DesignResult<OccurrenceKey> {
        let p = self.writable_component(parent)?;
        self.creation_checks(&transform)?;
        // The component takes the first index, its occurrence the next.
        let occurrence = self.state.next_index + 1;
        self.commit(
            "new component",
            true,
            vec![Op::AddOccurrence {
                name,
                transform,
                parent: p,
                id: Some(random_guid()),
                ground_to_parent: self.new_ground_to_parent(p, &kind),
                kind,
                color: Some(next_cycle_color()),
            }],
        )?;
        Ok(self.native_key(occurrence))
    }

    /// `Occurrences.addNewComponent(transform)`: a new empty component and its first
    /// occurrence, held by `parent` (every occurrence of `parent` shows it).
    ///
    /// # Errors
    /// Code 3 in a part design, for a placement that is not rigid, or for a component
    /// of a referenced design; otherwise as [`Design::component_index`].
    pub fn add_new_component(
        &mut self,
        parent: ComponentKey,
        transform: Transform,
    ) -> DesignResult<OccurrenceKey> {
        api(|| self.add_component(parent, transform, None, NewComponentKind::Local))
    }

    /// `Occurrences.addNewSheetMetalComponent(transform)`.
    ///
    /// # Errors
    /// As [`Design::add_new_component`].
    pub fn add_new_sheet_metal_component(
        &mut self,
        parent: ComponentKey,
        transform: Transform,
    ) -> DesignResult<OccurrenceKey> {
        api(|| self.add_component(parent, transform, None, NewComponentKind::SheetMetal))
    }

    /// `Occurrences.addNewExternalComponent(name, folder, transform)` (and the
    /// sheet-metal variant): a new component written to its own design file in `folder`
    /// when the document is saved.
    ///
    /// # Errors
    /// Code 3 for an empty name or a placement that is not rigid; code 2 when `folder`
    /// is not an existing directory; otherwise as [`Design::add_new_component`].
    pub fn add_new_external_component(
        &mut self,
        parent: ComponentKey,
        name: &str,
        folder: &Path,
        transform: Transform,
        sheet_metal: bool,
    ) -> DesignResult<OccurrenceKey> {
        api(|| {
            if name.is_empty() {
                return Err(DesignError::bad_call("a component name must not be empty"));
            }
            if !is_rigid(&transform) {
                return Err(DesignError::bad_call(
                    "the placement must be a rigid transformation",
                ));
            }
            if !folder.is_dir() {
                return Err(DesignError::internal("the target is not a folder"));
            }
            self.add_component(
                parent,
                transform,
                Some(name.to_owned()),
                NewComponentKind::External {
                    folder: folder.to_string_lossy().into_owned(),
                    sheet_metal,
                },
            )
        })
    }

    fn paste_checks(
        &self,
        parent: ComponentKey,
        component: ComponentKey,
        transform: &Transform,
    ) -> DesignResult<(u64, u64)> {
        if !is_rigid(transform) {
            return Err(DesignError::bad_call(
                "the placement must be a rigid transformation",
            ));
        }
        if component.design != self.state.uid || parent.design != self.state.uid {
            return Err(DesignError::bad_call(
                "the component belongs to another design",
            ));
        }
        let c = self.component_index(component)?;
        if c == ROOT {
            return Err(DesignError::bad_call("the root component cannot be placed"));
        }
        let p = self.component_index(parent)?;
        if c == p {
            return Err(DesignError::bad_call(
                "a component cannot be placed inside itself",
            ));
        }
        if self.state.contains(c, p) {
            return Err(DesignError::bad_call(
                "a component cannot be placed inside a component it contains",
            ));
        }
        if self.state.components[&p].kind.is_read_only() {
            return Err(DesignError::bad_call(
                "the component belongs to a referenced design",
            ));
        }
        if self.state.intent == DesignIntent::Part {
            return Err(DesignError::bad_call(
                "a part design holds no other components",
            ));
        }
        Ok((p, c))
    }

    /// `Occurrences.addExistingComponent(component, transform)`: a new occurrence of an
    /// existing component (it shares the component's id, colour and contents).
    ///
    /// # Errors
    /// Code 3 for a placement that is not rigid, the root component, a component of
    /// another design, the receiving component itself or a component that contains it.
    pub fn add_existing_component(
        &mut self,
        parent: ComponentKey,
        component: ComponentKey,
        transform: Transform,
    ) -> DesignResult<OccurrenceKey> {
        api(|| {
            let (p, c) = self.paste_checks(parent, component, &transform)?;
            let occurrence = self.state.next_index;
            self.commit(
                "paste",
                true,
                vec![Op::AddInstance {
                    parent: p,
                    component: c,
                    transform,
                }],
            )
            .map_err(|e| DesignError::bad_call(e.message()))?;
            Ok(self.native_key(occurrence))
        })
    }

    /// `Occurrences.addNewComponentCopy(component, transform)` (Paste New): an
    /// independent copy of a component and of the components below it, each with a new
    /// id and the next colour of the cycle; a user-given name gets ` (N)` appended, a
    /// default name becomes the next default name. A placement other than the identity
    /// is a second undo step.
    ///
    /// # Errors
    /// As [`Design::add_existing_component`].
    pub fn add_new_component_copy(
        &mut self,
        parent: ComponentKey,
        component: ComponentKey,
        transform: Transform,
    ) -> DesignResult<OccurrenceKey> {
        api(|| {
            let (p, c) = self.paste_checks(parent, component, &transform)?;
            let literal = false;
            let tree = self
                .state
                .component_tree(c, true, false, literal, &mut |_| {
                    (random_guid(), Some(next_cycle_color()))
                });
            let occurrence = self.state.next_index + 1;
            self.commit(
                "paste new",
                true,
                vec![Op::PasteTree {
                    parent: p,
                    transform: IDENTITY,
                    tree,
                    mode: PasteMode::Copy,
                }],
            )
            .map_err(|e| DesignError::bad_call(e.message()))?;
            if transform != IDENTITY {
                self.commit(
                    "move",
                    true,
                    vec![Op::SetOccurrenceTransform(occurrence, transform)],
                )?;
            }
            Ok(self.native_key(occurrence))
        })
    }

    /// `Occurrences.addByInsert(file, transform, isReferencedComponent)`: places a saved
    /// local design file. A reference keeps the file's components inside it as read-only
    /// components; an embedded copy brings the file's root component and everything
    /// below it in as new local components with new ids (with the file's feature history
    /// when both designs are parametric).
    ///
    /// # Errors
    /// Code 3 when the file cannot be read as a design, for a placement that is not
    /// rigid, in a part design, or when a parametric design is embedded in a direct one.
    pub fn add_by_insert(
        &mut self,
        parent: ComponentKey,
        file: &Path,
        transform: Transform,
        mode: InsertMode,
    ) -> DesignResult<OccurrenceKey> {
        api(|| {
            let p = self.writable_component(parent)?;
            self.creation_checks(&transform)?;
            let source = open_design_file(file)
                .map_err(|e| DesignError::bad_call(format!("cannot insert: {}", e.message())))?;
            let source_parametric = source.design_type() == DesignType::Parametric;
            if mode == InsertMode::Embedded && source_parametric && !self.state.parametric() {
                return Err(DesignError::bad_call(
                    "a parametric design cannot be embedded in a direct design",
                ));
            }
            let name = file
                .file_stem()
                .map(|s| strip_version_suffix(&s.to_string_lossy()).to_owned());
            // A reference to a configured design shows its active configuration.
            let shown_row = (mode == InsertMode::Referenced)
                .then(|| {
                    source
                        .configuration_top_table()
                        .map(|_| source.configs().active.clone())
                })
                .flatten();
            let as_bodies = mode == InsertMode::Referenced || !self.state.parametric();
            let mut tree = source
                .state
                .component_tree(ROOT, true, as_bodies, true, &mut |_| {
                    (random_guid(), Some(next_cycle_color()))
                });
            tree.name = name;
            let mode = match mode {
                InsertMode::Referenced => PasteMode::Reference {
                    path: file.to_string_lossy().into_owned(),
                },
                InsertMode::Embedded => PasteMode::Embed,
            };
            let component = self.state.next_index;
            let occurrence = component + 1;
            let mut ops = vec![Op::PasteTree {
                parent: p,
                transform,
                tree,
                mode,
            }];
            if let Some(row) = shown_row {
                ops.push(Op::Config(
                    crate::configurations::apply::ConfigOp::Reference(
                        crate::configurations::insert::ReferenceOp::Row { component, row },
                    ),
                ));
            }
            self.commit("insert", true, ops)
                .map_err(|e| DesignError::bad_call(e.message()))?;
            Ok(self.native_key(occurrence))
        })
    }

    /// A new design holding a component's contents in its root component (the
    /// component's own copy, as a component save-copy writes it).
    pub(crate) fn extract_component(&self, component: ComponentKey) -> DesignResult<Self> {
        let c = self.component_index(component)?;
        let tree = self
            .state
            .component_tree(c, true, false, true, &mut |d| (d.id.clone(), d.color));
        let mut design = Self::from_history(*self.seed(), Vec::new())?;
        let mut seed_ops = Vec::new();
        if self.state.design_type != design.state.design_type {
            seed_ops.push(Op::SetDesignType(self.state.design_type));
        }
        seed_ops.push(Op::PasteTree {
            parent: ROOT,
            transform: IDENTITY,
            tree,
            mode: PasteMode::IntoParent,
        });
        design.commit("paste", false, seed_ops)?;
        design.state.root_name = self.state.component_name(c);
        design.set_root_id(self.state.components[&c].id.clone());
        Ok(design)
    }

    /// The external components to write when the document is saved: each one's design
    /// and the file it goes to.
    pub(crate) fn external_components(&self) -> DesignResult<Vec<(std::path::PathBuf, Self)>> {
        let mut out = Vec::new();
        for c in self.state.live_components() {
            if let NewComponentKind::External { folder, .. } = &self.state.components[&c].kind {
                let file = Path::new(folder).join(format!("{}.c3d", self.state.component_name(c)));
                out.push((file, self.extract_component(self.component_key(c))?));
            }
        }
        Ok(out)
    }

    /// Sets the root component's name from the document's file name (without its
    /// version suffix).
    pub(crate) fn set_root_name_from(&mut self, path: &Path) {
        if let Some(stem) = path.file_stem() {
            self.state.root_name = strip_version_suffix(&stem.to_string_lossy()).to_owned();
        }
    }

    // =================================================================== occurrences

    /// `Occurrence.deleteMe()`: deletes the native occurrence (seen through every
    /// parent instance). In a parametric design its creation entry goes. When it was the
    /// component's last occurrence the component goes too, with its timeline entries.
    ///
    /// # Errors
    /// Code 2 for an occurrence the marker rolls back or an invalid path; otherwise as
    /// [`Design::path_indices`].
    pub fn delete_occurrence(
        &mut self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<bool> {
        api(|| {
            let path = self.live_path(occurrence.into())?;
            let leaf = path[path.len() - 1];
            let parent = self.state.occurrences[&leaf].parent;
            if self.state.components[&parent].kind.is_read_only() {
                return Err(DesignError::internal(
                    "an occurrence of a referenced design cannot be deleted",
                ));
            }
            // The joints and constraints that reference the occurrence go with it.
            let mut ops = Vec::new();
            let mut entries = Vec::new();
            for r in self.state.relations_referencing(leaf) {
                if self.state.entry(r).is_some() {
                    entries.push(r);
                } else {
                    ops.push(Op::Assembly(crate::assemblies::record::AssemblyOp::Delete(
                        r,
                    )));
                }
            }
            if !entries.is_empty() {
                ops.push(Op::DeleteEntries(entries));
            }
            ops.push(Op::DeleteOccurrence(leaf));
            self.commit("delete", true, ops)?;
            Ok(true)
        })
    }

    /// `Occurrence.timelineObject`: the entry that created the native occurrence.
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_timeline_object(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<Option<EntryKey>> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            Ok(self.state.occurrences[&path[path.len() - 1]]
                .entry
                .filter(|e| self.state.entry(*e).is_some())
                .map(|e| self.state.entry_key(e)))
        })
    }

    /// `Occurrence.isReferencedComponent`: whether the occurrence places the top
    /// component of a referenced design.
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_is_referenced(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<bool> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            let c = self.state.occurrences[&path[path.len() - 1]].component;
            Ok(matches!(
                self.state.components[&c].kind,
                NewComponentKind::Reference { .. }
            ))
        })
    }

    fn ground_path(&self, occurrence: OccurrencePath) -> DesignResult<u64> {
        if occurrence.path.is_empty() {
            return Err(DesignError::internal("the occurrence path is empty"));
        }
        let path = self.path_indices(&occurrence)?;
        if path.len() != 1 || self.state.path_context(&path) != Some(ROOT) {
            return Err(DesignError::bad_call(
                "only an occurrence held directly by the root component can be grounded",
            ));
        }
        Ok(path[0])
    }

    /// `Occurrence.isGrounded`.
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_is_grounded(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<bool> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            Ok(path.len() == 1 && self.state.is_grounded(path[0]))
        })
    }

    /// `Occurrence.isGrounded` setter. In a parametric design every real change records
    /// a `Pin<n>` or `Unpin<n>` entry (one design-wide counter).
    ///
    /// # Errors
    /// Code 3 for an occurrence not held directly by the root component (proxies seen
    /// through another occurrence included); otherwise as [`Design::path_indices`].
    pub fn set_occurrence_grounded(
        &mut self,
        occurrence: impl Into<OccurrencePath>,
        grounded: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let o = self.ground_path(occurrence.into())?;
            if self.state.is_grounded(o) == grounded {
                return Ok(true);
            }
            let label = if grounded { "ground" } else { "unground" };
            self.commit(label, true, vec![Op::SetGrounded(o, grounded)])?;
            Ok(true)
        })
    }

    /// `Occurrence.isGroundToParent`.
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_is_ground_to_parent(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<bool> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            Ok(self.state.occurrences[&path[path.len() - 1]].ground_to_parent)
        })
    }

    /// `Occurrence.isGroundToParent` setter: no timeline entry.
    ///
    /// # Errors
    /// Code 3 for an occurrence of a referenced design; otherwise as
    /// [`Design::path_indices`].
    pub fn set_occurrence_ground_to_parent(
        &mut self,
        occurrence: impl Into<OccurrencePath>,
        on: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let path = self.live_path(occurrence.into())?;
            let leaf = path[path.len() - 1];
            let o = &self.state.occurrences[&leaf];
            if self.state.components[&o.parent].kind.is_read_only() {
                return Err(DesignError::bad_call(
                    "an occurrence of a referenced design cannot be changed",
                ));
            }
            if o.ground_to_parent == on {
                return Ok(true);
            }
            self.commit(
                "ground to parent",
                true,
                vec![Op::SetGroundToParent(leaf, on)],
            )?;
            Ok(true)
        })
    }

    /// `Occurrence.isSelectable` (true by default, kept per occurrence path).
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_is_selectable(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<bool> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            Ok(!self.state.unselectable.contains(&path))
        })
    }

    /// `Occurrence.isSelectable` setter.
    ///
    /// # Errors
    /// Code 2 for an invalid path; otherwise as [`Design::path_indices`].
    pub fn set_occurrence_selectable(
        &mut self,
        occurrence: impl Into<OccurrencePath>,
        on: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let path = self.live_path(occurrence.into())?;
            if self.state.unselectable.contains(&path) != on {
                return Ok(true);
            }
            self.commit("selectability", true, vec![Op::SetSelectable(path, on)])?;
            Ok(true)
        })
    }

    /// `Occurrence.isIsolated`: whether exactly this path is the isolated one.
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_is_isolated(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<bool> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            Ok(self.state.isolated.as_ref() == Some(&path))
        })
    }

    /// `Occurrence.isIsolated` setter: true isolates this path (replacing any other
    /// isolation); false on the isolated path clears the isolation, and on any other
    /// path does nothing.
    ///
    /// # Errors
    /// Code 2 for an invalid path; otherwise as [`Design::path_indices`].
    pub fn set_occurrence_isolated(
        &mut self,
        occurrence: impl Into<OccurrencePath>,
        on: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let path = self.live_path(occurrence.into())?;
            let current = self.state.isolated.as_ref() == Some(&path);
            if current == on {
                return Ok(true);
            }
            let value = on.then_some(path);
            self.commit("isolate", true, vec![Op::SetIsolated(value)])?;
            Ok(true)
        })
    }

    /// `Occurrence.isActive`: whether the edit target is exactly this path (relative to
    /// the root).
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_is_active(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<bool> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            Ok(!self.state.active.is_empty()
                && self.state.path_context(&path) == Some(ROOT)
                && self.state.active == path)
        })
    }

    /// `Occurrence.activate()`: makes the path (relative to the root) the edit target.
    /// A path not in the root's context makes the root component the edit target; an
    /// invalid path is ignored. True in every one of these cases.
    ///
    /// # Errors
    /// Code 3 for an occurrence of another design.
    pub fn activate_occurrence(
        &mut self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<bool> {
        api(|| {
            let handle = occurrence.into();
            let Ok(path) = self.live_path(handle.clone()) else {
                if handle.design != self.state.uid {
                    return Err(DesignError::bad_call(
                        "the occurrence belongs to another design",
                    ));
                }
                return Ok(true);
            };
            let target = self.root_relative(&path);
            if self.state.active == target {
                return Ok(true);
            }
            self.commit("activate", true, vec![Op::Activate(target)])?;
            Ok(true)
        })
    }

    /// Makes the root component the edit target.
    ///
    /// # Errors
    /// Code 2 when the change cannot be applied.
    pub fn activate_root_component(&mut self) -> DesignResult<bool> {
        api(|| {
            if self.state.active.is_empty() {
                return Ok(true);
            }
            self.commit("activate", true, vec![Op::Activate(Vec::new())])?;
            Ok(true)
        })
    }

    /// The edit target: the active occurrence path, `None` when the root component is
    /// the edit target.
    #[must_use]
    pub fn active_occurrence(&self) -> Option<OccurrencePath> {
        (!self.state.active.is_empty()).then(|| OccurrencePath {
            design: self.state.uid,
            path: self.state.active.clone(),
        })
    }

    /// The component new objects are created in (the edit target's component).
    #[must_use]
    pub fn active_component(&self) -> ComponentKey {
        self.component_key(self.state.active_component())
    }

    /// `Occurrence.isLightBulbOn` of an occurrence seen through a path: one set through
    /// this proxy, else the native occurrence's own.
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_light_bulb(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<bool> {
        api(|| {
            Ok(self
                .state
                .path_bulb(&self.path_indices(&occurrence.into())?))
        })
    }

    /// `Occurrence.isLightBulbOn` setter: on a native occurrence its own bulb, on a proxy
    /// the bulb of that path only.
    ///
    /// # Errors
    /// Code 2 for an invalid path; otherwise as [`Design::path_indices`].
    pub fn set_occurrence_light_bulb(
        &mut self,
        occurrence: impl Into<OccurrencePath>,
        on: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let path = self.live_path(occurrence.into())?;
            if self.state.path_bulb(&path) == on {
                return Ok(true);
            }
            self.commit("change visibility", true, vec![Op::SetPathBulb(path, on)])?;
            Ok(true)
        })
    }

    /// `Occurrence.isVisible`: every light bulb along the path is on (an isolation acts
    /// through the bulbs it switches off).
    ///
    /// # Errors
    /// Code 2 for an invalid path; otherwise as [`Design::path_indices`].
    pub fn occurrence_is_visible(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<bool> {
        api(|| Ok(self.state.path_visible(&self.live_path(occurrence.into())?)))
    }

    /// `Occurrence.visibleOpacity`: the root component's opacity times the opacity of
    /// every component along the path (each stored in single precision, unclamped).
    ///
    /// # Errors
    /// Code 2 for an invalid path; otherwise as [`Design::path_indices`].
    pub fn occurrence_visible_opacity(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<f64> {
        api(|| {
            let path = self.live_path(occurrence.into())?;
            let opacity = |c: u64| f64::from(self.state.components[&c].opacity);
            Ok(path
                .iter()
                .map(|o| opacity(self.state.occurrences[o].component))
                .fold(opacity(ROOT), |a, b| a * b))
        })
    }

    /// `Occurrence.transform2` setter: moves this path only, so that its placement in
    /// the root's context becomes `transform`. The change is held as a position override
    /// of the path (combined with any override it had); in a parametric design it is
    /// pending until a snapshot captures it.
    ///
    /// # Errors
    /// Code 3 for a placement that is not rigid or a path not in the root's context;
    /// code 2 for an invalid path.
    pub fn set_occurrence_transform2(
        &mut self,
        occurrence: impl Into<OccurrencePath>,
        transform: Transform,
    ) -> DesignResult<bool> {
        api(|| {
            if !is_rigid(&transform) {
                return Err(DesignError::bad_call(
                    "the placement must be a rigid transformation",
                ));
            }
            let path = self.live_path(occurrence.into())?;
            if self.state.path_context(&path) != Some(ROOT) {
                return Err(DesignError::bad_call(
                    "the occurrence is not seen from the root component",
                ));
            }
            let o = self
                .state
                .override_for(&path, &transform)
                .ok_or_else(|| DesignError::bad_call("the placement cannot be applied"))?;
            self.commit("move", true, vec![Op::SetPathOverride(path, o)])?;
            Ok(true)
        })
    }

    /// The retired `Occurrence.transform` setter: the placement relative to the parent
    /// occurrence. On a native occurrence it is the occurrence's own placement (every
    /// instance of the holding component sees it); on a proxy it is held as a position
    /// override of the path.
    ///
    /// # Errors
    /// Code 3 for a placement that is not rigid; code 2 for an invalid path.
    pub fn set_occurrence_parent_relative_transform(
        &mut self,
        occurrence: impl Into<OccurrencePath>,
        transform: Transform,
    ) -> DesignResult<bool> {
        api(|| {
            if !is_rigid(&transform) {
                return Err(DesignError::bad_call(
                    "the placement must be a rigid transformation",
                ));
            }
            let path = self.live_path(occurrence.into())?;
            let leaf = path[path.len() - 1];
            if path.len() == 1 {
                self.commit(
                    "move",
                    true,
                    vec![Op::SetOccurrenceTransform(leaf, transform)],
                )?;
                return Ok(true);
            }
            let parent = self
                .state
                .path_transform(&path[..path.len() - 1])
                .ok_or_else(|| DesignError::internal("the occurrence path is not valid"))?;
            let wanted = matrix::multiply(&parent, &transform);
            let o = self
                .state
                .override_for(&path, &wanted)
                .ok_or_else(|| DesignError::bad_call("the placement cannot be applied"))?;
            self.commit("move", true, vec![Op::SetPathOverride(path, o)])?;
            Ok(true)
        })
    }

    /// `Occurrence.moveToComponent(target)`: moves the occurrence into the component the
    /// target occurrence places, keeping its placement in their shared context. The
    /// occurrence is replaced by a new one (numbered from its component's counter),
    /// which is returned; in a parametric design one `CutPaste<n>` entry records it.
    ///
    /// # Errors
    /// Code 3 when the target is the occurrence or lies inside it, places the same
    /// component or a component inside the moved one, when the occurrence already lives
    /// in the target's component, or when the two are not in the same context; code 2
    /// for an invalid path or a target inside a referenced design.
    pub fn move_occurrence_to_component(
        &mut self,
        occurrence: impl Into<OccurrencePath>,
        target: impl Into<OccurrencePath>,
    ) -> DesignResult<OccurrencePath> {
        api(|| {
            let path = self.live_path(occurrence.into())?;
            let target = self.live_path(target.into())?;
            let moved = &self.state.occurrences[&path[path.len() - 1]];
            let placed = self.state.occurrences[&target[target.len() - 1]].component;
            if target.starts_with(&path) {
                return Err(DesignError::bad_call(
                    "the target is the occurrence or lies inside it",
                ));
            }
            if placed == moved.component || self.state.contains(moved.component, placed) {
                return Err(DesignError::bad_call(
                    "the target's component lies inside the moved occurrence",
                ));
            }
            if moved.parent == placed {
                return Err(DesignError::bad_call(
                    "the occurrence already lives in the target's component",
                ));
            }
            if self.state.path_context(&path) != self.state.path_context(&target) {
                return Err(DesignError::bad_call(
                    "the occurrence and the target are not in the same context",
                ));
            }
            if self.state.components[&placed].kind.is_read_only()
                || self.state.components[&moved.parent].kind.is_read_only()
            {
                return Err(DesignError::internal(
                    "a referenced design cannot be changed here",
                ));
            }
            let new = self.state.next_index;
            self.commit(
                "move to component",
                true,
                vec![Op::MoveOccurrence {
                    path: path.clone(),
                    target: target.clone(),
                }],
            )
            .map_err(|e| DesignError::bad_call(e.message()))?;
            let mut out = target;
            out.push(new);
            Ok(OccurrencePath {
                design: self.state.uid,
                path: out,
            })
        })
    }

    /// `Component.transformOccurrences(occurrences, transforms, ignoreJoints)`: places
    /// each occurrence (seen from the root) at its placement, as one undo step.
    ///
    /// # Errors
    /// Code 3 for a component other than the root, lists of different lengths, a
    /// placement that is not rigid or an occurrence not seen from the root.
    pub fn transform_occurrences(
        &mut self,
        component: ComponentKey,
        occurrences: &[OccurrencePath],
        transforms: &[Transform],
    ) -> DesignResult<bool> {
        api(|| {
            if self.component_index(component)? != ROOT {
                return Err(DesignError::bad_call(
                    "only the root component transforms occurrences",
                ));
            }
            if occurrences.len() != transforms.len() {
                return Err(DesignError::bad_call(
                    "the occurrence and placement lists differ in length",
                ));
            }
            let mut ops = Vec::with_capacity(occurrences.len());
            for (o, t) in occurrences.iter().zip(transforms) {
                if !is_rigid(t) {
                    return Err(DesignError::bad_call(
                        "the placement must be a rigid transformation",
                    ));
                }
                let path = self.live_path(o.clone())?;
                if self.state.path_context(&path) != Some(ROOT) {
                    return Err(DesignError::bad_call(
                        "the occurrence is not seen from the root component",
                    ));
                }
                ops.push(Op::PlacePath(path, *t));
            }
            self.commit("move", true, ops)
                .map_err(|e| DesignError::bad_call(e.message()))?;
            Ok(true)
        })
    }
}

/// Opens a local design file: a `.f3d` archive or a native design file.
pub(crate) fn open_design_file(path: &Path) -> DesignResult<Design> {
    let is_f3d = path
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("f3d"));
    let doc = if is_f3d {
        Document::import_f3d(path)?
    } else {
        Document::open(path)?
    };
    Design::from_history(*doc.design().seed(), doc.design().history().to_vec())
}
