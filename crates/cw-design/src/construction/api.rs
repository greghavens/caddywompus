//! The construction API of a design: the component collections, `add`, and the members
//! of construction planes, axes and points.

use super::compute::{Mode, Shape};
use super::definition::{Definition, PlaneDef, RefSpec};
use super::entity::{ConstructionKey, ConstructionKind, OriginItem, Target};
use super::geometry::{AxisLine, PlaneFrame, is_rigid};
use super::input::{
    ConstructionAxisInput, ConstructionInput, ConstructionPlaneInput, ConstructionPointInput,
};
use super::messages::{self as m, KeyedMessage};
use super::record::{
    AddConstruction, ConstructionOp, ConstructionRecord, fixed_definition, transform_shape,
};
use crate::components::ROOT;
use crate::design::Design;
use crate::error::{DesignError, DesignResult, ErrorCode, api};
use crate::health::error_or_warning_message;
use crate::journal::{BulbTarget, GroupMember, Op};
use crate::state::{EntryData, State};
use crate::types::{
    ComponentFolder, ComponentKey, EntryKey, HealthState, OccurrencePath, Transform, VisibilityFlag,
};

/// The parent of a construction entity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConstructionParent {
    /// A component (parametric entities, and every entity of a direct design).
    Component(ComponentKey),
    /// The base or form feature that owns an entity without history.
    BaseFeature(EntryKey),
}

impl State {
    /// Whether user entity `index` exists at the marker.
    pub(crate) fn construction_live(&self, index: u64) -> bool {
        let Some(r) = self.construction.records.get(&index) else {
            return false;
        };
        if !self.component_live(r.component) {
            return false;
        }
        if r.parametric && (self.entry(index).is_none() || self.is_rolled_back(index)) {
            return false;
        }
        if let Some(f) = r.base_feature
            && (self.entry(f).is_none() || self.is_rolled_back(f))
        {
            return false;
        }
        if let Some(u) = r.ucs
            && !self.ucs_live(u)
        {
            return false;
        }
        true
    }

    /// The live user entities of a component and kind, in creation order.
    pub(crate) fn user_constructions(&self, component: u64, kind: ConstructionKind) -> Vec<u64> {
        self.construction
            .records
            .iter()
            .filter(|(i, r)| {
                r.component == component
                    && r.kind == kind
                    && r.ucs.is_none()
                    && self.construction_live(**i)
            })
            .map(|(i, _)| *i)
            .collect()
    }
}

/// The undo label of an addition.
const fn add_label(kind: ConstructionKind) -> &'static str {
    match kind {
        ConstructionKind::Plane => "create construction plane",
        ConstructionKind::Axis => "create construction axis",
        ConstructionKind::Point => "create construction point",
    }
}

/// The undo label of a light-bulb switch.
const fn bulb_label(kind: ConstructionKind) -> &'static str {
    match kind {
        ConstructionKind::Plane => "show or hide construction plane",
        ConstructionKind::Axis => "show or hide construction axis",
        ConstructionKind::Point => "show or hide construction point",
    }
}

/// The design-wide display filter of an entity.
const fn display_flag(kind: ConstructionKind, origin: bool) -> VisibilityFlag {
    match (kind, origin) {
        (ConstructionKind::Plane, true) => VisibilityFlag::OriginPlanes,
        (ConstructionKind::Axis, true) => VisibilityFlag::OriginAxes,
        (ConstructionKind::Point, true) => VisibilityFlag::OriginPoints,
        (ConstructionKind::Plane, false) => VisibilityFlag::UserWorkPlanes,
        (ConstructionKind::Axis, false) => VisibilityFlag::UserWorkAxes,
        (ConstructionKind::Point, false) => VisibilityFlag::UserWorkPoints,
    }
}

impl Design {
    // =================================================================== handles

    pub(crate) fn construction_key(
        &self,
        kind: ConstructionKind,
        target: Target,
    ) -> ConstructionKey {
        ConstructionKey {
            design: self.state.uid,
            kind,
            target,
            context: Vec::new(),
        }
    }

    /// Whether a construction handle names an entity that exists at the marker.
    pub(crate) fn construction_key_live(&self, k: &ConstructionKey) -> bool {
        if k.design != self.state.uid {
            return false;
        }
        if !k.context.is_empty() && self.state.path_context(&k.context).is_none() {
            return false;
        }
        match k.target {
            Target::Origin(c, item) => item.kind() == k.kind && self.state.component_live(c),
            Target::User(i) => {
                self.state.construction_live(i)
                    && self
                        .state
                        .construction
                        .records
                        .get(&i)
                        .is_some_and(|r| r.kind == k.kind)
            }
        }
    }

    /// Resolves a handle: another design's handle is code 3, an entity that no longer
    /// exists code 4.
    fn construction_check(&self, k: &ConstructionKey) -> DesignResult<()> {
        if k.design != self.state.uid {
            return Err(DesignError::bad_call(m::OTHER_DESIGN));
        }
        if !self.construction_key_live(k) {
            return Err(DesignError::new(ErrorCode::ObjectDeleted, m::DELETED));
        }
        Ok(())
    }

    pub(super) fn user_index(&self, k: &ConstructionKey) -> DesignResult<Option<u64>> {
        self.construction_check(k)?;
        Ok(k.index())
    }

    /// Whether a construction handle names a user plane placed along a path (its
    /// `creationType` is 6 or 15); origin planes and every other plane are not.
    ///
    /// # Errors
    /// As [`Design::construction_definition`].
    pub(crate) fn plane_along_path(&self, k: &ConstructionKey) -> DesignResult<bool> {
        Ok(match self.user_index(k)? {
            None => false,
            Some(i) => matches!(
                self.record(i)?.definition,
                Definition::Plane(PlaneDef::Path { .. })
            ),
        })
    }

    pub(super) fn record(&self, index: u64) -> DesignResult<&ConstructionRecord> {
        self.state
            .construction
            .records
            .get(&index)
            .ok_or_else(|| DesignError::new(ErrorCode::ObjectDeleted, m::DELETED))
    }

    /// The component a handle's entity belongs to.
    fn key_component(&self, k: &ConstructionKey) -> DesignResult<u64> {
        Ok(match k.target {
            Target::Origin(c, _) => c,
            Target::User(i) => self.record(i)?.component,
        })
    }

    // =================================================================== collections

    /// The entities of a component's collection of a kind
    /// (`Component.constructionPlanes`, `constructionAxes`, `constructionPoints`): the
    /// user planes; the origin X, Y and Z axes then the user axes; the origin point then
    /// the user points.
    ///
    /// # Errors
    /// Code 3 for a component of another design; code 2 for one that no longer exists.
    pub fn constructions(
        &self,
        component: ComponentKey,
        kind: ConstructionKind,
    ) -> DesignResult<Vec<ConstructionKey>> {
        api(|| {
            let c = self.component_index(component)?;
            let mut out: Vec<ConstructionKey> = match kind {
                ConstructionKind::Plane => Vec::new(),
                ConstructionKind::Axis => OriginItem::AXES
                    .iter()
                    .map(|i| self.construction_key(kind, Target::Origin(c, *i)))
                    .collect(),
                ConstructionKind::Point => {
                    vec![self.construction_key(kind, Target::Origin(c, OriginItem::Point))]
                }
            };
            out.extend(
                self.state
                    .user_constructions(c, kind)
                    .into_iter()
                    .map(|i| self.construction_key(kind, Target::User(i))),
            );
            Ok(out)
        })
    }

    /// `count` of a component's construction collection.
    ///
    /// # Errors
    /// As [`Design::constructions`].
    pub fn construction_count(
        &self,
        component: ComponentKey,
        kind: ConstructionKind,
    ) -> DesignResult<usize> {
        Ok(self.constructions(component, kind)?.len())
    }

    /// `item(index)` of a component's construction collection; `None` out of range.
    ///
    /// # Errors
    /// As [`Design::constructions`].
    pub fn construction_item(
        &self,
        component: ComponentKey,
        kind: ConstructionKind,
        index: usize,
    ) -> DesignResult<Option<ConstructionKey>> {
        Ok(self.constructions(component, kind)?.into_iter().nth(index))
    }

    /// `itemByName(name)`: the first entity with exactly this name (case-sensitive).
    ///
    /// # Errors
    /// As [`Design::constructions`].
    pub fn construction_item_by_name(
        &self,
        component: ComponentKey,
        kind: ConstructionKind,
        name: &str,
    ) -> DesignResult<Option<ConstructionKey>> {
        let all = self.constructions(component, kind)?;
        Ok(all
            .into_iter()
            .find(|k| self.construction_name(k).is_ok_and(|n| n == name)))
    }

    /// An origin entity of a component (`xYConstructionPlane`, `xConstructionAxis`,
    /// `originConstructionPoint` and their siblings).
    ///
    /// # Errors
    /// As [`Design::constructions`].
    pub fn origin_construction(
        &self,
        component: ComponentKey,
        item: OriginItem,
    ) -> DesignResult<ConstructionKey> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self.construction_key(item.kind(), Target::Origin(c, item)))
        })
    }

    // =================================================================== inputs

    fn new_input<S>(
        &self,
        component: ComponentKey,
        occurrence: Option<OccurrencePath>,
    ) -> DesignResult<ConstructionInput<S>> {
        let c = self.component_index(component)?;
        if let Some(o) = &occurrence {
            self.path_indices(o)
                .map_err(|_| DesignError::bad_call(m::invalid_argument("occurrence")))?;
        }
        Ok(ConstructionInput::new(self.state.uid, c, occurrence))
    }

    /// `ConstructionPlanes.createInput(occurrenceForCreation)`.
    ///
    /// # Errors
    /// Code 3 for a component or occurrence of another design or one that no longer
    /// exists.
    pub fn create_construction_plane_input(
        &self,
        component: ComponentKey,
        occurrence: Option<OccurrencePath>,
    ) -> DesignResult<ConstructionPlaneInput> {
        api(|| self.new_input(component, occurrence))
    }

    /// `ConstructionAxes.createInput(occurrenceForCreation)`.
    ///
    /// # Errors
    /// As [`Design::create_construction_plane_input`].
    pub fn create_construction_axis_input(
        &self,
        component: ComponentKey,
        occurrence: Option<OccurrencePath>,
    ) -> DesignResult<ConstructionAxisInput> {
        api(|| self.new_input(component, occurrence))
    }

    /// `ConstructionPoints.createInput(occurrenceForCreation)`.
    ///
    /// # Errors
    /// As [`Design::create_construction_plane_input`].
    pub fn create_construction_point_input(
        &self,
        component: ComponentKey,
        occurrence: Option<OccurrencePath>,
    ) -> DesignResult<ConstructionPointInput> {
        api(|| self.new_input(component, occurrence))
    }

    // =================================================================== add

    /// `ConstructionPlanes.add(input)`.
    ///
    /// # Errors
    /// Code 3 for an input of another design, an input with no definition, a fixed plane
    /// or transient input in a parametric design, a target feature that is not being
    /// edited, or inputs that do not define a plane (with the request's message).
    pub fn add_construction_plane(
        &mut self,
        input: &ConstructionPlaneInput,
    ) -> DesignResult<ConstructionKey> {
        api(|| {
            let setting = self.input_setting(input)?;
            let def = self.plane_definition(setting)?;
            self.add_construction(input, def)
        })
    }

    /// `ConstructionAxes.add(input)`.
    ///
    /// # Errors
    /// As [`Design::add_construction_plane`].
    pub fn add_construction_axis(
        &mut self,
        input: &ConstructionAxisInput,
    ) -> DesignResult<ConstructionKey> {
        api(|| {
            let setting = self.input_setting(input)?;
            let def = self.axis_definition(setting)?;
            self.add_construction(input, def)
        })
    }

    /// `ConstructionPoints.add(input)`.
    ///
    /// # Errors
    /// As [`Design::add_construction_plane`].
    pub fn add_construction_point(
        &mut self,
        input: &ConstructionPointInput,
    ) -> DesignResult<ConstructionKey> {
        api(|| {
            let setting = self.input_setting(input)?;
            let def = self.point_definition(setting)?;
            self.add_construction(input, def)
        })
    }

    fn input_setting<'a, S>(&self, input: &'a ConstructionInput<S>) -> DesignResult<&'a S> {
        if input.design != self.state.uid {
            return Err(DesignError::bad_call(m::invalid_argument("input")));
        }
        input
            .setting
            .as_ref()
            .ok_or_else(|| DesignError::bad_call(m::NO_DEFINITION))
    }

    /// Whether an entry is a base or form feature of this design.
    pub(crate) fn is_base_or_form_feature(&self, key: EntryKey) -> bool {
        key.design == self.state.uid
            && matches!(
                self.state.entry(key.index).map(|e| &e.data),
                Some(EntryData::Feature {
                    class: cw_features::FeatureClass::BaseFeature | cw_features::FeatureClass::Form,
                    ..
                })
            )
    }

    /// The occurrence path an input's creation occurrence names.
    fn creation_path(&self, occurrence: Option<&OccurrencePath>) -> DesignResult<Vec<u64>> {
        match occurrence {
            None => Ok(Vec::new()),
            Some(o) => self
                .path_indices(o)
                .map_err(|_| DesignError::bad_call(m::invalid_argument("occurrence"))),
        }
    }

    fn add_construction<S>(
        &mut self,
        input: &ConstructionInput<S>,
        def: Definition,
    ) -> DesignResult<ConstructionKey> {
        let kind = def.kind();
        let component = input.component;
        if !self.state.component_live(component) {
            return Err(DesignError::bad_call(m::ENVIRONMENT));
        }
        if self.state.components[&component].kind.is_read_only() {
            return Err(DesignError::bad_call(m::ENVIRONMENT));
        }
        let base_feature = match input.target {
            Some(f) => {
                if !self.is_base_or_form_feature(f) {
                    return Err(DesignError::bad_call(m::TARGET_FEATURE));
                }
                if !self.state.feature_editing(f.index) {
                    return Err(DesignError::bad_call(m::TARGET_NOT_EDITING));
                }
                Some(f.index)
            }
            None => None,
        };
        let parametric = self.state.parametric() && base_feature.is_none();
        if parametric {
            check_parametric_inputs(&def)?;
        }
        let creation_path = self.creation_path(input.creation_occurrence.as_ref())?;
        let to_target = if creation_path.is_empty() {
            None
        } else {
            self.state
                .path_transform(&creation_path)
                .and_then(|t| crate::matrix::inverse(&t))
        };
        self.check_request(&def)?;
        // The direct request runs first, in every design: its failure fails the call.
        let shape = self
            .state
            .evaluate_definition(&def, to_target.as_ref(), Mode::Direct)
            .map_err(request_failure)?;
        let index = self.state.next_index;
        let definition = if parametric {
            let mut def = def;
            self.state.fix_angle_frame(&mut def, to_target.as_ref());
            def
        } else {
            fixed_definition(shape)
        };
        self.commit(
            add_label(kind),
            true,
            vec![Op::Construction(ConstructionOp::Add(Box::new(
                AddConstruction {
                    component,
                    definition,
                    base_feature,
                    extended: input.extended,
                    creation_path,
                },
            )))],
        )?;
        if parametric {
            self.withdraw_failed_compute(index)?;
        }
        Ok(self.construction_key(kind, Target::User(index)))
    }

    /// The design-capture request creates or changes the feature and computes it; a
    /// compute of entry `index` that fails withdraws the last transaction and fails the
    /// call with the compute's message.
    pub(super) fn withdraw_failed_compute(&mut self, index: u64) -> DesignResult<()> {
        let failed = self.state.results.get(&index).and_then(|r| {
            r.statuses
                .iter()
                .find(|s| s.severity == crate::health::Severity::Error)
                .cloned()
        });
        if let Some(status) = failed {
            self.retract_last()?;
            let text = m::text(&status.identifier)
                .unwrap_or("the construction feature could not be computed");
            return Err(DesignError::bad_call(text));
        }
        Ok(())
    }

    /// The checks a request makes on its inputs beyond the geometric rule.
    fn check_request(&self, def: &Definition) -> DesignResult<()> {
        if let Definition::Plane(PlaneDef::AtAngle {
            linear,
            planar: Some(reference),
            ..
        }) = def
        {
            let (Some(line), Some(r)) = (
                self.state.resolve_ref(linear, None).and_then(|g| g.line()),
                self.state.resolve_ref(reference, None),
            ) else {
                return Ok(());
            };
            let d = line.d();
            if let Some(p) = r.plane() {
                if super::geometry::parallel(p.n(), d, super::geometry::VECTOR_TOLERANCE) {
                    return Err(DesignError::bad_call(m::ANGLE_REFERENCE_PERPENDICULAR));
                }
            } else if let Some(l) = r.line() {
                if super::geometry::parallel(l.d(), d, super::geometry::VECTOR_TOLERANCE) {
                    return Err(DesignError::bad_call(m::ANGLE_REFERENCE_PARALLEL));
                }
            } else if let Some(p) = r.point()
                && line.distance_to(p) <= super::geometry::POINT_TOLERANCE
            {
                return Err(DesignError::bad_call(m::ANGLE_REFERENCE_COLLINEAR));
            }
        }
        Ok(())
    }

    // =================================================================== members

    /// The geometry of an entity in its assembly context.
    fn shape_in_context(&self, k: &ConstructionKey) -> DesignResult<Shape> {
        self.construction_check(k)?;
        let shape = self
            .state
            .target_shape(k.target)
            .ok_or_else(|| DesignError::internal("the construction entity has no geometry"))?;
        if k.context.is_empty() {
            return Ok(shape);
        }
        let t = self
            .state
            .path_transform(&k.context)
            .ok_or_else(|| DesignError::internal("the occurrence path is not valid"))?;
        Ok(transform_shape(&shape, &t))
    }

    /// `ConstructionPlane.geometry`.
    ///
    /// # Errors
    /// Code 3 for a handle of another design or another kind; code 4 for an entity that
    /// no longer exists.
    pub fn construction_plane_geometry(&self, k: &ConstructionKey) -> DesignResult<PlaneFrame> {
        api(|| match self.shape_in_context(k)? {
            Shape::Plane(f) => Ok(f),
            _ => Err(DesignError::bad_call(
                "the entity is not a construction plane",
            )),
        })
    }

    /// `ConstructionAxis.geometry`.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_axis_geometry(&self, k: &ConstructionKey) -> DesignResult<AxisLine> {
        api(|| match self.shape_in_context(k)? {
            Shape::Axis(a) => Ok(a),
            _ => Err(DesignError::bad_call(
                "the entity is not a construction axis",
            )),
        })
    }

    /// `ConstructionPoint.geometry`.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_point_geometry(&self, k: &ConstructionKey) -> DesignResult<[f64; 3]> {
        api(|| match self.shape_in_context(k)? {
            Shape::Point(p) => Ok(p),
            _ => Err(DesignError::bad_call(
                "the entity is not a construction point",
            )),
        })
    }

    /// `isValid`: whether the entity exists at the marker.
    #[must_use]
    pub fn construction_is_valid(&self, k: &ConstructionKey) -> bool {
        self.construction_key_live(k)
    }

    /// `name`.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_name(&self, k: &ConstructionKey) -> DesignResult<String> {
        api(|| {
            self.construction_check(k)?;
            Ok(match k.target {
                Target::Origin(_, item) => item.name().to_owned(),
                Target::User(i) => self.record(i)?.name.clone(),
            })
        })
    }

    /// Sets `name` (an undoable rename).
    ///
    /// # Errors
    /// Code 3 for an origin entity or an empty name; otherwise as
    /// [`Design::construction_plane_geometry`].
    pub fn set_construction_name(&mut self, k: &ConstructionKey, name: &str) -> DesignResult<bool> {
        api(|| {
            let Some(i) = self.user_index(k)? else {
                return Err(DesignError::bad_call("an origin entity cannot be renamed"));
            };
            if self.record(i)?.ucs.is_some() {
                return Err(DesignError::internal(
                    "the entities of a user coordinate system cannot be renamed",
                ));
            }
            if name.is_empty() {
                return Err(DesignError::bad_call("the name must not be empty"));
            }
            let op = if self.record(i)?.parametric {
                Op::RenameEntry(i, name.to_owned())
            } else {
                Op::Construction(ConstructionOp::Rename(i, name.to_owned()))
            };
            self.commit("rename", true, vec![op])?;
            Ok(true)
        })
    }

    /// `isParametric`: whether the entity is a timeline feature.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_is_parametric(&self, k: &ConstructionKey) -> DesignResult<bool> {
        api(|| {
            Ok(match self.user_index(k)? {
                Some(i) => {
                    let r = self.record(i)?;
                    // The entities of a coordinate system follow its feature.
                    r.parametric
                        || r.ucs.is_some_and(|u| {
                            self.state
                                .construction
                                .ucs
                                .records
                                .get(&u)
                                .is_some_and(|s| s.parametric)
                        })
                }
                None => false,
            })
        })
    }

    /// `isDeletable`: false for origin entities and the entities a user coordinate
    /// system owns.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_is_deletable(&self, k: &ConstructionKey) -> DesignResult<bool> {
        api(|| {
            Ok(match self.user_index(k)? {
                Some(i) => !k.is_proxy() && self.record(i)?.ucs.is_none(),
                None => false,
            })
        })
    }

    /// `deleteMe`. A parametric entity's timeline feature goes; the entities that use
    /// it keep their last geometry with a warning.
    ///
    /// # Errors
    /// Code 3 for an origin entity or an entity a user coordinate system owns; otherwise
    /// as [`Design::construction_plane_geometry`].
    pub fn delete_construction(&mut self, k: &ConstructionKey) -> DesignResult<bool> {
        api(|| {
            let Some(i) = self.user_index(k)? else {
                return Err(DesignError::bad_call(m::ORIGIN_NOT_DELETABLE));
            };
            let r = self.record(i)?;
            if r.ucs.is_some() {
                return Err(DesignError::bad_call(m::UCS_OWNED));
            }
            let op = if r.parametric {
                Op::DeleteEntries(vec![i])
            } else {
                Op::Construction(ConstructionOp::Delete(i))
            };
            self.commit("delete", true, vec![op])?;
            Ok(true)
        })
    }

    /// `isLightBulbOn`.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_light_bulb(&self, k: &ConstructionKey) -> DesignResult<bool> {
        api(|| {
            self.construction_check(k)?;
            Ok(match k.target {
                Target::Origin(c, item) => self.state.origin_bulb(c, item),
                Target::User(i) => self.record(i)?.light_bulb,
            })
        })
    }

    /// Sets `isLightBulbOn` (an undoable change).
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn set_construction_light_bulb(
        &mut self,
        k: &ConstructionKey,
        on: bool,
    ) -> DesignResult<bool> {
        api(|| {
            self.construction_check(k)?;
            let op = match k.target {
                Target::Origin(c, item) => {
                    Op::Construction(ConstructionOp::SetOriginBulb(c, item, on))
                }
                Target::User(i) => Op::SetLightBulbs(vec![(BulbTarget::Construction(i), on)]),
            };
            self.commit(bulb_label(k.kind), true, vec![op])?;
            Ok(true)
        })
    }

    /// `isVisible`: the entity's light bulb, its component's construction folder (the
    /// origin folder for origin entities), the design's display filter of its kind, the
    /// browser groups that hold it, the owning coordinate system and the occurrences on
    /// the way to it.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_is_visible(&self, k: &ConstructionKey) -> DesignResult<bool> {
        api(|| {
            self.construction_check(k)?;
            let component = self.key_component(k)?;
            let (bulb, origin, folder) = match k.target {
                Target::Origin(c, item) => (
                    self.state.origin_bulb(c, item),
                    true,
                    ComponentFolder::Origin,
                ),
                Target::User(i) => (
                    self.record(i)?.light_bulb,
                    false,
                    ComponentFolder::Construction,
                ),
            };
            let folder_on = self
                .state
                .components
                .get(&component)
                .is_some_and(|c| c.folder_bulb(folder));
            let filter = self.state.visibility[display_flag(k.kind, origin) as usize];
            let groups = match k.target {
                Target::User(i) => self.state.enclosing_groups_on(GroupMember::Construction(i)),
                Target::Origin(..) => true,
            };
            let ucs = match k.target {
                Target::User(i) => self.record(i)?.ucs.is_none_or(|u| self.state.ucs_bulb(u)),
                Target::Origin(..) => true,
            };
            let path = if k.context.is_empty() {
                self.state.first_path_to(component)
            } else {
                Some(k.context.clone())
            };
            let path_on = path.is_some_and(|p| self.state.path_visible(&p));
            Ok(bulb && folder_on && filter && groups && ucs && path_on)
        })
    }

    /// `healthState`: a parametric entity reports its feature's health; every other
    /// entity is healthy.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_health_state(&self, k: &ConstructionKey) -> DesignResult<HealthState> {
        api(|| {
            Ok(match self.user_index(k)? {
                Some(i) if self.record(i)?.parametric => self.state.entry_health(i),
                _ => HealthState::HealthyFeatureHealthState,
            })
        })
    }

    /// `errorOrWarningMessage`: empty unless the health is a warning or an error.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_error_or_warning_message(
        &self,
        k: &ConstructionKey,
    ) -> DesignResult<String> {
        api(|| {
            let Some(i) = self.user_index(k)? else {
                return Ok(String::new());
            };
            if !self.record(i)?.parametric {
                return Ok(String::new());
            }
            let statuses = self
                .state
                .results
                .get(&i)
                .map(|r| r.statuses.clone())
                .unwrap_or_default();
            Ok(error_or_warning_message(
                self.state.entry_health(i),
                &statuses,
                self.message_catalog(),
            ))
        })
    }

    /// `timelineObject`: the feature's timeline entry, `None` without history.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_timeline_object(
        &self,
        k: &ConstructionKey,
    ) -> DesignResult<Option<EntryKey>> {
        api(|| {
            Ok(match self.user_index(k)? {
                Some(i) if self.record(i)?.parametric => Some(self.state.entry_key(i)),
                _ => None,
            })
        })
    }

    /// `baseFeature`: the base or form feature that owns the entity, if any.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_base_feature(&self, k: &ConstructionKey) -> DesignResult<Option<EntryKey>> {
        api(|| {
            Ok(match self.user_index(k)? {
                Some(i) => self
                    .record(i)?
                    .base_feature
                    .map(|f| self.state.entry_key(f)),
                None => None,
            })
        })
    }

    /// `parent`: the base or form feature that owns the entity, else its component.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_parent(&self, k: &ConstructionKey) -> DesignResult<ConstructionParent> {
        api(|| {
            if let Some(f) = self.construction_base_feature(k)? {
                return Ok(ConstructionParent::BaseFeature(f));
            }
            Ok(ConstructionParent::Component(
                self.construction_component(k)?,
            ))
        })
    }

    /// `component`.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_component(&self, k: &ConstructionKey) -> DesignResult<ComponentKey> {
        api(|| {
            self.construction_check(k)?;
            Ok(self.component_key(self.key_component(k)?))
        })
    }

    /// `ConstructionPlane.transform`: the plane's placement (origin as translation, U,
    /// V and normal as columns) in its assembly context.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_plane_transform(&self, k: &ConstructionKey) -> DesignResult<Transform> {
        Ok(self.construction_plane_geometry(k)?.as_transform())
    }

    /// Sets `ConstructionPlane.transform` (planes without history only; the matrix must
    /// be a rigid placement).
    ///
    /// # Errors
    /// Code 3 for a parametric or origin plane or a matrix that is not rigid.
    pub fn set_construction_plane_transform(
        &mut self,
        k: &ConstructionKey,
        t: &Transform,
    ) -> DesignResult<bool> {
        api(|| {
            let i = self
                .user_index(k)?
                .ok_or_else(|| DesignError::bad_call(m::TRANSFORM_READ_ONLY))?;
            let r = self.record(i)?;
            if r.kind != ConstructionKind::Plane {
                return Err(DesignError::bad_call(
                    "the entity is not a construction plane",
                ));
            }
            if r.parametric {
                return Err(DesignError::bad_call(m::TRANSFORM_READ_ONLY));
            }
            if !is_rigid(t) {
                return Err(DesignError::bad_call(m::TRANSFORM_NOT_RIGID));
            }
            let mut frame = PlaneFrame::from_transform(t)
                .ok_or_else(|| DesignError::bad_call(m::TRANSFORM_NOT_RIGID))?;
            if !k.context.is_empty() {
                let back = self
                    .state
                    .path_transform(&k.context)
                    .and_then(|p| crate::matrix::inverse(&p))
                    .ok_or_else(|| DesignError::internal("the occurrence path is not valid"))?;
                frame = frame.transformed(&back);
            }
            self.commit(
                "transform construction plane",
                true,
                vec![Op::Construction(ConstructionOp::SetFixed {
                    index: i,
                    definition: Box::new(Definition::Plane(PlaneDef::ByPlane(frame))),
                })],
            )?;
            Ok(true)
        })
    }

    /// `ConstructionPlane.displayBounds` (min U, min V, max U, max V in the plane's own
    /// frame): the bounds set on the plane, else the default display size.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_display_bounds(&self, k: &ConstructionKey) -> DesignResult<[f64; 4]> {
        api(|| {
            self.construction_check(k)?;
            if k.kind != ConstructionKind::Plane {
                return Err(DesignError::bad_call(
                    "the entity is not a construction plane",
                ));
            }
            Ok(match k.target {
                Target::User(i) => self.record(i)?.bounds.unwrap_or(DEFAULT_BOUNDS),
                Target::Origin(c, item) => self
                    .state
                    .construction
                    .origin_bounds
                    .get(&(c, item))
                    .copied()
                    .unwrap_or(DEFAULT_BOUNDS),
            })
        })
    }

    /// Sets `ConstructionPlane.displayBounds` (display only; saved with the design; the
    /// extension setting is left as it is).
    ///
    /// # Errors
    /// Code 3 for an entity that is not a plane or bounds that are not finite or are
    /// inverted. Origin planes keep their bounds per component.
    pub fn set_construction_display_bounds(
        &mut self,
        k: &ConstructionKey,
        bounds: Option<[f64; 4]>,
    ) -> DesignResult<bool> {
        api(|| {
            let Some(b) = bounds else {
                return Err(DesignError::bad_call(m::invalid_argument("boundingbox")));
            };
            if b.iter().any(|v| !v.is_finite()) || b[0] > b[2] || b[1] > b[3] {
                return Err(DesignError::bad_call(m::invalid_argument("boundingbox")));
            }
            if k.kind != ConstructionKind::Plane {
                return Err(DesignError::bad_call(
                    "the entity is not a construction plane",
                ));
            }
            let op = match self.user_index(k)? {
                Some(i) => ConstructionOp::SetBounds(i, b),
                None => {
                    let Target::Origin(c, item) = k.target else {
                        return Err(DesignError::internal(
                            "an origin handle without an origin item",
                        ));
                    };
                    ConstructionOp::SetOriginBounds(c, item, b)
                }
            };
            self.commit(
                "change construction plane size",
                true,
                vec![Op::Construction(op)],
            )?;
            Ok(true)
        })
    }

    /// `isExtended`.
    ///
    /// # Errors
    /// As [`Design::construction_plane_geometry`].
    pub fn construction_is_extended(&self, k: &ConstructionKey) -> DesignResult<bool> {
        api(|| {
            Ok(match self.user_index(k)? {
                Some(i) => self.record(i)?.extended,
                None => false,
            })
        })
    }

    /// Sets `isExtended` (parametric planes and axes only).
    ///
    /// # Errors
    /// Code 3 for a point, an origin entity or an entity without history.
    pub fn set_construction_is_extended(
        &mut self,
        k: &ConstructionKey,
        on: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let message = match k.kind {
                ConstructionKind::Plane => m::EXTENDED_PLANES,
                ConstructionKind::Axis => m::EXTENDED_AXES,
                ConstructionKind::Point => {
                    return Err(DesignError::bad_call(
                        "construction points have no isExtended",
                    ));
                }
            };
            let i = self
                .user_index(k)?
                .ok_or_else(|| DesignError::bad_call(message))?;
            if !self.record(i)?.parametric {
                return Err(DesignError::bad_call(message));
            }
            let label = match k.kind {
                ConstructionKind::Plane => "extend construction plane",
                _ => "extend construction axis",
            };
            self.commit(
                label,
                true,
                vec![Op::Construction(ConstructionOp::SetExtended(i, on))],
            )?;
            Ok(true)
        })
    }

    /// `createForAssemblyContext(occurrence)`: the entity seen through an occurrence.
    ///
    /// # Errors
    /// Code 3 for a proxy, an occurrence of another design or one that does not place
    /// the entity's component.
    pub fn construction_create_for_assembly_context(
        &self,
        k: &ConstructionKey,
        occurrence: &OccurrencePath,
    ) -> DesignResult<ConstructionKey> {
        api(|| {
            self.construction_check(k)?;
            if k.is_proxy() {
                return Err(DesignError::bad_call("the entity is already a proxy"));
            }
            let path = self.path_indices(occurrence)?;
            let component = self.key_component(k)?;
            let last = *path
                .last()
                .ok_or_else(|| DesignError::bad_call("the occurrence is null"))?;
            if self.state.occurrences.get(&last).map(|o| o.component) != Some(component) {
                return Err(DesignError::bad_call(
                    "the occurrence does not reference the entity's component",
                ));
            }
            Ok(ConstructionKey {
                context: path,
                ..k.clone()
            })
        })
    }

    // =================================================================== base and form features

    /// `startEdit` of a base or form feature: construction inputs that target it can be
    /// added while it is edited.
    ///
    /// # Errors
    /// Code 3 for an entry that is not a base or form feature.
    pub fn start_edit(&mut self, feature: EntryKey) -> DesignResult<bool> {
        api(|| {
            if !self.is_base_or_form_feature(feature) {
                return Err(DesignError::bad_call(
                    "the object is not a base or form feature",
                ));
            }
            self.commit(
                "edit feature",
                false,
                vec![Op::Construction(ConstructionOp::SetFeatureEditing {
                    entry: feature.index,
                    editing: true,
                })],
            )?;
            Ok(true)
        })
    }

    /// `finishEdit` of a base or form feature.
    ///
    /// # Errors
    /// Code 3 for an entry that is not a base or form feature, and for a form feature
    /// that is not being edited.
    pub fn finish_edit(&mut self, feature: EntryKey) -> DesignResult<bool> {
        api(|| {
            if !self.is_base_or_form_feature(feature) {
                return Err(DesignError::bad_call(
                    "the object is not a base or form feature",
                ));
            }
            self.commit(
                "finish feature edit",
                false,
                vec![Op::Construction(ConstructionOp::SetFeatureEditing {
                    entry: feature.index,
                    editing: false,
                })],
            )?;
            Ok(true)
        })
    }

    /// Whether a base or form feature is being edited.
    ///
    /// # Errors
    /// Code 3 for an entry that is not a base or form feature.
    pub fn is_editing(&self, feature: EntryKey) -> DesignResult<bool> {
        api(|| {
            if !self.is_base_or_form_feature(feature) {
                return Err(DesignError::bad_call(
                    "the object is not a base or form feature",
                ));
            }
            Ok(self.state.feature_editing(feature.index))
        })
    }
}

/// The default display bounds of a plane (min U, min V, max U, max V, cm).
pub const DEFAULT_BOUNDS: [f64; 4] = [-5.0, -5.0, 5.0, 5.0];

/// The message of a failed request.
pub(super) fn request_failure(k: KeyedMessage) -> DesignError {
    DesignError::bad_call(k.text)
}

/// A parametric design takes no transient plane, line or point and no fixed definition.
pub(super) fn check_parametric_inputs(def: &Definition) -> DesignResult<()> {
    let message = |kind: ConstructionKind| match kind {
        ConstructionKind::Plane => m::PLANE_INPUT_PARAMETRIC,
        ConstructionKind::Axis => m::LINE_INPUT_PARAMETRIC,
        ConstructionKind::Point => m::POINT_INPUT_PARAMETRIC,
    };
    if def.is_fixed() {
        return Err(DesignError::bad_call(message(def.kind())));
    }
    fn transient(r: &RefSpec) -> Option<ConstructionKind> {
        match r {
            RefSpec::Plane(_) => Some(ConstructionKind::Plane),
            RefSpec::Line(_) => Some(ConstructionKind::Axis),
            RefSpec::Point(_) => Some(ConstructionKind::Point),
            RefSpec::Path(ms) => ms.iter().find_map(transient),
            RefSpec::Snap(s) => transient(&s.host),
            _ => None,
        }
    }
    if let Some(kind) = def.refs().into_iter().find_map(transient) {
        return Err(DesignError::bad_call(message(kind)));
    }
    Ok(())
}

impl State {
    /// The light bulb of an origin entity of a component.
    pub(crate) fn origin_bulb(&self, component: u64, item: OriginItem) -> bool {
        self.construction
            .origin_bulbs
            .get(&(component, item))
            .copied()
            .unwrap_or(true)
    }
}

#[allow(dead_code)]
const fn root() -> u64 {
    ROOT
}
