//! The design-side store of construction entities and how the state creates, recomputes,
//! changes and removes them.
//!
//! Every user construction entity has a design-local index from the design's one index
//! counter. A parametric entity's index is also its timeline entry; an entity without
//! history (a direct design, a base or form feature, the entities a user coordinate
//! system owns) has no entry and keeps the geometry it was made with in a fixed
//! definition.
//!
//! Geometry is kept in the space of the component that owns the entity.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use super::compute::{self, Geo, Mode, Shape};
use super::definition::{AxisDef, Definition, PlaneDef, PointDef, RefSpec, SlotUnit, Value};
use super::entity::{ConstructionKind, OriginItem, SnapPointType, Target};
use super::geometry::{self, AxisLine, CurveGeometry, PlaneFrame};
use super::messages::{self as m, KeyedMessage};
use crate::error::{DesignError, DesignResult};
use crate::events::DesignEvent;
use crate::health::ComputeStatus;
use crate::matrix;
use crate::params::request_error;
use crate::recompute::{ComputeOutput, DEP_INPUT};
use crate::state::{Dependency, EntryData, Node, State};
use crate::types::Transform;

/// One user construction entity.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ConstructionRecord {
    /// The kind.
    pub kind: ConstructionKind,
    /// The owning component.
    pub component: u64,
    /// The name.
    pub name: String,
    /// The definition: references and model parameters for a parametric entity, a fixed
    /// definition for an entity without history.
    pub definition: Definition,
    /// Whether the entity is a timeline feature.
    pub parametric: bool,
    /// The base or form feature entry that owns an entity without history made while it
    /// was edited.
    pub base_feature: Option<u64>,
    /// The user coordinate system that owns the entity.
    pub ucs: Option<u64>,
    /// The light bulb.
    pub light_bulb: bool,
    /// Whether the entity is shown at viewport size.
    pub extended: bool,
    /// The display bounds of a plane in its own frame (min U, min V, max U, max V).
    pub bounds: Option<[f64; 4]>,
    /// The occurrence path the entity was created through (inputs are mapped through
    /// it when they are seen through occurrences).
    pub creation_path: Vec<u64>,
    /// The last good geometry.
    pub shape: Option<Shape>,
}

/// The creation of a construction entity, as the history records it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AddConstruction {
    /// The owning component.
    pub component: u64,
    /// The definition. Values are expressions or reals; a parametric creation turns
    /// each into a model parameter.
    pub definition: Definition,
    /// The base or form feature that owns the entity (no timeline entry).
    pub base_feature: Option<u64>,
    /// Whether the entity is shown at viewport size.
    pub extended: bool,
    /// The occurrence path of the creation occurrence.
    pub creation_path: Vec<u64>,
}

/// The construction operations of the history.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ConstructionOp {
    /// Creates an entity.
    Add(Box<AddConstruction>),
    /// Replaces the references and values of a parametric entity's definition.
    Redefine {
        /// The entity.
        index: u64,
        /// The new definition (values as expressions or reals).
        definition: Box<Definition>,
    },
    /// Replaces the fixed definition of an entity without history.
    SetFixed {
        /// The entity.
        index: u64,
        /// The new fixed definition.
        definition: Box<Definition>,
    },
    /// Renames an entity.
    Rename(u64, String),
    /// Switches the light bulb of an origin entity of a component.
    SetOriginBulb(u64, OriginItem, bool),
    /// Sets the display bounds of an origin plane of a component.
    SetOriginBounds(u64, OriginItem, [f64; 4]),
    /// Creates a user coordinate system and its seven entities.
    AddUcs(Box<super::ucs::AddUcs>),
    /// Replaces the geometry and axis entities of a parametric coordinate system (its
    /// value parameters stay).
    RedefineUcs {
        /// The coordinate system.
        index: u64,
        /// The new definition.
        definition: Box<super::ucs::UcsDef>,
    },
    /// Renames a coordinate system without history.
    RenameUcs(u64, String),
    /// Switches a coordinate system's light bulb.
    SetUcsBulb(u64, bool),
    /// Deletes a coordinate system without history with its entities.
    DeleteUcs(u64),
    /// Switches an entity's viewport-size display.
    SetExtended(u64, bool),
    /// Sets a plane's display bounds.
    SetBounds(u64, [f64; 4]),
    /// Deletes an entity without history.
    Delete(u64),
    /// Enters or leaves the edit state of a base or form feature.
    SetFeatureEditing {
        /// The feature's entry.
        entry: u64,
        /// The new state.
        editing: bool,
    },
}

/// The design's construction store.
#[derive(Clone, Debug, Default)]
pub(crate) struct ConstructionStore {
    /// The user construction entities by index.
    pub records: BTreeMap<u64, ConstructionRecord>,
    /// The last number used in the default names, per component and kind (plane, axis,
    /// point, user coordinate system).
    pub counters: BTreeMap<(u64, usize), u64>,
    /// The light bulbs of origin entities that were switched, per component.
    pub origin_bulbs: BTreeMap<(u64, OriginItem), bool>,
    /// The display bounds of origin planes that were set, per component.
    pub origin_bounds: BTreeMap<(u64, OriginItem), [f64; 4]>,
    /// The extra model parameters of parametric entities (role and parameter index), in
    /// creation order: the zero extra offset most planes take and the arc length of a
    /// perpendicular plane.
    pub extras: BTreeMap<u64, Vec<(&'static str, u64)>>,
    /// The user coordinate systems.
    pub ucs: super::ucs::UcsStore,
}

/// The role of the offset of a plane from its reference.
pub(crate) const ALONG_DISTANCE: &str = "AlongDistance";
/// The role of the extra offset along a plane's normal (and of a to-object offset).
pub(crate) const EXTRA_OFFSET: &str = "ExtraOffset";
/// The role of an angle.
pub(crate) const ROTATE_ANGLE: &str = "RotateAngle";
/// The role of a distance along a path.
pub(crate) const PATH_DISTANCE: &str = "PathDistance";
/// The role of the distance of a perpendicular plane.
pub(crate) const DISTANCE: &str = "Distance";
/// The role of the arc length of a perpendicular plane on a curved face.
pub(crate) const ARC_LENGTH: &str = "ArcLength";

/// One model parameter a parametric definition creates: its role, unit kind and the value
/// slot it carries (`None` for a parameter that starts at zero).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PlannedParameter {
    /// The role.
    pub role: &'static str,
    /// The unit kind.
    pub unit: SlotUnit,
    /// The value slot, in the order of [`Definition::values`].
    pub slot: Option<usize>,
}

const fn planned(role: &'static str, unit: SlotUnit, slot: Option<usize>) -> PlannedParameter {
    PlannedParameter { role, unit, slot }
}

/// The model parameters a parametric definition creates, in creation order.
pub(crate) fn parameter_plan(def: &Definition) -> Vec<PlannedParameter> {
    use SlotUnit::{Angle, Length};
    let extra = planned(EXTRA_OFFSET, Length, None);
    match def {
        Definition::Plane(p) => match p {
            PlaneDef::Offset { .. } => vec![planned(ALONG_DISTANCE, Length, Some(0)), extra],
            PlaneDef::OffsetThroughPoint { .. } => {
                vec![planned(ALONG_DISTANCE, Length, None), extra]
            }
            PlaneDef::AtAngle { .. }
            | PlaneDef::AtAngleOnCurvedFace { .. }
            | PlaneDef::Tangent { .. } => {
                vec![planned(ROTATE_ANGLE, Angle, Some(0)), extra]
            }
            PlaneDef::Path {
                to_object: Some(_), ..
            } => vec![planned(EXTRA_OFFSET, Length, Some(1))],
            PlaneDef::Path { distance_type, .. } => vec![
                planned(PATH_DISTANCE, path_slot_unit(*distance_type), Some(0)),
                extra,
            ],
            PlaneDef::Perpendicular { distance, .. } => vec![
                planned(DISTANCE, Length, distance.as_ref().map(|_| 0)),
                planned(ARC_LENGTH, Length, None),
            ],
            PlaneDef::ThreePoints { .. }
            | PlaneDef::TwoEdges { .. }
            | PlaneDef::TangentAtPoint { .. } => {
                vec![extra]
            }
            PlaneDef::Midplane { .. } | PlaneDef::ByPlane(_) => Vec::new(),
        },
        Definition::Point(PointDef::Path { distance_type, .. }) => {
            vec![planned(
                PATH_DISTANCE,
                path_slot_unit(*distance_type),
                Some(0),
            )]
        }
        _ => Vec::new(),
    }
}

/// The internal unit of a construction role the feature layer's table does not list as
/// the unit it takes (an angle is kept in radians).
pub(crate) fn role_internal_unit(role: &str) -> Option<&'static str> {
    (role == ROTATE_ANGLE).then_some("rad")
}

/// The unit kind of a path distance.
const fn path_slot_unit(t: super::entity::PathDistanceType) -> SlotUnit {
    match t {
        super::entity::PathDistanceType::Proportional => SlotUnit::Unitless,
        super::entity::PathDistanceType::Physical => SlotUnit::Length,
    }
}

/// The counter slot of a kind.
pub(crate) const fn kind_slot(kind: ConstructionKind) -> usize {
    match kind {
        ConstructionKind::Plane => 0,
        ConstructionKind::Axis => 1,
        ConstructionKind::Point => 2,
    }
}

/// The default name of the `n`-th entity of a kind.
pub(crate) fn default_name(kind: ConstructionKind, n: u64) -> String {
    match kind {
        ConstructionKind::Plane => format!("Plane{n}"),
        ConstructionKind::Axis => format!("Axis{n}"),
        ConstructionKind::Point => format!("Point{n}"),
    }
}

/// The geometry of an origin item.
pub(crate) fn origin_shape(item: OriginItem) -> Shape {
    match item {
        OriginItem::XyPlane => Shape::Plane(PlaneFrame::XY),
        OriginItem::XzPlane => Shape::Plane(PlaneFrame::XZ),
        OriginItem::YzPlane => Shape::Plane(PlaneFrame::YZ),
        OriginItem::XAxis => Shape::Axis(AxisLine::X),
        OriginItem::YAxis => Shape::Axis(AxisLine::Y),
        OriginItem::ZAxis => Shape::Axis(AxisLine::Z),
        OriginItem::Point => Shape::Point([0.0; 3]),
    }
}

/// A shape carried by a placement.
pub(crate) fn transform_shape(s: &Shape, t: &Transform) -> Shape {
    match s {
        Shape::Plane(f) => Shape::Plane(f.transformed(t)),
        Shape::Axis(a) => Shape::Axis(a.transformed(t)),
        Shape::Point(p) => Shape::Point(geometry::transform_point(t, *p)),
    }
}

/// A resolved input carried by a placement.
pub(crate) fn transform_geo(g: Geo, t: &Transform) -> Geo {
    match g {
        Geo::Plane(f) => Geo::Plane(f.transformed(t)),
        Geo::Axis(a) => Geo::Axis(a.transformed(t)),
        Geo::Point(p) => Geo::Point(geometry::transform_point(t, p)),
        Geo::Face {
            surface,
            reversed,
            point_on_face,
            centroid,
        } => Geo::Face {
            surface: surface.transformed(t),
            reversed,
            point_on_face: geometry::transform_point(t, point_on_face),
            centroid: geometry::transform_point(t, centroid),
        },
        Geo::Curve(c) => Geo::Curve(c.transformed(t)),
        Geo::Profile { plane, point } => Geo::Profile {
            plane: plane.transformed(t),
            point: geometry::transform_point(t, point),
        },
        Geo::Sketch {
            plane,
            profile_points,
        } => Geo::Sketch {
            plane: plane.transformed(t),
            profile_points: profile_points
                .iter()
                .map(|p| geometry::transform_point(t, *p))
                .collect(),
        },
        Geo::Path(cs) => Geo::Path(cs.iter().map(|c| c.transformed(t)).collect()),
    }
}

/// The resolved geometry of a shape.
pub(crate) fn shape_geo(s: Shape) -> Geo {
    match s {
        Shape::Plane(f) => Geo::Plane(f),
        Shape::Axis(a) => Geo::Axis(a),
        Shape::Point(p) => Geo::Point(p),
    }
}

/// The fixed definition that keeps a shape.
pub(crate) fn fixed_definition(s: Shape) -> Definition {
    match s {
        Shape::Plane(f) => Definition::Plane(PlaneDef::ByPlane(f)),
        Shape::Axis(a) => Definition::Axis(AxisDef::ByLine(a)),
        Shape::Point(p) => Definition::Point(PointDef::Point {
            point: RefSpec::Point(p),
        }),
    }
}

/// The default point a snap point takes from its host when none was given.
pub(crate) fn snap_default_point(host: &Geo, snap: SnapPointType) -> Option<[f64; 3]> {
    match (snap, host) {
        (_, Geo::Point(p)) => Some(*p),
        (SnapPointType::EdgeMid | SnapPointType::Default, Geo::Curve(c)) => c.parameter_midpoint(),
        (SnapPointType::EdgeStart, Geo::Curve(c)) => c.start_point(),
        (SnapPointType::EdgeEnd, Geo::Curve(c)) => c.end_point(),
        (SnapPointType::ArcCenter, Geo::Curve(c)) => c.center(),
        (SnapPointType::FaceCenter, Geo::Face { centroid, .. }) => Some(*centroid),
        (_, Geo::Plane(f)) => Some(f.origin),
        (_, Geo::Axis(a)) => Some(a.origin),
        _ => None,
    }
}

impl State {
    /// Applies a construction operation.
    pub(crate) fn apply_construction(
        &mut self,
        op: &ConstructionOp,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        match op {
            ConstructionOp::Add(add) => self.apply_add_construction(add, events),
            ConstructionOp::Redefine { index, definition } => {
                self.apply_redefine(*index, definition, events)
            }
            ConstructionOp::SetFixed { index, definition } => {
                let r = self.record_mut(*index)?;
                if r.parametric || !definition.is_fixed() {
                    return Err(DesignError::internal(
                        "fixed definition on a parametric entity",
                    ));
                }
                r.shape = fixed_shape(definition);
                r.definition = (**definition).clone();
                self.touch(r_component(self, *index));
                Ok(())
            }
            ConstructionOp::Rename(index, name) => {
                self.record_mut(*index)?.name.clone_from(name);
                Ok(())
            }
            ConstructionOp::SetOriginBulb(component, item, on) => {
                self.construction
                    .origin_bulbs
                    .insert((*component, *item), *on);
                events.push(DesignEvent::DisplayChanged);
                Ok(())
            }
            ConstructionOp::SetOriginBounds(component, item, bounds) => {
                if item.kind() != ConstructionKind::Plane {
                    return Err(DesignError::internal(
                        "display bounds of an origin axis or point",
                    ));
                }
                self.construction
                    .origin_bounds
                    .insert((*component, *item), *bounds);
                Ok(())
            }
            ConstructionOp::AddUcs(add) => self.apply_add_ucs(add, events),
            ConstructionOp::RedefineUcs { index, definition } => {
                self.apply_redefine_ucs(*index, definition)
            }
            ConstructionOp::RenameUcs(index, name) => {
                let r = self
                    .construction
                    .ucs
                    .records
                    .get_mut(index)
                    .ok_or_else(|| {
                        DesignError::internal("rename of an unknown coordinate system")
                    })?;
                r.name.clone_from(name);
                Ok(())
            }
            ConstructionOp::SetUcsBulb(index, on) => {
                let r = self
                    .construction
                    .ucs
                    .records
                    .get_mut(index)
                    .ok_or_else(|| {
                        DesignError::internal("light bulb of an unknown coordinate system")
                    })?;
                r.light_bulb = *on;
                events.push(DesignEvent::DisplayChanged);
                Ok(())
            }
            ConstructionOp::DeleteUcs(index) => {
                if self
                    .construction
                    .ucs
                    .records
                    .get(index)
                    .is_none_or(|r| r.parametric)
                {
                    return Err(DesignError::internal(
                        "a parametric coordinate system is deleted by its entry",
                    ));
                }
                self.forget_ucs(*index);
                Ok(())
            }
            ConstructionOp::SetExtended(index, on) => {
                self.record_mut(*index)?.extended = *on;
                Ok(())
            }
            ConstructionOp::SetBounds(index, bounds) => {
                self.record_mut(*index)?.bounds = Some(*bounds);
                Ok(())
            }
            ConstructionOp::Delete(index) => {
                let r = self
                    .construction
                    .records
                    .get(index)
                    .ok_or_else(|| DesignError::internal("delete of an unknown entity"))?;
                if r.parametric {
                    return Err(DesignError::internal(
                        "a parametric entity is deleted by its entry",
                    ));
                }
                self.forget_construction(*index);
                Ok(())
            }
            ConstructionOp::SetFeatureEditing { entry, editing } => {
                let Some(EntryData::Feature { fid, class }) =
                    self.entry(*entry).map(|e| e.data.clone())
                else {
                    return Err(DesignError::internal("edit state of a non-feature entry"));
                };
                match class {
                    cw_features::FeatureClass::BaseFeature => {
                        if *editing {
                            cw_features::BaseFeature::start_edit(&mut self.component, fid);
                        } else {
                            cw_features::BaseFeature::finish_edit(&mut self.component, fid);
                        }
                    }
                    cw_features::FeatureClass::Form => {
                        if *editing {
                            cw_features::FormFeature::start_edit(&mut self.component, fid);
                        } else {
                            cw_features::FormFeature::finish_edit(&mut self.component, fid)
                                .map_err(|e| DesignError::bad_call(e.message()))?;
                        }
                    }
                    _ => {
                        return Err(DesignError::internal(
                            "edit state of a non-editable feature",
                        ));
                    }
                }
                events.push(DesignEvent::DisplayChanged);
                Ok(())
            }
        }
    }

    fn record_mut(&mut self, index: u64) -> DesignResult<&mut ConstructionRecord> {
        self.construction
            .records
            .get_mut(&index)
            .ok_or_else(|| DesignError::internal("unknown construction entity"))
    }

    /// Whether a base or form feature entry is in its edit state.
    pub(crate) fn feature_editing(&self, entry: u64) -> bool {
        match self.entry(entry).map(|e| &e.data) {
            Some(EntryData::Feature { fid, class }) => match class {
                cw_features::FeatureClass::BaseFeature => self
                    .component
                    .base_feature_state(*fid)
                    .is_some_and(cw_features::BaseFeatureState::is_editing),
                cw_features::FeatureClass::Form => self
                    .component
                    .form_state(*fid)
                    .is_some_and(cw_features::FormState::is_editing),
                _ => false,
            },
            _ => false,
        }
    }

    /// Takes the next number of a counter slot of a component: every component numbers
    /// its planes, axes, points and user coordinate systems on its own.
    pub(crate) fn next_construction_number(&mut self, component: u64, slot: usize) -> u64 {
        let n = self
            .construction
            .counters
            .entry((component, slot))
            .or_insert(0);
        *n += 1;
        *n
    }

    /// Takes the next default name of a kind in a component.
    pub(crate) fn next_construction_name(
        &mut self,
        component: u64,
        kind: ConstructionKind,
    ) -> String {
        let n = self.next_construction_number(component, kind_slot(kind));
        default_name(kind, n)
    }

    fn apply_add_construction(
        &mut self,
        add: &AddConstruction,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let kind = add.definition.kind();
        if !self.components.contains_key(&add.component) {
            return Err(DesignError::internal(
                "construction in an unknown component",
            ));
        }
        let parametric = self.parametric() && add.base_feature.is_none();
        if !parametric && !add.definition.is_fixed() {
            return Err(DesignError::internal(
                "an entity without history needs a fixed definition",
            ));
        }
        let name = self.next_construction_name(add.component, kind);
        let index = if parametric {
            let index = self.insert_at_marker(EntryData::Construction { kind }, events)?;
            if let Some(e) = self.entry_mut(index) {
                e.component = add.component;
            }
            index
        } else {
            self.alloc()
        };
        let mut definition = add.definition.clone();
        if parametric {
            self.parametrize(index, &mut definition, events)?;
            for supplier in definition.suppliers() {
                if supplier != index && self.entry(supplier).is_some() {
                    self.deps.push(Dependency {
                        supplier,
                        consumer: index,
                        bits: DEP_INPUT,
                    });
                }
            }
        }
        let shape = if parametric {
            None
        } else {
            fixed_shape(&definition)
        };
        self.construction.records.insert(
            index,
            ConstructionRecord {
                kind,
                component: add.component,
                name,
                definition,
                parametric,
                base_feature: add.base_feature,
                ucs: None,
                light_bulb: true,
                extended: add.extended,
                bounds: None,
                creation_path: add.creation_path.clone(),
                shape,
            },
        );
        self.touch(add.component);
        Ok(())
    }

    /// Creates the model parameters a parametric definition takes, owned by `entry`, in
    /// the order of its parameter plan: each value slot the plan names becomes a new
    /// parameter with the slot's expression, and every other planned parameter starts at
    /// zero and is kept with the entity's extra parameters.
    fn parametrize(
        &mut self,
        entry: u64,
        definition: &mut Definition,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let extras = self.bind_parameters(entry, definition, &BTreeMap::new(), events)?;
        self.construction.extras.insert(entry, extras);
        self.write_through();
        Ok(())
    }

    /// Binds a definition's planned parameters: a role `existing` holds keeps its
    /// parameter (a slot value becomes its new expression), any other role gets a new
    /// parameter. Returns the extra parameters (roles without a value slot).
    fn bind_parameters(
        &mut self,
        entry: u64,
        definition: &mut Definition,
        existing: &BTreeMap<&'static str, u64>,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<Vec<(&'static str, u64)>> {
        let plan = parameter_plan(definition);
        let mut slots = definition.values_mut();
        let mut extras = Vec::new();
        let mut edits = Vec::new();
        for p in plan {
            let expression = match p.slot.and_then(|k| slots.get(k)) {
                Some(Value::Expression(e)) => Some(e.clone()),
                Some(Value::Real(v)) => Some(real_literal(*v, p.unit)),
                Some(Value::Param(_)) | None => None,
            };
            let index = if let Some(&old) = existing.get(p.role) {
                if let Some(e) = expression {
                    edits.push((old, crate::journal::ParamEdit::Expression(e)));
                }
                old
            } else {
                let e = expression.unwrap_or_else(|| real_literal(0.0, p.unit));
                self.new_model_parameter(entry, p.role, &e, p.unit, events)?
            };
            match p.slot.and_then(|k| slots.get_mut(k)) {
                Some(value) => **value = Value::Param(index),
                None => extras.push((p.role, index)),
            }
        }
        if !edits.is_empty() {
            self.params.modify(&edits).map_err(|e| request_error(&e))?;
            for (p, _) in &edits {
                self.edited.insert(Node::Param(*p));
            }
        }
        Ok(extras)
    }

    /// The model parameters of a parametric entity by role, with their unit kinds.
    pub(crate) fn parameters_by_role(&self, index: u64) -> BTreeMap<&'static str, (u64, SlotUnit)> {
        let mut out = BTreeMap::new();
        if let Some(r) = self.construction.records.get(&index) {
            let plan = parameter_plan(&r.definition);
            let values = r.definition.values();
            for p in &plan {
                match p.slot.and_then(|k| values.get(k)) {
                    Some((Value::Param(i), _)) => {
                        out.insert(p.role, (*i, p.unit));
                    }
                    Some(_) => {}
                    None => {
                        if let Some((_, i)) = self
                            .construction
                            .extras
                            .get(&index)
                            .and_then(|x| x.iter().find(|(role, _)| *role == p.role))
                        {
                            out.insert(p.role, (*i, p.unit));
                        }
                    }
                }
            }
        }
        out
    }

    pub(crate) fn new_model_parameter(
        &mut self,
        entry: u64,
        role: &'static str,
        expression: &str,
        unit: SlotUnit,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<u64> {
        let pid = self.component.allocate_param(role, "0");
        let name = self
            .component
            .param(pid)
            .map(|p| p.name().to_owned())
            .unwrap_or_default();
        let number = name
            .trim_start_matches(|c: char| !c.is_ascii_digit())
            .parse::<u64>()
            .unwrap_or(0);
        self.param_counter = self.param_counter.max(number);
        let display = display_unit(self, unit);
        let index = self.alloc();
        if let Err(e) = self.params.add_model(
            index,
            number,
            &name,
            expression,
            &display,
            entry,
            role,
            Some(pid),
        ) {
            self.component.remove_param(pid);
            return Err(request_error(&e));
        }
        self.edited.insert(Node::Param(index));
        events.push(DesignEvent::ParameterAdded {
            parameter: self.param_key(index),
            name,
        });
        Ok(index)
    }

    fn apply_redefine(
        &mut self,
        index: u64,
        definition: &Definition,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let old = self
            .construction
            .records
            .get(&index)
            .filter(|r| r.parametric)
            .map(|r| r.definition.clone())
            .ok_or_else(|| DesignError::internal("redefine of an entity without history"))?;
        if old.kind() != definition.kind() {
            return Err(DesignError::internal("redefine to another kind"));
        }
        // A role the new definition plans in the same unit kind keeps its parameter and
        // takes the new expression; any other role gets a new parameter.
        let old_params = self.parameters_by_role(index);
        let mut new = definition.clone();
        let new_plan = parameter_plan(&new);
        let keep: BTreeMap<&'static str, u64> = old_params
            .iter()
            .filter(|(role, (_, unit))| {
                new_plan.iter().any(|p| p.role == **role && p.unit == *unit)
            })
            .map(|(role, (p, _))| (*role, *p))
            .collect();
        let extras = self.bind_parameters(index, &mut new, &keep, events)?;
        self.construction.extras.insert(index, extras);
        let reused: Vec<u64> = keep.values().copied().collect();
        // Parameters the new definition no longer uses go, unless referenced.
        for (p, _) in old_params.values() {
            if !reused.contains(p) && self.params.is_unreferenced(*p) {
                let registry = match self.params.record(*p).map(|r| &r.owner) {
                    Some(crate::params::ParamOwner::Model { registry, .. }) => *registry,
                    _ => None,
                };
                if self.params.delete(*p).is_ok() {
                    if let Some(pid) = registry {
                        self.component.remove_param(pid);
                    }
                    self.edited.remove(&Node::Param(*p));
                }
            }
        }
        self.deps.retain(|d| d.consumer != index);
        for supplier in new.suppliers() {
            if supplier != index && self.entry(supplier).is_some() {
                self.deps.push(Dependency {
                    supplier,
                    consumer: index,
                    bits: DEP_INPUT,
                });
            }
        }
        self.lost_references.remove(&index);
        if let Some(r) = self.construction.records.get_mut(&index) {
            r.definition = new;
        }
        self.write_through();
        self.edited.insert(Node::Entry(index));
        let _ = events;
        Ok(())
    }

    /// Removes an entity's record, freezing the references other entities take from it.
    pub(crate) fn forget_construction(&mut self, index: u64) {
        let Some(gone) = self.construction.records.remove(&index) else {
            return;
        };
        self.construction.extras.remove(&index);
        let consumers: Vec<u64> = self
            .construction
            .records
            .iter()
            .filter(|(_, r)| r.definition.refs().iter().any(|s| references(s, index)))
            .map(|(i, _)| *i)
            .collect();
        let maps = self.path_cache();
        for c in consumers {
            let to_target = self.target_map(c);
            let Some(r) = self.construction.records.get_mut(&c) else {
                continue;
            };
            freeze(
                &mut r.definition,
                index,
                gone.shape,
                &maps,
                to_target.as_ref(),
            );
        }
        self.touch(gone.component);
    }

    fn path_cache(&self) -> PathMaps {
        let mut maps = PathMaps::default();
        for paths in self.components.keys().map(|c| self.all_paths(*c)) {
            for p in paths {
                if let Some(t) = self.path_transform(&p) {
                    maps.0.insert(p, t);
                }
            }
        }
        maps
    }

    /// The placement from root space into an entity's component space, when it was
    /// created through an occurrence.
    pub(crate) fn target_map(&self, index: u64) -> Option<Transform> {
        let r = self.construction.records.get(&index)?;
        if r.creation_path.is_empty() {
            return None;
        }
        matrix::inverse(&self.path_transform(&r.creation_path)?)
    }

    /// The geometry of a construction target in its own component's space.
    pub(crate) fn target_shape(&self, target: Target) -> Option<Shape> {
        match target {
            Target::Origin(_, item) => Some(origin_shape(item)),
            Target::User(i) => self.construction.records.get(&i).and_then(|r| r.shape),
        }
    }

    /// Resolves a reference into the space an entity created through `to_target` lives
    /// in. `None` when the reference cannot be read.
    pub(crate) fn resolve_ref(&self, r: &RefSpec, to_target: Option<&Transform>) -> Option<Geo> {
        let mapped = |g: Geo, context: &[u64]| -> Option<Geo> {
            if context.is_empty() {
                return Some(g);
            }
            let t = self.path_transform(context)?;
            let t = match to_target {
                Some(back) => matrix::multiply(back, &t),
                None => t,
            };
            Some(transform_geo(g, &t))
        };
        match r {
            RefSpec::Plane(f) => Some(Geo::Plane(*f)),
            RefSpec::Point(p) => Some(Geo::Point(*p)),
            RefSpec::Line(l) => Some(Geo::Axis(*l)),
            RefSpec::Construction {
                target, context, ..
            } => mapped(shape_geo(self.target_shape(*target)?), context),
            RefSpec::Face {
                surface,
                reversed,
                point_on_face,
                centroid,
                context,
                ..
            } => mapped(
                Geo::Face {
                    surface: surface.clone(),
                    reversed: *reversed,
                    point_on_face: *point_on_face,
                    centroid: *centroid,
                },
                context,
            ),
            RefSpec::Edge { curve, context, .. } => mapped(Geo::Curve(curve.clone()), context),
            RefSpec::Vertex { point, context, .. } => mapped(Geo::Point(*point), context),
            RefSpec::SketchPoint { point, .. } => Some(Geo::Point(*point)),
            RefSpec::SketchCurve { curve, .. } => Some(Geo::Curve(curve.clone())),
            RefSpec::Profile { plane, point, .. } => Some(Geo::Profile {
                plane: *plane,
                point: *point,
            }),
            RefSpec::Sketch {
                plane, profiles, ..
            } => Some(Geo::Sketch {
                plane: *plane,
                profile_points: profiles.iter().map(|p| p.point).collect(),
            }),
            RefSpec::Path(members) => {
                let mut curves: Vec<CurveGeometry> = Vec::new();
                for m in members {
                    match self.resolve_ref(m, to_target)? {
                        Geo::Curve(c) => curves.push(c),
                        Geo::Path(cs) => curves.extend(cs),
                        _ => return None,
                    }
                }
                Some(Geo::Path(curves))
            }
            RefSpec::Snap(s) => {
                if s.explicit {
                    let host = self.resolve_ref(&s.host, to_target);
                    // An explicit point is kept as given, in the host's space.
                    return match (&s.host, host) {
                        (_, Some(_)) => {
                            let ctx = ref_context(&s.host);
                            mapped(Geo::Point(s.point), ctx)
                        }
                        _ => Some(Geo::Point(s.point)),
                    };
                }
                let host = self.resolve_ref(&s.host, to_target)?;
                snap_default_point(&host, s.snap_type).map(Geo::Point)
            }
        }
    }

    /// Fixes the zero-angle frame of an angle plane made without a reference: the line
    /// (or face axis) direction now and the default zero-angle normal of that direction.
    /// A recompute then carries that normal with the line instead of choosing it again.
    pub(crate) fn fix_angle_frame(&self, def: &mut Definition, to_target: Option<&Transform>) {
        let Definition::Plane(p) = def else {
            return;
        };
        let (line, frame) = match p {
            PlaneDef::AtAngle {
                linear,
                planar: None,
                frame,
                ..
            } => (
                self.resolve_ref(linear, to_target).and_then(|g| g.line()),
                frame,
            ),
            PlaneDef::AtAngleOnCurvedFace {
                face,
                planar: None,
                frame,
                ..
            } => (
                match self.resolve_ref(face, to_target) {
                    Some(Geo::Face { surface, .. }) => surface.axis(),
                    _ => None,
                },
                frame,
            ),
            _ => return,
        };
        if let Some(line) = line {
            let d = line.d();
            *frame = Some(super::definition::AngleFrame {
                direction: geometry::va(d),
                normal: geometry::va(compute::default_angle_normal(d)),
            });
        }
    }

    /// The values of a definition's slots in internal units.
    pub(crate) fn slot_values(&self, def: &Definition) -> Option<Vec<f64>> {
        def.values()
            .iter()
            .map(|(v, unit)| match v {
                Value::Param(p) => self.params.value(*p),
                Value::Real(r) => Some(*r),
                Value::Expression(e) => evaluate(self, e, *unit).ok(),
            })
            .collect()
    }

    /// Evaluates a definition in a mode, for an entity created through `to_target`.
    pub(crate) fn evaluate_definition(
        &self,
        def: &Definition,
        to_target: Option<&Transform>,
        mode: Mode,
    ) -> Result<Shape, KeyedMessage> {
        let Some(values) = self.slot_values(def) else {
            return Err(missing_key(def));
        };
        let mut refs = Vec::new();
        for r in def.refs() {
            match self.resolve_ref(r, to_target) {
                Some(g) => refs.push(g),
                None => return Err(missing_key(def)),
            }
        }
        let out = match def {
            Definition::Plane(p) => compute::plane(p, &refs, &values, mode),
            Definition::Axis(a) => compute::axis(a, &refs, mode),
            Definition::Point(p) => compute::point(p, &refs, &values, mode),
        };
        out.map_err(|f| f.message)
    }

    /// The recompute of a parametric construction entry.
    pub(crate) fn compute_construction(
        &mut self,
        index: u64,
        lost: &[&'static str],
    ) -> ComputeOutput {
        let mut out = ComputeOutput::default();
        let Some(r) = self.construction.records.get(&index) else {
            return out;
        };
        let def = r.definition.clone();
        let to_target = self.target_map(index);
        match self.evaluate_definition(&def, to_target.as_ref(), Mode::Parametric) {
            Ok(shape) => {
                if let Some(r) = self.construction.records.get_mut(&index) {
                    r.shape = Some(shape);
                }
            }
            Err(message) => out.statuses.push(ComputeStatus::error(message.key)),
        }
        // A lost input keeps the frozen geometry it last had: the entity stays valid
        // with a warning.
        for identifier in lost {
            if !out.statuses.iter().any(|s| s.identifier == *identifier) {
                out.statuses.push(ComputeStatus::warning(*identifier));
            }
        }
        out
    }
}

/// The context path of a reference.
fn ref_context(r: &RefSpec) -> &[u64] {
    match r {
        RefSpec::Construction { context, .. }
        | RefSpec::Face { context, .. }
        | RefSpec::Edge { context, .. }
        | RefSpec::Vertex { context, .. } => context,
        _ => &[],
    }
}

/// The owning component of a record (the root when it is gone).
fn r_component(state: &State, index: u64) -> u64 {
    state
        .construction
        .records
        .get(&index)
        .map_or(crate::components::ROOT, |r| r.component)
}

/// The shape of a fixed definition.
pub(crate) fn fixed_shape(def: &Definition) -> Option<Shape> {
    match def {
        Definition::Plane(PlaneDef::ByPlane(f)) => Some(Shape::Plane(*f)),
        Definition::Axis(AxisDef::ByLine(a)) => Some(Shape::Axis(*a)),
        Definition::Point(PointDef::Point {
            point: RefSpec::Point(p),
        }) => Some(Shape::Point(*p)),
        _ => None,
    }
}

/// The message key a definition reports when an input cannot be read.
fn missing_key(def: &Definition) -> KeyedMessage {
    match def {
        Definition::Plane(PlaneDef::ThreePoints { .. }) => m::POINT_MISSING,
        Definition::Plane(PlaneDef::Midplane { .. }) => m::MID_PLANE_MATCH_FAILED,
        Definition::Plane(PlaneDef::Perpendicular { .. }) => m::PERPENDICULAR_INSUFFICIENT,
        Definition::Plane(_) => m::MATRIX_COMPUTE_FAILED,
        Definition::Axis(_) => m::VECTOR_COMPUTE_FAILED,
        Definition::Point(_) => m::POINT_COMPUTE_FAILED,
    }
}

/// Whether a reference reads user entity `index`.
fn references(r: &RefSpec, index: u64) -> bool {
    match r {
        RefSpec::Construction {
            target: Target::User(i),
            ..
        } => *i == index,
        RefSpec::Path(members) => members.iter().any(|m| references(m, index)),
        RefSpec::Snap(s) => {
            references(&s.host, index) || s.reference.as_ref().is_some_and(|r| references(r, index))
        }
        _ => false,
    }
}

/// The placements of every occurrence path, for freezing references.
#[derive(Default)]
struct PathMaps(BTreeMap<Vec<u64>, Transform>);

/// Replaces every reference to user entity `index` with its last geometry as a transient
/// value in the consumer's space.
fn freeze(
    def: &mut Definition,
    index: u64,
    shape: Option<Shape>,
    maps: &PathMaps,
    to_target: Option<&Transform>,
) {
    let replace = |r: &mut RefSpec| {
        fn walk(
            r: &mut RefSpec,
            index: u64,
            shape: Option<Shape>,
            maps: &PathMaps,
            to_target: Option<&Transform>,
        ) {
            match r {
                RefSpec::Construction {
                    target: Target::User(i),
                    context,
                    ..
                } if *i == index => {
                    let Some(mut s) = shape else {
                        return;
                    };
                    if !context.is_empty()
                        && let Some(t) = maps.0.get(context.as_slice())
                    {
                        let t = match to_target {
                            Some(back) => matrix::multiply(back, t),
                            None => *t,
                        };
                        s = transform_shape(&s, &t);
                    }
                    *r = match s {
                        Shape::Plane(f) => RefSpec::Plane(f),
                        Shape::Axis(a) => RefSpec::Line(a),
                        Shape::Point(p) => RefSpec::Point(p),
                    };
                }
                RefSpec::Path(members) => {
                    for m in members {
                        walk(m, index, shape, maps, to_target);
                    }
                }
                RefSpec::Snap(s) => {
                    walk(&mut s.host, index, shape, maps, to_target);
                    if let Some(r) = s.reference.as_mut() {
                        walk(r, index, shape, maps, to_target);
                    }
                }
                _ => {}
            }
        }
        walk(r, index, shape, maps, to_target);
    };
    for_each_ref_mut(def, replace);
}

/// Calls `f` on every reference of a definition.
pub(crate) fn for_each_ref_mut(def: &mut Definition, mut f: impl FnMut(&mut RefSpec)) {
    match def {
        Definition::Plane(p) => match p {
            PlaneDef::ByPlane(_) => {}
            PlaneDef::Offset { planar, .. } => f(planar),
            PlaneDef::AtAngle { linear, planar, .. } => {
                f(linear);
                if let Some(p) = planar {
                    f(p);
                }
            }
            PlaneDef::AtAngleOnCurvedFace { face, planar, .. }
            | PlaneDef::Tangent { face, planar, .. } => {
                f(face);
                if let Some(p) = planar {
                    f(p);
                }
            }
            PlaneDef::Midplane { one, two } | PlaneDef::TwoEdges { one, two } => {
                f(one);
                f(two);
            }
            PlaneDef::ThreePoints { one, two, three } => {
                f(one);
                f(two);
                f(three);
            }
            PlaneDef::TangentAtPoint { face, point } => {
                f(face);
                f(point);
            }
            PlaneDef::Path {
                path, to_object, ..
            } => {
                for m in path {
                    f(m);
                }
                if let Some(o) = to_object {
                    f(o);
                }
            }
            PlaneDef::OffsetThroughPoint { planar, point } => {
                f(planar);
                f(point);
            }
            PlaneDef::Perpendicular {
                planar, reference, ..
            } => {
                f(planar);
                if let Some(r) = reference {
                    f(r);
                }
            }
        },
        Definition::Axis(a) => match a {
            AxisDef::ByLine(_) => {}
            AxisDef::CircularFace { face } => f(face),
            AxisDef::PerpendicularAtPoint { face, point }
            | AxisDef::NormalToFaceAtPoint { face, point } => {
                f(face);
                f(point);
            }
            AxisDef::TwoPlanes { one, two } | AxisDef::TwoPoints { one, two } => {
                f(one);
                f(two);
            }
            AxisDef::Edge { edge } => f(edge),
        },
        Definition::Point(p) => match p {
            PointDef::Point { point } => f(point),
            PointDef::TwoEdges { one, two } => {
                f(one);
                f(two);
            }
            PointDef::ThreePlanes { one, two, three } => {
                f(one);
                f(two);
                f(three);
            }
            PointDef::EdgePlane { edge, plane } => {
                f(edge);
                f(plane);
            }
            PointDef::Center { entity } => f(entity),
            PointDef::Path { path, .. } => {
                for m in path {
                    f(m);
                }
            }
        },
    }
}

/// The internal-unit literal of a real value of a slot.
pub(crate) fn real_literal(v: f64, unit: SlotUnit) -> String {
    match unit {
        SlotUnit::Length => format!("{v} cm"),
        SlotUnit::Angle => format!("{v} rad"),
        SlotUnit::Unitless => format!("{v}"),
    }
}

/// The display unit a slot's parameter is created in.
fn display_unit(state: &State, unit: SlotUnit) -> String {
    match unit {
        SlotUnit::Length => crate::state::role_display_unit(ALONG_DISTANCE, &state.units.context()),
        SlotUnit::Angle => crate::state::role_display_unit(ROTATE_ANGLE, &state.units.context()),
        SlotUnit::Unitless => String::new(),
    }
}

/// Evaluates an expression for a slot, in the design's display unit of its kind.
pub(crate) fn evaluate(state: &State, expression: &str, unit: SlotUnit) -> Result<f64, String> {
    let units = display_unit(state, unit);
    cw_expr::evaluate_expression(
        expression,
        &units,
        &state.units.context(),
        state.params.table(),
    )
    .map_err(|e| e.to_string())
}
