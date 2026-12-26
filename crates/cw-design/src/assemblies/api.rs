//! The design API of joint origins, joints, as-built joints, rigid groups, motion links
//! and tangent relationships (design-structure.md §10.2, §11, §12.1–§12.4).

use super::geometry::{GeometrySpec, JointGeometry, spec_context};
use super::input::{
    InputDirection, InputMotion, JointInput, JointOriginInput, JointOriginKey, JointSide,
    MotionSetters,
};
use super::motion::{Direction, JointMotionType, JointType, Limits, MotionSpec};
use super::record::{AddJoint, AddLink, AddOrigin, AssemblyOp, RedefineJoint};
use super::store::{AssemblyKind, SideSpec};
use crate::components::ROOT;
use crate::construction::ConstructionEntity;
use crate::construction::definition::{RefSpec, SlotUnit};
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::types::{
    ComponentKey, EntryKey, HealthState, IDENTITY, OccurrencePath, ParamKey, Transform, ValueInput,
};

/// A joint, as-built joint, rigid group, motion link or tangent relationship, natively or
/// seen through an occurrence path.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct AssemblyKey {
    pub(crate) design: u64,
    pub(crate) index: u64,
    pub(crate) context: Vec<u64>,
}

impl AssemblyKey {
    /// The index within the design.
    #[must_use]
    pub const fn index(&self) -> u64 {
        self.index
    }

    /// Whether the handle is a proxy seen through an occurrence path.
    #[must_use]
    pub fn is_proxy(&self) -> bool {
        !self.context.is_empty()
    }
}

/// `AsBuiltJointInput`.
#[derive(Clone, Debug, PartialEq)]
pub struct AsBuiltJointInput {
    pub(crate) component: ComponentKey,
    pub(crate) occurrence_one: OccurrencePath,
    pub(crate) occurrence_two: OccurrencePath,
    pub(crate) geometry: Option<JointGeometry>,
    pub(crate) setters: MotionSetters,
}

impl AsBuiltJointInput {
    /// `occurrenceOne`.
    #[must_use]
    pub const fn occurrence_one(&self) -> &OccurrencePath {
        &self.occurrence_one
    }

    /// `occurrenceOne` setter.
    pub fn set_occurrence_one(&mut self, o: OccurrencePath) {
        self.occurrence_one = o;
    }

    /// `occurrenceTwo`.
    #[must_use]
    pub const fn occurrence_two(&self) -> &OccurrencePath {
        &self.occurrence_two
    }

    /// `occurrenceTwo` setter.
    pub fn set_occurrence_two(&mut self, o: OccurrencePath) {
        self.occurrence_two = o;
    }

    /// `geometry` (`None` for a rigid as-built joint).
    #[must_use]
    pub const fn geometry(&self) -> Option<&JointGeometry> {
        self.geometry.as_ref()
    }

    /// `geometry` setter.
    pub fn set_geometry(&mut self, g: Option<JointGeometry>) {
        self.geometry = g;
    }

    /// The motion setters.
    #[must_use]
    pub const fn motion(&self) -> &MotionSetters {
        &self.setters
    }

    /// The motion setters, to call a `setAs*` method.
    pub const fn motion_mut(&mut self) -> &mut MotionSetters {
        &mut self.setters
    }
}

/// `MotionLinkInput`.
#[derive(Clone, Debug, PartialEq)]
pub struct MotionLinkInput {
    pub(crate) component: ComponentKey,
    pub(crate) joint_one: AssemblyKey,
    pub(crate) joint_two: Option<AssemblyKey>,
    /// `motionOne`.
    pub motion_one: JointMotionType,
    /// `motionTwo`.
    pub motion_two: JointMotionType,
    /// `valueOne`.
    pub value_one: ValueInput,
    /// `valueTwo`.
    pub value_two: ValueInput,
    /// `isReversed`.
    pub is_reversed: bool,
}

impl MotionLinkInput {
    /// `jointOne`.
    #[must_use]
    pub const fn joint_one(&self) -> &AssemblyKey {
        &self.joint_one
    }

    /// `jointTwo`.
    #[must_use]
    pub const fn joint_two(&self) -> Option<&AssemblyKey> {
        self.joint_two.as_ref()
    }
}

/// A joint's motion as the API reports it (`jointMotion`).
#[derive(Clone, Debug, PartialEq)]
pub struct JointMotionView {
    /// `jointType`.
    pub joint_type: JointType,
    /// The directions in motion order (`rotationAxis`, `slideDirection`, `normalDirection`,
    /// `pitchDirection`, `yawDirection`) as `JointDirections` values.
    pub directions: Vec<i32>,
    /// The custom entities of those directions.
    pub custom_entities: Vec<Option<ConstructionEntity>>,
    /// The vectors of those directions in world space (`*Vector`).
    pub vectors: Vec<Option<[f64; 3]>>,
    /// Planar: `customPrimarySlideDirectionEntity`.
    pub custom_primary: Option<ConstructionEntity>,
    /// Planar: `primarySlideDirectionVector` and `secondarySlideDirectionVector`; ball:
    /// `rollDirectionVector` in the first slot.
    pub extra_vectors: Vec<[f64; 3]>,
}

fn bad(msg: &str) -> DesignError {
    DesignError::bad_call(msg.to_owned())
}

fn gone() -> DesignError {
    DesignError::deleted("the object no longer exists")
}

use super::record::{length_factor, real_text, trimmed};

impl Design {
    /// The expression a value input gives an assembly parameter. A real (internal units;
    /// 0 when unset) is written in the design's length unit with at most seven decimals,
    /// or in degrees with one decimal (the angular display precision), trailing zeros
    /// hidden; a string is kept as written. Either text is then standardized.
    pub(crate) fn expression_of(
        &self,
        v: Option<&ValueInput>,
        unit: SlotUnit,
    ) -> DesignResult<String> {
        self.expression_with(v, unit, 1)
    }

    /// A drive value as the command passes it on: a rotation rounded to the angular
    /// display precision (one decimal of a degree), a slide to seven decimals of the
    /// display length unit.
    fn rounded_drive(&self, value: f64, rotation: bool) -> f64 {
        if rotation {
            trimmed(value.to_degrees(), 1)
                .parse::<f64>()
                .map_or(value, f64::to_radians)
        } else {
            let (_, factor) = length_factor(&self.state);
            trimmed(value / factor, 7)
                .parse::<f64>()
                .map_or(value, |x| x * factor)
        }
    }

    /// As [`Design::expression_of`] with `angle_decimals` decimals of a degree (motion
    /// link values keep the general precision of seven).
    fn expression_with(
        &self,
        v: Option<&ValueInput>,
        unit: SlotUnit,
        angle_decimals: usize,
    ) -> DesignResult<String> {
        let display = match unit {
            SlotUnit::Length => {
                crate::state::role_display_unit("AlongDistance", &self.state.units.context())
            }
            SlotUnit::Angle => "deg".to_owned(),
            SlotUnit::Unitless => String::new(),
        };
        let text = match v {
            None | Some(ValueInput::Real(_)) => {
                let x = match v {
                    Some(ValueInput::Real(x)) => *x,
                    _ => 0.0,
                };
                real_text(&self.state, x, unit, angle_decimals)
            }
            Some(ValueInput::Expression(e)) => {
                if e.is_empty() {
                    return Err(bad("the expression is empty"));
                }
                e.clone()
            }
            Some(ValueInput::Boolean(_)) => {
                return Err(bad("a value must be a real or an expression"));
            }
        };
        cw_expr::standardize_expression(
            &text,
            &display,
            &self.state.units.context(),
            self.state.params.table(),
        )
        .map_err(|e| bad(&e.to_string()))
    }
}

/// The stored form of an input motion.
fn motion_spec(d: &Design, m: Option<&InputMotion>) -> DesignResult<MotionSpec> {
    let dir = |x: &InputDirection| -> DesignResult<Direction> {
        Ok(match x {
            InputDirection::X => Direction::X,
            InputDirection::Y => Direction::Y,
            InputDirection::Z => Direction::Z,
            InputDirection::Custom(e) => Direction::Custom(Box::new(d.ref_spec(e)?)),
            InputDirection::Other(_) => {
                return Err(DesignError::internal(
                    "InternalValidationError : the joint direction is not a JointDirections value",
                ));
            }
        })
    };
    Ok(match m {
        None | Some(InputMotion::Rigid) => MotionSpec::Rigid,
        Some(InputMotion::Revolute(a)) => MotionSpec::Revolute { axis: dir(a)? },
        Some(InputMotion::Slider(a)) => MotionSpec::Slider { direction: dir(a)? },
        Some(InputMotion::Cylindrical(a)) => MotionSpec::Cylindrical { axis: dir(a)? },
        Some(InputMotion::PinSlot(a, s)) => MotionSpec::PinSlot {
            axis: dir(a)?,
            slide: dir(s)?,
        },
        Some(InputMotion::Planar(n, p)) => MotionSpec::Planar {
            normal: dir(n)?,
            primary: p.as_ref().map(|e| d.ref_spec(e)).transpose()?.map(Box::new),
        },
        Some(InputMotion::Ball(p, y)) => MotionSpec::Ball {
            pitch: dir(p)?,
            yaw: dir(y)?,
        },
    })
}

/// The `JointDirections` value of a stored direction.
const fn direction_value(d: &Direction) -> i32 {
    d.api_value()
}

impl Design {
    pub(crate) fn assembly_key(&self, index: u64) -> AssemblyKey {
        AssemblyKey {
            design: self.state.uid,
            index,
            context: Vec::new(),
        }
    }

    pub(crate) const fn origin_key(&self, index: u64) -> JointOriginKey {
        JointOriginKey {
            design: self.state.uid,
            index,
        }
    }

    /// Whether an assembly object exists at the current marker.
    fn assembly_live(&self, index: u64) -> bool {
        match self.state.entry(index) {
            Some(_) => !self.state.is_rolled_back(index),
            None => !self.state.parametric() && self.state.assemblies.kind(index).is_some(),
        }
    }

    /// Resolves a handle of the given kinds.
    pub(crate) fn assembly_index(
        &self,
        k: &AssemblyKey,
        kinds: &[AssemblyKind],
    ) -> DesignResult<u64> {
        if k.design != self.state.uid {
            return Err(bad("the object belongs to another design"));
        }
        let kind = self.state.assemblies.kind(k.index).ok_or_else(gone)?;
        if !kinds.contains(&kind) {
            return Err(bad("the object is of another kind"));
        }
        Ok(k.index)
    }

    pub(crate) fn origin_index(&self, k: JointOriginKey) -> DesignResult<u64> {
        if k.design != self.state.uid {
            return Err(bad("the joint origin belongs to another design"));
        }
        if !self.state.assemblies.origins.contains_key(&k.index) {
            return Err(gone());
        }
        Ok(k.index)
    }

    /// The edit gate of the roll-back-first setters (§2.4): suppressed → 3, no
    /// timeline object → 2, not rolled back → 3; an object without history passes.
    pub(crate) fn assembly_gate(&self, index: u64) -> DesignResult<()> {
        if !self.state.parametric() {
            return Ok(());
        }
        self.edit_gate(self.state.entry_key(index))
    }

    /// The objects of a kind a component owns, in timeline order, that exist at the
    /// marker.
    pub(crate) fn owned(&self, component: u64, kinds: &[AssemblyKind]) -> Vec<u64> {
        let a = &self.state.assemblies;
        let mut all: Vec<u64> = Vec::new();
        all.extend(
            a.origins
                .iter()
                .filter(|(_, r)| r.component == component)
                .map(|(i, _)| *i),
        );
        all.extend(
            a.joints
                .iter()
                .filter(|(_, r)| r.component == component)
                .map(|(i, _)| *i),
        );
        all.extend(
            a.rigid_groups
                .iter()
                .filter(|(_, r)| r.component == component)
                .map(|(i, _)| *i),
        );
        all.extend(
            a.links
                .iter()
                .filter(|(_, r)| r.component == component)
                .map(|(i, _)| *i),
        );
        all.extend(
            a.tangents
                .iter()
                .filter(|(_, r)| r.component == component)
                .map(|(i, _)| *i),
        );
        all.extend(
            a.sets
                .iter()
                .filter(|(_, r)| r.component == component)
                .map(|(i, _)| *i),
        );
        all.retain(|i| a.kind(*i).is_some_and(|k| kinds.contains(&k)) && self.assembly_live(*i));
        all.sort_by_key(|i| self.state.pos(*i).unwrap_or(usize::MAX));
        if !self.state.parametric() {
            all.sort_unstable();
        }
        all
    }

    /// The occurrence path a side is seen through (empty for the owning component).
    fn side_path(&self, side: &JointSide) -> DesignResult<Vec<u64>> {
        Ok(match side {
            JointSide::Geometry(g) => g.context(),
            JointSide::Origin { context, .. } => match context {
                Some(c) => self.path_indices(c)?,
                None => Vec::new(),
            },
        })
    }

    fn side_spec(&self, side: &JointSide) -> DesignResult<SideSpec> {
        Ok(match side {
            JointSide::Geometry(g) => SideSpec::Geometry(self.geometry_spec(g)?),
            JointSide::Origin { origin, context } => SideSpec::Origin {
                index: self.origin_index(*origin)?,
                context: match context {
                    Some(c) => self.path_indices(c)?,
                    None => Vec::new(),
                },
            },
        })
    }

    fn side_of_spec(&self, s: &SideSpec) -> JointSide {
        match s {
            SideSpec::Geometry(g) => JointSide::Geometry(self.geometry_of_spec(g)),
            SideSpec::Origin { index, context } => JointSide::Origin {
                origin: self.origin_key(*index),
                context: (!context.is_empty()).then(|| OccurrencePath {
                    design: self.state.uid,
                    path: context.clone(),
                }),
            },
        }
    }

    /// Whether the occurrence a path ends at counts as grounded for a joint's first side:
    /// a path that ends at the root component, or an occurrence with a ground marker.
    fn side_grounded(&self, path: &[u64]) -> bool {
        match path.last() {
            None => true,
            Some(o) => path.len() == 1 && self.state.is_grounded(*o),
        }
    }

    pub(crate) fn occurrence_path(&self, path: &[u64]) -> Option<OccurrencePath> {
        (!path.is_empty()).then(|| OccurrencePath {
            design: self.state.uid,
            path: path.to_vec(),
        })
    }

    // =================================================================== joint origins

    /// `JointOrigins.createInput(geometry)`.
    ///
    /// # Errors
    /// Code 3 for a null geometry.
    pub fn create_joint_origin_input(
        &self,
        component: ComponentKey,
        geometry: Option<JointGeometry>,
    ) -> DesignResult<JointOriginInput> {
        api(|| {
            self.component_index(component)?;
            let g = geometry.ok_or_else(|| bad("invalid argument geometry"))?;
            Ok(JointOriginInput::new(component, g))
        })
    }

    /// `JointOrigins.add(input)`.
    ///
    /// # Errors
    /// Code 3 for an entity that cannot be referenced or a placement that cannot be
    /// computed.
    pub fn add_joint_origin(&mut self, input: &JointOriginInput) -> DesignResult<JointOriginKey> {
        api(|| {
            let component = self.component_index(input.component)?;
            let geometry = self.geometry_spec(&input.geometry)?;
            if self.state.spec_local_frame(&geometry).is_none() {
                return Err(bad("the joint origin could not be created"));
            }
            let len = |v: &Option<ValueInput>| self.expression_of(v.as_ref(), SlotUnit::Length);
            let expressions = [
                len(&input.offset_x)?,
                len(&input.offset_y)?,
                len(&input.offset_z)?,
                self.expression_of(input.angle.as_ref(), SlotUnit::Angle)?,
            ];
            let orient_value = |v: &Option<ValueInput>| -> DesignResult<f64> {
                match v {
                    None => Ok(0.0),
                    Some(ValueInput::Real(x)) => Ok(*x),
                    Some(ValueInput::Expression(e)) => {
                        crate::construction::record::evaluate(&self.state, e, SlotUnit::Angle)
                            .map_err(|_| bad("the reorientation value does not evaluate"))
                    }
                    Some(ValueInput::Boolean(_)) => {
                        Err(bad("a value must be a real or an expression"))
                    }
                }
            };
            let orient = [
                orient_value(&input.orient_one)?,
                orient_value(&input.orient_two)?,
            ];
            let entity = |e: &Option<ConstructionEntity>| -> DesignResult<Option<RefSpec>> {
                e.as_ref().map(|x| self.ref_spec(x)).transpose()
            };
            let index = self.state.next_index;
            self.commit(
                "Joint Origin",
                true,
                vec![Op::Assembly(AssemblyOp::AddOrigin(Box::new(AddOrigin {
                    component,
                    geometry,
                    expressions,
                    orient,
                    flipped: input.is_flipped,
                    x_axis: entity(&input.x_axis_entity)?,
                    z_axis: entity(&input.z_axis_entity)?,
                })))],
            )?;
            Ok(self.origin_key(index))
        })
    }

    /// `Component.jointOrigins` (`item`, `count`).
    ///
    /// # Errors
    /// Code 3 for a foreign component.
    pub fn joint_origins(&self, component: ComponentKey) -> DesignResult<Vec<JointOriginKey>> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self
                .owned(c, &[AssemblyKind::JointOrigin])
                .into_iter()
                .map(|i| self.origin_key(i))
                .collect())
        })
    }

    /// `JointOrigins.itemByName` (`None` when absent).
    ///
    /// # Errors
    /// Code 3 for a foreign component.
    pub fn joint_origin_by_name(
        &self,
        component: ComponentKey,
        name: &str,
    ) -> DesignResult<Option<JointOriginKey>> {
        api(|| {
            Ok(self
                .joint_origins(component)?
                .into_iter()
                .find(|k| self.state.assemblies.name(k.index) == Some(name)))
        })
    }

    /// `JointOrigin.name`.
    ///
    /// # Errors
    /// Code 4 for a deleted origin.
    pub fn joint_origin_name(&self, k: JointOriginKey) -> DesignResult<String> {
        api(|| {
            let i = self.origin_index(k)?;
            Ok(self.state.assemblies.origins[&i].name.clone())
        })
    }

    /// `JointOrigin.name` setter (as the timeline name).
    ///
    /// # Errors
    /// Code 3 for an empty name; code 4 for a deleted origin.
    pub fn set_joint_origin_name(&mut self, k: JointOriginKey, name: &str) -> DesignResult<bool> {
        api(|| {
            let i = self.origin_index(k)?;
            self.rename_assembly(i, name)
        })
    }

    pub(crate) fn rename_assembly(&mut self, index: u64, name: &str) -> DesignResult<bool> {
        if name.is_empty() {
            return Err(bad("a name must not be empty"));
        }
        let op = if self.state.entry(index).is_some() {
            Op::RenameEntry(index, name.to_owned())
        } else {
            Op::Assembly(AssemblyOp::Rename(index, name.to_owned()))
        };
        self.commit("rename", true, vec![op])?;
        Ok(true)
    }

    /// `JointOrigin.geometry`.
    ///
    /// # Errors
    /// Code 4 for a deleted origin.
    pub fn joint_origin_geometry(&self, k: JointOriginKey) -> DesignResult<JointGeometry> {
        api(|| {
            let i = self.origin_index(k)?;
            Ok(self.geometry_of_spec(&self.state.assemblies.origins[&i].geometry))
        })
    }

    /// Redefines a joint origin (the roll-back-first setters).
    fn redefine_origin(
        &mut self,
        k: JointOriginKey,
        change: impl FnOnce(&mut GeometrySpec, &mut bool, &mut Option<RefSpec>, &mut Option<RefSpec>),
    ) -> DesignResult<bool> {
        let i = self.origin_index(k)?;
        self.assembly_gate(i)?;
        let r = &self.state.assemblies.origins[&i];
        let (mut g, mut f, mut x, mut z) = (
            r.geometry.clone(),
            r.is_flipped,
            r.x_axis.clone(),
            r.z_axis.clone(),
        );
        change(&mut g, &mut f, &mut x, &mut z);
        if g == r.geometry && f == r.is_flipped && x == r.x_axis && z == r.z_axis {
            return Ok(true);
        }
        self.commit(
            "Edit Joint Origin",
            true,
            vec![Op::Assembly(AssemblyOp::RedefineOrigin {
                index: i,
                geometry: Box::new(g),
                flipped: f,
                x_axis: x,
                z_axis: z,
            })],
        )?;
        Ok(true)
    }

    /// `JointOrigin.geometry` setter (roll back first).
    ///
    /// # Errors
    /// Code 3 for a null geometry or when not rolled back; code 2 without a timeline
    /// object.
    pub fn set_joint_origin_geometry(
        &mut self,
        k: JointOriginKey,
        geometry: Option<&JointGeometry>,
    ) -> DesignResult<bool> {
        api(|| {
            let g = geometry.ok_or_else(|| bad("invalid argument geometry"))?;
            let spec = self.geometry_spec(g)?;
            self.redefine_origin(k, |x, _, _, _| *x = spec)
        })
    }

    /// `JointOrigin.isFlipped`.
    ///
    /// # Errors
    /// Code 4 for a deleted origin.
    pub fn joint_origin_is_flipped(&self, k: JointOriginKey) -> DesignResult<bool> {
        api(|| Ok(self.state.assemblies.origins[&self.origin_index(k)?].is_flipped))
    }

    /// `JointOrigin.isFlipped` setter (roll back first).
    ///
    /// # Errors
    /// As for the geometry setter.
    pub fn set_joint_origin_is_flipped(
        &mut self,
        k: JointOriginKey,
        v: bool,
    ) -> DesignResult<bool> {
        api(|| self.redefine_origin(k, |_, f, _, _| *f = v))
    }

    /// `JointOrigin.xAxisEntity`.
    ///
    /// # Errors
    /// Code 4 for a deleted origin.
    pub fn joint_origin_x_axis_entity(
        &self,
        k: JointOriginKey,
    ) -> DesignResult<Option<ConstructionEntity>> {
        api(|| {
            let r = &self.state.assemblies.origins[&self.origin_index(k)?];
            Ok(r.x_axis.as_ref().map(|x| self.ref_entity(x)))
        })
    }

    /// `JointOrigin.xAxisEntity` setter (roll back first).
    ///
    /// # Errors
    /// As for the geometry setter.
    pub fn set_joint_origin_x_axis_entity(
        &mut self,
        k: JointOriginKey,
        e: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            let spec = e.map(|x| self.ref_spec(x)).transpose()?;
            self.redefine_origin(k, |_, _, x, _| *x = spec)
        })
    }

    /// `JointOrigin.zAxisEntity`.
    ///
    /// # Errors
    /// Code 4 for a deleted origin.
    pub fn joint_origin_z_axis_entity(
        &self,
        k: JointOriginKey,
    ) -> DesignResult<Option<ConstructionEntity>> {
        api(|| {
            let r = &self.state.assemblies.origins[&self.origin_index(k)?];
            Ok(r.z_axis.as_ref().map(|x| self.ref_entity(x)))
        })
    }

    /// `JointOrigin.zAxisEntity` setter (roll back first).
    ///
    /// # Errors
    /// As for the geometry setter.
    pub fn set_joint_origin_z_axis_entity(
        &mut self,
        k: JointOriginKey,
        e: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            let spec = e.map(|x| self.ref_spec(x)).transpose()?;
            self.redefine_origin(k, |_, _, _, z| *z = spec)
        })
    }

    /// `JointOrigin.offsetX`, `offsetY`, `offsetZ` and `angle` (model parameters, in that
    /// order).
    ///
    /// # Errors
    /// Code 4 for a deleted origin.
    pub fn joint_origin_parameters(&self, k: JointOriginKey) -> DesignResult<[ParamKey; 4]> {
        api(|| {
            let p = self.state.assemblies.origins[&self.origin_index(k)?].params;
            Ok(p.map(|i| self.state.param_key(i)))
        })
    }

    /// `JointOrigin.transform`: the placement in its component's space, available even
    /// when the geometry is lost (the last good one), or seen through an occurrence path.
    ///
    /// # Errors
    /// Code 4 for a deleted origin; code 2 when it was never placed.
    pub fn joint_origin_transform(
        &self,
        k: JointOriginKey,
        context: Option<&OccurrencePath>,
    ) -> DesignResult<Transform> {
        api(|| {
            let r = &self.state.assemblies.origins[&self.origin_index(k)?];
            let local = self
                .state
                .origin_placement(r)
                .or(r.placement)
                .ok_or_else(|| DesignError::internal("the joint origin has no placement"))?;
            match context {
                None => Ok(local),
                Some(c) => {
                    let path = self.path_indices(c)?;
                    let t = self
                        .state
                        .path_transform(&path)
                        .ok_or_else(|| DesignError::internal("the occurrence path is not valid"))?;
                    Ok(crate::matrix::multiply(&t, &local))
                }
            }
        })
    }

    /// `JointOrigin.timelineObject` (`None` in a direct design).
    ///
    /// # Errors
    /// Code 4 for a deleted origin.
    pub fn joint_origin_timeline_object(
        &self,
        k: JointOriginKey,
    ) -> DesignResult<Option<EntryKey>> {
        api(|| {
            let i = self.origin_index(k)?;
            Ok(self.state.entry(i).map(|_| self.state.entry_key(i)))
        })
    }

    /// `JointOrigin.deleteMe`.
    ///
    /// # Errors
    /// Code 4 for a deleted origin.
    pub fn delete_joint_origin(&mut self, k: JointOriginKey) -> DesignResult<bool> {
        api(|| {
            let i = self.origin_index(k)?;
            self.delete_assembly(i)
        })
    }

    pub(crate) fn delete_assembly(&mut self, index: u64) -> DesignResult<bool> {
        let op = if self.state.entry(index).is_some() {
            Op::DeleteEntries(vec![index])
        } else {
            Op::Assembly(AssemblyOp::Delete(index))
        };
        self.commit("delete", true, vec![op])?;
        Ok(true)
    }

    /// `JointOrigin.isLightBulbOn`.
    ///
    /// # Errors
    /// Code 4 for a deleted origin.
    pub fn joint_origin_light_bulb(&self, k: JointOriginKey) -> DesignResult<bool> {
        api(|| Ok(self.state.assemblies.origins[&self.origin_index(k)?].light_bulb))
    }

    /// `JointOrigin.isLightBulbOn` setter.
    ///
    /// # Errors
    /// Code 4 for a deleted origin.
    pub fn set_joint_origin_light_bulb(
        &mut self,
        k: JointOriginKey,
        on: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let i = self.origin_index(k)?;
            if self.state.assemblies.origins[&i].light_bulb == on {
                return Ok(true);
            }
            self.commit(
                "visibility",
                true,
                vec![Op::Assembly(AssemblyOp::SetLightBulb(i, on))],
            )?;
            Ok(true)
        })
    }

    /// `JointOrigin.parentComponent`.
    ///
    /// # Errors
    /// Code 4 for a deleted origin.
    pub fn joint_origin_component(&self, k: JointOriginKey) -> DesignResult<ComponentKey> {
        api(|| {
            let i = self.origin_index(k)?;
            Ok(self.component_key(self.state.assemblies.origins[&i].component))
        })
    }

    // =================================================================== joints

    /// `Joints.createInput(geometryOrOriginOne, geometryOrOriginTwo)`.
    ///
    /// # Errors
    /// Code 3 when either side is null.
    pub fn create_joint_input(
        &self,
        component: ComponentKey,
        one: Option<JointSide>,
        two: Option<JointSide>,
    ) -> DesignResult<JointInput> {
        api(|| {
            self.component_index(component)?;
            let one = one.ok_or_else(|| bad("invalid argument geometryOrOriginOne"))?;
            let two = two.ok_or_else(|| bad("invalid argument geometryOrOriginTwo"))?;
            Ok(JointInput::new(component, one, two))
        })
    }

    /// `Joints.add(input)`: the joint is created and the assembly solved.
    ///
    /// # Errors
    /// Code 3 when a side's occurrence path does not resolve, when side one's
    /// occurrence is grounded (or is the root component), or when both sides are on the
    /// same occurrence.
    pub fn add_joint(&mut self, input: &JointInput) -> DesignResult<AssemblyKey> {
        api(|| {
            let component = self.component_index(input.component)?;
            let one = self.side_spec(&input.one)?;
            let two = self.side_spec(&input.two)?;
            let p1 = self.side_path(&input.one)?;
            let p2 = self.side_path(&input.two)?;
            for p in [&p1, &p2] {
                if !p.is_empty() && self.state.path_context(p).is_none() {
                    return Err(bad("the joint's occurrence paths are not valid"));
                }
            }
            if self.side_grounded(&p1) {
                return Err(bad(
                    "the first component to move is grounded and cannot move",
                ));
            }
            if p1 == p2 {
                return Err(bad("both sides of the joint are on the same occurrence"));
            }
            let motion = motion_spec(self, input.setters.motion())?;
            let mut expressions = Vec::new();
            for (v, unit) in [
                (&input.angle_x, SlotUnit::Angle),
                (&input.angle_y, SlotUnit::Angle),
                (&input.angle, SlotUnit::Angle),
                (&input.offset_x, SlotUnit::Length),
                (&input.offset_y, SlotUnit::Length),
                (&input.offset, SlotUnit::Length),
            ] {
                expressions.push(self.expression_of(v.as_ref(), unit)?);
            }
            let index = self.state.next_index;
            self.commit(
                "Joint",
                true,
                vec![Op::Assembly(AssemblyOp::AddJoint(Box::new(AddJoint {
                    component,
                    as_built: false,
                    one: Some(one),
                    two: Some(two),
                    occurrence_one: p1,
                    occurrence_two: p2,
                    motion,
                    expressions,
                    flipped: input.is_flipped,
                    x_flipped: input.x_flipped,
                })))],
            )?;
            Ok(self.assembly_key(index))
        })
    }

    /// `Component.joints` (`item`, `count`).
    ///
    /// # Errors
    /// Code 3 for a foreign component.
    pub fn joints(&self, component: ComponentKey) -> DesignResult<Vec<AssemblyKey>> {
        self.assembly_list(component, AssemblyKind::Joint)
    }

    /// `Component.asBuiltJoints`.
    ///
    /// # Errors
    /// Code 3 for a foreign component.
    pub fn as_built_joints(&self, component: ComponentKey) -> DesignResult<Vec<AssemblyKey>> {
        self.assembly_list(component, AssemblyKind::AsBuiltJoint)
    }

    /// `Component.rigidGroups`.
    ///
    /// # Errors
    /// Code 3 for a foreign component.
    pub fn rigid_groups(&self, component: ComponentKey) -> DesignResult<Vec<AssemblyKey>> {
        self.assembly_list(component, AssemblyKind::RigidGroup)
    }

    /// `Component.motionLinks`.
    ///
    /// # Errors
    /// Code 3 for a foreign component.
    pub fn motion_links(&self, component: ComponentKey) -> DesignResult<Vec<AssemblyKey>> {
        self.assembly_list(component, AssemblyKind::MotionLink)
    }

    /// `Component.tangentRelationships`.
    ///
    /// # Errors
    /// Code 3 for a foreign component.
    pub fn tangent_relationships(&self, component: ComponentKey) -> DesignResult<Vec<AssemblyKey>> {
        self.assembly_list(component, AssemblyKind::TangentRelationship)
    }

    fn assembly_list(
        &self,
        component: ComponentKey,
        kind: AssemblyKind,
    ) -> DesignResult<Vec<AssemblyKey>> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self
                .owned(c, &[kind])
                .into_iter()
                .map(|i| self.assembly_key(i))
                .collect())
        })
    }

    /// `itemByName` of an assembly collection (`None` when absent).
    ///
    /// # Errors
    /// Code 3 for a foreign component.
    pub fn assembly_item_by_name(
        &self,
        component: ComponentKey,
        kind: AssemblyKind,
        name: &str,
    ) -> DesignResult<Option<AssemblyKey>> {
        api(|| {
            Ok(self
                .assembly_list(component, kind)?
                .into_iter()
                .find(|k| self.state.assemblies.name(k.index) == Some(name)))
        })
    }

    /// The name of a joint, as-built joint, rigid group, motion link or tangent
    /// relationship.
    ///
    /// # Errors
    /// Code 4 for a deleted object.
    pub fn assembly_name(&self, k: &AssemblyKey) -> DesignResult<String> {
        api(|| {
            let i = self.assembly_index(k, &ALL)?;
            Ok(self.state.assemblies.name(i).unwrap_or_default().to_owned())
        })
    }

    /// The `name` setter (as the timeline name).
    ///
    /// # Errors
    /// Code 3 for an empty name; code 4 for a deleted object.
    pub fn set_assembly_name(&mut self, k: &AssemblyKey, name: &str) -> DesignResult<bool> {
        api(|| {
            let i = self.assembly_index(k, &ALL)?;
            self.rename_assembly(i, name)
        })
    }

    /// `deleteMe`. An assembly constraint set whose timeline entry is rolled back first
    /// rolls the timeline forward to the end (its own step), then is deleted.
    ///
    /// # Errors
    /// Code 4 for a deleted object.
    pub fn delete_assembly_object(&mut self, k: &AssemblyKey) -> DesignResult<bool> {
        api(|| {
            let i = self.assembly_index(k, &ALL)?;
            if self.state.assemblies.kind(i) == Some(AssemblyKind::ConstraintSet)
                && self.state.entry(i).is_some()
                && self.state.is_rolled_back(i)
            {
                let end = self.state.entries.len();
                self.commit(crate::design::ROLL_LABEL, true, vec![Op::SetMarker(end)])
                    .map_err(|_| bad("the timeline could not be rolled forward"))?;
            }
            self.delete_assembly(i)
        })
    }

    /// `timelineObject` (`None` in a direct design).
    ///
    /// # Errors
    /// Code 4 for a deleted object.
    pub fn assembly_timeline_object(&self, k: &AssemblyKey) -> DesignResult<Option<EntryKey>> {
        api(|| {
            let i = self.assembly_index(k, &ALL)?;
            Ok(self.state.entry(i).map(|_| self.state.entry_key(i)))
        })
    }

    /// `isSuppressed`.
    ///
    /// # Errors
    /// Code 4 for a deleted object.
    pub fn assembly_is_suppressed(&self, k: &AssemblyKey) -> DesignResult<bool> {
        api(|| {
            let i = self.assembly_index(k, &ALL)?;
            Ok(self.state.entry(i).is_some_and(|e| e.suppressed))
        })
    }

    /// `isSuppressed` setter.
    ///
    /// # Errors
    /// Code 4 for a deleted object; code 3 in a direct design.
    pub fn set_assembly_suppressed(&mut self, k: &AssemblyKey, on: bool) -> DesignResult<bool> {
        api(|| {
            let i = self.assembly_index(k, &ALL)?;
            if self.state.entry(i).is_none() {
                return Err(bad("an object without history cannot be suppressed"));
            }
            let key = self.state.entry_key(i);
            self.set_suppressed(&[crate::types::Entity::TimelineObject(key)], on)
        })
    }

    /// `healthState` (healthy in a direct design).
    ///
    /// # Errors
    /// Code 4 for a deleted object.
    pub fn assembly_health_state(&self, k: &AssemblyKey) -> DesignResult<HealthState> {
        api(|| {
            let i = self.assembly_index(k, &ALL)?;
            match self.state.entry(i) {
                Some(_) => self.health_state(self.state.entry_key(i)),
                None => Ok(HealthState::HealthyFeatureHealthState),
            }
        })
    }

    /// `errorOrWarningMessage`.
    ///
    /// # Errors
    /// Code 4 for a deleted object.
    pub fn assembly_error_or_warning_message(&self, k: &AssemblyKey) -> DesignResult<String> {
        api(|| {
            let i = self.assembly_index(k, &ALL)?;
            match self.state.entry(i) {
                Some(_) => self.error_or_warning_message(self.state.entry_key(i)),
                None => Ok(String::new()),
            }
        })
    }

    /// `parentComponent`.
    ///
    /// # Errors
    /// Code 4 for a deleted object.
    pub fn assembly_component(&self, k: &AssemblyKey) -> DesignResult<ComponentKey> {
        api(|| {
            let i = self.assembly_index(k, &ALL)?;
            let a = &self.state.assemblies;
            let c = a
                .joints
                .get(&i)
                .map(|r| r.component)
                .or_else(|| a.rigid_groups.get(&i).map(|r| r.component))
                .or_else(|| a.links.get(&i).map(|r| r.component))
                .or_else(|| a.tangents.get(&i).map(|r| r.component))
                .unwrap_or(ROOT);
            Ok(self.component_key(c))
        })
    }

    /// `createForAssemblyContext(occurrence)`: the object seen through an occurrence of
    /// its component.
    ///
    /// # Errors
    /// Code 3 for a proxy or an occurrence of another component.
    pub fn assembly_create_for_assembly_context(
        &self,
        k: &AssemblyKey,
        occurrence: &OccurrencePath,
    ) -> DesignResult<AssemblyKey> {
        api(|| {
            if k.is_proxy() {
                return Err(bad("the object is already a proxy"));
            }
            let component = self.assembly_component(k)?.index;
            let path = self.path_indices(occurrence)?;
            let last = path[path.len() - 1];
            if self.state.occurrences.get(&last).map(|o| o.component) != Some(component) {
                return Err(bad(
                    "the occurrence does not reference the object's component",
                ));
            }
            Ok(AssemblyKey {
                context: path,
                ..k.clone()
            })
        })
    }

    /// `nativeObject` of a proxy.
    #[must_use]
    pub fn assembly_native_object(&self, k: &AssemblyKey) -> AssemblyKey {
        AssemblyKey {
            context: Vec::new(),
            ..k.clone()
        }
    }

    /// `assemblyContext` of a proxy.
    #[must_use]
    pub fn assembly_context(&self, k: &AssemblyKey) -> Option<OccurrencePath> {
        self.occurrence_path(&k.context)
    }

    fn joint(&self, k: &AssemblyKey) -> DesignResult<&super::store::JointRecord> {
        let i = self.assembly_index(k, &[AssemblyKind::Joint, AssemblyKind::AsBuiltJoint])?;
        Ok(&self.state.assemblies.joints[&i])
    }

    /// `Joint.geometryOrOriginOne`.
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn joint_side_one(&self, k: &AssemblyKey) -> DesignResult<Option<JointSide>> {
        api(|| Ok(self.joint(k)?.one.as_ref().map(|s| self.side_of_spec(s))))
    }

    /// `Joint.geometryOrOriginTwo`.
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn joint_side_two(&self, k: &AssemblyKey) -> DesignResult<Option<JointSide>> {
        api(|| Ok(self.joint(k)?.two.as_ref().map(|s| self.side_of_spec(s))))
    }

    /// Redefines a joint through the roll-back-first gate; the current value returns
    /// true without a transaction.
    fn redefine_joint(
        &mut self,
        k: &AssemblyKey,
        change: impl FnOnce(&Self, &mut RedefineJoint) -> DesignResult<()>,
    ) -> DesignResult<bool> {
        let i = self.assembly_index(k, &[AssemblyKind::Joint, AssemblyKind::AsBuiltJoint])?;
        self.assembly_gate(i)?;
        let j = &self.state.assemblies.joints[&i];
        let mut r = RedefineJoint {
            index: i,
            one: j.one.clone(),
            two: j.two.clone(),
            occurrence_one: j.occurrence_one.clone(),
            occurrence_two: j.occurrence_two.clone(),
            motion: j.motion.clone(),
            flipped: j.is_flipped,
            x_flipped: j.x_flipped,
        };
        change(self, &mut r)?;
        let j = &self.state.assemblies.joints[&i];
        if r.one == j.one
            && r.two == j.two
            && r.motion == j.motion
            && r.flipped == j.is_flipped
            && r.x_flipped == j.x_flipped
            && r.occurrence_one == j.occurrence_one
            && r.occurrence_two == j.occurrence_two
        {
            return Ok(true);
        }
        self.commit(
            "Edit Joint",
            true,
            vec![Op::Assembly(AssemblyOp::RedefineJoint(Box::new(r)))],
        )?;
        Ok(true)
    }

    /// `Joint.geometryOrOriginOne` setter (roll back first).
    ///
    /// # Errors
    /// Code 3 for a null side or when not rolled back; code 2 without a timeline object.
    pub fn set_joint_side_one(
        &mut self,
        k: &AssemblyKey,
        side: Option<&JointSide>,
    ) -> DesignResult<bool> {
        api(|| {
            let side = side.ok_or_else(|| bad("invalid argument geometryOrOriginOne"))?;
            let spec = self.side_spec(side)?;
            let path = self.side_path(side)?;
            self.redefine_joint(k, |_, r| {
                r.one = Some(spec);
                r.occurrence_one = path;
                Ok(())
            })
        })
    }

    /// `Joint.geometryOrOriginTwo` setter (roll back first).
    ///
    /// # Errors
    /// As for side one.
    pub fn set_joint_side_two(
        &mut self,
        k: &AssemblyKey,
        side: Option<&JointSide>,
    ) -> DesignResult<bool> {
        api(|| {
            let side = side.ok_or_else(|| bad("invalid argument geometryOrOriginTwo"))?;
            let spec = self.side_spec(side)?;
            let path = self.side_path(side)?;
            self.redefine_joint(k, |_, r| {
                r.two = Some(spec);
                r.occurrence_two = path;
                Ok(())
            })
        })
    }

    /// `Joint.isFlipped`.
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn joint_is_flipped(&self, k: &AssemblyKey) -> DesignResult<bool> {
        api(|| Ok(self.joint(k)?.is_flipped))
    }

    /// `Joint.isFlipped` setter (roll back first).
    ///
    /// # Errors
    /// Code 3 when not rolled back; code 2 without a timeline object.
    pub fn set_joint_is_flipped(&mut self, k: &AssemblyKey, v: bool) -> DesignResult<bool> {
        api(|| {
            self.redefine_joint(k, |_, r| {
                r.flipped = v;
                Ok(())
            })
        })
    }

    /// `Joint.isXAxisAlignmentFlipped`.
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn joint_is_x_axis_alignment_flipped(&self, k: &AssemblyKey) -> DesignResult<bool> {
        api(|| Ok(self.joint(k)?.x_flipped))
    }

    /// `Joint.isXAxisAlignmentFlipped` setter (roll back first).
    ///
    /// # Errors
    /// As for `isFlipped`.
    pub fn set_joint_is_x_axis_alignment_flipped(
        &mut self,
        k: &AssemblyKey,
        v: bool,
    ) -> DesignResult<bool> {
        api(|| {
            self.redefine_joint(k, |_, r| {
                r.x_flipped = v;
                Ok(())
            })
        })
    }

    /// `Joint.angleX`, `angleY`, `angle`, `offsetX`, `offsetY`, `offset` (model
    /// parameters in that order; empty for an as-built joint).
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn joint_parameters(&self, k: &AssemblyKey) -> DesignResult<Vec<ParamKey>> {
        api(|| {
            Ok(self
                .joint(k)?
                .params
                .iter()
                .map(|p| self.state.param_key(*p))
                .collect())
        })
    }

    /// `setAs*JointMotion` (and the direction and custom-entity setters of a motion,
    /// which redefine it the same way; roll back first). An as-built joint may take a
    /// replacement geometry, ignored for a rigid motion.
    ///
    /// # Errors
    /// Code 3 when not rolled back; code 2 without a timeline object.
    pub fn set_joint_motion(
        &mut self,
        k: &AssemblyKey,
        motion: &InputMotion,
        geometry: Option<&JointGeometry>,
    ) -> DesignResult<bool> {
        api(|| {
            let spec = motion_spec(self, Some(motion))?;
            let as_built = self.joint(k)?.as_built;
            let g = match (as_built, geometry, motion) {
                (true, Some(g), m) if !matches!(m, InputMotion::Rigid) => {
                    Some(SideSpec::Geometry(self.geometry_spec(g)?))
                }
                _ => None,
            };
            self.redefine_joint(k, |_, r| {
                r.motion = spec;
                if g.is_some() {
                    r.one = g;
                }
                Ok(())
            })
        })
    }

    /// `jointMotion`.
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn joint_motion(&self, k: &AssemblyKey) -> DesignResult<JointMotionView> {
        api(|| {
            let j = self.joint(k)?;
            let frame = self.joint_world_frames(k).ok().map(|(_, two)| two);
            let f = frame.map(|t| super::frame::Frame::from_transform(&t));
            let dirs: Vec<&Direction> = match &j.motion {
                MotionSpec::Rigid => vec![],
                MotionSpec::Revolute { axis } | MotionSpec::Cylindrical { axis } => vec![axis],
                MotionSpec::Slider { direction } => vec![direction],
                MotionSpec::PinSlot { axis, slide } => vec![axis, slide],
                MotionSpec::Planar { normal, .. } => vec![normal],
                MotionSpec::Ball { pitch, yaw } => vec![pitch, yaw],
            };
            let vector = |d: &Direction| -> Option<[f64; 3]> {
                let f = f.as_ref()?;
                let custom = d
                    .custom()
                    .and_then(|r| super::record::entity_direction(&self.state, r));
                super::motion::direction_vector(d, f, custom)
            };
            let mut vectors: Vec<Option<[f64; 3]>> = dirs.iter().map(|d| vector(d)).collect();
            // A ball's yaw axis is turned by the pitch, and its roll axis is the pitch
            // axis turned by the pitch and the yaw.
            let mut ball_roll = None;
            if let (MotionSpec::Ball { .. }, Some(_), Some(p), Some(y)) = (
                &j.motion,
                f.as_ref(),
                vectors.first().copied().flatten(),
                vectors.get(1).copied().flatten(),
            ) {
                let v = self.state.joint_values(k.index);
                let pitch = v.first().copied().unwrap_or(0.0);
                let yaw = v.get(1).copied().unwrap_or(0.0);
                let rp = super::align::rotation(p, pitch);
                let turned_yaw = crate::matrix::apply_point(&rp, y);
                let both = crate::matrix::multiply(&super::align::rotation(turned_yaw, yaw), &rp);
                vectors[1] = Some(turned_yaw);
                ball_roll = Some(crate::matrix::apply_point(&both, p));
            }
            let mut extra = Vec::new();
            match &j.motion {
                MotionSpec::Planar { normal, primary } => {
                    if let (Some(f), Some(n)) = (f.as_ref(), vectors[0]) {
                        let p = primary
                            .as_ref()
                            .and_then(|r| super::record::entity_direction(&self.state, r));
                        let (a, b) = match p {
                            Some(p) => (p, crate::properties::solid::cross(n, p)),
                            None => super::motion::planar_slides(normal, f, n),
                        };
                        extra.push(a);
                        extra.push(b);
                    }
                }
                MotionSpec::Ball { .. } => extra.extend(ball_roll),
                _ => {}
            }
            Ok(JointMotionView {
                joint_type: j.motion.joint_type(),
                directions: dirs.iter().map(|d| direction_value(d)).collect(),
                custom_entities: dirs
                    .iter()
                    .map(|d| d.custom().map(|r| self.ref_entity(r)))
                    .collect(),
                vectors,
                custom_primary: match &j.motion {
                    MotionSpec::Planar {
                        primary: Some(p), ..
                    } => Some(self.ref_entity(p)),
                    _ => None,
                },
                extra_vectors: extra,
            })
        })
    }

    /// The current value of a degree of freedom (`rotationValue`, `slideValue`,
    /// `primarySlideValue`, `pitchValue` ...), by index in motion order.
    ///
    /// # Errors
    /// Code 4 for a deleted joint; code 3 for a degree of freedom the motion lacks.
    pub fn joint_value(&self, k: &AssemblyKey, dof: usize) -> DesignResult<f64> {
        api(|| {
            let i = self.joint(k).map(|_| k.index)?;
            self.state
                .joint_values(i)
                .get(dof)
                .copied()
                .ok_or_else(|| bad("the motion has no such value"))
        })
    }

    /// Sets a degree-of-freedom value: the Drive Joints command. The value is passed on
    /// rounded to the display precision (a tenth of a degree for a rotation). A drive the
    /// assembly cannot follow changes nothing and returns true.
    ///
    /// # Errors
    /// Code 4 for a deleted joint; code 3 for a degree of freedom the motion lacks; code 2
    /// for a locked joint (the drive request refuses it and nothing moves).
    pub fn set_joint_value(
        &mut self,
        k: &AssemblyKey,
        dof: usize,
        value: f64,
    ) -> DesignResult<bool> {
        api(|| {
            let j = self.joint(k)?;
            if dof >= j.dofs.len() {
                return Err(bad("the motion has no such value"));
            }
            if j.locked {
                return Err(DesignError::internal(
                    "a locked degree of freedom cannot be driven",
                ));
            }
            let rotation =
                j.motion.dofs().get(dof) == Some(&crate::assemblies::motion::DofKind::Rotation);
            let value = self.rounded_drive(value, rotation);
            let i = k.index;
            self.commit(
                "Drive Joints",
                true,
                vec![Op::Assembly(AssemblyOp::Drive(i, dof, value))],
            )?;
            Ok(true)
        })
    }

    /// The limits of a degree of freedom (`rotationLimits`, `slideLimits` ...).
    ///
    /// # Errors
    /// Code 4 for a deleted joint; code 3 for a degree of freedom the motion lacks.
    pub fn joint_limits(&self, k: &AssemblyKey, dof: usize) -> DesignResult<Limits> {
        api(|| {
            self.joint(k)?;
            self.state
                .dof_limits(k.index, dof)
                .ok_or_else(|| bad("the motion has no such value"))
        })
    }

    /// Replaces the limits of a degree of freedom (each `JointLimits` setter): refused
    /// when both ends are enabled and the maximum is below the minimum.
    ///
    /// # Errors
    /// Code 3 for limits that are refused or a degree of freedom the motion lacks.
    pub fn set_joint_limits(
        &mut self,
        k: &AssemblyKey,
        dof: usize,
        limits: Limits,
    ) -> DesignResult<bool> {
        api(|| {
            let j = self.joint(k)?;
            let d = j
                .dofs
                .get(dof)
                .ok_or_else(|| bad("the motion has no such value"))?;
            if !limits.valid() {
                return Err(bad("the maximum must not be below the minimum"));
            }
            if d.limits == limits {
                return Ok(true);
            }
            let i = k.index;
            self.commit(
                "Joint Limits",
                true,
                vec![Op::Assembly(AssemblyOp::SetLimits(i, dof, limits))],
            )?;
            Ok(true)
        })
    }

    /// `Joint.isLocked`: true when the joint is not rigid and its values are locked.
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn joint_is_locked(&self, k: &AssemblyKey) -> DesignResult<bool> {
        api(|| {
            let j = self.joint(k)?;
            Ok(j.motion != MotionSpec::Rigid && j.locked)
        })
    }

    /// `Joint.isLocked` setter: refused for a rigid joint; the current state returns
    /// true at once; otherwise one undoable step that re-solves the assembly.
    ///
    /// # Errors
    /// Code 3 for a rigid joint.
    pub fn set_joint_is_locked(&mut self, k: &AssemblyKey, on: bool) -> DesignResult<bool> {
        api(|| {
            let j = self.joint(k)?;
            if j.motion == MotionSpec::Rigid {
                return Err(bad("a rigid joint cannot be locked"));
            }
            if j.locked == on {
                return Ok(true);
            }
            let i = k.index;
            self.commit(
                "Lock",
                true,
                vec![Op::Assembly(AssemblyOp::SetLocked(i, on))],
            )?;
            Ok(true)
        })
    }

    /// `occurrenceOne` (`None` for the root component).
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn joint_occurrence_one(&self, k: &AssemblyKey) -> DesignResult<Option<OccurrencePath>> {
        api(|| {
            let p: Vec<u64> = k
                .context
                .iter()
                .chain(&self.joint(k)?.occurrence_one)
                .copied()
                .collect();
            Ok(self.occurrence_path(&p))
        })
    }

    /// `occurrenceTwo` (`None` for the root component).
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn joint_occurrence_two(&self, k: &AssemblyKey) -> DesignResult<Option<OccurrencePath>> {
        api(|| {
            let p: Vec<u64> = k
                .context
                .iter()
                .chain(&self.joint(k)?.occurrence_two)
                .copied()
                .collect();
            Ok(self.occurrence_path(&p))
        })
    }

    /// The world placements of the two joint frames (`geometryOneTransform`,
    /// `geometryTwoTransform`; an as-built joint's `transform` is the first): the last
    /// good frames when a geometry is lost.
    ///
    /// # Errors
    /// Code 4 for a deleted joint; code 2 when the joint never resolved.
    pub fn joint_world_frames(&self, k: &AssemblyKey) -> DesignResult<(Transform, Transform)> {
        api(|| {
            let j = self.joint(k)?;
            let (a, b) = j
                .frames
                .ok_or_else(|| DesignError::internal("the joint has no placement"))?;
            let place = |path: &[u64], f: &Transform| -> Transform {
                let full: Vec<u64> = k.context.iter().chain(path).copied().collect();
                if full.is_empty() {
                    *f
                } else {
                    crate::matrix::multiply(
                        &self.state.path_transform(&full).unwrap_or(IDENTITY),
                        f,
                    )
                }
            };
            if j.as_built {
                return Ok((place(&j.occurrence_one, &a), place(&j.occurrence_two, &b)));
            }
            let side = |s: &Option<SideSpec>, path: &[u64], last: &Transform| -> Transform {
                let ctx = match s {
                    Some(SideSpec::Geometry(g)) => spec_context(&g.entity_one),
                    _ => path.to_vec(),
                };
                place(&ctx, last)
            };
            Ok((
                side(&j.one, &j.occurrence_one, &a),
                side(&j.two, &j.occurrence_two, &b),
            ))
        })
    }

    /// The motion links that use a joint (`Joint.motionLinks`).
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn joint_motion_links(&self, k: &AssemblyKey) -> DesignResult<Vec<AssemblyKey>> {
        api(|| {
            self.joint(k)?;
            Ok(self
                .state
                .assemblies
                .links
                .iter()
                .filter(|(i, l)| {
                    self.assembly_live(**i)
                        && (l.joint_one == k.index || l.joint_two == Some(k.index))
                })
                .map(|(i, _)| self.assembly_key(*i))
                .collect())
        })
    }

    /// `isLightBulbOn` of a joint.
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn joint_light_bulb(&self, k: &AssemblyKey) -> DesignResult<bool> {
        api(|| Ok(self.joint(k)?.light_bulb))
    }

    /// `Joint.isVisible`: the owning component is visible in the joint's occurrence
    /// context, its Joints folder light bulb is on and the joint's own light bulb is on.
    /// The design-level object visibility settings play no part.
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn joint_is_visible(&self, k: &AssemblyKey) -> DesignResult<bool> {
        api(|| {
            let j = self.joint(k)?;
            let folder = self
                .state
                .components
                .get(&j.component)
                .is_some_and(|c| c.folder_bulb(crate::types::ComponentFolder::Joints));
            Ok(j.light_bulb && folder && self.state.path_visible(&k.context))
        })
    }

    /// `isLightBulbOn` setter of a joint.
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn set_joint_light_bulb(&mut self, k: &AssemblyKey, on: bool) -> DesignResult<bool> {
        api(|| {
            if self.joint(k)?.light_bulb == on {
                return Ok(true);
            }
            let i = k.index;
            self.commit(
                "visibility",
                true,
                vec![Op::Assembly(AssemblyOp::SetLightBulb(i, on))],
            )?;
            Ok(true)
        })
    }

    // =================================================================== as-built joints

    /// `AsBuiltJoints.createInput(occurrenceOne, occurrenceTwo, geometry)`.
    ///
    /// # Errors
    /// Code 3 for a foreign component.
    pub fn create_as_built_joint_input(
        &self,
        component: ComponentKey,
        occurrence_one: OccurrencePath,
        occurrence_two: OccurrencePath,
        geometry: Option<JointGeometry>,
    ) -> DesignResult<AsBuiltJointInput> {
        api(|| {
            self.component_index(component)?;
            Ok(AsBuiltJointInput {
                component,
                occurrence_one,
                occurrence_two,
                geometry,
                setters: MotionSetters::default(),
            })
        })
    }

    /// `AsBuiltJoints.add(input)`: the joint is defined at the current positions; nothing
    /// moves.
    ///
    /// # Errors
    /// Code 3 in a direct-modelling design, for a non-rigid motion without a geometry,
    /// invalid occurrences or both
    /// occurrences the same.
    pub fn add_as_built_joint(&mut self, input: &AsBuiltJointInput) -> DesignResult<AssemblyKey> {
        api(|| {
            let component = self.component_index(input.component)?;
            if self.state.design_type == crate::types::DesignType::Direct {
                return Err(bad(
                    "AsBuiltJointInput is only supported in parametric designs",
                ));
            }
            let p1 = self.path_indices(&input.occurrence_one)?;
            let p2 = self.path_indices(&input.occurrence_two)?;
            if p1 == p2 {
                return Err(bad("both sides of the joint are on the same occurrence"));
            }
            let motion = motion_spec(self, input.setters.motion())?;
            let one = match (&input.geometry, &motion) {
                (Some(g), _) => Some(SideSpec::Geometry(self.geometry_spec(g)?)),
                (None, MotionSpec::Rigid) => None,
                (None, _) => return Err(bad("no valid position was given for the joint")),
            };
            let index = self.state.next_index;
            self.commit(
                "As-built Joint",
                true,
                vec![Op::Assembly(AssemblyOp::AddJoint(Box::new(AddJoint {
                    component,
                    as_built: true,
                    one,
                    two: None,
                    occurrence_one: p1,
                    occurrence_two: p2,
                    motion,
                    expressions: Vec::new(),
                    flipped: false,
                    x_flipped: false,
                })))],
            )?;
            Ok(self.assembly_key(index))
        })
    }

    /// `AsBuiltJoint.geometry`.
    ///
    /// # Errors
    /// Code 4 for a deleted joint.
    pub fn as_built_joint_geometry(&self, k: &AssemblyKey) -> DesignResult<Option<JointGeometry>> {
        api(|| {
            let i = self.assembly_index(k, &[AssemblyKind::AsBuiltJoint])?;
            Ok(match &self.state.assemblies.joints[&i].one {
                Some(SideSpec::Geometry(g)) => Some(self.geometry_of_spec(g)),
                _ => None,
            })
        })
    }

    /// `AsBuiltJoint.geometry` setter (roll back first): refused for a null geometry and
    /// for a rigid as-built joint.
    ///
    /// # Errors
    /// Code 3 as above or when not rolled back.
    pub fn set_as_built_joint_geometry(
        &mut self,
        k: &AssemblyKey,
        geometry: Option<&JointGeometry>,
    ) -> DesignResult<bool> {
        api(|| {
            let i = self.assembly_index(k, &[AssemblyKind::AsBuiltJoint])?;
            let g = geometry.ok_or_else(|| bad("invalid argument geometry"))?;
            self.assembly_gate(i)?;
            if self.state.assemblies.joints[&i].motion == MotionSpec::Rigid {
                return Err(bad("a rigid as-built joint has no geometry"));
            }
            let spec = SideSpec::Geometry(self.geometry_spec(g)?);
            self.redefine_joint(k, |_, r| {
                r.one = Some(spec);
                Ok(())
            })
        })
    }

    // =================================================================== rigid groups

    /// `RigidGroups.add(occurrences, includeChildren)`.
    ///
    /// # Errors
    /// Code 3 for a null or empty occurrence list.
    pub fn add_rigid_group(
        &mut self,
        component: ComponentKey,
        occurrences: Option<&[OccurrencePath]>,
        include_children: bool,
    ) -> DesignResult<AssemblyKey> {
        api(|| {
            let component = self.component_index(component)?;
            let paths = self.rigid_members(occurrences)?;
            let index = self.state.next_index;
            self.commit(
                "Rigid Group",
                true,
                vec![Op::Assembly(AssemblyOp::AddRigidGroup {
                    component,
                    occurrences: paths,
                    include_children,
                })],
            )?;
            Ok(self.assembly_key(index))
        })
    }

    fn rigid_members(&self, occurrences: Option<&[OccurrencePath]>) -> DesignResult<Vec<Vec<u64>>> {
        let list = occurrences.ok_or_else(|| bad("invalid argument occurrences"))?;
        if list.is_empty() {
            return Err(bad("invalid argument occurrences"));
        }
        list.iter().map(|o| self.path_indices(o)).collect()
    }

    /// `RigidGroup.setOccurrences(occurrences, includeChildren)` (roll back first).
    ///
    /// # Errors
    /// Code 3 for a null or empty list or when not rolled back.
    pub fn set_rigid_group_occurrences(
        &mut self,
        k: &AssemblyKey,
        occurrences: Option<&[OccurrencePath]>,
        include_children: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let i = self.assembly_index(k, &[AssemblyKind::RigidGroup])?;
            let paths = self.rigid_members(occurrences)?;
            self.assembly_gate(i)?;
            let g = &self.state.assemblies.rigid_groups[&i];
            if g.occurrences == paths && g.include_children == include_children {
                return Ok(true);
            }
            self.commit(
                "Edit Rigid Group",
                true,
                vec![Op::Assembly(AssemblyOp::SetRigidGroup {
                    index: i,
                    occurrences: paths,
                    include_children,
                })],
            )?;
            Ok(true)
        })
    }

    /// `RigidGroup.occurrences`.
    ///
    /// # Errors
    /// Code 4 for a deleted group.
    pub fn rigid_group_occurrences(&self, k: &AssemblyKey) -> DesignResult<Vec<OccurrencePath>> {
        api(|| {
            let i = self.assembly_index(k, &[AssemblyKind::RigidGroup])?;
            Ok(self.state.assemblies.rigid_groups[&i]
                .occurrences
                .iter()
                .filter_map(|p| {
                    let full: Vec<u64> = k.context.iter().chain(p).copied().collect();
                    self.occurrence_path(&full)
                })
                .collect())
        })
    }

    /// `RigidGroup.isVisible`: whether every member occurrence is visible.
    ///
    /// # Errors
    /// Code 4 for a deleted group.
    pub fn rigid_group_is_visible(&self, k: &AssemblyKey) -> DesignResult<bool> {
        api(|| {
            let members = self.rigid_group_occurrences(k)?;
            Ok(members.iter().all(|m| self.state.path_visible(&m.path)))
        })
    }

    /// `RigidGroup.isVisible` setter: shows or hides the member occurrences.
    ///
    /// # Errors
    /// Code 4 for a deleted group.
    pub fn set_rigid_group_is_visible(&mut self, k: &AssemblyKey, on: bool) -> DesignResult<bool> {
        api(|| {
            for m in self.rigid_group_occurrences(k)? {
                self.set_occurrence_light_bulb(&m, on)?;
            }
            Ok(true)
        })
    }

    // =================================================================== motion links

    /// `MotionLinks.createInput(jointOne, jointTwo)`: refused for a missing first joint,
    /// a rigid joint on either side, and a single joint with fewer than two motions.
    /// The motions default to the first motion of joint one and the last motion of joint
    /// two (of joint one without a second joint); each value to a full turn for a
    /// rotation and 1 cm for a slide.
    ///
    /// # Errors
    /// Code 3 as above.
    pub fn create_motion_link_input(
        &self,
        component: ComponentKey,
        joint_one: Option<&AssemblyKey>,
        joint_two: Option<&AssemblyKey>,
    ) -> DesignResult<MotionLinkInput> {
        api(|| {
            self.component_index(component)?;
            let one = joint_one.ok_or_else(|| bad("invalid argument jointOne"))?;
            let m1 = self.joint(one)?.motion.clone();
            let m2 = match joint_two {
                Some(t) => Some(self.joint(t)?.motion.clone()),
                None => None,
            };
            if m1 == MotionSpec::Rigid || m2.as_ref() == Some(&MotionSpec::Rigid) {
                return Err(bad("a rigid joint cannot be linked"));
            }
            if m2.is_none() && m1.dofs().len() < 2 {
                return Err(bad("the joint has only one motion"));
            }
            let motions_one = link_motions(m1.joint_type());
            let motions_two =
                link_motions(m2.as_ref().map_or(m1.joint_type(), MotionSpec::joint_type));
            let motion_one = motions_one[0];
            let motion_two = motions_two[motions_two.len() - 1];
            Ok(MotionLinkInput {
                component,
                joint_one: one.clone(),
                joint_two: joint_two.cloned(),
                motion_one,
                motion_two,
                value_one: default_link_value(motion_one),
                value_two: default_link_value(motion_two),
                is_reversed: false,
            })
        })
    }

    /// `MotionLinks.add(input)`.
    ///
    /// # Errors
    /// Code 3 for a motion that is not the joint's, the same motion of one joint twice,
    /// or a link that already exists between the same joint motions.
    pub fn add_motion_link(&mut self, input: &MotionLinkInput) -> DesignResult<AssemblyKey> {
        api(|| {
            let component = self.component_index(input.component)?;
            let j1 = self.assembly_index(&input.joint_one, &JOINTS)?;
            let j2 = input
                .joint_two
                .as_ref()
                .map(|k| self.assembly_index(k, &JOINTS))
                .transpose()?;
            self.check_link(j1, j2, input.motion_one, input.motion_two, None)?;
            let values = [
                self.expression_with(Some(&input.value_one), link_unit(input.motion_one), 7)?,
                self.expression_with(Some(&input.value_two), link_unit(input.motion_two), 7)?,
            ];
            let index = self.state.next_index;
            self.commit(
                "Motion Link",
                true,
                vec![Op::Assembly(AssemblyOp::AddLink(Box::new(AddLink {
                    component,
                    joint_one: j1,
                    joint_two: j2,
                    motion_one: input.motion_one,
                    motion_two: input.motion_two,
                    values,
                    reversed: input.is_reversed,
                })))],
            )?;
            Ok(self.assembly_key(index))
        })
    }

    fn check_link(
        &self,
        j1: u64,
        j2: Option<u64>,
        m1: JointMotionType,
        m2: JointMotionType,
        except: Option<u64>,
    ) -> DesignResult<()> {
        let t1 = self.state.assemblies.joints[&j1].motion.joint_type();
        let t2 = self.state.assemblies.joints[&j2.unwrap_or(j1)]
            .motion
            .joint_type();
        if m1.slot().0 != t1 || m2.slot().0 != t2 {
            return Err(bad("the motion does not belong to the joint"));
        }
        if j2.unwrap_or(j1) == j1 && m1 == m2 {
            return Err(bad("a motion cannot be linked to itself"));
        }
        let b = (j2.unwrap_or(j1), m2);
        let a = (j1, m1);
        let duplicate = self.state.assemblies.links.iter().any(|(i, l)| {
            Some(*i) != except && self.assembly_live(*i) && {
                let x = (l.joint_one, l.motion_one);
                let y = (l.joint_two.unwrap_or(l.joint_one), l.motion_two);
                (x == a && y == b) || (x == b && y == a)
            }
        });
        if duplicate {
            return Err(bad("the motions are already linked"));
        }
        Ok(())
    }

    fn link(&self, k: &AssemblyKey) -> DesignResult<&super::store::MotionLinkRecord> {
        let i = self.assembly_index(k, &[AssemblyKind::MotionLink])?;
        Ok(&self.state.assemblies.links[&i])
    }

    /// `MotionLink.jointOne` and `jointTwo`.
    ///
    /// # Errors
    /// Code 4 for a deleted link.
    pub fn motion_link_joints(
        &self,
        k: &AssemblyKey,
    ) -> DesignResult<(AssemblyKey, Option<AssemblyKey>)> {
        api(|| {
            let l = self.link(k)?;
            Ok((
                self.assembly_key(l.joint_one),
                l.joint_two.map(|j| self.assembly_key(j)),
            ))
        })
    }

    /// `MotionLink.motionOne` and `motionTwo`.
    ///
    /// # Errors
    /// Code 4 for a deleted link.
    pub fn motion_link_motions(
        &self,
        k: &AssemblyKey,
    ) -> DesignResult<(JointMotionType, JointMotionType)> {
        api(|| {
            let l = self.link(k)?;
            Ok((l.motion_one, l.motion_two))
        })
    }

    /// `MotionLink.valueOne` and `valueTwo`: the link's model parameters, `None` without
    /// a timeline feature (a direct design).
    ///
    /// # Errors
    /// Code 4 for a deleted link.
    pub fn motion_link_values(
        &self,
        k: &AssemblyKey,
    ) -> DesignResult<Option<(ParamKey, ParamKey)>> {
        api(|| {
            let l = self.link(k)?;
            if self.state.entry(k.index).is_none() {
                return Ok(None);
            }
            Ok(Some((
                self.state.param_key(l.params[0]),
                self.state.param_key(l.params[1]),
            )))
        })
    }

    /// `MotionLink.isReversed` setter: the link's motions and values are passed again with
    /// the new reversal, which needs two distinct joints.
    ///
    /// # Errors
    /// Code 3 for a link whose two motions are on one joint; code 4 for a deleted link.
    pub fn set_motion_link_is_reversed(
        &mut self,
        k: &AssemblyKey,
        is_reversed: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let l = self.link(k)?.clone();
            let expression = |p: u64| {
                self.state
                    .params
                    .param(p)
                    .map(|x| x.expression().to_owned())
                    .unwrap_or_default()
            };
            let (v1, v2) = (expression(l.params[0]), expression(l.params[1]));
            self.set_motion_link_data(
                k,
                l.motion_one,
                Some(&v1),
                l.motion_two,
                Some(&v2),
                is_reversed,
            )
        })
    }

    /// `MotionLink.isReversed`.
    ///
    /// # Errors
    /// Code 4 for a deleted link.
    pub fn motion_link_is_reversed(&self, k: &AssemblyKey) -> DesignResult<bool> {
        api(|| Ok(self.link(k)?.reversed))
    }

    /// `MotionLink.setMotionData(motionOne, valueOne, motionTwo, valueTwo, isReversed)`:
    /// no roll-back check.
    ///
    /// # Errors
    /// Code 3 for a null value or motions the link's joints refuse.
    pub fn set_motion_link_data(
        &mut self,
        k: &AssemblyKey,
        motion_one: JointMotionType,
        value_one: Option<&str>,
        motion_two: JointMotionType,
        value_two: Option<&str>,
        is_reversed: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let i = self.assembly_index(k, &[AssemblyKind::MotionLink])?;
            let v1 = value_one.ok_or_else(|| bad("invalid argument valueOne"))?;
            let v2 = value_two.ok_or_else(|| bad("invalid argument valueTwo"))?;
            let l = self.link(k)?.clone();
            // The edit looks for side two's joint apart from side one's, so a link of one
            // joint's two motions has no first joint to give.
            if l.joint_two.is_none_or(|j| j == l.joint_one) {
                return Err(bad("the first joint is not provided"));
            }
            self.check_link(l.joint_one, l.joint_two, motion_one, motion_two, Some(i))?;
            self.commit(
                "Edit Motion Link",
                true,
                vec![Op::Assembly(AssemblyOp::SetLinkData {
                    index: i,
                    motion_one,
                    motion_two,
                    values: [v1.to_owned(), v2.to_owned()],
                    reversed: is_reversed,
                })],
            )?;
            Ok(true)
        })
    }

    // =================================================================== tangent relationships

    /// `TangentRelationships.add(createInput(faceOne, tangentFaces))`.
    ///
    /// # Errors
    /// Code 3 for a null or non-face argument.
    pub fn add_tangent_relationship(
        &mut self,
        component: ComponentKey,
        face_one: Option<&ConstructionEntity>,
        tangent_faces: Option<&ConstructionEntity>,
    ) -> DesignResult<AssemblyKey> {
        api(|| {
            let component = self.component_index(component)?;
            let (a, b) = self.tangent_faces(face_one, tangent_faces)?;
            let index = self.state.next_index;
            self.commit(
                "Tangent Relationship",
                true,
                vec![Op::Assembly(AssemblyOp::AddTangent {
                    component,
                    face_one: a,
                    tangent_faces: b,
                })],
            )?;
            Ok(self.assembly_key(index))
        })
    }

    fn tangent_faces(
        &self,
        face_one: Option<&ConstructionEntity>,
        tangent_faces: Option<&ConstructionEntity>,
    ) -> DesignResult<(RefSpec, RefSpec)> {
        let face = |e: Option<&ConstructionEntity>, name: &str| -> DesignResult<RefSpec> {
            let e = e.ok_or_else(|| bad(&format!("invalid argument {name}")))?;
            let r = self.ref_spec(e)?;
            if !matches!(r, RefSpec::Face { .. }) {
                return Err(bad(&format!("{name} must be a face")));
            }
            Ok(r)
        };
        Ok((
            face(face_one, "faceOne")?,
            face(tangent_faces, "tangentFaces")?,
        ))
    }

    /// `TangentRelationship.faceOne` and `tangentFaces`.
    ///
    /// # Errors
    /// Code 4 for a deleted relationship.
    pub fn tangent_relationship_faces(
        &self,
        k: &AssemblyKey,
    ) -> DesignResult<(ConstructionEntity, ConstructionEntity)> {
        api(|| {
            let i = self.assembly_index(k, &[AssemblyKind::TangentRelationship])?;
            let t = &self.state.assemblies.tangents[&i];
            Ok((
                self.ref_entity(&t.face_one),
                self.ref_entity(&t.tangent_faces),
            ))
        })
    }

    /// The `faceOne` / `tangentFaces` setters (roll back first).
    ///
    /// # Errors
    /// Code 3 for a null or non-face argument or when not rolled back.
    pub fn set_tangent_relationship_faces(
        &mut self,
        k: &AssemblyKey,
        face_one: Option<&ConstructionEntity>,
        tangent_faces: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            let i = self.assembly_index(k, &[AssemblyKind::TangentRelationship])?;
            let (a, b) = self.tangent_faces(face_one, tangent_faces)?;
            self.assembly_gate(i)?;
            let t = &self.state.assemblies.tangents[&i];
            if t.face_one == a && t.tangent_faces == b {
                return Ok(true);
            }
            self.commit(
                "Edit Tangent Relationship",
                true,
                vec![Op::Assembly(AssemblyOp::SetTangent {
                    index: i,
                    face_one: a,
                    tangent_faces: b,
                })],
            )?;
            Ok(true)
        })
    }

    /// `TangentRelationship.occurrenceOne` and `occurrenceTwo`.
    ///
    /// # Errors
    /// Code 4 for a deleted relationship.
    pub fn tangent_relationship_occurrences(
        &self,
        k: &AssemblyKey,
    ) -> DesignResult<(Option<OccurrencePath>, Option<OccurrencePath>)> {
        api(|| {
            let i = self.assembly_index(k, &[AssemblyKind::TangentRelationship])?;
            let t = &self.state.assemblies.tangents[&i];
            Ok((
                self.occurrence_path(&spec_context(&t.face_one)),
                self.occurrence_path(&spec_context(&t.tangent_faces)),
            ))
        })
    }
}

/// Every kind of assembly object behind an [`AssemblyKey`].
const ALL: [AssemblyKind; 6] = [
    AssemblyKind::Joint,
    AssemblyKind::AsBuiltJoint,
    AssemblyKind::RigidGroup,
    AssemblyKind::MotionLink,
    AssemblyKind::TangentRelationship,
    AssemblyKind::ConstraintSet,
];

/// Joints and as-built joints.
const JOINTS: [AssemblyKind; 2] = [AssemblyKind::Joint, AssemblyKind::AsBuiltJoint];

/// The motions of a joint type in degree-of-freedom order.
fn link_motions(t: JointType) -> Vec<JointMotionType> {
    use JointMotionType as M;
    match t {
        JointType::Rigid => vec![],
        JointType::Revolute => vec![M::RevoluteRotate],
        JointType::Slider => vec![M::SliderSlide],
        JointType::Cylindrical => vec![M::CylindricalRotate, M::CylindricalSlide],
        JointType::PinSlot => vec![M::PinSlotRotate, M::PinSlotSlide],
        JointType::Planar => vec![M::PlanarRotate, M::PlanarSlideOne, M::PlanarSlideTwo],
        JointType::Ball => vec![M::BallPitch, M::BallYaw, M::BallRoll],
    }
}

/// Whether a link motion rotates.
const fn link_unit(m: JointMotionType) -> SlotUnit {
    use JointMotionType as M;
    match m {
        M::CylindricalSlide
        | M::PinSlotSlide
        | M::PlanarSlideOne
        | M::PlanarSlideTwo
        | M::SliderSlide => SlotUnit::Length,
        _ => SlotUnit::Angle,
    }
}

/// A full turn for a rotation, 1 cm for a slide.
fn default_link_value(m: JointMotionType) -> ValueInput {
    match link_unit(m) {
        SlotUnit::Angle => ValueInput::Real(std::f64::consts::TAU),
        _ => ValueInput::Real(1.0),
    }
}
