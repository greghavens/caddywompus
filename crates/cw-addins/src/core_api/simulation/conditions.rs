//! Study-owned constraints and loads. Selection inputs keep the native simulation
//! identity of each face or edge, so a rebuild cannot silently retarget an old input.
use super::*;
fn bad(text: &str) -> SimError {
    SimError::new(ErrorCode::BadApiCall, text)
}
use crate::core_api::geometry::{Geometry, arg, wrap};
use crate::dispatch::VectorValue;
use cw_math::Vector3;
use cw_simulation::{
    AxisMaskDefinition as Mask, ConstraintInput, EntityRegistry, LoadCase,
    loads::{LoadInput, VectorDefinition as Direction},
    reference::EntityRef,
};

const LOADS: &str = "cw::sim::Loads";
const CONSTRAINTS: &str = "cw::sim::Constraints";
const LOAD: &str = "cw::sim::Load";
const CONSTRAINT: &str = "cw::sim::Constraint";
const LOAD_INPUT: &str = "cw::sim::LoadInput";
const CONSTRAINT_INPUT: &str = "cw::sim::ConstraintInput";
const AXES: &str = "cw::sim::AxisMaskDefinition";
const VECTOR: &str = "cw::sim::VectorDefinition";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Group {
    Loads,
    Constraints,
}
use Group::*;
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Boundary {
    pub study: u64,
    pub case: u64,
    group: Group,
    // Underlying collections retain tombstones. Re-indexing the live rows here
    // would make existing objects point at their neighbours after deleteMe.
    slot: Option<usize>,
    class: &'static str,
}
impl Boundary {
    pub(super) fn live(self, s: &Simulations) -> bool {
        let Ok(c) = self.resolve(s) else { return false };
        let Some(i) = self.slot else { return true };
        match self.group {
            Constraints => c
                .constraints()
                .items()
                .get(i)
                .is_some_and(cw_simulation::Constraint::is_valid),
            Loads => c
                .loads()
                .items()
                .get(i)
                .is_some_and(cw_simulation::loads::Load::is_valid),
        }
    }
    fn resolve(self, s: &Simulations) -> SimResult<&LoadCase> {
        s.study_by_id(self.study)
            .ok_or_else(stale)?
            .load_cases()
            .items()
            .iter()
            .find(|c| c.id() == self.case && c.is_valid())
            .ok_or_else(stale)
    }
    pub(super) fn ty(self) -> &'static str {
        self.class
    }
    fn item(self, slot: usize, class: &'static str) -> Self {
        Self {
            slot: Some(slot),
            class,
            ..self
        }
    }
}
fn group(o: &ObjRef, g: Group) -> BindingResult<ApiValue> {
    let Handle(root, Case(study, case)) = *handle(o)? else {
        unreachable!()
    };
    let class = if g == Loads { LOADS } else { CONSTRAINTS };
    Ok(value(
        root,
        Node::Boundary(Boundary {
            study,
            case,
            group: g,
            slot: None,
            class,
        }),
    ))
}
pub(super) fn properties() -> Vec<MemberDef> {
    vec![
        prop("constraints", "cw.sim.Constraints", |o| {
            group(o, Constraints)
        }),
        prop("loads", "cw.sim.Loads", |o| group(o, Loads)),
    ]
}
fn bound(o: &ObjRef) -> BindingResult<Boundary> {
    let Node::Boundary(b) = handle(o)?.1 else {
        return Err(invalid());
    };
    Ok(b)
}
fn query<R>(o: &ObjRef, f: impl FnOnce(&LoadCase, Boundary) -> SimResult<R>) -> BindingResult<R> {
    let b = bound(o)?;
    read(o, |s, _| {
        if !b.live(s) {
            return Err(stale());
        }
        f(b.resolve(s)?, b)
    })
}
fn update<R>(
    o: &ObjRef,
    f: impl FnOnce(&mut LoadCase, Boundary, &EntityRegistry) -> SimResult<R>,
) -> BindingResult<R> {
    let b = bound(o)?;
    handle(o)?.with_tables(|s, _, _| {
        if !b.live(s) {
            return Err(stale());
        }
        let (output, changed) = s.edit_case_with_status(b.study, b.case, |c, r| f(c, b, r))?;
        Ok((output, changed.then_some(Change::Inputs)))
    })
}
fn presentation<R>(
    o: &ObjRef,
    f: impl FnOnce(&mut LoadCase, Boundary, &EntityRegistry) -> SimResult<R>,
) -> BindingResult<R> {
    let b = bound(o)?;
    handle(o)?.access(Some(Change::Presentation), |s, _| {
        if !b.live(s) {
            return Err(stale());
        }
        let (study, registry) = s.study_context(b.study).ok_or_else(stale)?;
        let case = study
            .load_cases_mut()
            .items_mut()
            .iter_mut()
            .find(|c| c.id() == b.case && c.is_valid())
            .ok_or_else(stale)?;
        f(case, b, registry)
    })
}
fn items(c: &LoadCase, b: Boundary) -> Vec<Boundary> {
    match b.group {
        Loads => c
            .loads()
            .items()
            .iter()
            .enumerate()
            .filter(|(_, x)| x.is_valid())
            .map(|(i, x)| b.item(i, load_class(x.kind())))
            .collect(),
        Constraints => c
            .constraints()
            .items()
            .iter()
            .enumerate()
            .filter(|(_, x)| x.is_valid())
            .map(|(i, x)| b.item(i, constraint_class(x.kind())))
            .collect(),
    }
}
fn constraint_class(kind: cw_simulation::ConstraintTypes) -> &'static str {
    use cw_simulation::ConstraintTypes as K;
    match kind {
        K::FixedConstraintType => FIXED,
        K::PinConstraintType => PIN,
        K::FrictionlessConstraintType => SLIDE,
        K::PrescribedDisplacementConstraintType => PRESCRIBED,
        K::RemoteConstraintType => REMOTE,
        _ => CONSTRAINT,
    }
}
fn load_class(kind: cw_simulation::LoadTypes) -> &'static str {
    use cw_simulation::LoadTypes as K;
    match kind {
        K::PressureLoadType => PRESSURE,
        K::ForceLoadType => FORCE,
        K::MomentLoadType => MOMENT,
        K::BearingLoadType => BEARING,
        K::GravityLoadType => GRAVITY,
        K::LinearGlobalLoadType => LINEAR,
        K::AppliedTemperatureLoadType => TEMPERATURE,
        K::ThermalConvectionLoadType => CONVECTION,
        K::ThermalSurfaceHeatLoadType => SURFACE,
        K::ThermalInternalHeatLoadType => INTERNAL,
        _ => LOAD,
    }
}
const FIXED: &str = "cw::sim::FixedConstraint";
const REMOTE: &str = "cw::sim::RemoteConstraint";
const PRESCRIBED: &str = "cw::sim::PrescribedDisplacementConstraint";
const SLIDE: &str = "cw::sim::FrictionlessConstraint";
const PIN: &str = "cw::sim::PinConstraint";
const PRESSURE: &str = "cw::sim::PressureLoad";
const FORCE: &str = "cw::sim::ForceLoad";
const MOMENT: &str = "cw::sim::MomentLoad";
const BEARING: &str = "cw::sim::BearingLoad";
const GRAVITY: &str = "cw::sim::GravityLoad";
const LINEAR: &str = "cw::sim::LinearGlobalLoad";
const TEMPERATURE: &str = "cw::sim::AppliedTemperatureLoad";
const INTERNAL: &str = "cw::sim::ThermalInternalHeatLoad";
const SURFACE: &str = "cw::sim::ThermalSurfaceHeatLoad";
const CONVECTION: &str = "cw::sim::ThermalConvectionLoad";

struct Draft(cw_design::ComponentKey, Boundary, RefCell<Input>);
enum Input {
    Load(Box<LoadInput>),
    Constraint(ConstraintInput),
}
impl Input {
    fn kind(&self) -> i32 {
        match self {
            Self::Load(i) => i.kind().api_value(),
            Self::Constraint(i) => i.kind().api_value(),
        }
    }
}
impl ApiObject for Draft {
    fn object_type(&self) -> String {
        match self.1.group {
            Loads => LOAD_INPUT,
            Constraints => CONSTRAINT_INPUT,
        }
        .into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        Handle(self.0, Node::Boundary(self.1)).is_valid()
    }
}
fn draft(o: &ObjRef) -> BindingResult<&Draft> {
    downcast::<Draft>(o, "simulation input")
}
fn picks(v: &ApiValue) -> BindingResult<Vec<ObjRef>> {
    match v {
        ApiValue::List(items) | ApiValue::Vector(VectorValue { items, .. }) => items
            .iter()
            .map(|x| x.as_object().cloned().ok_or_else(invalid))
            .collect(),
        ApiValue::Object(o) if o.downcast::<ObjectCollectionObject>().is_some() => {
            Ok(downcast::<ObjectCollectionObject>(o, OBJECT_COLLECTION)?.items())
        }
        ApiValue::Object(o) => Ok(vec![o.clone()]),
        _ => Err(invalid()),
    }
}
pub(super) fn selection(o: &ObjRef, v: &ApiValue) -> BindingResult<Vec<EntityRef>> {
    selected_by(handle(o)?, v)
}
pub(super) fn selected_by(h: &Handle, v: &ApiValue) -> BindingResult<Vec<EntityRef>> {
    let slots = picks(v)?
        .iter()
        .map(|obj| design::simulation_pick(h.0, obj))
        .collect::<BindingResult<Vec<_>>>()?;
    h.read_tables(|tables| {
        slots
            .into_iter()
            .map(|(slot, category, i)| {
                let mut placed = tables.iter().filter(|(key, _)| *key == slot);
                let (_, refs) = placed.next().ok_or_else(stale)?;
                if placed.next().is_some() {
                    return Err(bad("ambiguous occurrence selection"));
                }
                match category {
                    "face" => refs.faces.get(i).copied().ok_or_else(stale),
                    "edge" => refs.edges.get(i).copied().ok_or_else(stale),
                    "vertex" => refs.vertices.get(i).copied().ok_or_else(stale),
                    "body" => Ok(EntityRef::body(refs.body)),
                    _ => Err(stale()),
                }
            })
            .collect()
    })
}
fn make(
    o: &ObjRef,
    entities: Vec<EntityRef>,
    create: impl FnOnce(&LoadCase, Vec<EntityRef>) -> Option<Input>,
) -> BindingResult<ApiValue> {
    let root = handle(o)?.0;
    query(o, |c, b| {
        Ok(create(c, entities).map_or(ApiValue::None, |spec| {
            ApiValue::Object(ObjRef::new(Draft(root, b, RefCell::new(spec))))
        }))
    })
}
fn add(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let request = draft(a[0].as_object().ok_or_else(invalid)?)?;
    let h = handle(o)?;
    if request.0 != h.0 || Node::Boundary(request.1) != h.1 {
        return Err(invalid());
    }
    update(o, |c, b, reg| {
        let new = match &*request.2.borrow() {
            Input::Constraint(input) => {
                let set = c.constraints_mut();
                let id = set.items().len();
                let v = set.add(Some(input), reg)?;
                b.item(id, constraint_class(v.kind()))
            }
            Input::Load(input) => {
                let set = c.loads_mut();
                let id = set.items().len();
                let v = set.add(Some(input), reg)?;
                b.item(id, load_class(v.kind()))
            }
        };
        Ok(value(h.0, Node::Boundary(new)))
    })
}
struct Axes(Mask);
impl ApiObject for Axes {
    fn object_type(&self) -> String {
        AXES.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
fn axes(v: &ApiValue) -> BindingResult<Option<Mask>> {
    v.as_object()
        .map(|o| downcast::<Axes>(o, AXES).map(|m| m.0))
        .transpose()
}
fn axes_class() -> ClassDef {
    class(
        AXES,
        Some(BASE),
        vec![
            static_fn(
                "create",
                vec![
                    Param::new("isConstrainedX", ParamType::Bool),
                    Param::new("isConstrainedY", ParamType::Bool),
                    Param::new("isConstrainedZ", ParamType::Bool),
                ],
                "cw.sim.AxisMaskDefinition",
                |v| {
                    Ok(ApiValue::Object(ObjRef::new(Axes(Mask::create(
                        v[0].as_bool(),
                        v[1].as_bool(),
                        v[2].as_bool(),
                    )))))
                },
            ),
            prop("isConstrainedX", "bool", |o| {
                Ok(ApiValue::Bool(
                    downcast::<Axes>(o, AXES)?.0.is_constrained_x(),
                ))
            }),
            prop("isConstrainedY", "bool", |o| {
                Ok(ApiValue::Bool(
                    downcast::<Axes>(o, AXES)?.0.is_constrained_y(),
                ))
            }),
            prop("isConstrainedZ", "bool", |o| {
                Ok(ApiValue::Bool(
                    downcast::<Axes>(o, AXES)?.0.is_constrained_z(),
                ))
            }),
        ],
    )
}
struct Vector(Direction);
impl ApiObject for Vector {
    fn object_type(&self) -> String {
        VECTOR.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
fn vector(v: &ApiValue) -> BindingResult<Direction> {
    Ok(
        downcast::<Vector>(v.as_object().ok_or_else(invalid)?, VECTOR)?
            .0
            .clone(),
    )
}
fn active_product() -> BindingResult<cw_design::ComponentKey> {
    let current = design::active(true)?;
    design::document_key(current.as_object().ok_or_else(invalid)?)
}
fn direction_reference(v: &ApiValue) -> BindingResult<Option<EntityRef>> {
    if v == &ApiValue::None {
        return Ok(None);
    }
    let ids = selected_by(&Handle(active_product()?, Root), v)?;
    if ids.len() != 1 {
        return Err(invalid());
    }
    Ok(Some(ids[0]))
}
fn vector_class() -> ClassDef {
    class(
        VECTOR,
        Some(BASE),
        vec![
            static_fn(
                "createByMagnitude",
                vec![
                    Param::new("magnitude", ParamType::Float),
                    Param::optional("reference", ParamType::Any, ApiValue::None),
                ],
                "cw.sim.VectorDefinition",
                |a| {
                    let reference = direction_reference(&a[1])?;
                    Ok(Direction::create_by_magnitude(a[0].as_float(), reference)
                        .map_or(ApiValue::None, |v| ApiValue::Object(ObjRef::new(Vector(v)))))
                },
            ),
            static_fn(
                "createByAngles",
                vec![
                    Param::new("magnitude", ParamType::Float),
                    Param::new("angles", object(Vector3::CLASS)),
                    Param::optional("reference", ParamType::Any, ApiValue::None),
                ],
                "cw.sim.VectorDefinition",
                |a| {
                    let reference = direction_reference(&a[2])?;
                    Ok(Direction::create_by_angles(
                        a[0].as_float(),
                        arg::<Vector3>(&a[1])?,
                        reference,
                    )
                    .map_or(ApiValue::None, |v| ApiValue::Object(ObjRef::new(Vector(v)))))
                },
            ),
            prop("angles", "cw.core.Vector3D", |o| {
                Ok(downcast::<Vector>(o, VECTOR)?
                    .0
                    .angles()
                    .map_or(ApiValue::None, wrap))
            }),
            prop("reference", "cw.core.Base", |o| {
                let Some(r) = downcast::<Vector>(o, VECTOR)?.0.reference() else {
                    return Ok(ApiValue::None);
                };
                let current = active_product()?;
                let ApiValue::List(entries) = objects(&Handle(current, Root), &[r])? else {
                    unreachable!()
                };
                Ok(entries.into_iter().next().unwrap_or(ApiValue::None))
            }),
            static_fn(
                "createByVector",
                vec![Param::new("vector", object(Vector3::CLASS))],
                "cw.sim.VectorDefinition",
                |a| {
                    Ok(Direction::create_by_vector(arg(&a[0])?)
                        .map_or(ApiValue::None, |v| ApiValue::Object(ObjRef::new(Vector(v)))))
                },
            ),
            prop("vector", "cw.core.Vector3D", |o| {
                Ok(downcast::<Vector>(o, VECTOR)?
                    .0
                    .vector()
                    .map_or(ApiValue::None, wrap))
            }),
            prop("magnitude", "float", |o| {
                Ok(ApiValue::Float(
                    downcast::<Vector>(o, VECTOR)?.0.magnitude(),
                ))
            }),
            prop("type", "int", |o| {
                Ok(int_value(
                    downcast::<Vector>(o, VECTOR)?.0.kind().api_value(),
                ))
            }),
        ],
    )
}
fn entities() -> Param {
    Param::new("entities", ParamType::Any)
}
fn optional_axes() -> Param {
    Param::optional("constrainedTranslations", ParamType::Any, ApiValue::None)
}
fn support_methods() -> Vec<MemberDef> {
    vec![
        method(
            "createFixedConstraintInput",
            vec![entities(), optional_axes()],
            "cw.sim.ConstraintInput",
            |o, a| {
                let mask = axes(&a[1])?;
                make(o, selection(o, &a[0])?, |c, v| {
                    Some(Input::Constraint(
                        c.constraints().create_fixed_constraint_input(v, mask),
                    ))
                })
            },
        ),
        method(
            "createPinConstraintInput",
            vec![entities(), optional_axes()],
            "cw.sim.ConstraintInput",
            |o, a| {
                let mask = axes(&a[1])?;
                make(o, selection(o, &a[0])?, |c, v| {
                    Some(Input::Constraint(
                        c.constraints().create_pin_constraint_input(v, mask),
                    ))
                })
            },
        ),
        method(
            "createFrictionlessConstraintInput",
            vec![entities()],
            "cw.sim.ConstraintInput",
            |o, a| {
                make(o, selection(o, &a[0])?, |c, v| {
                    Some(Input::Constraint(
                        c.constraints().create_frictionless_constraint_input(v),
                    ))
                })
            },
        ),
        method(
            "createPrescribedDisplacementConstraintInput",
            vec![
                entities(),
                Param::new("constrainedTranslations", ParamType::Any),
                Param::new("displacement", object(Vector3::CLASS)),
            ],
            "cw.sim.ConstraintInput",
            |o, a| {
                let mask = axes(&a[1])?;
                let delta = arg::<Vector3>(&a[2])?;
                make(o, selection(o, &a[0])?, |c, v| {
                    Some(Input::Constraint(
                        c.constraints()
                            .create_prescribed_displacement_constraint_input(v, mask, Some(delta)),
                    ))
                })
            },
        ),
        method(
            "createRemoteConstraintInput",
            vec![
                entities(),
                Param::new("constrainedTranslations", ParamType::Any),
                Param::new("constrainedRotations", ParamType::Any),
                Param::new("remotePosition", object(Vector3::CLASS)),
            ],
            "cw.sim.ConstraintInput",
            |o, a| {
                let t = axes(&a[1])?;
                let r = axes(&a[2])?;
                let p = arg::<Vector3>(&a[3])?;
                make(o, selection(o, &a[0])?, |c, v| {
                    Some(Input::Constraint(
                        c.constraints()
                            .create_remote_constraint_input(v, t, r, Some(p)),
                    ))
                })
            },
        ),
    ]
}
fn heat_input(internal: bool) -> MemberDef {
    let (name, unit) = if internal {
        ("createThermalInternalHeatLoadInput", "isPerUnitVolume")
    } else {
        ("createThermalSurfaceHeatLoadInput", "isPerUnitArea")
    };
    let parameters = vec![
        entities(),
        Param::new("heatPower", ParamType::Float),
        Param::optional(unit, ParamType::Bool, ApiValue::Bool(false)),
    ];
    let ret = "cw.sim.LoadInput";
    if internal {
        method(name, parameters, ret, |o, a| {
            make(o, selection(o, &a[0])?, |c, p| {
                c.loads()
                    .create_thermal_internal_heat_load_input(p, a[1].as_float(), a[2].as_bool())
                    .map(|x| Input::Load(Box::new(x)))
            })
        })
    } else {
        method(name, parameters, ret, |o, a| {
            make(o, selection(o, &a[0])?, |c, p| {
                c.loads()
                    .create_thermal_surface_heat_load_input(p, a[1].as_float(), a[2].as_bool())
                    .map(|x| Input::Load(Box::new(x)))
            })
        })
    }
}
fn load_methods() -> Vec<MemberDef> {
    let mut members = vec![
        heat_input(true),
        heat_input(false),
        method(
            "createPressureLoadInput",
            vec![entities(), Param::new("pressure", ParamType::Float)],
            "cw.sim.LoadInput",
            |o, a| {
                make(o, selection(o, &a[0])?, |c, v| {
                    c.loads()
                        .create_pressure_load_input(v, a[1].as_float())
                        .map(|v| Input::Load(Box::new(v)))
                })
            },
        ),
        method(
            "createAppliedTemperatureLoadInput",
            vec![entities(), Param::new("temperature", ParamType::Float)],
            "cw.sim.LoadInput",
            |o, a| {
                make(o, selection(o, &a[0])?, |c, v| {
                    c.loads()
                        .create_applied_temperature_load_input(v, a[1].as_float())
                        .map(|v| Input::Load(Box::new(v)))
                })
            },
        ),
        method(
            "createThermalConvectionLoadInput",
            vec![
                entities(),
                Param::new("convectionCoefficient", ParamType::Float),
                Param::new("ambientTemperature", ParamType::Float),
            ],
            "cw.sim.LoadInput",
            |o, a| {
                make(o, selection(o, &a[0])?, |c, v| {
                    c.loads()
                        .create_thermal_convection_load_input(v, a[1].as_float(), a[2].as_float())
                        .map(|v| Input::Load(Box::new(v)))
                })
            },
        ),
    ];
    members.extend([
        method(
            "createForceLoadInput",
            vec![entities(), Param::new("force", object(VECTOR))],
            "cw.sim.LoadInput",
            |o, a| {
                let f = vector(&a[1])?;
                make(o, selection(o, &a[0])?, |c, v| {
                    c.loads()
                        .create_force_load_input(v, f)
                        .map(|v| Input::Load(Box::new(v)))
                })
            },
        ),
        method(
            "createMomentLoadInput",
            vec![entities(), Param::new("moment", object(VECTOR))],
            "cw.sim.LoadInput",
            |o, a| {
                let f = vector(&a[1])?;
                make(o, selection(o, &a[0])?, |c, v| {
                    c.loads()
                        .create_moment_load_input(v, f)
                        .map(|v| Input::Load(Box::new(v)))
                })
            },
        ),
        method(
            "createBearingLoadInput",
            vec![entities(), Param::new("force", object(VECTOR))],
            "cw.sim.LoadInput",
            |o, a| {
                let f = vector(&a[1])?;
                make(o, selection(o, &a[0])?, |c, v| {
                    c.loads()
                        .create_bearing_load_input(v, f)
                        .map(|v| Input::Load(Box::new(v)))
                })
            },
        ),
        method(
            "createGravityLoadInput",
            vec![Param::new("gravityAcceleration", object(Vector3::CLASS))],
            "cw.sim.LoadInput",
            |o, a| {
                let vector = arg::<Vector3>(&a[0])?;
                make(o, vec![], |c, _| {
                    c.loads()
                        .create_gravity_load_input(vector)
                        .map(|v| Input::Load(Box::new(v)))
                })
            },
        ),
        method(
            "createLinearGlobalLoadInput",
            vec![Param::new("linearAcceleration", object(Vector3::CLASS))],
            "cw.sim.LoadInput",
            |o, a| {
                let vector = arg::<Vector3>(&a[0])?;
                make(o, vec![], |c, _| {
                    c.loads()
                        .create_linear_global_load_input(vector)
                        .map(|v| Input::Load(Box::new(v)))
                })
            },
        ),
    ]);
    members
}
fn controls(group: Group) -> ClassDef {
    let (ty, item, returns, kind, mut fields) = match group {
        Loads => (
            LOADS,
            "cw.sim.Load",
            "cw.sim.Load",
            LOAD_INPUT,
            load_methods(),
        ),
        Constraints => (
            CONSTRAINTS,
            "cw.sim.Constraint",
            "cw.sim.Constraint",
            CONSTRAINT_INPUT,
            support_methods(),
        ),
    };
    fields.extend([
        prop("count", "int", |o| {
            query(o, |c, b| {
                Ok(ApiValue::Int(
                    i64::try_from(items(c, b).len()).unwrap_or(i64::MAX),
                ))
            })
        }),
        method(
            "item",
            vec![Param::new("index", ParamType::Int)],
            item,
            |o, a| {
                let root = handle(o)?.0;
                let i = index_of(&a[0]).ok_or_else(bad_index)?;
                query(o, |c, b| {
                    Ok(value(
                        root,
                        Node::Boundary(*items(c, b).get(i).ok_or_else(stale)?),
                    ))
                })
            },
        ),
        method(
            "itemByName",
            vec![Param::new("name", ParamType::Str)],
            item,
            |o, a| {
                let root = handle(o)?.0;
                let name = a[0].as_str();
                query(o, |c, b| {
                    let slot = match b.group {
                        Loads => c
                            .loads()
                            .item_by_name(name)?
                            .and_then(|target| {
                                c.loads()
                                    .items()
                                    .iter()
                                    .position(|l| std::ptr::eq(l, target))
                            })
                            .map(|i| b.item(i, load_class(c.loads().items()[i].kind()))),
                        Constraints => c
                            .constraints()
                            .item_by_name(name)?
                            .and_then(|target| {
                                c.constraints()
                                    .items()
                                    .iter()
                                    .position(|x| std::ptr::eq(x, target))
                            })
                            .map(|i| {
                                b.item(i, constraint_class(c.constraints().items()[i].kind()))
                            }),
                    };
                    Ok(slot.map_or(ApiValue::None, |v| value(root, Node::Boundary(v))))
                })
            },
        ),
        method("add", vec![Param::new("input", object(kind))], returns, add),
        prop_rw(
            "isVisible",
            "bool",
            |o| {
                query(o, |c, b| {
                    Ok(ApiValue::Bool(match b.group {
                        Loads => c.loads().is_visible(),
                        Constraints => c.constraints().is_visible(),
                    }))
                })
            },
            ParamType::Bool,
            |o, v| {
                presentation(o, |c, b, _| {
                    match b.group {
                        Loads => c.loads_mut().set_visible(v.as_bool()),
                        Constraints => c.constraints_mut().set_visible(v.as_bool()),
                    }
                    .map(|_| ())
                })
            },
        ),
    ]);
    class(ty, Some(BASE), fields)
}
macro_rules! rw {
    ($change:ident,$key:literal,$ty:literal,$param:ident,$variant:ident,$extract:ident,$getter:ident,$set:ident) => {
        prop_rw(
            $key,
            $ty,
            |o| {
                query(o, |c, b| {
                    let i = b.slot.ok_or_else(stale)?;
                    Ok(ApiValue::$variant(match b.group {
                        Loads => c.loads().items()[i].$getter().to_owned(),
                        Constraints => c.constraints().items()[i].$getter().to_owned(),
                    }))
                })
            },
            ParamType::$param,
            |o, v| {
                $change(o, |c, b, _| {
                    let i = b.slot.ok_or_else(stale)?;
                    match b.group {
                        Loads => c.loads_mut().items_mut()[i].$set(v.$extract()),
                        Constraints => c.constraints_mut().items_mut()[i].$set(v.$extract()),
                    }
                    .map(|_| ())
                })
            },
        )
    };
}
fn common() -> Vec<MemberDef> {
    vec![
        assigned_entities(),
        health(),
        rw!(
            presentation,
            "name",
            "str",
            Str,
            Str,
            as_str,
            name,
            set_name
        ),
        rw!(
            update,
            "isSuppressed",
            "bool",
            Bool,
            Bool,
            as_bool,
            is_suppressed,
            set_suppressed
        ),
        rw!(
            presentation,
            "isVisible",
            "bool",
            Bool,
            Bool,
            as_bool,
            is_visible,
            set_visible
        ),
        prop("type", "int", |o| {
            query(o, |c, b| {
                let i = b.slot.ok_or_else(stale)?;
                Ok(int_value(match b.group {
                    Loads => c.loads().items()[i].kind().api_value(),
                    Constraints => c.constraints().items()[i].kind().api_value(),
                }))
            })
        }),
        method("deleteMe", vec![], "bool", |o, _| {
            update(o, |c, b, _| {
                let i = b.slot.ok_or_else(stale)?;
                match b.group {
                    Loads => c.loads_mut().items_mut()[i].delete_me(),
                    Constraints => c.constraints_mut().items_mut()[i].delete_me(),
                }
                .map(ApiValue::Bool)
            })
        }),
    ]
}
fn input_class(kind: &'static str) -> ClassDef {
    class(
        kind,
        Some(BASE),
        vec![
            draft_entities(),
            prop("type", "int", |o| {
                Ok(int_value(draft(o)?.2.borrow().kind()))
            }),
        ],
    )
}
macro_rules! scalar {
    ($name:literal,$get:ident,$set:ident) => {
        prop_rw(
            $name,
            "float",
            |o| {
                query(o, |c, b| {
                    Ok(ApiValue::Float(
                        c.loads().items()[b.slot.ok_or_else(stale)?]
                            .$get()
                            .ok_or_else(stale)?,
                    ))
                })
            },
            ParamType::Float,
            |o, v| {
                update(o, |c, b, _| {
                    c.loads_mut().items_mut()[b.slot.ok_or_else(stale)?]
                        .$set(v.as_float())
                        .map(|_| ())
                })
            },
        )
    };
}
fn translations() -> MemberDef {
    prop_rw(
        "constrainedTranslations",
        "cw.sim.AxisMaskDefinition",
        |o| {
            query(o, |c, b| {
                Ok(ApiValue::Object(ObjRef::new(Axes(
                    c.constraints().items()[b.slot.ok_or_else(stale)?].constrained_translations(),
                ))))
            })
        },
        object(AXES),
        |o, v| {
            let mask = axes(&v)?;
            update(o, |c, b, _| {
                c.constraints_mut().items_mut()[b.slot.ok_or_else(stale)?]
                    .set_constrained_translations(mask)
                    .map(|_| ())
            })
        },
    )
}
pub(super) fn classes() -> Vec<ClassDef> {
    let mut all = vec![
        axes_class(),
        vector_class(),
        controls(Loads),
        controls(Constraints),
        input_class(LOAD_INPUT),
        input_class(CONSTRAINT_INPUT),
        class(LOAD, Some(BASE), common()),
        class(CONSTRAINT, Some(BASE), common()),
        class(
            PRESSURE,
            Some(LOAD),
            vec![prop_rw(
                "pressure",
                "float",
                |o| {
                    query(o, |c, b| {
                        Ok(ApiValue::Float(
                            c.loads().items()[b.slot.ok_or_else(stale)?].pressure(),
                        ))
                    })
                },
                ParamType::Float,
                |o, v| {
                    update(o, |c, b, _| {
                        c.loads_mut().items_mut()[b.slot.ok_or_else(stale)?]
                            .set_pressure(v.as_float())
                            .map(|_| ())
                    })
                },
            )],
        ),
    ];
    all.extend([
        thermal_quantity(INTERNAL, "isPerUnitVolume"),
        thermal_quantity(SURFACE, "isPerUnitArea"),
        class(FORCE, Some(LOAD), vec![directed("force"), per_entity()]),
        class(MOMENT, Some(LOAD), vec![directed("moment")]),
        class(BEARING, Some(LOAD), vec![directed("force")]),
        class(GRAVITY, Some(LOAD), vec![acceleration()]),
        class(LINEAR, Some(LOAD), vec![acceleration()]),
        class(
            TEMPERATURE,
            Some(LOAD),
            vec![scalar!("temperature", temperature, set_temperature)],
        ),
        class(
            CONVECTION,
            Some(LOAD),
            vec![
                scalar!(
                    "ambientTemperature",
                    ambient_temperature,
                    set_ambient_temperature
                ),
                scalar!(
                    "convectionCoefficient",
                    convection_coefficient,
                    set_convection_coefficient
                ),
            ],
        ),
    ]);
    all.push(class(FIXED, Some(CONSTRAINT), vec![translations()]));
    all.push(class(PIN, Some(CONSTRAINT), vec![translations()]));
    all.push(class(SLIDE, Some(CONSTRAINT), vec![]));
    all.push(class(
        PRESCRIBED,
        Some(CONSTRAINT),
        vec![
            translations(),
            prop_rw(
                "displacement",
                "cw.core.Vector3D",
                |o| {
                    query(o, |c, b| {
                        Ok(wrap(
                            c.constraints().items()[b.slot.ok_or_else(stale)?].displacement(),
                        ))
                    })
                },
                object(Vector3::CLASS),
                |o, v| {
                    let d = arg::<Vector3>(&v)?;
                    update(o, |c, b, _| {
                        c.constraints_mut().items_mut()[b.slot.ok_or_else(stale)?]
                            .set_displacement(d)
                            .map(|_| ())
                    })
                },
            ),
        ],
    ));
    all.push(class(
        REMOTE,
        Some(CONSTRAINT),
        vec![
            translations(),
            prop_rw(
                "constrainedRotations",
                "cw.sim.AxisMaskDefinition",
                |o| {
                    query(o, |c, b| {
                        Ok(ApiValue::Object(ObjRef::new(Axes(
                            c.constraints().items()[b.slot.ok_or_else(stale)?]
                                .constrained_rotations(),
                        ))))
                    })
                },
                object(AXES),
                |o, v| {
                    let mask = axes(&v)?;
                    update(o, |c, b, _| {
                        c.constraints_mut().items_mut()[b.slot.ok_or_else(stale)?]
                            .set_constrained_rotations(mask)
                            .map(|_| ())
                    })
                },
            ),
            prop_rw(
                "remotePosition",
                "cw.core.Vector3D",
                |o| {
                    query(o, |c, b| {
                        Ok(wrap(
                            c.constraints().items()[b.slot.ok_or_else(stale)?].remote_position(),
                        ))
                    })
                },
                object(Vector3::CLASS),
                |o, v| {
                    let pos = arg::<Vector3>(&v)?;
                    update(o, |c, b, _| {
                        c.constraints_mut().items_mut()[b.slot.ok_or_else(stale)?]
                            .set_remote_position(pos)
                            .map(|_| ())
                    })
                },
            ),
        ],
    ));
    all
}
pub(super) fn objects(h: &Handle, entities: &[EntityRef]) -> BindingResult<ApiValue> {
    let slots = h.read_tables(|tables| {
        entities
            .iter()
            .map(|r| {
                let (slot, t) = tables
                    .iter()
                    .find(|(_, t)| t.body == r.body)
                    .ok_or_else(stale)?;
                if let Some(n) = t.faces.iter().position(|v| v == r) {
                    return Ok((*slot, "face", n));
                }
                if let Some(n) = t.edges.iter().position(|v| v == r) {
                    return Ok((*slot, "edge", n));
                }
                if let Some(n) = t.vertices.iter().position(|v| v == r) {
                    return Ok((*slot, "vertex", n));
                }
                if *r == EntityRef::body(t.body) {
                    return Ok((*slot, "body", 0));
                }
                Err(stale())
            })
            .collect::<SimResult<Vec<_>>>()
    })?;
    design::scene_objects(h.0, &slots)
}
fn draft_entities() -> MemberDef {
    prop_rw(
        "entities",
        "list",
        |o| {
            let r = draft(o)?;
            let current = r.2.borrow();
            let values = match &*current {
                Input::Load(x) => x.entities(),
                Input::Constraint(x) => x.entities(),
            };
            objects(&Handle(r.0, Node::Boundary(r.1)), values)
        },
        ParamType::Any,
        |o, v| {
            let r = draft(o)?;
            let ids = selected_by(&Handle(r.0, Node::Boundary(r.1)), &v)?;
            match &mut *r.2.borrow_mut() {
                Input::Load(x) => x.set_entities(ids),
                Input::Constraint(x) => x.set_entities(ids),
            }
            Ok(())
        },
    )
}
fn assigned_entities() -> MemberDef {
    prop_rw(
        "entities",
        "list",
        |o| {
            let refs = query(o, |c, b| {
                let i = b.slot.ok_or_else(stale)?;
                Ok(match b.group {
                    Loads => c.loads().items()[i].entities(),
                    Constraints => c.constraints().items()[i].entities(),
                }
                .to_vec())
            })?;
            objects(handle(o)?, &refs)
        },
        ParamType::Any,
        |o, v| {
            let refs = selection(o, &v)?;
            let model = study(o, Study::model)?;
            update(o, |c, b, reg| {
                let i = b.slot.ok_or_else(stale)?;
                match b.group {
                    Loads => c.loads_mut().items_mut()[i].set_entities(refs, model, reg),
                    Constraints => {
                        c.constraints_mut().items_mut()[i].set_entities(refs, model, reg)
                    }
                }
                .map(|_| ())
            })
        },
    )
}
fn health() -> MemberDef {
    prop("healthStatus", "int", |o| {
        read(o, |s, node| {
            let Node::Boundary(b) = node else {
                unreachable!()
            };
            let c = b.resolve(s)?;
            let i = b.slot.filter(|_| b.live(s)).ok_or_else(stale)?;
            Ok(int_value(
                match b.group {
                    Loads => c.loads().items()[i].health_status(s.entities()),
                    Constraints => c.constraints().items()[i].health_status(s.entities()),
                }
                .api_value(),
            ))
        })
    })
}
fn directed(name: &'static str) -> MemberDef {
    prop_rw(
        name,
        "cw.sim.VectorDefinition",
        |o| {
            query(o, |c, b| {
                Ok(c.loads().items()[b.slot.ok_or_else(stale)?]
                    .definition()
                    .cloned()
                    .map_or(ApiValue::None, |d| ApiValue::Object(ObjRef::new(Vector(d)))))
            })
        },
        object(VECTOR),
        |o, v| {
            let dir = vector(&v)?;
            let model = study(o, Study::model)?;
            update(o, |c, b, r| {
                let load = &mut c.loads_mut().items_mut()[b.slot.ok_or_else(stale)?];
                if b.class == MOMENT {
                    load.set_moment(dir, model, r)
                } else {
                    load.set_force(dir, model, r)
                }
                .map(|_| ())
            })
        },
    )
}
fn thermal_quantity(kind: &'static str, label: &'static str) -> ClassDef {
    class(
        kind,
        Some(LOAD),
        vec![
            scalar!("heatPower", heat_power, set_heat_power),
            prop_rw(
                label,
                "bool",
                |o| {
                    query(o, |c, b| {
                        let v = &c.loads().items()[b.slot.ok_or_else(stale)?];
                        Ok(ApiValue::Bool(if b.class == SURFACE {
                            v.is_per_unit_area()
                        } else {
                            v.is_per_unit_volume()
                        }))
                    })
                },
                ParamType::Bool,
                |o, a| {
                    update(o, |c, b, _| {
                        let v = &mut c.loads_mut().items_mut()[b.slot.ok_or_else(stale)?];
                        if b.class == SURFACE {
                            v.set_is_per_unit_area(a.as_bool())
                        } else {
                            v.set_is_per_unit_volume(a.as_bool())
                        }
                        .map(|_| ())
                    })
                },
            ),
        ],
    )
}
fn acceleration() -> MemberDef {
    prop_rw(
        "acceleration",
        "cw.core.Vector3D",
        |o| {
            query(o, |c, b| {
                Ok(c.loads().items()[b.slot.ok_or_else(stale)?]
                    .acceleration()
                    .map_or(ApiValue::None, wrap))
            })
        },
        object(Vector3::CLASS),
        |o, v| {
            let a = arg::<Vector3>(&v)?;
            update(o, |c, b, _| {
                c.loads_mut().items_mut()[b.slot.ok_or_else(stale)?]
                    .set_acceleration(a)
                    .map(|_| ())
            })
        },
    )
}
fn per_entity() -> MemberDef {
    prop_rw(
        "isLoadPerEntity",
        "bool",
        |o| {
            query(o, |c, b| {
                Ok(ApiValue::Bool(
                    c.loads().items()[b.slot.ok_or_else(stale)?].is_load_per_entity(),
                ))
            })
        },
        ParamType::Bool,
        |o, v| {
            update(o, |c, b, _| {
                c.loads_mut().items_mut()[b.slot.ok_or_else(stale)?]
                    .set_is_load_per_entity(v.as_bool())
                    .map(|_| ())
            })
        },
    )
}
