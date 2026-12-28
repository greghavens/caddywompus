//! Detached setup copies and solve diagnostics used by local studies.
use super::*;
use cw_simulation::{ElementOrderTypes, ElementSizeDeterminationTypes, MeshSettings, Settings};

const CONFIG: &str = "cw::sim::Settings";
const MESH_SETTINGS: &str = "cw::sim::MeshSettings";
const GENERAL: &str = "cw::sim::GeneralSettings";
const SOLVER: &str = "cw::sim::SolveSettings";
const MESSAGE: &str = "cw::sim::PrecheckMessage";
const DETAILS: &str = "cw::sim::SolveDetails";
const LOG: &str = "cw::sim::SolveDetailsMessage";

struct CopySettings(&'static str, Rc<RefCell<Settings>>);
impl ApiObject for CopySettings {
    fn object_type(&self) -> String {
        self.0.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other
            .as_any()
            .downcast_ref::<Self>()
            .is_some_and(|x| self.0 == x.0 && Rc::ptr_eq(&self.1, &x.1))
    }
}
fn input(o: &ObjRef) -> BindingResult<&RefCell<Settings>> {
    Ok(&downcast::<CopySettings>(o, CONFIG)?.1)
}
fn child(o: &ObjRef, kind: &'static str) -> BindingResult<ApiValue> {
    let settings = downcast::<CopySettings>(o, CONFIG)?;
    let setup = settings.1.borrow();
    match kind {
        GENERAL => {
            setup.general_settings().map_err(wrap_error)?;
        }
        MESH_SETTINGS => {
            setup.mesh_settings().map_err(wrap_error)?;
        }
        _ => {}
    }
    Ok(ApiValue::Object(ObjRef::new(CopySettings(
        kind,
        Rc::clone(&settings.1),
    ))))
}
fn mesh(o: &ObjRef, f: impl FnOnce(&MeshSettings) -> ApiValue) -> BindingResult<ApiValue> {
    let copy = input(o)?.borrow();
    Ok(f(copy.mesh_settings().map_err(wrap_error)?))
}
fn edit_mesh(o: &ObjRef, f: impl FnOnce(&mut MeshSettings) -> SimResult<()>) -> BindingResult<()> {
    f(input(o)?
        .borrow_mut()
        .mesh_settings_mut()
        .map_err(wrap_error)?)
    .map_err(wrap_error)
}
macro_rules! mesh_float {
    ($label:literal,$get:ident,$set:ident) => {
        prop_rw(
            $label,
            "float",
            |o| mesh(o, |m| ApiValue::Float(m.$get())),
            ParamType::Float,
            |o, v| edit_mesh(o, |m| m.$set(v.as_float())),
        )
    };
}
macro_rules! mesh_bool {
    ($label:literal,$get:ident,$set:ident) => {
        prop_rw(
            $label,
            "bool",
            |o| mesh(o, |m| ApiValue::Bool(m.$get())),
            ParamType::Bool,
            |o, v| edit_mesh(o, |m| m.$set(v.as_bool())),
        )
    };
}
fn mesh_class() -> ClassDef {
    class(
        MESH_SETTINGS,
        Some(BASE),
        vec![
            prop_rw(
                "elementOrderType",
                "int",
                |o| mesh(o, |m| int_value(m.element_order_type().api_value())),
                ParamType::Int,
                |o, v| {
                    let kind = ElementOrderTypes::from_api(to_i32(&v)).ok_or_else(invalid)?;
                    edit_mesh(o, |m| m.set_element_order_type(kind))
                },
            ),
            prop_rw(
                "elementSizeDeterminationType",
                "int",
                |o| {
                    mesh(o, |m| {
                        int_value(m.element_size_determination_type().api_value())
                    })
                },
                ParamType::Int,
                |o, v| {
                    let mode =
                        ElementSizeDeterminationTypes::from_api(to_i32(&v)).ok_or_else(invalid)?;
                    edit_mesh(o, |m| m.set_element_size_determination_type(mode))
                },
            ),
            mesh_float!(
                "modelBasedElementSize",
                model_based_element_size,
                set_model_based_element_size
            ),
            mesh_float!(
                "absoluteElementSize",
                absolute_element_size,
                set_absolute_element_size
            ),
            mesh_float!("minElementSize", min_element_size, set_min_element_size),
            mesh_float!("maxAspectRatio", max_aspect_ratio, set_max_aspect_ratio),
            mesh_float!("maxTurnAngle", max_turn_angle, set_max_turn_angle),
            mesh_float!(
                "maxAdjacentMeshSizeRatio",
                max_adjacent_mesh_size_ratio,
                set_max_adjacent_mesh_size_ratio
            ),
            mesh_bool!(
                "isCreatingCurvedMeshElements",
                is_creating_curved_mesh_elements,
                set_is_creating_curved_mesh_elements
            ),
            mesh_bool!(
                "isScalingMeshSizePerPart",
                is_scaling_mesh_size_per_part,
                set_is_scaling_mesh_size_per_part
            ),
        ],
    )
}
fn general() -> ClassDef {
    class(
        GENERAL,
        Some(BASE),
        vec![
            prop_rw(
                "removeRigidBodyModes",
                "bool",
                |o| {
                    Ok(ApiValue::Bool(
                        input(o)?
                            .borrow()
                            .general_settings()
                            .map_err(wrap_error)?
                            .remove_rigid_body_modes(),
                    ))
                },
                ParamType::Bool,
                |o, v| {
                    input(o)?
                        .borrow_mut()
                        .general_settings_mut()
                        .and_then(|g| g.set_remove_rigid_body_modes(v.as_bool()))
                        .map_err(wrap_error)
                },
            ),
            prop_rw(
                "contactDetectionTolerance",
                "float",
                |o| {
                    Ok(ApiValue::Float(
                        input(o)?
                            .borrow()
                            .general_settings()
                            .map_err(wrap_error)?
                            .contact_detection_tolerance(),
                    ))
                },
                ParamType::Float,
                |o, v| {
                    input(o)?
                        .borrow_mut()
                        .general_settings_mut()
                        .and_then(|g| g.set_contact_detection_tolerance(v.as_float()))
                        .map_err(wrap_error)
                },
            ),
        ],
    )
}
enum Report {
    Check(cw_simulation::PrecheckMessage),
    Details(cw_simulation::SolveDetails),
    Log(cw_simulation::SolveDetailsMessage),
}
impl ApiObject for Report {
    fn object_type(&self) -> String {
        match self {
            Self::Check(_) => MESSAGE,
            Self::Details(_) => DETAILS,
            Self::Log(_) => LOG,
        }
        .into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
fn report(o: &ObjRef) -> BindingResult<&Report> {
    downcast::<Report>(o, "simulation details")
}
fn severity() -> MemberDef {
    prop("severity", "int", |o| {
        Ok(int_value(match report(o)? {
            Report::Log(m) => m.severity().api_value(),
            Report::Check(m) => m.severity().api_value(),
            _ => unreachable!(),
        }))
    })
}
fn message() -> MemberDef {
    prop("message", "str", |o| {
        Ok(ApiValue::Str(
            match report(o)? {
                Report::Log(m) => m.message(),
                Report::Check(m) => m.message(),
                _ => unreachable!(),
            }
            .to_owned(),
        ))
    })
}
pub(super) fn study_members() -> Vec<MemberDef> {
    vec![
        prop_rw(
            "settings",
            "cw.sim.Settings",
            |o| {
                study(o, |s| {
                    ApiValue::Object(ObjRef::new(CopySettings(
                        CONFIG,
                        Rc::new(RefCell::new(s.settings())),
                    )))
                })
            },
            object(CONFIG),
            |o, v| {
                let copy = input(v.as_object().ok_or_else(invalid)?)?.borrow();
                edit(o, |s, n| s.commit_setup(n.study_id(), &copy))
            },
        ),
        prop("healthStatus", "int", |o| {
            read(o, |s, n| {
                let (t, r) = s.study_context(n.study_id()).ok_or_else(stale)?;
                t.health_status(r).map(|v| int_value(v.api_value()))
            })
        }),
        prop("precheckMessages", "list", |o| {
            read(o, |s, n| {
                let (t, r) = s.study_context(n.study_id()).ok_or_else(stale)?;
                Ok(ApiValue::object_vector(
                    "PrecheckMessage",
                    t.evaluate_precheck_messages(r)
                        .iter()
                        .cloned()
                        .map(|m| ObjRef::new(Report::Check(m))),
                ))
            })
        }),
        prop("solveDetails", "cw.sim.SolveDetails", |o| {
            study(o, |s| {
                s.solve_details().cloned().map_or(ApiValue::None, |d| {
                    ApiValue::Object(ObjRef::new(Report::Details(d)))
                })
            })
        }),
    ]
}
fn enumeration(class_type: &'static str, items: &[(&'static str, i32)]) -> ClassDef {
    ClassDef {
        class_type,
        base: None,
        kind: ClassKind::Enum(
            items
                .iter()
                .map(|&(name, n)| (name, i64::from(n)))
                .collect(),
        ),
        members: vec![],
    }
}
macro_rules! sim_enum {
    ($kind:ident) => {
        enumeration(
            concat!("cw::sim::", stringify!($kind)),
            cw_simulation::$kind::BINDINGS,
        )
    };
}
pub(super) fn classes() -> Vec<ClassDef> {
    vec![
        sim_enum!(StudyTypes),
        sim_enum!(StudyMeshStates),
        sim_enum!(StudyDisplayModes),
        sim_enum!(StudyResultStates),
        sim_enum!(PrecheckStates),
        sim_enum!(PrecheckMessageSeverities),
        sim_enum!(SolveDetailsMessageSeverities),
        sim_enum!(ElementOrderTypes),
        sim_enum!(ElementSizeDeterminationTypes),
        sim_enum!(HealthStatuses),
        sim_enum!(LocalMeshSizeTypes),
        sim_enum!(PointMassTypes),
        sim_enum!(PointMassPositionTypes),
        sim_enum!(LocalMeshControlTypes),
        sim_enum!(SimulationUnitSystems),
        sim_enum!(ForceUnits),
        sim_enum!(ConstraintTypes),
        sim_enum!(LoadTypes),
        sim_enum!(VectorDefinitionTypes),
        class(
            CONFIG,
            Some(BASE),
            vec![
                prop("generalSettings", "cw.sim.GeneralSettings", |o| {
                    child(o, GENERAL)
                }),
                prop("meshSettings", "cw.sim.MeshSettings", |o| {
                    child(o, MESH_SETTINGS)
                }),
                prop("solveSettings", "cw.sim.SolveSettings", |o| {
                    child(o, SOLVER)
                }),
            ],
        ),
        class(SOLVER, Some(BASE), vec![]),
        mesh_class(),
        general(),
        class(
            MESSAGE,
            Some(BASE),
            vec![
                severity(),
                message(),
                prop("resolutions", "list", |o| {
                    let Report::Check(m) = report(o)? else {
                        unreachable!()
                    };
                    Ok(ApiValue::string_vector(m.resolutions().iter().cloned()))
                }),
            ],
        ),
        class(LOG, Some(BASE), vec![severity(), message()]),
        class(
            DETAILS,
            Some(BASE),
            vec![
                prop("timestampLabel", "str", |o| {
                    let Report::Details(d) = report(o)? else {
                        unreachable!()
                    };
                    Ok(ApiValue::Str(d.timestamp_label().into()))
                }),
                prop("messages", "list", |o| {
                    let Report::Details(d) = report(o)? else {
                        unreachable!()
                    };
                    Ok(ApiValue::object_vector(
                        "SolveDetailsMessage",
                        d.messages()
                            .iter()
                            .cloned()
                            .map(|m| ObjRef::new(Report::Log(m))),
                    ))
                }),
            ],
        ),
    ]
}
