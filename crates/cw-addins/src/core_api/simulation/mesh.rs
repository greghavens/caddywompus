//! Per-selection mesh refinement for local studies.
use super::*;
use cw_simulation::{LocalMeshControl, LocalMeshControlInput, LocalMeshSizeTypes};

pub(super) const SET: &str = "cw::sim::LocalMeshControls";
pub(super) const CONTROL: &str = "cw::sim::LocalMeshControlByEntities";
const INPUT: &str = "cw::sim::LocalMeshControlByEntitiesInput";
const CONTROL_BASE: &str = "cw::sim::LocalMeshControl";
const INPUT_BASE: &str = "cw::sim::LocalMeshControlInput";

pub(super) fn controls() -> MemberDef {
    prop("localMeshControls", "cw.sim.LocalMeshControls", |o| {
        let h = handle(o)?;
        Ok(value(h.0, Refinement(h.1.study_id(), None)))
    })
}
pub(super) fn item(t: &Study, i: usize) -> SimResult<&LocalMeshControl> {
    t.local_mesh_controls()
        .items()
        .get(i)
        .filter(|c| c.is_valid())
        .ok_or_else(stale)
}

fn query<R>(o: &ObjRef, f: impl FnOnce(&LocalMeshControl) -> R) -> BindingResult<R> {
    let i = slot(o)?;
    read(o, |s, n| {
        Ok(f(item(s.study_by_id(n.study_id()).ok_or_else(stale)?, i)?))
    })
}
fn slot(o: &ObjRef) -> BindingResult<usize> {
    match handle(o)?.1 {
        Refinement(_, Some(i)) => Ok(i),
        _ => Err(invalid()),
    }
}
fn change(
    o: &ObjRef,
    kind: Change,
    f: impl FnOnce(&mut LocalMeshControl) -> SimResult<bool>,
) -> BindingResult<bool> {
    let i = slot(o)?;
    change_study(o, kind, |t, _, _| {
        let c = t
            .local_mesh_controls_mut()
            .items_mut()
            .get_mut(i)
            .filter(|c| c.is_valid())
            .ok_or_else(stale)?;
        if !f(c)? {
            return Err(SimError::new(
                ErrorCode::BadApiCall,
                "invalid mesh control value",
            ));
        }
        Ok(true)
    })
}

struct Request(Handle, RefCell<LocalMeshControlInput>);
impl ApiObject for Request {
    fn object_type(&self) -> String {
        INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        self.0.is_valid()
    }
}
fn input(o: &ObjRef) -> BindingResult<&Request> {
    downcast::<Request>(o, INPUT)
}
fn create(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let h = handle(o)?;
    let refs = conditions::selection(o, &a[0])?;
    let ty = LocalMeshSizeTypes::from_api(to_i32(&a[2])).ok_or_else(invalid)?;
    let spec = study(o, |t| {
        t.local_mesh_controls()
            .create_by_entities_local_mesh_control_input(refs, a[1].as_float(), ty)
    })?
    .map_err(wrap_error)?;
    Ok(ApiValue::Object(ObjRef::new(Request(
        Handle(h.0, h.1),
        RefCell::new(spec),
    ))))
}
fn add(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let h = handle(o)?;
    let request = input(a[0].as_object().ok_or_else(invalid)?)?;
    if request.0 != *h {
        return Err(invalid());
    }
    edit(o, |s, n| {
        s.edit_inputs(n.study_id(), |t, reg| {
            let set = t.local_mesh_controls_mut();
            let slot = set.items().len();
            set.add(Some(&request.1.borrow()), reg)?;
            Ok(value(h.0, Refinement(n.study_id(), Some(slot))))
        })
    })
}
fn collection_class() -> ClassDef {
    class(
        SET,
        Some(BASE),
        vec![
            prop("count", "int", |o| {
                study(o, |t| {
                    ApiValue::Int(
                        i64::try_from(t.local_mesh_controls().count()).unwrap_or(i64::MAX),
                    )
                })
            }),
            method(
                "item",
                vec![Param::new("index", ParamType::Int)],
                "cw.sim.LocalMeshControl",
                |o, a| {
                    let i = index_of(&a[0]).ok_or_else(bad_index)?;
                    let h = handle(o)?;
                    study(o, |t| {
                        t.local_mesh_controls()
                            .items()
                            .iter()
                            .enumerate()
                            .filter(|(_, c)| c.is_valid())
                            .nth(i)
                            .map(|(k, _)| value(h.0, Refinement(h.1.study_id(), Some(k))))
                    })?
                    .ok_or_else(bad_index)
                },
            ),
            method(
                "itemByName",
                vec![Param::new("name", ParamType::Str)],
                "cw.sim.LocalMeshControl",
                |o, a| {
                    let h = handle(o)?;
                    study(o, |t| {
                        t.local_mesh_controls()
                            .items()
                            .iter()
                            .position(|c| c.name().is_ok_and(|v| v == a[0].as_str()))
                            .map_or(ApiValue::None, |i| {
                                value(h.0, Refinement(h.1.study_id(), Some(i)))
                            })
                    })
                },
            ),
            method(
                "createByEntitiesLocalMeshControlInput",
                vec![
                    Param::new("entities", ParamType::Any),
                    Param::new("meshSize", ParamType::Float),
                    Param::optional(
                        "sizeType",
                        ParamType::Int,
                        int_value(LocalMeshSizeTypes::AbsoluteSizeType.api_value()),
                    ),
                ],
                "cw.sim.LocalMeshControlInput",
                create,
            ),
            method(
                "add",
                vec![Param::new("input", object(INPUT_BASE))],
                "cw.sim.LocalMeshControl",
                add,
            ),
        ],
    )
}
fn common() -> Vec<MemberDef> {
    vec![
        prop("type", "int", |o| {
            query(o, |c| int_value(c.mesh_control_type().api_value()))
        }),
        prop_rw(
            "name",
            "str",
            |o| query(o, |c| c.name().map(|v| ApiValue::Str(v.into())))?.map_err(wrap_error),
            ParamType::Str,
            |o, v| change(o, Change::Presentation, |c| c.set_name(v.as_str())).map(|_| ()),
        ),
        prop_rw(
            "isSuppressed",
            "bool",
            |o| query(o, |c| ApiValue::Bool(c.is_suppressed())),
            ParamType::Bool,
            |o, v| change(o, Change::Inputs, |c| c.set_suppressed(v.as_bool())).map(|_| ()),
        ),
        prop("healthStatus", "int", |o| {
            let i = slot(o)?;
            read(o, |s, n| {
                let c = item(s.study_by_id(n.study_id()).ok_or_else(stale)?, i)?;
                Ok(int_value(c.health_status(s.entities()).api_value()))
            })
        }),
        method("deleteMe", vec![], "bool", |o, _| {
            change(o, Change::Inputs, LocalMeshControl::delete_me).map(ApiValue::Bool)
        }),
    ]
}
fn sizing<const DRAFT: bool>() -> Vec<MemberDef> {
    vec![
        prop_rw(
            "entities",
            "list",
            |o| {
                if DRAFT {
                    let r = input(o)?;
                    conditions::objects(&r.0, r.1.borrow().entities())
                } else {
                    conditions::objects(handle(o)?, &query(o, |c| c.entities().to_vec())?)
                }
            },
            ParamType::Any,
            |o, v| {
                if DRAFT {
                    let r = input(o)?;
                    let refs = conditions::selected_by(&r.0, &v)?;
                    r.1.borrow_mut()
                        .set_entities(refs)
                        .map_err(wrap_error)
                        .and_then(accepted)
                } else {
                    let refs = conditions::selection(o, &v)?;
                    change(o, Change::Inputs, |c| c.set_entities(refs)).and_then(accepted)
                }
            },
        ),
        prop("meshSizeType", "int", |o| {
            if DRAFT {
                Ok(int_value(input(o)?.1.borrow().mesh_size_type().api_value()))
            } else {
                query(o, |c| int_value(c.mesh_size_type().api_value()))
            }
        }),
        prop_rw(
            "meshSize",
            "float",
            |o| {
                if DRAFT {
                    Ok(ApiValue::Float(input(o)?.1.borrow().mesh_size()))
                } else {
                    query(o, |c| ApiValue::Float(c.mesh_size()))
                }
            },
            ParamType::Float,
            |o, v| {
                let size = v.as_float();
                if DRAFT {
                    input(o)?
                        .1
                        .borrow_mut()
                        .set_mesh_size(size)
                        .map_err(wrap_error)
                        .and_then(accepted)
                } else {
                    change(o, Change::Inputs, |c| c.set_mesh_size(size)).and_then(accepted)
                }
            },
        ),
    ]
}
fn accepted(ok: bool) -> BindingResult<()> {
    if ok { Ok(()) } else { Err(invalid()) }
}
pub(super) fn classes() -> Vec<ClassDef> {
    vec![
        collection_class(),
        class(CONTROL_BASE, Some(BASE), common()),
        class(CONTROL, Some(CONTROL_BASE), sizing::<false>()),
        class(
            INPUT_BASE,
            Some(BASE),
            vec![prop("type", "int", |o| {
                Ok(int_value(
                    input(o)?.1.borrow().mesh_control_type().api_value(),
                ))
            })],
        ),
        class(INPUT, Some(INPUT_BASE), sizing::<true>()),
    ]
}
