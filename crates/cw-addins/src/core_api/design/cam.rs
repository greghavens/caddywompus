//! Scripting objects for the manufacturing product of the active document.
mod params;
mod programs;
use cw_cam::document::NcProgramInput;
mod tools;
use super::*;
use crate::dispatch::VectorValue;
use cw_cam::{
    CamError, CamResult,
    document::{
        CamDocument, GenerateToolpathFuture, ObjectId, ObjectKind, OperationInput, SetupInput,
    },
    enums::OperationTypes,
    model::{DesignModel, EntityKind, EntityRef, InMemoryModel},
};

const CAM: &str = "cw::cam::CAM";
const PRODUCTS: &str = "cw::core::Products";
const SETUP_IN: &str = "cw::cam::SetupInput";
const OP_IN: &str = "cw::cam::OperationInput";
const SETUP: &str = "cw::cam::Setup";
const OP: &str = "cw::cam::Operation";
const FUTURE: &str = "cw::cam::GenerateToolpathFuture";
const BASE_OP: &str = "cw::cam::OperationBase";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Item {
    Products,
    Product,
    Setups,
    Programs,
    Program(ObjectId),
    Setup(ObjectId),
    Operations(ObjectId),
    Operation(ObjectId),
}
use Item as I;
impl Item {
    pub(super) fn class(self) -> &'static str {
        match self {
            I::Products => PRODUCTS,
            I::Product => CAM,
            I::Programs => programs::PROGRAMS,
            I::Program(_) => programs::PROGRAM,
            I::Setups => "cw::cam::Setups",
            I::Setup(_) => SETUP,
            I::Operations(_) => "cw::cam::Operations",
            I::Operation(_) => OP,
        }
    }
    fn id(self) -> Option<ObjectId> {
        match self {
            I::Setup(id) | I::Operations(id) | I::Operation(id) | I::Program(id) => Some(id),
            _ => None,
        }
    }
    pub(super) fn live(self, document: &CamDocument) -> bool {
        self.id().is_none_or(|id| document.object(id).is_ok())
    }
}

fn item(d: &Design, t: Item) -> ApiValue {
    value(d, T::Manufacture(t))
}
fn failure(e: CamError) -> BindingError {
    BindingError::Runtime(crate::error::runtime_error_text(e.code.value(), &e.message))
}

pub(super) fn live(root: ComponentKey, t: Item) -> bool {
    if t.id().is_none() {
        return access(Some(root), |_| Ok(())).is_ok();
    }
    product(root, |_, c, _| Ok(t.live(c))).unwrap_or(false)
}

fn product<R>(
    root: ComponentKey,
    f: impl FnOnce(&Design, &mut CamDocument, &InMemoryModel) -> CamResult<R>,
) -> BindingResult<R> {
    let h = require_session()?;
    let doc = h.document.borrow().clone().ok_or_else(invalid)?;
    let doc = doc.try_lock().map_err(|_| invalid())?;
    if doc.design().root_component_key() != root {
        return Err(invalid());
    }
    let mut state = h.manufacturing.try_borrow_mut().map_err(|_| invalid())?;
    let (cam, model) = state
        .resolve(&doc)
        .map_err(|e| BindingError::Runtime(e.to_string()))?;
    f(doc.design(), cam, model).map_err(failure)
}

fn on<R>(
    o: &ObjRef,
    f: impl FnOnce(&Design, &mut CamDocument, &InMemoryModel, Item) -> CamResult<R>,
) -> BindingResult<R> {
    let Handle(root, T::Manufacture(t)) = downcast(o, "CAM")? else {
        return Err(invalid());
    };
    product(*root, |d, c, m| {
        if !t.live(c) {
            return Err(CamError::bad_call("deleted CAM object"));
        }
        f(d, c, m, *t)
    })
}

fn op_id(o: &ObjRef, root: ComponentKey) -> CamResult<ObjectId> {
    let Some(Handle(owner, T::Manufacture(I::Setup(id) | I::Operation(id)))) =
        o.downcast::<Handle>()
    else {
        return Err(CamError::bad_call("expected a setup or operation"));
    };
    if *owner != root {
        return Err(CamError::bad_call("different document"));
    }
    Ok(*id)
}

fn items(v: &ApiValue) -> CamResult<Vec<ObjRef>> {
    match v {
        ApiValue::Object(o) => Ok(o
            .downcast::<ObjectCollectionObject>()
            .map_or_else(|| vec![o.clone()], ObjectCollectionObject::items)),
        ApiValue::List(values) | ApiValue::Vector(VectorValue { items: values, .. }) => values
            .iter()
            .map(|v| {
                v.as_object()
                    .cloned()
                    .ok_or_else(|| CamError::bad_call("expected an object"))
            })
            .collect(),
        _ => Err(CamError::bad_call("expected a CAM object or collection")),
    }
}

fn ids(d: &Design, v: &ApiValue) -> CamResult<Vec<ObjectId>> {
    items(v)?
        .iter()
        .map(|o| op_id(o, d.root_component_key()))
        .collect()
}

fn model_object(d: &Design, r: &EntityRef) -> DesignResult<Option<ApiValue>> {
    let root = d.root_component_key();
    Ok(match r.kind {
        EntityKind::Component if r.path == "root" => Some(value(d, T::Component(root))),
        EntityKind::BRepBody => d
            .solid_body_keys()
            .values()
            .find(|k| {
                r.path
                    .ends_with(&format!("/body/{}-{}", k.source(), k.ordinal()))
            })
            .map(|k| value(d, T::Body(*k))),
        EntityKind::Occurrence => occurrences::machining_instance(d, &r.path)?,
        _ => None,
    })
}
fn body_or_component(d: &Design, model: &InMemoryModel, o: &ObjRef) -> CamResult<Vec<EntityRef>> {
    let bad =
        || CamError::bad_call("the setup needs a body, occurrence or component in this design");
    let root = d.root_component_key();
    let reference = if let Some(Handle(owner, t)) = o.downcast::<Handle>() {
        if *owner != root {
            return Err(bad());
        }
        match t {
            T::Component(c) => EntityRef::new(
                EntityKind::Component,
                if *c == root {
                    "root".into()
                } else {
                    format!("component/{}", c.index())
                },
            ),
            T::Body(k) => {
                d.body_name(*k).map_err(|_| bad())?;
                let suffix = format!("/body/{}-{}", k.source(), k.ordinal());
                let bodies: Vec<_> = model
                    .entities_of_kind(EntityKind::BRepBody)
                    .filter(|b| b.path.ends_with(&suffix))
                    .cloned()
                    .collect();
                if bodies.is_empty() {
                    return Err(bad());
                }
                return Ok(bodies);
            }
            _ => return Err(bad()),
        }
    } else if let Some(path) = occurrences::machining_path(o, root) {
        EntityRef::new(EntityKind::Occurrence, path)
    } else {
        return Err(bad());
    };
    if !model.contains(&reference) {
        return Err(bad());
    }
    Ok(vec![reference])
}

#[derive(Debug)]
struct Draft<K>(ComponentKey, RefCell<K>);
impl<K: 'static> ApiObject for Draft<K> {
    fn object_type(&self) -> String {
        if std::any::TypeId::of::<K>() == std::any::TypeId::of::<SetupInput>() {
            SETUP_IN
        } else if std::any::TypeId::of::<K>() == std::any::TypeId::of::<NcProgramInput>() {
            programs::INPUT
        } else {
            OP_IN
        }
        .into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.0), |_| Ok(())).is_ok()
    }
}
fn draft<K: 'static>(d: &Design, k: K) -> ApiValue {
    ApiValue::Object(ObjRef::new(Draft(d.root_component_key(), RefCell::new(k))))
}
fn input<K: 'static + Clone>(v: &ApiValue, d: &Design) -> CamResult<K> {
    let h = v
        .as_object()
        .and_then(|o| o.downcast::<Draft<K>>())
        .filter(|h| h.0 == d.root_component_key())
        .ok_or_else(|| CamError::bad_call("invalid CAM input"))?;
    Ok(h.1.borrow().clone())
}
struct Future(ComponentKey, GenerateToolpathFuture);
impl ApiObject for Future {
    fn object_type(&self) -> String {
        FUTURE.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.0), |_| Ok(())).is_ok()
    }
}
fn generated(d: &Design, f: GenerateToolpathFuture) -> ApiValue {
    ApiValue::Object(ObjRef::new(Future(d.root_component_key(), f)))
}
fn future(o: &ObjRef) -> BindingResult<&GenerateToolpathFuture> {
    Ok(&downcast::<Future>(o, "GenerateToolpathFuture")?.1)
}

fn children(cam: &CamDocument, owner: Item) -> CamResult<Vec<ObjectId>> {
    match owner {
        I::Programs => Ok(cam.nc_programs().to_vec()),
        I::Setups => Ok(cam.setups()),
        I::Operations(id) => Ok(cam
            .children(id)?
            .iter()
            .copied()
            .filter(|id| {
                cam.object(*id)
                    .is_ok_and(|o| o.kind == ObjectKind::Operation)
            })
            .collect()),
        _ => Err(CamError::internal("invalid collection")),
    }
}
fn entry(owner: Item, id: ObjectId) -> Item {
    match owner {
        I::Setups => I::Setup(id),
        I::Programs => I::Program(id),
        _ => I::Operation(id),
    }
}
fn collection_class(owner: Item) -> ClassDef {
    let kind = owner.class();
    let item_type = match owner {
        I::Programs => "cw.cam.NCProgram",
        I::Setups => "cw.cam.Setup",
        _ => "cw.cam.Operation",
    };
    let mut c = class(
        kind,
        Some(BASE),
        vec![
            prop("count", "int", |o| {
                on(o, |_, c, _, t| {
                    Ok(ApiValue::Int(children(c, t)?.len() as i64))
                })
            }),
            method(
                "item",
                vec![Param::new("index", ParamType::Int)],
                item_type,
                |o, a| {
                    on(o, |d, c, _, t| {
                        let list = children(c, t)?;
                        Ok(index_of(&a[0])
                            .and_then(|n| list.get(n))
                            .map_or(ApiValue::None, |&id| item(d, entry(t, id))))
                    })
                },
            ),
            method(
                "itemByName",
                vec![Param::new("name", ParamType::Str)],
                item_type,
                |o, a| {
                    on(o, |d, c, _, t| {
                        for id in children(c, t)? {
                            if c.object(id)?.name == a[0].as_str() {
                                return Ok(item(d, entry(t, id)));
                            }
                        }
                        Ok(ApiValue::None)
                    })
                },
            ),
        ],
    );
    if owner == I::Setups {
        c.members.extend([
            method(
                "createInput",
                vec![Param::new("operationType", ParamType::Int)],
                "cw.cam.SetupInput",
                |o, a| {
                    on(o, |d, c, _, _| {
                        let kind = OperationTypes::from_value(to_i32(&a[0]))
                            .ok_or_else(|| CamError::bad_call("invalid operation type"))?;
                        Ok(draft(d, c.create_setup_input(kind)))
                    })
                },
            ),
            method(
                "add",
                vec![Param::new(
                    "input",
                    ParamType::Object {
                        class_type: SETUP_IN,
                        nullable: false,
                    },
                )],
                "cw.cam.Setup",
                |o, a| {
                    on(o, |d, c, _, _| {
                        Ok(item(d, I::Setup(c.add_setup(input(&a[0], d)?)?)))
                    })
                },
            ),
        ]);
    } else if matches!(owner, I::Operations(_)) {
        c.members.extend([
            method(
                "createInput",
                vec![Param::new("strategy", ParamType::Str)],
                "cw.cam.OperationInput",
                |o, a| {
                    on(o, |d, c, _, _| {
                        Ok(draft(d, c.create_operation_input(a[0].as_str())?))
                    })
                },
            ),
            method(
                "add",
                vec![Param::new(
                    "input",
                    ParamType::Object {
                        class_type: OP_IN,
                        nullable: false,
                    },
                )],
                "cw.cam.Operation",
                |o, a| {
                    on(o, |d, c, m, t| {
                        let I::Operations(setup) = t else {
                            unreachable!()
                        };
                        Ok(item(
                            d,
                            I::Operation(c.add_operation(setup, input(&a[0], d)?, m)?),
                        ))
                    })
                },
            ),
        ]);
    }
    c
}

fn cam_class() -> ClassDef {
    class(
        CAM,
        Some("cw::core::Product"),
        vec![
            prop("setups", "cw.cam.Setups", |o| {
                on(o, |d, _, _, _| Ok(item(d, I::Setups)))
            }),
            programs::estimate(),
            prop("ncPrograms", "cw.cam.NCPrograms", |o| {
                on(o, |d, _, _, _| Ok(item(d, I::Programs)))
            }),
            prop("activeSetup", "cw.cam.Setup", |o| {
                on(o, |d, c, _, _| {
                    Ok(c.active()
                        .map_or(ApiValue::None, |id| item(d, I::Setup(id))))
                })
            }),
            prop("allOperations", "cw.core.ObjectCollection", |o| {
                on(o, |d, c, _, _| {
                    Ok(ApiValue::Object(ObjRef::new(
                        ObjectCollectionObject::read_only(
                            c.all_operations(None)
                                .into_iter()
                                .map(|id| {
                                    ObjRef::new(Handle(
                                        d.root_component_key(),
                                        T::Manufacture(I::Operation(id)),
                                    ))
                                })
                                .collect(),
                        ),
                    )))
                })
            }),
            method(
                "generateToolpath",
                vec![Param::new("operations", ParamType::Any)],
                "cw.cam.GenerateToolpathFuture",
                |o, a| {
                    on(o, |d, c, m, _| {
                        Ok(generated(d, c.generate_toolpath(&ids(d, &a[0])?, m)?))
                    })
                },
            ),
            method(
                "generateAllToolpaths",
                vec![Param::new("skipValid", ParamType::Bool)],
                "cw.cam.GenerateToolpathFuture",
                |o, a| {
                    on(o, |d, c, m, _| {
                        Ok(generated(d, c.generate_all_toolpaths(a[0].as_bool(), m)))
                    })
                },
            ),
            method(
                "clearToolpath",
                vec![Param::new("operations", ParamType::Any)],
                "bool",
                |o, a| {
                    on(o, |d, c, _, _| {
                        c.clear_toolpath(&ids(d, &a[0])?).map(ApiValue::Bool)
                    })
                },
            ),
            method("clearAllToolpaths", vec![], "bool", |o, _| {
                on(o, |_, c, _, _| c.clear_all_toolpaths().map(ApiValue::Bool))
            }),
            method(
                "checkToolpath",
                vec![Param::new("operations", ParamType::Any)],
                "bool",
                |o, a| {
                    on(o, |d, c, m, _| {
                        c.check_toolpath(&ids(d, &a[0])?, m).map(ApiValue::Bool)
                    })
                },
            ),
        ],
    )
}

macro_rules! enum_api {
    ($list:expr,$ty:ident,$name:literal) => {
        $list.push(ClassDef {
            class_type: $name,
            base: None,
            kind: ClassKind::Enum(
                $ty::ALL
                    .iter()
                    .map(|v| (v.name(), i64::from(v.value())))
                    .collect(),
            ),
            members: Vec::new(),
        })
    };
}
mod holes;
pub(super) fn install(classes: &mut Vec<ClassDef>) {
    use cw_cam::params::FloatParameterValueTypes;
    enum_api!(
        classes,
        FloatParameterValueTypes,
        "cw::cam::FloatParameterValueTypes"
    );
    use cw_cam::enums::{LoopTypes, SideTypes};
    enum_api!(classes, LoopTypes, "cw::cam::LoopTypes");
    enum_api!(classes, SideTypes, "cw::cam::SideTypes");
    params::install(classes);
    holes::install(classes);
    enum_api!(classes, OperationTypes, "cw::cam::OperationTypes");
    use cw_cam::enums::{AutomaticGenerationModes, OperationStates, SetupStockModes};
    enum_api!(classes, OperationStates, "cw::cam::OperationStates");
    enum_api!(classes, SetupStockModes, "cw::cam::SetupStockModes");
    enum_api!(
        classes,
        AutomaticGenerationModes,
        "cw::cam::AutomaticGenerationModes"
    );
    classes.extend([
        class(
            PRODUCTS,
            Some(BASE),
            vec![
                prop("count", "int", |o| with(o, |_, _| Ok(ApiValue::Int(2)))),
                method(
                    "item",
                    vec![Param::new("index", ParamType::Int)],
                    "cw.core.Product",
                    |o, a| {
                        with(o, |d, _| {
                            Ok(match index_of(&a[0]) {
                                Some(0) => value(d, T::Design),
                                Some(1) => item(d, I::Product),
                                _ => ApiValue::None,
                            })
                        })
                    },
                ),
                method(
                    "itemByProductType",
                    vec![Param::new("productType", ParamType::Str)],
                    "cw.core.Product",
                    |o, a| {
                        with(o, |d, _| {
                            Ok(match a[0].as_str() {
                                "CAMProductType" => item(d, I::Product),
                                "DesignProductType" => value(d, T::Design),
                                _ => ApiValue::None,
                            })
                        })
                    },
                ),
            ],
        ),
        cam_class(),
        collection_class(I::Setups),
        collection_class(I::Operations(0)),
        class(
            SETUP_IN,
            Some(BASE),
            vec![
                params::member(),
                prop_rw(
                    "name",
                    "str",
                    |o| {
                        Ok(ApiValue::Str(
                            downcast::<Draft<SetupInput>>(o, "SetupInput")?
                                .1
                                .borrow()
                                .name
                                .clone(),
                        ))
                    },
                    ParamType::Str,
                    |o, v| {
                        downcast::<Draft<SetupInput>>(o, "SetupInput")?
                            .1
                            .borrow_mut()
                            .name = v.as_str().to_string();
                        Ok(())
                    },
                ),
                prop_rw(
                    "models",
                    "object[]",
                    |o| {
                        let draft = downcast::<Draft<SetupInput>>(o, "SetupInput")?;
                        access(Some(draft.0), |d| {
                            let mut list = vec![];
                            for r in &draft.1.borrow().models {
                                if let Some(h) = model_object(d, r)? {
                                    list.push(h);
                                }
                            }
                            Ok(ApiValue::Vector(VectorValue {
                                element: "Object".into(),
                                items: list,
                            }))
                        })
                    },
                    ParamType::Any,
                    |o, v| {
                        let draft = downcast::<Draft<SetupInput>>(o, "SetupInput")?;
                        product(draft.0, |d, _, m| {
                            let mut bodies = Vec::new();
                            for obj in items(&v)? {
                                bodies.extend(body_or_component(d, m, &obj)?);
                            }
                            draft.1.borrow_mut().models = bodies;
                            Ok(())
                        })
                    },
                ),
            ],
        ),
        class(
            OP_IN,
            Some(BASE),
            vec![
                params::member(),
                prop_rw(
                    "generationMode",
                    "int",
                    |o| {
                        Ok(int_value(
                            downcast::<Draft<OperationInput>>(o, "OperationInput")?
                                .1
                                .borrow()
                                .generation_mode
                                .value(),
                        ))
                    },
                    ParamType::Int,
                    |o, v| {
                        let mode =
                            AutomaticGenerationModes::from_value(to_i32(&v)).ok_or_else(|| {
                                failure(CamError::bad_call("invalid generation mode"))
                            })?;
                        downcast::<Draft<OperationInput>>(o, "OperationInput")?
                            .1
                            .borrow_mut()
                            .generation_mode = mode;
                        Ok(())
                    },
                ),
                prop_rw(
                    "displayName",
                    "str",
                    |o| {
                        Ok(ApiValue::Str(
                            downcast::<Draft<OperationInput>>(o, "OperationInput")?
                                .1
                                .borrow()
                                .display_name
                                .clone(),
                        ))
                    },
                    ParamType::Str,
                    |o, v| {
                        downcast::<Draft<OperationInput>>(o, "OperationInput")?
                            .1
                            .borrow_mut()
                            .display_name = v.as_str().to_string();
                        Ok(())
                    },
                ),
                prop("strategy", "str", |o| {
                    Ok(ApiValue::Str(
                        downcast::<Draft<OperationInput>>(o, "OperationInput")?
                            .1
                            .borrow()
                            .strategy()
                            .to_string(),
                    ))
                }),
            ],
        ),
        class(
            BASE_OP,
            Some(BASE),
            vec![
                params::member(),
                prop_rw(
                    "name",
                    "str",
                    |o| {
                        on(o, |_, c, _, t| {
                            Ok(ApiValue::Str(c.object(t.id().unwrap())?.name.clone()))
                        })
                    },
                    ParamType::Str,
                    |o, v| on(o, |_, c, _, t| c.set_name(t.id().unwrap(), v.as_str())),
                ),
                prop("operationId", "int", |o| {
                    on(o, |_, _, _, t| Ok(int_value(t.id().unwrap())))
                }),
                prop("hasToolpath", "bool", |o| {
                    on(o, |_, c, _, t| {
                        Ok(ApiValue::Bool(c.toolpath(t.id().unwrap()).is_some()))
                    })
                }),
                prop("isToolpathValid", "bool", |o| {
                    on(o, |_, c, _, t| {
                        Ok(ApiValue::Bool(c.is_toolpath_valid(t.id().unwrap())))
                    })
                }),
                prop("error", "str", |o| {
                    on(o, |_, c, _, t| {
                        Ok(ApiValue::Str(c.object(t.id().unwrap())?.error.clone()))
                    })
                }),
                prop("warning", "str", |o| {
                    on(o, |_, c, _, t| {
                        Ok(ApiValue::Str(c.object(t.id().unwrap())?.warning.clone()))
                    })
                }),
                method("deleteMe", vec![], "bool", |o, _| {
                    on(o, |_, c, _, t| {
                        c.delete(t.id().unwrap()).map(ApiValue::Bool)
                    })
                }),
            ],
        ),
        class(
            SETUP,
            Some(BASE_OP),
            vec![
                prop("operations", "cw.cam.Operations", |o| {
                    on(o, |d, _, _, t| Ok(item(d, I::Operations(t.id().unwrap()))))
                }),
                prop("isActive", "bool", |o| {
                    on(o, |_, c, _, t| Ok(ApiValue::Bool(c.active() == t.id())))
                }),
                method("activate", vec![], "bool", |o, _| {
                    on(o, |_, c, _, t| {
                        c.activate(t.id().unwrap()).map(ApiValue::Bool)
                    })
                }),
            ],
        ),
        class(
            OP,
            Some(BASE_OP),
            vec![
                prop("strategy", "str", |o| {
                    on(o, |_, c, _, t| {
                        Ok(ApiValue::Str(c.object(t.id().unwrap())?.strategy.clone()))
                    })
                }),
                prop("operationState", "int", |o| {
                    on(o, |_, c, _, t| {
                        c.operation_state(t.id().unwrap())
                            .map(|s| int_value(s.value()))
                    })
                }),
            ],
        ),
        class(
            FUTURE,
            Some(BASE),
            vec![
                prop("isGenerationCompleted", "bool", |o| {
                    Ok(ApiValue::Bool(future(o)?.is_generation_completed()))
                }),
                prop("numberOfOperations", "int", |o| {
                    Ok(ApiValue::Int(future(o)?.number_of_operations() as i64))
                }),
                prop("numberOfCompleted", "int", |o| {
                    Ok(ApiValue::Int(future(o)?.number_of_completed as i64))
                }),
                prop("numberOfTasks", "int", |o| {
                    Ok(ApiValue::Int(future(o)?.number_of_tasks as i64))
                }),
                prop("numberOfCompletedTasks", "int", |o| {
                    Ok(ApiValue::Int(future(o)?.number_of_completed_tasks as i64))
                }),
            ],
        ),
    ]);
    programs::install(classes);
    tools::install(classes);
}
