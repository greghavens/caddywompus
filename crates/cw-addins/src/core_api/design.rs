//! Script handles retain design keys, never a borrowed document or a lock.
mod attributes;
mod brep;
mod cam;
mod occurrences;
#[macro_use]
mod rule_handles;
mod plastic_rules;
mod rules;
mod sheet;
pub(in crate::core_api) mod sketch;
use super::*;
use cw_design::{
    Design, DesignResult,
    types::{BodyKey, ComponentKey, DesignType, EntryKey, ParamKey, ValueInput},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Target {
    Sketch(sketch::Item),
    Attributes(attributes::Owner),
    Attribute(cw_design::attributes::AttributeKey),
    Document,
    Manufacture(cam::Item),
    Design,
    Components,
    Component(ComponentKey),
    Bodies(ComponentKey),
    Body(BodyKey),
    Timeline,
    Entry(EntryKey),
    Users,
    Parameters,
    Parameter(ParamKey, bool),
}
use Target as T;
impl Target {
    fn class(self) -> &'static str {
        match self {
            T::Sketch(item) => item.class(),
            T::Attributes(_) => "cw::core::Attributes",
            T::Attribute(_) => "cw::core::Attribute",
            T::Document => "cw::core::Document",
            T::Manufacture(t) => t.class(),
            T::Design => "cw::fusion::Design",
            T::Components => "cw::fusion::Components",
            T::Component(_) => "cw::fusion::Component",
            T::Bodies(_) => "cw::fusion::BRepBodies",
            T::Body(_) => "cw::fusion::BRepBody",
            T::Timeline => "cw::fusion::Timeline",
            T::Entry(_) => "cw::fusion::TimelineObject",
            T::Users => "cw::fusion::UserParameters",
            T::Parameters => "cw::fusion::ParameterList",
            T::Parameter(_, true) => "cw::fusion::UserParameter",
            T::Parameter(_, false) => "cw::fusion::ModelParameter",
        }
    }
}
#[derive(Debug, PartialEq, Eq)]
struct Handle(ComponentKey, Target);
impl ApiObject for Handle {
    fn object_type(&self) -> String {
        self.1.class().into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>() == Some(self)
    }
    fn is_valid(&self) -> bool {
        if let T::Manufacture(t) = self.1 {
            return cam::live(self.0, t);
        }
        access(Some(self.0), |d| {
            Ok(match self.1 {
                T::Sketch(item) => item.live(d),
                T::Attributes(owner) => d.attributes(&owner.into()).is_ok(),
                T::Attribute(key) => d.attribute_value(key).is_ok(),
                T::Component(key) | T::Bodies(key) => d.component_name(key).is_ok(),
                T::Body(key) => d.body_name(key).is_ok(),
                T::Entry(key) => d.entry_name(key).is_ok(),
                T::Parameter(key, _) => d.parameter_name(key).is_ok(),
                _ => true,
            })
        })
        .unwrap_or(false)
    }
}
fn value(d: &Design, t: Target) -> ApiValue {
    ApiValue::Object(ObjRef::new(Handle(d.root_component_key(), t)))
}
fn invalid() -> BindingError {
    BindingError::Runtime(crate::error::runtime_error_text(
        4,
        "the active design changed",
    ))
}
fn access<R>(
    root: Option<ComponentKey>,
    f: impl FnOnce(&mut Design) -> DesignResult<R>,
) -> BindingResult<R> {
    let slot = require_session()?.document;
    let doc = slot.borrow().clone().ok_or_else(invalid)?;
    let mut guard = doc
        .try_lock()
        .map_err(|_| BindingError::Runtime("document busy".into()))?;
    let d = guard.design_mut();
    if root.is_some_and(|r| r != d.root_component_key()) {
        return Err(invalid());
    }
    f(d).map_err(|e| {
        BindingError::Runtime(crate::error::runtime_error_text(
            e.code().value(),
            e.message(),
        ))
    })
}
fn with<R>(o: &ObjRef, f: impl FnOnce(&mut Design, Target) -> DesignResult<R>) -> BindingResult<R> {
    let h = downcast::<Handle>(o, "design handle")?;
    access(Some(h.0), |d| f(d, h.1))
}
/// Map a script geometry proxy to its slot in the current evaluated topology.
pub(super) fn simulation_pick(
    root: ComponentKey,
    o: &ObjRef,
) -> BindingResult<(usize, &'static str, usize)> {
    let (owner, kind, id) = brep::boundary::reference(o).unwrap_or((o, "body", 0));
    let h = downcast::<Handle>(owner, "BRepBody")?;
    let T::Body(b) = h.1 else {
        return Err(invalid());
    };
    if h.0 != root {
        return Err(invalid());
    }
    access(Some(root), |d| {
        let no_geometry = || cw_design::DesignError::bad_call("stale simulation geometry");
        let slot = d
            .solid_body_keys()
            .into_iter()
            .find_map(|(i, k)| (k == b).then_some(i))
            .ok_or_else(no_geometry)?;
        let solids = d.solid_bodies();
        let shape = solids.get(slot).ok_or_else(no_geometry)?;
        let ordinal = match kind {
            "face" => shape.faces().into_iter().position(|i| i.index() == id),
            "edge" => shape.edges().into_iter().position(|i| i.index() == id),
            "vertex" => shape.vertices().into_iter().position(|i| i.index() == id),
            _ => Some(0),
        }
        .ok_or_else(no_geometry)?;
        Ok((slot, kind, ordinal))
    })
}

pub(super) fn scene_objects(
    root: ComponentKey,
    items: &[(usize, &str, usize)],
) -> BindingResult<ApiValue> {
    access(Some(root), |d| {
        let keys = d.solid_body_keys();
        let models = d.solid_bodies();
        let mut resolved = Vec::new();
        let missing = || cw_design::DesignError::bad_call("unavailable simulation selection");
        for &(slot, kind, index) in items {
            let owner = value(d, T::Body(*keys.get(&slot).ok_or_else(missing)?));
            let b = models.get(slot).ok_or_else(missing)?;
            let id = match kind {
                "face" => b.faces().get(index).map(|v| v.index()),
                "edge" => b.edges().get(index).map(|v| v.index()),
                "vertex" => b.vertices().get(index).map(|v| v.index()),
                _ => {
                    resolved.push(owner);
                    continue;
                }
            }
            .ok_or_else(missing)?;
            let owner = owner.as_object().ok_or_else(missing)?;
            resolved.push(if kind == "vertex" {
                brep::boundary::vertex(owner, id)
            } else {
                brep::boundary::object(owner, kind == "face", id)
            });
        }
        Ok(ApiValue::List(resolved))
    })
}
pub(super) fn document_key(o: &ObjRef) -> BindingResult<ComponentKey> {
    let h = downcast::<Handle>(o, "Document")?;
    match h.1 {
        T::Document => Ok(h.0),
        _ => Err(invalid()),
    }
}
pub(super) fn active(document: bool) -> BindingResult<ApiValue> {
    if require_session()?.document.borrow().is_none() {
        return Ok(ApiValue::None);
    }
    access(None, |d| {
        let target = if document {
            T::Document
        } else if session().is_some_and(|s| s.machining_workspace.get()) {
            T::Manufacture(cam::Item::Product)
        } else {
            T::Design
        };
        Ok(value(d, target))
    })
}

fn list(d: &Design, t: Target) -> DesignResult<Vec<Target>> {
    Ok(match t {
        T::Sketch(sketch::Item::BossResult(key, index)) => d
            .boss_parts(key)?
            .get(index)
            .map(|s| T::Body(s.body))
            .into_iter()
            .collect(),
        T::Sketch(sketch::Item::Results(key)) => {
            d.feature_bodies(key)?.into_iter().map(T::Body).collect()
        }
        T::Components => d.all_components().into_iter().map(T::Component).collect(),
        T::Bodies(key) => d.component_bodies(key)?.into_iter().map(T::Body).collect(),
        T::Users => d
            .user_parameters()
            .into_iter()
            .map(|k| T::Parameter(k, true))
            .collect(),
        T::Parameters => d
            .all_parameters()
            .into_iter()
            .map(|k| d.is_user_parameter(k).map(|user| T::Parameter(k, user)))
            .collect::<DesignResult<_>>()?,
        _ => unreachable!(),
    })
}
fn name(d: &Design, t: Target) -> DesignResult<String> {
    match t {
        T::Component(k) => d.component_name(k),
        T::Body(k) => d.body_name(k),
        T::Entry(k) => d.entry_name(k),
        T::Parameter(k, _) => d.parameter_name(k),
        _ => unreachable!(),
    }
}
fn get_name(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(view) = o.downcast::<sheet::SheetView>() {
        return view.name();
    }
    with(o, |d, t| name(d, t).map(ApiValue::Str))
}
fn writable_name() -> MemberDef {
    prop_rw("name", "str", get_name, ParamType::Str, |o, v| {
        with(o, |d, t| {
            match t {
                T::Component(k) => d.set_component_name(k, v.as_str()),
                T::Entry(k) => d.set_entry_name(k, v.as_str()),
                T::Parameter(k, _) => d.set_parameter_name(k, v.as_str()),
                _ => unreachable!(),
            }?;
            Ok(())
        })
    })
}
fn collection(class_type: &'static str, item: &'static str) -> ClassDef {
    let mut c = class(
        class_type,
        Some(BASE),
        vec![
            prop("count", "int", |o| {
                with(o, |d, t| {
                    Ok(ApiValue::Int(if t == T::Timeline {
                        d.timeline_count()?
                    } else {
                        list(d, t)?.len()
                    } as i64))
                })
            }),
            method(
                "item",
                vec![Param::new("index", ParamType::Int)],
                item,
                |o, args| {
                    with(o, |d, t| {
                        let Some(index) = index_of(&args[0]) else {
                            return Ok(ApiValue::None);
                        };
                        let key = if t == T::Timeline {
                            d.timeline_item(index)?.map(T::Entry)
                        } else {
                            list(d, t)?.get(index).copied()
                        };
                        Ok(key.map_or(ApiValue::None, |k| value(d, k)))
                    })
                },
            ),
        ],
    );
    if class_type != T::Timeline.class() {
        c.members.push(method(
            "itemByName",
            vec![Param::new("name", ParamType::Str)],
            item,
            |o, args| {
                with(o, |d, t| {
                    for key in list(d, t)? {
                        if name(d, key)? == args[0].as_str() {
                            return Ok(value(d, key));
                        }
                    }
                    Ok(ApiValue::None)
                })
            },
        ));
    }
    c
}

pub(super) fn classes() -> Vec<ClassDef> {
    let mut timeline = collection(T::Timeline.class(), "cw.fusion.TimelineObject");
    timeline.members.extend([
        prop_rw(
            "markerPosition",
            "int",
            |o| with(o, |d, _| Ok(ApiValue::Int(d.marker_position()? as i64))),
            ParamType::Int,
            |o, v| with(o, |d, _| d.set_marker_position(v.as_int()).map(drop)),
        ),
        method("moveToBeginning", vec![], "bool", |o, _| {
            with(o, |d, _| d.move_to_beginning().map(ApiValue::Bool))
        }),
        method("moveToEnd", vec![], "bool", |o, _| {
            with(o, |d, _| d.move_to_end().map(ApiValue::Bool))
        }),
        method("moveToNextStep", vec![], "bool", |o, _| {
            with(o, |d, _| d.move_to_next_step().map(ApiValue::Bool))
        }),
        method("moveToPreviousStep", vec![], "bool", |o, _| {
            with(o, |d, _| d.move_to_previous_step().map(ApiValue::Bool))
        }),
    ]);
    let mut classes = vec![
        class(
            "cw::core::Product",
            Some(BASE),
            vec![
                prop("productType", "str", |o| {
                    with(o, |_, t| {
                        Ok(ApiValue::Str(
                            if matches!(t, T::Manufacture(_)) {
                                "CAMProductType"
                            } else {
                                "DesignProductType"
                            }
                            .into(),
                        ))
                    })
                }),
                prop("parentDocument", "cw.core.Document", |o| {
                    with(o, |d, _| Ok(value(d, T::Document)))
                }),
            ],
        ),
        class(
            T::Document.class(),
            Some(BASE),
            vec![
                prop("products", "cw.core.Products", |o| {
                    with(o, |d, _| Ok(value(d, T::Manufacture(cam::Item::Products))))
                }),
                prop("isModified", "bool", |o| {
                    let handle = downcast::<Handle>(o, "Document")?;
                    let slot = require_session()?.document;
                    let doc = slot.borrow().clone().ok_or_else(invalid)?;
                    let guard = doc.try_lock().map_err(|_| invalid())?;
                    if guard.design().root_component_key() != handle.0 {
                        return Err(invalid());
                    }
                    Ok(ApiValue::Bool(
                        guard.is_dirty()
                            || require_session()?.manufacturing.borrow().modified(&guard),
                    ))
                }),
            ],
        ),
        ClassDef {
            class_type: "cw::fusion::DesignTypes",
            base: None,
            kind: ClassKind::Enum(vec![("DirectDesignType", 0), ("ParametricDesignType", 1)]),
            members: vec![],
        },
        class(
            T::Design.class(),
            Some("cw::core::Product"),
            vec![
                prop_rw(
                    "designType",
                    "int",
                    |o| with(o, |d, _| Ok(int_value(d.design_type().api_value()))),
                    ParamType::Int,
                    |o, v| {
                        with(o, |d, _| {
                            d.set_design_type(match v.as_int() {
                                0 => DesignType::Direct,
                                1 => DesignType::Parametric,
                                _ => {
                                    return Err(cw_design::DesignError::bad_call(
                                        "invalid design type",
                                    ));
                                }
                            })
                            .map(drop)
                        })
                    },
                ),
                prop("rootComponent", "cw.fusion.Component", |o| {
                    with(o, |d, _| Ok(value(d, T::Component(d.root_component_key()))))
                }),
                prop("activeComponent", "cw.fusion.Component", |o| {
                    with(o, |d, _| Ok(value(d, T::Component(d.active_component()))))
                }),
                prop("allComponents", "cw.fusion.Components", |o| {
                    with(o, |d, _| Ok(value(d, T::Components)))
                }),
                prop("timeline", "cw.fusion.Timeline", |o| {
                    with(o, |d, _| Ok(value(d, T::Timeline)))
                }),
                prop("userParameters", "cw.fusion.UserParameters", |o| {
                    with(o, |d, _| Ok(value(d, T::Users)))
                }),
                prop("allParameters", "cw.fusion.ParameterList", |o| {
                    with(o, |d, _| Ok(value(d, T::Parameters)))
                }),
                method("computeAll", vec![], "bool", |o, _| {
                    with(o, |d, _| d.compute_all().map(ApiValue::Bool))
                }),
            ],
        ),
        timeline,
        class(
            "cw::fusion::TimelineObject",
            Some(BASE),
            vec![
                writable_name(),
                prop_rw(
                    "isSuppressed",
                    "bool",
                    |o| {
                        with(o, |d, t| {
                            let T::Entry(k) = t else { unreachable!() };
                            d.is_suppressed(k).map(ApiValue::Bool)
                        })
                    },
                    ParamType::Bool,
                    |o, v| {
                        with(o, |d, t| {
                            let T::Entry(k) = t else { unreachable!() };
                            d.set_entry_suppressed(k, v.as_bool()).map(drop)
                        })
                    },
                ),
            ],
        ),
        collection(T::Components.class(), "cw.fusion.Component"),
        class(
            "cw::fusion::Component",
            Some(BASE),
            vec![
                writable_name(),
                prop("parentDesign", "cw.fusion.Design", |o| {
                    with(o, |d, _| Ok(value(d, T::Design)))
                }),
                prop("bRepBodies", "cw.fusion.BRepBodies", |o| {
                    with(o, |d, t| {
                        let T::Component(k) = t else { unreachable!() };
                        Ok(value(d, T::Bodies(k)))
                    })
                }),
            ],
        ),
        collection("cw::fusion::BRepBodies", "cw.fusion.BRepBody"),
        class(
            "cw::fusion::BRepBody",
            Some(BASE),
            vec![
                prop("name", "str", get_name),
                prop("isVisible", "bool", |o| {
                    if let Some(view) = o.downcast::<sheet::SheetView>() {
                        return Ok(ApiValue::Bool(view.is_valid()));
                    }
                    with(o, |d, t| {
                        let T::Body(k) = t else { unreachable!() };
                        d.body_is_visible(k).map(ApiValue::Bool)
                    })
                }),
            ],
        ),
    ];
    sketch::install(&mut classes);
    brep::install(&mut classes);
    sheet::install(&mut classes);
    rules::install(&mut classes);
    plastic_rules::install(&mut classes);
    occurrences::install(&mut classes);
    attributes::install(&mut classes);
    cam::install(&mut classes);
    classes.extend(parameters());
    classes
}

#[derive(Debug)]
struct Input(ValueInput);
impl ApiObject for Input {
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn object_type(&self) -> String {
        "cw::core::ValueInput".into()
    }
}
fn parameters() -> Vec<ClassDef> {
    let mut users = collection(T::Users.class(), "cw.fusion.UserParameter");
    users.members.push(method(
        "add",
        vec![
            Param::new("name", ParamType::Str),
            Param::new("value", object("cw::core::ValueInput")),
            Param::new("units", ParamType::Str),
            Param::new("comment", ParamType::Str),
        ],
        "cw.fusion.UserParameter",
        |o, a| {
            let input = &downcast::<Input>(a[1].as_object().ok_or_else(invalid)?, "ValueInput")?.0;
            with(o, |d, _| {
                let k = d.add_user_parameter(a[0].as_str(), input, a[2].as_str(), a[3].as_str())?;
                Ok(value(d, T::Parameter(k, true)))
            })
        },
    ));
    vec![
        class(
            "cw::core::ValueInput",
            Some(BASE),
            vec![
                prop("realValue", "float", |o| {
                    let Input(ValueInput::Real(v)) = downcast::<Input>(o, "ValueInput")? else {
                        return Ok(ApiValue::None);
                    };
                    Ok(ApiValue::Float(*v))
                }),
                prop("stringValue", "str", |o| {
                    let Input(ValueInput::Expression(v)) = downcast::<Input>(o, "ValueInput")?
                    else {
                        return Ok(ApiValue::None);
                    };
                    Ok(ApiValue::Str(v.clone()))
                }),
                prop("booleanValue", "bool", |o| {
                    let Input(ValueInput::Boolean(v)) = downcast::<Input>(o, "ValueInput")? else {
                        return Ok(ApiValue::None);
                    };
                    Ok(ApiValue::Bool(*v))
                }),
                static_fn(
                    "createByReal",
                    vec![Param::new("value", ParamType::Float)],
                    "cw.core.ValueInput",
                    |a| {
                        Ok(ApiValue::Object(ObjRef::new(Input(ValueInput::Real(
                            a[0].as_float(),
                        )))))
                    },
                ),
                static_fn(
                    "createByString",
                    vec![Param::new("value", ParamType::Str)],
                    "cw.core.ValueInput",
                    |a| {
                        Ok(ApiValue::Object(ObjRef::new(Input(
                            ValueInput::expression(a[0].as_str()),
                        ))))
                    },
                ),
                static_fn(
                    "createByBoolean",
                    vec![Param::new("value", ParamType::Bool)],
                    "cw.core.ValueInput",
                    |a| {
                        Ok(ApiValue::Object(ObjRef::new(Input(ValueInput::Boolean(
                            a[0].as_bool(),
                        )))))
                    },
                ),
            ],
        ),
        users,
        collection(T::Parameters.class(), "cw.fusion.Parameter"),
        class(
            "cw::fusion::Parameter",
            Some(BASE),
            vec![
                writable_name(),
                prop("unit", "str", |o| {
                    param(o, |d, k| d.parameter_unit(k).map(ApiValue::Str))
                }),
                prop_rw(
                    "expression",
                    "str",
                    |o| param(o, |d, k| d.parameter_expression(k).map(ApiValue::Str)),
                    ParamType::Str,
                    |o, v| {
                        param(o, |d, k| {
                            d.set_parameter_expression(k, v.as_str()).map(drop)
                        })
                    },
                ),
                prop_rw(
                    "value",
                    "float",
                    |o| param(o, |d, k| d.parameter_value(k).map(ApiValue::Float)),
                    ParamType::Float,
                    |o, v| param(o, |d, k| d.set_parameter_value(k, v.as_float()).map(drop)),
                ),
                prop_rw(
                    "comment",
                    "str",
                    |o| param(o, |d, k| d.parameter_comment(k).map(ApiValue::Str)),
                    ParamType::Str,
                    |o, v| param(o, |d, k| d.set_parameter_comment(k, v.as_str()).map(drop)),
                ),
                prop_rw(
                    "isFavorite",
                    "bool",
                    |o| param(o, |d, k| d.parameter_is_favorite(k).map(ApiValue::Bool)),
                    ParamType::Bool,
                    |o, v| param(o, |d, k| d.set_parameter_favorite(k, v.as_bool()).map(drop)),
                ),
                method("deleteMe", vec![], "bool", |o, _| {
                    param(o, |d, k| d.delete_parameter(k).map(ApiValue::Bool))
                }),
            ],
        ),
        class(
            "cw::fusion::UserParameter",
            Some("cw::fusion::Parameter"),
            vec![],
        ),
        class(
            "cw::fusion::ModelParameter",
            Some("cw::fusion::Parameter"),
            vec![],
        ),
    ]
}
fn param<R>(
    o: &ObjRef,
    f: impl FnOnce(&mut Design, ParamKey) -> DesignResult<R>,
) -> BindingResult<R> {
    with(o, |d, t| {
        let T::Parameter(k, _) = t else {
            unreachable!()
        };
        f(d, k)
    })
}
