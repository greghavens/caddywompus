//! Detached tool edits are copied into an operation on assignment.
use super::*;
use cw_cam::{
    document::{cutter_parameters, preset_parameters},
    params::CamParameters,
    tool::{Tool, ToolLibrary, ToolPreset},
};
use std::{cell::Cell, rc::Rc};

const TOOL: &str = "cw::cam::Tool";
const PRESET: &str = "cw::cam::ToolPreset";
const PRESETS: &str = "cw::cam::ToolPresets";
const LIB: &str = "cw::cam::ToolLibrary";
const DOC: &str = "cw::cam::DocumentToolLibrary";

struct Cutter {
    tool: RefCell<Tool>,
    params: RefCell<CamParameters>,
    presets: RefCell<Vec<Rc<Setting>>>,
}
struct Setting {
    data: RefCell<ToolPreset>,
    params: RefCell<CamParameters>,
    live: Cell<bool>,
}
struct Preset(Rc<Setting>);
struct Presets(ObjRef);
struct Library(RefCell<ToolLibrary>);
struct Document(ObjRef);

macro_rules! cam_object {
    ($kind:ty, $name:ident) => {
        impl ApiObject for $kind {
            fn object_type(&self) -> String {
                $name.into()
            }
            fn as_any(&self) -> &dyn Any {
                self
            }
        }
    };
}
cam_object!(Cutter, TOOL);
cam_object!(Presets, PRESETS);
cam_object!(Library, LIB);
cam_object!(Document, DOC);

impl ApiObject for Preset {
    fn object_type(&self) -> String {
        PRESET.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        self.0.live.get()
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other
            .as_any()
            .downcast_ref::<Self>()
            .is_some_and(|p| Rc::ptr_eq(&p.0, &self.0))
    }
}

fn setting(data: &ToolPreset) -> Rc<Setting> {
    Rc::new(Setting {
        data: RefCell::new(data.clone()),
        params: RefCell::new(preset_parameters(data)),
        live: Cell::new(true),
    })
}

fn wrap(tool: Tool) -> ApiValue {
    let presets = tool.presets().iter().map(setting).collect();
    ApiValue::Object(ObjRef::new(Cutter {
        params: RefCell::new(cutter_parameters(&tool)),
        tool: RefCell::new(tool),
        presets: RefCell::new(presets),
    }))
}
fn cutter(o: &ObjRef) -> BindingResult<&Cutter> {
    downcast(o, TOOL)
}
fn preset(o: &ObjRef) -> BindingResult<&Setting> {
    let p = downcast::<Preset>(o, PRESET)?;
    if !p.0.live.get() {
        return Err(invalid());
    }
    Ok(&p.0)
}
fn wrap_preset(p: &Rc<Setting>) -> ApiValue {
    ApiValue::Object(ObjRef::new(Preset(p.clone())))
}

pub(super) fn parameters(o: &ObjRef) -> Option<&RefCell<CamParameters>> {
    if let Some(c) = o.downcast::<Cutter>() {
        return Some(&c.params);
    }
    o.downcast::<Preset>().map(|p| &p.0.params)
}
fn evaluated(p: &CamParameters, name: &str) -> BindingResult<f64> {
    p.float(name, &[])
        .filter(|v| v.is_finite() && *v >= 0.)
        .ok_or_else(|| {
            failure(CamError::bad_call(format!(
                "invalid tool parameter '{name}'"
            )))
        })
}
fn snapshot(o: &ObjRef) -> BindingResult<Tool> {
    let c = cutter(o)?;
    let mut t = c.tool.borrow().clone();
    let p = c.params.borrow();
    t.number = p.integer("tool_number", &[]).ok_or_else(invalid)?;
    t.description = p.text("tool_description", &[]).ok_or_else(invalid)?;
    t.vendor = p.text("tool_vendor", &[]).ok_or_else(invalid)?;
    let g = &mut t.geometry;
    g.cutter_diameter = evaluated(&p, "tool_diameter")?;
    g.corner_radius = evaluated(&p, "tool_cornerRadius")?;
    g.thread_pitch = evaluated(&p, "threadPitch")?;
    g.flute_length = evaluated(&p, "tool_fluteLength")?;
    g.shoulder_length = evaluated(&p, "tool_shoulderLength")?;
    g.overall_length = evaluated(&p, "tool_overallLength")?;
    g.shaft_diameter = evaluated(&p, "tool_shaftDiameter")?;
    for (index, setting) in c.presets.borrow().iter().enumerate() {
        let mut pr = setting.data.borrow().clone();
        let values = setting.params.borrow();
        pr.cutting_feed = evaluated(&values, "tool_feedCutting")?;
        pr.plunge_feed = evaluated(&values, "tool_feedPlunge")?;
        pr.spindle_speed = evaluated(&values, "tool_spindleSpeed")?;
        *t.preset_mut(index).map_err(failure)? = pr;
    }
    Ok(t)
}

fn list(o: &ObjRef) -> BindingResult<&Cutter> {
    cutter(&downcast::<Presets>(o, PRESETS)?.0)
}
fn presets() -> ClassDef {
    class(
        PRESETS,
        Some(BASE),
        vec![
            prop("count", "int", |o| {
                Ok(ApiValue::Int(list(o)?.presets.borrow().len() as i64))
            }),
            method(
                "item",
                vec![Param::new("index", ParamType::Int)],
                "cw.cam.ToolPreset",
                |o, a| {
                    let k = index_of(&a[0]).ok_or_else(invalid)?;
                    Ok(wrap_preset(
                        list(o)?.presets.borrow().get(k).ok_or_else(invalid)?,
                    ))
                },
            ),
            method(
                "itemsByName",
                vec![Param::new("name", ParamType::Str)],
                "cw.cam.ToolPreset[]",
                |o, a| {
                    let c = list(o)?;
                    let mut t = c.tool.borrow().clone();
                    let settings = c.presets.borrow();
                    for (i, p) in settings.iter().enumerate() {
                        t.preset_mut(i)
                            .map_err(failure)?
                            .name
                            .clone_from(&p.data.borrow().name);
                    }
                    Ok(ApiValue::List(
                        t.presets_by_name(a[0].as_str())
                            .into_iter()
                            .filter_map(|p| {
                                let idx = t.presets().iter().position(|v| std::ptr::eq(v, p))?;
                                Some(wrap_preset(&settings[idx]))
                            })
                            .collect(),
                    ))
                },
            ),
            method("add", vec![], "cw.cam.ToolPreset", |o, _| {
                let c = list(o)?;
                let mut t = snapshot(&downcast::<Presets>(o, PRESETS)?.0)?;
                let p = setting(t.add_preset());
                c.tool.replace(t);
                c.presets.borrow_mut().push(p.clone());
                Ok(wrap_preset(&p))
            }),
            method(
                "remove",
                vec![Param::new("index", ParamType::Int)],
                "bool",
                |o, a| {
                    let c = list(o)?;
                    let k = index_of(&a[0]).ok_or_else(invalid)?;
                    c.tool.borrow_mut().remove_preset(k).map_err(failure)?;
                    c.presets.borrow_mut().remove(k).live.set(false);
                    Ok(ApiValue::Bool(true))
                },
            ),
        ],
    )
}

fn assigned(o: &ObjRef, reference: bool) -> BindingResult<(Option<Tool>, Option<String>)> {
    if let Some(d) = o.downcast::<Draft<OperationInput>>() {
        let op = d.1.borrow();
        let t = if reference {
            op.reference_tool()
        } else {
            op.tool()
        };
        return Ok((t.cloned(), op.tool_preset_id().map(str::to_owned)));
    }
    on(o, |_, doc, _, t| {
        let op = doc.object(t.id().unwrap())?;
        Ok((
            if reference {
                op.reference_tool.clone()
            } else {
                op.tool.clone()
            },
            op.tool_preset_id.clone(),
        ))
    })
}
fn assign(o: &ObjRef, v: ApiValue, reference: bool) -> BindingResult<()> {
    let tool = snapshot(v.as_object().ok_or_else(invalid)?)?;
    if let Some(d) = o.downcast::<Draft<OperationInput>>() {
        let mut draft = d.1.borrow_mut();
        if reference {
            return draft.set_reference_tool(tool).map_err(failure);
        }
        draft.set_tool(tool);
        return Ok(());
    }
    on(o, |_, c, _, t| {
        if reference {
            c.set_reference_tool(t.id().unwrap(), tool)
        } else {
            c.set_tool(t.id().unwrap(), tool)
        }
    })
}
fn clear(o: &ObjRef, reference: bool) -> BindingResult<ApiValue> {
    if let Some(d) = o.downcast::<Draft<OperationInput>>() {
        let mut draft = d.1.borrow_mut();
        if reference {
            draft.clear_reference_tool();
        } else {
            draft.clear_tool();
        }
        return Ok(ApiValue::Bool(true));
    }
    on(o, |_, c, _, t| {
        if reference {
            c.clear_reference_tool(t.id().unwrap())
        } else {
            c.clear_tool(t.id().unwrap())
        }
        .map(ApiValue::Bool)
    })
}

pub(super) fn operations() -> Vec<MemberDef> {
    vec![
        prop_rw(
            "tool",
            "cw.cam.Tool",
            |o| Ok(assigned(o, false)?.0.map_or(ApiValue::None, wrap)),
            object_ty(TOOL),
            |o, v| assign(o, v, false),
        ),
        prop_rw(
            "referenceTool",
            "cw.cam.Tool",
            |o| Ok(assigned(o, true)?.0.map_or(ApiValue::None, wrap)),
            object_ty(TOOL),
            |o, v| assign(o, v, true),
        ),
        method("clearTool", vec![], "bool", |o, _| clear(o, false)),
        method("clearReferenceTool", vec![], "bool", |o, _| clear(o, true)),
        prop_rw(
            "toolPreset",
            "cw.cam.ToolPreset",
            |o| {
                let (tool, id) = assigned(o, false)?;
                Ok(tool
                    .zip(id)
                    .and_then(|(t, id)| t.preset_by_id(&id).map(|p| wrap_preset(&setting(p))))
                    .unwrap_or(ApiValue::None))
            },
            object_ty(PRESET),
            |o, v| {
                let p = preset(v.as_object().ok_or_else(invalid)?)?.data.borrow();
                if let Some(d) = o.downcast::<Draft<OperationInput>>() {
                    let mut operation = d.1.borrow_mut();
                    if p.id.is_empty()
                        || operation
                            .tool()
                            .and_then(|t| t.preset_by_id(&p.id))
                            .is_none()
                    {
                        return Err(failure(CamError::bad_call(
                            "preset is absent from the assigned tool",
                        )));
                    }
                    operation.set_tool_preset_id(&p.id);
                    return Ok(());
                }
                on(o, |_, c, _, t| c.set_tool_preset_id(t.id().unwrap(), &p.id))
            },
        ),
    ]
}

fn object_ty(class_type: &'static str) -> ParamType {
    ParamType::Object {
        class_type,
        nullable: false,
    }
}

fn library(o: &ObjRef) -> BindingResult<&Library> {
    downcast(o, LIB)
}
fn document(o: &ObjRef) -> BindingResult<&ObjRef> {
    Ok(&downcast::<Document>(o, DOC)?.0)
}
fn inspect<R>(o: &ObjRef, f: impl FnOnce(&ToolLibrary) -> CamResult<R>) -> BindingResult<R> {
    if let Some(l) = o.downcast::<Library>() {
        return f(&l.0.borrow()).map_err(failure);
    }
    on(document(o)?, |_, cam, _, _| f(&cam.tool_library))
}
fn edit<R>(o: &ObjRef, f: impl FnOnce(&mut ToolLibrary) -> CamResult<R>) -> BindingResult<R> {
    if let Some(l) = o.downcast::<Library>() {
        return f(&mut l.0.borrow_mut()).map_err(failure);
    }
    on(document(o)?, |_, cam, _, _| f(&mut cam.tool_library))
}
fn library_value(l: ToolLibrary) -> ApiValue {
    ApiValue::Object(ObjRef::new(Library(RefCell::new(l))))
}
fn value_tool(v: &ApiValue) -> BindingResult<Tool> {
    snapshot(v.as_object().ok_or_else(invalid)?)
}
fn tool_param() -> Param {
    Param::new("tool", object_ty(TOOL))
}
fn library_class() -> ClassDef {
    class(
        LIB,
        Some(BASE),
        vec![
            static_fn("createEmpty", vec![], "cw.cam.ToolLibrary", |_| {
                Ok(library_value(ToolLibrary::create_empty()))
            }),
            static_fn(
                "createFromJson",
                vec![Param::new("json", ParamType::Str)],
                "cw.cam.ToolLibrary",
                |a| {
                    ToolLibrary::from_json_text(a[0].as_str())
                        .map(library_value)
                        .map_err(failure)
                },
            ),
            method("toJson", vec![], "str", |o, _| {
                inspect(o, |l| Ok(ApiValue::Str(l.to_json_text())))
            }),
            prop("count", "int", |o| {
                inspect(o, |l| Ok(ApiValue::Int(l.count() as i64)))
            }),
            method(
                "item",
                vec![Param::new("index", ParamType::Int)],
                "cw.cam.Tool",
                |o, a| {
                    let i = index_of(&a[0]).ok_or_else(invalid)?;
                    inspect(o, |l| l.item(i).cloned().map(wrap))
                },
            ),
            method("add", vec![tool_param()], "bool", |o, a| {
                let t = value_tool(&a[0])?;
                edit(o, |l| Ok(ApiValue::Bool(l.add(t))))
            }),
            method(
                "remove",
                vec![Param::new("index", ParamType::Int)],
                "bool",
                |o, a| {
                    let Some(index) = index_of(&a[0]) else {
                        return Ok(ApiValue::Bool(false));
                    };
                    if o.downcast::<Document>().is_some() {
                        return on(document(o)?, |_, cam, _, _| {
                            let Ok(tool) = cam.tool_library.item(index) else {
                                return Ok(ApiValue::Bool(false));
                            };
                            if cam.all_operations(None).into_iter().any(|id| {
                                cam.object(id).is_ok_and(|op| {
                                    op.tool
                                        .iter()
                                        .chain(op.reference_tool.iter())
                                        .any(|t| t.guid == tool.guid)
                                })
                            }) {
                                return Err(CamError::bad_call("the tool is used by an operation"));
                            }
                            Ok(ApiValue::Bool(cam.tool_library.remove(index)))
                        });
                    }
                    Ok(ApiValue::Bool(library(o)?.0.borrow_mut().remove(index)))
                },
            ),
            method("updateTool", vec![tool_param()], "bool", |o, a| {
                let t = value_tool(&a[0])?;
                if o.downcast::<Document>().is_some() {
                    return update(o, t, true);
                }
                library(o)?.0.borrow_mut().update_tool(t).map_err(failure)?;
                Ok(ApiValue::Bool(true))
            }),
        ],
    )
}
fn update(o: &ObjRef, t: Tool, feeds: bool) -> BindingResult<ApiValue> {
    on(document(o)?, |_, cam, _, _| {
        cam.update_tool(t, feeds).map(|()| ApiValue::Bool(true))
    })
}
fn document_class() -> ClassDef {
    class(
        DOC,
        Some(LIB),
        vec![
            method(
                "update",
                vec![
                    tool_param(),
                    Param::new("updateFeedAndSpeed", ParamType::Bool),
                ],
                "bool",
                |o, a| update(o, value_tool(&a[0])?, a[1].as_bool()),
            ),
            method(
                "operationsByTool",
                vec![tool_param()],
                "cw.cam.Operation[]",
                |o, a| {
                    let t = value_tool(&a[0])?;
                    on(document(o)?, |d, cam, _, _| {
                        Ok(ApiValue::List(
                            cam.all_operations(None)
                                .into_iter()
                                .filter(|&id| {
                                    cam.object(id).is_ok_and(|op| {
                                        op.tool.as_ref().is_some_and(|v| v.guid == t.guid)
                                    })
                                })
                                .map(|id| item(d, I::Operation(id)))
                                .collect(),
                        ))
                    })
                },
            ),
            method(
                "toolsBySetupOrFolder",
                vec![Param::new("setupOrFolder", ParamType::Any)],
                "cw.cam.Tool[]",
                |o, a| {
                    let owner = a[0].as_object().ok_or_else(invalid)?;
                    on(document(o)?, |d, cam, _, _| {
                        let id = op_id(owner, d.root_component_key())?;
                        let mut tools = Vec::new();
                        for id in cam.all_operations(Some(id)) {
                            if let Some(t) = cam.object(id)?.tool.as_ref()
                                && !tools.iter().any(|v: &Tool| v.guid == t.guid)
                            {
                                tools.push(t.clone());
                            }
                        }
                        Ok(ApiValue::List(tools.into_iter().map(wrap).collect()))
                    })
                },
            ),
        ],
    )
}

pub(super) fn install(classes: &mut Vec<ClassDef>) {
    classes.extend([library_class(), document_class()]);
    for def in classes.iter_mut() {
        match def.class_type {
            OP_IN | OP => def.members.extend(operations()),
            CAM => def.members.push(prop(
                "documentToolLibrary",
                "cw.cam.DocumentToolLibrary",
                |o| Ok(ApiValue::Object(ObjRef::new(Document(o.clone())))),
            )),
            _ => {}
        }
    }

    classes.extend([
        class(
            TOOL,
            Some(BASE),
            vec![
                static_fn(
                    "createFromJson",
                    vec![Param::new("json", ParamType::Str)],
                    "cw.cam.Tool",
                    |a| {
                        Tool::from_json_text(a[0].as_str())
                            .map(wrap)
                            .map_err(failure)
                    },
                ),
                method("toJson", vec![], "str", |o, _| {
                    Ok(ApiValue::Str(snapshot(o)?.to_json().to_string()))
                }),
                prop("description", "str", |o| {
                    Ok(ApiValue::Str(snapshot(o)?.summary()))
                }),
                params::member(),
                prop("presets", "cw.cam.ToolPresets", |o| {
                    Ok(ApiValue::Object(ObjRef::new(Presets(o.clone()))))
                }),
            ],
        ),
        presets(),
        class(
            PRESET,
            Some(BASE),
            vec![
                params::member(),
                prop_rw(
                    "name",
                    "str",
                    |o| Ok(ApiValue::Str(preset(o)?.data.borrow().name.clone())),
                    ParamType::Str,
                    |o, v| {
                        preset(o)?.data.borrow_mut().name = v.as_str().into();
                        Ok(())
                    },
                ),
                prop_rw(
                    "id",
                    "str",
                    |o| Ok(ApiValue::Str(preset(o)?.data.borrow().id.clone())),
                    ParamType::Str,
                    |o, v| {
                        preset(o)?.data.borrow_mut().id = v.as_str().into();
                        Ok(())
                    },
                ),
            ],
        ),
    ]);
}
