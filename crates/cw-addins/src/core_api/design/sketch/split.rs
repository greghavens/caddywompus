use super::*;
use cw_design::types::BodyKey;
use std::cell::Cell;

pub(super) const LIST: &str = "cw::fusion::SplitBodyFeatures";
pub(super) const FEATURE: &str = "cw::fusion::SplitBodyFeature";
const INPUT: &str = "cw::fusion::SplitBodyFeatureInput";

struct Request {
    component: ComponentKey,
    selection: RefCell<ObjRef>,
    tool: RefCell<ApiValue>,
    extend: Cell<bool>,
}

impl ApiObject for Request {
    fn object_type(&self) -> String {
        INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        let Ok(keys) = selection(&self.selection.borrow()) else {
            return false;
        };
        planes::key(&self.tool.borrow()).is_ok()
            && access(None, |d| combine::resolve(d, self.component, &keys)).is_ok()
    }
}
fn request(o: &ObjRef) -> BindingResult<&Request> {
    downcast(o, INPUT)
}

fn selection(o: &ObjRef) -> BindingResult<Vec<BodyKey>> {
    let Some(list) = o.downcast::<ObjectCollectionObject>() else {
        return Ok(vec![combine::body(o)?]);
    };
    let items = list.items();
    if items.is_empty() {
        return Err(BindingError::Runtime("select one or more bodies".into()));
    }
    items.iter().map(combine::body).collect()
}
fn create(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let selected = a[0].as_object().ok_or_else(invalid)?;
    let keys = selection(selected)?;
    planes::key(&a[1])?;
    on(o, |d, s| {
        let Splits(c) = s else { unreachable!() };
        combine::resolve(d, c, &keys)?;
        Ok(ApiValue::Object(ObjRef::new(Request {
            component: c,
            selection: RefCell::new(selected.clone()),
            tool: RefCell::new(a[1].clone()),
            extend: Cell::new(a[2].as_bool()),
        })))
    })
}

fn add(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let r = request(a[0].as_object().ok_or_else(invalid)?)?;
    let keys = selection(&r.selection.borrow())?;
    let tool = planes::key(&r.tool.borrow())?;
    on(o, |d, s| {
        let Splits(c) = s else { unreachable!() };
        active(d, c)?;
        if c != r.component {
            return Err(cw_design::DesignError::bad_call("foreign split input"));
        }
        let bodies = combine::resolve(d, c, &keys)?;
        let key = d.split_with_plane(&bodies, &tool, r.extend.get())?;
        Ok(item(d, Split(key)))
    })
}

fn inputs(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(ApiValue::Object(r.selection.borrow().clone()));
    }
    on(o, |d, s| {
        let Split(k) = s else { unreachable!() };
        let items = d
            .feature_input_bodies(k)?
            .into_iter()
            .map(|key| ObjRef::new(Handle(d.root_component_key(), T::Body(key))))
            .collect();
        Ok(ApiValue::Object(ObjRef::new(
            ObjectCollectionObject::read_only(items),
        )))
    })
}
fn tool(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(r.tool.borrow().clone());
    }
    on(o, |d, s| {
        let Split(k) = s else { unreachable!() };
        let (key, _) = d.split_plane(k)?;
        Ok(if let Some(which) = key.origin_item() {
            item(d, Plane(d.construction_component(&key)?, which))
        } else {
            planes::plane(d, key)
        })
    })
}
fn extended(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(ApiValue::Bool(r.extend.get()));
    }
    on(o, |d, s| {
        let Split(k) = s else { unreachable!() };
        Ok(ApiValue::Bool(d.split_plane(k)?.1))
    })
}
pub(super) fn classes() -> Vec<ClassDef> {
    let mut members = collection_members("cw.fusion.SplitBodyFeature");
    members.extend([
        method(
            "createInput",
            vec![
                Param::new("splitBodies", object(BASE)),
                Param::new("splittingTool", object(BASE)),
                Param::new("isSplittingToolExtended", ParamType::Bool),
            ],
            "cw.fusion.SplitBodyFeatureInput",
            create,
        ),
        method(
            "add",
            vec![Param::new("input", object(INPUT))],
            "cw.fusion.SplitBodyFeature",
            add,
        ),
    ]);
    vec![
        class(LIST, Some(BASE), members),
        class(
            INPUT,
            Some(BASE),
            vec![
                prop_rw(
                    "splitBodies",
                    "cw.core.Base",
                    inputs,
                    object(BASE),
                    |o, v| {
                        let body = v.as_object().ok_or_else(invalid)?;
                        let keys = selection(body)?;
                        let r = request(o)?;
                        access(None, |d| combine::resolve(d, r.component, &keys))?;
                        r.selection.replace(body.clone());
                        Ok(())
                    },
                ),
                prop_rw(
                    "splittingTool",
                    "cw.core.Base",
                    tool,
                    object(BASE),
                    |o, v| {
                        planes::key(&v)?;
                        request(o)?.tool.replace(v);
                        Ok(())
                    },
                ),
                prop_rw(
                    "isSplittingToolExtended",
                    "bool",
                    extended,
                    ParamType::Bool,
                    |o, v| {
                        request(o)?.extend.set(v.as_bool());
                        Ok(())
                    },
                ),
            ],
        ),
        class(
            FEATURE,
            Some(BASE),
            vec![
                entry_name(),
                prop("splitBodies", "cw.core.ObjectCollection", inputs),
                prop("splittingTool", "cw.core.Base", tool),
                prop("isSplittingToolExtended", "bool", extended),
                prop("bodies", "cw.fusion.BRepBodies", |o| {
                    on(o, |d, s| {
                        let Split(k) = s else { unreachable!() };
                        Ok(item(d, Results(k)))
                    })
                }),
            ],
        ),
    ]
}
