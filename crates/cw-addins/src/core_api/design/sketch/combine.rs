//! Boolean feature inputs keep native selections. Resolve them against the
//! live timeline each time the request is submitted.
use super::*;
use cw_design::{geometry::FeatureGeometry, types::BodyKey};
use std::cell::Cell;

pub(super) const COMBINES: &str = "cw::fusion::CombineFeatures";
pub(super) const COMBINE: &str = "cw::fusion::CombineFeature";
const INPUT: &str = "cw::fusion::CombineFeatureInput";
const BODY: &str = "cw::fusion::BRepBody";

struct Request {
    component: ComponentKey,
    target: Cell<BodyKey>,
    tools: RefCell<ObjRef>,
    operation: Cell<BodyOperation>,
    keep: Cell<bool>,
}

impl ApiObject for Request {
    fn object_type(&self) -> String {
        INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        let Ok(keys) = operands(self.target.get(), &self.tools.borrow()) else {
            return false;
        };
        access(None, |d| resolve(d, self.component, &keys)).is_ok()
    }
}
fn request(o: &ObjRef) -> BindingResult<&Request> {
    downcast(o, INPUT)
}

pub(super) fn body(o: &ObjRef) -> BindingResult<BodyKey> {
    let h = downcast::<Handle>(o, BODY)?;
    let T::Body(b) = h.1 else {
        return Err(invalid());
    };
    access(Some(h.0), |d| d.body_name(b).map(|_| b))
}
pub(super) fn resolve(d: &Design, c: ComponentKey, keys: &[BodyKey]) -> DesignResult<Vec<usize>> {
    let indexes = d
        .solid_body_keys()
        .into_iter()
        .map(|(i, k)| (k, i))
        .collect::<std::collections::BTreeMap<_, _>>();
    let components = d.solid_body_components();
    let mut seen = std::collections::BTreeSet::new();
    keys.iter()
        .map(|k| {
            let &i = indexes
                .get(k)
                .ok_or_else(|| cw_design::DesignError::bad_call("a body cannot be resolved"))?;
            if components.get(i) != Some(&c) || !seen.insert(*k) {
                return Err(cw_design::DesignError::bad_call(
                    "select distinct bodies of this component",
                ));
            }
            Ok(i)
        })
        .collect()
}

fn boolean(v: &ApiValue) -> BindingResult<BodyOperation> {
    if !(0..=2).contains(&to_i32(v)) {
        return Err(BindingError::Runtime(
            "expected Join, Cut or Intersect".into(),
        ));
    }
    body_operation(v)
}
fn operands(target: BodyKey, tools: &ObjRef) -> BindingResult<Vec<BodyKey>> {
    let elements = downcast::<ObjectCollectionObject>(tools, "tool bodies")?.items();
    if elements.is_empty() {
        return Err(BindingError::Runtime(
            "select at least one tool body".into(),
        ));
    }
    std::iter::once(Ok(target))
        .chain(elements.iter().map(body))
        .collect()
}

fn create(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let target = body(a[0].as_object().ok_or_else(invalid)?)?;
    let tools = a[1].as_object().ok_or_else(invalid)?.clone();
    let keys = operands(target, &tools)?;
    on(o, |d, s| {
        let Combines(c) = s else { unreachable!() };
        resolve(d, c, &keys)?;
        Ok(ApiValue::Object(ObjRef::new(Request {
            component: c,
            target: Cell::new(target),
            tools: RefCell::new(tools),
            operation: Cell::new(BodyOperation::Join),
            keep: Cell::new(false),
        })))
    })
}

fn add(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let r = request(a[0].as_object().ok_or_else(invalid)?)?;
    let keys = operands(r.target.get(), &r.tools.borrow())?;
    on(o, |d, s| {
        let Combines(c) = s else { unreachable!() };
        active(d, c)?;
        if c != r.component {
            return Err(cw_design::DesignError::bad_call("foreign combine input"));
        }
        let all = resolve(d, c, &keys)?;
        let key = d.add_combine(
            all[0],
            &all[1..],
            r.operation.get().api_value(),
            r.keep.get(),
        )?;
        Ok(item(d, Combine(key)))
    })
}
fn options(d: &Design, k: EntryKey) -> DesignResult<(BodyOperation, bool)> {
    let Some(FeatureGeometry::Combine {
        operation,
        keep_tools,
        ..
    }) = d.feature_geometry(k)?
    else {
        return Err(cw_design::DesignError::bad_call(
            "missing combine definition",
        ));
    };
    Ok((operation, keep_tools))
}

fn operation() -> MemberDef {
    prop_rw(
        "operation",
        "int",
        |o| {
            let kind = if let Some(r) = o.downcast::<Request>() {
                r.operation.get()
            } else {
                on(o, |d, s| {
                    let Combine(k) = s else { unreachable!() };
                    Ok(options(d, k)?.0)
                })?
            };
            Ok(ApiValue::Int(kind.api_value().into()))
        },
        ParamType::Int,
        |o, v| {
            let op = boolean(&v)?;
            if let Some(r) = o.downcast::<Request>() {
                r.operation.set(op);
                return Ok(());
            }
            on(o, |d, s| {
                let Combine(k) = s else { unreachable!() };
                let (_, keep) = options(d, k)?;
                d.edit_combine(k, op, keep).map(drop)
            })
        },
    )
}
fn retention() -> MemberDef {
    prop_rw(
        "isKeepToolBodies",
        "bool",
        |o| {
            if let Some(r) = o.downcast::<Request>() {
                return Ok(ApiValue::Bool(r.keep.get()));
            }
            on(o, |d, s| {
                let Combine(k) = s else { unreachable!() };
                Ok(ApiValue::Bool(options(d, k)?.1))
            })
        },
        ParamType::Bool,
        |o, v| {
            if let Some(r) = o.downcast::<Request>() {
                r.keep.set(v.as_bool());
                return Ok(());
            }
            on(o, |d, s| {
                let Combine(k) = s else { unreachable!() };
                let (kind, _) = options(d, k)?;
                d.edit_combine(k, kind, v.as_bool()).map(drop)
            })
        },
    )
}

fn target(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return access(None, |d| {
            d.component_name(r.component)?;
            Ok(value(d, T::Body(r.target.get())))
        });
    }
    on(o, |d, s| {
        let Combine(k) = s else { unreachable!() };
        Ok(value(d, T::Body(d.feature_input_bodies(k)?[0])))
    })
}
fn tool_bodies(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(ApiValue::Object(r.tools.borrow().clone()));
    }
    on(o, |d, s| {
        let Combine(k) = s else { unreachable!() };
        let keys = d.feature_input_bodies(k)?;
        let items = keys[1..]
            .iter()
            .map(|b| ObjRef::new(Handle(d.root_component_key(), T::Body(*b))))
            .collect();
        Ok(ApiValue::Object(ObjRef::new(
            ObjectCollectionObject::read_only(items),
        )))
    })
}

pub(super) fn classes() -> Vec<ClassDef> {
    let mut list = collection_members("cw.fusion.CombineFeature");
    list.extend([
        method(
            "createInput",
            vec![
                Param::new("targetBody", object(BODY)),
                Param::new("toolBodies", object(OBJECT_COLLECTION)),
            ],
            "cw.fusion.CombineFeatureInput",
            create,
        ),
        method(
            "add",
            vec![Param::new("input", object(INPUT))],
            "cw.fusion.CombineFeature",
            add,
        ),
    ]);
    vec![
        class(COMBINES, Some(BASE), list),
        class(
            INPUT,
            Some(BASE),
            vec![
                prop_rw(
                    "targetBody",
                    "cw.fusion.BRepBody",
                    target,
                    object(BODY),
                    |o, v| {
                        let r = request(o)?;
                        let next = body(v.as_object().ok_or_else(invalid)?)?;
                        let tools = operands(next, &r.tools.borrow())?;
                        access(None, |d| resolve(d, r.component, &tools))?;
                        r.target.set(next);
                        Ok(())
                    },
                ),
                prop_rw(
                    "toolBodies",
                    "cw.core.ObjectCollection",
                    tool_bodies,
                    object(OBJECT_COLLECTION),
                    |o, v| {
                        let r = request(o)?;
                        let next = v.as_object().ok_or_else(invalid)?;
                        let inputs = operands(r.target.get(), next)?;
                        access(None, |d| resolve(d, r.component, &inputs))?;
                        r.tools.replace(next.clone());
                        Ok(())
                    },
                ),
                operation(),
                retention(),
            ],
        ),
        class(
            COMBINE,
            Some(BASE),
            vec![
                entry_name(),
                operation(),
                retention(),
                prop("targetBody", "cw.fusion.BRepBody", target),
                prop("toolBodies", "cw.core.ObjectCollection", tool_bodies),
                prop("bodies", "cw.fusion.BRepBodies", |o| {
                    on(o, |d, s| {
                        let Combine(k) = s else { unreachable!() };
                        Ok(item(d, Results(k)))
                    })
                }),
            ],
        ),
    ]
}
