//! Form editing is isolated from the finished design until finishEdit or updateBRep.
//! Handles resolve their control nets again after a timeline change.
use super::*;
use cw_tspline::{BodiesOwner, FormFeatureHandle, TsplineBodies, TsplineBody, TsplineError};

mod entities;
mod inputs;
mod manager;

pub(super) const FORM_LIST: &str = "cw::fusion::FormFeatures";
pub(super) const FORM: &str = "cw::fusion::FormFeature";
const BODIES: &str = "cw::fusion::TSplineBodies";
const BODY: &str = "cw::fusion::TSplineBody";

pub(in crate::core_api) struct PendingForm {
    owner: EntryKey,
    bodies: TsplineBodies,
}

fn convert(e: TsplineError) -> cw_design::DesignError {
    cw_design::DesignError::bad_call(e.message().to_owned())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Reference {
    design: ComponentKey,
    feature: Option<EntryKey>,
    body: usize,
}
impl Reference {
    fn get<R>(&self, work: impl FnOnce(&mut TsplineBody) -> DesignResult<R>) -> BindingResult<R> {
        self.collection(false, |all| {
            let target = all
                .bodies_mut()
                .get_mut(self.body)
                .ok_or_else(|| cw_design::DesignError::bad_call("deleted form body"))?;
            work(target)
        })
    }
    fn edit<R>(&self, work: impl FnOnce(&mut TsplineBody) -> DesignResult<R>) -> BindingResult<R> {
        self.collection(true, |all| {
            let target = all
                .bodies_mut()
                .get_mut(self.body)
                .ok_or_else(|| cw_design::DesignError::bad_call("deleted form body"))?;
            work(target)
        })
    }
    fn collection<R>(
        &self,
        editing: bool,
        work: impl FnOnce(&mut TsplineBodies) -> DesignResult<R>,
    ) -> BindingResult<R> {
        let session = require_session()?;
        access(None, |d| {
            let Some(feature) = self.feature else {
                let mut collection = d.component_forms(self.design)?;
                let value = work(&mut collection)?;
                if editing {
                    d.update_component_forms(self.design, &collection)?;
                }
                return Ok(value);
            };
            if self.design != d.root_component_key()
                || !matches!(
                    d.entry_kind(feature),
                    Some(EntryKind::Feature(cw_features::FeatureClass::Form))
                )
            {
                return Err(cw_design::DesignError::bad_call("the form is unavailable"));
            }
            if let Some(draft) = session
                .form
                .borrow_mut()
                .as_mut()
                .filter(|x| x.owner == feature)
            {
                return work(&mut draft.bodies);
            }
            if editing {
                return Err(cw_design::DesignError::bad_call(
                    "start editing the form first",
                ));
            }
            let mut stored = d.form_bodies(feature)?;
            work(&mut stored)
        })
    }
    fn object(self) -> ApiValue {
        ApiValue::Object(ObjRef::new(self))
    }
    fn valid(self) -> bool {
        self.get(|_| Ok(())).is_ok()
    }
}
impl ApiObject for Reference {
    fn object_type(&self) -> String {
        BODY.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>() == Some(self)
    }
    fn is_valid(&self) -> bool {
        self.valid()
    }
}
fn body(o: &ObjRef) -> BindingResult<Reference> {
    downcast::<Reference>(o, BODY).copied()
}

#[derive(Debug, PartialEq, Eq)]
struct Bodies(ComponentKey, Option<EntryKey>);
impl ApiObject for Bodies {
    fn object_type(&self) -> String {
        BODIES.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>() == Some(self)
    }
    fn is_valid(&self) -> bool {
        access(None, |d| {
            Ok(match self.1 {
                Some(k) => d.root_component_key() == self.0 && d.entry_kind(k).is_some(),
                None => d.component_id(self.0).is_ok(),
            })
        })
        .unwrap_or(false)
    }
}
fn direct(o: &ObjRef, wrap: impl FnOnce(ComponentKey) -> ObjRef) -> BindingResult<ApiValue> {
    with(o, |_, s| {
        let T::Component(c) = s else { unreachable!() };
        Ok(ApiValue::Object(wrap(c)))
    })
}
pub(super) fn component_bodies(o: &ObjRef) -> BindingResult<ApiValue> {
    direct(o, |c| ObjRef::new(Bodies(c, None)))
}
pub(super) fn component_manager(o: &ObjRef) -> BindingResult<ApiValue> {
    direct(o, manager::component)
}
fn reference(o: &ObjRef) -> BindingResult<Reference> {
    let Bodies(design, feature) = downcast::<Bodies>(o, BODIES)?;
    Ok(Reference {
        design: *design,
        feature: *feature,
        body: 0,
    })
}
fn add(o: &ObjRef, _: &[ApiValue]) -> BindingResult<ApiValue> {
    on(o, |d, s| {
        let Forms(c) = s else { unreachable!() };
        active(d, c)?;
        let empty = TsplineBodies::new(
            cw_tspline::Design::new(false),
            BodiesOwner::FormFeature(FormFeatureHandle::new(1)),
        );
        let k = d.add_form(&empty)?;
        Ok(item(d, Form(k)))
    })
}
fn start(o: &ObjRef, _: &[ApiValue]) -> BindingResult<ApiValue> {
    let pending = require_session()?.form;
    on(o, |d, s| {
        let Form(k) = s else { unreachable!() };
        let mut current = pending.borrow_mut();
        if current.is_some() {
            return Err(cw_design::DesignError::bad_call(
                "another form is being edited",
            ));
        }
        *current = Some(PendingForm {
            owner: k,
            bodies: d.form_bodies(k)?,
        });
        Ok(ApiValue::Bool(true))
    })
}
fn compute(o: &ObjRef, finish: bool) -> BindingResult<ApiValue> {
    let pending = require_session()?.form;
    on(o, |d, s| {
        let Form(k) = s else { unreachable!() };
        let mut state = pending.borrow_mut();
        let Some(edit) = state.as_ref().filter(|e| e.owner == k) else {
            return Err(cw_design::DesignError::bad_call(
                "this form is not being edited",
            ));
        };
        d.update_form(k, &edit.bodies)?;
        if finish {
            state.take();
        }
        Ok(ApiValue::Bool(true))
    })
}
fn find(
    o: &ObjRef,
    which: impl FnOnce(&[TsplineBody]) -> Option<usize>,
) -> BindingResult<ApiValue> {
    let r = reference(o)?;
    r.collection(false, |bodies| {
        Ok(which(bodies.bodies()).map_or(ApiValue::None, |body| Reference { body, ..r }.object()))
    })
}
fn set_result((ok, err): (bool, Option<TsplineError>)) -> DesignResult<()> {
    if let Some(e) = err {
        return Err(convert(e));
    }
    if ok {
        Ok(())
    } else {
        Err(cw_design::DesignError::bad_call(
            "the cage edit was rejected",
        ))
    }
}
fn add_body(
    o: &ObjRef,
    create: impl FnOnce(&mut TsplineBodies) -> Result<&TsplineBody, TsplineError>,
) -> BindingResult<ApiValue> {
    let r = reference(o)?;
    r.collection(true, |bodies| {
        create(bodies).map_err(convert)?;
        Ok(Reference {
            body: bodies.bodies().len() - 1,
            ..r
        }
        .object())
    })
}
fn collection() -> (Vec<MemberDef>, Vec<ClassDef>) {
    let mut entries = vec![
        prop("count", "int", |o| {
            reference(o)?.collection(false, |b| Ok(ApiValue::Int(b.bodies().len() as i64)))
        }),
        method(
            "item",
            vec![Param::new("index", ParamType::Int)],
            "cw.fusion.TSplineBody",
            |o, a| find(o, |b| index_of(&a[0]).filter(|&i| i < b.len())),
        ),
        method(
            "itemByName",
            vec![Param::new("name", ParamType::Str)],
            "cw.fusion.TSplineBody",
            |o, a| find(o, |b| b.iter().position(|v| v.name() == a[0].as_str())),
        ),
        method(
            "addByShapeInput",
            vec![Param::new("input", object("cw::fusion::TSplineShapeInput"))],
            "cw.fusion.TSplineBody",
            |o, a| {
                let prepared = inputs::input(a[0].as_object().ok_or_else(invalid)?)?.borrow();
                add_body(o, |b| b.add_by_shape_input(Some(&prepared)))
            },
        ),
        method(
            "addByTSMDescription",
            vec![Param::new("tsmDescription", ParamType::Str)],
            "cw.fusion.TSplineBody",
            |o, a| add_body(o, |b| b.add_by_tsm_description(Some(a[0].as_str()))),
        ),
    ];
    let classes = inputs::classes(&mut entries);

    (entries, classes)
}
pub(super) fn classes() -> Vec<ClassDef> {
    let mut features = collection_members("cw.fusion.FormFeature");
    features.push(method("add", vec![], "cw.fusion.FormFeature", add));
    let (members, mut classes) = collection();
    let mut attrs = vec![
        prop_rw(
            "name",
            "str",
            |o| body(o)?.get(|b| Ok(ApiValue::Str(b.name().into()))),
            ParamType::Str,
            |o, v| body(o)?.edit(|b| set_result(b.set_name(Some(v.as_str())))),
        ),
        prop("parentFormFeature", "cw.fusion.FormFeature", |o| {
            let key = body(o)?;
            let Some(feature) = key.feature else {
                return Ok(ApiValue::None);
            };
            access(Some(key.design), |d| Ok(item(d, Form(feature))))
        }),
        prop_rw(
            "displayMode",
            "int",
            |o| body(o)?.get(|b| Ok(ApiValue::Int(b.display_mode().raw().into()))),
            ParamType::Int,
            |o, v| {
                body(o)?.edit(|b| {
                    b.set_display_mode(cw_tspline::DisplayMode::from_raw(to_i32(&v)));
                    Ok(())
                })
            },
        ),
        prop_rw(
            "isLightBulbOn",
            "bool",
            |o| body(o)?.get(|b| Ok(ApiValue::Bool(b.is_light_bulb_on()))),
            ParamType::Bool,
            |o, v| {
                body(o)?.edit(|b| {
                    b.set_is_light_bulb_on(v.as_bool());
                    Ok(())
                })
            },
        ),
        prop("isVisible", "bool", |o| {
            body(o)?.get(|b| Ok(ApiValue::Bool(b.is_visible())))
        }),
        method("getTSMDescription", vec![], "str", |o, _| {
            body(o)?.get(|b| b.get_tsm_description().map(ApiValue::Str).map_err(convert))
        }),
        prop("bRepBody", "cw.fusion.BRepBody", |o| {
            let r = body(o)?;
            access(None, |d| {
                let keys = match r.feature {
                    Some(feature) if r.design == d.root_component_key() => {
                        d.feature_bodies(feature)?
                    }
                    Some(_) => return Err(cw_design::DesignError::bad_call("stale feature")),
                    None => d.component_form_keys(r.design)?,
                };
                Ok(keys
                    .get(r.body)
                    .map_or(ApiValue::None, |key| value(d, T::Body(*key))))
            })
        }),
    ];

    classes.extend(entities::classes());
    classes.extend(manager::classes());
    attrs.extend(entities::body_members());
    classes.extend([
        class(FORM_LIST, Some(BASE), features),
        class(
            FORM,
            Some(BASE),
            vec![
                entry_name(),
                manager::property(),
                method("startEdit", vec![], "bool", start),
                method("finishEdit", vec![], "bool", |o, _| compute(o, true)),
                method("updateBRep", vec![], "bool", |o, _| compute(o, false)),
                prop("tSplineBodies", "cw.fusion.TSplineBodies", |o| {
                    on(o, |d, s| {
                        let Form(k) = s else { unreachable!() };
                        Ok(ApiValue::Object(ObjRef::new(Bodies(
                            d.root_component_key(),
                            Some(k),
                        ))))
                    })
                }),
                prop("bodies", "cw.fusion.BRepBodies", |o| {
                    on(o, |d, s| {
                        let Form(k) = s else { unreachable!() };
                        Ok(item(d, Results(k)))
                    })
                }),
            ],
        ),
        class(BODIES, Some(BASE), members),
        class(BODY, Some(BASE), attrs),
    ]);
    classes
}
