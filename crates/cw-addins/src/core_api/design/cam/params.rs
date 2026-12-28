//! Script views share parameters with their input or document operation.
mod curves;
use super::*;
use cw_cam::params::{CamParameter, CamParameters, EditContext, ParameterKind, ParameterValue};

const LIST: &str = "cw::cam::CAMParameters";
const PARAM: &str = "cw::cam::CAMParameter";
const VALUE: &str = "cw::cam::ParameterValue";
const NUMBER: &str = "cw::cam::FloatParameterValue";
const WHOLE: &str = "cw::cam::IntegerParameterValue";
const SWITCH: &str = "cw::cam::BooleanParameterValue";
const TEXT: &str = "cw::cam::StringParameterValue";
const CHOICE: &str = "cw::cam::ChoiceParameterValue";

#[derive(Debug, Clone, PartialEq)]
struct View {
    owner: ObjRef,
    name: String,
    class: &'static str,
}

impl ApiObject for View {
    fn object_type(&self) -> String {
        self.class.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>() == Some(self)
    }
    fn is_valid(&self) -> bool {
        self.owner.object().is_valid()
    }
}

fn view(o: &ObjRef) -> BindingResult<&View> {
    downcast(o, "CAM parameter")
}
fn wrap(owner: &ObjRef, name: &str, class: &'static str) -> ApiValue {
    ApiValue::Object(ObjRef::new(View {
        owner: owner.clone(),
        name: name.into(),
        class,
    }))
}
pub(super) fn member() -> MemberDef {
    prop("parameters", "cw.cam.CAMParameters", |o| {
        Ok(wrap(o, "", LIST))
    })
}

fn read<R>(o: &ObjRef, f: impl FnOnce(&CamParameters, &str) -> CamResult<R>) -> BindingResult<R> {
    let v = view(o)?;
    if let Some(params) = tools::parameters(&v.owner) {
        return f(&params.borrow(), &v.name).map_err(failure);
    }
    if let Some(h) = v.owner.downcast::<Draft<OperationInput>>() {
        return f(&h.1.borrow().parameters, &v.name).map_err(failure);
    }
    if let Some(h) = v.owner.downcast::<Draft<NcProgramInput>>() {
        return f(&h.1.borrow().parameters, &v.name).map_err(failure);
    }
    if let Some(h) = v.owner.downcast::<Draft<SetupInput>>() {
        return f(&h.1.borrow().parameters, &v.name).map_err(failure);
    }
    on(&v.owner, |_, c, _, t| {
        f(
            &c.object(
                t.id()
                    .ok_or_else(|| CamError::bad_call("parameter owner"))?,
            )?
            .parameters,
            &v.name,
        )
    })
}

fn parameter<R>(o: &ObjRef, f: impl FnOnce(&CamParameter) -> R) -> BindingResult<R> {
    read(o, |p, name| {
        p.item_by_name(name)
            .map(f)
            .ok_or_else(|| CamError::bad_call("missing parameter"))
    })
}

enum Edit<'a> {
    Expression(&'a str),
    Value(ParameterValue),
}
impl Edit<'_> {
    fn apply(self, p: &mut CamParameters, n: &str) -> CamResult<()> {
        match self {
            Self::Expression(e) => p.set_expression(n, e, EditContext::default()),
            Self::Value(v) => p.set_value(n, v, EditContext::default()),
        }
    }
}
fn change(o: &ObjRef, edit: Edit<'_>) -> BindingResult<()> {
    let v = view(o)?;
    if !v.is_valid() {
        return Err(invalid());
    }
    if let Some(params) = tools::parameters(&v.owner) {
        return edit
            .apply(&mut params.borrow_mut(), &v.name)
            .map_err(failure);
    }
    if let Some(h) = v.owner.downcast::<Draft<OperationInput>>() {
        return edit
            .apply(&mut h.1.borrow_mut().parameters, &v.name)
            .map_err(failure);
    }
    if let Some(h) = v.owner.downcast::<Draft<NcProgramInput>>() {
        return edit
            .apply(&mut h.1.borrow_mut().parameters, &v.name)
            .map_err(failure);
    }
    if let Some(h) = v.owner.downcast::<Draft<SetupInput>>() {
        return edit
            .apply(&mut h.1.borrow_mut().parameters, &v.name)
            .map_err(failure);
    }
    on(&v.owner, |_, c, _, t| match edit {
        Edit::Expression(e) => c.set_parameter_expression(t.id().unwrap(), &v.name, e),
        Edit::Value(val) => c.set_parameter_value(t.id().unwrap(), &v.name, val),
    })
}

fn value_object(o: &ObjRef) -> BindingResult<ApiValue> {
    let class = parameter(o, |p| match p.kind() {
        ParameterKind::Float(_) => NUMBER,
        ParameterKind::Integer => WHOLE,
        ParameterKind::Boolean => SWITCH,
        ParameterKind::Choice(_) => CHOICE,
        ParameterKind::String => TEXT,
        ParameterKind::CadContours2d => curves::CLASS,
        _ => VALUE,
    })?;
    let v = view(o)?;
    Ok(wrap(&v.owner, &v.name, class))
}
fn current(o: &ObjRef) -> BindingResult<ParameterValue> {
    let v = view(o)?;
    if v.owner.downcast::<Handle>().is_some() {
        return on(&v.owner, |_, c, _, t| {
            c.parameter_value(t.id().unwrap(), &v.name)
        });
    }
    read(o, |p, name| p.evaluate(name, &[]))
}
fn get(o: &ObjRef) -> BindingResult<ApiValue> {
    Ok(match current(o)? {
        ParameterValue::Float { value, .. } => ApiValue::Float(value),
        ParameterValue::Boolean(b) => ApiValue::Bool(b),
        ParameterValue::Integer(v) => int_value(v),
        ParameterValue::String(s) | ParameterValue::Choice(s) => ApiValue::Str(s),
        ParameterValue::Geometry(_) => return Err(invalid()),
    })
}

fn set(o: &ObjRef, v: ApiValue) -> BindingResult<()> {
    let next = match current(o)? {
        ParameterValue::Float { value_type, .. } => ParameterValue::Float {
            value: v.as_float(),
            value_type,
        },
        ParameterValue::Boolean(_) => ParameterValue::Boolean(v.as_bool()),
        ParameterValue::Integer(_) => ParameterValue::Integer(
            i32::try_from(v.as_int())
                .map_err(|_| BindingError::Runtime("integer is out of range".into()))?,
        ),
        ParameterValue::String(_) => ParameterValue::String(v.as_str().to_string()),
        ParameterValue::Choice(_) => ParameterValue::Choice(v.as_str().to_string()),
        ParameterValue::Geometry(_) => return Err(invalid()),
    };
    change(o, Edit::Value(next))
}

pub(super) fn install(classes: &mut Vec<ClassDef>) {
    classes.extend([
        class(
            LIST,
            Some(BASE),
            vec![
                prop("count", "int", |o| {
                    read(o, |p, _| Ok(ApiValue::Int(p.count() as i64)))
                }),
                method(
                    "item",
                    vec![Param::new("index", ParamType::Int)],
                    "cw.cam.CAMParameter",
                    |o, a| {
                        let owner = &view(o)?.owner;
                        read(o, |p, _| {
                            Ok(index_of(&a[0])
                                .and_then(|k| p.item(k).ok())
                                .map_or(ApiValue::None, |par| wrap(owner, par.name(), PARAM)))
                        })
                    },
                ),
                method(
                    "itemByName",
                    vec![Param::new("name", ParamType::Str)],
                    "cw.cam.CAMParameter",
                    |o, a| {
                        let owner = &view(o)?.owner;
                        read(o, |p, _| {
                            Ok(p.item_by_name(a[0].as_str())
                                .map_or(ApiValue::None, |par| wrap(owner, par.name(), PARAM)))
                        })
                    },
                ),
            ],
        ),
        class(
            PARAM,
            Some(BASE),
            vec![
                prop("name", "str", |o| {
                    parameter(o, |p| ApiValue::Str(p.name().into()))
                }),
                prop("title", "str", |o| {
                    parameter(o, |p| ApiValue::Str(p.title().into()))
                }),
                prop("value", "cw.cam.ParameterValue", value_object),
                prop("isEditable", "bool", |o| {
                    parameter(o, |p| ApiValue::Bool(p.is_editable()))
                }),
                prop("isEnabled", "bool", |o| {
                    parameter(o, |p| ApiValue::Bool(p.is_enabled))
                }),
                prop("isVisible", "bool", |o| {
                    parameter(o, |p| ApiValue::Bool(p.is_visible()))
                }),
                prop("error", "str", |o| {
                    parameter(o, |p| ApiValue::Str(p.error.clone()))
                }),
                prop("warning", "str", |o| {
                    parameter(o, |p| ApiValue::Str(p.warning.clone()))
                }),
                prop_rw(
                    "expression",
                    "str",
                    |o| parameter(o, |p| ApiValue::Str(p.expression().into())),
                    ParamType::Str,
                    |o, a| change(o, Edit::Expression(a.as_str())),
                ),
            ],
        ),
        class(VALUE, Some(BASE), vec![]),
        class(
            NUMBER,
            Some(VALUE),
            vec![
                prop_rw("value", "float", get, ParamType::Float, set),
                prop("valueType", "int", |o| match current(o)? {
                    ParameterValue::Float { value_type, .. } => Ok(int_value(value_type.value())),
                    _ => Err(invalid()),
                }),
            ],
        ),
        class(
            WHOLE,
            Some(VALUE),
            vec![prop_rw("value", "int", get, ParamType::Int, set)],
        ),
        class(
            SWITCH,
            Some(VALUE),
            vec![prop_rw("value", "bool", get, ParamType::Bool, set)],
        ),
        class(
            TEXT,
            Some(VALUE),
            vec![prop_rw("value", "str", get, ParamType::Str, set)],
        ),
        class(
            CHOICE,
            Some(VALUE),
            vec![prop_rw("value", "str", get, ParamType::Str, set)],
        ),
    ]);
    curves::install(classes);
}
