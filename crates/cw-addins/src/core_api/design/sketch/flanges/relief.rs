//! API view of an edge flange's local bend cut.
use super::*;
use cw_design::sheet_metal::{BendRelief, ReliefForm};

const RELIEF: &str = "cw::fusion::BendReliefOverride";
const FIELDS: [&str; 3] = ["BendWidth", "BendDepth", "BendRemnant"];

#[derive(Clone)]
pub(super) struct Settings<T = ValueInput> {
    active: bool,
    shape: ReliefForm,
    slots: [Option<T>; 3],
}
impl<T> Default for Settings<T> {
    fn default() -> Self {
        Self {
            active: false,
            shape: ReliefForm::Tear,
            slots: [None, None, None],
        }
    }
}
impl LocalRule for Settings {
    const TYPE: &'static str = RELIEF;
}
type Relief = View<Settings>;
impl Settings {
    pub(super) fn expressions(&self) -> Option<Settings<String>> {
        self.active.then(|| Settings {
            active: true,
            shape: self.shape,
            slots: self.slots.each_ref().map(|slot| slot.as_ref().map(text)),
        })
    }
}
impl Settings<String> {
    pub(super) fn parameters(&self) -> BendRelief<'_> {
        let [width, depth, remnant] = self.slots.each_ref().map(Option::as_deref);
        BendRelief {
            shape: self.shape,
            width,
            depth,
            remnant,
        }
    }
}
fn relief(o: &ObjRef) -> BindingResult<&Relief> {
    downcast::<Relief>(o, "bend relief override")
}
pub(super) fn property() -> MemberDef {
    prop("bendReliefOverride", "cw.fusion.BendReliefOverride", |o| {
        if let Some(input) = o.downcast::<Draft>() {
            Ok(wrapped(Relief::Draft(input.relief.clone())))
        } else {
            Ok(wrapped(Relief::Live(*live(o)?)))
        }
    })
}

fn form(n: &ApiValue) -> BindingResult<ReliefForm> {
    match to_i32(n) {
        0 => Ok(ReliefForm::Straight),
        1 => Ok(ReliefForm::Tear),
        2 => Ok(ReliefForm::Round),
        _ => Err(invalid()),
    }
}
fn shape(def: &Definition) -> BindingResult<Option<ReliefForm>> {
    def.read(|_, s| match s {
        Spec::DetailedFlange { placement, .. } => Ok(placement.relief),
        Spec::EdgeFlange { .. } => Ok(None),
        _ => Err(bad("expected a wall")),
    })
}
impl Relief {
    fn set(&self, state: Settings) -> BindingResult<()> {
        if state.active
            && state.shape != ReliefForm::Tear
            && state.slots.iter().any(Option::is_none)
        {
            return Err(error("set width, depth and remnant"));
        }
        match self {
            Self::Draft(input) => {
                input.replace(state);
                Ok(())
            }
            Self::Live(def) => access(Some(def.0), |d| {
                d.edit_gate(def.1)?;
                let values = state.expressions();
                d.set_flange_relief_override(def.1, values.as_ref().map(Settings::parameters))
            }),
        }
    }
    fn change_form(&self, form: ReliefForm) -> BindingResult<()> {
        match self {
            Self::Draft(input) => {
                input.borrow_mut().shape = form;
                Ok(())
            }
            Self::Live(def) => {
                if shape(def)?.is_none() {
                    return Ok(());
                }
                let slots = def.read(|d, _| {
                    let mut values = [None, None, None];
                    for p in d.entry_parameters(def.1) {
                        if let Some(name) = d.parameter_role(p)?
                            && let Some(i) = FIELDS.iter().position(|r| *r == name)
                        {
                            values[i] = Some(ValueInput::Expression(d.parameter_expression(p)?));
                        }
                    }
                    Ok(values)
                })?;
                self.set(Settings {
                    active: true,
                    shape: form,
                    slots,
                })
            }
        }
    }
    fn stored(&self, slot: usize) -> ApiValue {
        match self {
            Self::Draft(input) => input.borrow().slots[slot]
                .as_ref()
                .map_or(ApiValue::None, number),
            Self::Live(_) => ApiValue::None,
        }
    }
    fn put(&self, slot: usize, v: &ApiValue) -> BindingResult<()> {
        let Self::Draft(input) = self else {
            return Err(error("edit the relief model parameter"));
        };
        input.borrow_mut().slots[slot] = scalar_opt(v)?;
        Ok(())
    }
    fn model(&self, slot: usize) -> BindingResult<ApiValue> {
        if let Self::Live(def) = self
            && matches!(shape(def)?, Some(ReliefForm::Straight | ReliefForm::Round))
        {
            return model_parameter(def, FIELDS[slot]);
        }
        Ok(ApiValue::None)
    }
}
fn scalar_opt(v: &ApiValue) -> BindingResult<Option<ValueInput>> {
    if matches!(v, ApiValue::None) {
        Ok(None)
    } else {
        scalar(v).map(Some)
    }
}
pub(super) fn definition() -> ClassDef {
    let optional = |key| Param::optional(key, ParamType::Any, ApiValue::None);
    class(
        RELIEF,
        Some(BASE),
        vec![
            prop("isTemporary", "bool", |o| {
                Ok(ApiValue::Bool(matches!(relief(o)?, Relief::Draft(_))))
            }),
            prop("isOverridden", "bool", |o| {
                Ok(ApiValue::Bool(match relief(o)? {
                    Relief::Draft(v) => v.borrow().active,
                    Relief::Live(d) => shape(d)?.is_some(),
                }))
            }),
            enum_field(
                "shape",
                |o| {
                    let form = match relief(o)? {
                        Relief::Draft(v) => v.borrow().shape,
                        Relief::Live(d) => shape(d)?.unwrap_or(ReliefForm::Tear),
                    };
                    Ok(ApiValue::Int(match form {
                        ReliefForm::Straight => 0,
                        ReliefForm::Tear => 1,
                        ReliefForm::Round => 2,
                    }))
                },
                |o, v| relief(o)?.change_form(form(&v)?),
            ),
            prop_rw(
                "widthValue",
                NUMERIC,
                |o| Ok(relief(o)?.stored(0)),
                ParamType::Any,
                |o, v| relief(o)?.put(0, &v),
            ),
            prop_rw(
                "depthValue",
                NUMERIC,
                |o| Ok(relief(o)?.stored(1)),
                ParamType::Any,
                |o, v| relief(o)?.put(1, &v),
            ),
            prop_rw(
                "remnantValue",
                NUMERIC,
                |o| Ok(relief(o)?.stored(2)),
                ParamType::Any,
                |o, v| relief(o)?.put(2, &v),
            ),
            prop("width", DISTANCE, |o| relief(o)?.model(0)),
            prop("depth", DISTANCE, |o| relief(o)?.model(1)),
            prop("remnant", DISTANCE, |o| relief(o)?.model(2)),
            method(
                "setOverride",
                vec![
                    Param::new("shape", ParamType::Int),
                    optional("width"),
                    optional("depth"),
                    optional("remnant"),
                ],
                "bool",
                |o, a| {
                    relief(o)?.set(Settings {
                        active: true,
                        shape: form(&a[0])?,
                        slots: [scalar_opt(&a[1])?, scalar_opt(&a[2])?, scalar_opt(&a[3])?],
                    })?;
                    Ok(ApiValue::Bool(true))
                },
            ),
            method("clearOverride", vec![], "bool", |o, _| {
                relief(o)?.set(Settings::default())?;
                Ok(ApiValue::Bool(true))
            }),
        ],
    )
}
