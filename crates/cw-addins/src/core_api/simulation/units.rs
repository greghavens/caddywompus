//! Simulation preferences are detached and dimension conversions use product units.
use super::*;
use cw_simulation::{ForceUnits, SimDefaultUnits};

const DEFAULTS: &str = "cw::sim::SimDefaultUnits";
pub(super) const MANAGER: &str = "cw::sim::SimUnitsManager";
struct Units(RefCell<SimDefaultUnits>);
impl ApiObject for Units {
    fn object_type(&self) -> String {
        DEFAULTS.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
fn source(o: &ObjRef) -> BindingResult<&RefCell<SimDefaultUnits>> {
    Ok(&downcast::<Units>(o, DEFAULTS)?.0)
}
pub(super) fn product() -> Vec<MemberDef> {
    vec![
        prop("simulationUnitsManager", "cw.sim.SimUnitsManager", |o| {
            Ok(value(handle(o)?.0, UnitsManager))
        }),
        prop_rw(
            "simulationDefaultUnits",
            "cw.sim.SimDefaultUnits",
            |o| {
                read(o, |s, _| {
                    Ok(ApiValue::Object(ObjRef::new(Units(RefCell::new(
                        s.simulation_default_units()?,
                    )))))
                })
            },
            object(DEFAULTS),
            |o, v| {
                let src = source(v.as_object().ok_or_else(invalid)?)?.borrow();
                edit(o, |s, _| s.set_simulation_default_units(&src))
            },
        ),
    ]
}
fn params() -> Vec<Param> {
    vec![
        Param::new("expression", ParamType::Str),
        Param::optional("units", ParamType::Str, ApiValue::Str(String::new())),
    ]
}
fn optional(v: &ApiValue) -> Option<&str> {
    let name = v.as_str();
    (!name.is_empty()).then_some(name)
}
pub(super) fn classes() -> [ClassDef; 2] {
    [
        class(
            DEFAULTS,
            Some(BASE),
            vec![
                prop_rw(
                    "unitSystem",
                    "int",
                    |o| Ok(int_value(source(o)?.borrow().unit_system().api_value())),
                    ParamType::Int,
                    |o, v| {
                        source(o)?
                            .borrow_mut()
                            .set_unit_system(to_i32(&v))
                            .map_err(wrap_error)
                    },
                ),
                prop_rw(
                    "forceUnit",
                    "int",
                    |o| Ok(int_value(source(o)?.borrow().force_unit().api_value())),
                    ParamType::Int,
                    |o, v| {
                        let x = ForceUnits::from_api(to_i32(&v)).ok_or_else(invalid)?;
                        source(o)?
                            .borrow_mut()
                            .set_force_unit(x)
                            .map_err(wrap_error)
                    },
                ),
            ],
        ),
        class(
            MANAGER,
            Some(BASE),
            vec![
                prop("defaultLengthUnits", "str", |o| {
                    read(o, |s, _| {
                        Ok(ApiValue::Str(
                            s.simulation_units_manager()
                                .state()
                                .default_length_unit()
                                .to_owned(),
                        ))
                    })
                }),
                method(
                    "getForceUnitString",
                    vec![Param::new("units", ParamType::Int)],
                    "str",
                    |o, a| {
                        read(o, |s, _| {
                            s.simulation_units_manager()
                                .get_force_unit_string(to_i32(&a[0]))
                                .map(|v| ApiValue::Str(v.into()))
                        })
                    },
                ),
                method("evaluateExpression", params(), "float", |o, a| {
                    read(o, |s, _| {
                        s.simulation_units_manager()
                            .evaluate_expression(a[0].as_str(), optional(&a[1]))
                            .map(ApiValue::Float)
                    })
                }),
                method("isValidExpression", params(), "bool", |o, a| {
                    read(o, |s, _| {
                        Ok(ApiValue::Bool(
                            s.simulation_units_manager()
                                .is_valid_expression(a[0].as_str(), optional(&a[1])),
                        ))
                    })
                }),
                method("standardizeExpression", params(), "str", |o, a| {
                    read(o, |s, _| {
                        s.simulation_units_manager()
                            .standardize_expression(a[0].as_str(), optional(&a[1]))
                            .map(ApiValue::Str)
                    })
                }),
                method(
                    "convert",
                    vec![
                        Param::new("value", ParamType::Float),
                        Param::new("fromUnits", ParamType::Str),
                        Param::new("toUnits", ParamType::Str),
                    ],
                    "float",
                    |o, a| {
                        read(o, |s, _| {
                            s.simulation_units_manager()
                                .convert(a[0].as_float(), a[1].as_str(), a[2].as_str())
                                .map(ApiValue::Float)
                        })
                    },
                ),
            ],
        ),
    ]
}
