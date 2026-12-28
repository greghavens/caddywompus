//! Study-owned point masses and their detached setup inputs.
use super::*;
use crate::core_api::geometry::{Geometry, arg, wrap};
use cw_math::{Point3, Vector3};
use cw_simulation::{
    EntityRegistry, PointMass, PointMassInput, PointMassPositionTypes, PointMassTypes, PointMasses,
};
pub(super) const SET: &str = "cw::sim::PointMasses";
const MASS: &str = "cw::sim::PointMass";
const INPUT: &str = "cw::sim::PointMassInput";
pub(super) fn kind(auto: bool, draft: bool) -> &'static str {
    match (auto, draft) {
        (true, true) => "cw::sim::AutomaticPointMassInput",
        (false, true) => "cw::sim::ManualPointMassInput",
        (true, false) => "cw::sim::AutomaticPointMass",
        (false, false) => "cw::sim::ManualPointMass",
    }
}
fn automatic(ty: PointMassTypes) -> bool {
    ty == PointMassTypes::AutomaticPointMassType
}
pub(super) fn property() -> MemberDef {
    prop("pointMasses", "cw.sim.PointMasses", |o| {
        let h = handle(o)?;
        study(o, |t| {
            t.point_masses()
                .map_or(ApiValue::None, |_| value(h.0, Masses(t.id())))
        })
    })
}
fn set(t: &Study) -> SimResult<&PointMasses> {
    t.point_masses().ok_or_else(stale)
}
pub(super) fn item(t: &Study, i: usize) -> SimResult<&PointMass> {
    set(t)?
        .items()
        .get(i)
        .filter(|m| m.is_valid())
        .ok_or_else(stale)
}
fn slot(o: &ObjRef) -> BindingResult<usize> {
    match handle(o)?.1 {
        Mass(_, i, _) => Ok(i),
        _ => Err(invalid()),
    }
}
fn query<R>(o: &ObjRef, f: impl FnOnce(&PointMass) -> R) -> BindingResult<R> {
    let i = slot(o)?;
    study(o, |t| item(t, i).map(f))?.map_err(wrap_error)
}
fn change(
    o: &ObjRef,
    kind: Change,
    f: impl FnOnce(&mut PointMass, &EntityRegistry) -> SimResult<bool>,
) -> BindingResult<bool> {
    let i = slot(o)?;
    change_study(o, kind, |t, reg, _| {
        let m = t
            .point_masses_mut()
            .and_then(|set| set.items_mut().get_mut(i))
            .filter(|m| m.is_valid())
            .ok_or_else(stale)?;
        if !f(m, reg)? {
            return Err(SimError::new(
                ErrorCode::BadApiCall,
                "invalid point mass value",
            ));
        }
        Ok(true)
    })
}
struct Request(Handle, RefCell<PointMassInput>);
impl ApiObject for Request {
    fn object_type(&self) -> String {
        kind(automatic(self.1.borrow().point_mass_type()), true).into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        self.0.is_valid()
    }
}
fn request(o: &ObjRef) -> BindingResult<&Request> {
    downcast::<Request>(o, INPUT)
}
fn create<const AUTO: bool>(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let h = handle(o)?;
    let first = conditions::selection(o, &a[0])?;
    let attachments = if AUTO {
        conditions::selection(o, &a[1])?
    } else {
        Vec::new()
    };
    read(o, |s, n| {
        let study = s.study_by_id(n.study_id()).ok_or_else(stale)?;
        let masses = set(study)?;
        let spec = if AUTO {
            masses
                .create_automatic_point_mass_input(first, attachments)
                .map(|mut input| {
                    input.measure_with_materials(s.entities(), Some(study.material_assignments()));
                    input
                })
        } else {
            masses.create_manual_point_mass_input(first, a[1].as_float())
        };
        Ok(spec.map_or(ApiValue::None, |spec| {
            ApiValue::Object(ObjRef::new(Request(Handle(h.0, h.1), RefCell::new(spec))))
        }))
    })
}
fn add(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let h = handle(o)?;
    let r = request(a[0].as_object().ok_or_else(invalid)?)?;
    if r.0 != *h {
        return Err(invalid());
    }
    edit(o, |s, n| {
        s.edit_inputs(n.study_id(), |t, reg| {
            let i = set(t)?.items().len();
            let spec = r.1.borrow();
            t.add_point_mass(&spec, reg)?;
            Ok(value(
                h.0,
                Mass(t.id(), i, automatic(spec.point_mass_type())),
            ))
        })
    })
}
fn lookup(
    o: &ObjRef,
    by: impl FnOnce(&PointMasses) -> SimResult<Option<&PointMass>>,
) -> BindingResult<ApiValue> {
    let h = handle(o)?;
    study(o, |t| {
        let masses = set(t)?;
        let Some(m) = by(masses)? else {
            return Ok(ApiValue::None);
        };
        let slot = masses
            .items()
            .iter()
            .position(|x| std::ptr::eq(x, m))
            .ok_or_else(stale)?;
        Ok(value(
            h.0,
            Mass(t.id(), slot, automatic(m.point_mass_type())),
        ))
    })?
    .map_err(wrap_error)
}
fn collection_class() -> ClassDef {
    class(
        SET,
        Some(BASE),
        vec![
            prop("count", "int", |o| {
                study(o, |t| {
                    set(t).map(|m| ApiValue::Int(i64::try_from(m.count()).unwrap_or(i64::MAX)))
                })?
                .map_err(wrap_error)
            }),
            prop_rw(
                "isVisible",
                "bool",
                |o| {
                    study(o, |t| set(t).map(|m| ApiValue::Bool(m.is_visible())))?
                        .map_err(wrap_error)
                },
                ParamType::Bool,
                |o, v| {
                    change_study(o, Change::Presentation, |t, _, _| {
                        t.point_masses_mut()
                            .ok_or_else(stale)?
                            .set_visible(v.as_bool())
                            .map(|_| ())
                    })
                },
            ),
            method(
                "item",
                vec![Param::new("index", ParamType::Int)],
                "cw.sim.PointMass",
                |o, a| {
                    let i = index_of(&a[0]).ok_or_else(bad_index)?;
                    lookup(o, |m| m.item(i).map(Some))
                },
            ),
            method(
                "itemByName",
                vec![Param::new("name", ParamType::Str)],
                "cw.sim.PointMass",
                |o, a| lookup(o, |m| m.item_by_name(a[0].as_str())),
            ),
            method(
                "createAutomaticPointMassInput",
                vec![
                    Param::new("bodies", ParamType::Any),
                    Param::new("entities", ParamType::Any),
                ],
                "cw.sim.AutomaticPointMassInput",
                create::<true>,
            ),
            method(
                "createManualPointMassInput",
                vec![
                    Param::new("entities", ParamType::Any),
                    Param::new("mass", ParamType::Float),
                ],
                "cw.sim.ManualPointMassInput",
                create::<false>,
            ),
            method(
                "add",
                vec![Param::new("input", object(INPUT))],
                "cw.sim.PointMass",
                add,
            ),
        ],
    )
}

fn common() -> Vec<MemberDef> {
    vec![
        prop("type", "int", |o| {
            query(o, |m| int_value(m.point_mass_type().api_value()))
        }),
        prop_rw(
            "name",
            "str",
            |o| query(o, |m| m.name().map(|n| ApiValue::Str(n.into())))?.map_err(wrap_error),
            ParamType::Str,
            |o, v| change(o, Change::Presentation, |m, _| m.set_name(v.as_str())).map(|_| ()),
        ),
        prop_rw(
            "isVisible",
            "bool",
            |o| query(o, |m| ApiValue::Bool(m.is_visible())),
            ParamType::Bool,
            |o, v| change(o, Change::Presentation, |m, _| m.set_visible(v.as_bool())).map(|_| ()),
        ),
        prop_rw(
            "isSuppressed",
            "bool",
            |o| query(o, |m| ApiValue::Bool(m.is_suppressed())),
            ParamType::Bool,
            |o, v| change(o, Change::Inputs, |m, _| m.set_suppressed(v.as_bool())).map(|_| ()),
        ),
        prop("healthStatus", "int", |o| {
            let i = slot(o)?;
            read(o, |s, n| {
                let m = item(s.study_by_id(n.study_id()).ok_or_else(stale)?, i)?;
                Ok(int_value(m.health_status(s.entities()).api_value()))
            })
        }),
        method("deleteMe", vec![], "bool", |o, _| {
            change(o, Change::Inputs, |m, _| m.delete_me()).map(ApiValue::Bool)
        }),
        entities::<false, false>(),
        mass::<false>(),
    ]
}

fn owner<const DRAFT: bool>(o: &ObjRef) -> BindingResult<&Handle> {
    if DRAFT { Ok(&request(o)?.0) } else { handle(o) }
}
fn entities<const DRAFT: bool, const BODIES: bool>() -> MemberDef {
    prop_rw(
        if BODIES { "bodies" } else { "entities" },
        "list",
        |o| {
            let refs = if DRAFT {
                let r = request(o)?.1.borrow();
                if BODIES { r.bodies() } else { r.entities() }.to_vec()
            } else {
                query(o, |m| {
                    if BODIES { m.bodies() } else { m.attachments() }.to_vec()
                })?
            };
            conditions::objects(owner::<DRAFT>(o)?, &refs)
        },
        ParamType::Any,
        |o, v| {
            let h = owner::<DRAFT>(o)?;
            let refs = conditions::selected_by(h, &v)?;
            if DRAFT {
                let mut r = request(o)?.1.borrow_mut();
                if BODIES {
                    h.access(None, |s, n| {
                        let study = s.study_by_id(n.study_id()).ok_or_else(stale)?;
                        set(study)?.validate_sources(&refs, s.entities())?;
                        r.set_bodies(refs);
                        r.measure_with_materials(s.entities(), Some(study.material_assignments()));
                        Ok(())
                    })?;
                } else {
                    r.set_entities(refs)
                }
                Ok(())
            } else if BODIES {
                let i = slot(o)?;
                change_study(o, Change::Inputs, |study, reg, _| {
                    set(study)?.validate_sources(&refs, reg)?;
                    study
                        .point_masses_mut()
                        .and_then(|m| m.items_mut().get_mut(i))
                        .ok_or_else(stale)?
                        .set_bodies(refs)?;
                    Ok(())
                })
            } else {
                change(o, Change::Inputs, |m, _| m.set_entities(refs)).map(|_| ())
            }
        },
    )
}
fn mass<const DRAFT: bool>() -> MemberDef {
    prop_rw(
        "mass",
        "float",
        |o| {
            if DRAFT {
                let r = request(o)?;
                r.0.access(None, |s, n| {
                    let study = s.study_by_id(n.study_id()).ok_or_else(stale)?;
                    let mut input = r.1.borrow_mut();
                    input.measure_with_materials(s.entities(), Some(study.material_assignments()));
                    Ok(ApiValue::Float(input.mass()))
                })
            } else {
                query(o, PointMass::mass)?
                    .map(ApiValue::Float)
                    .map_err(wrap_error)
            }
        },
        ParamType::Float,
        |o, v| {
            if DRAFT {
                request(o)?.1.borrow_mut().set_mass(v.as_float());
                Ok(())
            } else {
                change(o, Change::Inputs, |m, _| m.set_mass(v.as_float())).map(|_| ())
            }
        },
    )
}
fn auto<const DRAFT: bool>() -> Vec<MemberDef> {
    let mut members = vec![
        entities::<DRAFT, true>(),
        prop_rw(
            "isMassOverridden",
            "bool",
            |o| {
                if DRAFT {
                    Ok(ApiValue::Bool(request(o)?.1.borrow().is_mass_overridden()))
                } else {
                    query(o, |m| ApiValue::Bool(m.is_mass_overridden()))
                }
            },
            ParamType::Bool,
            |o, v| {
                if DRAFT {
                    let r = request(o)?;
                    let mut spec = r.1.borrow_mut();
                    r.0.access(None, |s, n| {
                        let study = s.study_by_id(n.study_id()).ok_or_else(stale)?;
                        spec.set_is_mass_overridden(v.as_bool());
                        spec.measure_with_materials(
                            s.entities(),
                            Some(study.material_assignments()),
                        );
                        Ok(())
                    })
                } else {
                    change(o, Change::Inputs, |m, _| {
                        m.set_is_mass_overridden(v.as_bool())
                    })
                    .map(|_| ())
                }
            },
        ),
        prop_rw(
            "hideSourceBodies",
            "bool",
            |o| {
                if DRAFT {
                    Ok(ApiValue::Bool(request(o)?.1.borrow().hide_source_bodies()))
                } else {
                    query(o, |m| ApiValue::Bool(m.hide_source_bodies()))
                }
            },
            ParamType::Bool,
            |o, v| {
                if DRAFT {
                    request(o)?
                        .1
                        .borrow_mut()
                        .set_hide_source_bodies(v.as_bool());
                    Ok(())
                } else {
                    change(o, Change::Presentation, |m, _| {
                        m.set_hide_source_bodies(v.as_bool())
                    })
                    .map(|_| ())
                }
            },
        ),
    ];
    if DRAFT {
        members.extend([entities::<true, false>(), mass::<true>()])
    } else {
        members.push(prop("location", "cw.core.Point3D", |o| {
            query(o, PointMass::measured_location)?
                .map(|pos| wrap(Point3::ORIGIN + pos))
                .ok_or_else(invalid)
        }))
    }
    members
}
fn manual<const DRAFT: bool>() -> Vec<MemberDef> {
    let mut members = vec![
        prop_rw(
            "positionType",
            "int",
            |o| {
                if DRAFT {
                    Ok(int_value(
                        request(o)?.1.borrow().position_type().api_value(),
                    ))
                } else {
                    query(o, |m| int_value(m.position_type().api_value()))
                }
            },
            ParamType::Int,
            |o, v| {
                let ty = PointMassPositionTypes::from_api(to_i32(&v)).ok_or_else(invalid)?;
                if DRAFT {
                    request(o)?.1.borrow_mut().set_position_type(ty);
                    Ok(())
                } else {
                    change(o, Change::Inputs, |m, _| m.set_position_type(ty)).map(|_| ())
                }
            },
        ),
        prop_rw(
            "reference",
            "cw.core.Base",
            |o| {
                let r = if DRAFT {
                    request(o)?.1.borrow().reference()
                } else {
                    query(o, PointMass::reference)?
                };
                let Some(entity) = r else {
                    return Ok(ApiValue::None);
                };
                let objects = conditions::objects(owner::<DRAFT>(o)?, &[entity])?;
                match objects {
                    ApiValue::List(v) => v.into_iter().next().ok_or_else(invalid),
                    ApiValue::Vector(v) => v.items.into_iter().next().ok_or_else(invalid),
                    _ => Err(invalid()),
                }
            },
            ParamType::Any,
            |o, v| {
                let r = if matches!(v, ApiValue::None) {
                    None
                } else {
                    let refs = conditions::selected_by(owner::<DRAFT>(o)?, &v)?;
                    let [r] = refs[..] else { return Err(invalid()) };
                    Some(r)
                };
                if DRAFT {
                    request(o)?.1.borrow_mut().set_reference(r);
                    Ok(())
                } else {
                    change(o, Change::Inputs, |m, _| m.set_reference(r)).map(|_| ())
                }
            },
        ),
        prop_rw(
            "offset",
            "cw.core.Vector3D",
            |o| {
                if DRAFT {
                    Ok(wrap(request(o)?.1.borrow().offset()))
                } else {
                    query(o, |m| wrap(m.offset()))
                }
            },
            object(Vector3::CLASS),
            |o, v| {
                let offset = arg::<Vector3>(&v)?;
                if DRAFT {
                    request(o)?.1.borrow_mut().set_offset(offset);
                    Ok(())
                } else {
                    change(o, Change::Inputs, |m, _| m.set_offset(offset)).map(|_| ())
                }
            },
        ),
    ];
    if DRAFT {
        members.extend([entities::<true, false>(), mass::<true>()])
    }
    members
}
pub(super) fn classes() -> Vec<ClassDef> {
    vec![
        collection_class(),
        class(MASS, Some(BASE), common()),
        class(
            INPUT,
            Some(BASE),
            vec![prop("type", "int", |o| {
                Ok(int_value(
                    request(o)?.1.borrow().point_mass_type().api_value(),
                ))
            })],
        ),
        class(kind(true, true), Some(INPUT), auto::<true>()),
        class(kind(false, true), Some(INPUT), manual::<true>()),
        class(kind(true, false), Some(MASS), auto::<false>()),
        class(kind(false, false), Some(MASS), manual::<false>()),
    ]
}
