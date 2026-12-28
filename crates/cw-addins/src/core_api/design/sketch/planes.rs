//! Offset construction planes used for placing sketches.
use super::*;
use cw_design::construction::{
    ConstructionEntity, ConstructionKey, ConstructionKind, input::ConstructionPlaneInput,
};

const INPUT: &str = "cw::fusion::ConstructionPlaneInput";

struct OffsetInput(ComponentKey, ComponentKey, RefCell<ConstructionPlaneInput>);
struct CreatedPlane(ComponentKey, ConstructionKey);
impl ApiObject for OffsetInput {
    fn object_type(&self) -> String {
        INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.0), |d| Ok(d.component_name(self.1).is_ok())).unwrap_or(false)
    }
}
impl ApiObject for CreatedPlane {
    fn object_type(&self) -> String {
        PLANE.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.0), |d| Ok(d.construction_is_valid(&self.1))).unwrap_or(false)
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other
            .as_any()
            .downcast_ref::<Self>()
            .is_some_and(|p| p.1 == self.1)
    }
}

pub(super) fn key(arg: &ApiValue) -> BindingResult<ConstructionKey> {
    let o = arg.as_object().ok_or_else(invalid)?;
    if let Some(p) = o.downcast::<CreatedPlane>() {
        return access(Some(p.0), |d| {
            d.construction_plane_geometry(&p.1)?;
            Ok(p.1.clone())
        });
    }
    let Plane(component, which) = input(arg)? else {
        return Err(invalid());
    };
    access(None, |d| d.origin_construction(component, which))
}

pub(super) fn plane(d: &Design, k: ConstructionKey) -> ApiValue {
    ApiValue::Object(ObjRef::new(CreatedPlane(d.root_component_key(), k)))
}

pub(super) fn classes() -> Vec<ClassDef> {
    vec![
        class(
            "cw::fusion::ConstructionPlanes",
            Some(BASE),
            vec![
                prop("count", "int", |o| {
                    on(o, |d, s| {
                        let Planes(c) = s else { unreachable!() };
                        Ok(ApiValue::Int(
                            d.constructions(c, ConstructionKind::Plane)?.len() as i64,
                        ))
                    })
                }),
                method(
                    "item",
                    vec![Param::new("index", ParamType::Int)],
                    "cw.fusion.ConstructionPlane",
                    |o, a| {
                        on(o, |d, s| {
                            let Planes(c) = s else { unreachable!() };
                            let all = d.constructions(c, ConstructionKind::Plane)?;
                            Ok(index_of(&a[0])
                                .and_then(|i| all.get(i))
                                .map_or(ApiValue::None, |p| plane(d, p.clone())))
                        })
                    },
                ),
                method(
                    "createInput",
                    vec![],
                    "cw.fusion.ConstructionPlaneInput",
                    |o, _| {
                        on(o, |d, s| {
                            let Planes(c) = s else { unreachable!() };
                            let def = d.create_construction_plane_input(c, None)?;
                            Ok(ApiValue::Object(ObjRef::new(OffsetInput(
                                d.root_component_key(),
                                c,
                                RefCell::new(def),
                            ))))
                        })
                    },
                ),
                method(
                    "add",
                    vec![Param::new("input", object(INPUT))],
                    "cw.fusion.ConstructionPlane",
                    |o, a| {
                        let def = downcast::<OffsetInput>(
                            a[0].as_object().ok_or_else(invalid)?,
                            "plane input",
                        )?;
                        on(o, |d, s| {
                            let Planes(c) = s else { unreachable!() };
                            if def.0 != d.root_component_key() || def.1 != c {
                                return Err(cw_design::DesignError::bad_call(
                                    "the input belongs to a different component",
                                ));
                            }
                            active(d, c)?;
                            let k = d.add_construction_plane(&def.2.borrow())?;
                            Ok(plane(d, k))
                        })
                    },
                ),
            ],
        ),
        class(
            INPUT,
            Some(BASE),
            vec![method(
                "setByOffset",
                vec![
                    Param::new("planarEntity", object(PLANE)),
                    Param::new("offset", object("cw::core::ValueInput")),
                ],
                "bool",
                |o, a| {
                    let def = downcast::<OffsetInput>(o, "plane input")?;
                    let base = ConstructionEntity::Construction(key(&a[0])?);
                    let distance = &downcast::<super::super::Input>(
                        a[1].as_object().ok_or_else(invalid)?,
                        "ValueInput",
                    )?
                    .0;
                    access(Some(def.0), |d| {
                        def.2
                            .borrow_mut()
                            .set_by_offset(d, &base, distance)
                            .map(ApiValue::Bool)
                    })
                },
            )],
        ),
    ]
}
