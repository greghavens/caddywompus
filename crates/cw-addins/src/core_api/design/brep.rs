//! Transient B-Rep construction. Native bodies are read through their design
//! key and can be copied, but never mutated outside a feature transaction.
pub(super) mod boundary;
use super::*;
use crate::core_api::geometry::{Geometry, arg, change, get, wrap};
use cw_brep::{
    BRepBody, BRepEntity, BRepError, BoundingBox3D as Box3, OrientedBoundingBox3D as Obb,
    TemporaryBRepManager as Manager,
};
use cw_math::{Matrix4, Point3, Vector3};

const BODY: &str = "cw::fusion::BRepBody";
const MANAGER: &str = "cw::fusion::TemporaryBRepManager";
impl Geometry for Box3 {
    const CLASS: &'static str = "cw::core::BoundingBox3D";
}
impl Geometry for Obb {
    const CLASS: &'static str = "cw::core::OrientedBoundingBox3D";
}
struct Service;
impl ApiObject for Service {
    fn object_type(&self) -> String {
        MANAGER.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().is::<Self>()
    }
}
struct Temp(RefCell<BRepBody>);
impl ApiObject for Temp {
    fn object_type(&self) -> String {
        BODY.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
fn error(e: BRepError) -> BindingError {
    BindingError::Runtime(crate::error::runtime_error_text(
        e.code() as i32,
        e.message(),
    ))
}
fn temporary(result: Result<BRepBody, BRepError>) -> BindingResult<ApiValue> {
    Ok(ApiValue::Object(ObjRef::new(Temp(RefCell::new(
        result.map_err(error)?,
    )))))
}
pub(super) fn inspect<R>(
    o: &ObjRef,
    f: impl FnOnce(&BRepBody) -> BindingResult<R>,
) -> BindingResult<R> {
    if let Some(t) = o.downcast::<Temp>() {
        let borrowed =
            t.0.try_borrow()
                .map_err(|_| BindingError::Runtime("body is being modified".into()))?;
        return f(&borrowed);
    }
    if let Some(view) = o.downcast::<super::sheet::SheetView>() {
        return view.inspect(f);
    }
    let (bodies, index) = with(o, |d, t| {
        let T::Body(key) = t else {
            return Err(cw_design::DesignError::bad_call("expected a solid body"));
        };
        let index = d
            .solid_body_keys()
            .into_iter()
            .find_map(|(i, k)| (k == key).then_some(i))
            .ok_or_else(|| cw_design::DesignError::bad_call("body geometry unavailable"))?;
        Ok((d.solid_bodies(), index))
    })?;
    f(&bodies[index])
}
fn edit(v: &ApiValue) -> BindingResult<std::cell::RefMut<'_, BRepBody>> {
    let temp = v
        .as_object()
        .and_then(|o| o.downcast::<Temp>())
        .ok_or_else(|| BindingError::Runtime("expected a temporary body".into()))?;
    temp.0
        .try_borrow_mut()
        .map_err(|_| BindingError::Runtime("body is in use".into()))
}
fn num(name: &'static str) -> Param {
    Param::new(name, ParamType::Float)
}
fn typed<T: Geometry>(name: &'static str) -> Param {
    Param::new(name, object(T::CLASS))
}
fn manager() -> ClassDef {
    class(
        MANAGER,
        Some(BASE),
        vec![
            static_fn("get", vec![], "cw.fusion.TemporaryBRepManager", |_| {
                Ok(ApiValue::Object(ObjRef::new(Service)))
            }),
            method(
                "createSphere",
                vec![typed::<Point3>("center"), num("radius")],
                "cw.fusion.BRepBody",
                |_, a| temporary(Manager::get().create_sphere(arg(&a[0])?, a[1].as_float())),
            ),
            method(
                "createBox",
                vec![typed::<Obb>("box")],
                "cw.fusion.BRepBody",
                |_, a| temporary(Manager::get().create_box(&arg(&a[0])?)),
            ),
            method(
                "createTorus",
                vec![
                    typed::<Point3>("center"),
                    typed::<Vector3>("axis"),
                    num("majorRadius"),
                    num("minorRadius"),
                ],
                "cw.fusion.BRepBody",
                |_, a| {
                    temporary(Manager::get().create_torus(
                        arg(&a[0])?,
                        arg(&a[1])?,
                        a[2].as_float(),
                        a[3].as_float(),
                    ))
                },
            ),
            method(
                "createCylinderOrCone",
                vec![
                    typed::<Point3>("pointOne"),
                    num("pointOneRadius"),
                    typed::<Point3>("pointTwo"),
                    num("pointTwoRadius"),
                ],
                "cw.fusion.BRepBody",
                |_, a| {
                    temporary(Manager::get().create_cylinder_or_cone(
                        arg(&a[0])?,
                        a[1].as_float(),
                        arg(&a[2])?,
                        a[3].as_float(),
                    ))
                },
            ),
            method(
                "copy",
                vec![Param::new("bRepEntity", object(BODY))],
                "cw.fusion.BRepBody",
                |_, a| {
                    inspect(a[0].as_object().ok_or_else(invalid)?, |b| {
                        temporary(Manager::get().copy(BRepEntity::Body(b)))
                    })
                },
            ),
            method(
                "transform",
                vec![
                    Param::new("body", object(BODY)),
                    typed::<Matrix4>("transform"),
                ],
                "bool",
                |_, a| {
                    let mut target = edit(&a[0])?;
                    Manager::get()
                        .transform(Some(&mut target), Some(arg(&a[1])?))
                        .map(ApiValue::Bool)
                        .map_err(error)
                },
            ),
            method(
                "booleanOperation",
                vec![
                    Param::new("targetBody", object(BODY)),
                    Param::new("toolBody", object(BODY)),
                    Param::new("booleanType", ParamType::Int),
                ],
                "bool",
                |_, a| {
                    let mut target = edit(&a[0])?;
                    inspect(a[1].as_object().ok_or_else(invalid)?, |tool| {
                        Manager::get()
                            .boolean_operation(Some(&mut target), Some(tool), to_i32(&a[2]))
                            .map(ApiValue::Bool)
                            .map_err(error)
                    })
                },
            ),
        ],
    )
}
fn box_class() -> ClassDef {
    class(
        Box3::CLASS,
        Some(BASE),
        vec![
            static_fn(
                "create",
                vec![typed::<Point3>("minPoint"), typed::<Point3>("maxPoint")],
                "cw.core.BoundingBox3D",
                |a| Ok(wrap(Box3::create(arg(&a[0])?, arg(&a[1])?))),
            ),
            prop_rw(
                "minPoint",
                "cw.core.Point3D",
                |o| Ok(wrap(get::<Box3>(o)?.min_point())),
                object(Point3::CLASS),
                |o, v| {
                    let p = arg(&v)?;
                    change::<Box3>(o, |b| {
                        b.set_min_point(p);
                    })
                    .map(drop)
                },
            ),
            prop_rw(
                "maxPoint",
                "cw.core.Point3D",
                |o| Ok(wrap(get::<Box3>(o)?.max_point())),
                object(Point3::CLASS),
                |o, v| {
                    let p = arg(&v)?;
                    change::<Box3>(o, |b| {
                        b.set_max_point(p);
                    })
                    .map(drop)
                },
            ),
            method("copy", vec![], "cw.core.BoundingBox3D", |o, _| {
                Ok(wrap(get::<Box3>(o)?))
            }),
            method(
                "contains",
                vec![typed::<Point3>("point")],
                "bool",
                |o, a| Ok(ApiValue::Bool(get::<Box3>(o)?.contains(arg(&a[0])?))),
            ),
            method(
                "intersects",
                vec![typed::<Box3>("boundingBox")],
                "bool",
                |o, a| Ok(ApiValue::Bool(get::<Box3>(o)?.intersects(&arg(&a[0])?))),
            ),
            method("expand", vec![typed::<Point3>("point")], "bool", |o, a| {
                let point = arg(&a[0])?;
                change::<Box3>(o, |b| {
                    b.expand(point);
                })
            }),
            method(
                "combine",
                vec![typed::<Box3>("boundingBox")],
                "bool",
                |o, a| {
                    let other = arg(&a[0])?;
                    change::<Box3>(o, |b| {
                        b.combine(&other);
                    })
                },
            ),
        ],
    )
}
macro_rules! dimension {
    ($name:literal,$get:ident,$set:ident) => {
        prop_rw(
            $name,
            "float",
            |o| Ok(ApiValue::Float(get::<Obb>(o)?.$get())),
            ParamType::Float,
            |o, v| {
                let mut b = get::<Obb>(o)?;
                b.$set(v.as_float()).map_err(error)?;
                change::<Obb>(o, |x| *x = b).map(drop)
            },
        )
    };
}
fn oriented() -> ClassDef {
    class(
        Obb::CLASS,
        Some(BASE),
        vec![
            static_fn(
                "create",
                vec![
                    typed::<Point3>("centerPoint"),
                    typed::<Vector3>("lengthDirection"),
                    typed::<Vector3>("widthDirection"),
                    num("length"),
                    num("width"),
                    num("height"),
                ],
                "cw.core.OrientedBoundingBox3D",
                |a| {
                    Ok(wrap(
                        Obb::create(
                            arg(&a[0])?,
                            arg(&a[1])?,
                            arg(&a[2])?,
                            a[3].as_float(),
                            a[4].as_float(),
                            a[5].as_float(),
                        )
                        .map_err(error)?,
                    ))
                },
            ),
            prop_rw(
                "centerPoint",
                "cw.core.Point3D",
                |o| Ok(wrap(get::<Obb>(o)?.center_point())),
                object(Point3::CLASS),
                |o, v| {
                    let p = arg(&v)?;
                    change::<Obb>(o, |b| {
                        b.set_center_point(p);
                    })
                    .map(drop)
                },
            ),
            prop("lengthDirection", "cw.core.Vector3D", |o| {
                Ok(wrap(get::<Obb>(o)?.length_direction()))
            }),
            prop("widthDirection", "cw.core.Vector3D", |o| {
                Ok(wrap(get::<Obb>(o)?.width_direction()))
            }),
            prop("heightDirection", "cw.core.Vector3D", |o| {
                Ok(wrap(get::<Obb>(o)?.height_direction()))
            }),
            dimension!("length", length, set_length),
            dimension!("width", width, set_width),
            dimension!("height", height, set_height),
            method("copy", vec![], "cw.core.OrientedBoundingBox3D", |o, _| {
                Ok(wrap(get::<Obb>(o)?))
            }),
            method(
                "contains",
                vec![typed::<Point3>("point")],
                "bool",
                |o, a| Ok(ApiValue::Bool(get::<Obb>(o)?.contains(arg(&a[0])?))),
            ),
        ],
    )
}
pub(super) fn install(classes: &mut Vec<ClassDef>) {
    boundary::install(classes);
    let body = classes.iter_mut().find(|c| c.class_type == BODY).unwrap();
    body.members.extend([
        prop("isTemporary", "bool", |o| {
            Ok(ApiValue::Bool(o.downcast::<Temp>().is_some()))
        }),
        prop("isTransient", "bool", |o| {
            Ok(ApiValue::Bool(o.downcast::<Temp>().is_some()))
        }),
        prop("volume", "float", |o| {
            inspect(o, |b| b.volume(1e-6).map(ApiValue::Float).map_err(error))
        }),
        prop("area", "float", |o| {
            inspect(o, |b| b.area().map(ApiValue::Float).map_err(error))
        }),
        prop("boundingBox", "cw.core.BoundingBox3D", |o| {
            inspect(o, |b| {
                let bounds = b.bounding_box();
                Ok(wrap(Box3::create(bounds.min, bounds.max)))
            })
        }),
    ]);
    classes.extend([
        manager(),
        box_class(),
        oriented(),
        ClassDef {
            class_type: "cw::fusion::BooleanTypes",
            base: None,
            kind: ClassKind::Enum(vec![
                ("DifferenceBooleanType", 0),
                ("IntersectionBooleanType", 1),
                ("UnionBooleanType", 2),
            ]),
            members: vec![],
        },
    ]);
}
