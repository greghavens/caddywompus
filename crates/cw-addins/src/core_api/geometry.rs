//! Mutable transient geometry backed by the same math types as the design.
use super::*;
use crate::dispatch::VectorValue;
use cw_math::{Matrix3, Matrix4, Point2, Point3, Vector2, Vector3};
use std::cell::Cell;

pub(super) trait Geometry: Copy + 'static {
    const CLASS: &'static str;
}
macro_rules! geometry {
    ($ty:ty,$name:literal) => {
        impl Geometry for $ty {
            const CLASS: &'static str = concat!("cw::core::", $name);
        }
    };
}
geometry!(Point2, "Point2D");
geometry!(Point3, "Point3D");
geometry!(Vector2, "Vector2D");
geometry!(Vector3, "Vector3D");
geometry!(Matrix3, "Matrix2D");
geometry!(Matrix4, "Matrix3D");

struct Transient<T>(Cell<T>);
impl<T: Geometry> ApiObject for Transient<T> {
    fn object_type(&self) -> String {
        T::CLASS.to_string()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
pub(super) fn wrap<T: Geometry>(x: T) -> ApiValue {
    ApiValue::Object(ObjRef::new(Transient(Cell::new(x))))
}
fn cell<T: Geometry>(o: &ObjRef) -> BindingResult<&Cell<T>> {
    Ok(&downcast::<Transient<T>>(o, T::CLASS)?.0)
}
pub(super) fn get<T: Geometry>(o: &ObjRef) -> BindingResult<T> {
    Ok(cell::<T>(o)?.get())
}
pub(super) fn arg<T: Geometry>(v: &ApiValue) -> BindingResult<T> {
    get(v
        .as_object()
        .ok_or_else(|| BindingError::Type(T::CLASS.into()))?)
}
pub(super) fn change<T: Geometry>(o: &ObjRef, f: impl FnOnce(&mut T)) -> BindingResult<ApiValue> {
    let slot = cell::<T>(o)?;
    let mut x = slot.get();
    f(&mut x);
    slot.set(x);
    Ok(ApiValue::Bool(true))
}
fn error(e: impl fmt::Display) -> BindingError {
    BindingError::Runtime(crate::error::runtime_error_text(3, &e.to_string()))
}
fn floats(a: &ApiValue) -> BindingResult<Vec<f64>> {
    let values = match a {
        ApiValue::List(v) => v,
        ApiValue::Vector(v) => &v.items,
        _ => return Err(BindingError::Type("expected numeric array".into())),
    };
    values
        .iter()
        .map(|v| match v {
            ApiValue::Int(_) | ApiValue::Float(_) => Ok(v.as_float()),
            _ => Err(BindingError::Type("expected number".into())),
        })
        .collect()
}
fn num(name: &'static str) -> Param {
    Param::new(name, ParamType::Float)
}
fn other<T: Geometry>() -> Vec<Param> {
    vec![Param::new("other", object(T::CLASS))]
}
macro_rules! common {
    ($ty:ty,$matrix:ty) => {
        vec![
            method("copy", vec![], <$ty>::CLASS, |o, _| {
                Ok(wrap(get::<$ty>(o)?))
            }),
            method("asArray", vec![], "float[]", |o, _| {
                Ok(ApiValue::Vector(VectorValue {
                    element: "Double".into(),
                    items: get::<$ty>(o)?
                        .as_array()
                        .into_iter()
                        .map(ApiValue::Float)
                        .collect(),
                }))
            }),
            method(
                "setWithArray",
                vec![Param::new("coordinates", ParamType::Any)],
                "bool",
                |o, a| {
                    let mut x = get::<$ty>(o)?;
                    x.set_with_array(&floats(&a[0])?).map_err(error)?;
                    cell(o)?.set(x);
                    Ok(ApiValue::Bool(true))
                },
            ),
            method(
                "transformBy",
                vec![Param::new("matrix", object(<$matrix>::CLASS))],
                "bool",
                |o, a| {
                    let m = arg::<$matrix>(&a[0])?;
                    change::<$ty>(o, |x| x.transform_by(&m))
                },
            ),
        ]
    };
}
macro_rules! coordinates{
 ($ty:ty,$matrix:ty,$zero:expr,$($field:ident),+)=>{{
    let mut members = common!($ty, $matrix);
    members.extend([
        static_fn("create", vec![$(Param::optional(stringify!($field),ParamType::Float,ApiValue::Float(0.))),+], <$ty>::CLASS, |a| {
            let mut x = $zero;
            x.set_with_array(&a.iter().map(ApiValue::as_float).collect::<Vec<_>>())
                .map_err(error)?;
            Ok(wrap(x))
        }),
        $(prop_rw(
            stringify!($field),
            "float",
            |o| Ok(ApiValue::Float(get::<$ty>(o)?.$field)),
            ParamType::Float,
            |o, v| change::<$ty>(o, |x| x.$field = v.as_float()).map(drop),
        ),
        )+
        method("set", vec![$(num(stringify!($field))),+], "bool", |o, a| {
            let mut x = get::<$ty>(o)?;
            x.set_with_array(&a.iter().map(ApiValue::as_float).collect::<Vec<_>>())
                .map_err(error)?;
            cell(o)?.set(x);
            Ok(ApiValue::Bool(true))
        }),
        method("isEqualTo", other::<$ty>(), "bool", |o, a| {
            Ok(ApiValue::Bool(
                get::<$ty>(o)?.is_equal_to(arg(&a[0])?),
            ))
        }),
    ]);
    members
 }};
}

macro_rules! spatial{
 ($p:ty,$v:ty,$m:ty,$($field:ident),+)=>{{
    let mut point = coordinates!(
        $p,
        $m,
        <$p>::ORIGIN,
        $($field),+
    );
    point.extend([
        method("distanceTo", other::<$p>(), "float", |o, a| {
            Ok(ApiValue::Float(
                get::<$p>(o)?.distance_to(arg(&a[0])?),
            ))
        }),
        method(
            "vectorTo",
            other::<$p>(),
            <$v>::CLASS,
            |o, a| Ok(wrap(get::<$p>(o)?.vector_to(arg(&a[0])?))),
        ),
        method("asVector", vec![], <$v>::CLASS, |o, _| {
            Ok(wrap(get::<$p>(o)?.as_vector()))
        }),
        method(
            "translateBy",
            vec![Param::new("vector", object(<$v>::CLASS))],
            "bool",
            |o, a| {
                let v = arg::<$v>(&a[0])?;
                change::<$p>(o, |x| x.translate_by(v))
            },
        ),
        method(
            "isEqualToByTolerance",
            vec![
                Param::new("point", object(<$p>::CLASS)),
                num("tolerance"),
            ],
            "bool",
            |o, a| {
                Ok(ApiValue::Bool(
                    get::<$p>(o)?.is_equal_to_by_tolerance(arg(&a[0])?, a[1].as_float()),
                ))
            },
        ),
    ]);
    let mut vector = coordinates!($v, $m, <$v>::ZERO, $($field),+);
    vector.extend([
        prop("length", "float", |o| {
            Ok(ApiValue::Float(get::<$v>(o)?.length()))
        }),
        method("asPoint", vec![], <$p>::CLASS, |o, _| {
            Ok(wrap(get::<$v>(o)?.as_point()))
        }),
        method("normalize", vec![], "bool", |o, _| {
            change::<$v>(o, |x| x.normalize())
        }),
        method("scaleBy", vec![num("scale")], "bool", |o, a| {
            change::<$v>(o, |x| x.scale_by(a[0].as_float()))
        }),
        method("add", other::<$v>(), "bool", |o, a| {
            let v = arg::<$v>(&a[0])?;
            change::<$v>(o, |x| *x += v)
        }),
        method("subtract", other::<$v>(), "bool", |o, a| {
            let v = arg::<$v>(&a[0])?;
            change::<$v>(o, |x| *x -= v)
        }),
        method("dotProduct", other::<$v>(), "float", |o, a| {
            Ok(ApiValue::Float(get::<$v>(o)?.dot(arg(&a[0])?)))
        }),
        method("angleTo", other::<$v>(), "float", |o, a| {
            Ok(ApiValue::Float(
                get::<$v>(o)?.angle_to(arg(&a[0])?),
            ))
        }),
        method("isParallelTo", other::<$v>(), "bool", |o, a| {
            Ok(ApiValue::Bool(
                get::<$v>(o)?
                    .is_parallel_to(arg(&a[0])?)
                    .map_err(error)?,
            ))
        }),
        method(
            "isPerpendicularTo",
            other::<$v>(),
            "bool",
            |o, a| {
                Ok(ApiValue::Bool(
                    get::<$v>(o)?
                        .is_perpendicular_to(arg(&a[0])?)
                        .map_err(error)?,
                ))
            },
        ),
    ]);
    let mut matrix = common!($m, $m);
    matrix.extend([
        static_fn("create", vec![], <$m>::CLASS, |_| {
            Ok(wrap(<$m>::IDENTITY))
        }),
        prop("determinant", "float", |o| {
            Ok(ApiValue::Float(get::<$m>(o)?.determinant()))
        }),
        prop_rw(
            "translation",
            <$v>::CLASS,
            |o| Ok(wrap(get::<$m>(o)?.translation())),
            object(<$v>::CLASS),
            |o, v| {
                let t = arg::<$v>(&v)?;
                change::<$m>(o, |x| x.set_translation(t)).map(drop)
            },
        ),
        method("invert", vec![], "bool", |o, _| {
            change::<$m>(o, |x| x.invert())
        }),
        method("setToIdentity", vec![], "bool", |o, _| {
            change::<$m>(o, |x| x.set_to_identity())
        }),
        method("isEqualTo", other::<$m>(), "bool", |o, a| {
            Ok(ApiValue::Bool(
                get::<$m>(o)?.is_equal_to(&arg(&a[0])?),
            ))
        }),
        method(
            "getCell",
            vec![
                Param::new("row", ParamType::Int),
                Param::new("column", ParamType::Int),
            ],
            "float",
            |o, a| {
                Ok(ApiValue::Float(
                    get::<$m>(o)?
                        .get_cell(a[0].as_int() as usize, a[1].as_int() as usize)
                        .map_err(error)?,
                ))
            },
        ),
        method(
            "setCell",
            vec![
                Param::new("row", ParamType::Int),
                Param::new("column", ParamType::Int),
                num("value"),
            ],
            "bool",
            |o, a| {
                let mut m = get::<$m>(o)?;
                m.set_cell(
                    a[0].as_int() as usize,
                    a[1].as_int() as usize,
                    a[2].as_float(),
                )
                .map_err(error)?;
                cell(o)?.set(m);
                Ok(ApiValue::Bool(true))
            },
        ),
    ]);
    [
        class(<$p>::CLASS, Some(BASE), point),
        class(<$v>::CLASS, Some(BASE), vector),
        class(<$m>::CLASS, Some(BASE), matrix),
    ]
 }};
}

pub(super) fn classes() -> Vec<ClassDef> {
    let [p2, mut v2, mut m2] = spatial!(Point2, Vector2, Matrix3, x, y);
    let [p3, mut v3, mut m3] = spatial!(Point3, Vector3, Matrix4, x, y, z);
    v2.members.push(method(
        "crossProduct",
        other::<Vector2>(),
        "float",
        |o, a| Ok(ApiValue::Float(get::<Vector2>(o)?.cross(arg(&a[0])?))),
    ));
    v3.members.push(method(
        "crossProduct",
        other::<Vector3>(),
        "cw.core.Vector3D",
        |o, a| Ok(wrap(get::<Vector3>(o)?.cross(arg(&a[0])?))),
    ));
    m2.members.push(method(
        "setToRotation",
        vec![num("angle"), Param::new("origin", object(Point2::CLASS))],
        "bool",
        |o, a| {
            let p = arg::<Point2>(&a[1])?;
            change::<Matrix3>(o, |m| m.set_to_rotation(a[0].as_float(), p))
        },
    ));
    m3.members.push(method(
        "setToRotation",
        vec![
            num("angle"),
            Param::new("axis", object(Vector3::CLASS)),
            Param::new("origin", object(Point3::CLASS)),
        ],
        "bool",
        |o, a| {
            let axis = arg::<Vector3>(&a[1])?;
            let p = arg::<Point3>(&a[2])?;
            change::<Matrix4>(o, |m| m.set_to_rotation(a[0].as_float(), axis, p))
        },
    ));
    vec![p2, v2, m2, p3, v3, m3]
}
