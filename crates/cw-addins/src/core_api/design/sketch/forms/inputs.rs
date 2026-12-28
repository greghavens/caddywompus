use super::*;
use cw_math::{Point3, Vector3};
use cw_tspline::{
    BoxInput, CylinderInput, PlaneInput, QuadballInput, ShapeInput, SphereInput, TorusInput,
};

const SHAPE: &str = "cw::fusion::TSplineShapeInput";
const BOX: &str = "cw::fusion::TSplineBoxInput";
const PLANE: &str = "cw::fusion::TSplinePlaneInput";
const CYLINDER: &str = "cw::fusion::TSplineCylinderInput";
const SPHERE: &str = "cw::fusion::TSplineSphereInput";
const QUADBALL: &str = "cw::fusion::TSplineQuadballInput";
const TORUS: &str = "cw::fusion::TSplineTorusInput";

struct InputState(RefCell<ShapeInput>);
impl ApiObject for InputState {
    fn object_type(&self) -> String {
        match &*self.0.borrow() {
            ShapeInput::Box(_) => BOX,
            ShapeInput::Plane(_) => PLANE,
            ShapeInput::Cylinder(_) => CYLINDER,
            ShapeInput::Sphere(_) => SPHERE,
            ShapeInput::Quadball(_) => QUADBALL,
            ShapeInput::Torus(_) => TORUS,
        }
        .into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
pub(super) fn input(o: &ObjRef) -> BindingResult<&RefCell<ShapeInput>> {
    Ok(&downcast::<InputState>(o, SHAPE)?.0)
}
fn frame<T>(o: &ObjRef, get: impl FnOnce(&cw_tspline::ShapeInputBase) -> T) -> BindingResult<T> {
    Ok(get(input(o)?.borrow().base()))
}
fn set_frame(
    o: &ObjRef,
    set: impl FnOnce(&mut cw_tspline::ShapeInputBase) -> bool,
) -> BindingResult<()> {
    let mut s = input(o)?.borrow_mut();
    let frame = match &mut *s {
        ShapeInput::Box(q) => &mut q.base,
        ShapeInput::Plane(q) => &mut q.base,
        ShapeInput::Cylinder(q) => &mut q.base,
        ShapeInput::Sphere(q) => &mut q.base,
        ShapeInput::Quadball(q) => &mut q.base,
        ShapeInput::Torus(q) => &mut q.base,
    };
    if set(frame) {
        Ok(())
    } else {
        Err(BindingError::Runtime("invalid placement frame".into()))
    }
}

fn make(a: &[ApiValue], kind: &str) -> BindingResult<ApiValue> {
    let origin = Some(arg::<Point3>(&a[0])?);
    let x = Some(arg::<Vector3>(&a[1])?);
    let y = Some(arg::<Vector3>(&a[2])?);
    let length = a[3].as_float();
    let result = match kind {
        BOX => BoxInput::new(origin, x, y, length, a[4].as_float(), a[5].as_float())
            .map(ShapeInput::Box),
        PLANE => PlaneInput::new(origin, x, y, length, a[4].as_float()).map(ShapeInput::Plane),
        CYLINDER => {
            CylinderInput::new(origin, x, y, length, a[4].as_float()).map(ShapeInput::Cylinder)
        }
        SPHERE => SphereInput::new(origin, x, y, length).map(ShapeInput::Sphere),
        QUADBALL => QuadballInput::new(origin, x, y, length).map(ShapeInput::Quadball),
        TORUS => TorusInput::new(origin, x, y, length, a[4].as_float()).map(ShapeInput::Torus),
        _ => unreachable!(),
    };
    let shape = result.map_err(|e| BindingError::Runtime(e.message().into()))?;
    Ok(ApiValue::Object(ObjRef::new(InputState(RefCell::new(
        shape,
    )))))
}
fn fields(sizes: &[&'static str]) -> Vec<Param> {
    let mut params = vec![
        Param::new("origin", object(Point3::CLASS)),
        Param::new("xDirection", object(Vector3::CLASS)),
        Param::new("yDirection", object(Vector3::CLASS)),
    ];
    params.extend(sizes.iter().map(|name| Param::new(name, ParamType::Float)));
    params
}
macro_rules! length {
    ($kind:ident,$name:literal,$field:ident,$set:ident) => {
        prop_rw(
            $name,
            "float",
            |o| {
                let q = input(o)?.borrow();
                let ShapeInput::$kind(v) = &*q else {
                    unreachable!()
                };
                Ok(ApiValue::Float(v.$field))
            },
            ParamType::Float,
            |o, v| {
                let mut q = input(o)?.borrow_mut();
                let ShapeInput::$kind(state) = &mut *q else {
                    unreachable!()
                };
                if state.$set(v.as_float()) {
                    Ok(())
                } else {
                    Err(BindingError::Runtime($name.into()))
                }
            },
        )
    };
}
macro_rules! count {
    ($kind:ident,$name:literal,$field:ident,$set:ident) => {
        prop_rw(
            $name,
            "int",
            |o| {
                let q = input(o)?.borrow();
                let ShapeInput::$kind(v) = &*q else {
                    unreachable!()
                };
                Ok(ApiValue::Int(v.$field.into()))
            },
            ParamType::Int,
            |o, v| {
                let mut q = input(o)?.borrow_mut();
                let ShapeInput::$kind(state) = &mut *q else {
                    unreachable!()
                };
                if u32::try_from(v.as_int()).is_ok_and(|n| state.$set(n)) {
                    Ok(())
                } else {
                    Err(BindingError::Runtime($name.into()))
                }
            },
        )
    };
}
macro_rules! flag {
    ($name:literal,$field:ident) => {
        prop_rw(
            $name,
            "bool",
            |o| frame(o, |f| ApiValue::Bool(f.$field)),
            ParamType::Bool,
            |o, v| {
                set_frame(o, |f| {
                    f.$field = v.as_bool();
                    true
                })
            },
        )
    };
}
macro_rules! radial {
    ($kind:ident,$list:ident) => {
        $list.extend([
            prop_rw(
                "isCircularSymmetry",
                "bool",
                |o| {
                    let q = input(o)?.borrow();
                    let ShapeInput::$kind(v) = &*q else {
                        unreachable!()
                    };
                    Ok(ApiValue::Bool(v.is_circular_symmetry))
                },
                ParamType::Bool,
                |o, v| {
                    let mut q = input(o)?.borrow_mut();
                    let ShapeInput::$kind(state) = &mut *q else {
                        unreachable!()
                    };
                    state.is_circular_symmetry = v.as_bool();
                    Ok(())
                },
            ),
            count!(
                $kind,
                "symmetricFaceCount",
                symmetric_face_count,
                set_symmetric_face_count
            ),
        ]);
    };
}
pub(super) fn classes(list: &mut Vec<MemberDef>) -> Vec<ClassDef> {
    let mut out = vec![class(
        SHAPE,
        Some(BASE),
        vec![
            prop_rw(
                "origin",
                "cw.core.Point3D",
                |o| frame(o, |q| wrap(q.origin)),
                object(Point3::CLASS),
                |o, v| {
                    let p = arg::<Point3>(&v)?;
                    set_frame(o, |q| q.set_origin(Some(p)))
                },
            ),
            prop_rw(
                "xDirection",
                "cw.core.Vector3D",
                |o| frame(o, |q| wrap(q.x_direction)),
                object(Vector3::CLASS),
                |o, v| {
                    let x = arg::<Vector3>(&v)?;
                    set_frame(o, |q| q.set_x_direction(Some(x)))
                },
            ),
            prop_rw(
                "yDirection",
                "cw.core.Vector3D",
                |o| frame(o, |q| wrap(q.y_direction)),
                object(Vector3::CLASS),
                |o, v| {
                    let y = arg::<Vector3>(&v)?;
                    set_frame(o, |q| q.set_y_direction(Some(y)))
                },
            ),
            flag!("isXSymmetric", is_x_symmetric),
            flag!("isYSymmetric", is_y_symmetric),
            flag!("isZSymmetric", is_z_symmetric),
        ],
    )];
    list.push(method(
        "createBoxInput",
        fields(&["xSize", "ySize", "zSize"]),
        "cw.fusion.TSplineBoxInput",
        |_, a| make(a, BOX),
    ));
    let fields_box = vec![
        length!(Box, "xSize", x_size, set_x_size),
        length!(Box, "ySize", y_size, set_y_size),
        length!(Box, "zSize", z_size, set_z_size),
        count!(Box, "xFaceCount", x_face_count, set_x_face_count),
        count!(Box, "yFaceCount", y_face_count, set_y_face_count),
        count!(Box, "zFaceCount", z_face_count, set_z_face_count),
    ];

    out.push(class(BOX, Some(SHAPE), fields_box));

    list.push(method(
        "createPlaneInput",
        fields(&["xSize", "ySize"]),
        "cw.fusion.TSplinePlaneInput",
        |_, a| make(a, PLANE),
    ));
    let fields_plane = vec![
        length!(Plane, "xSize", x_size, set_x_size),
        length!(Plane, "ySize", y_size, set_y_size),
        count!(Plane, "xFaceCount", x_face_count, set_x_face_count),
        count!(Plane, "yFaceCount", y_face_count, set_y_face_count),
    ];

    out.push(class(PLANE, Some(SHAPE), fields_plane));

    list.push(method(
        "createCylinderInput",
        fields(&["radius", "height"]),
        "cw.fusion.TSplineCylinderInput",
        |_, a| make(a, CYLINDER),
    ));
    let mut fields_cylinder = vec![
        length!(Cylinder, "radius", radius, set_radius),
        length!(Cylinder, "height", height, set_height),
        count!(
            Cylinder,
            "radialFaceCount",
            radial_face_count,
            set_radial_face_count
        ),
        count!(
            Cylinder,
            "lengthFaceCount",
            length_face_count,
            set_length_face_count
        ),
    ];
    radial!(Cylinder, fields_cylinder);
    out.push(class(CYLINDER, Some(SHAPE), fields_cylinder));

    list.push(method(
        "createSphereInput",
        fields(&["radius"]),
        "cw.fusion.TSplineSphereInput",
        |_, a| make(a, SPHERE),
    ));
    let mut fields_sphere = vec![
        length!(Sphere, "radius", radius, set_radius),
        count!(
            Sphere,
            "longitudeFaceCount",
            longitude_face_count,
            set_longitude_face_count
        ),
        count!(
            Sphere,
            "latitudeFaceCount",
            latitude_face_count,
            set_latitude_face_count
        ),
    ];
    radial!(Sphere, fields_sphere);
    out.push(class(SPHERE, Some(SHAPE), fields_sphere));

    list.push(method(
        "createQuadballInput",
        fields(&["radius"]),
        "cw.fusion.TSplineQuadballInput",
        |_, a| make(a, QUADBALL),
    ));
    let fields_quadball = vec![
        length!(Quadball, "radius", radius, set_radius),
        count!(Quadball, "faceCount", face_count, set_face_count),
    ];

    out.push(class(QUADBALL, Some(SHAPE), fields_quadball));

    list.push(method(
        "createTorusInput",
        fields(&["majorRadius", "minorRadius"]),
        "cw.fusion.TSplineTorusInput",
        |_, a| make(a, TORUS),
    ));
    let mut fields_torus = vec![
        length!(Torus, "majorRadius", major_radius, set_major_radius),
        length!(Torus, "minorRadius", minor_radius, set_minor_radius),
        count!(
            Torus,
            "majorFaceCount",
            major_face_count,
            set_major_face_count
        ),
        count!(
            Torus,
            "minorFaceCount",
            minor_face_count,
            set_minor_face_count
        ),
    ];
    radial!(Torus, fields_torus);
    out.push(class(TORUS, Some(SHAPE), fields_torus));

    out
}
