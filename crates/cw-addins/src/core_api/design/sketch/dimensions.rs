//! Dimension creation, measurement and live parameter access.
use super::*;
use cw_design::sketch_geometry::{SketchDimensionInput as Spec, SketchDistanceAxis as Axis};
use cw_sketch::{DimensionKind, SketchDimension};

pub(super) const COLLECTION: &str = "cw::fusion::SketchDimensions";
const DIM: &str = "cw::fusion::SketchDimension";
const LINEAR: &str = "cw::fusion::SketchLinearDimension";
const OFFSET: &str = "cw::fusion::SketchOffsetDimension";
const ANGLE: &str = "cw::fusion::SketchAngularDimension";
const DIAMETER: &str = "cw::fusion::SketchDiameterDimension";
const RADIAL: &str = "cw::fusion::SketchRadialDimension";
const MAJOR: &str = "cw::fusion::SketchEllipseMajorRadiusDimension";
const MINOR: &str = "cw::fusion::SketchEllipseMinorRadiusDimension";

pub(super) fn kind(dim: &SketchDimension) -> &'static str {
    match dim.kind() {
        DimensionKind::Linear { .. } => LINEAR,
        DimensionKind::Offset { .. } => OFFSET,
        DimensionKind::Angular { .. } | DimensionKind::AngularPoints { .. } => ANGLE,
        DimensionKind::Diameter { .. } => DIAMETER,
        DimensionKind::Radial { .. } => RADIAL,
        DimensionKind::EllipseMajorRadius { .. } => MAJOR,
        DimensionKind::EllipseMinorRadius { .. } => MINOR,
        _ => DIM,
    }
}

fn dimension(d: &Design, k: EntryKey, key: ParamKey) -> DesignResult<&SketchDimension> {
    d.sketch_dimensions(k)?
        .into_iter()
        .find_map(|(id, dim)| (id == key).then_some(dim))
        .ok_or_else(|| cw_design::DesignError::bad_call("missing sketch dimension"))
}

fn add(d: &mut Design, k: EntryKey, spec: Spec) -> DesignResult<ApiValue> {
    let param = d.add_sketch_dimension_between(k, spec, "")?;
    let ty = kind(dimension(d, k, param)?);
    Ok(item(d, Dimension(k, param, ty)))
}

fn index(d: &Design, k: EntryKey, s: Item) -> DesignResult<usize> {
    let Curve(owner, id, _) = s else {
        return Err(cw_design::DesignError::bad_call("expected sketch curve"));
    };
    if owner != k {
        return Err(cw_design::DesignError::bad_call(
            "curve belongs to another sketch",
        ));
    }
    Ok(curve(d, k, id)?.0)
}
fn distance(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let (Point(first, x), Point(second, y)) = (input(&a[0])?, input(&a[1])?) else {
        return Err(invalid());
    };
    let axis = match a[2].as_int() {
        0 => Axis::Aligned,
        1 => Axis::Horizontal,
        2 => Axis::Vertical,
        _ => {
            return Err(BindingError::Runtime(
                "invalid dimension orientation".into(),
            ));
        }
    };
    let text = point_arg(&a[3])?;
    on(o, |d, s| {
        let Dimensions(k) = s else { unreachable!() };
        if first != k || second != k {
            return Err(cw_design::DesignError::bad_call(
                "point belongs to another sketch",
            ));
        }
        add(
            d,
            k,
            Spec::Distance {
                points: [SketchPointRef::Entity(x), SketchPointRef::Entity(y)],
                axis,
                text,
            },
        )
    })
}

fn offset(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let (first, other, text) = (input(&a[0])?, input(&a[1])?, point_arg(&a[2])?);
    on(o, |d, s| {
        let Dimensions(k) = s else { unreachable!() };
        let line = index(d, k, first)?;
        let spec = match other {
            Point(owner, id) if owner == k => Spec::PointOffset {
                line,
                point: SketchPointRef::Entity(id),
                text,
            },
            _ => Spec::Offset {
                line,
                other: index(d, k, other)?,
                text,
            },
        };
        add(d, k, spec)
    })
}

fn angular(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let (x, y, text) = (input(&a[0])?, input(&a[1])?, point_arg(&a[2])?);
    on(o, |d, s| {
        let Dimensions(k) = s else { unreachable!() };
        let lines = [index(d, k, x)?, index(d, k, y)?];
        add(d, k, Spec::Angular { lines, text })
    })
}

fn radius(
    o: &ObjRef,
    a: &[ApiValue],
    make: fn(usize, [f64; 3]) -> Spec,
) -> BindingResult<ApiValue> {
    let (entity, text) = (input(&a[0])?, point_arg(&a[1])?);
    on(o, |d, s| {
        let Dimensions(k) = s else { unreachable!() };
        let curve = index(d, k, entity)?;
        add(d, k, make(curve, text))
    })
}

pub(super) fn classes() -> Vec<ClassDef> {
    let mut methods = collection_members("cw.fusion.SketchDimension");
    let round = || vec![Param::new("entity", object(CURVE)), point("textPoint")];
    let ellipse = || vec![Param::new("ellipse", object(ELLIPSE)), point("textPoint")];
    methods.extend([
        method(
            "addDistanceDimension",
            vec![
                Param::new("pointOne", object(POINT)),
                Param::new("pointTwo", object(POINT)),
                Param::new("orientation", ParamType::Int),
                point("textPoint"),
            ],
            "cw.fusion.SketchLinearDimension",
            distance,
        ),
        method(
            "addOffsetDimension",
            vec![
                Param::new("line", object(LINE)),
                Param::new("entityTwo", object(BASE)),
                point("textPoint"),
            ],
            "cw.fusion.SketchOffsetDimension",
            offset,
        ),
        method(
            "addAngularDimension",
            vec![
                Param::new("lineOne", object(LINE)),
                Param::new("lineTwo", object(LINE)),
                point("textPoint"),
            ],
            "cw.fusion.SketchAngularDimension",
            angular,
        ),
        method(
            "addDiameterDimension",
            round(),
            "cw.fusion.SketchDiameterDimension",
            |o, a| radius(o, a, |curve, text| Spec::Diameter { curve, text }),
        ),
        method(
            "addRadialDimension",
            round(),
            "cw.fusion.SketchRadialDimension",
            |o, a| radius(o, a, |curve, text| Spec::Radial { curve, text }),
        ),
        method(
            "addEllipseMajorRadiusDimension",
            ellipse(),
            "cw.fusion.SketchEllipseMajorRadiusDimension",
            |o, a| {
                radius(o, a, |curve, text| Spec::EllipseRadius {
                    curve,
                    major: true,
                    text,
                })
            },
        ),
        method(
            "addEllipseMinorRadiusDimension",
            ellipse(),
            "cw.fusion.SketchEllipseMinorRadiusDimension",
            |o, a| {
                radius(o, a, |curve, text| Spec::EllipseRadius {
                    curve,
                    major: false,
                    text,
                })
            },
        ),
    ]);
    let mut defs = vec![
        ClassDef {
            class_type: "cw::fusion::DimensionOrientations",
            base: None,
            kind: ClassKind::Enum(vec![
                ("AlignedDimensionOrientation", 0),
                ("HorizontalDimensionOrientation", 1),
                ("VerticalDimensionOrientation", 2),
            ]),
            members: vec![],
        },
        class(COLLECTION, Some(BASE), methods),
        class(
            DIM,
            Some(BASE),
            vec![
                prop("parentSketch", "cw.fusion.Sketch", |o| {
                    on(o, |d, s| {
                        let Dimension(k, ..) = s else { unreachable!() };
                        Ok(item(d, Sketch(k)))
                    })
                }),
                prop("parameter", "cw.fusion.ModelParameter", |o| {
                    on(o, |d, s| {
                        let Dimension(k, id, _) = s else {
                            unreachable!()
                        };
                        dimension(d, k, id)?;
                        Ok(value(d, T::Parameter(id, false)))
                    })
                }),
                prop("isDriving", "bool", |o| {
                    on(o, |d, s| {
                        let Dimension(k, id, _) = s else {
                            unreachable!()
                        };
                        Ok(ApiValue::Bool(dimension(d, k, id)?.is_driving()))
                    })
                }),
                prop("textPosition", "cw.core.Point3D", |o| {
                    on(o, |d, s| {
                        let Dimension(k, id, _) = s else {
                            unreachable!()
                        };
                        Ok(wrap(dimension(d, k, id)?.text_position()))
                    })
                }),
            ],
        ),
    ];
    defs.extend(
        [LINEAR, OFFSET, ANGLE, DIAMETER, RADIAL, MAJOR, MINOR]
            .map(|ty| class(ty, Some(DIM), vec![])),
    );
    defs
}
