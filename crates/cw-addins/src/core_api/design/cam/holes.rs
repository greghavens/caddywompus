//! Recognition results own their measurements and reference the original model faces.
use super::*;
use crate::core_api::geometry::wrap;
use cw_cam::holes::{
    brep::SolidModel,
    recognition::{self as r, RecognizedHole, RecognizedHoleSegment, RecognizedHolesInput},
    signature::signature,
};
use std::cell::Cell;
const OPTIONS: &str = "cw::cam::RecognizedHolesInput";
const HOLE: &str = "cw::cam::RecognizedHole";
const SEGMENT: &str = "cw::cam::RecognizedHoleSegment";
const HOLES: &str = "cw::cam::RecognizedHoles";
const GROUP: &str = "cw::cam::RecognizedHoleGroup";
const GROUPS: &str = "cw::cam::RecognizedHoleGroups";

struct Options(Cell<RecognizedHolesInput>);
struct Collection(&'static str, Vec<ObjRef>);
struct Bore(RecognizedHole, Vec<ObjRef>, String);
struct Step(RecognizedHoleSegment, Vec<ObjRef>);

macro_rules! record {
    ($ty:ident,$class:expr) => {
        impl ApiObject for $ty {
            fn object_type(&self) -> String {
                ($class)(self).into()
            }
            fn as_any(&self) -> &dyn Any {
                self
            }
        }
    };
}
record!(Options, |_: &Options| OPTIONS);
record!(Bore, |_: &Bore| HOLE);
record!(Step, |_: &Step| SEGMENT);
record!(Collection, |list: &Collection| list.0);
fn hole(o: &ObjRef) -> BindingResult<&Bore> {
    downcast(o, HOLE)
}
fn step(o: &ObjRef) -> BindingResult<&Step> {
    downcast(o, SEGMENT)
}
fn list(o: &ObjRef) -> BindingResult<&Collection> {
    downcast(o, "hole collection")
}

fn measure(model: &SolidModel<'_>, owners: &[ObjRef], raw: &r::Hole) -> ObjRef {
    let h = RecognizedHole::of(raw, model);
    let segments = h
        .segments
        .iter()
        .map(|part| {
            let faces = part
                .faces
                .iter()
                .filter_map(|&f| {
                    let (i, handle) = model.source(f)?;
                    brep::boundary::object(&owners[i], true, handle.index())
                        .as_object()
                        .cloned()
                })
                .collect();
            ObjRef::new(Step(part.clone(), faces))
        })
        .collect();
    ObjRef::new(Bore(h, segments, signature(model, raw).to_document()))
}
fn run(a: &[ApiValue], group: bool) -> BindingResult<ApiValue> {
    let input = if let Some(arg) = a.get(1) {
        downcast::<Options>(arg.as_object().ok_or_else(invalid)?, OPTIONS)?
            .0
            .get()
    } else {
        RecognizedHolesInput::default()
    };
    let bodies = match &a[0] {
        ApiValue::List(v) | ApiValue::Vector(VectorValue { items: v, .. }) => {
            v.iter().filter_map(|v| v.as_object().cloned()).collect()
        }
        other => items(other).map_err(failure)?,
    };
    let mut owners = vec![];
    let mut snapshots = vec![];
    for o in bodies {
        if o.object_type() != "cw::fusion::BRepBody" || !o.object().is_valid() {
            continue;
        }
        snapshots.push(brep::inspect(&o, |b| Ok(b.clone()))?);
        owners.push(o);
    }
    if owners.is_empty() {
        return Err(failure(CamError::bad_call("no usable bodies")));
    }
    let model = SolidModel::new(&snapshots);
    let raw = r::build_holes(&model, &(0..owners.len()).collect::<Vec<_>>(), input);
    let collect = |rows: Vec<r::Hole>| {
        rows.iter()
            .map(|h| measure(&model, &owners, h))
            .collect::<Vec<_>>()
    };
    let result = if group {
        let groups = cw_cam::holes::signature::group_holes(&model, raw)
            .into_iter()
            .map(|g| ObjRef::new(Collection(GROUP, collect(g))))
            .collect();
        Collection(GROUPS, groups)
    } else {
        Collection(HOLES, collect(raw))
    };
    Ok(ApiValue::Object(ObjRef::new(result)))
}
fn recognition(group: bool) -> Vec<MemberDef> {
    let (old, new, ty) = if group {
        (
            "recognizeHoleGroups",
            "recognizeHoleGroupsWithInput",
            "cw.cam.RecognizedHoleGroups",
        )
    } else {
        (
            "recognizeHoles",
            "recognizeHolesWithInput",
            "cw.cam.RecognizedHoles",
        )
    };
    let call: crate::dispatch::StaticFn = if group {
        |a| run(a, true)
    } else {
        |a| run(a, false)
    };
    vec![
        static_fn(old, vec![Param::new("bodies", ParamType::Any)], ty, call),
        static_fn(
            new,
            vec![
                Param::new("bodies", ParamType::Any),
                Param::new("input", object(OPTIONS)),
            ],
            ty,
            call,
        ),
    ]
}
fn collection(ty: &'static str, child: &'static str) -> ClassDef {
    let mut props = vec![
        prop("count", "int", |o| {
            Ok(ApiValue::Int(list(o)?.1.len() as i64))
        }),
        method(
            "item",
            vec![Param::new("index", ParamType::Int)],
            child,
            |o, a| {
                let i = index_of(&a[0]).ok_or_else(invalid)?;
                Ok(ApiValue::Object(
                    r::item(&list(o)?.1, i).map_err(failure)?.clone(),
                ))
            },
        ),
    ];
    if ty == GROUP {
        props.extend(recognition(true));
        props.push(prop("hasErrors", "bool", |o| {
            let mut errors = false;
            for h in &list(o)?.1 {
                errors |= hole(h)?.0.has_errors;
            }
            Ok(ApiValue::Bool(errors))
        }));
        props.push(prop("hasWarnings", "bool", |o| {
            let mut warnings = false;
            for h in &list(o)?.1 {
                warnings |= hole(h)?.0.has_warnings;
            }
            Ok(ApiValue::Bool(warnings))
        }));
    }
    class(ty, Some(BASE), props)
}
pub(super) fn install(classes: &mut Vec<ClassDef>) {
    use cw_cam::extended_enums::HoleSegmentType;
    enum_api!(classes, HoleSegmentType, "cw::cam::HoleSegmentType");
    let mut options = vec![static_fn(
        "create",
        vec![],
        "cw.cam.RecognizedHolesInput",
        |_| Ok(ApiValue::Object(ObjRef::new(Options(Cell::default())))),
    )];
    for name in ["arePartialHolesFiltered", "filterPartialHoles"] {
        options.push(prop_rw(
            name,
            "bool",
            |o| {
                Ok(ApiValue::Bool(
                    downcast::<Options>(o, OPTIONS)?
                        .0
                        .get()
                        .are_partial_holes_filtered,
                ))
            },
            ParamType::Bool,
            |o, v| {
                downcast::<Options>(o, OPTIONS)?
                    .0
                    .set(RecognizedHolesInput {
                        are_partial_holes_filtered: v.as_bool(),
                    });
                Ok(())
            },
        ));
    }
    let mut props = recognition(false);
    props.extend([
        prop("axis", "cw.core.Vector3D", |o| Ok(wrap(hole(o)?.0.axis))),
        prop("top", "cw.core.Point3D", |o| Ok(wrap(hole(o)?.0.top))),
        prop("bottom", "cw.core.Point3D", |o| Ok(wrap(hole(o)?.0.bottom))),
        prop("isThreaded", "bool", |o| {
            Ok(ApiValue::Bool(hole(o)?.0.is_threaded()))
        }),
        prop("isThrough", "bool", |o| {
            Ok(ApiValue::Bool(hole(o)?.0.is_through))
        }),
        prop("hasWarnings", "bool", |o| {
            Ok(ApiValue::Bool(hole(o)?.0.has_warnings))
        }),
        prop("hasErrors", "bool", |o| {
            Ok(ApiValue::Bool(hole(o)?.0.has_errors))
        }),
        prop("topDiameter", "float", |o| {
            Ok(ApiValue::Float(hole(o)?.0.top_diameter))
        }),
        prop("bottomDiameter", "float", |o| {
            Ok(ApiValue::Float(hole(o)?.0.bottom_diameter))
        }),
        prop("totalLength", "float", |o| {
            Ok(ApiValue::Float(hole(o)?.0.total_length))
        }),
        prop("segmentCount", "int", |o| {
            Ok(ApiValue::Int(hole(o)?.1.len() as i64))
        }),
        method(
            "segment",
            vec![Param::new("index", ParamType::Int)],
            "cw.cam.RecognizedHoleSegment",
            |o, a| {
                let i = index_of(&a[0]).ok_or_else(invalid)?;
                Ok(ApiValue::Object(
                    r::item(&hole(o)?.1, i).map_err(failure)?.clone(),
                ))
            },
        ),
        method("getHoleSignatureXML", vec![], "str", |o, _| {
            Ok(ApiValue::Str(hole(o)?.2.clone()))
        }),
    ]);
    classes.extend([
        class(OPTIONS, Some(BASE), options),
        class(HOLE, Some(BASE), props),
        collection(HOLES, "cw.cam.RecognizedHole"),
        collection(GROUP, "cw.cam.RecognizedHole"),
        collection(GROUPS, "cw.cam.RecognizedHoleGroup"),
        class(
            SEGMENT,
            Some(BASE),
            vec![
                prop("axis", "cw.core.Vector3D", |o| Ok(wrap(step(o)?.0.axis))),
                prop("topDiameter", "float", |o| {
                    Ok(ApiValue::Float(step(o)?.0.top_diameter))
                }),
                prop("bottomDiameter", "float", |o| {
                    Ok(ApiValue::Float(step(o)?.0.bottom_diameter))
                }),
                prop("height", "float", |o| {
                    Ok(ApiValue::Float(step(o)?.0.height))
                }),
                prop("halfAngle", "float", |o| {
                    Ok(ApiValue::Float(step(o)?.0.half_angle))
                }),
                prop("holeSegmentType", "int", |o| {
                    Ok(int_value(step(o)?.0.hole_segment_type))
                }),
                prop("isThreaded", "bool", |o| {
                    Ok(ApiValue::Bool(step(o)?.0.is_threaded()))
                }),
                prop("faces", "object[]", |o| {
                    Ok(ApiValue::object_vector("Object", step(o)?.1.clone()))
                }),
                prop("face", "cw.fusion.BRepFace", |o| {
                    Ok(ApiValue::object(step(o)?.1.first().cloned()))
                }),
                prop("threadFeatures", "object[]", |_| {
                    Ok(ApiValue::object_vector("Object", []))
                }),
            ],
        ),
    ]);
}
