//! Resolve form selections against the current draft at execution time.
//! A saved form can be loaded into a fresh cage between two script calls.
use super::*;
use crate::dispatch::VectorValue;
use cw_math::{Matrix4, Point3};
use cw_tspline::{
    EditFormInput, Entity, EntityTarget as Target, FaceCorner, FormAddFaceInput,
    FormInsertEdgeInput, FormSubdivideInput,
};

const MANAGER: &str = "cw::fusion::TSplineManager";
const EDIT: &str = "cw::fusion::EditFormInput";
const SUBDIVIDE: &str = "cw::fusion::FormSubdivideInput";
const INSERT_EDGE: &str = "cw::fusion::FormInsertEdgeInput";
const INSERT_POINT: &str = "cw::fusion::FormInsertPointInput";
const FACE: &str = "cw::fusion::FormAddFaceInput";

struct Owner(Reference);
impl ApiObject for Owner {
    fn object_type(&self) -> String {
        MANAGER.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other
            .as_any()
            .downcast_ref::<Self>()
            .is_some_and(|o| o.0 == self.0)
    }
    fn is_valid(&self) -> bool {
        self.0.collection(false, |_| Ok(())).is_ok()
    }
}
fn owner(o: &ObjRef) -> BindingResult<Reference> {
    Ok(downcast::<Owner>(o, MANAGER)?.0)
}
pub(super) fn component(design: ComponentKey) -> ObjRef {
    ObjRef::new(Owner(Reference {
        design,
        feature: None,
        body: 0,
    }))
}
pub(super) fn property() -> MemberDef {
    prop("tSplineManager", "cw.fusion.TSplineManager", |o| {
        on(o, |d, s| {
            let Form(feature) = s else { unreachable!() };
            Ok(ApiValue::Object(ObjRef::new(Owner(Reference {
                design: d.root_component_key(),
                feature: Some(feature),
                body: 0,
            }))))
        })
    })
}

struct Request {
    points: RefCell<Points>,
    kind: &'static str,
    picks: RefCell<Vec<ApiValue>>,
    edit: RefCell<EditFormInput>,
    split: RefCell<FormSubdivideInput>,
    edge: RefCell<FormInsertEdgeInput>,
}
impl ApiObject for Request {
    fn object_type(&self) -> String {
        self.kind.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
fn request(o: &ObjRef) -> BindingResult<&Request> {
    downcast::<Request>(o, "form input")
}
fn error() -> BindingError {
    BindingError::Runtime("invalid form input".into())
}
fn count(a: &ApiValue) -> BindingResult<u32> {
    u32::try_from(a.as_int()).map_err(|_| error())
}
fn list(v: &ApiValue) -> BindingResult<Vec<ApiValue>> {
    match v {
        ApiValue::List(items) | ApiValue::Vector(VectorValue { items, .. })
            if !items.is_empty() =>
        {
            Ok(items.clone())
        }
        ApiValue::Object(o) => {
            let items = downcast::<ObjectCollectionObject>(o, OBJECT_COLLECTION)?.items();
            if items.is_empty() {
                Err(error())
            } else {
                Ok(items.into_iter().map(ApiValue::Object).collect())
            }
        }
        _ => Err(error()),
    }
}
fn checked_selection(kind: &str, v: &ApiValue) -> BindingResult<Vec<ApiValue>> {
    let picks = list(v)?;
    let mut owner = None;
    for value in &picks {
        let obj = value.as_object().ok_or_else(error)?;
        let r = if let Some(e) = obj.downcast::<entities::Element>() {
            if matches!(kind, INSERT_EDGE | SUBDIVIDE | FACE)
                && e.object_type()
                    != match kind {
                        INSERT_EDGE => "cw::fusion::TSplineEdge",
                        SUBDIVIDE => "cw::fusion::TSplineFace",
                        _ => "cw::fusion::TSplineVertex",
                    }
            {
                return Err(error());
            }
            e.body
        } else if kind == FACE {
            arg::<Point3>(value)?;
            continue;
        } else if kind == EDIT {
            *downcast::<Reference>(obj, BODY)?
        } else {
            return Err(error());
        };
        let id = (r.design, r.feature);
        if owner.replace(id).is_some_and(|old| old != id) {
            return Err(error());
        }
    }
    if kind == FACE && picks.len() < 3 {
        return Err(error());
    }
    Ok(picks)
}
fn make(kind: &'static str, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let mut r = Request {
        points: RefCell::default(),
        kind,
        picks: RefCell::new(Vec::new()),
        edit: RefCell::default(),
        split: RefCell::default(),
        edge: RefCell::new(FormInsertEdgeInput {
            edges: vec![],
            distance: 0.0,
            insertion_mode: Default::default(),
            insertion_side: Default::default(),
            is_object_snap: false,
            offset: 0.0,
        }),
    };
    if kind != INSERT_POINT {
        *r.picks.get_mut() = checked_selection(kind, &a[0])?;
    }
    match kind {
        EDIT => r.edit.get_mut().transform = arg::<Matrix4>(&a[1])?,
        SUBDIVIDE => {
            let split = r.split.get_mut();
            if !split.set_length_face_count(count(&a[1])?)
                || !split.set_width_face_count(count(&a[2])?)
            {
                return Err(error());
            }
        }
        INSERT_EDGE => r.edge.get_mut().distance = a[1].as_float(),
        _ => {}
    }
    Ok(ApiValue::Object(ObjRef::new(r)))
}
fn resolve(key: Reference, b: &TsplineBodies, a: &ApiValue) -> DesignResult<Entity> {
    let o = a.as_object().ok_or_else(entities::missing)?;
    let part = o.downcast::<entities::Element>();
    let r = part
        .map(|e| &e.body)
        .or_else(|| o.downcast::<Reference>())
        .ok_or_else(entities::missing)?;
    if r.design != key.design || r.feature != key.feature {
        return Err(entities::missing());
    }
    let net = b.bodies().get(r.body).ok_or_else(entities::missing)?;
    let target = if let Some(e) = part {
        e.target(net.cage())?
    } else {
        Target::Body(net.serial())
    };
    Ok(Entity {
        target,
        occurrence: None,
    })
}
fn resolve_many(
    key: Reference,
    b: &TsplineBodies,
    items: &[ApiValue],
) -> DesignResult<Vec<Entity>> {
    items.iter().map(|v| resolve(key, b, v)).collect()
}
fn wrap_all(key: Reference, b: &TsplineBodies, items: Vec<Entity>) -> DesignResult<ApiValue> {
    let refs = items
        .into_iter()
        .map(|e| entities::handle(key, b, e))
        .collect::<DesignResult<Vec<_>>>()?;
    Ok(ApiValue::object_vector("Base", refs))
}
fn command(o: &ObjRef, args: &[ApiValue]) -> BindingResult<ApiValue> {
    let key = owner(o)?;
    let r = request(args[0].as_object().ok_or_else(error)?)?;
    let picks = r.picks.borrow();
    let corners = if r.kind == FACE {
        picks
            .iter()
            .map(|v| {
                match v
                    .as_object()
                    .and_then(|o| o.downcast::<entities::Element>())
                {
                    Some(_) => Ok(None),
                    None => arg::<Point3>(v).map(Some),
                }
            })
            .collect::<BindingResult<Vec<_>>>()?
    } else {
        vec![]
    };
    key.collection(true, |b| {
        let ok = |result| {
            set_result(result)?;
            Ok(ApiValue::Bool(true))
        };
        match r.kind {
            EDIT => {
                let mut input = r.edit.borrow().clone();
                input.entities = resolve_many(key, b, &picks)?;
                ok(b.manager().edit_form(&input))
            }
            SUBDIVIDE => {
                let mut input = r.split.borrow().clone();
                input.faces = resolve_many(key, b, &picks)?;
                ok(b.manager().subdivide(&input))
            }
            INSERT_POINT => insert_points(key, b, &r.points.borrow()),
            INSERT_EDGE => {
                let mut input = r.edge.borrow().clone();
                input.edges = resolve_many(key, b, &picks)?;
                let (created, err) = b.manager().insert_edge(&input);
                if let Some(e) = err {
                    return Err(convert(e));
                }
                wrap_all(key, b, created)
            }
            FACE => {
                let corners = corners
                    .iter()
                    .zip(picks.iter())
                    .map(|(point, v)| {
                        if let Some(p) = point {
                            return Ok(FaceCorner::Point(*p));
                        }
                        let Target::Vertex(id) = resolve(key, b, v)?.target else {
                            return Err(entities::missing());
                        };
                        Ok(FaceCorner::Vertex(id))
                    })
                    .collect::<DesignResult<Vec<_>>>()?;
                let input = FormAddFaceInput::new(corners).map_err(convert)?;
                let (result, err) = b.manager().add_face(&input);
                if let Some(e) = err {
                    return Err(convert(e));
                }
                Ok(ApiValue::Object(entities::handle(
                    key,
                    b,
                    result.ok_or_else(entities::missing)?,
                )?))
            }
            _ => unreachable!(),
        }
    })
}
fn manager() -> ClassDef {
    let mut members = vec![
        prop("parent", "cw.core.Base", |o| {
            let r = owner(o)?;
            access(None, |d| match r.feature {
                None => {
                    d.component_id(r.design)?;
                    Ok(value(d, T::Component(r.design)))
                }
                Some(k) if r.design == d.root_component_key() => Ok(item(d, Form(k))),
                _ => Err(entities::missing()),
            })
        }),
        method(
            "hasConsistentOrientation",
            vec![Param::new("faces", ParamType::Any)],
            "bool",
            |o, a| {
                let key = owner(o)?;
                let faces = list(&a[0])?;
                key.collection(false, |b| {
                    let faces = resolve_many(key, b, &faces)?;
                    b.manager()
                        .has_consistent_orientation(&faces)
                        .map(ApiValue::Bool)
                        .map_err(convert)
                })
            },
        ),
        method(
            "getRelatedEntities",
            vec![
                Param::new("entities", ParamType::Any),
                Param::new("relationshipType", ParamType::Int),
                Param::optional("transform", ParamType::Any, ApiValue::None),
            ],
            "list",
            |o, a| {
                let key = owner(o)?;
                let items = list(&a[0])?;
                let transform = a
                    .get(2)
                    .filter(|x| !matches!(x, ApiValue::None))
                    .map(arg::<Matrix4>)
                    .transpose()?;
                key.collection(false, |b| {
                    let refs = resolve_many(key, b, &items)?;
                    let result = b
                        .manager()
                        .get_related_entities_by_value(&refs, to_i32(&a[1]), transform.as_ref())
                        .map_err(convert)?;
                    wrap_all(key, b, result)
                })
            },
        ),
    ];
    for (name, kind, output) in [
        ("editForm", EDIT, "bool"),
        ("subdivide", SUBDIVIDE, "bool"),
        ("insertPoint", INSERT_POINT, "list"),
        ("insertEdge", INSERT_EDGE, "list"),
        ("addFace", FACE, "cw.fusion.TSplineFace"),
    ] {
        members.push(method(
            name,
            vec![Param::new("input", object(kind))],
            output,
            command,
        ));
    }
    class(MANAGER, Some(BASE), members)
}
fn selection(label: &'static str) -> MemberDef {
    prop_rw(
        label,
        "list",
        |o| Ok(ApiValue::List(request(o)?.picks.borrow().clone())),
        ParamType::Any,
        |o, v| {
            let r = request(o)?;
            *r.picks.borrow_mut() = checked_selection(r.kind, &v)?;
            Ok(())
        },
    )
}
macro_rules! boolean {
    ($state:ident,$name:literal,$field:ident) => {
        prop_rw(
            $name,
            "bool",
            |o| Ok(ApiValue::Bool(request(o)?.$state.borrow().$field)),
            ParamType::Bool,
            |o, v| {
                request(o)?.$state.borrow_mut().$field = v.as_bool();
                Ok(())
            },
        )
    };
}
macro_rules! number {
    ($state:ident,$name:literal,$field:ident) => {
        prop_rw(
            $name,
            "float",
            |o| Ok(ApiValue::Float(request(o)?.$state.borrow().$field)),
            ParamType::Float,
            |o, v| {
                request(o)?.$state.borrow_mut().$field = v.as_float();
                Ok(())
            },
        )
    };
}
fn checked(ok: bool) -> BindingResult<()> {
    if ok { Ok(()) } else { Err(error()) }
}
fn positive(v: &ApiValue) -> u32 {
    u32::try_from(v.as_int()).unwrap_or_default()
}
fn edit() -> ClassDef {
    class(
        EDIT,
        Some(BASE),
        vec![
            static_fn(
                "create",
                vec![
                    Param::new("entities", ParamType::Any),
                    Param::new("transform", object(Matrix4::CLASS)),
                ],
                "cw.fusion.EditFormInput",
                |a| make(EDIT, a),
            ),
            selection("entities"),
            prop_rw(
                "transform",
                "cw.core.Matrix3D",
                |o| Ok(wrap(request(o)?.edit.borrow().transform)),
                object(Matrix4::CLASS),
                |o, v| {
                    request(o)?.edit.borrow_mut().transform = arg::<Matrix4>(&v)?;
                    Ok(())
                },
            ),
            boolean!(edit, "isExtrude", is_extrude),
            boolean!(edit, "isMaintainCreases", is_maintain_creases),
            boolean!(edit, "isObjectSnap", is_object_snap),
            number!(edit, "offset", offset),
            prop_rw(
                "snapDirection",
                "cw.core.Matrix3D",
                |o| {
                    Ok(request(o)?
                        .edit
                        .borrow()
                        .snap_direction
                        .map_or(ApiValue::None, wrap))
                },
                ParamType::Any,
                |o, v| {
                    request(o)?.edit.borrow_mut().snap_direction = if v == ApiValue::None {
                        None
                    } else {
                        Some(arg::<Matrix4>(&v)?)
                    };
                    Ok(())
                },
            ),
            prop_rw(
                "isSoftModification",
                "bool",
                |o| {
                    Ok(ApiValue::Bool(
                        request(o)?.edit.borrow().is_soft_modification(),
                    ))
                },
                ParamType::Bool,
                |o, v| {
                    checked(
                        request(o)?
                            .edit
                            .borrow_mut()
                            .set_is_soft_modification(v.as_bool()),
                    )
                },
            ),
            prop_rw(
                "softModificationWeight",
                "float",
                |o| {
                    Ok(ApiValue::Float(
                        request(o)?.edit.borrow().soft_modification_weight,
                    ))
                },
                ParamType::Float,
                |o, v| {
                    checked(
                        request(o)?
                            .edit
                            .borrow_mut()
                            .set_soft_modification_weight(v.as_float()),
                    )
                },
            ),
            method(
                "setSoftModificationDistance",
                vec![Param::new("distance", ParamType::Float)],
                "bool",
                |o, a| {
                    Ok(ApiValue::Bool(
                        request(o)?
                            .edit
                            .borrow_mut()
                            .set_soft_modification_distance(a[0].as_float()),
                    ))
                },
            ),
            method(
                "setSoftModificationFaceCount",
                vec![Param::new("faceCount", ParamType::Int)],
                "bool",
                |o, a| {
                    Ok(ApiValue::Bool(
                        request(o)?
                            .edit
                            .borrow_mut()
                            .set_soft_modification_face_count(positive(&a[0])),
                    ))
                },
            ),
            method(
                "setSoftModificationRectangularFaceCount",
                vec![
                    Param::new("lengthFaceCount", ParamType::Int),
                    Param::new("widthFaceCount", ParamType::Int),
                ],
                "bool",
                |o, a| {
                    Ok(ApiValue::Bool(
                        request(o)?
                            .edit
                            .borrow_mut()
                            .set_soft_modification_rectangular_face_count(
                                positive(&a[0]),
                                positive(&a[1]),
                            ),
                    ))
                },
            ),
        ],
    )
}
macro_rules! split_count {
    ($name:literal,$field:ident,$set:ident) => {
        prop_rw(
            $name,
            "int",
            |o| Ok(ApiValue::Int(request(o)?.split.borrow().$field.into())),
            ParamType::Int,
            |o, v| checked(request(o)?.split.borrow_mut().$set(positive(&v))),
        )
    };
}

fn enum_class(class_type: &'static str, values: Vec<(&'static str, i64)>) -> ClassDef {
    ClassDef {
        class_type,
        base: None,
        kind: ClassKind::Enum(values),
        members: vec![],
    }
}
pub(super) fn classes() -> Vec<ClassDef> {
    vec![
        enum_class(
            "cw::fusion::FormInsertionModes",
            vec![
                ("SimpleFormInsertionMode", 0),
                ("ExactFormInsertionMode", 1),
            ],
        ),
        enum_class(
            "cw::fusion::FormEdgeInsertionSides",
            vec![
                ("SingleFormEdgeInsertionSide", 0),
                ("BothFormEdgeInsertionSide", 1),
            ],
        ),
        manager(),
        points(),
        edit(),
        class(
            SUBDIVIDE,
            Some(BASE),
            vec![
                static_fn(
                    "create",
                    vec![
                        Param::new("faces", ParamType::Any),
                        Param::new("lengthFaceCount", ParamType::Int),
                        Param::new("widthFaceCount", ParamType::Int),
                    ],
                    "cw.fusion.FormSubdivideInput",
                    |a| make(SUBDIVIDE, a),
                ),
                selection("faces"),
                split_count!("lengthFaceCount", length_face_count, set_length_face_count),
                split_count!("widthFaceCount", width_face_count, set_width_face_count),
                boolean!(split, "isObjectSnap", is_object_snap),
                number!(split, "offset", offset),
                prop_rw(
                    "insertionMode",
                    "int",
                    |o| {
                        Ok(ApiValue::Int(
                            request(o)?.split.borrow().insertion_mode.raw().into(),
                        ))
                    },
                    ParamType::Int,
                    |o, v| {
                        request(o)?.split.borrow_mut().insertion_mode =
                            cw_tspline::FormInsertionMode::try_from_raw(to_i32(&v))
                                .ok_or_else(error)?;
                        Ok(())
                    },
                ),
            ],
        ),
        class(
            INSERT_EDGE,
            Some(BASE),
            vec![
                static_fn(
                    "create",
                    vec![
                        Param::new("edges", ParamType::Any),
                        Param::new("distance", ParamType::Float),
                    ],
                    "cw.fusion.FormInsertEdgeInput",
                    |a| make(INSERT_EDGE, a),
                ),
                selection("edges"),
                number!(edge, "distance", distance),
                number!(edge, "offset", offset),
                boolean!(edge, "isObjectSnap", is_object_snap),
                prop_rw(
                    "insertionMode",
                    "int",
                    |o| {
                        Ok(ApiValue::Int(
                            request(o)?.edge.borrow().insertion_mode.raw().into(),
                        ))
                    },
                    ParamType::Int,
                    |o, v| {
                        checked(
                            request(o)?
                                .edge
                                .borrow_mut()
                                .set_insertion_mode_value(to_i32(&v)),
                        )
                    },
                ),
                prop_rw(
                    "insertionSide",
                    "int",
                    |o| {
                        Ok(ApiValue::Int(
                            request(o)?.edge.borrow().insertion_side.raw().into(),
                        ))
                    },
                    ParamType::Int,
                    |o, v| {
                        checked(
                            request(o)?
                                .edge
                                .borrow_mut()
                                .set_insertion_side_value(to_i32(&v)),
                        )
                    },
                ),
            ],
        ),
        class(
            FACE,
            Some(BASE),
            vec![
                static_fn(
                    "create",
                    vec![Param::new("corners", ParamType::Any)],
                    "cw.fusion.FormAddFaceInput",
                    |a| make(FACE, a),
                ),
                selection("corners"),
            ],
        ),
    ]
}
enum Location {
    Vertex(ApiValue),
    Fraction(ApiValue, f64),
    Point(ApiValue, Point3),
}
#[derive(Default)]
struct Points {
    locations: Vec<Location>,
    parallel: Option<ApiValue>,
    mode: cw_tspline::FormInsertionMode,
    is_object_snap: bool,
    offset: f64,
}
fn insert_points(key: Reference, b: &mut TsplineBodies, points: &Points) -> DesignResult<ApiValue> {
    let mut input = cw_tspline::FormInsertPointInput::new();
    input.set_insertion_mode(points.mode);
    input.is_object_snap = points.is_object_snap;
    input.offset = points.offset;
    for loc in &points.locations {
        let result = match loc {
            Location::Vertex(v) => {
                let e = resolve(key, b, v)?;
                input.add_vertex(&b.manager(), &e)
            }
            Location::Fraction(v, t) => {
                let e = resolve(key, b, v)?;
                input.add_edge_point_at_fraction(&b.manager(), &e, *t)
            }
            Location::Point(v, p) => {
                let e = resolve(key, b, v)?;
                input.add_edge_point(&b.manager(), &e, *p)
            }
        };
        set_result(result)?;
    }
    if let Some(edge) = &points.parallel {
        let e = resolve(key, b, edge)?;
        set_result(input.set_parallel_edge(&b.manager(), &e))?;
    }
    let (created, err) = b.manager().insert_point(&input);
    if let Some(e) = err {
        return Err(convert(e));
    }
    wrap_all(key, b, created)
}
fn points() -> ClassDef {
    let edge = || Param::new("edge", object("cw::fusion::TSplineEdge"));
    class(
        INSERT_POINT,
        Some(BASE),
        vec![
            static_fn("create", vec![], "cw.fusion.FormInsertPointInput", |a| {
                make(INSERT_POINT, a)
            }),
            prop_rw(
                "parallelEdge",
                "cw.fusion.TSplineEdge",
                |o| {
                    Ok(request(o)?
                        .points
                        .borrow()
                        .parallel
                        .clone()
                        .unwrap_or(ApiValue::None))
                },
                object("cw::fusion::TSplineEdge"),
                |o, v| {
                    request(o)?.points.borrow_mut().parallel = Some(v);
                    Ok(())
                },
            ),
            prop_rw(
                "insertionMode",
                "int",
                |o| Ok(ApiValue::Int(request(o)?.points.borrow().mode.raw().into())),
                ParamType::Int,
                |o, v| {
                    request(o)?.points.borrow_mut().mode =
                        cw_tspline::FormInsertionMode::try_from_raw(to_i32(&v))
                            .ok_or_else(error)?;
                    Ok(())
                },
            ),
            boolean!(points, "isObjectSnap", is_object_snap),
            number!(points, "offset", offset),
            method(
                "addVertex",
                vec![Param::new("vertex", object("cw::fusion::TSplineVertex"))],
                "bool",
                |o, a| {
                    request(o)?
                        .points
                        .borrow_mut()
                        .locations
                        .push(Location::Vertex(a[0].clone()));
                    Ok(ApiValue::Bool(true))
                },
            ),
            method(
                "addEdgePointAtFraction",
                vec![edge(), Param::new("parameterFraction", ParamType::Float)],
                "bool",
                |o, a| {
                    let t = a[1].as_float();
                    if !(t > 1e-6 && t < 0.999999) {
                        return Err(error());
                    }
                    request(o)?
                        .points
                        .borrow_mut()
                        .locations
                        .push(Location::Fraction(a[0].clone(), t));
                    Ok(ApiValue::Bool(true))
                },
            ),
            method(
                "addEdgePoint",
                vec![edge(), Param::new("pointOnEdge", object(Point3::CLASS))],
                "bool",
                |o, a| {
                    let p = arg::<Point3>(&a[1])?;
                    request(o)?
                        .points
                        .borrow_mut()
                        .locations
                        .push(Location::Point(a[0].clone(), p));
                    Ok(ApiValue::Bool(true))
                },
            ),
        ],
    )
}
