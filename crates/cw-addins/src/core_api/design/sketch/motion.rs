use super::*;
use crate::core_api::geometry::wrap;
use cw_design::{geometry::FeatureGeometry, types::BodyKey};
use cw_math::Matrix4;

pub(super) const MOVE_LIST: &str = "cw::fusion::MoveFeatures";
pub(super) const MOVE: &str = "cw::fusion::MoveFeature";
const INPUT: &str = "cw::fusion::MoveFeatureInput";
const DEF: &str = "cw::fusion::MoveFeatureDefinition";
const FREE: &str = "cw::fusion::MoveFeatureFreeMoveDefinition";
const XYZ: &str = "cw::fusion::MoveFeatureTranslateXYZDefinition";
const LINEAR: &str = "cw::fusion::MoveFeatureTranslateAlongEntityDefinition";
const ROTATE: &str = "cw::fusion::MoveFeatureRotateDefinition";
const VALUE: &str = "cw::core::ValueInput";

enum Motion {
    Free(Matrix4),
    Xyz([String; 3], bool),
    Axis(Item, String, bool),
    Between(Item, Item),
    To(Item, [String; 3]),
}
struct Request {
    owner: ComponentKey,
    entities: RefCell<ObjRef>,
    motion: RefCell<Option<Motion>>,
}
impl ApiObject for Request {
    fn object_type(&self) -> String {
        INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        selected(&self.entities.borrow())
            .is_ok_and(|keys| access(None, |d| combine::resolve(d, self.owner, &keys)).is_ok())
    }
}
fn request(o: &ObjRef) -> BindingResult<&Request> {
    downcast(o, INPUT)
}

pub(super) fn selected(o: &ObjRef) -> BindingResult<Vec<BodyKey>> {
    let objects = downcast::<ObjectCollectionObject>(o, OBJECT_COLLECTION)?.items();
    if objects.is_empty() {
        return Err(BindingError::Runtime("select one or more solids".into()));
    }
    objects.iter().map(combine::body).collect()
}
pub(super) fn inputs(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(ApiValue::Object(r.entities.borrow().clone()));
    }
    on(o, |d, s| {
        let k = s.entry().expect("body feature");
        let refs = d
            .feature_input_bodies(k)?
            .into_iter()
            .map(|k| ObjRef::new(Handle(d.root_component_key(), T::Body(k))))
            .collect();
        Ok(ApiValue::Object(ObjRef::new(
            ObjectCollectionObject::read_only(refs),
        )))
    })
}

fn free(v: &ApiValue) -> BindingResult<Motion> {
    let matrix = arg::<Matrix4>(v)?;
    let m = matrix.as_array();
    let t = cw_features::r#move::MoveTransform::from_rows(std::array::from_fn(|i| {
        std::array::from_fn(|j| m[4 * i + j])
    }));
    if !m.iter().all(|x| x.is_finite()) || !t.is_orthogonal() || m[12..] != [0., 0., 0., 1.] {
        return Err(BindingError::Runtime(
            "expected a rigid rotation and translation".into(),
        ));
    }
    Ok(Motion::Free(matrix))
}
fn lengths(a: &[ApiValue]) -> BindingResult<[String; 3]> {
    Ok([
        paths::expression(&a[0], "cm")?,
        paths::expression(&a[1], "cm")?,
        paths::expression(&a[2], "cm")?,
    ])
}
fn point_at(d: &Design, c: ComponentKey, p: Item) -> DesignResult<[f64; 3]> {
    let Point(k, id) = p else {
        return Err(cw_design::DesignError::bad_call("expected a sketch point"));
    };
    if !d.component_entries(c)?.contains(&k) {
        return Err(cw_design::DesignError::bad_call("foreign point"));
    }
    d.sketch_to_model(k, d.sketch_point(k, id)?.geometry().as_array())
}
fn create(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let entities = a[0].as_object().ok_or_else(invalid)?;
    let keys = selected(entities)?;
    let motion = a.get(1).map(free).transpose()?;
    on(o, |d, s| {
        let Moves(c) = s else { unreachable!() };
        combine::resolve(d, c, &keys)?;
        Ok(ApiValue::Object(ObjRef::new(Request {
            owner: c,
            entities: RefCell::new(entities.clone()),
            motion: RefCell::new(motion),
        })))
    })
}
fn submit(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let r = request(a[0].as_object().ok_or_else(invalid)?)?;
    let keys = selected(&r.entities.borrow())?;
    on(o, |d, s| {
        let Moves(c) = s else { unreachable!() };
        active(d, c)?;
        if c != r.owner {
            return Err(cw_design::DesignError::bad_call("foreign move definition"));
        }
        let ids = combine::resolve(d, c, &keys)?;
        let motion = r.motion.borrow();
        let Some(def) = motion.as_ref() else {
            return Err(cw_design::DesignError::bad_call(
                "define a move before submitting it",
            ));
        };
        let key = match def {
            Motion::Free(m) => d.add_move_bodies(&ids, m.as_array(), false)?,
            Motion::Xyz(v, space) => {
                d.translate_bodies(&ids, v.each_ref().map(String::as_str), *space)?
            }
            Motion::Axis(entity, amount, rotate) => {
                d.move_on_axis(&ids, revolve::resolve(d, c, *entity)?, amount, *rotate)?
            }
            Motion::Between(_, _) | Motion::To(_, _) => {
                let (p, q) = match def {
                    Motion::Between(a, b) => (point_at(d, c, *a)?, point_at(d, c, *b)?),
                    Motion::To(origin, v) => (
                        point_at(d, c, *origin)?,
                        [
                            d.evaluate_expression(&v[0], "cm")?,
                            d.evaluate_expression(&v[1], "cm")?,
                            d.evaluate_expression(&v[2], "cm")?,
                        ],
                    ),
                    _ => unreachable!(),
                };
                let matrix = Matrix4::from_translation(cw_math::Vector3::new(
                    q[0] - p[0],
                    q[1] - p[1],
                    q[2] - p[2],
                ));
                d.add_move_bodies(&ids, matrix.as_array(), false)?
            }
        };
        Ok(item(d, Move(key)))
    })
}
macro_rules! define {
    ($name:literal, $params:expr, |$args:ident|$body:expr) => {
        method($name, $params, "bool", |o, $args| {
            let def: BindingResult<Motion> = $body;
            request(o)?.motion.replace(Some(def?));
            Ok(ApiValue::Bool(true))
        })
    };
}
fn offsets() -> Vec<Param> {
    let mut a = ["xDistance", "yDistance", "zDistance"]
        .map(|n| Param::new(n, object(VALUE)))
        .to_vec();
    a.push(Param::new("isDesignSpace", ParamType::Bool));
    a
}

#[derive(Debug)]
struct Definition(ComponentKey, EntryKey, &'static str);
impl ApiObject for Definition {
    fn object_type(&self) -> String {
        self.2.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.0), |d| Ok(d.entry_kind(self.1).is_some())).unwrap_or(false)
    }
}
fn definition<R>(
    o: &ObjRef,
    read: impl FnOnce(&mut Design, EntryKey) -> DesignResult<R>,
) -> BindingResult<R> {
    let q = downcast::<Definition>(o, DEF)?;
    access(Some(q.0), |d| read(d, q.1))
}
fn parameter(o: &ObjRef, role: &str) -> BindingResult<ApiValue> {
    definition(o, |d, k| {
        for p in d.entry_parameters(k) {
            if d.parameter_role(p)?.as_deref() == Some(role) {
                return Ok(value(d, T::Parameter(p, false)));
            }
        }
        Ok(ApiValue::None)
    })
}
fn get_matrix(d: &mut Design, k: EntryKey) -> DesignResult<ApiValue> {
    let Some(FeatureGeometry::MoveBodies { matrix, .. }) = d.feature_geometry(k)? else {
        return Ok(ApiValue::None);
    };
    let matrix = Matrix4::from_array(&matrix)
        .map_err(|_| cw_design::DesignError::bad_call("invalid move matrix"))?;
    Ok(wrap(matrix))
}
pub(super) fn classes() -> Vec<ClassDef> {
    let mut list = collection_members("cw.fusion.MoveFeature");
    list.extend([
        method(
            "createInput2",
            vec![Param::new("inputEntities", object(OBJECT_COLLECTION))],
            "cw.fusion.MoveFeatureInput",
            create,
        ),
        method(
            "createInput",
            vec![
                Param::new("inputEntities", object(OBJECT_COLLECTION)),
                Param::new("transform", object(Matrix4::CLASS)),
            ],
            "cw.fusion.MoveFeatureInput",
            create,
        ),
        method(
            "add",
            vec![Param::new("input", object(INPUT))],
            "cw.fusion.MoveFeature",
            submit,
        ),
    ]);
    let mut position = offsets();
    position.insert(0, Param::new("point", object(BASE)));
    vec![
        class(MOVE_LIST, Some(BASE), list),
        class(
            INPUT,
            Some(BASE),
            vec![
                prop_rw(
                    "inputEntities",
                    "cw.core.ObjectCollection",
                    inputs,
                    object(OBJECT_COLLECTION),
                    |o, v| {
                        let entities = v.as_object().ok_or_else(invalid)?;
                        let keys = selected(entities)?;
                        let r = request(o)?;
                        access(None, |d| combine::resolve(d, r.owner, &keys))?;
                        r.entities.replace(entities.clone());
                        Ok(())
                    },
                ),
                define!(
                    "defineAsFreeMove",
                    vec![Param::new("transform", object(Matrix4::CLASS))],
                    |a| free(&a[0])
                ),
                define!("defineAsTranslateXYZ", offsets(), |a| Ok(Motion::Xyz(
                    lengths(a)?,
                    a[3].as_bool()
                ))),
                define!(
                    "defineAsTranslateAlongEntity",
                    vec![
                        Param::new("linearEntity", object(BASE)),
                        Param::new("distance", object(VALUE))
                    ],
                    |a| Ok(Motion::Axis(
                        input(&a[0])?,
                        paths::expression(&a[1], "cm")?,
                        false
                    ))
                ),
                define!(
                    "defineAsRotate",
                    vec![
                        Param::new("axisEntity", object(BASE)),
                        Param::new("angle", object(VALUE))
                    ],
                    |a| Ok(Motion::Axis(
                        input(&a[0])?,
                        paths::expression(&a[1], "rad")?,
                        true
                    ))
                ),
                define!(
                    "defineAsPointToPoint",
                    vec![
                        Param::new("originPoint", object(BASE)),
                        Param::new("targetPoint", object(BASE))
                    ],
                    |a| Ok(Motion::Between(input(&a[0])?, input(&a[1])?))
                ),
                define!("defineAsPointToPosition", position, |a| Ok(Motion::To(
                    input(&a[0])?,
                    lengths(&a[1..])?
                ))),
            ],
        ),
        class(
            MOVE,
            Some(BASE),
            vec![
                entry_name(),
                prop("inputEntities", "cw.core.ObjectCollection", inputs),
                prop("bodies", "cw.fusion.BRepBodies", |o| {
                    on(o, |d, s| {
                        let Move(k) = s else { unreachable!() };
                        Ok(item(d, Results(k)))
                    })
                }),
                prop("transform", "cw.core.Matrix3D", |o| {
                    on(o, |d, s| {
                        let Move(k) = s else { unreachable!() };
                        get_matrix(d, k)
                    })
                }),
                prop("definition", "cw.fusion.MoveFeatureDefinition", |o| {
                    on(o, |d, s| {
                        let Move(k) = s else { unreachable!() };
                        let kind = match d.feature_geometry(k)? {
                            Some(FeatureGeometry::TranslateBodies { .. }) => XYZ,
                            Some(FeatureGeometry::MoveBodies { .. }) => FREE,
                            Some(FeatureGeometry::AxisMove { rotate: true, .. }) => ROTATE,
                            Some(FeatureGeometry::AxisMove { rotate: false, .. }) => LINEAR,
                            _ => return Ok(ApiValue::None),
                        };
                        Ok(ApiValue::Object(ObjRef::new(Definition(
                            d.root_component_key(),
                            k,
                            kind,
                        ))))
                    })
                }),
            ],
        ),
        class(
            DEF,
            Some(BASE),
            vec![prop("parentMoveFeature", "cw.fusion.MoveFeature", |o| {
                definition(o, |d, k| Ok(item(d, Move(k))))
            })],
        ),
        class(
            FREE,
            Some(DEF),
            vec![prop("transform", "cw.core.Matrix3D", |o| {
                definition(o, get_matrix)
            })],
        ),
        class(
            XYZ,
            Some(DEF),
            vec![
                prop("xDistance", "cw.fusion.ModelParameter", |o| {
                    parameter(o, "TranslateX")
                }),
                prop("yDistance", "cw.fusion.ModelParameter", |o| {
                    parameter(o, "TranslateY")
                }),
                prop("zDistance", "cw.fusion.ModelParameter", |o| {
                    parameter(o, "TranslateZ")
                }),
                prop("isDesignSpace", "bool", |o| {
                    definition(o, |d, k| {
                        Ok(ApiValue::Bool(matches!(
                            d.feature_geometry(k)?,
                            Some(FeatureGeometry::TranslateBodies {
                                design_space: true,
                                ..
                            })
                        )))
                    })
                }),
            ],
        ),
        class(
            ROTATE,
            Some(DEF),
            vec![prop("angle", "cw.fusion.ModelParameter", |o| {
                parameter(o, "RotateAngle")
            })],
        ),
        class(
            LINEAR,
            Some(DEF),
            vec![prop("distance", "cw.fusion.ModelParameter", |o| {
                parameter(o, "TranslateDistance")
            })],
        ),
    ]
}
