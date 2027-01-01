use super::*;
use cw_design::geometry::{BodyPattern, FeatureGeometry};
use std::cell::Cell;

pub(super) const CIRC_LIST: &str = "cw::fusion::CircularPatternFeatures";
pub(super) const CIRC: &str = "cw::fusion::CircularPatternFeature";
pub(super) const RECT_LIST: &str = "cw::fusion::RectangularPatternFeatures";
pub(super) const RECT: &str = "cw::fusion::RectangularPatternFeature";
pub(super) const MIRROR_LIST: &str = "cw::fusion::MirrorFeatures";
pub(super) const MIRROR: &str = "cw::fusion::MirrorFeature";
const RADIAL: &str = "cw::fusion::CircularPatternFeatureInput";
const GRID: &str = "cw::fusion::RectangularPatternFeatureInput";
const REFLECT: &str = "cw::fusion::MirrorFeatureInput";
const VALUE: &str = "cw::core::ValueInput";
const ELEMENTS: &str = "cw::fusion::PatternElements";
const ELEMENT: &str = "cw::fusion::PatternElement";

struct Request {
    class: &'static str,
    component: ComponentKey,
    seeds: RefCell<ObjRef>,
    directions: RefCell<[ApiValue; 2]>,
    parameters: RefCell<[ValueInput; 4]>,
    symmetric: [Cell<bool>; 2],
    spacing: Cell<bool>,
    combine: Cell<bool>,
}
impl ApiObject for Request {
    fn object_type(&self) -> String {
        self.class.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        let Ok(keys) = motion::selected(&self.seeds.borrow()) else {
            return false;
        };
        access(None, |d| combine::resolve(d, self.component, &keys)).is_ok()
    }
}
fn request(o: &ObjRef) -> BindingResult<&Request> {
    downcast(o, "pattern input")
}
fn distance_type(v: &ApiValue) -> BindingResult<bool> {
    match v.as_int() {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(BindingError::Runtime("unknown distance type".into())),
    }
}
fn create(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let seeds = a[0].as_object().ok_or_else(invalid)?;
    let keys = motion::selected(seeds)?;
    let (owner, class) = on(o, |d, s| {
        let (c, class) = match s {
            Radials(c) => (c, RADIAL),
            Grids(c) => (c, GRID),
            Mirrors(c) => (c, REFLECT),
            _ => unreachable!(),
        };
        combine::resolve(d, c, &keys)?;
        Ok((c, class))
    })?;
    let r = Request {
        class,
        component: owner,
        seeds: RefCell::new(seeds.clone()),
        directions: RefCell::new([a[1].clone(), ApiValue::None]),
        parameters: RefCell::new([
            ValueInput::Real(3.),
            ValueInput::Real(1.),
            ValueInput::Real(std::f64::consts::TAU),
            ValueInput::Real(0.),
        ]),
        symmetric: [Cell::new(false), Cell::new(false)],
        spacing: Cell::new(false),
        combine: Cell::new(false),
    };
    if class == REFLECT {
        planes::key(&a[1])?;
    } else {
        direction(&a[1], owner)?;
    }
    if class == GRID {
        r.parameters.borrow_mut()[0] = paths::scalar(&a[2])?;
        r.parameters.borrow_mut()[2] = paths::scalar(&a[3])?;
        r.spacing.set(distance_type(&a[4])?);
    }
    Ok(ApiValue::Object(ObjRef::new(r)))
}

fn direction(v: &ApiValue, c: ComponentKey) -> BindingResult<([f64; 3], [f64; 3])> {
    let entity = input(v)?;
    access(None, |d| match revolve::resolve(d, c, entity)? {
        cw_design::RevolveAxisInput::Fixed(origin, axis) => Ok((origin, axis)),
        cw_design::RevolveAxisInput::Line(k, i) => d.sketch_line_axis(k, i),
    })
}
fn add(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let r = request(a[0].as_object().ok_or_else(invalid)?)?;
    let keys = motion::selected(&r.seeds.borrow())?;
    let c = r.component;
    let axes = r.directions.borrow();
    let values = r.parameters.borrow();
    let mut expr = Vec::new();
    let layout = match r.class {
        RADIAL => {
            let (origin, axis) = direction(&axes[0], c)?;
            expr.extend([
                paths::text_value(&values[0], ""),
                paths::text_value(&values[2], "rad"),
            ]);
            BodyPattern::Circular {
                origin,
                axis,
                symmetric: r.symmetric[0].get(),
            }
        }
        GRID => {
            let first = direction(&axes[0], c)?.1;
            let second = if matches!(axes[1], ApiValue::None) {
                [0.; 3]
            } else {
                direction(&axes[1], c)?.1
            };
            expr.extend(
                values
                    .iter()
                    .enumerate()
                    .map(|(i, q)| paths::text_value(q, if i < 2 { "" } else { "cm" })),
            );
            BodyPattern::Rectangular {
                directions: [first, second],
                spacing: r.spacing.get(),
                symmetric: [r.symmetric[0].get(), r.symmetric[1].get()],
            }
        }
        _ => {
            let key = planes::key(&axes[0])?;
            let frame = access(None, |d| d.construction_plane_geometry(&key))?;
            BodyPattern::Reflection {
                origin: frame.origin,
                normal: frame.normal(),
                combine: r.combine.get(),
            }
        }
    };
    let guides = axes
        .iter()
        .take_while(|q| !matches!(q, ApiValue::None))
        .map(|v| {
            use cw_design::PatternInput;
            if r.class == REFLECT {
                return Ok(Some(PatternInput::Construction(planes::key(v)?)));
            }
            let selected = input(v)?;
            access(None, |d| {
                let link = match selected {
                    Axis(owner, kind) if owner == c => {
                        PatternInput::Construction(d.origin_construction(owner, kind)?)
                    }
                    Curve(k, id, CurveKind::Line) => PatternInput::Line(k, curve(d, k, id)?.0),
                    _ => {
                        return Err(cw_design::DesignError::bad_call(
                            "invalid pattern reference",
                        ));
                    }
                };
                Ok(Some(link))
            })
        })
        .collect::<BindingResult<Vec<_>>>()?;
    on(o, |d, s| {
        let (owner, class, wrap): (ComponentKey, _, fn(EntryKey) -> Item) = match s {
            Radials(c) => (c, RADIAL, Radial),
            Grids(c) => (c, GRID, Grid),
            Mirrors(c) => (c, REFLECT, Mirror),
            _ => unreachable!(),
        };
        active(d, owner)?;
        if c != owner || r.class != class {
            return Err(cw_design::DesignError::bad_call("foreign pattern input"));
        }
        let ids = combine::resolve(d, c, &keys)?;
        let expressions = expr.iter().map(String::as_str).collect::<Vec<_>>();
        let feature = d.pattern_bodies_with_guides(&ids, layout, &expressions, &[], &guides)?;
        Ok(item(d, wrap(feature)))
    })
}

fn selection(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(ApiValue::Object(r.seeds.borrow().clone()));
    }
    motion::inputs(o)
}
fn field(o: &ObjRef, i: usize) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(ApiValue::Object(ObjRef::new(Input(
            r.parameters.borrow()[i].clone(),
        ))));
    }
    on(o, |d, s| {
        let role = match s {
            Radial(_) => ["countU", "countV", "TotalAngle", ""][i],
            Grid(_) => ["countU", "CountV", "uSpaceDistance", "vSpaceDistance"][i],
            _ => unreachable!(),
        };
        for param in d.entry_parameters(s.entry().expect("pattern")) {
            if d.parameter_role(param)?.as_deref() == Some(role) {
                return Ok(value(d, T::Parameter(param, false)));
            }
        }
        Ok(ApiValue::None)
    })
}
fn symmetric(o: &ObjRef, i: usize) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(ApiValue::Bool(r.symmetric[i].get()));
    }
    on(o, |d, s| {
        let state = match d.feature_geometry(s.entry().expect("pattern"))? {
            Some(FeatureGeometry::BodyPattern {
                layout: BodyPattern::Circular { symmetric, .. },
                ..
            }) => symmetric,
            Some(FeatureGeometry::BodyPattern {
                layout: BodyPattern::Rectangular { symmetric, .. },
                ..
            }) => symmetric[i],
            _ => false,
        };
        Ok(ApiValue::Bool(state))
    })
}
fn distance_mode(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(ApiValue::Int(r.spacing.get().into()));
    }
    on(o, |d, s| {
        let Grid(k) = s else { unreachable!() };
        let spacing = matches!(
            d.feature_geometry(k)?,
            Some(FeatureGeometry::BodyPattern {
                layout: BodyPattern::Rectangular { spacing: true, .. },
                ..
            })
        );
        Ok(ApiValue::Int(spacing.into()))
    })
}
fn combine_results(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(ApiValue::Bool(r.combine.get()));
    }
    on(o, |d, s| {
        let Mirror(k) = s else { unreachable!() };
        Ok(ApiValue::Bool(matches!(
            d.feature_geometry(k)?,
            Some(FeatureGeometry::BodyPattern {
                layout: BodyPattern::Reflection { combine: true, .. },
                ..
            })
        )))
    })
}
fn disabled(d: &Design, key: EntryKey) -> DesignResult<Vec<usize>> {
    let Some(FeatureGeometry::BodyPattern { suppressed, .. }) = d.feature_geometry(key)? else {
        return Err(cw_design::DesignError::bad_call("missing pattern"));
    };
    Ok(suppressed)
}
fn suppression() -> MemberDef {
    prop_rw(
        "suppressedElementsIds",
        "int[]",
        |o| {
            on(o, |d, s| {
                let ids = disabled(d, s.entry().expect("pattern"))?;
                Ok(ApiValue::List(
                    ids.into_iter().map(|i| ApiValue::Int(i as i64)).collect(),
                ))
            })
        },
        ParamType::Any,
        |o, v| {
            let items = match v {
                ApiValue::List(items) | ApiValue::Vector(VectorValue { items, .. }) => items,
                _ => return Err(BindingError::Type("expected element ids".into())),
            };
            let ids: Vec<_> = items
                .into_iter()
                .map(|v| {
                    if let ApiValue::Int(id) = v
                        && let Ok(i) = usize::try_from(id)
                    {
                        return Ok(i);
                    }
                    Err(BindingError::Type(
                        "expected a nonnegative element id".into(),
                    ))
                })
                .collect::<BindingResult<_>>()?;
            on(o, |d, s| {
                d.suppress_pattern_elements(s.entry().expect("pattern"), &ids)
                    .map(drop)
            })
        },
    )
}

#[derive(Debug, PartialEq, Eq)]
struct Element(ComponentKey, Item, Option<usize>);
impl ApiObject for Element {
    fn object_type(&self) -> String {
        if self.2.is_none() { ELEMENTS } else { ELEMENT }.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>() == Some(self)
    }
    fn is_valid(&self) -> bool {
        element(self, |d, k, _, i| {
            Ok(d.body_pattern_matrices(k)?.len() > i.unwrap_or(0))
        })
        .unwrap_or(false)
    }
}
fn element<R>(
    q: &Element,
    f: impl FnOnce(&mut Design, EntryKey, Item, Option<usize>) -> DesignResult<R>,
) -> BindingResult<R> {
    access(Some(q.0), |d| f(d, q.1.entry().expect("pattern"), q.1, q.2))
}
fn each<R>(
    o: &ObjRef,
    f: impl FnOnce(&mut Design, EntryKey, Item, Option<usize>) -> DesignResult<R>,
) -> BindingResult<R> {
    element(downcast(o, "pattern element")?, f)
}
fn result() -> MemberDef {
    prop("bodies", "cw.fusion.BRepBodies", |o| {
        on(o, |d, s| Ok(item(d, Results(s.entry().expect("pattern")))))
    })
}
fn elements() -> [ClassDef; 2] {
    [
        class(
            ELEMENTS,
            Some(BASE),
            vec![
                prop("count", "int", |o| {
                    each(o, |d, k, _, _| {
                        Ok(ApiValue::Int(d.body_pattern_matrices(k)?.len() as i64))
                    })
                }),
                method(
                    "item",
                    vec![Param::new("index", ParamType::Int)],
                    "cw.fusion.PatternElement",
                    |o, a| {
                        each(o, |d, k, s, _| {
                            let n = d.body_pattern_matrices(k)?.len();
                            Ok(index_of(&a[0])
                                .filter(|&i| i < n)
                                .map_or(ApiValue::None, |i| {
                                    ApiValue::Object(ObjRef::new(Element(
                                        d.root_component_key(),
                                        s,
                                        Some(i),
                                    )))
                                }))
                        })
                    },
                ),
            ],
        ),
        class(
            ELEMENT,
            Some(BASE),
            vec![
                prop("id", "int", |o| {
                    each(o, |_, _, _, i| Ok(ApiValue::Int(i.unwrap() as i64)))
                }),
                prop("parentFeature", "cw.core.Base", |o| {
                    each(o, |d, _, s, _| Ok(item(d, s)))
                }),
                prop("transform", "cw.core.Matrix3D", |o| {
                    each(o, |d, k, _, i| {
                        Ok(d.body_pattern_matrices(k)?
                            .get(i.unwrap())
                            .copied()
                            .map_or(ApiValue::None, crate::core_api::geometry::wrap))
                    })
                }),
                prop_rw(
                    "isSuppressed",
                    "bool",
                    |o| {
                        each(o, |d, k, _, i| {
                            Ok(ApiValue::Bool(disabled(d, k)?.contains(&i.unwrap())))
                        })
                    },
                    ParamType::Bool,
                    |o, v| {
                        each(o, |d, k, _, i| {
                            let id = i.unwrap();
                            let mut ids = disabled(d, k)?;
                            ids.retain(|&i| i != id);
                            if v.as_bool() {
                                ids.push(id);
                            }
                            d.suppress_pattern_elements(k, &ids).map(drop)
                        })
                    },
                ),
            ],
        ),
    ]
}
fn list(
    ty: &'static str,
    name: &'static str,
    input_ty: &'static str,
    specs: Vec<Param>,
) -> ClassDef {
    let mut members = collection_members(ty);
    members.extend([
        method("createInput", specs, "cw.core.Base", create),
        method("add", vec![Param::new("input", object(input_ty))], ty, add),
    ]);
    class(name, Some(BASE), members)
}
fn base_input() -> Vec<MemberDef> {
    vec![prop_rw(
        "inputEntities",
        "cw.core.ObjectCollection",
        selection,
        object(OBJECT_COLLECTION),
        |o, v| {
            let entries = v.as_object().ok_or_else(invalid)?;
            let keys = motion::selected(entries)?;
            let r = request(o)?;
            access(None, |d| combine::resolve(d, r.component, &keys))?;
            r.seeds.replace(entries.clone());
            Ok(())
        },
    )]
}
fn base_feature() -> Vec<MemberDef> {
    vec![
        entry_name(),
        result(),
        prop("inputEntities", "cw.core.ObjectCollection", selection),
        prop("patternElements", "cw.fusion.PatternElements", |o| {
            on(o, |d, s| {
                Ok(ApiValue::Object(ObjRef::new(Element(
                    d.root_component_key(),
                    s,
                    None,
                ))))
            })
        }),
        prop("patternEntityType", "int", |_| Ok(ApiValue::Int(2))),
    ]
}
macro_rules! setting {
    ($input:ident,$feature:ident,$api:literal,$slot:literal) => {
        $input.push(prop_rw(
            $api,
            "cw.core.ValueInput",
            |o| field(o, $slot),
            object(VALUE),
            |o, v| {
                request(o)?.parameters.borrow_mut()[$slot] = paths::scalar(&v)?;
                Ok(())
            },
        ));
        $feature.push(prop($api, "cw.fusion.ModelParameter", |o| field(o, $slot)));
    };
}
macro_rules! symmetry {
    ($input:ident,$feature:ident,$api:literal,$slot:literal) => {
        $input.push(prop_rw(
            $api,
            "bool",
            |o| symmetric(o, $slot),
            ParamType::Bool,
            |o, v| {
                request(o)?.symmetric[$slot].set(v.as_bool());
                Ok(())
            },
        ));
        $feature.push(prop($api, "bool", |o| symmetric(o, $slot)));
    };
}
fn direction_field(o: &ObjRef, i: usize) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(r.directions.borrow()[i].clone());
    }
    on(o, |d, s| {
        let Some(reference) = d.pattern_input(s.entry().expect("body pattern"), i)? else {
            return Ok(ApiValue::None);
        };
        match reference {
            cw_design::PatternInput::Line(k, j) => create_curve(d, k, j),
            cw_design::PatternInput::Construction(key) => {
                Ok(if let Some(which) = key.origin_item() {
                    let c = d.construction_component(&key)?;
                    item(
                        d,
                        if matches!(s, Mirror(_)) {
                            Plane(c, which)
                        } else {
                            Axis(c, which)
                        },
                    )
                } else {
                    planes::plane(d, key)
                })
            }
        }
    })
}
fn set_direction(o: &ObjRef, i: usize, v: ApiValue) -> BindingResult<()> {
    let r = request(o)?;
    direction(&v, r.component)?;
    r.directions.borrow_mut()[i] = v;
    Ok(())
}
fn radial() -> [ClassDef; 3] {
    let mut a = base_input();
    let mut b = base_feature();
    setting!(a, b, "quantity", 0);
    setting!(a, b, "totalAngle", 2);
    symmetry!(a, b, "isSymmetric", 0);
    a.push(prop_rw(
        "axis",
        "cw.core.Base",
        |o| direction_field(o, 0),
        object(BASE),
        |o, v| set_direction(o, 0, v),
    ));
    b.push(prop("axis", "cw.core.Base", |o| direction_field(o, 0)));
    b.push(suppression());
    [
        list(
            "cw.fusion.CircularPatternFeature",
            CIRC_LIST,
            RADIAL,
            vec![
                Param::new("inputEntities", object(OBJECT_COLLECTION)),
                Param::new("axis", object(BASE)),
            ],
        ),
        class(RADIAL, Some(BASE), a),
        class(CIRC, Some(BASE), b),
    ]
}
fn grid() -> [ClassDef; 3] {
    let mut a = base_input();
    let mut b = base_feature();
    setting!(a, b, "quantityOne", 0);
    setting!(a, b, "quantityTwo", 1);
    setting!(a, b, "distanceOne", 2);
    setting!(a, b, "distanceTwo", 3);
    symmetry!(a, b, "isSymmetricInDirectionOne", 0);
    symmetry!(a, b, "isSymmetricInDirectionTwo", 1);
    a.extend([
        prop_rw(
            "patternDistanceType",
            "int",
            distance_mode,
            ParamType::Int,
            |o, v| {
                request(o)?.spacing.set(distance_type(&v)?);
                Ok(())
            },
        ),
        prop_rw(
            "directionOneEntity",
            "cw.core.Base",
            |o| direction_field(o, 0),
            object(BASE),
            |o, v| set_direction(o, 0, v),
        ),
        prop_rw(
            "directionTwoEntity",
            "cw.core.Base",
            |o| direction_field(o, 1),
            object(BASE),
            |o, v| set_direction(o, 1, v),
        ),
        method(
            "setDirectionTwo",
            vec![
                Param::new("directionTwoEntity", object(BASE)),
                Param::new("quantityTwo", object(VALUE)),
                Param::new("distanceTwo", object(VALUE)),
            ],
            "bool",
            |o, v| {
                let count = paths::scalar(&v[1])?;
                let length = paths::scalar(&v[2])?;
                set_direction(o, 1, v[0].clone())?;
                let mut args = request(o)?.parameters.borrow_mut();
                args[1] = count;
                args[3] = length;
                Ok(ApiValue::Bool(true))
            },
        ),
    ]);
    b.extend([
        prop("directionOneEntity", "cw.core.Base", |o| {
            direction_field(o, 0)
        }),
        prop("directionTwoEntity", "cw.core.Base", |o| {
            direction_field(o, 1)
        }),
        suppression(),
        prop("patternDistanceType", "int", distance_mode),
    ]);
    [
        list(
            "cw.fusion.RectangularPatternFeature",
            RECT_LIST,
            GRID,
            vec![
                Param::new("inputEntities", object(OBJECT_COLLECTION)),
                Param::new("directionOneEntity", object(BASE)),
                Param::new("quantityOne", object(VALUE)),
                Param::new("distanceOne", object(VALUE)),
                Param::new("patternDistanceType", ParamType::Int),
            ],
        ),
        class(GRID, Some(BASE), a),
        class(RECT, Some(BASE), b),
    ]
}

fn mirror() -> [ClassDef; 3] {
    let mut a = base_input();
    let mut b = base_feature();
    a.extend([
        prop_rw(
            "isCombine",
            "bool",
            combine_results,
            ParamType::Bool,
            |o, v| {
                request(o)?.combine.set(v.as_bool());
                Ok(())
            },
        ),
        prop_rw(
            "mirrorPlane",
            "cw.core.Base",
            |o| direction_field(o, 0),
            object(BASE),
            |o, v| {
                planes::key(&v)?;
                request(o)?.directions.borrow_mut()[0] = v;
                Ok(())
            },
        ),
    ]);
    b.push(prop("mirrorPlane", "cw.core.Base", |o| {
        direction_field(o, 0)
    }));
    b.push(prop("isCombine", "bool", combine_results));
    [
        list(
            "cw.fusion.MirrorFeature",
            MIRROR_LIST,
            REFLECT,
            vec![
                Param::new("inputEntities", object(OBJECT_COLLECTION)),
                Param::new("mirrorPlane", object(BASE)),
            ],
        ),
        class(REFLECT, Some(BASE), a),
        class(MIRROR, Some(BASE), b),
    ]
}

pub(super) fn classes() -> Vec<ClassDef> {
    let mut classes = Vec::from(elements());
    classes.extend(radial());
    classes.extend(grid());
    classes.extend(mirror());
    classes.push(ClassDef {
        class_type: "cw::fusion::PatternDistanceType",
        base: None,
        kind: ClassKind::Enum(vec![
            ("ExtentPatternDistanceType", 0),
            ("SpacingPatternDistanceType", 1),
        ]),
        members: vec![],
    });
    classes
}
