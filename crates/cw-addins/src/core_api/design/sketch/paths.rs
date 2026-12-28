//! Ordered curve selections and the two solid feature inputs that consume them.
use super::*;
use cw_design::geometry::{BodyOperation, PipeSection};

pub(super) const PIPE: &str = "cw::fusion::PipeFeature";
pub(super) const SWEEP: &str = "cw::fusion::SweepFeature";
const PIPE_INPUT: &str = "cw::fusion::PipeFeatureInput";
const SWEEP_INPUT: &str = "cw::fusion::SweepFeatureInput";
const PATH: &str = "cw::fusion::Path";
const ENTITY: &str = "cw::fusion::PathEntity";
const VALUE: &str = "cw::core::ValueInput";

#[derive(Clone)]
struct Chain {
    design: ComponentKey,
    component: ComponentKey,
    sketch: EntryKey,
    curves: Vec<(usize, CurveKind)>,
}
impl Chain {
    fn indices(&self, d: &Design) -> DesignResult<Vec<(EntryKey, usize)>> {
        self.curves
            .iter()
            .map(|&(id, _)| Ok((self.sketch, curve(d, self.sketch, id)?.0)))
            .collect()
    }
}
struct PathObject(Rc<Chain>, Option<usize>);
impl ApiObject for PathObject {
    fn object_type(&self) -> String {
        if self.1.is_some() { ENTITY } else { PATH }.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.0.design), |d| Ok(self.0.indices(d).is_ok())).unwrap_or(false)
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other
            .as_any()
            .downcast_ref::<Self>()
            .is_some_and(|p| Rc::ptr_eq(&self.0, &p.0) && self.1 == p.1)
    }
}

pub(super) fn create_path() -> MemberDef {
    method(
        "createPath",
        vec![
            Param::new("curve", object(CURVE)),
            Param::optional("isChain", ParamType::Bool, ApiValue::Bool(true)),
        ],
        "cw.fusion.Path",
        |o, a| {
            let Curve(k, id, _) = input(&a[0])? else {
                return Err(invalid());
            };
            on(o, |d, s| {
                let Features(component) = s else {
                    unreachable!()
                };
                if !d.component_entries(component)?.contains(&k) {
                    return Err(cw_design::DesignError::bad_call("foreign path curve"));
                }
                let seed = curve(d, k, id)?.0;
                let ids = d.sketch_path(k, seed, a[1].as_bool())?;
                let curves = d.sketch_curves(k)?;
                let chain = ids
                    .into_iter()
                    .map(|i| {
                        curves
                            .iter()
                            .find(|q| q.1 == i)
                            .map(|&(id, _, kind, _)| (id, kind))
                            .ok_or_else(|| cw_design::DesignError::bad_call("stale curve"))
                    })
                    .collect::<DesignResult<Vec<_>>>()?;
                Ok(ApiValue::Object(ObjRef::new(PathObject(
                    Rc::new(Chain {
                        design: d.root_component_key(),
                        component,
                        sketch: k,
                        curves: chain,
                    }),
                    None,
                ))))
            })
        },
    )
}

#[derive(Clone, Copy)]
enum Slot {
    Size,
    Wall,
    Along,
    Against,
    Taper,
    Twist,
}
impl Slot {
    fn unit(self) -> &'static str {
        match self {
            Self::Size | Self::Wall => "cm",
            Self::Along | Self::Against => "",
            Self::Taper | Self::Twist => "rad",
        }
    }
}

struct PathRequest {
    path: ObjRef,
    operation: std::cell::Cell<BodyOperation>,
    profile: Option<(EntryKey, usize)>,
    section: std::cell::Cell<PipeSection>,
    hollow: std::cell::Cell<bool>,
    values: RefCell<[ValueInput; 6]>,
}
impl ApiObject for PathRequest {
    fn object_type(&self) -> String {
        if self.profile.is_some() {
            SWEEP_INPUT
        } else {
            PIPE_INPUT
        }
        .into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        self.path.object().is_valid()
            && self
                .profile
                .is_none_or(|(k, i)| access(None, |d| Ok(Profile(k, i).live(d))).unwrap_or(false))
    }
}
fn request(o: &ObjRef) -> BindingResult<&PathRequest> {
    downcast::<PathRequest>(o, "path feature input")
}
pub(super) fn segments(o: &ObjRef) -> BindingResult<Option<Vec<(EntryKey, usize)>>> {
    let Some(path) = o.downcast::<PathObject>() else {
        return Ok(None);
    };
    if path.1.is_some() {
        return Err(invalid());
    }
    access(Some(path.0.document), |d| path.0.indices(d).map(Some))
}
pub(super) fn scalar(v: &ApiValue) -> BindingResult<ValueInput> {
    let n = downcast::<Input>(v.as_object().ok_or_else(invalid)?, "ValueInput")?;
    if matches!(n.0, ValueInput::Boolean(_)) {
        return Err(BindingError::Type("expected a numeric input".into()));
    }
    Ok(n.0.clone())
}
pub(super) fn text_value(value: &ValueInput, unit: &str) -> String {
    match value {
        ValueInput::Expression(s) => s.clone(),
        ValueInput::Real(n) => format!("{n} {unit}").trim_end().to_owned(),
        ValueInput::Boolean(_) => unreachable!(),
    }
}
pub(super) fn expression(v: &ApiValue, unit: &str) -> BindingResult<String> {
    Ok(text_value(&scalar(v)?, unit))
}

fn field(
    name: &'static str,
    read: crate::dispatch::Getter,
    write: crate::dispatch::Setter,
) -> MemberDef {
    prop_rw(name, "cw.core.ValueInput", read, object(VALUE), write)
}
impl PathRequest {
    fn read(&self, slot: Slot) -> ApiValue {
        ApiValue::Object(ObjRef::new(Input(
            self.values.borrow()[slot as usize].clone(),
        )))
    }
    fn set(&self, slot: Slot, v: &ApiValue) -> BindingResult<()> {
        self.values.borrow_mut()[slot as usize] = scalar(v)?;
        if matches!(slot, Slot::Wall) {
            self.hollow.set(true);
        }
        Ok(())
    }
}
macro_rules! dimension {
    ($name:literal,$slot:ident) => {
        field(
            $name,
            |o| Ok(request(o)?.read(Slot::$slot)),
            |o, v| request(o)?.set(Slot::$slot, &v),
        )
    };
}
fn create(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let (op, args) = a.split_last().ok_or_else(invalid)?;
    let operation = body_operation(op)?;
    let (profile, path) = match args {
        [path] => (None, path),
        [profile, path] => {
            let Profile(k, i) = input(profile)? else {
                return Err(invalid());
            };
            (Some((k, i)), path)
        }
        _ => return Err(invalid()),
    };
    let handle = path.as_object().ok_or_else(invalid)?;
    let p = downcast::<PathObject>(handle, "path")?;
    on(o, |d, s| {
        let (Pipes(c) | Sweeps(c)) = s else {
            unreachable!()
        };
        let bad_input = || cw_design::DesignError::bad_call("invalid path feature input");
        if c != p.0.component || p.0.design != d.root_component_key() || p.0.indices(d)?.is_empty()
        {
            return Err(bad_input());
        }
        if let Some((k, i)) = profile
            && (!Profile(k, i).live(d) || !d.component_entries(c)?.contains(&k))
        {
            return Err(bad_input());
        }
        Ok(ApiValue::Object(ObjRef::new(PathRequest {
            path: handle.clone(),
            operation: std::cell::Cell::new(operation),
            profile,
            section: std::cell::Cell::new(PipeSection::Circular),
            hollow: std::cell::Cell::new(false),
            values: RefCell::new([1., 0., 1., 0., 0., 0.].map(ValueInput::Real)),
        })))
    })
}
fn add(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let req = request(a[0].as_object().ok_or_else(invalid)?)?;
    let p = &downcast::<PathObject>(&req.path, "path")?.0;
    on(o, |d, s| {
        let (Pipes(c) | Sweeps(c)) = s else {
            unreachable!()
        };
        active(d, c)?;
        if c != p.component || p.design != d.root_component_key() {
            return Err(cw_design::DesignError::bad_call(
                "the active component changed",
            ));
        }
        let path = p.indices(d)?;
        let get = |slot: Slot| text_value(&req.values.borrow()[slot as usize], slot.unit());
        let op = req.operation.get();
        let obj = if let Some(profile) = req.profile {
            Sweep(d.add_sweep(profile, &path, &get(Slot::Taper), &get(Slot::Twist), op)?)
        } else {
            let wall = req.hollow.get().then(|| get(Slot::Wall));
            Pipe(d.add_pipe_with_extents(
                &path,
                req.section.get(),
                &get(Slot::Size),
                wall.as_deref(),
                [&get(Slot::Along), &get(Slot::Against)],
                op,
            )?)
        };
        Ok(item(d, obj))
    })
}
fn feature_classes(pipe: bool) -> [ClassDef; 3] {
    let (class_name, ty, input_class, input_ty, feature) = if pipe {
        (
            "cw::fusion::PipeFeatures",
            "cw.fusion.PipeFeature",
            PIPE_INPUT,
            "cw.fusion.PipeFeatureInput",
            PIPE,
        )
    } else {
        (
            "cw::fusion::SweepFeatures",
            "cw.fusion.SweepFeature",
            SWEEP_INPUT,
            "cw.fusion.SweepFeatureInput",
            SWEEP,
        )
    };
    let mut features = collection_members(ty);
    let mut params = vec![
        Param::new("path", object(PATH)),
        Param::new("operation", ParamType::Int),
    ];
    if !pipe {
        params.insert(0, Param::new("profile", object(PROFILE)));
    }
    features.extend([
        method("createInput", params, input_ty, create),
        method(
            "add",
            vec![Param::new("input", object(input_class))],
            ty,
            add,
        ),
    ]);
    let mut members = vec![
        prop("path", "cw.fusion.Path", |o| {
            Ok(ApiValue::Object(request(o)?.path.clone()))
        }),
        prop_rw(
            "operation",
            "int",
            |o| {
                Ok(ApiValue::Int(
                    request(o)?.operation.get().api_value().into(),
                ))
            },
            ParamType::Int,
            |o, v| {
                request(o)?.operation.set(body_operation(&v)?);
                Ok(())
            },
        ),
    ];
    if pipe {
        members.extend([
            dimension!("sectionSize", Size),
            dimension!("sectionThickness", Wall),
            dimension!("distanceOne", Along),
            dimension!("distanceTwo", Against),
            prop_rw(
                "isHollow",
                "bool",
                |o| Ok(ApiValue::Bool(request(o)?.hollow.get())),
                ParamType::Bool,
                |o, v| {
                    let req = request(o)?;
                    req.hollow.set(v.as_bool());
                    req.values.borrow_mut()[Slot::Wall as usize] =
                        ValueInput::Real(if v.as_bool() { 0.1 } else { 0. });
                    Ok(())
                },
            ),
            prop_rw(
                "sectionType",
                "int",
                |o| {
                    Ok(ApiValue::Int(match request(o)?.section.get() {
                        PipeSection::Circular => 0,
                        PipeSection::Square => 1,
                        PipeSection::Triangular => 2,
                    }))
                },
                ParamType::Int,
                |o, v| {
                    request(o)?.section.set(match to_i32(&v) {
                        0 => PipeSection::Circular,
                        1 => PipeSection::Square,
                        2 => PipeSection::Triangular,
                        _ => return Err(BindingError::Runtime("invalid section type".into())),
                    });
                    Ok(())
                },
            ),
        ]);
    } else {
        members.extend([
            dimension!("taperAngle", Taper),
            dimension!("twistAngle", Twist),
        ]);
    }
    [
        class(class_name, Some(BASE), features),
        class(input_class, Some(BASE), members),
        class(
            feature,
            Some(BASE),
            vec![
                entry_name(),
                prop("bodies", "cw.fusion.BRepBodies", |o| {
                    on(o, |d, s| {
                        let (Pipe(k) | Sweep(k)) = s else {
                            unreachable!()
                        };
                        Ok(item(d, Results(k)))
                    })
                }),
            ],
        ),
    ]
}

pub(super) fn classes() -> Vec<ClassDef> {
    let mut defs = vec![
        class(
            PATH,
            Some(BASE),
            vec![
                prop("count", "int", |o| {
                    Ok(ApiValue::Int(
                        downcast::<PathObject>(o, "path")?.0.curves.len() as i64,
                    ))
                }),
                method(
                    "item",
                    vec![Param::new("index", ParamType::Int)],
                    "cw.fusion.PathEntity",
                    |o, a| {
                        let p = downcast::<PathObject>(o, "path")?;
                        Ok(index_of(&a[0])
                            .filter(|&i| i < p.0.curves.len())
                            .map_or(ApiValue::None, |i| {
                                ApiValue::Object(ObjRef::new(PathObject(p.0.clone(), Some(i))))
                            }))
                    },
                ),
            ],
        ),
        class(
            ENTITY,
            Some(BASE),
            vec![prop("entity", "cw.fusion.SketchCurve", |o| {
                let p = downcast::<PathObject>(o, "path entity")?;
                let (id, kind) = p.0.curves[p.1.ok_or_else(invalid)?];
                access(Some(p.0.design), |d| {
                    curve(d, p.0.sketch, id)?;
                    Ok(item(d, Curve(p.0.sketch, id, kind)))
                })
            })],
        ),
        ClassDef {
            class_type: "cw::fusion::PipeSectionTypes",
            base: None,
            kind: ClassKind::Enum(vec![
                ("CircularPipeSectionType", 0),
                ("SquarePipeSectionType", 1),
                ("TriangularPipeSectionType", 2),
            ]),
            members: vec![],
        },
    ];
    defs.extend(feature_classes(true));
    defs.extend(feature_classes(false));
    defs
}
