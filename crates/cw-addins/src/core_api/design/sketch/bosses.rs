//! Boss connections share a timeline edit. Each mating wall exposes a live
//! feature with its own positions and wall parameters.
use super::*;
use cw_design::HoleEntry;
use cw_design::plastics::{BossConnection, BossPart, BossWall, BossWebs, PilotEnd};
use std::cell::Cell;
use std::collections::BTreeMap;
pub(super) const COLLECTION: &str = "cw::fusion::BossFeatures";
pub(super) const FEATURE: &str = "cw::fusion::BossFeature";
const INPUT: &str = "cw::fusion::BossFeatureInput";
const SIDE: &str = "cw::fusion::BossFeatureSideInput";
const LOCATION: &str = "cw::fusion::SketchPointsBossPositionDefinition";
const VALUE: &str = "cw::core::ValueInput";

fn bad(text: &str) -> cw_design::DesignError {
    cw_design::DesignError::bad_call(text)
}
fn error(text: &str) -> BindingError {
    BindingError::Runtime(text.into())
}
fn wrap_object(t: impl ApiObject) -> ApiValue {
    ApiValue::Object(ObjRef::new(t))
}
fn scalar(n: &ValueInput) -> ApiValue {
    wrap_object(Input(n.clone()))
}

struct Request {
    root: ComponentKey,
    owner: ComponentKey,
    points: RefCell<Option<(EntryKey, Vec<usize>)>>,
    participants: RefCell<Vec<BodyKey>>,
    offset: RefCell<ValueInput>,
    forward: Cell<bool>,
    sides: [RefCell<Option<ObjRef>>; 2],
}
impl Request {
    fn new(d: &Design, owner: ComponentKey) -> Self {
        Self {
            root: d.root_component_key(),
            owner,
            points: RefCell::default(),
            participants: RefCell::default(),
            offset: RefCell::new(ValueInput::Real(0.)),
            forward: Cell::new(true),
            sides: Default::default(),
        }
    }
}
impl ApiObject for Request {
    fn object_type(&self) -> String {
        INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.root), |d| d.component_name(self.owner)).is_ok()
    }
}
fn request(o: &ObjRef) -> BindingResult<&Request> {
    downcast(o, INPUT)
}

#[derive(Default, Clone)]
struct Side {
    values: BTreeMap<&'static str, ValueInput>,
    extent: i64,
}
#[derive(Default)]
struct SideInput(RefCell<Side>);
impl ApiObject for SideInput {
    fn object_type(&self) -> String {
        SIDE.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
fn side(o: &ObjRef) -> BindingResult<&RefCell<Side>> {
    Ok(&downcast::<SideInput>(o, SIDE)?.0)
}

fn set_positions(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let r = request(o)?;
    let obj = a[0].as_object().ok_or_else(invalid)?;
    let selected = if let Some(group) = obj.downcast::<ObjectCollectionObject>() {
        group.items()
    } else {
        vec![obj.clone()]
    };
    let mut sketch = None;
    let mut points = Vec::new();
    for p in selected {
        let Point(k, id) = input(&ApiValue::Object(p))? else {
            return Err(invalid());
        };
        if sketch.is_some_and(|s| s != k) || points.contains(&id) {
            return Err(error("pick distinct points on a single sketch"));
        }
        sketch = Some(k);
        points.push(id);
    }
    let key = sketch.ok_or_else(invalid)?;
    access(Some(r.root), |d| {
        if !d.component_entries(r.owner)?.contains(&key) {
            return Err(bad("foreign sketch"));
        }
        for &p in &points {
            d.sketch_point(key, p)?;
        }
        r.points.replace(Some((key, points)));
        Ok(ApiValue::Bool(true))
    })
}
fn bodies(o: &ObjRef, v: ApiValue) -> BindingResult<()> {
    let r = request(o)?;
    let list = match v {
        ApiValue::List(items) | ApiValue::Vector(VectorValue { items, .. }) => items,
        ApiValue::None => Vec::new(),
        _ => return Err(invalid()),
    };
    let keys = list
        .iter()
        .map(|v| combine::body(v.as_object().ok_or_else(invalid)?))
        .collect::<BindingResult<Vec<_>>>()?;
    access(Some(r.root), |d| combine::resolve(d, r.owner, &keys))?;
    r.participants.replace(keys);
    Ok(())
}
fn set_shape(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let mut shape = Vec::new();
    for (&key, v) in [
        "Diameter",
        "HoleDiameter",
        "SeatDiameter",
        "SeatDepth",
        "SeatAngle",
    ]
    .iter()
    .zip(a)
    {
        let n = if key == "SeatAngle" && matches!(v, ApiValue::None) {
            ValueInput::Real(std::f64::consts::FRAC_PI_2)
        } else {
            paths::scalar(v)?
        };
        shape.push((key, n));
    }
    let mut draft = side(o)?.borrow_mut();
    for role in ["HoleDiameter", "SeatDiameter", "SeatDepth", "SeatAngle"] {
        draft.values.remove(role);
    }
    draft.values.extend(shape);
    Ok(ApiValue::None)
}
struct Dimensions {
    fields: BTreeMap<&'static str, String>,
    extent: i64,
}
impl Dimensions {
    fn read(obj: &ObjRef) -> BindingResult<Self> {
        let wall = side(obj)?.borrow();
        let fields = wall
            .values
            .iter()
            .map(|(&key, input)| {
                let unit = match key {
                    "RibAngle" | "RibRotation" | "SeatAngle" => "rad",
                    "RibCount" => "",
                    _ => "cm",
                };
                (key, paths::text_value(input, unit))
            })
            .collect();
        Ok(Self {
            fields,
            extent: wall.extent,
        })
    }
    fn wall(&self) -> DesignResult<BossWall<'_>> {
        let get = |key: &str| self.fields.get(key).map(String::as_str);
        let require = |key: &str| get(key).ok_or_else(|| bad("incomplete boss dimensions"));
        let end = match self.extent {
            0 => PilotEnd::Through,
            1 => PilotEnd::Wall(require("HoleDepth")?),
            2 => PilotEnd::Depth(require("HoleDepth")?),
            _ => return Err(bad("invalid hole limit")),
        };
        let seat = match (get("SeatDiameter"), get("SeatAngle")) {
            (Some(diameter), Some(angle)) => HoleEntry::Countersink { diameter, angle },
            (Some(diameter), None) => HoleEntry::Counterbore {
                diameter,
                depth: require("SeatDepth")?,
            },
            (None, Some(_)) => return Err(bad("missing countersink diameter")),
            _ => HoleEntry::Simple,
        };
        let ribs = if get("RibCount").is_some() {
            Some(BossWebs {
                count: require("RibCount")?,
                length: require("RibLength")?,
                thickness: require("RibThickness")?,
                offset: get("RibOffset").unwrap_or("0 cm"),
                rotation: get("RibRotation").unwrap_or("0 rad"),
                sweep: get("RibAngle").unwrap_or("360 deg"),
            })
        } else {
            None
        };
        Ok(BossWall {
            diameter: require("Diameter")?,
            clearance: get("Clearance").unwrap_or("0 cm"),
            hole: get("HoleDiameter"),
            end,
            seat,
            ribs,
        })
    }
    fn recess(&self) -> Option<&str> {
        self.fields
            .contains_key("SeatAngle")
            .then_some(self.fields.get("SeatDepth").map(String::as_str))
            .flatten()
    }
}

fn add(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let r = request(a[0].as_object().ok_or_else(invalid)?)?;
    let [top, bottom] = r
        .sides
        .each_ref()
        .map(|s| s.borrow().as_ref().map(Dimensions::read).transpose());
    let sides = [top?, bottom?];
    let offset = paths::text_value(&r.offset.borrow(), "cm");
    on(o, |d, s| {
        let Bosses(c) = s else { unreachable!() };
        active(d, c)?;
        if r.owner != c || r.root != d.root_component_key() {
            return Err(bad("foreign boss input"));
        }
        let placement = r.points.borrow();
        let (sketch, points) = placement
            .as_ref()
            .ok_or_else(|| bad("missing boss positions"))?;
        let slots = combine::resolve(d, c, &r.participants.borrow())?;
        let [first, second] = sides
            .each_ref()
            .map(|s| s.as_ref().map(Dimensions::wall).transpose());
        let key = d.add_boss_connection(
            *sketch,
            points,
            BossConnection {
                offset: &offset,
                reverse: !r.forward.get(),
                sides: [first?, second?],
                recesses: sides
                    .each_ref()
                    .map(|s| s.as_ref().and_then(Dimensions::recess)),
                participants: &slots,
            },
        )?;
        Ok(ApiValue::List(
            instances(d, key)?.into_iter().map(|s| item(d, s)).collect(),
        ))
    })
}
pub(super) fn instances(d: &Design, k: EntryKey) -> DesignResult<Vec<Item>> {
    Ok((0..d.boss_parts(k)?.len()).map(|i| Boss(k, i)).collect())
}
fn inspect<R>(
    o: &ObjRef,
    read: impl FnOnce(&Design, EntryKey, &BossPart) -> DesignResult<R>,
) -> BindingResult<R> {
    on(o, |d, s| {
        let Boss(k, index) = s else { unreachable!() };
        let parts = d.boss_parts(k)?;
        let part = parts.get(index).ok_or_else(|| bad("missing boss side"))?;
        read(d, k, part)
    })
}
fn parameter(o: &ObjRef, role: &str) -> BindingResult<ApiValue> {
    inspect(o, |d, k, part| {
        let name = if role == "Offset" {
            "BossOffset".to_string()
        } else {
            format!("Boss{}{role}", if part.opposite { 2 } else { 1 })
        };
        for p in d.entry_parameters(k) {
            if d.parameter_role(p)?.as_deref() == Some(&name) {
                return Ok(value(d, T::Parameter(p, false)));
            }
        }
        Ok(ApiValue::None)
    })
}
fn present(o: &ObjRef, role: &str) -> BindingResult<bool> {
    Ok(!matches!(parameter(o, role)?, ApiValue::None))
}
fn extent(o: &ObjRef) -> BindingResult<i64> {
    Ok(if present(o, "Wall")? {
        1
    } else if present(o, "Depth")? {
        2
    } else {
        0
    })
}
fn side_member(index: usize, o: &ObjRef) -> BindingResult<ApiValue> {
    Ok(request(o)?.sides[index]
        .borrow()
        .clone()
        .map_or(ApiValue::None, ApiValue::Object))
}
fn assign(index: usize, o: &ObjRef, v: ApiValue) -> BindingResult<()> {
    let obj = v.as_object().cloned();
    if let Some(handle) = &obj {
        side(handle)?;
    }
    request(o)?.sides[index].replace(obj);
    Ok(())
}

struct Position(ComponentKey, EntryKey, usize);
impl ApiObject for Position {
    fn object_type(&self) -> String {
        LOCATION.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.0), |d| {
            Ok(d.boss_parts(self.1)?.get(self.2).is_some())
        })
        .unwrap_or(false)
    }
}

fn shape(name: &'static str, size: usize) -> MemberDef {
    let mut params = ["diameter", "holeDiameter", "holeMajorDiameter", "depth"]
        .into_iter()
        .take(size)
        .map(|key| Param::new(key, object(VALUE)))
        .collect::<Vec<_>>();
    if size == 5 {
        params.push(Param::optional(
            "countersinkAngle",
            ParamType::Object {
                class_type: VALUE,
                nullable: true,
            },
            ApiValue::None,
        ));
    }
    method(name, params, "None", set_shape)
}

macro_rules! dimension {
    ($name:literal,$role:literal) => {
        prop_rw(
            $name,
            "cw.core.ValueInput",
            |o| {
                Ok(side(o)?
                    .borrow()
                    .values
                    .get($role)
                    .map_or(ApiValue::None, scalar))
            },
            object(VALUE),
            |o, v| {
                side(o)?
                    .borrow_mut()
                    .values
                    .insert($role, paths::scalar(&v)?);
                Ok(())
            },
        )
    };
}
macro_rules! model {
    ($name:literal,$role:literal) => {
        prop($name, "cw.fusion.ModelParameter", |o| parameter(o, $role))
    };
}
fn input_class() -> ClassDef {
    let nullable = ParamType::Object {
        class_type: SIDE,
        nullable: true,
    };
    class(
        INPUT,
        Some(BASE),
        vec![
            method(
                "setPositionBySketchPoints",
                vec![Param::new("pointOrPoints", ParamType::Any)],
                "bool",
                set_positions,
            ),
            method(
                "createSideInput",
                vec![],
                "cw.fusion.BossFeatureSideInput",
                |_, _| Ok(wrap_object(SideInput::default())),
            ),
            prop_rw(
                "offset",
                "cw.core.ValueInput",
                |o| Ok(scalar(&request(o)?.offset.borrow())),
                object(VALUE),
                |o, v| {
                    request(o)?.offset.replace(paths::scalar(&v)?);
                    Ok(())
                },
            ),
            prop_rw(
                "isDefaultDirection",
                "bool",
                |o| Ok(ApiValue::Bool(request(o)?.forward.get())),
                ParamType::Bool,
                |o, v| {
                    request(o)?.forward.set(v.as_bool());
                    Ok(())
                },
            ),
            prop_rw(
                "side1",
                "cw.fusion.BossFeatureSideInput",
                |o| side_member(0, o),
                nullable.clone(),
                |o, v| assign(0, o, v),
            ),
            prop_rw(
                "side2",
                "cw.fusion.BossFeatureSideInput",
                |o| side_member(1, o),
                nullable,
                |o, v| assign(1, o, v),
            ),
            prop_rw(
                "participantBodies",
                "cw.fusion.BRepBody[]",
                |o| {
                    let r = request(o)?;
                    access(Some(r.root), |d| {
                        Ok(ApiValue::List(
                            r.participants
                                .borrow()
                                .iter()
                                .map(|&k| value(d, T::Body(k)))
                                .collect(),
                        ))
                    })
                },
                ParamType::ObjectList("cw::fusion::BRepBody"),
                bodies,
            ),
        ],
    )
}
fn side_class() -> ClassDef {
    class(
        SIDE,
        Some(BASE),
        vec![
            shape("setBlank", 1),
            shape("setSimple", 2),
            shape("setCounterbore", 4),
            shape("setCountersink", 5),
            prop_rw(
                "holeExtentType",
                "int",
                |o| Ok(ApiValue::Int(side(o)?.borrow().extent)),
                ParamType::Int,
                |o, v| {
                    if !(0..=2).contains(&v.as_int()) {
                        return Err(error("invalid pilot extent"));
                    }
                    side(o)?.borrow_mut().extent = v.as_int();
                    Ok(())
                },
            ),
            dimension!("diameter", "Diameter"),
            dimension!("holeDiameter", "HoleDiameter"),
            dimension!("holeMajorDiameter", "SeatDiameter"),
            dimension!("holeMajorDepth", "SeatDepth"),
            dimension!("holeCountersinkAngle", "SeatAngle"),
            dimension!("holeDepth", "HoleDepth"),
            dimension!("offsetClearance", "Clearance"),
            dimension!("ribLength", "RibLength"),
            dimension!("ribThickness", "RibThickness"),
            dimension!("ribCount", "RibCount"),
            dimension!("ribOffset", "RibOffset"),
            dimension!("ribRotation", "RibRotation"),
            dimension!("ribTotalAngle", "RibAngle"),
        ],
    )
}

fn feature_class() -> ClassDef {
    class(
        FEATURE,
        Some(BASE),
        vec![
            entry_name(),
            prop(
                "positionDefinition",
                "cw.fusion.BossPositionDefinition",
                |o| {
                    on(o, |d, s| {
                        let Boss(k, i) = s else { unreachable!() };
                        Ok(wrap_object(Position(d.root_component_key(), k, i)))
                    })
                },
            ),
            prop("isGeometryOpposite", "bool", |o| {
                inspect(o, |_, _, p| Ok(ApiValue::Bool(p.opposite)))
            }),
            prop("isDirectionFlipped", "bool", |o| {
                inspect(o, |d, k, _| {
                    Ok(ApiValue::Bool(d.boss_selection(k)?.reverse))
                })
            }),
            prop("direction", "cw.core.Vector3D", |o| {
                inspect(o, |d, k, p| {
                    let normal = cw_math::Vector3::from(d.sketch_plane_frame(p.sketch)?.normal());
                    Ok(wrap(if d.boss_selection(k)?.reverse {
                        -normal
                    } else {
                        normal
                    }))
                })
            }),
            prop("bodies", "cw.fusion.BRepBodies", |o| {
                inspect(o, |d, k, _| Ok(item(d, Results(k))))
            }),
            prop("shapeType", "int", |o| {
                Ok(ApiValue::Int(i64::from(present(o, "HoleDiameter")?)))
            }),
            prop("holeExtentType", "int", |o| Ok(ApiValue::Int(extent(o)?))),
            prop("holeType", "int", |o| {
                Ok(ApiValue::Int(if present(o, "SeatAngle")? {
                    2
                } else {
                    i64::from(present(o, "SeatDiameter")?)
                }))
            }),
            prop("holeDepth", "cw.fusion.ModelParameter", |o| {
                parameter(o, if extent(o)? == 1 { "Wall" } else { "Depth" })
            }),
            model!("offset", "Offset"),
            model!("offsetClearance", "Clearance"),
            model!("diameter", "Diameter"),
            model!("holeDiameter", "HoleDiameter"),
            model!("holeMajorDiameter", "SeatDiameter"),
            model!("holeMajorDepth", "SeatDepth"),
            model!("holeCountersinkAngle", "SeatAngle"),
            model!("ribLength", "RibLength"),
            model!("ribThickness", "RibThickness"),
            model!("ribCount", "RibCount"),
            model!("ribOffset", "RibOffset"),
            model!("ribRotation", "RibRotation"),
            model!("ribTotalAngle", "RibAngle"),
        ],
    )
}

pub(super) fn classes() -> Vec<ClassDef> {
    let mut list = collection_members("cw.fusion.BossFeature");
    list.extend([
        method(
            "createInput",
            vec![],
            "cw.fusion.BossFeatureInput",
            |o, _| {
                on(o, |d, s| {
                    let Bosses(c) = s else { unreachable!() };
                    Ok(wrap_object(Request::new(d, c)))
                })
            },
        ),
        method(
            "add",
            vec![Param::new("input", object(INPUT))],
            "cw.fusion.BossFeature[]",
            add,
        ),
    ]);
    let enumeration = |class_type, values| ClassDef {
        class_type,
        base: None,
        kind: ClassKind::Enum(values),
        members: Vec::new(),
    };
    vec![
        class(COLLECTION, Some(BASE), list),
        input_class(),
        side_class(),
        feature_class(),
        class("cw::fusion::BossPositionDefinition", Some(BASE), vec![]),
        class(
            LOCATION,
            Some("cw::fusion::BossPositionDefinition"),
            vec![prop("sketchPoints", "cw.core.ObjectCollection", |o| {
                let p = downcast::<Position>(o, LOCATION)?;
                access(Some(p.0), |d| {
                    let parts = d.boss_parts(p.1)?;
                    let part = parts.get(p.2).ok_or_else(|| bad("missing boss position"))?;
                    let refs = part
                        .points
                        .iter()
                        .map(|&id| ObjRef::new(Handle(p.0, T::Sketch(Point(part.sketch, id)))))
                        .collect();
                    Ok(wrap_object(ObjectCollectionObject::read_only(refs)))
                })
            })],
        ),
        enumeration(
            "cw::fusion::BossHoleExtentTypes",
            vec![
                ("BossHoleThrough", 0),
                ("BossBlindFull", 1),
                ("BossBlindDepth", 2),
            ],
        ),
        enumeration(
            "cw::fusion::BossShapeTypes",
            vec![
                ("BossBlank", 0),
                ("BossConstDiameter", 1),
                ("BossConstThickness", 2),
            ],
        ),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{manifest::ReaderSettings, paths::HostPaths};
    use cw_design::geometry::SketchPlane;
    use std::sync::{Arc, Mutex};
    fn handle(v: ApiValue) -> ObjRef {
        v.as_object().expect("boss handle").clone()
    }
    fn real(v: f64) -> ApiValue {
        scalar(&ValueInput::Real(v))
    }
    #[test]
    #[allow(clippy::arc_with_non_send_sync)]
    fn paired_boss_registry_exposes_live_dimensions_and_grouped_positions() {
        let dir = tempfile::tempdir().unwrap();
        let manager = Rc::new(RefCell::new(ScriptManager::new(
            HostPaths::under(dir.path()),
            ReaderSettings::default(),
            Default::default(),
        )));
        let session = HostSession::new(manager, "1");
        let mut d = Design::new_parametric();
        let c = d.active_component();

        for z in [2., -3.] {
            let mut frame = SketchPlane::XY;
            frame.origin[2] = z;
            let k = d.add_sketch_on_frame(None, frame).unwrap();
            d.add_sketch_two_point_rectangle(k, [-5., -3.], [5., 3.])
                .unwrap();
            d.add_extrude_simple(k, 0, "1 cm", 3).unwrap();
        }
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        let a = d.add_sketch_point(sketch, [0.; 3]).unwrap();
        let b = d.add_sketch_point(sketch, [2., 0., 0.]).unwrap();
        let pts = [a, b]
            .into_iter()
            .map(|id| handle(item(&d, Point(sketch, id))))
            .collect();
        let group = wrap_object(ObjectCollectionObject::read_only(pts));
        let bodies = d
            .solid_body_keys()
            .values()
            .map(|&k| value(&d, T::Body(k)))
            .collect();
        let component = handle(value(&d, T::Component(c)));
        let doc = Arc::new(Mutex::new(cw_design::Document::new(d)));
        *session.document.borrow_mut() = Some(doc.clone());
        install_session(session);
        let schema = core_schema();
        let get = |o: &ObjRef, k: &str| schema.get(o, k).unwrap();
        let member = |o: &ObjRef, k: &str| handle(get(o, k));
        let list = member(&member(&component, "features"), "bossFeatures");
        let call = |o: &ObjRef, k: &str, a: &[ApiValue]| schema.call(o, k, a).unwrap();

        let draft = call(&list, "createInput", &[]);
        let input = handle(draft.clone());
        let add = || schema.call(&list, "add", std::slice::from_ref(&draft));
        assert!(add().is_err());
        assert!(call(&input, "setPositionBySketchPoints", &[group]).as_bool());
        let side1 = call(&input, "createSideInput", &[]);
        let side2 = call(&input, "createSideInput", &[]);
        call(
            &handle(side1.clone()),
            "setCounterbore",
            &[real(1.), real(0.4), real(0.7), real(0.2)],
        );
        call(&handle(side2.clone()), "setSimple", &[real(1.), real(0.3)]);
        schema
            .set(&handle(side2.clone()), "holeExtentType", ApiValue::Int(1))
            .unwrap();
        schema
            .set(&handle(side2.clone()), "holeDepth", real(0.25))
            .unwrap();
        schema.set(&input, "side1", side1).unwrap();
        schema.set(&input, "side2", side2).unwrap();
        schema
            .set(&input, "participantBodies", ApiValue::List(bodies))
            .unwrap();
        let ApiValue::List(walls) = add().unwrap() else {
            panic!("missing walls")
        };
        assert_eq!(walls.len(), 2);
        let head = handle(walls[0].clone());
        let receiver = handle(walls[1].clone());
        assert_eq!(get(&list, "count").as_int(), 2);
        assert_eq!(get(&head, "holeType").as_int(), 1);
        assert_eq!(get(&receiver, "holeExtentType").as_int(), 1);
        assert!(get(&receiver, "isGeometryOpposite").as_bool());
        let positions = member(&member(&head, "positionDefinition"), "sketchPoints");
        assert_eq!(get(&positions, "count").as_int(), 2);
        let diameter = member(&head, "diameter");
        schema
            .set(&diameter, "expression", ApiValue::Str("12 mm".into()))
            .unwrap();
        assert!((get(&diameter, "value").as_float() - 1.2).abs() < 1e-8);
        assert!((get(&member(&receiver, "diameter"), "value").as_float() - 1.).abs() < 1e-8);
        {
            let mut guard = doc.lock().unwrap();
            let design = guard.design_mut();
            design.undo().unwrap();
            design.undo().unwrap();
        }
        assert!(!head.object().is_valid());
        assert_eq!(get(&list, "count").as_int(), 0);
        clear_session();
    }
}
