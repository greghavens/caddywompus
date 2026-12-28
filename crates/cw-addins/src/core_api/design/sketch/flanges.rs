//! Flange feature inputs, document-backed definitions and their model parameters.
use super::*;
use cw_design::geometry::FeatureGeometry as Spec;
use cw_design::sheet_metal::{ContourSize, EdgeSpan, SheetSide, WallPlacement};
use std::cell::Cell;
pub(super) const COLLECTION: &str = "cw::fusion::FlangeFeatures";
pub(super) const FEATURE: &str = "cw::fusion::FlangeFeature";
const INPUT: &str = "cw::fusion::FlangeFeatureInput";
const BASE_INPUT: &str = "cw::fusion::BaseFlangeInput";
const CONTOUR_INPUT: &str = "cw::fusion::ContourFlangeInput";
const EDGE_INPUT: &str = "cw::fusion::EdgeFlangeInput";
const DEFINITION: &str = "cw::fusion::FlangeFeatureDefinition";
const BASE_DEF: &str = "cw::fusion::BaseFlangeFeatureDefinition";
const CONTOUR_DEF: &str = "cw::fusion::ContourFlangeFeatureDefinition";
const EDGE_DEF: &str = "cw::fusion::EdgeFlangeFeatureDefinition";
const VALUE: &str = "cw::core::ValueInput";
const DISTANCE: &str = "cw.fusion.ModelParameter";
const NUMERIC: &str = "cw.core.ValueInput";

fn error(s: &str) -> BindingError {
    BindingError::Runtime(s.into())
}
fn bad(s: &str) -> cw_design::DesignError {
    cw_design::DesignError::bad_call(s)
}
fn wrapped(o: impl ApiObject) -> ApiValue {
    ApiValue::Object(ObjRef::new(o))
}
fn scalar(v: &ApiValue) -> BindingResult<ValueInput> {
    paths::scalar(v)
}
fn number(n: &ValueInput) -> ApiValue {
    wrapped(Input(n.clone()))
}
fn text(n: &ValueInput) -> String {
    paths::text_value(n, "cm")
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Kind {
    Edge,
    Base,
    Contour,
}
impl Kind {
    fn code(self) -> i64 {
        match self {
            Self::Edge => 1,
            Self::Base => 2,
            Self::Contour => 3,
        }
    }
    fn spec(s: &Spec) -> Option<Self> {
        match s {
            Spec::BaseFlange { .. } => Some(Self::Base),
            Spec::ContourFlange { .. } => Some(Self::Contour),
            Spec::EdgeFlange { .. } | Spec::DetailedFlange { .. } => Some(Self::Edge),
            _ => None,
        }
    }
    fn ty(self, definition: bool) -> &'static str {
        match (self, definition) {
            (Self::Base, false) => BASE_INPUT,
            (Self::Contour, false) => CONTOUR_INPUT,
            (Self::Edge, false) => EDGE_INPUT,
            (Self::Base, true) => BASE_DEF,
            (Self::Contour, true) => CONTOUR_DEF,
            (Self::Edge, true) => EDGE_DEF,
        }
    }
}
fn members(v: &ApiValue) -> BindingResult<Vec<ObjRef>> {
    let o = v.as_object().ok_or_else(invalid)?;
    if let Some(c) = o.downcast::<ObjectCollectionObject>() {
        Ok(c.items())
    } else {
        Ok(vec![o.clone()])
    }
}
#[derive(Clone, Debug)]
enum Section {
    Region(EntryKey, usize),
    Chain(EntryKey, Vec<usize>),
}
fn selection(ty: Kind, v: &ApiValue) -> BindingResult<Section> {
    let markers = members(v)?;
    let mut chain = Vec::new();
    for o in &markers {
        if let Some(path) = paths::segments(o)? {
            chain.extend(path);
            continue;
        }
        match input(&ApiValue::Object(o.clone()))? {
            Profile(k, i) if ty == Kind::Base && markers.len() == 1 => {
                return Ok(Section::Region(k, i));
            }
            Curve(k, id, _) if ty == Kind::Contour => {
                chain.push((k, access(None, |d| curve(d, k, id).map(|pair| pair.0))?))
            }
            _ => {
                return Err(error(
                    "select a closed region or a connected open sketch chain",
                ));
            }
        }
    }
    let key = chain.first().ok_or_else(invalid)?.0;
    if ty != Kind::Contour || chain.iter().any(|(k, _)| *k != key) {
        return Err(invalid());
    }
    Ok(Section::Chain(
        key,
        chain.into_iter().map(|(_, i)| i).collect(),
    ))
}

struct Draft {
    root: ComponentKey,
    owner: ComponentKey,
    kind: Kind,
    selection: RefCell<ApiValue>,
    orientation: Cell<i32>,
    operation: Cell<i32>,
    direction: Cell<i32>,
    distance: RefCell<Option<ValueInput>>,
    second: RefCell<Option<ValueInput>>,
    angle: RefCell<Option<ValueInput>>,
    placement: Cell<WallPlacement>,
    edges: Rc<EdgeList>,
}
impl ApiObject for Draft {
    fn object_type(&self) -> String {
        self.kind.ty(false).into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.root), |d| d.component_name(self.owner)).is_ok()
    }
}
fn draft(o: &ObjRef) -> BindingResult<&Draft> {
    downcast::<Draft>(o, "flange input")
}
fn create(o: &ObjRef, args: &[ApiValue], kind: Kind) -> BindingResult<ApiValue> {
    let distance = match args.get(1) {
        None | Some(ApiValue::None) => None,
        Some(v) => Some(scalar(v)?),
    };
    let edges = Rc::new(EdgeList::default());
    if kind == Kind::Edge {
        for edge in members(&args[0])? {
            edges.push(edge, Width::Full)?;
        }
    } else {
        selection(kind, &args[0])?;
    }
    on(o, |d, t| {
        let Flanges(owner) = t else { unreachable!() };
        Ok(wrapped(Draft {
            root: d.root_component_key(),
            owner,
            kind,
            selection: RefCell::new(if kind == Kind::Edge {
                ApiValue::None
            } else {
                args[0].clone()
            }),
            orientation: Cell::new(0),
            operation: Cell::new(3),
            direction: Cell::new(0),
            distance: RefCell::new(distance),
            second: RefCell::new(None),
            angle: RefCell::new(None),
            placement: Cell::new(WallPlacement::default()),
            edges,
        }))
    })
}

fn add(o: &ObjRef, args: &[ApiValue]) -> BindingResult<ApiValue> {
    let r = draft(args[0].as_object().ok_or_else(invalid)?)?;
    let profile = if r.kind == Kind::Edge {
        None
    } else {
        Some(selection(r.kind, &r.selection.borrow())?)
    };
    let walls = if r.kind == Kind::Edge {
        Some(r.edges.resolve(r.root)?)
    } else {
        None
    };
    let length = r.distance.borrow().as_ref().map(text);
    let second = r.second.borrow().as_ref().map(text);
    let angle = r
        .angle
        .borrow()
        .as_ref()
        .map(|a| paths::text_value(a, "rad"))
        .unwrap_or_else(|| "90 deg".to_owned());
    on(o, |d, c| {
        let Flanges(owner) = c else { unreachable!() };
        active(d, owner)?;
        if r.owner != owner || r.root != d.root_component_key() {
            return Err(bad("foreign flange input"));
        }
        let height = || {
            length
                .as_deref()
                .ok_or_else(|| bad("enter a flange distance"))
        };
        let side = match r.orientation.get() {
            0 => SheetSide::Positive,
            1 => SheetSide::Negative,
            2 => SheetSide::Centered,
            _ => return Err(bad("invalid flange orientation")),
        };
        let entry = if let Some((body, selection)) = walls {
            if d.solid_body_components().get(body) != Some(&owner) {
                return Err(bad("foreign sheet body"));
            }
            let refs = selection
                .iter()
                .map(|w| (w.slot, w.span()))
                .collect::<Vec<_>>();
            d.add_edge_walls(
                d.sheet_target(body)?,
                &refs,
                height()?,
                &angle,
                r.placement.get(),
            )?
        } else {
            let defaults = d.sheet_defaults()?;
            let gauge = format!("{} cm", defaults.thickness);
            let radius = format!("{} cm", defaults.radius);
            match profile.ok_or_else(|| bad("missing flange section"))? {
                Section::Region(k, i) => d.add_base_flange(k, i, &gauge, &radius, side)?,
                Section::Chain(k, ids) => {
                    if r.direction.get() == 1 && second.is_none() {
                        return Err(bad("missing second distance"));
                    }
                    d.add_contour_span(
                        k,
                        &ids,
                        ContourSize {
                            thickness: &gauge,
                            radius: &radius,
                            height: height()?,
                            symmetric: r.direction.get() == 2,
                            side,
                        },
                        if r.direction.get() == 1 {
                            second.as_deref()
                        } else {
                            None
                        },
                    )?
                }
            }
        };
        Ok(item(d, Flange(entry)))
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Definition(ComponentKey, EntryKey, Kind);
impl ApiObject for Definition {
    fn object_type(&self) -> String {
        self.2.ty(true).into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        self.read(|_, _| Ok(())).is_ok()
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>() == Some(self)
    }
}
fn spec(d: &Design, key: EntryKey) -> DesignResult<Spec> {
    d.feature_geometry(key)?
        .ok_or_else(|| bad("deleted flange"))
}
impl Definition {
    fn read<R>(&self, f: impl FnOnce(&Design, &Spec) -> DesignResult<R>) -> BindingResult<R> {
        access(Some(self.0), |d| {
            let geo = spec(d, self.1)?;
            if Kind::spec(&geo) != Some(self.2) {
                return Err(bad("the flange definition changed"));
            }
            f(d, &geo)
        })
    }
}
fn live(o: &ObjRef) -> BindingResult<&Definition> {
    downcast::<Definition>(o, "flange definition")
}
fn parameter(o: &ObjRef, role: &str) -> BindingResult<ApiValue> {
    let definition = live(o)?;
    definition.read(|d, _| {
        for p in d.entry_parameters(definition.1) {
            if d.parameter_role(p)?.as_deref() == Some(role) {
                return Ok(value(d, T::Parameter(p, false)));
            }
        }
        Ok(ApiValue::None)
    })
}

fn enum_field(
    name: &'static str,
    get: crate::dispatch::Getter,
    set: crate::dispatch::Setter,
) -> MemberDef {
    prop_rw(name, "int", get, ParamType::Int, set)
}
fn profile_fields(contour: bool) -> Vec<MemberDef> {
    let kind = if contour { Kind::Contour } else { Kind::Base };
    let mut fields = vec![
        prop_rw(
            "profiles",
            "cw.core.Base",
            |o| Ok(draft(o)?.selection.borrow().clone()),
            ParamType::Any,
            |o, v| {
                let r = draft(o)?;
                selection(r.kind, &v)?;
                *r.selection.borrow_mut() = v;
                Ok(())
            },
        ),
        enum_field(
            "orientation",
            |o| Ok(int_value(draft(o)?.orientation.get())),
            |o, v| {
                let side = to_i32(&v);
                if !(0..=2).contains(&side) {
                    return Err(invalid());
                }
                draft(o)?.orientation.set(side);
                Ok(())
            },
        ),
        enum_field(
            "operation",
            |o| Ok(int_value(draft(o)?.operation.get())),
            |o, v| {
                let op = to_i32(&v);
                if !matches!(op, 3 | 4) {
                    return Err(error("a flange creates a body or a component"));
                }
                draft(o)?.operation.set(op);
                Ok(())
            },
        ),
    ];
    if kind == Kind::Contour {
        fields.extend([
            prop("direction", "int", |o| {
                Ok(int_value(draft(o)?.direction.get()))
            }),
            prop_rw(
                "distance",
                NUMERIC,
                |o| {
                    Ok(draft(o)?
                        .distance
                        .borrow()
                        .as_ref()
                        .map_or(ApiValue::None, number))
                },
                object(VALUE),
                |o, v| {
                    draft(o)?.distance.replace(Some(scalar(&v)?));
                    Ok(())
                },
            ),
            prop_rw(
                "distanceTwo",
                NUMERIC,
                |o| {
                    Ok(draft(o)?
                        .second
                        .borrow()
                        .as_ref()
                        .map_or(ApiValue::None, number))
                },
                object(VALUE),
                |o, v| {
                    let r = draft(o)?;
                    if r.direction.get() != 1 {
                        return Err(error("set two sides before editing the second distance"));
                    }
                    r.second.replace(Some(scalar(&v)?));
                    Ok(())
                },
            ),
            extent("setOneSideDirection", 0),
            extent("setSymmetricDirection", 2),
            extent("setTwoSidesDirection", 1),
        ]);
    }
    fields
}
fn extent(name: &'static str, kind: i32) -> MemberDef {
    let one = Param::new("distance", object(VALUE));
    let args = if kind == 1 {
        vec![
            Param::new("distanceOne", object(VALUE)),
            Param::new("distanceTwo", object(VALUE)),
        ]
    } else {
        vec![one]
    };
    let setter: crate::dispatch::MethodFn = match kind {
        0 => |o, a| extent_set(o, a, 0),
        1 => |o, a| extent_set(o, a, 1),
        _ => |o, a| extent_set(o, a, 2),
    };
    method(name, args, "bool", setter)
}
fn extent_set(o: &ObjRef, a: &[ApiValue], direction: i32) -> BindingResult<ApiValue> {
    let r = draft(o)?;
    let first = scalar(&a[0])?;
    let other = a.get(1).map(scalar).transpose()?;
    r.distance.replace(Some(first));
    r.second.replace(other);
    r.direction.set(direction);
    Ok(ApiValue::Bool(true))
}
const SET: &str = "cw::fusion::FlangeEdgeDefinitions";
const WALL: &str = "cw::fusion::FlangeEdgeDefinition";
const FULL: &str = "cw::fusion::FullLengthFlangeEdgeDefinition";
const OFFSET: &str = "cw::fusion::TwoOffsetsFlangeEdgeDefinition";
const WIDTH: &str = "cw::fusion::SymmetricFlangeEdgeDefinition";
const SPLIT_WIDTH: &str = "cw::fusion::TwoSidedFlangeEdgeDefinition";
const EDGE: &str = "cw::fusion::BRepEdge";

#[derive(Debug, Default)]
struct EdgeList(RefCell<Vec<ObjRef>>);
struct Rows(Rc<EdgeList>);
impl ApiObject for Rows {
    fn object_type(&self) -> String {
        SET.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other
            .as_any()
            .downcast_ref::<Self>()
            .is_some_and(|v| Rc::ptr_eq(&v.0, &self.0))
    }
}
enum Width {
    Full,
    Symmetric(ValueInput),
    Two(ValueInput, ValueInput),
    Offsets(ValueInput, ValueInput),
}
struct Wall {
    parent: std::rc::Weak<EdgeList>,
    pick: RefCell<ObjRef>,
    width: RefCell<Width>,
    deleted: Cell<bool>,
}
impl ApiObject for Wall {
    fn object_type(&self) -> String {
        match &*self.width.borrow() {
            Width::Full => FULL,
            Width::Symmetric(_) => WIDTH,
            Width::Two(..) => SPLIT_WIDTH,
            Width::Offsets(..) => OFFSET,
        }
        .into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        !self.deleted.get()
            && self.parent.strong_count() != 0
            && self.pick.borrow().object().is_valid()
    }
}
fn wall(o: &ObjRef) -> BindingResult<&Wall> {
    downcast::<Wall>(o, "flange edge")
}
fn edges(o: &ObjRef) -> BindingResult<&Rc<EdgeList>> {
    Ok(&downcast::<Rows>(o, "flange edges")?.0)
}
struct Choice {
    slot: usize,
    mode: cw_design::sheet_metal::WidthMode,
    first: String,
    second: String,
}
impl Choice {
    fn span(&self) -> EdgeSpan<'_> {
        use cw_design::sheet_metal::WidthMode;
        match self.mode {
            WidthMode::Full => EdgeSpan::Full,
            WidthMode::Symmetric => EdgeSpan::Symmetric(&self.first),
            WidthMode::TwoSided => EdgeSpan::TwoSided(&self.first, &self.second),
            WidthMode::Offsets => EdgeSpan::Offsets(&self.first, &self.second),
        }
    }
}
impl EdgeList {
    fn push(self: &Rc<Self>, e: ObjRef, mode: Width) -> BindingResult<ApiValue> {
        if e.object_type() != EDGE {
            return Err(invalid());
        }
        let row = ObjRef::new(Wall {
            parent: Rc::downgrade(self),
            pick: RefCell::new(e),
            width: RefCell::new(mode),
            deleted: Cell::new(false),
        });
        self.0.borrow_mut().push(row.clone());
        Ok(ApiValue::Object(row))
    }
    fn resolve(&self, root: ComponentKey) -> BindingResult<(usize, Vec<Choice>)> {
        use cw_design::sheet_metal::WidthMode;
        let mut result = Vec::new();
        let mut target = None;
        for pick in self.0.borrow().iter() {
            let field = wall(pick)?;
            let (body, kind, slot) = super::super::simulation_pick(root, &field.pick.borrow())?;
            if kind != "edge" || target.is_some_and(|b| b != body) {
                return Err(error("select edges from a single folded body"));
            }
            target = Some(body);
            let (mode, first, second) = match &*field.width.borrow() {
                Width::Full => (WidthMode::Full, String::new(), String::new()),
                Width::Symmetric(w) => (WidthMode::Symmetric, text(w), String::new()),
                Width::Two(a, b) => (WidthMode::TwoSided, text(a), text(b)),
                Width::Offsets(a, b) => (WidthMode::Offsets, text(a), text(b)),
            };
            result.push(Choice {
                slot,
                mode,
                first,
                second,
            });
        }
        Ok((target.ok_or_else(invalid)?, result))
    }
}
fn edge_group() -> ClassDef {
    let edge = || Param::new("edge", object(EDGE));
    let length = |key| Param::new(key, object(VALUE));
    class(
        SET,
        Some(BASE),
        vec![
            prop("count", "int", |o| {
                Ok(ApiValue::Int(
                    i64::try_from(edges(o)?.0.borrow().len()).unwrap_or(i64::MAX),
                ))
            }),
            method(
                "item",
                vec![Param::new("index", ParamType::Int)],
                "cw.fusion.FlangeEdgeDefinition",
                |o, a| {
                    let set = edges(o)?.0.borrow();
                    Ok(ApiValue::object(
                        index_of(&a[0]).and_then(|i| set.get(i)).cloned(),
                    ))
                },
            ),
            method(
                "addFullLengthEdge",
                vec![edge()],
                "cw.fusion.FullLengthFlangeEdgeDefinition",
                |o, a| append(o, a, Width::Full),
            ),
            method(
                "addSymmetricEdge",
                vec![edge(), length("width")],
                "cw.fusion.SymmetricFlangeEdgeDefinition",
                |o, a| append(o, a, Width::Symmetric(scalar(&a[1])?)),
            ),
            method(
                "addTwoSidedEdge",
                vec![edge(), length("distanceOne"), length("distanceTwo")],
                "cw.fusion.TwoSidedFlangeEdgeDefinition",
                |o, a| append(o, a, Width::Two(scalar(&a[1])?, scalar(&a[2])?)),
            ),
            method(
                "addTwoOffsetsEdge",
                vec![edge(), length("offsetOne"), length("offsetTwo")],
                "cw.fusion.TwoOffsetsFlangeEdgeDefinition",
                |o, a| append(o, a, Width::Offsets(scalar(&a[1])?, scalar(&a[2])?)),
            ),
        ],
    )
}
fn append(o: &ObjRef, args: &[ApiValue], width: Width) -> BindingResult<ApiValue> {
    edges(o)?.push(args[0].as_object().ok_or_else(invalid)?.clone(), width)
}
fn wall_class() -> ClassDef {
    class(
        WALL,
        Some(BASE),
        vec![
            prop("isTemporary", "bool", |_| Ok(ApiValue::Bool(true))),
            prop("widthType", "int", |o| {
                Ok(ApiValue::Int(match &*wall(o)?.width.borrow() {
                    Width::Full => 0,
                    Width::Symmetric(_) => 1,
                    Width::Two(..) => 2,
                    Width::Offsets(..) => 3,
                }))
            }),
            prop_rw(
                "edge",
                "cw.fusion.BRepEdge",
                |o| Ok(ApiValue::Object(wall(o)?.pick.borrow().clone())),
                object(EDGE),
                |o, v| {
                    wall(o)?
                        .pick
                        .replace(v.as_object().ok_or_else(invalid)?.clone());
                    Ok(())
                },
            ),
            method("deleteMe", vec![], "bool", |o, _| {
                let row = wall(o)?;
                let set = row.parent.upgrade().ok_or_else(invalid)?;
                set.0.borrow_mut().retain(|e| !e.same(o));
                Ok(ApiValue::Bool(!row.deleted.replace(true)))
            }),
        ],
    )
}
fn edge_fields() -> Vec<MemberDef> {
    vec![
        prop("edgeDefinitions", "cw.fusion.FlangeEdgeDefinitions", |o| {
            Ok(wrapped(Rows(draft(o)?.edges.clone())))
        }),
        prop_rw(
            "angle",
            NUMERIC,
            |o| {
                Ok(draft(o)?
                    .angle
                    .borrow()
                    .as_ref()
                    .map_or(ApiValue::None, number))
            },
            object(VALUE),
            |o, v| {
                draft(o)?.angle.replace(Some(scalar(&v)?));
                Ok(())
            },
        ),
        prop("distance", NUMERIC, |o| {
            Ok(draft(o)?
                .distance
                .borrow()
                .as_ref()
                .map_or(ApiValue::None, number))
        }),
        method(
            "setDistanceExtent",
            vec![Param::new("distance", object(VALUE))],
            "bool",
            |o, a| extent_set(o, a, 0),
        ),
        prop("extentType", "int", |_| Ok(ApiValue::Int(0))),
        prop_rw(
            "isFlipped",
            "bool",
            |o| Ok(ApiValue::Bool(draft(o)?.placement.get().flipped)),
            ParamType::Bool,
            |o, v| {
                let field = &draft(o)?.placement;
                field.set(WallPlacement {
                    flipped: v.as_bool(),
                    ..field.get()
                });
                Ok(())
            },
        ),
        prop_rw(
            "isMiteredCorners",
            "bool",
            |o| Ok(ApiValue::Bool(draft(o)?.placement.get().miter)),
            ParamType::Bool,
            |o, v| {
                let field = &draft(o)?.placement;
                field.set(WallPlacement {
                    miter: v.as_bool(),
                    ..field.get()
                });
                Ok(())
            },
        ),
        enum_field(
            "heightDatumType",
            |o| Ok(int_value(draft(o)?.placement.get().datum)),
            |o, v| {
                let datum = to_i32(&v);
                if !(0..=2).contains(&datum) {
                    return Err(invalid());
                }
                let field = &draft(o)?.placement;
                field.set(WallPlacement {
                    datum,
                    ..field.get()
                });
                Ok(())
            },
        ),
        enum_field(
            "bendPositionType",
            |o| Ok(int_value(draft(o)?.placement.get().bend)),
            |o, v| {
                let bend = to_i32(&v);
                if !(0..=4).contains(&bend) {
                    return Err(invalid());
                }
                let field = &draft(o)?.placement;
                field.set(WallPlacement {
                    bend,
                    ..field.get()
                });
                Ok(())
            },
        ),
    ]
}
fn feature_class() -> ClassDef {
    class(
        FEATURE,
        Some(BASE),
        vec![
            entry_name(),
            prop("bodies", "cw.fusion.BRepBodies", |o| {
                on(o, |d, t| {
                    let Flange(k) = t else { unreachable!() };
                    Ok(item(d, Results(k)))
                })
            }),
            prop("definitionType", "int", |o| {
                on(o, |d, t| {
                    let Flange(k) = t else { unreachable!() };
                    Ok(ApiValue::Int(
                        Kind::spec(&spec(d, k)?).map_or(0, Kind::code),
                    ))
                })
            }),
            prop("definition", "cw.fusion.FlangeFeatureDefinition", |o| {
                on(o, |d, t| {
                    let Flange(k) = t else { unreachable!() };
                    let kind =
                        Kind::spec(&spec(d, k)?).ok_or_else(|| bad("missing flange definition"))?;
                    Ok(wrapped(Definition(d.root_component_key(), k, kind)))
                })
            }),
            prop("parentComponent", "cw.fusion.Component", |o| {
                on(o, |d, s| {
                    let Flange(k) = s else { unreachable!() };
                    for c in d.all_components() {
                        if d.component_entries(c)?.contains(&k) {
                            return Ok(value(d, T::Component(c)));
                        }
                    }
                    Err(bad("missing flange component"))
                })
            }),
        ],
    )
}
fn collection_class() -> ClassDef {
    let mut methods = collection_members("cw.fusion.FlangeFeature");
    methods.extend([
        method(
            "createBaseFlangeInput",
            vec![Param::new("profiles", ParamType::Any)],
            "cw.fusion.BaseFlangeInput",
            |o, a| create(o, a, Kind::Base),
        ),
        method(
            "createContourFlangeInput",
            vec![
                Param::new("profiles", ParamType::Any),
                Param::new("distance", object(VALUE)),
            ],
            "cw.fusion.ContourFlangeInput",
            |o, a| create(o, a, Kind::Contour),
        ),
        method(
            "createEdgeFlangeInput",
            vec![
                Param::new("edges", ParamType::Any),
                Param::new(
                    "distance",
                    ParamType::Object {
                        class_type: VALUE,
                        nullable: true,
                    },
                ),
            ],
            "cw.fusion.EdgeFlangeInput",
            |o, a| create(o, a, Kind::Edge),
        ),
        method(
            "add",
            vec![Param::new("input", object(INPUT))],
            "cw.fusion.FlangeFeature",
            add,
        ),
    ]);
    class(COLLECTION, Some(BASE), methods)
}
fn signed(side: SheetSide) -> ApiValue {
    ApiValue::Int(match side {
        SheetSide::Positive => 0,
        SheetSide::Negative => 1,
        SheetSide::Centered => 2,
    })
}
fn section_fields(contour: bool) -> Vec<MemberDef> {
    let mut members = vec![
        prop("orientation", "int", |o| {
            live(o)?.read(|_, s| match s {
                Spec::BaseFlange { side, .. } | Spec::ContourFlange { side, .. } => {
                    Ok(signed(*side))
                }
                _ => Err(bad("no sketch plane on this flange")),
            })
        }),
        prop("profiles", "cw.core.Base", |o| {
            live(o)?.read(|d, s| {
                let lookup = |id| -> DesignResult<_> {
                    for i in 0..d.timeline_count()? {
                        if let Some(k) = d.timeline_item(i)?
                            && k.index() == id
                        {
                            return Ok(k);
                        }
                    }
                    Err(bad("missing flange sketch"))
                };
                match s {
                    Spec::BaseFlange {
                        sketch, profile, ..
                    } => Ok(item(d, Profile(lookup(*sketch)?, *profile))),
                    Spec::ContourFlange { sketch, chain, .. } => {
                        let k = lookup(*sketch)?;
                        let chosen = chain
                            .iter()
                            .map(|&i| {
                                create_curve(d, k, i)?
                                    .as_object()
                                    .cloned()
                                    .ok_or_else(|| bad("deleted contour curve"))
                            })
                            .collect::<DesignResult<Vec<_>>>()?;
                        Ok(ApiValue::Object(ObjRef::new(ObjectCollectionObject::new(
                            chosen,
                        ))))
                    }
                    _ => Err(bad("missing flange section")),
                }
            })
        }),
    ];
    if contour {
        members.extend([
            prop("direction", "int", |o| {
                let r = live(o)?;
                r.read(|d, s| {
                    let Spec::ContourFlange { symmetric, .. } = s else {
                        unreachable!()
                    };
                    if *symmetric {
                        return Ok(ApiValue::Int(2));
                    }
                    for p in d.entry_parameters(r.1) {
                        if d.parameter_role(p)?.as_deref() == Some("HeightTwo") {
                            return Ok(ApiValue::Int(1));
                        }
                    }
                    Ok(ApiValue::Int(0))
                })
            }),
            prop("distance", DISTANCE, |o| parameter(o, "Height")),
            prop("distanceTwo", DISTANCE, |o| parameter(o, "HeightTwo")),
        ]);
    }
    members
}
fn placement(o: &ObjRef) -> BindingResult<WallPlacement> {
    live(o)?.read(|_, s| match s {
        Spec::EdgeFlange { flipped, .. } => Ok(WallPlacement {
            flipped: *flipped,
            ..Default::default()
        }),
        Spec::DetailedFlange { placement, .. } => Ok(*placement),
        _ => Err(bad("expected an edge flange")),
    })
}
fn wall_fields() -> Vec<MemberDef> {
    vec![
        prop("angle", DISTANCE, |o| parameter(o, "BendAngle")),
        prop("distance", DISTANCE, |o| parameter(o, "Height")),
        prop("heightDatumType", "int", |o| {
            Ok(int_value(placement(o)?.datum))
        }),
        prop("bendPositionType", "int", |o| {
            Ok(int_value(placement(o)?.bend))
        }),
        prop("isMiteredCorners", "bool", |o| {
            Ok(ApiValue::Bool(placement(o)?.miter))
        }),
        prop("isFlipped", "bool", |o| {
            Ok(ApiValue::Bool(placement(o)?.flipped))
        }),
        prop("extentType", "int", |_| Ok(ApiValue::Int(0))),
    ]
}

pub(super) fn classes() -> Vec<ClassDef> {
    let enumeration = |class_type, values| ClassDef {
        class_type,
        base: None,
        kind: ClassKind::Enum(values),
        members: Vec::new(),
    };
    vec![
        collection_class(),
        feature_class(),
        class(INPUT, Some(BASE), vec![]),
        class(DEFINITION, Some(BASE), vec![]),
        class(BASE_INPUT, Some(INPUT), profile_fields(false)),
        class(CONTOUR_INPUT, Some(INPUT), profile_fields(true)),
        class(EDGE_INPUT, Some(INPUT), edge_fields()),
        class(BASE_DEF, Some(DEFINITION), section_fields(false)),
        class(CONTOUR_DEF, Some(DEFINITION), section_fields(true)),
        class(EDGE_DEF, Some(DEFINITION), wall_fields()),
        edge_group(),
        wall_class(),
        class(FULL, Some(WALL), vec![]),
        class(WIDTH, Some(WALL), vec![]),
        class(SPLIT_WIDTH, Some(WALL), vec![]),
        class(OFFSET, Some(WALL), vec![]),
        enumeration(
            "cw::fusion::FlangeOrientations",
            vec![
                ("SideOneFlangeOrientation", 0),
                ("SideTwoFlangeOrientation", 1),
                ("CenteredFlangeOrientation", 2),
            ],
        ),
        enumeration(
            "cw::fusion::FlangeDirections",
            vec![
                ("OneSideFlangeDirection", 0),
                ("TwoSidesFlangeDirection", 1),
                ("SymmetricFlangeDirection", 2),
            ],
        ),
        enumeration(
            "cw::fusion::FlangeFeatureDefinitionTypes",
            vec![
                ("UndefinedFlangeFeatureDefinitionType", 0),
                ("EdgeFlangeFeatureDefinitionType", 1),
                ("BaseFlangeFeatureDefinitionType", 2),
                ("ContourFlangeFeatureDefinitionType", 3),
            ],
        ),
        enumeration(
            "cw::fusion::FlangeWidthTypes",
            vec![
                ("FullEdgeFlangeWidthType", 0),
                ("SymmetricFlangeWidthType", 1),
                ("TwoSidedFlangeWidthType", 2),
                ("TwoOffsetsFlangeWidthType", 3),
            ],
        ),
        enumeration(
            "cw::fusion::FlangeHeightDatumTypes",
            vec![
                ("InnerFacesFlangeHeightDatumType", 0),
                ("OuterFacesFlangeHeightDatumType", 1),
                ("TangentToBendFlangeHeightDatumType", 2),
            ],
        ),
        enumeration(
            "cw::fusion::BendPositionTypes",
            vec![
                ("LegacyBendPositionType", 0),
                ("OutsideBendPositionType", 1),
                ("InsideBendPositionType", 2),
                ("StartEdgeBendPositionType", 3),
                ("TangentToSideBendPositionType", 4),
            ],
        ),
        enumeration(
            "cw::fusion::FlangeExtentTypes",
            vec![
                ("DistanceFlangeExtentType", 0),
                ("ToObjectFlangeExtentType", 1),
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
        v.as_object().expect("flange handle").clone()
    }
    fn real(v: f64) -> ApiValue {
        number(&ValueInput::Real(v))
    }
    #[test]
    #[allow(clippy::arc_with_non_send_sync)]
    fn a_live_flange_collection_builds_base_contour_and_wall_in_one_document() {
        let dir = tempfile::tempdir().unwrap();
        let manager = Rc::new(RefCell::new(ScriptManager::new(
            HostPaths::under(dir.path()),
            ReaderSettings::default(),
            Default::default(),
        )));
        let session = HostSession::new(manager, "1");
        let mut d = Design::new_parametric();
        let c = d.active_component();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [0., 0.], [10., 6.])
            .unwrap();
        let section = item(&d, Profile(sketch, 0));
        let open = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        let segment = d
            .add_sketch_line(open, [15., 0., 0.], [20., 0., 0.])
            .unwrap();
        let chain = create_curve(&d, open, segment).unwrap();
        let component = handle(value(&d, T::Component(c)));
        let doc = Arc::new(Mutex::new(cw_design::Document::new(d)));
        *session.document.borrow_mut() = Some(doc.clone());
        install_session(session);
        let schema = core_schema();
        let get = |o: &ObjRef, k: &str| schema.get(o, k).unwrap();
        let member = |o: &ObjRef, k: &str| handle(get(o, k));
        let list = member(&member(&component, "features"), "flangeFeatures");
        let call = |o: &ObjRef, k: &str, a: &[ApiValue]| schema.call(o, k, a).unwrap();
        let add = |v: ApiValue| handle(call(&list, "add", &[v]));
        let base = call(
            &list,
            "createBaseFlangeInput",
            std::slice::from_ref(&section),
        );
        let base_input = handle(base.clone());
        assert_eq!(get(&base_input, "operation").as_int(), 3);
        assert!(
            schema
                .set(&base_input, "operation", ApiValue::Int(1))
                .is_err()
        );
        let seed = add(base);
        assert_eq!(get(&seed, "definitionType").as_int(), 2);
        let def = member(&seed, "definition");
        assert_eq!(get(&def, "orientation").as_int(), 0);
        assert!(handle(section).same(&member(&def, "profiles")));
        let body = handle(call(&member(&seed, "bodies"), "item", &[ApiValue::Int(0)]));
        let index = {
            let mut guard = doc.lock().unwrap();
            let design = guard.design_mut();
            let bodies = design.solid_bodies();
            let b = &bodies[0];
            b.edges()
                .into_iter()
                .position(|e| {
                    let ends = b.edge(e).unwrap();
                    let first = b.vertex(ends.start).unwrap().point;
                    let last = b.vertex(ends.end).unwrap().point;
                    (first.x - last.x).abs() > 9.9
                        && (first.y - 6.).abs() < 1e-7
                        && first.z.abs() < 1e-7
                })
                .unwrap()
        };
        let edge = call(
            &member(&body, "edges"),
            "item",
            &[ApiValue::Int(i64::try_from(index).unwrap())],
        );
        let wall_input = call(&list, "createEdgeFlangeInput", &[edge.clone(), real(2.)]);
        let walls = handle(wall_input.clone());
        let defs = member(&walls, "edgeDefinitions");
        assert_eq!(get(&defs, "count").as_int(), 1);
        let first = handle(call(&defs, "item", &[ApiValue::Int(0)]));
        assert_eq!(get(&first, "widthType").as_int(), 0);
        call(&first, "deleteMe", &[]);
        assert!(!first.object().is_valid());
        assert!(
            schema
                .call(&list, "add", std::slice::from_ref(&wall_input))
                .is_err()
        );
        let narrow = handle(call(&defs, "addSymmetricEdge", &[edge, real(2.)]));
        assert_eq!(get(&narrow, "widthType").as_int(), 1);
        let joined = add(wall_input);
        assert_eq!(get(&joined, "definitionType").as_int(), 1);
        let angle = member(&member(&joined, "definition"), "angle");
        assert!((get(&angle, "value").as_float() - std::f64::consts::FRAC_PI_2).abs() < 1e-8);
        let outline = call(&list, "createContourFlangeInput", &[chain, real(2.)]);
        let input = handle(outline.clone());
        assert!(call(&input, "setTwoSidesDirection", &[real(1.), real(3.)]).as_bool());
        let contour = add(outline);
        let details = member(&contour, "definition");
        assert_eq!(get(&details, "direction").as_int(), 1);
        assert!((get(&member(&details, "distanceTwo"), "value").as_float() - 3.).abs() < 1e-7);
        assert_eq!(get(&list, "count").as_int(), 3);
        schema
            .set(&contour, "name", ApiValue::Str("Channel".into()))
            .unwrap();
        assert!(contour.same(&handle(call(
            &list,
            "itemByName",
            &[ApiValue::Str("Channel".into())]
        ))));
        let mut state = doc.lock().unwrap();
        let model = state.design_mut();
        assert_eq!(model.solid_bodies().len(), 2);
        assert!(model.solid_bodies()[0].bounding_box().min.z < 0.);
        model.undo().unwrap();
        model.undo().unwrap();
        drop(state);
        assert!(!details.object().is_valid());
        assert_eq!(get(&list, "count").as_int(), 2);
        clear_session();
    }
}
