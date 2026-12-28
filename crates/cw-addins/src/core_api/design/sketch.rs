//! Placed sketches, live curve and profile collections and simple extrusions.
use super::*;
mod blend;
mod bosses;
mod combine;
mod constraints;
mod dimensions;
mod flanges;
pub(in crate::core_api) mod forms;
mod holes;
mod loft;
mod motion;
mod paths;
mod patterns;
mod planes;
mod returns;
mod revolve;
mod scale;
mod shell;
mod split;
use crate::core_api::geometry::{Geometry, arg, wrap};
use crate::dispatch::VectorValue;
use cw_design::geometry::BodyOperation;
use cw_design::{construction::OriginItem, sketch_edits::SketchCurveInput, types::EntryKind};
use cw_design::{sketch_edits::SketchPointInput, sketch_geometry::SketchPointRef};
use cw_math::Point3;
use cw_sketch::CurveKind;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Item {
    Axis(ComponentKey, OriginItem),
    Plane(ComponentKey, OriginItem),
    Planes(ComponentKey),
    Sketches(ComponentKey),
    Sketch(EntryKey),
    Dimensions(EntryKey),
    Dimension(EntryKey, ParamKey, &'static str),
    Constraints(EntryKey),
    Relation(EntryKey, constraints::Relation),
    Points(EntryKey),
    Point(EntryKey, usize),
    Curves(EntryKey, Option<CurveKind>),
    Curve(EntryKey, usize, CurveKind),
    Profiles(EntryKey),
    Profile(EntryKey, usize),
    Features(ComponentKey),
    Pipes(ComponentKey),
    Pipe(EntryKey),
    Sweeps(ComponentKey),
    Sweep(EntryKey),
    Lofts(ComponentKey),
    Loft(EntryKey),
    Bosses(ComponentKey),
    Boss(EntryKey, usize),
    Hems(ComponentKey),
    Hem(EntryKey),
    Unfolds(ComponentKey),
    Unfold(EntryKey),
    Refolds(ComponentKey),
    Refold(EntryKey),
    Flanges(ComponentKey),
    Flange(EntryKey),
    Holes(ComponentKey),
    Hole(EntryKey),
    Moves(ComponentKey),
    Move(EntryKey),
    Scales(ComponentKey),
    Scale(EntryKey),
    Radials(ComponentKey),
    Radial(EntryKey),
    Grids(ComponentKey),
    Grid(EntryKey),
    Mirrors(ComponentKey),
    Mirror(EntryKey),
    Shells(ComponentKey),
    Shell(EntryKey),
    Rounds(ComponentKey),
    Round(EntryKey),
    Bevels(ComponentKey),
    Bevel(EntryKey),
    Forms(ComponentKey),
    Form(EntryKey),
    Splits(ComponentKey),
    Split(EntryKey),
    Combines(ComponentKey),
    Combine(EntryKey),
    Revolves(ComponentKey),
    Revolve(EntryKey),
    Extrudes(ComponentKey),
    Extrude(EntryKey),
    BossResult(EntryKey, usize),
    Results(EntryKey),
}
use Item::*;
const SKETCH: &str = "cw::fusion::Sketch";
const PLANE: &str = "cw::fusion::ConstructionPlane";
const PROFILE: &str = "cw::fusion::Profile";
const POINT: &str = "cw::fusion::SketchPoint";
const POINTS: &str = "cw::fusion::SketchPoints";
const LINE: &str = "cw::fusion::SketchLine";
const ARC: &str = "cw::fusion::SketchArc";
const ARCS: &str = "cw::fusion::SketchArcs";
const ELLIPSE: &str = "cw::fusion::SketchEllipse";
const ELLIPSES: &str = "cw::fusion::SketchEllipses";
const CONIC: &str = "cw::fusion::SketchConicCurve";
const CONICS: &str = "cw::fusion::SketchConicCurves";
const CIRCLE: &str = "cw::fusion::SketchCircle";
const CURVE: &str = "cw::fusion::SketchCurve";
const LINES: &str = "cw::fusion::SketchLines";
const CIRCLES: &str = "cw::fusion::SketchCircles";
const EXTRUDE: &str = "cw::fusion::ExtrudeFeature";
impl Item {
    fn entry(self) -> Option<EntryKey> {
        match self {
            Sketch(k)
            | Form(k)
            | Bevel(k)
            | Round(k)
            | Shell(k)
            | Move(k)
            | Mirror(k)
            | Grid(k)
            | Radial(k)
            | Scale(k)
            | Split(k)
            | Combine(k)
            | Hole(k)
            | Hem(k)
            | Unfold(k)
            | Refold(k)
            | Flange(k)
            | Boss(k, _)
            | Revolve(k)
            | Extrude(k)
            | Pipe(k)
            | Sweep(k)
            | Loft(k) => Some(k),
            _ => None,
        }
    }

    pub(super) fn class(self) -> &'static str {
        match self {
            Axis(..) => revolve::AXIS,
            Plane(..) => PLANE,
            Planes(_) => "cw::fusion::ConstructionPlanes",
            Sketches(_) => "cw::fusion::Sketches",
            Sketch(_) => SKETCH,
            Dimensions(_) => dimensions::COLLECTION,
            Dimension(_, _, ty) => ty,
            Constraints(_) => constraints::COLLECTION,
            Relation(_, r) => r.class,
            Points(_) => POINTS,
            Point(..) => POINT,
            Curves(_, Some(CurveKind::Line)) => LINES,
            Curves(_, Some(CurveKind::Circle)) => CIRCLES,
            Curves(_, Some(CurveKind::Arc)) => ARCS,
            Curves(_, Some(CurveKind::Ellipse)) => ELLIPSES,
            Curves(_, Some(CurveKind::Conic)) => CONICS,
            Curves(..) => "cw::fusion::SketchCurves",
            Curve(_, _, CurveKind::Line) => LINE,
            Curve(_, _, CurveKind::Circle) => CIRCLE,
            Curve(_, _, CurveKind::Arc) => ARC,
            Curve(_, _, CurveKind::Ellipse) => ELLIPSE,
            Curve(_, _, CurveKind::Conic) => CONIC,
            Curve(..) => CURVE,
            Profiles(_) => "cw::fusion::Profiles",
            Profile(..) => PROFILE,
            Features(_) => "cw::fusion::Features",
            Pipes(_) => "cw::fusion::PipeFeatures",
            Sweeps(_) => "cw::fusion::SweepFeatures",
            Pipe(_) => paths::PIPE,
            Sweep(_) => paths::SWEEP,
            Lofts(_) => "cw::fusion::LoftFeatures",
            Loft(_) => loft::FEATURE,
            Bosses(_) => bosses::COLLECTION,
            Boss(..) => bosses::FEATURE,
            Hems(_) => "cw::fusion::HemFeatures",
            Hem(_) => returns::HEM,
            Unfolds(_) => "cw::fusion::UnfoldFeatures",
            Unfold(_) => returns::UNFOLD,
            Refolds(_) => "cw::fusion::RefoldFeatures",
            Refold(_) => returns::REFOLD,
            Flanges(_) => flanges::COLLECTION,
            Flange(_) => flanges::FEATURE,
            Holes(_) => holes::COLLECTION,
            Hole(_) => holes::FEATURE,
            Moves(_) => motion::MOVE_LIST,
            Move(_) => motion::MOVE,
            Scales(_) => scale::SCALE_LIST,
            Scale(_) => scale::SCALE,
            Radials(_) => patterns::CIRC_LIST,
            Radial(_) => patterns::CIRC,
            Grids(_) => patterns::RECT_LIST,
            Grid(_) => patterns::RECT,
            Mirrors(_) => patterns::MIRROR_LIST,
            Mirror(_) => patterns::MIRROR,
            Shells(_) => shell::SHELL_LIST,
            Shell(_) => shell::SHELL,
            Rounds(_) => blend::ROUND_LIST,
            Round(_) => blend::ROUND,
            Bevels(_) => blend::BEVEL_LIST,
            Bevel(_) => blend::BEVEL,
            Forms(_) => forms::FORM_LIST,
            Form(_) => forms::FORM,
            Splits(_) => split::LIST,
            Split(_) => split::FEATURE,
            Combines(_) => combine::COMBINES,
            Combine(_) => combine::COMBINE,
            Revolves(_) => revolve::COLLECTION,
            Revolve(_) => revolve::FEATURE,
            Extrudes(_) => "cw::fusion::ExtrudeFeatures",
            Extrude(_) => EXTRUDE,
            BossResult(..) | Results(_) => "cw::fusion::BRepBodies",
        }
    }
    pub(super) fn live(self, d: &Design) -> bool {
        match self {
            Axis(k, _)
            | Plane(k, _)
            | Planes(k)
            | Sketches(k)
            | Features(k)
            | Pipes(k)
            | Sweeps(k)
            | Lofts(k)
            | Bosses(k)
            | Hems(k)
            | Unfolds(k)
            | Refolds(k)
            | Flanges(k)
            | Holes(k)
            | Moves(k)
            | Scales(k)
            | Radials(k)
            | Grids(k)
            | Mirrors(k)
            | Shells(k)
            | Rounds(k)
            | Bevels(k)
            | Forms(k)
            | Splits(k)
            | Combines(k)
            | Revolves(k)
            | Extrudes(k) => d.component_name(k).is_ok(),
            Curve(k, id, _) => curve(d, k, id).is_ok(),
            Profile(k, i) => d.sketch_profile_count(k).is_ok_and(|n| i < n),
            Dimension(k, key, _) => d
                .sketch_dimensions(k)
                .is_ok_and(|list| list.iter().any(|q| q.0 == key)),
            Relation(k, r) => r.live(d, k),
            Point(k, id) => d.sketch_point(k, id).is_ok(),
            Boss(k, index) => {
                d.boss_selection(k).is_ok()
                    && (d.is_rolled_back(k).unwrap_or(false)
                        || d.boss_parts(k).is_ok_and(|parts| index < parts.len()))
            }
            BossResult(k, index) => d.boss_parts(k).is_ok_and(|parts| index < parts.len()),
            Sketch(k)
            | Dimensions(k)
            | Constraints(k)
            | Points(k)
            | Curves(k, _)
            | Profiles(k)
            | Hem(k)
            | Unfold(k)
            | Refold(k)
            | Flange(k)
            | Hole(k)
            | Move(k)
            | Scale(k)
            | Radial(k)
            | Grid(k)
            | Mirror(k)
            | Shell(k)
            | Round(k)
            | Bevel(k)
            | Form(k)
            | Split(k)
            | Combine(k)
            | Revolve(k)
            | Extrude(k)
            | Pipe(k)
            | Sweep(k)
            | Loft(k)
            | Results(k) => d.entry_kind(k).is_some(),
        }
    }
}
fn curve(d: &Design, key: EntryKey, id: usize) -> DesignResult<(usize, bool)> {
    d.sketch_curves(key)?
        .into_iter()
        .find_map(|(item, index, _, flag)| (id == item).then_some((index, flag)))
        .ok_or_else(|| cw_design::DesignError::bad_call("deleted sketch curve"))
}
fn item(d: &Design, s: Item) -> ApiValue {
    value(d, T::Sketch(s))
}
fn on<R>(o: &ObjRef, f: impl FnOnce(&mut Design, Item) -> DesignResult<R>) -> BindingResult<R> {
    with(o, |d, t| {
        let T::Sketch(s) = t else { unreachable!() };
        f(d, s)
    })
}
fn input(a: &ApiValue) -> BindingResult<Item> {
    let handle = downcast::<Handle>(a.as_object().ok_or_else(invalid)?, "sketch object")?;
    let T::Sketch(s) = handle.1 else {
        return Err(invalid());
    };
    access(Some(handle.0), |_| Ok(s))
}
fn body_operation(value: &ApiValue) -> BindingResult<BodyOperation> {
    let code = to_i32(value);
    if !(0..=3).contains(&code) {
        return Err(BindingError::Runtime("unsupported body operation".into()));
    }
    Ok(BodyOperation::from_api(code))
}

fn origin(o: &ObjRef, which: OriginItem) -> BindingResult<ApiValue> {
    with(o, |d, t| {
        let T::Component(c) = t else { unreachable!() };
        Ok(item(d, Plane(c, which)))
    })
}
fn objects(d: &Design, s: Item) -> DesignResult<Vec<Item>> {
    Ok(match s {
        Bosses(c) => {
            let mut out = Vec::new();
            for k in d.component_entries(c)? {
                if d.entry_kind(k) == Some(EntryKind::Feature(cw_features::FeatureClass::Boss)) {
                    out.extend(bosses::instances(d, k)?);
                }
            }
            out
        }
        Sketches(c) => d
            .component_entries(c)?
            .into_iter()
            .filter(|&k| matches!(d.entry_kind(k), Some(EntryKind::Sketch)))
            .map(Sketch)
            .collect(),
        Radials(c) | Grids(c) | Mirrors(c) | Moves(c) | Scales(c) | Shells(c) | Rounds(c)
        | Bevels(c) | Forms(c) | Splits(c) | Combines(c) | Hems(c) | Unfolds(c) | Refolds(c)
        | Flanges(c) | Holes(c) | Revolves(c) | Extrudes(c) | Lofts(c) | Pipes(c) | Sweeps(c) => {
            let (class, wrap): (cw_features::FeatureClass, fn(EntryKey) -> Item) = match s {
                Moves(_) => (cw_features::FeatureClass::Move, Move),
                Scales(_) => (cw_features::FeatureClass::Scale, Scale),
                Radials(_) => (cw_features::FeatureClass::CircularPattern, Radial),
                Grids(_) => (cw_features::FeatureClass::RectangularPattern, Grid),
                Mirrors(_) => (cw_features::FeatureClass::Mirror, Mirror),
                Shells(_) => (cw_features::FeatureClass::Shell, Shell),
                Rounds(_) => (cw_features::FeatureClass::Fillet, Round),
                Bevels(_) => (cw_features::FeatureClass::Chamfer, Bevel),
                Forms(_) => (cw_features::FeatureClass::Form, Form),
                Splits(_) => (cw_features::FeatureClass::SplitBody, Split),
                Combines(_) => (cw_features::FeatureClass::Combine, Combine),
                Hems(_) => (cw_features::FeatureClass::Hem, Hem),
                Unfolds(_) => (cw_features::FeatureClass::Unfold, Unfold),
                Refolds(_) => (cw_features::FeatureClass::Refold, Refold),
                Flanges(_) => (cw_features::FeatureClass::Flange, Flange),
                Holes(_) => (cw_features::FeatureClass::Hole, Hole),
                Revolves(_) => (cw_features::FeatureClass::Revolve, Revolve),
                Pipes(_) => (cw_features::FeatureClass::Pipe, Pipe),
                Sweeps(_) => (cw_features::FeatureClass::Sweep, Sweep),
                Lofts(_) => (cw_features::FeatureClass::Loft, Loft),
                _ => (cw_features::FeatureClass::Extrude, Extrude),
            };
            d.component_entries(c)?
                .into_iter()
                .filter(|&k| d.entry_kind(k) == Some(EntryKind::Feature(class)))
                .map(wrap)
                .collect()
        }
        Dimensions(k) => d
            .sketch_dimensions(k)?
            .into_iter()
            .map(|(id, dim)| Dimension(k, id, dimensions::kind(dim)))
            .collect(),
        Constraints(k) => d
            .sketch_constraints(k)?
            .iter()
            .map(|c| Relation(k, constraints::Relation::from(c)))
            .collect(),
        Points(k) => d
            .sketch_point_ids(k)?
            .into_iter()
            .map(|id| Point(k, id))
            .collect(),
        Curves(k, filter) => d
            .sketch_curves(k)?
            .into_iter()
            .filter_map(|(id, _, kind, _)| {
                filter
                    .is_none_or(|f| f == kind)
                    .then_some(Curve(k, id, kind))
            })
            .collect(),
        Profiles(k) => (0..d.sketch_profile_count(k)?)
            .map(|i| Profile(k, i))
            .collect(),
        _ => unreachable!(),
    })
}
fn collection_members(ty: &'static str) -> Vec<MemberDef> {
    let mut members = vec![
        prop("count", "int", |o| {
            on(o, |d, s| Ok(ApiValue::Int(objects(d, s)?.len() as i64)))
        }),
        method(
            "item",
            vec![Param::new("index", ParamType::Int)],
            ty,
            |o, a| {
                on(o, |d, s| {
                    let list = objects(d, s)?;
                    Ok(index_of(&a[0])
                        .and_then(|i| list.get(i))
                        .map_or(ApiValue::None, |s| item(d, *s)))
                })
            },
        ),
    ];
    if ty.ends_with("Feature") || ty.ends_with(".Sketch") {
        members.push(method(
            "itemByName",
            vec![Param::new("name", ParamType::Str)],
            ty,
            |o, a| {
                on(o, |d, collection| {
                    for instance in objects(d, collection)? {
                        if let Some(k) = instance.entry()
                            && d.entry_name(k)? == a[0].as_str()
                        {
                            return Ok(item(d, instance));
                        }
                    }
                    Ok(ApiValue::None)
                })
            },
        ));
    }
    members
}
fn create_curve(d: &Design, k: EntryKey, index: usize) -> DesignResult<ApiValue> {
    let (id, _, kind, _) = d
        .sketch_curves(k)?
        .into_iter()
        .find(|(_, i, _, _)| *i == index)
        .ok_or_else(|| cw_design::DesignError::bad_call("missing new curve"))?;
    Ok(item(d, Curve(k, id, kind)))
}
fn point(name: &'static str) -> Param {
    Param::new(name, object(Point3::CLASS))
}
fn point_arg(a: &ApiValue) -> BindingResult<[f64; 3]> {
    Ok(arg::<Point3>(a)?.as_array())
}
fn rectangle(o: &ObjRef, a: &[ApiValue], center: bool) -> BindingResult<ApiValue> {
    let mut p = point_arg(&a[0])?;
    let q = point_arg(&a[1])?;
    if center {
        p = [2. * p[0] - q[0], 2. * p[1] - q[1], p[2]];
    }
    let points = [p, [q[0], p[1], p[2]], q, [p[0], q[1], p[2]]];
    let edges = [0, 1, 2, 3].map(|i| SketchCurveInput::Line {
        start: points[i],
        end: points[(i + 1) % 4],
    });
    on(o, |d, s| {
        let Curves(k, _) = s else { unreachable!() };
        let first = d.add_sketch_curve_inputs(k, &edges, "create rectangle")?;
        let items = (first..first + 4)
            .map(|index| create_curve(d, k, index))
            .collect::<DesignResult<_>>()?;
        Ok(ApiValue::Vector(VectorValue {
            element: "SketchLine".into(),
            items,
        }))
    })
}
fn add_curve(o: &ObjRef, input: SketchCurveInput) -> BindingResult<ApiValue> {
    on(o, |d, s| {
        let Curves(k, _) = s else { unreachable!() };
        let index = d.add_sketch_curve_inputs(k, &[input], "create sketch curve")?;
        create_curve(d, k, index)
    })
}

fn subset(o: &ObjRef, kind: CurveKind) -> BindingResult<ApiValue> {
    on(o, |d, s| {
        let Curves(k, _) = s else { unreachable!() };
        Ok(item(d, Curves(k, Some(kind))))
    })
}

fn point_input(a: &ApiValue, sketch: EntryKey) -> BindingResult<SketchPointInput> {
    if a.as_object().is_some_and(|o| o.object_type() == POINT) {
        let Point(owner, id) = input(a)? else {
            return Err(invalid());
        };
        if owner != sketch {
            return Err(BindingError::Runtime(
                "point belongs to another sketch".into(),
            ));
        }
        Ok(SketchPointInput::Existing(id))
    } else {
        Ok(SketchPointInput::Position(point_arg(a)?))
    }
}

fn defining_point(o: &ObjRef, reference: fn(usize) -> SketchPointRef) -> BindingResult<ApiValue> {
    on(o, |d, s| {
        let Curve(k, id, _) = s else { unreachable!() };
        let index = curve(d, k, id)?.0;
        Ok(item(d, Point(k, d.sketch_point_id(k, reference(index))?)))
    })
}

fn endpoints() -> Vec<MemberDef> {
    vec![
        prop("startSketchPoint", "cw.fusion.SketchPoint", |o| {
            defining_point(o, SketchPointRef::Start)
        }),
        prop("endSketchPoint", "cw.fusion.SketchPoint", |o| {
            defining_point(o, SketchPointRef::End)
        }),
    ]
}

fn center_member() -> MemberDef {
    prop("centerSketchPoint", "cw.fusion.SketchPoint", |o| {
        defining_point(o, SketchPointRef::Center)
    })
}

fn point_classes() -> [ClassDef; 2] {
    let mut points = collection_members("cw.fusion.SketchPoint");
    points.push(method(
        "add",
        vec![point("point")],
        "cw.fusion.SketchPoint",
        |o, a| {
            let p = point_arg(&a[0])?;
            on(o, |d, s| {
                let Points(k) = s else { unreachable!() };
                let id = d.add_sketch_point(k, p)?;
                Ok(item(d, Point(k, id)))
            })
        },
    ));
    [
        class(POINTS, Some(BASE), points),
        class(
            POINT,
            Some(BASE),
            vec![
                prop("parentSketch", "cw.fusion.Sketch", |o| {
                    on(o, |d, s| {
                        let Point(k, _) = s else { unreachable!() };
                        Ok(item(d, Sketch(k)))
                    })
                }),
                prop("geometry", "cw.core.Point3D", |o| {
                    on(o, |d, s| {
                        let Point(k, id) = s else { unreachable!() };
                        Ok(wrap(d.sketch_point(k, id)?.geometry()))
                    })
                }),
                prop("worldGeometry", "cw.core.Point3D", |o| {
                    on(o, |d, s| {
                        let Point(k, id) = s else { unreachable!() };
                        let p = d.sketch_point(k, id)?.geometry();
                        let [x, y, z] = d.sketch_to_model(k, p.as_array())?;
                        Ok(wrap(Point3::new(x, y, z)))
                    })
                }),
                prop("isFixed", "bool", |o| {
                    on(o, |d, s| {
                        let Point(k, id) = s else { unreachable!() };
                        Ok(ApiValue::Bool(d.sketch_point(k, id)?.is_fixed()))
                    })
                }),
                prop("isReference", "bool", |o| {
                    on(o, |d, s| {
                        let Point(k, id) = s else { unreachable!() };
                        Ok(ApiValue::Bool(d.sketch_point(k, id)?.is_reference()))
                    })
                }),
            ],
        ),
    ]
}

fn curves() -> Vec<ClassDef> {
    let mut all = collection_members("cw.fusion.SketchCurve");
    all.extend([
        prop("sketchLines", "cw.fusion.SketchLines", |o| {
            subset(o, CurveKind::Line)
        }),
        prop("sketchCircles", "cw.fusion.SketchCircles", |o| {
            subset(o, CurveKind::Circle)
        }),
        prop("sketchArcs", "cw.fusion.SketchArcs", |o| {
            subset(o, CurveKind::Arc)
        }),
        prop("sketchEllipses", "cw.fusion.SketchEllipses", |o| {
            subset(o, CurveKind::Ellipse)
        }),
        prop("sketchConicCurves", "cw.fusion.SketchConicCurves", |o| {
            subset(o, CurveKind::Conic)
        }),
    ]);
    let mut arcs = collection_members("cw.fusion.SketchArc");
    arcs.extend([
        method(
            "addByCenterStartSweep",
            vec![
                point("centerPoint"),
                point("startPoint"),
                Param::new("sweepAngle", ParamType::Float),
            ],
            "cw.fusion.SketchArc",
            |o, a| {
                add_curve(
                    o,
                    SketchCurveInput::ArcCenterStartSweep {
                        center: point_arg(&a[0])?,
                        start: point_arg(&a[1])?,
                        sweep: a[2].as_float(),
                    },
                )
            },
        ),
        method(
            "addByCenterStartEnd",
            vec![point("centerPoint"), point("startPoint"), point("endPoint")],
            "cw.fusion.SketchArc",
            |o, a| {
                add_curve(
                    o,
                    SketchCurveInput::ArcCenterStartEnd {
                        center: point_arg(&a[0])?,
                        start: point_arg(&a[1])?,
                        end: point_arg(&a[2])?,
                    },
                )
            },
        ),
    ]);
    arcs.push(method(
        "addByThreePoints",
        vec![point("startPoint"), point("point"), point("endPoint")],
        "cw.fusion.SketchArc",
        |o, a| {
            add_curve(
                o,
                SketchCurveInput::ThreePointArc {
                    points: [point_arg(&a[0])?, point_arg(&a[1])?, point_arg(&a[2])?],
                },
            )
        },
    ));
    arcs.push(method(
        "addFillet",
        vec![
            Param::new("firstEntity", object(CURVE)),
            point("firstEntityPoint"),
            Param::new("secondEntity", object(CURVE)),
            point("secondEntityPoint"),
            Param::new("radius", ParamType::Float),
        ],
        "cw.fusion.SketchArc",
        |o, a| {
            let (Curve(first, i, _), Curve(second, j, _)) = (input(&a[0])?, input(&a[2])?) else {
                return Err(invalid());
            };
            let (pa, pb) = (point_arg(&a[1])?, point_arg(&a[3])?);
            on(o, |d, s| {
                let Curves(k, _) = s else { unreachable!() };
                if first != k || second != k {
                    return Err(cw_design::DesignError::bad_call(
                        "curve belongs to a different sketch",
                    ));
                }
                let curves = [(curve(d, k, i)?.0, pa), (curve(d, k, j)?.0, pb)];
                let made = d.edit_sketch(
                    k,
                    cw_design::sketch_edits::SketchEdit::Fillet {
                        curves,
                        radius: a[4].as_float(),
                    },
                    "fillet sketch curves",
                )?;
                create_curve(d, k, made.start)
            })
        },
    ));
    let mut ellipses = collection_members("cw.fusion.SketchEllipse");
    ellipses.push(method(
        "add",
        vec![
            point("centerPoint"),
            point("majorAxisPoint"),
            point("point"),
        ],
        "cw.fusion.SketchEllipse",
        |o, a| {
            add_curve(
                o,
                SketchCurveInput::Ellipse {
                    center: point_arg(&a[0])?,
                    major: point_arg(&a[1])?,
                    point: point_arg(&a[2])?,
                },
            )
        },
    ));
    let mut conics = collection_members("cw.fusion.SketchConicCurve");
    conics.push(method(
        "add",
        vec![
            point("startPoint"),
            point("endPoint"),
            point("apexPoint"),
            Param::new("rhoValue", ParamType::Float),
        ],
        "cw.fusion.SketchConicCurve",
        |o, a| {
            add_curve(
                o,
                SketchCurveInput::Conic {
                    start: point_arg(&a[0])?,
                    end: point_arg(&a[1])?,
                    apex: point_arg(&a[2])?,
                    rho: a[3].as_float(),
                },
            )
        },
    ));
    let mut lines = collection_members("cw.fusion.SketchLine");
    lines.extend([
        method(
            "addByTwoPoints",
            vec![
                Param::new("startPoint", object(BASE)),
                Param::new("endPoint", object(BASE)),
            ],
            "cw.fusion.SketchLine",
            |o, a| {
                let Curves(k, _) = input(&ApiValue::Object(o.clone()))? else {
                    unreachable!()
                };
                let points = [point_input(&a[0], k)?, point_input(&a[1], k)?];
                on(o, |d, _| {
                    let i = match points {
                        [SketchPointInput::Position(p), SketchPointInput::Position(q)] => {
                            d.add_sketch_line(k, p, q)?
                        }
                        _ => d.add_sketch_curve_inputs(
                            k,
                            &[SketchCurveInput::SharedLine { points }],
                            "create sketch line",
                        )?,
                    };
                    create_curve(d, k, i)
                })
            },
        ),
        method(
            "addTwoPointRectangle",
            vec![point("pointOne"), point("pointTwo")],
            "cw.fusion.SketchLine[]",
            |o, a| rectangle(o, a, false),
        ),
        method(
            "addCenterPointRectangle",
            vec![point("centerPoint"), point("cornerPoint")],
            "cw.fusion.SketchLine[]",
            |o, a| rectangle(o, a, true),
        ),
    ]);
    let mut circles = collection_members("cw.fusion.SketchCircle");
    circles.push(method(
        "addByCenterRadius",
        vec![
            Param::new("centerPoint", object(BASE)),
            Param::new("radius", ParamType::Float),
        ],
        "cw.fusion.SketchCircle",
        |o, a| {
            let Curves(k, _) = input(&ApiValue::Object(o.clone()))? else {
                unreachable!()
            };
            let center = point_input(&a[0], k)?;
            let radius = a[1].as_float();
            on(o, |d, _| {
                let i = match center {
                    SketchPointInput::Position(p) => d.add_sketch_circle(k, p, radius)?,
                    SketchPointInput::Existing(center) => d.add_sketch_curve_inputs(
                        k,
                        &[SketchCurveInput::SharedCircle { center, radius }],
                        "create sketch circle",
                    )?,
                };
                create_curve(d, k, i)
            })
        },
    ));
    circles.extend([
        method(
            "addByTwoPoints",
            vec![point("pointOne"), point("pointTwo")],
            "cw.fusion.SketchCircle",
            |o, a| {
                add_curve(
                    o,
                    SketchCurveInput::TwoPointCircle {
                        points: [point_arg(&a[0])?, point_arg(&a[1])?],
                    },
                )
            },
        ),
        method(
            "addByThreePoints",
            vec![point("pointOne"), point("pointTwo"), point("pointThree")],
            "cw.fusion.SketchCircle",
            |o, a| {
                add_curve(
                    o,
                    SketchCurveInput::ThreePointCircle {
                        points: [point_arg(&a[0])?, point_arg(&a[1])?, point_arg(&a[2])?],
                    },
                )
            },
        ),
    ]);
    vec![
        class("cw::fusion::SketchCurves", Some(BASE), all),
        class(ARCS, Some(BASE), arcs),
        class(ELLIPSES, Some(BASE), ellipses),
        class(CONICS, Some(BASE), conics),
        class(LINES, Some(BASE), lines),
        class(CIRCLES, Some(BASE), circles),
        class(
            CURVE,
            Some(BASE),
            vec![
                prop("parentSketch", "cw.fusion.Sketch", |o| {
                    on(o, |d, s| {
                        let Curve(k, ..) = s else { unreachable!() };
                        Ok(item(d, Sketch(k)))
                    })
                }),
                prop_rw(
                    "isConstruction",
                    "bool",
                    |o| {
                        on(o, |d, s| {
                            let Curve(k, id, _) = s else { unreachable!() };
                            Ok(ApiValue::Bool(curve(d, k, id)?.1))
                        })
                    },
                    ParamType::Bool,
                    |o, v| {
                        on(o, |d, s| {
                            let Curve(k, id, _) = s else { unreachable!() };
                            d.set_sketch_curve_construction(k, curve(d, k, id)?.0, v.as_bool())
                        })
                    },
                ),
                method("deleteMe", vec![], "bool", |o, _| {
                    on(o, |d, s| {
                        let Curve(k, id, _) = s else { unreachable!() };
                        d.delete_sketch_curves(k, &[curve(d, k, id)?.0])?;
                        Ok(ApiValue::Bool(true))
                    })
                }),
            ],
        ),
        class(ARC, Some(CURVE), {
            let mut members = endpoints();
            members.push(center_member());
            members
        }),
        class(ELLIPSE, Some(CURVE), vec![center_member()]),
        class(CONIC, Some(CURVE), vec![]),
        class(LINE, Some(CURVE), endpoints()),
        class(CIRCLE, Some(CURVE), vec![center_member()]),
    ]
}
fn entry_name() -> MemberDef {
    prop_rw(
        "name",
        "str",
        |o| {
            on(o, |d, s| {
                let k = s.entry().expect("named timeline item");
                d.entry_name(k).map(ApiValue::Str)
            })
        },
        ParamType::Str,
        |o, v| {
            on(o, |d, s| {
                let k = s.entry().expect("named timeline item");
                d.set_entry_name(k, v.as_str()).map(drop)
            })
        },
    )
}
fn active(d: &Design, c: ComponentKey) -> DesignResult<()> {
    if c != d.active_component() {
        return Err(cw_design::DesignError::bad_call("inactive component"));
    }
    Ok(())
}
pub(super) fn install(classes: &mut Vec<ClassDef>) {
    let c = classes
        .iter_mut()
        .find(|c| c.class_type == "cw::fusion::Component")
        .unwrap();
    c.members.extend([
        prop("xConstructionAxis", "cw.fusion.ConstructionAxis", |o| {
            revolve::axis(o, OriginItem::XAxis)
        }),
        prop("yConstructionAxis", "cw.fusion.ConstructionAxis", |o| {
            revolve::axis(o, OriginItem::YAxis)
        }),
        prop("zConstructionAxis", "cw.fusion.ConstructionAxis", |o| {
            revolve::axis(o, OriginItem::ZAxis)
        }),
        prop("constructionPlanes", "cw.fusion.ConstructionPlanes", |o| {
            with(o, |d, t| {
                let T::Component(c) = t else { unreachable!() };
                Ok(item(d, Planes(c)))
            })
        }),
        prop("xYConstructionPlane", "cw.fusion.ConstructionPlane", |o| {
            origin(o, OriginItem::XyPlane)
        }),
        prop("xZConstructionPlane", "cw.fusion.ConstructionPlane", |o| {
            origin(o, OriginItem::XzPlane)
        }),
        prop("yZConstructionPlane", "cw.fusion.ConstructionPlane", |o| {
            origin(o, OriginItem::YzPlane)
        }),
        prop("sketches", "cw.fusion.Sketches", |o| {
            with(o, |d, t| {
                let T::Component(c) = t else { unreachable!() };
                Ok(item(d, Sketches(c)))
            })
        }),
        prop(
            "tSplineBodies",
            "cw.fusion.TSplineBodies",
            forms::component_bodies,
        ),
        prop(
            "tSplineManager",
            "cw.fusion.TSplineManager",
            forms::component_manager,
        ),
        prop("features", "cw.fusion.Features", |o| {
            with(o, |d, t| {
                let T::Component(c) = t else { unreachable!() };
                Ok(item(d, Features(c)))
            })
        }),
    ]);
    let mut sketches = collection_members("cw.fusion.Sketch");
    sketches.push(method(
        "add",
        vec![Param::new("planarEntity", object(PLANE))],
        "cw.fusion.Sketch",
        |o, a| {
            let plane = planes::key(&a[0])?;
            on(o, |d, s| {
                let Sketches(c) = s else { unreachable!() };
                active(d, c)?;
                let k = d.add_sketch_on_plane(None, &plane)?;
                Ok(item(d, Sketch(k)))
            })
        },
    ));
    let mut extrudes = collection_members("cw.fusion.ExtrudeFeature");
    extrudes.push(method(
        "addSimple",
        vec![
            Param::new("profile", object(PROFILE)),
            Param::new("distance", object("cw::core::ValueInput")),
            Param::new("operation", ParamType::Int),
        ],
        "cw.fusion.ExtrudeFeature",
        |o, a| {
            let Profile(k, index) = input(&a[0])? else {
                return Err(invalid());
            };
            let distance = paths::expression(&a[1], "cm")?;
            on(o, |d, s| {
                let Extrudes(c) = s else { unreachable!() };
                active(d, c)?;
                let entry = d.add_extrude_simple(k, index, &distance, to_i32(&a[2]))?;
                Ok(item(d, Extrude(entry)))
            })
        },
    ));
    classes.extend(bosses::classes());
    classes.extend(returns::classes());
    classes.extend(flanges::classes());
    classes.extend(holes::classes());
    classes.extend(combine::classes());
    classes.extend(split::classes());
    classes.extend(forms::classes());
    classes.extend(blend::classes());
    classes.extend(shell::classes());
    classes.extend(patterns::classes());
    classes.extend(scale::classes());
    classes.extend(motion::classes());
    classes.extend(revolve::classes());
    classes.extend(paths::classes());
    classes.extend(loft::classes());
    classes.extend(planes::classes());
    classes.extend(point_classes());
    classes.extend(curves());
    classes.extend(constraints::classes());
    classes.extend(dimensions::classes());
    classes.extend([
        class(
            PLANE,
            Some(BASE),
            vec![prop("name", "str", |o| {
                let plane = planes::key(&ApiValue::Object(o.clone()))?;
                access(None, |d| d.construction_name(&plane).map(ApiValue::Str))
            })],
        ),
        class("cw::fusion::Sketches", Some(BASE), sketches),
        class(
            SKETCH,
            Some(BASE),
            vec![
                entry_name(),
                prop("sketchDimensions", "cw.fusion.SketchDimensions", |o| {
                    on(o, |d, s| {
                        let Sketch(k) = s else { unreachable!() };
                        Ok(item(d, Dimensions(k)))
                    })
                }),
                prop(
                    "geometricConstraints",
                    "cw.fusion.GeometricConstraints",
                    |o| {
                        on(o, |d, s| {
                            let Sketch(k) = s else { unreachable!() };
                            Ok(item(d, Constraints(k)))
                        })
                    },
                ),
                prop("originPoint", "cw.fusion.SketchPoint", |o| {
                    on(o, |d, s| {
                        let Sketch(k) = s else { unreachable!() };
                        Ok(item(
                            d,
                            Point(k, d.sketch_point_id(k, SketchPointRef::Origin)?),
                        ))
                    })
                }),
                prop("sketchPoints", "cw.fusion.SketchPoints", |o| {
                    on(o, |d, s| {
                        let Sketch(k) = s else { unreachable!() };
                        Ok(item(d, Points(k)))
                    })
                }),
                prop("sketchCurves", "cw.fusion.SketchCurves", |o| {
                    on(o, |d, s| {
                        let Sketch(k) = s else { unreachable!() };
                        Ok(item(d, Curves(k, None)))
                    })
                }),
                prop("profiles", "cw.fusion.Profiles", |o| {
                    on(o, |d, s| {
                        let Sketch(k) = s else { unreachable!() };
                        Ok(item(d, Profiles(k)))
                    })
                }),
                method(
                    "sketchToModelSpace",
                    vec![point("sketchCoordinate")],
                    "cw.core.Point3D",
                    |o, a| convert(o, a, true),
                ),
                method(
                    "modelToSketchSpace",
                    vec![point("modelCoordinate")],
                    "cw.core.Point3D",
                    |o, a| convert(o, a, false),
                ),
            ],
        ),
        class(
            "cw::fusion::Profiles",
            Some(BASE),
            collection_members("cw.fusion.Profile"),
        ),
        class(
            PROFILE,
            Some(BASE),
            vec![prop("parentSketch", "cw.fusion.Sketch", |o| {
                on(o, |d, s| {
                    let Profile(k, _) = s else { unreachable!() };
                    Ok(item(d, Sketch(k)))
                })
            })],
        ),
        class(
            "cw::fusion::Features",
            Some(BASE),
            vec![
                paths::create_path(),
                prop("sweepFeatures", "cw.fusion.SweepFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Sweeps(c)))
                    })
                }),
                prop("pipeFeatures", "cw.fusion.PipeFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Pipes(c)))
                    })
                }),
                prop("loftFeatures", "cw.fusion.LoftFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Lofts(c)))
                    })
                }),
                prop("bossFeatures", "cw.fusion.BossFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Bosses(c)))
                    })
                }),
                prop("hemFeatures", "cw.fusion.HemFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Hems(c)))
                    })
                }),
                prop("unfoldFeatures", "cw.fusion.UnfoldFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Unfolds(c)))
                    })
                }),
                prop("refoldFeatures", "cw.fusion.RefoldFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Refolds(c)))
                    })
                }),
                prop("flangeFeatures", "cw.fusion.FlangeFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Flanges(c)))
                    })
                }),
                prop("holeFeatures", "cw.fusion.HoleFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Holes(c)))
                    })
                }),
                prop("moveFeatures", "cw.fusion.MoveFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Moves(c)))
                    })
                }),
                prop("scaleFeatures", "cw.fusion.ScaleFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Scales(c)))
                    })
                }),
                prop(
                    "circularPatternFeatures",
                    "cw.fusion.CircularPatternFeatures",
                    |o| {
                        on(o, |d, s| {
                            let Features(c) = s else { unreachable!() };
                            Ok(item(d, Radials(c)))
                        })
                    },
                ),
                prop(
                    "rectangularPatternFeatures",
                    "cw.fusion.RectangularPatternFeatures",
                    |o| {
                        on(o, |d, s| {
                            let Features(c) = s else { unreachable!() };
                            Ok(item(d, Grids(c)))
                        })
                    },
                ),
                prop("mirrorFeatures", "cw.fusion.MirrorFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Mirrors(c)))
                    })
                }),
                prop("shellFeatures", "cw.fusion.ShellFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Shells(c)))
                    })
                }),
                prop("filletFeatures", "cw.fusion.FilletFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Rounds(c)))
                    })
                }),
                prop("chamferFeatures", "cw.fusion.ChamferFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Bevels(c)))
                    })
                }),
                prop("formFeatures", "cw.fusion.FormFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Forms(c)))
                    })
                }),
                prop("splitBodyFeatures", "cw.fusion.SplitBodyFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Splits(c)))
                    })
                }),
                prop("combineFeatures", "cw.fusion.CombineFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Combines(c)))
                    })
                }),
                prop("revolveFeatures", "cw.fusion.RevolveFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Revolves(c)))
                    })
                }),
                prop("extrudeFeatures", "cw.fusion.ExtrudeFeatures", |o| {
                    on(o, |d, s| {
                        let Features(c) = s else { unreachable!() };
                        Ok(item(d, Extrudes(c)))
                    })
                }),
            ],
        ),
        class("cw::fusion::ExtrudeFeatures", Some(BASE), extrudes),
        class(
            EXTRUDE,
            Some(BASE),
            vec![
                entry_name(),
                prop("bodies", "cw.fusion.BRepBodies", |o| {
                    on(o, |d, s| {
                        let Extrude(k) = s else { unreachable!() };
                        Ok(item(d, Results(k)))
                    })
                }),
            ],
        ),
        ClassDef {
            class_type: "cw::fusion::FeatureOperations",
            base: None,
            kind: ClassKind::Enum(vec![
                ("JoinFeatureOperation", 0),
                ("CutFeatureOperation", 1),
                ("IntersectFeatureOperation", 2),
                ("NewBodyFeatureOperation", 3),
                ("NewComponentFeatureOperation", 4),
            ]),
            members: vec![],
        },
    ]);
}
fn convert(o: &ObjRef, a: &[ApiValue], to_model: bool) -> BindingResult<ApiValue> {
    let point = point_arg(&a[0])?;
    on(o, |d, s| {
        let Sketch(k) = s else { unreachable!() };
        let [x, y, z] = if to_model {
            d.sketch_to_model(k, point)?
        } else {
            d.sketch_model_to_sketch(k, point)?
        };
        Ok(wrap(Point3::new(x, y, z)))
    })
}
