//! Transfer edge selections in input order. Resolve the native body and
//! boundary handles just before submission so a stale set fails as a unit.
use super::*;
use cw_design::blends::{BlendDef, FilletBody};
use cw_design::types::BodyKey;
use std::cell::Cell;
use std::rc::Rc;

pub(super) const ROUND_LIST: &str = "cw::fusion::FilletFeatures";
pub(super) const ROUND: &str = "cw::fusion::FilletFeature";
pub(super) const BEVEL_LIST: &str = "cw::fusion::ChamferFeatures";
pub(super) const BEVEL: &str = "cw::fusion::ChamferFeature";
const ROUND_INPUT: &str = "cw::fusion::FilletFeatureInput";
const BEVEL_INPUT: &str = "cw::fusion::ChamferFeatureInput";
const ROUND_SETS: &str = "cw::fusion::FilletEdgeSetInputs";
const ROUNDS: &str = "cw::fusion::FilletEdgeSets";
const BEVELS: &str = "cw::fusion::ChamferEdgeSets";
const ROUND_SET: &str = "cw::fusion::ConstantRadiusFilletEdgeSetInput";
const FINISHED_ROUND: &str = "cw::fusion::ConstantRadiusFilletEdgeSet";
const BEVEL_SET: &str = "cw::fusion::EqualDistanceChamferEdgeSet";
const VALUE: &str = "cw::core::ValueInput";

#[derive(Clone)]
struct Pending {
    owner: ComponentKey,
    bevel: bool,
    rolling: Cell<bool>,
    groups: RefCell<Vec<ObjRef>>,
}
struct Draft(Rc<Pending>);
struct EdgeSet {
    bevel: bool,
    selection: RefCell<ObjRef>,
    length: RefCell<ValueInput>,
    tangent: Cell<bool>,
}
impl ApiObject for EdgeSet {
    fn object_type(&self) -> String {
        if self.bevel { BEVEL_SET } else { ROUND_SET }.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        boundary(&self.selection.borrow()).is_ok()
    }
}
impl ApiObject for Draft {
    fn object_type(&self) -> String {
        if self.0.bevel {
            BEVEL_INPUT
        } else {
            ROUND_INPUT
        }
        .into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(None, |d| d.component_name(self.0.owner)).is_ok()
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Created(ComponentKey, EntryKey, bool);
enum Sets {
    Input(Rc<Pending>),
    Output(Created),
}
impl ApiObject for Sets {
    fn object_type(&self) -> String {
        match self {
            Self::Input(r) if !r.bevel => ROUND_SETS,
            Self::Output(Created(_, _, false)) => ROUNDS,
            _ => BEVELS,
        }
        .into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        match self {
            Self::Input(r) => access(None, |d| d.component_name(r.owner)).is_ok(),
            Self::Output(created) => created.live(),
        }
    }
}
impl Created {
    fn live(self) -> bool {
        access(Some(self.0), |d| Ok(d.blend_definition(self.1).is_some())).unwrap_or(false)
    }
    fn sets(self, d: &Design) -> DesignResult<Vec<bool>> {
        match d.blend_definition(self.1) {
            Some((BlendDef::Fillet(f), _)) if !self.2 => {
                let FilletBody::EdgeSets(sets) = f.body else {
                    return Ok(vec![]);
                };
                Ok(sets.iter().map(|s| s.is_tangent_chain).collect())
            }
            Some((BlendDef::Chamfer(c), _)) if self.2 => {
                Ok(c.edge_sets.iter().map(|s| s.is_tangent_chain).collect())
            }
            _ => Err(cw_design::DesignError::bad_call("missing edge blend")),
        }
    }
}
#[derive(Debug, PartialEq, Eq)]
struct Actual(Created, usize);
impl ApiObject for Actual {
    fn object_type(&self) -> String {
        if self.0.2 { BEVEL_SET } else { FINISHED_ROUND }.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>() == Some(self)
    }
    fn is_valid(&self) -> bool {
        access(Some(self.0.0), |d| Ok(self.0.sets(d)?.len() > self.1)).unwrap_or(false)
    }
}

fn boundary(selection: &ObjRef) -> BindingResult<(BodyKey, Vec<u32>)> {
    let members = downcast::<ObjectCollectionObject>(selection, OBJECT_COLLECTION)?.items();
    let mut owner = None;
    let mut edges = Vec::new();
    for entity in &members {
        let Some((body, "edge", edge)) = brep::boundary::reference(entity) else {
            return Err(BindingError::Runtime("expected a solid edge".into()));
        };
        let body = combine::body(body)?;
        if owner.replace(body).is_some_and(|q| q != body) || edges.contains(&edge) {
            return Err(BindingError::Runtime(
                "select different edges of one solid".into(),
            ));
        }
        edges.push(edge);
    }
    Ok((
        owner.ok_or_else(|| BindingError::Runtime("select at least one edge".into()))?,
        edges,
    ))
}
fn create(o: &ObjRef, _: &[ApiValue]) -> BindingResult<ApiValue> {
    on(o, |_, s| {
        let (c, bevel) = match s {
            Rounds(c) => (c, false),
            Bevels(c) => (c, true),
            _ => unreachable!(),
        };
        Ok(ApiValue::Object(ObjRef::new(Draft(Rc::new(Pending {
            owner: c,
            bevel,
            rolling: Cell::new(true),
            groups: RefCell::new(vec![]),
        })))))
    })
}

fn groups(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Draft>() {
        return Ok(ApiValue::Object(ObjRef::new(Sets::Input(r.0.clone()))));
    }
    on(o, |d, s| {
        let created = Created(
            d.root_component_key(),
            s.entry().expect("blend"),
            matches!(s, Bevel(_)),
        );
        Ok(ApiValue::Object(ObjRef::new(Sets::Output(created))))
    })
}
fn add_set(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let Sets::Input(req) = downcast::<Sets>(o, "edge sets")? else {
        return Err(invalid());
    };
    let selection = a[0].as_object().ok_or_else(invalid)?;
    let (body, _) = boundary(selection)?;
    access(None, |d| combine::resolve(d, req.owner, &[body]))?;
    let next = ObjRef::new(EdgeSet {
        bevel: req.bevel,
        selection: RefCell::new(selection.clone()),
        length: RefCell::new(paths::scalar(&a[1])?),
        tangent: Cell::new(a[2].as_bool()),
    });
    req.groups.borrow_mut().push(next.clone());
    Ok(ApiValue::Object(next))
}
fn submit(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let draft = downcast::<Draft>(a[0].as_object().ok_or_else(invalid)?, "edge input")?;
    let req = &draft.0;
    let mut sets = Vec::new();
    for group in req.groups.borrow().iter() {
        let q = downcast::<EdgeSet>(group, "edge set")?;
        let (owner, ids) = boundary(&q.selection.borrow())?;
        let expression = paths::text_value(&q.length.borrow(), "cm");
        sets.push((owner, ids, expression, q.tangent.get()));
    }
    on(o, |d, s| {
        let (component, bevel) = match s {
            Rounds(c) => (c, false),
            Bevels(c) => (c, true),
            _ => unreachable!(),
        };
        active(d, component)?;
        if component != req.owner || bevel != req.bevel {
            return Err(cw_design::DesignError::bad_call("foreign blend input"));
        }
        let Some((body, ..)) = sets.first() else {
            return Err(cw_design::DesignError::bad_call(
                "the input needs an edge set",
            ));
        };
        let slot = combine::resolve(d, component, &[*body])?[0];
        let solids = d.solid_bodies();
        let native = solids[slot].edges();
        let mut selections = Vec::new();
        for (owner, ids, size, chain) in &sets {
            if owner != body {
                return Err(cw_design::DesignError::bad_call(
                    "select edges of the same body",
                ));
            }
            let slots = ids
                .iter()
                .map(|&id| {
                    native
                        .iter()
                        .position(|edge| edge.index() == id)
                        .ok_or_else(|| cw_design::DesignError::bad_call("stale edge"))
                })
                .collect::<DesignResult<Vec<_>>>()?;
            selections.push(cw_design::EdgeGroup {
                slots,
                size: size.clone(),
                tangent: *chain,
            });
        }
        let k = d.blend_solid_edges(slot, &selections, bevel, req.rolling.get())?;
        Ok(item(d, if bevel { Bevel(k) } else { Round(k) }))
    })
}

fn chain(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<EdgeSet>() {
        return Ok(ApiValue::Bool(r.tangent.get()));
    }
    let Actual(q, i) = downcast::<Actual>(o, "edge set")?;
    access(Some(q.0), |d| {
        Ok(q.sets(d)?
            .get(*i)
            .copied()
            .map_or(ApiValue::None, ApiValue::Bool))
    })
}

fn dimension(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<EdgeSet>() {
        return Ok(ApiValue::Object(ObjRef::new(Input(
            r.length.borrow().clone(),
        ))));
    }
    let Actual(q, i) = downcast::<Actual>(o, "edge set")?;
    access(Some(q.0), |d| {
        let role = if q.2 { "Distance" } else { "Radius" };
        let mut n = 0;
        for p in d.entry_parameters(q.1) {
            if d.parameter_role(p)?.as_deref() == Some(role) {
                if n == *i {
                    return Ok(value(d, T::Parameter(p, false)));
                }
                n += 1;
            }
        }
        Ok(ApiValue::None)
    })
}
fn rolling(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Draft>() {
        return Ok(ApiValue::Bool(r.0.rolling.get()));
    }
    on(o, |d, s| {
        let Round(k) = s else { unreachable!() };
        Ok(ApiValue::Bool(
            matches!(d.blend_definition(k),Some((BlendDef::Fillet(ref f),_)) if f.is_rolling_ball_corner),
        ))
    })
}
fn group_members() -> Vec<MemberDef> {
    vec![
        prop("count", "int", |o| {
            let n = match downcast::<Sets>(o, "edge sets")? {
                Sets::Input(r) => r.groups.borrow().len(),
                Sets::Output(q) => access(Some(q.0), |d| q.sets(d).map(|v| v.len()))?,
            };
            Ok(ApiValue::Int(n as i64))
        }),
        method(
            "item",
            vec![Param::new("index", ParamType::Int)],
            "cw.core.Base",
            |o, a| {
                let Some(i) = index_of(&a[0]) else {
                    return Ok(ApiValue::None);
                };
                match downcast::<Sets>(o, "edge sets")? {
                    Sets::Input(r) => Ok(r
                        .groups
                        .borrow()
                        .get(i)
                        .cloned()
                        .map_or(ApiValue::None, ApiValue::Object)),
                    Sets::Output(q) => access(Some(q.0), |d| {
                        Ok(if i < q.sets(d)?.len() {
                            ApiValue::Object(ObjRef::new(Actual(*q, i)))
                        } else {
                            ApiValue::None
                        })
                    }),
                }
            },
        ),
    ]
}
fn group_add(bevel: bool) -> MemberDef {
    let (method_name, entities, size, ty) = if bevel {
        (
            "addEqualDistanceChamferEdgeSet",
            "edges",
            "distance",
            "cw.fusion.EqualDistanceChamferEdgeSet",
        )
    } else {
        (
            "addConstantRadiusEdgeSet",
            "entities",
            "radius",
            "cw.fusion.ConstantRadiusFilletEdgeSetInput",
        )
    };
    method(
        method_name,
        vec![
            Param::new(entities, object(OBJECT_COLLECTION)),
            Param::new(size, object(VALUE)),
            Param::new("isTangentChain", ParamType::Bool),
        ],
        ty,
        add_set,
    )
}
fn edge_list() -> MemberDef {
    prop_rw(
        "entities",
        "cw.core.ObjectCollection",
        |o| {
            let r = downcast::<EdgeSet>(o, "edge set")?;
            Ok(ApiValue::Object(r.selection.borrow().clone()))
        },
        object(OBJECT_COLLECTION),
        |o, v| {
            let list = v.as_object().ok_or_else(invalid)?;
            boundary(list)?;
            downcast::<EdgeSet>(o, "edge set")?
                .selection
                .replace(list.clone());
            Ok(())
        },
    )
}
fn collection(
    ty: &'static str,
    feature: &'static str,
    rq: &'static str,
    create_name: &'static str,
) -> ClassDef {
    let mut m = collection_members(feature);
    m.extend([
        method(create_name, vec![], "cw.core.Base", create),
        method(
            "add",
            vec![Param::new("input", object(rq))],
            feature,
            submit,
        ),
    ]);
    class(ty, Some(BASE), m)
}
fn members() -> Vec<MemberDef> {
    vec![
        entry_name(),
        prop("bodies", "cw.fusion.BRepBodies", |o| {
            on(o, |d, s| Ok(item(d, Results(s.entry().expect("blend")))))
        }),
    ]
}
pub(super) fn classes() -> Vec<ClassDef> {
    let mut bevel_sets = group_members();
    bevel_sets.push(group_add(true));
    let mut round_sets = group_members();
    round_sets.push(group_add(false));
    let mut fillet = members();
    fillet.extend([
        prop("edgeSets", "cw.fusion.FilletEdgeSets", groups),
        prop("isRollingBallCorner", "bool", rolling),
    ]);
    let mut chamfer = members();
    chamfer.push(prop("edgeSets", "cw.fusion.ChamferEdgeSets", groups));
    vec![
        collection(
            ROUND_LIST,
            "cw.fusion.FilletFeature",
            ROUND_INPUT,
            "createInput",
        ),
        collection(
            BEVEL_LIST,
            "cw.fusion.ChamferFeature",
            BEVEL_INPUT,
            "createInput2",
        ),
        class(
            ROUND_INPUT,
            Some(BASE),
            vec![
                prop("edgeSetInputs", "cw.fusion.FilletEdgeSetInputs", groups),
                prop_rw(
                    "isRollingBallCorner",
                    "bool",
                    rolling,
                    ParamType::Bool,
                    |o, v| {
                        downcast::<Draft>(o, ROUND_INPUT)?
                            .0
                            .rolling
                            .set(v.as_bool());
                        Ok(())
                    },
                ),
            ],
        ),
        class(
            BEVEL_INPUT,
            Some(BASE),
            vec![prop("chamferEdgeSets", "cw.fusion.ChamferEdgeSets", groups)],
        ),
        class(ROUND_SETS, Some(BASE), round_sets),
        class(ROUNDS, Some(BASE), group_members()),
        class(BEVELS, Some(BASE), bevel_sets),
        class(
            ROUND_SET,
            Some(BASE),
            vec![
                edge_list(),
                prop_rw(
                    "radius",
                    "cw.core.ValueInput",
                    dimension,
                    object(VALUE),
                    |o, v| {
                        downcast::<EdgeSet>(o, ROUND_SET)?
                            .length
                            .replace(paths::scalar(&v)?);
                        Ok(())
                    },
                ),
            ],
        ),
        class(
            FINISHED_ROUND,
            Some(BASE),
            vec![
                prop("radius", "cw.fusion.ModelParameter", dimension),
                prop("isTangentChain", "bool", chain),
            ],
        ),
        class(
            BEVEL_SET,
            Some(BASE),
            vec![
                prop("distance", "cw.fusion.ModelParameter", dimension),
                prop("isTangentChain", "bool", chain),
            ],
        ),
        class(ROUND, Some(BASE), fillet),
        class(BEVEL, Some(BASE), chamfer),
    ]
}
