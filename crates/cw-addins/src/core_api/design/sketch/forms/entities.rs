use super::*;
use cw_math::{Matrix4, Vector3};
use cw_tspline::{Cage, Entity, EntityTarget as Target};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Vertex,
    Edge,
    Face,
    Grip,
}
use Kind::*;

impl Kind {
    fn class(self) -> &'static str {
        match self {
            Vertex => "cw::fusion::TSplineVertex",
            Edge => "cw::fusion::TSplineEdge",
            Face => "cw::fusion::TSplineFace",
            Grip => "cw::fusion::TSplineGrip",
        }
    }
    fn collection(self) -> &'static str {
        match self {
            Vertex => "cw::fusion::TSplineVertices",
            Edge => "cw::fusion::TSplineEdges",
            Face => "cw::fusion::TSplineFaces",
            Grip => "cw::fusion::TSplineGrips",
        }
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Element {
    pub(super) body: Reference,
    kind: Kind,
    index: u32,
}

pub(super) fn missing() -> cw_design::DesignError {
    cw_design::DesignError::bad_call("invalid control cage entity")
}

impl Element {
    pub(super) fn target(self, c: &Cage) -> DesignResult<Target> {
        match self.kind {
            Vertex => c.vertex_id(self.index).map(Target::Vertex),
            Edge => c.edge_id(self.index).map(Target::Edge),
            Face => c.face_id(self.index).map(Target::Face),
            Grip => c.grip_id(self.index).map(Target::Grip),
        }
        .ok_or_else(missing)
    }
    fn read<R>(
        self,
        work: impl FnOnce(&TsplineBody, Target) -> DesignResult<R>,
    ) -> BindingResult<R> {
        self.body.get(|b| work(b, self.target(b.cage())?))
    }
    fn object(self) -> ApiValue {
        ApiValue::Object(ObjRef::new(self))
    }
    fn vertex(self, index: u32) -> ApiValue {
        Self {
            kind: Vertex,
            index,
            ..self
        }
        .object()
    }
}
pub(super) fn handle(key: Reference, b: &TsplineBodies, e: Entity) -> DesignResult<ObjRef> {
    for (body, net) in b.bodies().iter().enumerate() {
        let key = Reference { body, ..key };
        let (kind, index) = match e.target {
            Target::Body(id) if id == net.serial() => return Ok(ObjRef::new(key)),
            Target::Vertex(id) if net.vertex(id).is_some() => (Vertex, id.index()),
            Target::Edge(id) if net.edge(id).is_some() => (Edge, id.index()),
            Target::Face(id) if net.face(id).is_some() => (Face, id.index()),
            Target::Grip(id) if net.grip(id).is_some() => (Grip, id.index()),
            _ => continue,
        };
        return Ok(ObjRef::new(Element {
            body: key,
            kind,
            index,
        }));
    }
    Err(missing())
}
impl ApiObject for Element {
    fn object_type(&self) -> String {
        self.kind.class().into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>() == Some(self)
    }
    fn is_valid(&self) -> bool {
        self.read(|_, _| Ok(())).is_ok()
    }
}
fn element(o: &ObjRef) -> BindingResult<Element> {
    downcast::<Element>(o, "TSpline entity").copied()
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Members {
    body: Reference,
    parent: Option<Element>,
    kind: Kind,
}
impl Members {
    fn indices(self, c: &Cage) -> DesignResult<Vec<u32>> {
        let parent = self.parent.map(|e| e.target(c)).transpose()?;
        Ok(match (parent, self.kind) {
            (None, Vertex) => c.vertices().map(|v| v.id().index()).collect(),
            (None, Grip) => c.grips().map(|v| v.id().index()).collect(),
            (None, Edge) => c.edges().map(|v| v.id().index()).collect(),
            (None, Face) => c.faces().map(|v| v.id().index()).collect(),
            (Some(Target::Vertex(i)), Grip) => c
                .vertex(i)
                .unwrap()
                .grips()
                .iter()
                .map(|g| g.index())
                .collect(),
            (Some(Target::Vertex(i)), Face) => {
                c.vertex_faces(i).iter().map(|f| f.index()).collect()
            }
            (Some(Target::Vertex(i)), Edge) => c
                .vertex(i)
                .unwrap()
                .edges()
                .iter()
                .map(|e| e.index())
                .collect(),
            (Some(Target::Edge(i)), Face) => c
                .edge(i)
                .unwrap()
                .faces()
                .iter()
                .map(|f| f.index())
                .collect(),
            (Some(Target::Face(i)), Edge) => c
                .face(i)
                .unwrap()
                .edges()
                .iter()
                .map(|e| e.index())
                .collect(),
            (Some(Target::Face(i)), Vertex) => c
                .face(i)
                .unwrap()
                .vertices()
                .iter()
                .map(|v| v.index())
                .collect(),
            _ => return Err(missing()),
        })
    }
}
impl ApiObject for Members {
    fn object_type(&self) -> String {
        self.kind.collection().into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>() == Some(self)
    }
    fn is_valid(&self) -> bool {
        self.body.get(|b| self.indices(b.cage())).is_ok()
    }
}
fn members(o: &ObjRef) -> BindingResult<Members> {
    downcast::<Members>(o, "TSpline collection").copied()
}
fn children(o: &ObjRef, kind: Kind) -> BindingResult<ApiValue> {
    let parent = o.downcast::<Element>().copied();
    let body = match parent {
        Some(e) => e.body,
        None => body(o)?,
    };
    Ok(ApiValue::Object(ObjRef::new(Members {
        body,
        parent,
        kind,
    })))
}
fn vertices() -> MemberDef {
    prop("vertices", "cw.fusion.TSplineVertices", |o| {
        children(o, Vertex)
    })
}
fn faces() -> MemberDef {
    prop("faces", "cw.fusion.TSplineFaces", |o| children(o, Face))
}
fn edges() -> MemberDef {
    prop("edges", "cw.fusion.TSplineEdges", |o| children(o, Edge))
}
fn grips() -> MemberDef {
    prop("grips", "cw.fusion.TSplineGrips", |o| children(o, Grip))
}

fn modify(
    o: &ObjRef,
    edit: impl FnOnce(&mut TsplineBody, Option<Entity>) -> (bool, Option<TsplineError>),
) -> BindingResult<ApiValue> {
    let part = o.downcast::<Element>().copied();
    let r = match part {
        Some(e) => e.body,
        None => body(o)?,
    };
    r.edit(|b| {
        let entity = part
            .map(|e| {
                e.target(b.cage()).map(|target| Entity {
                    target,
                    occurrence: None,
                })
            })
            .transpose()?;
        set_result(edit(b, entity))?;
        Ok(ApiValue::Bool(true))
    })
}
fn common(ty: &'static str) -> Vec<MemberDef> {
    vec![
        prop("nativeObject", ty, |o| Ok(ApiValue::Object(o.clone()))),
        prop("assemblyContext", "cw.fusion.Occurrence", |_| {
            Ok(ApiValue::None)
        }),
        method(
            "move",
            vec![Param::new("vector", object(Vector3::CLASS))],
            "bool",
            |o, a| {
                let v = arg::<Vector3>(&a[0])?;
                modify(o, |b, e| match e {
                    Some(e) => b.move_entity(&e, v),
                    None => b.move_by(v),
                })
            },
        ),
        method(
            "transform",
            vec![Param::new("matrix", object(Matrix4::CLASS))],
            "bool",
            |o, a| {
                let m = arg::<Matrix4>(&a[0])?;
                modify(o, |b, e| match e {
                    Some(e) => b.transform_entity(&e, &m),
                    None => b.transform(&m),
                })
            },
        ),
    ]
}
fn bounds() -> MemberDef {
    prop("boundingBox", "cw.core.BoundingBox3D", |o| {
        let bounds = if let Some(e) = o.downcast::<Element>() {
            e.read(|b, t| b.entity_bounding_box(t).ok_or_else(missing))?
        } else {
            body(o)?.get(|b| b.bounding_box().map_err(convert))?
        };
        Ok(wrap(cw_brep::BoundingBox3D::create(
            bounds.min(),
            bounds.max(),
        )))
    })
}
pub(super) fn body_members() -> Vec<MemberDef> {
    let mut attrs = common("cw.fusion.TSplineBody");
    attrs.extend([
        vertices(),
        faces(),
        edges(),
        grips(),
        bounds(),
        prop("entityToken", "str", |o| {
            body(o)?.get(|b| Ok(ApiValue::Str(b.entity_token().into())))
        }),
    ]);
    attrs
}
fn endpoint(o: &ObjRef, start: bool) -> BindingResult<ApiValue> {
    let e = element(o)?;
    e.read(|b, t| {
        let Target::Edge(id) = t else {
            return Err(missing());
        };
        let edge = b.edge(id).ok_or_else(missing)?;
        Ok(e.vertex(if start { edge.start() } else { edge.end() }.index()))
    })
}
fn attributes(kind: Kind) -> Vec<MemberDef> {
    let mut attrs = common(match kind {
        Vertex => "cw.fusion.TSplineVertex",
        Face => "cw.fusion.TSplineFace",
        Edge => "cw.fusion.TSplineEdge",
        Grip => "cw.fusion.TSplineGrip",
    });
    attrs.push(prop("parentBody", "cw.fusion.TSplineBody", |o| {
        Ok(element(o)?.body.object())
    }));
    if kind == Face || kind == Edge {
        attrs.push(bounds())
    }
    match kind {
        Vertex => attrs.extend([
            edges(),
            faces(),
            grips(),
            prop("geometry", "cw.core.Point3D", |o| {
                element(o)?.read(|b, t| {
                    let Target::Vertex(id) = t else {
                        return Err(missing());
                    };
                    Ok(wrap(b.vertex(id).ok_or_else(missing)?.position()))
                })
            }),
            prop("smoothGeometry", "cw.core.Point3D", |o| {
                element(o)?.read(|b, t| {
                    let Target::Vertex(id) = t else {
                        return Err(missing());
                    };
                    Ok(b.vertex_smooth_geometry(id).map_or(ApiValue::None, wrap))
                })
            }),
        ]),
        Face => attrs.extend([
            vertices(),
            edges(),
            prop("sideCount", "int", |o| {
                element(o)?.read(|b, t| {
                    let Target::Face(id) = t else {
                        return Err(missing());
                    };
                    Ok(ApiValue::Int(
                        b.face(id).ok_or_else(missing)?.edges().len() as i64
                    ))
                })
            }),
        ]),
        Edge => attrs.extend([
            faces(),
            prop("startVertex", "cw.fusion.TSplineVertex", |o| {
                endpoint(o, true)
            }),
            prop("endVertex", "cw.fusion.TSplineVertex", |o| {
                endpoint(o, false)
            }),
            prop("isDegenerate", "bool", |o| {
                element(o)?.read(|b, t| {
                    let Target::Edge(id) = t else {
                        return Err(missing());
                    };
                    Ok(ApiValue::Bool(b.cage().is_degenerate(id)))
                })
            }),
            prop_rw(
                "isCreased",
                "bool",
                |o| {
                    element(o)?.read(|b, t| {
                        let Target::Edge(id) = t else {
                            return Err(missing());
                        };
                        Ok(ApiValue::Bool(b.edge(id).ok_or_else(missing)?.is_creased()))
                    })
                },
                ParamType::Bool,
                |o, v| {
                    let e = element(o)?;
                    e.body.edit(|b| {
                        let Target::Edge(id) = e.target(b.cage())? else {
                            return Err(missing());
                        };
                        set_result(b.set_edge_is_creased(id, v.as_bool()))
                    })
                },
            ),
        ]),
        Grip => attrs.extend([
            prop("parentVertex", "cw.fusion.TSplineVertex", |o| {
                let e = element(o)?;
                e.read(|b, t| {
                    let Target::Grip(id) = t else {
                        return Err(missing());
                    };
                    Ok(e.vertex(b.grip(id).ok_or_else(missing)?.vertex().index()))
                })
            }),
            prop("geometry", "cw.core.Point3D", |o| {
                element(o)?.read(|b, t| {
                    let Target::Grip(id) = t else {
                        return Err(missing());
                    };
                    Ok(wrap(b.grip(id).ok_or_else(missing)?.position()))
                })
            }),
            prop("isTangency", "bool", |o| {
                element(o)?.read(|b, t| {
                    let Target::Grip(id) = t else {
                        return Err(missing());
                    };
                    Ok(ApiValue::Bool(
                        b.grip(id).ok_or_else(missing)?.is_tangency(),
                    ))
                })
            }),
            prop_rw(
                "isLinked",
                "bool",
                |o| {
                    element(o)?.read(|b, t| {
                        let Target::Grip(id) = t else {
                            return Err(missing());
                        };
                        Ok(ApiValue::Bool(b.grip(id).ok_or_else(missing)?.is_linked()))
                    })
                },
                ParamType::Bool,
                |o, v| {
                    let e = element(o)?;
                    e.body.edit(|b| {
                        let Target::Grip(id) = e.target(b.cage())? else {
                            return Err(missing());
                        };
                        set_result(b.set_grip_is_linked(id, v.as_bool()))
                    })
                },
            ),
        ]),
    }
    attrs
}
pub(super) fn classes() -> Vec<ClassDef> {
    let mut classes = Vec::new();
    for kind in [Face, Edge, Vertex, Grip] {
        classes.push(class(kind.class(), Some(BASE), attributes(kind)));
        classes.push(class(
            kind.collection(),
            Some(BASE),
            vec![
                prop("count", "int", |o| {
                    let list = members(o)?;
                    list.body
                        .get(|b| Ok(ApiValue::Int(list.indices(b.cage())?.len() as i64)))
                }),
                method(
                    "item",
                    vec![Param::new("index", ParamType::Int)],
                    "object",
                    |o, a| {
                        let list = members(o)?;
                        list.body.get(|b| {
                            let entries = list.indices(b.cage())?;
                            Ok(index_of(&a[0]).and_then(|i| entries.get(i)).map_or(
                                ApiValue::None,
                                |&index| {
                                    Element {
                                        body: list.body,
                                        kind: list.kind,
                                        index,
                                    }
                                    .object()
                                },
                            ))
                        })
                    },
                ),
            ],
        ));
    }
    classes
}
