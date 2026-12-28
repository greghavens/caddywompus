//! Design-side subentities retain the body and its kernel handle.
use super::*;
use cw_brep::facet::face::{FaceSettings, edge_points};
use cw_math::BoundingBox3;

const FACES: &str = "cw::fusion::BRepFaces";
const EDGES: &str = "cw::fusion::BRepEdges";
const FACE: &str = "cw::fusion::BRepFace";
const VERTICES: &str = "cw::fusion::BRepVertices";
const VERTEX: &str = "cw::fusion::BRepVertex";
const EDGE: &str = "cw::fusion::BRepEdge";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Part {
    Faces,
    SideFaces,
    Edges(Option<u32>),
    Face(u32),
    Edge(u32),
    Vertices,
    Vertex(u32),
}
#[derive(Debug, PartialEq)]
struct Member(ObjRef, Part);
use Part as P;
impl ApiObject for Member {
    fn object_type(&self) -> String {
        match self.1 {
            P::Faces | P::SideFaces => FACES,
            P::Edges(_) => EDGES,
            P::Face(_) => FACE,
            P::Edge(_) => EDGE,
            P::Vertices => VERTICES,
            P::Vertex(_) => VERTEX,
        }
        .into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>() == Some(self)
    }
    fn is_valid(&self) -> bool {
        self.0.object().is_valid()
            && inspect(&self.0, |b| {
                Ok(match self.1 {
                    P::Faces | P::SideFaces | P::Edges(None) | P::Vertices => true,
                    P::Vertex(i) => b.vertices().iter().any(|v| v.index() == i),
                    P::Face(i) | P::Edges(Some(i)) => b.faces().iter().any(|f| f.index() == i),
                    P::Edge(i) => b.edges().iter().any(|e| e.index() == i),
                })
            })
            .unwrap_or(false)
    }
}
fn member(o: &ObjRef) -> BindingResult<&Member> {
    downcast(o, "boundary")
}
fn child(owner: &ObjRef, kind: Part) -> ApiValue {
    ApiValue::Object(ObjRef::new(Member(owner.clone(), kind)))
}

pub(in crate::core_api::design) fn reference(o: &ObjRef) -> Option<(&ObjRef, &'static str, u32)> {
    let Member(owner, t) = o.downcast::<Member>()?;
    match t {
        P::Face(k) => Some((owner, "face", *k)),
        P::Edge(k) => Some((owner, "edge", *k)),
        P::Vertex(k) => Some((owner, "vertex", *k)),
        _ => None,
    }
}
pub(in crate::core_api::design) fn object(owner: &ObjRef, face: bool, index: u32) -> ApiValue {
    child(owner, if face { P::Face(index) } else { P::Edge(index) })
}
pub(in crate::core_api::design) fn vertex(owner: &ObjRef, index: u32) -> ApiValue {
    child(owner, P::Vertex(index))
}
fn contents(b: &BRepBody, part: Part) -> BindingResult<Vec<Part>> {
    match part {
        P::Faces | P::SideFaces => Ok(b
            .faces()
            .into_iter()
            .map(|id| P::Face(id.index()))
            .collect()),
        P::Edges(None) => Ok(b
            .edges()
            .into_iter()
            .map(|id| P::Edge(id.index()))
            .collect()),
        P::Face(i) | P::Edges(Some(i)) => {
            let slot = b
                .faces()
                .into_iter()
                .find(|id| id.index() == i)
                .and_then(|id| b.face_slot(id))
                .ok_or_else(invalid)?;
            Ok(b.topology()
                .face_edges(slot)
                .into_iter()
                .map(|id| P::Edge(id.index()))
                .collect())
        }
        P::Vertices => Ok(b
            .vertices()
            .into_iter()
            .map(|v| P::Vertex(v.index()))
            .collect()),
        P::Vertex(_) | P::Edge(_) => Ok(vec![part]),
    }
}

pub(in crate::core_api::design) fn side_faces(body: &ObjRef) -> ApiValue {
    child(body, P::SideFaces)
}

fn list(o: &ObjRef) -> BindingResult<Vec<Part>> {
    let m = member(o)?;
    if matches!(m.1, P::SideFaces) {
        let view = downcast::<super::super::sheet::SheetView>(&m.0, "flat body")?;
        return Ok(view
            .pattern()?
            .side_faces()
            .into_iter()
            .map(|f| P::Face(f.index()))
            .collect());
    }
    inspect(&m.0, |b| contents(b, m.1))
}

fn bbox(o: &ObjRef) -> BindingResult<ApiValue> {
    let m = member(o)?;
    inspect(&m.0, |b| {
        let settings = FaceSettings {
            surface_tol: 0.001,
            normal_tol: 5.,
            max_edge_length: 0.,
            grid_aspect_ratio: 0.,
        };
        let points = edge_points(b, &settings).map_err(|_| invalid())?;
        let mut coords = vec![];
        for part in contents(b, m.1)? {
            if let P::Edge(i) = part
                && let Some(id) = b.edges().into_iter().find(|e| e.index() == i)
                && let Some(ps) = points.get(&id)
            {
                coords.extend(ps.iter().map(|v| v.point));
            }
        }
        // A closed face without boundary edges occupies the entire body.
        let bound = BoundingBox3::from_points(&coords).unwrap_or_else(|| b.bounding_box());
        Ok(wrap(Box3::create(bound.min, bound.max)))
    })
}

fn collection_class(ty: &'static str, entry: &'static str) -> ClassDef {
    class(
        ty,
        Some(BASE),
        vec![
            prop("count", "int", |o| Ok(ApiValue::Int(list(o)?.len() as i64))),
            method(
                "item",
                vec![Param::new("index", ParamType::Int)],
                entry,
                |o, a| {
                    let parts = list(o)?;
                    let owner = &member(o)?.0;
                    Ok(index_of(&a[0])
                        .and_then(|idx| parts.get(idx))
                        .map_or(ApiValue::None, |&part| child(owner, part)))
                },
            ),
        ],
    )
}
pub(super) fn install(classes: &mut Vec<ClassDef>) {
    let body = classes.iter_mut().find(|c| c.class_type == BODY).unwrap();
    body.members.extend([
        prop("vertices", "cw.fusion.BRepVertices", |o| {
            Ok(child(o, P::Vertices))
        }),
        prop("faces", "cw.fusion.BRepFaces", |o| Ok(child(o, P::Faces))),
        prop("edges", "cw.fusion.BRepEdges", |o| {
            Ok(child(o, P::Edges(None)))
        }),
    ]);
    let props = || {
        vec![
            prop("body", "cw.fusion.BRepBody", |o| {
                Ok(ApiValue::Object(member(o)?.0.clone()))
            }),
            prop("boundingBox", "cw.core.BoundingBox3D", bbox),
        ]
    };
    let mut face = class(FACE, Some(BASE), props());
    face.members.extend([
        prop("edges", "cw.fusion.BRepEdges", |o| {
            let Member(owner, P::Face(key)) = member(o)? else {
                return Err(invalid());
            };
            Ok(child(owner, P::Edges(Some(*key))))
        }),
        prop("isParamReversed", "bool", |o| {
            let Member(owner, P::Face(key)) = member(o)? else {
                return Err(invalid());
            };
            inspect(owner, |b| {
                let id = b
                    .faces()
                    .into_iter()
                    .find(|e| e.index() == *key)
                    .ok_or_else(invalid)?;
                Ok(ApiValue::Bool(b.is_param_reversed(id)))
            })
        }),
    ]);
    classes.extend([
        face,
        class(EDGE, Some(BASE), props()),
        class(
            VERTEX,
            Some(BASE),
            vec![
                prop("body", "cw.fusion.BRepBody", |o| {
                    Ok(ApiValue::Object(member(o)?.0.clone()))
                }),
                prop("geometry", "cw.core.Point3D", |o| {
                    let Member(owner, P::Vertex(key)) = member(o)? else {
                        return Err(invalid());
                    };
                    inspect(owner, |b| {
                        let v = b
                            .vertices()
                            .into_iter()
                            .find(|v| v.index() == *key)
                            .and_then(|v| b.vertex(v))
                            .ok_or_else(invalid)?;
                        Ok(wrap(v.point))
                    })
                }),
            ],
        ),
        collection_class(VERTICES, "cw.fusion.BRepVertex"),
        collection_class(FACES, "cw.fusion.BRepFace"),
        collection_class(EDGES, "cw.fusion.BRepEdge"),
    ]);
}
