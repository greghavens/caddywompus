//! Component-owned flat pattern handles. Resolve the document on each call
//! and refresh the kernel layout when its driving dimensions change.
use super::*;
use cw_brep::BRepBody;
use cw_design::sheet_metal::FlatPattern;
use std::rc::Rc;

const PATTERN: &str = "cw::fusion::FlatPattern";
const FACE: &str = "cw::fusion::BRepFace";
const EDGE: &str = "cw::fusion::BRepEdge";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Owner {
    root: ComponentKey,
    component: ComponentKey,
    serial: u64,
}
impl Owner {
    fn current(self, d: &Design) -> DesignResult<bool> {
        Ok(d.flat_pattern_serial(self.component)? == Some(self.serial))
    }
    fn pattern(self) -> BindingResult<Rc<FlatPattern>> {
        access(Some(self.root), |d| {
            if self.current(d)?
                && let Some(p) = d.component_flat_pattern(self.component)?
            {
                return Ok(Rc::new(p));
            }
            Err(cw_design::DesignError::bad_call(
                "flat pattern is no longer available",
            ))
        })
    }
}
impl ApiObject for Owner {
    fn object_type(&self) -> String {
        PATTERN.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>() == Some(self)
    }
    fn is_valid(&self) -> bool {
        access(Some(self.root), |d| self.current(d)).unwrap_or(false)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Role {
    Blank,
    Bends,
    Extents,
}
#[derive(Debug)]
pub(super) struct SheetView {
    owner: Owner,
    role: Role,
    revision: u64,
    layout: Rc<FlatPattern>,
}
impl ApiObject for SheetView {
    fn object_type(&self) -> String {
        "cw::fusion::BRepBody".into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>().is_some_and(|v| {
            self.owner == v.owner && self.role == v.role && self.revision == v.revision
        })
    }
    fn is_valid(&self) -> bool {
        access(Some(self.owner.root), |d| {
            Ok(d.state_revision() == self.revision && self.owner.current(d)?)
        })
        .unwrap_or(false)
    }
}
impl SheetView {
    pub(super) fn name(&self) -> BindingResult<ApiValue> {
        if !self.is_valid() {
            return Err(invalid());
        }
        Ok(ApiValue::Str(match self.role {
            Role::Blank => self.layout.name().to_owned(),
            Role::Bends => "Bend Lines".into(),
            Role::Extents => "Extent Lines".into(),
        }))
    }

    pub(super) fn inspect<R>(
        &self,
        f: impl FnOnce(&BRepBody) -> BindingResult<R>,
    ) -> BindingResult<R> {
        let layout = self.pattern()?;
        match self.role {
            Role::Blank => f(layout.flat_body()),
            Role::Bends => f(&layout.bend_lines_body().ok_or_else(invalid)?),
            Role::Extents => f(layout.extent_lines_body().ok_or_else(invalid)?),
        }
    }
    pub(super) fn pattern(&self) -> BindingResult<&FlatPattern> {
        if !self.is_valid() {
            return Err(invalid());
        }
        Ok(&self.layout)
    }
}

fn owner(o: &ObjRef) -> BindingResult<Owner> {
    downcast::<Owner>(o, "flat pattern").copied()
}
fn lookup(d: &Design, component: ComponentKey) -> DesignResult<ApiValue> {
    Ok(d.flat_pattern_serial(component)?
        .map_or(ApiValue::None, |serial| {
            ApiValue::Object(ObjRef::new(Owner {
                root: d.root_component_key(),
                component,
                serial,
            }))
        }))
}

fn create(o: &ObjRef, args: &[ApiValue]) -> BindingResult<ApiValue> {
    let &Handle(root, T::Component(component)) = downcast::<Handle>(o, "Component")? else {
        return Err(invalid());
    };
    let (slot, kind, face) = simulation_pick(root, args[0].as_object().ok_or_else(invalid)?)?;
    if kind != "face" {
        return Err(invalid());
    }
    access(Some(root), |d| {
        if d.solid_body_components().get(slot) != Some(&component) {
            return Err(cw_design::DesignError::bad_call(
                "the stationary face belongs to another component",
            ));
        }
        let key = d.solid_body_keys()[&slot];
        d.create_flat_pattern(key, Some(face))?;
        lookup(d, component)
    })
}
fn body(o: &ObjRef, role: Role) -> BindingResult<Option<ObjRef>> {
    let owner = owner(o)?;
    let layout = owner.pattern()?;
    let revision = access(Some(owner.root), |d| Ok(d.state_revision()))?;
    let present = match role {
        Role::Blank => true,
        Role::Bends => !layout.bend_line_edges().is_empty(),
        Role::Extents => layout.extent_lines_body().is_some(),
    };
    Ok(present.then(|| {
        ObjRef::new(SheetView {
            owner,
            role,
            revision,
            layout,
        })
    }))
}
fn flat_object(o: &ObjRef, role: Role) -> BindingResult<ApiValue> {
    Ok(ApiValue::object(body(o, role)?))
}
fn skin(o: &ObjRef, upper: bool) -> BindingResult<ApiValue> {
    let blank = body(o, Role::Blank)?.ok_or_else(invalid)?;
    let pattern = downcast::<SheetView>(&blank, "flat body")?.pattern()?;
    let face = if upper {
        pattern.top_face()
    } else {
        pattern.bottom_face()
    };
    Ok(brep::boundary::object(&blank, true, face.index()))
}
fn bend(o: &ObjRef, args: &[ApiValue]) -> BindingResult<ApiValue> {
    let key = owner(o)?;
    let Some((body, "edge", id)) = args[0].as_object().and_then(brep::boundary::reference) else {
        return Err(invalid());
    };
    let view = downcast::<SheetView>(body, "bend lines body")?;
    if key != view.owner || view.role != Role::Bends {
        return Err(BindingError::Runtime(
            "select an edge of the bend lines body".into(),
        ));
    }
    let layout = view.pattern()?;
    let edge = layout
        .bend_line_edges()
        .into_iter()
        .find(|e| e.edge().index() == id)
        .ok_or_else(invalid)?;
    let info = layout
        .get_bend_info(&edge)
        .map_err(|e| BindingError::Runtime(e.to_string()))?;
    let (up, angle) = info.unwrap_or_default();
    Ok(ApiValue::List(vec![
        ApiValue::Bool(info.is_some()),
        ApiValue::Bool(up),
        ApiValue::Float(angle),
    ]))
}

pub(super) fn install(classes: &mut Vec<ClassDef>) {
    let component = classes
        .iter_mut()
        .find(|c| c.class_type == "cw::fusion::Component")
        .unwrap();
    component.members.extend([
        prop("flatPattern", "cw.fusion.FlatPattern", |o| {
            with(o, |d, t| {
                let T::Component(c) = t else { unreachable!() };
                lookup(d, c)
            })
        }),
        method(
            "createFlatPattern",
            vec![Param::new("stationaryFace", object(FACE))],
            "cw.fusion.FlatPattern",
            create,
        ),
    ]);
    let brep_body = classes
        .iter_mut()
        .find(|c| c.class_type == "cw::fusion::BRepBody")
        .unwrap();
    brep_body.members.push(prop("isSheetMetal", "bool", |o| {
        if o.downcast::<Handle>().is_none() {
            return Ok(ApiValue::Bool(false));
        }
        with(o, |d, t| {
            let T::Body(key) = t else { unreachable!() };
            d.body_is_sheet_metal(key).map(ApiValue::Bool)
        })
    }));
    classes.push(class(
        PATTERN,
        Some(BASE),
        vec![
            prop("name", "str", |o| {
                Ok(ApiValue::Str(owner(o)?.pattern()?.name().to_owned()))
            }),
            prop("flatBody", "cw.fusion.BRepBody", |o| {
                flat_object(o, Role::Blank)
            }),
            prop("bendLinesBody", "cw.fusion.BRepBody", |o| {
                flat_object(o, Role::Bends)
            }),
            prop("extentLinesBody", "cw.fusion.BRepBody", |o| {
                flat_object(o, Role::Extents)
            }),
            prop("foldedBody", "cw.fusion.BRepBody", |o| {
                let owner = owner(o)?;
                access(Some(owner.root), |d| {
                    if !owner.current(d)? {
                        return Err(cw_design::DesignError::bad_call("missing flat pattern"));
                    }
                    let (slot, _, _) = d
                        .flat_pattern_selection(owner.component)?
                        .ok_or_else(|| cw_design::DesignError::bad_call("missing folded sheet"))?;
                    Ok(value(d, T::Body(d.solid_body_keys()[&slot])))
                })
            }),
            prop("topFace", "cw.fusion.BRepFace", |o| skin(o, true)),
            prop("bottomFace", "cw.fusion.BRepFace", |o| skin(o, false)),
            prop("sideFaces", "cw.fusion.BRepFaces", |o| {
                Ok(brep::boundary::side_faces(
                    &body(o, Role::Blank)?.ok_or_else(invalid)?,
                ))
            }),
            method(
                "getBendInfo",
                vec![Param::new("bendEdge", object(EDGE))],
                "tuple[bool,bool,float]",
                bend,
            ),
            method("deleteMe", vec![], "bool", |o, _| {
                let key = owner(o)?;
                access(Some(key.root), |d| {
                    if !key.current(d)? {
                        return Ok(ApiValue::Bool(false));
                    }
                    d.delete_flat_pattern(key.component).map(ApiValue::Bool)
                })
            }),
        ],
    ));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{manifest::ReaderSettings, paths::HostPaths};
    use cw_design::{geometry::SketchPlane, sheet_metal::SheetSide};
    use std::{
        cell::RefCell,
        sync::{Arc, Mutex},
    };

    fn handle(v: ApiValue) -> ObjRef {
        v.as_object().expect("API handle").clone()
    }

    #[test]
    #[allow(clippy::arc_with_non_send_sync)]
    fn scripts_share_design_panels_and_developed_bend_references() {
        let dir = tempfile::tempdir().unwrap();
        let manager = Rc::new(RefCell::new(ScriptManager::new(
            HostPaths::under(dir.path()),
            ReaderSettings::default(),
            Default::default(),
        )));
        let session = HostSession::new(manager, "1");
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])
            .unwrap();
        let base = d
            .add_base_flange(k, 0, "2 mm", "2 mm", SheetSide::Positive)
            .unwrap();
        let edge = |i: usize| {
            let bodies = d.solid_bodies();
            let body = &bodies[0];
            let edge = body.edge(body.edges()[i]).unwrap();
            let a = body.vertex(edge.start).unwrap().point;
            let b = body.vertex(edge.end).unwrap().point;
            (a.x - b.x).abs() > 9.9
                && (a.y - 6.).abs() < 1e-6
                && a.z.abs() < 1e-6
                && b.z.abs() < 1e-6
        };
        let position = (0..d.solid_bodies()[0].edges().len())
            .find(|&i| edge(i))
            .unwrap();
        let bend = d
            .add_edge_flange(base, &[position], "20 mm", "90 deg", false)
            .unwrap();
        let component = handle(value(&d, T::Component(d.active_component())));
        let original = handle(value(&d, T::Body(d.solid_body_keys()[&0])));
        let skin = d.solid_bodies()[0].faces()[0];
        let stationary = brep::boundary::object(&original, true, skin.index());
        let doc = Arc::new(Mutex::new(cw_design::Document::new(d)));
        *session.document.borrow_mut() = Some(doc.clone());
        install_session(session);
        let schema = core_schema();
        let get = |o: &ObjRef, name: &str| schema.get(o, name).unwrap();
        let member = |o: &ObjRef, name: &str| handle(get(o, name));
        let first = |set: &ObjRef| schema.call(set, "item", &[ApiValue::Int(0)]).unwrap();
        let create = || {
            schema.call(
                &component,
                "createFlatPattern",
                std::slice::from_ref(&stationary),
            )
        };
        assert!(get(&original, "isSheetMetal").as_bool());
        assert!(matches!(get(&component, "flatPattern"), ApiValue::None));
        let pattern = handle(create().unwrap());
        assert!(create().is_err());
        assert!(pattern.same(&member(&component, "flatPattern")));
        assert!(original.same(&member(&pattern, "foldedBody")));
        let body = member(&pattern, "flatBody");
        assert!(!get(&body, "isTemporary").as_bool());
        assert!(!get(&body, "isSheetMetal").as_bool());
        let before = get(&body, "volume").as_float();
        assert!(before > 12.);
        for name in ["topFace", "bottomFace"] {
            assert!(member(&member(&pattern, name), "body").same(&body));
        }
        let walls = member(&pattern, "sideFaces");
        assert_eq!(
            get(&walls, "count").as_int() + 2,
            get(&member(&body, "faces"), "count").as_int()
        );
        assert!(get(&member(&pattern, "extentLinesBody"), "isValid").as_bool());
        let bends = member(&member(&pattern, "bendLinesBody"), "edges");
        assert_eq!(get(&bends, "count").as_int(), 2);
        let line = first(&bends);
        let info = schema
            .call(&pattern, "getBendInfo", std::slice::from_ref(&line))
            .unwrap();
        let ApiValue::List(info) = info else {
            panic!("missing bend info")
        };
        assert!(info[0].as_bool());
        assert!((info[2].as_float() - std::f64::consts::FRAC_PI_2).abs() < 1e-6);
        let wrong = first(&member(&body, "edges"));
        assert!(schema.call(&pattern, "getBendInfo", &[wrong]).is_err());
        {
            let mut doc = doc.lock().unwrap();
            let design = doc.design_mut();
            design
                .set_parameter_expression(design.entry_parameters(bend)[0], "30 mm")
                .unwrap();
        }
        assert!(!body.object().is_valid());
        assert!(pattern.object().is_valid());
        assert!(
            (get(&member(&pattern, "flatBody"), "volume").as_float() - before - 2.).abs() < 1e-5
        );
        assert!(schema.call(&pattern, "deleteMe", &[]).unwrap().as_bool());
        assert!(!pattern.object().is_valid());
        assert!(matches!(get(&component, "flatPattern"), ApiValue::None));
        let next = handle(create().unwrap());
        assert!(!pattern.same(&next));
        assert!(!pattern.object().is_valid());
        clear_session();
        assert!(!next.object().is_valid());
    }
}
