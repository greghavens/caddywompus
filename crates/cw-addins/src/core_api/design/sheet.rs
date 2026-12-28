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
                Ok(brep::boundary::sides(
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
