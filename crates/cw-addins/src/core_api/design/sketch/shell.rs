//! Thick and hollow solids from native body and opening face selections.
use super::*;
use cw_design::{geometry::FeatureGeometry, types::BodyKey};
use std::cell::Cell;

pub(super) const SHELL_LIST: &str = "cw::fusion::ShellFeatures";
pub(super) const SHELL: &str = "cw::fusion::ShellFeature";
const INPUT: &str = "cw::fusion::ShellFeatureInput";
const VALUE: &str = "cw::core::ValueInput";

struct Request {
    component: ComponentKey,
    entities: RefCell<ObjRef>,
    chain: Cell<bool>,
    offsets: [RefCell<Option<ValueInput>>; 2],
}
impl ApiObject for Request {
    fn object_type(&self) -> String {
        INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        selection(&self.entities.borrow()).is_ok_and(|(body, _)| {
            access(None, |d| combine::resolve(d, self.component, &[body])).is_ok()
        })
    }
}
fn request(o: &ObjRef) -> BindingResult<&Request> {
    downcast(o, INPUT)
}

fn selection(o: &ObjRef) -> BindingResult<(BodyKey, Vec<u32>)> {
    let entities = downcast::<ObjectCollectionObject>(o, OBJECT_COLLECTION)?.items();
    let Some(first) = entities.first() else {
        return Err(BindingError::Runtime(
            "select one solid or its opening faces".into(),
        ));
    };
    if entities.len() == 1 && brep::boundary::reference(first).is_none() {
        return Ok((combine::body(first)?, Vec::new()));
    }
    let mut ids = Vec::new();
    let mut owner = None;
    for entity in &entities {
        let Some((parent, "face", id)) = brep::boundary::reference(entity) else {
            return Err(BindingError::Runtime("expected opening faces".into()));
        };
        let body = combine::body(parent)?;
        if owner.replace(body).is_some_and(|other| body != other) || ids.contains(&id) {
            return Err(BindingError::Runtime(
                "select distinct faces of the same solid".into(),
            ));
        }
        ids.push(id);
    }
    Ok((owner.expect("nonempty selection"), ids))
}
fn create(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let entities = a[0].as_object().ok_or_else(invalid)?;
    let (key, _) = selection(entities)?;
    on(o, |d, s| {
        let Shells(c) = s else { unreachable!() };
        combine::resolve(d, c, &[key])?;
        Ok(ApiValue::Object(ObjRef::new(Request {
            component: c,
            entities: RefCell::new(entities.clone()),
            chain: Cell::new(a[1].as_bool()),
            offsets: Default::default(),
        })))
    })
}
fn submit(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let r = request(a[0].as_object().ok_or_else(invalid)?)?;
    let (key, faces) = selection(&r.entities.borrow())?;
    let [inner, outer] = r.offsets.each_ref().map(|slot| {
        slot.borrow()
            .as_ref()
            .map_or_else(|| "0 cm".to_owned(), |v| paths::text_value(v, "cm"))
    });
    on(o, |d, s| {
        let Shells(c) = s else { unreachable!() };
        active(d, c)?;
        if c != r.component {
            return Err(cw_design::DesignError::bad_call("foreign shell input"));
        }
        let slot = combine::resolve(d, c, &[key])?[0];
        let stock = d.solid_bodies();
        let slots = faces
            .iter()
            .map(|&id| {
                stock[slot]
                    .faces()
                    .iter()
                    .position(|f| f.index() == id)
                    .ok_or_else(|| cw_design::DesignError::bad_call("missing opening face"))
            })
            .collect::<DesignResult<Vec<_>>>()?;
        let feature = d.shell_solid_faces(slot, &slots, &inner, &outer, r.chain.get())?;
        Ok(item(d, Shell(feature)))
    })
}
fn chain(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(ApiValue::Bool(r.chain.get()));
    }
    on(o, |d, s| {
        let Shell(k) = s else { unreachable!() };
        Ok(ApiValue::Bool(matches!(
            d.feature_geometry(k)?,
            Some(FeatureGeometry::SolidShell { chain: true, .. } | FeatureGeometry::Shell { .. })
        )))
    })
}
fn thickness(o: &ObjRef, i: usize) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<Request>() {
        return Ok(r.offsets[i].borrow().as_ref().map_or(ApiValue::None, |v| {
            ApiValue::Object(ObjRef::new(Input(v.clone())))
        }));
    }
    on(o, |d, s| {
        let Shell(k) = s else { unreachable!() };
        let role = ["InsideThickness", "OutsideThickness"][i];
        for param in d.entry_parameters(k) {
            if d.parameter_role(param)?.as_deref() == Some(role) {
                return Ok(value(d, T::Parameter(param, false)));
            }
        }
        Ok(ApiValue::None)
    })
}

pub(super) fn classes() -> Vec<ClassDef> {
    let mut members = collection_members("cw.fusion.ShellFeature");
    members.extend([
        method(
            "createInput",
            vec![
                Param::new("inputEntities", object(OBJECT_COLLECTION)),
                Param::new("isTangentChain", ParamType::Bool),
            ],
            "cw.fusion.ShellFeatureInput",
            create,
        ),
        method(
            "add",
            vec![Param::new("input", object(INPUT))],
            "cw.fusion.ShellFeature",
            submit,
        ),
    ]);
    vec![
        class(SHELL_LIST, Some(BASE), members),
        class(
            INPUT,
            Some(BASE),
            vec![
                prop_rw(
                    "inputEntities",
                    "cw.core.ObjectCollection",
                    |o| Ok(ApiValue::Object(request(o)?.entities.borrow().clone())),
                    object(OBJECT_COLLECTION),
                    |o, v| {
                        let r = request(o)?;
                        let inputs = v.as_object().ok_or_else(invalid)?;
                        let (key, _) = selection(inputs)?;
                        access(None, |d| combine::resolve(d, r.component, &[key]))?;
                        r.entities.replace(inputs.clone());
                        Ok(())
                    },
                ),
                prop_rw("isTangentChain", "bool", chain, ParamType::Bool, |o, v| {
                    request(o)?.chain.set(v.as_bool());
                    Ok(())
                }),
                prop_rw(
                    "insideThickness",
                    "cw.core.ValueInput",
                    |o| thickness(o, 0),
                    object(VALUE),
                    |o, v| {
                        request(o)?.offsets[0].replace(Some(paths::scalar(&v)?));
                        Ok(())
                    },
                ),
                prop_rw(
                    "outsideThickness",
                    "cw.core.ValueInput",
                    |o| thickness(o, 1),
                    object(VALUE),
                    |o, v| {
                        request(o)?.offsets[1].replace(Some(paths::scalar(&v)?));
                        Ok(())
                    },
                ),
            ],
        ),
        class(
            SHELL,
            Some(BASE),
            vec![
                entry_name(),
                prop("bodies", "cw.fusion.BRepBodies", |o| {
                    on(o, |d, s| {
                        let Shell(k) = s else { unreachable!() };
                        Ok(item(d, Results(k)))
                    })
                }),
                prop("isTangentChain", "bool", chain),
                prop("insideThickness", "cw.fusion.ModelParameter", |o| {
                    thickness(o, 0)
                }),
                prop("outsideThickness", "cw.fusion.ModelParameter", |o| {
                    thickness(o, 1)
                }),
            ],
        ),
    ]
}
