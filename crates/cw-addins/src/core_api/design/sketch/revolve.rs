//! Solid revolves, with sketch line or origin axes and angles stored as expressions.
use super::*;
use cw_design::RevolveAxisInput;
use cw_design::geometry::{BodyOperation, FeatureGeometry};
use std::cell::Cell;
const VALUE: &str = "cw::core::ValueInput";

pub(super) const AXIS: &str = "cw::fusion::ConstructionAxis";
pub(super) const COLLECTION: &str = "cw::fusion::RevolveFeatures";
pub(super) const FEATURE: &str = "cw::fusion::RevolveFeature";
const INPUT: &str = "cw::fusion::RevolveFeatureInput";

pub(super) fn axis(o: &ObjRef, which: OriginItem) -> BindingResult<ApiValue> {
    with(o, |d, t| {
        let T::Component(c) = t else { unreachable!() };
        Ok(item(d, Axis(c, which)))
    })
}

struct Request {
    root: ComponentKey,
    owner: ComponentKey,
    profile: (EntryKey, usize),
    axis: Item,
    operation: Cell<BodyOperation>,
    extent: RefCell<Option<(String, Option<String>)>>,
}

impl ApiObject for Request {
    fn object_type(&self) -> String {
        INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.root), |d| {
            Ok(Profile(self.profile.0, self.profile.1).live(d) && self.axis.live(d))
        })
        .unwrap_or(false)
    }
}

fn request(o: &ObjRef) -> BindingResult<&Request> {
    downcast::<Request>(o, "revolve input")
}

pub(super) fn resolve(
    d: &Design,
    component: ComponentKey,
    entity: Item,
) -> DesignResult<RevolveAxisInput> {
    match entity {
        Axis(key, which) if key == component => {
            let direction = match which {
                OriginItem::XAxis => [1., 0., 0.],
                OriginItem::YAxis => [0., 1., 0.],
                OriginItem::ZAxis => [0., 0., 1.],
                _ => unreachable!(),
            };
            Ok(RevolveAxisInput::Fixed([0.; 3], direction))
        }
        Curve(k, id, CurveKind::Line) if d.component_entries(component)?.contains(&k) => {
            Ok(RevolveAxisInput::Line(k, curve(d, k, id)?.0))
        }
        _ => Err(cw_design::DesignError::bad_call(
            "expected a straight axis in this component",
        )),
    }
}

fn create(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let (Profile(k, i), axis) = (input(&a[0])?, input(&a[1])?) else {
        return Err(invalid());
    };
    let operation = body_operation(&a[2])?;
    on(o, |d, s| {
        let Revolves(owner) = s else { unreachable!() };
        if !Profile(k, i).live(d) || !d.component_entries(owner)?.contains(&k) {
            return Err(cw_design::DesignError::bad_call("invalid revolve profile"));
        }
        resolve(d, owner, axis)?;
        Ok(ApiValue::Object(ObjRef::new(Request {
            root: d.root_component_key(),
            owner,
            profile: (k, i),
            axis,
            operation: Cell::new(operation),
            extent: RefCell::new(None),
        })))
    })
}
fn add(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let req = request(a[0].as_object().ok_or_else(invalid)?)?;
    on(o, |d, s| {
        let Revolves(c) = s else { unreachable!() };
        active(d, c)?;
        if req.root != d.root_component_key() || c != req.owner {
            return Err(cw_design::DesignError::bad_call("foreign revolve input"));
        }
        let axis = resolve(d, c, req.axis)?;
        let extent = req.extent.borrow();
        let (one, two) = extent
            .as_ref()
            .ok_or_else(|| cw_design::DesignError::bad_call("missing revolve extent"))?;
        let (k, i) = req.profile;
        let key = d.add_revolve_about(k, i, axis, one, two.as_deref(), req.operation.get())?;
        Ok(item(d, Revolve(key)))
    })
}

pub(super) fn classes() -> Vec<ClassDef> {
    let mut features = collection_members("cw.fusion.RevolveFeature");
    features.extend([
        method(
            "createInput",
            vec![
                Param::new("profile", object(PROFILE)),
                Param::new("axis", object(BASE)),
                Param::new("operation", ParamType::Int),
            ],
            "cw.fusion.RevolveFeatureInput",
            create,
        ),
        method(
            "add",
            vec![Param::new("input", object(INPUT))],
            "cw.fusion.RevolveFeature",
            add,
        ),
    ]);
    vec![
        class(
            AXIS,
            Some(BASE),
            vec![prop("name", "str", |o| {
                on(o, |d, s| {
                    let Axis(k, which) = s else { unreachable!() };
                    let key = d.origin_construction(k, which)?;
                    d.construction_name(&key).map(ApiValue::Str)
                })
            })],
        ),
        class(COLLECTION, Some(BASE), features),
        class(
            INPUT,
            Some(BASE),
            vec![
                prop("profile", "cw.fusion.Profile", |o| {
                    let req = request(o)?;
                    access(Some(req.root), |d| {
                        Ok(item(d, Profile(req.profile.0, req.profile.1)))
                    })
                }),
                prop("axis", "cw.core.Base", |o| {
                    let req = request(o)?;
                    access(Some(req.root), |d| Ok(item(d, req.axis)))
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
                method(
                    "setAngleExtent",
                    vec![
                        Param::new("isSymmetric", ParamType::Bool),
                        Param::new("angle", object(VALUE)),
                    ],
                    "bool",
                    |o, a| {
                        let angle = paths::expression(&a[1], "rad")?;
                        let other = a[0].as_bool().then(|| angle.clone());
                        request(o)?.extent.replace(Some((angle, other)));
                        Ok(ApiValue::Bool(true))
                    },
                ),
                method(
                    "setTwoSideAngleExtent",
                    vec![
                        Param::new("angleOne", object(VALUE)),
                        Param::new("angleTwo", object(VALUE)),
                    ],
                    "bool",
                    |o, a| {
                        let angles = (
                            paths::expression(&a[0], "rad")?,
                            Some(paths::expression(&a[1], "rad")?),
                        );
                        request(o)?.extent.replace(Some(angles));
                        Ok(ApiValue::Bool(true))
                    },
                ),
            ],
        ),
        class(
            FEATURE,
            Some(BASE),
            vec![
                entry_name(),
                prop("bodies", "cw.fusion.BRepBodies", |o| {
                    on(o, |d, s| {
                        let Revolve(k) = s else { unreachable!() };
                        Ok(item(d, Results(k)))
                    })
                }),
                prop("operation", "int", |o| {
                    on(o, |d, s| {
                        let Revolve(k) = s else { unreachable!() };
                        let Some(FeatureGeometry::Revolve { operation, .. }) =
                            d.feature_geometry(k)?
                        else {
                            return Err(cw_design::DesignError::bad_call("missing revolve"));
                        };
                        Ok(ApiValue::Int(operation.api_value().into()))
                    })
                }),
            ],
        ),
    ]
}
