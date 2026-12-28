//! Sketch-point hole groups; one input drives a single cut at all the positions.
use super::*;
use std::cell::Cell;
const VALUE: &str = "cw::core::ValueInput";
pub(super) const COLLECTION: &str = "cw::fusion::HoleFeatures";
pub(super) const FEATURE: &str = "cw::fusion::HoleFeature";
const INPUT: &str = "cw::fusion::HoleFeatureInput";

enum Limit {
    Distance(String),
    Through,
}
struct Request {
    document: ComponentKey,
    owner: ComponentKey,
    placement: RefCell<Option<(EntryKey, Vec<usize>)>>,
    diameter: RefCell<ValueInput>,
    counterbore: Option<(ValueInput, ValueInput)>,
    tip: RefCell<ValueInput>,
    default_direction: Cell<bool>,
    extent: RefCell<Option<Limit>>,
}
impl ApiObject for Request {
    fn object_type(&self) -> String {
        INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.document), |d| {
            d.component_name(self.owner)?;
            if let Some((k, ids)) = self.placement.borrow().as_ref() {
                let live = d.sketch_point_ids(*k)?;
                return Ok(ids.iter().all(|id| live.contains(id)));
            }
            Ok(true)
        })
        .unwrap_or(false)
    }
}
fn request(o: &ObjRef) -> BindingResult<&Request> {
    downcast::<Request>(o, "hole input")
}

fn position(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let spec = request(o)?;
    let collection = collection_of(a[0].as_object().ok_or_else(invalid)?)?;
    let mut ids = Vec::new();
    let mut sketch = None;
    for obj in collection.items() {
        let Point(k, id) = input(&ApiValue::Object(obj))? else {
            return Err(invalid());
        };
        if sketch.is_some_and(|key| key != k) {
            return Err(BindingError::Runtime(
                "all hole centres must belong to one sketch".into(),
            ));
        }
        sketch = Some(k);
        ids.push(id);
    }
    let k = sketch.ok_or_else(invalid)?;
    access(Some(spec.document), |d| {
        if !d.component_entries(spec.owner)?.contains(&k)
            || ids.iter().any(|&id| d.sketch_point(k, id).is_err())
        {
            return Err(cw_design::DesignError::bad_call("invalid hole centre"));
        }
        spec.placement.replace(Some((k, ids)));
        Ok(ApiValue::Bool(true))
    })
}

fn add(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let spec = request(a[0].as_object().ok_or_else(invalid)?)?;
    on(o, |d, s| {
        let Holes(c) = s else { unreachable!() };
        active(d, c)?;
        if c != spec.owner || spec.document != d.root_component_key() {
            return Err(cw_design::DesignError::bad_call("foreign hole input"));
        }
        let placement = spec.placement.borrow();
        let (k, ids) = placement
            .as_ref()
            .ok_or_else(|| cw_design::DesignError::bad_call("missing hole centre"))?;
        let extent = spec.extent.borrow();
        let depth = match extent.as_ref() {
            Some(Limit::Through) => None,
            Some(Limit::Distance(text)) => Some(text.as_str()),
            None => return Err(cw_design::DesignError::bad_call("missing drill depth")),
        };
        let width = paths::text_value(&spec.diameter.borrow(), "cm");
        let tip = paths::text_value(&spec.tip.borrow(), "rad");
        let seat = spec.counterbore.as_ref().map(|(diameter, amount)| {
            (
                paths::text_value(diameter, "cm"),
                paths::text_value(amount, "cm"),
            )
        });
        let entry = seat
            .as_ref()
            .map_or(cw_design::HoleEntry::Simple, |(diameter, depth)| {
                cw_design::HoleEntry::Counterbore { diameter, depth }
            });
        let feature = d.add_drill_group(
            *k,
            ids,
            cw_design::SketchDrill {
                diameter: &width,
                depth,
                tip: &tip,
                reverse: !spec.default_direction.get(),
                entry,
            },
        )?;
        Ok(item(d, Hole(feature)))
    })
}
fn parameter(o: &ObjRef, role: &str) -> BindingResult<ApiValue> {
    on(o, |d, s| {
        let Hole(k) = s else { unreachable!() };
        for p in d.entry_parameters(k) {
            if d.parameter_role(p)?.as_deref() == Some(role) {
                return Ok(value(d, T::Parameter(p, false)));
            }
        }
        Ok(ApiValue::None)
    })
}

fn create(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let diameter = paths::scalar(&a[0])?;
    let counterbore = match a {
        [_] => None,
        [_, diameter, depth] => Some((paths::scalar(diameter)?, paths::scalar(depth)?)),
        _ => unreachable!(),
    };
    on(o, |d, s| {
        let Holes(owner) = s else { unreachable!() };
        Ok(ApiValue::Object(ObjRef::new(Request {
            document: d.root_component_key(),
            owner,
            placement: RefCell::new(None),
            diameter: RefCell::new(diameter),
            counterbore,
            tip: RefCell::new(ValueInput::Real(118_f64.to_radians())),
            default_direction: Cell::new(true),
            extent: RefCell::new(None),
        })))
    })
}

pub(super) fn classes() -> Vec<ClassDef> {
    let mut collection = collection_members("cw.fusion.HoleFeature");
    collection.extend([
        method(
            "createSimpleInput",
            vec![Param::new("holeDiameter", object(VALUE))],
            "cw.fusion.HoleFeatureInput",
            create,
        ),
        method(
            "createCounterboreInput",
            vec![
                Param::new("holeDiameter", object(VALUE)),
                Param::new("counterboreDiameter", object(VALUE)),
                Param::new("counterboreDepth", object(VALUE)),
            ],
            "cw.fusion.HoleFeatureInput",
            create,
        ),
        method(
            "add",
            vec![Param::new("input", object(INPUT))],
            "cw.fusion.HoleFeature",
            add,
        ),
    ]);
    vec![
        class(COLLECTION, Some(BASE), collection),
        class(
            INPUT,
            Some(BASE),
            vec![
                method(
                    "setPositionBySketchPoints",
                    vec![Param::new("points", object(OBJECT_COLLECTION))],
                    "bool",
                    position,
                ),
                method(
                    "setDistanceExtent",
                    vec![Param::new("distance", object(VALUE))],
                    "bool",
                    |o, a| {
                        request(o)?
                            .extent
                            .replace(Some(Limit::Distance(paths::expression(&a[0], "cm")?)));
                        Ok(ApiValue::Bool(true))
                    },
                ),
                method(
                    "setAllExtent",
                    vec![Param::new("direction", ParamType::Int)],
                    "bool",
                    |o, a| {
                        let def = match a[0].as_int() {
                            0 => true,
                            1 => false,
                            _ => {
                                return Err(BindingError::Runtime(
                                    "invalid drilling direction".into(),
                                ));
                            }
                        };
                        let spec = request(o)?;
                        spec.default_direction.set(def);
                        spec.extent.replace(Some(Limit::Through));
                        Ok(ApiValue::Bool(true))
                    },
                ),
                prop_rw(
                    "isDefaultDirection",
                    "bool",
                    |o| Ok(ApiValue::Bool(request(o)?.default_direction.get())),
                    ParamType::Bool,
                    |o, v| {
                        request(o)?.default_direction.set(v.as_bool());
                        Ok(())
                    },
                ),
                prop_rw(
                    "holeDiameter",
                    "cw.core.ValueInput",
                    |o| {
                        Ok(ApiValue::Object(ObjRef::new(Input(
                            request(o)?.diameter.borrow().clone(),
                        ))))
                    },
                    object(VALUE),
                    |o, v| {
                        request(o)?.diameter.replace(paths::scalar(&v)?);
                        Ok(())
                    },
                ),
                prop_rw(
                    "tipAngle",
                    "cw.core.ValueInput",
                    |o| {
                        Ok(ApiValue::Object(ObjRef::new(Input(
                            request(o)?.tip.borrow().clone(),
                        ))))
                    },
                    object(VALUE),
                    |o, v| {
                        request(o)?.tip.replace(paths::scalar(&v)?);
                        Ok(())
                    },
                ),
            ],
        ),
        class(
            FEATURE,
            Some(BASE),
            vec![
                entry_name(),
                prop("holeDiameter", "cw.fusion.ModelParameter", |o| {
                    parameter(o, "HoleDiameter")
                }),
                prop("counterboreDiameter", "cw.fusion.ModelParameter", |o| {
                    parameter(o, "CBDiameter")
                }),
                prop("counterboreDepth", "cw.fusion.ModelParameter", |o| {
                    parameter(o, "CBDepth")
                }),
                prop("holeDepth", "cw.fusion.ModelParameter", |o| {
                    parameter(o, "HoleDepth")
                }),
                prop("tipAngle", "cw.fusion.ModelParameter", |o| {
                    parameter(o, "TipAngle")
                }),
                prop("bodies", "cw.fusion.BRepBodies", |o| {
                    on(o, |d, s| {
                        let Hole(k) = s else { unreachable!() };
                        Ok(item(d, Results(k)))
                    })
                }),
            ],
        ),
    ]
}
