//! Curve selections are detached working copies until applied to their parameter.
use super::*;
use cw_cam::{
    params::GeometryValue,
    selection::{CurveSelection, CurveSelectionKind as Kind, CurveSelections},
};
type Key = u32;
pub(super) const CLASS: &str = "cw::cam::CadContours2dParameterValue";
const SET: &str = "cw::cam::CurveSelections";
const SINGLE: &str = "cw::cam::CurveSelection";
const RECOGNITION: &str = "cw::cam::PocketRecognitionSelection";
const SILHOUETTE: &str = "cw::cam::SilhouetteSelection";
const SKETCH: &str = "cw::cam::SketchSelection";
const FACE: &str = "cw::cam::FaceContourSelection";
const CHAIN: &str = "cw::cam::ChainSelection";
const POCKET: &str = "cw::cam::PocketSelection";

#[derive(Debug)]
struct Working(ComponentKey, RefCell<CurveSelections>);
#[derive(Debug)]
struct Curve {
    list: ObjRef,
    key: Key,
    ty: &'static str,
}
fn detached(o: &ObjRef) -> BindingResult<&Working> {
    downcast(o, "CurveSelections")
}
fn curve(o: &ObjRef) -> BindingResult<&Curve> {
    downcast(o, "CurveSelection")
}
fn selection(list: &ObjRef, c: &CurveSelection) -> ApiValue {
    let ty = match c.kind() {
        Kind::FaceContour { .. } => FACE,
        Kind::Pocket { .. } => POCKET,
        Kind::Silhouette { .. } => SILHOUETTE,
        Kind::Sketch { .. } => SKETCH,
        Kind::Chain(_) => CHAIN,
        Kind::PocketRecognition(_) => RECOGNITION,
    };
    ApiValue::Object(ObjRef::new(Curve {
        list: list.clone(),
        key: c.id(),
        ty,
    }))
}
impl ApiObject for Working {
    fn object_type(&self) -> String {
        SET.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.0), |_| Ok(())).is_ok()
    }
}
impl ApiObject for Curve {
    fn object_type(&self) -> String {
        self.ty.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        self.list.object().is_valid() && modify(self, |_| Ok(())).is_ok()
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other
            .as_any()
            .downcast_ref::<Self>()
            .is_some_and(|h| h.list == self.list && h.key == self.key)
    }
}
fn modify<R>(c: &Curve, f: impl FnOnce(&mut CurveSelection) -> CamResult<R>) -> BindingResult<R> {
    let mut entries = detached(&c.list)?
        .1
        .try_borrow_mut()
        .map_err(|_| invalid())?;
    let ix = entries
        .items()
        .iter()
        .position(|v| v.id() == c.key)
        .ok_or_else(invalid)?;
    f(entries.item_mut(ix).map_err(failure)?).map_err(failure)
}

fn geometry(o: &ObjRef) -> BindingResult<ApiValue> {
    let c = curve(o)?;
    let root = detached(&c.list)?.0;
    let references = modify(c, |s| Ok(s.input_geometry().to_vec()))?;
    access(Some(root), |d| {
        let mut handles = vec![];
        let keys = d.solid_body_keys();
        for r in references {
            if matches!(r.kind, EntityKind::BRepBody | EntityKind::Occurrence) {
                if let Some(h) = model_object(d, &r)?
                    && !handles.contains(&h)
                {
                    handles.push(h);
                }
                continue;
            }
            if matches!(r.kind, EntityKind::Sketch | EntityKind::SketchCurve) {
                let Some((_, suffix)) = r.path.rsplit_once("/sketch/") else {
                    continue;
                };
                let (entry, id) = suffix
                    .split_once("/curve/")
                    .map_or((suffix, None), |(e, i)| (e, Some(i)));
                let Some(key) = d
                    .entries()
                    .into_iter()
                    .find(|k| Some(k.index()) == entry.parse().ok())
                else {
                    continue;
                };
                let item = if let Some(index) = id {
                    let Some((id, _, kind, _)) = d
                        .sketch_curves(key)?
                        .into_iter()
                        .find(|(c, ..)| Some(*c) == index.parse().ok())
                    else {
                        continue;
                    };
                    sketch::Item::Curve(key, id, kind)
                } else {
                    sketch::Item::Sketch(key)
                };
                let h = value(d, T::Sketch(item));
                if !handles.contains(&h) {
                    handles.push(h);
                }
                continue;
            }
            let Some((path, index)) = r.path.rsplit_once('/') else {
                continue;
            };
            let Some((path, _)) = path.rsplit_once('/') else {
                continue;
            };
            let (Some(body), Ok(slot)) = (
                keys.values().find(|key| {
                    path.ends_with(&format!("/body/{}-{}", key.source(), key.ordinal()))
                }),
                index.parse::<u32>(),
            ) else {
                continue;
            };
            let handle = ObjRef::new(Handle(root, T::Body(*body)));
            let object = brep::boundary::object(&handle, r.kind == EntityKind::BRepFace, slot);
            if !handles.contains(&object) {
                handles.push(object);
            }
        }
        Ok(ApiValue::Vector(VectorValue {
            element: "Object".into(),
            items: handles,
        }))
    })
}
fn assign(o: &ObjRef, v: ApiValue) -> BindingResult<()> {
    let c = curve(o)?;
    let root = detached(&c.list)?.0;
    let selected = product(root, |d, _, model| {
        let mut selected = Vec::new();
        for wrapper in items(&v)? {
            if let Some(Handle(owner, T::Sketch(item))) = wrapper.downcast::<Handle>() {
                if *owner != root {
                    return Err(CamError::bad_call("different document"));
                }
                let (kind, suffix) = match item {
                    sketch::Item::Sketch(k) => {
                        (EntityKind::Sketch, format!("/sketch/{}", k.index()))
                    }
                    sketch::Item::Curve(k, id, ..) => (
                        EntityKind::SketchCurve,
                        format!("/sketch/{}/curve/{id}", k.index()),
                    ),
                    _ => return Err(CamError::bad_call("expected a sketch or curve")),
                };
                let before = selected.len();
                selected.extend(
                    model
                        .entities_of_kind(kind)
                        .filter(|r| r.path.ends_with(&suffix))
                        .cloned(),
                );
                if selected.len() == before {
                    return Err(CamError::bad_call("missing sketch geometry"));
                }
                continue;
            }
            if wrapper
                .downcast::<Handle>()
                .is_some_and(|h| matches!(h.1, T::Body(_)))
                || occurrences::machining_path(&wrapper, root).is_some()
            {
                selected.extend(body_or_component(d, model, &wrapper)?);
                continue;
            }
            let (owner, part, slot) = brep::boundary::reference(&wrapper)
                .ok_or_else(|| CamError::bad_call("expected a face or edge"))?;
            let kind = if part == "face" {
                EntityKind::BRepFace
            } else {
                EntityKind::BRepEdge
            };
            for body in body_or_component(d, model, owner)? {
                let r = EntityRef::new(kind, format!("{}/{part}/{slot}", body.path));
                if !model.contains(&r) {
                    return Err(CamError::bad_call(
                        "the selected boundary cannot be machined",
                    ));
                }
                selected.push(r);
            }
        }
        Ok(selected)
    })?;
    modify(c, |s| s.set_input_geometry(selected))
}

pub(super) fn install(classes: &mut Vec<ClassDef>) {
    classes.extend([
        class(
            CLASS,
            Some(VALUE),
            vec![
                method(
                    "getCurveSelections",
                    vec![],
                    "cw.cam.CurveSelections",
                    |o, _| {
                        let ParameterValue::Geometry(GeometryValue::Contours(current)) =
                            current(o)?
                        else {
                            return Err(invalid());
                        };
                        access(None, |d| {
                            Ok(ApiValue::Object(ObjRef::new(Working(
                                d.root_component_key(),
                                RefCell::new(current),
                            ))))
                        })
                    },
                ),
                method(
                    "applyCurveSelections",
                    vec![Param::new("selections", object(SET))],
                    "bool",
                    |o, a| {
                        let edits = detached(a[0].as_object().ok_or_else(invalid)?)?;
                        if !edits.is_valid() || !o.object().is_valid() {
                            return Err(invalid());
                        }
                        let curves = edits.1.borrow().clone();
                        change(
                            o,
                            Edit::Value(ParameterValue::Geometry(GeometryValue::Contours(curves))),
                        )?;
                        Ok(ApiValue::Bool(true))
                    },
                ),
            ],
        ),
        class(
            SET,
            Some(BASE),
            vec![
                prop("count", "int", |o| {
                    Ok(ApiValue::Int(detached(o)?.1.borrow().count() as i64))
                }),
                method(
                    "item",
                    vec![Param::new("index", ParamType::Int)],
                    "cw.cam.CurveSelection",
                    |o, a| {
                        let entries = detached(o)?.1.borrow();
                        Ok(index_of(&a[0])
                            .and_then(|k| entries.item(k).ok())
                            .map_or(ApiValue::None, |item| selection(o, item)))
                    },
                ),
                method(
                    "createNewChainSelection",
                    vec![],
                    "cw.cam.ChainSelection",
                    |o, _| {
                        Ok(selection(
                            o,
                            detached(o)?.1.borrow_mut().create_new_chain_selection(),
                        ))
                    },
                ),
                method(
                    "createNewFaceContourSelection",
                    vec![],
                    "cw.cam.FaceContourSelection",
                    |o, _| {
                        Ok(selection(
                            o,
                            detached(o)?
                                .1
                                .borrow_mut()
                                .create_new_face_contour_selection(),
                        ))
                    },
                ),
                method(
                    "createNewPocketRecognitionSelection",
                    vec![],
                    "cw.cam.PocketRecognitionSelection",
                    |o, _| {
                        Ok(selection(
                            o,
                            detached(o)?
                                .1
                                .borrow_mut()
                                .create_new_pocket_recognition_selection(),
                        ))
                    },
                ),
                method(
                    "createNewSilhouetteSelection",
                    vec![],
                    "cw.cam.SilhouetteSelection",
                    |o, _| {
                        Ok(selection(
                            o,
                            detached(o)?
                                .1
                                .borrow_mut()
                                .create_new_silhouette_selection(),
                        ))
                    },
                ),
                method(
                    "createNewSketchSelection",
                    vec![],
                    "cw.cam.SketchSelection",
                    |o, _| {
                        Ok(selection(
                            o,
                            detached(o)?.1.borrow_mut().create_new_sketch_selection(),
                        ))
                    },
                ),
                method(
                    "createNewPocketSelection",
                    vec![],
                    "cw.cam.PocketSelection",
                    |o, _| {
                        Ok(selection(
                            o,
                            detached(o)?.1.borrow_mut().create_new_pocket_selection(),
                        ))
                    },
                ),
                method("clear", vec![], "bool", |o, _| {
                    detached(o)?.1.borrow_mut().clear();
                    Ok(ApiValue::Bool(true))
                }),
                method(
                    "remove",
                    vec![Param::new("index", ParamType::Int)],
                    "bool",
                    |o, a| {
                        let ix = index_of(&a[0]).ok_or_else(invalid)?;
                        detached(o)?.1.borrow_mut().remove(ix).map_err(failure)?;
                        Ok(ApiValue::Bool(true))
                    },
                ),
                method(
                    "removeByObject",
                    vec![Param::new("selection", object(SINGLE))],
                    "bool",
                    |o, a| {
                        let c = curve(a[0].as_object().ok_or_else(invalid)?)?;
                        if !c.list.same(o) {
                            return Err(invalid());
                        }
                        detached(o)?
                            .1
                            .borrow_mut()
                            .remove_by_object(c.key)
                            .map_err(failure)?;
                        Ok(ApiValue::Bool(true))
                    },
                ),
            ],
        ),
        class(
            SINGLE,
            Some(BASE),
            vec![prop_rw(
                "inputGeometry",
                "object[]",
                geometry,
                ParamType::Any,
                assign,
            )],
        ),
        class(POCKET, Some(SINGLE), vec![]),
        class(RECOGNITION, Some(SINGLE), recognition_members()),
        class(SKETCH, Some(SINGLE), loop_members()),
        class(SILHOUETTE, Some(SINGLE), {
            let mut props = loop_members();
            props.push(setup_model());
            props.push(prop_rw(
                "silhouetteTolerance",
                "float",
                |o| {
                    modify(curve(o)?, |s| {
                        let Kind::Silhouette {
                            silhouette_tolerance,
                            ..
                        } = s.kind()
                        else {
                            return Err(CamError::bad_call("expected a silhouette"));
                        };
                        Ok(ApiValue::Float(*silhouette_tolerance))
                    })
                },
                ParamType::Float,
                |o, v| {
                    modify(curve(o)?, |s| {
                        let Kind::Silhouette {
                            silhouette_tolerance,
                            ..
                        } = s.kind_mut()
                        else {
                            return Err(CamError::bad_call("expected a silhouette"));
                        };
                        let t = v.as_float();
                        if !t.is_finite() || t <= 0. {
                            return Err(CamError::bad_call("invalid projection tolerance"));
                        }
                        *silhouette_tolerance = t;
                        Ok(())
                    })
                },
            ));
            props
        }),
        class(
            CHAIN,
            Some(SINGLE),
            vec![
                prop_rw(
                    "isOpen",
                    "bool",
                    |o| {
                        modify(curve(o)?, |s| {
                            let Kind::Chain(c) = s.kind() else {
                                unreachable!()
                            };
                            Ok(ApiValue::Bool(c.is_open))
                        })
                    },
                    ParamType::Bool,
                    |o, v| {
                        modify(curve(o)?, |s| {
                            let Kind::Chain(c) = s.kind_mut() else {
                                unreachable!()
                            };
                            c.is_open = v.as_bool();
                            Ok(())
                        })
                    },
                ),
                prop_rw(
                    "isReverted",
                    "bool",
                    |o| {
                        modify(curve(o)?, |s| {
                            let Kind::Chain(c) = s.kind() else {
                                unreachable!()
                            };
                            Ok(ApiValue::Bool(c.is_reverted))
                        })
                    },
                    ParamType::Bool,
                    |o, v| {
                        modify(curve(o)?, |s| {
                            let Kind::Chain(c) = s.kind_mut() else {
                                unreachable!()
                            };
                            c.is_reverted = v.as_bool();
                            Ok(())
                        })
                    },
                ),
            ],
        ),
        class(FACE, Some(SINGLE), loop_members()),
    ]);
}
fn loop_members() -> Vec<MemberDef> {
    vec![prop_rw(
        "loopType",
        "int",
        |o| {
            modify(curve(o)?, |s| match s.kind() {
                Kind::Sketch { loop_type, .. }
                | Kind::FaceContour { loop_type, .. }
                | Kind::Silhouette { loop_type, .. } => Ok(int_value(loop_type.value())),
                _ => Err(CamError::bad_call("expected a loop selection")),
            })
        },
        ParamType::Int,
        |o, v| {
            modify(curve(o)?, |s| {
                let (Kind::Sketch { loop_type, .. }
                | Kind::FaceContour { loop_type, .. }
                | Kind::Silhouette { loop_type, .. }) = s.kind_mut()
                else {
                    return Err(CamError::bad_call("expected a loop selection"));
                };
                *loop_type = cw_cam::enums::LoopTypes::from_value(to_i32(&v))
                    .ok_or_else(|| CamError::bad_call("invalid loop filter"))?;
                Ok(())
            })
        },
    )]
}

fn setup_model() -> MemberDef {
    prop_rw(
        "isSetupModelSelected",
        "bool",
        |o| {
            modify(curve(o)?, |s| {
                let (Kind::Silhouette {
                    is_setup_model_selected,
                    ..
                }
                | Kind::PocketRecognition(cw_cam::selection::PocketRecognitionSettings {
                    is_setup_model_selected,
                    ..
                })) = s.kind()
                else {
                    return Err(CamError::bad_call("expected a model selection"));
                };
                Ok(ApiValue::Bool(*is_setup_model_selected))
            })
        },
        ParamType::Bool,
        |o, v| {
            modify(curve(o)?, |s| {
                let (Kind::Silhouette {
                    is_setup_model_selected,
                    ..
                }
                | Kind::PocketRecognition(cw_cam::selection::PocketRecognitionSettings {
                    is_setup_model_selected,
                    ..
                })) = s.kind_mut()
                else {
                    return Err(CamError::bad_call("expected a model selection"));
                };
                *is_setup_model_selected = v.as_bool();
                Ok(())
            })
        },
    )
}
fn recognition_members() -> Vec<MemberDef> {
    use cw_cam::selection::PocketRecognitionSettings as Settings;
    fn settings(s: &mut CurveSelection) -> CamResult<&mut Settings> {
        let Kind::PocketRecognition(cfg) = s.kind_mut() else {
            return Err(CamError::bad_call("expected pocket recognition"));
        };
        Ok(cfg)
    }
    let mut props = vec![
        setup_model(),
        prop_rw(
            "areHolesIncluded",
            "bool",
            |o| {
                modify(curve(o)?, |s| {
                    Ok(ApiValue::Bool(settings(s)?.are_holes_included))
                })
            },
            ParamType::Bool,
            |o, v| {
                modify(curve(o)?, |s| {
                    settings(s)?.are_holes_included = v.as_bool();
                    Ok(())
                })
            },
        ),
    ];
    let fields: [(&str, fn(&mut Settings) -> &mut f64); 5] = [
        ("minimumHoleDiameter", |s| &mut s.minimum_hole_diameter),
        ("minimumPocketDepth", |s| &mut s.minimum_pocket_depth),
        ("maximumPocketDepth", |s| &mut s.maximum_pocket_depth),
        ("minimumCornerRadius", |s| &mut s.minimum_corner_radius),
        ("maximumCornerRadius", |s| &mut s.maximum_corner_radius),
    ];
    for (name, accessor) in fields {
        props.push(prop_rw(
            name,
            "float",
            move |o| modify(curve(o)?, |s| Ok(ApiValue::Float(*accessor(settings(s)?)))),
            ParamType::Float,
            move |o, v| {
                modify(curve(o)?, |s| {
                    let m = v.as_float();
                    if m < 0. || m.is_nan() {
                        return Err(CamError::bad_call("expected a nonnegative length"));
                    }
                    if name == "minimumHoleDiameter" {
                        return s.set_minimum_hole_diameter(m);
                    }
                    *accessor(settings(s)?) = m;
                    Ok(())
                })
            },
        ));
    }
    props
}
