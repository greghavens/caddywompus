//! Assembly paths preserve the context of nested instances.
use super::*;
use crate::core_api::geometry::{Geometry, arg, wrap};
use cw_design::types::OccurrencePath;
use cw_math::Matrix4;

const OCC: &str = "cw::fusion::Occurrence";
const LIST: &str = "cw::fusion::OccurrenceList";
const DIRECT: &str = "cw::fusion::Occurrences";

#[derive(Debug, PartialEq, Eq)]
enum PathObject {
    Direct(ComponentKey),
    All(ComponentKey),
    Children(OccurrencePath),
    Item(OccurrencePath),
}
use PathObject as P;
#[derive(Debug, PartialEq, Eq)]
struct Instance(ComponentKey, P);
impl ApiObject for Instance {
    fn object_type(&self) -> String {
        match self.1 {
            P::Direct(_) => DIRECT,
            P::Item(_) => OCC,
            _ => LIST,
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
        access(Some(self.0), |d| {
            Ok(match &self.1 {
                P::Item(path) | P::Children(path) => d.occurrence_component(path).is_ok(),
                P::Direct(key) | P::All(key) => d.component_name(*key).is_ok(),
            })
        })
        .unwrap_or(false)
    }
}
pub(super) fn machining_path(o: &ObjRef, root: ComponentKey) -> Option<String> {
    let Instance(owner, P::Item(path)) = o.downcast::<Instance>()? else {
        return None;
    };
    if *owner != root {
        return None;
    }
    let mut result = String::from("root");
    for index in path.indices() {
        result.push_str(&format!("/{index}"));
    }
    Some(result)
}

pub(super) fn machining_instance(d: &Design, wanted: &str) -> DesignResult<Option<ApiValue>> {
    let root = d.root_component_key();
    for p in d.component_all_occurrences(root)? {
        if let ApiValue::Object(o) = instance(d, P::Item(p))
            && machining_path(&o, root).as_deref() == Some(wanted)
        {
            return Ok(Some(ApiValue::Object(o)));
        }
    }
    Ok(None)
}

fn instance(d: &Design, p: P) -> ApiValue {
    ApiValue::Object(ObjRef::new(Instance(d.root_component_key(), p)))
}
fn path<R>(
    o: &ObjRef,
    f: impl FnOnce(&mut Design, &OccurrencePath) -> DesignResult<R>,
) -> BindingResult<R> {
    let Instance(root, P::Item(p)) = downcast(o, "Occurrence")? else {
        return Err(invalid());
    };
    access(Some(*root), |d| f(d, p))
}
fn component<R>(
    o: &ObjRef,
    f: impl FnOnce(&mut Design, ComponentKey) -> DesignResult<R>,
) -> BindingResult<R> {
    with(o, |d, t| {
        let T::Component(key) = t else { unreachable!() };
        f(d, key)
    })
}
fn paths(
    o: &ObjRef,
    f: impl FnOnce(&Design, Vec<OccurrencePath>) -> DesignResult<ApiValue>,
) -> BindingResult<ApiValue> {
    let Instance(root, p) = downcast(o, "Occurrences")?;
    access(Some(*root), |d| {
        let items = match p {
            P::Direct(c) => d
                .component_occurrences(*c)?
                .into_iter()
                .map(Into::into)
                .collect(),
            P::All(c) => d.component_all_occurrences(*c)?,
            P::Children(parent) => d.occurrence_child_occurrences(parent)?,
            P::Item(_) => unreachable!(),
        };
        f(d, items)
    })
}
fn add(o: &ObjRef, a: &[ApiValue], copy: bool, sheet: bool) -> BindingResult<ApiValue> {
    let Instance(root, P::Direct(parent)) = downcast(o, "Occurrences")? else {
        return Err(invalid());
    };
    let transform = arg::<Matrix4>(a.last().ok_or_else(invalid)?)?.as_array();
    let source = if a.len() == 2 {
        let Handle(id, T::Component(key)) =
            downcast(a[0].as_object().ok_or_else(invalid)?, "Component")?
        else {
            return Err(invalid());
        };
        if id != root {
            return Err(invalid());
        }
        Some(*key)
    } else {
        None
    };
    access(Some(*root), |d| {
        let key = match source {
            Some(c) if copy => d.add_new_component_copy(*parent, c, transform)?,
            Some(c) => d.add_existing_component(*parent, c, transform)?,
            None if sheet => d.add_new_sheet_metal_component(*parent, transform)?,
            None => d.add_new_component(*parent, transform)?,
        };
        Ok(instance(d, P::Item(key.into())))
    })
}
fn members() -> Vec<MemberDef> {
    vec![
        prop("count", "int", |o| {
            paths(o, |_, items| Ok(ApiValue::Int(items.len() as i64)))
        }),
        method(
            "item",
            vec![Param::new("index", ParamType::Int)],
            "cw.fusion.Occurrence",
            |o, a| {
                paths(o, |d, items| {
                    Ok(index_of(&a[0])
                        .and_then(|i| items.get(i))
                        .map_or(ApiValue::None, |p| instance(d, P::Item(p.clone()))))
                })
            },
        ),
        method(
            "itemByName",
            vec![Param::new("name", ParamType::Str)],
            "cw.fusion.Occurrence",
            |o, a| {
                paths(o, |d, items| {
                    for p in items {
                        if d.occurrence_name(p.leaf())? == a[0].as_str() {
                            return Ok(instance(d, P::Item(p)));
                        }
                    }
                    Ok(ApiValue::None)
                })
            },
        ),
    ]
}
macro_rules! flag {
    ($name:literal,$get:ident,$set:ident) => {
        prop_rw(
            $name,
            "bool",
            |o| path(o, |d, p| d.$get(p).map(ApiValue::Bool)),
            ParamType::Bool,
            |o, v| path(o, |d, p| d.$set(p, v.as_bool()).map(drop)),
        )
    };
}
pub(super) fn install(classes: &mut Vec<ClassDef>) {
    let design = classes
        .iter_mut()
        .find(|c| c.class_type == T::Design.class())
        .unwrap();
    design.members.extend([
        prop("activeOccurrence", "cw.fusion.Occurrence", |o| {
            with(o, |d, _| {
                Ok(d.active_occurrence()
                    .map_or(ApiValue::None, |p| instance(d, P::Item(p))))
            })
        }),
        method("activateRootComponent", vec![], "bool", |o, _| {
            with(o, |d, _| d.activate_root_component().map(ApiValue::Bool))
        }),
    ]);
    let component_class = classes
        .iter_mut()
        .find(|c| c.class_type == "cw::fusion::Component")
        .unwrap();
    component_class.members.extend([
        prop("occurrences", "cw.fusion.Occurrences", |o| {
            component(o, |d, k| Ok(instance(d, P::Direct(k))))
        }),
        prop("allOccurrences", "cw.fusion.OccurrenceList", |o| {
            component(o, |d, k| Ok(instance(d, P::All(k))))
        }),
        prop("id", "str", |o| {
            component(o, |d, k| d.component_id(k).map(ApiValue::Str))
        }),
        prop("revisionId", "str", |o| {
            component(o, |d, k| d.component_revision_id(k).map(ApiValue::Str))
        }),
        prop_rw(
            "description",
            "str",
            |o| component(o, |d, k| d.component_description(k).map(ApiValue::Str)),
            ParamType::Str,
            |o, v| {
                component(o, |d, k| {
                    d.set_component_description(k, v.as_str()).map(drop)
                })
            },
        ),
        prop_rw(
            "partNumber",
            "str",
            |o| component(o, |d, k| d.component_part_number(k).map(ApiValue::Str)),
            ParamType::Str,
            |o, v| {
                component(o, |d, k| {
                    d.set_component_part_number(k, v.as_str()).map(drop)
                })
            },
        ),
        prop_rw(
            "opacity",
            "float",
            |o| component(o, |d, k| d.component_opacity(k).map(ApiValue::Float)),
            ParamType::Float,
            |o, v| component(o, |d, k| d.set_component_opacity(k, v.as_float()).map(drop)),
        ),
    ]);
    let mut direct = members();
    let matrix = || Param::new("transform", object(Matrix4::CLASS));
    let source = || Param::new("component", object("cw::fusion::Component"));
    direct.extend([
        method(
            "addNewComponent",
            vec![matrix()],
            "cw.fusion.Occurrence",
            |o, a| add(o, a, false, false),
        ),
        method(
            "addNewSheetMetalComponent",
            vec![matrix()],
            "cw.fusion.Occurrence",
            |o, a| add(o, a, false, true),
        ),
        method(
            "addExistingComponent",
            vec![source(), matrix()],
            "cw.fusion.Occurrence",
            |o, a| add(o, a, false, false),
        ),
        method(
            "addNewComponentCopy",
            vec![source(), matrix()],
            "cw.fusion.Occurrence",
            |o, a| add(o, a, true, false),
        ),
    ]);
    classes.push(class(DIRECT, Some(BASE), direct));
    classes.push(class(LIST, Some(BASE), members()));
    classes.push(class(
        OCC,
        Some(BASE),
        vec![
            prop("name", "str", |o| {
                path(o, |d, p| d.occurrence_name(p.leaf()).map(ApiValue::Str))
            }),
            method("activate", vec![], "bool", |o, _| {
                path(o, |d, p| d.activate_occurrence(p).map(ApiValue::Bool))
            }),
            method("deleteMe", vec![], "bool", |o, _| {
                path(o, |d, p| d.delete_occurrence(p).map(ApiValue::Bool))
            }),
            prop("isActive", "bool", |o| {
                path(o, |d, p| d.occurrence_is_active(p).map(ApiValue::Bool))
            }),
            prop("isReferencedComponent", "bool", |o| {
                path(o, |d, p| d.occurrence_is_referenced(p).map(ApiValue::Bool))
            }),
            prop("visibleOpacity", "float", |o| {
                path(o, |d, p| {
                    d.occurrence_visible_opacity(p).map(ApiValue::Float)
                })
            }),
            prop("timelineObject", "cw.fusion.TimelineObject", |o| {
                path(o, |d, p| {
                    Ok(d.occurrence_timeline_object(p)?
                        .map_or(ApiValue::None, |k| value(d, T::Entry(k))))
                })
            }),
            prop("fullPathName", "str", |o| {
                path(o, |d, p| d.occurrence_full_path_name(p).map(ApiValue::Str))
            }),
            prop("component", "cw.fusion.Component", |o| {
                path(o, |d, p| {
                    Ok(value(d, T::Component(d.occurrence_component(p)?)))
                })
            }),
            prop("childOccurrences", "cw.fusion.OccurrenceList", |o| {
                path(o, |d, p| Ok(instance(d, P::Children(p.clone()))))
            }),
            prop("assemblyContext", "cw.fusion.Occurrence", |o| {
                path(o, |d, p| {
                    Ok(p.assembly_context()
                        .map_or(ApiValue::None, |c| instance(d, P::Item(c))))
                })
            }),
            prop("nativeObject", "cw.fusion.Occurrence", |o| {
                path(o, |d, p| {
                    Ok(p.native_object()
                        .map_or(ApiValue::None, |c| instance(d, P::Item(c))))
                })
            }),
            prop("isVisible", "bool", |o| {
                path(o, |d, p| d.occurrence_is_visible(p).map(ApiValue::Bool))
            }),
            flag!(
                "isLightBulbOn",
                occurrence_light_bulb,
                set_occurrence_light_bulb
            ),
            flag!(
                "isGrounded",
                occurrence_is_grounded,
                set_occurrence_grounded
            ),
            flag!(
                "isSelectable",
                occurrence_is_selectable,
                set_occurrence_selectable
            ),
            flag!(
                "isIsolated",
                occurrence_is_isolated,
                set_occurrence_isolated
            ),
            prop_rw(
                "transform2",
                "cw.core.Matrix3D",
                |o| {
                    let m = path(o, |d, p| d.occurrence_transform2(p))?;
                    Ok(wrap(Matrix4::from_array(&m).map_err(|_| invalid())?))
                },
                object(Matrix4::CLASS),
                |o, v| {
                    let m = arg::<Matrix4>(&v)?;
                    path(o, |d, p| {
                        d.set_occurrence_transform2(p, m.as_array()).map(drop)
                    })
                },
            ),
        ],
    ));
}
