use super::*;
use crate::dispatch::VectorValue;
use cw_design::attributes::{AttributeKey, AttributeTarget};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Owner {
    Design,
    Component(ComponentKey),
    Body(BodyKey),
    Entry(EntryKey),
}
impl From<Owner> for AttributeTarget {
    fn from(owner: Owner) -> Self {
        match owner {
            Owner::Design => Self::Design,
            Owner::Component(key) => Self::Component(key),
            Owner::Body(key) => Self::Body(key),
            Owner::Entry(key) => Self::Entry(key),
        }
    }
}

fn attributes<R>(
    o: &ObjRef,
    f: impl FnOnce(&mut Design, &AttributeTarget) -> DesignResult<R>,
) -> BindingResult<R> {
    with(o, |d, t| {
        let T::Attributes(owner) = t else {
            unreachable!()
        };
        f(d, &owner.into())
    })
}
fn attr<R>(
    o: &ObjRef,
    f: impl FnOnce(&mut Design, AttributeKey) -> DesignResult<R>,
) -> BindingResult<R> {
    with(o, |d, t| {
        let T::Attribute(key) = t else { unreachable!() };
        f(d, key)
    })
}
fn vector(d: &Design, keys: Vec<AttributeKey>) -> ApiValue {
    ApiValue::Vector(VectorValue {
        element: "Attribute".into(),
        items: keys
            .into_iter()
            .map(|key| value(d, T::Attribute(key)))
            .collect(),
    })
}
pub(super) fn install(classes: &mut Vec<ClassDef>) {
    for def in classes.iter_mut() {
        if matches!(
            def.class_type,
            "cw::core::Document"
                | "cw::fusion::Design"
                | "cw::fusion::BRepBody"
                | "cw::fusion::Component"
                | "cw::fusion::TimelineObject"
        ) {
            def.members
                .push(prop("attributes", "cw.core.Attributes", |o| {
                    with(o, |d, t| {
                        let owner = match t {
                            T::Design | T::Document => Owner::Design,
                            T::Component(k) => Owner::Component(k),
                            T::Body(k) => Owner::Body(k),
                            T::Entry(k) => Owner::Entry(k),
                            _ => unreachable!(),
                        };
                        Ok(value(d, T::Attributes(owner)))
                    })
                }));
        }
        if def.class_type == T::Design.class() {
            def.members.push(method(
                "findAttributes",
                vec![
                    Param::new("groupName", ParamType::Str),
                    Param::new("attributeName", ParamType::Str),
                ],
                "cw.core.Attribute[]",
                |o, args| {
                    with(o, |d, _| {
                        Ok(vector(
                            d,
                            d.find_attributes(args[0].as_str(), args[1].as_str())?,
                        ))
                    })
                },
            ));
        }
    }
    let group = || Param::new("groupName", ParamType::Str);
    let name = || Param::new("name", ParamType::Str);
    classes.push(class(
        "cw::core::Attributes",
        Some(BASE),
        vec![
            prop("count", "int", |o| {
                attributes(o, |d, t| Ok(ApiValue::Int(d.attributes(t)?.len() as i64)))
            }),
            prop("groupNames", "str[]", |o| {
                attributes(o, |d, t| {
                    Ok(ApiValue::Vector(VectorValue {
                        element: "String".into(),
                        items: d
                            .attribute_group_names(t)?
                            .into_iter()
                            .map(ApiValue::Str)
                            .collect(),
                    }))
                })
            }),
            method(
                "item",
                vec![Param::new("index", ParamType::Int)],
                "cw.core.Attribute",
                |o, a| {
                    attributes(o, |d, t| {
                        Ok(value(
                            d,
                            T::Attribute(
                                d.attribute_item(t, index_of(&a[0]).unwrap_or(usize::MAX))?,
                            ),
                        ))
                    })
                },
            ),
            method(
                "itemByName",
                vec![group(), name()],
                "cw.core.Attribute",
                |o, a| {
                    attributes(o, |d, t| {
                        Ok(d.attribute_by_name(t, a[0].as_str(), a[1].as_str())?
                            .map_or(ApiValue::None, |k| value(d, T::Attribute(k))))
                    })
                },
            ),
            method(
                "itemsByGroup",
                vec![group()],
                "cw.core.Attribute[]",
                |o, a| {
                    attributes(o, |d, t| {
                        Ok(vector(d, d.attributes_by_group(t, a[0].as_str())?))
                    })
                },
            ),
            method(
                "add",
                vec![group(), name(), Param::new("value", ParamType::Str)],
                "cw.core.Attribute",
                |o, a| {
                    attributes(o, |d, t| {
                        let key =
                            d.add_attribute(t, a[0].as_str(), a[1].as_str(), a[2].as_str())?;
                        Ok(value(d, T::Attribute(key)))
                    })
                },
            ),
        ],
    ));
    classes.push(class(
        "cw::core::Attribute",
        Some(BASE),
        vec![
            prop("groupName", "str", |o| {
                attr(o, |d, k| d.attribute_group_name(k).map(ApiValue::Str))
            }),
            prop("name", "str", |o| {
                attr(o, |d, k| d.attribute_name(k).map(ApiValue::Str))
            }),
            prop_rw(
                "value",
                "str",
                |o| attr(o, |d, k| d.attribute_value(k).map(ApiValue::Str)),
                ParamType::Str,
                |o, v| attr(o, |d, k| d.set_attribute_value(k, v.as_str()).map(drop)),
            ),
            prop("parent", "cw.core.Base", |o| {
                attr(o, |d, k| {
                    Ok(match d.attribute_parent(k)? {
                        Some(AttributeTarget::Component(c)) => value(d, T::Component(c)),
                        Some(AttributeTarget::Entry(e)) => value(d, T::Entry(e)),
                        Some(AttributeTarget::Body(b)) => value(d, T::Body(b)),
                        Some(AttributeTarget::Design) => value(d, T::Design),
                        _ => ApiValue::None,
                    })
                })
            }),
            method("deleteMe", vec![], "bool", |o, _| {
                attr(o, |d, k| d.delete_attribute(k).map(ApiValue::Bool))
            }),
        ],
    ));
}
