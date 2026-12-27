//! Ordered loft sections are shared by the feature input and its collection.
use super::*;
use cw_design::geometry::BodyOperation;

pub(super) const FEATURE: &str = "cw::fusion::LoftFeature";
const INPUT: &str = "cw::fusion::LoftFeatureInput";
const SECTIONS: &str = "cw::fusion::LoftSections";
const SECTION: &str = "cw::fusion::LoftSection";

#[derive(Clone)]
struct Request {
    design: ComponentKey,
    component: ComponentKey,
    operation: Rc<std::cell::Cell<BodyOperation>>,
    sections: Rc<RefCell<Vec<(EntryKey, usize)>>>,
}

struct LoftObject(Request, &'static str, Option<usize>);
impl ApiObject for LoftObject {
    fn object_type(&self) -> String {
        self.1.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.0.design), |d| {
            Ok(d.component_name(self.0.component).is_ok()
                && self.2.is_none_or(|i| {
                    self.0
                        .sections
                        .borrow()
                        .get(i)
                        .is_some_and(|&(k, p)| Profile(k, p).live(d))
                }))
        })
        .unwrap_or(false)
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>().is_some_and(|b| {
            self.1 == b.1 && self.2 == b.2 && Rc::ptr_eq(&self.0.sections, &b.0.sections)
        })
    }
}
fn request(o: &ObjRef) -> BindingResult<&Request> {
    Ok(&downcast::<LoftObject>(o, "loft input")?.0)
}
impl Request {
    fn object(&self, class: &'static str, index: Option<usize>) -> ApiValue {
        ApiValue::Object(ObjRef::new(LoftObject(self.clone(), class, index)))
    }
}
fn body_operation(value: &ApiValue) -> BindingResult<BodyOperation> {
    let code = to_i32(value);
    if !(0..=3).contains(&code) {
        return Err(BindingError::Runtime("unsupported loft operation".into()));
    }
    Ok(BodyOperation::from_api(code))
}

pub(super) fn classes() -> Vec<ClassDef> {
    let mut features = collection_members("cw.fusion.LoftFeature");
    features.extend([
        method(
            "createInput",
            vec![Param::new("operation", ParamType::Int)],
            "cw.fusion.LoftFeatureInput",
            |o, a| {
                let operation = Rc::new(std::cell::Cell::new(body_operation(&a[0])?));
                on(o, |d, s| {
                    let Lofts(component) = s else { unreachable!() };
                    Ok(Request {
                        design: d.root_component_key(),
                        component,
                        operation,
                        sections: Rc::default(),
                    }
                    .object(INPUT, None))
                })
            },
        ),
        method(
            "add",
            vec![Param::new("input", object(INPUT))],
            "cw.fusion.LoftFeature",
            |o, a| {
                let def = request(a[0].as_object().ok_or_else(invalid)?)?;
                on(o, |d, s| {
                    let Lofts(c) = s else { unreachable!() };
                    active(d, c)?;
                    if def.design != d.root_component_key() || def.component != c {
                        return Err(cw_design::DesignError::bad_call(
                            "the input belongs to another component",
                        ));
                    }
                    let key = d.add_loft(&def.sections.borrow(), def.operation.get())?;
                    Ok(item(d, Loft(key)))
                })
            },
        ),
    ]);
    vec![
        class("cw::fusion::LoftFeatures", Some(BASE), features),
        class(
            INPUT,
            Some(BASE),
            vec![
                prop("loftSections", "cw.fusion.LoftSections", |o| {
                    Ok(request(o)?.object(SECTIONS, None))
                }),
                prop_rw(
                    "operation",
                    "int",
                    |o| {
                        Ok(ApiValue::Int(i64::from(
                            request(o)?.operation.get().api_value(),
                        )))
                    },
                    ParamType::Int,
                    |o, v| {
                        request(o)?.operation.set(body_operation(&v)?);
                        Ok(())
                    },
                ),
            ],
        ),
        class(
            SECTIONS,
            Some(BASE),
            vec![
                prop("count", "int", |o| {
                    Ok(ApiValue::Int(request(o)?.sections.borrow().len() as i64))
                }),
                method(
                    "item",
                    vec![Param::new("index", ParamType::Int)],
                    "cw.fusion.LoftSection",
                    |o, a| {
                        let def = request(o)?;
                        Ok(index_of(&a[0])
                            .filter(|i| *i < def.sections.borrow().len())
                            .map_or(ApiValue::None, |i| def.object(SECTION, Some(i))))
                    },
                ),
                method(
                    "add",
                    vec![Param::new("entity", object(PROFILE))],
                    "cw.fusion.LoftSection",
                    |o, a| {
                        let def = request(o)?;
                        let Profile(key, index) = input(&a[0])? else {
                            return Err(invalid());
                        };
                        access(Some(def.design), |d| {
                            if !Profile(key, index).live(d)
                                || !d.component_entries(def.component)?.contains(&key)
                            {
                                return Err(cw_design::DesignError::bad_call(
                                    "the profile is unavailable",
                                ));
                            }
                            let mut sections = def.sections.borrow_mut();
                            let i = sections.len();
                            sections.push((key, index));
                            Ok(def.object(SECTION, Some(i)))
                        })
                    },
                ),
            ],
        ),
        class(
            SECTION,
            Some(BASE),
            vec![prop("entity", "cw.fusion.Profile", |o| {
                let section = downcast::<LoftObject>(o, "loft section")?;
                let (k, i) = section.0.sections.borrow()[section.2.ok_or_else(invalid)?];
                access(Some(section.0.design), |d| Ok(item(d, Profile(k, i))))
            })],
        ),
        class(
            FEATURE,
            Some(BASE),
            vec![
                entry_name(),
                prop("bodies", "cw.fusion.BRepBodies", |o| {
                    on(o, |d, s| {
                        let Loft(k) = s else { unreachable!() };
                        Ok(item(d, Results(k)))
                    })
                }),
            ],
        ),
    ]
}
