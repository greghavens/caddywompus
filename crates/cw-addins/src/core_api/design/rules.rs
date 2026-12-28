//! Live design and profile rules for the shared script dispatcher.
use super::*;
use cw_design::sheet_rules::{
    SheetMetalError as Error, SheetMetalRule as Rule, SheetMetalRuleValue as Length,
    SheetMetalRules as Rules,
};

const RULES: &str = "cw::fusion::SheetMetalRules";
const RULE: &str = "cw::fusion::SheetMetalRule";
const DIM: &str = "cw::fusion::SheetMetalRuleValue";

fn missing() -> cw_design::DesignError {
    cw_design::DesignError::bad_call("sheet metal rule is no longer valid")
}
fn failed(e: Error) -> BindingError {
    BindingError::Runtime(crate::error::runtime_error_text(
        e.code() as i32,
        &e.message(),
    ))
}
fn wrapped(o: impl ApiObject) -> ApiValue {
    ApiValue::Object(ObjRef::new(o))
}

#[derive(Debug, Clone)]
enum Book {
    Document(ComponentKey),
    Profile(Rules),
}
impl ApiObject for Book {
    fn object_type(&self) -> String {
        RULES.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        match (self, other.as_any().downcast_ref::<Self>()) {
            (Self::Document(a), Some(Self::Document(b))) => a == b,
            (Self::Profile(a), Some(Self::Profile(b))) => a.same_collection(b),
            _ => false,
        }
    }
    fn is_valid(&self) -> bool {
        match self {
            Self::Profile(_) => true,
            Self::Document(c) => access(Some(*c), |_| Ok(())).is_ok(),
        }
    }
}
impl Book {
    fn read<R>(
        &self,
        f: impl FnOnce(&Rules, Option<&cw_design::sheet_rules::SheetRuleSet>) -> R,
    ) -> BindingResult<R> {
        match self {
            Self::Profile(library) => Ok(f(library, None)),
            Self::Document(root) => access(Some(*root), |d| {
                let set = d.sheet_rules()?;
                Ok(f(set.collection(), Some(&set)))
            }),
        }
    }

    fn lookup(&self, index: Option<usize>, name: Option<&str>) -> BindingResult<ApiValue> {
        self.read(|book, set| {
            let Some(rule) = index
                .and_then(|n| book.item(n))
                .or_else(|| book.item_by_name(name?))
            else {
                return ApiValue::None;
            };
            match (self, set) {
                (Self::Document(root), Some(s)) => {
                    s.find(&rule.name()).map_or(ApiValue::None, |(id, _)| {
                        wrapped(Definition::Local(*root, id))
                    })
                }
                (Self::Profile(book), _) => wrapped(Definition::Preset(book.clone(), rule)),
                _ => ApiValue::None,
            }
        })
    }
}
#[derive(Debug, Clone)]
enum Definition {
    Local(ComponentKey, u64),
    Preset(Rules, Rule),
}
impl ApiObject for Definition {
    fn object_type(&self) -> String {
        RULE.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        match (self, other.as_any().downcast_ref::<Self>()) {
            (Self::Local(a, x), Some(Self::Local(b, y))) => a == b && x == y,
            (Self::Preset(_, a), Some(Self::Preset(_, b))) => a.same_rule(b),
            _ => false,
        }
    }
    fn is_valid(&self) -> bool {
        match self {
            Self::Preset(_, r) => r.is_valid(),
            Self::Local(root, key) => {
                access(Some(*root), |d| Ok(d.sheet_rules()?.get(*key).is_some())).unwrap_or(false)
            }
        }
    }
}
impl Definition {
    fn read<R>(&self, f: impl FnOnce(&Rule) -> R) -> BindingResult<R> {
        match self {
            Self::Preset(_, rule) if rule.is_valid() => Ok(f(rule)),
            Self::Preset(..) => Err(invalid()),
            Self::Local(root, key) => access(Some(*root), |d| {
                let set = d.sheet_rules()?;
                let rule = set.get(*key).ok_or_else(missing)?;
                Ok(f(&rule))
            }),
        }
    }
    fn write(&self, f: impl FnOnce(&Rule) -> Result<(), Error>) -> BindingResult<()> {
        match self {
            Self::Preset(_, rule) => f(rule).map_err(failed),
            Self::Local(root, key) => access(Some(*root), |d| d.edit_sheet_rule(*key, f)),
        }
    }
}

#[derive(Debug, Clone)]
struct Dimension(Definition, fn(&Rule) -> Length);
impl ApiObject for Dimension {
    fn object_type(&self) -> String {
        DIM.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        self.0.is_valid()
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>().is_some_and(|v| {
            self.0.same_object(&v.0)
                && self
                    .0
                    .read(|r| (self.1)(r).kind() == (v.1)(r).kind())
                    .unwrap_or(false)
        })
    }
}

fn def(o: &ObjRef) -> BindingResult<&Definition> {
    downcast::<Definition>(o, "sheet metal rule")
}
fn book(o: &ObjRef) -> BindingResult<&Book> {
    downcast::<Book>(o, "sheet metal rules")
}
fn dim(o: &ObjRef) -> BindingResult<&Dimension> {
    downcast::<Dimension>(o, "rule dimension")
}
fn length(o: &ObjRef, kind: fn(&Rule) -> Length) -> BindingResult<ApiValue> {
    Ok(wrapped(Dimension(def(o)?.clone(), kind)))
}

fn copy(o: &ObjRef, args: &[ApiValue]) -> BindingResult<ApiValue> {
    let source = def(args[0].as_object().ok_or_else(invalid)?)?.read(Clone::clone)?;
    let name = args[1].as_str();
    match book(o)? {
        Book::Profile(rules) => Ok(wrapped(Definition::Preset(
            rules.clone(),
            rules.add_by_copy(&source, name).map_err(failed)?,
        ))),
        Book::Document(root) => access(Some(*root), |d| {
            let id = d.copy_sheet_rule(&source, name)?;
            Ok(wrapped(Definition::Local(*root, id)))
        }),
    }
}

fn active(o: &ObjRef) -> BindingResult<ApiValue> {
    with(o, |d, t| {
        let T::Component(c) = t else { unreachable!() };
        let Some(name) = d.component_sheet_metal_rule(c)? else {
            return Ok(ApiValue::None);
        };
        Ok(d.sheet_rules()?
            .find(&name)
            .map_or(ApiValue::None, |(id, _)| {
                wrapped(Definition::Local(d.root_component_key(), id))
            }))
    })
}
fn assign(o: &ObjRef, v: ApiValue) -> BindingResult<()> {
    let candidate = def(v.as_object().ok_or_else(invalid)?)?;
    with(o, |d, t| {
        let T::Component(c) = t else { unreachable!() };
        match candidate {
            Definition::Local(root, id) if *root == d.root_component_key() => {
                let name = d.sheet_rules()?.get(*id).ok_or_else(missing)?.name();
                d.set_component_sheet_metal_rule(c, &name).map(drop)
            }
            Definition::Preset(lib, rule) if rule.is_valid() => {
                d.assign_sheet_preset(c, &rule.name(), lib)
            }
            _ => Err(missing()),
        }
    })
}

fn collection_class() -> ClassDef {
    class(
        RULES,
        Some(BASE),
        vec![
            prop("count", "int", |o| {
                book(o)?.read(|c, _| ApiValue::Int(i64::try_from(c.count()).unwrap_or(i64::MAX)))
            }),
            method(
                "item",
                vec![Param::new("index", ParamType::Int)],
                "cw.fusion.SheetMetalRule",
                |o, a| book(o)?.lookup(usize::try_from(a[0].as_int()).ok(), None),
            ),
            method(
                "itemByName",
                vec![Param::new("name", ParamType::Str)],
                "cw.fusion.SheetMetalRule",
                |o, a| book(o)?.lookup(None, Some(a[0].as_str())),
            ),
            method(
                "addByCopy",
                vec![
                    Param::new("existingSheetMetalRule", object(RULE)),
                    Param::new("name", ParamType::Str),
                ],
                "cw.fusion.SheetMetalRule",
                copy,
            ),
        ],
    )
}
fn dimension_class() -> ClassDef {
    class(
        DIM,
        Some(BASE),
        vec![
            prop_rw(
                "expression",
                "str",
                |o| {
                    let Dimension(owner, get) = dim(o)?;
                    owner.read(|r| ApiValue::Str(get(r).expression()))
                },
                ParamType::Str,
                |o, v| {
                    let Dimension(owner, get) = dim(o)?;
                    owner.write(|r| get(r).set_expression(v.as_str()))
                },
            ),
            prop_rw(
                "value",
                "float",
                |o| {
                    let Dimension(owner, get) = dim(o)?;
                    owner
                        .read(|r| get(r).value())?
                        .map(ApiValue::Float)
                        .map_err(failed)
                },
                ParamType::Float,
                |o, v| {
                    let Dimension(owner, get) = dim(o)?;
                    owner.write(|r| get(r).set_value(v.as_float()))
                },
            ),
        ],
    )
}
fn definition_class() -> ClassDef {
    let mut members = vec![
        prop_rw(
            "name",
            "str",
            |o| def(o)?.read(|r| ApiValue::Str(r.name())),
            ParamType::Str,
            |o, v| def(o)?.write(|r| r.set_name(v.as_str())),
        ),
        prop("units", "str", |o| {
            def(o)?.read(|r| ApiValue::Str(r.units()))
        }),
        prop("parentDesign", "cw.fusion.Design", |o| match def(o)? {
            Definition::Preset(..) => Ok(ApiValue::None),
            Definition::Local(root, _) => access(Some(*root), |d| Ok(value(d, T::Design))),
        }),
        prop("isUsed", "bool", |o| {
            def(o)?
                .read(Rule::is_used)?
                .map(ApiValue::Bool)
                .map_err(failed)
        }),
        prop_rw(
            "isDefault",
            "bool",
            |o| {
                def(o)?
                    .read(Rule::is_default)?
                    .map(ApiValue::Bool)
                    .map_err(failed)
            },
            ParamType::Bool,
            |o, v| def(o)?.write(|r| r.set_is_default(v.as_bool()).map(drop)),
        ),
        prop_rw(
            "kFactor",
            "float",
            |o| def(o)?.read(|r| ApiValue::Float(r.k_factor())),
            ParamType::Float,
            |o, v| def(o)?.write(|r| r.set_k_factor(v.as_float())),
        ),
        method("deleteMe", vec![], "bool", |o, _| {
            def(o)?.write(Rule::delete_me)?;
            Ok(ApiValue::Bool(true))
        }),
    ];
    macro_rules! size {
        ($name:literal, $method:ident) => {
            prop($name, "cw.fusion.SheetMetalRuleValue", |o| {
                length(o, Rule::$method)
            })
        };
    }
    macro_rules! relief {
        ($name:literal,$get:ident,$set:ident) => {
            prop_rw(
                $name,
                "int",
                |o| def(o)?.read(|r| int_value(r.$get().to_i32())),
                ParamType::Int,
                |o, v| def(o)?.write(|r| r.$set(to_i32(&v))),
            )
        };
    }
    members.extend([
        size!("thickness", thickness),
        size!("gap", gap),
        size!("bendRadius", bend_radius),
        size!("reliefWidth", relief_width),
        size!("reliefDepth", relief_depth),
        size!("reliefRemnant", relief_remnant),
        size!("twoBendReliefSize", two_bend_relief_size),
        size!("threeBendReliefRadius", three_bend_relief_radius),
        relief!("reliefShape", relief_shape, set_relief_shape_i32),
        relief!(
            "twoBendReliefShape",
            two_bend_relief_shape,
            set_two_bend_relief_shape_i32
        ),
        relief!(
            "twoBendReliefPlacement",
            two_bend_relief_placement,
            set_two_bend_relief_placement_i32
        ),
        relief!(
            "threeBendReliefShape",
            three_bend_relief_shape,
            set_three_bend_relief_shape_i32
        ),
    ]);
    class(RULE, Some(BASE), members)
}

pub(super) fn install(classes: &mut Vec<ClassDef>) {
    let design = classes
        .iter_mut()
        .find(|c| c.class_type == T::Design.class())
        .unwrap();
    design.members.extend([
        prop("designSheetMetalRules", "cw.fusion.SheetMetalRules", |o| {
            with(o, |d, _| {
                Ok(wrapped(Book::Document(d.root_component_key())))
            })
        }),
        prop(
            "librarySheetMetalRules",
            "cw.fusion.SheetMetalRules",
            |_| {
                let rules = require_session()?
                    .manager
                    .borrow()
                    .sheet_library()
                    .map_err(BindingError::Runtime)?;
                Ok(wrapped(Book::Profile(rules)))
            },
        ),
    ]);
    let component = classes
        .iter_mut()
        .find(|c| c.class_type == "cw::fusion::Component")
        .unwrap();
    component.members.push(prop_rw(
        "activeSheetMetalRule",
        "cw.fusion.SheetMetalRule",
        active,
        object(RULE),
        assign,
    ));
    classes.extend([collection_class(), definition_class(), dimension_class()]);
    let enumeration = |class_type, values| ClassDef {
        class_type,
        base: None,
        kind: ClassKind::Enum(values),
        members: Vec::new(),
    };
    classes.extend([
        enumeration(
            "cw::fusion::BendReliefShapes",
            vec![
                ("StraightBendReliefShape", 0),
                ("TearBendReliefShape", 1),
                ("RoundBendReliefShape", 2),
            ],
        ),
        enumeration(
            "cw::fusion::TwoBendReliefShapes",
            vec![
                ("RoundTwoBendReliefShape", 0),
                ("SquareTwoBendReliefShape", 1),
                ("TearTwoBendReliefShape", 2),
                ("TrimToBendTwoBendReliefShape", 3),
                ("LinearWeldTwoBendReliefShape", 4),
                ("ArcWeldTwoBendReliefShape", 5),
                ("LaserWeldTwoBendReliefShape", 6),
            ],
        ),
        enumeration(
            "cw::fusion::TwoBendReliefPlacements",
            vec![
                ("NoTwoBendReliefPlacement", 0),
                ("IntersectionTwoBendReliefPlacement", 1),
                ("TangentTwoBendReliefPlacement", 2),
                ("VertexTwoBendReliefPlacement", 3),
            ],
        ),
        enumeration(
            "cw::fusion::ThreeBendReliefShapes",
            vec![
                ("NoReplacementThreeBendReliefShape", 0),
                ("IntersectionThreeBendReliefShape", 1),
                ("FullRoundThreeBendReliefShape", 2),
                ("RoundWithRadiusThreeBendReliefShape", 3),
            ],
        ),
    ]);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{manifest::ReaderSettings, paths::HostPaths};
    use std::{
        cell::RefCell,
        sync::{Arc, Mutex},
    };

    fn handle(v: ApiValue) -> ObjRef {
        v.as_object().expect("API handle").clone()
    }

    #[test]
    #[allow(clippy::arc_with_non_send_sync)]
    fn rule_handles_follow_renames_and_journal_edits() {
        let dir = tempfile::tempdir().unwrap();
        let manager = Rc::new(RefCell::new(ScriptManager::new(
            HostPaths::under(dir.path()),
            ReaderSettings::default(),
            Default::default(),
        )));
        let path = manager.borrow().paths().user_data.join("sheet-metal.rules");
        let session = HostSession::new(manager, "1");
        let d = Design::new_parametric();
        let design = handle(value(&d, T::Design));
        let component = handle(value(&d, T::Component(d.active_component())));
        let doc = Arc::new(Mutex::new(cw_design::Document::new(d)));
        *session.document.borrow_mut() = Some(doc.clone());
        install_session(session);
        let schema = core_schema();
        let get = |o: &ObjRef, name: &str| schema.get(o, name).unwrap();
        let member = |o: &ObjRef, name: &str| handle(get(o, name));
        let library = member(&design, "librarySheetMetalRules");
        let local = member(&design, "designSheetMetalRules");
        assert_eq!(get(&local, "count").as_int(), 0);
        let first = handle(schema.call(&library, "item", &[ApiValue::Int(0)]).unwrap());
        let copy = |set: &ObjRef, source: &ObjRef, name: &str| {
            handle(
                schema
                    .call(
                        set,
                        "addByCopy",
                        &[
                            ApiValue::Object(source.clone()),
                            ApiValue::Str(name.to_owned()),
                        ],
                    )
                    .unwrap(),
            )
        };
        let preset = copy(&library, &first, "Sheet stock");
        schema
            .set(&preset, "kFactor", ApiValue::Float(0.365))
            .unwrap();
        let rule = copy(&local, &preset, "Stock");
        let gauge = member(&rule, "thickness");
        let radius = member(&rule, "bendRadius");
        assert!((get(&rule, "kFactor").as_float() - 0.365).abs() < 1e-9);
        assert!(design.same(&member(&rule, "parentDesign")));
        schema
            .set(&gauge, "expression", ApiValue::Str("2 mm".into()))
            .unwrap();
        schema
            .set(&radius, "expression", ApiValue::Str("2 * Thickness".into()))
            .unwrap();
        schema
            .set(&rule, "name", ApiValue::Str("Renamed".into()))
            .unwrap();
        assert!(
            schema
                .set(
                    &gauge,
                    "expression",
                    ApiValue::Str("Thickness + 1 mm".into())
                )
                .is_err()
        );
        schema.set(&gauge, "value", ApiValue::Float(0.3)).unwrap();
        assert!((get(&radius, "value").as_float() - 0.6).abs() < 1e-9);
        let renamed = handle(
            schema
                .call(&local, "itemByName", &[ApiValue::Str("Renamed".into())])
                .unwrap(),
        );
        assert!(rule.same(&renamed));
        assert!(gauge.same(&member(&renamed, "thickness")));
        schema
            .set(
                &component,
                "activeSheetMetalRule",
                ApiValue::Object(rule.clone()),
            )
            .unwrap();
        assert!(rule.same(&member(&component, "activeSheetMetalRule")));
        assert!(get(&rule, "isUsed").as_bool());
        assert!(schema.call(&rule, "deleteMe", &[]).is_err());
        let other = copy(&local, &rule, "Unused");
        assert!(!get(&other, "isUsed").as_bool());
        schema.call(&other, "deleteMe", &[]).unwrap();
        assert!(!other.object().is_valid());
        doc.lock().unwrap().design_mut().undo().unwrap();
        assert!(other.object().is_valid());
        assert_eq!(get(&local, "count").as_int(), 2);
        schema.call(&preset, "deleteMe", &[]).unwrap();
        assert!(!preset.object().is_valid());
        let saved = cw_design::sheet_rules::RuleLibraryStore::open(&path).unwrap();
        assert!(
            Rules::open_library(&saved)
                .item_by_name("Sheet stock")
                .is_none()
        );
        assert!(rule.object().is_valid());
        clear_session();
        assert!(!gauge.object().is_valid());
    }
}
