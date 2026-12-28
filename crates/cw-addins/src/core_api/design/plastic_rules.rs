//! Plastic material presets and design-bound definitions.
use super::*;
use cw_design::plastic_rules::{
    MaterialRef, PlasticRule as Rule, PlasticRuleValue as Length, PlasticRules as Rules,
    SheetMetalError as Error,
};
const RULES: &str = "cw::fusion::PlasticRules";
const RULE: &str = "cw::fusion::PlasticRule";
const DIM: &str = "cw::fusion::PlasticRuleValue";
const MATERIAL: &str = "cw::core::Material";

rule_handles!(
    cw_design::plastic_rules::PlasticRuleSet,
    plastic_rules,
    edit_plastic_rule,
    copy_plastic_rule,
    "cw.fusion.PlasticRule",
    "existingPlasticRule"
);

fn find(rules: &Rules, name: &str) -> BindingResult<Option<Rule>> {
    rules.item_by_name(name).map(Some).map_err(failed)
}
fn duplicate(set: &Rules, source: &Rule, name: &str) -> Result<Rule, Error> {
    set.add_by_copy(Some(source), name)
}

fn active(o: &ObjRef) -> BindingResult<ApiValue> {
    with(o, |d, t| {
        let T::Component(c) = t else { unreachable!() };
        Ok(d.active_plastic_rule(c)?.map_or(ApiValue::None, |id| {
            wrapped(Definition::Local(d.root_component_key(), id))
        }))
    })
}
fn assign(o: &ObjRef, v: ApiValue) -> BindingResult<()> {
    let rule = def(v.as_object().ok_or_else(invalid)?)?;
    with(o, |d, t| {
        let T::Component(c) = t else { unreachable!() };
        match rule {
            Definition::Local(root, id) if *root == d.root_component_key() => {
                d.assign_plastic_rule(c, *id)
            }
            Definition::Preset(_, rule) if rule.is_valid() => {
                d.import_plastic_preset(c, rule).map(drop)
            }
            _ => Err(missing()),
        }
    })
}
#[derive(Clone, Debug)]
struct Material(MaterialRef);
impl ApiObject for Material {
    fn object_type(&self) -> String {
        MATERIAL.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other
            .as_any()
            .downcast_ref::<Self>()
            .is_some_and(|m| self.0.id == m.0.id)
    }
}
fn material_class() -> ClassDef {
    class(
        MATERIAL,
        Some(BASE),
        vec![
            prop("name", "str", |o| {
                Ok(ApiValue::Str(
                    downcast::<Material>(o, "material")?.0.name.clone(),
                ))
            }),
            prop("id", "str", |o| {
                Ok(ApiValue::Str(
                    downcast::<Material>(o, "material")?.0.id.clone(),
                ))
            }),
        ],
    )
}
fn definition_class() -> ClassDef {
    macro_rules! standard {
        ($key:literal,$name:ident,$set:ident) => {
            prop_rw(
                $key,
                "float",
                |o| def(o)?.read(|r| ApiValue::Float(r.$name())),
                ParamType::Float,
                |o, v| def(o)?.write(|r| r.$set(v.as_float())),
            )
        };
    }
    macro_rules! nominal {
        ($label:literal,$get:ident) => {
            prop($label, "cw.fusion.PlasticRuleValue", |o| {
                length(o, Rule::$get)
            })
        };
    }
    class(
        RULE,
        Some(BASE),
        vec![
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
            prop_rw(
                "material",
                "cw.core.Material",
                |o| {
                    def(o)?.read(|r| {
                        r.material()
                            .map_or(ApiValue::None, |m| wrapped(Material(m)))
                    })
                },
                object(MATERIAL),
                |o, v| {
                    let material = v
                        .as_object()
                        .map(|m| downcast::<Material>(m, "material").map(|h| h.0.clone()))
                        .transpose()?;
                    def(o)?.write(|r| r.set_material(material))
                },
            ),
            standard!("minimumThickness", minimum_thickness, set_minimum_thickness),
            standard!("maximumThickness", maximum_thickness, set_maximum_thickness),
            standard!(
                "minimumDraftAngle",
                minimum_draft_angle,
                set_minimum_draft_angle
            ),
            nominal!("thickness", thickness),
            nominal!("thicknessVariation", thickness_variation),
            nominal!("draftAngle", draft_angle),
            nominal!("nominalRadius", nominal_radius),
            nominal!("knifeEdgeThreshold", knife_edge_threshold),
            nominal!("revealHeight", reveal_height),
            nominal!("clearance", clearance),
            prop("parentDesign", "cw.fusion.Design", |o| match def(o)? {
                Definition::Local(root, _) => access(Some(*root), |d| Ok(value(d, T::Design))),
                Definition::Preset(..) => access(None, |d| Ok(value(d, T::Design))),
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
                |o, v| def(o)?.write(|r| r.set_is_default(v.as_bool())),
            ),
            prop("isUsed", "bool", |o| {
                def(o)?.read(|r| ApiValue::Bool(r.is_used()))
            }),
            method("deleteMe", vec![], "bool", |o, _| {
                def(o)?.write(|r| r.delete_me().map(drop))?;
                Ok(ApiValue::Bool(true))
            }),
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
                    owner.read(|r| ApiValue::Float(get(r).value()))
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

pub(super) fn install(classes: &mut Vec<ClassDef>) {
    let design = classes
        .iter_mut()
        .find(|c| c.class_type == T::Design.class())
        .unwrap();
    design.members.extend([
        prop("designPlasticRules", "cw.fusion.PlasticRules", |o| {
            with(o, |d, _| {
                Ok(wrapped(Book::Document(d.root_component_key())))
            })
        }),
        prop("libraryPlasticRules", "cw.fusion.PlasticRules", |o| {
            let name = with(o, |d, _| d.component_name(d.root_component_key()))?;
            let rules = require_session()?
                .manager
                .borrow()
                .plastic_library(&name)
                .map_err(BindingError::Runtime)?;
            Ok(wrapped(Book::Profile(rules)))
        }),
    ]);
    let component = classes
        .iter_mut()
        .find(|c| c.class_type == "cw::fusion::Component")
        .unwrap();
    component.members.push(prop_rw(
        "activePlasticRule",
        "cw.fusion.PlasticRule",
        active,
        object(RULE),
        assign,
    ));
    classes.extend([
        collection_class(),
        definition_class(),
        dimension_class(),
        material_class(),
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
    fn local_plastic_rules_follow_active_component_and_keep_native_read_only_values() {
        let dir = tempfile::tempdir().unwrap();
        let manager = Rc::new(RefCell::new(ScriptManager::new(
            HostPaths::under(dir.path()),
            ReaderSettings::default(),
            Default::default(),
        )));
        let path = manager.borrow().paths().user_data.join("plastic.rules");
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
        let library = member(&design, "libraryPlasticRules");
        let local = member(&design, "designPlasticRules");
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
        let preset = copy(&library, &first, "Thin wall");
        let rule = copy(&local, &preset, "Shell");
        let duplicate = copy(&local, &preset, "Shell");
        let second = handle(schema.call(&local, "item", &[ApiValue::Int(1)]).unwrap());
        assert!(second.same(&duplicate));
        assert!(!rule.same(&duplicate));
        let gauge = member(&rule, "thickness");
        let original = get(&gauge, "value").as_float();
        assert!(schema.set(&gauge, "value", ApiValue::Float(0.9)).is_err());
        assert_eq!(get(&gauge, "value").as_float(), original);
        assert!(
            schema
                .call(&local, "itemByName", &[ApiValue::Str("Unknown".into())])
                .is_err()
        );
        assert!(design.same(&member(&rule, "parentDesign")));
        for key in [
            "thicknessVariation",
            "draftAngle",
            "nominalRadius",
            "knifeEdgeThreshold",
            "revealHeight",
            "clearance",
        ] {
            assert!(!get(&member(&rule, key), "expression").as_str().is_empty());
        }
        schema
            .set(
                &component,
                "activePlasticRule",
                ApiValue::Object(duplicate.clone()),
            )
            .unwrap();
        assert!(duplicate.same(&member(&component, "activePlasticRule")));
        assert!(!get(&rule, "isUsed").as_bool());
        assert!(get(&duplicate, "isUsed").as_bool());
        schema
            .set(&duplicate, "name", ApiValue::Str("Housing".into()))
            .unwrap();
        assert!(schema.call(&duplicate, "deleteMe", &[]).is_err());
        schema.call(&rule, "deleteMe", &[]).unwrap();
        assert!(duplicate.same(&member(&component, "activePlasticRule")));
        assert!(!gauge.object().is_valid());
        doc.lock().unwrap().design_mut().undo().unwrap();
        assert!(gauge.object().is_valid());
        schema
            .set(&preset, "minimumDraftAngle", ApiValue::Float(0.07))
            .unwrap();
        let store = cw_design::plastic_rules::PlasticRuleLibraryStore::open(&path).unwrap();
        let saved = Rules::library(&store, "Test")
            .item_by_name("Thin wall")
            .unwrap();
        assert_eq!(saved.minimum_draft_angle(), 0.07);
        clear_session();
    }
}
