//! Hem cross sections and paired unfold/refold operations.
use super::*;
use cw_design::{
    geometry::FeatureGeometry as GeometryInput,
    sheet_metal::{HemSize, HemStyle},
};
use std::cell::Cell;

pub(super) const HEM: &str = "cw::fusion::HemFeature";
pub(super) const UNFOLD: &str = "cw::fusion::UnfoldFeature";
pub(super) const REFOLD: &str = "cw::fusion::RefoldFeature";
const HEM_INPUT: &str = "cw::fusion::HemFeatureInput";
const UNFOLD_INPUT: &str = "cw::fusion::UnfoldFeatureInput";
const REFOLD_INPUT: &str = "cw::fusion::RefoldFeatureInput";
const EDGE: &str = "cw::fusion::BRepEdge";
const FACE: &str = "cw::fusion::BRepFace";
const VALUE: &str = "cw::core::ValueInput";
const DEFINITION: &str = "cw::fusion::HemFeatureDefinition";
const POS: &str = "bendPositionType";
fn bad(message: &str) -> cw_design::DesignError {
    cw_design::DesignError::bad_call(message)
}
fn error(message: &str) -> BindingError {
    BindingError::Runtime(message.into())
}
fn wrapped(obj: impl ApiObject) -> ApiValue {
    ApiValue::Object(ObjRef::new(obj))
}
fn shape(d: &Design, key: EntryKey) -> DesignResult<GeometryInput> {
    d.feature_geometry(key)?
        .ok_or_else(|| bad("missing sheet operation"))
}
fn pick(root: ComponentKey, obj: &ObjRef, expected: &str) -> BindingResult<(usize, usize)> {
    let (index, kind, slot) = super::super::simulation_pick(root, obj)?;
    if kind != expected {
        return Err(invalid());
    }
    Ok((index, slot))
}
fn stock(d: &Design, key: EntryKey) -> DesignResult<usize> {
    let body = d.sheet_input_body(key)?;
    d.solid_body_keys()
        .into_iter()
        .find_map(|(i, k)| (k == body).then_some(i))
        .ok_or_else(|| bad("missing sheet body"))
}
fn boundary(d: &Design, key: EntryKey, face: bool, slot: usize) -> DesignResult<ApiValue> {
    let body = d.sheet_input_body(key)?;
    let owner = value(d, T::Body(body));
    let handle = owner
        .as_object()
        .ok_or_else(|| bad("missing sheet owner"))?;
    let bodies = d.solid_bodies();
    let part = bodies
        .get(stock(d, key)?)
        .ok_or_else(|| bad("missing panel"))?;
    let index = if face {
        part.faces().get(slot).map(|f| f.index())
    } else {
        part.edges().get(slot).map(|e| e.index())
    };
    let index = index.ok_or_else(|| bad("missing sheet selection"))?;
    Ok(super::super::brep::boundary::object(handle, face, index))
}
fn tangent(v: &ApiValue) -> BindingResult<bool> {
    match v.as_int() {
        3 => Ok(false),
        4 => Ok(true),
        _ => Err(error("select start edge or tangent to side")),
    }
}
fn input_shape(o: &ObjRef) -> BindingResult<&Draft> {
    downcast(o, HEM_INPUT)
}
struct Draft(ComponentKey, ComponentKey, RefCell<Option<Section>>);
impl ApiObject for Draft {
    fn object_type(&self) -> String {
        HEM_INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.0), |d| d.component_name(self.1)).is_ok()
    }
}
struct Section {
    edge: ObjRef,
    style: HemStyle,
    values: [String; 5],
    flipped: bool,
    tangent: bool,
}
impl Section {
    fn size(&self) -> HemSize<'_> {
        let [length, gap, radius, angle, setback] = &self.values;
        HemSize {
            style: self.style,
            length,
            gap,
            radius,
            angle,
            setback,
            flipped: self.flipped,
            tangent: self.tangent,
        }
    }
}
#[derive(Clone, Copy)]
struct Definition(ComponentKey, EntryKey, HemStyle);
impl ApiObject for Definition {
    fn object_type(&self) -> String {
        definition(self.2).into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        self.read(|_, _| Ok(())).is_ok()
    }
}
impl Definition {
    fn read<R>(
        self,
        f: impl FnOnce(&Design, GeometryInput) -> DesignResult<R>,
    ) -> BindingResult<R> {
        access(Some(self.0), |d| {
            let spec = shape(d, self.1)?;
            if !matches!(spec,GeometryInput::Hem{style,..} if style==self.2) {
                return Err(bad("obsolete hem definition"));
            }
            f(d, spec)
        })
    }
    fn edge(self) -> BindingResult<ApiValue> {
        self.read(|d, s| {
            let GeometryInput::Hem { edge, .. } = s else {
                unreachable!()
            };
            boundary(d, self.1, false, edge)
        })
    }
}
fn live(o: &ObjRef) -> BindingResult<&Definition> {
    downcast(o, DEFINITION)
}
fn parameter(o: &ObjRef, role: &str) -> BindingResult<ApiValue> {
    let def = live(o)?;
    def.read(|d, _| {
        for p in d.entry_parameters(def.1) {
            if d.parameter_role(p)?.as_deref() == Some(role) {
                return Ok(value(d, T::Parameter(p, false)));
            }
        }
        Ok(ApiValue::None)
    })
}
fn create(o: &ObjRef, _: &[ApiValue]) -> BindingResult<ApiValue> {
    on(o, |d, s| {
        let Hems(c) = s else { unreachable!() };
        Ok(wrapped(Draft(
            d.root_component_key(),
            c,
            RefCell::default(),
        )))
    })
}
fn add(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let r = input_shape(a[0].as_object().ok_or_else(invalid)?)?;
    let draft = r.2.borrow();
    let section = draft
        .as_ref()
        .ok_or_else(|| error("define the hem cross section"))?;
    let (i, edge) = pick(r.0, &section.edge, "edge")?;
    on(o, |d, s| {
        let Hems(c) = s else { unreachable!() };
        active(d, c)?;
        if d.root_component_key() != r.0 || c != r.1 || d.solid_body_components().get(i) != Some(&c)
        {
            return Err(bad("foreign hem input"));
        }
        let key = d.add_hem(d.sheet_target(i)?, edge, section.size())?;
        Ok(item(d, Hem(key)))
    })
}
fn change(def: Definition, section: &Section) -> BindingResult<()> {
    let (i, edge) = pick(def.0, &section.edge, "edge")?;
    access(Some(def.0), |d| {
        if stock(d, def.1)? != i {
            return Err(bad("select an edge of the source sheet"));
        }
        d.redefine_hem(def.1, edge, section.size())
    })
}
fn revise(o: &ObjRef, edit: impl FnOnce(&mut Section)) -> BindingResult<()> {
    let def = *live(o)?;
    let edge = def.edge()?.as_object().ok_or_else(invalid)?.clone();
    let mut section = def.read(|d, s| {
        let GeometryInput::Hem {
            flipped, tangent, ..
        } = s
        else {
            unreachable!()
        };
        let mut values: [String; 5] = Default::default();
        for p in d.entry_parameters(def.1) {
            let Some(name) = d.parameter_role(p)? else {
                continue;
            };
            if let Some(index) = ROLES.iter().position(|&key| name == key) {
                values[index] = d.parameter_expression(p)?;
            }
        }
        Ok(Section {
            edge,
            style: def.2,
            values,
            flipped,
            tangent,
        })
    })?;
    edit(&mut section);
    change(def, &section)
}
const ROLES: [&str; 5] = ["Height", "Gap", "BendRadius", "BendAngle", "Setback"];
fn fields(style: HemStyle) -> &'static [usize] {
    match style {
        HemStyle::Flat => &[0],
        HemStyle::Open => &[0, 1],
        HemStyle::Rolled => &[2, 3],
        HemStyle::Rope => &[0, 1, 2],
        HemStyle::Teardrop => &[2, 0, 1],
        HemStyle::Double => &[1, 0, 4],
    }
}
fn configure(o: &ObjRef, args: &[ApiValue], style: HemStyle) -> BindingResult<ApiValue> {
    let (edge, vars) = if let Some(draft) = o.downcast::<Draft>() {
        let edge = args[0].as_object().ok_or_else(invalid)?.clone();
        pick(draft.0, &edge, "edge")?;
        (edge, &args[1..])
    } else {
        let def = on(o, |d, s| {
            let Hem(k) = s else { unreachable!() };
            let GeometryInput::Hem { style, .. } = shape(d, k)? else {
                return Err(bad("expected hem"));
            };
            Ok(Definition(d.root_component_key(), k, style))
        })?;
        (def.edge()?.as_object().ok_or_else(invalid)?.clone(), args)
    };
    let (position, rest) = vars.split_last().ok_or_else(invalid)?;
    let (flipped, dims) = rest.split_last().ok_or_else(invalid)?;
    let mut values: [String; 5] = Default::default();
    for (&i, v) in fields(style).iter().zip(dims) {
        values[i] = paths::expression(v, if i == 3 { "rad" } else { "cm" })?;
    }
    let section = Section {
        style,
        values,
        edge,
        flipped: flipped.as_bool(),
        tangent: tangent(position)?,
    };
    if let Some(draft) = o.downcast::<Draft>() {
        draft.2.replace(Some(section));
    } else {
        let def = on(o, |d, s| {
            let Hem(k) = s else { unreachable!() };
            Ok(Definition(d.root_component_key(), k, style))
        })?;
        change(def, &section)?;
    }
    Ok(ApiValue::Bool(true))
}
fn parameters(style: HemStyle, create: bool) -> Vec<Param> {
    let mut args = vec![];
    if create {
        args.push(Param::new("edge", object(EDGE)));
    }
    for &i in fields(style) {
        args.push(Param::new(
            ["length", "gap", "radius", "angle", "setback"][i],
            object(VALUE),
        ));
    }
    args.extend([
        Param::new("isFlipped", ParamType::Bool),
        Param::new(POS, ParamType::Int),
    ]);
    args
}
macro_rules! section {
    ($fn_name:literal,$style:ident,$new:literal) => {
        method(
            $fn_name,
            parameters(HemStyle::$style, $new),
            "bool",
            |o, a| configure(o, a, HemStyle::$style),
        )
    };
}
fn definition(style: HemStyle) -> &'static str {
    match style {
        HemStyle::Flat => "cw::fusion::FlatHemFeatureDefinition",
        HemStyle::Open => "cw::fusion::OpenHemFeatureDefinition",
        HemStyle::Rolled => "cw::fusion::RolledHemFeatureDefinition",
        HemStyle::Rope => "cw::fusion::RopeHemFeatureDefinition",
        HemStyle::Teardrop => "cw::fusion::TeardropHemFeatureDefinition",
        HemStyle::Double => "cw::fusion::DoubleHemFeatureDefinition",
    }
}
fn base_definition() -> ClassDef {
    class(
        DEFINITION,
        Some(BASE),
        vec![
            prop_rw(
                "hemEdge",
                "cw.fusion.BRepEdge",
                |o| live(o)?.edge(),
                object(EDGE),
                |o, v| {
                    let edge = v.as_object().ok_or_else(invalid)?.clone();
                    revise(o, |s| s.edge = edge)
                },
            ),
            prop_rw(
                "isFlipped",
                "bool",
                |o| {
                    live(o)?.read(|_, spec| {
                        let GeometryInput::Hem { flipped, .. } = spec else {
                            unreachable!()
                        };
                        Ok(ApiValue::Bool(flipped))
                    })
                },
                ParamType::Bool,
                |o, v| revise(o, |s| s.flipped = v.as_bool()),
            ),
            prop_rw(
                POS,
                "int",
                |o| {
                    live(o)?.read(|_, spec| {
                        let GeometryInput::Hem { tangent, .. } = spec else {
                            unreachable!()
                        };
                        Ok(ApiValue::Int(if tangent { 4 } else { 3 }))
                    })
                },
                ParamType::Int,
                |o, v| {
                    let t = tangent(&v)?;
                    revise(o, |s| s.tangent = t)
                },
            ),
        ],
    )
}
fn hem_classes() -> Vec<ClassDef> {
    let mut methods = collection_members("cw.fusion.HemFeature");
    methods.extend([
        method(
            "createHemFeatureInput",
            vec![],
            "cw.fusion.HemFeatureInput",
            create,
        ),
        method(
            "add",
            vec![Param::new("input", object(HEM_INPUT))],
            "cw.fusion.HemFeature",
            add,
        ),
    ]);
    let variants = [
        HemStyle::Flat,
        HemStyle::Open,
        HemStyle::Rolled,
        HemStyle::Teardrop,
        HemStyle::Rope,
        HemStyle::Double,
    ];
    let mut classes = vec![
        class("cw::fusion::HemFeatures", Some(BASE), methods),
        class(
            HEM_INPUT,
            Some(BASE),
            vec![
                section!("setFlatHem", Flat, true),
                section!("setOpenHem", Open, true),
                section!("setRolledHem", Rolled, true),
                section!("setRopeHem", Rope, true),
                section!("setTeardropHem", Teardrop, true),
                section!("setDoubleHem", Double, true),
            ],
        ),
        class(
            HEM,
            Some(BASE),
            vec![
                entry_name(),
                prop("definitionType", "int", |o| {
                    on(o, |d, s| {
                        let Hem(k) = s else { unreachable!() };
                        let Some(GeometryInput::Hem { style, .. }) = d.feature_geometry(k)? else {
                            return Err(bad("missing hem"));
                        };
                        Ok(ApiValue::Int(match style {
                            HemStyle::Flat => 1,
                            HemStyle::Open => 2,
                            HemStyle::Rolled => 3,
                            HemStyle::Teardrop => 4,
                            HemStyle::Rope => 5,
                            HemStyle::Double => 6,
                        }))
                    })
                }),
                prop("definition", "cw.fusion.HemFeatureDefinition", |o| {
                    on(o, |d, s| {
                        let Hem(k) = s else { unreachable!() };
                        let Some(GeometryInput::Hem { style, .. }) = d.feature_geometry(k)? else {
                            return Err(bad("missing hem"));
                        };
                        Ok(wrapped(Definition(d.root_component_key(), k, style)))
                    })
                }),
                outputs(),
                section!("redefineAsFlatHem", Flat, false),
                section!("redefineAsOpenHem", Open, false),
                section!("redefineAsRolledHem", Rolled, false),
                section!("redefineAsRopeHem", Rope, false),
                section!("redefineAsTeardropHem", Teardrop, false),
                section!("redefineAsDoubleHem", Double, false),
            ],
        ),
        base_definition(),
        ClassDef {
            class_type: "cw::fusion::HemFeatureDefinitionTypes",
            base: None,
            kind: ClassKind::Enum(vec![
                ("UndefinedHemFeatureDefinitionType", 0),
                ("FlatHemFeatureDefinitionType", 1),
                ("OpenHemFeatureDefinitionType", 2),
                ("RolledHemFeatureDefinitionType", 3),
                ("TeardropHemFeatureDefinitionType", 4),
                ("RopeHemFeatureDefinitionType", 5),
                ("DoubleHemFeatureDefinitionType", 6),
            ]),
            members: vec![],
        },
    ];
    for style in variants {
        let mut dimensions = Vec::new();
        for index in fields(style) {
            dimensions.push(match index {
                0 => prop("length", "cw.fusion.ModelParameter", |o| {
                    parameter(o, ROLES[0])
                }),
                1 => prop("gap", "cw.fusion.ModelParameter", |o| {
                    parameter(o, ROLES[1])
                }),
                2 => prop("radius", "cw.fusion.ModelParameter", |o| {
                    parameter(o, ROLES[2])
                }),
                3 => prop("angle", "cw.fusion.ModelParameter", |o| {
                    parameter(o, ROLES[3])
                }),
                _ => prop("setback", "cw.fusion.ModelParameter", |o| {
                    parameter(o, ROLES[4])
                }),
            });
        }
        classes.push(class(definition(style), Some(DEFINITION), dimensions));
    }
    classes
}
fn outputs() -> MemberDef {
    prop("bodies", "cw.fusion.BRepBodies", |o| {
        on(o, |d, s| {
            Ok(item(
                d,
                Results(s.entry().ok_or_else(|| bad("missing sheet operation"))?),
            ))
        })
    })
}
pub(super) fn classes() -> Vec<ClassDef> {
    hem_classes()
}
