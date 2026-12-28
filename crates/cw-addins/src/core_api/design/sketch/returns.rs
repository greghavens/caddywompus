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
    let mut all = hem_classes();
    all.extend(unfold_classes());
    all
}

// The root is part of every pick. Re-resolve topology on add because a
// script can roll the marker or change a driving dimension after createInput.
struct BendDraft {
    root: ComponentKey,
    owner: ComponentKey,
    fixed: RefCell<ObjRef>,
    picks: RefCell<Vec<ObjRef>>,
    all: Cell<bool>,
}
impl ApiObject for BendDraft {
    fn object_type(&self) -> String {
        UNFOLD_INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.root), |d| d.component_name(self.owner)).is_ok()
    }
}
fn draft(o: &ObjRef) -> BindingResult<&BendDraft> {
    downcast(o, UNFOLD_INPUT)
}
fn create_unfold(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let fixed = a[0].as_object().ok_or_else(invalid)?.clone();
    let (root, owner) = on(o, |d, s| {
        let Unfolds(c) = s else { unreachable!() };
        Ok((d.root_component_key(), c))
    })?;
    let (i, _) = pick(root, &fixed, "face")?;
    access(Some(root), |d| {
        if d.solid_body_components().get(i) != Some(&owner) {
            return Err(bad("stationary face belongs to a different component"));
        }
        d.sheet_target(i)?;
        Ok(wrapped(BendDraft {
            root,
            owner,
            fixed: RefCell::new(fixed),
            picks: RefCell::default(),
            all: Cell::new(false),
        }))
    })
}
fn faces(v: &ApiValue) -> BindingResult<Vec<ObjRef>> {
    match v {
        ApiValue::List(list) | ApiValue::Vector(VectorValue { items: list, .. }) => list
            .iter()
            .map(|v| v.as_object().cloned().ok_or_else(invalid))
            .collect(),
        ApiValue::None => Ok(Vec::new()),
        _ => Err(invalid()),
    }
}
fn selected(root: ComponentKey, body: usize, refs: &[ObjRef]) -> BindingResult<Vec<usize>> {
    let mut slots = Vec::new();
    for obj in refs {
        let (i, face) = pick(root, obj, "face")?;
        if i != body || slots.contains(&face) {
            return Err(error("select distinct bends on one sheet"));
        }
        slots.push(face);
    }
    Ok(slots)
}
fn limits(
    root: ComponentKey,
    body: usize,
    all: bool,
    refs: &[ObjRef],
) -> BindingResult<Vec<usize>> {
    if all {
        return Ok(vec![]);
    }
    if refs.is_empty() {
        return Err(error("select bends or enable unfolding all bends"));
    }
    selected(root, body, refs)
}
fn add_unfold(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let input = draft(a[0].as_object().ok_or_else(invalid)?)?;
    let (i, anchor) = pick(input.root, &input.fixed.borrow(), "face")?;
    let faces = limits(input.root, i, input.all.get(), &input.picks.borrow())?;
    on(o, |d, s| {
        let Unfolds(c) = s else { unreachable!() };
        active(d, c)?;
        if d.root_component_key() != input.root
            || input.owner != c
            || d.solid_body_components().get(i) != Some(&c)
        {
            return Err(bad("foreign unfold selection"));
        }
        let k = d.add_unfold(d.sheet_target(i)?, anchor, &faces)?;
        Ok(item(d, Unfold(k)))
    })
}

struct Restore(ComponentKey, ComponentKey, Cell<EntryKey>);
impl ApiObject for Restore {
    fn object_type(&self) -> String {
        REFOLD_INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        access(Some(self.0), |d| {
            Ok(d.component_entries(self.1)?.contains(&self.2.get())
                && d.bend_partner(self.2.get())?.is_none())
        })
        .unwrap_or(false)
    }
}
fn restore(o: &ObjRef) -> BindingResult<&Restore> {
    downcast(o, REFOLD_INPUT)
}
fn origin(d: &Design, c: ComponentKey, k: EntryKey) -> DesignResult<()> {
    if !d.component_entries(c)?.contains(&k)
        || !matches!(shape(d, k)?, GeometryInput::Unfold { .. })
        || d.bend_partner(k)?.is_some()
    {
        return Err(bad("select a live unpaired unfold in this component"));
    }
    Ok(())
}
fn source(v: &ApiValue) -> BindingResult<EntryKey> {
    let Unfold(k) = input(v)? else {
        return Err(invalid());
    };
    Ok(k)
}
fn make_refold(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let k = source(&a[0])?;
    on(o, |d, s| {
        let Refolds(c) = s else { unreachable!() };
        origin(d, c, k)?;
        Ok(wrapped(Restore(d.root_component_key(), c, Cell::new(k))))
    })
}
fn add_refold(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let request = restore(a[0].as_object().ok_or_else(invalid)?)?;
    on(o, |d, s| {
        let Refolds(c) = s else { unreachable!() };
        active(d, c)?;
        if d.root_component_key() != request.0 || request.1 != c {
            return Err(bad("foreign refold input"));
        }
        let k = request.2.get();
        origin(d, c, k)?;
        let i = stock(d, k)?;
        if d.sheet_metal_source(i)? != k {
            return Err(bad("the unfold must be the current sheet operation"));
        }
        let end = d.add_refold(d.sheet_target(i)?)?;
        Ok(item(d, Refold(end)))
    })
}
fn fixed(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(request) = o.downcast::<BendDraft>() {
        return Ok(ApiValue::Object(request.fixed.borrow().clone()));
    }
    on(o, |d, s| {
        let Unfold(k) = s else { unreachable!() };
        let GeometryInput::Unfold { stationary, .. } = shape(d, k)? else {
            return Err(bad("expected an unfold"));
        };
        boundary(d, k, true, stationary)
    })
}
fn set_fixed(o: &ObjRef, v: ApiValue) -> BindingResult<()> {
    let face = v.as_object().ok_or_else(invalid)?.clone();
    if let Some(r) = o.downcast::<BendDraft>() {
        let (i, _) = pick(r.root, &face, "face")?;
        selected(r.root, i, &r.picks.borrow())?;
        r.fixed.replace(face);
        return Ok(());
    }
    let root = on(o, |d, _| Ok(d.root_component_key()))?;
    let (body, index) = pick(root, &face, "face")?;
    on(o, |d, s| {
        let Unfold(k) = s else { unreachable!() };
        let GeometryInput::Unfold { bends, .. } = shape(d, k)? else {
            return Err(bad("expected an unfold"));
        };
        if body != stock(d, k)? {
            return Err(bad("foreign stationary face"));
        }
        d.edit_unfold(k, index, &bends)
    })
}
fn all(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(request) = o.downcast::<BendDraft>() {
        return Ok(ApiValue::Bool(request.all.get()));
    }
    on(o, |d, s| {
        let Unfold(k) = s else { unreachable!() };
        let GeometryInput::Unfold { bends, .. } = shape(d, k)? else {
            return Err(bad("expected an unfold"));
        };
        Ok(ApiValue::Bool(bends.is_empty()))
    })
}
fn picks(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(request) = o.downcast::<BendDraft>() {
        return Ok(ApiValue::List(
            request
                .picks
                .borrow()
                .iter()
                .cloned()
                .map(ApiValue::Object)
                .collect(),
        ));
    }
    on(o, |d, s| {
        let Unfold(k) = s else { unreachable!() };
        let GeometryInput::Unfold { bends, .. } = shape(d, k)? else {
            return Err(bad("expected an unfold"));
        };
        Ok(ApiValue::List(
            bends
                .into_iter()
                .map(|i| boundary(d, k, true, i))
                .collect::<DesignResult<_>>()?,
        ))
    })
}
fn set_selection(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let (root, body) = on(o, |d, s| {
        let Unfold(k) = s else { unreachable!() };
        Ok((d.root_component_key(), stock(d, k)?))
    })?;
    let slots = limits(root, body, a[0].as_bool(), &faces(&a[1])?)?;
    on(o, |d, s| {
        let Unfold(k) = s else { unreachable!() };
        let GeometryInput::Unfold { stationary, .. } = shape(d, k)? else {
            return Err(bad("missing unfold"));
        };
        d.edit_unfold(k, stationary, &slots)?;
        Ok(ApiValue::Bool(true))
    })
}
fn partner(o: &ObjRef) -> BindingResult<ApiValue> {
    on(o, |d, s| {
        let Some(k) = d.bend_partner(s.entry().ok_or_else(|| bad("missing bend operation"))?)?
        else {
            return Ok(ApiValue::None);
        };
        Ok(item(
            d,
            if matches!(s, Unfold(_)) {
                Refold(k)
            } else {
                Unfold(k)
            },
        ))
    })
}
fn unfold_classes() -> Vec<ClassDef> {
    let mut open = collection_members("cw.fusion.UnfoldFeature");
    open.extend([
        method(
            "createInput",
            vec![Param::new("stationaryFace", object(FACE))],
            "cw.fusion.UnfoldFeatureInput",
            create_unfold,
        ),
        method(
            "add",
            vec![Param::new("input", object(UNFOLD_INPUT))],
            "cw.fusion.UnfoldFeature",
            add_unfold,
        ),
    ]);
    let mut close = collection_members("cw.fusion.RefoldFeature");
    close.extend([
        method(
            "createInput",
            vec![Param::new("unfold", object(UNFOLD))],
            "cw.fusion.RefoldFeatureInput",
            make_refold,
        ),
        method(
            "add",
            vec![Param::new("input", object(REFOLD_INPUT))],
            "cw.fusion.RefoldFeature",
            add_refold,
        ),
    ]);
    let anchor = || {
        prop_rw(
            "stationaryFace",
            "cw.fusion.BRepFace",
            fixed,
            object(FACE),
            set_fixed,
        )
    };
    vec![
        class("cw::fusion::UnfoldFeatures", Some(BASE), open),
        class("cw::fusion::RefoldFeatures", Some(BASE), close),
        class(
            UNFOLD_INPUT,
            Some(BASE),
            vec![
                anchor(),
                prop_rw(
                    "bendFaces",
                    "cw.fusion.BRepFace[]",
                    picks,
                    ParamType::ObjectList(FACE),
                    |o, v| {
                        let r = draft(o)?;
                        let items = faces(&v)?;
                        let (body, _) = pick(r.root, &r.fixed.borrow(), "face")?;
                        selected(r.root, body, &items)?;
                        r.picks.replace(items);
                        Ok(())
                    },
                ),
                prop_rw("isUnfoldAllBends", "bool", all, ParamType::Bool, |o, v| {
                    draft(o)?.all.set(v.as_bool());
                    Ok(())
                }),
            ],
        ),
        class(
            REFOLD_INPUT,
            Some(BASE),
            vec![prop_rw(
                "unfoldFeature",
                "cw.fusion.UnfoldFeature",
                |o| {
                    let r = restore(o)?;
                    access(Some(r.0), |d| Ok(item(d, Unfold(r.2.get()))))
                },
                object(UNFOLD),
                |o, v| {
                    let r = restore(o)?;
                    let k = source(&v)?;
                    access(Some(r.0), |d| origin(d, r.1, k))?;
                    r.2.set(k);
                    Ok(())
                },
            )],
        ),
        class(
            UNFOLD,
            Some(BASE),
            vec![
                entry_name(),
                outputs(),
                anchor(),
                prop("bendFaces", "cw.fusion.BRepFace[]", picks),
                prop("isUnfoldAllBends", "bool", all),
                prop("refoldFeature", "cw.fusion.RefoldFeature", partner),
                method(
                    "setUnfoldBends",
                    vec![
                        Param::new("isUnfoldAllBends", ParamType::Bool),
                        Param::optional("bendFaces", ParamType::Any, ApiValue::None),
                    ],
                    "bool",
                    set_selection,
                ),
            ],
        ),
        class(
            REFOLD,
            Some(BASE),
            vec![
                entry_name(),
                outputs(),
                prop("unfoldFeature", "cw.fusion.UnfoldFeature", partner),
            ],
        ),
    ]
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{manifest::ReaderSettings, paths::HostPaths};
    use cw_design::geometry::SketchPlane;
    use std::sync::{Arc, Mutex};
    fn handle(v: ApiValue) -> ObjRef {
        v.as_object().expect("sheet handle").clone()
    }
    fn real(v: f64) -> ApiValue {
        wrapped(Input(ValueInput::Real(v)))
    }
    #[test]
    #[allow(clippy::arc_with_non_send_sync)]
    fn returns_and_bends_replay_through_feature_collections() {
        let dir = tempfile::tempdir().unwrap();
        let manager = Rc::new(RefCell::new(ScriptManager::new(
            HostPaths::under(dir.path()),
            ReaderSettings::default(),
            Default::default(),
        )));
        let session = HostSession::new(manager, "1");
        let mut d = Design::new_parametric();
        let c = d.active_component();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [0., 0.], [10., 6.])
            .unwrap();

        let base = d
            .add_base_flange(
                sketch,
                0,
                "2.5 mm",
                "2.5 mm",
                cw_design::sheet_metal::SheetSide::Positive,
            )
            .unwrap();
        let solid = d.solid_bodies();
        let b = &solid[0];
        let index = b
            .edges()
            .into_iter()
            .position(|e| {
                let ends = b.edge(e).unwrap();
                let a = b.vertex(ends.start).unwrap().point;
                let z = b.vertex(ends.end).unwrap().point;
                (a.y - 6.).abs() < 1e-7
                    && (z.y - 6.).abs() < 1e-7
                    && a.z.abs() < 1e-7
                    && z.z.abs() < 1e-7
            })
            .unwrap();
        let stock = handle(value(&d, T::Body(d.solid_body_keys()[&0])));
        let component = handle(value(&d, T::Component(c)));
        let doc = Arc::new(Mutex::new(cw_design::Document::new(d)));
        *session.document.borrow_mut() = Some(doc.clone());
        install_session(session);
        let schema = core_schema();
        let get = |o: &ObjRef, k: &str| schema.get(o, k).unwrap();
        let member = |o: &ObjRef, k: &str| handle(get(o, k));
        let list = member(&member(&component, "features"), "hemFeatures");
        let call = |o: &ObjRef, k: &str, a: &[ApiValue]| schema.call(o, k, a).unwrap();

        let features = member(&component, "features");
        let edge = call(
            &member(&stock, "edges"),
            "item",
            &[ApiValue::Int(i64::try_from(index).unwrap())],
        );
        let draft = call(&list, "createHemFeatureInput", &[]);
        let request = handle(draft.clone());
        assert!(
            schema
                .call(&list, "add", std::slice::from_ref(&draft))
                .is_err()
        );
        let placement = [ApiValue::Bool(false), ApiValue::Int(3)];
        let mut args = vec![edge, real(2.)];
        args.extend(placement.clone());
        assert!(call(&request, "setFlatHem", &args).as_bool());
        let feature = handle(call(&list, "add", &[draft]));
        assert_eq!(get(&feature, "definitionType").as_int(), 1);
        let def = member(&feature, "definition");
        assert!((get(&member(&def, "length"), "value").as_float() - 2.).abs() < 1e-7);
        let k = on(&feature, |_, s| Ok(s.entry().unwrap())).unwrap();
        doc.lock().unwrap().design_mut().roll_to(k, true).unwrap();
        let mut redefine = vec![real(2.), real(0.2)];
        redefine.extend(placement);
        assert!(call(&feature, "redefineAsOpenHem", &redefine).as_bool());
        assert!(!def.object().is_valid());
        let open = member(&feature, "definition");
        assert_eq!(get(&feature, "definitionType").as_int(), 2);
        assert!((get(&member(&open, "gap"), "value").as_float() - 0.2).abs() < 1e-7);
        let count = {
            let mut state = doc.lock().unwrap();
            let d = state.design_mut();
            d.move_to_end().unwrap();
            for _ in 0..4 {
                d.undo().unwrap();
            }
            d.add_edge_flange(base, &[index], "20 mm", "90 deg", false)
                .unwrap();
            d.solid_bodies()[0].faces().len()
        };
        let unfold = member(&features, "unfoldFeatures");
        let refold = member(&features, "refoldFeatures");
        let faces = member(&stock, "faces");
        let mut chosen = None;
        for i in 0..count {
            let face = call(&faces, "item", &[ApiValue::Int(i64::try_from(i).unwrap())]);
            let candidate = call(&unfold, "createInput", &[face]);
            let draft = handle(candidate.clone());
            assert!(!get(&draft, "isUnfoldAllBends").as_bool());
            assert!(
                schema
                    .call(&unfold, "add", std::slice::from_ref(&candidate))
                    .is_err()
            );
            schema
                .set(&draft, "isUnfoldAllBends", ApiValue::Bool(true))
                .unwrap();
            if let Ok(formed) = schema.call(&unfold, "add", &[candidate]) {
                chosen = Some(formed);
                break;
            }
        }
        let first = chosen.expect("stationary face");
        let operation = handle(first.clone());
        assert!(get(&operation, "isUnfoldAllBends").as_bool());
        assert!(matches!(get(&operation, "refoldFeature"), ApiValue::None));
        let pending = call(&refold, "createInput", &[first]);
        let paired = handle(call(&refold, "add", std::slice::from_ref(&pending)));
        assert!(schema.call(&refold, "add", &[pending]).is_err());
        assert!(member(&paired, "unfoldFeature").same(&operation));
        assert!(member(&operation, "refoldFeature").same(&paired));
        doc.lock().unwrap().design_mut().undo().unwrap();
        assert!(matches!(get(&operation, "refoldFeature"), ApiValue::None));
        clear_session();
    }
}
