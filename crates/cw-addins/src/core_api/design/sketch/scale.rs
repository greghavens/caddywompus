use super::*;

pub(super) const SCALE_LIST: &str = "cw::fusion::ScaleFeatures";
pub(super) const SCALE: &str = "cw::fusion::ScaleFeature";
const INPUT: &str = "cw::fusion::ScaleFeatureInput";
const VALUE: &str = "cw::core::ValueInput";

struct InputState {
    owner: ComponentKey,
    entities: RefCell<ObjRef>,
    centre: RefCell<Item>,
    factors: RefCell<Vec<ValueInput>>,
}
impl ApiObject for InputState {
    fn object_type(&self) -> String {
        INPUT.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn is_valid(&self) -> bool {
        let Ok(keys) = motion::selected(&self.entities.borrow()) else {
            return false;
        };
        access(None, |d| {
            combine::resolve(d, self.owner, &keys)?;
            Ok(self.centre.borrow().live(d))
        })
        .unwrap_or(false)
    }
}
fn request(o: &ObjRef) -> BindingResult<&InputState> {
    downcast(o, INPUT)
}
fn pivot(d: &Design, c: ComponentKey, p: Item) -> DesignResult<(EntryKey, usize)> {
    let Point(k, id) = p else {
        return Err(cw_design::DesignError::bad_call("select a sketch point"));
    };
    if !d.component_entries(c)?.contains(&k) {
        return Err(cw_design::DesignError::bad_call("foreign scale point"));
    }
    d.sketch_point(k, id)?;
    Ok((k, id))
}

fn create(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let entities = a[0].as_object().ok_or_else(invalid)?;
    let keys = motion::selected(entities)?;
    let centre = input(&a[1])?;
    let factor = paths::scalar(&a[2])?;
    on(o, |d, s| {
        let Scales(c) = s else { unreachable!() };
        combine::resolve(d, c, &keys)?;
        pivot(d, c, centre)?;
        Ok(ApiValue::Object(ObjRef::new(InputState {
            owner: c,
            entities: RefCell::new(entities.clone()),
            centre: RefCell::new(centre),
            factors: RefCell::new(vec![factor]),
        })))
    })
}

fn submit(o: &ObjRef, a: &[ApiValue]) -> BindingResult<ApiValue> {
    let r = request(a[0].as_object().ok_or_else(invalid)?)?;
    let keys = motion::selected(&r.entities.borrow())?;
    let factors: Vec<_> = r
        .factors
        .borrow()
        .iter()
        .map(|v| paths::text_value(v, ""))
        .collect();
    on(o, |d, s| {
        let Scales(c) = s else { unreachable!() };
        active(d, c)?;
        if r.owner != c {
            return Err(cw_design::DesignError::bad_call("foreign scale request"));
        }
        let ids = combine::resolve(d, c, &keys)?;
        let (k, id) = pivot(d, c, *r.centre.borrow())?;
        let refs: Vec<_> = factors.iter().map(String::as_str).collect();
        let feature = d.scale_about_sketch_point(&ids, k, id, &refs)?;
        Ok(item(d, Scale(feature)))
    })
}
fn entities(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<InputState>() {
        return Ok(ApiValue::Object(r.entities.borrow().clone()));
    }
    motion::inputs(o)
}
fn centre(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<InputState>() {
        return access(None, |d| {
            pivot(d, r.owner, *r.centre.borrow())?;
            Ok(item(d, *r.centre.borrow()))
        });
    }
    on(o, |d, s| {
        let Scale(k) = s else { unreachable!() };
        Ok(d.scale_centre_point(k)?
            .map_or(ApiValue::None, |(sketch, id)| item(d, Point(sketch, id))))
    })
}
fn uniform(o: &ObjRef) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<InputState>() {
        return Ok(ApiValue::Bool(r.factors.borrow().len() == 1));
    }
    on(o, |d, s| {
        let Scale(k) = s else { unreachable!() };
        Ok(ApiValue::Bool(d.entry_parameters(k).len() == 1))
    })
}
fn factor(o: &ObjRef, role: &str) -> BindingResult<ApiValue> {
    if let Some(r) = o.downcast::<InputState>() {
        let values = r.factors.borrow();
        let index = match (values.len(), role) {
            (1, "ScaleFactor") | (3, "ScaleX") => 0,
            (3, "ScaleY") => 1,
            (3, "ScaleZ") => 2,
            _ => return Ok(ApiValue::None),
        };
        return Ok(ApiValue::Object(ObjRef::new(Input(values[index].clone()))));
    }
    on(o, |d, s| {
        let Scale(k) = s else { unreachable!() };
        for param in d.entry_parameters(k) {
            if d.parameter_role(param)?.as_deref() == Some(role) {
                return Ok(value(d, T::Parameter(param, false)));
            }
        }
        Ok(ApiValue::None)
    })
}
pub(super) fn classes() -> Vec<ClassDef> {
    let mut list = collection_members("cw.fusion.ScaleFeature");
    list.extend([
        method(
            "createInput",
            vec![
                Param::new("inputEntities", object(OBJECT_COLLECTION)),
                Param::new("point", object(BASE)),
                Param::new("scaleFactor", object(VALUE)),
            ],
            "cw.fusion.ScaleFeatureInput",
            create,
        ),
        method(
            "add",
            vec![Param::new("input", object(INPUT))],
            "cw.fusion.ScaleFeature",
            submit,
        ),
    ]);
    let mut props = vec![
        prop_rw(
            "inputEntities",
            "cw.core.ObjectCollection",
            entities,
            object(OBJECT_COLLECTION),
            |o, v| {
                let r = request(o)?;
                let next = v.as_object().ok_or_else(invalid)?;
                let keys = motion::selected(next)?;
                access(None, |d| combine::resolve(d, r.owner, &keys))?;
                r.entities.replace(next.clone());
                Ok(())
            },
        ),
        prop_rw("point", "cw.core.Base", centre, object(BASE), |o, v| {
            let r = request(o)?;
            let p = input(&v)?;
            access(None, |d| pivot(d, r.owner, p))?;
            r.centre.replace(p);
            Ok(())
        }),
        prop_rw(
            "scaleFactor",
            "cw.core.ValueInput",
            |o| factor(o, "ScaleFactor"),
            object(VALUE),
            |o, v| {
                request(o)?.factors.replace(vec![paths::scalar(&v)?]);
                Ok(())
            },
        ),
        prop("isUniform", "bool", uniform),
        method(
            "setToNonUniform",
            ["xScale", "yScale", "zScale"]
                .map(|name| Param::new(name, object(VALUE)))
                .to_vec(),
            "bool",
            |o, a| {
                let factors = a
                    .iter()
                    .map(paths::scalar)
                    .collect::<BindingResult<Vec<_>>>()?;
                request(o)?.factors.replace(factors);
                Ok(ApiValue::Bool(true))
            },
        ),
    ];
    let mut feature = vec![
        entry_name(),
        prop("inputEntities", "cw.core.ObjectCollection", entities),
        prop("point", "cw.core.Base", centre),
        prop("isUniform", "bool", uniform),
        prop("scaleFactor", "cw.fusion.ModelParameter", |o| {
            factor(o, "ScaleFactor")
        }),
        prop("bodies", "cw.fusion.BRepBodies", |o| {
            on(o, |d, s| {
                let Scale(k) = s else { unreachable!() };
                Ok(item(d, Results(k)))
            })
        }),
    ];
    for (members, ty) in [
        (&mut props, "cw.core.ValueInput"),
        (&mut feature, "cw.fusion.ModelParameter"),
    ] {
        members.extend([
            prop("xScale", ty, |o| factor(o, "ScaleX")),
            prop("yScale", ty, |o| factor(o, "ScaleY")),
            prop("zScale", ty, |o| factor(o, "ScaleZ")),
        ]);
    }
    vec![
        class(SCALE_LIST, Some(BASE), list),
        class(INPUT, Some(BASE), props),
        class(SCALE, Some(BASE), feature),
    ]
}
