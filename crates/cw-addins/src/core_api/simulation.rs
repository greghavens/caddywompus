//! The desktop and the script hosts share a document's native study model.
use cw_brep::TemporaryBRepManager;
use cw_design::{Design, Document};
use cw_math::Matrix4;
use cw_simulation::{
    Simulations,
    design::{DesignInstance, DesignSolid},
    persist,
    reference::BrepEntities,
};
use std::collections::BTreeMap;

/// Resolve a design material in the host's active material catalogue.
pub type MaterialLookup = fn(&str) -> Option<cw_simulation::Material>;

/// One in-memory simulation product, loaned with the active design.
#[derive(Default, Debug)]
pub struct Product {
    /// Native model, loaded lazily on first use.
    pub state: Option<Box<Simulations>>,
    /// Last design revision attached to the model.
    pub revision: Option<u64>,
    /// Design slots and the corresponding simulation body entity maps.
    pub tables: Vec<(usize, BrepEntities)>,
    /// Changes pending archival by the document host.
    pub edited: bool,
    /// Plot invalidation when scripts modify the model during a loan.
    pub invalidate_plot: bool,
    /// Study presented by the result viewer, if any.
    pub displayed: Option<u64>,
}
fn fail(err: impl std::fmt::Display) -> String {
    err.to_string()
}
fn placed_solids(
    design: &Design,
    lookup: MaterialLookup,
) -> Result<Vec<(usize, DesignSolid, Option<String>)>, String> {
    let mut instances = BTreeMap::new();
    let root = design.root_component_key();
    instances.insert(root, vec![(Vec::new(), Matrix4::IDENTITY)]);
    for path in design.component_all_occurrences(root).map_err(fail)? {
        let component = design.occurrence_component(&path).map_err(fail)?;
        let matrix = Matrix4::from_array(&design.occurrence_transform2(&path).map_err(fail)?)
            .map_err(fail)?;
        instances
            .entry(component)
            .or_default()
            .push((path.indices().to_vec(), matrix));
    }
    let solids = design.solid_bodies();
    let keys = design.solid_body_keys();
    let sources = design.evaluated_solid_sources();
    let owners = design.solid_body_components();
    // A fallback ordinal alone would transfer a study to the next solid
    // after deletion. Give coincident copies a new group if their count changes.
    let mut counts = BTreeMap::new();
    let mut fallback = BTreeMap::new();
    for (n, shape) in solids.iter().enumerate() {
        if keys.contains_key(&n) || sources.contains_key(&n) {
            continue;
        }
        if let Some(owner) = owners.get(n) {
            let key = (
                owner.index(),
                cw_brep::geometry_revision(shape).map_err(fail)?,
            );
            let count = counts.entry(key).or_insert(0usize);
            fallback.insert(n, (key, *count));
            *count += 1;
        }
    }
    let mut out = vec![];
    for (n, shape) in solids.iter().enumerate() {
        let Some(component) = owners.get(n) else {
            continue;
        };
        let (source, name) = if let Some(&k) = keys.get(&n) {
            (
                format!("{}-{}", k.source(), k.ordinal()),
                design.body_material(k).map_err(fail)?,
            )
        } else if let Some(&(feature, ordinal)) = sources.get(&n) {
            // A sibling can fail to build while this output still owns
            // a material override. Match by creation key, never by slot.
            let key = design
                .component_bodies(*component)
                .map_err(fail)?
                .into_iter()
                .find(|b| (b.source(), b.ordinal()) == (feature, ordinal));
            let material = match key {
                Some(k) => design.body_material(k),
                None => design.component_material(*component),
            }
            .map_err(fail)?;
            (format!("{feature}-{ordinal}"), material)
        } else {
            let (key, copy) = fallback[&n];
            let (owner, digest) = key;
            (
                format!("native-{owner}-{digest:016x}-{}-{copy}", counts[&key]),
                design.component_material(*component).map_err(fail)?,
            )
        };
        let material = lookup(&name);
        for (indices, pose) in instances.get(component).into_iter().flatten() {
            let mut body = shape.clone();
            if *pose != Matrix4::IDENTITY {
                body.set_is_transient(true);
                TemporaryBRepManager::get()
                    .transform(Some(&mut body), Some(*pose))
                    .map_err(fail)?;
            }
            let mut revision = cw_brep::geometry_revision(&body).map_err(fail)?;
            for b in name.bytes() {
                revision = (revision ^ u64::from(b)).wrapping_mul(0x100_0000_01b3);
            }
            out.push((
                n,
                DesignSolid {
                    key: format!("{indices:?}/{source}"),
                    revision,
                    body,
                    material: material.clone(),
                },
                (!keys.contains_key(&n)
                    && fallback.get(&n).is_none_or(|(key, _)| counts[key] == 1))
                .then(|| format!("{indices:?}/solid-{n}")),
            ));
        }
    }
    Ok(out)
}

impl Product {
    /// Rebind entities when design geometry or material assignments change.
    ///
    /// # Errors
    /// Returns any failure reading the saved setup or resolving model geometry.
    pub fn refresh(&mut self, doc: &Document, lookup: MaterialLookup) -> Result<bool, String> {
        let design = doc.design();
        let rev = design.state_revision();
        if self.revision == Some(rev) {
            return Ok(false);
        }
        let shapes = design.solid_bodies();
        let (indices, solids): (Vec<_>, Vec<_>) = placed_solids(design, lookup)?
            .into_iter()
            .map(|(n, solid, legacy_key)| {
                (
                    n,
                    DesignInstance {
                        solid,
                        legacy_key,
                        source: Some(&shapes[n]),
                    },
                )
            })
            .unzip();
        if self.state.is_none() {
            let restored = doc
                .simulation_data()
                .map(persist::load_product)
                .transpose()
                .map_err(fail)?
                .unwrap_or_default();
            self.state = Some(Box::new(restored));
        }
        let sim = self.state.as_mut().expect("loaded");
        let (tables, changed) = sim.attach_instances(solids).map_err(fail)?;
        self.edited |= changed;

        self.tables = indices.into_iter().zip(tables).collect();
        self.revision = Some(rev);
        Ok(true)
    }
}
use super::*;
mod conditions;
mod masses;
mod mesh;
mod settings;
mod units;
mod viewer;
use cw_simulation::{ErrorCode, SimError, SimulationModel, Studies, Study, StudyTypes};

const PRODUCT: &str = "cw::sim::Simulations";
const MODELS: &str = "cw::sim::SimulationModels";
const MODEL: &str = "cw::sim::SimulationModel";
const STUDIES: &str = "cw::sim::Studies";
const STUDY: &str = "cw::sim::Study";
const CASES: &str = "cw::sim::LoadCases";
const CASE: &str = "cw::sim::LoadCase";

type SimResult<T> = Result<T, SimError>;
fn stale() -> SimError {
    SimError::new(
        ErrorCode::UnderlyingObjectDeleted,
        "the study or load case is no longer available",
    )
}
fn invalid() -> BindingError {
    BindingError::Runtime("invalid simulation object".to_owned())
}
fn bad_index() -> BindingError {
    BindingError::Index("index out of range".into())
}
fn wrap_error(e: SimError) -> BindingError {
    BindingError::Runtime(e.runtime_message())
}

/// A study or load case is identified by its native id, independent of its row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Node {
    Root,
    Models,
    UnitsManager,
    Model(u32),
    List(Option<u32>),
    Trial(u64),
    Cases(u64),
    Case(u64, u64),
    Boundary(conditions::Boundary),
    Refinement(u64, Option<usize>),
    Masses(u64),
    Mass(u64, usize, bool),
}
use Node::*;
impl Node {
    fn ty(self) -> &'static str {
        match self {
            Root => PRODUCT,
            Models => MODELS,
            UnitsManager => units::MANAGER,
            Model(_) => MODEL,
            List(_) => STUDIES,
            Trial(_) => STUDY,
            Cases(_) => CASES,
            Case(..) => CASE,
            Boundary(b) => b.ty(),
            Masses(_) => masses::SET,
            Mass(_, _, auto) => masses::kind(auto, false),
            Refinement(_, None) => mesh::SET,
            Refinement(_, Some(_)) => mesh::CONTROL,
        }
    }
    fn study_id(self) -> u64 {
        match self {
            Boundary(b) => b.study,
            Masses(id) | Mass(id, ..) | Refinement(id, _) | Trial(id) | Cases(id) | Case(id, _) => {
                id
            }
            _ => unreachable!(),
        }
    }
    fn studies(self, s: &Simulations) -> SimResult<Studies> {
        match self {
            List(Some(model)) => Ok(find_model(s, model)?.studies()),
            List(None) => Ok(s.studies()),
            _ => unreachable!(),
        }
    }
    fn live(self, s: &Simulations) -> bool {
        match self {
            Boundary(b) => b.live(s),
            Refinement(id, Some(i)) => s.study_by_id(id).is_some_and(|t| mesh::item(t, i).is_ok()),
            Refinement(id, None) => s.study_by_id(id).is_some(),
            Masses(id) => s
                .study_by_id(id)
                .is_some_and(|t| t.point_masses().is_some()),
            Mass(id, i, _) => s
                .study_by_id(id)
                .is_some_and(|t| masses::item(t, i).is_ok()),
            Model(n) | List(Some(n)) => find_model(s, n).is_ok(),
            Trial(id) | Cases(id) => s.study_by_id(id).is_some(),
            Case(id, n) => s.study_by_id(id).is_some_and(|t| case_index(t, n).is_ok()),
            _ => true,
        }
    }
}
fn find_model(s: &Simulations, key: u32) -> SimResult<SimulationModel> {
    let view = s.simulation_models();
    (0..view.count(s))
        .filter_map(|i| view.item(s, i).ok())
        .find(|m| m.model() == key)
        .ok_or_else(stale)
}
fn case_index(t: &Study, n: u64) -> SimResult<usize> {
    t.load_cases()
        .items()
        .iter()
        .filter(|c| c.is_valid())
        .position(|c| c.id() == n)
        .ok_or_else(stale)
}
fn index(s: &Simulations, id: u64) -> SimResult<usize> {
    let view = s.studies();
    (0..view.count(s))
        .find(|&i| view.item(s, i).is_ok_and(|t| t.id() == id))
        .ok_or_else(stale)
}

#[derive(Debug, PartialEq, Eq)]
struct Handle(cw_design::ComponentKey, Node);
impl ApiObject for Handle {
    fn object_type(&self) -> String {
        self.1.ty().into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        other.as_any().downcast_ref::<Self>() == Some(self)
    }
    fn is_valid(&self) -> bool {
        self.access(None, |s, node| Ok(node.live(s)))
            .unwrap_or(false)
    }
}
#[derive(Clone, Copy)]
enum Change {
    Presentation,
    Inputs,
}

impl Handle {
    fn access<R>(
        &self,
        change: Option<Change>,
        work: impl FnOnce(&mut Simulations, Node) -> SimResult<R>,
    ) -> BindingResult<R> {
        self.with_tables(|s, n, _| Ok((work(s, n)?, change)))
    }
    fn read_tables<R>(
        &self,
        work: impl FnOnce(&[(usize, BrepEntities)]) -> SimResult<R>,
    ) -> BindingResult<R> {
        self.with_tables(|_, _, tables| Ok((work(tables)?, None)))
    }
    fn with_tables<R>(
        &self,
        work: impl FnOnce(
            &mut Simulations,
            Node,
            &[(usize, BrepEntities)],
        ) -> SimResult<(R, Option<Change>)>,
    ) -> BindingResult<R> {
        let session = require_session()?;
        let file = session.document.borrow().clone().ok_or_else(invalid)?;
        let guard = file.try_lock().map_err(|_| invalid())?;
        if guard.design().root_component_key() != self.0 {
            return Err(invalid());
        }
        let mut product = session.simulation.try_borrow_mut().map_err(|_| invalid())?;
        if product
            .refresh(&guard, session.simulation_material)
            .map_err(BindingError::Runtime)?
        {
            product.invalidate_plot = true;
            product.displayed = None;
        }
        let Product { state, tables, .. } = &mut *product;
        let sims = state.as_deref_mut().ok_or_else(invalid)?;
        let (output, change) = work(sims, self.1, tables).map_err(wrap_error)?;
        product.edited |= change.is_some();
        if matches!(change, Some(Change::Inputs)) {
            product.invalidate_plot = true;
            product.displayed = None;
        }
        Ok(output)
    }
}
fn handle(o: &ObjRef) -> BindingResult<&Handle> {
    downcast::<Handle>(o, "simulation handle")
}
fn value(root: cw_design::ComponentKey, node: Node) -> ApiValue {
    ApiValue::Object(ObjRef::new(Handle(root, node)))
}
fn read<R>(o: &ObjRef, f: impl FnOnce(&mut Simulations, Node) -> SimResult<R>) -> BindingResult<R> {
    handle(o)?.access(None, f)
}
fn edit<R>(o: &ObjRef, f: impl FnOnce(&mut Simulations, Node) -> SimResult<R>) -> BindingResult<R> {
    handle(o)?.access(Some(Change::Inputs), f)
}
// A rename or visibility edit belongs to the saved document but leaves
// the mesh, results and displayed plot valid.
fn change_study<R>(
    o: &ObjRef,
    kind: Change,
    work: impl FnOnce(&mut Study, &cw_simulation::EntityRegistry, Node) -> SimResult<R>,
) -> BindingResult<R> {
    handle(o)?.access(Some(kind), |s, node| {
        let id = node.study_id();
        match kind {
            Change::Inputs => s.edit_inputs(id, |t, r| work(t, r, node)),
            Change::Presentation => {
                let (t, r) = s.study_context(id).ok_or_else(stale)?;
                work(t, r, node)
            }
        }
    })
}

fn study<R>(o: &ObjRef, f: impl FnOnce(&Study) -> R) -> BindingResult<R> {
    read(o, |s, n| {
        s.study_by_id(n.study_id()).map(f).ok_or_else(stale)
    })
}
fn get(args: &[ApiValue]) -> BindingResult<ApiValue> {
    let doc = args[0].as_object().ok_or_else(invalid)?;
    let root = design::document_key(doc)?;
    let obj = Handle(root, Root);
    obj.access(None, |_, _| Ok(()))?;
    Ok(ApiValue::Object(ObjRef::new(obj)))
}
fn collection(ty: &'static str) -> Vec<MemberDef> {
    vec![
        prop("count", "int", |o| {
            read(o, |s, n| {
                let count = match n {
                    Models => s.simulation_models().count(s),
                    List(_) => n.studies(s)?.count(s),
                    Cases(id) => s.study_by_id(id).ok_or_else(stale)?.load_cases().count(),
                    _ => unreachable!(),
                };
                Ok(ApiValue::Int(i64::try_from(count).unwrap_or(i64::MAX)))
            })
        }),
        method(
            "item",
            vec![Param::new("index", ParamType::Int)],
            ty,
            |o, a| {
                let i = index_of(&a[0]).ok_or_else(bad_index)?;
                let root = handle(o)?.0;
                read(o, |s, n| {
                    let node = match n {
                        Models => Model(s.simulation_models().item(s, i)?.model()),
                        List(_) => Trial(n.studies(s)?.item(s, i)?.id()),
                        Cases(id) => Case(
                            id,
                            s.study_by_id(id)
                                .ok_or_else(stale)?
                                .load_cases()
                                .item(i)?
                                .id(),
                        ),
                        _ => unreachable!(),
                    };
                    Ok(value(root, node))
                })
            },
        ),
        method(
            "itemByName",
            vec![Param::new("name", ParamType::Str)],
            ty,
            |o, a| {
                let root = handle(o)?.0;
                let name = a[0].as_str();
                read(o, |s, n| {
                    let target = match n {
                        Models => {
                            return Ok(ApiValue::object_vector(
                                "SimulationModel",
                                s.simulation_models()
                                    .item_by_name(s, name)?
                                    .into_iter()
                                    .map(|m| ObjRef::new(Handle(root, Model(m.model())))),
                            ));
                        }
                        List(_) => n.studies(s)?.item_by_name(s, name)?.map(|t| Trial(t.id())),
                        Cases(id) => s
                            .study_by_id(id)
                            .ok_or_else(stale)?
                            .load_cases()
                            .item_by_name(name)?
                            .map(|c| Case(id, c.id())),
                        _ => unreachable!(),
                    };
                    Ok(target.map_or(ApiValue::None, |node| value(root, node)))
                })
            },
        ),
    ]
}
fn models() -> ClassDef {
    let mut members = collection("cw.sim.SimulationModel");
    members.push(method(
        "itemById",
        vec![Param::new("id", ParamType::Int)],
        "cw.sim.SimulationModel",
        |o, a| {
            let root = handle(o)?.0;
            let id = u32::try_from(a[0].as_int()).map_err(|_| bad_index())?;
            read(o, |s, _| {
                Ok(s.simulation_models()
                    .item_by_id(s, id)?
                    .map_or(ApiValue::None, |v| value(root, Model(v.model()))))
            })
        },
    ));
    class(MODELS, Some(BASE), members)
}
fn model_class() -> ClassDef {
    class(
        MODEL,
        Some(BASE),
        vec![
            prop_rw(
                "name",
                "str",
                |o| {
                    read(o, |s, n| {
                        let Model(id) = n else { unreachable!() };
                        Ok(ApiValue::Str(find_model(s, id)?.name()))
                    })
                },
                ParamType::Str,
                |o, v| {
                    edit(o, |s, n| {
                        let Model(id) = n else { unreachable!() };
                        find_model(s, id)?.set_name(v.as_str()).map(|_| ())
                    })
                },
            ),
            prop("studies", "cw.sim.Studies", |o| {
                let Handle(root, Model(id)) = *handle(o)? else {
                    unreachable!()
                };
                Ok(value(root, List(Some(id))))
            }),
            prop("isActive", "bool", |o| {
                read(o, |s, n| {
                    let Model(id) = n else { unreachable!() };
                    Ok(ApiValue::Bool(find_model(s, id)?.is_active(s)))
                })
            }),
            method("activate", vec![], "bool", |o, _| {
                edit(o, |s, n| {
                    let Model(id) = n else { unreachable!() };
                    Ok(ApiValue::Bool(find_model(s, id)?.activate(s)))
                })
            }),
        ],
    )
}
fn studies() -> ClassDef {
    let mut members = collection("cw.sim.Study");
    members.push(method(
        "add",
        vec![
            Param::new("type", ParamType::Int),
            Param::optional("name", ParamType::Str, ApiValue::Str(String::new())),
        ],
        "cw.sim.Study",
        |o, a| {
            let root = handle(o)?.0;
            let kind = StudyTypes::from_api(to_i32(&a[0])).ok_or_else(invalid)?;
            edit(o, |s, n| {
                let id = n.studies(s)?.add(kind, a[1].as_str(), s)?.id();
                Ok(value(root, Trial(id)))
            })
        },
    ));
    class(STUDIES, Some(BASE), members)
}
const SOLVE: &str = "cw::sim::SolveFuture";
const MESH: &str = "cw::sim::MeshFuture";

struct Task(&'static str, RefCell<cw_simulation::StudyFuture>);
impl ApiObject for Task {
    fn object_type(&self) -> String {
        self.0.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
fn task(o: &ObjRef) -> BindingResult<&RefCell<cw_simulation::StudyFuture>> {
    Ok(&downcast::<Task>(o, "study future")?.1)
}
fn task_class(kind: &'static str) -> ClassDef {
    class(
        kind,
        Some(BASE),
        vec![
            prop("isComplete", "bool", |o| {
                Ok(ApiValue::Bool(task(o)?.borrow().is_complete()))
            }),
            prop("isSucceeded", "bool", |o| {
                Ok(ApiValue::Bool(task(o)?.borrow().is_succeeded()))
            }),
            prop("progressPercentage", "int", |o| {
                Ok(int_value(task(o)?.borrow().progress_percentage()))
            }),
            prop("errors", "str", |o| {
                Ok(ApiValue::Str(task(o)?.borrow().errors().into()))
            }),
            prop("warnings", "str", |o| {
                Ok(ApiValue::Str(task(o)?.borrow().warnings().into()))
            }),
            prop("hasErrors", "bool", |o| {
                Ok(ApiValue::Bool(task(o)?.borrow().has_errors()))
            }),
            prop("hasWarnings", "bool", |o| {
                Ok(ApiValue::Bool(task(o)?.borrow().has_warnings()))
            }),
            method("cancel", vec![], "bool", |o, _| {
                Ok(ApiValue::Bool(task(o)?.borrow_mut().cancel()))
            }),
        ],
    )
}
fn run(o: &ObjRef, mode: &'static str) -> BindingResult<ApiValue> {
    edit(o, |s, n| {
        let pos = index(s, n.study_id())?;
        let mut view = s.studies();
        let task = if mode == MESH {
            view.generate_mesh(s, pos)?
        } else {
            Some(view.solve_locally(s, pos)?)
        };
        Ok(task.map_or(ApiValue::None, |f| {
            ApiValue::Object(ObjRef::new(Task(mode, RefCell::new(f))))
        }))
    })
}
fn study_class() -> ClassDef {
    let mut members = vec![
        prop("type", "int", |o| {
            study(o, |t| int_value(t.study_type().api_value()))
        }),
        prop_rw(
            "name",
            "str",
            |o| study(o, |t| ApiValue::Str(t.name())),
            ParamType::Str,
            |o, v| {
                handle(o)?.access(Some(Change::Presentation), |s, n| {
                    let i = index(s, n.study_id())?;
                    s.studies().rename(s, i, v.as_str()).map(|_| ())
                })
            },
        ),
        prop("isActive", "bool", |o| {
            study(o, |t| ApiValue::Bool(t.is_active()))
        }),
        prop("meshState", "int", |o| {
            study(o, |t| int_value(t.mesh_state().api_value()))
        }),
        prop("resultState", "int", |o| {
            study(o, |t| int_value(t.result_state().api_value()))
        }),
        method("solve", vec![], "cw.sim.SolveFuture", |o, _| run(o, SOLVE)),
        method("generateMesh", vec![], "cw.sim.MeshFuture", |o, _| {
            run(o, MESH)
        }),
        prop("precheckState", "int", |o| {
            read(o, |s, n| {
                let (t, reg) = s.study_context(n.study_id()).ok_or_else(stale)?;
                Ok(int_value(t.evaluate_precheck_state(reg).api_value()))
            })
        }),
        prop("loadCases", "cw.sim.LoadCases", |o| {
            let h = handle(o)?;
            Ok(value(h.0, Cases(h.1.study_id())))
        }),
        method("activate", vec![], "bool", |o, _| {
            edit(o, |s, n| {
                let i = index(s, n.study_id())?;
                s.studies().activate(s, i).map(ApiValue::Bool)
            })
        }),
        method("clone", vec![], "cw.sim.Study", |o, _| {
            let root = handle(o)?.0;
            edit(o, |s, n| {
                let i = index(s, n.study_id())?;
                let new = Studies::clone(&mut s.studies(), s, i)?;
                Ok(value(root, Trial(new.id())))
            })
        }),
        method("deleteMe", vec![], "bool", |o, _| {
            edit(o, |s, n| {
                let i = index(s, n.study_id())?;
                s.studies().delete_me(s, i).map(ApiValue::Bool)
            })
        }),
    ];
    members.push(mesh::controls());
    members.push(masses::property());
    members.extend(settings::study_members());
    members.extend(viewer::members());
    class(STUDY, Some(BASE), members)
}
fn cases() -> ClassDef {
    let mut members = collection("cw.sim.LoadCase");
    members.push(method(
        "add",
        vec![Param::new("name", ParamType::Str)],
        "cw.sim.LoadCase",
        |o, a| {
            let root = handle(o)?.0;
            change_study(o, Change::Inputs, |t, registry, n| {
                let id = n.study_id();
                let new = t.load_cases_mut().add(a[0].as_str(), registry)?;
                Ok(value(root, Case(id, new.id())))
            })
        },
    ));
    class(CASES, Some(BASE), members)
}
fn case(
    o: &ObjRef,
    f: impl FnOnce(&cw_simulation::LoadCase) -> ApiValue,
) -> BindingResult<ApiValue> {
    read(o, |s, n| {
        let Case(id, n) = n else { unreachable!() };
        let cases = s.study_by_id(id).ok_or_else(stale)?.load_cases();
        Ok(f(cases.item(case_index(
            s.study_by_id(id).ok_or_else(stale)?,
            n,
        )?)?))
    })
}
fn change_case<R>(
    o: &ObjRef,
    kind: Change,
    work: impl FnOnce(
        &mut cw_simulation::LoadCases,
        usize,
        usize,
        &cw_simulation::EntityRegistry,
    ) -> SimResult<R>,
) -> BindingResult<R> {
    change_study(o, kind, |t, reg, node| {
        let Case(_, n) = node else { unreachable!() };
        let i = case_index(t, n)?;
        let raw = t
            .load_cases()
            .items()
            .iter()
            .position(|c| c.id() == n)
            .ok_or_else(stale)?;
        work(t.load_cases_mut(), i, raw, reg)
    })
}
fn case_class() -> ClassDef {
    let mut members = conditions::properties();
    members.push(prop("healthStatus", "int", |o| {
        read(o, |s, n| {
            let Case(id, k) = n else { unreachable!() };
            let (t, r) = s.study_context(id).ok_or_else(stale)?;
            let c = t.load_cases().item(case_index(t, k)?)?;
            c.health_status(r).map(|h| int_value(h.api_value()))
        })
    }));
    members.extend([
        prop_rw(
            "name",
            "str",
            |o| case(o, |c| ApiValue::Str(c.name().to_owned())),
            ParamType::Str,
            |o, v| {
                change_case(o, Change::Presentation, |c, _, i, _| {
                    c.items_mut()[i].set_name(v.as_str()).map(|_| ())
                })
            },
        ),
        prop_rw(
            "isSuppressed",
            "bool",
            |o| case(o, |c| ApiValue::Bool(c.is_suppressed())),
            ParamType::Bool,
            |o, v| {
                if case(o, |c| ApiValue::Bool(c.is_suppressed()))? == v {
                    return Ok(());
                }
                change_case(o, Change::Inputs, |c, i, _, _| {
                    c.set_suppressed(i, v.as_bool()).map(|_| ())
                })
            },
        ),
        prop_rw(
            "isVisible",
            "bool",
            |o| case(o, |c| ApiValue::Bool(c.is_visible())),
            ParamType::Bool,
            |o, v| {
                change_case(o, Change::Presentation, |c, _, i, _| {
                    c.items_mut()[i].set_visible(v.as_bool()).map(|_| ())
                })
            },
        ),
        prop("isActive", "bool", |o| {
            read(o, |s, n| {
                let Case(id, k) = n else { unreachable!() };
                let c = s.study_by_id(id).ok_or_else(stale)?.load_cases();
                Ok(ApiValue::Bool(c.active_state().active_id() == k))
            })
        }),
        method("activate", vec![], "bool", |o, _| {
            change_case(o, Change::Presentation, |c, _, i, _| {
                let mut active = *c.active_state();
                let ok = c.items_mut()[i].activate(&mut active)?;
                *c.active_state_mut() = active;
                Ok(ApiValue::Bool(ok))
            })
        }),
        method("clone", vec![], "cw.sim.LoadCase", |o, _| {
            let h = handle(o)?;
            change_case(o, Change::Inputs, |c, i, _, _| {
                Ok(value(
                    h.0,
                    Case(h.1.study_id(), cw_simulation::LoadCases::clone(c, i)?.id()),
                ))
            })
        }),
        method("deleteMe", vec![], "bool", |o, _| {
            change_case(o, Change::Inputs, |c, i, _, r| {
                c.delete_me(i, r).map(ApiValue::Bool)
            })
        }),
    ]);
    class(CASE, Some(BASE), members)
}

pub(super) fn classes() -> Vec<ClassDef> {
    let mut all = settings::classes();
    all.extend(conditions::classes());
    all.extend(mesh::classes());
    all.extend(masses::classes());
    all.extend(units::classes());
    let mut product = units::product();
    product.extend([
        static_fn(
            "get",
            vec![Param::new("document", object("cw::core::Document"))],
            "cw.sim.Simulations",
            get,
        ),
        prop("simulationModels", "cw.sim.SimulationModels", |o| {
            Ok(value(handle(o)?.0, Models))
        }),
        prop("studies", "cw.sim.Studies", |o| {
            Ok(value(handle(o)?.0, List(None)))
        }),
    ]);
    all.extend([
        class(PRODUCT, Some(BASE), product),
        models(),
        viewer::cost_class(),
        task_class(SOLVE),
        task_class(MESH),
        model_class(),
        studies(),
        study_class(),
        cases(),
        case_class(),
    ]);
    all
}
