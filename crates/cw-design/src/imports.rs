//! Component structures read from an exchange file, placed into a design.
//!
//! A translator hands over an [`ImportedModel`]: components with their bodies and the
//! occurrences they hold, the first component standing for the component that receives
//! the import. A direct design takes the bodies as they are; a parametric one holds each
//! body in a base feature of its component. A component placed several times is created
//! once, and every other placement is an instance of it.
//!
//! The whole import is one undo step.

use cw_brep::BRepBody;
use cw_features::FeatureClass;

use crate::assets::{AppearanceOwner, AssetOp};
use crate::components::{NewComponentKind, next_cycle_color};
use crate::design::{Design, NewDesignOptions};
use crate::document::random_guid;
use crate::error::{DesignError, DesignResult, api};
use crate::geometry::{DerivedSolids, FeatureGeometry, SolidLayer};
use crate::journal::{BulbTarget, ComponentTree, CopiedEntry, Op, PasteMode};
use crate::types::{DesignType, IDENTITY, OccurrenceKey, Transform};

/// One imported body.
#[derive(Clone, Debug)]
pub struct ImportedBody {
    /// Its name; an empty one leaves the body its default name.
    pub name: String,
    /// The shape in its component's space (cm).
    pub shape: BRepBody,
    /// The body's own appearance, by name.
    pub appearance: Option<String>,
    /// Whether it is shown.
    pub visible: bool,
}

/// One placement of an imported component.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImportedOccurrence {
    /// The component placed, by its index in the model.
    pub component: usize,
    /// The placement in the holding component.
    pub transform: Transform,
    /// Whether it is shown.
    pub visible: bool,
}

/// One imported component.
#[derive(Clone, Debug, Default)]
pub struct ImportedComponent {
    /// Its name; an empty one takes a default name. The first component's is not used.
    pub name: String,
    /// The bodies it owns.
    pub bodies: Vec<ImportedBody>,
    /// The occurrences it holds.
    pub occurrences: Vec<ImportedOccurrence>,
}

/// A component structure to place into a design; the first component's contents go into
/// the receiving component itself.
#[derive(Clone, Debug, Default)]
pub struct ImportedModel {
    /// The components, the receiving one first.
    pub components: Vec<ImportedComponent>,
}

/// What an import made.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ImportOutcome {
    /// The occurrences placed in the receiving component.
    pub occurrences: Vec<OccurrenceKey>,
    /// The number of bodies created.
    pub bodies: usize,
    /// The names of bodies that could not be stored, left out of the design.
    pub failed: Vec<String>,
}

/// The operations of an import, with the indices each one will allocate.
struct Plan<'a> {
    model: &'a ImportedModel,
    parametric: bool,
    ground_first: bool,
    /// The next index the design hands out.
    next: u64,
    /// The design component made for each model component.
    made: Vec<Option<u64>>,
    /// Model components on the path being placed.
    open: Vec<usize>,
    ops: Vec<Op>,
    bulbs: Vec<(BulbTarget, bool)>,
    sources: Vec<u64>,
    top: Vec<u64>,
    failed: Vec<String>,
}

impl Plan<'_> {
    fn take(&mut self) -> u64 {
        let index = self.next;
        self.next += 1;
        index
    }

    /// Fills `component`, reached by `path` from the root, with the contents of the model
    /// component `source`.
    fn fill(&mut self, source: usize, component: u64, path: &[u64]) -> DesignResult<()> {
        self.bodies(source, component, path);
        self.open.push(source);
        for (k, o) in self.model.components[source].occurrences.iter().enumerate() {
            let child = self
                .model
                .components
                .get(o.component)
                .filter(|_| o.component != 0)
                .ok_or_else(|| DesignError::bad_call("the import places a missing component"))?;
            if self.open.contains(&o.component) {
                return Err(DesignError::bad_call("an imported component holds itself"));
            }
            let first = self.made[o.component].is_none();
            let made = match self.made[o.component] {
                Some(made) => {
                    self.ops.push(Op::AddInstance {
                        parent: component,
                        component: made,
                        transform: o.transform,
                    });
                    made
                }
                None => {
                    self.ops.push(Op::AddOccurrence {
                        name: (!child.name.is_empty()).then(|| child.name.clone()),
                        transform: o.transform,
                        parent: component,
                        id: Some(random_guid()),
                        kind: NewComponentKind::Local,
                        color: Some(next_cycle_color()),
                        ground_to_parent: self.ground_first && self.open.len() == 1 && k == 0,
                    });
                    self.take()
                }
            };
            let occurrence = self.take();
            if self.parametric {
                // The timeline entry of the placement.
                self.take();
            }
            if !o.visible {
                self.bulbs.push((BulbTarget::Occurrence(occurrence), false));
            }
            if self.open.len() == 1 {
                self.top.push(occurrence);
            }
            if first {
                self.made[o.component] = Some(made);
                let mut below = path.to_vec();
                below.push(occurrence);
                self.fill(o.component, made, &below)?;
            }
        }
        self.open.pop();
        Ok(())
    }

    fn bodies(&mut self, source: usize, component: u64, path: &[u64]) {
        let mut stored = Vec::new();
        for b in &self.model.components[source].bodies {
            match cw_brep::bodies_to_bytes(std::slice::from_ref(&b.shape)) {
                Ok(bytes) => stored.push((b, bytes)),
                Err(_) => self.failed.push(b.name.clone()),
            }
        }
        if stored.is_empty() {
            return;
        }
        let first = self.sources.len();
        if self.parametric {
            self.ops.push(Op::Activate(path.to_vec()));
            for (_, bytes) in &mut stored {
                self.ops.extend([
                    Op::AddFeature {
                        class: FeatureClass::BaseFeature.index(),
                        roles: Vec::new(),
                        expressions: Vec::new(),
                    },
                    Op::AttachGeometry(FeatureGeometry::ImportedBody(std::mem::take(bytes))),
                ]);
                let entry = self.take();
                self.sources.push(entry);
            }
        } else {
            let mut layer = SolidLayer::default();
            let mut entries = Vec::with_capacity(stored.len() + 1);
            for (i, (b, bytes)) in stored.iter_mut().enumerate() {
                let bounds = b.shape.bounding_box();
                entries.push(CopiedEntry::Body(Some([
                    bounds.min.x,
                    bounds.min.y,
                    bounds.min.z,
                    bounds.max.x,
                    bounds.max.y,
                    bounds.max.z,
                ])));
                layer.features.push((
                    i as u64,
                    FeatureGeometry::ImportedBody(std::mem::take(bytes)),
                    Vec::new(),
                ));
                let source = self.take();
                self.sources.push(source);
            }
            entries.push(CopiedEntry::Solids(DerivedSolids {
                layers: vec![layer],
            }));
            self.ops.push(Op::PasteTree {
                parent: component,
                transform: IDENTITY,
                tree: ComponentTree {
                    name: None,
                    id: String::new(),
                    color: None,
                    part_number: None,
                    description: String::new(),
                    opacity: 1.0,
                    entries,
                    children: Vec::new(),
                },
                mode: PasteMode::IntoParent,
            });
        }
        for (n, (b, _)) in stored.iter().enumerate() {
            let source = self.sources[first + n];
            if !b.name.is_empty() {
                self.ops
                    .push(Op::Asset(AssetOp::BodyName(source, 0, b.name.clone())));
            }
            if let Some(a) = &b.appearance {
                self.ops.push(Op::Asset(AssetOp::Appearance(
                    AppearanceOwner::Body(source, 0),
                    Some(a.clone()),
                )));
            }
            if !b.visible {
                self.bulbs.push((BulbTarget::Body(source, 0), false));
            }
        }
    }
}

impl Design {
    /// A new design holding an imported model, without history. Opening a file is not an
    /// undo step.
    ///
    /// # Errors
    /// Code 3 for a model whose occurrences do not form a component structure.
    pub fn from_import(
        options: NewDesignOptions,
        model: &ImportedModel,
    ) -> DesignResult<(Self, ImportOutcome)> {
        api(|| {
            let mut design = Self::new(NewDesignOptions {
                design_type: DesignType::Direct,
                ..options
            });
            let outcome = design.place_import(model, false)?;
            Ok((design, outcome))
        })
    }

    /// Places an imported model into the active component, as one undo step.
    ///
    /// # Errors
    /// Code 3 for a model whose occurrences do not form a component structure.
    pub fn insert_import(&mut self, model: &ImportedModel) -> DesignResult<ImportOutcome> {
        api(|| self.place_import(model, true))
    }

    fn place_import(
        &mut self,
        model: &ImportedModel,
        undoable: bool,
    ) -> DesignResult<ImportOutcome> {
        if model.components.is_empty() {
            return Err(DesignError::bad_call("the import holds no component"));
        }
        let target = self.state.active_component();
        let active = self.state.active.clone();
        let mut plan = Plan {
            model,
            parametric: self.state.parametric(),
            ground_first: self.new_ground_to_parent(target, &NewComponentKind::Local),
            next: self.state.next_index,
            made: vec![None; model.components.len()],
            open: Vec::new(),
            ops: Vec::new(),
            bulbs: Vec::new(),
            sources: Vec::new(),
            top: Vec::new(),
            failed: Vec::new(),
        };
        plan.fill(0, target, &active)?;
        let Plan {
            next,
            mut ops,
            bulbs,
            sources,
            top,
            failed,
            parametric,
            ..
        } = plan;
        if ops.is_empty() {
            return Ok(ImportOutcome {
                failed,
                ..ImportOutcome::default()
            });
        }
        if !bulbs.is_empty() {
            ops.push(Op::SetLightBulbs(bulbs));
        }
        if parametric {
            ops.push(Op::Activate(active));
        }
        self.begin_transaction("import");
        let placed = self.commit("import", undoable, ops).and_then(|()| {
            let bodies = self.state.bodies();
            let known = |s: &u64| bodies.iter().any(|b| b.source == *s);
            if self.state.next_index == next && sources.iter().all(known) {
                Ok(())
            } else {
                Err(DesignError::internal(
                    "the import was not placed as planned",
                ))
            }
        });
        if let Err(e) = placed {
            self.abort_transaction()?;
            return Err(e);
        }
        self.commit_transaction();
        Ok(ImportOutcome {
            occurrences: top.into_iter().map(|o| self.native_key(o)).collect(),
            bodies: sources.len(),
            failed,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::Entity;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Point3, Vector3};

    fn block(name: &str, size: f64) -> ImportedBody {
        let bounds = OrientedBoundingBox3D::create(
            Point3::new(0., 0., 0.),
            Vector3::X,
            Vector3::Y,
            size,
            size,
            size,
        )
        .unwrap();
        ImportedBody {
            name: name.into(),
            shape: TemporaryBRepManager::get().create_box(&bounds).unwrap(),
            appearance: None,
            visible: true,
        }
    }

    fn at(component: usize, x: f64) -> ImportedOccurrence {
        let mut transform = IDENTITY;
        transform[3] = x;
        ImportedOccurrence {
            component,
            transform,
            visible: true,
        }
    }

    /// A root block, a bracket placed twice, and in the bracket a hidden pin.
    fn model() -> ImportedModel {
        let mut pin = block("pin", 1.);
        pin.appearance = Some("#ff0000ff".into());
        pin.visible = false;
        ImportedModel {
            components: vec![
                ImportedComponent {
                    name: "ignored".into(),
                    bodies: vec![block("base", 3.)],
                    occurrences: vec![at(1, 10.), at(1, 20.)],
                },
                ImportedComponent {
                    name: "bracket".into(),
                    bodies: vec![block("plate", 2.), block("", 1.)],
                    occurrences: vec![ImportedOccurrence {
                        visible: false,
                        ..at(2, 0.5)
                    }],
                },
                ImportedComponent {
                    name: "pin".into(),
                    bodies: vec![pin],
                    occurrences: Vec::new(),
                },
            ],
        }
    }

    fn check(d: &Design, top: usize) {
        assert_eq!(d.all_components().len(), 3 + top);
        let bracket = d.component_by_name("bracket").unwrap();
        let bodies = d.component_bodies(bracket).unwrap();
        let names: Vec<_> = bodies.iter().map(|b| d.body_name(*b).unwrap()).collect();
        assert_eq!(names, ["plate", "Body2"]);
        let pin = d.component_by_name("pin").unwrap();
        let body = d.component_bodies(pin).unwrap()[0];
        assert!(!d.is_light_bulb_on(Entity::Body(body)).unwrap());
        let look = AppearanceOwner::Body(body.source(), body.ordinal());
        assert_eq!(d.appearance(&look).unwrap().unwrap(), "#ff0000ff");
        assert_eq!(d.solid_bodies().len(), 4);
        assert_eq!(d.solid_body_keys().len(), 4);
        let paths = d.component_all_occurrences(d.root_component_key()).unwrap();
        assert_eq!(paths.len(), 4 + top);
        let volume: f64 = d
            .solid_bodies()
            .iter()
            .map(|b| b.volume(1e-6).unwrap())
            .sum();
        assert!((volume - 37.).abs() < 1e-9, "{volume}");
    }

    #[test]
    fn an_opened_model_is_a_direct_design_that_saves_with_its_structure() {
        let (d, made) = Design::from_import(NewDesignOptions::default(), &model()).unwrap();
        assert_eq!(d.design_type(), DesignType::Direct);
        assert_eq!((made.bodies, made.occurrences.len()), (4, 2));
        assert!(made.failed.is_empty() && d.undo_labels().is_empty());
        check(&d, 0);
        let bytes = crate::document::export_f3d_bytes(&d).unwrap();
        let mut copy = crate::document::import_f3d_bytes(&bytes).unwrap();
        check(&copy, 0);
        // Names, looks and light bulbs follow the bodies into the base feature that
        // starts a captured history.
        copy.set_design_type(DesignType::Parametric).unwrap();
        check(&copy, 0);
        assert_eq!(copy.timeline_count().unwrap(), 1);
    }

    #[test]
    fn an_inserted_model_is_one_undo_step_of_base_features() {
        let mut m = model();
        // An insertion is one new occurrence of the file's own top component.
        let mut inner = std::mem::take(&mut m.components[0]);
        inner.name = "file".into();
        m.components.push(inner);
        m.components[0].occurrences.push(at(3, 0.));
        let mut d = Design::new_parametric();
        let made = d.insert_import(&m).unwrap();
        assert_eq!((made.bodies, made.occurrences.len()), (4, 1));
        check(&d, 1);
        assert_eq!(d.occurrence_name(made.occurrences[0]).unwrap(), "file:1");
        assert_eq!(d.active_component(), d.root_component_key());
        // One entry for each occurrence and one base feature for each body.
        assert_eq!(d.timeline_count().unwrap(), 8);
        let copy =
            crate::document::import_f3d_bytes(&crate::document::export_f3d_bytes(&d).unwrap())
                .unwrap();
        check(&copy, 1);
        assert!(d.undo().unwrap());
        assert!(d.solid_bodies().is_empty() && d.all_components().len() == 1);
        assert!(d.redo().unwrap());
        check(&d, 1);
    }

    #[test]
    fn a_structure_that_holds_itself_is_refused() {
        let mut m = model();
        m.components[2].occurrences.push(at(1, 0.));
        let mut d = Design::new_parametric();
        assert!(d.insert_import(&m).is_err());
        m.components[2].occurrences[0].component = 9;
        assert!(d.insert_import(&m).is_err());
        assert_eq!(d.timeline_count().unwrap(), 0);
    }
}
