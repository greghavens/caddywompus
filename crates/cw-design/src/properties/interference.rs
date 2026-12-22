//! Interference (design-structure.md §14.3).
//!
//! The inputs are bodies and occurrences in the root context. An occurrence stands for
//! every body it holds, its sub-occurrences' bodies included, each placed in the root
//! context. Every body is compared with every body of a later input, in input order and,
//! within an input, in body order; a pair whose solids overlap in a volume gives one
//! result with the overlap as a transient body. Touching bodies (coincident faces with no
//! common volume) give a result only when the input includes coincident faces; those
//! results follow every overlapping pair.

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::properties::physical::{ComputedSolids, SolidSource};
use crate::properties::solid::BodySolid;
use crate::types::{BodyKey, IDENTITY, OccurrencePath, Transform};

/// An entity of an interference check.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum InterferenceEntity {
    /// A body, natively or seen through an occurrence path.
    Body {
        /// The body.
        body: BodyKey,
        /// The occurrence path it is seen through.
        context: Option<OccurrencePath>,
    },
    /// An occurrence with everything it holds.
    Occurrence(OccurrencePath),
}

/// `InterferenceInput`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct InterferenceInput {
    entities: Vec<InterferenceEntity>,
    coincident_faces: bool,
}

impl InterferenceInput {
    /// `entities`.
    #[must_use]
    pub fn entities(&self) -> &[InterferenceEntity] {
        &self.entities
    }

    /// `entities` setter.
    pub fn set_entities(&mut self, entities: Vec<InterferenceEntity>) {
        self.entities = entities;
    }

    /// `areCoincidentFacesIncluded` (default false).
    #[must_use]
    pub const fn are_coincident_faces_included(&self) -> bool {
        self.coincident_faces
    }

    /// `areCoincidentFacesIncluded` setter.
    pub fn set_are_coincident_faces_included(&mut self, v: bool) {
        self.coincident_faces = v;
    }
}

/// `InterferenceResult`.
#[derive(Clone, Debug, PartialEq)]
pub struct InterferenceResult {
    /// `entityOne`: the first body of the pair.
    pub entity_one: InterferenceEntity,
    /// `entityTwo`: the second body.
    pub entity_two: InterferenceEntity,
    /// `interferenceBody`: the overlap in the root context (the touching pieces for a
    /// contact-only result).
    pub body: BodySolid,
    /// The overlap volume (cm³), 0 for a contact-only result.
    pub volume: f64,
    /// `isCreateBody` (a flag for `createBodies`).
    pub is_create_body: bool,
}

/// One body in the root context.
struct Placed {
    input: usize,
    entity: InterferenceEntity,
    solid: BodySolid,
}

impl Design {
    /// `Design.createInterferenceInput(entities)`.
    ///
    /// # Errors
    /// Code 3 for an entity of another design or one that does not exist.
    pub fn create_interference_input(
        &self,
        entities: Vec<InterferenceEntity>,
    ) -> DesignResult<InterferenceInput> {
        api(|| {
            for e in &entities {
                self.interference_check(e)?;
            }
            Ok(InterferenceInput {
                entities,
                coincident_faces: false,
            })
        })
    }

    fn interference_check(&self, e: &InterferenceEntity) -> DesignResult<()> {
        match e {
            InterferenceEntity::Body { body, context } => {
                self.body_check(*body)?;
                if let Some(p) = context {
                    self.path_indices(p)?;
                }
            }
            InterferenceEntity::Occurrence(p) => {
                self.path_indices(p)?;
            }
        }
        Ok(())
    }

    fn placed_bodies(
        &self,
        input: usize,
        component: u64,
        path: &[u64],
        placement: &Transform,
        source: &dyn SolidSource,
        out: &mut Vec<Placed>,
    ) {
        let state = self.state();
        for b in state.bodies().into_iter().filter(|b| b.component == component) {
            let key = self.body_key(b.source, b.ordinal);
            if let Some(s) = source.body_solid(self, key) {
                out.push(Placed {
                    input,
                    entity: InterferenceEntity::Body {
                        body: key,
                        context: (!path.is_empty()).then(|| self.path_handle(path.to_vec())),
                    },
                    solid: s.transformed(placement),
                });
            }
        }
        if path.len() > 64 {
            return;
        }
        for o in state.child_occurrences(component) {
            let mut sub = path.to_vec();
            sub.push(o);
            let Some(placed) = state.path_transform(&sub) else {
                continue;
            };
            let child = state.occurrences[&o].component;
            self.placed_bodies(input, child, &sub, &placed, source, out);
        }
    }

    /// `Design.analyzeInterference(input)` with the design's computed solids.
    ///
    /// # Errors
    /// Code 3 when an entity no longer exists.
    pub fn analyze_interference(
        &self,
        input: &InterferenceInput,
    ) -> DesignResult<Vec<InterferenceResult>> {
        self.analyze_interference_with(input, &ComputedSolids)
    }

    /// `Design.analyzeInterference(input)` with the solids of `source`.
    ///
    /// # Errors
    /// Code 3 when an entity no longer exists.
    pub fn analyze_interference_with(
        &self,
        input: &InterferenceInput,
        source: &dyn SolidSource,
    ) -> DesignResult<Vec<InterferenceResult>> {
        api(|| {
            let mut placed = Vec::new();
            for (i, e) in input.entities.iter().enumerate() {
                self.interference_check(e)?;
                match e {
                    InterferenceEntity::Body { body, context } => {
                        let (path, t) = match context {
                            Some(p) => {
                                let path = self.path_indices(p)?;
                                let t = self.state().path_transform(&path).ok_or_else(|| {
                                    DesignError::internal("the occurrence path is not valid")
                                })?;
                                (path, t)
                            }
                            None => (Vec::new(), IDENTITY),
                        };
                        if let Some(s) = source.body_solid(self, *body) {
                            placed.push(Placed {
                                input: i,
                                entity: InterferenceEntity::Body {
                                    body: *body,
                                    context: (!path.is_empty())
                                        .then(|| self.path_handle(path.clone())),
                                },
                                solid: s.transformed(&t),
                            });
                        }
                    }
                    InterferenceEntity::Occurrence(p) => {
                        let path = self.path_indices(p)?;
                        let t = self.state().path_transform(&path).ok_or_else(|| {
                            DesignError::internal("the occurrence path is not valid")
                        })?;
                        let component = self.state().occurrences[&path[path.len() - 1]].component;
                        self.placed_bodies(i, component, &path, &t, source, &mut placed);
                    }
                }
            }
            let mut out = Vec::new();
            let mut contacts = Vec::new();
            for (a, pa) in placed.iter().enumerate() {
                for pb in &placed[a + 1..] {
                    if pa.input == pb.input {
                        continue;
                    }
                    let o = pa.solid.overlap(&pb.solid);
                    let result = |body, volume| InterferenceResult {
                        entity_one: pa.entity.clone(),
                        entity_two: pb.entity.clone(),
                        body,
                        volume,
                        is_create_body: true,
                    };
                    if o.volume > 0.0 {
                        out.push(result(o.solid, o.volume));
                    } else if input.coincident_faces && o.contact_area > 0.0 {
                        contacts.push(result(o.contact, 0.0));
                    }
                }
            }
            // Touching pairs follow every overlapping pair.
            out.extend(contacts);
            Ok(out)
        })
    }
}
