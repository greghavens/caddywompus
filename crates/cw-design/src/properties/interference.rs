//! Interference (design-structure.md §14.3).
//!
//! The inputs are flattened into one ordered list of bodies in the root context: first
//! the occurrences, in input order, each expanded depth first into its component's
//! visible bodies in body order and then each visible child occurrence; then the bodies
//! selected directly, in input order. A body that appears twice (same body, same
//! occurrence path) keeps its first place. Every unordered pair of the list is tested in
//! the order (1,2), (1,3) … (1,n), (2,3) …, bodies of one occurrence among themselves
//! included. A pair whose solids overlap in a volume gives one result with the overlap as
//! a transient body; touching bodies give a result only when coincident faces are
//! included. Each result names its two bodies natively, the earlier one first.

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
    /// `isCreateBody` (a flag for `createBodies`; off by default).
    pub is_create_body: bool,
    /// The overlap as the kernel's B-Rep body, when a body of the pair has an exact B-Rep
    /// (a curved body) and the kernel intersected the two (`body` is then empty).
    pub kernel_body: Option<cw_brep::BRepBody>,
}

/// One body in the root context.
struct Placed {
    #[allow(dead_code)]
    input: usize,
    path: Vec<u64>,
    entity: InterferenceEntity,
    solid: BodySolid,
    /// The exact B-Rep body in the root context, when the body has one.
    brep: Option<cw_brep::BRepBody>,
}

/// A body's exact B-Rep moved by a placement.
fn placed_brep(
    body: Option<cw_brep::BRepBody>,
    placement: &Transform,
) -> Option<cw_brep::BRepBody> {
    let mut body = body?;
    if *placement != IDENTITY {
        let m = cw_math::Matrix4::from_array(placement).ok()?;
        cw_brep::TemporaryBRepManager::get()
            .transform(Some(&mut body), Some(m))
            .ok()?;
    }
    Some(body)
}

/// The interference of two placed bodies through the kernel: the intersection of their
/// B-Rep bodies (the exact one, else the one built from the solid) and its volume. Bodies
/// that share no volume give, when coincident faces are included, the sheet where they
/// touch with volume 0, as the non-regularized intersection keeps it.
fn kernel_interference(
    a: &Placed,
    b: &Placed,
    coincident: bool,
) -> Option<(cw_brep::BRepBody, f64)> {
    if let Some(found) = kernel_overlap(a, b) {
        return Some(found);
    }
    if !coincident {
        return None;
    }
    let operand = |p: &Placed| {
        p.brep
            .clone()
            .or_else(|| crate::properties::brep::solid_body(&p.solid))
    };
    let sheet = cw_brep::TemporaryBRepManager::get()
        .contact_sheet(&operand(a)?, &operand(b)?)
        .ok()??;
    Some((sheet, 0.0))
}

/// The volume overlap of two placed bodies through the kernel.
fn kernel_overlap(a: &Placed, b: &Placed) -> Option<(cw_brep::BRepBody, f64)> {
    let operand = |p: &Placed| {
        p.brep
            .clone()
            .or_else(|| crate::properties::brep::solid_body(&p.solid))
    };
    let mut target = operand(a)?;
    let tool = operand(b)?;
    cw_brep::TemporaryBRepManager::get()
        .boolean_operation(
            Some(&mut target),
            Some(&tool),
            cw_brep::BooleanType::Intersection.to_raw(),
        )
        .ok()?;
    let volume = target.mass_properties(1e-6).ok()?.volume;
    (volume > crate::properties::solid::PLANE_TOLERANCE).then_some((target, volume))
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
            if entities.len() < 2 {
                return Err(DesignError::bad_call(
                    "an interference check needs at least two entities",
                ));
            }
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
        for b in state
            .bodies()
            .into_iter()
            .filter(|b| b.component == component)
        {
            // Only visible bodies of an occurrence take part.
            if !state.body_shown(b.source, b.ordinal, component) {
                continue;
            }
            let key = self.body_key(b.source, b.ordinal);
            let solid = source.body_solid(self, key);
            let brep = placed_brep(source.body_brep(self, key), placement);
            if solid.is_some() || brep.is_some() {
                out.push(Placed {
                    input,
                    path: path.to_vec(),
                    entity: InterferenceEntity::Body {
                        body: key,
                        context: None,
                    },
                    solid: solid.map(|s| s.transformed(placement)).unwrap_or_default(),
                    brep,
                });
            }
        }
        if path.len() > 64 {
            return;
        }
        for o in state.child_occurrences(component) {
            let mut sub = path.to_vec();
            sub.push(o);
            // A hidden child occurrence is skipped with everything under it.
            if !state.path_visible(&sub) {
                continue;
            }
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
            let mut placed: Vec<Placed> = Vec::new();
            // Occurrences first, then the bodies selected directly.
            for (i, e) in input.entities.iter().enumerate() {
                if let InterferenceEntity::Occurrence(p) = e {
                    // An occurrence whose path is not valid is dropped.
                    let Ok(path) = self.path_indices(p) else {
                        continue;
                    };
                    let Some(t) = self.state().path_transform(&path) else {
                        continue;
                    };
                    let component = self.state().occurrences[&path[path.len() - 1]].component;
                    self.placed_bodies(i, component, &path, &t, source, &mut placed);
                }
            }
            for (i, e) in input.entities.iter().enumerate() {
                if let InterferenceEntity::Body { body, context } = e {
                    self.body_check(*body)?;
                    let path = match context {
                        Some(p) => self.path_indices(p)?,
                        None => {
                            // A body of a sub-component is placed under the component's
                            // first occurrence.
                            let owner = self.body_component(*body)?;
                            self.state().first_path_to(owner).ok_or_else(|| {
                                DesignError::internal("the body's component has no occurrence")
                            })?
                        }
                    };
                    let t = if path.is_empty() {
                        IDENTITY
                    } else {
                        self.state().path_transform(&path).ok_or_else(|| {
                            DesignError::internal("the occurrence path is not valid")
                        })?
                    };
                    let solid = source.body_solid(self, *body);
                    let brep = placed_brep(source.body_brep(self, *body), &t);
                    if solid.is_some() || brep.is_some() {
                        placed.push(Placed {
                            input: i,
                            path,
                            entity: InterferenceEntity::Body {
                                body: *body,
                                context: None,
                            },
                            solid: solid.map(|s| s.transformed(&t)).unwrap_or_default(),
                            brep,
                        });
                    }
                }
            }
            // A body seen twice keeps its first place.
            let mut seen = std::collections::BTreeSet::new();
            placed.retain(|p| match &p.entity {
                InterferenceEntity::Body { body, .. } => {
                    seen.insert((body.source, body.ordinal, p.path.clone()))
                }
                InterferenceEntity::Occurrence(_) => true,
            });
            let mut out = Vec::new();
            for (a, pa) in placed.iter().enumerate() {
                for pb in &placed[a + 1..] {
                    let result = |body, volume| InterferenceResult {
                        entity_one: pa.entity.clone(),
                        entity_two: pb.entity.clone(),
                        body,
                        volume,
                        is_create_body: false,
                        kernel_body: None,
                    };
                    // A curved body has no exact convex pieces: the kernel intersects it.
                    if pa.brep.is_some() && pa.solid.is_empty()
                        || pb.brep.is_some() && pb.solid.is_empty()
                    {
                        if let Some((body, volume)) =
                            kernel_interference(pa, pb, input.coincident_faces)
                        {
                            out.push(InterferenceResult {
                                kernel_body: Some(body),
                                ..result(BodySolid::default(), volume)
                            });
                        }
                        continue;
                    }
                    let o = pa.solid.overlap(&pb.solid);
                    if o.volume > 0.0 {
                        out.push(result(o.solid, o.volume));
                    } else if input.coincident_faces && o.contact_area > 0.0 {
                        out.push(result(o.contact, 0.0));
                    }
                }
            }
            Ok(out)
        })
    }

    /// `InterferenceResults.createBodies(allInterferenceBodies)` in a direct design: the
    /// solid interference bodies of every result (or of the results flagged
    /// `isCreateBody`) go, in result order, into one new component named
    /// `Intersections<n>` (the first number not in use) placed once under the root at
    /// identity. Nothing is created when no solid result is chosen. One undoable step.
    /// Returns the new bodies.
    ///
    /// # Errors
    /// Code 3 in a parametric design.
    pub fn create_interference_bodies(
        &mut self,
        results: &[InterferenceResult],
        all: bool,
    ) -> DesignResult<Vec<BodyKey>> {
        api(|| {
            if self.state().parametric() {
                return Err(DesignError::bad_call(
                    "interference bodies can only be created in a direct design",
                ));
            }
            use crate::properties::brep::{DirectSolid, InlineBrep};
            // A kernel overlap keeps its exact body; the others keep their pieces.
            let solids: Vec<DirectSolid> = results
                .iter()
                .filter(|r| (all || r.is_create_body) && r.volume > 0.0)
                .map(|r| match &r.kernel_body {
                    Some(b) => DirectSolid::Exact(InlineBrep(b.clone())),
                    None => DirectSolid::Pieces(r.body.clone()),
                })
                .collect();
            if solids.is_empty() {
                return Ok(Vec::new());
            }
            let names: std::collections::BTreeSet<String> = self
                .state()
                .components
                .keys()
                .map(|c| self.state().component_name(*c))
                .collect();
            let name = (1..)
                .map(|n| format!("Intersections{n}"))
                .find(|n| !names.contains(n))
                .unwrap_or_default();
            // The component takes the first index, its occurrence the next, and the
            // bodies the ones after.
            let component = self.state().next_index;
            let first_body = component + 2;
            let count = solids.len() as u64;
            self.commit(
                "Create Bodies",
                true,
                vec![
                    crate::journal::Op::AddOccurrence {
                        name: Some(name),
                        transform: IDENTITY,
                        parent: crate::components::ROOT,
                        id: Some(crate::document::random_guid()),
                        kind: crate::components::NewComponentKind::Local,
                        color: Some(crate::components::next_cycle_color()),
                        ground_to_parent: self.new_ground_to_parent(
                            crate::components::ROOT,
                            &crate::components::NewComponentKind::Local,
                        ),
                    },
                    crate::journal::Op::AddDirectBodies(component, solids),
                ],
            )?;
            Ok((first_body..first_body + count)
                .map(|source| self.body_key(source, 0))
                .collect())
        })
    }
}
