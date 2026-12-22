//! Design analyses (design-structure.md §15): accessibility, curvature comb, curvature
//! map, draft, iso-curve, minimum radius, section, zebra and environment map.
//!
//! Analyses are not timeline features. Each keeps persistent references to its input
//! entities; reading the inputs resolves them against the current state, so an entity
//! the marker rolls back is not reported. Creating, editing, renaming, switching and
//! deleting an analysis are each one undoable transaction of the design's history.

pub mod settings;

use std::collections::BTreeMap;

use cw_math::eval::SurfaceEvaluator;
use serde::{Deserialize, Serialize};

pub use settings::{AnalysisKind, Edit, Settings};

use crate::construction::definition::RefSpec;
use crate::construction::geometry::{CurveGeometry, PlaneFrame, SurfaceGeometry, SurfaceKind};
use crate::construction::{ConstructionEntity, ConstructionKind};
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::state::State;
use crate::types::{BodyKey, OccurrencePath, Transform};

/// An analysis of a design.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct AnalysisKey {
    pub(crate) design: u64,
    pub(crate) index: u64,
}

impl AnalysisKey {
    /// The index within the design.
    #[must_use]
    pub const fn index(self) -> u64 {
        self.index
    }
}

/// An input entity of an analysis.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum AnalysisEntity {
    /// A B-Rep body, natively or seen through an occurrence path.
    Body {
        /// The body.
        body: BodyKey,
        /// The occurrence path it is seen through.
        context: Option<OccurrencePath>,
    },
    /// A face, an edge or construction geometry.
    Entity(ConstructionEntity),
}

/// The stored form of an input entity.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum StoredEntity {
    /// A body by its source and ordinal, with its occurrence path.
    Body {
        /// The entry or direct feature that produced it.
        source: u64,
        /// Its position among its source's bodies.
        ordinal: u32,
        /// The occurrence path.
        context: Vec<u64>,
    },
    /// Any other entity.
    Ref(RefSpec),
}

/// An analysis input (`<X>AnalysisInput`): detached until added.
#[derive(Clone, Debug, PartialEq)]
pub struct AnalysisInput {
    entities: Vec<AnalysisEntity>,
    direction: Option<ConstructionEntity>,
    settings: Settings,
}

impl AnalysisInput {
    /// The kind of analysis the input makes.
    #[must_use]
    pub const fn kind(&self) -> AnalysisKind {
        self.settings.kind()
    }

    /// `inputEntities`.
    #[must_use]
    pub fn entities(&self) -> &[AnalysisEntity] {
        &self.entities
    }

    /// `directionEntity` (accessibility, draft) or `cutPlaneEntity` (section).
    #[must_use]
    pub const fn direction(&self) -> Option<&ConstructionEntity> {
        self.direction.as_ref()
    }

    /// The settings.
    #[must_use]
    pub const fn settings(&self) -> &Settings {
        &self.settings
    }

    /// One setter of the input.
    ///
    /// # Errors
    /// Code 3 when the value is out of range or not a property of the kind.
    pub fn set(&mut self, edit: &Edit) -> DesignResult<bool> {
        api(|| self.settings.apply(edit, false))
    }

    /// Sets `inputEntities`.
    ///
    /// # Errors
    /// Code 3 for an empty list or an entity of the wrong kind.
    pub fn set_entities(&mut self, entities: Vec<AnalysisEntity>) -> DesignResult<()> {
        api(|| {
            check_entities(self.kind(), &entities)?;
            self.entities = entities;
            Ok(())
        })
    }

    /// Sets `directionEntity` / `cutPlaneEntity`.
    ///
    /// # Errors
    /// Code 3 for a null entity or one of the wrong kind.
    pub fn set_direction(&mut self, entity: Option<ConstructionEntity>) -> DesignResult<()> {
        api(|| {
            let e = check_direction(self.kind(), entity.as_ref())?;
            self.direction = Some(e.clone());
            Ok(())
        })
    }
}

/// One stored analysis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct AnalysisRecord {
    pub name: String,
    pub light_bulb: bool,
    pub entities: Vec<StoredEntity>,
    pub direction: Option<StoredEntity>,
    pub settings: Settings,
}

/// The analyses of a design.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct AnalysisStore {
    pub records: BTreeMap<u64, AnalysisRecord>,
    /// The global light bulb of the Analysis folder.
    pub light_bulb: bool,
    /// The last default-name number of each kind; numbers never go back.
    pub counters: BTreeMap<AnalysisKind, u64>,
}

impl Default for AnalysisStore {
    fn default() -> Self {
        Self {
            records: BTreeMap::new(),
            light_bulb: true,
            counters: BTreeMap::new(),
        }
    }
}

/// The creation of an analysis, as the history records it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AddAnalysis {
    /// The inputs.
    pub entities: Vec<StoredEntity>,
    /// The direction or cut-plane entity.
    pub direction: Option<StoredEntity>,
    /// The settings.
    pub settings: Settings,
}

/// The analysis operations of the history.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum AnalysisOp {
    /// Creates an analysis.
    Add(Box<AddAnalysis>),
    /// One setter on an analysis.
    Edit(u64, Edit),
    /// Replaces the input entities.
    SetEntities(u64, Vec<StoredEntity>),
    /// Replaces the direction entity.
    SetDirection(u64, Box<StoredEntity>),
    /// Replaces a section's cut plane with the initial position it gives.
    SetCutPlane(u64, Box<StoredEntity>, Transform),
    /// Renames an analysis.
    Rename(u64, String),
    /// Switches an analysis's light bulb.
    SetBulb(u64, bool),
    /// Switches the Analysis folder's light bulb.
    SetFolderBulb(bool),
    /// Deletes an analysis.
    Delete(u64),
}

/// The base of a kind's default names.
#[must_use]
pub const fn base_name(kind: AnalysisKind) -> &'static str {
    match kind {
        AnalysisKind::Accessibility => "Accessibility",
        AnalysisKind::CurvatureComb => "Curvature",
        AnalysisKind::CurvatureMap => "CurvatureMap",
        AnalysisKind::Draft => "Draft",
        AnalysisKind::IsoCurve => "IsoCurve",
        AnalysisKind::MinimumRadius => "MinimumRadius",
        AnalysisKind::Section => "Section",
        AnalysisKind::Zebra => "Zebra",
        AnalysisKind::EnvironmentMap => "Environment Map",
    }
}

fn bad(msg: &str) -> DesignError {
    DesignError::bad_call(msg.to_owned())
}

const fn takes_bodies_only(kind: AnalysisKind) -> bool {
    matches!(
        kind,
        AnalysisKind::Accessibility
            | AnalysisKind::CurvatureMap
            | AnalysisKind::Draft
            | AnalysisKind::MinimumRadius
            | AnalysisKind::Zebra
            | AnalysisKind::EnvironmentMap
    )
}

fn check_entities(kind: AnalysisKind, entities: &[AnalysisEntity]) -> DesignResult<()> {
    if entities.is_empty() {
        return Err(bad("the input entities are empty"));
    }
    for e in entities {
        let ok = match (kind, e) {
            (_, AnalysisEntity::Body { .. }) => {
                takes_bodies_only(kind) || kind == AnalysisKind::IsoCurve
            }
            (AnalysisKind::CurvatureComb, AnalysisEntity::Entity(ConstructionEntity::Edge(_)))
            | (AnalysisKind::IsoCurve, AnalysisEntity::Entity(ConstructionEntity::Face(_))) => true,
            _ => false,
        };
        if !ok {
            return Err(bad("an input entity is not of a supported kind"));
        }
    }
    Ok(())
}

/// Whether an entity can give the direction of an accessibility or draft analysis: a
/// linear edge, a planar, cylindrical or conical face, a construction axis or plane.
fn is_direction_entity(e: &ConstructionEntity) -> bool {
    match e {
        ConstructionEntity::Edge(x) => matches!(x.curve, CurveGeometry::Line { .. }),
        ConstructionEntity::Face(f) => matches!(
            f.surface.kind(),
            SurfaceKind::Plane | SurfaceKind::Cylinder | SurfaceKind::Cone
        ),
        ConstructionEntity::Construction(k) => {
            matches!(k.kind(), ConstructionKind::Axis | ConstructionKind::Plane)
        }
        _ => false,
    }
}

/// Whether an entity can be a section's cut plane: a planar face or a construction
/// plane.
fn is_cut_plane(e: &ConstructionEntity) -> bool {
    match e {
        ConstructionEntity::Face(f) => f.surface.kind() == SurfaceKind::Plane,
        ConstructionEntity::Construction(k) => k.kind() == ConstructionKind::Plane,
        _ => false,
    }
}

fn check_direction(
    kind: AnalysisKind,
    e: Option<&ConstructionEntity>,
) -> DesignResult<&ConstructionEntity> {
    let e = e.ok_or_else(|| bad("the direction entity is null"))?;
    let ok = match kind {
        AnalysisKind::Accessibility | AnalysisKind::Draft => is_direction_entity(e),
        AnalysisKind::Section => is_cut_plane(e),
        _ => false,
    };
    if !ok {
        return Err(bad("the direction entity is not of a supported kind"));
    }
    Ok(e)
}

/// The tightest radius of curvature of a surface over its whole extent, `None` when it
/// has none (a plane) or cannot be measured.
fn tightest_radius(s: &SurfaceGeometry, axial: Option<[f64; 2]>) -> Option<f64> {
    match s {
        SurfaceGeometry::Plane(_) => None,
        SurfaceGeometry::Cylinder { radius, .. } | SurfaceGeometry::Sphere { radius, .. } => {
            Some(radius.abs())
        }
        SurfaceGeometry::Cone {
            radius, half_angle, ..
        } => {
            // The radius of curvature across the cone is the section radius over the
            // cosine of the half angle; the tightest is at the narrow end of the face.
            let [a, b] = axial?;
            let r = |t: f64| (radius + t * half_angle.tan()).abs() / half_angle.cos().abs();
            let m = r(a).min(r(b));
            (m > 0.0).then_some(m)
        }
        SurfaceGeometry::Torus {
            major_radius,
            minor_radius,
            ..
        } => Some(minor_radius.abs().min((major_radius - minor_radius).abs())),
        SurfaceGeometry::Nurbs { .. } => {
            let n = s.nurbs()?;
            let (ru, rv) = (n.u_range(), n.v_range());
            const SAMPLES: usize = 33;
            let mut best: Option<f64> = None;
            for i in 0..SAMPLES {
                for j in 0..SAMPLES {
                    let u = ru.start + (ru.end - ru.start) * i as f64 / (SAMPLES - 1) as f64;
                    let v = rv.start + (rv.end - rv.start) * j as f64 / (SAMPLES - 1) as f64;
                    let Ok(c) = n.curvature(cw_math::Point2::new(u, v)) else {
                        continue;
                    };
                    let k = c.max_curvature.abs().max(c.min_curvature.abs());
                    if k > 1e-12 {
                        let r = 1.0 / k;
                        best = Some(best.map_or(r, |b: f64| b.min(r)));
                    }
                }
            }
            best
        }
    }
}

/// The faces of a body, as the modelling layer reports them (for the optimal minimum
/// radius).
pub trait BodyFaces {
    /// The surfaces of a body's faces with their axial extents.
    fn faces(&self, design: &Design, body: BodyKey) -> Vec<(SurfaceGeometry, Option<[f64; 2]>)>;
}

/// The optimal minimum radius of a set of faces: the tightest radius of curvature found,
/// 0 when nothing is measurable.
#[must_use]
pub fn optimal_minimum_radius(faces: &[(SurfaceGeometry, Option<[f64; 2]>)]) -> f64 {
    faces
        .iter()
        .filter_map(|(s, a)| tightest_radius(s, *a))
        .fold(None, |acc: Option<f64>, r| {
            Some(acc.map_or(r, |a| a.min(r)))
        })
        .unwrap_or(0.0)
}

impl State {
    fn body_live(&self, source: u64, ordinal: u32) -> bool {
        self.bodies()
            .iter()
            .any(|b| b.source == source && b.ordinal == ordinal)
    }

    /// Whether a stored input entity exists at the current marker.
    pub(crate) fn stored_entity_live(&self, e: &StoredEntity) -> bool {
        match e {
            StoredEntity::Body {
                source,
                ordinal,
                context,
            } => {
                self.body_live(*source, *ordinal)
                    && (context.is_empty() || self.path_context(context).is_some())
            }
            StoredEntity::Ref(r) => {
                let body_ok = match r {
                    RefSpec::Face { body, .. }
                    | RefSpec::Edge { body, .. }
                    | RefSpec::Vertex { body, .. } => {
                        body.is_none_or(|(s, o)| self.body_live(s, o))
                    }
                    _ => true,
                };
                body_ok && self.resolve_ref(r, None).is_some()
            }
        }
    }

    pub(crate) fn apply_analysis(&mut self, op: &AnalysisOp) -> DesignResult<()> {
        let missing = || DesignError::internal("the analysis does not exist");
        match op {
            AnalysisOp::Add(add) => {
                let kind = add.settings.kind();
                let index = self.alloc();
                // Each kind numbers its default names from its own counter; an
                // environment map also passes the highest number in use.
                let mut n = self.analyses.counters.get(&kind).copied().unwrap_or(0);
                if kind == AnalysisKind::EnvironmentMap {
                    let highest = self
                        .analyses
                        .records
                        .values()
                        .filter(|r| r.settings.kind() == kind)
                        .filter_map(|r| r.name.strip_prefix(base_name(kind))?.parse::<u64>().ok())
                        .max()
                        .unwrap_or(0);
                    n = n.max(highest);
                }
                n += 1;
                self.analyses.counters.insert(kind, n);
                let name = self.unique_analysis_name(&format!("{}{n}", base_name(kind)), None);
                self.analyses.records.insert(
                    index,
                    AnalysisRecord {
                        name,
                        light_bulb: true,
                        entities: add.entities.clone(),
                        direction: add.direction.clone(),
                        settings: add.settings.clone(),
                    },
                );
            }
            AnalysisOp::Edit(i, e) => {
                self.analyses
                    .records
                    .get_mut(i)
                    .ok_or_else(missing)?
                    .settings
                    .apply(e, true)?;
            }
            AnalysisOp::SetEntities(i, v) => {
                self.analyses
                    .records
                    .get_mut(i)
                    .ok_or_else(missing)?
                    .entities = v.clone();
            }
            AnalysisOp::SetDirection(i, d) => {
                self.analyses
                    .records
                    .get_mut(i)
                    .ok_or_else(missing)?
                    .direction = Some((**d).clone());
            }
            AnalysisOp::SetCutPlane(i, d, initial) => {
                let r = self.analyses.records.get_mut(i).ok_or_else(missing)?;
                r.direction = Some((**d).clone());
                if let Settings::Section {
                    initial: x, placed, ..
                } = &mut r.settings
                {
                    *x = *initial;
                    *placed = true;
                }
            }
            AnalysisOp::Rename(i, n) => {
                let name = self.unique_analysis_name(n, Some(*i));
                self.analyses.records.get_mut(i).ok_or_else(missing)?.name = name;
            }
            AnalysisOp::SetBulb(i, on) => {
                self.analyses
                    .records
                    .get_mut(i)
                    .ok_or_else(missing)?
                    .light_bulb = *on;
            }
            AnalysisOp::SetFolderBulb(on) => self.analyses.light_bulb = *on,
            AnalysisOp::Delete(i) => {
                self.analyses.records.remove(i).ok_or_else(missing)?;
            }
        }
        Ok(())
    }

    /// A name no other analysis shows: `wanted` itself when free, else `wanted`, a space
    /// and the first free number from 1 in brackets.
    fn unique_analysis_name(&self, wanted: &str, except: Option<u64>) -> String {
        let taken = |n: &str| {
            self.analyses
                .records
                .iter()
                .any(|(i, r)| Some(*i) != except && r.name == n)
        };
        if !taken(wanted) {
            return wanted.to_owned();
        }
        (1u64..=8192)
            .map(|k| format!("{wanted} ({k})"))
            .find(|n| !taken(n))
            .unwrap_or_else(|| wanted.to_owned())
    }
}

impl Design {
    fn analysis_key(&self, index: u64) -> AnalysisKey {
        AnalysisKey {
            design: self.state().uid,
            index,
        }
    }

    fn analysis_record(&self, k: AnalysisKey) -> DesignResult<&AnalysisRecord> {
        if k.design != self.state().uid {
            return Err(bad("the analysis belongs to another design"));
        }
        self.state()
            .analyses
            .records
            .get(&k.index)
            .ok_or_else(|| DesignError::deleted("the analysis was deleted"))
    }

    fn stored_entity(&self, e: &AnalysisEntity) -> DesignResult<StoredEntity> {
        Ok(match e {
            AnalysisEntity::Body { body, context } => {
                if body.design != self.state().uid
                    || !self.state().body_live(body.source, body.ordinal)
                {
                    return Err(bad("the body is not valid"));
                }
                StoredEntity::Body {
                    source: body.source,
                    ordinal: body.ordinal,
                    context: match context {
                        Some(p) => self.path_indices(p)?,
                        None => Vec::new(),
                    },
                }
            }
            AnalysisEntity::Entity(x) => StoredEntity::Ref(self.ref_spec(x)?),
        })
    }

    fn analysis_entity(&self, e: &StoredEntity) -> AnalysisEntity {
        match e {
            StoredEntity::Body {
                source,
                ordinal,
                context,
            } => AnalysisEntity::Body {
                body: BodyKey {
                    design: self.state().uid,
                    source: *source,
                    ordinal: *ordinal,
                },
                context: (!context.is_empty()).then(|| OccurrencePath {
                    design: self.state().uid,
                    path: context.clone(),
                }),
            },
            StoredEntity::Ref(r) => AnalysisEntity::Entity(self.ref_entity(r)),
        }
    }

    fn new_analysis_input(
        kind: AnalysisKind,
        entities: Vec<AnalysisEntity>,
        direction: Option<&ConstructionEntity>,
    ) -> DesignResult<AnalysisInput> {
        api(|| {
            let direction = match kind {
                AnalysisKind::Accessibility | AnalysisKind::Draft | AnalysisKind::Section => {
                    Some(check_direction(kind, direction)?.clone())
                }
                _ => None,
            };
            if kind != AnalysisKind::Section {
                check_entities(kind, &entities)?;
            }
            Ok(AnalysisInput {
                entities: if kind == AnalysisKind::Section {
                    Vec::new()
                } else {
                    entities
                },
                direction,
                settings: Settings::defaults(kind),
            })
        })
    }

    /// `AccessibilityAnalyses.createInput(inputEntities, directionEntity)`.
    ///
    /// # Errors
    /// Code 3 for empty inputs, a null direction or an entity of the wrong kind.
    pub fn create_accessibility_analysis_input(
        &self,
        entities: Vec<AnalysisEntity>,
        direction: Option<&ConstructionEntity>,
    ) -> DesignResult<AnalysisInput> {
        Self::new_analysis_input(AnalysisKind::Accessibility, entities, direction)
    }

    /// `CurvatureCombAnalyses.createInput(inputEntities)` (edges).
    ///
    /// # Errors
    /// Code 3 for empty inputs or a non-edge.
    pub fn create_curvature_comb_analysis_input(
        &self,
        entities: Vec<AnalysisEntity>,
    ) -> DesignResult<AnalysisInput> {
        Self::new_analysis_input(AnalysisKind::CurvatureComb, entities, None)
    }

    /// `CurvatureMapAnalyses.createInput(inputEntities)` (bodies).
    ///
    /// # Errors
    /// Code 3 for empty inputs or a non-body.
    pub fn create_curvature_map_analysis_input(
        &self,
        entities: Vec<AnalysisEntity>,
    ) -> DesignResult<AnalysisInput> {
        Self::new_analysis_input(AnalysisKind::CurvatureMap, entities, None)
    }

    /// `DraftAnalyses.createInput(inputEntities, directionEntity)`.
    ///
    /// # Errors
    /// Code 3 for empty inputs, a null direction or an entity of the wrong kind.
    pub fn create_draft_analysis_input(
        &self,
        entities: Vec<AnalysisEntity>,
        direction: Option<&ConstructionEntity>,
    ) -> DesignResult<AnalysisInput> {
        Self::new_analysis_input(AnalysisKind::Draft, entities, direction)
    }

    /// `IsoCurveAnalyses.createInput(inputEntities)` (bodies and faces).
    ///
    /// # Errors
    /// Code 3 for empty inputs or anything but a body or a face.
    pub fn create_iso_curve_analysis_input(
        &self,
        entities: Vec<AnalysisEntity>,
    ) -> DesignResult<AnalysisInput> {
        Self::new_analysis_input(AnalysisKind::IsoCurve, entities, None)
    }

    /// `MinimumRadiusAnalyses.createInput(inputEntities)` (bodies).
    ///
    /// # Errors
    /// Code 3 for empty inputs or a non-body.
    pub fn create_minimum_radius_analysis_input(
        &self,
        entities: Vec<AnalysisEntity>,
    ) -> DesignResult<AnalysisInput> {
        Self::new_analysis_input(AnalysisKind::MinimumRadius, entities, None)
    }

    /// `SectionAnalyses.createInput(cutPlaneEntity, distance)`.
    ///
    /// # Errors
    /// Code 3 for a null cut plane or one that is not a planar face or construction plane.
    pub fn create_section_analysis_input(
        &self,
        cut_plane: Option<&ConstructionEntity>,
        distance: f64,
    ) -> DesignResult<AnalysisInput> {
        let mut input = Self::new_analysis_input(AnalysisKind::Section, Vec::new(), cut_plane)?;
        input.settings.apply(&Edit::Distance(distance), false)?;
        Ok(input)
    }

    /// `ZebraAnalyses.createInput(inputEntities)` (bodies).
    ///
    /// # Errors
    /// Code 3 for empty inputs or a non-body.
    pub fn create_zebra_analysis_input(
        &self,
        entities: Vec<AnalysisEntity>,
    ) -> DesignResult<AnalysisInput> {
        Self::new_analysis_input(AnalysisKind::Zebra, entities, None)
    }

    /// `MinimumRadiusAnalysisInput.optimalMinimumRadius`: the tightest radius of
    /// curvature of the input bodies' faces, 0 when nothing is measurable.
    #[must_use]
    pub fn input_optimal_minimum_radius(
        &self,
        input: &AnalysisInput,
        faces: &dyn BodyFaces,
    ) -> f64 {
        let all: Vec<_> = input
            .entities
            .iter()
            .filter_map(|e| match e {
                AnalysisEntity::Body { body, .. } => Some(faces.faces(self, *body)),
                AnalysisEntity::Entity(_) => None,
            })
            .flatten()
            .collect();
        optimal_minimum_radius(&all)
    }

    /// `<X>Analyses.add(input)`.
    ///
    /// # Errors
    /// Code 3 when an input entity is no longer valid.
    pub fn add_analysis(&mut self, input: &AnalysisInput) -> DesignResult<AnalysisKey> {
        api(|| {
            let entities = input
                .entities
                .iter()
                .map(|e| self.stored_entity(e))
                .collect::<DesignResult<Vec<_>>>()?;
            let direction = input
                .direction
                .as_ref()
                .map(|d| self.ref_spec(d).map(StoredEntity::Ref))
                .transpose()?;
            let mut settings = input.settings.clone();
            if let Settings::Section {
                distance,
                transform,
                initial,
                flipped,
                ..
            } = &mut settings
            {
                // The analysis keeps the cut plane's frame of now; unless a transform was
                // set, it moves by the distance along that frame's Y (the normal).
                let frame = input
                    .direction
                    .as_ref()
                    .and_then(|d| self.section_frame(d))
                    .ok_or_else(|| bad("the cut plane is not valid"))?;
                *initial = frame;
                if *transform == crate::types::IDENTITY {
                    let y = [frame[1], frame[5], frame[9]];
                    *transform = crate::types::translation(
                        y[0] * *distance,
                        y[1] * *distance,
                        y[2] * *distance,
                    );
                }
                if *flipped {
                    let current = crate::matrix::multiply(transform, initial);
                    let axis = [current[2], current[6], current[10]];
                    let origin = [current[3], current[7], current[11]];
                    let turn = crate::assemblies::motion::rotation_about(
                        axis,
                        origin,
                        std::f64::consts::PI,
                    );
                    *transform = crate::matrix::multiply(&turn, transform);
                }
            }
            self.add_analysis_record(AddAnalysis {
                entities,
                direction,
                settings,
            })
        })
    }

    /// The initial-position frame of a cut plane: its origin, X its first in-plane
    /// axis, Y its normal and Z = X × Y.
    fn section_frame(&self, e: &ConstructionEntity) -> Option<Transform> {
        let spec = self.ref_spec(e).ok()?;
        let plane = self.state().resolve_ref(&spec, None)?.plane()?;
        let x = crate::properties::solid::unit(plane.u_direction)?;
        let y = crate::properties::solid::unit(plane.normal())?;
        let z = crate::properties::solid::cross(x, y);
        let o = plane.origin;
        Some([
            x[0], y[0], z[0], o[0], //
            x[1], y[1], z[1], o[1], //
            x[2], y[2], z[2], o[2], //
            0.0, 0.0, 0.0, 1.0,
        ])
    }

    /// `SectionAnalysisInput.initialPosition`: recomputed from the cut plane each time.
    ///
    /// # Errors
    /// Code 3 when the input is not a section or its cut plane is not valid.
    pub fn section_input_initial_position(&self, input: &AnalysisInput) -> DesignResult<Transform> {
        api(|| {
            if input.settings.kind() != AnalysisKind::Section {
                return Err(bad("the input is not a section"));
            }
            input
                .direction
                .as_ref()
                .and_then(|d| self.section_frame(d))
                .ok_or_else(|| bad("the cut plane is not valid"))
        })
    }

    fn add_analysis_record(&mut self, add: AddAnalysis) -> DesignResult<AnalysisKey> {
        let index = self.state().next_index;
        self.commit(
            "Create Analysis",
            true,
            vec![Op::Analysis(AnalysisOp::Add(Box::new(add)))],
        )?;
        Ok(self.analysis_key(index))
    }

    /// `EnvironmentMapAnalyses.add(bodies, environmentID, rotation, isMirrorApplied)`.
    ///
    /// # Errors
    /// Code 3 for an empty or invalid body list.
    pub fn add_environment_map_analysis(
        &mut self,
        bodies: Vec<AnalysisEntity>,
        environment_id: &str,
        rotation: f64,
        mirror: bool,
    ) -> DesignResult<AnalysisKey> {
        api(|| {
            check_entities(AnalysisKind::EnvironmentMap, &bodies)?;
            let entities = bodies
                .iter()
                .map(|e| self.stored_entity(e))
                .collect::<DesignResult<Vec<_>>>()?;
            self.add_analysis_record(AddAnalysis {
                entities,
                direction: None,
                settings: Settings::EnvironmentMap {
                    environment_id: environment_id.to_owned(),
                    rotation,
                    mirror,
                },
            })
        })
    }

    /// The analyses of one kind (all kinds with `None`), in creation order.
    #[must_use]
    pub fn analyses(&self, kind: Option<AnalysisKind>) -> Vec<AnalysisKey> {
        self.state()
            .analyses
            .records
            .iter()
            .filter(|(_, r)| kind.is_none_or(|k| r.settings.kind() == k))
            .map(|(i, _)| self.analysis_key(*i))
            .collect()
    }

    /// `item(index)` of a collection.
    #[must_use]
    pub fn analysis_item(&self, kind: Option<AnalysisKind>, index: usize) -> Option<AnalysisKey> {
        self.analyses(kind).get(index).copied()
    }

    /// `itemByName(name)` of a collection.
    #[must_use]
    pub fn analysis_item_by_name(
        &self,
        kind: Option<AnalysisKind>,
        name: &str,
    ) -> Option<AnalysisKey> {
        self.analyses(kind).into_iter().find(|k| {
            self.state()
                .analyses
                .records
                .get(&k.index)
                .is_some_and(|r| r.name == name)
        })
    }

    /// The kind of an analysis.
    ///
    /// # Errors
    /// Code 4 for a deleted analysis.
    pub fn analysis_kind(&self, k: AnalysisKey) -> DesignResult<AnalysisKind> {
        api(|| Ok(self.analysis_record(k)?.settings.kind()))
    }

    /// `Analysis.name`.
    ///
    /// # Errors
    /// Code 4 for a deleted analysis.
    pub fn analysis_name(&self, k: AnalysisKey) -> DesignResult<String> {
        api(|| Ok(self.analysis_record(k)?.name.clone()))
    }

    /// `Analysis.name` setter: a name another analysis has gets the first free
    /// " (n)" suffix.
    ///
    /// # Errors
    /// Code 3 for an empty name; code 4 for a deleted analysis.
    pub fn set_analysis_name(&mut self, k: AnalysisKey, name: &str) -> DesignResult<bool> {
        api(|| {
            let current = self.analysis_record(k)?.name.clone();
            if name.is_empty() {
                return Err(bad("the name is not valid"));
            }
            if current == name {
                return Ok(true);
            }
            self.commit(
                "Rename",
                true,
                vec![Op::Analysis(AnalysisOp::Rename(k.index, name.to_owned()))],
            )?;
            Ok(true)
        })
    }

    /// `Analysis.isLightBulbOn`.
    ///
    /// # Errors
    /// Code 4 for a deleted analysis.
    pub fn analysis_light_bulb(&self, k: AnalysisKey) -> DesignResult<bool> {
        api(|| Ok(self.analysis_record(k)?.light_bulb))
    }

    /// `Analysis.isLightBulbOn` setter.
    ///
    /// # Errors
    /// Code 4 for a deleted analysis.
    pub fn set_analysis_light_bulb(&mut self, k: AnalysisKey, on: bool) -> DesignResult<bool> {
        api(|| {
            if self.analysis_record(k)?.light_bulb == on {
                return Ok(true);
            }
            self.commit(
                "Toggle Visibility",
                true,
                vec![Op::Analysis(AnalysisOp::SetBulb(k.index, on))],
            )?;
            Ok(true)
        })
    }

    /// `Analysis.isVisible`: its own bulb and the Analysis folder's.
    ///
    /// # Errors
    /// Code 4 for a deleted analysis.
    pub fn analysis_is_visible(&self, k: AnalysisKey) -> DesignResult<bool> {
        api(|| Ok(self.analysis_record(k)?.light_bulb && self.state().analyses.light_bulb))
    }

    /// `Analyses.isLightBulbOn`.
    #[must_use]
    pub fn analyses_light_bulb(&self) -> bool {
        self.state().analyses.light_bulb
    }

    /// `Analyses.isLightBulbOn` setter (false hides every analysis).
    ///
    /// # Errors
    /// As the commit.
    pub fn set_analyses_light_bulb(&mut self, on: bool) -> DesignResult<bool> {
        api(|| {
            if self.state().analyses.light_bulb != on {
                self.commit(
                    "Toggle Visibility",
                    true,
                    vec![Op::Analysis(AnalysisOp::SetFolderBulb(on))],
                )?;
            }
            Ok(true)
        })
    }

    /// `Analysis.deleteMe`.
    ///
    /// # Errors
    /// Code 4 for a deleted analysis.
    pub fn delete_analysis(&mut self, k: AnalysisKey) -> DesignResult<bool> {
        api(|| {
            self.analysis_record(k)?;
            self.commit(
                "Delete",
                true,
                vec![Op::Analysis(AnalysisOp::Delete(k.index))],
            )?;
            Ok(true)
        })
    }

    /// The settings of an analysis.
    ///
    /// # Errors
    /// Code 4 for a deleted analysis.
    pub fn analysis_settings(&self, k: AnalysisKey) -> DesignResult<Settings> {
        api(|| Ok(self.analysis_record(k)?.settings.clone()))
    }

    /// One setter on an analysis. The current value succeeds without an edit.
    ///
    /// # Errors
    /// Code 3 when the value is out of range or not a property of the kind; code 4 for a
    /// deleted analysis.
    pub fn edit_analysis(&mut self, k: AnalysisKey, edit: &Edit) -> DesignResult<bool> {
        api(|| {
            let mut probe = self.analysis_record(k)?.settings.clone();
            if !probe.apply(edit, true)? {
                return Ok(true);
            }
            self.commit(
                "Edit Analysis",
                true,
                vec![Op::Analysis(AnalysisOp::Edit(k.index, edit.clone()))],
            )?;
            Ok(true)
        })
    }

    /// `inputEntities`: the inputs that exist at the current marker.
    ///
    /// # Errors
    /// Code 4 for a deleted analysis.
    pub fn analysis_input_entities(&self, k: AnalysisKey) -> DesignResult<Vec<AnalysisEntity>> {
        api(|| {
            Ok(self
                .analysis_record(k)?
                .entities
                .iter()
                .filter(|e| self.state().stored_entity_live(e))
                .map(|e| self.analysis_entity(e))
                .collect())
        })
    }

    /// `inputEntities` setter (read-only on a zebra analysis).
    ///
    /// # Errors
    /// Code 3 on a zebra or section analysis, for an empty list or an entity of the wrong
    /// kind; code 4 for a deleted analysis.
    pub fn set_analysis_input_entities(
        &mut self,
        k: AnalysisKey,
        entities: Vec<AnalysisEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            let kind = self.analysis_record(k)?.settings.kind();
            if matches!(kind, AnalysisKind::Zebra | AnalysisKind::Section) {
                return Err(bad("inputEntities is read-only"));
            }
            check_entities(kind, &entities)?;
            let stored = entities
                .iter()
                .map(|e| self.stored_entity(e))
                .collect::<DesignResult<Vec<_>>>()?;
            self.commit(
                "Edit Analysis",
                true,
                vec![Op::Analysis(AnalysisOp::SetEntities(k.index, stored))],
            )?;
            Ok(true)
        })
    }

    /// `directionEntity` / `cutPlaneEntity`, when it exists at the current marker.
    ///
    /// # Errors
    /// Code 4 for a deleted analysis.
    pub fn analysis_direction_entity(
        &self,
        k: AnalysisKey,
    ) -> DesignResult<Option<ConstructionEntity>> {
        api(|| {
            Ok(match &self.analysis_record(k)?.direction {
                Some(StoredEntity::Ref(r))
                    if self
                        .state()
                        .stored_entity_live(&StoredEntity::Ref(r.clone())) =>
                {
                    Some(self.ref_entity(r))
                }
                _ => None,
            })
        })
    }

    /// `directionEntity` / `cutPlaneEntity` setter.
    ///
    /// # Errors
    /// Code 3 for a null entity or one of the wrong kind; code 4 for a deleted analysis.
    pub fn set_analysis_direction_entity(
        &mut self,
        k: AnalysisKey,
        entity: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            let kind = self.analysis_record(k)?.settings.kind();
            let e = check_direction(kind, entity)?;
            let stored = StoredEntity::Ref(self.ref_spec(e)?);
            let op = if kind == AnalysisKind::Section {
                let frame = self
                    .section_frame(e)
                    .ok_or_else(|| bad("the cut plane is not valid"))?;
                AnalysisOp::SetCutPlane(k.index, Box::new(stored), frame)
            } else {
                AnalysisOp::SetDirection(k.index, Box::new(stored))
            };
            self.commit("Edit Analysis", true, vec![Op::Analysis(op)])?;
            Ok(true)
        })
    }

    /// `SectionAnalysis.cutPlane`: the cut plane's current plane, `None` when its entity
    /// does not exist at the marker.
    ///
    /// # Errors
    /// Code 3 when the analysis is not a section; code 4 for a deleted analysis.
    pub fn section_cut_plane(&self, k: AnalysisKey) -> DesignResult<Option<PlaneFrame>> {
        api(|| {
            let r = self.analysis_record(k)?;
            if r.settings.kind() != AnalysisKind::Section {
                return Err(bad("the analysis is not a section"));
            }
            let Some(StoredEntity::Ref(spec)) = &r.direction else {
                return Ok(None);
            };
            if !self
                .state()
                .stored_entity_live(&StoredEntity::Ref(spec.clone()))
            {
                return Ok(None);
            }
            Ok(self.state().resolve_ref(spec, None).and_then(|g| g.plane()))
        })
    }

    /// `SectionAnalysis.initialPosition`: the cut plane's frame kept from creation (or
    /// from the last cut-plane change); not recomputed when the plane moves.
    ///
    /// # Errors
    /// Code 3 when the analysis is not a section; code 4 for a deleted analysis.
    pub fn section_initial_position(&self, k: AnalysisKey) -> DesignResult<Transform> {
        api(|| {
            let Settings::Section { initial, .. } = self.analysis_record(k)?.settings else {
                return Err(bad("the analysis is not a section"));
            };
            Ok(initial)
        })
    }

    /// The placement a section shows: its transform times its initial position.
    ///
    /// # Errors
    /// As [`Design::section_initial_position`].
    pub fn section_placement(&self, k: AnalysisKey) -> DesignResult<Transform> {
        api(|| {
            let Settings::Section {
                initial, transform, ..
            } = self.analysis_record(k)?.settings
            else {
                return Err(bad("the analysis is not a section"));
            };
            Ok(crate::matrix::multiply(&transform, &initial))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tightest_radii_by_surface_kind() {
        let cyl = SurfaceGeometry::Cylinder {
            origin: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            radius: 2.0,
        };
        let torus = SurfaceGeometry::Torus {
            center: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            major_radius: 1.5,
            minor_radius: 1.0,
        };
        let cone = SurfaceGeometry::Cone {
            origin: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            radius: 1.0,
            half_angle: std::f64::consts::FRAC_PI_4,
        };
        let plane = SurfaceGeometry::Plane(PlaneFrame::XY);
        assert_eq!(optimal_minimum_radius(&[(plane.clone(), None)]), 0.0);
        assert_eq!(optimal_minimum_radius(&[]), 0.0);
        assert_eq!(optimal_minimum_radius(&[(cyl, None), (plane, None)]), 2.0);
        // The inner side of a fat torus is tighter than its tube.
        assert!((optimal_minimum_radius(&[(torus, None)]) - 0.5).abs() < 1e-15);
        // A cone from radius 1 to 3 along its axis: tightest at the narrow end.
        let r = optimal_minimum_radius(&[(cone.clone(), Some([0.0, 2.0]))]);
        assert!((r - std::f64::consts::SQRT_2).abs() < 1e-12);
        assert_eq!(optimal_minimum_radius(&[(cone, None)]), 0.0);
    }

    #[test]
    fn input_kinds_are_checked() {
        let body = AnalysisEntity::Body {
            body: BodyKey {
                design: 1,
                source: 1,
                ordinal: 0,
            },
            context: None,
        };
        assert!(check_entities(AnalysisKind::Zebra, &[]).is_err());
        assert!(check_entities(AnalysisKind::Zebra, std::slice::from_ref(&body)).is_ok());
        assert!(check_entities(AnalysisKind::CurvatureComb, std::slice::from_ref(&body)).is_err());
        assert!(check_entities(AnalysisKind::IsoCurve, std::slice::from_ref(&body)).is_ok());
        let point = AnalysisEntity::Entity(ConstructionEntity::Point([0.0; 3]));
        assert!(check_entities(AnalysisKind::IsoCurve, &[point]).is_err());
        assert!(check_direction(AnalysisKind::Draft, None).is_err());
        let plane = ConstructionEntity::Plane(PlaneFrame::XY);
        assert!(check_direction(AnalysisKind::Section, Some(&plane)).is_err());
    }
}
