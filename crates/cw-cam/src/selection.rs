//! Geometry selections: curve selections (2D contours), machine/avoid surface groups, additive
//! arrange selections and toolpath-edit scratch polygons.
//!
//! Every selection container follows the read-modify-write rule: the getter on a parameter
//! value hands out a detached copy, and edits are invisible to the operation until the copy is
//! applied back. Index errors and removal of a non-member are code 3.

mod silhouette;
use cw_math::{Point3, Vector3};

use crate::enums::{
    ArrangePriorityTypes, DefaultGroupType, ExtensionMethods, ExtensionTypes, LoopTypes,
    MachiningMode, MultiAxisRotationTypes, SideTypes,
};
use crate::error::{CamError, CamResult};
use crate::model::{DesignModel, EntityKind, EntityRef, PlanarLoop};

/// Diagnostics a selection carries from its last application to a parent.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq, Eq)]
pub struct Diagnostics {
    /// Warning text (empty when none).
    pub warning: String,
    /// Error text (empty when none).
    pub error: String,
}

impl Diagnostics {
    /// True when a warning is present.
    #[must_use]
    pub fn has_warning(&self) -> bool {
        !self.warning.is_empty()
    }

    /// True when an error is present.
    #[must_use]
    pub fn has_error(&self) -> bool {
        !self.error.is_empty()
    }
}

/// Settings of a chain selection (B-Rep edges and sketch curves).
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct ChainSettings {
    /// Open chain (when false and the input is open, closing segments are generated).
    pub is_open: bool,
    /// Whether the owning parameter allows open chains.
    pub is_open_allowed: bool,
    /// Flip the direction.
    pub is_reverted: bool,
    /// Extension method (open chains only).
    pub extension_method: ExtensionMethods,
    /// Extension type (open chains only).
    pub extension_type: ExtensionTypes,
    /// Start extension length (cm; open chains with distance extension only).
    pub start_extension_length: f64,
    /// End extension length (cm; open chains with distance extension only).
    pub end_extension_length: f64,
}

impl Default for ChainSettings {
    fn default() -> Self {
        ChainSettings {
            is_open: false,
            is_open_allowed: false,
            is_reverted: false,
            extension_method: ExtensionMethods::TangentExtensionMethod,
            extension_type: ExtensionTypes::DistanceExtensionType,
            start_extension_length: 0.0,
            end_extension_length: 0.0,
        }
    }
}

/// Settings of a pocket-recognition selection (lengths in cm).
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct PocketRecognitionSettings {
    /// Add the setup's model bodies.
    pub is_setup_model_selected: bool,
    /// Include holes.
    pub are_holes_included: bool,
    /// Minimum hole diameter (settable only when holes are included).
    pub minimum_hole_diameter: f64,
    /// Minimum corner radius.
    pub minimum_corner_radius: f64,
    /// Maximum corner radius.
    pub maximum_corner_radius: f64,
    /// Minimum pocket depth (top to bottom).
    pub minimum_pocket_depth: f64,
    /// Maximum pocket depth.
    pub maximum_pocket_depth: f64,
}

impl Default for PocketRecognitionSettings {
    fn default() -> Self {
        PocketRecognitionSettings {
            is_setup_model_selected: false,
            are_holes_included: false,
            minimum_hole_diameter: 0.0,
            minimum_corner_radius: 0.0,
            maximum_corner_radius: f64::INFINITY,
            minimum_pocket_depth: 0.0,
            maximum_pocket_depth: f64::INFINITY,
        }
    }
}

/// The kind of a curve selection with its kind-specific settings.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub enum CurveSelectionKind {
    /// Chain of edges / sketch curves.
    Chain(ChainSettings),
    /// Loops of B-Rep faces.
    FaceContour {
        /// Loop filter (default all loops).
        loop_type: LoopTypes,
        /// Tool side (default start outside).
        side_type: SideTypes,
        /// Add coplanar planar faces once applied.
        is_selecting_same_plane_faces: bool,
    },
    /// Pocket boundaries of planar faces (non-planar faces are ignored).
    Pocket {
        /// Extension method (default tangent).
        extension_method: ExtensionMethods,
        /// Add coplanar planar faces.
        is_selecting_same_plane_faces: bool,
    },
    /// Recognized pockets of bodies.
    PocketRecognition(PocketRecognitionSettings),
    /// Silhouette of bodies.
    Silhouette {
        /// Loop filter.
        loop_type: LoopTypes,
        /// Tool side.
        side_type: SideTypes,
        /// Add the setup's model bodies.
        is_setup_model_selected: bool,
        /// Silhouette tolerance (cm; should not exceed the machining tolerance).
        silhouette_tolerance: f64,
    },
    /// Whole sketches.
    Sketch {
        /// Loop filter.
        loop_type: LoopTypes,
        /// Tool side.
        side_type: SideTypes,
    },
}

impl CurveSelectionKind {
    /// Entity kinds accepted as input geometry.
    #[must_use]
    pub fn accepted_kinds(&self) -> &'static [EntityKind] {
        match self {
            CurveSelectionKind::Chain(_) => &[EntityKind::BRepEdge, EntityKind::SketchCurve],
            CurveSelectionKind::FaceContour { .. } | CurveSelectionKind::Pocket { .. } => {
                &[EntityKind::BRepFace]
            }
            CurveSelectionKind::PocketRecognition(_) | CurveSelectionKind::Silhouette { .. } => &[
                EntityKind::BRepBody,
                EntityKind::MeshBody,
                EntityKind::Occurrence,
            ],
            CurveSelectionKind::Sketch { .. } => &[EntityKind::Sketch],
        }
    }
}

/// One curve selection.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct CurveSelection {
    id: u32,
    kind: CurveSelectionKind,
    input_geometry: Vec<EntityRef>,
    /// Diagnostics from the last application.
    pub diagnostics: Diagnostics,
}

/// A resolved 2D contour of a curve selection, in model coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct Contour {
    /// Points in order.
    pub points: Vec<Point3>,
    /// True when the contour closes back to its first point.
    pub closed: bool,
}

/// Topology stores edge directions independently of the order in which a
/// user selects them. Grow from both ends of the first edge to keep its
/// direction and avoid inventing diagonal links between disconnected ends.
fn join_chain(mut runs: Vec<Vec<Point3>>) -> Option<Vec<Point3>> {
    if runs.is_empty() {
        return Some(Vec::new());
    }
    let mut path: std::collections::VecDeque<_> = runs.remove(0).into();
    while !runs.is_empty() {
        let first = *path.front()?;
        let last = *path.back()?;
        if first.is_equal_to(last) {
            return None;
        }
        let (k, prepend, reverse) = runs.iter().enumerate().find_map(|(k, run)| {
            let start = *run.first()?;
            let end = *run.last()?;
            if last.is_equal_to(start) {
                Some((k, false, false))
            } else if last.is_equal_to(end) {
                Some((k, false, true))
            } else if first.is_equal_to(end) {
                Some((k, true, true))
            } else if first.is_equal_to(start) {
                Some((k, true, false))
            } else {
                None
            }
        })?;
        let mut run = runs.remove(k);
        if reverse {
            run.reverse();
        }
        for p in run.into_iter().skip(1) {
            if prepend {
                path.push_front(p);
            } else {
                path.push_back(p);
            }
        }
    }
    Some(path.into())
}

fn loop_to_contour(l: &PlanarLoop) -> Contour {
    Contour {
        points: l
            .points
            .iter()
            .map(|&(x, y)| Point3::new(x, y, l.z))
            .collect(),
        closed: true,
    }
}

fn filter_loops(loops: Vec<PlanarLoop>, loop_type: LoopTypes) -> Vec<PlanarLoop> {
    loops
        .into_iter()
        .filter(|l| match loop_type {
            LoopTypes::AllLoops => true,
            LoopTypes::OnlyOutsideLoops => l.signed_area() > 0.0,
            LoopTypes::OnlyInsideLoops => l.signed_area() < 0.0,
        })
        .collect()
}

impl CurveSelection {
    /// Identity within its container (used by `remove_by_object`).
    #[must_use]
    pub fn id(&self) -> u32 {
        self.id
    }

    /// The kind and its settings.
    #[must_use]
    pub fn kind(&self) -> &CurveSelectionKind {
        &self.kind
    }

    /// Mutable settings.
    pub fn kind_mut(&mut self) -> &mut CurveSelectionKind {
        &mut self.kind
    }

    /// Input geometry.
    #[must_use]
    pub fn input_geometry(&self) -> &[EntityRef] {
        &self.input_geometry
    }

    /// Sets the input geometry; every entry must be of an accepted kind (code 3 otherwise).
    ///
    /// # Errors
    /// Code 3 for an entity of the wrong kind.
    pub fn set_input_geometry(&mut self, entities: Vec<EntityRef>) -> CamResult<()> {
        let ok = self.kind.accepted_kinds();
        if let Some(bad) = entities.iter().find(|e| !ok.contains(&e.kind)) {
            return Err(CamError::bad_call(format!(
                "a {:?} cannot be used as input of this curve selection",
                bad.kind
            )));
        }
        self.input_geometry = entities;
        Ok(())
    }

    /// Sets the start extension length of an open chain with a distance extension.
    ///
    /// # Errors
    /// Code 3 when the selection is not an open chain with a distance extension, or the length
    /// is not finite.
    pub fn set_start_extension_length(&mut self, length: f64) -> CamResult<()> {
        self.chain_extension(length, true)
    }

    /// Sets the end extension length (same rules as the start length).
    ///
    /// # Errors
    /// As [`CurveSelection::set_start_extension_length`].
    pub fn set_end_extension_length(&mut self, length: f64) -> CamResult<()> {
        self.chain_extension(length, false)
    }

    fn chain_extension(&mut self, length: f64, start: bool) -> CamResult<()> {
        let CurveSelectionKind::Chain(c) = &mut self.kind else {
            return Err(CamError::bad_call(
                "extension lengths belong to chain selections",
            ));
        };
        if !c.is_open || c.extension_type != ExtensionTypes::DistanceExtensionType {
            return Err(CamError::bad_call(
                "extension lengths need an open chain with a distance extension",
            ));
        }
        if !length.is_finite() {
            return Err(CamError::bad_call("the extension length must be finite"));
        }
        if start {
            c.start_extension_length = length;
        } else {
            c.end_extension_length = length;
        }
        Ok(())
    }

    /// Sets the minimum hole diameter of a pocket recognition (only when holes are included).
    ///
    /// # Errors
    /// Code 3 when holes are not included or the selection is another kind.
    pub fn set_minimum_hole_diameter(&mut self, d: f64) -> CamResult<()> {
        match &mut self.kind {
            CurveSelectionKind::PocketRecognition(p) if p.are_holes_included => {
                p.minimum_hole_diameter = d;
                Ok(())
            }
            _ => Err(CamError::bad_call(
                "the minimum hole diameter can only be set when holes are included",
            )),
        }
    }

    /// Resolves the selection to contours against the design. Missing entities set the error
    /// diagnostic and contribute nothing.
    pub fn resolve(&mut self, model: &dyn DesignModel) -> Vec<Contour> {
        self.resolve_in_setup(model, &[])
    }

    fn resolve_in_setup(&mut self, model: &dyn DesignModel, setup: &[EntityRef]) -> Vec<Contour> {
        self.diagnostics = Diagnostics::default();
        let missing: Vec<&EntityRef> = self
            .input_geometry
            .iter()
            .filter(|e| !model.contains(e))
            .collect();
        if !missing.is_empty() {
            self.diagnostics.error = format!(
                "{} selected entit{} no longer exist in the design",
                missing.len(),
                if missing.len() == 1 {
                    "y does"
                } else {
                    "ies do"
                }
            );
        }
        let present: Vec<&EntityRef> = self
            .input_geometry
            .iter()
            .filter(|e| model.contains(e))
            .collect();
        match &self.kind {
            CurveSelectionKind::Chain(c) => {
                let mut curves = Vec::new();
                for e in present {
                    let Some(mut run) = model.curve_points(e) else {
                        self.diagnostics.error = "a selected edge has no evaluable geometry".into();
                        return Vec::new();
                    };
                    run.dedup_by(|a, b| a.is_equal_to(*b));
                    if !run.is_empty() {
                        curves.push(run);
                    }
                }
                let Some(mut points) = join_chain(curves) else {
                    self.diagnostics.error =
                        "the selected curves do not form a connected chain".into();
                    return Vec::new();
                };
                if c.is_reverted {
                    points.reverse();
                }
                if points.is_empty() {
                    return Vec::new();
                }
                let closed_input =
                    points.len() > 2 && points[0].is_equal_to(*points.last().unwrap());
                if closed_input {
                    points.pop();
                }
                vec![Contour {
                    points,
                    closed: closed_input || !c.is_open,
                }]
            }
            CurveSelectionKind::FaceContour { loop_type, .. } => present
                .iter()
                .flat_map(|e| filter_loops(model.planar_loops(e).unwrap_or_default(), *loop_type))
                .map(|l| loop_to_contour(&l))
                .collect(),
            CurveSelectionKind::Pocket { .. } => present
                .iter()
                .filter(|e| model.planar_normal(e).is_some())
                .flat_map(|e| model.planar_loops(e).unwrap_or_default())
                .map(|l| loop_to_contour(&l))
                .collect(),
            CurveSelectionKind::Silhouette {
                loop_type,
                is_setup_model_selected,
                silhouette_tolerance,
                ..
            } => {
                let mut targets = present;
                if *is_setup_model_selected {
                    targets.extend(setup);
                }
                match silhouette::project(model, targets, *silhouette_tolerance) {
                    Some(rings) => filter_loops(rings, *loop_type)
                        .iter()
                        .map(loop_to_contour)
                        .collect(),
                    None => {
                        self.diagnostics.error =
                            "the selected bodies have no usable projection".into();
                        Vec::new()
                    }
                }
            }
            CurveSelectionKind::Sketch { loop_type, .. } => present
                .iter()
                .flat_map(|e| filter_loops(model.planar_loops(e).unwrap_or_default(), *loop_type))
                .map(|l| loop_to_contour(&l))
                .collect(),
            CurveSelectionKind::PocketRecognition(settings) => {
                let mut targets = present;
                if settings.is_setup_model_selected {
                    targets.extend(setup);
                }
                let bodies: std::collections::BTreeSet<_> = targets
                    .into_iter()
                    .flat_map(|r| model.bodies_of(r))
                    .collect();
                let mut found = vec![];
                for body in bodies {
                    for pocket in crate::pockets::recognize(model, &body, settings) {
                        found.extend(pocket.boundaries.iter().map(loop_to_contour));
                    }
                }
                if found.is_empty() {
                    self.diagnostics.error =
                        "no pockets match the selected bodies and filters".into();
                }
                found
            }
        }
    }
}

/// Container of curve selections (the working copy of a `CadContours2d` parameter value).
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct CurveSelections {
    items: Vec<CurveSelection>,
    next_id: u32,
}

fn index_error(i: usize, count: usize) -> CamError {
    CamError::bad_call(format!("index {i} is out of range (count {count})"))
}

impl CurveSelections {
    /// An empty container.
    #[must_use]
    pub fn new() -> Self {
        CurveSelections::default()
    }

    /// Number of selections.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// Selection at `index` (code 3 out of range).
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item(&self, index: usize) -> CamResult<&CurveSelection> {
        self.items
            .get(index)
            .ok_or_else(|| index_error(index, self.items.len()))
    }

    /// Mutable selection at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item_mut(&mut self, index: usize) -> CamResult<&mut CurveSelection> {
        let n = self.items.len();
        self.items
            .get_mut(index)
            .ok_or_else(|| index_error(index, n))
    }

    /// All selections.
    #[must_use]
    pub fn items(&self) -> &[CurveSelection] {
        &self.items
    }

    /// Removes every selection.
    pub fn clear(&mut self) {
        self.items.clear();
    }

    /// Removes the selection at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn remove(&mut self, index: usize) -> CamResult<()> {
        if index >= self.items.len() {
            return Err(index_error(index, self.items.len()));
        }
        self.items.remove(index);
        Ok(())
    }

    /// Removes the selection with that identity.
    ///
    /// # Errors
    /// Code 3 when it is not a member.
    pub fn remove_by_object(&mut self, id: u32) -> CamResult<()> {
        let pos =
            self.items.iter().position(|s| s.id == id).ok_or_else(|| {
                CamError::bad_call("the selection is not a member of this container")
            })?;
        self.items.remove(pos);
        Ok(())
    }

    fn push(&mut self, kind: CurveSelectionKind) -> &mut CurveSelection {
        self.next_id += 1;
        self.items.push(CurveSelection {
            id: self.next_id,
            kind,
            input_geometry: Vec::new(),
            diagnostics: Diagnostics::default(),
        });
        self.items.last_mut().unwrap()
    }

    /// Appends an empty chain selection.
    pub fn create_new_chain_selection(&mut self) -> &mut CurveSelection {
        self.push(CurveSelectionKind::Chain(ChainSettings::default()))
    }

    /// Appends an empty face-contour selection.
    pub fn create_new_face_contour_selection(&mut self) -> &mut CurveSelection {
        self.push(CurveSelectionKind::FaceContour {
            loop_type: LoopTypes::AllLoops,
            side_type: SideTypes::StartOutsideSideType,
            is_selecting_same_plane_faces: false,
        })
    }

    /// Appends an empty silhouette selection.
    pub fn create_new_silhouette_selection(&mut self) -> &mut CurveSelection {
        self.push(CurveSelectionKind::Silhouette {
            loop_type: LoopTypes::AllLoops,
            side_type: SideTypes::StartOutsideSideType,
            is_setup_model_selected: false,
            silhouette_tolerance: 0.001,
        })
    }

    /// Appends an empty pocket selection.
    pub fn create_new_pocket_selection(&mut self) -> &mut CurveSelection {
        self.push(CurveSelectionKind::Pocket {
            extension_method: ExtensionMethods::TangentExtensionMethod,
            is_selecting_same_plane_faces: false,
        })
    }

    /// Appends an empty sketch selection.
    pub fn create_new_sketch_selection(&mut self) -> &mut CurveSelection {
        self.push(CurveSelectionKind::Sketch {
            loop_type: LoopTypes::AllLoops,
            side_type: SideTypes::StartOutsideSideType,
        })
    }

    /// Appends an empty pocket-recognition selection.
    pub fn create_new_pocket_recognition_selection(&mut self) -> &mut CurveSelection {
        self.push(CurveSelectionKind::PocketRecognition(
            PocketRecognitionSettings::default(),
        ))
    }

    /// Resolves every selection (in order) to contours.
    pub fn resolve(&mut self, model: &dyn DesignModel) -> Vec<Contour> {
        self.resolve_in_setup(model, &[])
    }
    pub(crate) fn resolve_in_setup(
        &mut self,
        model: &dyn DesignModel,
        setup: &[EntityRef],
    ) -> Vec<Contour> {
        self.items
            .iter_mut()
            .flat_map(|s| s.resolve_in_setup(model, setup))
            .collect()
    }
}

/// Which kind of machine/avoid group.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub enum GroupSource {
    /// Parameter-driven default group (input geometry read-only).
    Default(DefaultGroupType),
    /// Directly selected geometry (faces, bodies, components).
    Direct(Vec<EntityRef>),
}

/// One machine/avoid group.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct MachineAvoidGroup {
    id: u32,
    source: GroupSource,
    /// Machining role (default avoid).
    pub machine_mode: MachiningMode,
    stock_to_leave: (f64, f64),
    clearance: (f64, f64),
    fixture_clearance: (f64, f64),
    /// Single offset for strategies with one value.
    pub combined_offset: f64,
    machine_over_holes: Option<bool>,
    /// Diagnostics from the last application.
    pub diagnostics: Diagnostics,
}

impl MachineAvoidGroup {
    fn new(id: u32, source: GroupSource, has_holes_option: bool) -> Self {
        MachineAvoidGroup {
            id,
            source,
            machine_mode: MachiningMode::Avoid_MachiningMode,
            stock_to_leave: (0.0, 0.0),
            clearance: (0.0, 0.0),
            fixture_clearance: (0.0, 0.0),
            combined_offset: 0.0,
            machine_over_holes: has_holes_option.then_some(false),
            diagnostics: Diagnostics::default(),
        }
    }

    /// Identity within the container.
    #[must_use]
    pub fn id(&self) -> u32 {
        self.id
    }

    /// Group source.
    #[must_use]
    pub fn source(&self) -> &GroupSource {
        &self.source
    }

    /// Input geometry (default groups: none of their own).
    #[must_use]
    pub fn input_geometry(&self) -> &[EntityRef] {
        match &self.source {
            GroupSource::Default(_) => &[],
            GroupSource::Direct(g) => g,
        }
    }

    /// Sets the input geometry of a direct group.
    ///
    /// # Errors
    /// Code 3 for a default group (read-only input).
    pub fn set_input_geometry(&mut self, g: Vec<EntityRef>) -> CamResult<()> {
        match &mut self.source {
            GroupSource::Default(_) => Err(CamError::bad_call(
                "the input geometry of a default group is read-only",
            )),
            GroupSource::Direct(cur) => {
                *cur = g;
                Ok(())
            }
        }
    }

    fn pair(&self) -> (f64, f64) {
        match self.machine_mode {
            MachiningMode::Machine_MachiningMode => self.stock_to_leave,
            MachiningMode::Fixture_MachiningMode => self.fixture_clearance,
            _ => self.clearance,
        }
    }

    fn pair_mut(&mut self) -> &mut (f64, f64) {
        match self.machine_mode {
            MachiningMode::Machine_MachiningMode => &mut self.stock_to_leave,
            MachiningMode::Fixture_MachiningMode => &mut self.fixture_clearance,
            _ => &mut self.clearance,
        }
    }

    /// Radial offset: stock to leave in machine mode, clearance in avoid mode, fixture
    /// clearance in fixture mode (cm).
    #[must_use]
    pub fn radial_offset(&self) -> f64 {
        self.pair().0
    }

    /// Axial offset (same mapping as the radial offset).
    #[must_use]
    pub fn axial_offset(&self) -> f64 {
        self.pair().1
    }

    /// Sets the radial offset of the current mode.
    pub fn set_radial_offset(&mut self, v: f64) {
        self.pair_mut().0 = v;
    }

    /// Sets the axial offset of the current mode.
    pub fn set_axial_offset(&mut self, v: f64) {
        self.pair_mut().1 = v;
    }

    /// Machine over holes; false when the group's table lacks the option.
    #[must_use]
    pub fn machine_over_holes(&self) -> bool {
        self.machine_over_holes.unwrap_or(false)
    }

    /// Sets machine-over-holes.
    ///
    /// # Errors
    /// Code 3 when the group's parameter table lacks the option.
    pub fn set_machine_over_holes(&mut self, v: bool) -> CamResult<()> {
        match &mut self.machine_over_holes {
            Some(cur) => {
                *cur = v;
                Ok(())
            }
            None => Err(CamError::bad_call(
                "this group has no machine-over-holes option",
            )),
        }
    }
}

/// Container of machine/avoid groups.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct MachineAvoidGroups {
    items: Vec<MachineAvoidGroup>,
    next_id: u32,
    holes_option: bool,
}

impl MachineAvoidGroups {
    /// A container whose groups do (or do not) offer machine-over-holes.
    #[must_use]
    pub fn new(holes_option: bool) -> Self {
        MachineAvoidGroups {
            items: Vec::new(),
            next_id: 0,
            holes_option,
        }
    }

    /// Number of groups.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// Group at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item(&self, index: usize) -> CamResult<&MachineAvoidGroup> {
        self.items
            .get(index)
            .ok_or_else(|| index_error(index, self.items.len()))
    }

    /// Mutable group at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item_mut(&mut self, index: usize) -> CamResult<&mut MachineAvoidGroup> {
        let n = self.items.len();
        self.items
            .get_mut(index)
            .ok_or_else(|| index_error(index, n))
    }

    /// The default group of a type (at most one), if present.
    #[must_use]
    pub fn default_group(&self, ty: DefaultGroupType) -> Option<&MachineAvoidGroup> {
        self.items
            .iter()
            .find(|g| g.source == GroupSource::Default(ty))
    }

    /// Removes every direct group (default groups stay).
    pub fn clear(&mut self) {
        self.items
            .retain(|g| matches!(g.source, GroupSource::Default(_)));
    }

    /// Appends a new direct-selection group.
    pub fn create_new_machine_avoid_direct_selection_group(&mut self) -> &mut MachineAvoidGroup {
        self.next_id += 1;
        let g = MachineAvoidGroup::new(
            self.next_id,
            GroupSource::Direct(Vec::new()),
            self.holes_option,
        );
        self.items.push(g);
        self.items.last_mut().unwrap()
    }

    fn check_removable(g: &MachineAvoidGroup) -> CamResult<()> {
        if matches!(g.source, GroupSource::Default(_)) {
            return Err(CamError::bad_call("default groups cannot be removed"));
        }
        Ok(())
    }

    /// Removes the group at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range or a default group.
    pub fn remove(&mut self, index: usize) -> CamResult<()> {
        let g = self.item(index)?;
        Self::check_removable(g)?;
        self.items.remove(index);
        Ok(())
    }

    /// Removes the group with that identity.
    ///
    /// # Errors
    /// Code 3 when it is not a member or is a default group.
    pub fn remove_by_object(&mut self, id: u32) -> CamResult<()> {
        let pos = self
            .items
            .iter()
            .position(|g| g.id == id)
            .ok_or_else(|| CamError::bad_call("the group is not a member of this container"))?;
        Self::check_removable(&self.items[pos])?;
        self.items.remove(pos);
        Ok(())
    }

    /// Refreshes the default groups from the operation's current parameters: one default
    /// group per type in `present`, in that order, ahead of the direct groups. Settings of a
    /// default group that stays are reset (un-applied edits are overwritten).
    pub fn sync(&mut self, present: &[DefaultGroupType]) {
        let direct: Vec<MachineAvoidGroup> = self
            .items
            .drain(..)
            .filter(|g| matches!(g.source, GroupSource::Direct(_)))
            .collect();
        for ty in present {
            self.next_id += 1;
            self.items.push(MachineAvoidGroup::new(
                self.next_id,
                GroupSource::Default(*ty),
                self.holes_option,
            ));
        }
        self.items.extend(direct);
    }
}

/// One additive arrange selection.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct ArrangeSelection {
    id: u32,
    /// The arranged occurrence.
    pub input_geometry: Option<EntityRef>,
    /// Priority (default medium).
    pub priority_type: ArrangePriorityTypes,
    custom_rotation: [f64; 3],
    using_custom_rotation: [bool; 3],
    custom_quantity: usize,
    is_using_custom_quantity: bool,
    custom_multi_axis_rotation_type: MultiAxisRotationTypes,
    is_using_custom_multi_axis_rotation_type: bool,
}

impl ArrangeSelection {
    fn new(id: u32) -> Self {
        ArrangeSelection {
            id,
            input_geometry: None,
            priority_type: ArrangePriorityTypes::MediumArrangePriorityType,
            custom_rotation: [45.0, 45.0, 45.0],
            using_custom_rotation: [false, false, true],
            custom_quantity: 1,
            is_using_custom_quantity: false,
            custom_multi_axis_rotation_type:
                MultiAxisRotationTypes::MultiAxisRotationType_SingleAxis,
            is_using_custom_multi_axis_rotation_type: false,
        }
    }

    /// Identity within the container.
    #[must_use]
    pub fn id(&self) -> u32 {
        self.id
    }

    /// Custom rotation increment about axis 0 (X), 1 (Y) or 2 (Z), in degrees.
    #[must_use]
    pub fn custom_rotation(&self, axis: usize) -> f64 {
        self.custom_rotation[axis.min(2)]
    }

    /// Sets a custom rotation increment (degrees; 0 disables rotation about that axis) and
    /// turns its "using custom" flag on.
    pub fn set_custom_rotation(&mut self, axis: usize, degrees: f64) {
        let a = axis.min(2);
        self.custom_rotation[a] = degrees;
        self.using_custom_rotation[a] = true;
    }

    /// Whether the custom rotation of an axis applies (defaults: X false, Y false, Z true).
    #[must_use]
    pub fn is_using_custom_rotation(&self, axis: usize) -> bool {
        self.using_custom_rotation[axis.min(2)]
    }

    /// Sets whether the custom rotation of an axis applies.
    pub fn set_using_custom_rotation(&mut self, axis: usize, v: bool) {
        self.using_custom_rotation[axis.min(2)] = v;
    }

    /// Custom quantity (default 1).
    #[must_use]
    pub fn custom_quantity(&self) -> usize {
        self.custom_quantity
    }

    /// Sets the custom quantity and turns its flag on.
    pub fn set_custom_quantity(&mut self, q: usize) {
        self.custom_quantity = q;
        self.is_using_custom_quantity = true;
    }

    /// Whether the custom quantity applies.
    #[must_use]
    pub fn is_using_custom_quantity(&self) -> bool {
        self.is_using_custom_quantity
    }

    /// Sets whether the custom quantity applies.
    pub fn set_using_custom_quantity(&mut self, v: bool) {
        self.is_using_custom_quantity = v;
    }

    /// Custom multi-axis rotation type.
    #[must_use]
    pub fn custom_multi_axis_rotation_type(&self) -> MultiAxisRotationTypes {
        self.custom_multi_axis_rotation_type
    }

    /// Sets the custom multi-axis rotation type and turns its flag on.
    pub fn set_custom_multi_axis_rotation_type(&mut self, t: MultiAxisRotationTypes) {
        self.custom_multi_axis_rotation_type = t;
        self.is_using_custom_multi_axis_rotation_type = true;
    }

    /// Whether the custom multi-axis rotation type applies.
    #[must_use]
    pub fn is_using_custom_multi_axis_rotation_type(&self) -> bool {
        self.is_using_custom_multi_axis_rotation_type
    }

    /// Effective quantity given the operation's global quantity.
    #[must_use]
    pub fn effective_quantity(&self, global_quantity: usize) -> usize {
        if self.is_using_custom_quantity {
            self.custom_quantity
        } else {
            global_quantity
        }
    }
}

/// Container of arrange selections.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct ArrangeSelections {
    items: Vec<ArrangeSelection>,
    next_id: u32,
}

impl ArrangeSelections {
    /// Number of selections.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// Selection at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item(&self, index: usize) -> CamResult<&ArrangeSelection> {
        self.items
            .get(index)
            .ok_or_else(|| index_error(index, self.items.len()))
    }

    /// Mutable selection at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item_mut(&mut self, index: usize) -> CamResult<&mut ArrangeSelection> {
        let n = self.items.len();
        self.items
            .get_mut(index)
            .ok_or_else(|| index_error(index, n))
    }

    /// Removes every selection.
    pub fn clear(&mut self) {
        self.items.clear();
    }

    /// Removes the selection at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn remove(&mut self, index: usize) -> CamResult<()> {
        self.item(index)?;
        self.items.remove(index);
        Ok(())
    }

    /// Removes by identity.
    ///
    /// # Errors
    /// Code 3 when not a member.
    pub fn remove_by_object(&mut self, id: u32) -> CamResult<()> {
        let pos =
            self.items.iter().position(|s| s.id == id).ok_or_else(|| {
                CamError::bad_call("the selection is not a member of this container")
            })?;
        self.items.remove(pos);
        Ok(())
    }

    /// Appends a new arrange selection.
    pub fn create_new_arrange_selection(&mut self) -> &mut ArrangeSelection {
        self.next_id += 1;
        self.items.push(ArrangeSelection::new(self.next_id));
        self.items.last_mut().unwrap()
    }

    /// All selections.
    #[must_use]
    pub fn items(&self) -> &[ArrangeSelection] {
        &self.items
    }
}

/// One toolpath-edit scratch polygon.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct ScratchPolygonSelection {
    id: u32,
    #[serde(with = "scratch_points")]
    points: Vec<Point3>,
    #[serde(with = "view_axis")]
    view_direction: Vector3,
}

mod scratch_points {
    use super::Point3;
    use serde::{Deserialize, Serialize};
    pub(super) fn serialize<S: serde::Serializer>(
        points: &[Point3],
        s: S,
    ) -> Result<S::Ok, S::Error> {
        points
            .iter()
            .map(|p| p.as_array())
            .collect::<Vec<_>>()
            .serialize(s)
    }
    pub(super) fn deserialize<'de, D: serde::Deserializer<'de>>(
        d: D,
    ) -> Result<Vec<Point3>, D::Error> {
        Ok(Vec::<[f64; 3]>::deserialize(d)?
            .into_iter()
            .map(Point3::from)
            .collect())
    }
}
mod view_axis {
    use super::Vector3;
    use serde::{Deserialize, Serialize};
    pub(super) fn serialize<S: serde::Serializer>(v: &Vector3, s: S) -> Result<S::Ok, S::Error> {
        v.as_array().serialize(s)
    }
    pub(super) fn deserialize<'de, D: serde::Deserializer<'de>>(d: D) -> Result<Vector3, D::Error> {
        <[f64; 3]>::deserialize(d).map(Vector3::from)
    }
}
impl ScratchPolygonSelection {
    /// Identity within the container.
    #[must_use]
    pub fn id(&self) -> u32 {
        self.id
    }

    /// Polygon (trim) or polyline (move start points) points, cm.
    #[must_use]
    pub fn points(&self) -> &[Point3] {
        &self.points
    }

    /// Sets the points.
    ///
    /// # Errors
    /// Code 3 for fewer than two points.
    pub fn set_points(&mut self, points: Vec<Point3>) -> CamResult<()> {
        if points.len() < 2 {
            return Err(CamError::bad_call(
                "a scratch polygon needs at least two points",
            ));
        }
        self.points = points;
        Ok(())
    }

    /// Projection direction onto the toolpath.
    #[must_use]
    pub fn view_direction(&self) -> Vector3 {
        self.view_direction
    }

    /// Sets the projection direction.
    ///
    /// # Errors
    /// Code 3 for a zero vector.
    pub fn set_view_direction(&mut self, v: Vector3) -> CamResult<()> {
        if v.is_zero_length() {
            return Err(CamError::bad_call("the view direction must not be zero"));
        }
        self.view_direction = v;
        Ok(())
    }

    /// True when no points are set.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }
}

/// Container of scratch polygons.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct ScratchPolygonSelections {
    items: Vec<ScratchPolygonSelection>,
    next_id: u32,
}

impl ScratchPolygonSelections {
    /// Number of polygons.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// Polygon at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item(&self, index: usize) -> CamResult<&ScratchPolygonSelection> {
        self.items
            .get(index)
            .ok_or_else(|| index_error(index, self.items.len()))
    }

    /// Mutable polygon at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item_mut(&mut self, index: usize) -> CamResult<&mut ScratchPolygonSelection> {
        let n = self.items.len();
        self.items
            .get_mut(index)
            .ok_or_else(|| index_error(index, n))
    }

    /// Removes every polygon.
    pub fn clear(&mut self) {
        self.items.clear();
    }

    /// Removes the polygon at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn remove(&mut self, index: usize) -> CamResult<()> {
        self.item(index)?;
        self.items.remove(index);
        Ok(())
    }

    /// Removes by identity.
    ///
    /// # Errors
    /// Code 3 when not a member.
    pub fn remove_by_object(&mut self, id: u32) -> CamResult<()> {
        let pos =
            self.items.iter().position(|s| s.id == id).ok_or_else(|| {
                CamError::bad_call("the polygon is not a member of this container")
            })?;
        self.items.remove(pos);
        Ok(())
    }

    /// Appends an empty polygon looking down -Z.
    pub fn create_new_scratch_polygon_selection(&mut self) -> &mut ScratchPolygonSelection {
        self.next_id += 1;
        self.items.push(ScratchPolygonSelection {
            id: self.next_id,
            points: Vec::new(),
            view_direction: Vector3::new(0.0, 0.0, -1.0),
        });
        self.items.last_mut().unwrap()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorCode;
    use crate::model::{InMemoryModel, ModelEntity};

    #[test]
    fn curve_selection_container_rules() {
        let mut s = CurveSelections::new();
        let id = s.create_new_chain_selection().id();
        s.create_new_face_contour_selection();
        assert_eq!(s.count(), 2);
        assert_eq!(s.item(5).unwrap_err().code, ErrorCode::BadApiCall);
        assert_eq!(s.remove(2).unwrap_err().code, ErrorCode::BadApiCall);
        s.remove_by_object(id).unwrap();
        assert_eq!(
            s.remove_by_object(id).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        assert!(matches!(
            s.item(0).unwrap().kind(),
            CurveSelectionKind::FaceContour {
                loop_type: LoopTypes::AllLoops,
                side_type: SideTypes::StartOutsideSideType,
                ..
            }
        ));
    }

    #[test]
    fn input_kinds_and_chain_extensions() {
        let mut s = CurveSelections::new();
        let chain = s.create_new_chain_selection();
        let face = EntityRef::new(EntityKind::BRepFace, "f");
        assert!(chain.set_input_geometry(vec![face]).is_err());
        assert!(chain.set_start_extension_length(1.0).is_err());
        if let CurveSelectionKind::Chain(c) = chain.kind_mut() {
            c.is_open = true;
        }
        chain.set_start_extension_length(0.5).unwrap();
        chain.set_end_extension_length(0.25).unwrap();
        let pr = s.create_new_pocket_recognition_selection();
        assert!(pr.set_minimum_hole_diameter(0.3).is_err());
    }

    #[test]
    fn shuffled_boundary_uses_native_endpoints_without_cross_links() {
        let [a, b, c, d] =
            [[0., 0.], [1., 0.], [1., 1.], [0., 1.]].map(|[x, y]| Point3::new(x, y, 0.));
        let path = join_chain(vec![vec![b, c], vec![d, a], vec![b, a], vec![d, c]]).unwrap();
        assert_eq!(path[0], path[4]);
        assert!(
            path.windows(2)
                .all(|pair| (pair[0].distance_to(pair[1]) - 1.).abs() < 1e-12)
        );
        assert!(join_chain(vec![vec![a, b], vec![d, c]]).is_none());
        assert_eq!(
            join_chain(vec![vec![b, c], vec![b, a]]).unwrap(),
            vec![a, b, c]
        );
    }

    #[test]
    fn chain_resolves_and_closes() {
        let mut m = InMemoryModel::new();
        let e1 = EntityRef::new(EntityKind::BRepEdge, "e1");
        let e2 = EntityRef::new(EntityKind::BRepEdge, "e2");
        m.insert(
            e1.clone(),
            ModelEntity {
                curve: vec![Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0)],
                ..ModelEntity::default()
            },
        );
        m.insert(
            e2.clone(),
            ModelEntity {
                curve: vec![Point3::new(1.0, 0.0, 0.0), Point3::new(1.0, 1.0, 0.0)],
                ..ModelEntity::default()
            },
        );
        let mut s = CurveSelections::new();
        let c = s.create_new_chain_selection();
        c.set_input_geometry(vec![e1, e2, EntityRef::new(EntityKind::BRepEdge, "gone")])
            .unwrap();
        let contours = c.resolve(&m);
        assert_eq!(contours[0].points.len(), 3);
        assert!(contours[0].closed);
        assert!(c.diagnostics.has_error());
    }

    #[test]
    fn face_contours_filter_loops() {
        let mut m = InMemoryModel::new();
        let f = EntityRef::new(EntityKind::BRepFace, "f");
        m.insert(
            f.clone(),
            ModelEntity {
                loops: vec![
                    PlanarLoop {
                        points: vec![(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)],
                        z: 0.0,
                    },
                    PlanarLoop {
                        points: vec![(1.0, 1.0), (1.0, 2.0), (2.0, 2.0), (2.0, 1.0)],
                        z: 0.0,
                    },
                ],
                normal: Some(Vector3::new(0.0, 0.0, 1.0)),
                ..ModelEntity::default()
            },
        );
        let mut s = CurveSelections::new();
        let sel = s.create_new_face_contour_selection();
        sel.set_input_geometry(vec![f]).unwrap();
        assert_eq!(sel.resolve(&m).len(), 2);
        if let CurveSelectionKind::FaceContour { loop_type, .. } = sel.kind_mut() {
            *loop_type = LoopTypes::OnlyInsideLoops;
        }
        assert_eq!(sel.resolve(&m).len(), 1);
    }

    #[test]
    fn machine_avoid_groups() {
        let mut g = MachineAvoidGroups::new(false);
        g.sync(&[
            DefaultGroupType::Fixture_GroupType,
            DefaultGroupType::Model_GroupType,
        ]);
        let d = g.create_new_machine_avoid_direct_selection_group();
        d.machine_mode = MachiningMode::Machine_MachiningMode;
        d.set_radial_offset(0.05);
        assert_eq!(d.radial_offset(), 0.05);
        d.machine_mode = MachiningMode::Avoid_MachiningMode;
        assert_eq!(d.radial_offset(), 0.0);
        assert!(d.set_machine_over_holes(true).is_err());
        assert!(!d.machine_over_holes());
        assert!(g.default_group(DefaultGroupType::Model_GroupType).is_some());
        assert!(g.default_group(DefaultGroupType::Wall_GroupType).is_none());
        assert_eq!(g.remove(0).unwrap_err().code, ErrorCode::BadApiCall);
        g.remove(2).unwrap();
        assert_eq!(g.count(), 2);
        let mut ro = g.item(0).unwrap().clone();
        assert!(ro.set_input_geometry(vec![]).is_err());
    }

    #[test]
    fn arrange_defaults_and_flags() {
        let mut a = ArrangeSelections::default();
        let s = a.create_new_arrange_selection();
        assert_eq!(
            s.priority_type,
            ArrangePriorityTypes::MediumArrangePriorityType
        );
        assert_eq!(s.custom_rotation(0), 45.0);
        assert!(!s.is_using_custom_rotation(0));
        assert!(s.is_using_custom_rotation(2));
        assert_eq!(s.effective_quantity(3), 3);
        s.set_custom_quantity(5);
        assert_eq!(s.effective_quantity(3), 5);
        s.set_custom_rotation(0, 90.0);
        assert!(s.is_using_custom_rotation(0));
    }

    #[test]
    fn scratch_polygons_validate() {
        let mut s = ScratchPolygonSelections::default();
        let p = s.create_new_scratch_polygon_selection();
        assert!(p.is_empty());
        assert!(p.set_points(vec![Point3::ORIGIN]).is_err());
        p.set_points(vec![Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)])
            .unwrap();
        assert!(p.set_view_direction(Vector3::new(0.0, 0.0, 0.0)).is_err());
    }
}
