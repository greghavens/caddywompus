//! §16 Flat pattern.
//!
//! The flat pattern lays a sheet-metal body flat on the XY plane; the API
//! surface (§16 tables): [`FlatPattern`] (`flatBody`, `bendLinesBody`,
//! `extentLinesBody`, `topFace`, `bottomFace`, `sideFaces`, `foldedBody`,
//! `getBendInfo`), [`FlatPatternProduct`] (`flatPattern`, `deleteMe`) and
//! [`ComponentFlatPattern`] (`Component.createFlatPattern(stationaryFace)` and
//! `Component.flatPattern`, §16.4 — one flat pattern per component, held in
//! the component's state; the `FlatPatternComponent`
//! rejection is [`create_flat_pattern_on_flat_pattern_component`]).
//!
//! Failure messages:
//!
//! - [`ComponentFlatPattern::create_flat_pattern`]: a null stationary face
//!   (code 3), a flat pattern that already exists for the component (code 3),
//!   a face whose body is not sheet metal (code 3), a side face (code 3) — in that order; the geometric
//!   checks are unmodeled (UNCERTAIN SM-47). The operation text is "create
//!   flat pattern"; the internal resolutions fail with internal-validation
//!   errors (code 2).
//! - On a flat-pattern component the call is refused (code 3) — a standalone
//!   rejection ([`create_flat_pattern_on_flat_pattern_component`]).
//! - [`FlatPattern::get_bend_info`]: a null edge (code 3, unrepresentable
//!   here), no bends in the flat pattern (code 3 — the center-lines body is
//!   null), an edge not from the bend-lines body (code 3; the edge carries its
//!   body, [`BendLineEdge`], so an edge of another body with the same id is
//!   refused), and internal-validation failures (code 2). The bool result is whether the
//!   edge carries a stored bend tag (geometric, unmodeled); the out-params
//!   `isBendUp` and `bendAngle` (radians) are written by that read (U-75:
//!   their contents after a false return are unmeasured).
//! - the body/face getters resolve through the same flat-pattern body lookup
//!   and fail with internal-validation errors (code 2) when a resolution
//!   fails. The typed getters return the stored handles; the resolutions are
//!   unmodeled (UNCERTAIN SM-47).
//!
//! §16 math: the neutral axis sits at
//! `radius + kFactor × thickness`, so one bend's allowance is
//! `angle × (radius + kFactor × thickness)` ([`flat_pattern_bend_allowance`];
//! §22.1 measures the cylindrical allowance against it: straight 7 plus
//! π/2 × (0.25 + 0.44 × 0.25) = 7.565486677646163). The K supply is
//! [`linear_unfold_k_factor`]: the unfold method is a linear K-factor resolver
//! built from **two copies of the same K** — from the linear unfold-method
//! entity when it exists, otherwise from the rule's `kFactor` (default
//! [`rules::DEFAULT_K_FACTOR`], 0.44) — and both hooks (one for
//! cylindrical bends, called with radius, thickness and angle; one for ruled,
//! non-cylindrical bends such as lofted-flange transitions) receive the same
//! K and return it unchanged; the spline factor (0.5) is not passed on this
//! path. The inverse conventions:
//! K = (BA/θ − R)/T ([`k_factor_from_bend_allowance`]), compensation/deduction
//! → BA with setback S = 2(R + T) ([`bend_allowance_from_compensation`]) and
//! the custom-equation conversion ([`convert_to_k_factor`]).
//!
//! §16.4 lifecycle: flat patterns are brought up to date as a tail step of
//! model compute (when the flat-update flag is set and the compute is not
//! direct-modeling; every out-of-date flat pattern is updated, with the
//! `FlatPatternUpdateNULLAsset` / `FlatPatternUpdateInvalidAsset` /
//! `FlatPatternUpdateNULLDocument` / `FlatPatternUpdateNULLSourceComponent` /
//! `FlatPatternUpdateNULLWorkingComponent` failures). The update mechanism,
//! the save recompute (`ErrorsInFlatDuringSaveMain`), the update commands
//! (`UpdateFlatPatternCommand`, `UpdateAllFlatPatternsCommand`,
//! `UpdateFlatPatternFromMainDesignCommand` — no API member corresponds) and
//! the timeline behavior (U-49) are unmodeled (UNCERTAIN SM-46). Creation
//! builds the parametric flat-pattern and alignment features. The compute
//! failures
//! [`crate::error::failure::FLATPATTERN_ERROR`],
//! [`crate::error::failure::FLATPATTERN_COLLISION`],
//! [`crate::error::failure::FLATPATTERN_ALIGNMENT_LOST_EDGE_REF`],
//! [`crate::error::failure::FLATPATTERN_FEATURE_NO_ALIGN_FACE`] and the warning
//! [`crate::error::failure::FLATPATTERN_USING_CACHE_ALIGN_FACE`] are
//! status-level, not API
//! exceptions.
//!
//! §22.1 measurements on record that narrow U-75 (single fixture, 2026-12-21):
//! `sideFaces` enumerate x min, y min, x max, y max; a solid (non
//! bend-lines-body) edge passed to `getBendInfo` raises 3; cosmetic-bend lines
//! return success with the supplied direction flag, and the reported angles
//! are the input angle for PressBrake and π/2 for Crease; after deleting the
//! flat pattern, immediate component flat-pattern access raises code 2. The
//! multi-bend/both-directions fixtures are still due (SM-1, SM-47).

use std::rc::Rc;

use cw_brep::BRepBody;
use cw_topology::{EdgeId, FaceId};

use crate::error::SheetMetalError;
use crate::rules;
use crate::value::api;

/// The null-stationary-face message of `createFlatPattern`.
const INVALID_ARGUMENT_STATIONARY_FACE_MSG: &str = "a flat pattern needs a stationary face";
/// The one-per-component refusal (code 3; the component API also exposes a
/// `flatPattern` getter the message points at).
const FLAT_PATTERN_ALREADY_EXISTS_MSG: &str =
    "the component already has a flat pattern; read it instead of creating another";
/// The body-type refusal (geometric; `BRepBody.isSheetMetal` tells whether a
/// body can be flattened, §16.4 — unmodeled).
#[allow(dead_code)]
const BODY_NOT_SHEETMETAL_MSG: &str = "the stationary face does not lie on a sheet-metal body";
/// The side-face refusal (geometric, unmodeled).
#[allow(dead_code)]
const STATIONARY_FACE_NOT_VALID_MSG: &str =
    "the stationary face must be a flat face of the sheet, not a side face";
/// The flat-pattern component's create refusal.
const CREATE_FLAT_PATTERN_NOT_ALLOWED_MSG: &str =
    "a flat-pattern component cannot make a flat pattern of its own";
/// `getBendInfo`'s null-edge message (unrepresentable in the typed model).
#[allow(dead_code)]
const INVALID_INPUT_BEND_EDGE_MSG: &str = "bend information needs an edge";
/// `getBendInfo`'s null-center-lines-body message.
const NO_BENDS_FOUND_MSG: &str = "the flat pattern has no bends";
/// `getBendInfo`'s edge-ownership message (the edge must come from the
/// bend-lines body).
const BEND_EDGE_MUST_BE_FROM_BEND_LINES_BODY_MSG: &str =
    "the edge is not one of this flat pattern's bend lines";
/// The default flat-pattern name the model applies — unmeasured (UNCERTAIN
/// SM-46).
const DEFAULT_FLAT_PATTERN_NAME: &str = "FlatPattern";

// Branch thresholds of the compensation formulas, kept as exact literals so
// the comparisons are bit-exact with the reference behaviour.
/// `1.5707963267948966` — the π/2 branch threshold (the f64 nearest π/2).
#[allow(clippy::approx_constant)]
const BRANCH_QUARTER_PI: f64 = 1.5707963267948966;
/// `3.141592653689793` — the π + 1e-10 upper threshold (spec: the middle
/// branch runs to π + 1e-10).
#[allow(clippy::approx_constant)]
const BRANCH_PI_PLUS_TOL: f64 = 3.141592653689793;
/// `3.141592653589793` — the π the over-π branch subtracts before the tan
/// (the f64 nearest π).
#[allow(clippy::approx_constant)]
const BRANCH_PI: f64 = 3.141592653589793;

// ---------------------------------------------------------------------------
// §16.1 FlatPattern
// ---------------------------------------------------------------------------

/// An edge of a flat pattern's `bendLinesBody` (§16.1): the edge id together
/// with the body it belongs to, so `getBendInfo` can tell an edge of its own
/// bend-lines body from an edge of another body that happens to carry the same
/// numeric id. The flat pattern hands these out ([`FlatPattern::record_bend_line`],
/// [`FlatPattern::add_bend_line_edge`], [`FlatPattern::bend_line_edges`]).
#[derive(Clone, Debug)]
pub struct BendLineEdge {
    body: Rc<()>,
    edge: EdgeId,
}

impl BendLineEdge {
    /// The edge id within its body.
    #[must_use]
    pub const fn edge(&self) -> EdgeId {
        self.edge
    }
}

impl PartialEq for BendLineEdge {
    fn eq(&self, other: &Self) -> bool {
        Rc::ptr_eq(&self.body, &other.body) && self.edge == other.edge
    }
}

/// A flat pattern (§16.1, derives from `Feature`).
///
/// The getters return the stored handles; the reference getters resolve them
/// through the flat-pattern body lookup and fail with the code-2 errors of
/// the module doc when a resolution fails — the resolutions are unmodeled
/// (UNCERTAIN SM-47), and in the standalone model the bodies stay empty until
/// a compute (unmodeled) records them. None of the getters documents ordering
/// or orientation (U-75); §22.1 measures the `sideFaces` order of one fixture
/// (x min, y min, x max, y max) and the `getBendInfo` behavior on solid and
/// cosmetic-bend edges (module doc).
///
/// `FlatPattern` derives from `Feature`, so it inherits `Feature.deleteMe()`,
/// `timelineObject`, health and the other `Feature` members; what those
/// inherited members do for a flat pattern is undocumented (U-49). The
/// inherited members are not modeled here.
#[derive(Clone, Debug)]
pub struct FlatPattern {
    name: String,
    /// `flatBody`: the solid flattened body (§16.1).
    flat_body: Option<BRepBody>,
    /// `bendLinesBody`: a wire body of the bend lines (§16.1).
    bend_lines_body: Option<BRepBody>,
    /// The identity of `bendLinesBody`: every [`BendLineEdge`] of this pattern
    /// carries it.
    bend_lines_identity: Rc<()>,
    /// `extentLinesBody`: a wire body of the bend extent lines (§16.1).
    extent_lines_body: Option<BRepBody>,
    /// `topFace` / `bottomFace`: the "top" face of the flat body (§16.1).
    top_face: Option<FaceId>,
    bottom_face: Option<FaceId>,
    /// `sideFaces`: the faces around the outline that join top and bottom
    /// (§16.1).
    side_faces: Vec<FaceId>,
    /// `foldedBody`: the folded body in the design that this pattern came
    /// from (§16.1).
    folded_body: Option<BRepBody>,
    /// The edges of `bendLinesBody` — `getBendInfo`'s ownership check.
    bend_line_edges: Vec<EdgeId>,
    /// The tagged bend lines: (edge, `isBendUp`, `bendAngle` in radians).
    bend_lines: Vec<(EdgeId, bool, f64)>,
}

impl FlatPattern {
    fn new(name: &str) -> Self {
        Self {
            name: name.to_owned(),
            flat_body: None,
            bend_lines_body: None,
            bend_lines_identity: Rc::new(()),
            extent_lines_body: None,
            top_face: None,
            bottom_face: None,
            side_faces: Vec::new(),
            folded_body: None,
            bend_line_edges: Vec::new(),
            bend_lines: Vec::new(),
        }
    }

    /// The feature name — unmeasured for flat patterns (UNCERTAIN SM-46).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `flatBody` getter (§16.1): the solid flattened body.
    #[must_use]
    pub const fn flat_body(&self) -> Option<&BRepBody> {
        self.flat_body.as_ref()
    }

    /// `bendLinesBody` getter (§16.1): a wire body of the bend lines.
    #[must_use]
    pub const fn bend_lines_body(&self) -> Option<&BRepBody> {
        self.bend_lines_body.as_ref()
    }

    /// The edges of `bendLinesBody`, each carrying the body's identity.
    #[must_use]
    pub fn bend_line_edges(&self) -> Vec<BendLineEdge> {
        self.bend_line_edges
            .iter()
            .map(|&edge| self.bend_line_edge(edge))
            .collect()
    }

    /// `extentLinesBody` getter (§16.1): a wire body of the bend extent
    /// lines.
    #[must_use]
    pub const fn extent_lines_body(&self) -> Option<&BRepBody> {
        self.extent_lines_body.as_ref()
    }

    /// `topFace` getter (§16.1): the "top" face of the flat body.
    #[must_use]
    pub const fn top_face(&self) -> Option<FaceId> {
        self.top_face
    }

    /// `bottomFace` getter (§16.1).
    #[must_use]
    pub const fn bottom_face(&self) -> Option<FaceId> {
        self.bottom_face
    }

    /// `sideFaces` getter (§16.1): the faces around the outline that join
    /// top and bottom. The order is undocumented; one fixture enumerates
    /// x min, y min, x max, y max (U-75, module doc).
    #[must_use]
    pub fn side_faces(&self) -> &[FaceId] {
        &self.side_faces
    }

    /// `foldedBody` getter (§16.1): the folded body in the design that this
    /// pattern came from.
    #[must_use]
    pub const fn folded_body(&self) -> Option<&BRepBody> {
        self.folded_body.as_ref()
    }

    /// `getBendInfo(bendEdge, out isBendUp, out bendAngle)` (§16.1,
    /// non-const): `bendEdge` must be an edge of `bendLinesBody`; `isBendUp`
    /// is true when the bend goes the same way as the bend line's natural
    /// direction; `bendAngle` is in **radians**. Returns `None` (the raw
    /// `false`) when the edge carries no bend tag — what the out-params hold
    /// after that return is unmeasured (U-75); `Some((is_bend_up,
    /// angle_radians))` when it carries one. An edge of another body — another
    /// flat pattern's bend lines included — fails the ownership check even
    /// when its numeric id matches one of this body's edges.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the no-bends or edge-ownership
    /// message (in that order; the null-edge and code-2 failures are at the
    /// module doc).
    pub fn get_bend_info(
        &self,
        edge: &BendLineEdge,
    ) -> Result<Option<(bool, f64)>, SheetMetalError> {
        api(|| {
            if self.bend_lines_body.is_some() && !Rc::ptr_eq(&edge.body, &self.bend_lines_identity)
            {
                return Err(SheetMetalError::BadApi(
                    BEND_EDGE_MUST_BE_FROM_BEND_LINES_BODY_MSG,
                ));
            }
            flat_pattern_get_bend_info(
                self.bend_lines_body.is_some(),
                &self.bend_line_edges,
                &self.bend_lines,
                edge.edge,
            )
        })
    }

    fn bend_line_edge(&self, edge: EdgeId) -> BendLineEdge {
        BendLineEdge {
            body: Rc::clone(&self.bend_lines_identity),
            edge,
        }
    }

    /// Stands in for the compute-time write of a tagged bend line (the
    /// reference path reads the tag stored on the bend-center edge); the
    /// write itself is geometric and unmodeled (UNCERTAIN SM-47). Recording a bend line
    /// implies the compute produced the bend-lines body, so the placeholder
    /// body is materialized here. Returns the recorded edge of the body.
    pub fn record_bend_line(
        &mut self,
        edge: EdgeId,
        is_bend_up: bool,
        angle_radians: f64,
    ) -> BendLineEdge {
        if self.bend_lines_body.is_none() {
            self.bend_lines_body = Some(BRepBody::new_empty());
        }
        self.bend_line_edges.push(edge);
        self.bend_lines.push((edge, is_bend_up, angle_radians));
        self.bend_line_edge(edge)
    }

    /// Stands in for the compute-time record of a bend-lines-body edge that
    /// carries no bend tag — `getBendInfo` then returns `None` for it (the
    /// expected false return, §16.1). Unmodeled geometry (UNCERTAIN SM-47);
    /// as in [`FlatPattern::record_bend_line`], the placeholder bend-lines
    /// body is materialized. Returns the recorded edge of the body.
    pub fn add_bend_line_edge(&mut self, edge: EdgeId) -> BendLineEdge {
        if self.bend_lines_body.is_none() {
            self.bend_lines_body = Some(BRepBody::new_empty());
        }
        self.bend_line_edges.push(edge);
        self.bend_line_edge(edge)
    }
}

// ---------------------------------------------------------------------------
// §16.4 creation
// ---------------------------------------------------------------------------

/// A component's flat-pattern state (§16.4): the component's one flat pattern,
/// if it has one. `Component.createFlatPattern` and `Component.flatPattern`
/// read and write this state, so the one-per-component rule holds whatever the
/// caller passes.
#[derive(Clone, Debug, Default)]
pub struct ComponentFlatPattern {
    flat_pattern: Option<FlatPattern>,
}

impl ComponentFlatPattern {
    /// A component with no flat pattern.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `Component.flatPattern`: the component's flat pattern, null when it has
    /// none.
    #[must_use]
    pub const fn flat_pattern(&self) -> Option<&FlatPattern> {
        self.flat_pattern.as_ref()
    }

    /// The component's flat pattern for the compute stand-ins
    /// ([`FlatPattern::record_bend_line`], [`FlatPattern::add_bend_line_edge`]).
    pub const fn flat_pattern_mut(&mut self) -> Option<&mut FlatPattern> {
        self.flat_pattern.as_mut()
    }

    /// `Component.createFlatPattern(stationaryFace)` (§16.4).
    ///
    /// `stationaryFace` must be a planar face on the top or bottom of a
    /// sheet-metal body owned by this component; it cannot be an edge face,
    /// and that face is placed on the flat pattern's XY plane. The call fails
    /// if the component already has a flat pattern — there is one flat
    /// pattern per component (the `flatPattern` getter the refusal message
    /// points at). The order is null → already-exists → sheet-metal body →
    /// side face; the last two are geometric and unmodeled (UNCERTAIN SM-47).
    /// A failed call changes nothing.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-face or already-exists literal.
    pub fn create_flat_pattern(
        &mut self,
        stationary_face: Option<FaceId>,
    ) -> Result<&mut FlatPattern, SheetMetalError> {
        api(|| create_flat_pattern(stationary_face, self.flat_pattern.as_ref()))?;
        Ok(self
            .flat_pattern
            .insert(FlatPattern::new(DEFAULT_FLAT_PATTERN_NAME)))
    }

    /// Deletes the component's flat pattern (`FlatPattern.deleteMe`, U-49);
    /// returns false when there is none. A new flat pattern can then be
    /// created.
    pub fn delete_flat_pattern(&mut self) -> bool {
        self.flat_pattern.take().is_some()
    }
}

/// The checks of `Component.createFlatPattern(stationaryFace)` (§16.4) against
/// the component's current flat pattern `existing`, in order: null →
/// already-exists → sheet-metal body → side face; the last two are geometric
/// and unmodeled (UNCERTAIN SM-47). [`ComponentFlatPattern::create_flat_pattern`]
/// runs them against the component's state.
fn create_flat_pattern(
    stationary_face: Option<FaceId>,
    existing: Option<&FlatPattern>,
) -> Result<(), SheetMetalError> {
    if stationary_face.is_none() {
        return Err(SheetMetalError::BadApi(
            INVALID_ARGUMENT_STATIONARY_FACE_MSG,
        ));
    }
    if existing.is_some() {
        return Err(SheetMetalError::BadApi(FLAT_PATTERN_ALREADY_EXISTS_MSG));
    }
    // The geometric checks (the face's body must be sheet metal, the face
    // must not be a side face) are unmodeled (UNCERTAIN SM-47).
    Ok(())
}

/// `FlatPatternComponent`'s `createFlatPattern` override (§16.3): the call is
/// rejected outright — "createFlatPattern not allowed for
/// FlatPatternComponent" (code 3). The class has no members of
/// its own; it is the component type that holds the flat-pattern geometry
/// inside a [`FlatPatternProduct`].
///
/// # Errors
/// Always [`SheetMetalError::BadApi`] with the not-allowed literal.
#[must_use]
pub fn create_flat_pattern_on_flat_pattern_component() -> SheetMetalError {
    SheetMetalError::BadApi(CREATE_FLAT_PATTERN_NOT_ALLOWED_MSG)
}

// ---------------------------------------------------------------------------
// §16.2 FlatPatternProduct
// ---------------------------------------------------------------------------

/// A flat-pattern product (§16.2, derives from `Design`): holds the flat
/// pattern this product provides.
#[derive(Clone, Debug)]
pub struct FlatPatternProduct {
    flat_pattern: Option<FlatPattern>,
    deleted: bool,
}

impl FlatPatternProduct {
    /// A product holding `flat_pattern`.
    #[must_use]
    pub const fn new(flat_pattern: FlatPattern) -> Self {
        Self {
            flat_pattern: Some(flat_pattern),
            deleted: false,
        }
    }

    /// `flatPattern()` (§16.2): the flat pattern this product holds.
    #[must_use]
    pub const fn flat_pattern(&self) -> Option<&FlatPattern> {
        self.flat_pattern.as_ref()
    }

    /// `deleteMe()` (§16.2): deletes the product and the flat pattern it
    /// holds. Returns true and drops the held pattern; the product lifecycle
    /// beyond this is U-49 and unmodeled (UNCERTAIN SM-46).
    pub fn delete_me(&mut self) -> bool {
        self.flat_pattern = None;
        self.deleted = true;
        true
    }

    /// Whether [`FlatPatternProduct::delete_me`] has run (test support).
    #[must_use]
    pub const fn is_deleted(&self) -> bool {
        self.deleted
    }
}

// ---------------------------------------------------------------------------
// §16 compute path (the modelable steps)
// ---------------------------------------------------------------------------

/// `getBendInfo`'s validation and result lookup, in order: a null
/// center-lines body reports
/// [`NO_BENDS_FOUND_MSG`]; an edge whose leaf entity is not the bend-lines
/// body reports [`BEND_EDGE_MUST_BE_FROM_BEND_LINES_BODY_MSG`]; otherwise the
/// stored bend tag decides — `Some((is_bend_up, angle_radians))` when the
/// edge carries one, `None` (the API's `false`) when it does not. The null-edge
/// literal and the code-2 resolutions are at the module doc.
pub fn flat_pattern_get_bend_info(
    bend_lines_body_present: bool,
    bend_line_edges: &[EdgeId],
    recorded: &[(EdgeId, bool, f64)],
    edge: EdgeId,
) -> Result<Option<(bool, f64)>, SheetMetalError> {
    if !bend_lines_body_present {
        return Err(SheetMetalError::BadApi(NO_BENDS_FOUND_MSG));
    }
    if !bend_line_edges.contains(&edge) {
        return Err(SheetMetalError::BadApi(
            BEND_EDGE_MUST_BE_FROM_BEND_LINES_BODY_MSG,
        ));
    }
    Ok(recorded
        .iter()
        .find(|(recorded_edge, _, _)| *recorded_edge == edge)
        .map(|(_, is_bend_up, angle_radians)| (*is_bend_up, *angle_radians)))
}

/// The bend allowance of one bend: `bendAngle × (innerRadius + kFactor ×
/// thickness)` (§16: the neutral axis sits at `radius + kFactor × thickness`).
/// §22.1 measures the cylindrical allowance against this model (straight 7
/// plus π/2 × (0.25 + 0.44 × 0.25) = 7.565486677646163 for R = T = 0.25,
/// K = 0.44). The layout is computed per bend independently — no global
/// ordering claim (SM-1); the angle is the swept angle, positive in the
/// layout model.
#[must_use]
pub fn flat_pattern_bend_allowance(
    bend_angle: f64,
    inner_radius: f64,
    k_factor: f64,
    thickness: f64,
) -> f64 {
    bend_angle * (inner_radius + k_factor * thickness)
}

/// The K the Fusion unfold path supplies: the linear K-factor resolver is built
/// from **two copies of the same K** — from one getter of the sheet-metal
/// data's linear unfold-method entity when it exists, otherwise from the
/// rule's `kFactor` (default [`rules::DEFAULT_K_FACTOR`], 0.44, §4.2) — and
/// both kernel hooks receive that same K and return it unchanged: the
/// cylindrical-bend hook (called with radius, thickness and angle) and the
/// ruled-bend hook (non-cylindrical bends such as lofted-flange
/// transitions). The spline factor stored with the rule (0.5) is **not**
/// passed on this path (§16).
#[must_use]
pub fn linear_unfold_k_factor(k_factor: f64) -> f64 {
    k_factor
}

/// The bend allowance from a bend compensation or deduction: the
/// setback term is `S = 2(R + T)` (sign of C chosen by the boolean), and
/// - for θ ≤ π/2 (`1.5707963267948966`): `BA = S·tan(θ/2) ± C`;
/// - for π/2 < θ ≤ π + 1e-10 (`3.141592653689793`): `BA = S ± C`;
/// - above that: `BA = S·tan((θ − π)/2) ± C + S ± C` — C is applied a second
///   time (the tan argument uses the literal `3.141592653589793`).
///
/// There is no fallback (§16).
#[must_use]
pub fn bend_allowance_from_compensation(
    compensation: f64,
    inner_radius: f64,
    thickness: f64,
    bend_angle: f64,
    add_compensation: bool,
) -> f64 {
    let setback = inner_radius + thickness + inner_radius + thickness;
    if bend_angle <= BRANCH_QUARTER_PI {
        let tangent = (bend_angle * 0.5).tan();
        if add_compensation {
            tangent * setback + compensation
        } else {
            tangent * setback - compensation
        }
    } else if BRANCH_PI_PLUS_TOL < bend_angle {
        let tangent = ((bend_angle - BRANCH_PI) * 0.5).tan();
        if add_compensation {
            tangent * setback + compensation + setback + compensation
        } else {
            (tangent * setback - compensation) + (setback - compensation)
        }
    } else if add_compensation {
        setback + compensation
    } else {
        setback - compensation
    }
}

/// The K convention: from a bend allowance BA, inner radius R,
/// thickness T and bend angle θ, `K = (BA/θ − R)/T` — K is the neutral
/// fibre's distance from the **inner** surface as a fraction of T, and θ is
/// the bend angle (the angle swept by the bend, not the included angle)
/// (§16).
#[must_use]
pub fn k_factor_from_bend_allowance(
    bend_allowance: f64,
    bend_angle: f64,
    inner_radius: f64,
    thickness: f64,
) -> f64 {
    (bend_allowance / bend_angle - inner_radius) / thickness
}

/// The custom-equation K conversion, by input kind:
/// - kind 1: the input is a compensation applied with the plus sign of
///   [`bend_allowance_from_compensation`];
/// - kind 2: the same with the minus sign;
/// - kind 3: the input is the bend allowance itself;
/// - kind 4: the input is K and is returned unchanged;
/// - any other kind: [`rules::DEFAULT_K_FACTOR`] (0.44) outright.
///
/// Kinds 1–3 then convert by [`k_factor_from_bend_allowance`] when
/// θ ≥ 1e-10 and T ≥ 1e-10, and fall back to 0.44 otherwise (the measured
/// comparison: `1e-10 <= θ && 1e-10 <= T`; NaN fails both and falls back).
/// The branch associations are reproduced exactly (the reference computes the
/// above-π kind-1 result as `(C + tan·S) + (S + C)`).
#[must_use]
pub fn convert_to_k_factor(
    input_kind: i32,
    value: f64,
    inner_radius: f64,
    thickness: f64,
    bend_angle: f64,
) -> f64 {
    let setback = inner_radius + thickness + inner_radius + thickness;
    let allowance = match input_kind {
        1 => {
            if bend_angle <= BRANCH_QUARTER_PI {
                value + (bend_angle * 0.5).tan() * setback
            } else if bend_angle <= BRANCH_PI_PLUS_TOL {
                setback + value
            } else {
                (value + ((bend_angle - BRANCH_PI) * 0.5).tan() * setback) + (setback + value)
            }
        }
        2 => {
            if bend_angle <= BRANCH_QUARTER_PI {
                (bend_angle * 0.5).tan() * setback - value
            } else if bend_angle <= BRANCH_PI_PLUS_TOL {
                setback - value
            } else {
                ((bend_angle - BRANCH_PI) * 0.5).tan() * setback - value + (setback - value)
            }
        }
        3 => value,
        // Kind 4 returns the given value unchanged as K; any other kind
        // returns the default outright.
        4 => return value,
        _ => return rules::DEFAULT_K_FACTOR,
    };
    if 1e-10 <= bend_angle && 1e-10 <= thickness {
        (allowance / bend_angle - inner_radius) / thickness
    } else {
        rules::DEFAULT_K_FACTOR
    }
}

// ---------------------------------------------------------------------------
// Tests: the component's one-pattern state and the body-qualified bend edges
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::{FeatureErrorCode, clear_last_error, get_last_error};

    #[test]
    fn the_component_holds_one_flat_pattern() {
        let mut component = ComponentFlatPattern::new();
        assert!(component.flat_pattern().is_none());
        let err = component
            .create_flat_pattern(None)
            .expect_err("null stationary face");
        assert_eq!(err.message(), INVALID_ARGUMENT_STATIONARY_FACE_MSG);
        assert!(component.flat_pattern().is_none());

        let pattern = component.create_flat_pattern(Some(FaceId::new(1))).unwrap();
        assert_eq!(pattern.name(), DEFAULT_FLAT_PATTERN_NAME);
        let err = component
            .create_flat_pattern(Some(FaceId::new(2)))
            .expect_err("second flat pattern");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), FLAT_PATTERN_ALREADY_EXISTS_MSG);
        assert!(component.flat_pattern().is_some());

        // After deleting it, the component can create one again.
        assert!(component.delete_flat_pattern());
        assert!(!component.delete_flat_pattern());
        assert!(component.create_flat_pattern(Some(FaceId::new(2))).is_ok());
    }

    #[test]
    fn get_bend_info_refuses_an_edge_of_another_body_with_the_same_id() {
        let mut first = ComponentFlatPattern::new();
        let mut second = ComponentFlatPattern::new();
        let own = first
            .create_flat_pattern(Some(FaceId::new(1)))
            .unwrap()
            .record_bend_line(EdgeId::new(3), true, 1.0);
        let foreign = second
            .create_flat_pattern(Some(FaceId::new(1)))
            .unwrap()
            .record_bend_line(EdgeId::new(3), false, 2.0);
        assert_eq!(own.edge(), foreign.edge());
        assert_ne!(own, foreign);

        let pattern = first.flat_pattern().unwrap();
        assert_eq!(pattern.get_bend_info(&own).unwrap(), Some((true, 1.0)));
        clear_last_error();
        let err = pattern
            .get_bend_info(&foreign)
            .expect_err("edge of another body");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), BEND_EDGE_MUST_BE_FROM_BEND_LINES_BODY_MSG);
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            get_last_error().message(),
            BEND_EDGE_MUST_BE_FROM_BEND_LINES_BODY_MSG
        );
        assert_eq!(pattern.bend_line_edges(), vec![own]);
    }

    #[test]
    fn get_bend_info_without_bend_lines_reports_no_bends() {
        let mut first = ComponentFlatPattern::new();
        let mut second = ComponentFlatPattern::new();
        first.create_flat_pattern(Some(FaceId::new(1))).unwrap();
        let foreign = second
            .create_flat_pattern(Some(FaceId::new(1)))
            .unwrap()
            .add_bend_line_edge(EdgeId::new(1));
        let err = first
            .flat_pattern()
            .unwrap()
            .get_bend_info(&foreign)
            .expect_err("no bend lines");
        assert_eq!(err.message(), NO_BENDS_FOUND_MSG);
        assert_eq!(
            second.flat_pattern().unwrap().get_bend_info(&foreign),
            Ok(None)
        );
    }
}
