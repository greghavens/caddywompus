//! §16 Flat pattern.
//!
//! The flat pattern lays a sheet-metal body flat on the XY plane; the API
//! surface (§16 tables): [`FlatPattern`] (`flatBody`, `bendLinesBody`,
//! `extentLinesBody`, `topFace`, `bottomFace`, `sideFaces`, `foldedBody`,
//! `getBendInfo`), [`FlatPatternProduct`] (`flatPattern`, `deleteMe`) and
//! [`create_flat_pattern`] (`Component.createFlatPattern(stationaryFace)`,
//! §16.4 — one flat pattern per component; the `FlatPatternComponent`
//! rejection is [`create_flat_pattern_on_flat_pattern_component`]).
//!
//! Verified literals (FusionXLayer10, `strings.txt`):
//!
//! - [`create_flat_pattern`] (`1801fc030`, `ComponentImp::createFlatPattern_raw`):
//!   "Invalid argument stationaryFace" (`0x765`, code 3), "Flat pattern already
//!   exists for component, you may want to use flatPattern instead of
//!   createFlatPattern" (`0x76b`, code 3), "Body of selected face is not
//!   sheetmetal type" (`0x771`, code 3), "stationaryFace is not valid, a side
//!   face may have been selected." (`0x778`, code 3). The verified order runs
//!   null → already-exists → sheet-metal-body → side-face; the geometric
//!   checks are unmodeled (UNCERTAIN SM-47). The operation text is "create
//!   flat pattern"; the internal resolutions throw the code-2 literals `pComp`
//!   (`0x767`), `smData` (`0x774`), `pCreateFlatPatternReq` (`0x77d`),
//!   `pComputeRequest1` (`0x788`) and `pCreateFlatPatternReq->flatPatternFeature()`
//!   (`0x789`).
//! - FlatPatternComponent's override (`1807106c0`): "createFlatPattern not
//!   allowed for FlatPatternComponent" (`0x54`, code 3) — a standalone
//!   rejection ([`create_flat_pattern_on_flat_pattern_component`]).
//! - [`FlatPattern::get_bend_info`] (`getBendInfo_raw`,
//!   `18070f...`, `XLayerFlatPattern.cpp`): "Invalid input bendEdge" (`0x126`,
//!   code 3 — null edge, unrepresentable here), "No bends found in
//!   flatpattern" (`0x12c`, code 3 — the center-lines body is null), "bendEdge
//!   must be from flat pattern bendLinesBody" (`0x130`, code 3 — the edge's
//!   leaf entity is not the bend-lines body), "InternalValidationError : pEdge"
//!   (`0x132`, code 2) and the code-2
//!   `SheetMetalUtil::getFlatPatternBodies(dcFeature()->asset(), rFlatBody,
//!   rCenterLinesBody, rExtentLinesBody)` (`0x12a`). The bool result is
//!   `Na::SheetMetal::DrawingUtil::readBendCenterEdgeTag`'s — the edge's
//!   stored bend tag (geometric, unmodeled); the out-params `isBendUp` and
//!   `bendAngle` (radians) are written by that read (U-75: their contents
//!   after a false return are unmeasured).
//! - the body/face getters resolve through the same
//!   `getFlatPatternBodies` (code 2, `0x12a`); `topFace`/`bottomFace`
//!   additionally carry the code-2 chain `alignFace` (`0x9c`),
//!   `dcSheetMetalData` (`0xa1`), `sheetMetalData` (`0xa3`), `oppFace`
//!   (`0xa8`), `rFlatBody` (`0xaa`), `xlBody` (`0xac`), `res` (`0xae`);
//!   `foldedBody` carries `pWMAssetAdapter` (`0x10a`), `rWMComp` (`0x10c`),
//!   `sourceComp` (`0x10e`), `compBodies` (`0x111`), `body` (`0x113`), `res`
//!   (`0x116`). The typed getters return the stored handles; the resolutions
//!   are unmodeled (UNCERTAIN SM-47).
//!
//! §16 math (the K convention fixed by round 3b): the neutral axis sits at
//! `radius + kFactor × thickness`, so one bend's allowance is
//! `angle × (radius + kFactor × thickness)` ([`flat_pattern_bend_allowance`];
//! §22.1 measures the cylindrical allowance against it: straight 7 plus
//! π/2 × (0.25 + 0.44 × 0.25) = 7.565486677646163). The K supply is
//! [`linear_unfold_k_factor`]: `Na::SheetMetalData::createUnfoldMethodForCompute`
//! (`1813a1860`) builds the resolver as a `NaLinearKFactorResolver` from **two
//! copies of the same K** — from one getter of the linear unfold-method
//! entity when it exists, otherwise from the rule's `kFactor` (default
//! [`rules::DEFAULT_K_FACTOR`], 0.44) — and both hooks (`k_factor` for
//! cylindrical bends, called with radius, thickness and angle;
//! `k_factor_ruled` for ruled, non-cylindrical bends such as lofted-flange
//! transitions) receive the same K and return it unchanged; the spline factor
//! (0.5) is not passed on this path. The toolkit's inverse conventions:
//! K = (BA/θ − R)/T ([`k_factor_from_bend_allowance`]), compensation/deduction
//! → BA with setback S = 2(R + T) ([`bend_allowance_from_compensation`]) and
//! the custom-equation conversion ([`convert_to_k_factor`]).
//!
//! §16.4 lifecycle: flat patterns are brought up to date as a tail step of
//! model compute (`Na::ComputeRequest::onPostExecute`, `1816270c0`, when the
//! flat-update flag — byte `+0xd1` — is set and the request is not
//! direct-modeling; `SheetMetalUtil::getAllOutOfDateFlats`, `181d63910`;
//! `Na::UpdateFlatPatternRequest::onExecute`, `181918e80`, with the
//! `FlatPatternUpdateNULLAsset` / `FlatPatternUpdateInvalidAsset` /
//! `FlatPatternUpdateNULLDocument` / `FlatPatternUpdateNULLSourceComponent` /
//! `FlatPatternUpdateNULLWorkingComponent` failures). The update mechanism,
//! the save recompute (`ErrorsInFlatDuringSaveMain`), the update commands
//! (`UpdateFlatPatternCommand`, `UpdateAllFlatPatternsCommand`,
//! `UpdateFlatPatternFromMainDesignCommand` — no API member corresponds) and
//! the timeline behavior (U-49) are unmodeled (UNCERTAIN SM-46). Creation goes
//! through `Na::CreateFlatPatternRequest` (`onExecute`, `1818f4100`;
//! `createParametricFeatures`, `1818f2580`) with the design-capture classes
//! `Na::DesignCapture::DcFlatPatternFeature::compute` (`180ac8ca0`) and
//! `DcFlatPatternAlignFeature`. The compute failures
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

use cw_brep::BRepBody;
use cw_topology::{EdgeId, FaceId};

use crate::error::SheetMetalError;
use crate::rules;

/// `1801fc030` line `0x765`: the null-stationary-face literal of
/// `createFlatPattern_raw`.
const INVALID_ARGUMENT_STATIONARY_FACE_MSG: &str = "Invalid argument stationaryFace";
/// `1801fc030` line `0x76b`: the one-per-component refusal (code 3; the raw
/// component API also exposes a `flatPattern` getter the message points at).
const FLAT_PATTERN_ALREADY_EXISTS_MSG: &str = "Flat pattern already exists for component, you may want to use flatPattern instead of createFlatPattern";
/// `1801fc030` line `0x771`: the body-type refusal (geometric; `BRepBody.isSheetMetal`
/// tells whether a body can be flattened, §16.4 — unmodeled).
#[allow(dead_code)]
const BODY_NOT_SHEETMETAL_MSG: &str = "Body of selected face is not sheetmetal type";
/// `1801fc030` line `0x778`: the side-face refusal (geometric, unmodeled).
#[allow(dead_code)]
const STATIONARY_FACE_NOT_VALID_MSG: &str =
    "stationaryFace is not valid, a side face may have been selected.";
/// `1807106c0` line `0x54`: FlatPatternComponent's create refusal.
const CREATE_FLAT_PATTERN_NOT_ALLOWED_MSG: &str =
    "createFlatPattern not allowed for FlatPatternComponent";
/// `getBendInfo_raw` line `0x126`: the null-edge literal (unrepresentable in
/// the typed model).
#[allow(dead_code)]
const INVALID_INPUT_BEND_EDGE_MSG: &str = "Invalid input bendEdge";
/// `getBendInfo_raw` line `0x12c`: the null-center-lines-body literal.
const NO_BENDS_FOUND_MSG: &str = "No bends found in flatpattern";
/// `getBendInfo_raw` line `0x130`: the edge-ownership literal (the edge's
/// leaf entity must be the bend-lines body).
const BEND_EDGE_MUST_BE_FROM_BEND_LINES_BODY_MSG: &str =
    "bendEdge must be from flat pattern bendLinesBody";
/// The default flat-pattern name the model applies — unmeasured (UNCERTAIN
/// SM-46).
const DEFAULT_FLAT_PATTERN_NAME: &str = "FlatPattern";

// Branch thresholds of the compensation formulas, reproduced verbatim from
// the decompiles (`1800ce1b0`, `1800ce8d0`); the literals are kept as-is so
// the comparisons are bit-exact with the toolkit.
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

/// A flat pattern (§16.1, derives from `Feature`).
///
/// The getters return the stored handles; the raw getters resolve them through
/// `Na::SheetMetalUtil::getFlatPatternBodies` and throw the code-2 literals at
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
    /// angle_radians))` when it carries one.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the no-bends or edge-ownership
    /// literal (verified order; the null-edge and code-2 literals are at the
    /// module doc).
    pub fn get_bend_info(&self, edge: EdgeId) -> Result<Option<(bool, f64)>, SheetMetalError> {
        flat_pattern_get_bend_info(
            self.bend_lines_body.is_some(),
            &self.bend_line_edges,
            &self.bend_lines,
            edge,
        )
    }

    /// Stands in for the compute-time write of a tagged bend line (the raw
    /// path reads the tag via
    /// `Na::SheetMetal::DrawingUtil::readBendCenterEdgeTag`); the write itself
    /// is geometric and unmodeled (UNCERTAIN SM-47). Recording a bend line
    /// implies the compute produced the bend-lines body, so the placeholder
    /// body is materialized here.
    pub fn record_bend_line(&mut self, edge: EdgeId, is_bend_up: bool, angle_radians: f64) {
        if self.bend_lines_body.is_none() {
            self.bend_lines_body = Some(BRepBody::new_empty());
        }
        self.bend_line_edges.push(edge);
        self.bend_lines.push((edge, is_bend_up, angle_radians));
    }

    /// Stands in for the compute-time record of a bend-lines-body edge that
    /// carries no bend tag — `getBendInfo` then returns `None` for it (the
    /// expected false return, §16.1). Unmodeled geometry (UNCERTAIN SM-47);
    /// as in [`FlatPattern::record_bend_line`], the placeholder bend-lines
    /// body is materialized.
    pub fn add_bend_line_edge(&mut self, edge: EdgeId) {
        if self.bend_lines_body.is_none() {
            self.bend_lines_body = Some(BRepBody::new_empty());
        }
        self.bend_line_edges.push(edge);
    }
}

// ---------------------------------------------------------------------------
// §16.4 creation
// ---------------------------------------------------------------------------

/// `Component.createFlatPattern(stationaryFace)` (§16.4).
///
/// `stationaryFace` must be a planar face on the top or bottom of a
/// sheet-metal body owned by this component; it cannot be an edge face, and
/// that face is placed on the flat pattern's XY plane. The call fails if the
/// component already has a flat pattern — there is one flat pattern per
/// component (`existing` models the component's current flat pattern, the
/// `flatPattern` getter the refusal message points at). The verified order is
/// null → already-exists → sheet-metal body (`0x771`) → side face (`0x778`);
/// the last two are geometric and unmodeled (UNCERTAIN SM-47).
///
/// # Errors
/// [`SheetMetalError::BadApi`] with the null-face or already-exists literal.
pub fn create_flat_pattern(
    stationary_face: Option<FaceId>,
    existing: Option<&FlatPattern>,
) -> Result<FlatPattern, SheetMetalError> {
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
    Ok(FlatPattern::new(DEFAULT_FLAT_PATTERN_NAME))
}

/// `FlatPatternComponent`'s `createFlatPattern` override (§16.3): the call is
/// rejected outright — "createFlatPattern not allowed for
/// FlatPatternComponent" (`1807106c0`, code 3). The class has no members of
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

/// `getBendInfo`'s validation and result lookup, in the verified order
/// (`getBendInfo_raw`): a null center-lines body reports
/// [`NO_BENDS_FOUND_MSG`]; an edge whose leaf entity is not the bend-lines
/// body reports [`BEND_EDGE_MUST_BE_FROM_BEND_LINES_BODY_MSG`]; otherwise the
/// stored bend tag decides — `Some((is_bend_up, angle_radians))` when the
/// edge carries one, `None` (the raw `false`) when it does not. The null-edge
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

/// The K the Fusion unfold path supplies: `NaLinearKFactorResolver` is built
/// from **two copies of the same K** — from one getter of the sheet-metal
/// data's linear unfold-method entity when it exists, otherwise from the
/// rule's `kFactor` (default [`rules::DEFAULT_K_FACTOR`], 0.44, §4.2) — and
/// both kernel hooks receive that same K and return it unchanged: `k_factor`
/// (cylindrical bends, called with radius, thickness and angle) and
/// `k_factor_ruled` (ruled, non-cylindrical bends such as lofted-flange
/// transitions). The spline factor stored with the rule (0.5) is **not**
/// passed on this path (§16, round 3b).
#[must_use]
pub fn linear_unfold_k_factor(k_factor: f64) -> f64 {
    k_factor
}

/// The toolkit's bend allowance from a bend compensation or deduction: the
/// setback term is `S = 2(R + T)` (`bendAllowanceFromCompensation`,
/// `1800ce1b0`, sign of C chosen by the boolean), and
/// - for θ ≤ π/2 (`1.5707963267948966`): `BA = S·tan(θ/2) ± C`;
/// - for π/2 < θ ≤ π + 1e-10 (`3.141592653689793`): `BA = S ± C`;
/// - above that: `BA = S·tan((θ − π)/2) ± C + S ± C` — C is applied a second
///   time (the tan argument uses the literal `3.141592653589793`).
///
/// There is no fallback (§16, round 3b).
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

/// The toolkit's convention fix: from a bend allowance BA, inner radius R,
/// thickness T and bend angle θ, `K = (BA/θ − R)/T` — K is the neutral
/// fibre's distance from the **inner** surface as a fraction of T, and θ is
/// the bend angle (the angle swept by the bend, not the included angle)
/// (§16, round 3b).
#[must_use]
pub fn k_factor_from_bend_allowance(
    bend_allowance: f64,
    bend_angle: f64,
    inner_radius: f64,
    thickness: f64,
) -> f64 {
    (bend_allowance / bend_angle - inner_radius) / thickness
}

/// The custom-equation K conversion (`ST::CustomEquationData::convertToKFactor`,
/// `1800ce8d0`), by input kind:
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
/// The branch associations are reproduced verbatim (`1800ce8d0` computes the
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
