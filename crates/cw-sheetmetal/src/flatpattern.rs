//! §16 Flat pattern.
//!
//! A flat pattern lays a sheet-metal body flat on the XY plane. The API surface (§16
//! tables): [`FlatPattern`] (`flatBody`, `bendLinesBody`, `extentLinesBody`, `topFace`,
//! `bottomFace`, `sideFaces`, `foldedBody`, `getBendInfo`), [`FlatPatternProduct`]
//! (`flatPattern`, `deleteMe`) and [`ComponentFlatPattern`]
//! (`Component.createFlatPattern(stationaryFace)` and `Component.flatPattern`, §16.4 — one
//! flat pattern per component, held in the component's state). A flat-pattern component
//! refuses to make one of its own ([`create_flat_pattern_on_flat_pattern_component`]).
//!
//! **Layout.** Creating a flat pattern flattens every bend of the stationary face's body,
//! keeping the stationary face's piece in place, and then places the result so that the
//! stationary face's side (the *front*) lies on the XY plane facing +Z, the sheet filling
//! `−T ≤ z ≤ 0`. Within that plane the flat is aligned to one edge: on the largest front
//! face (by the area of its bounding box when it faces along a coordinate axis) the
//! longest straight edge, taken in loop order; its start is the origin and its direction
//! the X axis. Each bend's allowance is `θ × (R + K × T)` ([`flat_pattern_bend_allowance`]):
//! the measured one-bend sheet (R = T = 0.25, K = 0.44, legs of 5.5 and 1.5) is
//! 7.565486677646163 long.
//!
//! **Lines.** `bendLinesBody` holds the centre line of every bend on the front (z = 0)
//! and on the back (z = −T), the front one first; `extentLinesBody` holds the lines where
//! each bend zone starts and ends, on the front and then on the back. `getBendInfo` on a
//! bend line reports whether the bend rises toward +Z (its inner side is the front) and the
//! angle the bend sweeps.
//!
//! **Failures.** [`ComponentFlatPattern::create_flat_pattern`] fails with code 3, in this
//! order, for no stationary face, a component that already has a flat pattern, a face on
//! no sheet-metal body of the component, and a face that is not a flat face of the sheet
//! (a side face or a bend wall). [`FlatPattern::get_bend_info`] fails with code 3 when the
//! pattern has no bends and when the edge is not one of the pattern's bend lines.
//!
//! **K factor.** [`linear_unfold_k_factor`] is the K the flattening uses: the rule's
//! `kFactor` (default [`rules::DEFAULT_K_FACTOR`], 0.44), the same for cylindrical bends
//! and for ruled bends such as lofted-flange transitions. The inverse conventions:
//! K = (BA/θ − R)/T ([`k_factor_from_bend_allowance`]), compensation or deduction → BA
//! with setback S = 2(R + T) ([`bend_allowance_from_compensation`]) and the
//! custom-equation conversion ([`convert_to_k_factor`]).

use std::rc::Rc;

use cw_brep::{BRepBody, TemporaryBRepManager};
use cw_geom::{Curve3D, Line3D};
use cw_math::Point3;
use cw_topology::{EdgeId, FaceId};

use crate::body::{FaceKind, FaceRef};
use crate::cosmetic_bend::CosmeticBendFeatures;
use crate::error::SheetMetalError;
use crate::geometry::{FlatBendLine, FlatLayout, FlatLine, flat_layout};
use crate::rules;
use crate::timeline::{NameClass, Timeline};
use crate::value::api;

/// The null-stationary-face message of `createFlatPattern`.
const INVALID_ARGUMENT_STATIONARY_FACE_MSG: &str = "a flat pattern needs a stationary face";
/// The one-per-component refusal (the component's `flatPattern` getter reads the pattern
/// that exists).
const FLAT_PATTERN_ALREADY_EXISTS_MSG: &str =
    "the component already has a flat pattern; read it instead of creating another";
/// A stationary face that lies on no sheet-metal body of the component.
const BODY_NOT_SHEETMETAL_MSG: &str = "the stationary face does not lie on a sheet-metal body";
/// A stationary face that is not a flat face of the sheet.
const STATIONARY_FACE_NOT_VALID_MSG: &str =
    "the stationary face must be a flat face of the sheet, not a side face";
/// The flat-pattern component's create refusal.
const CREATE_FLAT_PATTERN_NOT_ALLOWED_MSG: &str =
    "a flat-pattern component cannot make a flat pattern of its own";
/// `getBendInfo` on a flat pattern without bends.
const NO_BENDS_FOUND_MSG: &str = "the flat pattern has no bends";
/// `getBendInfo` with an edge that is not one of the pattern's bend lines.
const BEND_EDGE_MUST_BE_FROM_BEND_LINES_BODY_MSG: &str =
    "the edge is not one of this flat pattern's bend lines";
/// The base word of a flat pattern's name; flat patterns are numbered on their own
/// counter from 1, and the name cannot be changed.
const DEFAULT_FLAT_PATTERN_NAME: &str = "FlatPattern";

// Branch thresholds of the compensation formulas, kept as exact literals so the
// comparisons are bit-exact.
/// `1.5707963267948966` — the π/2 branch threshold (the f64 nearest π/2).
#[allow(clippy::approx_constant)]
const BRANCH_QUARTER_PI: f64 = 1.5707963267948966;
/// `3.141592653689793` — the π + 1e-10 upper threshold (the middle branch runs to
/// π + 1e-10).
#[allow(clippy::approx_constant)]
const BRANCH_PI_PLUS_TOL: f64 = 3.141592653689793;
/// `3.141592653589793` — the π the over-π branch subtracts before the tan (the f64
/// nearest π).
#[allow(clippy::approx_constant)]
const BRANCH_PI: f64 = 3.141592653589793;

// ---------------------------------------------------------------------------
// §16.1 FlatPattern
// ---------------------------------------------------------------------------

/// An edge of one of a flat pattern's bodies: the edge id together with the body it
/// belongs to, so `getBendInfo` can tell an edge of its own bend-lines body from an edge of
/// any other body — the flat solid, or another pattern's bend lines — that happens to carry
/// the same numeric id.
#[derive(Clone, Debug)]
pub struct FlatPatternEdge {
    body: Rc<()>,
    edge: EdgeId,
}

impl FlatPatternEdge {
    /// The edge id within its body.
    #[must_use]
    pub const fn edge(&self) -> EdgeId {
        self.edge
    }
}

impl PartialEq for FlatPatternEdge {
    fn eq(&self, other: &Self) -> bool {
        Rc::ptr_eq(&self.body, &other.body) && self.edge == other.edge
    }
}

/// A wire body of straight lines, its edges in line order.
fn line_body(lines: &[FlatLine]) -> Result<BRepBody, SheetMetalError> {
    let curves: Vec<Curve3D> = lines
        .iter()
        .map(|[a, b]| {
            Line3D::create(Point3::new(a[0], a[1], a[2]), Point3::new(b[0], b[1], b[2]))
                .map(Curve3D::Line)
                .map_err(|_| SheetMetalError::Compute(crate::error::failure::FLAT_NOT_SOLVED))
        })
        .collect::<Result<_, _>>()?;
    TemporaryBRepManager::get()
        .create_wire_from_curves(&curves, true)
        .map(|(body, _)| body)
        .map_err(|_| SheetMetalError::Compute(crate::error::failure::FLAT_NOT_SOLVED))
}

/// A flat pattern (§16.1): the flattened solid of one sheet-metal body, its bend lines
/// and bend extent lines, and the folded body it came from.
#[derive(Clone, Debug)]
pub struct FlatPattern {
    name: String,
    /// The face that stayed put.
    stationary_face: FaceRef,
    /// The flattened body and its lines.
    layout: Rc<FlatLayout>,
    /// The identity of the flat solid's edges.
    flat_identity: Rc<()>,
    /// The identity of `bendLinesBody`: every bend-line edge of this pattern carries it.
    bend_lines_identity: Rc<()>,
    /// The flat pattern's own timeline (its product's design): the cosmetic bends.
    timeline: Timeline,
    /// The cosmetic bends laid on the flat (§14).
    cosmetic_bends: CosmeticBendFeatures,
    /// `extentLinesBody`: `None` when the body has no bends.
    extent_lines_body: Option<BRepBody>,
    /// `foldedBody`: the body the pattern was made from, as it was then.
    folded_body: BRepBody,
}

impl FlatPattern {
    /// Lays the body of `stationary_face` (found among `timeline`'s bodies) flat.
    fn compute(timeline: &Timeline, stationary_face: FaceRef) -> Result<Self, SheetMetalError> {
        let source = timeline
            .with_bodies(|bodies| bodies.body_of_face(stationary_face).cloned())
            .ok_or(SheetMetalError::BadApi(BODY_NOT_SHEETMETAL_MSG))?;
        if !matches!(
            source.face_kind(stationary_face),
            Some(FaceKind::Reference | FaceKind::Opposite)
        ) {
            return Err(SheetMetalError::BadApi(STATIONARY_FACE_NOT_VALID_MSG));
        }
        let layout = Rc::new(flat_layout(&source, stationary_face)?);
        let extent_lines_body = if layout.extent_lines.is_empty() {
            None
        } else {
            Some(line_body(&layout.extent_lines)?)
        };
        let flat_timeline = Timeline::new();
        let cosmetic_bends = CosmeticBendFeatures::new(Rc::clone(&layout), flat_timeline.clone());
        let number = timeline.take_name_number(NameClass::FlatPattern);
        Ok(Self {
            name: format!("{DEFAULT_FLAT_PATTERN_NAME}{number}"),
            stationary_face,
            layout,
            flat_identity: Rc::new(()),
            bend_lines_identity: Rc::new(()),
            timeline: flat_timeline,
            cosmetic_bends,
            extent_lines_body,
            folded_body: source.brep().clone(),
        })
    }

    /// The feature name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The face the pattern was laid flat about.
    #[must_use]
    pub const fn stationary_face(&self) -> FaceRef {
        self.stationary_face
    }

    /// `flatBody` getter (§16.1): the flattened solid, on the XY plane with its top face
    /// on z = 0.
    #[must_use]
    pub fn flat_body(&self) -> &BRepBody {
        self.layout.body.brep()
    }

    /// The edges of `flatBody`, each carrying the flat solid's identity.
    #[must_use]
    pub fn flat_body_edges(&self) -> Vec<FlatPatternEdge> {
        self.layout
            .body
            .brep()
            .edges()
            .into_iter()
            .map(|edge| FlatPatternEdge {
                body: Rc::clone(&self.flat_identity),
                edge,
            })
            .collect()
    }

    /// The bend lines the pattern shows, in `bendLinesBody` order (measured): while a
    /// cosmetic bend (§14) is laid on the flat and computes, only the **last** such bend in
    /// timeline order shows — its line on the top face, then the one on the bottom face —
    /// in place of the sheet's own bends; otherwise every bend of the sheet shows, per bend
    /// the line on the top face, then the one on the bottom face.
    pub(crate) fn shown_bend_lines(&self) -> Vec<FlatBendLine> {
        match self.cosmetic_bends.lines().last() {
            Some(cosmetic) => [cosmetic.top, cosmetic.bottom]
                .into_iter()
                .map(|line| FlatBendLine {
                    line,
                    is_bend_up: cosmetic.is_direction_up,
                    angle: cosmetic.angle,
                })
                .collect(),
            None => self.layout.bend_lines.clone(),
        }
    }

    /// `bendLinesBody` getter (§16.1): a wire body of the bend centre lines (see
    /// `shown_bend_lines` for the order). `None` without bends.
    #[must_use]
    pub fn bend_lines_body(&self) -> Option<BRepBody> {
        let lines: Vec<FlatLine> = self.shown_bend_lines().iter().map(|l| l.line).collect();
        if lines.is_empty() {
            return None;
        }
        line_body(&lines).ok()
    }

    /// The edges of `bendLinesBody`, in line order, each carrying the body's identity.
    #[must_use]
    pub fn bend_line_edges(&self) -> Vec<FlatPatternEdge> {
        self.bend_lines_body()
            .iter()
            .flat_map(BRepBody::edges)
            .map(|edge| FlatPatternEdge {
                body: Rc::clone(&self.bend_lines_identity),
                edge,
            })
            .collect()
    }

    /// The flat pattern's own timeline: the timeline of its product's design, which holds
    /// the cosmetic bends.
    #[must_use]
    pub fn timeline(&self) -> Timeline {
        self.timeline.clone()
    }

    /// The cosmetic bends of the flat pattern (§14): the collection of its flat-pattern
    /// component.
    #[must_use]
    pub fn cosmetic_bend_features(&self) -> CosmeticBendFeatures {
        self.cosmetic_bends.clone()
    }

    /// `extentLinesBody` getter (§16.1): a wire body of the lines where each bend zone
    /// starts and ends — per bend on the top face, then on the bottom face. `None`
    /// without bends.
    #[must_use]
    pub const fn extent_lines_body(&self) -> Option<&BRepBody> {
        self.extent_lines_body.as_ref()
    }

    /// `topFace` getter (§16.1): the face of `flatBody` on z = 0, facing +Z — the
    /// stationary face's own face, flattened.
    #[must_use]
    pub fn top_face(&self) -> FaceId {
        self.layout.front.face()
    }

    /// `bottomFace` getter (§16.1): the face of `flatBody` on z = −T, facing −Z.
    #[must_use]
    pub fn bottom_face(&self) -> FaceId {
        self.layout.back.face()
    }

    /// `sideFaces` getter (§16.1): the faces of `flatBody` around the outline that join
    /// top and bottom, in the order the outline of the top face reaches them — starting
    /// with the newest material's outline (for the measured one-flange sheet: x min,
    /// y min, x max, y max).
    #[must_use]
    pub fn side_faces(&self) -> Vec<FaceId> {
        self.layout.sides.iter().map(|f| f.face()).collect()
    }

    /// `foldedBody` getter (§16.1): the folded body the pattern was made from.
    #[must_use]
    pub const fn folded_body(&self) -> &BRepBody {
        &self.folded_body
    }

    /// `getBendInfo(bendEdge, out isBendUp, out bendAngle)` (§16.1): for a line of
    /// `bendLinesBody`, whether the bend rises toward +Z of the flat (its inner side is the
    /// top face) and the angle it sweeps, in radians. The two lines of one bend report the
    /// same values. Returns `Some((is_bend_up, angle))`; the API's `false` return is `None`.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] (code 3) when the pattern has no bends, then when the
    /// edge is not one of its bend lines (an edge of the flat solid, or of another
    /// pattern, included).
    pub fn get_bend_info(
        &self,
        edge: &FlatPatternEdge,
    ) -> Result<Option<(bool, f64)>, SheetMetalError> {
        api(|| {
            let lines = self.shown_bend_lines();
            if lines.is_empty() {
                return Err(SheetMetalError::BadApi(NO_BENDS_FOUND_MSG));
            }
            if !Rc::ptr_eq(&edge.body, &self.bend_lines_identity) {
                return Err(SheetMetalError::BadApi(
                    BEND_EDGE_MUST_BE_FROM_BEND_LINES_BODY_MSG,
                ));
            }
            let index = edge.edge.index() as usize;
            let line = lines.get(index).ok_or(SheetMetalError::BadApi(
                BEND_EDGE_MUST_BE_FROM_BEND_LINES_BODY_MSG,
            ))?;
            Ok(Some((line.is_bend_up, line.angle)))
        })
    }
}

// ---------------------------------------------------------------------------
// §16.4 creation
// ---------------------------------------------------------------------------

/// A component's flat-pattern state (§16.4): the bodies of the component (its timeline)
/// and its one flat pattern, if it has one. `Component.createFlatPattern` and
/// `Component.flatPattern` read and write this state, so the one-per-component rule holds
/// whatever the caller passes.
#[derive(Clone, Debug, Default)]
pub struct ComponentFlatPattern {
    timeline: Timeline,
    flat_pattern: Option<FlatPattern>,
}

impl ComponentFlatPattern {
    /// The flat-pattern state of a component whose bodies are `timeline`'s.
    #[must_use]
    pub fn with_timeline(timeline: &Timeline) -> Self {
        Self {
            timeline: timeline.clone(),
            flat_pattern: None,
        }
    }

    /// `Component.flatPattern`: the component's flat pattern, null when it has none.
    #[must_use]
    pub const fn flat_pattern(&self) -> Option<&FlatPattern> {
        self.flat_pattern.as_ref()
    }

    /// `Component.createFlatPattern(stationaryFace)` (§16.4): lays the stationary face's
    /// body flat (module doc). A failed call changes nothing.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] (code 3), in order: no stationary face; the component
    /// already has a flat pattern; the face lies on no sheet-metal body of the component;
    /// the face is not a flat face of the sheet (a side face or a bend wall).
    /// [`SheetMetalError::Compute`] when the body cannot be laid flat.
    pub fn create_flat_pattern(
        &mut self,
        stationary_face: Option<FaceRef>,
    ) -> Result<&FlatPattern, SheetMetalError> {
        let pattern = api(|| {
            let face = stationary_face.ok_or(SheetMetalError::BadApi(
                INVALID_ARGUMENT_STATIONARY_FACE_MSG,
            ))?;
            if self.flat_pattern.is_some() {
                return Err(SheetMetalError::BadApi(FLAT_PATTERN_ALREADY_EXISTS_MSG));
            }
            FlatPattern::compute(&self.timeline, face)
        })?;
        Ok(self.flat_pattern.insert(pattern))
    }

    /// Deletes the component's flat pattern (`FlatPattern.deleteMe`); returns false when
    /// there is none. A new flat pattern can then be created.
    pub fn delete_flat_pattern(&mut self) -> bool {
        self.flat_pattern.take().is_some()
    }
}

/// `FlatPatternComponent`'s `createFlatPattern` (§16.3): the call is refused outright
/// (code 3). The class has no members of its own; it is the component type that holds
/// the flat-pattern geometry inside a [`FlatPatternProduct`].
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
    /// holds. Returns true and drops the held pattern.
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
// §16 bend allowance and K factor
// ---------------------------------------------------------------------------

/// The bend allowance of one bend: `bendAngle × (innerRadius + kFactor × thickness)` —
/// the length of the neutral fibre, which sits `kFactor × thickness` out from the inner
/// face (§16). For R = T = 0.25 and K = 0.44 a quarter turn adds 0.5654866776461628.
#[must_use]
pub fn flat_pattern_bend_allowance(
    bend_angle: f64,
    inner_radius: f64,
    k_factor: f64,
    thickness: f64,
) -> f64 {
    bend_angle * (inner_radius + k_factor * thickness)
}

/// The K factor flattening uses: the rule's `kFactor` (default
/// [`rules::DEFAULT_K_FACTOR`], 0.44, §4.2), the same for cylindrical bends and for ruled
/// bends such as lofted-flange transitions. The rule's spline factor (0.5) plays no part
/// (§16).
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
/// θ ≥ 1e-10 and T ≥ 1e-10, and fall back to 0.44 otherwise (the test is
/// `1e-10 <= θ && 1e-10 <= T`, so NaN fails it and falls back).
/// The sums are grouped as written (the above-π kind-1 result is
/// `(C + tan·S) + (S + C)`), so the rounding is that of this order.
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
// Tests: the measured one-bend sheet laid flat, and the creation and bend-line checks
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::BendPositionTypes;
    use crate::flanges::{FlangeFeatureInput, FlangeFeatures};
    use crate::testing::{faces_of, far_bottom_edge, flanged_plate, loose_face, plate, top_face};
    use cw_features::{FeatureErrorCode, ValueInput, clear_last_error, get_last_error};
    use std::f64::consts::FRAC_PI_2;

    /// The measured sheet: the plate with a Legacy-position edge flange of distance 2 on
    /// its far bottom edge (bounds (0,0,−1.75) to (10,6,0.25)).
    fn legacy_flanged_plate() -> Timeline {
        let timeline = plate();
        let mut flanges = FlangeFeatures::with_timeline(&timeline);
        let mut input = flanges.create_edge_flange_input(
            vec![far_bottom_edge(&timeline)],
            Some(ValueInput::Real(2.0)),
        );
        assert!(input.set_bend_position_type(BendPositionTypes::Legacy));
        flanges.add(FlangeFeatureInput::Edge(input)).unwrap();
        crate::testing::assert_bounds(&timeline, [0.0, 0.0, -1.75, 10.0, 6.0, 0.25]);
        timeline
    }

    fn assert_near(got: f64, want: f64) {
        assert!((got - want).abs() < 1e-9, "{got} != {want}");
    }

    fn line_ends(body: &BRepBody, edge: EdgeId) -> (Point3, Point3) {
        let topo = body.topology();
        let e = topo.edge(edge).unwrap();
        (
            topo.vertex(e.start).unwrap().point,
            topo.vertex(e.end).unwrap().point,
        )
    }

    /// The x/y extent of a planar side face: [min x, min y, max x, max y].
    fn side_box(body: &BRepBody, face: FaceId) -> (f64, f64, f64, f64) {
        let topo = body.topology();
        let mut out = (
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        );
        for &l in &topo.face(face).unwrap().loops {
            for &c in &topo.loop_(l).unwrap().coedges {
                let e = topo.edge(topo.coedge(c).unwrap().edge).unwrap();
                for v in [e.start, e.end] {
                    let p = topo.vertex(v).unwrap().point;
                    out = (
                        out.0.min(p.x),
                        out.1.min(p.y),
                        out.2.max(p.x),
                        out.3.max(p.y),
                    );
                }
            }
        }
        out
    }

    #[test]
    fn the_measured_sheet_lies_flat_with_its_bend_lines() {
        let timeline = legacy_flanged_plate();
        let mut component = ComponentFlatPattern::with_timeline(&timeline);
        let pattern = component
            .create_flat_pattern(Some(top_face(&timeline)))
            .unwrap();
        assert_eq!(pattern.name(), "FlatPattern1");
        // Straight legs of 5.5 and 1.5 plus the quarter-turn allowance.
        let bb = pattern.flat_body().bounding_box();
        assert_near(bb.min.x, 0.0);
        assert_near(bb.min.y, 0.0);
        assert_near(bb.min.z, -0.25);
        assert_near(bb.max.x, 10.0);
        assert_near(bb.max.y, 7.565486677646163);
        assert_near(bb.max.z, 0.0);
        // Two bend lines across the sheet at the middle of the bend, top then bottom;
        // both report a bend that does not rise toward +Z, a quarter turn.
        let lines = pattern.bend_line_edges();
        assert_eq!(lines.len(), 2);
        let body = pattern.bend_lines_body().unwrap();
        for (edge, z) in lines.iter().zip([0.0, -0.25]) {
            let (a, b) = line_ends(&body, edge.edge());
            for p in [a, b] {
                assert_near(p.y, 1.782743338823082);
                assert_near(p.z, z);
            }
            assert_near(a.x.min(b.x), 0.0);
            assert_near(a.x.max(b.x), 10.0);
            let (up, angle) = pattern.get_bend_info(edge).unwrap().unwrap();
            assert!(!up);
            assert_near(angle, FRAC_PI_2);
        }
        // The extent lines bound the bend zone: 1.5 and 1.5 + 0.565…, top then bottom.
        let extents = pattern.extent_lines_body().unwrap();
        let ys: Vec<(f64, f64)> = extents
            .edges()
            .into_iter()
            .map(|e| {
                let (a, b) = line_ends(extents, e);
                assert_near(a.y, b.y);
                assert_near(a.z, b.z);
                (a.y, a.z)
            })
            .collect();
        assert_eq!(ys.len(), 4);
        let mut sorted = ys.clone();
        sorted.sort_by(|p, q| p.partial_cmp(q).unwrap());
        assert_near(sorted[0].0, 1.5);
        assert_near(sorted[3].0, 1.5 + 0.5654866776461628);
        assert!(ys[..2].iter().all(|&(_, z)| z.abs() < 1e-9));
        assert!(ys[2..].iter().all(|&(_, z)| (z + 0.25).abs() < 1e-9));
        // The top face is the stationary face's side, on z = 0 facing +Z.
        let flat = pattern.flat_body();
        let top = flat.topology().face(pattern.top_face()).unwrap();
        let bottom = flat.topology().face(pattern.bottom_face()).unwrap();
        let cw_geom::Surface::Plane(top_plane) = &top.surface else {
            panic!("the top face is planar");
        };
        let cw_geom::Surface::Plane(bottom_plane) = &bottom.surface else {
            panic!("the bottom face is planar");
        };
        assert_near(top_plane.origin().z, 0.0);
        assert_near(bottom_plane.origin().z, -0.25);
        // The side faces come x min, y min, x max, y max.
        let centres: Vec<(f64, f64)> = pattern
            .side_faces()
            .into_iter()
            .map(|f| {
                let bb = side_box(flat, f);
                (0.5 * (bb.0 + bb.2), 0.5 * (bb.1 + bb.3))
            })
            .collect();
        assert_eq!(centres.len(), 4);
        assert_near(centres[0].0, 0.0);
        assert_near(centres[1].1, 0.0);
        assert_near(centres[2].0, 10.0);
        assert_near(centres[3].1, 7.565486677646163);
        // The folded body is the sheet as it was.
        let folded = pattern.folded_body().bounding_box();
        assert_near(folded.min.z, -1.75);
        assert_near(folded.max.y, 6.0);
    }

    #[test]
    fn a_start_edge_flange_flattens_to_its_longer_length() {
        let timeline = flanged_plate();
        let mut component = ComponentFlatPattern::with_timeline(&timeline);
        let pattern = component
            .create_flat_pattern(Some(top_face(&timeline)))
            .unwrap();
        assert_near(pattern.flat_body().bounding_box().max.y, 8.065486677646163);
    }

    #[test]
    fn creation_checks_the_face_in_order_and_holds_one_pattern() {
        let timeline = flanged_plate();
        let mut component = ComponentFlatPattern::with_timeline(&timeline);
        let check = |result: Result<&FlatPattern, SheetMetalError>, message: &str| {
            let err = result.map(|_| ()).expect_err(message);
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(err.message(), message);
            assert_eq!(get_last_error().message(), message);
        };
        check(
            component.create_flat_pattern(None),
            INVALID_ARGUMENT_STATIONARY_FACE_MSG,
        );
        check(
            component.create_flat_pattern(Some(loose_face(0))),
            BODY_NOT_SHEETMETAL_MSG,
        );
        let side = faces_of(&timeline, FaceKind::Side)[0];
        check(
            component.create_flat_pattern(Some(side)),
            STATIONARY_FACE_NOT_VALID_MSG,
        );
        let wall = faces_of(&timeline, FaceKind::BendInner)[0];
        check(
            component.create_flat_pattern(Some(wall)),
            STATIONARY_FACE_NOT_VALID_MSG,
        );
        assert!(component.flat_pattern().is_none());
        component
            .create_flat_pattern(Some(top_face(&timeline)))
            .unwrap();
        // One per component: the existing pattern is refused before the face is looked at.
        check(
            component.create_flat_pattern(Some(loose_face(0))),
            FLAT_PATTERN_ALREADY_EXISTS_MSG,
        );
        assert!(component.flat_pattern().is_some());
        assert!(component.delete_flat_pattern());
        assert!(!component.delete_flat_pattern());
        assert!(
            component
                .create_flat_pattern(Some(top_face(&timeline)))
                .is_ok()
        );
    }

    #[test]
    fn bend_information_needs_a_bend_line_of_this_pattern() {
        // A plate without bends has no bend lines at all.
        let flat = plate();
        let mut plain = ComponentFlatPattern::with_timeline(&flat);
        let pattern = plain.create_flat_pattern(Some(top_face(&flat))).unwrap();
        assert!(pattern.bend_lines_body().is_none());
        assert!(pattern.extent_lines_body().is_none());
        let solid_edge = pattern.flat_body_edges()[0].clone();
        clear_last_error();
        let err = pattern.get_bend_info(&solid_edge).unwrap_err();
        assert_eq!(err.message(), NO_BENDS_FOUND_MSG);
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);

        // With bends: a solid edge and another pattern's bend line with the same id are
        // both refused.
        let first_timeline = flanged_plate();
        let second_timeline = flanged_plate();
        let mut first = ComponentFlatPattern::with_timeline(&first_timeline);
        let mut second = ComponentFlatPattern::with_timeline(&second_timeline);
        first
            .create_flat_pattern(Some(top_face(&first_timeline)))
            .unwrap();
        second
            .create_flat_pattern(Some(top_face(&second_timeline)))
            .unwrap();
        let pattern = first.flat_pattern().unwrap();
        let own = pattern.bend_line_edges()[0].clone();
        let foreign = second.flat_pattern().unwrap().bend_line_edges()[0].clone();
        assert_eq!(own.edge(), foreign.edge());
        assert_ne!(own, foreign);
        assert!(pattern.get_bend_info(&own).unwrap().is_some());
        for edge in [foreign, pattern.flat_body_edges()[0].clone()] {
            let err = pattern.get_bend_info(&edge).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(err.message(), BEND_EDGE_MUST_BE_FROM_BEND_LINES_BODY_MSG);
        }
    }
}
