//! §11 Find Features, feature recognition and feature validation.
//!
//! The command `FusionFindFeaturesCommand` collects a selection plus ten check
//! boxes (§11.1); the request accumulates bodies and faces (§11.1 step 3, §11.2);
//! the recogniser runs the whole-body or face-scoped algorithm (§11.3) over the
//! target set and returns recognised features (§11.5). This module pins the
//! state machine, the tolerances, the template catalog, the pattern search order
//! and the merge predicates; the recogniser's graph search itself is the kernel
//! side's job and is described by the rules below.

/// The recognised feature-type flags (§11.1, §11.5).
pub mod flags {
    /// Extrude (flag 1).
    pub const EXTRUDE: u32 = 1;
    /// Revolve (flag 2).
    pub const REVOLVE: u32 = 2;
    /// Hole (flag 4).
    pub const HOLE: u32 = 4;
    /// Fillet (flag 8).
    pub const FILLET: u32 = 8;
    /// Chamfer (flag 0x20).
    pub const CHAMFER: u32 = 0x20;
    /// Rectangular pattern (flag 0x400).
    pub const RECTANGULAR_PATTERN: u32 = 0x400;
    /// Circular pattern (flag 0x800).
    pub const CIRCULAR_PATTERN: u32 = 0x800;
    /// Mirror (flag 0x1000).
    pub const MIRROR: u32 = 0x1000;
    /// Complex pattern (flag 0x1000000; no dedicated finder, §11.3).
    pub const COMPLEX_PATTERN: u32 = 0x1000000;
}

/// The recognised types (§11.5): extrude, revolve, hole, fillet, chamfer,
/// rectangular pattern, circular pattern and mirror.
pub const RECOGNISED_FLAGS: [u32; 8] = [
    flags::EXTRUDE,
    flags::REVOLVE,
    flags::HOLE,
    flags::FILLET,
    flags::CHAMFER,
    flags::RECTANGULAR_PATTERN,
    flags::CIRCULAR_PATTERN,
    flags::MIRROR,
];

/// The types that are **not** recognised (§11.5): the recogniser imports none of
/// their classes and its finder switch covers only 1, 2, 4, 8 and 0x20.
pub const NOT_RECOGNISED: [&str; 8] = [
    "shell",
    "sweep",
    "loft",
    "draft",
    "emboss",
    "thread",
    "path pattern",
    "coil",
];

/// The check-box slots of `FusionFindFeaturesCommand` (§11.1), in creation and
/// storage order. The internal ids are not sorted: ComplexPattern is id 10 and
/// RectangularPattern id 9, but Complex is stored before Rectangular.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CheckboxId {
    /// The master toggle `SelectAll…` (internal id 1); no flag of its own.
    Master,
    /// Fillet (id 2), flag 8.
    Fillet,
    /// Hole (id 3), flag 4.
    Hole,
    /// Chamfer (id 4), flag 0x20.
    Chamfer,
    /// Extrude (id 5), flag 1.
    Extrude,
    /// Revolve (id 6), flag 2.
    Revolve,
    /// Mirror (id 7), flag 0x1000.
    Mirror,
    /// CircularPattern (id 8), flag 0x800.
    Circular,
    /// ComplexPattern (id 10), flag 0x1000000.
    Complex,
    /// RectangularPattern (id 9), flag 0x400.
    Rectangular,
}

impl CheckboxId {
    /// The internal id (§11.1).
    #[must_use]
    pub const fn id(self) -> u32 {
        match self {
            Self::Master => 1,
            Self::Fillet => 2,
            Self::Hole => 3,
            Self::Chamfer => 4,
            Self::Extrude => 5,
            Self::Revolve => 6,
            Self::Mirror => 7,
            Self::Circular => 8,
            Self::Complex => 10,
            Self::Rectangular => 9,
        }
    }

    /// The flag the checked box adds through `FindFeaturesRequest::addFeatureType`
    /// (§11.1); the master toggle has none.
    #[must_use]
    pub const fn flag(self) -> Option<u32> {
        match self {
            Self::Master => None,
            Self::Fillet => Some(flags::FILLET),
            Self::Hole => Some(flags::HOLE),
            Self::Chamfer => Some(flags::CHAMFER),
            Self::Extrude => Some(flags::EXTRUDE),
            Self::Revolve => Some(flags::REVOLVE),
            Self::Mirror => Some(flags::MIRROR),
            Self::Circular => Some(flags::CIRCULAR_PATTERN),
            Self::Complex => Some(flags::COMPLEX_PATTERN),
            Self::Rectangular => Some(flags::RECTANGULAR_PATTERN),
        }
    }

    /// Every slot in creation and storage order (§11.1).
    #[must_use]
    pub const fn all() -> [Self; 10] {
        [
            Self::Master,
            Self::Fillet,
            Self::Hole,
            Self::Chamfer,
            Self::Extrude,
            Self::Revolve,
            Self::Mirror,
            Self::Circular,
            Self::Complex,
            Self::Rectangular,
        ]
    }
}

/// The check-box state of the command (§11.1). All ten boxes start checked.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CheckboxState {
    /// The nine type boxes plus the master toggle.
    pub checked: [bool; 10],
    /// Whether Mirror, Circular, Complex and Rectangular are enabled and shown
    /// (§11.1 rule 4); they start enabled.
    pub mirror_visible: bool,
    /// See `mirror_visible`.
    pub circular_visible: bool,
    /// See `mirror_visible`.
    pub complex_visible: bool,
    /// See `mirror_visible`.
    pub rectangular_visible: bool,
}

impl CheckboxState {
    /// A fresh command: all ten check boxes start checked (§11.1).
    #[must_use]
    pub fn new() -> Self {
        Self {
            checked: [true; 10],
            mirror_visible: true,
            circular_visible: true,
            complex_visible: true,
            rectangular_visible: true,
        }
    }

    /// The checked state of one slot.
    #[must_use]
    pub fn is_checked(&self, slot: CheckboxId) -> bool {
        self.checked[slot as usize]
    }

    /// Sets one slot's checked state.
    pub fn set_checked(&mut self, slot: CheckboxId, value: bool) {
        self.checked[slot as usize] = value;
    }

    /// The feature-type flags one per checked box, in `addFeatureType` order:
    /// Fillet, Hole, Chamfer, Extrude, Revolve, Mirror, Circular, Complex,
    /// Rectangular (§11.1, `vfunction105`).
    #[must_use]
    pub fn add_feature_types(&self) -> Vec<u32> {
        CheckboxId::all()
            .into_iter()
            .filter(|slot| *slot != CheckboxId::Master && self.is_checked(*slot))
            .filter_map(CheckboxId::flag)
            .collect()
    }

    /// Applies the value-change rules of §11.1 in order, for a change of `changed`.
    pub fn on_change(&mut self, changed: CheckboxId) {
        // 1. The master change propagates to all nine type boxes.
        if changed == CheckboxId::Master {
            let value = self.is_checked(CheckboxId::Master);
            for slot in CheckboxId::all() {
                if slot != CheckboxId::Master {
                    self.set_checked(slot, value);
                }
            }
        }
        // 2. Master checked with any type box unchecked: master goes unchecked.
        if self.is_checked(CheckboxId::Master)
            && CheckboxId::all()
                .into_iter()
                .filter(|slot| *slot != CheckboxId::Master)
                .any(|slot| !self.is_checked(slot))
        {
            self.set_checked(CheckboxId::Master, false);
        }
        // 3. Master unchecked with the eight non-complex boxes checked and
        //    Complex unchecked: master goes checked. (Quirk: when all nine are
        //    checked the master is NOT re-checked by this rule.)
        let eight = [
            CheckboxId::Fillet,
            CheckboxId::Hole,
            CheckboxId::Chamfer,
            CheckboxId::Extrude,
            CheckboxId::Revolve,
            CheckboxId::Mirror,
            CheckboxId::Circular,
            CheckboxId::Rectangular,
        ];
        if !self.is_checked(CheckboxId::Master)
            && eight.iter().all(|slot| self.is_checked(*slot))
            && !self.is_checked(CheckboxId::Complex)
        {
            self.set_checked(CheckboxId::Master, true);
        }
        // 4. Hole and Extrude both unchecked: Mirror, Circular and Rectangular go
        //    unchecked (Complex keeps its value) and Mirror, Circular, Complex and
        //    Rectangular are disabled and hidden. Otherwise those four are enabled
        //    and shown.
        if !self.is_checked(CheckboxId::Hole) && !self.is_checked(CheckboxId::Extrude) {
            self.set_checked(CheckboxId::Mirror, false);
            self.set_checked(CheckboxId::Circular, false);
            self.set_checked(CheckboxId::Rectangular, false);
            self.mirror_visible = false;
            self.circular_visible = false;
            self.complex_visible = false;
            self.rectangular_visible = false;
        } else {
            self.mirror_visible = true;
            self.circular_visible = true;
            self.complex_visible = true;
            self.rectangular_visible = true;
        }
    }
}

impl Default for CheckboxState {
    fn default() -> Self {
        Self::new()
    }
}

/// The recogniser's default target set (§11.3): every recognised type except
/// complex pattern.
#[must_use]
pub fn default_target_set() -> Vec<u32> {
    vec![
        flags::FILLET,
        flags::HOLE,
        flags::EXTRUDE,
        flags::REVOLVE,
        flags::CHAMFER,
        flags::RECTANGULAR_PATTERN,
        flags::CIRCULAR_PATTERN,
        flags::MIRROR,
    ]
}

/// The finder switch of `getFeatureFinder` (§11.3): the graph finder per type.
/// Any other type has no finder.
#[must_use]
pub fn finder_for(flag: u32) -> Option<&'static str> {
    match flag {
        flags::EXTRUDE => Some("extrude"),
        flags::REVOLVE => Some("revolve"),
        flags::HOLE => Some("hole"),
        flags::FILLET => Some("fillet"),
        flags::CHAMFER => Some("chamfer"),
        _ => None,
    }
}

/// `processExistingFeatures` runs the pattern base creation and propagation only
/// when the type list is empty or contains 0x400, 0x800 or 0x1000 (§11.2).
#[must_use]
pub fn pattern_base_runs(type_list: &[u32]) -> bool {
    type_list.is_empty()
        || type_list
            .iter()
            .any(|flag| matches!(flag, 0x400 | 0x800 | 0x1000))
}

/// The shell step order of `doRecognition` (§11.3 step 3): hole, extrude,
/// revolve, chamfer, each only when it is in the target set.
pub const SHELL_STEP_ORDER: [u32; 4] =
    [flags::HOLE, flags::EXTRUDE, flags::REVOLVE, flags::CHAMFER];

/// The return codes of the shell step (`recognizeFeature`, §11.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShellStepCode {
    /// Code 0: advance to the next type.
    Next,
    /// Code 1: end shell processing and continue at step 5.
    EndShell,
    /// Code 2: refresh the ordered shells and restart step 3 immediately.
    Reshell,
}

/// The pattern search plan of `searchPatterns` (§11.3): rectangular first pass
/// (when 0x400 is targeted), circular (0x800), a second rectangular pass with a
/// flag set, then mirror (0x1000). The second rectangular pass carries no target
/// condition in the trace.
#[must_use]
pub fn pattern_search_plan(target_set: &[u32]) -> Vec<&'static str> {
    let mut plan = Vec::new();
    if target_set.contains(&flags::RECTANGULAR_PATTERN) {
        plan.push("rectangular");
    }
    if target_set.contains(&flags::CIRCULAR_PATTERN) {
        plan.push("circular");
    }
    plan.push("rectangular-second");
    if target_set.contains(&flags::MIRROR) {
        plan.push("mirror");
    }
    plan
}

/// The template catalog (§11.3). The extrude and hole names follow the
/// `PatternExtrude*` and `PatternHole{...}{...}` families; the exact node and
/// arc lists of every template are the U-58 residual.
pub const TEMPLATE_EXTRUDE_CUT: &str = "PatternExtrudeCut";
/// See `TEMPLATE_EXTRUDE_CUT`.
pub const TEMPLATE_EXTRUDE_CUT_THROUGH: &str = "PatternExtrudeCutThrough";
/// See `TEMPLATE_EXTRUDE_CUT`.
pub const TEMPLATE_EXTRUDE_CUT_SIDE: &str = "PatternExtrudeCutSide";
/// See `TEMPLATE_EXTRUDE_CUT`.
pub const TEMPLATE_EXTRUDE_JOIN: &str = "PatternExtrudeJoin";
/// See `TEMPLATE_EXTRUDE_CUT`.
pub const TEMPLATE_EXTRUDE_JOIN_SIDE: &str = "PatternExtrudeJoinSide";
/// Revolve by angle (`PatternRevolveAngle`).
pub const TEMPLATE_REVOLVE_ANGLE: &str = "PatternRevolveAngle";
/// Revolve full (`PatternRevolveFull`).
pub const TEMPLATE_REVOLVE_FULL: &str = "PatternRevolveFull";
/// Fillet (`PatternFillet`).
pub const TEMPLATE_FILLET: &str = "PatternFillet";
/// Chamfer (`PatternChamfer`).
pub const TEMPLATE_CHAMFER: &str = "PatternChamfer";

/// The nine hole template classes (§11.3): three heads times three ends.
#[must_use]
pub const fn hole_templates() -> [&'static str; 9] {
    [
        "PatternHoleDrilledFlat",
        "PatternHoleDrilledAngle",
        "PatternHoleDrilledToNext",
        "PatternHoleCBoreFlat",
        "PatternHoleCBoreAngle",
        "PatternHoleCBoreToNext",
        "PatternHoleCSinkFlat",
        "PatternHoleCSinkAngle",
        "PatternHoleCSinkToNext",
    ]
}

/// Every template name in the catalog (§11.3).
#[must_use]
pub fn all_templates() -> Vec<&'static str> {
    let mut templates = vec![
        TEMPLATE_EXTRUDE_CUT,
        TEMPLATE_EXTRUDE_CUT_THROUGH,
        TEMPLATE_EXTRUDE_CUT_SIDE,
        TEMPLATE_EXTRUDE_JOIN,
        TEMPLATE_EXTRUDE_JOIN_SIDE,
        TEMPLATE_REVOLVE_ANGLE,
        TEMPLATE_REVOLVE_FULL,
        TEMPLATE_FILLET,
        TEMPLATE_CHAMFER,
    ];
    templates.extend(hole_templates());
    templates
}

/// The side-interaction rejection of the extrude templates (§11.3): a candidate
/// is rejected when more than 0.2 of the side face's edges do not match.
#[must_use]
pub fn side_interaction_rejects(mismatched_edges: usize, total_edges: usize) -> bool {
    total_edges > 0 && (mismatched_edges as f64) / (total_edges as f64) > 0.2
}

/// The hole types of `FeatureHole` (§11.4): 0 simple, 1 counterbore,
/// 2 countersink.
pub const HOLE_TYPE_SIMPLE: u32 = 0;
/// See `HOLE_TYPE_SIMPLE`.
pub const HOLE_TYPE_CBORE: u32 = 1;
/// See `HOLE_TYPE_SIMPLE`.
pub const HOLE_TYPE_CSINK: u32 = 2;

/// The fillet types of `FeatureFillet::GetFilletType` (§11.3): 0 constant
/// radius, 1 variable radius.
pub const FILLET_TYPE_CONSTANT: u32 = 0;
/// See `FILLET_TYPE_CONSTANT`.
pub const FILLET_TYPE_VARIABLE: u32 = 1;

/// The chamfer types (§11.3): 0 equal distance, 2 two distances.
pub const CHAMFER_TYPE_EQUAL: u32 = 0;
/// See `CHAMFER_TYPE_EQUAL`.
pub const CHAMFER_TYPE_TWO_DISTANCES: u32 = 2;

/// The double tolerance of `GeometryUtil::equivalentDoubleValues` (§11.4).
pub const DOUBLE_TOL: f64 = 1e-6;
/// The point tolerance of the recognition comparisons (§11.4).
pub const POINT_TOL: f64 = 1e-10;

/// `equivalentDoubleValues(a, b)`: |a − b| ≤ 1e-6 (§11.4).
#[must_use]
pub fn equivalent_double_values(a: f64, b: f64) -> bool {
    (a - b).abs() <= DOUBLE_TOL
}

/// `isGreaterThan(a, b, t)`: true iff |a − b| > t and a > b (§11.4).
#[must_use]
pub fn is_greater_than(a: f64, b: f64, t: f64) -> bool {
    (a - b).abs() > t && a > b
}

/// `isGreaterThanOrEqual(a, b, t)`: false only when a ≤ b and |a − b| > t
/// (§11.4).
#[must_use]
pub fn is_greater_than_or_equal(a: f64, b: f64, t: f64) -> bool {
    !(a <= b && (a - b).abs() > t)
}

/// The cross product magnitude of two 3-vectors.
fn cross_magnitude(u: [f64; 3], v: [f64; 3]) -> f64 {
    let cross = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt()
}

/// Parallel under the global tolerance with vector tolerance `t` (§11.4): the
/// cross product magnitude is within `t`.
fn parallel(u: [f64; 3], v: [f64; 3], t: f64) -> bool {
    cross_magnitude(u, v) <= t
}

/// `biparallel(u, v, t)`: both vectors non-zero and parallel (§11.4).
#[must_use]
pub fn biparallel(u: [f64; 3], v: [f64; 3], t: f64) -> bool {
    let u_non_zero = u.iter().any(|c| *c != 0.0);
    let v_non_zero = v.iter().any(|c| *c != 0.0);
    u_non_zero && v_non_zero && parallel(u, v, t)
}

/// `antiparallel(u, v, t)`: parallel but not codirectional under the same
/// tolerance (§11.4).
#[must_use]
pub fn antiparallel(u: [f64; 3], v: [f64; 3], t: f64) -> bool {
    let dot = u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    biparallel(u, v, t) && dot <= 0.0
}

/// `isFacesHaveSameDirection`: face normals compared for codirection with the
/// tolerances (1e-10, 1e-6) (§11.4).
#[must_use]
pub fn faces_have_same_direction(normal_a: [f64; 3], normal_b: [f64; 3]) -> bool {
    let dot = normal_a[0] * normal_b[0] + normal_a[1] * normal_b[1] + normal_a[2] * normal_b[2];
    parallel(normal_a, normal_b, 1e-6) && dot > 0.0
}

/// One arc of `isTwoArcsCoCircle` (§11.4): circular flag, centre, normal and
/// radius.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArcCurve {
    /// Whether the curve is circular.
    pub circular: bool,
    /// The centre point.
    pub centre: [f64; 3],
    /// The normal.
    pub normal: [f64; 3],
    /// The radius.
    pub radius: f64,
}

/// `isTwoArcsCoCircle`: both curves circular, radii within 1e-6, centres and
/// normals equal under the global tolerance, normals pointing the same way
/// (§11.4).
#[must_use]
pub fn two_arcs_co_circle(a: ArcCurve, b: ArcCurve) -> bool {
    if !a.circular || !b.circular {
        return false;
    }
    if (a.radius - b.radius).abs() > DOUBLE_TOL {
        return false;
    }
    let centre_close = a
        .centre
        .iter()
        .zip(b.centre)
        .all(|(x, y)| (x - y).abs() <= POINT_TOL);
    centre_close && faces_have_same_direction(a.normal, b.normal)
}

/// `isThreePointsColinear`: false when all three points coincide, else the two
/// difference vectors are tested for parallelism (§11.4).
#[must_use]
pub fn three_points_colinear(p1: [f64; 3], p2: [f64; 3], p3: [f64; 3]) -> bool {
    let d1 = [p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]];
    let d2 = [p3[0] - p2[0], p3[1] - p2[1], p3[2] - p2[2]];
    if d1.iter().chain(d2.iter()).all(|c| *c == 0.0) {
        return false;
    }
    parallel(d1, d2, POINT_TOL)
}

/// One graph node of the face-adjacency graph (§11.3): the surface type, the
/// loop count, the two convexity counts and a flag; the kind selects wildcard
/// matching.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GraphNode {
    /// The node kind; 3 and 6 are wildcards.
    pub kind: u32,
    /// The surface type.
    pub surface_type: u32,
    /// The loop count.
    pub loop_count: u32,
    /// The all-convex count.
    pub all_convex: u32,
    /// The all-concave count.
    pub all_concave: u32,
    /// The flag.
    pub flag: u32,
}

/// A template node matches a graph node when the kind is 3 or 6 (wildcard);
/// otherwise surface type, loop count, both convexity counts and the flag must
/// all be equal (§11.3).
#[must_use]
pub fn node_matches(template: GraphNode, node: GraphNode) -> bool {
    if template.kind == 3 || template.kind == 6 {
        return true;
    }
    template.surface_type == node.surface_type
        && template.loop_count == node.loop_count
        && template.all_convex == node.all_convex
        && template.all_concave == node.all_concave
        && template.flag == node.flag
}

/// One graph arc of an edge (§11.3): a convexity class and a numeric edge
/// value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GraphArc {
    /// The convexity class.
    pub convexity_class: u32,
    /// The numeric edge value.
    pub value: f64,
}

/// Arcs match when the numeric values differ by at most 1e-6 and the convexity
/// classes are equal (§11.3).
#[must_use]
pub fn arc_matches(template: GraphArc, arc: GraphArc) -> bool {
    (template.value - arc.value).abs() <= DOUBLE_TOL
        && template.convexity_class == arc.convexity_class
}

/// The minimum chamfer angle: 10° plus 1e-6 rad (§11.3, chamfer acceptance).
pub const CHAMFER_MIN_ANGLE: f64 = 10.0_f64.to_radians() + 1e-6;

/// The chamfer acceptance rule (§11.3): the two angles between the chamfer face
/// and its neighbours must each be at least 10° plus 1e-6 rad, and π minus their
/// sum must also be at least 10°. Equal setback distances (within 1e-6) give
/// chamfer type 0 (equal distance), otherwise type 2 (two distances). Returns
/// `None` when the candidate is rejected.
#[must_use]
pub fn chamfer_acceptance(
    angle_one: f64,
    angle_two: f64,
    setback_one: f64,
    setback_two: f64,
) -> Option<u32> {
    if angle_one < CHAMFER_MIN_ANGLE || angle_two < CHAMFER_MIN_ANGLE {
        return None;
    }
    if std::f64::consts::PI - (angle_one + angle_two) < 10.0_f64.to_radians() {
        return None;
    }
    Some(if (setback_one - setback_two).abs() <= DOUBLE_TOL {
        CHAMFER_TYPE_EQUAL
    } else {
        CHAMFER_TYPE_TWO_DISTANCES
    })
}

/// The area comparison of the chamfer template (§11.3): relative accuracy 0.01
/// and absolute tolerance 1e-6.
#[must_use]
pub fn areas_equal(a: f64, b: f64) -> bool {
    let diff = (a - b).abs();
    diff <= 1e-6 || diff <= 0.01 * a.abs().max(b.abs())
}

/// The hole geometry the merge predicate needs (§11.3, `combineFeatures`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HoleMergeData {
    /// The hole type (0 simple, 1 counterbore, 2 countersink).
    pub hole_type: u32,
    /// The bottom tip angle; simple flat-bottom holes need exactly 0.
    pub tip_angle: f64,
    /// The diameter.
    pub diameter: f64,
    /// The axis direction.
    pub axis: [f64; 3],
    /// The centre point.
    pub centre: [f64; 3],
    /// The second extent direction.
    pub extent_direction: [f64; 3],
}

/// The simple-hole merge predicate (§11.3): simple flat-bottom holes (hole type
/// 0, tip angle exactly 0) with equal diameters and axes passing `biparallel`
/// at 1e-6; the displacement between the two hole centres must also pass
/// `biparallel` against the second extent direction at 1e-6.
#[must_use]
pub fn holes_mergeable(a: &HoleMergeData, b: &HoleMergeData) -> bool {
    if a.hole_type != HOLE_TYPE_SIMPLE || b.hole_type != HOLE_TYPE_SIMPLE {
        return false;
    }
    if a.tip_angle != 0.0 || b.tip_angle != 0.0 {
        return false;
    }
    if a.diameter != b.diameter {
        return false;
    }
    if !biparallel(a.axis, b.axis, DOUBLE_TOL) {
        return false;
    }
    let displacement = [
        b.centre[0] - a.centre[0],
        b.centre[1] - a.centre[1],
        b.centre[2] - a.centre[2],
    ];
    biparallel(displacement, a.extent_direction, DOUBLE_TOL)
}

/// The fillet merge predicate (§11.3): constant-radius fillets with the same
/// single radius.
#[must_use]
pub fn fillets_mergeable(a: (u32, &[f64]), b: (u32, &[f64])) -> bool {
    a.0 == FILLET_TYPE_CONSTANT
        && b.0 == FILLET_TYPE_CONSTANT
        && a.1.len() == 1
        && b.1.len() == 1
        && a.1[0] == b.1[0]
}

/// The chamfer merge predicate (§11.3): equal-distance chamfers with the same
/// distance, or two-distance chamfers with equal major and minor distances.
#[must_use]
pub fn chamfers_mergeable(a: (u32, f64, f64), b: (u32, f64, f64)) -> bool {
    if a.0 != b.0 {
        return false;
    }
    match a.0 {
        CHAMFER_TYPE_EQUAL => a.1 == b.1,
        CHAMFER_TYPE_TWO_DISTANCES => a.1 == b.1 && a.2 == b.2,
        _ => false,
    }
}

/// The request accumulator of §11.1 step 3 and §11.2: bodies are added through
/// the cached body list (which de-duplicates), faces carry their owning body.
#[derive(Clone, Debug, Default)]
pub struct RequestAccumulator {
    /// The cached body list, cleared on `reset` (§11.1 step 1).
    cached_bodies: Vec<u64>,
    /// The explicit face list, each paired with its owning body.
    faces: Vec<(u64, u64)>,
}

impl RequestAccumulator {
    /// A fresh accumulator.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Clears the cached body list and the face list (§11.1 step 1: `reset`).
    pub fn reset(&mut self) {
        self.cached_bodies.clear();
        self.faces.clear();
    }

    /// Adds a body unless it is already in the cached body list (§11.1 step 3).
    pub fn add_body(&mut self, body: u64) {
        if !self.cached_bodies.contains(&body) {
            self.cached_bodies.push(body);
        }
    }

    /// Adds a face with its owning body; the face's body joins the cached list
    /// with the same de-duplication (§11.1 step 3).
    pub fn add_face(&mut self, body: u64, face: u64) {
        self.add_body(body);
        self.faces.push((body, face));
    }

    /// The bodies for whole-body recognition: those whose kernel body is not
    /// already covered by the explicit face list (§11.2 step 2).
    #[must_use]
    pub fn whole_body_targets(&self) -> Vec<u64> {
        self.cached_bodies
            .iter()
            .copied()
            .filter(|body| !self.faces.iter().any(|(face_body, _)| face_body == body))
            .collect()
    }

    /// The explicit faces grouped by owning body (§11.2 step 3), in first-seen
    /// body order.
    #[must_use]
    pub fn face_groups(&self) -> Vec<(u64, Vec<u64>)> {
        let mut groups: Vec<(u64, Vec<u64>)> = Vec::new();
        for (body, face) in &self.faces {
            match groups.iter_mut().find(|(grouped, _)| grouped == body) {
                Some((_, faces)) => faces.push(*face),
                None => groups.push((*body, vec![*face])),
            }
        }
        groups
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flag_constants_match_the_trace() {
        assert_eq!(flags::EXTRUDE, 1);
        assert_eq!(flags::REVOLVE, 2);
        assert_eq!(flags::HOLE, 4);
        assert_eq!(flags::FILLET, 8);
        assert_eq!(flags::CHAMFER, 0x20);
        assert_eq!(flags::RECTANGULAR_PATTERN, 0x400);
        assert_eq!(flags::CIRCULAR_PATTERN, 0x800);
        assert_eq!(flags::MIRROR, 0x1000);
        assert_eq!(flags::COMPLEX_PATTERN, 0x1000000);
        // §11.5: the recognised set and the non-recognised types.
        assert_eq!(RECOGNISED_FLAGS.len(), 8);
        assert_eq!(NOT_RECOGNISED.len(), 8);
    }

    #[test]
    fn checkbox_ids_and_storage_order() {
        // Creation and storage order (§11.1): ids are not sorted; Complex is 10
        // and Rectangular 9, stored Complex before Rectangular.
        let order = CheckboxId::all();
        assert_eq!(order[0], CheckboxId::Master);
        assert_eq!(order[8], CheckboxId::Complex);
        assert_eq!(order[9], CheckboxId::Rectangular);
        assert_eq!(CheckboxId::Complex.id(), 10);
        assert_eq!(CheckboxId::Rectangular.id(), 9);
    }

    #[test]
    fn initial_state_all_checked_and_flag_order() {
        let state = CheckboxState::new();
        for slot in CheckboxId::all() {
            assert!(state.is_checked(slot), "{slot:?} starts checked");
        }
        // addFeatureType order: Fillet, Hole, Chamfer, Extrude, Revolve, Mirror,
        // Circular, Complex, Rectangular (§11.1).
        assert_eq!(
            state.add_feature_types(),
            vec![
                flags::FILLET,
                flags::HOLE,
                flags::CHAMFER,
                flags::EXTRUDE,
                flags::REVOLVE,
                flags::MIRROR,
                flags::CIRCULAR_PATTERN,
                flags::COMPLEX_PATTERN,
                flags::RECTANGULAR_PATTERN,
            ]
        );
    }

    #[test]
    fn master_toggle_rules() {
        // Rule 1: a master change propagates to all nine type boxes.
        let mut state = CheckboxState::new();
        state.set_checked(CheckboxId::Master, false);
        state.on_change(CheckboxId::Master);
        for slot in CheckboxId::all() {
            if slot != CheckboxId::Master {
                assert!(!state.is_checked(slot));
            }
        }
        // Rule 2: master checked with one type unchecked clears the master.
        let mut state = CheckboxState::new();
        state.set_checked(CheckboxId::Master, true);
        state.set_checked(CheckboxId::Fillet, false);
        state.on_change(CheckboxId::Fillet);
        assert!(!state.is_checked(CheckboxId::Master));
        // Rule 3 quirk: all nine checked leaves the master UNCHECKED.
        let mut state = CheckboxState::new();
        state.set_checked(CheckboxId::Master, false);
        // All nine type boxes checked (Complex included).
        state.on_change(CheckboxId::Master); // master false propagates; keep nine checked
        for slot in CheckboxId::all() {
            if slot != CheckboxId::Master {
                state.set_checked(slot, true);
            }
        }
        state.on_change(CheckboxId::Rectangular);
        assert!(
            !state.is_checked(CheckboxId::Master),
            "all nine checked: master stays unchecked"
        );
        // Rule 3: eight checked and Complex unchecked re-checks the master.
        state.set_checked(CheckboxId::Complex, false);
        state.on_change(CheckboxId::Complex);
        assert!(state.is_checked(CheckboxId::Master));
    }

    #[test]
    fn hole_extrude_unchecked_disables_four_boxes() {
        let mut state = CheckboxState::new();
        state.set_checked(CheckboxId::Hole, false);
        state.set_checked(CheckboxId::Extrude, false);
        state.set_checked(CheckboxId::Complex, true);
        state.on_change(CheckboxId::Hole);
        // Mirror, Circular and Rectangular unchecked; Complex keeps its value.
        assert!(!state.is_checked(CheckboxId::Mirror));
        assert!(!state.is_checked(CheckboxId::Circular));
        assert!(!state.is_checked(CheckboxId::Rectangular));
        assert!(state.is_checked(CheckboxId::Complex));
        // The four are disabled and hidden.
        assert!(!state.mirror_visible);
        assert!(!state.circular_visible);
        assert!(!state.complex_visible);
        assert!(!state.rectangular_visible);
        // Re-enabling: Hole checked again restores the four.
        state.set_checked(CheckboxId::Hole, true);
        state.on_change(CheckboxId::Hole);
        assert!(state.mirror_visible && state.circular_visible);
        assert!(state.complex_visible && state.rectangular_visible);
    }

    #[test]
    fn default_target_set_and_finder_switch() {
        // The default target set is every recognised type except complex (§11.3).
        let defaults = default_target_set();
        assert_eq!(defaults.len(), 8);
        assert!(!defaults.contains(&flags::COMPLEX_PATTERN));
        for flag in RECOGNISED_FLAGS {
            assert!(defaults.contains(&flag));
        }
        // The finder switch covers 1, 2, 4, 8 and 0x20 only (§11.3).
        assert!(finder_for(flags::EXTRUDE).is_some());
        assert!(finder_for(flags::REVOLVE).is_some());
        assert!(finder_for(flags::HOLE).is_some());
        assert!(finder_for(flags::FILLET).is_some());
        assert!(finder_for(flags::CHAMFER).is_some());
        assert!(finder_for(flags::RECTANGULAR_PATTERN).is_none());
        assert!(finder_for(flags::COMPLEX_PATTERN).is_none());
    }

    #[test]
    fn pattern_base_gate() {
        // Empty type list, or a list containing 0x400, 0x800 or 0x1000 (§11.2).
        assert!(pattern_base_runs(&[]));
        assert!(pattern_base_runs(&[flags::RECTANGULAR_PATTERN]));
        assert!(pattern_base_runs(&[flags::CIRCULAR_PATTERN]));
        assert!(pattern_base_runs(&[flags::MIRROR]));
        assert!(!pattern_base_runs(&[flags::EXTRUDE, flags::HOLE]));
    }

    #[test]
    fn geometry_util_tolerances() {
        // equivalentDoubleValues: |a − b| ≤ 1e-6.
        assert!(equivalent_double_values(1.0, 1.0 + 5e-7));
        assert!(!equivalent_double_values(1.0, 1.0 + 2e-6));
        // isGreaterThan: |a − b| > t and a > b.
        assert!(is_greater_than(2.0, 1.0, 0.5));
        assert!(!is_greater_than(1.0 + 1e-9, 1.0, 1e-6));
        assert!(!is_greater_than(1.0, 2.0, 0.5));
        // isGreaterThanOrEqual: false only when a ≤ b and |a − b| > t.
        assert!(!is_greater_than_or_equal(1.0, 2.0, 0.5));
        assert!(is_greater_than_or_equal(1.0, 1.0 + 1e-9, 1e-6));
        // biparallel: both non-zero and parallel.
        let x = [1.0, 0.0, 0.0];
        let nx = [2.0, 0.0, 0.0];
        let y = [0.0, 1.0, 0.0];
        assert!(biparallel(x, nx, 1e-6));
        assert!(!biparallel(x, y, 1e-6));
        assert!(!biparallel([0.0; 3], x, 1e-6));
        // antiparallel: parallel but not codirectional.
        assert!(antiparallel(x, [-1.0, 0.0, 0.0], 1e-6));
        assert!(!antiparallel(x, nx, 1e-6));
        // isFacesHaveSameDirection: codirection with (1e-10, 1e-6).
        assert!(faces_have_same_direction([0.0, 0.0, 1.0], [0.0, 0.0, 2.0]));
        assert!(!faces_have_same_direction(
            [0.0, 0.0, 1.0],
            [0.0, 0.0, -1.0]
        ));
        // isTwoArcsCoCircle.
        let arc_a = ArcCurve {
            circular: true,
            centre: [0.0, 0.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            radius: 5.0,
        };
        let arc_b = ArcCurve {
            radius: 5.0 + 5e-7,
            ..arc_a
        };
        assert!(two_arcs_co_circle(arc_a, arc_b));
        let arc_c = ArcCurve {
            radius: 5.0 + 2e-6,
            ..arc_a
        };
        assert!(!two_arcs_co_circle(arc_a, arc_c));
        let arc_d = ArcCurve {
            circular: false,
            ..arc_a
        };
        assert!(!two_arcs_co_circle(arc_a, arc_d));
        // isThreePointsColinear.
        assert!(three_points_colinear(
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0]
        ));
        assert!(!three_points_colinear(
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0]
        ));
        // All three coinciding: false.
        assert!(!three_points_colinear([1.0; 3], [1.0; 3], [1.0; 3]));
    }

    #[test]
    fn graph_matching_rules() {
        let node = GraphNode {
            kind: 0,
            surface_type: 7,
            loop_count: 2,
            all_convex: 3,
            all_concave: 1,
            flag: 9,
        };
        // Kind 3 and 6 are wildcards.
        assert!(node_matches(GraphNode { kind: 3, ..node }, node));
        assert!(node_matches(GraphNode { kind: 6, ..node }, node));
        // Otherwise every field must be equal.
        assert!(node_matches(node, node));
        assert!(!node_matches(
            GraphNode {
                surface_type: 8,
                ..node
            },
            node
        ));
        assert!(!node_matches(
            GraphNode {
                loop_count: 3,
                ..node
            },
            node
        ));
        assert!(!node_matches(
            GraphNode {
                all_convex: 4,
                ..node
            },
            node
        ));
        assert!(!node_matches(
            GraphNode {
                all_concave: 2,
                ..node
            },
            node
        ));
        assert!(!node_matches(GraphNode { flag: 10, ..node }, node));
        // Arcs: numeric difference at most 1e-6 and equal convexity classes.
        let arc = GraphArc {
            convexity_class: 1,
            value: 3.0,
        };
        assert!(arc_matches(
            GraphArc {
                value: 3.0 + 5e-7,
                ..arc
            },
            arc
        ));
        assert!(!arc_matches(
            GraphArc {
                value: 3.0 + 2e-6,
                ..arc
            },
            arc
        ));
        assert!(!arc_matches(
            GraphArc {
                convexity_class: 2,
                ..arc
            },
            arc
        ));
    }

    #[test]
    fn template_catalog() {
        // The catalog: five extrude templates, two revolve, fillet, chamfer and
        // the nine hole classes.
        let templates = all_templates();
        assert_eq!(templates.len(), 18);
        assert!(templates.contains(&TEMPLATE_EXTRUDE_CUT));
        assert!(templates.contains(&TEMPLATE_REVOLVE_FULL));
        assert!(templates.contains(&TEMPLATE_CHAMFER));
        let holes = hole_templates();
        assert_eq!(holes.len(), 9);
        for head in ["Drilled", "CBore", "CSink"] {
            for end in ["Flat", "Angle", "ToNext"] {
                let name = format!("PatternHole{head}{end}");
                assert!(holes.contains(&name.as_str()), "{name}");
            }
        }
    }

    #[test]
    fn side_interaction_rejection() {
        // More than 0.2 of the side face's edges mismatching rejects (§11.3).
        assert!(!side_interaction_rejects(2, 10)); // exactly 0.2: keep
        assert!(side_interaction_rejects(3, 10)); // 0.3: reject
        assert!(!side_interaction_rejects(0, 10));
        assert!(!side_interaction_rejects(0, 0));
    }

    #[test]
    fn chamfer_acceptance_rules() {
        let eighty = 80.0_f64.to_radians();
        // Both angles at least 10° + 1e-6 and π minus the sum at least 10°:
        // 80° + 80° = 160°, leaving 20°.
        let accepted = chamfer_acceptance(eighty, eighty, 2.0, 2.0);
        assert_eq!(accepted, Some(CHAMFER_TYPE_EQUAL));
        // Unequal setbacks give type 2.
        assert_eq!(
            chamfer_acceptance(eighty, eighty, 2.0, 2.0 + 2e-6),
            Some(CHAMFER_TYPE_TWO_DISTANCES)
        );
        // An angle below the minimum rejects.
        assert_eq!(
            chamfer_acceptance(10.0_f64.to_radians() + 5e-7, eighty, 2.0, 2.0),
            None
        );
        // π minus the sum below 10° rejects: 90° + 85° = 175°, leaving 5°.
        assert_eq!(
            chamfer_acceptance(90.0_f64.to_radians(), 85.0_f64.to_radians(), 2.0, 2.0),
            None
        );
        // Area comparison: relative 0.01, absolute 1e-6.
        assert!(areas_equal(100.0, 100.5)); // within 1%
        assert!(!areas_equal(100.0, 102.0));
        assert!(areas_equal(0.0, 5e-7)); // within the absolute tolerance
    }

    #[test]
    fn merge_predicates() {
        // Fillets: constant radius with the same single radius.
        assert!(fillets_mergeable(
            (FILLET_TYPE_CONSTANT, &[2.0]),
            (FILLET_TYPE_CONSTANT, &[2.0])
        ));
        assert!(!fillets_mergeable(
            (FILLET_TYPE_CONSTANT, &[2.0]),
            (FILLET_TYPE_CONSTANT, &[3.0])
        ));
        assert!(!fillets_mergeable(
            (FILLET_TYPE_VARIABLE, &[2.0]),
            (FILLET_TYPE_VARIABLE, &[2.0])
        ));
        assert!(!fillets_mergeable(
            (FILLET_TYPE_CONSTANT, &[2.0, 3.0]),
            (FILLET_TYPE_CONSTANT, &[2.0, 3.0])
        ));
        // Chamfers: equal distance same distance; two distances equal pairs.
        assert!(chamfers_mergeable(
            (CHAMFER_TYPE_EQUAL, 1.0, 0.0),
            (CHAMFER_TYPE_EQUAL, 1.0, 0.0)
        ));
        assert!(!chamfers_mergeable(
            (CHAMFER_TYPE_EQUAL, 1.0, 0.0),
            (CHAMFER_TYPE_EQUAL, 2.0, 0.0)
        ));
        assert!(chamfers_mergeable(
            (CHAMFER_TYPE_TWO_DISTANCES, 1.0, 2.0),
            (CHAMFER_TYPE_TWO_DISTANCES, 1.0, 2.0)
        ));
        assert!(!chamfers_mergeable(
            (CHAMFER_TYPE_TWO_DISTANCES, 1.0, 2.0),
            (CHAMFER_TYPE_TWO_DISTANCES, 1.0, 3.0)
        ));
        // Holes: type 0, tip angle exactly 0, equal diameters, axes biparallel,
        // centre displacement biparallel against the second extent direction.
        let hole = HoleMergeData {
            hole_type: HOLE_TYPE_SIMPLE,
            tip_angle: 0.0,
            diameter: 4.0,
            axis: [0.0, 0.0, 1.0],
            centre: [0.0, 0.0, 0.0],
            extent_direction: [1.0, 0.0, 0.0],
        };
        let coaxial = HoleMergeData {
            centre: [10.0, 0.0, 0.0],
            ..hole
        };
        assert!(holes_mergeable(&hole, &coaxial));
        // Laterally offset holes of the same diameter: the displacement is not
        // biparallel against the extent direction.
        let offset = HoleMergeData {
            centre: [0.0, 5.0, 0.0],
            ..hole
        };
        assert!(!holes_mergeable(&hole, &offset));
        // Counterbore holes never merge.
        let cbore = HoleMergeData {
            hole_type: HOLE_TYPE_CBORE,
            tip_angle: 0.0,
            ..hole
        };
        assert!(!holes_mergeable(&hole, &cbore));
        // A non-zero tip angle never merges.
        let tipped = HoleMergeData {
            tip_angle: 118.0,
            ..hole
        };
        assert!(!holes_mergeable(&hole, &tipped));
    }

    #[test]
    fn shell_step_order_and_pattern_plan() {
        // Shell steps: hole, extrude, revolve, chamfer (§11.3).
        assert_eq!(
            SHELL_STEP_ORDER,
            [flags::HOLE, flags::EXTRUDE, flags::REVOLVE, flags::CHAMFER]
        );
        // Pattern passes: rectangular, circular, second rectangular, mirror.
        assert_eq!(
            pattern_search_plan(&default_target_set()),
            vec!["rectangular", "circular", "rectangular-second", "mirror"]
        );
        // Without pattern targets the second rectangular pass still runs.
        assert_eq!(
            pattern_search_plan(&[flags::EXTRUDE]),
            vec!["rectangular-second"]
        );
    }

    #[test]
    fn request_accumulation_and_grouping() {
        let mut request = RequestAccumulator::new();
        // A whole body plus a face of that same body yields one body entry and
        // one face entry (§11.1 step 3).
        request.add_body(10);
        request.add_body(10); // de-duplicated by the cached list
        request.add_face(10, 100);
        request.add_face(10, 101);
        request.add_body(20);
        assert_eq!(request.whole_body_targets(), vec![20]);
        // The face group carries both faces of body 10.
        let groups = request.face_groups();
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].0, 10);
        assert_eq!(groups[0].1, vec![100, 101]);
        // reset clears both lists (§11.1 step 1).
        request.reset();
        assert!(request.whole_body_targets().is_empty());
        assert!(request.face_groups().is_empty());
    }
}
