//! Profiles — the computed-region model of sketch.md §14.
//!
//! `Sketch::profiles` enumerates the faces a sketch computes: closed loops of
//! non-construction geometry, nested into profiles with void (inner) loops. The
//! boundary set is every sketch curve with `!is_construction`; construction curves
//! never participate (§22.1: marking an edge as a centerline preserves the profile —
//! `is_centerline` is not the construction flag, and the flag, not the mark, drives
//! the boundary set). Reference curves participate (spec letter; item 71).
//!
//! # The engine
//!
//! The walk is analytic end to end:
//!
//! 1. **Boundary set** — every 2D, non-construction sketch curve, mapped to its
//!    `Curve3D` form (FittedSpline has no direct form: registered absence, item 70).
//! 2. **Cuts** — endpoints plus analytic intersection parameters (line–line 2×2,
//!    line–conic quadratic, conic–conic resultant pencil). Closed curves carry their
//!    seam as a single vertex; an uncut closed curve gets a synthetic midpoint cut so
//!    its full-circle face is a normal two-span orbit.
//! 3. **Spans and darts** — every cut piece is a span; both traversal directions of
//!    every span are darts, listed at their tail vertex.
//! 4. **Orbits** — from each unassigned dart, the arrival-tangent turn rule: the next
//!    dart at the head vertex is the one whose tangent angle there is the largest
//!    strictly less than the arrival angle plus π (cyclically), else the largest
//!    overall. Cycles are faces; paths and entries into other orbits are not.
//! 5. **Containment** — a face's representative point (first half-edge midpoint pushed
//!    toward the enclosed region, by at least the chord-sagitta band the winding
//!    sampling cuts into concave edges) is tested against every other face by
//!    winding number; the smallest containing face is the direct parent. The lattice
//!    is global across components.
//! 6. **Profiles** — every face becomes a profile: its own orbit is the outer loop,
//!    its direct children's orbits are the void loops, listed before it (§22.4). Area and
//!    moments come from Green's-theorem integrals — exact polynomial forms on lines
//!    and the circle family, adaptive Simpson on NURBS — with child moments
//!    subtracted.
//! 7. **Enumeration** — by the minimum entity id of the outer-loop curves, area as
//!    tie-break, discovery order (§22.4/§22.5, item 67).
//!
//! Everything is reported in sketch space; the fixtures use identity placement.
//!
//! # Divergences (final report)
//!
//! - `ProfileCurve::geometry` returns the source curve untrimmed; the trimmed span is
//!   the `[start_parameter, end_parameter]` range of that curve.
//! - `Plane3` is this crate's minimal plane (origin + normal); cw-geom's `Plane`
//!   carries a cached frame and result-returning constructors the model does not use.
//! - Bounding boxes are sampled (endpoints exact, interior sampled): documented
//!   approximate, not an UNCERTAIN item.
//! - `entityToken`, `face` (BRepFace), `assemblyContext`/`nativeObject`/
//!   `createForAssemblyContext` and proxy members are skipped (module docs, not items).

use crate::entity::{CurveGeometry, EntityId, SketchId};
use crate::sketch::Sketch;
use cw_geom::{Curve3D, Curve3DType};
use cw_math::{CurveEvaluator, Point3, Vector3};
use std::f64::consts::{PI, TAU};

/// Fusion's absolute merge tolerance, centimetres (spec §14; item 69).
const MERGE_TOL_CM: f64 = 1e-4;

/// The representative-point offset used to place a face's interior test point away
/// from its boundary (cm). A face's representative point is the midpoint of the loop's
/// first half-edge pushed perpendicular to the boundary by this distance, toward the
/// enclosed region; containment tests ask whether a face's representative point lies
/// inside another face. The value is an engine-side choice of this lane (item 75).
const REP_OFFSET: f64 = 1e-8;

/// The Simpson panel count for NURBS Green's-theorem integrals. NURBS curves are
/// polynomial on each knot span; the engine integrates over the whole knot range with
/// composite Simpson at this many panels (even count, as Simpson requires). The value
/// is an engine-side choice of this lane (item 75).
const NURBS_SIMPSON_PANELS: usize = 1024;

/// The per-edge sample count for winding-number sampling. Odd, so no sample lands on
/// an edge endpoint when the loop is sampled edge by edge. The value is an engine-side
/// choice of this lane (item 75).
const WINDING_SAMPLES_PER_EDGE: usize = 15;

/// Simpson-rule composite integration of `f` over `[a, b]` with
/// [`NURBS_SIMPSON_PANELS`] panels (even count, as the rule requires).
fn simpson(a: f64, b: f64, f: impl Fn(f64) -> f64) -> f64 {
    let n = NURBS_SIMPSON_PANELS;
    let h = (b - a) / n as f64;
    let mut total = f(a) + f(b);
    for i in 1..n {
        let x = a + h * i as f64;
        total += if i % 2 == 1 { 4.0 * f(x) } else { 2.0 * f(x) };
    }
    total * h / 3.0
}

// ────────────────────────────── §14.1–14.4 — model types ──────────────────────────────

/// The areas and centroid of a profile, at the accuracy the caller asked for
/// (§14.4 `AreaProperties`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AreaProperties {
    area: f64,
    perimeter: f64,
    centroid: Point3,
}

impl AreaProperties {
    /// The profile area (cm²). Holes subtract; the result is non-negative for the
    /// engine's lattice.
    #[must_use]
    pub fn area(&self) -> f64 {
        self.area
    }

    /// The profile perimeter (cm): the summed length of every loop's span set.
    #[must_use]
    pub fn perimeter(&self) -> f64 {
        self.perimeter
    }

    /// The profile centroid (cm), in sketch space. Holes subtract their moments.
    #[must_use]
    pub fn centroid(&self) -> Point3 {
        self.centroid
    }
}

/// The calculation-accuracy tier a property request carries (§14.4). The lower two
/// tiers measure the perimeter along the boundary tessellation, the upper two
/// precisely; the area is exact at every tier (item 74).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CalculationAccuracy {
    /// Default tier.
    #[default]
    Low,
    /// Mid tier.
    Medium,
    /// High tier.
    High,
    /// Highest tier.
    VeryHigh,
}

/// A computed region of a sketch (§14): exactly one outer loop plus zero or more
/// inner (void) loops. Profiles hold no sketch references; back-links are arena
/// indices plus the owning sketch id.
#[derive(Clone, Debug)]
pub struct Profile {
    loops: Vec<ProfileLoop>,
    sketch: SketchId,
    /// The properties at the higher accuracy tiers (exact area, precise perimeter).
    area: AreaProperties,
    /// The perimeter measured along the boundary tessellation (the lower tiers).
    coarse_perimeter: f64,
}

impl Profile {
    /// The profile's single outer loop (§14.2: a profile has exactly one): the loop
    /// flagged outer, wherever it sits in [`profile_loops`](Self::profile_loops).
    #[must_use]
    pub fn outer_loop(&self) -> &ProfileLoop {
        self.loops
            .iter()
            .find(|l| l.is_outer)
            .expect("every profile has an outer loop")
    }

    /// The profile's loops (§14.2 `profileLoops`): 0..n inner (void) loops first, then
    /// the one outer loop (§22.4: inner loops precede the outer one).
    #[must_use]
    pub fn profile_loops(&self) -> ProfileLoops<'_> {
        ProfileLoops { loops: &self.loops }
    }

    /// The owning sketch id.
    #[must_use]
    pub fn parent_sketch(&self) -> SketchId {
        self.sketch
    }

    /// The profile's bounding box (§14.1, sketch space). Sampled: exact at endpoints,
    /// sampled over each span (documented approximate; item 75).
    #[must_use]
    pub fn bounding_box(&self) -> cw_math::BoundingBox3 {
        let mut bb = cw_math::BoundingBox3::EMPTY;
        for loop_ in &self.loops {
            bb.combine(&loops_bbox(loop_));
        }
        bb
    }

    /// The sketch plane the profile lies in (§14.1): the sketch-space XY plane, in
    /// sketch space regardless of the sketch's placement.
    #[must_use]
    pub fn plane(&self) -> &'static Plane3 {
        &PLANE_Z
    }

    /// True when the profile's plane is the sketch plane (§14.1 `isOnSketchPlane`).
    #[must_use]
    pub fn is_on_sketch_plane(&self) -> bool {
        true
    }

    /// Area, perimeter and centroid at the requested accuracy (§14.4, §22.5). The area
    /// and centroid are exact at every tier. The perimeter is precise at the High and
    /// VeryHigh tiers; at Low and Medium it is measured along the boundary tessellation
    /// (chords within the merge tolerance of the curve), so it reads slightly short on
    /// curved boundaries, as the reference does (item 74).
    #[must_use]
    pub fn area_properties(&self, accuracy: CalculationAccuracy) -> AreaProperties {
        match accuracy {
            CalculationAccuracy::Low | CalculationAccuracy::Medium => AreaProperties {
                perimeter: self.coarse_perimeter,
                ..self.area
            },
            CalculationAccuracy::High | CalculationAccuracy::VeryHigh => self.area,
        }
    }
}

/// One closed loop of a profile (§14.3): an outer boundary or a void.
#[derive(Clone, Debug)]
pub struct ProfileLoop {
    curves: Vec<ProfileCurve>,
    is_outer: bool,
    index: ProfileLoopId,
    parent_profile: ProfileId,
    parent_sketch: SketchId,
}

impl ProfileLoop {
    /// True for the outer loop, false for a void loop (§14.3 `isOuter`).
    #[must_use]
    pub fn is_outer(&self) -> bool {
        self.is_outer
    }

    /// The loop's curves (§14.3 `profileCurves`), in traversal order (the starting
    /// curve is unpinned, U-72).
    #[must_use]
    pub fn profile_curves(&self) -> ProfileCurves<'_> {
        ProfileCurves {
            curves: &self.curves,
        }
    }

    /// This loop's index within its profile.
    #[must_use]
    pub fn index(&self) -> ProfileLoopId {
        self.index
    }

    /// The profile this loop belongs to.
    #[must_use]
    pub fn parent_profile(&self) -> ProfileId {
        self.parent_profile
    }

    /// The owning sketch id.
    #[must_use]
    pub fn parent_sketch(&self) -> SketchId {
        self.parent_sketch
    }

    /// The loop's bounding box (sketch space).
    #[must_use]
    pub fn bounding_box(&self) -> cw_math::BoundingBox3 {
        loops_bbox(self)
    }
}

/// The loop collection of a profile (§14.2 `profileLoops`): exactly one outer loop
/// plus 0..n inner (void) loops. `item` and `count` follow the §14.4 collection
/// pattern; `item` returns `None` for an invalid index.
#[derive(Clone, Copy, Debug)]
pub struct ProfileLoops<'a> {
    loops: &'a [ProfileLoop],
}

impl<'a> ProfileLoops<'a> {
    /// Number of loops: the outer loop first, then the void loops.
    #[must_use]
    pub fn count(&self) -> usize {
        self.loops.len()
    }

    /// The loop at `index`, or `None` when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&'a ProfileLoop> {
        self.loops.get(index)
    }

    /// Iterate the loops.
    pub fn iter(&self) -> std::slice::Iter<'a, ProfileLoop> {
        self.loops.iter()
    }
}

/// The curve collection of a profile loop (§14.3/§14.4 `profileCurves`): the loop's
/// spans in traversal order. `item` and `count` per §14.4; `item` returns `None` for
/// an invalid index.
#[derive(Clone, Copy, Debug)]
pub struct ProfileCurves<'a> {
    curves: &'a [ProfileCurve],
}

impl<'a> ProfileCurves<'a> {
    /// Number of curves in the loop.
    #[must_use]
    pub fn count(&self) -> usize {
        self.curves.len()
    }

    /// The curve at `index`, or `None` when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&'a ProfileCurve> {
        self.curves.get(index)
    }

    /// Iterate the curves.
    pub fn iter(&self) -> std::slice::Iter<'a, ProfileCurve> {
        self.curves.iter()
    }
}

/// One span of a loop (§14.3 `ProfileCurve`): a trimmed piece of a sketch curve.
///
/// `geometry()` returns the source curve untrimmed; the trimmed span is the
/// `[start_parameter, end_parameter]` range of that curve. The §14.3 member list does
/// not pin the representation, so this is a divergence of this lane (final report).
#[derive(Clone, Debug)]
pub struct ProfileCurve {
    geometry: CurveGeometry,
    start_parameter: f64,
    end_parameter: f64,
    entity: EntityId,
    parent_loop: ProfileLoopId,
    parent_profile: ProfileId,
    parent_sketch: SketchId,
}

impl ProfileCurve {
    /// The source curve of this span, untrimmed (see the type docs).
    #[must_use]
    pub fn geometry(&self) -> &CurveGeometry {
        &self.geometry
    }

    /// The trimmed span's start parameter on the source curve.
    #[must_use]
    pub fn start_parameter(&self) -> f64 {
        self.start_parameter
    }

    /// The trimmed span's end parameter on the source curve.
    #[must_use]
    pub fn end_parameter(&self) -> f64 {
        self.end_parameter
    }

    /// The source sketch entity's id (§14.3 `sketchEntity`).
    #[must_use]
    pub fn sketch_entity(&self) -> EntityId {
        self.entity
    }

    /// The loop this curve belongs to.
    #[must_use]
    pub fn parent_profile_loop(&self) -> ProfileLoopId {
        self.parent_loop
    }

    /// The profile this curve belongs to.
    #[must_use]
    pub fn parent_profile(&self) -> ProfileId {
        self.parent_profile
    }

    /// The owning sketch id.
    #[must_use]
    pub fn parent_sketch(&self) -> SketchId {
        self.parent_sketch
    }

    /// The span's curve type (§14.3 `geometryType`).
    #[must_use]
    pub fn geometry_type(&self) -> Curve3DType {
        geometry_type_of(&self.geometry)
    }

    /// The span's bounding box (sketch space).
    #[must_use]
    pub fn bounding_box(&self) -> cw_math::BoundingBox3 {
        span_bbox(self)
    }
}

/// A profile id within its sketch (arena index).
pub type ProfileId = usize;
/// A profile-loop id within its profile (arena index).
pub type ProfileLoopId = usize;

/// The profile collection of a sketch (§14): a snapshot, so membership and order are
/// stable for the life of the collection (§14.1).
#[derive(Clone, Debug)]
pub struct Profiles<'a> {
    sketch: &'a Sketch,
    profiles: Vec<Profile>,
}

impl<'a> Profiles<'a> {
    pub(crate) fn from_sketch(sketch: &'a Sketch) -> Self {
        let profiles = ProfileEngine::new(sketch).compute();
        Self { sketch, profiles }
    }

    /// Number of profiles in the collection.
    #[must_use]
    pub fn count(&self) -> usize {
        self.profiles.len()
    }

    /// The profile at `index`, or `None` when out of range — without recording an
    /// error (§14.1).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&Profile> {
        self.profiles.get(index)
    }

    /// The owning sketch id.
    #[must_use]
    pub fn parent_sketch(&self) -> SketchId {
        self.sketch.id()
    }

    /// Iterate the profiles in enumeration order.
    pub fn iter(&self) -> std::slice::Iter<'_, Profile> {
        self.profiles.iter()
    }
}

/// A plane in sketch space (§14.1). cw-geom's `Plane` carries a cached frame and
/// result-returning constructors; the profile model only needs origin + normal, so
/// this crate carries the minimal form (divergence: final report).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane3 {
    origin: Point3,
    normal: Vector3,
}

impl Plane3 {
    /// The plane through `origin` with the given unit `normal`.
    #[must_use]
    pub fn new(origin: Point3, normal: Vector3) -> Self {
        Self { origin, normal }
    }

    /// The plane's origin.
    #[must_use]
    pub fn origin(&self) -> Point3 {
        self.origin
    }

    /// The plane's normal.
    #[must_use]
    pub fn normal(&self) -> Vector3 {
        self.normal
    }
}

/// The sketch-plane constant: the sketch-space XY plane.
static PLANE_Z: Plane3 = Plane3 {
    origin: Point3::ORIGIN,
    normal: Vector3::Z,
};

// ────────────────────────────── §14 engine ──────────────────────────────

/// A boundary curve of the boundary set, mapped to sketch space.
struct BoundaryCurve {
    entity: EntityId,
    curve: Curve3D,
    geometry: CurveGeometry,
    t0: f64,
    t1: f64,
    /// The curve's period when it is closed (full circle/ellipse), else `None`.
    period: Option<f64>,
}

/// A trimmed span of a boundary curve: the parameter interval plus its two vertex
/// slots (vertex slots are shared between spans of intersecting curves and endpoints).
struct Span {
    curve: usize,
    start: f64,
    end: f64,
    start_vertex: usize,
    end_vertex: usize,
}

/// A dart: a span with a traversal direction.
#[derive(Clone, Copy, Debug)]
struct Dart {
    span: usize,
    forward: bool,
}

impl Dart {
    fn of(index: usize) -> Self {
        Self {
            span: index / 2,
            forward: index % 2 == 1,
        }
    }

    fn index(&self) -> usize {
        self.span * 2 + usize::from(self.forward)
    }
}

/// The 2D frame of a component plane: origin, u, v.
struct Frame {
    origin: Point3,
    u: Vector3,
    v: Vector3,
}

impl Frame {
    fn new(plane: &Plane3) -> Self {
        let n = plane.normal();
        // u: any unit vector perpendicular to n; v = n × u (right-handed).
        let u = if n.x.abs() < 0.9 {
            n.cross(Vector3::X).normalized()
        } else {
            n.cross(Vector3::Y).normalized()
        };
        let v = n.cross(u);
        Self {
            origin: plane.origin(),
            u,
            v,
        }
    }

    /// Project a sketch-space point into plane coordinates.
    fn project(&self, p: Point3) -> (f64, f64) {
        let d = p - self.origin;
        (d.dot(self.u), d.dot(self.v))
    }
}

/// The profile engine: one pass over a sketch's boundary set.
struct ProfileEngine<'a> {
    sketch: &'a Sketch,
    frame: Frame,
    curves: Vec<BoundaryCurve>,
    /// Per-curve sorted cut parameters (endpoints, intersections, synthetic seams).
    cuts: Vec<Vec<f64>>,
    spans: Vec<Span>,
    /// Dart lists keyed by tail vertex.
    darts_at: Vec<Vec<Dart>>,
    /// Face orbits: (span, forward) dart cycles.
    faces: Vec<Vec<Dart>>,
    face_area2: Vec<f64>,
    face_rep: Vec<(f64, f64)>,
    /// Containment lattice: face -> direct parent (None = root).
    parent_of: Vec<Option<usize>>,
}

impl<'a> ProfileEngine<'a> {
    fn new(sketch: &'a Sketch) -> Self {
        let frame = Frame::new(&PLANE_Z);
        let mut curves = Vec::new();
        for entity in &sketch.entities {
            let crate::entity::SketchEntity::Curve(sc) = entity else {
                continue;
            };
            if sc.is_construction || !sc.is2d() {
                continue;
            }
            let Some(curve) = curve_to_curve3d(sc.geometry()) else {
                continue;
            };
            let range = curve.parameter_range();
            let period = curve.period();
            curves.push(BoundaryCurve {
                entity: sc.id(),
                curve,
                geometry: sc.geometry().clone(),
                t0: range.start,
                t1: range.end,
                period,
            });
        }
        let n_curves = curves.len();
        Self {
            sketch,
            frame,
            curves,
            cuts: vec![Vec::new(); n_curves],
            spans: Vec::new(),
            darts_at: Vec::new(),
            faces: Vec::new(),
            face_area2: Vec::new(),
            face_rep: Vec::new(),
            parent_of: Vec::new(),
        }
    }

    /// Compute every profile of the sketch (§14.1): the enumeration rule of
    /// §22.4/§22.5 applied to the face lattice.
    fn compute(mut self) -> Vec<Profile> {
        if self.curves.is_empty() {
            return Vec::new();
        }
        self.collect_cuts();
        self.build_spans();
        self.build_darts();
        self.walk_faces();
        self.build_lattice();
        self.assemble()
    }

    /// Endpoints and analytic intersections become cut parameters per curve. Closed
    /// curves carry their seam as one vertex (`t0 + period` maps back to `t0`); an
    /// uncut closed curve gets a synthetic midpoint cut so its full-circle face is a
    /// normal orbit. Intersections are closed-form solvers (line–line, line–conic,
    /// conic–conic); NURBS-family pairs have no analytic solver (item 72).
    fn collect_cuts(&mut self) {
        for (i, c) in self.curves.iter().enumerate() {
            self.cuts[i].push(c.t0);
            match c.period {
                // Closed curve: carry the range end too; it folds onto t0 at the
                // vertex slot, and the window structure needs it to cover the seam.
                Some(period) => self.cuts[i].push(c.t0 + period),
                None => self.cuts[i].push(c.t1),
            }
        }
        for i in 0..self.curves.len() {
            for j in i + 1..self.curves.len() {
                for (ta, tb) in
                    intersection_parameters(&self.curves[i].curve, &self.curves[j].curve)
                {
                    self.push_cut(i, ta);
                    self.push_cut(j, tb);
                }
            }
        }
        for (i, c) in self.curves.iter().enumerate() {
            // Synthetic midpoint for uncut closed curves.
            if let Some(period) = c.period {
                let interior = self.cuts[i]
                    .iter()
                    .any(|&t| (t - c.t0).abs() > MERGE_TOL_CM && (t - c.t1).abs() > MERGE_TOL_CM);
                if !interior {
                    self.cuts[i].push(c.t0 + period / 2.0);
                }
            }
        }
        for (i, cuts) in self.cuts.iter_mut().enumerate() {
            let c = &self.curves[i];
            cuts.retain(|&t| t >= c.t0 - MERGE_TOL_CM && t <= c.t1 + MERGE_TOL_CM);
            cuts.sort_by(f64::total_cmp);
            cuts.dedup_by(|a, b| (*a - *b).abs() <= MERGE_TOL_CM);
        }
    }

    /// Push one intersection parameter onto curve `i`, mapped into its range.
    fn push_cut(&mut self, i: usize, t: f64) {
        let c = &self.curves[i];
        let t = match c.period {
            Some(period) => c.t0 + (t - c.t0).rem_euclid(period),
            None => t,
        };
        if t >= c.t0 - MERGE_TOL_CM && t <= c.t1 + MERGE_TOL_CM {
            self.cuts[i].push(t);
        }
    }

    /// Cut every curve at its cut parameters; each piece is a span with vertex slots
    /// shared at intersections and endpoints.
    fn build_spans(&mut self) {
        // One slot per distinct vertex position: a slot is shared across curves when
        // their curve points coincide within the merge tolerance, so orbits connect
        // at corners and at analytic intersections (item 69).
        let mut slots: Vec<Point3> = Vec::new();
        for (i, cuts) in self.cuts.clone().into_iter().enumerate() {
            for w in cuts.windows(2) {
                let (a, b) = (w[0], w[1]);
                if (b - a) <= MERGE_TOL_CM {
                    continue;
                }
                let start_vertex = self.vertex_slot(&mut slots, i, a);
                let end_vertex = self.vertex_slot(&mut slots, i, b);
                self.spans.push(Span {
                    curve: i,
                    start: a,
                    end: b,
                    start_vertex,
                    end_vertex,
                });
            }
        }
    }

    /// The vertex slot of curve `i` at parameter `t`: seam parameters fold onto one
    /// slot, and an existing slot whose point coincides within the merge tolerance is
    /// reused (item 69).
    fn vertex_slot(&self, slots: &mut Vec<Point3>, curve: usize, t: f64) -> usize {
        let c = &self.curves[curve];
        let mapped = match c.period {
            Some(period) => c.t0 + (t - c.t0).rem_euclid(period),
            None => t,
        };
        // Cuts sit within the merge tolerance of the range ends; clamp so endpoint
        // noise never evaluates outside the curve's domain.
        let point = c
            .curve
            .point_at(mapped.clamp(c.t0, c.t1))
            .unwrap_or(Point3::ORIGIN);
        for (idx, &p) in slots.iter().enumerate() {
            if point.distance_to(p) <= MERGE_TOL_CM {
                return idx;
            }
        }
        slots.push(point);
        slots.len() - 1
    }

    /// Both directions of every span become darts, listed at their tail vertex.
    fn build_darts(&mut self) {
        let n_vertices = self
            .spans
            .iter()
            .flat_map(|s| [s.start_vertex, s.end_vertex])
            .max()
            .map(|m| m + 1)
            .unwrap_or(0);
        self.darts_at = vec![Vec::new(); n_vertices];
        for (s, span) in self.spans.iter().enumerate() {
            let forward = Dart {
                span: s,
                forward: true,
            };
            let backward = Dart {
                span: s,
                forward: false,
            };
            self.darts_at[span.start_vertex].push(forward);
            self.darts_at[span.end_vertex].push(backward);
        }
    }

    /// Walk closed orbits: from each unassigned dart, follow the turn rule at every
    /// vertex until the orbit closes on the seed. The next dart at a vertex is the one
    /// whose tangent angle at the shared vertex is the largest strictly less than the
    /// arrival angle plus π (cyclically), else the largest overall. Cycles are faces;
    /// paths and entries into other orbits are rejected and their darts released.
    fn walk_faces(&mut self) {
        let n_darts = self.spans.len() * 2;
        let mut assigned = vec![false; n_darts];
        for seed in 0..n_darts {
            if assigned[seed] {
                continue;
            }
            let mut orbit = vec![Dart::of(seed)];
            assigned[seed] = true;
            let mut current = orbit[0];
            loop {
                let head = self.dart_head(current);
                let theta_r = self.dart_travel_angle(current) + PI;
                let mut next: Option<(f64, Dart)> = None;
                let mut fallback: Option<(f64, Dart)> = None;
                for &cand in &self.darts_at[head] {
                    if cand.span == current.span {
                        // The arriving span's own reversal: degenerate, never a face turn.
                        continue;
                    }
                    let theta = self.dart_tail_angle(cand);
                    let d = (theta_r - theta).rem_euclid(TAU);
                    if d > 1e-12 && d < TAU - 1e-12 && next.is_none_or(|(nd, _)| d < nd) {
                        next = Some((d, cand));
                    }
                    if fallback.is_none_or(|(ft, _)| theta > ft) {
                        fallback = Some((theta, cand));
                    }
                }
                match next.map(|(_, d)| d).or_else(|| fallback.map(|(_, d)| d)) {
                    None => break, // dead end: open orbit, not a face
                    Some(dart) => {
                        let idx = dart.index();
                        if idx == seed || assigned[idx] {
                            break; // closed on the seed, or entered another orbit
                        }
                        assigned[idx] = true;
                        orbit.push(dart);
                        current = dart;
                    }
                }
                if orbit.len() > n_darts {
                    break; // safety: orbits are bounded by dart count
                }
            }
            let closed = self.orbit_is_closed(&orbit);
            let area2 = if closed {
                orbit.iter().map(|&d| self.span_area2(d)).sum::<f64>()
            } else {
                0.0
            };
            // An orbit with positive (counter-clockwise) Green's area is the
            // boundary of the face to its left; the reversed orbit of the same
            // boundary is the outside traversal (negative area) and is dropped,
            // so each face is counted once without extra bookkeeping.
            if closed && area2 > 1e-14 {
                self.face_area2.push(area2);
                self.face_rep.push((0.0, 0.0));
                self.parent_of.push(None);
                self.faces.push(orbit);
            } else {
                for dart in orbit {
                    assigned[dart.index()] = false;
                }
            }
        }
    }

    /// The vertex a dart points at.
    fn dart_head(&self, dart: Dart) -> usize {
        let span = &self.spans[dart.span];
        if dart.forward {
            span.end_vertex
        } else {
            span.start_vertex
        }
    }

    /// The travel-direction tangent angle (in the component plane) of a dart at its
    /// head: the span tangent at the head, reversed for backward darts.
    fn dart_travel_angle(&self, dart: Dart) -> f64 {
        let span = &self.spans[dart.span];
        let at = if dart.forward { span.end } else { span.start };
        let Ok(d) = self.curves[span.curve].curve.evaluate(at, 1) else {
            return 0.0;
        };
        let (mut tx, mut ty) = (d.d1.dot(self.frame.u), d.d1.dot(self.frame.v));
        if !dart.forward {
            tx = -tx;
            ty = -ty;
        }
        ty.atan2(tx)
    }

    /// The travel-direction tangent angle of a dart at its TAIL: the vertex the dart
    /// leaves. Turn-rule candidates are compared here — a span's head and tail
    /// tangents are opposite on half-circle spans, so evaluating candidates at their
    /// head would flip every comparison by π.
    fn dart_tail_angle(&self, dart: Dart) -> f64 {
        let span = &self.spans[dart.span];
        let at = if dart.forward { span.start } else { span.end };
        let Ok(d) = self.curves[span.curve].curve.evaluate(at, 1) else {
            return 0.0;
        };
        let (mut tx, mut ty) = (d.d1.dot(self.frame.u), d.d1.dot(self.frame.v));
        if !dart.forward {
            tx = -tx;
            ty = -ty;
        }
        ty.atan2(tx)
    }

    /// True when an orbit is a closed loop: its last dart's head is its first dart's
    /// tail (the orbit returns to the seed).
    fn orbit_is_closed(&self, orbit: &[Dart]) -> bool {
        let last = orbit[orbit.len() - 1];
        let first = orbit[0];
        let span = &self.spans[first.span];
        let first_tail = if first.forward {
            span.start_vertex
        } else {
            span.end_vertex
        };
        self.dart_head(last) == first_tail
    }

    /// Containment lattice: for every pair of faces, ask whether one contains the
    /// other's representative point; direct parents are the smallest containing faces.
    fn build_lattice(&mut self) {
        let n = self.faces.len();
        for i in 0..n {
            self.face_rep[i] = self.face_representative(i);
        }
        for i in 0..n {
            let mut best: Option<(usize, f64)> = None;
            for j in 0..n {
                if i == j {
                    continue;
                }
                if self.face_contains(j, self.face_rep[i]) {
                    // j contains i; keep the smallest containing face (deepest).
                    let area = self.face_area2[j].abs();
                    if best.is_none_or(|(_, ba)| area < ba) {
                        best = Some((j, area));
                    }
                }
            }
            self.parent_of[i] = best.map(|(j, _)| j);
        }
    }

    /// The representative point of face `i`: the midpoint of the orbit's first
    /// half-edge pushed perpendicular to the boundary toward the enclosed region
    /// (item 75). The inward side is the left of travel for the (normalised,
    /// counter-clockwise) orbit.
    fn face_representative(&self, i: usize) -> (f64, f64) {
        let orbit = &self.faces[i];
        let dart = orbit[0];
        let span = &self.spans[dart.span];
        let mid_t = (span.start + span.end) / 2.0;
        let curve = &self.curves[span.curve];
        // Chord endpoints: exact on every curve family; the midpoint of the chord is
        // the fallback position (evaluation cannot fail for spans built from cuts).
        let pa = curve.curve.point_at(span.start).unwrap_or(Point3::ORIGIN);
        let pb = curve.curve.point_at(span.end).unwrap_or(Point3::ORIGIN);
        let point = curve
            .curve
            .point_at(mid_t)
            .unwrap_or_else(|_| pa + (pb - pa) * 0.5);
        let mut tangent = curve
            .curve
            .evaluate(mid_t, 1)
            .map(|d| d.d1)
            .unwrap_or(pb - pa);
        if !dart.forward {
            tangent *= -1.0;
        }
        let (px, py) = self.frame.project(point);
        let (tx, ty) = (tangent.dot(self.frame.u), tangent.dot(self.frame.v));
        // Inward normal: left of travel for the normalised counter-clockwise orbit.
        let (ix, iy) = (-ty, tx);
        let len = ix.hypot(iy).max(f64::EPSILON);
        // The winding test samples every edge as a chord polygon; on a concave
        // edge the chords cut into the face by up to the chord sagitta, so the
        // representative point must clear that band or a neighbouring face can
        // swallow it. Offset by at least twice the largest sagitta of this span
        // under the winding sampling.
        let sag = self.span_chord_sagitta(span);
        let offset = REP_OFFSET.max(2.0 * sag + REP_OFFSET);
        (px + ix / len * offset, py + iy / len * offset)
    }

    /// Largest distance from a chord to its arc under the winding sampling
    /// (`WINDING_SAMPLES_PER_EDGE` intervals) — the band the sampled boundary
    /// can cut into the face on a concave edge.
    fn span_chord_sagitta(&self, span: &Span) -> f64 {
        let n = WINDING_SAMPLES_PER_EDGE;
        let curve = &self.curves[span.curve].curve;
        let mut max_sag: f64 = 0.0;
        for i in 0..n {
            let t0 = span.start + (span.end - span.start) * (i as f64 / n as f64);
            let t1 = span.start + (span.end - span.start) * ((i + 1) as f64 / n as f64);
            let (Ok(pa), Ok(pb), Ok(pm)) = (
                curve.point_at(t0),
                curve.point_at(t1),
                curve.point_at((t0 + t1) / 2.0),
            ) else {
                continue;
            };
            let chord = pb - pa;
            let to_mid = pm - pa;
            let d = chord.length_squared().sqrt();
            if d <= f64::EPSILON {
                continue;
            }
            let cross_x = chord.y * to_mid.z - chord.z * to_mid.y;
            let cross_y = chord.z * to_mid.x - chord.x * to_mid.z;
            let cross_z = chord.x * to_mid.y - chord.y * to_mid.x;
            let sag: f64 = cross_x.hypot(cross_y.hypot(cross_z)) / d;
            max_sag = max_sag.max(sag);
        }
        max_sag
    }

    /// True when face `j` contains the plane point `q` (winding number non-zero).
    fn face_contains(&self, j: usize, q: (f64, f64)) -> bool {
        let orbit = &self.faces[j];
        let mut total = 0.0;
        let mut prev: Option<(f64, f64)> = None;
        for &dart in orbit {
            let span = &self.spans[dart.span];
            let curve = &self.curves[span.curve];
            let n = WINDING_SAMPLES_PER_EDGE;
            for i in 0..=n {
                let frac = i as f64 / n as f64;
                let t = if dart.forward {
                    span.start + (span.end - span.start) * frac
                } else {
                    span.end + (span.start - span.end) * frac
                };
                let Ok(pt) = curve.curve.point_at(t) else {
                    continue;
                };
                let p = self.frame.project(pt);
                if let Some((x0, y0)) = prev {
                    let a0 = (y0 - q.1).atan2(x0 - q.0);
                    let a1 = (p.1 - q.1).atan2(p.0 - q.0);
                    // Wrap each increment to (−π, π]: raw differences telescope to
                    // zero on a closed loop; the wrapped sum is the total turning.
                    let mut d = a1 - a0;
                    if d > PI {
                        d -= TAU;
                    } else if d <= -PI {
                        d += TAU;
                    }
                    total += d;
                }
                prev = Some(p);
            }
        }
        (total / TAU).round() != 0.0
    }

    /// Assemble faces into profiles: every face becomes a profile; its own orbit is
    /// the outer loop, its direct children's orbits are the void loops (inner-first,
    /// §22.4). Enumeration: minimum outer-loop entity id, area tie-break, discovery
    /// order (item 67).
    fn assemble(self) -> Vec<Profile> {
        let n = self.faces.len();
        let mut children: Vec<Vec<usize>> = vec![Vec::new(); n];
        for (i, parent) in self.parent_of.iter().enumerate() {
            if let Some(p) = parent {
                children[*p].push(i);
            }
        }
        let mut profiles = Vec::with_capacity(n);
        for face in 0..n {
            let mut loops = Vec::new();
            for &child in &children[face] {
                // Clone: the child's orbit is also the child's own outer loop.
                let darts = self.faces[child].clone();
                loops.push(self.build_loop(darts, false, loops.len(), profiles.len()));
            }
            // The void loops come first and the outer loop last (§22.4).
            let outer_darts = self.faces[face].clone();
            loops.push(self.build_loop(outer_darts, true, loops.len(), profiles.len()));
            for (index, loop_) in loops.iter_mut().enumerate() {
                loop_.index = index;
                for curve in &mut loop_.curves {
                    curve.parent_loop = index;
                }
            }
            let (area, perimeter, coarse_perimeter, centroid) =
                self.profile_properties(face, &children[face]);
            profiles.push(Profile {
                loops,
                sketch: self.sketch.id(),
                area: AreaProperties {
                    area,
                    perimeter,
                    centroid,
                },
                coarse_perimeter,
            });
        }
        // Enumeration order (item 67): minimum outer-loop entity id, then area
        // (tie-break), then discovery order (stable).
        let key = |p: &Profile| -> (usize, f64) {
            let min_id = p
                .outer_loop()
                .profile_curves()
                .iter()
                .map(ProfileCurve::sketch_entity)
                .min()
                .unwrap_or(usize::MAX);
            (min_id, p.area.area)
        };
        profiles.sort_by(|a, b| {
            let (ida, ar) = key(a);
            let (idb, br) = key(b);
            ida.cmp(&idb)
                .then_with(|| ar.partial_cmp(&br).unwrap_or(std::cmp::Ordering::Equal))
        });
        profiles
    }

    /// Build a [`ProfileLoop`] from a dart orbit. Consecutive darts on one source
    /// curve merge into a single [`ProfileCurve`]: a closed curve cut into spans is
    /// one sketch entity, and the orbit traversal order is preserved. Parameters are
    /// accumulated unfolded so seam crossings stay contiguous.
    fn build_loop(
        &self,
        darts: Vec<Dart>,
        is_outer: bool,
        index: ProfileLoopId,
        profile: ProfileId,
    ) -> ProfileLoop {
        let mut curves = Vec::with_capacity(darts.len());
        // Current same-curve run: (curve, lo, hi, running-forward), lo ≤ hi.
        let mut run: Option<(usize, f64, f64, bool)> = None;
        for dart in darts {
            let span = &self.spans[dart.span];
            let (dtail, dhead) = if dart.forward {
                (span.start, span.end)
            } else {
                (span.end, span.start)
            };
            match &mut run {
                Some((c, lo, hi, forward)) if *c == span.curve => {
                    // Adjacent darts share a vertex, so the dart's tail sits at the
                    // run's head modulo the period; unfold it onto the run.
                    let period = self.curves[span.curve].period.unwrap_or(0.0);
                    let (mut utail, mut uhead) = (dtail, dhead);
                    if period > 0.0 {
                        if *forward {
                            while utail < *hi - MERGE_TOL_CM {
                                utail += period;
                                uhead += period;
                            }
                        } else {
                            while utail > *lo + MERGE_TOL_CM {
                                utail -= period;
                                uhead -= period;
                            }
                        }
                    }
                    if *forward {
                        *hi = (*hi).max(uhead.max(utail));
                    } else {
                        *lo = (*lo).min(uhead.min(utail));
                    }
                }
                _ => {
                    if let Some((c, lo, hi, _)) = run.take() {
                        curves.push(self.run_curve(c, lo, hi, index, profile));
                    }
                    run = Some((span.curve, dtail.min(dhead), dtail.max(dhead), dart.forward));
                }
            }
        }
        if let Some((c, lo, hi, _)) = run {
            curves.push(self.run_curve(c, lo, hi, index, profile));
        }
        ProfileLoop {
            curves,
            is_outer,
            index,
            parent_profile: profile,
            parent_sketch: self.sketch.id(),
        }
    }

    /// A [`ProfileCurve`] for a merged run of spans on one source curve. The geometry
    /// is the source entity's untrimmed curve (divergence: the span range is reported,
    /// the geometry is not re-trimmed).
    fn run_curve(
        &self,
        curve: usize,
        start: f64,
        end: f64,
        index: ProfileLoopId,
        profile: ProfileId,
    ) -> ProfileCurve {
        let c = &self.curves[curve];
        ProfileCurve {
            geometry: c.geometry.clone(),
            start_parameter: start,
            end_parameter: end,
            entity: c.entity,
            parent_loop: index,
            parent_profile: profile,
            parent_sketch: self.sketch.id(),
        }
    }

    /// Profile area, perimeter and centroid: face moments minus children moments.
    /// Green's theorem on the doubled moments: `A = area2 / 2`, `x̄ = M2x / area2`,
    /// `ȳ = M2y / area2` (the doubling cancels).
    fn profile_properties(&self, face: usize, children: &[usize]) -> (f64, f64, f64, Point3) {
        let orbit = &self.faces[face];
        let (mut area2, mut mx2, mut my2) = self.orbit_moments(orbit);
        for &child in children {
            let (ca2, cmx2, cmy2) = self.orbit_moments(&self.faces[child]);
            area2 -= ca2;
            mx2 -= cmx2;
            my2 -= cmy2;
        }
        let perimeter: f64 = orbit
            .iter()
            .chain(children.iter().flat_map(|&c| self.faces[c].iter()))
            .map(|&d| self.span_length(d))
            .sum();
        let coarse_perimeter: f64 = orbit
            .iter()
            .chain(children.iter().flat_map(|&c| self.faces[c].iter()))
            .map(|&d| self.span_polyline_length(d))
            .sum();
        let area = (area2 / 2.0).abs();
        let centroid = if area2.abs() > 1e-14 {
            let cx = mx2 / area2;
            let cy = my2 / area2;
            self.frame.origin + self.frame.u * cx + self.frame.v * cy
        } else {
            self.frame.origin
        };
        (area, perimeter, coarse_perimeter, centroid)
    }

    /// Signed area and first moments (M2x = ∮x²y′ dt, M2y = −∮y²x′ dt) of one orbit.
    fn orbit_moments(&self, darts: &[Dart]) -> (f64, f64, f64) {
        let (mut area, mut mx, mut my) = (0.0, 0.0, 0.0);
        for &dart in darts {
            let (a2, m2x, m2y) = self.span_moments(dart);
            area += a2;
            mx += m2x;
            my += m2y;
        }
        (area, mx, my)
    }

    /// Doubled Green's area of one span: the exact polynomial form on lines and the
    /// circle family, Simpson on NURBS.
    fn span_area2(&self, dart: Dart) -> f64 {
        let span = &self.spans[dart.span];
        let curve = &self.curves[span.curve];
        let (a, b) = if dart.forward {
            (span.start, span.end)
        } else {
            (span.end, span.start)
        };
        match &curve.curve {
            Curve3D::Line(line) => {
                let p0 = self
                    .frame
                    .project(line.start_point() + line.direction() * a);
                let p1 = self
                    .frame
                    .project(line.start_point() + line.direction() * b);
                p0.0 * p1.1 - p1.0 * p0.1
            }
            Curve3D::Circle(circle) => self.circle_span_moments(circle, a, b).0,
            Curve3D::Ellipse(circle) => self.circle_span_moments(circle, a, b).0,
            other => simpson(a, b, |t| {
                let (Ok(d), Ok(p)) = (other.evaluate(t, 1), other.point_at(t)) else {
                    return 0.0;
                };
                let (x, y) = self.frame.project(p);
                x * d.d1.dot(self.frame.v) - y * d.d1.dot(self.frame.u)
            }),
        }
    }

    /// Doubled area and first moments of one span: exact polynomial forms on lines
    /// and the circle family, Simpson on NURBS.
    fn span_moments(&self, dart: Dart) -> (f64, f64, f64) {
        let span = &self.spans[dart.span];
        let curve = &self.curves[span.curve];
        let (a, b) = if dart.forward {
            (span.start, span.end)
        } else {
            (span.end, span.start)
        };
        match &curve.curve {
            Curve3D::Line(line) => {
                let p0 = self
                    .frame
                    .project(line.start_point() + line.direction() * a);
                let p1 = self
                    .frame
                    .project(line.start_point() + line.direction() * b);
                let (x0, y0) = p0;
                let (x1, y1) = p1;
                // A = x0y1 − x1y0; M2x = Δy(x0² + x0x1 + x1²)/3; M2y = −Δx(y0² + y0y1 + y1²)/3.
                let area = x0 * y1 - x1 * y0;
                let mx = (y1 - y0) * (x0 * x0 + x0 * x1 + x1 * x1) / 3.0;
                let my = -(x1 - x0) * (y0 * y0 + y0 * y1 + y1 * y1) / 3.0;
                (area, mx, my)
            }
            Curve3D::Circle(circle) => self.circle_span_moments(circle, a, b),
            Curve3D::Ellipse(circle) => self.circle_span_moments(circle, a, b),
            other => {
                let area = simpson(a, b, |t| {
                    let (Ok(d), Ok(p)) = (other.evaluate(t, 1), other.point_at(t)) else {
                        return 0.0;
                    };
                    let (x, y) = self.frame.project(p);
                    x * d.d1.dot(self.frame.v) - y * d.d1.dot(self.frame.u)
                });
                let mx = simpson(a, b, |t| {
                    let (Ok(d), Ok(p)) = (other.evaluate(t, 1), other.point_at(t)) else {
                        return 0.0;
                    };
                    let (x, _) = self.frame.project(p);
                    x * x * d.d1.dot(self.frame.v)
                });
                let my = simpson(a, b, |t| {
                    let (Ok(d), Ok(p)) = (other.evaluate(t, 1), other.point_at(t)) else {
                        return 0.0;
                    };
                    let (_, y) = self.frame.project(p);
                    -y * y * d.d1.dot(self.frame.u)
                });
                (area, mx, my)
            }
        }
    }

    /// Doubled area and first moments of one circle-family span, by the closed
    /// monomial expansions (see the circle-family integral forms below).
    fn circle_span_moments(&self, circle: &dyn CircleFamily, a: f64, b: f64) -> (f64, f64, f64) {
        let (cx, cy) = self.frame.project(circle.center());
        let (ax, ay) = self.frame.project_a_b(circle, true);
        let (bx, by) = self.frame.project_a_b(circle, false);
        (
            greens_area_circle(cx, cy, ax, ay, bx, by, a, b),
            greens_mx_circle(cx, cy, ax, ay, bx, by, a, b),
            greens_my_circle(cx, cy, ax, ay, bx, by, a, b),
        )
    }

    /// Length of one span (`length_between`: exact on lines and the circle family,
    /// adaptive Gauss–Legendre elsewhere).
    fn span_length(&self, dart: Dart) -> f64 {
        let span = &self.spans[dart.span];
        let curve = &self.curves[span.curve];
        let (a, b) = if dart.forward {
            (span.start, span.end)
        } else {
            (span.end, span.start)
        };
        curve
            .curve
            .length_between(a.min(b), a.max(b))
            .unwrap_or_default()
    }

    /// The length of one span measured along its tessellation: a polyline whose chords
    /// stay within [`MERGE_TOL_CM`] of the curve (the lower accuracy tiers, item 74).
    /// Lines are exact.
    fn span_polyline_length(&self, dart: Dart) -> f64 {
        let span = &self.spans[dart.span];
        let curve = &self.curves[span.curve].curve;
        let (a, b) = (span.start.min(span.end), span.start.max(span.end));
        if let Curve3D::Line(_) = curve {
            return curve.length_between(a, b).unwrap_or_default();
        }
        let point = |t: f64| curve.point_at(t).ok();
        // Start from a few chords so a bulge between two samples is not missed, then
        // split each chord until its midpoint lies within the tolerance of the chord.
        const START: usize = 4;
        const MAX_DEPTH: u32 = 24;
        fn chord(
            point: &dyn Fn(f64) -> Option<Point3>,
            t0: f64,
            p0: Point3,
            t1: f64,
            p1: Point3,
            depth: u32,
        ) -> f64 {
            let tm = 0.5 * (t0 + t1);
            let Some(pm) = point(tm) else {
                return p0.distance_to(p1);
            };
            let d = p1 - p0;
            let len = d.length();
            let height = if len > 0.0 {
                (pm - p0).cross(d).length() / len
            } else {
                pm.distance_to(p0)
            };
            if height <= MERGE_TOL_CM || depth >= MAX_DEPTH {
                return len;
            }
            chord(point, t0, p0, tm, pm, depth + 1) + chord(point, tm, pm, t1, p1, depth + 1)
        }
        let mut total = 0.0;
        for i in 0..START {
            let t0 = a + (b - a) * (i as f64 / START as f64);
            let t1 = a + (b - a) * ((i + 1) as f64 / START as f64);
            let (Some(p0), Some(p1)) = (point(t0), point(t1)) else {
                return curve.length_between(a, b).unwrap_or_default();
            };
            total += chord(&point, t0, p0, t1, p1, 0);
        }
        total
    }
}

impl Frame {
    /// Project a circle-family curve's a-vector (true) or b-vector (false) into plane
    /// coordinates. The a/b vectors are the conic's semi-axis vectors:
    /// `C(t) = center + a·cos t + b·sin t`.
    fn project_a_b(&self, circle: &dyn CircleFamily, a: bool) -> (f64, f64) {
        let v = if a {
            circle.a_vector()
        } else {
            circle.b_vector()
        };
        (v.dot(self.u), v.dot(self.v))
    }
}

/// A circle-family curve (Circle3D or Ellipse3D) reduced to the common
/// `C(t) = center + a·cos t + b·sin t` form.
trait CircleFamily {
    fn center(&self) -> Point3;
    fn a_vector(&self) -> Vector3;
    fn b_vector(&self) -> Vector3;
}

impl CircleFamily for cw_geom::Circle3D {
    fn center(&self) -> Point3 {
        self.center()
    }
    fn a_vector(&self) -> Vector3 {
        self.reference_vector().normalized() * self.radius()
    }
    fn b_vector(&self) -> Vector3 {
        // second_axis = (n × reference).normalized() (cw-geom's util is crate-private).
        self.normal().cross(self.reference_vector()).normalized() * self.radius()
    }
}

impl CircleFamily for cw_geom::Ellipse3D {
    fn center(&self) -> Point3 {
        self.center()
    }
    fn a_vector(&self) -> Vector3 {
        self.major_axis() * self.major_radius()
    }
    fn b_vector(&self) -> Vector3 {
        self.normal().cross(self.major_axis()).normalized() * self.minor_radius()
    }
}

// ────────────────────────── circle-family integral forms ──────────────────────────
//
// With x = cx + ax·c + bx·s and y = cy + ay·c + by·s (c = cos t, s = sin t), the
// Green's integrands expand into monomials c^i s^j (i + j ≤ 3), each with a closed
// antiderivative (the ten-row table pinned by `monomial_antiderivative_table`). The
// composed forms below are verified against Simpson by `circle_family_integrals_exact`.

/// Doubled Green's area ∫(x·y′ − y·x′) dt on the circle family:
/// `A·c + B·s + C·(c² + s²)` with
/// `A = cx·by − cy·bx`, `B = cy·ax − cx·ay`, `C = ax·by − bx·ay`.
#[allow(clippy::too_many_arguments)]
fn greens_area_circle(cx: f64, cy: f64, ax: f64, ay: f64, bx: f64, by: f64, a: f64, b: f64) -> f64 {
    let ca = cx * by - cy * bx;
    let cb = cy * ax - cx * ay;
    let cc = ax * by - bx * ay;
    ca * (b.sin() - a.sin()) + cb * (a.cos() - b.cos()) + cc * (b - a)
}

/// Doubled x-moment M2x = ∫x²y′ dt on the circle family. The expansion
/// `x²·(by·c − ay·s)` collects into
/// `K1·c + K2·s + K3·c² + K4·cs + K5·s² + K6·c³ + K7·c²s + K8·cs² + K9·s³` with
/// `K1 = cx²by`, `K2 = −cx²ay`, `K3 = 2cx·ax·by`, `K4 = 2cx(by·bx − ay·ax)`,
/// `K5 = −2cx·bx·ay`, `K6 = ax²by`, `K7 = ax(2bx·by − ax·ay)`,
/// `K8 = bx(bx·by − 2ax·ay)`, `K9 = −bx²ay`; each monomial integrates by the table.
#[allow(clippy::too_many_arguments)]
fn greens_mx_circle(cx: f64, cy: f64, ax: f64, ay: f64, bx: f64, by: f64, a: f64, b: f64) -> f64 {
    let _ = cy;
    let k1 = cx * cx * by;
    let k2 = -(cx * cx * ay);
    let k3 = 2.0 * cx * ax * by;
    let k4 = 2.0 * cx * (by * bx - ay * ax);
    let k5 = -2.0 * cx * bx * ay;
    let k6 = ax * ax * by;
    let k7 = ax * (2.0 * bx * by - ax * ay);
    let k8 = bx * (bx * by - 2.0 * ax * ay);
    let k9 = -(bx * bx * ay);
    monomial_integral(k1, k2, k3, k4, k5, k6, k7, k8, k9, a, b)
}

/// Doubled y-moment M2y = −∫y²x′ dt on the circle family: the same expansion with
/// `y²·(bx·c − ax·s)`, negated.
#[allow(clippy::too_many_arguments)]
fn greens_my_circle(cx: f64, cy: f64, ax: f64, ay: f64, bx: f64, by: f64, a: f64, b: f64) -> f64 {
    let _ = cx;
    let k1 = cy * cy * bx;
    let k2 = -(cy * cy * ax);
    let k3 = 2.0 * cy * ay * bx;
    let k4 = 2.0 * cy * (bx * by - ax * ay);
    let k5 = -2.0 * cy * by * ax;
    let k6 = ay * ay * bx;
    let k7 = ay * (2.0 * by * bx - ay * ax);
    let k8 = by * (by * bx - 2.0 * ay * ax);
    let k9 = -(by * by * ax);
    -monomial_integral(k1, k2, k3, k4, k5, k6, k7, k8, k9, a, b)
}

/// ∫(K1·c + K2·s + K3·c² + K4·cs + K5·s² + K6·c³ + K7·c²s + K8·cs² + K9·s³) dt over
/// `[a, b]`, by the ten-antiderivative table:
/// `∫c = s`, `∫s = −c`, `∫c² = t/2 + sc/2`, `∫cs = s²/2`, `∫s² = t/2 − sc/2`,
/// `∫c³ = s − s³/3`, `∫c²s = −c³/3`, `∫cs² = s³/3`, `∫s³ = −c + c³/3`.
#[allow(clippy::too_many_arguments)]
fn monomial_integral(
    k1: f64,
    k2: f64,
    k3: f64,
    k4: f64,
    k5: f64,
    k6: f64,
    k7: f64,
    k8: f64,
    k9: f64,
    a: f64,
    b: f64,
) -> f64 {
    let f = |t: f64| -> f64 {
        let (s, c) = (t.sin(), t.cos());
        k1 * s - k2 * c
            + k3 * (t / 2.0 + s * c / 2.0)
            + k4 * s * s / 2.0
            + k5 * (t / 2.0 - s * c / 2.0)
            + k6 * (s - s.powi(3) / 3.0)
            - k7 * c.powi(3) / 3.0
            + k8 * s.powi(3) / 3.0
            + k9 * (-c + c.powi(3) / 3.0)
    };
    f(b) - f(a)
}

// ────────────────────────────── intersections ──────────────────────────────

/// Map a sketch-space curve to its `Curve3D` form, or `None` when the variant has no
/// direct `Curve3D` form (registered absence, item 70: FittedSpline).
fn curve_to_curve3d(geometry: &CurveGeometry) -> Option<Curve3D> {
    match geometry {
        CurveGeometry::Line(line) => cw_geom::Line3D::create(line.start(), line.end())
            .ok()
            .map(Curve3D::Line),
        CurveGeometry::Arc(arc) => Some(Curve3D::Arc(*arc)),
        CurveGeometry::Circle(circle) => Some(Curve3D::Circle(*circle)),
        CurveGeometry::Ellipse(ellipse) => Some(Curve3D::Ellipse(*ellipse)),
        CurveGeometry::EllipticalArc(arc) => Some(Curve3D::EllipticalArc(*arc)),
        CurveGeometry::Conic { nurbs, .. } => Some(Curve3D::Nurbs(nurbs.clone())),
        CurveGeometry::ControlPointSpline {
            degree,
            control_points,
            knots,
        } => cw_geom::NurbsCurve3::create_non_rational(
            control_points,
            *degree as usize,
            knots,
            false,
        )
        .ok()
        .map(Curve3D::Nurbs),
        CurveGeometry::FixedSpline {
            degree,
            control_points,
            knots,
            weights,
            ..
        } => match weights {
            Some(w) => cw_geom::NurbsCurve3::create_rational(
                control_points,
                *degree as usize,
                knots,
                w,
                false,
            )
            .ok()
            .map(Curve3D::Nurbs),
            None => cw_geom::NurbsCurve3::create_non_rational(
                control_points,
                *degree as usize,
                knots,
                false,
            )
            .ok()
            .map(Curve3D::Nurbs),
        },
        CurveGeometry::FittedSpline { .. } => None,
    }
}

/// The `Curve3DType` of a sketch-space curve geometry (§14.3 `geometryType`).
fn geometry_type_of(geometry: &CurveGeometry) -> Curve3DType {
    match geometry {
        CurveGeometry::Line(_) => Curve3DType::Line3D,
        CurveGeometry::Arc(_) => Curve3DType::Arc3D,
        CurveGeometry::Circle(_) => Curve3DType::Circle3D,
        CurveGeometry::Ellipse(_) => Curve3DType::Ellipse3D,
        CurveGeometry::EllipticalArc(_) => Curve3DType::EllipticalArc3D,
        CurveGeometry::Conic { .. }
        | CurveGeometry::ControlPointSpline { .. }
        | CurveGeometry::FixedSpline { .. }
        | CurveGeometry::FittedSpline { .. } => Curve3DType::NurbsCurve3D,
    }
}

/// Analytic intersection parameters between two boundary curves, as
/// `(parameter on a, parameter on b)` pairs. Returns empty when the pair has no
/// analytic solver (NURBS family: item 72).
fn intersection_parameters(a: &Curve3D, b: &Curve3D) -> Vec<(f64, f64)> {
    match (a, b) {
        (Curve3D::Line(l1), Curve3D::Line(l2)) => line_line(l1, l2),
        (Curve3D::Line(l), conic @ (Curve3D::Circle(_) | Curve3D::Ellipse(_))) => {
            line_conic(l, conic)
        }
        (conic @ (Curve3D::Circle(_) | Curve3D::Ellipse(_)), Curve3D::Line(l)) => {
            line_conic(l, conic)
                .into_iter()
                .map(|(t, s)| (s, t))
                .collect()
        }
        (
            conic1 @ (Curve3D::Circle(_) | Curve3D::Ellipse(_)),
            conic2 @ (Curve3D::Circle(_) | Curve3D::Ellipse(_)),
        ) => conic_conic(conic1, conic2),
        _ => Vec::new(),
    }
}

/// Line–line intersection: solve the 2×2 system in the sketch plane; parameters are
/// on each segment's `[0, 1]` range.
fn line_line(a: &cw_geom::Line3D, b: &cw_geom::Line3D) -> Vec<(f64, f64)> {
    let p0 = a.start_point();
    let d1 = a.direction();
    let d2 = b.direction();
    let denom = d1.x * d2.y - d1.y * d2.x;
    if denom.abs() < 1e-14 {
        return Vec::new(); // parallel (or degenerate): no unique intersection
    }
    let dx = b.start_point().x - p0.x;
    let dy = b.start_point().y - p0.y;
    let ta = (dx * d2.y - dy * d2.x) / denom;
    let tb = (dx * d1.y - dy * d1.x) / denom;
    vec![(ta, tb)]
}

/// Line–conic intersection: substitute the line into the conic's parametric form and
/// solve `R·cos(τ − φ) = K` exactly. Returns `(parameter on the line, parameter on
/// the conic)`; the conic parameter is mapped into the conic's range.
fn line_conic(line: &cw_geom::Line3D, conic: &Curve3D) -> Vec<(f64, f64)> {
    let (center, au, bv) = match conic_2d(conic) {
        Some((c, a, b)) => (c, a, b),
        None => return Vec::new(),
    };
    let p0 = line.start_point();
    let dir = line.direction();
    // (p0 − center) + t·dir = center + a·cos τ + b·sin τ … eliminate t by dotting
    // with dir rotated 90° in the plane.
    let w = Vector3::new(-dir.y, dir.x, 0.0);
    let rel = p0 - center_point(&center);
    // au/bv lie in the z = 0 plane, w too: the dot products drop z.
    let na = au.0 * w.x + au.1 * w.y;
    let nb = bv.0 * w.x + bv.1 * w.y;
    // (p0 − center)·w = (au·w)·cos τ + (bv·w)·sin τ: the t term drops (w ⊥ dir).
    let rhs = rel.dot(w);
    let r = na.hypot(nb);
    if r < 1e-15 {
        return Vec::new();
    }
    let phi = nb.atan2(na);
    let k = rhs / r;
    if k.abs() > 1.0 {
        return Vec::new();
    }
    let delta = k.abs().acos();
    let mut out = Vec::new();
    for tau in [phi + delta, phi - delta] {
        // The point on the conic at τ, then the line parameter reaching it.
        let point = center_point(&center)
            + Vector3::new(
                au.0 * tau.cos() + bv.0 * tau.sin(),
                au.1 * tau.cos() + bv.1 * tau.sin(),
                0.0,
            );
        let t = ((point - p0).dot(dir)) / dir.length_squared();
        if ((0.0..=1.0).contains(&t)
            || (t.abs() < MERGE_TOL_CM)
            || ((t - 1.0).abs() < MERGE_TOL_CM))
            && let Some(tm) = map_angle_to_range(tau, conic)
        {
            out.push((t, tm));
        }
    }
    out
}

/// The sketch-plane point of a 2D center.
fn center_point(c: &(f64, f64)) -> Point3 {
    Point3::new(c.0, c.1, 0.0)
}

/// Conic–conic intersection: the Bézout pencil. `det(λM1 + μM2) = 0` is a cubic in
/// the ratio whose roots give the pencil's degenerate members — pairs of lines
/// through the intersection points; each line meets the first conic in up to two
/// points, verified on the second.
fn conic_conic(a: &Curve3D, b: &Curve3D) -> Vec<(f64, f64)> {
    let (Some((c1, a1, b1)), Some((c2, a2, b2))) = (conic_2d(a), conic_2d(b)) else {
        return Vec::new();
    };
    let m1 = conic_matrix(&c1, &a1, &b1);
    let m2 = conic_matrix(&c2, &a2, &b2);
    let mut out = Vec::new();
    for ratio in pencil_roots(&m1, &m2) {
        let m = scale_add(&m1, ratio, &m2, 1.0);
        for line in factor_degenerate(&m) {
            for tau in line_conic_2d(&line, &c1, &a1, &b1) {
                let point = (
                    c1.0 + a1.0 * tau.cos() + b1.0 * tau.sin(),
                    c1.1 + a1.1 * tau.cos() + b1.1 * tau.sin(),
                );
                if let Some(tb) = point_on_conic(point, &c2, &a2, &b2)
                    && let (Some(ta), Some(tb)) =
                        (map_angle_to_range(tau, a), map_angle_to_range(tb, b))
                {
                    out.push((ta, tb));
                }
            }
        }
    }
    out
}

/// A circle/ellipse in the sketch plane as `(center, semi-axis a, semi-axis b)`, each a
/// 2D pair. The axis vectors match the evaluator's parameterisation
/// `C(t) = center + a·cos t + b·sin t`.
type Conic2D = ((f64, f64), (f64, f64), (f64, f64));

/// The 2D center and semi-axis vectors of a circle/ellipse in the sketch plane, or
/// `None` when the curve is not a full conic of the circle family. The axis vectors
/// match the evaluator's parameterisation `C(t) = center + a·cos t + b·sin t`
/// (`Conic` in cw-geom: `a = reference·radius`, `b = second_axis(normal, reference)·radius`
/// for circles; `a = major_axis·major_radius`, `b = second_axis(normal, major_axis)·minor_radius`
/// for ellipses, `second_axis(n, r) = (n × r).normalized()`).
fn conic_2d(conic: &Curve3D) -> Option<Conic2D> {
    match conic {
        Curve3D::Circle(c) => {
            let a = c.reference_vector() * c.radius();
            let b = c.normal().cross(c.reference_vector()).normalized() * c.radius();
            Some(((c.center().x, c.center().y), (a.x, a.y), (b.x, b.y)))
        }
        Curve3D::Ellipse(c) => {
            let a = c.major_axis() * c.major_radius();
            let b = c.normal().cross(c.major_axis()).normalized() * c.minor_radius();
            Some(((c.center().x, c.center().y), (a.x, a.y), (b.x, b.y)))
        }
        _ => None,
    }
}

/// The symmetric 3×3 matrix of the conic `((x−cx)·â)²/ax² + ((x−cx)·b̂)²/by² = 1`
/// written as `Ax² + Bxy + Cy² + Dx + Ey + F = 0`.
fn conic_matrix(c: &(f64, f64), a: &(f64, f64), b: &(f64, f64)) -> [[f64; 3]; 3] {
    let ax = a.0.hypot(a.1);
    let by = b.0.hypot(b.1);
    let ah = (a.0 / ax, a.1 / ax);
    let bh = (b.0 / by, b.1 / by);
    let mut m = [[0.0; 3]; 3];
    m[0][0] = ah.0 * ah.0 / (ax * ax) + bh.0 * bh.0 / (by * by);
    m[0][1] = ah.0 * ah.1 / (ax * ax) + bh.0 * bh.1 / (by * by);
    m[1][0] = m[0][1];
    m[1][1] = ah.1 * ah.1 / (ax * ax) + bh.1 * bh.1 / (by * by);
    let ca = c.0 * ah.0 + c.1 * ah.1;
    let cb = c.0 * bh.0 + c.1 * bh.1;
    m[2][2] = ca * ca / (ax * ax) + cb * cb / (by * by) - 1.0;
    m[0][2] = -(ca * ah.0 / (ax * ax) + cb * bh.0 / (by * by));
    m[1][2] = -(ca * ah.1 / (ax * ax) + cb * bh.1 / (by * by));
    m[2][0] = m[0][2];
    m[2][1] = m[1][2];
    m
}

/// Determinant of a 3×3 matrix.
fn det3(m: &[[f64; 3]; 3]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// `ra·A + rb·B` for two 3×3 matrices.
fn scale_add(a: &[[f64; 3]; 3], ra: f64, b: &[[f64; 3]; 3], rb: f64) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = ra * a[i][j] + rb * b[i][j];
        }
    }
    out
}

/// The ratios `r` with `det(r·M1 + M2) = 0`: the cubic's coefficients come from
/// `det` evaluated at four points, its roots by the closed-form method.
fn pencil_roots(m1: &[[f64; 3]; 3], m2: &[[f64; 3]; 3]) -> Vec<f64> {
    let f = |r: f64| det3(&scale_add(m1, r, m2, 1.0));
    let (f0, fh, f1, fm1) = (f(0.0), f(0.5), f(1.0), f(-1.0));
    let delta = f0;
    let beta = (f1 + fm1 - 2.0 * f0) / 2.0;
    let s = f1 - fm1; // 2α + 2γ
    let t = fh - f0 - beta / 4.0; // α/8 + γ/2
    let gamma = (8.0 * t - s / 2.0) / 3.0;
    let alpha = s / 2.0 - gamma;
    cubic_roots(alpha, beta, gamma, delta)
}

/// Real roots of `αx³ + βx² + γx + δ = 0` (trigonometric method for three real
/// roots, Cardano otherwise).
fn cubic_roots(alpha: f64, beta: f64, gamma: f64, delta: f64) -> Vec<f64> {
    if alpha.abs() < 1e-15 {
        if beta.abs() < 1e-15 {
            if gamma.abs() < 1e-15 {
                return Vec::new();
            }
            return vec![-delta / gamma];
        }
        let disc = gamma * gamma - 4.0 * beta * delta;
        if disc < 0.0 {
            return Vec::new();
        }
        let sq = disc.sqrt();
        vec![(-gamma + sq) / (2.0 * beta), (-gamma - sq) / (2.0 * beta)]
    } else {
        let p = (gamma - beta * beta / (3.0 * alpha)) / alpha;
        let q = 2.0 * beta * beta * beta / (27.0 * alpha * alpha * alpha)
            - beta * gamma / (3.0 * alpha * alpha)
            + delta / alpha;
        let shift = -beta / (3.0 * alpha);
        let disc = q * q / 4.0 + p * p * p / 27.0;
        if disc > 0.0 {
            let sq = disc.sqrt();
            let u = cbrt(-q / 2.0 + sq);
            let v = cbrt(-q / 2.0 - sq);
            vec![u + v + shift]
        } else {
            // Three real roots: the trigonometric form. With `y = m·cos(u)` and
            // `m = 2√(−p/3)`, the depressed equation becomes
            // `cos 3u = (−q/2) / √(−p³/27)`.
            let m = 2.0 * (-p / 3.0).max(0.0).sqrt();
            let r = (-(p * p * p) / 27.0).sqrt();
            let phi = ((-q / 2.0) / r.max(f64::EPSILON)).clamp(-1.0, 1.0).acos();
            vec![
                m * ((phi + 2.0 * PI) / 3.0).cos() + shift,
                m * ((phi + 4.0 * PI) / 3.0).cos() + shift,
                m * ((phi + 6.0 * PI) / 3.0).cos() + shift,
            ]
        }
    }
}

/// Cube root preserving sign.
fn cbrt(x: f64) -> f64 {
    x.signum() * x.abs().powf(1.0 / 3.0)
}

/// Factor a degenerate (rank ≤ 2) conic matrix into its real line factors, each as
/// `(n, d)` with the line `n·(x, y) + d = 0`. The degenerate member is a pair of
/// lines through its singular point; the quadratic form translated to that point
/// factors by its slope roots.
fn factor_degenerate(m: &[[f64; 3]; 3]) -> Vec<((f64, f64), f64)> {
    // Zero quadratic part (e.g. equal-radius circles, where the pencil root cancels
    // both x²+y² terms): the member factors as z · (finite line), the line at
    // infinity contributing no finite intersections. The finite factor's coefficients
    // are the doubled row-2 entries: 2m₂₀x + 2m₂₁y + m₂₂ = 0.
    if m[0][0].abs() < 1e-12 && m[0][1].abs() < 1e-12 && m[1][1].abs() < 1e-12 {
        return vec![((2.0 * m[2][0], 2.0 * m[2][1]), m[2][2])];
    }
    // Singular point v: solve M·(x, y, 1) = 0 from two independent rows.
    let mut v: Option<(f64, f64)> = None;
    for (r1, r2) in [(0, 1), (0, 2), (1, 2)] {
        let det = m[r1][0] * m[r2][1] - m[r1][1] * m[r2][0];
        if det.abs() > 1e-14 {
            let x = (m[r1][1] * m[r2][2] - m[r1][2] * m[r2][1]) / det;
            let y = (m[r2][0] * m[r1][2] - m[r2][2] * m[r1][0]) / det;
            v = Some((x, y));
            break;
        }
    }
    let Some((x0, y0)) = v else {
        return Vec::new();
    };
    // Quadratic form at v: A x'² + B x'y' + C y'² (no linear/constant terms: v is
    // singular, so Q(v) = 0 and ∇Q(v) = 0).
    let a = m[0][0];
    let b = 2.0 * m[0][1];
    let c = m[1][1];
    let mut lines = Vec::new();
    if a.abs() < 1e-14 {
        // Q = y'(B x' + C y'): factors y' = 0 and x' − m y' = 0 with m = −C/B.
        lines.push(((0.0, 1.0), -y0)); // y' = 0 → y − y0 = 0
        if b.abs() > 1e-14 {
            let m = -c / b;
            lines.push(((1.0, -m), -x0 + m * y0)); // x' − m y' = 0
        }
    } else {
        let disc = b * b - 4.0 * a * c;
        if disc >= -1e-14 {
            let sq = disc.max(0.0).sqrt();
            for m in [(-b + sq) / (2.0 * a), (-b - sq) / (2.0 * a)] {
                // x' − m y' = 0 → (x − x0) − m(y − y0) = 0.
                lines.push(((1.0, -m), -x0 + m * y0));
            }
        }
    }
    lines
}

/// Intersect a 2D line `n·(x, y) + d = 0` with the conic `c + a·cos τ + b·sin τ`:
/// `(n·a) cos τ + (n·b) sin τ = −(n·c + d)` solves as `R·cos(τ − φ) = K` exactly.
fn line_conic_2d(
    line: &((f64, f64), f64),
    c: &(f64, f64),
    a: &(f64, f64),
    b: &(f64, f64),
) -> Vec<f64> {
    let ((nx, ny), d) = *line;
    let na = nx * a.0 + ny * a.1;
    let nb = nx * b.0 + ny * b.1;
    let rhs = -(nx * c.0 + ny * c.1 + d);
    let r = na.hypot(nb);
    if r < 1e-15 {
        return Vec::new();
    }
    let phi = nb.atan2(na);
    let k = rhs / r;
    if k.abs() > 1.0 {
        return Vec::new();
    }
    let delta = k.acos();
    vec![phi + delta, phi - delta]
}

/// The parameter on conic `(c, a, b)` of a 2D point, or `None` when the point is not
/// on it (least-squares over the two components, then verified).
fn point_on_conic(
    point: (f64, f64),
    c: &(f64, f64),
    a: &(f64, f64),
    b: &(f64, f64),
) -> Option<f64> {
    let dx = point.0 - c.0;
    let dy = point.1 - c.1;
    let ax = a.0.hypot(a.1);
    let by = b.0.hypot(b.1);
    let ah = (a.0 / ax, a.1 / ax);
    let bh = (b.0 / by, b.1 / by);
    let pa = dx * ah.0 + dy * ah.1;
    let pb = dx * bh.0 + dy * bh.1;
    let t = (pb / by).atan2(pa / ax);
    let (x, y) = (
        c.0 + a.0 * t.cos() + b.0 * t.sin(),
        c.1 + a.1 * t.cos() + b.1 * t.sin(),
    );
    if (x - point.0).abs() < 1e-9 && (y - point.1).abs() < 1e-9 {
        Some(t)
    } else {
        None
    }
}

/// Map an angle into a curve's parameter range; `None` when the angle is outside an
/// arc's range.
fn map_angle_to_range(t: f64, conic: &Curve3D) -> Option<f64> {
    let range = conic.parameter_range();
    let (lo, hi) = (range.start, range.end);
    let tm = lo + (t - lo).rem_euclid(hi - lo);
    if tm < lo - 1e-9 || tm > hi + 1e-9 {
        return None;
    }
    Some(tm.clamp(lo, hi))
}

// ────────────────────────────── bounding boxes ──────────────────────────────

/// Bounding box of a loop: the union of its spans' boxes.
fn loops_bbox(loop_: &ProfileLoop) -> cw_math::BoundingBox3 {
    let mut bb = cw_math::BoundingBox3::EMPTY;
    for curve in &loop_.curves {
        bb.combine(&span_bbox(curve));
    }
    bb
}

/// Bounding box of one span: exact at endpoints, sampled over the span (documented
/// approximate; item 75).
fn span_bbox(curve: &ProfileCurve) -> cw_math::BoundingBox3 {
    let mut bb = cw_math::BoundingBox3::EMPTY;
    let Some(c3d) = curve_to_curve3d(curve.geometry()) else {
        return bb;
    };
    let range = c3d.parameter_range();
    let a = curve.start_parameter.max(range.start);
    let b = curve.end_parameter.min(range.end);
    if (b - a).abs() < f64::EPSILON {
        return bb;
    }
    bb.expand(c3d.point_at(a).unwrap_or(Point3::ORIGIN));
    bb.expand(c3d.point_at(b).unwrap_or(Point3::ORIGIN));
    let n = 64;
    for i in 1..n {
        let t = a + (b - a) * i as f64 / n as f64;
        if let Ok(p) = c3d.point_at(t) {
            bb.expand(p);
        }
    }
    bb
}

// ────────────────────────────── §14 tests ──────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::{CurveKind, SketchLine};
    use crate::sketch::{Sketch, SketchCurveConstructionState, SketchLineCenterlineState};
    use cw_geom::{Circle3D, Ellipse3D};
    use cw_math::Matrix4;

    /// The sketch-plane normal.
    const Z: Vector3 = Vector3::Z;

    fn sketch() -> Sketch {
        Sketch::new("Profiles", Matrix4::IDENTITY)
    }

    fn push_line(s: &mut Sketch, a: Point3, b: Point3) -> EntityId {
        s.push_curve(
            CurveKind::Line,
            CurveGeometry::Line(SketchLine::new(a, b)),
            vec![],
        )
    }

    fn push_circle(s: &mut Sketch, center: Point3, radius: f64) -> EntityId {
        s.push_curve(
            CurveKind::Circle,
            CurveGeometry::Circle(Circle3D::create_by_center(center, Z, radius).expect("circle")),
            vec![],
        )
    }

    fn push_ellipse(s: &mut Sketch, center: Point3, major: f64, minor: f64) -> EntityId {
        s.push_curve(
            CurveKind::Ellipse,
            CurveGeometry::Ellipse(
                Ellipse3D::create(center, Z, Vector3::X, major, minor).expect("ellipse"),
            ),
            vec![],
        )
    }

    /// The rectangle of §22.1: corners A(1,1) B(5,1) D(5,4) E(1,4). Entity ids:
    /// origin point 0, corners 1–4, lines AB=5, BD=6, DE=7, EA=8.
    fn rectangle(s: &mut Sketch) -> Vec<EntityId> {
        let corners = [
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(5.0, 1.0, 0.0),
            Point3::new(5.0, 4.0, 0.0),
            Point3::new(1.0, 4.0, 0.0),
        ];
        for corner in corners {
            s.add_raw_point(corner);
        }
        let mut lines = Vec::new();
        for i in 0..4 {
            let j = (i + 1) % 4;
            lines.push(push_line(s, corners[i], corners[j]));
        }
        lines
    }

    /// §22.1: a three-point rectangle marks an existing edge as centerline and keeps
    /// the profile (the mark is not the construction flag).
    #[test]
    fn centerline_preserves_profile() {
        let mut s = sketch();
        let lines = rectangle(&mut s);
        assert_eq!(s.profiles().count(), 1, "rectangle computes one profile");
        s.set_centerline_state(&[lines[0]], SketchLineCenterlineState::Centerline);
        assert_eq!(
            s.profiles().count(),
            1,
            "centerline marking preserves the profile (§22.1)"
        );
        let profiles = s.profiles();
        let profile = profiles.item(0).expect("profile");
        let area = profile.area_properties(CalculationAccuracy::Low).area();
        assert!((area - 12.0).abs() < 1e-9, "rectangle area 12, got {area}");
    }

    /// §22.1: making a rectangle edge construction removes the profile.
    #[test]
    fn construction_removes_profile() {
        let mut s = sketch();
        let lines = rectangle(&mut s);
        assert_eq!(s.profiles().count(), 1);
        s.set_construction_state(&[lines[0]], SketchCurveConstructionState::Construction);
        assert_eq!(
            s.profiles().count(),
            0,
            "construction edge removes the profile (§22.1)"
        );
    }

    /// §22.4: concentric circles enumerate [3π, π, 5π] — outer-loop minimum entity
    /// id first, area only as tie-break.
    #[test]
    fn concentric_circles_enumeration() {
        let mut s = sketch();
        // Circles created in radii order 2, 1, 3: outer ids 1 (r2), 2 (r1), 3 (r3).
        push_circle(&mut s, Point3::ORIGIN, 2.0);
        push_circle(&mut s, Point3::ORIGIN, 1.0);
        push_circle(&mut s, Point3::ORIGIN, 3.0);
        let profiles = s.profiles();
        assert_eq!(profiles.count(), 3, "three concentric profiles");
        let areas: Vec<f64> = profiles
            .iter()
            .map(|p| p.area_properties(CalculationAccuracy::Low).area())
            .collect();
        assert!(
            (areas[0] - 3.0 * PI).abs() < 1e-9,
            "annulus 3π first, got {}",
            areas[0]
        );
        assert!(
            (areas[1] - PI).abs() < 1e-9,
            "disk π second, got {}",
            areas[1]
        );
        assert!(
            (areas[2] - 5.0 * PI).abs() < 1e-9,
            "annulus 5π third, got {}",
            areas[2]
        );
    }

    /// §22.5: two overlapping circles compute a lens and two crescents; the lens
    /// (smallest area, shared minimum outer-loop id) enumerates first.
    #[test]
    fn lens_and_crescents() {
        let mut s = sketch();
        push_circle(&mut s, Point3::new(1.0, 1.0, 0.0), 2.0);
        push_circle(&mut s, Point3::new(3.0, 3.0, 0.0), 2.0);
        let profiles = s.profiles();
        assert_eq!(profiles.count(), 3, "lens + two crescents");
        let areas: Vec<f64> = profiles
            .iter()
            .map(|p| p.area_properties(CalculationAccuracy::Low).area())
            .collect();
        // Lens: 2π − 4 ≈ 2.283; crescents: 2π + 4 ≈ 10.283.
        assert!(
            (areas[0] - (2.0 * PI - 4.0)).abs() < 1e-6,
            "lens first: 2π−4, got {}",
            areas[0]
        );
        assert!(
            (areas[1] - (2.0 * PI + 4.0)).abs() < 1e-6
                && (areas[2] - (2.0 * PI + 4.0)).abs() < 1e-6,
            "crescents: 2π+4 each, got {} and {}",
            areas[1],
            areas[2]
        );
    }

    /// §22.5: an ellipse with radii 3, 2 has area 6π at every accuracy tier; the
    /// perimeter is the precise value at the upper tiers (fixture 15.865439589197788)
    /// and reads short at the lower tiers (fixture 15.86518922775601). The lower tiers'
    /// tessellation is the crate's own (item 74), so it is held to the spread between
    /// the fixture's two tiers rather than to the lower fixture value exactly.
    #[test]
    fn ellipse_area_and_perimeter() {
        let mut s = sketch();
        push_ellipse(&mut s, Point3::new(3.0, 3.0, 0.0), 3.0, 2.0);
        let profiles = s.profiles();
        let profile = profiles.item(0).expect("ellipse profile");
        let (precise_fixture, coarse_fixture) = (15.865439589197788, 15.86518922775601);
        let spread = precise_fixture - coarse_fixture;
        for accuracy in [
            CalculationAccuracy::Low,
            CalculationAccuracy::Medium,
            CalculationAccuracy::High,
            CalculationAccuracy::VeryHigh,
        ] {
            let props = profile.area_properties(accuracy);
            assert!(
                (props.area() - 18.84955592153876).abs() < 1e-12,
                "{accuracy:?}: area {}",
                props.area()
            );
            let centroid = props.centroid();
            assert!(
                (centroid.x - 3.0).abs() < 1e-9 && (centroid.y - 3.0).abs() < 1e-9,
                "ellipse centroid at center, got {centroid:?}"
            );
            let p = props.perimeter();
            match accuracy {
                CalculationAccuracy::High | CalculationAccuracy::VeryHigh => {
                    assert!((p - precise_fixture).abs() < 1e-9, "{accuracy:?}: {p}");
                }
                CalculationAccuracy::Low | CalculationAccuracy::Medium => {
                    assert!(p < precise_fixture, "{accuracy:?}: {p}");
                    assert!((p - coarse_fixture).abs() <= spread, "{accuracy:?}: {p}");
                }
            }
        }
    }

    /// The circle-family Green's expansions integrate to the exact closed forms:
    /// a circle of radius r at (cx, cy) has area πr² and centroid (cx, cy).
    #[test]
    fn circle_family_integrals_exact() {
        let mut s = sketch();
        push_circle(&mut s, Point3::new(2.0, -1.0, 0.0), 3.0);
        let profiles = s.profiles();
        let profile = profiles.item(0).expect("circle profile");
        let props = profile.area_properties(CalculationAccuracy::Low);
        assert!(
            (props.area() - 9.0 * PI).abs() < 1e-9,
            "circle area 9π, got {}",
            props.area()
        );
        let centroid = props.centroid();
        assert!(
            (centroid.x - 2.0).abs() < 1e-9 && (centroid.y + 1.0).abs() < 1e-9,
            "circle centroid at center, got {centroid:?}"
        );
    }

    /// Nested circles: each face is its own profile (annuli subtract their direct
    /// child), enumerating π, 3π, 5π by outer-loop minimum id.
    #[test]
    fn nested_circles_are_annular_profiles() {
        let mut s = sketch();
        push_circle(&mut s, Point3::ORIGIN, 1.0);
        push_circle(&mut s, Point3::ORIGIN, 2.0);
        push_circle(&mut s, Point3::ORIGIN, 3.0);
        let profiles = s.profiles();
        let areas: Vec<f64> = profiles
            .iter()
            .map(|p| p.area_properties(CalculationAccuracy::Low).area())
            .collect();
        assert!(
            (areas[0] - PI).abs() < 1e-9
                && (areas[1] - 3.0 * PI).abs() < 1e-9
                && (areas[2] - 5.0 * PI).abs() < 1e-9,
            "nested disks enumerate π, 3π, 5π (annuli), got {areas:?}",
        );
        // The innermost profile has only its outer loop; the annuli have one void
        // loop each (their direct child's orbit).
        assert_eq!(profiles.item(0).unwrap().profile_loops().count(), 1);
        assert!(profiles.item(0).unwrap().outer_loop().is_outer());
        assert_eq!(profiles.item(1).unwrap().profile_loops().count(), 2);
        assert_eq!(profiles.item(2).unwrap().profile_loops().count(), 2);
    }

    /// §22.4: circles of radii 2, 1, 3 created in that order enumerate the profiles
    /// 3π, π, 5π, and their loops read inner then outer: [inner r1, outer r2],
    /// [outer r1], [inner r2, outer r3].
    #[test]
    fn void_loops_precede_the_outer_loop() {
        let mut s = sketch();
        let c2 = push_circle(&mut s, Point3::ORIGIN, 2.0);
        let c1 = push_circle(&mut s, Point3::ORIGIN, 1.0);
        let c3 = push_circle(&mut s, Point3::ORIGIN, 3.0);
        let profiles = s.profiles();
        let areas: Vec<f64> = profiles
            .iter()
            .map(|p| p.area_properties(CalculationAccuracy::Low).area())
            .collect();
        for (area, want) in areas.iter().zip([3.0 * PI, PI, 5.0 * PI]) {
            assert!((area - want).abs() < 1e-9, "areas {areas:?}");
        }
        let layout = |i: usize| -> Vec<(bool, EntityId)> {
            profiles
                .item(i)
                .unwrap()
                .profile_loops()
                .iter()
                .map(|l| {
                    let curve = l.profile_curves().iter().next().expect("curve");
                    (l.is_outer(), curve.sketch_entity())
                })
                .collect()
        };
        assert_eq!(layout(0), vec![(false, c1), (true, c2)]);
        assert_eq!(layout(1), vec![(true, c1)]);
        assert_eq!(layout(2), vec![(false, c2), (true, c3)]);
        for i in 0..3 {
            let profile = profiles.item(i).unwrap();
            let outer = profile.outer_loop();
            assert!(outer.is_outer());
            assert_eq!(outer.index(), profile.profile_loops().count() - 1);
        }
    }

    /// An open profile (three bars) computes no profile: the orbit never closes.
    #[test]
    fn open_geometry_computes_no_profile() {
        let mut s = sketch();
        push_line(
            &mut s,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(4.0, 0.0, 0.0),
        );
        push_line(
            &mut s,
            Point3::new(4.0, 0.0, 0.0),
            Point3::new(4.0, 3.0, 0.0),
        );
        push_line(
            &mut s,
            Point3::new(4.0, 3.0, 0.0),
            Point3::new(0.0, 3.0, 0.0),
        );
        assert_eq!(s.profiles().count(), 0, "open geometry has no profile");
    }

    /// A single circle: one profile, one outer loop, one curve; bbox spans the disk.
    #[test]
    fn single_circle_profile() {
        let mut s = sketch();
        let id = push_circle(&mut s, Point3::new(1.0, 2.0, 0.0), 2.5);
        let profiles = s.profiles();
        assert_eq!(profiles.count(), 1);
        let profile = profiles.item(0).expect("profile");
        assert_eq!(profile.profile_loops().count(), 1, "outer loop only");
        let outer = profile.outer_loop();
        assert!(outer.is_outer());
        assert_eq!(outer.profile_curves().count(), 1);
        assert_eq!(
            outer
                .profile_curves()
                .item(0)
                .expect("curve")
                .sketch_entity(),
            id
        );
        let bbox = profile.bounding_box();
        assert!(
            (bbox.min.x - -1.5).abs() < 1e-6 && (bbox.max.x - 3.5).abs() < 1e-6,
            "circle bbox x range, got {bbox:?}"
        );
    }

    /// The ten-antiderivative table for circle-family monomials: every monomial
    /// c^i s^j (i + j ≤ 3) integrates in closed form. Verified by differentiating
    /// each antiderivative back to its monomial.
    #[test]
    fn monomial_antiderivative_table() {
        let f = |t: f64| -> [f64; 9] {
            let (s, c) = (t.sin(), t.cos());
            [
                s,                     // ∫c
                -c,                    // ∫s
                t / 2.0 + s * c / 2.0, // ∫c²
                s * s / 2.0,           // ∫cs
                t / 2.0 - s * c / 2.0, // ∫s²
                s - s.powi(3) / 3.0,   // ∫c³
                -c.powi(3) / 3.0,      // ∫c²s
                s.powi(3) / 3.0,       // ∫cs²
                -c + c.powi(3) / 3.0,  // ∫s³
            ]
        };
        let d = |t: f64| -> [f64; 9] {
            let (s, c) = (t.sin(), t.cos());
            [
                c,         // d/dt ∫c
                s,         // d/dt ∫s
                c * c,     // d/dt ∫c²
                c * s,     // d/dt ∫cs
                s * s,     // d/dt ∫s²
                c.powi(3), // d/dt ∫c³
                c * c * s, // d/dt ∫c²s
                c * s * s, // d/dt ∫cs²
                s.powi(3), // d/dt ∫s³
            ]
        };
        for t in [0.3, 1.1, 2.7, 4.9] {
            let h = 1e-6;
            let (f0, f1) = (f(t - h), f(t + h));
            let derivs = d(t);
            for i in 0..9 {
                let central = (f1[i] - f0[i]) / (2.0 * h);
                assert!(
                    (central - derivs[i]).abs() < 1e-5,
                    "antiderivative {i} fails at t={t}: {central} vs {}",
                    derivs[i]
                );
            }
        }
    }

    /// Item 67 pin: the enumeration rule (minimum outer-loop entity id primary, area
    /// tie-break) is the engine's reading of §22.4/§22.5; Fusion's actual tie-break
    /// behaviour is unknown. Two disjoint circles enumerate by creation, not by area.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn enumeration_order_unconfirmed() {
        let mut s = sketch();
        let big = push_circle(&mut s, Point3::ORIGIN, 2.0);
        let small = push_circle(&mut s, Point3::new(10.0, 0.0, 0.0), 1.0);
        let profiles = s.profiles();
        let first: Vec<EntityId> = profiles
            .iter()
            .map(|p| {
                p.outer_loop()
                    .profile_curves()
                    .iter()
                    .next()
                    .expect("curve")
                    .sketch_entity()
            })
            .collect();
        assert_eq!(first, vec![big, small]);
    }

    /// Item 68 pin (U-72): the orbit's starting curve within a loop is unpinned —
    /// the engine starts at the first seed dart; Fusion's starting point is
    /// unknown. The §22.1 fixture starts the rectangle orbit at EA; the engine
    /// starts at AB.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn orbit_starting_curve_unconfirmed() {
        let mut s = sketch();
        let lines = rectangle(&mut s);
        let profiles = s.profiles();
        let start = profiles
            .item(0)
            .expect("rectangle")
            .outer_loop()
            .profile_curves()
            .iter()
            .next()
            .expect("curve")
            .sketch_entity();
        assert_eq!(start, lines[0]);
    }

    /// Item 69 pin: the merge tolerance (1e-4 cm) is Fusion's absolute merge
    /// tolerance as recorded in the spec; its exact application in the profile
    /// engine is unknown. A triangle whose last corner misses by half the tolerance
    /// closes; one that misses by twice the tolerance does not.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn merge_tolerance_unconfirmed() {
        for (gap, closes) in [(MERGE_TOL_CM / 2.0, true), (MERGE_TOL_CM * 2.0, false)] {
            let mut s = sketch();
            let (a, b, c) = (
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(4.0, 0.0, 0.0),
                Point3::new(0.0, 3.0, 0.0),
            );
            push_line(&mut s, a, b);
            push_line(&mut s, b, c);
            push_line(&mut s, c, Point3::new(gap, 0.0, 0.0));
            assert_eq!(s.profiles().count() == 1, closes, "gap {gap}");
        }
    }

    /// Item 71 pin: reference curves participate in the boundary set (spec letter);
    /// Fusion's actual behaviour is unknown.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn reference_curve_participation_unconfirmed() {
        let mut s = sketch();
        let id = push_circle(&mut s, Point3::ORIGIN, 1.0);
        if let Some(crate::entity::SketchEntity::Curve(c)) =
            s.entities.iter_mut().find(|e| e.id() == id)
        {
            c.is_reference = true;
        }
        assert_eq!(s.profiles().count(), 1);
    }

    /// Item 72 pin: analytic intersections cover the line/conic families only; the
    /// NURBS family has no analytic solver (registered absence). Fusion's exact
    /// intersection behaviour for splines is unknown. A spline crossing a circle does
    /// not split it: the circle stays one whole-disk profile.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn analytic_intersection_limitation_unconfirmed() {
        let mut s = sketch();
        push_circle(&mut s, Point3::ORIGIN, 1.0);
        s.push_curve(
            CurveKind::ControlPointSpline,
            CurveGeometry::ControlPointSpline {
                degree: 2,
                control_points: vec![
                    Point3::new(-2.0, -0.2, 0.0),
                    Point3::new(0.0, 0.4, 0.0),
                    Point3::new(2.0, -0.2, 0.0),
                ],
                knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            },
            vec![],
        );
        let profiles = s.profiles();
        assert_eq!(profiles.count(), 1);
        let area = profiles
            .item(0)
            .expect("disk")
            .area_properties(CalculationAccuracy::High)
            .area();
        assert!((area - PI).abs() < 1e-9, "{area}");
    }

    /// Item 74 pin: the lower accuracy tiers measure the perimeter along a polyline
    /// whose chords stay within the merge tolerance of the curve. A chord of height h on
    /// radius r loses about h/(3r) of its length, so a unit circle reads short by at
    /// most 2π·h/3.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn coarse_perimeter_tessellation_unconfirmed() {
        let mut s = sketch();
        push_circle(&mut s, Point3::ORIGIN, 1.0);
        let profiles = s.profiles();
        let profile = profiles.item(0).expect("disk");
        let precise = profile
            .area_properties(CalculationAccuracy::High)
            .perimeter();
        let coarse = profile
            .area_properties(CalculationAccuracy::Low)
            .perimeter();
        assert!((precise - TAU).abs() < 1e-12);
        assert!(coarse < precise);
        assert!(precise - coarse <= TAU * MERGE_TOL_CM / 3.0 * 1.01);
    }

    /// Item 75 pin: the merge tolerance, representative-point offset and Simpson
    /// panel count are engine-side choices.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn engine_side_constants_unconfirmed() {
        assert_eq!(MERGE_TOL_CM, 1e-4);
        assert_eq!(REP_OFFSET, 1e-8);
        assert_eq!(NURBS_SIMPSON_PANELS, 1024);
        assert_eq!(WINDING_SAMPLES_PER_EDGE, 15);
    }

    /// Item 76 pin: the precise ellipse perimeter integrates the speed numerically;
    /// for radii 3, 2 it lands within 1e-12 of the true 15.865439589290744, about
    /// 9e-11 above the fixture's upper-tier reading.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn ellipse_perimeter_approximation_unconfirmed() {
        let mut s = sketch();
        push_ellipse(&mut s, Point3::ORIGIN, 3.0, 2.0);
        let profiles = s.profiles();
        let p = profiles
            .item(0)
            .expect("ellipse")
            .area_properties(CalculationAccuracy::High)
            .perimeter();
        assert!((p - 15.865439589290744).abs() < 1e-12, "{p}");
    }
}
