//! Hole recognition (`RecognizedHole`, `RecognizedHoleSegment`, `RecognizedHolesInput`).
//!
//! Recognition works on a [`HoleModel`]: the faces of the bodies with their surfaces, outward
//! normals, boundary loops and edge neighbours. Internally every length is in millimetres;
//! the API values ([`RecognizedHole`]) are in centimetres (×0.1) and angles in radians.
//!
//! Steps: each cylinder, cone or torus face (and a sphere bounded by one circle, or by two
//! parallel planar circles) becomes a segment with an axis, a top and a bottom loop, end
//! types and a boss flag. Split faces of one segment are merged; segments on one axis are
//! sorted top-down and chained into holes; each hole is oriented; boss holes, and partial
//! holes when filtered, are dropped; flats are added between steps and at a bored bottom; a
//! through hole is finally turned to face the way its radii shrink.

use cw_math::{Point3, Vector3};

/// Millimetres per model unit (the model is in centimetres).
pub const MM_PER_CM: f64 = 10.0;

/// A face of the model.
pub type FaceRef = usize;

/// The surface of a face (model units).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HoleSurface {
    /// Plane through `point` with unit `normal`.
    Plane {
        /// A point.
        point: Point3,
        /// Unit normal.
        normal: Vector3,
    },
    /// Circular cylinder.
    Cylinder {
        /// A point on the axis.
        point: Point3,
        /// Axis direction.
        axis: Vector3,
        /// Radius.
        radius: f64,
    },
    /// Elliptical cylinder (never a hole segment).
    EllipticalCylinder,
    /// Circular cone.
    Cone {
        /// Apex.
        apex: Point3,
        /// Axis direction.
        axis: Vector3,
        /// Half angle (radians).
        half_angle: f64,
    },
    /// Torus. A point of the face at tube angle θ is `centre + axis·minor·sin θ +
    /// radial·(major + minor·cos θ)`; the face covers θ from `start_angle` over `sweep`.
    Torus {
        /// Centre.
        centre: Point3,
        /// Axis direction.
        axis: Vector3,
        /// Major radius.
        major: f64,
        /// Minor radius.
        minor: f64,
        /// Start tube angle (radians).
        start_angle: f64,
        /// Signed sweep (radians).
        sweep: f64,
    },
    /// Sphere.
    Sphere {
        /// Centre.
        centre: Point3,
        /// Radius.
        radius: f64,
    },
    /// Any other surface.
    Other,
}

/// Convexity of an edge between two faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeConvexity {
    /// Convex (material angle below 180°).
    Convex,
    /// Concave.
    Concave,
    /// Tangent-continuous.
    Smooth,
}

/// One edge of a loop as seen from its face.
#[derive(Clone, Debug, PartialEq)]
pub struct ModelEdge {
    /// Points along the edge (end points included), model units.
    pub points: Vec<Point3>,
    /// The end point of the edge in the loop direction.
    pub end_point: Point3,
    /// Centre, unit normal and radius when the edge is a full or partial circle.
    pub circle: Option<Circle>,
    /// The neighbouring face and whether the neighbour's loop is external.
    pub partner: Option<(FaceRef, bool)>,
    /// Convexity of the edge.
    pub convexity: EdgeConvexity,
}

/// A boundary loop.
#[derive(Clone, Debug, PartialEq)]
pub struct ModelLoop {
    /// The kernel's external-loop classification (a full band has two, one per end).
    pub external: bool,
    /// Edges in loop order.
    pub edges: Vec<ModelEdge>,
}

/// The model hole recognition reads.
pub trait HoleModel {
    /// The faces of a body, in order.
    fn faces(&self, body: usize) -> Vec<FaceRef>;
    /// The surface of a face.
    fn surface(&self, face: FaceRef) -> HoleSurface;
    /// The boundary loops of a face.
    fn loops(&self, face: FaceRef) -> Vec<ModelLoop>;
    /// A point on the face.
    fn point_on(&self, face: FaceRef) -> Point3;
    /// The unit normal at a point of the face, pointing out of the material.
    fn normal_at(&self, face: FaceRef, point: Point3) -> Vector3;
    /// Design thread features attached to the face (their names).
    fn thread_features(&self, face: FaceRef) -> Vec<String>;
    /// Kernel thread data stored on the face (used by signatures and grouping).
    fn thread_data(&self, _face: FaceRef) -> Option<String> {
        None
    }
    /// The display colour of the face as `0xFF000000 + B·65536 + G·256 + R`, when the face
    /// carries one.
    fn colour(&self, _face: FaceRef) -> Option<u32> {
        None
    }
}

type V = [f64; 3];

fn vv(p: Vector3) -> V {
    [p.x, p.y, p.z]
}
fn mm(p: Point3) -> V {
    [p.x * MM_PER_CM, p.y * MM_PER_CM, p.z * MM_PER_CM]
}
fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scale(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: V) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: V) -> V {
    let n = norm(a);
    if n > 0.0 { scale(a, 1.0 / n) } else { a }
}

/// Hole and segment codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HoleCode {
    /// A face is larger than the step it closes.
    WarningFaceTooLarge,
    /// The hole shares operations (never raised by recognition).
    WarningSharedOps,
    /// A segment face is split.
    WarningSplitFace,
    /// The bottom face is not perpendicular to the axis.
    WarningBottomFaceNotPerpendicular,
    /// The bottom end type is unknown.
    ErrorUnknownEndType,
    /// A flat face is missing.
    ErrorMissingFlatFace,
    /// A torus segment has no size.
    ErrorTorusWithoutData,
}

impl HoleCode {
    /// Whether the code is an error.
    #[must_use]
    pub fn is_error(self) -> bool {
        matches!(
            self,
            HoleCode::ErrorUnknownEndType
                | HoleCode::ErrorMissingFlatFace
                | HoleCode::ErrorTorusWithoutData
        )
    }
}

/// Kind of a segment (`HoleSegmentType` values).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum SegmentKind {
    /// Cylinder (0).
    Cylinder = 0,
    /// Cone (1).
    Cone = 1,
    /// Flat (2).
    Flat = 2,
    /// Torus (3).
    Torus = 3,
}

/// Radial change of a cone, flat or torus segment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RadialChange {
    /// Same radius at both ends.
    Constant,
    /// Wider at the bottom.
    Increasing,
    /// Narrower at the bottom.
    Decreasing,
}

impl RadialChange {
    fn swapped(self) -> Self {
        match self {
            RadialChange::Increasing => RadialChange::Decreasing,
            RadialChange::Decreasing => RadialChange::Increasing,
            RadialChange::Constant => RadialChange::Constant,
        }
    }
}

/// End type of a segment end: 0 unknown, 1 through, 2 drilled, 3 bored.
pub type EndType = u8;

/// One hole segment (millimetres, radians).
#[derive(Clone, Debug, PartialEq)]
pub struct Segment {
    /// Kind.
    pub kind: SegmentKind,
    /// Faces in identity order.
    pub faces: Vec<FaceRef>,
    /// Radius at the top.
    pub top_radius: f64,
    /// Radius at the bottom.
    pub bottom_radius: f64,
    /// Centre of the top end.
    pub top_point: V,
    /// Centre of the bottom end.
    pub bottom_point: V,
    /// Flat segments: the hole normal at creation.
    pub flat_normal: V,
    /// Torus: minor radius, major radius, top angle and sweep.
    pub torus: Option<(f64, f64, f64, f64)>,
    /// Radial change (cone, flat, torus).
    pub radial_change: RadialChange,
    /// Id in creation order (flats included).
    pub id: u32,
    /// Segment codes.
    pub codes: Vec<HoleCode>,
    /// Split face.
    pub split: bool,
    /// Convex (material inside).
    pub boss: bool,
    /// End types (top, bottom).
    pub ends: (EndType, EndType),
}

impl Segment {
    /// Height along the axis (0 for flats).
    #[must_use]
    pub fn height(&self) -> f64 {
        match self.kind {
            SegmentKind::Flat => 0.0,
            SegmentKind::Torus => {
                let (minor, _, top, sweep) = self.torus.unwrap_or_default();
                minor * (top.sin() - (top + sweep).sin()).abs()
            }
            _ => norm(sub(self.top_point, self.bottom_point)),
        }
    }

    /// Unit direction from the bottom to the top (the stored normal for flats).
    #[must_use]
    pub fn axis(&self) -> V {
        if self.kind == SegmentKind::Flat {
            return self.flat_normal;
        }
        unit(sub(self.top_point, self.bottom_point))
    }

    /// Cone half angle: atan((larger − smaller radius) / height); 0 for other kinds.
    #[must_use]
    pub fn half_angle(&self) -> f64 {
        if self.kind != SegmentKind::Cone {
            return 0.0;
        }
        let h = self.height();
        let d = (self.top_radius - self.bottom_radius).abs();
        if h > 0.0 { (d / h).atan() } else { 0.0 }
    }

    fn reverse(&mut self) {
        std::mem::swap(&mut self.top_radius, &mut self.bottom_radius);
        std::mem::swap(&mut self.top_point, &mut self.bottom_point);
        self.ends = (self.ends.1, self.ends.0);
        self.flat_normal = scale(self.flat_normal, -1.0);
        self.radial_change = self.radial_change.swapped();
        if let Some((minor, major, top, sweep)) = self.torus {
            self.torus = Some((minor, major, top + sweep, -sweep));
        }
    }
}

/// A recognised hole (millimetres).
#[derive(Clone, Debug, PartialEq)]
pub struct Hole {
    /// Body index.
    pub body: usize,
    /// Segments top to bottom.
    pub segments: Vec<Segment>,
    /// Centre of the top end.
    pub top: V,
    /// Unit axis from bottom to top.
    pub normal: V,
    /// 1 through, 0 blind.
    pub hole_type: u8,
    /// Hole codes.
    pub codes: Vec<HoleCode>,
    /// Partial (every segment split).
    pub partial: bool,
}

impl Hole {
    /// Sum of the segment heights.
    #[must_use]
    pub fn total_length(&self) -> f64 {
        self.segments.iter().map(Segment::height).sum()
    }

    /// Any error on the hole or a segment.
    #[must_use]
    pub fn has_errors(&self) -> bool {
        self.codes.iter().any(|c| c.is_error())
            || self
                .segments
                .iter()
                .any(|s| s.codes.iter().any(|c| c.is_error()))
    }

    /// Any warning on the hole or a segment.
    #[must_use]
    pub fn has_warnings(&self) -> bool {
        self.codes.iter().any(|c| !c.is_error())
            || self
                .segments
                .iter()
                .any(|s| s.codes.iter().any(|c| !c.is_error()))
    }
}

/// Normalises an axis: z > 0 when |z| ≥ 1e-9, else x > 0 when |x| ≥ 1e-9, else y ≥ 0.
fn normalise_axis(a: V) -> V {
    let a = unit(a);
    let flip = if a[2].abs() >= 1e-9 {
        a[2] < 0.0
    } else if a[0].abs() >= 1e-9 {
        a[0] < 0.0
    } else {
        a[1] < 0.0
    };
    if flip { scale(a, -1.0) } else { a }
}

/// The point of the axis line nearest the origin.
fn axis_point_nearest_origin(point: V, axis: V) -> V {
    sub(point, scale(axis, dot(point, axis)))
}

fn is_circular(e: &ModelEdge) -> bool {
    e.circle.is_some()
}

/// A sphere face counts as a torus when it has exactly one circular edge, or exactly two
/// circular edges whose plane normals are equal within 1e-9 (either sign).
/// A circle: centre, unit normal, radius.
pub type Circle = (Point3, Vector3, f64);

fn sphere_as_torus(loops: &[ModelLoop]) -> Option<(Vec<Circle>, bool)> {
    let edges: Vec<&ModelEdge> = loops.iter().flat_map(|l| l.edges.iter()).collect();
    match edges.as_slice() {
        [e] if is_circular(e) => Some((vec![e.circle?], true)),
        [a, b] if is_circular(a) && is_circular(b) => {
            let (ca, cb) = (a.circle?, b.circle?);
            let (na, nb) = (vv(ca.1), vv(cb.1));
            let same = (0..3).all(|i| (na[i] - nb[i]).abs() <= 1e-9)
                || (0..3).all(|i| (na[i] + nb[i]).abs() <= 1e-9);
            same.then(|| (vec![ca, cb], false))
        }
        _ => None,
    }
}

struct RawSegment {
    seg: Segment,
    axis_point: V,
    axis: V,
    top_h: f64,
    top_loop: Option<usize>,
    bottom_loop: Option<usize>,
    loops: Vec<ModelLoop>,
}

/// End type of one loop of a face.
fn loop_end_type(
    model: &dyn HoleModel,
    face: FaceRef,
    kind: SegmentKind,
    axis: V,
    l: &ModelLoop,
) -> EndType {
    let mut best = 0;
    for e in &l.edges {
        let Some((partner, partner_external)) = e.partner else {
            continue;
        };
        let by_partner = || match model.surface(partner) {
            HoleSurface::Cone { .. } => 2,
            _ => 3,
        };
        let class = if !partner_external
            || matches!(model.surface(partner), HoleSurface::Cylinder { .. })
            || e.convexity == EdgeConvexity::Convex
        {
            1
        } else if e.convexity == EdgeConvexity::Concave {
            by_partner()
        } else {
            match kind {
                SegmentKind::Cylinder => 1,
                SegmentKind::Cone | SegmentKind::Torus => {
                    let n = vv(model.normal_at(face, e.end_point));
                    if dot(axis, n) <= 0.0 { 1 } else { by_partner() }
                }
                SegmentKind::Flat => 0,
            }
        };
        best = best.max(class);
    }
    best
}

/// Builds the segment of one face, or `None` when the face is not a hole segment.
fn segment_of_face(model: &dyn HoleModel, face: FaceRef) -> Option<RawSegment> {
    let surface = model.surface(face);
    let loops = model.loops(face);
    let point_on = mm(model.point_on(face));
    let (kind, axis_raw, axis_origin) = match surface {
        HoleSurface::Cylinder { point, axis, .. } => (SegmentKind::Cylinder, vv(axis), mm(point)),
        HoleSurface::Cone { apex, axis, .. } => (SegmentKind::Cone, vv(axis), mm(apex)),
        HoleSurface::Torus { centre, axis, .. } => (SegmentKind::Torus, vv(axis), mm(centre)),
        HoleSurface::Sphere { centre, .. } => {
            let (circles, _) = sphere_as_torus(&loops)?;
            (SegmentKind::Torus, vv(circles[0].1), mm(centre))
        }
        _ => return None,
    };
    let axis = normalise_axis(axis_raw);
    let axis_point = axis_point_nearest_origin(axis_origin, axis);
    let external: Vec<usize> = (0..loops.len()).filter(|&i| loops[i].external).collect();
    if external.is_empty() || external.len() > 2 {
        return None;
    }
    let h = |p: V| dot(sub(p, axis_point), axis);
    let mut top_h = f64::NEG_INFINITY;
    let mut bottom_h = f64::INFINITY;
    let (mut top_loop, mut bottom_loop) = (None, None);
    for (i, l) in loops.iter().enumerate() {
        let pts: Vec<f64> = l
            .edges
            .iter()
            .flat_map(|e| e.points.iter().map(|p| h(mm(*p))))
            .collect();
        if let Some(hi) = pts.iter().copied().reduce(f64::max)
            && hi > top_h
        {
            top_h = hi;
            top_loop = Some(i);
        }
        if let Some(lo) = pts.iter().copied().reduce(f64::min)
            && lo < bottom_h
        {
            bottom_h = lo;
            bottom_loop = Some(i);
        }
    }
    let apex_h = h(axis_origin);
    // A loop without edges (a cone apex) sits at the apex.
    if loops.iter().any(|l| l.edges.is_empty()) && kind == SegmentKind::Cone {
        top_h = top_h.max(apex_h);
        bottom_h = bottom_h.min(apex_h);
    }
    if !top_h.is_finite() || !bottom_h.is_finite() {
        return None;
    }
    let (mut top_r, mut bottom_r, mut torus) = (0.0, 0.0, None);
    let mut reversed_torus = false;
    match surface {
        HoleSurface::Cylinder { radius, .. } => {
            top_r = radius * MM_PER_CM;
            bottom_r = top_r;
        }
        HoleSurface::Cone { half_angle, .. } => {
            let r = |end_h: f64| {
                let d = half_angle.tan() * (end_h - apex_h).abs();
                if 2.0 * d < 1e-9 { 0.0 } else { d }
            };
            top_r = r(top_h);
            bottom_r = r(bottom_h);
        }
        HoleSurface::Torus {
            axis: t_axis,
            major,
            minor,
            start_angle,
            sweep,
            ..
        } => {
            let (major, minor) = (major * MM_PER_CM, minor * MM_PER_CM);
            let mut start = start_angle;
            let mut end = start_angle + sweep;
            let half_pi = std::f64::consts::FRAC_PI_2;
            if start >= 3.0 * half_pi - 1e-7 {
                start -= 2.0 * std::f64::consts::PI;
            }
            if end > 3.0 * half_pi + 1e-7 {
                end -= 2.0 * std::f64::consts::PI;
            }
            let sweep = end - start;
            if (start - half_pi).abs() > 1e-7
                && ((start < half_pi && sweep > 1e-7) || (start > half_pi && sweep < -1e-7))
            {
                return None;
            }
            if start + sweep < -half_pi - 1e-7 || start + sweep > 3.0 * half_pi + 1e-7 {
                return None;
            }
            top_r = major + minor * start.cos();
            bottom_r = major + minor * (start + sweep).cos();
            torus = Some((minor, major, start, sweep));
            reversed_torus = dot(unit(vv(t_axis)), axis) <= -1.0 + 1e-9;
        }
        HoleSurface::Sphere { radius, .. } => {
            let (circles, _) = sphere_as_torus(&loops)?;
            let r = radius * MM_PER_CM;
            let centre = axis_origin;
            let angle = |c: Circle| {
                let ch = dot(sub(mm(c.0), centre), axis);
                ch.atan2(c.2 * MM_PER_CM)
            };
            let mut angles: Vec<f64> = circles.iter().map(|c| angle(*c)).collect();
            angles.sort_by(|a, b| b.total_cmp(a));
            let start = angles[0];
            let end = angles
                .get(1)
                .copied()
                .unwrap_or(-std::f64::consts::FRAC_PI_2);
            top_r = r * start.cos();
            bottom_r = r * end.cos();
            torus = Some((r, 0.0, start, end - start));
        }
        _ => {}
    }
    let top_point = add(axis_point, scale(axis, top_h));
    let bottom_point = add(axis_point, scale(axis, bottom_h));
    let boss = !is_concave(model, face, surface, axis, axis_point, point_on, torus);
    let mut seg = Segment {
        kind,
        faces: vec![face],
        top_radius: top_r,
        bottom_radius: bottom_r,
        top_point,
        bottom_point,
        flat_normal: axis,
        torus,
        radial_change: RadialChange::Constant,
        id: 0,
        codes: Vec::new(),
        split: external.len() == 1 && !matches!(sphere_as_torus(&loops), Some((_, true))),
        boss,
        ends: (0, 0),
    };
    let end_of = |i: Option<usize>| {
        i.map_or(0, |i| {
            if loops[i].edges.is_empty() {
                2
            } else {
                loop_end_type(model, face, kind, axis, &loops[i])
            }
        })
    };
    seg.ends = (end_of(top_loop), end_of(bottom_loop));
    if kind == SegmentKind::Cone {
        let at_apex = |hh: f64| (hh - apex_h).abs() <= 1e-7;
        match (at_apex(top_h), at_apex(bottom_h)) {
            (true, false) if seg.ends.0 == 0 => seg.ends.0 = 2,
            (false, true) if seg.ends.1 == 0 => seg.ends.1 = 2,
            _ => {}
        }
    }
    if reversed_torus {
        seg.reverse();
        if seg.bottom_radius.abs() <= 1e-7 {
            return None;
        }
    }
    Some(RawSegment {
        seg,
        axis_point,
        axis,
        top_h,
        top_loop,
        bottom_loop,
        loops,
    })
}

fn is_concave(
    model: &dyn HoleModel,
    face: FaceRef,
    surface: HoleSurface,
    axis: V,
    axis_point: V,
    point_on: V,
    torus: Option<(f64, f64, f64, f64)>,
) -> bool {
    let n = unit(vv(model.normal_at(
        face,
        Point3::new(
            point_on[0] / MM_PER_CM,
            point_on[1] / MM_PER_CM,
            point_on[2] / MM_PER_CM,
        ),
    )));
    let radial = |p: V| {
        let off = sub(p, axis_point);
        sub(off, scale(axis, dot(off, axis)))
    };
    match surface {
        HoleSurface::Cylinder { radius, .. } => {
            let stepped = add(point_on, scale(n, radius * MM_PER_CM));
            norm(radial(stepped)) <= 1e-6
        }
        HoleSurface::Cone { .. } => dot(n, unit(radial(point_on))) <= -1e-9,
        HoleSurface::Torus { .. } | HoleSurface::Sphere { .. } => {
            let (minor, major, start, sweep) = torus.unwrap_or_default();
            let r0 = major + minor * start.cos();
            let r1 = major + minor * (start + sweep).cos();
            if (r0 - r1).abs() <= 5e-9 {
                return true;
            }
            // The normal points away from the tube centre for a concave (hole) torus face
            // when the material is outside the tube.
            let r = unit(radial(point_on));
            let tube_centre = add(axis_point, scale(r, major));
            let from_centre = sub(point_on, tube_centre);
            dot(n, from_centre) < 0.0
        }
        _ => false,
    }
}

/// Options of a recognition run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RecognizedHolesInput {
    /// Leave out partial holes (default true).
    pub are_partial_holes_filtered: bool,
}

impl Default for RecognizedHolesInput {
    fn default() -> Self {
        RecognizedHolesInput {
            are_partial_holes_filtered: true,
        }
    }
}

/// Recognises the holes of the bodies, in builder order (bodies, then axes, then top-down).
pub fn build_holes(
    model: &dyn HoleModel,
    bodies: &[usize],
    input: RecognizedHolesInput,
) -> Vec<Hole> {
    let mut out = Vec::new();
    for &body in bodies {
        let mut segments: Vec<RawSegment> = Vec::new();
        for face in model.faces(body) {
            let Some(raw) = segment_of_face(model, face) else {
                continue;
            };
            if let Some(existing) = segments.iter_mut().find(|s| {
                s.seg.kind == raw.seg.kind
                    && norm(sub(s.seg.top_point, raw.seg.top_point)) <= 1e-7
                    && norm(sub(s.seg.bottom_point, raw.seg.bottom_point)) <= 1e-7
                    && (s.seg.top_radius - raw.seg.top_radius).abs() < 1e-7
                    && (s.seg.bottom_radius - raw.seg.bottom_radius).abs() < 1e-7
            }) {
                existing.seg.faces.push(face);
                existing.seg.faces.sort_unstable();
                existing.seg.ends = (
                    existing.seg.ends.0.max(raw.seg.ends.0),
                    existing.seg.ends.1.max(raw.seg.ends.1),
                );
                existing.loops.extend(raw.loops);
                continue;
            }
            segments.push(raw);
        }
        // Group by axis.
        let mut axes: Vec<Vec<RawSegment>> = Vec::new();
        for s in segments {
            let same = |o: &RawSegment| {
                (0..3).all(|i| (o.axis_point[i] - s.axis_point[i]).abs() <= 1e-5)
                    && (0..3).all(|i| (o.axis[i] - s.axis[i]).abs() <= 1e-5)
                    && o.seg.boss == s.seg.boss
            };
            match axes.iter_mut().find(|a| same(&a[0])) {
                Some(a) => a.push(s),
                None => axes.push(vec![s]),
            }
        }
        for mut on_axis in axes {
            on_axis.sort_by(|a, b| b.top_h.total_cmp(&a.top_h));
            let mut chains: Vec<Vec<RawSegment>> = Vec::new();
            let mut lowest: Option<V> = None;
            for s in on_axis {
                let starts_new = match lowest {
                    None => true,
                    Some(low) => norm(sub(s.seg.top_point, low)) >= 0.01,
                };
                let bottom = s.seg.bottom_point;
                if starts_new {
                    chains.push(vec![s]);
                    lowest = Some(bottom);
                } else {
                    let low = lowest.expect("set");
                    if dot(sub(bottom, low), chains.last().expect("one")[0].axis) < 0.0 {
                        lowest = Some(bottom);
                    }
                    chains.last_mut().expect("one").push(s);
                }
            }
            for chain in chains {
                if let Some(h) = finish_hole(model, body, chain, input) {
                    out.push(h);
                }
            }
        }
    }
    out
}

fn reverse_hole(h: &mut Hole) {
    h.segments.reverse();
    for s in &mut h.segments {
        s.reverse();
    }
    h.normal = scale(h.normal, -1.0);
}

/// Finds the flat face among the planar neighbours of a loop: the first one perpendicular to
/// the axis, or the single non-perpendicular candidate when `allow_single` is set.
fn find_flat(
    model: &dyn HoleModel,
    loops: &[ModelLoop],
    loop_index: Option<usize>,
    axis: V,
    allow_single: bool,
) -> Option<(FaceRef, bool)> {
    let l = &loops[loop_index?];
    let mut candidates: Vec<(FaceRef, V)> = Vec::new();
    for e in &l.edges {
        if let Some((f, _)) = e.partner
            && let HoleSurface::Plane { normal, .. } = model.surface(f)
            && !candidates.iter().any(|(c, _)| *c == f)
        {
            candidates.push((f, vv(normal)));
        }
    }
    for (f, n) in &candidates {
        if norm(cross(unit(*n), axis)) <= 1e-9 {
            return Some((*f, true));
        }
    }
    if allow_single && candidates.len() == 1 {
        return Some((candidates[0].0, false));
    }
    None
}

fn flat_extent(model: &dyn HoleModel, face: FaceRef, axis_point: V, axis: V) -> f64 {
    let mut r: f64 = 0.0;
    for l in model.loops(face) {
        for e in &l.edges {
            for p in &e.points {
                let off = sub(mm(*p), axis_point);
                r = r.max(norm(sub(off, scale(axis, dot(off, axis)))));
            }
        }
    }
    r
}

fn finish_hole(
    model: &dyn HoleModel,
    body: usize,
    chain: Vec<RawSegment>,
    input: RecognizedHolesInput,
) -> Option<Hole> {
    let axis = chain[0].axis;
    let axis_point = chain[0].axis_point;
    let loops: Vec<(Vec<ModelLoop>, Option<usize>, Option<usize>)> = chain
        .iter()
        .map(|r| (r.loops.clone(), r.top_loop, r.bottom_loop))
        .collect();
    let mut segs: Vec<Segment> = chain.into_iter().map(|r| r.seg).collect();
    let mut loops = loops;
    // Builder orientation.
    let first_top = segs[0].top_radius * 2.0;
    let last_bottom = segs.last()?.bottom_radius * 2.0;
    let (top_end, bottom_end) = (segs[0].ends.0, segs.last()?.ends.1);
    let bored = |e: EndType| e == 2 || e == 3;
    // Not widening downward: reverse only a drilled or bored top over a non-drilled,
    // non-bored bottom of the same diameter. Widening downward: reverse, then back again when
    // the new top is drilled or bored and the new bottom is through.
    let reverse = if last_bottom <= first_top + 1e-7 {
        bored(top_end) && !bored(bottom_end) && (first_top - last_bottom).abs() <= 1e-7
    } else {
        !(bored(bottom_end) && top_end == 1)
    };
    let mut normal = axis;
    if reverse {
        segs.reverse();
        loops.reverse();
        for (s, l) in segs.iter_mut().zip(loops.iter_mut()) {
            s.reverse();
            std::mem::swap(&mut l.1, &mut l.2);
        }
        normal = scale(normal, -1.0);
    }
    if segs.iter().any(|s| s.boss) {
        return None;
    }
    let partial = segs.iter().all(|s| s.split);
    if partial && input.are_partial_holes_filtered {
        return None;
    }
    // Assemble with flats and ids.
    let mut out: Vec<Segment> = Vec::new();
    let mut codes = Vec::new();
    let mut next_id = 0;
    let count = segs.len();
    for (i, mut s) in segs.into_iter().enumerate() {
        if let Some(prev) = out.last().cloned()
            && (prev.bottom_radius * 2.0 - s.top_radius * 2.0).abs() >= 1e-5
        {
            let (pl, _, pb) = &loops[i - 1];
            let mut flat = Segment {
                kind: SegmentKind::Flat,
                faces: Vec::new(),
                top_radius: prev.bottom_radius,
                bottom_radius: s.top_radius,
                top_point: prev.bottom_point,
                bottom_point: prev.bottom_point,
                flat_normal: normal,
                torus: None,
                radial_change: if prev.bottom_radius - s.top_radius <= 1e-5 {
                    RadialChange::Increasing
                } else {
                    RadialChange::Decreasing
                },
                id: next_id,
                codes: Vec::new(),
                split: false,
                boss: false,
                ends: (0, 0),
            };
            if let Some((f, _)) = find_flat(model, pl, *pb, axis, false) {
                flat.faces.push(f);
                let limit = (prev.bottom_radius * 2.0).max(s.top_radius * 2.0);
                if flat_extent(model, f, axis_point, axis) > limit + 1e-5 {
                    flat.codes.push(HoleCode::WarningFaceTooLarge);
                }
                next_id += 1;
                out.push(flat);
            } else {
                codes.push(HoleCode::ErrorMissingFlatFace);
            }
        }
        s.id = next_id;
        next_id += 1;
        if s.split {
            s.codes.push(HoleCode::WarningSplitFace);
        }
        s.radial_change = match s.kind {
            SegmentKind::Cone => {
                if s.top_radius <= s.bottom_radius {
                    RadialChange::Increasing
                } else {
                    RadialChange::Decreasing
                }
            }
            SegmentKind::Torus => {
                if (s.top_radius - s.bottom_radius).abs() < 1e-5 {
                    RadialChange::Constant
                } else if s.top_radius > s.bottom_radius {
                    RadialChange::Decreasing
                } else {
                    RadialChange::Increasing
                }
            }
            _ => RadialChange::Constant,
        };
        if s.kind == SegmentKind::Torus
            && (s.top_radius * 2.0).abs() <= 1e-5
            && (s.bottom_radius * 2.0).abs() <= 1e-5
        {
            s.codes.push(HoleCode::ErrorTorusWithoutData);
        }
        let last = i + 1 == count;
        if last && s.ends.1 == 0 {
            s.codes.push(HoleCode::ErrorUnknownEndType);
        }
        let bottom_flat_needed = last && s.ends.1 == 3;
        let (bottom_point, bottom_radius) = (s.bottom_point, s.bottom_radius);
        out.push(s);
        if bottom_flat_needed {
            let (pl, _, pb) = &loops[i];
            match find_flat(model, pl, *pb, axis, true) {
                Some((f, perpendicular)) => {
                    if !perpendicular {
                        codes.push(HoleCode::WarningBottomFaceNotPerpendicular);
                    }
                    let mut flat = Segment {
                        kind: SegmentKind::Flat,
                        faces: vec![f],
                        top_radius: bottom_radius,
                        bottom_radius: 0.0,
                        top_point: bottom_point,
                        bottom_point,
                        flat_normal: normal,
                        torus: None,
                        radial_change: RadialChange::Decreasing,
                        id: next_id,
                        codes: Vec::new(),
                        split: false,
                        boss: false,
                        ends: (0, 0),
                    };
                    if flat_extent(model, f, axis_point, axis) > bottom_radius * 2.0 + 1e-5 {
                        flat.codes.push(HoleCode::WarningFaceTooLarge);
                    }
                    next_id += 1;
                    out.push(flat);
                }
                None => codes.push(HoleCode::ErrorMissingFlatFace),
            }
        }
    }
    let last = out.last()?;
    let hole_type = u8::from(last.bottom_radius.abs() >= 1e-5);
    let top = out[0].top_point;
    let mut hole = Hole {
        body,
        segments: out,
        top,
        normal,
        hole_type,
        codes,
        partial,
    };
    if hole.hole_type == 1 && through_hole_should_reverse(&hole) {
        let bottom = hole.segments.last().map_or(hole.top, |s| s.bottom_point);
        reverse_hole(&mut hole);
        hole.top = bottom;
    }
    Some(hole)
}

/// Whether a through hole is turned around: radii that grow going down more often (or by
/// more, on a tie) than they shrink.
fn through_hole_should_reverse(h: &Hole) -> bool {
    let (mut inc, mut dec, mut sum_inc, mut sum_dec) = (0, 0, 0.0, 0.0);
    let mut prev = h.segments[0].top_radius;
    let mut step = |from: f64, to: f64| {
        let d = to - from;
        if d > 1e-5 {
            inc += 1;
            sum_inc += d;
        } else if d < -1e-5 {
            dec += 1;
            sum_dec += -d;
        }
    };
    for s in &h.segments {
        if matches!(s.kind, SegmentKind::Cylinder | SegmentKind::Cone) {
            step(prev, s.top_radius);
            step(s.top_radius, s.bottom_radius);
            prev = s.bottom_radius;
        }
    }
    if inc != dec {
        return inc > dec;
    }
    if sum_dec - sum_inc > 1e-5 {
        return false;
    }
    sum_inc - sum_dec > 1e-5
}

/// The API view of a segment (`RecognizedHoleSegment`), in centimetres and radians.
#[derive(Clone, Debug, PartialEq)]
pub struct RecognizedHoleSegment {
    /// `HoleSegmentType` value.
    pub hole_segment_type: i32,
    /// Top diameter.
    pub top_diameter: f64,
    /// Bottom diameter.
    pub bottom_diameter: f64,
    /// Height.
    pub height: f64,
    /// Unit axis.
    pub axis: Vector3,
    /// Cone half angle.
    pub half_angle: f64,
    /// Faces.
    pub faces: Vec<FaceRef>,
    /// Thread features on the faces.
    pub thread_features: Vec<String>,
}

impl RecognizedHoleSegment {
    /// Threaded when a thread feature is attached.
    #[must_use]
    pub fn is_threaded(&self) -> bool {
        !self.thread_features.is_empty()
    }
}

/// The API view of a hole (`RecognizedHole`), in centimetres.
#[derive(Clone, Debug, PartialEq)]
pub struct RecognizedHole {
    /// Unit axis pointing up and out.
    pub axis: Vector3,
    /// Top centre.
    pub top: Point3,
    /// Bottom centre.
    pub bottom: Point3,
    /// Top diameter.
    pub top_diameter: f64,
    /// Bottom diameter.
    pub bottom_diameter: f64,
    /// Total length.
    pub total_length: f64,
    /// Open bottom.
    pub is_through: bool,
    /// Has warnings.
    pub has_warnings: bool,
    /// Has errors.
    pub has_errors: bool,
    /// Segments top to bottom.
    pub segments: Vec<RecognizedHoleSegment>,
}

impl RecognizedHole {
    /// Any segment is threaded.
    #[must_use]
    pub fn is_threaded(&self) -> bool {
        self.segments.iter().any(RecognizedHoleSegment::is_threaded)
    }

    /// The segment at an index (`segment`).
    ///
    /// # Errors
    /// Code 3 for an index at or past the count.
    pub fn segment(&self, index: usize) -> crate::error::CamResult<&RecognizedHoleSegment> {
        self.segments
            .get(index)
            .ok_or_else(|| crate::error::CamError::bad_call(format!("there is no segment {index}")))
    }

    /// The API view of a recognised hole.
    #[must_use]
    pub fn of(h: &Hole, model: &dyn HoleModel) -> Self {
        let cm = |x: f64| x / MM_PER_CM;
        let p = |a: V| Point3::new(cm(a[0]), cm(a[1]), cm(a[2]));
        let vec3 = |a: V| Vector3::new(a[0], a[1], a[2]);
        let total = h.total_length();
        let bottom = sub(h.top, scale(h.normal, total));
        let segments: Vec<RecognizedHoleSegment> = h
            .segments
            .iter()
            .map(|s| RecognizedHoleSegment {
                hole_segment_type: s.kind as i32,
                top_diameter: cm(2.0 * s.top_radius),
                bottom_diameter: cm(2.0 * s.bottom_radius),
                height: cm(s.height()),
                axis: vec3(s.axis()),
                half_angle: s.half_angle(),
                faces: s.faces.clone(),
                thread_features: s
                    .faces
                    .iter()
                    .flat_map(|f| model.thread_features(*f))
                    .collect(),
            })
            .collect();
        RecognizedHole {
            axis: vec3(h.normal),
            top: p(h.top),
            bottom: p(bottom),
            top_diameter: h.segments.first().map_or(0.0, |s| cm(2.0 * s.top_radius)),
            bottom_diameter: h
                .segments
                .iter()
                .rev()
                .find(|s| s.kind != SegmentKind::Flat)
                .map_or(0.0, |s| cm(2.0 * s.bottom_radius)),
            total_length: cm(total),
            is_through: h.hole_type != 0,
            has_warnings: h.has_warnings(),
            has_errors: h.has_errors(),
            segments,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A mock model: faces with a surface, loops and an outward-normal rule.
    struct Mock {
        faces: Vec<(HoleSurface, Vec<ModelLoop>, Point3, Normal)>,
    }

    #[derive(Clone, Copy)]
    enum Normal {
        /// Radial from the z axis, pointing inward (a hole wall) or outward (a boss).
        Radial(bool),
        /// A fixed vector.
        Fixed(Vector3),
    }

    impl HoleModel for Mock {
        fn faces(&self, _body: usize) -> Vec<FaceRef> {
            (0..self.faces.len()).collect()
        }
        fn surface(&self, face: FaceRef) -> HoleSurface {
            self.faces[face].0
        }
        fn loops(&self, face: FaceRef) -> Vec<ModelLoop> {
            self.faces[face].1.clone()
        }
        fn point_on(&self, face: FaceRef) -> Point3 {
            self.faces[face].2
        }
        fn normal_at(&self, face: FaceRef, p: Point3) -> Vector3 {
            match self.faces[face].3 {
                Normal::Radial(inward) => {
                    let r = (p.x * p.x + p.y * p.y).sqrt();
                    let s = if inward { -1.0 } else { 1.0 };
                    Vector3::new(s * p.x / r, s * p.y / r, 0.0)
                }
                Normal::Fixed(n) => n,
            }
        }
        fn thread_features(&self, face: FaceRef) -> Vec<String> {
            if face == 99 {
                vec!["t".into()]
            } else {
                Vec::new()
            }
        }
    }

    fn circle(z: f64, r: f64, partner: Option<(FaceRef, bool)>, c: EdgeConvexity) -> ModelEdge {
        ModelEdge {
            points: vec![
                Point3::new(r, 0.0, z),
                Point3::new(-r, 0.0, z),
                Point3::new(0.0, r, z),
            ],
            end_point: Point3::new(r, 0.0, z),
            circle: Some((Point3::new(0.0, 0.0, z), Vector3::new(0.0, 0.0, 1.0), r)),
            partner,
            convexity: c,
        }
    }

    fn lp(edges: Vec<ModelEdge>) -> ModelLoop {
        ModelLoop {
            external: true,
            edges,
        }
    }

    fn cyl(r: f64) -> HoleSurface {
        HoleSurface::Cylinder {
            point: Point3::new(0.0, 0.0, 0.0),
            axis: Vector3::new(0.0, 0.0, -1.0),
            radius: r,
        }
    }

    fn plane(z: f64) -> HoleSurface {
        HoleSurface::Plane {
            point: Point3::new(0.0, 0.0, z),
            normal: Vector3::new(0.0, 0.0, 1.0),
        }
    }

    fn up() -> Normal {
        Normal::Fixed(Vector3::new(0.0, 0.0, 1.0))
    }

    #[test]
    fn entry_points_need_a_body_and_check_indices() {
        let m = Mock { faces: Vec::new() };
        let e = recognize_holes(&m, &[None, None], None).unwrap_err();
        assert_eq!(e.code, crate::error::ErrorCode::BadApiCall);
        assert!(recognize_hole_groups(&m, &[], None).is_err());
        assert!(
            recognize_holes(&m, &[None, Some(0)], None)
                .unwrap()
                .is_empty()
        );
        assert!(
            recognize_hole_groups(&m, &[Some(0)], None)
                .unwrap()
                .is_empty()
        );
        assert!(item(&[1, 2], 2).is_err());
        assert_eq!(*item(&[1, 2], 1).unwrap(), 2);
        assert!(RecognizedHolesInput::default().are_partial_holes_filtered);
    }

    #[test]
    fn a_plain_through_hole() {
        // Face 0: top plane, face 1: bottom plane, face 2: the wall (r = 0.5 cm, z 0..-2).
        let m = Mock {
            faces: vec![
                (plane(0.0), vec![], Point3::new(3.0, 0.0, 0.0), up()),
                (plane(-2.0), vec![], Point3::new(3.0, 0.0, -2.0), up()),
                (
                    cyl(0.5),
                    vec![
                        lp(vec![circle(
                            0.0,
                            0.5,
                            Some((0, false)),
                            EdgeConvexity::Convex,
                        )]),
                        lp(vec![circle(
                            -2.0,
                            0.5,
                            Some((1, false)),
                            EdgeConvexity::Convex,
                        )]),
                    ],
                    Point3::new(0.5, 0.0, -1.0),
                    Normal::Radial(true),
                ),
            ],
        };
        let holes = build_holes(&m, &[0], RecognizedHolesInput::default());
        assert_eq!(holes.len(), 1);
        let h = RecognizedHole::of(&holes[0], &m);
        assert!(h.is_through);
        assert!((h.total_length - 2.0).abs() < 1e-12);
        assert!((h.top_diameter - 1.0).abs() < 1e-12);
        assert!((h.bottom_diameter - 1.0).abs() < 1e-12);
        assert!((h.top.z - 0.0).abs() < 1e-12 && (h.bottom.z + 2.0).abs() < 1e-12);
        assert!((h.axis.z - 1.0).abs() < 1e-12);
        assert_eq!(h.segments.len(), 1);
        assert_eq!(h.segments[0].hole_segment_type, 0);
        assert!(!h.has_errors && !h.has_warnings && !h.is_threaded());
        assert!(h.segment(1).is_err());
    }

    #[test]
    fn a_counterbored_hole_with_a_drill_point() {
        // 0 top plane, 1 counterbore floor (annulus at z = -0.5), 2 counterbore wall
        // (r 1, z 0..-0.5), 3 drill wall (r 0.5, z -0.5..-1.5), 4 drill point cone (apex -2).
        let half = (0.5_f64 / 0.5).atan();
        let m = Mock {
            faces: vec![
                (plane(0.0), vec![], Point3::new(3.0, 0.0, 0.0), up()),
                (
                    plane(-0.5),
                    vec![ModelLoop {
                        external: true,
                        edges: vec![circle(-0.5, 1.0, Some((2, true)), EdgeConvexity::Concave)],
                    }],
                    Point3::new(0.75, 0.0, -0.5),
                    up(),
                ),
                (
                    cyl(1.0),
                    vec![
                        lp(vec![circle(
                            0.0,
                            1.0,
                            Some((0, false)),
                            EdgeConvexity::Convex,
                        )]),
                        lp(vec![circle(
                            -0.5,
                            1.0,
                            Some((1, true)),
                            EdgeConvexity::Concave,
                        )]),
                    ],
                    Point3::new(1.0, 0.0, -0.25),
                    Normal::Radial(true),
                ),
                (
                    cyl(0.5),
                    vec![
                        lp(vec![circle(
                            -0.5,
                            0.5,
                            Some((1, true)),
                            EdgeConvexity::Convex,
                        )]),
                        lp(vec![circle(
                            -1.5,
                            0.5,
                            Some((4, true)),
                            EdgeConvexity::Concave,
                        )]),
                    ],
                    Point3::new(0.5, 0.0, -1.0),
                    Normal::Radial(true),
                ),
                (
                    HoleSurface::Cone {
                        apex: Point3::new(0.0, 0.0, -2.0),
                        axis: Vector3::new(0.0, 0.0, 1.0),
                        half_angle: half,
                    },
                    vec![
                        lp(vec![circle(
                            -1.5,
                            0.5,
                            Some((3, true)),
                            EdgeConvexity::Concave,
                        )]),
                        lp(vec![]),
                    ],
                    Point3::new(0.25, 0.0, -1.75),
                    Normal::Fixed(Vector3::new(
                        -std::f64::consts::FRAC_1_SQRT_2,
                        0.0,
                        std::f64::consts::FRAC_1_SQRT_2,
                    )),
                ),
            ],
        };
        let holes = build_holes(&m, &[0], RecognizedHolesInput::default());
        assert_eq!(holes.len(), 1);
        let raw = &holes[0];
        let kinds: Vec<SegmentKind> = raw.segments.iter().map(|s| s.kind).collect();
        assert_eq!(
            kinds,
            vec![
                SegmentKind::Cylinder,
                SegmentKind::Flat,
                SegmentKind::Cylinder,
                SegmentKind::Cone
            ]
        );
        let ids: Vec<u32> = raw.segments.iter().map(|s| s.id).collect();
        assert_eq!(ids, vec![0, 1, 2, 3]);
        assert_eq!(raw.segments[1].radial_change, RadialChange::Decreasing);
        assert_eq!(raw.segments[3].radial_change, RadialChange::Decreasing);
        let h = RecognizedHole::of(raw, &m);
        assert!(!h.is_through);
        assert!((h.total_length - 2.0).abs() < 1e-9);
        assert!((h.top_diameter - 2.0).abs() < 1e-12);
        assert!(h.bottom_diameter.abs() < 1e-12);
        let cone = &h.segments[3];
        assert!((cone.half_angle - (5.0_f64 / 5.0).atan()).abs() < 1e-12);
        assert!((cone.top_diameter - 1.0).abs() < 1e-9);
        let flat = &h.segments[1];
        assert_eq!(flat.hole_segment_type, 2);
        assert_eq!(flat.height, 0.0);
        assert!(
            (flat.top_diameter - 2.0).abs() < 1e-12 && (flat.bottom_diameter - 1.0).abs() < 1e-12
        );
    }

    #[test]
    fn bosses_and_partial_holes_are_dropped() {
        let boss = Mock {
            faces: vec![(
                cyl(0.5),
                vec![
                    lp(vec![circle(0.0, 0.5, None, EdgeConvexity::Convex)]),
                    lp(vec![circle(-2.0, 0.5, None, EdgeConvexity::Convex)]),
                ],
                Point3::new(0.5, 0.0, -1.0),
                Normal::Radial(false),
            )],
        };
        assert!(build_holes(&boss, &[0], RecognizedHolesInput::default()).is_empty());
        let partial = Mock {
            faces: vec![(
                cyl(0.5),
                vec![lp(vec![
                    circle(0.0, 0.5, None, EdgeConvexity::Convex),
                    circle(-2.0, 0.5, None, EdgeConvexity::Convex),
                ])],
                Point3::new(0.5, 0.0, -1.0),
                Normal::Radial(true),
            )],
        };
        assert!(build_holes(&partial, &[0], RecognizedHolesInput::default()).is_empty());
        let kept = build_holes(
            &partial,
            &[0],
            RecognizedHolesInput {
                are_partial_holes_filtered: false,
            },
        );
        assert_eq!(kept.len(), 1);
        assert!(kept[0].partial);
        let h = RecognizedHole::of(&kept[0], &partial);
        assert!(h.has_warnings);
        // An unknown bottom end is an error and leaves the hole open.
        assert!(h.has_errors);
        assert!(h.is_through);
    }

    #[test]
    fn a_through_hole_turns_toward_its_narrowing() {
        // Wide at the bottom (r 1, z -1..-2), narrow at the top (r 0.5, z 0..-1).
        let m = Mock {
            faces: vec![
                (plane(0.0), vec![], Point3::new(3.0, 0.0, 0.0), up()),
                (plane(-2.0), vec![], Point3::new(3.0, 0.0, -2.0), up()),
                (
                    plane(-1.0),
                    vec![],
                    Point3::new(0.75, 0.0, -1.0),
                    Normal::Fixed(Vector3::new(0.0, 0.0, -1.0)),
                ),
                (
                    cyl(0.5),
                    vec![
                        lp(vec![circle(
                            0.0,
                            0.5,
                            Some((0, false)),
                            EdgeConvexity::Convex,
                        )]),
                        lp(vec![circle(
                            -1.0,
                            0.5,
                            Some((2, true)),
                            EdgeConvexity::Convex,
                        )]),
                    ],
                    Point3::new(0.5, 0.0, -0.5),
                    Normal::Radial(true),
                ),
                (
                    cyl(1.0),
                    vec![
                        lp(vec![circle(
                            -1.0,
                            1.0,
                            Some((2, true)),
                            EdgeConvexity::Concave,
                        )]),
                        lp(vec![circle(
                            -2.0,
                            1.0,
                            Some((1, false)),
                            EdgeConvexity::Convex,
                        )]),
                    ],
                    Point3::new(1.0, 0.0, -1.5),
                    Normal::Radial(true),
                ),
            ],
        };
        let holes = build_holes(&m, &[0], RecognizedHolesInput::default());
        assert_eq!(holes.len(), 1);
        let h = RecognizedHole::of(&holes[0], &m);
        assert!(h.is_through);
        // Seen from the bottom the radii shrink, so the hole faces down.
        assert!((h.axis.z + 1.0).abs() < 1e-12);
        assert!((h.top.z + 2.0).abs() < 1e-12);
        assert!((h.top_diameter - 2.0).abs() < 1e-12);
        assert!((h.bottom_diameter - 1.0).abs() < 1e-12);
        assert_eq!(holes[0].segments[1].kind, SegmentKind::Flat);
        assert_eq!(holes[0].segments[1].radial_change, RadialChange::Decreasing);
    }
}

/// `RecognizedHole.recognizeHolesWithInput`: the holes of the bodies as a sorted flat list.
/// Entries that do not resolve to a body (`None`) are skipped; the retired call without an
/// input uses the default input (partial holes filtered).
///
/// # Errors
/// Code 3 when no body is left.
pub fn recognize_holes(
    model: &dyn HoleModel,
    bodies: &[Option<usize>],
    input: Option<RecognizedHolesInput>,
) -> crate::error::CamResult<Vec<RecognizedHole>> {
    let resolved: Vec<usize> = bodies.iter().flatten().copied().collect();
    if resolved.is_empty() {
        return Err(crate::error::CamError::bad_call(
            "no bodies to recognise holes in",
        ));
    }
    let mut holes = build_holes(model, &resolved, input.unwrap_or_default());
    super::signature::sort_holes(&mut holes);
    Ok(holes.iter().map(|h| RecognizedHole::of(h, model)).collect())
}

/// A recognised hole group (`RecognizedHoleGroup`).
#[derive(Clone, Debug, PartialEq)]
pub struct RecognizedHoleGroup {
    /// Holes in group order.
    pub holes: Vec<RecognizedHole>,
    /// The signature trees of the holes (from the raw holes).
    pub raw: Vec<Hole>,
}

impl RecognizedHoleGroup {
    /// Any hole has warnings.
    #[must_use]
    pub fn has_warnings(&self) -> bool {
        self.holes.iter().any(|h| h.has_warnings)
    }

    /// Any hole has errors.
    #[must_use]
    pub fn has_errors(&self) -> bool {
        self.holes.iter().any(|h| h.has_errors)
    }

    /// The hole at an index (`item`).
    ///
    /// # Errors
    /// Code 3 for an index at or past the count.
    pub fn item(&self, index: usize) -> crate::error::CamResult<&RecognizedHole> {
        self.holes
            .get(index)
            .ok_or_else(|| crate::error::CamError::bad_call(format!("there is no hole {index}")))
    }
}

/// `RecognizedHoleGroup.recognizeHoleGroupsWithInput`: the holes of the bodies grouped by
/// signature.
///
/// # Errors
/// Code 3 when no body is left.
pub fn recognize_hole_groups(
    model: &dyn HoleModel,
    bodies: &[Option<usize>],
    input: Option<RecognizedHolesInput>,
) -> crate::error::CamResult<Vec<RecognizedHoleGroup>> {
    let resolved: Vec<usize> = bodies.iter().flatten().copied().collect();
    if resolved.is_empty() {
        return Err(crate::error::CamError::bad_call(
            "no bodies to recognise holes in",
        ));
    }
    let holes = build_holes(model, &resolved, input.unwrap_or_default());
    Ok(super::signature::group_holes(model, holes)
        .into_iter()
        .map(|g| RecognizedHoleGroup {
            holes: g.iter().map(|h| RecognizedHole::of(h, model)).collect(),
            raw: g,
        })
        .collect())
}

/// The item of a collection (`RecognizedHoles.item`, `RecognizedHoleGroups.item`).
///
/// # Errors
/// Code 3 for an index at or past the count.
pub fn item<T>(items: &[T], index: usize) -> crate::error::CamResult<&T> {
    items
        .get(index)
        .ok_or_else(|| crate::error::CamError::bad_call(format!("there is no item {index}")))
}
