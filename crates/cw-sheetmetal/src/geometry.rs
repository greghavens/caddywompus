//! The geometric operations the sheet-metal features apply to sheet bodies.
//!
//! Each operation works on the unfolded form kept by [`crate::body::SheetBody`]: it adds
//! or reshapes pieces of the flat region and the solid is regenerated from them.

use std::f64::consts::TAU;

use cw_features::extrude::{ProfileGeometry, ProfileShape};
use cw_math::{Point3, Vector3};

use crate::body::{
    BodyKey, EPS, EdgeKind, EdgeRef, FaceKind, FaceRef, Frame, P2, Panel, Piece, Seg, SheetBody,
    Zone, collinear_overlap, loop_area, polygon, reverse_loop,
};
use crate::enums::{
    BendPositionTypes, FlangeHeightDatumTypes, FlangeOrientations, HemFeatureDefinitionTypes,
};
use crate::error::{SheetMetalError, failure};

/// An in-plane axis for a plane with unit normal `n`: the world X axis projected into
/// the plane, or the world Y axis when X is (nearly) normal to it.
fn plane_x_axis(n: Vector3) -> Vector3 {
    let pick = if n.x.abs() < 0.9 {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    let d = pick.dot(n);
    (pick - n * d).normalized()
}

/// The flat placement of a sheet whose reference side lies in a profile plane: origin at
/// the profile origin, `w` along `normal`.
pub(crate) fn plane_frame(origin: Point3, normal: Vector3) -> Frame {
    let n = normal.normalized();
    Frame::from_xz(origin, plane_x_axis(n), n)
}

/// The flat coordinates of model point `p` in `frame` (whose `w` is ignored).
pub(crate) fn to_flat(frame: &Frame, p: Point3) -> P2 {
    let rel = [p.x - frame.o[0], p.y - frame.o[1], p.z - frame.o[2]];
    P2::new(
        rel[0] * frame.x[0] + rel[1] * frame.x[1] + rel[2] * frame.x[2],
        rel[0] * frame.y[0] + rel[1] * frame.y[1] + rel[2] * frame.y[2],
    )
}

/// The outline of a closed profile in `frame`'s flat coordinates.
fn profile_outline(frame: &Frame, profile: &ProfileGeometry) -> Result<Vec<Seg>, SheetMetalError> {
    match &profile.shape {
        ProfileShape::Circle { center, radius } => {
            let c = to_flat(frame, *center);
            Ok(vec![Seg::Arc {
                c,
                r: *radius,
                start: 0.0,
                sweep: TAU,
            }])
        }
        ProfileShape::Polygon { points, closed } => {
            if !*closed || points.len() < 3 {
                return Err(SheetMetalError::Compute(
                    "a base flange needs a closed profile",
                ));
            }
            let flat: Vec<P2> = points.iter().map(|&p| to_flat(frame, p)).collect();
            Ok(crate::body::polygon(&flat))
        }
        ProfileShape::Unresolved => Err(SheetMetalError::Compute(
            "the profile no longer resolves to geometry",
        )),
    }
}

/// The body a base flange builds from one closed profile: the profile's region,
/// thickened by `thickness` on the side `orientation` names (side one is the positive
/// side of the profile normal, side two the negative side, centered splits it).
pub(crate) fn base_flange_body(
    key: BodyKey,
    profile: &ProfileGeometry,
    orientation: FlangeOrientations,
    thickness: f64,
) -> Result<SheetBody, SheetMetalError> {
    let n = profile.normal.normalized();
    let x = plane_x_axis(n);
    let frame = match orientation {
        FlangeOrientations::SideOne => Frame::from_xz(profile.origin, x, n),
        FlangeOrientations::SideTwo => Frame::from_xz(profile.origin, x, -n),
        FlangeOrientations::Centered => {
            Frame::from_xz(profile.origin + n * (-thickness / 2.0), x, n)
        }
    };
    let outline = profile_outline(&frame, profile)?;
    Ok(SheetBody::from_panel(key, thickness, outline, frame))
}

/// The sheet of a contour flange (§6.4): the open polyline `profile` swept along its
/// plane normal over `[from, to]` (signed distances along the normal) and thickened by
/// `thickness`. Side one puts the thickness on the side the first segment's direction ×
/// the normal points to, side two on the other side, centered half on each. Every corner
/// becomes a bend of inner radius `bend.radius`: the profile is the inner face of a bend
/// that turns away from the thickness, the outer face of one that turns toward it (the
/// mid-surface when centered), and each straight is shortened by the bend's set-back
/// measured on the profile.
pub(crate) fn contour_flange_body(
    key: BodyKey,
    profile: &ProfileGeometry,
    orientation: FlangeOrientations,
    from: f64,
    to: f64,
    thickness: f64,
    bend: BendValues,
) -> Result<SheetBody, SheetMetalError> {
    let fail = || SheetMetalError::Compute(failure::FLANGE_PROFILE_REJECTED);
    let ProfileShape::Polygon {
        points,
        closed: false,
    } = &profile.shape
    else {
        return Err(fail());
    };
    let n = profile.normal.normalized();
    // The points projected into the profile plane, without repeats.
    let mut pts: Vec<Point3> = Vec::with_capacity(points.len());
    for &q in points {
        let q = q - n * (q - profile.origin).dot(n);
        if pts
            .last()
            .is_none_or(|&last| (q - last).length() > EPS * 10.0)
        {
            pts.push(q);
        }
    }
    if pts.len() < 2 || (to - from).abs() <= EPS * 10.0 {
        return Err(fail());
    }
    let dirs: Vec<Vector3> = pts.windows(2).map(|w| (w[1] - w[0]).normalized()).collect();
    let lengths: Vec<f64> = pts.windows(2).map(|w| (w[1] - w[0]).length()).collect();
    let d0 = dirs[0];
    let side = d0.cross(n).normalized();
    // +1 when the thickness lies on the side direction × normal of every segment.
    let sigma = if orientation == FlangeOrientations::SideTwo {
        -1.0
    } else {
        1.0
    };
    let thick_dir = side * sigma;
    let t = thickness;
    // The turn at each inner vertex, about the normal, and the bend it becomes: positive
    // folds toward the thickness side.
    let mut angles = Vec::with_capacity(dirs.len() - 1);
    let mut trims = Vec::with_capacity(dirs.len() - 1);
    for w in dirs.windows(2) {
        let turn = w[0].cross(w[1]).dot(n).atan2(w[0].dot(w[1]));
        if (turn.abs() - std::f64::consts::PI).abs() < 1e-9 {
            return Err(fail());
        }
        // A positive turn about the normal swings the direction toward normal × d, away
        // from the side direction × normal.
        let toward_thickness = sigma * turn < 0.0;
        let angle = if toward_thickness {
            turn.abs()
        } else {
            -turn.abs()
        };
        let rho = match orientation {
            FlangeOrientations::Centered => bend.radius + t / 2.0,
            _ if toward_thickness => bend.radius + t,
            _ => bend.radius,
        };
        angles.push(angle);
        trims.push(rho * (turn.abs() / 2.0).tan());
    }
    let mut straights = Vec::with_capacity(lengths.len());
    for (i, &len) in lengths.iter().enumerate() {
        let before = if i > 0 { trims[i - 1] } else { 0.0 };
        let after = trims.get(i).copied().unwrap_or(0.0);
        let run = len - before - after;
        if run < -EPS * 10.0 {
            return Err(fail());
        }
        straights.push(run.max(0.0));
    }
    if straights[0] <= EPS * 10.0 {
        return Err(fail());
    }
    // Flat frame: u along the first segment, w toward the thickness; the profile surface
    // is w = 0 (w = T/2 when centered).
    let origin = match orientation {
        FlangeOrientations::Centered => pts[0] - thick_dir * (t / 2.0),
        _ => pts[0],
    };
    let frame = Frame::from_xz(origin, d0, thick_dir);
    let y = Vector3::new(frame.y[0], frame.y[1], frame.y[2]);
    let (v0, v1) = if y.dot(n) > 0.0 {
        (from.min(to), from.max(to))
    } else {
        (-from.max(to), -from.min(to))
    };
    let first = polygon(&[
        P2::new(0.0, v0),
        P2::new(straights[0], v0),
        P2::new(straights[0], v1),
        P2::new(0.0, v1),
    ]);
    let mut body = SheetBody::from_panel(key, t, first, frame);
    let mut steps = Vec::with_capacity(2 * angles.len());
    for (angle, run) in angles.iter().zip(&straights[1..]) {
        steps.push(Step::Bend {
            angle: *angle,
            radius: bend.radius,
        });
        steps.push(Step::Straight(*run));
    }
    if !steps.is_empty() {
        grow(
            &mut body,
            P2::new(straights[0], v0),
            P2::new(straights[0], v1),
            P2::new(1.0, 0.0),
            &steps,
            bend.k_factor,
        )?;
    }
    Ok(body)
}

// ---------------------------------------------------------------------------
// Bends grown from an outline edge
// ---------------------------------------------------------------------------

/// The edge is not a face edge of the body (code 3 at compute).
const EDGE_NOT_IN_BODY_MSG: &str = "the edge does not belong to a sheet-metal body here";
/// The edge does not run along the outline of a flat face.
const EDGE_NOT_OUTLINE_MSG: &str = "the edge must be a straight edge on the outline of a flat face";
/// The cut-back or extension of the face beside the edge has no room.
const NO_ROOM_MSG: &str = "the face beside the edge is too small for the bend";
/// The neighbouring outline at an edge end is curved or parallel, so it cannot be cut back.
const NEIGHBOUR_MSG: &str = "the outline next to the edge cannot be cut back for the bend";

/// The bend values a feature applies: the inner radius and the K factor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct BendValues {
    pub(crate) radius: f64,
    pub(crate) k_factor: f64,
}

impl BendValues {
    /// The flat length of a bend sweeping `angle`: `|angle|·(R + K·T)`.
    pub(crate) fn allowance(&self, angle: f64, thickness: f64) -> f64 {
        angle.abs() * (self.radius + self.k_factor * thickness)
    }
}

/// A straight outline edge of a panel, in flat space.
#[derive(Clone, Copy, Debug)]
pub(crate) struct PanelEdge {
    pub(crate) piece: usize,
    loop_index: usize,
    seg_index: usize,
    /// The start of the outline segment the edge lies on.
    a: P2,
    /// The outline segment's length.
    seg_length: f64,
    /// The edge's stretch along the segment, as distances from `a`.
    pub(crate) s0: f64,
    pub(crate) s1: f64,
    /// Unit direction of the outline segment (the panel's outline runs counter-clockwise).
    pub(crate) along: P2,
    /// Unit direction out of the panel, across the edge.
    pub(crate) outward: P2,
    /// The side the edge lies on: 0 (reference side) or the thickness (opposite side).
    pub(crate) w: f64,
}

impl PanelEdge {
    /// The flat point at distance `s` along the segment, `inward` back into the panel.
    pub(crate) fn point(&self, s: f64, inward: f64) -> P2 {
        self.a
            .add(self.along.scale(s))
            .sub(self.outward.scale(inward))
    }

    /// The length of the selected edge.
    pub(crate) fn length(&self) -> f64 {
        self.s1 - self.s0
    }

    /// The sign of a bend toward the side the edge lies on: −1 on the reference side,
    /// +1 on the opposite side (a positive zone angle folds toward `+w`).
    pub(crate) fn side_sign(&self) -> f64 {
        if self.w > 0.0 { 1.0 } else { -1.0 }
    }
}

/// Resolves `edge` to a straight outline edge of a flat face of `body`.
pub(crate) fn panel_edge(body: &SheetBody, edge: EdgeRef) -> Result<PanelEdge, SheetMetalError> {
    let info = body
        .edge_info(edge)
        .ok_or(SheetMetalError::Compute(EDGE_NOT_IN_BODY_MSG))?;
    let flat = match info.kind {
        EdgeKind::ReferenceOutline | EdgeKind::OppositeOutline => info.flat,
        EdgeKind::Thickness | EdgeKind::Tangent => None,
    }
    .ok_or(SheetMetalError::Compute(EDGE_NOT_OUTLINE_MSG))?;
    let Seg::Line { a, b } = flat.seg else {
        return Err(SheetMetalError::Compute(EDGE_NOT_OUTLINE_MSG));
    };
    locate_edge(body, flat.piece, a, b, flat.w)
}

/// Finds the outline segment of panel `piece` that runs along the stretch `ea → eb` (in
/// that direction) and returns the part of the stretch it still covers.
pub(crate) fn locate_edge(
    body: &SheetBody,
    piece: usize,
    ea: P2,
    eb: P2,
    w: f64,
) -> Result<PanelEdge, SheetMetalError> {
    let Some(Piece::Panel(panel)) = body.pieces.get(piece) else {
        return Err(SheetMetalError::Compute(EDGE_NOT_OUTLINE_MSG));
    };
    for (loop_index, segs) in panel.loops.iter().enumerate() {
        for (seg_index, seg) in segs.iter().enumerate() {
            let Seg::Line { a, b } = *seg else { continue };
            let seg_length = b.sub(a).len();
            if seg_length <= EPS {
                continue;
            }
            let along = b.sub(a).scale(1.0 / seg_length);
            if collinear_overlap(a, b, ea, eb) <= EPS * 10.0 || eb.sub(ea).dot(along) <= 0.0 {
                continue;
            }
            return Ok(PanelEdge {
                piece,
                loop_index,
                seg_index,
                a,
                seg_length,
                s0: ea.sub(a).dot(along).max(0.0),
                s1: eb.sub(a).dot(along).min(seg_length),
                along,
                outward: along.right(),
                w,
            });
        }
    }
    Err(SheetMetalError::Compute(EDGE_NOT_OUTLINE_MSG))
}

/// The intersection of the line through `p` along `d` with the line through `q` along `e`,
/// as the parameter along the first line.
fn line_meet(p: P2, d: P2, q: P2, e: P2) -> Option<f64> {
    let den = d.cross(e);
    (den.abs() > 1e-12).then(|| q.sub(p).cross(e) / den)
}

/// Cuts the panel of `edge` back by `depth` over the stretch `[s0, s1]` of its outline
/// segment and returns the ends of the new outline line there (at `s0` and `s1`). At a
/// stretch end that is a segment end, the neighbouring outline segment is shortened (or
/// lengthened) to meet the cut-back line; at an interior end, the outline steps in.
pub(crate) fn cut_back(
    body: &mut SheetBody,
    edge: &PanelEdge,
    s0: f64,
    s1: f64,
    depth: f64,
) -> Result<(P2, P2), SheetMetalError> {
    let tol = EPS * 10.0;
    if s1 - s0 <= tol {
        return Err(SheetMetalError::Compute(NO_ROOM_MSG));
    }
    let Piece::Panel(panel) = &mut body.pieces[edge.piece] else {
        return Err(SheetMetalError::Compute(EDGE_NOT_OUTLINE_MSG));
    };
    let segs = &mut panel.loops[edge.loop_index];
    let n = segs.len();
    let k = edge.seg_index;
    let a = edge.a;
    let b = edge.point(edge.seg_length, 0.0);
    let p0 = edge.point(s0, depth);
    let p1 = edge.point(s1, depth);
    let at_start = s0 <= tol;
    let at_end = s1 >= edge.seg_length - tol;
    let mut start_point = p0;
    let mut end_point = p1;
    if depth.abs() > tol {
        if at_start {
            let prev = (k + n - 1) % n;
            let Seg::Line { a: pa, b: pb } = segs[prev] else {
                return Err(SheetMetalError::Compute(NEIGHBOUR_MSG));
            };
            let pd = pb.sub(pa);
            let t =
                line_meet(pa, pd, p0, edge.along).ok_or(SheetMetalError::Compute(NEIGHBOUR_MSG))?;
            if t <= tol / pd.len() {
                return Err(SheetMetalError::Compute(NO_ROOM_MSG));
            }
            start_point = pa.add(pd.scale(t));
            segs[prev] = Seg::Line {
                a: pa,
                b: start_point,
            };
        }
        if at_end {
            let next = (k + 1) % n;
            let Seg::Line { a: na, b: nb } = segs[next] else {
                return Err(SheetMetalError::Compute(NEIGHBOUR_MSG));
            };
            let nd = na.sub(nb);
            let t =
                line_meet(nb, nd, p1, edge.along).ok_or(SheetMetalError::Compute(NEIGHBOUR_MSG))?;
            if t <= tol / nd.len() {
                return Err(SheetMetalError::Compute(NO_ROOM_MSG));
            }
            end_point = nb.add(nd.scale(t));
            segs[next] = Seg::Line {
                a: end_point,
                b: nb,
            };
        }
    }
    let mut replacement = Vec::new();
    let mut push = |from: P2, to: P2| {
        if to.sub(from).len() > tol {
            replacement.push(Seg::Line { a: from, b: to });
        }
    };
    let s0_point = edge.point(s0, 0.0);
    let s1_point = edge.point(s1, 0.0);
    if !at_start {
        push(a, s0_point);
        push(s0_point, start_point);
    }
    push(start_point, end_point);
    if !at_end {
        push(end_point, s1_point);
        push(s1_point, b);
    }
    segs.splice(k..=k, replacement);
    if loop_area(segs) <= 0.0 && edge.loop_index == 0 {
        return Err(SheetMetalError::Compute(NO_ROOM_MSG));
    }
    body.invalidate();
    Ok((start_point, end_point))
}

/// A bend whose flat width is below this (cm) is too small to build: the sheet runs on
/// flat instead.
const MIN_BEND_WIDTH: f64 = 1e-6;

/// Whether a bend sweeping `angle` is too small to build.
pub(crate) fn is_negligible_bend(angle: f64, bend: BendValues, thickness: f64) -> bool {
    bend.allowance(angle, thickness) <= MIN_BEND_WIDTH
}

/// Adds the zones of one bend whose start line runs from `start` along `along` for
/// `length`, growing across `across`. A bend sweeping more than a quarter turn is built
/// from equal parts of at most a quarter turn each (they share one bend identity and one
/// pair of walls). Returns the zones and the start of the line where the bend ends.
pub(crate) fn add_bend(
    body: &mut SheetBody,
    start: P2,
    along: P2,
    across: P2,
    length: f64,
    angle: f64,
    bend: BendValues,
) -> (Vec<usize>, P2) {
    let t = body.thickness;
    let parts = (angle.abs() / std::f64::consts::FRAC_PI_2).ceil().max(1.0) as usize;
    let width = bend.allowance(angle, t) / parts as f64;
    let id = body.new_bend_id();
    let mut at = start;
    let mut zones = Vec::with_capacity(parts);
    for _ in 0..parts {
        zones.push(body.add_piece(Piece::Zone(Zone {
            start: at,
            along,
            across,
            length,
            width,
            angle: angle / parts as f64,
            radius: bend.radius,
            k_factor: bend.k_factor,
            flattened: false,
            bend: id,
        })));
        at = at.add(across.scale(width));
    }
    (zones, at)
}

/// One step of a strip grown from a start line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Step {
    /// A bend sweeping the signed `angle` (positive toward `+w`) with inner `radius`.
    Bend { angle: f64, radius: f64 },
    /// A flat stretch of the given length.
    Straight(f64),
}

/// Grows a strip from the start line `p0 → p1`, across `outward`, through `steps`. Returns
/// the new pieces' indices.
pub(crate) fn grow(
    body: &mut SheetBody,
    p0: P2,
    p1: P2,
    outward: P2,
    steps: &[Step],
    k_factor: f64,
) -> Result<Vec<usize>, SheetMetalError> {
    let along = p1.sub(p0);
    let length = along.len();
    if length <= EPS * 10.0 {
        return Err(SheetMetalError::Compute(NO_ROOM_MSG));
    }
    let along = along.scale(1.0 / length);
    let mut start = p0;
    let mut added = Vec::new();
    let t = body.thickness;
    for step in steps {
        match *step {
            Step::Bend { angle, radius } => {
                let bend = BendValues { radius, k_factor };
                if is_negligible_bend(angle, bend, t) {
                    continue;
                }
                let (pieces, next) = add_bend(body, start, along, outward, length, angle, bend);
                added.extend(pieces);
                start = next;
            }
            Step::Straight(run) => {
                if run <= EPS * 10.0 {
                    continue;
                }
                let end = start.add(along.scale(length));
                let far = outward.scale(run);
                added.push(body.add_piece(Piece::Panel(Panel::new(polygon(&[
                    start,
                    end,
                    end.add(far),
                    start.add(far),
                ])))));
                start = start.add(far);
            }
        }
    }
    Ok(added)
}

// ---------------------------------------------------------------------------
// Edge flanges
// ---------------------------------------------------------------------------

/// The flange's straight part would have no length.
const FLANGE_TOO_SHORT_MSG: &str = "the flange is too short for its bend";
/// The width of a partial flange does not fit on its edge.
const WIDTH_OUTSIDE_EDGE_MSG: &str = "the flange width does not fit on the edge";
/// The flange edges lie on more than one body.
const EDGES_ON_SEVERAL_BODIES_MSG: &str = "the flange edges must all lie on one sheet-metal body";

/// Where along its edge a flange runs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum WidthSpan {
    /// The whole edge.
    Full,
    /// `width` to each side of the edge midpoint.
    Symmetric(f64),
    /// `first` before and `second` after the edge midpoint (along the edge).
    TwoSided(f64, f64),
    /// In from the edge start by `first` and in from its end by `second`.
    TwoOffsets(f64, f64),
}

impl WidthSpan {
    /// The stretch `[s0, s1]` of an edge of length `length` the flange covers, measured
    /// from the edge start.
    fn stretch(self, length: f64) -> Result<(f64, f64), SheetMetalError> {
        let mid = length / 2.0;
        let (s0, s1) = match self {
            Self::Full => (0.0, length),
            Self::Symmetric(width) => (mid - width, mid + width),
            Self::TwoSided(first, second) => (mid - first, mid + second),
            Self::TwoOffsets(first, second) => (first, length - second),
        };
        let tol = EPS * 10.0;
        if s0 < -tol || s1 > length + tol || s1 - s0 <= tol {
            return Err(SheetMetalError::Compute(WIDTH_OUTSIDE_EDGE_MSG));
        }
        Ok((s0.max(0.0), s1.min(length)))
    }
}

/// The values of one edge flange compute.
#[derive(Clone, Copy, Debug)]
pub(crate) struct EdgeFlangeGeometry {
    /// The flange angle (radians); negative folds the other way.
    pub(crate) angle: f64,
    /// The flange height, measured from the height datum.
    pub(crate) distance: f64,
    pub(crate) position: BendPositionTypes,
    pub(crate) datum: FlangeHeightDatumTypes,
    pub(crate) flipped: bool,
    pub(crate) bend: BendValues,
}

/// `tan(θ/2)` for the setback of a bend sweeping `θ` up to a right angle; past a right
/// angle the virtual sharp runs away, so the setback is taken at the tangent instead (1).
fn sharp_factor(sweep: f64) -> f64 {
    if sweep <= std::f64::consts::FRAC_PI_2 {
        (sweep / 2.0).tan()
    } else {
        1.0
    }
}

impl EdgeFlangeGeometry {
    /// How far the base is cut back from the edge before the bend starts.
    pub(crate) fn setback(&self, thickness: f64) -> f64 {
        let sweep = self.angle.abs();
        let (r, t) = (self.bend.radius, thickness);
        match self.position {
            BendPositionTypes::StartEdge => 0.0,
            BendPositionTypes::Legacy | BendPositionTypes::Inside => (r + t) * sharp_factor(sweep),
            BendPositionTypes::Outside => r * sharp_factor(sweep),
            BendPositionTypes::TangentToSide => {
                if sweep >= std::f64::consts::FRAC_PI_2 {
                    r + t
                } else {
                    (r + t) * sweep.sin()
                }
            }
        }
    }

    /// The distance that leaves a straight part of `straight` beyond the bend.
    pub(crate) fn distance_for_straight(&self, straight: f64, thickness: f64) -> f64 {
        let mut probe = *self;
        probe.distance = 0.0;
        straight - probe.straight(thickness)
    }

    /// The length of the flat part beyond the bend.
    pub(crate) fn straight(&self, thickness: f64) -> f64 {
        let sweep = self.angle.abs();
        let (r, t) = (self.bend.radius, thickness);
        match self.datum {
            FlangeHeightDatumTypes::OuterFaces => self.distance - (r + t) * sharp_factor(sweep),
            FlangeHeightDatumTypes::InnerFaces => self.distance - r * sharp_factor(sweep),
            FlangeHeightDatumTypes::TangentToBend => self.distance,
        }
    }
}

/// Adds an edge flange on every `(edge, span)` of `body` and returns, per edge, the centre
/// of the flange's far end in model space (the middle of its end, half-way through the
/// thickness). A span is measured along the edge's own direction (from its start vertex).
pub(crate) fn edge_flange(
    body: &mut SheetBody,
    edges: &[(EdgeRef, WidthSpan)],
    geometry: &EdgeFlangeGeometry,
) -> Result<Vec<[f64; 3]>, SheetMetalError> {
    let t = body.thickness;
    body.build().map_err(|e| SheetMetalError::Compute(e.0))?;
    // Resolve every edge on the body as it was before any flange of this feature.
    let mut resolved = Vec::with_capacity(edges.len());
    for &(edge, span) in edges {
        if edge.body != body.key() {
            return Err(SheetMetalError::Compute(EDGES_ON_SEVERAL_BODIES_MSG));
        }
        let located = panel_edge(body, edge)?;
        let length = located.length();
        let (mut s0, mut s1) = span.stretch(length)?;
        // The flat outline may run against the edge's own direction.
        let (edge_start, _) = body
            .edge_ends(edge)
            .ok_or(SheetMetalError::Compute(EDGE_NOT_IN_BODY_MSG))?;
        let flat_start = body.model_point(located.piece, located.point(located.s0, 0.0), located.w);
        let reversed = (flat_start[0] - edge_start.x).abs()
            + (flat_start[1] - edge_start.y).abs()
            + (flat_start[2] - edge_start.z).abs()
            > 1e-7;
        if reversed {
            (s0, s1) = (length - s1, length - s0);
        }
        let start = located.point(located.s0, 0.0);
        let end = located.point(located.s1, 0.0);
        resolved.push((located.piece, start, end, located.w, s0, s1));
    }
    let straight = geometry.straight(t);
    let setback = geometry.setback(t);
    let flat = is_negligible_bend(geometry.angle, geometry.bend, t);
    if !flat && straight <= EPS * 10.0 {
        return Err(SheetMetalError::Compute(FLANGE_TOO_SHORT_MSG));
    }
    let mut tips = Vec::with_capacity(resolved.len());
    for (piece, start, end, w, s0, s1) in resolved {
        let located = locate_edge(body, piece, start, end, w)?;
        let base = located.s0;
        let length = located.length();
        let depth = if flat { 0.0 } else { setback };
        let cut0 = base + s0.max(0.0);
        let cut1 = base + s1.min(length);
        let (mut p0, mut p1) = cut_back(body, &located, cut0, cut1, depth)?;
        // A flange wider than its edge overhangs the edge ends.
        if s0 < 0.0 {
            p0 = located.point(base + s0, depth);
        }
        if s1 > length {
            p1 = located.point(base + s1, depth);
        }
        let steps = if flat {
            vec![Step::Straight(geometry.distance)]
        } else {
            let mut sign = located.side_sign();
            if geometry.flipped {
                sign = -sign;
            }
            vec![
                Step::Bend {
                    angle: sign * geometry.angle,
                    radius: geometry.bend.radius,
                },
                Step::Straight(straight),
            ]
        };
        let added = grow(
            body,
            p0,
            p1,
            located.outward,
            &steps,
            geometry.bend.k_factor,
        )?;
        let last = *added.last().expect("a flange adds pieces");
        let Piece::Panel(panel) = &body.pieces[last] else {
            unreachable!("a flange ends in a flat stretch")
        };
        // The far side of the last stretch is its outline's third corner onward; take the
        // midpoint of the start line moved across the whole stretch.
        let far = panel.loops[0]
            .iter()
            .map(Seg::start)
            .fold(P2::new(0.0, 0.0), |acc, p| acc.add(p))
            .scale(1.0 / panel.loops[0].len() as f64);
        let run = steps
            .iter()
            .rev()
            .find_map(|step| match step {
                Step::Straight(run) => Some(*run),
                Step::Bend { .. } => None,
            })
            .unwrap_or(0.0);
        let tip = far.add(located.outward.scale(run / 2.0));
        tips.push((last, tip));
    }
    body.build().map_err(|e| SheetMetalError::Compute(e.0))?;
    Ok(tips
        .into_iter()
        .map(|(piece, tip)| body.model_point(piece, tip, t / 2.0))
        .collect())
}

// ---------------------------------------------------------------------------
// Hems
// ---------------------------------------------------------------------------

/// The values of one hem compute.
#[derive(Clone, Copy, Debug)]
pub(crate) struct HemGeometry {
    pub(crate) kind: HemFeatureDefinitionTypes,
    pub(crate) length: f64,
    pub(crate) gap: f64,
    pub(crate) radius: f64,
    pub(crate) angle: f64,
    pub(crate) setback: f64,
    pub(crate) flipped: bool,
    pub(crate) position: BendPositionTypes,
    pub(crate) k_factor: f64,
}

/// The cut-back of the base and the strip a hem grows, with `sign` the fold direction.
///
/// Each hem is drawn in the plane across its edge, starting on the edge along the face
/// that holds it: that face is the inside of the curl (the gap side) and the thickness
/// lies on the other side of the drawn path. `length` runs from the outermost face of the
/// first fold back to the end of the hem. With TangentToSide the whole hem moves in so the
/// fold's outer face lies on the original side face, and the base is cut back by as much.
fn hem_shape(
    hem: &HemGeometry,
    thickness: f64,
    sign: f64,
) -> Result<(f64, Vec<Step>), SheetMetalError> {
    use std::f64::consts::{FRAC_PI_2, PI};
    let t = thickness;
    let tangent = hem.position == BendPositionTypes::TangentToSide;
    let r = hem.radius;
    let fail = |id: &'static str| SheetMetalError::Compute(id);
    let leg = |length: f64, id: &'static str| {
        if length > EPS * 10.0 {
            Ok(Step::Straight(length))
        } else {
            Err(fail(id))
        }
    };
    match hem.kind {
        HemFeatureDefinitionTypes::Flat | HemFeatureDefinitionTypes::Open => {
            // A half turn of inner radius gap/2, then the return leg.
            let id = if hem.kind == HemFeatureDefinitionTypes::Flat {
                failure::HEM_FLAT_VALUES_REJECTED
            } else {
                failure::HEM_OPEN_VALUES_REJECTED
            };
            let inner = hem.gap / 2.0;
            if inner <= 0.0 {
                return Err(fail(id));
            }
            Ok((
                if tangent { inner + t } else { 0.0 },
                vec![
                    Step::Bend {
                        angle: sign * PI,
                        radius: inner,
                    },
                    leg(hem.length - (t + inner), id)?,
                ],
            ))
        }
        HemFeatureDefinitionTypes::Rolled => Ok((
            // One arc of inner radius `radius` sweeping `angle`.
            if tangent { r + t } else { 0.0 },
            vec![Step::Bend {
                angle: sign * hem.angle,
                radius: r,
            }],
        )),
        HemFeatureDefinitionTypes::Rope => {
            // A curl of inner radius R past the half turn by φ, a reverse bend of φ
            // (inner radius R) that levels the leg at height `gap` over the face, then
            // the leg back to `length` from the curl's outer face.
            let id = failure::HEM_ROPE_VALUES_REJECTED;
            let cos_phi = (t + hem.gap) / (t + 2.0 * r);
            if !(0.0..=1.0).contains(&cos_phi) {
                return Err(fail(id));
            }
            let phi = cos_phi.acos();
            let run = hem.length - r - t - (2.0 * r + t) * phi.sin();
            let mut steps = vec![Step::Bend {
                angle: sign * (PI + phi),
                radius: r,
            }];
            if phi > 0.0 {
                steps.push(Step::Bend {
                    angle: -sign * phi,
                    radius: r,
                });
            }
            steps.push(leg(run, id)?);
            Ok((if tangent { r + t } else { 0.0 }, steps))
        }
        HemFeatureDefinitionTypes::Teardrop => {
            // A curl of inner radius R past the half turn by α, then a straight leg
            // tangent to it whose tip stops `gap` over the face; α makes the hem
            // `length` long to the far corner of the tip.
            let id = failure::HEM_TEARDROP_VALUES_REJECTED;
            let alpha = teardrop_angle(r, hem.gap, hem.length, t).ok_or(fail(id))?;
            let run = r / (alpha / 2.0).tan() - hem.gap / alpha.sin();
            let run = if run < EPS { t / 2.0 } else { run };
            Ok((
                if tangent { r + t } else { 0.0 },
                vec![
                    Step::Bend {
                        angle: sign * (PI + alpha),
                        radius: r,
                    },
                    Step::Straight(run),
                ],
            ))
        }
        HemFeatureDefinitionTypes::Double => {
            // Two folds of inner radius gap/2. The first is two quarter turns with a
            // straight of gap + T between them; the return runs to `length` from the
            // first fold's outer face, then a half turn brings the last leg back under it
            // to `setback` short of the first fold's inner face.
            let id = failure::HEM_DOUBLE_VALUES_REJECTED;
            let g = hem.gap;
            let inner = g / 2.0;
            if inner <= 0.0 {
                return Err(fail(id));
            }
            let setback = if hem.setback < EPS {
                inner
            } else {
                hem.setback
            };
            let back = hem.length - g - 2.0 * t;
            Ok((
                if tangent { inner + t } else { 0.0 },
                vec![
                    Step::Bend {
                        angle: sign * FRAC_PI_2,
                        radius: inner,
                    },
                    Step::Straight(g + t),
                    Step::Bend {
                        angle: sign * FRAC_PI_2,
                        radius: inner,
                    },
                    leg(back, id)?,
                    Step::Bend {
                        angle: sign * PI,
                        radius: inner,
                    },
                    leg(back + inner - setback, id)?,
                ],
            ))
        }
        HemFeatureDefinitionTypes::Undefined => {
            Err(SheetMetalError::Compute(failure::FLANGE_PROFILE_REJECTED))
        }
    }
}

/// The angle α in (0, π/2] past the half turn at which a teardrop of curl radius `r`,
/// tip gap `gap` and sheet thickness `t` is `length` long:
/// `length = (r + t) + r / sin α + (r − gap)·cot α + t·sin α`. The root on the branch
/// that starts at α → 0 is taken; a hem whose length is within tolerance of the full
/// three-quarter curl uses α = π/2.
fn teardrop_angle(r: f64, gap: f64, length: f64, t: f64) -> Option<f64> {
    use std::f64::consts::FRAC_PI_2;
    let f = |a: f64| (r + t) + r / a.sin() + (r - gap) / a.tan() + t * a.sin() - length;
    if gap <= r && (length - 2.0 * (r + t)).abs() <= 1e-6 {
        return Some(FRAC_PI_2);
    }
    // Walk up from a tiny angle to the first sign change, then bisect.
    let steps = 2000;
    let mut lo = 1e-9;
    let mut f_lo = f(lo);
    for k in 1..=steps {
        let hi = FRAC_PI_2 * f64::from(k) / f64::from(steps);
        let f_hi = f(hi);
        if f_lo == 0.0 {
            return Some(lo);
        }
        if f_lo.signum() != f_hi.signum() {
            let (mut a, mut b) = (lo, hi);
            for _ in 0..200 {
                let m = 0.5 * (a + b);
                if f(m).signum() == f(a).signum() {
                    a = m;
                } else {
                    b = m;
                }
            }
            return Some(0.5 * (a + b));
        }
        lo = hi;
        f_lo = f_hi;
    }
    (f_lo.abs() <= 1e-9).then_some(FRAC_PI_2)
}

/// Adds a hem on the outline edge `edge` of `body`: it folds toward the side of the sheet
/// the edge lies on (the other side when flipped).
pub(crate) fn hem(
    body: &mut SheetBody,
    edge: EdgeRef,
    hem: &HemGeometry,
) -> Result<(), SheetMetalError> {
    let t = body.thickness;
    body.build().map_err(|e| SheetMetalError::Compute(e.0))?;
    let located = panel_edge(body, edge)?;
    let mut sign = located.side_sign();
    if hem.flipped {
        sign = -sign;
    }
    let (setback, steps) = hem_shape(hem, t, sign)?;
    let (p0, p1) = cut_back(body, &located, located.s0, located.s1, setback)?;
    grow(body, p0, p1, located.outward, &steps, hem.k_factor)?;
    Ok(())
}

// ---------------------------------------------------------------------------
// Splitting a panel along a line, and the fold
// ---------------------------------------------------------------------------

/// A line that does not cross the face it should split.
const LINE_MISSES_FACE_MSG: &str = "the bend line does not cross the face";

/// Splits the panel outline `segs` (straight segments only, counter-clockwise) along the
/// line through `p` with unit direction `d`: returns the part on the left of the line and
/// the part on its right. The line must cross the outline exactly twice.
fn split_outline(segs: &[Seg], p: P2, d: P2) -> Result<(Vec<Seg>, Vec<Seg>), SheetMetalError> {
    let tol = EPS * 10.0;
    let mut points = Vec::with_capacity(segs.len());
    for seg in segs {
        let Seg::Line { a, .. } = *seg else {
            return Err(SheetMetalError::Compute(failure::FOLD_LINE_UNUSABLE));
        };
        points.push(a);
    }
    let side = |q: P2| {
        let v = d.cross(q.sub(p));
        if v.abs() <= tol { 0.0 } else { v }
    };
    // Walk the outline, inserting the crossing points; mark which inserted points lie on
    // the line.
    let n = points.len();
    let mut walk: Vec<(P2, f64)> = Vec::with_capacity(n + 2);
    for i in 0..n {
        let a = points[i];
        let b = points[(i + 1) % n];
        let (sa, sb) = (side(a), side(b));
        walk.push((a, sa));
        if sa * sb < 0.0 {
            let t = sa / (sa - sb);
            walk.push((a.add(b.sub(a).scale(t)), 0.0));
        }
    }
    let on_line: Vec<usize> = (0..walk.len()).filter(|&i| walk[i].1 == 0.0).collect();
    // The crossings: points on the line where the outline passes from one side to the
    // other (a vertex merely touching the line is not a crossing).
    let crossings: Vec<usize> = on_line
        .into_iter()
        .filter(|&i| {
            let m = walk.len();
            let before = (1..m)
                .map(|k| walk[(i + m - k) % m].1)
                .find(|v| *v != 0.0)
                .unwrap_or(0.0);
            let after = (1..m)
                .map(|k| walk[(i + k) % m].1)
                .find(|v| *v != 0.0)
                .unwrap_or(0.0);
            before * after < 0.0
        })
        .collect();
    if crossings.len() != 2 {
        return Err(SheetMetalError::Compute(if crossings.is_empty() {
            LINE_MISSES_FACE_MSG
        } else {
            failure::FOLD_SPLIT_BODY
        }));
    }
    let m = walk.len();
    let take = |from: usize, to: usize| -> Vec<P2> {
        let mut out = vec![walk[from].0];
        let mut k = from;
        while k != to {
            k = (k + 1) % m;
            if walk[k].1 != 0.0 || k == to {
                out.push(walk[k].0);
            }
        }
        out
    };
    let first = take(crossings[0], crossings[1]);
    let second = take(crossings[1], crossings[0]);
    // The part whose interior is on the left of the line.
    let first_left = first
        .iter()
        .map(|&q| side(q))
        .find(|v| *v != 0.0)
        .is_some_and(|v| v > 0.0);
    let (left, right) = if first_left {
        (first, second)
    } else {
        (second, first)
    };
    Ok((polygon(&left), polygon(&right)))
}

/// Whether `segs` is a rectangle with two sides along `d`, returning its corner at the
/// lowest position along `d` on the side nearest `p`... as (start, length): the side on
/// the line through `p` runs from `start` along `d` for `length`.
fn strip_rectangle(segs: &[Seg], p: P2, d: P2) -> Option<(P2, f64)> {
    if segs.len() != 4 {
        return None;
    }
    let tol = EPS * 100.0;
    let pts: Vec<P2> = segs.iter().map(Seg::start).collect();
    // Two sides parallel to d and two perpendicular.
    for i in 0..4 {
        let e = pts[(i + 1) % 4].sub(pts[i]);
        let along = e.dot(d).abs();
        let across = e.cross(d).abs();
        if along > tol && across > tol {
            return None;
        }
    }
    let on: Vec<P2> = pts
        .iter()
        .copied()
        .filter(|q| d.cross(q.sub(p)).abs() <= tol)
        .collect();
    if on.len() != 2 {
        return None;
    }
    let (a, b) = (on[0], on[1]);
    let (start, end) = if b.sub(a).dot(d) >= 0.0 {
        (a, b)
    } else {
        (b, a)
    };
    Some((start, end.sub(start).len()))
}

/// Where a fold's bend zone lies relative to its line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FoldLinePosition {
    /// The zone starts at the line, on the moving side.
    Start,
    /// The zone is centred on the line.
    Center,
    /// The zone ends at the line, on the stationary side.
    End,
}

/// Folds the flat panel `piece` along the line through flat point `p` with unit direction
/// `d`: the part on the `stationary_left` side stays where it is, the other part turns by
/// the signed `angle` (positive toward `+w`) about a bend of inner radius `radius`.
pub(crate) fn fold_panel(
    body: &mut SheetBody,
    piece: usize,
    p: P2,
    d: P2,
    stationary_left: bool,
    position: FoldLinePosition,
    angle: f64,
    bend: BendValues,
) -> Result<(), SheetMetalError> {
    let t = body.thickness;
    body.reroot(piece)
        .map_err(|e| SheetMetalError::Compute(e.0))?;
    let Piece::Panel(panel) = body.pieces[piece].clone() else {
        return Err(SheetMetalError::Compute(failure::FOLD_LINE_UNUSABLE));
    };
    // Holes must stay clear of the bend.
    let width = bend.allowance(angle, t);
    // The unit normal toward the moving side.
    let moving = if stationary_left { d.right() } else { d.left() };
    let (c_s, c_m) = match position {
        FoldLinePosition::Start => (0.0, width),
        FoldLinePosition::Center => (-width / 2.0, width / 2.0),
        FoldLinePosition::End => (-width, 0.0),
    };
    let ps = p.add(moving.scale(c_s));
    let pm = p.add(moving.scale(c_m));
    let outer = &panel.loops[0];
    let (left, right) = split_outline(outer, ps, d)?;
    let (stationary, rest) = if stationary_left {
        (left, right)
    } else {
        (right, left)
    };
    let (strip, moving_part) = {
        let (l2, r2) = split_outline(&rest, pm, d)?;
        if stationary_left { (l2, r2) } else { (r2, l2) }
    };
    let (start, length) = strip_rectangle(&strip, ps, d)
        .ok_or(SheetMetalError::Compute(failure::FOLD_LINE_UNUSABLE))?;
    // Holes go with the side they lie on; one that reaches into the bend fails.
    let mut stationary_panel = Panel::new(stationary);
    let mut moving_panel = Panel::new(moving_part);
    for hole in panel.loops.iter().skip(1) {
        let offsets: Vec<f64> = hole
            .iter()
            .flat_map(|seg| [seg.start(), seg.at(0.5)])
            .map(|q| q.sub(p).dot(moving))
            .collect();
        let lo = offsets.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = offsets.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if hi <= c_s {
            stationary_panel.loops.push(hole.clone());
        } else if lo >= c_m {
            moving_panel.loops.push(hole.clone());
        } else {
            return Err(SheetMetalError::Compute(failure::FOLD_LINE_UNUSABLE));
        }
    }
    body.pieces[piece] = Piece::Panel(stationary_panel);
    add_bend(body, start, d, moving, length, angle, bend);
    body.add_piece(Piece::Panel(moving_panel));
    body.invalidate();
    Ok(())
}

/// One bend line of a fold, in model space.
#[derive(Clone, Copy, Debug)]
pub(crate) struct FoldLine {
    pub(crate) start: Point3,
    pub(crate) end: Point3,
    /// The signed bend angle: positive bends toward the stationary face's outward normal.
    pub(crate) angle: f64,
    pub(crate) position: FoldLinePosition,
}

/// A line that misses the stationary face, or a face the fold cannot use.
const FOLD_LINE_OFF_FACE: &str = failure::FOLD_NO_FEATURE_DATA;

/// The point that decides which side of each line stays put: the centre of the
/// stationary panel's bounding box, moved onto the panel when it falls outside.
fn reference_point(panel: &Panel) -> P2 {
    let points: Vec<P2> = panel.loops[0]
        .iter()
        .flat_map(|seg| (0..=8).map(move |k| seg.at(f64::from(k) / 8.0)))
        .collect();
    let (mut lo, mut hi) = (points[0], points[0]);
    for q in &points {
        lo = P2::new(lo.x.min(q.x), lo.y.min(q.y));
        hi = P2::new(hi.x.max(q.x), hi.y.max(q.y));
    }
    let centre = lo.add(hi).scale(0.5);
    if panel.contains(centre) {
        return centre;
    }
    // The nearest point of the outline.
    panel.loops[0]
        .iter()
        .map(|seg| seg.nearest(centre))
        .fold(None::<P2>, |best, q| match best {
            Some(b) if b.sub(centre).len() <= q.sub(centre).len() => Some(b),
            _ => Some(q),
        })
        .unwrap_or(centre)
}

/// Folds `body` along `lines` (§12): the stationary face `face` stays where it is; for
/// each line, the side away from the face's reference point turns about a bend of the
/// rule's radius and K factor, whose zone sits on the line as `position` says.
pub(crate) fn fold(
    body: &mut SheetBody,
    face: FaceRef,
    lines: &[FoldLine],
    bend: BendValues,
) -> Result<(), SheetMetalError> {
    body.build().map_err(|e| SheetMetalError::Compute(e.0))?;
    let (root, w) = flat_face_piece(body, face)
        .map_err(|_| SheetMetalError::Compute(failure::FOLD_STATIONARY_FACE_UNUSABLE))?;
    let Piece::Panel(panel) = &body.pieces[root] else {
        return Err(SheetMetalError::Compute(
            failure::FOLD_STATIONARY_FACE_UNUSABLE,
        ));
    };
    let reference = reference_point(panel);
    body.reroot(root)
        .map_err(|e| SheetMetalError::Compute(e.0))?;
    let to_flat = body.frame.inverse();
    // The outward normal of the face along the flat w axis: +1 on the opposite side.
    let n_w = if w > 0.0 { 1.0 } else { -1.0 };
    // The panels the lines may split: the stationary panel and the parts the fold cuts
    // from it.
    let mut candidates = vec![root];
    for line in lines {
        let a = to_flat.apply([line.start.x, line.start.y, line.start.z]);
        let b = to_flat.apply([line.end.x, line.end.y, line.end.z]);
        let (p, q) = (P2::new(a[0], a[1]), P2::new(b[0], b[1]));
        if (a[2] - w).abs() > 1e-6 || (b[2] - w).abs() > 1e-6 || q.sub(p).len() <= EPS {
            return Err(SheetMetalError::Compute(FOLD_LINE_OFF_FACE));
        }
        let d = q.sub(p).unit();
        // The side the line moves toward: n × d, turned to point away from the
        // reference point.
        let mut moving = if n_w > 0.0 { d.left() } else { d.right() };
        let along = reference.sub(p).dot(d).clamp(0.0, q.sub(p).len());
        let nearest = p.add(d.scale(along));
        if nearest.sub(reference).dot(moving) < 0.0 {
            moving = moving.scale(-1.0);
        }
        let stationary_left = moving.dot(d.right()) > 0.0;
        let piece = candidates
            .iter()
            .copied()
            .find(|&i| match &body.pieces[i] {
                Piece::Panel(panel) => line_crosses(&panel.loops[0], p, d),
                Piece::Zone(_) => false,
            })
            .ok_or(SheetMetalError::Compute(FOLD_LINE_OFF_FACE))?;
        let before = body.pieces.len();
        fold_panel(
            body,
            piece,
            p,
            d,
            stationary_left,
            line.position,
            n_w * line.angle,
            bend,
        )?;
        // The moving panel is the last piece added.
        if body.pieces.len() > before {
            candidates.push(body.pieces.len() - 1);
        }
    }
    body.reroot(root)
        .map_err(|e| SheetMetalError::Compute(e.0))?;
    body.invalidate();
    Ok(())
}

/// Whether the line through `p` along `d` passes through the inside of the outline.
fn line_crosses(segs: &[Seg], p: P2, d: P2) -> bool {
    let tol = EPS * 10.0;
    let mut pos = false;
    let mut neg = false;
    for seg in segs {
        for k in 0..=8 {
            let v = d.cross(seg.at(f64::from(k) / 8.0).sub(p));
            pos |= v > tol;
            neg |= v < -tol;
        }
    }
    pos && neg
}

// ---------------------------------------------------------------------------
// Join by bend
// ---------------------------------------------------------------------------

/// The two sheets are not the same thickness.
const JOIN_THICKNESS_MSG: &str = "the joined sheets must have the same thickness";
/// An edge runs too far across the bend axis (more than 60° from it).
const JOIN_EDGE_ACROSS_AXIS_MSG: &str = "a joined edge runs too far across the bend axis";
/// The sheets lie in parallel planes that are not the same plane.
const JOIN_PARALLEL_MSG: &str = "the joined sheets lie in parallel, separate planes";

fn v3a(q: [f64; 3]) -> Vector3 {
    Vector3::new(q[0], q[1], q[2])
}

fn p3a(q: [f64; 3]) -> Point3 {
    Point3::new(q[0], q[1], q[2])
}

/// A plane-preserving map of flat space: `q ↦ m·q + t`, with `flip` when it reverses the
/// sheet's sides (a reflection in the plane, paired with `w ↦ T − w`).
#[derive(Clone, Copy, Debug)]
struct FlatMap {
    m: [[f64; 2]; 2],
    t: P2,
    flip: bool,
}

impl FlatMap {
    fn point(&self, q: P2) -> P2 {
        self.vector(q).add(self.t)
    }
    fn vector(&self, q: P2) -> P2 {
        P2::new(
            self.m[0][0] * q.x + self.m[0][1] * q.y,
            self.m[1][0] * q.x + self.m[1][1] * q.y,
        )
    }
    fn seg(&self, seg: &Seg) -> Seg {
        match *seg {
            Seg::Line { a, b } => Seg::Line {
                a: self.point(a),
                b: self.point(b),
            },
            Seg::Arc { c, r, start, sweep } => {
                let d = self.vector(P2::polar(start));
                Seg::Arc {
                    c: self.point(c),
                    r,
                    start: d.y.atan2(d.x),
                    sweep: if self.flip { -sweep } else { sweep },
                }
            }
        }
    }
    fn piece(&self, piece: &Piece, bend_offset: u32) -> Piece {
        match piece {
            Piece::Panel(panel) => Piece::Panel(Panel {
                loops: panel
                    .loops
                    .iter()
                    .map(|segs| {
                        let mapped: Vec<Seg> = segs.iter().map(|s| self.seg(s)).collect();
                        if self.flip {
                            reverse_loop(&mapped)
                        } else {
                            mapped
                        }
                    })
                    .collect(),
            }),
            Piece::Zone(z) => Piece::Zone(Zone {
                start: self.point(z.start),
                along: self.vector(z.along),
                across: self.vector(z.across),
                angle: if self.flip { -z.angle } else { z.angle },
                bend: z.bend + bend_offset,
                ..*z
            }),
        }
    }
}

/// Moves the outline edge `edge` of its panel onto the line through `q` along `dir`: each
/// end slides along its neighbouring outline line to meet the new line (or straight
/// out across the edge when that neighbour is curved or parallel to the line). Returns
/// the new edge's ends. Fails when the move leaves no panel.
fn move_edge_to_line(
    body: &mut SheetBody,
    edge: &PanelEdge,
    q: P2,
    dir: P2,
) -> Result<(P2, P2), SheetMetalError> {
    let tol = EPS * 10.0;
    let eliminated = || SheetMetalError::Compute(failure::JOIN_BEND_CONSUMES_PLATE);
    let Piece::Panel(panel) = &mut body.pieces[edge.piece] else {
        return Err(SheetMetalError::Compute(EDGE_NOT_OUTLINE_MSG));
    };
    let segs = &mut panel.loops[edge.loop_index];
    let n = segs.len();
    let k = edge.seg_index;
    let a = edge.a;
    let b = edge.point(edge.seg_length, 0.0);
    // Where a point moved along `d` from `p` meets the line.
    let meet = |p: P2, d: P2| line_meet(p, d, q, dir).map(|t| p.add(d.scale(t)));
    let mut replacement = Vec::new();
    // The start end.
    let prev = (k + n - 1) % n;
    let new_a = match segs[prev] {
        Seg::Line { a: pa, b: pb } if pb.sub(pa).unit().cross(dir).abs() > 1e-9 => {
            let pd = pb.sub(pa);
            let t = line_meet(pa, pd, q, dir).ok_or_else(eliminated)?;
            if t <= tol / pd.len() {
                return Err(eliminated());
            }
            let p = pa.add(pd.scale(t));
            segs[prev] = Seg::Line { a: pa, b: p };
            p
        }
        _ => {
            let p = meet(a, edge.outward).ok_or_else(eliminated)?;
            if p.sub(a).dot(edge.outward) < -tol {
                return Err(eliminated());
            }
            if p.sub(a).len() > tol {
                replacement.push(Seg::Line { a, b: p });
            }
            p
        }
    };
    let next = (k + 1) % n;
    let mut tail = Vec::new();
    let new_b = match segs[next] {
        Seg::Line { a: na, b: nb } if nb.sub(na).unit().cross(dir).abs() > 1e-9 => {
            let nd = na.sub(nb);
            let t = line_meet(nb, nd, q, dir).ok_or_else(eliminated)?;
            if t <= tol / nd.len() {
                return Err(eliminated());
            }
            let p = nb.add(nd.scale(t));
            segs[next] = Seg::Line { a: p, b: nb };
            p
        }
        _ => {
            let p = meet(b, edge.outward).ok_or_else(eliminated)?;
            if p.sub(b).dot(edge.outward) < -tol {
                return Err(eliminated());
            }
            if p.sub(b).len() > tol {
                tail.push(Seg::Line { a: p, b });
            }
            p
        }
    };
    if new_b.sub(new_a).dot(edge.along) <= tol {
        return Err(eliminated());
    }
    replacement.push(Seg::Line { a: new_a, b: new_b });
    replacement.extend(tail);
    segs.splice(k..=k, replacement);
    if edge.loop_index == 0 && loop_area(segs) <= 0.0 {
        return Err(eliminated());
    }
    body.invalidate();
    Ok((new_a, new_b))
}

/// One joined plate: its edge in flat space and the edge's 3D placement.
struct JoinPlate {
    edge: PanelEdge,
    /// The flat-to-model frame of the edge's panel.
    frame: Frame,
    /// The edge's midpoint on the sheet's mid-plane.
    mid: Vector3,
    /// The sheet normal (the panel's +w).
    normal: Vector3,
    /// The direction out of the plate across the edge.
    outward: Vector3,
}

fn join_plate(body: &mut SheetBody, edge: EdgeRef) -> Result<JoinPlate, SheetMetalError> {
    body.build().map_err(|e| SheetMetalError::Compute(e.0))?;
    let located = panel_edge(body, edge)?;
    let frame = body.piece_frame(located.piece);
    let t = body.thickness;
    let m = located.point(0.5 * (located.s0 + located.s1), 0.0);
    Ok(JoinPlate {
        mid: v3a(frame.apply([m.x, m.y, t / 2.0])),
        normal: v3a(frame.z),
        outward: v3a(frame.apply_vector([located.outward.x, located.outward.y, 0.0])),
        frame,
        edge: located,
    })
}

/// Joins `other` into `body` with a bend between `edge` (of `body`) and `other_edge` (of
/// `other`), §11. The bend axis is where the two mid-planes meet; the bend's inner radius
/// `bend.radius` is tangent to both sheets' inner faces, and each sheet is extended (or
/// trimmed) to where the bend meets it, its edge ends sliding along their neighbouring
/// outline. The bend spans the stretch of the axis both edges cover. Sheets in one plane
/// are bridged by a flat strip.
pub(crate) fn join_by_bend(
    body: &mut SheetBody,
    edge: EdgeRef,
    other: &SheetBody,
    other_edge: EdgeRef,
    bend: BendValues,
) -> Result<(), SheetMetalError> {
    let t = body.thickness;
    if (other.thickness - t).abs() > 1e-9 {
        return Err(SheetMetalError::Compute(JOIN_THICKNESS_MSG));
    }
    let mut other = other.clone();
    let one = join_plate(body, edge)?;
    let two = join_plate(&mut other, other_edge)?;
    let rho = bend.radius + t / 2.0;
    let cross = one.normal.cross(two.normal);
    let coplanar = cross.length() < 1e-9;
    // The bend axis, the turn and the two plates' moves to the bend.
    let (axis, angle, e1, e2) = if coplanar {
        if (two.mid - one.mid).dot(one.normal).abs() > 1e-7 {
            return Err(SheetMetalError::Compute(JOIN_PARALLEL_MSG));
        }
        let axis = one.normal.cross(one.outward).normalized();
        // A flat strip: each plate reaches halfway across the gap.
        let gap = (two.mid - one.mid).dot(one.outward);
        if one.outward.dot(two.outward) > -1.0 + 1e-9 || gap <= 0.0 {
            return Err(SheetMetalError::Compute(JOIN_EDGE_ACROSS_AXIS_MSG));
        }
        (axis, 0.0, gap / 2.0, gap / 2.0)
    } else {
        let axis = cross.normalized();
        for plate in [&one, &two] {
            let dir = v3a(plate
                .frame
                .apply_vector([plate.edge.along.x, plate.edge.along.y, 0.0]));
            if dir.dot(axis).abs() < 0.5 {
                return Err(SheetMetalError::Compute(JOIN_EDGE_ACROSS_AXIS_MSG));
            }
        }
        // In the profile plane through the first edge's midpoint (normal: the axis).
        let flat = |v: Vector3| v - axis * v.dot(axis);
        let u1 = flat(one.outward).normalized();
        let u2 = flat(two.outward).normalized();
        let m1 = one.mid;
        let m2 = two.mid - axis * (two.mid - m1).dot(axis);
        // Each mid-line shifted toward the other sheet by R + T/2.
        let s1 = one.normal * (m2 - m1).dot(one.normal).signum();
        let s2 = two.normal * (m1 - m2).dot(two.normal).signum();
        let (q1, q2) = (m1 + s1 * rho, m2 + s2 * rho);
        // Their meeting point: q1 + a·u1 = q2 + b·u2.
        let d = q2 - q1;
        let uu = u1.dot(u2);
        let den = 1.0 - uu * uu;
        if den.abs() < 1e-12 {
            return Err(SheetMetalError::Compute(JOIN_PARALLEL_MSG));
        }
        let a = (d.dot(u1) - uu * d.dot(u2)) / den;
        let b = (uu * d.dot(u1) - d.dot(u2)) / den;
        let turn = u1.dot(-u2).clamp(-1.0, 1.0).acos();
        // Toward the second sheet's side of the first sheet's plane.
        let toward = s1.dot(one.normal);
        (axis, toward * turn, a, b)
    };
    // Move both edges to their bend lines (in each sheet's flat space).
    let to_flat = |plate: &JoinPlate| {
        let inv = plate.frame.inverse();
        let a = inv.apply_vector([axis.x, axis.y, axis.z]);
        P2::new(a[0], a[1]).unit()
    };
    let dir1 = to_flat(&one);
    let dir2 = to_flat(&two);
    let mid_flat = |plate: &JoinPlate| plate.edge.point(0.5 * (plate.edge.s0 + plate.edge.s1), 0.0);
    let (a1, b1) = move_edge_to_line(
        body,
        &one.edge,
        mid_flat(&one).add(one.edge.outward.scale(e1)),
        dir1,
    )?;
    let (a2, b2) = move_edge_to_line(
        &mut other,
        &two.edge,
        mid_flat(&two).add(two.edge.outward.scale(e2)),
        dir2,
    )?;
    // The stretch of the axis both moved edges cover.
    let along_axis = |plate: &JoinPlate, p: P2, w: f64| {
        (v3a(plate.frame.apply([p.x, p.y, w])) - one.mid).dot(axis)
    };
    let (lo1, hi1) = minmax(along_axis(&one, a1, 0.0), along_axis(&one, b1, 0.0));
    let (lo2, hi2) = minmax(along_axis(&two, a2, 0.0), along_axis(&two, b2, 0.0));
    let (lo, hi) = (lo1.max(lo2), hi1.min(hi2));
    if hi - lo <= EPS * 10.0 {
        return Err(SheetMetalError::Compute(
            failure::FLANGE_WIDTH_EXTENTS_CLASH,
        ));
    }
    // The bend start line on the first sheet, from `lo` to `hi` along the axis.
    let base = a1.add(dir1.scale(lo - along_axis(&one, a1, 0.0)));
    // Out of the first sheet, square to the bend line.
    let outward = if dir1.right().dot(one.edge.outward) > 0.0 {
        dir1.right()
    } else {
        dir1.left()
    };
    let bridge;
    let far_frame = if angle.abs() > 1e-12 {
        let (zones, _) = add_bend(body, base, dir1, outward, hi - lo, angle, bend);
        bridge = zones;
        body.build().map_err(|e| SheetMetalError::Compute(e.0))?;
        let last = *bridge.last().expect("a bend has zones");
        let Piece::Zone(z) = &body.pieces[last] else {
            unreachable!("add_bend adds zones")
        };
        body.piece_frame(last).compose(&z.crossing(t))
    } else {
        body.build().map_err(|e| SheetMetalError::Compute(e.0))?;
        body.piece_frame(one.edge.piece)
    };
    // The map of the second sheet's flat space into the first's: the second sheet's
    // frame seen from the far side of the bend.
    other.build().map_err(|e| SheetMetalError::Compute(e.0))?;
    let g = far_frame.inverse().compose(&two.frame);
    let flip = g.z[2] < 0.0;
    let offset = if flip { t } else { 0.0 };
    if g.z[2].abs() < 1.0 - 1e-6 || (g.o[2] - offset).abs() > 1e-6 {
        return Err(SheetMetalError::Compute(failure::JOIN_MERGE_FAILED));
    }
    let map = FlatMap {
        m: [[g.x[0], g.y[0]], [g.x[1], g.y[1]]],
        t: P2::new(g.o[0], g.o[1]),
        flip,
    };
    let offset = body.next_bend;
    for piece in &other.pieces {
        body.pieces.push(map.piece(piece, offset));
    }
    body.next_bend += other.next_bend;
    body.invalidate();
    body.build().map_err(|e| SheetMetalError::Compute(e.0))?;
    Ok(())
}

fn minmax(a: f64, b: f64) -> (f64, f64) {
    if a <= b { (a, b) } else { (b, a) }
}

// ---------------------------------------------------------------------------
// Rips
// ---------------------------------------------------------------------------

/// The face a face rip removes must be a flat or bend face of the sheet.
const RIP_FACE_KIND_MSG: &str = "only a flat or bend face of the sheet can be ripped away";
/// A slot cuts through a hole of the panel it crosses.
const RIP_THROUGH_HOLE_MSG: &str = "the rip runs through a hole of the face";

/// The parts of panel `panel` outside the strip of half-width `h` about the line through
/// `p` along unit `d` (an empty list when the strip covers it).
fn panel_outside_strip(panel: &Panel, p: P2, d: P2, h: f64) -> Result<Vec<Panel>, SheetMetalError> {
    let tol = EPS * 10.0;
    let normal = d.left();
    // The side of the line a whole outline lies on (+1 left, −1 right, 0 across).
    let side_of = |segs: &[Seg], q: P2| -> i8 {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for seg in segs {
            for k in 0..=8 {
                let v = d.cross(seg.at(f64::from(k) / 8.0).sub(q));
                lo = lo.min(v);
                hi = hi.max(v);
            }
        }
        if lo >= -tol {
            1
        } else if hi <= tol {
            -1
        } else {
            0
        }
    };
    let outer = &panel.loops[0];
    let upper = p.add(normal.scale(h));
    let lower = p.sub(normal.scale(h));
    let mut kept: Vec<Vec<Seg>> = Vec::new();
    // Left of the upper line.
    match side_of(outer, upper) {
        1 => kept.push(outer.clone()),
        -1 => {}
        _ => kept.push(split_outline(outer, upper, d)?.0),
    }
    // Right of the lower line.
    match side_of(outer, lower) {
        -1 => kept.push(outer.clone()),
        1 => {}
        _ => kept.push(split_outline(outer, lower, d)?.1),
    }
    let mut panels: Vec<Panel> = kept.into_iter().map(Panel::new).collect();
    for hole in &panel.loops[1..] {
        let target = if side_of(hole, upper) > 0 {
            panels.first_mut()
        } else if side_of(hole, lower) < 0 {
            panels.last_mut()
        } else {
            return Err(SheetMetalError::Compute(RIP_THROUGH_HOLE_MSG));
        };
        if let Some(panel) = target {
            panel.loops.push(hole.clone());
        }
    }
    Ok(panels)
}

/// The parts a rip leaves: the body split into its connected parts, the one holding the
/// most material keeping the body's key.
pub(crate) type RipParts = Vec<SheetBody>;

/// Removes the whole face `face` (its flat panels or its bend) through the thickness.
pub(crate) fn rip_face(
    mut body: SheetBody,
    face: FaceRef,
    new_key: impl FnMut() -> BodyKey,
) -> Result<RipParts, SheetMetalError> {
    let frames = body
        .piece_frames()
        .map_err(|e| SheetMetalError::Compute(e.0))?;
    let info = body
        .face_info(face)
        .ok_or(SheetMetalError::Compute(failure::RIP_REFERENCE_LOST))?;
    let remove: Vec<usize> = match info.kind {
        FaceKind::Reference | FaceKind::Opposite => info.pieces.clone(),
        FaceKind::BendInner | FaceKind::BendOuter => {
            let bends: Vec<u32> = info
                .pieces
                .iter()
                .filter_map(|&i| match &body.pieces[i] {
                    Piece::Zone(z) => Some(z.bend),
                    Piece::Panel(_) => None,
                })
                .collect();
            (0..body.pieces.len())
                .filter(|&i| matches!(&body.pieces[i], Piece::Zone(z) if bends.contains(&z.bend)))
                .collect()
        }
        FaceKind::Side => return Err(SheetMetalError::Compute(RIP_FACE_KIND_MSG)),
    };
    let mut kept_frames = Vec::new();
    let mut pieces = Vec::new();
    for (i, piece) in body.pieces.iter().enumerate() {
        if !remove.contains(&i) {
            pieces.push(piece.clone());
            kept_frames.push(frames[i]);
        }
    }
    if pieces.is_empty() {
        return Err(SheetMetalError::Compute(RIP_FACE_KIND_MSG));
    }
    body.pieces = pieces;
    body.invalidate();
    Ok(body.into_components(&kept_frames, new_key))
}

/// Cuts a slot of width `gap` along the bend-tangent edge `edge`, centred on it and
/// running the whole way across the sheet there, through the thickness: the slot holds
/// the points of the surface the edge lies on within a straight-line distance of
/// `gap / 2` from the edge, so the flat face beside the edge loses `gap / 2` and the bend
/// beyond it the arc whose chord is `gap / 2`.
pub(crate) fn rip_along_edge(
    mut body: SheetBody,
    edge: EdgeRef,
    gap: f64,
    new_key: impl FnMut() -> BodyKey,
) -> Result<RipParts, SheetMetalError> {
    let not_tangent = || SheetMetalError::Compute(failure::RIP_EDGE_CHAIN_KINKED);
    let frames = body
        .piece_frames()
        .map_err(|e| SheetMetalError::Compute(e.0))?;
    if body.edge_kind(edge) != Some(EdgeKind::Tangent) {
        return Err(not_tangent());
    }
    let (ea, eb) = body.edge_ends(edge).ok_or_else(not_tangent)?;
    let t = body.thickness;
    // The zone whose start or end line the edge runs along.
    let on_line = |q: [f64; 3], a: Point3, b: Point3| {
        let ab = b - a;
        let aq = p3a(q) - a;
        ab.cross(aq).length() / ab.length() < 1e-7
    };
    let mut found = None;
    for (i, piece) in body.pieces.iter().enumerate() {
        let Piece::Zone(z) = piece else { continue };
        for (at_start, line_start) in [
            (true, z.start),
            (false, z.start.add(z.across.scale(z.width))),
        ] {
            let line_end = line_start.add(z.along.scale(z.length));
            let hit = [0.0, t].into_iter().find(|&w| {
                on_line(body.model_point(i, line_start, w), ea, eb)
                    && on_line(body.model_point(i, line_end, w), ea, eb)
            });
            if let Some(w) = hit {
                found = Some((i, at_start, line_start, z.along, w));
            }
        }
        if found.is_some() {
            break;
        }
    }
    let (zone_index, at_start, p, d, edge_w) = found.ok_or_else(not_tangent)?;
    let h = gap / 2.0;
    // The panel beside the line keeps its placement; cut every coplanar piece the strip
    // crosses.
    let line_frame = frames[zone_index];
    let line_frame = if at_start {
        line_frame
    } else {
        let Piece::Zone(z) = &body.pieces[zone_index] else {
            unreachable!()
        };
        line_frame.compose(&z.crossing(t))
    };
    let same_frame = |f: &Frame| {
        (0..3).all(|k| {
            (f.o[k] - line_frame.o[k]).abs() < 1e-7
                && (f.x[k] - line_frame.x[k]).abs() < 1e-9
                && (f.y[k] - line_frame.y[k]).abs() < 1e-9
                && (f.z[k] - line_frame.z[k]).abs() < 1e-9
        })
    };
    let mut pieces = Vec::new();
    let mut kept_frames = Vec::new();
    for (i, piece) in body.pieces.iter().enumerate() {
        match piece {
            Piece::Panel(panel) if same_frame(&frames[i]) => {
                for part in panel_outside_strip(panel, p, d, h)? {
                    pieces.push(Piece::Panel(part));
                    kept_frames.push(frames[i]);
                }
            }
            Piece::Zone(z) if i == zone_index => {
                // The slot reaches the points of the bend surface the edge lies on within
                // a straight-line distance of h from the edge: on a surface of radius r
                // that is the angle 2·asin(h / 2r) of the bend, the same share of its
                // flat width.
                let cut_width = if z.is_bent() {
                    let concave_w = if z.angle > 0.0 { t } else { 0.0 };
                    let r = if (edge_w - concave_w).abs() < EPS {
                        z.radius
                    } else {
                        z.radius + t
                    };
                    let swept = 2.0 * (h / (2.0 * r)).min(1.0).asin();
                    z.width * (swept / z.angle.abs())
                } else {
                    h
                };
                if cut_width >= z.width - EPS * 10.0 {
                    continue;
                }
                let keep = (z.width - cut_width) / z.width;
                if at_start {
                    // The removed part's crossing carries the frame to the new start.
                    let cut = Zone {
                        width: cut_width,
                        angle: z.angle * (cut_width / z.width),
                        ..*z
                    };
                    pieces.push(Piece::Zone(Zone {
                        start: z.start.add(z.across.scale(cut_width)),
                        width: z.width - cut_width,
                        angle: z.angle * keep,
                        ..*z
                    }));
                    kept_frames.push(frames[i].compose(&cut.crossing(t)));
                } else {
                    pieces.push(Piece::Zone(Zone {
                        width: z.width - cut_width,
                        angle: z.angle * keep,
                        ..*z
                    }));
                    kept_frames.push(frames[i]);
                }
            }
            _ => {
                pieces.push(piece.clone());
                kept_frames.push(frames[i]);
            }
        }
    }
    body.pieces = pieces;
    body.invalidate();
    Ok(body.into_components(&kept_frames, new_key))
}

/// Cuts a slot of width `gap`, centred on the straight path between the model points `a`
/// and `b` and through the thickness, across the flat face of the sheet that holds both.
/// The points lie on the face's boundary and the path must cross the face's outline
/// exactly there, so the slot runs from one point to the other.
pub(crate) fn rip_between_points(
    mut body: SheetBody,
    a: Point3,
    b: Point3,
    gap: f64,
    new_key: impl FnMut() -> BodyKey,
) -> Result<RipParts, SheetMetalError> {
    let frames = body
        .piece_frames()
        .map_err(|e| SheetMetalError::Compute(e.0))?;
    let t = body.thickness;
    // The flat face whose plane and outline hold both points (a point on the boundary
    // counts).
    let holds = |panel: &Panel, f: &Frame, w: f64, q: Point3| -> Option<P2> {
        let l = f.inverse().apply([q.x, q.y, q.z]);
        if (l[2] - w).abs() > 1e-7 {
            return None;
        }
        let r = P2::new(l[0], l[1]);
        let on_boundary = panel
            .loops
            .iter()
            .flatten()
            .any(|seg| seg.nearest(r).sub(r).len() < 1e-7);
        (on_boundary || panel.contains(r)).then_some(r)
    };
    let mut found = None;
    for face in body.faces() {
        let Some(info) = body.face_info(face) else {
            continue;
        };
        let w = match info.kind {
            FaceKind::Reference => 0.0,
            FaceKind::Opposite => t,
            _ => continue,
        };
        let pieces = info.pieces.clone();
        let mut pa = None;
        let mut pb = None;
        for &i in &pieces {
            let Piece::Panel(panel) = &body.pieces[i] else {
                continue;
            };
            pa = pa.or_else(|| holds(panel, &frames[i], w, a));
            pb = pb.or_else(|| holds(panel, &frames[i], w, b));
        }
        if let (Some(pa), Some(pb)) = (pa, pb) {
            found = Some((pieces, pa, pb));
            break;
        }
    }
    let (face_pieces, p, q) = found.ok_or(SheetMetalError::Compute(
        failure::RIP_POINTS_ON_DIFFERENT_FACES,
    ))?;
    if q.sub(p).len() <= EPS * 10.0 {
        return Err(SheetMetalError::Compute(failure::RIP_CUT_NOT_BUILT));
    }
    let d = q.sub(p).unit();
    let mut pieces = Vec::new();
    let mut kept_frames = Vec::new();
    for (i, piece) in body.pieces.iter().enumerate() {
        match piece {
            Piece::Panel(panel) if face_pieces.contains(&i) => {
                for part in panel_outside_strip(panel, p, d, gap / 2.0)? {
                    pieces.push(Piece::Panel(part));
                    kept_frames.push(frames[i]);
                }
            }
            _ => {
                pieces.push(piece.clone());
                kept_frames.push(frames[i]);
            }
        }
    }
    body.pieces = pieces;
    body.invalidate();
    Ok(body.into_components(&kept_frames, new_key))
}

// ---------------------------------------------------------------------------
// Unfold and refold
// ---------------------------------------------------------------------------

/// A face that is not a flat face of the body cannot stay put.
const STATIONARY_NOT_FLAT_MSG: &str = "the stationary face must be a flat face of the sheet";
/// A face in a bend selection that is not a bend wall.
const NOT_A_BEND_FACE_MSG: &str = "only the curved faces of bends can be unfolded";

/// The panel a flat face lies on and the side it is on (0 or the thickness).
pub(crate) fn flat_face_piece(
    body: &SheetBody,
    face: FaceRef,
) -> Result<(usize, f64), SheetMetalError> {
    let info = body
        .face_info(face)
        .ok_or(SheetMetalError::Compute(STATIONARY_NOT_FLAT_MSG))?;
    let w = match info.kind {
        FaceKind::Reference => 0.0,
        FaceKind::Opposite => body.thickness,
        _ => return Err(SheetMetalError::Compute(STATIONARY_NOT_FLAT_MSG)),
    };
    let piece = info
        .pieces
        .iter()
        .copied()
        .find(|&i| matches!(body.pieces[i], Piece::Panel(_)))
        .or_else(|| info.pieces.first().copied())
        .ok_or(SheetMetalError::Compute(STATIONARY_NOT_FLAT_MSG))?;
    Ok((piece, w))
}

/// The bends whose walls `faces` are; any other face fails.
pub(crate) fn bends_of_faces(
    body: &SheetBody,
    faces: &[FaceRef],
) -> Result<Vec<u32>, SheetMetalError> {
    let mut bends = Vec::new();
    for &face in faces {
        let info = body
            .face_info(face)
            .ok_or(SheetMetalError::Compute(NOT_A_BEND_FACE_MSG))?;
        if !matches!(info.kind, FaceKind::BendInner | FaceKind::BendOuter) {
            return Err(SheetMetalError::Compute(NOT_A_BEND_FACE_MSG));
        }
        for &i in &info.pieces {
            if let Piece::Zone(z) = &body.pieces[i]
                && !bends.contains(&z.bend)
            {
                bends.push(z.bend);
            }
        }
    }
    Ok(bends)
}

/// Every wall of the given bends, in face order.
pub(crate) fn bend_walls(body: &SheetBody, bends: &[u32]) -> Vec<FaceRef> {
    body.faces()
        .into_iter()
        .filter(|&face| {
            body.face_info(face).is_some_and(|info| {
                matches!(info.kind, FaceKind::BendInner | FaceKind::BendOuter)
                    && info.pieces.iter().any(
                        |&i| matches!(&body.pieces[i], Piece::Zone(z) if bends.contains(&z.bend)),
                    )
            })
        })
        .collect()
}

/// The bends of `body` that are currently bent.
pub(crate) fn bent_bends(body: &SheetBody) -> Vec<u32> {
    let mut bends = Vec::new();
    for piece in &body.pieces {
        if let Piece::Zone(z) = piece
            && z.is_bent()
            && !bends.contains(&z.bend)
        {
            bends.push(z.bend);
        }
    }
    bends
}

/// Flattens (`flatten` true) or refolds the bends in `bends`, keeping `stationary` (a
/// panel) where it is.
pub(crate) fn set_bends_flat(
    body: &mut SheetBody,
    stationary: usize,
    bends: &[u32],
    flatten: bool,
) -> Result<(), SheetMetalError> {
    body.reroot(stationary)
        .map_err(|e| SheetMetalError::Compute(e.0))?;
    for piece in &mut body.pieces {
        if let Piece::Zone(z) = piece
            && bends.contains(&z.bend)
        {
            z.flattened = flatten;
        }
    }
    body.invalidate();
    Ok(())
}

// ---------------------------------------------------------------------------
// Flat pattern
// ---------------------------------------------------------------------------

/// A line of a flat pattern: its two end points in model space.
pub(crate) type FlatLine = [[f64; 3]; 2];

/// One bend line of a flat pattern: the line, and the bend it marks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct FlatBendLine {
    pub(crate) line: FlatLine,
    /// True when the bend's inner (concave) side is the flat's front side: the flange
    /// rises toward +Z of the flat.
    pub(crate) is_bend_up: bool,
    /// The angle the bend sweeps (radians, positive).
    pub(crate) angle: f64,
}

/// A body laid flat: every bend flattened, the front side on the XY plane facing +Z.
#[derive(Clone, Debug)]
pub(crate) struct FlatLayout {
    /// The flattened body, placed on the XY plane.
    pub(crate) body: SheetBody,
    /// The front face (on z = 0) and the back face (on z = −T) the stationary face's
    /// own face became.
    pub(crate) front: FaceRef,
    pub(crate) back: FaceRef,
    /// The side faces, in the order the front face's loops reach them.
    pub(crate) sides: Vec<FaceRef>,
    /// The bend centre lines: per bend, the front line (z = 0) then the back line.
    pub(crate) bend_lines: Vec<FlatBendLine>,
    /// The bend extent lines: per bend, where the bend zone starts and ends, on the front
    /// then on the back.
    pub(crate) extent_lines: Vec<FlatLine>,
}

/// The bend zones of `body`, grouped by bend in order of their first piece.
fn zones_by_bend(body: &SheetBody) -> Vec<Vec<Zone>> {
    let mut bends: Vec<(u32, Vec<Zone>)> = Vec::new();
    for piece in &body.pieces {
        if let Piece::Zone(z) = piece {
            if z.width <= EPS || z.angle.abs() <= 1e-12 {
                continue;
            }
            match bends.iter_mut().find(|(id, _)| *id == z.bend) {
                Some((_, zones)) => zones.push(*z),
                None => bends.push((z.bend, vec![*z])),
            }
        }
    }
    bends.into_iter().map(|(_, zones)| zones).collect()
}

/// The flat-space lines of one bend: its centre line pieces and its two extent lines,
/// with the angle the whole bend sweeps. The zones of a bend share their along and across
/// directions; zones that follow each other across the bend add up their angles, zones
/// side by side along it each carry their part of the lines.
#[allow(clippy::type_complexity)]
fn bend_flat_lines(zones: &[Zone]) -> (Vec<(P2, P2)>, Vec<(P2, P2)>, f64, f64) {
    let first = zones[0];
    let (along, across, origin) = (first.along, first.across, first.start);
    let offset = |z: &Zone| z.start.sub(origin).dot(across);
    let lo = zones.iter().map(offset).fold(f64::INFINITY, f64::min);
    let hi = zones
        .iter()
        .map(|z| offset(z) + z.width)
        .fold(f64::NEG_INFINITY, f64::max);
    let mid = 0.5 * (lo + hi);
    // The angle: one zone per distinct position across the bend.
    let mut seen: Vec<f64> = Vec::new();
    let mut angle = 0.0;
    for z in zones {
        let o = offset(z);
        if !seen.iter().any(|s| (s - o).abs() < EPS * 10.0) {
            seen.push(o);
            angle += z.angle.abs();
        }
    }
    let line_at = |z: &Zone, at: f64| -> (P2, P2) {
        let s = z.start.add(across.scale(at - offset(z)));
        (s, s.add(along.scale(z.length)))
    };
    let mut centre = Vec::new();
    let mut start_lines = Vec::new();
    let mut end_lines = Vec::new();
    for z in zones {
        let o = offset(z);
        // The centre line is carried by the first zone that holds it.
        if mid >= o - EPS && mid <= o + z.width + EPS {
            let line = line_at(z, mid);
            if !centre
                .iter()
                .any(|&(a, b): &(P2, P2)| a.near(line.0) && b.near(line.1))
            {
                centre.push(line);
            }
        }
        if (o - lo).abs() < EPS * 10.0 {
            start_lines.push(line_at(z, lo));
        }
        if (o + z.width - hi).abs() < EPS * 10.0 {
            end_lines.push(line_at(z, hi));
        }
    }
    let mut extents = start_lines;
    extents.extend(end_lines);
    (centre, extents, angle, first.angle.signum())
}

/// One use of an edge by a face loop: the edge, where the use starts and its unit
/// direction there, the edge length and whether it is straight.
#[derive(Clone, Copy, Debug)]
struct EdgeUse {
    edge: EdgeRef,
    start: [f64; 3],
    dir: [f64; 3],
    length: f64,
    straight: bool,
}

/// The loops of `face` as runs of edge uses. The outer loop starts with the outline of the
/// most recently added material: at the first use of the longest-numbered piece's run of
/// outline edges, so the edges of a newer flange come before those of the plate it grew
/// from. Inner loops keep their own order.
fn face_loops(body: &SheetBody, face: FaceRef) -> Vec<Vec<EdgeUse>> {
    use cw_math::eval::CurveEvaluator;
    let topo = body.brep().topology();
    let Some(face_entity) = topo.face(face.face()) else {
        return Vec::new();
    };
    let mut loops = Vec::new();
    for (index, &loop_id) in face_entity.loops.iter().enumerate() {
        let Some(lp) = topo.loop_(loop_id) else {
            continue;
        };
        let mut uses: Vec<(EdgeUse, Option<usize>)> = Vec::new();
        for &coedge_id in &lp.coedges {
            let Some(coedge) = topo.coedge(coedge_id) else {
                continue;
            };
            let Some(edge) = topo.edge(coedge.edge) else {
                continue;
            };
            let range = edge.curve.parameter_range();
            let (t0, t1) = if coedge.forward {
                (range.start, range.end)
            } else {
                (range.end, range.start)
            };
            let (Ok(d0), Ok(d1)) = (edge.curve.evaluate(t0, 1), edge.curve.evaluate(t1, 0)) else {
                continue;
            };
            let sign = if coedge.forward { 1.0 } else { -1.0 };
            let dir = d0.d1 * sign;
            let len_dir = dir.length();
            if len_dir <= 0.0 {
                continue;
            }
            let straight = matches!(edge.curve, cw_geom::Curve3D::Line(_));
            let length = if straight {
                (d1.point - d0.point).length()
            } else {
                edge.curve
                    .length_between(range.start, range.end)
                    .unwrap_or(0.0)
            };
            let edge_ref = EdgeRef {
                body: body.key(),
                edge: coedge.edge,
            };
            let piece = body
                .edge_info(edge_ref)
                .and_then(|e| e.flat)
                .map(|f| f.piece);
            uses.push((
                EdgeUse {
                    edge: edge_ref,
                    start: [d0.point.x, d0.point.y, d0.point.z],
                    dir: [dir.x / len_dir, dir.y / len_dir, dir.z / len_dir],
                    length,
                    straight,
                },
                piece,
            ));
        }
        if index == 0 && !uses.is_empty() {
            let n = uses.len();
            if let Some(newest) = uses.iter().filter_map(|(_, p)| *p).max() {
                // The first use of the newest piece whose predecessor is not on it.
                let start = (0..n)
                    .find(|&i| uses[i].1 == Some(newest) && uses[(i + n - 1) % n].1 != Some(newest))
                    .unwrap_or(0);
                uses.rotate_left(start);
            }
        }
        loops.push(uses.into_iter().map(|(u, _)| u).collect());
    }
    loops
}

/// The edge use of `loops` the flat pattern aligns to: the longest straight edge in loop
/// order, a later one replacing it only when longer by more than ten times the kernel's
/// absolute tolerance; without straight edges, the longest edge by the same rule.
fn alignment_edge(loops: &[Vec<EdgeUse>]) -> Option<EdgeUse> {
    let margin = 10.0 * cw_math::tolerance::kernel::resabs();
    let pick = |straight: bool| {
        loops
            .iter()
            .flatten()
            .filter(|u| u.straight == straight)
            .fold(None::<EdgeUse>, |best, &u| match best {
                Some(b) if u.length <= b.length + margin => Some(b),
                _ => Some(u),
            })
    };
    pick(true).or_else(|| pick(false))
}

/// Lays `source` flat about the flat face `stationary`: every bend is flattened with the
/// stationary face's piece kept in place, then the result is placed so that the front side
/// (the stationary face's side) lies on the XY plane facing +Z and the sheet fills
/// `−T ≤ z ≤ 0`. In that plane the flat is aligned to an edge of the largest front face:
/// the largest by the area of its bounding box when it faces along a coordinate axis (any
/// other face counts as zero; the first face wins a tie), and on it the longest straight
/// edge (see [`alignment_edge`]). That edge's start becomes the origin and its direction
/// the X axis.
pub(crate) fn flat_layout(
    source: &SheetBody,
    stationary: FaceRef,
) -> Result<FlatLayout, SheetMetalError> {
    let (piece, w) = flat_face_piece(source, stationary)?;
    if !matches!(source.pieces[piece], Piece::Panel(_)) {
        return Err(SheetMetalError::Compute(STATIONARY_NOT_FLAT_MSG));
    }
    let front_kind = if w > 0.0 {
        FaceKind::Opposite
    } else {
        FaceKind::Reference
    };
    let mut body = source.clone();
    let bends: Vec<u32> = body
        .pieces
        .iter()
        .filter_map(|p| match p {
            Piece::Zone(z) => Some(z.bend),
            Piece::Panel(_) => None,
        })
        .collect();
    set_bends_flat(&mut body, piece, &bends, true)?;
    body.build().map_err(|e| SheetMetalError::Compute(e.0))?;

    // The front face to align to.
    let axis_parallel =
        |n: [f64; 3]| -> Option<usize> { (0..3).find(|&i| (n[i].abs() - 1.0).abs() < 1e-9) };
    let mut best: Option<(FaceRef, f64)> = None;
    for face in body.faces() {
        let Some(info) = body.face_info(face) else {
            continue;
        };
        if info.kind != front_kind {
            continue;
        }
        let size = match (info.normal.and_then(axis_parallel), body.face_box(face)) {
            (Some(axis), Some(bb)) => {
                let ext = [
                    bb.max.x - bb.min.x,
                    bb.max.y - bb.min.y,
                    bb.max.z - bb.min.z,
                ];
                (0..3).filter(|&i| i != axis).map(|i| ext[i]).product()
            }
            _ => 0.0,
        };
        if best.is_none_or(|(_, b)| size > b) {
            best = Some((face, size));
        }
    }
    let (front_face, _) = best.ok_or(SheetMetalError::Compute(failure::FLAT_NOT_SOLVED))?;
    let normal = body
        .face_info(front_face)
        .and_then(|f| f.normal)
        .ok_or(SheetMetalError::Compute(failure::FLAT_NOT_SOLVED))?;
    let along = alignment_edge(&face_loops(&body, front_face)).ok_or(SheetMetalError::Compute(
        failure::FLAT_ALIGNMENT_FACE_MISSING,
    ))?;
    let align = Frame::from_xz(
        Point3::new(along.start[0], along.start[1], along.start[2]),
        Vector3::new(along.dir[0], along.dir[1], along.dir[2]),
        Vector3::new(normal[0], normal[1], normal[2]),
    );
    body.frame = align.inverse().compose(&body.frame);
    body.invalidate();
    body.build().map_err(|e| SheetMetalError::Compute(e.0))?;

    // Every piece now shares the root's placement; flat point (u, v, w) lands at
    // frame(u, v, w). The front side is w = T when the stationary face was on the
    // opposite side, else w = 0.
    let frame = body.frame;
    let t = body.thickness;
    let back_w = if w > 0.0 { 0.0 } else { t };
    let place = |p: P2, depth: f64| frame.apply([p.x, p.y, depth]);
    let mut bend_lines = Vec::new();
    let mut extent_lines = Vec::new();
    for zones in zones_by_bend(&body) {
        let (centre, extents, angle, sign) = bend_flat_lines(&zones);
        // The inner side of a bend is +w for a positive angle.
        let is_bend_up = (sign > 0.0) == (w > 0.0);
        for &(a, b) in &centre {
            for depth in [w, back_w] {
                bend_lines.push(FlatBendLine {
                    line: [place(a, depth), place(b, depth)],
                    is_bend_up,
                    angle,
                });
            }
        }
        for depth in [w, back_w] {
            for &(a, b) in &extents {
                extent_lines.push([place(a, depth), place(b, depth)]);
            }
        }
    }
    // The stationary face's own face on each side after flattening.
    let side_face = |kind: FaceKind| -> Option<FaceRef> {
        body.faces().into_iter().find(|&f| {
            body.face_info(f)
                .is_some_and(|info| info.kind == kind && info.pieces.contains(&piece))
        })
    };
    let back_kind = if w > 0.0 {
        FaceKind::Reference
    } else {
        FaceKind::Opposite
    };
    let front = side_face(front_kind).ok_or(SheetMetalError::Compute(failure::FLAT_NOT_SOLVED))?;
    let back = side_face(back_kind).ok_or(SheetMetalError::Compute(failure::FLAT_NOT_SOLVED))?;
    // The side faces in the order the aligned front face's loops reach them, then any
    // the front face does not touch.
    let mut sides: Vec<FaceRef> = Vec::new();
    let is_side = |f: FaceRef| body.face_kind(f) == Some(FaceKind::Side);
    for edge_use in face_loops(&body, front_face).iter().flatten() {
        for f in body.edge_faces(edge_use.edge) {
            if is_side(f) && !sides.contains(&f) {
                sides.push(f);
            }
        }
    }
    for f in body.faces() {
        if is_side(f) && !sides.contains(&f) {
            sides.push(f);
        }
    }
    Ok(FlatLayout {
        body,
        front,
        back,
        sides,
        bend_lines,
        extent_lines,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::FaceKind;

    fn rectangle() -> ProfileGeometry {
        ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::ORIGIN,
            shape: ProfileShape::Polygon {
                points: vec![
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(10.0, 0.0, 0.0),
                    Point3::new(10.0, 6.0, 0.0),
                    Point3::new(0.0, 6.0, 0.0),
                ],
                closed: true,
            },
        }
    }

    fn key() -> BodyKey {
        BodyKey {
            design: 7,
            index: 0,
        }
    }

    fn plate() -> SheetBody {
        let mut body =
            base_flange_body(key(), &rectangle(), FlangeOrientations::SideOne, 0.25).unwrap();
        body.build().unwrap();
        body
    }

    fn bottom_edge_at_y6(body: &SheetBody) -> EdgeRef {
        body.find_edge(Point3::new(0.0, 6.0, 0.0), Point3::new(10.0, 6.0, 0.0))
            .unwrap()
    }

    fn bounds(body: &SheetBody) -> [f64; 6] {
        let bb = body.bounding_box();
        [bb.min.x, bb.min.y, bb.min.z, bb.max.x, bb.max.y, bb.max.z]
    }

    fn assert_bounds(body: &SheetBody, expected: [f64; 6]) {
        let got = bounds(body);
        for (g, e) in got.iter().zip(expected) {
            assert!((g - e).abs() < 1e-9, "{got:?} vs {expected:?}");
        }
    }

    fn flange(position: BendPositionTypes, angle: f64) -> EdgeFlangeGeometry {
        EdgeFlangeGeometry {
            angle,
            distance: 2.0,
            position,
            datum: FlangeHeightDatumTypes::OuterFaces,
            flipped: false,
            bend: BendValues {
                radius: 0.25,
                k_factor: 0.44,
            },
        }
    }

    #[test]
    fn the_measured_legacy_and_start_edge_flanges() {
        // §22.1: Legacy keeps the flange's outer face in the side plane y = 6; StartEdge
        // starts the bend at the edge, so the outer face is at y = 6 + R + T.
        for (position, max_y) in [
            (BendPositionTypes::Legacy, 6.0),
            (BendPositionTypes::StartEdge, 6.5),
        ] {
            let mut body = plate();
            let edge = bottom_edge_at_y6(&body);
            edge_flange(
                &mut body,
                &[(edge, WidthSpan::Full)],
                &flange(position, std::f64::consts::FRAC_PI_2),
            )
            .unwrap();
            body.build().unwrap();
            assert_bounds(&body, [0.0, 0.0, -1.75, 10.0, max_y, 0.25]);
            for e in body.edges() {
                assert_eq!(body.edge_faces(e).len(), 2);
            }
        }
    }

    #[test]
    fn a_zero_angle_flange_runs_the_face_on() {
        let mut body = plate();
        let edge = bottom_edge_at_y6(&body);
        edge_flange(
            &mut body,
            &[(edge, WidthSpan::Full)],
            &flange(BendPositionTypes::StartEdge, 0.0),
        )
        .unwrap();
        body.build().unwrap();
        assert_bounds(&body, [0.0, 0.0, 0.0, 10.0, 8.0, 0.25]);
    }

    #[test]
    fn a_flipped_flange_rises_and_an_opposite_side_edge_rises_too() {
        let mut body = plate();
        let edge = bottom_edge_at_y6(&body);
        let mut geometry = flange(BendPositionTypes::StartEdge, std::f64::consts::FRAC_PI_2);
        geometry.flipped = true;
        edge_flange(&mut body, &[(edge, WidthSpan::Full)], &geometry).unwrap();
        body.build().unwrap();
        assert_bounds(&body, [0.0, 0.0, 0.0, 10.0, 6.5, 2.0]);

        let mut body = plate();
        let top = body
            .find_edge(Point3::new(0.0, 6.0, 0.25), Point3::new(10.0, 6.0, 0.25))
            .unwrap();
        edge_flange(
            &mut body,
            &[(top, WidthSpan::Full)],
            &flange(BendPositionTypes::StartEdge, std::f64::consts::FRAC_PI_2),
        )
        .unwrap();
        body.build().unwrap();
        assert_bounds(&body, [0.0, 0.0, 0.0, 10.0, 6.5, 2.0]);
    }

    #[test]
    fn a_symmetric_flange_covers_the_middle_of_the_edge() {
        let mut body = plate();
        let edge = bottom_edge_at_y6(&body);
        edge_flange(
            &mut body,
            &[(edge, WidthSpan::Symmetric(2.0))],
            &flange(BendPositionTypes::StartEdge, std::f64::consts::FRAC_PI_2),
        )
        .unwrap();
        body.build().unwrap();
        assert_bounds(&body, [0.0, 0.0, -1.75, 10.0, 6.5, 0.25]);
        let flange_face = body
            .find_edge(Point3::new(3.0, 6.5, -1.75), Point3::new(7.0, 6.5, -1.75))
            .or_else(|| {
                body.find_edge(Point3::new(3.0, 6.25, -1.75), Point3::new(7.0, 6.25, -1.75))
            });
        assert!(flange_face.is_some());
        let too_wide = edge_flange(
            &mut plate(),
            &[(edge, WidthSpan::Symmetric(6.0))],
            &flange(BendPositionTypes::StartEdge, std::f64::consts::FRAC_PI_2),
        );
        assert_eq!(
            too_wide.unwrap_err(),
            SheetMetalError::Compute(WIDTH_OUTSIDE_EDGE_MSG)
        );
    }

    #[test]
    fn the_measured_rectangle_gives_a_quarter_centimetre_plate() {
        let mut body =
            base_flange_body(key(), &rectangle(), FlangeOrientations::SideOne, 0.25).unwrap();
        body.build().unwrap();
        let bb = body.bounding_box();
        assert_eq!(
            [bb.min.x, bb.min.y, bb.min.z, bb.max.x, bb.max.y, bb.max.z],
            [0.0, 0.0, 0.0, 10.0, 6.0, 0.25]
        );
    }

    #[test]
    fn side_two_and_centered_move_the_thickness() {
        let mut two =
            base_flange_body(key(), &rectangle(), FlangeOrientations::SideTwo, 0.25).unwrap();
        two.build().unwrap();
        assert_eq!(two.bounding_box().min.z, -0.25);
        assert_eq!(two.bounding_box().max.z, 0.0);
        let mut centered =
            base_flange_body(key(), &rectangle(), FlangeOrientations::Centered, 0.25).unwrap();
        centered.build().unwrap();
        assert_eq!(centered.bounding_box().min.z, -0.125);
        assert_eq!(centered.bounding_box().max.z, 0.125);
    }

    #[test]
    fn a_circle_profile_gives_a_disc() {
        let profile = ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::new(15.0, 3.0, 0.0),
            shape: ProfileShape::Circle {
                center: Point3::new(15.0, 3.0, 0.0),
                radius: 2.0,
            },
        };
        let mut body =
            base_flange_body(key(), &profile, FlangeOrientations::SideOne, 0.25).unwrap();
        body.build().unwrap();
        let bb = body.bounding_box();
        assert!((bb.max.x - 17.0).abs() < 1e-12 && (bb.min.y - 1.0).abs() < 1e-12);
        // Two caps and one cylindrical side with two loops.
        assert_eq!(body.faces().len(), 3);
        let sides = body
            .faces()
            .iter()
            .filter(|&&f| body.face_kind(f) == Some(FaceKind::Side))
            .count();
        assert_eq!(sides, 1);
        assert!((body.volume() - std::f64::consts::PI * 4.0 * 0.25).abs() < 1e-12);
    }
}

// ---------------------------------------------------------------------------
// Corner classification
// ---------------------------------------------------------------------------

/// Why a corner could not be classified.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CornerClassifyError {
    /// An edge does not resolve to a body of the design.
    Unresolved,
    /// An edge is not on a flat face of the sheet, or its face has no partner on the
    /// other side of the sheet: the corner cannot be analysed.
    NoFacePair,
}

/// The flat face an outline edge lies on and the flat face across the sheet from it, or
/// `None` when the edge lies on a bend wall (such an edge forms no corner).
fn corner_face_pair(
    body: &SheetBody,
    edge: EdgeRef,
) -> Result<Option<(FaceRef, FaceRef)>, CornerClassifyError> {
    let faces = body.edge_faces(edge);
    if faces.iter().any(|&f| {
        matches!(
            body.face_kind(f),
            Some(FaceKind::BendInner | FaceKind::BendOuter)
        )
    }) {
        return Ok(None);
    }
    let flat = faces
        .iter()
        .copied()
        .find(|&f| {
            matches!(
                body.face_kind(f),
                Some(FaceKind::Reference | FaceKind::Opposite)
            )
        })
        .ok_or(CornerClassifyError::NoFacePair)?;
    let kind = body
        .face_kind(flat)
        .ok_or(CornerClassifyError::NoFacePair)?;
    let other_kind = if kind == FaceKind::Reference {
        FaceKind::Opposite
    } else {
        FaceKind::Reference
    };
    let pieces = &body
        .face_info(flat)
        .ok_or(CornerClassifyError::NoFacePair)?
        .pieces;
    let across = body
        .faces()
        .into_iter()
        .find(|&f| {
            body.face_kind(f) == Some(other_kind)
                && body
                    .face_info(f)
                    .is_some_and(|info| info.pieces.iter().any(|p| pieces.contains(p)))
        })
        .ok_or(CornerClassifyError::NoFacePair)?;
    Ok(Some((flat, across)))
}

/// The faces of `body` joined to `face` through smooth (tangent) edges, as a shortest
/// path from `from` to `to`; `None` when `to` cannot be reached that way.
fn smooth_path(body: &SheetBody, from: FaceRef, to: FaceRef) -> Option<Vec<FaceRef>> {
    let faces = body.faces();
    let mut links: Vec<Vec<usize>> = vec![Vec::new(); faces.len()];
    for edge in body.edges() {
        if body.edge_kind(edge) != Some(EdgeKind::Tangent) {
            continue;
        }
        let pair = body.edge_faces(edge);
        if let [a, b] = pair[..] {
            let (a, b) = (a.face.index() as usize, b.face.index() as usize);
            links[a].push(b);
            links[b].push(a);
        }
    }
    let start = from.face.index() as usize;
    let goal = to.face.index() as usize;
    let mut previous = vec![usize::MAX; faces.len()];
    let mut seen = vec![false; faces.len()];
    let mut queue = std::collections::VecDeque::from([start]);
    seen[start] = true;
    while let Some(at) = queue.pop_front() {
        if at == goal {
            let mut path = vec![faces[at]];
            let mut step = at;
            while step != start {
                step = previous[step];
                path.push(faces[step]);
            }
            path.reverse();
            return Some(path);
        }
        for &next in &links[at] {
            if !seen[next] {
                seen[next] = true;
                previous[next] = at;
                queue.push_back(next);
            }
        }
    }
    None
}

/// Whether two directions are parallel within the kernel resolution.
fn parallel(a: Vector3, b: Vector3) -> bool {
    let (a, b) = (a.normalized(), b.normalized());
    a.cross(b).length() < cw_math::tolerance::kernel::resabs()
}

/// The axis of a bend wall.
fn bend_axis(body: &SheetBody, face: FaceRef) -> Option<Vector3> {
    match body.face_surface(face)? {
        cw_geom::Surface::Cylinder(cylinder) => Some(cylinder.axis()),
        _ => None,
    }
}

/// The direction of an edge, start to end.
fn edge_direction(body: &SheetBody, edge: EdgeRef) -> Option<Vector3> {
    let (a, b) = body.edge_ends(edge)?;
    Some(b - a)
}

/// Whether a face path alternates flat, bend, flat, … with `bends` bends, and the bend
/// axes it crosses.
fn path_axes(body: &SheetBody, path: &[FaceRef], bends: usize) -> Option<Vec<Vector3>> {
    if path.len() != 2 * bends + 1 {
        return None;
    }
    let mut axes = Vec::with_capacity(bends);
    for (i, &face) in path.iter().enumerate() {
        let kind = body.face_kind(face)?;
        let flat = matches!(kind, FaceKind::Reference | FaceKind::Opposite);
        if (i % 2 == 0) != flat {
            return None;
        }
        if !flat {
            axes.push(bend_axis(body, face)?);
        }
    }
    Some(axes)
}

/// Classifies the corner a corner closure's two edges form (§10.3): two flanges bent off
/// one face about lines that are not parallel form a two-bend corner; three bends about
/// pairwise non-parallel lines, with the two faces between them not parallel, form a
/// three-bend corner; anything else is Undefined. The faces on each side of the sheet
/// are followed separately, from the dominant edge's face to the submissive edge's face
/// through bend walls only.
pub(crate) fn classify_corner(
    bodies: &crate::timeline::BodySet,
    dominant: EdgeRef,
    submissive: EdgeRef,
) -> Result<crate::enums::CornerClosureTypes, CornerClassifyError> {
    use crate::enums::CornerClosureTypes;
    let body = bodies
        .body_of_edge(dominant)
        .ok_or(CornerClassifyError::Unresolved)?;
    if bodies.body_of_edge(submissive).is_none() {
        return Err(CornerClassifyError::Unresolved);
    }
    let Some((dominant_top, dominant_bottom)) = corner_face_pair(body, dominant)? else {
        return Ok(CornerClosureTypes::Undefined);
    };
    if submissive.body() != dominant.body() {
        return Ok(CornerClosureTypes::Undefined);
    }
    let Some((mut submissive_top, mut submissive_bottom)) = corner_face_pair(body, submissive)?
    else {
        return Ok(CornerClosureTypes::Undefined);
    };
    // Match the submissive sides to the dominant ones.
    if smooth_path(body, dominant_top, submissive_bottom).is_some()
        || smooth_path(body, dominant_bottom, submissive_top).is_some()
    {
        std::mem::swap(&mut submissive_top, &mut submissive_bottom);
    }
    let (Some(top), Some(bottom)) = (
        smooth_path(body, dominant_top, submissive_top),
        smooth_path(body, dominant_bottom, submissive_bottom),
    ) else {
        return Ok(CornerClosureTypes::Undefined);
    };
    let (Some(d_dir), Some(s_dir)) = (
        edge_direction(body, dominant),
        edge_direction(body, submissive),
    ) else {
        return Err(CornerClassifyError::NoFacePair);
    };
    let two_bend = |path: &[FaceRef]| {
        path_axes(body, path, 2).is_some_and(|axes| {
            !parallel(axes[0], axes[1]) && !parallel(axes[0], d_dir) && !parallel(axes[1], s_dir)
        })
    };
    if two_bend(&top) && two_bend(&bottom) {
        return Ok(CornerClosureTypes::TwoBend);
    }
    let three_bend = |path: &[FaceRef]| {
        path_axes(body, path, 3).is_some_and(|axes| {
            let normals = (body.face_normal(path[2]), body.face_normal(path[4]));
            !parallel(axes[0], axes[1])
                && !parallel(axes[1], axes[2])
                && !parallel(axes[0], axes[2])
                && !parallel(axes[0], d_dir)
                && !parallel(axes[2], s_dir)
                && match normals {
                    (Some(a), Some(b)) => !parallel(a, b),
                    _ => false,
                }
        })
    };
    if three_bend(&top) && three_bend(&bottom) {
        return Ok(CornerClosureTypes::ThreeBend);
    }
    Ok(CornerClosureTypes::Undefined)
}
