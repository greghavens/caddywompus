//! The corner geometry of the sheet-metal fillet and chamfer: a thickness edge is a
//! corner of the sheet's flat outline (or of a hole), so rounding or cutting it is a 2D
//! operation on the panel that owns the corner, carried through the whole thickness.

use std::f64::consts::TAU;

use crate::body::{EPS, EdgeKind, EdgeRef, P2, Piece, Seg, SheetBody};
use crate::error::{SheetMetalError, failure};

use super::TreatmentKind;

/// Where a thickness edge sits in the flat region: the corner `q` of loop `lp` of panel
/// `piece`, between loop segment `k` (which ends at `q`) and the next one.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Corner {
    piece: usize,
    lp: usize,
    k: usize,
    q: P2,
    /// How far the corner may be cut back along the incoming and the outgoing segment
    /// before the cut leaves the corner's own outline edge.
    room: [f64; 2],
    /// Whether the outline edge on that side ends at a bend.
    bend_beyond: [bool; 2],
}

/// The cut at one corner: where it meets the incoming and the outgoing segment, and the
/// segment that replaces the corner.
#[derive(Clone, Copy, Debug)]
struct Cut {
    corner: Corner,
    from: P2,
    to: P2,
    seg: Seg,
}

fn too_near_bend(kind: TreatmentKind) -> SheetMetalError {
    SheetMetalError::Compute(match kind {
        TreatmentKind::Fillet => failure::FILLET_TOO_NEAR_BEND,
        TreatmentKind::Chamfer => failure::CHAMFER_TOO_NEAR_BEND,
    })
}

fn junction(kind: TreatmentKind) -> SheetMetalError {
    SheetMetalError::Compute(match kind {
        TreatmentKind::Fillet => failure::FILLET_JUNCTION_NOT_BUILT,
        TreatmentKind::Chamfer => failure::CHAMFER_JUNCTION_NOT_BUILT,
    })
}

fn lost() -> SheetMetalError {
    SheetMetalError::Compute(failure::EDGE_TREATMENT_EDGE_LOST)
}

/// Whether `p` lies on the outline of a bend zone of the body.
fn on_zone(body: &SheetBody, p: P2) -> bool {
    body.pieces.iter().any(|piece| match piece {
        Piece::Zone(zone) => zone.boundary().iter().any(|seg| seg.nearest(p).near(p)),
        Piece::Panel(_) => false,
    })
}

/// The corner a thickness edge stands on.
fn corner_of(
    body: &SheetBody,
    edge: EdgeRef,
    kind: TreatmentKind,
) -> Result<Corner, SheetMetalError> {
    if body.edge_kind(edge) != Some(EdgeKind::Thickness) {
        return Err(lost());
    }
    let (a, b) = body.edge_ends(edge).ok_or_else(lost)?;
    // The reference-side outline edges that meet the thickness edge's foot.
    let mut meeting = Vec::new();
    let mut foot = None;
    for other in body.edges() {
        if body.edge_kind(other) != Some(EdgeKind::ReferenceOutline) {
            continue;
        }
        let Some(info) = body.edge_info(other) else {
            continue;
        };
        let Some(flat) = info.flat else {
            continue;
        };
        let (s, e) = body.edge_ends(other).ok_or_else(lost)?;
        for end in [a, b] {
            let at_start = (s - end).length() <= EPS * 10.0;
            let at_end = (e - end).length() <= EPS * 10.0;
            if at_start || at_end {
                foot = Some(end);
                let q = if at_start {
                    flat.seg.start()
                } else {
                    flat.seg.end()
                };
                let far = if at_start {
                    flat.seg.end()
                } else {
                    flat.seg.start()
                };
                meeting.push((flat.piece, q, far, flat.seg.length()));
            }
        }
    }
    let _ = foot.ok_or_else(lost)?;
    let [
        (piece, q, far_one, len_one),
        (piece_two, _, far_two, len_two),
    ] = meeting[..]
    else {
        return Err(lost());
    };
    if piece != piece_two || !matches!(body.pieces[piece], Piece::Panel(_)) {
        return Err(too_near_bend(kind));
    }
    let Piece::Panel(panel) = &body.pieces[piece] else {
        return Err(too_near_bend(kind));
    };
    for (lp, segs) in panel.loops.iter().enumerate() {
        let n = segs.len();
        for k in 0..n {
            if segs[k].end().near(q) && segs[(k + 1) % n].start().near(q) {
                // Order the two outline edges as incoming (along segment k) and outgoing.
                let incoming = segs[k].nearest(far_one).near(far_one);
                let (room, far) = if incoming {
                    ([len_one, len_two], [far_one, far_two])
                } else {
                    ([len_two, len_one], [far_two, far_one])
                };
                return Ok(Corner {
                    piece,
                    lp,
                    k,
                    q,
                    room,
                    bend_beyond: [on_zone(body, far[0]), on_zone(body, far[1])],
                });
            }
        }
    }
    Err(lost())
}

/// The signed turn from direction `a` to direction `b` (radians, positive to the left).
fn turn(a: P2, b: P2) -> f64 {
    a.cross(b).atan2(a.dot(b))
}

/// A segment's carrier: a line through a point with a direction, or a circle.
#[derive(Clone, Copy, Debug)]
enum Carrier {
    Line { p: P2, d: P2 },
    Circle { c: P2, r: f64 },
}

fn carrier(seg: &Seg) -> Carrier {
    match *seg {
        Seg::Line { a, b } => Carrier::Line {
            p: a,
            d: b.sub(a).unit(),
        },
        Seg::Arc { c, r, .. } => Carrier::Circle { c, r },
    }
}

/// The carrier moved `offset` to the left of the segment's direction of travel.
fn offset_carrier(seg: &Seg, offset: f64) -> Carrier {
    match *seg {
        Seg::Line { a, b } => {
            let d = b.sub(a).unit();
            Carrier::Line {
                p: a.add(d.left().scale(offset)),
                d,
            }
        }
        // Travelling counter-clockwise the centre is on the left.
        Seg::Arc { c, r, sweep, .. } => Carrier::Circle {
            c,
            r: if sweep >= 0.0 { r - offset } else { r + offset },
        },
    }
}

/// The points two carriers share.
fn meet(one: Carrier, two: Carrier) -> Vec<P2> {
    match (one, two) {
        (Carrier::Line { p, d }, Carrier::Line { p: q, d: e }) => {
            let den = d.cross(e);
            if den.abs() < 1e-14 {
                return Vec::new();
            }
            let t = q.sub(p).cross(e) / den;
            vec![p.add(d.scale(t))]
        }
        (Carrier::Line { p, d }, Carrier::Circle { c, r })
        | (Carrier::Circle { c, r }, Carrier::Line { p, d }) => {
            // |p + t d - c| = r
            let f = p.sub(c);
            let b = f.dot(d);
            let disc = b * b - (f.dot(f) - r * r);
            if disc < 0.0 || r < 0.0 {
                return Vec::new();
            }
            let s = disc.sqrt();
            vec![p.add(d.scale(-b - s)), p.add(d.scale(-b + s))]
        }
        (Carrier::Circle { c, r }, Carrier::Circle { c: e, r: s }) => {
            let v = e.sub(c);
            let dist = v.len();
            if dist < 1e-14 || r < 0.0 || s < 0.0 || dist > r + s || dist < (r - s).abs() {
                return Vec::new();
            }
            let along = (r * r - s * s + dist * dist) / (2.0 * dist);
            let h = (r * r - along * along).max(0.0).sqrt();
            let u = v.scale(1.0 / dist);
            let m = c.add(u.scale(along));
            vec![m.add(u.left().scale(h)), m.add(u.left().scale(-h))]
        }
    }
}

/// The foot of `p` on a carrier.
fn foot(carrier: Carrier, p: P2) -> P2 {
    match carrier {
        Carrier::Line { p: a, d } => a.add(d.scale(p.sub(a).dot(d))),
        Carrier::Circle { c, r } => c.add(p.sub(c).unit().scale(r)),
    }
}

/// How far `p` lies from the corner `q` along segment `seg`, measured along the segment
/// (the segment runs into `q` when `into` is true and out of it otherwise); `None` when
/// `p` is not on the segment's side of `q`.
fn distance_along(seg: &Seg, q: P2, p: P2, into: bool) -> Option<f64> {
    match *seg {
        Seg::Line { a, b } => {
            let d = b.sub(a).unit();
            let s = p.sub(q).dot(d);
            let s = if into { -s } else { s };
            (s > -EPS).then_some(s.max(0.0))
        }
        Seg::Arc { c, r, sweep, .. } => {
            let aq = q.sub(c).y.atan2(q.sub(c).x);
            let ap = p.sub(c).y.atan2(p.sub(c).x);
            // The angle from q to p in the direction away from the corner along the arc.
            let away = if into {
                -sweep.signum()
            } else {
                sweep.signum()
            };
            let delta = ((ap - aq) * away).rem_euclid(TAU);
            (delta < sweep.abs() + 1e-9).then_some(r * delta)
        }
    }
}

/// The point at distance `s` from `q` along `seg`, away from the corner.
fn point_along(seg: &Seg, q: P2, s: f64, into: bool) -> P2 {
    match *seg {
        Seg::Line { a, b } => {
            let d = b.sub(a).unit();
            q.add(d.scale(if into { -s } else { s }))
        }
        Seg::Arc { c, r, sweep, .. } => {
            let aq = q.sub(c).y.atan2(q.sub(c).x);
            let away = if into {
                -sweep.signum()
            } else {
                sweep.signum()
            };
            c.add(P2::polar(aq + away * s / r).scale(r))
        }
    }
}

/// The point of `seg` at straight-line distance `d` from the corner `q`, nearest to it
/// along the segment.
fn point_at_chord(seg: &Seg, q: P2, d: f64, into: bool) -> Option<P2> {
    match *seg {
        Seg::Line { .. } => Some(point_along(seg, q, d, into)),
        Seg::Arc { c, r, .. } => {
            let candidates = meet(Carrier::Circle { c, r }, Carrier::Circle { c: q, r: d });
            candidates
                .into_iter()
                .filter_map(|p| distance_along(seg, q, p, into).map(|s| (s, p)))
                .min_by(|x, y| x.0.total_cmp(&y.0))
                .map(|(_, p)| p)
        }
    }
}

/// The cut a fillet of radius `r` makes at `corner`.
fn fillet_cut(segs: &[Seg], corner: Corner, r: f64) -> Option<Cut> {
    let n = segs.len();
    let one = &segs[corner.k];
    let two = &segs[(corner.k + 1) % n];
    let q = corner.q;
    let bend = turn(one.tangent(1.0), two.tangent(0.0));
    if bend.abs() < 1e-9 {
        return None;
    }
    // The ball rolls on the side the outline turns toward.
    let side = bend.signum();
    let centres = meet(offset_carrier(one, side * r), offset_carrier(two, side * r));
    let mut best: Option<(f64, Cut)> = None;
    for centre in centres {
        let from = foot(carrier(one), centre);
        let to = foot(carrier(two), centre);
        let (Some(s1), Some(s2)) = (
            distance_along(one, q, from, true),
            distance_along(two, q, to, false),
        ) else {
            continue;
        };
        let start = from.sub(centre).y.atan2(from.sub(centre).x);
        let end = to.sub(centre).y.atan2(to.sub(centre).x);
        let sweep = if side > 0.0 {
            (end - start).rem_euclid(TAU)
        } else {
            -(start - end).rem_euclid(TAU)
        };
        let cut = Cut {
            corner,
            from,
            to,
            seg: Seg::Arc {
                c: centre,
                r,
                start,
                sweep,
            },
        };
        let size = s1 + s2;
        if best.as_ref().is_none_or(|(b, _)| size < *b) {
            best = Some((size, cut));
        }
    }
    best.map(|(_, cut)| cut)
}

/// The cut an equal-distance chamfer of `d` makes at `corner`.
fn chamfer_cut(segs: &[Seg], corner: Corner, d: f64) -> Option<Cut> {
    let n = segs.len();
    let one = &segs[corner.k];
    let two = &segs[(corner.k + 1) % n];
    let from = point_at_chord(one, corner.q, d, true)?;
    let to = point_at_chord(two, corner.q, d, false)?;
    Some(Cut {
        corner,
        from,
        to,
        seg: Seg::Line { a: from, b: to },
    })
}

/// `seg` cut down to run from `from` to `to` (both on the segment).
fn trimmed(seg: &Seg, from: P2, to: P2) -> Seg {
    match *seg {
        Seg::Line { .. } => Seg::Line { a: from, b: to },
        Seg::Arc { c, r, sweep, .. } => {
            let start = from.sub(c).y.atan2(from.sub(c).x);
            let end = to.sub(c).y.atan2(to.sub(c).x);
            let mut delta = if sweep >= 0.0 {
                (end - start).rem_euclid(TAU)
            } else {
                -(start - end).rem_euclid(TAU)
            };
            if delta.abs() < 1e-12 && sweep.abs() > TAU - 1e-9 {
                delta = sweep;
            }
            Seg::Arc {
                c,
                r,
                start,
                sweep: delta,
            }
        }
    }
}

/// Rounds (fillet) or cuts (chamfer) every listed thickness edge of `body`, each with its
/// own size. Every corner is found on the body as it was before the feature, so the
/// edges may be listed in any order.
///
/// # Errors
/// [`failure::EDGE_TREATMENT_EDGE_LOST`] when an edge is no longer a thickness edge of the
/// body; the too-near-bend failure of the kind when a corner is at a bend or its cut runs
/// into one; the junction failure when a cut leaves its corner's outline edges or two
/// cuts on one segment overlap.
pub(super) fn treat_corners(
    body: &mut SheetBody,
    corners: &[(EdgeRef, f64)],
    kind: TreatmentKind,
) -> Result<(), SheetMetalError> {
    if body.is_explicit() {
        return Err(junction(kind));
    }
    let mut cuts: Vec<Cut> = Vec::new();
    for &(edge, size) in corners {
        let corner = corner_of(body, edge, kind)?;
        if cuts.iter().any(|cut| {
            cut.corner.piece == corner.piece
                && cut.corner.lp == corner.lp
                && cut.corner.k == corner.k
        }) {
            // The same edge listed twice is treated once, with its first size.
            continue;
        }
        let Piece::Panel(panel) = &body.pieces[corner.piece] else {
            return Err(too_near_bend(kind));
        };
        let segs = &panel.loops[corner.lp];
        let cut = match kind {
            TreatmentKind::Fillet => fillet_cut(segs, corner, size),
            TreatmentKind::Chamfer => chamfer_cut(segs, corner, size),
        }
        .ok_or_else(|| junction(kind))?;
        let n = segs.len();
        let used = [
            distance_along(&segs[corner.k], corner.q, cut.from, true)
                .ok_or_else(|| junction(kind))?,
            distance_along(&segs[(corner.k + 1) % n], corner.q, cut.to, false)
                .ok_or_else(|| junction(kind))?,
        ];
        for side in 0..2 {
            if used[side] > corner.room[side] + EPS {
                return Err(if corner.bend_beyond[side] {
                    too_near_bend(kind)
                } else {
                    junction(kind)
                });
            }
        }
        cuts.push(cut);
    }
    // Rebuild every loop that holds a cut.
    let mut touched: Vec<(usize, usize)> = cuts
        .iter()
        .map(|cut| (cut.corner.piece, cut.corner.lp))
        .collect();
    touched.sort_unstable();
    touched.dedup();
    for (piece, lp) in touched {
        let Piece::Panel(panel) = &mut body.pieces[piece] else {
            continue;
        };
        let segs = panel.loops[lp].clone();
        let n = segs.len();
        let at = |k: usize| {
            cuts.iter()
                .find(|cut| cut.corner.piece == piece && cut.corner.lp == lp && cut.corner.k == k)
        };
        let mut rebuilt = Vec::with_capacity(n * 2);
        for (k, seg) in segs.iter().enumerate() {
            // A cut at the corner before this segment moves its start; one at its end moves
            // its end.
            let start = at((k + n - 1) % n).map_or(seg.start(), |cut| cut.to);
            let end = at(k).map_or(seg.end(), |cut| cut.from);
            let (Some(s_from), Some(s_to)) = (
                distance_along(seg, seg.start(), start, false),
                distance_along(seg, seg.start(), end, false),
            ) else {
                return Err(junction(kind));
            };
            if s_to < s_from - EPS {
                return Err(junction(kind));
            }
            if s_to - s_from > EPS {
                rebuilt.push(trimmed(seg, start, end));
            }
            if let Some(cut) = at(k) {
                rebuilt.push(cut.seg);
            }
        }
        panel.loops[lp] = rebuilt;
    }
    body.invalidate();
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line_arc_corners_use_chord_setbacks_and_tangent_fillets() {
        let q = P2::new(6., 0.);
        let corner = Corner {
            piece: 0,
            lp: 0,
            k: 0,
            q,
            room: [6., 4.],
            bend_beyond: [false; 2],
        };
        for (sign, center_x, end_x, end_y) in [
            (1., 5.8228756555, 6.1535945694, 0.125),
            (-1., 4.9019237886, 5.3349364905, 0.75),
        ] {
            let c = P2::new(6. - 1.5 * sign, 2.);
            let v = q.sub(c);
            let segs = [
                Seg::Line {
                    a: P2::new(0., 0.),
                    b: q,
                },
                Seg::Arc {
                    c,
                    r: 2.5,
                    start: v.y.atan2(v.x),
                    sweep: sign * 2. * (2_f64 / 1.5).atan(),
                },
            ];
            let chamfer = chamfer_cut(&segs, corner, 0.5).unwrap();
            assert!(chamfer.from.near(P2::new(5.5, 0.)));
            assert!((chamfer.to.sub(q).len() - 0.5).abs() < 1e-10);
            assert!(
                chamfer
                    .to
                    .near(P2::new(6. + sign * 0.3679949748, 0.3384962311))
            );
            let fillet = fillet_cut(&segs, corner, 0.5).unwrap();
            let Seg::Arc { c, .. } = fillet.seg else {
                panic!()
            };
            assert!(c.near(P2::new(center_x, 0.5)));
            assert!(fillet.to.near(P2::new(end_x, end_y)));
        }
    }
}
