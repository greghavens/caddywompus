//! Whether a control point's blending function leaves the tensor-product
//! form: the control points near an extraordinary point, or near a face
//! that is not four-sided, take a blend over a local patch instead of a
//! pair of knot vectors. The test gathers the nearby vertices that cause
//! it, irregular ones apart from the others.

use std::collections::BTreeSet;

use crate::face_frame::FaceFrame;
use crate::grip_walker::{Groups, sector_form};
use crate::repair::is_clamp_irregular;
use crate::tsm::VertexDirection;

/// Grip offsets `(s, a, b)` within a vertex's group.
pub(crate) type Offsets = (i32, i32, i32);

fn wrap(x: i32, n: i32) -> i32 {
    if n == 0 { 0 } else { x.rem_euclid(n) }
}

/// One step of grip offsets seen from ring position `p` of a vertex with
/// `n` positions: the offsets are first written in the sector before or at
/// `p`, then moved one grip along `k` (0: across +1, 1: along +1, 2:
/// across −1, 3: along −1) and written back with both counts not negative.
pub(crate) fn step_offsets(o: Offsets, k: u8, p: i32, n: i32) -> Offsets {
    let (mut s, mut a, mut b) = o;
    if wrap(s + 1, n) == p {
        (s, a, b) = (wrap(s + 1, n), b, -a);
    } else if wrap(s - 1, n) == p {
        (s, a, b) = (wrap(s - 1, n), -b, a);
    } else if a == 0 && b == 0 {
        s = p;
    }
    match k {
        0 => b += 1,
        1 => a += 1,
        2 => b -= 1,
        3 => a -= 1,
        _ => {}
    }
    if a < 0 {
        (s, a, b) = (wrap(s + 1, n), b, -a);
    }
    if b < 0 {
        (s, a, b) = (wrap(s - 1, n), -b, a);
    }
    (s, a, b)
}

/// The grip at offsets, written in sector form first; `-1` for none.
fn grip_at_offsets(groups: &Groups<'_>, v: i32, o: Offsets) -> i32 {
    let n = groups.links().positions(v);
    let (s, a, b) = sector_form(o.0, o.1, o.2, n);
    groups.grip_at(v, s, a, b)
}

/// Whether a grip is its owner's position grip.
fn is_position_grip(groups: &Groups<'_>, g: i32) -> bool {
    let owner = groups.owner(g);
    owner != -1 && groups.position_grip(owner) == g
}

/// The number of sides of a face, `None` for no face.
fn sides(groups: &Groups<'_>, face: i32) -> Option<i64> {
    if face == -1 {
        return None;
    }
    FaceFrame::new(groups.links().surface(), face as usize).map(|f| f.sides)
}

/// Whether a face has a corner at a vertex.
fn face_has_vertex(groups: &Groups<'_>, face: i32, v: i32) -> bool {
    let links = groups.links();
    let Some(Some([origin, _])) = links.surface().faces.get(face as usize).copied() else {
        return false;
    };
    let mut link = origin;
    loop {
        if links.vertex(link) == v {
            return true;
        }
        link = links.next(link);
        if link == origin {
            return false;
        }
    }
}

/// Whether a vertex touches a face that is not four-sided and does not
/// have `v` as a corner.
fn touches_foreign_polygon(groups: &Groups<'_>, w: i32, v: i32) -> bool {
    let links = groups.links();
    links.ring(w).into_iter().any(|(l, _)| {
        let face = links.face(l);
        sides(groups, face).is_some_and(|n| n != 4) && !face_has_vertex(groups, face, v)
    })
}

/// Sorts a vertex into the irregular set or, when `other` holds, the other
/// set.
fn sort_vertex(
    groups: &Groups<'_>,
    w: i32,
    other: bool,
    irregular: &mut BTreeSet<i32>,
    rest: &mut BTreeSet<i32>,
) {
    if is_clamp_irregular(groups, w) {
        irregular.insert(w);
    } else if other {
        rest.insert(w);
    }
}

/// The vertices that take grip `g` out of the tensor-product form:
/// `(irregular, other)`. The grip is non-tensor when either is non-empty.
///
/// The grip's own vertex counts when it is irregular. Then round the
/// vertex's ring, link by link at ring position `p`:
///
/// * Where `g` is at the end of line `p` or beside that end (or the vertex
///   has no extra grips), the vertex at the far end of the link's edge
///   counts, unless it has extra grips along that edge: when it is
///   irregular, or touches a polygon that does not have the grip's vertex
///   as a corner.
/// * When the link looks onto a polygon and `g` is the far corner grip of
///   sector `p` or next to it, every corner of the polygon counts.
/// * When the link looks onto a quad and `g` is that far corner (or the
///   vertex has no extra grips), the quad's diagonal corner counts, unless
///   it has extra grips, on the same terms as the edge's far end.
pub(crate) fn non_tensor_neighbours(
    groups: &Groups<'_>,
    g: i32,
) -> Option<(BTreeSet<i32>, BTreeSet<i32>)> {
    let links = groups.links();
    let v = groups.owner(g);
    if v == -1 || links.vertex_record(v).1 == VertexDirection::Invalid {
        return None;
    }
    let mut irregular = BTreeSet::new();
    let mut rest = BTreeSet::new();
    if is_clamp_irregular(groups, v) {
        irregular.insert(v);
    }
    let n = links.positions(v);
    let grouped = groups.has_group(v);
    for (link, p) in links.ring(v) {
        // The end of line p and the grips beside it.
        let far: Offsets = if grouped {
            (p, groups.line_count(v, p) - 1, 0)
        } else {
            (0, 0, 0)
        };
        let before = step_offsets(far, 2, p, n);
        let after = step_offsets(far, 0, p, n);
        let end = if grouped {
            groups.grip_at(v, p, groups.line_count(v, p) - 1, 0)
        } else {
            groups.position_grip(v)
        };
        let at_before = if groups.grip_exists(v, before.0, before.1, before.2) {
            groups.grip_at(v, before.0, before.1, before.2)
        } else {
            -1
        };
        let at_after = if groups.grip_exists(v, after.0, after.1, after.2) {
            groups.grip_at(v, after.0, after.1, after.2)
        } else {
            -1
        };
        if !grouped || end == g || at_before == g || at_after == g {
            let edge = links.edge(link);
            let w = links.edge_other_end(edge, v);
            let blocked = groups.has_group(w) && {
                let back = links
                    .ring(w)
                    .into_iter()
                    .find(|&(l, _)| links.edge(l) == edge)
                    .map_or(0, |(_, q)| q);
                let last = groups.grip_at(w, back, groups.line_count(w, back) - 1, 0);
                !is_position_grip(groups, last)
            };
            if !blocked {
                let foreign = touches_foreign_polygon(groups, w, v);
                sort_vertex(groups, w, foreign, &mut irregular, &mut rest);
            }
        }
        let face = links.face(link);
        let Some(count) = sides(groups, face) else {
            continue;
        };
        if count != 4 {
            let corner = groups.grip_at(
                v,
                p,
                groups.line_count(v, p) - 1,
                groups.cross_count(v, p) - 1,
            );
            let mut near = [corner, -1, -1, -1];
            if grouped {
                let o = groups.offsets_of(corner);
                let o = sector_form(o.0, o.1, o.2, n);
                let inward = sector_form_of(step_offsets(o, 3, p, n), n);
                let down = sector_form_of(step_offsets(o, 2, p, n), n);
                near[1] = grip_at_offsets(groups, v, inward);
                near[2] = grip_at_offsets(groups, v, down);
                if near[1] != -1 && near[2] != -1 {
                    near[3] = grip_at_offsets(groups, v, step_offsets(inward, 2, p, n));
                }
            }
            if near.contains(&g) {
                let Some(Some([origin, _])) = links.surface().faces.get(face as usize).copied()
                else {
                    continue;
                };
                let mut l = origin;
                loop {
                    let w = links.vertex(l);
                    sort_vertex(groups, w, true, &mut irregular, &mut rest);
                    l = links.next(l);
                    if l == origin {
                        break;
                    }
                }
            }
            continue;
        }
        if grouped {
            let corner = groups.grip_at(
                v,
                p,
                groups.line_count(v, p) - 1,
                groups.cross_count(v, p) - 1,
            );
            if corner != g {
                continue;
            }
        }
        let x = links.vertex(links.next(links.next(link)));
        if groups.has_group(x) {
            continue;
        }
        let foreign = touches_foreign_polygon(groups, x, v);
        sort_vertex(groups, x, foreign, &mut irregular, &mut rest);
    }
    if irregular.is_empty() && rest.is_empty() {
        None
    } else {
        Some((irregular, rest))
    }
}

/// Offsets in sector form.
fn sector_form_of(o: Offsets, n: i32) -> Offsets {
    sector_form(o.0, o.1, o.2, n)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::creation::{PlaneInput, build_box_cage, build_plane_cage};
    use crate::tsm::{TsmSurface, encode_cage};
    use cw_math::{Point3, Vector3};

    fn grips(surface: &TsmSurface) -> Vec<i32> {
        (0..surface.grips.len() as i32)
            .filter(|&g| surface.grips[g as usize].is_some())
            .collect()
    }

    #[test]
    fn offsets_step_round_the_sectors() {
        // Along the line of position 1 from the vertex, then back past it.
        assert_eq!(step_offsets((0, 0, 0), 1, 1, 4), (1, 1, 0));
        assert_eq!(step_offsets((1, 1, 0), 3, 1, 4), (1, 0, 0));
        assert_eq!(step_offsets((1, 0, 0), 3, 1, 4), (2, 0, 1));
        // Across: below the line is the sector before.
        assert_eq!(step_offsets((1, 1, 0), 2, 1, 4), (0, 1, 1));
        assert_eq!(step_offsets((1, 1, 0), 0, 1, 4), (1, 1, 1));
    }

    #[test]
    fn a_clamped_plane_stays_tensor() {
        let mut input = PlaneInput::new(
            Some(Point3::ORIGIN),
            Some(Vector3::X),
            Some(Vector3::Y),
            3.0,
            3.0,
        )
        .unwrap();
        input.x_face_count = 3;
        input.y_face_count = 3;
        let surface = encode_cage(&build_plane_cage(&input), &TsmSurface::new());
        let groups = Groups::new(&surface);
        for g in grips(&surface) {
            assert_eq!(non_tensor_neighbours(&groups, g), None, "grip {g}");
        }
    }

    #[test]
    fn box_corners_are_irregular_and_far_points_are_not() {
        let cage = build_box_cage([4, 4, 4], Point3::ORIGIN, Point3::new(4.0, 4.0, 4.0));
        let surface = encode_cage(&cage, &TsmSurface::new());
        let groups = Groups::new(&surface);
        let links = groups.links();
        let at = |x: f64, y: f64, z: f64| {
            cage.vertices()
                .find(|v| (v.position() - Point3::new(x, y, z)).length() < 1e-9)
                .map(|v| v.record() as i32)
                .unwrap()
        };
        let corner = at(0.0, 0.0, 0.0);
        let (irregular, _) =
            non_tensor_neighbours(&groups, groups.position_grip(corner)).expect("non-tensor");
        assert!(irregular.contains(&corner));
        assert_eq!(links.positions(corner), 3);
        let next_to = at(1.0, 1.0, 0.0);
        let (irregular, _) =
            non_tensor_neighbours(&groups, groups.position_grip(next_to)).expect("non-tensor");
        assert!(irregular.contains(&corner));
        let centre = at(2.0, 2.0, 0.0);
        assert_eq!(
            non_tensor_neighbours(&groups, groups.position_grip(centre)),
            None
        );
    }
}
