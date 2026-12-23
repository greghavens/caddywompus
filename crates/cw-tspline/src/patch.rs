//! The local patch behind a non-tensor control point's blend: the faces
//! round the extraordinary points near it, grown to whole rings where a
//! vertex is boxed in, with their vertices and edges.

use std::collections::BTreeSet;

use crate::grip_walker::Groups;
use crate::walker::Links;

/// The faces, vertices and edges of a patch, and the faces added to close
/// rings (`filled`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct PatchSets {
    pub faces: BTreeSet<i32>,
    pub vertices: BTreeSet<i32>,
    pub edges: BTreeSet<i32>,
    pub filled: BTreeSet<i32>,
}

/// The faces of a face's loop, link by link from its origin link.
fn face_links(links: &Links<'_>, face: i32) -> Vec<i32> {
    let Some(Some([origin, _])) = links.surface().faces.get(face as usize).copied() else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let mut link = origin;
    loop {
        out.push(link);
        link = links.next(link);
        if link == origin || out.len() > links.surface().links.len() {
            return out;
        }
    }
}

/// How many of a vertex's ring links look onto patch faces, and whether
/// one of its edges has patch faces on both sides.
fn boxed(links: &Links<'_>, w: i32, faces: &BTreeSet<i32>) -> (usize, bool) {
    let mut count = 0;
    let mut both = false;
    for (link, _) in links.ring(w) {
        if faces.contains(&links.face(link)) {
            count += 1;
        }
        let edge = links.edge(link);
        if let Some(Some((first, _))) = links.surface().edges.get(edge as usize).copied() {
            if faces.contains(&links.face(first)) && faces.contains(&links.face(links.opp(first))) {
                both = true;
            }
        }
    }
    (count, both)
}

/// Adds every face round a vertex that the patch lacks, ring order.
fn fill(links: &Links<'_>, w: i32, sets: &mut PatchSets) {
    for (link, _) in links.ring(w) {
        let face = links.face(link);
        if face != -1 && !sets.faces.contains(&face) {
            sets.faces.insert(face);
            sets.filled.insert(face);
        }
    }
}

/// The patch of grip `g`, from the irregular vertices and the others near
/// it (see [`crate::irregular::non_tensor_neighbours`]).
///
/// The faces round every listed vertex come first. Where the grip's vertex
/// is four-way and three of its ring links look onto patch faces, or two
/// with no edge between patch faces, its ring is completed. Then, for each
/// patch face round the grip's vertex, every other corner with exactly two
/// links onto patch faces and no edge between patch faces has its ring
/// completed. The vertices and edges are those of the patch faces.
pub(crate) fn collect(
    groups: &Groups<'_>,
    g: i32,
    irregular: &BTreeSet<i32>,
    other: &BTreeSet<i32>,
) -> PatchSets {
    let links = groups.links();
    let mut sets = PatchSets::default();
    for &v in irregular.iter().chain(other) {
        for (link, _) in links.ring(v) {
            let face = links.face(link);
            if face != -1 {
                sets.faces.insert(face);
            }
        }
    }
    let v = groups.owner(g);
    if links.positions(v) == 4 {
        let (count, both) = boxed(links, v, &sets.faces);
        if count == 3 || (count == 2 && !both) {
            fill(links, v, &mut sets);
        }
    }
    for (link, _) in links.ring(v) {
        let face = links.face(link);
        if face == -1 || !sets.faces.contains(&face) {
            continue;
        }
        for l in face_links(links, face) {
            let w = links.vertex(l);
            if w == v {
                continue;
            }
            let (count, both) = boxed(links, w, &sets.faces);
            if count == 2 && !both {
                fill(links, w, &mut sets);
            }
        }
    }
    let faces: Vec<i32> = sets.faces.iter().copied().collect();
    for face in faces {
        for l in face_links(links, face) {
            sets.vertices.insert(links.vertex(l));
            sets.edges.insert(links.edge(l));
        }
    }
    sets
}
