//! The OBJ reader (§7.1 step 6).
//!
//! Settled native behavior reproduced:
//!
//! - `v` lines add vertices; `vn` lines add vertex normals; `vt` lines add
//!   texture coordinates; `f` lines add faces referencing them with the
//!   `v`, `v/vt`, `v/vt/vn` or `v//vn` forms; **negative indices count from the
//!   end** of their list (1-based, standard OBJ);
//! - one `o`/`g` statement starts a new group, which becomes one [`MeshBody`]:
//!   **a multi-object OBJ can produce several bodies**; data before the first
//!   group forms an implicit leading group;
//! - the parser accepts the common forms (faces, groups, comments); malformed
//!   data is skipped per statement — the settled permissive behavior for
//!   unparseable lines is UNCERTAIN (error text, §12 item 01);
//! - every body gets the full imported mesh; the file's coordinates are
//!   unitless and scaled into cm by the caller.
//!
//! The settled native parser internals are recorded in the registry (cw-mesh
//! r1 fix relocation C7-C10).

use crate::MeshError;
use crate::body::MeshBody;
use crate::mesh_data::{PolygonFace, PolygonMesh};

/// Reads OBJ bytes, producing one [`MeshBody`] per group (an object file with
/// no group produces one body).
///
/// # Errors
/// Code 2 for any parse failure that prevents body construction.
pub fn read(bytes: &[u8], cm_per_unit: f64) -> Result<Vec<MeshBody>, MeshError> {
    let text = std::str::from_utf8(bytes)
        .map_err(|e| MeshError::internal(format!("obj: invalid UTF-8: {e}")))?;

    // Accumulated lists for the whole file (indices are file-global in the
    // settled native behavior).
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut normals: Vec<[f32; 3]> = Vec::new();
    // Faces collected per group; the group name is the body name.
    let mut groups: Vec<(String, Vec<PolygonFace>)> = Vec::new();
    let mut current: Vec<PolygonFace> = Vec::new();
    let mut current_name = String::new();

    for line in text.lines() {
        let mut tokens = line.split_ascii_whitespace().peekable();
        let Some(keyword) = tokens.next() else {
            continue;
        };
        match keyword {
            "v" => {
                let v: Vec<f32> = tokens.filter_map(|t| t.parse().ok()).collect();
                if v.len() >= 3 {
                    positions.push([v[0], v[1], v[2]]);
                }
            }
            "vn" => {
                // Vertex normals: the form is accepted; a PolygonMesh normal is
                // per node (§9.5) while an OBJ normal is per face corner, so
                // the list is collected for the settled form check but not
                // stored (registry C8).
                let v: Vec<f32> = tokens.filter_map(|t| t.parse().ok()).collect();
                if v.len() >= 3 {
                    normals.push([v[0], v[1], v[2]]);
                }
            }
            "vt" => {
                // Texture coordinates: the form is accepted, but on a fresh
                // import the file's vt lines never reach the geometry (the
                // texture-array feed — UNCERTAIN.md item 13); the pairs are
                // parsed for validation and dropped (item 13, resolved).
                let v: Vec<f32> = tokens.filter_map(|t| t.parse().ok()).collect();
                let _ = !v.is_empty();
            }
            "f" => {
                if let Some(face) = parse_face(&mut tokens, &positions, &normals) {
                    current.push(face);
                }
            }
            "o" | "g" => {
                // Start a new group: flush the current one.
                if !current.is_empty() {
                    groups.push((
                        std::mem::take(&mut current_name),
                        std::mem::take(&mut current),
                    ));
                }
                current_name = tokens.next().unwrap_or("").to_string();
            }
            "l" | "p" => {
                // Lines and patches: modelled as polygons with the referenced
                // vertices (settled native behavior: n-gon data survives import).
                if let Some(face) = parse_face(&mut tokens, &positions, &normals) {
                    current.push(face);
                }
            }
            _ => {} // comments and other statements skipped.
        }
    }
    // Flush the final group.
    if !current.is_empty() {
        groups.push((std::mem::take(&mut current_name), current));
    }
    // No groups at all: one implicit body over everything.
    if groups.is_empty() && !positions.is_empty() {
        groups.push((String::new(), Vec::new()));
    }

    let mut bodies = Vec::with_capacity(groups.len());
    for (name, faces) in groups {
        // Each group reuses the file-global lists; its faces index into them.
        let mut mesh = PolygonMesh::new();
        for p in &positions {
            let scaled = [
                (f64::from(p[0]) * cm_per_unit) as f32,
                (f64::from(p[1]) * cm_per_unit) as f32,
                (f64::from(p[2]) * cm_per_unit) as f32,
            ];
            mesh.add_node(scaled);
        }
        for face in faces {
            mesh.add_face(face);
        }
        // Named groups keep their `o`/`g` name verbatim; an unnamed group falls
        // back to this fixed default. The native names an unnamed group with a
        // "Mesh."-prefixed string whose exact derivation is not cleanly
        // recoverable from the decompiled parse+emit body, so this
        // filename-agnostic constant is a recorded divergence (registry C9).
        let mut body = MeshBody::new(if name.is_empty() {
            "MeshBody".to_string()
        } else {
            name
        });
        *body.mesh_mut() = mesh;
        bodies.push(body);
    }
    if bodies.is_empty() {
        return Err(MeshError::internal(
            "obj: file contains no geometry (no vertices)",
        ));
    }
    Ok(bodies)
}

/// Parses one `f`/`l`/`p` statement: `v`, `v/vt`, `v/vt/vn` or `v//vn` forms;
/// three or more references become a face (three a triangle, four a quad, more
/// an n-gon); a reference with too few parts is skipped (the whole face then
/// fails). Texture references are parsed and discarded, never validated and
/// never stored — the geometry carries no texture coordinates on this path
/// (UNCERTAIN-80), so a malformed texture reference does not fail the face.
/// A normal reference that fails validation — a non-numeric token or an
/// out-of-range index against the collected `vn` list — fails the whole face
/// while parsing continues (the settled native disposition: the offending
/// face is skipped, registry E1).
fn parse_face<'a, I>(
    tokens: &mut std::iter::Peekable<I>,
    positions: &[[f32; 3]],
    normals: &[[f32; 3]],
) -> Option<PolygonFace>
where
    I: Iterator<Item = &'a str>,
{
    let mut indices: Vec<usize> = Vec::new();
    for token in tokens {
        let parts: Vec<&str> = token.split('/').collect();
        let pos: i64 = parts.first().and_then(|p| p.parse().ok())?;
        let resolved = resolve(pos, positions.len())?;
        let _ = parts.get(1).and_then(|p| p.parse::<i64>().ok());
        if let Some(n) = parts.get(2) {
            let n: i64 = n.parse().ok()?;
            let _ = resolve(n, normals.len())?;
        }
        indices.push(resolved);
    }
    face_from_indices(indices)
}

/// One `f`/`l`/`p` reference: a positive index counts from the start, a
/// negative index from the end (1-based lists); out-of-range references fail.
/// The negative branch compares `index >= -count`: `-count` cannot overflow
/// for count ≥ 0, whereas negating `index` would overflow at `i64::MIN` in
/// checked builds (the face must be skipped, not panic).
fn resolve(index: i64, count: usize) -> Option<usize> {
    let count = count as i64;
    if index > 0 && index <= count {
        Some((index - 1) as usize)
    } else if index < 0 && index >= -count {
        Some((count + index) as usize)
    } else {
        None
    }
}

/// Builds the face from resolved indices: three a triangle, four a quad, more
/// than four an n-gon; fewer than three cannot form a face.
fn face_from_indices(indices: Vec<usize>) -> Option<PolygonFace> {
    let i: Vec<i32> = indices.iter().map(|i| *i as i32).collect();
    match i.len() {
        3 => Some(PolygonFace::Triangle([i[0], i[1], i[2]])),
        4 => Some(PolygonFace::Quad([i[0], i[1], i[2], i[3]])),
        n if n > 4 => Some(PolygonFace::Ngon(i)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// §7.1 step 6: one triangle, one body.
    #[test]
    fn single_triangle() {
        let obj = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n".to_vec();
        let bodies = read(&obj, 1.0).expect("read");
        assert_eq!(bodies.len(), 1);
        assert_eq!(bodies[0].mesh().node_count(), 3);
        assert_eq!(bodies[0].mesh().triangle_count(), 1);
    }

    /// §7.1 step 6: an `o`/`g` statement starts a new body; a multi-object OBJ
    /// produces several bodies.
    #[test]
    fn multi_object_produces_several_bodies() {
        let obj =
            b"o one\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\ng two\nv 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 1 0\nf 1 2 3 4\n"
                .to_vec();
        let bodies = read(&obj, 1.0).expect("read");
        assert_eq!(bodies.len(), 2);
        assert_eq!(bodies[0].name(), "one");
        assert_eq!(bodies[0].mesh().triangle_count(), 1);
        assert_eq!(bodies[1].name(), "two");
        assert_eq!(bodies[1].mesh().quad_count(), 1);
    }

    /// The unit factor scales coordinates into cm.
    #[test]
    fn unit_scaling() {
        let obj = b"v 0 0 0\nv 10 0 0\nv 0 10 0\nf 1 2 3\n".to_vec();
        let bodies = read(&obj, 2.54).expect("read"); // inches → cm ×2.54
        let nodes = bodies[0].mesh().node_coordinates_as_double();
        assert!((nodes[1][0] - 25.4).abs() < 1e-3);
    }

    /// Negative indices count from the end.
    #[test]
    fn negative_indices() {
        let obj = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3 -2 -1\n".to_vec();
        let bodies = read(&obj, 1.0).expect("read");
        assert_eq!(bodies[0].mesh().triangle_node_indices(), &[0, 1, 2]);
    }

    /// A file with no vertices fails with code 2.
    #[test]
    fn no_geometry_is_code_2() {
        let err = read(b"# just a comment\n", 1.0).expect_err("no geometry");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);
    }
}
