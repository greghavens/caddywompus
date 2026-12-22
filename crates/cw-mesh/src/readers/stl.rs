//! The STL reader (§7.1 step 7): the settled text/binary detection chain.
//!
//! The crate's detection algorithm, in order (the settled native chain it
//! reproduces — registry B8-B9):
//!
//! 1. look at the **first 1,000 bytes**; skip leading spaces and tabs; the
//!    first token (delimited by space, tab, CR or LF) must be exactly `solid`
//!    (case-sensitive — `SOLID` and `solidworks` do not count);
//! 2. when the token is `solid`, skip the rest of the line and **try to parse
//!    one facet**; at least one facet parsed → the file is **text**;
//! 3. otherwise the file is **binary** when its size is greater than 84 and
//!    `(size − 84) % 50 == 0`; the 80-byte header is kept as the body name and
//!    the 32-bit triangle count is read but **not compared** with the actual
//!    facet count;
//! 4. a binary file whose header begins with `solid` is still read as binary
//!    (the facet test failed);
//! 5. a file that passes neither test is not recognised: import failure
//!    (code 2 here; the settled error text is UNCERTAIN-01).
//!
//! The settled native detection chain behind these steps is recorded in the
//! registry (cw-mesh r1 fix relocation B8-B9).
//!
//! Binary layout: 80-byte header, `uint32` triangle count, then 50 bytes per
//! facet (`float[3]` normal, `float[3 × 3]` vertices, `uint16` attribute).

use crate::MeshError;
use crate::body::MeshBody;
use crate::mesh_data::PolygonMesh;

/// Reads STL bytes into exactly one [`MeshBody`] (§7.1 step 4: STL always
/// produces one body).
///
/// # Errors
/// Code 2 when the file is not recognised as STL (neither test passes).
pub fn read(bytes: &[u8], cm_per_unit: f64) -> Result<Vec<MeshBody>, MeshError> {
    if looks_text(bytes) {
        return read_text(bytes, cm_per_unit).map(|m| vec![body_from_mesh(m, bytes)]);
    }
    if is_binary_sized(bytes) {
        return read_binary(bytes, cm_per_unit).map(|m| vec![body_from_mesh(m, bytes)]);
    }
    Err(MeshError::internal(
        "stl: file is neither a text nor a binary STL (section 7.1 step 7)",
    ))
}

/// Step 7 test 1: the first 1,000 bytes begin (after spaces/tabs) with the
/// exact token `solid`, and one facet parses from the text that follows.
fn looks_text(bytes: &[u8]) -> bool {
    let head = &bytes[..bytes.len().min(1000)];
    let mut i = 0;
    while i < head.len() && (head[i] == b' ' || head[i] == b'\t') {
        i += 1;
    }
    if !head[i..].starts_with(b"solid") {
        return false;
    }
    // The token must end at a delimiter (space, tab, CR, LF) or end of head.
    let after = i + 5;
    if after < head.len() && !matches!(head[after], b' ' | b'\t' | b'\r' | b'\n') {
        return false;
    }
    // Skip the rest of the line and try to parse one facet.
    let rest = &head[after..];
    parse_first_facet(rest).is_some()
}

/// Finds the end of the current line from `from`.
fn line_end(bytes: &[u8], from: usize) -> usize {
    let mut i = from;
    while i < bytes.len() && bytes[i] != b'\n' {
        i += 1;
    }
    i
}

/// Parses one `facet normal ... outer loop vertex ×3 endloop endfacet` block
/// starting at `from`; returns the first facet's normal, or `None` when no
/// facet can be parsed (step 7: the text test fails → fall through to binary).
fn parse_first_facet(bytes: &[u8]) -> Option<[f32; 3]> {
    let mut i = 0;
    let len = bytes.len();
    // Scan tokens; a facet is `facet normal nx ny nz` followed by three
    // `vertex` lines before `endfacet`.
    let mut normal: Option<[f32; 3]> = None;
    let mut vertices = 0;
    while i < len {
        // Read one token.
        while i < len && matches!(bytes[i], b' ' | b'\t' | b'\r' | b'\n') {
            i += 1;
        }
        let start = i;
        while i < len && !matches!(bytes[i], b' ' | b'\t' | b'\r' | b'\n') {
            i += 1;
        }
        let token = &bytes[start..i];
        match token {
            b"facet" => {
                // Skip to the three normal numbers on this line.
                let end = line_end(bytes, i);
                let line = &bytes[i..end];
                let nums = parse_floats(line);
                normal = Some(if nums.len() >= 3 {
                    [nums[0], nums[1], nums[2]]
                } else {
                    [0.0, 0.0, 0.0]
                });
                i = end;
            }
            b"vertex" => {
                vertices += 1;
                if vertices == 3 {
                    return normal; // one facet parsed.
                }
            }
            b"endfacet" => {
                if vertices >= 3 {
                    return normal;
                }
                // A facet without three vertices: keep scanning; if no facet
                // ever parses, the text test fails.
            }
            b"endsolid" => return None,
            _ => {}
        }
    }
    None
}

/// Parses the whitespace-separated floats on one line (best effort).
fn parse_floats(bytes: &[u8]) -> Vec<f32> {
    let text = String::from_utf8_lossy(bytes);
    text.split_ascii_whitespace()
        .filter_map(|t| t.parse::<f32>().ok())
        .collect()
}

/// Step 7 test 2: the binary size test — greater than 84 and
/// `(size − 84) % 50 == 0`.
fn is_binary_sized(bytes: &[u8]) -> bool {
    bytes.len() > 84 && (bytes.len() - 84).is_multiple_of(50)
}

/// Reads a text STL: every `facet ... endfacet` block contributes one triangle
/// (three `vertex` lines); permissive — unparseable lines are skipped.
fn read_text(bytes: &[u8], cm_per_unit: f64) -> Result<PolygonMesh, MeshError> {
    let text = std::str::from_utf8(bytes)
        .map_err(|e| MeshError::internal(format!("stl: invalid UTF-8: {e}")))?;
    let mut mesh = PolygonMesh::new();
    let mut pending: Vec<[f32; 3]> = Vec::with_capacity(3);
    let mut node_indices: Vec<i32> = Vec::with_capacity(3);
    for line in text.lines() {
        let mut tokens = line.split_ascii_whitespace();
        match tokens.next() {
            Some("vertex") => {
                let v: Vec<f32> = tokens.filter_map(|t| t.parse().ok()).collect();
                if v.len() >= 3 {
                    let index = mesh.add_node([
                        (f64::from(v[0]) * cm_per_unit) as f32,
                        (f64::from(v[1]) * cm_per_unit) as f32,
                        (f64::from(v[2]) * cm_per_unit) as f32,
                    ]);
                    pending.push([v[0], v[1], v[2]]);
                    node_indices.push(index);
                }
            }
            Some("endfacet") => {
                if node_indices.len() == 3 {
                    mesh.add_face(crate::mesh_data::PolygonFace::Triangle([
                        node_indices[0],
                        node_indices[1],
                        node_indices[2],
                    ]));
                }
                pending.clear();
                node_indices.clear();
            }
            _ => {}
        }
    }
    Ok(mesh)
}

/// Reads a binary STL. The 80-byte header becomes the body name (trimmed); the
/// triangle count is read but not compared (settled §7.1 step 7).
fn read_binary(bytes: &[u8], cm_per_unit: f64) -> Result<PolygonMesh, MeshError> {
    let mut mesh = PolygonMesh::new();
    let count = u32::from_le_bytes(bytes[80..84].try_into().expect("84..84"));
    let mut offset = 84;
    for _ in 0..count {
        if offset + 50 > bytes.len() {
            // Truncated: the reader stops at the partial facet (the settled
            // native disposition — text unknown, UNCERTAIN-01; registry B9).
            break;
        }
        let mut floats = [0f32; 12];
        for (i, chunk) in floats.iter_mut().enumerate() {
            *chunk = f32::from_le_bytes(
                bytes[offset + i * 4..offset + i * 4 + 4]
                    .try_into()
                    .expect("4"),
            );
        }
        // Vertices are floats 3..12 (three per corner).
        let mut indices = [0i32; 3];
        for t in 0..3 {
            indices[t] = mesh.add_node([
                (f64::from(floats[3 + t * 3]) * cm_per_unit) as f32,
                (f64::from(floats[4 + t * 3]) * cm_per_unit) as f32,
                (f64::from(floats[5 + t * 3]) * cm_per_unit) as f32,
            ]);
        }
        mesh.add_face(crate::mesh_data::PolygonFace::Triangle(indices));
        offset += 50;
    }
    Ok(mesh)
}

/// Builds the one body STL always produces; the binary header (trimmed, best
/// effort — whitespace and NUL padding removed) is the body name.
fn body_from_mesh(mesh: PolygonMesh, bytes: &[u8]) -> MeshBody {
    let header = String::from_utf8_lossy(&bytes[..bytes.len().min(80)])
        .trim_matches(|c: char| c == '\0' || c.is_whitespace())
        .to_string();
    let mut body = MeshBody::new(if header.is_empty() {
        "MeshBody".to_string()
    } else {
        header
    });
    *body.mesh_mut() = mesh;
    body
}

#[cfg(test)]
mod tests {
    use super::*;

    /// §7.1 step 7: a text STL is recognised by the `solid` token plus one
    /// parseable facet.
    #[test]
    fn text_detection() {
        let bytes = b"solid cube\n  facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid cube\n";
        assert!(looks_text(bytes));
    }

    /// §7.1 step 7: `solid` present but no facet → the text test fails (binary
    /// may still claim it).
    #[test]
    fn solid_without_facet_is_not_text() {
        let bytes = b"solid nothing here\n";
        assert!(!looks_text(bytes));
    }

    /// §7.1 step 7: `SOLID` (upper case) does not count — case-sensitive.
    #[test]
    fn case_sensitive_solid() {
        let bytes = b"SOLID cube\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid\n";
        assert!(!looks_text(bytes));
    }

    /// §7.1 step 7: `solidworks` does not count — the token must be exactly
    /// `solid`.
    #[test]
    fn solidworks_prefix_does_not_count() {
        let bytes = b"solidworks\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\n";
        assert!(!looks_text(bytes));
    }

    /// §7.1 step 7: leading spaces/tabs are skipped before the token.
    #[test]
    fn leading_whitespace_skipped() {
        let bytes = b"  \tsolid x\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\n";
        assert!(looks_text(bytes));
    }

    /// §7.1 step 7: the binary size test.
    #[test]
    fn binary_size_test() {
        assert!(is_binary_sized(&[0u8; 84 + 50]));
        assert!(is_binary_sized(&[0u8; 84 + 100]));
        assert!(!is_binary_sized(&[0u8; 84]));
        assert!(!is_binary_sized(&[0u8; 84 + 30]));
        assert!(!is_binary_sized(&[0u8; 83]));
    }

    /// §7.1 step 7: a binary file whose header begins with `solid` is still
    /// read as binary (the facet test failed).
    #[test]
    fn binary_with_solid_header() {
        let mut bytes = Vec::new();
        bytes.extend_from_slice(b"solid binary header                 ");
        bytes.resize(80, 0);
        bytes.extend_from_slice(&1u32.to_le_bytes());
        bytes.extend_from_slice(&[0u8; 50]);
        assert!(!looks_text(&bytes));
        assert!(is_binary_sized(&bytes));
        let bodies = read(&bytes, 1.0).expect("read as binary");
        assert_eq!(bodies.len(), 1);
        assert_eq!(bodies[0].mesh().triangle_count(), 1);
        assert_eq!(bodies[0].name(), "solid binary header");
    }

    /// A file that passes neither test is not recognised (code 2).
    #[test]
    fn unrecognised_is_code_2() {
        let err = read(b"garbage", 1.0).expect_err("not stl");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);
    }

    /// The triangle count is read but not compared: a wrong count still yields
    /// the facets that fit.
    #[test]
    fn triangle_count_not_compared() {
        let mut bytes = Vec::new();
        bytes.extend_from_slice(&[0u8; 80]);
        bytes.extend_from_slice(&999u32.to_le_bytes()); // wrong count
        bytes.extend_from_slice(&[0u8; 50]);
        let bodies = read(&bytes, 1.0).expect("read");
        assert_eq!(bodies[0].mesh().triangle_count(), 1);
    }
}
