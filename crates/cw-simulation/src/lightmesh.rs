//! Quadratic mesh previews from the local solver. Node tables use metres
//! and zero-based indices, with midsides following the perimeter edges then
//! the three edges to the fourth corner. Body files have independent indices.
use crate::{
    error::{ErrorCode, SimError},
    solvefolder::body_mesh_file,
};
use std::{fs, path::Path};

const LINE: u16 = 0x0201;
const TRIANGLE: u16 = 0x0401;
const SOLID: u16 = 0x0601;

/// Quadratic grid in model coordinates, ready to display with the associated study.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Preview {
    /// Node locations in design centimetres, corners and midsides.
    pub points: Vec<[f64; 3]>,
    /// Four corner indices followed by the mid-edge nodes in [`crate::tet10::EDGES`] order.
    pub solids: Vec<[usize; 10]>,
    /// Three corners, then the midsides on edges 01, 12, 20.
    pub triangles: Vec<[usize; 6]>,
    /// Geometric outlines in endpoint, endpoint, midpoint order.
    pub edges: Vec<[usize; 3]>,
}

fn invalid() -> SimError {
    SimError::new(ErrorCode::BadApiCall, "invalid solver mesh preview")
}

fn bytes<'a>(src: &mut &'a [u8], n: usize) -> Result<&'a [u8], SimError> {
    let (head, tail) = src.split_at_checked(n).ok_or_else(invalid)?;
    *src = tail;
    Ok(head)
}
fn count(src: &mut &[u8]) -> Result<usize, SimError> {
    Ok(u32::from_le_bytes(bytes(src, 4)?.try_into().map_err(|_| invalid())?) as usize)
}

fn rows<const N: usize>(
    src: &mut &[u8],
    n: usize,
    limit: usize,
    out: &mut Vec<[usize; N]>,
) -> Result<(), SimError> {
    let data = bytes(src, n.checked_mul(4 * N).ok_or_else(invalid)?)?;
    out.try_reserve(n).map_err(|_| invalid())?;
    for record in data.chunks_exact(4 * N) {
        let mut row = [0; N];
        for (slot, v) in record.as_chunks::<4>().0.iter().enumerate() {
            let k = u32::from_le_bytes(*v) as usize;
            if k >= limit || row[..slot].contains(&k) {
                return Err(invalid());
            }
            row[slot] = k;
        }
        out.push(row);
    }
    Ok(())
}
impl Preview {
    /// Six-node exterior triangles paired with their original element index.
    /// The four tetrahedral faces share a stable corner key across neighbouring
    /// elements even if their trim direction differs.
    #[must_use]
    pub fn boundary(&self) -> Vec<([usize; 6], usize)> {
        use std::collections::BTreeMap;
        let mut outside = BTreeMap::new();
        for (k, t) in self.solids.iter().enumerate() {
            for face in crate::tet10::FACES {
                let mut key = face.map(|i| t[i]);
                key.sort_unstable();
                outside
                    .entry(key)
                    .and_modify(|shared| *shared = None)
                    .or_insert(Some((face, k)));
            }
        }
        let mut surface = Vec::with_capacity(outside.len() + self.triangles.len());
        for ([a, b, c], k) in outside.into_values().flatten() {
            let t = &self.solids[k];
            let mid = |i, j| t[4 + crate::tet10::edge_index(i, j).expect("different corner pair")];
            surface.push(([t[a], t[b], t[c], mid(a, b), mid(b, c), mid(c, a)], k));
        }
        for (i, &tri) in self.triangles.iter().enumerate() {
            surface.push((tri, self.solids.len() + i));
        }
        surface
    }

    /// Transfer a complete quadratic solid to a single-material local analysis.
    /// Preserve node order for loading conditions and result mapping, including
    /// the high-order nodes. Each shared edge must have one consistent midpoint.
    ///
    /// # Errors
    /// An incomplete or inconsistent grid, invalid vertex, or flat cell.
    pub fn into_volume(self) -> Result<crate::fem::TetMesh, SimError> {
        let mut mesh = crate::fem::TetMesh {
            nodes: self.points,
            ..Default::default()
        };
        use std::collections::{BTreeMap, btree_map::Entry};
        let mut edges = BTreeMap::new();
        let mut incidence = BTreeMap::new();
        let mut used = vec![false; mesh.nodes.len()];
        let mut owners = vec![None; mesh.nodes.len()];
        if self.solids.is_empty() || !self.triangles.is_empty() {
            return Err(invalid());
        }
        for [a, b, c, d, ab, bc, ca, ad, bd, cd] in self.solids {
            let corners4 = [a, b, c, d];
            let mids = [ab, bc, ca, ad, bd, cd];
            for (k, &v) in corners4.iter().chain(&mids).enumerate() {
                let Some(seen) = used.get_mut(v) else {
                    return Err(invalid());
                };
                if k < 4 {
                    owners[v] = Some((v, v));
                }
                *seen = true;
            }
            for ((x, y), m) in crate::tet10::EDGES.into_iter().zip(mids) {
                let i = corners4[x];
                let j = corners4[y];
                let pair = (i.min(j), i.max(j));
                if owners[m].replace(pair).is_some_and(|prior| prior != pair) {
                    return Err(invalid());
                }
                if let Some(previous) = edges.insert(pair, m)
                    && previous != m
                {
                    return Err(invalid());
                }
            }
            mesh.tets.push(corners4);
            mesh.mids.push(mids);
            mesh.material.push(0);
            let volume = mesh.volume(mesh.tets.len() - 1);
            if !volume.is_finite() || volume == 0. {
                return Err(invalid());
            }
            // Neighbours must lie on opposite sides of a common face. A
            // repeated tetrahedron, overlapping neighbour or third element
            // on that face cannot be assembled into an analysis volume.
            for face in crate::tet10::FACES {
                let mut key = face.map(|i| corners4[i]);
                let mut sign = true;
                for i in 0..3 {
                    for j in i + 1..3 {
                        if key[i] > key[j] {
                            key.swap(i, j);
                            sign = !sign;
                        }
                    }
                }
                let normal = sign ^ (volume < 0.);
                match incidence.entry(key) {
                    Entry::Vacant(slot) => {
                        slot.insert(Some(normal));
                    }
                    Entry::Occupied(mut slot) if slot.get() == &Some(!normal) => {
                        slot.insert(None);
                    }
                    _ => return Err(invalid()),
                }
            }
        }
        if used.contains(&false) || edges.values().any(|&m| owners[m] == Some((m, m))) {
            return Err(invalid());
        }
        crate::fem::orient(&mut mesh);
        Ok(mesh)
    }

    /// Decode a single light volume or boundary grid. Counts are checked
    /// against the remaining file before allocating node or element buffers.
    ///
    /// # Errors
    /// Unknown sections, non-finite coordinates, truncated or invalid connectivity.
    pub fn parse(mut src: &[u8]) -> Result<Self, SimError> {
        if count(&mut src)? != 0 {
            return Err(invalid());
        }
        let n = count(&mut src)?;
        let coords = bytes(&mut src, n.checked_mul(12).ok_or_else(invalid)?)?;
        let mut grid = Self::default();
        grid.points.try_reserve(n).map_err(|_| invalid())?;
        for record in coords.as_chunks::<12>().0 {
            let [x, y, z] = record.as_chunks::<4>().0 else {
                return Err(invalid());
            };
            let v = [*x, *y, *z].map(|x| 100. * f64::from(f32::from_le_bytes(x)));
            if !v.into_iter().all(f64::is_finite) {
                return Err(invalid());
            }
            grid.points.push(v);
        }
        while !src.is_empty() {
            let kind = u16::from_le_bytes(bytes(&mut src, 2)?.try_into().map_err(|_| invalid())?);
            let len = count(&mut src)?;
            match kind {
                LINE => rows(&mut src, len, n, &mut grid.edges)?,
                TRIANGLE => rows(&mut src, len, n, &mut grid.triangles)?,
                SOLID => rows(&mut src, len, n, &mut grid.solids)?,
                _ => return Err(invalid()),
            }
        }
        if grid.solids.is_empty() && grid.triangles.is_empty() {
            return Err(invalid());
        }
        Ok(grid)
    }
}
fn append<const N: usize>(
    dst: &mut Vec<u8>,
    kind: u16,
    rows: &[[usize; N]],
    base: u32,
) -> Option<()> {
    if rows.is_empty() {
        return Some(());
    }
    dst.extend_from_slice(&kind.to_le_bytes());
    dst.extend_from_slice(&u32::try_from(rows.len()).ok()?.to_le_bytes());
    for &i in rows.as_flattened() {
        dst.extend_from_slice(&base.checked_add(u32::try_from(i).ok()?)?.to_le_bytes());
    }
    Some(())
}
/// Concatenate the per-body grids, without welding disjoint part interfaces.
fn assemble(paths: &[std::path::PathBuf]) -> Option<Vec<u8>> {
    let mut output = vec![0; 8];
    let mut tables = Vec::new();
    let mut base = 0_u32;
    for path in paths {
        let raw = fs::read(path).ok()?;
        let grid = Preview::parse(&raw).ok()?;
        if paths.len() == 1 {
            return Some(raw);
        }
        output.extend_from_slice(&raw[8..8 + grid.points.len() * 12]);
        append(&mut tables, SOLID, &grid.solids, base)?;
        append(&mut tables, TRIANGLE, &grid.triangles, base)?;
        append(&mut tables, LINE, &grid.edges, base)?;
        base = base.checked_add(u32::try_from(grid.points.len()).ok()?)?;
    }
    if base == 0 {
        return None;
    }
    output[4..8].copy_from_slice(&base.to_le_bytes());
    output.append(&mut tables);
    Some(output)
}

pub(crate) fn read_output(folder: &Path) -> Result<Option<Vec<u8>>, SimError> {
    let main = folder.join("0.msh_light");
    if main.is_file()
        && let Some(grid) = assemble(&[main])
    {
        return Ok(Some(grid));
    }
    let mut bodies = fs::read_dir(folder)
        .map_err(|_| invalid())?
        .filter_map(|e| {
            let e = e.ok()?;
            let name = e.file_name();
            let id = name
                .to_str()?
                .strip_prefix("bodymesh")?
                .strip_suffix(".msh_light")?
                .parse::<u32>()
                .ok()?;
            (name.to_str()? == body_mesh_file(id) && e.file_type().ok()?.is_file())
                .then_some((id, e.path()))
        })
        .collect::<Vec<_>>();
    bodies.sort_by_key(|(id, _)| *id);
    if bodies.is_empty() && !folder.join("0.msh_light").exists() {
        return Ok(None);
    }
    assemble(&bodies.into_iter().map(|(_, path)| path).collect::<Vec<_>>())
        .map(Some)
        .ok_or_else(invalid)
}
#[cfg(test)]
mod tests {
    use super::*;
    fn surface(delta: f32) -> Vec<u8> {
        let mut raw = vec![0; 4];
        raw.extend_from_slice(&6_u32.to_le_bytes());
        for [x, y] in [
            [0., 0.],
            [1., 0.],
            [0., 1.],
            [0.5, 0.],
            [0.5, 0.5],
            [0., 0.5],
        ] {
            for v in [x, y, delta] {
                raw.extend_from_slice(&v.to_le_bytes());
            }
        }
        append(&mut raw, TRIANGLE, &[[0, 1, 2, 3, 4, 5]], 0).unwrap();
        append(&mut raw, LINE, &[[0, 1, 3]], 0).unwrap();
        raw
    }
    #[test]
    fn preview_indices_and_dimensions_are_validated_before_publication() {
        let bytes = surface(0.25);
        let mesh = Preview::parse(&bytes).unwrap();
        assert_eq!(mesh.points[4], [50., 50., 25.]);
        assert_eq!(mesh.triangles, [[0, 1, 2, 3, 4, 5]]);
        assert_eq!(mesh.edges, [[0, 1, 3]]);
        for i in 0..bytes.len() {
            if i != bytes.len() - 18 {
                assert!(Preview::parse(&bytes[..i]).is_err());
            }
        }
        for (i, v) in [
            (0, 11),
            (4, u32::MAX),
            (8, f32::NAN.to_bits()),
            (82, u32::MAX),
            (86, 11),
            (90, 6),
            (102, 1),
        ] {
            let mut bad = bytes.clone();
            bad[i..i + 4].copy_from_slice(&v.to_le_bytes());
            assert!(Preview::parse(&bad).is_err(), "offset {i}");
        }
    }
    #[test]
    fn only_one_quadratic_edge_may_own_a_midpoint() {
        let mut grid = Preview {
            points: vec![[0.; 3]; 10],
            solids: vec![[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]],
            ..Default::default()
        };
        grid.points[1] = [1., 0., 0.];
        grid.points[2] = [0., 1., 0.];
        grid.points[3] = [0., 0., 1.];
        assert!(grid.clone().into_volume().is_ok());
        let mut duplicate = grid.clone();
        duplicate.solids.push(grid.solids[0]);
        assert!(duplicate.into_volume().is_err());
        grid.solids[0][9] = 4;
        grid.points.pop();
        assert!(grid.into_volume().is_err());
    }
    #[test]
    fn opposite_tetrahedra_drop_the_whole_interface_and_keep_the_other_midsides() {
        let mut raw = vec![0; 4];
        raw.extend_from_slice(&14_u32.to_le_bytes());
        for j in 0..14_u8 {
            for v in [0., 0., f32::from(j)] {
                raw.extend_from_slice(&v.to_le_bytes());
            }
        }
        append(
            &mut raw,
            SOLID,
            &[
                [0, 1, 2, 3, 4, 5, 6, 7, 8, 9],
                [0, 2, 1, 10, 6, 5, 4, 11, 12, 13],
            ],
            0,
        )
        .unwrap();
        let mesh = Preview::parse(&raw).unwrap();
        let skin = mesh.boundary();
        let mut non_manifold = mesh.clone();
        non_manifold.solids.push(mesh.solids[0]);
        assert!(
            non_manifold
                .boundary()
                .iter()
                .all(|(face, _)| face.contains(&10))
        );
        assert_eq!(skin.len(), 6);
        assert!(skin.contains(&([0, 1, 3, 4, 8, 7], 0)));
        assert!(skin.contains(&([0, 2, 10, 6, 12, 11], 1)));
        assert!(skin.iter().all(|(t, _)| t.contains(&3) || t.contains(&10)));
    }

    #[test]
    fn multiple_mesh_parts_are_ordered_by_index_and_keep_duplicate_interface_nodes() {
        let d = crate::testdir::TestDir::new("preview-test");
        for (k, z) in [(10, 0.), (2, 1.), (19, 1.)] {
            fs::write(d.join(body_mesh_file(k)), surface(z)).unwrap();
        }
        let data = read_output(&d).unwrap().unwrap();
        let grid = Preview::parse(&data).unwrap();
        assert_eq!(grid.points.len(), 18);
        assert_eq!(grid.points[1][2], 100.);
        assert_eq!(grid.points[8][2], 0.);
        assert_eq!(grid.edges[2], [12, 13, 15]);
        assert_eq!(grid.triangles[1], [6, 7, 8, 9, 10, 11]);
        fs::write(d.join(body_mesh_file(2)), [1]).unwrap();
        assert!(read_output(&d).is_err());
        fs::write(d.join("0.msh_light"), surface(3.)).unwrap();
        assert_eq!(read_output(&d).unwrap().unwrap(), surface(3.));
    }
    #[test]
    fn recorded_quadratic_previews_pair_by_their_complete_boundary() {
        let Some(folder) = std::env::var_os("CW_TEST_SIM_PREVIEWS") else {
            return;
        };
        let mut pairs = 0;
        for entry in fs::read_dir(folder).unwrap() {
            let dir = entry.unwrap().path();
            if !dir.is_dir() {
                continue;
            }
            let mut files = fs::read_dir(&dir)
                .unwrap()
                .map(|e| e.unwrap().path())
                .filter(|p| p.extension().is_some_and(|v| v == "msh_light"))
                .collect::<Vec<_>>();
            files.sort();
            let [a, b] = files.as_slice() else { continue };
            let surface = Preview::parse(&fs::read(a).unwrap()).unwrap();
            let volume = Preview::parse(&fs::read(b).unwrap()).unwrap();
            assert!(surface.solids.is_empty());
            assert!(!volume.solids.is_empty());
            // Volume triangulation may permute boundary nodes or change
            // its face orientation. Compare all six physical nodes per facet.
            let faces = |grid: &Preview| {
                let mut rows = grid
                    .boundary()
                    .into_iter()
                    .map(|(ids, _)| {
                        let mut points = ids.map(|k| grid.points[k].map(f64::to_bits));
                        points.sort_unstable();
                        points
                    })
                    .collect::<Vec<_>>();
                rows.sort_unstable();
                rows
            };
            let expected = faces(&surface);
            let actual = faces(&volume);
            assert_eq!(actual.len(), expected.len());
            assert!(
                actual == expected,
                "boundary node mismatch at {}",
                dir.display()
            );
            let boundary = volume.boundary();
            let mesh = volume.into_volume().unwrap();
            let mut case = crate::heat::ThermalCase::default();
            let temperature = |[x, y, z]: [f64; 3]| 3. * x - 4. * y + 2. * z;
            for (face, _) in boundary {
                for k in face {
                    case.fixed.insert(k, temperature(mesh.nodes[k]));
                }
            }
            let result = crate::heat::solve_thermal(&mesh, &[2.], &case).unwrap();
            let worst = result
                .temperature
                .iter()
                .zip(&mesh.nodes)
                .map(|(&t, &point)| (t - temperature(point)).abs())
                .fold(0., f64::max);
            assert!(
                worst < 1e-5,
                "linear thermal patch deviation {worst} at {}",
                dir.display()
            );
            pairs += 1;
        }
        assert!(pairs > 0);
    }
}
