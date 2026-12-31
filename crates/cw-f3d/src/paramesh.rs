//! Indexed triangle geometry in version 2 ParaMesh blob parts. The original blob,
//! including its attribute streams, stays in the document for lossless saving.

mod geometry;

use crate::asset_migrate::MigratedRecord;
use crate::creation::LEGACY_MESH_BODY;
use crate::error::{F3dError, Result};
use crate::members::{Object, Value};
use crate::migrate::Field;
use lzma_rs::decompress::{Options, UnpackedSize};
use std::io::Read;

/// Positions in document units and zero-based triangles in stored winding order.
#[derive(Debug, PartialEq)]
pub struct ParaMesh {
    /// Mesh vertices.
    pub vertices: Vec<[f32; 3]>,
    /// Indices into [`Self::vertices`].
    pub triangles: Vec<[u32; 3]>,
}

fn invalid(detail: &str) -> F3dError {
    F3dError::invalid("ParaMesh", None, detail)
}

fn take<'a>(bytes: &mut &'a [u8], count: usize) -> Result<&'a [u8]> {
    bytes
        .split_off(..count)
        .ok_or_else(|| invalid("truncated block"))
}

fn array<const N: usize>(bytes: &mut &[u8]) -> Result<[u8; N]> {
    take(bytes, N)?
        .try_into()
        .map_err(|_| invalid("truncated field"))
}

// The stream directory is a MessagePack fixmap from short names to block indices.
// Attribute blocks may occur between the two geometry blocks.
fn directory(mut bytes: &[u8]) -> Result<(usize, usize)> {
    let [map] = array(&mut bytes)?;
    if map >> 4 != 8 {
        return Err(invalid("expected a stream map"));
    }
    let (mut vertices, mut triangles) = (None, None);
    for _ in 0..(map & 15) {
        let [name] = array(&mut bytes)?;
        if name >> 5 != 5 {
            return Err(invalid("invalid stream name"));
        }
        let key = take(&mut bytes, usize::from(name & 31))?;
        let [index] = array(&mut bytes)?;
        if index > 127 {
            return Err(invalid("invalid stream index"));
        }
        let slot = match key {
            b"v" => &mut vertices,
            b"t" => &mut triangles,
            _ => continue,
        };
        if slot.replace(usize::from(index)).is_some() {
            return Err(invalid("duplicate stream"));
        }
    }
    match (vertices, triangles) {
        (Some(v), Some(t)) if bytes.is_empty() && v != t => Ok((v, t)),
        _ => Err(invalid("invalid geometry directory")),
    }
}

fn unpack(mut stream: &[u8], descriptor: &[u8]) -> Result<Vec<u8>> {
    let len = u16::from_le_bytes(array(&mut stream)?);
    if take(&mut stream, usize::from(len))? != descriptor {
        return Err(invalid("unsupported stream layout"));
    }
    let size = u32::from_le_bytes(array(&mut stream)?);
    if !size.is_multiple_of(12) || size > 256 * 1024 * 1024 {
        return Err(invalid("invalid geometry stream size"));
    }
    if size == 0 && stream.is_empty() {
        return Ok(Vec::new());
    }
    let [properties, shift] = array(&mut stream)?;
    if properties != 0x5d || shift > 26 {
        return Err(invalid("unsupported compression settings"));
    }
    // The container supplies the size separately and stores log2(dictionary size).
    let dict = 1u32 << shift;
    let mut header = [properties; 5];
    header[1..].copy_from_slice(&dict.to_le_bytes());
    let mut input = header.as_slice().chain(stream);
    let mut output = Vec::new();
    let options = Options {
        unpacked_size: UnpackedSize::UseProvided(Some(u64::from(size))),
        memlimit: Some(dict.max(4096) as usize),
        ..Options::default()
    };
    lzma_rs::lzma_decompress_with_options(&mut input, &mut output, &options)
        .map_err(|_| invalid("invalid compressed stream"))?;
    if output.len() != size as usize {
        return Err(invalid("wrong decoded size"));
    }
    Ok(output)
}

fn legacy_array(object: &Object, data: usize, length: usize) -> Result<&[Value]> {
    match (object.members.get(data), object.members.get(length)) {
        (Some((_, Value::Seq(values))), Some((_, Value::U32(n))))
            if values.len() == *n as usize =>
        {
            Ok(values)
        }
        _ => Err(invalid("invalid legacy mesh array or count")),
    }
}

fn legacy_index(value: &Value, count: usize) -> Result<u32> {
    match value {
        Value::U32(i) if (*i as usize) < count => Ok(*i),
        _ => Err(invalid("invalid legacy vertex index")),
    }
}

/// The polygon stream holds a face count and one length-prefixed index
/// list per face. Project on the dominant plane of the area normal so a
/// vertical or concave face can be triangulated without changing winding.
fn legacy_polygons(
    raw: &[Value],
    vertices: &[[f32; 3]],
    triangles: &mut Vec<[u32; 3]>,
) -> Result<()> {
    if raw.is_empty() {
        return Ok(());
    }
    let mut data = raw;
    let read_count = |data: &mut &[Value]| -> Result<usize> {
        let Some((Value::U32(n), rest)) = data.split_first() else {
            return Err(invalid("missing legacy polygon count"));
        };
        *data = rest;
        Ok(*n as usize)
    };
    let count = read_count(&mut data)?;
    for _ in 0..count {
        let n = read_count(&mut data)?;
        if n < 3 || n > data.len() {
            return Err(invalid("invalid legacy polygon size"));
        }
        let (face, rest) = data.split_at(n);
        data = rest;
        let ids = face
            .iter()
            .map(|v| legacy_index(v, vertices.len()))
            .collect::<Result<Vec<_>>>()?;
        let point = |i: u32| vertices[i as usize].map(f64::from);
        let mut normal = [0f64; 3];
        for (&a, &b) in ids.iter().zip(ids.iter().cycle().skip(1)) {
            let (p, q) = (point(a), point(b));
            for (i, v) in normal.iter_mut().enumerate() {
                let (j, k) = ((i + 1) % 3, (i + 2) % 3);
                *v += (p[j] - q[j]) * (p[k] + q[k]);
            }
        }
        let axis = if normal[0].abs() >= normal[1].abs() {
            0
        } else {
            1
        };
        let axis = if normal[axis].abs() >= normal[2].abs() {
            axis
        } else {
            2
        };
        if normal[axis] == 0. {
            return Err(invalid("degenerate legacy polygon"));
        }
        let coords: Vec<_> = ids
            .iter()
            .flat_map(|&i| {
                let p = point(i);
                [p[(axis + 1) % 3], p[(axis + 2) % 3]]
            })
            .collect();
        let indices =
            earcutr::earcut(&coords, &[], 2).map_err(|_| invalid("invalid legacy polygon"))?;
        if indices.len() / 3 != n - 2 {
            return Err(invalid("incomplete legacy polygon triangulation"));
        }
        for &[a, b, c] in indices.as_chunks::<3>().0 {
            let (b, c) = if normal[axis] < 0. { (c, b) } else { (b, c) };
            triangles.push([ids[a], ids[b], ids[c]]);
        }
    }
    if !data.is_empty() {
        return Err(invalid("trailing legacy polygon data"));
    }
    Ok(())
}

impl ParaMesh {
    /// Extract local geometry from an inline mesh body after member migration.
    /// Body transforms are separate from the stored vertices. Other records return `None`.
    ///
    /// # Errors
    /// Rejects inconsistent arrays, invalid indices, non-finite coordinates and
    /// malformed or degenerate polygon runs.
    pub fn from_legacy_body(record: &MigratedRecord) -> Result<Option<Self>> {
        let Some(body) = record.part(LEGACY_MESH_BODY) else {
            return Ok(None);
        };
        let (Some(Value::Object(points)), Some(Value::Object(faces))) =
            (body.get(Field::Slot(5)), body.get(Field::Slot(6)))
        else {
            return Err(invalid("missing legacy geometry"));
        };
        let xyz = legacy_array(points, 4, 5)?;
        // Version 1 prepends the face group array and its length.
        let start = match faces.version {
            0 => 0,
            1 => 2,
            _ => return Err(invalid("unknown legacy facet version")),
        };
        let polygons = legacy_array(faces, start + 3, start)?;
        let quads = legacy_array(faces, start + 4, start + 1)?;
        let tris = legacy_array(faces, start + 5, start + 2)?;
        if !xyz.len().is_multiple_of(3)
            || !tris.len().is_multiple_of(3)
            || !quads.len().is_multiple_of(4)
        {
            return Err(invalid("incomplete legacy vertex or facet"));
        }
        let mut vertices = Vec::with_capacity(xyz.len() / 3);
        for triple in xyz.as_chunks::<3>().0 {
            let mut p = [0.; 3];
            for (x, v) in p.iter_mut().zip(triple) {
                let Value::F32(bits) = v else {
                    return Err(invalid("invalid legacy coordinate"));
                };
                *x = f32::from_bits(*bits);
                if !x.is_finite() {
                    return Err(invalid("non-finite legacy vertex"));
                }
            }
            vertices.push(p);
        }
        let index = |v| legacy_index(v, vertices.len());
        let mut triangles = Vec::with_capacity(tris.len() / 3 + quads.len() / 2);
        for [a, b, c] in tris.as_chunks::<3>().0 {
            triangles.push([index(a)?, index(b)?, index(c)?]);
        }
        legacy_polygons(polygons, &vertices, &mut triangles)?;
        for [a, b, c, d] in quads.as_chunks::<4>().0 {
            let (a, b, c, d) = (index(a)?, index(b)?, index(c)?, index(d)?);
            triangles.extend([[a, b, c], [a, c, d]]);
        }
        Ok(Some(Self {
            vertices,
            triangles,
        }))
    }

    /// Decode the position and connectivity streams of a geometry blob.
    ///
    /// # Errors
    /// Returns an error for unsupported encodings, streams over 256 MiB,
    /// truncated data, non-finite coordinates or invalid indices.
    pub fn parse(mut bytes: &[u8]) -> Result<Self> {
        let header = take(&mut bytes, 48)?;
        if &header[..16] != b"\x89UDPMESH\r\n\x1a\n\x02\0\0\0" {
            return Err(invalid("unsupported header"));
        }
        let mut streams = [None; 128];
        let mut indices = None;
        let mut i = 0;
        while !bytes.is_empty() {
            let len = usize::try_from(u64::from_le_bytes(array(&mut bytes)?))
                .map_err(|_| invalid("block too large"))?;
            let tag = u32::from_le_bytes(array(&mut bytes)?);
            let block = take(&mut bytes, len)?;
            if tag == 3 {
                if indices.is_some() {
                    return Err(invalid("duplicate directory"));
                }
                indices = Some(directory(block)?);
            } else if tag == 4 && i < streams.len() {
                streams[i] = Some(block);
            }
            i += 1;
        }
        let (v, t) = indices.ok_or_else(|| invalid("no directory"))?;
        let positions = unpack(
            streams[v].ok_or_else(|| invalid("no vertices"))?,
            b"\x82\xa1D\x03\xa1T\x03",
        )?;
        let mut vertices = Vec::with_capacity(positions.len() / 12);
        let mut src = positions.as_slice();
        while !src.is_empty() {
            let mut point = [0.0; 3];
            for x in &mut point {
                *x = f32::from_le_bytes(array(&mut src)?);
                if !x.is_finite() {
                    return Err(invalid("non-finite vertex"));
                }
            }
            vertices.push(point);
        }
        drop(positions);
        let indices = unpack(
            streams[t].ok_or_else(|| invalid("no triangles"))?,
            b"\x82\xa1T\x01\xa1d\x01",
        )?;
        let triangles = connectivity(&indices, vertices.len())?;
        Ok(Self {
            vertices,
            triangles,
        })
    }
}

// Last index absolute, each preceding word the difference to the next index.
// The chain continues across triangle boundaries.
fn connectivity(bytes: &[u8], count: usize) -> Result<Vec<[u32; 3]>> {
    let mut triangles = vec![[0; 3]; bytes.len() / 12];
    let mut next = None;
    for (slot, word) in triangles
        .iter_mut()
        .flatten()
        .rev()
        .zip(bytes.as_chunks::<4>().0.iter().rev())
    {
        let delta = i32::from_le_bytes(*word);
        let index = match next {
            None => i64::from(delta),
            Some(n) => n - i64::from(delta),
        };
        let id = u32::try_from(index).map_err(|_| invalid("invalid vertex index"))?;
        if id as usize >= count {
            return Err(invalid("vertex index out of bounds"));
        }
        *slot = id;
        next = Some(index);
    }
    Ok(triangles)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(out: &mut Vec<u8>, tag: u32, bytes: &[u8]) {
        out.extend((bytes.len() as u64).to_le_bytes());
        out.extend(tag.to_le_bytes());
        out.extend(bytes);
    }

    fn stream(out: &mut Vec<u8>, descriptor: &[u8], data: &[u8]) {
        let mut bytes = Vec::new();
        bytes.extend(u16::try_from(descriptor.len()).unwrap().to_le_bytes());
        bytes.extend(descriptor);
        bytes.extend(u32::try_from(data.len()).unwrap().to_le_bytes());
        let mut packed = Vec::new();
        lzma_rs::lzma_compress(&mut &data[..], &mut packed).unwrap();
        bytes.extend([packed[0], 20]);
        bytes.extend(&packed[13..]);
        block(out, 4, &bytes);
    }

    fn quad(last: i32) -> Vec<u8> {
        let mut blob = b"\x89UDPMESH\r\n\x1a\n\x02".to_vec();
        blob.resize(48, 0);
        block(&mut blob, 3, b"\x82\xa1t\x01\xa1v\x03");
        let indices: Vec<_> = [1, 1, -2, 2, 1, last]
            .into_iter()
            .flat_map(i32::to_le_bytes)
            .collect();
        stream(&mut blob, b"\x82\xa1T\x01\xa1d\x01", &indices);
        block(&mut blob, 1, b"");
        let vertices: Vec<_> = [0., 0., 0., 2., 0., 0., 2., 1., 0., 0., 1., 0.]
            .into_iter()
            .flat_map(f32::to_le_bytes)
            .collect();
        stream(&mut blob, b"\x82\xa1D\x03\xa1T\x03", &vertices);
        blob
    }

    #[test]
    fn concave_legacy_polygons_preserve_both_windings_in_a_vertical_plane() {
        let vertices = [[0., 0.], [2., 0.], [2., 2.], [1., 0.5], [0., 2.]].map(|[y, z]| [3., y, z]);
        let raw = [2, 5, 0, 1, 2, 3, 4, 5, 4, 3, 2, 1, 0].map(Value::U32);
        let mut triangles = Vec::new();
        legacy_polygons(&raw, &vertices, &mut triangles).unwrap();
        assert_eq!(triangles.len(), 6);
        for (face, sign) in triangles.as_chunks::<3>().0.iter().zip([1., -1.]) {
            let mut area = 0.;
            for tri in face {
                let [a, b, c] = tri.map(|i| vertices[i as usize]);
                let twice = (b[1] - a[1]) * (c[2] - a[2]) - (c[1] - a[1]) * (b[2] - a[2]);
                assert!(twice * sign > 0.);
                area += twice / 2.;
            }
            assert_eq!(area, sign * 2.5);
        }
        for prefix in 1..raw.len() {
            assert!(legacy_polygons(&raw[..prefix], &vertices, &mut Vec::new()).is_err());
        }
        for bad in [
            [0, 3, 0, 1, 2],
            [1, 3, 0, 1, 5],
            [1, 3, 0, 1, 0],
            [1, u32::MAX, 0, 1, 2],
        ] {
            assert!(legacy_polygons(&bad.map(Value::U32), &vertices, &mut Vec::new()).is_err());
        }
    }

    #[test]
    fn legacy_polygon_caps_and_quad_sides_round_trip_as_a_closed_prism() {
        let mut record = crate::creation::fresh_record(LEGACY_MESH_BODY).unwrap();
        let body = record.part_mut(LEGACY_MESH_BODY).unwrap();
        let mut points = crate::migrate::fresh("9876957F-F371-400C-A567-C9ACA2E54155").unwrap();
        let ring = [[0f32, 0.], [2., 0.], [2., 2.], [1., 0.5], [0., 2.]];
        let xyz = [0., 3.]
            .into_iter()
            .flat_map(|z| ring.into_iter().flat_map(move |[x, y]| [x, y, z]))
            .map(|x| Value::F32(x.to_bits()))
            .collect();
        points.members[4].1 = Value::Seq(xyz);
        points.members[5].1 = Value::U32(30);
        body.set(Field::Slot(5), Value::Object(points)).unwrap();
        let mut faces = crate::migrate::fresh("E7D27F90-6713-4C47-B69E-23B089A8944D").unwrap();
        let caps = [2, 5, 4, 3, 2, 1, 0, 5, 5, 6, 7, 8, 9];
        faces.members[2].1 = Value::U32(caps.len() as u32);
        faces.members[5].1 = Value::Seq(caps.map(Value::U32).to_vec());
        faces.members[3].1 = Value::U32(20);
        faces.members[6].1 = Value::Seq(
            (0..5)
                .flat_map(|i| {
                    let j = (i + 1) % 5;
                    [i, j, j + 5, i + 5]
                })
                .map(Value::U32)
                .collect(),
        );
        body.set(Field::Slot(6), Value::Object(faces)).unwrap();
        let mesh = ParaMesh::from_legacy_body(&record).unwrap().unwrap();
        assert_eq!(mesh.triangles.len(), 16);
        let geometry = mesh
            .encode_legacy(
                record.part(LEGACY_MESH_BODY).unwrap(),
                "00000000-0000-0000-0000-000000000000",
            )
            .unwrap();
        assert!(geometry.closed);
        assert_eq!(geometry.volume, 7.5);
        assert_eq!(ParaMesh::parse(&geometry.bytes).unwrap(), mesh);
    }

    #[test]
    fn legacy_quads_split_across_the_first_diagonal() {
        let mut record = crate::creation::fresh_record(LEGACY_MESH_BODY).unwrap();
        let body = record.part_mut(LEGACY_MESH_BODY).unwrap();
        let mut points = crate::migrate::fresh("9876957F-F371-400C-A567-C9ACA2E54155").unwrap();
        let input = ParaMesh::parse(&quad(3)).unwrap();
        points.members[4].1 = Value::Seq(
            input
                .vertices
                .iter()
                .flatten()
                .map(|x| Value::F32(x.to_bits()))
                .collect(),
        );
        points.members[5].1 = Value::U32(12);
        body.set(Field::Slot(5), Value::Object(points)).unwrap();
        let mut faces = crate::migrate::fresh("E7D27F90-6713-4C47-B69E-23B089A8944D").unwrap();
        faces.members[3].1 = Value::U32(4);
        faces.members[6].1 = Value::Seq((0..4).map(Value::U32).collect());
        body.set(Field::Slot(6), Value::Object(faces.clone()))
            .unwrap();
        assert_eq!(ParaMesh::from_legacy_body(&record).unwrap(), Some(input));
        faces.members[3].1 = Value::U32(3);
        record
            .part_mut(LEGACY_MESH_BODY)
            .unwrap()
            .set(Field::Slot(6), Value::Object(faces))
            .unwrap();
        assert!(ParaMesh::from_legacy_body(&record).is_err());
    }

    #[test]
    fn directory_and_reverse_deltas_preserve_winding() {
        let mesh = ParaMesh::parse(&quad(3)).unwrap();
        assert_eq!(
            mesh.vertices,
            [[0., 0., 0.], [2., 0., 0.], [2., 1., 0.], [0., 1., 0.]]
        );
        assert_eq!(mesh.triangles, [[0, 1, 2], [0, 2, 3]]);
    }

    #[test]
    fn rejects_partial_blocks_and_bad_indices() {
        let bytes = quad(3);
        for n in 0..bytes.len() {
            assert!(ParaMesh::parse(&bytes[..n]).is_err());
        }
        for last in [2, 4, i32::MIN, i32::MAX] {
            assert!(ParaMesh::parse(&quad(last)).is_err());
        }
        assert!(directory(b"\x82\xa1v\x01\xa1t\xff").is_err());
        assert!(directory(b"\x82\xa1v\x01\xa1v\x02").is_err());
    }
}
