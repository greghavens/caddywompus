//! Geometry streams for mesh bodies converted from inline arrays.

use super::{ParaMesh, invalid, legacy_array};
use crate::asset_migrate::MigratedPart;
use crate::error::Result;
use crate::members::Value;
use crate::migrate::Field;
use crate::migrators::random_uuid;
use std::collections::{BTreeMap, BTreeSet};

fn varint(out: &mut Vec<u8>, mut n: usize) {
    while n >= 128 {
        out.push((n as u8 & 127) | 128);
        n >>= 7;
    }
    out.push(n as u8);
}
fn field(out: &mut Vec<u8>, number: usize, data: &[u8]) {
    varint(out, number * 8 + 2);
    varint(out, data.len());
    out.extend(data);
}

fn block(out: &mut Vec<u8>, tag: u32, data: &[u8]) {
    out.extend((data.len() as u64).to_le_bytes());
    out.extend(tag.to_le_bytes());
    out.extend(data);
}

fn stream(out: &mut Vec<u8>, layout: &[u8], bytes: &[u8]) -> Result<()> {
    if bytes.len() > 256 * 1024 * 1024 {
        return Err(invalid("mesh stream too large"));
    }
    let mut data = Vec::new();
    data.extend((layout.len() as u16).to_le_bytes());
    data.extend(layout);
    data.extend((bytes.len() as u32).to_le_bytes());
    if !bytes.is_empty() {
        let mut packed = Vec::new();
        lzma_rs::lzma_compress_with_options(
            &mut &bytes[..],
            &mut packed,
            &lzma_rs::compress::Options {
                unpacked_size: lzma_rs::compress::UnpackedSize::WriteToHeader(Some(
                    bytes.len() as u64
                )),
            },
        )
        .map_err(crate::error::F3dError::Io)?;
        let dictionary = u32::from_le_bytes(packed[1..5].try_into().unwrap());
        data.extend([packed[0], dictionary.ilog2() as u8]);
        data.extend(&packed[13..]);
    }
    block(out, 4, &data);
    Ok(())
}

fn indices(out: &mut Vec<u8>, items: impl IntoIterator<Item = u32>) -> Result<()> {
    let mut bytes = Vec::new();
    let mut it = items.into_iter().peekable();
    while let Some(i) = it.next() {
        let delta = it.peek().map_or(i, |j| j.wrapping_sub(i));
        bytes.extend(delta.to_le_bytes());
    }
    stream(out, b"\x82\xa1T\x01\xa1d\x01", &bytes)
}

fn vertex_normal([x, y, z]: [f64; 3]) -> [f32; 2] {
    let sum = x.abs() + y.abs() + z.abs();
    if sum == 0. {
        return [0.; 2];
    }
    let (x, y) = (x / sum, y / sum);
    if z < 0. {
        [
            ((1. - y.abs()).copysign(x)) as f32,
            ((1. - x.abs()).copysign(y)) as f32,
        ]
    } else {
        [x as f32, y as f32]
    }
}

fn metadata(uuid: &str, groups: &[u32], quads: bool) -> Vec<u8> {
    let mut data = Vec::new();
    let mut attribute = Vec::new();
    field(&mut attribute, 3, random_uuid().as_bytes());
    field(&mut attribute, 5, b"\x08\x05\x12\x02r0");
    field(&mut data, 4, &attribute);
    let mut attribute = Vec::new();
    field(&mut attribute, 5, b"\x08\x07\x12\x02r2");
    for group in groups.iter().copied().collect::<BTreeSet<_>>() {
        let mut entry = vec![8];
        varint(&mut entry, group as usize);
        field(&mut entry, 2, random_uuid().as_bytes());
        field(&mut attribute, 6, &entry);
    }
    field(&mut data, 5, &attribute);
    if quads {
        let mut attribute = vec![16, 3];
        field(&mut attribute, 3, random_uuid().as_bytes());
        field(&mut attribute, 5, b"\x08\x07\x12\x02r3");
        field(&mut data, 5, &attribute);
    }
    field(&mut data, 7, b"\x22\x02r1");
    let mut property = Vec::new();
    field(&mut property, 1, b"fusion_uuid");
    field(&mut property, 3, uuid.as_bytes());
    field(&mut data, 8, &property);
    data.extend([72, 1]);
    field(&mut data, 12, random_uuid().as_bytes());
    field(&mut data, 21, b"v");
    field(&mut data, 22, b"t");
    data
}

pub(crate) struct Geometry {
    pub bytes: Vec<u8>,
    pub volume: f64,
    pub center: [f64; 3],
    pub closed: bool,
}

fn groups(body: &MigratedPart, count: usize) -> Result<(Vec<u32>, usize)> {
    let Some(Value::Object(faces)) = body.get(Field::Slot(6)) else {
        return Err(invalid("missing legacy faces"));
    };
    let start = if faces.version == 0 { 0 } else { 2 };
    let quads = legacy_array(faces, start + 4, start + 1)?.len() / 4;
    let raw = if start == 0 {
        &[][..]
    } else {
        legacy_array(faces, 0, 1)?
    };
    let triangles = legacy_array(faces, start + 5, start + 2)?.len() / 3;
    if triangles + 2 * quads > count {
        return Err(invalid("invalid legacy facet count"));
    }
    let mut groups = expand_runs(raw, triangles)?;
    groups.resize(count, 0);
    Ok((groups, quads))
}

// Runs cover only the original triangles. Quad pairs get their own attribute.
fn expand_runs(raw: &[Value], triangles: usize) -> Result<Vec<u32>> {
    let mut groups = Vec::with_capacity(triangles);
    for run in raw.chunks(2) {
        let [Value::U32(len), Value::U32(group)] = run else {
            return Err(invalid("invalid mesh group run"));
        };
        let end = groups.len().saturating_add(*len as usize).min(triangles);
        groups.resize(end, *group);
    }
    groups.resize(triangles, 0);
    Ok(groups)
}

impl ParaMesh {
    pub(crate) fn encode_legacy(&self, body: &MigratedPart, uuid: &str) -> Result<Geometry> {
        let (groups, quads) = groups(body, self.triangles.len())?;
        let mut bounds = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
        let mut vertices = Vec::new();
        for p in &self.vertices {
            for (i, &x) in p.iter().enumerate() {
                bounds[0][i] = bounds[0][i].min(f64::from(x));
                bounds[1][i] = bounds[1][i].max(f64::from(x));
                vertices.extend(x.to_le_bytes());
            }
        }
        if vertices.is_empty() {
            return Err(invalid("empty legacy mesh"));
        }
        let center = std::array::from_fn(|i| (bounds[0][i] + bounds[1][i]) * 0.5);
        let mut normals = vec![[0.; 3]; self.vertices.len()];
        let mut edges = BTreeMap::new();
        let mut volume = 0.;
        for (fi, triangle) in self.triangles.iter().enumerate() {
            let [a, b, c] = triangle.map(|i| self.vertices[i as usize].map(f64::from));
            let mut n = [0.; 3];
            for i in 0..3 {
                let (j, k) = ((i + 1) % 3, (i + 2) % 3);
                n[i] = (b[j] - a[j]) * (c[k] - a[k]) - (b[k] - a[k]) * (c[j] - a[j]);
                volume += a[i] * n[i];
            }
            let length = n.iter().map(|x| x * x).sum::<f64>().sqrt();
            if length > 0. {
                n = n.map(|x| x / length);
            }
            for i in 0..3 {
                let (x, y) = (triangle[i], triangle[(i + 1) % 3]);
                for (v, d) in normals[x as usize].iter_mut().zip(n) {
                    *v += d;
                }
                let edge = edges
                    .entry([x.min(y), x.max(y)])
                    .or_insert((0usize, n, groups[fi], false));
                edge.0 += 1;
                edge.3 |= edge.2 != groups[fi]
                    || n.iter().zip(edge.1).map(|(a, b)| a * b).sum::<f64>()
                        < std::f64::consts::FRAC_1_SQRT_2;
            }
        }
        let closed = edges.values().all(|e| e.0 == 2);
        let sharp = edges
            .into_iter()
            .filter(|(_, e)| e.0 != 2 || e.3)
            .flat_map(|(key, _)| key);
        let mut out = b"\x89UDPMESH\r\n\x1a\n\x02".to_vec();
        out.resize(48, 0);
        block(&mut out, 1, &metadata(uuid, &groups, quads > 0));
        let mut directory = vec![if quads == 0 { 0x85 } else { 0x86 }];
        directory.extend(b"\xa2r0\x04\xa2r1\x05\xa2r2\x06");
        if quads > 0 {
            directory.extend(b"\xa2r3\x07");
        }
        directory.extend(b"\xa1t\x03\xa1v\x02");
        block(&mut out, 3, &directory);
        stream(&mut out, b"\x82\xa1D\x03\xa1T\x03", &vertices)?;
        indices(&mut out, self.triangles.iter().flatten().copied())?;
        let normal_data: Vec<u8> = normals
            .into_iter()
            .flat_map(vertex_normal)
            .flat_map(f32::to_le_bytes)
            .collect();
        stream(&mut out, b"\x83\xa1D\x03\xa1T\x03\xa1U\xc3", &normal_data)?;
        indices(&mut out, sharp)?;
        indices(&mut out, groups)?;
        if quads != 0 {
            indices(
                &mut out,
                std::iter::repeat_n(0, self.triangles.len() - 2 * quads)
                    .chain((1..=quads as u32).flat_map(|n| [n, n])),
            )?;
        }
        Ok(Geometry {
            bytes: out,
            volume: (volume / 6.).abs(),
            center,
            closed,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn legacy_group_runs_are_bounded_by_triangle_count() {
        let runs = [0, 9, 2, 11, 4, 13, u32::MAX, 15].map(Value::U32);
        assert_eq!(expand_runs(&runs, 7).unwrap(), [11, 11, 13, 13, 13, 13, 15]);
        assert_eq!(expand_runs(&runs[..4], 3).unwrap(), [11, 11, 0]);
        assert!(expand_runs(&runs, 0).unwrap().is_empty());
        assert!(expand_runs(&runs[..3], 1).is_err());
    }
}
