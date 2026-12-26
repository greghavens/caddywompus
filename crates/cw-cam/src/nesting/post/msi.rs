//! Saw nest exchange using little-endian sequential unformatted records.
//! Keep unknown tables as bytes, including padding and fixed-width identifiers.

/// A table descriptor and the corresponding unformatted payload.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Table {
    /// Number of scalar values in the logical table.
    pub count: u32,
    /// Width of one scalar or character field in bytes.
    pub width: u32,
    /// Payload without the leading and trailing record markers.
    pub bytes: Vec<u8>,
}

/// Tables belonging to one part in file order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Part {
    /// Nine legacy tables or fourteen core tables followed by extensions.
    pub tables: Vec<Table>,
}

fn word(data: &[u8]) -> Result<u32, String> {
    Ok(u32::from_le_bytes(
        data.try_into().map_err(|_| "invalid record word")?,
    ))
}

fn record<'a>(input: &mut &'a [u8]) -> Result<&'a [u8], String> {
    let (header, rest) = input.split_at_checked(4).ok_or("missing record marker")?;
    let size = word(header)?;
    if size > i32::MAX as u32 {
        return Err("unsupported continued record".into());
    }
    let (payload, tail) = rest.split_at_checked(size as usize).ok_or("short record")?;
    let (trailer, rest) = tail.split_at_checked(4).ok_or("missing record trailer")?;
    if trailer != header {
        return Err("mismatched record markers".into());
    }
    *input = rest;
    Ok(payload)
}

fn append(out: &mut Vec<u8>, data: &[u8]) {
    let size = (data.len() as u32).to_le_bytes();
    out.extend_from_slice(&size);
    out.extend_from_slice(data);
    out.extend_from_slice(&size);
}

fn check_count(n: usize) -> Result<(), String> {
    if n == 9 || (14..=i32::MAX as usize).contains(&n) {
        Ok(())
    } else {
        Err("invalid part table count".into())
    }
}

fn size(index: usize, count: u32, width: u32) -> Result<usize, String> {
    // Each core table has a fixed scalar type and row stride.
    let (stride, required) = match index {
        0 | 5 | 6 => (3, 4),
        1 => (5, 2),
        2 => (6, 2),
        3 => (6, 4),
        4 if count == 1 => (1, 16),
        4 => return Err("missing part identifier".into()),
        7 | 8 | 12 => (1, 2),
        9 => (4, 4),
        10 => (3, 2),
        11 | 13 | 14 | 15 => (1, 4),
        _ => (1, width),
    };
    if width == 0 || width != required || !count.is_multiple_of(stride) {
        return Err(format!("invalid table descriptor at {index}"));
    }
    // The fourth descriptor counts six reals per row but each row
    // contains an additional pair of reals on disk.
    let bytes = if index == 3 {
        (count / 6).checked_mul(32)
    } else {
        count.checked_mul(width)
    };
    bytes
        .filter(|n| *n <= i32::MAX as u32)
        .map(|n| n as usize)
        .ok_or_else(|| "part table too large".into())
}

impl Part {
    /// Return point triples from the first table without converting file units.
    pub fn points(&self) -> Result<Vec<[f32; 3]>, String> {
        let table = self.tables.first().ok_or("missing point table")?;
        if size(0, table.count, table.width)? != table.bytes.len() {
            return Err("invalid point data".into());
        }
        Ok(table
            .bytes
            .as_chunks::<12>()
            .0
            .iter()
            .map(|p| {
                p.as_chunks::<4>()
                    .0
                    .first_chunk::<3>()
                    .expect("three coordinates")
                    .map(f32::from_le_bytes)
            })
            .collect())
    }

    /// Read all parts, consuming the input exactly. Empty tables omit
    /// their data record. Reject truncated or inconsistent descriptors.
    pub fn read(mut data: &[u8]) -> Result<Vec<Self>, String> {
        let mut parts = Vec::new();
        while !data.is_empty() {
            let n = word(record(&mut data)?)? as usize;
            check_count(n)?;
            if n > data.len() / 16 {
                return Err("truncated part descriptors".into());
            }
            let mut tables = Vec::new();
            for i in 0..n {
                let desc = record(&mut data)?;
                let (a, b) = desc
                    .split_at_checked(4)
                    .ok_or("invalid part table descriptor")?;
                let (count, width) = (word(a)?, word(b)?);
                let len = size(i, count, width)?;
                let payload = if len == 0 {
                    &[][..]
                } else {
                    record(&mut data)?
                };
                if payload.len() != len {
                    return Err(format!("unexpected table length at {i}"));
                }
                tables.push(Table {
                    count,
                    width,
                    bytes: payload.to_vec(),
                });
            }
            parts.push(Self { tables });
        }
        if parts.is_empty() {
            return Err("missing MSI parts".into());
        }
        Ok(parts)
    }

    /// Encode a complete part stream, rejecting inconsistent tables.
    pub fn write(parts: &[Self]) -> Result<Vec<u8>, String> {
        if parts.is_empty() {
            return Err("missing MSI parts".into());
        }
        let mut out = Vec::new();
        for part in parts {
            check_count(part.tables.len())?;
            append(&mut out, &(part.tables.len() as u32).to_le_bytes());
            for (i, t) in part.tables.iter().enumerate() {
                if size(i, t.count, t.width)? != t.bytes.len() {
                    return Err(format!("unexpected table length at {i}"));
                }
                append(
                    &mut out,
                    &[t.count.to_le_bytes(), t.width.to_le_bytes()].concat(),
                );
                if !t.bytes.is_empty() {
                    append(&mut out, &t.bytes);
                }
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
pub(super) fn example() -> Part {
    let mut tables: Vec<_> = [4, 2, 2, 4, 16, 4, 4, 2, 2, 4, 2, 4, 2, 4, 4, 4, 4]
        .into_iter()
        .map(|width| Table {
            count: 0,
            width,
            bytes: Vec::new(),
        })
        .collect();
    tables[0].count = 6;
    tables[0].bytes = [0f32, 0., 0., 1., 2., 3.]
        .into_iter()
        .flat_map(f32::to_le_bytes)
        .collect();
    tables[3].count = 6;
    tables[3].bytes = vec![0; 32];
    tables[4].count = 1;
    tables[4].bytes = b"EXAMPLE         ".to_vec();
    tables[16].count = 1;
    tables[16].bytes = vec![0, 255, 0, 7];
    Part { tables }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn record_lengths_and_extensions() {
        let full = example();
        let mut legacy = full.clone();
        legacy.tables.truncate(9);
        let bytes = Part::write(&[legacy.clone(), full.clone()]).unwrap();
        assert_eq!(&bytes[..12], &[4, 0, 0, 0, 9, 0, 0, 0, 4, 0, 0, 0]);
        let parts = Part::read(&bytes).unwrap();
        assert_eq!(parts, [legacy, full]);
        assert_eq!(parts[0].points().unwrap()[1], [1., 2., 3.]);
        assert_eq!(Part::write(&parts).unwrap(), bytes);
        let mut bytes = Part::write(&parts[1..]).unwrap();
        for end in 0..bytes.len() {
            assert!(Part::read(&bytes[..end]).is_err());
        }
        bytes[8] = 0;
        assert!(Part::read(&bytes).is_err());
    }
}
