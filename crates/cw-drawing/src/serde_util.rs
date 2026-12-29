//! Serialisation helpers for geometry types of other crates (used through
//! `#[serde(with = ...)]` in the drawing file format).

use cw_math::{Point2, Vector2, Vector3};
use serde::{Deserialize, Deserializer, Serialize, Serializer};

/// A file path as its text when it is valid UTF-8, otherwise as `{"bytes": [...]}` holding
/// its bytes exactly (a Unix path can hold any byte but `/` and NUL). Reads either form.
pub mod os_path {
    use super::*;
    use std::path::PathBuf;

    #[derive(Serialize, Deserialize)]
    #[serde(untagged)]
    enum Stored {
        Text(String),
        Bytes { bytes: Vec<u8> },
    }

    /// Writes the path.
    pub fn serialize<S: Serializer>(p: &std::path::Path, s: S) -> Result<S::Ok, S::Error> {
        match p.to_str() {
            Some(t) => Stored::Text(t.to_owned()).serialize(s),
            None => Stored::Bytes {
                bytes: p.as_os_str().as_encoded_bytes().to_vec(),
            }
            .serialize(s),
        }
    }

    /// Reads the path.
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<PathBuf, D::Error> {
        Ok(match Stored::deserialize(d)? {
            Stored::Text(t) => PathBuf::from(t),
            Stored::Bytes { bytes } => {
                #[cfg(unix)]
                {
                    use std::os::unix::ffi::OsStringExt;
                    PathBuf::from(std::ffi::OsString::from_vec(bytes))
                }
                #[cfg(not(unix))]
                {
                    PathBuf::from(String::from_utf8_lossy(&bytes).into_owned())
                }
            }
        })
    }
}

/// `Point2` as `[x, y]`.
pub mod p2 {
    use super::*;

    /// Writes `[x, y]`.
    pub fn serialize<S: Serializer>(p: &Point2, s: S) -> Result<S::Ok, S::Error> {
        [p.x, p.y].serialize(s)
    }

    /// Reads `[x, y]`.
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Point2, D::Error> {
        let [x, y] = <[f64; 2]>::deserialize(d)?;
        Ok(Point2::new(x, y))
    }
}

/// `Option<Point2>` as `null` or `[x, y]`.
pub mod opt_p2 {
    use super::*;

    /// Writes the point or null.
    pub fn serialize<S: Serializer>(p: &Option<Point2>, s: S) -> Result<S::Ok, S::Error> {
        p.map(|p| [p.x, p.y]).serialize(s)
    }

    /// Reads the point or null.
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Option<Point2>, D::Error> {
        Ok(Option::<[f64; 2]>::deserialize(d)?.map(|[x, y]| Point2::new(x, y)))
    }
}

/// `Vec<Point2>` as a list of `[x, y]`.
pub mod vec_p2 {
    use super::*;

    /// Writes the points.
    pub fn serialize<S: Serializer>(v: &[Point2], s: S) -> Result<S::Ok, S::Error> {
        v.iter()
            .map(|p| [p.x, p.y])
            .collect::<Vec<_>>()
            .serialize(s)
    }

    /// Reads the points.
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Vec<Point2>, D::Error> {
        Ok(Vec::<[f64; 2]>::deserialize(d)?
            .into_iter()
            .map(|[x, y]| Point2::new(x, y))
            .collect())
    }
}

/// `Vec<(Point2, Point2)>` as a list of `[x0, y0, x1, y1]`.
pub mod vec_seg {
    use super::*;

    /// Writes the segments.
    pub fn serialize<S: Serializer>(v: &[(Point2, Point2)], s: S) -> Result<S::Ok, S::Error> {
        v.iter()
            .map(|(a, b)| [a.x, a.y, b.x, b.y])
            .collect::<Vec<_>>()
            .serialize(s)
    }

    /// Reads the segments.
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Vec<(Point2, Point2)>, D::Error> {
        Ok(Vec::<[f64; 4]>::deserialize(d)?
            .into_iter()
            .map(|[a, b, c, e]| (Point2::new(a, b), Point2::new(c, e)))
            .collect())
    }
}

/// `Vector2` as `[x, y]`.
pub mod v2 {
    use super::*;

    /// Writes `[x, y]`.
    pub fn serialize<S: Serializer>(v: &Vector2, s: S) -> Result<S::Ok, S::Error> {
        [v.x, v.y].serialize(s)
    }

    /// Reads `[x, y]`.
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Vector2, D::Error> {
        let [x, y] = <[f64; 2]>::deserialize(d)?;
        Ok(Vector2::new(x, y))
    }
}

/// `Vector3` as `[x, y, z]`.
pub mod v3 {
    use super::*;

    /// Writes `[x, y, z]`.
    pub fn serialize<S: Serializer>(v: &Vector3, s: S) -> Result<S::Ok, S::Error> {
        [v.x, v.y, v.z].serialize(s)
    }

    /// Reads `[x, y, z]`.
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Vector3, D::Error> {
        let [x, y, z] = <[f64; 3]>::deserialize(d)?;
        Ok(Vector3::new(x, y, z))
    }
}

/// Topology ids as their raw index.
pub mod edge_id {
    use super::*;
    use cw_topology::EdgeId;

    /// Writes the index.
    pub fn serialize<S: Serializer>(v: &EdgeId, s: S) -> Result<S::Ok, S::Error> {
        v.index().serialize(s)
    }

    /// Reads the index.
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<EdgeId, D::Error> {
        Ok(EdgeId::new(u32::deserialize(d)?))
    }
}

/// Face ids as their raw index.
pub mod face_id {
    use super::*;
    use cw_topology::FaceId;

    /// Writes the index.
    pub fn serialize<S: Serializer>(v: &FaceId, s: S) -> Result<S::Ok, S::Error> {
        v.index().serialize(s)
    }

    /// Reads the index.
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<FaceId, D::Error> {
        Ok(FaceId::new(u32::deserialize(d)?))
    }
}

/// Shared bytes (`Arc<Vec<u8>>`) as a lower-case hexadecimal string.
pub mod arc_bytes {
    use super::*;
    use std::fmt::Write as _;
    use std::sync::Arc;

    /// Writes the bytes as hex.
    pub fn serialize<S: Serializer>(b: &Arc<Vec<u8>>, s: S) -> Result<S::Ok, S::Error> {
        let mut out = String::with_capacity(b.len() * 2);
        for x in b.iter() {
            let _ = write!(out, "{x:02x}");
        }
        out.serialize(s)
    }

    /// Reads hex bytes.
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Arc<Vec<u8>>, D::Error> {
        let text = String::deserialize(d)?;
        if text.len() % 2 != 0 {
            return Err(serde::de::Error::custom("odd hex length"));
        }
        (0..text.len())
            .step_by(2)
            .map(|i| {
                text.get(i..i + 2)
                    .and_then(|h| u8::from_str_radix(h, 16).ok())
                    .ok_or_else(|| serde::de::Error::custom("bad hex digit"))
            })
            .collect::<Result<Vec<u8>, _>>()
            .map(Arc::new)
    }
}
