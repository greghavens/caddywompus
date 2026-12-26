//! Drawing exchange metadata carried by neutral-model objects.

use super::boost::{ArchiveReader, ArchiveWriter};
use crate::atf::extension::ExtensionData;
use crate::error::{Result, TranslatorError};

fn begin(key: &str) -> ArchiveWriter {
    let mut w = ArchiveWriter::new();
    for class in [key, "base", "object data"] {
        w.object(class, false);
    }
    w
}

fn read<'a>(bytes: &'a [u8], key: &str) -> Result<ArchiveReader<'a>> {
    let mut r = ArchiveReader::new(bytes)?;
    for class in [key, "base", "object data"] {
        r.object(class)?;
    }
    Ok(r)
}

/// Directory-entry switches independent of the underlying geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EntityFlags {
    /// Entity use, such as annotation or construction geometry.
    pub usage: u8,
    /// Attribute inheritance.
    pub hierarchy: u8,
    /// Physical and logical dependency bits.
    pub subordinate: u8,
}

impl ExtensionData for EntityFlags {
    const TYPE_ID: &'static str = "D41DE096-704B-4068-A5DC-EA274E1CE971";
    fn to_bytes(&self) -> Vec<u8> {
        let mut w = begin("flags");
        for v in [self.usage, self.hierarchy, self.subordinate] {
            w.int(i64::from(v));
        }
        w.finish()
    }
    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut r = read(bytes, "flags")?;
        let mut field = |max: u8| {
            u8::try_from(r.int()?)
                .ok()
                .filter(|&n| n <= max)
                .ok_or_else(|| TranslatorError::invalid("invalid drawing entity flag"))
        };
        Ok(Self {
            usage: field(6)?,
            hierarchy: field(2)?,
            subordinate: field(3)?,
        })
    }
}

/// Associativity group form: unordered or ordered, with or without back pointers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Group(pub i64);

impl ExtensionData for Group {
    const TYPE_ID: &'static str = "7F5F3FF1-C1A2-456E-A541-7FDEA6C2787D";
    fn to_bytes(&self) -> Vec<u8> {
        let mut w = begin("group");
        w.int(self.0);
        w.finish()
    }
    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let form = read(bytes, "group")?.int()?;
        match form {
            1 | 7 | 14 | 15 => Ok(Self(form)),
            _ => Err(TranslatorError::invalid("invalid drawing group form")),
        }
    }
}

/// Common drawing-plane data, in centimeters.
#[derive(Clone, Debug, PartialEq)]
pub struct Planar {
    /// Original directory index.
    pub index: i64,
    /// Entity form.
    pub form: i64,
    /// Line type name.
    pub linetype: String,
    /// Extrusion thickness.
    pub thickness: f64,
    /// Local drawing frame.
    pub plane: cw_math::Matrix4,
}

impl Default for Planar {
    fn default() -> Self {
        Self {
            index: 0,
            form: 0,
            linetype: String::new(),
            thickness: 0.,
            plane: cw_math::Matrix4::IDENTITY,
        }
    }
}

impl Planar {
    fn write(&self, classes: &[&str]) -> ArchiveWriter {
        let mut w = ArchiveWriter::new();
        for &key in classes
            .iter()
            .chain(&["planar", "entity", "object", "base", "object data"])
        {
            w.object(key, false);
        }
        w.int(self.index);
        w.int(self.form);
        w.string(&self.linetype);
        w.double(self.thickness);
        w.object("matrix", false);
        for v in self.plane.m.iter().flatten() {
            w.double(*v);
        }
        w
    }
    fn read(r: &mut ArchiveReader<'_>, classes: &[&str]) -> Result<Self> {
        for &key in classes
            .iter()
            .chain(&["planar", "entity", "object", "base", "object data"])
        {
            r.object(key)?;
        }
        let mut p = Self {
            index: r.int()?,
            form: r.int()?,
            linetype: r.string()?,
            thickness: finite(r)?,
            ..Default::default()
        };
        r.object("matrix")?;
        for v in p.plane.m.iter_mut().flatten() {
            *v = finite(r)?;
        }
        Ok(p)
    }
}

fn finite(r: &mut ArchiveReader<'_>) -> Result<f64> {
    let x = r.double()?;
    if x.is_finite() {
        Ok(x)
    } else {
        Err(TranslatorError::invalid("non-finite drawing coordinate"))
    }
}

fn write_pair(w: &mut ArchiveWriter, point: [f64; 2]) {
    w.object("pair", false);
    for x in point {
        w.double(x);
    }
}

fn read_pair(r: &mut ArchiveReader<'_>) -> Result<[f64; 2]> {
    r.object("pair")?;
    Ok([finite(r)?, finite(r)?])
}

/// Planar path shared by witness lines and leaders.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CopiousPair {
    /// Placement and line properties.
    pub planar: Planar,
    /// Common elevation.
    pub z: f64,
    /// Vertices in local coordinates.
    pub points: Vec<[f64; 2]>,
}

impl CopiousPair {
    fn write(&self, classes: &[&str]) -> ArchiveWriter {
        let mut w = self.planar.write(classes);
        w.double(self.z);
        w.pointer("pairs", false, true);
        w.collection(self.points.len());
        for &point in &self.points {
            write_pair(&mut w, point);
        }
        w
    }
    fn read(r: &mut ArchiveReader<'_>, classes: &[&str]) -> Result<Self> {
        let planar = Planar::read(r, classes)?;
        let z = finite(r)?;
        let mut points = Vec::new();
        if r.pointer(Some("pairs"))? != super::boost::PointerTarget::Null {
            for _ in 0..r.collection()? {
                points.push(read_pair(r)?);
            }
        }
        Ok(Self { planar, z, points })
    }
}

impl ExtensionData for CopiousPair {
    const TYPE_ID: &'static str = "CFDA264D-6749-49B2-BB67-A8E7836CB569";
    fn to_bytes(&self) -> Vec<u8> {
        self.write(&["pairs path"]).finish()
    }
    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        Self::read(&mut ArchiveReader::new(bytes)?, &["pairs path"])
    }
    fn transform_by(&mut self, m: &cw_math::Matrix4) {
        self.planar.plane = *m * self.planar.plane;
    }
}

/// A leader arrow and its successive line endpoints.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Leader {
    /// Path following the arrow.
    pub path: CopiousPair,
    /// Arrow tip.
    pub tip: [f64; 2],
    /// Arrow height.
    pub height: f64,
    /// Arrow width.
    pub width: f64,
}

impl ExtensionData for Leader {
    const TYPE_ID: &'static str = "0824DA75-3D0D-423E-84C1-1D8AEB6B1517";
    fn to_bytes(&self) -> Vec<u8> {
        let mut w = self.path.write(&["leader", "pairs path"]);
        write_pair(&mut w, self.tip);
        w.double(self.height);
        w.double(self.width);
        w.finish()
    }
    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut r = ArchiveReader::new(bytes)?;
        Ok(Self {
            path: CopiousPair::read(&mut r, &["leader", "pairs path"])?,
            tip: read_pair(&mut r)?,
            height: finite(&mut r)?,
            width: finite(&mut r)?,
        })
    }
    fn transform_by(&mut self, m: &cw_math::Matrix4) {
        self.path.transform_by(m);
    }
}

/// Dimension geometry accompanying an annotation's text and leader paths.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Dimension {
    /// Drawing plane and form.
    pub planar: Planar,
    /// Dimension entity number.
    pub kind: i64,
    /// Center or vertex.
    pub point: [f64; 2],
    /// Angular dimension arc radius.
    pub radius: f64,
}

impl ExtensionData for Dimension {
    const TYPE_ID: &'static str = "8F32A9D1-95A4-49D0-9581-580755F79A71";
    fn to_bytes(&self) -> Vec<u8> {
        let mut w = self.planar.write(&["dimension"]);
        w.int(self.kind);
        write_pair(&mut w, self.point);
        w.double(self.radius);
        w.finish()
    }
    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut r = ArchiveReader::new(bytes)?;
        Ok(Self {
            planar: Planar::read(&mut r, &["dimension"])?,
            kind: r.int()?,
            point: read_pair(&mut r)?,
            radius: finite(&mut r)?,
        })
    }
    fn transform_by(&mut self, m: &cw_math::Matrix4) {
        self.planar.plane = *m * self.planar.plane;
    }
}
