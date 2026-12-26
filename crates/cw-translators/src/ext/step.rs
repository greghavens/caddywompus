//! `atf_step_extension_data` (§5.4): the CAx-IF validation properties and the
//! user-defined attributes a STEP file carries, as Boost text archives.
//!
//! The STEP reader attaches validation properties when the consumer accepts their type
//! id; the writer never writes them. Validation properties are a list of polymorphic
//! pointers whose classes share a chain of bases (common, geometry with its length-unit
//! code, bounded with centroid and independent-geometry flag); points and boxes are
//! plain members. The concrete classes are never tracked.

use cw_math::Point3;

use super::boost::{ArchiveReader, ArchiveWriter, PointerTarget};
use crate::atf::extension::ExtensionData;
use crate::error::{Result, TranslatorError};

/// The validation-properties extension type id.
pub const VALIDATION_PROPERTIES_TYPE_ID: &str = "EF759BB1-C155-4692-B366-29F387356E74";

/// The user-defined-attributes extension type id.
pub const UDA_TYPE_ID: &str = "F6F624B3-49A0-4D33-8D76-0982EF29EDC3";

/// Export names of the concrete validation-property classes.
pub mod class_names {
    /// Assembly properties.
    pub const ASSEMBLY: &str = "STEPExtensionData::AssemblyValidationProperties";
    /// Curve properties.
    pub const CURVE: &str = "STEPExtensionData::CurveGeomValidationProperties";
    /// Surface properties.
    pub const SURFACE: &str = "STEPExtensionData::SurfaceGeomValidationProperties";
    /// Solid properties.
    pub const SOLID: &str = "STEPExtensionData::SolidGeomValidationProperties";
    /// Point-set properties.
    pub const POINT: &str = "STEPExtensionData::PointGeomValidationProperties";
    /// Bounding-box properties.
    pub const BOUNDING_BOX: &str = "STEPExtensionData::BoundingBoxValidationProperties";
}

// Keys of the classes that are saved by value only (never by name).
const KEY_PROPERTY_LIST: &str = "validation property list";
const KEY_COMMON: &str = "validation common";
const KEY_GEOMETRY: &str = "validation geometry";
const KEY_BOUNDED: &str = "validation bounded";
const KEY_POSITION: &str = "position";
const KEY_BOX: &str = "box";
const KEY_GROUP_LIST: &str = "uda group list";
const KEY_GROUP: &str = "uda group";
const KEY_ATTRIBUTE_LIST: &str = "uda attribute list";
const KEY_ATTRIBUTE: &str = "uda attribute";

fn bad(msg: impl Into<String>) -> TranslatorError {
    TranslatorError::parse(msg)
}

/// The members of the bounded base: a centroid, when known, and whether the geometry
/// is independent (not part of a solid).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bounded {
    /// The centroid.
    pub centroid: Option<Point3>,
    /// True for independent curves and surfaces.
    pub independent_geometry: bool,
}

/// One validation property set; `length_unit` is the geometry base's length-unit code
/// (0 by default).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ValidationProperty {
    /// `CurveGeomValidationProperties`.
    Curve {
        /// The length-unit code.
        length_unit: i32,
        /// The bounded base.
        bounded: Bounded,
        /// The curve length.
        length: Option<f64>,
    },
    /// `SurfaceGeomValidationProperties`.
    Surface {
        /// The length-unit code.
        length_unit: i32,
        /// The bounded base.
        bounded: Bounded,
        /// The area.
        area: Option<f64>,
    },
    /// `SolidGeomValidationProperties` (a surface set plus volume and wetted area).
    Solid {
        /// The length-unit code.
        length_unit: i32,
        /// The bounded base.
        bounded: Bounded,
        /// The surface area.
        area: Option<f64>,
        /// The volume.
        volume: Option<f64>,
        /// The wetted area.
        wetted_area: Option<f64>,
    },
    /// `PointGeomValidationProperties`.
    PointSet {
        /// The length-unit code.
        length_unit: i32,
        /// The point count.
        count: u64,
        /// The centroid.
        centroid: Option<Point3>,
    },
    /// `BoundingBoxValidationProperties`.
    BoundingBox {
        /// The length-unit code.
        length_unit: i32,
        /// The minimum corner.
        min: Point3,
        /// The maximum corner.
        max: Point3,
    },
    /// `AssemblyValidationProperties`.
    Assembly {
        /// The length-unit code.
        length_unit: i32,
        /// The number of children.
        children: i32,
        /// The centroid of the notional solids.
        notional_solids_centroid: Option<Point3>,
    },
}

impl ValidationProperty {
    /// The export name of the property's class.
    #[must_use]
    pub const fn class_name(&self) -> &'static str {
        match self {
            Self::Curve { .. } => class_names::CURVE,
            Self::Surface { .. } => class_names::SURFACE,
            Self::Solid { .. } => class_names::SOLID,
            Self::PointSet { .. } => class_names::POINT,
            Self::BoundingBox { .. } => class_names::BOUNDING_BOX,
            Self::Assembly { .. } => class_names::ASSEMBLY,
        }
    }

    const fn length_unit(&self) -> i32 {
        match *self {
            Self::Curve { length_unit, .. }
            | Self::Surface { length_unit, .. }
            | Self::Solid { length_unit, .. }
            | Self::PointSet { length_unit, .. }
            | Self::BoundingBox { length_unit, .. }
            | Self::Assembly { length_unit, .. } => length_unit,
        }
    }

    /// Scales the lengths by `f` (areas by f², volumes by f³).
    pub fn scale(&mut self, f: f64) {
        let p = |c: &mut Option<Point3>| {
            if let Some(c) = c {
                *c = Point3::new(c.x * f, c.y * f, c.z * f);
            }
        };
        match self {
            Self::Curve {
                bounded, length, ..
            } => {
                p(&mut bounded.centroid);
                if let Some(l) = length {
                    *l *= f;
                }
            }
            Self::Surface { bounded, area, .. } => {
                p(&mut bounded.centroid);
                if let Some(a) = area {
                    *a *= f * f;
                }
            }
            Self::Solid {
                bounded,
                area,
                volume,
                wetted_area,
                ..
            } => {
                p(&mut bounded.centroid);
                for a in [area, wetted_area].into_iter().flatten() {
                    *a *= f * f;
                }
                if let Some(v) = volume {
                    *v *= f * f * f;
                }
            }
            Self::PointSet { centroid, .. }
            | Self::Assembly {
                notional_solids_centroid: centroid,
                ..
            } => p(centroid),
            Self::BoundingBox { min, max, .. } => {
                *min = Point3::new(min.x * f, min.y * f, min.z * f);
                *max = Point3::new(max.x * f, max.y * f, max.z * f);
            }
        }
    }
}

fn write_point(w: &mut ArchiveWriter, p: Point3) {
    w.object(KEY_POSITION, false);
    w.double(p.x);
    w.double(p.y);
    w.double(p.z);
}

fn read_point(r: &mut ArchiveReader<'_>) -> Result<Point3> {
    r.object(KEY_POSITION)?;
    Ok(Point3::new(r.double()?, r.double()?, r.double()?))
}

fn write_opt_point(w: &mut ArchiveWriter, p: Option<Point3>) {
    w.boolean(p.is_some());
    if let Some(p) = p {
        write_point(w, p);
    }
}

fn read_opt_point(r: &mut ArchiveReader<'_>) -> Result<Option<Point3>> {
    Ok(if r.boolean()? {
        Some(read_point(r)?)
    } else {
        None
    })
}

fn write_opt_double(w: &mut ArchiveWriter, v: Option<f64>) {
    w.boolean(v.is_some());
    if let Some(v) = v {
        w.double(v);
    }
}

fn read_opt_double(r: &mut ArchiveReader<'_>) -> Result<Option<f64>> {
    Ok(if r.boolean()? {
        Some(r.double()?)
    } else {
        None
    })
}

/// The geometry base: the common base (no members), then the length-unit code.
fn write_geometry(w: &mut ArchiveWriter, length_unit: i32) {
    w.object(KEY_GEOMETRY, false);
    w.object(KEY_COMMON, false);
    w.int(i64::from(length_unit));
}

fn read_geometry(r: &mut ArchiveReader<'_>) -> Result<i32> {
    r.object(KEY_GEOMETRY)?;
    r.object(KEY_COMMON)?;
    i32::try_from(r.int()?).map_err(|_| bad("length-unit code out of range"))
}

fn write_bounded(w: &mut ArchiveWriter, length_unit: i32, b: Bounded) {
    w.object(KEY_BOUNDED, false);
    write_geometry(w, length_unit);
    write_opt_point(w, b.centroid);
    w.boolean(b.independent_geometry);
}

fn read_bounded(r: &mut ArchiveReader<'_>) -> Result<(i32, Bounded)> {
    r.object(KEY_BOUNDED)?;
    let unit = read_geometry(r)?;
    let centroid = read_opt_point(r)?;
    Ok((
        unit,
        Bounded {
            centroid,
            independent_geometry: r.boolean()?,
        },
    ))
}

/// The surface class's members, saved as itself or as the solid's base.
fn write_surface(w: &mut ArchiveWriter, length_unit: i32, b: Bounded, area: Option<f64>) {
    write_bounded(w, length_unit, b);
    write_opt_double(w, area);
}

fn read_surface(r: &mut ArchiveReader<'_>) -> Result<(i32, Bounded, Option<f64>)> {
    let (u, b) = read_bounded(r)?;
    Ok((u, b, read_opt_double(r)?))
}

fn write_property(w: &mut ArchiveWriter, p: &ValidationProperty) {
    w.pointer(p.class_name(), true, false);
    let unit = p.length_unit();
    match *p {
        ValidationProperty::Curve {
            bounded, length, ..
        } => {
            write_bounded(w, unit, bounded);
            write_opt_double(w, length);
        }
        ValidationProperty::Surface { bounded, area, .. } => {
            write_surface(w, unit, bounded, area);
        }
        ValidationProperty::Solid {
            bounded,
            area,
            volume,
            wetted_area,
            ..
        } => {
            w.object(class_names::SURFACE, false);
            write_surface(w, unit, bounded, area);
            write_opt_double(w, volume);
            write_opt_double(w, wetted_area);
        }
        ValidationProperty::PointSet {
            count, centroid, ..
        } => {
            write_geometry(w, unit);
            w.uint(count);
            write_opt_point(w, centroid);
        }
        ValidationProperty::BoundingBox { min, max, .. } => {
            write_geometry(w, unit);
            w.object(KEY_BOX, false);
            write_point(w, min);
            write_point(w, max);
        }
        ValidationProperty::Assembly {
            children,
            notional_solids_centroid,
            ..
        } => {
            write_geometry(w, unit);
            w.int(i64::from(children));
            write_opt_point(w, notional_solids_centroid);
        }
    }
}

fn read_property(r: &mut ArchiveReader<'_>) -> Result<Option<ValidationProperty>> {
    let PointerTarget::Class(class) = r.pointer(None)? else {
        return Ok(None);
    };
    Ok(Some(match class.as_str() {
        class_names::CURVE => {
            let (length_unit, bounded) = read_bounded(r)?;
            ValidationProperty::Curve {
                length_unit,
                bounded,
                length: read_opt_double(r)?,
            }
        }
        class_names::SURFACE => {
            let (length_unit, bounded, area) = read_surface(r)?;
            ValidationProperty::Surface {
                length_unit,
                bounded,
                area,
            }
        }
        class_names::SOLID => {
            r.object(class_names::SURFACE)?;
            let (length_unit, bounded, area) = read_surface(r)?;
            ValidationProperty::Solid {
                length_unit,
                bounded,
                area,
                volume: read_opt_double(r)?,
                wetted_area: read_opt_double(r)?,
            }
        }
        class_names::POINT => {
            let length_unit = read_geometry(r)?;
            ValidationProperty::PointSet {
                length_unit,
                count: r.uint()?,
                centroid: read_opt_point(r)?,
            }
        }
        class_names::BOUNDING_BOX => {
            let length_unit = read_geometry(r)?;
            r.object(KEY_BOX)?;
            ValidationProperty::BoundingBox {
                length_unit,
                min: read_point(r)?,
                max: read_point(r)?,
            }
        }
        class_names::ASSEMBLY => {
            let length_unit = read_geometry(r)?;
            ValidationProperty::Assembly {
                length_unit,
                children: i32::try_from(r.int()?).map_err(|_| bad("child count"))?,
                notional_solids_centroid: read_opt_point(r)?,
            }
        }
        other => return Err(bad(format!("unknown validation class '{other}'"))),
    }))
}

/// `ValidationPropertiesExtensionData`: the properties attached to one object.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ValidationPropertiesExtensionData {
    /// The properties, in file order.
    pub properties: Vec<ValidationProperty>,
}

impl ExtensionData for ValidationPropertiesExtensionData {
    const TYPE_ID: &'static str = VALIDATION_PROPERTIES_TYPE_ID;

    /// A tracked pointer to the list (count, element version, one polymorphic pointer
    /// per property).
    fn to_bytes(&self) -> Vec<u8> {
        let mut w = ArchiveWriter::new();
        w.pointer(KEY_PROPERTY_LIST, false, true);
        w.collection(self.properties.len());
        for p in &self.properties {
            write_property(&mut w, p);
        }
        w.finish()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut r = ArchiveReader::new(bytes)?;
        let mut out = Self::default();
        if r.pointer(Some(KEY_PROPERTY_LIST))? == PointerTarget::Null {
            return Ok(out);
        }
        for _ in 0..r.collection()? {
            if let Some(p) = read_property(&mut r)? {
                out.properties.push(p);
            }
        }
        Ok(out)
    }

    fn transform_by(&mut self, m: &cw_math::Matrix4) {
        let t = |p: &mut Point3| *p = m.transform_point(*p);
        for prop in &mut self.properties {
            match prop {
                ValidationProperty::Curve { bounded, .. }
                | ValidationProperty::Surface { bounded, .. }
                | ValidationProperty::Solid { bounded, .. } => {
                    if let Some(c) = &mut bounded.centroid {
                        t(c);
                    }
                }
                ValidationProperty::PointSet { centroid, .. }
                | ValidationProperty::Assembly {
                    notional_solids_centroid: centroid,
                    ..
                } => {
                    if let Some(c) = centroid {
                        t(c);
                    }
                }
                ValidationProperty::BoundingBox { min, max, .. } => {
                    // The box of the moved corners' box.
                    let corners: Vec<Point3> = (0..8)
                        .map(|i| {
                            m.transform_point(Point3::new(
                                if i & 1 == 0 { min.x } else { max.x },
                                if i & 2 == 0 { min.y } else { max.y },
                                if i & 4 == 0 { min.z } else { max.z },
                            ))
                        })
                        .collect();
                    let f = |a: fn(f64, f64) -> f64, k: fn(&Point3) -> f64| {
                        corners.iter().map(k).reduce(a).unwrap_or(0.0)
                    };
                    *min = Point3::new(
                        f(f64::min, |p| p.x),
                        f(f64::min, |p| p.y),
                        f(f64::min, |p| p.z),
                    );
                    *max = Point3::new(
                        f(f64::max, |p| p.x),
                        f(f64::max, |p| p.y),
                        f(f64::max, |p| p.z),
                    );
                }
            }
        }
    }
}

/// A user-defined attribute value; the archive's kind codes are 1 string, 2 integer,
/// 3 double, 4 boolean.
#[derive(Clone, Debug, PartialEq)]
pub enum UserAttributeValue {
    /// 1: a string.
    Text(String),
    /// 2: an integer.
    Integer(i32),
    /// 3: a double.
    Real(f64),
    /// 4: a boolean.
    Boolean(bool),
}

impl UserAttributeValue {
    /// The kind code.
    #[must_use]
    pub const fn kind(&self) -> i32 {
        match self {
            Self::Text(_) => 1,
            Self::Integer(_) => 2,
            Self::Real(_) => 3,
            Self::Boolean(_) => 4,
        }
    }
}

/// `UserAttribute`: a named value.
#[derive(Clone, Debug, PartialEq)]
pub struct UserAttribute {
    /// The value name.
    pub name: String,
    /// The value.
    pub value: UserAttributeValue,
}

/// `UDAPropertyGroup`: a named group of attributes (its path and sub-entity id are not
/// part of the payload).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct UdaPropertyGroup {
    /// The group name.
    pub name: String,
    /// The attributes.
    pub attributes: Vec<UserAttribute>,
}

/// `UDAExtensionData`: the user-defined attribute groups of one object; `None` is the
/// payload's null list.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct UdaExtensionData {
    /// The groups.
    pub groups: Option<Vec<UdaPropertyGroup>>,
}

impl UdaExtensionData {
    /// The group named `name`, created on first use.
    pub fn group_mut(&mut self, name: &str) -> &mut UdaPropertyGroup {
        let groups = self.groups.get_or_insert_with(Vec::new);
        let pos = match groups.iter().position(|g| g.name == name) {
            Some(p) => p,
            None => {
                groups.push(UdaPropertyGroup {
                    name: name.to_string(),
                    attributes: Vec::new(),
                });
                groups.len() - 1
            }
        };
        &mut groups[pos]
    }
}

impl ExtensionData for UdaExtensionData {
    const TYPE_ID: &'static str = UDA_TYPE_ID;

    /// A tracked pointer to the group list (or a null pointer), each group a tracked
    /// pointer holding its name and attribute list; each attribute its name, kind code
    /// and value.
    fn to_bytes(&self) -> Vec<u8> {
        let mut w = ArchiveWriter::new();
        let Some(groups) = &self.groups else {
            w.null_pointer();
            return w.finish();
        };
        w.pointer(KEY_GROUP_LIST, false, true);
        w.collection(groups.len());
        for g in groups {
            w.pointer(KEY_GROUP, false, true);
            w.string(&g.name);
            w.object(KEY_ATTRIBUTE_LIST, false);
            w.collection(g.attributes.len());
            for a in &g.attributes {
                w.object(KEY_ATTRIBUTE, false);
                w.string(&a.name);
                w.int(i64::from(a.value.kind()));
                match &a.value {
                    UserAttributeValue::Text(s) => w.string(s),
                    UserAttributeValue::Integer(i) => w.int(i64::from(*i)),
                    UserAttributeValue::Real(d) => w.double(*d),
                    UserAttributeValue::Boolean(b) => w.boolean(*b),
                }
            }
        }
        w.finish()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut r = ArchiveReader::new(bytes)?;
        if r.pointer(Some(KEY_GROUP_LIST))? == PointerTarget::Null {
            return Ok(Self::default());
        }
        let mut groups = Vec::new();
        for _ in 0..r.collection()? {
            if r.pointer(Some(KEY_GROUP))? == PointerTarget::Null {
                continue;
            }
            let name = r.string()?;
            r.object(KEY_ATTRIBUTE_LIST)?;
            let mut attributes = Vec::new();
            for _ in 0..r.collection()? {
                r.object(KEY_ATTRIBUTE)?;
                let name = r.string()?;
                let value = match r.int()? {
                    1 => UserAttributeValue::Text(r.string()?),
                    2 => UserAttributeValue::Integer(
                        i32::try_from(r.int()?).map_err(|_| bad("attribute integer"))?,
                    ),
                    3 => UserAttributeValue::Real(r.double()?),
                    4 => UserAttributeValue::Boolean(r.boolean()?),
                    k => return Err(bad(format!("unknown attribute kind {k}"))),
                };
                attributes.push(UserAttribute { name, value });
            }
            groups.push(UdaPropertyGroup { name, attributes });
        }
        Ok(Self {
            groups: Some(groups),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validation_archive_layout_and_round_trip() {
        let solid = ValidationProperty::Solid {
            length_unit: 0,
            bounded: Bounded {
                centroid: Some(Point3::new(0.5, 1.0, 2.0)),
                independent_geometry: false,
            },
            area: Some(6.0),
            volume: Some(1.0),
            wetted_area: None,
        };
        let bb = ValidationProperty::BoundingBox {
            length_unit: 0,
            min: Point3::ORIGIN,
            max: Point3::new(1.0, 1.0, 1.0),
        };
        let surface = ValidationProperty::Surface {
            length_unit: 0,
            bounded: Bounded {
                centroid: None,
                independent_geometry: true,
            },
            area: Some(2.0),
        };
        let v = ValidationPropertiesExtensionData {
            properties: vec![solid, bb, surface],
        };
        let text = String::from_utf8(v.to_bytes()).unwrap();
        let d = |x: f64| super::super::boost::double(x);
        let expected = format!(
            "22 serialization::archive 20 0 1 0\n0 3 0 \
             1 48 {} 0 0 0 0 0 0 0 0 0 0 0 1 0 0 {} {} {} 0 1 {} 1 {} 0 \
             7 50 {} 0 0 0 0 0 {} {} {} {} {} {} \
             2 0 0 1 1 {}",
            class_names::SOLID,
            d(0.5),
            d(1.0),
            d(2.0),
            d(6.0),
            d(1.0),
            class_names::BOUNDING_BOX,
            d(0.0),
            d(0.0),
            d(0.0),
            d(1.0),
            d(1.0),
            d(1.0),
            d(2.0),
        );
        assert_eq!(class_names::SOLID.len(), 48);
        assert_eq!(class_names::BOUNDING_BOX.len(), 50);
        assert_eq!(text, expected);
        assert_eq!(
            ValidationPropertiesExtensionData::from_bytes(text.as_bytes()).unwrap(),
            v
        );
        // Every class survives a round trip.
        let all = ValidationPropertiesExtensionData {
            properties: vec![
                ValidationProperty::Curve {
                    length_unit: 3,
                    bounded: Bounded::default(),
                    length: Some(2.5),
                },
                ValidationProperty::PointSet {
                    length_unit: 0,
                    count: 7,
                    centroid: Some(Point3::new(1.0, 2.0, 3.0)),
                },
                ValidationProperty::Assembly {
                    length_unit: 0,
                    children: 4,
                    notional_solids_centroid: None,
                },
                solid,
            ],
        };
        assert_eq!(
            ValidationPropertiesExtensionData::from_bytes(&all.to_bytes()).unwrap(),
            all
        );
    }

    #[test]
    fn validation_scale_and_transform() {
        let mut p = ValidationProperty::Solid {
            length_unit: 0,
            bounded: Bounded {
                centroid: Some(Point3::new(1.0, 0.0, 0.0)),
                independent_geometry: false,
            },
            area: Some(6.0),
            volume: Some(1.0),
            wetted_area: Some(2.0),
        };
        p.scale(10.0);
        assert_eq!(
            p,
            ValidationProperty::Solid {
                length_unit: 0,
                bounded: Bounded {
                    centroid: Some(Point3::new(10.0, 0.0, 0.0)),
                    independent_geometry: false,
                },
                area: Some(600.0),
                volume: Some(1000.0),
                wetted_area: Some(200.0),
            }
        );
        let mut v = ValidationPropertiesExtensionData {
            properties: vec![ValidationProperty::BoundingBox {
                length_unit: 0,
                min: Point3::ORIGIN,
                max: Point3::new(1.0, 2.0, 3.0),
            }],
        };
        let mut m = cw_math::Matrix4::IDENTITY;
        m.m[0][3] = 5.0;
        v.transform_by(&m);
        assert_eq!(
            v.properties[0],
            ValidationProperty::BoundingBox {
                length_unit: 0,
                min: Point3::new(5.0, 0.0, 0.0),
                max: Point3::new(6.0, 2.0, 3.0),
            }
        );
    }

    #[test]
    fn uda_archive_layout_and_round_trip() {
        let mut u = UdaExtensionData::default();
        u.group_mut("Shop data").attributes.extend([
            UserAttribute {
                name: "Supplier".into(),
                value: UserAttributeValue::Text("A B".into()),
            },
            UserAttribute {
                name: "Qty".into(),
                value: UserAttributeValue::Integer(3),
            },
        ]);
        u.group_mut("Flags").attributes.push(UserAttribute {
            name: "Hot".into(),
            value: UserAttributeValue::Boolean(true),
        });
        u.group_mut("Shop data");
        let text = String::from_utf8(u.to_bytes()).unwrap();
        assert_eq!(
            text,
            "22 serialization::archive 20 0 1 0\n0 2 0 1 1 0\n1 9 Shop data 0 0 2 0 0 0 \
             8 Supplier 1 3 A B 3 Qty 2 3 1\n2 5 Flags 1 0 3 Hot 4 1"
        );
        assert_eq!(UdaExtensionData::from_bytes(text.as_bytes()).unwrap(), u);
        let none = UdaExtensionData::default();
        assert_eq!(none.to_bytes(), b"22 serialization::archive 20 -1");
        assert_eq!(
            UdaExtensionData::from_bytes(&none.to_bytes()).unwrap(),
            none
        );
        let real = UdaExtensionData {
            groups: Some(vec![UdaPropertyGroup {
                name: String::new(),
                attributes: vec![UserAttribute {
                    name: "r".into(),
                    value: UserAttributeValue::Real(0.25),
                }],
            }]),
        };
        assert_eq!(
            UdaExtensionData::from_bytes(&real.to_bytes()).unwrap(),
            real
        );
    }
}
