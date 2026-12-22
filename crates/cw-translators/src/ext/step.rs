//! `atf_step_extension_data` (§5.4): the CAx-IF geometric validation properties and the
//! user-defined attributes a STEP file carries.
//!
//! The properties are computed from the geometry (volume, area, centroid, bounding box,
//! counts). Their extension payload layout is not recorded, so they live here as an
//! in-memory model the STEP writer and reader use directly.

use cw_math::Point3;

use crate::atf::model::AtfMesh;

/// An axis-aligned bounding box.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundingBox {
    /// Minimum corner.
    pub min: Point3,
    /// Maximum corner.
    pub max: Point3,
}

/// The validation properties of one representation item or product.
#[derive(Clone, Debug, PartialEq)]
pub enum ValidationProperties {
    /// `SolidGeomValidationProperties`: volume, surface area, centroid.
    Solid {
        /// Volume.
        volume: f64,
        /// Surface area.
        area: f64,
        /// Centroid of the volume.
        centroid: Point3,
    },
    /// `SurfaceGeomValidationProperties`: area and area centroid.
    Surface {
        /// Area.
        area: f64,
        /// Centroid of the area.
        centroid: Point3,
    },
    /// `CurveGeomValidationProperties`: length and centroid.
    Curve {
        /// Length.
        length: f64,
        /// Centroid of the curve.
        centroid: Point3,
    },
    /// `PointGeomValidationProperties`: the point count and centroid.
    Point {
        /// Number of points.
        count: usize,
        /// Centroid.
        centroid: Point3,
    },
    /// `BoundingBoxValidationProperties`.
    BoundingBox(BoundingBox),
    /// `AssemblyValidationProperties`: the number of children (notional solids).
    Assembly {
        /// Child count.
        children: usize,
    },
}

/// `ValidationPropertiesExtensionData`: the properties attached to one object.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ValidationPropertiesExtensionData {
    /// The properties.
    pub properties: Vec<ValidationProperties>,
}

impl ValidationPropertiesExtensionData {
    /// The solid properties of a closed mesh plus its bounding box.
    #[must_use]
    pub fn for_solid(mesh: &AtfMesh) -> Self {
        let (volume, centroid) = volume_and_centroid(mesh);
        let mut out = Self {
            properties: vec![ValidationProperties::Solid {
                volume,
                area: mesh_area(mesh),
                centroid,
            }],
        };
        if let Some(bb) = mesh.bounding_box() {
            out.properties
                .push(ValidationProperties::BoundingBox(BoundingBox {
                    min: bb.min,
                    max: bb.max,
                }));
        }
        out
    }

    /// The surface properties of an open mesh plus its bounding box.
    #[must_use]
    pub fn for_surface(mesh: &AtfMesh) -> Self {
        let (area, centroid) = area_and_centroid(mesh);
        let mut out = Self {
            properties: vec![ValidationProperties::Surface { area, centroid }],
        };
        if let Some(bb) = mesh.bounding_box() {
            out.properties
                .push(ValidationProperties::BoundingBox(BoundingBox {
                    min: bb.min,
                    max: bb.max,
                }));
        }
        out
    }

    /// The curve properties of a polyline.
    #[must_use]
    pub fn for_polyline(points: &[Point3]) -> Self {
        let mut length = 0.0;
        let (mut cx, mut cy, mut cz) = (0.0, 0.0, 0.0);
        for w in points.windows(2) {
            let l = w[0].distance_to(w[1]);
            let m = w[0].midpoint(w[1]);
            length += l;
            cx += m.x * l;
            cy += m.y * l;
            cz += m.z * l;
        }
        let centroid = if length > 0.0 {
            Point3::new(cx / length, cy / length, cz / length)
        } else {
            points.first().copied().unwrap_or(Point3::ORIGIN)
        };
        Self {
            properties: vec![ValidationProperties::Curve { length, centroid }],
        }
    }
}

fn tri(mesh: &AtfMesh, t: &[u32; 3]) -> [Point3; 3] {
    t.map(|k| mesh.positions[k as usize])
}

/// The total triangle area.
#[must_use]
pub fn mesh_area(mesh: &AtfMesh) -> f64 {
    mesh.triangles
        .iter()
        .map(|t| {
            let [a, b, c] = tri(mesh, t);
            (b - a).cross(c - a).length() / 2.0
        })
        .sum()
}

/// The area and area centroid of a mesh.
#[must_use]
pub fn area_and_centroid(mesh: &AtfMesh) -> (f64, Point3) {
    let mut area = 0.0;
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    for t in &mesh.triangles {
        let [a, b, c] = tri(mesh, t);
        let w = (b - a).cross(c - a).length() / 2.0;
        area += w;
        x += w * (a.x + b.x + c.x) / 3.0;
        y += w * (a.y + b.y + c.y) / 3.0;
        z += w * (a.z + b.z + c.z) / 3.0;
    }
    if area > 0.0 {
        (area, Point3::new(x / area, y / area, z / area))
    } else {
        (0.0, Point3::ORIGIN)
    }
}

/// The enclosed volume and volume centroid of a closed, consistently wound mesh.
#[must_use]
pub fn volume_and_centroid(mesh: &AtfMesh) -> (f64, Point3) {
    let mut vol = 0.0;
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    for t in &mesh.triangles {
        let [a, b, c] = tri(mesh, t);
        // Signed tetrahedron with the origin.
        let v = a.as_vector().dot(b.as_vector().cross(c.as_vector())) / 6.0;
        vol += v;
        x += v * (a.x + b.x + c.x) / 4.0;
        y += v * (a.y + b.y + c.y) / 4.0;
        z += v * (a.z + b.z + c.z) / 4.0;
    }
    if vol.abs() > 0.0 {
        (vol, Point3::new(x / vol, y / vol, z / vol))
    } else {
        (0.0, Point3::ORIGIN)
    }
}

/// `UserAttribute`: a named value.
#[derive(Clone, Debug, PartialEq)]
pub enum UserAttributeValue {
    /// A string.
    Text(String),
    /// An integer.
    Integer(i64),
    /// A real.
    Real(f64),
    /// A boolean.
    Boolean(bool),
}

/// `UserAttribute`.
#[derive(Clone, Debug, PartialEq)]
pub struct UserAttribute {
    /// The attribute name.
    pub name: String,
    /// The value.
    pub value: UserAttributeValue,
}

/// `UDAPropertyGroup`: a named group of attributes.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct UdaPropertyGroup {
    /// The group name.
    pub name: String,
    /// The attributes.
    pub attributes: Vec<UserAttribute>,
}

/// `UDAExtensionData`: the user-defined attribute groups of one object.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct UdaExtensionData {
    /// The groups.
    pub groups: Vec<UdaPropertyGroup>,
}

impl UdaExtensionData {
    /// The group named `name`, created on first use.
    pub fn group_mut(&mut self, name: &str) -> &mut UdaPropertyGroup {
        let pos = match self.groups.iter().position(|g| g.name == name) {
            Some(p) => p,
            None => {
                self.groups.push(UdaPropertyGroup {
                    name: name.to_string(),
                    attributes: Vec::new(),
                });
                self.groups.len() - 1
            }
        };
        &mut self.groups[pos]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit_cube() -> AtfMesh {
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        let positions = vec![
            p(0.0, 0.0, 0.0),
            p(1.0, 0.0, 0.0),
            p(1.0, 1.0, 0.0),
            p(0.0, 1.0, 0.0),
            p(0.0, 0.0, 1.0),
            p(1.0, 0.0, 1.0),
            p(1.0, 1.0, 1.0),
            p(0.0, 1.0, 1.0),
        ];
        let triangles = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        AtfMesh {
            positions,
            triangles,
            ..AtfMesh::default()
        }
    }

    #[test]
    fn solid_properties_of_a_cube() {
        let v = ValidationPropertiesExtensionData::for_solid(&unit_cube());
        let ValidationProperties::Solid {
            volume,
            area,
            centroid,
        } = &v.properties[0]
        else {
            panic!()
        };
        assert!((volume - 1.0).abs() < 1e-12);
        assert!((area - 6.0).abs() < 1e-12);
        assert!(centroid.distance_to(Point3::new(0.5, 0.5, 0.5)) < 1e-12);
        assert!(matches!(
            v.properties[1],
            ValidationProperties::BoundingBox(_)
        ));
        let c = ValidationPropertiesExtensionData::for_polyline(&[
            Point3::ORIGIN,
            Point3::new(2.0, 0.0, 0.0),
        ]);
        assert_eq!(
            c.properties[0],
            ValidationProperties::Curve {
                length: 2.0,
                centroid: Point3::new(1.0, 0.0, 0.0)
            }
        );
        let mut u = UdaExtensionData::default();
        u.group_mut("g").attributes.push(UserAttribute {
            name: "a".into(),
            value: UserAttributeValue::Integer(1),
        });
        u.group_mut("g");
        assert_eq!(u.groups.len(), 1);
    }
}
