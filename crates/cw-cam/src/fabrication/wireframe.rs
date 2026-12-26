//! Wireframe support frames, projections, curve construction and mesh inputs.

use crate::{CamError, CamResult};
use cw_math::{Point3, Vector3};
use cw_translators::{
    AtfUnit,
    atf::{model::AtfMesh, settings::TessellationSettings},
};
use std::path::{Path, PathBuf};
use std::time::SystemTime;

fn finite(p: Point3) -> bool {
    p.as_array().into_iter().all(f64::is_finite)
}

fn unit(v: Vector3) -> CamResult<Vector3> {
    let norm = v.length();
    if norm <= 1e-12 || !norm.is_finite() {
        return Err(CamError::bad_call("undefined direction"));
    }
    Ok(v / norm)
}

/// Orthonormal fabrication axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Axes {
    /// Local origin.
    pub origin: Point3,
    /// In-plane reference direction.
    pub x: Vector3,
    /// Second in-plane direction.
    pub y: Vector3,
    /// Support normal.
    pub z: Vector3,
}

impl Axes {
    /// Project the reference direction onto the plane and orient the Y axis.
    ///
    /// # Errors
    /// Rejects degeneracies and nonfinite inputs.
    pub fn new(
        origin: Point3,
        normal: Vector3,
        reference: Vector3,
        left_handed: bool,
    ) -> CamResult<Self> {
        if !finite(origin) {
            return Err(CamError::bad_call("invalid origin"));
        }
        let z = unit(normal)?;
        let y = unit(z.cross(reference))?;
        let x = y.cross(z);
        Ok(Self {
            origin,
            x,
            y: if left_handed { -y } else { y },
            z,
        })
    }

    /// Translate the plane along its unit normal.
    ///
    /// # Errors
    /// Rejects nonfinite results.
    pub fn offset(self, distance: f64) -> CamResult<Self> {
        let origin = self.origin + self.z * distance;
        if !finite(origin) {
            return Err(CamError::bad_call("invalid offset"));
        }
        Ok(Self { origin, ..self })
    }

    /// Orthogonal projection of a point onto this plane.
    #[must_use]
    pub fn project(self, p: Point3) -> Point3 {
        p - self.z * (p - self.origin).dot(self.z)
    }

    /// Orthogonal projection of a point or polyline onto this plane.
    ///
    /// # Errors
    /// Rejects absent, nonfinite and collapsed geometry.
    pub fn project_geometry(self, points: &[Point3]) -> CamResult<Vec<Point3>> {
        if points.is_empty() || !points.iter().copied().all(finite) {
            return Err(CamError::bad_call("invalid projected geometry"));
        }
        let mut result: Vec<_> = points.iter().map(|&p| self.project(p)).collect();
        result.dedup_by(|a, b| a.distance_to(*b) < 1e-12);
        if points.len() > 1 && result.len() < 2 {
            return Err(CamError::bad_call("projection collapsed"));
        }
        Ok(result)
    }

    /// Construct a planar support curve. Each end runs to the nearest
    /// intersecting limit on its side, or to the given length if unbounded.
    ///
    /// # Errors
    /// Rejects invalid lengths, undefined directions and missed limits.
    pub fn curve(
        self,
        start: Point3,
        method: Method,
        back: End<'_>,
        front: End<'_>,
    ) -> CamResult<[Point3; 2]> {
        if !finite(start) {
            return Err(CamError::bad_call("invalid start point"));
        }
        let p = self.project(start);
        let (direction, span) = match method {
            Method::PointToPoint(end) => {
                let v = self.project(end) - p;
                (unit(v)?, v.length())
            }
            Method::PointDirection(v) => (unit(v - self.z * v.dot(self.z))?, 0.),
            Method::ConstantAngle { direction, radians } => {
                let u = unit(direction - self.z * direction.dot(self.z))?;
                let (sin, cos) = radians.sin_cos();
                (unit(u * cos + self.z.cross(u) * sin)?, 0.)
            }
        };
        let endpoint = |dir: Vector3, end: End<'_>, base: f64| -> CamResult<Point3> {
            let length = match end {
                End::Length(x) if x >= 0. && x.is_finite() => base + x,
                End::Length(_) => return Err(CamError::bad_call("invalid curve length")),
                End::Limits(limits) => {
                    let side = self.z.cross(dir);
                    limits
                        .iter()
                        .filter_map(|&[a, b]| {
                            let a = self.project(a) - p;
                            let b = self.project(b) - p;
                            let divisor = (b - a).dot(side);
                            if divisor.abs() < 1e-12 {
                                return None;
                            }
                            let t = -a.dot(side) / divisor;
                            let d = (a + (b - a) * t).dot(dir);
                            ((0. ..=1.).contains(&t) && d >= 0.).then_some(d)
                        })
                        .reduce(f64::min)
                        .ok_or_else(|| CamError::bad_call("no intersection with limits"))?
                }
            };
            Ok(p + dir * length)
        };
        let a = endpoint(-direction, back, 0.)?;
        let b = endpoint(direction, front, span)?;
        if !finite(a) || !finite(b) || a.distance_to(b) < 1e-12 {
            return Err(CamError::bad_call("invalid curve extent"));
        }
        Ok([a, b])
    }
}

/// Curve construction rule on a planar support.
#[derive(Debug, Clone, Copy)]
pub enum Method {
    /// Project both points. Lengths extend past the projected ends.
    PointToPoint(Point3),
    /// Project this direction onto the plane.
    PointDirection(Vector3),
    /// Rotate the in-plane direction about the support normal.
    ConstantAngle {
        /// Reference vector.
        direction: Vector3,
        /// Signed angle in radians.
        radians: f64,
    },
}

/// One side of a support curve.
#[derive(Debug, Clone, Copy)]
pub enum End<'a> {
    /// Extension in cm.
    Length(f64),
    /// Limiting segments projected onto the support.
    Limits(&'a [[Point3; 2]]),
}

/// A file-backed surface that retains its last successful import.
#[derive(Debug)]
pub struct StlImport {
    path: PathBuf,
    unit: AtfUnit,
    modified: SystemTime,
    mesh: AtfMesh,
}

impl StlImport {
    /// Import binary or ASCII STL into centimetres.
    ///
    /// # Errors
    /// Rejects missing files, invalid units and empty or invalid meshes.
    pub fn open(path: impl AsRef<Path>, unit: AtfUnit) -> CamResult<Self> {
        if !unit.is_length() {
            return Err(CamError::bad_call("expected a length unit"));
        }
        let path = path.as_ref().to_owned();
        let modified = timestamp(&path)?;
        let bytes = std::fs::read(&path).map_err(|e| CamError::bad_call(e.to_string()))?;
        let mesh = cw_translators::formats::stl::read(&bytes, unit, false, 0)
            .map_err(|e| CamError::bad_call(e.to_string()))?;
        if mesh.triangles.is_empty()
            || !mesh.positions.iter().copied().all(finite)
            || timestamp(&path)? != modified
        {
            return Err(CamError::bad_call("empty, invalid or changing STL"));
        }
        Ok(Self {
            path,
            unit,
            modified,
            mesh,
        })
    }

    /// Last successful import.
    #[must_use]
    pub fn mesh(&self) -> &AtfMesh {
        &self.mesh
    }

    /// Reload when the file modification date changes.
    ///
    /// # Errors
    /// As for [`Self::open`]. A failed reload leaves the previous mesh intact.
    pub fn refresh(&mut self) -> CamResult<bool> {
        if timestamp(&self.path)? == self.modified {
            return Ok(false);
        }
        *self = Self::open(&self.path, self.unit)?;
        Ok(true)
    }
}

fn timestamp(path: &Path) -> CamResult<SystemTime> {
    std::fs::metadata(path)
        .and_then(|m| m.modified())
        .map_err(|e| CamError::bad_call(e.to_string()))
}

/// Tessellate a support body with absolute distances in cm and normal
/// deviation in degrees.
///
/// # Errors
/// Rejects nonpositive or nonfinite settings and faceting failures.
pub fn tessellate(
    body: &cw_brep::BRepBody,
    tolerance: f64,
    max_edge_length: f64,
    aspect_ratio: f64,
    normal_deviation: f64,
) -> CamResult<AtfMesh> {
    if [tolerance, max_edge_length, aspect_ratio, normal_deviation]
        .iter()
        .any(|&v| v <= 0. || !v.is_finite())
    {
        return Err(CamError::bad_call("invalid surface settings"));
    }
    cw_translators::tess::tessellate_body(
        body,
        &TessellationSettings {
            surface_tolerance: tolerance,
            max_edge_length,
            grid_aspect_ratio: aspect_ratio,
            normal_tolerance: normal_deviation,
            ..TessellationSettings::default()
        },
    )
    .map_err(|e| CamError::bad_call(e.to_string()))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn planar_curves_and_limits() -> CamResult<()> {
        let p = Point3::ORIGIN;
        assert!(Axes::new(p, Vector3::ZERO, Vector3::X, false).is_err());
        let plane = Axes::new(p, Vector3::Z * 5., Vector3::X + Vector3::Z, true)?.offset(2.)?;
        assert_eq!(plane.y, -Vector3::Y);
        assert!(plane.project_geometry(&[p, p + Vector3::Z]).is_err());
        let limit = |y| [Point3::new(-1., y, -1.), Point3::new(1., y, 1.)];
        let [a, b] = plane.curve(
            p,
            Method::ConstantAngle {
                direction: Vector3::X,
                radians: std::f64::consts::FRAC_PI_2,
            },
            End::Length(1.),
            End::Limits(&[limit(5.), limit(2.)]),
        )?;
        assert!(a.distance_to(Point3::new(0., -1., 2.)) < 1e-9);
        assert!(b.distance_to(Point3::new(0., 2., 2.)) < 1e-9);
        assert!(
            plane
                .curve(
                    p,
                    Method::PointDirection(Vector3::Z),
                    End::Length(1.),
                    End::Length(1.)
                )
                .is_err()
        );
        let segment = plane.curve(
            p,
            Method::PointToPoint(Point3::new(3., 0., 7.)),
            End::Length(1.),
            End::Length(2.),
        )?;
        assert_eq!(segment, [Point3::new(-1., 0., 2.), Point3::new(5., 0., 2.)]);
        Ok(())
    }

    #[test]
    fn stl_import_keeps_previous_result_on_failed_reload() -> CamResult<()> {
        let path = std::env::temp_dir().join(format!("{}.stl", uuid::Uuid::new_v4()));
        let write = |x, seconds| {
            use std::io::Write;
            let mut f = std::fs::File::create(&path).unwrap();
            writeln!(f,"solid shape\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex {x} 0 0\nvertex 0 10 0\nendloop\nendfacet\nendsolid shape").unwrap();
            f.set_modified(SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(seconds))
                .unwrap();
        };
        write(10, 100);
        let mut surface = StlImport::open(&path, AtfUnit::Millimeter)?;
        assert!(!surface.refresh()?);
        assert!(surface.mesh().positions.contains(&Point3::new(1., 0., 0.)));
        write(20, 200);
        assert!(surface.refresh()?);
        std::fs::remove_file(path).unwrap();
        assert!(surface.refresh().is_err());
        assert!(surface.mesh().positions.contains(&Point3::new(2., 0., 0.)));
        Ok(())
    }

    #[test]
    fn support_tessellation_tracks_surface() -> CamResult<()> {
        let body = cw_brep::TemporaryBRepManager::get()
            .create_sphere(Point3::ORIGIN, 1.)
            .unwrap();
        let mesh = tessellate(&body, 0.05, 0.5, 2., 30.)?;
        assert!(!mesh.triangles.is_empty());
        assert!(
            mesh.positions
                .iter()
                .all(|p| (p.distance_to(Point3::ORIGIN) - 1.).abs() < 1e-6)
        );
        assert!(tessellate(&body, 0., 0.5, 2., 30.).is_err());
        Ok(())
    }
}
