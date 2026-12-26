//! Constant-angle fibre placement on planar supports.

use super::composites::Ply;
use crate::{CamError, CamResult, toolpath::slicer::BoundarySlicer};
use cw_math::{Point3, Vector3};

/// Placement head dimensions in centimetres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Head {
    /// Number of parallel tows per course (one for a tape).
    pub count: usize,
    /// Width of one tow.
    pub width: f64,
    /// Signed gap between tows.
    pub gap: f64,
    /// Minimum length left after trimming.
    pub min_length: f64,
}

/// One continuous deposition interval.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tow {
    /// Physical head slot, numbered from zero in the direction of travel.
    pub slot: usize,
    /// Lay-down and cut points of the centre line.
    pub ends: [Point3; 2],
}

/// One traversal of a region with independently cut tows.
#[derive(Debug, Clone, PartialEq)]
pub struct Course {
    /// Index in the ply's effective regions.
    pub region: usize,
    /// Head centre line, from first lay-down to final cut.
    pub path: [Point3; 2],
    /// Surface normal.
    pub normal: Vector3,
    /// Trimmed intervals, in lay-down order.
    pub tows: Vec<Tow>,
}

impl Ply {
    /// Generate parallel courses through the seed row or, without a seed,
    /// start half a tow width from the lower boundary. Trimming uses the
    /// centre line, including even-odd holes. No connecting motion is implied.
    ///
    /// # Errors
    /// Rejects invalid head dimensions, absent geometry, nonplanar boundaries
    /// and excessive row counts.
    pub fn courses(&self, head: Head, bidirectional: bool) -> CamResult<Vec<Course>> {
        let pitch = head.width + head.gap;
        if head.count == 0
            || head.count > 1024
            || head.width <= 0.
            || pitch <= 0.
            || head.min_length < 0.
            || ![head.width, pitch, head.min_length]
                .into_iter()
                .all(f64::is_finite)
        {
            return Err(CamError::bad_call("invalid placement head"));
        }
        let along = self.direction()?;
        let axes = self
            .rosette
            .ok_or_else(|| CamError::bad_call("missing rosette"))?;
        let across = axes.z.cross(along);
        let mut result = Vec::new();
        for (region, shape) in self.regions().iter().enumerate() {
            let origin = shape.seed.unwrap_or(axes.origin);
            let mut slicer = BoundarySlicer::new(-std::f64::consts::FRAC_PI_2, 0.);
            for ring in &shape.boundaries {
                if ring.len() < 3 {
                    return Err(CamError::bad_call("incomplete boundary"));
                }
                let mut points = Vec::with_capacity(ring.len());
                for &p in ring {
                    let v = p - origin;
                    if !v.length().is_finite() || v.dot(axes.z).abs() > 1e-7 {
                        return Err(CamError::bad_call("expected planar ply geometry"));
                    }
                    points.push([v.dot(across), v.dot(along)]);
                }
                slicer.add_boundary(&points, false);
            }
            let (low, high) = (slicer.minimum(), slicer.maximum());
            let span = high - low;
            if span <= 0. || !span.is_finite() || span / pitch > 1_000_000. {
                return Err(CamError::bad_call("invalid placement span"));
            }
            slicer
                .process(pitch.max(span / 1024.))
                .map_err(CamError::bad_call)?;
            let first = if shape.seed.is_some() {
                (low / pitch).ceil() * pitch
            } else {
                low + 0.5 * head.width
            };
            let point = |u: f64, v: f64| origin + across * u + along * v;
            let rows = ((high - first) / pitch).ceil() as usize;
            for row in (0..rows).step_by(head.count) {
                let reverse = bidirectional && result.len() % 2 == 1;
                let mut tows = Vec::new();
                let mut start = f64::INFINITY;
                let mut end = f64::NEG_INFINITY;
                for i in row..(row + head.count).min(rows) {
                    let u = first + i as f64 * pitch;
                    for (lo, hi) in slicer.slice_boundaries(u, false).intervals {
                        if hi <= lo || hi - lo < head.min_length {
                            continue;
                        }
                        start = start.min(lo);
                        end = end.max(hi);
                        let mut ends = [point(u, lo), point(u, hi)];
                        if reverse {
                            ends.reverse();
                        }
                        let slot = if reverse {
                            head.count - 1 - (i - row)
                        } else {
                            i - row
                        };
                        tows.push(Tow { slot, ends });
                    }
                }
                if tows.is_empty() {
                    continue;
                }
                let center = first + (row as f64 + 0.5 * (head.count - 1) as f64) * pitch;
                let mut path = [point(center, start), point(center, end)];
                if reverse {
                    path.reverse();
                }
                let direction = if reverse { -along } else { along };
                tows.sort_by(|a, b| {
                    ((a.ends[0] - origin).dot(direction))
                        .total_cmp(&(b.ends[0] - origin).dot(direction))
                        .then(a.slot.cmp(&b.slot))
                });
                result.push(Course {
                    region,
                    path,
                    normal: axes.z,
                    tows,
                });
            }
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fabrication::{
        composites::{Material, Shape},
        wireframe::Axes,
    };

    #[test]
    fn angle_slot_reversal_and_trimmed_void_on_vertical_plane() -> CamResult<()> {
        let p = |x, y| Point3::new(x, 3., y);
        let ring = |r: f64| vec![p(-r, -r), p(r, -r), p(r, r), p(-r, r)];
        let mut ply = Ply {
            shape: Shape {
                boundaries: vec![ring(2.), ring(1.)],
                ..Shape::default()
            },
            subplies: Vec::new(),
            rosette: Some(Axes::new(p(0., 0.), -Vector3::Y, Vector3::X, false)?),
            orientation: 0.,
            material: Material {
                name: "tow".into(),
                id: "1".into(),
                thickness: 0.2,
                density: 1.,
            },
        };
        let head = Head {
            count: 2,
            width: 1.,
            gap: 0.,
            min_length: 0.,
        };
        let courses = ply.courses(head, true)?;
        assert_eq!(courses.len(), 2);
        assert_eq!(courses[0].path, [p(-2., -1.), p(2., -1.)]);
        assert_eq!(courses[1].path, [p(2., 1.), p(-2., 1.)]);
        assert_eq!(courses[0].tows.len(), 3);
        assert_eq!(courses[1].tows[0].slot, 0);
        let length: f64 = courses
            .iter()
            .flat_map(|c| &c.tows)
            .map(|t| t.ends[0].distance_to(t.ends[1]))
            .sum();
        assert_eq!(length, 12.);
        ply.orientation = 90.;
        let courses = ply.courses(
            Head {
                min_length: 1.5,
                ..head
            },
            false,
        )?;
        assert!(
            courses
                .iter()
                .all(|c| c.tows.len() == 1 && (c.path[1] - c.path[0]).dot(Vector3::Z) > 3.99)
        );
        Ok(())
    }
}
