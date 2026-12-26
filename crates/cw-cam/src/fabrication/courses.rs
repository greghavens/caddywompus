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

/// Depositing head motion with a fixed tow mask over each segment.
#[derive(Clone, Debug, PartialEq)]
pub struct Segment {
    /// Machine-independent endpoints at the roller centre line.
    pub ends: [Point3; 2],
    /// Enabled slots. An empty list means travel without deposition.
    pub slots: Vec<usize>,
}

/// Travel between adjacent courses, in the same coordinate system.
#[derive(Clone, Debug, PartialEq)]
pub struct Link {
    points: Vec<Point3>,
}

impl Link {
    /// All points, including the two fixed course anchors.
    #[must_use]
    pub fn points(&self) -> &[Point3] {
        &self.points
    }

    /// Insert before an existing point, keeping the anchors fixed.
    ///
    /// # Errors
    /// Rejects positions outside the link and nonfinite coordinates.
    pub fn insert(&mut self, index: usize, p: Point3) -> CamResult<()> {
        if index == 0 || index >= self.points.len() || !p.as_array().into_iter().all(f64::is_finite)
        {
            return Err(CamError::bad_call("invalid link insertion"));
        }
        self.points.insert(index, p);
        Ok(())
    }

    /// Replace an interior point or remove it with `None`.
    ///
    /// # Errors
    /// Rejects anchor edits, out-of-range indices and nonfinite coordinates.
    pub fn edit(&mut self, index: usize, p: Option<Point3>) -> CamResult<()> {
        if index == 0 || index >= self.points.len() - 1 {
            return Err(CamError::bad_call("expected an interior point"));
        }
        match p {
            Some(x) if x.as_array().into_iter().all(f64::is_finite) => self.points[index] = x,
            Some(_) => return Err(CamError::bad_call("invalid link point")),
            None => {
                self.points.remove(index);
            }
        }
        Ok(())
    }
}

/// Roll layup tool path. Course links are separate from depositing motion.
#[derive(Clone, Debug, PartialEq)]
pub struct Procedure {
    /// Tow segments by course.
    pub courses: Vec<Vec<Segment>>,
    /// Travel from each course end to the next course start.
    pub links: Vec<Link>,
}

impl Procedure {
    /// Split the head path at tow starts and stops. Build linear links,
    /// optionally routing the link through a common clearance plane. This
    /// constructs geometry only and does not check machine collisions.
    ///
    /// # Errors
    /// Rejects invalid placement geometry, slots, and clearance planes
    /// below the surface or parallel to a retraction.
    pub fn generate(
        courses: &[Course],
        slots: usize,
        clearance: Option<super::wireframe::Axes>,
    ) -> CamResult<Self> {
        if courses.is_empty() || slots == 0 {
            return Err(CamError::bad_call("missing courses or head"));
        }
        let mut result = Self {
            courses: Vec::new(),
            links: Vec::new(),
        };
        for course in courses {
            let [a, b] = course.path;
            let length = a.distance_to(b);
            if !length.is_finite() || length <= 1e-10 || course.tows.is_empty() {
                return Err(CamError::bad_call("invalid course"));
            }
            let direction = (b - a) / length;
            let mut events = Vec::new();
            for tow in &course.tows {
                let [start, end] = tow.ends.map(|p| (p - a).dot(direction));
                if tow.slot >= slots
                    || !start.is_finite()
                    || !end.is_finite()
                    || start < -1e-8
                    || end > length + 1e-8
                    || end <= start
                {
                    return Err(CamError::bad_call("invalid tow"));
                }
                events.push((start.max(0.), true, tow.slot));
                events.push((end.min(length), false, tow.slot));
            }
            events.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
            let mut active = std::collections::BTreeSet::new();
            let mut segments = Vec::new();
            let mut previous = 0.;
            for (at, enable, slot) in events {
                if at > previous + 1e-10 {
                    segments.push(Segment {
                        ends: [a + direction * previous, a + direction * at],
                        slots: active.iter().copied().collect(),
                    });
                    previous = at;
                }
                if !(if enable {
                    active.insert(slot)
                } else {
                    active.remove(&slot)
                }) {
                    return Err(CamError::bad_call("overlapping tows in one slot"));
                }
            }
            if length > previous + 1e-10 {
                segments.push(Segment {
                    ends: [a + direction * previous, b],
                    slots: Vec::new(),
                });
            }
            result.courses.push(segments);
        }
        for pair in courses.windows(2) {
            let start = pair[0].path[1];
            let end = pair[1].path[0];
            let mut points = vec![start];
            if let Some(plane) = clearance {
                for (p, normal) in [(start, pair[0].normal), (end, pair[1].normal)] {
                    let denom = normal.dot(plane.z);
                    let d = (plane.origin - p).dot(plane.z) / denom;
                    if denom.abs() < 1e-10 || !d.is_finite() || d < 0. {
                        return Err(CamError::bad_call("unreachable clearance plane"));
                    }
                    points.push(p + normal * d);
                }
            }
            points.push(end);
            result.links.push(Link { points });
        }
        Ok(result)
    }
}

#[cfg(test)]
mod procedure_tests {
    use super::super::wireframe::Axes;
    use super::*;
    #[test]
    fn tow_mask_changes_and_anchored_clearance_link() -> CamResult<()> {
        let p = |x, y| Point3::new(x, y, 0.);
        let course = |y: f64| Course {
            region: 0,
            path: [p(0., y), p(5., y)],
            normal: Vector3::Z,
            tows: vec![
                Tow {
                    slot: 0,
                    ends: [p(0., y - 0.5), p(2., y - 0.5)],
                },
                Tow {
                    slot: 1,
                    ends: [p(1., y + 0.5), p(2., y + 0.5)],
                },
                Tow {
                    slot: 1,
                    ends: [p(3., y + 0.5), p(5., y + 0.5)],
                },
            ],
        };
        let courses = [course(0.), course(2.)];
        let plane = Axes::new(Point3::new(0., 0., 3.), Vector3::Z, Vector3::X, false)?;
        assert!(Procedure::generate(&courses, 1, None).is_err());
        assert!(Procedure::generate(&courses, 2, Some(plane.offset(-4.)?)).is_err());
        let mut job = Procedure::generate(&courses, 2, Some(plane))?;
        assert_eq!(
            job.courses[0]
                .iter()
                .map(|s| s.slots.clone())
                .collect::<Vec<_>>(),
            vec![vec![0], vec![0, 1], vec![], vec![1]]
        );
        let link = &mut job.links[0];
        assert_eq!(link.points()[1].z, 3.);
        assert!(link.edit(0, None).is_err());
        assert!(link.insert(4, p(1., 1.)).is_err());
        link.insert(2, p(2., 1.))?;
        assert!(link.edit(4, None).is_err());
        link.edit(2, None)?;
        assert_eq!(link.points().len(), 4);
        Ok(())
    }
}
