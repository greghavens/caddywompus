//! Fused-filament slice input and toolpath processing in centimetres.
use super::slice::{Contour, Layer, SliceStack};
use crate::adflow_toolpath::{Region, Toolpath, ToolpathGroup};
use cw_clipper::clipper::{
    ClipType, Clipper, ClipperOffset, EndType, IntPoint, JoinType, Paths, PolyFillType, PolyType,
};

/// A slice interface or geometry failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Numeric interface error.
    Interface(i32),
    /// A profile is required.
    MissingSettings,
    /// No slice input.
    MissingSlices,
    /// Input layer spacing disagrees with the profile.
    Spacing,
    /// More than one perimeter remains in a spiral layer.
    Vase,
    /// Invalid coordinates or clipping failure.
    Geometry,
}

/// Incremental input keeps four channels in lockstep.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Stack {
    layers: Vec<[Region; 4]>,
    z: f64,
}
impl Stack {
    /// Append one layer to all channels.
    pub fn start_slice(&mut self, z: f64) {
        self.z = z;
        let layer_id = self.layers.len() as i64;
        self.layers.push(std::array::from_fn(|_| Region {
            layer_id,
            toolpaths: Vec::new(),
        }));
    }
    /// Number of slices.
    pub fn count(&self) -> usize {
        self.layers.len()
    }
    /// Access a layer's four channels in mapped order.
    pub fn layer(&self, index: usize) -> Option<&[Region; 4]> {
        self.layers.get(index)
    }
    /// Append packed XY pairs. The final scalar of an odd-length input is ignored.
    pub fn add_polyline(&mut self, kind: i32, xy: Option<&[f64]>) -> Result<(), Error> {
        let xy = xy.ok_or(Error::Interface(2))?;
        if xy.len() < 6 {
            return Err(Error::Interface(11));
        }
        let layer = self.layers.last_mut().ok_or(Error::Interface(5))?;
        let channel = if (1..=3).contains(&kind) {
            kind as usize
        } else {
            0
        };
        let mut path = Toolpath::new();
        for p in xy.as_chunks::<2>().0 {
            path.add_point_coordinates(p[0], p[1], self.z)
        }
        layer[channel].toolpaths.push(path);
        Ok(())
    }
    /// Check the first two distinct minimum path heights of a CLI input.
    pub fn check_spacing(&self, height: f64) -> Result<(), Error> {
        let mut zs = self.layers.iter().map(|l| {
            l[0].toolpaths
                .iter()
                .flat_map(|p| p.points())
                .fold(f64::INFINITY, |z, p| z.min(p.z))
        });
        let first = zs.next().unwrap_or(f64::MAX);
        let second = zs.find(|&z| z != first).unwrap_or(f64::MAX);
        if ((second - first).abs() - height).abs() > 1e-6 {
            Err(Error::Spacing)
        } else {
            Ok(())
        }
    }
}
impl TryFrom<&SliceStack> for Stack {
    type Error = Error;
    fn try_from(stack: &SliceStack) -> Result<Self, Error> {
        let mut out = Self::default();
        for (i, l) in stack.layers.iter().enumerate() {
            out.start_slice((f64::from(stack.first) + i as f64) * f64::from(stack.height) * 0.1);
            for c in &l.contours {
                if !c.closed {
                    return Err(Error::Geometry);
                }
                let coords: Vec<_> = c
                    .points
                    .iter()
                    .flatten()
                    .map(|v| f64::from(*v) * 0.1)
                    .collect();
                out.add_polyline(0, Some(&coords))?;
            }
        }
        Ok(out)
    }
}

/// Tile-specific pitch factors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tile {
    /// Base spacing.
    Rectilinear,
    /// Auxetic.
    Auxetic,
    /// Flower.
    Flower,
    /// Rhombille.
    Rhombille,
    /// Squares.
    Squares,
    /// Star.
    Star,
}
impl Tile {
    /// Infill pitch at integer percent density and extrusion width in cm.
    pub fn pitch(self, density: i32, width: f64) -> f64 {
        if density < 1 {
            return 0.;
        }
        let w = if width <= 0. { 0.04 } else { width };
        let base = if density >= 100 {
            w
        } else {
            w / f64::from(density) * 100.
        };
        base * 0.85
            * match self {
                Self::Auxetic => 1.5,
                Self::Flower => 0.4,
                Self::Rhombille => 1.25,
                Self::Squares => 1.75,
                _ => 1.,
            }
    }
}

/// Rectilinear filament profile.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    /// Continuous wall above the bottom shells.
    pub spiral_vase_enabled: bool,
    /// Initial solid layers.
    pub num_bottom_shells: usize,
    /// Perimeter and infill width, cm.
    pub extrusion_width: f64,
    /// Sparse fill in percent.
    pub sparse_infill_density: i32,
    /// Initial drive angle in radians.
    pub angle: f64,
}

const GRID: f64 = 100_000.;
fn polygons(region: &Region) -> Result<Paths, Error> {
    let mut paths = Vec::new();
    for t in &region.toolpaths {
        let mut path = Vec::new();
        for p in t.points() {
            if ![p.x, p.y, p.z]
                .iter()
                .all(|v| v.is_finite() && v.abs() < 1e9)
            {
                return Err(Error::Geometry);
            }
            path.push(IntPoint::new(
                (p.x * GRID).round() as i64,
                (p.y * GRID).round() as i64,
            ));
        }
        paths.push(path)
    }
    if paths.len() < 2 {
        return Ok(paths);
    }
    let mut clip = Clipper::new(0);
    clip.add_paths(&paths, PolyType::Subject, true)
        .map_err(|_| Error::Geometry)?;
    clip.execute(
        ClipType::Union,
        PolyFillType::Positive,
        PolyFillType::Positive,
    )
    .map_err(|_| Error::Geometry)?
    .ok_or(Error::Geometry)
}
fn inset(paths: &Paths, distance: f64) -> Result<Paths, Error> {
    let mut offset = ClipperOffset::new(2., 0.25);
    offset.add_paths(paths, JoinType::Miter, EndType::ClosedPolygon);
    offset
        .execute(-GRID * distance)
        .map_err(|_| Error::Geometry)
}

impl Stack {
    /// Merge overlapping primary loops, inset the perimeter and hatch the interior.
    /// A spiral wall rises continuously from the preceding layer.
    pub fn calculate(&self, settings: Option<&Settings>) -> Result<Vec<ToolpathGroup>, Error> {
        let s = settings.ok_or(Error::MissingSettings)?;
        if self.layers.is_empty() {
            return Err(Error::MissingSlices);
        }
        let w = s.extrusion_width;
        if !w.is_finite() || w <= 0. || w > 1e6 || !s.angle.is_finite() {
            return Err(Error::Geometry);
        }
        let mut out = Vec::new();
        let mut previous = None;
        for (i, l) in self.layers.iter().enumerate() {
            let mut group = ToolpathGroup::default();
            let paths = polygons(&l[0])?;
            let bottom = i < s.num_bottom_shells;
            let spiral = s.spiral_vase_enabled && !bottom;
            if spiral && paths.len() > 1 {
                return Err(Error::Vase);
            }
            let Some(first) = l[0].toolpaths.first() else {
                out.push(group);
                continue;
            };
            let z = first.points()[0].z;
            let walls = inset(&paths, w * 0.5)?;
            if spiral && walls.len() > 1 {
                return Err(Error::Vase);
            }
            for wall in walls {
                let mut path = Toolpath::new();
                path.is_hole = cw_clipper::clipper::area(&wall) < 0.;
                for p in wall {
                    path.add_point_coordinates(p.x as f64 / GRID, p.y as f64 / GRID, z)
                }
                path.close();
                if spiral && let Some(start) = previous {
                    let lengths: Vec<_> = path
                        .points()
                        .windows(2)
                        .map(|a| (a[0].x - a[1].x).hypot(a[0].y - a[1].y))
                        .collect();
                    let total = lengths.iter().sum::<f64>();
                    if total <= 0. {
                        return Err(Error::Geometry);
                    }
                    let mut distance = 0.;
                    for (k, len) in lengths.into_iter().enumerate() {
                        path.point_mut(k).unwrap().z = start + (z - start) * distance / total;
                        distance += len;
                    }
                }
                group.move_toolpath(path);
            }
            let pitch =
                Tile::Rectilinear.pitch(if bottom { 100 } else { s.sparse_infill_density }, w);
            if !spiral && pitch > 0. {
                let mut section = Layer::default();
                for polygon in inset(&paths, w)? {
                    section.contours.push(Contour {
                        closed: true,
                        points: polygon
                            .into_iter()
                            .map(|p| [p.x, p.y].map(|v| (v as f64 * 10. / GRID) as f32))
                            .collect(),
                    });
                }
                section
                    .hatch(
                        pitch * 10.,
                        s.angle + (i % 2) as f64 * std::f64::consts::FRAC_PI_2,
                    )
                    .map_err(|_| Error::Geometry)?;
                for pair in section.hatches {
                    let mut path = Toolpath::new();
                    for [x, y] in pair {
                        path.add_point_coordinates(f64::from(x) * 0.1, f64::from(y) * 0.1, z)
                    }
                    group.move_toolpath(path);
                }
            }
            previous = Some(z);
            out.push(group);
        }
        Ok(out)
    }
}

/// A part's extrusion paths at one layer index.
#[derive(Clone, Debug, PartialEq)]
pub struct PartLayer {
    /// Model index in the source build.
    pub part: usize,
    /// Build plane, in units of layer height.
    pub layer: i64,
    /// Perimeters and fill paths in cm.
    pub paths: ToolpathGroup,
}
impl super::slice::Build {
    /// Generate the filament paths, printing entire parts sequentially or interleaving
    /// their layers by height. A single profile applies to all parts.
    pub fn filament_paths(
        &self,
        profiles: &[Settings],
        sequential: bool,
    ) -> Result<Vec<PartLayer>, Error> {
        if profiles.is_empty() {
            return Err(Error::MissingSettings);
        }
        if self.0.is_empty() {
            return Err(Error::MissingSlices);
        }
        if profiles.len() != 1 && profiles.len() != self.0.len() {
            return Err(Error::Interface(16));
        }
        let mut layers = Vec::new();
        for (part, (_, stack)) in self.0.iter().enumerate() {
            if stack.height != self.0[0].1.height {
                return Err(Error::Spacing);
            }
            let settings = profiles.get(part).unwrap_or(&profiles[0]);
            for (i, paths) in Stack::try_from(stack)?
                .calculate(Some(settings))?
                .into_iter()
                .enumerate()
            {
                layers.push(PartLayer {
                    part,
                    layer: i64::from(stack.first) + i as i64,
                    paths,
                });
            }
        }
        if !sequential {
            layers.sort_by_key(|l| l.layer)
        }
        Ok(layers)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const SQUARE: [f64; 8] = [0., 0., 2., 0., 2., 2., 0., 2.];
    fn settings() -> Settings {
        Settings {
            spiral_vase_enabled: true,
            num_bottom_shells: 1,
            extrusion_width: 0.04,
            sparse_infill_density: 20,
            angle: 0.,
        }
    }
    #[test]
    fn input_channels_and_spacing() {
        let mut stack = Stack::default();
        assert_eq!(stack.calculate(None), Err(Error::MissingSettings));
        assert_eq!(
            stack.calculate(Some(&settings())),
            Err(Error::MissingSlices)
        );
        assert_eq!(stack.add_polyline(0, None), Err(Error::Interface(2)));
        assert_eq!(
            stack.add_polyline(0, Some(&[0.; 5])),
            Err(Error::Interface(11))
        );
        assert_eq!(
            stack.add_polyline(0, Some(&SQUARE)),
            Err(Error::Interface(5))
        );
        stack.start_slice(0.1);
        for k in [1, 2, 3, 8] {
            stack
                .add_polyline(k, Some(&[0., 0., 2., 0., 1., 1., 7.]))
                .unwrap();
        }
        for l in stack.layer(0).unwrap() {
            assert_eq!(l.toolpaths[0].num_points(), 3);
            assert_eq!(l.toolpaths[0].points()[0].z, 0.1);
        }
        assert_eq!(stack.check_spacing(0.1), Err(Error::Spacing));
        for z in [0.1, 0.3] {
            stack.start_slice(z);
            stack.add_polyline(0, Some(&SQUARE)).unwrap();
        }
        assert_eq!(stack.count(), 3);
        assert!(stack.check_spacing(0.2).is_ok());
        assert_eq!(stack.check_spacing(0.199), Err(Error::Spacing));
        assert!((Tile::Auxetic.pitch(20, 0.4) - 2.55).abs() < 1e-10);
        assert_eq!(Tile::Star.pitch(0, 0.), 0.);
    }
    #[test]
    fn vase_unions_overlaps_but_refuses_disconnected_walls() {
        let mut stack = Stack::default();
        let other = [3., 0., 4., 0., 4., 1., 3., 1.];
        stack.start_slice(0.1);
        stack.add_polyline(0, Some(&SQUARE)).unwrap();
        stack.add_polyline(0, Some(&other)).unwrap();
        stack.start_slice(0.2);
        stack.add_polyline(0, Some(&SQUARE)).unwrap();
        stack
            .add_polyline(0, Some(&[1., 0., 2.5, 0., 2.5, 2., 1., 2.]))
            .unwrap();
        let result = stack.calculate(Some(&settings())).unwrap();
        assert!(result[0].toolpaths.len() > 2);
        assert_eq!(result[1].toolpaths.len(), 1);
        let pts = result[1].toolpaths[0].points();
        assert_eq!(pts[0].z, 0.1);
        assert_eq!(pts.last().unwrap().z, 0.2);
        assert!(pts.windows(2).all(|p| p[0].z < p[1].z));
        stack.add_polyline(0, Some(&other)).unwrap();
        assert_eq!(stack.calculate(Some(&settings())), Err(Error::Vase));
    }
    #[test]
    fn layered_and_sequential_builds() {
        use crate::{
            additive::slice::{Build, BuildSettings},
            model::InMemoryModel,
        };
        use cw_math::Point3;
        let mut model = InMemoryModel::new();
        let a = model.add_box_body("a", Point3::new(0., 0., 0.), Point3::new(1., 1., 0.2));
        let b = model.add_box_body("b", Point3::new(3., 0., 0.), Point3::new(4., 1., 0.2));
        let build = Build::generate(
            &[a, b],
            &model,
            BuildSettings {
                height: 1.,
                hatch: None,
            },
        )
        .unwrap();
        let order = |sequential| {
            let layers = build.filament_paths(&[settings()], sequential).unwrap();
            assert!(layers.iter().all(|l| !l.paths.toolpaths.is_empty()));
            layers.iter().map(|l| (l.part, l.layer)).collect::<Vec<_>>()
        };
        assert_eq!(order(false), [(0, 1), (1, 1), (0, 2), (1, 2)]);
        assert_eq!(order(true), [(0, 1), (0, 2), (1, 1), (1, 2)]);
        assert_eq!(
            build.filament_paths(&[settings(); 3], false),
            Err(Error::Interface(16))
        );
    }
}
