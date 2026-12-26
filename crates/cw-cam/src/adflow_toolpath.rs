//! The ADFlow toolpath stream types: a region (one layer's area) holds toolpaths, a toolpath
//! holds points, and a toolpath group gathers toolpaths.

/// Distance (XY only) under which a toolpath's first and last points coincide.
pub const CLOSE_TOLERANCE: f64 = 1e-8;

/// A toolpath point.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ToolpathPoint {
    /// X.
    pub x: f64,
    /// Y.
    pub y: f64,
    /// Z.
    pub z: f64,
}

/// A toolpath: ordered points and whether it bounds a hole.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Toolpath {
    points: Vec<ToolpathPoint>,
    /// The toolpath bounds a hole.
    pub is_hole: bool,
    /// The cached flag every point change clears.
    cached: bool,
}

fn ends_meet(a: ToolpathPoint, b: ToolpathPoint) -> bool {
    (a.x - b.x).hypot(a.y - b.y) < CLOSE_TOLERANCE
}

impl Toolpath {
    /// An empty toolpath.
    #[must_use]
    pub fn new() -> Self {
        Toolpath::default()
    }

    /// The points.
    #[must_use]
    pub fn points(&self) -> &[ToolpathPoint] {
        &self.points
    }

    /// Number of points.
    #[must_use]
    pub fn num_points(&self) -> usize {
        self.points.len()
    }

    /// Appends a point.
    pub fn add_point(&mut self, p: ToolpathPoint) {
        self.points.push(p);
        self.cached = false;
    }

    /// Appends a point from its coordinates.
    pub fn add_point_coordinates(&mut self, x: f64, y: f64, z: f64) {
        self.add_point(ToolpathPoint { x, y, z });
    }

    /// A point, for its coordinate setters.
    pub fn point_mut(&mut self, index: usize) -> Option<&mut ToolpathPoint> {
        self.points.get_mut(index)
    }

    /// Closes the toolpath: when its first and last points are at least 1e-8 apart in XY, a
    /// copy of the first point is appended. A toolpath already closed is left alone.
    pub fn close(&mut self) {
        let (Some(&first), Some(&last)) = (self.points.first(), self.points.last()) else {
            return;
        };
        if !ends_meet(first, last) {
            self.points.push(first);
            self.cached = false;
        }
    }

    /// Opens the toolpath: when its first and last points are within 1e-8 in XY, the last
    /// point is removed.
    pub fn unclose(&mut self) {
        let (Some(&first), Some(&last)) = (self.points.first(), self.points.last()) else {
            return;
        };
        if ends_meet(first, last) {
            self.points.pop();
        }
    }
}

/// A region: one layer's toolpaths.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Region {
    /// The layer.
    pub layer_id: i64,
    /// The toolpaths.
    pub toolpaths: Vec<Toolpath>,
}

/// A group of toolpaths.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ToolpathGroup {
    /// The toolpaths.
    pub toolpaths: Vec<Toolpath>,
}

impl ToolpathGroup {
    /// Copies a toolpath into the group.
    pub fn copy_toolpath(&mut self, t: &Toolpath) {
        self.toolpaths.push(t.clone());
    }

    /// Moves a toolpath into the group.
    pub fn move_toolpath(&mut self, t: Toolpath) {
        self.toolpaths.push(t);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closing_compares_ends_in_xy_only() {
        let mut t = Toolpath::new();
        t.add_point_coordinates(0.0, 0.0, 0.0);
        t.add_point_coordinates(1.0, 0.0, 0.0);
        t.add_point_coordinates(0.0, 0.0, 5.0);
        t.close();
        assert_eq!(t.num_points(), 3);
        t.unclose();
        assert_eq!(t.num_points(), 2);
        t.unclose();
        assert_eq!(t.num_points(), 2);
        t.close();
        assert_eq!(t.points()[2], ToolpathPoint::default());
    }
}
