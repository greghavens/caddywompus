//! `CustomGraphicsCoordinates`: a flat xyz list (cm) with optional RGBA colours per vertex.

use cw_math::Point3;

use crate::error::{ApiError, ApiResult};
use crate::host::Color;

/// Vertex positions and colours shared by meshes, lines and point sets.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CustomGraphicsCoordinates {
    coordinates: Vec<f64>,
    colors: Vec<i16>,
}

fn index_in(index: i32, count: usize) -> ApiResult<usize> {
    usize::try_from(index)
        .ok()
        .filter(|&i| i < count)
        .ok_or_else(|| ApiError::bad_call("index out of range"))
}

impl CustomGraphicsCoordinates {
    /// `create(coordinates)`: `None` when the list length is not a multiple of 3
    /// (`UNCERTAIN.md` U-CG-8). An empty list gives an empty object.
    #[must_use]
    pub fn create(coordinates: &[f64]) -> Option<Self> {
        if !coordinates.len().is_multiple_of(3) {
            return None;
        }
        Some(Self {
            coordinates: coordinates.to_vec(),
            colors: Vec::new(),
        })
    }

    /// The object made of a list of points.
    #[must_use]
    pub fn from_points(points: &[Point3]) -> Self {
        Self {
            coordinates: points.iter().flat_map(|p| [p.x, p.y, p.z]).collect(),
            colors: Vec::new(),
        }
    }

    /// `coordinates`.
    #[must_use]
    pub fn coordinates(&self) -> &[f64] {
        &self.coordinates
    }

    /// `coordinates` (set): `None` or empty is refused; the length is not checked against a
    /// multiple of 3 (a trailing partial point is ignored by [`Self::points`]).
    ///
    /// # Errors
    /// Code 3 for a missing or empty list.
    pub fn set_coordinates(&mut self, v: Option<&[f64]>) -> ApiResult<bool> {
        let v = v
            .filter(|v| !v.is_empty())
            .ok_or_else(|| ApiError::bad_call("the coordinate list is empty"))?;
        self.coordinates = v.to_vec();
        Ok(true)
    }

    /// `coordinateCount`: `len / 3`.
    #[must_use]
    pub fn coordinate_count(&self) -> usize {
        self.coordinates.len() / 3
    }

    /// All whole points.
    #[must_use]
    pub fn points(&self) -> Vec<Point3> {
        self.coordinates
            .as_chunks::<3>()
            .0
            .iter()
            .map(|c| Point3::new(c[0], c[1], c[2]))
            .collect()
    }

    /// `getCoordinate(index)`.
    ///
    /// # Errors
    /// Code 3 for a negative or out-of-range index.
    pub fn get_coordinate(&self, index: i32) -> ApiResult<Point3> {
        let i = index_in(index, self.coordinate_count())?;
        let c = &self.coordinates[i * 3..i * 3 + 3];
        Ok(Point3::new(c[0], c[1], c[2]))
    }

    /// `setCoordinate(index, point)`.
    ///
    /// # Errors
    /// Code 3 for a negative or out-of-range index.
    pub fn set_coordinate(&mut self, index: i32, p: Point3) -> ApiResult<bool> {
        let i = index_in(index, self.coordinate_count())?;
        self.coordinates[i * 3..i * 3 + 3].copy_from_slice(&[p.x, p.y, p.z]);
        Ok(true)
    }

    /// `colors`: RGBA shorts per vertex.
    #[must_use]
    pub fn colors(&self) -> &[i16] {
        &self.colors
    }

    /// `colors` (set): `None` or empty is refused; the length is not checked against a
    /// multiple of 4 or the vertex count (`UNCERTAIN.md` U-CG-5).
    ///
    /// # Errors
    /// Code 3 for a missing or empty list.
    pub fn set_colors(&mut self, v: Option<&[i16]>) -> ApiResult<bool> {
        let v = v
            .filter(|v| !v.is_empty())
            .ok_or_else(|| ApiError::bad_call("the colour list is empty"))?;
        self.colors = v.to_vec();
        Ok(true)
    }

    /// `getColor(index)`: the colour of a vertex (each short narrowed to a byte).
    ///
    /// # Errors
    /// Code 3 for an index without a colour.
    pub fn get_color(&self, index: i32) -> ApiResult<Color> {
        let i = index_in(index, self.colors.len() / 4)?;
        let c = &self.colors[i * 4..i * 4 + 4];
        Ok(Color::new(c[0] as u8, c[1] as u8, c[2] as u8, c[3] as u8))
    }

    /// `setColor(index, color)`: only an existing colour can be replaced; an empty colour
    /// list makes every index fail.
    ///
    /// # Errors
    /// Code 3 for a missing colour or an index without a colour.
    pub fn set_color(&mut self, index: i32, color: Option<Color>) -> ApiResult<bool> {
        let i = index_in(index, self.colors.len() / 4)?;
        let c = color.ok_or_else(|| ApiError::bad_call("the colour is missing"))?;
        self.colors[i * 4..i * 4 + 4].copy_from_slice(&[
            i16::from(c.red),
            i16::from(c.green),
            i16::from(c.blue),
            i16::from(c.opacity),
        ]);
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coordinate_access() {
        let mut c = CustomGraphicsCoordinates::create(&[0.0, 1.0, 2.0, 3.0, 4.0, 5.0]).unwrap();
        assert_eq!(c.coordinate_count(), 2);
        assert_eq!(c.get_coordinate(1).unwrap(), Point3::new(3.0, 4.0, 5.0));
        assert!(c.get_coordinate(2).is_err());
        assert!(c.get_coordinate(-1).is_err());
        c.set_coordinate(0, Point3::new(9.0, 9.0, 9.0)).unwrap();
        assert_eq!(c.coordinates()[..3], [9.0, 9.0, 9.0]);
        assert!(c.set_coordinates(Some(&[])).is_err());
        assert!(c.set_coordinates(None).is_err());
        c.set_coordinates(Some(&[1.0, 2.0, 3.0, 4.0])).unwrap();
        assert_eq!(c.coordinate_count(), 1);
        assert_eq!(c.points().len(), 1);
    }

    #[test]
    fn colours_need_existing_entries() {
        let mut c = CustomGraphicsCoordinates::create(&[0.0; 6]).unwrap();
        assert_eq!(
            c.set_color(0, Some(Color::WHITE)).unwrap_err().code_value(),
            3
        );
        c.set_colors(Some(&[1, 2, 3, 4, 5, 6, 7, 8])).unwrap();
        assert_eq!(c.get_color(1).unwrap(), Color::new(5, 6, 7, 8));
        c.set_color(1, Some(Color::new(10, 20, 30, 40))).unwrap();
        assert_eq!(c.colors(), &[1, 2, 3, 4, 10, 20, 30, 40]);
        assert!(c.set_color(1, None).is_err());
        assert!(c.get_color(2).is_err());
        assert!(c.set_colors(Some(&[])).is_err());
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn partial_coordinate_lists() {
        // U-CG-8: `create` refuses a length that is not a multiple of 3; the setter keeps it.
        assert!(CustomGraphicsCoordinates::create(&[1.0, 2.0]).is_none());
        let mut c = CustomGraphicsCoordinates::default();
        c.set_coordinates(Some(&[1.0, 2.0])).unwrap();
        assert_eq!(c.coordinate_count(), 0);
    }
}
