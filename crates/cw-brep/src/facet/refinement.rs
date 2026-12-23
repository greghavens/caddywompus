//! The kernel's refinement record: the settings one faceting run applies to the faces it
//! covers. The modes share one packed word, read back sign-extended; the tolerances and
//! limits are plain fields. A new record holds the kernel's defaults.

use cw_math::Vector3;

/// The kernel's refinement record.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Refinement {
    /// Grid mode (bits 0–3), triangulation mode (4–7), adjust mode (8–11), surface mode
    /// (12–29), grading (30) and post-check (31).
    modes: u32,
    surface_tol: f64,
    normal_tol: f64,
    silhouette_tol: f64,
    flatness: f64,
    pixel_area_tol: f64,
    min_edge_length: f64,
    max_edge_length: f64,
    grid_aspect_ratio: f64,
    dynamic_surface_tol: f64,
    max_grid_lines: i32,
    min_u_grid_lines: i32,
    min_v_grid_lines: i32,
    ruled_alignment: bool,
    ruled_direction: Vector3,
    ruled_alignment_tol: f64,
    calc_mode: i32,
    conversion_mode: i32,
    minimum_level: i32,
    maximum_level: i32,
    aspect_ratio: f32,
    mode: i32,
}

impl Default for Refinement {
    fn default() -> Self {
        Self {
            modes: 0x31,
            surface_tol: -1.0,
            normal_tol: 15.0,
            silhouette_tol: 0.0,
            flatness: 0.0,
            pixel_area_tol: 0.0,
            min_edge_length: 0.0,
            max_edge_length: 0.0,
            grid_aspect_ratio: 0.0,
            dynamic_surface_tol: 0.0,
            max_grid_lines: 512,
            min_u_grid_lines: 0,
            min_v_grid_lines: 0,
            ruled_alignment: false,
            ruled_direction: Vector3::new(0.0, 0.0, 0.0),
            ruled_alignment_tol: 0.017_453_292_519_943_295,
            calc_mode: 1,
            conversion_mode: 0,
            minimum_level: 0,
            maximum_level: 0,
            aspect_ratio: 4.0,
            mode: 0,
        }
    }
}

/// A packed field read back sign-extended: `shift` bits dropped on the left, then the
/// value moved down arithmetically.
fn signed(word: u32, left: u32, right: u32) -> i32 {
    ((word << left) as i32) >> right
}

impl Refinement {
    /// The grid mode.
    #[must_use]
    pub fn grid_mode(&self) -> i32 {
        signed(self.modes, 28, 28)
    }

    /// Sets the grid mode (the value is not masked to its four bits).
    pub fn set_grid_mode(&mut self, value: i32) {
        self.modes = (self.modes & 0xffff_fff0) ^ value as u32;
    }

    /// The triangulation mode.
    #[must_use]
    pub fn triangulation_mode(&self) -> i32 {
        signed(self.modes, 24, 28)
    }

    /// Sets the triangulation mode.
    pub fn set_triangulation_mode(&mut self, value: i32) {
        self.modes = (self.modes & 0xffff_ff0f) ^ ((value as u32) << 4);
    }

    /// The adjust mode.
    #[must_use]
    pub fn adjust_mode(&self) -> i32 {
        signed(self.modes, 20, 28)
    }

    /// Sets the adjust mode.
    pub fn set_adjust_mode(&mut self, value: i32) {
        self.modes = (self.modes & 0xffff_f0ff) ^ ((value as u32) << 8);
    }

    /// The surface mode.
    #[must_use]
    pub fn surface_mode(&self) -> i32 {
        signed(self.modes, 2, 14)
    }

    /// Sets the surface mode.
    pub fn set_surface_mode(&mut self, value: i32) {
        self.modes = (self.modes & 0xc000_0fff) ^ ((value as u32) << 12);
    }

    /// Whether grading is on.
    #[must_use]
    pub fn grading_mode(&self) -> bool {
        (self.modes >> 30) & 1 != 0
    }

    /// Sets grading.
    pub fn set_grading_mode(&mut self, value: bool) {
        self.modes = (self.modes & 0xbfff_ffff) | (u32::from(value) << 30);
    }

    /// Whether the post-check is on.
    #[must_use]
    pub fn postcheck_mode(&self) -> bool {
        self.modes >> 31 != 0
    }

    /// Sets the post-check.
    pub fn set_postcheck_mode(&mut self, value: bool) {
        self.modes = (self.modes & 0x7fff_ffff) | (u32::from(value) << 31);
    }

    /// Sets the legacy mode, which also rewrites the grid and triangulation modes.
    pub fn set_mode(&mut self, value: i32) {
        self.mode = value;
        self.modes = match value {
            0 => 0x31,
            1 => (self.modes & 0xffff_ff11) | 0x11,
            2 => (self.modes & 0xffff_ff21) | 0x21,
            3 => (self.modes & 0xffff_ff02) | 2,
            _ => self.modes & 0xffff_ff00,
        };
    }

    /// The legacy mode.
    #[must_use]
    pub fn mode(&self) -> i32 {
        self.mode
    }

    /// The surface tolerance (cm); −1 when unset.
    #[must_use]
    pub fn surface_tol(&self) -> f64 {
        self.surface_tol
    }

    /// Sets the surface tolerance.
    pub fn set_surface_tol(&mut self, value: f64) {
        self.surface_tol = value;
    }

    /// The normal tolerance (degrees).
    #[must_use]
    pub fn normal_tol(&self) -> f64 {
        self.normal_tol
    }

    /// Sets the normal tolerance.
    pub fn set_normal_tol(&mut self, value: f64) {
        self.normal_tol = value;
    }

    /// The silhouette tolerance.
    #[must_use]
    pub fn silhouette_tol(&self) -> f64 {
        self.silhouette_tol
    }

    /// Sets the silhouette tolerance.
    pub fn set_silhouette_tol(&mut self, value: f64) {
        self.silhouette_tol = value;
    }

    /// The flatness.
    #[must_use]
    pub fn flatness(&self) -> f64 {
        self.flatness
    }

    /// Sets the flatness.
    pub fn set_flatness(&mut self, value: f64) {
        self.flatness = value;
    }

    /// The pixel area tolerance.
    #[must_use]
    pub fn pixel_area_tol(&self) -> f64 {
        self.pixel_area_tol
    }

    /// Sets the pixel area tolerance.
    pub fn set_pixel_area_tol(&mut self, value: f64) {
        self.pixel_area_tol = value;
    }

    /// The minimum edge length (cm).
    #[must_use]
    pub fn min_edge_length(&self) -> f64 {
        self.min_edge_length
    }

    /// Sets the minimum edge length.
    pub fn set_min_edge_length(&mut self, value: f64) {
        self.min_edge_length = value;
    }

    /// The maximum edge length (cm); 0 when unlimited.
    #[must_use]
    pub fn max_edge_length(&self) -> f64 {
        self.max_edge_length
    }

    /// Sets the maximum edge length.
    pub fn set_max_edge_length(&mut self, value: f64) {
        self.max_edge_length = value;
    }

    /// The grid aspect ratio; 0 when unconstrained.
    #[must_use]
    pub fn grid_aspect_ratio(&self) -> f64 {
        self.grid_aspect_ratio
    }

    /// Sets the grid aspect ratio.
    pub fn set_grid_aspect_ratio(&mut self, value: f64) {
        self.grid_aspect_ratio = value;
    }

    /// Sets the legacy aspect ratio, which also sets the grid aspect ratio.
    pub fn set_aspect_ratio(&mut self, value: f32) {
        self.aspect_ratio = value;
        self.grid_aspect_ratio = f64::from(value);
    }

    /// The legacy aspect ratio.
    #[must_use]
    pub fn aspect_ratio(&self) -> f32 {
        self.aspect_ratio
    }

    /// The dynamic surface tolerance.
    #[must_use]
    pub fn dynamic_surface_tol(&self) -> f64 {
        self.dynamic_surface_tol
    }

    /// Sets the dynamic surface tolerance.
    pub fn set_dynamic_surface_tol(&mut self, value: f64) {
        self.dynamic_surface_tol = value;
    }

    /// The most grid lines.
    #[must_use]
    pub fn max_grid_lines(&self) -> i32 {
        self.max_grid_lines
    }

    /// Sets the most grid lines; a negative value becomes 0.
    pub fn set_max_grid_lines(&mut self, value: i32) {
        self.max_grid_lines = value.max(0);
    }

    /// The fewest u grid lines.
    #[must_use]
    pub fn min_u_grid_lines(&self) -> i32 {
        self.min_u_grid_lines
    }

    /// Sets the fewest u grid lines; a negative value becomes 0.
    pub fn set_min_u_grid_lines(&mut self, value: i32) {
        self.min_u_grid_lines = value.max(0);
    }

    /// The fewest v grid lines.
    #[must_use]
    pub fn min_v_grid_lines(&self) -> i32 {
        self.min_v_grid_lines
    }

    /// Sets the fewest v grid lines; a negative value becomes 0.
    pub fn set_min_v_grid_lines(&mut self, value: i32) {
        self.min_v_grid_lines = value.max(0);
    }

    /// The ruled alignment: whether it is on and its direction.
    #[must_use]
    pub fn ruled_alignment(&self) -> (bool, Vector3) {
        (self.ruled_alignment, self.ruled_direction)
    }

    /// Sets the ruled alignment.
    pub fn set_ruled_alignment(&mut self, on: bool, direction: Vector3) {
        self.ruled_alignment = on;
        self.ruled_direction = direction;
    }

    /// The ruled alignment tolerance (radians).
    #[must_use]
    pub fn ruled_alignment_tol(&self) -> f64 {
        self.ruled_alignment_tol
    }

    /// Sets the ruled alignment tolerance.
    pub fn set_ruled_alignment_tol(&mut self, value: f64) {
        self.ruled_alignment_tol = value;
    }

    /// The calculation mode.
    #[must_use]
    pub fn calc_mode(&self) -> i32 {
        self.calc_mode
    }

    /// Sets the calculation mode.
    pub fn set_calc_mode(&mut self, value: i32) {
        self.calc_mode = value;
    }

    /// The conversion mode.
    #[must_use]
    pub fn conversion_mode(&self) -> i32 {
        self.conversion_mode
    }

    /// Sets the conversion mode.
    pub fn set_conversion_mode(&mut self, value: i32) {
        self.conversion_mode = value;
    }

    /// The legacy minimum level.
    #[must_use]
    pub fn minimum_level(&self) -> i32 {
        self.minimum_level
    }

    /// Sets the legacy minimum level.
    pub fn set_minimum_level(&mut self, value: i32) {
        self.minimum_level = value;
    }

    /// The legacy maximum level.
    #[must_use]
    pub fn maximum_level(&self) -> i32 {
        self.maximum_level
    }

    /// Sets the legacy maximum level, which also sets the most grid lines.
    pub fn set_maximum_level(&mut self, value: i32) {
        self.maximum_level = value;
        self.max_grid_lines = value;
    }
}
