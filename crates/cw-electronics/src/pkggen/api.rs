//! The design operations the generators drive.
//!
//! The footprint drawing and the 3D model scripts build their result through
//! these calls, in this order, on whatever design hosts them. Every object is
//! a handle the host hands out; the host owns the geometry. Lengths are in
//! centimetres, angles in radians, as in the design's internal units.

/// Handle of a host object (sketch, curve, point, text, profile, plane,
/// feature, body, face, edge, parameter, appearance).
pub type H = usize;

/// A point or vector in the sketch or model space.
pub type P3 = [f64; 3];

/// The sketch operations used to draw footprints and model sketches.
pub trait SketchApi {
    /// Adds the four lines of the axis-aligned rectangle with corners `a`
    /// and `b`; returns them in the host's order.
    fn add_two_point_rectangle(&mut self, sketch: H, a: P3, b: P3) -> Vec<H>;
    /// Adds a line between two positions.
    fn add_line(&mut self, sketch: H, a: P3, b: P3) -> H;
    /// Adds a line from an existing sketch point to a position.
    fn add_line_from_point(&mut self, sketch: H, a: H, b: P3) -> H;
    /// Adds a line between two existing sketch points.
    fn add_line_points(&mut self, sketch: H, a: H, b: H) -> H;
    /// Adds a circle by centre position and radius.
    fn add_circle(&mut self, sketch: H, center: P3, radius: f64) -> H;
    /// Adds a circle around an existing sketch point.
    fn add_circle_at_point(&mut self, sketch: H, center: H, radius: f64) -> H;
    /// Adds an arc by centre, start position and sweep angle.
    fn add_arc_center_start_sweep(&mut self, sketch: H, center: P3, start: P3, sweep: f64) -> H;
    /// Adds an arc by centre point handle, start position and sweep angle.
    fn add_arc_point_center_start_sweep(
        &mut self,
        sketch: H,
        center: H,
        start: P3,
        sweep: f64,
    ) -> H;
    /// Adds an arc through three positions.
    fn add_arc_three_points(&mut self, sketch: H, a: P3, mid: P3, b: P3) -> H;
    /// Adds a fillet arc between two curves near the given positions.
    fn add_fillet(&mut self, sketch: H, c1: H, p1: P3, c2: H, p2: P3, radius: f64) -> H;
    /// Adds a sketch point.
    fn add_point(&mut self, sketch: H, p: P3) -> H;
    /// Marks a curve as construction geometry or not.
    fn set_construction(&mut self, curve: H, on: bool);
    /// True while the object still exists.
    fn is_valid(&mut self, object: H) -> bool;
    /// Fixes or frees a curve.
    fn set_fixed(&mut self, curve: H, on: bool);
    /// Fixes or frees a sketch point.
    fn set_point_fixed(&mut self, point: H, on: bool);
    /// Start point of a curve.
    fn start_point(&mut self, curve: H) -> H;
    /// End point of a curve.
    fn end_point(&mut self, curve: H) -> H;
    /// Centre point of an arc or circle.
    fn center_point(&mut self, curve: H) -> H;
    /// Position of a sketch point in sketch space.
    fn point_geometry(&mut self, point: H) -> P3;
    /// Position of a sketch point in model space.
    fn point_world_geometry(&mut self, point: H) -> P3;
    /// Moves a sketch point by a vector.
    fn move_point(&mut self, point: H, by: P3);
    /// Adds a horizontal constraint on a line.
    fn constrain_horizontal(&mut self, sketch: H, line: H);
    /// Adds a text of the given height at a position.
    fn add_text(&mut self, sketch: H, value: &str, height: f64, at: P3) -> H;
    /// The bounding box (min, max) of a text.
    fn text_bounding_box(&mut self, text: H) -> (P3, P3);
    /// The boundary lines of a text.
    fn text_boundary_lines(&mut self, text: H) -> Vec<H>;
    /// Turns deferred solving on or off for a sketch.
    fn set_compute_deferred(&mut self, sketch: H, on: bool);
}
