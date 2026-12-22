//! Cameras, standard views and the default view of a design (core-app-ui.md §5.6).
//!
//! A [`Camera`] is a value: eye, target and up vector in model coordinates (cm), a projection
//! type, a perspective angle and the orthographic extents. Standard views are built from the
//! design's scene orientation: a front direction F (from the eye toward the target) and a
//! scene up U, with right R = F × U. The eye direction (target → eye) of each view is:
//! Front −F, Back +F, Top +U, Bottom −U, Left −R, Right +R, and the four iso views −F±U±R
//! (normalised). Side and iso views take U made perpendicular to the view direction as their
//! up vector; Top and Bottom take whichever of ±F and ±R lies closest to the current up.
//!
//! The default scene orientation is Z-up (F = +Y, U = +Z); Y-up uses F = −Z, U = +Y.
//!
//! A new design is shown orthographically from the top-right iso direction, fitted to an
//! empty box of −5..5 cm on each axis grown on every side by 2.5% of its diagonal. Fitting
//! projects the box on the view's right and up directions and widens one extent to the
//! viewport's aspect ratio.

use cw_math::{Point3, Vector3};

use crate::error::{AppError, AppResult, api};

/// `CameraTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CameraType {
    /// `OrthographicCameraType` (0).
    Orthographic = 0,
    /// `PerspectiveCameraType` (1).
    Perspective = 1,
    /// `PerspectiveWithOrthoFacesCameraType` (2).
    PerspectiveWithOrthoFaces = 2,
}

impl CameraType {
    /// The enumerator of a raw value.
    ///
    /// # Errors
    /// Code 3 for a value without an enumerator.
    pub fn from_value(v: i32) -> AppResult<Self> {
        match v {
            0 => Ok(Self::Orthographic),
            1 => Ok(Self::Perspective),
            2 => Ok(Self::PerspectiveWithOrthoFaces),
            _ => Err(AppError::bad_call("unknown camera type")),
        }
    }
}

/// `ViewOrientations`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ViewOrientation {
    /// `ArbitraryViewOrientation` (0).
    Arbitrary = 0,
    /// `BackViewOrientation` (1).
    Back = 1,
    /// `BottomViewOrientation` (2).
    Bottom = 2,
    /// `FrontViewOrientation` (3).
    Front = 3,
    /// `IsoBottomLeftViewOrientation` (4).
    IsoBottomLeft = 4,
    /// `IsoBottomRightViewOrientation` (5).
    IsoBottomRight = 5,
    /// `IsoTopLeftViewOrientation` (6).
    IsoTopLeft = 6,
    /// `IsoTopRightViewOrientation` (7).
    IsoTopRight = 7,
    /// `LeftViewOrientation` (8).
    Left = 8,
    /// `RightViewOrientation` (9).
    Right = 9,
    /// `TopViewOrientation` (10).
    Top = 10,
}

impl ViewOrientation {
    /// The enumerator of a raw value.
    ///
    /// # Errors
    /// Code 3 for a value without an enumerator.
    pub fn from_value(v: i32) -> AppResult<Self> {
        Ok(match v {
            0 => Self::Arbitrary,
            1 => Self::Back,
            2 => Self::Bottom,
            3 => Self::Front,
            4 => Self::IsoBottomLeft,
            5 => Self::IsoBottomRight,
            6 => Self::IsoTopLeft,
            7 => Self::IsoTopRight,
            8 => Self::Left,
            9 => Self::Right,
            10 => Self::Top,
            _ => return Err(AppError::bad_call("unknown view orientation")),
        })
    }
}

/// The smallest perspective angle is excluded: about one degree.
pub const PERSPECTIVE_ANGLE_MIN: f64 = f64::from_bits(0x3f91_df46_7707_be0b);
/// The largest perspective angle is excluded: about 150 degrees.
pub const PERSPECTIVE_ANGLE_MAX: f64 = f64::from_bits(0x4004_f1a6_bbc1_0be5);

/// The perspective angle new cameras take: 2·atan(0.2).
#[must_use]
pub fn default_perspective_angle() -> f64 {
    2.0 * 0.2_f64.atan()
}

/// The smallest extent accepted.
const MIN_EXTENT: f64 = 1e-6;

/// The scene orientation of a design: front direction and up.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SceneOrientation {
    /// From the eye toward the target in the front view.
    pub front: Vector3,
    /// The scene up.
    pub up: Vector3,
}

impl SceneOrientation {
    /// Z-up: front +Y, up +Z.
    #[must_use]
    pub const fn z_up() -> Self {
        Self {
            front: Vector3::Y,
            up: Vector3::Z,
        }
    }

    /// Y-up: front −Z, up +Y.
    #[must_use]
    pub const fn y_up() -> Self {
        Self {
            front: Vector3::new(0.0, 0.0, -1.0),
            up: Vector3::Y,
        }
    }

    /// The orientation of a `DefaultModelingOrientations` value (0 Y-up, 1 Z-up).
    #[must_use]
    pub const fn of_modeling_orientation(value: i32) -> Self {
        if value == 0 {
            Self::y_up()
        } else {
            Self::z_up()
        }
    }

    /// Right: F × U.
    #[must_use]
    pub fn right(&self) -> Vector3 {
        self.front.cross(self.up)
    }

    /// The unit eye direction (target → eye) of a standard view; `None` for arbitrary.
    #[must_use]
    pub fn eye_direction(&self, view: ViewOrientation) -> Option<Vector3> {
        let (f, u, r) = (self.front, self.up, self.right());
        let d = match view {
            ViewOrientation::Arbitrary => return None,
            ViewOrientation::Front => -f,
            ViewOrientation::Back => f,
            ViewOrientation::Top => u,
            ViewOrientation::Bottom => -u,
            ViewOrientation::Left => -r,
            ViewOrientation::Right => r,
            ViewOrientation::IsoTopRight => -f + u + r,
            ViewOrientation::IsoTopLeft => -f + u - r,
            ViewOrientation::IsoBottomRight => -f - u + r,
            ViewOrientation::IsoBottomLeft => -f - u - r,
        };
        d.try_normalized()
    }

    /// The up vector of a standard view given the current camera up.
    #[must_use]
    pub fn up_for(&self, view: ViewOrientation, current_up: Vector3) -> Option<Vector3> {
        let dir = self.eye_direction(view)?;
        if matches!(view, ViewOrientation::Top | ViewOrientation::Bottom) {
            let (f, r) = (self.front, self.right());
            let candidates = [f, -f, r, -r];
            // The candidate with the largest projection on the current up; ties keep the
            // first (F before −F before R before −R).
            let mut best = candidates[0];
            let mut best_dot = f64::NEG_INFINITY;
            for c in candidates {
                let d = c.dot(current_up);
                if d > best_dot + 1e-12 {
                    best = c;
                    best_dot = d;
                }
            }
            return best.try_normalized();
        }
        (self.up - self.up.dot(dir) * dir).try_normalized()
    }
}

/// A camera value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    /// The eye (cm).
    pub eye: Point3,
    /// The target (cm).
    pub target: Point3,
    /// The up vector.
    pub up_vector: Vector3,
    /// The projection.
    pub camera_type: CameraType,
    perspective_angle: f64,
    extents: (f64, f64),
    /// Fit the whole model when applied.
    pub is_fit_view: bool,
    /// Animate when applied.
    pub is_smooth_transition: bool,
}

impl Default for Camera {
    fn default() -> Self {
        Self::create()
    }
}

impl Camera {
    /// `Camera.create`: an orthographic camera looking down −Z at the origin from 10 cm,
    /// 10 × 10 cm extents, the default perspective angle.
    #[must_use]
    pub fn create() -> Self {
        Self {
            eye: Point3::new(0.0, 0.0, 10.0),
            target: Point3::new(0.0, 0.0, 0.0),
            up_vector: Vector3::Y,
            camera_type: CameraType::Orthographic,
            perspective_angle: default_perspective_angle(),
            extents: (10.0, 10.0),
            is_fit_view: false,
            is_smooth_transition: false,
        }
    }

    /// The perspective angle (radians).
    #[must_use]
    pub const fn perspective_angle(&self) -> f64 {
        self.perspective_angle
    }

    /// Sets the perspective angle; both limits are excluded.
    ///
    /// # Errors
    /// Code 3 outside the open range.
    pub fn set_perspective_angle(&mut self, angle: f64) -> AppResult<bool> {
        api(|| {
            if !(angle > PERSPECTIVE_ANGLE_MIN && angle < PERSPECTIVE_ANGLE_MAX) {
                return Err(AppError::bad_call("the perspective angle is out of range"));
            }
            self.perspective_angle = angle;
            Ok(true)
        })
    }

    /// `getExtents`: width and height (cm).
    ///
    /// # Errors
    /// Code 3 for a camera that is not orthographic.
    pub fn get_extents(&self) -> AppResult<(f64, f64)> {
        api(|| {
            if self.camera_type != CameraType::Orthographic {
                return Err(AppError::bad_call(
                    "extents exist only for orthographic cameras",
                ));
            }
            Ok(self.extents)
        })
    }

    /// `setExtents`: the height is checked first, then the width, then the projection.
    ///
    /// # Errors
    /// Code 3 for an extent of 1e-6 or less, or a camera that is not orthographic.
    pub fn set_extents(&mut self, width: f64, height: f64) -> AppResult<bool> {
        api(|| {
            if height.partial_cmp(&MIN_EXTENT) != Some(std::cmp::Ordering::Greater) {
                return Err(AppError::bad_call("the height is too small"));
            }
            if width.partial_cmp(&MIN_EXTENT) != Some(std::cmp::Ordering::Greater) {
                return Err(AppError::bad_call("the width is too small"));
            }
            if self.camera_type != CameraType::Orthographic {
                return Err(AppError::bad_call(
                    "extents exist only for orthographic cameras",
                ));
            }
            self.extents = (width, height);
            Ok(true)
        })
    }

    /// `viewExtents` setter: both extents become the value.
    ///
    /// # Errors
    /// Code 3 for a value of 1e-6 or less.
    pub fn set_view_extents(&mut self, value: f64) -> AppResult<bool> {
        api(|| {
            if value.partial_cmp(&MIN_EXTENT) != Some(std::cmp::Ordering::Greater) {
                return Err(AppError::bad_call("the extents are too small"));
            }
            self.extents = (value, value);
            Ok(true)
        })
    }

    /// The radius of the target-centred sphere the view shows (half the smaller extent).
    #[must_use]
    pub fn view_extents(&self) -> f64 {
        self.extents.0.min(self.extents.1) / 2.0
    }

    /// The raw extents, whatever the projection.
    #[must_use]
    pub const fn raw_extents(&self) -> (f64, f64) {
        self.extents
    }

    /// Stores extents without checks (used by fitting and zooming).
    pub const fn store_extents(&mut self, width: f64, height: f64) {
        self.extents = (width, height);
    }

    /// The distance from the eye to the target.
    #[must_use]
    pub fn distance(&self) -> f64 {
        self.eye.distance_to(self.target)
    }

    /// The unit direction from the target to the eye.
    #[must_use]
    pub fn eye_direction(&self) -> Vector3 {
        self.target
            .vector_to(self.eye)
            .try_normalized()
            .unwrap_or(Vector3::Z)
    }

    /// The view basis: right, true up (perpendicular to the view) and back (toward the eye).
    #[must_use]
    pub fn basis(&self) -> (Vector3, Vector3, Vector3) {
        let back = self.eye_direction();
        let up = (self.up_vector - self.up_vector.dot(back) * back)
            .try_normalized()
            .unwrap_or_else(|| back.arbitrary_perpendicular());
        let right = up.cross(back);
        (right, up, back)
    }

    /// Which standard view the camera shows, or `Arbitrary`.
    #[must_use]
    pub fn view_orientation(&self, scene: &SceneOrientation) -> ViewOrientation {
        let dir = self.eye_direction();
        for v in [
            ViewOrientation::Back,
            ViewOrientation::Bottom,
            ViewOrientation::Front,
            ViewOrientation::IsoBottomLeft,
            ViewOrientation::IsoBottomRight,
            ViewOrientation::IsoTopLeft,
            ViewOrientation::IsoTopRight,
            ViewOrientation::Left,
            ViewOrientation::Right,
            ViewOrientation::Top,
        ] {
            if scene
                .eye_direction(v)
                .is_some_and(|d| (d - dir).length() < 1e-9)
            {
                return v;
            }
        }
        ViewOrientation::Arbitrary
    }

    /// Sets a standard view: the eye moves around the target at the same distance and the up
    /// vector follows the view; the projection is kept. `Arbitrary` changes nothing.
    pub fn set_view_orientation(&mut self, view: ViewOrientation, scene: &SceneOrientation) {
        let (Some(dir), Some(up)) = (
            scene.eye_direction(view),
            scene.up_for(view, self.up_vector),
        ) else {
            return;
        };
        let distance = self.distance().max(MIN_EXTENT);
        self.eye = self.target + dir * distance;
        self.up_vector = up;
    }

    /// Fits a box (min, max corners) into the view for a viewport of `aspect` = width ÷
    /// height: the target moves to the box centre, the box grows on every side by 2.5% of
    /// its diagonal, and the extents cover its projection with one of them widened to the
    /// aspect ratio. The eye keeps its direction at the grown box's diagonal from the target.
    pub fn fit_box(&mut self, min: Point3, max: Point3, aspect: f64) {
        let center = min.midpoint(max);
        let diagonal = min.distance_to(max);
        let grow = 0.025 * diagonal;
        let half = Vector3::new(
            (max.x - min.x) / 2.0 + grow,
            (max.y - min.y) / 2.0 + grow,
            (max.z - min.z) / 2.0 + grow,
        );
        let (right, up, back) = self.basis();
        let span = |axis: Vector3| {
            2.0 * (half.x * axis.x.abs() + half.y * axis.y.abs() + half.z * axis.z.abs())
        };
        let (mut w, mut h) = (span(right), span(up));
        if aspect.is_finite() && aspect > 0.0 && h > 0.0 {
            if w / h < aspect {
                w = h * aspect;
            } else {
                h = w / aspect;
            }
        }
        let distance = 2.0 * half.length();
        self.target = center;
        self.eye = center + back * distance.max(MIN_EXTENT);
        self.extents = (w.max(MIN_EXTENT), h.max(MIN_EXTENT));
    }

    /// The camera of a new design: orthographic, top-right iso, scene up kept as the stored
    /// up, fitted to the empty-design box.
    #[must_use]
    pub fn new_design(scene: &SceneOrientation, aspect: f64) -> Self {
        let mut c = Self::create();
        c.up_vector = scene.up;
        c.target = Point3::new(0.0, 0.0, 0.0);
        if let Some(dir) = scene.eye_direction(ViewOrientation::IsoTopRight) {
            c.eye = c.target + dir * 10.0;
        }
        c.fit_box(
            Point3::new(-5.0, -5.0, -5.0),
            Point3::new(5.0, 5.0, 5.0),
            aspect,
        );
        c
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::last_error;

    fn close(a: Vector3, b: Vector3) -> bool {
        (a - b).length() < 1e-12
    }

    fn v(x: f64, y: f64, z: f64) -> Vector3 {
        Vector3::new(x, y, z)
    }

    #[test]
    fn standard_views_z_up() {
        let s = SceneOrientation::z_up();
        let r3 = 3f64.sqrt();
        let r6 = 6f64.sqrt();
        let rows = [
            (ViewOrientation::Front, v(0.0, -1.0, 0.0), v(0.0, 0.0, 1.0)),
            (ViewOrientation::Back, v(0.0, 1.0, 0.0), v(0.0, 0.0, 1.0)),
            (ViewOrientation::Left, v(-1.0, 0.0, 0.0), v(0.0, 0.0, 1.0)),
            (ViewOrientation::Right, v(1.0, 0.0, 0.0), v(0.0, 0.0, 1.0)),
            (
                ViewOrientation::IsoTopRight,
                v(1.0, -1.0, 1.0) / r3,
                v(-1.0, 1.0, 2.0) / r6,
            ),
            (
                ViewOrientation::IsoTopLeft,
                v(-1.0, -1.0, 1.0) / r3,
                v(1.0, 1.0, 2.0) / r6,
            ),
            (
                ViewOrientation::IsoBottomRight,
                v(1.0, -1.0, -1.0) / r3,
                v(1.0, -1.0, 2.0) / r6,
            ),
            (
                ViewOrientation::IsoBottomLeft,
                v(-1.0, -1.0, -1.0) / r3,
                v(-1.0, -1.0, 2.0) / r6,
            ),
        ];
        for (view, eye, up) in rows {
            assert!(close(s.eye_direction(view).unwrap(), eye), "{view:?}");
            assert!(close(s.up_for(view, s.up).unwrap(), up), "{view:?}");
        }
        // From the home (iso) up, Top looks up +F and Bottom −F.
        let home_up = s.up_for(ViewOrientation::IsoTopRight, s.up).unwrap();
        assert!(close(
            s.eye_direction(ViewOrientation::Top).unwrap(),
            v(0.0, 0.0, 1.0)
        ));
        assert!(close(
            s.up_for(ViewOrientation::Top, home_up).unwrap(),
            v(0.0, 1.0, 0.0)
        ));
        let below = -home_up;
        assert!(close(
            s.up_for(ViewOrientation::Bottom, below).unwrap(),
            v(0.0, -1.0, 0.0)
        ));
        assert!(s.eye_direction(ViewOrientation::Arbitrary).is_none());
    }

    #[test]
    fn standard_views_y_up() {
        let s = SceneOrientation::of_modeling_orientation(0);
        let r3 = 3f64.sqrt();
        let r6 = 6f64.sqrt();
        let rows = [
            (ViewOrientation::Front, v(0.0, 0.0, 1.0), v(0.0, 1.0, 0.0)),
            (ViewOrientation::Back, v(0.0, 0.0, -1.0), v(0.0, 1.0, 0.0)),
            (ViewOrientation::Left, v(-1.0, 0.0, 0.0), v(0.0, 1.0, 0.0)),
            (ViewOrientation::Right, v(1.0, 0.0, 0.0), v(0.0, 1.0, 0.0)),
            (
                ViewOrientation::IsoTopRight,
                v(1.0, 1.0, 1.0) / r3,
                v(-1.0, 2.0, -1.0) / r6,
            ),
            (
                ViewOrientation::IsoTopLeft,
                v(-1.0, 1.0, 1.0) / r3,
                v(1.0, 2.0, -1.0) / r6,
            ),
            (
                ViewOrientation::IsoBottomRight,
                v(1.0, -1.0, 1.0) / r3,
                v(1.0, 2.0, 1.0) / r6,
            ),
            (
                ViewOrientation::IsoBottomLeft,
                v(-1.0, -1.0, 1.0) / r3,
                v(-1.0, 2.0, 1.0) / r6,
            ),
        ];
        for (view, eye, up) in rows {
            assert!(close(s.eye_direction(view).unwrap(), eye), "{view:?}");
            assert!(close(s.up_for(view, s.up).unwrap(), up), "{view:?}");
        }
        let home_up = s.up_for(ViewOrientation::IsoTopRight, s.up).unwrap();
        assert!(close(
            s.eye_direction(ViewOrientation::Top).unwrap(),
            v(0.0, 1.0, 0.0)
        ));
        assert!(close(
            s.up_for(ViewOrientation::Top, home_up).unwrap(),
            v(0.0, 0.0, -1.0)
        ));
        assert!(close(
            s.eye_direction(ViewOrientation::Bottom).unwrap(),
            v(0.0, -1.0, 0.0)
        ));
        assert!(close(
            s.up_for(ViewOrientation::Bottom, -home_up).unwrap(),
            v(0.0, 0.0, 1.0)
        ));
    }

    #[test]
    fn camera_checks() {
        let mut c = Camera::create();
        assert_eq!(c.perspective_angle(), default_perspective_angle());
        assert!(c.set_perspective_angle(PERSPECTIVE_ANGLE_MIN).is_err());
        assert_eq!(last_error().0, 3);
        assert!(c.set_perspective_angle(PERSPECTIVE_ANGLE_MAX).is_err());
        assert!(c.set_perspective_angle(f64::NAN).is_err());
        assert!(c.set_perspective_angle(1.0).unwrap());
        assert!(c.set_extents(0.0, 0.0).is_err());
        assert!(c.set_extents(1.0, 1e-6).is_err());
        assert!(c.set_extents(20.0, 10.0).unwrap());
        assert_eq!(c.get_extents().unwrap(), (20.0, 10.0));
        assert!(c.set_view_extents(1e-7).is_err());
        assert!(c.set_view_extents(4.0).unwrap());
        assert_eq!(c.get_extents().unwrap(), (4.0, 4.0));
        c.camera_type = CameraType::Perspective;
        assert!(c.get_extents().is_err());
        assert!(c.set_extents(1.0, 1.0).is_err());
        assert!(CameraType::from_value(3).is_err());
        assert_eq!(
            ViewOrientation::from_value(10).unwrap(),
            ViewOrientation::Top
        );
        assert!(ViewOrientation::from_value(11).is_err());
    }

    #[test]
    fn view_orientation_round_trip() {
        let s = SceneOrientation::z_up();
        let mut c = Camera::create();
        c.camera_type = CameraType::Perspective;
        c.set_view_orientation(ViewOrientation::Front, &s);
        assert_eq!(c.view_orientation(&s), ViewOrientation::Front);
        assert_eq!(c.camera_type, CameraType::Perspective);
        assert!((c.distance() - 10.0).abs() < 1e-12);
        c.set_view_orientation(ViewOrientation::IsoBottomLeft, &s);
        assert_eq!(c.view_orientation(&s), ViewOrientation::IsoBottomLeft);
        c.eye = Point3::new(1.0, 2.0, 3.0);
        assert_eq!(c.view_orientation(&s), ViewOrientation::Arbitrary);
    }

    #[test]
    fn new_design_camera_and_fit() {
        let s = SceneOrientation::z_up();
        // A viewport whose aspect equals the projected box keeps both extents.
        let natural = 15.366_965_497 / 17.744_237_364;
        let c = Camera::new_design(&s, natural);
        assert_eq!(c.camera_type, CameraType::Orthographic);
        assert_eq!(c.target, Point3::new(0.0, 0.0, 0.0));
        assert_eq!(c.up_vector, Vector3::Z);
        assert_eq!(c.view_orientation(&s), ViewOrientation::IsoTopRight);
        let (w, h) = c.get_extents().unwrap();
        assert!((w - 15.367).abs() < 1e-3, "{w}");
        assert!((h - 17.744).abs() < 1e-3, "{h}");
        // A 2:1 viewport widens the width.
        let wide = Camera::new_design(&s, 2.0);
        let (w2, h2) = wide.get_extents().unwrap();
        assert!((h2 - 17.744).abs() < 1e-3);
        assert!((w2 - 2.0 * h2).abs() < 1e-9);
        // A tall viewport widens the height.
        let tall = Camera::new_design(&s, 0.5);
        let (w3, h3) = tall.get_extents().unwrap();
        assert!((w3 - 15.367).abs() < 1e-3);
        assert!((h3 - 2.0 * w3).abs() < 1e-9);
    }
}
