//! How joints and joint origins compose their frames (design-structure.md §10.2, §11.1).
//!
//! A joint holds when side one's frame, placed by its occurrence, equals side two's frame
//! placed by its occurrence and then moved, in side two's axes, by the motion of the
//! current degree-of-freedom values, by the offsets along X, Y and Z, by the X angle, the
//! Y angle and the Z angle (each about the axes already moved), and finally by the flips:
//! `isFlipped` is a half turn about X, the X-axis alignment flip a half turn about Z, and
//! both together a half turn about Y.
//!
//! A joint origin starts from its geometry's frame; a Z-axis entity replaces Z and then an
//! X-axis entity replaces X (each keeping the frame orthonormal), the X and Y axes turn by
//! the angle about Z, `isFlipped` turns the frame half a turn about its X, and the origin
//! moves by the offsets along the final axes.

use super::frame::Frame;
use super::motion::{Direction, MotionSpec};
use crate::matrix;
use crate::properties::solid::{cross, dot, norm, scale, unit};
use crate::types::Transform;

/// The rotation about a unit axis through the origin.
#[must_use]
pub fn rotation(axis: [f64; 3], angle: f64) -> Transform {
    super::motion::rotation_about(axis, [0.0; 3], angle)
}

/// The translation by a vector.
#[must_use]
pub fn translation(v: [f64; 3]) -> Transform {
    crate::types::translation(v[0], v[1], v[2])
}

const X: [f64; 3] = [1.0, 0.0, 0.0];
const Y: [f64; 3] = [0.0, 1.0, 0.0];
const Z: [f64; 3] = [0.0, 0.0, 1.0];

/// The alignment values of a joint.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Alignment {
    /// The X, Y and Z offsets (cm).
    pub offset: [f64; 3],
    /// The X, Y and Z angles (rad).
    pub angle: [f64; 3],
    /// `isFlipped`.
    pub flipped: bool,
    /// `isXAxisAlignmentFlipped`.
    pub x_flipped: bool,
}

/// The flip of a joint as a placement.
#[must_use]
pub fn flip(flipped: bool, x_flipped: bool) -> Transform {
    use std::f64::consts::PI;
    match (flipped, x_flipped) {
        (false, false) => crate::types::IDENTITY,
        (true, false) => rotation(X, PI),
        (false, true) => rotation(Z, PI),
        (true, true) => rotation(Y, PI),
    }
}

/// The placement, relative to side two's frame, that side one's frame must have: the
/// motion, the offsets, the X, Y and Z angles and the flip.
#[must_use]
pub fn joint_offset(motion: &Transform, a: &Alignment) -> Transform {
    matrix::compose([
        motion,
        &translation(a.offset),
        &rotation(X, a.angle[0]),
        &rotation(Y, a.angle[1]),
        &rotation(Z, a.angle[2]),
        &flip(a.flipped, a.x_flipped),
    ])
}

/// A unit direction of a motion in side two's own axes; a custom direction uses `custom`
/// (already expressed in those axes).
fn local_direction(d: &Direction, custom: Option<[f64; 3]>) -> Option<[f64; 3]> {
    match d {
        Direction::X => Some(X),
        Direction::Y => Some(Y),
        Direction::Z => Some(Z),
        Direction::Custom(_) => custom.and_then(unit),
    }
}

/// The two slide directions of a planar motion with normal `n` (side two's axes).
#[must_use]
pub fn planar_axes(
    normal: &Direction,
    n: [f64; 3],
    primary: Option<[f64; 3]>,
) -> ([f64; 3], [f64; 3]) {
    let p = match primary.and_then(unit) {
        Some(p) => p,
        None => super::motion::planar_slides(normal, &Frame::WORLD, n).0,
    };
    (p, cross(n, p))
}

/// The custom directions a motion needs, in its order: rotation axis or slide direction
/// first, then the slide of a pin-slot, the planar primary, the ball yaw.
pub type CustomDirections = [Option<[f64; 3]>; 2];

/// The placement a motion's values give, in side two's axes. `None` when a custom
/// direction is missing or the values do not fit the motion.
#[must_use]
pub fn motion_transform(
    m: &MotionSpec,
    values: &[f64],
    custom: &CustomDirections,
) -> Option<Transform> {
    let v = |i: usize| values.get(i).copied();
    Some(match m {
        MotionSpec::Rigid => crate::types::IDENTITY,
        MotionSpec::Revolute { axis } => rotation(local_direction(axis, custom[0])?, v(0)?),
        MotionSpec::Slider { direction } => {
            translation(scale(local_direction(direction, custom[0])?, v(0)?))
        }
        MotionSpec::Cylindrical { axis } => {
            let a = local_direction(axis, custom[0])?;
            matrix::multiply(&rotation(a, v(0)?), &translation(scale(a, v(1)?)))
        }
        MotionSpec::PinSlot { axis, slide } => {
            let a = local_direction(axis, custom[0])?;
            // A slide along the rotation axis is remapped: a rotation about X or Y
            // slides along Z, one about Z along X.
            let s = match (axis, slide) {
                (Direction::X, Direction::X) | (Direction::Y, Direction::Y) => Z,
                (Direction::Z, Direction::Z) => X,
                _ => local_direction(slide, custom[1])?,
            };
            matrix::multiply(&translation(scale(s, v(1)?)), &rotation(a, v(0)?))
        }
        MotionSpec::Planar { normal, .. } => {
            let n = local_direction(normal, custom[0])?;
            let (p, q) = planar_axes(normal, n, custom[1]);
            let shift = [
                p[0] * v(1)? + q[0] * v(2)?,
                p[1] * v(1)? + q[1] * v(2)?,
                p[2] * v(1)? + q[2] * v(2)?,
            ];
            matrix::multiply(&translation(shift), &rotation(n, v(0)?))
        }
        MotionSpec::Ball { pitch, yaw } => {
            // An intrinsic chain: pitch about the pitch axis, yaw about the turned yaw
            // axis, roll about the pitch axis turned by both.
            let p = local_direction(pitch, custom[0])?;
            let y = local_direction(yaw, custom[1])?;
            matrix::compose([
                &rotation(p, v(0)?),
                &rotation(y, v(1)?),
                &rotation(p, v(2)?),
            ])
        }
    })
}

/// The placement of a joint origin from its geometry frame.
#[must_use]
pub fn origin_frame(
    geometry: &Frame,
    z_axis: Option<[f64; 3]>,
    x_axis: Option<[f64; 3]>,
    angle: f64,
    flipped: bool,
    offset: [f64; 3],
) -> Option<Frame> {
    let mut z = geometry.z;
    let mut x = geometry.x;
    if let Some(nz) = z_axis.and_then(unit) {
        // A new Z parallel to X hands the old Z to X.
        if norm(cross(nz, x)) < 1e-9 {
            x = z;
        }
        z = nz;
    }
    if let Some(nx) = x_axis.and_then(unit) {
        // A new X parallel to Z hands the old X to Z.
        if norm(cross(nx, z)) < 1e-9 {
            z = x;
        }
        x = nx;
    }
    let mut f = Frame::from_z(geometry.origin, z, Some(x))?;
    // Turn X and Y about Z.
    let (s, c) = angle.sin_cos();
    let (fx, fy) = (f.x, f.y);
    f.x = [
        c * fx[0] + s * fy[0],
        c * fx[1] + s * fy[1],
        c * fx[2] + s * fy[2],
    ];
    f.y = cross(f.z, f.x);
    if flipped {
        f.y = scale(f.y, -1.0);
        f.z = scale(f.z, -1.0);
    }
    let shift = [
        f.x[0] * offset[0] + f.y[0] * offset[1] + f.z[0] * offset[2],
        f.x[1] * offset[0] + f.y[1] * offset[1] + f.z[1] * offset[2],
        f.x[2] * offset[0] + f.y[2] * offset[1] + f.z[2] * offset[2],
    ];
    f.origin = [
        f.origin[0] + shift[0],
        f.origin[1] + shift[1],
        f.origin[2] + shift[2],
    ];
    Some(f)
}

/// A direction expressed in a frame's own axes.
#[must_use]
pub fn into_frame(f: &Frame, v: [f64; 3]) -> [f64; 3] {
    [dot(v, f.x), dot(v, f.y), dot(v, f.z)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn close(a: &Transform, b: &Transform) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12)
    }

    #[test]
    fn the_two_flips_combine_into_a_half_turn_about_y() {
        let both = matrix::multiply(&flip(true, false), &flip(false, true));
        assert!(close(&both, &flip(true, true)));
        let f = flip(true, false);
        // Z and Y reverse, X stays.
        assert_eq!((f[0], f[5], f[10]), (1.0, -1.0, -1.0));
    }

    #[test]
    fn offsets_and_angles_apply_in_side_two_axes() {
        let a = Alignment {
            offset: [1.0, 2.0, 3.0],
            angle: [0.0, 0.0, FRAC_PI_2],
            ..Alignment::default()
        };
        let t = joint_offset(&crate::types::IDENTITY, &a);
        assert_eq!((t[3], t[7], t[11]), (1.0, 2.0, 3.0));
        // X turned onto Y.
        assert!(t[0].abs() < 1e-15 && (t[4] - 1.0).abs() < 1e-15);
    }

    #[test]
    fn motions_follow_their_values() {
        let rev = MotionSpec::Revolute { axis: Direction::Z };
        let m = motion_transform(&rev, &[FRAC_PI_2], &[None, None]).unwrap();
        assert!((m[4] - 1.0).abs() < 1e-15);
        let cyl = MotionSpec::Cylindrical { axis: Direction::Z };
        let m = motion_transform(&cyl, &[PI, 2.0], &[None, None]).unwrap();
        assert_eq!(m[11], 2.0);
        assert!(motion_transform(&rev, &[], &[None, None]).is_none());
        let custom = MotionSpec::Slider {
            direction: Direction::Custom(Box::new(
                crate::construction::definition::RefSpec::Point([0.0; 3]),
            )),
        };
        assert!(motion_transform(&custom, &[1.0], &[None, None]).is_none());
        let m = motion_transform(&custom, &[2.0], &[Some([0.0, 3.0, 0.0]), None]).unwrap();
        assert_eq!((m[3], m[7]), (0.0, 2.0));
    }

    #[test]
    fn origin_frames_turn_then_flip_then_offset() {
        let f = origin_frame(&Frame::WORLD, None, None, FRAC_PI_2, true, [1.0, 0.0, 2.0]).unwrap();
        // X turned onto world Y; flip reverses Y and Z; offsets along the final axes.
        assert!((f.x[1] - 1.0).abs() < 1e-15);
        assert!((f.z[2] + 1.0).abs() < 1e-15);
        assert!((f.origin[1] - 1.0).abs() < 1e-15 && (f.origin[2] + 2.0).abs() < 1e-15);
        // A Z-axis entity along world X: X takes the old Z.
        let g = origin_frame(&Frame::WORLD, Some(X), None, 0.0, false, [0.0; 3]).unwrap();
        assert_eq!(g.z, X);
        assert_eq!(g.x, Z);
    }
}
