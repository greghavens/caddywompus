//! The geometric operations the sheet-metal features apply to sheet bodies.
//!
//! Each operation works on the unfolded form kept by [`crate::body::SheetBody`]: it adds
//! or reshapes pieces of the flat region and the solid is regenerated from them.

use std::f64::consts::TAU;

use cw_features::extrude::{ProfileGeometry, ProfileShape};
use cw_math::{Point3, Vector3};

use crate::body::{BodyKey, Frame, P2, Seg, SheetBody};
use crate::enums::FlangeOrientations;
use crate::error::SheetMetalError;

/// An in-plane axis for a plane with unit normal `n`: the world X axis projected into
/// the plane, or the world Y axis when X is (nearly) normal to it.
fn plane_x_axis(n: Vector3) -> Vector3 {
    let pick = if n.x.abs() < 0.9 {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    let d = pick.dot(n);
    (pick - n * d).normalized()
}

/// The flat placement of a sheet whose reference side lies in a profile plane: origin at
/// the profile origin, `w` along `normal`.
pub(crate) fn plane_frame(origin: Point3, normal: Vector3) -> Frame {
    let n = normal.normalized();
    Frame::from_xz(origin, plane_x_axis(n), n)
}

/// The flat coordinates of model point `p` in `frame` (whose `w` is ignored).
pub(crate) fn to_flat(frame: &Frame, p: Point3) -> P2 {
    let rel = [p.x - frame.o[0], p.y - frame.o[1], p.z - frame.o[2]];
    P2::new(
        rel[0] * frame.x[0] + rel[1] * frame.x[1] + rel[2] * frame.x[2],
        rel[0] * frame.y[0] + rel[1] * frame.y[1] + rel[2] * frame.y[2],
    )
}

/// The outline of a closed profile in `frame`'s flat coordinates.
fn profile_outline(frame: &Frame, profile: &ProfileGeometry) -> Result<Vec<Seg>, SheetMetalError> {
    match &profile.shape {
        ProfileShape::Circle { center, radius } => {
            let c = to_flat(frame, *center);
            Ok(vec![Seg::Arc {
                c,
                r: *radius,
                start: 0.0,
                sweep: TAU,
            }])
        }
        ProfileShape::Polygon { points, closed } => {
            if !*closed || points.len() < 3 {
                return Err(SheetMetalError::Compute(
                    "a base flange needs a closed profile",
                ));
            }
            let flat: Vec<P2> = points.iter().map(|&p| to_flat(frame, p)).collect();
            Ok(crate::body::polygon(&flat))
        }
        ProfileShape::Unresolved => Err(SheetMetalError::Compute(
            "the profile no longer resolves to geometry",
        )),
    }
}

/// The body a base flange builds from one closed profile: the profile's region,
/// thickened by `thickness` on the side `orientation` names (side one is the positive
/// side of the profile normal, side two the negative side, centered splits it).
pub(crate) fn base_flange_body(
    key: BodyKey,
    profile: &ProfileGeometry,
    orientation: FlangeOrientations,
    thickness: f64,
) -> Result<SheetBody, SheetMetalError> {
    let n = profile.normal.normalized();
    let x = plane_x_axis(n);
    let frame = match orientation {
        FlangeOrientations::SideOne => Frame::from_xz(profile.origin, x, n),
        FlangeOrientations::SideTwo => Frame::from_xz(profile.origin, x, -n),
        FlangeOrientations::Centered => {
            Frame::from_xz(profile.origin + n * (-thickness / 2.0), x, n)
        }
    };
    let outline = profile_outline(&frame, profile)?;
    Ok(SheetBody::from_panel(key, thickness, outline, frame))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::FaceKind;

    fn rectangle() -> ProfileGeometry {
        ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::ORIGIN,
            shape: ProfileShape::Polygon {
                points: vec![
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(10.0, 0.0, 0.0),
                    Point3::new(10.0, 6.0, 0.0),
                    Point3::new(0.0, 6.0, 0.0),
                ],
                closed: true,
            },
        }
    }

    fn key() -> BodyKey {
        BodyKey {
            design: 7,
            index: 0,
        }
    }

    #[test]
    fn the_measured_rectangle_gives_a_quarter_centimetre_plate() {
        let mut body =
            base_flange_body(key(), &rectangle(), FlangeOrientations::SideOne, 0.25).unwrap();
        body.build().unwrap();
        let bb = body.bounding_box();
        assert_eq!(
            [bb.min.x, bb.min.y, bb.min.z, bb.max.x, bb.max.y, bb.max.z],
            [0.0, 0.0, 0.0, 10.0, 6.0, 0.25]
        );
    }

    #[test]
    fn side_two_and_centered_move_the_thickness() {
        let mut two =
            base_flange_body(key(), &rectangle(), FlangeOrientations::SideTwo, 0.25).unwrap();
        two.build().unwrap();
        assert_eq!(two.bounding_box().min.z, -0.25);
        assert_eq!(two.bounding_box().max.z, 0.0);
        let mut centered =
            base_flange_body(key(), &rectangle(), FlangeOrientations::Centered, 0.25).unwrap();
        centered.build().unwrap();
        assert_eq!(centered.bounding_box().min.z, -0.125);
        assert_eq!(centered.bounding_box().max.z, 0.125);
    }

    #[test]
    fn a_circle_profile_gives_a_disc() {
        let profile = ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::new(15.0, 3.0, 0.0),
            shape: ProfileShape::Circle {
                center: Point3::new(15.0, 3.0, 0.0),
                radius: 2.0,
            },
        };
        let mut body =
            base_flange_body(key(), &profile, FlangeOrientations::SideOne, 0.25).unwrap();
        body.build().unwrap();
        let bb = body.bounding_box();
        assert!((bb.max.x - 17.0).abs() < 1e-12 && (bb.min.y - 1.0).abs() < 1e-12);
        // Two caps and one cylindrical side with two loops.
        assert_eq!(body.faces().len(), 3);
        let sides = body
            .faces()
            .iter()
            .filter(|&&f| body.face_kind(f) == Some(FaceKind::Side))
            .count();
        assert_eq!(sides, 1);
        assert!((body.volume() - std::f64::consts::PI * 4.0 * 0.25).abs() < 1e-12);
    }
}
