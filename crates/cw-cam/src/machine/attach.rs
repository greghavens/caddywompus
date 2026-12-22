//! Machine Builder attach frames: where a tool or workpiece mounts on a head, a table or a
//! turret station.

type V = [f64; 3];

fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn len(a: V) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: V) -> V {
    let l = len(a);
    if l > 0.0 { scale(a, 1.0 / l) } else { a }
}

/// Where an attach frame sits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AttachFramePartKind {
    /// A turret station (0).
    TurretStation = 0,
    /// A table or anything else (1).
    Table = 1,
    /// A head (2).
    Head = 2,
}

/// Classifies the part an attach frame belongs to: a head (part type 5); a part of type 4
/// with a parent is a turret station when the parent has a turret definition, otherwise a
/// table; every other case (no part, a type-4 part without a parent) is a table.
#[must_use]
pub fn classify_attach_frame_part(
    part_type: Option<i32>,
    parent_has_turret: Option<bool>,
) -> AttachFramePartKind {
    match (part_type, parent_has_turret) {
        (Some(5), _) => AttachFramePartKind::Head,
        (Some(4), Some(true)) => AttachFramePartKind::TurretStation,
        _ => AttachFramePartKind::Table,
    }
}

/// How an attach frame is defined (`AttachFrameDefinitionMode`), persisted as 0..3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AttachFrameDefinitionMode {
    /// Z and X axes (`ZX`, `AxesZX`).
    AxesZX = 0,
    /// Z and Y axes (`ZY`).
    AxesZY = 1,
    /// X and Y axes (`XY`).
    AxesXY = 2,
    /// A selected coordinate system (`CoordinateSystem`).
    CoordinateSystem = 3,
}

impl AttachFrameDefinitionMode {
    /// The mode of a persisted value; unknown values fall back to `AxesZX`.
    #[must_use]
    pub fn from_value(v: i32) -> Self {
        match v {
            1 => AttachFrameDefinitionMode::AxesZY,
            2 => AttachFrameDefinitionMode::AxesXY,
            3 => AttachFrameDefinitionMode::CoordinateSystem,
            _ => AttachFrameDefinitionMode::AxesZX,
        }
    }
}

/// Rounds near-zero components: each component strictly inside (−1e-9, 1e-9), and NaN,
/// becomes 0. Nothing is snapped to ±1 and the vector is not renormalised.
#[must_use]
pub fn nice_vector(v: V) -> V {
    v.map(|c| {
        if c.is_nan() || (c > -1e-9 && c < 1e-9) {
            0.0
        } else {
            c
        }
    })
}

/// A frame: origin and unit axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// Origin.
    pub origin: V,
    /// X axis.
    pub x: V,
    /// Y axis (`Z × X`).
    pub y: V,
    /// Z axis.
    pub z: V,
}

impl Frame {
    /// A frame from X and Z as given (`Frame::make`): `None` when either is exactly zero or
    /// |x · z| > 1e-10; both are normalised, not orthogonalised.
    #[must_use]
    pub fn make(origin: V, x: V, z: V) -> Option<Frame> {
        if x == [0.0; 3] || z == [0.0; 3] || dot(x, z).abs() > 1e-10 {
            return None;
        }
        let (x, z) = (unit(x), unit(z));
        Some(Frame {
            origin,
            x,
            y: cross(z, x),
            z,
        })
    }

    /// A frame with Z primary and X from a hint (`Frame::makeFromAxisAndHint`): X is the
    /// hint made perpendicular to Z, `(Z × hint) × Z`; when |Z × hint|² < 2^-52 X comes from
    /// Z alone: `(n.y, −n.x, 0)` when |n.z| < 0.5, otherwise `(n.z, 0, −n.x)`, n being the
    /// unit Z. Both axes are normalised.
    #[must_use]
    pub fn make_from_axis_and_hint(origin: V, hint_x: V, axis_z: V) -> Frame {
        let zc = cross(axis_z, hint_x);
        let x = if dot(zc, zc) < f64::EPSILON {
            let n = unit(axis_z);
            if n[2].abs() < 0.5 {
                unit([n[1], -n[0], 0.0])
            } else {
                unit([n[2], 0.0, -n[0]])
            }
        } else {
            unit(cross(zc, axis_z))
        };
        let z = unit(axis_z);
        Frame {
            origin,
            x,
            y: cross(z, x),
            z,
        }
    }
}

/// The parent axis of a turret station as attach frames see it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParentAxis {
    /// Axis direction.
    pub direction: V,
    /// Rotary axis.
    pub is_rotary: bool,
    /// A point of the rotary axis.
    pub rotary_point: V,
}

/// The secondary-axis hint of a turret station frame. Without a parent axis it is the
/// fallback. When Z is parallel to the axis (|z · d| > 0.999999999), a linear axis gives the
/// fallback and a rotary one the unit direction from the frame point to the rotary point with
/// its axial part removed (the fallback when that is zero within 2^-26); otherwise the raw
/// axis direction.
#[must_use]
pub fn turret_secondary_axis_hint(z: V, point: V, parent: Option<ParentAxis>, fallback: V) -> V {
    let Some(a) = parent else {
        return fallback;
    };
    if dot(z, a.direction).abs() > 0.999_999_999 {
        if !a.is_rotary {
            return fallback;
        }
        let d = unit(a.direction);
        let r = sub(a.rotary_point, point);
        let radial = sub(r, scale(d, dot(r, d)));
        if len(radial) <= 2f64.powi(-26) {
            return fallback;
        }
        return unit(radial);
    }
    a.direction
}

/// The Z direction of a turret station frame: the selected Z, else the default. When Z is
/// roughly across the axis (|ẑ · d̂| ≤ 0.5) a rotary axis flips Z to point toward the rotary
/// point; otherwise Z is flipped when it points along the axis direction. Not normalised.
#[must_use]
pub fn turret_z_direction(
    selected: Option<V>,
    default: V,
    point: V,
    parent: Option<ParentAxis>,
) -> V {
    let z = selected.unwrap_or(default);
    let Some(a) = parent else {
        return z;
    };
    if dot(unit(z), unit(a.direction)).abs() <= 0.5 {
        let to_rotary = sub(a.rotary_point, point);
        if a.is_rotary && to_rotary != [0.0; 3] && dot(z, to_rotary) < 0.0 {
            return scale(z, -1.0);
        }
        return z;
    }
    if dot(a.direction, z) > 0.0 {
        scale(z, -1.0)
    } else {
        z
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn part_kinds() {
        assert_eq!(
            classify_attach_frame_part(Some(5), None),
            AttachFramePartKind::Head
        );
        assert_eq!(
            classify_attach_frame_part(Some(4), Some(true)),
            AttachFramePartKind::TurretStation
        );
        assert_eq!(
            classify_attach_frame_part(Some(4), Some(false)),
            AttachFramePartKind::Table
        );
        assert_eq!(
            classify_attach_frame_part(Some(4), None),
            AttachFramePartKind::Table
        );
        assert_eq!(
            classify_attach_frame_part(None, None),
            AttachFramePartKind::Table
        );
        assert_eq!(
            AttachFrameDefinitionMode::from_value(9),
            AttachFrameDefinitionMode::AxesZX
        );
        assert_eq!(
            AttachFrameDefinitionMode::from_value(3),
            AttachFrameDefinitionMode::CoordinateSystem
        );
    }

    #[test]
    fn nice_vectors_only_zero_tiny_components() {
        assert_eq!(nice_vector([5e-10, -9.9e-10, f64::NAN]), [0.0, 0.0, 0.0]);
        assert_eq!(
            nice_vector([1e-9, 0.999_999_999_9, -1e-9]),
            [1e-9, 0.999_999_999_9, -1e-9]
        );
    }

    #[test]
    fn frames() {
        assert!(Frame::make([0.0; 3], [0.0; 3], [0.0, 0.0, 1.0]).is_none());
        assert!(Frame::make([0.0; 3], [1.0, 0.0, 1e-9], [0.0, 0.0, 1.0]).is_none());
        let f = Frame::make([0.0; 3], [2.0, 0.0, 0.0], [0.0, 0.0, 3.0]).unwrap();
        assert_eq!(
            (f.x, f.y, f.z),
            ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0])
        );
        let h = Frame::make_from_axis_and_hint([0.0; 3], [1.0, 0.0, 1.0], [0.0, 0.0, 2.0]);
        assert_eq!(h.x, [1.0, 0.0, 0.0]);
        assert_eq!(h.y, [0.0, 1.0, 0.0]);
        // A hint along Z falls back: |n.z| >= 0.5 gives (n.z, 0, -n.x).
        let p = Frame::make_from_axis_and_hint([0.0; 3], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0]);
        assert_eq!(p.x, [1.0, 0.0, 0.0]);
        let q = Frame::make_from_axis_and_hint([0.0; 3], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        assert_eq!(q.x, [0.0, -1.0, 0.0]);
    }

    #[test]
    fn turret_hints_and_z() {
        let fallback = [0.0, 1.0, 0.0];
        let rot = ParentAxis {
            direction: [0.0, 0.0, 1.0],
            is_rotary: true,
            rotary_point: [0.0, 0.0, 0.0],
        };
        let lin = ParentAxis {
            is_rotary: false,
            ..rot
        };
        let z = [0.0, 0.0, 1.0];
        assert_eq!(
            turret_secondary_axis_hint(z, [5.0, 0.0, 0.0], None, fallback),
            fallback
        );
        assert_eq!(
            turret_secondary_axis_hint(z, [5.0, 0.0, 0.0], Some(lin), fallback),
            fallback
        );
        assert_eq!(
            turret_secondary_axis_hint(z, [5.0, 0.0, 7.0], Some(rot), fallback),
            [-1.0, 0.0, 0.0]
        );
        assert_eq!(
            turret_secondary_axis_hint(z, [0.0, 0.0, 7.0], Some(rot), fallback),
            fallback
        );
        assert_eq!(
            turret_secondary_axis_hint([1.0, 0.0, 0.0], [5.0, 0.0, 0.0], Some(rot), fallback),
            [0.0, 0.0, 1.0]
        );
        // Across the axis: a rotary axis turns Z toward the rotary point.
        assert_eq!(
            turret_z_direction(Some([2.0, 0.0, 0.0]), z, [5.0, 0.0, 0.0], Some(rot)),
            [-2.0, 0.0, 0.0]
        );
        assert_eq!(
            turret_z_direction(Some([2.0, 0.0, 0.0]), z, [5.0, 0.0, 0.0], Some(lin)),
            [2.0, 0.0, 0.0]
        );
        // Along the axis: Z is turned against the axis direction.
        assert_eq!(
            turret_z_direction(None, z, [5.0, 0.0, 0.0], Some(lin)),
            [0.0, 0.0, -1.0]
        );
        assert_eq!(turret_z_direction(None, z, [5.0, 0.0, 0.0], None), z);
    }
}
