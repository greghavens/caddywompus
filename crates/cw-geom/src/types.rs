//! The curve and surface type enumerations, with Fusion's numeric values.

/// Fusion's `Curve2DTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum Curve2DType {
    /// A line segment.
    Line2D = 0,
    /// A circular arc.
    Arc2D = 1,
    /// A full circle.
    Circle2D = 2,
    /// A full ellipse.
    Ellipse2D = 3,
    /// An elliptical arc.
    EllipticalArc2D = 4,
    /// An unbounded line (no 2D class produces it).
    InfiniteLine2D = 5,
    /// A NURBS curve.
    NurbsCurve2D = 6,
    /// A polyline.
    Polyline2D = 7,
}

/// Fusion's `Curve3DTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum Curve3DType {
    /// A line segment.
    Line3D = 0,
    /// A circular arc.
    Arc3D = 1,
    /// A full circle.
    Circle3D = 2,
    /// A full ellipse.
    Ellipse3D = 3,
    /// An elliptical arc.
    EllipticalArc3D = 4,
    /// An unbounded line.
    InfiniteLine3D = 5,
    /// A NURBS curve.
    NurbsCurve3D = 6,
    /// A polyline.
    Polyline3D = 7,
}

/// Fusion's `SurfaceTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum SurfaceType {
    /// An infinite plane.
    Plane = 0,
    /// A circular cylinder.
    Cylinder = 1,
    /// A circular cone.
    Cone = 2,
    /// A sphere.
    Sphere = 3,
    /// A torus.
    Torus = 4,
    /// An elliptical cylinder.
    EllipticalCylinder = 5,
    /// An elliptical cone.
    EllipticalCone = 6,
    /// A NURBS surface.
    Nurbs = 7,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values() {
        assert_eq!(Curve2DType::Line2D as i32, 0);
        assert_eq!(Curve2DType::EllipticalArc2D as i32, 4);
        assert_eq!(Curve2DType::InfiniteLine2D as i32, 5);
        assert_eq!(Curve2DType::Polyline2D as i32, 7);
        assert_eq!(Curve3DType::Arc3D as i32, 1);
        assert_eq!(Curve3DType::InfiniteLine3D as i32, 5);
        assert_eq!(Curve3DType::NurbsCurve3D as i32, 6);
        assert_eq!(SurfaceType::Plane as i32, 0);
        assert_eq!(SurfaceType::EllipticalCone as i32, 6);
        assert_eq!(SurfaceType::Nurbs as i32, 7);
    }
}
