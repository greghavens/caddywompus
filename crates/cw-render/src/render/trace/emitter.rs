//! Direct-light sampling for finite lamps. The input intensity belongs to
//! the whole lamp. Uniform length or area sampling cancels that measure in
//! the estimator, so changing size does not multiply the light's power.
use super::{
    bsdf::Frame,
    vec::{Ray, V3},
};
use std::f32::consts::{PI, TAU};

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Shape {
    Point,
    Line(f32),
    Disc(f32),
    Rectangle(f32, f32),
    Sphere(f32),
    Cylinder(f32, f32),
}
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Pattern {
    Uniform,
    Diffuse,
    Cone(f32, f32),
    Web(std::sync::Arc<super::ies::Web>),
}
/// A finite photometric source, positioned in world space.
#[derive(Clone, Debug, PartialEq)]
pub struct Emitter {
    pub(crate) origin: V3,
    pub(crate) frame: Frame,
    pub(crate) shape: Shape,
    pub(crate) pattern: Pattern,
    pub(crate) intensity: V3,
    pub(crate) visible: bool,
}
impl Emitter {
    fn point(&self, (u, v): (f32, f32)) -> V3 {
        let (sn, cs) = (u * TAU).sin_cos();
        let in_plane = |r: f32| V3::new(cs * r, sn * r, 0.);
        let sample = match self.shape {
            Shape::Point => V3::ZERO,
            Shape::Line(length) => V3::new(0., (v - 0.5) * length, 0.),
            Shape::Disc(radius) => in_plane(v.sqrt() * radius),
            Shape::Rectangle(w, h) => V3::new((u - 0.5) * w, (v - 0.5) * h, 0.),
            Shape::Sphere(radius) => {
                let z = 2. * v - 1.;
                let r = (1. - z * z).max(0.).sqrt();
                V3::new(cs * r, sn * r, z) * radius
            }
            Shape::Cylinder(radius, height) => {
                V3::new(cs * radius, sn * radius, (v - 0.5) * height)
            }
        };
        self.origin + self.frame.to_world(sample)
    }
    // Geometric weighting relative to the lamp's on-axis intensity. For
    // curved shells the ratio is total area / projected area. Its average
    // over uniform surface samples equals one for each viewing direction.
    fn weight(&self, point: V3, emitted: V3) -> f32 {
        let cos = self.frame.n.dot(emitted);
        let angular = match self.pattern {
            Pattern::Web(ref profile) => profile.lookup(self.frame.to_local(emitted)),
            Pattern::Uniform => 1.,
            Pattern::Diffuse => cos.max(0.),
            Pattern::Cone(inside, outside) => super::scene::spot_weight(cos, inside, outside),
        };
        let surf = match self.shape {
            Shape::Sphere(r) if r > 0. => 4. * ((point - self.origin) / r).dot(emitted).max(0.),
            Shape::Cylinder(r, _) if r > 0. => {
                let d = point - self.origin;
                let radial = (d - self.frame.n * d.dot(self.frame.n)) / r;
                PI * radial.dot(emitted).max(0.)
            }
            Shape::Disc(_) | Shape::Rectangle(..) if matches!(self.pattern, Pattern::Uniform) => {
                cos.abs()
            }
            _ => 1.,
        };
        surf * angular
    }
    pub(crate) fn sample(&self, p: V3, uv: (f32, f32)) -> Option<(V3, f32, V3)> {
        let q = self.point(uv);
        let d = q - p;
        let d2 = d.dot(d);
        if d2 <= 0. {
            return None;
        }
        let distance = d2.sqrt();
        let wi = d / distance;
        let w = self.weight(q, -wi);
        (w > 0.).then_some((wi, distance, self.intensity * (w / d2)))
    }

    pub(crate) fn hit(&self, ray: Ray) -> Option<(f32, V3)> {
        if !self.visible {
            return None;
        }
        let p = self.frame.to_local(ray.origin - self.origin);
        let d = self.frame.to_local(ray.dir);
        let (t, area) = match self.shape {
            Shape::Disc(r) | Shape::Rectangle(r, _) => {
                let t = -p.z / d.z;
                let q = p + d * t;
                match self.shape {
                    Shape::Disc(_) if q.x * q.x + q.y * q.y <= r * r => (t, PI * r * r),
                    Shape::Rectangle(_, h) if q.x.abs() <= r * 0.5 && q.y.abs() <= h * 0.5 => {
                        (t, r * h)
                    }
                    _ => return None,
                }
            }
            Shape::Sphere(r) | Shape::Cylinder(r, _) => {
                let (a, b, c, area) = if let Shape::Cylinder(_, h) = self.shape {
                    (
                        d.x * d.x + d.y * d.y,
                        p.x * d.x + p.y * d.y,
                        p.x * p.x + p.y * p.y - r * r,
                        TAU * r * h,
                    )
                } else {
                    (d.dot(d), p.dot(d), p.dot(p) - r * r, 4. * PI * r * r)
                };
                let t = (-b - (b * b - a * c).sqrt()) / a;
                if let Shape::Cylinder(_, h) = self.shape
                    && (p.z + t * d.z).abs() > 0.5 * h
                {
                    return None;
                }
                (t, area)
            }
            Shape::Point | Shape::Line(_) => return None,
        };
        if !(t > 0. && t.is_finite() && area > 0.) {
            return None;
        }
        let q = ray.at(t);
        let c = match self.shape {
            Shape::Sphere(r) => (q - self.origin).dot(-ray.dir) / r,
            Shape::Cylinder(r, _) => {
                let local = p + d * t;
                -(local.x * d.x + local.y * d.y) / r
            }
            _ => d.z.abs(),
        };
        let w = self.weight(q, -ray.dir);
        (c > 0. && w > 0.).then(|| (t, self.intensity * (w / (c * area))))
    }
}
