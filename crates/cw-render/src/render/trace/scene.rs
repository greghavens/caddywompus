//! The scene the ray tracer renders: triangle meshes with their materials, the camera, the
//! environment and background, the ground and the lights.

use std::f32::consts::PI;
use std::sync::Arc;

use super::bvh::{Bvh, Tri};
use super::env::{EnvSampler, LatLong};
use super::material::Material;
use super::tonemap::ToneMap;
use super::vec::{Ray, V3};

/// A triangle mesh with one material.
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    /// Vertex positions (world, cm).
    pub positions: Vec<V3>,
    /// Vertex normals (world); empty: computed from the triangles.
    pub normals: Vec<V3>,
    /// Vertex tangents (world); empty: derived.
    pub tangents: Vec<V3>,
    /// Vertex bitangents (world); empty: derived.
    pub bitangents: Vec<V3>,
    /// Texture coordinate sets, each one pair per vertex.
    pub uv_sets: Vec<Vec<[f32; 2]>>,
    /// Triangles.
    pub indices: Vec<[u32; 3]>,
    /// Material index.
    pub material: usize,
    /// Object-space positions per vertex (procedural textures); empty: the world positions.
    pub object_positions: Vec<V3>,
    /// Whether this is the ground (not part of the model's alpha or bounds).
    pub is_ground: bool,
}

impl Mesh {
    /// Fills in missing normals (area-weighted smooth normals over shared vertices), tangents
    /// and bitangents.
    pub fn finish(&mut self) {
        let n = self.positions.len();
        if self.normals.len() != n {
            let mut acc = vec![V3::ZERO; n];
            for t in &self.indices {
                let [a, b, c] = t.map(|i| i as usize);
                let w = (self.positions[b] - self.positions[a])
                    .cross(self.positions[c] - self.positions[a]);
                acc[a] += w;
                acc[b] += w;
                acc[c] += w;
            }
            self.normals = acc
                .into_iter()
                .map(|v| {
                    if v.length() >= 1.0e-30 {
                        v.normalize()
                    } else {
                        v
                    }
                })
                .collect();
        }
        if self.tangents.len() != n {
            self.tangents = self.derive_tangents();
        }
        if self.bitangents.len() != n {
            self.bitangents = self
                .normals
                .iter()
                .zip(&self.tangents)
                .map(|(nn, t)| nn.cross(*t))
                .collect();
        }
    }

    fn derive_tangents(&self) -> Vec<V3> {
        let n = self.positions.len();
        let Some(uv) = self.uv_sets.first().filter(|u| u.len() == n) else {
            // A fixed axis frame: the tangent is the X axis made perpendicular to the normal
            // (the Z axis where the normal is along X).
            return self
                .normals
                .iter()
                .map(|nn| {
                    let a = if nn.x.abs() > 0.99 {
                        V3::new(0.0, 0.0, 1.0)
                    } else {
                        V3::new(1.0, 0.0, 0.0)
                    };
                    nn.cross(a.cross(*nn)).normalize()
                })
                .collect();
        };
        let mut acc = vec![V3::ZERO; n];
        for t in &self.indices {
            let [a, b, c] = t.map(|i| i as usize);
            let e1 = self.positions[b] - self.positions[a];
            let e2 = self.positions[c] - self.positions[a];
            let (du1, dv1) = (uv[b][0] - uv[a][0], uv[b][1] - uv[a][1]);
            let (du2, dv2) = (uv[c][0] - uv[a][0], uv[c][1] - uv[a][1]);
            let det = du1 * dv2 - du2 * dv1;
            if det.abs() < 1.0e-20 {
                continue;
            }
            let tan = (e1 * dv2 - e2 * dv1) / det;
            acc[a] += tan;
            acc[b] += tan;
            acc[c] += tan;
        }
        acc.into_iter()
            .zip(&self.normals)
            .map(|(t, nn)| {
                let t = t - *nn * t.dot(*nn);
                if t.length() > 1.0e-12 {
                    t.normalize()
                } else {
                    super::bsdf::Frame::from_normal(*nn).t
                }
            })
            .collect()
    }
}

/// The camera projection.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Projection {
    /// Perspective with a vertical field of view (radians).
    Perspective {
        /// Vertical field of view.
        fov_y: f32,
    },
    /// Orthographic showing `height` cm vertically.
    Orthographic {
        /// View height.
        height: f32,
    },
}

/// The camera.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    /// Eye position.
    pub eye: V3,
    /// Viewing direction (unit).
    pub forward: V3,
    /// Up (unit, perpendicular to forward).
    pub up: V3,
    /// Projection.
    pub projection: Projection,
    /// Lens radius (0: pinhole).
    pub lens_radius: f32,
    /// Distance of the plane in focus.
    pub focal_distance: f32,
}

impl Camera {
    /// A camera from eye, target and up.
    #[must_use]
    pub fn look_at(eye: V3, target: V3, up: V3, projection: Projection) -> Self {
        let forward = (target - eye).normalize();
        let right = forward.cross(up).normalize();
        let up = right.cross(forward);
        Self {
            eye,
            forward,
            up,
            projection,
            lens_radius: 0.0,
            focal_distance: (target - eye).length(),
        }
    }

    /// The ray through image position (x, y) in pixels (y down) of a `w` × `h` image; `lens`
    /// is a point in the unit square for depth of field.
    #[must_use]
    pub fn ray(&self, x: f32, y: f32, w: f32, h: f32, lens: (f32, f32)) -> Ray {
        let right = self.forward.cross(self.up);
        let sx = (2.0 * x / w - 1.0) * (w / h);
        let sy = 1.0 - 2.0 * y / h;
        match self.projection {
            Projection::Perspective { fov_y } => {
                let t = (fov_y * 0.5).tan();
                let dir = (self.forward + right * (sx * t) + self.up * (sy * t)).normalize();
                if self.lens_radius > 0.0 {
                    let focus = self.eye + dir * (self.focal_distance / dir.dot(self.forward));
                    let r = self.lens_radius * lens.0.sqrt();
                    let phi = 2.0 * PI * lens.1;
                    let origin = self.eye + right * (r * phi.cos()) + self.up * (r * phi.sin());
                    Ray {
                        origin,
                        dir: (focus - origin).normalize(),
                    }
                } else {
                    Ray {
                        origin: self.eye,
                        dir,
                    }
                }
            }
            Projection::Orthographic { height } => {
                let half = height * 0.5;
                Ray {
                    origin: self.eye + right * (sx * half) + self.up * (sy * half),
                    dir: self.forward,
                }
            }
        }
    }
}

/// The image-based environment.
#[derive(Clone, Debug)]
pub struct Environment {
    /// The radiance map.
    pub map: Arc<LatLong>,
    /// Its importance sampler.
    pub sampler: Arc<EnvSampler>,
    /// World → map frame (3 × 3 row-major).
    pub to_map: [f32; 9],
    /// Gain.
    pub gain: f32,
}

fn mat3_mul(m: &[f32; 9], v: V3) -> V3 {
    V3::new(
        m[0] * v.x + m[1] * v.y + m[2] * v.z,
        m[3] * v.x + m[4] * v.y + m[5] * v.z,
        m[6] * v.x + m[7] * v.y + m[8] * v.z,
    )
}

fn mat3_tmul(m: &[f32; 9], v: V3) -> V3 {
    V3::new(
        m[0] * v.x + m[3] * v.y + m[6] * v.z,
        m[1] * v.x + m[4] * v.y + m[7] * v.z,
        m[2] * v.x + m[5] * v.y + m[8] * v.z,
    )
}

impl Environment {
    /// An environment of `map` with the world → map rotation `to_map` and `gain`.
    #[must_use]
    pub fn new(map: Arc<LatLong>, to_map: [f32; 9], gain: f32) -> Self {
        let sampler = Arc::new(EnvSampler::new(&map));
        Self {
            map,
            sampler,
            to_map,
            gain,
        }
    }

    /// The world → map rotation of a scene whose up axis is +Z (as scene files are written),
    /// with the environment turned by `center_angle` radians.
    ///
    /// The renderer's frame has y up and is reached by exchanging y and z (a reflection: the
    /// map's azimuth runs clockwise seen from above). The map then turns about its up axis by
    /// `π/2 − center_angle`.
    #[must_use]
    pub fn rotation(center_angle: f32) -> [f32; 9] {
        let (s, c) = (std::f32::consts::FRAC_PI_2 - center_angle).sin_cos();
        // Turn about map y; the y ↔ z exchange is folded into the columns.
        [c, -s, 0.0, 0.0, 0.0, 1.0, s, c, 0.0]
    }

    /// The map's value in world direction `d`, without the gain (the ground's de-lighting
    /// reads the map itself).
    #[must_use]
    pub fn map_value(&self, d: V3) -> V3 {
        self.map.lookup(mat3_mul(&self.to_map, d))
    }

    /// The radiance arriving from world direction `d`.
    #[must_use]
    pub fn radiance(&self, d: V3) -> V3 {
        self.map.lookup(mat3_mul(&self.to_map, d)) * self.gain
    }

    /// Samples a world direction: (direction, radiance, density).
    #[must_use]
    pub fn sample(&self, a: f32, b: f32) -> (V3, V3, f32) {
        let (u, v, pdf) = self.sampler.sample(a, b);
        let local = LatLong::direction(u, v);
        let d = mat3_tmul(&self.to_map, local);
        (d, self.map.lookup_uv(u, v) * self.gain, pdf)
    }

    /// The sampling density of world direction `d`.
    #[must_use]
    pub fn pdf(&self, d: V3) -> f32 {
        let (u, v) = LatLong::coords(mat3_mul(&self.to_map, d));
        self.sampler.pdf(u, v)
    }

    /// The sky colour of the map (its upper hemisphere: [`LatLong::sky_color`]), which the
    /// rotation turns to the scene's up.
    #[must_use]
    pub fn sky_color(&self) -> V3 {
        self.map.sky_color()
    }
}

/// What a camera ray shows where it meets nothing.
#[derive(Clone, Debug)]
pub enum Background {
    /// A solid display colour (reverse tone mapped to radiance).
    Color(V3),
    /// The environment itself.
    Environment,
}

/// A light source (radiometric, in the renderer's radiance units).
#[derive(Clone, Debug, PartialEq)]
pub enum Light {
    /// Finite length or area source.
    Extended(super::emitter::Emitter),
    /// A point emitting `intensity` per steradian in every direction.
    Point {
        /// Position.
        position: V3,
        /// Radiant intensity.
        intensity: V3,
    },
    /// A point with a cosine-weighted hemispherical distribution.
    Diffuse {
        /// Position.
        position: V3,
        /// Emitting normal.
        direction: V3,
        /// On-axis intensity.
        intensity: V3,
    },
    /// A spot: a point limited to a cone with a soft edge.
    Spot {
        /// Position.
        position: V3,
        /// Axis (unit).
        direction: V3,
        /// Radiant intensity on the axis.
        intensity: V3,
        /// Cosine of the full-intensity half angle.
        cos_inner: f32,
        /// Cosine of the cut-off half angle.
        cos_outer: f32,
    },
    /// A distant light from direction `-direction`.
    Directional {
        /// Direction the light travels (unit).
        direction: V3,
        /// Irradiance on a surface facing it.
        irradiance: V3,
    },
}

pub(super) fn spot_weight(c: f32, cos_inner: f32, cos_outer: f32) -> f32 {
    if c >= cos_inner {
        1.
    } else if c <= cos_outer {
        0.
    } else {
        let t = (c - cos_outer) / (cos_inner - cos_outer);
        t * t * (3. - 2. * t)
    }
}
impl Light {
    pub(super) fn direct_sample(&self, p: V3, rng: &mut super::rng::Rng) -> Option<(V3, f32, V3)> {
        if let Self::Extended(lamp) = self
            && lamp.shape != super::emitter::Shape::Point
        {
            lamp.sample(p, rng.next_2d())
        } else {
            self.sample(p)
        }
    }

    /// Samples the light from `p`: (direction to the light, distance, incoming radiance ×
    /// geometry / density). For a finite light this returns one representative sample.
    #[must_use]
    pub fn sample(&self, p: V3) -> Option<(V3, f32, V3)> {
        match *self {
            Self::Extended(ref lamp) => lamp.sample(p, (0.5, 0.5)),
            Self::Point {
                position,
                intensity,
            } => {
                let d = position - p;
                let dist2 = d.dot(d);
                if dist2 <= 0.0 {
                    return None;
                }
                let dist = dist2.sqrt();
                Some((d / dist, dist, intensity / dist2))
            }
            Self::Diffuse {
                position,
                direction,
                intensity,
            } => {
                let (wi, distance, energy) = Self::Point {
                    position,
                    intensity,
                }
                .sample(p)?;
                let cosine = (-wi).dot(direction);
                (cosine > 0.).then_some((wi, distance, energy * cosine))
            }
            Self::Spot {
                position,
                direction,
                intensity,
                cos_inner,
                cos_outer,
            } => {
                let d = position - p;
                let dist2 = d.dot(d);
                if dist2 <= 0.0 {
                    return None;
                }
                let dist = dist2.sqrt();
                let wi = d / dist;
                let c = (-wi).dot(direction);
                let falloff = spot_weight(c, cos_inner, cos_outer);
                (falloff > 0.0).then(|| (wi, dist, intensity * (falloff / dist2)))
            }
            Self::Directional {
                direction,
                irradiance,
            } => Some((-direction, f32::INFINITY, irradiance)),
        }
    }
}

/// A triangle's reference back to its mesh.
#[derive(Clone, Copy, Debug)]
pub struct TriRef {
    /// Mesh index.
    pub mesh: u32,
    /// Triangle index in the mesh.
    pub tri: u32,
}

/// The scene.
#[derive(Clone, Debug)]
pub struct Scene {
    /// Meshes.
    pub meshes: Vec<Mesh>,
    /// Materials.
    pub materials: Vec<Material>,
    /// Camera.
    pub camera: Camera,
    /// Environment lighting.
    pub environment: Environment,
    /// Background.
    pub background: Background,
    /// Lights.
    pub lights: Vec<Light>,
    /// Tone mapper.
    pub tone: ToneMap,
    /// Acceleration structure over every triangle.
    pub bvh: Bvh,
    /// Triangle → mesh map in BVH input order.
    pub tri_refs: Vec<TriRef>,
}

impl Scene {
    /// Builds the scene and its acceleration structure.
    #[must_use]
    pub fn new(
        mut meshes: Vec<Mesh>,
        materials: Vec<Material>,
        camera: Camera,
        environment: Environment,
        background: Background,
        lights: Vec<Light>,
        tone: ToneMap,
    ) -> Self {
        let mut tris = Vec::new();
        let mut refs = Vec::new();
        for (mi, m) in meshes.iter_mut().enumerate() {
            m.finish();
            for (ti, t) in m.indices.iter().enumerate() {
                let [a, b, c] = t.map(|i| m.positions[i as usize]);
                tris.push(Tri { a, b, c });
                refs.push(TriRef {
                    mesh: u32::try_from(mi).unwrap_or(u32::MAX),
                    tri: u32::try_from(ti).unwrap_or(u32::MAX),
                });
            }
        }
        Self {
            meshes,
            materials,
            camera,
            environment,
            background,
            lights,
            tone,
            bvh: Bvh::new(tris),
            tri_refs: refs,
        }
    }
}

/// The bounds of the model (every mesh but the ground): (min, max), or `None` when empty.
#[must_use]
pub fn model_bounds(meshes: &[Mesh]) -> Option<(V3, V3)> {
    let mut lo = V3::splat(f32::INFINITY);
    let mut hi = V3::splat(f32::NEG_INFINITY);
    let mut any = false;
    for m in meshes.iter().filter(|m| !m.is_ground) {
        for t in &m.indices {
            for &i in t {
                let p = m.positions[i as usize];
                lo = lo.min(p);
                hi = hi.max(p);
                any = true;
            }
        }
    }
    any.then_some((lo, hi))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_centre_ray_looks_at_target() {
        let c = Camera::look_at(
            V3::new(10.0, 0.0, 0.0),
            V3::ZERO,
            V3::new(0.0, 0.0, 1.0),
            Projection::Perspective { fov_y: 0.5 },
        );
        let r = c.ray(50.0, 25.0, 100.0, 50.0, (0.0, 0.0));
        assert!((r.dir - V3::new(-1.0, 0.0, 0.0)).length() < 1.0e-6);
        // The top edge is half the field of view up.
        let top = c.ray(50.0, 0.0, 100.0, 50.0, (0.0, 0.0));
        assert!((top.dir.z.atan2(-top.dir.x) - 0.25).abs() < 1.0e-5);
    }

    #[test]
    fn environment_rotation_sends_up_to_map_up() {
        let m = Environment::rotation(0.7);
        let up = mat3_mul(&m, V3::new(0.0, 0.0, 1.0));
        assert!((up - V3::new(0.0, 1.0, 0.0)).length() < 1.0e-6);
        let back = mat3_tmul(&m, up);
        assert!((back - V3::new(0.0, 0.0, 1.0)).length() < 1.0e-6);
        // A reflection: the determinant is −1.
        let det = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6])
            + m[2] * (m[3] * m[7] - m[4] * m[6]);
        assert!((det + 1.0).abs() < 1.0e-6);
        // At a centre angle of π/2 world +x looks along map +x.
        let x = mat3_mul(
            &Environment::rotation(std::f32::consts::FRAC_PI_2),
            V3::new(1.0, 0.0, 0.0),
        );
        assert!((x - V3::new(1.0, 0.0, 0.0)).length() < 1.0e-6);
    }

    #[test]
    fn smooth_normals_follow_shared_vertices() {
        let mut m = Mesh {
            positions: vec![
                V3::ZERO,
                V3::new(1.0, 0.0, 0.0),
                V3::new(0.0, 1.0, 0.0),
                V3::new(0.0, 0.0, 1.0),
            ],
            indices: vec![[0, 1, 2], [0, 3, 1]],
            ..Mesh::default()
        };
        m.finish();
        // Vertex 2 only touches the first (normal +z) triangle.
        assert!((m.normals[2] - V3::new(0.0, 0.0, 1.0)).length() < 1.0e-6);
        // Vertex 0 averages +z and +y.
        let want = V3::new(0.0, 1.0, 1.0).normalize();
        assert!((m.normals[0] - want).length() < 1.0e-6);
    }
}
