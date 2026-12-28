//! The path tracer: one camera path per call, with light and environment sampling combined
//! with BSDF sampling by the power heuristic, media inside transparent and translucent
//! bodies, stochastic cut-outs, and the background/environment split (camera rays that leave
//! the scene see the background; scattered rays see the environment).

use super::bsdf::Bsdf;
use super::bvh::Hit;
use super::material::ShadingPoint;
use super::rng::Rng;
use super::scene::{Background, Light, Scene};
use super::subsurface::Medium;
use super::vec::{Ray, V3};

/// Bounces at most.
pub const MAX_DEPTH: usize = 32;
/// Bounces before Russian roulette may end a path.
pub const RR_DEPTH: usize = 4;
/// Steps of a random walk inside a scattering medium at most.
pub const MAX_WALK: usize = 256;
/// Surfaces a ray may pass through (cut-outs) before it gives up.
const MAX_PASS: usize = 64;
/// Ray offset (cm).
const EPS: f32 = 1.0e-4;

/// What one camera sample gives.
#[derive(Clone, Copy, Debug, Default)]
pub struct Sample {
    /// Radiance.
    pub radiance: V3,
    /// Coverage by the model (not the background or ground).
    pub alpha: f32,
    /// Albedo at the first non-singular hit (denoiser feature).
    pub albedo: V3,
    /// Normal there (denoiser feature).
    pub normal: V3,
    /// Distance there (denoiser feature).
    pub depth: f32,
    /// When the camera saw the solid background or a matte object: the numerator and
    /// denominator of the factor (per channel) the background's display colour is shown at,
    /// composited in display space on top of [`radiance`](Self::radiance). A pixel's factor
    /// is the ratio of its sums. The background itself gives the path's throughput over 1; a
    /// matte object its direct light with shadows over the same without, so that only the
    /// model's shadows show on it, at any exposure.
    pub matte: Option<(V3, V3)>,
}

fn power_heuristic(a: f32, b: f32) -> f32 {
    let (a2, b2) = (a * a, b * b);
    if a2 + b2 <= 0.0 { 0.0 } else { a2 / (a2 + b2) }
}

fn offset(p: V3, n: V3, dir: V3) -> V3 {
    let s = p.x.abs().max(p.y.abs()).max(p.z.abs()).max(1.0);
    let e = EPS * s;
    if dir.dot(n) >= 0.0 {
        p + n * e
    } else {
        p - n * e
    }
}

/// The geometry and shading frame at a hit.
pub fn shading_point(scene: &Scene, hit: &Hit, ray: &Ray) -> (ShadingPoint, usize, bool) {
    let r = scene.tri_refs[hit.tri as usize];
    let mesh = &scene.meshes[r.mesh as usize];
    let [ia, ib, ic] = mesh.indices[r.tri as usize].map(|i| i as usize);
    let (u, v) = (hit.u, hit.v);
    let w = 1.0 - u - v;
    let pa = mesh.positions[ia];
    let pb = mesh.positions[ib];
    let pc = mesh.positions[ic];
    let p = ray.at(hit.t);
    let ng_out = (pb - pa).cross(pc - pa).normalize();
    let front = ng_out.dot(ray.dir) < 0.0;
    let interp = |a: V3, b: V3, c: V3| a * w + b * u + c * v;
    let mut ns = interp(mesh.normals[ia], mesh.normals[ib], mesh.normals[ic]).normalize();
    if ns.length() < 0.5 {
        ns = ng_out;
    }
    // Facing the ray's origin.
    let ng = if front { ng_out } else { -ng_out };
    if ns.dot(ng) < 0.0 {
        ns = -ns;
    }
    let tangent = interp(mesh.tangents[ia], mesh.tangents[ib], mesh.tangents[ic]);
    let bitangent = interp(
        mesh.bitangents[ia],
        mesh.bitangents[ib],
        mesh.bitangents[ic],
    );
    let uvs = mesh
        .uv_sets
        .iter()
        .map(|set| {
            let (a, b, c) = (set[ia], set[ib], set[ic]);
            [
                a[0] * w + b[0] * u + c[0] * v,
                a[1] * w + b[1] * u + c[1] * v,
            ]
        })
        .collect();
    let p_object = if mesh.object_positions.len() == mesh.positions.len() {
        interp(
            mesh.object_positions[ia],
            mesh.object_positions[ib],
            mesh.object_positions[ic],
        )
    } else {
        p
    };
    (
        ShadingPoint {
            p,
            ng,
            ns,
            front_facing: front,
            tangent,
            bitangent,
            uvs,
            ray_dir: ray.dir,
            ray_origin: ray.origin,
            p_object,
        },
        mesh.material,
        mesh.is_ground,
    )
}

/// The nearest surface along `ray` that its material does not cull, with the colour lost
/// passing culled surfaces (always one: culling is all or nothing). A matte ground is seen only
/// by camera rays (`primary`); other rays pass it.
fn trace(
    scene: &Scene,
    ray: &Ray,
    primary: bool,
    rng: &mut Rng,
) -> Option<(Hit, ShadingPoint, usize, bool)> {
    let mut origin = ray.origin;
    for _ in 0..MAX_PASS {
        let r = Ray {
            origin,
            dir: ray.dir,
        };
        let hit = scene.bvh.nearest(&r, 0.0, f32::INFINITY)?;
        let (sp, mat, ground) = shading_point(scene, &hit, &r);
        let m = &scene.materials[mat];
        let passed = !primary && m.is_matte();
        if !passed && !m.cull(&sp, rng.next_f32()) {
            return Some((hit, sp, mat, ground));
        }
        origin = offset(sp.p, sp.ng, ray.dir);
    }
    None
}

/// The transmittance towards a light `dist` away (infinite for distant ones): blocked by any
/// surface except culled ones and those that let light straight through.
fn visibility(scene: &Scene, p: V3, dir: V3, dist: f32, rng: &mut Rng) -> V3 {
    let mut origin = p;
    let mut left = dist;
    let mut tr = V3::ONE;
    for _ in 0..MAX_PASS {
        let r = Ray { origin, dir };
        let Some(hit) = scene.bvh.nearest(&r, 0.0, left) else {
            return tr;
        };
        let (sp, mat, _) = shading_point(scene, &hit, &r);
        let m = &scene.materials[mat];
        if !m.cull(&sp, rng.next_f32()) {
            if !m.transparent_hint() {
                return V3::ZERO;
            }
            let through = m.shade(&sp, &|_| V3::ZERO).bsdf.straight_through();
            tr *= through;
            if tr.max_component() <= 0.0 {
                return V3::ZERO;
            }
        }
        left -= hit.t;
        origin = offset(sp.p, sp.ng, dir);
    }
    V3::ZERO
}

fn background(scene: &Scene, dir: V3) -> V3 {
    match &scene.background {
        Background::Color(c) => scene.tone.reverse(*c),
        Background::Environment => scene.environment.radiance(dir),
    }
}

fn lum(c: V3) -> f32 {
    0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z
}

/// Direct light at a surface point: environment and lights, each by light sampling with MIS
/// against the BSDF.
fn direct(scene: &Scene, bsdf: &Bsdf, sp: &ShadingPoint, wo: V3, rng: &mut Rng) -> V3 {
    direct_with(scene, bsdf, sp, wo, rng, true)
}

/// [`direct`], optionally without the shadow tests (the matte objects' unoccluded estimate:
/// with the same random numbers it differs only where something casts a shadow).
fn direct_with(
    scene: &Scene,
    bsdf: &Bsdf,
    sp: &ShadingPoint,
    wo: V3,
    rng: &mut Rng,
    shadows: bool,
) -> V3 {
    let mut out = V3::ZERO;
    // Environment.
    let (a, b) = rng.next_2d();
    let (wi, le, pdf) = scene.environment.sample(a, b);
    if pdf > 0.0 && le.max_component() > 0.0 {
        let (f, bpdf) = bsdf.eval(wo, wi, sp.ng);
        if f.max_component() > 0.0 {
            let o = offset(sp.p, sp.ng, wi);
            let vis = if shadows {
                visibility(scene, o, wi, f32::INFINITY, rng)
            } else {
                V3::ONE
            };
            if vis.max_component() > 0.0 {
                out += f * le * vis * (power_heuristic(pdf, bpdf) / pdf);
            }
        }
    }
    // Explicit lights have one direct sample each.
    for light in &scene.lights {
        if let Some((wi, dist, li)) = light.direct_sample(sp.p, rng) {
            let (f, _) = bsdf.eval(wo, wi, sp.ng);
            if f.max_component() <= 0.0 {
                continue;
            }
            let o = offset(sp.p, sp.ng, wi);
            let vis = if shadows {
                visibility(scene, o, wi, dist * (1.0 - 1.0e-4), rng)
            } else {
                V3::ONE
            };
            out += f * li * vis;
        }
    }
    out
}

/// Traces one camera path.
#[must_use]
pub fn radiance(scene: &Scene, camera_ray: Ray, rng: &mut Rng, clamp: f32) -> Sample {
    let mut ray = camera_ray;
    let mut throughput = V3::ONE;
    let mut out = Sample::default();
    let mut l = V3::ZERO;
    // Whether the path so far went straight from the camera (background visible).
    let mut primary = true;
    let mut last_pdf = 0.0f32;
    let mut last_delta = true;
    let mut medium: Option<Medium> = None;
    let mut feature_set = false;
    let mut depth = 0;
    while depth < MAX_DEPTH {
        let hit = trace(scene, &ray, primary, rng);
        // Media along the segment.
        if let Some(m) = medium {
            let seg = hit.as_ref().map_or(f32::INFINITY, |h| h.0.t);
            match m {
                Medium::Absorbing { sigma_a, .. } => {
                    if seg.is_finite() {
                        throughput *= (sigma_a * -seg).map(f32::exp);
                    }
                }
                Medium::Scattering { sigma_s, sigma_a } => {
                    // Random walk until the boundary.
                    let sigma_t = sigma_s + sigma_a;
                    let mut pos = ray.origin;
                    let mut dir = ray.dir;
                    let mut exited = None;
                    for _ in 0..MAX_WALK {
                        let c = (rng.next_f32() * 3.0) as usize;
                        let st = [sigma_t.x, sigma_t.y, sigma_t.z][c.min(2)];
                        let t = -(1.0 - rng.next_f32()).max(1.0e-12).ln() / st.max(1.0e-12);
                        let r = Ray { origin: pos, dir };
                        let boundary = scene.bvh.nearest(&r, 0.0, f32::INFINITY);
                        let bt = boundary.as_ref().map_or(f32::INFINITY, |h| h.t);
                        if t < bt {
                            let tr = (sigma_t * -t).map(f32::exp);
                            let pdf = (sigma_t * tr).average();
                            throughput *= sigma_s * tr / pdf.max(1.0e-20);
                            pos = r.at(t);
                            // Isotropic phase.
                            let z = 1.0 - 2.0 * rng.next_f32();
                            let phi = 2.0 * std::f32::consts::PI * rng.next_f32();
                            let s = (1.0 - z * z).max(0.0).sqrt();
                            dir = V3::new(s * phi.cos(), s * phi.sin(), z);
                        } else if let Some(h) = boundary {
                            let tr = (sigma_t * -bt).map(f32::exp);
                            let p = tr.average();
                            throughput *= tr / p.max(1.0e-20);
                            exited = Some((h, r));
                            break;
                        } else {
                            break;
                        }
                        if throughput.max_component() <= 1.0e-8 {
                            break;
                        }
                    }
                    let Some((h, r)) = exited else {
                        break;
                    };
                    // Leave diffusely through the surface.
                    let (sp, _, _) = shading_point(scene, &h, &r);
                    let n_out = -sp.ng;
                    let f = super::bsdf::Frame::from_normal(n_out);
                    let (a, b) = rng.next_2d();
                    let rr = a.sqrt();
                    let phi = 2.0 * std::f32::consts::PI * b;
                    let local = V3::new(rr * phi.cos(), rr * phi.sin(), (1.0 - a).max(0.0).sqrt());
                    let wi = f.to_world(local);
                    medium = None;
                    ray = Ray {
                        origin: offset(sp.p, n_out, wi),
                        dir: wi,
                    };
                    last_delta = true;
                    primary = false;
                    depth += 1;
                    continue;
                }
            }
        }
        // Direct lamp sampling already accounts for diffuse paths. Include
        // visible emitting surfaces on primary rays and in specular chains.
        if last_delta
            && let Some((t, energy)) = scene
                .lights
                .iter()
                .filter_map(|light| {
                    let Light::Extended(lamp) = light else {
                        return None;
                    };
                    lamp.hit(ray)
                })
                .filter(|(t, _)| hit.as_ref().is_none_or(|(h, ..)| *t < h.t))
                .min_by(|a, b| a.0.total_cmp(&b.0))
        {
            l += throughput * energy;
            if primary {
                out.alpha = 1.;
                out.depth = t;
            }
            break;
        }
        let Some((_, sp, mat_index, is_ground)) = hit else {
            let le = if primary {
                if matches!(scene.background, Background::Color(_)) {
                    out.matte = Some((throughput, V3::ONE));
                    break;
                }
                background(scene, ray.dir)
            } else {
                let le = scene.environment.radiance(ray.dir);
                if last_delta {
                    le
                } else {
                    le * power_heuristic(last_pdf, scene.environment.pdf(ray.dir))
                }
            };
            l += throughput * le;
            break;
        };
        if depth == 0 && !is_ground {
            out.alpha = 1.0;
        }
        let material = &scene.materials[mat_index];
        let env = &scene.environment;
        let shaded = material.shade(&sp, &|d| env.map_value(d));
        let wo = -ray.dir;
        if shaded.emission.max_component() > 0.0 {
            l += throughput * shaded.emission;
        }
        let bsdf = shaded.bsdf;
        if !feature_set && !bsdf.all_delta() {
            feature_set = true;
            out.albedo = bsdf
                .lobes
                .iter()
                .fold(V3::ZERO, |a, lobe| a + lobe.weight)
                .map(|v| v.clamp(0.0, 1.0));
            out.normal = sp.ns;
            out.depth = (sp.p - camera_ray.origin).length();
        }
        if bsdf.lobes.is_empty() {
            break;
        }
        if primary && material.is_matte() {
            // A matte object seen from the camera ends the path: its factor is its direct
            // light with shadows over the same estimate without them (the same random
            // numbers, so the two differ only where the model shadows it), both plus the
            // environment in the sampled direction, unoccluded.
            let mut shadowed = V3::ZERO;
            let mut open = V3::ZERO;
            if !bsdf.all_delta() {
                open = direct_with(scene, &bsdf, &sp, wo, &mut rng.clone(), false);
                shadowed = direct(scene, &bsdf, &sp, wo, rng);
            }
            if let Some(s) = bsdf.sample(wo, sp.ng, rng.next_f32(), rng.next_f32(), rng.next_f32())
            {
                let w = if s.delta {
                    1.0
                } else {
                    power_heuristic(s.pdf, env.pdf(s.wi))
                };
                let sky = s.weight * env.radiance(s.wi) * w;
                shadowed += sky;
                open += sky;
            }
            out.matte = Some((throughput * shadowed, open));
            break;
        }
        if !bsdf.all_delta() {
            l += throughput * direct(scene, &bsdf, &sp, wo, rng);
        }
        let Some(s) = bsdf.sample(wo, sp.ng, rng.next_f32(), rng.next_f32(), rng.next_f32()) else {
            break;
        };
        throughput *= s.weight;
        if throughput.max_component() <= 0.0 || !throughput.x.is_finite() {
            break;
        }
        // Straight-through singular passes keep the background visible.
        let straight = s.delta && s.transmitted && (s.wi + ray.dir).length() > 1.999;
        primary = primary && straight;
        if s.transmitted {
            let entering = s.wi.dot(sp.ng) < 0.0 && sp.front_facing;
            medium = if entering {
                shaded.medium
            } else if !sp.front_facing {
                None
            } else {
                medium
            };
        }
        last_pdf = s.pdf;
        last_delta = s.delta;
        let n = if s.wi.dot(sp.ng) >= 0.0 {
            sp.ng
        } else {
            -sp.ng
        };
        ray = Ray {
            origin: offset(sp.p, n, s.wi),
            dir: s.wi,
        };
        if depth >= RR_DEPTH {
            let q = lum(throughput).clamp(0.05, 0.95);
            if rng.next_f32() > q {
                break;
            }
            throughput = throughput / q;
        }
        depth += 1;
    }
    // Clamp outliers: a sample brighter than `clamp` × white is scaled down.
    if clamp > 0.0 {
        let m = lum(l);
        if m > clamp {
            l = l * (clamp / m);
        }
    }
    out.radiance = l;
    out
}
