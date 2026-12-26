//! Bounding volume hierarchy over the scene's triangles: a binned surface-area build and a
//! stack traversal for nearest hits and occlusion tests.
//!
//! Positions are single precision, as the renderer's ray tracing is. The hierarchy is an
//! acceleration structure only: it never changes which triangle a ray hits first, so any
//! correct build gives the same image.

use super::vec::{Ray, V3};

/// Triangles per leaf at most.
const LEAF_SIZE: usize = 4;
/// Bins of the surface-area build.
const BINS: usize = 16;

/// An axis-aligned box.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb {
    /// Minimum corner.
    pub min: V3,
    /// Maximum corner.
    pub max: V3,
}

impl Aabb {
    /// The empty box.
    pub const EMPTY: Self = Self {
        min: V3::splat(f32::INFINITY),
        max: V3::splat(f32::NEG_INFINITY),
    };

    /// Grows the box to hold `p`.
    pub fn grow(&mut self, p: V3) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }

    /// The union of two boxes.
    #[must_use]
    pub fn union(self, o: Self) -> Self {
        Self {
            min: self.min.min(o.min),
            max: self.max.max(o.max),
        }
    }

    /// Half the surface area (enough for cost ratios).
    #[must_use]
    pub fn half_area(&self) -> f32 {
        let d = self.max - self.min;
        if d.x < 0.0 {
            return 0.0;
        }
        d.x * d.y + d.y * d.z + d.z * d.x
    }

    /// The centre.
    #[must_use]
    pub fn centre(&self) -> V3 {
        (self.min + self.max) * 0.5
    }

    /// Slab test: the entry distance when the ray meets the box within `(t_min, t_max)`.
    #[must_use]
    pub fn hit(&self, origin: V3, inv: V3, t_min: f32, t_max: f32) -> Option<f32> {
        let t0 = (self.min - origin) * inv;
        let t1 = (self.max - origin) * inv;
        let lo = t0.min(t1);
        let hi = t0.max(t1);
        let enter = lo.x.max(lo.y).max(lo.z).max(t_min);
        let exit = hi.x.min(hi.y).min(hi.z).min(t_max);
        (enter <= exit).then_some(enter)
    }
}

/// One triangle: its corners.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tri {
    /// Corner 0.
    pub a: V3,
    /// Corner 1.
    pub b: V3,
    /// Corner 2.
    pub c: V3,
}

/// A hit: distance, the triangle and its barycentric coordinates of corners 1 and 2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    /// Distance along the ray.
    pub t: f32,
    /// Triangle index.
    pub tri: u32,
    /// Weight of corner 1.
    pub u: f32,
    /// Weight of corner 2.
    pub v: f32,
}

/// Ray against triangle (Möller–Trumbore, both sides).
#[must_use]
pub fn intersect(tri: &Tri, ray: &Ray, t_min: f32, t_max: f32) -> Option<(f32, f32, f32)> {
    let e1 = tri.b - tri.a;
    let e2 = tri.c - tri.a;
    let p = ray.dir.cross(e2);
    let det = e1.dot(p);
    if det == 0.0 || !det.is_finite() {
        return None;
    }
    let inv = 1.0 / det;
    let s = ray.origin - tri.a;
    let u = s.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = ray.dir.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = e2.dot(q) * inv;
    (t > t_min && t < t_max).then_some((t, u, v))
}

#[derive(Clone, Copy, Debug)]
struct Node {
    bounds: Aabb,
    /// Leaf: first triangle slot; inner: index of the second child (the first follows).
    start: u32,
    /// Leaf: triangle count; inner: 0.
    count: u32,
    /// Inner: split axis.
    axis: u8,
}

/// The hierarchy.
#[derive(Clone, Debug)]
pub struct Bvh {
    nodes: Vec<Node>,
    /// Triangle indices in leaf order.
    order: Vec<u32>,
    tris: Vec<Tri>,
}

struct Build<'a> {
    tris: &'a [Tri],
    bounds: Vec<Aabb>,
    centres: Vec<V3>,
    order: Vec<u32>,
    nodes: Vec<Node>,
}

impl Build<'_> {
    fn node(&mut self, start: usize, end: usize) -> usize {
        let mut bounds = Aabb::EMPTY;
        let mut cb = Aabb::EMPTY;
        for &i in &self.order[start..end] {
            bounds = bounds.union(self.bounds[i as usize]);
            cb.grow(self.centres[i as usize]);
        }
        let here = self.nodes.len();
        self.nodes.push(Node {
            bounds,
            start: u32::try_from(start).unwrap_or(u32::MAX),
            count: u32::try_from(end - start).unwrap_or(u32::MAX),
            axis: 0,
        });
        let n = end - start;
        if n <= LEAF_SIZE {
            return here;
        }
        // Binned surface-area split over the widest centroid axis, then the others.
        let mut best: Option<(f32, usize, f32)> = None;
        let extent = cb.max - cb.min;
        for axis in 0..3 {
            let lo = cb.min.axis(axis);
            let ext = extent.axis(axis);
            if ext <= 0.0 {
                continue;
            }
            let mut bins = [(Aabb::EMPTY, 0usize); BINS];
            #[allow(clippy::cast_precision_loss)]
            let scale = BINS as f32 / ext;
            for &i in &self.order[start..end] {
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let b =
                    (((self.centres[i as usize].axis(axis) - lo) * scale) as usize).min(BINS - 1);
                bins[b].0 = bins[b].0.union(self.bounds[i as usize]);
                bins[b].1 += 1;
            }
            let mut right = [(0.0f32, 0usize); BINS];
            let mut acc = Aabb::EMPTY;
            let mut cnt = 0;
            for k in (1..BINS).rev() {
                acc = acc.union(bins[k].0);
                cnt += bins[k].1;
                right[k] = (acc.half_area(), cnt);
            }
            let mut acc = Aabb::EMPTY;
            let mut cnt = 0;
            for k in 0..BINS - 1 {
                acc = acc.union(bins[k].0);
                cnt += bins[k].1;
                let (ra, rc) = right[k + 1];
                if cnt == 0 || rc == 0 {
                    continue;
                }
                #[allow(clippy::cast_precision_loss)]
                let cost = acc.half_area() * cnt as f32 + ra * rc as f32;
                #[allow(clippy::cast_precision_loss)]
                let at = lo + (k + 1) as f32 / scale;
                if best.is_none_or(|b| cost < b.0) {
                    best = Some((cost, axis, at));
                }
            }
        }
        #[allow(clippy::cast_precision_loss)]
        let leaf_cost = bounds.half_area() * n as f32;
        let mid = match best {
            Some((cost, axis, at)) if cost < leaf_cost || n > 4 * LEAF_SIZE => {
                let centres = &self.centres;
                let slice = &mut self.order[start..end];
                let mut l = 0;
                for r in 0..slice.len() {
                    if centres[slice[r] as usize].axis(axis) < at {
                        slice.swap(l, r);
                        l += 1;
                    }
                }
                self.nodes[here].axis = u8::try_from(axis).unwrap_or(0);
                if l == 0 || l == n {
                    start + n / 2
                } else {
                    start + l
                }
            }
            _ if n <= 4 * LEAF_SIZE => return here,
            _ => {
                // Coincident centres: split in the middle of the list.
                start + n / 2
            }
        };
        self.nodes[here].count = 0;
        self.node(start, mid);
        let second = self.node(mid, end);
        self.nodes[here].start = u32::try_from(second).unwrap_or(u32::MAX);
        here
    }
}

impl Bvh {
    /// Builds the hierarchy over `tris`.
    #[must_use]
    pub fn new(tris: Vec<Tri>) -> Self {
        let bounds: Vec<Aabb> = tris
            .iter()
            .map(|t| {
                let mut b = Aabb::EMPTY;
                b.grow(t.a);
                b.grow(t.b);
                b.grow(t.c);
                b
            })
            .collect();
        let centres = bounds.iter().map(Aabb::centre).collect();
        let order = (0..u32::try_from(tris.len()).unwrap_or(u32::MAX)).collect();
        let mut b = Build {
            tris: &tris,
            bounds,
            centres,
            order,
            nodes: Vec::new(),
        };
        if !b.tris.is_empty() {
            b.node(0, b.tris.len());
        }
        let (nodes, order) = (b.nodes, b.order);
        Self { nodes, order, tris }
    }

    /// The triangles in input order.
    #[must_use]
    pub fn tris(&self) -> &[Tri] {
        &self.tris
    }

    /// The bounds of everything.
    #[must_use]
    pub fn bounds(&self) -> Aabb {
        self.nodes.first().map_or(Aabb::EMPTY, |n| n.bounds)
    }

    fn walk(&self, ray: &Ray, t_min: f32, mut t_max: f32, any: bool) -> Option<Hit> {
        if self.nodes.is_empty() {
            return None;
        }
        let inv = V3::new(1.0 / ray.dir.x, 1.0 / ray.dir.y, 1.0 / ray.dir.z);
        let mut best: Option<Hit> = None;
        let mut stack = [0u32; 64];
        let mut sp = 1;
        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp] as usize];
            if node.bounds.hit(ray.origin, inv, t_min, t_max).is_none() {
                continue;
            }
            if node.count > 0 {
                let s = node.start as usize;
                for &i in &self.order[s..s + node.count as usize] {
                    if let Some((t, u, v)) = intersect(&self.tris[i as usize], ray, t_min, t_max) {
                        // Equal distances keep the lower triangle index, so the result does
                        // not depend on the build.
                        if best.is_none_or(|b| t < b.t || (t == b.t && i < b.tri)) {
                            best = Some(Hit { t, tri: i, u, v });
                            t_max = t;
                            if any {
                                return best;
                            }
                        }
                    }
                }
            } else {
                let first = stack[sp] + 1;
                let second = node.start;
                // Visit the near child first.
                let (near, far) = if ray.dir.axis(usize::from(node.axis)) < 0.0 {
                    (second, first)
                } else {
                    (first, second)
                };
                if sp + 2 <= stack.len() {
                    stack[sp] = far;
                    stack[sp + 1] = near;
                    sp += 2;
                }
            }
        }
        best
    }

    /// The nearest hit in `(t_min, t_max)`.
    #[must_use]
    pub fn nearest(&self, ray: &Ray, t_min: f32, t_max: f32) -> Option<Hit> {
        self.walk(ray, t_min, t_max, false)
    }

    /// Whether anything lies in `(t_min, t_max)`.
    #[must_use]
    pub fn occluded(&self, ray: &Ray, t_min: f32, t_max: f32) -> bool {
        self.walk(ray, t_min, t_max, true).is_some()
    }
}
