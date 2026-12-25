//! The loose octree the mesh layer searches triangles through.
//!
//! The root cell is a cube centred on the box of the mesh nodes, with half
//! size 1.1 times the box's largest extent. Triangles are inserted in index
//! order: each descends from the root towards the child cell holding its
//! centroid and stops at the first cell where, along some axis, it reaches
//! both below the cell centre minus a quarter of the cell width and above the
//! centre plus a quarter (or at depth 12). Every cell's box starts as the cell
//! and grows to take in the vertices of each triangle that passes through it,
//! so a cell's box bounds its whole subtree. A ray visits a cell when the cell
//! box contains the ray origin or the ray enters it ahead of the origin, then
//! tests the cell's own triangles in index order and then the children in
//! child order. All of it is single precision.

// The comparisons are written negated where a NaN must take the other branch.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

/// The depth at which descent stops.
const DEPTH_LIMIT: i16 = 12;

struct Node {
    depth: i16,
    coord: [u16; 3],
    /// Minimum then maximum corner.
    bounds: [[f32; 3]; 2],
    children: [Option<usize>; 8],
    triangles: Vec<usize>,
}

/// A loose octree over the triangles of a mesh.
pub(crate) struct Octree {
    root_min: [f32; 3],
    root_max: [f32; 3],
    width: f32,
    nodes: Vec<Node>,
}

fn grow(bounds: &mut [[f32; 3]; 2], p: [f32; 3]) {
    for k in 0..3 {
        if p[k] < bounds[0][k] {
            bounds[0][k] = p[k];
        }
        if bounds[1][k] < p[k] {
            bounds[1][k] = p[k];
        }
    }
}

fn contains(bounds: &[[f32; 3]; 2], p: [f32; 3]) -> bool {
    bounds[0][0] <= p[0]
        && p[0] <= bounds[1][0]
        && bounds[0][1] <= p[1]
        && p[1] <= bounds[1][1]
        && bounds[0][2] <= p[2]
        && p[2] <= bounds[1][2]
}

/// `minss`: the first operand when it is less than the second, otherwise
/// the second (so a NaN in either gives the second).
fn min_ss(a: f32, b: f32) -> f32 {
    if a < b { a } else { b }
}

/// `maxss`: the first operand when it is greater than the second, otherwise
/// the second.
fn max_ss(a: f32, b: f32) -> f32 {
    if a > b { a } else { b }
}

/// The slab test: whether the ray enters `bounds` at a parameter greater
/// than zero. A slab is rejected only when one entry parameter is greater
/// than the other exit parameter; a NaN parameter (a ray running along a
/// slab face, `0·∞`) rejects nothing, and the final entry parameter must be
/// greater than zero.
fn ray_enters(bounds: &[[f32; 3]; 2], origin: [f32; 3], inv: [f32; 3], sign: [usize; 3]) -> bool {
    let tx_min = (bounds[sign[0]][0] - origin[0]) * inv[0];
    let ty_max = (bounds[1 - sign[1]][1] - origin[1]) * inv[1];
    if tx_min > ty_max {
        return false;
    }
    let ty_min = (bounds[sign[1]][1] - origin[1]) * inv[1];
    let tx_max = (bounds[1 - sign[0]][0] - origin[0]) * inv[0];
    if ty_min > tx_max {
        return false;
    }
    let t_max = min_ss(ty_max, tx_max);
    let t_min = max_ss(ty_min, tx_min);
    let tz_max = (bounds[1 - sign[2]][2] - origin[2]) * inv[2];
    if t_min > tz_max {
        return false;
    }
    let tz_min = (bounds[sign[2]][2] - origin[2]) * inv[2];
    if tz_min > t_max {
        return false;
    }
    max_ss(tz_min, t_min) > 0.0
}

impl Octree {
    /// Builds the tree over `tris` (node-index triples into `nodes`).
    pub(crate) fn build(nodes: &[[f32; 3]], tris: &[[usize; 3]]) -> Self {
        let mut lo = [f32::MAX; 3];
        let mut hi = [f32::MIN; 3];
        if let Some(first) = nodes.first() {
            lo = *first;
            hi = *first;
            for p in &nodes[1..] {
                for k in 0..3 {
                    if p[k] < lo[k] {
                        lo[k] = p[k];
                    }
                    if hi[k] < p[k] {
                        hi[k] = p[k];
                    }
                }
            }
        }
        let mut extent = hi[0] - lo[0];
        if extent <= 0.0 {
            extent = 0.0;
        }
        let dy = hi[1] - lo[1];
        if !(dy <= extent) {
            extent = dy;
        }
        let dz = hi[2] - lo[2];
        if !(dz <= extent) {
            extent = dz;
        }
        let factor: f32 = 1.1;
        let half = factor * extent;
        let center = [
            (hi[0] + lo[0]) * 0.5,
            (hi[1] + lo[1]) * 0.5,
            (hi[2] + lo[2]) * 0.5,
        ];
        let root_min = [center[0] - half, center[1] - half, center[2] - half];
        let root_max = [half + center[0], half + center[1], half + center[2]];
        let mut tree = Self {
            root_min,
            root_max,
            width: (factor + factor) * extent,
            nodes: vec![Node {
                depth: 0,
                coord: [0; 3],
                bounds: [root_min, root_max],
                children: [None; 8],
                triangles: Vec::new(),
            }],
        };
        for (i, t) in tris.iter().enumerate() {
            tree.insert(i, [nodes[t[0]], nodes[t[1]], nodes[t[2]]]);
        }
        tree
    }

    /// The width of a cell at `depth`.
    fn cell_width(&self, depth: i16) -> f32 {
        self.width * (0.5f32).powi(i32::from(depth))
    }

    fn child(&mut self, parent: usize, index: usize) -> usize {
        if let Some(c) = self.nodes[parent].children[index] {
            return c;
        }
        let p = &self.nodes[parent];
        let depth = p.depth + 1;
        let coord = [
            p.coord[0] * 2 + (index & 1) as u16,
            p.coord[1] * 2 + ((index >> 1) & 1) as u16,
            p.coord[2] * 2 + ((index >> 2) & 1) as u16,
        ];
        let w = self.cell_width(depth);
        let min = [
            f32::from(coord[0]) * w + self.root_min[0],
            f32::from(coord[1]) * w + self.root_min[1],
            f32::from(coord[2]) * w + self.root_min[2],
        ];
        let max = [min[0] + w, min[1] + w, min[2] + w];
        self.nodes.push(Node {
            depth,
            coord,
            bounds: [min, max],
            children: [None; 8],
            triangles: Vec::new(),
        });
        let c = self.nodes.len() - 1;
        self.nodes[parent].children[index] = Some(c);
        c
    }

    /// Inserts triangle `t` with vertices `v`. A triangle whose centroid is
    /// not finite is left out. A centroid outside the root cell can only
    /// arise when every mesh node coincides (the root is then a single
    /// point); such a triangle is degenerate, no ray can hit it, and it is
    /// left out as well.
    fn insert(&mut self, t: usize, v: [[f32; 3]; 3]) {
        let centroid = [
            (v[0][0] + v[1][0] + v[2][0]) * 0.333_333_34,
            (v[0][1] + v[1][1] + v[2][1]) * 0.333_333_34,
            (v[0][2] + v[1][2] + v[2][2]) * 0.333_333_34,
        ];
        if !centroid.iter().all(|c| c.is_finite()) {
            return;
        }
        if !contains(&[self.root_min, self.root_max], centroid) {
            return;
        }
        let mut width = self.width;
        let mut half = width * 0.5;
        let mut center = [
            half + self.root_min[0],
            half + self.root_min[1],
            half + self.root_min[2],
        ];
        let mut node = 0;
        for p in v {
            grow(&mut self.nodes[node].bounds, p);
        }
        while self.nodes[node].depth != DEPTH_LIMIT {
            for k in 0..3 {
                let below = center[k] - width * 0.25;
                let above = center[k] + width * 0.25;
                let low = v.iter().any(|p| p[k] < below);
                let high = v.iter().any(|p| above < p[k]);
                if low && high {
                    self.nodes[node].triangles.push(t);
                    return;
                }
            }
            let mut index = 0;
            if 0.0 < centroid[2] - center[2] {
                index |= 4;
            }
            if 0.0 < centroid[1] - center[1] {
                index |= 2;
            }
            if 0.0 < centroid[0] - center[0] {
                index |= 1;
            }
            node = self.child(node, index);
            let quarter = half * 0.5;
            let coord = self.nodes[node].coord;
            for k in 0..3 {
                center[k] = f32::from(coord[k]) * half + quarter + self.root_min[k];
            }
            for p in v {
                grow(&mut self.nodes[node].bounds, p);
            }
            width = half;
            half = quarter;
        }
        self.nodes[node].triangles.push(t);
    }

    /// Calls `f` with every triangle of every cell the ray from `origin`
    /// along `direction` visits, in visiting order.
    pub(crate) fn visit_ray(
        &self,
        origin: [f32; 3],
        direction: [f32; 3],
        f: &mut impl FnMut(usize),
    ) {
        let inv = [1.0 / direction[0], 1.0 / direction[1], 1.0 / direction[2]];
        let sign = inv.map(|i| usize::from(i < 0.0));
        self.visit(0, origin, inv, sign, f);
    }

    fn visit(
        &self,
        node: usize,
        origin: [f32; 3],
        inv: [f32; 3],
        sign: [usize; 3],
        f: &mut impl FnMut(usize),
    ) {
        let n = &self.nodes[node];
        if !contains(&n.bounds, origin) && !ray_enters(&n.bounds, origin, inv, sign) {
            return;
        }
        for &t in &n.triangles {
            f(t);
        }
        for c in n.children.iter().flatten() {
            self.visit(*c, origin, inv, sign, f);
        }
    }
}
