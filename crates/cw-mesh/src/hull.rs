//! The 3-D convex-hull kernel (§9.5 `convexHull`).
//!
//! Port of the public GeometricTools hull kernel `ConvexHull3<float>`
//! (Eberly, Boost license), invoked single-threaded — the native call site
//! passes the public kernel's `lgNumThreads = 0` (registry cw-mesh r1 fix
//! relocation A1) — with the same lexicographic sort + duplicate collapse,
//! dimension detection (Hull0/1/2/3), the planar-hull projection through the
//! 2-D divide-and-conquer hull (`ConvexHull2`) and incremental
//! visible-triangle insertion. Provenance established against the public
//! upstream source (2026-12-22); the native-binary-specific mechanics
//! (asserts, sort stability, map iteration, diagnostics) are recorded in the
//! same registry subsection (A3-A16).
//! Predicates: the public kernel blends float interval arithmetic
//! (`SWInterval`) with an exact rational (`BSNumber`) fallback when the
//! interval is indeterminate (registry A15); this port's 3-D side tests use exact
//! `i128` scaled-integer arithmetic (exact whenever the products fit) with
//! an `f64` fallback when the coordinate exponent spread overflows the exact
//! path — sign divergence only for near-degenerate determinants whose
//! coordinates span more than ~16 decades of exponent. The 2-D hull
//! predicates (tangent walks) evaluate the f32-difference determinants in
//! `f64` (products exact; the collinear tie-breakers likewise), diverging
//! from the native rational fallback in the same near-degenerate regime.
//!
//! Ordering contract (UNCERTAIN-49): the native wrapper adds hull vertices
//! to the result mesh under **explicit sparse ids equal to the GTE input
//! indices** (gaps where non-hull vertices are), and triangles under
//! sequential ids in hull-mesh triangle-map iteration order; the X-layer
//! consumer then emits vertices in ascending sparse-id order (widened to
//! `double`) and triangles in hull-mesh triangle-storage order, remapped
//! through a compact table. The native triangle order is the MSVC
//! `unordered_map` bucket order over rotation-canonicalized triangle keys
//! (implementation-defined, deterministic in the shipped binary; registry
//! A4); this
//! port orders triangles by ascending rotation-canonicalized key — the
//! same key structure, a deterministic stand-in for the bucket order.
//! Winding (counterclockwise viewed from outside) survives the key
//! rotation, so it is preserved, not destroyed.

use std::cmp::Ordering;
use std::collections::{HashMap, HashSet, VecDeque};

/// The hull of a 3-D point set.
///
/// `vertices` are indices into the input point set; `triangles` are index
/// triples carrying the hull winding (counterclockwise viewed from
/// outside).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ConvexHull {
    /// 0 (single point), 1 (segment), 2 (planar polygon) or 3 (polyhedron).
    pub dimension: u8,
    /// Hull vertex input indices.
    ///
    /// Dimension 3: ascending (the consumer re-sorts by sparse id anyway,
    /// so the order is fixed by the output contract). Dimension 0: the
    /// single point. Dimension 1: the lexicographic segment endpoints.
    /// Dimension 2: the planar polygon vertices in counterclockwise order
    /// as seen from the positive side of the plane (the native
    /// `GetVertices` contract; the X-layer wrapper discards degenerate
    /// hulls, so the consumer never sees this case).
    pub vertices: Vec<u32>,
    /// Dimension 3 only: triangle index triples in ascending
    /// rotation-canonicalized key order (see module docs). Empty for
    /// dimensions below 3.
    pub triangles: Vec<[u32; 3]>,
}

/// The 3-D convex hull of `points` (already narrowed to float, as the
/// native consumer does before the call).
///
/// Empty input has no hull; the caller guards it (native asserts non-empty;
/// registry A3). Duplicate points collapse to the lowest input index (stable
/// sort + unique; the native binary's unstable sort leaves the survivor among
/// equals implementation-defined — registry A3).
#[must_use]
pub fn convex_hull_3(points: &[[f32; 3]]) -> ConvexHull {
    if points.is_empty() {
        return ConvexHull {
            dimension: 0,
            vertices: Vec::new(),
            triangles: Vec::new(),
        };
    }

    // Sort all the points indirectly (lexicographic, as native), then
    // collapse adjacent duplicates.
    let mut sorted: Vec<u32> = (0..u32::try_from(points.len()).unwrap_or(u32::MAX)).collect();
    sorted.sort_by(|&a, &b| point_lex(&points[a as usize], &points[b as usize]));
    sorted.dedup_by(|&mut a, &mut b| points[a as usize] == points[b as usize]);
    let num_sorted = sorted.len();

    // Hull0: is the hull a single point?
    let mut hull: Vec<u32> = vec![sorted[0]];
    let mut current = 0usize;
    let mut dimension = 0u8;
    for k in 1..num_sorted {
        if !colocated(points, sorted[0] as usize, sorted[k] as usize) {
            dimension = 1;
            current = k;
            break;
        }
    }
    if dimension == 0 {
        return ConvexHull {
            dimension: 0,
            vertices: hull,
            triangles: Vec::new(),
        };
    }

    // Hull1: collect the points collinear with hull[0..2]; the collinear
    // chain is then trimmed to its two lexicographic extremes (native:
    // unconditional whenever the chain holds more than two points).
    hull.push(sorted[current]);
    let mut k = current + 1;
    while k < num_sorted {
        if !colinear(
            points,
            hull[0] as usize,
            hull[1] as usize,
            sorted[k] as usize,
        ) {
            dimension = 2;
            current = k;
            break;
        }
        hull.push(sorted[k]);
        k += 1;
    }
    if hull.len() > 2 {
        hull.sort_by(|&a, &b| point_lex(&points[a as usize], &points[b as usize]));
        let last = hull.len() - 1;
        hull = vec![hull[0], hull[last]];
    }
    if dimension == 1 {
        return ConvexHull {
            dimension: 1,
            vertices: hull,
            triangles: Vec::new(),
        };
    }

    // Hull2: collect the points coplanar with hull[0..3].
    hull.push(sorted[current]);
    let mut k = current + 1;
    while k < num_sorted {
        if to_plane(
            points,
            hull[0] as usize,
            hull[1] as usize,
            hull[2] as usize,
            sorted[k] as usize,
        ) != 0
        {
            dimension = 3;
            current = k;
            break;
        }
        hull.push(sorted[k]);
        k += 1;
    }

    // The coplanar points are projected onto the 2-D plane determined by
    // the maximum absolute component of the normal of the first triangle;
    // the projected hull (counterclockwise, divide-and-conquer) maps back
    // to the 3-D extreme points. Needed for the planar output and to make
    // the Hull3 seed polygon convex (an unprojected coplanar run can be
    // non-convex and breaks the triangle-fan initialization).
    if hull.len() > 3 {
        hull = hull2_projection(points, &hull);
    }
    if dimension == 2 {
        return ConvexHull {
            dimension: 2,
            vertices: hull,
            triangles: Vec::new(),
        };
    }

    // Hull3: incremental visible-triangle insertion over the coplanar
    // seed polygon `hull` plus the first off-plane point `sorted[current]`.
    let mut mesh = Mesh::new(points.len());
    hull3(points, &sorted, &hull, current, &mut mesh);

    // Final hull-mesh contents. Vertices: the live triangle vertices,
    // ascending. Triangles: live, ascending rotation-canonicalized key
    // (native: triangle-map bucket order over the same keys — registry A4).
    let mut vertices: Vec<u32> = mesh
        .tris
        .iter()
        .filter(|t| !t.dead)
        .flat_map(|t| t.v)
        .collect();
    vertices.sort_unstable();
    vertices.dedup();
    let mut triangles: Vec<[u32; 3]> = mesh.tris.iter().filter(|t| !t.dead).map(|t| t.v).collect();
    triangles.sort_by_key(tri_key);

    ConvexHull {
        dimension: 3,
        vertices,
        triangles,
    }
}

/// The planar-hull projection step of Hull2 (native `ConvexHull3::Hull2`):
/// project the coplanar `hull` points onto the coordinate pair selected by
/// the maximum absolute component of the plane normal of `hull[0..3]`, run
/// the 2-D divide-and-conquer hull on the projections and map the result
/// back through `hull`. The sign-based coordinate order makes the projected
/// polygon counterclockwise as seen from the side the normal points to.
///
/// `hull` must hold at least three non-collinear points (the caller's
/// Hull0/Hull1 stages guarantee it), so the normal never vanishes and the
/// projection is injective on the plane.
fn hull2_projection(points: &[[f32; 3]], hull: &[u32]) -> Vec<u32> {
    // Exact normal of the first triangle (native: rational cross product —
    // registry A5).
    let n = exact_3d_cross(points, hull[0] as usize, hull[1] as usize, hull[2] as usize);

    // Select the two components with the largest absolute normal values;
    // the sign of the kept component orders the pair so the projected
    // polygon is counterclockwise viewed from the normal side.
    let (a, b, c) = (n[0].abs(), n[1].abs(), n[2].abs());
    let (c0, c1) = if a > b {
        if a > c {
            if n[0] > 0 { (1, 2) } else { (2, 1) }
        } else if n[2] > 0 {
            (0, 1)
        } else {
            (1, 0)
        }
    } else if b > c {
        if n[1] > 0 { (2, 0) } else { (0, 2) }
    } else if n[2] > 0 {
        (0, 1)
    } else {
        (1, 0)
    };

    let projections: Vec<[f32; 2]> = hull
        .iter()
        .map(|&h| {
            let p = &points[h as usize];
            [p[c0], p[c1]]
        })
        .collect();
    let hull2 = convex_hull_2(&projections);
    hull2.iter().map(|&i| hull[i]).collect()
}

// ---------------------------------------------------------------------------
// The incremental 3-D hull step.
// ---------------------------------------------------------------------------

fn hull3(points: &[[f32; 3]], sorted: &[u32], hull: &[u32], start: usize, mesh: &mut Mesh) {
    // The hull points previous to the current one are coplanar (the seed
    // polygon, convex after the Hull2 projection). Initialize with a
    // triangle fan of the polygon plus triangles connecting the current
    // point to the polygon edges; the winding depends on which side of
    // the polygon plane the current point is on.
    let sign = to_plane(
        points,
        hull[0] as usize,
        hull[1] as usize,
        hull[2] as usize,
        sorted[start] as usize,
    );
    if sign > 0 {
        let h0 = hull[0];
        let (mut i1, mut i2) = (1usize, 2usize);
        while i2 < hull.len() {
            let inserted = mesh.insert(h0, hull[i2], hull[i1]);
            debug_assert!(inserted, "unexpected insertion failure");
            i1 = i2;
            i2 += 1;
        }
        let h0 = sorted[start];
        let (mut i1, mut i2) = (hull.len() - 1, 0usize);
        while i2 < hull.len() {
            let inserted = mesh.insert(h0, hull[i1], hull[i2]);
            debug_assert!(inserted, "unexpected insertion failure");
            i1 = i2;
            i2 += 1;
        }
    } else {
        let h0 = hull[0];
        let (mut i1, mut i2) = (1usize, 2usize);
        while i2 < hull.len() {
            let inserted = mesh.insert(h0, hull[i1], hull[i2]);
            debug_assert!(inserted, "unexpected insertion failure");
            i1 = i2;
            i2 += 1;
        }
        let h0 = sorted[start];
        let (mut i1, mut i2) = (hull.len() - 1, 0usize);
        while i2 < hull.len() {
            let inserted = mesh.insert(h0, hull[i2], hull[i1]);
            debug_assert!(inserted, "unexpected insertion failure");
            i1 = i2;
            i2 += 1;
        }
    }

    // Incremental insertion. The sort guarantees that the previous point
    // h0 is visible to the current point h1: find the triangles sharing
    // h0 that are visible to h1, remove their connected component, and
    // re-fill the hole from the terminator edges.
    let mut h0 = sorted[start];
    for &h1 in &sorted[(start + 1)..] {
        // Seed: the first adjacent live triangle of h0 visible to h1.
        // Native iterates an unordered_set (implementation-dependent
        // seed); the visible component is seed-independent, and the
        // terminator order does not affect the final triangle set
        // (registry A6).
        let mut seed = NO_ADJ;
        for &t in &mesh.v_tris[h0 as usize] {
            if mesh.tris[t].dead {
                continue;
            }
            let tv = mesh.tris[t].v;
            if to_plane(
                points,
                tv[0] as usize,
                tv[1] as usize,
                tv[2] as usize,
                h1 as usize,
            ) > 0
            {
                seed = t;
                break;
            }
        }
        if seed == NO_ADJ {
            // Native asserts a non-empty visible set here; in release the
            // empty set simply skips the removal/insertion step (the
            // native then dereferences an end() iterator — undefined
            // behavior; registry A7; the port degrades gracefully).
            h0 = h1;
            continue;
        }

        // Remove the connected component of visible triangles, saving the
        // terminator edges for the new triangles.
        let mut visible: VecDeque<usize> = VecDeque::new();
        let mut visited: HashSet<usize> = HashSet::new();
        visible.push_back(seed);
        visited.insert(seed);
        let mut terminators: Vec<[u32; 2]> = Vec::new();
        while let Some(t) = visible.pop_front() {
            let tv = mesh.tris[t].v;
            for i in 0..3 {
                let adj = mesh.tris[t].t[i];
                if adj != NO_ADJ {
                    let av = mesh.tris[adj].v;
                    if to_plane(
                        points,
                        av[0] as usize,
                        av[1] as usize,
                        av[2] as usize,
                        h1 as usize,
                    ) <= 0
                    {
                        // The shared edge of t and adj is a terminator.
                        terminators.push([tv[i], tv[(i + 1) % 3]]);
                    } else if visited.insert(adj) {
                        visible.push_back(adj);
                    }
                }
            }
            visited.remove(&t);
            let removed = mesh.remove(tv[0], tv[1], tv[2]);
            debug_assert!(removed, "unexpected removal failure");
        }

        // Insert the new hull triangles.
        for &[e0, e1] in &terminators {
            let inserted = mesh.insert(e0, e1, h1);
            debug_assert!(inserted, "unexpected insertion failure");
        }

        h0 = h1;
    }
}

// ---------------------------------------------------------------------------
// The 2-D divide-and-conquer hull (public upstream `ConvexHull2`: `Order`,
// `ToLineExtended`, `GetTangent`, `Merge` — registry A8).
// ---------------------------------------------------------------------------

/// The point-to-line-segment classification of the public `Order` enum.
#[derive(Clone, Copy, PartialEq, Eq)]
enum LineOrder {
    Q0EqualsQ1,
    PEqualsQ0,
    PEqualsQ1,
    Positive,
    Negative,
    CollinearLeft,
    CollinearRight,
    CollinearContain,
}

/// The extended point/line-segment relation (public `ToLineExtended`):
/// the sign of the 2-D cross product decides positive/negative; collinear
/// points are classified by the dot-product and squared-length tests
/// (left / right / strictly between).
fn to_line_extended(points: &[[f32; 2]], p: usize, q0: usize, q1: usize) -> LineOrder {
    let (p0, p1) = (points[p][0], points[p][1]);
    let (q00, q01) = (points[q0][0], points[q0][1]);
    let (q10, q11) = (points[q1][0], points[q1][1]);

    if q10 == q00 && q11 == q01 {
        return LineOrder::Q0EqualsQ1;
    }
    if p0 == q00 && p1 == q01 {
        return LineOrder::PEqualsQ0;
    }
    if p0 == q10 && p1 == q11 {
        return LineOrder::PEqualsQ1;
    }

    let ix0 = q10 - q00;
    let iy0 = q11 - q01;
    let ix1 = p0 - q00;
    let iy1 = p1 - q01;
    let sign = exact_2d_det(ix0, ix1, iy0, iy1);
    if sign > 0 {
        return LineOrder::Positive;
    }
    if sign < 0 {
        return LineOrder::Negative;
    }

    // Collinear: the line direction is Q1 - Q0. A negative dot product
    // (P - Q0)·(Q1 - Q0) orders <P, Q0, Q1> (P before Q0).
    let dot = ix0 * ix1 + iy0 * iy1;
    if dot < 0.0 {
        return LineOrder::CollinearLeft;
    }
    // A positive dot minus the squared segment length orders <Q0, Q1, P>
    // (P beyond Q1); otherwise P lies strictly between.
    let sqr = ix0 * ix0 + iy0 * iy0;
    if dot - sqr > 0.0 {
        return LineOrder::CollinearRight;
    }
    LineOrder::CollinearContain
}

/// The 2-D convex hull of the projected points (native `ConvexHull2`):
/// sort + unique, divide-and-conquer (midpoint split, tangent merge),
/// counterclockwise vertex order. Returns the indices into `points`;
/// dimensions 0/1 (all points equal, collinear) cannot occur for the
/// Hull2 projection input (injective projection of a non-degenerate
/// planar point set), but the degenerate shapes are returned as-is for
/// completeness.
fn convex_hull_2(points: &[[f32; 2]]) -> Vec<usize> {
    let num = points.len();
    let mut hull: Vec<usize> = (0..num).collect();
    hull.sort_by(|&a, &b| point_lex2(&points[a], &points[b]));
    hull.dedup_by(|&mut a, &mut b| points[a] == points[b]);
    let num_unique = hull.len();
    if num_unique == 0 {
        return hull;
    }

    // Divide-and-conquer over the whole sorted range; `merged` is the
    // reusable merge buffer (native allocates it once).
    let mut merged = vec![0usize; num_unique];
    let (_, i1) = hull2_get_hull(points, &mut hull, &mut merged, 0, num_unique - 1);
    hull.truncate(i1 + 1);
    hull
}

/// Recursive hull of `hull[i0..=i1]`: midpoint split, then merge (native
/// `GetHull`); returns the merged range boundaries (the recursion leaves
/// the subhull boundaries unchanged, as native).
fn hull2_get_hull(
    points: &[[f32; 2]],
    hull: &mut [usize],
    merged: &mut [usize],
    i0: usize,
    i1: usize,
) -> (usize, usize) {
    if i1 - i0 + 1 > 1 {
        let mid = (i0 + i1) / 2;
        let (j0, j1) = hull2_get_hull(points, hull, merged, i0, mid);
        let (j2, j3) = hull2_get_hull(points, hull, merged, mid + 1, i1);
        hull2_merge(points, hull, merged, j0, j1, j2, j3)
    } else {
        // The hull is a single point.
        (i0, i1)
    }
}

/// Merge the two subhulls `hull[j0..=j1]` and `hull[j2..=j3]` into one
/// counterclockwise polygon (native `Merge`): the rightmost point of the
/// left subhull and the leftmost point of the right subhull seed the lower
/// and upper tangent walks; the merged vertex order runs from the upper
/// tangent along the left subhull to the lower tangent, then from the
/// upper tangent along the right subhull.
#[allow(clippy::too_many_arguments)]
fn hull2_merge(
    points: &[[f32; 2]],
    hull: &mut [usize],
    merged: &mut [usize],
    j0: usize,
    j1: usize,
    j2: usize,
    j3: usize,
) -> (usize, usize) {
    let size0 = j1 - j0 + 1;
    let size1 = j3 - j2 + 1;

    // Right-most point of the left subhull.
    let mut pmax0 = points[hull[j0]];
    let mut imax0 = j0;
    for i in (j0 + 1)..=j1 {
        let p = points[hull[i]];
        if pmax0 < p {
            pmax0 = p;
            imax0 = i;
        }
    }

    // Left-most point of the right subhull.
    let mut pmin1 = points[hull[j2]];
    let mut imin1 = j2;
    for i in (j2 + 1)..=j3 {
        let p = points[hull[i]];
        if p < pmin1 {
            pmin1 = p;
            imin1 = i;
        }
    }

    // Lower tangent (LL on the left hull, LR on the right hull) and upper
    // tangent (UL on the left hull, UR on the right hull).
    let mut ill = imax0;
    let mut ilr = imin1;
    hull2_get_tangent(points, hull, j0, j1, j2, j3, &mut ill, &mut ilr);
    let mut iul = imax0;
    let mut iur = imin1;
    hull2_get_tangent(points, hull, j2, j3, j0, j1, &mut iur, &mut iul);

    // Construct the counterclockwise-ordered merged-hull vertices. Each
    // walk is bounded by its subhull size and terminates when it reaches
    // the tangent point; vertices of a subhull strictly inside the merged
    // hull are skipped (native: `LogAssert(k < size0)` sanity check).
    let mut num_merged = 0usize;
    let mut i = iul;
    for _ in 0..size0 {
        merged[num_merged] = hull[i];
        num_merged += 1;
        if i == ill {
            break;
        }
        i = if i < j1 { i + 1 } else { j0 };
    }
    i = ilr;
    for _ in 0..size1 {
        merged[num_merged] = hull[i];
        num_merged += 1;
        if i == iur {
            break;
        }
        i = if i < j3 { i + 1 } else { j2 };
    }

    // Write the merged range back over the left subhull.
    let mut next = j0;
    for &v in &merged[..num_merged] {
        hull[next] = v;
        next += 1;
    }
    (j0, next - 1)
}

/// The tangent walk between the two subhulls (native `GetTangent`): step
/// the left seed backwards while the right seed is not the tangent point,
/// then step the right seed forwards while the left seed is not; the
/// iteration bound `size0 + size1` guards the walk (native: the exact
/// rational predicate guarantees termination).
#[allow(clippy::too_many_arguments)]
fn hull2_get_tangent(
    points: &[[f32; 2]],
    hull: &[usize],
    j0: usize,
    j1: usize,
    j2: usize,
    j3: usize,
    i0: &mut usize,
    i1: &mut usize,
) {
    let size0 = j1 - j0 + 1;
    let size1 = j3 - j2 + 1;
    let imax = size0 + size1;
    for _ in 0..imax {
        let l1 = hull[*i0];
        let r0 = hull[*i1];

        // Walk along the left hull to find the point of tangency.
        if size0 > 1 {
            let lm1 = if *i0 > j0 { *i0 - 1 } else { j1 };
            let l0 = hull[lm1];
            let order = to_line_extended(points, r0, l0, l1);
            if order == LineOrder::Negative || order == LineOrder::CollinearRight {
                *i0 = lm1;
                continue;
            }
        }

        // Walk along the right hull to find the point of tangency.
        if size1 > 1 {
            let rp1 = if *i1 < j3 { *i1 + 1 } else { j2 };
            let r1 = hull[rp1];
            let order = to_line_extended(points, l1, r0, r1);
            if order == LineOrder::Negative || order == LineOrder::CollinearLeft {
                *i1 = rp1;
                continue;
            }
        }

        // The tangent segment has been found.
        break;
    }
}

/// Lexicographic 2-D point order (native `Vector2` operator `<`).
fn point_lex2(a: &[f32; 2], b: &[f32; 2]) -> Ordering {
    a[0].partial_cmp(&b[0])
        .unwrap_or(Ordering::Equal)
        .then_with(|| a[1].partial_cmp(&b[1]).unwrap_or(Ordering::Equal))
}

// ---------------------------------------------------------------------------
// The manifold triangle mesh (native VETManifoldMesh semantics).
// ---------------------------------------------------------------------------

const NO_ADJ: usize = usize::MAX;

#[derive(Clone, Copy)]
struct Tri {
    v: [u32; 3],
    /// Adjacent triangle sharing edge `i` (`NO_ADJ` when absent).
    t: [usize; 3],
    /// Edge `i` = directed edge (v[i], v[(i+1)%3]).
    e: [usize; 3],
    dead: bool,
}

#[derive(Clone, Copy)]
struct Edge {
    v: [u32; 2],
    /// The two triangles sharing the edge (`NO_ADJ` when absent).
    t: [usize; 2],
}

struct Mesh {
    tris: Vec<Tri>,
    edges: Vec<Edge>,
    tri_at: HashMap<[u32; 3], usize>,
    edge_at: HashMap<[u32; 2], usize>,
    /// Per input index: adjacent triangle indices in insertion order (the
    /// native vertex adjacency set — unordered_set, registry A9; scanned
    /// with a dead-triangle filter).
    v_tris: Vec<Vec<usize>>,
}

/// Rotation-canonicalized triangle key: the minimum vertex first, cyclic
/// order preserved (the native triangle-map key structure — winding
/// preserved, identity = rotation class; public `TriangleKey<true>`,
/// registry A10).
fn tri_key(v: &[u32; 3]) -> [u32; 3] {
    let (a, b, c) = (v[0], v[1], v[2]);
    if a <= b && a <= c {
        [a, b, c]
    } else if b <= c {
        [b, c, a]
    } else {
        [c, a, b]
    }
}

impl Mesh {
    fn new(num_vertices: usize) -> Self {
        Self {
            tris: Vec::new(),
            edges: Vec::new(),
            tri_at: HashMap::new(),
            edge_at: HashMap::new(),
            v_tris: vec![Vec::new(); num_vertices],
        }
    }

    /// Insert `<v0,v1,v2>`; false when the triangle already exists or the
    /// mesh would become non-manifold (native: null return + `LogErrors`
    /// diagnostic, continuing on a non-manifold edge — registry A11; hull
    /// inputs never trigger it).
    fn insert(&mut self, v0: u32, v1: u32, v2: u32) -> bool {
        let key = tri_key(&[v0, v1, v2]);
        if self.tri_at.contains_key(&key) {
            return false;
        }
        let idx = self.tris.len();
        let mut tri = Tri {
            v: [v0, v1, v2],
            t: [NO_ADJ; 3],
            e: [NO_ADJ; 3],
            dead: false,
        };
        for i in 0..3 {
            let a = tri.v[i];
            let b = tri.v[(i + 1) % 3];
            let ekey = if a <= b { [a, b] } else { [b, a] };
            let eidx = match self.edge_at.get(&ekey) {
                Some(&e) => {
                    let t0 = self.edges[e].t[0];
                    if t0 != NO_ADJ {
                        // The existing triangle must traverse the shared
                        // edge in the opposite direction.
                        let tv = self.tris[t0].v;
                        let mut oriented = false;
                        for j in 0..3 {
                            if tv[j] == a {
                                oriented = tv[(j + 2) % 3] == b;
                            }
                        }
                        if !oriented {
                            return false;
                        }
                    }
                    if self.edges[e].t[1] != NO_ADJ {
                        // Non-manifold: the edge already carries two
                        // triangles.
                        return false;
                    }
                    e
                }
                None => {
                    let e = self.edges.len();
                    self.edges.push(Edge {
                        v: [a, b],
                        t: [idx, NO_ADJ],
                    });
                    self.edge_at.insert(ekey, e);
                    e
                }
            };
            tri.e[i] = eidx;
            let t0 = self.edges[eidx].t[0];
            if t0 != idx && t0 != NO_ADJ {
                // Wire the adjacency: t0's slot facing this edge points at
                // the new triangle and vice versa.
                for j in 0..3 {
                    if self.tris[t0].e[j] == eidx {
                        self.tris[t0].t[j] = idx;
                        tri.t[i] = t0;
                        break;
                    }
                }
                self.edges[eidx].t[1] = idx;
            }
        }
        self.tris.push(tri);
        self.tri_at.insert(key, idx);
        for k in 0..3 {
            self.v_tris[tri.v[k] as usize].push(idx);
        }
        true
    }

    /// Remove `<v0,v1,v2>`; false when absent. Unlinks edges and adjacent
    /// triangles exactly as native (the last-reference edge is erased —
    /// registry A12).
    fn remove(&mut self, v0: u32, v1: u32, v2: u32) -> bool {
        let key = tri_key(&[v0, v1, v2]);
        let idx = match self.tri_at.get(&key) {
            Some(&i) => i,
            None => return false,
        };
        for i in 0..3 {
            let eidx = self.tris[idx].e[i];
            let edge_v = self.edges[eidx].v;
            if self.edges[eidx].t[0] == idx {
                self.edges[eidx].t = [self.edges[eidx].t[1], NO_ADJ];
            } else {
                self.edges[eidx].t[1] = NO_ADJ;
            }
            if self.edges[eidx].t[0] == NO_ADJ && self.edges[eidx].t[1] == NO_ADJ {
                self.edge_at.remove(&if edge_v[0] <= edge_v[1] {
                    [edge_v[0], edge_v[1]]
                } else {
                    [edge_v[1], edge_v[0]]
                });
                self.edges[eidx].t = [NO_ADJ, NO_ADJ];
            }
            let adj = self.tris[idx].t[i];
            if adj != NO_ADJ {
                for t in &mut self.tris[adj].t {
                    if *t == idx {
                        *t = NO_ADJ;
                        break;
                    }
                }
            }
        }
        self.tris[idx].dead = true;
        self.tri_at.remove(&key);
        true
    }
}

// ---------------------------------------------------------------------------
// Predicates (exact sign of the plane/line side tests).
// ---------------------------------------------------------------------------

/// f32 as (mantissa, base-2 exponent): value = mant × 2^exp, |mant| < 2^24.
fn decompose(f: f32) -> (i64, i32) {
    let bits = f.to_bits();
    let mag = i64::from(bits & 0x007f_ffff);
    let e = ((bits >> 23) & 0xff) as i32;
    let mant = if e == 0 { mag } else { mag | (1 << 23) };
    let exp = if e == 0 { -149 } else { e - 150 };
    let mant = if bits & 0x8000_0000 != 0 { -mant } else { mant };
    (mant, exp)
}

fn point_lex(a: &[f32; 3], b: &[f32; 3]) -> Ordering {
    for i in 0..3 {
        let o = a[i].partial_cmp(&b[i]).unwrap_or(Ordering::Equal);
        if o != Ordering::Equal {
            return o;
        }
    }
    Ordering::Equal
}

/// +1 / 0 / -1: the side of the plane (v0, v1, v2) that v3 is on, as the
/// sign of det[(v1-v0), (v2-v0), (v3-v0)].
fn to_plane(pts: &[[f32; 3]], v0: usize, v1: usize, v2: usize, v3: usize) -> i32 {
    let vs = [v0, v1, v2, v3];
    let mut dec = [(0i64, 0i32); 12];
    let mut e_min = i32::MAX;
    let mut e_max = i32::MIN;
    let mut any_nonzero = false;
    for (k, &v) in vs.iter().enumerate() {
        for c in 0..3 {
            let d = decompose(pts[v][c]);
            dec[3 * k + c] = d;
            if d.0 != 0 {
                any_nonzero = true;
                e_min = e_min.min(d.1);
                e_max = e_max.max(d.1);
            }
        }
    }
    if !any_nonzero {
        return 0;
    }

    // Exact path: scale every coordinate to an integer at the minimum
    // exponent and evaluate the determinant in checked i128 arithmetic.
    if e_max - e_min <= 96 {
        let s = |i: usize| -> i128 {
            let (m, e) = dec[i];
            i128::from(m) << u32::try_from(e - e_min).unwrap_or(0)
        };
        let d1 = [s(3) - s(0), s(4) - s(1), s(5) - s(2)];
        let d2 = [s(6) - s(0), s(7) - s(1), s(8) - s(2)];
        let d3 = [s(9) - s(0), s(10) - s(1), s(11) - s(2)];
        let cx = d2[1]
            .checked_mul(d3[2])
            .and_then(|t| d2[2].checked_mul(d3[1]).map(|u| t - u));
        let cy = d2[2]
            .checked_mul(d3[0])
            .and_then(|t| d2[0].checked_mul(d3[2]).map(|u| t - u));
        let cz = d2[0]
            .checked_mul(d3[1])
            .and_then(|t| d2[1].checked_mul(d3[0]).map(|u| t - u));
        if let (Some(cx), Some(cy), Some(cz)) = (cx, cy, cz) {
            let det = d1[0]
                .checked_mul(cx)
                .and_then(|t| d1[1].checked_mul(cy).map(|u| t + u))
                .and_then(|t| d1[2].checked_mul(cz).map(|u| t + u));
            if let Some(det) = det {
                return i32::from(det > 0) - i32::from(det < 0);
            }
        }
        // Overflowed the exact path despite the spread guard: fall
        // through to f64.
    }
    to_plane_f64(pts, v0, v1, v2, v3)
}

fn to_plane_f64(pts: &[[f32; 3]], v0: usize, v1: usize, v2: usize, v3: usize) -> i32 {
    let p = |v: usize| {
        [
            f64::from(pts[v][0]),
            f64::from(pts[v][1]),
            f64::from(pts[v][2]),
        ]
    };
    let (p0, p1, p2, p3) = (p(v0), p(v1), p(v2), p(v3));
    let d1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let d2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let d3 = [p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]];
    let det = d1[0] * (d2[1] * d3[2] - d2[2] * d3[1])
        + d1[1] * (d2[2] * d3[0] - d2[0] * d3[2])
        + d1[2] * (d2[0] * d3[1] - d2[1] * d3[0]);
    if det > 0.0 {
        1
    } else if det < 0.0 {
        -1
    } else {
        0
    }
}

/// True when v0, v1 and v2 are collinear (the cross product of the edge
/// vectors vanishes componentwise).
fn colinear(pts: &[[f32; 3]], v0: usize, v1: usize, v2: usize) -> bool {
    let vs = [v0, v1, v2];
    let mut dec = [(0i64, 0i32); 9];
    let mut e_min = i32::MAX;
    let mut e_max = i32::MIN;
    let mut any_nonzero = false;
    for (k, &v) in vs.iter().enumerate() {
        for c in 0..3 {
            let d = decompose(pts[v][c]);
            dec[3 * k + c] = d;
            if d.0 != 0 {
                any_nonzero = true;
                e_min = e_min.min(d.1);
                e_max = e_max.max(d.1);
            }
        }
    }
    if !any_nonzero {
        return true;
    }
    if e_max - e_min <= 96 {
        let s = |i: usize| -> i128 {
            let (m, e) = dec[i];
            i128::from(m) << u32::try_from(e - e_min).unwrap_or(0)
        };
        let d1 = [s(3) - s(0), s(4) - s(1), s(5) - s(2)];
        let d2 = [s(6) - s(0), s(7) - s(1), s(8) - s(2)];
        let cx = d1[1]
            .checked_mul(d2[2])
            .and_then(|t| d1[2].checked_mul(d2[1]).map(|u| t - u));
        let cy = d1[2]
            .checked_mul(d2[0])
            .and_then(|t| d1[0].checked_mul(d2[2]).map(|u| t - u));
        let cz = d1[0]
            .checked_mul(d2[1])
            .and_then(|t| d1[1].checked_mul(d2[0]).map(|u| t - u));
        if let (Some(cx), Some(cy), Some(cz)) = (cx, cy, cz) {
            return cx == 0 && cy == 0 && cz == 0;
        }
        // Overflowed the exact path: fall through to f64.
    }
    // Overflow or huge spread: f64 fallback.
    let p = |v: usize| {
        [
            f64::from(pts[v][0]),
            f64::from(pts[v][1]),
            f64::from(pts[v][2]),
        ]
    };
    let (p0, p1, p2) = (p(v0), p(v1), p(v2));
    let d1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let d2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let cx = d1[1] * d2[2] - d1[2] * d2[1];
    let cy = d1[2] * d2[0] - d1[0] * d2[2];
    let cz = d1[0] * d2[1] - d1[1] * d2[0];
    cx == 0.0 && cy == 0.0 && cz == 0.0
}

/// True when v0 and v1 hold the same point (value equality; NaN never
/// equals, matching the native rational equality — registry A13).
fn colocated(pts: &[[f32; 3]], v0: usize, v1: usize) -> bool {
    pts[v0] == pts[v1]
}

/// The 3-D cross product of (v1-v0) × (v2-v0) for the plane normal
/// (native: rational cross product — registry A14; the Hull2 projection
/// needs the components and their signs, not a determinant). Exact `i128`
/// scaled-integer evaluation when the exponent spread and the products
/// allow; `f64` evaluation with saturating conversion otherwise (the
/// documented near-degenerate regime).
fn exact_3d_cross(pts: &[[f32; 3]], v0: usize, v1: usize, v2: usize) -> [i128; 3] {
    let dec = [
        decompose(pts[v0][0]),
        decompose(pts[v0][1]),
        decompose(pts[v0][2]),
        decompose(pts[v1][0]),
        decompose(pts[v1][1]),
        decompose(pts[v1][2]),
        decompose(pts[v2][0]),
        decompose(pts[v2][1]),
        decompose(pts[v2][2]),
    ];
    let mut e_min = i32::MAX;
    let mut e_max = i32::MIN;
    let mut any_nonzero = false;
    for &(m, e) in &dec {
        if m != 0 {
            any_nonzero = true;
            e_min = e_min.min(e);
            e_max = e_max.max(e);
        }
    }
    if !any_nonzero {
        return [0, 0, 0];
    }
    if e_max - e_min <= 96 {
        let s = |i: usize| -> i128 {
            let (m, e) = dec[i];
            i128::from(m) << u32::try_from(e - e_min).unwrap_or(0)
        };
        let a = [s(0), s(1), s(2)];
        let b = [s(3), s(4), s(5)];
        let c = [s(6), s(7), s(8)];
        let d1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let d2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let cx = d1[1]
            .checked_mul(d2[2])
            .and_then(|t| d1[2].checked_mul(d2[1]).map(|u| t - u));
        let cy = d1[2]
            .checked_mul(d2[0])
            .and_then(|t| d1[0].checked_mul(d2[2]).map(|u| t - u));
        let cz = d1[0]
            .checked_mul(d2[1])
            .and_then(|t| d1[1].checked_mul(d2[0]).map(|u| t - u));
        if let (Some(cx), Some(cy), Some(cz)) = (cx, cy, cz) {
            return [cx, cy, cz];
        }
        // Overflowed the exact path: fall through to f64.
    }
    // Huge spread or overflow: f64 evaluation (documented caveat regime).
    let f = |v: usize| -> [f64; 3] {
        [
            f64::from(pts[v][0]),
            f64::from(pts[v][1]),
            f64::from(pts[v][2]),
        ]
    };
    let (p0, p1, p2) = (f(v0), f(v1), f(v2));
    let d1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let d2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let sat = |v: f64| -> i128 {
        if v >= i128::MAX as f64 {
            i128::MAX
        } else if v <= i128::MIN as f64 {
            i128::MIN
        } else {
            v as i128
        }
    };
    [
        sat(d1[1] * d2[2] - d1[2] * d2[1]),
        sat(d1[2] * d2[0] - d1[0] * d2[2]),
        sat(d1[0] * d2[1] - d1[1] * d2[0]),
    ]
}

/// The sign of the 2-D determinant of the f32 edge differences (native:
/// interval + rational blend — registry A15). The f32 products are exact in
/// `f64`; the subtraction rounds only near the f64 resolution limit — the
/// documented near-degenerate regime. The 0 case is collinear.
fn exact_2d_det(a0: f32, a1: f32, b0: f32, b1: f32) -> i32 {
    let det = f64::from(a0) * f64::from(b1) - f64::from(a1) * f64::from(b0);
    if det > 0.0 {
        1
    } else if det < 0.0 {
        -1
    } else {
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tetrahedron_hull() {
        let pts = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let hull = convex_hull_3(&pts);
        assert_eq!(hull.dimension, 3);
        assert_eq!(hull.vertices, [0, 1, 2, 3]);
        // Rotation-canonicalized key order: (0,1,3), (0,2,1), (0,3,2),
        // (1,2,3); each stored in the rotation the algorithm produced,
        // with the outward winding (checked in `winding_is_outward`).
        assert_eq!(hull.triangles, [[1, 3, 0], [1, 0, 2], [0, 3, 2], [1, 2, 3]]);
    }

    #[test]
    fn interior_point_is_not_a_hull_vertex() {
        let pts = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.25, 0.25, 0.25],
        ];
        let hull = convex_hull_3(&pts);
        assert_eq!(hull.dimension, 3);
        assert_eq!(hull.vertices, [0, 1, 2, 3]);
        assert_eq!(hull.triangles.len(), 4);
    }

    #[test]
    fn duplicates_collapse_to_lowest_index() {
        let pts = [
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0], // duplicate of 0
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let hull = convex_hull_3(&pts);
        assert_eq!(hull.dimension, 3);
        assert_eq!(hull.vertices, [0, 2, 3, 4]);
    }

    #[test]
    fn degenerate_dimensions() {
        // Single point.
        let pts = [[1.0, 2.0, 3.0]];
        let hull = convex_hull_3(&pts);
        assert_eq!(hull.dimension, 0);
        assert_eq!(hull.vertices, [0]);

        // Collinear: the chain trims to the lexicographic extremes.
        let pts = [[2.0, 2.0, 2.0], [0.0, 0.0, 0.0], [1.0, 1.0, 1.0]];
        let hull = convex_hull_3(&pts);
        assert_eq!(hull.dimension, 1);
        assert_eq!(hull.vertices, [1, 0]);

        // Coplanar: the projected polygon. The ring is ordered
        // counterclockwise as seen from the side the plane normal of the
        // first triangle points to (native contract — registry A16). The
        // lexicographic sort puts (0,0,0), (0,1,0), (1,0,0) first, whose
        // normal is -z, so the ring is clockwise viewed from +z.
        let pts = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ];
        let hull = convex_hull_3(&pts);
        assert_eq!(hull.dimension, 2);
        assert_eq!(hull.vertices, [1, 0, 2, 3]);
    }

    #[test]
    fn planar_hull_polygon_is_convex() {
        // A planar point set with an interior point and a collinear-chain
        // artifact: the Hull2 projection must extract the convex polygon.
        let pts = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 2.0, 0.0],
            [0.0, 2.0, 0.0],
            [1.0, 1.0, 0.0], // interior
            [1.0, 0.0, 0.0], // on an edge
        ];
        let hull = convex_hull_3(&pts);
        assert_eq!(hull.dimension, 2);
        // Interior and edge points are dropped: only the four corners
        // remain (the native tangent walks skip collinear boundary points).
        assert_eq!(hull.vertices.len(), 4);
        // The lexicographic sort puts (0,0,0), (0,2,0), (1,0,0) first;
        // their triangle normal is -z, so the ring is counterclockwise
        // viewed from -z (the normal side), i.e. clockwise viewed from
        // +z: negative signed area in the (x, y) plane.
        let mut area = 0.0f64;
        for w in hull.vertices.windows(2) {
            let a = pts[w[0] as usize];
            let b = pts[w[1] as usize];
            area += f64::from(a[0]) * f64::from(b[1]) - f64::from(a[1]) * f64::from(b[0]);
        }
        assert!(area < 0.0, "planar hull orientation wrong: {area}");
        // Convexity: every consecutive edge turn has the same sign.
        let n = hull.vertices.len();
        let mut turn_sign = 0.0f64;
        for i in 0..n {
            let a = pts[hull.vertices[i] as usize];
            let b = pts[hull.vertices[(i + 1) % n] as usize];
            let c = pts[hull.vertices[(i + 2) % n] as usize];
            let cross = f64::from(b[0] - a[0]) * f64::from(c[1] - b[1])
                - f64::from(b[1] - a[1]) * f64::from(c[0] - b[0]);
            let sign = cross.signum();
            if i == 0 {
                turn_sign = sign;
            }
            assert_eq!(sign, turn_sign, "ring is not convex at vertex {i}");
        }
    }

    #[test]
    fn winding_is_outward() {
        // Every face normal must point away from the centroid.
        let pts = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [2.0, 1.0, 1.5],
        ];
        let hull = convex_hull_3(&pts);
        assert_eq!(hull.dimension, 3);
        let centroid = [0.5, 0.375, 0.375]; // crude interior reference
        for tri in &hull.triangles {
            let a = pts[tri[0] as usize];
            let b = pts[tri[1] as usize];
            let c = pts[tri[2] as usize];
            let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let n = [
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ];
            let mid = [
                (a[0] + b[0] + c[0]) / 3.0 - centroid[0],
                (a[1] + b[1] + c[1]) / 3.0 - centroid[1],
                (a[2] + b[2] + c[2]) / 3.0 - centroid[2],
            ];
            let dot = n[0] * mid[0] + n[1] * mid[1] + n[2] * mid[2];
            assert!(dot > 0.0, "face {tri:?} winding points inward");
        }
    }

    #[test]
    fn convex_hull_2_square() {
        // Divide-and-conquer sanity: a square plus an interior point.
        let pts = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [0.5, 0.5]];
        let hull = convex_hull_2(&pts);
        // The divide-and-conquer merge emits a deterministic rotation of
        // the counterclockwise corner cycle (native algorithm order —
        // registry A16); the interior point is dropped.
        assert_eq!(hull, [3, 0, 1, 2]);
    }
}
