//! The cells the common edges divide a face into: the boundary walks of the arrangement,
//! joined into regions by the paths between its separate parts.

use cw_math::{Interval, Point3, Vector3};

use super::imprint::Imprint;
use super::model::Face;
use super::sheet::{Edge, OnEdge, Sheet, TOL};
use crate::error::BRepError;

/// One sense of a piece: `(piece, forward)`; what lies on its left, seen against the normal.
pub(super) type Half = (usize, bool);

/// One region of a face.
#[derive(Clone, Debug)]
pub(super) struct Cell {
    /// The halves with the region on their left.
    pub(super) halves: Vec<Half>,
    /// Vertices where the region closes without an edge.
    pub(super) poles: Vec<usize>,
    /// Points well inside, the farthest from every edge first.
    pub(super) points: Vec<Point3>,
}

pub(super) fn find(parent: &mut [usize], mut x: usize) -> usize {
    while parent[x] != x {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    x
}

/// Pieces meeting at vertices on one surface, with the order of their ends round each
/// vertex.
pub(super) struct Star<'a> {
    pub(super) sheet: &'a Sheet,
    pub(super) vertices: &'a [Point3],
}

impl Star<'_> {
    /// The ends leaving a vertex, anticlockwise about the normal. Each is an edge and
    /// whether it leaves by increasing parameter.
    pub(super) fn order(&self, v: usize, ends: &[(&Edge, bool)]) -> Vec<usize> {
        let p = self.vertices[v];
        let shortest = ends
            .iter()
            .map(|(e, _)| e.length())
            .fold(f64::INFINITY, f64::min);
        // The point a little way along an end.
        let step = |(e, out): &(&Edge, bool), h: f64| -> Point3 {
            let l = e.length().max(1e-12);
            let f = (h / l).min(0.5);
            e.at(e.part(if *out { f } else { 1.0 - f }))
        };
        let apex = self
            .sheet
            .apex()
            .is_some_and(|tip| tip.distance_to(p) <= TOL);
        let mut n = self.sheet.normal(p);
        if apex || n.length() < 0.5 {
            // About the cone's axis, on the side its normals lean to.
            n = ends
                .iter()
                .map(|e| self.sheet.normal(step(e, 0.3 * shortest)))
                .fold(Vector3::new(0.0, 0.0, 0.0), |a, b| a + b);
            if let cw_geom::Surface::Cone(c) = &self.sheet.surface {
                let a = c.axis().normalized();
                n = a * n.dot(a).signum();
            } else if let cw_geom::Surface::EllipticalCone(c) = &self.sheet.surface {
                let a = c.get_axes().0.normalized();
                n = a * n.dot(a).signum();
            }
            n = n.normalized();
        }
        let direct: Vec<Vector3> = ends
            .iter()
            .map(|(e, out)| {
                if *out {
                    e.tangent(e.range.start)
                } else {
                    -e.tangent(e.range.end)
                }
            })
            .collect();
        let flat = |d: Vector3| d - n * d.dot(n);
        let x = direct
            .iter()
            .map(|&d| flat(d))
            .find_map(Vector3::try_normalized)
            .unwrap_or_else(|| n.arbitrary_perpendicular().normalized());
        let y = n.cross(x);
        let angle = |d: Vector3| d.dot(y).atan2(d.dot(x)).rem_euclid(std::f64::consts::TAU);
        let turn = |a: f64, b: f64| {
            let d = (a - b).rem_euclid(std::f64::consts::TAU);
            if d > std::f64::consts::PI {
                d - std::f64::consts::TAU
            } else {
                d
            }
        };
        let angles: Vec<f64> = direct.iter().map(|&d| angle(d)).collect();
        let mut order: Vec<usize> = (0..ends.len()).collect();
        order.sort_by(|&a, &b| angles[a].total_cmp(&angles[b]));
        // Ends leaving in one direction part according to how they bend.
        let mut group: Vec<Vec<usize>> = Vec::new();
        for k in order {
            match group.last_mut() {
                Some(g) if turn(angles[k], angles[g[0]]).abs() < 1e-4 => g.push(k),
                _ => group.push(vec![k]),
            }
        }
        if group.len() > 1
            && turn(angles[group[0][0]], angles[group[group.len() - 1][0]]).abs() < 1e-4
        {
            let last = group.pop().unwrap_or_default();
            group[0].splice(0..0, last);
        }
        for g in group.iter_mut().filter(|g| g.len() > 1) {
            let base = angles[g[0]];
            let least = g
                .iter()
                .map(|&k| ends[k].0.length())
                .fold(f64::INFINITY, f64::min);
            // The turn of an end at a distance from the vertex.
            let bend = |k: usize, reach: f64| {
                let mut h = reach;
                let mut q = step(&ends[k], h);
                for _ in 0..4 {
                    let d = q.distance_to(p);
                    if d > 0.0 {
                        h *= reach / d;
                    }
                    q = step(&ends[k], h);
                }
                turn(angle(q - p), base)
            };
            // As near the vertex as the ends stand clearly apart.
            for part in [0.01, 0.03, 0.1, 0.2, 0.4] {
                let reach = part * least;
                let mut bends: Vec<(usize, f64)> = g.iter().map(|&k| (k, bend(k, reach))).collect();
                bends.sort_by(|a, b| a.1.total_cmp(&b.1));
                let apart = bends
                    .windows(2)
                    .all(|w| w[1].1 - w[0].1 > 2e-6 / reach + 1e-9);
                *g = bends.into_iter().map(|b| b.0).collect();
                if apart {
                    break;
                }
            }
        }
        group.into_iter().flatten().collect()
    }
}

/// The walks that keep a region on the left: from each half, turn at its end vertex to the
/// next half clockwise. Halves are `(edge, ends)` runs given as `(head, tail)` vertices.
pub(super) fn walks(
    star: &Star<'_>,
    edges: &[&Edge],
    ends: &[[usize; 2]],
    halves: &[Half],
) -> Result<Vec<Vec<Half>>, BRepError> {
    let tail = |h: Half| ends[h.0][usize::from(!h.1)];
    let head = |h: Half| ends[h.0][usize::from(h.1)];
    let mut around: std::collections::BTreeMap<usize, Vec<(Half, bool)>> =
        std::collections::BTreeMap::new();
    for &h in halves {
        // Leaving its tail, and arriving at its head: the end there leaves the other way.
        around.entry(tail(h)).or_default().push((h, true));
        around.entry(head(h)).or_default().push((h, false));
    }
    let mut next: std::collections::HashMap<Half, Half> = std::collections::HashMap::new();
    for (&v, list) in &around {
        // One entry per end of an edge at the vertex.
        let mut slots: Vec<(usize, bool)> = Vec::new();
        for &((e, fwd), leaves) in list {
            let slot = (e, fwd == leaves);
            if !slots.contains(&slot) {
                slots.push(slot);
            }
        }
        let bundle: Vec<(&Edge, bool)> = slots.iter().map(|&(e, out)| (edges[e], out)).collect();
        let order = star.order(v, &bundle);
        let n = order.len();
        for (pos, &k) in order.iter().enumerate() {
            let (e, out) = slots[k];
            // The half arriving along this end.
            let arriving = (e, !out);
            if !list.contains(&(arriving, false)) {
                continue;
            }
            // The first half leaving clockwise from it.
            let leaving = (1..=n)
                .map(|s| slots[order[(pos + n - s) % n]])
                .find(|&(e, out)| list.contains(&((e, out), true)))
                .ok_or_else(|| {
                    BRepError::internal("solid engine: a boundary that does not go on")
                })?;
            next.insert(arriving, leaving);
        }
    }
    let mut seen: std::collections::HashSet<Half> = std::collections::HashSet::new();
    let mut out = Vec::new();
    for &h in halves {
        if seen.contains(&h) {
            continue;
        }
        let mut walk = Vec::new();
        let mut at = h;
        while seen.insert(at) {
            walk.push(at);
            at = *next
                .get(&at)
                .ok_or_else(|| BRepError::internal("solid engine: a boundary that ends"))?;
        }
        if at != h {
            return Err(BRepError::internal(
                "solid engine: a boundary that does not close",
            ));
        }
        out.push(walk);
    }
    Ok(out)
}

/// The regions of a face inside its boundary.
pub(super) fn cells(
    imprint: &Imprint,
    side: usize,
    index: usize,
    face: &Face,
) -> Result<Vec<Cell>, BRepError> {
    let fail = |what: &str| BRepError::internal(format!("solid engine: {what}"));
    // The boundary's halves have the face on their left.
    let mut bounds: Vec<Half> = Vec::new();
    for u in &face.uses {
        for &(id, same) in &imprint.of_edge[side][u.edge] {
            let half = (id, same == u.along);
            if !bounds.contains(&half) {
                bounds.push(half);
            }
        }
    }
    let mut ids: Vec<usize> = bounds.iter().map(|h| h.0).collect();
    ids.extend(&imprint.on_face[side][index]);
    ids.sort_unstable();
    ids.dedup();
    let vertex_of = |p: Point3| {
        imprint
            .vertices
            .iter()
            .position(|v| v.distance_to(p) <= TOL)
            .ok_or_else(|| fail("a pole without a vertex"))
    };
    let poles: Vec<usize> = face
        .poles
        .iter()
        .map(|&p| vertex_of(p))
        .collect::<Result<_, _>>()?;
    if ids.is_empty() {
        return Ok(vec![Cell {
            halves: Vec::new(),
            poles,
            points: any_points(face)?,
        }]);
    }

    let edges: Vec<Edge> = ids
        .iter()
        .map(|&i| imprint.pieces[i].edge.clone())
        .collect();
    let ends: Vec<[usize; 2]> = ids.iter().map(|&i| imprint.pieces[i].ends).collect();
    let sheet = Sheet::new(face.sheet.surface.clone(), face.sheet.flip, edges);
    let refs: Vec<&Edge> = sheet.edges.iter().collect();
    let star = Star {
        sheet: &sheet,
        vertices: &imprint.vertices,
    };
    let halves: Vec<Half> = (0..ids.len())
        .flat_map(|k| [(k, true), (k, false)])
        .collect();
    let walks = walks(&star, &refs, &ends, &halves)?;
    let mut walk_of = vec![[0usize; 2]; ids.len()];
    for (w, walk) in walks.iter().enumerate() {
        for &(e, fwd) in walk {
            walk_of[e][usize::from(fwd)] = w;
        }
    }
    let mut region: Vec<usize> = (0..walks.len()).collect();

    // Separate parts of the arrangement, by their vertices.
    let mut part: Vec<usize> = (0..imprint.vertices.len()).collect();
    for e in &ends {
        let (a, b) = (find(&mut part, e[0]), find(&mut part, e[1]));
        part[a] = b;
    }
    let mut parts: Vec<usize> = ends.iter().map(|e| find(&mut part, e[0])).collect();
    // The two sides of a crossing: the one a path comes from is on the left of the forward
    // half when it comes from the left.
    let joined = |region: &mut Vec<usize>, path: &[super::sheet::Crossing]| {
        for w in path.windows(2) {
            let a = walk_of[w[0].edge][usize::from(!w[0].from_left)];
            let b = walk_of[w[1].edge][usize::from(w[1].from_left)];
            let (a, b) = (find(region, a), find(region, b));
            region[a] = b;
        }
    };
    while let Some(other) = parts.iter().copied().find(|&p| p != parts[0]) {
        let base = parts[0];
        let mut path = None;
        'search: for f in [0.437, 0.291, 0.713, 0.119] {
            for e in (0..ids.len()).filter(|&e| parts[e] == base) {
                let on = OnEdge {
                    edge: e,
                    t: sheet.edges[e].part(f),
                };
                path = sheet.reach(sheet.edges[e].at(on.t), Some(on), &|k| parts[k] == other);
                if path.is_some() {
                    break 'search;
                }
            }
        }
        let path = path.ok_or_else(|| fail("two parts of a face could not be joined"))?;
        joined(&mut region, &path);
        for p in &mut parts {
            if *p == other {
                *p = base;
            }
        }
    }
    // On a surface closed both ways a region can reach round it.
    let surface = &sheet.surface;
    use cw_math::eval::SurfaceEvaluator;
    if surface.period_u().is_some() && surface.period_v().is_some() {
        for along_u in [true, false] {
            let mut path = [0.437, 0.291, 0.713, 0.119, 0.561, 0.877]
                .into_iter()
                .find_map(|f| sheet.round(f, along_u))
                .ok_or_else(|| fail("a face could not be walked round"))?;
            // The line closes: its last crossing goes on to its first.
            path.extend(path.first().copied());
            joined(&mut region, &path);
        }
    }
    let mut pole_region = Vec::new();
    for &v in &poles {
        if ends.iter().any(|e| e.contains(&v)) {
            continue;
        }
        let path = sheet
            .reach(imprint.vertices[v], None, &|_| true)
            .ok_or_else(|| fail("a pole could not be placed"))?;
        let c = path[0];
        let w = walk_of[c.edge][usize::from(c.from_left)];
        pole_region.push((v, find(&mut region, w)));
    }

    // Inside or outside the face: by its boundary, then across the dividing pieces.
    let of = |region: &mut Vec<usize>, h: Half| find(region, walk_of[h.0][usize::from(h.1)]);
    let mut inside: Vec<Option<bool>> = vec![None; walks.len()];
    let local = |id: usize| ids.binary_search(&id).unwrap_or(0);
    if bounds.is_empty() {
        inside.fill(Some(true));
    }
    for &(id, fwd) in &bounds {
        let mut mark = |h: Half, value: bool| -> Result<(), BRepError> {
            let r = of(&mut region, h);
            if inside[r].is_some_and(|v| v != value) {
                return Err(fail("a region both inside and outside its face"));
            }
            inside[r] = Some(value);
            Ok(())
        };
        mark((local(id), fwd), true)?;
        if !bounds.contains(&(id, !fwd)) {
            mark((local(id), !fwd), false)?;
        }
    }
    loop {
        let mut moved = false;
        for (e, &id) in ids.iter().enumerate() {
            if bounds.iter().any(|b| b.0 == id) {
                continue;
            }
            let (a, b) = (of(&mut region, (e, true)), of(&mut region, (e, false)));
            match (inside[a], inside[b]) {
                (Some(v), None) => (inside[b], moved) = (Some(v), true),
                (None, Some(v)) => (inside[a], moved) = (Some(v), true),
                (Some(v), Some(w)) if v != w => {
                    return Err(fail("a piece that leaves its face"));
                }
                _ => {}
            }
        }
        if !moved {
            break;
        }
    }

    let mut out = Vec::new();
    for (r, within) in inside.iter().enumerate() {
        if find(&mut region, r) != r || *within != Some(true) {
            continue;
        }
        let own: Vec<Half> = walks
            .iter()
            .enumerate()
            .filter(|&(w, _)| find(&mut region.clone(), w) == r)
            .flat_map(|(_, walk)| walk.iter().copied())
            .collect();
        out.push(Cell {
            points: inner_points(&sheet, &own)?,
            halves: own.iter().map(|&(e, f)| (ids[e], f)).collect(),
            poles: pole_region
                .iter()
                .filter(|p| p.1 == r)
                .map(|p| p.0)
                .collect(),
        });
    }
    Ok(out)
}

/// Points of a face without edges.
fn any_points(face: &Face) -> Result<Vec<Point3>, BRepError> {
    use cw_math::eval::SurfaceEvaluator;
    let s = &face.sheet.surface;
    let at = |r: Interval, f: f64| r.start + f * r.length();
    let points: Vec<Point3> = [(0.371, 0.371), (0.613, 0.187), (0.229, 0.804)]
        .into_iter()
        .filter_map(|(f, g)| {
            let uv = cw_math::Point2::new(at(s.u_range(), f), at(s.v_range(), g));
            s.point_at(uv).ok()
        })
        .collect();
    if points.is_empty() {
        return Err(BRepError::internal(
            "solid engine: a surface that does not evaluate",
        ));
    }
    Ok(points)
}

/// Points of the region on the left of `halves`, each as far aside from the middle of an
/// edge as no other edge comes nearer.
fn inner_points(sheet: &Sheet, halves: &[Half]) -> Result<Vec<Point3>, BRepError> {
    let mut found: Vec<(Point3, f64)> = Vec::new();
    for &(e, fwd) in halves {
        let edge = &sheet.edges[e];
        for f in [0.5, 0.21, 0.83] {
            let t = edge.part(f);
            let p = edge.at(t);
            let aside = sheet.normal(p).cross(edge.tangent(t)) * if fwd { 1.0 } else { -1.0 };
            let mut h = 0.47 * edge.length();
            for _ in 0..40 {
                if h < 1e-7 {
                    break;
                }
                if let Some(q) = clear(sheet, p, aside, h) {
                    found.push(q);
                    break;
                }
                h *= 0.6;
            }
        }
    }
    if found.is_empty() {
        return Err(BRepError::internal(
            "solid engine: a region too thin to tell",
        ));
    }
    found.sort_by(|a, b| b.1.total_cmp(&a.1));
    Ok(found.into_iter().map(|f| f.0).collect())
}

/// The point of the surface `h` aside of the point `p` of an edge and its distance from
/// every edge, when no other edge lies between: at every scale down to the tolerance the
/// step keeps clear of all edges by nearly its own length.
fn clear(sheet: &Sheet, p: Point3, aside: Vector3, h: f64) -> Option<(Point3, f64)> {
    let at = |h: f64| -> Option<(Point3, f64)> {
        let q = onto(sheet, p + aside * h)?;
        let d = sheet.nearest(q)?.2;
        // Nor at a cone's apex, which has no normal.
        if sheet
            .apex()
            .is_some_and(|tip| tip.distance_to(q) <= 0.01 * h)
        {
            return None;
        }
        (q.distance_to(p + aside * h) <= 0.3 * h && d >= 0.98 * q.distance_to(p)).then_some((q, d))
    };
    let far = at(h)?;
    let mut s = 0.2 * h;
    while s > TOL {
        at(s)?;
        s *= 0.2;
    }
    Some(far)
}

/// The point of the surface near `p`.
fn onto(sheet: &Sheet, p: Point3) -> Option<Point3> {
    let mut p = p;
    for _ in 0..20 {
        let o = sheet.surface.offset_of(p)?;
        if o.beyond > TOL {
            return None;
        }
        p -= o.normal * o.distance;
        if o.distance.abs() <= 1e-12 {
            break;
        }
    }
    Some(p)
}
