//! How a face's parameter directions run at its vertices: the per-face orders a vertex
//! recipe stores for every non-planar face around the vertex.
//!
//! For each face the computer keeps the face's vertices, two lists of them sorted by their
//! u and by their v parameter on the face's surface, and one order record per vertex. A
//! vertex's u order is its rank (from 1) in the u list; its left and right u orders are
//! the ranks that bound the run of vertices with the same u. The order field holds the
//! number of the face's vertices. The v orders are made the same way.

use std::collections::BTreeMap;

use crate::recipe_data::UvOrderData;

/// The model queries the parameter-direction computer uses.
pub trait UvKernel {
    /// A face or vertex of the model.
    type Entity: Copy + Ord + std::fmt::Debug;

    /// The vertices of a face, in the kernel's order.
    fn face_vertices(&self, face: Self::Entity) -> Vec<Self::Entity>;
    /// The (u, v) parameters of a vertex's point on a face's surface, when the surface
    /// can give them.
    fn vertex_param_on_face(&self, vertex: Self::Entity, face: Self::Entity) -> Option<(f64, f64)>;
}

/// What the computer keeps for one face.
#[derive(Clone, Debug)]
struct FaceUvCache<E> {
    /// The face's vertices.
    vertices: Vec<E>,
    /// The vertices sorted by u: equal keys keep the order they were added in.
    by_u: Vec<(f64, E)>,
    /// The vertices sorted by v, the same way.
    by_v: Vec<(f64, E)>,
    /// The vertices sorted by u with keys closer than [`UV_TOLERANCE`] counted equal.
    /// These lists are added to on every tolerant computation.
    by_u_tolerant: Vec<(f64, E)>,
    /// The vertices sorted by v the tolerant way.
    by_v_tolerant: Vec<(f64, E)>,
    /// The order record of each vertex.
    data: BTreeMap<E, UvOrderData>,
}

/// How close two parameters must be for the tolerant computation to count them equal.
pub const UV_TOLERANCE: f64 = 1e-12;

/// The exact order of parameters.
fn exact_less(a: f64, b: f64) -> bool {
    a < b
}

/// The tolerant order: `a` comes before `b` when it is smaller by at least
/// [`UV_TOLERANCE`].
fn tolerant_less(a: f64, b: f64) -> bool {
    (a - b).abs() >= UV_TOLERANCE && a < b
}

impl<E: Copy + Ord> FaceUvCache<E> {
    fn new(vertices: Vec<E>) -> Self {
        let mut data = BTreeMap::new();
        for &v in &vertices {
            data.entry(v).or_insert_with(UvOrderData::default);
        }
        Self {
            vertices,
            by_u: Vec::new(),
            by_v: Vec::new(),
            by_u_tolerant: Vec::new(),
            by_v_tolerant: Vec::new(),
            data,
        }
    }

    /// Whether the orders still have to be worked out: a record with order 0 or a negative
    /// u or v order.
    fn needs_orders(&self) -> bool {
        self.data
            .values()
            .next()
            .is_some_and(|d| d.order == 0 || d.u < 0 || d.v < 0)
    }
}

/// Inserts `(key, e)` after every entry that `key` does not come before.
fn multimap_insert<E>(list: &mut Vec<(f64, E)>, key: f64, e: E, less: fn(f64, f64) -> bool) {
    let at = list
        .iter()
        .position(|(k, _)| less(key, *k))
        .unwrap_or(list.len());
    list.insert(at, (key, e));
}

/// The rank and the bounding ranks of each entry of a sorted list. The run of an entry is
/// the entries neither before nor after its key. The run search compares each entry with
/// itself, so the left rank is the rank minus the run length plus one and the right rank
/// is the rank itself.
fn ranks<E: Copy>(list: &[(f64, E)], less: fn(f64, f64) -> bool) -> Vec<(E, i32, i32, i32)> {
    let mut out = Vec::with_capacity(list.len());
    for (i, &(key, e)) in list.iter().enumerate() {
        let rank = i as i32 + 1;
        let lower = list
            .iter()
            .position(|(k, _)| !less(*k, key))
            .unwrap_or(list.len());
        let upper = list
            .iter()
            .position(|(k, _)| less(key, *k))
            .unwrap_or(list.len());
        let run = upper.saturating_sub(lower) as i32;
        let at = (run - 1).max(0);
        let left = rank - at;
        out.push((e, rank, left, left - 1 + run));
    }
    out
}

/// Works out and caches the parameter-direction orders of faces.
#[derive(Clone, Debug)]
pub struct FaceUvDataComputer<E> {
    faces: BTreeMap<E, FaceUvCache<E>>,
}

impl<E: Copy + Ord> Default for FaceUvDataComputer<E> {
    fn default() -> Self {
        Self {
            faces: BTreeMap::new(),
        }
    }
}

impl<E: Copy + Ord + std::fmt::Debug> FaceUvDataComputer<E> {
    /// A computer with nothing cached.
    pub fn new() -> Self {
        Self::default()
    }

    fn cache<K: UvKernel<Entity = E>>(&mut self, kernel: &K, face: E) -> &mut FaceUvCache<E> {
        self.faces
            .entry(face)
            .or_insert_with(|| FaceUvCache::new(kernel.face_vertices(face)))
    }

    /// Works out the exact orders of every vertex of `face` unless they are worked out
    /// already. Each record gets the face's vertex count as its order.
    fn compute_face<K: UvKernel<Entity = E>>(&mut self, kernel: &K, face: E) {
        let cache = self.cache(kernel, face);
        if !cache.needs_orders() {
            return;
        }
        let n = cache.vertices.len() as i32;
        for i in 0..cache.vertices.len() {
            let v = cache.vertices[i];
            let (pu, pv) = kernel.vertex_param_on_face(v, face).unwrap_or((0.0, 0.0));
            multimap_insert(&mut cache.by_u, pu, v, exact_less);
            multimap_insert(&mut cache.by_v, pv, v, exact_less);
            cache.data.insert(
                v,
                UvOrderData {
                    order: n,
                    ..UvOrderData::default()
                },
            );
        }
        let (u, v) = (
            ranks(&cache.by_u, exact_less),
            ranks(&cache.by_v, exact_less),
        );
        Self::store(cache, u, v);
    }

    /// Works out the tolerant orders of every vertex of `face` unless they are worked out
    /// already. A record already present keeps its order field, so records made with the
    /// face keep order 0 and the next tolerant computation runs again, adding the
    /// vertices to the tolerant lists once more.
    fn compute_face_tolerant<K: UvKernel<Entity = E>>(&mut self, kernel: &K, face: E) {
        let cache = self.cache(kernel, face);
        if !cache.needs_orders() {
            return;
        }
        let n = cache.vertices.len() as i32;
        for i in 0..cache.vertices.len() {
            let v = cache.vertices[i];
            let (pu, pv) = kernel.vertex_param_on_face(v, face).unwrap_or((0.0, 0.0));
            multimap_insert(&mut cache.by_u_tolerant, pu, v, tolerant_less);
            multimap_insert(&mut cache.by_v_tolerant, pv, v, tolerant_less);
            cache.data.entry(v).or_insert(UvOrderData {
                order: n,
                ..UvOrderData::default()
            });
        }
        let u = ranks(&cache.by_u_tolerant, tolerant_less);
        let v = ranks(&cache.by_v_tolerant, tolerant_less);
        Self::store(cache, u, v);
    }

    fn store(cache: &mut FaceUvCache<E>, u: Vec<(E, i32, i32, i32)>, v: Vec<(E, i32, i32, i32)>) {
        for (e, rank, left, right) in u {
            let d = cache.data.entry(e).or_default();
            d.u = rank;
            d.u_left = left;
            d.u_right = right;
        }
        for (e, rank, left, right) in v {
            let d = cache.data.entry(e).or_default();
            d.v = rank;
            d.v_left = left;
            d.v_right = right;
        }
    }

    /// Fills `out` with how `face`'s parameter directions run at `vertex`, the tolerant
    /// way when `tolerant` is set. A vertex that is not one of the face's vertices leaves
    /// `out` as it is.
    pub fn compute_uv_data_for_vertex<K: UvKernel<Entity = E>>(
        &mut self,
        kernel: &K,
        vertex: E,
        face: E,
        out: &mut UvOrderData,
        tolerant: bool,
    ) {
        if !self.cache(kernel, face).data.contains_key(&vertex) {
            return;
        }
        if tolerant {
            self.compute_face_tolerant(kernel, face);
        } else {
            self.compute_face(kernel, face);
        }
        if let Some(d) = self.faces.get(&face).and_then(|c| c.data.get(&vertex)) {
            *out = *d;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Square {
        params: BTreeMap<u32, (f64, f64)>,
    }

    impl UvKernel for Square {
        type Entity = u32;
        fn face_vertices(&self, _face: u32) -> Vec<u32> {
            self.params.keys().copied().collect()
        }
        fn vertex_param_on_face(&self, v: u32, _face: u32) -> Option<(f64, f64)> {
            self.params.get(&v).copied()
        }
    }

    fn square() -> Square {
        Square {
            params: BTreeMap::from([
                (1, (0.0, 0.0)),
                (2, (1.0, 0.0)),
                (3, (1.0, 1.0)),
                (4, (0.0, 1.0)),
            ]),
        }
    }

    #[test]
    fn orders_rank_vertices_by_u_and_v() {
        let k = square();
        let mut c = FaceUvDataComputer::new();
        let mut out = UvOrderData::default();
        c.compute_uv_data_for_vertex(&k, 3, 100, &mut out, false);
        // u list: 1(0),4(0),2(1),3(1); vertex 3 is rank 4 in a run of two.
        // v list: 1(0),2(0),3(1),4(1); vertex 3 is rank 3 in a run of two.
        assert_eq!(
            out,
            UvOrderData {
                order: 4,
                u: 4,
                u_left: 3,
                u_right: 4,
                v: 3,
                v_left: 2,
                v_right: 3,
            }
        );
    }

    #[test]
    fn a_vertex_off_the_face_leaves_the_record_alone() {
        let k = square();
        let mut c = FaceUvDataComputer::new();
        let mut out = UvOrderData {
            order: 9,
            ..UvOrderData::default()
        };
        c.compute_uv_data_for_vertex(&k, 77, 100, &mut out, false);
        assert_eq!(out.order, 9);
        assert_eq!(out.u, 0);
    }

    #[test]
    fn a_failed_parameter_counts_as_zero_and_runs_keep_insertion_order() {
        let mut k = square();
        k.params.remove(&2);
        // Vertex 2 is still listed but has no parameters: it sits at (0, 0).
        struct Gap(Square);
        impl UvKernel for Gap {
            type Entity = u32;
            fn face_vertices(&self, _f: u32) -> Vec<u32> {
                vec![1, 2, 3, 4]
            }
            fn vertex_param_on_face(&self, v: u32, f: u32) -> Option<(f64, f64)> {
                self.0.vertex_param_on_face(v, f)
            }
        }
        let k = Gap(k);
        let mut c = FaceUvDataComputer::new();
        let mut out = UvOrderData::default();
        c.compute_uv_data_for_vertex(&k, 2, 1, &mut out, false);
        // u list: 1(0),2(0),4(0),3(1): vertex 2 is rank 2 in a run of three.
        assert_eq!((out.order, out.u, out.u_left, out.u_right), (4, 2, 0, 2));
        // v list: 1(0),2(0),3(1),4(1): rank 2 in a run of two.
        assert_eq!((out.v, out.v_left, out.v_right), (2, 1, 2));
    }

    #[test]
    fn tolerant_orders_count_near_keys_equal_and_keep_order_zero() {
        let mut k = square();
        k.params.insert(2, (1e-13, 0.0));
        let mut c = FaceUvDataComputer::new();
        let mut out = UvOrderData::default();
        c.compute_uv_data_for_vertex(&k, 2, 1, &mut out, true);
        // u list: 1(0), 2(1e-13), 4(0) count equal, then 3(1): vertex 2 is rank 2 of a
        // run of three. The record made with the face keeps order 0.
        assert_eq!((out.order, out.u, out.u_left, out.u_right), (0, 2, 0, 2));
        // The exact way, 1e-13 sorts after both zeros and vertex 2 is a run of its own.
        let mut exact = FaceUvDataComputer::new();
        exact.compute_uv_data_for_vertex(&k, 2, 1, &mut out, false);
        assert_eq!((out.order, out.u, out.u_left, out.u_right), (4, 3, 3, 3));
    }

    #[test]
    fn tolerant_lists_grow_on_every_call() {
        let k = square();
        let mut c = FaceUvDataComputer::new();
        let mut out = UvOrderData::default();
        c.compute_uv_data_for_vertex(&k, 1, 1, &mut out, true);
        c.compute_uv_data_for_vertex(&k, 1, 1, &mut out, true);
        assert_eq!(c.faces[&1].by_u_tolerant.len(), 8);
        assert!(c.faces[&1].by_u.is_empty());
    }

    #[test]
    fn orders_are_worked_out_once_per_face() {
        let k = square();
        let mut c = FaceUvDataComputer::new();
        let mut a = UvOrderData::default();
        let mut b = UvOrderData::default();
        c.compute_uv_data_for_vertex(&k, 1, 1, &mut a, false);
        c.compute_uv_data_for_vertex(&k, 1, 1, &mut b, false);
        assert_eq!(a, b);
        assert_eq!(c.faces[&1].by_u.len(), 4);
    }
}
