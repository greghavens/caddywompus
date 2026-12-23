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
    /// The order record of each vertex.
    data: BTreeMap<E, UvOrderData>,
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

/// Inserts `(key, e)` after every entry whose key is not greater than `key`.
fn multimap_insert<E>(list: &mut Vec<(f64, E)>, key: f64, e: E) {
    let at = list
        .iter()
        .position(|(k, _)| *k > key)
        .unwrap_or(list.len());
    list.insert(at, (key, e));
}

/// The rank and the bounding ranks of each entry of a sorted list. The right rank is the
/// entry's own rank and the left rank is that minus the run length plus one, because the
/// run search compares each entry with itself.
fn ranks<E: Copy>(list: &[(f64, E)]) -> Vec<(E, i32, i32, i32)> {
    let mut out = Vec::with_capacity(list.len());
    for (i, &(key, e)) in list.iter().enumerate() {
        let rank = i as i32 + 1;
        let run = list.iter().filter(|(k, _)| *k == key).count() as i32;
        let at = run - 1;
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

    /// Works out the orders of every vertex of `face` unless they are worked out already.
    fn compute_face<K: UvKernel<Entity = E>>(&mut self, kernel: &K, face: E) {
        let cache = self.cache(kernel, face);
        if !cache.needs_orders() {
            return;
        }
        let n = cache.vertices.len() as i32;
        for i in 0..cache.vertices.len() {
            let v = cache.vertices[i];
            let (pu, pv) = kernel.vertex_param_on_face(v, face).unwrap_or((0.0, 0.0));
            multimap_insert(&mut cache.by_u, pu, v);
            multimap_insert(&mut cache.by_v, pv, v);
            cache.data.insert(
                v,
                UvOrderData {
                    order: n,
                    ..UvOrderData::default()
                },
            );
        }
        for (v, rank, left, right) in ranks(&cache.by_u) {
            let d = cache.data.entry(v).or_default();
            d.u = rank;
            d.u_left = left;
            d.u_right = right;
        }
        for (v, rank, left, right) in ranks(&cache.by_v) {
            let d = cache.data.entry(v).or_default();
            d.v = rank;
            d.v_left = left;
            d.v_right = right;
        }
    }

    /// Fills `out` with how `face`'s parameter directions run at `vertex`. A vertex that is
    /// not one of the face's vertices leaves `out` as it is.
    pub fn compute_uv_data_for_vertex<K: UvKernel<Entity = E>>(
        &mut self,
        kernel: &K,
        vertex: E,
        face: E,
        out: &mut UvOrderData,
    ) {
        if !self.cache(kernel, face).data.contains_key(&vertex) {
            return;
        }
        self.compute_face(kernel, face);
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
        c.compute_uv_data_for_vertex(&k, 3, 100, &mut out);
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
        c.compute_uv_data_for_vertex(&k, 77, 100, &mut out);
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
        c.compute_uv_data_for_vertex(&k, 2, 1, &mut out);
        // u list: 1(0),2(0),4(0),3(1): vertex 2 is rank 2 in a run of three.
        assert_eq!((out.order, out.u, out.u_left, out.u_right), (4, 2, 0, 2));
        // v list: 1(0),2(0),3(1),4(1): rank 2 in a run of two.
        assert_eq!((out.v, out.v_left, out.v_right), (2, 1, 2));
    }

    #[test]
    fn orders_are_worked_out_once_per_face() {
        let k = square();
        let mut c = FaceUvDataComputer::new();
        let mut a = UvOrderData::default();
        let mut b = UvOrderData::default();
        c.compute_uv_data_for_vertex(&k, 1, 1, &mut a);
        c.compute_uv_data_for_vertex(&k, 1, 1, &mut b);
        assert_eq!(a, b);
        assert_eq!(c.faces[&1].by_u.len(), 4);
    }
}
