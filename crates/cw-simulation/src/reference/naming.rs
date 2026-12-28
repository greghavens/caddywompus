//! Persistent selection identities for design-backed study geometry.
//! Stored in B-rep iteration order, independent of the IDs handed to studies.

use super::EntityKind;
use cw_brep::BRepBody;
use cw_math::{
    Point2, Point3,
    eval::{CurveEvaluator, SurfaceEvaluator},
};
use std::collections::BTreeMap;

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Names {
    pub geometry: u64,
    pub next: u64,
    pub entries: Vec<Entry>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Entry {
    pub id: u64,
    pub kind: EntityKind,
    pub absolute: u64,
    pub incidence: u64,
}

fn digest(values: impl IntoIterator<Item = u64>) -> u64 {
    values
        .into_iter()
        .flat_map(u64::to_le_bytes)
        .fold(0xcbf2_9ce4_8422_2325, |h, b| {
            (h ^ u64::from(b)).wrapping_mul(0x100_0000_01b3)
        })
}

// Round off sub-tolerance noise introduced by occurrence placement in cm.
fn coordinate(x: f64) -> u64 {
    ((x * 1e8).round() + 0.).to_bits()
}

// A rigid body operation preserves the kernel's edge and vertex handles,
// but can swap two geometric positions. Match by incidence only when the
// *entire* directed, typed topology agrees. Face iteration order is irrelevant.
fn incidence(body: &BRepBody) -> Vec<u64> {
    let parts = body.topology().parts();
    let mut adjacent = vec![Vec::new(); parts.edges.len()];
    let mut vertices = vec![Vec::new(); parts.vertices.len()];
    let mut out = Vec::new();
    for handle in body.faces() {
        let face = body.face(handle).expect("live face handle");
        let mut loops = Vec::new();
        for &l in &face.loops {
            let mut trim = Vec::new();
            for &c in body.topology().loop_coedges(l) {
                let co = &parts.coedges[c.index() as usize];
                trim.push(u64::from(co.edge.index()) * 2 + u64::from(co.forward));
            }
            trim.sort_unstable();
            loops.push(digest(trim));
        }
        loops.sort_unstable();
        let face_id = digest(
            [
                face.surface.surface_type() as u64,
                u64::from(face.reversed),
                u64::from(body.is_param_reversed(handle)),
            ]
            .into_iter()
            .chain(loops),
        );
        for &l in &face.loops {
            for &c in body.topology().loop_coedges(l) {
                let co = &parts.coedges[c.index() as usize];
                adjacent[co.edge.index() as usize].push(face_id);
            }
        }
        out.push(face_id);
    }
    for (i, (e, mut faces)) in parts.edges.iter().zip(adjacent).enumerate() {
        faces.sort_unstable();
        let a = u64::from(e.start.index());
        let b = u64::from(e.end.index());
        let kind = e.curve.as_ref().map_or(u64::MAX, |c| c.curve_type() as u64);
        let edge = digest(
            [i as u64, a, b, kind, u64::from(e.reversed)]
                .into_iter()
                .chain(faces),
        );
        vertices[a as usize].push(digest([edge, 0]));
        vertices[b as usize].push(digest([edge, 1]));
        out.push(edge);
    }
    out.extend(
        vertices
            .into_iter()
            .enumerate()
            .map(|(i, edges)| digest(std::iter::once(i as u64).chain(edges))),
    );
    out
}

fn signatures(body: &BRepBody) -> Vec<(EntityKind, u64)> {
    let point = |p: Point3| digest([p.x, p.y, p.z].map(coordinate));
    let parts = body.topology().parts();
    let vertices: Vec<_> = parts.vertices.iter().map(|v| point(v.point)).collect();
    let mut directions = Vec::new();
    let edges: Vec<_> = parts
        .edges
        .iter()
        .map(|e| {
            let mut endpoints = [
                vertices[e.start.index() as usize],
                vertices[e.end.index() as usize],
            ];
            let start = endpoints[0];
            endpoints.sort_unstable();
            let mut samples = Vec::new();
            if let (Some(curve), Some(range)) = (&e.curve, e.parameter_range()) {
                for t in [0.25, 0.5, 0.75] {
                    if let Ok(sample) = curve.evaluate(range.start + t * range.length(), 0) {
                        samples.push(point(sample.point));
                    }
                }
            }
            // The start vertex distinguishes the two senses of an open
            // edge. Closed trims need a sample along the directed arc.
            if e.reversed {
                samples.reverse();
            }
            directions.push((start, samples.first().copied(), samples.last().copied()));
            samples.sort_unstable();
            let kind = e
                .curve
                .as_ref()
                .map_or(u64::MAX, |curve| curve.curve_type() as u64);
            digest([kind].into_iter().chain(endpoints).chain(samples))
        })
        .collect();

    let mut adjacent = vec![Vec::new(); edges.len()];
    let mut faces = Vec::new();
    for handle in body.faces() {
        let face = body.face(handle).expect("live face handle");
        let surface = &face.surface;
        let mut boundary = Vec::new();
        let mut neighbours = vec![
            surface.surface_type() as u64,
            u64::from(face.reversed),
            u64::from(body.is_param_reversed(handle)),
        ];
        if let cw_geom::Surface::Plane(p) = surface {
            let n = p.normal();
            neighbours.extend([n.x, n.y, n.z].map(coordinate));
        }
        let side = digest(neighbours);
        for &l in &face.loops {
            let mut trim = Vec::new();
            for &c in body.topology().loop_coedges(l) {
                let co = &parts.coedges[c.index() as usize];
                let idx = co.edge.index() as usize;
                let e = &parts.edges[idx];
                adjacent[idx].push(side);
                let (start, a, b) = directions[idx];
                let from = if co.forward {
                    start
                } else {
                    vertices[e.end.index() as usize]
                };
                let sample = if co.forward { a } else { b };
                trim.push(digest([edges[idx], from, sample.unwrap_or(from)]));
            }
            // Drilling a new interior loop preserves the surrounding planar face.
            if matches!(surface, cw_geom::Surface::Plane(_))
                && face.loops.len() > 1
                && cw_topology::loops::loop_type(body.topology(), l) == cw_topology::LoopType::Hole
            {
                continue;
            }
            trim.sort_unstable();
            boundary.push(digest(trim));
        }
        boundary.sort_unstable();
        let mut data = vec![side, boundary.len() as u64];
        data.extend(boundary);
        if !matches!(surface, cw_geom::Surface::Plane(_)) {
            // Full spheres and tori have no boundary. Curved faces can
            // also share the same trim while differing in their interior.
            let at = |r: cw_math::Interval, t| {
                if r.is_bounded() {
                    r.start + t * r.length()
                } else {
                    t
                }
            };
            for (u, v) in [(0.25, 0.25), (0.5, 0.75), (0.75, 0.5)] {
                let uv = Point2::new(at(surface.u_range(), u), at(surface.v_range(), v));
                if let Ok(p) = surface.evaluate(uv, 0) {
                    data.push(point(p.point));
                }
            }
        }

        faces.push((EntityKind::Face, digest(data)));
    }
    // A coincident edge or vertex on the opposite side of a resized
    // solid does not inherit the original support.
    let mut vertex_sides = vec![Vec::new(); vertices.len()];
    for ((hash, e), mut sides) in edges.into_iter().zip(&parts.edges).zip(adjacent) {
        sides.sort_unstable();
        let side = digest(sides);
        for v in [e.start, e.end] {
            vertex_sides[v.index() as usize].push(side);
        }
        faces.push((EntityKind::Edge, digest([hash, side])));
    }
    for (hash, mut sides) in vertices.into_iter().zip(vertex_sides) {
        sides.sort_unstable();
        faces.push((EntityKind::Vertex, digest([hash, digest(sides)])));
    }
    faces
}

impl Names {
    /// The serializer and the selection table can visit the same faces in
    /// different orders. Undo must agree on both before reusing IDs by slot.
    pub fn undo_key(&self) -> u64 {
        digest(
            std::iter::once(self.geometry).chain(
                self.entries
                    .iter()
                    .flat_map(|e| [e.kind as u64, e.absolute, e.incidence]),
            ),
        )
    }

    pub fn rebuild(
        body: &BRepBody,
        geometry: u64,
        previous: Option<&Self>,
        revision_changed: bool,
    ) -> Option<Self> {
        let absolute = signatures(body);
        let incidence = incidence(body);
        let mut entries: Vec<_> = absolute
            .into_iter()
            .zip(incidence)
            .map(|((kind, absolute), incidence)| Entry {
                id: 0,
                kind,
                absolute,
                incidence,
            })
            .collect();

        // Version 4 assigned sequential IDs and lacked a correspondence table.
        // Preserve them only for an unchanged revision. Otherwise reserve the
        // entire old index space so a stale selection cannot come back to life.
        let mut next = if revision_changed { 1u64 << 32 } else { 1 };
        if let Some(old) = previous {
            next = old.next;
            if geometry == old.geometry
                && old.entries.len() == entries.len()
                && old.entries.iter().zip(&entries).all(|(a, b)| {
                    (a.kind, a.absolute, a.incidence) == (b.kind, b.absolute, b.incidence)
                })
            {
                return Some(old.clone());
            }

            // A cut or split can renumber handles. Once incidence changes,
            // only uniquely surviving geometry may keep its ID.
            let incidence_keys = |items: &[Entry]| {
                let mut keys: Vec<_> = items.iter().map(|e| (e.kind, e.incidence)).collect();
                keys.sort_unstable();
                keys
            };
            let intact = incidence_keys(&old.entries) == incidence_keys(&entries);
            // Multiple closed faces without a boundary can have identical
            // incidence. Resolve ties only when the geometry is also unique.
            let mut multiplicity = BTreeMap::new();
            if intact {
                for e in &entries {
                    *multiplicity.entry((e.kind, e.incidence)).or_insert(0usize) += 1;
                }
            }
            let key = |e: &Entry| {
                if intact {
                    (
                        e.kind,
                        e.incidence,
                        (multiplicity[&(e.kind, e.incidence)] > 1).then_some(e.absolute),
                    )
                } else {
                    (e.kind, 0, Some(e.absolute))
                }
            };
            let mut matches = BTreeMap::new();
            for e in &old.entries {
                matches
                    .entry(key(e))
                    .and_modify(|id| *id = None)
                    .or_insert(Some(e.id));
            }
            let mut seen = BTreeMap::new();
            for e in &entries {
                *seen.entry(key(e)).or_insert(0usize) += 1;
            }
            for e in &mut entries {
                if seen[&key(e)] == 1
                    && let Some(Some(id)) = matches.get(&key(e))
                {
                    e.id = *id;
                }
            }
        }
        for e in &mut entries {
            if e.id == 0 {
                e.id = next;
                next = next.checked_add(1)?;
            }
        }
        Some(Self {
            geometry,
            next,
            entries,
        })
    }
}
