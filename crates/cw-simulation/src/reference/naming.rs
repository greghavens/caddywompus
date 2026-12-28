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
    pub next: u64,
    pub entries: Vec<Entry>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Entry {
    pub id: u64,
    pub kind: EntityKind,
    pub absolute: u64,
    pub relative: u64,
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

fn signatures(body: &BRepBody, origin: Point3) -> Vec<(EntityKind, u64)> {
    let point =
        |p: Point3| digest([p.x - origin.x, p.y - origin.y, p.z - origin.z].map(coordinate));
    let parts = body.topology().parts();
    let vertices: Vec<_> = parts.vertices.iter().map(|v| point(v.point)).collect();
    let edges: Vec<_> = parts
        .edges
        .iter()
        .map(|e| {
            let mut endpoints = [
                vertices[e.start.index() as usize],
                vertices[e.end.index() as usize],
            ];
            endpoints.sort_unstable();
            let mut samples = Vec::new();
            if let (Some(curve), Some(range)) = (&e.curve, e.parameter_range()) {
                for t in [0.25, 0.5, 0.75] {
                    if let Ok(sample) = curve.evaluate(range.start + t * range.length(), 0) {
                        samples.push(point(sample.point));
                    }
                }
            }
            samples.sort_unstable();
            let kind = e
                .curve
                .as_ref()
                .map_or(u64::MAX, |curve| curve.curve_type() as u64);
            digest([kind].into_iter().chain(endpoints).chain(samples))
        })
        .collect();
    let faces = body.faces().into_iter().map(|handle| {
        let face = body.face(handle).expect("live face handle");
        let slot = body.face_slot(handle).expect("live face slot");
        let mut boundary: Vec<_> = body
            .topology()
            .face_edges(slot)
            .into_iter()
            .map(|e| edges[e.index() as usize])
            .collect();
        boundary.sort_unstable();
        let surface = &face.surface;
        let mut data = vec![
            surface.surface_type() as u64,
            u64::from(face.reversed),
            boundary.len() as u64,
        ];
        data.extend(boundary);
        if let cw_geom::Surface::Plane(plane) = surface {
            let n = plane.normal();
            data.extend([n.x, n.y, n.z].map(coordinate));
        } else {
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
        (EntityKind::Face, digest(data))
    });
    faces
        .chain(edges.iter().copied().map(|h| (EntityKind::Edge, h)))
        .chain(vertices.into_iter().map(|h| (EntityKind::Vertex, h)))
        .collect()
}

impl Names {
    pub fn rebuild(
        body: &BRepBody,
        previous: Option<&Self>,
        revision_changed: bool,
    ) -> Option<Self> {
        let absolute = signatures(body, Point3::new(0., 0., 0.));
        let relative = signatures(body, body.bounding_box().min);
        let mut entries: Vec<_> = absolute
            .into_iter()
            .zip(relative)
            .map(|((kind, absolute), (_, relative))| Entry {
                id: 0,
                kind,
                absolute,
                relative,
            })
            .collect();

        // Version 4 assigned sequential IDs and lacked a correspondence table.
        // Preserve them only for an unchanged revision. Otherwise reserve the
        // entire old index space so a stale selection cannot come back to life.
        let mut next = if revision_changed { 1u64 << 32 } else { 1 };
        if let Some(old) = previous {
            next = old.next;
            if !revision_changed
                && old.entries.len() == entries.len()
                && old.entries.iter().zip(&entries).all(|(a, b)| {
                    (a.kind, a.absolute, a.relative) == (b.kind, b.absolute, b.relative)
                })
            {
                return Some(old.clone());
            }

            // A relative match is safe only when the entire solid translates
            // together. A cut moving the minimum corner must not shift a support.
            let relative_keys = |items: &[Entry]| {
                let mut keys: Vec<_> = items.iter().map(|e| (e.kind, e.relative)).collect();
                keys.sort_unstable();
                keys
            };
            let translated = relative_keys(&old.entries) == relative_keys(&entries);
            let key = |e: &Entry| (e.kind, if translated { e.relative } else { e.absolute });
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
        Some(Self { next, entries })
    }
}
