//! Additive layer stacks. CAM meshes use cm. Slice coordinates and heights are mm.
use super::{
    print_setting_doc::{PrintSetting, TechnologyKind},
    support::Mesh,
};
use crate::error::{CamError, CamResult};
use std::collections::BTreeMap;

/// An oriented chain without a duplicate closing point.
#[derive(Clone, Debug, PartialEq)]
pub struct Contour {
    /// Vertices in order.
    pub points: Vec<[f32; 2]>,
    /// Whether the end joins the start.
    pub closed: bool,
}
impl Contour {
    /// Positive for outer boundaries and negative for holes.
    pub fn signed_area(&self) -> f32 {
        if !self.closed || self.points.len() < 3 {
            return 0.;
        }
        self.points
            .iter()
            .zip(self.points.iter().cycle().skip(1))
            .map(|(a, b)| a[0] * b[1] - a[1] * b[0])
            .sum::<f32>()
            * 0.5
    }
}

/// A horizontal section of a part.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Layer {
    /// Raw polylines.
    pub contours: Vec<Contour>,
    /// Paired exposure endpoints.
    pub hatches: Vec<[[f32; 2]; 2]>,
}

/// Uniform stack indexed in whole layers relative to Z zero.
#[derive(Clone, Debug, PartialEq)]
pub struct SliceStack {
    /// First cutting plane.
    pub first: i32,
    /// Thickness in mm.
    pub height: f32,
    /// Sections including gaps.
    pub layers: Vec<Layer>,
}

type XY = [i32; 2];
type Vertex = [i32; 3];
type Edge = [XY; 2];
fn quant(v: f32) -> CamResult<i32> {
    if !v.is_finite() || v.abs() >= i32::MAX as f32 {
        return Err(CamError::bad_call("slice coordinate out of range"));
    }
    Ok(v.round() as i32)
}
fn cut(t: [Vertex; 3], z: i32) -> Edge {
    let mut edge = [[0; 2]; 2];
    for i in 0..3 {
        let (mut a, mut b) = (t[i], t[(i + 1) % 3]);
        if (a[2] < z) == (b[2] < z) {
            continue;
        }
        let up = a[2] < z;
        if !up {
            std::mem::swap(&mut a, &mut b)
        }
        let ratio = (f64::from(z) - f64::from(a[2])) / (f64::from(b[2]) - f64::from(a[2]));
        edge[usize::from(up)] = std::array::from_fn(|k| {
            (f64::from(a[k]) + (f64::from(b[k]) - f64::from(a[k])) * ratio).round() as i32
        });
    }
    edge
}
fn stitch(edges: Vec<Edge>) -> Vec<Contour> {
    let mut next = BTreeMap::<XY, Vec<XY>>::new();
    let mut balance = BTreeMap::<XY, i64>::new();
    for [a, b] in edges {
        if a == b {
            continue;
        }
        next.entry(a).or_default().push(b);
        *balance.entry(a).or_default() += 1;
        *balance.entry(b).or_default() -= 1;
    }
    let mut starts = balance.into_iter().filter(|(_, n)| *n > 0).map(|(p, _)| p);
    let mut contours = Vec::new();
    while !next.is_empty() {
        let first = starts
            .find(|p| next.contains_key(p))
            .unwrap_or_else(|| *next.first_key_value().unwrap().0);
        let mut p = first;
        let mut points = vec![];
        loop {
            points.push(p.map(|v| v as f32 / 1000.));
            let Some(targets) = next.get_mut(&p) else {
                break;
            };
            let q = targets.pop().unwrap();
            if targets.is_empty() {
                next.remove(&p);
            }
            p = q;
            if p == first {
                break;
            }
        }
        if p != first || points.len() >= 3 {
            contours.push(Contour {
                points,
                closed: p == first,
            });
        }
    }
    contours
}

/// Slice one mesh at an optional manual Z range. Exact plane vertices move up one substep.
pub fn slice(mesh: &Mesh, height: f32, range: Option<[f32; 2]>) -> CamResult<SliceStack> {
    if height <= 0.
        || !height.is_finite()
        || mesh.faces.is_empty()
        || mesh.faces.iter().flatten().any(|&i| i >= mesh.nodes.len())
    {
        return Err(CamError::bad_call("invalid slice mesh or layer height"));
    }
    let [a, b] = range.unwrap_or_else(|| {
        mesh.nodes
            .iter()
            .fold([f32::INFINITY, f32::NEG_INFINITY], |[lo, hi], p| {
                let z = (p.z * 10.) as f32;
                [lo.min(z), hi.max(z)]
            })
    });
    if b < a || !b.is_finite() {
        return Err(CamError::bad_call("invalid slice range"));
    }
    let count = quant(((b - a) / height).ceil().max(1.))?;
    let base = quant((a / height + 0.001).floor())?;
    let first = base
        .checked_add(1)
        .ok_or_else(|| CamError::bad_call("invalid first layer"))?;
    if count > 1_000_000 || base.checked_add(count).is_none() {
        return Err(CamError::bad_call("too many layers"));
    }
    let vertices: Vec<_> = mesh
        .nodes
        .iter()
        .map(|p| {
            let mut z = quant(((p.z * 10.) as f32 - base as f32 * height) * 100. / height)?;
            if z % 100 == 0 {
                z += 1
            }
            Ok([
                quant((p.x * 10.) as f32 * 1000.)?,
                quant((p.y * 10.) as f32 * 1000.)?,
                z,
            ])
        })
        .collect::<CamResult<_>>()?;
    let mut layers = Vec::with_capacity(count as usize);
    let mut spans = Vec::new();
    for face in &mesh.faces {
        let t = face.map(|i| vertices[i]);
        let z = t.map(|v| v[2].div_euclid(100));
        let start = (*z.iter().min().unwrap()).max(0);
        let end = (*z.iter().max().unwrap()).min(count);
        if start < end {
            spans.push((start, end, t))
        }
    }
    spans.sort_unstable_by_key(|s| s.0);
    let mut active = Vec::new();
    let mut pending = spans.into_iter().peekable();
    for batch in (0..count).step_by(64) {
        let limit = (batch + 64).min(count);
        let mut edges = vec![vec![]; (limit - batch) as usize];
        while pending.peek().is_some_and(|s| s.0 < limit) {
            active.push(pending.next().unwrap())
        }
        active.retain(|&(start, end, t)| {
            for i in start.max(batch)..end.min(limit) {
                edges[(i - batch) as usize].push(cut(t, (i + 1) * 100));
            }
            end > limit
        });
        layers.extend(edges.into_iter().map(|e| Layer {
            contours: stitch(e),
            hatches: Vec::new(),
        }));
    }
    Ok(SliceStack {
        first,
        height,
        layers,
    })
}

impl PrintSetting {
    /// Build the automatic stack using the setting's selected thickness.
    pub fn slice_mesh(&self, mesh: &Mesh) -> CamResult<SliceStack> {
        let scale = if self.technology_kind() == Some(TechnologyKind::Fff) {
            1.
        } else {
            0.001
        };
        slice(mesh, (self.layer_thickness() * scale) as f32, None)
    }
}
