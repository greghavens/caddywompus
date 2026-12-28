//! Deterministic print orientations from principal axes and broad planar facets.
//! Input meshes and occurrence transforms use centimetres.
use super::{
    Platform,
    support::{Mesh, overhang_faces},
};
use crate::machine::{attach::Frame, solver::Rigid};
use cw_math::{BoundingBox3, Point3};

/// Relative penalties for support volume, support area, box volume, height and centroid height.
#[derive(serde::Serialize, serde::Deserialize, Debug, Clone, Copy, PartialEq)]
pub struct OrientationSettings {
    /// Distance of the lowest point above the build plate.
    pub lift: f64,
    /// Overhang threshold from downward vertical, radians.
    pub support_angle: f64,
    /// Relative weights in the order documented above.
    pub weights: [f64; 5],
}
impl Default for OrientationSettings {
    fn default() -> Self {
        Self {
            lift: 0.,
            support_angle: std::f64::consts::FRAC_PI_4,
            weights: [1.; 5],
        }
    }
}

/// Measurements in cm, square cm and cubic cm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Metrics {
    /// Estimated support volume, sampling the drop at each overhang's centroid.
    pub support_volume: f64,
    /// Area of supported faces.
    pub support_area: f64,
    /// Volume of the world-aligned box.
    pub bounding_box_volume: f64,
    /// Vertical size.
    pub part_height: f64,
    /// Centroid height above the platform.
    pub center_of_gravity_height: f64,
    /// Weighted normalized penalty. Lower is better.
    pub ranking_value: f64,
}
impl Metrics {
    fn values(self) -> [f64; 5] {
        [
            self.support_volume,
            self.support_area,
            self.bounding_box_volume,
            self.part_height,
            self.center_of_gravity_height,
        ]
    }
}

/// An orientation relative to the occurrence at the time of calculation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OptimizedOrientationResult {
    /// World-space delta.
    pub transformation: Rigid,
    /// Absent for the original placement.
    pub metrics: Option<Metrics>,
}

/// Ranked solutions followed by the initial orientation.
#[derive(Debug, Clone, PartialEq)]
pub struct OptimizedOrientationResults {
    items: Vec<OptimizedOrientationResult>,
    current: usize,
    original: Rigid,
}
impl OptimizedOrientationResults {
    /// Number of solutions including the initial placement.
    pub fn count(&self) -> usize {
        self.items.len()
    }
    /// A result by rank.
    pub fn item(&self, i: usize) -> Option<&OptimizedOrientationResult> {
        self.items.get(i)
    }
    /// Initial placement, with no computed metrics.
    pub fn initial(&self) -> &OptimizedOrientationResult {
        &self.items[self.items.len() - 1]
    }
    /// Active solution.
    pub fn current(&self) -> &OptimizedOrientationResult {
        &self.items[self.current]
    }
    /// Apply relative to the original placement. A refused edit keeps the old index.
    pub fn select(&mut self, index: usize, apply: impl FnOnce(Rigid) -> bool) -> bool {
        let Some(result) = self.items.get(index) else {
            return false;
        };
        if !apply(result.transformation.then_inner(&self.original)) {
            return false;
        }
        self.current = index;
        true
    }
}

fn xyz(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}
fn point([x, y, z]: [f64; 3]) -> Point3 {
    Point3::new(x, y, z)
}
fn directions(mesh: &Mesh) -> Vec<Rigid> {
    let mut out = Vec::new();
    let mut add = |x, z| {
        let f = Frame::make_from_axis_and_hint([0.; 3], x, z);
        let r = [f.x, f.y, f.z];
        if !out.iter().any(|p: &Rigid| {
            p.r.iter()
                .flatten()
                .zip(r.iter().flatten())
                .all(|(a, b)| (a - b).abs() < 1e-9)
        }) {
            out.push(Rigid { r, t: [0.; 3] });
        }
    };
    let axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    for i in [2, 0, 1] {
        for sign in [1., -1.] {
            let z = axes[i].map(|v| sign * v);
            add(axes[(i + 1) % 3], z);
            add(axes[(i + 2) % 3], z);
        }
    }
    // Bound the search independently of tessellation density.
    let mut faces: Vec<_> = (0..mesh.faces.len())
        .map(|i| {
            let n = mesh.raw_normal(i);
            (n.iter().map(|v| v * v).sum::<f64>(), i, n)
        })
        .collect();
    faces.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (area, i, n) in faces.into_iter().take(32) {
        if area <= 0. {
            continue;
        }
        let [a, b, _] = mesh.tri(i);
        add(
            [b.x - a.x, b.y - a.y, b.z - a.z],
            n.map(|v| -v / area.sqrt()),
        );
    }
    out
}

fn measure(
    mesh: &Mesh,
    platform: &Platform,
    settings: OrientationSettings,
    mut pose: Rigid,
) -> Option<(Rigid, Metrics)> {
    let mut m = mesh.clone();
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in &mut m.nodes {
        let v = pose.apply(xyz(*p));
        *p = point(v);
        for k in 0..3 {
            lo[k] = lo[k].min(v[k]);
            hi[k] = hi[k].max(v[k]);
        }
    }
    let base = platform.origin[2];
    for i in 0..2 {
        pose.t[i] = platform.origin[i] + (platform.size[i] - lo[i] - hi[i]) * 0.5;
    }
    pose.t[2] = base + settings.lift - lo[2];
    let moved = |v: [f64; 3]| point(std::array::from_fn(|i| v[i] + pose.t[i]));
    if !platform.contains(&BoundingBox3::new(moved(lo), moved(hi))) {
        return None;
    }
    for p in &mut m.nodes {
        *p = moved(xyz(*p));
    }
    let mut volume = 0.;
    let mut moment = 0.;
    let origin = m.nodes[0];
    for i in 0..m.faces.len() {
        let [a, b, c] = m.tri(i);
        let n = m.raw_normal(i);
        let v = (a.x - origin.x) * n[0] + (a.y - origin.y) * n[1] + (a.z - origin.z) * n[2];
        volume += v;
        moment += v * ((a.z - base) + (b.z - base) + (c.z - base) + (origin.z - base)) * 0.25;
    }
    if volume <= 0. {
        return None;
    }
    let mut support_area = 0.;
    let mut support_volume = 0.;
    for i in overhang_faces(&m, settings.support_angle) {
        let [a, b, c] = m.tri(i);
        let z = (a.z + b.z + c.z) / 3.;
        if z <= base + 1e-9 {
            continue;
        }
        let n = m.raw_normal(i);
        if n[2] >= 0. {
            continue;
        }
        let floor = m
            .hit_below((a.x + b.x + c.x) / 3., (a.y + b.y + c.y) / 3., z, i)
            .unwrap_or(base);
        support_area += 0.5 * n.iter().map(|v| v * v).sum::<f64>().sqrt();
        support_volume -= 0.5 * n[2] * (z - floor);
    }
    let metrics = Metrics {
        support_area,
        support_volume,
        bounding_box_volume: (0..3).map(|k| hi[k] - lo[k]).product(),
        part_height: hi[2] - lo[2],
        center_of_gravity_height: moment / volume,
        ranking_value: 0.,
    };
    metrics
        .values()
        .iter()
        .all(|v| v.is_finite())
        .then_some((pose, metrics))
}

/// Search an outward-wound solid in world coordinates, keeping only placements inside the tray.
/// Returns None for invalid input or when no placement fits.
pub fn optimize(
    mesh: &Mesh,
    original: Rigid,
    platform: &Platform,
    settings: OrientationSettings,
) -> Option<OptimizedOrientationResults> {
    if mesh.faces.is_empty()
        || mesh.faces.iter().flatten().any(|&i| i >= mesh.nodes.len())
        || mesh
            .nodes
            .iter()
            .any(|p| xyz(*p).iter().any(|v| !v.is_finite()))
        || !settings.lift.is_finite()
        || settings.lift < 0.
        || !(0.0..=std::f64::consts::FRAC_PI_2).contains(&settings.support_angle)
        || settings.weights.iter().any(|w| !w.is_finite() || *w < 0.)
    {
        return None;
    }
    let mut ranked: Vec<_> = directions(mesh)
        .into_iter()
        .filter_map(|pose| measure(mesh, platform, settings, pose))
        .collect();
    let mut low = ranked.first()?.1.values();
    let mut high = low;
    for (_, m) in &ranked {
        for (i, v) in m.values().into_iter().enumerate() {
            low[i] = low[i].min(v);
            high[i] = high[i].max(v)
        }
    }
    for (_, m) in &mut ranked {
        for (i, v) in m.values().into_iter().enumerate() {
            if high[i] - low[i] > 1e-10 * high[i].abs().max(1.) {
                m.ranking_value += settings.weights[i] * ((v - low[i]) / (high[i] - low[i]));
            }
        }
    }
    ranked.sort_by(|a, b| a.1.ranking_value.total_cmp(&b.1.ranking_value));
    let mut items: Vec<_> = ranked
        .into_iter()
        .map(|(transformation, m)| OptimizedOrientationResult {
            transformation,
            metrics: Some(m),
        })
        .collect();
    let current = items.len();
    items.push(OptimizedOrientationResult {
        transformation: Rigid::IDENTITY,
        metrics: None,
    });
    Some(OptimizedOrientationResults {
        items,
        current,
        original,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        document::CamDocument,
        enums::OperationTypes,
        machine::{MachineDefinition, mch::tests::SAMPLE},
        model::{DesignModel, InMemoryModel},
    };
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::Vector3;
    #[test]
    fn ranked_placements_and_restore_in_document() {
        let mut model = InMemoryModel::new();
        let part = model.add_box_body("tower", Point3::new(5., 8., 2.), Point3::new(6., 10., 10.));
        let initial = model.bounding_box(&part).unwrap();
        let mut doc = CamDocument::new();
        let mut setup = doc.create_setup_input(OperationTypes::AdditiveOperation);
        setup.machine = Some(
            MachineDefinition::from_json_text(&SAMPLE.replace("milling", "additive")).unwrap(),
        );
        setup.models = vec![part.clone()];
        let s = doc.add_setup(setup).unwrap();
        let op = doc
            .add_operation(
                s,
                doc.create_operation_input("automatic_orientation").unwrap(),
                &model,
            )
            .unwrap();
        let other = doc
            .add_operation(
                s,
                doc.create_operation_input("additive_arrange").unwrap(),
                &model,
            )
            .unwrap();
        doc.generate_toolpath(&[s], &model).unwrap();
        let r = doc.orientation_results(op).unwrap();
        let count = r.count();
        assert_eq!(r.current(), r.initial());
        assert!(r.initial().metrics.is_none());
        let best = r.item(0).unwrap().metrics.unwrap();
        assert_eq!(best.part_height, 1.);
        assert_eq!(best.bounding_box_volume, 16.);
        assert_eq!(best.center_of_gravity_height, 0.5);
        assert_eq!(best.support_volume, 0.);
        assert!(doc.is_toolpath_valid(other));
        assert!(doc.select_orientation(op, count, &mut model).is_err());
        doc.select_orientation(op, 0, &mut model).unwrap();
        assert!(!doc.is_toolpath_valid(other));
        let b = model.bounding_box(&part).unwrap();
        assert_eq!(b.max.z, 1.);
        assert_eq!(b.min.z, 0.);
        doc.select_orientation(op, 0, &mut model).unwrap();
        assert_eq!(model.bounding_box(&part), Some(b));
        doc.select_orientation(op, count - 1, &mut model).unwrap();
        assert_eq!(model.bounding_box(&part), Some(initial));
    }
    #[test]
    fn lifted_brep_and_build_room_limits() {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(4., 3., 2.),
            Vector3::new(1., 0., 0.),
            Vector3::new(0., 1., 0.),
            2.,
            3.,
            4.,
        )
        .unwrap();
        let body = TemporaryBRepManager::get().create_box(&obb).unwrap();
        let mut model = InMemoryModel::new();
        let part = model.add_brep_body("part", &body);
        let (mesh, pose) = model.print_mesh(&part).unwrap();
        let mut tray = Platform::generic_fff();
        tray.origin = [1., 2., 3.];
        let opts = OrientationSettings {
            lift: 0.5,
            weights: [0., 0., 0., 1., 0.],
            ..Default::default()
        };
        let r = optimize(&mesh, pose, &tray, opts).unwrap();
        let m = r.item(0).unwrap().metrics.unwrap();
        assert!((m.support_area - 12.).abs() < 1e-8);
        assert!((m.support_volume - 6.).abs() < 1e-8);
        assert!((m.center_of_gravity_height - 1.5).abs() < 1e-8);
        tray.size = [1.; 3];
        assert!(optimize(&mesh, pose, &tray, opts).is_none());
    }
}
