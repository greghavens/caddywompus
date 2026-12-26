//! The stock-verification and collision engine settings and the collision checker of machine
//! simulation.
//!
//! [`SimulationOptions`] holds the engine options with their initial values (before host
//! overrides) and the validation of the setters that refuse values. [`CollisionChecker`] is
//! the pairwise checker: objects with box-shaped parts, collision pairs that can be enabled
//! and disabled, a check mode (0 = static at the current placement, 1 = dynamic over the
//! motion since the previous placement), safety distances that turn near misses into
//! proximity events, and an event list in pair order.

use std::collections::{BTreeMap, BTreeSet};

/// Engine options of machine simulation (`mwSimulationOptions`).
#[derive(Clone, Debug, PartialEq)]
pub struct SimulationOptions {
    /// Additive simulation.
    pub additive_enabled: bool,
    /// Material removal.
    pub cutting_enabled: bool,
    /// Collision checking.
    pub collision_checking_enabled: bool,
    /// Asynchronous triangulation of the stock.
    pub automatic_asynchronous_triangulation: bool,
    /// Workpiece nodes of machine XML are ignored.
    pub ignore_workpiece_xml_nodes: bool,
    /// Empty stocks that are not clamped are kept.
    pub keep_unclamped_empty_stock_nodes: bool,
    /// The visual axis follows the simulated one.
    pub synchronize_visual_axis: bool,
    /// Rapid moves cut.
    pub cut_during_rapid_move: bool,
    /// Strict tool/spindle mode.
    pub strict_tool_spindle_mode: bool,
    /// Simulation stops at the first collision.
    pub stop_on_collision: bool,
    /// Geometry clamping.
    pub geometry_clamping_enabled: bool,
    /// Collision witness points.
    pub collision_witness_points_enabled: bool,
    max_move_angle: f64,
    max_move_length: f64,
    /// Stock mesh quality during simulation.
    pub stock_mesh_quality_during_simulation: i32,
    /// Stock mesh refresh delay.
    pub stock_mesh_quality_refresh_delay: i32,
    /// Minimum animation time of a spindle mode change (ms).
    pub spindle_mode_change_minimum_animation_time: i32,
    /// Triangulation interval.
    pub triangulation_interval: i32,
    max_memory_load: f32,
    /// Memory limit while loading stock (−1: none).
    pub max_memory_usage_during_stock_load: i64,
    thread_count_limit: i32,
    /// Reflection texture mode.
    pub reflection_texture_mode: i32,
    /// Incremental chunk detection mode.
    pub incremental_chunk_detection_mode: i32,
    /// GPU mode.
    pub gpu_mode: i32,
    /// Revolved profile generation time mode.
    pub revolved_profile_generation_time: i32,
    /// Default safety distances (empty uniform sequence).
    pub default_safety_distances: Vec<f64>,
    safety: [(bool, f64); 4],
}

/// Tool parts of the tool-against-stock safety checks, as the bit order of the combined
/// setters selects them.
pub const SAFETY_PARTS: [&str; 4] = ["flute", "shaft", "arbor", "holder"];

impl Default for SimulationOptions {
    fn default() -> Self {
        SimulationOptions {
            additive_enabled: true,
            cutting_enabled: true,
            collision_checking_enabled: true,
            automatic_asynchronous_triangulation: true,
            ignore_workpiece_xml_nodes: true,
            keep_unclamped_empty_stock_nodes: true,
            synchronize_visual_axis: true,
            cut_during_rapid_move: false,
            strict_tool_spindle_mode: false,
            stop_on_collision: false,
            geometry_clamping_enabled: false,
            collision_witness_points_enabled: false,
            max_move_angle: 1.0,
            max_move_length: 1.0,
            stock_mesh_quality_during_simulation: 1,
            stock_mesh_quality_refresh_delay: 0,
            spindle_mode_change_minimum_animation_time: 500,
            triangulation_interval: 100,
            max_memory_load: 0.95,
            max_memory_usage_during_stock_load: -1,
            thread_count_limit: 0,
            reflection_texture_mode: 0,
            incremental_chunk_detection_mode: 0,
            gpu_mode: 0,
            revolved_profile_generation_time: 1,
            default_safety_distances: Vec::new(),
            safety: [(true, 0.0); 4],
        }
    }
}

impl SimulationOptions {
    /// Largest rotation of one checked motion step.
    #[must_use]
    pub fn max_move_angle(&self) -> f64 {
        self.max_move_angle
    }

    /// Sets the largest rotation of one step. The value is compared in single precision:
    /// at or below 1e-6, and NaN, are refused; infinity is accepted.
    pub fn set_max_move_angle(&mut self, value: f64) -> bool {
        #[allow(clippy::cast_possible_truncation)]
        if value as f32 > 1e-6_f32 {
            self.max_move_angle = value;
            true
        } else {
            false
        }
    }

    /// Longest translation of one checked motion step.
    #[must_use]
    pub fn max_move_length(&self) -> f64 {
        self.max_move_length
    }

    /// Sets the longest translation of one step. The value is compared in single precision:
    /// at or below 1e-6, and NaN, are refused; infinity is accepted.
    pub fn set_max_move_length(&mut self, value: f64) -> bool {
        #[allow(clippy::cast_possible_truncation)]
        if value as f32 > 1e-6_f32 {
            self.max_move_length = value;
            true
        } else {
            false
        }
    }

    /// Thread limit (0: no limit).
    #[must_use]
    pub fn thread_count_limit(&self) -> i32 {
        self.thread_count_limit
    }

    /// Sets the thread limit; negative values are refused.
    pub fn set_thread_count_limit(&mut self, value: i32) -> bool {
        if value >= 0 {
            self.thread_count_limit = value;
            true
        } else {
            false
        }
    }

    /// Fraction of memory the engine may load.
    #[must_use]
    pub fn max_memory_load(&self) -> f32 {
        self.max_memory_load
    }

    /// Sets the memory load fraction; it must lie in (0, 1] (NaN is refused).
    pub fn set_max_memory_load(&mut self, value: f32) -> bool {
        if value > 0.0 && value <= 1.0 {
            self.max_memory_load = value;
            true
        } else {
            false
        }
    }

    /// Whether a tool part is checked against the stock, and its safety distance, by index
    /// into [`SAFETY_PARTS`].
    #[must_use]
    pub fn safety_distance_check(&self, part: usize) -> Option<(bool, f64)> {
        self.safety.get(part).copied()
    }

    /// Sets the safety distance of the tool parts selected by `parts` (bits 1, 2, 4 and 8 in
    /// [`SAFETY_PARTS`] order); other parts keep theirs.
    pub fn set_safety_distance_check_tool_stock(&mut self, parts: u32, distance: f64) {
        for (i, s) in self.safety.iter_mut().enumerate() {
            if parts & (1 << i) != 0 {
                s.1 = distance;
            }
        }
    }

    /// Enables or disables the check of the tool parts selected by `parts`.
    pub fn set_safety_distance_check_tool_stock_enabled(&mut self, parts: u32, enabled: bool) {
        for (i, s) in self.safety.iter_mut().enumerate() {
            if parts & (1 << i) != 0 {
                s.0 = enabled;
            }
        }
    }
}

/// An axis-aligned box part of a checked object, in the object's own coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxPart {
    /// Component id reported in events.
    pub component_id: i32,
    /// Component type reported in events.
    pub component_type: i32,
    /// Lower corner.
    pub min: [f64; 3],
    /// Upper corner.
    pub max: [f64; 3],
}

#[derive(Clone, Debug)]
struct CheckedObject {
    parts: Vec<BoxPart>,
    ignored: BTreeSet<i32>,
    offset: [f64; 3],
    previous_offset: [f64; 3],
    enabled: bool,
}

#[derive(Clone, Debug)]
struct Pair {
    first: i32,
    second: i32,
    enabled: bool,
}

/// One event of a check.
#[derive(Clone, Debug, PartialEq)]
pub enum CollisionEvent {
    /// Two parts overlap.
    Collision {
        /// First object.
        first: i32,
        /// Second object.
        second: i32,
        /// Colliding component of the first object.
        component_id: i32,
        /// Its type.
        component_type: i32,
        /// Witness point (centre of the overlap) when witness points are on.
        witness: Option<[f64; 3]>,
    },
    /// Two parts come closer than a safety distance.
    Proximity {
        /// First object.
        first: i32,
        /// Second object.
        second: i32,
        /// Component of the first object.
        component_id: i32,
        /// Its type.
        component_type: i32,
        /// The violated distance.
        threshold: f64,
        /// Gap found.
        left_margin: f64,
        /// Remaining distance to the threshold.
        right_margin: f64,
        /// Index of the violated safety-distance zone.
        zone: usize,
    },
}

/// The pairwise collision checker (`mwMSimCollisionChecker`).
#[derive(Clone, Debug, Default)]
pub struct CollisionChecker {
    objects: BTreeMap<i32, CheckedObject>,
    pairs: Vec<Pair>,
    mode: u8,
    tolerance: f64,
    safety_distances: Vec<f64>,
    witness_points: bool,
    events: Vec<CollisionEvent>,
}

fn gap(a: &BoxPart, ao: [f64; 3], b: &BoxPart, bo: [f64; 3]) -> f64 {
    let mut outside = 0.0f64;
    let mut inside = f64::INFINITY;
    for k in 0..3 {
        let (amin, amax) = (a.min[k] + ao[k], a.max[k] + ao[k]);
        let (bmin, bmax) = (b.min[k] + bo[k], b.max[k] + bo[k]);
        let sep = (bmin - amax).max(amin - bmax);
        if sep > 0.0 {
            outside += sep * sep;
        } else {
            inside = inside.min(-sep);
        }
    }
    if outside > 0.0 {
        outside.sqrt()
    } else {
        -inside
    }
}

fn overlap_centre(a: &BoxPart, ao: [f64; 3], b: &BoxPart, bo: [f64; 3]) -> [f64; 3] {
    let mut c = [0.0; 3];
    for k in 0..3 {
        let lo = (a.min[k] + ao[k]).max(b.min[k] + bo[k]);
        let hi = (a.max[k] + ao[k]).min(b.max[k] + bo[k]);
        c[k] = 0.5 * (lo + hi);
    }
    c
}

// Each of the six signed face separations is affine in time. Inside the
// overlap, the signed gap is their maximum, whose minimum occurs at an
// endpoint or a crossing. Outside, the squared gap is the sum of squares
// of positive separations, a quadratic between consecutive zero crossings.
fn closest_time(pa: &BoxPart, a: &CheckedObject, pb: &BoxPart, b: &CheckedObject) -> f64 {
    let mut faces = [(0., 0.); 6];
    for k in 0..3 {
        let delta = b.previous_offset[k] - a.previous_offset[k];
        let speed = (b.offset[k] - a.offset[k]) - delta;
        faces[2 * k] = (pb.min[k] - pa.max[k] + delta, speed);
        faces[2 * k + 1] = (pa.min[k] - pb.max[k] - delta, -speed);
    }
    let mut best = f64::INFINITY;
    let mut time = 0.;
    let mut consider = |t: f64| {
        if !(0. ..=1.).contains(&t) {
            return;
        }
        let mut largest = f64::NEG_INFINITY;
        let mut squared = 0.;
        for (d, v) in faces {
            let x = d + v * t;
            largest = largest.max(x);
            squared += x.max(0.).powi(2);
        }
        let gap = if largest > 0. {
            squared.sqrt()
        } else {
            largest
        };
        if gap < best || (gap == best && t < time) {
            best = gap;
            time = t;
        }
    };
    consider(0.);
    consider(1.);
    let mut breaks = [0.; 8];
    breaks[1] = 1.;
    let mut n = 2;
    for (i, &(d, v)) in faces.iter().enumerate() {
        if v != 0. {
            let t = -d / v;
            if t > 0. && t < 1. {
                breaks[n] = t;
                n += 1;
                consider(t);
            }
        }
        for &(e, w) in &faces[..i] {
            if v != w {
                consider((e - d) / (v - w));
            }
        }
    }
    breaks[..n].sort_by(f64::total_cmp);
    for window in breaks[..n].windows(2) {
        let mid = (window[0] + window[1]) * 0.5;
        let (mut slope, mut curvature) = (0., 0.);
        for (d, v) in faces {
            if d + v * mid > 0. {
                slope += d * v;
                curvature += v * v;
            }
        }
        if curvature > 0. {
            consider((-slope / curvature).clamp(window[0], window[1]));
        }
    }
    time
}

impl CollisionChecker {
    /// An empty checker in static mode with zero tolerance.
    #[must_use]
    pub fn new() -> Self {
        CollisionChecker::default()
    }

    /// Adds (or replaces) an object made of box parts.
    pub fn add_object(&mut self, id: i32, parts: Vec<BoxPart>) {
        self.objects.insert(
            id,
            CheckedObject {
                parts,
                ignored: BTreeSet::new(),
                offset: [0.0; 3],
                previous_offset: [0.0; 3],
                enabled: true,
            },
        );
    }

    /// Removes an object and every pair that involves it; false when unknown.
    pub fn remove_object(&mut self, id: i32) -> bool {
        if self.objects.remove(&id).is_none() {
            return false;
        }
        self.remove_collision_pairs_involving(id);
        true
    }

    /// Enables or disables an object; false when unknown.
    pub fn enable_object(&mut self, id: i32, enabled: bool) -> bool {
        self.objects
            .get_mut(&id)
            .map(|o| o.enabled = enabled)
            .is_some()
    }

    /// Replace the ignored component IDs on an aggregate object. Returns
    /// false without changing the filter if any ID is unknown.
    pub fn set_ignore_object_parts(&mut self, id: i32, components: &[i32]) -> bool {
        let Some(o) = self.objects.get_mut(&id) else {
            return false;
        };
        if components
            .iter()
            .any(|c| !o.parts.iter().any(|p| p.component_id == *c))
        {
            return false;
        }
        o.ignored = components.iter().copied().collect();
        true
    }

    /// Apply one simultaneous placement change and check all enabled pairs.
    /// Unlisted objects remain stationary throughout this step.
    ///
    /// # Errors
    /// Unknown or repeated object IDs and nonfinite offsets leave the scene
    /// and the previous event report unchanged.
    pub fn simulate_motion(&mut self, positions: &[(i32, [f64; 3])]) -> crate::CamResult<bool> {
        let mut seen = BTreeSet::new();
        for &(id, offset) in positions {
            if !seen.insert(id)
                || !self.objects.contains_key(&id)
                || !offset.iter().all(|x| x.is_finite())
            {
                return Err(crate::CamError::bad_call("invalid machine placement"));
            }
        }
        for object in self.objects.values_mut() {
            object.previous_offset = object.offset;
        }
        for &(id, offset) in positions {
            if let Some(object) = self.objects.get_mut(&id) {
                object.offset = offset;
            }
        }
        Ok(self.check_collision(false))
    }

    /// Moves an object; the previous placement is kept for dynamic checks.
    pub fn move_object(&mut self, id: i32, offset: [f64; 3]) -> bool {
        self.objects
            .get_mut(&id)
            .map(|o| {
                o.previous_offset = o.offset;
                o.offset = offset;
            })
            .is_some()
    }

    /// Adds a pair of known objects (no duplicates); false otherwise.
    pub fn add_collision_pair(&mut self, first: i32, second: i32) -> bool {
        if !self.objects.contains_key(&first)
            || !self.objects.contains_key(&second)
            || self.find_pair(first, second).is_some()
        {
            return false;
        }
        self.pairs.push(Pair {
            first,
            second,
            enabled: true,
        });
        true
    }

    fn find_pair(&self, first: i32, second: i32) -> Option<usize> {
        self.pairs.iter().position(|p| {
            (p.first == first && p.second == second) || (p.first == second && p.second == first)
        })
    }

    /// Removes a pair; false when it does not exist.
    pub fn remove_collision_pair(&mut self, first: i32, second: i32) -> bool {
        match self.find_pair(first, second) {
            Some(i) => {
                self.pairs.remove(i);
                true
            }
            None => false,
        }
    }

    /// Removes every pair that involves an object.
    pub fn remove_collision_pairs_involving(&mut self, id: i32) {
        self.pairs.retain(|p| p.first != id && p.second != id);
    }

    /// Enables or disables a pair; false when it does not exist.
    pub fn enable_collision_pair(&mut self, first: i32, second: i32, enabled: bool) -> bool {
        match self.find_pair(first, second) {
            Some(i) => {
                self.pairs[i].enabled = enabled;
                true
            }
            None => false,
        }
    }

    /// True when the pair exists and both objects are present.
    #[must_use]
    pub fn is_collision_pair_ready(&self, first: i32, second: i32) -> bool {
        self.find_pair(first, second).is_some()
    }

    /// Current check mode.
    #[must_use]
    pub fn check_mode(&self) -> u8 {
        self.mode
    }

    /// Sets the check mode (the low byte of the value).
    pub fn set_check_mode(&mut self, mode: u32) {
        self.mode = (mode & 0xff) as u8;
    }

    /// Sets the detection tolerance (parts closer than this count as touching).
    pub fn set_collision_detection_tolerance(&mut self, tolerance: f64) {
        self.tolerance = tolerance;
    }

    /// Sets the safety-distance zones (ascending distances).
    pub fn set_safety_distances(&mut self, distances: Vec<f64>) {
        self.safety_distances = distances;
    }

    /// Turns witness points on or off.
    pub fn set_witness_points(&mut self, on: bool) {
        self.witness_points = on;
    }

    /// The events of the last check, in pair order.
    #[must_use]
    pub fn events(&self) -> &[CollisionEvent] {
        &self.events
    }

    fn check_pair(&self, p: &Pair, mode: u8, out: &mut Vec<CollisionEvent>) {
        let (Some(a), Some(b)) = (self.objects.get(&p.first), self.objects.get(&p.second)) else {
            return;
        };
        if !a.enabled || !b.enabled || !p.enabled {
            return;
        }
        for pa in a
            .parts
            .iter()
            .filter(|p| !a.ignored.contains(&p.component_id))
        {
            let mut best = f64::INFINITY;
            let mut witness = None;
            for pb in b
                .parts
                .iter()
                .filter(|p| !b.ignored.contains(&p.component_id))
            {
                let (ao, bo) = if mode == 0 {
                    (a.offset, b.offset)
                } else {
                    let t = closest_time(pa, a, pb, b);
                    let at = |o: &CheckedObject| {
                        std::array::from_fn(|k| {
                            o.previous_offset[k] + t * (o.offset[k] - o.previous_offset[k])
                        })
                    };
                    (at(a), at(b))
                };
                let distance = gap(pa, ao, pb, bo);
                if distance < best {
                    best = distance;
                    witness = self.witness_points.then(|| overlap_centre(pa, ao, pb, bo));
                }
            }
            if !best.is_finite() {
                continue;
            }
            if best <= self.tolerance {
                out.push(CollisionEvent::Collision {
                    first: p.first,
                    second: p.second,
                    component_id: pa.component_id,
                    component_type: pa.component_type,
                    witness,
                });
            } else if let Some(zone) = self.safety_distances.iter().position(|d| best < *d) {
                let threshold = self.safety_distances[zone];
                out.push(CollisionEvent::Proximity {
                    first: p.first,
                    second: p.second,
                    component_id: pa.component_id,
                    component_type: pa.component_type,
                    threshold,
                    left_margin: best,
                    right_margin: threshold - best,
                    zone,
                });
            }
        }
    }

    /// Checks every enabled pair. With `force_static` the check runs in mode 0 and the
    /// previous mode is restored afterwards. Returns true when any collision (not proximity)
    /// was found; the events replace those of the previous check.
    pub fn check_collision(&mut self, force_static: bool) -> bool {
        let saved = self.mode;
        if force_static {
            self.mode = 0;
        }
        let mut out = Vec::new();
        for p in &self.pairs {
            self.check_pair(p, self.mode, &mut out);
        }
        self.mode = saved;
        let hit = out
            .iter()
            .any(|e| matches!(e, CollisionEvent::Collision { .. }));
        self.events = out;
        hit
    }

    /// Checks only the pairs that involve one object, with the same mode override; returns
    /// that object's events.
    pub fn check_collision_for_object(
        &mut self,
        id: i32,
        force_static: bool,
    ) -> Vec<CollisionEvent> {
        let mode = if force_static { 0 } else { self.mode };
        let mut out = Vec::new();
        for p in self
            .pairs
            .iter()
            .filter(|p| p.first == id || p.second == id)
        {
            self.check_pair(p, mode, &mut out);
        }
        out
    }
}

/// Kinds of job-setup entries, in the order they are validated.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum JobSetupEntryKind {
    /// A stock.
    Stock,
    /// A stock adapter.
    StockAdapter,
    /// A tool assembly.
    ToolAssembly,
    /// A tool adapter.
    ToolAdapter,
}

/// One entry of a simulation job setup with the docking frame it mounts on (an index into
/// the setup's registered frames; frames are matched by identity, not by name).
#[derive(Clone, Debug, PartialEq)]
pub struct JobSetupEntry {
    /// Kind.
    pub kind: JobSetupEntryKind,
    /// Name.
    pub name: String,
    /// Docking frame, `None` for a missing reference.
    pub frame: Option<usize>,
}

/// Validates a job setup: stocks, then stock adapters, then tool assemblies, then tool
/// adapters (each in list order). The first entry whose frame is missing or not one of the
/// `registered_frames` (frames other than registered ones fail even when a registered frame
/// has the same name) is returned.
#[must_use]
pub fn validate_job_setup<'a>(
    entries: &'a [JobSetupEntry],
    registered_frames: &[usize],
) -> Option<&'a JobSetupEntry> {
    let mut ordered: Vec<&JobSetupEntry> = entries.iter().collect();
    ordered.sort_by_key(|e| e.kind);
    ordered
        .into_iter()
        .find(|e| e.frame.is_none_or(|f| !registered_frames.contains(&f)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn options_start_at_engine_defaults() {
        let o = SimulationOptions::default();
        assert!(o.additive_enabled && o.cutting_enabled && o.collision_checking_enabled);
        assert!(!o.stop_on_collision && !o.cut_during_rapid_move);
        assert_eq!(o.max_move_angle(), 1.0);
        assert_eq!(o.max_move_length(), 1.0);
        assert_eq!(o.max_memory_load(), 0.95f32);
        assert_eq!(o.max_memory_usage_during_stock_load, -1);
        assert_eq!(o.triangulation_interval, 100);
        assert_eq!(o.spindle_mode_change_minimum_animation_time, 500);
        assert_eq!(o.revolved_profile_generation_time, 1);
        assert!(o.default_safety_distances.is_empty());
        for i in 0..4 {
            assert_eq!(o.safety_distance_check(i), Some((true, 0.0)));
        }
    }

    #[test]
    fn validating_setters_refuse_out_of_range_values() {
        let mut o = SimulationOptions::default();
        assert!(!o.set_max_move_angle(1e-6));
        assert!(!o.set_max_move_angle(f64::NAN));
        assert!(o.set_max_move_angle(1.0000001e-6));
        // Compared in single precision: just above 1e-6 in double rounds to 1e-6.
        assert!(!o.set_max_move_angle(1.000_000_000_01e-6));
        assert!(!o.set_max_move_length(1.000_000_000_01e-6));
        assert!(o.set_max_move_length(f64::INFINITY));
        assert!(!o.set_max_move_length(f64::NAN));
        assert_eq!(o.thread_count_limit(), 0);
        assert!(!o.set_thread_count_limit(-1));
        assert!(o.set_thread_count_limit(8));
        assert_eq!(o.thread_count_limit(), 8);
        assert!(!o.set_max_move_length(0.0));
        assert!(o.set_max_move_length(2.5));
        assert_eq!(o.max_move_length(), 2.5);
        assert!(!o.set_max_memory_load(0.0));
        assert!(!o.set_max_memory_load(1.01));
        assert!(!o.set_max_memory_load(f32::NAN));
        assert!(o.set_max_memory_load(1.0));
    }

    #[test]
    fn combined_safety_setters_touch_selected_parts_only() {
        let mut o = SimulationOptions::default();
        o.set_safety_distance_check_tool_stock(0b0101, 0.2);
        o.set_safety_distance_check_tool_stock_enabled(0b1000, false);
        assert_eq!(o.safety_distance_check(0), Some((true, 0.2)));
        assert_eq!(o.safety_distance_check(1), Some((true, 0.0)));
        assert_eq!(o.safety_distance_check(2), Some((true, 0.2)));
        assert_eq!(o.safety_distance_check(3), Some((false, 0.0)));
        assert_eq!(o.safety_distance_check(4), None);
    }

    fn cube(id: i32, lo: f64, hi: f64) -> BoxPart {
        BoxPart {
            component_id: id,
            component_type: 0,
            min: [lo; 3],
            max: [hi; 3],
        }
    }

    #[test]
    fn forced_static_check_restores_the_mode() {
        let mut c = CollisionChecker::new();
        c.add_object(1, vec![cube(10, 0.0, 1.0)]);
        c.add_object(2, vec![cube(20, 0.0, 1.0)]);
        c.add_object(3, vec![cube(30, 0.0, 1.0)]);
        assert!(c.add_collision_pair(1, 2));
        assert!(c.add_collision_pair(1, 3));
        assert!(!c.add_collision_pair(2, 1));
        // Object 2 passes through object 1 during its move but ends clear; object 3 stays clear.
        c.move_object(2, [-5.0, 0.0, 0.0]);
        c.move_object(2, [5.0, 0.0, 0.0]);
        c.move_object(3, [3.0, 0.0, 0.0]);
        c.move_object(3, [3.0, 0.0, 0.0]);
        c.set_check_mode(0x101);
        assert_eq!(c.check_mode(), 1);
        assert!(c.check_collision(false));
        assert!(!c.check_collision(true));
        assert_eq!(c.check_mode(), 1);
        assert!(c.check_collision(false));
        assert_eq!(c.events().len(), 1);
        assert!(c.check_collision_for_object(3, false).is_empty());
    }

    #[test]
    fn proximity_reports_the_violated_zone() {
        let mut c = CollisionChecker::new();
        c.add_object(1, vec![cube(1, 0.0, 1.0)]);
        c.add_object(2, vec![cube(2, 0.0, 1.0)]);
        c.add_collision_pair(1, 2);
        c.set_safety_distances(vec![0.1, 0.5]);
        c.move_object(2, [1.3, 0.0, 0.0]);
        assert!(!c.check_collision(true));
        match &c.events()[0] {
            CollisionEvent::Proximity {
                zone, threshold, ..
            } => {
                assert_eq!((*zone, *threshold), (1, 0.5));
            }
            e => panic!("unexpected {e:?}"),
        }
        assert!(c.enable_collision_pair(1, 2, false));
        assert!(!c.check_collision(true));
        assert!(c.events().is_empty());
        assert!(c.remove_object(2));
        assert!(!c.is_collision_pair_ready(1, 2));
    }

    #[test]
    fn witness_point_is_the_overlap_centre() {
        let mut c = CollisionChecker::new();
        c.add_object(1, vec![cube(1, 0.0, 2.0)]);
        c.add_object(2, vec![cube(2, 0.0, 2.0)]);
        c.add_collision_pair(1, 2);
        c.set_witness_points(true);
        c.move_object(2, [1.0, 1.0, 1.0]);
        assert!(c.check_collision(true));
        match &c.events()[0] {
            CollisionEvent::Collision { witness, .. } => {
                assert_eq!(*witness, Some([1.5, 1.5, 1.5]));
            }
            e => panic!("unexpected {e:?}"),
        }
    }

    #[test]
    fn job_setup_validates_in_kind_order_by_frame_identity() {
        let e = |kind, name: &str, frame| JobSetupEntry {
            kind,
            name: name.into(),
            frame,
        };
        let entries = vec![
            e(JobSetupEntryKind::ToolAdapter, "ta", None),
            e(JobSetupEntryKind::ToolAssembly, "tool", Some(7)),
            e(JobSetupEntryKind::Stock, "stock", Some(1)),
        ];
        assert_eq!(validate_job_setup(&entries, &[1]).unwrap().name, "tool");
        assert_eq!(validate_job_setup(&entries, &[1, 7]).unwrap().name, "ta");
        assert!(validate_job_setup(&entries[1..], &[1, 7]).is_none());
    }

    #[test]
    fn fast_relative_motion_cannot_skip_a_thin_part() {
        let mut c = CollisionChecker::new();
        c.add_object(1, vec![cube(10, 0., 0.01)]);
        c.add_object(2, vec![cube(20, 0., 0.01)]);
        c.add_collision_pair(1, 2);
        c.set_witness_points(true);
        c.set_check_mode(1);
        c.move_object(1, [1., 0., 0.]);
        c.move_object(2, [-3.1, 0., 0.]);
        c.move_object(2, [7.9, 0., 0.]);
        assert!(c.check_collision(false));
        let CollisionEvent::Collision {
            witness: Some(point),
            ..
        } = c.events()[0]
        else {
            panic!("expected witness")
        };
        assert!((point[0] - 0.315).abs() < 1e-12);
        assert!(!c.check_collision(true));
    }

    #[test]
    fn closest_approach_can_lie_between_face_crossings() {
        let mut c = CollisionChecker::new();
        c.add_object(1, vec![cube(10, 0., 1.)]);
        c.add_object(2, vec![cube(20, 0., 1.)]);
        c.add_collision_pair(1, 2);
        c.set_check_mode(1);
        c.set_safety_distances(vec![2f64.sqrt() + 1e-6]);
        c.move_object(2, [0.7, 3.3, 0.]);
        c.move_object(2, [4.7, -0.7, 0.]);
        assert!(!c.check_collision(false));
        let CollisionEvent::Proximity { left_margin, .. } = c.events()[0] else {
            panic!("expected near miss")
        };
        assert!((left_margin - 2f64.sqrt()).abs() < 1e-12);
    }

    #[test]
    fn motion_does_not_repeat_previous_sweeps_and_filters_both_objects() -> crate::CamResult<()> {
        let mut c = CollisionChecker::new();
        c.add_object(1, vec![cube(10, 0., 1.), cube(11, 0., 1.)]);
        c.add_object(2, vec![cube(20, 0., 1.)]);
        c.add_collision_pair(1, 2);
        c.set_check_mode(1);
        assert!(c.set_ignore_object_parts(1, &[11]));
        assert!(!c.set_ignore_object_parts(1, &[9]));
        assert!(c.simulate_motion(&[(2, [5., 0., 0.])])?);
        assert_eq!(c.events().len(), 1);
        assert!(c.simulate_motion(&[(2, [0.; 3]), (3, [0.; 3])]).is_err());
        assert_eq!(c.events().len(), 1);
        assert!(!c.simulate_motion(&[(1, [0.5, 0., 0.])])?);
        assert!(c.set_ignore_object_parts(2, &[20]));
        assert!(!c.simulate_motion(&[(2, [0.; 3])])?);
        assert!(c.set_ignore_object_parts(2, &[]));
        assert!(c.simulate_motion(&[])?);
        Ok(())
    }
}
