//! The Krypton mouldability engine (ext §2): voxel-based draft-angle, undercut,
//! knife-edge and wall-thickness inspections plus the mould-result model that
//! carries their verdicts.
//!
//! Unit flow (ext §2.2–§2.5): the caller converts the inspection parameters
//! before the run — the knife-edge threshold cm → m (×0.01), the extreme
//! limits cm → mm (×10, stored in millimetres), the wall-variation range
//! cm → dimensionless fraction (×10) and the draft angle radians → degrees —
//! while the pull direction stays unitless and the pull-direction location
//! stays in model units. [`Engine::run`] then converts the geometry itself
//! (model units → SI metres via [`convert_units`]); it does not re-convert
//! config members.
//!
//! The alignment rotation of §2.4, the nominal-thickness formula of §2.5
//! (including its engine-state retention and the IEEE inf/NaN propagation),
//! the grid-sizing algorithm (including the environment-variable bounds of
//! [`parse_divisions`]), the voxel codes of §2.7, the four inspections of
//! §2.8, the result model of §2.9 (26-connectivity LIFO grouping with the
//! unbounded neighbour walk) and the caller ordering of §2.2 follow the
//! traced algorithm literally, including the truncations, the thickness-
//! variation unit quirk and the NaN-sensitive branch structure of the wall-
//! thickness classification.
//!
//! The exact voxel-in/out test, the per-voxel thickness algorithm and the
//! individual class-B codes are UNCERTAIN U-2; this module implements the
//! most direct reading of each (documented at the implementation sites).

use std::collections::{HashMap, HashSet};

use cw_math::Vector3;

use crate::error::{ErrorCode, SimError};
use crate::reference::EntityRef;

// ---------------------------------------------------------------------------
// Constants (ext §2.3–§2.8)
// ---------------------------------------------------------------------------

/// The pull-direction default is `+Z`, unitless (ext §2.3).
pub const PULL_DIR_DEFAULT: [f64; 3] = [0.0, 0.0, 1.0];
/// The pull-direction location default is the origin, model units (ext §2.3).
pub const PULL_LOC_DEFAULT: [f64; 3] = [0.0, 0.0, 0.0];
/// The default draft angle is 0.5°, stored in degrees (ext §2.3).
pub const DEFAULT_DRAFT_ANGLE_DEG: f64 = 0.5;
/// The variant tolerance pair: too thin below 0.8× nominal, too thick above
/// 1.2× (ext §2.3, §2.8.4).
pub const VARIATION_MIN: f64 = 0.8;
pub const VARIATION_MAX: f64 = 1.2;
/// The large-variation tolerance pair (ext §2.3).
pub const LARGE_VARIATION_MIN: f64 = 0.5;
pub const LARGE_VARIATION_MAX: f64 = 1.5;
/// The default extreme thickness limits, stored in millimetres (ext §2.3).
pub const EXTREME_MIN_MM: f64 = 0.5;
pub const EXTREME_MAX_MM: f64 = 8.0;
/// The default wall-variation range: a fraction of the nominal thickness
/// (ext §2.3).
pub const WALL_VARIATION_RANGE: f64 = 0.15;
/// The knife-edge thickness threshold in metres (ext §2.3).
pub const KNIFE_EDGE_THICKNESS_M: f64 = 0.001;
/// The nominal-thickness formula constants (ext §2.5).
const NOMINAL_K: f64 = 3.9;
const NOMINAL_M: f64 = 2.1;
const NOMINAL_D_SCALE: f64 = 10.37;
const NOMINAL_EXP_SCALE: f64 = 0.09;
/// The grid-division defaults (ext §2.6).
pub const DEFAULT_MAX_DIVISIONS: usize = 1024;
pub const DEFAULT_MIN_DIVISIONS: usize = 96;
/// The accepted division ranges (ext §2.6).
pub const MAX_DIVISIONS_RANGE: (usize, usize) = (64, 2048);
pub const MIN_DIVISIONS_RANGE: (usize, usize) = (32, 256);
/// The voxel-size divisor `k` in `h = nominal / k` (ext §2.5).
const VOXEL_DIVISOR_K: f64 = 5.0;
/// The grid-padding constant in `n_i = int(extent_i / h + 5.6)` (ext §2.5).
const GRID_PADDING: f64 = 5.6;
/// The cell-count limit multiplier: `10 · divisions²` (ext §2.5).
const SCALE_BASE_MULT: f64 = 10.0;
/// The cube-root exponent the product compiles in (double 1/3, not `cbrt`;
/// ext §2.5).
const CBRITIC_EXP: f64 = 0.3333333333333333;
/// The alignment check tolerances (ext §2.4): `|a| ≤ eps` means "no rotation
/// needed"; the anti-parallel test is `|180 − |a|| ≥ eps` (equality counts).
const ALIGN_PARALLEL_EPS: f64 = 0.0001;
const ALIGN_ANTI_PARALLEL_EPS: f64 = 0.001;
/// The rotation-matrix axis-length check (ext §2.4).
const ROT_AXIS_EPS: f64 = 0.0001;
/// The radians-per-degree constant the product compiles in (the
/// single-precision-derived value, not double π/180; ext §2.4).
const DEG_TO_RAD_PRODUCT: f64 = 0.01745329238474369;
/// The degrees-per-radian constant the product prints in (ext §2.4).
const RAD_TO_DEG_PRODUCT: f64 = 57.2957795131;
/// The draft-angle threshold uses the truncated π and the 0.99 factor
/// (ext §2.8.2).
#[allow(clippy::approx_constant)]
const DRAFT_PI_TRUNCATED: f64 = 3.1415926;
const DRAFT_ANGLE_SCALE: f64 = 0.99;
/// The knife-edge hit tolerance factor (ext §2.8.3).
const KNIFE_EDGE_HIT_FACTOR: f64 = 1.01;
/// The knife-edge split criterion: an edge splits when
/// `length / (4h) > 1.5` (strict); the sample spacing is `4h` (ext §2.8.3).
const KNIFE_EDGE_SPLIT_RATIO: f64 = 1.5;
const KNIFE_EDGE_SAMPLE_SPACING_MULT: f64 = 4.0;
/// The extreme-limit widening: 0.01 mm each side, applied in millimetres
/// before the mm → m conversion (ext §2.8.4).
const WALL_TOL_MM: f64 = 0.01;
/// Millimetres → metres (ext §2.5, `CADToSILength`).
const MM_TO_M: f64 = 0.001;

/// The voxel codes that mark solid cells (ext §2.7): class A is the interior
/// (`0xF0`), class B the surface layer (`0xF1..=0xFF` in the product; the
/// exact per-code rules are U-2, so the port writes a single class-B code
/// [`VOXEL_SURFACE`] for the whole surface layer).
pub const VOXEL_SOLID_A: u8 = 0xF0;
/// The port's single class-B (surface) code.
pub const VOXEL_SURFACE: u8 = 0xF1;
/// `0xFB` is the valid knife-edge hit marker after at least one gap voxel
/// (ext §2.7); the product writes it at a supplied point, a mechanism the
/// inspections do not need.
pub const VOXEL_KNIFE_MARKER: u8 = 0xFB;

/// Per-voxel verdict bits OR-ed into the mould results (§2.9).
pub mod bit {
    /// Extreme-thin wall.
    pub const EXTREME_THIN: u32 = 0x100;
    /// Extreme-thick wall.
    pub const EXTREME_THICK: u32 = 0x200;
    /// Large thickness variation.
    pub const LARGE_VARIATION: u32 = 0x400;
    /// Knife edge.
    pub const KNIFE_EDGE: u32 = 0x8000;
    /// Undercut.
    pub const UNDERCUT: u32 = 0x10000;
    /// The three bits the non-problematic-thickness group test excludes; the
    /// undercut and knife-edge bits are *not* excluded (ext §2.12).
    pub const THICKNESS_EXCLUSION: u32 = 0x700;
}

/// The four rule names in the fixed order the caller writes them (ext §2.2).
pub const RULE_NAMES: [&str; 4] = ["DraftAngle", "KnifeEdge", "Undercuts", "WallThickness"];

/// One `(name, enabled)` rule pair of [`Engine::run`] (ext §2.4 step 4).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RuleInput {
    /// The rule name; matched case-sensitively against the registered names
    /// [`RULE_NAMES`]. Unmatched names are ignored.
    pub name: String,
    /// Whether the rule runs.
    pub enabled: bool,
}

impl RuleInput {
    /// A rule pair.
    #[must_use]
    pub fn new(name: &str, enabled: bool) -> Self {
        Self {
            name: name.to_owned(),
            enabled,
        }
    }
}

/// The run result of [`Engine::run`] (§2.4): 0 = success, 1 = no input or no
/// model. Value 2 is handled by the caller but no path in the body of `run`
/// returns it (U-1), so it is absent here.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RunResult {
    /// Success (product value 0).
    Ok,
    /// No input or no model (product value 1).
    NoInput,
}

impl RunResult {
    /// The product's integer value.
    #[must_use]
    pub const fn code(self) -> u32 {
        match self {
            Self::Ok => 0,
            Self::NoInput => 1,
        }
    }
}

/// Unit factor from model units to metres (ext §2.5, `Unit::CADToSILength`):
/// 0 = mm, 1 = cm, 2 = m, 3 = inch, 4 = foot; any other unit id is unchanged.
fn convert_units(value: f64, unit: u32) -> f64 {
    match unit {
        0 => value * 0.001,
        1 => value * 0.01,
        2 => value,
        3 => value * 0.0254,
        4 => value * 0.3048,
        _ => value,
    }
}

// ---------------------------------------------------------------------------
// §2.3 InspectorConfig
// ---------------------------------------------------------------------------

/// The inspection configuration (§2.3). In the product every member is
/// static and process-wide; here the caller owns one value and passes it to
/// [`Engine::run`], which copies it into the run the same way.
///
/// Units as consumed by the engine: the extreme limits are millimetres, the
/// knife-edge threshold metres, the wall-variation range and the tolerance
/// pairs fractions of the nominal thickness, the draft angle degrees. The
/// pull-direction vector is unitless; the pull-direction location is in model
/// units.
#[derive(Debug, Clone, PartialEq)]
pub struct InspectorConfig {
    /// The axis the draft inspection measures against (2 = Z; ext §2.3).
    pub axis: i32,
    /// Whether the thickness inspections consider only surface voxels. The
    /// product default is `true`; the Design-Advice caller always sets it
    /// `false` (ext §2.2).
    pub thickness_on_surface_only: bool,
    /// The draft angle in degrees.
    pub default_draft_angle: f64,
    /// The variant tolerance pair (too-thin / too-thick fractions).
    pub variant_tolerance: (f64, f64),
    /// The large-variation tolerance pair.
    pub large_variant_tolerance: (f64, f64),
    /// The extreme thickness limits, millimetres.
    pub extreme_min: f64,
    pub extreme_max: f64,
    /// The wall-variation range, a fraction of the nominal thickness.
    pub wall_variation_range: f64,
    /// The knife-edge thickness threshold, metres.
    pub knife_edge_thickness: f64,
    /// The pull-direction location, model units.
    pub pull_direction_location: [f64; 3],
    /// The pull-direction vector, unitless.
    pub pull_direction_vector: [f64; 3],
}

impl Default for InspectorConfig {
    fn default() -> Self {
        Self {
            axis: 2,
            thickness_on_surface_only: true,
            default_draft_angle: DEFAULT_DRAFT_ANGLE_DEG,
            variant_tolerance: (VARIATION_MIN, VARIATION_MAX),
            large_variant_tolerance: (LARGE_VARIATION_MIN, LARGE_VARIATION_MAX),
            extreme_min: EXTREME_MIN_MM,
            extreme_max: EXTREME_MAX_MM,
            wall_variation_range: WALL_VARIATION_RANGE,
            knife_edge_thickness: KNIFE_EDGE_THICKNESS_M,
            pull_direction_location: PULL_LOC_DEFAULT,
            pull_direction_vector: PULL_DIR_DEFAULT,
        }
    }
}

impl InspectorConfig {
    /// The draft-angle threshold in the product's form:
    /// `sin(θ × 3.1415926 / 180 × 0.99)` (ext §2.8.2). θ = 0 or negative
    /// flags nothing; the comparison is strict.
    #[must_use]
    pub fn draft_threshold(&self, angle_deg: f64) -> f64 {
        (angle_deg * DRAFT_PI_TRUNCATED / 180.0 * DRAFT_ANGLE_SCALE).sin()
    }
}

/// The config the Design-Advice caller builds (ext §2.2 step 2), with the
/// writes in the traced order. Inputs: the draft angle in radians, the
/// knife-edge threshold in cm, the min/max thickness in cm, the wall
/// variation in cm, the (unitless) pull direction and the (cm) pull
/// location.
#[must_use]
pub fn design_advice_config(
    minimum_draft_rad: f64,
    knife_edge_cm: f64,
    min_thickness_cm: f64,
    max_thickness_cm: f64,
    thickness_variation_cm: f64,
    pull_dir: [f64; 3],
    pull_loc: [f64; 3],
) -> InspectorConfig {
    InspectorConfig {
        thickness_on_surface_only: false,
        pull_direction_vector: pull_dir,
        pull_direction_location: pull_loc,
        default_draft_angle: minimum_draft_rad * 180.0 / std::f64::consts::PI,
        knife_edge_thickness: knife_edge_cm * 0.01,
        extreme_min: min_thickness_cm * 10.0,
        extreme_max: max_thickness_cm * 10.0,
        wall_variation_range: thickness_variation_cm * 10.0,
        ..Default::default()
    }
}

// ---------------------------------------------------------------------------
// §2.2 input model
// ---------------------------------------------------------------------------

/// The tessellated input body (§2.1–§2.2). The product tessellates the
/// selection into `Point3f` points in cm plus a flat index list; here the
/// tessellation arrives pre-resolved (which tessellation and tolerance is
/// U-3). `vertex_count`/`facet_count` mirror the product's stored counts and
/// drive the nominal-thickness guard (§2.5).
#[derive(Debug, Clone, PartialEq)]
pub struct MouldInput {
    /// The CAD length unit of `points` (ext §2.5 unit table; the Design-
    /// Advice caller sets 1 = cm).
    pub unit: u32,
    /// The point list, model units, float → double in point order.
    pub points: Vec<Vector3>,
    /// The flat index list, three indices per triangle.
    pub triangles: Vec<[i32; 3]>,
    /// The stored vertex count.
    pub vertex_count: usize,
    /// The stored facet count.
    pub facet_count: usize,
}

// ---------------------------------------------------------------------------
// §2.4 Engine
// ---------------------------------------------------------------------------

/// The Krypton engine (§2.2): aligns the body to the pull direction, converts
/// units, recomputes the nominal thickness (engine state), builds the voxel
/// grid, voxelizees and runs the enabled inspections.
#[derive(Debug, Clone)]
pub struct Engine {
    /// The nominal thickness (§2.5): engine state, zero at construction;
    /// recomputed only when the guard passes, otherwise retained.
    nominal: f64,
    /// The rule enablement state (§2.4 step 4): rules keep their previous
    /// state across runs; a fresh engine starts with every rule disabled
    /// (the traced default is not recorded; Design Advice always passes all
    /// four pairs).
    rule_enabled: [bool; 4],
    /// The mould-results type (§2.4): 0 = normal, 1 = extended. The extended
    /// path runs only when the stored value is exactly 1.
    mould_results_to_create: u32,
    /// The per-axis undercut percentages (§2.8): a negative sentinel marks
    /// "not inspected yet" (ext §2.8 step 2).
    undercut_pct: [f64; 3],
    /// The per-axis draft-angle percentages (§2.8.2), zero until the first
    /// extended run (no sentinel or throwing read is documented for draft).
    draft_pct: [f64; 3],
    /// The last extended results.
    results_ext: Option<MouldResultsExt>,
    /// The last run's voxel grid (kept for the non-problematic-thickness
    /// group test, which needs the solid predicate).
    grid: Option<VoxelGrid>,
}

impl Default for Engine {
    fn default() -> Self {
        Self {
            nominal: 0.0,
            rule_enabled: [false; 4],
            mould_results_to_create: 0,
            undercut_pct: [-1.0; 3],
            draft_pct: [0.0; 3],
            results_ext: None,
            grid: None,
        }
    }
}

impl Engine {
    /// A new engine with no results (§2.2.1).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The nominal thickness state (§2.5): zero until the first qualifying
    /// run.
    #[must_use]
    pub fn nominal_thickness(&self) -> f64 {
        self.nominal
    }

    /// `setMouldResultsToCreate` (§2.4): 1 selects the extended results.
    pub fn set_mould_results_to_create(&mut self, value: u32) {
        self.mould_results_to_create = value;
    }

    /// The undercut percentage for one axis (§2.8 step 2). Reading a slot
    /// before any inspection throws `invalid_argument` (the slot holds a
    /// negative sentinel).
    pub fn undercut_percentage(&self, axis: usize) -> Result<f64, SimError> {
        let v = self
            .undercut_pct
            .get(axis)
            .ok_or_else(|| SimError::new(ErrorCode::BadApiCall, "undercut axis out of range"))?;
        if *v < 0.0 {
            return Err(SimError::new(
                ErrorCode::BadApiCall,
                "undercut percentage read before any inspection",
            ));
        }
        Ok(*v)
    }

    /// The per-axis draft-angle percentages (§2.8.2): the three stored
    /// `setX/Y/ZDraftAngleProblems` values, zero until the first extended run.
    #[must_use]
    pub fn draft_percentages(&self) -> [f64; 3] {
        self.draft_pct
    }

    /// The last extended results (§2.1 `getMouldResultsExt`).
    #[must_use]
    pub fn results(&self) -> Option<&MouldResultsExt> {
        self.results_ext.as_ref()
    }

    /// The last run's voxel grid.
    #[must_use]
    pub fn grid(&self) -> Option<&VoxelGrid> {
        self.grid.as_ref()
    }

    /// Run the engine on one body (§2.4).
    ///
    /// Returns [`RunResult::NoInput`] when the vertex or triangle list is
    /// empty; a voxelisation failure returns an error (the product throws and
    /// the exception propagates). The cancelled flag is checked by the
    /// caller, not here (§2.2 step 8).
    pub fn run(
        &mut self,
        input: &MouldInput,
        cfg: &InspectorConfig,
        rules: &[RuleInput],
    ) -> Result<RunResult, SimError> {
        // §2.4 step 1: empty input → 1.
        if input.points.is_empty() || input.triangles.is_empty() {
            return Ok(RunResult::NoInput);
        }

        // §2.4 step 2: align the body to the pull direction. The transform is
        // translate −loc, rotate, translate +loc, applied to the model-unit
        // coordinates with the raw (unnormalised, unitless) pull direction.
        let dir = cfg.pull_direction_vector;
        let loc = cfg.pull_direction_location;
        let matrix = alignment_matrix(dir);
        let points: Vec<[f64; 3]> = input
            .points
            .iter()
            .map(|p| {
                let mut v = [p.x - loc[0], p.y - loc[1], p.z - loc[2]];
                v = multiply_vector_matrix(v, &matrix);
                [v[0] + loc[0], v[1] + loc[1], v[2] + loc[2]]
            })
            .collect();
        // Resolve the index list against the points: each index triple becomes
        // a temporary three-vertex copy (§2.2 step 5), stored as nine
        // coordinates.
        let mut tris: Vec<[f64; 9]> = Vec::with_capacity(input.triangles.len());
        for tri in &input.triangles {
            let a = points[tri[0] as usize];
            let b = points[tri[1] as usize];
            let c = points[tri[2] as usize];
            let mut row = [0.0f64; 9];
            row[0..3].copy_from_slice(&a);
            row[3..6].copy_from_slice(&b);
            row[6..9].copy_from_slice(&c);
            tris.push(row);
        }

        // §2.4 step 6: convert units (model units → metres).
        let unit = input.unit;
        let mut tris_m: Vec<[f64; 9]> = tris;
        for row in &mut tris_m {
            for v in row.chunks_mut(3) {
                for x in v.iter_mut() {
                    *x = convert_units(*x, unit);
                }
            }
        }

        // §2.5: the nominal thickness is engine state. It is recomputed only
        // when the stored vertex and facet counts are positive and the arrays
        // non-empty; otherwise the previous value is retained.
        if input.vertex_count > 0
            && input.facet_count > 0
            && !input.points.is_empty()
            && !input.triangles.is_empty()
        {
            self.nominal = compute_nominal(&tris_m);
        }

        // §2.5: build and size the voxel grid.
        let mut grid = build_grid(&tris_m, self.nominal, cfg_divisions(cfg));

        // Voxelise (U-2 reading: even-odd +Z ray casting at voxel centres).
        grid.voxelize(&tris_m)?;

        // §2.8: undercut statistics always run inside the extended path; the
        // four workers run only when their rule is enabled.
        if self.mould_results_to_create != 1 {
            // The normal (non-extended) path builds a different result type
            // that Design Advice never requests; the grid is still produced.
            self.grid = Some(grid);
            return Ok(RunResult::Ok);
        }

        let mut results = MouldResultsExt::new(&grid, &input.triangles);

        // Undercut scan + filter + statistics (always).
        let undercut = inspect_undercuts(&grid);
        self.undercut_pct = undercut.percentage;

        // Enabled rules (first name match, case-sensitive; unmatched ignored).
        let mut enabled = [false; 4];
        for rule in rules {
            let idx = RULE_NAMES.iter().position(|n| *n == rule.name.as_str());
            if let Some(i) = idx {
                self.rule_enabled[i] = rule.enabled;
                enabled[i] = rule.enabled;
            }
        }

        if enabled[3] {
            // WallThickness.
            run_wall_thickness(&grid, cfg, self.nominal, &mut results);
        }
        if enabled[0] {
            // DraftAngle.
            self.draft_pct = run_draft_angle(&tris_m, cfg, &mut results);
        }
        if enabled[2] {
            // Undercuts: the worker copies the filtered Z list into the
            // results and sets the undercut bit.
            results.set_undercut_ids(&undercut.lists[2], true);
        }
        if enabled[1] {
            // KnifeEdge.
            run_knife_edge(&grid, &tris_m, cfg, &mut results);
        }

        self.grid = Some(grid);
        self.results_ext = Some(results);
        Ok(RunResult::Ok)
    }
}

/// The division limits the grid sizing uses (§2.6): the caller's config does
/// not carry them; they come from the environment.
fn cfg_divisions(cfg: &InspectorConfig) -> (usize, usize) {
    let _ = cfg;
    env_bounds(None, None).unwrap_or((DEFAULT_MAX_DIVISIONS, DEFAULT_MIN_DIVISIONS))
}

// ---------------------------------------------------------------------------
// §2.6 environment variables
// ---------------------------------------------------------------------------

/// `std::stoi`-like parsing (ext §2.6): leading whitespace and a sign are
/// accepted, parsing stops at the first non-digit (`"100abc"` → 100), no
/// digits at all is an invalid-argument error and a value outside the 32-bit
/// `long` range is an out-of-range error.
fn parse_stoi(raw: &str) -> Result<i64, SimError> {
    let bytes = raw.as_bytes();
    let mut i = 0;
    while i < bytes.len() && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    let mut sign = 1i64;
    if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
        if bytes[i] == b'-' {
            sign = -1;
        }
        i += 1;
    }
    let mut value: i64 = 0;
    let mut digits = 0;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        digits += 1;
        // ERANGE check on the running value (32-bit long range).
        value = value
            .saturating_mul(10)
            .saturating_add((bytes[i] - b'0') as i64);
        if value > 2_147_483_648 {
            return Err(SimError::new(
                ErrorCode::BadApiCall,
                "division value out of range (ERANGE)",
            ));
        }
        i += 1;
    }
    if digits == 0 {
        return Err(SimError::new(
            ErrorCode::BadApiCall,
            "no digits in division value (invalid_argument)",
        ));
    }
    Ok(sign * value)
}

/// Parse one division variable (ext §2.6): unset or empty keeps the default;
/// a parse failure propagates; a parsed value inside `[lo, hi]` replaces the
/// default; any other number is ignored (default kept).
fn parse_divisions(
    raw: Option<&str>,
    default: usize,
    (lo, hi): (usize, usize),
) -> Result<usize, SimError> {
    let Some(raw) = raw else {
        return Ok(default);
    };
    if raw.is_empty() {
        return Ok(default);
    }
    let parsed = parse_stoi(raw)?;
    if parsed < 0 {
        return Ok(default);
    }
    let v = parsed as usize;
    if (lo..=hi).contains(&v) {
        Ok(v)
    } else {
        Ok(default)
    }
}

/// The grid-division limits from the environment (ext §2.6):
/// `MFLO_KRYPTON_MAX_MESH_DIVISIONS` (default 1024, accepted [64, 2048]) and
/// `MFLO_KRYPTON_MIN_MESH_DIVISIONS` (default 96, accepted [32, 256]).
/// [`std::env::var`] is read directly; pass explicit values through
/// [`parse_divisions`] for tests.
pub fn env_bounds(
    max_raw: Option<&str>,
    min_raw: Option<&str>,
) -> Result<(usize, usize), SimError> {
    let max = parse_divisions(max_raw, DEFAULT_MAX_DIVISIONS, MAX_DIVISIONS_RANGE)?;
    let min = parse_divisions(min_raw, DEFAULT_MIN_DIVISIONS, MIN_DIVISIONS_RANGE)?;
    Ok((max, min))
}

/// The thread count the voxeliser requests (ext §2.6): `omp_get_num_procs()`
/// when unthreaded-irrelevant, replaced (not capped) by `atoi(
/// OMP_THREAD_LIMIT)` when the variable is set — a non-numeric value gives 0.
/// `atoi` stops at the first non-digit; no digits gives 0.
#[must_use]
pub fn omp_thread_limit(raw: Option<&str>, procs: usize) -> usize {
    let Some(raw) = raw else {
        return procs;
    };
    let bytes = raw.as_bytes();
    let mut i = 0;
    while i < bytes.len() && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    let mut sign = 1i64;
    if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
        if bytes[i] == b'-' {
            sign = -1;
        }
        i += 1;
    }
    let mut value: i64 = 0;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        value = value
            .saturating_mul(10)
            .saturating_add((bytes[i] - b'0') as i64);
        if value > 2_147_483_647 {
            value = 2_147_483_647;
        }
        i += 1;
    }
    (sign * value).max(0) as usize
}

// ---------------------------------------------------------------------------
// §2.4 alignment rotation
// ---------------------------------------------------------------------------

/// The alignment angle in degrees: `−acos(p·z) × 57.2957795131`, with `p` as
/// stored (unnormalised). A dot product outside `[-1, 1]` yields NaN, which
/// fails both magnitude tests and lands in the anti-parallel branch (§2.4).
fn alignment_angle_deg(p: [f64; 3]) -> f64 {
    let dot = p[0] * 0.0 + p[1] * 0.0 + p[2] * 1.0;
    -dot.acos() * RAD_TO_DEG_PRODUCT
}

fn identity_matrix() -> [[f64; 3]; 3] {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

/// The alignment rotation matrix (§2.4), a 3×3 row-major array in the
/// product's vector-times-matrix layout:
/// `[0] = (1−c)k_x² + c`, `[1] = (1−c)k_x k_y − s k_z`,
/// `[2] = (1−c)k_x k_z + s k_y`, `[4] = (1−c)k_x k_y + s k_z`,
/// `[5] = (1−c)k_y² + c`, `[6] = (1−c)k_y k_z − s k_x`,
/// `[8] = (1−c)k_x k_z − s k_y`, `[9] = (1−c)k_y k_z + s k_x`,
/// `[10] = (1−c)k_z² + c`.
fn alignment_matrix(p: [f64; 3]) -> [[f64; 3]; 3] {
    let a_deg = alignment_angle_deg(p);
    let a = a_deg.abs();
    if a <= ALIGN_PARALLEL_EPS {
        return identity_matrix();
    }
    if (180.0 - a).abs() >= ALIGN_ANTI_PARALLEL_EPS {
        // k = normalise(p × z); the product divides unconditionally, so a
        // zero cross product gives three NaNs and a NaN length, which fails
        // the length test and keeps the identity (§2.13 item 5).
        let k_raw = cross(p, PULL_DIR_DEFAULT);
        let raw_len = norm(k_raw);
        let k = [k_raw[0] / raw_len, k_raw[1] / raw_len, k_raw[2] / raw_len];
        let k_len = norm(k);
        let rotate = k_len > ROT_AXIS_EPS;
        if !rotate {
            return identity_matrix();
        }
        // The angle is converted with the single-precision-derived constant.
        let angle = a_deg * DEG_TO_RAD_PRODUCT;
        let c = angle.cos();
        let s = angle.sin();
        let t = 1.0 - c;
        [
            [
                t * k[0] * k[0] + c,
                t * k[0] * k[1] - s * k[2],
                t * k[0] * k[2] + s * k[1],
            ],
            [
                t * k[0] * k[1] + s * k[2],
                t * k[1] * k[1] + c,
                t * k[1] * k[2] - s * k[0],
            ],
            [
                t * k[0] * k[2] - s * k[1],
                t * k[1] * k[2] + s * k[0],
                t * k[2] * k[2] + c,
            ],
        ]
    } else {
        // Anti-parallel: identity with [0] and [10] set to −1 (a 180° turn
        // about Y: x → −x, z → −z).
        let mut m = identity_matrix();
        m[0][0] = -1.0;
        m[2][2] = -1.0;
        m
    }
}

/// Vector-times-matrix application: `v'_j = Σ_i v_i · M[i][j]` (§2.4 layout).
fn multiply_vector_matrix(v: [f64; 3], m: &[[f64; 3]; 3]) -> [f64; 3] {
    [
        v[0] * m[0][0] + v[1] * m[1][0] + v[2] * m[2][0],
        v[0] * m[0][1] + v[1] * m[1][1] + v[2] * m[2][1],
        v[0] * m[0][2] + v[1] * m[1][2] + v[2] * m[2][2],
    ]
}

// ---------------------------------------------------------------------------
// §2.5 nominal thickness
// ---------------------------------------------------------------------------

/// The nominal thickness (§2.5):
/// `((3.9 × exp((10.37 − (A / V) × D) × 0.09) + 2.1) × V) / A`, evaluated in
/// exactly this operation order, with `A` the total triangle area, `V` the
/// signed volume (sum of the scalar triple products divided by 6; reversed
/// winding gives a negative `V`) and `D` the bounding-box diagonal length.
/// Zero area or volume produces IEEE infinities/NaN that propagate into the
/// grid sizing, as in the product.
fn compute_nominal(tris_m: &[[f64; 9]]) -> f64 {
    let mut area = 0.0f64;
    let mut volume = 0.0f64;
    let mut min = [f64::MAX; 3];
    let mut max = [f64::MIN; 3];
    for row in tris_m {
        let p1 = [row[0], row[1], row[2]];
        let p2 = [row[3], row[4], row[5]];
        let p3 = [row[6], row[7], row[8]];
        for p in [p1, p2, p3] {
            for i in 0..3 {
                if p[i] < min[i] {
                    min[i] = p[i];
                }
            }
        }
        for p in [p1, p2, p3] {
            for i in 0..3 {
                if p[i] > max[i] {
                    max[i] = p[i];
                }
            }
        }
        let u = [p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]];
        let w = [p3[0] - p1[0], p3[1] - p1[1], p3[2] - p1[2]];
        let cr = cross(u, w);
        area += norm(cr) * 0.5;
        let c12 = cross(p1, p2);
        volume += (c12[0] * p3[0] + c12[1] * p3[1] + c12[2] * p3[2]) / 6.0;
    }
    let d = norm([max[0] - min[0], max[1] - min[1], max[2] - min[2]]);
    let av = area / volume;
    let inner = (NOMINAL_D_SCALE - av * d) * NOMINAL_EXP_SCALE;
    ((NOMINAL_K * inner.exp() + NOMINAL_M) * volume) / area
}
// ---------------------------------------------------------------------------
// §2.5 grid sizing and the voxel grid
// ---------------------------------------------------------------------------

/// The sized voxel grid (§2.5): division counts, voxel edge, centred origin,
/// the per-voxel code array (§2.7) and the per-voxel thickness payload.
///
/// Indexing is `index = x + n_x · y + (n_x · n_y) · z` (x fastest). Voxel `i`
/// covers `[origin + i·h, origin + (i+1)·h)` per axis; its centre is
/// `origin + (i + 0.5)·h`.
#[derive(Debug, Clone)]
pub struct VoxelGrid {
    /// Divisions per axis (x fastest).
    pub n: [usize; 3],
    /// The voxel edge in metres.
    pub h: f64,
    /// The grid origin in metres (centred on the bounding box).
    pub origin: [f64; 3],
    /// Per-voxel codes (§2.7): 0 outside, `0xF0` class A (interior),
    /// `0xF1` class B (surface layer), `0xFB` the knife-edge marker.
    pub codes: Vec<u8>,
    /// Per-voxel wall thickness in metres (0 where not solid). The exact
    /// thickness algorithm is U-2; this port writes the shortest axis-aligned
    /// solid run through the voxel times `h` (see [`VoxelGrid::compute_thickness`]).
    pub thickness: Vec<f64>,
}

impl VoxelGrid {
    /// Total voxel count.
    #[must_use]
    pub fn len(&self) -> usize {
        self.codes.len()
    }

    /// Whether the grid is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.codes.is_empty()
    }

    /// The linear index of voxel coordinates, `x + n_x·y + (n_x·n_y)·z`.
    #[must_use]
    pub const fn index(&self, x: usize, y: usize, z: usize) -> usize {
        x + self.n[0] * y + self.n[0] * self.n[1] * z
    }

    /// The voxel coordinates of a linear index.
    #[must_use]
    pub fn coords(&self, index: usize) -> (usize, usize, usize) {
        (
            index % self.n[0],
            (index / self.n[0]) % self.n[1],
            index / (self.n[0] * self.n[1]),
        )
    }

    /// The linear index of a point in metres, truncated per axis
    /// (`trunc((p − origin) / h)`), or `None` when the point lies outside the
    /// grid (§2.7 index rule).
    #[must_use]
    pub fn index_of_point(&self, p: [f64; 3]) -> Option<usize> {
        let mut c = [0isize; 3];
        for i in 0..3 {
            let v = ((p[i] - self.origin[i]) / self.h).floor();
            if !(0.0..self.n[i] as f64).contains(&v) {
                return None;
            }
            c[i] = v as isize;
        }
        Some(self.index(c[0] as usize, c[1] as usize, c[2] as usize))
    }

    /// The code at a linear index, or 0 when out of range (the port's stand-in
    /// for the product's unbounded neighbour reads).
    #[must_use]
    pub fn code_at(&self, index: isize) -> u8 {
        if index >= 0 && (index as usize) < self.codes.len() {
            self.codes[index as usize]
        } else {
            0
        }
    }

    /// Whether the voxel at a linear index is solid (code ≥ `0xF0`).
    #[must_use]
    pub fn is_solid(&self, index: usize) -> bool {
        self.codes.get(index).copied().unwrap_or(0) >= VOXEL_SOLID_A
    }

    /// Voxelise the metre-space triangles into this grid (U-2 reading:
    /// even-odd ray casting in +Z at every voxel centre), then run the class-A
    /// row walk of §2.7 and the thickness payload.
    ///
    /// Voxelize succeeds iff at least one voxel is classified solid; the
    /// product throws a "voxel mesh could not be built" error otherwise and
    /// the exception propagates out of [`Engine::run`].
    pub fn voxelize(&mut self, tris_m: &[[f64; 9]]) -> Result<(), SimError> {
        self.codes = vec![0; self.n[0] * self.n[1] * self.n[2]];
        let (nx, ny, nz) = (self.n[0], self.n[1], self.n[2]);
        // Even-odd +Z ray casting at the voxel centres.
        for z in 0..nz {
            let pz = self.origin[2] + (z as f64 + 0.5) * self.h;
            for y in 0..ny {
                let py = self.origin[1] + (y as f64 + 0.5) * self.h;
                for x in 0..nx {
                    let px = self.origin[0] + (x as f64 + 0.5) * self.h;
                    let mut crossings = 0usize;
                    for row in tris_m {
                        // Project the triangle into XY; skip degenerate
                        // projections (measure-zero grazes). Count only the
                        // crossings above the voxel centre: a +Z ray from the
                        // centre meets the closed surface an odd number of
                        // times exactly inside. The crossing z is the
                        // barycentric blend of the vertex z's.
                        let (x1, y1) = (row[0], row[1]);
                        let (x2, y2) = (row[3], row[4]);
                        let (x3, y3) = (row[6], row[7]);
                        let den = (y2 - y3) * (x1 - x3) + (x3 - x2) * (y1 - y3);
                        if den == 0.0 {
                            continue;
                        }
                        let a = ((y2 - y3) * (px - x3) + (x3 - x2) * (py - y3)) / den;
                        let b = ((y3 - y1) * (px - x3) + (x1 - x3) * (py - y3)) / den;
                        if a >= 0.0 && b >= 0.0 && a + b <= 1.0 {
                            // A centre exactly on an edge shared by two
                            // coplanar triangles would be claimed by both and
                            // flip the parity into a hole; the triangle whose
                            // traversal of the claimed edge runs in the
                            // canonical direction (+x, or +y when x is equal)
                            // owns it, a strictly interior point owns it
                            // unconditionally.
                            let (ex, ey) = if a == 0.0 {
                                (x3 - x2, y3 - y2)
                            } else if b == 0.0 {
                                (x1 - x3, y1 - y3)
                            } else if a + b == 1.0 {
                                (x2 - x1, y2 - y1)
                            } else {
                                (1.0, 0.0)
                            };
                            if ex > 0.0 || (ex == 0.0 && ey > 0.0) {
                                let zc = a * row[2] + b * row[5] + (1.0 - a - b) * row[8];
                                if zc > pz {
                                    crossings += 1;
                                }
                            }
                        }
                    }
                    if crossings % 2 == 1 {
                        let idx = self.index(x, y, z);
                        self.codes[idx] = VOXEL_SURFACE;
                    }
                }
            }
        }
        // §2.7 success test: at least one solid voxel, else the voxel mesh
        // could not be built.
        if !self.codes.iter().any(|&c| c >= VOXEL_SOLID_A) {
            return Err(SimError::new(
                ErrorCode::OperationFailed,
                "the voxel mesh could not be built",
            ));
        }
        self.row_walk();
        self.compute_thickness();
        Ok(())
    }

    /// The §2.7 class-A walk: lower any voxel with code `> 0xF0` to exactly
    /// `0xF0` when all six axis neighbours have codes ≥ `0xF0`.
    ///
    /// The product walks only the rows carrying a row marker of 1 and skips
    /// index 0 on each axis (U-2: the marker is a voxeliser-internal VTK
    /// artifact); the port walks every voxel and treats an out-of-range
    /// neighbour as non-solid, which leaves the grid-boundary layer at its
    /// class-B code exactly as the skip does. Lowering never changes a code
    /// that stays ≥ `0xF0`, so the walk is order-independent.
    fn row_walk(&mut self) {
        let (nx, ny) = (self.n[0], self.n[1]);
        let total = self.codes.len();
        for i in 0..total {
            if self.codes[i] <= VOXEL_SOLID_A {
                continue;
            }
            let six = [
                self.code_at(i as isize - 1),
                self.code_at(i as isize + 1),
                self.code_at(i as isize - nx as isize),
                self.code_at(i as isize + nx as isize),
                self.code_at(i as isize - (nx * ny) as isize),
                self.code_at(i as isize + (nx * ny) as isize),
            ];
            if six.iter().all(|&c| c >= VOXEL_SOLID_A) {
                self.codes[i] = VOXEL_SOLID_A;
            }
        }
    }

    /// The per-voxel thickness payload (U-2 reading).
    ///
    /// The product's thickness search is a backed-up marching search with an
    /// evaluator (U-2); this port writes, for every solid voxel, the length of
    /// the **shortest axis-aligned solid run** through the voxel times `h` —
    /// the wall thickness of a plate along its thin axis, which is what the
    /// §2.8.4 classes and the differential box tests need. Non-solid voxels
    /// get 0.
    fn compute_thickness(&mut self) {
        let (nx, ny, nz) = (self.n[0], self.n[1], self.n[2]);
        self.thickness = vec![0.0; self.codes.len()];
        if nx == 0 || ny == 0 || nz == 0 {
            return;
        }
        // Shortest solid-run length through each voxel, over the three axes.
        let mut min_run = vec![usize::MAX; self.codes.len()];
        // Lines along X, one per (y, z).
        for z in 0..nz {
            for y in 0..ny {
                let base = self.index(0, y, z);
                let mut start = 0usize;
                for x in 0..=nx {
                    let solid = x < nx && self.is_solid(base + x);
                    if !solid {
                        for k in start..x {
                            min_run[base + k] = (x - start).min(min_run[base + k]);
                        }
                        start = x + 1;
                    }
                }
            }
        }
        // Lines along Y, one per (x, z).
        for z in 0..nz {
            for x in 0..nx {
                let mut start = 0usize;
                for y in 0..=ny {
                    let solid = y < ny && self.is_solid(self.index(x, y, z));
                    if !solid {
                        for k in start..y {
                            let idx = self.index(x, k, z);
                            min_run[idx] = (y - start).min(min_run[idx]);
                        }
                        start = y + 1;
                    }
                }
            }
        }
        // Lines along Z, one per (x, y).
        for y in 0..ny {
            for x in 0..nx {
                let mut start = 0usize;
                for z in 0..=nz {
                    let solid = z < nz && self.is_solid(self.index(x, y, z));
                    if !solid {
                        for k in start..z {
                            let idx = self.index(x, y, k);
                            min_run[idx] = (z - start).min(min_run[idx]);
                        }
                        start = z + 1;
                    }
                }
            }
        }
        for i in 0..self.codes.len() {
            if self.is_solid(i) {
                self.thickness[i] = min_run[i] as f64 * self.h;
            }
        }
    }
}

/// Size the voxel grid for the metre-space triangles (§2.5), literally:
/// `h = nominal / 5` (forced 1 when the divisor is ≤ 0), `n_i = int(extent_i /
/// h + 5.6)` truncated toward zero, `m = max(n) − 5` (negative `n` treated as
/// 0), the `m`-vs-limits scale and the double-precision cell-count limits with
/// the double 1/3 power, then the recompute when `s ≠ 1`, and the centred
/// origin `o_i = ((max_i + min_i) − n_i·h) / 2`.
///
/// `m / minDiv` and `m / maxDiv` are read as double divisions (the spec's
/// formula with a double scale factor; an integer division would make every
/// small body degenerate to `h = 0`). NaN/zero nominal propagates through `h`
/// into zero-sized grids, which [`VoxelGrid::voxelize`] then rejects.
fn build_grid(tris_m: &[[f64; 9]], nominal: f64, (max_div, min_div): (usize, usize)) -> VoxelGrid {
    let mut min = [f64::MAX; 3];
    let mut max = [f64::MIN; 3];
    for row in tris_m {
        for k in 0..3 {
            let p = [row[k * 3], row[k * 3 + 1], row[k * 3 + 2]];
            for i in 0..3 {
                if p[i] < min[i] {
                    min[i] = p[i];
                }
                if p[i] > max[i] {
                    max[i] = p[i];
                }
            }
        }
    }
    let k = VOXEL_DIVISOR_K;
    let mut h = if k <= 0.0 { 1.0 } else { nominal / k };
    let extents = [max[0] - min[0], max[1] - min[1], max[2] - min[2]];
    let mut n = [0usize; 3];
    for i in 0..3 {
        n[i] = (extents[i] / h + GRID_PADDING) as usize;
    }
    let m = n.iter().copied().max().unwrap_or(0) as f64 - 5.0;
    let mut s = 1.0f64;
    if m < min_div as f64 {
        s = m / min_div as f64;
    } else if m > max_div as f64 {
        s = m / max_div as f64;
    }
    // Cell-count limits: 10·divisions² in 32-bit integers, then converted;
    // N in double precision.
    let n_prod = n[0] as f64 * n[1] as f64 * n[2] as f64;
    let lim_max = ((SCALE_BASE_MULT as usize) * max_div * max_div) as i32 as f64;
    let lim_min = ((SCALE_BASE_MULT as usize) * min_div * min_div) as i32 as f64;
    if n_prod > lim_max {
        s = s.max((n_prod / lim_max).powf(CBRITIC_EXP));
    } else if n_prod < lim_min {
        s = s.min((n_prod / lim_min).powf(CBRITIC_EXP));
    }
    if s != 1.0 {
        h *= s;
        for i in 0..3 {
            n[i] = (extents[i] / h + GRID_PADDING) as usize;
        }
    }
    let origin = [
        ((max[0] + min[0]) - n[0] as f64 * h) / 2.0,
        ((max[1] + min[1]) - n[1] as f64 * h) / 2.0,
        ((max[2] + min[2]) - n[2] as f64 * h) / 2.0,
    ];
    VoxelGrid {
        n,
        h,
        origin,
        codes: vec![],
        thickness: vec![],
    }
}

// ---------------------------------------------------------------------------
// §2.8.1 Undercut inspection
// ---------------------------------------------------------------------------

/// The undercut scan result (§2.8.1): the three axis percentages and the
/// three filtered candidate lists (the Z list is the one the host reads).
#[derive(Debug, Clone)]
pub struct UndercutScan {
    /// Per-axis percentage `undercutLines × 100 / materialLines`, 0 when the
    /// axis has no material lines.
    pub percentage: [f64; 3],
    /// Filtered candidate lists per axis, scan order preserved.
    pub lists: [Vec<usize>; 3],
}

/// The §2.8.1 undercut scan: for each axis, every grid line parallel to it is
/// scanned in increasing coordinate order; the two transverse coordinates run
/// over `1 … n−1` (index 0 skipped) and the X scan starts at x = 0 while the Y
/// and Z scans start at index 1 along the scan axis. A solid voxel after at
/// least one gap (`g > 0`) is a candidate; the per-line end statistics give
/// the percentage; each candidate list is then filtered against the axis's
/// scratch mask in list order, with drops updating the mask immediately.
fn inspect_undercuts(grid: &VoxelGrid) -> UndercutScan {
    let (nx, ny, nz) = (grid.n[0], grid.n[1], grid.n[2]);
    let mut percentage = [0.0f64; 3];
    let mut lists: [Vec<usize>; 3] = [Vec::new(), Vec::new(), Vec::new()];
    for axis in 0..3 {
        // The scan-axis start: X starts at 0, Y and Z at index 1.
        let scan_start = if axis == 0 { 0 } else { 1 };
        let mut material_lines = 0usize;
        let mut undercut_lines = 0usize;
        let mut mask = vec![0u8; grid.len()];
        let mut raw: Vec<usize> = Vec::new();
        // Transverse coordinate ranges (index 0 of each transverse axis is
        // skipped); the scan axis runs over its full range from scan_start.
        let ranges: [[usize; 2]; 3] = [
            [scan_start, nx.saturating_sub(1)],
            [1, ny.saturating_sub(1)],
            [1, nz.saturating_sub(1)],
        ];
        let r0 = ranges[(axis + 1) % 3];
        let r1 = ranges[(axis + 2) % 3];
        for c0 in r0[0]..=r0[1] {
            for c1 in r1[0]..=r1[1] {
                let mut g = 0usize;
                let mut prev_solid = false;
                for s in scan_start..=ranges[axis][1] {
                    let idx = match axis {
                        0 => grid.index(s, c0, c1),
                        1 => grid.index(c0, s, c1),
                        _ => grid.index(c0, c1, s),
                    };
                    if grid.is_solid(idx) {
                        prev_solid = true;
                        if g > 0 {
                            raw.push(idx);
                            mask[idx] = 1;
                        }
                    } else {
                        if prev_solid {
                            g += 1;
                        }
                        prev_solid = false;
                    }
                }
                if g > 0 {
                    material_lines += 1;
                    if g > 1 {
                        undercut_lines += 1;
                    }
                }
            }
        }
        percentage[axis] = if material_lines == 0 {
            0.0
        } else {
            undercut_lines as f64 * 100.0 / material_lines as f64
        };
        // The filter (§2.8.1): prev-offset and the four lateral offsets per
        // axis; the lateral test applies only to codes ≥ 0xF8.
        let prev_off: isize = match axis {
            0 => -1,
            1 => -(nx as isize),
            _ => -((nx * ny) as isize),
        };
        let lateral: [isize; 4] = match axis {
            0 => [
                nx as isize,
                -(nx as isize),
                (nx * ny) as isize,
                -((nx * ny) as isize),
            ],
            1 => [1, -1, (nx * ny) as isize, -((nx * ny) as isize)],
            _ => [1, -1, nx as isize, -((nx * ny) as isize)],
        };
        let mut kept = 0usize;
        for i in 0..raw.len() {
            let v = raw[i];
            let code = grid.codes[v];
            if code >= 0xF8 {
                let mut open = 0usize;
                let mut held = 0usize;
                for &off in &lateral {
                    let nb = v as isize + off;
                    let c = grid.code_at(nb);
                    if c < VOXEL_SOLID_A {
                        open += 1;
                    } else if nb >= 0 && (nb as usize) < mask.len() && mask[nb as usize] == 1 {
                        held += 1;
                    }
                }
                if open > 0 && held == 0 {
                    mask[v] = 0;
                    continue;
                }
            }
            let prev_code = grid.code_at(v as isize + prev_off);
            let prev_marked = {
                let p = v as isize + prev_off;
                p >= 0 && (p as usize) < mask.len() && mask[p as usize] == 1
            };
            if prev_code < VOXEL_SOLID_A || prev_marked {
                raw[kept] = v;
                kept += 1;
            } else {
                mask[v] = 0;
            }
        }
        raw.truncate(kept);
        lists[axis] = raw;
    }
    UndercutScan { percentage, lists }
}

// ---------------------------------------------------------------------------
// §2.8.2 Draft-angle inspection
// ---------------------------------------------------------------------------

/// The §2.8.2 draft-angle inspection, run for axes 0, 1, 2: every triangle
/// with `|n[axis]| < threshold` is flagged with its `|n[axis]|` as value, and
/// the axis percentage is `Σ flagged area × 100 / total area` (the total area
/// divides without a guard). Returns the three axis percentages; the Z list
/// (ids and float values) goes to the results' draft setter.
fn run_draft_angle(
    tris_m: &[[f64; 9]],
    cfg: &InspectorConfig,
    results: &mut MouldResultsExt,
) -> [f64; 3] {
    let threshold = cfg.draft_threshold(cfg.default_draft_angle);
    let mut total_area = 0.0f64;
    let mut normals = Vec::with_capacity(tris_m.len());
    let mut areas = Vec::with_capacity(tris_m.len());
    for row in tris_m {
        let p1 = [row[0], row[1], row[2]];
        let p2 = [row[3], row[4], row[5]];
        let p3 = [row[6], row[7], row[8]];
        let u = [p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]];
        let w = [p3[0] - p1[0], p3[1] - p1[1], p3[2] - p1[2]];
        let cr = cross(u, w);
        let len = norm(cr);
        areas.push(len * 0.5);
        total_area += len * 0.5;
        // Vertex::normalise divides by the length unconditionally: a zero-area
        // triangle gives a NaN normal, which the strict `<` test never flags.
        normals.push([cr[0] / len, cr[1] / len, cr[2] / len]);
    }
    let mut percentages = [0.0f64; 3];
    for axis in 0..3 {
        let mut ids: Vec<usize> = Vec::new();
        let mut values: Vec<f32> = Vec::new();
        let mut flagged_area = 0.0f64;
        for (i, n) in normals.iter().enumerate() {
            let component = n[axis].abs();
            if component < threshold {
                ids.push(i);
                values.push(component as f32);
                flagged_area += areas[i];
            }
        }
        percentages[axis] = flagged_area * 100.0 / total_area;
        if axis == 2 {
            results.set_draft_ids(&ids, &values, true);
        }
    }
    percentages
}

// ---------------------------------------------------------------------------
// §2.8.3 Knife-edge inspection
// ---------------------------------------------------------------------------

/// The midpoint of two points.
fn midpoint(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        (a[0] + b[0]) / 2.0,
        (a[1] + b[1]) / 2.0,
        (a[2] + b[2]) / 2.0,
    ]
}

/// The coordinate-wise centroid `((B + A) + C) / 3` in double precision
/// (ext §2.8.3 leaf emission).
fn centroid(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> [f64; 3] {
    [
        ((b[0] + a[0]) + c[0]) / 3.0,
        ((b[1] + a[1]) + c[1]) / 3.0,
        ((b[2] + a[2]) + c[2]) / 3.0,
    ]
}

/// The recursive sample-point generator (§2.8.3): for the
/// triangle ABC with the midpoints D (AB), E (BC) and F (CA), the long edges
/// (`edge_length / spacing > 1.5`, strict) select the ordered child triples
/// from the traced table; a triangle with no long edge is a leaf and emits its
/// centroid. The recursion re-evaluates the three edges at every level.
fn emit_samples(a: [f64; 3], b: [f64; 3], c: [f64; 3], spacing: f64, out: &mut Vec<[f64; 3]>) {
    let long_ab = norm([b[0] - a[0], b[1] - a[1], b[2] - a[2]]) / spacing > KNIFE_EDGE_SPLIT_RATIO;
    let long_bc = norm([c[0] - b[0], c[1] - b[1], c[2] - b[2]]) / spacing > KNIFE_EDGE_SPLIT_RATIO;
    let long_ca = norm([a[0] - c[0], a[1] - c[1], a[2] - c[2]]) / spacing > KNIFE_EDGE_SPLIT_RATIO;
    if !long_ab && !long_bc && !long_ca {
        out.push(centroid(a, b, c));
        return;
    }
    let d = midpoint(a, b);
    let e = midpoint(b, c);
    let f = midpoint(c, a);
    // The ordered child triples of the traced table (depth-first); each child
    // is itself re-evaluated by the recursion.
    match (long_ab, long_bc, long_ca) {
        (true, false, false) => {
            emit_samples(b, c, d, spacing, out);
            emit_samples(a, d, c, spacing, out);
        }
        (false, true, false) => {
            emit_samples(a, b, e, spacing, out);
            emit_samples(c, a, e, spacing, out);
        }
        (false, false, true) => {
            emit_samples(a, b, f, spacing, out);
            emit_samples(b, c, f, spacing, out);
        }
        (true, true, false) => {
            emit_samples(b, e, d, spacing, out);
            emit_samples(a, d, e, spacing, out);
            emit_samples(c, a, e, spacing, out);
        }
        (true, false, true) => {
            emit_samples(b, c, d, spacing, out);
            emit_samples(a, d, f, spacing, out);
            emit_samples(c, f, d, spacing, out);
        }
        (false, true, true) => {
            emit_samples(a, b, e, spacing, out);
            emit_samples(a, e, f, spacing, out);
            emit_samples(c, f, e, spacing, out);
        }
        (true, true, true) => {
            emit_samples(b, e, d, spacing, out);
            emit_samples(a, d, f, spacing, out);
            emit_samples(c, f, e, spacing, out);
            emit_samples(d, e, f, spacing, out);
        }
        (false, false, false) => {}
    }
}

/// The §2.8.3 knife-edge inspection: `steps = int(t/h) + 1`, `step = t/steps`
/// computed **before** `steps` is raised to at least 2; every triangle emits
/// sample points by the recursive helper (spacing `4h`); each sample point
/// whose voxel index is positive and not yet flagged marches along the
/// triangle normal (moving one `step` first when the start voxel is `0xF0`)
/// and records the start voxel when it reaches `0xF0` (or `0xFB` after at
/// least one gap) within `1.01 × t`.
///
/// The product processes the triangles in four contiguous quarters; the
/// quartering is a thread-split artifact and does not change any recorded
/// result, so the port walks the triangles in order.
fn run_knife_edge(
    grid: &VoxelGrid,
    tris_m: &[[f64; 9]],
    cfg: &InspectorConfig,
    results: &mut MouldResultsExt,
) {
    let t = cfg.knife_edge_thickness;
    let mut steps = (t / grid.h) as usize + 1;
    let step = t / steps as f64;
    if steps < 2 {
        steps = 2;
    }
    let spacing = KNIFE_EDGE_SAMPLE_SPACING_MULT * grid.h;
    let mut ids: Vec<usize> = Vec::new();
    let mut values: Vec<f32> = Vec::new();
    let mut flagged = vec![false; grid.len()];
    for row in tris_m {
        let a = [row[0], row[1], row[2]];
        let b = [row[3], row[4], row[5]];
        let c = [row[6], row[7], row[8]];
        let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let w = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let cr = cross(u, w);
        let len = norm(cr);
        let normal = [cr[0] / len, cr[1] / len, cr[2] / len];
        let mut points: Vec<[f64; 3]> = Vec::new();
        emit_samples(a, b, c, spacing, &mut points);
        for p in points {
            let Some(start) = grid.index_of_point(p) else {
                continue;
            };
            if start == 0 || flagged[start] {
                continue;
            }
            // March along the normal.
            let mut pos = p;
            if grid.codes[start] == VOXEL_SOLID_A {
                pos = [
                    pos[0] + normal[0] * step,
                    pos[1] + normal[1] * step,
                    pos[2] + normal[2] * step,
                ];
            }
            let mut gaps = 0usize;
            let mut hit: Option<f64> = None;
            for _ in 0..steps {
                let Some(idx) = grid.index_of_point(pos) else {
                    break; // leaving the grid stops the march
                };
                let code = grid.codes[idx];
                if code == VOXEL_SOLID_A || (code == VOXEL_KNIFE_MARKER && gaps >= 1) {
                    hit = Some((gaps + 1) as f64 * step);
                    break;
                }
                if code < 2 {
                    gaps += 1;
                }
                pos = [
                    pos[0] + normal[0] * step,
                    pos[1] + normal[1] * step,
                    pos[2] + normal[2] * step,
                ];
            }
            if let Some(d) = hit.filter(|d| *d <= KNIFE_EDGE_HIT_FACTOR * t) {
                flagged[start] = true;
                ids.push(start);
                values.push(d as f32);
            }
        }
    }
    results.set_knife_ids(&ids, &values, true);
}

// ---------------------------------------------------------------------------
// §2.8.4 Wall-thickness inspection
// ---------------------------------------------------------------------------

/// The §2.8.4 wall-thickness inspection. The engine-side parameters are
/// computed in double and converted to `float`; every comparison runs on the
/// `float` values, and the traced branch structure decides the NaN behaviour:
/// a NaN thickness falls into "far too thin" (the else of `p3 <= t`) and into
/// extreme thin (the else of `p7 <= t`), and is never flagged for variation.
/// Voxels outside `[n_x·n_y, total − n_x·n_y)` (the first and last Z layers)
/// are skipped; a voxel is examined when its code is `> 0xF0`, or `0xF0` and
/// `thicknessOnSurfaceOnly` is false.
fn run_wall_thickness(
    grid: &VoxelGrid,
    cfg: &InspectorConfig,
    nominal: f64,
    results: &mut MouldResultsExt,
) {
    let n = nominal as f32;
    let p3 = (0.5 * nominal) as f32;
    let p4 = (0.8 * nominal) as f32;
    let p5 = (1.5 * nominal) as f32;
    let p6 = (1.2 * nominal) as f32;
    let p7 = ((cfg.extreme_min - WALL_TOL_MM) * MM_TO_M) as f32;
    let p8 = ((cfg.extreme_max + WALL_TOL_MM) * MM_TO_M) as f32;
    let p9 = n;
    let p10 = cfg.wall_variation_range as f32;
    let p11 = cfg.thickness_on_surface_only;
    let nxny = grid.n[0] * grid.n[1];
    let end = grid.len().saturating_sub(nxny);
    let mut thin_ids: Vec<usize> = Vec::new();
    let mut thick_ids: Vec<usize> = Vec::new();
    let mut variation_ids: Vec<usize> = Vec::new();
    for i in nxny..end {
        let code = grid.codes[i];
        if !(code > VOXEL_SOLID_A || (code == VOXEL_SOLID_A && !p11)) {
            continue;
        }
        let t = grid.thickness[i] as f32;
        // The four mutually exclusive classes (none consumed by the host).
        if p3 <= t {
            if t < p4 {
                // too thin
            } else if p5 < t {
                // far too thick
            } else if p6 < t {
                // too thick
            }
        }
        // Far too thin is the else of `p3 <= t` (NaN included).
        // The extreme pair: thin is the else of `p7 <= t` (NaN included).
        if p7 <= t {
            if p8 < t {
                thick_ids.push(i);
            }
        } else {
            thin_ids.push(i);
        }
        // Large wall variation: independent of the classes above.
        if t < (1.0 - p10) * p9 || (1.0 + p10) * p9 < t {
            variation_ids.push(i);
        }
    }
    results.set_extreme_thin_ids(&thin_ids, true);
    results.set_extreme_thick_ids(&thick_ids, true);
    results.set_variation_ids(&variation_ids, true);
}

// ---------------------------------------------------------------------------
// §2.9 MouldResultsExt
// ---------------------------------------------------------------------------

/// One connected problem region (§2.9 `EntityGroup`): the member ids in
/// grouping order plus the value list when the family has a value provider.
#[derive(Debug, Clone, PartialEq)]
pub struct EntityGroup {
    /// The member voxel or triangle ids.
    pub ids: Vec<usize>,
    /// The member values; empty when the family has no value provider.
    pub values: Vec<f32>,
}

/// The extended mould results (§2.9): the per-voxel problem bitmask, the
/// per-triangle problem byte, the thickness payload, the cached id/value lists
/// of the six problem families and their connected groups. The id setters OR
/// the family bits into the existing flags and regroup on every call, so
/// previously marked ids survive disjoint updates; the draft and knife-edge
/// setters empty their caches first, so `false` leaves them empty.
#[derive(Debug, Clone)]
pub struct MouldResultsExt {
    voxel_count: usize,
    tri_count: usize,
    /// Per-voxel problem bitmask (§2.9), OR-ed by the id setters.
    voxel_problems: Vec<u32>,
    /// Per-triangle problem byte: bit 0x01 = low draft angle.
    tri_problems: Vec<u8>,
    /// Per-voxel thickness in metres (`getThickness`).
    thickness: Vec<f64>,
    /// The triangle connectivity (vertex ids per triangle), used by the
    /// triangle grouping.
    triangles: Vec<[i32; 3]>,
    /// Per-vertex incident triangle lists in increasing triangle order.
    incident: Vec<Vec<usize>>,
    /// The 26 linear-index offsets of the 26-connectivity walk, precomputed
    /// from the index function (ext §2.9).
    voxel_offsets: Vec<isize>,
    // Cached id lists per family.
    draft_tri_ids: Vec<usize>,
    thin_ids: Vec<usize>,
    thick_ids: Vec<usize>,
    variation_ids: Vec<usize>,
    undercut_ids: Vec<usize>,
    knife_ids: Vec<usize>,
    // Per-entity value arrays (zeroed, scattered by id) for the families with
    // a value provider.
    draft_tri_values: Vec<f32>,
    knife_values: Vec<f32>,
    // Groups, rebuilt by every setter call.
    draft_groups: Vec<EntityGroup>,
    thin_groups: Vec<EntityGroup>,
    thick_groups: Vec<EntityGroup>,
    variation_groups: Vec<EntityGroup>,
    undercut_groups: Vec<EntityGroup>,
    knife_groups: Vec<EntityGroup>,
}

impl MouldResultsExt {
    /// Build the results for a voxelised grid and a triangle connectivity
    /// (§2.8 step 1). The pull axis is forced to Z by the engine (§2.8 step 3)
    /// because the alignment already rotated the model.
    #[must_use]
    pub fn new(grid: &VoxelGrid, triangles: &[[i32; 3]]) -> Self {
        let total = grid.len();
        // The 26 offsets: MeshCoord(dx+1, dy+1, dz+1) − MeshCoord(1, 1, 1)
        // through the index function, for every (dx, dy, dz) in {−1, 0, 1}³
        // except (0, 0, 0).
        let (nx, ny) = (grid.n[0], grid.n[1]);
        let mut voxel_offsets = Vec::with_capacity(26);
        for dz in -1i32..=1 {
            for dy in -1i32..=1 {
                for dx in -1i32..=1 {
                    if dx == 0 && dy == 0 && dz == 0 {
                        continue;
                    }
                    voxel_offsets.push(
                        dx as isize + nx as isize * dy as isize + (nx * ny) as isize * dz as isize,
                    );
                }
            }
        }
        // Per-vertex incident triangle lists in increasing triangle order.
        let mut max_v = 0i32;
        for tri in triangles {
            for &v in tri {
                max_v = max_v.max(v);
            }
        }
        let mut incident = vec![Vec::new(); (max_v + 1).max(0) as usize];
        for (ti, tri) in triangles.iter().enumerate() {
            for &v in tri {
                if v >= 0 {
                    incident[v as usize].push(ti);
                }
            }
        }
        Self {
            voxel_count: total,
            tri_count: triangles.len(),
            voxel_problems: vec![0; total],
            tri_problems: vec![0; triangles.len()],
            thickness: grid.thickness.clone(),
            triangles: triangles.to_vec(),
            incident,
            voxel_offsets,
            draft_tri_ids: Vec::new(),
            thin_ids: Vec::new(),
            thick_ids: Vec::new(),
            variation_ids: Vec::new(),
            undercut_ids: Vec::new(),
            knife_ids: Vec::new(),
            draft_tri_values: Vec::new(),
            knife_values: Vec::new(),
            draft_groups: Vec::new(),
            thin_groups: Vec::new(),
            thick_groups: Vec::new(),
            variation_groups: Vec::new(),
            undercut_groups: Vec::new(),
            knife_groups: Vec::new(),
        }
    }

    /// `getVoxelCount`.
    #[must_use]
    pub fn voxel_count(&self) -> usize {
        self.voxel_count
    }

    /// `getThickness(i)`: the voxel thickness in metres.
    #[must_use]
    pub fn thickness(&self, i: usize) -> f64 {
        self.thickness.get(i).copied().unwrap_or(0.0)
    }

    /// `isVoxelWithProblem(i, mask)`: whether the voxel carries any of the
    /// mask bits.
    #[must_use]
    pub fn is_voxel_with_problem(&self, i: usize, mask: u32) -> bool {
        self.voxel_problems.get(i).copied().unwrap_or(0) & mask != 0
    }

    /// `getDraftAngleTriangleGroups`.
    #[must_use]
    pub fn draft_angle_triangle_groups(&self) -> &[EntityGroup] {
        &self.draft_groups
    }

    /// `getExtremeThinVoxelGroups`.
    #[must_use]
    pub fn extreme_thin_voxel_groups(&self) -> &[EntityGroup] {
        &self.thin_groups
    }

    /// `getExtremeThickVoxelGroups`.
    #[must_use]
    pub fn extreme_thick_voxel_groups(&self) -> &[EntityGroup] {
        &self.thick_groups
    }

    /// `getLargeWallVariationVoxelGroups`.
    #[must_use]
    pub fn large_wall_variation_voxel_groups(&self) -> &[EntityGroup] {
        &self.variation_groups
    }

    /// `getUndercutVoxelGroups`.
    #[must_use]
    pub fn undercut_voxel_groups(&self) -> &[EntityGroup] {
        &self.undercut_groups
    }

    /// `getKnifeEdgeVoxelGroups`.
    #[must_use]
    pub fn knife_edge_voxel_groups(&self) -> &[EntityGroup] {
        &self.knife_groups
    }

    /// `getVoxelTriangles(id, group)`: the voxel's box as 12 triangles for
    /// display (ext §2.9). Not consumed by the host; the winding is fixed.
    #[must_use]
    pub fn voxel_triangles(&self, id: usize, grid: &VoxelGrid) -> [[f64; 9]; 12] {
        let (x, y, z) = grid.coords(id);
        let o = grid.origin;
        let h = grid.h;
        let x0 = o[0] + x as f64 * h;
        let y0 = o[1] + y as f64 * h;
        let z0 = o[2] + z as f64 * h;
        let x1 = x0 + h;
        let y1 = y0 + h;
        let z1 = z0 + h;
        let c = [
            [x0, y0, z0],
            [x1, y0, z0],
            [x1, y1, z0],
            [x0, y1, z0],
            [x0, y0, z1],
            [x1, y0, z1],
            [x1, y1, z1],
            [x0, y1, z1],
        ];
        let faces: [[usize; 4]; 6] = [
            [0, 1, 2, 3],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [2, 3, 7, 6],
            [1, 2, 6, 5],
            [0, 3, 7, 4],
        ];
        let mut out = [[0.0; 9]; 12];
        let mut k = 0;
        for f in faces {
            let (a, b, cc, d) = (c[f[0]], c[f[1]], c[f[2]], c[f[3]]);
            out[k] = [a[0], a[1], a[2], b[0], b[1], b[2], cc[0], cc[1], cc[2]];
            k += 1;
            out[k] = [a[0], a[1], a[2], cc[0], cc[1], cc[2], d[0], d[1], d[2]];
            k += 1;
        }
        out
    }

    // -- id setters (§2.9) -------------------------------------------------

    /// The extreme-thin id setter: `true` replaces the cached id list, `false`
    /// leaves the old cache alone; the bit is OR-ed into the flags and the
    /// groups are rebuilt on every call.
    pub fn set_extreme_thin_ids(&mut self, ids: &[usize], replace: bool) {
        if replace {
            self.thin_ids = ids.to_vec();
        }
        for &id in ids {
            if id < self.voxel_problems.len() {
                self.voxel_problems[id] |= bit::EXTREME_THIN;
            }
        }
        Self::regroup_voxels(
            &self.voxel_problems,
            self.voxel_count,
            &self.voxel_offsets,
            bit::EXTREME_THIN,
            None,
            &mut self.thin_groups,
        );
    }

    /// The extreme-thick id setter (extreme-thin semantics).
    pub fn set_extreme_thick_ids(&mut self, ids: &[usize], replace: bool) {
        if replace {
            self.thick_ids = ids.to_vec();
        }
        for &id in ids {
            if id < self.voxel_problems.len() {
                self.voxel_problems[id] |= bit::EXTREME_THICK;
            }
        }
        Self::regroup_voxels(
            &self.voxel_problems,
            self.voxel_count,
            &self.voxel_offsets,
            bit::EXTREME_THICK,
            None,
            &mut self.thick_groups,
        );
    }

    /// The wall-variation id setter (extreme-thin semantics).
    pub fn set_variation_ids(&mut self, ids: &[usize], replace: bool) {
        if replace {
            self.variation_ids = ids.to_vec();
        }
        for &id in ids {
            if id < self.voxel_problems.len() {
                self.voxel_problems[id] |= bit::LARGE_VARIATION;
            }
        }
        Self::regroup_voxels(
            &self.voxel_problems,
            self.voxel_count,
            &self.voxel_offsets,
            bit::LARGE_VARIATION,
            None,
            &mut self.variation_groups,
        );
    }

    /// The undercut id setter (extreme-thin semantics).
    pub fn set_undercut_ids(&mut self, ids: &[usize], replace: bool) {
        if replace {
            self.undercut_ids = ids.to_vec();
        }
        for &id in ids {
            if id < self.voxel_problems.len() {
                self.voxel_problems[id] |= bit::UNDERCUT;
            }
        }
        Self::regroup_voxels(
            &self.voxel_problems,
            self.voxel_count,
            &self.voxel_offsets,
            bit::UNDERCUT,
            None,
            &mut self.undercut_groups,
        );
    }

    /// The draft id setter: empties both cached ids and values first, so
    /// `false` leaves the id cache empty; with nonempty value input a zeroed
    /// float array of the triangle count is scattered in input order by id, so
    /// the last duplicate wins. The triangle bit is OR-ed and the groups are
    /// rebuilt on every call.
    pub fn set_draft_ids(&mut self, tri_ids: &[usize], values: &[f32], replace: bool) {
        self.draft_tri_ids.clear();
        self.draft_tri_values.clear();
        if replace {
            self.draft_tri_ids = tri_ids.to_vec();
            if !values.is_empty() {
                self.draft_tri_values = vec![0.0; self.tri_count];
                for (&id, &v) in tri_ids.iter().zip(values.iter()) {
                    if id < self.tri_count {
                        self.draft_tri_values[id] = v;
                    }
                }
            }
        }
        for &id in tri_ids {
            if id < self.tri_problems.len() {
                self.tri_problems[id] |= 0x01;
            }
        }
        Self::regroup_triangles(
            &self.triangles,
            &self.incident,
            &self.tri_problems,
            &self.draft_tri_values,
            &mut self.draft_groups,
        );
    }

    /// The knife-edge id setter (draft semantics, on the voxel side): empties
    /// both caches first, scatters the march distances into a zeroed float
    /// array of the voxel count, OR-ed the knife bit and regroups.
    pub fn set_knife_ids(&mut self, ids: &[usize], values: &[f32], replace: bool) {
        self.knife_ids.clear();
        self.knife_values.clear();
        if replace {
            self.knife_ids = ids.to_vec();
            if !values.is_empty() {
                self.knife_values = vec![0.0; self.voxel_count];
                for (&id, &v) in ids.iter().zip(values.iter()) {
                    if id < self.voxel_count {
                        self.knife_values[id] = v;
                    }
                }
            }
        }
        for &id in ids {
            if id < self.voxel_problems.len() {
                self.voxel_problems[id] |= bit::KNIFE_EDGE;
            }
        }
        let has_values = !self.knife_values.is_empty();
        Self::regroup_voxels(
            &self.voxel_problems,
            self.voxel_count,
            &self.voxel_offsets,
            bit::KNIFE_EDGE,
            if has_values {
                Some(self.knife_values.as_slice())
            } else {
                None
            },
            &mut self.knife_groups,
        );
    }

    // -- grouping (§2.9) ----------------------------------------------------

    /// The 26-connectivity voxel grouping: seeds in increasing voxel index, a
    /// LIFO stack, label-append-push with the linear-index range check only
    /// (neighbours wrap across row and plane boundaries — there is no per-axis
    /// bounds check). `values` is the family's value provider when it has one.
    fn regroup_voxels(
        voxel_problems: &[u32],
        voxel_count: usize,
        offsets: &[isize],
        mask: u32,
        values: Option<&[f32]>,
        dest: &mut Vec<EntityGroup>,
    ) {
        dest.clear();
        let total = voxel_count;
        let mut labelled = vec![false; total];
        let mut stack: Vec<usize> = Vec::new();
        for seed in 0..total {
            if labelled[seed] || voxel_problems[seed] & mask == 0 {
                continue;
            }
            let mut group = EntityGroup {
                ids: Vec::new(),
                values: Vec::new(),
            };
            stack.clear();
            stack.push(seed);
            while let Some(idx) = stack.pop() {
                if labelled[idx] {
                    continue;
                }
                labelled[idx] = true;
                group.ids.push(idx);
                if let Some(v) = values {
                    group.values.push(v[idx]);
                }
                for &off in offsets {
                    let nb = idx as isize + off;
                    if nb >= 0 && (nb as usize) < total {
                        let nbi = nb as usize;
                        if !labelled[nbi] && voxel_problems[nbi] & mask != 0 {
                            stack.push(nbi);
                        }
                    }
                }
            }
            dest.push(group);
        }
    }

    /// The triangle grouping (draft): incident-triangle lists per vertex,
    /// seeds in increasing index, LIFO pops, mark-append on first pop, then
    /// push eligible unlabelled triangles from vertex lists 1, 2, 3 in that
    /// order and forward within each list; duplicate pushes are possible and
    /// one shared vertex suffices.
    fn regroup_triangles(
        triangles: &[[i32; 3]],
        incident: &[Vec<usize>],
        tri_problems: &[u8],
        tri_values: &[f32],
        dest: &mut Vec<EntityGroup>,
    ) {
        dest.clear();
        let total = tri_problems.len();
        let mut labelled = vec![false; total];
        let mut stack: Vec<usize> = Vec::new();
        let has_values = !tri_values.is_empty();
        for seed in 0..total {
            if labelled[seed] || tri_problems[seed] & 0x01 == 0 {
                continue;
            }
            let mut group = EntityGroup {
                ids: Vec::new(),
                values: Vec::new(),
            };
            stack.clear();
            stack.push(seed);
            while let Some(ti) = stack.pop() {
                if labelled[ti] {
                    continue;
                }
                labelled[ti] = true;
                group.ids.push(ti);
                if has_values {
                    group.values.push(tri_values[ti]);
                }
                for &v in &triangles[ti] {
                    if v < 0 {
                        continue;
                    }
                    for &cand in &incident[v as usize] {
                        if !labelled[cand] && tri_problems[cand] & 0x01 != 0 {
                            stack.push(cand);
                        }
                    }
                }
            }
            dest.push(group);
        }
    }
}

// ---------------------------------------------------------------------------
// §2.10 Rule framework
// ---------------------------------------------------------------------------

/// The base rule (§2.10 `RuleBase`): the nine traced members — name,
/// description, key factor, id, run switch, indicator value, dominant value
/// and weight, plus the run action. `executeRules` runs each enabled rule's
/// `run` to produce the indicator results; the host never reads them, so the
/// indicator and dominant values are carried at model level and their scales
/// are U-7 (the port writes the raw inspection percentage/area as the
/// indicator).
#[derive(Debug, Clone)]
pub struct RuleBase {
    /// The rule name (`DraftAngle`, `KnifeEdge`, `Undercuts`,
    /// `WallThickness`, or the generic rule's configured name).
    pub name: String,
    /// The rule description.
    pub description: String,
    /// The key factor.
    pub key_factor: f64,
    /// The rule id.
    pub id: u32,
    /// Whether the rule runs.
    pub should_run: bool,
    /// The indicator value produced by the last `run`.
    pub indicator_value: f64,
    /// The dominant value produced by the last `run`.
    pub dominant_value: f64,
    /// The rule weight (`RulesManager::updateRule` writes it).
    pub weight: f64,
}

impl RuleBase {
    /// A rule with the given name and id, not running, zero indicators.
    #[must_use]
    pub fn new(name: &str, id: u32) -> Self {
        Self {
            name: name.to_owned(),
            description: String::new(),
            key_factor: 0.0,
            id,
            should_run: false,
            indicator_value: 0.0,
            dominant_value: 0.0,
            weight: 1.0,
        }
    }

    /// `shouldRun`.
    #[must_use]
    pub const fn should_run(&self) -> bool {
        self.should_run
    }

    /// `indicatorValue` after the last run.
    #[must_use]
    pub const fn indicator_value(&self) -> f64 {
        self.indicator_value
    }

    /// `dominantValue` after the last run.
    #[must_use]
    pub const fn dominant_value(&self) -> f64 {
        self.dominant_value
    }

    /// `weight`.
    #[must_use]
    pub const fn weight(&self) -> f64 {
        self.weight
    }

    /// `run`: writes the indicator and dominant values. The four mould rules
    /// receive the engine's per-axis percentages / region counts; the scales
    /// are U-7, so the port writes the raw percentage as the indicator and
    /// the raw count as the dominant value.
    pub fn run(&mut self, indicator: f64, dominant: f64) {
        self.indicator_value = indicator;
        self.dominant_value = dominant;
    }
}

/// The rule collection (§2.10 `RuleCollection`): `add`, `getRule(name)` and
/// `rules`.
#[derive(Debug, Clone, Default)]
pub struct RuleCollection {
    rules: Vec<RuleBase>,
}

impl RuleCollection {
    /// An empty collection (`JITInitialise` creates it once).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `add`: appends a rule.
    pub fn add(&mut self, rule: RuleBase) {
        self.rules.push(rule);
    }

    /// `getRule(name)`: the first rule with the name, or `None`.
    #[must_use]
    pub fn get_rule(&self, name: &str) -> Option<&RuleBase> {
        self.rules.iter().find(|r| r.name == name)
    }

    /// `rules`.
    #[must_use]
    pub fn rules(&self) -> &[RuleBase] {
        &self.rules
    }
}

/// The rule manager (§2.10 `RulesManager`): holds the collection and exposes
/// `rules` plus `updateRule(name, weight, shouldRun)`.
#[derive(Debug, Clone, Default)]
pub struct RulesManager {
    collection: RuleCollection,
}

impl RulesManager {
    /// An empty manager.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `rules`.
    #[must_use]
    pub const fn collection(&self) -> &RuleCollection {
        &self.collection
    }

    /// Adds a rule to the collection.
    pub fn add(&mut self, rule: RuleBase) {
        self.collection.add(rule);
    }

    /// `updateRule(name, weight, shouldRun)`: writes both members on the
    /// named rule; unknown names are ignored.
    pub fn update_rule(&mut self, name: &str, weight: f64, should_run: bool) {
        if let Some(rule) = self.collection.rules.iter_mut().find(|r| r.name == name) {
            rule.weight = weight;
            rule.should_run = should_run;
        }
    }
}

/// The four mould rules in the fixed order the caller writes them
/// (ext §2.2): `DraftAngle`, `KnifeEdge`, `Undercuts`, `WallThickness`, with
/// ids 0..3 in that order.
#[must_use]
pub fn mould_rules() -> RuleCollection {
    let mut c = RuleCollection::new();
    for (id, name) in RULE_NAMES.iter().enumerate() {
        c.add(RuleBase::new(name, id as u32));
    }
    c
}

/// The indicator results (§2.10 `executeRules` → `indicatorResults()`): the
/// per-rule indicator values. the host never reads them; they exist to back the
/// `indicatorResults()` accessor.
#[derive(Debug, Clone, Default)]
pub struct EngineResults {
    values: Vec<(String, f64)>,
}

impl EngineResults {
    /// The recorded indicator values in run order.
    #[must_use]
    pub fn values(&self) -> &[(String, f64)] {
        &self.values
    }
}

/// `executeRules` (§2.10 step 7): runs each enabled rule of the manager
/// against the engine state, producing the [`EngineResults`] Fusion never
/// reads. The draft rule receives its Z-axis percentage; the knife-edge rule
/// the recorded knife region count; the undercut rule its Z percentage; the
/// wall-thickness rule the extreme-thin region count. The scales are U-7.
pub fn execute_rules(engine: &Engine, manager: &mut RulesManager) -> EngineResults {
    let mut out = EngineResults::default();
    let pct = engine.undercut_pct;
    let draft = engine.draft_pct;
    let knife_regions = engine
        .results()
        .map(|r| r.knife_edge_voxel_groups().len())
        .unwrap_or(0);
    let thin_regions = engine
        .results()
        .map(|r| r.extreme_thin_voxel_groups().len())
        .unwrap_or(0);
    for rule in manager.collection.rules.iter_mut() {
        if !rule.should_run {
            continue;
        }
        match rule.name.as_str() {
            "DraftAngle" => rule.run(draft[2], 0.0),
            "KnifeEdge" => rule.run(0.0, knife_regions as f64),
            "Undercuts" => rule.run(pct[2], 0.0),
            "WallThickness" => rule.run(0.0, thin_regions as f64),
            _ => rule.run(0.0, 0.0),
        }
        out.values.push((rule.name.clone(), rule.indicator_value));
    }
    out
}

// ---------------------------------------------------------------------------
// §2.12 Design Advice data object
// ---------------------------------------------------------------------------

/// One group of the non-problematic thickness collection: the member voxel
/// ids with their thicknesses, in walk order (ext §2.12: a single group).
#[derive(Debug, Clone, PartialEq)]
pub struct ThicknessSampleGroup {
    /// The member voxel ids, increasing.
    pub ids: Vec<usize>,
    /// The member thicknesses in metres, parallel to `ids`.
    pub thicknesses: Vec<f64>,
}

/// The Design Advice data object (§2.12): the inspection
/// inputs plus the session results (the mould results, the six problem-group
/// lists, the non-problematic thickness group, the per-group status maps, the
/// plot ids, the scene result and the validity flag).
///
/// The object is a document object with `find`/`findOrCreate`/`make` semantics;
/// results are not part of the design timeline and which inputs are
/// serialised is U-9, so the port carries the members at model level without
/// a persistence format.
#[derive(Debug, Clone)]
pub struct DesignAdvice {
    // -- inputs (§2.12) ------------------------------------------------------
    /// The selected bodies.
    pub body_selection: HashSet<EntityRef>,
    /// The minimum draft angle, degrees.
    pub minimum_draft: f64,
    /// The minimum thickness, model units.
    pub min_thickness: f64,
    /// The maximum thickness, model units.
    pub max_thickness: f64,
    /// The thickness variation range, fraction.
    pub thickness_variation: f64,
    /// The thin-steel condition.
    pub thin_steel_condition: bool,
    /// The direction-flipped flag (U-5 orientation convention).
    pub direction_flipped: bool,
    /// The per-rule run switches.
    pub run_draft_angle: bool,
    pub run_knife_edge: bool,
    pub run_undercuts: bool,
    pub run_wall_thickness: bool,
    /// The feature rule data blob (opaque; the shape is not part of the
    /// traced surface).
    pub feature_rule_data: Vec<u8>,
    /// The angle unit of `minimum_draft`.
    pub angle_unit: u32,
    // -- session results (§2.12) ---------------------------------------------
    /// The stored mould results, when a run has stored them.
    mould_results: Option<MouldResultsExt>,
    /// The stored grid the results were built from (the solid-voxel
    /// predicate of the non-problematic walk).
    grid: Option<VoxelGrid>,
    /// The six problem-group lists copied from the stored results.
    draft_problem_groups: Vec<EntityGroup>,
    extreme_thin_problem_groups: Vec<EntityGroup>,
    extreme_thick_problem_groups: Vec<EntityGroup>,
    large_wall_variation_problem_groups: Vec<EntityGroup>,
    undercut_problem_groups: Vec<EntityGroup>,
    knife_edge_problem_groups: Vec<EntityGroup>,
    /// The non-problematic thickness group (a single group).
    non_problematic_thickness_groups: Vec<ThicknessSampleGroup>,
    /// The per-group status maps (model level; keyed by group index).
    draft_problem_status_map: HashMap<usize, u32>,
    extreme_thin_problem_status_map: HashMap<usize, u32>,
    extreme_thick_problem_status_map: HashMap<usize, u32>,
    large_wall_variation_problem_status_map: HashMap<usize, u32>,
    undercut_problem_status_map: HashMap<usize, u32>,
    knife_edge_problem_status_map: HashMap<usize, u32>,
    /// The plot ids (opaque display handles).
    thickness_gradient_plot_id: Option<u32>,
    too_thin_problems_plot_id: Option<u32>,
    too_thick_problems_plot_id: Option<u32>,
    large_wall_variation_problems_plot_id: Option<u32>,
    /// The scene result (opaque display handle).
    scene_result: Option<u32>,
    /// `resultsValid`.
    results_valid: bool,
}

impl Default for DesignAdvice {
    fn default() -> Self {
        Self::new()
    }
}

impl DesignAdvice {
    /// A fresh object: default inputs, no results (§2.12 constructor).
    #[must_use]
    pub fn new() -> Self {
        Self {
            body_selection: HashSet::new(),
            minimum_draft: 0.0,
            min_thickness: 0.0,
            max_thickness: 0.0,
            thickness_variation: 0.0,
            thin_steel_condition: false,
            direction_flipped: false,
            run_draft_angle: false,
            run_knife_edge: false,
            run_undercuts: false,
            run_wall_thickness: false,
            feature_rule_data: Vec::new(),
            angle_unit: 0,
            mould_results: None,
            grid: None,
            draft_problem_groups: Vec::new(),
            extreme_thin_problem_groups: Vec::new(),
            extreme_thick_problem_groups: Vec::new(),
            large_wall_variation_problem_groups: Vec::new(),
            undercut_problem_groups: Vec::new(),
            knife_edge_problem_groups: Vec::new(),
            non_problematic_thickness_groups: Vec::new(),
            draft_problem_status_map: HashMap::new(),
            extreme_thin_problem_status_map: HashMap::new(),
            extreme_thick_problem_status_map: HashMap::new(),
            large_wall_variation_problem_status_map: HashMap::new(),
            undercut_problem_status_map: HashMap::new(),
            knife_edge_problem_status_map: HashMap::new(),
            thickness_gradient_plot_id: None,
            too_thin_problems_plot_id: None,
            too_thick_problems_plot_id: None,
            large_wall_variation_problems_plot_id: None,
            scene_result: None,
            results_valid: false,
        }
    }

    /// Stores the run results (§2.2 step 8, `r == 0`): copies the six group
    /// lists out of the mould results and marks the session valid.
    pub fn store_results(&mut self, grid: &VoxelGrid, results: &MouldResultsExt) {
        self.mould_results = Some(results.clone());
        self.grid = Some(grid.clone());
        self.draft_problem_groups = results.draft_angle_triangle_groups().to_vec();
        self.extreme_thin_problem_groups = results.extreme_thin_voxel_groups().to_vec();
        self.extreme_thick_problem_groups = results.extreme_thick_voxel_groups().to_vec();
        self.large_wall_variation_problem_groups =
            results.large_wall_variation_voxel_groups().to_vec();
        self.undercut_problem_groups = results.undercut_voxel_groups().to_vec();
        self.knife_edge_problem_groups = results.knife_edge_voxel_groups().to_vec();
        self.non_problematic_thickness_groups.clear();
        self.results_valid = true;
    }

    /// `updateNonProblematicThicknessGroups` (§2.12): builds a **single**
    /// group by walking voxel indices `0 … getVoxelCount() − 1` and appending
    /// `(index, getThickness(index))` for every voxel that passes the voxel
    /// mesh's solid predicate and has none of the bits 0x700 (extreme thin,
    /// extreme thick, large variation); undercut and knife-edge bits are not
    /// excluded. Without stored results or grid the call is a no-op that
    /// clears the group (the traced guard).
    pub fn update_non_problematic_thickness_groups(&mut self) {
        self.non_problematic_thickness_groups.clear();
        let (Some(results), Some(grid)) = (self.mould_results.as_ref(), self.grid.as_ref()) else {
            return;
        };
        let mut ids = Vec::new();
        let mut thicknesses = Vec::new();
        for i in 0..results.voxel_count() {
            if !grid.is_solid(i) {
                continue;
            }
            if results.is_voxel_with_problem(i, bit::THICKNESS_EXCLUSION) {
                continue;
            }
            ids.push(i);
            thicknesses.push(results.thickness(i));
        }
        self.non_problematic_thickness_groups
            .push(ThicknessSampleGroup { ids, thicknesses });
    }

    /// `clearResults` (§2.12): drops the session results and marks the
    /// session invalid; the inputs stay.
    pub fn clear_results(&mut self) {
        self.mould_results = None;
        self.grid = None;
        self.draft_problem_groups.clear();
        self.extreme_thin_problem_groups.clear();
        self.extreme_thick_problem_groups.clear();
        self.large_wall_variation_problem_groups.clear();
        self.undercut_problem_groups.clear();
        self.knife_edge_problem_groups.clear();
        self.non_problematic_thickness_groups.clear();
        self.draft_problem_status_map.clear();
        self.extreme_thin_problem_status_map.clear();
        self.extreme_thick_problem_status_map.clear();
        self.large_wall_variation_problem_status_map.clear();
        self.undercut_problem_status_map.clear();
        self.knife_edge_problem_status_map.clear();
        self.thickness_gradient_plot_id = None;
        self.too_thin_problems_plot_id = None;
        self.too_thick_problems_plot_id = None;
        self.large_wall_variation_problems_plot_id = None;
        self.scene_result = None;
        self.results_valid = false;
    }

    /// `clearAllData` (§2.12): drops everything, inputs back to defaults.
    pub fn clear_all_data(&mut self) {
        *self = Self::new();
    }

    /// `resultsValid`.
    #[must_use]
    pub const fn results_valid(&self) -> bool {
        self.results_valid
    }

    /// The stored mould results, when present.
    #[must_use]
    pub const fn mould_results(&self) -> Option<&MouldResultsExt> {
        self.mould_results.as_ref()
    }

    /// The draft problem groups.
    #[must_use]
    pub fn draft_problem_groups(&self) -> &[EntityGroup] {
        &self.draft_problem_groups
    }

    /// The extreme-thin problem groups.
    #[must_use]
    pub fn extreme_thin_problem_groups(&self) -> &[EntityGroup] {
        &self.extreme_thin_problem_groups
    }

    /// The extreme-thick problem groups.
    #[must_use]
    pub fn extreme_thick_problem_groups(&self) -> &[EntityGroup] {
        &self.extreme_thick_problem_groups
    }

    /// The large-wall-variation problem groups.
    #[must_use]
    pub fn large_wall_variation_problem_groups(&self) -> &[EntityGroup] {
        &self.large_wall_variation_problem_groups
    }

    /// The undercut problem groups.
    #[must_use]
    pub fn undercut_problem_groups(&self) -> &[EntityGroup] {
        &self.undercut_problem_groups
    }

    /// The knife-edge problem groups.
    #[must_use]
    pub fn knife_edge_problem_groups(&self) -> &[EntityGroup] {
        &self.knife_edge_problem_groups
    }

    /// The non-problematic thickness group (a single group).
    #[must_use]
    pub fn non_problematic_thickness_groups(&self) -> &[ThicknessSampleGroup] {
        &self.non_problematic_thickness_groups
    }

    /// Writes a group status (model level).
    pub fn set_group_status(&mut self, family: &str, group: usize, status: u32) {
        let map = match family {
            "draft" => &mut self.draft_problem_status_map,
            "extremeThin" => &mut self.extreme_thin_problem_status_map,
            "extremeThick" => &mut self.extreme_thick_problem_status_map,
            "largeWallVariation" => &mut self.large_wall_variation_problem_status_map,
            "undercut" => &mut self.undercut_problem_status_map,
            "knifeEdge" => &mut self.knife_edge_problem_status_map,
            _ => return,
        };
        map.insert(group, status);
    }

    /// Reads a group status.
    #[must_use]
    pub fn group_status(&self, family: &str, group: usize) -> Option<u32> {
        match family {
            "draft" => self.draft_problem_status_map.get(&group).copied(),
            "extremeThin" => self.extreme_thin_problem_status_map.get(&group).copied(),
            "extremeThick" => self.extreme_thick_problem_status_map.get(&group).copied(),
            "largeWallVariation" => self
                .large_wall_variation_problem_status_map
                .get(&group)
                .copied(),
            "undercut" => self.undercut_problem_status_map.get(&group).copied(),
            "knifeEdge" => self.knife_edge_problem_status_map.get(&group).copied(),
            _ => None,
        }
    }

    /// Sets the plot ids / scene result (opaque display handles).
    pub fn set_plot_ids(
        &mut self,
        thickness_gradient: Option<u32>,
        too_thin: Option<u32>,
        too_thick: Option<u32>,
        large_wall_variation: Option<u32>,
        scene_result: Option<u32>,
    ) {
        self.thickness_gradient_plot_id = thickness_gradient;
        self.too_thin_problems_plot_id = too_thin;
        self.too_thick_problems_plot_id = too_thick;
        self.large_wall_variation_problems_plot_id = large_wall_variation;
        self.scene_result = scene_result;
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    /// The unit cube tessellation: 8 points, 12 triangles, outward winding
    /// (positive signed volume).
    fn cube_points(half: f64, z0: f64, z1: f64) -> Vec<Vector3> {
        let h = half;
        vec![
            Vector3::new(-h, -h, z0),
            Vector3::new(h, -h, z0),
            Vector3::new(h, h, z0),
            Vector3::new(-h, h, z0),
            Vector3::new(-h, -h, z1),
            Vector3::new(h, -h, z1),
            Vector3::new(h, h, z1),
            Vector3::new(-h, h, z1),
        ]
    }

    /// The cube's 12 triangles (indices into [`cube_points`]), outward.
    fn cube_triangles() -> Vec<[i32; 3]> {
        vec![
            [0, 3, 2],
            [0, 2, 1], // bottom, normal −z
            [4, 5, 6],
            [4, 6, 7], // top, normal +z
            [0, 1, 5],
            [0, 5, 4], // y = −h, normal −y
            [2, 3, 7],
            [2, 7, 6], // y = +h, normal +y
            [1, 2, 6],
            [1, 6, 5], // x = +h, normal +x
            [0, 4, 7],
            [0, 7, 3], // x = −h, normal −x
        ]
    }

    fn cube_input(half: f64, z0: f64, z1: f64) -> MouldInput {
        MouldInput {
            unit: 2, // metres: no conversion
            points: cube_points(half, z0, z1),
            triangles: cube_triangles(),
            vertex_count: 8,
            facet_count: 12,
        }
    }

    // -- §2.6 division parsing ------------------------------------------------

    #[test]
    fn parse_divisions_bounds_and_errors() {
        let range = (64, 2048);
        // In-range values pass through; out-of-range keep the default.
        assert_eq!(parse_divisions(Some("64"), 1024, range).unwrap(), 64);
        assert_eq!(parse_divisions(Some("2048"), 1024, range).unwrap(), 2048);
        assert_eq!(parse_divisions(Some("63"), 1024, range).unwrap(), 1024);
        assert_eq!(parse_divisions(Some("2049"), 1024, range).unwrap(), 1024);
        // stoi stops at the first non-digit.
        assert_eq!(parse_divisions(Some("100abc"), 1024, range).unwrap(), 100);
        // No digits at all is an invalid-argument error.
        let err = parse_divisions(Some("abc"), 1024, range).unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        // Absent and empty keep the default.
        assert_eq!(parse_divisions(None, 1024, range).unwrap(), 1024);
        assert_eq!(parse_divisions(Some(""), 1024, range).unwrap(), 1024);
        // The environment defaults: max 1024 [64, 2048], min 96 [32, 256].
        let (max, min) = env_bounds(None, None).unwrap();
        assert_eq!((max, min), (1024, 96));
        assert_eq!(env_bounds(Some("64"), Some("256")).unwrap(), (64, 256));
        assert_eq!(env_bounds(Some("2049"), Some("31")).unwrap(), (1024, 96));
    }

    // -- §2.5 nominal thickness ------------------------------------------------

    #[test]
    fn nominal_unit_cube_hand_computed() {
        let mut engine = Engine::new();
        let input = cube_input(0.5, 0.0, 1.0);
        let cfg = InspectorConfig::default();
        assert_eq!(engine.run(&input, &cfg, &[]).unwrap(), RunResult::Ok);
        // Hand computation for the unit cube: A = 6, V = 1, D = sqrt(3);
        // ((3.9 × exp((10.37 − 6 × sqrt(3)) × 0.09) + 2.1) × 1) / 6.
        // sqrt(3) as the double literal the product's double math reaches.
        let inner: f64 = (10.37 - 6.0 * 1.7320508075688772) * 0.09;
        let expected = ((3.9 * inner.exp() + 2.1) * 1.0) / 6.0;
        assert!((engine.nominal_thickness() - expected).abs() < 1e-9);
        // The normal path leaves no extended results.
        assert!(engine.results().is_none());
    }

    #[test]
    fn nominal_retained_when_guard_fails() {
        let mut engine = Engine::new();
        let input = cube_input(0.5, 0.0, 1.0);
        let cfg = InspectorConfig::default();
        engine.run(&input, &cfg, &[]).unwrap();
        let first = engine.nominal_thickness();
        assert!(first > 0.0);
        // Empty input: no run, the state is retained.
        let empty = MouldInput {
            unit: 2,
            points: vec![],
            triangles: vec![],
            vertex_count: 0,
            facet_count: 0,
        };
        assert_eq!(engine.run(&empty, &cfg, &[]).unwrap(), RunResult::NoInput);
        assert_eq!(engine.nominal_thickness(), first);
        // Counts zero with non-empty arrays: the guard fails, retained.
        let mut zero_counts = input.clone();
        zero_counts.vertex_count = 0;
        engine.run(&zero_counts, &cfg, &[]).unwrap();
        assert_eq!(engine.nominal_thickness(), first);
    }

    #[test]
    fn run_result_codes() {
        assert_eq!(RunResult::Ok.code(), 0);
        assert_eq!(RunResult::NoInput.code(), 1);
    }

    // -- §2.4 alignment ---------------------------------------------------------

    #[test]
    fn alignment_parallel_and_anti_parallel() {
        // +Z: the angle is zero → identity.
        let m = alignment_matrix(PULL_DIR_DEFAULT);
        assert_eq!(m, identity_matrix());
        // A short parallel direction divides by its own length in the acos;
        // the cross product is zero and the NaN path keeps the identity.
        let m = alignment_matrix([0.0, 0.0, 0.5]);
        assert_eq!(m, identity_matrix());
        // Anti-parallel (0, 0, 2): the acos domain error gives NaN, which
        // fails both tests and lands on the 180°-about-Y branch:
        // x → −x, z → −z, y unchanged.
        let m = alignment_matrix([0.0, 0.0, 2.0]);
        assert_eq!(m, [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]]);
        assert_eq!(
            multiply_vector_matrix([1.0, 2.0, 3.0], &m),
            [-1.0, 2.0, -3.0]
        );
    }

    #[test]
    fn alignment_quarter_turn() {
        // +X: a −90° turn about (0, −1, 0); hand-computed images:
        // (1, 0, 0) → (0, 0, 1) and (0, 0, 1) → (−1, 0, 0). The truncated
        // degrees-per-radian constant leaves ~1e-8 of slack at the quarter
        // turn, so the tolerance is 1e-6.
        let m = alignment_matrix([1.0, 0.0, 0.0]);
        let ix = multiply_vector_matrix([1.0, 0.0, 0.0], &m);
        let iz = multiply_vector_matrix([0.0, 0.0, 1.0], &m);
        for (got, want) in [(ix, [0.0, 0.0, 1.0]), (iz, [-1.0, 0.0, 0.0])] {
            for i in 0..3 {
                assert!((got[i] - want[i]).abs() < 1e-6, "{got:?} != {want:?}");
            }
        }
    }

    // -- §2.5 grid sizing -------------------------------------------------------

    #[test]
    fn grid_is_centred_on_the_bounding_box() {
        let mut engine = Engine::new();
        let input = cube_input(0.5, 0.0, 1.0);
        engine
            .run(&input, &InspectorConfig::default(), &[])
            .unwrap();
        let grid = engine.grid().expect("grid");
        assert!(grid.h > 0.0);
        assert!(!grid.is_empty());
        // The invariant o_i = ((max_i + min_i) − n_i·h)/2 puts the box centre
        // at the grid centre: origin + n·h/2 = (max + min)/2. The unit cube
        // spans [−0.5, 0.5]² × [0, 1], so the centre is (0, 0, 0.5).
        let centre_expected = [0.0, 0.0, 0.5];
        for i in 0..3 {
            let centre = grid.origin[i] + grid.n[i] as f64 * grid.h / 2.0;
            assert!(
                (centre - centre_expected[i]).abs() < 1e-9,
                "axis {i}: {centre}"
            );
        }
        // The unit cube voxelizees successfully (the nominal is positive).
        assert!(grid.codes.iter().any(|&c| c >= VOXEL_SOLID_A));
    }

    // -- §2.7 voxel codes --------------------------------------------------------

    fn manual_grid(n: [usize; 3], h: f64, origin: [f64; 3], code: u8) -> VoxelGrid {
        let total = n[0] * n[1] * n[2];
        VoxelGrid {
            n,
            h,
            origin,
            codes: vec![code; total],
            thickness: vec![0.0; total],
        }
    }

    #[test]
    fn voxelize_class_a_and_b_counts() {
        // A grid of 0.5 m cells over [−2, 2)³ and a 2.6 m cube centred on the
        // origin: the voxel centres at ±0.25, ±0.75, ±1.25 are inside (six per
        // axis, 216 solid), and the 4³ = 64 voxels whose six axis neighbours
        // are all solid lower from 0xF1 to 0xF0.
        let mut grid = manual_grid([8, 8, 8], 0.5, [-2.0, -2.0, -2.0], 0);
        let pts = cube_points(1.3, -1.3, 1.3);
        let tris_m: Vec<[f64; 9]> = cube_triangles()
            .iter()
            .map(|t| {
                let mut row = [0.0; 9];
                for (slot, p) in [(0, t[0]), (3, t[1]), (6, t[2])] {
                    let v = &pts[p as usize];
                    row[slot] = v.x;
                    row[slot + 1] = v.y;
                    row[slot + 2] = v.z;
                }
                row
            })
            .collect();
        grid.voxelize(&tris_m).unwrap();
        let mut class_a = 0;
        let mut class_b = 0;
        for &c in &grid.codes {
            match c {
                VOXEL_SOLID_A => class_a += 1,
                VOXEL_SURFACE => class_b += 1,
                _ => {}
            }
        }
        assert_eq!(class_a, 64);
        assert_eq!(class_b, 216 - 64);
    }

    #[test]
    fn voxelize_failure_without_solid_voxels() {
        // Grid over [0, 10)³; triangles at x ≈ 100 project onto no voxel
        // centre, so no voxel is solid and the voxel mesh cannot be built.
        let mut grid = manual_grid([10, 10, 10], 1.0, [0.0, 0.0, 0.0], 0);
        let far = [[100.0, 0.0, 0.0, 101.0, 0.0, 0.0, 100.0, 1.0, 0.0]];
        let err = grid.voxelize(&far).unwrap_err();
        assert_eq!(err.code(), ErrorCode::OperationFailed);
    }

    // -- §2.8.2 draft on a box ----------------------------------------------------

    #[test]
    fn draft_and_undercut_on_an_axis_aligned_box() {
        // The box [−1, 1] × [−1, 1] × [0, 1] with the pull direction +Z:
        // the side faces have |n_x| = |n_y| = 0 and are flagged for X and Y;
        // the top/bottom faces have |n_z| = 1 and are not flagged for Z.
        // Areas: total 16, sides 8 → X 75%, Y 75%, Z 50%.
        let mut engine = Engine::new();
        engine.set_mould_results_to_create(1);
        let input = cube_input(1.0, 0.0, 1.0);
        let cfg = InspectorConfig::default();
        let rules = [
            RuleInput::new("DraftAngle", true),
            RuleInput::new("Undercuts", true),
        ];
        engine.run(&input, &cfg, &rules).unwrap();
        let pct = engine.draft_percentages();
        for (got, want) in [(pct[0], 75.0), (pct[1], 75.0), (pct[2], 50.0)] {
            assert!((got - want).abs() < 1e-9, "{got} != {want}");
        }
        // A plain box has no overhangs: every axis reports 0%.
        for axis in 0..3 {
            assert_eq!(engine.undercut_percentage(axis).unwrap(), 0.0);
        }
        let results = engine.results().expect("results");
        // The Z draft list is the 8 side triangles, one connected group.
        let groups = results.draft_angle_triangle_groups();
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].ids.len(), 8);
        // The empty undercut list leaves no groups.
        assert!(results.undercut_voxel_groups().is_empty());
    }

    // -- §2.9 result model -------------------------------------------------------

    fn small_results() -> (VoxelGrid, MouldResultsExt) {
        let mut grid = manual_grid([4, 4, 4], 1.0, [0.0, 0.0, 0.0], VOXEL_SOLID_A);
        // Fixture thickness payload: 1 m per voxel (the exact thickness
        // algorithm is U-2; the walk only reads what the results carry).
        grid.thickness = vec![1.0; grid.codes.len()];
        let triangles = [[0i32, 1, 2], [1, 2, 3], [2, 3, 0]];
        (grid.clone(), MouldResultsExt::new(&grid, &triangles))
    }

    #[test]
    fn voxel_grouping_26_connectivity() {
        let (_grid, mut results) = small_results();
        // Voxel 0 (0,0,0), 5 (1,1,0) and 6 (2,1,0): 0–5 is a diagonal step
        // (within the 26-connectivity offsets) and 5–6 is a unit step, so
        // they form one group.
        results.set_extreme_thin_ids(&[0, 5, 6], true);
        let groups = results.extreme_thin_voxel_groups();
        assert_eq!(groups.len(), 1);
        let mut ids = groups[0].ids.clone();
        ids.sort_unstable();
        assert_eq!(ids, [0, 5, 6]);
        // The far corner 63 (3,3,3) is isolated: a second group.
        results.set_extreme_thin_ids(&[63], true);
        assert_eq!(results.extreme_thin_voxel_groups().len(), 2);
        // `false` keeps the cached ids (no re-write) but the bit still ORs
        // in and the groups rebuild from the flags: 7 (3,1,0) touches 6, so
        // the first group grows while 63 stays separate.
        results.set_extreme_thin_ids(&[7], false);
        let groups = results.extreme_thin_voxel_groups();
        assert_eq!(groups.len(), 2);
        let big = groups.iter().find(|g| g.ids.contains(&7)).unwrap();
        assert!(big.ids.contains(&0) && big.ids.contains(&6));
        // The problem bit is readable.
        assert!(results.is_voxel_with_problem(7, bit::EXTREME_THIN));
        assert!(!results.is_voxel_with_problem(8, bit::EXTREME_THIN));
    }

    #[test]
    fn draft_values_last_duplicate_wins_and_false_empties() {
        let (_grid, mut results) = small_results();
        // Two writes to triangle 0: the last value wins.
        results.set_draft_ids(&[0, 0], &[0.5, 0.25], true);
        let groups = results.draft_angle_triangle_groups();
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].ids, [0]);
        assert_eq!(groups[0].values, [0.25]);
        // `false` empties the cached ids and values first; the bit still ORs
        // in, so triangle 1 joins through its shared vertices with 0, and
        // the group carries no values.
        results.set_draft_ids(&[1], &[0.1], false);
        let groups = results.draft_angle_triangle_groups();
        assert_eq!(groups.len(), 1);
        let mut ids = groups[0].ids.clone();
        ids.sort_unstable();
        assert_eq!(ids, [0, 1]);
        assert!(groups[0].values.is_empty());
    }

    #[test]
    fn knife_edge_values_scatter_by_id() {
        let (_grid, mut results) = small_results();
        results.set_knife_ids(&[20], &[0.002], true);
        let groups = results.knife_edge_voxel_groups();
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].ids, [20]);
        assert_eq!(groups[0].values.len(), 1);
        assert!((groups[0].values[0] - 0.002).abs() < 1e-9);
        assert!(results.is_voxel_with_problem(20, bit::KNIFE_EDGE));
        // `false` leaves the knife caches empty.
        results.set_knife_ids(&[21], &[0.003], false);
        assert!(results.knife_edge_voxel_groups()[0].values.is_empty());
    }

    // -- §2.12 Design Advice -------------------------------------------------------

    #[test]
    fn design_advice_config_conversions() {
        let cfg = design_advice_config(
            std::f64::consts::FRAC_PI_2,
            0.5, // knife cm → m
            0.2, // min cm → mm
            0.8, // max cm → mm
            0.3, // variation cm → fraction (×10 quirk)
            PULL_DIR_DEFAULT,
            PULL_LOC_DEFAULT,
        );
        assert!((cfg.default_draft_angle - 90.0).abs() < 1e-9);
        assert!((cfg.knife_edge_thickness - 0.005).abs() < 1e-12);
        assert_eq!(cfg.extreme_min, 2.0);
        assert_eq!(cfg.extreme_max, 8.0);
        assert_eq!(cfg.wall_variation_range, 3.0);
        assert!(!cfg.thickness_on_surface_only);
    }

    #[test]
    fn non_problematic_thickness_excludes_only_0x700() {
        let (grid, mut results) = small_results();
        // Flag voxel 0 extreme-thin (excluded) and voxel 1 undercut (not
        // excluded by the 0x700 test).
        results.set_extreme_thin_ids(&[0], true);
        results.set_undercut_ids(&[1], true);
        let mut advice = DesignAdvice::new();
        // Without stored results the walk is a no-op that clears the group.
        advice.update_non_problematic_thickness_groups();
        assert!(advice.non_problematic_thickness_groups().is_empty());
        advice.store_results(&grid, &results);
        assert!(advice.results_valid());
        advice.update_non_problematic_thickness_groups();
        let groups = advice.non_problematic_thickness_groups();
        assert_eq!(groups.len(), 1);
        let g = &groups[0];
        // 64 solid voxels minus the thin one; the undercut voxel stays.
        assert_eq!(g.ids.len(), 63);
        assert!(!g.ids.contains(&0));
        assert!(g.ids.contains(&1));
        assert!(g.thicknesses.iter().all(|&t| t == 1.0));
        // clear_results drops the session; clear_all_data drops everything.
        advice.clear_results();
        assert!(!advice.results_valid());
        assert!(advice.non_problematic_thickness_groups().is_empty());
        advice.minimum_draft = 5.0;
        advice.clear_all_data();
        assert_eq!(advice.minimum_draft, 0.0);
    }

    // -- §2.10 rule framework -------------------------------------------------------

    #[test]
    fn rules_manager_update_and_execute() {
        let mut manager = RulesManager::new();
        for rule in mould_rules().rules() {
            manager.add(rule.clone());
        }
        assert_eq!(manager.collection().rules().len(), 4);
        manager.update_rule("DraftAngle", 2.5, true);
        manager.update_rule("Undercuts", 1.0, true);
        let rule = manager.collection().get_rule("DraftAngle").unwrap();
        assert_eq!(rule.weight, 2.5);
        assert!(rule.should_run);
        // Unknown names are ignored.
        manager.update_rule("NoSuchRule", 9.0, true);
        assert!(manager.collection().get_rule("NoSuchRule").is_none());
        // execute_rules writes the indicators the host never reads: the draft
        // indicator is the Z percentage (0 before any run) and the undercut
        // indicator is the Z percentage (the negative sentinel, −1).
        let engine = Engine::new();
        let out = execute_rules(&engine, &mut manager);
        let values = out.values();
        assert_eq!(values.len(), 2);
        assert_eq!(values[0].0, "DraftAngle");
        assert_eq!(values[0].1, 0.0);
        assert_eq!(values[1].0, "Undercuts");
        assert_eq!(values[1].1, -1.0);
    }
}
