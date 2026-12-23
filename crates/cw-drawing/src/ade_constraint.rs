//! The dimension engine's constraints and recipes: the dimensions a recipe proposes, the
//! groups of interchangeable dimensions they form, and the order they are offered in.

use std::cmp::Ordering;

use crate::ade::{POINT_TOLERANCE, point_order};
use crate::ade_engine::EngineViewData;

/// A dimension the user or an earlier run fixed: always offered first.
pub const ZONE_LOCKED: u8 = 1;
/// A dimension the engine proposes.
pub const ZONE_GREEN: u8 = 2;
/// A dimension the engine keeps but does not place.
pub const ZONE_YELLOW: u8 = 4;
/// A dimension the user deleted.
pub const ZONE_RED: u8 = 8;

/// The tolerance two directions are parallel within.
const VECTOR_TOLERANCE: f64 = 1e-10;

/// A sheet point of one of the engine's views.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct PointRef {
    /// The view entry.
    pub view: usize,
    /// The point (index into the view's points).
    pub point: usize,
}

/// What a linear dimension measures.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinearDirection {
    /// The distance along x.
    X = 0,
    /// The distance along y.
    Y = 1,
    /// The straight distance between the points.
    Aligned = 2,
}

/// A linear dimension between two sheet points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinearDimension {
    /// The first point.
    pub start: PointRef,
    /// The second point.
    pub end: PointRef,
    /// What it measures.
    pub direction: LinearDirection,
}

/// A radius or diameter dimension on a circle or arc.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CircularDimension {
    /// The view entry.
    pub view: usize,
    /// The curve (index into the view's curves).
    pub curve: usize,
    /// A radius (an open arc) rather than a diameter (a full circle).
    pub radial: bool,
}

impl CircularDimension {
    /// A dimension on a curve: radial unless the curve is a full circle.
    #[must_use]
    pub fn new(views: &[EngineViewData], view: usize, curve: usize) -> CircularDimension {
        let c = &views[view].view.curves[curve];
        let radial = !(c.geometry_type() == crate::ade::GeometryType::CircArc && c.is_closed());
        CircularDimension {
            view,
            curve,
            radial,
        }
    }

    /// The curve's centre point, if the view has one.
    #[must_use]
    pub fn centre(&self, views: &[EngineViewData]) -> Option<[f64; 3]> {
        views[self.view].view.curves[self.curve]
            .center
            .map(|p| p.position)
    }

    /// The engine orders circular dimensions by centre alone: it compares the dimension's
    /// radius with its own.
    fn is_less_than(&self, views: &[EngineViewData], other: &CircularDimension) -> bool {
        match (self.centre(views), other.centre(views)) {
            (Some(a), Some(b)) => point_order(&a, &b, POINT_TOLERANCE) == Ordering::Less,
            _ => false,
        }
    }
}

/// A note on every circle of one hole or thread feature in a view.
#[derive(Clone, Debug, PartialEq)]
pub struct HoleAndThreadNote {
    /// The view entry.
    pub view: usize,
    /// The feature's circles and arcs (indices into the view's curves), in curve order.
    pub curves: Vec<usize>,
    /// The feature.
    pub feature: crate::ade::CurveFeature,
}

impl HoleAndThreadNote {
    /// The centre of the note's first curve.
    fn centre(&self, views: &[EngineViewData]) -> Option<[f64; 3]> {
        let c = *self.curves.first()?;
        views[self.view].view.curves[c].center.map(|p| p.position)
    }

    /// Notes are ordered by the centre of their first curve.
    fn is_less_than(&self, views: &[EngineViewData], other: &HoleAndThreadNote) -> bool {
        match (self.centre(views), other.centre(views)) {
            (Some(a), Some(b)) => point_order(&a, &b, POINT_TOLERANCE) == Ordering::Less,
            _ => false,
        }
    }
}

/// The kinds of constraint.
#[derive(Clone, Debug, PartialEq)]
pub enum ConstraintKind {
    /// A linear dimension.
    Linear(LinearDimension),
    /// A radius or diameter dimension.
    Circular(CircularDimension),
    /// A hole or thread note.
    HoleNote(HoleAndThreadNote),
    /// An angle between two straight edges.
    Angular(crate::ade_angular::AngularDimension),
}

impl ConstraintKind {
    /// The kind's number, which orders kinds that otherwise rank alike.
    #[must_use]
    pub fn type_id(&self) -> i32 {
        match self {
            ConstraintKind::Linear(_) => 0,
            ConstraintKind::Circular(_) => 1,
            ConstraintKind::HoleNote(_) => 2,
            ConstraintKind::Angular(_) => 3,
        }
    }
}

/// One proposed dimension.
#[derive(Clone, Debug, PartialEq)]
pub struct FungibleConstraint {
    /// What it is.
    pub kind: ConstraintKind,
    /// Its priority (higher first).
    pub priority: i64,
    /// The steps that proposed it, one bit each.
    pub footprint: [u64; 4],
    /// Its zones.
    pub zone: u8,
    /// The identifier of the drawing dimension it stands for.
    pub identifier: Option<u64>,
    /// The group it belongs to (index into [`DimensionRecipe::groups`]).
    pub group: Option<usize>,
    /// Whether it is a driven (reference) dimension.
    pub driven: bool,
    /// Where its text goes, once set.
    pub text_position: Option<[f64; 3]>,
    /// The drawing dimension standing for it: one found on the sheet before the run, or one
    /// the command created for it.
    pub entity: Option<crate::drawing::EntityId>,
}

impl FungibleConstraint {
    /// A proposed dimension at priority 1 in the green zone.
    #[must_use]
    pub fn new(kind: ConstraintKind) -> FungibleConstraint {
        FungibleConstraint {
            kind,
            priority: 1,
            footprint: [0; 4],
            zone: ZONE_GREEN,
            identifier: None,
            group: None,
            driven: false,
            text_position: None,
            entity: None,
        }
    }

    /// Raise the priority, saturating.
    pub fn increase_priority(&mut self, by: i64) {
        self.priority = self.priority.saturating_add(by);
    }

    /// Lower the priority, saturating.
    pub fn decrease_priority(&mut self, by: i64) {
        self.priority = self.priority.saturating_sub(by);
    }

    /// Add zones; a locked dimension is in the locked zone only.
    pub fn set_zone(&mut self, zone: u8) {
        self.zone |= zone;
        if self.zone & ZONE_LOCKED != 0 {
            self.zone = ZONE_LOCKED;
        }
    }

    /// Remove zones.
    pub fn remove_zone(&mut self, zone: u8) {
        self.zone &= !zone;
    }

    /// Whether it is in any of the zones.
    #[must_use]
    pub fn is_in_zone(&self, zone: u8) -> bool {
        self.zone & zone != 0
    }

    /// The zone that decides its rank: locked, then red, then yellow, else green.
    #[must_use]
    pub fn most_significant_zone(&self) -> u8 {
        if self.zone & ZONE_LOCKED != 0 {
            ZONE_LOCKED
        } else if self.zone & ZONE_RED != 0 {
            ZONE_RED
        } else if self.zone & ZONE_YELLOW != 0 {
            ZONE_YELLOW
        } else {
            ZONE_GREEN
        }
    }

    /// Add footprint bits.
    pub fn set_footprint(&mut self, bits: &[u64; 4]) {
        for (a, b) in self.footprint.iter_mut().zip(bits) {
            *a |= b;
        }
    }

    /// Remove footprint bits.
    pub fn remove_footprint(&mut self, bits: &[u64; 4]) {
        for (a, b) in self.footprint.iter_mut().zip(bits) {
            *a &= !b;
        }
    }

    /// Whether it carries any of the footprint bits.
    #[must_use]
    pub fn has_footprint_of(&self, bits: &[u64; 4]) -> bool {
        self.footprint.iter().zip(bits).any(|(a, b)| a & b != 0)
    }

    /// The view entry it is on.
    #[must_use]
    pub fn view(&self) -> usize {
        match &self.kind {
            ConstraintKind::Linear(l) => l.start.view,
            ConstraintKind::Circular(c) => c.view,
            ConstraintKind::HoleNote(n) => n.view,
            ConstraintKind::Angular(a) => a.view,
        }
    }
}

/// A group of interchangeable dimensions: one of them is offered.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NonFungibleConstraint {
    /// Its dimensions (indices into [`DimensionRecipe::constraints`]), in the order added.
    pub members: Vec<usize>,
}

/// What a recipe is set to.
#[derive(Clone, Debug, PartialEq)]
pub struct RecipeSettings {
    /// The most dimensions offered.
    pub maximum: u64,
    /// The number of dimensions the slider offers.
    pub slider: u64,
    /// Where the datum is: bottom left 0, bottom right 1, top left 2, top right 3, a fixed
    /// point 4.
    pub datum: i32,
    /// The recipe's flags.
    pub flags: u32,
    /// The small-dimension threshold (paper units).
    pub small_threshold: f64,
    /// The slanted-edge threshold (paper units).
    pub slant_threshold: f64,
    /// The long-edge threshold (paper units).
    pub long_threshold: f64,
    /// The sweep threshold (degrees).
    pub sweep_threshold: f64,
    /// The most groups a recipe holds.
    pub limit: u64,
    /// Whether an extra offset twin is made for each linear dimension.
    pub offset_twins: bool,
    /// Whether holes and threads get notes (their circles then get no circular dimension).
    pub hole_notes: bool,
    /// Whether dimensions that lost their geometry are removed after the run.
    pub remove_disassociated: bool,
    /// Whether an overall dimension spanning the whole view takes the overall step's
    /// extent priority.
    pub overall_extent_priority: bool,
}

impl Default for RecipeSettings {
    fn default() -> RecipeSettings {
        RecipeSettings {
            maximum: 20,
            slider: 10,
            datum: 0,
            flags: 0x1_0002,
            small_threshold: 0.3,
            slant_threshold: 1.0,
            long_threshold: 5.0,
            sweep_threshold: 45.0,
            limit: 1000,
            offset_twins: false,
            hole_notes: true,
            remove_disassociated: true,
            overall_extent_priority: false,
        }
    }
}

/// A recipe: the dimensions one strategy proposes.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DimensionRecipe {
    /// Its settings.
    pub settings: RecipeSettings,
    /// Every proposed dimension.
    pub constraints: Vec<FungibleConstraint>,
    /// The groups, in the order they are offered once sorted.
    pub groups: Vec<NonFungibleConstraint>,
    /// The fixed point of each view entry that has one (a dimension point).
    pub fixed_points: Vec<(usize, usize)>,
    /// Whether the recipe gives baseline dimensions.
    pub is_baseline: bool,
    /// Whether the recipe gives ordinate dimensions.
    pub is_ordinate: bool,
    /// Copies of the dimensions the user deleted, kept with no group.
    pub user_deleted: Vec<FungibleConstraint>,
    /// The regions of each view entry that has them.
    pub regions: crate::ade_region::RecipeRegions,
    /// Each geometry's proposed dimensions, in the order they were added.
    geometry_map: std::collections::HashMap<Geometry, Vec<usize>>,
}

/// A view geometry a proposed dimension is filed under.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Geometry {
    /// A sheet point.
    Point(PointRef),
    /// A curve of a view entry.
    Curve(usize, usize),
}

/// The geometries a dimension is filed under: a linear dimension's are the sheet points of
/// its two dimension points (or its own two points when either end has none), a circular
/// dimension's its curve, an angular dimension's its two lines. A hole note files under
/// its curves but is looked up by its feature.
fn geometries(views: &[EngineViewData], c: &FungibleConstraint) -> Vec<Geometry> {
    match &c.kind {
        ConstraintKind::Linear(l) => {
            let ends = [l.start, l.end];
            let dims = ends.map(|p| dimension_point_of(views, p));
            match dims {
                [Some(a), Some(b)] => views[l.start.view].dims[a]
                    .points
                    .iter()
                    .map(|&point| PointRef {
                        view: l.start.view,
                        point,
                    })
                    .chain(
                        views[l.end.view].dims[b]
                            .points
                            .iter()
                            .map(|&point| PointRef {
                                view: l.end.view,
                                point,
                            }),
                    )
                    .map(Geometry::Point)
                    .collect(),
                _ => ends.into_iter().map(Geometry::Point).collect(),
            }
        }
        ConstraintKind::Circular(x) => vec![Geometry::Curve(x.view, x.curve)],
        ConstraintKind::Angular(x) => vec![
            Geometry::Curve(x.view, x.first),
            Geometry::Curve(x.view, x.second),
        ],
        ConstraintKind::HoleNote(x) => x
            .curves
            .iter()
            .map(|&k| Geometry::Curve(x.view, k))
            .collect(),
    }
}

/// The position of a sheet point.
#[must_use]
pub fn position(views: &[EngineViewData], p: PointRef) -> [f64; 3] {
    views[p.view].view.points[p.point].position
}

/// The dimension point a sheet point belongs to, if any.
#[must_use]
pub fn dimension_point_of(views: &[EngineViewData], p: PointRef) -> Option<usize> {
    views[p.view]
        .dims
        .iter()
        .position(|d| d.points.contains(&p.point))
}

fn direction_vector(views: &[EngineViewData], l: &LinearDimension) -> [f64; 3] {
    match l.direction {
        LinearDirection::X => [1.0, 0.0, 0.0],
        LinearDirection::Y => [0.0, 1.0, 0.0],
        LinearDirection::Aligned => {
            let a = position(views, l.start);
            let b = position(views, l.end);
            [b[0] - a[0], b[1] - a[1], b[2] - a[2]]
        }
    }
}

fn is_parallel(a: [f64; 3], b: [f64; 3]) -> bool {
    let la = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    let lb = (b[0] * b[0] + b[1] * b[1] + b[2] * b[2]).sqrt();
    if la <= VECTOR_TOLERANCE || lb <= VECTOR_TOLERANCE {
        return false;
    }
    let (a, b) = (
        [a[0] / la, a[1] / la, a[2] / la],
        [b[0] / lb, b[1] / lb, b[2] / lb],
    );
    let c = [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];
    (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt() <= VECTOR_TOLERANCE
}

impl LinearDimension {
    /// The direction it measures along: `x`, `y`, or from its start to its end.
    #[must_use]
    pub fn direction(&self, views: &[EngineViewData]) -> [f64; 3] {
        direction_vector(views, self)
    }

    /// Whether it measures anything: an aligned dimension between coinciding points does not.
    #[must_use]
    pub fn is_valid(&self, views: &[EngineViewData]) -> bool {
        let d = direction_vector(views, self);
        d.iter().any(|c| c.abs() > VECTOR_TOLERANCE)
    }

    /// The distance it measures.
    #[must_use]
    pub fn measuring_distance(&self, views: &[EngineViewData]) -> f64 {
        let a = position(views, self.start);
        let b = position(views, self.end);
        match self.direction {
            LinearDirection::X => (a[0] - b[0]).abs(),
            LinearDirection::Y => (a[1] - b[1]).abs(),
            LinearDirection::Aligned => {
                ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
            }
        }
    }

    fn is_equal(&self, views: &[EngineViewData], other: &LinearDimension) -> bool {
        if !is_parallel(
            direction_vector(views, self),
            direction_vector(views, other),
        ) {
            return false;
        }
        let ends = [
            dimension_point_of(views, self.start).map(|d| (self.start.view, d)),
            dimension_point_of(views, self.end).map(|d| (self.end.view, d)),
            dimension_point_of(views, other.start).map(|d| (other.start.view, d)),
            dimension_point_of(views, other.end).map(|d| (other.end.view, d)),
        ];
        if let [Some(a), Some(b), Some(c), Some(d)] = ends {
            (a == c && b == d) || (a == d && b == c)
        } else {
            (self.start == other.start && self.end == other.end)
                || (self.start == other.end && self.end == other.start)
        }
    }

    fn is_less_than(
        &self,
        views: &[EngineViewData],
        recipe: &DimensionRecipe,
        other: &LinearDimension,
    ) -> bool {
        let d1 = self.measuring_distance(views);
        let d2 = other.measuring_distance(views);
        if (d1 - d2).abs() > 1e-6 {
            return d1 < d2;
        }
        if are_axis_aligned(views, self, other) {
            return closer_to_datum(views, recipe, self, other) == 2;
        }
        let (a0, b0) = (position(views, self.start), position(views, other.start));
        match point_order(&a0, &b0, POINT_TOLERANCE) {
            Ordering::Less => true,
            Ordering::Greater => false,
            Ordering::Equal => {
                let (a1, b1) = (position(views, self.end), position(views, other.end));
                point_order(&a1, &b1, POINT_TOLERANCE) == Ordering::Less
            }
        }
    }
}

/// The box around a view's curves, as the engine measures it.
pub(crate) fn view_extents(views: &[EngineViewData], view: usize) -> ([f64; 3], [f64; 3]) {
    let v = &views[view].view;
    v.extent_cache.get_or(v.curves.len(), || {
        let mut lo = [f64::MAX; 3];
        let mut hi = [f64::MIN_POSITIVE; 3];
        for c in &v.curves {
            let (a, b) = c.ortho_extents();
            for (i, (l, h)) in [(a.x, b.x), (a.y, b.y), (0.0, 0.0)].into_iter().enumerate() {
                if l < lo[i] {
                    lo[i] = l;
                }
                if h > hi[i] {
                    hi[i] = h;
                }
            }
        }
        (lo, hi)
    })
}

/// Two dimensions on one view along the same axis whose points span the same range across
/// it.
fn are_axis_aligned(views: &[EngineViewData], a: &LinearDimension, b: &LinearDimension) -> bool {
    if a.start.view != b.start.view {
        return false;
    }
    let (da, db) = (direction_vector(views, a), direction_vector(views, b));
    if !is_parallel(da, db) {
        return false;
    }
    let horizontal = is_parallel(da, [1.0, 0.0, 0.0]);
    let vertical = is_parallel(db, [0.0, 1.0, 0.0]);
    if !horizontal && !vertical {
        return false;
    }
    let k = usize::from(!horizontal);
    let (a0, a1) = (position(views, a.start)[k], position(views, a.end)[k]);
    let (b0, b1) = (position(views, b.start)[k], position(views, b.end)[k]);
    (a0.min(a1) - b0.min(b1)).abs() <= 1e-6 && (a0.max(a1) - b0.max(b1)).abs() <= 1e-6
}

/// Which of two dimensions on one view lies nearer the datum side of the view: 1 the first,
/// 2 the second, 0 neither.
fn closer_to_datum(
    views: &[EngineViewData],
    recipe: &DimensionRecipe,
    a: &LinearDimension,
    b: &LinearDimension,
) -> i32 {
    if a.start.view != b.start.view {
        return 0;
    }
    let (lo, hi) = view_extents(views, a.start.view);
    let (da, db) = (direction_vector(views, a), direction_vector(views, b));
    if !is_parallel(da, db) {
        return 0;
    }
    let horizontal = is_parallel(da, [1.0, 0.0, 0.0]);
    let vertical = is_parallel(db, [0.0, 1.0, 0.0]);
    if !horizontal && !vertical {
        return 0;
    }
    let k = usize::from(horizontal);
    let (min, max) = (lo[k], hi[k]);
    let (a0, a1) = (position(views, a.start)[k], position(views, a.end)[k]);
    let (b0, b1) = (position(views, b.start)[k], position(views, b.end)[k]);
    let dist = [
        (b1 - min).abs() + (b0 - min).abs(),
        (max - b1).abs() + (max - b0).abs(),
        (a1 - min).abs() + (a0 - min).abs(),
        (max - a1).abs() + (max - a0).abs(),
    ];
    let b_min = if dist[0] <= dist[1] { dist[0] } else { dist[1] };
    let a_min = if dist[2] <= dist[3] { dist[2] } else { dist[3] };
    if (a_min - b_min).abs() > 1e-6 {
        return i32::from(b_min <= a_min) + 1;
    }
    let side = match recipe.settings.datum {
        1 => usize::from(!horizontal),
        2 => usize::from(horizontal),
        3 => 1,
        _ => 0,
    };
    if (dist[side + 2] - dist[side]).abs() > 1e-6 {
        i32::from(dist[side] <= dist[side + 2]) + 1
    } else {
        0
    }
}

impl DimensionRecipe {
    /// An empty recipe with the given settings.
    #[must_use]
    pub fn new(settings: RecipeSettings) -> DimensionRecipe {
        DimensionRecipe {
            settings,
            constraints: Vec::new(),
            groups: Vec::new(),
            fixed_points: Vec::new(),
            is_baseline: false,
            is_ordinate: false,
            user_deleted: Vec::new(),
            regions: crate::ade_region::RecipeRegions::new(),
            geometry_map: std::collections::HashMap::new(),
        }
    }

    /// Set the regions of a view entry.
    pub fn set_inclusion_exclusion_regions(
        &mut self,
        view: usize,
        regions: crate::ade_region::InclusionExclusionRegion,
    ) {
        self.regions.insert(view, regions);
    }

    /// Remember a dimension the user deleted (its copy keeps no group).
    pub fn record_user_deleted(&mut self, c: &FungibleConstraint) {
        let mut copy = c.clone();
        copy.group = None;
        self.user_deleted.push(copy);
    }

    /// The proposed dimensions equal to one the user deleted, each once, in creation order.
    #[must_use]
    pub fn user_deleted_constraints(&self, views: &[EngineViewData]) -> Vec<usize> {
        let mut out: Vec<usize> = self
            .user_deleted
            .iter()
            .filter_map(|c| self.find_equivalent(views, c))
            .collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    /// The fixed point (dimension point) of a view entry, if set.
    #[must_use]
    pub fn fixed_point(&self, view: usize) -> Option<usize> {
        self.fixed_points
            .iter()
            .find(|(v, _)| *v == view)
            .map(|&(_, d)| d)
    }

    /// Whether the recipe holds as many groups as it may.
    #[must_use]
    pub fn is_limit_reached(&self) -> bool {
        self.settings.limit < self.groups.len() as u64
    }

    pub(crate) fn is_valid_constraint(views: &[EngineViewData], c: &FungibleConstraint) -> bool {
        match &c.kind {
            ConstraintKind::Linear(l) => l.is_valid(views),
            ConstraintKind::Circular(_) => true,
            ConstraintKind::HoleNote(n) => !n.curves.is_empty(),
            ConstraintKind::Angular(_) => true,
        }
    }

    fn is_equal(views: &[EngineViewData], a: &FungibleConstraint, b: &FungibleConstraint) -> bool {
        if a.kind.type_id() != b.kind.type_id() {
            return false;
        }
        match (&a.kind, &b.kind) {
            (ConstraintKind::Linear(x), ConstraintKind::Linear(y)) => x.is_equal(views, y),
            (ConstraintKind::Circular(x), ConstraintKind::Circular(y)) => {
                x.view == y.view && x.curve == y.curve
            }
            (ConstraintKind::HoleNote(x), ConstraintKind::HoleNote(y)) => x.feature == y.feature,
            (ConstraintKind::Angular(x), ConstraintKind::Angular(y)) => x.is_equal(y),
            _ => false,
        }
    }

    /// The proposed dimension equal to `c`, if the recipe has one. A hole note is compared
    /// with every proposed dimension; any other kind only with those filed under every one
    /// of its geometries, earliest first.
    #[must_use]
    pub fn find_equivalent(
        &self,
        views: &[EngineViewData],
        c: &FungibleConstraint,
    ) -> Option<usize> {
        let equal = |&o: &usize| {
            let x = &self.constraints[o];
            x.group.is_some() && Self::is_equal(views, x, c)
        };
        if matches!(c.kind, ConstraintKind::HoleNote(_)) {
            return (0..self.constraints.len()).find(equal);
        }
        let geoms = geometries(views, c);
        let mut lists = Vec::with_capacity(geoms.len());
        for g in &geoms {
            lists.push(self.geometry_map.get(g)?);
        }
        let (first, rest) = lists.split_first()?;
        first
            .iter()
            .copied()
            .filter(|o| rest.iter().all(|l| l.contains(o)))
            .find(equal)
    }

    /// Drop every proposed dimension and group.
    pub fn clear_dimensions(&mut self) {
        self.constraints.clear();
        self.groups.clear();
        self.geometry_map.clear();
    }

    /// Add a dimension to a group, or to a new group when none is given. A dimension equal
    /// to one the recipe has is merged into that one instead (its footprint, the higher
    /// priority and its zones carry over). Returns the group, or none when the recipe is
    /// full or the dimension measures nothing.
    pub fn add_dimension(
        &mut self,
        views: &[EngineViewData],
        c: FungibleConstraint,
        group: Option<usize>,
    ) -> Option<usize> {
        if self.is_limit_reached() || !Self::is_valid_constraint(views, &c) {
            return None;
        }
        if let Some(e) = self.find_equivalent(views, &c) {
            let ex = &mut self.constraints[e];
            ex.set_footprint(&c.footprint);
            ex.priority = ex.priority.max(c.priority);
            if c.zone != ex.zone {
                ex.set_zone(c.zone);
            }
            return ex.group;
        }
        let g = match group {
            Some(g) => g,
            None => {
                self.groups.push(NonFungibleConstraint::default());
                self.groups.len() - 1
            }
        };
        let mut c = c;
        c.group = Some(g);
        let index = self.constraints.len();
        for geom in geometries(views, &c) {
            let list = self.geometry_map.entry(geom).or_default();
            if list.last() != Some(&index) {
                list.push(index);
            }
        }
        self.constraints.push(c);
        self.groups[g].members.push(index);
        Some(g)
    }

    /// Add alternatives for one dimension as one group: the first makes (or finds) the
    /// group, each further one joins it, and a further one found in another group brings
    /// that group's members over.
    pub fn add_and_merge_dimensions(
        &mut self,
        views: &[EngineViewData],
        cs: Vec<FungibleConstraint>,
    ) -> Option<usize> {
        let mut it = cs.into_iter();
        let first = it.next()?;
        let mut g = self.add_dimension(views, first, None)?;
        for c in it {
            if let Some(o) = self.add_dimension(views, c, Some(g))
                && o != g
                && self.merge(g, o)
                && o < g
            {
                g -= 1;
            }
        }
        Some(g)
    }

    /// Move every member of group `from` into group `into` and remove `from` from the
    /// recipe; later groups move down one place. Two groups that both hold a locked
    /// dimension are not merged. Returns whether the groups were merged.
    pub fn merge(&mut self, into: usize, from: usize) -> bool {
        if into == from || from >= self.groups.len() || into >= self.groups.len() {
            return false;
        }
        let locked = |g: &NonFungibleConstraint| {
            g.members
                .iter()
                .any(|&m| self.constraints[m].zone & ZONE_LOCKED != 0)
        };
        if locked(&self.groups[into]) && locked(&self.groups[from]) {
            return false;
        }
        let moved = self.remove_group(from);
        let into = if into > from { into - 1 } else { into };
        for &m in &moved {
            self.constraints[m].group = Some(into);
        }
        self.groups[into].members.extend(moved);
        true
    }

    /// Take group `g` out of the recipe, returning its members (which then name no group);
    /// later groups move down one place.
    pub fn remove_group(&mut self, g: usize) -> Vec<usize> {
        let members = self.groups.remove(g).members;
        for &m in &members {
            self.constraints[m].group = None;
        }
        for c in &mut self.constraints {
            if let Some(o) = c.group
                && o > g
            {
                c.group = Some(o - 1);
            }
        }
        members
    }

    /// Whether `a` ranks below `b`: by zone, then priority, then kind, then a dimension on a
    /// projected view below one on the base view, then the kind's own order.
    #[must_use]
    pub fn ranks_below(&self, views: &[EngineViewData], a: usize, b: usize) -> bool {
        if a == b {
            return false;
        }
        let (x, y) = (&self.constraints[a], &self.constraints[b]);
        let (zx, zy) = (x.most_significant_zone(), y.most_significant_zone());
        if zx != zy {
            return zy < zx;
        }
        if x.priority != y.priority {
            return x.priority < y.priority;
        }
        if x.kind.type_id() != y.kind.type_id() {
            return x.kind.type_id() < y.kind.type_id();
        }
        let (vx, vy) = (x.view(), y.view());
        if vx != vy {
            if views[vx].parent.is_none() {
                return false;
            }
            if views[vy].parent.is_none() {
                return true;
            }
        }
        match (&x.kind, &y.kind) {
            (ConstraintKind::Linear(p), ConstraintKind::Linear(q)) => {
                p.is_less_than(views, self, q)
            }
            (ConstraintKind::Circular(p), ConstraintKind::Circular(q)) => p.is_less_than(views, q),
            (ConstraintKind::HoleNote(p), ConstraintKind::HoleNote(q)) => p.is_less_than(views, q),
            (ConstraintKind::Angular(p), ConstraintKind::Angular(q)) => p.is_less_than(views, q),
            _ => false,
        }
    }

    /// The best-ranked member of a group.
    #[must_use]
    pub fn best_of(&self, views: &[EngineViewData], group: usize) -> Option<usize> {
        let ms = &self.groups[group].members;
        let mut best = *ms.first()?;
        for &m in &ms[1..] {
            if self.ranks_below(views, best, m) {
                best = m;
            }
        }
        Some(best)
    }

    /// Put the groups best first, keeping the order of groups that rank alike; emptied
    /// groups go last.
    pub fn sort_dimensions(&mut self, views: &[EngineViewData]) {
        let mut order: Vec<(usize, Option<usize>)> = (0..self.groups.len())
            .map(|g| (g, self.best_of(views, g)))
            .collect();
        crate::stl_sort::stable_sort_by(&mut order, |&(_, a), &(_, b)| match (a, b) {
            (Some(a), Some(b)) => self.ranks_below(views, b, a),
            (Some(_), None) => true,
            (None, _) => false,
        });
        let mut new_of = vec![0; order.len()];
        for (new, &(g, _)) in order.iter().enumerate() {
            new_of[g] = new;
        }
        for c in &mut self.constraints {
            if let Some(g) = c.group {
                c.group = Some(new_of[g]);
            }
        }
        let old = std::mem::take(&mut self.groups);
        self.groups = order.iter().map(|&(g, _)| old[g].clone()).collect();
    }
}
