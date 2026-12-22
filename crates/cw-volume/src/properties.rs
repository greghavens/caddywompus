//! The node-property model of section 10.8/10.9: the property container, the control-point
//! maps (scalar and colour) with their settled evaluation, the `BeamNetwork` value object,
//! the shared-slot geometry property and the transform-reference property.
//!
//! Every mutating operation here obeys the edit preconditions of section 10 through an
//! [`EditContext`]: the model must belong to a `VolumetricCustomFeature` and the timeline
//! marker must sit immediately after it, or the edit fails with code 3 and the model is
//! left unchanged. The two documented exceptions (`registerCustomSDFCallback`, the
//! `GraphNode.name` setter) live in their own modules.

use crate::error::VolumeError;
use crate::timeline::EditContext;
use crate::types::{Color, ControlPointInterpolators, Point3D, Vector3D};

/// One point of a control-point map: the read-only `ScalarControlPoint` /
/// `ColorControlPoint` value plus the internal running id the map assigns on insert.
#[derive(Clone, Debug, PartialEq)]
pub struct ControlPoint<V> {
    /// The parameter (double), in map order.
    pub parameter: f64,
    /// The value (double or colour).
    pub value: V,
    /// The interpolation style of this point.
    pub interpolator: ControlPointInterpolators,
    /// The internal running id; assigned by the map on insert, increasing per map.
    pub id: u64,
}

/// What a control-point-map value can be: a scalar or a colour.
///
/// The operations are the per-channel primitives the settled evaluation needs; colour maps
/// run the same search and interpolate the four channels (section 10.9).
pub trait CpValue: Clone + PartialEq {
    /// The value an empty map evaluates to: 0 for scalars, all four channels 0 for colours.
    const EMPTY: Self;

    /// Linear interpolation between `self` (at 0) and `other` (at 1).
    fn lerp(&self, other: &Self, s: f64) -> Self;

    /// `self − other`.
    fn sub(&self, other: &Self) -> Self;

    /// `self · k`.
    fn scale(&self, k: f64) -> Self;

    /// `self + other`.
    fn add(&self, other: &Self) -> Self;

    /// The Nearest pick at segment parameter `s`: the nearer end; the midpoint ties to the
    /// left end (UNCERTAIN-62, pinned by `uncertain_interpolator_maths`).
    fn nearest(&self, other: &Self, s: f64) -> Self {
        if s <= 0.5 {
            self.clone()
        } else {
            other.clone()
        }
    }

    /// The settled Hermite segment form (section 10.9) with `self` as y0:
    /// `y0 + m0·s + (3Δy − 2m0 − m1)·s² + (m0 + m1 − 2Δy)·s³`, Δy = y1 − y0.
    fn hermite(&self, y1: &Self, m0: &Self, m1: &Self, s: f64) -> Self {
        let dy = y1.sub(self);
        let s2 = s * s;
        let s3 = s2 * s;
        let c2 = dy.scale(3.0).sub(&m0.scale(2.0)).sub(m1);
        let c3 = m0.add(m1).sub(&dy.scale(2.0));
        self.add(&m0.scale(s)).add(&c2.scale(s2)).add(&c3.scale(s3))
    }
}

impl CpValue for f64 {
    const EMPTY: Self = 0.0;

    fn lerp(&self, other: &Self, s: f64) -> Self {
        *self + (*other - *self) * s
    }

    fn sub(&self, other: &Self) -> Self {
        *self - *other
    }

    fn scale(&self, k: f64) -> Self {
        *self * k
    }

    fn add(&self, other: &Self) -> Self {
        *self + *other
    }
}

impl CpValue for Color {
    const EMPTY: Self = Color::ZERO;

    fn lerp(&self, other: &Self, s: f64) -> Self {
        Color::lerp(*self, *other, s)
    }

    fn sub(&self, other: &Self) -> Self {
        *self + other.scale(-1.0)
    }

    fn scale(&self, k: f64) -> Self {
        *self * k
    }

    fn add(&self, other: &Self) -> Self {
        *self + *other
    }
}

/// A control-point map: sorted by parameter, insertion by binary search (section 10.9).
///
/// `addPoint` refuses a parameter exactly equal to an existing one with code 2 (the map is
/// left unchanged) and an interpolator outside the four enum values with code 2. Every new
/// point gets the map's internal running id, which keeps increasing across `clear`.
#[derive(Clone, Debug, PartialEq)]
pub struct ControlPointMap<V> {
    points: Vec<ControlPoint<V>>,
    next_id: u64,
}

impl<V: CpValue> ControlPointMap<V> {
    /// An empty map.
    #[must_use]
    pub fn new() -> Self {
        Self {
            points: Vec::new(),
            next_id: 0,
        }
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.points.len()
    }

    /// Whether the map is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    /// `item(index)`: `None` when the index is out of range (the API returns null).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&ControlPoint<V>> {
        self.points.get(index)
    }

    /// The points, in map order.
    #[must_use]
    pub fn points(&self) -> &[ControlPoint<V>] {
        &self.points
    }

    /// `addPoint(parameter, value, interpolator)`.
    ///
    /// The interpolator is passed as the raw ordinal the API boundary receives; values
    /// outside the four enum values are refused with code 2. Check order: edit
    /// preconditions, then the binary search (an exactly-equal parameter is refused with
    /// code 2, map unchanged), then the interpolator.
    pub fn add_point(
        &mut self,
        parameter: f64,
        value: V,
        interpolator: u8,
        ctx: &EditContext,
    ) -> Result<bool, VolumeError> {
        ctx.check()?;
        // Binary search: the insertion point is the first index whose parameter is not less.
        let at = self.points.partition_point(|p| p.parameter < parameter);
        if self
            .points
            .get(at)
            .is_some_and(|p| p.parameter == parameter)
        {
            return Err(VolumeError::DuplicateControlPointParameter);
        }
        let interp = ControlPointInterpolators::from_ord(interpolator)
            .ok_or(VolumeError::InvalidInterpolator)?;
        let id = self.next_id;
        self.next_id += 1;
        self.points.insert(
            at,
            ControlPoint {
                parameter,
                value,
                interpolator: interp,
                id,
            },
        );
        Ok(true)
    }

    /// `removePoint(index)`: `false` when the index is out of range or the edit
    /// preconditions fail; the map is unchanged then.
    pub fn remove_point(&mut self, index: usize, ctx: &EditContext) -> bool {
        if ctx.check().is_err() {
            return false;
        }
        if index < self.points.len() {
            self.points.remove(index);
            true
        } else {
            false
        }
    }

    /// `clear()`: `false` when the edit preconditions fail; the running id keeps increasing.
    pub fn clear(&mut self, ctx: &EditContext) -> bool {
        if ctx.check().is_ok() {
            self.points.clear();
            true
        } else {
            false
        }
    }

    /// The settled evaluation at parameter `t` (section 10.9): see [`cpmap_eval`].
    #[must_use]
    pub fn evaluate(&self, t: f64) -> V {
        cpmap_eval(&self.points, t)
    }
}

impl<V: CpValue> Default for ControlPointMap<V> {
    fn default() -> Self {
        Self::new()
    }
}

/// The central-difference tangent stand-in of UNCERTAIN-62: the slope between the
/// neighbours `i−1` and `i+1`. Which of Cubic and Smooth uses the Hermite form, and each
/// one's true tangent rule, are pinned by `uncertain_interpolator_maths`.
fn central_tangent<V: CpValue>(points: &[ControlPoint<V>], i: usize) -> V {
    let dt = points[i + 1].parameter - points[i - 1].parameter;
    points[i + 1]
        .value
        .sub(&points[i - 1].value)
        .scale(1.0 / dt)
}

/// The settled control-point-map evaluation (section 10.9):
///
/// - an empty map evaluates to [`CpValue::EMPTY`] (0, or all four channels 0);
/// - a one-point map, or any `t` ≤ the first parameter, gives the first point's value; any
///   `t` ≥ the last parameter gives the last point's value (the ends clamp);
/// - otherwise the segment is the first one whose right end parameter is ≥ `t` (so `t`
///   exactly on an interior point uses the segment that ends there and returns that
///   point's value), and the **left** point's interpolator evaluates it:
///   - `Linear` interpolates linearly;
///   - `Nearest` picks the nearer end, ties to the left (UNCERTAIN-62);
///   - `Cubic` and `Smooth` both use the settled Hermite form with central-difference
///     neighbour tangents, m0 forced to zero on the first segment and m1 forced to zero
///     on the last (UNCERTAIN-62).
///
/// A NaN `t` satisfies no comparison; the crate falls through to the last segment instead
/// of panicking (an unregistered corner, not a Fusion behaviour claim).
#[must_use]
pub fn cpmap_eval<V: CpValue>(points: &[ControlPoint<V>], t: f64) -> V {
    match points.len() {
        0 => V::EMPTY,
        1 => points[0].value.clone(),
        _ => {
            if t <= points[0].parameter {
                return points[0].value.clone();
            }
            let last = points.len() - 1;
            if t >= points[last].parameter {
                return points[last].value.clone();
            }
            let i = (0..last)
                .find(|&i| points[i + 1].parameter >= t)
                .unwrap_or(last - 1);
            let p0 = &points[i];
            let p1 = &points[i + 1];
            let s = (t - p0.parameter) / (p1.parameter - p0.parameter);
            match p0.interpolator {
                ControlPointInterpolators::Linear => p0.value.lerp(&p1.value, s),
                ControlPointInterpolators::Nearest => p0.value.nearest(&p1.value, s),
                ControlPointInterpolators::Cubic | ControlPointInterpolators::Smooth => {
                    let m0 = if i == 0 {
                        V::EMPTY
                    } else {
                        central_tangent(points, i)
                    };
                    let m1 = if i + 1 == last {
                        V::EMPTY
                    } else {
                        central_tangent(points, i + 1)
                    };
                    p0.value.hermite(&p1.value, &m0, &m1, s)
                }
            }
        }
    }
}

/// The seven geometry entity kinds accepted by the `value` setter (section 10.8).
///
/// The raw ordinal the API boundary receives is mapped by [`GeometryKind::from_u8`]; the
/// ordinals themselves are a crate stand-in (the original compares interface ids).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum GeometryKind {
    /// A B-Rep body.
    BRepBody = 0,
    /// A B-Rep face.
    BRepFace = 1,
    /// A B-Rep edge.
    BRepEdge = 2,
    /// A B-Rep vertex.
    BRepVertex = 3,
    /// A mesh body.
    MeshBody = 4,
    /// A sketch curve.
    SketchCurve = 5,
    /// A sketch point.
    SketchPoint = 6,
}

impl GeometryKind {
    /// Maps a raw kind ordinal; any other value is refused with code 3.
    #[must_use]
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::BRepBody),
            1 => Some(Self::BRepFace),
            2 => Some(Self::BRepEdge),
            3 => Some(Self::BRepVertex),
            4 => Some(Self::MeshBody),
            5 => Some(Self::SketchCurve),
            6 => Some(Self::SketchPoint),
            _ => None,
        }
    }
}

/// One entry handed to the geometry property `value` setter: the raw kind ordinal, the
/// object path in the entry's assembly context, and whether that context resolves.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GeometryEntity {
    /// The raw entity kind ordinal.
    pub kind: u8,
    /// The object path in the entry's assembly context.
    pub object_path: String,
    /// Whether the entry's assembly context resolves (an unresolvable context is an error).
    pub context_resolves: bool,
}

/// A stored geometry path: the accepted kind plus the object path, in stored order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StoredPath {
    /// The accepted entity kind.
    pub kind: GeometryKind,
    /// The object path.
    pub object_path: String,
}

/// What the geometry property's single reference slot holds. The property stores one
/// reference id, so the three setters share the slot and the last setter wins
/// (UNCERTAIN-60, resolved).
#[derive(Clone, Debug, PartialEq, Default)]
pub enum GeometrySlot {
    /// Nothing stored: the `value` getter returns an empty array without an error.
    #[default]
    Empty,
    /// A geometry reference group, in stored-path order.
    GeometryGroup {
        /// The stored paths.
        paths: Vec<StoredPath>,
    },
    /// A custom-SDF-callback reference (the id).
    CustomCallback {
        /// The callback id.
        id: String,
    },
    /// A beam-network reference.
    Beam(BeamNetwork),
}

/// The `GeometryGraphNodeProperty` (section 10.8): one shared slot, three setters, and
/// getters that inspect what the slot refers to. All setters obey the edit preconditions.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct GeometryProperty {
    slot: GeometrySlot,
}

impl GeometryProperty {
    /// An empty property.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// What the slot currently holds.
    #[must_use]
    pub fn slot(&self) -> &GeometrySlot {
        &self.slot
    }

    /// The `value` setter: a null or empty array is an error (code 3); each entry must be
    /// one of the seven accepted kinds (otherwise code 3) and its assembly context must
    /// resolve (otherwise code 3). The set is stored as a reference group.
    pub fn set_value(
        &mut self,
        entries: &[GeometryEntity],
        ctx: &EditContext,
    ) -> Result<(), VolumeError> {
        ctx.check()?;
        if entries.is_empty() {
            return Err(VolumeError::InvalidParameter("value"));
        }
        let mut paths = Vec::with_capacity(entries.len());
        for e in entries {
            let kind = GeometryKind::from_u8(e.kind).ok_or(VolumeError::InvalidGeometryKind)?;
            if !e.context_resolves {
                return Err(VolumeError::UnresolvableGeometryContext);
            }
            paths.push(StoredPath {
                kind,
                object_path: e.object_path.clone(),
            });
        }
        self.slot = GeometrySlot::GeometryGroup { paths };
        Ok(())
    }

    /// The `customSDFCallbackID` setter: a null string is an error (code 3). The id is
    /// resolved through the reference store, which creates the entry if the id was never
    /// registered, so an id may be set before its handler is registered.
    pub fn set_custom_sdf_callback_id(
        &mut self,
        id: Option<&str>,
        ctx: &EditContext,
    ) -> Result<(), VolumeError> {
        ctx.check()?;
        let Some(id) = id else {
            return Err(VolumeError::InvalidParameter("customSDFCallbackID"));
        };
        self.slot = GeometrySlot::CustomCallback { id: id.to_owned() };
        Ok(())
    }

    /// The `beamNetwork` setter: the network is validated here (not at its own set time);
    /// every validation failure is code 3.
    pub fn set_beam_network(
        &mut self,
        net: Option<&BeamNetwork>,
        ctx: &EditContext,
    ) -> Result<(), VolumeError> {
        ctx.check()?;
        validate_beam_network(net)?;
        self.slot = GeometrySlot::Beam(net.expect("validated non-null").clone());
        Ok(())
    }

    /// The `customSDFCallbackID` getter: fails with code 2 unless the slot holds a
    /// custom-callback reference.
    pub fn get_custom_sdf_callback_id(&self) -> Result<&str, VolumeError> {
        match &self.slot {
            GeometrySlot::CustomCallback { id } => Ok(id),
            _ => Err(VolumeError::Internal(
                "customSDFCallbackID getter: the slot holds no custom-callback reference",
            )),
        }
    }

    /// The `beamNetwork` getter: fails with code 3 unless the slot holds a beam-network
    /// reference; returns a fresh copy of the stored data.
    pub fn get_beam_network(&self) -> Result<BeamNetwork, VolumeError> {
        match &self.slot {
            GeometrySlot::Beam(net) => Ok(net.clone()),
            _ => Err(VolumeError::InvalidBeamNetwork),
        }
    }

    /// The `value` getter. `resolves` tests whether a stored object path still resolves to
    /// a live API object.
    ///
    /// Returns an **empty array without an error** when the slot holds no geometry group or
    /// the group yields no non-empty object paths; fails with code 3 when paths exist but
    /// none of them resolves; otherwise returns the resolving entries in stored-path order.
    pub fn get_value(
        &self,
        resolves: impl Fn(&str) -> bool,
    ) -> Result<Vec<StoredPath>, VolumeError> {
        let GeometrySlot::GeometryGroup { paths } = &self.slot else {
            return Ok(Vec::new());
        };
        let non_empty: Vec<&StoredPath> =
            paths.iter().filter(|p| !p.object_path.is_empty()).collect();
        if non_empty.is_empty() {
            return Ok(Vec::new());
        }
        let live: Vec<StoredPath> = non_empty
            .into_iter()
            .filter(|p| resolves(&p.object_path))
            .cloned()
            .collect();
        if live.is_empty() {
            return Err(VolumeError::NoResolvableGeometry);
        }
        Ok(live)
    }
}

/// The `BeamNetwork` value object (section 10.10): beam endpoints, pairs of vertex
/// indices, and one radius per beam end.
///
/// The value object's own setters store arrays without checks; validation happens when the
/// network is assigned to a geometry property ([`validate_beam_network`]).
#[derive(Clone, Debug, PartialEq, Default)]
pub struct BeamNetwork {
    /// Beam endpoints (cm).
    pub vertices: Vec<Point3D>,
    /// Pairs of vertex indices (`size_t[]`); the length must match `radii`.
    pub beams: Vec<usize>,
    /// One radius per beam end, the same length as `beams`: `radii[i]` is the radius at
    /// endpoint `beams[i]`. Each beam is a tapered capsule.
    pub radii: Vec<f64>,
}

impl BeamNetwork {
    /// Builds a network from its three arrays.
    #[must_use]
    pub fn new(vertices: Vec<Point3D>, beams: Vec<usize>, radii: Vec<f64>) -> Self {
        Self {
            vertices,
            beams,
            radii,
        }
    }

    /// The beam segments as index pairs, read left to right. An odd `beams` length is not
    /// rejected (UNCERTAIN-63): the trailing index stays unpaired and produces no segment.
    #[must_use]
    pub fn beam_segments(&self) -> Vec<(usize, usize)> {
        self.beams
            .as_chunks::<2>()
            .0
            .iter()
            .map(|pair| (pair[0], pair[1]))
            .collect()
    }
}

/// The validation run when a `BeamNetwork` is assigned to a geometry property (section
/// 10.10). Every failure is code 3: a null network, no vertices, no beams, no radii, a
/// `beams` length different from the `radii` length, any beam index not smaller than the
/// vertex count, or any negative radius. An odd `beams` length is **not** rejected
/// (UNCERTAIN-63).
pub fn validate_beam_network(net: Option<&BeamNetwork>) -> Result<(), VolumeError> {
    let Some(net) = net else {
        return Err(VolumeError::InvalidBeamNetwork);
    };
    if net.vertices.is_empty() {
        return Err(VolumeError::InvalidBeamNetwork);
    }
    if net.beams.is_empty() {
        return Err(VolumeError::InvalidBeamNetwork);
    }
    if net.radii.is_empty() {
        return Err(VolumeError::InvalidBeamNetwork);
    }
    if net.beams.len() != net.radii.len() {
        return Err(VolumeError::InvalidBeamNetwork);
    }
    if net.beams.iter().any(|&i| i >= net.vertices.len()) {
        return Err(VolumeError::InvalidBeamNetwork);
    }
    if net.radii.iter().any(|&r| r < 0.0) {
        return Err(VolumeError::InvalidBeamNetwork);
    }
    Ok(())
}

/// The `TransformReferenceGraphNodeProperty` (section 10.8): the stored value is an
/// occurrence reference, not a matrix, so the effective transform follows the occurrence
/// when it moves (UNCERTAIN-81, pinned in `model`).
///
/// The setter obeys the edit preconditions. A null reference is not refused by the
/// original's recorded branches; the crate stores it as empty.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct TransformReferenceProperty {
    occurrence: Option<String>,
}

impl TransformReferenceProperty {
    /// An empty property.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The stored occurrence reference, if any.
    #[must_use]
    pub fn occurrence(&self) -> Option<&str> {
        self.occurrence.as_deref()
    }

    /// The `value` setter: stores the occurrence reference (or null as empty).
    pub fn set_value(
        &mut self,
        occurrence: Option<&str>,
        ctx: &EditContext,
    ) -> Result<(), VolumeError> {
        ctx.check()?;
        self.occurrence = occurrence.map(str::to_owned);
        Ok(())
    }
}

/// One property instance of a node: the internal (non-localised) name, the localised
/// description, and the value.
#[derive(Clone, Debug, PartialEq)]
pub struct NodePropertyInstance {
    /// The internal property name.
    pub name: String,
    /// The localised description (changes with the UI language).
    pub description: String,
    /// The stored value.
    pub value: NodePropertyValue,
}

/// The value of a node property, covering the settled subtypes of section 10.8.
///
/// Integer properties carry per-property valid ranges that are UNCERTAIN-55; the crate
/// stores any value and performs no range check. The geometry, transform-reference and
/// control-point-map subtypes live in their own structs.
#[derive(Clone, Debug, PartialEq)]
pub enum NodePropertyValue {
    /// A boolean.
    Bool(bool),
    /// An integer.
    Int(i64),
    /// A double.
    Scalar(f64),
    /// A string (for example an `avk::Formula` expression).
    Str(String),
    /// A vector.
    Vector(Vector3D),
    /// A 3×3 matrix.
    Matrix([[f64; 3]; 3]),
    /// A colour.
    Color(Color),
}

/// `GraphNodeProperties`: `count`, `item(index)` and `itemByName(propertyName)`. Names are
/// the internal (non-localised) names.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct NodeProperties {
    items: Vec<NodePropertyInstance>,
}

impl NodeProperties {
    /// An empty container.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// `item(index)`: `None` when the index is out of range (the API returns null).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&NodePropertyInstance> {
        self.items.get(index)
    }

    /// `itemByName(name)`: `None` when no property carries the internal name.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&NodePropertyInstance> {
        self.items.iter().find(|p| p.name == name)
    }

    /// Appends a property instance.
    pub fn push(&mut self, prop: NodePropertyInstance) {
        self.items.push(prop);
    }

    /// The gated `value` setter shared by every simple subtype: the edit preconditions
    /// first (code 3), then the store. No per-kind range check exists in the crate
    /// (UNCERTAIN-55).
    pub fn set_value(
        &mut self,
        name: &str,
        value: NodePropertyValue,
        ctx: &EditContext,
    ) -> Result<(), VolumeError> {
        ctx.check()?;
        if let Some(prop) = self.items.iter_mut().find(|p| p.name == name) {
            prop.value = value;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ctx() -> EditContext {
        EditContext::editable()
    }

    fn blocked() -> EditContext {
        EditContext::blocked()
    }

    fn scalar_map() -> ControlPointMap<f64> {
        let mut m = ControlPointMap::new();
        m.add_point(0.0, 0.0, 0, &ctx()).unwrap();
        m.add_point(2.0, 4.0, 0, &ctx()).unwrap();
        m
    }

    #[test]
    fn add_point_inserts_sorted_by_parameter() {
        let mut m = ControlPointMap::new();
        m.add_point(2.0, 1.0, 0, &ctx()).unwrap();
        m.add_point(0.0, 0.0, 0, &ctx()).unwrap();
        m.add_point(1.0, 0.5, 0, &ctx()).unwrap();
        let params: Vec<f64> = m.points().iter().map(|p| p.parameter).collect();
        assert_eq!(params, vec![0.0, 1.0, 2.0]);
        // Indices shift after each insert; each point carries a running id.
        assert_eq!(m.item(1).unwrap().value, 0.5);
        let ids: Vec<u64> = m.points().iter().map(|p| p.id).collect();
        assert_eq!(ids, vec![1, 2, 0]); // insert order 2.0(id 0), 0.0(id 1), 1.0(id 2)
    }

    #[test]
    fn exactly_equal_parameter_is_code_2_and_map_unchanged() {
        let mut m = scalar_map();
        let err = m.add_point(2.0, 9.0, 0, &ctx()).unwrap_err();
        assert_eq!(err, VolumeError::DuplicateControlPointParameter);
        assert_eq!(
            err.code(),
            crate::error::VolumeErrorCode::InternalValidationError
        );
        assert_eq!(m.count(), 2);
        assert_eq!(m.item(1).unwrap().value, 4.0);
    }

    #[test]
    fn invalid_interpolator_is_code_2() {
        let mut m = ControlPointMap::new();
        let err = m.add_point(0.0, 0.0, 4, &ctx()).unwrap_err();
        assert_eq!(err, VolumeError::InvalidInterpolator);
        assert_eq!(
            err.code(),
            crate::error::VolumeErrorCode::InternalValidationError
        );
        assert_eq!(m.count(), 0);
        // Ordinals 0..=3 are accepted.
        for ord in 0..=3 {
            assert!(m.add_point(ord as f64, 0.0, ord, &ctx()).is_ok());
        }
    }

    #[test]
    fn map_edits_obey_edit_preconditions() {
        let mut m = ControlPointMap::new();
        assert!(m.add_point(0.0, 0.0, 0, &blocked()).is_err());
        assert_eq!(m.count(), 0);
        m.add_point(0.0, 0.0, 0, &ctx()).unwrap();
        assert!(!m.remove_point(0, &blocked()));
        assert_eq!(m.count(), 1);
        assert!(!m.clear(&blocked()));
        assert_eq!(m.count(), 1);
        assert!(m.remove_point(0, &ctx()));
        assert!(m.clear(&ctx()));
        assert_eq!(m.count(), 0);
    }

    #[test]
    fn remove_out_of_range_is_false() {
        let mut m = scalar_map();
        assert!(!m.remove_point(2, &ctx()));
        assert!(!m.remove_point(usize::MAX, &ctx()));
        assert_eq!(m.count(), 2);
    }

    #[test]
    fn evaluation_ends_clamp_and_empty_is_zero() {
        let m = scalar_map();
        assert_eq!(ControlPointMap::<f64>::new().evaluate(0.5), 0.0);
        // t ≤ first parameter → first value; t ≥ last parameter → last value.
        assert_eq!(m.evaluate(-5.0), 0.0);
        assert_eq!(m.evaluate(0.0), 0.0);
        assert_eq!(m.evaluate(2.0), 4.0);
        assert_eq!(m.evaluate(99.0), 4.0);
        // One-point map: always its value.
        let mut one = ControlPointMap::new();
        one.add_point(3.0, 7.0, 1, &ctx()).unwrap();
        assert_eq!(one.evaluate(-1.0), 7.0);
        assert_eq!(one.evaluate(3.0), 7.0);
        assert_eq!(one.evaluate(100.0), 7.0);
    }

    #[test]
    fn linear_segment_and_interior_point_value() {
        let m = scalar_map(); // (0,0) → (2,4), linear
        assert_eq!(m.evaluate(1.0), 2.0);
        // t exactly on an interior point uses the segment that ends there and returns
        // that point's value.
        let mut three = ControlPointMap::new();
        three.add_point(0.0, 0.0, 0, &ctx()).unwrap();
        three.add_point(1.0, 3.0, 0, &ctx()).unwrap();
        three.add_point(2.0, 9.0, 0, &ctx()).unwrap();
        assert_eq!(three.evaluate(1.0), 3.0);
    }

    #[test]
    fn left_points_interpolator_is_the_one_used() {
        // Left point Linear, right point Nearest: the linear behaviour wins.
        let mut m = ControlPointMap::new();
        m.add_point(0.0, 0.0, 0, &ctx()).unwrap(); // Linear
        m.add_point(1.0, 10.0, 1, &ctx()).unwrap(); // Nearest
        assert_eq!(m.evaluate(0.25), 2.5);
    }

    #[test]
    fn hermite_form_and_forced_zero_ends() {
        // Two-point map: the segment is both first and last, so m0 = m1 = 0 and the
        // value is 3Δy·s² − 2Δy·s³ (Cubic and Smooth agree — UNCERTAIN-62 pin).
        for ord in [2u8, 3] {
            let mut m = ControlPointMap::new();
            m.add_point(0.0, 0.0, ord, &ctx()).unwrap();
            m.add_point(1.0, 1.0, ord, &ctx()).unwrap();
            assert_eq!(m.evaluate(0.5), 0.5, "ord {ord}");
            assert_eq!(m.evaluate(0.25), 3.0 * 0.0625 - 2.0 * 0.015625, "ord {ord}");
        }
        // A three-point Cubic map with a central-difference tangent at the interior
        // point: segment 1 gets m0 = (y2 − y0)/(t2 − t0).
        let mut m = ControlPointMap::new();
        m.add_point(0.0, 0.0, 2, &ctx()).unwrap();
        m.add_point(1.0, 1.0, 2, &ctx()).unwrap();
        m.add_point(2.0, 0.0, 2, &ctx()).unwrap();
        // Segment 0: m0 = 0 (first), m1 = (y2 − y0)/(t2 − t0) = 0.
        // s = 0.5: y = 0 + 0 + (3·1 − 0 − 0)·0.25 + (0 + 0 − 2)·0.125 = 0.75 − 0.25 = 0.5
        assert_eq!(m.evaluate(0.5), 0.5);
    }

    #[test]
    fn colour_map_interpolates_all_four_channels() {
        let mut m = ControlPointMap::<Color>::new();
        assert_eq!(m.evaluate(0.5), Color::ZERO);
        m.add_point(0.0, Color::new(0.0, 0.0, 0.0, 0.0), 0, &ctx())
            .unwrap();
        m.add_point(1.0, Color::new(1.0, 2.0, 3.0, 4.0), 0, &ctx())
            .unwrap();
        assert_eq!(m.evaluate(0.5), Color::new(0.5, 1.0, 1.5, 2.0));
    }

    #[test]
    fn running_ids_survive_clear() {
        let mut m = ControlPointMap::new();
        m.add_point(0.0, 0.0, 0, &ctx()).unwrap();
        assert_eq!(m.item(0).unwrap().id, 0);
        assert!(m.clear(&ctx()));
        assert_eq!(m.count(), 0);
        m.add_point(0.0, 0.0, 0, &ctx()).unwrap();
        assert_eq!(m.item(0).unwrap().id, 1);
    }

    fn net(vertices: usize, beams: Vec<usize>, radii: Vec<f64>) -> BeamNetwork {
        BeamNetwork::new(
            (0..vertices)
                .map(|i| Point3D::new(i as f64, 0.0, 0.0))
                .collect(),
            beams,
            radii,
        )
    }

    #[test]
    fn beam_network_validation_failures_are_code_3() {
        assert!(validate_beam_network(None).is_err());
        // No vertices / no beams / no radii.
        assert!(validate_beam_network(Some(&net(0, vec![0], vec![1.0]))).is_err());
        assert!(validate_beam_network(Some(&net(2, vec![], vec![1.0]))).is_err());
        assert!(validate_beam_network(Some(&net(2, vec![0], vec![]))).is_err());
        // beams length ≠ radii length.
        assert!(validate_beam_network(Some(&net(2, vec![0, 1], vec![1.0]))).is_err());
        // Index ≥ vertex count.
        assert!(validate_beam_network(Some(&net(2, vec![0, 5], vec![1.0, 1.0]))).is_err());
        // Negative radius.
        assert!(validate_beam_network(Some(&net(2, vec![0, 1], vec![1.0, -0.5]))).is_err());
        // A valid network passes; an all-zero radius is not negative.
        assert!(validate_beam_network(Some(&net(2, vec![0, 1], vec![0.0, 0.0]))).is_ok());
        assert_eq!(
            validate_beam_network(None).unwrap_err().code(),
            crate::error::VolumeErrorCode::BadApiCallError
        );
    }

    #[test]
    fn odd_beams_length_is_accepted_and_trailing_index_unpaired() {
        // UNCERTAIN-63: accepted; pairs read left to right, the trailing index unpaired.
        let n = net(3, vec![0, 1, 2], vec![0.1, 0.2, 0.3]);
        assert!(validate_beam_network(Some(&n)).is_ok());
        assert_eq!(n.beam_segments(), vec![(0, 1)]);
    }

    fn entity(kind: u8, path: &str, ctx_ok: bool) -> GeometryEntity {
        GeometryEntity {
            kind,
            object_path: path.to_owned(),
            context_resolves: ctx_ok,
        }
    }

    #[test]
    fn geometry_setters_check_kind_context_and_empty_array() {
        let mut g = GeometryProperty::new();
        assert_eq!(
            g.set_value(&[], &ctx()).unwrap_err(),
            VolumeError::InvalidParameter("value")
        );
        assert_eq!(
            g.set_value(&[entity(7, "p", true)], &ctx()).unwrap_err(),
            VolumeError::InvalidGeometryKind
        );
        assert_eq!(
            g.set_value(&[entity(0, "p", false)], &ctx()).unwrap_err(),
            VolumeError::UnresolvableGeometryContext
        );
        assert!(
            g.set_value(&[entity(0, "a", true), entity(6, "b", true)], &ctx())
                .is_ok()
        );
        // All seven kinds are accepted.
        for kind in 0..=6 {
            assert!(g.set_value(&[entity(kind, "p", true)], &ctx()).is_ok());
        }
    }

    #[test]
    fn geometry_slot_last_setter_wins() {
        let mut g = GeometryProperty::new();
        g.set_value(&[entity(0, "a", true)], &ctx()).unwrap();
        assert!(matches!(g.slot(), GeometrySlot::GeometryGroup { .. }));
        g.set_custom_sdf_callback_id(Some("cb-1"), &ctx()).unwrap();
        assert!(matches!(g.slot(), GeometrySlot::CustomCallback { .. }));
        g.set_beam_network(Some(&net(2, vec![0, 1], vec![1.0, 1.0])), &ctx())
            .unwrap();
        assert!(matches!(g.slot(), GeometrySlot::Beam(_)));
    }

    #[test]
    fn geometry_getters_inspect_the_slot() {
        let mut g = GeometryProperty::new();
        // Empty slot: value getter returns an empty array without an error; the other
        // getters fail (code 2 / code 3).
        assert_eq!(g.get_value(|_| true).unwrap(), vec![]);
        assert_eq!(g.get_custom_sdf_callback_id().unwrap_err().code() as i32, 2);
        assert_eq!(g.get_beam_network().unwrap_err().code() as i32, 3);
        // Callback-id getter only on a callback reference.
        g.set_custom_sdf_callback_id(Some("cb-1"), &ctx()).unwrap();
        assert_eq!(g.get_custom_sdf_callback_id().unwrap(), "cb-1");
        // Beam getter only on a beam reference; re-setting the slot flips both getters.
        g.set_beam_network(Some(&net(2, vec![0, 1], vec![1.0, 1.0])), &ctx())
            .unwrap();
        assert_eq!(g.get_custom_sdf_callback_id().unwrap_err().code() as i32, 2);
        assert_eq!(g.get_beam_network().unwrap().beams, vec![0, 1]);
    }

    #[test]
    fn geometry_value_getter_drop_and_none_resolve() {
        let mut g = GeometryProperty::new();
        g.set_value(
            &[
                entity(0, "a", true),
                entity(0, "", true),
                entity(0, "b", true),
            ],
            &ctx(),
        )
        .unwrap();
        // Empty paths are skipped; resolving entries come back in stored order.
        let live = g.get_value(|p| p == "a").unwrap();
        assert_eq!(live.len(), 1);
        assert_eq!(live[0].object_path, "a");
        // All paths resolve.
        assert_eq!(g.get_value(|_| true).unwrap().len(), 2);
        // Paths exist but none resolves: code 3.
        assert_eq!(g.get_value(|_| false).unwrap_err().code() as i32, 3);
        // A group of only empty paths: empty array without an error.
        let mut g2 = GeometryProperty::new();
        g2.set_value(&[entity(0, "", true)], &ctx()).unwrap();
        assert_eq!(g2.get_value(|_| true).unwrap(), vec![]);
    }

    #[test]
    fn geometry_setters_obey_edit_preconditions() {
        let mut g = GeometryProperty::new();
        assert!(g.set_value(&[entity(0, "a", true)], &blocked()).is_err());
        assert!(
            g.set_custom_sdf_callback_id(Some("cb"), &blocked())
                .is_err()
        );
        assert!(
            g.set_beam_network(Some(&net(2, vec![0, 1], vec![1.0, 1.0])), &blocked())
                .is_err()
        );
        assert!(matches!(g.slot(), GeometrySlot::Empty));
        // Null callback id is code 3.
        assert_eq!(
            g.set_custom_sdf_callback_id(None, &ctx()).unwrap_err(),
            VolumeError::InvalidParameter("customSDFCallbackID")
        );
    }

    #[test]
    fn transform_reference_setter_is_gated_and_stores_the_reference() {
        let mut t = TransformReferenceProperty::new();
        assert!(t.set_value(Some("occ-1"), &blocked()).is_err());
        assert_eq!(t.occurrence(), None);
        assert!(t.set_value(Some("occ-1"), &ctx()).is_ok());
        assert_eq!(t.occurrence(), Some("occ-1"));
        // Null stores as empty, no error.
        assert!(t.set_value(None, &ctx()).is_ok());
        assert_eq!(t.occurrence(), None);
    }

    #[test]
    fn node_properties_container_and_gated_setter() {
        let mut props = NodeProperties::new();
        props.push(NodePropertyInstance {
            name: "radius".to_owned(),
            description: "Radius".to_owned(),
            value: NodePropertyValue::Scalar(1.0),
        });
        assert_eq!(props.count(), 1);
        assert!(props.item(1).is_none());
        assert!(props.item_by_name("nope").is_none());
        assert_eq!(
            props.item_by_name("radius").unwrap().value,
            NodePropertyValue::Scalar(1.0)
        );
        // Gated setter: blocked context leaves the value unchanged, code 3.
        assert!(
            props
                .set_value("radius", NodePropertyValue::Scalar(2.0), &blocked())
                .is_err()
        );
        assert_eq!(
            props.item_by_name("radius").unwrap().value,
            NodePropertyValue::Scalar(1.0)
        );
        assert!(
            props
                .set_value("radius", NodePropertyValue::Scalar(2.0), &ctx())
                .is_ok()
        );
        assert_eq!(
            props.item_by_name("radius").unwrap().value,
            NodePropertyValue::Scalar(2.0)
        );
        // Unknown name: no error, nothing stored.
        assert!(
            props
                .set_value("nope", NodePropertyValue::Bool(true), &ctx())
                .is_ok()
        );
        assert_eq!(props.count(), 1);
    }

    /// UNCERTAIN-62 (item 4): the segment evaluator is settled; the per-type maths stands.
    /// Settled (2026-12-21, decompiled): FUN_180295030 (AVKCoreGraph 0x1802_95030) is the
    /// control-point-map segment evaluator — the caller at dump line 75689 names
    /// the struct `ControlPointMapEval<double>`; also called from dump lines 12480, 143211
    /// and 70891/70892/71013/71014 (two-map
    /// component evals). Structure: empty → 0.0; clamp at both ends (x ≤ first key → first
    /// value; x ≥ last key → last value); entries are 0x58-byte (11-double) records; the
    /// per-entry interpolation callable sits at entry double offset 7 (byte 0x38) and is
    /// called as (x, map_ptr); the scan picks the first entry with key ≥ x. The
    /// interpolation-type strings exist ("CtrlPtMap" 1805f5ec8, "Unsupported interpolation
    /// type" 1805f5ed8, "cubic" 1805f5f74, "smooth" 1805f5f7c, "linear" 1805f5f84,
    /// "nearest" 1805f5f90), and a callable region 0x1800_b49b0..0x1800_b4d60 (DAT_1800b4ca0,
    /// LAB_1800b49b0, LAB_1800b4d60) is referenced as stored function pointers (0x1800_b3c90
    /// at dump lines 13870/13895; dump line 145627 builds a "linear" record)
    /// — but the bodies are not emitted in the dump. Open: which of Cubic and Smooth uses
    /// the Hermite form, each one's tangent rule, and Nearest's tie at the midpoint.
    /// Caution: 0x1800_b3c90/0x1800_b3f90 may be VolCircle-related (RTTI `VolCircleEvalImpl`
    /// 18074cb18) — verify linkage before citing them. The crate uses the
    /// Hermite form with central-difference neighbour tangents for Cubic and Smooth
    /// (m0 forced to 0 on the first segment, m1 forced to 0 on the last), and
    /// nearest-ties-to-left. Compare these values against Fusion:
    #[test]
    #[ignore = "needs differential confirmation"]
    fn uncertain_interpolator_maths() {
        // UNCERTAIN-62: which of Cubic and Smooth uses the Hermite form, each one's
        // tangent rule, and Nearest's tie at the midpoint are open. The crate uses the
        // Hermite form with central-difference neighbour tangents for Cubic and Smooth
        // (m0 forced to 0 on the first segment, m1 forced to 0 on the last), and
        // nearest-ties-to-left. Compare these values against Fusion:
        let mut cubic = ControlPointMap::new();
        cubic.add_point(0.0, 0.0, 2, &ctx()).unwrap();
        cubic.add_point(1.0, 0.5, 2, &ctx()).unwrap();
        cubic.add_point(2.0, 0.0, 2, &ctx()).unwrap();
        // Segment 0 of the crate: m0 = 0 (first segment), m1 = (y2 − y0)/(t2 − t0) = 0,
        // so y(0.5) = 3·0.5·0.25 − 2·0.5·0.125 = 0.25.
        assert_eq!(cubic.evaluate(0.5), 0.25);
        // Smooth runs the same crate maths (the distinction is the open question).
        let mut smooth = ControlPointMap::new();
        smooth.add_point(0.0, 0.0, 3, &ctx()).unwrap();
        smooth.add_point(1.0, 0.5, 3, &ctx()).unwrap();
        smooth.add_point(2.0, 0.0, 3, &ctx()).unwrap();
        assert_eq!(smooth.evaluate(0.5), 0.25);
        // Nearest at the exact midpoint ties to the left point.
        let mut nearest = ControlPointMap::new();
        nearest.add_point(0.0, 7.0, 1, &ctx()).unwrap();
        nearest.add_point(1.0, 9.0, 1, &ctx()).unwrap();
        assert_eq!(nearest.evaluate(0.5), 7.0);
    }

    /// U-63 (item 10): settled (2026-12-21, decompiled): `BeamNetworkData` stores the
    /// segments as a flat `vector<int>` (`segments()` 0x1801_d9950, object offset 0x18)
    /// and the radii as a `vector<double>` (`radii()` 0x1801_d9970, offset 0x30);
    /// `operator_bool` (0x1801_d9940) is only a null check. No explicit odd-length
    /// rejection appears in the dumped constructors or accessors, and a flat index
    /// vector is consistent with left-to-right pair reading where a trailing odd index
    /// is left unpaired; the pair iteration lives in the SDF consumer, outside the
    /// dumped accessors. See UNCERTAIN.md item 10.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn uncertain_odd_beams() {
        // UNCERTAIN-63: an odd `beams` length is not rejected by an explicit check; the
        // crate accepts it, pairs are read left to right and the trailing index stays
        // unpaired. Compare the validation outcome and the segment reading against
        // Fusion for a three-entry beams array.
        let n = net(3, vec![0, 1, 2], vec![0.1, 0.2, 0.3]);
        assert!(validate_beam_network(Some(&n)).is_ok());
        assert_eq!(n.beam_segments(), vec![(0, 1)]);
        let mut g = GeometryProperty::new();
        assert!(g.set_beam_network(Some(&n), &ctx()).is_ok());
    }
}
