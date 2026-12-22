//! The node-property model: the property container, the control-point
//! maps (scalar and colour) with their evaluation, the `BeamNetwork` value object,
//! the shared-slot geometry property and the transform-reference property.
//!
//! Every mutating operation here obeys the edit preconditions through an
//! [`EditContext`]: the model must belong to a `VolumetricCustomFeature` and the timeline
//! marker must sit immediately after it, or the edit fails with code 3 and the model is
//! left unchanged. The two documented exceptions (`registerCustomSDFCallback`, the
//! `GraphNode.name` setter) live in their own modules.

use cw_math::Matrix4;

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
/// Colour maps run the scalar evaluation on each of the four channels independently.
pub trait CpValue: Clone + PartialEq {
    /// The value an empty map evaluates to: 0 for scalars, all four channels 0 for colours.
    const EMPTY: Self;

    /// The number of channels (1 for scalars, 4 for colours).
    const CHANNELS: usize;

    /// Channel `c` of the value.
    fn channel(&self, c: usize) -> f64;

    /// Sets channel `c` of the value.
    fn set_channel(&mut self, c: usize, v: f64);
}

impl CpValue for f64 {
    const EMPTY: Self = 0.0;
    const CHANNELS: usize = 1;

    fn channel(&self, _: usize) -> f64 {
        *self
    }

    fn set_channel(&mut self, _: usize, v: f64) {
        *self = v;
    }
}

impl CpValue for Color {
    const EMPTY: Self = Color::ZERO;
    const CHANNELS: usize = 4;

    fn channel(&self, c: usize) -> f64 {
        match c {
            0 => self.r,
            1 => self.g,
            2 => self.b,
            _ => self.a,
        }
    }

    fn set_channel(&mut self, c: usize, v: f64) {
        match c {
            0 => self.r = v,
            1 => self.g = v,
            2 => self.b = v,
            _ => self.a = v,
        }
    }
}

/// A control-point map: sorted by parameter, insertion by binary search.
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
    /// The interpolator is passed as the raw ordinal the API boundary receives. Check order:
    /// an interpolator outside the four enum values (code 2), then an exactly-equal
    /// parameter (code 2), then the edit preconditions (code 3). The map is unchanged on any
    /// failure.
    pub fn add_point(
        &mut self,
        parameter: f64,
        value: V,
        interpolator: u8,
        ctx: &EditContext,
    ) -> Result<bool, VolumeError> {
        let interp = ControlPointInterpolators::from_ord(interpolator)
            .ok_or(VolumeError::InvalidInterpolator)?;
        // Binary search: the insertion point is the first index whose parameter is not less.
        let at = self.points.partition_point(|p| p.parameter < parameter);
        if self
            .points
            .get(at)
            .is_some_and(|p| p.parameter == parameter)
        {
            return Err(VolumeError::DuplicateControlPointParameter);
        }
        ctx.check()?;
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

    /// `removePoint(index)`: an index out of range is code 3, checked before the edit
    /// preconditions (code 3). The map is unchanged on any failure.
    pub fn remove_point(&mut self, index: usize, ctx: &EditContext) -> Result<(), VolumeError> {
        if index >= self.points.len() {
            return Err(VolumeError::ControlPointIndexOutOfRange);
        }
        ctx.check()?;
        self.points.remove(index);
        Ok(())
    }

    /// `clear()`: the edit preconditions fail with code 3 and leave the map unchanged; the
    /// running id keeps increasing.
    pub fn clear(&mut self, ctx: &EditContext) -> Result<(), VolumeError> {
        ctx.check()?;
        self.points.clear();
        Ok(())
    }

    /// The evaluation at parameter `t`: see [`cpmap_eval`].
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

/// The slope from point `a` to point `b` of one channel, or 0 when their parameters are
/// equal.
fn slope<V: CpValue>(a: &ControlPoint<V>, b: &ControlPoint<V>, c: usize) -> f64 {
    let dt = b.parameter - a.parameter;
    if dt == 0.0 {
        0.0
    } else {
        (b.value.channel(c) - a.value.channel(c)) * (1.0 / dt)
    }
}

/// The point at index `k` clamped into the map.
fn clamped<V>(points: &[ControlPoint<V>], k: isize) -> &ControlPoint<V> {
    &points[k.clamp(0, points.len() as isize - 1) as usize]
}

/// The left (`right == false`) or right tangent of point `k` of one channel, by that
/// point's own interpolator.
fn tangent<V: CpValue>(points: &[ControlPoint<V>], k: usize, right: bool, c: usize) -> f64 {
    let k = k as isize;
    match points[k as usize].interpolator {
        ControlPointInterpolators::Smooth => {
            if right {
                slope(clamped(points, k), clamped(points, k + 2), c)
            } else {
                slope(clamped(points, k - 1), clamped(points, k + 1), c)
            }
        }
        ControlPointInterpolators::Linear => slope(clamped(points, k), clamped(points, k + 1), c),
        ControlPointInterpolators::Nearest | ControlPointInterpolators::Cubic => 0.0,
    }
}

/// The control-point-map evaluation, per channel:
///
/// - an empty map, or a NaN `t`, evaluates to [`CpValue::EMPTY`] (0, or all channels 0);
/// - a one-point map, or any `t` ≤ the first parameter, gives the first value; any `t` ≥
///   the last parameter gives the last value;
/// - otherwise the segment from point `i` (A) to point `i + 1` (B) is the first with
///   `t_B ≥ t`, and A's interpolator evaluates it:
///   - `Linear`: with `u = (t_B − t)/(t_B − t_A)`, the value `(1 − u)·y_B + u·y_A`;
///   - `Nearest`: `y_A` when the segment midpoint is above `t`, otherwise `y_B` (an exact
///     midpoint goes to B);
///   - `Cubic`: the smoothstep `w = (3 − 2u)·u²` and the value `(1 − w)·y_B + w·y_A`;
///   - `Smooth`: the Hermite segment with tangents scaled by the segment length
///     `Δ = t_B − t_A`; the start tangent is the right tangent of point `i − 1` and the end
///     tangent the left tangent of point `i + 1`, each by that point's own interpolator
///     (Smooth: the slope across its neighbours, `P(k−1)→P(k+1)` on the left and
///     `P(k)→P(k+2)` on the right; Linear: the slope of its own segment; Nearest and Cubic:
///     0), and 0 on the first and last segments.
#[must_use]
pub fn cpmap_eval<V: CpValue>(points: &[ControlPoint<V>], t: f64) -> V {
    let n = points.len();
    if n == 0 || t.is_nan() {
        return V::EMPTY;
    }
    if n == 1 || t <= points[0].parameter {
        return points[0].value.clone();
    }
    if t >= points[n - 1].parameter {
        return points[n - 1].value.clone();
    }
    let i = (0..n - 1)
        .find(|&i| points[i + 1].parameter >= t)
        .unwrap_or(n - 2);
    let a = &points[i];
    let b = &points[i + 1];
    let mut out = a.value.clone();
    for c in 0..V::CHANNELS {
        let (ya, yb) = (a.value.channel(c), b.value.channel(c));
        let v = match a.interpolator {
            ControlPointInterpolators::Linear => {
                let u = (b.parameter - t) / (b.parameter - a.parameter);
                (1.0 - u) * yb + u * ya
            }
            ControlPointInterpolators::Nearest => {
                if (a.parameter + b.parameter) * 0.5 > t {
                    ya
                } else {
                    yb
                }
            }
            ControlPointInterpolators::Cubic => {
                let u = (b.parameter - t) / (b.parameter - a.parameter);
                let w = (3.0 - (u + u)) * u * u;
                (1.0 - w) * yb + w * ya
            }
            ControlPointInterpolators::Smooth => {
                let delta = b.parameter - a.parameter;
                let s = (t - a.parameter) / delta;
                let m0 = if i == 0 {
                    0.0
                } else {
                    tangent(points, i - 1, true, c)
                };
                let m1 = if i + 2 >= n {
                    0.0
                } else {
                    tangent(points, i + 1, false, c)
                };
                let (m0, m1) = (m0 * delta, m1 * delta);
                let dy = yb - ya;
                let ca = (m1 + m0) - (dy + dy);
                let cb = (3.0 * dy - m1) - (m0 + m0);
                ((ca * s + cb) * s + m0) * s + ya
            }
        };
        out.set_channel(c, v);
    }
    out
}

/// The seven geometry entity kinds accepted by the `value` setter.
///
/// The raw ordinal the API boundary receives is mapped by [`GeometryKind::from_u8`]; the
/// ordinals themselves are the crate's own.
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
/// reference id, so the three setters share the slot and the last setter wins.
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

/// The `GeometryGraphNodeProperty`: one shared slot, three setters, and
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

    /// The `customSDFCallbackID` setter: a null string is an error (code 3). An id may be set
    /// before its handler is registered.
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

    /// The `beamNetwork` setter: the network is validated here (not at its own set time,
    /// see [`validate_beam_network`]); on any failure the slot is left unchanged.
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

/// The `BeamNetwork` value object: beam endpoints, pairs of vertex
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

    /// The beam segments as index pairs: beam `k` joins `beams[2k]` and `beams[2k + 1]`.
    #[must_use]
    pub fn beam_segments(&self) -> Vec<(usize, usize)> {
        self.beams
            .as_chunks::<2>()
            .0
            .iter()
            .map(|pair| (pair[0], pair[1]))
            .collect()
    }

    /// The signed distance of a validated network at `p`: the minimum over the beams of the
    /// tapered-capsule distance. For beam `k` from `A` to `B` with radii `r0 = radii[2k]` and
    /// `r1 = radii[2k + 1]`, the closest axis point `C` has parameter `τ` (0 when
    /// `(p − A)·(B − A) < 0`, otherwise the projection, with `τ ≥ 1` — and a zero-length beam —
    /// taking `τ = 1`, `C = B`), and the distance is `|p − C| − ((1 − τ)·r0 + τ·r1)`.
    #[must_use]
    pub fn signed_distance(&self, p: Point3D) -> f64 {
        let mut best = f64::MAX;
        for (k, &(ia, ib)) in self.beam_segments().iter().enumerate() {
            let (a, b) = (self.vertices[ia], self.vertices[ib]);
            let (r0, r1) = (self.radii[2 * k], self.radii[2 * k + 1]);
            let ab = b - a;
            let e = (p - a).dot(ab);
            let (tau, c) = if e < 0.0 {
                (0.0, a)
            } else {
                let tau = e / ab.length_squared();
                if tau < 1.0 {
                    (tau, a + ab * tau)
                } else {
                    (1.0, b)
                }
            };
            let d = (p - c).length() - ((1.0 - tau) * r0 + tau * r1);
            if d < best {
                best = d;
            }
        }
        best
    }
}

/// The validation run when a `BeamNetwork` is assigned to a geometry property, in order: a
/// null network, no vertices, no beams, no radii, a `beams` length different from the
/// `radii` length, any beam index not smaller than the vertex count, or any negative radius
/// fails with code 3; then the distance field's own check refuses an odd `beams` length
/// with code 2.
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
    if net.beams.len() % 2 != 0 {
        return Err(VolumeError::Internal(
            "beam network: the beams array must hold index pairs",
        ));
    }
    Ok(())
}

/// The `TransformReferenceGraphNodeProperty`: an occurrence reference plus the copy of the
/// occurrence's transform taken when the reference was set.
///
/// Evaluation reads only the stored copy. The copy is refreshed when the model recomputes
/// (see [`crate::model::VolFieldModel::recompute`]): a moved occurrence is picked up then,
/// not by an evaluation made before; a deleted occurrence keeps its last copy. An unset
/// reference has no copy. The setter obeys the edit preconditions; a null reference is
/// stored as empty.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct TransformReferenceProperty {
    occurrence: Option<String>,
    transform: Option<Matrix4>,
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

    /// The stored transform copy evaluation reads, if any.
    #[must_use]
    pub fn transform(&self) -> Option<&Matrix4> {
        self.transform.as_ref()
    }

    /// The `value` setter: stores the occurrence reference with a copy of its current
    /// transform (or clears both for null).
    pub fn set_value(
        &mut self,
        occurrence: Option<(&str, Matrix4)>,
        ctx: &EditContext,
    ) -> Result<(), VolumeError> {
        ctx.check()?;
        self.occurrence = occurrence.map(|(id, _)| id.to_owned());
        self.transform = occurrence.map(|(_, m)| m);
        Ok(())
    }

    /// Replaces the stored copy (the recompute refresh of a live occurrence).
    pub fn refresh(&mut self, transform: Matrix4) {
        if self.occurrence.is_some() {
            self.transform = Some(transform);
        }
    }
}

/// The operator names the `op` property of the `BinaryOperator*` nodes accepts, matched
/// exactly; setting any other name fails with code 1 and the old value stays.
pub const BINARY_OPERATOR_OPS: [&str; 5] = ["add", "subtract", "multiply", "minimum", "maximum"];

/// One property instance of a node: the non-localised name, the localised
/// description, and the value.
#[derive(Clone, Debug, PartialEq)]
pub struct NodePropertyInstance {
    /// The non-localised property name.
    pub name: String,
    /// The localised description (changes with the UI language).
    pub description: String,
    /// The stored value.
    pub value: NodePropertyValue,
}

/// The value of a node property. Values have no declared ranges: any value of the property's
/// kind is stored as given.
#[derive(Clone, Debug, PartialEq)]
pub enum NodePropertyValue {
    /// A boolean.
    Bool(bool),
    /// An integer.
    Int(i64),
    /// A double.
    Scalar(f64),
    /// A string (for example a formula expression).
    Str(String),
    /// A vector.
    Vector(Vector3D),
    /// A colour.
    Color(Color),
    /// A transform reference.
    TransformRef(TransformReferenceProperty),
    /// A geometry reference (the shared-slot property).
    Geometry(GeometryProperty),
    /// A reference to an external resource by id (the texture image); `None` when unset.
    Reference(Option<String>),
    /// A scalar control-point map.
    ScalarMap(ControlPointMap<f64>),
    /// A colour control-point map.
    ColorMap(ControlPointMap<Color>),
}

/// `GraphNodeProperties`: `count`, `item(index)` and `itemByName(propertyName)`. Names are
/// the non-localised names.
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

    /// `itemByName(name)`: `None` when no property carries the non-localised name.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&NodePropertyInstance> {
        self.items.iter().find(|p| p.name == name)
    }

    /// Appends a property instance.
    pub fn push(&mut self, prop: NodePropertyInstance) {
        self.items.push(prop);
    }

    /// The gated `value` setter: the edit preconditions first (code 3); a value of another
    /// kind than the stored one is refused with code 2, leaving the old value in place. An `op`
    /// name outside [`BINARY_OPERATOR_OPS`] is refused by the node's change handler with
    /// code 1, also leaving the old value. A name the node does not have is accepted and
    /// stores nothing.
    pub fn set_value(
        &mut self,
        name: &str,
        value: NodePropertyValue,
        ctx: &EditContext,
    ) -> Result<(), VolumeError> {
        ctx.check()?;
        let Some(prop) = self.items.iter_mut().find(|p| p.name == name) else {
            return Ok(());
        };
        if std::mem::discriminant(&prop.value) != std::mem::discriminant(&value) {
            return Err(VolumeError::Internal(
                "the value has another kind than the property",
            ));
        }
        if name == "op"
            && let NodePropertyValue::Str(op) = &value
            && !BINARY_OPERATOR_OPS.contains(&op.as_str())
        {
            return Err(VolumeError::Unexpected("the operator name is not known"));
        }
        prop.value = value;
        Ok(())
    }

    /// Mutable access to a stored value by name (for the reference, geometry and map
    /// properties, which carry their own gated setters).
    pub fn value_mut(&mut self, name: &str) -> Option<&mut NodePropertyValue> {
        self.items
            .iter_mut()
            .find(|p| p.name == name)
            .map(|p| &mut p.value)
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
        // The interpolator is checked before the duplicate parameter and the preconditions.
        let mut m = scalar_map();
        let err = m.add_point(2.0, 9.0, 4, &blocked()).unwrap_err();
        assert_eq!(err, VolumeError::InvalidInterpolator);
        let mut m = ControlPointMap::new();
        // Ordinals 0..=3 are accepted.
        for ord in 0..=3 {
            assert!(m.add_point(ord as f64, 0.0, ord, &ctx()).is_ok());
        }
    }

    #[test]
    fn map_edits_obey_edit_preconditions() {
        use crate::error::VolumeErrorCode;
        let mut m = ControlPointMap::new();
        let err = m.add_point(0.0, 0.0, 0, &blocked()).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(m.count(), 0);
        m.add_point(0.0, 0.0, 0, &ctx()).unwrap();
        // A duplicate parameter is code 2 even when the marker blocks edits.
        let err = m.add_point(0.0, 1.0, 0, &blocked()).unwrap_err();
        assert_eq!(err, VolumeError::DuplicateControlPointParameter);
        let err = m.remove_point(0, &blocked()).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(m.count(), 1);
        let err = m.clear(&blocked()).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(m.count(), 1);
        m.remove_point(0, &ctx()).unwrap();
        m.clear(&ctx()).unwrap();
        assert_eq!(m.count(), 0);
    }

    #[test]
    fn remove_out_of_range_is_code_3_before_the_preconditions() {
        let mut m = scalar_map();
        for index in [2, usize::MAX] {
            let err = m.remove_point(index, &blocked()).unwrap_err();
            assert_eq!(err, VolumeError::ControlPointIndexOutOfRange);
            assert_eq!(err.code(), crate::error::VolumeErrorCode::BadApiCallError);
        }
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
    fn two_point_cubic_and_smooth_agree() {
        // A lone segment: Cubic is the smoothstep and Smooth has zero end tangents, so both
        // give 3Δy·s² − 2Δy·s³.
        for ord in [2u8, 3] {
            let mut m = ControlPointMap::new();
            m.add_point(0.0, 0.0, ord, &ctx()).unwrap();
            m.add_point(1.0, 1.0, ord, &ctx()).unwrap();
            assert_eq!(m.evaluate(0.5), 0.5, "ord {ord}");
            assert_eq!(m.evaluate(0.25), 3.0 * 0.0625 - 2.0 * 0.015625, "ord {ord}");
        }
    }

    fn map_of(keys: &[(f64, f64, u8)]) -> ControlPointMap<f64> {
        let mut m = ControlPointMap::new();
        for &(t, y, ord) in keys {
            m.add_point(t, y, ord, &ctx()).unwrap();
        }
        m
    }

    #[test]
    fn smooth_cubic_and_linear_segments() {
        let keys = |ord| {
            map_of(&[
                (0.0, 0.0, ord),
                (1.0, 1.0, ord),
                (2.0, 0.0, ord),
                (3.0, 3.0, ord),
            ])
        };
        let (smooth, cubic, linear) = (keys(3), keys(2), keys(0));
        let table: [(f64, f64, f64, f64); 9] = [
            (0.25, 0.15625, 0.15625, 0.25),
            (0.5, 0.5, 0.5, 0.5),
            (0.75, 0.84375, 0.84375, 0.75),
            (1.25, 0.796875, 0.84375, 0.75),
            (1.5, 0.375, 0.5, 0.5),
            (1.75, 0.015625, 0.15625, 0.25),
            (2.25, 0.609375, 0.46875, 0.75),
            (2.5, 1.625, 1.5, 1.5),
            (2.75, 2.578125, 2.53125, 2.25),
        ];
        for (t, s, c, l) in table {
            assert_eq!(smooth.evaluate(t), s, "smooth {t}");
            assert_eq!(cubic.evaluate(t), c, "cubic {t}");
            assert_eq!(linear.evaluate(t), l, "linear {t}");
        }
    }

    #[test]
    fn smooth_tangents_scale_with_the_segment_and_follow_neighbour_kinds() {
        let uneven = map_of(&[(0.0, 0.0, 3), (2.0, 1.0, 3), (3.0, 0.0, 3), (5.0, 3.0, 3)]);
        assert!((uneven.evaluate(4.0) - 1.6666666666666665).abs() < 1e-15);
        assert_eq!(uneven.evaluate(1.0), 0.5);
        let mixed = map_of(&[(0.0, 0.0, 0), (1.0, 1.0, 3), (2.0, 0.0, 3), (3.0, 3.0, 0)]);
        assert_eq!(mixed.evaluate(1.5), 0.5);
        assert_eq!(mixed.evaluate(1.25), 0.9375);
        let nearest_neighbour =
            map_of(&[(0.0, 0.0, 3), (1.0, 1.0, 3), (2.0, 0.0, 1), (3.0, 3.0, 3)]);
        assert_eq!(nearest_neighbour.evaluate(1.5), 0.5);
        let bump = |ord| map_of(&[(0.0, 0.0, ord), (1.0, 0.5, ord), (2.0, 0.0, ord)]);
        assert_eq!(bump(2).evaluate(0.5), 0.25);
        assert_eq!(bump(3).evaluate(0.5), 0.25);
    }

    #[test]
    fn nearest_midpoint_goes_right_and_nan_is_zero() {
        let nearest = map_of(&[(0.0, 7.0, 1), (1.0, 9.0, 1)]);
        assert_eq!(nearest.evaluate(0.5), 9.0);
        assert_eq!(nearest.evaluate(0.4999), 7.0);
        assert_eq!(nearest.evaluate(f64::NAN), 0.0);
        let mut colour = ControlPointMap::<Color>::new();
        colour
            .add_point(0.0, Color::new(1.0, 1.0, 1.0, 1.0), 0, &ctx())
            .unwrap();
        colour
            .add_point(1.0, Color::new(2.0, 2.0, 2.0, 2.0), 0, &ctx())
            .unwrap();
        assert_eq!(colour.evaluate(f64::NAN), Color::ZERO);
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
        m.clear(&ctx()).unwrap();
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
    fn odd_beams_length_is_code_2_after_the_code_3_checks() {
        let n = net(3, vec![0, 1, 2], vec![0.1, 0.2, 0.3]);
        let err = validate_beam_network(Some(&n)).unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::VolumeErrorCode::InternalValidationError
        );
        // The slot is left unchanged: a fresh property still has no beam network.
        let mut g = GeometryProperty::new();
        assert!(g.set_beam_network(Some(&n), &ctx()).is_err());
        assert_eq!(
            g.get_beam_network().unwrap_err().code(),
            crate::error::VolumeErrorCode::BadApiCallError
        );
        // A negative radius is caught by the earlier code-3 check.
        let neg = net(3, vec![0, 1, 2], vec![0.1, -0.2, 0.3]);
        assert_eq!(
            validate_beam_network(Some(&neg)).unwrap_err().code(),
            crate::error::VolumeErrorCode::BadApiCallError
        );
    }

    #[test]
    fn beam_network_distance_is_the_tapered_capsule() {
        let n = BeamNetwork::new(
            vec![Point3D::new(0.0, 0.0, 0.0), Point3D::new(10.0, 0.0, 0.0)],
            vec![0, 1],
            vec![0.5, 0.25],
        );
        assert!(validate_beam_network(Some(&n)).is_ok());
        assert_eq!(n.signed_distance(Point3D::new(5.0, 3.0, 0.0)), 2.625);
        assert_eq!(n.signed_distance(Point3D::new(-2.0, 0.0, 0.0)), 1.5);
        assert!(
            (n.signed_distance(Point3D::new(12.0, 1.0, 0.0)) - 1.9860679774997896).abs() < 1e-15
        );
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
    fn transform_reference_setter_is_gated_and_stores_a_copy() {
        let m = Matrix4::from_translation(cw_math::Vector3::new(1.0, 0.0, 0.0));
        let mut t = TransformReferenceProperty::new();
        assert!(t.set_value(Some(("occ-1", m)), &blocked()).is_err());
        assert_eq!(t.occurrence(), None);
        assert!(t.set_value(Some(("occ-1", m)), &ctx()).is_ok());
        assert_eq!(t.occurrence(), Some("occ-1"));
        assert_eq!(t.transform(), Some(&m));
        // A refresh replaces the copy.
        let moved = Matrix4::from_translation(cw_math::Vector3::new(5.0, 0.0, 0.0));
        t.refresh(moved);
        assert_eq!(t.transform(), Some(&moved));
        // Null stores as empty, no error; an empty reference ignores refreshes.
        assert!(t.set_value(None, &ctx()).is_ok());
        assert_eq!(t.occurrence(), None);
        t.refresh(m);
        assert_eq!(t.transform(), None);
    }

    #[test]
    fn refused_values_keep_the_old_value() {
        let mut props = NodeProperties::new();
        props.push(NodePropertyInstance {
            name: "op".to_owned(),
            description: String::new(),
            value: NodePropertyValue::Str("add".to_owned()),
        });
        for op in ["subtract", "multiply", "minimum", "maximum", "add"] {
            props
                .set_value("op", NodePropertyValue::Str(op.to_owned()), &ctx())
                .unwrap();
        }
        // An unknown operator name fails with code 1 and changes nothing.
        for bad in ["blend", "Add", "min", "+", "divide"] {
            let err = props
                .set_value("op", NodePropertyValue::Str(bad.to_owned()), &ctx())
                .unwrap_err();
            assert_eq!(err.code(), crate::error::VolumeErrorCode::UnexpectedError);
            assert_eq!(
                props.item_by_name("op").unwrap().value,
                NodePropertyValue::Str("add".to_owned())
            );
        }
        // A value of another kind is code 2.
        let err = props
            .set_value("op", NodePropertyValue::Scalar(1.0), &ctx())
            .unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::VolumeErrorCode::InternalValidationError
        );
        assert_eq!(
            props.item_by_name("op").unwrap().value,
            NodePropertyValue::Str("add".to_owned())
        );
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
}
