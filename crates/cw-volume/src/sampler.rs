//! `VolumetricSampler`: the sample-point set and the evaluation methods.
//!
//! The point set is either **unstructured** (rank 0) or **structured** — a regular 3-D grid
//! filling a box (rank 3) or a 2-D grid lying in a plane (rank 2). The structured layout
//! carries the per-axis dimensions, spacings (cm), unit axes and origin; all are empty (and
//! the origin null) when unstructured. Point ordering for structured layouts: the **last**
//! axis varies fastest — for a box the point at grid index (i, j, k) is at position
//! `(i·ny + j)·nz + k`, for a plane the point (i, j) is at `i·nSecondary + j`; result arrays
//! follow the point order.
//!
//! The evaluation methods ([`VolumetricSampler::evaluate`],
//! [`VolumetricSampler::evaluate_density`], [`VolumetricSampler::evaluate_color`],
//! [`VolumetricSampler::evaluate_level_set`]) produce one [`VolumetricSample`] per point.
//! The API's three sample subtypes (`VolumetricScalarSample`, `VolumetricVectorSample`,
//! `VolumetricColorSample`) map to the variants of [`SampleValue`].
//!
//! Error conventions: the API's coded failures map to the crate's error variants (the code
//! is [`VolumeError::code`]); the API's `bool` return is the `Ok` arm. A sampler keeps its
//! model object alive; once the document deletes the model, the four evaluation methods fail
//! with code 4 while the layout methods and getters keep working.

use std::sync::{Arc, RwLockReadGuard};

use crate::error::VolumeError;
use crate::evaluator;
use crate::graph::{GraphNode, PinRef};
use crate::model::{SharedModel, VolFieldModel};
use crate::types::{Color, FieldValue, GraphOutputNodeTypes, GraphTypes, Point3D, Vector3D};
use cw_math::BoundingBox3;

/// A plane for [`VolumetricSampler::set_plane_sampling`]: the API `Plane` object with its
/// possibly-missing origin and normal (the crate's `PlaneSdf` fields are non-nullable and
/// cannot express the nulls the API distinguishes).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SamplingPlane {
    /// The plane origin (`None` when the API plane has no origin).
    pub origin: Option<Point3D>,
    /// The plane normal (`None` when the API plane has no normal).
    pub normal: Option<Vector3D>,
}

impl SamplingPlane {
    /// A plane from an origin and a normal.
    #[must_use]
    pub fn new(origin: Point3D, normal: Vector3D) -> Self {
        Self {
            origin: Some(origin),
            normal: Some(normal),
        }
    }
}

/// The value carried by a [`VolumetricSample`]: one variant per supported pin type.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SampleValue {
    /// A scalar value (the `VolumetricScalarSample` subtype).
    Scalar(f64),
    /// A vector value (the `VolumetricVectorSample` subtype).
    Vector(Vector3D),
    /// A colour value (the `VolumetricColorSample` subtype).
    Color(Color),
}

/// One evaluation result: the evaluation location and the evaluated value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VolumetricSample {
    /// The evaluation location (`Point3D`).
    pub point: Point3D,
    /// The evaluated value.
    pub value: SampleValue,
}

/// The structured sampling layout: a regular grid (rank 3 box or rank 2 plane).
#[derive(Clone, Debug, PartialEq)]
struct StructuredLayout {
    rank: u8,
    dimensions: Vec<u64>,
    spacings: Vec<f64>,
    axes: Vec<Vector3D>,
    origin: Point3D,
}

/// The point container's maximum size: the largest count of 24-byte points whose storage
/// size fits in 64 bits. Growing past it is a length error (code 1).
const MAX_POINTS: u64 = u64::MAX / 24;

#[cfg(test)]
thread_local! {
    /// Test-only cap on the point storage, standing in for the memory a huge grid exhausts.
    static ALLOCATION_CAP: std::cell::Cell<usize> = const { std::cell::Cell::new(usize::MAX) };
}

/// Grows the point storage to exactly `capacity` points; failure is code 1.
fn grow_points(points: &mut Vec<Point3D>, capacity: u64) -> Result<(), VolumeError> {
    const FAILED: VolumeError = VolumeError::Unexpected("sample point allocation failed");
    let capacity = usize::try_from(capacity).map_err(|_| FAILED)?;
    #[cfg(test)]
    if capacity > ALLOCATION_CAP.with(std::cell::Cell::get) {
        return Err(FAILED);
    }
    points
        .try_reserve_exact(capacity.saturating_sub(points.len()))
        .map_err(|_| FAILED)
}

/// The grid count from an `extent / elementSize` quotient, converted to an unsigned 64-bit
/// integer the way the x64 conversion does: NaN, infinities and quotients outside
/// `(−2⁶³, 2⁶⁴)` give 2⁶³; quotients from 2⁶³ up are truncated; anything else is truncated as
/// a signed integer and reinterpreted, so −1 becomes 2⁶⁴ − 1 and −0.4 becomes 0.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn count_of(quotient: f64) -> u64 {
    const TWO_63: f64 = 9_223_372_036_854_775_808.0;
    const TWO_64: f64 = 18_446_744_073_709_551_616.0;
    if !quotient.is_finite() || quotient >= TWO_64 || quotient <= -TWO_63 {
        1 << 63
    } else if quotient >= TWO_63 {
        quotient as u64
    } else {
        (quotient as i64) as u64
    }
}

/// Fills `points` (already cleared, capacity kept) with the grid points. Storage for the
/// product of the counts (wrapping at 2⁶⁴) is reserved first, only when it exceeds the
/// current capacity: a product above [`MAX_POINTS`] is a length error and a product of
/// `MAX_POINTS − 1` or `MAX_POINTS` overflows the storage size, both code 1, and a reservation
/// that cannot be made is code 1; each leaves `points` empty. Then the points are generated
/// one at a time, the last axis fastest, the storage growing by half its capacity (at least to
/// the new length, at most to `MAX_POINTS`) whenever it is full; a growth that cannot be made,
/// or a push onto `MAX_POINTS` points, fails with code 1 and keeps the points filled so far. A
/// grid whose wrapped product is small but whose true count is huge (every count 2⁶³ for a NaN
/// element size) therefore fills until the storage cannot grow.
fn fill_grid(
    points: &mut Vec<Point3D>,
    counts: &[u64],
    point_at: impl Fn(&[u64]) -> Point3D,
) -> Result<(), VolumeError> {
    const FAILED: VolumeError = VolumeError::Unexpected("sample point allocation failed");
    let wrapped = counts.iter().fold(1u64, |a, &n| a.wrapping_mul(n));
    if wrapped >= MAX_POINTS - 1 {
        return Err(FAILED);
    }
    if wrapped > points.capacity() as u64 {
        grow_points(points, wrapped)?;
    }
    let mut index = vec![0u64; counts.len()];
    loop {
        if points.len() == points.capacity() {
            let len = points.len() as u64;
            if len == MAX_POINTS {
                return Err(FAILED);
            }
            let cap = points.capacity() as u64;
            let wanted = if cap > MAX_POINTS - cap / 2 {
                MAX_POINTS
            } else {
                (cap + cap / 2).max(len + 1)
            };
            grow_points(points, wanted)?;
        }
        points.push(point_at(&index));
        let mut axis = counts.len();
        loop {
            if axis == 0 {
                return Ok(());
            }
            axis -= 1;
            index[axis] += 1;
            if index[axis] < counts[axis] {
                break;
            }
            index[axis] = 0;
        }
    }
}

/// `VolumetricSampler`: the sampler of a [`VolFieldModel`] — its points, its (un)structured
/// layout and its evaluation methods.
#[derive(Debug)]
pub struct VolumetricSampler {
    model: SharedModel,
    points: Vec<Point3D>,
    layout: Option<StructuredLayout>,
}

impl VolumetricSampler {
    /// A fresh sampler over `model` with no points (rank 0). It keeps the model object alive,
    /// so the model is never absent: the missing-model case is a model the document deleted,
    /// and then the four evaluation methods return no samples with code 4 (`evaluate` checks
    /// its null-node and negative-index arguments, code 3, first) while the layout methods and
    /// getters keep working. Samplers come only from `createSampler` on a live model, so no
    /// sampler without a model exists.
    #[must_use]
    pub fn new(model: &SharedModel) -> Self {
        Self {
            model: Arc::clone(model),
            points: Vec::new(),
            layout: None,
        }
    }

    /// Read access to the sampler's model: code 4 once the document deleted it.
    fn live_model(&self) -> Result<RwLockReadGuard<'_, VolFieldModel>, VolumeError> {
        let model = self
            .model
            .read()
            .map_err(|_| VolumeError::Unexpected("the model lock is poisoned"))?;
        if model.is_valid() {
            Ok(model)
        } else {
            Err(VolumeError::ObjectDeleted)
        }
    }

    /// `setSamplePoints`: replaces all points; the layout becomes unstructured (rank 0). The
    /// existing points and the whole structured layout are cleared **first**; then a null
    /// array is an error (code 3), and the points are appended in order. A null entry
    /// part-way through is an error (code 3) that leaves the points before it in place. An
    /// empty list succeeds and leaves zero points.
    pub fn set_sample_points(
        &mut self,
        points: Option<&[Option<Point3D>]>,
    ) -> Result<(), VolumeError> {
        // The existing points and the whole structured layout are cleared first.
        self.points.clear();
        self.layout = None;
        let Some(points) = points else {
            return Err(VolumeError::InvalidParameter("points"));
        };
        for &point in points {
            match point {
                Some(p) => self.points.push(p),
                None => return Err(VolumeError::NullPointEntry("sample points")),
            }
        }
        Ok(())
    }

    /// `addSamplePoints`: appends points after the existing ones and makes the layout
    /// unstructured (rank 0), even if it was structured before. A null array is rejected
    /// **before** anything changes; otherwise the structured layout is dropped first, even
    /// when the list is empty, and then the points are appended; a null entry part-way
    /// through is an error (code 3) that keeps the layout dropped and the points appended
    /// before it.
    pub fn add_sample_points(
        &mut self,
        points: Option<&[Option<Point3D>]>,
    ) -> Result<(), VolumeError> {
        let Some(points) = points else {
            return Err(VolumeError::InvalidParameter("points"));
        };
        // The structured layout is dropped first, even when the list is empty.
        self.layout = None;
        for &point in points {
            match point {
                Some(p) => self.points.push(p),
                None => return Err(VolumeError::NullPointEntry("sample points")),
            }
        }
        Ok(())
    }

    /// `clearSamplePoints`: removes every point; the rank becomes 0. Always true.
    #[must_use]
    pub fn clear_sample_points(&mut self) -> bool {
        self.points.clear();
        self.layout = None;
        true
    }

    /// `setBoundingBoxSampling`: replaces the points with a regular 3-D grid that fills
    /// `bbox` at the requested `element_size` spacing (cm). Rank 3; `sampleDimensions` =
    /// [nx, ny, nz], `sampleOrigin` = the box's minimum corner, `sampleAxes` = [X, Y, Z],
    /// `sampleSpacings` = the per-axis spacing `extent / (n − 1)`; points are
    /// `min + (i·sx, j·sy, k·sz)`.
    ///
    /// A null box or `elementSize ≤ 0` is code 3 (a NaN element size passes that test). Per
    /// axis the count is `extent / elementSize` converted as `count_of` describes (no +1);
    /// any count below 2 is code 3 with the sampler unchanged. The points are then cleared
    /// and the grid built; a grid that cannot be allocated is code 1, leaving no points and
    /// the previous layout. Only a built grid writes the new layout.
    pub fn set_bounding_box_sampling(
        &mut self,
        element_size: f64,
        bbox: Option<&BoundingBox3>,
    ) -> Result<(), VolumeError> {
        let Some(bbox) = bbox else {
            return Err(VolumeError::InvalidParameter("boundingBox"));
        };
        if element_size <= 0.0 {
            return Err(VolumeError::InvalidParameter("elementSize"));
        }
        let min = bbox.min;
        let max = bbox.max;
        let extent = [max.x - min.x, max.y - min.y, max.z - min.z];
        let counts = extent.map(|e| count_of(e / element_size));
        if counts.iter().any(|&n| n < 2) {
            return Err(VolumeError::InvalidParameter("boundingBox"));
        }
        #[allow(clippy::cast_precision_loss)]
        let spacing: [f64; 3] = std::array::from_fn(|a| extent[a] / (counts[a] as f64 - 1.0));
        self.points.clear();
        #[allow(clippy::cast_precision_loss)]
        fill_grid(&mut self.points, &counts, |ix| {
            Point3D::new(
                min.x + ix[0] as f64 * spacing[0],
                min.y + ix[1] as f64 * spacing[1],
                min.z + ix[2] as f64 * spacing[2],
            )
        })?;
        self.layout = Some(StructuredLayout {
            rank: 3,
            dimensions: counts.to_vec(),
            spacings: spacing.to_vec(),
            axes: vec![Vector3D::X, Vector3D::Y, Vector3D::Z],
            origin: min,
        });
        Ok(())
    }

    /// `setPlaneSampling`: replaces the points with a 2-D grid lying in `plane` — a rectangle
    /// of `primary_axis_size` cm in the `primary_axis` direction by `secondary_axis_size` cm
    /// in the secondary direction, the corner at the plane origin. Rank 2;
    /// `sampleDimensions` = [nPrimary, nSecondary]; `sampleOrigin` = the plane origin;
    /// `sampleAxes` = [primary, secondary] (unit directions); `sampleSpacings` =
    /// [primary spacing, secondary spacing].
    ///
    /// The checks, in order: a null plane or axis is code 3; the axis is normalised (an
    /// axis no longer than the global tolerance stays as it is); any of the three sizes
    /// `≤ 0` is code 3 (NaN passes); a missing plane normal is code 2; an axis or normal of
    /// zero length within the global tolerance, or an axis not perpendicular to the normal,
    /// is code 3 (the axis is rejected, not projected); a missing plane origin is code 2; the
    /// secondary direction is the plane normal crossed with the unit primary axis,
    /// normalised, and a failed construction is code 2. The counts and the grid then follow
    /// [`Self::set_bounding_box_sampling`]'s rules. The sampler is unchanged by every failure
    /// but the code-1 allocation failure.
    pub fn set_plane_sampling(
        &mut self,
        element_size: f64,
        plane: Option<&SamplingPlane>,
        primary_axis: Option<Vector3D>,
        primary_axis_size: f64,
        secondary_axis_size: f64,
    ) -> Result<(), VolumeError> {
        let Some(plane) = plane else {
            return Err(VolumeError::InvalidParameter("plane"));
        };
        let Some(primary_axis) = primary_axis else {
            return Err(VolumeError::InvalidParameter("primaryAxis"));
        };
        let primary = primary_axis.normalized();
        if primary_axis_size <= 0.0 {
            return Err(VolumeError::InvalidParameter("primaryAxisSize"));
        }
        if secondary_axis_size <= 0.0 {
            return Err(VolumeError::InvalidParameter("secondaryAxisSize"));
        }
        if element_size <= 0.0 {
            return Err(VolumeError::InvalidParameter("elementSize"));
        }
        let Some(normal) = plane.normal else {
            return Err(VolumeError::Internal("plane normal missing"));
        };
        if !matches!(normal.is_perpendicular_to(primary), Ok(true)) {
            return Err(VolumeError::InvalidParameter("primaryAxis"));
        }
        let Some(origin) = plane.origin else {
            return Err(VolumeError::Internal("plane origin missing"));
        };
        let secondary = normal
            .cross(primary)
            .try_normalized()
            .ok_or(VolumeError::Internal("secondary axis construction failed"))?;
        let sizes = [primary_axis_size, secondary_axis_size];
        let counts = sizes.map(|e| count_of(e / element_size));
        if counts.iter().any(|&n| n < 2) {
            return Err(VolumeError::InvalidParameter("elementSize"));
        }
        #[allow(clippy::cast_precision_loss)]
        let spacing: [f64; 2] = std::array::from_fn(|a| sizes[a] / (counts[a] as f64 - 1.0));
        self.points.clear();
        #[allow(clippy::cast_precision_loss)]
        fill_grid(&mut self.points, &counts, |ix| {
            let u = ix[0] as f64 * spacing[0];
            let v = ix[1] as f64 * spacing[1];
            Point3D::new(
                origin.x + u * primary.x + v * secondary.x,
                origin.y + u * primary.y + v * secondary.y,
                origin.z + u * primary.z + v * secondary.z,
            )
        })?;
        self.layout = Some(StructuredLayout {
            rank: 2,
            dimensions: counts.to_vec(),
            spacings: spacing.to_vec(),
            axes: vec![primary, secondary],
            origin,
        });
        Ok(())
    }

    /// `structuredSamplingRank`: 0, 2 or 3.
    #[must_use]
    pub fn structured_sampling_rank(&self) -> u8 {
        self.layout.as_ref().map_or(0, |l| l.rank)
    }

    /// `sampleDimensions`: the per-axis point counts; empty when unstructured.
    #[must_use]
    pub fn sample_dimensions(&self) -> &[u64] {
        self.layout.as_ref().map_or(&[], |l| &l.dimensions)
    }

    /// `sampleSpacings`: the per-axis spacing in cm; empty when unstructured.
    #[must_use]
    pub fn sample_spacings(&self) -> &[f64] {
        self.layout.as_ref().map_or(&[], |l| &l.spacings)
    }

    /// `sampleAxes`: the grid axes (unit directions); empty when unstructured.
    #[must_use]
    pub fn sample_axes(&self) -> &[Vector3D] {
        self.layout.as_ref().map_or(&[], |l| &l.axes)
    }

    /// `sampleOrigin`: the grid origin; null when unstructured.
    #[must_use]
    pub fn sample_origin(&self) -> Option<Point3D> {
        self.layout.as_ref().map(|l| l.origin)
    }

    /// `samplePointCount`: the total number of points.
    #[must_use]
    pub fn sample_point_count(&self) -> usize {
        self.points.len()
    }

    /// `evaluate`: one sample per point, evaluating the node's output pin (or input pin,
    /// when `is_output` is false) at `index`. Check order: a negative `index` (code 3); the
    /// sampler's model deleted (code 4); the node no longer in its graph (code 2); a node of
    /// another model (code 3); `index` not below the pin count (code 3); an evaluator that
    /// cannot be built (code 3) — an unconnected input pin of any kind (the defaults and the
    /// sample position apply only when a node's output is evaluated) or a failed input walk
    /// below the evaluated node (outcomes 1, 20, 22, 24, see
    /// [`crate::graph::Graph::node_has_good_inputs`]). A custom SDF handler that panics during
    /// evaluation is code 1. No check on the number of sample points exists, so a sampler
    /// with zero points returns an empty array.
    pub fn evaluate(
        &self,
        node: &GraphNode,
        is_output: bool,
        index: i64,
    ) -> Result<Vec<VolumetricSample>, VolumeError> {
        if index < 0 {
            return Err(VolumeError::PinIndexOutOfRange);
        }
        let model = self.live_model()?;
        if !node.is_alive() {
            return Err(VolumeError::StaleNode);
        }
        if node.model_id() != model.id() {
            return Err(VolumeError::NodeNotPresent);
        }
        let graph = model.get_graph(node.graph_type())?;
        let node = graph
            .node_by_id(node.id())
            .ok_or(VolumeError::NodeNotPresent)?;
        let pins = if is_output {
            node.output_pins()
        } else {
            node.input_pins()
        };
        let index = usize::try_from(index).map_err(|_| VolumeError::PinIndexOutOfRange)?;
        if index >= pins.len() {
            return Err(VolumeError::PinIndexOutOfRange);
        }
        let pin_type = pins[index].value_type();
        let pin = pins[index].pin_ref(node.graph_type());
        let env = model.reference_env();
        let walk_from = if is_output {
            node.id()
        } else {
            graph
                .pin_connectors(pin)
                .first()
                .map(|c| c.source.node)
                .ok_or(VolumeError::EvaluatorCannotBeBuilt)?
        };
        graph
            .node_has_good_inputs(walk_from, &env)
            .map_err(build_failure)?;
        let mut samples = Vec::with_capacity(self.points.len());
        for &point in &self.points {
            let value = evaluator::evaluate_pin(graph, pin, point.as_vector(), &env)?;
            if value.value_type() != pin_type {
                return Err(VolumeError::EvaluatorCannotBeBuilt);
            }
            samples.push(VolumetricSample {
                point,
                value: sample_value(value),
            });
        }
        Ok(samples)
    }

    /// Resolves a channel: the input pin of the channel's output node, after the input walk
    /// from the node feeding it. A missing channel node, an unconnected channel input or a
    /// failed walk cannot be resolved: code 3.
    fn channel_pin(
        model: &VolFieldModel,
        graph_type: GraphTypes,
        output: GraphOutputNodeTypes,
    ) -> Result<PinRef, VolumeError> {
        let graph = model.get_graph(graph_type)?;
        let pin = graph
            .output_node(output)
            .and_then(|node| node.input_pins().first())
            .map(|input| input.pin_ref(graph_type))
            .ok_or(VolumeError::NodeNotPresent)?;
        let source = graph
            .pin_connectors(pin)
            .first()
            .map(|c| c.source.node)
            .ok_or(VolumeError::MissingRequiredInput)?;
        graph
            .node_has_good_inputs(source, &model.reference_env())
            .map_err(build_failure)?;
        Ok(pin)
    }

    /// The value of a resolved channel pin at `position`.
    fn channel_at(
        model: &VolFieldModel,
        graph_type: GraphTypes,
        pin: PinRef,
        position: Vector3D,
    ) -> Result<FieldValue, VolumeError> {
        let graph = model.get_graph(graph_type)?;
        evaluator::evaluate_pin(graph, pin, position, &model.reference_env())
    }

    /// A scalar channel value at `position`.
    fn scalar_at(
        model: &VolFieldModel,
        graph_type: GraphTypes,
        pin: PinRef,
        position: Vector3D,
    ) -> Result<f64, VolumeError> {
        Self::channel_at(model, graph_type, pin, position)?
            .as_scalar()
            .ok_or(VolumeError::EvaluatorCannotBeBuilt)
    }

    /// Evaluates one primary-graph channel over the sample points.
    fn evaluate_channel(
        &self,
        output: GraphOutputNodeTypes,
    ) -> Result<Vec<VolumetricSample>, VolumeError> {
        let guard = self.live_model()?;
        let model = &*guard;
        let pin = Self::channel_pin(model, GraphTypes::Primary, output)?;
        let mut samples = Vec::with_capacity(self.points.len());
        for &point in &self.points {
            let value = Self::channel_at(model, GraphTypes::Primary, pin, point.as_vector())?;
            if value.value_type() != output.value_type() {
                return Err(VolumeError::EvaluatorCannotBeBuilt);
            }
            samples.push(VolumetricSample {
                point,
                value: sample_value(value),
            });
        }
        Ok(samples)
    }

    /// `evaluateDensity`: one scalar sample per point holding the **raw, unscaled** lattice
    /// density channel, whatever the model type. A channel that cannot be resolved is code 3.
    pub fn evaluate_density(&self) -> Result<Vec<VolumetricSample>, VolumeError> {
        self.evaluate_channel(GraphOutputNodeTypes::LatticeDensity)
    }

    /// `evaluateColor`: one colour sample per point from the colour channel, whatever the
    /// model type. Each channel value is multiplied by 255 and truncated to a 32-bit integer
    /// (toward zero; NaN and values outside the 32-bit range give −2147483648), so a channel
    /// of 1 reads 255. A channel that cannot be resolved is code 3.
    pub fn evaluate_color(&self) -> Result<Vec<VolumetricSample>, VolumeError> {
        let mut samples = self.evaluate_channel(GraphOutputNodeTypes::Color)?;
        for sample in &mut samples {
            if let SampleValue::Color(c) = sample.value {
                sample.value = SampleValue::Color(Color::new(
                    color_byte(c.r),
                    color_byte(c.g),
                    color_byte(c.b),
                    color_byte(c.a),
                ));
            }
        }
        Ok(samples)
    }

    /// `evaluateLevelSet`: one scalar sample per point holding the signed level-set value.
    ///
    /// The model's stored level-set terms (see [`VolFieldModel::level_set_terms`]) enable the
    /// lattice and texture terms: they follow the model type after each successful edit and
    /// keep their last value while the type is 0, so a type-0 model normally still needs the
    /// channels of its last type. At a sample point `p`, starting from `v = boundary_sdf(p)`:
    ///
    /// - texture term: `q = fract(voltex_cellmapping(p))` per component (`x − floor(x)`), the
    ///   cell shape `s = voltex_cellshape` evaluated in the cell graph at `q`, and
    ///   `v = v + voltex_density(p)·s`;
    /// - lattice term: `q = fract(lattice_cellmapping(p))`, `s = lattice_cellshape(q)`,
    ///   `d = lattice_density(p)`, `L = (1 − C(s)) − C(d)` with `C` clamping to `[0, 1]` and
    ///   sending NaN to 1, then `v = L` unless `L ≤ v` (a tie keeps `v`, a NaN `L` gives NaN
    ///   and a NaN `v` gives `L`).
    ///
    /// The result is `v` with no further clamp. The channels are resolved before any point is
    /// evaluated, in order: boundary_sdf; with the lattice term the lattice cell shape, cell
    /// mapping and density; with the texture term the texture cell shape, cell mapping and
    /// density. The first channel that cannot be resolved (a missing channel node, an
    /// unconnected channel input or a failed input walk) fails the call with code 3.
    pub fn evaluate_level_set(&self) -> Result<Vec<VolumetricSample>, VolumeError> {
        use GraphOutputNodeTypes as O;
        use GraphTypes::{Cell, Primary};
        let guard = self.live_model()?;
        let model = &*guard;
        let (lattice, texture) = model.level_set_terms();
        let boundary = Self::channel_pin(model, Primary, O::BoundarySdf)?;
        let term = |enabled: bool, density, mapping, shape| -> Result<_, VolumeError> {
            if !enabled {
                return Ok(None);
            }
            let shape = Self::channel_pin(model, Cell, shape)?;
            let mapping = Self::channel_pin(model, Primary, mapping)?;
            let density = Self::channel_pin(model, Primary, density)?;
            Ok(Some((density, mapping, shape)))
        };
        let lattice_pins = term(
            lattice,
            O::LatticeDensity,
            O::LatticeCoordinates,
            O::CellLatticeShape,
        )?;
        let texture_pins = term(
            texture,
            O::TextureDensity,
            O::TextureCoordinates,
            O::CellTextureShape,
        )?;
        // The cell shape at the fractional part of the cell mapping.
        let cell_shape =
            |mapping: PinRef, shape: PinRef, p: Vector3D| -> Result<f64, VolumeError> {
                let m = Self::channel_at(model, Primary, mapping, p)?
                    .as_vector()
                    .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
                let q = Vector3D::new(m.x - m.x.floor(), m.y - m.y.floor(), m.z - m.z.floor());
                Self::scalar_at(model, Cell, shape, q)
            };
        // Below 0 gives 0, above 1 gives 1, and NaN gives 1.
        let clamp = |x: f64| {
            if x < 0.0 {
                0.0
            } else if x <= 1.0 {
                x
            } else {
                1.0
            }
        };
        let mut samples = Vec::with_capacity(self.points.len());
        for &point in &self.points {
            let p = point.as_vector();
            let mut v = Self::scalar_at(model, Primary, boundary, p)?;
            if let Some((density, mapping, shape)) = texture_pins {
                let s = cell_shape(mapping, shape, p)?;
                let d = Self::scalar_at(model, Primary, density, p)?;
                v += d * s;
            }
            if let Some((density, mapping, shape)) = lattice_pins {
                let s = cell_shape(mapping, shape, p)?;
                let d = Self::scalar_at(model, Primary, density, p)?;
                let l = (1.0 - clamp(s)) - clamp(d);
                if l > v || l.is_nan() || v.is_nan() {
                    v = l;
                }
            }
            samples.push(VolumetricSample {
                point,
                value: SampleValue::Scalar(v),
            });
        }
        Ok(samples)
    }
}

/// A failed input walk as the API reports it: every outcome is the code-3 evaluator-creation
/// failure (a node missing from the walk included).
fn build_failure(err: VolumeError) -> VolumeError {
    if err.code() == crate::error::VolumeErrorCode::BadApiCallError {
        err
    } else {
        VolumeError::EvaluatorCannotBeBuilt
    }
}

/// One `evaluateColor` channel: the value times 255 truncated to a 32-bit integer the way
/// the x64 conversion does it (toward zero; NaN and out-of-range values give −2147483648).
fn color_byte(v: f64) -> f64 {
    let scaled = v * 255.0;
    if scaled.is_nan() || scaled >= 2_147_483_648.0 || scaled <= -2_147_483_649.0 {
        f64::from(i32::MIN)
    } else {
        scaled.trunc()
    }
}

/// The [`SampleValue`] variant of an evaluated field value.
fn sample_value(value: FieldValue) -> SampleValue {
    match value {
        FieldValue::Scalar(v) => SampleValue::Scalar(v),
        FieldValue::Vector(v) => SampleValue::Vector(v),
        FieldValue::Color(c) => SampleValue::Color(c),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::VolumeErrorCode;
    use crate::graph::{Graph, NodeId};
    use crate::properties::NodePropertyValue;
    use crate::timeline::EditContext;
    use crate::types::VolFieldModelType;

    /// An editable context (the default model marker is editable).
    fn ctx() -> EditContext {
        EditContext::editable()
    }

    /// Shares `model` and returns it with a sampler over it seeded with `points`
    /// (unstructured, rank 0).
    fn seeded(model: VolFieldModel, points: &[Point3D]) -> (SharedModel, VolumetricSampler) {
        let model = model.shared();
        let s = seeded_shared(&model, points);
        (model, s)
    }

    /// A sampler over a shared model seeded with `points` (unstructured, rank 0).
    fn seeded_shared(model: &SharedModel, points: &[Point3D]) -> VolumetricSampler {
        let mut s = VolumetricSampler::new(model);
        let pts: Vec<Option<Point3D>> = points.iter().copied().map(Some).collect();
        s.set_sample_points(Some(&pts)).unwrap();
        s
    }

    /// Adds a node to one of the model's graphs; returns its id.
    fn add(model: &mut VolFieldModel, graph: GraphTypes, name: &str, ty: &str) -> NodeId {
        model
            .get_graph_mut(graph)
            .unwrap()
            .add_node(Some(name), Some(ty), &ctx())
            .unwrap()
            .id()
    }

    /// Sets a property through the gated setter.
    fn set(
        model: &mut VolFieldModel,
        graph: GraphTypes,
        id: NodeId,
        name: &str,
        v: NodePropertyValue,
    ) {
        model
            .get_graph_mut(graph)
            .unwrap()
            .node_by_id_mut(id)
            .unwrap()
            .properties_mut()
            .set_value(name, v, &ctx())
            .unwrap();
    }

    /// Sets a scalar property on a node.
    fn set_scalar(model: &mut VolFieldModel, graph: GraphTypes, id: NodeId, name: &str, v: f64) {
        set(model, graph, id, name, NodePropertyValue::Scalar(v));
    }

    /// Connects a node's output pin 0 to the given channel output node's required input.
    fn to_channel(
        model: &mut VolFieldModel,
        graph: GraphTypes,
        output: GraphOutputNodeTypes,
        source: NodeId,
    ) {
        let g = model.get_graph_mut(graph).unwrap();
        let target = g.output_node(output).unwrap().input_pins()[0].pin_ref(graph);
        let source = g.node_by_id(source).unwrap().output_pins()[0].pin_ref(graph);
        g.connect(source, target, &ctx()).unwrap();
    }

    // ------------------------------------------------------------ set/add/clear -----------

    #[test]
    fn set_sample_points_null_array_clears_then_fails() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let (_model, mut s) = seeded(model, &[Point3D::ORIGIN]);
        // The old points are cleared first, then the null array is refused.
        let err = s.set_sample_points(None).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(s.sample_point_count(), 0);
        assert_eq!(s.structured_sampling_rank(), 0);
    }

    #[test]
    fn set_sample_points_null_entry_keeps_earlier_points() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let mut s = VolumetricSampler::new(&model);
        let pts = [
            Some(Point3D::new(1.0, 0.0, 0.0)),
            None,
            Some(Point3D::new(2.0, 0.0, 0.0)),
        ];
        let err = s.set_sample_points(Some(&pts)).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(s.sample_point_count(), 1);
        assert_eq!(s.points[0], Point3D::new(1.0, 0.0, 0.0));
    }

    #[test]
    fn set_sample_points_empty_list_succeeds_with_zero_points() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let (_model, mut s) = seeded(model, &[Point3D::ORIGIN]);
        s.set_sample_points(Some(&[])).unwrap();
        assert_eq!(s.sample_point_count(), 0);
        assert_eq!(s.structured_sampling_rank(), 0);
    }

    #[test]
    fn add_sample_points_null_array_changes_nothing() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let (_model, mut s) = seeded(model, &[Point3D::ORIGIN]);
        // The null array is rejected before anything changes.
        let err = s.add_sample_points(None).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(s.sample_point_count(), 1);
    }

    #[test]
    fn add_sample_points_drops_structured_layout_even_when_empty() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let mut s = VolumetricSampler::new(&model);
        let bbox = BoundingBox3 {
            min: Point3D::ORIGIN,
            max: Point3D::new(4.0, 4.0, 4.0),
        };
        s.set_bounding_box_sampling(2.0, Some(&bbox)).unwrap();
        assert_eq!(s.structured_sampling_rank(), 3);
        // An empty list still drops the structured layout.
        s.add_sample_points(Some(&[])).unwrap();
        assert_eq!(s.structured_sampling_rank(), 0);
        assert_eq!(s.sample_point_count(), 8);
    }

    #[test]
    fn add_sample_points_null_entry_keeps_layout_dropped_and_earlier_points() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let mut s = VolumetricSampler::new(&model);
        let bbox = BoundingBox3 {
            min: Point3D::ORIGIN,
            max: Point3D::new(4.0, 4.0, 4.0),
        };
        s.set_bounding_box_sampling(2.0, Some(&bbox)).unwrap();
        let extra = [
            Some(Point3D::new(9.0, 9.0, 9.0)),
            None,
            Some(Point3D::new(8.0, 8.0, 8.0)),
        ];
        let err = s.add_sample_points(Some(&extra)).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        // The layout stays dropped; the point before the null entry stays.
        assert_eq!(s.structured_sampling_rank(), 0);
        assert_eq!(s.sample_point_count(), 9);
        assert_eq!(s.points[8], Point3D::new(9.0, 9.0, 9.0));
    }

    #[test]
    fn clear_sample_points_is_always_true() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let (_model, mut s) = seeded(model, &[Point3D::ORIGIN]);
        assert!(s.clear_sample_points());
        assert_eq!(s.sample_point_count(), 0);
        assert_eq!(s.structured_sampling_rank(), 0);
    }

    // ------------------------------------------------------------ bounding box -----------

    #[test]
    fn box_sampling_fills_the_box_with_a_regular_grid() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let mut s = VolumetricSampler::new(&model);
        let bbox = BoundingBox3 {
            min: Point3D::new(1.0, 2.0, 3.0),
            max: Point3D::new(5.0, 6.0, 7.0),
        };
        // Extent 4 per axis at element size 2: two points per axis, spacing 4.
        s.set_bounding_box_sampling(2.0, Some(&bbox)).unwrap();
        assert_eq!(s.structured_sampling_rank(), 3);
        assert_eq!(s.sample_dimensions(), &[2, 2, 2]);
        assert_eq!(s.sample_spacings(), &[4.0, 4.0, 4.0]);
        assert_eq!(s.sample_axes(), &[Vector3D::X, Vector3D::Y, Vector3D::Z]);
        assert_eq!(s.sample_origin(), Some(bbox.min));
        assert_eq!(s.sample_point_count(), 8);
        // The last axis varies fastest: point (0, 0, 1) is one z-spacing out.
        assert_eq!(s.points[1], Point3D::new(1.0, 2.0, 7.0));
    }

    #[test]
    fn box_sampling_below_two_per_axis_fails_and_leaves_the_sampler_unchanged() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let (_model, mut s) = seeded(model, &[Point3D::ORIGIN]);
        let bbox = BoundingBox3 {
            min: Point3D::ORIGIN,
            max: Point3D::new(4.0, 4.0, 4.0),
        };
        // Element size 10 over an extent of 4 gives 0 points per axis: code 3, unchanged.
        let err = s.set_bounding_box_sampling(10.0, Some(&bbox)).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(s.sample_point_count(), 1);
        assert_eq!(s.points[0], Point3D::ORIGIN);
    }

    #[test]
    fn box_sampling_rejects_null_box_and_bad_element_size() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let mut s = VolumetricSampler::new(&model);
        let bbox = BoundingBox3 {
            min: Point3D::ORIGIN,
            max: Point3D::new(4.0, 4.0, 4.0),
        };
        assert_eq!(
            s.set_bounding_box_sampling(2.0, None).unwrap_err().code(),
            VolumeErrorCode::BadApiCallError
        );
        assert_eq!(
            s.set_bounding_box_sampling(0.0, Some(&bbox))
                .unwrap_err()
                .code(),
            VolumeErrorCode::BadApiCallError
        );
        assert_eq!(
            s.set_bounding_box_sampling(-1.0, Some(&bbox))
                .unwrap_err()
                .code(),
            VolumeErrorCode::BadApiCallError
        );
    }

    fn unit_box() -> BoundingBox3 {
        BoundingBox3 {
            min: Point3D::ORIGIN,
            max: Point3D::new(1.0, 1.0, 1.0),
        }
    }

    #[test]
    fn grid_counts_truncate_the_quotient() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let mut s = VolumetricSampler::new(&model);
        s.set_bounding_box_sampling(0.5, Some(&unit_box())).unwrap();
        assert_eq!(s.sample_dimensions(), &[2, 2, 2]);
        assert_eq!(s.sample_spacings(), &[1.0, 1.0, 1.0]);
        assert_eq!(s.sample_point_count(), 8);
        s.set_bounding_box_sampling(0.3, Some(&unit_box())).unwrap();
        assert_eq!(s.sample_dimensions(), &[3, 3, 3]);
        assert_eq!(s.sample_spacings(), &[0.5, 0.5, 0.5]);
        // One point per axis: code 3, unchanged.
        let err = s
            .set_bounding_box_sampling(1.0, Some(&unit_box()))
            .unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(s.sample_point_count(), 27);
        // The count conversion.
        assert_eq!(count_of(f64::NAN), 1 << 63);
        assert_eq!(count_of(f64::INFINITY), 1 << 63);
        assert_eq!(count_of(1e300), 1 << 63);
        assert_eq!(count_of(-1e300), 1 << 63);
        assert_eq!(count_of(-1.0), u64::MAX);
        assert_eq!(count_of(-2.7), u64::MAX - 1);
        assert_eq!(count_of(-0.4), 0);
        assert_eq!(count_of(1e19), 10_000_000_000_000_000_000);
        assert_eq!(count_of(2.9), 2);
    }

    #[test]
    fn unallocatable_grids_fail_with_code_1_keeping_the_layout() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let mut s = VolumetricSampler::new(&model);
        // Memory runs out after 1000 points.
        ALLOCATION_CAP.with(|c| c.set(1000));
        // A NaN element size passes the `≤ 0` test; every count is 2⁶³, the wrapped product
        // is 0, and the points fill one at a time until the storage cannot grow; the points
        // filled so far stay.
        let err = s
            .set_bounding_box_sampling(f64::NAN, Some(&unit_box()))
            .unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::UnexpectedError);
        let filled = s.sample_point_count();
        assert!(filled > 0 && filled <= 1000, "{filled}");
        let step = 2f64.powi(-63);
        for (k, p) in s.points.iter().enumerate() {
            assert_eq!((p.x, p.y), (0.0, 0.0));
            assert_eq!(p.z, k as f64 * step);
        }
        assert_eq!(s.structured_sampling_rank(), 0);
        // After a successful call the layout survives the failure.
        s.set_bounding_box_sampling(0.5, Some(&unit_box())).unwrap();
        let err = s
            .set_bounding_box_sampling(f64::NAN, Some(&unit_box()))
            .unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::UnexpectedError);
        assert!(s.sample_point_count() > 0);
        assert_eq!(s.structured_sampling_rank(), 3);
        assert_eq!(s.sample_dimensions(), &[2, 2, 2]);
        // A wrapped product above the container maximum fails before any point.
        assert_eq!(MAX_POINTS, 768_614_336_404_564_650);
        for element_size in [1e-300, 1e-7] {
            let err = s
                .set_bounding_box_sampling(element_size, Some(&unit_box()))
                .unwrap_err();
            assert_eq!(
                err.code(),
                VolumeErrorCode::UnexpectedError,
                "{element_size}"
            );
        }
        // An inverted box: x count 2⁶⁴ − 2 cannot be allocated; x count 0 is code 3.
        let inverted = BoundingBox3 {
            min: Point3D::new(1.0, 0.0, 0.0),
            max: Point3D::new(0.0, 1.0, 1.0),
        };
        let err = s
            .set_bounding_box_sampling(0.5, Some(&inverted))
            .unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::UnexpectedError);
        let short = BoundingBox3 {
            min: Point3D::new(0.2, 0.0, 0.0),
            max: Point3D::new(0.0, 1.0, 1.0),
        };
        let err = s.set_bounding_box_sampling(0.5, Some(&short)).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        // Plane sampling follows the same rules.
        let plane = SamplingPlane::new(Point3D::ORIGIN, Vector3D::Z);
        let err = s
            .set_plane_sampling(1.0, Some(&plane), Some(Vector3D::X), f64::NAN, 2.0)
            .unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::UnexpectedError);
    }

    // ------------------------------------------------------------ plane ------------------

    #[test]
    fn plane_sampling_fills_the_rectangle() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let mut s = VolumetricSampler::new(&model);
        let plane = SamplingPlane::new(Point3D::ORIGIN, Vector3D::Z);
        // Primary X, size 3 by secondary size 2 at element size 1: 3 × 2 points.
        s.set_plane_sampling(1.0, Some(&plane), Some(Vector3D::X), 3.0, 2.0)
            .unwrap();
        assert_eq!(s.structured_sampling_rank(), 2);
        assert_eq!(s.sample_dimensions(), &[3, 2]);
        // Spacings are size/(count − 1): 3/2 and 2/1.
        assert_eq!(s.sample_spacings(), &[1.5, 2.0]);
        // The secondary direction is the normal crossed with the unit primary: Z × X = Y.
        assert_eq!(s.sample_axes(), &[Vector3D::X, Vector3D::Y]);
        assert_eq!(s.sample_origin(), Some(Point3D::ORIGIN));
        assert_eq!(s.sample_point_count(), 6);
        // The last axis varies fastest: point (i=1, j=0) is one primary spacing out.
        assert_eq!(s.points[2], Point3D::new(1.5, 0.0, 0.0));
    }

    #[test]
    fn plane_sampling_check_order() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let mut s = VolumetricSampler::new(&model);
        let plane = SamplingPlane::new(Point3D::ORIGIN, Vector3D::Z);
        // Null plane, then null axis, then the sizes — all code 3.
        assert_eq!(
            s.set_plane_sampling(1.0, None, Some(Vector3D::X), 4.0, 2.0)
                .unwrap_err()
                .code(),
            VolumeErrorCode::BadApiCallError
        );
        assert_eq!(
            s.set_plane_sampling(1.0, Some(&plane), None, 4.0, 2.0)
                .unwrap_err()
                .code(),
            VolumeErrorCode::BadApiCallError
        );
        assert_eq!(
            s.set_plane_sampling(0.0, Some(&plane), Some(Vector3D::X), 4.0, 2.0)
                .unwrap_err()
                .code(),
            VolumeErrorCode::BadApiCallError
        );
        assert_eq!(
            s.set_plane_sampling(1.0, Some(&plane), Some(Vector3D::X), 0.0, 2.0)
                .unwrap_err()
                .code(),
            VolumeErrorCode::BadApiCallError
        );
        assert_eq!(
            s.set_plane_sampling(1.0, Some(&plane), Some(Vector3D::X), 4.0, -1.0)
                .unwrap_err()
                .code(),
            VolumeErrorCode::BadApiCallError
        );
        // An axis not perpendicular to the normal is rejected (not projected): code 3.
        assert!(
            s.set_plane_sampling(1.0, Some(&plane), Some(Vector3D::X), 4.0, 2.0)
                .is_ok()
        );
        assert_eq!(
            s.set_plane_sampling(
                1.0,
                Some(&plane),
                Some(Vector3D::new(1.0, 0.0, 1.0)),
                4.0,
                2.0
            )
            .unwrap_err()
            .code(),
            VolumeErrorCode::BadApiCallError
        );
    }

    #[test]
    fn plane_sampling_missing_plane_fields_is_code_2() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let mut s = VolumetricSampler::new(&model);
        // A missing origin or normal is the code-2 internal failure.
        let no_origin = SamplingPlane {
            origin: None,
            normal: Some(Vector3D::Z),
        };
        assert_eq!(
            s.set_plane_sampling(1.0, Some(&no_origin), Some(Vector3D::X), 4.0, 2.0)
                .unwrap_err()
                .code(),
            VolumeErrorCode::InternalValidationError
        );
        let no_normal = SamplingPlane {
            origin: Some(Point3D::ORIGIN),
            normal: None,
        };
        assert_eq!(
            s.set_plane_sampling(1.0, Some(&no_normal), Some(Vector3D::X), 4.0, 2.0)
                .unwrap_err()
                .code(),
            VolumeErrorCode::InternalValidationError
        );
    }

    #[test]
    fn plane_sampling_rejects_a_zero_axis_with_code_3() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let mut s = VolumetricSampler::new(&model);
        let plane = SamplingPlane::new(Point3D::ORIGIN, Vector3D::Z);
        for axis in [
            Vector3D::ZERO,
            Vector3D::new(1e-13, 0.0, 0.0),
            Vector3D::new(1.0, 0.0, 1.0),
        ] {
            let err = s
                .set_plane_sampling(1.0, Some(&plane), Some(axis), 4.0, 2.0)
                .unwrap_err();
            assert_eq!(err.code(), VolumeErrorCode::BadApiCallError, "{axis:?}");
            assert_eq!(s.structured_sampling_rank(), 0);
        }
        // The perpendicularity test comes before the origin check.
        let no_origin = SamplingPlane {
            origin: None,
            normal: Some(Vector3D::Z),
        };
        let err = s
            .set_plane_sampling(1.0, Some(&no_origin), Some(Vector3D::ZERO), 4.0, 2.0)
            .unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        // A non-unit axis is normalised.
        s.set_plane_sampling(
            1.0,
            Some(&plane),
            Some(Vector3D::new(2.0, 0.0, 0.0)),
            4.0,
            2.0,
        )
        .unwrap();
        assert_eq!(s.sample_axes(), &[Vector3D::X, Vector3D::Y]);
        assert_eq!(s.sample_dimensions(), &[4, 2]);
        assert_eq!(s.sample_spacings(), &[4.0 / 3.0, 2.0]);
    }

    // ------------------------------------------------------------ getters ----------------

    #[test]
    fn fresh_sampler_is_unstructured() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let s = VolumetricSampler::new(&model);
        assert_eq!(s.structured_sampling_rank(), 0);
        assert!(s.sample_dimensions().is_empty());
        assert!(s.sample_spacings().is_empty());
        assert!(s.sample_axes().is_empty());
        assert_eq!(s.sample_origin(), None);
        assert_eq!(s.sample_point_count(), 0);
    }

    // ------------------------------------------------------------ evaluate ---------------

    #[test]
    fn evaluate_samples_the_node_output_pin() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let id = add(&mut model, GraphTypes::Primary, "s", "SphereSDF");
        let (model, s) = seeded(
            model,
            &[Point3D::new(2.0, 0.0, 0.0), Point3D::new(0.5, 0.0, 0.0)],
        );
        let guard = model.read().unwrap();
        let node = guard
            .get_graph(GraphTypes::Primary)
            .unwrap()
            .node_by_id(id)
            .unwrap();
        let samples = s.evaluate(node, true, 0).unwrap();
        // Default sphere: radius 1 at the origin; outside positive, inside negative.
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0].point, Point3D::new(2.0, 0.0, 0.0));
        assert_eq!(samples[0].value, SampleValue::Scalar(1.0));
        assert_eq!(samples[1].value, SampleValue::Scalar(-0.5));
    }

    #[test]
    fn evaluate_unconnected_input_pins_fail_with_code_3() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let sphere = add(&mut model, GraphTypes::Primary, "s", "SphereSDF");
        let shell = add(&mut model, GraphTypes::Primary, "sh", "ShellSDF");
        let (model, s) = seeded(model, &[Point3D::new(1.0, 2.0, 3.0)]);
        let guard = model.read().unwrap();
        let g = guard.get_graph(GraphTypes::Primary).unwrap();
        // Position, optional and required pins alike: their defaults apply only when the
        // node's output is evaluated.
        for (node, index) in [(sphere, 0), (shell, 0), (shell, 1)] {
            let node = g.node_by_id(node).unwrap();
            let err = s.evaluate(node, false, index).unwrap_err();
            assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        }
    }

    #[test]
    fn evaluate_connected_input_pin_reads_its_source() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let c = add(&mut model, GraphTypes::Primary, "c", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, c, "value", 0.5);
        let shell = add(&mut model, GraphTypes::Primary, "sh", "ShellSDF");
        {
            let g = model.get_graph_mut(GraphTypes::Primary).unwrap();
            let src = g.node_by_id(c).unwrap().output_pins()[0].pin_ref(GraphTypes::Primary);
            let dst = g.node_by_id(shell).unwrap().input_pins()[0].pin_ref(GraphTypes::Primary);
            g.connect(src, dst, &ctx()).unwrap();
        }
        let (model, s) = seeded(model, &[Point3D::ORIGIN]);
        let guard = model.read().unwrap();
        let node = guard
            .get_graph(GraphTypes::Primary)
            .unwrap()
            .node_by_id(shell)
            .unwrap();
        assert_eq!(
            s.evaluate(node, false, 0).unwrap()[0].value,
            SampleValue::Scalar(0.5)
        );
    }

    #[test]
    fn evaluate_walk_failures_are_code_3() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let f = add(
            &mut model,
            GraphTypes::Primary,
            "f",
            "FunctionVectorToScalar",
        );
        let (model, s) = seeded(model, &[Point3D::ORIGIN]);
        // The fresh formula is empty: outcome 22.
        let guard = model.read().unwrap();
        let node = guard
            .get_graph(GraphTypes::Primary)
            .unwrap()
            .node_by_id(f)
            .unwrap();
        let err = s.evaluate(node, true, 0).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        // A required input missing below the node: outcome 20.
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let m = add(&mut model, GraphTypes::Primary, "m", "MultiplyScalar");
        let (model, s) = seeded(model, &[Point3D::ORIGIN]);
        let guard = model.read().unwrap();
        let node = guard
            .get_graph(GraphTypes::Primary)
            .unwrap()
            .node_by_id(m)
            .unwrap();
        let err = s.evaluate(node, true, 0).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
    }

    /// A handler that panics.
    struct PanickingHandler;

    impl crate::refstore::CustomSDFCallbackEventHandler for PanickingHandler {
        fn bounding_box(&self, _bbox_out: &mut crate::refstore::BoundingBoxOut) -> bool {
            false
        }

        fn signed_distance_at(&self, _x: f64, _y: f64, _z: f64) -> f64 {
            panic!("handler failure")
        }
    }

    #[test]
    fn evaluate_custom_sdf_panic_is_code_1() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        model
            .register_custom_sdf_callback("cb", std::sync::Arc::new(PanickingHandler))
            .unwrap();
        let r = add(
            &mut model,
            GraphTypes::Primary,
            "r",
            "ReferencedGeometrySDF",
        );
        if let Some(NodePropertyValue::Geometry(g)) = model
            .get_graph_mut(GraphTypes::Primary)
            .unwrap()
            .node_by_id_mut(r)
            .unwrap()
            .properties_mut()
            .value_mut("geometry")
        {
            g.set_custom_sdf_callback_id(Some("cb"), &ctx()).unwrap();
        }
        let (model, s) = seeded(model, &[Point3D::ORIGIN]);
        let guard = model.read().unwrap();
        let node = guard
            .get_graph(GraphTypes::Primary)
            .unwrap()
            .node_by_id(r)
            .unwrap();
        let err = s.evaluate(node, true, 0).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::UnexpectedError);
    }

    #[test]
    fn evaluate_rejects_bad_indexes_and_foreign_nodes() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let id = add(&mut model, GraphTypes::Primary, "s", "SphereSDF");
        let (model, s) = seeded(model, &[Point3D::ORIGIN]);
        let guard = model.read().unwrap();
        let node = guard
            .get_graph(GraphTypes::Primary)
            .unwrap()
            .node_by_id(id)
            .unwrap();
        // A negative index and an index beyond the pin count are both code 3.
        assert_eq!(
            s.evaluate(node, true, -1).unwrap_err().code(),
            VolumeErrorCode::BadApiCallError
        );
        assert_eq!(
            s.evaluate(node, true, 1).unwrap_err().code(),
            VolumeErrorCode::BadApiCallError
        );
        // A node of neither graph of the sampler's model is not present.
        let mut foreign = Graph::new(GraphTypes::Cell);
        for name in ["f1", "f2", "f3"] {
            foreign
                .add_node(Some(name), Some("ConstantScalar"), &ctx())
                .unwrap();
        }
        let foreign_node = foreign.node_by_id(3).unwrap();
        assert_eq!(
            s.evaluate(foreign_node, true, 0).unwrap_err().code(),
            VolumeErrorCode::BadApiCallError
        );
    }

    #[test]
    fn evaluate_with_no_points_is_an_empty_array() {
        let mut model = level_set_model(
            VolFieldModelType::Lattice,
            &Channels::lattice(0.0, 0.5, 0.5),
        );
        let c = add(&mut model, GraphTypes::Primary, "c", "ConstantColor");
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::Color,
            c,
        );
        let id = add(&mut model, GraphTypes::Primary, "s", "SphereSDF");
        let model = model.shared();
        let s = VolumetricSampler::new(&model);
        let guard = model.read().unwrap();
        let node = guard
            .get_graph(GraphTypes::Primary)
            .unwrap()
            .node_by_id(id)
            .unwrap();
        assert!(s.evaluate(node, true, 0).unwrap().is_empty());
        assert!(s.evaluate_density().unwrap().is_empty());
        assert!(s.evaluate_color().unwrap().is_empty());
        assert!(s.evaluate_level_set().unwrap().is_empty());
    }

    // ------------------------------------------------------------ channels ---------------

    #[test]
    fn evaluate_density_and_color_read_their_channels() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let d = add(&mut model, GraphTypes::Primary, "d", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, d, "value", 0.25);
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::LatticeDensity,
            d,
        );
        let c = add(&mut model, GraphTypes::Primary, "c", "ConstantColor");
        set(
            &mut model,
            GraphTypes::Primary,
            c,
            "value",
            NodePropertyValue::Color(Color::new(0.1, 0.2, 0.3, 1.0)),
        );
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::Color,
            c,
        );
        let (_model, s) = seeded(model, &[Point3D::ORIGIN]);
        let density = s.evaluate_density().unwrap();
        assert_eq!(density[0].value, SampleValue::Scalar(0.25));
        // Each colour channel is scaled by 255 and truncated.
        let color = s.evaluate_color().unwrap();
        assert_eq!(
            color[0].value,
            SampleValue::Color(Color::new(25.0, 51.0, 76.0, 255.0))
        );
    }

    #[test]
    fn color_channels_truncate_like_the_x64_conversion() {
        assert_eq!(color_byte(1.0), 255.0);
        assert_eq!(color_byte(0.5), 127.0);
        assert_eq!(color_byte(-0.5), -127.0);
        assert_eq!(color_byte(-0.001), 0.0);
        assert_eq!(color_byte(2.0), 510.0);
        assert_eq!(color_byte(f64::NAN), -2_147_483_648.0);
        assert_eq!(color_byte(f64::INFINITY), -2_147_483_648.0);
        assert_eq!(color_byte(1e10), -2_147_483_648.0);
        assert_eq!(color_byte(-1e10), -2_147_483_648.0);
    }

    #[test]
    fn unconnected_channel_fails_with_code_3() {
        let model = VolFieldModel::new(VolFieldModelType::Textured);
        let (_model, s) = seeded(model, &[Point3D::ORIGIN]);
        // evaluateDensity reads the lattice density channel whatever the model type.
        let err = s.evaluate_density().unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        let err = s.evaluate_color().unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
    }

    /// The scalar channels of a level-set model, as constants; `None` leaves a channel
    /// unconnected.
    struct Channels {
        boundary: Option<f64>,
        lattice: Option<(f64, f64)>,
        texture: Option<(f64, f64)>,
        lattice_mapping: Option<Vector3D>,
        texture_mapping: Option<Vector3D>,
    }

    impl Channels {
        fn lattice(boundary: f64, density: f64, shape: f64) -> Self {
            Self {
                boundary: Some(boundary),
                lattice: Some((density, shape)),
                texture: None,
                lattice_mapping: Some(Vector3D::ZERO),
                texture_mapping: None,
            }
        }
    }

    fn constant(
        model: &mut VolFieldModel,
        graph: GraphTypes,
        output: GraphOutputNodeTypes,
        v: f64,
    ) {
        let id = add(model, graph, &format!("{output:?}"), "ConstantScalar");
        set_scalar(model, graph, id, "value", v);
        to_channel(model, graph, output, id);
    }

    fn mapping(model: &mut VolFieldModel, output: GraphOutputNodeTypes, v: Vector3D) {
        let id = add(
            model,
            GraphTypes::Primary,
            &format!("{output:?}"),
            "ConstantVector",
        );
        set(
            model,
            GraphTypes::Primary,
            id,
            "value",
            NodePropertyValue::Vector(v),
        );
        to_channel(model, GraphTypes::Primary, output, id);
    }

    fn level_set_model(ty: VolFieldModelType, c: &Channels) -> VolFieldModel {
        use GraphOutputNodeTypes as O;
        let mut model = VolFieldModel::new(ty);
        if let Some(b) = c.boundary {
            constant(&mut model, GraphTypes::Primary, O::BoundarySdf, b);
        }
        if let Some((d, sh)) = c.lattice {
            constant(&mut model, GraphTypes::Primary, O::LatticeDensity, d);
            constant(&mut model, GraphTypes::Cell, O::CellLatticeShape, sh);
        }
        if let Some((d, sh)) = c.texture {
            constant(&mut model, GraphTypes::Primary, O::TextureDensity, d);
            constant(&mut model, GraphTypes::Cell, O::CellTextureShape, sh);
        }
        if let Some(m) = c.lattice_mapping {
            mapping(&mut model, O::LatticeCoordinates, m);
        }
        if let Some(m) = c.texture_mapping {
            mapping(&mut model, O::TextureCoordinates, m);
        }
        model
    }

    fn level_set(model: VolFieldModel) -> Result<f64, VolumeError> {
        let (_model, s) = seeded(model, &[Point3D::ORIGIN]);
        match s.evaluate_level_set()?[0].value {
            SampleValue::Scalar(v) => Ok(v),
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn lattice_level_set_values() {
        let cases = [
            (0.125, 0.25, 0.125, 0.625),
            (0.75, 0.75, 0.0, 0.75),
            (0.25, 1.5, -0.5, 0.25),
            // A NaN shape clamps to 1: L = −0.3.
            (0.0, 0.3, f64::NAN, 0.0),
            // A NaN boundary takes L.
            (f64::NAN, 0.3, 0.2, 0.5),
            // A NaN density clamps to 1: L = −0.1.
            (0.2, f64::NAN, 0.1, 0.2),
        ];
        for (b, d, sh, want) in cases {
            let model = level_set_model(VolFieldModelType::Lattice, &Channels::lattice(b, d, sh));
            let v = level_set(model).unwrap();
            assert!((v - want).abs() < 1e-15, "{b} {d} {sh}: {v}");
        }
    }

    #[test]
    fn textured_level_set_values() {
        let model = level_set_model(
            VolFieldModelType::Textured,
            &Channels {
                boundary: Some(0.125),
                lattice: None,
                texture: Some((0.5, 2.0)),
                lattice_mapping: None,
                texture_mapping: Some(Vector3D::ZERO),
            },
        );
        assert_eq!(level_set(model).unwrap(), 1.125);
        let model = level_set_model(
            VolFieldModelType::TexturedLattice,
            &Channels {
                boundary: Some(0.0),
                lattice: Some((0.9, 0.05)),
                texture: Some((0.5, 0.25)),
                lattice_mapping: Some(Vector3D::ZERO),
                texture_mapping: Some(Vector3D::ZERO),
            },
        );
        assert_eq!(level_set(model).unwrap(), 0.125);
    }

    #[test]
    fn level_set_cell_shape_reads_the_fractional_cell_mapping() {
        use GraphOutputNodeTypes as O;
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        constant(&mut model, GraphTypes::Primary, O::BoundarySdf, 0.125);
        constant(&mut model, GraphTypes::Primary, O::LatticeDensity, 0.25);
        mapping(
            &mut model,
            O::LatticeCoordinates,
            Vector3D::new(1.25, -0.5, 2.0),
        );
        let sphere = add(&mut model, GraphTypes::Cell, "shape", "SphereSDF");
        set_scalar(&mut model, GraphTypes::Cell, sphere, "radius", 0.25);
        set(
            &mut model,
            GraphTypes::Cell,
            sphere,
            "center",
            NodePropertyValue::Vector(Vector3D::new(0.5, 0.5, 0.5)),
        );
        to_channel(&mut model, GraphTypes::Cell, O::CellLatticeShape, sphere);
        // q = (0.25, 0.5, 0): s = 0.30901699437494745, L = 0.44098300562505255.
        let v = level_set(model).unwrap();
        assert!((v - 0.440_983_005_625_052_55).abs() < 1e-15, "{v}");
    }

    #[test]
    fn level_set_channels_must_resolve() {
        // An unconnected cell mapping.
        let mut c = Channels::lattice(0.125, 0.25, 0.125);
        c.lattice_mapping = None;
        let model = level_set_model(VolFieldModelType::Lattice, &c);
        assert_eq!(
            level_set(model).unwrap_err().code(),
            VolumeErrorCode::BadApiCallError
        );
        // An unusable node feeding a channel.
        let mut model = level_set_model(
            VolFieldModelType::Lattice,
            &Channels::lattice(0.0, 0.5, 0.5),
        );
        let f = add(
            &mut model,
            GraphTypes::Primary,
            "f",
            "FunctionVectorToScalar",
        );
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::BoundarySdf,
            f,
        );
        assert_eq!(
            level_set(model).unwrap_err().code(),
            VolumeErrorCode::BadApiCallError
        );
        // The texture channels are not read by a lattice model.
        let model = level_set_model(
            VolFieldModelType::Lattice,
            &Channels::lattice(0.0, 0.5, 0.5),
        );
        assert!(level_set(model).is_ok());
    }

    #[test]
    fn level_set_with_the_boundary_channel_unconnected_is_code_3() {
        // Nothing fills boundary_sdf from the boundary body.
        for ty in [
            VolFieldModelType::Lattice,
            VolFieldModelType::Textured,
            VolFieldModelType::TexturedLattice,
        ] {
            let model = level_set_model(
                ty,
                &Channels {
                    boundary: None,
                    lattice: Some((0.5, 0.5)),
                    texture: Some((0.5, 0.5)),
                    lattice_mapping: Some(Vector3D::ZERO),
                    texture_mapping: Some(Vector3D::ZERO),
                },
            );
            assert_eq!(
                level_set(model).unwrap_err().code(),
                VolumeErrorCode::BadApiCallError
            );
        }
    }

    #[test]
    fn evaluate_tells_foreign_and_stale_nodes_apart() {
        let mut a = VolFieldModel::new(VolFieldModelType::Lattice);
        let mut b = VolFieldModel::new(VolFieldModelType::Lattice);
        let ida = add(&mut a, GraphTypes::Primary, "c", "ConstantScalar");
        let idb = add(&mut b, GraphTypes::Primary, "c", "ConstantScalar");
        // The node ids coincide, the models differ.
        assert_eq!(ida, idb);
        let foreign = b
            .get_graph(GraphTypes::Primary)
            .unwrap()
            .node_by_id(idb)
            .unwrap()
            .clone();
        let stale = a
            .get_graph(GraphTypes::Primary)
            .unwrap()
            .node_by_id(ida)
            .unwrap()
            .clone();
        a.get_graph_mut(GraphTypes::Primary)
            .unwrap()
            .delete_node(ida, &ctx())
            .unwrap();
        let (_a, s) = seeded(a, &[Point3D::ORIGIN]);
        // A live node of another model: code 3, no samples.
        let err = s.evaluate(&foreign, true, 0).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        // A deleted node: code 2.
        assert!(!stale.is_alive());
        let err = s.evaluate(&stale, true, 0).unwrap_err();
        assert_eq!(err, VolumeError::StaleNode);
        assert_eq!(err.code(), VolumeErrorCode::InternalValidationError);
        // A negative index is checked first.
        let err = s.evaluate(&stale, true, -1).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
    }

    #[test]
    fn a_deleted_model_fails_evaluation_with_code_4_only() {
        let model = level_set_model(
            VolFieldModelType::Lattice,
            &Channels::lattice(0.0, 0.5, 0.5),
        );
        let id = model.get_graph(GraphTypes::Primary).unwrap().nodes()[0].id();
        let node = model.get_graph(GraphTypes::Primary).unwrap().nodes()[0].clone();
        assert_eq!(node.id(), id);
        let (model, mut s) = seeded(model, &[Point3D::ORIGIN]);
        assert!(s.evaluate_density().is_ok());
        model.write().unwrap().delete();
        for result in [
            s.evaluate_density(),
            s.evaluate_color(),
            s.evaluate_level_set(),
            s.evaluate(&node, true, 0),
        ] {
            assert_eq!(
                result.unwrap_err().code(),
                VolumeErrorCode::UnderlyingObjectDeletedError
            );
        }
        // The layout methods and getters keep working.
        assert_eq!(s.sample_point_count(), 1);
        let bbox = BoundingBox3 {
            min: Point3D::ORIGIN,
            max: Point3D::new(1.0, 1.0, 1.0),
        };
        s.set_bounding_box_sampling(0.5, Some(&bbox)).unwrap();
        assert_eq!(s.sample_point_count(), 8);
        // The model's members report code 4; its nodes no longer exist.
        let guard = model.read().unwrap();
        assert!(!guard.is_valid());
        assert_eq!(
            guard.get_graph(GraphTypes::Primary).unwrap_err(),
            VolumeError::ObjectDeleted
        );
        assert_eq!(guard.model_type().unwrap_err(), VolumeError::ObjectDeleted);
        assert!(!node.is_alive());
        drop(guard);
        assert_eq!(
            VolFieldModel::create_sampler(&model).unwrap_err().code(),
            VolumeErrorCode::UnderlyingObjectDeletedError
        );
    }

    #[test]
    fn create_sampler_returns_the_held_sampler() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice).shared();
        let first = VolFieldModel::create_sampler(&model).unwrap();
        first
            .lock()
            .unwrap()
            .set_sample_points(Some(&[Some(Point3D::ORIGIN)]))
            .unwrap();
        // While the first sampler is held, the same sampler (with its points) comes back.
        let second = VolFieldModel::create_sampler(&model).unwrap();
        assert!(Arc::ptr_eq(&first, &second));
        assert_eq!(second.lock().unwrap().sample_point_count(), 1);
        // Once released, a fresh sampler with no points.
        drop(first);
        drop(second);
        let third = VolFieldModel::create_sampler(&model).unwrap();
        assert_eq!(third.lock().unwrap().sample_point_count(), 0);
        assert_eq!(third.lock().unwrap().structured_sampling_rank(), 0);
    }
}
