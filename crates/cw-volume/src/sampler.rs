//! `VolumetricSampler`: the sample-point set and the evaluation methods of section 10.11.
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
//! The original's three sample subtypes (`VolumetricScalarSample`, `VolumetricVectorSample`,
//! `VolumetricColorSample`) map to the variants of [`SampleValue`].
//!
//! Error conventions: the original's coded failures map to the crate's error variants (the
//! code is [`VolumeError::code`]); the original's `bool` return is the `Ok` arm. The
//! "missing model" failure (code 2 in the original) is unrepresentable: the sampler borrows
//! its model for its lifetime, created only through
//! [`VolFieldModel::create_sampler`](crate::model::VolFieldModel::create_sampler).

use crate::error::VolumeError;
use crate::evaluator;
use crate::graph::GraphNode;
use crate::model::VolFieldModel;
use crate::types::{
    Color, FieldValue, GraphOutputNodeTypes, GraphTypes, Point3D, Vector3D, VolFieldModelType,
};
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

/// The point-count budget: a product beyond this fails the allocation with code 2 instead of
/// exhausting memory (UNCERTAIN item 12 models the allocation failure; the exact threshold
/// of the original's failure is open).
const POINT_BUDGET: u64 = 1 << 24;

/// The grid count from an `extent / elementSize` quotient: truncated toward zero; a NaN or
/// overflowing quotient becomes an enormous count (the conversion recorded in the registry), which
/// satisfies the unsigned count test and fails the allocation (the guard path recorded in the registry).
fn count_of(quotient: f64) -> u64 {
    if quotient.is_nan() {
        u64::MAX
    } else {
        quotient as u64
    }
}

/// The product of the per-axis counts: an overflow or a count beyond the budget fails with
/// the code-2 allocation failure.
fn checked_point_count(counts: &[u64]) -> Result<u64, VolumeError> {
    let mut total = 1u64;
    for &n in counts {
        total = total
            .checked_mul(n)
            .ok_or(VolumeError::Internal("sample point allocation failed"))?;
    }
    if total > POINT_BUDGET {
        return Err(VolumeError::Internal("sample point allocation failed"));
    }
    Ok(total)
}

/// `VolumetricSampler`: the sampler of a [`VolFieldModel`] — its points, its (un)structured
/// layout and its evaluation methods.
#[derive(Debug)]
pub struct VolumetricSampler<'a> {
    model: &'a VolFieldModel,
    points: Vec<Point3D>,
    layout: Option<StructuredLayout>,
}

impl<'a> VolumetricSampler<'a> {
    /// A fresh sampler over `model` with no points (rank 0).
    #[must_use]
    pub fn new(model: &'a VolFieldModel) -> Self {
        Self {
            model,
            points: Vec::new(),
            layout: None,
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
    /// `sampleSpacings` = the per-axis spacing `extent / (n − 1)`. A null box or
    /// `elementSize` ≤ 0 is an error (code 3; a NaN element size passes the `≤ 0` test and
    /// fails the allocation, code 2 — UNCERTAIN item 12). Per axis the count is
    /// `floor(extent / elementSize)`, truncated with no +1; if any axis gets fewer than 2
    /// points the call fails with code 3 and the sampler is **unchanged**, because all
    /// checks run before the old points are cleared. Points are
    /// `min + (i·sx, j·sy, k·sz)`.
    pub fn set_bounding_box_sampling(
        &mut self,
        element_size: f64,
        bbox: Option<&BoundingBox3>,
    ) -> Result<(), VolumeError> {
        let Some(bbox) = bbox else {
            return Err(VolumeError::InvalidParameter("boundingBox"));
        };
        // The explicit check is written "elementSize ≤ 0", so a NaN element size is not
        // refused here (it saturates the quotient and fails the allocation instead).
        if element_size <= 0.0 {
            return Err(VolumeError::InvalidParameter("elementSize"));
        }
        let min = bbox.min;
        let max = bbox.max;
        let extent = Vector3D::new(max.x - min.x, max.y - min.y, max.z - min.z);
        let counts = [
            count_of(extent.x / element_size),
            count_of(extent.y / element_size),
            count_of(extent.z / element_size),
        ];
        if counts.iter().any(|&n| n < 2) {
            return Err(VolumeError::InvalidParameter("boundingBox"));
        }
        let total = checked_point_count(&counts)?;
        let spacing = [
            extent.x / (counts[0] as f64 - 1.0),
            extent.y / (counts[1] as f64 - 1.0),
            extent.z / (counts[2] as f64 - 1.0),
        ];
        let mut points = Vec::with_capacity(total as usize);
        for i in 0..counts[0] {
            for j in 0..counts[1] {
                for k in 0..counts[2] {
                    // The last axis (z) varies fastest: (i·ny + j)·nz + k.
                    points.push(Point3D::new(
                        min.x + i as f64 * spacing[0],
                        min.y + j as f64 * spacing[1],
                        min.z + k as f64 * spacing[2],
                    ));
                }
            }
        }
        self.points = points;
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
    /// [primary spacing, secondary spacing]. Rejection conditions, all code 3: null or invalid
    /// plane; null or invalid primary axis; any of the three sizes ≤ 0; primary axis **not
    /// perpendicular** to the plane normal (through the core `isPerpendicularTo` test with
    /// the global tolerance; a zero-length primary axis raises the core code 100 —
    /// UNCERTAIN item 11). The axis is **rejected, not projected**. A missing plane origin
    /// or normal, or a failed secondary-axis construction, is code 2. The secondary
    /// direction is the plane normal crossed with the normalised primary axis, normalised.
    /// Counts are `floor(size / elementSize)` per direction and both must be ≥ 2 (otherwise
    /// code 3, sampler unchanged); all checks run before the old points are cleared.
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
        if element_size <= 0.0 {
            return Err(VolumeError::InvalidParameter("elementSize"));
        }
        if primary_axis_size <= 0.0 {
            return Err(VolumeError::InvalidParameter("primaryAxisSize"));
        }
        if secondary_axis_size <= 0.0 {
            return Err(VolumeError::InvalidParameter("secondaryAxisSize"));
        }
        // A missing plane normal or origin is code 2.
        let (Some(origin), Some(normal)) = (plane.origin, plane.normal) else {
            return Err(VolumeError::Internal("plane origin or normal missing"));
        };
        // The perpendicularity test runs through the core test with the global tolerance; a
        // zero-length primary axis (or normal) raises the core code 100.
        match primary_axis.is_perpendicular_to(normal) {
            Ok(true) => {}
            Ok(false) => return Err(VolumeError::InvalidParameter("primaryAxis")),
            Err(_) => return Err(VolumeError::ZeroLengthPerpendicularTest),
        }
        // The host works on a normalised copy of the primary axis; the secondary direction
        // is the plane normal crossed with that unit primary, normalised.
        let primary = primary_axis.normalized();
        let secondary = normal.cross(primary);
        if secondary.length() == 0.0 {
            return Err(VolumeError::Internal("secondary axis construction failed"));
        }
        let secondary = secondary.normalized();
        let counts = [
            count_of(primary_axis_size / element_size),
            count_of(secondary_axis_size / element_size),
        ];
        if counts[0] < 2 {
            return Err(VolumeError::InvalidParameter("primaryAxisSize"));
        }
        if counts[1] < 2 {
            return Err(VolumeError::InvalidParameter("secondaryAxisSize"));
        }
        let total = checked_point_count(&counts)?;
        let spacing = [
            primary_axis_size / (counts[0] as f64 - 1.0),
            secondary_axis_size / (counts[1] as f64 - 1.0),
        ];
        let mut points = Vec::with_capacity(total as usize);
        for i in 0..counts[0] {
            for j in 0..counts[1] {
                // The last axis (secondary) varies fastest: i·nSecondary + j.
                let u = i as f64 * spacing[0];
                let v = j as f64 * spacing[1];
                points.push(Point3D::new(
                    origin.x + u * primary.x + v * secondary.x,
                    origin.y + u * primary.y + v * secondary.y,
                    origin.z + u * primary.z + v * secondary.z,
                ));
            }
        }
        self.points = points;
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
    /// when `is_output` is false) at `index`. Errors, all code 3 unless noted: the node is
    /// not present in either graph of the sampler's model (the null node, a node from
    /// another API layer and a node of neither graph all land here — the node ids restart
    /// at 1 in each graph, so the node's own graph type picks the graph); a negative
    /// `index`; `index` not below the pin count; the evaluator cannot be built for the node;
    /// a pin type outside the supported set. The supported set is scalar, vector and colour —
    /// the only value types the API has — so that check never fires. The original's missing
    /// model (code 2) is unrepresentable: the sampler borrows its model. No check on the
    /// number of sample points exists, so a sampler with zero points returns an empty array.
    pub fn evaluate(
        &self,
        node: &GraphNode,
        is_output: bool,
        index: i64,
    ) -> Result<Vec<VolumetricSample>, VolumeError> {
        if index < 0 {
            return Err(VolumeError::PinIndexOutOfRange);
        }
        let graph = self.model.get_graph(node.graph_type());
        let node = graph
            .node_by_id(node.id())
            .ok_or(VolumeError::NodeNotPresent)?;
        let pins = if is_output {
            node.output_pins()
        } else {
            node.input_pins()
        };
        let index = index as usize;
        if index >= pins.len() {
            return Err(VolumeError::PinIndexOutOfRange);
        }
        let pin_type = pins[index].value_type();
        let pin = pins[index].pin_ref(node.graph_type());
        let mut samples = Vec::with_capacity(self.points.len());
        for &point in &self.points {
            let value = evaluator::evaluate_pin(graph, pin, point.as_vector())?;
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

    /// The value flowing into a channel (output) node's input pin: the channel's value. A
    /// missing output node or input pin is the code-2 evaluator-creation failure; an
    /// evaluation failure (an unconnected required channel, say) propagates as code 3.
    fn channel_value(
        &self,
        graph_type: GraphTypes,
        output: GraphOutputNodeTypes,
        position: Vector3D,
    ) -> Result<FieldValue, VolumeError> {
        let graph = self.model.get_graph(graph_type);
        let node = graph
            .output_node(output)
            .ok_or(VolumeError::Internal("channel output node missing"))?;
        let input = node
            .input_pins()
            .first()
            .ok_or(VolumeError::Internal("channel node has no input pin"))?;
        evaluator::evaluate_pin(graph, input.pin_ref(graph_type), position)
    }

    /// Evaluates a scalar channel over the sample points.
    fn evaluate_scalar_channel(
        &self,
        output: GraphOutputNodeTypes,
    ) -> Result<Vec<VolumetricSample>, VolumeError> {
        let mut samples = Vec::with_capacity(self.points.len());
        for &point in &self.points {
            let value = self
                .channel_value(GraphTypes::Primary, output, point.as_vector())?
                .as_scalar()
                .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
            samples.push(VolumetricSample {
                point,
                value: SampleValue::Scalar(value),
            });
        }
        Ok(samples)
    }

    /// `evaluateDensity`: one scalar sample per point holding the **raw, unscaled** lattice
    /// density channel — the value that decides the level set. An evaluation failure is
    /// code 3.
    pub fn evaluate_density(&self) -> Result<Vec<VolumetricSample>, VolumeError> {
        self.evaluate_scalar_channel(GraphOutputNodeTypes::LatticeDensity)
    }

    /// `evaluateColor`: one colour sample per point from the colour channel; an evaluation
    /// failure is code 3.
    pub fn evaluate_color(&self) -> Result<Vec<VolumetricSample>, VolumeError> {
        let mut samples = Vec::with_capacity(self.points.len());
        for &point in &self.points {
            let value = self
                .channel_value(
                    GraphTypes::Primary,
                    GraphOutputNodeTypes::Color,
                    point.as_vector(),
                )?
                .as_color()
                .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
            samples.push(VolumetricSample {
                point,
                value: SampleValue::Color(value),
            });
        }
        Ok(samples)
    }

    /// `evaluateLevelSet`: one scalar sample per point holding the sampled signed level-set
    /// values, from the portable formula: with a lattice,
    /// `max(1 − clamp(lattice_density, 0, 1) − clamp(lattice_cellshape, 0, 1), B)`; with a
    /// texture, `B = boundary_sdf + voltex_cellshape × voltex_density` (the product first),
    /// otherwise `B = boundary_sdf`; with neither lattice nor texture, `B` itself
    /// (unreachable for the three model types). Graph-evaluation failure is code 3,
    /// evaluator-creation failure code 2. The original's `evaluateLevelSet_raw`
    /// instead evaluates the volume's boundary field per point (recorded in the
    /// registry); the portable formula is built only by the export path (the
    /// builder recorded in the registry); whether that field evaluates to the
    /// same values is kernel-level and untraced — UNCERTAIN item 7 (settled).
    pub fn evaluate_level_set(&self) -> Result<Vec<VolumetricSample>, VolumeError> {
        let lattice = matches!(
            self.model.model_type(),
            VolFieldModelType::Lattice | VolFieldModelType::TexturedLattice
        );
        let texture = matches!(
            self.model.model_type(),
            VolFieldModelType::Textured | VolFieldModelType::TexturedLattice
        );
        let mut samples = Vec::with_capacity(self.points.len());
        for &point in &self.points {
            let position = point.as_vector();
            let mut boundary = self
                .channel_value(
                    GraphTypes::Primary,
                    GraphOutputNodeTypes::BoundarySdf,
                    position,
                )?
                .as_scalar()
                .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
            if texture {
                let density = self
                    .channel_value(
                        GraphTypes::Primary,
                        GraphOutputNodeTypes::TextureDensity,
                        position,
                    )?
                    .as_scalar()
                    .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
                let shape = self
                    .channel_value(
                        GraphTypes::Cell,
                        GraphOutputNodeTypes::CellTextureShape,
                        position,
                    )?
                    .as_scalar()
                    .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
                boundary += shape * density;
            }
            let mut level = boundary;
            if lattice {
                let density = self
                    .channel_value(
                        GraphTypes::Primary,
                        GraphOutputNodeTypes::LatticeDensity,
                        position,
                    )?
                    .as_scalar()
                    .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
                let shape = self
                    .channel_value(
                        GraphTypes::Cell,
                        GraphOutputNodeTypes::CellLatticeShape,
                        position,
                    )?
                    .as_scalar()
                    .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
                let lattice_value = 1.0 - density.clamp(0.0, 1.0) - shape.clamp(0.0, 1.0);
                level = lattice_value.max(boundary);
            }
            samples.push(VolumetricSample {
                point,
                value: SampleValue::Scalar(level),
            });
        }
        Ok(samples)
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
    use crate::properties::{NodePropertyInstance, NodePropertyValue};
    use crate::timeline::EditContext;

    /// An editable context (the default model marker is editable).
    fn ctx() -> EditContext {
        EditContext::editable()
    }

    /// A sampler over `model` seeded with `points` (unstructured, rank 0).
    fn seeded<'a>(model: &'a VolFieldModel, points: &[Point3D]) -> VolumetricSampler<'a> {
        let mut s = VolumetricSampler::new(model);
        let pts: Vec<Option<Point3D>> = points.iter().copied().map(Some).collect();
        s.set_sample_points(Some(&pts)).unwrap();
        s
    }

    /// Adds a node to one of the model's graphs; returns its id.
    fn add(model: &mut VolFieldModel, graph: GraphTypes, name: &str, ty: &str) -> NodeId {
        model
            .get_graph_mut(graph)
            .add_node(Some(name), Some(ty), &ctx())
            .unwrap()
            .id()
    }

    /// Sets a scalar property on a node.
    fn set_scalar(model: &mut VolFieldModel, graph: GraphTypes, id: NodeId, name: &str, v: f64) {
        model
            .get_graph_mut(graph)
            .node_by_id_mut(id)
            .unwrap()
            .properties_mut()
            .push(NodePropertyInstance {
                name: name.to_owned(),
                description: String::new(),
                value: NodePropertyValue::Scalar(v),
            });
    }

    /// Connects a node's output pin 0 to the given channel output node's required input.
    fn to_channel(
        model: &mut VolFieldModel,
        graph: GraphTypes,
        output: GraphOutputNodeTypes,
        source: NodeId,
    ) {
        let g = model.get_graph_mut(graph);
        let target = g.output_node(output).unwrap().input_pins()[0].pin_ref(graph);
        let source = g.node_by_id(source).unwrap().output_pins()[0].pin_ref(graph);
        g.connect(source, target, &ctx()).unwrap();
    }

    // ------------------------------------------------------------ set/add/clear -----------

    #[test]
    fn set_sample_points_null_array_clears_then_fails() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let mut s = seeded(&model, &[Point3D::ORIGIN]);
        // The old points are cleared first, then the null array is refused.
        let err = s.set_sample_points(None).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(s.sample_point_count(), 0);
        assert_eq!(s.structured_sampling_rank(), 0);
    }

    #[test]
    fn set_sample_points_null_entry_keeps_earlier_points() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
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
        let mut s = seeded(&model, &[Point3D::ORIGIN]);
        s.set_sample_points(Some(&[])).unwrap();
        assert_eq!(s.sample_point_count(), 0);
        assert_eq!(s.structured_sampling_rank(), 0);
    }

    #[test]
    fn add_sample_points_null_array_changes_nothing() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let mut s = seeded(&model, &[Point3D::ORIGIN]);
        // The null array is rejected before anything changes.
        let err = s.add_sample_points(None).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(s.sample_point_count(), 1);
    }

    #[test]
    fn add_sample_points_drops_structured_layout_even_when_empty() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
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
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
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
        let mut s = seeded(&model, &[Point3D::ORIGIN]);
        assert!(s.clear_sample_points());
        assert_eq!(s.sample_point_count(), 0);
        assert_eq!(s.structured_sampling_rank(), 0);
    }

    // ------------------------------------------------------------ bounding box -----------

    #[test]
    fn box_sampling_fills_the_box_with_a_regular_grid() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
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
        let mut s = seeded(&model, &[Point3D::ORIGIN]);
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
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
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

    #[test]
    #[ignore = "needs differential confirmation"]
    fn uncertain_nan_element_size() {
        // UNCERTAIN item 12 (U-64b): a NaN element size is not refused by the `≤ 0` check
        // (`NaN <= 0` is false); the resulting counts satisfy the unsigned count test;
        // the fill ends in an escaping std::bad_alloc that
        // `setBoundingBoxSampling_raw` does not catch (the NaN count conversion, guard and
        // allocation path — the full trace recorded in the registry). The crate's code-2
        // allocation failure is a local model (POINT_BUDGET); what code the host logs for
        // the escaping allocation exception (its bridge model suggests 1, UnexpectedError)
        // is runtime-only. Isolated in `sampler::set_bounding_box_sampling`; the same
        // mechanism applies to `set_plane_sampling`.
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let mut s = VolumetricSampler::new(&model);
        let bbox = BoundingBox3 {
            min: Point3D::ORIGIN,
            max: Point3D::new(1.0, 1.0, 1.0),
        };
        let err = s
            .set_bounding_box_sampling(f64::NAN, Some(&bbox))
            .unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::InternalValidationError);
        // The failed allocation leaves the sampler as it was.
        assert_eq!(s.sample_point_count(), 0);
    }

    // ------------------------------------------------------------ plane ------------------

    #[test]
    fn plane_sampling_fills_the_rectangle() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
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
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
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
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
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
    fn uncertain_plane_sampling_zero_axis() {
        // UNCERTAIN item 11 (U-86, settled): a zero-length `primaryAxis` reaches the core
        // `isPerpendicularTo` test and its code 100 propagates out of
        // `setPlaneSampling_raw` unwrapped — the call site (`isPerpendicularTo_raw`,
        // vtable slot recorded in the registry) has no try/catch. The host copies and
        // normalises the axis (the copy + normalization path recorded in the registry),
        // so a zero-length copy stays zero-length; the null/proxy-state guards pass a
        // zero-length axis: the validity guard is the proxy-state check, not a magnitude
        // check (recorded in the registry), so the test runs on the zero vector. The host's code-3 non-orthogonal-axis branch is only reached for
        // non-zero non-perpendicular axes. Isolated in `sampler::set_plane_sampling`.
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let mut s = VolumetricSampler::new(&model);
        let plane = SamplingPlane::new(Point3D::ORIGIN, Vector3D::Z);
        let err = s
            .set_plane_sampling(1.0, Some(&plane), Some(Vector3D::ZERO), 4.0, 2.0)
            .unwrap_err();
        assert!(matches!(err, VolumeError::ZeroLengthPerpendicularTest));
        assert_eq!(err.code(), VolumeErrorCode::ClassSpecificError);
    }

    // ------------------------------------------------------------ getters ----------------

    #[test]
    fn fresh_sampler_is_unstructured() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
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
        let s = seeded(
            &model,
            &[Point3D::new(2.0, 0.0, 0.0), Point3D::new(0.5, 0.0, 0.0)],
        );
        let node = model.get_graph(GraphTypes::Primary).node_by_id(id).unwrap();
        let samples = s.evaluate(node, true, 0).unwrap();
        // Default sphere: radius 1 at the origin; outside positive, inside negative.
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0].point, Point3D::new(2.0, 0.0, 0.0));
        assert_eq!(samples[0].value, SampleValue::Scalar(1.0));
        assert_eq!(samples[1].value, SampleValue::Scalar(-0.5));
    }

    #[test]
    fn evaluate_input_pin_resolves_to_the_sample_position() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let id = add(&mut model, GraphTypes::Primary, "s", "SphereSDF");
        let s = seeded(&model, &[Point3D::new(1.0, 2.0, 3.0)]);
        let node = model.get_graph(GraphTypes::Primary).node_by_id(id).unwrap();
        // The sphere's position input is unconnected: it evaluates to the sample position.
        let samples = s.evaluate(node, false, 0).unwrap();
        assert_eq!(
            samples[0].value,
            SampleValue::Vector(Vector3D::new(1.0, 2.0, 3.0))
        );
    }

    #[test]
    fn evaluate_rejects_bad_indexes_and_foreign_nodes() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let id = add(&mut model, GraphTypes::Primary, "s", "SphereSDF");
        let s = seeded(&model, &[Point3D::ORIGIN]);
        let node = model.get_graph(GraphTypes::Primary).node_by_id(id).unwrap();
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
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let id = add(&mut model, GraphTypes::Primary, "s", "SphereSDF");
        let s = VolumetricSampler::new(&model);
        let node = model.get_graph(GraphTypes::Primary).node_by_id(id).unwrap();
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
        model
            .get_graph_mut(GraphTypes::Primary)
            .node_by_id_mut(c)
            .unwrap()
            .properties_mut()
            .push(NodePropertyInstance {
                name: "value".to_owned(),
                description: String::new(),
                value: NodePropertyValue::Color(Color::new(0.1, 0.2, 0.3, 1.0)),
            });
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::Color,
            c,
        );
        let s = seeded(&model, &[Point3D::ORIGIN]);
        let density = s.evaluate_density().unwrap();
        assert_eq!(density[0].value, SampleValue::Scalar(0.25));
        let color = s.evaluate_color().unwrap();
        assert_eq!(
            color[0].value,
            SampleValue::Color(Color::new(0.1, 0.2, 0.3, 1.0))
        );
    }

    #[test]
    fn unconnected_channel_fails_with_code_3() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let s = seeded(&model, &[Point3D::ORIGIN]);
        // The lattice density channel is required and unconnected.
        let err = s.evaluate_density().unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
    }

    #[test]
    fn uncertain_level_set_formula() {
        // UNCERTAIN item 7 (U-66, settled): the crate evaluates the portable formula —
        // with a texture, B = boundary_sdf + cell shape × density (product first); with
        // a lattice, level = max(1 − clamp(density, 0, 1) − clamp(cell shape, 0, 1), B).
        // The original's `evaluateLevelSet_raw` does not inline the formula:
        // it evaluates the volume's boundary field per point (recorded in the
        // registry). The formula is built only by
        // the export path and its builder chain (the builder and the emitted
        // formula fragments recorded in the registry). The crate's hard-coded formula is a
        // reimplementation-level equivalence assumption; whether the boundary field
        // evaluates to the same values
        // is kernel-level and untraced. See UNCERTAIN item 7.
        let mut model = VolFieldModel::new(VolFieldModelType::TexturedLattice);
        let b = add(&mut model, GraphTypes::Primary, "b", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, b, "value", 0.0);
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::BoundarySdf,
            b,
        );
        let d = add(&mut model, GraphTypes::Primary, "d", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, d, "value", 0.9);
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::LatticeDensity,
            d,
        );
        let cs = add(&mut model, GraphTypes::Cell, "cs", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Cell, cs, "value", 0.05);
        to_channel(
            &mut model,
            GraphTypes::Cell,
            GraphOutputNodeTypes::CellLatticeShape,
            cs,
        );
        let vd = add(&mut model, GraphTypes::Primary, "vd", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, vd, "value", 0.5);
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::TextureDensity,
            vd,
        );
        let vcs = add(&mut model, GraphTypes::Cell, "vcs", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Cell, vcs, "value", 0.25);
        to_channel(
            &mut model,
            GraphTypes::Cell,
            GraphOutputNodeTypes::CellTextureShape,
            vcs,
        );
        let s = seeded(&model, &[Point3D::ORIGIN]);
        let samples = s.evaluate_level_set().unwrap();
        // B = 0.0 + 0.25 × 0.5 = 0.125; lattice value = 1 − 0.9 − 0.05 = 0.05;
        // level = max(0.05, 0.125) = 0.125.
        assert_eq!(samples[0].value, SampleValue::Scalar(0.125));
    }

    /// The settled half of item 7: the crate evaluates the portable formula exactly. All
    /// values below are exact in binary floating point.
    #[test]
    fn level_set_follows_the_portable_formula() {
        // Lattice: level = max(1 − clamp(density, 0, 1) − clamp(shape, 0, 1), B).
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let b = add(&mut model, GraphTypes::Primary, "b", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, b, "value", 0.125);
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::BoundarySdf,
            b,
        );
        let d = add(&mut model, GraphTypes::Primary, "d", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, d, "value", 0.25);
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::LatticeDensity,
            d,
        );
        let cs = add(&mut model, GraphTypes::Cell, "cs", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Cell, cs, "value", 0.125);
        to_channel(
            &mut model,
            GraphTypes::Cell,
            GraphOutputNodeTypes::CellLatticeShape,
            cs,
        );
        let s = seeded(&model, &[Point3D::ORIGIN]);
        // lattice value = 1 − 0.25 − 0.125 = 0.625; level = max(0.625, 0.125) = 0.625.
        let samples = s.evaluate_level_set().unwrap();
        assert_eq!(samples[0].value, SampleValue::Scalar(0.625));

        // The max branch: the boundary wins when the lattice value falls below it.
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let b = add(&mut model, GraphTypes::Primary, "b", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, b, "value", 0.75);
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::BoundarySdf,
            b,
        );
        let d = add(&mut model, GraphTypes::Primary, "d", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, d, "value", 0.75);
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::LatticeDensity,
            d,
        );
        let cs = add(&mut model, GraphTypes::Cell, "cs", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Cell, cs, "value", 0.0);
        to_channel(
            &mut model,
            GraphTypes::Cell,
            GraphOutputNodeTypes::CellLatticeShape,
            cs,
        );
        let s = seeded(&model, &[Point3D::ORIGIN]);
        // lattice value = 0.25; level = max(0.25, 0.75) = 0.75.
        let samples = s.evaluate_level_set().unwrap();
        assert_eq!(samples[0].value, SampleValue::Scalar(0.75));

        // The clamp branch: a density above 1 clamps to 1, a shape below 0 clamps to 0.
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let b = add(&mut model, GraphTypes::Primary, "b", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, b, "value", 0.25);
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::BoundarySdf,
            b,
        );
        let d = add(&mut model, GraphTypes::Primary, "d", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, d, "value", 1.5);
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::LatticeDensity,
            d,
        );
        let cs = add(&mut model, GraphTypes::Cell, "cs", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Cell, cs, "value", -0.5);
        to_channel(
            &mut model,
            GraphTypes::Cell,
            GraphOutputNodeTypes::CellLatticeShape,
            cs,
        );
        let s = seeded(&model, &[Point3D::ORIGIN]);
        // lattice value = 1 − 1 − 0 = 0; level = max(0, 0.25) = 0.25.
        let samples = s.evaluate_level_set().unwrap();
        assert_eq!(samples[0].value, SampleValue::Scalar(0.25));

        // Textured: B = boundary_sdf + cell shape × density (the product first); with no
        // lattice, that is the level set.
        let mut model = VolFieldModel::new(VolFieldModelType::Textured);
        let b = add(&mut model, GraphTypes::Primary, "b", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, b, "value", 0.125);
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::BoundarySdf,
            b,
        );
        let td = add(&mut model, GraphTypes::Primary, "td", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Primary, td, "value", 0.5);
        to_channel(
            &mut model,
            GraphTypes::Primary,
            GraphOutputNodeTypes::TextureDensity,
            td,
        );
        let vcs = add(&mut model, GraphTypes::Cell, "vcs", "ConstantScalar");
        set_scalar(&mut model, GraphTypes::Cell, vcs, "value", 2.0);
        to_channel(
            &mut model,
            GraphTypes::Cell,
            GraphOutputNodeTypes::CellTextureShape,
            vcs,
        );
        let s = seeded(&model, &[Point3D::ORIGIN]);
        // B = 0.125 + 2.0 × 0.5 = 1.125.
        let samples = s.evaluate_level_set().unwrap();
        assert_eq!(samples[0].value, SampleValue::Scalar(1.125));
    }

    /// Item 16 (evaluation half): what `evaluateLevelSet` does when nothing is connected to
    /// the BoundarySDF output node. Settled in the crate: the evaluation fails with code 3
    /// (no synthesis from the boundary body, which would need the geometry crates).
    /// Settled (2026-12-21, decompiled; UNCERTAIN.md item 16): Fusion wires a geometry
    /// reference into that channel (recorded in the registry); the sampling evidence is item 7's evaluation — `evaluateLevelSet_raw`
    /// evaluates the boundary field reference (recorded in the registry) per point, and
    /// that boundary field is built
    /// from the volume's boundary_sdf descriptor (the evaluation and construction recorded
    /// in the registry; the export-path builder is export-only, recorded in the registry). Open: whether Fusion fills it from the boundary body's
    /// own SDF when the output node is unconnected. Compare against Fusion with a
    /// boundary body and an unconnected BoundarySDF output node: evaluate the level set
    /// and check whether the body's SDF fills the channel. Both pins stand; the
    /// automatic-fill trigger stays OPEN.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn uncertain_boundary_sdf_source_evaluation() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let s = seeded(&model, &[Point3D::ORIGIN]);
        // Settled: with no source the crate fails with code 3.
        let err = s.evaluate_level_set().unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        // Open: what the original fills boundary_sdf with in this case.
    }
}
