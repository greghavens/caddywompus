//! Error type of the sketch layer.
//!
//! Every validation failure of a factory, setter or editing operation is reported as a
//! (message, code) pair, and the operation returns its zero value — null for factories, `false`
//! for setters, empty arrays for array returns. `SketchError` carries the failing check;
//! [`SketchError::code`] gives the API error code (which matches the reference behaviour)
//! and [`SketchError::message`] a human-readable description written for this crate.

use std::fmt;

/// The API's generic error codes, as the sketch layer reports them through `getLastError`.
///
/// The sketch classes only ever report codes 1, 2 and 3 plus the class/function-specific
/// 100/200 ranges.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum SketchErrorCode {
    /// No error.
    Ok = 0,
    /// Unexpected failure — any failure that is not one of the modelled checks.
    UnexpectedError = 1,
    /// An internal consistency check failed.
    InternalValidationError = 2,
    /// An argument was rejected — the dominant user-facing failure of the sketch layer.
    BadApiCallError = 3,
    /// The underlying object no longer exists.
    UnderlyingObjectDeletedError = 4,
    /// The operation failed.
    OperationFailed = 5,
    /// A failure specific to the class.
    ClassSpecificError = 100,
    /// A failure specific to the function.
    FunctionSpecificError = 200,
}

/// Failure of a sketch factory, setter or editing operation.
///
/// Factories return `Err` where the original returns null, setters `Err` where the original returns false.
/// The payload is the parameter name (for argument failures) or the crate's key for the
/// failing check.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SketchError {
    /// A required argument was not supplied (null), code
    /// [`SketchErrorCode::BadApiCallError`]. The payload is the parameter's API name.
    InvalidParameter(&'static str),
    /// A point argument that is a SketchPoint owned by another sketch, checked by the
    /// midpoint-style creators, code [`SketchErrorCode::BadApiCallError`]. The two-point line
    /// creator rejects the same input with an internal check instead (see
    /// [`SketchError::InternalValidation`]).
    NotOnSketch(&'static str),
    /// A name argument that is null or empty in `itemByName`, code
    /// [`SketchErrorCode::BadApiCallError`].
    InvalidName,
    /// An index at or above `count` in a collection `item`: the call returns null with code
    /// [`SketchErrorCode::BadApiCallError`] (checked for `Sketches`, `SketchCurves` and the
    /// type-filtered typed collections through the shared lookup).
    BadIndex,
    /// A setter or factory rejected an argument's value, code
    /// [`SketchErrorCode::BadApiCallError`]. The payload is the parameter's API name, or empty
    /// where the failure is not specific to one argument.
    InvalidArgument(&'static str),
    /// A text input or text input setter rejected a value, code
    /// [`SketchErrorCode::BadApiCallError`]. The payload is the rejected member's name.
    InvalidInput(&'static str),
    /// A geometry precondition failed (non-perpendicular vectors, zero length, …), code
    /// [`SketchErrorCode::BadApiCallError`].
    InvalidGeometry(&'static str),
    /// A mirror input check failed (§6.6: empty array, null mirrorLine, null entry, wrong
    /// entry type, foreign entry, unsupported/unreducible/foreign mirrorLine, mirrorLine also
    /// listed among the entities). Every check fails the whole call with code 3 and an empty
    /// result.
    MirrorInput(&'static str),
    /// A §6.5 editing-method check failed (`move`/`copy`/`scale` and the construction/
    /// centerline bulk setters): empty collection, null or non-similarity transform, null
    /// or non-finite reference point, non-positive scale factor, null entry, foreign entry,
    /// rejected entry kind (scale's `SketchText`/fixed entries), or nothing left to operate
    /// on. Every check fails the whole call with code 3 and leaves the sketch untouched.
    EditInput(&'static str),
    /// A §17 auto-constrain rejection: an input setter that rejected its value (§17.2:
    /// `datumPoint`, the four hidden strategy members, `resultOption`) or a §17.3
    /// input-validator gate (empty sketch, entity limit, invalid datum point, strategy
    /// members outside Option2). Every check fails the whole call with code 3 and a null
    /// result.
    AutoConstrainInput(&'static str),
    /// A value expression (a pattern quantity or distance, an offset distance) that cannot
    /// be evaluated: an unknown parameter, a syntax error or the wrong unit kind. Code
    /// [`SketchErrorCode::BadApiCallError`].
    InvalidExpression,
    /// A §12 rectangular-pattern input or creation check failed (an entity from another
    /// sketch, direction two before direction one, a suppression mask set too early or of
    /// the wrong length, axes that cannot be deduced). Code
    /// [`SketchErrorCode::BadApiCallError`].
    PatternInput(&'static str),
    /// An offset input or creation check failed (a curve that is not a curve of this sketch,
    /// a dimension point off the curves) or the offset could not be computed (the curves do
    /// not form a simple chain, a curve vanishes, nothing is left). Code
    /// [`SketchErrorCode::BadApiCallError`].
    OffsetInput(&'static str),
    /// A slot creator rejected its input (a width, length, radius or angle out of range, an
    /// end point missing where the other inputs do not fix it, coincident or collinear
    /// defining points). Code [`SketchErrorCode::BadApiCallError`].
    SlotInput(&'static str),
    /// An internal consistency check failed, code
    /// [`SketchErrorCode::InternalValidationError`]. The payload is the crate's key for the
    /// check.
    InternalValidation(&'static str),
    /// The sketch or an entity was deleted: code
    /// [`SketchErrorCode::UnderlyingObjectDeletedError`].
    Deleted,
}

impl SketchError {
    /// The API error code this failure maps to.
    #[must_use]
    pub fn code(&self) -> SketchErrorCode {
        match self {
            Self::InvalidParameter(_)
            | Self::NotOnSketch(_)
            | Self::InvalidName
            | Self::BadIndex
            | Self::InvalidArgument(_)
            | Self::InvalidInput(_)
            | Self::InvalidGeometry(_)
            | Self::MirrorInput(_)
            | Self::EditInput(_)
            | Self::AutoConstrainInput(_)
            | Self::InvalidExpression
            | Self::PatternInput(_)
            | Self::OffsetInput(_)
            | Self::SlotInput(_) => SketchErrorCode::BadApiCallError,
            Self::InternalValidation(_) => SketchErrorCode::InternalValidationError,
            Self::Deleted => SketchErrorCode::UnderlyingObjectDeletedError,
        }
    }

    /// A human-readable description of this failure. The wording is the crate's own; every
    /// modelled failure has one, naming the offending parameter where there is one.
    #[must_use]
    pub fn message(&self) -> &'static str {
        match self {
            Self::InvalidParameter(name) => match *name {
                "midPoint" => "required argument midPoint was not supplied",
                "secondPoint" => "required argument secondPoint was not supplied",
                "startPoint" => "required argument startPoint was not supplied",
                "endPoint" => "required argument endPoint was not supplied",
                "centerPoint" => "required argument centerPoint was not supplied",
                "controlPoints" => "required argument controlPoints was not supplied",
                "fitPoints" => "required argument fitPoints was not supplied",
                "sketchCurves" => "required argument sketchCurves was not supplied or is empty",
                "sketchLines" => "required argument sketchLines was not supplied or is empty",
                "control_points_entry" => "controlPoints holds a missing or unusable entry",
                "fit_points_entry" => "fitPoints holds a missing or unusable entry",
                "firstCurve" => "required argument firstCurve was not supplied",
                "firstCurvePoint" => "required argument firstCurvePoint was not supplied",
                "secondCurve" => "required argument secondCurve was not supplied",
                "secondCurvePoint" => "required argument secondCurvePoint was not supplied",
                "edgeCount" => "required argument edgeCount was not supplied",
                "radius" => "required argument radius was not supplied",
                "pointOne" => "required argument pointOne was not supplied",
                "pointTwo" => "required argument pointTwo was not supplied",
                "pointThree" => "required argument pointThree was not supplied",
                "cornerPoint" => "required argument cornerPoint was not supplied",
                "firstLine" => "required argument firstLine was not supplied",
                "firstLinePoint" => "required argument firstLinePoint was not supplied",
                "secondLine" => "required argument secondLine was not supplied",
                "secondLinePoint" => "required argument secondLinePoint was not supplied",
                "firstEntity" => "required argument firstEntity was not supplied",
                "firstEntityPoint" => "required argument firstEntityPoint was not supplied",
                "secondEntity" => "required argument secondEntity was not supplied",
                "secondEntityPoint" => "required argument secondEntityPoint was not supplied",
                // The §11.2 add* members' null arguments (code 3, §11.2).
                "lineOne" => "required argument lineOne was not supplied",
                "lineTwo" => "required argument lineTwo was not supplied",
                "line" => "required argument line was not supplied",
                "curve" => "required argument curve was not supplied",
                "curveOne" => "required argument curveOne was not supplied",
                "curveTwo" => "required argument curveTwo was not supplied",
                "entityOne" => "required argument entityOne was not supplied",
                "entityTwo" => "required argument entityTwo was not supplied",
                // The §12 pattern members' null arguments (§12.1 setters; code 3).
                "directionOneEntity" => "required argument directionOneEntity was not supplied",
                "directionTwoEntity" => "required argument directionTwoEntity was not supplied",
                "quantityOne" => "required argument quantityOne was not supplied",
                "quantityTwo" => "required argument quantityTwo was not supplied",
                "distanceOne" => "required argument distanceOne was not supplied",
                "distanceTwo" => "required argument distanceTwo was not supplied",
                // The offset members' null curves array and null offset.
                "curves" => "required argument curves was not supplied",
                "offset" => "required argument offset was not supplied",
                "entity" => "required argument entity was not supplied",
                _ => "a required argument was not supplied",
            },
            Self::NotOnSketch(name) => match *name {
                "midPoint" => "midPoint belongs to a different sketch",
                "secondPoint" => "secondPoint belongs to a different sketch",
                "startPoint" => "startPoint belongs to a different sketch",
                "endPoint" => "endPoint belongs to a different sketch",
                "centerPoint" => "centerPoint belongs to a different sketch",
                // The blend creators' curve checks and the polygon point checks.
                "firstCurve" => "firstCurve belongs to a different sketch",
                "secondCurve" => "secondCurve belongs to a different sketch",
                "pointOne" => "pointOne belongs to a different sketch",
                "pointTwo" => "pointTwo belongs to a different sketch",
                // The §6.4 projection/inclusion/intersection batches' foreign-entry check
                // (the batch entries are the `entities` parameter).
                "entities" => "an entry of entities belongs to a different sketch",
                _ => "the point belongs to a different sketch",
            },
            Self::InvalidName => "the name is missing or empty",
            Self::BadIndex => "the index is out of range",
            Self::InvalidArgument(name) => match *name {
                "centerPoint" => "centerPoint has an unacceptable value",
                "radius" => "radius has an unacceptable value",
                "normal" => "normal has an unacceptable value",
                "angle" => "angle has an unacceptable value",
                "fullFilename" => "the file name is empty",
                // The §8 curve creators' argument checks: ellipse-arc axes and sweep,
                // endpoints, conic rho and apex, control-point-spline degree.
                "majorAxis" => "majorAxis has an unacceptable value",
                "minorAxis" => "minorAxis has an unacceptable value",
                "sweepAngle" => "sweepAngle has an unacceptable value",
                "startPoint" => "startPoint has an unacceptable value",
                "endPoint" => "endPoint has an unacceptable value",
                "apexPoint" => "apexPoint has an unacceptable value",
                "degree" => "degree has an unacceptable value",
                "rhoValue" => "rhoValue must lie strictly between 0 and 1",
                // The tangent-circle creators' missing arguments.
                "tangentOne" => "tangentOne is missing or has an unacceptable value",
                "tangentTwo" => "tangentTwo is missing or has an unacceptable value",
                "tangentThree" => "tangentThree is missing or has an unacceptable value",
                "hintPoint" => "hintPoint is missing or has an unacceptable value",
                // The §11.2 constraint creators' null arguments and kind gates (code 3).
                "value" => "value is missing or has an unacceptable value",
                "quantity" => "the quantity must round to at least one instance",
                "input" => "input was not supplied",
                "lineOne" => "lineOne is missing or has an unacceptable value",
                "lineTwo" => "lineTwo is missing or has an unacceptable value",
                "line" => "line is missing or has an unacceptable value",
                "curve" => "curve is missing or has an unacceptable value",
                "entityOne" => "entityOne is missing or has an unacceptable value",
                "entityTwo" => "entityTwo is missing or has an unacceptable value",
                "point" => "point is missing or has an unacceptable value",
                "sketchEntity" => "sketchEntity is missing or has an unacceptable value",
                // The circle and rectangle creators' point arguments.
                "pointOne" => "pointOne has an unacceptable value",
                "pointTwo" => "pointTwo has an unacceptable value",
                "pointThree" => "pointThree has an unacceptable value",
                // The fixed-spline NURBS check.
                "nurbsCurve" => "nurbsCurve is missing or is not a valid NURBS curve",
                // The §12 pattern setters' value rejections (§12.1: quantity below 1,
                // wrong-length suppression mask).
                "quantityOne" => "quantityOne has an unacceptable value",
                "quantityTwo" => "quantityTwo has an unacceptable value",
                "distanceOne" => "distanceOne has an unacceptable value",
                "distanceTwo" => "distanceTwo has an unacceptable value",
                "isSuppressed" => "isSuppressed has an unacceptable value",
                // The offset input's distance: exactly zero is refused when it is set.
                "offset distance" => "invalid argument offset distance",
                // The retired GeometricConstraints.addOffset's null curves and basePoint.
                "curves" => "curves has an unacceptable value",
                "basePoint" => "basePoint has an unacceptable value",
                "entities" => "entities has an unacceptable value",
                // The spun-profile input setters: a missing axis, an edge axis that is not
                // straight, an empty entities array, a tolerance below the limit (written
                // in fixed-point with six decimals).
                "spun_axis" => "the axis is not a usable axis",
                "spun_axis_not_linear" => {
                    "the axis is not a usable axis: an edge that is not straight cannot serve as one"
                }
                "spun_entities" => "no usable entities were given",
                "spun_tolerance" => "the tolerance may not be less than 0.000001.",
                // The §10.1 value setter's driven-dimension rejection (a driven dimension is
                // read-only).
                "dimensionValue" => "dimensionValue has an unacceptable value",
                // The empty name: a rejection that names no single argument (the
                // center/start/sweep arc creator's null arguments, every failure arm of the
                // ellipse creator).
                _ => "an argument has an unacceptable value",
            },
            Self::InvalidInput(name) => match *name {
                "svg_not_found" => "the SVG file was not found",
                "svg_unreadable" => "the SVG file could not be read as XML",
                "svg_invalid" => "the file is not a valid SVG file",
                "svg_number" => "a number in the SVG file could not be read",
                "formattedText" => "the text input's formattedText is not valid",
                "height" => "the text input's height is not valid",
                "position" => "the text input's position is not valid",
                "expression" => "the text input's expression is not valid",
                "angle" => "the text input's angle is not valid",
                "text" => "the text input's text is not valid",
                "fontName" => "the text input's font name is not valid",
                "textStyle" => "the text input's text style is not valid",
                _ => "a text input value is not valid",
            },
            Self::InvalidGeometry(ctx) => match *ctx {
                "not_perpendicular" => "the vectors are not perpendicular",
                "zero_length" => "a vector has zero length",
                // The center/start/end arc creator's point-set and normal validation.
                "arc_points" => "the points do not define an arc",
                "arc_normal_zero" => "the normal has zero length",
                "arc_normal_line" => {
                    "the normal must be perpendicular to the line through the points"
                }
                "arc_normal_plane" => "the normal must be perpendicular to the plane of the points",
                // The §8 creators' geometry preconditions.
                "chamfer_same_sketch" => "both chamfer lines must belong to the same sketch",
                "point_on_first_line" => "the point given for the first line is not usable",
                "point_on_second_line" => "the point given for the second line is not usable",
                "chamfer_distance_range" => "the chamfer distance is outside the allowed range",
                "chamfer_angle_range" => "the chamfer angle is outside the allowed range",
                "invalid_input_points" => "the input points are not usable",
                "control_point_not_on_same_sketch" => {
                    "a control point belongs to a different sketch"
                }
                "fillet_failed" => "the fillet could not be computed",
                "blend_failed" => "the blend curve could not be computed",
                "blend_curves_must_differ" => "firstCurve and secondCurve are the same curve",
                "first_curve_not_open" => "firstCurve is closed; an open curve is required",
                "second_curve_not_open" => "secondCurve is closed; an open curve is required",
                "fit_points_length" => "at least two fit points are required",
                // The polygon duplicate-constraint failure: the same polygon
                // constraint is already present.
                "polygon_duplicate_constraint" => {
                    "the polygon could not be constrained: an identical polygon constraint already exists"
                }
                "center_point_not_on_plane" => "centerPoint does not lie in the sketch plane",
                "point_one_not_on_plane" => "pointOne does not lie in the sketch plane",
                "point_two_not_on_plane" => "pointTwo does not lie in the sketch plane",
                // The retired GeometricConstraints.addOffset's basePoint check.
                "base_point_not_on_curve" => "basePoint does not lie on any of the curves",
                // The setAsMultiLine point rejections, checked in this order.
                "text_corner_position" => "the text box corner point is not usable",
                "text_diagonal_position" => "the text box diagonal point is not usable",
                "text_point_off_plane" => "a text box point must lie on the sketch plane",
                "text_path_not_in_sketch" => "the text path is not a curve of this sketch",
                "shared_point_glyph_stale" => {
                    "the glyph's point is no longer shared by both of its curves"
                }
                // A projected spline or conic that crosses itself.
                "project_self_intersecting" => {
                    "projecting this curve would create a degenerate segment"
                }
                // The §10 dimension creators' and setters' sketch-side failures.
                "dimension_over_constrained" => {
                    "the sketch would be over-constrained: another driving dimension already controls this geometry"
                }
                "dimension_duplicate" => {
                    "the dimension duplicates an existing driving dimension on the same geometry"
                }
                "dimension_same_entity" => {
                    "the selected geometry is invalid: the same entity is given twice"
                }
                "dimension_unsolvable" => "the dimension cannot be measured on this geometry",
                "driven_dimension_read_only" => {
                    "a driven dimension is read-only; make it driving to change its value"
                }
                "degenerate_dimension_curve" => "the dimensioned curve has no usable length",
                "not_parallel" => "the two lines must be parallel",
                "entity_two_unsupported" => "entityTwo has an unsupported geometry kind",
                "entity_one_unsupported" => "entityOne is of an unsupported kind",
                "entity_two_circle" => "entityTwo must be a circle or an arc",
                // The §12 pattern resource and range limits.
                "pattern_out_of_range" => "a pattern copy would leave the finite coordinate range",
                // Solving a new constraint or a driven dimension value.
                "constraint_conflict" => {
                    "failed to create the constraint: the sketch cannot satisfy it together with its existing constraints and driving dimensions"
                }
                "contact_unsupported" => {
                    "these curves cannot be brought together: a line, circle, arc or control-point spline has to give way"
                }
                "smooth_needs_joint" => "the two curves must share an end point",
                "dimension_conflict" => {
                    "the dimension value cannot be reached together with the sketch's constraints and other driving dimensions"
                }
                "dimension_not_drivable" => "this dimension cannot be driven to a new value",
                "kind_mismatch" => "the two curves must both be lines or both be circles or arcs",
                // Trimming.
                "trim_not_available" => {
                    "trim is not available here: the segment point lies on an intersection"
                }
                "trim_failed" => "the trimmed curve could not be built",
                // Detaching a point from a curve.
                "point_not_shared" => "the point is not shared, so there is nothing to detach",
                "detach_projected_point" => "a projected point cannot be detached",
                "detach_curve" => "the curve to detach is missing or not usable",
                "curve_does_not_use_point" => "the curve does not use the point",
                _ => "the geometry is not usable",
            },
            Self::MirrorInput(cond) => match *cond {
                "empty_input" => "sketchEntities is empty",
                "null_mirror_line" => "mirrorLine was not supplied",
                "null_entry" => "sketchEntities holds a null entry",
                "not_point_or_curve" => {
                    "sketchEntities may hold only sketch points and sketch curves"
                }
                "foreign_entry" => "an entry of sketchEntities belongs to a different sketch",
                "unsupported_mirror_line" => {
                    "mirrorLine must be a sketch line, a straight B-Rep edge, a planar B-Rep face, a construction axis or a construction plane"
                }
                "unreducible_mirror_line" => "mirrorLine does not project to a line in this sketch",
                "foreign_mirror_line" => "the mirrorLine sketch line belongs to a different sketch",
                "mirror_line_in_entities" => "mirrorLine is also listed in sketchEntities",
                "degenerate_mirror" => "the mirrored geometry is not usable",
                _ => "the mirror input is not usable",
            },
            Self::EditInput(cond) => match *cond {
                // The same check shapes as the §6.6 mirror checks, with the same messages.
                "empty_entities" => "sketchEntities is empty",
                "null_entry" => "sketchEntities holds a null entry",
                "foreign_entry" => "an entry of sketchEntities belongs to a different sketch",
                // The move, copy and scale rejections.
                "null_transform" => "transform was not supplied",
                "non_similarity_transform" => {
                    "invalid transform, only uniform scaling is supported"
                }
                "null_reference_point" => "referencePoint was not supplied",
                "nonpositive_scale_factor" => "scale factor cannot be zero or negative",
                "text_entry" => "sketchEntities cannot contain a SketchText",
                "fixed_entry" => "sketchEntities cannot contain a fixed entity",
                "nothing_left" => "no entities available in sketchEntities",
                "degenerate_transform" => "transform produces degenerate geometry",
                "blocked_by_fixed" => "the edit would move a fixed entity",
                "attached_curve_conflict" => "a curve attached to a moved point cannot follow it",
                // The retired Sketch.offset's null arguments.
                "bad_curves" => "curves was not supplied",
                "bad_direction_point" => "directionPoint was not supplied",
                _ => "the edit input is not usable",
            },
            Self::AutoConstrainInput(cond) => match *cond {
                // The input setters.
                "datum_point" => {
                    "the datum point is not usable or is not a point of the input's sketch"
                }
                "api_unavailable" => "this member cannot be used at present",
                "dimensionStrategy" => "the dimension strategy value is out of range",
                "interLoopDimensionStrategy" => {
                    "the inter-loop dimension strategy value is out of range"
                }
                "symmetricDimensionStrategy" => {
                    "the symmetric dimension strategy value is out of range"
                }
                "linearDiameterDimensionPreference" => {
                    "the linear diameter dimension preference value is out of range"
                }
                "resultOption" => "the result option value is out of range",
                // The input validator.
                "sketch_3d" => "auto-constrain cannot run on a 3D sketch",
                "empty_sketch" => "auto-constrain cannot run on an empty sketch",
                "fully_constrained" => "auto-constrain cannot run on a fully constrained sketch",
                "entity_limit" => "the sketch has too many entities for auto-constrain",
                "recipe_requires_option2" => {
                    "dimensionStrategy, interLoopDimensionStrategy, symmetricDimensionStrategy and linearDiameterDimensionPreference work only with Option2: reset them to their defaults or choose Option2"
                }
                _ => "an argument has an unacceptable value",
            },
            Self::InvalidExpression => "the expression cannot be evaluated",
            Self::PatternInput(cond) => match *cond {
                "entity_not_in_sketch" => "an entity does not belong to this sketch",
                "invalid_entity" => "the value holds a missing or unusable entity",
                "direction_one_not_set" => "direction one must be set before direction two",
                "quantity_one_not_set" => "quantity one must be set first",
                "quantity_two_not_set" => "quantity two must be set first",
                "suppression_length" => {
                    "the value must have one entry less than quantity one times quantity two"
                }
                "cannot_deduce_axes" => {
                    "the pattern axes cannot be found from the direction entities"
                }
                _ => "the pattern input is not usable",
            },
            Self::OffsetInput(cond) => match *cond {
                "invalid_curve" => "invalid curve in curves",
                "curve_not_in_sketch" => "curve not in this sketch",
                "dimension_point_not_on_curve" => "dimension point not on a curve",
                "creation_failed" => "failed to create constraint: offset creation failed",
                "could_not_offset" => "failed to create constraint: could not offset curves",
                "no_geometry" => {
                    "failed to create constraint: the sketch offset created no geometry"
                }
                "not_simple_chain" => {
                    "failed to create constraint: offset profile must be a simple (possibly closed) chain of curves"
                }
                _ => "the offset input is not usable",
            },
            Self::SlotInput(cond) => match *cond {
                "startPoint" => "the slot needs a start point",
                "centerPoint" => "the slot needs a center point",
                "endPoint" => "the slot needs an end point unless its length and angle are given",
                "width" => "the slot needs a width",
                "width_not_positive" => "the slot width must be greater than zero",
                "length_not_positive" => "the slot length must be greater than zero",
                "half_length_not_positive" => "the slot half length must be greater than zero",
                "radius_not_positive" => "the slot radius must be greater than zero",
                "angle_out_of_range" => {
                    "the slot angle must lie strictly between zero and the limit"
                }
                "start_not_on_sketch" => "the slot start point is not on this sketch",
                "end_not_on_sketch" => "the slot end point is not on this sketch",
                "center_not_on_sketch" => "the slot center point is not on this sketch",
                "creation_failed" => "the slot could not be created",
                "center_start_coincident_radius" => {
                    "the slot center and start points must differ when a radius is given"
                }
                "center_start_coincident_angle" => {
                    "the slot center and start points must differ when an angle is given"
                }
                "center_start_coincident" => "the slot center and start points must differ",
                "center_end_coincident" => "the slot center and end points must differ",
                "start_end_coincident" => "the slot start and end points must differ",
                "end_on_start_ray" => {
                    "the slot end point lies on the ray from the center through the start point"
                }
                "base_arc_degenerate" => "the slot's centre arc has no radius",
                "width_too_wide" => "the slot width must be less than twice the centre arc radius",
                "collinear" => "the slot center, start and end points lie on one line",
                "endPointRequired" => "the slot needs an end point",
                "pointOnArc" => "the slot needs a point on its arc",
                "start_on_arc_coincident" => "the slot start point and point on arc must differ",
                "end_on_arc_coincident" => "the slot end point and point on arc must differ",
                "three_points_collinear" => {
                    "the slot start point, end point and point on arc lie on one line"
                }
                "invalid_arc" => "the three slot points do not define an arc",
                _ => "the slot input is not usable",
            },
            Self::InternalValidation(cond) => match *cond {
                "tangent_not_line" => {
                    "internal check failed: a tangent argument is not a sketch line"
                }
                "circle_not_computed" => "internal check failed: the circle could not be computed",
                "circle" => "internal check failed: the three points do not define a circle",
                "state_entry" => "internal check failed: an entry is not a curve of this sketch",
                "project_nothing" => "internal check failed: the projection produced no geometry",
                "transform_not_rigid" => {
                    "internal check failed: the sketch transform must be a rigid, unscaled transform"
                }
                "detach_point" => {
                    "internal check failed: the point is not a sketch point of this sketch"
                }
                "detach_not_a_curve" => {
                    "internal check failed: the entity to detach is not a sketch curve"
                }
                "intersections_curve" => {
                    "internal check failed: the curve is not a sketch curve of this sketch"
                }
                "intersections_candidate" => {
                    "internal check failed: an intersection candidate is not a sketch curve of this sketch"
                }
                "intersections_no_curves" => {
                    "internal check failed: there are no curves to intersect with"
                }
                "curve_role_point" => "internal check failed: the curve has no point in that role",
                // The retired Sketch.offset's internal checks: an entry that is
                // not a curve of this sketch, a line along the sketch normal.
                "offset_entry" => "internal check failed: an entry is not a curve of this sketch",
                "offset_direction_undefined" => {
                    "internal check failed: a line along the sketch normal has no offset side"
                }
                // A SketchPoint argument owned by another sketch, for the creators that
                // report it as an internal check (code 2).
                "start_point_foreign" => {
                    "internal check failed: startPoint belongs to a different sketch"
                }
                "end_point_foreign" => {
                    "internal check failed: endPoint belongs to a different sketch"
                }
                "center_point_foreign" => {
                    "internal check failed: centerPoint belongs to a different sketch"
                }
                "point_one_foreign" => {
                    "internal check failed: pointOne belongs to a different sketch"
                }
                "point_two_foreign" => {
                    "internal check failed: pointTwo belongs to a different sketch"
                }
                "corner_point_foreign" => {
                    "internal check failed: cornerPoint belongs to a different sketch"
                }
                "fit_point_foreign" => {
                    "internal check failed: a fit point belongs to a different sketch"
                }
                "point_foreign" => "internal check failed: a point belongs to a different sketch",
                // A SketchPoint handle that does not name a live point of this sketch (a
                // deleted id or a non-point entity).
                "mid_point_unresolved" => {
                    "internal check failed: midPoint does not name a point of this sketch"
                }
                "second_point_unresolved" => {
                    "internal check failed: secondPoint does not name a point of this sketch"
                }
                "start_point_unresolved" => {
                    "internal check failed: startPoint does not name a point of this sketch"
                }
                "end_point_unresolved" => {
                    "internal check failed: endPoint does not name a point of this sketch"
                }
                "center_point_unresolved" => {
                    "internal check failed: centerPoint does not name a point of this sketch"
                }
                "point_unresolved" => {
                    "internal check failed: a point argument does not name a point of this sketch"
                }
                // The retired Sketch.offset's empty-chain check.
                "empty_curve_chain" => "internal check failed: the ordered curve chain is empty",
                "pattern_out_of_memory" => {
                    "internal check failed: there is not enough memory for a pattern this large"
                }
                "polygon_out_of_memory" => {
                    "internal check failed: there is not enough memory for a polygon with this many edges"
                }
                // SketchTexts.add produced no text: an input from createInput2/createInput3
                // without a setAs* definition, or a multi-line box of zero width or height.
                "text_not_created" => "internal check failed: no text was created",
                // The §10.2 dimension creators' argument conversions (code 2).
                "pointOne" => {
                    "internal check failed: pointOne is not a sketch point of this sketch"
                }
                "pointTwo" => {
                    "internal check failed: pointTwo is not a sketch point of this sketch"
                }
                "centerLine" => {
                    "internal check failed: centerLine is not a sketch line of this sketch"
                }
                "entity" => {
                    "internal check failed: entity is not a sketch circle or arc of this sketch"
                }
                "ellipse" => {
                    "internal check failed: ellipse is not a sketch ellipse of this sketch"
                }
                "circleOne" => {
                    "internal check failed: circleOne is not a sketch circle or arc of this sketch"
                }
                "circleTwo" => {
                    "internal check failed: circleTwo is not a sketch circle or arc of this sketch"
                }
                // The tangent-distance creator's tangent-point search: a point at the
                // circle's centre or on it, coincident centres, or entities off the
                // circle's plane.
                "tangent_point_search" => {
                    "internal check failed: no tangent point can be found for these entities"
                }
                // The §11.2 constraint creators' argument conversions: an entity that no
                // longer exists or is of the wrong family for a typed parameter.
                "lineOne" => "internal check failed: lineOne is not a sketch line of this sketch",
                "lineTwo" => "internal check failed: lineTwo is not a sketch line of this sketch",
                "line" => "internal check failed: line is not a sketch line of this sketch",
                "curve" => "internal check failed: curve is not a sketch curve of this sketch",
                "curveOne" => {
                    "internal check failed: curveOne is not a sketch curve of this sketch"
                }
                "curveTwo" => {
                    "internal check failed: curveTwo is not a sketch curve of this sketch"
                }
                "entityOne" => "internal check failed: entityOne is not an entity of this sketch",
                "entityTwo" => "internal check failed: entityTwo is not an entity of this sketch",
                "point" => "internal check failed: point is not a sketch point of this sketch",
                "sketchEntity" => {
                    "internal check failed: sketchEntity is not an entity of this sketch"
                }
                // A control-point spline request with too few points to compute a curve.
                "spline_not_computed" => "internal check failed: the spline could not be computed",
                _ => "internal check failed",
            },
            Self::Deleted => "the object has been deleted",
        }
    }
}

impl fmt::Display for SketchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} (code {})", self.message(), self.code() as i32)
    }
}

impl std::error::Error for SketchError {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_match_the_call_sites() {
        assert_eq!(
            SketchError::InvalidParameter("midPoint").code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::NotOnSketch("midPoint").code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::BadIndex.code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::InvalidName.code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::MirrorInput("null_entry").code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::InternalValidation("empty_curve_chain").code(),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            SketchError::InternalValidation("start_point_foreign").code(),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            SketchError::Deleted.code(),
            SketchErrorCode::UnderlyingObjectDeletedError
        );
    }

    #[test]
    fn messages_name_the_failing_check() {
        assert_eq!(
            SketchError::InvalidParameter("midPoint").message(),
            "required argument midPoint was not supplied"
        );
        assert_eq!(
            SketchError::NotOnSketch("secondPoint").message(),
            "secondPoint belongs to a different sketch"
        );
        assert_eq!(
            SketchError::InternalValidation("empty_curve_chain").message(),
            "internal check failed: the ordered curve chain is empty"
        );
        // The two-point line creator's foreign-point check.
        assert_eq!(
            SketchError::InternalValidation("start_point_foreign").message(),
            "internal check failed: startPoint belongs to a different sketch"
        );
        // The out-of-range lookup and the name check have their own messages.
        assert_eq!(SketchError::BadIndex.message(), "the index is out of range");
        assert_eq!(
            SketchError::InvalidName.message(),
            "the name is missing or empty"
        );
        // The mirror checks have their own messages; the null-axis message is specific to
        // mirrorLine, not the layer-wide null-argument pattern.
        assert_eq!(
            SketchError::MirrorInput("null_mirror_line").message(),
            "mirrorLine was not supplied"
        );
        assert_eq!(
            SketchError::MirrorInput("null_entry").message(),
            "sketchEntities holds a null entry"
        );
        assert_eq!(
            SketchError::MirrorInput("empty_input").message(),
            "sketchEntities is empty"
        );
    }

    #[test]
    fn display_prints_the_message_not_the_debug_form() {
        assert_eq!(
            SketchError::NotOnSketch("centerPoint").to_string(),
            "centerPoint belongs to a different sketch (code 3)"
        );
        assert_eq!(
            SketchError::BadIndex.to_string(),
            "the index is out of range (code 3)"
        );
        assert_eq!(
            SketchError::MirrorInput("null_entry").to_string(),
            "sketchEntities holds a null entry (code 3)"
        );
    }
}
