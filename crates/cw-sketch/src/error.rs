//! Error type of the sketch layer.
//!
//! The XLayer API wraps every validation failure as `Xl::Exception(file, line, message, code)`;
//! the `*_raw` member catches it, logs the message and code (code 1 for any other C++ exception)
//! and returns its zero value — null for factories, `false` for setters, empty arrays for array
//! returns. `SketchError` reproduces the (message, code) pairs; [`SketchError::code`] gives the
//! Fusion error code and [`SketchError::message`] the exact logged string.

use std::fmt;

/// Fusion's generic error codes, as the sketch layer reports them through `getLastError`.
///
/// The sketch classes only ever throw codes 1, 2 and 3 plus the class/function-specific
/// 100/200 ranges.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum SketchErrorCode {
    /// No error.
    Ok = 0,
    /// Unexpected failure — the code logged for any non-`Xl::Exception` C++ exception.
    UnexpectedError = 1,
    /// An internal assertion failed; message starts with `InternalValidationError : `.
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
/// Factories return `Err` where Fusion returns null, setters `Err` where Fusion returns false.
/// The payload is the parameter/condition name the call site interpolates into its message.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SketchError {
    /// A null pointer argument: message `"Invalid parameter <name>"`, code
    /// [`SketchErrorCode::BadApiCallError`]. The name is the parameter's API name.
    InvalidParameter(&'static str),
    /// A point argument that is a SketchPoint owned by another sketch, checked by the
    /// midpoint-style creators: message `"<name> is not on this sketch"`, code
    /// [`SketchErrorCode::BadApiCallError`]. The two-point line creator rejects the same
    /// input with an internal check instead (see [`SketchError::InternalValidation`]).
    NotOnSketch(&'static str),
    /// A name argument that is null or empty in `itemByName`: message
    /// `"invalid argument name"`, code [`SketchErrorCode::BadApiCallError`].
    InvalidName,
    /// An index at or above `count` in a collection `item`: the call returns null and records
    /// message `"Bad index parameter"`, code [`SketchErrorCode::BadApiCallError`] (verified for
    /// `Sketches`, `SketchCurves` and the type-filtered typed collections through the shared
    /// lookup).
    BadIndex,
    /// A setter rejected its value: message `"invalid argument <name>"` (the dominant spelling;
    /// the 72-site variant is the bare `"invalid argument value"`), code
    /// [`SketchErrorCode::BadApiCallError`].
    InvalidArgument(&'static str),
    /// A geometry precondition failed (non-perpendicular vectors, zero length, …): message varies
    /// per call site, code [`SketchErrorCode::BadApiCallError`].
    InvalidGeometry(&'static str),
    /// A mirror input check failed (§6.6: empty array, null mirrorLine, null entry, wrong
    /// entry type, foreign entry, unsupported/unreducible/foreign mirrorLine, mirrorLine also
    /// listed among the entities). Every check fails the whole call with code 3 and an empty
    /// result; each check's message is the verified verbatim string from its decompiled call
    /// site (X14:28575–:28853).
    MirrorInput(&'static str),
    /// A §6.5 editing-method check failed (`move`/`copy`/`scale` and the construction/
    /// centerline bulk setters): empty collection, null or non-similarity transform, null
    /// or non-finite reference point, non-positive scale factor, null entry, foreign entry,
    /// rejected entry kind (scale's `SketchText`/fixed entries), or nothing left to operate
    /// on. Every check fails the whole call with code 3 and leaves the sketch untouched.
    /// The mirror-verified strings are reused where the check is the same shape as a §6.6
    /// mirror check; the rest follow the dominant spelling and are registered in
    /// `UNCERTAIN.md`.
    EditInput(&'static str),
    /// A §17 auto-constrain rejection: an input setter that rejected its value (§17.2:
    /// `datumPoint`, the four hidden strategy members, `resultOption`) or a §17.3
    /// input-validator gate (empty sketch, entity limit, invalid datum point, strategy
    /// members outside Option2). Every check fails the whole call with code 3 and a null
    /// result; the message spellings follow the dominant patterns and are registered in
    /// `UNCERTAIN.md` (items 80-81).
    AutoConstrainInput(&'static str),
    /// An internal check failed: message `"InternalValidationError : <cond>"`, code
    /// [`SketchErrorCode::InternalValidationError`]. The condition string is reproduced verbatim
    /// from the decompiled call sites where the crate models that check; conditions the crate
    /// models without a verified literal are registered in `UNCERTAIN.md`.
    InternalValidation(&'static str),
    /// The sketch or an entity was deleted: code
    /// [`SketchErrorCode::UnderlyingObjectDeletedError`].
    Deleted,
}

impl SketchError {
    /// The Fusion error code this failure maps to.
    #[must_use]
    pub fn code(&self) -> SketchErrorCode {
        match self {
            Self::InvalidParameter(_)
            | Self::NotOnSketch(_)
            | Self::InvalidName
            | Self::BadIndex
            | Self::InvalidArgument(_)
            | Self::InvalidGeometry(_)
            | Self::MirrorInput(_)
            | Self::EditInput(_)
            | Self::AutoConstrainInput(_) => SketchErrorCode::BadApiCallError,
            Self::InternalValidation(_) => SketchErrorCode::InternalValidationError,
            Self::Deleted => SketchErrorCode::UnderlyingObjectDeletedError,
        }
    }

    /// The exact message Fusion logs for this failure. Every modelled failure has a logged
    /// message; the interpolations follow the call sites (parameter names and internal
    /// condition strings).
    #[must_use]
    pub fn message(&self) -> &'static str {
        match self {
            // The call sites interpolate the parameter name; the logged string is
            // "Invalid parameter <name>".
            Self::InvalidParameter(name) => match *name {
                "midPoint" => "Invalid parameter midPoint",
                "secondPoint" => "Invalid parameter secondPoint",
                "startPoint" => "Invalid parameter startPoint",
                "endPoint" => "Invalid parameter endPoint",
                "centerPoint" => "Invalid parameter centerPoint",
                // The §8 creators' null-argument strings (verified verbatim at the throw
                // sites quoted per creator in `creators.rs`).
                "controlPoints" => "Invalid parameter controlPoints",
                "fitPoints" => "Invalid parameter fitPoints",
                "in controlPoints" => "Invalid parameter in controlPoints",
                "in fitPoints" => "Invalid parameter in fitPoints",
                "firstCurve" => "Invalid parameter firstCurve",
                "firstCurvePoint" => "Invalid parameter firstCurvePoint",
                "secondCurve" => "Invalid parameter secondCurve",
                "secondCurvePoint" => "Invalid parameter secondCurvePoint",
                "edgeCount" => "Invalid parameter edgeCount",
                "radius" => "Invalid parameter radius",
                "pointOne" => "Invalid parameter pointOne",
                "pointTwo" => "Invalid parameter pointTwo",
                "pointThree" => "Invalid parameter pointThree",
                "cornerPoint" => "Invalid parameter cornerPoint",
                "firstLine" => "Invalid parameter firstLine",
                "firstLinePoint" => "Invalid parameter firstLinePoint",
                "secondLine" => "Invalid parameter secondLine",
                "secondLinePoint" => "Invalid parameter secondLinePoint",
                "firstEntity" => "Invalid parameter firstEntity",
                "firstEntityPoint" => "Invalid parameter firstEntityPoint",
                "secondEntity" => "Invalid parameter secondEntity",
                "secondEntityPoint" => "Invalid parameter secondEntityPoint",
                // The §11.2 add* members' null-argument names. The null rejection's code 3 is
                // verified (§11.2); the message follows the same "Invalid parameter <name>"
                // interpolation pattern verified at the §8 throw sites.
                "lineOne" => "Invalid parameter lineOne",
                "lineTwo" => "Invalid parameter lineTwo",
                "line" => "Invalid parameter line",
                "curve" => "Invalid parameter curve",
                "curveOne" => "Invalid parameter curveOne",
                "curveTwo" => "Invalid parameter curveTwo",
                "entityOne" => "Invalid parameter entityOne",
                "entityTwo" => "Invalid parameter entityTwo",
                // The §12 pattern members' null names (§12.1 setters). The code-3 rejections
                // are verified (§12.1, §22.3, §22.4); the message strings follow the same
                // interpolation pattern (UNCERTAIN item 26: the verbatim strings are
                // unconfirmed).
                "directionOneEntity" => "Invalid parameter directionOneEntity",
                "directionTwoEntity" => "Invalid parameter directionTwoEntity",
                "quantityOne" => "Invalid parameter quantityOne",
                "quantityTwo" => "Invalid parameter quantityTwo",
                "distanceOne" => "Invalid parameter distanceOne",
                "distanceTwo" => "Invalid parameter distanceTwo",
                // The §13 offset input members' null names (§13.1, §13.3: a null curves
                // array and a null offset both fail code 3). The code-3 rejections are
                // verified; the message strings follow the same interpolation pattern
                // (UNCERTAIN item 34: the verbatim strings are unconfirmed).
                "curves" => "Invalid parameter curves",
                "offset" => "Invalid parameter offset",
                // The §16.1 spun-profile axis setter's null rejection (the constructor
                // runs the setters). The code-3 rejection is verified; the message
                // follows the same interpolation pattern (UNCERTAIN item 77).
                "axis" => "Invalid parameter axis",
                _ => "Invalid parameter",
            },
            Self::NotOnSketch(name) => match *name {
                "midPoint" => "midPoint is not on this sketch",
                "secondPoint" => "secondPoint is not on this sketch",
                "startPoint" => "startPoint is not on this sketch",
                "endPoint" => "endPoint is not on this sketch",
                "centerPoint" => "centerPoint is not on this sketch",
                // The blend creators' curve checks (X14:92346/:92357) and the polygon
                // point checks (X14:106582/:106610, :107026).
                "firstCurve" => "firstCurve is not on this sketch",
                "secondCurve" => "secondCurve is not on this sketch",
                "pointOne" => "pointOne is not on this sketch",
                "pointTwo" => "pointTwo is not on this sketch",
                // The §6.4 projection/inclusion/intersection batches' foreign-entry
                // check (the batch entries are the `entities` parameter).
                "entities" => "entities is not on this sketch",
                _ => "point is not on this sketch",
            },
            Self::InvalidName => "invalid argument name",
            Self::BadIndex => "Bad index parameter",
            Self::InvalidArgument(name) => match *name {
                // Verified verbatim at X14:46541 (circle centre) and :46548 (radius); the
                // ellipse-arc creators log the same string for a null centre point
                // (X14:84155/:84497 via the shared extractor).
                "centerPoint" => "invalid argument centerPoint",
                "radius" => "invalid argument radius",
                "normal" => "invalid argument normal",
                "angle" => "invalid argument angle",
                // The §8 curve creators' argument strings, verified verbatim at the throw
                // sites quoted per creator in `creators.rs`: ellipse-arc axes and sweep
                // (X14:84155/:84158/:84200, :84488 region), endpoints (:84530/:84542/
                // :84553), conic rho (X14:52255) and apex (the shared extractor builds
                // "invalid argument <name>"), control-point-spline degree (X14:56669
                // region).
                "majorAxis" => "invalid argument majorAxis",
                "minorAxis" => "invalid argument minorAxis",
                "sweepAngle" => "invalid argument sweepAngle",
                "startPoint" => "invalid argument startPoint",
                "endPoint" => "invalid argument endPoint",
                "apexPoint" => "invalid argument apexPoint",
                "degree" => "invalid argument degree",
                "rhoValue" => "invalid argument rhoValue",
                // The circle creators' null arguments (verified verbatim at
                // X14:46932/:46940/:46948 for three points and :47884/:47892 for two).
                "pointOne" => "invalid argument pointOne",
                "pointTwo" => "invalid argument pointTwo",
                "pointThree" => "invalid argument pointThree",
                // The fixed-spline NURBS check logs a CAPITAL-I string, unlike the
                // dominant lowercase spelling (X14:96540; the retired fitted-spline
                // route logs the same string at X14:92940).
                "nurbsCurve" => "Invalid argument nurbsCurve",
                // The §12 pattern setters' value rejections (§12.1: quantity below 1,
                // wrong-length suppression mask; §22.4, §22.6). The code-3 rejections are
                // verified; the message strings follow the dominant "invalid argument <name>"
                // spelling (UNCERTAIN item 26: the verbatim strings are unconfirmed).
                "quantityOne" => "invalid argument quantityOne",
                "quantityTwo" => "invalid argument quantityTwo",
                "distanceOne" => "invalid argument distanceOne",
                "distanceTwo" => "invalid argument distanceTwo",
                "isSuppressed" => "invalid argument isSuppressed",
                // The §13 offset apply-time rejections (§13.3): an offset that cannot be
                // evaluated as a length, and a dimensionPoint not on any input curve. The
                // code-3 rejections are verified; the message strings follow the dominant
                // "invalid argument <name>" spelling (UNCERTAIN item 34).
                "offset" => "invalid argument offset",
                "dimensionPoint" => "invalid argument dimensionPoint",
                // The retired GeometricConstraints.addOffset's null-argument strings,
                // verified verbatim at X13:67525 ("invalid argument curves"), :67533
                // ("invalid argument offset" — the same string as above) and :67541
                // ("invalid argument basePoint").
                "curves" => "invalid argument curves",
                "basePoint" => "invalid argument basePoint",
                // The §16.1/§16.2 spun-profile setter rejections (an empty or all-null
                // entities array; a non-linear BRepEdge axis; a tolerance below 1e-6 cm).
                // The code-3 rejections are verified; the message strings follow the
                // dominant "invalid argument <name>" spelling (UNCERTAIN items 77-78).
                "entities" => "invalid argument entities",
                "axis" => "invalid argument axis",
                "tolerance" => "invalid argument tolerance",
                // The §9.2 text input's height rejection (createInput/createInput2:
                // height ≤ 0 fails code 3). The code-3 rejection is recorded; the
                // verbatim string is not (UNCERTAIN item 51 — it follows the dominant
                // "invalid argument <name>" spelling).
                "height" => "invalid argument height",
                // The §10.1 value setter's driven-dimension rejection (a driven dimension
                // is read-only; edits go through Na::SketchEditDimensionRequest). The
                // code-3 rejection is recorded; the dedicated message is not (UNCERTAIN
                // item 62 — it follows the dominant "invalid argument <name>" spelling).
                "dimensionValue" => "invalid argument dimensionValue",
                // The empty name is the center/start/sweep arc creator's null-argument
                // string: the body gives no argument-specific text (X14:42456/:42462).
                // The ellipse creator (X14:80935–81260) logs the same bare string for
                // every failure arm.
                _ => "invalid argument value",
            },
            Self::InvalidGeometry(ctx) => match *ctx {
                "not_perpendicular" => "invalid vectors not perpendicular",
                "zero_length" => "invalid zero length vector",
                // The center/start/end arc creator's point-set and normal validation
                // (X14:42046–42135); each message is the verified verbatim string from its
                // throw site.
                "arc_points" => "Input points do not create a valid arc",
                "arc_normal_zero" => "Invalid argument normal",
                "arc_normal_line" => {
                    "Normal is not perpendicular to the line formed by the input points"
                }
                "arc_normal_plane" => {
                    "Normal is not perpendicular to the plane on which the input points lie"
                }
                // The §8 creators' geometry-precondition strings, verified verbatim at the
                // throw sites quoted per creator in `creators.rs`.
                "chamfer_same_sketch" => {
                    "Invalid arguments, provided lines should be in same sketch"
                }
                "point_on_first_line" => "Point on first line is invalid",
                "point_on_second_line" => "Point on second line is invalid",
                "chamfer_distance_range" => {
                    "Invalid parameter distance, Keep parameter distance within range"
                }
                "chamfer_angle_range" => {
                    "Invalid parameter angle, Keep parameter angle within range"
                }
                "invalid_input_points" => "Invalid input points",
                "control_point_not_on_same_sketch" => "control point not on same sketch",
                "fillet_failed" => "Failed to create fillet.",
                "blend_failed" => "Failed to create blend curve geometry",
                "blend_curves_must_differ" => "firstCurve and secondCurve must be different curves",
                "first_curve_not_open" => "firstCurve must be an open curve",
                "second_curve_not_open" => "secondCurve must be an open curve",
                "fit_points_length" => "fitPoitns lenth less than 1",
                "control_points_length" => "controlPoints length less than 1",
                // The polygon duplicate-constraint failure (item 14): X14's addPolygon_raw
                // logs code 3 as the prefix "Failed to add polygon constraint: " plus the
                // request status text (X14:68888–68906); the duplicate status carries
                // "Constraint has already been applied to the selected sketch object."
                // under the key "SketchConstraintHasSameConstraint".
                "polygon_duplicate_constraint" => {
                    "Failed to add polygon constraint: Constraint has already been applied to the selected sketch object."
                }
                "center_point_not_on_plane" => "centerPoint is not on the sketch plane",
                "point_one_not_on_plane" => "pointOne is not on the sketch plane",
                "point_two_not_on_plane" => "pointTwo is not on the sketch plane",
                // The §13 offset apply-time geometry failures. The vanish failure is
                // verified (§13.1: an offset in which a curve vanishes fails when the
                // topology is matched) but its error type and string are not recorded
                // (UNCERTAIN item 31). Unsupported curve variants are rejected by the
                // crate (item 28); a line parallel to the sketch normal has no in-plane
                // perpendicular (item 29's extrapolation family).
                "offset_curve_vanished" => "Offset curve vanishes",
                "offset_unsupported_curve" => "Offset curve variant is not supported",
                "offset_direction_undefined" => "Offset direction is undefined",
                // The retired GeometricConstraints.addOffset's basePoint check, verified
                // verbatim at X13:67654. The per-entry strings it also logs
                // ("invalid curve in curves" X13:67583/:67594/:67612, "curve not in this
                // sketch" X13:67603) are unrepresentable through the crate's value-based
                // curve inputs and are quoted in the `add_offset` doc comment instead.
                "base_point_not_on_curve" => "basePoint not on a curve",
                // The §9.2 setAsMultiLine point rejections (null/invalid corner or
                // diagonal, off the X-Y plane, or axis-aligned with the other point:
                // code 3). The code-3 rejection is recorded; the verbatim string is not
                // (UNCERTAIN item 52 — it follows the crate's sentence-case pattern).
                "invalid_text_box_point" => "Text box corner or diagonal point is invalid",
                // The §6.3–6.4 helper failures. The strings follow the crate's
                // sentence-case pattern; none is recorded from a decompiled body (the
                // §6.4 rows carry no [X] checks — items 35–38).
                "sketch_placement_not_invertible" => "Sketch placement is not invertible",
                "project_unsupported_entity" => "Projected entity kind is not supported",
                "project_curve_not_in_plane" => "Projected curve is not in the sketch plane",
                "intersect_unsupported_curve" => "Intersection curve variant is not supported",
                // The §10 dimension creators' kind gates and geometry failures. The code-3
                // rejections are recorded (§10.1 failure modes; §22.1's over-constraint
                // fixture) but the verbatim strings are not (UNCERTAIN items 56/65 — they
                // follow the crate's sentence-case pattern).
                "dimension_over_constrained" => "Dimension would over-constrain the sketch",
                "degenerate_dimension_curve" => "Dimension curve geometry is degenerate",
                "not_parallel" => "Dimension lines are not parallel",
                "entity_not_a_point" => "Entity is not a point",
                "entity_not_a_line" => "Entity is not a line",
                "unsupported_curve_kind" => "Curve kind is not supported by this dimension",
                _ => "invalid geometry",
            },
            Self::MirrorInput(cond) => match *cond {
                // Verified verbatim at X14:28575, :28583, :28624, :28639, :28656, :28702,
                // :28716, :28818 and :28853.
                "empty_input" => "sketchEntities must contain at least one entity",
                "null_mirror_line" => "Bad mirrorLine parameter",
                "null_entry" => "Null entity in sketchEntities",
                "not_point_or_curve" => {
                    "sketchEntities must contain only SketchPoints and SketchCurves"
                }
                "foreign_entry" => "All entities in sketchEntities must belong to this sketch",
                "unsupported_mirror_line" => {
                    "mirrorLine must be a SketchLine, linear BRepEdge, planar BRepFace, ConstructionAxis, or ConstructionPlane"
                }
                "unreducible_mirror_line" => "mirrorLine could not be projected to this sketch",
                "foreign_mirror_line" => "mirrorLine SketchLine must belong to this sketch",
                "mirror_line_in_entities" => "mirrorLine cannot also appear in sketchEntities",
                _ => "invalid mirror input",
            },
            Self::EditInput(cond) => match *cond {
                // The same check shapes as the §6.6 mirror checks, reusing the verified
                // verbatim strings (X14:28575 empty, :28624 null entry, :28656 foreign).
                "empty_entities" => "sketchEntities must contain at least one entity",
                "null_entry" => "Null entity in sketchEntities",
                "foreign_entry" => "All entities in sketchEntities must belong to this sketch",
                // The §6.5-specific rejections: the code-3 failure is recorded for each,
                // but the native message strings are not (UNCERTAIN item 41 — they follow
                // the dominant spellings of the crate's families).
                "null_transform" => "Bad transform parameter",
                "non_similarity_transform" => "transform is not a rigid-plus-uniform-scale matrix",
                "null_reference_point" => "Bad referencePoint parameter",
                "nonfinite_reference_point" => "referencePoint must be finite",
                "nonpositive_scale_factor" => "scaleFactor must be positive",
                "text_entry" => "SketchText entries cannot be scaled",
                "fixed_entry" => "Fixed entities cannot be scaled",
                "nothing_left" => "No entities left to scale",
                "degenerate_transform" => "transform produces degenerate geometry",
                // The retired Sketch.offset's null-argument strings, verified verbatim at
                // X14:30802 ("Bad curves parameter") and :30810 ("Bad directionPoint
                // parameter").
                "bad_curves" => "Bad curves parameter",
                "bad_direction_point" => "Bad directionPoint parameter",
                _ => "invalid edit input",
            },
            Self::AutoConstrainInput(cond) => match *cond {
                // The §17.2 setter rejections (verified code 3; the message strings follow
                // the dominant "invalid argument <name>" spelling — UNCERTAIN item 80).
                "datumPoint" => "invalid argument datumPoint",
                "dimensionStrategy" => "invalid argument dimensionStrategy",
                "interLoopDimensionStrategy" => "invalid argument interLoopDimensionStrategy",
                "symmetricDimensionStrategy" => "invalid argument symmetricDimensionStrategy",
                "linearDiameterDimensionPreference" => {
                    "invalid argument linearDiameterDimensionPreference"
                }
                "resultOption" => "invalid argument resultOption",
                // The §17.3 validator gates (verified code 3 with a null result; the
                // strings are not recorded and follow the descriptive dominant spellings
                // of the condition families — UNCERTAIN item 81).
                "empty_sketch" => "sketch must contain points or at least two curves",
                "entity_limit" => "sketch has too many points and curves",
                "datum_point" => "invalid datum point",
                "strategy_requires_option2" => "dimension strategies require Option2",
                _ => "invalid argument",
            },
            Self::InternalValidation(cond) => match *cond {
                "sketchCurves_" => "InternalValidationError : sketchCurves_",
                "sketchCurves" => "InternalValidationError : sketchCurves",
                "mSketch" => "InternalValidationError : mSketch",
                "pStartPoint->sketch() == mSketch" => {
                    "InternalValidationError : pStartPoint->sketch() == mSketch"
                }
                "pEndPoint->sketch() == mSketch" => {
                    "InternalValidationError : pEndPoint->sketch() == mSketch"
                }
                "requestData" => "InternalValidationError : requestData",
                "sketch" => "InternalValidationError : sketch",
                // The retired Sketch.offset's empty-chain check, verified verbatim at
                // X14:30873.
                "!orderedCurveList.empty()" => {
                    "InternalValidationError : !orderedCurveList.empty()"
                }
                // The §9.1 add's missing-definition check: a createInput2/createInput3
                // input without a setAs* definition fails code 2 (§22.2 verified this
                // for createInput3). The condition string is the crate's reading; the
                // native's is not recorded (UNCERTAIN item 54).
                "sketchTextDefinition" => "InternalValidationError : sketchTextDefinition",
                // The line creators' conversion conditions (verified verbatim at
                // X14:105164/:105196 for the midpoint creator, :105718/:105742 for the
                // two-point creator).
                "getAcGePoint3D(midPoint, acMidPoint, &pMidPoint)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(midPoint, acMidPoint, &pMidPoint)"
                }
                "getAcGePoint3D(secondPoint, acSecondPoint, &pSecondPoint)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(secondPoint, acSecondPoint, &pSecondPoint)"
                }
                "getAcGePoint3D(startPoint, acStartPoint, &pStartPoint)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(startPoint, acStartPoint, &pStartPoint)"
                }
                "getAcGePoint3D(endPoint, acEndPoint, &pEndPoint)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(endPoint, acEndPoint, &pEndPoint)"
                }
                // The arc/circle creators log the same condition without the
                // `Xl::Fusion::` prefix and with per-creator variable names (verified
                // verbatim at X14:41961/:41989/:42017, :42507/:42535, :46588).
                "SketchCurves::getAcGePoint3D(centerPoint, geCenterPt, &centerPt)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(centerPoint, geCenterPt, &centerPt)"
                }
                "SketchCurves::getAcGePoint3D(startPoint, geStartPt, &startPt)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(startPoint, geStartPt, &startPt)"
                }
                "SketchCurves::getAcGePoint3D(endPoint, geEndPt, &endPt)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(endPoint, geEndPt, &endPt)"
                }
                "SketchCurves::getAcGePoint3D(centerPoint, acgeCenter, &center)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(centerPoint, acgeCenter, &center)"
                }
                "SketchCurves::getAcGePoint3D(startPoint, acgeStartPt, &startPt)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(startPoint, acgeStartPt, &startPt)"
                }
                // The circle creators' resolution and foreign conditions (verified
                // verbatim at X14:46996/:47007/:47018/:47936/:47947 and
                // :47031/:47044/:47057/:47960/:47973).
                "SketchCurves::getAcGePoint3D(pointOne, acgePointOne, &point3DOne)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(pointOne, acgePointOne, &point3DOne)"
                }
                "SketchCurves::getAcGePoint3D(pointTwo, acgePointTwo, &point3DTwo)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(pointTwo, acgePointTwo, &point3DTwo)"
                }
                "SketchCurves::getAcGePoint3D(pointThree, acgePointThree, &point3DThree)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(pointThree, acgePointThree, &point3DThree)"
                }
                "point3DOne->sketch() == mSketch" => {
                    "InternalValidationError : point3DOne->sketch() == mSketch"
                }
                "point3DTwo->sketch() == mSketch" => {
                    "InternalValidationError : point3DTwo->sketch() == mSketch"
                }
                "point3DThree->sketch() == mSketch" => {
                    "InternalValidationError : point3DThree->sketch() == mSketch"
                }
                // The §8 creators' internal conditions, verified verbatim at the throw
                // sites quoted per creator in `creators.rs`.
                "skLine1" => "InternalValidationError : skLine1",
                "fusionLine1" => "InternalValidationError : fusionLine1",
                "skLine2" => "InternalValidationError : skLine2",
                "fusionLine2" => "InternalValidationError : fusionLine2",
                "mSketch1" => "InternalValidationError : mSketch1",
                "mSketch2" => "InternalValidationError : mSketch2",
                "xlCurveOne" => "InternalValidationError : xlCurveOne",
                "xlCurveTwo" => "InternalValidationError : xlCurveTwo",
                "curveOne" => "InternalValidationError : curveOne",
                "curveTwo" => "InternalValidationError : curveTwo",
                "xlNurbsCurve" => "InternalValidationError : xlNurbsCurve",
                "computeSuccess" => "InternalValidationError : computeSuccess",
                "Xl::Fusion::SketchCurves::getAcGePoint3D(firstLinePoint, pointOnFirstLine)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(firstLinePoint, pointOnFirstLine)"
                }
                "Xl::Fusion::SketchCurves::getAcGePoint3D(secondLinePoint, pointOnSecondLine)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(secondLinePoint, pointOnSecondLine)"
                }
                "pPointOne->sketch() == mSketch" => {
                    "InternalValidationError : pPointOne->sketch() == mSketch"
                }
                "pPointTwo->sketch() == mSketch" => {
                    "InternalValidationError : pPointTwo->sketch() == mSketch"
                }
                "pCornerPoint->sketch() == mSketch" => {
                    "InternalValidationError : pCornerPoint->sketch() == mSketch"
                }
                "pPoint->sketch() == mSketch" => {
                    "InternalValidationError : pPoint->sketch() == mSketch"
                }
                "Xl::Fusion::SketchCurves::getAcGePoint3D(pointOne, acPointOne, &pPointOne)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(pointOne, acPointOne, &pPointOne)"
                }
                "Xl::Fusion::SketchCurves::getAcGePoint3D(pointTwo, acPointTwo, &pPointTwo)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(pointTwo, acPointTwo, &pPointTwo)"
                }
                "Xl::Fusion::SketchCurves::getAcGePoint3D(cornerPoint, acCornerPoint, &pCornerPoint)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(cornerPoint, acCornerPoint, &pCornerPoint)"
                }
                "SketchCurves::getAcGePoint3D(pointOne, gePtOne, &ptOne)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(pointOne, gePtOne, &ptOne)"
                }
                "SketchCurves::getAcGePoint3D(pointTwo, gePtTwo, &ptTwo)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(pointTwo, gePtTwo, &ptTwo)"
                }
                "SketchCurves::getAcGePoint3D(firstEntityPoint, pointOnCompareCurve, &point1)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(firstEntityPoint, pointOnCompareCurve, &point1)"
                }
                "SketchCurves::getAcGePoint3D(secondEntityPoint, pointOnCandidateCurve, &point2)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(secondEntityPoint, pointOnCandidateCurve, &point2)"
                }
                "SketchCurves::getAcGePoint3D(firstCurvePoint, pickPt1)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(firstCurvePoint, pickPt1)"
                }
                "SketchCurves::getAcGePoint3D(secondCurvePoint, pickPt2)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(secondCurvePoint, pickPt2)"
                }
                "Xl::Fusion::SketchCurves::getAcGePoint3D(points->item(0).get(), first)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(points->item(0).get(), first)"
                }
                "Xl::Fusion::SketchCurves::getAcGePoint3D(points->item(points->count() - 1).get(), last)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(points->item(points->count() - 1).get(), last)"
                }
                "Xl::Fusion::SketchCurves::getAcGePoint3D(item.get(), acPoint, &pPoint)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(item.get(), acPoint, &pPoint)"
                }
                "Fusion::SketchCurves::getAcGePoint3D(controlPoints[0], first)" => {
                    "InternalValidationError : Fusion::SketchCurves::getAcGePoint3D(controlPoints[0], first)"
                }
                "Fusion::SketchCurves::getAcGePoint3D(controlPoints[controlPoints_size - 1], last)" => {
                    "InternalValidationError : Fusion::SketchCurves::getAcGePoint3D(controlPoints[controlPoints_size - 1], last)"
                }
                "Fusion::SketchCurves::getAcGePoint3D(item, acPoint, &pPoint)" => {
                    "InternalValidationError : Fusion::SketchCurves::getAcGePoint3D(item, acPoint, &pPoint)"
                }
                // The §10.2 ellipse-radius creators' elliptical-arc rejection (§22.1:
                // radii 3,1 spanning 0…2 raise code 2 in both creators). The code-2
                // rejection is recorded; the condition string is the crate's reading
                // (UNCERTAIN item 56).
                "ellipseRequired" => "InternalValidationError : ellipseRequired",
                _ => "InternalValidationError",
            },
            Self::Deleted => "underlying object deleted",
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
            SketchError::InternalValidation("mSketch").code(),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            SketchError::InternalValidation("pStartPoint->sketch() == mSketch").code(),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            SketchError::Deleted.code(),
            SketchErrorCode::UnderlyingObjectDeletedError
        );
    }

    #[test]
    fn messages_are_verbatim() {
        assert_eq!(
            SketchError::InvalidParameter("midPoint").message(),
            "Invalid parameter midPoint"
        );
        assert_eq!(
            SketchError::NotOnSketch("secondPoint").message(),
            "secondPoint is not on this sketch"
        );
        assert_eq!(
            SketchError::InternalValidation("sketchCurves_").message(),
            "InternalValidationError : sketchCurves_"
        );
        // The two-point line creator's foreign-point check logs this exact condition.
        assert_eq!(
            SketchError::InternalValidation("pStartPoint->sketch() == mSketch").message(),
            "InternalValidationError : pStartPoint->sketch() == mSketch"
        );
        // The out-of-range lookup and the name check log their own strings (verified at the
        // shared type-filtered lookup and the Sketches name lookup).
        assert_eq!(SketchError::BadIndex.message(), "Bad index parameter");
        assert_eq!(SketchError::InvalidName.message(), "invalid argument name");
        // The mirror checks log their own strings (verified at X14:28575–:28853); the
        // null-axis message is the check-specific "Bad mirrorLine parameter", not the
        // layer-wide null-argument pattern.
        assert_eq!(
            SketchError::MirrorInput("null_mirror_line").message(),
            "Bad mirrorLine parameter"
        );
        assert_eq!(
            SketchError::MirrorInput("null_entry").message(),
            "Null entity in sketchEntities"
        );
        assert_eq!(
            SketchError::MirrorInput("empty_input").message(),
            "sketchEntities must contain at least one entity"
        );
    }

    #[test]
    fn display_prints_the_message_not_the_debug_form() {
        assert_eq!(
            SketchError::NotOnSketch("centerPoint").to_string(),
            "centerPoint is not on this sketch (code 3)"
        );
        assert_eq!(
            SketchError::BadIndex.to_string(),
            "Bad index parameter (code 3)"
        );
        assert_eq!(
            SketchError::MirrorInput("null_entry").to_string(),
            "Null entity in sketchEntities (code 3)"
        );
    }
}
