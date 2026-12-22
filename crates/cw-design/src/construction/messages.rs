//! Construction messages: the compute and request message keys with the English text
//! caddywompus shows for them, and the argument and state messages of the construction
//! API members.
//!
//! The keys are the reference application's localization keys, so a catalog that holds
//! localized texts can be looked up the same way. Every text here is written for
//! caddywompus.

/// A message key with its English text.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct KeyedMessage {
    /// The localization key.
    pub key: &'static str,
    /// The English text.
    pub text: &'static str,
}

macro_rules! keyed {
    ($($name:ident = $key:literal => $text:literal;)+) => {
        $(
            #[doc = concat!("`", $key, "`.")]
            pub const $name: KeyedMessage = KeyedMessage { key: $key, text: $text };
        )+

        /// Every construction message key, in declaration order.
        pub const ALL_KEYS: &[KeyedMessage] = &[$($name),+];
    };
}

keyed! {
    // Recompute (health) keys of parametric construction features.
    MID_PLANE_MATCH_FAILED = "WorkPlaneFromTwoPlanesRequestMatchFailedError"
        => "One of the two planes of the mid-plane could not be found.";
    NON_LINEAR_GEOMETRY = "DRMATRIX_NON_LINEAR_GEOM_ERROR"
        => "The plane needs a straight line to turn about.";
    MATRIX_ORIGIN_MISSING = "MatrixOriginGeometryMissing"
        => "The origin geometry of the coordinate system is missing.";
    MATRIX_AXIS_MISSING = "MatrixAxisGeometryMissing"
        => "The axis geometry of the coordinate system is missing.";
    MATRIX_X_AXIS_MISSING = "MatrixXAxisGeometryMissing"
        => "The X axis geometry of the coordinate system is missing.";
    MATRIX_PLANE_MISSING = "MatrixPlaneGeometryMissing"
        => "The plane geometry of the coordinate system is missing.";
    TWO_LINES_NOT_COPLANAR = "WorkPlaneFromTwoLinesRequestLinesNotParallelOrIntersectError"
        => "The two lines must be parallel or meet to define a plane.";
    TANGENT_PLANE_FAILED = "WorkPlaneTangentToCylinderRequestGenericError"
        => "The plane tangent to the face could not be made.";
    MATRIX_COMPUTE_FAILED = "DRMATRIX_COMPUTE_FAILED"
        => "The plane could not be computed from its inputs.";
    LOCATION_AND_VECTOR_FAILED = "WorkPlaneFromLocationAndVectorRequestGenericError"
        => "The plane through the point on the face could not be made.";
    POINT_MISSING = "GeometryPointMissing"
        => "A point of the plane is missing.";
    INVALID_PLANE_NORMAL = "InvalidPlaneNormal"
        => "The three points do not span a plane.";
    PERPENDICULAR_INSUFFICIENT = "PerpendicularPlaneInsufficientInputs"
        => "The perpendicular plane does not have enough inputs.";
    PERPENDICULAR_NO_PLANE = "PerpendicularPlaneNoValidPlane"
        => "No valid plane was found for the perpendicular plane.";
    POINT_NORMAL_DEGENERATE = "MatrixPlaneFromPointAndNormalDegenerateNormal"
        => "The direction of the plane has zero length.";
    TWO_LINES_POINT_FAILED = "WorkPointFromTwoLinesError"
        => "The two lines do not meet.";
    THREE_PLANES_PARALLEL = "WorkPointFromThreePlanesParallelPlanesError"
        => "Two of the three planes are parallel, so they share no single point.";
    LINE_PLANE_PARALLEL = "WorkPointFromLineAndPlaneRequestLineAndFaceParallelError"
        => "The line runs parallel to the plane and does not cross it.";
    LINE_PLANE_INVALID = "WorkPointFromLineAndPlaneRequestLineAndFaceInvalidInputError"
        => "The line or the plane of the point is not valid.";
    SPHERE_CENTER_FAILED = "WorkPointFromSphereRequestGenericError"
        => "The centre of the sphere or torus could not be found.";
    POINT_COMPUTE_FAILED = "DRPOINT_COMPUTE_FAILED"
        => "The point could not be computed from its inputs.";
    VECTOR_COMPUTE_FAILED = "DRVECTOR_COMPUTE_FAILED"
        => "The axis could not be computed from its inputs.";
    AXIS_PLANES_PARALLEL = "WorkAxisFromTwoPlanesRequestParallelPlanesError"
        => "The two planes are parallel and do not meet in a line.";
    AXIS_LOCATION_FAILED = "WorkAxisFromLocationAndVectorRequestGenericError"
        => "The axis normal to the face could not be made.";
    AXIS_CURVED_NORMAL = "WorkAxisFromCurvedSurfaceNormalVectorError"
        => "The normal of the curved face could not be found.";
    AXIS_CURVED_DIRECTION = "WorkAxisFromCurvedSurfacePointDirectionError"
        => "The direction on the curved face could not be found.";
    UCS_ASSOCIATION_LOST = "UCS_ASSOCIATION_LOST"
        => "The coordinate system lost the geometry it was placed on.";
    // Request keys of non-parametric construction.
    MID_PLANE_COPLANAR = "WorkPlaneFromTwoPlanesRequestCoplanarError"
        => "The two planes lie in the same plane, so they have no mid-plane.";
    THREE_POINTS_EQUAL = "WorkPlaneFromThreePointsRequestEqualPointsError"
        => "Two of the three points are the same point.";
    THREE_POINTS_COLLINEAR = "WorkPlaneFromThreePointsRequestColinearPointsError"
        => "The three points lie on one line.";
    TWO_LINES_COLLINEAR = "WorkPlaneFromTwoLinesRequestColinearInputsError"
        => "The two lines lie on one line.";
    TWO_LINES_FAILED = "WorkPlaneFromTwoLinesRequestGenericError"
        => "The plane through the two lines could not be made.";
    LINE_ANGLE_FAILED = "WorkPlaneFromLineAndAngleRequestGenericError"
        => "The plane at an angle could not be made.";
    FACE_POINT_NORMAL = "WorkPlaneFromFaceAndPointRequestFaceNormalError"
        => "The normal of the face at the point could not be found.";
    FACE_POINT_PROJECT = "WorkPlaneFromFaceAndPointRequestPointProjectError"
        => "The point could not be projected onto the face.";
    OFFSET_PLANE_FAILED = "WorkPlaneOffsetFromPlaneRequestGenericError"
        => "The offset plane could not be made.";
    PERPENDICULAR_FACE_NORMAL = "WorkPlanePerpendicularToFaceRequestFaceNormalError"
        => "The normal of the face could not be found for the perpendicular plane.";
    PERPENDICULAR_PROJECT = "WorkPlanePerpendicularToFaceRequestPointProjectError"
        => "The point could not be projected onto the face for the perpendicular plane.";
    PERPENDICULAR_NO_INPUT = "WorkPlanePerpendicularNoInput"
        => "The perpendicular plane has no input.";
    PERPENDICULAR_INVALID = "WorkPlanePerpendicularInvalidGeometry"
        => "The geometry of the perpendicular plane is not valid.";
    AXIS_CYLINDER_FAILED = "WorkAxisFromCylinderRequestGenericError"
        => "The axis of the face could not be found.";
    AXIS_CYLINDER_FACE = "WorkAxisFromCylinderRequestInputFaceError"
        => "The face has no axis.";
    AXIS_FACE_POINT_NORMAL = "WorkAxisFromFaceAndPointRequestFaceNormalError"
        => "The normal of the face at the point could not be found.";
    AXIS_FACE_POINT_PROJECT = "WorkAxisFromFaceAndPointRequestPointProjectError"
        => "The point could not be projected onto the face.";
    POINT_TWO_LINES_NONE = "WorkPointFromTwoLinesRequestNoIntersectionError"
        => "The two lines do not meet.";
    POINT_TWO_LINES_FAILED = "WorkPointFromTwoLinesRequestGenericError"
        => "The edge needs a start and an end.";
    POINT_THREE_PLANES_PARALLEL = "WorkPointFromThreePlanesRequestParallelPlanesError"
        => "Two of the three planes are parallel, so they share no single point.";
    POINT_THREE_PLANES_FAILED = "WorkPointFromThreePlanesRequestGenericError"
        => "A plane of the point could not be read.";
    POINT_EDGE_NOT_LINEAR = "WorkPointFromLineAndPlaneRequestEdgeNotLinearError"
        => "The edge must be straight.";
    POINT_FACE_NOT_PLANAR = "WorkPointFromLineAndPlaneRequestFaceError"
        => "The face must be planar.";
    POINT_CIRCLE_NOT_SPHERE = "WorkPointFromCircleRequestFaceNotSphereError"
        => "The edge is not circular.";
    POINT_SPHERE_NOT_SPHERE = "WorkPointFromSphereRequestFaceNotSphereError"
        => "The face is neither a sphere nor a torus.";
}

/// The English text of a construction message key, when it is one.
#[must_use]
pub fn text(key: &str) -> Option<&'static str> {
    ALL_KEYS.iter().find(|m| m.key == key).map(|m| m.text)
}

/// A validation failure naming an argument.
pub(crate) fn invalid_argument(name: &str) -> String {
    format!("invalid argument {name}")
}

/// An input with no definition set.
pub(crate) const NO_DEFINITION: &str = "the input has no definition: call one of its setBy methods first";
/// The design is not in a design environment that can take construction geometry.
pub(crate) const ENVIRONMENT: &str = "construction geometry cannot be created in this environment";
/// A transient plane in a parametric design.
pub(crate) const PLANE_INPUT_PARAMETRIC: &str =
    "a transient plane can only define a construction plane in a direct design or a base feature";
/// A transient line in a parametric design.
pub(crate) const LINE_INPUT_PARAMETRIC: &str =
    "a transient line can only define a construction axis in a direct design or a base feature";
/// A transient point in a parametric design.
pub(crate) const POINT_INPUT_PARAMETRIC: &str =
    "a transient point can only define a construction point in a direct design or a base feature";
/// The target base or form feature argument is not valid; it names the parameter with the
/// spelling the API reports.
pub(crate) const TARGET_FEATURE: &str = "invalid argument targetBaseorFormFeature";
/// The target base or form feature is not being edited.
pub(crate) const TARGET_NOT_EDITING: &str =
    "the target base or form feature must be in its edit state (call startEdit first)";
/// The geometry argument of a coordinate system is missing.
pub(crate) const INVALID_GEOMETRY: &str = "invalid argument geometry";
/// Construction geometry owned by a coordinate system.
pub(crate) const UCS_OWNED: &str =
    "construction geometry that belongs to a user coordinate system cannot be deleted on its own";
/// An origin entity.
pub(crate) const ORIGIN_NOT_DELETABLE: &str = "origin construction geometry cannot be deleted";
/// The transform of a parametric plane.
pub(crate) const TRANSFORM_READ_ONLY: &str =
    "the transform of a parametric construction plane is read-only; edit its definition instead";
/// The placement is not rigid.
pub(crate) const TRANSFORM_NOT_RIGID: &str = "the transform must be a rigid placement without scale";
/// isExtended on a non-parametric plane.
pub(crate) const EXTENDED_PLANES: &str =
    "isExtended can only be set on parametric construction planes";
/// isExtended on a non-parametric axis.
pub(crate) const EXTENDED_AXES: &str =
    "isExtended can only be set on parametric construction axes";
/// The entity no longer exists.
pub(crate) const DELETED: &str = "the construction entity no longer exists";
/// A handle of another design.
pub(crate) const OTHER_DESIGN: &str = "the object belongs to another design";
/// Redefining a definition whose entity has no history.
pub(crate) const NOT_PARAMETRIC: &str =
    "the definition of a construction entity without history cannot be redefined";
/// A retired definition.
pub(crate) const RETIRED: &str = "this definition is retired and cannot be redefined";
/// An index out of range.
pub(crate) const INDEX_RANGE: &str = "the index is out of range";
/// A proportional distance outside [0, 1].
pub(crate) const PROPORTIONAL_RANGE: &str = "a proportional distance must lie between 0 and 1";
/// A distance expression of the wrong kind.
pub(crate) const DISTANCE_UNITS: &str = "the distance does not have the expected unit";
/// An empty expression.
pub(crate) const EMPTY_EXPRESSION: &str = "the value expression is empty";
/// A non-finite real value.
pub(crate) const NON_FINITE: &str = "the value must be a finite number";

/// A reference plane of an angle plane that is perpendicular to the axis.
pub(crate) const ANGLE_REFERENCE_PERPENDICULAR: &str =
    "the reference plane must not be perpendicular to the axis of the angle";
/// A reference line of an angle plane that is parallel to the axis.
pub(crate) const ANGLE_REFERENCE_PARALLEL: &str =
    "the reference line must not be parallel to the axis of the angle";
/// A reference point of an angle plane on the axis line.
pub(crate) const ANGLE_REFERENCE_COLLINEAR: &str =
    "the reference point must not lie on the axis of the angle";
/// A reference of an angle plane of an unsupported kind.
pub(crate) const ANGLE_REFERENCE_KIND: &str = "invalid argument planarEntity: give a plane or planar face, a straight edge or axis, or a point";
/// A linear argument that is not straight.
pub(crate) fn not_linear(argument: &str) -> String {
    format!("the {argument} parameter is not linear")
}
/// A face that is neither cylindrical nor conical.
pub(crate) const NOT_CYLINDER_OR_CONE: &str = "the face must be cylindrical or conical";
/// A face that is not cylindrical, conical or toroidal.
pub(crate) const NOT_CIRCULAR_FACE: &str = "the face must be cylindrical, conical or toroidal";
/// A planar argument that is a curved face.
pub(crate) fn not_planar(argument: &str) -> String {
    format!("{argument} is a face that is not planar")
}
/// A path argument of an unsupported kind.
pub(crate) const PATH_KIND: &str = "the path must be an edge, a sketch curve or a path";
/// A to-object argument of an unsupported kind.
pub(crate) const TO_OBJECT_KIND: &str =
    "invalid argument toObject: give a BRepVertex, a ConstructionPoint or a SketchPoint";
/// The to-object entity cannot be projected onto the path.
pub(crate) const TO_OBJECT_PROJECT: &str = "the toObject entity could not be projected onto the path";
/// The planar entity of a perpendicular plane of an unsupported kind.
pub(crate) const PERPENDICULAR_PLANAR_KIND: &str = "invalid argument planarEntity: give a BRepFace, a ConstructionPlane, a Profile or a Sketch";
/// A sketch without profiles.
pub(crate) const SKETCH_NO_PROFILES: &str = "the sketch has no profiles";
/// The reference entity of a perpendicular plane of an unsupported kind.
pub(crate) const PERPENDICULAR_REFERENCE_KIND: &str = "invalid argument referenceEntity: give a BRepVertex, a ConstructionPoint, a SketchPoint, a planar BRepFace or a ConstructionPlane";
/// A plane or face reference with a curved planar entity.
pub(crate) const PERPENDICULAR_CURVED_REFERENCE: &str = "with a curved face the reference must be a point: give a BRepVertex, a ConstructionPoint or a SketchPoint";
/// A reference face that is not planar.
pub(crate) const PERPENDICULAR_REFERENCE_NOT_PLANAR: &str = "the reference face must be planar";
/// Coincident snap points of an axis.
pub(crate) const SNAP_COINCIDENT: &str = "the two snap points are at the same place; give two distinct points";
/// A redefine whose inputs are not valid at the marker.
pub(crate) const INPUTS_AFTER_ENTITY: &str =
    "an input of the definition comes after the entity in the timeline";
/// A redefine of a definition of another class.
pub(crate) const WRONG_DEFINITION: &str =
    "the definition is of another kind; redefine it with its own method";
/// An argument that is not a parametric entity.
pub(crate) fn must_be_parametric(argument: &str) -> String {
    format!("the {argument} must be a parametric entity")
}
/// A value input that is a boolean.
pub(crate) const BOOLEAN_VALUE: &str = "a boolean value cannot define a construction value";
/// A tangent plane whose pick point cannot be found.
pub(crate) const TANGENT_PICK_POINT: &str = "the point on the face could not be found";

/// A snap-point message: the method name, a colon, a space and the text.
pub(crate) fn snap(method: &str, text: &str) -> String {
    format!("{method}: {text}")
}

/// The snap-point consumer message for a null snap point argument.
pub(crate) fn snap_null(method: &str, argument: &str) -> String {
    snap(
        method,
        &format!("{argument} is null; build one with ConstructionSnapPoint.create"),
    )
}

/// The snap-point consumer message for an argument that is not a snap point.
pub(crate) fn snap_invalid(method: &str, argument: &str) -> String {
    snap(
        method,
        &format!("{argument} is not a valid snap point; build one with ConstructionSnapPoint.create"),
    )
}

/// The snap-point consumer message for a host with no object path in the target design.
pub(crate) fn snap_no_path(method: &str, argument: &str) -> String {
    snap(
        method,
        &format!(
            "the host entity of {argument} cannot be found in the design of the target component"
        ),
    )
}

/// The snap-point consumer message for a host whose snap data cannot be derived.
pub(crate) fn snap_no_data(method: &str, argument: &str) -> String {
    snap(
        method,
        &format!(
            "no parametric snap data can be derived from {argument}; check its design and snap type"
        ),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_key_has_one_text() {
        for (i, a) in ALL_KEYS.iter().enumerate() {
            assert!(!a.text.is_empty());
            for b in &ALL_KEYS[i + 1..] {
                assert_ne!(a.key, b.key);
            }
        }
        assert_eq!(text("InvalidPlaneNormal"), Some(INVALID_PLANE_NORMAL.text));
        assert_eq!(text("NoSuchKey"), None);
    }

    #[test]
    fn snap_messages_start_with_the_method() {
        let m = snap_null("ConstructionAxisInput.setByTwoSnapPoints", "snapPointOne");
        assert!(m.starts_with("ConstructionAxisInput.setByTwoSnapPoints: snapPointOne"));
    }
}
