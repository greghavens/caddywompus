//! §16 spun profile — the input data model with its constructor and setter gates.
//!
//! `Sketch.createSpunProfileInput(entities, axis)` (§16.1) only constructs the input: the
//! constructor runs the two setters, so the gates live in the setters and a gate failure
//! fails the whole call (code 3, null result). The entity **types** and the
//! perpendicular-axis rule are checked later, by `createSpunProfile` (§16.3) — not by the
//! constructor.
//!
//! # Absent: the compute arm
//!
//! `Sketch.createSpunProfile` (§16.3) computes the silhouette (transient curves mapped back
//! to their source entities) and inserts it the way a projection does. That arm needs the
//! B-Rep model — BRepBody/BRepFace entities, BRepEdge axes, projection — which cw-sketch
//! does not carry, so it is registered absent (the item-39 precedent); the
//! perpendicular-axis rule and `readyToCompute` belong to the absent arm. The argument
//! enums below carry the spec's type tags; the geometry-carrying variants stand in for
//! BRep sources.

use crate::entity::EntityId;
use crate::error::SketchError;
use cw_math::{Point3, Vector3};

/// An entity argument of [`SpunProfileInput`] (§16.1: `vector<Base>` of BRepBody or
/// BRepFace objects).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpunProfileEntityArg {
    /// A BRepBody — an accepted type (§16.1); validity is checked by `createSpunProfile`'s
    /// `readyToCompute` (§16.3, the absent arm).
    Body,
    /// A BRepFace — an accepted type.
    Face,
    /// A null entry: dropped silently; an array whose entries are all null fails the
    /// setter (§16.1).
    Null,
    /// An object type the input does not accept — the entity type is checked later, by
    /// `createSpunProfile` (§16.1), not by the constructor.
    Unsupported,
}

/// The axis argument of [`SpunProfileInput`] (§16.1: a SketchLine, ConstructionAxis or
/// linear BRepEdge). An axis **normal to the sketch plane is invalid** — that rule is
/// checked by `createSpunProfile` (§16.3), not by the constructor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpunProfileAxisArg {
    /// A SketchLine (of the target sketch at apply time).
    Line(EntityId),
    /// A ConstructionAxis: a point and a direction in world space.
    ConstructionAxis {
        /// A point on the axis.
        point: Point3,
        /// The axis direction.
        direction: Vector3,
    },
    /// A linear BRepEdge: a point and a direction in world space.
    LinearEdge {
        /// A point on the edge's line.
        point: Point3,
        /// The edge's line direction.
        direction: Vector3,
    },
    /// A BRepEdge whose geometry is not linear — the setter rejects it (code 3, §16.1).
    NonLinearEdge,
    /// An object type that is not an axis — construction does not gate on the type
    /// (§16.1 lists only the three accepted kinds); the absent compute arm would reject it
    /// as an invalid axis (§16.3).
    Unsupported,
}

/// The default silhouette tolerance (§16.2): 0.001 cm, the linear tolerance of the
/// silhouette approximation.
pub const DEFAULT_SPUN_TOLERANCE_CM: f64 = 0.001;

/// The setter's lower bound (§16.2): values below 1e-6 cm fail code 3.
pub const MIN_SPUN_TOLERANCE_CM: f64 = 1e-6;

/// [`Sketch.createSpunProfileInput`](§16.1)'s input: the spin entities, the axis and
/// the four spin flags. The constructor runs the two value setters (§16.1), so the
/// gates live in [`SpunProfileInput::set_entities`] and [`SpunProfileInput::set_axis`].
#[derive(Clone, Debug, PartialEq)]
pub struct SpunProfileInput {
    /// §16.1/§16.2: BRepBody/BRepFace objects; null entries are dropped silently.
    entities: Vec<SpunProfileEntityArg>,
    /// §16.2: the spin axis; never null after construction (the setter rejects null).
    axis: Option<SpunProfileAxisArg>,
    /// §16.2: true (the default) projects the axis onto the sketch plane before
    /// spinning; false spins about the actual 3D axis.
    is_axis_projected: bool,
    /// §16.2: the silhouette tolerance in cm (default 0.001; the setter rejects below
    /// 1e-6).
    tolerance: f64,
    /// §16.2: false (the default, U-77 resolved); true puts the result in the
    /// half-plane across the axis from the default.
    flip_result: bool,
    /// §16.2: true (the default) closes an open result with a segment along the axis,
    /// so it is ready to revolve.
    is_centerline_added: bool,
}

impl SpunProfileInput {
    /// `createSpunProfileInput(entities, axis)` (§16.1): constructs the input by
    /// running the two setters in the constructor's order — entities first, then the
    /// axis (§16.1's failure list) — so either gate fails the whole call (code 3, null
    /// result).
    ///
    /// # Errors
    /// Code 3 when `entities` is empty or all-null (after the silent drop), when
    /// `axis` is null, or when the axis is a non-linear BRepEdge.
    pub fn new(
        entities: Vec<SpunProfileEntityArg>,
        axis: Option<SpunProfileAxisArg>,
    ) -> Result<Self, SketchError> {
        let mut input = Self {
            entities: Vec::new(),
            axis: None,
            is_axis_projected: true,
            tolerance: DEFAULT_SPUN_TOLERANCE_CM,
            flip_result: false,
            is_centerline_added: true,
        };
        input.set_entities(entities)?;
        input.set_axis(axis)?;
        Ok(input)
    }

    /// `entities` setter (§16.2, get/set). Null entries are dropped silently; an empty
    /// array or one whose entries are all null fails (§16.1). A rejected value leaves
    /// the input unchanged.
    ///
    /// # Errors
    /// Code 3 (`InvalidArgument("entities")`, UNCERTAIN item 77) when nothing remains
    /// after the silent null drop.
    pub fn set_entities(&mut self, entities: Vec<SpunProfileEntityArg>) -> Result<(), SketchError> {
        let mut kept = Vec::with_capacity(entities.len());
        for entity in entities {
            if !matches!(entity, SpunProfileEntityArg::Null) {
                kept.push(entity);
            }
        }
        if kept.is_empty() {
            return Err(SketchError::InvalidArgument("entities"));
        }
        self.entities = kept;
        Ok(())
    }

    /// `entities` getter (§16.2): the stored entities after the silent null drop.
    #[must_use]
    pub fn entities(&self) -> &[SpunProfileEntityArg] {
        &self.entities
    }

    /// `axis` setter (§16.2; the constructor runs it, §16.1). A
    /// null axis fails; a BRepEdge axis whose geometry is not linear fails. A rejected
    /// value leaves the input unchanged. The perpendicular-axis rule is checked later,
    /// by `createSpunProfile` (§16.1).
    ///
    /// # Errors
    /// Code 3 (`InvalidParameter("axis")` for null, `InvalidArgument("axis")` for a
    /// non-linear edge — UNCERTAIN item 77).
    pub fn set_axis(&mut self, axis: Option<SpunProfileAxisArg>) -> Result<(), SketchError> {
        let Some(axis) = axis else {
            return Err(SketchError::InvalidParameter("axis"));
        };
        if matches!(axis, SpunProfileAxisArg::NonLinearEdge) {
            return Err(SketchError::InvalidArgument("axis"));
        }
        self.axis = Some(axis);
        Ok(())
    }

    /// `axis` getter (§16.2). Always `Some` after construction (the setter rejects
    /// null).
    #[must_use]
    pub fn axis(&self) -> Option<&SpunProfileAxisArg> {
        self.axis.as_ref()
    }

    /// `isAxisProjected` getter (§16.2).
    #[must_use]
    pub fn is_axis_projected(&self) -> bool {
        self.is_axis_projected
    }

    /// `isAxisProjected` setter (§16.2): no gate.
    pub fn set_is_axis_projected(&mut self, is_axis_projected: bool) {
        self.is_axis_projected = is_axis_projected;
    }

    /// `tolerance` getter (§16.2), in cm.
    #[must_use]
    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }

    /// `tolerance` setter (§16.2): values below 1e-6 cm fail code 3 (the message
    /// names the limit, as the reference's does). A rejected value leaves the
    /// input unchanged.
    ///
    /// # Errors
    /// Code 3 (`InvalidArgument("tolerance")`) when `tolerance < 1e-6`.
    pub fn set_tolerance(&mut self, tolerance: f64) -> Result<(), SketchError> {
        if tolerance < MIN_SPUN_TOLERANCE_CM {
            return Err(SketchError::InvalidArgument("tolerance"));
        }
        self.tolerance = tolerance;
        Ok(())
    }

    /// `flipResult` getter (§16.2; default false, U-77 resolved).
    #[must_use]
    pub fn flip_result(&self) -> bool {
        self.flip_result
    }

    /// `flipResult` setter (§16.2): no gate.
    pub fn set_flip_result(&mut self, flip_result: bool) {
        self.flip_result = flip_result;
    }

    /// `isCenterlineAdded` getter (§16.2).
    #[must_use]
    pub fn is_centerline_added(&self) -> bool {
        self.is_centerline_added
    }

    /// `isCenterlineAdded` setter (§16.2): no gate.
    pub fn set_is_centerline_added(&mut self, is_centerline_added: bool) {
        self.is_centerline_added = is_centerline_added;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::SketchErrorCode;

    fn axis() -> SpunProfileAxisArg {
        SpunProfileAxisArg::ConstructionAxis {
            point: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::X,
        }
    }

    /// §16.2's defaults: isAxisProjected true, tolerance 0.001 cm, flipResult false
    /// (U-77 resolved), isCenterlineAdded true.
    #[test]
    fn defaults_match_the_table() {
        let input = SpunProfileInput::new(vec![SpunProfileEntityArg::Body], Some(axis())).unwrap();
        assert!(input.is_axis_projected());
        assert_eq!(input.tolerance(), DEFAULT_SPUN_TOLERANCE_CM);
        assert!(!input.flip_result());
        assert!(input.is_centerline_added());
        assert_eq!(input.entities().len(), 1);
        assert_eq!(input.entities()[0], SpunProfileEntityArg::Body);
        assert_eq!(input.axis(), Some(&axis()));
    }

    /// §16.1's constructor gates: an empty array, an all-null array, a null axis and a
    /// non-linear BRepEdge axis all fail code 3; a valid pair passes.
    #[test]
    fn constructor_gates() {
        assert_eq!(
            SpunProfileInput::new(Vec::new(), Some(axis()))
                .unwrap_err()
                .code(),
            SketchErrorCode::BadApiCallError
        );
        assert!(
            SpunProfileInput::new(
                vec![SpunProfileEntityArg::Null, SpunProfileEntityArg::Null],
                Some(axis())
            )
            .is_err()
        );
        assert!(SpunProfileInput::new(vec![SpunProfileEntityArg::Body], None).is_err());
        assert!(
            SpunProfileInput::new(
                vec![SpunProfileEntityArg::Body],
                Some(SpunProfileAxisArg::NonLinearEdge)
            )
            .is_err()
        );
        // The entity types and the perpendicular rule are the absent compute arm's
        // checks (§16.1), so every entity tag and the Unsupported axis pass here.
        let input = SpunProfileInput::new(
            vec![
                SpunProfileEntityArg::Body,
                SpunProfileEntityArg::Face,
                SpunProfileEntityArg::Unsupported,
            ],
            Some(SpunProfileAxisArg::Unsupported),
        )
        .unwrap();
        assert_eq!(input.entities().len(), 3);
        assert_eq!(input.axis(), Some(&SpunProfileAxisArg::Unsupported));
    }

    /// Null entries drop silently from the stored vector; a rejected setter leaves the
    /// previous value in place.
    #[test]
    fn null_entries_drop_and_rejections_leave_the_input_unchanged() {
        let mut input = SpunProfileInput::new(
            vec![
                SpunProfileEntityArg::Body,
                SpunProfileEntityArg::Null,
                SpunProfileEntityArg::Face,
            ],
            Some(axis()),
        )
        .unwrap();
        assert_eq!(input.entities().len(), 2);
        assert_eq!(input.entities()[0], SpunProfileEntityArg::Body);
        assert_eq!(input.entities()[1], SpunProfileEntityArg::Face);
        assert!(
            input
                .set_entities(vec![SpunProfileEntityArg::Null])
                .is_err()
        );
        assert_eq!(input.entities().len(), 2);
        assert!(input.set_axis(None).is_err());
        assert_eq!(input.axis(), Some(&axis()));
        assert!(
            input
                .set_axis(Some(SpunProfileAxisArg::NonLinearEdge))
                .is_err()
        );
        assert_eq!(input.axis(), Some(&axis()));
    }

    /// §16.2's tolerance gate: the bound itself passes; below it fails and the value
    /// stays.
    #[test]
    fn tolerance_gate() {
        let mut input =
            SpunProfileInput::new(vec![SpunProfileEntityArg::Face], Some(axis())).unwrap();
        assert!(input.set_tolerance(MIN_SPUN_TOLERANCE_CM).is_ok());
        assert_eq!(input.tolerance(), MIN_SPUN_TOLERANCE_CM);
        assert!(input.set_tolerance(MIN_SPUN_TOLERANCE_CM * 0.999).is_err());
        assert_eq!(input.tolerance(), MIN_SPUN_TOLERANCE_CM);
        assert!(input.set_tolerance(0.5).is_ok());
        assert_eq!(input.tolerance(), 0.5);
    }

    /// The flag setters round-trip (§16.2).
    #[test]
    fn flag_setters_round_trip() {
        let mut input =
            SpunProfileInput::new(vec![SpunProfileEntityArg::Body], Some(axis())).unwrap();
        input.set_is_axis_projected(false);
        input.set_flip_result(true);
        input.set_is_centerline_added(false);
        assert!(!input.is_axis_projected());
        assert!(input.flip_result());
        assert!(!input.is_centerline_added());
    }

    /// §16.1/§16.2: every settled gate fails with code 3 through the public entry points,
    /// and a rejected setter leaves the previously stored value in place.
    #[test]
    fn gates_report_code_3_and_keep_the_stored_values() {
        let code = |r: Result<SpunProfileInput, SketchError>| r.unwrap_err().code();
        assert_eq!(
            code(SpunProfileInput::new(Vec::new(), Some(axis()))),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            code(SpunProfileInput::new(
                vec![SpunProfileEntityArg::Null],
                Some(axis())
            )),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            code(SpunProfileInput::new(
                vec![SpunProfileEntityArg::Body],
                None
            )),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            code(SpunProfileInput::new(
                vec![SpunProfileEntityArg::Body],
                Some(SpunProfileAxisArg::NonLinearEdge)
            )),
            SketchErrorCode::BadApiCallError
        );
        let mut input =
            SpunProfileInput::new(vec![SpunProfileEntityArg::Face], Some(axis())).unwrap();
        let err = input.set_tolerance(1e-7).unwrap_err();
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // The rejection names the limit (§16.2: the message carries the lower bound).
        assert!(err.message().contains("1e-6 cm"), "{}", err.message());
        assert_eq!(input.tolerance(), DEFAULT_SPUN_TOLERANCE_CM);
        let err = input
            .set_entities(vec![SpunProfileEntityArg::Null])
            .unwrap_err();
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(input.entities(), &[SpunProfileEntityArg::Face]);
        let err = input.set_axis(None).unwrap_err();
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(input.axis(), Some(&axis()));
    }

    /// Item 77 pin: which argument each constructor gate names is not recorded (§16.1
    /// records code 3 and the null result only). The crate names the rejected argument;
    /// compare the reported argument against the reference for each gate.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn constructor_gate_arguments_unconfirmed() {
        assert_eq!(
            SpunProfileInput::new(Vec::new(), Some(axis())).unwrap_err(),
            SketchError::InvalidArgument("entities")
        );
        assert_eq!(
            SpunProfileInput::new(vec![SpunProfileEntityArg::Body], None).unwrap_err(),
            SketchError::InvalidParameter("axis")
        );
        assert_eq!(
            SpunProfileInput::new(
                vec![SpunProfileEntityArg::Body],
                Some(SpunProfileAxisArg::NonLinearEdge)
            )
            .unwrap_err(),
            SketchError::InvalidArgument("axis")
        );
    }
}
