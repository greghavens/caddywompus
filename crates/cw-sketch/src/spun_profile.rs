//! §16 spun profile — the input data model with its constructor and setter gates.
//!
//! `Sketch.createSpunProfileInput(entities, axis)` (§16.1) only constructs the input: the
//! constructor stores the defaults and runs the axis setter, then the entities setter, so
//! a gate failure fails the whole call (code 3, null result) and a bad axis is reported
//! before bad entities. The entity **types**, null entries and the perpendicular-axis rule
//! are checked later, by `createSpunProfile` (§16.3) — not by the constructor.
//!
//! # Not modelled: the compute arm
//!
//! `Sketch.createSpunProfile` (§16.3) computes the silhouette of bodies and faces and
//! inserts it the way a projection does. It needs the B-Rep model — BRepBody/BRepFace
//! entities, BRepEdge axes, projection — which cw-sketch does not carry, so only the input
//! object lives here. The argument enums below carry the spec's type tags; the
//! geometry-carrying variants stand in for BRep sources.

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
    /// A null entry: kept in place by the setter; `createSpunProfile` rejects it.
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

/// The setter's lower bound (§16.2): values not at least 1e-6 cm (NaN included) fail
/// code 3.
pub const MIN_SPUN_TOLERANCE_CM: f64 = 1e-6;

/// [`Sketch.createSpunProfileInput`](§16.1)'s input: the spin entities, the axis and
/// the four spin flags. The constructor runs the two value setters (§16.1), so the
/// gates live in [`SpunProfileInput::set_entities`] and [`SpunProfileInput::set_axis`].
#[derive(Clone, Debug, PartialEq)]
pub struct SpunProfileInput {
    /// §16.1/§16.2: BRepBody/BRepFace objects, null entries kept in place.
    entities: Vec<SpunProfileEntityArg>,
    /// §16.2: the spin axis; never null after construction (the setter rejects null).
    axis: Option<SpunProfileAxisArg>,
    /// §16.2: true (the default) projects the axis onto the sketch plane before
    /// spinning; false spins about the actual 3D axis.
    is_axis_projected: bool,
    /// §16.2: the silhouette tolerance in cm (default 0.001; the setter rejects below
    /// 1e-6).
    tolerance: f64,
    /// §16.2: false (the default); true puts the result in the half-plane across the
    /// axis from the default.
    flip_result: bool,
    /// §16.2: true (the default) closes an open result with a segment along the axis,
    /// so it is ready to revolve.
    is_centerline_added: bool,
}

impl SpunProfileInput {
    /// `createSpunProfileInput(entities, axis)` (§16.1): stores the defaults, then runs
    /// the axis setter and the entities setter in that order, so either gate fails the
    /// whole call (code 3, null result) and the axis failure wins when both are bad.
    ///
    /// # Errors
    /// Code 3 when `axis` is null or a non-linear BRepEdge, then when `entities` is
    /// empty (an array of nulls is accepted).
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
        input.set_axis(axis)?;
        input.set_entities(entities)?;
        Ok(input)
    }

    /// `entities` setter (§16.2, get/set). Every entry is stored in order, null entries
    /// included; only an empty array fails. A rejected value leaves the input unchanged.
    ///
    /// # Errors
    /// Code 3 (`InvalidArgument("spun_entities")`) for an empty array.
    pub fn set_entities(&mut self, entities: Vec<SpunProfileEntityArg>) -> Result<(), SketchError> {
        if entities.is_empty() {
            return Err(SketchError::InvalidArgument("spun_entities"));
        }
        self.entities = entities;
        Ok(())
    }

    /// `entities` getter (§16.2): the stored entities, null slots included.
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
    /// Code 3: `InvalidArgument("spun_axis")` for null, `InvalidArgument
    /// ("spun_axis_not_linear")` for a non-linear edge.
    pub fn set_axis(&mut self, axis: Option<SpunProfileAxisArg>) -> Result<(), SketchError> {
        let Some(axis) = axis else {
            return Err(SketchError::InvalidArgument("spun_axis"));
        };
        if matches!(axis, SpunProfileAxisArg::NonLinearEdge) {
            return Err(SketchError::InvalidArgument("spun_axis_not_linear"));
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

    /// `tolerance` setter (§16.2): accepted only when at least 1e-6 cm, so NaN fails and
    /// +∞ passes; the message names the limit as 0.000001. A rejected value leaves the
    /// input unchanged.
    ///
    /// # Errors
    /// Code 3 (`InvalidArgument("spun_tolerance")`) unless `tolerance >= 1e-6`.
    pub fn set_tolerance(&mut self, tolerance: f64) -> Result<(), SketchError> {
        if tolerance.is_nan() || tolerance < MIN_SPUN_TOLERANCE_CM {
            return Err(SketchError::InvalidArgument("spun_tolerance"));
        }
        self.tolerance = tolerance;
        Ok(())
    }

    /// `flipResult` getter (§16.2; default false).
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

    /// §16.2's defaults: isAxisProjected true, tolerance 0.001 cm, flipResult false,
    /// isCenterlineAdded true.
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

    /// §16.1's constructor gates: the axis first, then the entities; null entries are
    /// kept in place and an all-null array passes.
    #[test]
    fn constructor_gates() {
        assert_eq!(
            SpunProfileInput::new(Vec::new(), None).unwrap_err(),
            SketchError::InvalidArgument("spun_axis")
        );
        let err = SpunProfileInput::new(Vec::new(), Some(axis())).unwrap_err();
        assert_eq!(err, SketchError::InvalidArgument("spun_entities"));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(
            SpunProfileInput::new(
                vec![SpunProfileEntityArg::Body],
                Some(SpunProfileAxisArg::NonLinearEdge)
            )
            .unwrap_err(),
            SketchError::InvalidArgument("spun_axis_not_linear")
        );
        let nulls = SpunProfileInput::new(
            vec![SpunProfileEntityArg::Null, SpunProfileEntityArg::Null],
            Some(axis()),
        )
        .unwrap();
        assert_eq!(
            nulls.entities(),
            &[SpunProfileEntityArg::Null, SpunProfileEntityArg::Null]
        );
        // The entity types and the perpendicular rule are the compute arm's checks
        // (§16.1), so every entity tag and the Unsupported axis pass here.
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

    /// Null entries stay in their slots; a rejected setter leaves the previous value.
    #[test]
    fn null_entries_stay_and_rejections_leave_the_input_unchanged() {
        let mut input = SpunProfileInput::new(
            vec![
                SpunProfileEntityArg::Body,
                SpunProfileEntityArg::Null,
                SpunProfileEntityArg::Face,
            ],
            Some(axis()),
        )
        .unwrap();
        assert_eq!(
            input.entities(),
            &[
                SpunProfileEntityArg::Body,
                SpunProfileEntityArg::Null,
                SpunProfileEntityArg::Face
            ]
        );
        assert_eq!(
            input.set_entities(Vec::new()).unwrap_err(),
            SketchError::InvalidArgument("spun_entities")
        );
        assert_eq!(input.entities().len(), 3);
        assert_eq!(
            input.set_axis(None).unwrap_err(),
            SketchError::InvalidArgument("spun_axis")
        );
        assert_eq!(input.axis(), Some(&axis()));
        assert!(
            input
                .set_axis(Some(SpunProfileAxisArg::NonLinearEdge))
                .is_err()
        );
        assert_eq!(input.axis(), Some(&axis()));
        input
            .set_entities(vec![SpunProfileEntityArg::Null])
            .unwrap();
        assert_eq!(input.entities(), &[SpunProfileEntityArg::Null]);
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
        let err = input.set_tolerance(9.99e-7).unwrap_err();
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert!(err.message().contains("0.000001"), "{}", err.message());
        assert!(input.set_tolerance(f64::NAN).is_err());
        assert_eq!(input.tolerance(), 0.5);
        assert!(input.set_tolerance(f64::INFINITY).is_ok());
        assert_eq!(input.tolerance(), f64::INFINITY);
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

    /// The three setter failures carry distinct messages.
    #[test]
    fn gate_messages_are_distinct() {
        let messages = [
            SketchError::InvalidArgument("spun_axis").message(),
            SketchError::InvalidArgument("spun_axis_not_linear").message(),
            SketchError::InvalidArgument("spun_entities").message(),
        ];
        assert_ne!(messages[0], messages[1]);
        assert_ne!(messages[1], messages[2]);
        assert_ne!(messages[0], messages[2]);
    }
}
