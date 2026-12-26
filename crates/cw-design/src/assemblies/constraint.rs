//! Assembly constraint definitions (design-structure.md §13.1–§13.3).
//!
//! A definition made by `AssemblyConstraintDefinitions.add*` or by the `create*Definition`
//! members of a set's constraints is temporary: it holds its entities and value inputs
//! and is checked only for the kinds of its entities. Its offset and angle are value
//! inputs (`offsetValue`, `angleValue`); once added, they become model parameters.

use crate::construction::{ConstructionEntity, ConstructionKind, CurveGeometry, SurfaceGeometry};
use crate::error::{DesignError, DesignResult, api};
use crate::types::ValueInput;

/// `AssemblyConstraintTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum ConstraintType {
    /// Align.
    Align = 0,
    /// Angle.
    Angle = 1,
    /// Centered.
    Centered = 2,
    /// Tangent.
    Tangent = 3,
}

impl ConstraintType {
    /// The API value.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

fn bad(message: &str) -> DesignError {
    DesignError::bad_call(message)
}

/// Whether an entity may be one side of an align definition: a planar, cylindrical or
/// toroidal face, a linear, circular or elliptical edge, a vertex, a sketch line, arc,
/// ellipse or point, or a construction plane, axis or point.
#[must_use]
pub fn is_align_entity(e: &ConstructionEntity) -> bool {
    match e {
        ConstructionEntity::Face(f) => matches!(
            f.surface,
            SurfaceGeometry::Plane(_)
                | SurfaceGeometry::Cylinder { .. }
                | SurfaceGeometry::Torus { .. }
        ),
        ConstructionEntity::Edge(ed) => !matches!(ed.curve, CurveGeometry::Nurbs { .. }),
        ConstructionEntity::SketchCurve(c) => !matches!(c.curve, CurveGeometry::Nurbs { .. }),
        ConstructionEntity::Vertex(_)
        | ConstructionEntity::SketchPoint(_)
        | ConstructionEntity::Construction(_) => true,
        _ => false,
    }
}

/// Whether an entity defines an axis for an angle definition: a planar, cylindrical or
/// toroidal face, a linear, circular or elliptical edge, a sketch line, arc or ellipse, or
/// a construction plane or axis.
#[must_use]
pub fn is_angle_entity(e: &ConstructionEntity) -> bool {
    match e {
        ConstructionEntity::Face(f) => matches!(
            f.surface,
            SurfaceGeometry::Plane(_)
                | SurfaceGeometry::Cylinder { .. }
                | SurfaceGeometry::Torus { .. }
        ),
        ConstructionEntity::Edge(ed) => !matches!(ed.curve, CurveGeometry::Nurbs { .. }),
        ConstructionEntity::SketchCurve(c) => !matches!(c.curve, CurveGeometry::Nurbs { .. }),
        ConstructionEntity::Construction(k) => k.kind != ConstructionKind::Point,
        _ => false,
    }
}

/// Whether an entity may be the reference of an angle definition: a planar face, a
/// linear, circular or elliptical edge, a sketch line, arc or ellipse, or a profile.
#[must_use]
pub fn is_angle_reference(e: &ConstructionEntity) -> bool {
    match e {
        ConstructionEntity::Face(f) => matches!(f.surface, SurfaceGeometry::Plane(_)),
        ConstructionEntity::Edge(ed) => !matches!(ed.curve, CurveGeometry::Nurbs { .. }),
        ConstructionEntity::SketchCurve(c) => !matches!(c.curve, CurveGeometry::Nurbs { .. }),
        ConstructionEntity::Profile(_) => true,
        _ => false,
    }
}

/// Whether an entity may be one side of a tangent definition: a face or an edge.
#[must_use]
pub const fn is_tangent_entity(e: &ConstructionEntity) -> bool {
    matches!(e, ConstructionEntity::Face(_) | ConstructionEntity::Edge(_))
}

/// Whether an entity may be one plane of a centered-plane definition: a planar face, a
/// construction plane or a profile.
fn is_centered_plane(e: &ConstructionEntity) -> bool {
    match e {
        ConstructionEntity::Face(f) => matches!(f.surface, SurfaceGeometry::Plane(_)),
        ConstructionEntity::Construction(k) => k.kind == ConstructionKind::Plane,
        ConstructionEntity::Profile(_) => true,
        _ => false,
    }
}

/// Whether an entity may be the single-entity side of a centered definition: a planar
/// face, a construction plane, an edge, a vertex, a profile, a sketch point or a sketch
/// curve that is not a spline.
#[must_use]
pub fn is_centered_single(e: &ConstructionEntity) -> bool {
    match e {
        ConstructionEntity::Face(f) => matches!(f.surface, SurfaceGeometry::Plane(_)),
        ConstructionEntity::Construction(k) => k.kind == ConstructionKind::Plane,
        ConstructionEntity::SketchCurve(c) => !matches!(c.curve, CurveGeometry::Nurbs { .. }),
        ConstructionEntity::Edge(_)
        | ConstructionEntity::Vertex(_)
        | ConstructionEntity::Profile(_)
        | ConstructionEntity::SketchPoint(_) => true,
        _ => false,
    }
}

/// `AssemblyConstraintCenteredPlaneDefinition`: the midplane of two planes.
#[derive(Clone, Debug, PartialEq)]
pub struct CenteredPlane {
    /// `planeOne`.
    pub plane_one: ConstructionEntity,
    /// `planeTwo`.
    pub plane_two: ConstructionEntity,
    /// The secondary bias point of this side.
    pub bias: Option<[f64; 3]>,
}

impl CenteredPlane {
    /// `AssemblyConstraintCenteredPlaneDefinition.create(planeOne, planeTwo)`: planar
    /// faces, construction planes or profiles (profiles only in a parametric design).
    ///
    /// # Errors
    /// Code 3 for a null plane or one of the wrong kind, and for a profile in a direct
    /// design.
    pub fn create(
        plane_one: Option<&ConstructionEntity>,
        plane_two: Option<&ConstructionEntity>,
        parametric: bool,
    ) -> DesignResult<Self> {
        api(|| {
            let (Some(a), Some(b)) = (plane_one, plane_two) else {
                return Err(bad("both planes are required"));
            };
            for p in [a, b] {
                if !is_centered_plane(p) {
                    return Err(bad(
                        "a plane must be a planar face, a construction plane or a profile",
                    ));
                }
                if !parametric && matches!(p, ConstructionEntity::Profile(_)) {
                    return Err(bad("profiles are only accepted in a parametric design"));
                }
            }
            Ok(Self {
                plane_one: a.clone(),
                plane_two: b.clone(),
                bias: None,
            })
        })
    }
}

/// One side of a centered definition.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum CenteredSide {
    /// The midplane of two planes.
    Midplane(Box<CenteredPlane>),
    /// A single entity.
    Single(ConstructionEntity),
}

impl CenteredSide {
    fn is_midplane(&self) -> bool {
        matches!(self, Self::Midplane(_))
    }
}

/// `AssemblyConstraintLimits` of a temporary definition.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct InputLimits {
    /// `isMinimumValueEnabled`.
    pub minimum_enabled: bool,
    /// `isMaximumValueEnabled`.
    pub maximum_enabled: bool,
    /// `isRestValue`.
    pub rest: bool,
    /// `minimumValue`.
    pub minimum: Option<ValueInput>,
    /// `maximumValue`.
    pub maximum: Option<ValueInput>,
}

/// What a definition is.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum DefinitionKind {
    /// Align: two entities and an offset.
    Align {
        /// `entityOne`.
        one: ConstructionEntity,
        /// `entityTwo`.
        two: ConstructionEntity,
        /// `offsetValue`.
        offset: ValueInput,
        /// `constraintLimits`.
        limits: InputLimits,
    },
    /// Angle: two axis-defining entities and an angle.
    Angle {
        /// `entityOne`.
        one: ConstructionEntity,
        /// `entityTwo`.
        two: ConstructionEntity,
        /// `angleReferenceEntity`.
        reference: Option<ConstructionEntity>,
        /// `angleValue`.
        angle: ValueInput,
        /// `constraintLimits`.
        limits: InputLimits,
    },
    /// Centered: two sides, at least one of them a midplane.
    Centered {
        /// `componentOneGeometry`.
        one: CenteredSide,
        /// `componentTwoGeometry`.
        two: CenteredSide,
    },
    /// Tangent: two faces or edges.
    Tangent {
        /// `entityOne`.
        one: ConstructionEntity,
        /// `entityTwo`.
        two: ConstructionEntity,
        /// `isAllFaces`.
        all_faces: bool,
    },
}

/// A temporary assembly constraint definition.
#[derive(Clone, Debug, PartialEq)]
pub struct ConstraintDefinition {
    /// What it is.
    pub kind: DefinitionKind,
    /// `name` (`None` until set: the constraint gets its default name).
    pub name: Option<String>,
    /// `isFlipped`.
    pub flipped: bool,
    /// The bias points (`setBiasPoints`).
    pub bias: Option<([f64; 3], [f64; 3])>,
}

impl ConstraintDefinition {
    fn new(kind: DefinitionKind) -> Self {
        Self {
            kind,
            name: None,
            flipped: false,
            bias: None,
        }
    }

    /// `constraintType`.
    #[must_use]
    pub const fn constraint_type(&self) -> ConstraintType {
        match self.kind {
            DefinitionKind::Align { .. } => ConstraintType::Align,
            DefinitionKind::Angle { .. } => ConstraintType::Angle,
            DefinitionKind::Centered { .. } => ConstraintType::Centered,
            DefinitionKind::Tangent { .. } => ConstraintType::Tangent,
        }
    }

    /// `isTemporary`: always true for a detached definition.
    #[must_use]
    pub const fn is_temporary(&self) -> bool {
        true
    }

    /// An align definition.
    ///
    /// # Errors
    /// Code 3 for a null entity or offset, or an entity of the wrong kind.
    pub fn align(
        one: Option<&ConstructionEntity>,
        two: Option<&ConstructionEntity>,
        offset: Option<&ValueInput>,
    ) -> DesignResult<Self> {
        api(|| {
            let (a, b) = pair(one, two, is_align_entity)?;
            let offset = offset.ok_or_else(|| bad("the offset is required"))?;
            Ok(Self::new(DefinitionKind::Align {
                one: a,
                two: b,
                offset: offset.clone(),
                limits: InputLimits::default(),
            }))
        })
    }

    /// An angle definition (`angleValue` 0 when no angle is given).
    ///
    /// # Errors
    /// Code 3 for a null entity or an entity that does not define an axis.
    pub fn angle(
        one: Option<&ConstructionEntity>,
        two: Option<&ConstructionEntity>,
        angle: Option<&ValueInput>,
    ) -> DesignResult<Self> {
        api(|| {
            let (a, b) = pair(one, two, is_angle_entity)?;
            Ok(Self::new(DefinitionKind::Angle {
                one: a,
                two: b,
                reference: None,
                angle: angle.cloned().unwrap_or(ValueInput::Real(0.0)),
                limits: InputLimits::default(),
            }))
        })
    }

    /// A centered definition.
    ///
    /// # Errors
    /// Code 3 for a null side, a single side of the wrong kind, or when neither side is a
    /// midplane.
    pub fn centered(one: Option<&CenteredSide>, two: Option<&CenteredSide>) -> DesignResult<Self> {
        api(|| {
            let (Some(a), Some(b)) = (one, two) else {
                return Err(bad("both sides are required"));
            };
            for s in [a, b] {
                if let CenteredSide::Single(e) = s
                    && !is_centered_single(e)
                {
                    return Err(bad("the geometry cannot be centered"));
                }
            }
            if !a.is_midplane() && !b.is_midplane() {
                return Err(bad("at least one side must be a centered plane definition"));
            }
            Ok(Self::new(DefinitionKind::Centered {
                one: a.clone(),
                two: b.clone(),
            }))
        })
    }

    /// A tangent definition.
    ///
    /// # Errors
    /// Code 3 for a null entity or one that is neither a face nor an edge.
    pub fn tangent(
        one: Option<&ConstructionEntity>,
        two: Option<&ConstructionEntity>,
    ) -> DesignResult<Self> {
        api(|| {
            let (a, b) = pair(one, two, is_tangent_entity)?;
            Ok(Self::new(DefinitionKind::Tangent {
                one: a,
                two: b,
                all_faces: false,
            }))
        })
    }

    /// `setBiasPoints(pointOne, pointTwo)`.
    pub fn set_bias_points(&mut self, one: [f64; 3], two: [f64; 3]) -> bool {
        self.bias = Some((one, two));
        true
    }

    /// `offsetValue` of an align definition.
    #[must_use]
    pub const fn offset_value(&self) -> Option<&ValueInput> {
        match &self.kind {
            DefinitionKind::Align { offset, .. } => Some(offset),
            _ => None,
        }
    }

    /// `offsetValue` setter of an align definition.
    ///
    /// # Errors
    /// Code 3 for a null value or a definition that is not an align.
    pub fn set_offset_value(&mut self, value: Option<&ValueInput>) -> DesignResult<bool> {
        api(|| {
            let v = value.ok_or_else(|| bad("the value is required"))?;
            let DefinitionKind::Align { offset, .. } = &mut self.kind else {
                return Err(bad("the definition is not an align"));
            };
            *offset = v.clone();
            Ok(true)
        })
    }

    /// `angleValue` of an angle definition.
    #[must_use]
    pub const fn angle_value(&self) -> Option<&ValueInput> {
        match &self.kind {
            DefinitionKind::Angle { angle, .. } => Some(angle),
            _ => None,
        }
    }

    /// `angleValue` setter of an angle definition.
    ///
    /// # Errors
    /// Code 3 for a null value or a definition that is not an angle.
    pub fn set_angle_value(&mut self, value: Option<&ValueInput>) -> DesignResult<bool> {
        api(|| {
            let v = value.ok_or_else(|| bad("the value is required"))?;
            let DefinitionKind::Angle { angle, .. } = &mut self.kind else {
                return Err(bad("the definition is not an angle"));
            };
            *angle = v.clone();
            Ok(true)
        })
    }

    /// `angleReferenceEntity` setter: setting it resets `isFlipped` to false.
    ///
    /// # Errors
    /// Code 3 for an entity of the wrong kind or a definition that is not an angle.
    pub fn set_angle_reference(
        &mut self,
        entity: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            if let Some(e) = entity
                && !is_angle_reference(e)
            {
                return Err(bad("the reference must define an axis"));
            }
            let DefinitionKind::Angle { reference, .. } = &mut self.kind else {
                return Err(bad("the definition is not an angle"));
            };
            *reference = entity.cloned();
            self.flipped = false;
            Ok(true)
        })
    }

    /// `isAllFaces` setter of a tangent definition.
    ///
    /// # Errors
    /// Code 3 for a definition that is not a tangent.
    pub fn set_all_faces(&mut self, value: bool) -> DesignResult<bool> {
        api(|| {
            let DefinitionKind::Tangent { all_faces, .. } = &mut self.kind else {
                return Err(bad("the definition is not a tangent"));
            };
            *all_faces = value;
            Ok(true)
        })
    }

    /// `setSecondaryBiasPoints(one, two)` of a centered definition: only sides that are
    /// midplanes take a point.
    ///
    /// # Errors
    /// Code 3 for a definition that is not centered, or a point given for a side that is
    /// not a midplane.
    pub fn set_secondary_bias_points(
        &mut self,
        one: Option<[f64; 3]>,
        two: Option<[f64; 3]>,
    ) -> DesignResult<bool> {
        api(|| {
            let DefinitionKind::Centered { one: a, two: b } = &mut self.kind else {
                return Err(bad("the definition is not centered"));
            };
            for (side, point) in [(&*a, one), (&*b, two)] {
                if point.is_some() && !side.is_midplane() {
                    return Err(bad("only a two-plane side takes a bias point"));
                }
            }
            for (side, point) in [(a, one), (b, two)] {
                if let (CenteredSide::Midplane(m), Some(p)) = (side, point) {
                    m.bias = Some(p);
                }
            }
            Ok(true)
        })
    }

    /// The limits of an align or angle definition.
    #[must_use]
    pub const fn limits(&self) -> Option<&InputLimits> {
        match &self.kind {
            DefinitionKind::Align { limits, .. } | DefinitionKind::Angle { limits, .. } => {
                Some(limits)
            }
            _ => None,
        }
    }

    /// The limits of an align or angle definition, for editing.
    pub const fn limits_mut(&mut self) -> Option<&mut InputLimits> {
        match &mut self.kind {
            DefinitionKind::Align { limits, .. } | DefinitionKind::Angle { limits, .. } => {
                Some(limits)
            }
            _ => None,
        }
    }
}

fn pair(
    one: Option<&ConstructionEntity>,
    two: Option<&ConstructionEntity>,
    accept: fn(&ConstructionEntity) -> bool,
) -> DesignResult<(ConstructionEntity, ConstructionEntity)> {
    let (Some(a), Some(b)) = (one, two) else {
        return Err(bad("both entities are required"));
    };
    if !accept(a) || !accept(b) {
        return Err(bad("an entity is of a kind this constraint does not take"));
    }
    Ok((a.clone(), b.clone()))
}

/// `AssemblyConstraintDefinitions` of a set input: the temporary definitions in order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ConstraintDefinitions {
    items: Vec<ConstraintDefinition>,
}

impl ConstraintDefinitions {
    /// `addAlign(entityOne, entityTwo, offset)`.
    ///
    /// # Errors
    /// As [`ConstraintDefinition::align`].
    pub fn add_align(
        &mut self,
        one: Option<&ConstructionEntity>,
        two: Option<&ConstructionEntity>,
        offset: Option<&ValueInput>,
    ) -> DesignResult<usize> {
        let d = ConstraintDefinition::align(one, two, offset)?;
        Ok(self.push(d))
    }

    /// `addAngle(entityOne, entityTwo, angle)`.
    ///
    /// # Errors
    /// As [`ConstraintDefinition::angle`].
    pub fn add_angle(
        &mut self,
        one: Option<&ConstructionEntity>,
        two: Option<&ConstructionEntity>,
        angle: Option<&ValueInput>,
    ) -> DesignResult<usize> {
        let d = ConstraintDefinition::angle(one, two, angle)?;
        Ok(self.push(d))
    }

    /// `addCentered(componentOneGeometry, componentTwoGeometry)`.
    ///
    /// # Errors
    /// As [`ConstraintDefinition::centered`].
    pub fn add_centered(
        &mut self,
        one: Option<&CenteredSide>,
        two: Option<&CenteredSide>,
    ) -> DesignResult<usize> {
        let d = ConstraintDefinition::centered(one, two)?;
        Ok(self.push(d))
    }

    /// `addTangent(entityOne, entityTwo)`.
    ///
    /// # Errors
    /// As [`ConstraintDefinition::tangent`].
    pub fn add_tangent(
        &mut self,
        one: Option<&ConstructionEntity>,
        two: Option<&ConstructionEntity>,
    ) -> DesignResult<usize> {
        let d = ConstraintDefinition::tangent(one, two)?;
        Ok(self.push(d))
    }

    fn push(&mut self, d: ConstraintDefinition) -> usize {
        self.items.push(d);
        self.items.len() - 1
    }

    /// `remove(definition)`.
    ///
    /// # Errors
    /// Code 3 for an index that names no definition.
    pub fn remove(&mut self, index: usize) -> DesignResult<bool> {
        api(|| {
            if index >= self.items.len() {
                return Err(bad("the definition is not in the collection"));
            }
            self.items.remove(index);
            Ok(true)
        })
    }

    /// `item(index)`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&ConstraintDefinition> {
        self.items.get(index)
    }

    /// `item(index)`, for editing.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut ConstraintDefinition> {
        self.items.get_mut(index)
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// The definitions in order.
    #[must_use]
    pub fn as_slice(&self) -> &[ConstraintDefinition] {
        &self.items
    }
}

/// `AssemblyConstraintSetInput`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ConstraintSetInput {
    /// `assemblyConstraintDefinitions`.
    pub definitions: ConstraintDefinitions,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construction::entity::Target;
    use crate::construction::{ConstructionKey, PlaneFrame};
    use crate::error::ErrorCode;

    fn plane() -> ConstructionEntity {
        ConstructionEntity::Plane(PlaneFrame::XY)
    }

    fn construction(kind: ConstructionKind) -> ConstructionEntity {
        ConstructionEntity::Construction(ConstructionKey {
            design: 1,
            kind,
            target: Target::User(7),
            context: Vec::new(),
        })
    }

    #[test]
    fn null_entities_and_wrong_kinds_are_refused_with_code_3() {
        let p = construction(ConstructionKind::Plane);
        let e =
            ConstraintDefinition::align(Some(&p), None, Some(&ValueInput::Real(0.0))).unwrap_err();
        assert_eq!(e.code(), ErrorCode::BadApiCall);
        let e = ConstraintDefinition::align(Some(&p), Some(&p), None).unwrap_err();
        assert_eq!(e.code(), ErrorCode::BadApiCall);
        // A transient plane is not an assembly entity.
        let e = ConstraintDefinition::align(Some(&plane()), Some(&p), Some(&ValueInput::Real(0.0)))
            .unwrap_err();
        assert_eq!(e.code(), ErrorCode::BadApiCall);
        // A construction point defines no axis.
        let pt = construction(ConstructionKind::Point);
        assert!(ConstraintDefinition::angle(Some(&pt), Some(&p), None).is_err());
        assert!(
            ConstraintDefinition::align(Some(&pt), Some(&p), Some(&ValueInput::Real(0.0))).is_ok()
        );
        assert!(ConstraintDefinition::tangent(Some(&p), Some(&p)).is_err());
    }

    #[test]
    fn a_new_angle_definition_reads_zero_and_a_reference_clears_the_flip() {
        let a = construction(ConstructionKind::Axis);
        let mut d = ConstraintDefinition::angle(Some(&a), Some(&a), None).unwrap();
        assert_eq!(d.angle_value(), Some(&ValueInput::Real(0.0)));
        assert_eq!(d.constraint_type(), ConstraintType::Angle);
        assert!(d.is_temporary());
        d.flipped = true;
        // A construction axis is not a valid reference.
        assert!(d.set_angle_reference(Some(&a)).is_err());
        assert!(d.flipped);
        assert!(d.set_angle_reference(None).unwrap());
        assert!(!d.flipped);
        assert!(d.set_offset_value(Some(&ValueInput::Real(1.0))).is_err());
    }

    #[test]
    fn a_centered_definition_needs_a_midplane_side() {
        let p = construction(ConstructionKind::Plane);
        let single = CenteredSide::Single(p.clone());
        assert!(ConstraintDefinition::centered(Some(&single), Some(&single)).is_err());
        let mid = CenteredSide::Midplane(Box::new(
            CenteredPlane::create(Some(&p), Some(&p), false).unwrap(),
        ));
        let mut d = ConstraintDefinition::centered(Some(&mid), Some(&single)).unwrap();
        assert!(d.set_secondary_bias_points(None, Some([0.0; 3])).is_err());
        assert!(
            d.set_secondary_bias_points(Some([1.0, 2.0, 3.0]), None)
                .unwrap()
        );
        let DefinitionKind::Centered {
            one: CenteredSide::Midplane(m),
            ..
        } = &d.kind
        else {
            panic!("centered");
        };
        assert_eq!(m.bias, Some([1.0, 2.0, 3.0]));
        // A construction axis is not a plane.
        let a = construction(ConstructionKind::Axis);
        assert!(CenteredPlane::create(Some(&a), Some(&p), true).is_err());
    }

    #[test]
    fn definitions_are_kept_in_order_and_can_be_removed() {
        let p = construction(ConstructionKind::Plane);
        let a = construction(ConstructionKind::Axis);
        let mut defs = ConstraintDefinitions::default();
        defs.add_align(Some(&p), Some(&p), Some(&ValueInput::Real(1.0)))
            .unwrap();
        defs.add_angle(Some(&a), Some(&p), Some(&ValueInput::Real(0.5)))
            .unwrap();
        assert_eq!(defs.count(), 2);
        assert!(defs.remove(5).is_err());
        assert!(defs.remove(0).unwrap());
        assert_eq!(
            defs.item(0).unwrap().constraint_type(),
            ConstraintType::Angle
        );
    }
}
