//! The extent definitions (§4.1–4.5 in features-a-l.md; §8, §13, §15 in features-m-z.md).
//!
//! [`ExtentDefinition`] is the abstract base: `parentFeature` returns the feature the
//! definition belongs to, or **null** for a standalone definition (one made by a static
//! `create`). Modifying a definition that is attached to a feature recomputes that feature
//! (§4.1) — the setters here return the settled result and the owning component marks the
//! parent feature for recompute when `parent` is `Some`.
//!
//! The `Base`-typed members (`offset`, `distance`) follow §1.7: a standalone definition
//! returns a [`ValueInput`]; once attached to a feature the same member returns the
//! owning feature's [`ModelParameter`](`crate::parameter::ModelParameter`), resolved
//! through [`ExtentOwner`]. The attached getters that the spec pins to a concrete role
//! (SymmetricExtentDefinition's taper, ToEntityExtentDefinition's side offsets) read the
//! owner's parameter by that role and fail with code 2 when it is missing.
//!
//! The retired classes (`OneSideToExtentDefinition`, `TwoSidesDistanceExtentDefinition`,
//! `TwoSidesToExtentDefinition`) keep their settled members; the API still exposes them.

use crate::component::ComponentId;
use crate::error::FeatureError;
use crate::feature::FeatureClass;
use crate::feature::FeatureId;
use crate::parameter::ParamId;

/// An extent definition, addressed by this id. Ids are allocated by the owning component's
/// extent arena and carry that component's id (finding 2: owner-qualified handles). The
/// allocation index is wide (u64) and checked on allocation (finding 14).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ExtentId(pub(crate) ComponentId, pub(crate) u64);

impl ExtentId {
    /// The raw allocation index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u64 {
        self.1
    }

    /// The component that allocated this id.
    #[inline]
    #[must_use]
    pub const fn component(self) -> ComponentId {
        self.0
    }
}

/// `ExtentDirections` (§2): the through-all direction relative to the sketch or face
/// normal.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ExtentDirection {
    #[default]
    Positive = 0,
    Negative = 1,
    Symmetric = 2,
}

impl ExtentDirection {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

/// The entity classes the extent members accept. `ToEntityExtentDefinition.entity` accepts
/// exactly `ConstructionPlane`, `Profile`, `BRepFace`, `BRepBody` and `BRepVertex`, tested
/// in that order; anything else fails (m-z §15). `FromEntityStartDefinition.entity` accepts
/// a `ConstructionPlane` or a `BRepFace` (§4.5).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ExtentEntity {
    ConstructionPlane,
    Profile,
    BRepFace,
    BRepBody,
    BRepVertex,
    /// Any other class: the entity setter rejects it.
    Other,
}

impl ExtentEntity {
    /// Whether the class is one of the five the entity setter accepts.
    #[must_use]
    pub const fn is_accepted(self) -> bool {
        matches!(
            self,
            Self::ConstructionPlane
                | Self::Profile
                | Self::BRepFace
                | Self::BRepBody
                | Self::BRepVertex
        )
    }

    /// Whether `FromEntityStartDefinition.create` accepts this class (a ConstructionPlane
    /// or a BRepFace; §4.5).
    #[must_use]
    pub const fn is_start_entity(self) -> bool {
        matches!(self, Self::ConstructionPlane | Self::BRepFace)
    }
}

/// The typed identity of a geometry entity an extent references (finding 4): the
/// geometry layer's own id for the exact entity, retained with its class context, so two
/// different target faces produce distinct stored inputs. `ExtentEntity` stays the class
/// tag used for validation; the identity adds the typed reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum GeometryIdentity {
    /// A BRep face, by the topology layer's face id.
    Face(cw_topology::FaceId),
    /// A BRep body, by the topology layer's body id.
    Body(cw_topology::BodyId),
    /// A BRep vertex, by the topology layer's vertex id.
    Vertex(cw_topology::VertexId),
    /// A construction plane, by the foundation's opaque plane id (the geometry layer owns
    /// the plane; m-z §8).
    Plane(PlaneId),
}

impl GeometryIdentity {
    /// The entity class this identity belongs to.
    #[must_use]
    pub const fn class(self) -> ExtentEntity {
        match self {
            Self::Face(_) => ExtentEntity::BRepFace,
            Self::Body(_) => ExtentEntity::BRepBody,
            Self::Vertex(_) => ExtentEntity::BRepVertex,
            Self::Plane(_) => ExtentEntity::ConstructionPlane,
        }
    }
}

/// A `ValueInput`: a real (in the internal unit of the member — cm for lengths) or an
/// expression string evaluated through `cw-expr` (§1.7).
#[derive(Clone, Debug, PartialEq)]
pub enum ValueInput {
    /// A real number in the internal unit (cm for lengths, unitless where the member is
    /// unitless).
    Real(f64),
    /// An expression string.
    Expression(String),
}

impl ValueInput {
    /// The real value, when this is a real.
    #[must_use]
    pub const fn as_real(&self) -> Option<f64> {
        match self {
            Self::Real(v) => Some(*v),
            Self::Expression(_) => None,
        }
    }
}

/// A minimal 3-vector for `ToEntityExtentDefinition.directionHint` (m-z §15: normally
/// null; settles ambiguous cases such as a profile inside a torus). The compute layer
/// supplies the geometry.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vector3D {
    /// X component.
    pub x: f64,
    /// Y component.
    pub y: f64,
    /// Z component.
    pub z: f64,
}

/// An opaque plane id for the `profilePlane` members (m-z §8). The geometry layer owns the
/// planes; the foundation only carries the reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct PlaneId(pub(crate) u32);

impl PlaneId {
    /// The raw allocation index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u32 {
        self.0
    }

    /// Builds a plane id from its raw allocation index (the geometry layer
    /// owns the ids; the foundation carries the reference — the same
    /// raw-constructor shape as the cw_topology id types).
    #[inline]
    #[must_use]
    pub const fn new(index: u32) -> Self {
        Self(index)
    }
}

/// What a `Base`-typed member reads back as (§1.7): a [`ValueInput`] standalone, the
/// owner's `ModelParameter` once attached. `Null` is the settled null read-back (a
/// `ToEntityExtentDefinition` created with a null offset reads back **null**, not a
/// ValueInput of 0).
#[derive(Clone, Debug, PartialEq)]
pub enum BaseMember {
    /// Standalone: the stored value input.
    Standalone(ValueInput),
    /// Attached: the owning feature's parameter.
    Attached(ParamId),
    /// The settled null read-back.
    Null,
}

/// What an attached extent definition needs from its owner feature to answer its members.
/// The component implements this over its feature arena; tests use a mock.
pub trait ExtentOwner {
    /// The owner feature's class.
    fn feature_class(&self) -> FeatureClass;

    /// The owner feature's id (finding 3: attached members resolve the live owner, so a
    /// stale or foreign handle is rejected before the member runs).
    fn feature_id(&self) -> FeatureId;

    /// The extrude's stored flip flag (the attached `ThroughAllExtentDefinition` getter
    /// returns its inverse; m-z §15).
    fn extrude_flip(&self) -> bool;

    /// Writes the extrude's stored flip flag (the attached setter calls the extrude member
    /// with the inverted value). The delegated setter's rejection propagates (finding 3).
    fn set_extrude_flip(&mut self, flip: bool) -> Result<(), FeatureError>;

    /// Marks the owner feature's `recompute_pending` flag (§4.1: modifying an attached
    /// definition recomputes that feature; finding 3).
    fn mark_recompute_pending(&mut self);

    /// The owner's parameter with this role, when it has one. The roles the spec pins:
    /// `"TaperAngle"` (the extrude's taper, read by `SymmetricExtentDefinition.taperAngle`),
    /// `"Side1Offset"` / `"Side2Offset"` (the extrude's side offsets, read by
    /// `ToEntityExtentDefinition.offset`, chosen by the side flag; m-z §15, §24.6), and the
    /// attached distance roles `"AlongDistance"`, `"AgainstDistance"`, `"HoleDepth"` (read
    /// by `DistanceExtentDefinition.distance`, in that order; §24.6, finding 4).
    fn param_by_role(&self, role: &str) -> Option<ParamId>;
}

/// The per-kind stored state of an extent definition.
#[derive(Clone, Debug)]
pub enum ExtentKindData {
    /// `AllExtentDefinition` (§4.2): hole through-all; direction only.
    All { direction: ExtentDirection },
    /// `AngleExtentDefinition` (§4.3): one-sided or symmetric angle.
    Angle {
        symmetric: bool,
        angle: Option<ParamId>,
    },
    /// `DistanceExtentDefinition` (§4.4): a distance extent, standalone or attached.
    Distance {
        symmetric: bool,
        distance: Option<ValueInput>,
        /// Whether the definition stands for side two of its owner: binding it to the
        /// side-two role sets it. Attached to an extrude, false reads `AlongDistance` and
        /// true `AgainstDistance`.
        side_two: bool,
    },
    /// `FromEntityStartDefinition` (§4.5): a start plane from a construction plane or face
    /// plus an offset.
    FromEntityStart {
        entity: Option<ExtentEntity>,
        /// The retained typed identity of the entity (finding 4): the exact plane or face.
        identity: Option<GeometryIdentity>,
        offset: Option<ValueInput>,
    },
    /// `OffsetStartDefinition` (m-z §8): a start plane offset from the profile plane.
    OffsetStart {
        offset: Option<ValueInput>,
        profile_plane: Option<PlaneId>,
    },
    /// `ProfilePlaneStartDefinition` (m-z §8): the start is the profile's sketch plane.
    ProfilePlaneStart { profile_plane: Option<PlaneId> },
    /// `SymmetricExtentDefinition` (m-z §13).
    Symmetric {
        is_full_length: bool,
        distance: Option<ValueInput>,
    },
    /// `ThroughAllExtentDefinition` (m-z §15).
    ThroughAll { positive_direction: bool },
    /// `ToEntityExtentDefinition` (m-z §15).
    ToEntity {
        entity: Option<ExtentEntity>,
        /// The retained typed identity of the entity (finding 4): the exact face, body,
        /// vertex or plane. `Profile` entities carry no typed identity in the foundation.
        identity: Option<GeometryIdentity>,
        offset: Option<ValueInput>,
        is_chained: bool,
        /// Whether the definition stands for side two of its owner: false picks the
        /// side-one offset parameter, true the side-two one. Binding it to the side-two role
        /// sets it.
        /// A fresh object starts false (m-z §15).
        side_two: bool,
        direction_hint: Option<Vector3D>,
        is_minimum_solution: bool,
    },
    /// `OneSideToExtentDefinition` (RETIRED; m-z §8).
    OneSideTo {
        to_entity: Option<ExtentEntity>,
        /// The typed identity of the target (the face, body, vertex or plane itself).
        identity: Option<GeometryIdentity>,
        /// The optional direction hint.
        direction_hint: Option<Vector3D>,
        match_shape: bool,
    },
    /// `TwoSidesAngleExtentDefinition` (m-z §15): read-only view for revolve two-side
    /// angles.
    TwoSidesAngle {
        angle_one: Option<ParamId>,
        angle_two: Option<ParamId>,
    },
    /// `TwoSidesDistanceExtentDefinition` (RETIRED; m-z §15).
    TwoSidesDistance {
        distance_one: Option<ParamId>,
        distance_two: Option<ParamId>,
    },
    /// `TwoSidesToExtentDefinition` (RETIRED; m-z §15).
    TwoSidesTo {
        to_entity_one: Option<ExtentEntity>,
        to_entity_two: Option<ExtentEntity>,
        match_shape: bool,
    },
}

/// An extent definition: the abstract base plus one kind's stored state.
#[derive(Clone, Debug)]
pub struct ExtentDefinition {
    /// The feature this definition belongs to, or `None` for a standalone definition
    /// (one made by a static `create`; §4.1 `parentFeature`).
    pub(crate) parent: Option<FeatureId>,
    /// The kind and its stored state.
    pub(crate) kind: ExtentKindData,
}

impl ExtentDefinition {
    /// The feature this definition belongs to, or `None` for a standalone definition.
    #[must_use]
    pub const fn parent_feature(&self) -> Option<FeatureId> {
        self.parent
    }

    /// The kind's stored state.
    #[must_use]
    pub const fn kind(&self) -> &ExtentKindData {
        &self.kind
    }

    /// Whether this definition is attached to a feature.
    #[must_use]
    pub const fn is_attached(&self) -> bool {
        self.parent.is_some()
    }

    // ---------------------------------------------------------------------
    // AllExtentDefinition (§4.2)
    // ---------------------------------------------------------------------

    /// Builds a hole `AllExtentDefinition` (§4.2) carrying the through-all
    /// direction. The class is hole-only; extrude uses `ThroughAllExtentDefinition`.
    #[must_use]
    pub const fn create_all(direction: ExtentDirection) -> Self {
        Self {
            parent: None,
            kind: ExtentKindData::All { direction },
        }
    }

    /// `AllExtentDefinition.direction`: the through-all direction relative to the sketch
    /// or face normal. The class is used for **hole** through-all extents only; extrude
    /// uses `ThroughAllExtentDefinition` instead. Reached through a feature of another
    /// kind, the member reports `ExtentNotSupported`.
    ///
    /// There is no static `create`: the object is obtained from `HoleFeature`
    /// `.extentDefinition` after `setAllExtent`.
    pub fn all_direction(
        &self,
        owner: Option<&dyn ExtentOwner>,
    ) -> Result<ExtentDirection, FeatureError> {
        let owner = self.resolve_live_owner(owner)?;
        self.require_owner_kind(owner, FeatureClass::Hole)?;
        match &self.kind {
            ExtentKindData::All { direction } => Ok(*direction),
            _ => Err(FeatureError::InternalValidation(
                "All member on a non-All extent",
            )),
        }
    }

    /// `AllExtentDefinition.direction` setter. Hole-only like the getter.
    pub fn set_all_direction(
        &mut self,
        owner: Option<&mut dyn ExtentOwner>,
        direction: ExtentDirection,
    ) -> Result<(), FeatureError> {
        self.resolve_live_owner(owner.as_deref())?;
        self.require_owner_kind(owner.as_deref(), FeatureClass::Hole)?;
        match &mut self.kind {
            ExtentKindData::All { direction: d } => {
                *d = direction;
                // §4.1: the attached mutation recomputes the owning feature (finding 3).
                if let Some(o) = owner {
                    o.mark_recompute_pending();
                }
                Ok(())
            }
            _ => Err(FeatureError::InternalValidation(
                "All member on a non-All extent",
            )),
        }
    }

    // ---------------------------------------------------------------------
    // AngleExtentDefinition (§4.3)
    // ---------------------------------------------------------------------

    /// `AngleExtentDefinition.isSymmetric`: whether the angle applies one-sided or
    /// symmetrically. **For a hole it always reads false and setting it is ignored**
    /// (§4.3); other owners read the stored flag.
    pub fn angle_is_symmetric(
        &self,
        owner: Option<&dyn ExtentOwner>,
    ) -> Result<bool, FeatureError> {
        let owner = self.resolve_live_owner(owner)?;
        match &self.kind {
            ExtentKindData::Angle { symmetric, .. } => {
                if owner.is_some_and(|o| o.feature_class() == FeatureClass::Hole) {
                    Ok(false)
                } else {
                    Ok(*symmetric)
                }
            }
            _ => Err(FeatureError::InternalValidation(
                "Angle member on a non-Angle extent",
            )),
        }
    }

    /// `AngleExtentDefinition.isSymmetric` setter: ignored for a hole owner (§4.3), the
    /// stored flag otherwise.
    pub fn set_angle_is_symmetric(
        &mut self,
        owner: Option<&mut dyn ExtentOwner>,
        symmetric: bool,
    ) -> Result<(), FeatureError> {
        self.resolve_live_owner(owner.as_deref())?;
        match &mut self.kind {
            ExtentKindData::Angle { symmetric: s, .. } => {
                if owner
                    .as_ref()
                    .is_some_and(|o| o.feature_class() == FeatureClass::Hole)
                {
                    Ok(()) // ignored
                } else {
                    *s = symmetric;
                    // §4.1: the attached mutation recomputes the owning feature
                    // (finding 3); an ignored write marks nothing.
                    if let Some(o) = owner {
                        o.mark_recompute_pending();
                    }
                    Ok(())
                }
            }
            _ => Err(FeatureError::InternalValidation(
                "Angle member on a non-Angle extent",
            )),
        }
    }

    /// `AngleExtentDefinition.angle`: the angle `ModelParameter` (§4.3). If the definition
    /// is not symmetric, the sign of the angle chooses the direction. Edit it through the
    /// parameter, never through this object.
    pub fn angle(&self) -> Result<Option<ParamId>, FeatureError> {
        match &self.kind {
            ExtentKindData::Angle { angle, .. } => Ok(*angle),
            _ => Err(FeatureError::InternalValidation(
                "Angle member on a non-Angle extent",
            )),
        }
    }

    // ---------------------------------------------------------------------
    // DistanceExtentDefinition (§4.4)
    // ---------------------------------------------------------------------

    /// `DistanceExtentDefinition.create(distance: ValueInput)` (§4.4): a standalone
    /// definition for `setOneSideExtent`/`setTwoSidesExtent` or `extentOne`/`extentTwo`.
    /// A real value is in cm. Returns null on failure.
    ///
    /// The failure conditions are not settled beyond the null-distance factory rule (code
    /// 2 on the static-factory argument-map path); see `UNCERTAIN.md`.
    pub fn create_distance(distance: Option<ValueInput>) -> Result<Self, FeatureError> {
        let distance = distance.ok_or(FeatureError::FactoryNullArgument("distance"))?;
        Ok(Self {
            parent: None,
            kind: ExtentKindData::Distance {
                symmetric: false,
                distance: Some(distance),
                side_two: false,
            },
        })
    }

    /// `DistanceExtentDefinition.isSymmetric` (§4.4): **hidden, not officially
    /// supported.** For a hole it always reads false and setting it is ignored.
    pub fn distance_is_symmetric(
        &self,
        owner: Option<&dyn ExtentOwner>,
    ) -> Result<bool, FeatureError> {
        let owner = self.resolve_live_owner(owner)?;
        match &self.kind {
            ExtentKindData::Distance { symmetric, .. } => {
                if owner.is_some_and(|o| o.feature_class() == FeatureClass::Hole) {
                    Ok(false)
                } else {
                    Ok(*symmetric)
                }
            }
            _ => Err(FeatureError::InternalValidation(
                "Distance member on a non-Distance extent",
            )),
        }
    }

    /// `DistanceExtentDefinition.isSymmetric` setter: hidden and ignored for a hole owner;
    /// the stored flag otherwise.
    pub fn set_distance_is_symmetric(
        &mut self,
        owner: Option<&mut dyn ExtentOwner>,
        symmetric: bool,
    ) -> Result<(), FeatureError> {
        self.resolve_live_owner(owner.as_deref())?;
        match &mut self.kind {
            ExtentKindData::Distance { symmetric: s, .. } => {
                if owner
                    .as_ref()
                    .is_some_and(|o| o.feature_class() == FeatureClass::Hole)
                {
                    Ok(()) // ignored
                } else {
                    *s = symmetric;
                    // §4.1: the attached mutation recomputes the owning feature
                    // (finding 3); an ignored write marks nothing.
                    if let Some(o) = owner {
                        o.mark_recompute_pending();
                    }
                    Ok(())
                }
            }
            _ => Err(FeatureError::InternalValidation(
                "Distance member on a non-Distance extent",
            )),
        }
    }

    /// `DistanceExtentDefinition.distance` (§4.4): the distance `ModelParameter`. If the
    /// definition is not symmetric, the sign chooses the direction.
    ///
    /// A standalone definition has no parameter: the getter reads null with no error,
    /// whatever value it was created with. Attached to an extrude it reads the side-one
    /// distance (`AlongDistance`) or, for the side-two definition, `AgainstDistance`;
    /// attached to a hole it reads `HoleDepth`. A missing parameter, or any other owner,
    /// is code 2.
    pub fn distance(&self, owner: Option<&dyn ExtentOwner>) -> Result<BaseMember, FeatureError> {
        let owner = self.resolve_live_owner(owner)?;
        match &self.kind {
            ExtentKindData::Distance { side_two, .. } => match owner {
                None => Ok(BaseMember::Null),
                Some(o) => {
                    let role = match o.feature_class() {
                        FeatureClass::Extrude if *side_two => "AgainstDistance",
                        FeatureClass::Extrude => "AlongDistance",
                        FeatureClass::Hole => "HoleDepth",
                        _ => {
                            return Err(FeatureError::InternalValidation(
                                "distance extent attached to an owner without a distance",
                            ));
                        }
                    };
                    self.owner_base_member_roles(Some(o), &[role])
                }
            },
            _ => Err(FeatureError::InternalValidation(
                "Distance member on a non-Distance extent",
            )),
        }
    }

    // ---------------------------------------------------------------------
    // FromEntityStartDefinition (§4.5)
    // ---------------------------------------------------------------------

    /// `FromEntityStartDefinition.create(entity: Base, offset: ValueInput)` (§4.5): the
    /// start of a feature (extrude) as a construction plane or face plus an offset.
    /// `entity` is a ConstructionPlane or a BRepFace (a planar face need not contain the
    /// projected profile). A signed offset is allowed; a positive value moves along the
    /// face's positive normal. Returns null on failure.
    ///
    /// The class names that the start-extent doc comments mention (`EntityStartDefinition`)
    /// differ from this one; `FromEntityStartDefinition` is the real one (§4.5).
    pub fn create_from_entity_start(
        entity: Option<ExtentEntity>,
        offset: Option<ValueInput>,
    ) -> Result<Self, FeatureError> {
        let entity = entity.ok_or(FeatureError::FactoryNullArgument("entity"))?;
        if !entity.is_start_entity() {
            return Err(FeatureError::InvalidArgument("entity"));
        }
        let offset = offset.ok_or(FeatureError::FactoryNullArgument("offset"))?;
        Ok(Self {
            parent: None,
            kind: ExtentKindData::FromEntityStart {
                entity: Some(entity),
                // The typed identity is retained through its setter (finding 4); a fresh
                // definition carries the class tag only.
                identity: None,
                offset: Some(offset),
            },
        })
    }

    /// `FromEntityStartDefinition.offset` (§4.5): a `ValueInput` when standalone; the
    /// `ModelParameter` after the feature is created (§1.7 `Base` pattern).
    pub fn from_entity_start_offset(
        &self,
        owner: Option<&dyn ExtentOwner>,
    ) -> Result<BaseMember, FeatureError> {
        let owner = self.resolve_live_owner(owner)?;
        match &self.kind {
            ExtentKindData::FromEntityStart { offset, .. } => match (&self.parent, offset) {
                (Some(_), _) => self.owner_base_member(owner, "ProfileOffset"),
                (None, Some(v)) => Ok(BaseMember::Standalone(v.clone())),
                (None, None) => Ok(BaseMember::Null),
            },
            _ => Err(FeatureError::InternalValidation(
                "FromEntityStart member on a non-FromEntityStart extent",
            )),
        }
    }

    /// `FromEntityStartDefinition.entity` (§4.5): the start entity, get/set. A planar face
    /// need not contain the projected profile.
    pub fn from_entity_start_entity(&self) -> Result<Option<ExtentEntity>, FeatureError> {
        match &self.kind {
            ExtentKindData::FromEntityStart { entity, .. } => Ok(*entity),
            _ => Err(FeatureError::InternalValidation(
                "FromEntityStart member on a non-FromEntityStart extent",
            )),
        }
    }

    /// `FromEntityStartDefinition.entity` setter. The accepted classes are a
    /// ConstructionPlane or a BRepFace (§4.5).
    pub fn set_from_entity_start_entity(
        &mut self,
        entity: Option<ExtentEntity>,
    ) -> Result<(), FeatureError> {
        let entity = entity.ok_or(FeatureError::NullArgument("entity"))?;
        if !entity.is_start_entity() {
            return Err(FeatureError::InvalidArgument("entity"));
        }
        match &mut self.kind {
            ExtentKindData::FromEntityStart {
                entity: e,
                identity,
                ..
            } => {
                *e = Some(entity);
                // A class change drops a typed identity that no longer matches (finding 4).
                if identity.is_some_and(|i| i.class() != entity) {
                    *identity = None;
                }
                Ok(())
            }
            _ => Err(FeatureError::InternalValidation(
                "FromEntityStart member on a non-FromEntityStart extent",
            )),
        }
    }

    /// `FromEntityStartDefinition`'s retained typed identity (finding 4): the exact
    /// construction plane or face the start entity names.
    pub fn from_entity_start_identity(&self) -> Result<Option<GeometryIdentity>, FeatureError> {
        match &self.kind {
            ExtentKindData::FromEntityStart { identity, .. } => Ok(*identity),
            _ => Err(FeatureError::InternalValidation(
                "FromEntityStart member on a non-FromEntityStart extent",
            )),
        }
    }

    /// `FromEntityStartDefinition`'s typed identity setter (finding 4): `None` clears the
    /// retained identity; a typed identity must match the stored entity's class and be a
    /// start-entity class (§4.5).
    pub fn set_from_entity_start_identity(
        &mut self,
        identity: Option<GeometryIdentity>,
    ) -> Result<(), FeatureError> {
        match &mut self.kind {
            ExtentKindData::FromEntityStart {
                entity,
                identity: i,
                ..
            } => {
                if let Some(id) = identity {
                    let class = id.class();
                    if *entity != Some(class) || !class.is_start_entity() {
                        return Err(FeatureError::InvalidArgument("identity"));
                    }
                }
                *i = identity;
                Ok(())
            }
            _ => Err(FeatureError::InternalValidation(
                "FromEntityStart member on a non-FromEntityStart extent",
            )),
        }
    }

    // ---------------------------------------------------------------------
    // OffsetStartDefinition / ProfilePlaneStartDefinition (m-z §8)
    // ---------------------------------------------------------------------

    /// `OffsetStartDefinition.create(offset: ValueInput)` (m-z §8): a start plane offset
    /// from the profile plane. Positive means along the profile plane's +Z.
    pub fn create_offset_start(offset: Option<ValueInput>) -> Result<Self, FeatureError> {
        let offset = offset.ok_or(FeatureError::FactoryNullArgument("offset"))?;
        Ok(Self {
            parent: None,
            kind: ExtentKindData::OffsetStart {
                offset: Some(offset),
                profile_plane: None,
            },
        })
    }

    /// `OffsetStartDefinition.offset`: a `ValueInput` standalone, a `ModelParameter` when
    /// attached (§1.7 `Base` pattern; m-z §8).
    pub fn offset_start_offset(
        &self,
        owner: Option<&dyn ExtentOwner>,
    ) -> Result<BaseMember, FeatureError> {
        let owner = self.resolve_live_owner(owner)?;
        match &self.kind {
            ExtentKindData::OffsetStart { offset, .. } => match (&self.parent, offset) {
                (Some(_), _) => self.owner_base_member(owner, "ProfileOffset"),
                (None, Some(v)) => Ok(BaseMember::Standalone(v.clone())),
                (None, None) => Ok(BaseMember::Null),
            },
            _ => Err(FeatureError::InternalValidation(
                "OffsetStart member on a non-OffsetStart extent",
            )),
        }
    }

    /// `OffsetStartDefinition.profilePlane` (m-z §8): the profile plane.
    #[must_use]
    pub fn offset_start_profile_plane(&self) -> Option<PlaneId> {
        match &self.kind {
            ExtentKindData::OffsetStart { profile_plane, .. } => *profile_plane,
            _ => None,
        }
    }

    /// `ProfilePlaneStartDefinition.create()` (m-z §8): the start is the profile's sketch
    /// plane.
    #[must_use]
    pub fn create_profile_plane_start() -> Self {
        Self {
            parent: None,
            kind: ExtentKindData::ProfilePlaneStart {
                profile_plane: None,
            },
        }
    }

    /// `ProfilePlaneStartDefinition.profilePlane` (m-z §8): the profile plane.
    #[must_use]
    pub fn profile_plane_start_profile_plane(&self) -> Option<PlaneId> {
        match &self.kind {
            ExtentKindData::ProfilePlaneStart { profile_plane } => *profile_plane,
            _ => None,
        }
    }

    // ---------------------------------------------------------------------
    // SymmetricExtentDefinition (m-z §13)
    // ---------------------------------------------------------------------

    /// `SymmetricExtentDefinition.create(distance: ValueInput, isFullLength: bool)`
    /// (m-z §13): `isFullLength` true means `distance` is the full length; false means it
    /// is half. The factory forwards only `distance` and `isFullLength` (§1.10): it takes
    /// **no** taper — the taper is set on the owning feature's input, never through this
    /// object.
    #[must_use]
    pub fn create_symmetric(distance: Option<ValueInput>, is_full_length: bool) -> Self {
        Self {
            parent: None,
            kind: ExtentKindData::Symmetric {
                is_full_length,
                distance,
            },
        }
    }

    /// `SymmetricExtentDefinition.isFullLength` (RW; m-z §13).
    pub fn symmetric_is_full_length(&self) -> Result<bool, FeatureError> {
        match &self.kind {
            ExtentKindData::Symmetric { is_full_length, .. } => Ok(*is_full_length),
            _ => Err(FeatureError::InternalValidation(
                "Symmetric member on a non-Symmetric extent",
            )),
        }
    }

    /// `SymmetricExtentDefinition.isFullLength` setter.
    pub fn set_symmetric_is_full_length(
        &mut self,
        is_full_length: bool,
    ) -> Result<(), FeatureError> {
        match &mut self.kind {
            ExtentKindData::Symmetric {
                is_full_length: f, ..
            } => {
                *f = is_full_length;
                Ok(())
            }
            _ => Err(FeatureError::InternalValidation(
                "Symmetric member on a non-Symmetric extent",
            )),
        }
    }

    /// `SymmetricExtentDefinition.distance` (Base; m-z §13): a `ValueInput` standalone, a
    /// `ModelParameter` when it belongs to a feature (§1.7 `Base` pattern).
    pub fn symmetric_distance(
        &self,
        owner: Option<&dyn ExtentOwner>,
    ) -> Result<BaseMember, FeatureError> {
        let owner = self.resolve_live_owner(owner)?;
        match &self.kind {
            ExtentKindData::Symmetric { distance, .. } => match (&self.parent, distance) {
                (Some(_), _) => self.owner_base_member(owner, "AlongDistance"),
                (None, Some(v)) => Ok(BaseMember::Standalone(v.clone())),
                (None, None) => Ok(BaseMember::Null),
            },
            _ => Err(FeatureError::InternalValidation(
                "Symmetric member on a non-Symmetric extent",
            )),
        }
    }

    /// `SymmetricExtentDefinition.taperAngle` (Base, **read-only**; m-z §13, RESOLVED):
    /// on a standalone definition (not attached to a feature) reading it raises code 2 and
    /// returns null; once attached, the getter reads the owning extrude's stored taper
    /// parameter and raises code 2 if that parameter is missing. There is no way to set a
    /// taper through this object.
    pub fn symmetric_taper_angle(
        &self,
        owner: Option<&dyn ExtentOwner>,
    ) -> Result<BaseMember, FeatureError> {
        let owner = self.resolve_live_owner(owner)?;
        let Some(owner) = owner else {
            // Standalone: code 2, null.
            return Err(FeatureError::InternalValidation(
                "taperAngle on a standalone definition",
            ));
        };
        if owner.feature_class() != FeatureClass::Extrude {
            // The taper belongs to an extrude; any other owner has none.
            return Err(FeatureError::InternalValidation(
                "taperAngle on a non-extrude owner",
            ));
        }
        match owner.param_by_role("TaperAngle") {
            Some(id) => Ok(BaseMember::Attached(id)),
            None => Err(FeatureError::InternalValidation(
                "extrude has no taper parameter",
            )),
        }
    }

    // ---------------------------------------------------------------------
    // ThroughAllExtentDefinition (m-z §15)
    // ---------------------------------------------------------------------

    /// `ThroughAllExtentDefinition.create()` (m-z §15): the constructor stores the
    /// positive-direction flag **true** (RESOLVED: the constructor stores 1).
    /// Used only for one-sided extents; ignored for two-sided ones.
    #[must_use]
    pub fn create_through_all() -> Self {
        Self {
            parent: None,
            kind: ExtentKindData::ThroughAll {
                positive_direction: true,
            },
        }
    }

    /// `ThroughAllExtentDefinition.isPositiveDirection` getter (m-z §15): true means along
    /// the profile sketch plane's +Z. On a standalone definition it returns the stored
    /// flag; once attached to an extrude it returns **the inverse** of the extrude's stored
    /// flip flag; attached to any other owner it reads false with no error.
    pub fn through_all_is_positive(
        &self,
        owner: Option<&dyn ExtentOwner>,
    ) -> Result<bool, FeatureError> {
        let owner = self.resolve_live_owner(owner)?;
        match (&self.kind, owner) {
            (ExtentKindData::ThroughAll { positive_direction }, None) => Ok(*positive_direction),
            (ExtentKindData::ThroughAll { .. }, Some(o))
                if o.feature_class() == FeatureClass::Extrude =>
            {
                Ok(!o.extrude_flip())
            }
            // Attached to any other owner: false with no error; the stored flag is not read.
            (ExtentKindData::ThroughAll { .. }, Some(_)) => Ok(false),
            _ => Err(FeatureError::InternalValidation(
                "ThroughAll member on a non-ThroughAll extent",
            )),
        }
    }

    /// `ThroughAllExtentDefinition.isPositiveDirection` setter (m-z §15): on a standalone
    /// definition it writes the stored flag and returns true. Attached: it asks the owner
    /// for its `ExtrudeFeature` interface and, when there is one, calls the extrude
    /// flip setter with the **inverted** value and returns that call's result;
    /// when the owner is not an extrude it returns **false without recording an error**.
    pub fn set_through_all_is_positive(
        &mut self,
        owner: Option<&mut dyn ExtentOwner>,
        value: bool,
    ) -> Result<bool, FeatureError> {
        // Finding 3: resolve the live owner first — a stale, foreign or missing owner is
        // rejected before the member runs.
        self.resolve_live_owner(owner.as_deref())?;
        match (&mut self.kind, owner) {
            (ExtentKindData::ThroughAll { positive_direction }, None) => {
                *positive_direction = value;
                Ok(true)
            }
            (ExtentKindData::ThroughAll { .. }, Some(o))
                if o.feature_class() == FeatureClass::Extrude =>
            {
                // The extrude member's own result propagates (finding 3); the extrude
                // member's roll-back gating belongs to the Extrude dispatch (m-z §15
                // defers it to features-a-l.md).
                o.set_extrude_flip(!value)?;
                // §4.1: the attached mutation recomputes the owning feature (finding 3).
                o.mark_recompute_pending();
                Ok(true)
            }
            // Non-extrude owner: false, no error.
            (ExtentKindData::ThroughAll { .. }, Some(_)) => Ok(false),
            _ => Err(FeatureError::InternalValidation(
                "ThroughAll member on a non-ThroughAll extent",
            )),
        }
    }

    // ---------------------------------------------------------------------
    // ToEntityExtentDefinition (m-z §15)
    // ---------------------------------------------------------------------

    /// `ToEntityExtentDefinition.create(entity: Base, isChained: bool, offset: ValueInput
    /// = null)` (m-z §15, RESOLVED at API level):
    ///
    /// - the `entity` argument must be an object argument (otherwise code 3) and
    ///   non-null — a **null entity is code 2, not 3**;
    /// - the `offset` argument must be an object argument (code 3 otherwise) but **may be
    ///   null**; the offset object is stored as given, **without substituting a zero
    ///   ValueInput** — a definition created with a null offset reads back **null**;
    /// - `isChained` must be a bool argument (code 3 otherwise) and goes through its
    ///   setter;
    /// - the entity goes through the normal `entity` setter (a refusal there surfaces as
    ///   code 2 from the factory);
    /// - a fresh object starts with the side flag **false**, and with `isChained` and
    ///   `isMinimumSolution` **true**.
    pub fn create_to_entity(
        entity: Option<ExtentEntity>,
        is_chained: bool,
        offset: Option<ValueInput>,
    ) -> Result<Self, FeatureError> {
        // Null entity: code 2 (the factory's argument-map path), not 3.
        let entity = entity.ok_or(FeatureError::FactoryNullArgument("entity"))?;
        // The entity goes through the entity setter; a refusal surfaces as code 2 from
        // the factory.
        if !entity.is_accepted() {
            return Err(FeatureError::InternalValidation(
                "entity class rejected by the setter",
            ));
        }
        Ok(Self {
            parent: None,
            kind: ExtentKindData::ToEntity {
                entity: Some(entity),
                // The typed identity is retained through its setter (finding 4); a fresh
                // definition carries the class tag only.
                identity: None,
                // Stored as given: null stays null, no zero ValueInput substitution.
                offset,
                is_chained,
                side_two: false,
                direction_hint: None,
                is_minimum_solution: true,
            },
        })
    }

    /// `ToEntityExtentDefinition.entity` (RW; m-z §15): null is code 3; the accepted
    /// classes are exactly ConstructionPlane, Profile, BRepFace, BRepBody and BRepVertex,
    /// tested in that order; anything else fails. When attached to a feature the edit is
    /// committed as a feature edit labelled for the extrude feature.
    pub fn to_entity_entity(&self) -> Result<Option<ExtentEntity>, FeatureError> {
        match &self.kind {
            ExtentKindData::ToEntity { entity, .. } => Ok(*entity),
            _ => Err(FeatureError::InternalValidation(
                "ToEntity member on a non-ToEntity extent",
            )),
        }
    }

    /// `ToEntityExtentDefinition.entity` setter (m-z §15).
    pub fn set_to_entity_entity(
        &mut self,
        entity: Option<ExtentEntity>,
    ) -> Result<(), FeatureError> {
        let entity = entity.ok_or(FeatureError::NullArgument("entity"))?;
        if !entity.is_accepted() {
            return Err(FeatureError::InternalValidation(
                "entity class not accepted",
            ));
        }
        match &mut self.kind {
            ExtentKindData::ToEntity {
                entity: e,
                identity,
                ..
            } => {
                *e = Some(entity);
                // A class change drops a typed identity that no longer matches (finding 4).
                if identity.is_some_and(|i| i.class() != entity) {
                    *identity = None;
                }
                Ok(())
            }
            _ => Err(FeatureError::InternalValidation(
                "ToEntity member on a non-ToEntity extent",
            )),
        }
    }

    /// `ToEntityExtentDefinition`'s retained typed identity (finding 4): the exact face,
    /// body, vertex or plane the entity names. A `Profile` entity carries no typed
    /// identity in the foundation.
    pub fn to_entity_identity(&self) -> Result<Option<GeometryIdentity>, FeatureError> {
        match &self.kind {
            ExtentKindData::ToEntity { identity, .. } => Ok(*identity),
            _ => Err(FeatureError::InternalValidation(
                "ToEntity member on a non-ToEntity extent",
            )),
        }
    }

    /// `ToEntityExtentDefinition`'s typed identity setter (finding 4): `None` clears the
    /// retained identity; a typed identity must match the stored entity's class (one of
    /// the five accepted classes; m-z §15).
    pub fn set_to_entity_identity(
        &mut self,
        identity: Option<GeometryIdentity>,
    ) -> Result<(), FeatureError> {
        match &mut self.kind {
            ExtentKindData::ToEntity {
                entity,
                identity: i,
                ..
            } => {
                if let Some(id) = identity
                    && *entity != Some(id.class())
                {
                    return Err(FeatureError::InvalidArgument("identity"));
                }
                *i = identity;
                Ok(())
            }
            _ => Err(FeatureError::InternalValidation(
                "ToEntity member on a non-ToEntity extent",
            )),
        }
    }

    /// `ToEntityExtentDefinition.offset` getter (m-z §15, RESOLVED): standalone, it
    /// returns the stored object — so a definition created with a null offset reads back
    /// **null**, not a ValueInput of 0. Attached, it only answers for an owner that is an
    /// `ExtrudeFeature`: it returns the extrude's side-one or side-two offset parameter as
    /// a `ModelParameter`, chosen by the definition's side flag (code 2 if the stored
    /// feature has no such parameter); for any other owner class it returns null.
    pub fn to_entity_offset(
        &self,
        owner: Option<&dyn ExtentOwner>,
    ) -> Result<BaseMember, FeatureError> {
        let owner = self.resolve_live_owner(owner)?;
        match &self.kind {
            ExtentKindData::ToEntity {
                offset, side_two, ..
            } => match owner {
                None => match offset {
                    Some(v) => Ok(BaseMember::Standalone(v.clone())),
                    None => Ok(BaseMember::Null),
                },
                Some(o) if o.feature_class() == FeatureClass::Extrude => {
                    let role = if *side_two {
                        "Side2Offset"
                    } else {
                        "Side1Offset"
                    };
                    match o.param_by_role(role) {
                        Some(id) => Ok(BaseMember::Attached(id)),
                        None => Err(FeatureError::InternalValidation(
                            "extrude has no such offset parameter",
                        )),
                    }
                }
                // Any other owner class: null (no error recorded by this member).
                Some(_) => Ok(BaseMember::Null),
            },
            _ => Err(FeatureError::InternalValidation(
                "ToEntity member on a non-ToEntity extent",
            )),
        }
    }

    /// `ToEntityExtentDefinition.offset` setter: stores the value input as given (a null
    /// offset stays null; no zero substitution — m-z §15).
    pub fn set_to_entity_offset(&mut self, offset: Option<ValueInput>) -> Result<(), FeatureError> {
        match &mut self.kind {
            ExtentKindData::ToEntity { offset: o, .. } => {
                *o = offset;
                Ok(())
            }
            _ => Err(FeatureError::InternalValidation(
                "ToEntity member on a non-ToEntity extent",
            )),
        }
    }

    /// `ToEntityExtentDefinition.isChained` (RW; m-z §15): true uses connected faces;
    /// false extends the entity.
    pub fn to_entity_is_chained(&self) -> Result<bool, FeatureError> {
        match &self.kind {
            ExtentKindData::ToEntity { is_chained, .. } => Ok(*is_chained),
            _ => Err(FeatureError::InternalValidation(
                "ToEntity member on a non-ToEntity extent",
            )),
        }
    }

    /// `ToEntityExtentDefinition.isChained` setter.
    pub fn set_to_entity_is_chained(&mut self, is_chained: bool) -> Result<(), FeatureError> {
        match &mut self.kind {
            ExtentKindData::ToEntity { is_chained: c, .. } => {
                *c = is_chained;
                Ok(())
            }
            _ => Err(FeatureError::InternalValidation(
                "ToEntity member on a non-ToEntity extent",
            )),
        }
    }

    /// The side flag of a distance or to-entity definition: true when it stands for side
    /// two of its owner. A fresh definition starts false; the extrude's side-two extent
    /// carries true (binding to the side-two role sets it). Other kinds read false.
    #[must_use]
    pub const fn is_side_two(&self) -> bool {
        match &self.kind {
            ExtentKindData::ToEntity { side_two, .. }
            | ExtentKindData::Distance { side_two, .. } => *side_two,
            _ => false,
        }
    }

    /// Sets the side flag of a distance or to-entity definition (the binding of an extent
    /// to a feature side does this); other kinds ignore it.
    pub(crate) fn set_side_two(&mut self, side_two: bool) {
        match &mut self.kind {
            ExtentKindData::ToEntity { side_two: s, .. }
            | ExtentKindData::Distance { side_two: s, .. } => *s = side_two,
            _ => {}
        }
    }

    /// `ToEntityExtentDefinition.directionHint` (Vector3D RW, normally null; m-z §15):
    /// settles ambiguous cases, such as a profile inside a torus.
    pub fn to_entity_direction_hint(&self) -> Result<Option<Vector3D>, FeatureError> {
        match &self.kind {
            ExtentKindData::ToEntity { direction_hint, .. } => Ok(*direction_hint),
            _ => Err(FeatureError::InternalValidation(
                "ToEntity member on a non-ToEntity extent",
            )),
        }
    }

    /// `ToEntityExtentDefinition.directionHint` setter.
    pub fn set_to_entity_direction_hint(
        &mut self,
        hint: Option<Vector3D>,
    ) -> Result<(), FeatureError> {
        match &mut self.kind {
            ExtentKindData::ToEntity { direction_hint, .. } => {
                *direction_hint = hint;
                Ok(())
            }
            _ => Err(FeatureError::InternalValidation(
                "ToEntity member on a non-ToEntity extent",
            )),
        }
    }

    /// `ToEntityExtentDefinition.isMinimumSolution` (bool RW, default **true**; m-z
    /// §15): only applies when the entity is a body. True stops at the near side, false at
    /// the far side.
    pub fn to_entity_is_minimum_solution(&self) -> Result<bool, FeatureError> {
        match &self.kind {
            ExtentKindData::ToEntity {
                is_minimum_solution,
                ..
            } => Ok(*is_minimum_solution),
            _ => Err(FeatureError::InternalValidation(
                "ToEntity member on a non-ToEntity extent",
            )),
        }
    }

    /// `ToEntityExtentDefinition.isMinimumSolution` setter.
    pub fn set_to_entity_is_minimum_solution(&mut self, value: bool) -> Result<(), FeatureError> {
        match &mut self.kind {
            ExtentKindData::ToEntity {
                is_minimum_solution,
                ..
            } => {
                *is_minimum_solution = value;
                Ok(())
            }
            _ => Err(FeatureError::InternalValidation(
                "ToEntity member on a non-ToEntity extent",
            )),
        }
    }

    // ---------------------------------------------------------------------
    // Retired classes and the revolve read-only view
    // ---------------------------------------------------------------------

    /// `OneSideToExtentDefinition` (RETIRED; replaced by `ToEntityExtentDefinition`;
    /// m-z §8). `toEntity` RW; `matchShape` RW — for revolve it is ignored and treated as
    /// true.
    #[must_use]
    pub const fn create_one_side_to(to_entity: Option<ExtentEntity>, match_shape: bool) -> Self {
        Self {
            parent: None,
            kind: ExtentKindData::OneSideTo {
                to_entity,
                identity: None,
                direction_hint: None,
                match_shape,
            },
        }
    }

    /// A one-side-to definition that keeps the target itself and the optional
    /// direction hint (the hole face-target path).
    #[must_use]
    pub const fn create_one_side_to_identity(
        identity: GeometryIdentity,
        match_shape: bool,
        direction_hint: Option<Vector3D>,
    ) -> Self {
        Self {
            parent: None,
            kind: ExtentKindData::OneSideTo {
                to_entity: Some(identity.class()),
                identity: Some(identity),
                direction_hint,
                match_shape,
            },
        }
    }

    /// The target identity and direction hint a one-side-to definition keeps.
    #[must_use]
    pub const fn one_side_to_target(&self) -> Option<(Option<GeometryIdentity>, Option<Vector3D>)> {
        match &self.kind {
            ExtentKindData::OneSideTo {
                identity,
                direction_hint,
                ..
            } => Some((*identity, *direction_hint)),
            _ => None,
        }
    }

    /// `OneSideToExtentDefinition.toEntity` / `matchShape` readers.
    #[must_use]
    pub const fn one_side_to(&self) -> Option<(Option<ExtentEntity>, bool)> {
        match &self.kind {
            ExtentKindData::OneSideTo {
                to_entity,
                match_shape,
                ..
            } => Some((*to_entity, *match_shape)),
            _ => None,
        }
    }

    /// `TwoSidesAngleExtentDefinition` (m-z §15): `angleOne`, `angleTwo` (`ModelParameter`);
    /// a read-only view used for revolve two-side angles. No static `create` is settled —
    /// the view is obtained from the feature.
    #[must_use]
    pub const fn new_two_sides_angle(
        angle_one: Option<ParamId>,
        angle_two: Option<ParamId>,
    ) -> Self {
        Self {
            parent: None,
            kind: ExtentKindData::TwoSidesAngle {
                angle_one,
                angle_two,
            },
        }
    }

    /// `TwoSidesAngleExtentDefinition.angleOne` / `angleTwo`.
    #[must_use]
    pub const fn two_sides_angles(&self) -> Option<(Option<ParamId>, Option<ParamId>)> {
        match &self.kind {
            ExtentKindData::TwoSidesAngle {
                angle_one,
                angle_two,
            } => Some((*angle_one, *angle_two)),
            _ => None,
        }
    }

    /// `TwoSidesDistanceExtentDefinition` (RETIRED; use two `DistanceExtentDefinition`s;
    /// m-z §15): `distanceOne`, `distanceTwo` (`ModelParameter`).
    #[must_use]
    pub const fn new_two_sides_distance(
        distance_one: Option<ParamId>,
        distance_two: Option<ParamId>,
    ) -> Self {
        Self {
            parent: None,
            kind: ExtentKindData::TwoSidesDistance {
                distance_one,
                distance_two,
            },
        }
    }

    /// `TwoSidesDistanceExtentDefinition.distanceOne` / `distanceTwo`.
    #[must_use]
    pub const fn two_sides_distances(&self) -> Option<(Option<ParamId>, Option<ParamId>)> {
        match &self.kind {
            ExtentKindData::TwoSidesDistance {
                distance_one,
                distance_two,
            } => Some((*distance_one, *distance_two)),
            _ => None,
        }
    }

    /// `TwoSidesToExtentDefinition` (RETIRED; use two `ToEntityExtentDefinition`s; m-z
    /// §15): `toEntityOne`, `toEntityTwo` RW; `matchShape` RW — extend the to-entity so it
    /// fully intersects.
    #[must_use]
    pub const fn new_two_sides_to(
        to_entity_one: Option<ExtentEntity>,
        to_entity_two: Option<ExtentEntity>,
        match_shape: bool,
    ) -> Self {
        Self {
            parent: None,
            kind: ExtentKindData::TwoSidesTo {
                to_entity_one,
                to_entity_two,
                match_shape,
            },
        }
    }

    /// `TwoSidesToExtentDefinition.toEntityOne` / `toEntityTwo` / `matchShape`.
    #[must_use]
    pub const fn two_sides_to(&self) -> Option<(Option<ExtentEntity>, Option<ExtentEntity>, bool)> {
        match &self.kind {
            ExtentKindData::TwoSidesTo {
                to_entity_one,
                to_entity_two,
                match_shape,
            } => Some((*to_entity_one, *to_entity_two, *match_shape)),
            _ => None,
        }
    }

    // ---------------------------------------------------------------------
    // Shared helpers
    // ---------------------------------------------------------------------

    /// Finding 3: attached members resolve the live owner. The definition's parent must
    /// be the owner's feature; an attached definition must be read through its owner
    /// (not the standalone path); a standalone definition takes no owner. Stale and
    /// foreign handles are rejected before the member runs.
    fn resolve_live_owner<'a, O>(&self, owner: Option<&'a O>) -> Result<Option<&'a O>, FeatureError>
    where
        O: ExtentOwner + ?Sized,
    {
        match (self.parent, owner) {
            (Some(parent), Some(o)) if parent == o.feature_id() => Ok(Some(o)),
            (Some(_), Some(_)) => Err(FeatureError::StaleExtent),
            (Some(_), None) => Err(FeatureError::InternalValidation(
                "attached extent member called without its owner",
            )),
            (None, Some(_)) => Err(FeatureError::InternalValidation(
                "owner passed to a standalone extent definition",
            )),
            (None, None) => Ok(None),
        }
    }

    /// Checks that an attached member's owner is of the required class (the "not
    /// supported" gate: `AllExtentDefinition` is hole-only, §4.2).
    fn require_owner_kind(
        &self,
        owner: Option<&dyn ExtentOwner>,
        required: FeatureClass,
    ) -> Result<(), FeatureError> {
        match owner {
            None => Ok(()),
            Some(o) if o.feature_class() == required => Ok(()),
            Some(_) => Err(FeatureError::ExtentNotSupported),
        }
    }

    /// Resolves an attached `Base` member through the owner's parameter registry (§1.7):
    /// code 2 when the owner has no such parameter.
    fn owner_base_member(
        &self,
        owner: Option<&dyn ExtentOwner>,
        role: &'static str,
    ) -> Result<BaseMember, FeatureError> {
        let Some(o) = owner else {
            return Err(FeatureError::InternalValidation(
                "attached extent has no owner",
            ));
        };
        match o.param_by_role(role) {
            Some(id) => Ok(BaseMember::Attached(id)),
            None => Err(FeatureError::InternalValidation(
                "owner has no such parameter",
            )),
        }
    }

    /// Resolves an attached `Base` member through the owner's parameter registry, trying
    /// the roles in order (the attached distance roles: `AlongDistance`,
    /// `AgainstDistance`, `HoleDepth` — finding 4); code 2 when the owner has none of
    /// them.
    fn owner_base_member_roles(
        &self,
        owner: Option<&dyn ExtentOwner>,
        roles: &[&'static str],
    ) -> Result<BaseMember, FeatureError> {
        let Some(o) = owner else {
            return Err(FeatureError::InternalValidation(
                "attached extent has no owner",
            ));
        };
        for role in roles {
            if let Some(id) = o.param_by_role(role) {
                return Ok(BaseMember::Attached(id));
            }
        }
        Err(FeatureError::InternalValidation(
            "owner has no such parameter",
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A mock owner for the attached-member tests.
    struct MockOwner {
        class: FeatureClass,
        fid: FeatureId,
        flip: bool,
        recompute: bool,
        params: Vec<(&'static str, ParamId)>,
    }

    impl MockOwner {
        fn new(class: FeatureClass) -> Self {
            Self {
                class,
                fid: FeatureId(ComponentId::NULL, 0),
                flip: false,
                recompute: false,
                params: Vec::new(),
            }
        }

        fn with_param(mut self, role: &'static str, id: ParamId) -> Self {
            self.params.push((role, id));
            self
        }
    }

    impl ExtentOwner for MockOwner {
        fn feature_class(&self) -> FeatureClass {
            self.class
        }
        fn feature_id(&self) -> FeatureId {
            self.fid
        }
        fn extrude_flip(&self) -> bool {
            self.flip
        }
        fn set_extrude_flip(&mut self, flip: bool) -> Result<(), FeatureError> {
            self.flip = flip;
            Ok(())
        }
        fn mark_recompute_pending(&mut self) {
            self.recompute = true;
        }
        fn param_by_role(&self, role: &str) -> Option<ParamId> {
            self.params
                .iter()
                .find(|(r, _)| *r == role)
                .map(|(_, id)| *id)
        }
    }

    fn through_all() -> ExtentDefinition {
        ExtentDefinition::create_through_all()
    }

    #[test]
    fn through_all_defaults_to_positive_direction() {
        // RESOLVED: the constructor stores 1.
        let def = through_all();
        assert!(def.through_all_is_positive(None).unwrap());
    }

    #[test]
    fn through_all_standalone_setter_writes_the_stored_flag() {
        let mut def = through_all();
        assert!(def.set_through_all_is_positive(None, false).unwrap());
        assert!(!def.through_all_is_positive(None).unwrap());
    }

    #[test]
    fn through_all_attached_getter_inverts_the_extrude_flip_flag() {
        let mut def = through_all();
        // Attached read: the parent must be the owner's live id (finding 3).
        let mut owner = MockOwner::new(FeatureClass::Extrude);
        // Start from the opposite state (finding 17): flip false is where a no-op setter
        // would leave the flag, so the final assertion below can only pass if the write
        // actually happens.
        owner.flip = false;
        def.parent = Some(owner.feature_id());
        // Attached getter returns the inverse of the stored flip flag: !false = true.
        assert!(def.through_all_is_positive(Some(&owner)).unwrap());
        // Attached setter calls the extrude member with the inverted value.
        assert!(
            def.set_through_all_is_positive(Some(&mut owner), false)
                .unwrap()
        );
        // The stored flag is the inverse of what was set (set false → flip true).
        assert!(owner.flip);
        // Finding 3: the attached mutation marked the owner's recompute flag.
        assert!(owner.recompute);
    }

    #[test]
    fn through_all_attached_setter_on_non_extrude_returns_false_without_error() {
        let mut def = through_all();
        def.parent = Some(FeatureId(ComponentId::NULL, 0));
        let mut owner = MockOwner::new(FeatureClass::Hole);
        let result = def.set_through_all_is_positive(Some(&mut owner), true);
        assert!(!result.unwrap()); // false, no error recorded
    }

    #[test]
    fn to_entity_fresh_defaults() {
        // m-z §15: a fresh object starts with the side flag false, and with isChained and
        // isMinimumSolution true.
        let def =
            ExtentDefinition::create_to_entity(Some(ExtentEntity::BRepFace), true, None).unwrap();
        assert!(!def.is_side_two());
        assert!(def.to_entity_is_chained().unwrap());
        assert!(def.to_entity_is_minimum_solution().unwrap());
    }

    #[test]
    fn to_entity_null_entity_is_code_2_not_3() {
        let err = ExtentDefinition::create_to_entity(None, true, None).unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn to_entity_wrong_entity_class_fails_from_the_factory() {
        // The entity goes through the entity setter; a refusal surfaces as code 2 from
        // the factory.
        let err =
            ExtentDefinition::create_to_entity(Some(ExtentEntity::Other), true, None).unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn to_entity_null_offset_reads_back_null_not_zero() {
        // RESOLVED: stored as given, without substituting a zero ValueInput.
        let def =
            ExtentDefinition::create_to_entity(Some(ExtentEntity::Profile), false, None).unwrap();
        assert_eq!(def.to_entity_offset(None).unwrap(), BaseMember::Null);
    }

    #[test]
    fn to_entity_entity_setter_null_is_code_3_and_wrong_class_fails() {
        let mut def =
            ExtentDefinition::create_to_entity(Some(ExtentEntity::BRepBody), true, None).unwrap();
        let err = def.set_to_entity_entity(None).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        let err = def
            .set_to_entity_entity(Some(ExtentEntity::Other))
            .unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
        // The five accepted classes.
        for class in [
            ExtentEntity::ConstructionPlane,
            ExtentEntity::Profile,
            ExtentEntity::BRepFace,
            ExtentEntity::BRepBody,
            ExtentEntity::BRepVertex,
        ] {
            assert!(def.set_to_entity_entity(Some(class)).is_ok());
        }
    }

    #[test]
    fn to_entity_attached_offset_reads_the_extrude_side_parameter() {
        let mut def =
            ExtentDefinition::create_to_entity(Some(ExtentEntity::BRepFace), true, None).unwrap();
        def.parent = Some(FeatureId(ComponentId::NULL, 0));
        // The attached getter reads the extrude's side offset parameter chosen by the side
        // flag: a fresh (side-one) definition reads Side1Offset, a side-two one Side2Offset.
        let owner = MockOwner::new(FeatureClass::Extrude)
            .with_param("Side1Offset", ParamId(ComponentId::NULL, 3))
            .with_param("Side2Offset", ParamId(ComponentId::NULL, 4));
        assert_eq!(
            def.to_entity_offset(Some(&owner)).unwrap(),
            BaseMember::Attached(ParamId(ComponentId::NULL, 3))
        );
        let mut two = def.clone();
        two.set_side_two(true);
        assert_eq!(
            two.to_entity_offset(Some(&owner)).unwrap(),
            BaseMember::Attached(ParamId(ComponentId::NULL, 4))
        );
        // Missing side parameter: code 2.
        let empty = MockOwner::new(FeatureClass::Extrude);
        let err = def.to_entity_offset(Some(&empty)).unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
        // Any other owner class: null (no error).
        let hole = MockOwner::new(FeatureClass::Hole);
        assert_eq!(def.to_entity_offset(Some(&hole)).unwrap(), BaseMember::Null);
    }

    #[test]
    fn symmetric_taper_angle_standalone_is_code_2_and_null() {
        // RESOLVED (m-z §13): reading taperAngle on a standalone definition raises code 2
        // and returns null.
        let def = ExtentDefinition::create_symmetric(Some(ValueInput::Real(1.0)), true);
        let err = def.symmetric_taper_angle(None).unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn symmetric_taper_angle_attached_reads_the_extrude_taper() {
        let mut def = ExtentDefinition::create_symmetric(Some(ValueInput::Real(1.0)), true);
        def.parent = Some(FeatureId(ComponentId::NULL, 0));
        let owner = MockOwner::new(FeatureClass::Extrude)
            .with_param("TaperAngle", ParamId(ComponentId::NULL, 1));
        assert_eq!(
            def.symmetric_taper_angle(Some(&owner)).unwrap(),
            BaseMember::Attached(ParamId(ComponentId::NULL, 1))
        );
        // Missing taper parameter: code 2.
        let empty = MockOwner::new(FeatureClass::Extrude);
        let err = def.symmetric_taper_angle(Some(&empty)).unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn distance_standalone_reads_null() {
        // A standalone definition has no parameter: the getter reads null for any value.
        for value in [-2.0, 0.0, 5.0] {
            let def = ExtentDefinition::create_distance(Some(ValueInput::Real(value))).unwrap();
            assert_eq!(def.distance(None).unwrap(), BaseMember::Null);
        }
    }

    #[test]
    fn distance_null_factory_argument_is_code_2() {
        let err = ExtentDefinition::create_distance(None).unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn angle_is_symmetric_always_false_for_holes() {
        // §4.3: for a hole it always reads false and setting it is ignored.
        let mut def = ExtentDefinition {
            parent: Some(FeatureId(ComponentId::NULL, 0)),
            kind: ExtentKindData::Angle {
                symmetric: true,
                angle: None,
            },
        };
        let mut hole = MockOwner::new(FeatureClass::Hole);
        assert!(!def.angle_is_symmetric(Some(&hole)).unwrap());
        def.set_angle_is_symmetric(Some(&mut hole), true).unwrap(); // ignored
        assert!(!def.angle_is_symmetric(Some(&hole)).unwrap());
        // A non-hole owner reads the stored flag.
        let draft = MockOwner::new(FeatureClass::Draft);
        assert!(def.angle_is_symmetric(Some(&draft)).unwrap());
    }

    #[test]
    fn all_extent_is_hole_only() {
        // §4.2: used for hole through-all extents; extrude uses ThroughAllExtentDefinition
        // instead. Reached through another kind: "not supported".
        let mut def = ExtentDefinition {
            parent: Some(FeatureId(ComponentId::NULL, 0)),
            kind: ExtentKindData::All {
                direction: ExtentDirection::Positive,
            },
        };
        let mut hole = MockOwner::new(FeatureClass::Hole);
        assert_eq!(
            def.all_direction(Some(&hole)).unwrap(),
            ExtentDirection::Positive
        );
        let extrude = MockOwner::new(FeatureClass::Extrude);
        let err = def.all_direction(Some(&extrude)).unwrap_err();
        assert_eq!(err, FeatureError::ExtentNotSupported);
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        def.set_all_direction(Some(&mut hole), ExtentDirection::Negative)
            .unwrap();
        assert_eq!(
            def.all_direction(Some(&hole)).unwrap(),
            ExtentDirection::Negative
        );
    }

    #[test]
    fn direction_enum_values() {
        // §2: ExtentDirections Positive=0/Negative=1/Symmetric=2.
        assert_eq!(ExtentDirection::Positive.api_value(), 0);
        assert_eq!(ExtentDirection::Negative.api_value(), 1);
        assert_eq!(ExtentDirection::Symmetric.api_value(), 2);
    }

    #[test]
    fn from_entity_start_accepts_only_plane_or_face() {
        // §4.5: entity is a ConstructionPlane or BRepFace.
        assert!(
            ExtentDefinition::create_from_entity_start(
                Some(ExtentEntity::ConstructionPlane),
                Some(ValueInput::Real(0.2))
            )
            .is_ok()
        );
        assert!(
            ExtentDefinition::create_from_entity_start(
                Some(ExtentEntity::BRepFace),
                Some(ValueInput::Real(0.2))
            )
            .is_ok()
        );
        let err = ExtentDefinition::create_from_entity_start(
            Some(ExtentEntity::BRepBody),
            Some(ValueInput::Real(0.0)),
        )
        .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        // Null entity on the factory path: code 2.
        let err = ExtentDefinition::create_from_entity_start(None, Some(ValueInput::Real(0.0)))
            .unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn geometry_identity_distinguishes_two_target_faces() {
        // Finding 4: two different target faces produce distinct stored inputs.
        let mut one =
            ExtentDefinition::create_to_entity(Some(ExtentEntity::BRepFace), true, None).unwrap();
        let mut two =
            ExtentDefinition::create_to_entity(Some(ExtentEntity::BRepFace), true, None).unwrap();
        one.set_to_entity_identity(Some(GeometryIdentity::Face(cw_topology::FaceId::new(0))))
            .unwrap();
        two.set_to_entity_identity(Some(GeometryIdentity::Face(cw_topology::FaceId::new(1))))
            .unwrap();
        assert_ne!(
            one.to_entity_identity().unwrap(),
            two.to_entity_identity().unwrap()
        );
        // The class context is retained with the identity.
        assert_eq!(
            one.to_entity_identity().unwrap().unwrap().class(),
            ExtentEntity::BRepFace
        );
        // A fresh definition carries the class tag only.
        assert!(
            ExtentDefinition::create_to_entity(Some(ExtentEntity::BRepFace), true, None)
                .unwrap()
                .to_entity_identity()
                .unwrap()
                .is_none()
        );
    }

    #[test]
    fn identity_setters_reject_class_mismatches() {
        let mut def =
            ExtentDefinition::create_to_entity(Some(ExtentEntity::BRepFace), true, None).unwrap();
        // A body identity on a face entity mismatches the class.
        let err = def
            .set_to_entity_identity(Some(GeometryIdentity::Body(cw_topology::BodyId::new(0))))
            .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        // Setting the entity class drops a now-stale identity.
        def.set_to_entity_identity(Some(GeometryIdentity::Face(cw_topology::FaceId::new(2))))
            .unwrap();
        def.set_to_entity_entity(Some(ExtentEntity::BRepBody))
            .unwrap();
        assert!(def.to_entity_identity().unwrap().is_none());
        // FromEntityStart: only plane or face identities are accepted (§4.5).
        let mut start = ExtentDefinition::create_from_entity_start(
            Some(ExtentEntity::BRepFace),
            Some(ValueInput::Real(0.2)),
        )
        .unwrap();
        let err = start
            .set_from_entity_start_identity(Some(GeometryIdentity::Vertex(
                cw_topology::VertexId::new(0),
            )))
            .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        start
            .set_from_entity_start_identity(Some(GeometryIdentity::Face(cw_topology::FaceId::new(
                3,
            ))))
            .unwrap();
        assert_eq!(
            start.from_entity_start_identity().unwrap(),
            Some(GeometryIdentity::Face(cw_topology::FaceId::new(3)))
        );
        // A plane identity needs a construction-plane entity.
        let mut plane = ExtentDefinition::create_from_entity_start(
            Some(ExtentEntity::ConstructionPlane),
            Some(ValueInput::Real(0.0)),
        )
        .unwrap();
        let err = plane
            .set_from_entity_start_identity(Some(GeometryIdentity::Face(cw_topology::FaceId::new(
                4,
            ))))
            .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        plane
            .set_from_entity_start_identity(Some(GeometryIdentity::Plane(PlaneId(5))))
            .unwrap();
        assert!(plane.from_entity_start_identity().unwrap().is_some());
    }

    #[test]
    fn attached_distance_getter_resolves_the_extreme_roles() {
        // Finding 4: the attached distance getter reads AlongDistance, AgainstDistance or
        // HoleDepth — not a generic "Distance".
        let mut def = ExtentDefinition::create_distance(Some(ValueInput::Real(2.0))).unwrap();
        def.parent = Some(FeatureId(ComponentId::NULL, 0));
        let along = MockOwner::new(FeatureClass::Extrude)
            .with_param("AlongDistance", ParamId(ComponentId::NULL, 1));
        assert_eq!(
            def.distance(Some(&along)).unwrap(),
            BaseMember::Attached(ParamId(ComponentId::NULL, 1))
        );
        // The side-one definition does not read the side-two distance.
        let against = MockOwner::new(FeatureClass::Extrude)
            .with_param("AgainstDistance", ParamId(ComponentId::NULL, 2));
        assert_eq!(
            def.distance(Some(&against)).unwrap_err().code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
        let mut two = def.clone();
        two.set_side_two(true);
        assert_eq!(
            two.distance(Some(&against)).unwrap(),
            BaseMember::Attached(ParamId(ComponentId::NULL, 2))
        );
        // Any owner other than an extrude or a hole: code 2.
        let draft = MockOwner::new(FeatureClass::Draft)
            .with_param("AlongDistance", ParamId(ComponentId::NULL, 5));
        assert_eq!(
            def.distance(Some(&draft)).unwrap_err().code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
        let hole = MockOwner::new(FeatureClass::Hole)
            .with_param("HoleDepth", ParamId(ComponentId::NULL, 3));
        assert_eq!(
            def.distance(Some(&hole)).unwrap(),
            BaseMember::Attached(ParamId(ComponentId::NULL, 3))
        );
        // The old generic role no longer resolves.
        let generic = MockOwner::new(FeatureClass::Extrude)
            .with_param("Distance", ParamId(ComponentId::NULL, 4));
        let err = def.distance(Some(&generic)).unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
        // None of the roles: code 2.
        let empty = MockOwner::new(FeatureClass::Extrude);
        assert_eq!(
            def.distance(Some(&empty)).unwrap_err().code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn attached_members_reject_a_foreign_or_stale_owner() {
        // Finding 3: the owner handle must be the definition's live parent.
        let mut def = ExtentDefinition::create_distance(Some(ValueInput::Real(2.0))).unwrap();
        def.parent = Some(FeatureId(ComponentId::NULL, 0));
        let foreign = MockOwner {
            fid: FeatureId(ComponentId::NULL, 1),
            ..MockOwner::new(FeatureClass::Extrude)
        };
        let err = def.distance(Some(&foreign)).unwrap_err();
        assert_eq!(err, FeatureError::StaleExtent);
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        // The live owner passes.
        let live = MockOwner::new(FeatureClass::Extrude)
            .with_param("AlongDistance", ParamId(ComponentId::NULL, 1));
        assert_eq!(
            def.distance(Some(&live)).unwrap(),
            BaseMember::Attached(ParamId(ComponentId::NULL, 1))
        );
    }

    #[test]
    fn attached_members_require_their_owner_and_standalone_rejects_one() {
        // Finding 3: an attached definition read without its owner is rejected before the
        // member runs (the standalone path must not answer for it).
        let mut def = ExtentDefinition::create_distance(Some(ValueInput::Real(2.0))).unwrap();
        def.parent = Some(FeatureId(ComponentId::NULL, 0));
        let err = def.distance(None).unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
        // A standalone definition read through an owner is rejected too.
        let standalone = ExtentDefinition::create_distance(Some(ValueInput::Real(2.0))).unwrap();
        let owner = MockOwner::new(FeatureClass::Extrude);
        let err = standalone.distance(Some(&owner)).unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn through_all_setter_propagates_the_delegated_rejection() {
        // Finding 3: the delegated setter's rejection propagates; a rejection marks no
        // recompute.
        struct RejectingOwner {
            fid: FeatureId,
            recompute: bool,
        }
        impl ExtentOwner for RejectingOwner {
            fn feature_class(&self) -> FeatureClass {
                FeatureClass::Extrude
            }
            fn feature_id(&self) -> FeatureId {
                self.fid
            }
            fn extrude_flip(&self) -> bool {
                false
            }
            fn set_extrude_flip(&mut self, _flip: bool) -> Result<(), FeatureError> {
                Err(FeatureError::RequestFailed("rolled back"))
            }
            fn mark_recompute_pending(&mut self) {
                self.recompute = true;
            }
            fn param_by_role(&self, _role: &str) -> Option<ParamId> {
                None
            }
        }
        let mut def = through_all();
        def.parent = Some(FeatureId(ComponentId::NULL, 0));
        let mut owner = RejectingOwner {
            fid: FeatureId(ComponentId::NULL, 0),
            recompute: false,
        };
        let err = def
            .set_through_all_is_positive(Some(&mut owner), true)
            .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        assert!(!owner.recompute);
    }

    #[test]
    fn attached_mutations_mark_the_owner_recompute_pending() {
        // §4.1 / finding 3: modifying an attached definition marks the owner feature.
        let mut def = ExtentDefinition {
            parent: Some(FeatureId(ComponentId::NULL, 0)),
            kind: ExtentKindData::All {
                direction: ExtentDirection::Positive,
            },
        };
        let mut owner = MockOwner::new(FeatureClass::Hole);
        def.set_all_direction(Some(&mut owner), ExtentDirection::Negative)
            .unwrap();
        assert!(owner.recompute);

        let mut angle = ExtentDefinition {
            parent: Some(FeatureId(ComponentId::NULL, 0)),
            kind: ExtentKindData::Angle {
                symmetric: false,
                angle: None,
            },
        };
        let mut extrude = MockOwner::new(FeatureClass::Extrude);
        angle
            .set_angle_is_symmetric(Some(&mut extrude), true)
            .unwrap();
        assert!(extrude.recompute);
        // A hole owner ignores the write, so nothing is marked.
        let mut hole = MockOwner::new(FeatureClass::Hole);
        angle
            .set_angle_is_symmetric(Some(&mut hole), false)
            .unwrap();
        assert!(!hole.recompute);

        let mut distance = ExtentDefinition {
            parent: Some(FeatureId(ComponentId::NULL, 0)),
            kind: ExtentKindData::Distance {
                symmetric: false,
                distance: Some(ValueInput::Real(2.0)),
                side_two: false,
            },
        };
        let mut draft = MockOwner::new(FeatureClass::Draft);
        distance
            .set_distance_is_symmetric(Some(&mut draft), true)
            .unwrap();
        assert!(draft.recompute);
    }
}
