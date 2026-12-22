//! User coordinate systems: a placement in a component that owns an origin point, three
//! axes and three planes.
//!
//! The placement starts from a key point of a defining entity (a face, a profile, a
//! curve or a point) and that entity's natural axis as Z. X is an explicit reference
//! when the geometry has one, otherwise world X (world Z when Z runs along world X),
//! made perpendicular to Z; Y completes a right-handed frame. Axis entities can then
//! replace Z or X. The offsets move the origin along those base axes and the angles turn
//! the base axes intrinsically: X first, then the turned Y, then the twice-turned Z.
//!
//! In a parametric design a coordinate system is a timeline feature whose six values are
//! model parameters, and every recompute places it again; in a direct design it keeps the
//! placement it was made with. Its seven entities have no timeline entry of their own and
//! are not listed in the component's construction collections.

use std::collections::BTreeMap;

use cw_math::Vector3;
use serde::{Deserialize, Serialize};

use super::compute::{Geo, Shape};
use super::definition::{RefSpec, SlotUnit, Value};
use super::entity::{
    ConstructionEntity, ConstructionKey, ConstructionKind, OriginItem, Target, UcsKey,
};
use super::geometry::{self, AxisLine, PlaneFrame, SurfaceGeometry, p3, pa, unit, v3};
use super::messages::{self as m, KeyedMessage};
use super::record::{
    ConstructionOp, ConstructionRecord, fixed_definition, real_literal, transform_shape,
};
use crate::design::Design;
use crate::error::{DesignError, DesignResult, ErrorCode, api};
use crate::events::DesignEvent;
use crate::health::ComputeStatus;
use crate::journal::Op;
use crate::recompute::{ComputeOutput, DEP_INPUT};
use crate::state::{Dependency, EntryData, State};
use crate::types::{ComponentKey, EntryKey, OccurrencePath, ParamKey, Transform, ValueInput};

/// The counter slot of user coordinate system names (after planes, axes and points).
const UCS_SLOT: usize = 3;
/// The undo label of `add`.
const ADD_LABEL: &str = "create user coordinate system";
/// The undo label of an edit of the geometry or an axis entity.
const EDIT_LABEL: &str = "edit user coordinate system";
/// The undo label of `deleteMe`.
const DELETE_LABEL: &str = "delete user coordinate system";

/// `UserCoordinateSystemGeometryTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum UcsGeometryType {
    /// A planar face.
    PlanarFace,
    /// A cylindrical, conical, spherical or toroidal face.
    NonPlanarFace,
    /// A sketch profile.
    Profile,
    /// A B-Rep edge.
    Edge,
    /// A sketch curve.
    SketchCurve,
    /// A construction point.
    ConstructionPoint,
    /// A sketch point.
    SketchPoint,
    /// A B-Rep vertex.
    Vertex,
}

/// `UserCoordinateSystemKeyPointTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum UcsKeyPointType {
    /// The start.
    Start = 0,
    /// The middle.
    Middle = 1,
    /// The end.
    End = 2,
    /// The centre.
    Center = 3,
}

impl UcsKeyPointType {
    /// The key point of an API value (0 to 3).
    #[must_use]
    pub const fn from_api(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Start),
            1 => Some(Self::Middle),
            2 => Some(Self::End),
            3 => Some(Self::Center),
            _ => None,
        }
    }
}

/// The six values of a coordinate system, in the order its model parameters are made.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum UcsValue {
    /// `offsetX`.
    OffsetX = 0,
    /// `offsetY`.
    OffsetY = 1,
    /// `offsetZ`.
    OffsetZ = 2,
    /// `angleX`.
    AngleX = 3,
    /// `angleY`.
    AngleY = 4,
    /// `angleZ`.
    AngleZ = 5,
}

impl UcsValue {
    const ROLES: [&'static str; 6] = [
        "OffsetX", "OffsetY", "OffsetZ", "AngleX", "AngleY", "AngleZ",
    ];

    const fn unit(slot: usize) -> SlotUnit {
        if slot < 3 {
            SlotUnit::Length
        } else {
            SlotUnit::Angle
        }
    }
}

/// `UserCoordinateSystemGeometry`: where a coordinate system sits (a transient value).
#[derive(Clone, Debug, PartialEq)]
pub struct UserCoordinateSystemGeometry {
    pub(crate) design: u64,
    pub(crate) kind: UcsGeometryType,
    pub(crate) key: UcsKeyPointType,
    pub(crate) entity: ConstructionEntity,
    pub(crate) edge: Option<ConstructionEntity>,
    pub(crate) origin: Option<[f64; 3]>,
}

impl UserCoordinateSystemGeometry {
    /// `geometryType`.
    #[must_use]
    pub const fn geometry_type(&self) -> UcsGeometryType {
        self.kind
    }

    /// `keyPointType`.
    #[must_use]
    pub const fn key_point_type(&self) -> UcsKeyPointType {
        self.key
    }

    /// `entity`: the defining entity.
    #[must_use]
    pub const fn entity(&self) -> &ConstructionEntity {
        &self.entity
    }

    /// The edge or sketch curve that qualifies the key point, when one was given.
    #[must_use]
    pub const fn edge(&self) -> Option<&ConstructionEntity> {
        self.edge.as_ref()
    }

    /// `origin`: the computed origin (`None` when the key point cannot be placed).
    #[must_use]
    pub const fn origin(&self) -> Option<[f64; 3]> {
        self.origin
    }
}

/// `UserCoordinateSystemInput`.
#[derive(Clone, Debug, PartialEq)]
pub struct UserCoordinateSystemInput {
    pub(crate) design: u64,
    pub(crate) component: u64,
    pub(crate) geometry: UserCoordinateSystemGeometry,
    pub(crate) values: [ValueInput; 6],
    pub(crate) x_axis: Option<ConstructionEntity>,
    pub(crate) z_axis: Option<ConstructionEntity>,
    pub(crate) global: [ValueInput; 2],
    pub(crate) creation_occurrence: Option<OccurrencePath>,
}

impl UserCoordinateSystemInput {
    /// `geometry`.
    #[must_use]
    pub const fn geometry(&self) -> &UserCoordinateSystemGeometry {
        &self.geometry
    }

    /// Sets `geometry`.
    ///
    /// # Errors
    /// Code 3 for a null geometry or one of another design.
    pub fn set_geometry(
        &mut self,
        geometry: Option<&UserCoordinateSystemGeometry>,
    ) -> DesignResult<bool> {
        api(|| {
            let g = geometry.ok_or_else(|| DesignError::bad_call(m::invalid_argument("value")))?;
            if g.design != self.design {
                return Err(DesignError::bad_call(m::OTHER_DESIGN));
            }
            self.geometry = g.clone();
            Ok(true)
        })
    }

    /// One of the six values (`angleX` … `offsetZ`).
    #[must_use]
    pub const fn value(&self, which: UcsValue) -> &ValueInput {
        &self.values[which as usize]
    }

    /// Sets one of the six values: a real is centimetres for offsets and radians for
    /// angles; a string is an expression.
    ///
    /// # Errors
    /// Code 3 for a boolean, a non-finite real or an expression of the wrong kind.
    pub fn set_value(
        &mut self,
        design: &Design,
        which: UcsValue,
        value: &ValueInput,
    ) -> DesignResult<bool> {
        api(|| {
            let slot = which as usize;
            design.check_value(value, UcsValue::unit(slot), UcsValue::ROLES[slot])?;
            self.values[slot] = value.clone();
            Ok(true)
        })
    }

    /// `xAxisEntity`.
    #[must_use]
    pub const fn x_axis_entity(&self) -> Option<&ConstructionEntity> {
        self.x_axis.as_ref()
    }

    /// Sets `xAxisEntity` (it cannot be cleared).
    ///
    /// # Errors
    /// Code 3 for a null entity.
    pub fn set_x_axis_entity(&mut self, entity: Option<&ConstructionEntity>) -> DesignResult<bool> {
        api(|| {
            self.x_axis = Some(
                entity
                    .cloned()
                    .ok_or_else(|| DesignError::bad_call(m::invalid_argument("value")))?,
            );
            Ok(true)
        })
    }

    /// `zAxisEntity`.
    #[must_use]
    pub const fn z_axis_entity(&self) -> Option<&ConstructionEntity> {
        self.z_axis.as_ref()
    }

    /// Sets `zAxisEntity` (it cannot be cleared).
    ///
    /// # Errors
    /// Code 3 for a null entity.
    pub fn set_z_axis_entity(&mut self, entity: Option<&ConstructionEntity>) -> DesignResult<bool> {
        api(|| {
            self.z_axis = Some(
                entity
                    .cloned()
                    .ok_or_else(|| DesignError::bad_call(m::invalid_argument("value")))?,
            );
            Ok(true)
        })
    }

    /// `globalOrientParameterOne` (`false`) or `globalOrientParameterTwo` (`true`).
    #[must_use]
    pub const fn global_orient_parameter(&self, second: bool) -> &ValueInput {
        &self.global[second as usize]
    }

    /// Sets a global orientation parameter. The placement rules of the API's geometry
    /// types do not read it.
    ///
    /// # Errors
    /// Code 3 for a boolean or a non-finite real.
    pub fn set_global_orient_parameter(
        &mut self,
        design: &Design,
        second: bool,
        value: &ValueInput,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_value(value, SlotUnit::Angle, "globalOrientParameter")?;
            self.global[usize::from(second)] = value.clone();
            Ok(true)
        })
    }

    /// `creationOccurrence`.
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<&OccurrencePath> {
        self.creation_occurrence.as_ref()
    }

    /// Sets `creationOccurrence`.
    ///
    /// # Errors
    /// Code 3 for an occurrence of another design or one that no longer exists.
    pub fn set_creation_occurrence(
        &mut self,
        design: &Design,
        occurrence: Option<OccurrencePath>,
    ) -> DesignResult<bool> {
        api(|| {
            if let Some(o) = &occurrence {
                design
                    .path_indices(o)
                    .map_err(|_| DesignError::bad_call(m::invalid_argument("occurrence")))?;
            }
            self.creation_occurrence = occurrence;
            Ok(true)
        })
    }
}

/// The stored definition of a coordinate system.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct UcsDef {
    /// The geometry type.
    pub kind: UcsGeometryType,
    /// The key point.
    pub key: UcsKeyPointType,
    /// The defining entity.
    pub entity: RefSpec,
    /// The edge or sketch curve that qualifies the key point.
    pub edge: Option<RefSpec>,
    /// The offsets and angles (expressions or reals; parameters once parametric).
    pub values: [Value; 6],
    /// The entity that fixes X.
    pub x_axis: Option<RefSpec>,
    /// The entity that fixes Z.
    pub z_axis: Option<RefSpec>,
    /// The global orientation parameters (radians or unitless).
    pub global: [f64; 2],
}

impl UcsDef {
    fn refs(&self) -> Vec<&RefSpec> {
        let mut out = vec![&self.entity];
        out.extend(self.edge.iter());
        out.extend(self.x_axis.iter());
        out.extend(self.z_axis.iter());
        out
    }

    fn suppliers(&self) -> Vec<u64> {
        let mut out = Vec::new();
        for r in self.refs() {
            r.suppliers(&mut out);
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}

/// The creation of a coordinate system, as the history records it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AddUcs {
    /// The owning component.
    pub component: u64,
    /// The definition.
    pub definition: UcsDef,
    /// The occurrence path of the creation occurrence.
    pub creation_path: Vec<u64>,
}

/// One user coordinate system.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct UcsRecord {
    /// The owning component.
    pub component: u64,
    /// The name.
    pub name: String,
    /// Whether it is a timeline feature.
    pub parametric: bool,
    /// The light bulb.
    pub light_bulb: bool,
    /// The definition.
    pub definition: UcsDef,
    /// The last good placement in the component's space.
    pub transform: Option<Transform>,
    /// The owned entities in the order of [`OWNED`].
    pub owned: [u64; 7],
    /// The occurrence path the system was created through.
    pub creation_path: Vec<u64>,
}

/// The owned entities, in creation order.
pub(crate) const OWNED: [OriginItem; 7] = [
    OriginItem::Point,
    OriginItem::XAxis,
    OriginItem::YAxis,
    OriginItem::ZAxis,
    OriginItem::XyPlane,
    OriginItem::XzPlane,
    OriginItem::YzPlane,
];

/// The user coordinate systems of a design by index.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct UcsStore {
    /// The records by index.
    pub records: BTreeMap<u64, UcsRecord>,
}

/// The local shape of an owned entity: the planes have normals +Z, +Y and +X.
fn local_shape(item: OriginItem) -> Shape {
    match item {
        OriginItem::Point => Shape::Point([0.0; 3]),
        OriginItem::XAxis => Shape::Axis(AxisLine::X),
        OriginItem::YAxis => Shape::Axis(AxisLine::Y),
        OriginItem::ZAxis => Shape::Axis(AxisLine::Z),
        OriginItem::XyPlane => Shape::Plane(PlaneFrame::XY),
        OriginItem::XzPlane => Shape::Plane(PlaneFrame {
            origin: [0.0; 3],
            u_direction: [0.0, 0.0, 1.0],
            v_direction: [1.0, 0.0, 0.0],
        }),
        OriginItem::YzPlane => Shape::Plane(PlaneFrame {
            origin: [0.0; 3],
            u_direction: [0.0, 1.0, 0.0],
            v_direction: [0.0, 0.0, 1.0],
        }),
    }
}

/// A placement failure: a recompute message, or a call failure for a key point that
/// passes the factory checks but cannot be placed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum UcsFailure {
    /// The defining geometry is missing.
    Origin,
    /// An axis entity is missing.
    Axis,
    /// The key point cannot be placed on the geometry.
    Internal,
}

impl UcsFailure {
    const fn message(self) -> KeyedMessage {
        match self {
            Self::Origin | Self::Internal => m::MATRIX_ORIGIN_MISSING,
            Self::Axis => m::MATRIX_AXIS_MISSING,
        }
    }
}

const WORLD_X: [f64; 3] = [1.0, 0.0, 0.0];
const WORLD_Z: [f64; 3] = [0.0, 0.0, 1.0];

/// The natural axis of a resolved entity: a plane's or planar face's normal (a reversed
/// face's is negated), the axis of a cylinder, cone or torus, a line's direction, the
/// axis of a circle or ellipse, the normal of another planar curve. Points and spheres
/// have none.
fn natural_axis(g: &Geo) -> Option<Vector3> {
    match g {
        Geo::Plane(f) => Some(v3(f.normal())),
        Geo::Axis(a) => Some(v3(a.direction)),
        Geo::Profile { plane, .. } | Geo::Sketch { plane, .. } => Some(v3(plane.normal())),
        Geo::Face {
            surface, reversed, ..
        } => match surface {
            SurfaceGeometry::Plane(f) => {
                let n = v3(f.normal());
                Some(if *reversed { -n } else { n })
            }
            SurfaceGeometry::Sphere { .. } => None,
            other => other.axis().map(|a| v3(a.direction)),
        },
        Geo::Curve(c) => {
            if let Some(l) = c.line() {
                Some(v3(l.direction))
            } else if let Some(a) = c.conic_axis() {
                Some(v3(a.direction))
            } else {
                c.plane().map(|f| v3(f.normal()))
            }
        }
        Geo::Path(_) | Geo::Point(_) => None,
    }
}

/// The key point of a curve: its start or end, the midpoint of its chord (`chord`) or
/// of its parameter range, or its centre.
fn curve_key_point(
    c: &geometry::CurveGeometry,
    key: UcsKeyPointType,
    chord: bool,
) -> Option<[f64; 3]> {
    match key {
        UcsKeyPointType::Start => c.start_point(),
        UcsKeyPointType::End => c.end_point(),
        UcsKeyPointType::Middle if chord => {
            let (a, b) = (c.start_point()?, c.end_point()?);
            Some(pa(p3(a) + (p3(b) - p3(a)) * 0.5))
        }
        UcsKeyPointType::Middle => c.parameter_midpoint(),
        UcsKeyPointType::Center => c.center(),
    }
}

/// A right-handed frame from a Z direction and an X reference made perpendicular to it.
fn frame_from(z: Vector3, x: Vector3) -> Option<[Vector3; 3]> {
    let z = unit(z)?;
    let x = unit(x - z * x.dot(z))?;
    Some([x, z.cross(x), z])
}

/// The X reference of a Z direction: `preferred`, unless it runs along Z, then world X,
/// or world Z when Z runs along world X.
fn x_reference(z: Vector3, preferred: Vector3) -> Vector3 {
    if !geometry::parallel(preferred, z, geometry::VECTOR_TOLERANCE) {
        return preferred;
    }
    if geometry::parallel(z, v3(WORLD_X), geometry::VECTOR_TOLERANCE) {
        v3(WORLD_Z)
    } else {
        v3(WORLD_X)
    }
}

/// The 3×3 rotation `Rx(a)·Ry(b)·Rz(c)` (row-major).
fn intrinsic_rotation(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
    let (sa, ca) = a.sin_cos();
    let (sb, cb) = b.sin_cos();
    let (sc, cc) = c.sin_cos();
    [
        [cb * cc, -cb * sc, sb],
        [ca * sc + sa * sb * cc, ca * cc - sa * sb * sc, -sa * cb],
        [sa * sc - ca * sb * cc, sa * cc + ca * sb * sc, ca * cb],
    ]
}

impl State {
    /// Whether user coordinate system `index` exists at the marker.
    pub(crate) fn ucs_live(&self, index: u64) -> bool {
        let Some(r) = self.construction.ucs.records.get(&index) else {
            return false;
        };
        if !self.component_live(r.component) {
            return false;
        }
        !(r.parametric && (self.entry(index).is_none() || self.is_rolled_back(index)))
    }

    /// The light bulb of a user coordinate system (off when it is gone).
    pub(crate) fn ucs_bulb(&self, index: u64) -> bool {
        self.construction
            .ucs
            .records
            .get(&index)
            .is_some_and(|r| r.light_bulb)
    }

    /// The origin, natural Z and X reference of a definition's geometry and key point.
    fn ucs_base(
        &self,
        def: &UcsDef,
        to_target: Option<&Transform>,
    ) -> Result<([f64; 3], Vector3, Vector3), UcsFailure> {
        let entity = self
            .resolve_ref(&def.entity, to_target)
            .ok_or(UcsFailure::Origin)?;
        let edge = match &def.edge {
            Some(e) => Some(self.resolve_ref(e, to_target).ok_or(UcsFailure::Origin)?),
            None => None,
        };
        let world_z = v3(WORLD_Z);
        let world_x = v3(WORLD_X);
        let z = natural_axis(&entity);
        match def.kind {
            UcsGeometryType::PlanarFace => {
                let Geo::Face { centroid, .. } = &entity else {
                    return Err(UcsFailure::Origin);
                };
                let z = z.ok_or(UcsFailure::Origin)?;
                match (def.key, edge.as_ref()) {
                    (UcsKeyPointType::Center, None) => Ok((*centroid, z, world_x)),
                    (UcsKeyPointType::Center, Some(Geo::Curve(c))) if c.is_conic() => {
                        Ok((c.center().ok_or(UcsFailure::Internal)?, z, world_x))
                    }
                    (UcsKeyPointType::Center, Some(_)) => Err(UcsFailure::Internal),
                    (key, Some(g @ Geo::Curve(c))) => {
                        let o = curve_key_point(c, key, true).ok_or(UcsFailure::Internal)?;
                        let x = c
                            .line()
                            .map(|l| {
                                let (s, e) = (c.start_point(), c.end_point());
                                match (s, e) {
                                    (Some(s), Some(e)) => v3(e) - v3(s),
                                    _ => v3(l.direction),
                                }
                            })
                            .or_else(|| natural_axis(g))
                            .unwrap_or(world_x);
                        Ok((o, z, x))
                    }
                    _ => Err(UcsFailure::Internal),
                }
            }
            UcsGeometryType::NonPlanarFace => {
                let Geo::Face {
                    surface, centroid, ..
                } = &entity
                else {
                    return Err(UcsFailure::Origin);
                };
                match surface {
                    SurfaceGeometry::Sphere { center, .. } => Ok((*center, world_z, world_x)),
                    SurfaceGeometry::Torus { center, axis, .. } => {
                        Ok((*center, v3(*axis), world_x))
                    }
                    SurfaceGeometry::Cylinder { .. } | SurfaceGeometry::Cone { .. } => {
                        let a = surface.axis().ok_or(UcsFailure::Origin)?;
                        let extent = match &def.entity {
                            RefSpec::Face { axial_extent, .. } => *axial_extent,
                            _ => None,
                        };
                        let at = |t: f64| pa(p3(a.origin) + v3(a.direction) * t);
                        let d = unit(v3(a.direction)).ok_or(UcsFailure::Origin)?;
                        let o = match (def.key, extent) {
                            (UcsKeyPointType::Start, Some([s, _])) => at(s),
                            (UcsKeyPointType::End, Some([_, e])) => at(e),
                            (UcsKeyPointType::Middle, Some([s, e])) => at((s + e) * 0.5),
                            (UcsKeyPointType::Middle, None) => a.project(*centroid),
                            _ => return Err(UcsFailure::Internal),
                        };
                        Ok((o, d, world_x))
                    }
                    _ => Err(UcsFailure::Origin),
                }
            }
            UcsGeometryType::Profile => {
                let Geo::Profile { point, .. } = &entity else {
                    return Err(UcsFailure::Origin);
                };
                let z = z.ok_or(UcsFailure::Origin)?;
                match (def.key, edge.as_ref()) {
                    (UcsKeyPointType::Center, _) | (_, None) => Ok((*point, z, world_x)),
                    (key, Some(Geo::Curve(c))) => Ok((
                        curve_key_point(c, key, false).ok_or(UcsFailure::Internal)?,
                        z,
                        world_x,
                    )),
                    _ => Err(UcsFailure::Internal),
                }
            }
            UcsGeometryType::Edge | UcsGeometryType::SketchCurve => {
                let Geo::Curve(c) = &entity else {
                    return Err(UcsFailure::Origin);
                };
                let o = curve_key_point(c, def.key, false).ok_or(UcsFailure::Internal)?;
                Ok((o, z.unwrap_or(world_z), world_x))
            }
            UcsGeometryType::ConstructionPoint
            | UcsGeometryType::SketchPoint
            | UcsGeometryType::Vertex => {
                let p = entity.point().ok_or(UcsFailure::Origin)?;
                Ok((p, world_z, world_x))
            }
        }
    }

    /// The placement of a definition in the space an entity created through `to_target`
    /// lives in.
    pub(crate) fn ucs_placement(
        &self,
        def: &UcsDef,
        to_target: Option<&Transform>,
    ) -> Result<Transform, UcsFailure> {
        let (origin, z, xref) = self.ucs_base(def, to_target)?;
        let [mut x, _, mut z] = frame_from(z, x_reference(z, xref)).ok_or(UcsFailure::Internal)?;
        let axis_of = |r: &Option<RefSpec>| -> Result<Option<Vector3>, UcsFailure> {
            match r {
                None => Ok(None),
                Some(r) => {
                    let g = self.resolve_ref(r, to_target).ok_or(UcsFailure::Axis)?;
                    Ok(natural_axis(&g).and_then(unit))
                }
            }
        };
        let dz = axis_of(&def.z_axis)?;
        let dx = axis_of(&def.x_axis)?;
        if let Some(d) = dz {
            let old_z = z;
            z = d;
            if geometry::parallel(x, z, geometry::VECTOR_TOLERANCE) {
                x = old_z;
            }
            x = unit(x - z * x.dot(z)).ok_or(UcsFailure::Internal)?;
        }
        if let Some(d) = dx {
            if dz.is_some() && geometry::parallel(d, z, geometry::VECTOR_TOLERANCE) {
                // Both directions run together: X falls back to the world reference.
                x = unit({
                    let r = x_reference(z, v3(WORLD_X));
                    r - z * r.dot(z)
                })
                .ok_or(UcsFailure::Internal)?;
            } else {
                let old_x = x;
                x = d;
                if geometry::parallel(z, x, geometry::VECTOR_TOLERANCE) {
                    z = old_x;
                }
                z = unit(z - x * z.dot(x)).ok_or(UcsFailure::Internal)?;
            }
        }
        let y = z.cross(x);
        let values = self.ucs_values(def).ok_or(UcsFailure::Internal)?;
        let o = p3(origin) + x * values[0] + y * values[1] + z * values[2];
        let r = intrinsic_rotation(values[3], values[4], values[5]);
        let base = [x, y, z];
        let column = |j: usize| base[0] * r[0][j] + base[1] * r[1][j] + base[2] * r[2][j];
        let (fx, fy, fz) = (column(0), column(1), column(2));
        let o = pa(o);
        Ok([
            fx.x, fy.x, fz.x, o[0], //
            fx.y, fy.y, fz.y, o[1], //
            fx.z, fy.z, fz.z, o[2], //
            0.0, 0.0, 0.0, 1.0,
        ])
    }

    /// The six values in internal units.
    fn ucs_values(&self, def: &UcsDef) -> Option<[f64; 6]> {
        let mut out = [0.0; 6];
        for (k, v) in def.values.iter().enumerate() {
            out[k] = match v {
                Value::Param(p) => self.params.value(*p)?,
                Value::Real(r) => *r,
                Value::Expression(e) => super::record::evaluate(self, e, UcsValue::unit(k)).ok()?,
            };
        }
        Some(out)
    }

    /// Places the owned entities of a coordinate system at its placement.
    fn place_owned(&mut self, index: u64) {
        let Some(r) = self.construction.ucs.records.get(&index) else {
            return;
        };
        let (Some(t), owned) = (r.transform, r.owned) else {
            return;
        };
        for (item, i) in OWNED.iter().zip(owned) {
            let shape = transform_shape(&local_shape(*item), &t);
            if let Some(rec) = self.construction.records.get_mut(&i) {
                rec.shape = Some(shape);
                rec.definition = fixed_definition(shape);
            }
        }
    }

    pub(crate) fn apply_add_ucs(
        &mut self,
        add: &AddUcs,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        if !self.components.contains_key(&add.component) {
            return Err(DesignError::internal(
                "coordinate system in an unknown component",
            ));
        }
        let parametric = self.parametric();
        let n = self.next_construction_number(add.component, UCS_SLOT);
        let index = if parametric {
            let index = self.insert_at_marker(EntryData::Ucs, events)?;
            if let Some(e) = self.entry_mut(index) {
                e.component = add.component;
            }
            index
        } else {
            self.alloc()
        };
        let mut definition = add.definition.clone();
        if parametric {
            for (k, value) in definition.values.iter_mut().enumerate() {
                let expression = match value {
                    Value::Expression(e) => e.clone(),
                    Value::Real(v) => real_literal(*v, UcsValue::unit(k)),
                    Value::Param(_) => continue,
                };
                let p = self.new_model_parameter(
                    index,
                    UcsValue::ROLES[k],
                    &expression,
                    UcsValue::unit(k),
                    events,
                )?;
                *value = Value::Param(p);
            }
            self.write_through();
            for supplier in definition.suppliers() {
                if supplier != index && self.entry(supplier).is_some() {
                    self.deps.push(Dependency {
                        supplier,
                        consumer: index,
                        bits: DEP_INPUT,
                    });
                }
            }
        }
        let mut owned = [0; 7];
        for (slot, item) in OWNED.iter().enumerate() {
            let i = self.alloc();
            owned[slot] = i;
            let shape = local_shape(*item);
            self.construction.records.insert(
                i,
                ConstructionRecord {
                    kind: item.kind(),
                    component: add.component,
                    name: item.name().to_owned(),
                    definition: fixed_definition(shape),
                    parametric: false,
                    base_feature: None,
                    ucs: Some(index),
                    light_bulb: false,
                    extended: false,
                    bounds: None,
                    creation_path: add.creation_path.clone(),
                    shape: None,
                },
            );
        }
        let transform = if parametric {
            None
        } else {
            let to_target = self.ucs_target_map(&add.creation_path);
            Some(
                self.ucs_placement(&definition, to_target.as_ref())
                    .map_err(|_| DesignError::internal("the coordinate system cannot be placed"))?,
            )
        };
        self.construction.ucs.records.insert(
            index,
            UcsRecord {
                component: add.component,
                name: format!("User Coordinate System{n}"),
                parametric,
                light_bulb: true,
                definition,
                transform,
                owned,
                creation_path: add.creation_path.clone(),
            },
        );
        self.place_owned(index);
        self.touch(add.component);
        Ok(())
    }

    /// Replaces a coordinate system's geometry and axis entities, keeping its value
    /// parameters.
    pub(crate) fn apply_redefine_ucs(&mut self, index: u64, def: &UcsDef) -> DesignResult<()> {
        let r = self
            .construction
            .ucs
            .records
            .get_mut(&index)
            .filter(|r| r.parametric)
            .ok_or_else(|| {
                DesignError::internal("redefine of a coordinate system without history")
            })?;
        let mut new = def.clone();
        new.values.clone_from(&r.definition.values);
        r.definition = new.clone();
        self.deps.retain(|d| d.consumer != index);
        for supplier in new.suppliers() {
            if supplier != index && self.entry(supplier).is_some() {
                self.deps.push(Dependency {
                    supplier,
                    consumer: index,
                    bits: DEP_INPUT,
                });
            }
        }
        self.edited.insert(crate::state::Node::Entry(index));
        Ok(())
    }

    /// Removes a coordinate system and its owned entities.
    pub(crate) fn forget_ucs(&mut self, index: u64) {
        let Some(r) = self.construction.ucs.records.remove(&index) else {
            return;
        };
        for i in r.owned {
            self.construction.records.remove(&i);
        }
        self.touch(r.component);
    }

    fn ucs_target_map(&self, creation_path: &[u64]) -> Option<Transform> {
        if creation_path.is_empty() {
            return None;
        }
        crate::matrix::inverse(&self.path_transform(creation_path)?)
    }

    /// The recompute of a parametric coordinate system: a placement that cannot be made
    /// keeps the last good one and reports an error.
    pub(crate) fn compute_ucs(&mut self, index: u64) -> ComputeOutput {
        let mut out = ComputeOutput::default();
        let Some(r) = self.construction.ucs.records.get(&index) else {
            return out;
        };
        let def = r.definition.clone();
        let to_target = self.ucs_target_map(&r.creation_path);
        match self.ucs_placement(&def, to_target.as_ref()) {
            Ok(t) => {
                if let Some(r) = self.construction.ucs.records.get_mut(&index) {
                    r.transform = Some(t);
                }
                self.place_owned(index);
            }
            Err(f) => out.statuses.push(ComputeStatus::error(f.message().key)),
        }
        out
    }

    /// The coordinate systems of a component that exist at the marker, in creation order.
    pub(crate) fn live_ucs(&self, component: u64) -> Vec<u64> {
        self.construction
            .ucs
            .records
            .iter()
            .filter(|(i, r)| r.component == component && self.ucs_live(**i))
            .map(|(i, _)| *i)
            .collect()
    }
}

impl Design {
    // =================================================================== geometry

    fn ucs_key_point(value: i32) -> DesignResult<UcsKeyPointType> {
        UcsKeyPointType::from_api(value)
            .ok_or_else(|| DesignError::bad_call(m::invalid_argument("keyPointType")))
    }

    fn ucs_geometry(
        &self,
        kind: UcsGeometryType,
        key: UcsKeyPointType,
        entity: &ConstructionEntity,
        edge: Option<&ConstructionEntity>,
    ) -> DesignResult<UserCoordinateSystemGeometry> {
        let def = UcsDef {
            kind,
            key,
            entity: self.ref_spec(entity)?,
            edge: edge.map(|e| self.ref_spec(e)).transpose()?,
            values: std::array::from_fn(|_| Value::Real(0.0)),
            x_axis: None,
            z_axis: None,
            global: [0.0; 2],
        };
        let origin = self.state.ucs_base(&def, None).ok().map(|(o, _, _)| o);
        Ok(UserCoordinateSystemGeometry {
            design: self.state.uid,
            kind,
            key,
            entity: entity.clone(),
            edge: edge.cloned(),
            origin,
        })
    }

    /// `UserCoordinateSystemGeometry.createByPlanarFace(face, edge, keyPointType)`.
    ///
    /// # Errors
    /// Code 3 for a face that is not planar, an edge argument that is not an edge, a
    /// key point other than Center without an edge or on a closed circle or ellipse, an
    /// edge that is not on the face, or a key point value out of range.
    pub fn create_ucs_geometry_by_planar_face(
        &self,
        face: Option<&ConstructionEntity>,
        edge: Option<&ConstructionEntity>,
        key_point: i32,
    ) -> DesignResult<UserCoordinateSystemGeometry> {
        api(|| {
            let key = Self::ucs_key_point(key_point)?;
            let Some(ConstructionEntity::Face(f)) = face else {
                return Err(DesignError::bad_call(m::invalid_argument("face")));
            };
            self.check_handle(face.expect("a face"), "face")?;
            if f.surface.plane().is_none() {
                return Err(DesignError::bad_call("the face should be planar"));
            }
            let edge_ref = match edge {
                None => None,
                Some(ConstructionEntity::Edge(e)) => Some(e),
                Some(_) => return Err(DesignError::bad_call(m::invalid_argument("edge"))),
            };
            if key != UcsKeyPointType::Center {
                let Some(e) = edge_ref else {
                    return Err(DesignError::bad_call(
                        "the key point must be Center when the edge is null",
                    ));
                };
                if e.body != f.body || (!f.edge_ids.is_empty() && !f.edge_ids.contains(&e.id)) {
                    return Err(DesignError::bad_call("the edge is not an edge of the face"));
                }
                if e.curve.is_closed() && e.curve.is_conic() {
                    return Err(DesignError::bad_call(
                        "the key point must be Center for a circular or elliptical curve",
                    ));
                }
            }
            self.ucs_geometry(
                UcsGeometryType::PlanarFace,
                key,
                face.expect("a face"),
                edge,
            )
        })
    }

    /// `UserCoordinateSystemGeometry.createByNonPlanarFace(face, keyPointType)`.
    ///
    /// # Errors
    /// Code 3 for an argument that is not a face, a planar face, a face that is not a
    /// cylinder, cone, sphere or torus, or a key point the surface does not take.
    pub fn create_ucs_geometry_by_non_planar_face(
        &self,
        face: Option<&ConstructionEntity>,
        key_point: i32,
    ) -> DesignResult<UserCoordinateSystemGeometry> {
        api(|| {
            let key = Self::ucs_key_point(key_point)?;
            let Some(e @ ConstructionEntity::Face(f)) = face else {
                return Err(DesignError::bad_call(m::invalid_argument("face")));
            };
            self.check_handle(e, "face")?;
            let center = key == UcsKeyPointType::Center;
            match &f.surface {
                SurfaceGeometry::Plane(_) => {
                    return Err(DesignError::bad_call("the face should be non-planar"));
                }
                SurfaceGeometry::Sphere { .. } | SurfaceGeometry::Torus { .. } if !center => {
                    return Err(DesignError::bad_call(
                        "the key point must be Center for a spherical or toroidal face",
                    ));
                }
                SurfaceGeometry::Cylinder { .. } | SurfaceGeometry::Cone { .. } if center => {
                    return Err(DesignError::bad_call(
                        "the key point cannot be Center for a cylindrical or conical face",
                    ));
                }
                SurfaceGeometry::Sphere { .. }
                | SurfaceGeometry::Torus { .. }
                | SurfaceGeometry::Cylinder { .. }
                | SurfaceGeometry::Cone { .. } => {}
                _ => {
                    return Err(DesignError::bad_call(
                        "the face is limited to cylinders, cones, spheres and tori",
                    ));
                }
            }
            self.ucs_geometry(UcsGeometryType::NonPlanarFace, key, e, None)
        })
    }

    /// `UserCoordinateSystemGeometry.createByProfile(profile, sketchCurve, keyPointType)`.
    ///
    /// # Errors
    /// Code 3 for an argument that is not a profile, a key point other than Center
    /// without a curve, a curve that is not on the profile or a closed curve with a key
    /// point other than Center.
    pub fn create_ucs_geometry_by_profile(
        &self,
        profile: Option<&ConstructionEntity>,
        curve: Option<&ConstructionEntity>,
        key_point: i32,
    ) -> DesignResult<UserCoordinateSystemGeometry> {
        api(|| {
            let key = Self::ucs_key_point(key_point)?;
            let Some(e @ ConstructionEntity::Profile(p)) = profile else {
                return Err(DesignError::bad_call(m::invalid_argument("profile")));
            };
            self.check_handle(e, "profile")?;
            if key == UcsKeyPointType::Center {
                return self.ucs_geometry(UcsGeometryType::Profile, key, e, curve);
            }
            let c = match curve {
                None => {
                    return Err(DesignError::bad_call(
                        "the key point must be Center when the sketch curve is null",
                    ));
                }
                Some(ConstructionEntity::SketchCurve(c)) => c,
                Some(_) => {
                    return Err(DesignError::new(
                        ErrorCode::InternalValidation,
                        "the curve is not a sketch curve",
                    ));
                }
            };
            if !p.curves.iter().any(|pc| pc.curve == c.curve) {
                return Err(DesignError::bad_call(
                    "the sketch curve is not on the profile",
                ));
            }
            if c.curve.is_closed() {
                return Err(DesignError::bad_call(
                    "the key point must be Center for a closed curve",
                ));
            }
            self.ucs_geometry(UcsGeometryType::Profile, key, e, curve)
        })
    }

    /// `UserCoordinateSystemGeometry.createByCurve(curve, keyPointType)`.
    ///
    /// # Errors
    /// Code 3 for an argument that is not an edge or sketch curve, a key point other
    /// than Center on a closed sketch curve or a closed circular or elliptical edge, or
    /// Center on an open sketch curve or a non-circular edge.
    pub fn create_ucs_geometry_by_curve(
        &self,
        curve: Option<&ConstructionEntity>,
        key_point: i32,
    ) -> DesignResult<UserCoordinateSystemGeometry> {
        api(|| {
            let key = Self::ucs_key_point(key_point)?;
            let center = key == UcsKeyPointType::Center;
            let (kind, e, c) = match curve {
                Some(e @ ConstructionEntity::SketchCurve(c)) => {
                    (UcsGeometryType::SketchCurve, e, &c.curve)
                }
                Some(e @ ConstructionEntity::Edge(edge)) => (UcsGeometryType::Edge, e, &edge.curve),
                _ => return Err(DesignError::bad_call(m::invalid_argument("curve"))),
            };
            self.check_handle(e, "curve")?;
            match kind {
                UcsGeometryType::SketchCurve => {
                    if c.is_closed() && !center {
                        return Err(DesignError::bad_call(
                            "the key point must be Center for a closed curve",
                        ));
                    }
                    if !c.is_closed() && center {
                        return Err(DesignError::bad_call(
                            "the key point cannot be Center for an open curve",
                        ));
                    }
                }
                _ => {
                    if c.is_closed() && c.is_conic() && !center {
                        return Err(DesignError::bad_call(
                            "the key point must be Center for a circular or elliptical curve",
                        ));
                    }
                    if center && !c.is_circular() {
                        return Err(DesignError::bad_call(
                            "the key point cannot be Center for a non-circular edge",
                        ));
                    }
                }
            }
            self.ucs_geometry(kind, key, e, None)
        })
    }

    /// `UserCoordinateSystemGeometry.createByPoint(point)`: a construction point, sketch
    /// point or vertex, with the Center key point.
    ///
    /// # Errors
    /// Code 3 for another kind of argument.
    pub fn create_ucs_geometry_by_point(
        &self,
        point: Option<&ConstructionEntity>,
    ) -> DesignResult<UserCoordinateSystemGeometry> {
        api(|| {
            let (kind, e) = match point {
                Some(e @ ConstructionEntity::Construction(k))
                    if k.kind() == ConstructionKind::Point =>
                {
                    (UcsGeometryType::ConstructionPoint, e)
                }
                Some(e @ ConstructionEntity::SketchPoint(_)) => (UcsGeometryType::SketchPoint, e),
                Some(e @ ConstructionEntity::Vertex(_)) => (UcsGeometryType::Vertex, e),
                _ => return Err(DesignError::bad_call(m::invalid_argument("point"))),
            };
            self.check_handle(e, "point")?;
            self.ucs_geometry(kind, UcsKeyPointType::Center, e, None)
        })
    }

    // =================================================================== collection

    /// `UserCoordinateSystems.createInput(geometry)`.
    ///
    /// # Errors
    /// Code 3 for a null geometry, a geometry or component of another design, or a
    /// component that no longer exists.
    pub fn create_ucs_input(
        &self,
        component: ComponentKey,
        geometry: Option<&UserCoordinateSystemGeometry>,
    ) -> DesignResult<UserCoordinateSystemInput> {
        api(|| {
            let g = geometry.ok_or_else(|| DesignError::bad_call(m::INVALID_GEOMETRY))?;
            if g.design != self.state.uid {
                return Err(DesignError::bad_call(m::OTHER_DESIGN));
            }
            let c = self.component_index(component)?;
            Ok(UserCoordinateSystemInput {
                design: self.state.uid,
                component: c,
                geometry: g.clone(),
                values: std::array::from_fn(|_| ValueInput::Real(0.0)),
                x_axis: None,
                z_axis: None,
                global: [ValueInput::Real(0.0), ValueInput::Real(0.0)],
                creation_occurrence: None,
            })
        })
    }

    /// `UserCoordinateSystems.add(input)`: at the marker in a parametric design.
    ///
    /// # Errors
    /// Code 3 for a null input or one of another design, a read-only or deleted
    /// component, or an axis entity that cannot be found; code 2 for a key point that
    /// cannot be placed on its geometry.
    pub fn add_ucs(&mut self, input: Option<&UserCoordinateSystemInput>) -> DesignResult<UcsKey> {
        api(|| {
            let input = input.ok_or_else(|| DesignError::bad_call(m::invalid_argument("input")))?;
            if input.design != self.state.uid {
                return Err(DesignError::bad_call(m::OTHER_DESIGN));
            }
            let component = input.component;
            if !self.state.component_live(component) {
                return Err(DesignError::new(ErrorCode::ObjectDeleted, m::DELETED));
            }
            if self.state.components[&component].kind.is_read_only() {
                return Err(DesignError::bad_call(
                    "the coordinate system is in a read-only component and cannot be edited",
                ));
            }
            let creation_path = match &input.creation_occurrence {
                None => Vec::new(),
                Some(o) => self
                    .path_indices(o)
                    .map_err(|_| DesignError::bad_call(m::invalid_argument("occurrence")))?,
            };
            let definition = self.ucs_definition(input)?;
            let to_target = self.state.ucs_target_map(&creation_path);
            self.check_placement(&definition, to_target.as_ref())?;
            let index = self.state.next_index;
            self.commit(
                ADD_LABEL,
                true,
                vec![Op::Construction(ConstructionOp::AddUcs(Box::new(AddUcs {
                    component,
                    definition,
                    creation_path,
                })))],
            )?;
            if self.state.parametric() {
                self.withdraw_failed_compute(index)?;
            }
            Ok(self.ucs_key(index))
        })
    }

    fn ucs_definition(&self, input: &UserCoordinateSystemInput) -> DesignResult<UcsDef> {
        let g = &input.geometry;
        let value = |v: &ValueInput| super::input::value(v);
        let global = |k: usize| match &input.global[k] {
            ValueInput::Real(r) => *r,
            v => self
                .check_value(v, SlotUnit::Angle, "globalOrientParameter")
                .unwrap_or(0.0),
        };
        Ok(UcsDef {
            kind: g.kind,
            key: g.key,
            entity: self.ref_spec(&g.entity)?,
            edge: g.edge.as_ref().map(|e| self.ref_spec(e)).transpose()?,
            values: std::array::from_fn(|k| value(&input.values[k])),
            x_axis: input
                .x_axis
                .as_ref()
                .map(|e| self.ref_spec(e))
                .transpose()?,
            z_axis: input
                .z_axis
                .as_ref()
                .map(|e| self.ref_spec(e))
                .transpose()?,
            global: [global(0), global(1)],
        })
    }

    /// The placement checks `add` and the edits make before submitting.
    fn check_placement(&self, def: &UcsDef, to_target: Option<&Transform>) -> DesignResult<()> {
        match self.state.ucs_placement(def, to_target) {
            Ok(_) => Ok(()),
            Err(UcsFailure::Axis) => Err(DesignError::bad_call("invalid x or z axis entity")),
            Err(UcsFailure::Origin) => Err(DesignError::bad_call(
                "a valid coordinate system definition was not provided",
            )),
            Err(UcsFailure::Internal) => Err(DesignError::internal(
                "the key point cannot be placed on its geometry",
            )),
        }
    }

    fn ucs_key(&self, index: u64) -> UcsKey {
        UcsKey {
            design: self.state.uid,
            index,
            context: Vec::new(),
        }
    }

    /// `Component.userCoordinateSystems`: the systems that exist at the marker.
    ///
    /// # Errors
    /// Code 3 for a component of another design; code 2 for one that no longer exists.
    pub fn user_coordinate_systems(&self, component: ComponentKey) -> DesignResult<Vec<UcsKey>> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self
                .state
                .live_ucs(c)
                .into_iter()
                .map(|i| self.ucs_key(i))
                .collect())
        })
    }

    /// `UserCoordinateSystems.item(index)`; `None` out of range.
    ///
    /// # Errors
    /// As [`Design::user_coordinate_systems`].
    pub fn ucs_item(&self, component: ComponentKey, index: usize) -> DesignResult<Option<UcsKey>> {
        Ok(self
            .user_coordinate_systems(component)?
            .into_iter()
            .nth(index))
    }

    /// `UserCoordinateSystems.itemByName(name)`: the first with exactly this name.
    ///
    /// # Errors
    /// As [`Design::user_coordinate_systems`].
    pub fn ucs_item_by_name(
        &self,
        component: ComponentKey,
        name: &str,
    ) -> DesignResult<Option<UcsKey>> {
        Ok(self
            .user_coordinate_systems(component)?
            .into_iter()
            .find(|k| self.ucs_name(k).is_ok_and(|n| n == name)))
    }

    // =================================================================== members

    fn ucs_record(&self, k: &UcsKey) -> DesignResult<&UcsRecord> {
        if k.design != self.state.uid {
            return Err(DesignError::bad_call(m::OTHER_DESIGN));
        }
        if !self.state.ucs_live(k.index) {
            return Err(DesignError::new(ErrorCode::ObjectDeleted, m::DELETED));
        }
        self.state
            .construction
            .ucs
            .records
            .get(&k.index)
            .ok_or_else(|| DesignError::new(ErrorCode::ObjectDeleted, m::DELETED))
    }

    /// `name`.
    ///
    /// # Errors
    /// Code 3 for a handle of another design; code 2 when it no longer exists.
    pub fn ucs_name(&self, k: &UcsKey) -> DesignResult<String> {
        api(|| Ok(self.ucs_record(k)?.name.clone()))
    }

    /// Sets `name`.
    ///
    /// # Errors
    /// As [`Design::ucs_name`]; code 3 for an empty name.
    pub fn set_ucs_name(&mut self, k: &UcsKey, name: &str) -> DesignResult<bool> {
        api(|| {
            let parametric = self.ucs_record(k)?.parametric;
            if name.is_empty() {
                return Err(DesignError::bad_call("the name must not be empty"));
            }
            let op = if parametric {
                Op::RenameEntry(k.index, name.to_owned())
            } else {
                Op::Construction(ConstructionOp::RenameUcs(k.index, name.to_owned()))
            };
            self.commit("rename", true, vec![op])?;
            Ok(true)
        })
    }

    /// `parentComponent`.
    ///
    /// # Errors
    /// As [`Design::ucs_name`].
    pub fn ucs_component(&self, k: &UcsKey) -> DesignResult<ComponentKey> {
        api(|| {
            let c = self.ucs_record(k)?.component;
            Ok(self.component_key(c))
        })
    }

    /// `timelineObject` (`None` in a direct design).
    ///
    /// # Errors
    /// As [`Design::ucs_name`].
    pub fn ucs_timeline_object(&self, k: &UcsKey) -> DesignResult<Option<EntryKey>> {
        api(|| {
            let parametric = self.ucs_record(k)?.parametric;
            Ok(parametric.then(|| self.state.entry_key(k.index)))
        })
    }

    /// `transform`: the last good placement (seen through the handle's occurrences).
    ///
    /// # Errors
    /// As [`Design::ucs_name`].
    pub fn ucs_transform(&self, k: &UcsKey) -> DesignResult<Transform> {
        api(|| {
            let t = self
                .ucs_record(k)?
                .transform
                .unwrap_or(crate::types::IDENTITY);
            if k.context.is_empty() {
                return Ok(t);
            }
            let path = self
                .state
                .path_transform(&k.context)
                .ok_or_else(|| DesignError::new(ErrorCode::ObjectDeleted, m::DELETED))?;
            Ok(crate::matrix::multiply(&path, &t))
        })
    }

    /// `geometry`.
    ///
    /// # Errors
    /// As [`Design::ucs_name`]; code 2 when the defining geometry no longer exists.
    pub fn ucs_geometry_of(&self, k: &UcsKey) -> DesignResult<UserCoordinateSystemGeometry> {
        api(|| {
            let r = self.ucs_record(k)?;
            let def = &r.definition;
            let to_target = self.state.ucs_target_map(&r.creation_path);
            let origin = self
                .state
                .ucs_base(def, to_target.as_ref())
                .map_err(|_| {
                    DesignError::internal(
                        "the defining geometry of the coordinate system no longer exists",
                    )
                })?
                .0;
            Ok(UserCoordinateSystemGeometry {
                design: self.state.uid,
                kind: def.kind,
                key: def.key,
                entity: self.ref_entity(&def.entity),
                edge: def.edge.as_ref().map(|e| self.ref_entity(e)),
                origin: Some(origin),
            })
        })
    }

    /// `xAxisEntity` (`None` when no X entity is recorded).
    ///
    /// # Errors
    /// As [`Design::ucs_name`].
    pub fn ucs_x_axis_entity(&self, k: &UcsKey) -> DesignResult<Option<ConstructionEntity>> {
        api(|| {
            Ok(self
                .ucs_record(k)?
                .definition
                .x_axis
                .as_ref()
                .map(|r| self.ref_entity(r)))
        })
    }

    /// `zAxisEntity` (`None` when no Z entity is recorded).
    ///
    /// # Errors
    /// As [`Design::ucs_name`].
    pub fn ucs_z_axis_entity(&self, k: &UcsKey) -> DesignResult<Option<ConstructionEntity>> {
        api(|| {
            Ok(self
                .ucs_record(k)?
                .definition
                .z_axis
                .as_ref()
                .map(|r| self.ref_entity(r)))
        })
    }

    /// The model parameter of one of the six values (`angleX` … `offsetZ`); `None` in a
    /// direct design.
    ///
    /// # Errors
    /// As [`Design::ucs_name`].
    pub fn ucs_parameter(&self, k: &UcsKey, which: UcsValue) -> DesignResult<Option<ParamKey>> {
        api(|| {
            Ok(
                match &self.ucs_record(k)?.definition.values[which as usize] {
                    Value::Param(p) => Some(self.state.param_key(*p)),
                    _ => None,
                },
            )
        })
    }

    /// The owned construction entity of an item (`originConstructionPoint`,
    /// `xConstructionAxis`, …, `yZConstructionPlane`).
    ///
    /// # Errors
    /// As [`Design::ucs_name`].
    pub fn ucs_construction(&self, k: &UcsKey, item: OriginItem) -> DesignResult<ConstructionKey> {
        api(|| {
            let r = self.ucs_record(k)?;
            let slot = OWNED.iter().position(|i| *i == item).unwrap_or(0);
            Ok(ConstructionKey {
                design: self.state.uid,
                kind: item.kind(),
                target: Target::User(r.owned[slot]),
                context: k.context.clone(),
            })
        })
    }

    /// The edit checks of the geometry and axis setters: a feature that exists, is not
    /// suppressed, and that the marker sits before.
    fn ucs_editable(&self, k: &UcsKey) -> DesignResult<UcsDef> {
        if k.design != self.state.uid {
            return Err(DesignError::bad_call(m::OTHER_DESIGN));
        }
        let r = self
            .state
            .construction
            .ucs
            .records
            .get(&k.index)
            .ok_or_else(|| DesignError::new(ErrorCode::ObjectDeleted, m::DELETED))?;
        if !r.parametric || self.state.entry(k.index).is_none() {
            return Err(DesignError::bad_call(
                "the coordinate system cannot be edited",
            ));
        }
        if self.state.entry(k.index).is_some_and(|e| e.suppressed) {
            return Err(DesignError::bad_call(
                "the coordinate system cannot be edited until it is unsuppressed",
            ));
        }
        if !self.state.is_rolled_back(k.index) {
            return Err(DesignError::bad_call(
                "the coordinate system cannot be edited before rolling back",
            ));
        }
        let mut def = r.definition.clone();
        // An edit rebuilds the input from the current values; the global orientation
        // parameters are not part of it.
        def.global = [0.0; 2];
        Ok(def)
    }

    fn redefine_ucs(&mut self, k: &UcsKey, def: UcsDef) -> DesignResult<bool> {
        let creation_path = self.state.construction.ucs.records[&k.index]
            .creation_path
            .clone();
        let to_target = self.state.ucs_target_map(&creation_path);
        self.check_placement(&def, to_target.as_ref())?;
        self.commit(
            EDIT_LABEL,
            true,
            vec![Op::Construction(ConstructionOp::RedefineUcs {
                index: k.index,
                definition: Box::new(def),
            })],
        )?;
        Ok(true)
    }

    /// Sets `geometry` (the marker must be before the coordinate system).
    ///
    /// # Errors
    /// Code 3 for a null geometry, a direct design, a suppressed feature or a marker
    /// after the feature; as `add` for a geometry that cannot place it.
    pub fn set_ucs_geometry(
        &mut self,
        k: &UcsKey,
        geometry: Option<&UserCoordinateSystemGeometry>,
    ) -> DesignResult<bool> {
        api(|| {
            let g = geometry.ok_or_else(|| DesignError::bad_call(m::invalid_argument("value")))?;
            let mut def = self.ucs_editable(k)?;
            if g.design != self.state.uid {
                return Err(DesignError::bad_call(m::OTHER_DESIGN));
            }
            def.kind = g.kind;
            def.key = g.key;
            def.entity = self.ref_spec(&g.entity)?;
            def.edge = g.edge.as_ref().map(|e| self.ref_spec(e)).transpose()?;
            self.redefine_ucs(k, def)
        })
    }

    /// Sets `xAxisEntity` (the marker must be before the coordinate system).
    ///
    /// # Errors
    /// As [`Design::set_ucs_geometry`].
    pub fn set_ucs_x_axis_entity(
        &mut self,
        k: &UcsKey,
        entity: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            let e = entity.ok_or_else(|| DesignError::bad_call(m::invalid_argument("value")))?;
            let mut def = self.ucs_editable(k)?;
            def.x_axis = Some(self.ref_spec(e)?);
            self.redefine_ucs(k, def)
        })
    }

    /// Sets `zAxisEntity` (the marker must be before the coordinate system).
    ///
    /// # Errors
    /// As [`Design::set_ucs_geometry`].
    pub fn set_ucs_z_axis_entity(
        &mut self,
        k: &UcsKey,
        entity: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            let e = entity.ok_or_else(|| DesignError::bad_call(m::invalid_argument("value")))?;
            let mut def = self.ucs_editable(k)?;
            def.z_axis = Some(self.ref_spec(e)?);
            self.redefine_ucs(k, def)
        })
    }

    /// `isLightBulbOn`.
    ///
    /// # Errors
    /// As [`Design::ucs_name`].
    pub fn ucs_light_bulb(&self, k: &UcsKey) -> DesignResult<bool> {
        api(|| Ok(self.ucs_record(k)?.light_bulb))
    }

    /// Sets `isLightBulbOn`.
    ///
    /// # Errors
    /// As [`Design::ucs_name`].
    pub fn set_ucs_light_bulb(&mut self, k: &UcsKey, on: bool) -> DesignResult<bool> {
        api(|| {
            self.ucs_record(k)?;
            self.commit(
                "show or hide user coordinate system",
                true,
                vec![Op::Construction(ConstructionOp::SetUcsBulb(k.index, on))],
            )?;
            Ok(true)
        })
    }

    /// `isVisible`: the light bulb, the component's construction folder and the
    /// occurrences on the way to it.
    ///
    /// # Errors
    /// As [`Design::ucs_name`].
    pub fn ucs_is_visible(&self, k: &UcsKey) -> DesignResult<bool> {
        api(|| {
            let r = self.ucs_record(k)?;
            let folder = self
                .state
                .components
                .get(&r.component)
                .is_some_and(|c| c.folder_bulb(crate::types::ComponentFolder::Construction));
            let path = k.context.is_empty() || self.state.path_visible(&k.context);
            Ok(r.light_bulb && folder && path)
        })
    }

    /// `deleteMe`: removes the coordinate system and its seven entities.
    ///
    /// # Errors
    /// As [`Design::ucs_name`].
    pub fn delete_ucs(&mut self, k: &UcsKey) -> DesignResult<bool> {
        api(|| {
            let parametric = self.ucs_record(k)?.parametric;
            let op = if parametric {
                Op::DeleteEntries(vec![k.index])
            } else {
                Op::Construction(ConstructionOp::DeleteUcs(k.index))
            };
            self.commit(DELETE_LABEL, true, vec![op])?;
            Ok(true)
        })
    }

    /// `isUCSGeometry`: whether a construction entity is one a coordinate system owns.
    ///
    /// # Errors
    /// Code 3 for a handle of another design; code 2 when it no longer exists.
    pub fn construction_is_ucs_geometry(&self, k: &ConstructionKey) -> DesignResult<bool> {
        Ok(self.construction_parent_ucs(k)?.is_some())
    }

    /// `parentUCS`: the coordinate system that owns a construction entity.
    ///
    /// # Errors
    /// As [`Design::construction_is_ucs_geometry`].
    pub fn construction_parent_ucs(&self, k: &ConstructionKey) -> DesignResult<Option<UcsKey>> {
        api(|| {
            let Some(i) = self.user_index(k)? else {
                return Ok(None);
            };
            Ok(self.record(i)?.ucs.map(|u| UcsKey {
                design: self.state.uid,
                index: u,
                context: k.context.clone(),
            }))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construction::geometry::va;

    #[test]
    fn the_angles_turn_x_first_then_the_turned_y_then_the_turned_z() {
        // The reference result of angles 0.2, 0.4 and 0.8 rad, which it kept as 11.5,
        // 22.9 and 45.8 degrees.
        let r = intrinsic_rotation(
            11.5f64.to_radians(),
            22.9f64.to_radians(),
            45.8f64.to_radians(),
        );
        let expected = [
            [0.642_218_318, -0.660_407_589, 0.389_123_950],
            [0.756_603_674, 0.627_552_215, -0.183_654_832],
            [-0.122_908_553, 0.412_359_107, 0.902_692_336],
        ];
        for i in 0..3 {
            for j in 0..3 {
                assert!(
                    (r[i][j] - expected[i][j]).abs() < 1e-8,
                    "{i}{j}: {}",
                    r[i][j]
                );
            }
        }
    }

    #[test]
    fn the_x_reference_falls_back_when_it_runs_along_z() {
        let z = v3([1.0, 0.0, 0.0]);
        assert!(geometry::parallel(
            x_reference(z, v3(WORLD_X)),
            v3(WORLD_Z),
            1e-12
        ));
        let z = v3([0.0, 1.0, 0.0]);
        assert!(geometry::parallel(
            x_reference(z, v3([0.0, 2.0, 0.0])),
            v3(WORLD_X),
            1e-12
        ));
        let [x, y, z] = frame_from(v3(WORLD_Z), v3([1.0, 1.0, 1.0])).unwrap();
        assert!(x.dot(z).abs() < 1e-12 && y.dot(z).abs() < 1e-12);
        assert!((va(x)[0] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-12);
    }

    #[test]
    fn the_owned_planes_have_normals_z_y_and_x() {
        let n = |item| match local_shape(item) {
            Shape::Plane(f) => f.normal(),
            _ => unreachable!(),
        };
        assert_eq!(n(OriginItem::XyPlane), [0.0, 0.0, 1.0]);
        assert_eq!(n(OriginItem::XzPlane), [0.0, 1.0, 0.0]);
        assert_eq!(n(OriginItem::YzPlane), [1.0, 0.0, 0.0]);
    }
}
