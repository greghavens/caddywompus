//! §21: the Box, Cylinder and Coil primitives.
//!
//! - [`BoxFeature`], [`CylinderFeature`] and [`CoilFeature`] have **no members** beyond
//!   [`Feature`](crate::feature::Feature) (§21.1/§21.2); the marker views carry only the
//!   identity accessors.
//! - [`BoxFeatures`], [`CylinderFeatures`] and [`CoilFeatures`] are **read-only**
//!   collections (`item`, `itemByName`, `count`; §1.2): no `createInput`, no `add`.
//! - [`CoilFeatureInput`] is registered as the class shape only (21.2/U-CO1): no API
//!   factory creates it — the constructor is crate-internal and `CoilFeatures` has no
//!   add path — matching the reference, which registers the interface for the
//!   input but exposes no implementation methods.

use crate::component::Component;
use crate::error::FeatureError;
use crate::extent::{PlaneId, ValueInput};
use crate::extrude::FeatureOperations;
use crate::feature::{Feature, FeatureClass, FeatureId};

// ---------------------------------------------------------------------------
// The marker feature views (§21.1/§21.2: no members beyond Feature)
// ---------------------------------------------------------------------------

/// `BoxFeature` (§21.1): no members beyond [`Feature`].
#[derive(Clone, Copy, Debug)]
pub struct BoxFeature<'a> {
    comp: &'a Component,
    id: FeatureId,
}

impl<'a> BoxFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, id: FeatureId) -> Self {
        Self { comp, id }
    }

    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.id
    }

    /// The `classType` string (§1.10).
    #[must_use]
    pub const fn class_type(&self) -> &'static str {
        FeatureClass::Box.class_type()
    }

    /// The base [`Feature`] record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.id)
    }
}

/// `CylinderFeature` (§21.1): no members beyond [`Feature`].
#[derive(Clone, Copy, Debug)]
pub struct CylinderFeature<'a> {
    comp: &'a Component,
    id: FeatureId,
}

impl<'a> CylinderFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, id: FeatureId) -> Self {
        Self { comp, id }
    }

    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.id
    }

    /// The `classType` string (§1.10).
    #[must_use]
    pub const fn class_type(&self) -> &'static str {
        FeatureClass::Cylinder.class_type()
    }

    /// The base [`Feature`] record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.id)
    }
}

/// `CoilFeature` (§21.2): no members beyond [`Feature`].
#[derive(Clone, Copy, Debug)]
pub struct CoilFeature<'a> {
    comp: &'a Component,
    id: FeatureId,
}

impl<'a> CoilFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, id: FeatureId) -> Self {
        Self { comp, id }
    }

    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.id
    }

    /// The `classType` string (§1.10).
    #[must_use]
    pub const fn class_type(&self) -> &'static str {
        FeatureClass::Coil.class_type()
    }

    /// The base [`Feature`] record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.id)
    }
}

// ---------------------------------------------------------------------------
// The read-only collections (§1.2 shared pattern)
// ---------------------------------------------------------------------------

/// The live features of one class, in creation order (U-GEN1).
fn live_ids_of(comp: &Component, class: FeatureClass) -> Vec<FeatureId> {
    comp.iter_creation_order()
        .filter(|f| f.class() == class)
        .map(Feature::id)
        .collect()
}

/// `BoxFeatures` (§21.1): read-only (`item`, `itemByName`, `count`).
#[derive(Clone, Copy, Debug)]
pub struct BoxFeatures<'a> {
    comp: &'a Component,
}

impl<'a> BoxFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// `item(index)`: the box feature at `index` in creation order.
    pub fn item(&self, index: usize) -> Result<BoxFeature<'a>, FeatureError> {
        let id = live_ids_of(self.comp, FeatureClass::Box)
            .get(index)
            .copied()
            .ok_or(FeatureError::BadIndex)?;
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(BoxFeature::new(self.comp, id))
    }

    /// `count`: the live box feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        live_ids_of(self.comp, FeatureClass::Box).len()
    }

    /// `itemByName(name)`.
    pub fn item_by_name(&self, name: Option<&str>) -> Result<Option<BoxFeature<'a>>, FeatureError> {
        let Some(name) = name else {
            return Err(FeatureError::NullName);
        };
        if name.is_empty() {
            return Ok(None);
        }
        for id in live_ids_of(self.comp, FeatureClass::Box) {
            if self.comp.feature(id).is_some_and(|f| f.name() == name) {
                return Ok(Some(BoxFeature::new(self.comp, id)));
            }
        }
        Ok(None)
    }
}

/// `CylinderFeatures` (§21.1): read-only (`item`, `itemByName`, `count`).
#[derive(Clone, Copy, Debug)]
pub struct CylinderFeatures<'a> {
    comp: &'a Component,
}

impl<'a> CylinderFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// `item(index)`: the cylinder feature at `index` in creation order.
    pub fn item(&self, index: usize) -> Result<CylinderFeature<'a>, FeatureError> {
        let id = live_ids_of(self.comp, FeatureClass::Cylinder)
            .get(index)
            .copied()
            .ok_or(FeatureError::BadIndex)?;
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(CylinderFeature::new(self.comp, id))
    }

    /// `count`: the live cylinder feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        live_ids_of(self.comp, FeatureClass::Cylinder).len()
    }

    /// `itemByName(name)`.
    pub fn item_by_name(
        &self,
        name: Option<&str>,
    ) -> Result<Option<CylinderFeature<'a>>, FeatureError> {
        let Some(name) = name else {
            return Err(FeatureError::NullName);
        };
        if name.is_empty() {
            return Ok(None);
        }
        for id in live_ids_of(self.comp, FeatureClass::Cylinder) {
            if self.comp.feature(id).is_some_and(|f| f.name() == name) {
                return Ok(Some(CylinderFeature::new(self.comp, id)));
            }
        }
        Ok(None)
    }
}

/// `CoilFeatures` (§21.2): read-only (`item`, `itemByName`, `count` only — the reference
/// implements exactly these three).
#[derive(Clone, Copy, Debug)]
pub struct CoilFeatures<'a> {
    comp: &'a Component,
}

impl<'a> CoilFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// `item(index)`: the coil feature at `index` in creation order.
    pub fn item(&self, index: usize) -> Result<CoilFeature<'a>, FeatureError> {
        let id = live_ids_of(self.comp, FeatureClass::Coil)
            .get(index)
            .copied()
            .ok_or(FeatureError::BadIndex)?;
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(CoilFeature::new(self.comp, id))
    }

    /// `count`: the live coil feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        live_ids_of(self.comp, FeatureClass::Coil).len()
    }

    /// `itemByName(name)`.
    pub fn item_by_name(
        &self,
        name: Option<&str>,
    ) -> Result<Option<CoilFeature<'a>>, FeatureError> {
        let Some(name) = name else {
            return Err(FeatureError::NullName);
        };
        if name.is_empty() {
            return Ok(None);
        }
        for id in live_ids_of(self.comp, FeatureClass::Coil) {
            if self.comp.feature(id).is_some_and(|f| f.name() == name) {
                return Ok(Some(CoilFeature::new(self.comp, id)));
            }
        }
        Ok(None)
    }
}

// ---------------------------------------------------------------------------
// §2 enums: the coil enums
// ---------------------------------------------------------------------------

/// `CoilFeatureTypes` (§2): values count up from 0.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum CoilFeatureTypes {
    #[default]
    RevolutionsAndHeightCoilFeatureType = 0,
    RevolutionsAndPitchCoilFeatureType = 1,
    HeightAndPitchCoilFeatureType = 2,
    SpiralCoilFeatureType = 3,
}

impl CoilFeatureTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::RevolutionsAndHeightCoilFeatureType),
            1 => Some(Self::RevolutionsAndPitchCoilFeatureType),
            2 => Some(Self::HeightAndPitchCoilFeatureType),
            3 => Some(Self::SpiralCoilFeatureType),
            _ => None,
        }
    }
}

impl CoilFeatureTypes {
    /// The parameter roles a coil of this type creates, in creation order: `Diameter`,
    /// `SectionSize`, `TaperAngle` (every type but Spiral), then the two type-specific
    /// roles.
    #[must_use]
    pub const fn parameter_roles(self) -> &'static [&'static str] {
        match self {
            Self::RevolutionsAndHeightCoilFeatureType => &[
                "Diameter",
                "SectionSize",
                "TaperAngle",
                "Revolutions",
                "Height",
            ],
            Self::RevolutionsAndPitchCoilFeatureType => &[
                "Diameter",
                "SectionSize",
                "TaperAngle",
                "Revolutions",
                "Pitch",
            ],
            Self::HeightAndPitchCoilFeatureType => {
                &["Diameter", "SectionSize", "TaperAngle", "Height", "Pitch"]
            }
            Self::SpiralCoilFeatureType => &["Diameter", "SectionSize", "Revolutions", "Pitch"],
        }
    }
}

/// Creates a coil feature of `coil_type` (the interactive creation path; the API itself
/// has no coil factory). Its parameters are allocated in the type's role order
/// ([`CoilFeatureTypes::parameter_roles`]), each taking the next `d<n>` number.
pub fn add_coil(comp: &mut Component, coil_type: CoilFeatureTypes) -> FeatureId {
    comp.add_feature_with_roles(FeatureClass::Coil, coil_type.parameter_roles())
}

/// `CoilFeatureSectionTypes` (§2): values count up from 0.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum CoilFeatureSectionTypes {
    #[default]
    CircularCoilFeatureSectionType = 0,
    SquareCoilFeatureSectionType = 1,
    TriangularExternalCoilFeatureSectionType = 2,
    TriangularInternalCoilFeatureSectionType = 3,
}

impl CoilFeatureSectionTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::CircularCoilFeatureSectionType),
            1 => Some(Self::SquareCoilFeatureSectionType),
            2 => Some(Self::TriangularExternalCoilFeatureSectionType),
            3 => Some(Self::TriangularInternalCoilFeatureSectionType),
            _ => None,
        }
    }
}

/// `CoilFeatureSectionPositions` (§2): values count up from 0.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum CoilFeatureSectionPositions {
    #[default]
    InsideCoilFeatureSectionPosition = 0,
    OnCenterCoilFeatureSectionPosition = 1,
    OutsideCoilFeatureSectionPosition = 2,
}

impl CoilFeatureSectionPositions {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::InsideCoilFeatureSectionPosition),
            1 => Some(Self::OnCenterCoilFeatureSectionPosition),
            2 => Some(Self::OutsideCoilFeatureSectionPosition),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// CoilFeatureInput (21.2: class shape only, no public factory)
// ---------------------------------------------------------------------------

/// `CoilFeatureInput` (§21.2): the class shape only. **No API factory creates it** (U-CO1:
/// the reference registers the interface but exposes no implementation methods,
/// constructors or creators); the constructor below is crate-internal so the shape exists
/// without an API creation path.
///
/// Initial state: `isSolid = true`; `isClockwiseRotation = true`;
/// `coilSectionType = Circular`; `coilSectionPosition = Inside`; the type is
/// `RevolutionsAndHeight` until one of the four `setTo*` methods runs. The four member
/// groups (`revolutions`, `height`, `pitch`, `angle`) are null per the settled type table:
/// `height` is null for RevolutionsAndPitch, `pitch` for RevolutionsAndHeight and Spiral,
/// `angle` for Spiral (U-CO2: `setToSpiral` takes a pitch, unreachable through this API).
#[derive(Clone, Debug)]
pub struct CoilFeatureInput {
    /// `operation` (get/set).
    pub operation: FeatureOperations,
    /// `basePlane` (Base, get/set): the plane reference; null is the default state. The
    /// `core::Base` type itself is not modelled in this layer.
    pub base_plane: Option<PlaneId>,
    /// `isSolid` (get/set): default true; false only in non-parametric designs.
    pub is_solid: bool,
    /// `isClockwiseRotation` (get/set): default true.
    pub is_clockwise_rotation: bool,
    /// `coilType` (get).
    pub coil_type: CoilFeatureTypes,
    /// `coilSectionType` (get/set): default Circular.
    pub coil_section_type: CoilFeatureSectionTypes,
    /// `coilSectionPosition` (get/set): default Inside.
    pub coil_section_position: CoilFeatureSectionPositions,
    /// `diameter` (ValueInput, get/set).
    pub diameter: Option<ValueInput>,
    /// `sectionSize` (ValueInput, get/set).
    pub section_size: Option<ValueInput>,
    /// `revolutions` (get): null for HeightAndPitch.
    pub revolutions: Option<ValueInput>,
    /// `height` (get): null for RevolutionsAndPitch.
    pub height: Option<ValueInput>,
    /// `pitch` (get): null for RevolutionsAndHeight and Spiral.
    pub pitch: Option<ValueInput>,
    /// `angle` (get): null for Spiral.
    pub angle: Option<ValueInput>,
    /// `targetBaseFeature` (§1.4).
    pub target_base_feature: Option<FeatureId>,
    /// Whether the design the input was created in is parametric (`isSolid = false` is
    /// valid only in a non-parametric design).
    pub design_parametric: bool,
}

impl CoilFeatureInput {
    /// The class-shape constructor (crate-internal: no API factory creates the input,
    /// 21.2/U-CO1). Nothing in the lib build calls it — the reference registers the
    /// interface without exposing implementation methods — so it carries the
    /// dead-code allowance rather than being deleted (the tests pin the shape).
    #[allow(dead_code)]
    pub(crate) fn new(design_parametric: bool) -> Self {
        Self {
            operation: FeatureOperations::default(),
            base_plane: None,
            is_solid: true,
            is_clockwise_rotation: true,
            coil_type: CoilFeatureTypes::default(),
            coil_section_type: CoilFeatureSectionTypes::default(),
            coil_section_position: CoilFeatureSectionPositions::default(),
            diameter: None,
            section_size: None,
            revolutions: None,
            height: None,
            pitch: None,
            angle: None,
            target_base_feature: None,
            design_parametric,
        }
    }

    /// `setToRevolutionAndHeight(revolutions, height, angle) -> bool` (§21.2). A null
    /// argument fails with code 3 (§24.7).
    pub fn set_to_revolution_and_height(
        &mut self,
        revolutions: Option<ValueInput>,
        height: Option<ValueInput>,
        angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let revolutions = require_value(revolutions, "revolutions")?;
        let height = require_value(height, "height")?;
        let angle = require_value(angle, "angle")?;
        self.coil_type = CoilFeatureTypes::RevolutionsAndHeightCoilFeatureType;
        self.revolutions = Some(revolutions);
        self.height = Some(height);
        self.pitch = None;
        self.angle = Some(angle);
        Ok(true)
    }

    /// `setToRevolutionsAndPitch(revolutions, pitch, angle) -> bool` (§21.2). A null
    /// argument fails with code 3 (§24.7).
    pub fn set_to_revolutions_and_pitch(
        &mut self,
        revolutions: Option<ValueInput>,
        pitch: Option<ValueInput>,
        angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let revolutions = require_value(revolutions, "revolutions")?;
        let pitch = require_value(pitch, "pitch")?;
        let angle = require_value(angle, "angle")?;
        self.coil_type = CoilFeatureTypes::RevolutionsAndPitchCoilFeatureType;
        self.revolutions = Some(revolutions);
        self.height = None;
        self.pitch = Some(pitch);
        self.angle = Some(angle);
        Ok(true)
    }

    /// `setToHeightAndPitchCoil(height, pitch, angle) -> bool` (§21.2). A null argument
    /// fails with code 3 (§24.7).
    pub fn set_to_height_and_pitch_coil(
        &mut self,
        height: Option<ValueInput>,
        pitch: Option<ValueInput>,
        angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let height = require_value(height, "height")?;
        let pitch = require_value(pitch, "pitch")?;
        let angle = require_value(angle, "angle")?;
        self.coil_type = CoilFeatureTypes::HeightAndPitchCoilFeatureType;
        self.revolutions = None;
        self.height = Some(height);
        self.pitch = Some(pitch);
        self.angle = Some(angle);
        Ok(true)
    }

    /// `setToSpiral(revolutions, pitch) -> bool` (§21.2): type → Spiral. The header says
    /// `pitch` is null for Spiral, but the setter takes one (U-CO2: unreachable through
    /// this API). A null argument fails with code 3 (§24.7).
    pub fn set_to_spiral(
        &mut self,
        revolutions: Option<ValueInput>,
        pitch: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let revolutions = require_value(revolutions, "revolutions")?;
        let pitch = require_value(pitch, "pitch")?;
        self.coil_type = CoilFeatureTypes::SpiralCoilFeatureType;
        self.revolutions = Some(revolutions);
        self.height = None;
        self.pitch = Some(pitch);
        self.angle = None;
        Ok(true)
    }

    /// `coilType` (get).
    #[must_use]
    pub const fn coil_type(&self) -> CoilFeatureTypes {
        self.coil_type
    }

    /// `isSolid` (get).
    #[must_use]
    pub const fn is_solid(&self) -> bool {
        self.is_solid
    }

    /// `isSolid` (set): false is valid only in a non-parametric design (§21.2); in a
    /// parametric design it fails with code 3.
    pub fn set_is_solid(&mut self, is_solid: bool) -> Result<bool, FeatureError> {
        if !is_solid && self.design_parametric {
            return Err(FeatureError::InvalidArgument(
                "isSolid is false only in a non-parametric design",
            ));
        }
        self.is_solid = is_solid;
        Ok(true)
    }

    /// `isClockwiseRotation` (get).
    #[must_use]
    pub const fn is_clockwise_rotation(&self) -> bool {
        self.is_clockwise_rotation
    }

    /// `isClockwiseRotation` (set).
    pub const fn set_is_clockwise_rotation(&mut self, is_clockwise: bool) {
        self.is_clockwise_rotation = is_clockwise;
    }

    /// `coilSectionType` (get).
    #[must_use]
    pub const fn coil_section_type(&self) -> CoilFeatureSectionTypes {
        self.coil_section_type
    }

    /// `coilSectionType` (set).
    pub const fn set_coil_section_type(&mut self, section_type: CoilFeatureSectionTypes) {
        self.coil_section_type = section_type;
    }

    /// `coilSectionPosition` (get).
    #[must_use]
    pub const fn coil_section_position(&self) -> CoilFeatureSectionPositions {
        self.coil_section_position
    }

    /// `coilSectionPosition` (set).
    pub const fn set_coil_section_position(&mut self, position: CoilFeatureSectionPositions) {
        self.coil_section_position = position;
    }

    /// `diameter` (get).
    #[must_use]
    pub const fn diameter(&self) -> Option<&ValueInput> {
        self.diameter.as_ref()
    }

    /// `diameter` (set).
    pub fn set_diameter(&mut self, diameter: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(diameter) = diameter else {
            return Err(FeatureError::NullArgument("diameter"));
        };
        self.diameter = Some(diameter);
        Ok(())
    }

    /// `sectionSize` (get).
    #[must_use]
    pub const fn section_size(&self) -> Option<&ValueInput> {
        self.section_size.as_ref()
    }

    /// `sectionSize` (set).
    pub fn set_section_size(&mut self, size: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(size) = size else {
            return Err(FeatureError::NullArgument("sectionSize"));
        };
        self.section_size = Some(size);
        Ok(())
    }

    /// `revolutions` (get): null for HeightAndPitch.
    #[must_use]
    pub const fn revolutions(&self) -> Option<&ValueInput> {
        self.revolutions.as_ref()
    }

    /// `height` (get): null for RevolutionsAndPitch.
    #[must_use]
    pub const fn height(&self) -> Option<&ValueInput> {
        self.height.as_ref()
    }

    /// `pitch` (get): null for RevolutionsAndHeight and Spiral.
    #[must_use]
    pub const fn pitch(&self) -> Option<&ValueInput> {
        self.pitch.as_ref()
    }

    /// `angle` (get): null for Spiral.
    #[must_use]
    pub const fn angle(&self) -> Option<&ValueInput> {
        self.angle.as_ref()
    }

    /// `basePlane` (get): the plane reference, null by default.
    #[must_use]
    pub const fn base_plane(&self) -> Option<PlaneId> {
        self.base_plane
    }

    /// `basePlane` (set): stores the plane reference (null clears it — the default state).
    pub const fn set_base_plane(&mut self, plane: Option<PlaneId>) {
        self.base_plane = plane;
    }

    /// `operation` (get).
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// `operation` (set).
    pub const fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation;
    }

    /// `targetBaseFeature` (get).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set).
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) {
        self.target_base_feature = feature;
    }
}

/// A required ValueInput argument: null fails with code 3 (§24.7).
fn require_value(
    value: Option<ValueInput>,
    name: &'static str,
) -> Result<ValueInput, FeatureError> {
    value.ok_or(FeatureError::NullArgument(name))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::Component;
    use crate::error::FeatureErrorCode;

    fn real(v: f64) -> ValueInput {
        ValueInput::Real(v)
    }

    /// §21.2/U-CO1: the class shape — the defaults, the four `setTo*` transitions and the
    /// per-type member nulls.
    #[test]
    fn coil_input_class_shape() {
        let mut input = CoilFeatureInput::new(true);
        assert!(input.is_solid());
        assert!(input.is_clockwise_rotation());
        assert_eq!(
            input.coil_type(),
            CoilFeatureTypes::RevolutionsAndHeightCoilFeatureType
        );
        assert_eq!(
            input.coil_section_type(),
            CoilFeatureSectionTypes::CircularCoilFeatureSectionType
        );
        assert_eq!(
            input.coil_section_position(),
            CoilFeatureSectionPositions::InsideCoilFeatureSectionPosition
        );

        // A null argument fails with code 3 (§24.7).
        assert_eq!(
            input
                .set_to_revolution_and_height(None, Some(real(1.0)), None)
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );

        // RevolutionsAndHeight: revolutions + height stored, pitch null.
        assert!(
            input
                .set_to_revolution_and_height(Some(real(2.0)), Some(real(10.0)), Some(real(0.0)))
                .unwrap()
        );
        assert_eq!(
            input.coil_type(),
            CoilFeatureTypes::RevolutionsAndHeightCoilFeatureType
        );
        assert_eq!(input.revolutions(), Some(&real(2.0)));
        assert_eq!(input.height(), Some(&real(10.0)));
        assert_eq!(input.pitch(), None);

        // RevolutionsAndPitch: height becomes null.
        assert!(
            input
                .set_to_revolutions_and_pitch(Some(real(3.0)), Some(real(1.5)), Some(real(0.0)))
                .unwrap()
        );
        assert_eq!(
            input.coil_type(),
            CoilFeatureTypes::RevolutionsAndPitchCoilFeatureType
        );
        assert_eq!(input.revolutions(), Some(&real(3.0)));
        assert_eq!(input.height(), None);
        assert_eq!(input.pitch(), Some(&real(1.5)));

        // HeightAndPitch: revolutions becomes null.
        assert!(
            input
                .set_to_height_and_pitch_coil(Some(real(20.0)), Some(real(2.0)), Some(real(0.0)))
                .unwrap()
        );
        assert_eq!(
            input.coil_type(),
            CoilFeatureTypes::HeightAndPitchCoilFeatureType
        );
        assert_eq!(input.revolutions(), None);
        assert_eq!(input.height(), Some(&real(20.0)));
        assert_eq!(input.pitch(), Some(&real(2.0)));

        // Spiral: the setter takes a pitch even though the header says pitch is null
        // for Spiral (U-CO2).
        assert!(
            input
                .set_to_spiral(Some(real(4.0)), Some(real(1.0)))
                .unwrap()
        );
        assert_eq!(input.coil_type(), CoilFeatureTypes::SpiralCoilFeatureType);
        assert_eq!(input.revolutions(), Some(&real(4.0)));
        assert_eq!(input.pitch(), Some(&real(1.0)));
        assert_eq!(input.height(), None);

        // isSolid = false is valid only in a non-parametric design (§21.2).
        assert_eq!(
            input.set_is_solid(false).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        let mut direct = CoilFeatureInput::new(false);
        assert!(direct.set_is_solid(false).unwrap());
        assert!(!direct.is_solid());
    }

    /// §21.1/§21.2: the three read-only collections enumerate only their own class, in
    /// creation order (U-GEN1); `itemByName` is case-sensitive; a null name fails with
    /// code 3; an unknown name reads null without error.
    #[test]
    fn primitive_collections_enumerate_their_class() {
        let mut comp = Component::new();
        let b1 = comp.add_feature(FeatureClass::Box);
        let c1 = comp.add_feature(FeatureClass::Cylinder);
        let k1 = comp.add_feature(FeatureClass::Coil);
        let b2 = comp.add_feature(FeatureClass::Box);

        let boxes = BoxFeatures::new(&comp);
        assert_eq!(boxes.count(), 2);
        assert_eq!(boxes.item(0).unwrap().id(), b1);
        assert_eq!(boxes.item(1).unwrap().id(), b2);
        assert_eq!(
            boxes.item(2).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );

        let cylinders = CylinderFeatures::new(&comp);
        assert_eq!(cylinders.count(), 1);
        assert_eq!(cylinders.item(0).unwrap().id(), c1);

        let coils = CoilFeatures::new(&comp);
        assert_eq!(coils.count(), 1);
        assert_eq!(coils.item(0).unwrap().id(), k1);

        // A box collection never sees a cylinder or a coil.
        assert_eq!(
            boxes.item(0).unwrap().feature().unwrap().name(),
            "BoxPrimitive1"
        );

        // itemByName: exact case-sensitive match; null → code 3; unknown → null.
        let box_name = comp.feature(b1).unwrap().name().to_owned();
        assert_eq!(
            boxes.item_by_name(Some(&box_name)).unwrap().unwrap().id(),
            b1
        );
        assert!(
            boxes
                .item_by_name(Some(&box_name.to_uppercase()))
                .unwrap()
                .is_none()
        );
        assert_eq!(
            boxes.item_by_name(None).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        assert!(cylinders.item_by_name(Some(&box_name)).unwrap().is_none());
    }
}
