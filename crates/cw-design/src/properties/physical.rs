//! `PhysicalProperties` (design-structure.md §14.1).
//!
//! The accumulation follows the reference's mass-properties utility. Every accumulator
//! starts at zero; the inputs are summed in order. A component contributes each of its
//! bodies, then each occurrence it holds with that occurrence's component under the
//! occurrence's placement; an occurrence contributes its component under the path's
//! placement; a body contributes itself (under its context's placement when it is seen
//! through an occurrence). A body whose solid is unknown is skipped silently.
//!
//! Per body the solid becomes a B-Rep body, and the kernel gives its volume, centroid
//! and volume second moments about the body's origin to the query's accuracy (the area
//! is the sum of its face areas). The tensor is multiplied by the body's density, moved
//! into the assembly context when the placement is not the identity, and added. Volume and area
//! are summed, mass adds density × volume, and the centre of mass is the running
//! mass-weighted mean (dividing by 1 instead of the total mass when the total is not
//! positive).
//!
//! Every getter writes all of its outputs from the stored state and succeeds: an input
//! set without any solid gives zeros, principal moments of zero and NaN radii.

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::matrix;
use crate::properties::inertia::{InertiaTensor, Matrix3, principal_rotations, radii_of_gyration};
use crate::properties::solid::{BodySolid, SolidMoments, add, scale};
use crate::types::{BodyKey, ComponentKey, IDENTITY, OccurrencePath, Transform};

/// The density of the default physical material of a new design (steel), kg/cm³.
pub const DEFAULT_DENSITY: f64 = 0.00785;

/// `CalculationAccuracy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum CalculationAccuracy {
    /// About ±1 %.
    Low = 0,
    /// Medium.
    Medium = 1,
    /// High.
    High = 2,
    /// Very high.
    VeryHigh = 3,
}

impl CalculationAccuracy {
    /// The accuracy of an API value; any value the enum does not name reads as Low.
    #[must_use]
    pub const fn from_api(value: i32) -> Self {
        match value {
            1 => Self::Medium,
            2 => Self::High,
            3 => Self::VeryHigh,
            _ => Self::Low,
        }
    }

    /// The API value.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// The relative tolerance the kernel integrates to: 0.01, 0.005, 0.001 or 0.0001.
    #[must_use]
    pub const fn relative_tolerance(self) -> f64 {
        match self {
            Self::Low => 0.01,
            Self::Medium => 0.005,
            Self::High => 0.001,
            Self::VeryHigh => 0.0001,
        }
    }
}

/// Where the solids and densities of bodies come from (the reference's kernel and
/// physical materials).
pub trait SolidSource {
    /// The solid of a body in its component's space, `None` when unknown.
    fn body_solid(&self, design: &Design, body: BodyKey) -> Option<BodySolid>;

    /// The exact B-Rep body of a body in its component's space, when there is one; mass
    /// properties prefer it to the solid.
    fn body_brep(&self, _design: &Design, _body: BodyKey) -> Option<cw_brep::BRepBody> {
        None
    }

    /// The density of a body's physical material (kg/cm³).
    fn body_density(&self, _design: &Design, _body: BodyKey) -> f64 {
        DEFAULT_DENSITY
    }
}

/// The solids the design's computes reported, at the default material density.
#[derive(Clone, Copy, Debug, Default)]
pub struct ComputedSolids;

impl SolidSource for ComputedSolids {
    fn body_solid(&self, design: &Design, body: BodyKey) -> Option<BodySolid> {
        design.computed_solid(body)
    }

    fn body_brep(&self, design: &Design, body: BodyKey) -> Option<cw_brep::BRepBody> {
        design.computed_brep(body)
    }
}

/// An input of `Design.physicalProperties`.
#[derive(Clone, Debug, PartialEq)]
pub enum MassInput {
    /// A component with everything it holds.
    Component(ComponentKey),
    /// An occurrence: its component under the path's placement.
    Occurrence(OccurrencePath),
    /// A body, natively or seen through an occurrence path.
    Body {
        /// The body.
        body: BodyKey,
        /// The occurrence path it is seen through.
        context: Option<OccurrencePath>,
    },
}

/// The result of a physical-properties query.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhysicalProperties {
    accuracy: CalculationAccuracy,
    tensor: InertiaTensor,
    area: f64,
    volume: f64,
    mass: f64,
    center: [f64; 3],
}

impl PhysicalProperties {
    /// An empty accumulator.
    const fn reset(accuracy: CalculationAccuracy) -> Self {
        Self {
            accuracy,
            tensor: InertiaTensor::ZERO,
            area: 0.0,
            volume: 0.0,
            mass: 0.0,
            center: [0.0; 3],
        }
    }

    /// Adds one body's moments (unit density, in the body's space) under a placement.
    fn accumulate(&mut self, m: &SolidMoments, density: f64, placement: &Transform) {
        let mass = density * m.volume;
        let mut tensor = m.second.scaled(density);
        let mut centroid = m.centroid;
        if *placement != IDENTITY {
            // About the centroid, rotated, then back about the new origin.
            let about_c = tensor.translated_by(centroid, mass);
            let r: Matrix3 = [
                [placement[0], placement[1], placement[2]],
                [placement[4], placement[5], placement[6]],
                [placement[8], placement[9], placement[10]],
            ];
            centroid = matrix::apply_point(placement, centroid);
            tensor = about_c
                .rotated(&r)
                .add(&InertiaTensor::of_point(centroid).scaled(mass));
        }
        self.tensor = self.tensor.add(&tensor);
        self.volume += m.volume;
        self.area += m.area;
        let total = self.mass + mass;
        let divisor = if total > 0.0 { total } else { 1.0 };
        self.center = scale(
            add(scale(self.center, self.mass), scale(centroid, mass)),
            1.0 / divisor,
        );
        self.mass = total;
    }

    /// `accuracy`.
    #[must_use]
    pub const fn accuracy(&self) -> CalculationAccuracy {
        self.accuracy
    }

    /// `area` (cm²).
    #[must_use]
    pub const fn area(&self) -> f64 {
        self.area
    }

    /// `volume` (cm³).
    #[must_use]
    pub const fn volume(&self) -> f64 {
        self.volume
    }

    /// `mass` (kg).
    #[must_use]
    pub const fn mass(&self) -> f64 {
        self.mass
    }

    /// `density` (kg/cm³): total mass over total volume, 0 when the volume is 0.
    #[must_use]
    pub fn density(&self) -> f64 {
        if self.volume == 0.0 {
            0.0
        } else {
            self.mass / self.volume
        }
    }

    /// `centerOfMass` (cm).
    #[must_use]
    pub const fn center_of_mass(&self) -> [f64; 3] {
        self.center
    }

    /// `getXYZMomentsOfInertia`: the tensor about the world origin as `(xx, yy, zz, xy,
    /// yz, xz)` (kg·cm²; the products are the negated product integrals). Always true.
    #[must_use]
    pub const fn xyz_moments_of_inertia(&self) -> (bool, [f64; 6]) {
        let m = &self.tensor.m;
        (true, [m[0][0], m[1][1], m[2][2], m[0][1], m[1][2], m[0][2]])
    }

    /// The tensor about the centre of mass.
    fn central(&self) -> InertiaTensor {
        self.tensor.translated_by(self.center, self.mass)
    }

    /// `getPrincipalMomentsOfInertia` (kg·cm²), in the diagonalisation's natural order.
    /// Always true.
    #[must_use]
    pub fn principal_moments_of_inertia(&self) -> (bool, [f64; 3]) {
        (true, self.central().principals().0)
    }

    /// `getPrincipalAxes`: the axes of the centre-of-mass tensor. Always true.
    #[must_use]
    pub fn principal_axes(&self) -> (bool, [[f64; 3]; 3]) {
        (true, self.central().principals().1)
    }

    /// `getRadiusOfGyration` (cm) of the principal moments about the centre of mass.
    /// Always true.
    #[must_use]
    pub fn radius_of_gyration(&self) -> (bool, [f64; 3]) {
        let (moments, _) = self.central().principals();
        (true, radii_of_gyration(moments, self.mass))
    }

    /// `getRotationToPrincipal` (radians about X, then Y, then Z), from the axes of the
    /// tensor about the **world origin**. Always true.
    #[must_use]
    pub fn rotation_to_principal(&self) -> (bool, [f64; 3]) {
        let (_, v) = self.tensor.diagonalize();
        (true, principal_rotations(&v))
    }

    /// The principal-axes matrix (axes as columns) of the tensor about the world origin.
    #[must_use]
    pub fn origin_axes_matrix(&self) -> Matrix3 {
        self.tensor.diagonalize().1
    }
}

impl Design {
    /// The solid a compute reported for a body, when it reported one.
    pub(crate) fn computed_solid(&self, body: BodyKey) -> Option<BodySolid> {
        if body.design != self.state().uid {
            return None;
        }
        let live = self
            .state()
            .bodies()
            .into_iter()
            .any(|b| b.source == body.source && b.ordinal == body.ordinal);
        if !live {
            return None;
        }
        if let Some(s) = self.state().direct_solids.get(&body.source) {
            return (!s.is_empty()).then(|| s.clone());
        }
        let solid = self
            .state()
            .results
            .get(&body.source)?
            .solids
            .get(body.ordinal as usize)?
            .clone();
        (!solid.is_empty()).then_some(solid)
    }

    /// The exact B-Rep body of a body: the one a compute reported, or the one a body
    /// without history was added with.
    pub(crate) fn computed_brep(&self, body: BodyKey) -> Option<cw_brep::BRepBody> {
        if body.design != self.state().uid || self.state().direct_solids.contains_key(&body.source)
        {
            return None;
        }
        let live = self
            .state()
            .bodies()
            .into_iter()
            .any(|b| b.source == body.source && b.ordinal == body.ordinal);
        if !live {
            return None;
        }
        if let Some(shape) = self.state().frozen.get(&(body.source, body.ordinal)) {
            return Some(shape.clone());
        }
        if let Some(b) = self.state().direct_breps.get(&body.source) {
            return Some(b.0.clone());
        }
        self.state()
            .results
            .get(&body.source)?
            .breps
            .get(body.ordinal as usize)?
            .clone()
    }

    fn mass_component(
        &self,
        component: u64,
        placement: &Transform,
        source: &dyn SolidSource,
        out: &mut PhysicalProperties,
        depth: usize,
    ) {
        if depth > 64 {
            return;
        }
        let state = self.state();
        for b in state
            .bodies()
            .into_iter()
            .filter(|b| b.component == component)
        {
            let key = self.body_key(b.source, b.ordinal);
            self.mass_body(key, placement, source, out);
        }
        for o in state.child_occurrences(component) {
            let Some(local) = state.local_transform(o) else {
                continue;
            };
            let placed = matrix::multiply(placement, &local);
            let child = state.occurrences[&o].component;
            self.mass_component(child, &placed, source, out, depth + 1);
        }
    }

    fn mass_body(
        &self,
        body: BodyKey,
        placement: &Transform,
        source: &dyn SolidSource,
        out: &mut PhysicalProperties,
    ) {
        // The kernel computes the body's moments on its B-Rep, to the query's accuracy:
        // the exact body when there is one, else the body built from its solid.
        let accuracy = out.accuracy.relative_tolerance();
        let moments = match source.body_brep(self, body) {
            Some(b) => crate::properties::brep::body_moments(&b, accuracy),
            None => source
                .body_solid(self, body)
                .and_then(|s| crate::properties::brep::solid_moments(&s, accuracy)),
        };
        let Some(moments) = moments else {
            return;
        };
        let density = source.body_density(self, body);
        out.accumulate(&moments, density, placement);
    }

    /// `Design.physicalProperties(inputs, accuracy)` with the design's computed solids.
    ///
    /// # Errors
    /// Code 3 for an input of another design or one that no longer exists.
    pub fn physical_properties(
        &self,
        inputs: &[MassInput],
        accuracy: CalculationAccuracy,
    ) -> DesignResult<PhysicalProperties> {
        self.physical_properties_with(inputs, accuracy, &ComputedSolids)
    }

    /// `Design.physicalProperties` with the solids and densities of `source`.
    ///
    /// # Errors
    /// Code 3 for an input of another design or one that no longer exists.
    pub fn physical_properties_with(
        &self,
        inputs: &[MassInput],
        accuracy: CalculationAccuracy,
        source: &dyn SolidSource,
    ) -> DesignResult<PhysicalProperties> {
        api(|| {
            let mut out = PhysicalProperties::reset(accuracy);
            for input in inputs {
                match input {
                    MassInput::Component(c) => {
                        let index = self.component_index(*c)?;
                        self.mass_component(index, &IDENTITY, source, &mut out, 0);
                    }
                    MassInput::Occurrence(p) => {
                        let path = self.path_indices(p)?;
                        let placement = self.state().path_transform(&path).ok_or_else(|| {
                            DesignError::internal("the occurrence path is not valid")
                        })?;
                        let component = self.state().occurrences[&path[path.len() - 1]].component;
                        self.mass_component(component, &placement, source, &mut out, 0);
                    }
                    MassInput::Body { body, context } => {
                        self.body_check(*body)?;
                        let placement = match context {
                            Some(p) => {
                                let path = self.path_indices(p)?;
                                self.state().path_transform(&path).ok_or_else(|| {
                                    DesignError::internal("the occurrence path is not valid")
                                })?
                            }
                            None => IDENTITY,
                        };
                        self.mass_body(*body, &placement, source, &mut out);
                    }
                }
            }
            Ok(out)
        })
    }

    /// `Component.physicalProperties` (always Low accuracy).
    ///
    /// # Errors
    /// As [`Design::physical_properties`].
    pub fn component_physical_properties(
        &self,
        component: ComponentKey,
    ) -> DesignResult<PhysicalProperties> {
        self.physical_properties(&[MassInput::Component(component)], CalculationAccuracy::Low)
    }

    /// `Component.getPhysicalProperties(accuracy)`.
    ///
    /// # Errors
    /// As [`Design::physical_properties`].
    pub fn component_get_physical_properties(
        &self,
        component: ComponentKey,
        accuracy: CalculationAccuracy,
    ) -> DesignResult<PhysicalProperties> {
        self.physical_properties(&[MassInput::Component(component)], accuracy)
    }

    /// `Occurrence.physicalProperties` (always Low accuracy).
    ///
    /// # Errors
    /// As [`Design::physical_properties`].
    pub fn occurrence_physical_properties(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<PhysicalProperties> {
        self.physical_properties(
            &[MassInput::Occurrence(occurrence.into())],
            CalculationAccuracy::Low,
        )
    }

    /// `Occurrence.getPhysicalProperties(accuracy)`.
    ///
    /// # Errors
    /// As [`Design::physical_properties`].
    pub fn occurrence_get_physical_properties(
        &self,
        occurrence: impl Into<OccurrencePath>,
        accuracy: CalculationAccuracy,
    ) -> DesignResult<PhysicalProperties> {
        self.physical_properties(&[MassInput::Occurrence(occurrence.into())], accuracy)
    }

    /// Checks that a body handle names a body of this design that exists at the marker
    /// (code 3 otherwise).
    pub(crate) fn body_check(&self, body: BodyKey) -> DesignResult<()> {
        if body.design != self.state().uid {
            return Err(DesignError::bad_call("the body belongs to another design"));
        }
        let live = self
            .state()
            .bodies()
            .into_iter()
            .any(|b| b.source == body.source && b.ordinal == body.ordinal);
        if live {
            Ok(())
        } else {
            Err(DesignError::bad_call("the body no longer exists"))
        }
    }

    /// The component that owns a body (code 3 when it does not exist).
    pub(crate) fn body_component(&self, body: BodyKey) -> DesignResult<u64> {
        self.body_check(body)?;
        self.state()
            .bodies()
            .into_iter()
            .find(|b| b.source == body.source && b.ordinal == body.ordinal)
            .map(|b| b.component)
            .ok_or_else(|| DesignError::bad_call("the body no longer exists"))
    }
}
