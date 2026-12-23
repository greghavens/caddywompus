//! Shared settings objects referenced by several option classes
//! (translators-and-derivatives.md §2.6). An option class holds each by pointer; `None`
//! means "feature off".

use crate::units::AtfUnit;

/// `EditableUnitScaleSettings`: rescale geometry to a target unit on write.
///
/// `unit_scale_type` 1 selects the constant target unit; any other type keeps the file
/// unit (the USD stage rule of §3: the constant target is used only when scaling is on
/// **and** the type is 1). A fresh object has scaling off, type 2 and target 13 (cm).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UnitScaleSettings {
    /// `SetWantUnitScale`.
    pub want_unit_scale: bool,
    /// `SetUnitScaleType`.
    pub unit_scale_type: i32,
    /// `SetConstantTargetUnit` (a `UnitTypeEnum` code).
    pub constant_target_unit: i32,
}

impl Default for UnitScaleSettings {
    fn default() -> Self {
        Self {
            want_unit_scale: false,
            unit_scale_type: 2,
            constant_target_unit: 13,
        }
    }
}

impl UnitScaleSettings {
    /// `SetConstantTargetUnit`: 0 (no unit) is ignored and keeps the current target.
    pub fn set_constant_target_unit(&mut self, code: i32) {
        if code != 0 {
            self.constant_target_unit = code;
        }
    }

    /// The unit the writer uses: the constant target when scaling is on with type 1 and
    /// the target is a known length unit; otherwise the file unit.
    #[must_use]
    pub fn output_unit(&self, file_unit: Option<AtfUnit>) -> Option<AtfUnit> {
        if self.want_unit_scale
            && self.unit_scale_type == 1
            && let Some(u) = AtfUnit::from_code(self.constant_target_unit).filter(|u| u.is_length())
        {
            return Some(u);
        }
        file_unit
    }
}

/// `EditableFlattenSettings`: collapse the assembly tree and/or geometric sets. Everything
/// starts off (type 0).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FlattenSettings {
    /// `SetFlattenAssembly`.
    pub flatten_assembly: bool,
    /// The flatten type that goes with `SetFlattenAssembly`.
    pub flatten_type: i32,
    /// `SetFlattenGeometryContainer`.
    pub flatten_geometry_container: bool,
    /// Attach the occurrence information to each body.
    pub attach_occurrence_info_to_body: bool,
}

/// `EditableASMTessellationSettings`: B-Rep → mesh faceting for the mesh writers.
///
/// A fresh object leaves every value unset (−1) and every flag off. The faceter takes the
/// surface tolerance and the maximum edge length only when they are greater than zero,
/// multiplied by the body's bounding-box diagonal when their relative flag is set; it
/// takes the normal tolerance when it is greater than zero (0 and unset both mean no
/// angle limit here). With no surface tolerance the faceter uses its own default (see
/// [`crate::tess`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TessellationSettings {
    /// `SetSurfaceTolerance`: maximum chord deviation, cm (or a fraction of the diagonal).
    pub surface_tolerance: f64,
    /// The relative flag of the surface tolerance.
    pub surface_tolerance_relative: bool,
    /// `SetNormalTolerance`: maximum normal deviation, degrees.
    pub normal_tolerance: f64,
    /// `SetMaxEdgeLength(double, bool)`: maximum triangle edge length, cm (or a fraction of
    /// the diagonal).
    pub max_edge_length: f64,
    /// The flag of `SetMaxEdgeLength(double, bool)`: the length is relative.
    pub max_edge_length_relative: bool,
    /// `SetGridAspectRatio`.
    pub grid_aspect_ratio: f64,
    /// The curve tolerance, cm.
    pub curve_tolerance: f64,
    /// The relative flag of the curve tolerance.
    pub curve_tolerance_relative: bool,
    /// `SetEdgeSegment`.
    pub edge_segment: bool,
    /// `SetFaceMeshSegment`.
    pub face_mesh_segment: bool,
    /// `SetQuadDominant`.
    pub quad_dominant: bool,
    /// `SetSmoothing`.
    pub smoothing: bool,
    /// `SetTessellateASMCurves`.
    pub tessellate_curves: bool,
    /// `SetUseATFBrep`.
    pub use_atf_brep: bool,
}

impl Default for TessellationSettings {
    fn default() -> Self {
        Self {
            surface_tolerance: -1.0,
            surface_tolerance_relative: false,
            normal_tolerance: -1.0,
            max_edge_length: -1.0,
            max_edge_length_relative: false,
            grid_aspect_ratio: -1.0,
            curve_tolerance: -1.0,
            curve_tolerance_relative: false,
            edge_segment: false,
            face_mesh_segment: false,
            quad_dominant: false,
            smoothing: false,
            tessellate_curves: false,
            use_atf_brep: false,
        }
    }
}

impl TessellationSettings {
    /// The explicit 3MF settings of §2.6 (no save-options object): normal tolerance 15.0,
    /// grid aspect ratio 21.5 and maximum edge length 11.314645767211914 (a float32 value
    /// widened to double).
    #[must_use]
    pub fn mesh_export_defaults() -> Self {
        Self {
            normal_tolerance: 15.0,
            grid_aspect_ratio: 21.5,
            max_edge_length: f64::from(11.314_646_f32),
            ..Self::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constant_target_only_with_type_1() {
        let mut s = UnitScaleSettings {
            want_unit_scale: true,
            unit_scale_type: 1,
            constant_target_unit: 14,
        };
        assert_eq!(
            s.output_unit(Some(AtfUnit::Centimeter)),
            Some(AtfUnit::Millimeter)
        );
        s.unit_scale_type = 2;
        assert_eq!(
            s.output_unit(Some(AtfUnit::Centimeter)),
            Some(AtfUnit::Centimeter)
        );
        s.unit_scale_type = 1;
        s.constant_target_unit = 0;
        assert_eq!(s.output_unit(None), None);
    }

    #[test]
    fn fresh_objects() {
        let mut u = UnitScaleSettings::default();
        assert_eq!(
            (u.want_unit_scale, u.unit_scale_type, u.constant_target_unit),
            (false, 2, 13)
        );
        u.set_constant_target_unit(0);
        assert_eq!(u.constant_target_unit, 13);
        u.set_constant_target_unit(14);
        assert_eq!(u.constant_target_unit, 14);
        let t = TessellationSettings::default();
        assert_eq!(t.surface_tolerance, -1.0);
        assert_eq!(t.max_edge_length, -1.0);
        assert!(!t.max_edge_length_relative && !t.edge_segment);
        assert_eq!(FlattenSettings::default().flatten_type, 0);
    }

    #[test]
    fn mesh_export_edge_length_is_the_widened_float() {
        let t = TessellationSettings::mesh_export_defaults();
        assert_eq!(t.max_edge_length.to_bits(), 0x4026_a119_4000_0000);
        assert_eq!(t.max_edge_length, 11.314645767211914);
    }
}
