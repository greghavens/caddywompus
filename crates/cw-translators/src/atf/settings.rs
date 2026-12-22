//! Shared settings objects referenced by several option classes
//! (translators-and-derivatives.md §2.6). An option class holds each by pointer; `None`
//! means "feature off".

use crate::units::AtfUnit;

/// `EditableUnitScaleSettings`: rescale geometry to a target unit on write.
///
/// `unit_scale_type` 1 selects the constant target unit; any other type keeps the file
/// unit (the USD stage rule of §3: the constant target is used only when scaling is on
/// **and** the type is 1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UnitScaleSettings {
    /// `SetWantUnitScale`.
    pub want_unit_scale: bool,
    /// `SetUnitScaleType`.
    pub unit_scale_type: i32,
    /// `SetConstantTargetUnit` (a `UnitTypeEnum` code; 0 has no table entry, U-TD-5).
    pub constant_target_unit: i32,
}

impl UnitScaleSettings {
    /// The unit the writer uses: the constant target when scaling is on with type 1 and
    /// the target is a known length unit; otherwise the file unit.
    #[must_use]
    pub fn output_unit(&self, file_unit: Option<AtfUnit>) -> Option<AtfUnit> {
        if self.want_unit_scale && self.unit_scale_type == 1 {
            if let Some(u) = AtfUnit::from_code(self.constant_target_unit).filter(|u| u.is_length())
            {
                return Some(u);
            }
        }
        file_unit
    }
}

/// `EditableFlattenSettings`: collapse the assembly tree and/or geometric sets.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FlattenSettings {
    /// `SetFlattenAssembly`.
    pub flatten_assembly: bool,
    /// `SetFlattenGeometryContainer`.
    pub flatten_geometry_container: bool,
}

/// `EditableASMTessellationSettings`: B-Rep → mesh faceting for the mesh writers.
///
/// A zero tolerance means "not set": the faceter then derives its tolerance from the body
/// size (see [`crate::tess`]). The defaults of a fresh settings object are not tabulated by
/// the specification; this crate starts every value at zero/false (`UNCERTAIN.md`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TessellationSettings {
    /// `SetSurfaceTolerance`: maximum chord deviation, cm.
    pub surface_tolerance: f64,
    /// `SetNormalTolerance`: maximum normal deviation, degrees.
    pub normal_tolerance: f64,
    /// `SetMaxEdgeLength`: maximum triangle edge length, cm.
    pub max_edge_length: f64,
    /// The flag of `SetMaxEdgeLength(double, bool)`: whether the length applies.
    pub use_max_edge_length: bool,
    /// `SetGridAspectRatio`.
    pub grid_aspect_ratio: f64,
    /// `SetEdgeSegment`.
    pub edge_segment: i32,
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
            use_max_edge_length: true,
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
    fn mesh_export_edge_length_is_the_widened_float() {
        let t = TessellationSettings::mesh_export_defaults();
        assert_eq!(t.max_edge_length.to_bits(), 0x4026_a119_4000_0000);
        assert_eq!(t.max_edge_length, 11.314645767211914);
    }
}
