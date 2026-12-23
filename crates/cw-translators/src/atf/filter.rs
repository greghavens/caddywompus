//! `ATF::FilterOptions`, `ATF::EditableFilterOptions` and `ATF::ProcessorOptions`
//! (translators-and-derivatives.md §2.3).
//!
//! The filter is 31 flag bytes plus a hierarchy integer. Before any translator override:
//!
//! - bytes 0–11 (solid, surface, curve, config, material, point, sketch curve, sketch
//!   point, polygon mesh, work plane, work axis, work point) are on;
//! - 12 (coordinate systems) and 16 (animation) are off; 13–15 (view, camera, light) on;
//! - the invisible-object bytes 17–27 are on except 24 (invisible PMI); 28 (PMI) is off;
//!   29–30 (subdivision mesh and invisible subdivision mesh) are on;
//! - `WantInvisible` needs all of 17–27, so it starts false; `WantAnyInvisible` is true;
//! - the hierarchy integer starts at zero (hierarchy-only off).
//!
//! The specification names the byte of each flag in 0–16 and 24 and 28–30; the order of
//! the other invisible flags inside 17–27 is this crate's own and is only observable
//! through the named getters.

use super::model::ObjectKind;

/// Byte 0: solids.
pub const SOLID: usize = 0;
/// Byte 1: surfaces.
pub const SURFACE: usize = 1;
/// Byte 2: curves.
pub const CURVE: usize = 2;
/// Byte 3: configurations.
pub const CONFIG: usize = 3;
/// Byte 4: materials.
pub const MATERIAL: usize = 4;
/// Byte 5: points.
pub const POINT: usize = 5;
/// Byte 6: sketch curves.
pub const SKETCH_CURVE: usize = 6;
/// Byte 7: sketch points.
pub const SKETCH_POINT: usize = 7;
/// Byte 8: polygon meshes.
pub const POLYGON_MESH: usize = 8;
/// Byte 9: work planes.
pub const WORK_PLANE: usize = 9;
/// Byte 10: work axes.
pub const WORK_AXIS: usize = 10;
/// Byte 11: work points.
pub const WORK_POINT: usize = 11;
/// Byte 12: coordinate systems.
pub const COORD_SYS: usize = 12;
/// Byte 13: views.
pub const VIEW: usize = 13;
/// Byte 14: cameras.
pub const CAMERA: usize = 14;
/// Byte 15: lights.
pub const LIGHT: usize = 15;
/// Byte 16: animation.
pub const ANIMATION: usize = 16;
/// Byte 17: invisible solids.
pub const INVISIBLE_SOLID: usize = 17;
/// Byte 18: invisible surfaces.
pub const INVISIBLE_SURFACE: usize = 18;
/// Byte 19: invisible curves.
pub const INVISIBLE_CURVE: usize = 19;
/// Byte 20: invisible points.
pub const INVISIBLE_POINT: usize = 20;
/// Byte 21: invisible polygon meshes.
pub const INVISIBLE_POLYGON_MESH: usize = 21;
/// Byte 22: invisible work features.
pub const INVISIBLE_WORK_FEATURE: usize = 22;
/// Byte 23: invisible instances.
pub const INVISIBLE_INSTANCE: usize = 23;
/// Byte 24: invisible PMI.
pub const INVISIBLE_PMI: usize = 24;
/// Byte 25: invisible sketches.
pub const INVISIBLE_SKETCH: usize = 25;
/// Byte 26: invisible cameras.
pub const INVISIBLE_CAMERA: usize = 26;
/// Byte 27: invisible lights.
pub const INVISIBLE_LIGHT: usize = 27;
/// Byte 28: PMI.
pub const PMI: usize = 28;
/// Byte 29: subdivision meshes.
pub const SUBDIV_MESH: usize = 29;
/// Byte 30: invisible subdivision meshes.
pub const INVISIBLE_SUBDIV_MESH: usize = 30;

/// The number of flag bytes.
pub const FLAG_COUNT: usize = 31;

/// `ATF::FilterOptions` with its `EditableFilterOptions` setters.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FilterOptions {
    flags: [bool; FLAG_COUNT],
    hierarchy: i32,
}

impl Default for FilterOptions {
    /// The settled defaults (§2.3, `atf_api` filter constructor).
    fn default() -> Self {
        let mut flags = [true; FLAG_COUNT];
        flags[COORD_SYS] = false;
        flags[ANIMATION] = false;
        flags[INVISIBLE_PMI] = false;
        flags[PMI] = false;
        Self {
            flags,
            hierarchy: 0,
        }
    }
}

impl FilterOptions {
    /// The raw flag byte `index` (0..31).
    #[must_use]
    pub fn flag(&self, index: usize) -> bool {
        self.flags[index]
    }

    /// `HierarchyOption`: the hierarchy integer (non-zero = hierarchy only).
    #[must_use]
    pub const fn hierarchy_option(&self) -> i32 {
        self.hierarchy
    }

    /// Sets the hierarchy integer.
    pub fn set_hierarchy_option(&mut self, value: i32) {
        self.hierarchy = value;
    }

    /// `WantSolid`.
    #[must_use]
    pub fn want_solid(&self) -> bool {
        self.flags[SOLID]
    }
    /// `WantSurface`.
    #[must_use]
    pub fn want_surface(&self) -> bool {
        self.flags[SURFACE]
    }
    /// `WantCurve`.
    #[must_use]
    pub fn want_curve(&self) -> bool {
        self.flags[CURVE]
    }
    /// `WantPoint`.
    #[must_use]
    pub fn want_point(&self) -> bool {
        self.flags[POINT]
    }
    /// `WantPolygonMesh`.
    #[must_use]
    pub fn want_polygon_mesh(&self) -> bool {
        self.flags[POLYGON_MESH]
    }
    /// `WantWorkPlane`.
    #[must_use]
    pub fn want_work_plane(&self) -> bool {
        self.flags[WORK_PLANE]
    }
    /// `WantWorkAxis`.
    #[must_use]
    pub fn want_work_axis(&self) -> bool {
        self.flags[WORK_AXIS]
    }
    /// The work-point flag (no exported getter; byte 11).
    #[must_use]
    pub fn want_work_point(&self) -> bool {
        self.flags[WORK_POINT]
    }
    /// `WantCoordSys`.
    #[must_use]
    pub fn want_coord_sys(&self) -> bool {
        self.flags[COORD_SYS]
    }
    /// `WantView`.
    #[must_use]
    pub fn want_view(&self) -> bool {
        self.flags[VIEW]
    }
    /// `WantPMI`.
    #[must_use]
    pub fn want_pmi(&self) -> bool {
        self.flags[PMI]
    }
    /// `WantSubdivMesh`.
    #[must_use]
    pub fn want_subdiv_mesh(&self) -> bool {
        self.flags[SUBDIV_MESH]
    }
    /// `WantInvisible`: true only when every byte 17–27 is on.
    #[must_use]
    pub fn want_invisible(&self) -> bool {
        self.flags[INVISIBLE_SOLID..=INVISIBLE_LIGHT]
            .iter()
            .all(|&f| f)
    }
    /// `WantAnyInvisible`: true when any invisible byte (17–27 or 30) is on.
    #[must_use]
    pub fn want_any_invisible(&self) -> bool {
        self.flags[INVISIBLE_SOLID..=INVISIBLE_LIGHT]
            .iter()
            .any(|&f| f)
            || self.flags[INVISIBLE_SUBDIV_MESH]
    }

    /// `SetWantCoordSys`.
    pub fn set_want_coord_sys(&mut self, v: bool) {
        self.flags[COORD_SYS] = v;
    }
    /// `SetWantCurve`.
    pub fn set_want_curve(&mut self, v: bool) {
        self.flags[CURVE] = v;
    }
    /// `SetWantInvisible`: sets bytes 17–27 together and leaves the invisible
    /// subdivision byte 30 alone (§7, the Export2D call).
    pub fn set_want_invisible(&mut self, v: bool) {
        self.flags[INVISIBLE_SOLID..=INVISIBLE_LIGHT].fill(v);
    }
    /// `SetWantInvisibleInstance`.
    pub fn set_want_invisible_instance(&mut self, v: bool) {
        self.flags[INVISIBLE_INSTANCE] = v;
    }
    /// `SetWantInvisibleSolid`.
    pub fn set_want_invisible_solid(&mut self, v: bool) {
        self.flags[INVISIBLE_SOLID] = v;
    }
    /// `SetWantInvisibleSurface`.
    pub fn set_want_invisible_surface(&mut self, v: bool) {
        self.flags[INVISIBLE_SURFACE] = v;
    }
    /// `SetWantPMI`.
    pub fn set_want_pmi(&mut self, v: bool) {
        self.flags[PMI] = v;
    }
    /// `SetWantPolygonMesh`.
    pub fn set_want_polygon_mesh(&mut self, v: bool) {
        self.flags[POLYGON_MESH] = v;
    }
    /// `SetWantSolid`.
    pub fn set_want_solid(&mut self, v: bool) {
        self.flags[SOLID] = v;
    }
    /// `SetWantWorkAxis`.
    pub fn set_want_work_axis(&mut self, v: bool) {
        self.flags[WORK_AXIS] = v;
    }
    /// `SetWantWorkPlane`.
    pub fn set_want_work_plane(&mut self, v: bool) {
        self.flags[WORK_PLANE] = v;
    }
    /// `SetWantWorkPoint`.
    pub fn set_want_work_point(&mut self, v: bool) {
        self.flags[WORK_POINT] = v;
    }

    /// Whether the processor forwards an object of `kind` with the given visibility.
    /// `solid` distinguishes solid from surface B-Rep bodies. Containers, the file,
    /// groups and layers always pass; instances are filtered by visibility only.
    #[must_use]
    pub fn admits(&self, kind: ObjectKind, solid: bool, visible: bool) -> bool {
        let (want, invisible) = match kind {
            ObjectKind::Brep if solid => (SOLID, INVISIBLE_SOLID),
            ObjectKind::Brep => (SURFACE, INVISIBLE_SURFACE),
            ObjectKind::Curve => (CURVE, INVISIBLE_CURVE),
            ObjectKind::Point | ObjectKind::PointCloud => (POINT, INVISIBLE_POINT),
            ObjectKind::PolygonMesh => (POLYGON_MESH, INVISIBLE_POLYGON_MESH),
            ObjectKind::WorkPlane => (WORK_PLANE, INVISIBLE_WORK_FEATURE),
            ObjectKind::WorkAxis => (WORK_AXIS, INVISIBLE_WORK_FEATURE),
            ObjectKind::WorkPoint => (WORK_POINT, INVISIBLE_WORK_FEATURE),
            ObjectKind::Camera => (CAMERA, INVISIBLE_CAMERA),
            ObjectKind::Light => (LIGHT, INVISIBLE_LIGHT),
            ObjectKind::Sketch => (SKETCH_CURVE, INVISIBLE_SKETCH),
            ObjectKind::AnnotationCallout | ObjectKind::AnnotationCalloutElement => {
                (PMI, INVISIBLE_PMI)
            }
            ObjectKind::CoordSys => return self.flags[COORD_SYS],
            ObjectKind::View => return self.flags[VIEW],
            ObjectKind::Animation => return self.flags[ANIMATION],
            ObjectKind::Config => return self.flags[CONFIG],
            ObjectKind::Material | ObjectKind::MaterialTexture => return self.flags[MATERIAL],
            ObjectKind::Instance => return visible || self.flags[INVISIBLE_INSTANCE],
            _ => return true,
        };
        self.flags[want] && (visible || self.flags[invisible])
    }

    /// For sketches: whether sketch curves and sketch points pass (bytes 6 and 7).
    #[must_use]
    pub fn sketch_parts(&self) -> (bool, bool) {
        (self.flags[SKETCH_CURVE], self.flags[SKETCH_POINT])
    }
}

/// `ATF::ProcessorOptions`: the run options, derived from `EditableFilterOptions`
/// (the translators call the filter setters on it).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ProcessorOptions {
    /// The object filter.
    pub filter: FilterOptions,
}

impl std::ops::Deref for ProcessorOptions {
    type Target = FilterOptions;
    fn deref(&self) -> &FilterOptions {
        &self.filter
    }
}

impl std::ops::DerefMut for ProcessorOptions {
    fn deref_mut(&mut self) -> &mut FilterOptions {
        &mut self.filter
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_match_section_2_3() {
        let f = FilterOptions::default();
        for i in 0..=11 {
            assert!(f.flag(i), "byte {i}");
        }
        assert!(!f.want_coord_sys());
        assert!(!f.flag(ANIMATION));
        assert!(f.want_view() && f.flag(CAMERA) && f.flag(LIGHT));
        assert!(!f.flag(INVISIBLE_PMI));
        assert!(!f.want_pmi());
        assert!(f.want_subdiv_mesh() && f.flag(INVISIBLE_SUBDIV_MESH));
        assert!(!f.want_invisible());
        assert!(f.want_any_invisible());
        assert_eq!(f.hierarchy_option(), 0);
    }

    #[test]
    fn set_want_invisible_spans_17_to_27_only() {
        let mut f = FilterOptions::default();
        f.set_want_invisible(true);
        assert!(f.want_invisible());
        f.set_want_invisible(false);
        assert!((INVISIBLE_SOLID..=INVISIBLE_LIGHT).all(|i| !f.flag(i)));
        // The Export2D call leaves the invisible subdivision flag on (§7).
        assert!(f.flag(INVISIBLE_SUBDIV_MESH));
        assert!(f.want_any_invisible());
    }

    #[test]
    fn admission_follows_kind_and_visibility() {
        let mut f = FilterOptions::default();
        f.set_want_invisible(false);
        assert!(f.admits(ObjectKind::Brep, true, true));
        assert!(!f.admits(ObjectKind::Brep, true, false));
        f.set_want_invisible_solid(true);
        assert!(f.admits(ObjectKind::Brep, true, false));
        assert!(!f.admits(ObjectKind::Brep, false, false));
        assert!(!f.admits(ObjectKind::CoordSys, true, true));
        assert!(!f.admits(ObjectKind::Instance, true, false));
        assert!(f.admits(ObjectKind::Assembly, true, false));
        let mut p = ProcessorOptions::default();
        p.set_want_pmi(true);
        assert!(p.want_pmi());
    }
}
