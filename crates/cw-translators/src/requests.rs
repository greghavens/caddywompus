//! The per-format translator requests the application runs on top of the pipeline: the
//! save options each format's export dialog and scripting interface fill in, their JSON
//! option parsing, and the open, import and export flows that turn them into producer,
//! consumer and processor options (ui-commands-file-io.md §10).

use serde_json::Value as Json;

/// Parses an options string as a JSON object; anything else gives `None`, which the
/// option parsers treat as "change nothing".
fn json_object(text: &str) -> Option<serde_json::Map<String, Json>> {
    match serde_json::from_str::<Json>(text) {
        Ok(Json::Object(map)) => Some(map),
        _ => None,
    }
}

/// Applies the `"exportFileStructure"` key: exactly `"single"` or `"multiple"`; any other
/// value, or none, leaves `current` as it is.
fn file_structure(map: &serde_json::Map<String, Json>, current: &mut bool) {
    match map.get("exportFileStructure").and_then(Json::as_str) {
        Some("single") => *current = false,
        Some("multiple") => *current = true,
        _ => {}
    }
}

/// The mesh save options STL, OBJ and 3MF share (the thirteen common fields).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshSaveOptions {
    /// Write colours.
    pub want_color: bool,
    /// Turn materials into colours.
    pub want_convert_materials_to_color: bool,
    /// One file per body instead of one file.
    pub want_one_file_per_instance: bool,
    /// Tessellate with the modeller's faceter.
    pub want_asm_tessellation: bool,
    /// Write in [`MeshSaveOptions::user_unit`] instead of the default unit.
    pub want_user_unit: bool,
    /// The chosen unit (a user unit code).
    pub user_unit: i32,
    /// The 3D print operation.
    pub print_3d_op: i32,
    /// Surface tolerance (cm); 0 lets the translator choose.
    pub surface_tolerance: f64,
    /// Normal tolerance (degrees).
    pub normal_tolerance: f64,
    /// Longest facet edge (cm).
    pub max_edge_length: f64,
    /// Largest facet aspect ratio.
    pub grid_aspect_ratio: f64,
    /// The producer's own surface tolerance (cm); 0 for none.
    pub producer_surface_tolerance: f64,
    /// Write T-spline bodies as meshes.
    pub output_tspline_as_mesh: bool,
}

/// The factory longest-edge value: a single-precision number widened to double.
pub const DEFAULT_MAX_EDGE_LENGTH: f64 = 11.314_645_767_211_914;

impl Default for MeshSaveOptions {
    fn default() -> Self {
        Self {
            want_color: true,
            want_convert_materials_to_color: false,
            want_one_file_per_instance: false,
            want_asm_tessellation: true,
            want_user_unit: false,
            user_unit: 0,
            print_3d_op: 0,
            surface_tolerance: 0.0,
            normal_tolerance: 15.0,
            max_edge_length: DEFAULT_MAX_EDGE_LENGTH,
            grid_aspect_ratio: 21.5,
            producer_surface_tolerance: 0.0,
            output_tspline_as_mesh: true,
        }
    }
}

/// STL save options.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StlSaveOptions {
    /// Use the translator's own settings rather than the fields below.
    pub use_default_stl_options: bool,
    /// Binary rather than text.
    pub want_binary: bool,
    /// The shared mesh fields.
    pub mesh: MeshSaveOptions,
}

impl Default for StlSaveOptions {
    fn default() -> Self {
        Self {
            use_default_stl_options: true,
            want_binary: true,
            mesh: MeshSaveOptions::default(),
        }
    }
}

impl StlSaveOptions {
    /// Reads the JSON keys `"format"` (`"binary"` or `"ascii"`), `"exportColor"` (a
    /// boolean) and `"exportFileStructure"` (`"single"` or `"multiple"`). Text that is not
    /// a JSON object changes nothing; a key with another value keeps its field.
    pub fn parse_options(&mut self, text: &str) {
        let Some(map) = json_object(text) else {
            return;
        };
        match map.get("format").and_then(Json::as_str) {
            Some("binary") => self.want_binary = true,
            Some("ascii") => self.want_binary = false,
            _ => {}
        }
        if let Some(b) = map.get("exportColor").and_then(Json::as_bool) {
            self.mesh.want_color = b;
        }
        file_structure(&map, &mut self.mesh.want_one_file_per_instance);
    }
}

/// OBJ save options: the shared mesh fields, no JSON keys.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ObjSaveOptions {
    /// The shared mesh fields.
    pub mesh: MeshSaveOptions,
}

/// 3MF save options.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct C3mfSaveOptions {
    /// The shared mesh fields.
    pub mesh: MeshSaveOptions,
    /// Re-tessellate during the export request.
    pub recalc_tessellation_in_export_request: bool,
}

impl Default for C3mfSaveOptions {
    fn default() -> Self {
        Self {
            mesh: MeshSaveOptions::default(),
            recalc_tessellation_in_export_request: true,
        }
    }
}

impl C3mfSaveOptions {
    /// Resets the fields the reset covers to their factory values; the material-to-colour
    /// switch, the producer tolerance and the T-spline switch are left alone.
    pub fn reset_parameters(&mut self) {
        let keep = (
            self.mesh.want_convert_materials_to_color,
            self.mesh.producer_surface_tolerance,
            self.mesh.output_tspline_as_mesh,
        );
        *self = Self::default();
        (
            self.mesh.want_convert_materials_to_color,
            self.mesh.producer_surface_tolerance,
            self.mesh.output_tspline_as_mesh,
        ) = keep;
    }

    /// Reads `"exportColor"` and `"exportFileStructure"` as for STL; there is no
    /// `"format"` key.
    pub fn parse_options(&mut self, text: &str) {
        let Some(map) = json_object(text) else {
            return;
        };
        if let Some(b) = map.get("exportColor").and_then(Json::as_bool) {
            self.mesh.want_color = b;
        }
        file_structure(&map, &mut self.mesh.want_one_file_per_instance);
    }
}

/// SAT/SMT save options.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SatSaveOptions {
    /// The SAT version (checked by the writer, not here).
    pub version: i32,
    /// Write attributes.
    pub export_attributes: bool,
}

impl Default for SatSaveOptions {
    fn default() -> Self {
        Self {
            version: 7,
            export_attributes: false,
        }
    }
}

impl SatSaveOptions {
    /// Reads `"version"` (an integer, passed on unchecked) and `"attributes"` (a
    /// boolean).
    pub fn parse_options(&mut self, text: &str) {
        let Some(map) = json_object(text) else {
            return;
        };
        if let Some(v) = map
            .get("version")
            .and_then(Json::as_i64)
            .and_then(|v| i32::try_from(v).ok())
        {
            self.version = v;
        }
        if let Some(b) = map.get("attributes").and_then(Json::as_bool) {
            self.export_attributes = b;
        }
    }
}

/// STEP save options (no JSON keys).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StepSaveOptions {
    /// Write AP242 rather than AP214.
    pub use_ap242: bool,
    /// Write persistent topology ids.
    pub want_temp_ids: bool,
}

/// The save options every translator's options derive from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TranslatorSaveOptions {
    /// Include hidden bodies.
    pub include_invisible_bodies: bool,
    /// Include hidden components.
    pub include_invisible_components: bool,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mesh_option_defaults() {
        let s = StlSaveOptions::default();
        assert!(s.use_default_stl_options && s.want_binary);
        let m = s.mesh;
        assert!(m.want_color && !m.want_one_file_per_instance && m.want_asm_tessellation);
        assert!(!m.want_user_unit && m.user_unit == 0 && m.print_3d_op == 0);
        assert_eq!(
            (m.surface_tolerance, m.normal_tolerance, m.grid_aspect_ratio),
            (0.0, 15.0, 21.5)
        );
        assert_eq!(m.max_edge_length.to_bits(), 0x4026_a119_4000_0000);
        assert_eq!(f64::from(m.max_edge_length as f32), m.max_edge_length);
        assert!(m.output_tspline_as_mesh && !m.want_convert_materials_to_color);
        assert_eq!(ObjSaveOptions::default().mesh, m);
        assert!(C3mfSaveOptions::default().recalc_tessellation_in_export_request);
    }

    #[test]
    fn stl_json_keys() {
        let mut s = StlSaveOptions::default();
        s.parse_options(
            r#"{"format":"ascii","exportColor":false,"exportFileStructure":"multiple"}"#,
        );
        assert!(!s.want_binary && !s.mesh.want_color && s.mesh.want_one_file_per_instance);
        // Exact, case-sensitive matches only; other values keep the field.
        s.parse_options(r#"{"format":"Binary","exportFileStructure":"Single","exportColor":1}"#);
        assert!(!s.want_binary && !s.mesh.want_color && s.mesh.want_one_file_per_instance);
        s.parse_options(r#"{"format":"binary","exportFileStructure":"single"}"#);
        assert!(s.want_binary && !s.mesh.want_one_file_per_instance);
        // Not JSON, or not an object: nothing changes.
        let before = s;
        s.parse_options("format=ascii");
        s.parse_options(r#"["ascii"]"#);
        s.parse_options("");
        assert_eq!(s, before);
    }

    #[test]
    fn tmf_json_keys_and_reset() {
        let mut t = C3mfSaveOptions::default();
        t.parse_options(
            r#"{"format":"ascii","exportColor":false,"exportFileStructure":"multiple"}"#,
        );
        assert!(!t.mesh.want_color && t.mesh.want_one_file_per_instance);
        t.mesh.want_convert_materials_to_color = true;
        t.mesh.producer_surface_tolerance = 0.5;
        t.mesh.output_tspline_as_mesh = false;
        t.mesh.normal_tolerance = 3.0;
        t.recalc_tessellation_in_export_request = false;
        t.reset_parameters();
        assert!(t.mesh.want_color && !t.mesh.want_one_file_per_instance);
        assert!(t.recalc_tessellation_in_export_request && t.mesh.normal_tolerance == 15.0);
        assert!(t.mesh.want_convert_materials_to_color);
        assert_eq!(t.mesh.producer_surface_tolerance, 0.5);
        assert!(!t.mesh.output_tspline_as_mesh);
    }

    #[test]
    fn sat_json_keys() {
        let mut s = SatSaveOptions::default();
        assert_eq!((s.version, s.export_attributes), (7, false));
        s.parse_options(r#"{"version":5,"attributes":true}"#);
        assert_eq!((s.version, s.export_attributes), (5, true));
        s.parse_options(r#"{"version":"7","attributes":"no"}"#);
        assert_eq!((s.version, s.export_attributes), (5, true));
        s.parse_options(r#"{"version":99999999999}"#);
        assert_eq!(s.version, 5);
    }
}
