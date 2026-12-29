//! Nest DXF export options (`NestDxfExportOptions`), their result-layer mappings
//! (`NestDxfLayerMappings` / `NestDxfLayerMapping`) and the file naming of an export.
//!
//! The options are a pure value object: setters store the value unchanged (no range, flag or
//! unit checks) and return true; nothing reaches the document. The values are turned into
//! [`DxfExportSettings`] only when an export runs.
//!
//! Defaults: every flag set 0, font `""`, the four compression tolerances 0.254, smoothing
//! angles π/4 (maximum) and π/180 (minimum), and the layer map ids 0–9 and 251, each mapped
//! to its own id written in decimal. `directory_path` starts empty and is not touched by
//! [`NestDxfExportOptions::load_defaults`].

use std::cell::RefCell;
use std::rc::Rc;

use unicode_properties::{GeneralCategoryGroup, UnicodeGeneralCategory};

/// One result-layer mapping entry: result layer id and DXF layer name.
type Entry = (i32, String);

/// The default layer map ids, in order.
pub const DEFAULT_LAYER_IDS: [i32; 11] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 251];

/// The default compression tolerance (all four).
pub const DEFAULT_COMPRESSION: f64 = 0.254;

/// The default maximum smoothing angle (π/4).
pub const DEFAULT_SMOOTHING_MAX_ANGLE: f64 = std::f64::consts::FRAC_PI_4;

/// The default minimum smoothing angle (π/180).
pub const DEFAULT_SMOOTHING_MIN_ANGLE: f64 = std::f64::consts::PI / 180.0;

fn default_entries() -> Vec<Entry> {
    DEFAULT_LAYER_IDS
        .iter()
        .map(|id| (*id, id.to_string()))
        .collect()
}

/// The result-layer mappings of one options object (`NestDxfLayerMappings`). Clones share
/// the same list.
#[derive(Clone, Debug)]
pub struct NestDxfLayerMappings {
    entries: Rc<RefCell<Vec<Entry>>>,
}

impl NestDxfLayerMappings {
    fn new(entries: Vec<Entry>) -> Self {
        NestDxfLayerMappings {
            entries: Rc::new(RefCell::new(entries)),
        }
    }

    /// Number of entries (the size of the in-memory list).
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.borrow().len()
    }

    /// The mapping at `index`, or `None` outside `0..count` (full 64-bit range check).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<NestDxfLayerMapping> {
        (index < self.count()).then(|| NestDxfLayerMapping::attached(self.clone(), index))
    }

    /// Adds a mapping. A `None` name is stored as `""`. When an entry with the same result
    /// layer id exists its name is replaced in place (position unchanged) and a mapping for
    /// that position is returned; otherwise a new entry is appended. Any integer id is
    /// accepted.
    pub fn add(&self, result_layer_id: i32, dxf_layer_name: Option<&str>) -> NestDxfLayerMapping {
        let name = dxf_layer_name.unwrap_or("").to_string();
        let mut list = self.entries.borrow_mut();
        let index = if let Some(pos) = list.iter().position(|(id, _)| *id == result_layer_id) {
            list[pos].1 = name;
            pos
        } else {
            list.push((result_layer_id, name));
            list.len() - 1
        };
        drop(list);
        NestDxfLayerMapping::attached(self.clone(), index)
    }

    /// Removes every entry; always true.
    pub fn clear(&self) -> bool {
        self.entries.borrow_mut().clear();
        true
    }

    /// Copy of the entries in order.
    #[must_use]
    pub fn entries(&self) -> Vec<(i32, String)> {
        self.entries.borrow().clone()
    }

    fn replace_all(&self, entries: Vec<Entry>) {
        *self.entries.borrow_mut() = entries;
    }

    /// The DXF layer name the writer uses for a result layer. The writer keeps ids as 16-bit
    /// values and builds its map in list order, a later entry for an id replacing an earlier
    /// one: the last mapped name, or the id in decimal when the id has no mapping.
    #[must_use]
    pub fn layer_name_for(&self, result_layer_id: i32) -> String {
        layer_name(&self.entries.borrow(), result_layer_id)
    }
}

/// The writer's name for a result layer from a layer map in list order: the last entry
/// whose id equals it as a 16-bit value, or the id (as a 16-bit value) in decimal.
pub(crate) fn layer_name(map: &[(i32, String)], result_layer_id: i32) -> String {
    #[allow(clippy::cast_possible_truncation)]
    let short = |id: i32| id as i16;
    map.iter()
        .rev()
        .find(|(id, _)| short(*id) == short(result_layer_id))
        .map_or_else(|| short(result_layer_id).to_string(), |(_, n)| n.clone())
}

#[derive(Clone, Debug)]
enum MappingState {
    Attached(NestDxfLayerMappings, usize),
    Detached(Rc<RefCell<Entry>>),
}

/// One result-layer mapping (`NestDxfLayerMapping`): a (list, position) reference. Getters
/// read the list entry at that position on every call (id 0 and `""` once the position no
/// longer exists); setters write through and return false without an error when the position
/// no longer exists. A mapping not attached to a list stores its values locally.
#[derive(Clone, Debug)]
pub struct NestDxfLayerMapping {
    state: MappingState,
}

impl NestDxfLayerMapping {
    fn attached(parent: NestDxfLayerMappings, index: usize) -> Self {
        NestDxfLayerMapping {
            state: MappingState::Attached(parent, index),
        }
    }

    /// A mapping that belongs to no list.
    #[must_use]
    pub fn detached(result_layer_id: i32, dxf_layer_name: &str) -> Self {
        NestDxfLayerMapping {
            state: MappingState::Detached(Rc::new(RefCell::new((
                result_layer_id,
                dxf_layer_name.to_string(),
            )))),
        }
    }

    /// Result layer id (0 when the position no longer exists).
    #[must_use]
    pub fn result_layer_id(&self) -> i32 {
        match &self.state {
            MappingState::Attached(p, i) => p.entries.borrow().get(*i).map_or(0, |e| e.0),
            MappingState::Detached(e) => e.borrow().0,
        }
    }

    /// Sets the result layer id (no duplicate check; any integer is stored).
    pub fn set_result_layer_id(&self, value: i32) -> bool {
        match &self.state {
            MappingState::Attached(p, i) => match p.entries.borrow_mut().get_mut(*i) {
                Some(e) => {
                    e.0 = value;
                    true
                }
                None => false,
            },
            MappingState::Detached(e) => {
                e.borrow_mut().0 = value;
                true
            }
        }
    }

    /// DXF layer name (`""` when the position no longer exists).
    #[must_use]
    pub fn dxf_layer_name(&self) -> String {
        match &self.state {
            MappingState::Attached(p, i) => p
                .entries
                .borrow()
                .get(*i)
                .map_or_else(String::new, |e| e.1.clone()),
            MappingState::Detached(e) => e.borrow().1.clone(),
        }
    }

    /// Sets the DXF layer name.
    pub fn set_dxf_layer_name(&self, value: &str) -> bool {
        match &self.state {
            MappingState::Attached(p, i) => match p.entries.borrow_mut().get_mut(*i) {
                Some(e) => {
                    e.1 = value.to_string();
                    true
                }
                None => false,
            },
            MappingState::Detached(e) => {
                e.borrow_mut().1 = value.to_string();
                true
            }
        }
    }
}

/// The settings an export hands to the DXF translator (the converted options).
#[derive(Clone, Debug, PartialEq)]
pub struct DxfExportSettings {
    /// Output folder.
    pub directory_path: String,
    /// Geometry-check bit flags.
    pub geometry_check_features: i32,
    /// Translation bit flags.
    pub translation_flags: i32,
    /// Smoothing features.
    pub geometry_smoothing_features: i32,
    /// Font name.
    pub font_name: String,
    /// Outside circle compression (passed unconverted).
    pub outside_circle_compression: f64,
    /// Outside linear compression (passed unconverted).
    pub outside_linear_compression: f64,
    /// Inside circle compression (passed unconverted).
    pub inside_circle_compression: f64,
    /// Inside linear compression (passed unconverted).
    pub inside_linear_compression: f64,
    /// Maximum smoothing angle (passed unconverted).
    pub smoothing_max_angle: f64,
    /// Minimum smoothing angle (passed unconverted).
    pub smoothing_min_angle: f64,
    /// Result-layer map in list order.
    pub layer_map: Vec<(i32, String)>,
}

#[derive(Debug)]
struct OptionsData {
    directory_path: String,
    geometry_check_features: i32,
    translation_flags: i32,
    geometry_smoothing_features: i32,
    font_name: String,
    outside_circle_compression: f64,
    outside_linear_compression: f64,
    inside_circle_compression: f64,
    inside_linear_compression: f64,
    smoothing_max_angle: f64,
    smoothing_min_angle: f64,
}

impl OptionsData {
    fn apply_defaults(&mut self) {
        self.geometry_check_features = 0;
        self.translation_flags = 0;
        self.geometry_smoothing_features = 0;
        self.font_name.clear();
        self.outside_circle_compression = DEFAULT_COMPRESSION;
        self.outside_linear_compression = DEFAULT_COMPRESSION;
        self.inside_circle_compression = DEFAULT_COMPRESSION;
        self.inside_linear_compression = DEFAULT_COMPRESSION;
        self.smoothing_max_angle = DEFAULT_SMOOTHING_MAX_ANGLE;
        self.smoothing_min_angle = DEFAULT_SMOOTHING_MIN_ANGLE;
    }
}

/// Options of a nest DXF export (`NestDxfExportOptions`). Clones share the same object, as
/// API references do.
#[derive(Clone, Debug)]
pub struct NestDxfExportOptions {
    data: Rc<RefCell<OptionsData>>,
    mappings: NestDxfLayerMappings,
}

macro_rules! value_accessors {
    ($( $(#[$m:meta])* $get:ident, $set:ident : $t:ty ;)+) => {$(
        $(#[$m])*
        #[must_use]
        pub fn $get(&self) -> $t {
            self.data.borrow().$get
        }

        /// Stores the value unchanged; always true.
        pub fn $set(&self, value: $t) -> bool {
            self.data.borrow_mut().$get = value;
            true
        }
    )+};
}

impl NestDxfExportOptions {
    /// New options with the translator defaults and an empty directory (`create`).
    #[must_use]
    pub fn create() -> Self {
        let mut data = OptionsData {
            directory_path: String::new(),
            geometry_check_features: 0,
            translation_flags: 0,
            geometry_smoothing_features: 0,
            font_name: String::new(),
            outside_circle_compression: 0.0,
            outside_linear_compression: 0.0,
            inside_circle_compression: 0.0,
            inside_linear_compression: 0.0,
            smoothing_max_angle: 0.0,
            smoothing_min_angle: 0.0,
        };
        data.apply_defaults();
        NestDxfExportOptions {
            data: Rc::new(RefCell::new(data)),
            mappings: NestDxfLayerMappings::new(default_entries()),
        }
    }

    /// True when both handles name the same options object.
    #[must_use]
    pub fn ptr_eq(&self, other: &NestDxfExportOptions) -> bool {
        Rc::ptr_eq(&self.data, &other.data)
    }

    /// Reapplies the defaults, including the layer map; keeps the directory. Always true.
    pub fn load_defaults(&self) -> bool {
        self.data.borrow_mut().apply_defaults();
        self.mappings.replace_all(default_entries());
        true
    }

    /// The options' own layer mappings.
    #[must_use]
    pub fn layer_mappings(&self) -> NestDxfLayerMappings {
        self.mappings.clone()
    }

    /// Output folder of an export.
    #[must_use]
    pub fn directory_path(&self) -> String {
        self.data.borrow().directory_path.clone()
    }

    /// Stores the folder; always true.
    pub fn set_directory_path(&self, value: &str) -> bool {
        self.data.borrow_mut().directory_path = value.to_string();
        true
    }

    /// Font name.
    #[must_use]
    pub fn font_name(&self) -> String {
        self.data.borrow().font_name.clone()
    }

    /// Stores the font name (`None` becomes `""`); always true.
    pub fn set_font_name(&self, value: Option<&str>) -> bool {
        self.data.borrow_mut().font_name = value.unwrap_or("").to_string();
        true
    }

    value_accessors! {
        /// Geometry-check bit flags (any integer).
        geometry_check_features, set_geometry_check_features: i32;
        /// Translation bit flags (any integer).
        translation_flags, set_translation_flags: i32;
        /// Smoothing features (any integer).
        geometry_smoothing_features, set_geometry_smoothing_features: i32;
        /// Outside circle compression.
        outside_circle_compression, set_outside_circle_compression: f64;
        /// Outside linear compression.
        outside_linear_compression, set_outside_linear_compression: f64;
        /// Inside circle compression.
        inside_circle_compression, set_inside_circle_compression: f64;
        /// Inside linear compression.
        inside_linear_compression, set_inside_linear_compression: f64;
        /// Maximum smoothing angle.
        smoothing_max_angle, set_smoothing_max_angle: f64;
        /// Minimum smoothing angle.
        smoothing_min_angle, set_smoothing_min_angle: f64;
    }

    /// The settings handed to the translator, values unconverted.
    #[must_use]
    pub fn to_settings(&self) -> DxfExportSettings {
        let d = self.data.borrow();
        DxfExportSettings {
            directory_path: d.directory_path.clone(),
            geometry_check_features: d.geometry_check_features,
            translation_flags: d.translation_flags,
            geometry_smoothing_features: d.geometry_smoothing_features,
            font_name: d.font_name.clone(),
            outside_circle_compression: d.outside_circle_compression,
            outside_linear_compression: d.outside_linear_compression,
            inside_circle_compression: d.inside_circle_compression,
            inside_linear_compression: d.inside_linear_compression,
            smoothing_max_angle: d.smoothing_max_angle,
            smoothing_min_angle: d.smoothing_min_angle,
            layer_map: self.mappings.entries(),
        }
    }
}

/// Replaces every UTF-16 code unit of a sheet label that is not a letter or number (Unicode
/// letter and number categories, judged per code unit, so a supplementary-plane character
/// becomes two `_`), `_`, `-` or `.` by `_`.
#[must_use]
pub fn sanitize_sheet_label(label: &str) -> String {
    let mut out = String::with_capacity(label.len());
    for unit in label.encode_utf16() {
        let keep = char::from_u32(u32::from(unit)).filter(|c| {
            matches!(c, '_' | '-' | '.')
                || matches!(
                    c.general_category_group(),
                    GeneralCategoryGroup::Letter | GeneralCategoryGroup::Number
                )
        });
        out.push(keep.unwrap_or('_'));
    }
    out
}

/// The DXF file names of one export, one per sheet in sheet order: the sanitised label, or
/// `Sheet_<k>` (one-based) when that is empty; a name already used in this export gets
/// `_2`, `_3`, … until unused (case-sensitive); then `.dxf`. Files already on disk are not
/// considered.
#[must_use]
pub fn sheet_file_names(labels: &[String]) -> Vec<String> {
    let mut used: Vec<String> = Vec::with_capacity(labels.len());
    let mut names = Vec::with_capacity(labels.len());
    for (k, label) in labels.iter().enumerate() {
        let mut base = sanitize_sheet_label(label);
        if base.is_empty() {
            base = format!("Sheet_{}", k + 1);
        }
        let mut name = base.clone();
        let mut n = 2;
        while used.contains(&name) {
            name = format!("{base}_{n}");
            n += 1;
        }
        used.push(name.clone());
        names.push(format!("{name}.dxf"));
    }
    names
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn create_gives_translator_defaults() {
        let o = NestDxfExportOptions::create();
        assert_eq!(o.directory_path(), "");
        assert_eq!(o.font_name(), "");
        assert_eq!(o.geometry_check_features(), 0);
        assert_eq!(o.translation_flags(), 0);
        assert_eq!(o.geometry_smoothing_features(), 0);
        assert_eq!(o.outside_circle_compression(), 0.254);
        assert_eq!(o.inside_linear_compression(), 0.254);
        assert_eq!(o.smoothing_max_angle(), std::f64::consts::FRAC_PI_4);
        assert_eq!(o.smoothing_min_angle(), 0.017_453_292_519_943_295);
        let m = o.layer_mappings();
        assert_eq!(m.count(), 11);
        let ids: Vec<i32> = (0..11)
            .map(|i| m.item(i).unwrap().result_layer_id())
            .collect();
        assert_eq!(ids, DEFAULT_LAYER_IDS.to_vec());
        assert_eq!(m.item(10).unwrap().dxf_layer_name(), "251");
        assert!(m.item(11).is_none());
        assert!(m.item(usize::MAX).is_none());
    }

    #[test]
    fn setters_store_unchanged_and_load_defaults_keeps_directory() {
        let o = NestDxfExportOptions::create();
        assert!(o.set_directory_path("out"));
        assert!(o.set_outside_circle_compression(-3.5));
        assert!(o.set_geometry_check_features(1 << 30));
        assert!(o.set_font_name(None));
        assert!(o.set_smoothing_min_angle(f64::NAN));
        assert_eq!(o.outside_circle_compression(), -3.5);
        assert_eq!(o.geometry_check_features(), 1 << 30);
        assert!(o.smoothing_min_angle().is_nan());
        o.layer_mappings().clear();
        assert!(o.load_defaults());
        assert_eq!(o.directory_path(), "out");
        assert_eq!(o.outside_circle_compression(), 0.254);
        assert_eq!(o.layer_mappings().count(), 11);
        let s = o.to_settings();
        assert_eq!(s.layer_map[0], (0, "0".to_string()));
        assert_eq!(s.directory_path, "out");
    }

    #[test]
    fn add_replaces_in_place_or_appends() {
        let o = NestDxfExportOptions::create();
        let m = o.layer_mappings();
        let r = m.add(3, Some("ETCH"));
        assert_eq!(m.count(), 11);
        assert_eq!(r.result_layer_id(), 3);
        assert_eq!(m.item(3).unwrap().dxf_layer_name(), "ETCH");
        let r = m.add(77, None);
        assert_eq!(m.count(), 12);
        assert_eq!(r.dxf_layer_name(), "");
        assert_eq!(m.item(11).unwrap().result_layer_id(), 77);
        assert_eq!(m.layer_name_for(3), "ETCH");
        assert_eq!(m.layer_name_for(14), "14");
        // the last entry for an id wins, ids compared as 16-bit values
        m.item(11).unwrap().set_result_layer_id(3);
        assert_eq!(m.layer_name_for(3), "");
        m.item(11).unwrap().set_result_layer_id(65539);
        assert_eq!(m.layer_name_for(3), "");
        assert_eq!(m.layer_name_for(65550), "14");
    }

    #[test]
    fn mapping_tracks_position_across_clear_and_add() {
        let o = NestDxfExportOptions::create();
        let m = o.layer_mappings();
        let first = m.item(0).unwrap();
        assert!(m.clear());
        assert_eq!(first.result_layer_id(), 0);
        assert_eq!(first.dxf_layer_name(), "");
        assert!(!first.set_dxf_layer_name("X"));
        assert!(!first.set_result_layer_id(5));
        m.add(42, Some("NEW"));
        assert_eq!(first.result_layer_id(), 42);
        assert_eq!(first.dxf_layer_name(), "NEW");
        assert!(first.set_result_layer_id(42));
        assert!(first.set_dxf_layer_name("RENAMED"));
        assert_eq!(m.item(0).unwrap().dxf_layer_name(), "RENAMED");
        let d = NestDxfLayerMapping::detached(1, "a");
        assert!(d.set_result_layer_id(-9));
        assert_eq!(d.result_layer_id(), -9);
        assert_eq!(d.dxf_layer_name(), "a");
    }

    #[test]
    fn duplicate_ids_are_allowed_through_the_mapping_setter() {
        let o = NestDxfExportOptions::create();
        let m = o.layer_mappings();
        assert!(m.item(1).unwrap().set_result_layer_id(0));
        assert_eq!(m.item(0).unwrap().result_layer_id(), 0);
        assert_eq!(m.item(1).unwrap().result_layer_id(), 0);
    }

    #[test]
    fn clones_share_the_object() {
        let a = NestDxfExportOptions::create();
        let b = a.clone();
        b.set_translation_flags(8);
        assert_eq!(a.translation_flags(), 8);
        assert!(a.ptr_eq(&b));
        assert!(!a.ptr_eq(&NestDxfExportOptions::create()));
    }

    #[test]
    fn file_names_are_sanitised_and_deduplicated() {
        let labels: Vec<String> = [
            "Sheet 1",
            "Sheet_1",
            "",
            "a/b:c",
            "Ünï-cödé.v2",
            "x\u{1F600}y",
            "Sheet_1",
            "٣٤",
            "Ⅻ",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        let names = sheet_file_names(&labels);
        assert_eq!(
            names,
            vec![
                "Sheet_1.dxf",
                "Sheet_1_2.dxf",
                "Sheet_3.dxf",
                "a_b_c.dxf",
                "Ünï-cödé.v2.dxf",
                "x__y.dxf",
                "Sheet_1_3.dxf",
                "٣٤.dxf",
                "Ⅻ.dxf",
            ]
        );
        assert_eq!(sanitize_sheet_label("a\u{0301}"), "a_");
    }
}
