//! Support generation: the support kernel's factory option defaults, the option lists of the
//! default support actions, and bar supports under overhangs of a triangle mesh.

use cw_math::Point3;

/// One factory option: entity type, option id, default (vectors as `x|y|z`), range, number of
/// choices and whether it is hidden. Group options (`*_group`) carry no value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FactoryOption {
    /// Entity type number.
    pub entity_type: u32,
    /// Option id.
    pub name: &'static str,
    /// Default value text (empty for groups).
    pub default: &'static str,
    /// Minimum (empty when unbounded).
    pub min: &'static str,
    /// Maximum (empty when unbounded).
    pub max: &'static str,
    /// Number of choices of an enumeration option (0 otherwise).
    pub choices: u32,
    /// Not shown in the UI.
    pub hidden: bool,
}

type Row = (
    &'static str,
    &'static str,
    &'static str,
    &'static str,
    &'static str,
    &'static str,
    &'static str,
);

const FACTORY_ROWS: &[Row] = &[
    ("2", "polyline_type", "2", "", "", "3", ""),
    ("2", "polyline_distance_top", "0", "-1", "1", "", ""),
    (
        "2",
        "polyline_intermediate_length",
        "2",
        "0.1",
        "20",
        "",
        "",
    ),
    ("2", "polyline_spline_smoothing", "1", "", "", "2", ""),
    ("2", "polyline_wall_width", "1", "0.1", "10", "", ""),
    ("2", "polyline_structure_group", "", "", "", "", ""),
    ("2", "polyline_structure_type", "0", "", "", "5", ""),
    ("2", "polyline_structure_width", "1.5", "0.2", "10", "", ""),
    ("2", "polyline_structure_height", "2.5", "0.2", "10", "", ""),
    (
        "2",
        "polyline_structure_interval_width",
        "0.5",
        "0.01",
        "10",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_interval_height",
        "0.5",
        "0.01",
        "10",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_recusive_enhancement",
        "0",
        "0",
        "5",
        "",
        "h",
    ),
    ("2", "polyline_structure_thickening", "0", "0", "20", "", ""),
    ("2", "polyline_fragment_group", "", "", "", "", ""),
    ("2", "polyline_structure_fragment", "1", "", "", "2", ""),
    (
        "2",
        "polyline_structure_fragment_length",
        "20",
        "1",
        "200",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_fragment_gap",
        "0.400000005960465",
        "0.05",
        "100",
        "",
        "",
    ),
    ("2", "polyline_connection_group", "", "", "", "", ""),
    ("2", "polyline_structure_connect_group", "", "", "", "", ""),
    ("2", "polyline_structure_connect_type", "1", "", "", "4", ""),
    (
        "2",
        "polyline_structure_connect_width",
        "0.200000002980232",
        "0",
        "4",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_height",
        "1",
        "0.3",
        "6",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_count",
        "0",
        "1",
        "100",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_down_group",
        "",
        "",
        "",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_down_type",
        "1",
        "",
        "",
        "4",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_down_width",
        "0.200000002980232",
        "0",
        "4",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_down_height",
        "1",
        "0",
        "6",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_down_count",
        "0",
        "1",
        "100",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_plat_group",
        "",
        "",
        "",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_plat_type",
        "1",
        "",
        "",
        "4",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_plat_width",
        "0.200000002980232",
        "0",
        "4",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_plat_height",
        "1",
        "0.3",
        "6",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_plat_hatches",
        "1",
        "1",
        "31",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_plat_distance",
        "0.100000001490116",
        "0.02",
        "1",
        "",
        "",
    ),
    (
        "2",
        "polyline_structure_connect_plat_count",
        "0",
        "1",
        "100",
        "",
        "",
    ),
    ("2", "polyline_bottom_triangle", "1", "", "", "2", ""),
    ("2", "polyline_bottom_distance", "5", "1", "30", "", ""),
    ("2", "polyline_bottom_edge_length", "3", "0.5", "20", "", ""),
    ("2", "polyline_angled_support", "1", "", "", "", ""),
    (
        "2",
        "polyline_angled_point",
        "0.00|0.00|-1.00",
        "",
        "",
        "",
        "h",
    ),
    (
        "2",
        "polyline_angled_bottom",
        "0.00|0.00|-1.00",
        "",
        "",
        "",
        "h",
    ),
    ("4", "volume_type", "1", "", "", "2", ""),
    ("4", "volume_distance_top", "0", "", "", "", ""),
    ("4", "volume_distance_bottom", "0", "", "", "", ""),
    ("4", "volume_structure_group", "", "", "", "", ""),
    ("4", "volume_structure_type", "0", "", "", "5", ""),
    ("4", "volume_structure_width", "1.5", "0.2", "10", "", ""),
    ("4", "volume_structure_height", "2.5", "0.2", "10", "", ""),
    (
        "4",
        "volume_structure_interval_width",
        "0.5",
        "0.01",
        "10",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_interval_height",
        "0.5",
        "0.01",
        "10",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_recusive_enhancement",
        "0",
        "0",
        "5",
        "",
        "h",
    ),
    ("4", "volume_structure_thickening", "0", "0", "20", "", ""),
    ("4", "volume_raster_group", "", "", "", "", ""),
    (
        "4",
        "volume_structure_rotation",
        "0.0872664600610733",
        "0",
        "1.5707963267949",
        "",
        "",
    ),
    ("4", "volume_hatch_distance", "2.5", "0.1", "50", "", ""),
    ("4", "volume_contour_group", "", "", "", "", ""),
    ("4", "volume_contour", "0", "", "", "2", ""),
    ("4", "volume_spline_smoothing", "1", "", "", "2", ""),
    ("4", "volume_structure_accuracy", "1", "0.1", "10", "", ""),
    ("4", "volume_platform_group", "", "", "", "", ""),
    ("4", "volume_structure_connect_group", "", "", "", "", ""),
    ("4", "volume_structure_connect_type", "1", "", "", "4", ""),
    (
        "4",
        "volume_structure_connect_width",
        "0.200000002980232",
        "0",
        "4",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_connect_height",
        "1",
        "0.3",
        "6",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_connect_count",
        "0",
        "1",
        "100",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_connect_down_group",
        "",
        "",
        "",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_connect_down_type",
        "1",
        "",
        "",
        "4",
        "",
    ),
    (
        "4",
        "volume_structure_connect_down_width",
        "0.200000002980232",
        "0",
        "4",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_connect_down_height",
        "1",
        "0",
        "6",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_connect_down_count",
        "0",
        "1",
        "100",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_connect_plat_group",
        "",
        "",
        "",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_connect_plat_type",
        "1",
        "",
        "",
        "4",
        "",
    ),
    (
        "4",
        "volume_structure_connect_plat_width",
        "0.200000002980232",
        "0",
        "4",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_connect_plat_height",
        "1",
        "0.3",
        "6",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_connect_plat_hatches",
        "1",
        "1",
        "31",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_connect_plat_distance",
        "0.100000001490116",
        "0.02",
        "1",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_connect_plat_count",
        "0",
        "1",
        "100",
        "",
        "",
    ),
    ("4", "volume_create_y_hatches", "0", "", "", "2", ""),
    ("4", "volume_pin_group", "", "", "", "", ""),
    ("4", "volume_plate", "1", "", "", "2", ""),
    ("4", "volume_plate_accuracy", "2", "0.05", "20", "", ""),
    ("4", "volume_top_layer_height", "0.5", "0.1", "5", "", ""),
    (
        "4",
        "volume_plate_structure_distance",
        "0",
        "-1",
        "1",
        "",
        "",
    ),
    ("4", "volume_pin_type", "0", "", "", "3", ""),
    (
        "4",
        "volume_pin_width",
        "0.400000005960465",
        "0.1",
        "2",
        "",
        "",
    ),
    ("4", "volume_pin_density", "2", "0.5", "20", "", ""),
    ("4", "volume_fragment_group", "", "", "", "", ""),
    ("4", "volume_fragment_raster", "", "", "", "", ""),
    ("4", "volume_fragment_contour", "", "", "", "", ""),
    ("4", "volume_fragment", "0", "", "", "2", ""),
    ("4", "volume_fragment_x", "5", "1", "100", "", ""),
    ("4", "volume_fragment_y", "5", "1", "100", "", ""),
    ("4", "volume_fragment_gap", "1", "0.01", "100", "", ""),
    ("4", "volume_structure_fragment", "0", "", "", "2", ""),
    (
        "4",
        "volume_structure_fragment_length",
        "20",
        "1",
        "200",
        "",
        "",
    ),
    (
        "4",
        "volume_structure_fragment_gap",
        "0.400000005960465",
        "0.05",
        "100",
        "",
        "",
    ),
    ("4", "volume_angled_support", "1", "", "", "", ""),
    (
        "4",
        "volume_angled_point",
        "0.00|0.00|-1.00",
        "",
        "",
        "",
        "h",
    ),
    (
        "4",
        "volume_angled_bottom",
        "0.00|0.00|-1.00",
        "",
        "",
        "",
        "h",
    ),
    ("1", "bar_contur_group", "", "", "", "", ""),
    ("1", "bar_contur", "0", "", "", "2", ""),
    ("1", "bar_polygon_corners", "5", "3", "15", "", ""),
    (
        "1",
        "bar_cross_angle_top",
        "0",
        "0",
        "1.0471975511966",
        "",
        "",
    ),
    ("1", "bar_distance_mesh", "0", "-1", "1", "", ""),
    ("1", "bar_part_width", "1", "0.1", "10", "", ""),
    ("1", "bar_platform_width", "2", "0.1", "10", "", ""),
    ("1", "bar_breakpoint_group", "", "", "", "", ""),
    ("1", "bar_breakpoint", "0", "", "", "2", ""),
    ("1", "bar_breakpoint_width", "0.5", "0.01", "10", "", ""),
    ("1", "bar_breakpoint_width_end", "1", "0.01", "10", "", ""),
    (
        "1",
        "bar_breakpoint_height",
        "0.300000011920929",
        "0.01",
        "10",
        "",
        "",
    ),
    ("1", "bar_breakpoint_distance", "0.5", "0.01", "20", "", ""),
    (
        "1",
        "bar_breakpoint_height_end",
        "0.5",
        "0.01",
        "20",
        "",
        "",
    ),
    ("1", "bar_right_angle", "0", "", "", "2", ""),
    ("1", "bar_distance_right_angle", "1", "0.1", "20", "", ""),
    ("1", "bar_smooth_distance", "1", "0.5", "100", "", ""),
    ("1", "bar_pad_group", "", "", "", "", ""),
    ("1", "bar_pad", "0", "", "", "2", ""),
    ("1", "bar_pad_width", "3", "0.1", "100", "", ""),
    ("1", "bar_pad_height", "1.5", "0.1", "100", "", ""),
];

/// Entity types the factory defines: 1 bar, 2 polyline, 4 volume, 5 mesh and 6 base plate
/// (the last two have no options). Lengths in the factory tables are millimetres; entity
/// angles are radians.
pub const ENTITY_TYPES: [u32; 5] = [1, 2, 4, 5, 6];

fn row(r: &Row) -> FactoryOption {
    FactoryOption {
        entity_type: r.0.parse().unwrap_or(0),
        name: r.1,
        default: r.2,
        min: r.3,
        max: r.4,
        choices: r.5.parse().unwrap_or(0),
        hidden: r.6 == "h",
    }
}

/// The factory options of an entity type, in definition order.
#[must_use]
pub fn factory_options(entity_type: u32) -> Vec<FactoryOption> {
    FACTORY_ROWS
        .iter()
        .map(row)
        .filter(|o| o.entity_type == entity_type)
        .collect()
}

/// One factory option by entity type and id.
#[must_use]
pub fn factory_option(entity_type: u32, name: &str) -> Option<FactoryOption> {
    factory_options(entity_type)
        .into_iter()
        .find(|o| o.name == name)
}

impl FactoryOption {
    /// True for a group heading (no value).
    #[must_use]
    pub fn is_group(&self) -> bool {
        self.name.ends_with("_group") && self.default.is_empty()
    }

    /// The default as a number (`None` for groups and vectors).
    #[must_use]
    pub fn default_number(&self) -> Option<f64> {
        self.default.parse().ok()
    }

    /// The default as a vector (`x|y|z`).
    #[must_use]
    pub fn default_vector(&self) -> Option<[f64; 3]> {
        let v: Vec<f64> = self
            .default
            .split('|')
            .filter_map(|s| s.parse().ok())
            .collect();
        (v.len() == 3 && self.default.contains('|')).then(|| [v[0], v[1], v[2]])
    }

    /// Checks a value against the option's range (an unbounded side always passes).
    #[must_use]
    pub fn accepts(&self, value: f64) -> bool {
        let lo = self.min.parse::<f64>().map_or(true, |m| value >= m);
        let hi = self.max.parse::<f64>().map_or(true, |m| value <= m);
        lo && hi
    }
}

const ACTION_ROWS: &[(u32, &[&str])] = &[
    (
        0,
        &[
            "action_description",
            "cluster_group",
            "cluster_min_area",
            "cluster_max_area",
            "cluster_critical_angle",
            "cluster_noncritical_angle",
            "cluster_type",
            "cluster_duplicate",
            "cluster_respect_next",
            "cluster_next_distance",
            "cluster_inner_outer",
            "cluster_min_to_part",
            "cluster_max_to_part",
            "cluster_min_z_value",
            "cluster_max_z_value",
            "cluster_facegroup_aware",
            "cluster_min_wall_distance",
            "cluster_facegroup",
            "cluster_facegroup_restrict",
            "cluster_facegroup_avoid",
            "cluster_nomral_rotation",
            "cluster_nomral_rotation_x",
            "cluster_nomral_rotation_z",
            "area_anchor_accuracy",
            "area_contur_offset_concave",
            "area_contur_offset_convex",
            "area_project_group",
            "area_project",
            "area_project_angle",
            "area_project_height",
            "area_anchor_distance",
            "area_minimum_cluster_width",
        ],
    ),
    (
        1,
        &[
            "action_description",
            "edge_min_lenght",
            "edge_max_lenght",
            "edge_max_curvature",
            "edge_max_edge_angle",
            "edge_anchor_curvature",
            "edge_anchor_distance",
            "edge_contur_offset",
            "edge_start_end_offset",
            "edge_lower_face_angle",
            "edge_multible_lines",
            "edge_multible_distance",
            "edge_mode",
            "edge_mode_group",
            "edge_fuzzy_gaps",
            "edge_fuzzy_smoothing",
            "edge_fuzzy_window",
        ],
    ),
    (
        2,
        &[
            "action_description",
            "cluster_group",
            "cluster_min_area",
            "cluster_max_area",
            "cluster_critical_angle",
            "cluster_noncritical_angle",
            "cluster_type",
            "cluster_duplicate",
            "cluster_respect_next",
            "cluster_next_distance",
            "cluster_inner_outer",
            "cluster_min_to_part",
            "cluster_max_to_part",
            "cluster_min_z_value",
            "cluster_max_z_value",
            "cluster_facegroup_aware",
            "cluster_min_wall_distance",
            "cluster_facegroup",
            "cluster_facegroup_restrict",
            "cluster_facegroup_avoid",
            "cluster_nomral_rotation",
            "cluster_nomral_rotation_x",
            "cluster_nomral_rotation_z",
            "bar_area_anchor_distance",
            "bar_area_anchor_alignment",
            "bar_area_offset_concave",
            "bar_area_offset_convex",
            "bar_area_bouquet_group",
            "bar_area_create_bouquet",
            "bar_area_bouquet_size",
            "bar_area_bouquet_height",
            "bar_area_bouquet_recursion",
            "bar_area_bouquet_type",
            "bar_area_project_group",
            "bar_area_project",
            "bar_area_project_angle",
            "bar_area_root_count",
            "bar_area_root_structure",
            "bar_area_root_height",
            "bar_area_root_diameter",
            "bar_area_max_bar_height",
            "bar_area_project_normal_ratio",
            "bar_area_add_skeleton",
            "bar_area_add_skeleton_group",
            "bar_area_skeleton_offset",
            "bar_area_z_range_group",
            "bar_area_min_z",
            "bar_area_max_z",
            "bar_area_connection_root",
            "bar_area_add_downpoints",
            "bar_area_add_corners",
            "bar_area_add_edges",
            "bar_area_area_raster_group",
            "bar_area_area_alignment",
            "bar_area_add_area_raster",
            "bar_area_max_bar_gradient",
            "bar_area_snap_to_intersect_wall",
            "x_branch_group",
            "x_branch_brace",
            "x_branch_strategy",
            "x_branch_bar_count",
            "x_branch_max_on_bar",
            "x_branch_angle",
            "x_branch_cluster_taper",
            "x_branch_junction_tangency",
            "x_branch_pad",
            "x_branch_pad_height",
            "x_branch_pad_offset",
            "x_branch_pad_tapering",
            "x_branch_pad_group",
            "bar_area_area_rotation",
        ],
    ),
    (
        4,
        &[
            "action_description",
            "cluster_group",
            "cluster_min_area",
            "cluster_max_area",
            "cluster_critical_angle",
            "cluster_noncritical_angle",
            "cluster_type",
            "cluster_duplicate",
            "cluster_respect_next",
            "cluster_next_distance",
            "cluster_inner_outer",
            "cluster_min_to_part",
            "cluster_max_to_part",
            "cluster_min_z_value",
            "cluster_max_z_value",
            "cluster_facegroup_aware",
            "cluster_min_wall_distance",
            "cluster_facegroup",
            "cluster_facegroup_restrict",
            "cluster_facegroup_avoid",
            "cluster_nomral_rotation",
            "cluster_nomral_rotation_x",
            "cluster_nomral_rotation_z",
            "polyline_area_anchor_distance",
            "polyline_area_hatch_distance",
            "polyline_area_z_rotation",
            "polyline_area_wave_amplitude",
            "polyline_area_offset",
        ],
    ),
    (
        3,
        &[
            "action_description",
            "cluster_group",
            "cluster_min_area",
            "cluster_max_area",
            "cluster_critical_angle",
            "cluster_noncritical_angle",
            "cluster_type",
            "cluster_duplicate",
            "cluster_respect_next",
            "cluster_next_distance",
            "cluster_inner_outer",
            "cluster_min_to_part",
            "cluster_max_to_part",
            "cluster_min_z_value",
            "cluster_max_z_value",
            "cluster_facegroup_aware",
            "cluster_min_wall_distance",
            "cluster_facegroup",
            "cluster_facegroup_restrict",
            "cluster_facegroup_avoid",
            "cluster_nomral_rotation",
            "cluster_nomral_rotation_x",
            "cluster_nomral_rotation_z",
            "area_anchor_distance",
            "down_points_type",
        ],
    ),
    (
        5,
        &[
            "action_description",
            "polylineforvolume_minimal_length",
            "polylineforvolume_maximal_length",
            "polylineforvolume_border",
            "polylineforvolume_contour",
        ],
    ),
    (
        6,
        &[
            "action_description",
            "cluster_group",
            "cluster_min_area",
            "cluster_max_area",
            "cluster_critical_angle",
            "cluster_noncritical_angle",
            "cluster_type",
            "cluster_duplicate",
            "cluster_respect_next",
            "cluster_next_distance",
            "cluster_inner_outer",
            "cluster_min_to_part",
            "cluster_max_to_part",
            "cluster_min_z_value",
            "cluster_max_z_value",
            "cluster_facegroup_aware",
            "cluster_min_wall_distance",
            "cluster_facegroup",
            "cluster_facegroup_restrict",
            "cluster_facegroup_avoid",
            "cluster_nomral_rotation",
            "cluster_nomral_rotation_x",
            "cluster_nomral_rotation_z",
            "polyline_skeleton_anchor_distance",
            "polyline_skeleton_min_lenght",
            "polyline_skeleton_offset",
            "polyline_skeleton_contur_offset_concave",
            "polyline_skeleton_contur_offset_convex",
        ],
    ),
    (
        7,
        &[
            "action_description",
            "cluster_group",
            "cluster_min_area",
            "cluster_max_area",
            "cluster_critical_angle",
            "cluster_noncritical_angle",
            "cluster_type",
            "cluster_duplicate",
            "cluster_respect_next",
            "cluster_next_distance",
            "cluster_inner_outer",
            "cluster_min_to_part",
            "cluster_max_to_part",
            "cluster_min_z_value",
            "cluster_max_z_value",
            "cluster_facegroup_aware",
            "cluster_min_wall_distance",
            "cluster_facegroup",
            "cluster_facegroup_restrict",
            "cluster_facegroup_avoid",
            "cluster_nomral_rotation",
            "cluster_nomral_rotation_x",
            "cluster_nomral_rotation_z",
            "polyline_contour_anchor_distance",
            "polyline_contour_offset_convex",
            "polyline_contour_offset_concave",
            "polyline_contour_accuracy",
            "polyline_contour_around_existing",
            "polyline_contour_type",
        ],
    ),
    (
        9,
        &[
            "action_description",
            "action_color",
            "modify_values",
            "modify_zrange_use",
            "modify_zrange_group",
            "modify_above_z",
            "modify_below_z",
            "modify_type",
            "modify_z_range",
            "modify_height_use",
            "modify_height_group",
            "modify_min_height",
            "modify_max_height",
            "modify_volume_use",
            "modify_volume_group",
            "modify_min_volume",
            "modify_max_volume",
            "modify_connections",
            "modify_use_position",
            "modify_position",
            "modify_interlock_group",
            "modify_interlock",
            "modify_interlock_accuracy",
            "modify_interlock_clearance",
        ],
    ),
    (
        10,
        &[
            "baseplate_offset",
            "baseplate_height",
            "baseplate_fill_innercontour",
            "baseplate_pattern",
            "baseplate_pattern_pall",
            "baseplate_pattern_size",
            "baseplate_taper_angle",
            "baseplate_perimeter_thickness",
            "baseplate_corner_count",
            "baseplate_bounding_shape",
            "baseplate_offset_inner",
            "baseplate_offset_type",
            "baseplate_respect_solid",
        ],
    ),
    (
        11,
        &[
            "action_description",
            "bar_al_cell_width",
            "bar_al_cell_height",
            "bar_al_adaptive_step_count",
            "bar_al_part_distance",
            "cluster_group",
            "cluster_min_area",
            "cluster_max_area",
            "cluster_critical_angle",
            "cluster_noncritical_angle",
            "cluster_type",
            "cluster_duplicate",
            "cluster_respect_next",
            "cluster_next_distance",
            "cluster_inner_outer",
            "cluster_min_to_part",
            "cluster_max_to_part",
            "cluster_min_z_value",
            "cluster_max_z_value",
            "cluster_facegroup_aware",
            "cluster_min_wall_distance",
            "cluster_facegroup",
            "cluster_facegroup_restrict",
            "cluster_facegroup_avoid",
            "cluster_nomral_rotation",
            "cluster_nomral_rotation_x",
            "cluster_nomral_rotation_z",
            "bar_area_anchor_distance",
            "bar_area_anchor_alignment",
            "bar_area_offset_concave",
            "bar_area_offset_convex",
            "bar_al_around_part",
            "bar_al_down_point",
            "bar_al_down_edges_group",
            "bar_al_down_edges",
            "bar_al_down_edge_max_angle",
            "bar_al_down_edge_lower_face_angle",
            "bar_al_limit_by_platform",
            "bar_area_add_skeleton",
            "bar_area_add_skeleton_group",
            "bar_area_skeleton_offset",
            "bar_al_ensure_gab_to_lattice",
            "bar_area_z_range_group",
            "bar_area_min_z",
            "bar_area_max_z",
            "bar_area_connection_root",
            "bar_area_add_downpoints",
            "bar_area_add_corners",
            "bar_area_add_edges",
            "bar_area_area_raster_group",
            "bar_area_area_alignment",
            "bar_area_add_area_raster",
            "bar_al_latticing",
            "bar_al_on_upskin",
            "bar_al_bp_group",
            "bar_al_bp",
            "bar_al_bp_count",
            "bar_area_area_rotation",
        ],
    ),
    (
        12,
        &[
            "action_description",
            "action_color",
            "modify_values",
            "modify_zrange_use",
            "modify_zrange_group",
            "modify_above_z",
            "modify_below_z",
            "modify_type",
            "modify_z_range",
            "modify_height_use",
            "modify_height_group",
            "modify_min_height",
            "modify_max_height",
            "modify_volume_use",
            "modify_volume_group",
            "modify_min_volume",
            "modify_max_volume",
            "modify_connections",
            "modify_use_position",
            "modify_position",
            "modify_interlock_group",
            "modify_interlock",
            "modify_interlock_accuracy",
            "modify_interlock_clearance",
        ],
    ),
    (
        13,
        &[
            "action_description",
            "action_color",
            "edge_min_lenght",
            "edge_max_lenght",
            "edge_max_edge_angle",
            "edge_anchor_distance",
            "edge_contur_offset",
            "edge_start_end_offset",
            "edge_lower_face_angle",
            "bar_on_edge_z_range_group",
            "bar_on_edge_min_z",
            "bar_on_edge_max_z",
            "x_branch_group",
            "x_branch_brace",
            "x_branch_strategy",
            "x_branch_bar_count",
            "x_branch_max_on_bar",
            "x_branch_angle",
            "x_branch_cluster_taper",
            "x_branch_junction_tangency",
            "x_branch_pad_group",
            "x_branch_pad",
            "x_branch_pad_height",
            "x_branch_pad_offset",
            "x_branch_pad_tapering",
            "edge_mode",
            "edge_mode_group",
            "edge_fuzzy_gaps",
            "edge_fuzzy_smoothing",
            "edge_fuzzy_window",
        ],
    ),
    (
        14,
        &[
            "action_description",
            "setter_offset",
            "setter_height",
            "setter_tolerance",
            "setter_fill_innercontour",
            "setter_pattern",
            "setter_pattern_pall",
            "setter_pattern_size",
            "setter_taper_angle",
            "setter_gap",
            "setter_overhang",
            "group_baseplate",
            "setter_perimeter_thickness",
            "setter_corner_count",
            "setter_bounding_shape",
            "setter_tilt_x",
            "setter_tilt_z",
            "setter_bottom_thickness",
            "setter_offset_inner",
        ],
    ),
    (
        15,
        &[
            "action_description",
            "action_color",
            "softjaw_height",
            "softjaw_width",
            "softjaw_length",
            "softjaw_overlap",
            "softjaw_gap",
            "softjaw_tolerance",
            "softjaw_direction",
            "softjaw_offset_x",
            "softjaw_offset_y",
            "softjaw_angle_z",
            "softjaw_direction_group",
        ],
    ),
];

/// Ids of the default support actions (8 is not defined).
#[must_use]
pub fn action_ids() -> Vec<u32> {
    let mut v: Vec<u32> = ACTION_ROWS.iter().map(|r| r.0).collect();
    v.sort_unstable();
    v
}

/// Option ids of a default support action in order, or `None` for an undefined id.
#[must_use]
pub fn action_options(id: u32) -> Option<&'static [&'static str]> {
    ACTION_ROWS.iter().find(|r| r.0 == id).map(|r| r.1)
}

/// A triangle mesh (cm).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mesh {
    /// Vertices.
    pub nodes: Vec<Point3>,
    /// Triangles as vertex indices (counter-clockwise seen from outside).
    pub faces: Vec<[usize; 3]>,
}

fn sub(a: Point3, b: Point3) -> [f64; 3] {
    [a.x - b.x, a.y - b.y, a.z - b.z]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

impl Mesh {
    pub(super) fn tri(&self, f: usize) -> [Point3; 3] {
        let t = self.faces[f];
        [self.nodes[t[0]], self.nodes[t[1]], self.nodes[t[2]]]
    }

    /// Area-weighted normal (length = twice the area).
    pub(super) fn raw_normal(&self, f: usize) -> [f64; 3] {
        let [a, b, c] = self.tri(f);
        cross(sub(b, a), sub(c, a))
    }

    /// Surface area and enclosed volume (divergence theorem; positive for outward faces).
    #[must_use]
    pub fn area_and_volume(&self) -> (f64, f64) {
        let mut area = 0.0;
        let mut vol = 0.0;
        for f in 0..self.faces.len() {
            let n = self.raw_normal(f);
            area += 0.5 * (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            let [a, b, c] = self.tri(f);
            vol += (a.x * (b.y * c.z - b.z * c.y) - a.y * (b.x * c.z - b.z * c.x)
                + a.z * (b.x * c.y - b.y * c.x))
                / 6.0;
        }
        (area, vol)
    }

    /// Highest surface point below `(x, y, z)` (ray straight down), if any.
    pub(super) fn hit_below(&self, x: f64, y: f64, z: f64, skip: usize) -> Option<f64> {
        let mut best: Option<f64> = None;
        for f in 0..self.faces.len() {
            if f == skip {
                continue;
            }
            let [a, b, c] = self.tri(f);
            let d = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
            if d.abs() < 1e-15 {
                continue;
            }
            let l1 = ((b.y - c.y) * (x - c.x) + (c.x - b.x) * (y - c.y)) / d;
            let l2 = ((c.y - a.y) * (x - c.x) + (a.x - c.x) * (y - c.y)) / d;
            let l3 = 1.0 - l1 - l2;
            if l1 < -1e-12 || l2 < -1e-12 || l3 < -1e-12 {
                continue;
            }
            let hz = l1 * a.z + l2 * b.z + l3 * c.z;
            if hz < z - 1e-9 && best.is_none_or(|bz| hz > bz) {
                best = Some(hz);
            }
        }
        best
    }
}

/// Settings of the overhang bar-support generator (cm and radians).
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct BarSupportSettings {
    /// Faces whose outward normal is within this angle of straight down need support.
    pub critical_angle: f64,
    /// Grid spacing of the bar anchors.
    pub anchor_distance: f64,
    /// Bar diameter at the part.
    pub part_width: f64,
    /// Bar diameter at the platform.
    pub platform_width: f64,
    /// Platform height.
    pub platform_z: f64,
    /// Overhangs lower than this above the platform are not supported.
    pub min_height: f64,
}

/// Default critical angle of the cluster options (30°; action options are in degrees).
pub const DEFAULT_CRITICAL_ANGLE_DEG: f64 = 30.0;
/// Default bar anchor distance of the bar-area action (4 mm).
pub const DEFAULT_BAR_ANCHOR_DISTANCE_MM: f64 = 4.0;

impl Default for BarSupportSettings {
    /// Bar widths from the factory defaults (1 mm at the part, 2 mm at the platform), the
    /// cluster critical angle (30°) and the bar-area anchor distance (4 mm).
    fn default() -> Self {
        BarSupportSettings {
            critical_angle: DEFAULT_CRITICAL_ANGLE_DEG.to_radians(),
            anchor_distance: DEFAULT_BAR_ANCHOR_DISTANCE_MM / 10.0,
            part_width: 0.1,
            platform_width: 0.2,
            platform_z: 0.0,
            min_height: 1e-4,
        }
    }
}

/// A bar support: a cone frustum from `top` (on the part) down to `bottom` (platform or a
/// lower part surface).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bar {
    /// Anchor on the overhang.
    pub top: Point3,
    /// Foot.
    pub bottom: Point3,
    /// Diameter at the top.
    pub top_width: f64,
    /// Diameter at the foot.
    pub bottom_width: f64,
    /// True when the foot stands on the platform.
    pub on_platform: bool,
}

impl Bar {
    /// Frustum volume.
    #[must_use]
    pub fn volume(&self) -> f64 {
        let h = self.top.z - self.bottom.z;
        let (r1, r2) = (self.top_width / 2.0, self.bottom_width / 2.0);
        std::f64::consts::PI * h * (r1 * r1 + r1 * r2 + r2 * r2) / 3.0
    }
}

/// Faces that need support: the outward normal points down, tilted from straight
/// vertical-down within `critical_angle`, i.e. a downward component of at least
/// `cos(critical_angle)`.
#[must_use]
pub fn overhang_faces(mesh: &Mesh, critical_angle: f64) -> Vec<usize> {
    (0..mesh.faces.len())
        .filter(|&f| {
            let n = mesh.raw_normal(f);
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            len > 0.0 && -n[2] / len >= critical_angle.cos() - 1e-12
        })
        .collect()
}

/// Places bars on a grid over the overhang faces; each bar drops to the nearest surface
/// below or to the platform. Bars shorter than `min_height` are dropped.
#[must_use]
pub fn generate_bar_supports(mesh: &Mesh, s: &BarSupportSettings) -> Vec<Bar> {
    bars_on_faces(mesh, s, &overhang_faces(mesh, s.critical_angle))
}

pub(super) fn bars_on_faces(mesh: &Mesh, s: &BarSupportSettings, faces: &[usize]) -> Vec<Bar> {
    let mut bars = Vec::new();
    let step = s.anchor_distance;
    if step <= 0.0 {
        return bars;
    }
    let mut seen = std::collections::HashSet::new();
    for &f in faces {
        let [a, b, c] = mesh.tri(f);
        let (x0, x1) = (a.x.min(b.x).min(c.x), a.x.max(b.x).max(c.x));
        let (y0, y1) = (a.y.min(b.y).min(c.y), a.y.max(b.y).max(c.y));
        let d = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
        if d.abs() < 1e-15 {
            continue;
        }
        // One global grid; an anchor on an edge shared by two faces is kept once.
        let mut ix = (x0 / step - 1e-9).ceil() as i64;
        while (ix as f64) * step < x1 + 1e-12 {
            let gx = ix as f64 * step;
            let mut iy = (y0 / step - 1e-9).ceil() as i64;
            while (iy as f64) * step < y1 + 1e-12 {
                let gy = iy as f64 * step;
                let l1 = ((b.y - c.y) * (gx - c.x) + (c.x - b.x) * (gy - c.y)) / d;
                let l2 = ((c.y - a.y) * (gx - c.x) + (a.x - c.x) * (gy - c.y)) / d;
                let l3 = 1.0 - l1 - l2;
                let z = l1 * a.z + l2 * b.z + l3 * c.z;
                let inside = l1 > -1e-9 && l2 > -1e-9 && l3 > -1e-9;
                if inside && seen.insert((ix, iy, (z * 1e6).round() as i64)) {
                    let (fz, on_platform) = match mesh.hit_below(gx, gy, z, f) {
                        Some(hz) if hz > s.platform_z => (hz, false),
                        _ => (s.platform_z, true),
                    };
                    if z - fz >= s.min_height {
                        bars.push(Bar {
                            top: Point3::new(gx, gy, z),
                            bottom: Point3::new(gx, gy, fz),
                            top_width: s.part_width,
                            bottom_width: if on_platform {
                                s.platform_width
                            } else {
                                s.part_width
                            },
                            on_platform,
                        });
                    }
                }
                iy += 1;
            }
            ix += 1;
        }
    }
    bars
}

/// Total volume of a set of bars (solid supports count as volume only).
#[must_use]
pub fn bars_volume(bars: &[Bar]) -> f64 {
    bars.iter().map(Bar::volume).sum()
}

/// Support volume and area of a support mesh: the mesh is split into connected shells; a
/// closed shell with positive volume adds its volume, any other shell (open, or with zero or
/// negative volume) adds its triangle area. So the area measures sheet-like supports such as
/// walls.
#[must_use]
pub fn mesh_support_volume_and_area(mesh: &Mesh) -> (f64, f64) {
    use std::collections::HashMap;
    let n = mesh.faces.len();
    // Union faces that share a vertex.
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    let mut owner: HashMap<usize, usize> = HashMap::new();
    for (f, tri) in mesh.faces.iter().enumerate() {
        for &v in tri {
            if let Some(&g) = owner.get(&v) {
                let (a, b) = (find(&mut parent, f), find(&mut parent, g));
                parent[a] = b;
            } else {
                owner.insert(v, f);
            }
        }
    }
    let mut shells: HashMap<usize, Vec<usize>> = HashMap::new();
    for f in 0..n {
        let root = find(&mut parent, f);
        shells.entry(root).or_default().push(f);
    }
    let (mut volume, mut area) = (0.0, 0.0);
    for faces in shells.values() {
        let shell = Mesh {
            nodes: mesh.nodes.clone(),
            faces: faces.iter().map(|&f| mesh.faces[f]).collect(),
        };
        let mut edges: HashMap<(usize, usize), u32> = HashMap::new();
        for t in &shell.faces {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *edges.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        let closed = edges.values().all(|&c| c == 2);
        let (a, v) = shell.area_and_volume();
        if closed && v > 0.0 {
            volume += v;
        } else {
            area += a;
        }
    }
    (volume, area)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn factory_tables() {
        assert_eq!(factory_options(1).len(), 21);
        assert_eq!(factory_options(2).len(), 41);
        assert_eq!(factory_options(4).len(), 58);
        assert!(factory_options(5).is_empty() && factory_options(6).is_empty());
        let w = factory_option(1, "bar_part_width").unwrap();
        assert_eq!(w.default_number(), Some(1.0));
        assert!(w.accepts(0.1) && w.accepts(10.0) && !w.accepts(10.5));
        let p = factory_option(2, "polyline_angled_point").unwrap();
        assert!(p.hidden);
        assert_eq!(p.default_vector(), Some([0.0, 0.0, -1.0]));
        assert!(factory_option(1, "bar_pad_group").unwrap().is_group());
        assert_eq!(factory_option(2, "polyline_type").unwrap().choices, 3);
        assert!(
            factory_option(4, "volume_distance_top")
                .unwrap()
                .accepts(-1e9)
        );
    }

    #[test]
    fn action_tables() {
        let ids = action_ids();
        assert_eq!(ids, vec![0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 11, 12, 13, 14, 15]);
        assert!(action_options(8).is_none());
        assert_eq!(action_options(10).unwrap()[0], "baseplate_offset");
        assert_eq!(action_options(9), action_options(12));
    }

    /// A unit cube from z0 to z0 + 1 with outward faces.
    fn cube(z0: f64, size: f64, x0: f64) -> Mesh {
        let mut nodes = Vec::new();
        for i in 0..8 {
            nodes.push(Point3::new(
                x0 + if i & 1 != 0 { size } else { 0.0 },
                if i & 2 != 0 { size } else { 0.0 },
                z0 + if i & 4 != 0 { size } else { 0.0 },
            ));
        }
        let faces = vec![
            [0, 2, 1],
            [1, 2, 3], // bottom (normal -z)
            [4, 5, 6],
            [5, 7, 6], // top
            [0, 1, 4],
            [1, 5, 4], // y = 0
            [2, 6, 3],
            [3, 6, 7], // y = size
            [0, 4, 2],
            [2, 4, 6], // x = 0
            [1, 3, 5],
            [3, 7, 5], // x = size
        ];
        Mesh { nodes, faces }
    }

    #[test]
    fn cube_area_volume_and_overhang() {
        let m = cube(1.0, 1.0, 0.0);
        let (a, v) = m.area_and_volume();
        assert!((a - 6.0).abs() < 1e-12 && (v - 1.0).abs() < 1e-12);
        assert_eq!(overhang_faces(&m, std::f64::consts::FRAC_PI_4), vec![0, 1]);
    }

    #[test]
    fn floating_cube_gets_a_bar_grid() {
        let m = cube(1.0, 1.0, 0.0);
        let s = BarSupportSettings {
            anchor_distance: 0.5,
            ..BarSupportSettings::default()
        };
        let bars = generate_bar_supports(&m, &s);
        // Grid 0, 0.5, 1 in x and y: 9 anchors, each kept once.
        assert_eq!(bars.len(), 9);
        assert!(
            bars.iter()
                .all(|b| b.on_platform && b.top.z == 1.0 && b.bottom.z == 0.0)
        );
        let one = std::f64::consts::PI * (0.0025 + 0.005 + 0.01) / 3.0;
        assert!((bars_volume(&bars) - 9.0 * one).abs() < 1e-12);
        // A cube resting on the platform needs nothing.
        assert!(generate_bar_supports(&cube(0.0, 1.0, 0.0), &s).is_empty());
    }

    #[test]
    fn shells_count_as_volume_or_area() {
        // A closed cube and an open square sheet in one mesh.
        let mut m = cube(0.0, 1.0, 0.0);
        let off = m.nodes.len();
        for p in [
            [5.0, 0.0, 0.0],
            [7.0, 0.0, 0.0],
            [7.0, 2.0, 0.0],
            [5.0, 2.0, 0.0],
        ] {
            m.nodes.push(Point3::new(p[0], p[1], p[2]));
        }
        m.faces.push([off, off + 1, off + 2]);
        m.faces.push([off, off + 2, off + 3]);
        let (v, a) = mesh_support_volume_and_area(&m);
        assert!((v - 1.0).abs() < 1e-12);
        assert!((a - 4.0).abs() < 1e-12);
        // An inside-out cube has negative volume and counts as area.
        let mut inv = cube(0.0, 1.0, 0.0);
        inv.faces.iter_mut().for_each(|f| f.swap(1, 2));
        assert_eq!(mesh_support_volume_and_area(&inv), (0.0, 6.0));
    }

    #[test]
    fn default_settings_follow_the_factory() {
        let s = BarSupportSettings::default();
        assert!((s.critical_angle - 30f64.to_radians()).abs() < 1e-15);
        assert_eq!(s.anchor_distance, 0.4);
    }

    #[test]
    fn bars_stop_on_lower_surfaces() {
        let mut m = cube(3.0, 1.0, 0.0);
        let low = cube(0.0, 2.0, -0.5);
        let off = m.nodes.len();
        m.nodes.extend(low.nodes);
        m.faces.extend(
            low.faces
                .iter()
                .map(|f| [f[0] + off, f[1] + off, f[2] + off]),
        );
        let s = BarSupportSettings {
            anchor_distance: 0.5,
            ..BarSupportSettings::default()
        };
        let bars = generate_bar_supports(&m, &s);
        assert_eq!(bars.len(), 9);
        assert!(
            bars.iter()
                .all(|b| !b.on_platform && b.bottom.z == 2.0 && b.bottom_width == 0.1)
        );
    }
}
