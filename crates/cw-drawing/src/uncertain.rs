//! Open questions of the drawing specification and the behaviour this crate chose for them.
//!
//! Each item names the specification's open-question number where there is one, the
//! decision taken, and the pin in `tests/uncertain.rs` that records it. Pins are ignored
//! tests (`needs differential confirmation`): they pass against this implementation and are
//! to be confirmed or corrected by differential tests.
//!
//! | Item | Decision | Pin |
//! |---|---|---|
//! | U-15 sheet activation | A new sheet and a sheet copy become the active sheet. | `new_and_copied_sheets_become_active` |
//! | Copy names | A copy is named `<name> Copy`, then `<name> Copy (n)` counting up. | `copies_are_named_copy_then_counted` |
//! | U-27 last sheet | Deleting the only sheet leaves a blank `Sheet1`. | `deleting_the_last_sheet_leaves_a_blank_sheet` |
//! | Automatic scale | The sheet reach over the model diagonal, rounded and snapped down to an offered scale ([`crate::view::auto_scale`]). | `automatic_scale_snaps_down` |
//! | U-37 view scale | The scale getter reports the setting (0 when automatic); the drawn scale has its own getter. | `automatic_views_report_their_setting` |
//! | U-30 projected views | A projected view must lie outside its parent's extent; the side picks the direction. | `projected_views_must_lie_outside_the_parent` |
//! | Tangent edges | Shortened tangent edges lose 5 % of their length at each end. | `shortened_tangent_edges_lose_five_percent` |
//! | U-38 auto-dimension | Overall strategy: one width and one height dimension; the other strategies are described in [`crate::auto_dimension`]. | `overall_auto_dimension_gives_two_dimensions` |
//! | Tidy-up | Rows 9.525 mm apart, leaders at least 19.05 mm. | `tidy_up_spacing_constants` |
//! | Auto-break | 10 % per stretch, 25 % in total, shortened towards a square; gaps 6 mm. | `auto_break_constants` |
//! | U-50 DXF coverage | DXF export writes the active sheet only, and no raster images. | `dxf_export_writes_the_active_sheet` |
//! | U-49 images | Default size from the aspect bound (1.568 ISO, 1.498 ASME); the position is the lower-left corner. | `image_default_size_rule` |
//! | DWG | DWG output belongs to the translators layer; executing DWG options fails as not implemented (code 5). | `dwg_export_is_not_implemented_here` |
//! | U-12 omit keywords | Keywords are trimmed and matched case-insensitively as substrings of component names. | `omit_keywords_match_trimmed_substrings` |
//! | U-9 automatic layout | Order: main assembly (iso, orthogonal), sub-assemblies, parts, flat pattern; see [`crate::creation`]. | `automatic_part_drawing_has_three_views` |
//! | U-9 manual creation | Template views are the placeholders and are recomputed for the new design. | covered by the creation unit tests |
//! | Table anchors | Tables hang from their top-right corner, 10 mm in from the paper corner; configuration tables default to the paper origin. | `tables_hang_from_their_top_right_corner` |
//! | U-39, U-40 custom cells | Row and column counts exclude the header; writing outside the table fails, reading gives empty text. | `custom_cells_outside_the_table` |
//! | Revision rows | Updating keeps texts given empty; deleting outside the rows fails. | `revision_updates_keep_empty_fields` |
//! | U-58 symbol indices | An index resolves among datum identifiers only. | `symbol_indices_resolve_datum_identifiers` |
//! | Weld distance types | ASME layouts accept continuous and intermittent only. | `asme_weld_layouts_take_two_distance_types` |
//! | PDF selection | `Selected` exports the active sheet. | `selected_pdf_export_is_the_active_sheet` |
//! | U-53 file format | Drawings and templates are ZIP archives holding one JSON document. | `drawing_files_are_zip_archives` |
//! | Revision zones | The zone-update option is stored; there are no revision markers to take zones from. | `revision_zone_option_is_stored` |
//! | U-46 edge majority | The per-symbol majority flag is stored; how it combines with the document setting is not modelled. | none (no read-back API) |
//! | U-35 linear direction | A non-aligned linear dimension is horizontal or vertical by where its placement lies between the points ([`crate::dimension::linear_is_horizontal`]). | `linear_direction_follows_the_placement` |
//! | Title-block attributes | A batch stops at the first entry the block refuses and keeps the entries before it; reserved default blocks refuse every batch. | `reserved_title_blocks_refuse_attributes` |
//! | U-34 associativity | Dimensions and center marks refer to view curves and follow a design update. | `dimensions_follow_a_design_update` |
