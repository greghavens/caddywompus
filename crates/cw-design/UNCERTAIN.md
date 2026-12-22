# cw-design: open questions

Each item records a behaviour the specifications (design-structure.md §§1-6, 20, 22, 25;
units-expressions-solvers-recompute.md §10) leave open or that this crate had to choose. The
crate implements the choice stated here, and an ignored test in `tests/uncertain.rs` pins it
(`#[ignore = "needs differential confirmation"]`). A differential run against the reference
application settles each item; the pin is then either un-ignored or corrected.

Run the pins with `cargo test -p cw-design --test uncertain -- --ignored`.

| Id | Question | Current choice | Pin |
|---|---|---|---|
| U-DES-1 | Unit system of a new design under out-of-box preferences | Millimeter-gram | `u_des_1_new_design_units_are_millimeter_gram` |
| U-DES-2 | Intent of a new design under out-of-box preferences | Hybrid | `u_des_2_new_design_intent_is_hybrid` |
| U-DES-3 | Where an entry created while the timeline is rolled back lands, and where the marker goes | At the marker; the marker moves past it, so the new entry is live and later entries stay rolled back. The feature layer's marker is kept before the first rolled-back feature | `u_des_3_insertion_while_rolled_back_is_live_and_advances_the_marker` |
| U-DES-4 | Whether marker moves are undo steps | Yes, one step per move ("roll timeline") | `u_des_4_marker_moves_are_undo_steps` |
| U-DES-5 | Default name of a timeline group | `Group<n>` from a per-design counter that never reuses a number | `u_des_5_group_names_count_up_and_are_not_reused` |
| U-DES-6 | Group membership and the marker after a reorder | An entry moved outside its group's span leaves the group; the marker stays before the same entry | `u_des_6_reorder_out_of_a_group_leaves_it_and_the_marker_stays_with_its_entry` |
| U-DES-7 | `TimelineObject.deleteObject` on an entry other entries consume | Returns false without recording an error (as for snapshots, groups and hidden group children) | `u_des_7_delete_object_with_dependents_is_false_without_error` |
| U-DES-8 | `movetoNextStep` at the end, `moveToPreviousStep` at the beginning | False without an error | `u_des_8_stepping_past_either_end_is_false_without_error` |
| U-DES-9 | `rollTo` on an entry hidden in a collapsed group | Code 3 | `u_des_9_roll_to_a_hidden_group_child_is_code_3` |
| U-DES-10 | `UserParameters.add` with a string value and empty units | The string is standardized with the default distance unit (literal reading of §6.3), so a bare number becomes a length and the unitless parameter refuses it (code 3); `"true"` still works | `u_des_10_a_string_user_parameter_with_empty_units_reads_bare_numbers_as_lengths` |
| U-DES-11 | Parameters of features in a direct design | Not listed as model parameters; their names still consume counter numbers | `u_des_11_direct_design_features_have_no_model_parameters` |
| U-DES-12 | The parameter counter across a design-type switch | Kept: the new root component's counter is advanced to the design's high-water mark | `u_des_12_the_parameter_counter_survives_a_type_switch` |
| U-DES-13 | Which feature classes the built-in compute reports a body for | Base feature, box, cylinder, sphere, torus, coil, extrude, revolve, sweep, loft, pipe, form | `u_des_13_body_creating_classes` |
| U-DES-14 | Status of an entry whose parameter has no finite value | Error health with the identifier `PARAMETER_VALUE_NOT_FINITE` | `u_des_14_a_non_finite_parameter_reports_its_own_error_identifier` |
| U-DES-15 | Role and unit of a sketch dimension's model parameter | Role `SketchDimension`, the design's length unit, created by the sketch | `u_des_15_sketch_dimensions_are_length_model_parameters` |
| U-DES-16 | Names of new components and their occurrences | `Component<n>` and `Component<n>:1` | `u_des_16_new_components_are_numbered` |
| U-DES-17 | Default name of a position snapshot | `Snapshot<n>` | `u_des_17_snapshots_are_numbered` |
| U-DES-18 | Product preference defaults | As `ProductPreferences::default` (look-at-sketch on with the user camera, 3D sketching off, first component grounded) | `u_des_18_preference_defaults` |
| U-DES-19 | CSV import details: empty favourite field, references to a renamed row (DS-U15) | An empty favourite is false; a reference keeps the written name, so it resolves to the existing parameter, not the renamed row | `u_des_19_csv_details` |
| U-DES-20 | Order of the local events within one transaction | Change events in operation order, then the compute events, then the commit event | `u_des_20_change_events_come_before_compute_events` |
| U-REC-2 | Processing hooks of feature and non-feature nodes | The same pre-compute, compute and post-compute calls for every entry kind | `u_rec_2_non_feature_entries_use_the_same_compute_hooks` |
| U-REC-4 | Target discovery and the roll of the minimum compute | No roll: every edited live entry is computed in dependency order; rolled-back edited entries wait until the marker passes them | `u_rec_4_compute_minimum_does_not_roll_to_a_target` |
| DS-U12 | Reorder windows where dependencies end at either side of a group | The window is computed on timeline items; a collapsed group moves as one item, bounded by its members' outside suppliers and consumers | `ds_u12_reorder_windows_at_group_boundaries` |
| DS-U43 | `.f3d` layout of a design | Export writes a well-formed archive whose design segment holds one record naming a JSON blob part with the design's history; whether the reference application opens it is unknown | `ds_u43_f3d_export_layout` |
| U-DES-21 | Grouping entries that already belong to a group | The new group lists them, but they keep their first parent group | `overlapping_groups_keep_the_first_parent` |
| U-DES-22 | Collapsing a group while the marker sits between its members | The marker stays where it is; the position counts items wholly before it, so the group counts as rolled back while its first member stays live | `collapsing_with_the_marker_inside_a_group` |
| U-DES-23 | A dependency cycle during compute-all | Cycles are refused when a dependency is recorded (code 3) and by the parameter table (code 200), so compute-all never meets one; if it did it would fail with code 3 | `a_dependency_cycle_is_refused_when_recorded` |
| U-DES-24 | Whether object visibility and ground-plane changes are undo steps | No | `visibility_and_ground_plane_are_not_undo_steps` |
| U-DES-25 | Meaning of individual dependency bits | `0x0001` parameter edges, `0x0002` the default recorded entry dependency; other bits are carried as given | `dependency_bit_meanings` |
