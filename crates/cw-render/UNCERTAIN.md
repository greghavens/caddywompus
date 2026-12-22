# Unconfirmed behavior in cw-render

Each item below is a choice this crate makes where the parity spec leaves a behaviour open.
Every item has a test marked `#[ignore = "needs differential confirmation"]` that pins the
current choice and passes as written; a differential run against the reference application
either confirms it or tells us what to change. Section numbers are those of the animation,
arrange, render, custom graphics, image and PMI spec (§3 to §8, validations in §10).

## Whole crate

- **U-RND-MSG: failure messages.** Codes are the contract (2 internal, 3 bad call, 4 deleted,
  5 not implemented). Every message is written in our own words, and the last-error sink
  passes it through verbatim. Open: whether any caller depends on the exact wording.
  Test `error::tests::pin_message_wording_is_ours`.

## Animation (§3)

- **U-ANI-1: the default storyboard.** A new design has exactly one storyboard and no user
  interface attached. Test `pin_storyboard_collection_rules`.
- **U-ANI-2: recording mode.** The recording mode is read from and written to the root
  component's animation data. Test `pin_storyboard_collection_rules`.
- **U-ANI-6: storyboard names.** Default names come from a per-design counter ("Storyboard"
  plus n), and n is never reused. Test `pin_storyboard_collection_rules`.
- **U-ANI-8: deleting the active storyboard.** Its successor becomes active, or the new last
  one when it was last. Test `pin_storyboard_collection_rules`.
- **U-ANI-10: the playhead.** It is stored as given and not clamped to the storyboard length.
  Test `pin_storyboard_collection_rules`.
- **U-RND-ANI-END: storyboard length.** The end is the latest action end, and an empty
  storyboard ends at 0. Test `pin_storyboard_collection_rules`.
- **U-RND-ANI-INIT: a storyboard that is not clean.** It is seeded from the last storyboard's
  final state as scratch-zone actions over [−1, 0]. Test
  `pin_continuing_storyboard_and_reverse_payloads`.
- **U-ANI-9: reverse payloads.** Reversing negates a move and inverts a rotation. Test
  `pin_continuing_storyboard_and_reverse_payloads`.
- **U-ANI-13: actor order.** Actors are listed in the order of their first action. Test
  `pin_evaluation_rules`.
- **U-ANI-14: composition order.** The animation transform applies after the design
  transform (animation · original). Test `pin_evaluation_rules`.
- **U-ANI-16: overlapping moves.** Overlapping transform actions on one actor accumulate.
  Test `pin_evaluation_rules`.
- **U-ANI-20: visibility with a duration.** It takes effect at the action's end, with no
  fade. Test `pin_evaluation_rules`.
- **U-ANI-17: restoreHome.** For an occurrence with children, every restore action is retimed
  to one shared window [S, E]. Open: the leaf case, the value E starts from, and which action
  kinds the S lookup considers. Test `pin_restore_home_shared_window`.
- **U-ANI-23: sequential explode order.** Leaves with equal sort keys keep their input order.
  Test `explode::tests::pin_sequential_ties_keep_input_order`.
- **U-ANI-3: publishing video.** With a user interface, publishing does not require the
  Animation workspace to be active. Test `pin_publish_video_needs_no_animation_workspace`.

## Arrange (§4)

- **U-ARR-1: envelope and solver mismatch.** A 3D envelope on a 2D input, or the reverse, is
  refused by the setter rather than at compute. Test `pin_arrange_refusals`.
- **U-ARR-2: incomplete input.** Adding an input with no envelope or no component fails with
  code 3. Test `pin_arrange_refusals`.
- **U-ARR-3: global rotation type.** It is refused on both the input and the feature. Test
  `pin_arrange_refusals`.
- **U-ARR-4: envelope defaults.** The partial-arrange flag defaults to false. A 2D flip is a
  half turn about the envelope X axis. Test `pin_arrange_input_defaults`.
- **U-ARR-5: profiles that share a sketch.** A profile whose sketch holds other profiles is
  refused by the envelope setter. Test `pin_profile_envelope_rules`.
- **U-ARR-6: non-planar faces.** A face that is not planar is refused as a 2D envelope. Test
  `pin_arrange_refusals`.
- **U-ARR-7: duplicate occurrences.** The same occurrence added twice is refused. Test
  `pin_arrange_refusals`.
- **U-ARR-8: curved edges.** `setRotationUsingEdge` takes the edge's chord direction. Test
  `pin_edge_rotation_and_unused_mapping`.
- **U-ARR-9: component defaults.** Priority defaults to medium; the default clearances and
  spacings are as documented in `arrange::input`. Test `pin_arrange_input_defaults`.
- **U-ARR-10: the statistics report.** It records the area unit and per-envelope keys, uses
  a flat 3D layout, and has the number-format switch points of its JSON writer. Test
  `pin_arrange_statistics_shape`.
- **U-ARR-11: parameters.** Model parameters are created in a fixed allocation order. Test
  `pin_arrange_parameter_order_and_names`.
- **U-RND-ARR-NAME: names.** Default feature and result-envelope names come from counters.
  Test `pin_arrange_parameter_order_and_names`.
- **U-ARR-13 / U-ARR-16: packing engines.** The 3D box packer and the 2D sheet nester sit
  behind `BoxPackingEngine` and `SheetPackingEngine`. The local engines are deterministic
  greedy packers of our own, so their placements will not match the reference engines
  position for position. Test `pin_arrange_local_placements`.
- **U-ARR-19: result order.** Result occurrences are listed in component order. Test
  `pin_arrange_local_placements`.
- **U-ARR-14: the 3D region.** Frame width, spacing, placement clearance and ceiling clearance
  shape the usable region as documented in `arrange::solver`. Test
  `pin_edge_rotation_and_unused_mapping`.
- **U-ARR-17: parts without geometry.** A part with no usable bodies gives a warning and is
  listed in `unusedComponents`. Test `pin_edge_rotation_and_unused_mapping`.
- **U-ARR-18: value domains.** The global quantity must be at least 1, and the sheet quantity
  −1 or at least 1. Both are enforced when the feature is added or a parameter is edited. Test
  `pin_arrange_refusals`.

## Render (§5)

- **U-REN-2: focal length.** The focal length is converted to and from the stored perspective
  angle, which is held as a 32-bit float. Test `pin_scene_conversions_and_unchecked_ranges`.
- **U-REN-4: background and camera.** A model environment background maps to the environment
  type, and anything else to solid colour. New designs map the camera from preferences, and
  exposure is reported as stored. Test `pin_scene_conversions_and_unchecked_ranges`.
- **U-RND-REN-GROUND: ground position.** The ground projection position is 150 cm along the
  design's up axis. Test `pin_scene_conversions_and_unchecked_ranges`.
- **U-RND-REN-RANGES: unchecked ranges.** Camera exposure and depth-of-field blur are stored
  without range checks. Test `pin_scene_conversions_and_unchecked_ranges`.
- **U-REN-5: environment library.** The local library holds GridLight, Plaza, Snowfield and
  WarmLight. Test `pin_environments`.
- **U-REN-6: custom environments.** Custom environments must be `.hdr` or `.exr`. Test
  `pin_environments`.
- **U-RND-REN-LIGHTNAME: light names.** A light is named by its creation index, made unique
  with " (n)". Renaming a light to a name already taken is refused. Test `pin_lights`.
- **U-REN-13: web distribution.** A web distribution without a profile is stored as is. Test
  `pin_lights`.
- **U-REN-20: colour temperature.** Temperatures are not range-checked. Test `pin_lights`.
- **U-RND-REN-CIE: colour matching data.** The black-body light colour uses the standard
  CIE 1931 2° table at 10 nm. Open: whether the reference application's constants are
  identical. Test `colour_matching_table_matches_the_shipped_constants`.
- **U-REN-21: in-canvas render events.** A start resets the counters, a stop before
  convergence fires nothing, and a converged start fires one event. Test
  `pin_in_canvas_session_and_events`.
- **U-GEN-4: handler order.** Event handlers run in registration order. Test
  `pin_in_canvas_session_and_events`.
- **U-REN-22: job progress.** A host progress above 1 reads as 0.5. Test
  `pin_future_progress_above_one`.

## Custom graphics (§6)

- **U-CG-2, U-CG-3, U-CG-5, U-CG-6, U-CG-7: buffers and defaults.** Opacity is unchecked.
  There is no default colour effect. Vertex indices are not range-checked at creation, and a
  trailing partial triple is dropped. Line weight and style scale default to 1. Text styles
  are plain. Test `unchecked_buffers_and_defaults`.
- **U-CG-4: text formatting codes.** Inline formatting codes are kept verbatim in
  `formattedText`. Test `pin_text_codes_and_point_image_resolution`.
- **U-RND-CG-IMAGE: point-set images.** Without a resource folder, a relative image name must
  read as a URI; absolute paths pass. Test `pin_text_codes_and_point_image_resolution`.
- **U-CG-8: coordinate lists.** `create` refuses a list whose length is not a multiple of 3;
  the setter keeps such a list. Test `partial_coordinate_lists`.
- **U-CG-10: basic materials.** An emissive-only material (no diffuse colour) is refused. Test
  `basic_material_needs_a_diffuse_colour`.
- **U-CG-12: unbounded lines.** Assigning an unbounded line to a curve entity fails when the
  entity is rebuilt. Test `infinite_line_assignment_and_screen_boxes`.
- **U-RND-CG-BOX: screen-placed bounds.** An entity with a view placement reports its
  bounding box in pixels with z = 0. Test `infinite_line_assignment_and_screen_boxes`.
- **U-RND-CG-AXIS / U-RND-CG-SCALE: placement helpers.** A billboard's axis starts as +Z, and
  a view scale that is not positive and finite is refused. Test `placement_helper_defaults`.

## Image (§7)

- **U-IMG-1, U-IMG-2, U-RND-IMG-NAME: canvas placement.** A canvas is placed at 0.01 cm per
  pixel, centred on the plane origin. Its transform is kept in plane coordinates, and the
  feature is named after the file stem. Test `default_placement_and_naming`.
- **U-IMG-3, U-IMG-4, U-RND-IMG-NAN: decal placement.** A decal gets the default axis length
  and the 1e-6 axis tolerance, and a NaN opacity is refused. Test
  `default_axes_and_tolerances`.
- **U-IMG-6: saveImage extensions.** `.jpeg` and `.tif` are not recognized and get `.png`
  appended. An existing file is never overwritten. Test `save_extension_handling`.
- **U-IMG-7: image replacement.** A failed replacement keeps the old file name and image; a
  successful one re-embeds the new file and reports its name. Test `pin_image_replacement`.

## PMI (§8)

- **U-PMI-15 / U-PMI-19: settings.** New documents get the defaults pinned in the test.
  Display settings copy the document values at `create()` and do not follow later changes.
  Test `pin_settings_defaults_and_display_snapshot`.
- **U-PMI-10, U-PMI-11, U-PMI-12: tolerance storage.** Turning tolerances off clears the
  type. A symmetric tolerance is stored as −t/+t. Limits are stored as the absolute values
  given. Test `pin_tolerance_storage`.
- **U-PMI-6: plain text.** Symbols become their Unicode glyphs and a line break becomes
  "\n". Test `pin_plain_text_glyphs_and_newline`.
- **U-PMI-1, U-PMI-2, U-PMI-3, U-PMI-4: queries.** Suppressing imported PMI is ignored. Items
  keep their insertion order, and `count` includes folder contents. The processing allowance
  reads back as stored, in cm. Test `pin_queries_count_order_and_suppression`.
- **U-PMI-7 / U-PMI-9: leader lines.** Each geometry kind has a default plane, and a text
  point off the plane is kept as given. Test `pin_leader_planes_and_text_point`.
- **U-PMI-8, U-PMI-13, U-PMI-17, U-PMI-18: hole notes.** The quantity note is added only for
  more than one hole. `hasValue` with 0 means the modelled value. A basic tolerance on the
  diameter is accepted. Created notes are parametric. ASME user text keyed " R<RAD>" is placed
  after the radius. Test `pin_hole_note_inputs`.
- **U-PMI-14: the ISO 286 fit database.** The tolerance algorithm is implemented with
  data-driven tables, so individual cells still need confirming against the reference data.
  Test `pin_iso286_cells`.

## Scope notes

- Cloud rendering is not implemented. Local rendering is modelled: settings, presets, jobs
  and futures. The rasterizer is supplied by the application through the host seam.
- The crate does not depend on the design document. Assemblies, views and playback reach it
  through the `AssemblyView`, `ViewHost`, `PlaybackHost` and arrange host traits.
