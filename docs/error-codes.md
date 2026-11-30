# Error codes

A command that fails gives a JSON object with four fields. The same object comes from the CLI
(`surfacecraft-cli exec`, `run` scripts), the MCP server (`execute`, `batch`, bridged to the app
or not), the command log of the app and its control channel, and from `EngineError` serialised in
Rust.

```json
{"kind": "invalid_params", "message": "no mesh 5", "code": "no_mesh_id", "args": ["5"]}
```

| Field | Meaning |
|---|---|
| `kind` | The class of the failure: `unknown_command`, `invalid_params`, `failed`, `unavailable` or `internal`. Unchanged since before codes; callers that read only `kind` and `message` keep working. A cancelled command is `failed`. |
| `message` | The English text, without the wrapper of its kind (`invalid parameters: ` before an `invalid_params` message, `not available: ` before an `unavailable` one). Meant for people; its wording may change, the code does not. For the kinds `unknown_command` and `internal` it is the command id alone (as it always was). |
| `code` | The stable identifier of the message: lowercase letters, digits and `_`, never reused for another meaning once published. Match on this, not on the text. |
| `args` | The values the message was made from, as strings, in the order of the `{}` of its template. For every kind but those two `message` is the template of the code with `args` put in. Empty for a code that has no placeholders and for free text. |

## Codes

Every message below has a code, an English template (`{}` where a value goes) and a Polish one in
`crates/ui-egui/assets/locales/messages.pl.json`; `messages.en.json` holds the English templates
by code. A test (`crates/ui-egui/tests/error_codes.rs`) keeps this file, the engine, both locale
files and their order in step.

Codes that do not name one message:

| Code | When |
|---|---|
| `invalid_params` | An `invalid_params` failure with free text (for example the parameters do not match the input schema: the words come from the JSON parser). |
| `failed` | A `failed` failure with free text (an error of the kernel or of a library, which the engine passes on as it is). |
| `unavailable` | An `unavailable` failure with free text. |

A failure whose code is one of these three carries no values (`args` is empty). A client that wants
to act on it reads `kind`; the Polish interface shows the text through the older English-text
templates (`errors.pl.json`) or as the engine wrote it.

Codes of other results (an issue of `scan.to_solid` has its own `code`, a left-out region its
`reason_code`, a skipped attempt its `code`) are separate fields of those results and are not listed here.

## Adding or changing a message

Declare it once in `crates/engine/src/messages/<area>.rs` (`Message::new("code", "template {}")`, and
add it to that file's `ALL`), build the failure with `CmdError::params`, `CmdError::failed` or
`CmdError::unavailable` and the values as strings, and add its Polish template to
`messages.pl.json` and its English one to `messages.en.json` (and a row below). Rewording a message
keeps its code; a message with another meaning gets another code.


### align

| Code | English template |
|---|---|
| `accept_weak_names_mesh_the_fixed` | `accept_weak` names mesh {}, the fixed scan, which never moves |
| `accept_weak_names_mesh_twice` | `accept_weak` names mesh {} twice |
| `accept_weak_names_mesh_which_is` | `accept_weak` names mesh {}, which is not in `objects` |
| `choose_is_but_there_are_alternatives` | `choose` is {} but there are {} alternatives |
| `choose_names_the_pose_to_apply` | `choose` names the pose to apply: give `apply` too |
| `choose_picks_among_alternatives_and_this` | `choose` picks among alternatives, and this verdict is unique (use 0) |
| `from_points_but_to_points` | {} `from` points but {} `to` points |
| `give_either_region_or_triangles_not` | give either `region` or `triangles`, not both |
| `is_not_geometry_to_align_to` | {} is not geometry to align to; use a mesh, body or primitive |
| `max_iterations_must_be_at_most` | max_iterations must be at most 10000 |
| `mesh_is_listed_twice` | mesh {} is listed twice |
| `region_is_not_a_region_of` | region {} is not a region of the object being moved |
| `scans_given_at_most_are_taken` | {} scans given; at most {} are taken at once |
| `the_fixed_mesh_is_not_in` | the fixed mesh {} is not in `objects` |
| `the_local_fit_did_not_converge` | the local fit did not converge in {} iterations (last change {} mm); use align.n_point with point pairs instead |
| `the_local_fit_failed_use_align` | the local fit failed ({}); use align.n_point with point pairs instead |
| `the_marked_part_has_no_triangles` | the marked part has no triangles; use align.n_point with point pairs instead |
| `the_marked_part_has_points_at` | the marked part has {} points, at least 6 are needed for a local fit; use align.n_point with point pairs instead |
| `the_relaxation_gave_a_pose_that` | the relaxation gave a pose that is not finite; nothing was moved |
| `the_triangles_do_not_define_a` | the triangles do not define a plane |
| `there_is_nothing_to_measure_the` | there is nothing to measure the fit on |
| `triangle_is_out_of_range_the` | triangle {} is out of range (the object has {}) |

### app

| Code | English template |
|---|---|
| `a_batch_has_at_most_steps` | a batch has at most {} steps |
| `no_guide_guides` | no guide `{}`; guides: {} |
| `step_app_batch_cannot_run_inside` | step {}: app.batch cannot run inside app.batch |
| `step_unknown_command` | step {}: unknown command `{}` |

### body

| Code | English template |
|---|---|
| `chord_must_be_positive` | chord must be positive |

### common

| Code | English template |
|---|---|
| `cannot_read_file` | cannot read {}: {} |
| `cannot_write_file` | cannot write {}: {} |
| `files_unavailable_ask_data_inline` | file paths are not available here; ask for the data inline |
| `files_unavailable_pass_data_inline` | file paths are not available here; pass the data inline |
| `files_unavailable_works_on_disk` | file paths are not available here; this command works on files on disk |
| `give_exactly_one_of_path_or` | give exactly one of `path` or `data` |
| `give_region_or_mesh` | give `region` or `mesh` |
| `give_region_or_mesh_and_triangles` | give `region`, or `mesh` and `triangles` |
| `is_a_not_a` | {} is a {}, not a {} |
| `min_within_must_be_within_0` | min_within must be within 0..=1 |
| `must_be_a_positive_number` | {} must be a positive number |
| `no_body` | no body {} |
| `no_mesh_given` | no mesh |
| `no_mesh_id` | no mesh {} |
| `no_object` | no object {} |
| `no_primitive` | no primitive {} |
| `no_region_given` | no region |
| `no_region_id` | no region {} |
| `no_surface` | no surface {} |
| `scale_must_be_positive` | scale must be positive |
| `the_surface_has_no_face` | the surface has no face |
| `tolerance_must_be_a_positive_number` | tolerance must be a positive number |
| `tolerance_must_be_positive` | tolerance must be positive |
| `triangle_out_of_range` | triangle {} out of range |

### curves

| Code | English template |
|---|---|
| `no_region_could_be_turned_into` | no region could be turned into a patch: {} |
| `no_smooth_region_with_at_least` | no smooth region with at least three corners found ({} regions; {}): lower `angle` or raise `min_triangles` |
| `too_few_triangles_need_20` | too few triangles (need 20) |

### deviation

| Code | English template |
|---|---|
| `compare_against_a_primitive_mesh_body` | compare against a primitive, mesh, body or surface |
| `has_no_current_deviation_map_run` | {} has no current deviation map: run deviation.compute with show |
| `limit_must_be_at_most` | limit must be at most {} |
| `min_area_must_be_zero_or` | min_area must be zero or positive |
| `must_be_positive` | {} must be positive |
| `the_deviation_map_of_does_not` | the deviation map of {} does not fit its mesh |
| `the_region_belongs_to_another_mesh` | the region belongs to another mesh |
| `triangle_is_not_on` | triangle {} is not on {} |

### doc

| Code | English template |
|---|---|
| `nothing_to_redo` | nothing to redo |
| `nothing_to_undo` | nothing to undo |
| `project_file_is_not_utf_8` | project file is not UTF-8 |

### exchange

| Code | English template |
|---|---|
| `is_not_a_surface_or_body` | {} is not a surface or body |
| `no_objects_to_export` | no objects to export |
| `sheets_and_solids_go_to_separate` | sheets and solids go to separate STEP files: export them in two calls |
| `the_file_has_no_bodies` | the file has no bodies |

### feature

| Code | English template |
|---|---|
| `a_base_feature_has_no_parameters` | a base feature has no parameters |
| `a_body_cannot_be_combined_with` | a body cannot be combined with itself |
| `a_loft_needs_at_least_two` | a loft needs at least two section sketches |
| `add_cut_needs_target` | add/cut needs `target` |
| `edge_does_not_exist` | edge {} does not exist |
| `edge_without_vertices` | edge without vertices |
| `is_not_a_parameter_of_this` | `{}` is not a parameter of this feature |
| `no_cone_given` | no cone |
| `no_cylinder_given` | no cylinder |
| `no_feature` | no feature {} |
| `no_plane_given` | no plane |
| `no_plane_or_cone_fits_these` | no plane or cone fits these scan points |
| `no_rounded_scan_near_this_edge` | no rounded scan near this edge |
| `no_such_feature_in_the_history` | no such feature in the history |
| `no_surface_of_revolution_fits_these` | no surface of revolution fits these scan points |
| `operation_failed` | {} failed: {} |
| `pull_must_be_a_finite_non` | `pull` must be a finite non-zero direction |
| `search_must_be_positive` | search must be positive |
| `set_is_an_object_of_fields` | `set` is an object of fields |
| `the_conical_face_is_not_turned` | the conical face is not turned about the pull direction |
| `the_edited_feature_fails` | the edited feature fails: {} |
| `the_marker_is_past_the_end` | the marker is past the end |
| `the_operation_is_not_an_object` | the operation is not an object |
| `the_scan_is_planar_it_has` | the scan is planar: it has no axis |
| `there_is_no_feature_at_position` | there is no feature at position {} |
| `too_few_scan_points_to_measure` | too few scan points to measure |

### hybrid

| Code | English template |
|---|---|
| `all_primitives_must_come_from_regions` | all primitives must come from regions of one mesh |
| `at_most_256_inputs` | at most 256 inputs |
| `expected_exactly_one_face_of_the` | expected exactly one face of the body on the object, found {} |
| `give_primitives` | give `primitives` |
| `give_primitives_and_or_surfaces` | give `primitives` and/or `surfaces` |
| `height_field_not_extended_over_margin` | the height field could not be extended over the margin |
| `margin_must_be_finite_and_non` | margin must be finite and non-negative |
| `no_extended_surface_could_be_fitted` | no extended surface could be fitted |
| `no_region_is_a_global_cut` | no region is a global cut of the stock (see body.plan_regions for the role of each) |
| `primitive_has_no_source_region_its` | primitive {} has no source region (its points give the material side) |
| `square_planes_deg_must_be_between` | square_planes_deg must be between 0 and 5 |
| `surface_has_no_source_region` | surface {} has no source region |
| `surface_has_no_source_region_only` | surface {} has no source region (only fitted regions can be extended) |
| `the_region_is_not_a_single` | the region is not a single patch over its plane |
| `the_regions_have_no_points` | the regions have no points |

### mesh

| Code | English template |
|---|---|
| `a_coordinate_is_not_finite_after` | a coordinate is not finite after scaling: the scale or the units are too large for these values |
| `cannot_tell_the_mesh_format_pass` | cannot tell the mesh format; pass `format` |
| `center_must_be_finite` | center must be finite |
| `import_it_with_reduce_to_at` | {}; import it with `reduce_to` (at most {}) to reduce it while it is read |
| `length_must_be_a_positive_number` | length must be a positive number |
| `matrix_is_not_a_finite_rigid` | matrix is not a finite rigid transform |
| `max_error_must_be_positive` | max_error must be positive |
| `max_size_must_be_a_positive` | max_size must be a positive number of mm, not {} |
| `mesh_has_no_working_copy_export` | mesh {} has no working copy; export the original or start one with mesh.working_begin |
| `mesh_is_listed_twice_list_each` | mesh {} is listed twice: list each scan once |
| `mesh_vanished_on_import` | mesh {} vanished on import |
| `must_be_in_0_1` | {} must be in [0, 1] |
| `no_tolerance_can_be_taken_from` | no tolerance can be taken from the scans (no noise, no edges): give one |
| `noise_must_be_0` | noise must be ≥ 0 |
| `objects_must_list_2_to_meshes` | objects must list 2 to {} meshes, not {} |
| `outlier_ratio_must_be_0` | outlier_ratio must be ≥ 0 |
| `point_cloud_failed` | point cloud: {} |
| `ratio_must_be_in_0_1` | ratio must be in (0, 1] |
| `reduce_to_must_be_between_and` | reduce_to must be between {} and {} |
| `rotation_centre_must_be_finite` | rotation centre must be finite |
| `rotation_needs_a_finite_non_zero` | rotation needs a finite non-zero axis and angle |
| `scan_has_no_triangles` | scan {} has no triangles |
| `scan_is_invalid` | scan {} is invalid: {} |
| `share_must_be_in_0_1` | share must be in (0, 1] |
| `share_needs_a_tolerance` | share needs a tolerance |
| `sizes_must_be_positive` | sizes must be positive |
| `target_must_be_at_least_one` | target must be at least one triangle |
| `the_converted_mesh_would_not_be` | the converted mesh would not be finite |
| `the_mesh_could_not_be_reduced` | the mesh could not be reduced |
| `the_mesh_has_no_edges_to` | the mesh has no edges to measure |
| `the_mesh_is_invalid` | the mesh is invalid: {} |
| `the_mesh_is_not_valid_indices` | the mesh is not valid (indices or coordinates) |
| `the_points_and_the_origin_must` | the points and the origin must be finite |
| `the_scale_factor_is_outside_check` | the scale factor {} is outside {}..{}: check the length and the points |
| `the_scaled_mesh_would_not_be` | the scaled mesh would not be finite |
| `the_surfaces_were_fitted_to_this` | the surfaces {} were fitted to this mesh and cannot be rescaled: delete them and fit again after scaling |
| `the_two_points_coincide_they_must` | the two points coincide: they must define a length |
| `this_mesh_was_sized_by_mesh` | this mesh was sized by mesh.scale_from_length: its unit cannot be set; undo that first |
| `translation_must_be_finite` | translation must be finite |

### param

| Code | English template |
|---|---|
| `parameter_is_used_by` | parameter `{}` is used by {} |
| `the_document_holds_expressions_that_do` | the document holds expressions that do not parse: {} |

### pipeline

| Code | English template |
|---|---|
| `close_handles_is_not_combined_with` | `close_handles` is not combined with `thickness`: close the handles with `mesh.close_handles` and thicken the new mesh |
| `close_handles_prepares_the_scan_for` | `close_handles` prepares the scan for method `freeform` (or `auto`): it has no meaning with method `primitives`, `hybrid` or `reuse_regions` |
| `components_must_be_largest_all_or` | components must be "largest", "all" or a number of parts (at least 1) |
| `handle_size_must_be_a_positive` | handle_size must be a positive number of mm, not {} |
| `handle_size_needs_close_handles_true` | `handle_size` needs `close_handles: true` |
| `max_patches_must_be` | max_patches must be {}..={} |
| `part_share_must_be_within_0` | part_share must be within 0..=1 |
| `reuse_regions_has_no_meaning_with` | reuse_regions has no meaning with method `freeform` |
| `reuse_regions_the_scan_has_no` | reuse_regions: the scan has no regions (run without it to segment) |
| `symmetric_keep_thickened_and_remove_folds` | `symmetric`, `keep_thickened` and `remove_folds` need `thickness` |
| `the_scan_cannot_be_modelled` | the scan cannot be modelled: {} |
| `the_scan_has_co_equal_parts` | the scan has {} co-equal parts and thickness models one open shell: run `scan.split` first and thicken a part (`rebuild` does not apply to a thickened scan) |
| `the_test_made_this_part_fail` | the test made this part fail |
| `thickness_has_no_meaning_with_reuse` | thickness has no meaning with `reuse_regions` (the scan is not segmented) |
| `thickness_makes_a_shell_from_an` | thickness makes a shell from an open scan with method `freeform` (or `auto`): it has no meaning with method `hybrid` |
| `thickness_models_the_scan_as_one` | thickness models the scan as one open shell: `components` and `part_share` do not apply (run `scan.split` first and thicken a part) |
| `thickness_must_be_a_finite_number` | thickness must be a finite number other than 0 (mm) |
| `thickness_shell_meaning_primitives` | thickness makes a shell from an open scan with method `freeform` (or `auto`): it has no meaning with method `primitives` |
| `thickness_was_given_but_the_scan` | thickness was given, but the scan is closed (it has no open boundary after cleaning): there is nothing to thicken; leave `thickness` out to model it as a solid |

### primitive

| Code | English template |
|---|---|
| `angle_tol_deg_must_be_within` | angle_tol_deg must be within 0..=20 |
| `auto_constrain_needs_at_least_two` | auto-constrain needs at least two primitives |
| `failed_to_fit_a_to_these` | failed to fit a {} to these points |
| `length_tol_must_be_0` | length_tol must be ≥ 0 |
| `no_primitive_could_be_fitted` | no primitive could be fitted |
| `noise_sigma_must_be_0` | noise_sigma must be ≥ 0 |
| `symmetry_plane_has_no_normal` | symmetry plane {} has no normal |
| `symmetry_plane_is_not_a_plane` | symmetry plane {} is not a plane |
| `too_few_points_to_fit` | too few points to fit |

### quad

| Code | English template |
|---|---|
| `an_unstructured_layout_cannot_be_merged` | an unstructured layout cannot be merged; run quad.retopo with fewer quads |
| `crease_lines_must_be_interior_u` | crease lines must be interior: u in 1..{}, v in 1..{} |
| `creases_are_lines_of_a_structured` | creases are lines of a structured layout; use surface.from_curves for sharp edges |
| `merging_2_2_quads_needs_an` | merging 2 × 2 quads needs an even number of quads ≥ 2 each way |
| `must_be_1_500` | {} must be 1..=500 |
| `no_quad_layout` | no quad layout {} |
| `patches_stay_flipped_against_the_scan` | {} patches stay flipped against the scan after repair; retopologise again (fewer quads) or clean the region |
| `target_quads_must_be_1` | target_quads must be 1..={} |
| `target_quads_must_be_8_20000` | target_quads must be 8..=20000 |
| `the_height_field_could_not_be` | the height field could not be evaluated |
| `the_layout_has_more_than_max` | the layout has more than max_patches = {} quads |
| `the_layout_has_non_finite_coordinates` | the layout has non-finite coordinates |
| `the_layout_has_quads_with_missing` | the layout has quads with missing edges |
| `the_layout_is_inconsistent_normals_or` | the layout is inconsistent (normals or face ids) |
| `the_layout_would_exceed_quads` | the layout would exceed {} quads |
| `the_layout_would_exceed_quads_per` | the layout would exceed {} quads per direction |
| `the_region_has_too_few_points` | the region has too few points |
| `the_region_is_not_one_patch` | the region is not one patch over a plane (it folds or is degenerate); split it |
| `the_region_no_longer_covers_the` | the region no longer covers the layout |
| `too_few_triangles_to_retopologise_need` | too few triangles to retopologise (need 20) |

### refit

| Code | English template |
|---|---|
| `face_cannot_be_refitted` | face {} cannot be refitted: {} |
| `face_does_not_exist_faces` | face {} does not exist ({} faces) |
| `face_is_listed_twice` | face {} is listed twice |
| `max_angle_must_be_below_180` | max_angle must be below 180 degrees |
| `no_parameter_available` | no parameter `{}`; available: {} |
| `no_scan_point_lies_within_max` | no scan point lies within `max_distance` of the body: is the scan aligned to it? |
| `only_a_body_of_one_shell` | only a body of one shell is refitted (not several solids or cavities) |
| `parameters_name_at_most_64_in` | {} parameters: name at most 64 in `params` |
| `params_is_empty_leave_it_out` | `params` is empty: leave it out to refit every dimension |
| `the_body_could_not_be_meshed` | the body could not be meshed to associate the scan to its faces |
| `the_history_does_not_replay_into` | the history does not replay into a body before the refit |
| `the_history_has_no_numeric_parameters` | the history has no numeric parameters to refit |
| `the_kernel_could_not_move_any` | the kernel could not move any face: {} |
| `the_optimiser_could_not_start` | the optimiser could not start |
| `the_rebuilt_body_has_no_volume` | the rebuilt body has no volume |
| `the_refitted_history_does_not_replay` | the refitted history does not replay |
| `the_refitted_history_fails` | the refitted history fails: {} |
| `the_scan_has_no_finite_points` | the scan has no finite points |
| `the_scan_has_no_points` | the scan has no points |
| `this_body_has_no_feature_history` | this body has no feature history to refit; use body.refit_faces to move its faces |
| `this_body_is_made_by_a` | this body is made by a feature history (a replay would undo the edit): use body.refit_features |

### region

| Code | English template |
|---|---|
| `a_box_needs_finite_corners_with` | a box needs finite corners, with min at most max on every axis |
| `a_sphere_needs_a_finite_centre` | a sphere needs a finite centre and a positive radius |
| `give_at_least_one_region` | give at least one region |
| `give_at_least_two_regions` | give at least two regions |
| `give_exactly_one_of_triangles_sphere` | give exactly one of triangles, sphere or box |
| `max_angle_deg_must_be_in` | max_angle_deg must be in (0, 180) |
| `no_surface_of_at_least_triangles` | no surface of at least {} triangles was found in the {} triangles of the regions; they are kept as they were |
| `no_triangles_given` | no triangles given |
| `noise_must_be_a_positive_number` | noise must be a positive number of millimetres |
| `regions_of_different_meshes_cannot_be` | regions of different meshes cannot be merged |
| `regions_of_different_meshes_cannot_be_resegmented` | regions of different meshes cannot be resegmented together |
| `rings_must_be_at_least_1` | rings must be at least 1 |
| `the_regions_hold_no_triangles` | the regions hold no triangles |
| `the_selection_holds_no_triangles` | the selection holds no triangles |
| `the_triangles_must_be_a_non` | the triangles must be a non-empty, proper part of the region |
| `tolerance_must_be_positive_and_the` | tolerance must be positive and the angle finite |
| `triangle_is_out_of_range_mesh` | triangle {} is out of range (mesh has {}) |

### scan

| Code | English template |
|---|---|
| `min_share_must_be_above_0` | min_share must be above 0 and at most 1 |

### section

| Code | English template |
|---|---|
| `a_stack_of_more_than_one` | a stack of more than one plane needs a non-zero step |
| `count_must_be_between_1_and` | count must be between 1 and {} |
| `start_and_step_must_be_finite` | start and step must be finite (mm) |
| `the_planes_need_a_finite_origin` | the planes need a finite origin and a non-zero, finite normal |
| `tolerance_must_be_zero_or_positive` | tolerance must be zero or positive (mm) |

### session

| Code | English template |
|---|---|
| `cancelled` | cancelled |
| `cancelled_command_still_finishing` | the cancelled command is still finishing |
| `command_is_running` | {} is running |
| `does_not_change_the_document` | {} does not change the document |
| `internal` | internal error in `{}` (rolled back) |
| `kind_invalid_params` | invalid parameters: {} |
| `kind_unavailable` | not available: {} |
| `no_read_only_form` | {} has no read-only form |
| `not_a_query` | {} is not a query |
| `script_shape` | a script is {"commands": [...]} |
| `script_step_without_command` | step {}: missing "command" |
| `too_heavy_to_preview` | {} is too heavy to preview |
| `unknown_command` | unknown command `{}` |

### sketch

| Code | English template |
|---|---|
| `a_line_needs_two_different_points` | a line needs two different points |
| `a_polygon_needs_3_points` | a polygon needs 3 points |
| `angle_tolerance_degrees_must_be_in` | angle_tolerance_degrees must be in (0, 20] |
| `constraint_does_not_exist` | constraint {} does not exist |
| `coordinates_must_be_finite` | coordinates must be finite |
| `dimension_expression_failed` | dimension (`{}`): {} |
| `no_lines_or_arcs_could_be` | no lines or arcs could be fitted to the section |
| `no_lines_or_arcs_fitted_to_section` | no lines or arcs could be fitted to the section: {} |
| `no_sketch` | no sketch {} |
| `noise_sigma_must_be_finite_and` | noise_sigma must be finite and not negative |
| `only_a_length_distance_radius_or` | only a length, distance, radius or angle takes an expression |
| `plane_needs_normal_or_x_and` | plane needs `normal`, or `x` and `y`, finite and non-degenerate |
| `point_does_not_exist` | point {} does not exist |
| `radius_must_be_positive` | radius must be positive |
| `section_plane_must_be_finite_with` | section plane must be finite with a non-zero normal |
| `the_plane_does_not_cut_the` | the plane does not cut the mesh |
| `the_sketch_would_be_too_large` | the sketch would be too large |

### stream

| Code | English template |
|---|---|
| `cannot_read_the_units_record` | cannot read the units record: {} |
| `cannot_read_the_units_record_of` | cannot read the units record of the store: {} |
| `cannot_record_the_units` | cannot record the units: {} |
| `cannot_replace_the_units_record` | cannot replace the units record: {} |
| `cannot_restore_the_units_record` | cannot restore the units record: {} |
| `chunk_stores_need_files_which_the` | chunk stores need files, which the browser build does not have |
| `out_of_core_import_needs_files` | out-of-core import needs files, which the browser build does not have |
| `path_and_store_dir_must_not` | `path` and `store_dir` must not be empty |
| `store_dir_must_not_be_empty` | `store_dir` must not be empty |
| `the_units_record_of_the_store` | the units record of the store is too large to replace: remove it first |

### surface

| Code | English template |
|---|---|
| `at_most_spheres_and_boxes` | at most {} spheres and {} boxes |
| `degree_must_be_1_5` | degree must be 1..=5 |
| `edge_of_could_not_be_sampled` | edge {} of {} could not be sampled |
| `exclude_boxes_corners_must_be_finite` | exclude_boxes: corners must be finite and `min` not above `max` |
| `exclude_spheres_centre_must_be_finite` | exclude_spheres: centre must be finite and radius zero or more |
| `exclude_triangles_at_most_indices` | exclude_triangles: at most {} indices |
| `exclude_triangles_triangle_out_of_range` | exclude_triangles: triangle {} out of range |
| `fit_failed_with_note` | {}; note: {} |
| `give_region_or_mesh_and_optionally` | give `region`, or `mesh` (and optionally `triangles`) |
| `give_region_or_mesh_not_both` | give `region` or `mesh`, not both |
| `is_a_solid_only_sheets_are` | {} is a solid; only sheets are sewn |
| `is_not_a_surface_or_sheet` | {} is not a surface or sheet body |
| `max_piece_angle_must_be_between` | max_piece_angle must be between 10 and 80 degrees |
| `max_pieces_must_be_1` | max_pieces must be 1..={} |
| `no_piece_of_the_region_could` | no piece of the region could be fitted: {} |
| `no_surface_could_be_fitted` | no surface could be fitted |
| `no_surfaces_to_sew` | no surfaces to sew |
| `objects_to_sew_at_most` | {} objects to sew; at most {} |
| `outline_tolerance_must_be_between_0` | outline_tolerance must be between 0.001 and 10 mm |
| `region_not_single_patch_over_plane` | the region is not a single patch over its plane (it folds or is degenerate); split it, or set `split` to fit it as several height-field pieces |
| `side_edge_of_could_not_be` | side {}: edge {} of {} could not be sampled |
| `the_mesh_has_too_many_triangles` | the mesh has too many triangles |
| `the_sides_do_not_close_side` | the sides do not close: side {} ends {} mm from the nearest end of side {}, at ({}, {}, {}); gaps up to gap_tolerance = {} mm are closed |
| `tolerance_must_be_above_0_and` | tolerance must be above 0 and at most {} mm |
| `too_few_points_for_a_surface` | too few points for a surface (need {}), after the exclusions |
| `triangles_goes_with_mesh_not_with` | `triangles` goes with `mesh`, not with `region` |
| `triangles_needs_mesh` | `triangles` needs `mesh` |

### working

| Code | English template |
|---|---|
| `mesh_has_a_working_copy_already` | mesh {} has a working copy already; promote or discard it first |
| `mesh_has_no_working_copy_start` | mesh {} has no working copy; start one with mesh.working_begin |
| `mesh_the_working_copy_and_the` | mesh {}: the working copy and the original both need triangles to measure a distance |

### wrap

| Code | English template |
|---|---|
| `continuity_must_be_g1_or_g0` | continuity must be "g1" or "g0", not "{}" |
| `crease_deg_must_be_within_1` | crease_deg must be within 1..={} |
| `max_patches_must_be_12` | max_patches must be 12..={} |
| `refine_must_be_adaptive_or_uniform` | refine must be "adaptive" or "uniform", not "{}" |
| `the_mesh_is_empty_or_invalid` | the mesh is empty or invalid |
| `the_scan_gave_no_patches` | the scan gave no patches |
