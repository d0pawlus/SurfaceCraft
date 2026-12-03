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
| `args` | The values the message was made from, as strings, in the order of the `{}` of its template. For every kind but those two `message` is the template of the code with `args` put in. Empty for a code that has no placeholders. |

## Codes

Every message below has a code, an English template (`{}` where a value goes) and a Polish one in
`crates/ui-egui/assets/locales/messages.pl.json`; `messages.en.json` holds the English templates
by code. A test (`crates/ui-egui/tests/error_codes.rs`) keeps this file, the engine, both locale
files and their order in step.

Free text has one code. An error of the kernel, of solidcore or of a library, which the engine passes
on as it is, and a failure whose message has no code of its own, give `kernel_error`: its template is
`{}` and its one value (`args[0]`) is the text. The `kind` is whatever applies (`failed`,
`invalid_params`, `unavailable`); a client that wants to act on it reads `kind`. The Polish interface
shows such text through the older English-text templates (`errors.pl.json`) or as the engine wrote it.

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
| `accept_weak_mesh_not_in_objects` | `accept_weak` names mesh {}, which is not in `objects` |
| `choose_is_but_there_are_alternatives` | `choose` is {} but there are {} alternatives |
| `choose_names_the_pose_to_apply` | `choose` names the pose to apply: give `apply` too |
| `choose_on_unique_verdict` | `choose` picks among alternatives, and this verdict is unique (use 0) |
| `from_points_but_to_points` | {} `from` points but {} `to` points |
| `give_region_or_triangles` | give either `region` or `triangles`, not both |
| `not_alignment_target` | {} is not geometry to align to; use a mesh, body or primitive |
| `max_iterations_must_be_at_most` | max_iterations must be at most 10000 |
| `mesh_is_listed_twice` | mesh {} is listed twice |
| `region_not_of_moved_object` | region {} is not a region of the object being moved |
| `scans_given_at_most_are_taken` | {} scans given; at most {} are taken at once |
| `fixed_mesh_not_in_objects` | the fixed mesh {} is not in `objects` |
| `the_local_fit_did_not_converge` | the local fit did not converge in {} iterations (last change {} mm); use align.n_point with point pairs instead |
| `the_local_fit_failed_use_align` | the local fit failed ({}); use align.n_point with point pairs instead |
| `the_marked_part_has_no_triangles` | the marked part has no triangles; use align.n_point with point pairs instead |
| `marked_part_too_few_points` | the marked part has {} points, at least 6 are needed for a local fit; use align.n_point with point pairs instead |
| `relaxation_pose_not_finite` | the relaxation gave a pose that is not finite; nothing was moved |
| `triangles_not_a_plane` | the triangles do not define a plane |
| `nothing_to_measure` | there is nothing to measure the fit on |
| `triangle_out_of_range_for_object` | triangle {} is out of range (the object has {}) |

### app

| Code | English template |
|---|---|
| `no_such_command` | no such command `{}` |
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
| `give_path_or_data` | give exactly one of `path` or `data` |
| `give_region_or_mesh` | give `region` or `mesh` |
| `give_region_or_mesh_and_triangles` | give `region`, or `mesh` and `triangles` |
| `object_kind_mismatch` | {} is a {}, not a {} |
| `picked_file_not_held` | {} is not held (already read or never picked); pick the file again |
| `min_within_out_of_range` | min_within must be within 0..=1 |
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
| `too_few_triangles` | too few triangles (need 20) |

### deviation

| Code | English template |
|---|---|
| `compare_against_a_primitive_mesh_body` | compare against a primitive, mesh, body or surface |
| `has_no_current_deviation_map_run` | {} has no current deviation map: run deviation.compute with show |
| `limit_must_be_at_most` | limit must be at most {} |
| `min_area_negative` | min_area must be zero or positive |
| `must_be_positive` | {} must be positive |
| `deviation_map_mismatch` | the deviation map of {} does not fit its mesh |
| `the_region_belongs_to_another_mesh` | the region belongs to another mesh |
| `triangle_not_on_object` | triangle {} is not on {} |

### doc

| Code | English template |
|---|---|
| `nothing_to_redo` | nothing to redo |
| `nothing_to_undo` | nothing to undo |
| `project_file_not_utf8` | project file is not UTF-8 |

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
| `body_combined_with_itself` | a body cannot be combined with itself |
| `a_loft_needs_at_least_two` | a loft needs at least two section sketches |
| `add_cut_needs_target` | add/cut needs `target` |
| `edge_does_not_exist` | edge {} does not exist |
| `edge_without_vertices` | edge without vertices |
| `not_a_feature_parameter` | `{}` is not a parameter of this feature |
| `no_cone_given` | no cone |
| `no_cylinder_given` | no cylinder |
| `no_feature` | no feature {} |
| `no_plane_given` | no plane |
| `no_plane_or_cone_fits` | no plane or cone fits these scan points |
| `no_rounded_scan_near_this_edge` | no rounded scan near this edge |
| `no_such_feature_in_the_history` | no such feature in the history |
| `no_revolution_surface_fits` | no surface of revolution fits these scan points |
| `operation_failed` | {} failed: {} |
| `pull_must_be_a_finite_non` | `pull` must be a finite non-zero direction |
| `search_must_be_positive` | search must be positive |
| `set_is_an_object_of_fields` | `set` is an object of fields |
| `the_conical_face_is_not_turned` | the conical face is not turned about the pull direction |
| `the_edited_feature_fails` | the edited feature fails: {} |
| `the_marker_is_past_the_end` | the marker is past the end |
| `the_operation_is_not_an_object` | the operation is not an object |
| `scan_is_planar` | the scan is planar: it has no axis |
| `there_is_no_feature_at_position` | there is no feature at position {} |
| `too_few_scan_points_to_measure` | too few scan points to measure |

### hybrid

| Code | English template |
|---|---|
| `all_primitives_must_come_from_regions` | all primitives must come from regions of one mesh |
| `at_most_256_inputs` | at most 256 inputs |
| `face_count_mismatch` | expected exactly one face of the body on the object, found {} |
| `give_primitives` | give `primitives` |
| `give_primitives_and_or_surfaces` | give `primitives` and/or `surfaces` |
| `height_field_not_extended_over_margin` | the height field could not be extended over the margin |
| `margin_must_be_finite_and_non` | margin must be finite and non-negative |
| `no_extended_surface_could_be_fitted` | no extended surface could be fitted |
| `no_region_is_a_global_cut` | no region is a global cut of the stock (see body.plan_regions for the role of each) |
| `primitive_without_source_region` | primitive {} has no source region (its points give the material side) |
| `square_planes_deg_out_of_range` | square_planes_deg must be between 0 and 5 |
| `surface_has_no_source_region` | surface {} has no source region |
| `surface_has_no_source_region_only` | surface {} has no source region (only fitted regions can be extended) |
| `the_region_is_not_a_single` | the region is not a single patch over its plane |
| `the_regions_have_no_points` | the regions have no points |

### merge

| Code | English template |
|---|---|
| `merge_displaced_refused` | scan {} lies over scan {} displaced along its normals: {} of {} points of scan {} lie over scan {} farther than {} tolerances (median {} mm along the normal), {} within the tolerance, and no scan that shares surface with both ties them; they are not stacked: align them better (align.icp, align.global), add a scan that sees both, or merge anyway with alignment "warn" |
| `merge_displaced_warned` | scan {} lies over scan {} displaced along its normals: {} of {} points of scan {} lie over scan {} farther than {} tolerances (median {} mm along the normal), {} within the tolerance, and no scan that shares surface with both ties them; merged anyway (alignment "warn"): check the result |
| `merge_flipped_triangles_dropped` | {} triangles of scan {} ({} % of its area) were wound against the rest of their piece and were left out (they count as removed in the checks) |
| `merge_inconsistent_winding` | {} triangles of scan {} ({} % of its area) are wound against the rest of their piece: a patch is turned inside out; repair its orientation first |
| `merge_inner_skins` | scan {} has {} closed inner skin(s) (inside another piece, facing inward as the inside of a hollow part does) and {} closed debris piece(s) below {} % of its area together with a negative volume; they are not taken as turned inside out |
| `merge_inner_skins_unjudged` | scan {} has {} closed inner skin(s) and {} closed debris piece(s) with a negative volume; for {} of the inner skins the test whether they lie inside another piece ran out of its budget (a pile of pieces or many nested shells): they are taken as inner skins, not as turned inside out |
| `merge_inverted_scan` | {} closed piece(s) of scan {} have a negative volume: turned inside out; orient it outward and merge again |
| `merge_inverted_scan_unjudged` | {} closed piece(s) of scan {} have a negative volume and the test whether they lie inside another piece ran out of its budget (a pile of pieces or many nested shells); together they are at least {} % of its area, so they may be turned inside out: repair the scan (mesh.clean) and merge again |
| `merge_layers_apart_shift` | scans {} and {} meet in places but also lie over each other: {} of the {} points of scan {} that relate to scan {} lie over it farther than {} tolerances, median {} mm along the normals, {} mm between the quartiles (one offset: a shift as a whole); either the part has a face there (a shelf over a floor) or one scan is displaced: check the alignment |
| `merge_layers_apart_tilt` | scans {} and {} meet in places but also lie over each other: {} of the {} points of scan {} that relate to scan {} lie over it farther than {} tolerances, median {} mm along the normals, {} mm between the quartiles (not one offset: a tilt or a curved surface); either the part has a face there (a shelf over a floor) or one scan is displaced: check the alignment |
| `merge_layers_stacked` | {} triangles ({} % of the scans' area in the result) lie on another scan's surface: two layers were left there |
| `merge_misaligned_refused` | scans {} and {} disagree where they overlap: {} % of {} shared points lie farther apart than the tolerance (rms {} mm, 95th percentile {} mm), and {} points lie over the other scan farther away than {} tolerances; they are not averaged or stacked: align them better (align.icp, align.global), give a larger tolerance, or merge anyway with alignment "warn" |
| `merge_misaligned_warned` | scans {} and {} disagree where they overlap: {} % of {} shared points lie farther apart than the tolerance (rms {} mm, 95th percentile {} mm), and {} points lie over the other scan farther away than {} tolerances; merged anyway (alignment "warn"): check the result |
| `merge_non_manifold_input` | {} triangles of scan {} are exact duplicates or lie on edges of three or more triangles and were left out (they count as removed in the checks) |
| `merge_note_merged` | {} scans merged into {} triangles in {} piece(s) with {} boundary loop(s); {} % of the removed area lies within the tolerance of the result; the seam has {} open edge(s) |
| `merge_note_refused` | refused: see the issues of severity refusal; nothing was made |
| `merge_opposed_normals` | the normals of scans {} and {} oppose where they meet ({} points on opposed surface, {} on facing surface): one of them is turned inside out; orient it outward and merge again |
| `merge_overlap_too_small` | scans {} and {} touch by too little to judge their alignment: {} and {} points on the other, {} and {} over it (fewer than {} each) |
| `merge_overlap_unjudged` | {} points of scan {} could not be judged against scan {}: the search along their normal ran out of its budget (a pile of triangles) |
| `merge_pinched_vertices` | the result has {} pinched vertices (the scans had {}) |
| `merge_removed_not_covered` | only {} % of the removed area lies within the tolerance of the result (worst {} mm) |
| `merge_scan_fully_covered` | scan {} lies wholly on the others: nothing of it is in the result |
| `merge_scans_disjoint` | the scans fall into {} groups that share no surface ({}): the result is a union of separate pieces |
| `merge_seam_open` | {} cut edges ({} mm) stayed open: no triangle there lay on scanned surface without crossing another |
| `merge_seam_over_budget` | {} times a triangle of the seam or the restoration, or the fill of a hole, was left out because testing it for crossings would have compared too many triangles (a pile of triangles, or a very long one among many new ones) |
| `merge_unoriented_edges` | {} edges of the result have two triangles that run the same way |
| `merge_unwelded_vertices` | {} vertices of the result lie at (nearly) the point of a vertex of another scan without an edge between them |

### mesh

| Code | English template |
|---|---|
| `a_coordinate_is_not_finite_after` | a coordinate is not finite after scaling: the scale or the units are too large for these values |
| `cannot_tell_the_mesh_format_pass` | cannot tell the mesh format; pass `format` |
| `center_must_be_finite` | center must be finite |
| `import_too_large_use_reduce_to` | {}; import it with `reduce_to` (at most {}) to reduce it while it is read |
| `length_must_be_a_positive_number` | length must be a positive number |
| `matrix_is_not_a_finite_rigid` | matrix is not a finite rigid transform |
| `max_error_must_be_positive` | max_error must be positive |
| `max_size_must_be_a_positive` | max_size must be a positive number of mm, not {} |
| `mesh_has_no_working_copy_export` | mesh {} has no working copy; export the original or start one with mesh.working_begin |
| `mesh_is_listed_twice_list_each` | mesh {} is listed twice: list each scan once |
| `mesh_vanished_on_import` | mesh {} vanished on import |
| `value_out_of_range_0_1` | {} must be in [0, 1] |
| `no_tolerance_from_scans` | no tolerance can be taken from the scans (no noise, no edges): give one |
| `noise_negative` | noise must be ≥ 0 |
| `objects_must_list_2_to_meshes` | objects must list 2 to {} meshes, not {} |
| `outlier_ratio_negative` | outlier_ratio must be ≥ 0 |
| `point_cloud_failed` | point cloud: {} |
| `ratio_out_of_range` | ratio must be in (0, 1] |
| `reduce_to_out_of_range` | reduce_to must be between {} and {} |
| `rotation_centre_must_be_finite` | rotation centre must be finite |
| `rotation_needs_a_finite_non_zero` | rotation needs a finite non-zero axis and angle |
| `scan_has_no_triangles` | scan {} has no triangles |
| `scan_is_invalid` | scan {} is invalid: {} |
| `share_out_of_range` | share must be in (0, 1] |
| `share_needs_a_tolerance` | share needs a tolerance |
| `sizes_must_be_positive` | sizes must be positive |
| `target_must_be_at_least_one` | target must be at least one triangle |
| `converted_mesh_not_finite` | the converted mesh would not be finite |
| `the_mesh_could_not_be_reduced` | the mesh could not be reduced |
| `mesh_without_edges` | the mesh has no edges to measure |
| `the_mesh_is_invalid` | the mesh is invalid: {} |
| `the_mesh_is_not_valid_indices` | the mesh is not valid (indices or coordinates) |
| `points_and_origin_not_finite` | the points and the origin must be finite |
| `the_scale_factor_is_outside_check` | the scale factor {} is outside {}..{}: check the length and the points |
| `scaled_mesh_not_finite` | the scaled mesh would not be finite |
| `surfaces_block_rescale` | the surfaces {} were fitted to this mesh and cannot be rescaled: delete them and fit again after scaling |
| `points_coincide` | the two points coincide: they must define a length |
| `this_mesh_was_sized_by_mesh` | this mesh was sized by mesh.scale_from_length: its unit cannot be set; undo that first |
| `translation_must_be_finite` | translation must be finite |

### param

| Code | English template |
|---|---|
| `expression_failed` | {} (`{}`): {} |
| `parameter_in_use` | parameter `{}` is used by {} |
| `the_document_holds_expressions_that_do` | the document holds expressions that do not parse: {} |

### pipeline

| Code | English template |
|---|---|
| `close_handles_with_thickness` | `close_handles` is not combined with `thickness`: close the handles with `mesh.close_handles` and thicken the new mesh |
| `close_handles_method_mismatch` | `close_handles` prepares the scan for method `freeform` (or `auto`): it has no meaning with method `primitives`, `hybrid` or `reuse_regions` |
| `components_invalid` | components must be "largest", "all" or a number of parts (at least 1) |
| `handle_size_must_be_a_positive` | handle_size must be a positive number of mm, not {} |
| `handle_size_needs_close_handles_true` | `handle_size` needs `close_handles: true` |
| `max_patches_out_of_range` | max_patches must be {}..={} |
| `part_share_out_of_range` | part_share must be within 0..=1 |
| `reuse_regions_with_freeform` | reuse_regions has no meaning with method `freeform` |
| `reuse_regions_without_regions` | reuse_regions: the scan has no regions (run without it to segment) |
| `symmetric_keep_thickened_and_remove_folds` | `symmetric`, `keep_thickened` and `remove_folds` need `thickness` |
| `the_scan_cannot_be_modelled` | the scan cannot be modelled: {} |
| `the_scan_has_co_equal_parts` | the scan has {} co-equal parts and thickness models one open shell: run `scan.split` first and thicken a part (`rebuild` does not apply to a thickened scan) |
| `thickness_has_no_meaning_with_reuse` | thickness has no meaning with `reuse_regions` (the scan is not segmented) |
| `thickness_with_hybrid` | thickness makes a shell from an open scan with method `freeform` (or `auto`): it has no meaning with method `hybrid` |
| `thickness_models_the_scan_as_one` | thickness models the scan as one open shell: `components` and `part_share` do not apply (run `scan.split` first and thicken a part) |
| `thickness_must_be_a_finite_number` | thickness must be a finite number other than 0 (mm) |
| `thickness_with_primitives` | thickness makes a shell from an open scan with method `freeform` (or `auto`): it has no meaning with method `primitives` |
| `thickness_was_given_but_the_scan` | thickness was given, but the scan is closed (it has no open boundary after cleaning): there is nothing to thicken; leave `thickness` out to model it as a solid |

### primitive

| Code | English template |
|---|---|
| `angle_tol_deg_out_of_range` | angle_tol_deg must be within 0..=20 |
| `auto_constrain_needs_at_least_two` | auto-constrain needs at least two primitives |
| `primitive_fit_failed` | failed to fit a {} to these points |
| `length_tol_negative` | length_tol must be ≥ 0 |
| `no_primitive_could_be_fitted` | no primitive could be fitted |
| `noise_sigma_negative` | noise_sigma must be ≥ 0 |
| `symmetry_plane_has_no_normal` | symmetry plane {} has no normal |
| `symmetry_plane_is_not_a_plane` | symmetry plane {} is not a plane |
| `too_few_points_to_fit` | too few points to fit |

### quad

| Code | English template |
|---|---|
| `an_unstructured_layout_cannot_be_merged` | an unstructured layout cannot be merged; run quad.retopo with fewer quads |
| `crease_lines_must_be_interior_u` | crease lines must be interior: u in 1..{}, v in 1..{} |
| `creases_are_lines_of_a_structured` | creases are lines of a structured layout; use surface.from_curves for sharp edges |
| `merge_needs_even_quad_count` | merging 2 × 2 quads needs an even number of quads ≥ 2 each way |
| `value_out_of_range_1_500` | {} must be 1..=500 |
| `no_quad_layout` | no quad layout {} |
| `patches_stay_flipped_against_the_scan` | {} patches stay flipped against the scan after repair; retopologise again (fewer quads) or clean the region |
| `target_quads_out_of_range` | target_quads must be 1..={} |
| `target_quads_out_of_range_8_20000` | target_quads must be 8..=20000 |
| `height_field_not_evaluated` | the height field could not be evaluated |
| `the_layout_has_more_than_max` | the layout has more than max_patches = {} quads |
| `the_layout_has_non_finite_coordinates` | the layout has non-finite coordinates |
| `the_layout_has_quads_with_missing` | the layout has quads with missing edges |
| `layout_inconsistent` | the layout is inconsistent (normals or face ids) |
| `the_layout_would_exceed_quads` | the layout would exceed {} quads |
| `the_layout_would_exceed_quads_per` | the layout would exceed {} quads per direction |
| `the_region_has_too_few_points` | the region has too few points |
| `the_region_is_not_one_patch` | the region is not one patch over a plane (it folds or is degenerate); split it |
| `region_no_longer_covers_layout` | the region no longer covers the layout |
| `too_few_triangles_to_retopologise_need` | too few triangles to retopologise (need 20) |

### refit

| Code | English template |
|---|---|
| `face_cannot_be_refitted` | face {} cannot be refitted: {} |
| `face_does_not_exist_faces` | face {} does not exist ({} faces) |
| `face_is_listed_twice` | face {} is listed twice |
| `max_angle_out_of_range` | max_angle must be below 180 degrees |
| `no_parameter_available` | no parameter `{}`; available: {} |
| `no_scan_point_lies_within_max` | no scan point lies within `max_distance` of the body: is the scan aligned to it? |
| `only_a_body_of_one_shell` | only a body of one shell is refitted (not several solids or cavities) |
| `too_many_params` | {} parameters; at most 64 can be refitted at once |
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
| `body_made_by_feature_history` | this body is made by a feature history (a replay would undo the edit): use body.refit_features |

### region

| Code | English template |
|---|---|
| `box_corners_invalid` | a box needs finite corners, with min at most max on every axis |
| `a_sphere_needs_a_finite_centre` | a sphere needs a finite centre and a positive radius |
| `give_at_least_one_region` | give at least one region |
| `give_at_least_two_regions` | give at least two regions |
| `give_exactly_one_of_triangles_sphere` | give exactly one of triangles, sphere or box |
| `max_angle_deg_out_of_range` | max_angle_deg must be in (0, 180) |
| `no_surface_of_at_least_triangles` | no surface of at least {} triangles was found in the {} triangles of the regions; they are kept as they were |
| `no_triangles_given` | no triangles given |
| `noise_must_be_a_positive_number` | noise must be a positive number of millimetres |
| `regions_of_different_meshes_merge` | regions of different meshes cannot be merged |
| `regions_of_different_meshes_cannot_be_resegmented` | regions of different meshes cannot be resegmented together |
| `rings_too_few` | rings must be at least 1 |
| `the_regions_hold_no_triangles` | the regions hold no triangles |
| `the_selection_holds_no_triangles` | the selection holds no triangles |
| `the_triangles_must_be_a_non` | the triangles must be a non-empty, proper part of the region |
| `tolerance_or_angle_invalid` | tolerance must be positive and the angle finite |
| `triangle_is_out_of_range_mesh` | triangle {} is out of range (mesh has {}) |

### scan

| Code | English template |
|---|---|
| `min_share_out_of_range` | min_share must be above 0 and at most 1 |

### section

| Code | English template |
|---|---|
| `a_stack_of_more_than_one` | a stack of more than one plane needs a non-zero step |
| `count_out_of_range` | count must be between 1 and {} |
| `start_and_step_must_be_finite` | start and step must be finite (mm) |
| `the_planes_need_a_finite_origin` | the planes need a finite origin and a non-zero, finite normal |
| `tolerance_must_be_zero_or_positive` | tolerance must be zero or positive (mm) |

### session

| Code | English template |
|---|---|
| `kernel_error` | {} |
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
| `angle_tolerance_degrees_out_of_range` | angle_tolerance_degrees must be in (0, 20] |
| `constraint_does_not_exist` | constraint {} does not exist |
| `coordinates_must_be_finite` | coordinates must be finite |
| `dimension_expression_failed` | dimension (`{}`): {} |
| `no_lines_or_arcs_fitted` | no lines or arcs could be fitted to the section |
| `no_lines_or_arcs_fitted_to_section` | no lines or arcs could be fitted to the section: {} |
| `no_sketch` | no sketch {} |
| `noise_sigma_invalid` | noise_sigma must be finite and not negative |
| `expression_not_allowed_here` | only a length, distance, radius or angle takes an expression |
| `plane_definition_invalid` | plane needs `normal`, or `x` and `y`, finite and non-degenerate |
| `point_does_not_exist` | point {} does not exist |
| `radius_must_be_positive` | radius must be positive |
| `section_plane_invalid` | section plane must be finite with a non-zero normal |
| `plane_misses_mesh` | the plane does not cut the mesh |
| `the_sketch_would_be_too_large` | the sketch would be too large |

### stream

| Code | English template |
|---|---|
| `error_then_restore_failed` | {}; {} |
| `cannot_read_the_units_record` | cannot read the units record: {} |
| `cannot_read_units_record` | cannot read the units record of the store: {} |
| `cannot_record_the_units` | cannot record the units: {} |
| `cannot_replace_the_units_record` | cannot replace the units record: {} |
| `cannot_restore_the_units_record` | cannot restore the units record: {} |
| `chunk_stores_need_files` | chunk stores need files, which the browser build does not have |
| `out_of_core_import_needs_files` | out-of-core import needs files, which the browser build does not have |
| `path_and_store_dir_empty` | `path` and `store_dir` must not be empty |
| `store_dir_must_not_be_empty` | `store_dir` must not be empty |
| `the_units_record_of_the_store` | the units record of the store is too large to replace: remove it first |

### surface

| Code | English template |
|---|---|
| `gap_tolerance_out_of_range` | gap_tolerance must be positive, at most 1000 mm |
| `max_control_out_of_range` | max_control must be {} to {} |
| `max_flatten_triangles_too_large` | max_flatten_triangles must be at most {} |
| `too_many_interior_points` | at most {} interior points are accepted, not {} |
| `interior_point_not_finite` | point {} is not finite |
| `interior_point_weight_invalid` | point {}: weight must be positive, at most 1e6 |
| `not_a_body_or_surface` | {} is a {}, not a body or a surface |
| `side_face_missing` | side {}: the body has {} faces, there is no face {} |
| `side_needs_face_polyline` | side {}: give `face` (a polyline side has no face of its own) |
| `side_edge_face_missing` | side {}: the edge names a face the body does not have |
| `side_needs_face_shared_edge` | side {}: give `face` (the edge has {} faces) |
| `side_point_count_invalid` | side {} has {} points; 2 to {} are accepted |
| `side_point_not_finite` | side {} has a point that is not finite |
| `outline_side_count_invalid` | an outline has 1 to {} sides, not {} |
| `side_edge_missing` | side {}: {} has {} edges, there is no edge {} |
| `side_source_invalid` | side {}: give `body` and `edge`, or `points` (not both, and not neither) |
| `side_without_length` | side {} has no length |
| `sides_empty` | `sides` is empty |
| `at_most_spheres_and_boxes` | at most {} spheres and {} boxes |
| `degree_out_of_range` | degree must be 1..=5 |
| `edge_of_could_not_be_sampled` | edge {} of {} could not be sampled |
| `exclude_boxes_corners_must_be_finite` | exclude_boxes: corners must be finite and `min` not above `max` |
| `exclude_spheres_centre_must_be_finite` | exclude_spheres: centre must be finite and radius zero or more |
| `exclude_triangles_at_most_indices` | exclude_triangles: at most {} indices |
| `exclude_triangles_triangle_out_of_range` | exclude_triangles: triangle {} out of range |
| `fit_failed_with_note` | {}; note: {} |
| `give_region_or_mesh_and_optionally` | give `region`, or `mesh` (and optionally `triangles`) |
| `give_region_or_mesh_not_both` | give `region` or `mesh`, not both |
| `solid_cannot_be_sewn` | {} is a solid; only sheets are sewn |
| `is_not_a_surface_or_sheet` | {} is not a surface or sheet body |
| `max_piece_angle_out_of_range` | max_piece_angle must be between 10 and 80 degrees |
| `max_pieces_out_of_range` | max_pieces must be 1..={} |
| `no_piece_of_the_region_could` | no piece of the region could be fitted: {} |
| `no_surface_could_be_fitted` | no surface could be fitted |
| `no_surfaces_to_sew` | no surfaces to sew |
| `objects_to_sew_at_most` | {} objects to sew; at most {} |
| `outline_tolerance_out_of_range` | outline_tolerance must be between 0.001 and 10 mm |
| `region_not_single_patch_over_plane` | the region is not a single patch over its plane (it folds or is degenerate); split it, or set `split` to fit it as several height-field pieces |
| `side_edge_not_sampled` | side {}: edge {} of {} could not be sampled |
| `the_mesh_has_too_many_triangles` | the mesh has too many triangles |
| `the_sides_do_not_close_side` | the sides do not close: side {} ends {} mm from the nearest end of side {}, at ({}, {}, {}); gaps up to gap_tolerance = {} mm are closed |
| `tolerance_out_of_range` | tolerance must be above 0 and at most {} mm |
| `too_few_points_for_a_surface` | too few points for a surface (need {}), after the exclusions |
| `triangles_with_region` | `triangles` goes with `mesh`, not with `region` |
| `triangles_needs_mesh` | `triangles` needs `mesh` |

### working

| Code | English template |
|---|---|
| `mesh_has_a_working_copy_already` | mesh {} has a working copy already; promote or discard it first |
| `mesh_has_no_working_copy_start` | mesh {} has no working copy; start one with mesh.working_begin |
| `working_copy_distance_needs_triangles` | mesh {}: the working copy and the original both need triangles to measure a distance |

### wrap

| Code | English template |
|---|---|
| `continuity_must_be_g1_or_g0` | continuity must be "g1" or "g0", not "{}" |
| `crease_deg_out_of_range` | crease_deg must be within 1..={} |
| `max_patches_out_of_range_12` | max_patches must be 12..={} |
| `refine_must_be_adaptive_or_uniform` | refine must be "adaptive" or "uniform", not "{}" |
| `the_mesh_is_empty_or_invalid` | the mesh is empty or invalid |
| `the_scan_gave_no_patches` | the scan gave no patches |
