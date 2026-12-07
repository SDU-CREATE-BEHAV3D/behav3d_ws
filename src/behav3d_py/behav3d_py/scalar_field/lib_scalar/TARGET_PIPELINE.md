# Shared target generation: desktop and ROS

`target_pipeline.TargetPipeline` owns source resampling/selection, displacement,
orientation, cone constraints, target rules, endpoint collision checks, angular
search, neighboring-source retries and batch-loss accounting. It imports no
ROS, Qt or DDS modules. Settings are defined in `target_settings.TargetSettings`.
All geometry inputs use metres in one consistent analysis frame.

The workbench's `Session.prepare()` supplies the current goal/scan, calls this
pipeline, then handles DDS, snapshots and display. Its former geometry modules
are compatibility imports. `fields_node` supplies the real reconstructed scan,
calls the same pipeline, then writes the existing YAML/PLY outputs. The
orchestrator and `PrintSession` retain scanning, planning, extrusion, fault
handling and execution logging. Added-obstacle placement remains a workbench
utility; the resulting merged scene is just an input to the core.

## ROS modes and configuration

The normal, fault and periodic-fault geometry-representation sequences reload
their corresponding YAML before generating each cycle. Generation settings are
sent to `fields_node` through the existing remote-parameter mechanism; the
`GeneratePrintCandidates` service type is unchanged.

Supported ROS modes: `z_lift`, `gradient_lift`, `gradient_walk`,
`contour_heat_lift` (occupied-vertex orient field). Contour-tangent mode remains
desktop-only and is rejected by both the ROS sequence and field service.

`print_mode: dots` supports orient-field mode: it exports one endpoint and its
generated tool axis per bead. `segments` exports start/end pairs. The legacy
`oriented_targets_enable` toggle cannot disable orientation in orient-field or
gradient-walk mode. `oriented_tangent_sign` controls sequence-gradient direction
and the orient-field fallback; it does not reverse valid orient-field vectors.
Cone clamping limits tilt from analysis-frame +Z (a semi-angle, default 40 degrees
in the sequence configs). With field displacement enabled, the clamped source
axis also determines the initial displacement. Export yaw rotates both positions
and axes about Z; it is a frame conversion, independent of the cone tilt limit.

`candidate_normal_continuity` repairs a greater-than-60-degree difference between
the start/end axes of an individual lifted segment. It adopts their average axis
and adjusts the endpoint; it does not average different beads or reject targets.
The default orient-field displacement uses one axis for both ends, so this rule
normally has no effect in that mode.

Relevant keys in each `geometry_representation*_scan_print_loop_config.yaml`:

| Setting | Meaning |
| --- | --- |
| `candidate_mode` | Candidate strategy; use `contour_heat_lift` for orient field |
| `candidate_source_spacing_mm` | Arc-length sampling step, default 3 mm; includes open endpoints |
| `candidate_source_separation_mm` | Fixed-mode selected-source spacing along the contour |
| `candidate_endpoint_separation_mm` | Fixed-mode final 3D endpoint spacing; zero disables this distance gate |
| `candidate_normal_continuity` | Existing optional target continuity rule |
| `candidate_orientation_heat_t` | Orient-field heat coefficient |
| `candidate_orientation_smoothing` | Vector smoothing iterations, 0–50 |
| `candidate_orientation_boundary_seeds` | Add active open-edge initial temperatures in orient-field mode; ROS default true |
| `candidate_orientation_boundary_seed_value` | Initial temperature at finite phi > 0 boundary vertices; ROS default -0.25 |
| `candidate_orientation_field_displacement` | Use field orientation for initial source displacement; false changes final axes only |
| `candidate_orientation_auto_update` | Recalculate once for each new cycle directory |
| `candidate_orientation_automatic_trigger` | IAARC geometry loops: refresh once per scan while its insertion flag is true; overrides unconditional auto-update |
| `candidate_orientation_update_id` | Increment to refresh the held field on the next generation request |
| `oriented_clamp_to_cone`, `oriented_cone_max_tilt_deg` | Shared cone controls |
| `use_collision`, `collision_threshold_mm` | Enable full-tool FCL checks and minimum surface clearance |
| `collision_angle_step_deg`, `collision_max_angle_deg` | Alternating angular search; max 0 checks the nominal orientation only |
| `collision_retry_neighbors`, `collision_neighbors_per_side` | Retry -1,+1,-2,+2… samples after the original source fails |
| `collision_extruder_mesh_path` | COLLADA tool model in its registered model frame |
| `collision_workcell_xacro_path` | Optional asset lookup; empty finds the sibling workcell Xacro |

The existing count, height, widths/overlap, gradient-walk and tangent settings
also remain active. Width-field mode continues using pairwise width/overlap
spacing instead of the two fixed-mode thresholds. Current configs contain only
the two explicit separation controls. Old configs can still supply
`candidate_bead_separation_mm` as a fallback for absent/negative separation keys;
this compatibility key is not required or forwarded as a third runtime control.

The orient field starts at temperature 1 on occupied vertices (finite phi <= 0)
and 0 on all others. Its shared `MeshVectorHeatSolver` diffuses signed initial
values using scalar extension over every vertex, including zeros. Tool axes
follow the negative temperature gradient (hot to cold), then vector smoothing
and the cone apply. Optional active open-edge seeds start at the configured
temperature. ROS enables them by default with -0.25; the desktop starts disabled
with a configured value of -1. Occupied boundary vertices retain initial value 1.
Seed values are initial conditions, not pinned temperatures or post-solve
scalar overrides. No distance reconstruction or scalar normalization is used.

The orient field is computed on first use and after a goal change. With auto
update off, it is retained across cycles and mode switches until the update ID
changes. Changing heat/smoothing settings alone does not recalculate a held
field; this also applies to the two boundary-seed settings. These controls are
reloaded and forwarded with the other generation settings before each cycle.
The service uses the output cycle directory as the cycle identifier;
direct clients using auto-update must supply distinct directories per cycle.
Contexts are scoped to the capture session and goal content; switching either
resets them. A fields-node restart computes a fresh field on first use.

On `IAARC`, the optional insertion trigger only applies to `contour_heat_lift`.
It pairs `/behav3d/insertion/state` with the exact input scan, with that scan's
persisted insertion report as a fallback. False or missing state retains the
held field; explicit manual updates and first-use/goal resets remain active.
The trigger is an adapter concern and introduces no ROS dependency into the core.
See `docs/IAARC_ORIENTATION_TRIGGER.md` for the geometry-loop configuration.

## Preserved segment, frame and collision conventions

- `candidate_segment_start_offset_mm` still advances the start of gradient-lift
  segments toward the endpoint. It also applies to orient-field segments.
  Dots and gradient-walk retain their existing handling. Neighbor-generated
  segments receive the same start adjustment.
- Target YAML shape, mm conversion, `volume_mm3`, `candidate_volume_factor` and
  execution remain in the ROS adapter. The shared core does not command motion
  or extrusion. ROS print mode and DDS deposition fraction remain independent.
- Collision checks include the whole tool, including the nozzle, only at the
  bead-generating endpoint. The old TCP exclusion, segment collision sampling
  and contour-exclusion-radius recovery are superseded. There is no additional
  endpoint-phi or reprojection-distance rejection in collision orientation
  search; existing gradient-walk rules are retained.
- Both adapters use the original registered checker transform:
  XYZ `(-0.00551, 0.47304, 0.0822)` m, RPY `(1.5641113421, 0, 0)` rad.
  The current Xacro TCP does not replace that calibration.
- The existing ROS export yaw is preserved. Tool pose construction accounts
  for that execution frame's fixed-reference roll before checking against the
  analysis-frame scan. The shared tool transform is also used by the phantom.
  No extra world/analysis transform is baked into the YAML a second time.

Each candidates folder receives `generation.json` with the effective settings,
orientation/collision metadata and batch accounting. Orient-field snapshots are
deduplicated under the capture session's `field_loop/inputs/`. Existing YAML,
PLY, config snapshots and print manifests keep their locations and roles.

## ROS deployment and checks

Use the Python interpreter belonging to the existing ROS installation. The
geometry extra installs no Qt or DDS dependencies:

```bash
# From behav3d_ws, inside the environment used by the ROS nodes:
python3 -m pip install -e 'src/behav3d_py[targets]'
python3 -c 'import open3d, potpourri3d, fcl, collada, trimesh'
colcon build --symlink-install --packages-select behav3d_py behav3d_sense behav3d_orchestrator
source install/setup.bash
```

Keep the existing launch and sequence commands. This change does not require
rebuilding ROS interfaces. Do not copy the Windows venv into the ROS machine or
replace ROS's Python version. Validate with the real scan/frame configuration
and a non-printing run before executing a physical experiment.

Windows validation exercises the actual Python field-service callback and
config methods with ROS transport stubs, compares desktop/service targets,
checks held/manual/automatic updates and export frames, and runs native desktop
workflows. It does not execute ROS services, robot planning or hardware on Windows.
