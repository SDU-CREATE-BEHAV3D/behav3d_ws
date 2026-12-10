# J1 Desktop Workbench

For a fresh machine, follow [the short installation guide](INSTALL.md).

Target geometry is implemented in the shared `lib_scalar.target_pipeline` used
by both this workbench and the ROS field service. The workbench retains DDS,
scene editing, persistence and representation; its geometry modules are import
facades. See [the shared-pipeline and ROS configuration guide](../../../src/behav3d_py/behav3d_py/scalar_field/lib_scalar/TARGET_PIPELINE.md)
in the repository for the per-cycle settings and integration contract.

A persistent simulation session using PyVista/VTK, PyVistaQt, PySide6 and DDS
visualization helpers. Uses the existing `behav3d` environment; no ROS or web
server is required. Optional collision checking uses `python-fcl` and `pycollada`,
included in the requirements. Production text and the UI
are in English, including numeric formatting.

## Launch from any PowerShell directory

```powershell
& "C:\Users\luh\.codex\.chatgpt-projects\g-p-6ad757565ed48191b7bb8407af97751a\behav3d_sim\run_workbench.cmd"
```

The existing `run_simulation.cmd` launcher retains the reference loop.

## Controls

In **Fixed mode only · mm**, **Source separation** controls the minimum distance
along the contour between selected candidate sources. **Minimum endpoint
separation** independently controls the final 3D endpoint distance, both before
and after collision search. Editing only the endpoint threshold keeps the
generated sources and their initial displacements unchanged. Neighbor retries
also use the source threshold for arc-length spacing and the endpoint threshold
for 3D spacing. Both built-in defaults are 38 mm. Old defaults/states containing
one `separation_mm` initialize both new fields to that value; explicitly saved
new values take precedence. Saved history geometry is not regenerated.

**Source sampling step** (default 3 mm) is the interval between possible sources
on the contour; it is separate from the distance between selected sources.
Width-field mode retains its width/overlap-dependent spacing for both stages,
so the two fixed-mode separation controls are disabled there.

When a preview is shorter than requested, one **Batch shortfall** line reports
requested → generated → accepted counts and only nonzero causes: too few
eligible contour samples, source arc-length spacing (fixed or width-field),
the existing gradient-walk final-phi rule, 3D endpoint spacing after target
displacement, unresolved collision/orientation search after any neighbor
retries, and endpoint spacing after that search. Loss counts sum to the missing
beads. Full batches receive no extra line; individual source rejections remain
in the collision inspector. These are counters only: candidate selection and
rules are unchanged, with no second generation pass. The compact accounting is
also retained with accepted-cycle input metadata and, for short previews, the
existing candidates-finished telemetry record.

**Clear beads** restarts at cycle 0 with the current goal, scan, added mesh
placements, parameters, display options and camera. It clears DDS deposits,
accepted target history and the timeline for the new run. Previous output files
remain in their session folder; the restarted run uses a new folder. Imported
target overlays remain available. Manually held orientation fields are retained;
automatic mode recalculates for the restarted cycle when needed. Current domain
settings apply to the clean run. Clear beads is available in Live view between
operations; pause a run before restarting.

**Orientation · all modes** contains the shared **Clamp orientation to cone**
switch and **Cone angle (degrees)**, measured from world +Z. The same settings
are used across strategies; walk-specific settings are listed separately.

### Contour tangent orientation (minimal experiment)

Select **Mode: contour_tangent_lift**. Source sampling and priority use the
original sequence-field selection. Both displacement and tool axes come
directly from the interpolated phi contour;
no orientation heat field or snapped goal-vertex seeds are calculated.

Each contour segment supplies a tangent and its perpendicular within the goal
surface (the co-normal). The existing piecewise-linear phi selects the sign
toward available space. **Contour averaging window (mm)** averages these outward
directions over a centered arc-length span on the same branch; default **40 mm**.
Increase it to soften local peaks, or use **0** for the local perpendicular.
Weights use segment lengths, so triangle density does not weight the average.
Endpoints use the available part of the window. Closed curves wrap across the
seam, with the window capped at half the loop length to avoid full-loop
cancellation. Branches stop at junctions and are never averaged together.

The average is projected onto the source tangent plane and any inward component
relative to local phi is removed; cancellation falls back to the local outward
co-normal. Each target uses its selected contour source to identify the branch,
then lifts from that source by `bead height * direction`. The world-Z cone,
if enabled, is applied to the source direction before displacement. The same
axis is retained at both endpoints. Existing target rules run afterward on
the new positions, so endpoint spacing can remove a different subset of targets.
Candidate/path overlays, DDS previews, YAML and history use these positions.
Undefined source directions use the legacy source axis for the lift. No collision check is implied
by the local phi sign; phi still uses the existing vertical-clearance model.

Layers **Contour orientation · vectors**, **samples**, and **tangents** show
orange tool directions, yellow contour samples, and optional teal tangents.
Arrows are on the contour, with a small camera-facing offset for visibility;
they show the unclamped source directions. Source spacing controls display
sampling as well as the existing candidate sources; the averaging window is
independent. Goal colors continue to show sequence. Each cycle recomputes contour frames
and reuses the goal-query acceleration structure.

The heat experiment remains available separately as `contour_heat_lift`, below.
Each mode retains its own parameters when switching; accepted target axes and
positions remain recorded in state/history.

This experiment uses one constant axis per bead. The optional shared collision
filter can search alternative orientations after the nominal target rules.
As in existing modes, YAML target Z also orients the bead in DDS; tool and
material axes have not yet been separated. Saved target axes and parameters
are used by state/history playback. Existing modes remain unchanged.

### Load a precomputed sequence field

Use **Load sequence field...** in the top toolbar to select a saved field NPZ.
The file supplies the goal geometry, placement and existing sequence scalars;
loading does not recalculate its sequence heat. Both current editor exports
and legacy field-state NPZ files are accepted. Invalid/incomplete files fail
before replacing the active field. The operation retains accepted beads and
the environment, invalidates the preview and calculates a fresh orientation
field on its next use. Width-field mode resets to fixed width when the goal
changes, as with Save and use in the field editor. **Save defaults** retains
the newly loaded input for the next launch.

### Occupied-vertex heat orientation (comparison)

Select **Mode: contour_heat_lift**; the mode identifier is retained for existing
settings. Its orientation heat sources are now **all occupied goal vertices**:
finite `phi <= 0`, including the zero boundary. Missing scan readings (NaN or
infinity) are excluded. This uses the existing vertical-clearance phi model,
not a new DDS voxel-occupancy query. No contour sampling or nearest-vertex
snapping is used to select these heat seeds. The implementation is isolated in
`heat_orientation.py`; the original sequence field still selects candidates.
Each update starts from a vertex temperature distribution at `t = 0`:
occupied vertices are **1** and all other vertices are **0**. Optional active
open-edge seeds use their configured initial temperature (default **-1**).
The scalar diffusion operation of Potpourri3D's `MeshVectorHeatSolver` receives
**every vertex**, including the zeros. It diffuses the signed values and an
all-ones indicator and divides the results, as defined by its
[Vector Heat Method scalar extension](https://geometry-central.net/surface/algorithms/vector_heat_method/#scalar-extension).
The result is a diffused temperature field, not a normalized distance field.
There is no distance/Poisson reconstruction, scalar min-max normalization, or
post-solve overwrite of seed values. These are initial temperatures, not fixed
Dirichlet boundary conditions.

Axes follow **negative temperature gradients** (hot to cold), so an occupied
region at 1 sends axes toward the initially cooler available surface. Cold
open-edge seeds can attract this flow toward the goal boundary.
**Heat time coefficient** defaults to 2000 and **Vector smoothing steps** to 8.
The coefficient controls diffusion time (`t_coef * mean_edge_length**2`);
set smoothing to 0 to inspect raw heat-flow directions. Smoothing averages tangent
vectors on the available side. Scalar values are not
changed by vector smoothing, and heat solvers are cached per goal/coefficient.

The field is calculated automatically on first entering this mode. With
**Auto-update every cycle** off (default), it remains fixed across cycles,
scene changes and mode switches. Enable that checkbox to recalculate once when
preparing each new cycle; repeated previews within the same cycle reuse it.
Disabling it retains the latest field. Press **Update orientation
field** between cycles to recalculate from currently occupied vertices. Heat
time and smoothing settings apply to the field only on
this update; the panel identifies pending settings and the cycle of the last
calculation. Source spacing affects candidate sampling, not these heat seeds, and
the cone/displacement switch apply immediately to the held vectors. Replacing
the goal automatically calculates a new field because its mesh may differ.
A calculation with no occupied vertices remains held as an undefined field
until updated; undefined axes fall back to the legacy direction. Unseeded
connected components are excluded. A fully occupied component has a constant
temperature of 1 and no available direction.

Each calculation stores one compact NPZ in session inputs, shared by subsequent
cycles, with its version and calculation settings recorded in history. Only
the current field stays cached in memory. Save/open state preserves the exact
held scalar, vectors, seeds and display mask without solving them again.
The look-ahead operation and its control have been removed. Older settings
ignore that parameter. A previously saved field remains held as recorded;
the panel asks for Update if its snapshot uses an older calculation method or
includes look-ahead. The next manual or automatic recalculation uses the initial
temperature distribution and local vector smoothing.

By default **Use field for source displacement** is on: sample the field at
the contour source, apply the optional world-Z cone, and displace by bead height
along that same axis before existing target rules run. This provides a
source-displacement comparison with `contour_tangent_lift`. Disable this option
to reproduce the earlier final-axes-only experiment: sequence-gradient placement
and existing target rules run first, then the field changes final target axes.

Layers **Orientation field · vectors**, **seeds**, and **heat** visualize the
unclamped smoothed field, mapped seeds, and scalar distribution. They are
cleared when switching modes. Seeds are hidden by default and can be enabled
independently in the layer list. Previously saved fields with contour seeds stay
held when opened; the panel identifies them and asks for Update to use occupied
vertices. The temperature diffusion is still an approximation and vector averaging and
final barycentric interpolation can still produce local artifacts. This is a
comparison mode. The shared collision filter is available independently.
Saved defaults and states retain both modes and their separate parameters.

#### Goal open-edge outline (display only)

**Goal open edges** draws a dark-gray outline around topological boundary
edges (edges incident to exactly one triangle). It starts disabled and remains
independent of the triangle wireframe, scalar colors and cold-seed selection.
It neither modifies the mesh nor changes raycasting or target generation.

#### Orientation vector spacing (display only)

**Vector length (mm)** defaults to **14.4 mm**, 10% shorter than the earlier
16 mm arrows. It changes glyph size only. **Vector display spacing (mm)**
defaults to **15 mm** and changes live. A small
greedy KDTree filter retains active vertices with valid, nonzero field vectors
and excludes neighboring arrow origins within the configured **3D distance**.
A fixed goal-wide random order keeps redraws reproducible and avoids patterns
from mesh vertex indices. The previous index-stride/approximately-400-arrow
limit is replaced by this distance control. Larger spacing shows fewer arrows.

Arrows still use existing vertex vectors; no interpolation or field solve is
needed. This is a minimum separation rather than an exact lattice. Nearby
surface sheets can suppress each other's arrows because the distance is
Euclidean, not geodesic. The setting is retained by Save defaults and Save state
and changes no candidates, targets or simulation geometry.

#### Orientation tilt colors (display only)

Enable **Orientation field · tilt colors** in the layer list for an alternative
view of the held field. It colors the angle to world +Z with the reference's
turquoise–white–violet palette: negative tilt, vertical, positive tilt. The
legend defaults to **-45 / 0 / +45 degrees**. **Tilt color range (+/-)** changes
that symmetric range; larger magnitudes use the end colors. The range and layer
visibility are retained by Save defaults and Save state.

The angle magnitude includes all three vector components. Its sign follows the
goal's dominant horizontal PCA axis, with the largest world component positive:
+X for an XZ wall, +Y for a YZ wall. It is independent of the camera and face
winding. Zero/undefined vectors are omitted. These are the same held field
vectors shown by the arrows, before per-target cone and collision adjustments.
The original arrows remain independently available. Heat and tilt surfaces
switch each other off to avoid overlapping scalar colors on the same triangles.
This changes display only: no field solve, candidate generation or DDS update.

#### Active open-edge seeds

In **Occupied heat orientation**, **Use active open-edge seeds** assigns a
custom **initial temperature** to topological boundary vertices with finite
`phi > 0`. The checkbox defaults to off; **Open-edge seed value** defaults to
**-1**. Occupied boundary vertices retain their initial value of 1.
Unknown/no-hit vertices are excluded from both seed sets.

All remaining vertices start at 0. The signed initial values participate in
Vector Heat Method scalar diffusion, so changing the boundary temperature
influences the surrounding field. The values at seeds are allowed to evolve;
they are not reset to 1 or -1 after diffusion. Vectors follow `-gradient(T)`,
then the existing vector smoothing and orientation cone apply. The sequence
field and its source priorities are unchanged. Changes follow the existing
held-field policy: press **Update orientation field** or wait for the next
enabled per-cycle update. Save defaults / Save state retain the controls and
the actual field; the heat display range includes the initial seed values.

### Optional tool collision checking


For inspection, enable **Layers → Collision checks · tool phantom**. The
**Collision debug · display only** panel selects a source candidate and each
orientation attempt, including rejected candidates. It displays the complete
tool at the exact endpoint pose used by the checker, with adjustable opacity
(default 0.20). Red means collision or insufficient separation; green means
clear. A small sphere marks the endpoint. One tool mesh is displayed at a time;
changing selection, visibility or opacity does not recalculate candidates or
reset the camera. The selected candidate's final disposition, attempt reason
and measured clearance (when available) appear below the selectors.

Attempts outside the cone or other remaining goal constraints have
an explanation but no tool phantom, since those poses never reached the
collision checker. The panel also reports how many candidates were removed by
the original endpoint spacing before collision checking. Checked candidates
removed by final spacing are labelled separately. Attempt records are saved
with the cycle inputs; the mesh is shared across poses rather than copied per
attempt. The overlay shows the actual tool surface; minimum separation remains
a distance threshold, not an inflated display mesh.

Enable **Collision checking · all modes → Enable collision checking**. It is
off by default and does not change candidate generation or existing scalar/rule
modules. FCL checks the complete tool triangle mesh, including the nozzle,
against the current scan, accepted DDS surface and added obstacles, **only at
the endpoint pose that generates the bead**. This applies to the nominal target
and every searched orientation, for both line and dot mode. There is no
TCP exclusion region. Triangle intersections are checked directly; positive
clearance uses minimum triangle-surface distance. Watertight connected
components also receive an inside/outside containment test; open surfaces do
not define a solid interior.

**Workcell Xacro** selects the live `workcell_macro.xacro`. In a repository
checkout this is found automatically under
`src/custom_workcell/ur20_workcell/urdf/`. The local standalone installation
stores its selected path in local defaults. Every preview reads the file;
changes rebuild the checker. Placement uses the **original checker's registered
translation and rotation** from `lib_scalar.extruder_collision`: XYZ
`(-0.00551, 0.47304, 0.0822)` metres and RPY `(1.5641113421, 0, 0)` radians.
The full inverse transform places that registered nozzle TCP at the target
endpoint. It does not place the mesh origin at the target or substitute the
current robot TCP from Xacro. The checker and phantom share the same placement
method and existing target-roll convention. The tool mesh and scale are read
from the `clay_extruder` collision element; URDF attachment/collision offsets are
not baked into the model. **Tool mesh override** accepts another COLLADA file
expressed in the original collision mesh frame. Intrinsic COLLADA scene
transforms and declared units are retained. The ROS planner and workcell files
are unchanged.

Controls:

- **Minimum separation (mm)**: default 2; 0 checks intersection/contact only.
- **Angular step (degrees)**: default 5. Try nominal, +5, -5, +10, -10, etc.
- **Maximum deviation (degrees)**: default 30; 0 rejects blocked poses without
  searching. The exact limit is also tried when not divisible by the step.
- **Retry neighboring contour sources**: off by default. After all allowed
  orientations at an original source collide or fail the remaining geometric
  constraints, try nearby sources on its sampled contour branch.
- **Neighbors per side**: default 2; configurable from 1 to 100. Try -1, +1,
  -2, +2, etc., stopping at the first valid replacement. With 3 mm source
  spacing, this normally covers 3 and 6 mm per side; the endpoint interval can
  be shorter. Left/right follow the polyline order, not world axes. Open curves
  stop at endpoints; closed curves wrap without duplicate samples. A junction
  with no unique continuation is not traversed, and nearby disconnected lines
  are never used as neighbors.

**Goal escape · contour heat lift** is an optional rescue, off by default. It
requires `contour_heat_lift` and **Use field for source displacement**. After
the nominal endpoint and on-goal angular search fail, nearby contour samples
must have opposed, mutually converging **unclamped** orientation-field vectors
on the same goal component. Distant, parallel or diverging fronts do not trigger
the rescue. The search tilts the nominal tool axis toward both signs of the
local goal normal, using the existing **Angular step** and **Maximum deviation**.
It also respects the shared orientation cone. The source remains anchored and
the endpoint is recalculated one bead height along the new axis, retaining the
top-referenced bead's base at the contour. The endpoint is not reprojected onto
the goal. This preserves the nominal geometric contact convention; it does not
model material stability or robot approach/retraction paths.

- **Rescue converging fronts outside goal**: enable this experimental search.
- **Front detection radius (mm)**: default 30; maximum source-to-source distance.
- **Minimum opposing angle (degrees)**: default 120, before the cone clamp.
- **Maximum departure from goal (mm)**: default 15; bounds the endpoint's actual
  distance from the goal surface, independently of the angular limit.

Every valid rescue pose goes through the same endpoint-only FCL tool check.
The first clear pose is retained, subject to the existing endpoint-spacing
filter; otherwise ordinary neighbor retries or rejection continue. Neighbor
retries use the same rescue. **Collision checks · tool phantom** labels these
attempts **Goal escape** and shows departure, opposing angle and front distance.
A single **Goal escape** log line appears only when the rescue was attempted,
with tried/recovered/kept counts. Preview events are saved in `performance.jsonl`;
accepted cycles retain the settings and individual attempts in
`step_XXXX/parameters.json` and `history.jsonl`. Saved defaults and `.b3dstate`
files retain these options; older files load with rescue disabled.

Each neighboring source regenerates the target with the current candidate mode,
orientation configuration and existing target rules; a held orientation field
is reused without recalculation. Its width is sampled again in width-field
mode. Angular collision search is then applied at that neighbor's endpoint.
Collision-free nominal sources have priority and keep their positions. Neighbor
retries check contour arc-length source spacing and 3D endpoint spacing against
those sources and any recovered targets. A sampled source cannot be reused.
Rejected sources are retried in their original priority order. Width-field
spacing uses the new width and configured overlap. Only candidates rejected by
collision search receive neighbor retries; earlier endpoint-spacing removals do
not. Debug attempts identify each signed neighbor step and source position,
and the log reports tried/recovered counts. Targets, widths, previews and saved
cycle data use the selected replacement geometry. Saved defaults/states retain
the checkbox and count.

Search rotates around the goal normal at the original contour source and moves
the target with that rotation, then projects onto the same goal component.
Candidates that jump to another component or violate the existing cone are
skipped. Projection onto the goal remains active without a distance-tolerance
rejection; the former goal-projection-tolerance setting is ignored when loading
old defaults or states and is no longer shown in the panel. Collision orientation search does not
apply an additional endpoint-phi occupancy/finite-value filter; the actual tool
mesh and scene determine intersection and minimum separation. Existing phi
usage in scalar analysis and candidate modes is unchanged. The
verified pose is not clamped or otherwise moved afterward. The original source
sampling/priority and spacing remain intact; endpoint spacing is checked again
after rotation. Blocked candidates are dropped when neighbor retries are off or
all allowed neighbors fail, so a batch may be shorter. No global source refill
is performed. Turning collision checking off restores
the original pipeline without constructing a collision checker.

This is an endpoint tool-versus-current-scene filter, not robot motion planning
or continuous swept-volume validation. Segment starts, intermediate poses,
the arm, approach motions and newly proposed deposits against later targets
within the same batch are outside its scope. The path sampling setting from
earlier versions is ignored when loading old defaults or states.

The preview log shows checked, rotated and rejected counts. Accepted-cycle
input metadata records per-candidate results, the registered checker calibration
and its complete placement matrix, the source robot TCP (marked as not applied), and hashed Xacro
and tool-mesh snapshots; shared geometry is stored once per hash. State archives
include those inputs. Reopened states use their saved geometry and the current
registered-checker placement convention; previous accepted-cycle records are retained.
select the live Xacro again to adopt subsequent workcell changes. Changing the
Xacro or mesh after preview requires regenerating candidates before accepting.
FCL geometry is cached across parameter edits and rebuilt when the scene or
tool inputs change; it is not accumulated per cycle.

### Visual cycle timeline

The slider below the viewport reviews cycle 0 through the last accepted cycle.
The rightmost position and **Live** return to the active simulation. Reviewing
does not rewind the simulator: edits and execution are disabled until Live is
restored, while camera navigation remains available.

Historical beads are reconstructed from each cycle's saved targets, recorded
widths/heights, tool axes and final line fraction. They are low-resolution,
individual nominal beads; line sweeps use a convex envelope through sampled
poses. They do not reproduce the fused voxel surface or its discretization and
must not be used for volume analysis. **Live** shows the actual DDS surface.
Scrubbing runs no DDS simulation or isosurface extraction, stores no historical
bead meshes and retains only the displayed reconstruction. Updates are debounced.

The goal input and added-mesh poses are read from accepted-cycle metadata.
Cycle 0 uses the scene before the first accepted batch. Changes made after the
last accepted cycle appear in Live. Goal inputs are snapshotted once per unique
file so visual history also survives Save/Open state. Older sessions can be
reviewed when their recorded input files are still available.

### Calculate field (first sketch)

Pause and wait for the current operation to finish, then open **Calculate
field…**. The editor uses the current environment, added STLs and accepted
beads as placement context. Editing or cancelling does not change the session.

1. Use **Load goal mesh…** for OBJ, STL or PLY; choose its units before loading.
   **Open field definition…** reopens an editor NPZ with its embedded geometry,
   settings, transform and seeds, even if the original mesh file is unavailable.
2. Position the goal with XYZ translation in mm and Euler rotation in degrees,
   or select **Move mesh** and drag the translation handles/rotation rings.
   Drag the **magenta cube** right/up to enlarge and left/down to shrink, or
   edit **Uniform scale factor** (1 = imported size). Colored cubes and
   **Scale X / Y / Z** stretch individual local mesh axes, following its rotation.
   Drag an axis cube away from the pivot to enlarge that axis and toward it to
   shrink it. Uniform scale preserves the current axis proportions. Rotation
   and scale use the mesh centroid as pivot; handles follow its transformed position after
   numeric edits and completed drags. Move mesh retains Rhino navigation:
   right-drag orbits, Shift+right pans, Ctrl+right zooms, and the wheel zooms.
   Scale factors must be positive; shear and reflection are not supported.
3. Set **Loop subdivision** before selecting seeds. Changing resolution clears
   the seeds. In **Select seeds**, left-click a vertex to Toggle/Add/Remove it.
   A positive selection radius selects nearby vertices in 3D; it can include
   the opposite side of a thin object. **Select bottom band** is a quick start.
   For continuous painting, choose **Paint seeds**, set **Selection radius**,
   and drag over the goal. **Left-click/drag always adds seeds**;
   **right-click/drag always removes seeds**. Painting over selected vertices
   with the left button retains them. The ring shows the world-space radius
   and turns red while erasing. The 3D brush includes back-side vertices within
   its radius. Click-selection options do not affect the brush. Switch to
   **Inspect** to orbit with right-drag. Painting updates the seed overlay without
   rebuilding the scene; calculate a new preview when finished.
4. Set the **Heat time coefficient** and optional field inversion, then click
   **Calculate preview**. Each connected mesh component needs a seed. Colors
   show normalized heat, blue arrows show its gradient, green spheres mark
   seeds, and the cyan line is phi=0 against the current scene. The solve runs
   in a worker thread. Translation, rotation and uniform scale retain normalized
   heat. Non-uniform scale invalidates heat and its solver; Calculate preview
   recomputes using the changed surface distances before Save and use is enabled.
   Saved distances account for scale and gradient arrows remain unit directions.
   Calculate again to update the phi preview after placement edits.
5. **Save and use…** writes a compatible, self-contained NPZ and loads a
   content-hashed session copy. The field must intersect the current scene.
   Accepted beads, environment, cycle count and camera are retained. The next
   preview uses the new goal. If width-field mode was active, it switches to
   Fixed; select a matching width map before enabling Field mode on the new goal.

**Save defaults** retains the chosen input for the next launch. **Save state**
retains the active editable field together with the simulation. Field changes
are recorded in the session's `field_changes.json`. Rectangle selection,
independent orientation and volume-aware extrusion are tracked in
`PLANNED_IMPROVEMENTS.md`.

### Adding an STL between cycles

Pause the run and wait for the current operation to finish. In **Scene inputs**,
choose **STL units** (Millimeters by default, or Meters) and click
**Add scene STL…**. The STL must already be positioned in world coordinates;
no automatic placement or scan yaw is applied. Open surfaces can be used.

The surface is added to the existing scan and accepted DDS surface for
raycasting. The previous preview is invalidated and recomputed against the
updated scene. Accepted beads, cycle numbers, goal heat, candidate/rule modules
and camera settings are retained. The import does not add DDS material or
expand the voxel domain. The existing DDS domain checks still apply to future
deposits. Hiding **Environment · scan + added meshes** affects display only.

Multiple STLs can be added. Each input is copied once by content hash into the
session's `inputs/` folder, and `scene_meshes.json` records its units, source,
hash and insertion cycle. Accepted-cycle metadata records the active scene
inputs. **Save state** includes the mesh assets; **Open state** rebuilds the
same raycasting scene even if the original STL has moved or been deleted.
**Export** includes the combined scene mesh and the scene manifest. Start a
new session to reset added meshes. **Save defaults** keeps startup preferences;
use **Save state** to retain inserted geometry.

Use **Move added mesh…** to reposition an imported STL between cycles. Select
the mesh, edit XYZ translation (mm) / rotation (degrees), or drag its 3D
handles and rings. The magenta cube and **Uniform scale factor** scale uniformly;
colored cubes and **Scale X / Y / Z** independently stretch the rotated local
mesh axes about the centroid. Scale factors must be positive, without shear or
reflection. The gizmo follows placement
edits; right-drag/Shift+right/Ctrl+right retain Rhino orbit/pan/zoom even after
using a handle. **Apply placement** replaces its old pose in the environment
and invalidates the preview so raycasting is recomputed. Other meshes,
accepted beads, cycle count and the main camera are retained. **Cancel**
discards the preview; switching the selected mesh also discards unapplied edits.
**Reset to imported placement** restores the original STL placement. Save/Open
state and Clear beads preserve applied transforms and scale; the source STL
file is never rewritten.

### Editing startup defaults

**Save defaults** stores the current batch parameters, new-session settings,
display controls, camera and active input paths in `workbench/user_defaults.json`.
The next launch reads that small local file. It does not save deposits or write
Python code; saved preferences are ignored by Git. Remove this JSON file to
return to `config.py`. Explicit launch arguments still override input defaults.

You can also edit `workbench/config.py` and restart the workbench:

The local built-in inputs now select `mesh/ScanMesh_simple_centered_30.stl` and
`mesh/fields/field_state_centered_30_subdiv1.npz`, with scan scale 0.001 and yaw 0.
The original field is `mesh/fields/field_state_centered_30.npz`. Its heat was
recomputed on `mesh/goal_field_original_mm_centered_30.obj`, using the bottom
1 mm as seeds and the existing heat solver with `t_coef=2000`. The matching
inverse-width map is `mesh/fields/width_field_inverse_heat_centered_30.npz`.
`mesh/fault_region.stl` contains the updated fault region; it does not affect
the heat field. Earlier field files remain available. The reference-loop
launcher reads the same saved input preferences. Front and Top frame the active
goal. Paper looks from +X/-Y and above, with world Z kept upright, and centers
the visible goal, scan base and beads with a margin around their projected bounds.

- `InputOptions`: `scan_mesh`, `scan_scale` and `scan_yaw` (degrees around Z).
  Use an absolute scan path or a path relative to the data/repository root,
  such as `mesh/ScanMesh.stl`. On Windows, absolute path strings can use forward
  slashes or a raw string, for example `r"C:\scans\new_scan.stl"`.
  The launch arguments `--scan-mesh`, `--scan-scale` and `--scan-yaw` override
  these startup preferences. Restart to load a different scan.
- `Parameters`: bead width/height, source sampling step, candidate count, independent source/endpoint separations,
  walk, orientation, clearance and deposition fraction.
- `SimulationOptions`: voxel size, threshold, surface step, domain padding and checkpoints.
- `DisplayOptions`: material, face/edge/phantom/domain opacity, camera controls,
  layer visibility, run count and SSAO settings. SSAO radius and bias are expressed in millimeters.

For example, set `contact_shading = False` to start without SSAO, or reduce
`ssao_radius_mm` to make its contact effect more local. Live panel edits affect
the current session; press Save defaults to retain them for the next launch.

`DisplayOptions` also contains `light_intensity` (overall multiplier), individual
`key_light_intensity`, `fill_light_intensity`, `rim_light_intensity`, and the bead
material coefficients `surface_ambient`, `surface_diffuse`, `surface_specular`
and `surface_specular_power`. Light directions are in `workbench/appearance.py`.
Lights are restored after every scene reset, because
PyVista's `clear()` removes them along with the actors.

**Light intensity** adjusts all three lights live. **Shade goal** defaults to off
(`goal_lighting = False`), preserving the unlit scalar colors independently of
scene lighting. SSAO remains a global screen-space effect, not a per-object
physical shadow switch. Disable Contact shading separately when comparing it.
There is no gamma/exposure control or tone-mapping stage at present; intensity
and material coefficients adjust lighting rather than gamma correction.

**Apply Arctic style** approximates a white CAD viewport: matte Arctic white
beads, upper key/fill/rim lighting, a white background and pale environment,
and blurred contact occlusion. It hides **Bead edges**, preserving the camera
and other analysis layers. **Contact strength** scales occlusion from 0 to 1;
**Contact radius (mm)** controls its spatial reach. The preset uses strength
0.55, radius 18 mm, bias 0.5 mm and 128 samples. The VTK occlusion pass is
refreshed when these controls change.

A fresh workbench starts with Arctic when no saved display preferences exist.
Existing local preferences take priority; use **Apply Arctic style** and
**Save defaults** to switch them to Arctic.

The preset changes display properties only. It does not smooth/move DDS
vertices, recalculate candidates or change deposited material. It approximates
the Arctic look with studio lights and screen-space occlusion; it does not add
a path-traced ground-shadow renderer. **Save defaults** retains the style for
the next launch; **Save state** retains it with that snapshot. Older states
restore their original appearance until **Apply Arctic style** is pressed.

- Editing a parameter pauses automatic execution, invalidates the old preview
  and prepares a new one after a 350 ms debounce.
- **Preview** recalculates candidates without depositing material.
- **Accept batch** applies the current preview. `N` works when the scene has focus.
- **Run** accepts the selected number of cycles, preparing a fresh preview after
  every batch. The default limit is ten cycles.
- **Pause**, or Space over the scene, prevents the next cycle from starting.
  An operation already in progress finishes normally.
- **Export** saves the combined scan, DDS surface, NPZ checkpoint, history and
  cumulative target YAML and viewport screenshot without closing the session.
- **Save captures** opens a dialog with **Current view**, **Front**, **Top** and
  **Paper** checkboxes, **Transparent background**, and a **Resolution scale**
  from 1x to 8x (default 2x). The dialog shows the resulting pixel dimensions;
  scaling keeps the viewport aspect ratio and camera framing. At least one
  view must be selected. The selected views become `current.png`, `front.png`,
  `top.png` and/or `paper.png` in a new
  `captures/cycle_XXXX_<timestamp>_<unique>/` folder inside the session output.
  Current view is captured before any standard view is applied. Visible layers
  and appearance are retained, and the original camera is restored afterward.
  RGBA PNGs contain a transparent background when enabled; otherwise they use
  the viewport background. No simulation checkpoints or meshes are exported.
  Options are remembered automatically when Save is pressed, in
  `user_defaults_captures.json` beside the startup preferences. They survive
  new sessions and opening states without requiring **Save defaults**. Cancel
  leaves the stored choices unchanged. Export's viewport PNG uses the last
  selected transparency option.
- Camera and layer settings persist between batches. **Paper view / frame scene**
  enables orthographic projection and centers the visible physical scene,
  including the scan base, accepted beads and visible batch preview. It keeps
  the current framing scale when sufficient and widens it only when needed to
  leave a margin around the projected geometry. Debug tool/domain actors do
  not enlarge this frame. Save captures uses the same Paper framing.
- **Front** looks toward +Y with Z up (the XZ elevation). **Top** looks down Z
  with Y up (the XY plan). Both are orthographic and frame the goal. Rotating
  from an exact top view first moves slightly off the pole to preserve a valid
  world-Z orbit basis.
- **Camera controls** defaults to **Rhino**: right drag rotates, Shift + right
  drag pans, Ctrl + right drag zooms, and the wheel zooms. Ctrl + Shift + right
  drag also rotates. These bindings work in the orthographic 3D paper view too.
  Rotation orbits around world Z, keeps the horizon upright and stops short of
  the poles. This matches Rhino's Z-axis orbit convention using VTK's terrain
  interaction style; it does not reproduce Rhino's complete camera engine.
  **VTK** restores the original gestures. Switching controls preserves the view.
- Scene updates preserve the live camera position, target, up vector, projection,
  field of view and zoom, including camera changes made while a worker is busy.
  Automatic framing happens only when creating a session. The Paper view button
  remains available for an explicit reset.
  Paper framing explicitly marks the camera as configured, and snapshots read
  the renderer camera directly to avoid PyVista's lazy default-view reset.

Next-batch controls include mode, count, source sampling step, source separation and minimum endpoint separation,
bead width and height, clearance, deposition fraction, walk parameters,
orientation and normal continuity. Changes affect future batches only.
Defaults remain 3 mm source spacing, 42 x 20 mm beads and one extra subdivision
of the stored goal field.

### Fixed and field-controlled widths

**Width mode** selects `fixed` or `field`. The panel explicitly marks the active
mode and disables the other mode's inputs:

- **Fixed mode only · mm**: Bead width, Source separation and Minimum endpoint separation. Uses the configured goal,
  including the extra subdivision in the standard launch.
- **Width field mode only · mm**: Width field NPZ, Minimum bead width, Maximum
  bead width and Within-batch overlap. Uses the original goal without the extra
  subdivision. The standard derived goal records its original file in
  `source_field_state`; custom unsubdivided goals are used directly.

Load an NPZ containing `width_norm` in `[0, 1]`, with one value per original goal
vertex in the same order. A map for the subdivided goal is rejected rather than
silently transferred. The loader checks the vertex count and numeric values;
vertex ordering remains part of the input contract.

For a trial map, load `mesh/fields/width_field_inverse_heat.npz` from the data
root. It uses the original goal's `width_norm = 1 - heat_norm`: lower heat
sources, which have earlier selection priority, produce wider beads. With the
default field range of 20–40 mm, the first batch is close to 40 mm. This is a
synthetic test distribution, not a calibrated material-width field.

The existing scalar functions map normalized values to the width range, sample
at contour sources before lift/walk, and apply pair spacing
`max(0, (width_i + width_j) / 2 - overlap)` in candidate suppression and endpoint
pruning. Heat priority, source subdivision spacing, height and orientation rules
are shared between modes. Width is constant within each individual DDS deposit.

Switching modes updates the goal and preview while retaining accepted DDS
geometry and the camera. Range/overlap edits reuse phi geometry when possible.
Preview widths are frozen and used by both phantom generation and acceptance;
changes never resize historical beads. The initial domain reserves the field's
maximum width. Each batch saves its applied widths and input hashes, with a
normalized width-map snapshot under `inputs/`. Field-mode target YAML includes
the existing nominal `volume_mm3` contract.

Voxel size, physical threshold, surface-extraction step, padding and checkpoint frequency
apply through **Create new session**. Previous session files are retained.
Closing does not trigger a heavy mesh export; accepted targets are already
stored. Use Export to obtain the final meshes.

### Save and continue a simulation

**Save state…** writes one portable `.b3dstate` archive on demand, without
depositing the pending preview. **Open state…** restores the accepted cycle,
DDS field and deposits, per-batch parameters and YAML history, current batch
parameters, input alignment, display options and camera. It regenerates the
surface and preview, then allows Accept batch or Run to continue. Opening creates
a new output session and retains all original session files. It never starts
automatic execution by itself. A failed open leaves the current session active.

The archive stores one compressed DDS checkpoint plus scan/goal/width inputs
deduplicated by content hash, and small history/settings files. It contains no
surface PLY, screenshots, coverage grid, cached contours or phantom meshes.
Large input files are streamed rather than converted to JSON or read into
additional complete buffers. The existing mutable DDS cache is restored from
the checkpoint, so opening does not replay the full deposition history. Normal
DDS immutable snapshots still require their existing field copy in RAM; the
save feature does not retain additional historical voxel snapshots in memory.
The old scan and restored scan can coexist briefly while an open is validated.

The Save state snapshot is distinct from Export and from bare DDS checkpoint
NPZ files: Open state expects a `.b3dstate` file containing the full workbench
context. Manually loaded target-YAML overlays can be loaded again separately.

## Surface appearance and edges

- **Accepted targets · XYZ** displays the accepted target frames
  together. **Preview targets · XYZ** displays the proposed batch separately;
  changing parameters or accepting a batch removes the old preview frames.
  **Target endpoints · XYZ (DDS)** starts enabled and **Target starts · XYZ**
  starts disabled. These independent switches select endpoints, starts or both
  for all three target layers, including loaded YAML. The YAML itself always
  retains both planes. **Target line thickness** defaults to 1.4 times the
  base tube thickness and can be adjusted live.
  X is red, Y green and Z blue, drawn as tubes without arrowheads or text labels. Each axis
  is 14 mm long by default; **Target axis length (mm)** changes the display
  length live. Defaults are in `DisplayOptions.target_axis_length_mm` and
  `DisplayOptions.layers`. These settings do not change target positions or DDS.
- The YAML contract specifies only origin O and deposition axis Z. Historical
  glyphs use the parsed accepted YAML; X is the projection of world X onto the
  plane normal to Z (world Y near the singularity), and Y completes a
  right-handed frame. This displays a stable basis, not an additional recorded
  tool roll. Preview glyphs use the proposed target planes before YAML rounding.
- Target glyphs are batched into three actors per layer and accepted geometry
  is reused between previews, avoiding one separate actor per target.
- **Load target YAML…** reads a previous `targets_history.yaml` or per-batch
  `segments.yaml` on the worker and displays its frames in **Loaded target
  YAML · XYZ**. The loaded file name and frame count appear beneath the button.
  Loading is display-only: it does not replay deposits, append accepted history,
  or modify the current scan, candidates or camera. Positions are read in mm.
- **DDS domain** displays a translucent box with unlit faces and edges;
  **Domain opacity** defaults to 0.20. The layer starts hidden. Before the first
  accepted batch it shows the initial planned domain; afterwards it shows the
  current DDS domain, updating only when its bounds change. It is excluded from
  camera framing and does not change voxel allocation. Lighting is disabled on
  this actor; Contact shading remains a global screen-space effect.
- **DDS phantom** previews the proposed batch in translucent light blue.
  It starts enabled; **Phantom opacity** controls transparency (default 0.80).
- The phantom is a separate DDS simulation of the proposed deposits only,
  including their widths, heights, orientations, line fractions and YAML rounding.
  It uses the session's voxel resolution, threshold and surface step on a cropped
  domain aligned to the same voxel lattice. It includes overlap with existing
  material; it is not a visualization of only the newly exposed union surface.
- Phantom generation runs on the calculation worker and is cached per preview.
  It never changes the accepted deposits, history, current scan or candidate rules.
  Editing parameters or accepting a batch removes the old phantom immediately.

- **Goal edges** and **Bead edges** show the actual triangle edges as separate
  wireframe layers. Initial visibility comes from `DisplayOptions.layers`.
- **Goal edge opacity** and **Bead edge opacity** independently control those
  overlays from 0 to 1; initial values come from `DisplayOptions`.
- Edge visibility is independent of surface visibility, allowing wire-only views.
- **Bead material** selects Arctic white, Warm white (built-in default), Slate, Blue or Graphite.
- Neutral key, fill and rim lighting with smooth display normals provide a
  studio appearance. **Contact shading (SSAO)** softly darkens crevices and
  contacts between beads. Its initial state comes from `DisplayOptions` and it
  can be disabled for lighter GPU rendering. These are display settings, not
  simulated physical shadows.
- Goal face opacity is separate from edge opacity.
- Edge actors are created lazily, reused for unchanged meshes and refreshed when
  the source mesh changes. Display controls do not regenerate candidates or
  modify simulation parameters, voxel data or history.

The old bead color was a near-white ivory material. The last-batch layer shows
target markers, not a separate physical bead mesh. Smooth shading affects only
display normals; the geometry used for phi is unchanged.

## Optimizations

- Load the field and initial scan once per session.
- Cache phi and contour geometry by cycle and clearance.
- Compute and cache the magenta offset only when requested as a diagnostic.
- Keep DDS accumulation incremental and omit unnecessary coverage computation.
- Extract one DDS surface per cycle and share it with the next evaluation and
  the viewer. The viewer does not request a second DDS result.
- Build the combined scan without an additional preceding deepcopy. Retain
  static scan actors across previews.
- Save YAML, parameters and timings per batch; export full meshes on demand.
  Checkpoint frequency comes from `SimulationOptions.checkpoint_every`; 0 disables them.
- Expand the goal-based domain only when a future deposit exceeds it, preserving
  the voxel lattice and replaying historical deposits. A thirty-million-voxel
  limit prevents accidental oversized allocations.

The initial domain surrounds the goal and initial targets. Its margin is
`max(padding_mm, 12, bead_width_mm, bead_height_mm)` on both sides of all three
axes, with bounds rounded by DDS to whole voxels. Expansion occurs only when
the support bounds of an incoming deposit extend beyond any current domain
face. The expanded box includes one extra voxel around those deposits and
retains the existing voxel lattice. Reaching the top or end of the goal alone
does not trigger expansion. Initial creation is distinct from expansion in the
activity log and the saved `domain_change` field (`initialized`, `expanded`,
`unchanged`). Each accepted record includes domain bounds, shape and the faces
that expanded (for example `Z+`).

Storage remains dense. Sparse blocks and a distance band around the goal are a
later optimization, using this version as the reference.

## Data and module boundaries

Workbench code lives in `workbench/`. Existing phi, contour, source sampling,
candidate generation, orientation and rule functions are imported unchanged.
The original YAML round-trip, including rounding, is preserved for deposition.

Each session creates `workbench/outputs/session-.../`:

```text
session.json                     # input paths, hashes and resolution
history.jsonl                    # one entry per accepted batch
targets_history.yaml             # cumulative accepted segment targets, in cycle order
performance.jsonl                # operation starts/ends, including unaccepted previews and viewport updates
step_0001/segments.yaml           # original target contract
step_0001/parameters.json         # exact parameters and timings
checkpoint-0010.npz              # optional DDS checkpoint
export-000N/                     # created only by Export
```

`targets_history.yaml` updates automatically after every accepted batch. It uses
the same `segments:` / `index` / `start.plane` / `end.plane` schema as per-step
YAML, with globally consecutive indices starting at zero. Positions remain in
millimeters and the exact rounded plane strings and optional `volume_mm3` fields
are retained. Cycle boundaries are YAML comments. Discarded previews do not enter
this history. Updates replace the accumulated document atomically, and Export
includes a snapshot of it. Original per-step YAML files are retained unchanged.

Checkpoints contain DDS geometry and deposits, readable with
`SimulationResult.load`. Use Save state / Open state for full GUI continuation;
the bare checkpoints do not contain the complete workbench context.

`performance.jsonl` records geometry, candidates, phantom generation, worker
operations, checkpoint compression and scene/render updates. An operation that
has started without a matching completion helps locate a stall before another
batch is accepted. `history.jsonl` still contains only accepted batches.
`accept_s` measures the numerical update before output writes. Checkpoint events
measure compression/output separately. Worker timings cover the complete action,
including all output writes, while viewport timings cover the main-thread scene update
and render request. These are wall-clock measurements, not GPU profiler timings.

## Validation

From the project directory:

```powershell
.\behav3d\Scripts\python.exe -m unittest discover -s python_scripts/j1_build/tests -v
.\behav3d\Scripts\python.exe python_scripts/j1_build/tests/desktop_smoke.py
.\behav3d\Scripts\python.exe python_scripts/j1_build/tests/saved_state_desktop_smoke.py
```

Session tests compare three cycles against the reference: identical target YAML,
implicit fields within absolute tolerance 1e-12, and matching surface face counts.
Tests cover non-destructive previews, caching, stale tokens, historical dimensions,
domain expansion, exports and checkpoints. The Qt smoke test checks live controls,
acceptance, automatic stepping and export. Native-window rendering is checked
separately because this machine's offscreen Qt platform has no OpenGL context.

### Clipping plane

The **Clipping plane** panel provides **Enable clipping**, **Show plane and
gumball**, **Flip side**, **Align normal** (X/Y/Z), and **Center plane on goal**.
Drag the gumball XYZ handles to translate the plane and its rings to rotate it.
The cut follows the gumball while dragging. Hiding the controls keeps clipping
active. The infinite plane clips visible scene geometry, including scan/added
obstacles, beads, goal, contours, targets and orientation layers; domain and
collision-debug overlays remain available for inspection. Cut faces are open.

This is a renderer operation: original meshes, simulation, raycasting and
collision checking are unchanged. The plane remains in place when cycle actors
or visual-history meshes are replaced. Save captures and Export retain the cut
but temporarily hide the plane and gumball, restoring the controls afterward.
