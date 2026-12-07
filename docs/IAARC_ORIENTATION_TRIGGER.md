# Conditional orient-field refresh in geometry-representation loops

This integration brings the shared desktop/ROS target generator into `IAARC`.
The normal, fault and periodic-fault geometry-representation sequences reuse the
existing IAARC insertion detector after reconstruction. Detection geometry,
coverage thresholds and flag semantics are unchanged. The older
`print_field_oriented_sequence_v2` is retained as a reference and receives no
new orientation-trigger controls.

In the corresponding `geometry_representation*_scan_print_loop_config.yaml`:

```yaml
candidate_mode: contour_heat_lift
insertion_detection_enabled: true
insertion_scan_frame_id: ur20_base_link
candidate_orientation_automatic_trigger: true
candidate_orientation_auto_update: false
candidate_orientation_boundary_seeds: true
candidate_orientation_boundary_seed_value: -0.25
```

The config is reloaded and sent to `fields_node` before each candidate batch.
The fields node subscribes to `/behav3d/insertion/state` (`std_msgs/msg/String`,
JSON) using reliable, transient-local QoS to match the tracker. It reads
`orientation_update_active` and requires `scan_mesh` to identify the exact
reconstruction supplied in that candidate request. The tracker writes the
same state to `<scan mesh directory>/insertion/insertion.json` before
publishing. The consumer also reads that report, so candidate generation does
not depend on which callback the executor services first.

| Condition | Result |
| --- | --- |
| Matching scan, flag true | Recalculate the occupied-vertex orient field once for that scan |
| Flag stays true for another reconstructed scan | Recalculate for the new scan |
| Repeat preview/request for an already consumed scan | Keep the calculated field |
| Matching scan, flag false | Keep the last calculated field |
| Missing, malformed or different-scan state | Keep the last field; do not reuse another scan's flag |
| Candidate mode is not `contour_heat_lift`, or trigger disabled | Insertion flag does not request an orientation update |

The conditional trigger takes precedence over unconditional
`candidate_orientation_auto_update`. Explicit manual update-ID changes and the
initial/goal-change calculation remain available. Thus the first batch can
calculate its initial field even while the insertion flag is false. When a
flag clears, the last field is retained; no nominal-field restoration is added.

The subscriber retains at most 16 small state records and rejects a cached state
if the corresponding scan file's size or modification time has changed. Repeated false cycles do not create
orientation snapshots. `generation.json` records whether a state matched, its
source, the flag and whether it requested a refresh. Existing field snapshots
remain deduplicated.

The orientation calculation diffuses initial vertex temperatures using the
shared Vector Heat Method scalar operation: occupied goal vertices start at 1,
active open-edge vertices at -0.25 by default, and all others at 0. The optional
boundary seeds are controlled by the two config keys above. Axes follow the
negative temperature gradient, then existing smoothing and cone constraints.
Changing these keys applies at the next field refresh, under the same trigger
and manual-update policy.

This feature triggers that shared orientation calculation using the current
combined scan. It does not derive a separate
adjustment from `active_insert_mesh`, change approach/retract paths, or add robot
trajectory collision checks. Endpoint collision checking and angular recovery
continue using the shared generator.

## Deployment and validation

Update `IAARC` in the ROS workspace, install the geometry dependencies described
in `src/behav3d_py/behav3d_py/scalar_field/lib_scalar/TARGET_PIPELINE.md`, rebuild
the workspace with `colcon build --symlink-install`, and source its installation.
Restart the fields node and launch the selected geometry-representation
sequence using its existing command. This merge combines interfaces and packages
from both branches; it is not just a config-only deployment.

Windows checks exercise the actual Python field callback with ROS transport
stubs, true-on-18/false-on-19 behavior, consecutive active scans, report fallback,
manual overrides, duplicate requests and other modes. They do not execute ROS,
the recorded Group 2 archive, robot planning or hardware. Recheck the live topic
and the matching cycle's `generation.json` on the lab machine.
