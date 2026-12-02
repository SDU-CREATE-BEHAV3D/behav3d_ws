# IAARC insertion events

The v2 field print loop evaluates each completed TSDF reconstruction when
`insertion_detection_enabled` is true in
`print_field_oriented_sequence_config.yaml`. The ROS insertion tracker uses the
first valid `table_plane.json` in the scan series as a fixed reference for the
session. The scan frame defaults to `ur20_base_link`. Keep the camera calibration
and table position fixed while printing.

Detection screens for coherent new surfaces outside the preceding bead paths.
The live profile uses a 5 mm clearance above the table and requires 16 cm² of
exposed surface per candidate cluster. A smaller or partly occluded component
can fall below this setting. The figures are the profile validated on the
recorded Rob|Arch Group 2 run. The profile uses only measured 3D geometry.

## ROS events and meshes

```bash
ros2 topic echo /behav3d/insertion/events std_msgs/msg/String
```

A message is published only on an insertion cycle, after the cycle's
`insertion/insert.ply`, `insertion/clay.ply`, and `insertion/insertion.json` have
been written together. Its JSON payload identifies the scan and contains the
mesh paths, coordinate frame, and units. The insert file also holds earlier
insert surfaces retained during the current run. The clay file holds the
remaining foreground. Paths are local to the node's filesystem.

The J1 reconstruction profile uses calibrated RGB-D rectification by default.
It attaches measured RGB to the TSDF mesh vertices and removes small disconnected
triangle components before export. The reconstruction service returns
`tsdf_surface_mesh.ply` as its metric mesh. Both insertion exports preserve
those vertex colours. An accumulated insert that mixes coloured and legacy
uncoloured surfaces uses neutral grey for the legacy vertices.

Other cycles write a status record only. `last_insert_report` points to the most
recent event in the run. `baseline`, `deposition_unknown`, and `table_unknown`
identify insufficient comparison evidence. The full TSDF scene continues to
feed target generation and the existing RViz display. The world mesh marker
renders the combined triangle surface with its measured vertex colours.
The insertion event makes the two separate PLY files available by path.

## Validate an archived run through ROS 2

Source ROS 2 Jazzy and use a Python environment with rclpy, Open3D, NumPy,
SciPy, and PyYAML. From the repository root, run the validation with a fresh
output directory. The script starts the replay in a separate ROS process,
receives its events, and verifies the event files. Set the expected cycles
from the actual placement record or adjacent RGB frames.

```bash
PYTHONPATH="$PWD/src/behav3d_sense:$PYTHONPATH" python3 \
  scripts/validate_ros_insertion_replay.py /path/to/capture-session \
  --output-dir /path/to/validation \
  --expected-cycles 4 20 21 --expected-scan-count 40 \
  --target-position-scale 1000
```

The archive should include `field_loop/cycle_NNNN/scan/reconstruct/` with
a triangle mesh and its `table_plane.json`. Replay prefers the vertex-coloured
`tsdf_surface_mesh.ply` when available and supports archived STL files. The
preceding cycle supplies its target YAML and saved runtime config. The
millimetre override is for the older Group 2 archive. The report lists the
received messages, validates that the separated meshes exist by the time the
message arrives, and audits each reconstructed cycle.

The same ROS profile can publish archival events directly to an already
running subscriber.

```bash
PYTHONPATH="$PWD/src/behav3d_sense:$PYTHONPATH" python3 -m \
  behav3d_sense.reconstruct.ros_replay_insertions run /path/to/capture-session \
  --output-dir /path/to/replay-results --target-position-scale 1000
```

## Standalone geometry replay

Without ROS, use `behav3d_sense.reconstruct.replay_insertions` to examine
surface changes with the original geometry comparison. Its `run` mode uses
the archived target envelope and its `pair` mode accepts two scan meshes plus
either `--no-deposition` or `--targets-yaml`. Use the ROS replay above to validate
the live table-trimmed profile and insertion events.
