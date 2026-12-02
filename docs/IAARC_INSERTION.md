# IAARC insertion detection

The v2 field print loop analyses each completed TSDF reconstruction when
`insertion_detection_enabled` is true in
`print_field_oriented_sequence_config.yaml`. The first reconstruction becomes
the baseline. Later reconstructions compare with the preceding scan and
exclude an envelope around the preceding completed dot or segment paths.
Consecutive scans must use the same calibration and coordinates. The published
scan frame defaults to `ur20_base_link`, as in the Behav3D workcell. Load the
full Behav3D sensing package in the v2 print loop's Python environment.

A coherent cluster of changed surfaces is flagged as an insertion. The detector
segments the reconstructed mesh itself, so it needs no component model or
learned segmentation. A batch with missing deposition evidence or skipped actions is recorded as
unknown. Its scan becomes the next baseline. Insert surfaces are retained for the rest of the run as clay
observations are refreshed.

## Offline replay

Use the Behav3D reconstruction environment with Open3D, NumPy, SciPy and PyYAML.
From the repository root, replay saved results using a fresh output directory.

```bash
PYTHONPATH="$PWD/src/behav3d_sense:$PYTHONPATH" python3 -m \
  behav3d_sense.reconstruct.replay_insertions run /path/to/capture-session \
  --output-dir /path/to/replay-results
```

Run replay expects `field_loop/cycle_NNNN/scan/reconstruct/tsdf_surface_mesh.stl`
or the PLY equivalent. Scan N is paired with scan N-1 and the previous cycle's
`candidates/targets.yaml` and saved runtime config. Target archives record issued
actions. They give a conservative envelope for clay in offline replay. See
`replay_insertions run --help` for known frame, target unit, yaw, and bead-envelope
overrides for legacy captures.

For an insertion pause with no clay deposition between two scans, use the
pair command.

```bash
PYTHONPATH="$PWD/src/behav3d_sense:$PYTHONPATH" python3 -m \
  behav3d_sense.reconstruct.replay_insertions pair before.stl after.stl \
  --no-deposition --output-dir /path/to/pair-results
```

To analyse a pair with deposition, supply `--targets-yaml` for that interval.
Replay writes `replay.json` with the flag and report location for each scan.

## Orientation field handoff

The live loop places a record next to each reconstructed scan mesh under
`insertion/`. Replay creates the same record in the selected results directory.

| File | Contents |
| --- | --- |
| `insertion.json` | `insertion_detected` for this scan pair, status, frame, units and paths to the mesh outputs. |
| `clay.ply` | Remaining observed surfaces, including the surrounding clay. |
| `insert.ply` | Observed insert triangles retained from detections in this run. |

The mesh names in JSON are relative to the record. A missing surface has a
null path. The insert mesh remains available on cycles with no new detection.
`baseline` and `deposition_unknown` identify intervals without sufficient
comparison evidence. Existing target generation still receives the complete
TSDF mesh. The individual meshes are available for the orientation update.

These are reconstructed surfaces and a geometry-based insertion flag. Establish
the detection thresholds on saved runs before trialling the detector in the
workcell. Visibility changes across scans can produce apparent additions.
