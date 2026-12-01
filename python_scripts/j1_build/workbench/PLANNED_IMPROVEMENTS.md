# Planned improvements

Keep the existing scalar, candidate and target-rule modules as the reference.
Implement optional workbench modules and compare their output with that baseline.

1. **Interactive field editor — first sketch available.** Load a goal mesh,
   position it against the current scene, select seed vertices, adjust resolution
   and heat-method parameters, preview the scalar/gradient, then Save and use.
   Store geometry, transform, seeds and settings in a reopenable NPZ. Rigid
   placement changes reuse the intrinsic field; resolution changes reset seeds.
   The editor supports explicit preview calculation, click/radius seed selection
   and continuous 3D brush painting: left adds, right removes, with a cursor ring.
   The brush includes back-side vertices within its radius. Future work:
   rectangle selection and richer placement tools.
2. **Independent tool orientation.** Separate placement/sequence from orientation.
   Add an optional orientation scalar or vector field, followed by a local search
   near its preferred axis. Keep the world-Z tilt limit separate from the search
   cone. Evaluate the tool geometry and approach/deposition/retract motion using
   the same TCP and roll convention as ROS; retain the current mode as baseline.
3. **Environment-aware extrusion.** First visualize local bead overlap and newly
   occupied volume, accounting for earlier beads in the same batch. Distinguish
   intentional joining overlap, DDS occupancy, additive coverage and commanded
   material volume. Introduce extrusion correction only after validating a
   calibrated volume-to-bead-shape model; open scan surfaces require an explicit
   interpretation before they can represent occupied volume.

Suggested order: field editor, independent orientation, collision search,
volume diagnostics, then calibrated extrusion correction.
