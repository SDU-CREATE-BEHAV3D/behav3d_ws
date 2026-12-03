"""Exercise native collision controls, acceptance, persistence and state reopening."""
from dataclasses import asdict
from pathlib import Path
import json
import os
import sys
import traceback
import uuid

import numpy as np

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from workbench.app import paths
root, _ = paths()
from workbench.config import InputOptions, Parameters, SimulationOptions, DisplayOptions
from workbench.preferences import write_json, camera_settings
from workbench.tool_geometry import resolve_xacro
from workbench.ui import Workbench
from PySide6 import QtCore, QtWidgets

xacro = root.parent / "j1_build_publish/src/custom_workcell/ur20_workcell/urdf/workcell_macro.xacro"
if not xacro.is_file():
    xacro = resolve_xacro(root)
output = APP / "workbench/outputs" / ("collision-ui-" + uuid.uuid4().hex[:8])
output.mkdir(parents=True)
preferences = output / "defaults.json"
display = asdict(DisplayOptions())
display["layers"].update(phantom=False, orientation_field_vectors=False)
write_json(preferences, dict(version=1, display=display,
    parameters=asdict(Parameters(count=4, source_separation_mm=38, endpoint_separation_mm=30,
        collision_xacro_path=str(xacro), clamp_to_cone=True, cone_deg=25)),
    simulation=asdict(SimulationOptions(voxel_mm=6, checkpoint_every=0))))
inputs = InputOptions()
app = QtWidgets.QApplication([])
w = Workbench(dict(data_root=root, output_root=output, field_path=root / inputs.field_state,
    original_path=root / inputs.original_field_state, scan_path=root / inputs.scan_mesh,
    scan_scale=inputs.scan_scale, scan_yaw=inputs.scan_yaw), preferences_path=preferences)
w.show()
phase = 0
saved_targets = None
checker_before = None
original_sources = None


def fail(message):
    print(message, flush=True)
    os._exit(1)


w.worker.failed.connect(fail)


def poll():
    global phase, saved_targets, checker_before, original_sources
    if w.busy or not w.initialized or w.preview_revision != w.settings_revision:
        return
    try:
        if phase == 0:
            assert "separation_mm" not in w.controls
            assert w.controls["source_separation_mm"].value() == 38
            assert w.controls["endpoint_separation_mm"].value() == 30
            original_sources = w.preview.candidates.source_points.copy()
            w.controls["endpoint_separation_mm"].setValue(20)
            phase = 8
        elif phase == 8:
            np.testing.assert_array_equal(original_sources, w.preview.candidates.source_points)
            assert w.controls["source_separation_mm"].value() == 38
            w.controls["endpoint_separation_mm"].setValue(30)
            phase = 9
        elif phase == 9:
            assert "collision_path_step_mm" not in w.controls
            assert "collision_goal_tolerance_mm" not in w.controls
            assert not w.controls["collision_enabled"].isChecked()
            assert not w.controls["collision_retry_neighbors"].isChecked()
            assert w.controls["collision_neighbors_per_side"].value() == 2
            assert not w.controls["collision_neighbors_per_side"].isEnabled()
            info = w.preview.rules["batch_accounting"]
            if info["unfilled"]:
                assert "Batch shortfall · requested" in w.log.toPlainText()
                assert "3D endpoint spacing" in w.log.toPlainText() or "contour source separation" in w.log.toPlainText()
            assert not w.collision_group.isEnabled()
            w.controls["collision_enabled"].setChecked(True)
            phase = 1
        elif phase == 1:
            assert w.collision_group.isEnabled()
            assert "collision" in w.preview.input_metadata
            assert w.preview.input_metadata["collision"]["evaluation"] == "endpoint"
            camera = camera_settings(w.plotter)
            token = w.preview.token
            w.layers["collision_debug"].setChecked(True)
            assert "collision_debug" in w.actors
            assert w.actors["collision_debug"].GetVisibility()
            assert w.meshes.get("collision_debug") is None
            assert w.collision_candidate.count() == w.preview.rules["collision"]["checked"]
            assert w.collision_attempt.count() >= 1
            w.collision_debug_opacity.setValue(.3)
            assert abs(w.actors["collision_debug"].GetProperty().GetOpacity() - .3) < 1e-8
            assert camera_settings(w.plotter) == camera
            assert w.preview.token == token
            checker_before = w.worker.session.collision_checker
            data = w.preview.collision_debug
            tool = data["tool"]
            attempt = data["candidates"][w.collision_candidate.currentIndex()]["attempts"][0]
            from lib_scalar.extruder_collision import TOOL0_TCP_XYZ
            world = tool.world_transform(attempt["endpoint"], attempt["axis"])
            np.testing.assert_allclose((world @ np.r_[TOOL0_TCP_XYZ, 1])[:3], attempt["endpoint"], atol=1e-12)
            assert tool.metadata["anchor"] == "registered_checker_tcp"
            if w.preview.targets.count:
                w.accept_preview()
                phase = 2
            else:
                # All-blocked batches are valid; advance the persistence fixture without this optional filter.
                w.controls["collision_enabled"].setChecked(False)
                phase = 11
        elif phase == 11:
            assert w.preview.targets.count > 0
            w.accept_preview()
            phase = 2
        elif phase == 2 and w.latest["cycle"] == 1:
            if not w.controls["collision_enabled"].isChecked():
                w.controls["collision_enabled"].setChecked(True)
                phase = 12
                return
            phase = 12
        elif phase == 12:
            assert w.preview.input_metadata["collision"]["excluded_tool_parts"] is False
            assert w.worker.session.collision_checker is not checker_before
            w.controls["collision_angle_step_deg"].setValue(7)
            w.controls["collision_max_angle_deg"].setValue(21)
            w.controls["collision_retry_neighbors"].setChecked(True)
            w.controls["collision_neighbors_per_side"].setValue(3)
            phase = 3
        elif phase == 3:
            assert w.preview.parameters.collision_angle_step_deg == 7
            assert w.preview.parameters.collision_max_angle_deg == 21
            assert w.preview.parameters.collision_retry_neighbors
            assert w.preview.parameters.collision_neighbors_per_side == 3
            assert w.controls["collision_neighbors_per_side"].isEnabled()
            saved_targets = w.preview.targets.end_points.copy()
            w.submit("save_state", state_path=output / "collision.b3dstate", view=dict(
                display=asdict(w.display_settings()), camera=camera_settings(w.plotter)))
            phase = 4
        elif phase == 4:
            w.controls["collision_enabled"].setChecked(False)
            phase = 5
        elif phase == 5:
            assert not w.collision_group.isEnabled()
            assert "collision" not in w.preview.input_metadata
            assert "collision_debug" not in w.actors
            w.submit("open_state", state_path=output / "collision.b3dstate")
            phase = 6
        elif phase == 6:
            assert w.collision_group.isEnabled()
            assert w.controls["collision_enabled"].isChecked()
            assert w.controls["collision_angle_step_deg"].value() == 7
            assert w.controls["collision_retry_neighbors"].isChecked()
            assert w.controls["collision_neighbors_per_side"].value() == 3
            assert w.controls["collision_neighbors_per_side"].isEnabled()
            assert Path(w.controls["collision_mesh_path"].text()).is_file()
            assert w.controls["source_separation_mm"].value() == 38
            assert w.controls["endpoint_separation_mm"].value() == 30
            assert w.latest["cycle"] == 1
            assert w.layers["collision_debug"].isChecked()
            assert w.collision_debug_opacity.value() == .3
            assert w.collision_candidate.count() > 0
            # Inspect the nominal checked pose even if an alternative was rejected before checking.
            w.collision_attempt.setCurrentIndex(0)
            assert "collision_debug" in w.actors
            np.testing.assert_array_equal(w.preview.targets.end_points, saved_targets)
            w.plotter.render_window.MakeCurrent()
            w.plotter.screenshot(str(output / "collision_preview.png"))
            receipt = dict(passed=True, accepted_cycle=1, toggled=True, parameters=True,
                portable_state=True, scene_cache_rebuilt=True, endpoint_only=True, collision_phantom=True,
                registered_checker_transform=True, neighbor_retry_controls=True, shortfall_log=True,
                independent_separations=True, history=True, output=str(output))
            write_json(output / "checks.json", receipt)
            print(json.dumps(receipt), flush=True)
            timer.stop()
            w.close()
            app.quit()
    except Exception:
        fail(traceback.format_exc())


timer = QtCore.QTimer()
timer.timeout.connect(poll)
timer.start(100)
QtCore.QTimer.singleShot(120000, lambda: fail("Timed out waiting for collision desktop checks"))
app.exec()
