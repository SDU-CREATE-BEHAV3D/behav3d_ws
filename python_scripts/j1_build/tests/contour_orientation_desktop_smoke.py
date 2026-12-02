"""Inspect local/averaged contour axes and continue one cycle in native UI."""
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
from workbench.ui import Workbench
from PySide6 import QtCore, QtWidgets

output = APP / "workbench/outputs" / ("contour-orientation-ui-" + uuid.uuid4().hex[:8])
output.mkdir(parents=True)
preferences = output / "defaults.json"
display = asdict(DisplayOptions())
display["layers"].update(phantom=False, orientation_tangents=True, target_preview=False, goal_edges=False)
write_json(preferences, dict(version=1, inputs=asdict(InputOptions()), display=display,
    parameters=asdict(Parameters(mode="contour_tangent_lift", orientation_window_mm=0, count=3, orientation_field_displacement=False,
                                width_mm=32, height_mm=12, clamp_to_cone=False)),
    simulation=asdict(SimulationOptions(voxel_mm=6, checkpoint_every=0))))
inp = InputOptions()
app = QtWidgets.QApplication([])
w = Workbench(dict(data_root=root, output_root=output, field_path=root / inp.field_state,
    original_path=root / inp.original_field_state, scan_path=root / inp.scan_mesh,
    scan_scale=inp.scan_scale, scan_yaw=inp.scan_yaw), preferences_path=preferences)
w.show()
phase = 0
initial = None
held = None


def fail(message):
    print(message, flush=True)
    os._exit(1)


w.worker.failed.connect(fail)


def poll():
    global phase, initial, held
    if w.busy or not w.initialized or w.preview_revision != w.settings_revision:
        return
    try:
        if phase == 0:
            assert "orientation_lookahead_mm" not in w.controls
            cone_group = w.controls["cone_deg"].parentWidget()
            assert cone_group.title() == "Orientation · all modes"
            assert w.controls["clamp_to_cone"].parentWidget() is cone_group
            assert w.orientation_group.isEnabled()
            assert w.actors["orientation_vectors"].GetVisibility()
            assert w.actors["orientation_tangents"].GetVisibility()
            assert not w.heat_orientation_group.isEnabled()
            initial = w.preview
            w.controls["orientation_window_mm"].setValue(60)
            phase = 1
        elif phase == 1:
            np.testing.assert_allclose(w.preview.targets.end_points,
                w.preview.sources + w.preview.parameters.height_mm * .001 * w.preview.targets.end_z_dirs)
            np.testing.assert_array_equal(initial.contour_orientation.points, w.preview.contour_orientation.points)
            assert w.preview.parameters.orientation_window_mm == 60
            w.plotter.render_window.MakeCurrent()
            w.plotter.screenshot(str(output / "averaged_contour.png"))
            w.accept_preview()
            phase = 2
        elif phase == 2 and w.latest["cycle"] == 1:
            assert w.preview.contour_orientation is not None
            assert w.latest["history"][-1]["inputs"]["orientation"]["sample_count"] > 0
            assert w.latest["history"][-1]["inputs"]["orientation"]["averaging_window_mm"] == 60
            assert not np.array_equal(initial.contour_orientation.points, w.preview.contour_orientation.points)
            w.plotter.render_window.MakeCurrent()
            w.plotter.screenshot(str(output / "dynamic_contour.png"))
            w.submit("save_state", state_path=output / "orientation.b3dstate", view=dict(
                display=asdict(w.display_settings()), camera=camera_settings(w.plotter)))
            phase = 3
        elif phase == 3:
            w.controls["mode"].setCurrentText("gradient_lift")
            phase = 4
        elif phase == 4:
            assert w.preview.contour_orientation is None
            assert not w.orientation_group.isEnabled()
            assert "orientation_vectors" not in w.actors
            w.submit("open_state", state_path=output / "orientation.b3dstate")
            phase = 5
        elif phase == 5:
            assert w.preview.contour_orientation is not None
            assert w.orientation_group.isEnabled()
            assert w.latest["cycle"] == 1
            assert w.controls["orientation_window_mm"].value() == 60
            w.controls["mode"].setCurrentText("contour_heat_lift")
            w.layers["orientation_heat"].setChecked(True)
            phase = 6
        elif phase == 6:
            assert w.preview.contour_orientation is None
            assert w.preview.orientation_field is not None
            assert w.heat_orientation_group.isEnabled()
            assert not w.orientation_group.isEnabled()
            assert w.actors["orientation_heat"].GetVisibility()
            assert w.actors["orientation_field_vectors"].GetVisibility()
            assert not w.layers["orientation_field_seeds"].isChecked()
            assert not w.actors["orientation_field_seeds"].visible
            assert not w.controls["orientation_auto_update"].isChecked()
            assert w.preview.input_metadata["orientation"]["application"] == "final_axes_only"
            assert w.preview.input_metadata["orientation"]["seed_source"] == "occupied_vertices"
            np.testing.assert_array_equal(w.preview.orientation_field.seeds,
                np.flatnonzero(np.isfinite(w.preview.pose.phi) & (w.preview.pose.phi <= 0)))
            held = w.preview
            w.controls["orientation_field_displacement"].setChecked(True)
            w.controls["orientation_smoothing"].setValue(12)
            phase = 7
        elif phase == 7:
            np.testing.assert_allclose(w.preview.targets.end_points,
                w.preview.sources + w.preview.parameters.height_mm * .001 * w.preview.targets.end_z_dirs)
            assert w.preview.orientation_field is held.orientation_field
            assert w.preview.input_metadata["orientation"]["smoothing_iterations"] == 8
            assert "press Update" in w.orientation_field_status.text()
            w.update_orientation_button.click()
            phase = 11
        elif phase == 11:
            assert w.latest["cycle"] == 1
            assert w.preview.orientation_field is not held.orientation_field
            assert w.preview.input_metadata["orientation"]["smoothing_iterations"] == 12
            held = w.preview
            w.plotter.render_window.MakeCurrent()
            w.plotter.screenshot(str(output / "heat_comparison.png"))
            w.submit("save_state", state_path=output / "heat.b3dstate", view=dict(
                display=asdict(w.display_settings()), camera=camera_settings(w.plotter)))
            phase = 8
        elif phase == 8:
            w.controls["mode"].setCurrentText("contour_tangent_lift")
            phase = 9
        elif phase == 9:
            assert w.preview.orientation_field is None
            assert "orientation_heat" not in w.actors
            w.submit("open_state", state_path=output / "heat.b3dstate")
            phase = 10
        elif phase == 10:
            assert w.preview.orientation_field is not None
            assert w.heat_orientation_group.isEnabled()
            assert w.controls["orientation_smoothing"].value() == 12
            assert w.controls["orientation_field_displacement"].isChecked()
            np.testing.assert_array_equal(w.preview.orientation_field.vectors, held.orientation_field.vectors)
            assert w.preview.input_metadata["orientation"]["field_version"] == held.input_metadata["orientation"]["field_version"]
            w.accept_preview()
            phase = 12
        elif phase == 12 and w.latest["cycle"] == 2:
            np.testing.assert_array_equal(w.preview.orientation_field.vectors, held.orientation_field.vectors)
            assert w.preview.input_metadata["orientation"]["field_version"] == held.input_metadata["orientation"]["field_version"]
            w.controls["orientation_auto_update"].setChecked(True)
            phase = 13
        elif phase == 13:
            assert w.preview.input_metadata["orientation"]["updated_at_cycle"] == 2
            assert w.preview.input_metadata["orientation"]["field_version"] != held.input_metadata["orientation"]["field_version"]
            held = w.preview
            w.accept_preview()
            phase = 14
        elif phase == 14 and w.latest["cycle"] == 3:
            assert w.preview.input_metadata["orientation"]["updated_at_cycle"] == 3
            assert w.preview.input_metadata["orientation"]["field_version"] != held.input_metadata["orientation"]["field_version"]
            print(json.dumps(dict(passed=True, mode="contour_tangent_lift", averaging=True,
                heat_comparison=True, manual_heat_update=True, automatic_heat_update=True, hidden_seeds=True,
                cycle_update=True, legacy_mode=True, state_restore=True, output=str(output))), flush=True)
            timer.stop()
            w.close()
            app.quit()
    except Exception:
        fail(traceback.format_exc())


timer = QtCore.QTimer()
timer.timeout.connect(poll)
timer.start(100)
QtCore.QTimer.singleShot(180000, lambda: fail("Timed out waiting for contour orientation checks"))
app.exec()
