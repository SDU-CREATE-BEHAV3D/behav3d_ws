"""Exercise the STL dialog, environment refresh and camera during a live session."""
from dataclasses import asdict
from pathlib import Path
import json
import os
import sys
import traceback
import uuid
from unittest.mock import patch

import numpy as np
import open3d as o3d

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from workbench.app import paths
root, _ = paths()
from workbench.config import InputOptions, Parameters, SimulationOptions, DisplayOptions
from workbench.preferences import write_json, camera_settings
from workbench.ui import Workbench
from PySide6 import QtCore, QtWidgets

output = APP / "workbench/outputs" / ("scene-mesh-ui-" + uuid.uuid4().hex[:8])
output.mkdir(parents=True)
mesh = o3d.geometry.TriangleMesh.create_box(width=360, height=100, depth=5)
mesh.translate((-180, 780, -145))
mesh.compute_vertex_normals()
source = output / "added_surface.stl"
assert o3d.io.write_triangle_mesh(str(source), mesh)
inputs = InputOptions()
display = asdict(DisplayOptions())
display["layers"]["phantom"] = False
preferences = output / "defaults.json"
write_json(preferences, dict(version=1, inputs=asdict(inputs),
    parameters=asdict(Parameters(width_mm=32, height_mm=12, count=3)),
    simulation=asdict(SimulationOptions(voxel_mm=6, checkpoint_every=0)), display=display))
app = QtWidgets.QApplication([])
w = Workbench(dict(data_root=root, output_root=output,
    field_path=root / inputs.field_state, original_path=root / inputs.original_field_state,
    scan_path=root / inputs.scan_mesh, scan_scale=inputs.scan_scale, scan_yaw=inputs.scan_yaw),
    preferences_path=preferences)
w.show()
phase = 0
saved_camera = old_token = None


def fail(result):
    print(result, flush=True)
    os._exit(1)


w.worker.failed.connect(fail)


def poll():
    global phase, saved_camera, old_token
    if w.busy or not w.initialized or w.preview_revision != w.settings_revision:
        return
    try:
        if phase == 0:
            w.accept_preview()
            phase = 1
        elif phase == 1 and w.latest["cycle"] == 1:
            saved_camera = camera_settings(w.plotter)
            old_token = w.preview.token
            assert w.add_scene_mesh_button.isEnabled()
            with patch.object(QtWidgets.QFileDialog, "getOpenFileName", return_value=(str(source), "STL mesh (*.stl)")):
                w.add_scene_mesh_button.click()
            assert w.busy and not w.add_scene_mesh_button.isEnabled()
            phase = 2
        elif phase == 2:
            assert w.latest["cycle"] == 1
            assert w.latest["scene_mesh_count"] == 1
            assert w.preview.token != old_token
            assert camera_settings(w.plotter) == saved_camera
            assert w.scene_mesh_label.text() == "1 added scene meshes"
            assert abs(w.actors["environment"].GetBounds()[5] + .14) < 1e-6
            w.layers["environment"].setChecked(False)
            assert not w.actors["environment"].GetVisibility()
            assert len(w.worker.session.scene_meshes) == 1
            w.layers["environment"].setChecked(True)
            w.plotter.render_window.MakeCurrent()
            w.plotter.screenshot(str(output / "scene_added.png"))
            w.accept_preview()
            phase = 3
        elif phase == 3 and w.latest["cycle"] == 2:
            assert camera_settings(w.plotter) == saved_camera
            assert w.latest["scene_mesh_count"] == 1
            assert w.add_scene_mesh_button.isEnabled()
            assert any("Scene STL added after cycle 1" in line for line in w.log.toPlainText().splitlines())
            print(json.dumps(dict(passed=True, cycles=2, added_meshes=1, camera_preserved=True,
                                  screenshot=str(output / "scene_added.png"))), flush=True)
            timer.stop()
            w.close()
            app.quit()
    except Exception:
        fail(traceback.format_exc())


timer = QtCore.QTimer()
timer.timeout.connect(poll)
timer.start(100)
QtCore.QTimer.singleShot(180000, lambda: fail("Timed out waiting for scene-mesh UI checks"))
app.exec()
