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
from workbench.scene_placement import ScenePlacement
from PySide6 import QtCore, QtWidgets
from PySide6.QtTest import QTest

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
move_stage = 0
saved_camera = old_token = None
before_clear = None


def fail(result):
    print(result, flush=True)
    os._exit(1)


w.worker.failed.connect(fail)


def drive_move():
    global move_stage
    dialog = next((window for window in app.topLevelWidgets()
                   if isinstance(window, ScenePlacement) and window.isVisible()), None)
    if dialog is None:
        return
    try:
        if move_stage == 0:
            assert dialog.affine is not None
            dialog.controls[2].setValue(20)
            dialog.controls[5].setValue(10)
            matrix = dialog.matrix.copy()
            matrix[0, 3] += .001
            dialog.actor.user_matrix = matrix
            dialog.widget_moved(matrix)
            assert abs(dialog.controls[0].value() - 1) < 1e-6
            np.testing.assert_allclose(dialog.affine.origin, dialog.vertices.mean(0) @ matrix[:3, :3].T + matrix[:3, 3])
            dialog.affine.released(matrix)
            assert "Terrain" in dialog.plotter.iren.style.GetClassName()
            dialog.scale_control.setValue(1.1)
            center = np.array(dialog.affine.origin)
            position = QtCore.QPoint(*np.round(dialog.affine.handle_position()).astype(int))
            QTest.mousePress(dialog.plotter.interactor, QtCore.Qt.LeftButton, QtCore.Qt.NoModifier, position)
            QTest.mouseMove(dialog.plotter.interactor, position + QtCore.QPoint(25, -10))
            QTest.mouseRelease(dialog.plotter.interactor, QtCore.Qt.LeftButton, QtCore.Qt.NoModifier, position + QtCore.QPoint(25, -10))
            assert dialog.scale_control.value() > 1.1
            np.testing.assert_allclose(dialog.affine.origin, center)
            before = dialog.scale_controls.values().copy()
            center = np.array(dialog.affine.origin)
            pos = dialog.affine.handle_position(0)
            direction = pos - dialog.affine.display_position(center)
            direction /= np.linalg.norm(direction)
            position = QtCore.QPoint(*np.round(pos).astype(int))
            target = position + QtCore.QPoint(*np.round(direction * 35).astype(int))
            QTest.mousePress(dialog.plotter.interactor, QtCore.Qt.LeftButton, QtCore.Qt.NoModifier, position)
            QTest.mouseMove(dialog.plotter.interactor, target)
            QTest.mouseRelease(dialog.plotter.interactor, QtCore.Qt.LeftButton, QtCore.Qt.NoModifier, target)
            assert dialog.axis_scales[0].value() > before[0]
            np.testing.assert_allclose(dialog.scale_controls.values()[1:], before[1:], atol=.0001)
            np.testing.assert_allclose(dialog.affine.origin, center)
            for box in dialog.axis_scales:
                box.setValue(1.)
            assert "Terrain" in dialog.plotter.iren.style.GetClassName()
            dialog.plotter.render_window.MakeCurrent()
            dialog.plotter.screenshot(str(output / "scene_move.png"))
            move_stage = 1
            dialog.apply_button.click()
        elif move_stage == 1:
            assert abs(dialog.controls[2].value() - 20) < 1e-6
            dialog.controls[2].setValue(99)
            move_stage = 2
            dialog.reject()
    except Exception:
        fail(traceback.format_exc())


def poll():
    global phase, saved_camera, old_token, before_clear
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
            phase = 3
            w.move_scene_mesh_button.click()
        elif phase == 3:
            assert w.latest["cycle"] == 1
            assert abs(w.actors["environment"].GetBounds()[5] + .12) < 1e-6
            assert camera_settings(w.plotter) == saved_camera
            phase = 4
            w.move_scene_mesh_button.click()
        elif phase == 4:
            assert move_stage == 2
            assert abs(w.actors["environment"].GetBounds()[5] + .12) < 1e-6
            assert camera_settings(w.plotter) == saved_camera
            w.accept_preview()
            phase = 5
        elif phase == 5 and w.latest["cycle"] == 2:
            assert camera_settings(w.plotter) == saved_camera
            assert w.latest["scene_mesh_count"] == 1
            assert w.add_scene_mesh_button.isEnabled()
            assert any("Scene STL added after cycle 1" in line for line in w.log.toPlainText().splitlines())
            state = w.worker.session.result
            token = w.preview.token
            with patch.object(w.worker.session, "prepare", side_effect=AssertionError("Review must not prepare a simulation")):
                w.timeline_slider.setValue(1)
                w.timeline_timer.stop()
                w.show_review()
                assert w.review_cycle == 1
                assert not w.accept_button.isEnabled() and not w.parameter_panel.isEnabled()
                assert w.actors["environment"].GetBounds()[5] < -.15
                assert "nominal beads" in w.status.text()
                w.timeline_slider.setValue(2)
                w.timeline_timer.stop()
                w.show_review()
                assert abs(w.actors["environment"].GetBounds()[5] + .12) < 1e-6
                w.plotter.render_window.MakeCurrent()
                w.plotter.screenshot(str(output / "timeline_cycle_2.png"))
                w.live_button.click()
            assert w.review_cycle is None and w.parameter_panel.isEnabled()
            assert w.worker.session.result is state and w.preview.token == token
            assert w.worker.session.revision == 2
            assert w.meshes["deposits"].n_cells == len(w.latest["surface"].faces)
            assert camera_settings(w.plotter) == saved_camera
            before_clear = (w.parameters(), w.worker.session.output)
            w.clear_beads_button.click()
            phase = 6
        elif phase == 6:
            assert w.latest["cycle"] == 0
            assert w.latest["history"] == []
            assert w.latest["surface"].is_empty
            assert "deposits" not in w.actors and "deposits" not in w.meshes
            assert "bead_edges" not in w.actors
            assert w.latest["scene_mesh_count"] == 1
            assert w.worker.session.result is None
            assert w.worker.session.output != before_clear[1]
            assert (before_clear[1] / "step_0002/segments.yaml").is_file()
            assert w.parameters() == before_clear[0]
            assert camera_settings(w.plotter) == saved_camera
            assert w.timeline_slider.maximum() == 1
            assert abs(w.actors["environment"].GetBounds()[5] + .12) < 1e-6
            assert w.latest["target_history_points"].shape == (0, 3)
            w.plotter.render_window.MakeCurrent()
            w.plotter.screenshot(str(output / "cleared_beads.png"))
            w.accept_preview()
            phase = 7
        elif phase == 7 and w.latest["cycle"] == 1:
            assert w.worker.session.result is not None
            assert w.latest["scene_mesh_count"] == 1
            assert camera_settings(w.plotter) == saved_camera
            print(json.dumps(dict(passed=True, cycles=2, clear_beads=True, resumed_cycle=1, added_meshes=1, move_and_cancel=True, visual_timeline=True, camera_preserved=True,
                                  screenshot=str(output / "scene_added.png"))), flush=True)
            timer.stop()
            move_timer.stop()
            w.close()
            app.quit()
    except Exception:
        fail(traceback.format_exc())


timer = QtCore.QTimer()
timer.timeout.connect(poll)
timer.start(100)
move_timer = QtCore.QTimer()
move_timer.timeout.connect(drive_move)
move_timer.start(100)
QtCore.QTimer.singleShot(180000, lambda: fail("Timed out waiting for scene-mesh UI checks"))
app.exec()
