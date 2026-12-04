"""Exercise the modal field editor, VTK picking, preview and live Save and use."""
from dataclasses import asdict
from pathlib import Path
import json
import os
import sys
import traceback
import uuid
from unittest.mock import patch

import numpy as np
from vtkmodules.vtkRenderingCore import vtkPointPicker

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from workbench.app import paths
root, _ = paths()
from workbench.config import InputOptions, Parameters, SimulationOptions, DisplayOptions
from workbench.preferences import write_json, camera_settings
from workbench.ui import Workbench
from workbench.field_editor import FieldEditor
from PySide6 import QtCore, QtWidgets
from PySide6.QtTest import QTest

output = APP / "workbench/outputs" / ("field-editor-ui-" + uuid.uuid4().hex[:8])
output.mkdir(parents=True)
preferences = output / "defaults.json"
display = asdict(DisplayOptions())
display["layers"]["phantom"] = False
write_json(preferences, dict(version=1, inputs=asdict(InputOptions()),
    parameters=asdict(Parameters(count=2)), simulation=asdict(SimulationOptions(voxel_mm=6, checkpoint_every=0)),
    display=display))
inputs = InputOptions()
app = QtWidgets.QApplication([])
w = Workbench(dict(data_root=root, output_root=output, field_path=root / inputs.field_state,
    original_path=root / inputs.original_field_state, scan_path=root / inputs.scan_mesh,
    scan_scale=inputs.scan_scale, scan_yaw=inputs.scan_yaw), preferences_path=preferences)
w.show()
phase = editor_phase = 0
saved_camera = accepted_result = None


def fail(message):
    print(message, flush=True)
    os._exit(1)


w.worker.failed.connect(fail)


def drive_editor():
    global editor_phase
    editor = next((window for window in app.topLevelWidgets()
                   if isinstance(window, FieldEditor) and window.isVisible()), None)
    if editor is None or editor.busy:
        return
    try:
        if editor_phase == 0:
            editor_phase = -1
            source = root / "mesh/goal_field_original_mm_centered_30.obj"
            with patch.object(QtWidgets.QFileDialog, "getOpenFileName", return_value=(str(source), "")):
                editor.load_mesh_button.click()
            assert len(editor.draft.vertices) == 2252
            assert not editor.save_button.isEnabled()
            editor.transforms[0].setValue(1)
            editor.transforms[2].setValue(.5)
            editor.mode.setCurrentText("Move mesh")
            assert editor.affine is not None
            matrix = editor.draft.transform.copy()
            matrix[0, 3] += .001
            editor.goal_actor.user_matrix = matrix
            editor.widget_moved(matrix)
            np.testing.assert_allclose(editor.transforms[0].value(), 2.)
            np.testing.assert_allclose(editor.affine.origin, editor.draft.world_vertices.mean(0))
            editor.affine.released(matrix)
            assert "Terrain" in editor.plotter.iren.style.GetClassName()
            editor.scale_control.setValue(1.1)
            position = QtCore.QPoint(*np.round(editor.affine.handle_position()).astype(int))
            QTest.mousePress(editor.plotter.interactor, QtCore.Qt.LeftButton, QtCore.Qt.NoModifier, position)
            QTest.mouseMove(editor.plotter.interactor, position + QtCore.QPoint(25, -10))
            QTest.mouseRelease(editor.plotter.interactor, QtCore.Qt.LeftButton, QtCore.Qt.NoModifier, position + QtCore.QPoint(25, -10))
            assert editor.scale_control.value() > 1.1
            before = editor.scale_controls.values().copy()
            center = np.array(editor.affine.origin)
            pos = editor.affine.handle_position(0)
            direction = pos - editor.affine.display_position(center)
            direction /= np.linalg.norm(direction)
            position = QtCore.QPoint(*np.round(pos).astype(int))
            target = position + QtCore.QPoint(*np.round(direction * 35).astype(int))
            QTest.mousePress(editor.plotter.interactor, QtCore.Qt.LeftButton, QtCore.Qt.NoModifier, position)
            QTest.mouseMove(editor.plotter.interactor, target)
            QTest.mouseRelease(editor.plotter.interactor, QtCore.Qt.LeftButton, QtCore.Qt.NoModifier, target)
            assert editor.axis_scales[0].value() > before[0]
            np.testing.assert_allclose(editor.scale_controls.values()[1:], before[1:], atol=.0001)
            np.testing.assert_allclose(editor.affine.origin, center)
            for box in editor.axis_scales:
                box.setValue(1.)
            np.testing.assert_allclose(editor.affine.origin, editor.draft.world_vertices.mean(0))
            assert "Terrain" in editor.plotter.iren.style.GetClassName()
            editor.mode.setCurrentText("Select seeds")
            renderer = editor.plotter.renderer
            world = editor.draft.world_vertices
            eligible = np.flatnonzero(world[:, 1] < world[:, 1].min() + .001)
            index = eligible[np.argmin(np.sum((world[eligible] - world[eligible].mean(0)) ** 2, axis=1))]
            renderer.SetWorldPoint(*world[index], 1.)
            renderer.WorldToDisplay()
            x, y, _ = renderer.GetDisplayPoint()
            picker = vtkPointPicker()
            picker.PickFromListOn()
            picker.AddPickList(editor.goal_actor)
            assert picker.Pick(x, y, 0, renderer)
            assert picker.GetPointId() >= 0
            editor.pick_seed(picker.GetPickPosition(), picker)
            assert len(editor.draft.seeds) == 1
            editor.clear_seeds()
            editor.radius.setValue(50)
            editor.operation.setCurrentText("Add")
            editor.mode.setCurrentText("Paint seeds")
            assert not editor.operation.isEnabled()
            actor = editor.goal_actor
            widget = editor.plotter.interactor
            size = editor.plotter.render_window.GetSize()
            pos = QtCore.QPoint(round(x * widget.width() / size[0]),
                                round(widget.height() - 1 - y * widget.height() / size[1]))
            QTest.mousePress(widget, QtCore.Qt.LeftButton, pos=pos)
            QTest.mouseMove(widget, pos + QtCore.QPoint(25, 0))
            QTest.mouseRelease(widget, QtCore.Qt.LeftButton, pos=pos + QtCore.QPoint(25, 0))
            assert len(editor.draft.seeds) > 2
            selected = editor.draft.world_vertices[sorted(editor.draft.seeds)]
            assert np.ptp(selected[:, 1]) > .03, "3D brush should include the back wall"
            assert editor.goal_actor is actor, "Painting must retain the scene actor"
            editor.operation.setCurrentText("Toggle")
            before_repaint = editor.draft.seeds.copy()
            QTest.mousePress(widget, QtCore.Qt.LeftButton, pos=pos)
            QTest.mouseRelease(widget, QtCore.Qt.LeftButton, pos=pos)
            assert editor.draft.seeds == before_repaint, "Left repaint must retain selected vertices even with Toggle selected"
            editor.draft.seeds.clear()
            QTest.mousePress(widget, QtCore.Qt.LeftButton, pos=pos)
            QTest.mouseRelease(widget, QtCore.Qt.LeftButton, pos=pos)
            assert editor.draft.seeds
            editor.operation.setCurrentText("Remove")
            before_repaint = editor.draft.seeds.copy()
            QTest.mousePress(widget, QtCore.Qt.LeftButton, pos=pos)
            QTest.mouseRelease(widget, QtCore.Qt.LeftButton, pos=pos)
            assert editor.draft.seeds == before_repaint, "Left always adds, independently of click-selection options"
            brush_camera = camera_settings(editor.plotter)
            QTest.mousePress(widget, QtCore.Qt.RightButton, pos=pos)
            QTest.mouseMove(widget, pos + QtCore.QPoint(25, 0))
            QTest.mouseRelease(widget, QtCore.Qt.RightButton, pos=pos + QtCore.QPoint(25, 0))
            assert not editor.draft.seeds
            assert camera_settings(editor.plotter) == brush_camera, "Right erasing must not orbit the camera"
            editor.plotter.render_window.MakeCurrent()
            editor.plotter.screenshot(str(output / "brush_cursor.png"))
            editor.mode.setCurrentText("Inspect")
            editor.select_bottom()
            assert len(editor.draft.seeds) > 1
            editor.coefficient.setValue(1000)
            editor.mode.setCurrentText("Inspect")
            editor.calculate_button.click()
            assert editor.busy
            editor_phase = 1
        elif editor_phase == 1:
            assert editor.draft.heat is not None and editor.preview_ready
            assert editor.contour is not None and len(editor.contour[1]) > 0
            assert editor.save_button.isEnabled(), editor.status.text()
            editor.plotter.render_window.MakeCurrent()
            editor.plotter.screenshot(str(output / "editor_preview.png"))
            editor.grab().save(str(output / "editor_window.png"))
            destination = output / "interactive_goal.npz"
            with patch.object(QtWidgets.QFileDialog, "getSaveFileName", return_value=(str(destination), "")):
                editor.save_button.click()
            assert editor.busy
            editor_phase = 2
    except Exception:
        fail(traceback.format_exc())


def poll():
    global phase, saved_camera, accepted_result
    if w.busy or not w.initialized or w.preview_revision != w.settings_revision:
        return
    try:
        if phase == 0:
            w.accept_preview()
            phase = 1
        elif phase == 1 and w.latest["cycle"] == 1:
            saved_camera = camera_settings(w.plotter)
            accepted_result = w.worker.session.result
            phase = 2
            w.field_editor_button.click()
        elif phase == 2 and editor_phase == 2:
            assert (output / "interactive_goal.npz").is_file()
            assert w.latest["cycle"] == 1
            assert w.worker.session.result is accepted_result
            assert camera_settings(w.plotter) == saved_camera
            assert "goal-" in w.latest["field_path"]
            assert len(w.latest["field_vertices"]) == 2252
            assert w.preview.targets.count > 0
            w.accept_preview()
            phase = 3
        elif phase == 3 and w.latest["cycle"] == 2:
            assert camera_settings(w.plotter) == saved_camera
            assert "Field saved and loaded" in w.log.toPlainText()
            print(json.dumps(dict(passed=True, cycles=2, seed_picking=True, transform_widget=True,
                preview=True, save_and_use=True, brush_drag=True, back_wall=True, fixed_brush_buttons=True,
                camera_preserved=True, output=str(output))), flush=True)
            timer.stop()
            editor_timer.stop()
            w.close()
            app.quit()
    except Exception:
        fail(traceback.format_exc())


timer, editor_timer = QtCore.QTimer(), QtCore.QTimer()
timer.timeout.connect(poll)
editor_timer.timeout.connect(drive_editor)
timer.start(100)
editor_timer.start(100)
QtCore.QTimer.singleShot(180000, lambda: fail("Timed out waiting for field editor checks"))
app.exec()
