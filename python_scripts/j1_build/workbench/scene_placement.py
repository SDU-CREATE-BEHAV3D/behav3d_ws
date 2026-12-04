"""Preview placement and uniform scale of a session-owned scene mesh."""
from pathlib import Path

import numpy as np
from PySide6 import QtCore, QtWidgets
from pyvistaqt import QtInteractor

from .field_draft import placement_matrix
from .placement import placement_components
from .placement_gizmo import PlacementGizmo, ScaleControls
from .field_editor import mesh_data
from .scene_inputs import build_scene_base, load_scene_mesh
from .navigation import capture_camera, restore_camera, configure_navigation
from .appearance import configure_studio_lighting


class ScenePlacement(QtWidgets.QDialog):
    def __init__(self, result, parent=None):
        super().__init__(parent)
        self.setWindowTitle("BEHAV3D · Move added mesh")
        self.setLocale(QtCore.QLocale("en_US"))
        self.resize(1100, 760)
        self.result = result
        self.records = result["scene_meshes"]
        self.affine = None
        self.matrix = np.eye(4)
        layout = QtWidgets.QVBoxLayout(self)
        split = QtWidgets.QSplitter()
        panel = QtWidgets.QWidget()
        panel.setMaximumWidth(340)
        form = QtWidgets.QFormLayout(panel)
        self.selection = QtWidgets.QComboBox()
        for i, record in enumerate(self.records):
            self.selection.addItem(f"{i + 1}. {Path(record['source_path']).name}")
        form.addRow("Added mesh", self.selection)
        note = QtWidgets.QLabel("Drag XYZ handles/rings; drag the magenta cube for uniform scale or colored cubes for X/Y/Z.\nRight-drag orbits; Shift+right pans; Ctrl+right zooms.\nApply updates raycasting and retains accepted beads.\nSwitching meshes discards unapplied edits.")
        note.setWordWrap(True)
        form.addRow(note)
        self.controls = []
        for name in ("Translate X (mm)", "Translate Y (mm)", "Translate Z (mm)",
                     "Rotate X (deg)", "Rotate Y (deg)", "Rotate Z (deg)"):
            box = QtWidgets.QDoubleSpinBox()
            box.setRange(-100000, 100000)
            box.setDecimals(3)
            box.valueChanged.connect(self.values_changed)
            self.controls.append(box)
            form.addRow(name, box)
        self.scale_controls = ScaleControls(form, self.values_changed)
        self.scale_control = self.scale_controls.uniform
        self.axis_scales = self.scale_controls.axes
        reset = QtWidgets.QPushButton("Reset to imported placement")
        reset.clicked.connect(self.reset)
        form.addRow(reset)
        split.addWidget(panel)
        self.plotter = QtInteractor(self)
        self.plotter.set_background("#fafafa")
        split.addWidget(self.plotter.interactor)
        split.setStretchFactor(1, 1)
        layout.addWidget(split, stretch=1)
        self.status = QtWidgets.QLabel("Preview only until Apply placement is pressed.")
        layout.addWidget(self.status)
        buttons = QtWidgets.QDialogButtonBox()
        self.apply_button = buttons.addButton("Apply placement", QtWidgets.QDialogButtonBox.AcceptRole)
        buttons.addButton(QtWidgets.QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        self.selection.currentIndexChanged.connect(self.select_mesh)
        self.select_mesh(0, frame=True)

    @property
    def selected_index(self):
        return self.selection.currentIndex()

    def select_mesh(self, index, frame=False):
        try:
            inputs = self.result["session_inputs"]
            base = build_scene_base(inputs["scan_mesh"], inputs["scan_scale"], inputs["scan_yaw"], self.records, exclude=index)
            record = self.records[index]
            mesh = load_scene_mesh(record["path"], record["scale"], record["yaw"])
            vertices, faces = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
        except Exception as exc:
            self.status.setText(str(exc))
            self.apply_button.setEnabled(False)
            return
        self.vertices = vertices
        self.matrix = np.asarray(record.get("transform", np.eye(4)), dtype=float).copy()
        camera = None if frame else capture_camera(self.plotter)
        if self.affine is not None:
            self.affine.remove()
            self.affine = None
        self.plotter.clear()
        configure_studio_lighting(self.plotter)
        self.plotter.add_mesh(mesh_data(np.asarray(base.vertices), np.asarray(base.triangles)),
            color="#d6d5d0", pickable=False)
        surface = self.result["surface"]
        if not surface.is_empty:
            self.plotter.add_mesh(mesh_data(surface.vertices, surface.faces), color="#eeeae0", pickable=False)
        self.plotter.add_mesh(mesh_data(self.result["field_vertices"], self.result["field_faces"]),
            color="#ffe785", opacity=.25, lighting=False, pickable=False)
        self.actor = self.plotter.add_mesh(mesh_data(vertices, faces), color="#e9a365", reset_camera=False)
        self.actor.user_matrix = self.matrix
        configure_navigation(self.plotter, "Rhino")
        self.sync_controls()
        self.install_widget()
        if camera is None:
            self.plotter.view_vector((1, -1, .8), viewup=(0, 0, 1), render=False)
            self.plotter.enable_parallel_projection()
            self.plotter.reset_camera(render=False)
        else:
            restore_camera(self.plotter, camera)
        self.apply_button.setEnabled(True)
        self.plotter.render()

    def sync_controls(self):
        translation, angles, scale = placement_components(self.vertices, self.matrix)
        for control, value in zip(self.controls, [*translation, *angles]):
            blocked = control.blockSignals(True)
            control.setValue(float(value))
            control.blockSignals(blocked)
        self.scale_controls.set_values(scale)

    def install_widget(self):
        if self.affine is not None:
            self.affine.remove()
        self.affine = PlacementGizmo(self.plotter, self.actor, self.vertices, self.widget_moved)

    def values_changed(self, *_):
        values = [control.value() for control in self.controls]
        self.matrix = placement_matrix(self.vertices, values[:3], values[3:], self.scale_controls.values())
        self.actor.user_matrix = self.matrix
        self.install_widget()
        self.plotter.render()

    def widget_moved(self, matrix):
        self.matrix = np.array(matrix, copy=True)
        self.actor.user_matrix = self.matrix
        self.sync_controls()
        if self.affine is not None:
            self.affine.sync(self.matrix)

    def reset(self):
        self.matrix = np.eye(4)
        self.actor.user_matrix = self.matrix
        self.sync_controls()
        self.install_widget()
        self.plotter.render()

    def done(self, result):
        if self.affine is not None:
            self.affine.remove()
        self.plotter.close()
        super().done(result)
