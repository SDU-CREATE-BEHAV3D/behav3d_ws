"""Preview and apply rigid placement of a session-owned scene mesh."""
from pathlib import Path

import numpy as np
from PySide6 import QtCore, QtWidgets
from pyvistaqt import QtInteractor
from scipy.spatial.transform import Rotation

from .field_draft import placement_matrix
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
        note = QtWidgets.QLabel("Drag the XYZ handles/rings or edit the values.\nApply updates raycasting and retains accepted beads.\nSwitching meshes discards unapplied edits.")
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
        center = self.vertices.mean(0)
        translation = (self.matrix[:3, 3] - center + self.matrix[:3, :3] @ center) * 1000
        angles = Rotation.from_matrix(self.matrix[:3, :3]).as_euler("xyz", degrees=True)
        for control, value in zip(self.controls, [*translation, *angles]):
            blocked = control.blockSignals(True)
            control.setValue(float(value))
            control.blockSignals(blocked)

    def install_widget(self):
        if self.affine is not None:
            self.affine.remove()
        center = self.vertices.mean(0) @ self.matrix[:3, :3].T + self.matrix[:3, 3]
        self.affine = self.plotter.add_affine_transform_widget(self.actor,
            origin=tuple(center), release_callback=self.widget_moved)

    def values_changed(self, *_):
        values = [control.value() for control in self.controls]
        self.matrix = placement_matrix(self.vertices, values[:3], values[3:])
        self.actor.user_matrix = self.matrix
        self.install_widget()
        self.plotter.render()

    def widget_moved(self, matrix):
        self.matrix = np.array(matrix, copy=True)
        self.sync_controls()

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
