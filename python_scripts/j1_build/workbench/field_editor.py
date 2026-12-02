"""First interactive goal-field editor in the existing Qt/VTK workbench."""
from datetime import datetime
from pathlib import Path

import numpy as np
import pyvista as pv
from pyvistaqt import QtInteractor
from PySide6 import QtCore, QtWidgets

from .field_draft import FieldDraft, placement_matrix
from .placement import placement_components
from .placement_gizmo import PlacementGizmo, ScaleControls
from .navigation import capture_camera, restore_camera, configure_navigation
from .appearance import configure_studio_lighting


def mesh_data(vertices, faces):
    return pv.PolyData(vertices, np.c_[np.full(len(faces), 3), faces].ravel())


class FieldJob(QtCore.QObject):
    done = QtCore.Signal(object)
    failed = QtCore.Signal(str)

    def __init__(self, draft, scene, clearance, coefficient, invert, destination=None):
        super().__init__()
        self.draft, self.scene, self.clearance = draft, scene, clearance
        self.coefficient, self.invert, self.destination = coefficient, invert, destination

    @QtCore.Slot()
    def run(self):
        try:
            if self.draft.heat is None or not self.draft.computed:
                self.draft.calculate(self.coefficient, self.invert)
            if self.destination:
                path = self.draft.save(self.destination, *self.scene, self.clearance)
                self.done.emit(dict(path=path))
            else:
                pose, points, lines = self.draft.evaluate(*self.scene, self.clearance)
                self.done.emit(dict(pose=pose, points=points, lines=lines))
        except Exception as exc:
            self.failed.emit(str(exc))


class FieldEditor(QtWidgets.QDialog):
    def __init__(self, field_path, scene_vertices, scene_faces, data_root,
                 clearance_mm=0., parent=None):
        super().__init__(parent)
        self.setLocale(QtCore.QLocale("en_US"))
        self.setWindowTitle("BEHAV3D · Calculate field")
        self.resize(1240, 850)
        self.scene = (np.array(scene_vertices, copy=True), np.array(scene_faces, dtype=np.int32, copy=True))
        self.data_root, self.clearance_mm = Path(data_root), clearance_mm
        self.draft = FieldDraft.from_field(field_path)
        self.saved_path = None
        self.preview_ready = False
        self.busy = False
        self.thread = self.worker = self.affine = self.brush = None
        self.contour = None
        self._save_pending = False
        layout = QtWidgets.QVBoxLayout(self)
        splitter = QtWidgets.QSplitter()
        self.controls_box = QtWidgets.QWidget()
        form = QtWidgets.QFormLayout(self.controls_box)
        self.mesh_label = QtWidgets.QLabel(Path(field_path).name)
        self.mesh_label.setToolTip(str(field_path))
        self.mesh_label.setWordWrap(True)
        form.addRow(self.mesh_label)
        self.units = QtWidgets.QComboBox()
        self.units.addItem("Millimeters", .001)
        self.units.addItem("Meters", 1.)
        form.addRow("Mesh units (on load)", self.units)
        self.load_mesh_button = QtWidgets.QPushButton("Load goal mesh…")
        self.load_mesh_button.clicked.connect(self.choose_mesh)
        form.addRow(self.load_mesh_button)
        self.open_field_button = QtWidgets.QPushButton("Open field definition…")
        self.open_field_button.clicked.connect(self.choose_field)
        form.addRow(self.open_field_button)
        self.mode = QtWidgets.QComboBox()
        self.mode.addItems(["Inspect", "Move mesh", "Select seeds", "Paint seeds"])
        self.mode.currentTextChanged.connect(self.interaction_changed)
        form.addRow("Interaction", self.mode)
        note = QtWidgets.QLabel("Move mesh: drag XYZ handles/rings; the magenta cube scales uniformly; colored cubes scale X/Y/Z.\nRight-drag orbits in Inspect and Move mesh.\nSelect seeds: left-click a vertex.\nPaint seeds: left adds, right removes.\nDrag to paint continuously.")
        note.setWordWrap(True)
        form.addRow(note)
        self.transforms = []
        for label in ("Translate X (mm)", "Translate Y (mm)", "Translate Z (mm)",
                      "Rotate X (deg)", "Rotate Y (deg)", "Rotate Z (deg)"):
            box = QtWidgets.QDoubleSpinBox()
            box.setRange(-100000., 100000.)
            box.setDecimals(3)
            box.setSingleStep(1.)
            box.valueChanged.connect(self.position_changed)
            self.transforms.append(box)
            form.addRow(label, box)
        self.scale_controls = ScaleControls(form, self.position_changed)
        self.scale_control = self.scale_controls.uniform
        self.axis_scales = self.scale_controls.axes
        reset = QtWidgets.QPushButton("Reset placement")
        reset.clicked.connect(self.reset_placement)
        form.addRow(reset)
        self.subdivision = QtWidgets.QSpinBox()
        self.subdivision.setRange(0, 2)
        self.subdivision.setToolTip("Resolution changes clear the seed selection. Set resolution before selecting seeds.")
        self.subdivision.valueChanged.connect(self.resolution_changed)
        form.addRow("Loop subdivision", self.subdivision)
        self.operation = QtWidgets.QComboBox()
        self.operation.addItems(["Toggle", "Add", "Remove"])
        self.operation.setToolTip("Used only in Select seeds. Paint seeds always uses left to add and right to remove.")
        form.addRow("Click selection mode", self.operation)
        self.radius = QtWidgets.QDoubleSpinBox()
        self.radius.setRange(0, 200)
        self.radius.setSuffix(" mm")
        self.radius.setToolTip("3D radius in mm, including nearby vertices on the back side. 0 selects the nearest vertex.")
        form.addRow("Selection radius", self.radius)
        self.bottom_band = QtWidgets.QDoubleSpinBox()
        self.bottom_band.setRange(.01, 200)
        self.bottom_band.setValue(1)
        form.addRow("Bottom band (mm)", self.bottom_band)
        bottom = QtWidgets.QPushButton("Select bottom band")
        bottom.clicked.connect(self.select_bottom)
        form.addRow(bottom)
        clear = QtWidgets.QPushButton("Clear seeds")
        clear.clicked.connect(self.clear_seeds)
        form.addRow(clear)
        self.seed_label = QtWidgets.QLabel()
        form.addRow(self.seed_label)
        self.coefficient = QtWidgets.QDoubleSpinBox()
        self.coefficient.setDecimals(4)
        self.coefficient.setRange(.0001, 1000000.)
        self.coefficient.setValue(self.draft.t_coef)
        self.coefficient.valueChanged.connect(self.field_changed)
        form.addRow("Heat time coefficient", self.coefficient)
        self.invert = QtWidgets.QCheckBox("Invert normalized field")
        self.invert.setChecked(self.draft.invert)
        self.invert.toggled.connect(self.field_changed)
        form.addRow(self.invert)
        self.show_gradient = QtWidgets.QCheckBox("Show gradient arrows")
        self.show_gradient.setChecked(True)
        self.show_gradient.toggled.connect(self.refresh_overlays)
        form.addRow(self.show_gradient)
        self.calculate_button = QtWidgets.QPushButton("Calculate preview")
        self.calculate_button.clicked.connect(self.calculate)
        form.addRow(self.calculate_button)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.controls_box)
        scroll.setMinimumWidth(310)
        scroll.setMaximumWidth(390)
        splitter.addWidget(scroll)
        self.plotter = QtInteractor(self)
        self.plotter.set_background("#fafafa")
        splitter.addWidget(self.plotter.interactor)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([330, 880])
        layout.addWidget(splitter, stretch=1)
        self.status = QtWidgets.QLabel("Edit placement or seeds, then calculate a preview. Green spheres mark seeds.")
        self.status.setWordWrap(True)
        self.status.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
        self.status.setMinimumHeight(36)
        layout.addWidget(self.status)
        buttons = QtWidgets.QHBoxLayout()
        self.save_button = QtWidgets.QPushButton("Save and use…")
        self.save_button.clicked.connect(self.choose_save)
        buttons.addWidget(self.save_button)
        buttons.addStretch()
        cancel = QtWidgets.QPushButton("Cancel")
        cancel.clicked.connect(self.reject)
        buttons.addWidget(cancel)
        layout.addLayout(buttons)
        self.sync_controls()
        self.redraw(frame=True)

    def sync_controls(self):
        for widget, value in ((self.subdivision, self.draft.subdivision),
                              (self.coefficient, self.draft.t_coef), (self.invert, self.draft.invert)):
            blocked = widget.blockSignals(True)
            widget.setChecked(value) if widget is self.invert else widget.setValue(value)
            widget.blockSignals(blocked)
        self.sync_transform_controls()

    def sync_transform_controls(self):
        matrix = self.draft.transform
        translation, rotation, scale = placement_components(self.draft.vertices, matrix)
        for box, value in zip(self.transforms, [*translation, *rotation]):
            blocked = box.blockSignals(True)
            box.setValue(float(value))
            box.blockSignals(blocked)
        self.scale_controls.set_values(scale)

    def stop_interaction(self):
        if self.brush is not None:
            self.brush.close()
            self.brush = None
        self.plotter.disable_picking()
        if self.affine is not None:
            self.affine.remove()
            self.affine = None

    def interaction_changed(self, *_):
        self.stop_interaction()
        self.operation.setEnabled(self.mode.currentText() != "Paint seeds")
        configure_navigation(self.plotter, "Rhino")
        if self.busy:
            return
        if self.mode.currentText() == "Move mesh":
            self.affine = PlacementGizmo(self.plotter, self.goal_actor, self.draft.vertices, self.widget_moved)
        elif self.mode.currentText() == "Select seeds":
            self.plotter.enable_point_picking(self.pick_seed, picker="point", left_clicking=True,
                use_picker=True, show_message=False, show_point=False, tolerance=.015)
        elif self.mode.currentText() == "Paint seeds":
            from .seed_brush import SeedBrush
            if self.radius.value() == 0:
                self.radius.setValue(10.)
            self.brush = SeedBrush(self.plotter, self.goal_actor, self.draft.world_vertices,
                                   self.radius.value, self.paint_seeds)

    def paint_seeds(self, indices, operation):
        if self.busy:
            return
        before = self.draft.seeds.copy()
        if operation == "Add":
            self.draft.seeds.update(indices)
        elif operation == "Remove":
            self.draft.seeds.difference_update(indices)
        if self.draft.seeds == before:
            return
        self.draft.invalidate()
        self.preview_ready = False
        self.contour = None
        self.plotter.remove_actor("editor_gradient", render=False)
        self.plotter.remove_actor("editor_contour", render=False)
        self.goal_actor.mapper.scalar_visibility = False
        self.goal_actor.prop.color = "#b1cfe3"
        self.plotter.remove_actor("editor_seeds", render=False)
        if self.draft.seeds:
            self.plotter.add_points(self.draft.world_vertices[sorted(self.draft.seeds)],
                color="#10a568", point_size=10, render_points_as_spheres=True,
                pickable=False, name="editor_seeds", reset_camera=False)
        self.seed_label.setText(f"{len(self.draft.seeds):,} seeds · {len(self.draft.vertices):,} vertices")
        self.save_button.setEnabled(False)
        self.status.setText("Left adds · right removes. Calculate a new preview when finished. The 3D radius can include back-side vertices.")
        self.plotter.render()

    def redraw(self, frame=False):
        camera = None if frame else capture_camera(self.plotter)
        self.stop_interaction()
        self.plotter.clear()
        configure_studio_lighting(self.plotter)
        self.plotter.add_mesh(mesh_data(*self.scene), color="#d6d5d0", pickable=False)
        mesh = mesh_data(self.draft.vertices, self.draft.faces)
        kwargs = dict(name="editor_goal", show_edges=True, edge_color="#b9ad75",
                      lighting=False, reset_camera=False, opacity=.9)
        if self.draft.heat is not None:
            mesh["heat"] = self.draft.heat
            kwargs.update(scalars="heat", cmap="autumn", clim=(0, 1), show_scalar_bar=False)
        else:
            kwargs.update(color="#b1cfe3")
        self.goal_actor = self.plotter.add_mesh(mesh, **kwargs)
        self.goal_actor.user_matrix = self.draft.transform
        self.refresh_overlays()
        self.interaction_changed()
        if camera is not None:
            restore_camera(self.plotter, camera)
        else:
            self.plotter.view_vector((1, -1, .8), viewup=(0, 0, 1), render=False)
            self.plotter.enable_parallel_projection()
            bounds = np.c_[self.draft.world_vertices.min(0) - .04, self.draft.world_vertices.max(0) + .04]
            self.plotter.reset_camera(bounds=bounds.ravel(), render=False)
        self.plotter.render()

    def refresh_overlays(self, *_):
        for name in ("editor_seeds", "editor_gradient", "editor_contour"):
            self.plotter.remove_actor(name, render=False)
        points = self.draft.world_vertices
        if self.draft.seeds:
            self.plotter.add_points(points[sorted(self.draft.seeds)], color="#10a568", point_size=10,
                render_points_as_spheres=True, pickable=False, name="editor_seeds", reset_camera=False)
        if self.draft.heat is not None and self.show_gradient.isChecked():
            step = max(1, int(np.ceil(len(points) / 220)))
            self.plotter.add_arrows(points[::step], self.draft.gradient()[::step], mag=.008,
                color="#38769e", pickable=False, name="editor_gradient", reset_camera=False)
        if self.contour is not None and len(self.contour[1]):
            vertices, segments = self.contour
            line = pv.PolyData(vertices)
            line.lines = np.c_[np.full(len(segments), 2), segments].ravel()
            self.plotter.add_mesh(line, color="#00b8c5", line_width=3,
                pickable=False, name="editor_contour", reset_camera=False)
        self.seed_label.setText(f"{len(self.draft.seeds):,} seeds · {len(points):,} vertices")
        self.save_button.setEnabled(not self.busy and self.preview_ready and self.draft.heat is not None)
        self.plotter.render()

    def position_changed(self, *_):
        values = [box.value() for box in self.transforms]
        self.draft.transform = placement_matrix(self.draft.vertices, values[:3], values[3:], self.scale_controls.values())
        self.goal_actor.user_matrix = self.draft.transform
        self.contour = None
        self.refresh_overlays()
        self.interaction_changed()
        self.sync_scaled_field()
        self.status.setText("Placement changed. Calculate preview to refresh the phi contour.")

    def widget_moved(self, matrix):
        self.draft.transform = np.array(matrix, copy=True)
        self.goal_actor.user_matrix = self.draft.transform
        self.sync_transform_controls()
        if self.affine is not None:
            self.affine.sync(self.draft.transform)
        self.contour = None
        self.refresh_overlays()
        self.sync_scaled_field()
        self.status.setText("Placement changed. Calculate preview to refresh the phi contour.")

    def sync_scaled_field(self):
        if self.draft.heat is None:
            self.preview_ready = False
            self.save_button.setEnabled(False)
            self.goal_actor.mapper.scalar_visibility = False
            self.goal_actor.prop.color = "#b1cfe3"

    def reset_placement(self):
        self.draft.transform = np.eye(4)
        self.sync_transform_controls()
        self.position_changed()

    def field_changed(self, *_):
        self.draft.invalidate()
        self.contour = None
        self.redraw()
        self.status.setText("Field settings changed. Calculate a new preview before saving.")

    def resolution_changed(self, level):
        try:
            self.draft.set_subdivision(level)
            self.sync_transform_controls()
            self.contour = None
            self.redraw()
            self.status.setText("Resolution changed; seeds were cleared. Select seeds on the new mesh.")
        except Exception as exc:
            self.status.setText(str(exc))

    def pick_seed(self, point, picker=None):
        if self.busy or self.mode.currentText() != "Select seeds":
            return
        if picker is not None and picker.GetActor() != self.goal_actor:
            return
        index = int(picker.GetPointId()) if picker is not None else int(
            np.argmin(np.sum((self.draft.world_vertices - point) ** 2, axis=1)))
        if index < 0:
            return
        self.draft.paint_seed(index, self.radius.value(), self.operation.currentText())
        self.contour = None
        self.redraw()
        self.status.setText("Seed selection changed. Calculate a new preview before saving.")

    def select_bottom(self):
        z = self.draft.world_vertices[:, 2]
        self.draft.seeds = set(np.flatnonzero(z <= z.min() + self.bottom_band.value() * .001).tolist())
        self.draft.invalidate()
        self.contour = None
        self.redraw()

    def clear_seeds(self):
        self.draft.seeds.clear()
        self.draft.invalidate()
        self.contour = None
        self.redraw()

    def choose_mesh(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Load goal mesh", "", "Triangle mesh (*.obj *.stl *.ply)")
        if path:
            self.load_mesh(path)

    def load_mesh(self, path):
        try:
            draft = FieldDraft.from_mesh(path, self.units.currentData())
            self.set_draft(draft, path)
        except Exception as exc:
            self.status.setText(str(exc))

    def choose_field(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Open field definition", "", "Field state (*.npz)")
        if path:
            try:
                self.set_draft(FieldDraft.from_field(path), path)
            except Exception as exc:
                self.status.setText(str(exc))

    def set_draft(self, draft, path):
        self.draft, self.contour = draft, None
        self.preview_ready = False
        self.mesh_label.setText(Path(path).name)
        self.mesh_label.setToolTip(str(path))
        self.sync_controls()
        self.redraw(frame=True)
        self.status.setText("Goal loaded. Position it, select seeds and calculate a preview.")

    def calculate(self):
        self.start_job()

    def choose_save(self):
        folder = self.data_root / "mesh/fields"
        filename = folder / datetime.now().strftime("goal_field_%Y%m%d_%H%M%S.npz")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save field and use", str(filename), "Field state (*.npz)")
        if path:
            self.start_job(path)

    def start_job(self, destination=None):
        if self.busy:
            return
        self.busy = True
        self.stop_interaction()
        self.controls_box.setEnabled(False)
        self.save_button.setEnabled(False)
        self._save_pending = False
        self.status.setText("Saving field…" if destination else "Calculating field and phi preview…")
        self.thread = QtCore.QThread(self)
        self.worker = FieldJob(self.draft, self.scene, self.clearance_mm,
                               self.coefficient.value(), self.invert.isChecked(), destination)
        self.worker.moveToThread(self.thread)
        self.thread.started.connect(self.worker.run)
        self.worker.done.connect(self.job_done)
        self.worker.failed.connect(self.status.setText)
        self.worker.done.connect(self.thread.quit)
        self.worker.failed.connect(self.thread.quit)
        self.thread.finished.connect(self.worker.deleteLater)
        self.thread.finished.connect(self.job_finished)
        self.thread.start()

    def job_done(self, result):
        if "path" in result:
            self.saved_path = result["path"]
            self._save_pending = True
        else:
            self.preview_ready = True
            self.contour = (result["points"], result["lines"])
            self.redraw()
            self.status.setText(f"Preview ready · {len(self.draft.seeds):,} seeds · "
                f"{len(result['lines']):,} phi contour segments · "
                f"{result['pose'].hit_count:,}/{len(self.draft.vertices):,} scan hits")

    def job_finished(self):
        thread = self.thread
        self.thread = self.worker = None
        thread.deleteLater()
        self.busy = False
        self.controls_box.setEnabled(True)
        self.save_button.setEnabled(self.preview_ready and self.draft.heat is not None)
        self.interaction_changed()
        if self._save_pending:
            self.accept()

    def done(self, result):
        if self.busy:
            self.status.setText("Wait for the field calculation to finish before closing.")
            return
        self.stop_interaction()
        self.plotter.close()
        super().done(result)
