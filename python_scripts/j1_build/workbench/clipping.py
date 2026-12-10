"""Interactive display-only clipping; source geometry is never modified."""
from contextlib import contextmanager

import numpy as np
import pyvista as pv
from PySide6 import QtWidgets
from vtkmodules.vtkCommonDataModel import vtkPlane

from .navigation import configure_navigation
from .placement_gizmo import PlacementGizmo


class ClippingPlane:
    def __init__(self, plotter, actors, navigation):
        self.plotter, self.actors, self.navigation = plotter, actors, navigation
        self.plane = vtkPlane()
        self.actor = self.mesh = self.gizmo = None
        self.mappers = set()
        self.capturing = False
        self.group = QtWidgets.QGroupBox("Clipping plane")
        form = QtWidgets.QFormLayout(self.group)
        self.enabled = QtWidgets.QCheckBox("Enable clipping")
        self.handles = QtWidgets.QCheckBox("Show plane and gumball")
        self.handles.setChecked(True)
        self.flip = QtWidgets.QCheckBox("Flip side")
        self.axis = QtWidgets.QComboBox()
        self.axis.addItems(["X", "Y", "Z"])
        self.reset = QtWidgets.QPushButton("Center plane on goal")
        for widget in (self.enabled, self.handles, self.flip):
            form.addRow(widget)
        form.addRow("Align normal", self.axis)
        form.addRow(self.reset)
        note = QtWidgets.QLabel("Drag XYZ handles to move; rings to rotate. Hide the gumball to inspect the cut. Display only; cut faces remain open.")
        note.setWordWrap(True)
        form.addRow(note)
        self.enabled.toggled.connect(self.changed)
        self.handles.toggled.connect(self.changed)
        self.flip.toggled.connect(self.changed)
        self.axis.currentIndexChanged.connect(self.align)
        self.reset.clicked.connect(self.center)
        self.observer = plotter.renderer.AddObserver("StartEvent", self.sync)

    def center(self):
        goal = self.actors().get("goal")
        if goal is None:
            return
        bounds = np.asarray(goal.GetBounds()).reshape(3, 2)
        size = max(float(np.max(np.ptp(bounds, axis=1))) * 1.2, .02)
        if self.actor is not None:
            self.before_clear()
            self.plotter.remove_actor(self.actor, render=False)
        self.mesh = pv.Plane(i_size=size, j_size=size, i_resolution=1, j_resolution=1)
        self.actor = self.plotter.add_mesh(self.mesh, name="clipping_plane_control",
            color="#9aaec0", opacity=.15, show_edges=True, lighting=False,
            reset_camera=False, render=False, pickable=False)
        self.actor.SetUseBounds(False)
        matrix = np.eye(4)
        matrix[:3, 3] = bounds.mean(axis=1)
        self.actor.user_matrix = matrix
        self.align()

    def align(self, *_):
        if self.actor is None:
            return
        normal = np.eye(3)[self.axis.currentIndex()]
        reference = np.array([0., 0., 1.]) if abs(normal[2]) < .9 else np.array([0., 1., 0.])
        tangent = np.cross(reference, normal)
        tangent /= np.linalg.norm(tangent)
        matrix = self.actor.user_matrix.copy()
        matrix[:3, :3] = np.column_stack((tangent, np.cross(normal, tangent), normal))
        self.actor.user_matrix = matrix
        if self.gizmo is not None:
            self.gizmo.sync(matrix)
        self.changed()

    def changed(self, *_):
        if self.enabled.isChecked() and self.actor is None:
            self.center()
            return
        show = self.enabled.isChecked() and self.handles.isChecked() and not self.capturing
        if self.actor is not None:
            self.actor.SetVisibility(show)
            if show and self.gizmo is None:
                self.gizmo = PlacementGizmo(self.plotter, self.actor, self.mesh.points,
                    self.moved, allow_scale=False, handle_picker=True)
                configure_navigation(self.plotter, self.navigation())
            elif not show and self.gizmo is not None:
                self.gizmo.remove()
                self.gizmo = None
                configure_navigation(self.plotter, self.navigation())
        self.sync()
        self.plotter.render()

    def moved(self, _matrix):
        self.sync()

    def sync(self, *_):
        # A shared VTK plane updates during gumball drags. Newly replaced
        # cycle/preview/history actors receive it before their next render.
        active = self.enabled.isChecked() and self.actor is not None
        if active:
            matrix = self.actor.user_matrix
            normal = np.linalg.inv(matrix[:3, :3]).T @ np.array([0., 0., 1.])
            normal /= np.linalg.norm(normal)
            self.plane.SetOrigin(matrix[:3, 3])
            self.plane.SetNormal(normal * (-1 if self.flip.isChecked() else 1))
        mappers = set()
        if active:
            for key, actor in self.actors().items():
                if key in {"axes", "domain", "collision_debug", "collision_endpoint"} or key.endswith("legend"):
                    continue
                mapper = actor.GetMapper() if hasattr(actor, "GetMapper") else None
                if mapper is not None and hasattr(mapper, "AddClippingPlane"):
                    mappers.add(mapper)
        for mapper in self.mappers - mappers:
            mapper.RemoveClippingPlane(self.plane)
        for mapper in mappers - self.mappers:
            mapper.AddClippingPlane(self.plane)
        self.mappers = mappers

    def before_clear(self):
        if self.gizmo is not None:
            self.gizmo.remove()
            self.gizmo = None

    def after_clear(self):
        if self.actor is not None:
            self.plotter.add_actor(self.actor, name="clipping_plane_control", reset_camera=False, render=False)
        self.changed()

    def begin_capture(self):
        self.capturing = True
        self.changed()

    def end_capture(self):
        self.capturing = False
        self.changed()

    @contextmanager
    def capture(self):
        self.begin_capture()
        try:
            yield
        finally:
            self.end_capture()

    def close(self):
        self.before_clear()
        for mapper in self.mappers:
            mapper.RemoveClippingPlane(self.plane)
        self.mappers.clear()
        self.plotter.renderer.RemoveObserver(self.observer)
