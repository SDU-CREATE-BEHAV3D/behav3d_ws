"""Rhino navigation with following translation, rotation and scale handles."""
import numpy as np
import pyvista as pv
from PySide6 import QtCore, QtWidgets
from vtkmodules.vtkRenderingCore import vtkCellPicker

from .navigation import configure_navigation


class ScaleControls:
    def __init__(self, form, callback):
        self.callback = callback
        self.axes = []
        for label in ("Scale X", "Scale Y", "Scale Z", "Uniform scale factor"):
            box = QtWidgets.QDoubleSpinBox()
            box.setRange(.001, 1000.)
            box.setDecimals(4)
            box.setSingleStep(.05)
            box.setValue(1.)
            form.addRow(label, box)
            if len(self.axes) < 3:
                self.axes.append(box)
                box.valueChanged.connect(self.axis_changed)
            else:
                self.uniform = box
                box.valueChanged.connect(self.uniform_changed)

    def values(self):
        return np.array([box.value() for box in self.axes])

    def set_values(self, values):
        values = np.asarray(values)
        for box, value in zip([*self.axes, self.uniform], [*values, np.prod(values) ** (1 / 3)]):
            blocked = box.blockSignals(True)
            box.setValue(float(value))
            box.blockSignals(blocked)

    def axis_changed(self, *_):
        self.set_values(self.values())
        self.callback()

    def uniform_changed(self, value):
        current = self.values()
        ratio = np.clip(value / np.prod(current) ** (1 / 3), np.max(.001 / current), np.min(1000 / current))
        self.set_values(current * ratio)
        self.callback()


class PlacementGizmo(QtCore.QObject):
    def __init__(self, plotter, actor, vertices, callback, *, allow_scale=True, handle_picker=False):
        super().__init__(plotter.interactor)
        self.plotter, self.actor, self.callback = plotter, actor, callback
        self.center = np.asarray(vertices).mean(0)
        self.drag = None
        self.closed = False
        self.allow_scale = allow_scale
        self.previous_picker = plotter.iren.interactor.GetPicker() if handle_picker else None
        self.handle_picker = None
        self.scale_actor = plotter.add_mesh(pv.Cube(), color="#c64c99", lighting=False,
            reset_camera=False, render=False)
        self.scale_actor.SetUseBounds(False)
        self.axis_scale_actors = [plotter.add_mesh(pv.Cube(), color=color, lighting=False,
            reset_camera=False, render=False) for color in ("#dd504e", "#45a35e", "#4e81d5")]
        for handle in self.axis_scale_actors:
            handle.SetUseBounds(False)
        for handle in [self.scale_actor, *self.axis_scale_actors]:
            handle.SetVisibility(allow_scale)
        matrix = actor.user_matrix
        origin = self.center @ matrix[:3, :3].T + matrix[:3, 3]
        self.native = plotter.add_affine_transform_widget(actor, origin=tuple(origin), release_callback=self.released)
        if handle_picker:
            # Hardware selection fails with some SSAO render passes. Pick only
            # handle triangles on the CPU, independent of scene occlusion.
            self.handle_picker = vtkCellPicker()
            self.handle_picker.SetTolerance(.005)
            self.handle_picker.PickFromListOn()
            for handle in self.native._arrows + self.native._circles:
                self.handle_picker.AddPickList(handle)
            plotter.iren.interactor.SetPicker(self.handle_picker)
        plotter.interactor.installEventFilter(self)
        self.sync(matrix)
        configure_navigation(plotter, "Rhino")

    @property
    def origin(self):
        return self.native.origin

    def sync(self, matrix):
        self.native.origin = self.center @ matrix[:3, :3].T + matrix[:3, 3]
        # PyVista caches the actor matrix internally; rebase after external scale edits.
        self.native._cached_matrix = np.array(matrix, copy=True)
        length = max(self.actor.GetLength(), .001)
        rotation = matrix[:3, :3] / np.linalg.norm(matrix[:3, :3], axis=0)
        self.native.axes = rotation.T
        self.scale_actor.position = np.asarray(self.native.origin) + length * .2 * rotation @ (np.ones(3) / np.sqrt(3))
        self.scale_actor.scale = (length * .025,) * 3
        for axis, actor in enumerate(self.axis_scale_actors):
            actor.position = np.asarray(self.native.origin) + length * .25 * rotation[:, axis]
            actor.scale = (length * .025,) * 3

    def released(self, matrix):
        self.callback(matrix)
        self.sync(matrix)
        # The stock affine widget restores trackball on every left-button release.
        configure_navigation(self.plotter, "Rhino")

    def display_position(self, point):
        renderer = self.plotter.renderer
        renderer.SetWorldPoint(*point, 1.)
        renderer.WorldToDisplay()
        x, y, _ = renderer.GetDisplayPoint()
        width, height = self.plotter.render_window.GetSize()
        widget = self.plotter.interactor
        return np.array([x * widget.width() / width, widget.height() - 1 - y * widget.height() / height])

    def handle_position(self, axis=None):
        actor = self.scale_actor if axis is None else self.axis_scale_actors[axis]
        return self.display_position(actor.position)

    def eventFilter(self, watched, event):
        if not self.allow_scale:
            return False
        kind = event.type()
        if kind == QtCore.QEvent.Type.MouseButtonPress and event.button() == QtCore.Qt.LeftButton:
            position = np.array([event.position().x(), event.position().y()])
            handles = [None, 0, 1, 2]
            distances = [np.linalg.norm(position - self.handle_position(axis)) for axis in handles]
            selected = int(np.argmin(distances))
            if distances[selected] <= 12:
                axis = handles[selected]
                direction = self.handle_position(axis) - self.display_position(self.origin)
                direction /= max(np.linalg.norm(direction), 1e-12)
                self.drag = (position, self.actor.user_matrix.copy(), np.asarray(self.origin), axis, direction)
                return True
        elif kind == QtCore.QEvent.Type.MouseMove and self.drag is not None:
            start, original, center, axis, direction = self.drag
            delta_xy = np.array([event.position().x(), event.position().y()]) - start
            delta = delta_xy[0] - delta_xy[1] if axis is None else delta_xy @ direction
            scale = np.linalg.norm(original[:3, :3], axis=0)
            factor = np.exp(np.clip(delta / 180., -20, 20))
            ratio = np.ones(3)
            if axis is None:
                ratio[:] = np.clip(factor, np.max(.001 / scale), np.min(1000 / scale))
            else:
                ratio[axis] = np.clip(scale[axis] * factor, .001, 1000) / scale[axis]
            matrix = original.copy()
            matrix[:3, :3] *= ratio
            matrix[:3, 3] = center - matrix[:3, :3] @ self.center
            self.actor.user_matrix = matrix
            self.callback(matrix)
            self.sync(matrix)
            self.plotter.render()
            return True
        elif kind == QtCore.QEvent.Type.MouseButtonRelease and event.button() == QtCore.Qt.LeftButton and self.drag is not None:
            self.drag = None
            configure_navigation(self.plotter, "Rhino")
            return True
        return False

    def remove(self):
        if self.closed:
            return
        self.closed = True
        self.plotter.interactor.removeEventFilter(self)
        self.native.remove()
        if self.handle_picker is not None:
            self.plotter.iren.interactor.SetPicker(self.previous_picker)
        self.plotter.remove_actor(self.scale_actor, render=False)
        for actor in self.axis_scale_actors:
            self.plotter.remove_actor(actor, render=False)
        self.deleteLater()
