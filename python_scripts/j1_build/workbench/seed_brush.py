"""Click-and-drag seed painting with a world-space radius and cursor ring."""
from time import perf_counter

import numpy as np
import pyvista as pv
from PySide6 import QtCore
from vtkmodules.vtkRenderingCore import vtkActor2D, vtkCellPicker, vtkPolyDataMapper2D


class SeedBrush(QtCore.QObject):
    def __init__(self, plotter, actor, points, radius, callback):
        super().__init__(plotter.interactor)
        self.plotter, self.widget = plotter, plotter.interactor
        self.points = np.asarray(points)
        self.radius, self.callback = radius, callback
        self.picker = vtkCellPicker()
        self.picker.SetTolerance(.005)
        self.picker.PickFromListOn()
        self.picker.AddPickList(actor)
        self.dragging = False
        self.button = None
        self.touched = set()
        self.last_point = None
        self.last_move = 0.
        self.ring = pv.PolyData(np.zeros((65, 3)))
        self.ring.lines = np.r_[65, np.arange(65)]
        mapper = vtkPolyDataMapper2D()
        mapper.SetInputData(self.ring)
        self.ring_actor = vtkActor2D()
        self.ring_actor.SetMapper(mapper)
        self.ring_actor.GetProperty().SetColor(.14, .49, .81)
        self.ring_actor.GetProperty().SetLineWidth(2)
        plotter.add_actor(self.ring_actor, name="seed_brush_cursor", pickable=False, reset_camera=False)
        self.ring_actor.SetVisibility(False)
        self.tracking = self.widget.hasMouseTracking()
        self.widget.setMouseTracking(True)
        self.widget.installEventFilter(self)

    def close(self):
        self.widget.removeEventFilter(self)
        self.widget.setMouseTracking(self.tracking)
        self.plotter.remove_actor("seed_brush_cursor", render=False)
        self.deleteLater()

    def stamp(self, point):
        """Interpolate a stroke and visit each vertex at most once per stroke."""
        radius = self.radius() * .001
        center = np.asarray(point)
        if self.last_point is not None and radius > 0:
            segment = center - self.last_point
            length_squared = float(np.dot(segment, segment))
            if length_squared > 1e-20:
                alpha = np.clip((self.points - self.last_point) @ segment / length_squared, 0, 1)
                center = self.last_point + alpha[:, None] * segment
        distance = np.linalg.norm(self.points - center, axis=1)
        indices = [int(np.argmin(distance))] if radius <= 0 else np.flatnonzero(distance <= radius)
        selected = set(int(i) for i in indices)
        new = selected - self.touched
        if new:
            self.callback(new, "Add" if self.button == QtCore.Qt.LeftButton else "Remove")
            self.touched.update(new)
        self.last_point = np.array(point, copy=True)

    def cursor_at(self, x, y):
        width, height = self.plotter.render_window.GetSize()
        px = x * width / max(1, self.widget.width())
        py = (self.widget.height() - 1 - y) * height / max(1, self.widget.height())
        if not self.picker.Pick(px, py, 0, self.plotter.renderer):
            self.ring_actor.SetVisibility(False)
            self.last_point = None
            self.plotter.render()
            return None
        point = np.asarray(self.picker.GetPickPosition())
        camera = self.plotter.renderer.camera
        normal = np.asarray(camera.GetDirectionOfProjection())
        right = np.cross(normal, camera.up)
        right /= max(np.linalg.norm(right), 1e-12)
        angle = np.linspace(0, 2 * np.pi, 65)
        radius = max(self.radius() * .001, .0005)
        renderer = self.plotter.renderer
        renderer.SetWorldPoint(*point, 1.)
        renderer.WorldToDisplay()
        center = np.asarray(renderer.GetDisplayPoint())[:2]
        renderer.SetWorldPoint(*(point + right * radius), 1.)
        renderer.WorldToDisplay()
        pixels = np.linalg.norm(np.asarray(renderer.GetDisplayPoint())[:2] - center)
        # A screen overlay keeps the full radius indicator visible over the mesh.
        self.ring.points = np.c_[center[0] + pixels * np.cos(angle),
                                 center[1] + pixels * np.sin(angle), np.zeros(65)]
        self.ring_actor.SetVisibility(True)
        self.plotter.render()
        return point

    def eventFilter(self, watched, event):
        kind = event.type()
        paint_buttons = (QtCore.Qt.LeftButton, QtCore.Qt.RightButton)
        if kind == QtCore.QEvent.Type.MouseButtonPress and event.button() in paint_buttons:
            self.dragging = True
            self.button = event.button()
            self.ring_actor.GetProperty().SetColor(*((.14, .49, .81) if self.button == QtCore.Qt.LeftButton else (.85, .25, .20)))
            self.touched.clear()
            self.last_point = None
            point = self.cursor_at(event.position().x(), event.position().y())
            if point is not None:
                self.stamp(point)
            return True
        if kind == QtCore.QEvent.Type.MouseMove:
            if perf_counter() - self.last_move < 1 / 30:
                return self.dragging
            self.last_move = perf_counter()
            point = self.cursor_at(event.position().x(), event.position().y())
            if self.dragging and point is not None:
                self.stamp(point)
            return self.dragging
        if kind == QtCore.QEvent.Type.MouseButtonRelease and event.button() in paint_buttons:
            if event.button() != self.button:
                return True
            if self.dragging:
                point = self.cursor_at(event.position().x(), event.position().y())
                if point is not None:
                    self.stamp(point)
            self.dragging = False
            self.button = None
            self.ring_actor.GetProperty().SetColor(.14, .49, .81)
            self.last_point = None
            return True
        if kind == QtCore.QEvent.Type.Leave:
            self.dragging = False
            self.button = None
            self.ring_actor.SetVisibility(False)
            self.last_point = None
            self.plotter.render()
        if kind == QtCore.QEvent.Type.ContextMenu:
            return True
        return False
