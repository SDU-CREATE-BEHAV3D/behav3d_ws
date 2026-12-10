"""Native Qt panels and the existing PyVista/DDS drawing stack."""
from dataclasses import asdict, replace
from datetime import datetime
from pathlib import Path
import tempfile
import traceback
from time import perf_counter

import numpy as np
import pyvista as pv
from PySide6 import QtCore, QtWidgets
from pyvistaqt import QtInteractor

from lib_scalar.viz_dds import attach_viewer, add_colored_point_cloud, add_line_segments
from .config import Parameters, SimulationOptions, DisplayOptions
from .captures import CaptureDialog, load_capture_options, save_capture_options
from .clipping import ClippingPlane
from .session import Session
from .appearance import arctic_display, configure_studio_lighting, set_contact_shading, surface_material
from .navigation import capture_camera, configure_navigation, restore_camera, frame_paper_geometry
from .telemetry import event
from .target_frames import AXIS_COLORS, frame_glyphs, select_target_frames
from .target_history import load_frame_yaml
from .orientation_display import TILT_CMAP, TILT_TITLE, signed_vertical_tilt, spaced_vector_indices, open_edge_indices
from .preferences import (DEFAULTS_PATH, load_defaults, options_from_dict, save_defaults,
                          camera_settings, apply_camera_settings)
from .state import save_state, load_state


class Worker(QtCore.QObject):
    done = QtCore.Signal(object)
    failed = QtCore.Signal(object)

    def __init__(self, paths):
        super().__init__()
        self.paths = paths
        self.session = None

    @QtCore.Slot(object)
    def dispatch(self, job):
        start = perf_counter()
        output = self.session.output if self.session is not None and job["action"] != "new" else None
        try:
            action = job["action"]
            extra = None
            if output is not None:
                event(output, action, "started", cycle=self.session.revision)
            if action == "new":
                session = Session(**self.paths, options=job["options"])
                output = session.output
                event(output, action, "started", cycle=0)
                preview = session.prepare(job["parameters"], include_phantom=job.get("phantom", True))
                self.session = session
            elif action == "preview":
                preview = self.session.prepare(job["parameters"], include_phantom=job.get("phantom", True),
                    refresh_orientation=job.get("refresh_orientation", False))
            elif action == "clear_beads":
                previous = self.session.output
                session = self.session.without_beads(options=job["options"])
                preview = session.prepare(job["parameters"], include_phantom=job.get("phantom", True))
                self.session = session
                output = session.output
                extra = dict(previous_output=str(previous))
            elif action == "accept":
                extra = self.session.accept(job["token"])
                preview = None
            elif action == "export":
                extra = self.session.export()
                preview = self.session.preview
            elif action == "offset":
                extra = self.session.offset_diagnostic()
                preview = self.session.preview
            elif action == "phantom":
                extra = self.session.preview_phantom(job["token"])
                preview = self.session.preview
            elif action == "load_target_yaml":
                points, z_dirs = load_frame_yaml(job["target_yaml_path"])
                extra = {"path": job["target_yaml_path"], "points": points, "z_dirs": z_dirs}
                preview = self.session.preview
            elif action == "add_scene_mesh":
                extra = self.session.add_scene_mesh(job["mesh_path"], scale=job["mesh_scale"])
                preview = None
            elif action == "move_scene_mesh":
                extra = self.session.move_scene_mesh(job["mesh_index"], job["mesh_transform"])
                preview = None
            elif action == "use_field":
                extra = self.session.use_field(job["field_path"], require_editor=job.get("require_editor", True))
                self.paths.update(field_path=self.session.fixed_field_path,
                                  original_path=self.session.original_field_path)
                preview = None
            elif action == "save_state":
                extra = save_state(self.session, job["state_path"], job["parameters"], job["view"])
                preview = self.session.preview
            elif action == "open_state":
                session, parameters, view = load_state(job["state_path"], self.paths)
                preview = session.prepare(parameters, include_phantom=view["display"]["layers"].get("phantom", True))
                self.session = session
                self.paths.update(field_path=session.fixed_field_path, original_path=session.original_field_path,
                                  scan_path=session.scan_path, scan_scale=session.scan_scale, scan_yaw=session.scan_yaw)
                output = session.output
                extra = dict(parameters=asdict(parameters), simulation=asdict(session.options), view=view)
            else:
                raise ValueError(action)
            s = self.session
            domain = s.domain_for_display()
            worker_seconds = perf_counter() - start
            event(output, action, "finished", cycle=s.revision, seconds=worker_seconds)
            self.done.emit({"job": job, "preview": preview, "extra": extra,
                "cycle": s.revision, "surface": s.surface,
                "field_vertices": s.field.field_vertices_scaled + np.asarray(s.field.offset_xyz),
                "field_path": str(s.field_path),
                "field_faces": s.field.field_faces, "heat": s.field.heat_norm,
                "scan_vertices": np.asarray(s.base.vertices), "scan_faces": np.asarray(s.base.triangles),
                "scene_mesh_count": len(s.scene_meshes),
                "scene_meshes": [dict(record) for record in s.scene_meshes],
                "last_targets": s.last_targets, "history": list(s.history), "output": s.output,
                "target_history_points": s.target_history.points,
                "target_history_z_dirs": s.target_history.z_dirs,
                "grid": s.simulator.domain.grid_shape if s.simulator else None,
                "domain": domain,
                "domain_planned": s.simulator is None,
                "session_inputs": dict(scan_mesh=str(s.scan_path.resolve()), scan_scale=s.scan_scale,
                    scan_yaw=s.scan_yaw, field_state=str(s.fixed_field_path.resolve()),
                    original_field_state=str(s.original_field_path.resolve())),
                "worker_s": worker_seconds,
                "geometry_builds": s.geometry_builds})
        except Exception as exc:
            if output is not None:
                event(output, job["action"], "failed", seconds=perf_counter() - start, error=str(exc))
            self.failed.emit({"job": job, "error": str(exc), "traceback": traceback.format_exc()})


def polydata(vertices, faces):
    return pv.PolyData(vertices, np.c_[np.full(len(faces), 3), faces].ravel())


class Workbench(QtWidgets.QMainWindow):
    requested = QtCore.Signal(object)

    def __init__(self, paths, off_screen=False, preferences_path=DEFAULTS_PATH):
        super().__init__()
        self.setLocale(QtCore.QLocale("en_US"))
        self.setWindowTitle("BEHAV3D · J1 Workbench")
        self.resize(1440, 920)
        self.busy = False
        self.settings_revision = 0
        self.preview_revision = -1
        self.preview = self.latest = None
        self.running = False
        self.remaining = 0
        self.actors = {}
        self.meshes = {}
        self.edge_sources = {}
        self.frame_sources = {}
        self.loaded_targets = None
        self.initialized = False
        self.scene_field_path = None
        self.review_cycle = None
        self.controls = {}
        self.layers = {}
        self.preferences_path = Path(preferences_path)
        self.capture_preferences_path = self.preferences_path.with_name(self.preferences_path.stem + "_captures.json")
        self.capture_options = load_capture_options(self.capture_preferences_path)
        self.preferences_error = None
        try:
            saved = load_defaults(self.preferences_path)
        except (ValueError, OSError, TypeError) as exc:
            saved = {}
            self.preferences_error = str(exc)
        self.parameter_defaults = options_from_dict(Parameters, saved.get("parameters", {}))
        self.simulation_defaults = options_from_dict(SimulationOptions, saved.get("simulation", {}))
        self.display_defaults = options_from_dict(DisplayOptions, saved.get("display", {}))
        if not self.capture_preferences_path.exists():
            self.capture_options = replace(self.capture_options,
                transparent=saved.get("display", {}).get("capture_transparent_background", True))
        if not saved.get("display"):
            self.display_defaults = arctic_display(self.display_defaults)
        self.startup_camera = saved.get("camera")
        self.setStyleSheet("""
            QMainWindow, QWidget { background: #f5f6f8; color: #26323e; font-size: 12px; }
            QGroupBox { background: white; border: 1px solid #dce1e7; border-radius: 6px; margin-top: 12px; padding-top: 14px; font-weight: 600; }
            QPushButton { background: white; border: 1px solid #cbd4df; border-radius: 5px; padding: 7px 10px; }
            QPushButton:hover { background: #e4eef8; }
            QPushButton:disabled { color: #9ca8b4; background: #eef1f5; }
            QSpinBox, QDoubleSpinBox, QComboBox { background: white; padding: 3px; border: 1px solid #cbd4df; border-radius: 3px; }
            QPlainTextEdit { background: white; border: 1px solid #dce1e7; font-family: Consolas; font-size: 11px; }
        """)
        container = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(container)
        bar = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel("BEHAV3D  /  J1")
        title.setStyleSheet("font-size: 20px; font-weight: 700; padding: 8px;")
        bar.addWidget(title)
        bar.addStretch()
        self.preview_button = self.button("Preview", self.regenerate, bar)
        self.accept_button = self.button("Accept batch", self.accept_preview, bar)
        self.run_button = self.button("Run", self.run_cycles, bar)
        self.run_count = QtWidgets.QSpinBox()
        self.run_count.setRange(1, 1000)
        self.run_count.setValue(self.display_defaults.run_cycles)
        self.run_count.setSuffix(" cycles")
        bar.addWidget(self.run_count)
        self.pause_button = self.button("Pause", self.pause, bar)
        self.export_button = self.button("Export", lambda: self.submit("export"), bar)
        layout.addLayout(bar)
        storage = QtWidgets.QHBoxLayout()
        self.save_defaults_button = self.button("Save defaults", self.save_current_defaults, storage)
        self.save_state_button = self.button("Save state…", self.choose_save_state, storage)
        self.open_state_button = self.button("Open state…", self.choose_open_state, storage)
        self.load_sequence_button = self.button("Load sequence field…", self.choose_sequence_field, storage)
        self.load_sequence_button.setToolTip("Load a precomputed goal/sequence NPZ. Retains accepted beads and the environment; does not recalculate the sequence field.")
        self.field_editor_button = self.button("Calculate field…", self.choose_field_editor, storage)
        self.captures_button = self.button("Save captures", self.save_captures, storage)
        self.captures_button.setToolTip("Choose views, transparent background and resolution. Capture options are remembered between sessions.")
        storage.addStretch()
        layout.addLayout(storage)
        self.status = QtWidgets.QLabel("Loading session…")
        self.status.setStyleSheet("padding: 7px; background: #e8edf3; border-radius: 4px;")
        layout.addWidget(self.status)
        self.plotter = QtInteractor(container, off_screen=off_screen, lighting="light kit")
        self.plotter.set_background(self.display_defaults.background_color)
        configure_studio_lighting(self.plotter, settings=self.display_defaults)
        self.overlay = attach_viewer(self.plotter)
        layout.addWidget(self.plotter.interactor, stretch=1)
        timeline = QtWidgets.QHBoxLayout()
        self.timeline_label = QtWidgets.QLabel("Live")
        self.timeline_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.timeline_slider.setRange(0, 1)
        self.timeline_slider.setValue(1)
        self.timeline_slider.setToolTip("Visual history from saved targets. Historical beads are nominal, unfused geometry.")
        self.live_button = QtWidgets.QPushButton("Live")
        self.live_button.clicked.connect(self.return_live)
        timeline.addWidget(self.timeline_label)
        timeline.addWidget(self.timeline_slider, stretch=1)
        timeline.addWidget(self.live_button)
        layout.addLayout(timeline)
        self.timeline_timer = QtCore.QTimer(self)
        self.timeline_timer.setSingleShot(True)
        self.timeline_timer.setInterval(180)
        self.timeline_timer.timeout.connect(self.show_review)
        self.timeline_slider.valueChanged.connect(self.timeline_changed)
        self.setCentralWidget(container)
        self._panels()
        if self.preferences_error:
            self.log.appendPlainText("Saved defaults ignored; using config.py: " + self.preferences_error)
        self.timer = QtCore.QTimer(self)
        self.timer.setSingleShot(True)
        self.timer.setInterval(350)
        self.timer.timeout.connect(self.regenerate)
        self.thread = QtCore.QThread(self)
        self.worker = Worker(paths)
        self.worker.moveToThread(self.thread)
        self.requested.connect(self.worker.dispatch)
        self.worker.done.connect(self.completed)
        self.worker.failed.connect(self.failed)
        self.thread.finished.connect(self.worker.deleteLater)
        self.thread.start()
        self.plotter.add_key_event("n", self.accept_preview)
        self.plotter.add_key_event("space", self.pause)
        QtCore.QTimer.singleShot(0, lambda: self.submit("new"))

    def button(self, label, callback, layout):
        button = QtWidgets.QPushButton(label)
        button.clicked.connect(callback)
        layout.addWidget(button)
        return button

    def _group(self, parent, title):
        box = QtWidgets.QGroupBox(title)
        form = QtWidgets.QFormLayout(box)
        parent.addWidget(box)
        return form

    def _number(self, form, label, name, value, low, high, decimals=2, structural=False):
        defaults = self.simulation_defaults if structural else self.parameter_defaults
        value = getattr(defaults, name, value)
        integer = isinstance(value, int)
        widget = QtWidgets.QSpinBox() if integer else QtWidgets.QDoubleSpinBox()
        if not integer:
            widget.setDecimals(decimals)
            widget.setSingleStep(0.5 if high > 1 else 0.05)
        widget.setRange(low, high)
        widget.setValue(value)
        widget.setObjectName(name)
        form.addRow(label, widget)
        self.controls[name] = widget
        if not structural:
            widget.valueChanged.connect(self.parameters_changed)
        return widget

    def _check(self, form, label, name, value):
        value = getattr(self.parameter_defaults, name, value)
        widget = QtWidgets.QCheckBox(label)
        widget.setChecked(value)
        widget.stateChanged.connect(self.parameters_changed)
        self.controls[name] = widget
        form.addRow(widget)

    def _combo(self, form, label, name, values, current):
        default = getattr(self.parameter_defaults, name, current)
        current = format(default, "g") if isinstance(default, float) else str(default)
        widget = QtWidgets.QComboBox()
        widget.addItems(values)
        widget.setCurrentText(current)
        widget.currentTextChanged.connect(self.parameters_changed)
        self.controls[name] = widget
        form.addRow(label, widget)

    def _panels(self):
        dock = QtWidgets.QDockWidget("Parameters and layers", self)
        dock.setFeatures(QtWidgets.QDockWidget.DockWidgetMovable | QtWidgets.QDockWidget.DockWidgetFloatable)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        panel = QtWidgets.QWidget()
        self.parameter_panel = panel
        column = QtWidgets.QVBoxLayout(panel)
        note = QtWidgets.QLabel("Changes update the preview.\nOnly Accept batch adds material.")
        note.setWordWrap(True)
        column.addWidget(note)
        form = self._group(column, "Scene inputs")
        self.scene_mesh_units = QtWidgets.QComboBox()
        self.scene_mesh_units.addItem("Millimeters", 0.001)
        self.scene_mesh_units.addItem("Meters", 1.0)
        self.scene_mesh_units.setToolTip("STL units. The mesh must already be positioned in world coordinates; no automatic yaw or placement.")
        form.addRow("STL units", self.scene_mesh_units)
        self.add_scene_mesh_button = QtWidgets.QPushButton("Add scene STL…")
        self.add_scene_mesh_button.clicked.connect(self.choose_scene_mesh)
        self.add_scene_mesh_button.setToolTip("Pause between cycles, then add a surface to the environment and raycasting. Existing scan and deposited beads are retained.")
        form.addRow(self.add_scene_mesh_button)
        self.move_scene_mesh_button = QtWidgets.QPushButton("Move added mesh…")
        self.move_scene_mesh_button.clicked.connect(self.choose_move_scene_mesh)
        form.addRow(self.move_scene_mesh_button)
        self.scene_mesh_label = QtWidgets.QLabel("0 added scene meshes")
        form.addRow(self.scene_mesh_label)
        form = self._group(column, "Next batch · mm")
        self._combo(form, "Mode", "mode", ["gradient_lift", "gradient_walk", "z_lift", "contour_tangent_lift", "contour_heat_lift"], "gradient_lift")
        for label, name, val, low, high in [
            ("Source sampling step", "source_spacing_mm", 3.0, 0.1, 50),
            ("Candidates", "count", 7, 1, 100),
            ("Bead height", "height_mm", 20.0, 1, 100),
            ("Clearance", "clearance_mm", 0.0, -50, 50)]:
            self._number(form, label, name, val, low, high)
        self._combo(form, "DDS deposit", "deposit_mode", ["line", "dot"], "line")
        self._number(form, "Line fraction", "line_fraction", 0.22, 0, 1)
        cone_form = self._group(column, "Orientation · all modes")
        self._check(cone_form, "Clamp orientation to cone", "clamp_to_cone", False)
        self._number(cone_form, "Cone angle (degrees)", "cone_deg", 45.0, 0, 90).setToolTip(
            "Maximum tilt from world +Z. Shared by all modes. When orientation controls displacement, this limit is applied before the lift.")
        collision_form = self._group(column, "Collision checking · all modes")
        self._check(collision_form, "Enable collision checking", "collision_enabled", False)
        self.collision_group = QtWidgets.QGroupBox("Tool geometry and orientation search")
        collision_form.addRow(self.collision_group)
        details = QtWidgets.QFormLayout(self.collision_group)
        note = QtWidgets.QLabel("Checks the whole tool at the bead-generating endpoint using the original checker's registered translation and rotation. The current robot TCP from Xacro does not replace that calibration. Tries the nominal pose, then alternating angles around the source's goal normal. Blocked candidates are removed.")
        note.setWordWrap(True)
        details.addRow(note)
        for label, name, pattern, placeholder in (
            ("Workcell Xacro", "collision_xacro_path", "Workcell Xacro (*.xacro *.urdf)", "Auto · workcell_macro.xacro in this repository"),
            ("Tool mesh override", "collision_mesh_path", "COLLADA tool mesh (*.dae)", "Auto · collision mesh referenced by the Xacro")):
            row = QtWidgets.QWidget()
            layout = QtWidgets.QHBoxLayout(row)
            layout.setContentsMargins(0, 0, 0, 0)
            entry = QtWidgets.QLineEdit(getattr(self.parameter_defaults, name))
            entry.setPlaceholderText(placeholder)
            entry.editingFinished.connect(self.parameters_changed)
            self.controls[name] = entry
            button = QtWidgets.QPushButton("Browse…")
            button.clicked.connect(lambda checked=False, target=entry, title=label, types=pattern: self.choose_collision_file(target, title, types))
            layout.addWidget(entry)
            layout.addWidget(button)
            details.addRow(label, row)
        for label, name, value, low, high in (
            ("Minimum separation (mm)", "collision_clearance_mm", 2., 0, 50),
            ("Angular step (degrees)", "collision_angle_step_deg", 5., .1, 90),
            ("Maximum deviation (degrees)", "collision_max_angle_deg", 30., 0, 90)):
            self._number(details, label, name, value, low, high)
        self.controls["collision_max_angle_deg"].setToolTip("Set 0 to reject collisions without searching. Search also respects the shared orientation cone.")
        self._check(details, "Retry neighboring contour sources", "collision_retry_neighbors", False)
        self._number(details, "Neighbors per side", "collision_neighbors_per_side", 2, 1, 100).setToolTip(
            "After the original source's angular search fails, try -1, +1, -2, +2, etc. on the same sampled contour branch. Source sampling step controls the distance between neighbors.")
        self.controls["collision_retry_neighbors"].toggled.connect(self.controls["collision_neighbors_per_side"].setEnabled)
        self.controls["collision_neighbors_per_side"].setEnabled(self.controls["collision_retry_neighbors"].isChecked())
        self.goal_escape_group = QtWidgets.QGroupBox("Goal escape · contour heat lift")
        details.addRow(self.goal_escape_group)
        escape_form = QtWidgets.QFormLayout(self.goal_escape_group)
        self._check(escape_form, "Rescue converging fronts outside goal", "collision_goal_escape_enabled", False)
        for label, name, value, low, high in (
            ("Front detection radius (mm)", "collision_goal_escape_radius_mm", 30., .1, 200),
            ("Minimum opposing angle (degrees)", "collision_goal_escape_opposition_deg", 120., 90, 180),
            ("Maximum departure from goal (mm)", "collision_goal_escape_max_offset_mm", 15., 0, 100)):
            self._number(escape_form, label, name, value, low, high)
        note = QtWidgets.QLabel("Requires heat-field source displacement. After on-goal search fails at converging fronts, tilt toward both goal normals using the angular step and maximum deviation above. The source stays anchored; endpoints may leave the goal within the departure limit. The orientation cone and endpoint tool check still apply.")
        note.setWordWrap(True)
        escape_form.addRow(note)
        self.controls["collision_goal_escape_enabled"].toggled.connect(self.sync_goal_escape_controls)
        self.controls["collision_enabled"].toggled.connect(self.collision_group.setEnabled)
        self.collision_group.setEnabled(self.controls["collision_enabled"].isChecked())
        self.orientation_group = QtWidgets.QGroupBox("Contour tangent orientation · experimental")
        column.addWidget(self.orientation_group)
        orientation_form = QtWidgets.QFormLayout(self.orientation_group)
        note = QtWidgets.QLabel("Sequence field selects sources. Targets lift from the source along the averaged contour perpendicular, toward available space. The same direction orients the tool. Set window 0 for local directions.")
        note.setWordWrap(True)
        orientation_form.addRow(note)
        self._number(orientation_form, "Contour averaging window (mm)", "orientation_window_mm", 40., 0, 500).setToolTip(
            "Total arc-length span centered on the source. Larger values reduce local bends; 0 uses the local contour perpendicular. Separate branches are never averaged together.")
        self.controls["mode"].currentTextChanged.connect(lambda value: self.orientation_group.setEnabled(value == "contour_tangent_lift"))
        self.orientation_group.setEnabled(self.controls["mode"].currentText() == "contour_tangent_lift")
        self.heat_orientation_group = QtWidgets.QGroupBox("Occupied heat orientation · comparison")
        column.addWidget(self.heat_orientation_group)
        heat_form = QtWidgets.QFormLayout(self.heat_orientation_group)
        note = QtWidgets.QLabel("Initial temperature: occupied vertices = 1, all others = 0. Optionally assign active open-edge vertices a custom initial value. Vector Heat Method scalar diffusion produces the field; vectors follow hot-to-cold flow. Calculation settings apply on Update orientation field or the next automatic update; source displacement and the cone apply immediately.")
        note.setWordWrap(True)
        heat_form.addRow(note)
        self._number(heat_form, "Heat time coefficient", "orientation_heat_t", 2000., .001, 1000000.)
        self._number(heat_form, "Vector smoothing steps", "orientation_smoothing", 8, 0, 50)
        self._check(heat_form, "Use active open-edge seeds", "orientation_boundary_seeds", False)
        self._number(heat_form, "Open-edge seed value", "orientation_boundary_seed_value", -1., -1000., 1000., decimals=3).setToolTip(
            "Initial temperature at active open-edge vertices (finite phi > 0), before diffusion. Occupied vertices start at 1; all others start at 0. Temperatures evolve during the solve and are not pinned afterward. Apply with Update orientation field.")
        self.controls["orientation_boundary_seeds"].toggled.connect(self.controls["orientation_boundary_seed_value"].setEnabled)
        self.controls["orientation_boundary_seed_value"].setEnabled(self.controls["orientation_boundary_seeds"].isChecked())
        self._check(heat_form, "Use field for source displacement", "orientation_field_displacement", True)
        self.controls["orientation_field_displacement"].toggled.connect(self.sync_goal_escape_controls)
        self.controls["mode"].currentTextChanged.connect(self.sync_goal_escape_controls)
        self.sync_goal_escape_controls()
        self._check(heat_form, "Auto-update every cycle", "orientation_auto_update", False)
        self.update_orientation_button = QtWidgets.QPushButton("Update orientation field")
        self.update_orientation_button.clicked.connect(self.update_orientation_field)
        heat_form.addRow(self.update_orientation_button)
        self.orientation_field_status = QtWidgets.QLabel("Field not calculated yet")
        self.orientation_field_status.setWordWrap(True)
        heat_form.addRow(self.orientation_field_status)
        self.controls["mode"].currentTextChanged.connect(lambda value: self.heat_orientation_group.setEnabled(value == "contour_heat_lift"))
        self.heat_orientation_group.setEnabled(self.controls["mode"].currentText() == "contour_heat_lift")
        form = self._group(column, "Width control")
        self._combo(form, "Width mode", "width_mode", ["fixed", "field"], "fixed")
        self.width_note = QtWidgets.QLabel()
        self.width_note.setWordWrap(True)
        form.addRow(self.width_note)
        fixed_box = QtWidgets.QGroupBox("Fixed mode only · mm")
        column.addWidget(fixed_box)
        fixed_form = QtWidgets.QFormLayout(fixed_box)
        self._number(fixed_form, "Bead width", "width_mm", 42.0, 1, 150)
        self._number(fixed_form, "Source separation", "source_separation_mm", 38.0, 0, 200).setToolTip(
            "Distance along the contour between selected sources. Changing this can reselect the candidate sources.")
        self._number(fixed_form, "Minimum endpoint separation", "endpoint_separation_mm", 38.0, 0, 200).setToolTip(
            "Minimum 3D distance between final endpoints in the current batch, before and after collision search. Changing only this keeps the selected sources fixed.")
        field_box = QtWidgets.QGroupBox("Width field mode only · mm")
        column.addWidget(field_box)
        field_form = QtWidgets.QFormLayout(field_box)
        self.width_field_input = QtWidgets.QLineEdit(self.parameter_defaults.width_field_path)
        self.width_field_input.setPlaceholderText("NPZ containing width_norm on the original goal")
        self.width_field_input.setToolTip("One normalized value per original goal vertex, in the same order. No extra goal subdivision.")
        self.width_field_input.textChanged.connect(self.parameters_changed)
        self.controls["width_field_path"] = self.width_field_input
        field_form.addRow("Width field NPZ", self.width_field_input)
        browse = QtWidgets.QPushButton("Load width field…")
        browse.clicked.connect(self.choose_width_field)
        field_form.addRow(browse)
        self._number(field_form, "Minimum bead width", "width_min_mm", 20.0, 0.1, 150)
        self._number(field_form, "Maximum bead width", "width_max_mm", 40.0, 0.1, 150)
        self._number(field_form, "Within-batch overlap", "overlap_mm", 4.0, 0, 150)
        self.fixed_width_group, self.field_width_group = fixed_box, field_box
        self.controls["width_mode"].currentTextChanged.connect(self.sync_width_controls)
        self.sync_width_controls()
        form = self._group(column, "Walk and gradient rules")
        for label, name, val, low, high in [
            ("Travel (mm)", "walk_distance_mm", 12.0, 0, 100),
            ("Step (mm)", "walk_step_mm", 1.0, 0.1, 20),
            ("Maximum steps", "walk_max_steps", 32, 1, 500),
            ("Segment start", "walk_start_fraction", 0.25, 0, 1)]:
            self._number(form, label, name, val, low, high)
        self._combo(form, "Gradient direction", "tangent_sign", ["1", "-1"], "1")
        self._check(form, "Normal continuity rule", "normal_continuity", True)
        form = self._group(column, "Layers · display only")
        for key, label, visible in [
            ("goal", "Goal and scalar field", True), ("goal_edges", "Goal edges", False),
            ("goal_boundary", "Goal open edges", False),
            ("environment", "Environment · scan + added meshes", True),
            ("deposits", "Bead surface", True), ("bead_edges", "Bead edges", False),
            ("domain", "DDS domain", False), ("contour", "Phi contour", True),
            ("collision_debug", "Collision checks · tool phantom", False),
            ("orientation_vectors", "Contour orientation · vectors", True),
            ("orientation_samples", "Contour orientation · samples", True),
            ("orientation_tangents", "Contour orientation · tangents", False),
            ("orientation_field_vectors", "Orientation field · vectors", True),
            ("orientation_field_seeds", "Orientation field · seeds", False),
            ("orientation_heat", "Orientation field · heat", False),
            ("orientation_tilt", "Orientation field · tilt colors", False),
            ("phantom", "DDS phantom", True),
            ("sources", "Source samples", True), ("candidates", "Candidates", True),
            ("paths", "Paths", False), ("last", "Last batch · targets", True),
            ("target_history", "Accepted targets · XYZ", True),
            ("target_preview", "Preview targets · XYZ", True),
            ("target_imported", "Loaded target YAML · XYZ", True),
            ("offset", "Magenta offset (diagnostic)", False), ("axes", "Axes", False)]:
            widget = QtWidgets.QCheckBox(label)
            visible = self.display_defaults.layers.get(key, visible)
            widget.setChecked(visible)
            widget.toggled.connect(lambda checked, k=key: self.layer_changed(k, checked))
            self.layers[key] = widget
            form.addRow(widget)
        self.layers["orientation_tilt"].setToolTip("Signed angle from +Z of the displayed field vectors, before target cone/collision adjustments. Sign follows the goal's main horizontal axis (+X for an XZ wall), independent of the camera. Turquoise: negative; white: vertical; violet: positive. Alternative to the heat surface; arrows remain independent.")
        self.layers["goal_boundary"].setToolTip("Dark-gray outline of topological open edges, separate from triangle wireframe and cold orientation seeds.")
        for key in ("target_history", "target_preview", "target_imported"):
            self.layers[key].setToolTip("Selected start/endpoint frames. X red, Y green, Z blue. Z follows the target; X/Y complete a stable display frame because YAML stores O and Z only.")
        debug_form = self._group(column, "Collision debug · display only")
        self.collision_candidate = QtWidgets.QComboBox()
        self.collision_attempt = QtWidgets.QComboBox()
        self.collision_candidate.currentIndexChanged.connect(self._collision_debug_candidate)
        self.collision_attempt.currentIndexChanged.connect(self._draw_collision_debug)
        debug_form.addRow("Candidate", self.collision_candidate)
        debug_form.addRow("Orientation attempt", self.collision_attempt)
        self.collision_debug_opacity = QtWidgets.QDoubleSpinBox()
        self.collision_debug_opacity.setRange(.02, 1.)
        self.collision_debug_opacity.setSingleStep(.05)
        self.collision_debug_opacity.setValue(self.display_defaults.collision_debug_opacity)
        self.collision_debug_opacity.valueChanged.connect(self._draw_collision_debug)
        debug_form.addRow("Tool phantom opacity", self.collision_debug_opacity)
        self.collision_debug_status = QtWidgets.QLabel("Enable collision checking to inspect endpoint poses.")
        self.collision_debug_status.setWordWrap(True)
        debug_form.addRow(self.collision_debug_status)
        self.collision_debug_preview = None
        self.target_starts = QtWidgets.QCheckBox("Target starts · XYZ")
        self.target_starts.setChecked(self.display_defaults.target_show_starts)
        self.target_endpoints = QtWidgets.QCheckBox("Target endpoints · XYZ (DDS)")
        self.target_endpoints.setChecked(self.display_defaults.target_show_endpoints)
        for widget in (self.target_starts, self.target_endpoints):
            widget.setToolTip("Select which planes to display in all three target layers. Display only; YAML retains both start and end.")
            widget.toggled.connect(self.target_axis_length_changed)
            form.addRow(widget)
        self.target_axis_thickness = QtWidgets.QDoubleSpinBox()
        self.target_axis_thickness.setRange(0.5, 4)
        self.target_axis_thickness.setSingleStep(0.1)
        self.target_axis_thickness.setSuffix(" ×")
        self.target_axis_thickness.setValue(self.display_defaults.target_axis_thickness)
        self.target_axis_thickness.valueChanged.connect(self.target_axis_length_changed)
        form.addRow("Target line thickness", self.target_axis_thickness)
        self.target_axis_length = QtWidgets.QDoubleSpinBox()
        self.target_axis_length.setRange(1, 100)
        self.target_axis_length.setSingleStep(1)
        self.target_axis_length.setValue(self.display_defaults.target_axis_length_mm)
        self.target_axis_length.setToolTip("Physical length of each XYZ tube. Display only; no arrowheads or target labels.")
        self.target_axis_length.valueChanged.connect(self.target_axis_length_changed)
        form.addRow("Target axis length (mm)", self.target_axis_length)
        self.load_target_button = QtWidgets.QPushButton("Load target YAML…")
        self.load_target_button.clicked.connect(self.choose_target_yaml)
        self.load_target_button.setToolTip("View a previous targets_history.yaml or segments.yaml. Does not replay deposits or change the current session.")
        form.addRow(self.load_target_button)
        self.loaded_target_label = QtWidgets.QLabel("No target YAML loaded")
        self.loaded_target_label.setWordWrap(True)
        form.addRow(self.loaded_target_label)
        self.goal_opacity = QtWidgets.QDoubleSpinBox()
        self.goal_opacity.setRange(0, 1)
        self.goal_opacity.setSingleStep(0.1)
        self.goal_opacity.setValue(self.display_defaults.goal_opacity)
        self.goal_opacity.valueChanged.connect(self.opacity_changed)
        form.addRow("Goal opacity", self.goal_opacity)
        self.orientation_tilt_range = QtWidgets.QDoubleSpinBox()
        self.orientation_tilt_range.setRange(1., 180.)
        self.orientation_tilt_range.setSuffix(" degrees")
        self.orientation_tilt_range.setValue(self.display_defaults.orientation_tilt_range_deg)
        self.orientation_tilt_range.setToolTip("Symmetric tilt-color scale. Angles beyond the range use the end colors. Display only.")
        self.orientation_tilt_range.valueChanged.connect(self.orientation_display_changed)
        form.addRow("Tilt color range (+/-)", self.orientation_tilt_range)
        self.orientation_vector_spacing = QtWidgets.QDoubleSpinBox()
        self.orientation_vector_spacing.setRange(.1, 1000.)
        self.orientation_vector_spacing.setDecimals(1)
        self.orientation_vector_spacing.setValue(self.display_defaults.orientation_vector_spacing_mm)
        self.orientation_vector_spacing.setToolTip("Minimum 3D distance between displayed field arrows. Fixed sampling order; no field or target recalculation. Larger values show fewer arrows.")
        self.orientation_vector_spacing.valueChanged.connect(self.orientation_display_changed)
        form.addRow("Vector display spacing (mm)", self.orientation_vector_spacing)
        self.orientation_vector_length = QtWidgets.QDoubleSpinBox()
        self.orientation_vector_length.setRange(1., 100.)
        self.orientation_vector_length.setDecimals(1)
        self.orientation_vector_length.setValue(self.display_defaults.orientation_vector_length_mm)
        self.orientation_vector_length.valueChanged.connect(self.orientation_display_changed)
        form.addRow("Vector length (mm)", self.orientation_vector_length)
        self.domain_opacity = QtWidgets.QDoubleSpinBox()
        self.domain_opacity.setRange(0, 1)
        self.domain_opacity.setSingleStep(0.05)
        self.domain_opacity.setValue(self.display_defaults.domain_opacity)
        self.domain_opacity.setToolTip("Unlit domain bounds. Planned before the first batch; active afterwards.")
        self.domain_opacity.valueChanged.connect(self.domain_opacity_changed)
        form.addRow("Domain opacity", self.domain_opacity)
        self.goal_lighting = QtWidgets.QCheckBox("Shade goal")
        self.goal_lighting.setChecked(self.display_defaults.goal_lighting)
        self.goal_lighting.setToolTip("Apply scene lighting to the goal. Off preserves unlit scalar colors; SSAO is a global screen-space effect.")
        self.goal_lighting.toggled.connect(self.goal_lighting_changed)
        form.addRow(self.goal_lighting)
        self.light_intensity = QtWidgets.QDoubleSpinBox()
        self.light_intensity.setRange(0, 4)
        self.light_intensity.setSingleStep(0.1)
        self.light_intensity.setValue(self.display_defaults.light_intensity)
        self.light_intensity.setToolTip("Multiplier for key, fill and rim lights. Does not affect an unlit goal.")
        self.light_intensity.valueChanged.connect(self.light_intensity_changed)
        form.addRow("Light intensity", self.light_intensity)
        self.phantom_opacity = QtWidgets.QDoubleSpinBox()
        self.phantom_opacity.setRange(0, 1)
        self.phantom_opacity.setSingleStep(0.05)
        self.phantom_opacity.setValue(self.display_defaults.phantom_opacity)
        self.phantom_opacity.valueChanged.connect(self.phantom_opacity_changed)
        self.phantom_opacity.setToolTip("Proposed batch only. Does not modify accepted material.")
        form.addRow("Phantom opacity", self.phantom_opacity)
        self.edge_opacity = {}
        for key, label, default in [("goal_edges", "Goal edge opacity", self.display_defaults.goal_edge_opacity), ("bead_edges", "Bead edge opacity", self.display_defaults.bead_edge_opacity)]:
            opacity = QtWidgets.QDoubleSpinBox()
            opacity.setRange(0, 1)
            opacity.setSingleStep(0.05)
            opacity.setDecimals(2)
            opacity.setValue(default)
            opacity.setObjectName(key + "_opacity")
            opacity.valueChanged.connect(lambda value, k=key: self.edge_opacity_changed(k, value))
            opacity.setToolTip("Display opacity only. Does not change simulation geometry.")
            self.edge_opacity[key] = opacity
            form.addRow(label, opacity)
        self.bead_material = QtWidgets.QComboBox()
        self.material_colors = {"Arctic white": "#ffffff", "Warm white": "#f1f0e9", "Slate": "#a6b6c6", "Blue": "#73a8ce", "Graphite": "#677583"}
        self.bead_material.addItems(self.material_colors)
        self.bead_material.setCurrentText(self.display_defaults.bead_material)
        self.bead_material.currentTextChanged.connect(self.material_changed)
        form.addRow("Bead material", self.bead_material)
        self.contact_shading = QtWidgets.QCheckBox("Contact shading (SSAO)")
        self.contact_shading.setChecked(self.display_defaults.contact_shading)
        self.contact_shading.setToolTip("Soft contact shading and crevice darkening. Display only; disable for lighter GPU rendering.")
        self.contact_shading.toggled.connect(self.shading_changed)
        form.addRow(self.contact_shading)
        self.ssao_strength = QtWidgets.QDoubleSpinBox()
        self.ssao_strength.setRange(0, 1)
        self.ssao_strength.setSingleStep(.05)
        self.ssao_strength.setValue(self.display_defaults.ssao_strength)
        self.ssao_strength.setToolTip("Crevice/contact darkening strength. Does not change the bead material or geometry.")
        self.ssao_strength.valueChanged.connect(self.contact_settings_changed)
        form.addRow("Contact strength", self.ssao_strength)
        self.ssao_radius = QtWidgets.QDoubleSpinBox()
        self.ssao_radius.setRange(.1, 100)
        self.ssao_radius.setSingleStep(1.)
        self.ssao_radius.setValue(self.display_defaults.ssao_radius_mm)
        self.ssao_radius.setToolTip("Neighborhood radius in millimeters for contact shading.")
        self.ssao_radius.valueChanged.connect(self.contact_settings_changed)
        form.addRow("Contact radius (mm)", self.ssao_radius)
        self.arctic_button = QtWidgets.QPushButton("Apply Arctic style")
        self.arctic_button.setToolTip("Matte white beads, upper studio lights, a white environment and soft contact shading. Hides bead edges; keeps analysis layers and camera.")
        self.arctic_button.clicked.connect(self.apply_arctic_style)
        form.addRow(self.arctic_button)
        set_contact_shading(self.plotter, self.display_defaults.contact_shading, self.display_defaults)
        self.camera_controls = QtWidgets.QComboBox()
        self.camera_controls.addItems(["Rhino", "VTK"])
        self.camera_controls.setCurrentText(self.display_defaults.camera_controls)
        self.camera_controls.setToolTip("Rhino: right drag rotates; Shift + right pans; Ctrl + right or wheel zooms; Ctrl + Shift + right rotates.")
        self.camera_controls.currentTextChanged.connect(lambda value: configure_navigation(self.plotter, value))
        configure_navigation(self.plotter, self.camera_controls.currentText())
        form.addRow("Camera controls", self.camera_controls)
        self.paper_button = QtWidgets.QPushButton("Paper view / frame scene")
        self.paper_button.clicked.connect(self.paper_view)
        form.addRow(self.paper_button)
        views = QtWidgets.QHBoxLayout()
        self.front_button = self.button("Front", lambda: self.standard_view((0, -1, 0), (0, 0, 1)), views)
        self.top_button = self.button("Top", lambda: self.standard_view((0, 0, 1), (0, 1, 0)), views)
        form.addRow(views)
        self.clipping = ClippingPlane(self.plotter, lambda: self.actors, self.camera_controls.currentText)
        column.addWidget(self.clipping.group)
        self._structural_group = QtWidgets.QGroupBox("New session")
        form = QtWidgets.QFormLayout(self._structural_group)
        column.addWidget(self._structural_group)
        self._number(form, "Voxel (mm)", "voxel_mm", 2.0, 0.5, 10, structural=True)
        self._number(form, "Physical threshold", "threshold", 0.5, 0.05, 0.95, structural=True)
        self._number(form, "Surface step", "surface_step", 1, 1, 4, structural=True)
        self._number(form, "Domain padding (mm)", "padding_mm", 60.0, 0, 500, structural=True).setToolTip(
            "Initial margin in X, Y and Z. The effective margin is at least the bead width and height.")
        self._number(form, "Checkpoint every N", "checkpoint_every", 10, 0, 100, structural=True)
        label = QtWidgets.QLabel("Applied only when creating a new session.\nPrevious session files are retained.")
        label.setWordWrap(True)
        form.addRow(label)
        self.new_button = QtWidgets.QPushButton("Create new session")
        self.new_button.clicked.connect(lambda: self.submit("new"))
        form.addRow(self.new_button)
        self.clear_beads_button = QtWidgets.QPushButton("Clear beads")
        self.clear_beads_button.setToolTip("Restart at cycle 0, keeping goal, scan, added mesh placements, settings and camera. Previous outputs are retained in their session folder.")
        self.clear_beads_button.clicked.connect(lambda: self.submit("clear_beads"))
        form.addRow(self.clear_beads_button)
        column.addStretch()
        scroll.setWidget(panel)
        dock.setWidget(scroll)
        dock.setMinimumWidth(300)
        self.addDockWidget(QtCore.Qt.DockWidgetArea.LeftDockWidgetArea, dock)
        bottom = QtWidgets.QDockWidget("Activity and performance", self)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(200)
        bottom.setWidget(self.log)
        self.addDockWidget(QtCore.Qt.DockWidgetArea.BottomDockWidgetArea, bottom)
        bottom.setMaximumHeight(160)

    def choose_width_field(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Load width field", "", "NumPy width field (*.npz)")
        if path:
            self.width_field_input.setText(path)

    def sync_width_controls(self, *_):
        active = self.controls["width_mode"].currentText() == "field"
        self.fixed_width_group.setEnabled(not active)
        self.field_width_group.setEnabled(active)
        self.width_note.setText(
            "FIELD ACTIVE · Original goal mesh; no extra subdivision. Width range and overlap determine source and endpoint separation. Height and source sampling step remain shared."
            if active else "FIXED ACTIVE · Independent source separation along the contour and minimum endpoint separation in 3D. Uses the configured goal mesh with its existing subdivision.")

    def sync_goal_escape_controls(self, *_):
        active = (self.controls["mode"].currentText() == "contour_heat_lift"
                  and self.controls["orientation_field_displacement"].isChecked())
        self.goal_escape_group.setEnabled(active)
        for name in ("collision_goal_escape_radius_mm", "collision_goal_escape_opposition_deg", "collision_goal_escape_max_offset_mm"):
            self.controls[name].setEnabled(self.controls["collision_goal_escape_enabled"].isChecked())

    def choose_collision_file(self, target, title, types):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, title, target.text(), types)
        if path:
            target.setText(path)
            self.parameters_changed()

    def parameters(self):
        values = {}
        for name in asdict(Parameters()):
            if name not in self.controls:
                values[name] = getattr(self.parameter_defaults, name)
                continue
            widget = self.controls[name]
            if isinstance(widget, QtWidgets.QCheckBox):
                value = widget.isChecked()
            elif isinstance(widget, QtWidgets.QComboBox):
                value = widget.currentText()
            elif isinstance(widget, QtWidgets.QLineEdit):
                value = widget.text().strip()
            else:
                value = widget.value()
            values[name] = float(value) if name == "tangent_sign" else value
        return Parameters(**values)

    def options(self):
        return replace(self.simulation_defaults, **{key: self.controls[key].value()
            for key in ("voxel_mm", "threshold", "surface_step", "padding_mm", "checkpoint_every")})

    def display_settings(self):
        return replace(self.display_defaults, run_cycles=self.run_count.value(),
            goal_opacity=self.goal_opacity.value(), goal_lighting=self.goal_lighting.isChecked(),
            orientation_tilt_range_deg=self.orientation_tilt_range.value(),
            orientation_vector_spacing_mm=self.orientation_vector_spacing.value(),
            orientation_vector_length_mm=self.orientation_vector_length.value(),
            domain_opacity=self.domain_opacity.value(), light_intensity=self.light_intensity.value(),
            phantom_opacity=self.phantom_opacity.value(), bead_material=self.bead_material.currentText(),
            collision_debug_opacity=self.collision_debug_opacity.value(),
            goal_edge_opacity=self.edge_opacity["goal_edges"].value(), bead_edge_opacity=self.edge_opacity["bead_edges"].value(),
            contact_shading=self.contact_shading.isChecked(), camera_controls=self.camera_controls.currentText(),
            ssao_strength=self.ssao_strength.value(), ssao_radius_mm=self.ssao_radius.value(),
            target_axis_length_mm=self.target_axis_length.value(), target_axis_thickness=self.target_axis_thickness.value(),
            target_show_starts=self.target_starts.isChecked(), target_show_endpoints=self.target_endpoints.isChecked(),
            layers={key: widget.isChecked() for key, widget in self.layers.items()})

    def save_current_defaults(self):
        if self.busy or not self.initialized:
            return
        try:
            save_defaults(self.preferences_path, self.latest["session_inputs"], self.parameters(), self.options(),
                          self.display_settings(), camera_settings(self.plotter))
            self.log.appendPlainText(f"Startup defaults saved: {self.preferences_path}")
            self.status.setText("Defaults saved for the next launch")
        except Exception as exc:
            self.log.appendPlainText("Could not save defaults: " + str(exc))

    def choose_save_state(self):
        if self.busy or not self.initialized:
            return
        self.pause()
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save simulation state", "simulation.b3dstate", "BEHAV3D state (*.b3dstate)")
        if path:
            if not path.lower().endswith(".b3dstate"):
                path += ".b3dstate"
            self.submit("save_state", state_path=path, view={"display": asdict(self.display_settings()),
                        "camera": camera_settings(self.plotter)})

    def choose_open_state(self):
        if self.busy:
            return
        self.pause()
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Open simulation state", "", "BEHAV3D state (*.b3dstate)")
        if path:
            self.submit("open_state", state_path=path)

    def apply_state_controls(self, extra):
        self.parameter_defaults = options_from_dict(Parameters, extra["parameters"])
        self.display_defaults = options_from_dict(DisplayOptions, extra["view"]["display"])
        self.simulation_defaults = options_from_dict(SimulationOptions, extra["simulation"])
        values = {**extra["parameters"], **extra["simulation"]}
        display = self.display_defaults
        pairs = [(self.controls[key], value) for key, value in values.items() if key in self.controls]
        pairs += [(self.layers[key], value) for key, value in display.layers.items() if key in self.layers]
        pairs += [(getattr(self, key), getattr(display, key)) for key in (
            "goal_opacity", "goal_lighting", "domain_opacity", "light_intensity", "phantom_opacity", "collision_debug_opacity",
            "bead_material", "contact_shading", "camera_controls")]
        pairs += [(self.edge_opacity["goal_edges"], display.goal_edge_opacity),
                  (self.ssao_strength, display.ssao_strength), (self.ssao_radius, display.ssao_radius_mm),
                  (self.edge_opacity["bead_edges"], display.bead_edge_opacity), (self.run_count, display.run_cycles),
                  (self.target_axis_length, display.target_axis_length_mm), (self.target_axis_thickness, display.target_axis_thickness),
                  (self.target_starts, display.target_show_starts), (self.target_endpoints, display.target_show_endpoints)]
        pairs.append((self.orientation_tilt_range, display.orientation_tilt_range_deg))
        pairs.append((self.orientation_vector_spacing, display.orientation_vector_spacing_mm))
        pairs.append((self.orientation_vector_length, display.orientation_vector_length_mm))
        blockers = [QtCore.QSignalBlocker(widget) for widget, _ in pairs]
        try:
            for widget, value in pairs:
                if isinstance(widget, QtWidgets.QCheckBox):
                    widget.setChecked(value)
                elif isinstance(widget, QtWidgets.QComboBox):
                    widget.setCurrentText(format(value, "g") if isinstance(value, float) else str(value))
                elif isinstance(widget, QtWidgets.QLineEdit):
                    widget.setText(str(value))
                else:
                    widget.setValue(value)
        finally:
            del blockers
        self.sync_width_controls()
        self.collision_group.setEnabled(self.controls["collision_enabled"].isChecked())
        self.sync_goal_escape_controls()
        configure_navigation(self.plotter, self.camera_controls.currentText())
        self.controls["collision_neighbors_per_side"].setEnabled(self.controls["collision_retry_neighbors"].isChecked())
        self.orientation_group.setEnabled(self.controls["mode"].currentText() == "contour_tangent_lift")
        self.heat_orientation_group.setEnabled(self.controls["mode"].currentText() == "contour_heat_lift")
        self.loaded_targets = None
        self.controls["orientation_boundary_seed_value"].setEnabled(self.controls["orientation_boundary_seeds"].isChecked())
        self.loaded_target_label.setText("No target YAML loaded")

    def parameters_changed(self, *_):
        self.pause()
        self.settings_revision += 1
        self.preview_revision = -1
        self._draw_phantom(None)
        if hasattr(self, "target_axis_length"):
            self._target_frames("target_preview", np.empty((0, 3)), np.empty((0, 3)))
        self.accept_button.setEnabled(False)
        if hasattr(self, "timer"):
            self.timer.start()

    def regenerate(self):
        if not self.busy and self.initialized:
            self.timer.stop()
            self.submit("preview")

    def choose_target_yaml(self):
        if self.busy or not self.initialized:
            return
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Load target YAML", "", "Target YAML (*.yaml *.yml)")
        if path:
            self.pause()
            self.submit("load_target_yaml", target_yaml_path=path)

    def choose_sequence_field(self):
        if self.busy or not self.initialized or self.review_cycle is not None:
            return
        self.pause()
        self.timer.stop()
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Load sequence field",
            str(Path(self.latest["field_path"]).parent), "Sequence field state (*.npz)")
        if path:
            self.submit("use_field", field_path=path, require_editor=False)

    def choose_field_editor(self):
        if self.busy or not self.initialized:
            return
        self.pause()
        self.timer.stop()
        from .field_editor import FieldEditor
        result = self.latest
        vertices = np.array(result["scan_vertices"], copy=True)
        faces = np.array(result["scan_faces"], copy=True)
        surface = result["surface"]
        if not surface.is_empty:
            faces = np.vstack((faces, np.asarray(surface.faces) + len(vertices)))
            vertices = np.vstack((vertices, np.asarray(surface.vertices)))
        try:
            dialog = FieldEditor(result["field_path"], vertices, faces, self.worker.paths["data_root"],
                                 self.parameters().clearance_mm, parent=self)
            if dialog.exec() == QtWidgets.QDialog.Accepted and dialog.saved_path:
                self.submit("use_field", field_path=dialog.saved_path)
            dialog.deleteLater()
        except Exception as exc:
            self.log.appendPlainText("Field editor: " + str(exc))

    def choose_move_scene_mesh(self):
        if self.busy or not self.initialized or not self.latest.get("scene_mesh_count"):
            return
        self.pause()
        self.timer.stop()
        from .scene_placement import ScenePlacement
        try:
            dialog = ScenePlacement(self.latest, parent=self)
            if dialog.exec() == QtWidgets.QDialog.Accepted:
                self.submit("move_scene_mesh", mesh_index=dialog.selected_index, mesh_transform=dialog.matrix.tolist())
            dialog.deleteLater()
        except Exception as exc:
            self.log.appendPlainText("Scene placement: " + str(exc))

    def choose_scene_mesh(self):
        if self.busy or not self.initialized:
            return
        self.pause()
        self.timer.stop()
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Add scene STL", "", "STL mesh (*.stl *.STL)")
        if path:
            self.submit("add_scene_mesh", mesh_path=path, mesh_scale=self.scene_mesh_units.currentData())

    def submit(self, action, **details):
        if self.busy or self.review_cycle is not None:
            return
        if action in {"new", "clear_beads", "export", "save_state", "open_state", "add_scene_mesh", "move_scene_mesh", "use_field"}:
            self.pause()
        if action in {"clear_beads", "open_state", "add_scene_mesh", "move_scene_mesh", "use_field"}:
            self.timer.stop()
        try:
            parameters = self.parameters()
            if action not in {"load_target_yaml", "open_state", "add_scene_mesh", "move_scene_mesh", "use_field"}:
                parameters.validate()
            job = {"action": action, "parameters": parameters, "options": self.options(),
                   "phantom": self.layers["phantom"].isChecked(),
                   "settings_revision": self.settings_revision}
            job.update(details)
            if action in {"accept", "phantom"}:
                if self.preview is None or self.preview_revision != self.settings_revision:
                    return
                job["token"] = self.preview.token
            if action == "accept":
                self._draw_phantom(None)
            self.busy = True
            self.set_buttons()
            self.status.setText({"new": "Loading session…", "preview": "Computing preview…",
                "clear_beads": "Clearing beads and restarting with the current scene…",
                "accept": "Adding batch and updating surface…", "export": "Exporting…",
                "offset": "Computing diagnostic…", "phantom": "Computing DDS phantom…",
                "load_target_yaml": "Loading target YAML for display…", "save_state": "Saving compressed simulation state…",
                "open_state": "Opening simulation state and rebuilding its surface…",
                "add_scene_mesh": "Adding scene mesh to the environment and raycasting…",
                "move_scene_mesh": "Moving scene mesh and updating raycasting…",
                "use_field": "Loading saved goal field…"}[action])
            self.requested.emit(job)
        except Exception as exc:
            self.log.appendPlainText(str(exc))

    def update_orientation_field(self):
        if self.busy or self.review_cycle is not None or not self.initialized:
            return
        self.pause()
        self.timer.stop()
        self.submit("preview", refresh_orientation=True)

    def accept_preview(self):
        if self.accept_button.isEnabled():
            self.submit("accept")

    def run_cycles(self):
        if not self.initialized:
            return
        self.remaining = self.run_count.value()
        self.running = True
        self.set_buttons()
        if not self.busy:
            if self.preview_revision == self.settings_revision and self.preview is not None:
                self.accept_preview()
            else:
                self.regenerate()

    def pause(self):
        self.running = False
        if hasattr(self, "pause_button"):
            self.set_buttons()
            if self.busy and self.initialized:
                self.status.setText("Pause requested · finishing the current operation before stopping")

    def set_buttons(self):
        valid = self.preview is not None and self.preview_revision == self.settings_revision and self.preview.targets.count > 0
        self.preview_button.setEnabled(not self.busy and self.initialized)
        self.update_orientation_button.setEnabled(not self.busy and self.initialized and not self.running
            and self.review_cycle is None and self.controls["mode"].currentText() == "contour_heat_lift")
        self.accept_button.setEnabled(not self.busy and valid)
        self.run_button.setEnabled(self.initialized and not self.running and not self.busy)
        self.pause_button.setEnabled(self.running or self.busy)
        self.new_button.setEnabled(not self.busy)
        self.clear_beads_button.setEnabled(not self.busy and self.initialized)
        self.export_button.setEnabled(not self.busy and self.initialized)
        self.load_target_button.setEnabled(not self.busy and self.initialized)
        self.add_scene_mesh_button.setEnabled(not self.busy and self.initialized)
        self.move_scene_mesh_button.setEnabled(not self.busy and self.initialized and bool(self.latest and self.latest.get("scene_mesh_count")))
        self.scene_mesh_units.setEnabled(not self.busy)
        self.save_defaults_button.setEnabled(not self.busy and self.initialized)
        self.save_state_button.setEnabled(not self.busy and self.initialized)
        self.open_state_button.setEnabled(not self.busy)
        self.field_editor_button.setEnabled(not self.busy and self.initialized)
        self.load_sequence_button.setEnabled(not self.busy and self.initialized)
        self.captures_button.setEnabled(not self.busy and self.initialized)
        self.timeline_slider.setEnabled(not self.busy and not self.running and bool(self.latest and self.latest["history"]))
        self.live_button.setEnabled(not self.busy and self.review_cycle is not None)
        self.parameter_panel.setEnabled(self.review_cycle is None)
        if self.review_cycle is not None:
            for button in (self.preview_button, self.accept_button, self.run_button, self.new_button,
                           self.clear_beads_button,
                           self.export_button, self.load_target_button, self.add_scene_mesh_button,
                           self.move_scene_mesh_button, self.save_defaults_button, self.save_state_button,
                           self.open_state_button, self.field_editor_button, self.load_sequence_button, self.captures_button):
                button.setEnabled(False)

    def timeline_changed(self, value):
        if not self.latest or self.busy:
            return
        if value == len(self.latest["history"]) + 1:
            self.return_live()
            return
        self.pause()
        self.timer.stop()
        self.review_cycle = value
        self.timeline_label.setText(f"Cycle {value} · targets")
        self.set_buttons()
        self.timeline_timer.start()

    def show_review(self):
        if self.review_cycle is None or self.busy:
            return
        from .target_timeline import historical_scene
        camera = capture_camera(self.plotter)
        try:
            frame, beads, points, directions = historical_scene(self.latest, self.review_cycle)
            self._static_scene(frame)
            if beads.n_points:
                self.meshes["deposits"] = beads
                self.actors["deposits"] = self.plotter.add_mesh(beads, name="deposits", reset_camera=False,
                    smooth_shading=True, color=self.material_colors[self.bead_material.currentText()],
                    **surface_material(self.display_defaults))
                self.layer_changed("deposits", self.layers["deposits"].isChecked())
                self.layer_changed("bead_edges", self.layers["bead_edges"].isChecked())
            self._target_frames("target_history", points, directions)
            self.status.setText(f"Review cycle {self.review_cycle} · nominal beads reconstructed from targets · Live to continue")
        except Exception as exc:
            self.log.appendPlainText("Visual history: " + str(exc))
            self.return_live()
        finally:
            restore_camera(self.plotter, camera)
            self.plotter.render()

    def return_live(self):
        self.timeline_timer.stop()
        was_reviewing = self.review_cycle is not None
        self.review_cycle = None
        if not self.latest:
            return
        blocked = self.timeline_slider.blockSignals(True)
        self.timeline_slider.setValue(len(self.latest["history"]) + 1)
        self.timeline_slider.blockSignals(blocked)
        self.timeline_label.setText("Live")
        if was_reviewing:
            camera = capture_camera(self.plotter)
            self._static_scene(self.latest)
            self._surface_scene(self.latest)
            self._target_frames("target_history", self.latest["target_history_points"], self.latest["target_history_z_dirs"])
            if self.loaded_targets is not None:
                self._target_frames("target_imported", self.loaded_targets["points"], self.loaded_targets["z_dirs"])
            self._domain_scene(self.latest)
            if self.preview is not None and self.preview_revision == self.settings_revision:
                self._preview_scene(self.preview)
            restore_camera(self.plotter, camera)
            self.plotter.render()
            self.status.setText(f"Live · cycle {self.latest['cycle']} · ready to continue")
        self.set_buttons()

    @QtCore.Slot(object)
    def completed(self, result):
        start = perf_counter()
        event(result["output"], "viewport", "started", cycle=result["cycle"], action=result["job"]["action"])
        # Read the live camera when the worker finishes, so navigation during a
        # calculation is retained as well as navigation between batches.
        camera = capture_camera(self.plotter) if result["job"]["action"] not in {"new", "open_state"} else None
        suppressed = self.plotter.suppress_rendering
        self.plotter.suppress_rendering = True
        try:
            self._complete_scene(result)
        finally:
            if camera is not None:
                restore_camera(self.plotter, camera)
            self.plotter.suppress_rendering = suppressed
        scene_seconds = perf_counter() - start
        event(result["output"], "viewport_scene", "finished", cycle=result["cycle"], seconds=scene_seconds)
        render_start = perf_counter()
        event(result["output"], "viewport_render", "started", cycle=result["cycle"])
        self.plotter.render()
        render_seconds = perf_counter() - render_start
        event(result["output"], "viewport_render", "finished", cycle=result["cycle"], seconds=render_seconds)
        event(result["output"], "viewport", "finished", cycle=result["cycle"],
              action=result["job"]["action"], scene_s=scene_seconds,
              render_s=render_seconds, ui_s=perf_counter() - start)

    def _complete_scene(self, result):
        self.busy = False
        job = result["job"]
        action = job["action"]
        self.latest = result
        blocked = self.timeline_slider.blockSignals(True)
        self.timeline_slider.setRange(0, len(result["history"]) + 1)
        self.timeline_slider.setValue(len(result["history"]) + 1)
        self.timeline_slider.blockSignals(blocked)
        if action == "use_field":
            self.settings_revision += 1
            self.preview = None
            self.preview_revision = -1
            self._clear_preview()
            reset_width = self.controls["width_mode"].currentText() == "field"
            for widget in (self.controls["width_mode"], self.width_field_input):
                widget.blockSignals(True)
            self.controls["width_mode"].setCurrentText("fixed")
            self.width_field_input.setText("")
            for widget in (self.controls["width_mode"], self.width_field_input):
                widget.blockSignals(False)
            self.sync_width_controls()
            self.log.appendPlainText(f"Field saved and loaded: {result['extra']['source']} · accepted beads retained")
            if reset_width:
                self.log.appendPlainText("Width mode changed to Fixed; select a matching width field for the new goal before enabling Field mode.")
        self.scene_mesh_label.setText(f"{result.get('scene_mesh_count', 0)} added scene meshes")
        if action == "clear_beads":
            self.preview = None
            self.preview_revision = -1
            self.remaining = 0
            self._clear_preview()
            self.log.appendPlainText(f"Cleared beads · cycle 0 · session: {result['output']}")
            self.log.appendPlainText(f"Previous outputs retained: {result['extra']['previous_output']}")
        if action in {"add_scene_mesh", "move_scene_mesh"}:
            self.settings_revision += 1
            self.preview = None
            self.preview_revision = -1
            self._clear_preview()
            self._environment_scene(result)
            if action == "add_scene_mesh":
                self.log.appendPlainText(f"Scene STL added after cycle {result['cycle']}: "
                    f"{Path(result['extra']['source_path']).name} · {result['extra']['triangles']:,} triangles · "
                    "raycasting updated; accepted beads retained")
            else:
                self.log.appendPlainText(f"Scene mesh moved after cycle {result['cycle']}: "
                    f"{Path(result['extra']['source_path']).name} · raycasting updated; accepted beads retained")
        if action == "open_state":
            self.apply_state_controls(result["extra"])
            self.settings_revision += 1
            job["settings_revision"] = self.settings_revision
            self.preview = None
            self.preview_revision = -1
        if action == "load_target_yaml":
            self.loaded_targets = result["extra"]
            self.loaded_target_label.setText(f"{len(self.loaded_targets['points'])} target frames · " + str(self.loaded_targets["path"]).replace("\\", "/").rsplit("/", 1)[-1])
            self.loaded_target_label.setToolTip(str(self.loaded_targets["path"]))
            self.layers["target_imported"].setChecked(True)
        scene_changed = self.scene_field_path != result["field_path"]
        if action in {"new", "open_state"} or scene_changed:
            self.initialized = True
            self._static_scene(result)
            self.scene_field_path = result["field_path"]
        if action in {"new", "open_state"}:
            self.log.appendPlainText(f"Session: {result['output']}")
        elif scene_changed:
            self.log.appendPlainText(f"Goal input changed: {result['field_path']} · accepted deposits retained")
        if action in {"new", "clear_beads", "accept", "open_state"} or scene_changed:
            self._surface_scene(result)
        self._target_frames("target_history", result["target_history_points"], result["target_history_z_dirs"])
        if self.loaded_targets is not None:
            self._target_frames("target_imported", self.loaded_targets["points"], self.loaded_targets["z_dirs"])
        self._domain_scene(result)
        if action == "accept":
            self.preview = None
            self.preview_revision = -1
            self._clear_preview()
            self.remaining = max(0, self.remaining - 1)
            self.log.appendPlainText(f"Cycle {result['cycle']} · {result['extra']['targets']} deposits · "
                f"update {result['worker_s']:.2f} s · domain {result['extra']['domain_change']}")
            if result["extra"]["domain_change"] == "expanded":
                self.log.appendPlainText("Domain expanded: " + ", ".join(result["extra"]["domain"]["expanded_sides"]))
            if not self.remaining:
                self.running = False
        elif action == "export":
            try:
                self.plotter.render_window.MakeCurrent()
                with self.clipping.capture():
                    self.plotter.screenshot(str(result["extra"] / "viewport.png"),
                        transparent_background=self.capture_options.transparent, return_img=False)
            except Exception as exc:
                self.log.appendPlainText(f"Screenshot: {exc}")
            self.log.appendPlainText(f"Exported: {result['extra']}")
        elif action == "save_state":
            self.log.appendPlainText(f"Simulation state saved: {result['extra']}")
        if action == "open_state":
            self.log.appendPlainText(f"State restored at cycle {result['cycle']} · ready to continue")
        elif action == "offset" and job["settings_revision"] == self.settings_revision:
            c = result["extra"]
            self._lines("offset", "offset", c.offset_points, c.offset_lines, "#e34bd3")
        elif action == "phantom" and job["settings_revision"] == self.settings_revision:
            if self.preview is not None and self.preview.token == job["token"]:
                self._draw_phantom(result["extra"])
        if result["preview"] is not None and action in {"new", "clear_beads", "preview", "open_state"}:
            if job["settings_revision"] == self.settings_revision:
                self.preview = result["preview"]
                self.preview_revision = self.settings_revision
                self._preview_scene(self.preview)
                p = self.preview
                if p.orientation_field is not None:
                    info = p.input_metadata["orientation"]
                    current = p.parameters
                    pending = (info["heat_time"], info["smoothing_iterations"], info.get("boundary_seeds_enabled", False), info.get("boundary_seed_value", -1.)) != (
                        current.orientation_heat_t, current.orientation_smoothing, current.orientation_boundary_seeds, current.orientation_boundary_seed_value)
                    if info.get("calculation") != "vector_heat_initial_temperature_v1":
                        field_status = "Saved field uses an earlier method; press Update for temperature diffusion"
                    elif info.get("seed_source") not in {"occupied_vertices", "occupied_vertices_and_open_edges"}:
                        field_status = "Previous contour seeds; press Update to use occupied vertices"
                    elif info.get("lookahead_mm", 0) > 0:
                        field_status = "Saved field includes look-ahead; press Update to remove it"
                    elif pending:
                        field_status = ("Settings pending; next cycle or press Update" if current.orientation_auto_update
                                        else "Calculation settings changed; press Update to apply")
                    else:
                        field_status = "Auto-update every cycle" if current.orientation_auto_update else (
                            "Occupied + open-edge seeds · held until manual update" if info.get("boundary_seeds_enabled", False)
                            else "Occupied vertex seeds · held until manual update")
                    self.orientation_field_status.setText(f"Field updated at cycle {info['updated_at_cycle']} · {field_status}")
                self.log.appendPlainText(f"Preview · {len(p.candidates.sampling_points)} sources → {p.targets.count} targets · "
                    f"{p.timings['preview_s']:.2f} s · contour {'cached' if p.geometry_cached else 'recomputed'}")
                from .batch_diagnostics import shortfall_message
                message = shortfall_message(p.rules["batch_accounting"])
                if message:
                    self.log.appendPlainText(message)
                if p.parameters.collision_enabled:
                    info = p.rules["collision"]
                    self.log.appendPlainText(f"Collision checking · {info['checked']} checked · {info['rotated']} rotated · "
                        f"{info['rejected']} blocked · {info['endpoint_spacing_removed_after_search']} removed by final spacing · "
                        f"{p.timings['collision_s']:.2f} s")
                    if p.parameters.collision_retry_neighbors:
                        self.log.appendPlainText(f"Contour neighbor retry · {info.get('neighbor_sources_tried', 0)} sources tried · "
                            f"{info.get('neighbor_recovered', 0)} recovered")
                    from lib_scalar.goal_escape import escape_message
                    message = escape_message(info)
                    if message:
                        self.log.appendPlainText(message)
                if not p.targets.count:
                    self.running = False
            else:
                self.preview_revision = -1
        total = len(result["history"])
        n = self.preview.targets.count if self.preview and self.preview_revision == self.settings_revision else 0
        grid = result["grid"]
        voxels = f" · {np.prod(grid):,} voxels" if grid else ""
        self.status.setText(f"Cycle {total} · Next batch: {n} targets{voxels}")
        self.set_buttons()
        self.plotter.render()
        if action == "new":
            if self.startup_camera:
                try:
                    apply_camera_settings(self.plotter, self.startup_camera)
                except (ValueError, KeyError, TypeError):
                    self.paper_view()
                self.startup_camera = None
            else:
                self.paper_view()
        elif action == "open_state":
            apply_camera_settings(self.plotter, result["extra"]["view"]["camera"])
        if action == "accept" or self.preview_revision != self.settings_revision:
            QtCore.QTimer.singleShot(0, self.regenerate)
        elif self.running and action in {"new", "preview", "offset", "phantom"}:
            QtCore.QTimer.singleShot(100, lambda: self.accept_preview() if self.running else None)

    @QtCore.Slot(object)
    def failed(self, result):
        self.busy = False
        self.running = False
        self.status.setText("Operation failed: " + result["error"])
        self.log.appendPlainText(result["traceback"])
        self.set_buttons()

    def _static_scene(self, result):
        self.clipping.before_clear()
        self.plotter.clear()
        self.plotter.set_background(self.display_defaults.background_color)
        # PyVista clear() removes lights as well as actors. Reinstall them here.
        configure_studio_lighting(self.plotter, self.light_intensity.value(), self.display_defaults)
        set_contact_shading(self.plotter, self.contact_shading.isChecked(), self.display_defaults)
        self.overlay = attach_viewer(self.plotter)
        self.actors.clear()
        self.meshes.clear()
        self.edge_sources.clear()
        self.frame_sources.clear()
        goal = polydata(result["field_vertices"], result["field_faces"])
        goal["priority"] = result["heat"]
        self.meshes["goal"] = goal
        self.actors["goal"] = self.plotter.add_mesh(goal, scalars="priority", cmap="autumn",
            opacity=self.goal_opacity.value(), lighting=self.goal_lighting.isChecked(),
            show_scalar_bar=False, name="goal", reset_camera=False)
        boundary_edges = open_edge_indices(result["field_faces"])
        boundary_ids, boundary_lines = np.unique(boundary_edges, return_inverse=True)
        self._lines("goal_boundary", "goal_boundary", result["field_vertices"][boundary_ids],
                    boundary_lines.reshape(-1, 2), "#4d5351")
        boundary = self.actors.get("goal_boundary")
        if boundary is not None:
            boundary.prop.opacity = .85
            boundary.prop.line_width = 1.8
            boundary.SetUseBounds(False)
            boundary.mapper.SetResolveCoincidentTopologyToPolygonOffset()
            boundary.mapper.SetRelativeCoincidentTopologyLineOffsetParameters(0, -8)
        self._environment_scene(result)
        self.plotter.add_axes()
        self.plotter.hide_axes()
        for key in ("goal", "environment"):
            self.layer_changed(key, self.layers[key].isChecked())
        self.layer_changed("goal_edges", self.layers["goal_edges"].isChecked())
        self.layer_changed("axes", self.layers["axes"].isChecked())
        self.clipping.after_clear()

    def _environment_scene(self, result):
        self.actors["environment"] = self.plotter.add_mesh(polydata(result["scan_vertices"], result["scan_faces"]),
            color=self.display_defaults.environment_color, ambient=self.display_defaults.environment_ambient,
            diffuse=1. - self.display_defaults.environment_ambient,
            smooth_shading=False, name="environment", reset_camera=False)
        self.layer_changed("environment", self.layers["environment"].isChecked())

    def _surface_scene(self, result):
        surface = result["surface"]
        self.plotter.remove_actor("bead_edges", render=False)
        self.actors.pop("bead_edges", None)
        self.edge_sources.pop("bead_edges", None)
        if not surface.is_empty:
            self.meshes["deposits"] = polydata(surface.vertices, surface.faces)
            self.actors["deposits"] = self.plotter.add_mesh(self.meshes["deposits"],
                color=self.material_colors[self.bead_material.currentText()], smooth_shading=True,
                **surface_material(self.display_defaults),
                name="deposits", reset_camera=False)
            self.layer_changed("deposits", self.layers["deposits"].isChecked())
            self.layer_changed("bead_edges", self.layers["bead_edges"].isChecked())
        else:
            self.plotter.remove_actor("deposits", render=False)
            self.actors.pop("deposits", None)
            self.meshes.pop("deposits", None)
        self._cloud("last", "last", result["last_targets"], "#73a8ce", 9)

    def _domain_scene(self, result):
        domain = result["domain"]
        if domain is None:
            return
        state = "Planned initial domain" if result["domain_planned"] else "Active DDS domain"
        low = ", ".join(f"{v * 1000:.1f}" for v in domain.min_corner)
        high = ", ".join(f"{v * 1000:.1f}" for v in domain.max_corner)
        self.layers["domain"].setToolTip(f"{state}\nGrid: {domain.grid_shape}\nMin XYZ (mm): {low}\nMax XYZ (mm): {high}")
        bounds = tuple(value for pair in zip(domain.min_corner, domain.max_corner) for value in pair)
        if self.meshes.get("domain_bounds") == bounds:
            return
        self.meshes["domain_bounds"] = bounds
        actor = self.plotter.add_mesh(pv.Box(bounds=bounds), name="domain",
            color="#8abacb", opacity=self.domain_opacity.value(), lighting=False,
            show_edges=True, edge_color="#558ca3", pickable=False,
            reset_camera=False, render=False)
        actor.SetUseBounds(False)
        actor.SetVisibility(self.layers["domain"].isChecked())
        self.actors["domain"] = actor

    def domain_opacity_changed(self, value):
        actor = self.actors.get("domain")
        if actor is not None:
            actor.GetProperty().SetOpacity(value)
            self.plotter.render()

    def _cloud(self, name, layer, points, color, size):
        if points is None or not len(points):
            try:
                self.overlay.get(name).remove()
            except KeyError:
                pass
            self.actors.pop(name, None)
            return
        self.actors[name] = add_colored_point_cloud(self.overlay, points, name=name,
            color=color, point_size=size, render_as_spheres=True)
        self.layer_changed(layer, self.layers[layer].isChecked())

    def _lines(self, name, layer, points, lines, color):
        actor = add_line_segments(self.overlay, points, lines, name=name, color=color, line_width=3)
        self.actors[name] = actor
        self.layer_changed(layer, self.layers[layer].isChecked())

    def _preview_scene(self, preview):
        self._collision_debug_scene(preview)
        self._orientation_scene(preview)
        self._draw_phantom(preview.phantom_surface)
        c = preview.contour
        self._lines("contour", "contour", c.contour_points, c.contour_lines, "#00b9cb")
        self._cloud("sources", "sources", preview.candidates.sampling_points, "#00c5d4", 6)
        self._cloud("candidates", "candidates", preview.targets.end_points, "#2686ce", 11)
        points, z_dirs = preview.targets.flattened_points_and_z_dirs()
        self._target_frames("target_preview", points, z_dirs)
        self._lines("paths", "paths", points, np.arange(len(points)).reshape(-1, 2), "#e8a029")
        self._lines("offset", "offset", np.empty((0, 3)), np.empty((0, 2), int), "#e34bd3")
        if self.layers["offset"].isChecked():
            QtCore.QTimer.singleShot(0, lambda: self.submit("offset"))

    def _clear_preview(self):
        self._collision_debug_scene(None)
        self._orientation_scene(None)
        self._draw_phantom(None)
        self._target_frames("target_preview", np.empty((0, 3)), np.empty((0, 3)))
        for name in ("sources", "candidates"):
            self._cloud(name, name, np.empty((0, 3)), "#ffffff", 1)
        for name in ("contour", "paths", "offset"):
            self._lines(name, name, np.empty((0, 3)), np.empty((0, 2), int), "#ffffff")

    def _orientation_scene(self, preview):
        self._heat_orientation_scene(preview)
        for key in ("orientation_vectors", "orientation_samples", "orientation_tangents"):
            self.plotter.remove_actor(key, render=False)
            self.actors.pop(key, None)
        directions = getattr(preview, "contour_orientation", None)
        if directions is None:
            return
        points = directions.points
        self._cloud("orientation_samples", "orientation_samples", points, "#efb52a", 5)
        indices = np.flatnonzero(directions.valid)
        indices = indices[::max(1, int(np.ceil(len(indices) / 80)))]
        if len(indices):
            display_offset = -np.asarray(self.plotter.renderer.camera.GetDirectionOfProjection()) * .0015
            for key, vectors, color, size in (("orientation_vectors", directions.vectors, "#e86c35", .016),
                                               ("orientation_tangents", directions.tangents, "#329b98", .01)):
                self.actors[key] = self.plotter.add_arrows(points[indices] + display_offset, vectors[indices],
                    mag=size, color=color, lighting=False, name=key, pickable=False, reset_camera=False)
                self.actors[key].SetVisibility(self.layers[key].isChecked())

    def _heat_orientation_scene(self, preview):
        if TILT_TITLE in self.plotter.scalar_bars:
            self.plotter.remove_scalar_bar(TILT_TITLE, render=False)
        for key in ("orientation_field_vectors", "orientation_field_seeds", "orientation_heat", "orientation_tilt", "orientation_tilt_legend"):
            self.plotter.remove_actor(key, render=False)
            self.actors.pop(key, None)
        field = getattr(preview, "orientation_field", None)
        if field is None:
            return
        points = preview.pose.field_vertices_world
        self._cloud("orientation_field_seeds", "orientation_field_seeds", points[field.seeds], "#efb52a", 7)
        indices = spaced_vector_indices(points, field.vectors, field.active,
                                        self.orientation_vector_spacing.value() * .001)
        if len(indices):
            offset = -np.asarray(self.plotter.renderer.camera.GetDirectionOfProjection()) * .0015
            self.actors["orientation_field_vectors"] = self.plotter.add_arrows(points[indices] + offset,
                field.vectors[indices], mag=self.orientation_vector_length.value() * .001, color="#e86c35", lighting=False, pickable=False,
                reset_camera=False, name="orientation_field_vectors")
            self.actors["orientation_field_vectors"].SetVisibility(self.layers["orientation_field_vectors"].isChecked())
        faces = self.latest["field_faces"]
        visible = np.all(np.isfinite(field.heat[faces]), axis=1) & np.any(field.active[faces], axis=1)
        if np.any(visible):
            mesh = polydata(points, faces[visible])
            mesh["orientation_heat"] = field.heat
            finite_heat = field.heat[np.isfinite(field.heat)]
            info = preview.input_metadata.get("orientation", {})
            boundary_value = info.get("boundary_seed_value", -1.) if info.get("boundary_seeds_enabled", False) else 0.
            heat_range = (min(0., boundary_value, float(finite_heat.min())), max(1., boundary_value, float(finite_heat.max())))
            self.actors["orientation_heat"] = self.plotter.add_mesh(mesh, scalars="orientation_heat",
                cmap="viridis", clim=heat_range, opacity=.8, lighting=False, show_scalar_bar=False,
                pickable=False, reset_camera=False, name="orientation_heat")
            self.actors["orientation_heat"].SetVisibility(self.layers["orientation_heat"].isChecked())
        angles = signed_vertical_tilt(points, field.vectors)
        visible = np.all(np.isfinite(angles[faces]), axis=1) & np.any(field.active[faces], axis=1)
        if np.any(visible):
            mesh = polydata(points, faces[visible])
            mesh["orientation_tilt_deg"] = angles
            limit = self.orientation_tilt_range.value()
            self.actors["orientation_tilt"] = self.plotter.add_mesh(mesh, scalars="orientation_tilt_deg",
                cmap=TILT_CMAP, clim=(-limit, limit), opacity=1., lighting=False, show_scalar_bar=False,
                pickable=False, reset_camera=False, name="orientation_tilt")
            # Keep the sequence surface from tinting this coplanar color layer.
            self.actors["orientation_tilt"].mapper.SetResolveCoincidentTopologyToPolygonOffset()
            self.actors["orientation_tilt"].mapper.SetRelativeCoincidentTopologyPolygonOffsetParameters(-2., -2.)
            legend = self.plotter.add_scalar_bar(TILT_TITLE, mapper=self.actors["orientation_tilt"].mapper,
                vertical=False, position_x=.30, position_y=.04, width=.40, height=.08,
                n_labels=3, fmt="%+.0f", title_font_size=13, label_font_size=12, color="#333333")
            self.actors["orientation_tilt_legend"] = legend
            shown = self.layers["orientation_tilt"].isChecked()
            self.actors["orientation_tilt"].SetVisibility(shown)
            legend.SetVisibility(shown)

    def orientation_display_changed(self, *_):
        if self.preview is not None:
            self._heat_orientation_scene(self.preview)
            self.plotter.render()

    def layer_changed(self, key, checked):
        if checked and key in {"orientation_heat", "orientation_tilt"}:
            other = "orientation_heat" if key == "orientation_tilt" else "orientation_tilt"
            self.layers[other].setChecked(False)
        if key == "orientation_tilt":
            legend = self.actors.get("orientation_tilt_legend")
            if legend is not None:
                legend.SetVisibility(checked)
        if key == "collision_debug":
            self._draw_collision_debug()
        if key in {"target_history", "target_preview", "target_imported"}:
            if checked:
                if key == "target_history" and self.latest is not None:
                    self._target_frames(key, self.latest["target_history_points"], self.latest["target_history_z_dirs"])
                elif key == "target_preview" and self.preview is not None and self.preview_revision == self.settings_revision:
                    points, z_dirs = self.preview.targets.flattened_points_and_z_dirs()
                    self._target_frames(key, points, z_dirs)
                elif key == "target_imported" and self.loaded_targets is not None:
                    self._target_frames(key, self.loaded_targets["points"], self.loaded_targets["z_dirs"])
            for axis in "xyz":
                actor = self.actors.get(f"{key}_{axis}")
                if actor is not None:
                    actor.SetVisibility(checked)
        if key in {"goal_edges", "bead_edges"} and checked:
            self._ensure_edges(key)
        if key == "axes":
            self.plotter.show_axes() if checked else self.plotter.hide_axes()
        else:
            actor = self.actors.get(key)
            if actor is not None:
                if hasattr(actor, "set_visible"):
                    actor.set_visible(checked)
                else:
                    actor.SetVisibility(checked)
        if key == "offset" and checked and self.preview and not self.busy and self.actors.get("offset") is None:
            self.submit("offset")
        if key == "phantom" and checked and self.preview and not self.busy and self.actors.get("phantom") is None:
            self.submit("phantom")
        self.plotter.render()

    def _collision_debug_scene(self, preview):
        self.collision_debug_preview = preview
        data = getattr(preview, "collision_debug", None)
        blocker = QtCore.QSignalBlocker(self.collision_candidate)
        self.collision_candidate.clear()
        if data:
            for record in data["candidates"]:
                self.collision_candidate.addItem(f"Source {record['source_index'] + 1} · {record['reason']}")
            selected = next((i for i, record in enumerate(data["candidates"]) if not record["retained"]), 0)
            self.collision_candidate.setCurrentIndex(selected)
        del blocker
        self._collision_debug_candidate()

    def _collision_debug_candidate(self, *_):
        data = getattr(self.collision_debug_preview, "collision_debug", None)
        index = self.collision_candidate.currentIndex()
        blocker = QtCore.QSignalBlocker(self.collision_attempt)
        self.collision_attempt.clear()
        if data and index >= 0:
            for attempt in data["candidates"][index]["attempts"]:
                neighbor = f"Neighbor {attempt['neighbor_step']:+d} · " if "neighbor_step" in attempt else "Original · "
                search = "Goal escape · " if attempt.get("search") == "goal_escape" else ""
                self.collision_attempt.addItem(f"{neighbor}{search}{attempt['angle_deg']:+g}° · {attempt['reason']}")
        del blocker
        self._draw_collision_debug()

    def _draw_collision_debug(self, *_):
        for key in ("collision_debug", "collision_endpoint"):
            self.plotter.remove_actor(key, render=False)
            self.actors.pop(key, None)
        preview = self.collision_debug_preview
        data = getattr(preview, "collision_debug", None)
        candidate, attempt_index = self.collision_candidate.currentIndex(), self.collision_attempt.currentIndex()
        if not data or candidate < 0 or attempt_index < 0:
            self.collision_debug_status.setText("No collision checks in this preview.")
            return
        record = data["candidates"][candidate]
        attempt = record["attempts"][attempt_index]
        spacing = preview.rules.get("endpoint_spacing_removed", 0)
        distance = attempt.get("distance_mm")
        detail = f" · clearance {distance:.3f} mm" if distance is not None else ""
        if attempt.get("search") == "goal_escape":
            detail += (f" · off goal {attempt['off_goal_mm']:.2f} mm"
                       f" · opposing fronts {attempt['opposition_deg']:.1f}° / {attempt['front_distance_mm']:.2f} mm")
        self.collision_debug_status.setText(f"{record['reason']}. Attempt: {attempt['reason']}{detail}. "
            f"Required separation: {preview.parameters.collision_clearance_mm:g} mm. "
            f"{spacing} candidates removed by endpoint spacing before this checker. "
            "Red: collision/separation failure. Green: clear. One tool pose at a time.")
        if not self.layers["collision_debug"].isChecked() or not attempt["checked"]:
            self.plotter.render()
            return
        tool = data["tool"]
        transform = tool.world_transform(attempt["endpoint"], attempt["axis"])
        vertices = tool.vertices @ transform[:3, :3].T + transform[:3, 3]
        color = "#e85b48" if attempt["collides"] else "#52b98a"
        self.actors["collision_debug"] = self.plotter.add_mesh(polydata(vertices, tool.faces), name="collision_debug",
            color=color, opacity=self.collision_debug_opacity.value(), lighting=False,
            pickable=False, reset_camera=False, render=False)
        self.actors["collision_endpoint"] = self.plotter.add_mesh(pv.Sphere(radius=.002, center=attempt["endpoint"]),
            name="collision_endpoint", color=color, lighting=False, pickable=False, reset_camera=False, render=False)
        self.plotter.render()

    def _target_frames(self, key, points, z_dirs):
        length = self.target_axis_length.value()
        style = (self.target_starts.isChecked(), self.target_endpoints.isChecked(), self.target_axis_thickness.value())
        source = self.frame_sources.get(key)
        if source is not None and source[0] is points and source[1] is z_dirs and source[2] == length and source[3:] == style:
            return
        if len(points) and not self.layers[key].isChecked():
            # Retain the prior hidden actors, rebuilding lazily on re-enable.
            return
        for axis in "xyz":
            name = f"{key}_{axis}"
            self.plotter.remove_actor(name, render=False)
            self.actors.pop(name, None)
        self.frame_sources[key] = (points, z_dirs, length, *style)
        selected_points, selected_dirs = select_target_frames(points, z_dirs, style[0], style[1])
        if not len(selected_points):
            return
        meshes = frame_glyphs(selected_points, selected_dirs, length, thickness=style[2])
        for axis, color, mesh in zip("xyz", AXIS_COLORS, meshes):
            name = f"{key}_{axis}"
            actor = self.plotter.add_mesh(mesh, name=name, color=color, lighting=False,
                pickable=False, reset_camera=False, render=False, show_scalar_bar=False)
            actor.mapper.scalar_visibility = False
            actor.SetUseBounds(False)
            actor.SetVisibility(self.layers[key].isChecked())
            self.actors[name] = actor

    def target_axis_length_changed(self, _value):
        if self.latest is not None:
            self._target_frames("target_history", self.latest["target_history_points"], self.latest["target_history_z_dirs"])
        if self.preview is not None and self.preview_revision == self.settings_revision:
            points, z_dirs = self.preview.targets.flattened_points_and_z_dirs()
            self._target_frames("target_preview", points, z_dirs)
        if self.loaded_targets is not None:
            self._target_frames("target_imported", self.loaded_targets["points"], self.loaded_targets["z_dirs"])
        self.plotter.render()

    def _draw_phantom(self, surface):
        self.plotter.remove_actor("phantom", render=False)
        self.actors.pop("phantom", None)
        if surface is not None and not surface.is_empty:
            actor = self.plotter.add_mesh(polydata(surface.vertices, surface.faces),
                name="phantom", color=self.display_defaults.phantom_color, opacity=self.phantom_opacity.value(),
                smooth_shading=True, **surface_material(self.display_defaults),
                pickable=False, reset_camera=False, render=False)
            actor.SetVisibility(self.layers["phantom"].isChecked())
            self.actors["phantom"] = actor

    def phantom_opacity_changed(self, value):
        actor = self.actors.get("phantom")
        if actor is not None:
            actor.GetProperty().SetOpacity(value)
            self.plotter.render()

    def _ensure_edges(self, key):
        """Reuse the surface mesh for an independently translucent wire overlay."""
        mesh = self.meshes.get("goal" if key == "goal_edges" else "deposits")
        if mesh is None or not mesh.n_cells:
            return
        if self.edge_sources.get(key) is mesh:
            return
        actor = self.plotter.add_mesh(mesh, style="wireframe", color="#344653",
            opacity=self.edge_opacity[key].value(), line_width=1,
            lighting=False, show_scalar_bar=False, name=key, reset_camera=False,
            pickable=False, render=False)
        actor.mapper.scalar_visibility = False
        # Offset lines slightly in depth to avoid flickering over their own faces.
        actor.mapper.SetResolveCoincidentTopologyToPolygonOffset()
        actor.mapper.SetRelativeCoincidentTopologyLineOffsetParameters(0, -2)
        self.actors[key] = actor
        self.edge_sources[key] = mesh

    def edge_opacity_changed(self, key, value):
        actor = self.actors.get(key)
        if actor is not None:
            actor.GetProperty().SetOpacity(value)
            self.plotter.render()

    def material_changed(self, name):
        actor = self.actors.get("deposits")
        if actor is not None:
            actor.prop.color = self.material_colors[name]
            self.plotter.render()

    def shading_changed(self, enabled):
        set_contact_shading(self.plotter, enabled, self.display_defaults)
        self.plotter.render()

    def contact_settings_changed(self, _value):
        self.display_defaults = replace(self.display_defaults,
            ssao_strength=self.ssao_strength.value(), ssao_radius_mm=self.ssao_radius.value())
        self.shading_changed(self.contact_shading.isChecked())

    def apply_arctic_style(self):
        self.display_defaults = arctic_display(self.display_settings())
        settings = self.display_defaults
        pairs = ((self.light_intensity, settings.light_intensity),
                 (self.bead_material, settings.bead_material),
                 (self.contact_shading, settings.contact_shading),
                 (self.ssao_strength, settings.ssao_strength),
                 (self.ssao_radius, settings.ssao_radius_mm),
                 (self.layers["bead_edges"], False))
        blockers = [QtCore.QSignalBlocker(widget) for widget, _ in pairs]
        for widget, value in pairs:
            if isinstance(widget, QtWidgets.QCheckBox):
                widget.setChecked(value)
            elif isinstance(widget, QtWidgets.QComboBox):
                widget.setCurrentText(value)
            else:
                widget.setValue(value)
        del blockers
        self.plotter.set_background(settings.background_color)
        configure_studio_lighting(self.plotter, settings=settings)
        set_contact_shading(self.plotter, settings.contact_shading, settings)
        for key in ("deposits", "phantom"):
            actor = self.actors.get(key)
            if actor is not None:
                for name, value in surface_material(settings).items():
                    setattr(actor.prop, name, value)
        self.material_changed(settings.bead_material)
        environment = self.actors.get("environment")
        if environment is not None:
            environment.prop.color = settings.environment_color
            environment.prop.ambient = settings.environment_ambient
            environment.prop.diffuse = 1. - settings.environment_ambient
        self.layer_changed("bead_edges", False)
        self.log.appendPlainText("Arctic style applied. Use Save defaults to retain it at startup.")
        self.plotter.render()

    def light_intensity_changed(self, value):
        configure_studio_lighting(self.plotter, value, self.display_defaults)
        self.plotter.render()

    def goal_lighting_changed(self, enabled):
        actor = self.actors.get("goal")
        if actor is not None:
            actor.prop.lighting = enabled
            self.plotter.render()

    def opacity_changed(self, value):
        actor = self.actors.get("goal")
        if actor is not None:
            actor.GetProperty().SetOpacity(value)
            self.plotter.render()

    def save_captures(self):
        if self.busy or not self.initialized:
            return
        dialog = CaptureDialog(self.capture_options, self.plotter.window_size, self)
        if dialog.exec() != QtWidgets.QDialog.Accepted:
            return
        self.capture_options = dialog.options()
        try:
            save_capture_options(self.capture_preferences_path, self.capture_options)
        except OSError as exc:
            self.log.appendPlainText(f"Could not save capture preferences: {exc}")
        return self._save_capture_views(self.capture_options)

    def _save_capture_views(self, options):
        options.validate()
        camera = capture_camera(self.plotter)
        destination = None
        self.clipping.begin_capture()
        try:
            root = Path(self.latest["output"]) / "captures"
            root.mkdir(exist_ok=True)
            prefix = f"cycle_{self.latest['cycle']:04d}_{datetime.now():%Y%m%d-%H%M%S}_"
            destination = Path(tempfile.mkdtemp(prefix=prefix, dir=root))
            # Capture the user's camera before applying any standard view.
            views = (("current", lambda: None),
                     ("front", lambda: self.standard_view((0, -1, 0), (0, 0, 1))),
                     ("top", lambda: self.standard_view((0, 0, 1), (0, 1, 0))),
                     ("paper", self.paper_view))
            names = []
            for name, apply_view in views:
                if not getattr(options, name):
                    continue
                apply_view()
                self.plotter.render_window.MakeCurrent()
                self.plotter.screenshot(str(destination / f"{name}.png"),
                    transparent_background=options.transparent, scale=options.scale, return_img=False)
                names.append(name)
            self.log.appendPlainText(f"Saved captures ({', '.join(names)}, {options.scale}x): {destination}")
            return destination
        except Exception as exc:
            self.log.appendPlainText(f"Capture failed: {exc}" + (f" · folder: {destination}" if destination else ""))
        finally:
            restore_camera(self.plotter, camera)
            self.clipping.end_capture()
            self.plotter.render()

    def paper_view(self):
        self.standard_view((1, -1, 0.8), (0, 0, 1), frame_paper=True)

    def standard_view(self, direction, up, *, frame_paper=False):
        self.plotter.enable_parallel_projection()
        self.plotter.view_vector(direction, viewup=up, render=False)
        if "goal" in self.actors:
            bounds = np.asarray(self.actors["goal"].GetBounds()).reshape(3, 2)
            self.plotter.reset_camera(bounds=(bounds + (-0.04, 0.04)).ravel(), render=False)
        if frame_paper:
            frame_paper_geometry(self.plotter, self.actors)
        self.plotter.renderer.camera.is_set = True
        self.plotter.render()

    def closeEvent(self, event):
        self.pause()
        if self.busy:
            self.status.setText("Wait for the current operation to finish before closing.")
            event.ignore()
            return
        self.thread.quit()
        self.thread.wait(3000)
        self.clipping.close()
        self.plotter.close()
        event.accept()
