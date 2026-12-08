"""Capture dialog and local preferences, independent of simulation states."""
from dataclasses import asdict, dataclass
import json
from pathlib import Path

from PySide6 import QtWidgets


@dataclass(frozen=True)
class CaptureOptions:
    current: bool = True
    front: bool = True
    top: bool = True
    paper: bool = True
    transparent: bool = True
    scale: int = 2

    def validate(self):
        for key in ("current", "front", "top", "paper", "transparent"):
            if not isinstance(getattr(self, key), bool):
                raise ValueError(f"Invalid capture setting: {key}")
        if type(self.scale) is not int or not 1 <= self.scale <= 8:
            raise ValueError("Capture resolution scale must be an integer from 1 to 8")
        if not any((self.current, self.front, self.top, self.paper)):
            raise ValueError("Select at least one capture view")


def load_capture_options(path):
    try:
        values = json.loads(Path(path).read_text(encoding="utf-8"))
        options = CaptureOptions(**values)
        options.validate()
        return options
    except (OSError, ValueError, TypeError):
        return CaptureOptions()


def save_capture_options(path, options):
    options.validate()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    pending = path.with_name(path.name + ".pending")
    pending.write_text(json.dumps(asdict(options), indent=2), encoding="utf-8")
    pending.replace(path)


class CaptureDialog(QtWidgets.QDialog):
    def __init__(self, options, viewport_size, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Save captures")
        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(QtWidgets.QLabel("Views"))
        self.views = {}
        for key, title in (("current", "Current view"), ("front", "Front"),
                           ("top", "Top"), ("paper", "Paper")):
            widget = QtWidgets.QCheckBox(title)
            widget.setChecked(getattr(options, key))
            self.views[key] = widget
            layout.addWidget(widget)
        self.transparent = QtWidgets.QCheckBox("Transparent background")
        self.transparent.setChecked(options.transparent)
        layout.addWidget(self.transparent)
        form = QtWidgets.QFormLayout()
        self.scale = QtWidgets.QSpinBox()
        self.scale.setRange(1, 8)
        self.scale.setSuffix(" x")
        self.scale.setValue(options.scale)
        self.scale.setToolTip("Render at a multiple of the viewport resolution, keeping its aspect ratio and framing.")
        form.addRow("Resolution scale", self.scale)
        self.size_label = QtWidgets.QLabel()
        form.addRow("Output size", self.size_label)
        layout.addLayout(form)
        self.viewport_size = tuple(viewport_size)
        self.scale.valueChanged.connect(self.update_size)
        self.update_size()
        layout.addWidget(QtWidgets.QLabel("Selections are remembered automatically for the next session."))
        self.buttons = QtWidgets.QDialogButtonBox(
            QtWidgets.QDialogButtonBox.Save | QtWidgets.QDialogButtonBox.Cancel)
        self.buttons.accepted.connect(self.accept)
        self.buttons.rejected.connect(self.reject)
        layout.addWidget(self.buttons)
        for widget in self.views.values():
            widget.toggled.connect(self.update_enabled)
        self.update_enabled()

    def update_size(self):
        width, height = self.viewport_size
        scale = self.scale.value()
        self.size_label.setText(f"{width * scale} x {height * scale} pixels")

    def update_enabled(self):
        self.buttons.button(QtWidgets.QDialogButtonBox.Save).setEnabled(
            any(widget.isChecked() for widget in self.views.values()))

    def options(self):
        return CaptureOptions(**{key: widget.isChecked() for key, widget in self.views.items()},
                              transparent=self.transparent.isChecked(), scale=self.scale.value())
