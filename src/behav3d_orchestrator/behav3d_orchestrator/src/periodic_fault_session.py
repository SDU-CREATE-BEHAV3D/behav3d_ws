"""Reduce net extrusion on every Nth attempted bead, across print cycles."""
import math

from .fault_session import FaultSession


class PeriodicFaultSession:
    """Preview a schedule without consuming beads; commit only recorded attempts."""

    def __init__(self, node=None):
        self.bead_count = 0
        self.every_n = 0
        self.reduction_pct = 0.0
        self._configured = False

    def configure(self, cfg, *, config_path, frame_id):
        value = cfg["fault_every_n_beads"]
        try:
            every_n = int(value)
            valid = not isinstance(value, bool) and float(value) == every_n and every_n >= 0
        except (TypeError, ValueError, OverflowError):
            valid = False
        if not valid:
            raise ValueError("fault_every_n_beads must be an integer >= 0 (0 disables faults)")
        reduction = FaultSession._validate_reduction(cfg["extrusion_reduction_pct"])
        value = cfg.get("fault_initial_bead_count", 0)
        try:
            initial_count = int(value)
            valid = not isinstance(value, bool) and float(value) == initial_count and initial_count >= 0
        except (TypeError, ValueError, OverflowError):
            valid = False
        if not valid:
            raise ValueError("fault_initial_bead_count must be an integer >= 0")
        # A continuation starts after the completed targets, including deliberate
        # omissions. Per-bead config reloads must never reset the running count.
        if not self._configured:
            self.bead_count = initial_count
            self._configured = True
        self.every_n, self.reduction_pct = every_n, reduction

    def _selected(self, bead_number):
        return self.every_n > 0 and bead_number % self.every_n == 0

    def material_steps(self, nominal_steps, pose, *, bead_offset=0):
        selected = self._selected(self.bead_count + int(bead_offset) + 1)
        factor = 1.0 - self.reduction_pct / 100.0 if selected else 1.0
        return max(0, int(math.floor(int(nominal_steps) * factor + 0.5)))

    def begin_bead(self):
        self.bead_count += 1
        selected = self._selected(self.bead_count)
        return dict(fault_mode="every_n_beads", fault_bead_number=self.bead_count,
                    fault_every_n_beads=self.every_n, fault_selected=selected,
                    fault_reduction_pct=self.reduction_pct if selected else 0.0)
