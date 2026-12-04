"""Pair insertion state with the exact reconstruction used for target generation."""
from collections import OrderedDict
import json
from pathlib import Path
from threading import RLock


STATE_TOPIC = "/behav3d/insertion/state"


def _signature(path):
    info = Path(path).stat()
    return (info.st_mtime_ns, info.st_size)


class OrientationUpdateTrigger:
    """Bounded topic cache, with the same-cycle persisted report as a fallback."""

    def __init__(self):
        self._states = OrderedDict()
        self._lock = RLock()
        self._consumed = None

    def observe(self, payload):
        state = json.loads(payload) if isinstance(payload, str) else payload
        if not isinstance(state, dict) or type(state.get("orientation_update_active")) is not bool:
            raise ValueError("Insertion state requires a boolean orientation_update_active")
        if not isinstance(state.get("scan_mesh"), str) or not state["scan_mesh"].strip():
            raise ValueError("Insertion state requires a scan_mesh path")
        if state.get("coordinate_units") != "m":
            raise ValueError("Insertion state must use metres")
        scan = str(Path(state["scan_mesh"]).expanduser().resolve())
        signature = _signature(scan)
        with self._lock:
            self._states[scan] = (dict(state), signature)
            self._states.move_to_end(scan)
            while len(self._states) > 16:
                self._states.popitem(last=False)

    def decision(self, scan_paths):
        for path in scan_paths:
            scan = str(Path(path).resolve())
            signature = _signature(scan)
            # The report is written before the topic publication and belongs to
            # this scan directory. It also covers subscriber/service ordering.
            report = Path(scan).parent / "insertion/insertion.json"
            state, source = None, None
            if report.is_file() and report.stat().st_mtime_ns >= signature[0]:
                try:
                    stored = json.loads(report.read_text(encoding="utf-8"))
                    if (isinstance(stored, dict) and isinstance(stored.get("scan_mesh"), str)
                            and str(Path(stored["scan_mesh"]).resolve()) == scan
                            and type(stored.get("orientation_update_active")) is bool
                            and stored.get("coordinate_units") == "m"):
                        state, source = stored, "same_scan_report"
                except (OSError, ValueError):
                    pass
            if state is None:
                with self._lock:
                    cached = self._states.get(scan)
                if cached is not None and cached[1] == signature:
                    state, source = cached[0], "topic"
            if state is None:
                continue
            token = (scan, signature)
            active = state["orientation_update_active"]
            return dict(matched=True, active=active, source=source, scan_mesh=scan,
                        refresh=active and token != self._consumed, token=token)
        return dict(matched=False, active=False, source=None, refresh=False, token=None)

    def consume(self, decision):
        if decision["refresh"]:
            self._consumed = decision["token"]

    def reset(self):
        self._consumed = None
