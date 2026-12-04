"""One display worker, with only the latest pending scan and field requests."""
from collections import OrderedDict
import threading


class LatestDisplayWorker:
    def __init__(self, render, on_error):
        self._render = render
        self._on_error = on_error
        self._condition = threading.Condition()
        self._pending = OrderedDict()
        self._versions = {}
        self._closed = False
        self._thread = threading.Thread(target=self._run, name="world-display", daemon=True)
        self._thread.start()

    def submit(self, slot, request):
        if slot not in ("scan", "field"):
            raise ValueError("Display slot must be scan or field")
        with self._condition:
            if self._closed:
                raise RuntimeError("Display worker is closed")
            version = self._versions.get(slot, 0) + 1
            self._versions[slot] = version
            self._pending[slot] = (version, request)
            self._condition.notify()

    def _current(self, slot, version):
        with self._condition:
            return not self._closed and self._versions.get(slot) == version

    def _run(self):
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._closed or self._pending)
                if self._closed:
                    return
                slot, (version, request) = self._pending.popitem(last=False)
            try:
                self._render(slot, request, lambda s=slot, v=version: self._current(s, v))
            except Exception as exc:
                self._on_error(exc)

    def close(self):
        with self._condition:
            self._closed = True
            self._pending.clear()
            self._condition.notify_all()
        self._thread.join()
