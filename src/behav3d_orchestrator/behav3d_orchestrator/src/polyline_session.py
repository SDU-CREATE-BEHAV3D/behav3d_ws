"""Polyline session with a latched stop that blocks subsequent commands."""
import threading

from .yaml_session import YamlSession


class PolylineSession(YamlSession):
    def __init__(self, node, **kwargs):
        self._stop = threading.Event()
        self._dispatch_lock = threading.RLock()
        super().__init__(node, **kwargs)

    @property
    def stop_requested(self):
        return self._stop.is_set()

    def request_stop(self):
        with self._dispatch_lock:
            self._stop.set()
            self.motion.request_stop()
            self.extruder.request_steps_stop()

    def wait_for_stop(self, timeout_s):
        """An interruptible dwell without sending a robot or motor command."""
        return self._stop.wait(timeout_s)

    def _execute_item(self, item, finish_cb):
        with self._dispatch_lock:
            if self.stop_requested and not self._must_run_while_paused(item):
                try:
                    if item.on_done:
                        item.on_done({'ok': False, 'error': 'Polyline stop requested'})
                finally:
                    finish_cb()
                return
            super()._execute_item(item, finish_cb)

    def run_sync(self, item, *, timeout_s=None):
        allowed = self._must_run_while_paused(item)
        if self.stop_requested and not allowed:
            raise InterruptedError('Polyline stop requested')
        result = super().run_sync(item, timeout_s=timeout_s)
        if self.stop_requested and not allowed:
            raise InterruptedError('Polyline stop requested')
        return result
