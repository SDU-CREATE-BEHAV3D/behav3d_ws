#!/usr/bin/env python3
from __future__ import annotations

import threading
from typing import Any, Dict, Optional

from rclpy.node import Node
from rclpy.action import ActionClient

from behav3d_interfaces.action import PrintTime, PrintSteps
from behav3d_interfaces.srv import UpdatePrintConfig

from behav3d_commands.command import Command, OnCommandDone
from behav3d_commands.queue import QueueItem, SessionQueue


class ExtruderCommands:
    def __init__(self, node: Node, *, queue: Optional[SessionQueue] = None):
        self._queue = queue
        self._node = node
        self._print_ac = ActionClient(node, PrintTime, "print")
        self._print_steps_ac = ActionClient(node, PrintSteps, "print_steps")
        self._update_cfg_cli = node.create_client(UpdatePrintConfig, "update_print_config")
        self._steps_lock = threading.RLock()
        self._steps_stopping = False
        self._pending_steps = set()
        self._active_steps = {}
        self._steps_unknown = False

    def register(self, router) -> None:
        router.register("print_time", self._handle_print_time)
        router.register("print_steps", self._handle_print_steps)
        router.register("print_time_delayed", self._handle_print_time_delayed)
        router.register("print_steps_delayed", self._handle_print_steps_delayed)
        router.register("set_extruder", self._handle_set_extruder)

    def _queue_or_item(self, item: QueueItem, *, enqueue: bool):
        if enqueue:
            if self._queue is None:
                raise RuntimeError("ExtruderCommands requires a SessionQueue to enqueue items.")
            self._queue.enqueue(item)
            return None
        return item

    def print_time(
        self,
        *,
        secs: float,
        speed: int,
        reverse: bool = False,
        offset_s: float = 0.0,
        use_previous_speed: bool = False,
        on_done: OnCommandDone = None,
        enqueue: bool = True,
    ):
        kind = "print_time_delayed" if float(offset_s) > 0.0 else "print_time"
        item = QueueItem(
            kind,
            {
                "secs": float(secs),
                "speed": int(speed),
                "reverse": bool(reverse),
                "use_prev": bool(use_previous_speed),
                "offset_s": float(offset_s),
            },
            cmd_kind="print",
            on_done=on_done,
        )
        return self._queue_or_item(item, enqueue=enqueue)

    def print_steps(
        self,
        *,
        steps: int,
        speed: int,
        reverse: bool = False,
        offset_s: float = 0.0,
        use_previous_speed: bool = False,
        on_done: OnCommandDone = None,
        enqueue: bool = True,
    ):
        kind = "print_steps_delayed" if float(offset_s) > 0.0 else "print_steps"
        item = QueueItem(
            kind,
            {
                "steps": int(steps),
                "speed": int(speed),
                "reverse": bool(reverse),
                "use_prev": bool(use_previous_speed),
                "offset_s": float(offset_s),
            },
            cmd_kind="print_steps",
            on_done=on_done,
        )
        return self._queue_or_item(item, enqueue=enqueue)

    def setExtruder(
        self,
        on: bool,
        *,
        speed: Optional[int] = None,
        reverse: Optional[bool] = None,
        on_done: OnCommandDone = None,
        enqueue: bool = True,
    ):
        item = QueueItem(
            "set_extruder",
            {
                "on": bool(on),
                "speed": (None if speed is None else int(speed)),
                "reverse": reverse,
            },
            cmd_kind="set_extruder",
            on_done=on_done,
        )
        return self._queue_or_item(item, enqueue=enqueue)

    def _handle_print_time(self, payload: Dict[str, Any], cmd: Command) -> None:
        secs = float(payload.get("secs", 0.0))
        speed = int(payload.get("speed", 0))
        reverse = bool(payload.get("reverse", False))
        use_prev = bool(payload.get("use_prev", False))

        if not self._print_ac.wait_for_server(timeout_sec=2.0):
            cmd.finish_flag(ok=False, phase="exec", error="print action server not available")
            return

        goal = PrintTime.Goal()
        goal.duration.sec = int(secs)
        goal.duration.nanosec = int((secs - int(secs)) * 1e9)
        goal.speed = int(speed)
        goal.reverse = bool(reverse)
        goal.use_previous_speed = bool(use_prev)

        self._node.get_logger().info(
            f"PRINT: sending goal secs={secs:.2f} speed={speed} reverse={reverse} use_prev={use_prev}"
        )
        fut = self._print_ac.send_goal_async(goal)

        def _on_goal_response(gf):
            gh = gf.result()
            if not gh or not gh.accepted:
                cmd.finish_flag(ok=False, phase="exec", error="print goal rejected")
                return
            res_fut = gh.get_result_async()
            res_fut.add_done_callback(_on_result)

        def _on_result(rf):
            try:
                wrap = rf.result()
                result = wrap.result
                status = wrap.status
                ok = bool(result.success)
                metrics = {
                    "status": int(status),
                    "elapsed_ms": int(result.elapsed_ms),
                    "reason": str(result.reason),
                }
                cmd.finish_flag(
                    ok=ok,
                    phase="exec",
                    metrics=metrics,
                    error=None if ok else result.reason,
                )
            except Exception as exc:
                cmd.finish_flag(ok=False, phase="exec", error=f"exception waiting result: {exc}")

        fut.add_done_callback(_on_goal_response)

    def _handle_print_steps(self, payload: Dict[str, Any], cmd: Command) -> None:
        if self._steps_stopping:
            cmd.finish_flag(ok=False, phase="exec", error="Extruder stop requested")
            return
        steps = int(payload.get("steps", 0))
        speed = int(payload.get("speed", 0))
        reverse = bool(payload.get("reverse", False))
        use_prev = bool(payload.get("use_prev", False))

        if not self._print_steps_ac.wait_for_server(timeout_sec=2.0):
            cmd.finish_flag(ok=False, phase="exec", error="print_steps action server not available")
            return

        goal = PrintSteps.Goal()
        goal.steps = int(steps)
        goal.speed = int(speed)
        goal.reverse = bool(reverse)
        goal.use_previous_speed = bool(use_prev)

        self._node.get_logger().info(
            f"PRINT_STEPS: sending goal steps={steps} speed={speed} reverse={reverse} use_prev={use_prev}"
        )
        with self._steps_lock:
            stopped = self._steps_stopping
            if not stopped:
                fut = self._print_steps_ac.send_goal_async(goal)
                self._pending_steps.add(fut)
        if stopped:
            cmd.finish_flag(ok=False, phase="exec", error="Extruder stop requested")
            return

        def _on_goal_response(gf):
            try:
                gh = gf.result()
            except Exception as exc:
                with self._steps_lock:
                    self._pending_steps.discard(gf)
                    self._steps_unknown = True
                cmd.finish_flag(ok=False, phase="exec", error=f"print_steps acceptance unknown: {exc}")
                return
            with self._steps_lock:
                self._pending_steps.discard(gf)
                if gh and gh.accepted:
                    self._active_steps[id(gh)] = gh
                stopping = self._steps_stopping
            if not gh or not gh.accepted:
                cmd.finish_flag(ok=False, phase="exec", error="print_steps goal rejected")
                return
            try:
                res_fut = gh.get_result_async()
            except Exception as exc:
                with self._steps_lock:
                    self._steps_unknown = True
                if stopping:
                    self._cancel_steps(gh)
                cmd.finish_flag(ok=False, phase="exec", error=f"print_steps result request failed: {exc}")
                return
            res_fut.add_done_callback(lambda rf: _on_result(rf, gh))
            if stopping:
                self._cancel_steps(gh)

        def _on_result(rf, gh):
            try:
                wrap = rf.result()
                with self._steps_lock:
                    self._active_steps.pop(id(gh), None)
                result = wrap.result
                status = wrap.status
                ok = bool(result.success)
                metrics = {
                    "status": int(status),
                    "accepted_steps": int(result.accepted_steps),
                    "reason": str(result.reason),
                }
                cmd.finish_flag(
                    ok=ok,
                    phase="exec",
                    metrics=metrics,
                    error=None if ok else result.reason,
                )
            except Exception as exc:
                with self._steps_lock:
                    self._steps_unknown = True
                cmd.finish_flag(ok=False, phase="exec", error=f"exception waiting result: {exc}")

        fut.add_done_callback(_on_goal_response)

    def request_steps_stop(self):
        """Latch a stop and cancel this client's active or late-accepted step goals."""
        with self._steps_lock:
            self._steps_stopping = True
            handles = list(self._active_steps.values())
        for handle in handles:
            self._cancel_steps(handle)

    def _cancel_steps(self, handle):
        try:
            future = handle.cancel_goal_async()

            def done(result):
                try:
                    if not result.result().goals_canceling:
                        self._node.get_logger().warn('Extruder step goal was no longer cancelable')
                except Exception as exc:
                    self._node.get_logger().error(f'Extruder step cancellation failed: {exc}')

            future.add_done_callback(done)
        except Exception as exc:
            self._node.get_logger().error(f'Extruder step cancellation failed: {exc}')

    @property
    def steps_stopped(self):
        with self._steps_lock:
            return not (self._pending_steps or self._active_steps or self._steps_unknown)

    def _handle_print_time_delayed(self, payload: Dict[str, Any], cmd: Command) -> None:
        offset_s = float(payload.get("offset_s", 0.0))
        if offset_s <= 0.0:
            self._handle_print_time(payload, cmd)
            return

        t = None

        def _start():
            nonlocal t
            if t is not None:
                t.cancel()
                t = None
            self._handle_print_time(payload, cmd)

        self._node.get_logger().info(f"PRINT: delaying {offset_s:.2f} s before start")
        t = self._node.create_timer(offset_s, _start)

    def _handle_print_steps_delayed(self, payload: Dict[str, Any], cmd: Command) -> None:
        offset_s = float(payload.get("offset_s", 0.0))
        if offset_s <= 0.0:
            self._handle_print_steps(payload, cmd)
            return

        t = None

        def _start():
            nonlocal t
            if t is not None:
                t.cancel()
                t = None
            self._handle_print_steps(payload, cmd)

        self._node.get_logger().info(f"PRINT_STEPS: delaying {offset_s:.2f} s before start")
        t = self._node.create_timer(offset_s, _start)

    def _handle_set_extruder(self, payload: Dict[str, Any], cmd: Command) -> None:
        on = bool(payload.get("on", False))
        speed = payload.get("speed", None)
        reverse = payload.get("reverse", None)

        if not self._update_cfg_cli.wait_for_service(timeout_sec=2.0):
            cmd.finish_flag(ok=False, phase="exec", error="update_print_config service not available")
            return

        req = UpdatePrintConfig.Request()
        req.set_extrude = True
        req.extrude_on = bool(on)
        req.set_reverse = reverse is not None
        req.reverse = bool(reverse) if reverse is not None else False

        if speed is None:
            req.set_speed = False
            req.speed = 0
        else:
            req.set_speed = True
            req.speed = int(speed)

        self._node.get_logger().info(
            f"SET_EXTRUDER: on={req.extrude_on} set_speed={req.set_speed} speed={req.speed} "
            f"set_reverse={req.set_reverse} reverse={req.reverse}"
        )

        fut = self._update_cfg_cli.call_async(req)

        def _on_resp(fr):
            try:
                resp = fr.result()
            except Exception as exc:
                cmd.finish_flag(ok=False, phase="exec", error=f"exception: {exc}")
                return

            ok = bool(getattr(resp, "success", False))
            msg = getattr(resp, "message", "")
            cmd.finish_flag(
                ok=ok,
                phase="exec",
                metrics={"message": msg},
                error=None if ok else msg,
            )

        fut.add_done_callback(_on_resp)
