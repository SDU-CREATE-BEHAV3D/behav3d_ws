#!/usr/bin/env python3
from __future__ import annotations

from contextlib import contextmanager
from copy import deepcopy
import math
import os
from pathlib import Path
import threading
import time
from typing import Optional, Sequence

import yaml
from geometry_msgs.msg import PoseStamped
from trajectory_msgs.msg import JointTrajectory

from .extrusion_calibration import (
    THEORETICAL_STEPS_PER_MM3,
    compensated_forward_steps,
    segment_motion_from_steps,
    volume_mm3_to_steps,
)
from .joint_current_logger import JointCurrentLogger
from .yaml_session import TargetSegment, YamlSession

_YAML_LOADER = getattr(yaml, "CSafeLoader", yaml.SafeLoader)
_YAML_DUMPER = getattr(yaml, "CSafeDumper", yaml.SafeDumper)


def _read_print_yaml(path):
    return yaml.load(path.read_text(encoding="utf-8"), Loader=_YAML_LOADER)


def _write_print_yaml(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    pending = path.with_suffix(".yaml.pending")
    pending.write_text(yaml.dump(data, Dumper=_YAML_DUMPER, sort_keys=False,
                                 allow_unicode=True), encoding="utf-8")
    pending.replace(path)


class PrintSession(YamlSession):
    """Execute parsed print targets and own their per-cycle print manifest."""

    def __init__(self, node, **kwargs):
        super().__init__(node, **kwargs)
        self.joint_current_logger = JointCurrentLogger(node)
        self._print_manifest_path = None
        self._print_manifest_lock = threading.RLock()
        self.bead_cycle = "unassigned"
        self._active_bead = None
        self.fault_session = None

    def configure_bead_logging(self, session_root, cycle):
        """Cache one cycle; checkpoints never reread or rewrite earlier cycles."""
        if not hasattr(self, "_print_manifest_lock"):
            self._print_manifest_lock = threading.RLock()
        root = Path(session_root).expanduser().resolve()
        path = (root / str(cycle) / "print_manifest.yaml").resolve()
        if not path.is_relative_to(root) or path == root / "print_manifest.yaml":
            raise ValueError("Print cycle must be a directory within the session root")
        with self._print_manifest_lock:
            if getattr(self, "_print_manifest_path", None) == path:
                return
            self.finalize_bead_logging(outcome="closed")
            self._print_manifest_root = root
            self._print_manifest_path = path
            self.bead_cycle = str(cycle)
            if path.exists():
                previous = _read_print_yaml(path)
            else:
                # Import an explicitly resumed legacy cycle once, without
                # consulting the growing session file at every checkpoint.
                if getattr(self, "_legacy_manifest_root", None) != root:
                    legacy = root / "print_manifest.yaml"
                    self._legacy_manifest_data = _read_print_yaml(legacy) if legacy.exists() else {}
                    self._legacy_manifest_root = root
                previous = self._legacy_manifest_data
            bucket = deepcopy(previous.get("cycles", {}).get(self.bead_cycle,
                              {"attempted_beads": [], "successful_beads": []}))
            self._print_manifest_data = self._manifest_header()
            self._print_manifest_data["storage"] = "per_cycle"
            self._print_manifest_data["cycles"][self.bead_cycle] = bucket
            # Merely selecting an existing cycle must not rewrite its history.
            self._print_cycle_finalized = True

    @staticmethod
    def _manifest_header():
        return dict(
            schema_version=3,
            volume_basis="Net PrintSteps response counts after subtracting retract, divided by extrusion_steps_per_mm3; not a physical flow measurement. Unknown net amounts remain null.",
            step_accounting={
                "nominal_net_steps": "Net bead steps before fault reduction; excludes retract compensation.",
                "requested_net_steps": "Net bead steps after fault reduction; excludes retract compensation.",
                "commanded_forward_steps": "Requested advance = requested_net_steps + commanded_retract_steps. Includes compensation; not evidence the command executed.",
                "commanded_retract_steps": "Requested reverse compensation; zero when retract is disabled or extrusion is suppressed.",
                "accepted_steps": "Counts from successful PrintSteps replies; zero if not sent, null if the reply is missing or failed.",
                "accepted_net_steps": "max(0, accepted_forward_steps - accepted_retract_steps); null when the required replies are unknown.",
                "net_volume_mm3": "accepted_net_steps / extrusion_steps_per_mm3. volume_mm3 is a compatibility alias for this net estimate.",
                "legacy_records": "Only record_schema_version: 2 entries contain the full accounting. Earlier records are preserved without inferred retract values.",
            },
            cycles={},
        )

    def _update_bead_record(self, attempt_id, record):
        if getattr(self, "_print_manifest_path", None) is None:
            return None
        with self._print_manifest_lock:
            data = self._print_manifest_data
            bucket = data["cycles"][self.bead_cycle]
            bucket["print_status"] = "printing"
            bucket.pop("summary", None)
            self._print_cycle_finalized = False
            attempts = bucket["attempted_beads"]
            if attempt_id is None:
                attempt_id = len(attempts)
                attempts.append(deepcopy(record))
            else:
                attempts[attempt_id] = deepcopy(record)
            bucket["successful_beads"] = [deepcopy(row) for row in attempts if row["status"] == "success"]
            _write_print_yaml(self._print_manifest_path, data)
            return attempt_id

    def finalize_bead_logging(self, result=None, *, outcome="closed"):
        """Write the cycle assessment once, including stopped/failed attempts."""
        if not getattr(self, "_print_manifest_data", None) or getattr(self, "_print_cycle_finalized", False):
            return
        with self._print_manifest_lock:
            bucket = self._print_manifest_data["cycles"][self.bead_cycle]
            attempts = bucket["attempted_beads"]
            if not attempts:
                return
            if result is not None:
                outcome = "stopped" if result.get("stopped_by_user") else "completed" if result.get("ok") else "failed"
            bucket["print_status"] = outcome
            counts = {}
            for row in attempts:
                counts[row["status"]] = counts.get(row["status"], 0) + 1
            successful = bucket["successful_beads"]
            bucket["summary"] = dict(
                attempted_beads=len(attempts), successful_beads=len(successful), status_counts=counts,
                failed_beads=sum(row["status"] == "motion_failed" or
                                 row["status"] == "not_extruded" and bool(row.get("error")) for row in attempts),
                unknown_beads=sum(row["status"] in ("attempted", "unknown", "motion_unknown") for row in attempts),
                known_net_steps=sum(row.get("accepted_net_steps") or 0 for row in attempts),
                unknown_net_steps_beads=sum(row.get("accepted_net_steps") is None for row in attempts),
                known_net_volume_mm3=sum(row.get("volume_mm3") or 0.0 for row in attempts),
                unknown_net_volume_beads=sum(row.get("volume_mm3") is None for row in attempts),
                successful_net_volume_mm3=sum(row["volume_mm3"] for row in successful),
            )
            _write_print_yaml(self._print_manifest_path, self._print_manifest_data)
            self._print_cycle_finalized = True

    @staticmethod
    def load_print_manifest(session_root):
        """Read legacy/consolidated history and overlay authoritative cycle files."""
        root = Path(session_root).expanduser().resolve()
        path = root / "print_manifest.yaml"
        data = PrintSession._manifest_header()
        data["storage"] = "consolidated"
        if path.exists():
            data["cycles"].update(_read_print_yaml(path).get("cycles", {}))
        for cycle_path in sorted(root.rglob("print_manifest.yaml")):
            if cycle_path != path:
                data["cycles"].update(_read_print_yaml(cycle_path).get("cycles", {}))
        return data

    def finish_bead_logging(self):
        """Close an interrupted cycle and consolidate once when a run exits."""
        if not getattr(self, "_print_manifest_root", None):
            return
        self.finalize_bead_logging(outcome="interrupted")
        data = self.load_print_manifest(self._print_manifest_root)
        if data["cycles"]:
            _write_print_yaml(self._print_manifest_root / "print_manifest.yaml", data)

    @staticmethod
    def next_print_cycle_number(session_root, prefix):
        root = Path(session_root).expanduser().resolve()
        numbers = [int(p.name[6:]) for p in (root / prefix).glob("cycle_*")
                   if p.is_dir() and p.name[6:].isdigit()]
        path = root / "print_manifest.yaml"
        if path.exists():
            data = _read_print_yaml(path)
            numbers.extend(int(key.rsplit("cycle_", 1)[1]) for key in data.get("cycles", {})
                           if key.startswith(prefix + "/cycle_") and key.rsplit("cycle_", 1)[1].isdigit())
        return max(numbers, default=0) + 1

    @staticmethod
    def active_session_path():
        root = Path(os.environ.get("BEHAV3D_CAPTURES_ROOT") or Path.home() / "behav3d_ws/captures").expanduser()
        root.mkdir(parents=True, exist_ok=True)
        active = os.environ.get("BEHAV3D_ACTIVE_SESSION", "").strip()
        if active:
            path = Path(active).expanduser().resolve()
            if not path.is_dir():
                raise FileNotFoundError(f"Active capture session does not exist: {path}")
            return path
        dirs = [p for p in root.iterdir() if p.is_dir()]
        timestamp_dirs = [p for p in dirs if len(p.name) == 13 and p.name[6] == "_"
                          and p.name[:6].isdigit() and p.name[7:].isdigit()]
        return max(timestamp_dirs or dirs, key=lambda p: p.name).resolve() if dirs else root.resolve()

    @staticmethod
    def session_child(value, session_root):
        text = str(value).strip()
        if text == "@session":
            return Path(session_root)
        if text.startswith("@session/"):
            return Path(session_root) / text[len("@session/"):]
        return Path(text).expanduser().resolve()

    def material_steps(self, nominal_steps, target, *, bead_offset=0):
        region = getattr(self, "fault_session", None)
        return int(nominal_steps) if region is None else region.material_steps(
            nominal_steps, target, bead_offset=bead_offset)

    @contextmanager
    def track_bead(self, **details):
        """Record an attempt before execution and resolve it from command replies."""
        attempt = _BeadAttempt(self, **details)
        self._active_bead = attempt
        try:
            yield attempt
        except BaseException as exc:
            attempt.finish(exc)
            raise
        else:
            attempt.finish()
        finally:
            self._active_bead = None

    def run_sync(self, item, *, timeout_s=None):
        attempt = getattr(self, "_active_bead", None)
        is_steps = item.kind == "print_steps"
        reverse = bool(item.payload.get("reverse", False)) if is_steps else False
        if attempt is not None and is_steps:
            if reverse:
                attempt.retract_started()
            else:
                attempt.forward_started()
        if is_steps and int(item.payload["steps"]) == 0:
            result = {"ok": True, "metrics": {"accepted_steps": 0}}
        else:
            result = super().run_sync(item, timeout_s=timeout_s)
        if attempt is not None:
            if is_steps:
                attempt.observe(result, reverse=reverse)
            elif not result.get("ok", False):
                attempt.record["error"] = f"{item.kind}: {result.get('error', 'command failed')}"
        return result

    def run_print_dots_targets(
        self,
        *,
        targets: Sequence[PoseStamped],
        volumes_mm3: Optional[Sequence[Optional[float]]] = None,
        dot_steps: int = 11000,
        steps_per_mm3: float = THEORETICAL_STEPS_PER_MM3,
        dot_speed: int = 1200,
        approach_z_offset_m: float = 0.40,
        dot_z_offset_m: float = 0.04,
        pre_dot_vel_scale: float = 0.10,
        dot_vel_scale: float = 0.05,
        accel_scale: float = 0.05,
        dwell_s: float = 0.4,
        post_dot_retract_steps: int = 0,
        post_dot_retract_speed: int = 0,
        eef_link: str = "extruder_tcp",
        timeout_s: Optional[float] = None,
        publish_markers: bool = False,
        axis_length: float = 0.05,
        axis_radius: float = 0.003,
        clear_markers_before: bool = True,
        joint_current_log_dir: Optional[str] = None,
        joint_current_log_label: str = "print_dots",
        target_indices=None,
        dot_steps_per_target=None,
        before_target=None,
        initial_approach: bool = True,
    ) -> dict:
        log = self.node.get_logger()
        target_list = list(targets)
        if len(target_list) < 1:
            return {"ok": False, "stage": "parse_targets", "error": "Need at least 1 target."}

        volume_list: list[Optional[float]]
        if volumes_mm3 is None:
            volume_list = [None] * len(target_list)
        else:
            volume_list = list(volumes_mm3)
            if len(volume_list) != len(target_list):
                raise ValueError(
                    "volumes_mm3 length must match targets: "
                    f"{len(volume_list)} vs {len(target_list)}"
                )

        if dot_steps_per_target is not None and len(dot_steps_per_target) != len(target_list):
            raise ValueError("dot_steps_per_target length must match targets")
        bead_steps = [
            int(dot_steps_per_target[i] if dot_steps_per_target is not None else dot_steps)
            if volume is None
            else volume_mm3_to_steps(
                float(volume),
                steps_per_mm3=float(steps_per_mm3),
            )
            for i, volume in enumerate(volume_list)
        ]
        nominal_steps = bead_steps.copy()
        bead_steps = [self.material_steps(steps, target, bead_offset=i)
                      for i, (steps, target) in enumerate(zip(bead_steps, target_list))]
        if target_indices is not None and len(target_indices) != len(target_list):
            raise ValueError("target_indices length must match targets")
        stopped = False
        retract_enabled = (
            int(post_dot_retract_steps) > 0
            and int(post_dot_retract_speed) > 0
        )
        forward_steps = [
            compensated_forward_steps(
                steps,
                retract_steps=int(post_dot_retract_steps),
                retract_enabled=retract_enabled,
            ) if steps > 0 else 0
            for steps in bead_steps
        ]
        variable_volume_count = sum(volume is not None for volume in volume_list)
        log.info(
            "[print_session:dots] Extrusion requests prepared: "
            f"targets={len(target_list)} variable_volume={variable_volume_count} "
            f"default_bead_steps={int(dot_steps)} "
            f"bead_steps_range=({min(bead_steps)}, {max(bead_steps)}) "
            f"retract_compensation={int(post_dot_retract_steps) if retract_enabled else 0} "
            f"forward_steps_range=({min(forward_steps)}, {max(forward_steps)})"
        )

        if publish_markers:
            self.run_sync(
                self.util.publish_targets(
                    target_list,
                    axis_length=float(axis_length),
                    axis_radius=float(axis_radius),
                    clear_before=bool(clear_markers_before),
                    enqueue=False,
                ),
                timeout_s=timeout_s,
            )

        current_logging = self._start_joint_current_logging(
            joint_current_log_dir,
            label=joint_current_log_label,
        )
        try:
            self.run_sync(self.motion.setLIN(enqueue=False), timeout_s=timeout_s)
            self.run_sync(self.motion.setAcc(float(accel_scale), enqueue=False), timeout_s=timeout_s)
            self.run_sync(self.motion.setSpd(float(dot_vel_scale), enqueue=False), timeout_s=timeout_s)
            if str(eef_link).strip():
                self.run_sync(self.motion.setEef(str(eef_link).strip(), enqueue=False), timeout_s=timeout_s)

            if before_target is not None and not before_target(0):
                return {"ok": True, "printed": 0, "skipped": 0, "stopped_by_user": True}
            printed = 0
            skipped = 0
            failed_targets: list[dict] = []
            printed_targets: list[PoseStamped] = []
            for i, target in enumerate(target_list):
                if i > 0 and before_target is not None and not before_target(i):
                    stopped = True
                    break
                with self.track_bead(index=target_indices[i] if target_indices is not None else i,
                                     target=target, nominal_steps=nominal_steps[i], material_steps=bead_steps[i],
                                     retract_steps=int(post_dot_retract_steps) if retract_enabled and bead_steps[i] else 0,
                                     steps_per_mm3=steps_per_mm3):
                    if i == 0 and initial_approach:
                        first_approach = self._with_z_offset(target_list[0], float(approach_z_offset_m))
                        res = self.run_sync(
                            self.motion.goto(
                                pose=first_approach,
                                motion="LIN",
                                vel_scale=float(pre_dot_vel_scale),
                                exec=True,
                                enqueue=False,
                            ),
                            timeout_s=timeout_s,
                        )
                        if not res.get("ok", False):
                            log.warn(
                                "[print_session:dots] Failed initial approach; continuing target-by-target. "
                                f"error='{res.get('error', 'unknown')}'"
                            )

                    above = self._with_z_offset(target, float(dot_z_offset_m))
                    above_vel = float(pre_dot_vel_scale) if i == 0 and initial_approach else float(dot_vel_scale)
                    res = self.run_sync(
                        self.motion.goto(
                            pose=above,
                            motion="LIN",
                            vel_scale=above_vel,
                            exec=True,
                            enqueue=False,
                        ),
                        timeout_s=timeout_s,
                    )
                    if not res.get("ok", False):
                        skipped += 1
                        err = str(res.get("error", "unknown"))
                        failed_targets.append({"index": int(i), "stage": f"goto_above_{i}", "error": err})
                        log.warn(f"[print_session:dots] Skip target {i}: goto_above failed. error='{err}'")
                        continue

                    res = self.run_sync(
                        self.motion.goto(
                            pose=target,
                            motion="LIN",
                            vel_scale=float(dot_vel_scale),
                            exec=True,
                            enqueue=False,
                        ),
                        timeout_s=timeout_s,
                    )
                    if not res.get("ok", False):
                        skipped += 1
                        err = str(res.get("error", "unknown"))
                        failed_targets.append({"index": int(i), "stage": f"goto_target_{i}", "error": err})
                        log.warn(f"[print_session:dots] Skip target {i}: goto_target failed. error='{err}'")
                        continue

                    self.joint_current_logger.mark_event(
                        "extruder_on_request" if forward_steps[i] else "extrusion_suppressed",
                        extruder_on=bool(forward_steps[i]),
                        item_kind="dot",
                        item_index=i,
                    )
                    try:
                        res = self.run_sync(
                            self.extruder.print_steps(
                                steps=forward_steps[i],
                                speed=max(1, int(round(int(dot_speed) * forward_steps[i] /
                                                      (nominal_steps[i] + (int(post_dot_retract_steps) if retract_enabled else 0))))),
                                enqueue=False,
                            ),
                            timeout_s=timeout_s,
                        )
                    finally:
                        self.joint_current_logger.mark_event(
                            "extruder_off",
                            extruder_on=False,
                            item_kind="dot",
                            item_index=i,
                        )
                    if not res.get("ok", False):
                        skipped += 1
                        err = str(res.get("error", "unknown"))
                        failed_targets.append({"index": int(i), "stage": f"extrude_{i}", "error": err})
                        log.warn(f"[print_session:dots] Skip target {i}: extrude failed. error='{err}'")
                        try:
                            self.run_sync(
                                self.motion.goto(
                                    pose=above,
                                    motion="LIN",
                                    vel_scale=float(dot_vel_scale),
                                    exec=True,
                                    enqueue=False,
                                ),
                                timeout_s=timeout_s,
                            )
                        except Exception:
                            pass
                        continue

                    if retract_enabled and bead_steps[i] > 0:
                        self.joint_current_logger.mark_event(
                            "retract_start",
                            extruder_on=False,
                            item_kind="dot_retract",
                            item_index=i,
                        )
                        res = self.run_sync(
                            self.extruder.print_steps(
                                steps=int(post_dot_retract_steps),
                                speed=int(post_dot_retract_speed),
                                reverse=True,
                                enqueue=False,
                            ),
                            timeout_s=timeout_s,
                        )
                        self.joint_current_logger.mark_event(
                            "retract_stop",
                            extruder_on=False,
                            item_kind="dot",
                            item_index=i,
                        )
                        if not res.get("ok", False):
                            err = str(res.get("error", "unknown"))
                            failed_targets.append({"index": int(i), "stage": f"retract_{i}", "error": err})
                            log.warn(f"[print_session:dots] Target {i} printed but retract failed. error='{err}'")

                    if float(dwell_s) > 0.0:
                        res = self.run_sync(self.util.wait(float(dwell_s), enqueue=False), timeout_s=timeout_s)
                        if not res.get("ok", False):
                            log.warn(
                                f"[print_session:dots] Dwell wait failed at target {i}; continuing. "
                                f"error='{res.get('error', 'unknown')}'"
                            )

                    res = self.run_sync(
                        self.motion.goto(
                            pose=above,
                            motion="LIN",
                            vel_scale=float(dot_vel_scale),
                            exec=True,
                            enqueue=False,
                        ),
                        timeout_s=timeout_s,
                    )
                    if not res.get("ok", False):
                        err = str(res.get("error", "unknown"))
                        failed_targets.append({"index": int(i), "stage": f"lift_{i}", "error": err})
                        log.warn(f"[print_session:dots] Target {i} printed but lift failed. error='{err}'")

                    printed += int(bead_steps[i] > 0)
                    skipped += int(bead_steps[i] == 0)
                    if bead_steps[i] > 0:
                        printed_targets.append(target)

            return {
                "ok": True,
                "stage": "done",
                "targets": len(target_list),
                "printed": printed,
                "skipped": skipped,
                "failed_targets": failed_targets,
                "printed_targets": printed_targets,
                "stopped_by_user": stopped,
                "requested_steps": bead_steps,
                "commanded_forward_steps": forward_steps,
                "retract_compensation_steps": (
                    int(post_dot_retract_steps) if retract_enabled else 0
                ),
            }
        finally:
            if publish_markers:
                try:
                    self.run_sync(self.util.delete_markers(enqueue=False), timeout_s=timeout_s)
                except TimeoutError:
                    log.warn("[print_session:dots] delete_markers timed out.")
            if current_logging:
                self._stop_joint_current_logging()

    def run_print_dots(
        self,
        *,
        yaml_path: str,
        frame_id: str = "world",
        **kwargs,
    ) -> dict:
        targets = self.parse_yaml_dot_targets(yaml_path=yaml_path, frame_id=frame_id)
        return self.run_print_dots_targets(
            targets=[target.pose for target in targets],
            volumes_mm3=[target.volume_mm3 for target in targets],
            **kwargs,
        )

    def run_print_path_targets(
        self,
        *,
        targets: Sequence[PoseStamped],
        print_speed: int = 800,
        approach_z_offset_m: float = 0.40,
        approach_vel_scale: float = 0.10,
        print_vel_scale: float = 0.01,
        accel_scale: float = 0.05,
        eef_link: str = "extruder_tcp",
        timeout_s: Optional[float] = None,
        publish_markers: bool = False,
        axis_length: float = 0.05,
        axis_radius: float = 0.003,
        clear_markers_before: bool = True,
        joint_current_log_dir: Optional[str] = None,
        joint_current_log_label: str = "print_path",
    ) -> dict:
        log = self.node.get_logger()
        target_list = list(targets)
        if len(target_list) < 2:
            return {"ok": False, "stage": "parse_targets", "error": "Need at least 2 targets to print a path."}

        first = target_list[0]
        approach = self._with_z_offset(first, float(approach_z_offset_m))
        marker_targets = [approach] + target_list

        extruder_on = False
        current_logging = self._start_joint_current_logging(
            joint_current_log_dir,
            label=joint_current_log_label,
        )
        try:
            self.run_sync(self.motion.setLIN(enqueue=False), timeout_s=timeout_s)
            self.run_sync(self.motion.setAcc(float(accel_scale), enqueue=False), timeout_s=timeout_s)
            self.run_sync(self.motion.setSpd(float(print_vel_scale), enqueue=False), timeout_s=timeout_s)
            if str(eef_link).strip():
                self.run_sync(self.motion.setEef(str(eef_link).strip(), enqueue=False), timeout_s=timeout_s)

            if publish_markers:
                self.run_sync(
                    self.util.publish_targets(
                        marker_targets,
                        axis_length=float(axis_length),
                        axis_radius=float(axis_radius),
                        clear_before=bool(clear_markers_before),
                        enqueue=False,
                    ),
                    timeout_s=timeout_s,
                )

            res = self.run_sync(
                self.motion.goto(
                    pose=approach,
                    motion="LIN",
                    vel_scale=float(approach_vel_scale),
                    exec=True,
                    enqueue=False,
                ),
                timeout_s=timeout_s,
            )
            if not res.get("ok", False):
                return {"ok": False, "stage": "approach_first", "error": res.get("error", "unknown")}

            res = self.run_sync(
                self.motion.goto(
                    pose=first,
                    motion="LIN",
                    vel_scale=float(print_vel_scale),
                    exec=True,
                    enqueue=False,
                ),
                timeout_s=timeout_s,
            )
            if not res.get("ok", False):
                return {"ok": False, "stage": "goto_first", "error": res.get("error", "unknown")}

            self.joint_current_logger.mark_event(
                "extruder_on_request", extruder_on=True, item_kind="path", item_index=0
            )
            on_res = self.run_sync(
                self.extruder.setExtruder(True, speed=int(print_speed), enqueue=False),
                timeout_s=timeout_s,
            )
            if not on_res.get("ok", False):
                self.joint_current_logger.mark_event(
                    "extruder_on_failed", extruder_on=False, item_kind="path", item_index=0
                )
                return {"ok": False, "stage": "extruder_on", "error": on_res.get("error", "unknown")}
            extruder_on = True

            for i in range(1, len(target_list)):
                ps = target_list[i]
                plan_res = self.run_sync(
                    self.motion.plan(
                        pose=ps,
                        motion="LIN",
                        vel_scale=float(print_vel_scale),
                        enqueue=False,
                    ),
                    timeout_s=timeout_s,
                )
                if not plan_res.get("ok", False):
                    return {"ok": False, "stage": f"plan_segment_{i}", "error": plan_res.get("error", "unknown")}

                exec_res = self.run_sync(self.motion.exec(enqueue=False), timeout_s=timeout_s)
                if not exec_res.get("ok", False):
                    return {"ok": False, "stage": f"exec_segment_{i}", "error": exec_res.get("error", "unknown")}

            off_res = self.run_sync(self.extruder.setExtruder(False, enqueue=False), timeout_s=timeout_s)
            extruder_on = False
            self.joint_current_logger.mark_event(
                "extruder_off", extruder_on=False, item_kind="path", item_index=len(target_list) - 1
            )
            if not off_res.get("ok", False):
                return {"ok": False, "stage": "extruder_off", "error": off_res.get("error", "unknown")}

            return {"ok": True, "stage": "done", "targets": len(target_list)}
        finally:
            if extruder_on:
                try:
                    self.run_sync(self.extruder.setExtruder(False, enqueue=False), timeout_s=timeout_s)
                except TimeoutError:
                    log.warn("[print_session:path] Failed to force extruder OFF after error/timeout.")
                self.joint_current_logger.mark_event(
                    "extruder_off_cleanup", extruder_on=False, item_kind="path"
                )
            if publish_markers:
                try:
                    self.run_sync(self.util.delete_markers(enqueue=False), timeout_s=timeout_s)
                except TimeoutError:
                    log.warn("[print_session:path] delete_markers timed out.")
            if current_logging:
                self._stop_joint_current_logging()

    def run_print_segments(
        self,
        *,
        segments: Sequence[TargetSegment],
        segment_steps: int,
        steps_per_mm3: float = THEORETICAL_STEPS_PER_MM3,
        steps_per_second: int = 800,
        approach_z_offset_m: float = 0.40,
        travel_z_offset_m: float = 0.04,
        approach_vel_scale: float = 0.10,
        travel_vel_scale: float = 0.10,
        print_vel_scale: float = 0.01,
        accel_scale: float = 0.05,
        post_segment_wait_s: float = 0.0,
        post_segment_retract_steps: int = 0,
        post_segment_retract_speed: int = 0,
        eef_link: str = "extruder_tcp",
        timeout_s: Optional[float] = None,
        publish_markers: bool = False,
        axis_length: float = 0.05,
        axis_radius: float = 0.003,
        clear_markers_before: bool = True,
        joint_current_log_dir: Optional[str] = None,
        joint_current_log_label: str = "print_segments",
        before_target=None,
        initial_approach: bool = True,
    ) -> dict:
        log = self.node.get_logger()
        segment_list = list(segments)
        if not segment_list:
            return {"ok": False, "stage": "parse_segments", "error": "Need at least 1 segment."}

        retract_enabled = (
            int(post_segment_retract_steps) > 0
            and int(post_segment_retract_speed) > 0
        )
        retract_steps = int(post_segment_retract_steps) if retract_enabled else 0
        extrusion_requests: list[dict] = []
        for pos, seg in enumerate(segment_list):
            material_steps = (
                int(segment_steps)
                if seg.volume_mm3 is None
                else volume_mm3_to_steps(
                    float(seg.volume_mm3),
                    steps_per_mm3=float(steps_per_mm3),
                )
            )
            nominal_steps = material_steps
            material_steps = self.material_steps(material_steps, seg.end, bead_offset=pos)
            nominal_forward_steps = compensated_forward_steps(nominal_steps, retract_steps=retract_steps)
            forward_steps = compensated_forward_steps(
                material_steps,
                retract_steps=retract_steps,
                retract_enabled=retract_enabled,
            ) if material_steps > 0 else 0
            segment_length_mm = 1e3 * self._euclidean_distance(seg.start, seg.end)
            target_duration_s, target_speed_mm_s = segment_motion_from_steps(
                segment_length_mm,
                forward_steps=nominal_forward_steps,
                steps_per_second=int(steps_per_second),
            )
            extrusion_requests.append(
                {
                    "volume_mm3": seg.volume_mm3,
                    "nominal_material_steps": nominal_steps,
                    "material_steps": material_steps,
                    "retract_steps": retract_steps,
                    "forward_steps": forward_steps,
                    "segment_length_mm": segment_length_mm,
                    "target_duration_s": target_duration_s,
                    "target_speed_mm_s": target_speed_mm_s,
                }
            )

        variable_volume_count = sum(
            seg.volume_mm3 is not None for seg in segment_list
        )
        material_step_values = [
            int(request["material_steps"]) for request in extrusion_requests
        ]
        target_speed_values = [
            float(request["target_speed_mm_s"]) for request in extrusion_requests
        ]
        log.info(
            "[print_session:segments] Extrusion requests prepared: "
            f"segments={len(segment_list)} variable_volume={variable_volume_count} "
            f"default_material_steps={int(segment_steps)} "
            f"material_steps_range=({min(material_step_values)}, {max(material_step_values)}) "
            f"steps_per_second={int(steps_per_second)} "
            f"retract_compensation={retract_steps} "
            f"target_speed_mm_s_range=({min(target_speed_values):.3f}, "
            f"{max(target_speed_values):.3f})"
        )

        flattened: list[PoseStamped] = []
        for seg in segment_list:
            flattened.append(seg.start)
            flattened.append(seg.end)

        if publish_markers:
            self.run_sync(
                self.util.publish_targets(
                    flattened,
                    axis_length=float(axis_length),
                    axis_radius=float(axis_radius),
                    clear_before=bool(clear_markers_before),
                    enqueue=False,
                ),
                timeout_s=timeout_s,
            )

        stopped = False
        printed = 0
        failed_segments: list[dict] = []
        printed_targets: list[PoseStamped] = []
        extruder_on = False
        current_logging = self._start_joint_current_logging(
            joint_current_log_dir,
            label=joint_current_log_label,
        )

        def _step_timeout(extra_s: float) -> Optional[float]:
            if timeout_s is None:
                return None
            return max(float(timeout_s), float(extra_s))

        try:
            self.run_sync(self.motion.setLIN(enqueue=False), timeout_s=timeout_s)
            self.run_sync(self.motion.setAcc(float(accel_scale), enqueue=False), timeout_s=timeout_s)
            self.run_sync(self.motion.setSpd(float(print_vel_scale), enqueue=False), timeout_s=timeout_s)
            if str(eef_link).strip():
                self.run_sync(self.motion.setEef(str(eef_link).strip(), enqueue=False), timeout_s=timeout_s)

            if before_target is not None and not before_target(0):
                return {"ok": True, "printed": 0, "skipped": 0, "stopped_by_user": True}
            for pos, seg in enumerate(segment_list):
                if pos > 0 and before_target is not None and not before_target(pos):
                    stopped = True
                    break
                with self.track_bead(index=seg.index, target=seg.end, start=seg.start,
                                     nominal_steps=extrusion_requests[pos]["nominal_material_steps"],
                                     material_steps=extrusion_requests[pos]["material_steps"],
                                     retract_steps=retract_steps if extrusion_requests[pos]["material_steps"] else 0,
                                     steps_per_mm3=steps_per_mm3) as attempt:
                    if pos == 0 and initial_approach:
                        first_start = segment_list[0].start
                        first_approach = self._with_z_offset(first_start, float(approach_z_offset_m))
                        res = self.run_sync(
                            self.motion.goto(
                                pose=first_approach,
                                motion="LIN",
                                vel_scale=float(approach_vel_scale),
                                exec=True,
                                enqueue=False,
                            ),
                            timeout_s=timeout_s,
                        )
                        if not res.get("ok", False):
                            return {"ok": False, "stage": "approach_first_segment", "error": res.get("error", "unknown")}

                    extrusion_request = extrusion_requests[pos]
                    retract_res: Optional[dict] = None
                    start_travel = self._with_z_offset(seg.start, float(travel_z_offset_m))
                    end_travel = self._with_z_offset(seg.end, float(travel_z_offset_m))

                    res = self.run_sync(
                        self.motion.goto(
                            pose=start_travel,
                            motion="LIN",
                            vel_scale=float(travel_vel_scale),
                            exec=True,
                            enqueue=False,
                        ),
                        timeout_s=timeout_s,
                    )
                    if not res.get("ok", False):
                        failed_segments.append(
                            {
                                "index": int(seg.index),
                                "position": int(pos),
                                "stage": "goto_start_travel",
                                "error": str(res.get("error", "unknown")),
                            }
                        )
                        log.warn(
                            f"[print_session:segments] Segment {seg.index} failed moving above start. "
                            f"error='{res.get('error', 'unknown')}'"
                        )
                        continue

                    res = self.run_sync(
                        self.motion.goto(
                            pose=seg.start,
                            motion="LIN",
                            vel_scale=float(travel_vel_scale),
                            exec=True,
                            enqueue=False,
                        ),
                        timeout_s=timeout_s,
                    )
                    if not res.get("ok", False):
                        failed_segments.append(
                            {
                                "index": int(seg.index),
                                "position": int(pos),
                                "stage": "goto_segment_start",
                                "error": str(res.get("error", "unknown")),
                            }
                        )
                        log.warn(
                            f"[print_session:segments] Segment {seg.index} failed descending to start. "
                            f"error='{res.get('error', 'unknown')}'"
                        )
                        continue

                    plan_res = self._plan_print_segment(
                        segment=seg,
                        seed_vel_scale=float(print_vel_scale),
                        seed_accel_scale=float(accel_scale),
                        target_print_speed_mm_s=float(
                            extrusion_request["target_speed_mm_s"]
                        ),
                        timeout_s=timeout_s,
                    )
                    if not plan_res.get("ok", False):
                        res = {
                            "ok": False,
                            "stage": str(plan_res.get("stage", "plan_segment")),
                            "error": plan_res.get("error", "unknown"),
                        }
                    else:
                        metrics = plan_res.get("metrics", {})
                        planned_duration_s = float(
                            metrics.get(
                                "planned_duration_s",
                                extrusion_request["target_duration_s"],
                            )
                        )
                        if not math.isfinite(planned_duration_s) or planned_duration_s <= 0.0:
                            raise RuntimeError(
                                "Planned segment duration must be finite and positive, "
                                f"got {planned_duration_s}"
                            )
                        synchronized_steps_per_second = max(
                            1,
                            int(
                                math.floor(
                                    int(extrusion_request["forward_steps"])
                                    / planned_duration_s
                                    + 0.5
                                )
                            ),
                        )
                        extrusion_request.update(
                            {
                                "planned_duration_s": planned_duration_s,
                                "commanded_steps_per_second": synchronized_steps_per_second,
                            }
                        )
                        log.info(
                            "[print_session:segments] Tuned segment "
                            f"{seg.index}: material_steps={int(extrusion_request['material_steps'])} "
                            f"forward_steps={int(extrusion_request['forward_steps'])} "
                            f"nominal_steps_per_second={int(steps_per_second)} "
                            f"commanded_steps_per_second={synchronized_steps_per_second} "
                            f"target_speed={float(extrusion_request['target_speed_mm_s']):.3f}mm/s "
                            f"distance={float(metrics.get('distance_m', 0.0)):.6f}m "
                            f"target_duration={float(metrics.get('target_duration_s', 0.0)):.3f}s "
                            f"planned_duration={float(metrics.get('planned_duration_s', 0.0)):.3f}s "
                            f"error={float(metrics.get('duration_error_s', 0.0)):+.3f}s "
                            f"v={float(metrics.get('vel_scale', print_vel_scale)):.5f} "
                            f"a={float(metrics.get('accel_scale', accel_scale)):.5f} "
                            f"attempts={int(metrics.get('attempts', 1))}"
                        )
                        if not self.wait_if_paused(f"print segment {seg.index}"):
                            raise RuntimeError("ROS shutdown while waiting for global resume.")
                        with self.defer_pause():
                            parallel_done = threading.Event()
                            parallel_lock = threading.Lock()
                            parallel_results: dict[str, dict] = {}

                            def _parallel_done(name: str, bead=attempt):
                                def _store(result: dict, lock=parallel_lock, results=parallel_results, done=parallel_done) -> None:
                                    with lock:
                                        bead.observe(result, motion=(name == "motion"))
                                        results[name] = result
                                        if len(results) == 2:
                                            done.set()

                                return _store

                            self.joint_current_logger.mark_event(
                                "extruder_on_request" if extrusion_request["forward_steps"] else "extrusion_suppressed",
                                extruder_on=bool(extrusion_request["forward_steps"]),
                                item_kind="segment",
                                item_index=int(seg.index),
                            )
                            extruder_on = bool(extrusion_request["forward_steps"])
                            print_steps_item = self.extruder.print_steps(
                                steps=int(extrusion_request["forward_steps"]),
                                speed=synchronized_steps_per_second,
                                reverse=False,
                                on_done=_parallel_done("extrusion"),
                                enqueue=False,
                            )
                            motion_item = self.motion.exec(
                                on_done=_parallel_done("motion"),
                                enqueue=False,
                            )
                            attempt.forward_started()
                            attempt.motion_ok = None
                            if extrusion_request["forward_steps"] > 0:
                                self.run_group([print_steps_item, motion_item])
                            else:
                                _parallel_done("extrusion")({"ok": True, "metrics": {"accepted_steps": 0}})
                                self.run_group([motion_item])
                            parallel_timeout_s = _step_timeout(
                                planned_duration_s + 5.0
                            )
                            if not parallel_done.wait(parallel_timeout_s):
                                res = {
                                    "ok": False,
                                    "stage": "parallel_segment_timeout",
                                    "error": (
                                        "Timed out waiting for parallel PrintSteps and "
                                        "motion execution."
                                    ),
                                }
                            else:
                                step_res = parallel_results["extrusion"]
                                motion_res = parallel_results["motion"]
                                extruder_on = False
                                self.joint_current_logger.mark_event(
                                    "extruder_off",
                                    extruder_on=False,
                                    item_kind="segment",
                                    item_index=int(seg.index),
                                )
                                if step_res.get("ok", False):
                                    extrusion_request["accepted_forward_steps"] = int(
                                        step_res.get("metrics", {}).get(
                                            "accepted_steps",
                                            extrusion_request["forward_steps"],
                                        )
                                    )
                                if not step_res.get("ok", False):
                                    res = {
                                        "ok": False,
                                        "stage": "print_segment_steps",
                                        "error": step_res.get("error", "unknown"),
                                    }
                                elif not motion_res.get("ok", False):
                                    res = {
                                        "ok": False,
                                        "stage": "exec_segment",
                                        "error": motion_res.get("error", "unknown"),
                                    }
                                else:
                                    res = {"ok": True}

                        if res.get("ok", False) and float(post_segment_wait_s) > 0.0:
                            wait_res = self.run_sync(
                                self.util.wait(float(post_segment_wait_s), enqueue=False),
                                timeout_s=_step_timeout(float(post_segment_wait_s) + 2.0),
                            )
                            if not wait_res.get("ok", False):
                                res = {
                                    "ok": False,
                                    "stage": "post_segment_wait",
                                    "error": wait_res.get("error", "unknown"),
                                }

                        if (
                            res.get("ok", False)
                            and int(extrusion_request["material_steps"]) > 0
                            and int(post_segment_retract_steps) > 0
                            and int(post_segment_retract_speed) > 0
                        ):
                            self.joint_current_logger.mark_event(
                                "retract_start",
                                extruder_on=False,
                                item_kind="segment_retract",
                                item_index=int(seg.index),
                            )
                            retract_res = self.run_sync(
                                self.extruder.print_steps(
                                    steps=int(post_segment_retract_steps),
                                    speed=int(post_segment_retract_speed),
                                    reverse=True,
                                    enqueue=False,
                                ),
                                timeout_s=_step_timeout(
                                    int(post_segment_retract_steps)
                                    / int(post_segment_retract_speed)
                                    + 3.0
                                ),
                            )
                            self.joint_current_logger.mark_event(
                                "retract_stop",
                                extruder_on=False,
                                item_kind="segment",
                                item_index=int(seg.index),
                            )
                            if not retract_res.get("ok", False):
                                res = {
                                    "ok": False,
                                    "stage": "post_segment_retract",
                                    "error": retract_res.get("error", "unknown"),
                                }

                        accepted_forward_steps = extrusion_request.get(
                            "accepted_forward_steps"
                        )
                        if accepted_forward_steps is not None:
                            if not retract_enabled:
                                accepted_retract_steps = 0
                                accepted_net_steps: Optional[int] = int(
                                    accepted_forward_steps
                                )
                                retract_status = "disabled"
                            elif retract_res is not None and retract_res.get("ok", False):
                                accepted_retract_steps = int(
                                    retract_res.get("metrics", {}).get(
                                        "accepted_steps",
                                        retract_steps,
                                    )
                                )
                                accepted_net_steps = max(
                                    0,
                                    int(accepted_forward_steps)
                                    - accepted_retract_steps,
                                )
                                retract_status = "accepted"
                            else:
                                accepted_retract_steps = 0
                                accepted_net_steps = None
                                retract_status = "failed_or_not_run"

                            extrusion_request.update(
                                {
                                    "accepted_retract_steps": accepted_retract_steps,
                                    "accepted_net_steps": accepted_net_steps,
                                }
                            )
                            net_detail = (
                                str(accepted_net_steps)
                                if accepted_net_steps is not None
                                else "unknown"
                            )
                            log.info(
                                "[print_session:segments] Segment step result "
                                f"{seg.index}: requested_material_steps="
                                f"{int(extrusion_request['material_steps'])} "
                                f"requested_forward_steps="
                                f"{int(extrusion_request['forward_steps'])} "
                                f"commanded_rate_steps_s="
                                f"{int(extrusion_request['commanded_steps_per_second'])} "
                                f"accepted_forward_steps={int(accepted_forward_steps)} "
                                f"accepted_retract_steps={accepted_retract_steps} "
                                f"retract_status={retract_status} "
                                f"accepted_net_steps={net_detail}"
                            )

                    if not res.get("ok", False):
                        if extruder_on:
                            try:
                                self.run_sync(self.extruder.setExtruder(False, enqueue=False), timeout_s=timeout_s)
                            except TimeoutError:
                                log.warn("[print_session:segments] Failed to force extruder OFF after segment error.")
                            extruder_on = False
                            self.joint_current_logger.mark_event(
                                "extruder_off_cleanup",
                                extruder_on=False,
                                item_kind="segment",
                                item_index=int(seg.index),
                            )
                        failed_segments.append(
                            {
                                "index": int(seg.index),
                                "position": int(pos),
                                "stage": str(res.get("stage", "unknown")),
                                "error": str(res.get("error", "unknown")),
                            }
                        )
                        log.warn(
                            f"[print_session:segments] Segment {seg.index} failed at stage={res.get('stage')}. "
                            f"error='{res.get('error', 'unknown')}'"
                        )
                        continue

                    lift_res = self.run_sync(
                        self.motion.goto(
                            pose=end_travel,
                            motion="LIN",
                            vel_scale=float(travel_vel_scale),
                            exec=True,
                            enqueue=False,
                        ),
                        timeout_s=timeout_s,
                    )
                    if not lift_res.get("ok", False):
                        failed_segments.append(
                            {
                                "index": int(seg.index),
                                "position": int(pos),
                                "stage": "lift_segment_end",
                                "error": str(lift_res.get("error", "unknown")),
                            }
                        )
                        log.warn(
                            f"[print_session:segments] Segment {seg.index} printed but lift failed. "
                            f"error='{lift_res.get('error', 'unknown')}'"
                        )

                    printed += int(extrusion_request["material_steps"] > 0)
                    if extrusion_request["material_steps"] > 0:
                        printed_targets.extend([seg.start, seg.end])

            return {
                "ok": printed > 0 or stopped or not failed_segments,
                "stage": "done" if printed > 0 or not failed_segments else "all_segments_failed",
                "stopped_by_user": stopped,
                "segments": len(segment_list),
                "targets": 2 * len(segment_list),
                "printed": printed,
                "skipped": len(segment_list) - printed,
                "failed_segments": failed_segments,
                "printed_targets": printed_targets,
                "extrusion_requests": extrusion_requests,
            }
        finally:
            if publish_markers:
                try:
                    self.run_sync(self.util.delete_markers(enqueue=False), timeout_s=timeout_s)
                except TimeoutError:
                    log.warn("[print_session:segments] delete_markers timed out.")
            if extruder_on:
                try:
                    self.run_sync(self.extruder.setExtruder(False, enqueue=False), timeout_s=timeout_s)
                except TimeoutError:
                    log.warn("[print_session:segments] Failed to force extruder OFF at cleanup.")
                self.joint_current_logger.mark_event(
                    "extruder_off_cleanup", extruder_on=False, item_kind="segment"
                )
            if current_logging:
                self._stop_joint_current_logging()

    def _start_joint_current_logging(self, output_dir: Optional[str], *, label: str) -> bool:
        path = str(output_dir or "").strip()
        if not path:
            return False
        try:
            self.joint_current_logger.start(path, label=str(label))
            return True
        except Exception as exc:
            self.node.get_logger().warn(
                f"[print_session] Joint-current logging could not start: {exc}"
            )
            return False

    def _stop_joint_current_logging(self) -> None:
        try:
            self.joint_current_logger.stop(make_plot=True)
        except Exception as exc:
            self.node.get_logger().warn(
                f"[print_session] Joint-current logging could not stop cleanly: {exc}"
            )

    def _plan_print_segment(
        self,
        *,
        segment: TargetSegment,
        seed_vel_scale: float,
        seed_accel_scale: float,
        target_print_speed_mm_s: float,
        timeout_s: Optional[float],
    ) -> dict:
        if float(target_print_speed_mm_s) <= 0.0:
            plan_res = self.run_sync(
                self.motion.plan(
                    pose=segment.end,
                    motion="LIN",
                    vel_scale=float(seed_vel_scale),
                    accel_scale=float(seed_accel_scale),
                    enqueue=False,
                ),
                timeout_s=timeout_s,
            )
            if not plan_res.get("ok", False):
                return {"ok": False, "stage": "plan_segment", "error": plan_res.get("error", "unknown")}
            return {"ok": True, "stage": "plan_segment", "metrics": dict(plan_res.get("metrics", {}))}

        return self._plan_print_segment_for_target_speed(
            segment=segment,
            seed_vel_scale=seed_vel_scale,
            seed_accel_scale=seed_accel_scale,
            target_print_speed_mm_s=target_print_speed_mm_s,
            timeout_s=timeout_s,
        )

    def _plan_print_segment_for_target_speed(
        self,
        *,
        segment: TargetSegment,
        seed_vel_scale: float,
        seed_accel_scale: float,
        target_print_speed_mm_s: float,
        timeout_s: Optional[float],
    ) -> dict:
        max_iterations = 5
        relative_tolerance = 0.05
        min_scale = 0.001
        max_scale = 1.0

        distance_m = self._euclidean_distance(segment.start, segment.end)
        target_duration_s = distance_m / (float(target_print_speed_mm_s) * 1e-3)
        vel = self._clamp(float(seed_vel_scale), min_scale, max_scale)
        accel = self._clamp(float(seed_accel_scale), min_scale, max_scale)

        best: Optional[dict] = None
        converged = False
        limit_reached = False
        for attempt_i in range(max_iterations):
            attempt = self._plan_print_segment_attempt(
                segment=segment,
                vel_scale=vel,
                accel_scale=accel,
                timeout_s=timeout_s,
            )
            if not attempt.get("ok", False):
                return attempt

            planned_duration_s = float(attempt["metrics"]["planned_duration_s"])
            duration_error_s = planned_duration_s - target_duration_s
            relative_error = (
                abs(duration_error_s) / target_duration_s if target_duration_s > 1e-9 else 0.0
            )
            attempt["metrics"].update(
                {
                    "distance_m": distance_m,
                    "target_duration_s": target_duration_s,
                    "duration_error_s": duration_error_s,
                    "relative_error": relative_error,
                    "target_print_speed_mm_s": float(target_print_speed_mm_s),
                    "attempts": attempt_i + 1,
                }
            )

            if best is None or abs(duration_error_s) < abs(float(best["metrics"]["duration_error_s"])):
                best = attempt

            if relative_error <= relative_tolerance:
                converged = True
                break

            if target_duration_s <= 1e-9 or planned_duration_s <= 1e-9:
                break

            ratio = planned_duration_s / target_duration_s
            next_vel = self._clamp(vel * ratio, min_scale, max_scale)
            next_accel = self._clamp(accel * ratio, min_scale, max_scale)
            if abs(next_vel - vel) < 1e-9 and abs(next_accel - accel) < 1e-9:
                limit_reached = True
                break
            vel = next_vel
            accel = next_accel

        if best is None:
            return {
                "ok": False,
                "stage": "plan_segment_target_speed",
                "error": "target-speed segment planning produced no valid plan",
            }

        metrics = best["metrics"]
        metrics["converged"] = bool(converged)
        metrics["limit_reached"] = bool(limit_reached)
        if not converged:
            return {
                "ok": False,
                "stage": "plan_segment_target_speed",
                "error": (
                    f"could not converge to target speed {target_print_speed_mm_s:.3f}mm/s "
                    f"within {100.0 * relative_tolerance:.1f}% "
                    f"(best_duration={float(metrics['planned_duration_s']):.3f}s, "
                    f"target_duration={target_duration_s:.3f}s, "
                    f"v={float(metrics['vel_scale']):.5f}, a={float(metrics['accel_scale']):.5f}, "
                    f"limit_reached={limit_reached})"
                ),
                "metrics": metrics,
            }

        setattr(self.motion, "_planned_jt", best["trajectory"])
        setattr(self.motion, "_planned_meta", metrics)
        return {"ok": True, "stage": "plan_segment_target_speed", "metrics": metrics}

    def _plan_print_segment_attempt(
        self,
        *,
        segment: TargetSegment,
        vel_scale: float,
        accel_scale: float,
        timeout_s: Optional[float],
    ) -> dict:
        plan_t0 = time.monotonic()
        plan_res = self.run_sync(
            self.motion.plan(
                pose=segment.end,
                motion="LIN",
                vel_scale=float(vel_scale),
                accel_scale=float(accel_scale),
                enqueue=False,
            ),
            timeout_s=timeout_s,
        )
        plan_wall_s = time.monotonic() - plan_t0
        if not plan_res.get("ok", False):
            return {"ok": False, "stage": "plan_segment", "error": plan_res.get("error", "unknown")}

        jt = getattr(self.motion, "_planned_jt", None)
        metrics = dict(plan_res.get("metrics", {}))
        metrics.update(
            {
                "plan_wall_s": plan_wall_s,
                "planned_duration_s": self._trajectory_duration_s(jt),
                "trajectory_points": len(jt.points) if isinstance(jt, JointTrajectory) else 0,
                "joint_path_rad": self._joint_path_distance(jt),
                "vel_scale": float(vel_scale),
                "accel_scale": float(accel_scale),
            }
        )
        return {
            "ok": True,
            "stage": "plan_segment",
            "trajectory": jt,
            "metrics": metrics,
        }

    def run_print_yaml_auto(
        self,
        *,
        yaml_path: str,
        frame_id: str = "world",
        **kwargs,
    ) -> dict:
        segments = self.parse_yaml_segments(yaml_path=yaml_path, frame_id=frame_id)
        if segments:
            return self.run_print_segments(segments=segments, **kwargs)
        targets = self.parse_yaml_dot_targets(yaml_path=yaml_path, frame_id=frame_id)
        return self.run_print_dots_targets(
            targets=[target.pose for target in targets],
            volumes_mm3=[target.volume_mm3 for target in targets],
            **kwargs,
        )

    @staticmethod
    def _with_z_offset(ps: PoseStamped, z_offset_m: float) -> PoseStamped:
        out = PoseStamped()
        out.header.frame_id = ps.header.frame_id
        out.header.stamp = ps.header.stamp
        out.pose.position.x = float(ps.pose.position.x)
        out.pose.position.y = float(ps.pose.position.y)
        out.pose.position.z = float(ps.pose.position.z) + float(z_offset_m)
        out.pose.orientation.x = float(ps.pose.orientation.x)
        out.pose.orientation.y = float(ps.pose.orientation.y)
        out.pose.orientation.z = float(ps.pose.orientation.z)
        out.pose.orientation.w = float(ps.pose.orientation.w)
        return out

    @staticmethod
    def _euclidean_distance(a: PoseStamped, b: PoseStamped) -> float:
        dx = float(b.pose.position.x) - float(a.pose.position.x)
        dy = float(b.pose.position.y) - float(a.pose.position.y)
        dz = float(b.pose.position.z) - float(a.pose.position.z)
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    @staticmethod
    def _trajectory_duration_s(jt: object) -> float:
        if not isinstance(jt, JointTrajectory) or not jt.points:
            return 0.0
        t = jt.points[-1].time_from_start
        return float(t.sec) + 1e-9 * float(t.nanosec)

    @staticmethod
    def _joint_path_distance(jt: object) -> float:
        if not isinstance(jt, JointTrajectory) or len(jt.points) < 2:
            return 0.0
        total = 0.0
        prev = list(jt.points[0].positions)
        for point in jt.points[1:]:
            cur = list(point.positions)
            if len(cur) != len(prev):
                prev = cur
                continue
            total += math.sqrt(sum((float(c) - float(p)) ** 2 for p, c in zip(prev, cur)))
            prev = cur
        return total

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        lo = min(float(low), float(high))
        hi = max(float(low), float(high))
        return max(lo, min(hi, float(value)))



def _pose_record(target):
    pose = target.pose
    return dict(frame_id=target.header.frame_id,
                position_m=[float(getattr(pose.position, a)) for a in "xyz"],
                orientation_xyzw=[float(getattr(pose.orientation, a)) for a in "xyzw"])


class _BeadAttempt:
    def __init__(self, session, *, index, target, nominal_steps, material_steps,
                 retract_steps, steps_per_mm3, start=None):
        calibration = float(steps_per_mm3)
        if not math.isfinite(calibration) or calibration <= 0:
            raise ValueError("steps_per_mm3 must be finite and positive")
        self.session, self.attempt_id = session, None
        self.calibration, self.retract_steps = calibration, retract_steps
        self.started = False
        self.forward_result = self.retract_result = None
        self.motion_ok = True
        self.record = dict(record_schema_version=2, index=int(index), target=_pose_record(target),
                           extrusion_steps_per_mm3=calibration,
                           nominal_net_steps=int(nominal_steps),
                           requested_net_steps=int(material_steps),
                           nominal_volume_mm3=int(nominal_steps) / calibration,
                           requested_volume_mm3=int(material_steps) / calibration,
                           commanded_forward_steps=int(material_steps) + int(retract_steps),
                           commanded_retract_steps=int(retract_steps),
                           accepted_forward_steps=0, accepted_retract_steps=0, accepted_net_steps=0,
                           net_volume_mm3=0.0, volume_mm3=0.0, extruded=False, status="attempted")
        if start is not None:
            self.record["start"] = _pose_record(start)
        begin_bead = getattr(getattr(session, "fault_session", None), "begin_bead", None)
        if begin_bead is not None:
            self.record.update(begin_bead())
        self.persist()

    def persist(self):
        self.attempt_id = self.session._update_bead_record(self.attempt_id, self.record)

    def forward_started(self):
        self.started = True
        self.record.update(accepted_forward_steps=None, accepted_net_steps=None,
                           net_volume_mm3=None, volume_mm3=None, extruded=None, status="unknown")
        self.persist()

    def retract_started(self):
        self.record.update(accepted_retract_steps=None, accepted_net_steps=None,
                           net_volume_mm3=None, volume_mm3=None)
        self.persist()

    def observe(self, result, *, reverse=False, motion=False):
        if motion:
            self.motion_ok = bool(result.get("ok", False))
        elif reverse:
            self.retract_result = result
        else:
            self.forward_result = result
        if not motion:
            steps = result.get("metrics", {}).get("accepted_steps") if result.get("ok", False) else None
            self.record["accepted_retract_steps" if reverse else "accepted_forward_steps"] = (
                int(steps) if steps is not None else None)
        if not result.get("ok", False):
            self.record["error"] = str(result.get("error") or result.get("stage") or "command failed")

    def finish(self, error=None):
        if error is not None:
            self.record["error"] = str(error)
        forward = self.forward_result or {}
        reverse = self.retract_result or {}
        accepted = forward.get("metrics", {}).get("accepted_steps")
        retracted = reverse.get("metrics", {}).get("accepted_steps") if self.retract_steps else 0
        if not self.started:
            self.record.update(accepted_net_steps=0, net_volume_mm3=0.0,
                               volume_mm3=0.0, extruded=False, status="not_extruded")
        elif (forward.get("ok", False) and accepted is not None
              and (not self.retract_steps or reverse.get("ok", False) and retracted is not None)):
            net = max(0, int(accepted) - int(retracted))
            outcome = "motion_unknown" if self.motion_ok is None else "success" if self.motion_ok else "motion_failed"
            self.record.update(accepted_net_steps=net, net_volume_mm3=net / self.calibration,
                               volume_mm3=net / self.calibration, extruded=net > 0,
                               status=outcome if net else "not_extruded")
        else:
            self.record.update(accepted_net_steps=None, net_volume_mm3=None,
                               volume_mm3=None, extruded=None, status="unknown")
        self.persist()

