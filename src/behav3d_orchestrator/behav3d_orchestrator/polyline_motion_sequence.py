#!/usr/bin/env python3
"""
Run with:
ros2 run behav3d_orchestrator polyline_motion_sequence
Reads config/polyline_motion_sequence_config.yaml from the source workspace.
Use --ros-args -p config_path:=/path/to/config.yaml or individual -p overrides.
"""

from __future__ import annotations

import math
import signal
import threading
import time
from copy import deepcopy
from pathlib import Path

import yaml

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from behav3d_interfaces.srv import PlanPilzSequenceVirtual, UpdatePrintConfig

from .src.polyline_session import PolylineSession
from .src.free_z_yaw import transport_free_z_yaw


CONFIG_FILENAME = "polyline_motion_sequence_config.yaml"
SRC_CONFIG_PATH = f"/home/lab/behav3d_ws/src/behav3d_orchestrator/config/{CONFIG_FILENAME}"


class PolylineMotionSequenceNode(Node):
    def __init__(self):
        super().__init__("polyline_motion_sequence")

        self.declare_parameter("config_path", SRC_CONFIG_PATH)
        config_path = str(self.get_parameter("config_path").value)
        config = self._load_source_config(config_path)

        def declare(name, default):
            value = config.get(name, default)
            if type(default) is float and type(value) in (int, float):
                value = float(value)
                valid = math.isfinite(value)
            else:
                valid = type(value) is type(default)
            if not valid:
                raise ValueError(f"Config parameter '{name}' must be {type(default).__name__}")
            # rclpy applies explicit ROS parameter overrides over these defaults.
            return self.declare_parameter(name, value)

        declare("yaml_path", "yaml/pilz_polyline_dummy.yaml")
        declare("frame_id", "world")
        declare("eef_link", "extruder_tcp")
        declare("vel_scale", 0.05)
        declare("accel_scale", 0.05)
        declare("blend_radius", 0.005)
        declare("target_speed_mm_s", 0.0)
        declare("speed_control_mode", "legacy")
        declare("pilz_max_trans_vel_m_s", 1.0)
        declare("orientation_mode", "fixed")
        declare("execute_motion", True)
        declare("print_polyline", False)
        declare("extruder_speed", 1600)
        declare("retract_steps", 4000)
        declare("retract_speed", 7000)
        declare("wait_before_print", 0.3)
        declare("preview_start_mode", "current")
        declare("retime_constant_tcp_speed", False)
        declare("retime_min_dt_s", 0.001)
        declare("tcp_sample_spacing_mm", 2.0)
        declare("speed_tolerance", 0.05)
        declare("speed_max_iterations", 5)
        declare("speed_require_convergence", False)
        declare("tcp_speed_warn_fraction", 0.8)
        declare("move_to_polyline_start", True)
        declare("z_hop_mm", 20.0)
        declare("start_motion", "LIN")
        declare("start_vel_scale", -1.0)
        declare("start_accel_scale", -1.0)
        declare("home_before", True)
        declare("home_after", False)
        declare("timeout_s", 0.0)
        declare("publish_markers", True)
        declare("axis_length", 0.05)
        declare("axis_radius", 0.003)
        declare("clear_markers_before", True)

        self.get_logger().info(f"[polyline_motion] Config loaded from: {Path(config_path).expanduser()}")

        self.session = PolylineSession(self)
        self._virtual_seq_client = self.create_client(
            PlanPilzSequenceVirtual, "/behav3d/plan_pilz_sequence_virtual"
        )
        # OFF bypasses the command queue, sharing the ON client for request ordering.
        self._extruder_stop_client = self.session.extruder._update_cfg_cli
        self._extrusion_requested = False
        self._finished = threading.Event()
        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()

    @staticmethod
    def _load_source_config(config_path):
        path = Path(config_path).expanduser()
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
        if isinstance(raw, dict):
            for key in ("polyline_motion_sequence", "/polyline_motion_sequence", "/**"):
                if key in raw:
                    raw = raw[key]
                    break
            if isinstance(raw, dict):
                params = raw.get("ros__parameters")
                if isinstance(params, dict) and params:
                    return params
        raise ValueError(f"Config '{path}' must contain a nonempty ros__parameters mapping")

    def _run(self):
        log = self.get_logger()
        self._extrusion_requested = False
        def finished():
            event = getattr(self, '_finished', None)
            if event is not None:
                event.set()
            else:
                rclpy.shutdown()

        yaml_path = str(self.get_parameter("yaml_path").value).strip()
        frame_id = str(self.get_parameter("frame_id").value).strip() or "world"
        eef_link = str(self.get_parameter("eef_link").value).strip()
        vel_scale = float(self.get_parameter("vel_scale").value)
        accel_scale = float(self.get_parameter("accel_scale").value)
        blend_radius = float(self.get_parameter("blend_radius").value)
        target_speed_mm_s = float(self.get_parameter("target_speed_mm_s").value)
        retime_constant_tcp_speed = bool(self.get_parameter("retime_constant_tcp_speed").value)
        speed_control_mode = str(self.get_parameter("speed_control_mode").value).strip().lower()
        pilz_max_trans_vel_m_s = float(self.get_parameter("pilz_max_trans_vel_m_s").value)
        orientation_mode = str(self.get_parameter("orientation_mode").value).strip().lower()
        execute_motion = bool(self.get_parameter("execute_motion").value)
        print_polyline = bool(self.get_parameter("print_polyline").value)
        extruder_speed = int(self.get_parameter("extruder_speed").value)
        retract_steps = int(self.get_parameter("retract_steps").value)
        retract_speed = int(self.get_parameter("retract_speed").value)
        wait_before_print = float(self.get_parameter("wait_before_print").value)
        preview_start_mode = str(self.get_parameter("preview_start_mode").value).strip().lower()
        retime_min_dt_s = float(self.get_parameter("retime_min_dt_s").value)
        tcp_sample_spacing_mm = float(self.get_parameter("tcp_sample_spacing_mm").value)
        speed_tolerance = float(self.get_parameter("speed_tolerance").value)
        speed_max_iterations = int(self.get_parameter("speed_max_iterations").value)
        speed_require_convergence = bool(self.get_parameter("speed_require_convergence").value)
        tcp_speed_warn_fraction = float(self.get_parameter("tcp_speed_warn_fraction").value)
        move_to_polyline_start = bool(self.get_parameter("move_to_polyline_start").value)
        z_hop_mm = float(self.get_parameter("z_hop_mm").value)
        start_motion = str(self.get_parameter("start_motion").value).strip().upper() or "LIN"
        start_vel_scale_param = float(self.get_parameter("start_vel_scale").value)
        start_accel_scale_param = float(self.get_parameter("start_accel_scale").value)
        start_vel_scale = vel_scale if start_vel_scale_param <= 0.0 else start_vel_scale_param
        start_accel_scale = accel_scale if start_accel_scale_param <= 0.0 else start_accel_scale_param
        home_before = bool(self.get_parameter("home_before").value)
        home_after = bool(self.get_parameter("home_after").value)
        timeout_param = float(self.get_parameter("timeout_s").value)
        timeout_s = None if timeout_param <= 0.0 else timeout_param
        publish_markers = bool(self.get_parameter("publish_markers").value)
        axis_length = float(self.get_parameter("axis_length").value)
        axis_radius = float(self.get_parameter("axis_radius").value)
        clear_markers_before = bool(self.get_parameter("clear_markers_before").value)

        if not yaml_path:
            log.error("Parameter 'yaml_path' is empty. Set it with --ros-args -p yaml_path:=<path>.")
            finished()
            return

        try:
            if not math.isfinite(z_hop_mm) or z_hop_mm < 0:
                raise ValueError("z_hop_mm must be finite and >= 0")
            if z_hop_mm > 0 and not move_to_polyline_start:
                raise ValueError("z_hop_mm requires move_to_polyline_start=true")
            if print_polyline and not 1 <= extruder_speed <= 65535:
                raise ValueError("extruder_speed must be between 1 and 65535")
            if not 0 <= retract_steps <= 4294967295:
                raise ValueError("retract_steps must be between 0 and 4294967295")
            if print_polyline and retract_steps and not 1 <= retract_speed <= 65535:
                raise ValueError("retract_speed must be between 1 and 65535")
            if not math.isfinite(wait_before_print) or wait_before_print < 0:
                raise ValueError("wait_before_print must be finite and >= 0 seconds")
            if print_polyline and execute_motion and not move_to_polyline_start:
                raise ValueError("print_polyline requires move_to_polyline_start=true to keep travel extrusion OFF")
            if speed_control_mode not in ("legacy", "pilz_native", "retime"):
                raise ValueError("speed_control_mode must be one of: legacy, pilz_native, retime")
            if orientation_mode not in ("fixed", "free_z_yaw"):
                raise ValueError("orientation_mode must be one of: fixed, free_z_yaw")
            if preview_start_mode not in ("current", "planned"):
                raise ValueError("preview_start_mode must be one of: current, planned")
            if preview_start_mode == "planned" and speed_control_mode != "pilz_native":
                raise ValueError("preview_start_mode=planned currently requires speed_control_mode=pilz_native")
            if speed_control_mode == "pilz_native":
                if not math.isfinite(pilz_max_trans_vel_m_s) or pilz_max_trans_vel_m_s <= 0.0:
                    raise ValueError("pilz_max_trans_vel_m_s must be finite and > 0")
                if not math.isfinite(target_speed_mm_s) or target_speed_mm_s <= 0.0:
                    raise ValueError("pilz_native requires target_speed_mm_s > 0")
                if target_speed_mm_s * 1e-3 > pilz_max_trans_vel_m_s:
                    raise ValueError("requested speed exceeds configured Pilz max_trans_vel")
                if retime_constant_tcp_speed:
                    raise ValueError("pilz_native and retime_constant_tcp_speed cannot both be enabled")

            polylines = self.session.parse_yaml_polylines(yaml_path=yaml_path, frame_id=frame_id)
            path = [pose for polyline in polylines for pose in polyline.poses]
            if not polylines:
                raise ValueError("YAML file does not contain any polylines.")

            log.info(
                "Starting polyline motion sequence: "
                f"path='{yaml_path}', polylines={len(polylines)}, poses={len(path)}, frame='{frame_id}', "
                f"eef='{eef_link}', v={vel_scale:.3f}, a={accel_scale:.3f}, blend={blend_radius:.4f}, "
                f"target_speed_mm_s={target_speed_mm_s:.3f}, speed_mode={speed_control_mode}, "
                f"orientation_mode={orientation_mode}, execute_motion={execute_motion}, "
                f"print_polyline={print_polyline}, extruder_speed={extruder_speed}, "
                f"retract_steps={retract_steps}, retract_speed={retract_speed}, "
                f"wait_before_print={wait_before_print:.3f}s, "
                f"preview_start_mode={preview_start_mode}, "
                f"retime_constant_tcp_speed={retime_constant_tcp_speed}, "
                f"tcp_sample_spacing_mm={tcp_sample_spacing_mm:.3f}, retime_min_dt_s={retime_min_dt_s:.4f}, "
                f"move_to_polyline_start={move_to_polyline_start}, start_motion={start_motion}, "
                f"start_v={start_vel_scale:.3f}, start_a={start_accel_scale:.3f}"
            )

            if print_polyline and execute_motion:
                self._stop_extruder()

            if publish_markers and clear_markers_before:
                clear_res = self.session.run_sync(
                    self.session.util.delete_markers(enqueue=False),
                    timeout_s=timeout_s,
                )
                if not clear_res.get("ok", False):
                    raise RuntimeError(f"Target marker cleanup failed: {clear_res.get('error', 'unknown')}")

            if home_before and execute_motion:
                log.info("[polyline_motion] Moving to shared motion.home() before the polyline sequence")
                home_res = self.session.run_sync(self.session.motion.home(enqueue=False), timeout_s=timeout_s)
                if not home_res.get("ok", False):
                    raise RuntimeError(f"home_before failed: {home_res.get('error', 'unknown')}")
            elif home_before:
                log.info("[polyline_motion] Preview only; home_before skipped (no home trajectory preview)")

            self.session.run_sync(self.session.motion.setLIN(enqueue=False), timeout_s=timeout_s)
            self.session.run_sync(self.session.motion.setSpd(vel_scale, enqueue=False), timeout_s=timeout_s)
            self.session.run_sync(self.session.motion.setAcc(accel_scale, enqueue=False), timeout_s=timeout_s)
            if eef_link:
                self.session.run_sync(self.session.motion.setEef(eef_link, enqueue=False), timeout_s=timeout_s)

            executed = 0
            executed_polylines = 0
            skipped_polylines: list[int] = []
            for polyline_number, polyline in enumerate(polylines):
                sequence_poses = list(polyline.poses)
                if orientation_mode == "free_z_yaw":
                    pose_result = self.session.run_sync(
                        self.session.camera.get_pose(
                            eef=eef_link,
                            base_frame=frame_id,
                            use_tf=True,
                            enqueue=False,
                        ),
                        timeout_s=timeout_s,
                    )
                    reference_pose = pose_result.get("pose")
                    if not pose_result.get("ok", False) or reference_pose is None:
                        raise RuntimeError(
                            "free_z_yaw requires current EEF pose from TF: "
                            f"{pose_result.get('error', 'pose unavailable')}"
                        )
                    sequence_poses = transport_free_z_yaw(sequence_poses, reference_pose)
                    log.info(
                        f"[polyline_motion] Free Z-yaw minimal-twist orientation applied "
                        f"to polyline index={polyline.index}; EEF={eef_link}"
                    )
                if publish_markers:
                    marker_res = self.session.run_sync(
                        self.session.util.publish_targets(
                            sequence_poses,
                            axis_length=axis_length,
                            axis_radius=axis_radius,
                            clear_before=True,
                            enqueue=False,
                        ),
                        timeout_s=timeout_s,
                    )
                    if not marker_res.get("ok", False):
                        skipped_polylines.append(int(polyline.index))
                        log.error(
                            f"[polyline_motion] Skipping polyline index={polyline.index}: "
                            f"target marker publication failed: {marker_res.get('error', 'unknown')}"
                        )
                        continue
                    log.info(
                        f"[polyline_motion] Published active target markers for "
                        f"polyline index={polyline.index} poses={len(polyline.poses)}."
                    )

                virtual_start_joints = None
                if move_to_polyline_start and (execute_motion or preview_start_mode == "planned"):
                    if not sequence_poses:
                        skipped_polylines.append(int(polyline.index))
                        log.error(f"[polyline_motion] Skipping polyline index={polyline.index}: no poses")
                        continue

                    start_pose = sequence_poses[0]
                    hopped = execute_motion and polyline_number > 0 and z_hop_mm > 0
                    if hopped:
                        self._z_hop(
                            start_pose, eef_link=eef_link, frame_id=frame_id,
                            z_hop_mm=z_hop_mm, vel_scale=start_vel_scale,
                            accel_scale=start_accel_scale, timeout_s=timeout_s)
                    approach_motion = "LIN" if hopped else start_motion
                    start_command = (
                        self.session.motion.goto(
                            pose=start_pose,
                            eef=eef_link,
                            vel_scale=start_vel_scale,
                            accel_scale=start_accel_scale,
                            motion=approach_motion,
                            exec=True,
                            enqueue=False,
                        )
                        if execute_motion else
                        self.session.motion.plan(
                            pose=start_pose,
                            eef=eef_link,
                            vel_scale=start_vel_scale,
                            accel_scale=start_accel_scale,
                            motion=approach_motion,
                            enqueue=False,
                        )
                    )
                    log.info(
                        f"[polyline_motion] {'Moving' if execute_motion else 'Preview-planning'} "
                        f"to polyline index={polyline.index} start with {approach_motion}: "
                        f"({start_pose.pose.position.x:.3f}, "
                        f"{start_pose.pose.position.y:.3f}, "
                        f"{start_pose.pose.position.z:.3f})"
                    )
                    start_res = self.session.run_sync(start_command, timeout_s=timeout_s)
                    if not start_res.get("ok", False):
                        skipped_polylines.append(int(polyline.index))
                        log.error(
                            f"[polyline_motion] Skipping polyline index={polyline.index}: "
                            f"start plan/move failed: {start_res.get('error', 'unknown')}"
                        )
                        continue

                    if not execute_motion:
                        approach_jt = getattr(self.session.motion, "_planned_jt", None)
                        if approach_jt is None or not approach_jt.points:
                            raise RuntimeError("Planned approach has no joint trajectory")
                        final_point = approach_jt.points[-1]
                        if len(approach_jt.joint_names) != len(final_point.positions):
                            raise RuntimeError("Planned approach has inconsistent joint names/positions")
                        virtual_start_joints = JointState()
                        virtual_start_joints.name = list(approach_jt.joint_names)
                        virtual_start_joints.position = list(final_point.positions)
                        log.info(
                            f"[polyline_motion] Virtual start ready for polyline "
                            f"index={polyline.index}: {len(virtual_start_joints.name)} joints"
                        )

                    # P0 is the (real or virtual) start, not a redundant Pilz target.
                    # P0 -> P1 is one LIN when a polyline contains only two planes.
                    sequence_poses = sequence_poses[1:]

                if not execute_motion and preview_start_mode == "current" and move_to_polyline_start:
                    log.warn(
                        "[polyline_motion] preview_start_mode=current: planning from "
                        "physical joint state; results include the approach to P0"
                    )

                log.info(
                    f"[polyline_motion] Planning sequence for polyline index={polyline.index} "
                    f"poses={len(sequence_poses)}"
                )
                for i, pose in enumerate(sequence_poses):
                    log.info(
                        f"[polyline_motion] Polyline {polyline.index} pose {i + 1}/{len(sequence_poses)}: "
                        f"({pose.pose.position.x:.3f}, {pose.pose.position.y:.3f}, {pose.pose.position.z:.3f})"
                    )

                if virtual_start_joints is not None:
                    plan_res = self._plan_virtual_polyline(
                        poses=sequence_poses,
                        start_joints=virtual_start_joints,
                        eef_link=eef_link,
                        frame_id=frame_id,
                        target_speed_mm_s=target_speed_mm_s,
                        pilz_max_trans_vel_m_s=pilz_max_trans_vel_m_s,
                        seed_accel_scale=accel_scale,
                        blend_radius=blend_radius,
                        speed_tolerance=speed_tolerance,
                        require_convergence=speed_require_convergence,
                        tcp_speed_warn_fraction=tcp_speed_warn_fraction,
                        timeout_s=timeout_s,
                    )
                elif len(sequence_poses) == 1:
                    # A two-plane polyline with executed P0 uses one Pilz LIN to P1.
                    if speed_control_mode == "retime" or retime_constant_tcp_speed:
                        plan_res = {
                            "ok": False,
                            "error": "single LIN does not support the legacy TCP retimer",
                        }
                    else:
                        single_scale = (
                            target_speed_mm_s * 1e-3 / pilz_max_trans_vel_m_s
                            if speed_control_mode == "pilz_native" else vel_scale
                        )
                        plan_res = self.session.run_sync(
                            self.session.motion.plan(
                                pose=sequence_poses[0],
                                eef=eef_link,
                                vel_scale=single_scale,
                                accel_scale=accel_scale,
                                motion="LIN",
                                enqueue=False,
                            ),
                            timeout_s=timeout_s,
                        )
                        if plan_res.get("ok", False):
                            plan_res.setdefault("metrics", {}).update({
                                "mode": "LIN",
                                "native_vel_scale": single_scale,
                                "target_speed_mm_s": target_speed_mm_s,
                            })
                            log.warn(
                                "[polyline_motion] Single LIN has no FK TCP-speed metrics "
                                "in the existing PlanPilzLin service"
                            )
                            if speed_control_mode == "pilz_native" and speed_require_convergence:
                                plan_res = {
                                    "ok": False,
                                    "error": "strict speed validation unavailable for single LIN",
                                    "metrics": plan_res["metrics"],
                                }
                else:
                    plan_res = self._plan_polyline_sequence(
                        poses=sequence_poses,
                        polyline_index=int(polyline.index),
                        eef_link=eef_link,
                        seed_vel_scale=vel_scale,
                        seed_accel_scale=accel_scale,
                        blend_radius=blend_radius,
                        target_speed_mm_s=target_speed_mm_s,
                        retime_constant_tcp_speed=(retime_constant_tcp_speed or speed_control_mode == "retime"),
                        speed_control_mode=speed_control_mode,
                        pilz_max_trans_vel_m_s=pilz_max_trans_vel_m_s,
                        retime_min_dt_s=retime_min_dt_s,
                        tcp_sample_spacing_m=max(0.0, tcp_sample_spacing_mm) * 1e-3,
                        speed_tolerance=speed_tolerance,
                        max_iterations=speed_max_iterations,
                        require_convergence=speed_require_convergence,
                        frame_id=frame_id,
                        tcp_speed_warn_fraction=tcp_speed_warn_fraction,
                        timeout_s=timeout_s,
                    )
                if not plan_res.get("ok", False):
                    skipped_polylines.append(int(polyline.index))
                    log.error(
                        f"[polyline_motion] Skipping polyline index={polyline.index}: "
                        f"sequence plan failed: {plan_res.get('error', 'unknown')}"
                    )
                    continue
                metrics = dict(plan_res.get("metrics", {}))
                log.info(
                    f"[polyline_motion] Sequence plan metrics: "
                    f"points={int(metrics.get('points', 0))} "
                    f"duration={float(metrics.get('duration_s', 0.0)):.3f}s "
                    f"interior_zero_velocity_points={int(metrics.get('interior_zero_velocity_points', 0))} "
                    f"retimed={bool(metrics.get('tcp_speed_retimed', False))} "
                    f"fallback={bool(metrics.get('tcp_speed_retime_fallback', False))} "
                    f"tcp_speed[min/mean/max]="
                    f"{float(metrics.get('tcp_speed_min_mm_s', 0.0)):.3f}/"
                    f"{float(metrics.get('tcp_speed_mean_mm_s', 0.0)):.3f}/"
                    f"{float(metrics.get('tcp_speed_max_mm_s', 0.0)):.3f}mm/s "
                    f"tcp_low_samples={int(metrics.get('tcp_speed_low_sample_count', 0))}/"
                    f"{int(metrics.get('tcp_speed_sample_count', 0))}"
                )

                if not execute_motion:
                    log.info(f"[polyline_motion] Preview only; polyline index={polyline.index} not executed")
                    continue

                if print_polyline:
                    exec_res = self._execute_printed_polyline(
                        extruder_speed=extruder_speed, retract_steps=retract_steps,
                        retract_speed=retract_speed, wait_before_print=wait_before_print,
                        timeout_s=timeout_s)
                else:
                    exec_res = self.session.run_sync(self.session.motion.exec(enqueue=False), timeout_s=timeout_s)
                if not exec_res.get("ok", False):
                    raise RuntimeError(
                        f"Polyline index={polyline.index} execution failed: "
                        f"{exec_res.get('error', 'unknown')}; aborting before further travel")
                executed += len(polyline.poses)
                executed_polylines += 1

            if home_after and execute_motion:
                home_res = self.session.run_sync(self.session.motion.home(enqueue=False), timeout_s=timeout_s)
                if not home_res.get("ok", False):
                    log.error(f"home_after failed: {home_res.get('error', 'unknown')}")

            log.info(
                f"Polyline motion sequence complete. Executed polylines={executed_polylines}, "
                f"skipped={len(skipped_polylines)} indexes={skipped_polylines}, poses={executed}"
            )
        except InterruptedError:
            log.warn("[polyline_motion] Stop requested; no further motion or extrusion will start")
        except Exception as exc:
            log.error(f"[polyline_motion_sequence] Sequence failed: {exc}")
        finally:
            if self._extrusion_requested:
                try:
                    self._stop_extruder()
                except Exception as exc:
                    log.error(f"[polyline_motion] Extruder OFF could not be confirmed: {exc}")
            finished()

    def _execute_printed_polyline(self, *, extruder_speed, retract_steps, retract_speed,
                                  wait_before_print, timeout_s):
        if getattr(self.session, 'stop_requested', False):
            raise InterruptedError('Polyline stop requested')
        if not self.session.wait_if_paused("before polyline extrusion"):
            raise RuntimeError("ROS shutdown before polyline extrusion")
        # Keep compensation, print and retract together across cooperative pauses.
        with self.session.defer_pause():
            try:
                if retract_steps:
                    self._polyline_extruder_steps(
                        retract_steps, retract_speed, reverse=False, timeout_s=timeout_s)
                if wait_before_print:
                    self.get_logger().info(
                        f"[polyline_motion] Waiting {wait_before_print:.3f}s before printing")
                    if self.session.wait_for_stop(wait_before_print):
                        raise InterruptedError('Polyline stop requested')
                self._extrusion_requested = True
                on = self.session.run_sync(
                    self.session.extruder.setExtruder(
                        True, speed=extruder_speed, reverse=False, enqueue=False),
                    timeout_s=timeout_s,
                )
                if not on.get("ok", False):
                    raise RuntimeError(f"Extruder ON failed: {on.get('error', 'unknown')}")
                result = self.session.run_sync(self.session.motion.exec(enqueue=False), timeout_s=timeout_s)
                self._stop_extruder()
                if result.get("ok", False) and retract_steps:
                    self._polyline_extruder_steps(
                        retract_steps, retract_speed, reverse=True, timeout_s=timeout_s)
                return result
            finally:
                if self._extrusion_requested:
                    self._stop_extruder()

    def _polyline_extruder_steps(self, steps, speed, *, reverse, timeout_s):
        self._extrusion_requested = True
        result = self.session.run_sync(self.session.extruder.print_steps(
            steps=steps, speed=speed, reverse=reverse, enqueue=False), timeout_s=timeout_s)
        if not result.get("ok", False) or result.get("metrics", {}).get("accepted_steps") != steps:
            operation = "Retract" if reverse else "Compensation"
            raise RuntimeError(f"{operation} failed: {result.get('error') or 'step count not confirmed'}")
        self._stop_extruder()

    def _z_hop(self, next_start, *, eef_link, frame_id, z_hop_mm,
               vel_scale, accel_scale, timeout_s):
        if self._extrusion_requested:
            raise RuntimeError('Cannot Z-hop while extruder OFF is unconfirmed')
        current = self.session.run_sync(self.session.camera.get_pose(
            eef=eef_link, base_frame=frame_id, use_tf=True, enqueue=False), timeout_s=timeout_s)
        if not current.get('ok', False) or current.get('pose') is None:
            raise RuntimeError('Z-hop requires current EEF pose from TF')
        lift = deepcopy(current['pose'])
        cross = deepcopy(next_start)
        height = max(lift.pose.position.z, cross.pose.position.z) + z_hop_mm * 0.001
        lift.pose.position.z = cross.pose.position.z = height
        for pose in (lift, cross):
            result = self.session.run_sync(self.session.motion.goto(
                pose=pose, eef=eef_link, motion='LIN', vel_scale=vel_scale,
                accel_scale=accel_scale, exec=True, enqueue=False), timeout_s=timeout_s)
            if not result.get('ok', False):
                raise RuntimeError(f"Z-hop travel failed: {result.get('error', 'unknown')}")

    def _request_extruder_off(self):
        req = UpdatePrintConfig.Request()
        req.set_extrude = True
        req.extrude_on = False
        return self._extruder_stop_client.call_async(req)

    def _stop_extruder(self):
        """Stop independently of motion queue and cooperative pause state."""
        if not self._extruder_stop_client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("Extruder OFF service unavailable")
        done = threading.Event()
        future = self._request_extruder_off()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(5.0):
            raise TimeoutError("Extruder OFF response timed out")
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError(f"Extruder OFF failed: {getattr(response, 'message', 'no response')}")
        self._extrusion_requested = False

    def _plan_virtual_polyline(
        self,
        *,
        poses,
        start_joints: JointState,
        eef_link: str,
        frame_id: str,
        target_speed_mm_s: float,
        pilz_max_trans_vel_m_s: float,
        seed_accel_scale: float,
        blend_radius: float,
        speed_tolerance: float,
        require_convergence: bool,
        tcp_speed_warn_fraction: float,
        timeout_s,
    ) -> dict:
        """Preview a complete polyline starting at P0 without moving the robot."""
        if not poses:
            return {"ok": False, "error": "virtual preview has no remaining targets"}
        if not self._virtual_seq_client.wait_for_service(timeout_sec=2.0):
            return {"ok": False, "error": "virtual Pilz sequence service unavailable"}

        req = PlanPilzSequenceVirtual.Request()
        req.group_name = "ur_arm"
        req.frame_id = frame_id
        req.eef_link = eef_link
        req.start_joints = start_joints
        req.targets = [pose.pose for pose in poses]
        req.blend_radii = [float(blend_radius)] * len(poses)
        req.blend_radii[-1] = 0.0
        req.velocity_scale = float(target_speed_mm_s) * 1e-3 / float(pilz_max_trans_vel_m_s)
        req.accel_scale = float(seed_accel_scale)
        req.tcp_speed_threshold_m_s = (
            float(target_speed_mm_s) * float(tcp_speed_warn_fraction) * 1e-3
            if tcp_speed_warn_fraction > 0.0 else 0.0
        )
        req.target_tcp_speed_m_s = 0.0
        req.retime_min_dt_s = 0.001
        req.tcp_sample_spacing_m = 0.0

        finished = threading.Event()
        future = self._virtual_seq_client.call_async(req)
        future.add_done_callback(lambda _: finished.set())
        if not finished.wait(120.0 if timeout_s is None else float(timeout_s)):
            return {"ok": False, "error": "virtual sequence planning timeout"}
        try:
            response = future.result()
        except Exception as exc:
            return {"ok": False, "error": f"virtual sequence call failed: {exc}"}
        if response is None or not response.success:
            return {
                "ok": False,
                "error": str(getattr(response, "message", "no virtual planning response")),
            }

        jt = response.trajectory
        metrics = {
            "points": len(jt.points),
            "duration_s": self.session.motion._trajectory_duration_s(jt),
            "interior_zero_velocity_points": self.session.motion._interior_zero_velocity_points(jt),
            "tcp_path_length_m": float(response.tcp_path_length_m),
            "tcp_speed_min_mm_s": 1000.0 * float(response.tcp_speed_min_m_s),
            "tcp_speed_mean_mm_s": 1000.0 * float(response.tcp_speed_mean_m_s),
            "tcp_speed_max_mm_s": 1000.0 * float(response.tcp_speed_max_m_s),
            "tcp_speed_sample_count": int(response.tcp_speed_sample_count),
            "tcp_speed_low_sample_count": int(response.tcp_speed_low_sample_count),
            "tcp_speed_retimed": bool(response.tcp_speed_retimed),
            "tcp_speed_retime_fallback": bool(response.tcp_speed_retime_fallback),
            "target_speed_mm_s": float(target_speed_mm_s),
            "native_vel_scale": float(req.velocity_scale),
            "mode": "SEQ_VIRTUAL" if len(poses) > 1 else "LIN_VIRTUAL",
        }

        samples = metrics["tcp_speed_sample_count"]
        max_speed = metrics["tcp_speed_max_mm_s"]
        mean_speed = metrics["tcp_speed_mean_mm_s"]
        upper = target_speed_mm_s * (1.0 + max(0.0, speed_tolerance))
        lower = target_speed_mm_s * (1.0 - max(0.0, speed_tolerance))
        if samples <= 0:
            return {"ok": False, "error": "virtual preview has no FK speed samples", "metrics": metrics}
        if max_speed > upper:
            return {
                "ok": False,
                "error": f"TCP max speed {max_speed:.3f}mm/s exceeds {upper:.3f}mm/s",
                "metrics": metrics,
            }
        if mean_speed < lower:
            msg = (
                f"TCP mean speed {mean_speed:.3f}mm/s below {lower:.3f}mm/s "
                "(includes start/end ramps)"
            )
            if require_convergence:
                return {"ok": False, "error": msg, "metrics": metrics}
            self.get_logger().warn(f"[polyline_motion] {msg}")
        return {"ok": True, "metrics": metrics}

    def _plan_polyline_sequence(
        self,
        *,
        poses,
        polyline_index: int,
        eef_link: str,
        seed_vel_scale: float,
        seed_accel_scale: float,
        blend_radius: float,
        target_speed_mm_s: float,
        retime_constant_tcp_speed: bool,
        speed_control_mode: str,
        pilz_max_trans_vel_m_s: float,
        retime_min_dt_s: float,
        tcp_sample_spacing_m: float,
        speed_tolerance: float,
        max_iterations: int,
        require_convergence: bool,
        frame_id: str,
        tcp_speed_warn_fraction: float,
        timeout_s,
    ) -> dict:
        log = self.get_logger()
        tcp_speed_threshold_m_s = 0.0
        if float(target_speed_mm_s) > 0.0 and float(tcp_speed_warn_fraction) > 0.0:
            tcp_speed_threshold_m_s = float(target_speed_mm_s) * float(tcp_speed_warn_fraction) * 1e-3

        if speed_control_mode == "pilz_native":
            native_vel_scale = float(target_speed_mm_s) * 1e-3 / float(pilz_max_trans_vel_m_s)
            plan_res = self.session.run_sync(
                self.session.motion.plan_sequence(
                    poses,
                    eef=eef_link,
                    vel_scale=native_vel_scale,
                    accel_scale=float(seed_accel_scale),
                    blend_radius=float(blend_radius),
                    frame_id=frame_id,
                    tcp_speed_threshold_m_s=tcp_speed_threshold_m_s,
                    enqueue=False,
                ),
                timeout_s=timeout_s,
            )
            if not plan_res.get("ok", False):
                return plan_res

            metrics = dict(plan_res.get("metrics", {}))
            metrics["target_speed_mm_s"] = float(target_speed_mm_s)
            metrics["native_vel_scale"] = native_vel_scale
            metrics["speed_control_mode"] = "pilz_native"
            plan_res["metrics"] = metrics
            samples = int(metrics.get("tcp_speed_sample_count", 0))
            max_speed = float(metrics.get("tcp_speed_max_mm_s", 0.0))
            mean_speed = float(metrics.get("tcp_speed_mean_mm_s", 0.0))
            upper = float(target_speed_mm_s) * (1.0 + max(0.0, float(speed_tolerance)))
            lower = float(target_speed_mm_s) * (1.0 - max(0.0, float(speed_tolerance)))
            if samples <= 0:
                return {
                    "ok": False,
                    "error": "native Pilz speed validation unavailable (no FK speed samples)",
                    "metrics": metrics,
                }
            # Never execute a plan which exceeds the requested TCP speed tolerance.
            if max_speed > upper:
                return {
                    "ok": False,
                    "error": f"Pilz TCP max speed {max_speed:.3f}mm/s exceeds {upper:.3f}mm/s",
                    "metrics": metrics,
                }
            # Mean speed includes start/end ramps; require_convergence is opt-in.
            if mean_speed < lower:
                message = (
                    f"Pilz TCP mean speed {mean_speed:.3f}mm/s below "
                    f"{lower:.3f}mm/s (includes ramps and orientation changes)"
                )
                if require_convergence:
                    return {"ok": False, "error": message, "metrics": metrics}
                log.warn(f"[polyline_motion] {message}")
            log.info(
                f"[polyline_motion] Native Pilz v={native_vel_scale:.6f} from "
                f"target={target_speed_mm_s:.3f}mm/s, "
                f"configured_max={pilz_max_trans_vel_m_s:.3f}m/s"
            )
            return plan_res

        if float(target_speed_mm_s) <= 0.0 or bool(retime_constant_tcp_speed):
            return self.session.run_sync(
                self.session.motion.plan_sequence(
                    poses,
                    eef=eef_link,
                    vel_scale=float(seed_vel_scale),
                    accel_scale=float(seed_accel_scale),
                    blend_radius=float(blend_radius),
                    frame_id=frame_id,
                    tcp_speed_threshold_m_s=tcp_speed_threshold_m_s,
                    target_tcp_speed_m_s=(
                        float(target_speed_mm_s) * 1e-3 if bool(retime_constant_tcp_speed) else 0.0
                    ),
                    retime_min_dt_s=float(retime_min_dt_s),
                    tcp_sample_spacing_m=float(tcp_sample_spacing_m),
                    enqueue=False,
                ),
                timeout_s=timeout_s,
            )

        distance_m = self._polyline_length_m(poses)
        if distance_m <= 1e-9:
            return {"ok": False, "error": "polyline distance is zero"}

        target_duration_s = distance_m / (float(target_speed_mm_s) * 1e-3)
        vel = self._clamp(float(seed_vel_scale), 0.001, 1.0)
        accel = self._clamp(float(seed_accel_scale), 0.001, 1.0)
        tolerance = max(0.0, float(speed_tolerance))
        max_iter = max(1, int(max_iterations))

        best = None
        best_jt = None
        converged = False
        limit_reached = False

        for attempt_i in range(max_iter):
            plan_res = self.session.run_sync(
                self.session.motion.plan_sequence(
                    poses,
                    eef=eef_link,
                    vel_scale=vel,
                    accel_scale=accel,
                    blend_radius=float(blend_radius),
                    frame_id=frame_id,
                    tcp_speed_threshold_m_s=tcp_speed_threshold_m_s,
                    enqueue=False,
                ),
                timeout_s=timeout_s,
            )
            if not plan_res.get("ok", False):
                return plan_res

            metrics = dict(plan_res.get("metrics", {}))
            planned_duration_s = float(metrics.get("duration_s", 0.0))
            duration_error_s = planned_duration_s - target_duration_s
            relative_error = abs(duration_error_s) / target_duration_s if target_duration_s > 1e-9 else 0.0
            actual_speed_mm_s = distance_m / max(planned_duration_s, 1e-9) * 1000.0
            metrics.update(
                {
                    "distance_m": distance_m,
                    "target_duration_s": target_duration_s,
                    "duration_error_s": duration_error_s,
                    "relative_error": relative_error,
                    "target_speed_mm_s": float(target_speed_mm_s),
                    "actual_speed_mm_s": actual_speed_mm_s,
                    "vel_scale": vel,
                    "accel_scale": accel,
                    "attempts": attempt_i + 1,
                }
            )
            plan_res["metrics"] = metrics

            log.info(
                f"[polyline_motion] Speed tune polyline={polyline_index} attempt={attempt_i + 1}/{max_iter}: "
                f"target={float(target_speed_mm_s):.3f}mm/s actual={actual_speed_mm_s:.3f}mm/s "
                f"distance={distance_m:.4f}m target_duration={target_duration_s:.3f}s "
                f"planned_duration={planned_duration_s:.3f}s rel_error={relative_error:.3f} "
                f"v={vel:.5f} a={accel:.5f}"
            )

            if best is None or abs(duration_error_s) < abs(float(best["metrics"]["duration_error_s"])):
                best = plan_res
                best_jt = getattr(self.session.motion, "_planned_jt", None)

            if relative_error <= tolerance:
                converged = True
                best = plan_res
                best_jt = getattr(self.session.motion, "_planned_jt", None)
                break

            if planned_duration_s <= 1e-9:
                break

            ratio = planned_duration_s / target_duration_s
            next_vel = self._clamp(vel * ratio, 0.001, 1.0)
            next_accel = self._clamp(accel * ratio, 0.001, 1.0)
            if abs(next_vel - vel) < 1e-9 and abs(next_accel - accel) < 1e-9:
                limit_reached = True
                break
            vel = next_vel
            accel = next_accel

        if best is None:
            return {"ok": False, "error": "sequence speed tuning produced no valid plan"}

        best["metrics"]["converged"] = bool(converged)
        best["metrics"]["limit_reached"] = bool(limit_reached)
        if best_jt is not None:
            setattr(self.session.motion, "_planned_jt", best_jt)
            setattr(self.session.motion, "_planned_meta", best["metrics"])

        if require_convergence and not converged:
            return {
                "ok": False,
                "error": (
                    f"could not converge to {float(target_speed_mm_s):.3f}mm/s "
                    f"within {100.0 * tolerance:.1f}%"
                ),
                "metrics": best["metrics"],
            }

        if not converged:
            log.warn(
                f"[polyline_motion] Speed tune did not converge for polyline={polyline_index}; "
                "using best available Pilz sequence plan."
            )
        return best

    @staticmethod
    def _polyline_length_m(poses) -> float:
        total = 0.0
        for a, b in zip(poses, poses[1:]):
            dx = float(b.pose.position.x) - float(a.pose.position.x)
            dy = float(b.pose.position.y) - float(a.pose.position.y)
            dz = float(b.pose.position.z) - float(a.pose.position.z)
            total += math.sqrt(dx * dx + dy * dy + dz * dz)
        return total

    @staticmethod
    def _clamp(value: float, lo: float, hi: float) -> float:
        return max(float(lo), min(float(hi), float(value)))


def _shutdown_polyline(node, executor, timeout_s=5.0):
    """Keep the executor alive until OFF and this node's motion stop resolve."""
    node.session.request_stop()
    off = None
    needs_off = (node.get_parameter('execute_motion').value
                 and node.get_parameter('print_polyline').value)
    confirmed_off = not needs_off
    if needs_off:
        try:
            if not node._extruder_stop_client.service_is_ready():
                raise RuntimeError('Extruder OFF service unavailable')
            off = node._request_extruder_off()
        except Exception as exc:
            node.get_logger().error(f'Extruder stop could not be requested: {exc}')
    deadline = time.monotonic() + timeout_s
    while rclpy.ok() and time.monotonic() < deadline:
        if (node.session.motion.motion_stopped and node.session.extruder.steps_stopped
                and (off is None or off.done()) and node._finished.is_set()):
            break
        executor.spin_once(timeout_sec=0.05)
    if off is not None and off.done():
        try:
            response = off.result()
            if response is None or not response.success:
                raise RuntimeError(getattr(response, 'message', 'no OFF response'))
            node._extrusion_requested = False
            confirmed_off = True
        except Exception as exc:
            node.get_logger().error(f'Extruder OFF could not be confirmed: {exc}')
    elif needs_off and off is not None:
        node.get_logger().error('Extruder OFF could not be confirmed before shutdown timeout')
    if not node.session.motion.motion_stopped:
        node.get_logger().error('Robot motion stop could not be confirmed before shutdown timeout')
    if not node.session.extruder.steps_stopped:
        node.get_logger().error('Extruder step-action stop could not be confirmed before shutdown timeout')
    return confirmed_off and node.session.motion.motion_stopped and node.session.extruder.steps_stopped


def main(args=None):
    # Default rclpy signal handlers close the context before cleanup can reply.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    interrupted = threading.Event()
    previous_handlers = {}
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        previous_handlers[signum] = signal.signal(signum, lambda *_: interrupted.set())
    node = None
    stop_ok = True
    executor = SingleThreadedExecutor()
    try:
        node = PolylineMotionSequenceNode()
        executor.add_node(node)
        while rclpy.ok() and not interrupted.is_set() and not node._finished.is_set():
            executor.spin_once(timeout_sec=0.05)
    finally:
        if node is not None and rclpy.ok():
            stop_ok = _shutdown_polyline(node, executor)
        if rclpy.ok():
            rclpy.shutdown()
        executor.shutdown()
        if node is not None:
            node._worker.join(timeout=1.0)
            node.destroy_node()
        for signum, previous in previous_handlers.items():
            signal.signal(signum, previous)
        if not stop_ok:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
