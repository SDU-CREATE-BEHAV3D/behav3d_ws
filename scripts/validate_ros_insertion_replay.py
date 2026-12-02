"""Validate archived insertion replay over ROS 2 with an independent subscriber."""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import open3d as o3d
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from behav3d_sense.reconstruct.ros_insertion import EVENT_TOPIC


def _positive_number(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("Expected a finite positive number")
    return number


def _absolute_path(value: str) -> Path:
    path = Path(value)
    if not path.is_absolute():
        raise ValueError(f"Expected an absolute path in the ROS event, got {value!r}")
    return path.resolve(strict=True)


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def _replay_process(node, args: argparse.Namespace, output: Path) -> float:
    command = [
        sys.executable, "-m", "behav3d_sense.reconstruct.ros_replay_insertions",
        "run", str(args.run_dir), "--output-dir", str(output / "replay"),
        "--frame-id", args.frame_id,
    ]
    if args.target_position_scale is not None:
        command.extend(["--target-position-scale", str(args.target_position_scale)])

    env = {**os.environ, "PYTHONUNBUFFERED": "1"}
    started = time.monotonic()
    with (output / "ros-replay.log").open("w", encoding="utf-8") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=env)
        try:
            while process.poll() is None:
                remaining = args.timeout - (time.monotonic() - started)
                if remaining <= 0.0:
                    raise RuntimeError(f"ROS replay timed out after {args.timeout:g} seconds")
                rclpy.spin_once(node, timeout_sec=min(remaining, 0.1))
            elapsed = time.monotonic() - started
            if process.returncode != 0:
                raise RuntimeError(f"ROS replay exited {process.returncode}. See ros-replay.log.")

            # The replay publisher waits for ROS delivery acknowledgements before
            # exiting. Allow time for the subscriber to dispatch queued callbacks.
            until = time.monotonic() + 0.5
            while (remaining := until - time.monotonic()) > 0.0:
                rclpy.spin_once(node, timeout_sec=min(0.05, remaining))
            return elapsed
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


def _validate_outputs(
    replay: Path,
    events: list[dict],
    expected_cycles: list[int],
    expected_scan_count: int | None,
    frame_id: str,
) -> dict:
    replay = replay.resolve(strict=True)
    run = json.loads((replay / "replay.json").read_text(encoding="utf-8"))
    _require(run.get("mode") == "run", "Expected an archived run replay")
    scans = run["scans"]
    scan_cycles = [entry["cycle"] for entry in scans]
    _require(scan_cycles and scan_cycles == sorted(set(scan_cycles)),
             "Replay has no scans, duplicate scans, or out-of-order scans")
    if expected_scan_count is not None:
        _require(len(scans) == expected_scan_count,
                 f"Expected {expected_scan_count} scan reports, found {len(scans)}")

    event_cycles = [int(Path(event["report_path"]).parent.name.removeprefix("cycle_")) for event in events]
    _require(len(set(event_cycles)) == len(event_cycles), f"Duplicate ROS flags {event_cycles}")
    _require(event_cycles == expected_cycles,
             f"ROS flags {event_cycles} differ from expected cycles {expected_cycles}")
    flagged_cycles = [scan["cycle"] for scan in scans if scan["insertion_detected"]]
    _require(flagged_cycles == expected_cycles,
             f"Replay flags {flagged_cycles} differ from expected cycles {expected_cycles}")

    event_by_cycle = dict(zip(event_cycles, events))
    mesh_stats = {}
    for scan in scans:
        cycle = scan["cycle"]
        detail_path = (replay / scan["report_path"]).resolve(strict=True)
        _require(detail_path.is_relative_to(replay)
                 and detail_path.parent.name == f"cycle_{cycle:04d}"
                 and detail_path.name == "insertion.json",
                 f"Unexpected per-cycle report location for cycle {cycle}")
        report = json.loads(detail_path.read_text(encoding="utf-8"))
        flagged = cycle in event_by_cycle
        _require(report["insertion_detected"] is flagged
                 and scan["insertion_detected"] is flagged
                 and report["status"] == scan["status"]
                 and (report["status"] == "insertion_detected") is flagged,
                 f"Flag and status disagree for cycle {cycle}")
        _require(report["frame_id"] == frame_id and report["coordinate_units"] == "m",
                 f"Unexpected archived frame or units for cycle {cycle}")
        _require(report["scan_mesh"] == scan["scan_mesh_path"],
                 f"Scan source differs from replay index for cycle {cycle}")

        names = {path.name for path in detail_path.parent.glob("*.ply")}
        if not flagged:
            _require(report["clay_mesh"] is None and report["insert_mesh"] is None and not names,
                     f"Cycle {cycle} exported meshes without an insertion event")
            continue

        event = event_by_cycle[cycle]
        _require(_absolute_path(event["report_path"]) == detail_path
                 and _absolute_path(event["scan_mesh"]) == _absolute_path(report["scan_mesh"])
                 and event["frame_id"] == frame_id and event["coordinate_units"] == "m",
                 f"ROS flag metadata disagrees with archive for cycle {cycle}")
        _require(names == {"clay.ply", "insert.ply"}, f"Wrong set of mesh files for cycle {cycle}")
        counts = {}
        for key in ("clay_mesh", "insert_mesh"):
            filename = key.removesuffix("_mesh") + ".ply"
            path = detail_path.parent / filename
            _require(report[key] == filename and _absolute_path(event[key]) == path,
                     f"ROS and archived {key} paths disagree for cycle {cycle}")
            mesh = o3d.io.read_triangle_mesh(str(path))
            _require(mesh.has_triangles(), f"Empty {key} for cycle {cycle}")
            counts[key] = len(mesh.triangles)
        mesh_stats[str(cycle)] = counts
    return {"scan_count": len(scans), "flagged_cycles": flagged_cycles, "mesh_triangles": mesh_stats}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path, help="archived capture or its field_loop directory")
    parser.add_argument("--output-dir", type=Path, required=True, help="new validation results directory")
    parser.add_argument("--expected-cycles", type=int, nargs="*", required=True,
                        help="independently labelled insertion cycles, or no values for a control")
    parser.add_argument("--expected-scan-count", type=int)
    parser.add_argument("--target-position-scale", type=_positive_number)
    parser.add_argument("--frame-id", default="ur20_base_link")
    parser.add_argument("--timeout", type=_positive_number, default=240.0)
    args = parser.parse_args(argv)
    expected = sorted(set(args.expected_cycles))
    if len(expected) != len(args.expected_cycles) or any(cycle < 0 for cycle in expected):
        parser.error("Expected cycles must be unique nonnegative integers")
    if args.expected_scan_count is not None and args.expected_scan_count <= 0:
        parser.error("Expected scan count must be positive")

    args.run_dir = args.run_dir.expanduser().resolve(strict=True)
    output = args.output_dir.expanduser().resolve()
    source = args.run_dir.parent if args.run_dir.name == "field_loop" else args.run_dir
    if output.is_relative_to(source):
        parser.error("Use a validation output directory outside the source archive")
    output.mkdir(parents=True, exist_ok=False)
    events = []
    errors = []

    def receive(message: String) -> None:
        try:
            event = json.loads(message.data)
            _require(isinstance(event, dict) and event["insertion_detected"] is True
                     and event["status"] == "insertion_detected", "Received a non-insertion ROS event")
            events.append(event)
            for key in ("report_path", "clay_mesh", "insert_mesh"):
                path = _absolute_path(event[key])
                _require(path.is_relative_to(output / "replay") and path.is_file()
                         and path.stat().st_size > 0,
                         f"Event arrived before a valid {key} appeared inside the replay output")
        except (OSError, ValueError, TypeError, KeyError) as exc:
            errors.append(str(exc))

    rclpy.init(args=[])
    node = rclpy.create_node("iaarc_insertion_validation_subscriber")
    results = {"passed": False, "topic": EVENT_TOPIC, "expected_cycles": expected, "received_events": events}
    try:
        qos = QoSProfile(
            depth=max(10, args.expected_scan_count or 0, len(expected)),
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
        )
        subscription = node.create_subscription(String, EVENT_TOPIC, receive, qos)
        results["ros_replay_wall_seconds"] = _replay_process(node, args, output)
        results.update(_validate_outputs(output / "replay", events, expected,
                                         args.expected_scan_count, args.frame_id))
        node.destroy_subscription(subscription)
        results["passed"] = not errors
    except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
        errors.append(str(exc))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        results["errors"] = errors
        report_path = output / "validation.json"
        report_path.write_text(json.dumps(results, indent=2, allow_nan=False) + "\n", encoding="utf-8")

    print(report_path)
    for error in errors:
        print(error, file=sys.stderr)
    return 0 if results["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
