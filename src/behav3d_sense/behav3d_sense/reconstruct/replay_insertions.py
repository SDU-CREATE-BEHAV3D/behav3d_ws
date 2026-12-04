"""Replay IAARC insertion segmentation from reconstructed Behav3D scans."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import re

import numpy as np
import yaml


_NUMBER = r"([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)"
_TRIPLE = r"\s*" + r"\s*,\s*".join([_NUMBER] * 3) + r"\s*"
_PLANE = re.compile(rf"\s*O\({_TRIPLE}\)\s*Z\({_TRIPLE}\)\s*")
_CYCLE = re.compile(r"cycle_(\d{4,})")


def _plane_origin(entry: dict) -> tuple[float, float, float]:
    if not isinstance(entry, dict):
        raise ValueError("An archived deposition target must be a mapping")
    match = _PLANE.fullmatch(str(entry.get("plane", "")))
    if match is None:
        raise ValueError("Expected an archived target plane 'O(x,y,z) Z(i,j,k)'")
    x, y, z = (float(value) for value in match.groups()[:3])
    return x, y, z


def load_expected_segments(
    path: Path,
    *,
    target_yaw_deg: float,
    target_position_scale: float,
) -> np.ndarray:
    """Undo the target export transform and return Nx2x3 segments in scan metres."""
    if not math.isfinite(target_yaw_deg):
        raise ValueError("The target export yaw must be finite")
    if not math.isfinite(target_position_scale) or target_position_scale <= 0.0:
        raise ValueError("The target export scale must be finite and positive")

    document = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(document, dict) or ("segments" in document) == ("targets" in document):
        raise ValueError("The target YAML must contain exactly one of 'segments' or 'targets'")

    key = "segments" if "segments" in document else "targets"
    entries = document[key]
    if not isinstance(entries, list):
        raise ValueError(f"'{key}' must be a list")

    segments = []
    for entry in entries:
        if key == "targets":
            origin = _plane_origin(entry)
            segments.append((origin, origin))
        elif isinstance(entry, dict) and "start" in entry and "end" in entry:
            segments.append((_plane_origin(entry["start"]), _plane_origin(entry["end"])))
        else:
            raise ValueError("An archived segment must contain start and end planes")

    origins = np.asarray(segments, dtype=np.float64).reshape(-1, 2, 3) / target_position_scale
    if not np.all(np.isfinite(origins)):
        raise ValueError("Archived target positions must be finite")

    yaw = math.radians(target_yaw_deg)
    cosine, sine = math.cos(yaw), math.sin(yaw)
    export_rotation = np.array([[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]])
    return origins @ export_rotation


def _has_mesh_colors(path: Path) -> bool:
    from .insertion import _read_mesh

    try:
        return _read_mesh(path).has_vertex_colors()
    except ValueError:
        return False


def _cycle_meshes(run_dir: Path) -> list[tuple[int, Path, Path]]:
    cycle_root = run_dir / "field_loop"
    if not cycle_root.is_dir():
        cycle_root = run_dir

    cycles = []
    seen = set()
    for folder in cycle_root.iterdir():
        match = _CYCLE.fullmatch(folder.name)
        if match is None or not folder.is_dir():
            continue
        number = int(match.group(1))
        if number in seen:
            raise ValueError(f"Multiple archive folders for cycle {number}")
        seen.add(number)
        reconstruction = folder / "scan" / "reconstruct"
        ply = reconstruction / "tsdf_surface_mesh.ply"
        stl = reconstruction / "tsdf_surface_mesh.stl"
        if ply.is_file() and (not stl.is_file() or _has_mesh_colors(ply)):
            cycles.append((number, folder, ply))
        elif stl.is_file():
            cycles.append((number, folder, stl))
    return sorted(cycles)


def _cycle_settings(folder: Path) -> dict:
    config_dir = folder / "config"
    configs = sorted([*config_dir.glob("*.yaml"), *config_dir.glob("*.yml")])
    if not configs:
        return {}
    if len(configs) != 1:
        raise ValueError(f"Ambiguous runtime settings in {config_dir}")

    document = yaml.safe_load(configs[0].read_text(encoding="utf-8"))
    if not isinstance(document, dict):
        raise ValueError(f"Invalid runtime settings in {configs[0]}")
    matches = [
        value["ros__parameters"]
        for value in document.values()
        if isinstance(value, dict) and isinstance(value.get("ros__parameters"), dict)
    ]
    if len(matches) != 1:
        raise ValueError(f"Expected a single ROS parameter mapping in {configs[0]}")
    return matches[0]


def _incoming_deposition(
    folder: Path,
    args: argparse.Namespace,
    padding_m: float,
) -> tuple[np.ndarray, float, Path]:
    from .insertion import expected_deposition_radius_m

    targets = folder / "candidates" / "targets.yaml"
    if not targets.is_file():
        raise ValueError(f"No archived deposition targets in {folder.name}")
    settings = {}
    if None in (args.target_yaw_deg, args.target_position_scale, args.expected_radius_m):
        settings = _cycle_settings(folder)
    yaw = args.target_yaw_deg
    if yaw is None:
        archived_yaw = settings.get("oriented_base_to_world_yaw_deg")
        if archived_yaw is None or abs(float(archived_yaw)) < 1e-12:
            # A zero request can use the fields node's configured default yaw.
            raise ValueError("The effective export yaw is unknown. Use --target-yaw-deg if known")
        yaw = float(archived_yaw)
    scale = args.target_position_scale
    if scale is None:
        archived_scale = settings.get("candidate_target_position_scale")
        if archived_scale is None or float(archived_scale) != 1000.0:
            raise ValueError(
                "The export scale is missing or differs from robot YAML millimetres. "
                "Use --target-position-scale if known"
            )
        scale = 1000.0

    radius = args.expected_radius_m
    if radius is None:
        width_mode = settings.get("candidate_width_mode", "fixed")
        if width_mode not in ("fixed", "field"):
            raise ValueError(f"Unexpected bead width mode: {width_mode}")
        width_key = "candidate_bead_width_max_mm" if width_mode == "field" else "candidate_bead_width_mm"
        width = settings.get(width_key)
        height = settings.get("candidate_bead_height_mm")
        if width is None or height is None:
            raise ValueError("The bead envelope is unknown. Use --expected-radius-m if known")
        radius = expected_deposition_radius_m(float(width), float(height), padding_m)
    return load_expected_segments(targets, target_yaw_deg=yaw, target_position_scale=scale), radius, targets


def _new_output(path: Path, source: Path | None = None) -> Path:
    output = path.expanduser().resolve()
    if source is not None and output.is_relative_to(source.resolve()):
        raise ValueError("Use a replay output directory outside the source run")
    output.mkdir(parents=True, exist_ok=False)
    return output


def _record(folder: Path, mesh: Path, result: dict, **metadata) -> dict:
    return {
        "scan_mesh_path": str(mesh),
        "report_path": f"{folder.name}/insertion.json",
        "status": result["status"],
        "insertion_detected": result["insertion_detected"],
        "orientation_update_active": result["orientation_update_active"],
        "active_insert_ids": result["active_insert_ids"],
        **metadata,
    }


def _replay_pair(tracker, args: argparse.Namespace) -> tuple[Path, list[dict]]:
    previous = args.previous.expanduser().resolve(strict=True)
    current = args.current.expanduser().resolve(strict=True)
    if previous == current or not previous.is_file() or not current.is_file():
        raise ValueError("Provide two distinct reconstructed mesh files")

    targets = None
    if args.no_deposition:
        segments = np.empty((0, 2, 3))
    else:
        targets = args.targets_yaml.expanduser().resolve(strict=True)
        segments = load_expected_segments(
            targets,
            target_yaw_deg=180.0 if args.target_yaw_deg is None else args.target_yaw_deg,
            target_position_scale=1000.0 if args.target_position_scale is None else args.target_position_scale,
        )

    output = _new_output(args.output_dir)
    before_dir, after_dir = output / "previous", output / "current"
    baseline = tracker.observe(previous, expected_segments_m=None, frame_id=args.frame_id, output_dir=before_dir)
    result = tracker.observe(
        current,
        expected_segments_m=segments,
        expected_radius_m=args.expected_radius_m,
        frame_id=args.frame_id,
        output_dir=after_dir,
    )
    return output, [
        _record(before_dir, previous, baseline),
        _record(after_dir, current, result, targets_yaml_path=str(targets) if targets else None),
    ]


def _replay_run(tracker, args: argparse.Namespace, *, padding_m: float) -> tuple[Path, list[dict]]:
    run = args.run_dir.expanduser().resolve(strict=True)
    cycles = _cycle_meshes(run)
    if not cycles:
        raise ValueError(f"No reconstructed field-loop scans found in {run}")

    original_run = run.parent if run.name == "field_loop" else run
    output = _new_output(args.output_dir, original_run)
    records = []
    previous_cycle = None
    for number, folder, mesh in cycles:
        segments, radius, targets = None, None, None
        interval_note = None
        if previous_cycle is not None:
            previous_number, previous_folder = previous_cycle
            if previous_number + 1 != number:
                interval_note = "Non-consecutive archived scans"
            else:
                try:
                    segments, radius, targets = _incoming_deposition(previous_folder, args, padding_m)
                except (OSError, ValueError, TypeError, yaml.YAMLError) as exc:
                    interval_note = str(exc)

        cycle_output = output / folder.name
        result = tracker.observe(
            mesh,
            expected_segments_m=segments,
            expected_radius_m=radius,
            frame_id=args.frame_id,
            output_dir=cycle_output,
        )
        records.append(
            _record(
                cycle_output,
                mesh,
                result,
                cycle=number,
                targets_yaml_path=str(targets) if targets else None,
                interval_note=interval_note,
            )
        )
        previous_cycle = number, folder
    return output, records


def _positive(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise argparse.ArgumentTypeError("Expected a finite positive number")
    return number


def main(argv: list[str] | None = None, *, tracker_factory=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="mode", required=True)
    pair = subparsers.add_parser("pair", help="compare two explicit reconstructed scan meshes")
    pair.add_argument("previous", type=Path)
    pair.add_argument("current", type=Path)
    evidence = pair.add_mutually_exclusive_group(required=True)
    evidence.add_argument("--no-deposition", action="store_true", help="confirm no beads between these scans")
    evidence.add_argument("--targets-yaml", type=Path, help="archived targets issued between the two scans")

    run = subparsers.add_parser("run", help="replay reconstructed scans throughout a saved field-loop run")
    run.add_argument("run_dir", type=Path, help="capture session or its field_loop directory")

    for command in (pair, run):
        command.add_argument("--output-dir", type=Path, required=True, help="new results directory")
        command.add_argument("--frame-id", default="ur20_base_link", help="frame of the reconstructed meshes")
        command.add_argument("--target-yaw-deg", type=float, help="override archived target export yaw")
        command.add_argument("--target-position-scale", type=_positive, help="override archived target units per metre")
        command.add_argument("--expected-radius-m", type=_positive, help="override the expected bead envelope radius")

    args = parser.parse_args(argv)
    from .insertion import InsertionTracker
    from .insertion_geometry import InsertionConfig

    try:
        config = InsertionConfig()
        tracker = InsertionTracker(config=config) if tracker_factory is None else tracker_factory(config)
        config = tracker.config
        if args.mode == "pair":
            output, records = _replay_pair(tracker, args)
        else:
            output, records = _replay_run(tracker, args, padding_m=config.change_distance_m)
        report = output / "replay.json"
        report.write_text(json.dumps({"mode": args.mode, "scans": records}, indent=2) + "\n", encoding="utf-8")
    except (OSError, ValueError, yaml.YAMLError) as exc:
        parser.exit(2, f"{parser.prog}: {exc}\n")
    print(report)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
