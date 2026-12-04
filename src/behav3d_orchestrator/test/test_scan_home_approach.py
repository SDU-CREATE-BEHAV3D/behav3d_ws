"""Exercise the configured scan approach with simulated motion and capture."""

from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from behav3d_utils import target_builder as tb

from behav3d_orchestrator.geometry_representation_scan_print_loop import (
    GeometryRepresentationScanPrintLoopNode,
)
from behav3d_orchestrator.src.scan_session import ScanSession
from test_bead_execution import Commands, pose


@pytest.fixture
def scan():
    node = object.__new__(GeometryRepresentationScanPrintLoopNode)
    node.get_logger = lambda: SimpleNamespace(info=lambda _: None, warn=lambda _: None)
    session = object.__new__(ScanSession)
    session.node = node
    session.motion = session.camera = session.util = Commands()
    node.scan_session = session
    home = tb.rotate_euler(pose(x=-1.0, y=0.1, z=0.8), (170., 10., 25.), degrees=True)
    commands = []

    def home_eef_pose(*, eef_link, frame_id, timeout_s):
        assert eef_link == "femto_color_optical_calib"
        assert frame_id == home.header.frame_id
        return home

    def dispatch(item, timeout_s=None):
        assert item.kind != "get_pose", "Scan must be independent of current camera orientation"
        commands.append(item)
        return {"ok": True}

    session.home_eef_pose = home_eef_pose
    session.run_sync = dispatch
    config = Path(__file__).resolve().parents[1] / "config/geometry_representation_scan_print_loop_config.yaml"
    cfg = yaml.safe_load(config.read_text())["geometry_representation_scan_print_loop"]["ros__parameters"]

    def run(scan_type, *, use_tf_orientation=True):
        return node._run_configured_scan(
            cfg=cfg, scan_type=scan_type, target=None, width=.4, height=.25,
            center_x=-.05, center_y=.83, center_z=-.05, z_off=.52, nx=2, ny=2,
            row_major=False, use_tf_orientation=use_tf_orientation, capture_folder="scan",
            timeout_s=2., frame_id="world", vel_scale=.12, accel_scale=.12, settle_s=0.,
        )

    return SimpleNamespace(session=session, run=run, home=home, commands=commands)


def test_grid_uses_home_orientation_at_the_adaptive_start_and_every_capture(scan):
    targets = scan.run("grid_sweep")
    first = targets[0].pose.position
    assert (first.x, first.y, first.z) == pytest.approx((-.25, .705, .47))
    for target in targets:
        assert target.pose.orientation == scan.home.pose.orientation
    movement = [command.kind for command in scan.commands if command.kind in ("plan", "exec", "capture")]
    assert movement == ["plan", "exec", "capture"] * len(targets)


@pytest.mark.parametrize("scan_type", ["grid_sweep", "half_cylinder", "half_cylinder_side_caps"])
def test_distinct_approach_moves_without_a_capture(scan, scan_type):
    targets = scan.run(scan_type, use_tf_orientation=False)
    planned = [command.payload["pose"] for command in scan.commands if command.kind == "plan"]
    assert planned[0].pose.position == targets[0].pose.position
    assert planned[0].pose.orientation == scan.home.pose.orientation
    assert planned[1:] == targets
    movement = [command.kind for command in scan.commands if command.kind in ("plan", "exec", "capture")]
    assert movement == ["plan", "exec"] + ["plan", "exec", "capture"] * len(targets)


@pytest.mark.parametrize("failure", ["plan", "exec"])
def test_failed_approach_stops_before_capture(scan, failure):
    dispatch = scan.session.run_sync

    def fail_approach(item, timeout_s=None):
        result = dispatch(item, timeout_s)
        return {"ok": False, "error": "test failure"} if item.kind == failure else result

    scan.session.run_sync = fail_approach
    with pytest.raises(RuntimeError, match="Scan approach .* failed: test failure"):
        scan.run("grid_sweep", use_tf_orientation=False)
    assert [item.kind for item in scan.commands].count("plan") == 1
    assert all(item.kind != "capture" for item in scan.commands)
