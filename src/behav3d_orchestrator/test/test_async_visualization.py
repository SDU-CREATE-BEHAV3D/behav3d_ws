"""Visualization never gates reconstruction completion or print commands."""
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
from rclpy.task import Future

from behav3d_commands.sense_commands.camera_commands import CameraCommands
from behav3d_orchestrator.src.scan_session import ScanSession


@pytest.mark.parametrize('available', [False, True])
def test_display_request_does_not_wait_for_service_or_reply(available):
    camera = object.__new__(CameraCommands)
    log = Mock()
    camera._node = NS(get_logger=lambda: log)
    reply = Future()
    camera._world_mesh_cli = Mock()
    camera._world_mesh_cli.service_is_ready.return_value = available
    camera._world_mesh_cli.call_async.return_value = reply
    result = camera.request_world_mesh_display(session_path='/capture', mesh_path='/full.ply')
    assert result['ok'] == available
    camera._world_mesh_cli.wait_for_service.assert_not_called()
    assert not reply.done()
    if available:
        req = camera._world_mesh_cli.call_async.call_args.args[0]
        assert req.mesh_path == '/full.ply' and not req.use_latest
        reply.set_result(NS(success=False, message='display failed later'))
        log.warn.assert_called_once()


@pytest.mark.parametrize('display_failure', [False, True])
def test_reconstruction_waits_for_outputs_but_not_visualization(display_failure):
    session = object.__new__(ScanSession)
    session.node = NS(get_logger=lambda: Mock())
    camera = Mock()
    camera.reconstruct_color_to_depth.return_value = 'align'
    camera.reconstruct_tsdf_cropped.return_value = 'tsdf'
    if display_failure:
        camera.request_world_mesh_display.side_effect = RuntimeError('RViz absent')
    else:
        camera.request_world_mesh_display.return_value = {'ok': True, 'stage': 'display_requested'}
    session.camera = camera
    session.run_sync = Mock(side_effect=[
        {'ok': True, 'metrics': {'output_path': '/aligned'}},
        {'ok': True, 'metrics': {'mesh_path': '/complete-mesh.ply', 'rgb_ply_path': '/rgb.ply'}},
    ])
    session.wait_for_fresh_alignment_output = Mock()
    session.wait_for_fresh_file_output = Mock()
    result = session.run_reconstruction_for_scan(scan_folder='scan', session_path='/capture')
    assert result['ok'] and result['mesh_path'] == '/complete-mesh.ply'
    assert session.run_sync.call_count == 2  # Only reconstruction enters the command queue.
    session.wait_for_fresh_alignment_output.assert_called_once()
    session.wait_for_fresh_file_output.assert_called_once()
    camera.update_world_mesh.assert_not_called()
    camera.request_world_mesh_display.assert_called_once()
    assert result['world_mesh']['ok'] != display_failure


def test_failed_reconstruction_still_stops_before_requesting_display():
    session = object.__new__(ScanSession)
    session.node = NS(get_logger=lambda: Mock())
    session.camera = Mock()
    session.run_sync = Mock(side_effect=[{'ok': True, 'metrics': {}},
                                        {'ok': False, 'error': 'TSDF failed'}])
    result = session.run_reconstruction_for_scan(scan_folder='scan', session_path='/capture')
    assert not result['ok'] and result['stage'] == 'tsdf'
    session.camera.request_world_mesh_display.assert_not_called()
