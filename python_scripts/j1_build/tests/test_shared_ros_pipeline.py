"""Exercise real ROS adapter code with transport stubs; ROS is not installed here."""
import ast
from dataclasses import replace
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch, Mock

import numpy as np
import open3d as o3d
import yaml

APP = Path(os.environ.get('BEHAV3D_TEST_APP', Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(APP))
from workbench.app import paths
ROOT, _ = paths()
REPO = Path(os.environ.get('BEHAV3D_TEST_REPO', ROOT.parent / 'j1_build_publish' if (ROOT / 'scalar_field').is_dir() else ROOT))
sys.path.insert(0, str(REPO / 'src/behav3d_py'))
from workbench.config import InputOptions, Parameters
from workbench.session import Session
from lib_scalar.extruder_collision import rotation_from_z_axis
from lib_scalar.tool_geometry import ToolGeometry


class Logger:
    def __init__(self): self.messages = []
    def info(self, message): self.messages.append(message)
    warn = error = info


class TransportNode:
    def __init__(self, *args):
        self.parameters, self.logger = {}, Logger()
    def declare_parameter(self, name, value): self.parameters[name] = value
    def get_parameter(self, name): return SimpleNamespace(value=self.parameters[name])
    def get_logger(self): return self.logger
    def get_name(self): return getattr(self, 'name', 'geometry_representation_scan_print_loop')
    def create_service(self, *args): return args
    def create_subscription(self, *args): return args


def adapter_class():
    stubs = {}
    for name in ('rclpy', 'rclpy.node', 'rclpy.qos', 'std_msgs', 'std_msgs.msg', 'behav3d_interfaces', 'behav3d_interfaces.srv',
                 'behav3d_sense', 'behav3d_sense.reconstruct', 'behav3d_sense.reconstruct.service_utils'):
        stubs[name] = ModuleType(name)
    stubs['rclpy.node'].Node = TransportNode
    stubs['std_msgs.msg'].String = SimpleNamespace
    stubs['rclpy.qos'].QoSProfile = lambda **kwargs: SimpleNamespace(**kwargs)
    stubs['rclpy.qos'].DurabilityPolicy = SimpleNamespace(TRANSIENT_LOCAL=1)
    stubs['rclpy.qos'].ReliabilityPolicy = SimpleNamespace(RELIABLE=1)
    trigger_path = REPO / 'src/behav3d_sense/behav3d_sense/orientation_trigger.py'
    trigger_spec = importlib.util.spec_from_file_location('behav3d_sense.orientation_trigger', trigger_path)
    trigger_module = importlib.util.module_from_spec(trigger_spec)
    trigger_spec.loader.exec_module(trigger_module)
    stubs['behav3d_sense.orientation_trigger'] = trigger_module
    service = type('Service', (), dict(Request=SimpleNamespace, Response=SimpleNamespace))
    stubs['behav3d_interfaces.srv'].GeneratePrintCandidates = service
    stubs['behav3d_interfaces.srv'].InitFieldFromScan = service
    utility = stubs['behav3d_sense.reconstruct.service_utils']
    utility.get_captures_root = lambda: Path.cwd()
    utility.resolve_session_path = lambda path, latest, root: Path(path)
    path = REPO / 'src/behav3d_sense/behav3d_sense/fields_node.py'
    with patch.dict(sys.modules, stubs):
        spec = importlib.util.spec_from_file_location('behav3d_sense.fields_node', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    if module._SCALAR_IMPORT_ERROR is not None:
        raise module._SCALAR_IMPORT_ERROR
    return module.FieldsNode


def sequence_class():
    """Compile the actual config methods without importing ROS transport packages."""
    path = REPO / 'src/behav3d_orchestrator/behav3d_orchestrator/geometry_representation_scan_print_loop.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    body = [ast.ImportFrom(module='__future__', names=[ast.alias(name='annotations')], level=0)]
    body += [item for item in tree.body if isinstance(item, ast.Assign)]
    original = next(item for item in tree.body if isinstance(item, ast.ClassDef))
    methods = [item for item in original.body if isinstance(item, ast.FunctionDef)
               and (item.name.startswith(('_cfg_', '_as_')) or item.name in {
                   '_parse_runtime_state', '_set_fields_node_candidate_params', '_require', '_optional_timeout',
                   '_run_reconstruction_for_scan',
                   '_resolve_run_session_token', '_extract_runtime_param_map'})]
    original.body = methods
    original.bases = [ast.Name(id='TransportNode', ctx=ast.Load())]
    body.append(original)
    records = []
    def remote(node, **kwargs):
        records.append({p.name: p.value for p in kwargs['params']})
        return kwargs['remote_node_name']
    namespace = dict(Path=Path, np=np, SimpleNamespace=SimpleNamespace, TransportNode=TransportNode,
        Parameter=lambda name, value: SimpleNamespace(name=name, value=value), set_remote_parameters=remote)
    exec(compile(ast.fix_missing_locations(ast.Module(body=body, type_ignores=[])), str(path), 'exec'), namespace)
    return namespace[original.name], records


def request(session, field, scan, mode, cycle=1):
    return SimpleNamespace(use_latest=False, session_path=str(session), field_state_path=str(field), scan_mesh_paths=[str(scan)],
        output_dir=str(session / f'field_loop/cycle_{cycle:04d}'), candidate_mode=mode, beads_per_step=8,
        bead_separation_mm=35., bead_height_mm=20., walk_distance_mm=12., walk_step_mm=1., walk_max_steps=32,
        walk_start_fraction=.25, orient_with_tangent=True, tangent_sign=1., clamp_to_cone=True, cone_max_tilt_deg=30.,
        base_to_world_yaw_deg=0., target_zx=0., target_zy=0., target_zz=1., target_position_scale=1000.)


class SharedRosPipelineTests(unittest.TestCase):
    def test_sequence_configs_reload_all_generation_settings_and_reject_tangent(self):
        sequence, calls = sequence_class()
        node = sequence()
        directory = REPO / 'src/behav3d_orchestrator/config'
        for filename in ('geometry_representation_scan_print_loop_config.yaml',
                         'geometry_representation_fault_scan_print_loop_config.yaml',
                         'geometry_representation_periodic_fault_scan_print_loop_config.yaml'):
            node.name = filename.removesuffix('_config.yaml')
            config = node._extract_runtime_param_map(yaml.safe_load((directory / filename).read_text()))
            self.assertNotIn('candidate_bead_separation_mm', config)
            rt = node._parse_runtime_state(config, Path('capture-session'))
            self.assertEqual(rt.candidate_source_separation_mm, 35.)
            self.assertEqual(rt.candidate_endpoint_separation_mm, 20.)
            self.assertTrue(config['candidate_orientation_boundary_seeds'])
            self.assertEqual(config['candidate_orientation_boundary_seed_value'], -.25)
            self.assertTrue(rt.candidate_orientation_boundary_seeds)
            self.assertEqual(rt.candidate_orientation_boundary_seed_value, -.25)
            previous_config = dict(config)
            previous_config.pop('candidate_orientation_boundary_seeds')
            previous_config.pop('candidate_orientation_boundary_seed_value')
            previous_runtime = node._parse_runtime_state(previous_config, Path('capture-session'))
            self.assertTrue(previous_runtime.candidate_orientation_boundary_seeds)
            self.assertEqual(previous_runtime.candidate_orientation_boundary_seed_value, -.25)
            for invalid in (float('nan'), float('inf'), -float('inf')):
                with self.assertRaisesRegex(ValueError, 'expected finite float'):
                    node._parse_runtime_state(dict(config, candidate_orientation_boundary_seed_value=invalid), Path('capture-session'))
            old_config = dict(config, candidate_bead_separation_mm=17.)
            old_config.pop('candidate_source_separation_mm')
            old_config.pop('candidate_endpoint_separation_mm')
            old_runtime = node._parse_runtime_state(old_config, Path('capture-session'))
            self.assertEqual(old_runtime.candidate_source_separation_mm, 17.)
            self.assertEqual(old_runtime.candidate_endpoint_separation_mm, 17.)
            self.assertEqual(rt.candidate_source_spacing_mm, 3.)
            self.assertEqual(rt.candidate_segment_start_offset_mm, 10.)
            self.assertEqual(rt.oriented_cone_max_tilt_deg, config['oriented_cone_max_tilt_deg'])
            changed = dict(config, candidate_mode='contour_heat_lift', candidate_orientation_update_id=3,
                candidate_orientation_smoothing=12, candidate_orientation_auto_update=True,
                candidate_orientation_boundary_seeds=False, candidate_orientation_boundary_seed_value=-.75,
                candidate_orientation_automatic_trigger=False,
                candidate_source_spacing_mm=2., candidate_source_separation_mm=40., candidate_endpoint_separation_mm=15.,
                collision_angle_step_deg=2.5, collision_max_angle_deg=20., collision_retry_neighbors=True,
                collision_neighbors_per_side=4, oriented_clamp_to_cone=False, oriented_base_to_world_yaw_deg=0.)
            rt = node._parse_runtime_state(changed, Path('capture-session'))
            node._set_fields_node_candidate_params(rt)
            sent = calls[-1]
            for key in ('candidate_source_spacing_mm', 'candidate_source_separation_mm', 'candidate_endpoint_separation_mm',
                        'candidate_orientation_update_id', 'candidate_orientation_smoothing', 'candidate_orientation_auto_update',
                        'candidate_orientation_automatic_trigger',
                        'candidate_orientation_boundary_seeds', 'candidate_orientation_boundary_seed_value',
                        'collision_angle_step_deg', 'collision_max_angle_deg', 'collision_neighbors_per_side'):
                self.assertEqual(sent[key], changed[key])
            self.assertFalse(sent['clamp_to_cone_default'])
            self.assertEqual(sent['target_base_to_world_yaw_deg'], 0.)
            with self.assertRaises(ValueError):
                node._parse_runtime_state(dict(config, candidate_mode='contour_tangent_lift'), Path('capture-session'))

    def test_ros_adapter_matches_desktop_sampling_orientation_and_manual_update(self):
        FieldsNode = adapter_class()
        inp = InputOptions()
        with tempfile.TemporaryDirectory(dir=ROOT / 'workbench/.cache') as folder:
            folder = Path(folder)
            mesh = o3d.io.read_triangle_mesh(str(ROOT / inp.scan_mesh))
            mesh.scale(.001, center=(0, 0, 0))
            scan = folder / 'scan.ply'
            self.assertTrue(o3d.io.write_triangle_mesh(str(scan), mesh))
            field = ROOT / inp.field_state
            node = FieldsNode()
            node.parameters.update(target_base_to_world_yaw_deg=0., candidate_bead_width_mm=42.,
                candidate_source_spacing_mm=3., candidate_source_separation_mm=35., candidate_endpoint_separation_mm=20.,
                candidate_orientation_heat_t=25., candidate_orientation_smoothing=8,
                use_collision=True, collision_threshold_mm=.5, collision_max_angle_deg=15., collision_retry_neighbors=True)
            xacro = REPO / 'src/custom_workcell/ur20_workcell/urdf/workcell_macro.xacro'
            node.parameters['collision_extruder_mesh_path'] = str(xacro.parent.parent / 'meshes/ram_extruder_v2_simplified.dae')
            desktop = Session(data_root=ROOT, output_root=folder, field_path=field, original_path=ROOT / inp.original_field_state,
                scan_path=scan, scan_scale=1., scan_yaw=0.)
            batches = []
            pipeline_type = type(node._target_pipeline)
            generate = pipeline_type.generate
            def capture(pipeline, *args, **kwargs):
                result = generate(pipeline, *args, **kwargs)
                batches.append(result)
                return result
            for mode in ('gradient_lift', 'gradient_walk', 'contour_heat_lift'):
                req = request(folder, field, scan, mode)
                with patch.object(pipeline_type, 'generate', capture):
                    response = node._handle_generate_print_candidates(req, SimpleNamespace())
                self.assertTrue(response.success, response.message)
                preview = desktop.prepare(Parameters(mode=mode, count=8, source_separation_mm=35, endpoint_separation_mm=20,
                    clamp_to_cone=True, cone_deg=30, orientation_heat_t=25, orientation_smoothing=8, orient_with_tangent=True,
                    orientation_boundary_seeds=True, orientation_boundary_seed_value=-.25,
                    collision_enabled=True, collision_clearance_mm=.5, collision_max_angle_deg=15,
                    collision_retry_neighbors=True, collision_xacro_path=str(xacro)))
                for key in ('start_points', 'end_points', 'start_z_dirs', 'end_z_dirs'):
                    np.testing.assert_array_equal(getattr(batches[-1].targets, key), getattr(preview.targets, key))
                np.testing.assert_array_equal(batches[-1].sources, preview.sources)
                np.testing.assert_array_equal(batches[-1].bead_widths_m, preview.bead_widths_m)
                data = json.loads((Path(response.cycle_output_dir) / 'generation.json').read_text())
                self.assertEqual(data['inputs']['batch_accounting'], preview.rules['batch_accounting'])
                # The adapter's retained sources are selected from the 3 mm resampling pool.
                stage = node._target_pipeline
                self.assertEqual(response.candidate_count, preview.targets.count)
                if mode == 'contour_heat_lift':
                    np.testing.assert_array_equal(stage.held_orientation.vectors, preview.orientation_field.vectors)
                    np.testing.assert_array_equal(stage.held_orientation.heat, preview.orientation_field.heat)
                    self.assertTrue(data['settings']['orientation_boundary_seeds'])
                    self.assertEqual(data['settings']['orientation_boundary_seed_value'], -.25)
                    info = data['inputs']['orientation']
                    self.assertEqual(info['calculation'], 'vector_heat_initial_temperature_v1')
                    self.assertEqual(info['initial_occupied_temperature'], 1.)
                    self.assertEqual(info['initial_other_temperature'], 0.)
                    self.assertEqual(info['vector_direction'], 'negative_temperature_gradient')
                    self.assertGreater(info['boundary_seed_count'], 0)
                    self.assertGreater(np.nanmin(stage.held_orientation.heat), -.25)
            held = node._target_pipeline.held_orientation
            node.parameters.update(candidate_orientation_smoothing=1,
                candidate_orientation_boundary_seeds=False, candidate_orientation_boundary_seed_value=-.75)
            req = request(folder, field, scan, 'contour_heat_lift', cycle=2)
            response = node._handle_generate_print_candidates(req, SimpleNamespace())
            self.assertTrue(response.success, response.message)
            self.assertIs(node._target_pipeline.held_orientation, held)
            node.parameters['candidate_orientation_update_id'] = 1
            response = node._handle_generate_print_candidates(req, SimpleNamespace())
            self.assertTrue(response.success, response.message)
            self.assertIsNot(node._target_pipeline.held_orientation, held)
            self.assertFalse(node._target_pipeline.held_orientation_metadata['boundary_seeds_enabled'])
            self.assertEqual(node._target_pipeline.held_orientation_metadata['boundary_seed_value'], -.75)
            held = node._target_pipeline.held_orientation
            node.parameters.update(candidate_orientation_auto_update=True,
                candidate_orientation_boundary_seeds=True, candidate_orientation_boundary_seed_value=-.5)
            response = node._handle_generate_print_candidates(request(folder, field, scan, 'contour_heat_lift', cycle=3), SimpleNamespace())
            self.assertTrue(response.success, response.message)
            self.assertIsNot(node._target_pipeline.held_orientation, held)
            self.assertTrue(node._target_pipeline.held_orientation_metadata['boundary_seeds_enabled'])
            self.assertEqual(node._target_pipeline.held_orientation_metadata['boundary_seed_value'], -.5)
            req = request(folder, field, scan, 'contour_tangent_lift')
            rejected = node._handle_generate_print_candidates(req, SimpleNamespace())
            self.assertFalse(rejected.success)

    def test_orient_field_dots_export_endpoint_axes_with_40_degree_cone_and_yaw(self):
        import re
        FieldsNode = adapter_class()
        inp = InputOptions()
        with tempfile.TemporaryDirectory(dir=ROOT / 'workbench/.cache') as folder:
            folder = Path(folder)
            mesh = o3d.io.read_triangle_mesh(str(ROOT / inp.scan_mesh))
            mesh.scale(.001, center=(0, 0, 0))
            scan = folder / 'scan.ply'
            self.assertTrue(o3d.io.write_triangle_mesh(str(scan), mesh))
            node = FieldsNode()
            node.parameters.update(target_output_mode='dots', candidate_orientation_heat_t=25.)
            req = request(folder, ROOT / inp.field_state, scan, 'contour_heat_lift')
            req.cone_max_tilt_deg, req.base_to_world_yaw_deg = 40., 180.
            # Orient-field mode supplies orientation even when the legacy toggle is false.
            req.orient_with_tangent = False
            captured = []
            pipeline_type = type(node._target_pipeline)
            generate = pipeline_type.generate
            def capture(pipeline, *args, **kwargs):
                result = generate(pipeline, *args, **kwargs)
                captured.append(result)
                return result
            with patch.object(pipeline_type, 'generate', capture):
                response = node._handle_generate_print_candidates(req, SimpleNamespace())
            self.assertTrue(response.success, response.message)
            batch = captured[0]
            self.assertGreater(batch.targets.count, 0)
            self.assertTrue(np.all(batch.targets.end_z_dirs[:, 2] >= np.cos(np.deg2rad(40.)) - 1e-10))
            np.testing.assert_allclose(batch.targets.end_points - batch.sources,
                .02 * batch.targets.end_z_dirs, atol=1e-12)
            content = yaml.safe_load(Path(response.targets_yaml_path).read_text(encoding='utf-8'))
            self.assertNotIn('segments', content)
            self.assertEqual(len(content['targets']), batch.targets.count)
            yaw = np.diag([-1., -1., 1.])
            for item, endpoint, axis in zip(content['targets'], batch.targets.end_points, batch.targets.end_z_dirs):
                values = np.asarray([float(value) for value in re.findall(r'-?\d+(?:\.\d+)?', item['plane'])])
                np.testing.assert_allclose(values[:3], yaw @ endpoint * 1000., atol=.0051)
                np.testing.assert_allclose(values[3:], yaw @ axis, atol=.0051)

    def test_tool_pose_frame_matches_existing_ros_yaw_and_registered_tcp(self):
        xacro = REPO / 'src/custom_workcell/ur20_workcell/urdf/workcell_macro.xacro'
        from scipy.spatial.transform import Rotation
        for yaw in (0., 180., 45.):
            tool = ToolGeometry.load(xacro, pose_frame_yaw_deg=yaw)
            endpoint, axis = np.array([.1, .2, .3]), np.array([.1, .3, .9])
            frame = np.eye(4)
            frame[:3, :3] = Rotation.from_euler('z', yaw, degrees=True).as_matrix()
            tcp = np.eye(4)
            tcp[:3, :3] = rotation_from_z_axis(frame[:3, :3] @ axis)
            tcp[:3, 3] = frame[:3, :3] @ endpoint
            expected = np.linalg.inv(frame) @ tcp @ tool.target_from_model
            np.testing.assert_allclose(tool.world_transform(endpoint, axis), expected, atol=1e-14)

    def test_insertion_trigger_updates_only_matching_new_scans_and_holds_on_false(self):
        FieldsNode = adapter_class()
        inp = InputOptions()
        with tempfile.TemporaryDirectory(dir=ROOT / 'workbench/.cache') as folder:
            folder = Path(folder)
            mesh = o3d.io.read_triangle_mesh(str(ROOT / inp.scan_mesh))
            mesh.scale(.001, center=(0, 0, 0))
            node = FieldsNode()
            node.parameters.update(candidate_orientation_automatic_trigger=True,
                candidate_orientation_auto_update=True, candidate_orientation_heat_t=25.,
                target_base_to_world_yaw_deg=0.)
            self.assertEqual(node._insertion_subscription[1], '/behav3d/insertion/state')
            self.assertEqual(node._insertion_subscription[3].durability, 1)
            def cycle(index, active=None, persisted=False):
                scan = folder / f'scan_{index}' / 'surface.ply'
                scan.parent.mkdir(exist_ok=True)
                o3d.io.write_triangle_mesh(str(scan), mesh)
                if active is not None:
                    state = dict(scan_mesh=str(scan.resolve()), orientation_update_active=active,
                                 coordinate_units='m', frame_id='ur20_base_link')
                    if persisted:
                        report = scan.parent / 'insertion/insertion.json'
                        report.parent.mkdir()
                        report.write_text(json.dumps(state), encoding='utf-8')
                    else:
                        node._handle_insertion_state(SimpleNamespace(data=json.dumps(state)))
                return request(folder, ROOT / inp.field_state, scan, 'contour_heat_lift', cycle=index)
            def generate(req):
                result = node._handle_generate_print_candidates(req, SimpleNamespace())
                self.assertTrue(result.success, result.message)
                return node._target_pipeline.held_orientation
            initial = generate(cycle(16, False))
            self.assertIs(generate(cycle(17)), initial)  # No stale state from scan 16.
            req18 = cycle(18, True)
            at18 = generate(req18)
            self.assertIsNot(at18, initial)
            self.assertIs(generate(req18), at18)  # Same-scan preview/retry is not another update.
            self.assertIs(generate(cycle(19, False)), at18)
            req20 = cycle(20, True, persisted=True)  # Report covers service/topic callback ordering.
            at20 = generate(req20)
            self.assertIsNot(at20, at18)
            self.assertIs(generate(req20), at20)
            at21 = generate(cycle(21, True))  # True on consecutive scans keeps updating.
            self.assertIsNot(at21, at20)
            node.parameters.update(candidate_orientation_automatic_trigger=False,
                                   candidate_orientation_auto_update=False)
            req22 = cycle(22, True)
            self.assertIs(generate(req22), at21)
            node.parameters['candidate_orientation_update_id'] = 1
            manual = generate(req22)
            self.assertIsNot(manual, at21)
            node.parameters['candidate_orientation_automatic_trigger'] = True
            req23 = cycle(23, True)
            req23.candidate_mode = 'gradient_lift'
            self.assertIs(generate(req23), manual)  # Other candidate modes ignore the flag.

    def test_geometry_reconstruction_records_insertion_after_mesh_is_ready(self):
        import inspect
        sequence, _ = sequence_class()
        node = sequence()
        config_path = REPO / 'src/behav3d_orchestrator/config/geometry_representation_scan_print_loop_config.yaml'
        cfg = node._extract_runtime_param_map(yaml.safe_load(config_path.read_text(encoding='utf-8')))
        rt = node._parse_runtime_state(cfg, Path('capture-session'))
        self.assertTrue(rt.insertion_detection_enabled)
        node.scan_session = SimpleNamespace(run_reconstruction_for_scan=Mock(return_value={
            'ok': True, 'mesh_path': '/session/scan/reconstruct/surface.ply', 'rgb_ply_path': ''}))
        node._record_insertion = Mock()
        node._insertion_tracker = None
        kwargs = {name: getattr(rt, name) for name in inspect.signature(node._run_reconstruction_for_scan).parameters
                  if hasattr(rt, name)}
        kwargs.update(session_path='session', scan_folder='scan', insertion_enabled=True,
            insertion_frame_id='ur20_base_link', wait_reconstruction_outputs=False,
            insertion_expected_paths_m=np.array([[[0., 0., 0.], [0., 0., .01]]]),
            insertion_bead_width_mm=40., insertion_bead_height_mm=20., insertion_baseline_path='previous.ply')
        node._run_reconstruction_for_scan(**kwargs)
        self.assertTrue(node.scan_session.run_reconstruction_for_scan.call_args.kwargs['wait_reconstruction_outputs'])
        self.assertEqual(node._record_insertion.call_args.args[0], '/session/scan/reconstruct/surface.ply')
        self.assertEqual(node._record_insertion.call_args.kwargs['baseline_path'], 'previous.ply')
        self.assertEqual(node._record_insertion.call_args.kwargs['frame_id'], 'ur20_base_link')
        node.scan_session.run_reconstruction_for_scan.return_value = {'ok': False, 'error': 'missing scan'}
        node._record_insertion.reset_mock()
        with self.assertRaises(RuntimeError):
            node._run_reconstruction_for_scan(**kwargs)
        node._record_insertion.assert_not_called()

    def test_ros_segment_start_offset_and_width_volume_export_are_preserved(self):
        FieldsNode = adapter_class()
        from lib_scalar.print_targets import offset_line_target_starts
        from lib_scalar.bead_profile import rounded_cylinder_volume_mm3
        inp = InputOptions()
        with tempfile.TemporaryDirectory(dir=ROOT / 'workbench/.cache') as folder:
            folder = Path(folder)
            mesh = o3d.io.read_triangle_mesh(str(ROOT / inp.scan_mesh))
            mesh.scale(.001, center=(0, 0, 0))
            scan = folder / 'scan.ply'
            o3d.io.write_triangle_mesh(str(scan), mesh)
            node = FieldsNode()
            node.parameters.update(target_base_to_world_yaw_deg=0., target_output_mode='segments',
                candidate_width_mode='field', candidate_width_field_path=str(ROOT / 'mesh/fields/width_field_inverse_heat_centered_30.npz'),
                candidate_bead_width_min_mm=20., candidate_bead_width_max_mm=29., candidate_volume_factor=.9)
            batches = []
            pipeline_type = type(node._target_pipeline)
            generate = pipeline_type.generate
            def capture(pipeline, *args, **kwargs):
                batch = generate(pipeline, *args, **kwargs)
                batches.append(batch)
                return batch
            field = ROOT / inp.original_field_state
            with patch.object(pipeline_type, 'generate', capture):
                first = node._handle_generate_print_candidates(request(folder, field, scan, 'gradient_lift'), SimpleNamespace())
                self.assertTrue(first.success, first.message)
                node.parameters['candidate_segment_start_offset_mm'] = 10.
                second = node._handle_generate_print_candidates(request(folder, field, scan, 'gradient_lift', cycle=2), SimpleNamespace())
                self.assertTrue(second.success, second.message)
            expected = offset_line_target_starts(batches[0].targets, .01)
            np.testing.assert_array_equal(batches[1].targets.end_points, expected.end_points)
            np.testing.assert_array_equal(batches[1].targets.start_points, expected.start_points)
            content = yaml.safe_load(Path(second.targets_yaml_path).read_text())
            volumes = [item['volume_mm3'] for item in content['segments']]
            expected_volumes = rounded_cylinder_volume_mm3(batches[1].bead_widths_m * 1000, 20.) * .9
            np.testing.assert_allclose(volumes, expected_volumes, atol=1e-6)
            settings = json.loads((Path(second.cycle_output_dir) / 'generation.json').read_text())['settings']
            self.assertEqual(settings['width_max_mm'], 29.)
            self.assertEqual(settings['segment_start_offset_mm'], 10.)

    def test_shared_library_keeps_python_310_syntax_and_no_application_imports(self):
        lib = ROOT / 'scalar_field/lib_scalar' if (ROOT / 'scalar_field').is_dir() else ROOT / 'src/behav3d_py/behav3d_py/scalar_field/lib_scalar'
        for name in ('target_pipeline.py', 'target_settings.py', 'contour_orientation.py', 'heat_orientation.py',
                     'collision.py', 'collision_neighbors.py', 'tool_geometry.py', 'batch_diagnostics.py'):
            tree = ast.parse((lib / name).read_text(encoding='utf-8'), feature_version=(3, 10))
            for item in ast.walk(tree):
                modules = ([item.module or ''] if isinstance(item, ast.ImportFrom) else
                           [alias.name for alias in item.names] if isinstance(item, ast.Import) else [])
                self.assertFalse(any(value.startswith(('workbench', 'dds', 'PySide6', 'rclpy')) for value in modules), name)


if __name__ == '__main__':
    unittest.main()
