"""Offline CTVI geometry and strictly read-only Gazebo query regressions."""
import copy
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools/auto_tuning'))
import corridor_audit as corridor

REPO = Path(__file__).resolve().parents[1]


class CorridorTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.config = self.root / 'config'
        shutil.copytree(REPO / 'config/auto_tuning/plant_candidate', self.config / 'plant_candidate')
        self.share = self.root / 'share'
        shutil.copytree(REPO / 'src/gps_truck_nav/truck_bringup/models/ctvi', self.share / 'models/ctvi')
        self.builtins = self.root / 'builtins'
        for name, content in (
            ('ground_plane', '<sdf><model name="ground_plane"><static>true</static><link name="link"><collision name="floor"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision></link></model></sdf>'),
            ('sun', '<sdf><light name="sun" type="directional"/></sdf>')):
            folder = self.builtins / name
            folder.mkdir(parents=True)
            (folder / 'model.sdf').write_text(content)
            (folder / 'model.config').write_text('<model><sdf version="1.6">model.sdf</sdf></model>')
        self.paths = [self.share / 'models', self.builtins, self.config / 'plant_candidate/models']
        self.session = self.root / 'session'
        self.session.mkdir()
        self.model = self.config / 'plant_candidate/models/arocs_truck_candidate/model.sdf'
        self.world = self.config / 'plant_candidate/worlds/ctvi_plant_candidate.world'
        shutil.copyfile(self.world, self.session / 'observation_world.world')
        self.manifest = {'run_id': 'a' * 32, 'image_id': 'sha256:' + 'b' * 64,
                         'source': {'commit': 'c' * 40}, 'mode': 'prepare', 'fault_drill': 'none',
                         'model_sha256': corridor.sha(self.model)}
        self.heartbeat = {'run_id': self.manifest['run_id'], 'mode': 'prepare', 'ready': True,
                          'monotonic_s': time.monotonic(), 'adapter': {
                              'publisher_created': False, 'observations_ready': True}}
        self.write_state()
        self.runner = Mock(side_effect=self.pose_result)

    def write_state(self):
        for name, value in (('manifest', self.manifest), ('guard_heartbeat', self.heartbeat)):
            (self.session / (name + '.json')).write_text(json.dumps(value))

    def pose_result(self, args, **kwargs):
        pose = ('8.416977 9.692661 0 0 0 -1.10656050818' if args[-2] == 'arocs_truck' else '0 0 0 0 0 0')
        return SimpleNamespace(returncode=0, stdout=pose + '\n', stderr='')

    def audit(self, live=True):
        return corridor.audit(self.config, self.share, self.paths,
                              session=self.session if live else None, runner=self.runner)

    def test_exact_world_heading_footprint_margin_and_guard_disk(self):
        report = self.audit()
        self.assertEqual(report['status'], 'CORRIDOR_CLEAR')
        self.assertAlmostEqual(report['longitudinal_positive_world_xy'][0], .447739628777)
        self.assertAlmostEqual(report['longitudinal_positive_world_xy'][1], -.894163980947)
        self.assertEqual(report['footprint_length_width_m'], [9.605, 3.478])
        self.assertAlmostEqual(report['guard_disk_radius_m'], 19.4846238131)
        self.assertEqual(report['truck_collision_bounds']['count'], 20)
        self.assertEqual(report['coplanar_support_collisions'], 2)
        self.assertFalse(report['motion_authorized'])
        self.assertEqual(report['runtime']['run_id'], self.manifest['run_id'])
        self.assertEqual(self.runner.call_count, 3)

    def test_repo_without_external_models_cannot_claim_clear(self):
        self.paths.remove(self.builtins)
        report = self.audit(False)
        self.assertEqual(report['status'], 'CORRIDOR_UNVERIFIED')
        self.assertTrue(any('ground_plane' in reason for reason in report['reasons']))
        self.assertEqual(report['environment'][0]['uri'], 'model://ctvi')
        self.runner.assert_not_called()

    def test_image_files_without_runtime_pose_remain_unverified(self):
        report = self.audit(False)
        self.assertEqual(report['static_status'], 'CORRIDOR_CLEAR')
        self.assertEqual(report['status'], 'CORRIDOR_UNVERIFIED')
        self.runner.assert_not_called()

    def test_collision_size_is_not_a_physical_edge_for_ode_plane(self):
        path = self.builtins / 'ground_plane/model.sdf'
        path.write_text(path.read_text().replace('100 100', '1 1'))
        report = self.audit()
        self.assertEqual(report['status'], 'CORRIDOR_CLEAR')
        self.assertEqual(report['environment'][0]['collisions'][0]['ode_collision_extent'], 'INFINITE_PLANE')

    def test_unknown_collision_and_heightmap_are_not_flat_floor(self):
        path = self.builtins / 'ground_plane/model.sdf'
        original = path.read_text()
        for shape in ('<box><size>1 1 1</size></box>', '<heightmap><size>700 700 72</size></heightmap>'):
            path.write_text(original.replace('<plane><normal>0 0 1</normal><size>100 100</size></plane>', shape))
            self.assertEqual(self.audit()['status'], 'CORRIDOR_UNVERIFIED')
        self.runner.assert_not_called()

    def test_nested_or_new_world_models_are_not_ignored(self):
        text = self.world.read_text().replace('</world>', '<model name="obstacle"/></world>')
        self.world.write_text(text)
        self.assertEqual(self.audit()['status'], 'CORRIDOR_UNVERIFIED')
        self.runner.assert_not_called()

    def test_runtime_edited_world_is_rejected(self):
        path = self.session / 'observation_world.world'
        path.write_text(path.read_text().replace('</world>', '<model name="obstacle"/></world>'))
        self.assertEqual(self.audit()['status'], 'CORRIDOR_UNVERIFIED')
        self.runner.assert_not_called()

    def test_source_mismatch_and_execute_mode_cannot_query(self):
        for key, value in (('model_sha256', 'wrong'), ('mode', 'execute'), ('fault_drill', 'adapter')):
            saved = self.manifest[key]
            self.manifest[key] = value
            self.write_state()
            self.assertEqual(self.audit()['status'], 'CORRIDOR_UNVERIFIED')
            self.manifest[key] = saved
        self.runner.assert_not_called()

    def test_publisher_stale_heartbeat_and_foreign_run_rejected(self):
        for mutate in (lambda h: h['adapter'].update(publisher_created=True),
                       lambda h: h.update(monotonic_s=time.monotonic() - 2),
                       lambda h: h.update(run_id='foreign'),
                       lambda h: h.update(ready=False)):
            saved = copy.deepcopy(self.heartbeat)
            mutate(self.heartbeat)
            self.write_state()
            self.assertEqual(self.audit()['status'], 'CORRIDOR_UNVERIFIED')
            self.heartbeat = saved
        self.runner.assert_not_called()

    def test_query_is_fixed_read_only_and_bounded(self):
        corridor.pose_snapshot('arocs_truck', runner=self.runner)
        args, kwargs = self.runner.call_args
        self.assertEqual(args[0], ['gz', 'model', '-w', 'default', '-m', 'arocs_truck', '-p'])
        self.assertEqual(kwargs['timeout'], 3)
        self.assertEqual(kwargs['env']['GAZEBO_MASTER_URI'], 'http://127.0.0.1:11345')

    def test_zero_exit_with_error_text_is_not_a_valid_pose(self):
        self.runner.side_effect = None
        self.runner.return_value = SimpleNamespace(returncode=0, stdout='Unable to get info on model', stderr='')
        self.assertEqual(self.audit()['status'], 'CORRIDOR_UNVERIFIED')

    def test_timeout_nonzero_exit_and_nonfinite_poses_rejected(self):
        for result in (subprocess.TimeoutExpired(['gz'], 3),
                       SimpleNamespace(returncode=1, stdout='0 0 0 0 0 0', stderr=''),
                       SimpleNamespace(returncode=0, stdout='nan 0 0 0 0 0', stderr='')):
            self.runner.side_effect = result if isinstance(result, Exception) else None
            self.runner.return_value = result
            self.assertEqual(self.audit()['status'], 'CORRIDOR_UNVERIFIED')

    def test_settled_height_roll_or_position_mismatch_rejected(self):
        for pose in ('8.416977 9.692661 .38 0 0 -1.10656',
                     '8.416977 9.692661 0 .2 0 -1.10656',
                     '18.416977 9.692661 0 0 0 -1.10656'):
            self.runner.side_effect = None
            self.runner.return_value = SimpleNamespace(returncode=0, stdout=pose, stderr='')
            self.assertEqual(self.audit()['status'], 'CORRIDOR_UNVERIFIED')

    def test_heartbeat_clock_is_sampled_after_reading_snapshot(self):
        self.heartbeat['monotonic_s'] = 100.9
        self.write_state()
        clock = [100.0]
        original = Path.read_text
        def read(path, *args, **kwargs):
            data = original(path, *args, **kwargs)
            if path.name == 'guard_heartbeat.json':
                clock[0] = 101.0
            return data
        with patch.object(Path, 'read_text', read), patch.object(corridor.time, 'monotonic', side_effect=lambda: clock[0]):
            self.assertEqual(corridor.check_live_prepare(self.session, corridor.sha(self.model))['run_id'], self.manifest['run_id'])

    def test_collision_projection_must_fit_inspection_margin(self):
        tree = ET.parse(self.model)
        tree.find('.//collision/pose').text = '50 0 0 0 0 0'
        tree.write(self.model)
        report = self.audit(False)
        self.assertEqual(report['status'], 'CORRIDOR_UNVERIFIED')
        self.assertIn('Truck collision envelope exceeds inspected footprint margin', report['reasons'])

    def test_unreviewed_home_model_cache_is_rejected(self):
        home = self.root / 'home'
        (home / '.gazebo/models/ground_plane').mkdir(parents=True)
        with patch.object(corridor.Path, 'home', return_value=home):
            report = self.audit(False)
        self.assertEqual(report['status'], 'CORRIDOR_UNVERIFIED')
        self.assertTrue(any('home-cache' in reason for reason in report['reasons']))

    def test_output_private_owned_new_file_and_no_overwrite(self):
        output = self.root / 'audit.json'
        with patch.object(corridor, 'audit', return_value={'status':'CORRIDOR_UNVERIFIED','reasons':[]}):
            self.assertEqual(corridor.main(['--repo', str(REPO), '--output', str(output)]), 2)
            self.assertEqual(output.stat().st_mode & 0o777, 0o600)
            self.assertEqual(output.stat().st_uid, output.parent.stat().st_uid)
            with self.assertRaises(FileExistsError):
                corridor.main(['--repo', str(REPO), '--output', str(output)])


if __name__ == '__main__':
    unittest.main()
