import copy
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from test_grid_evidence import bundle
from launch_ir_preview import prepare_parameters
class PreviewLauncherTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.path=Path(self.temp.name)/'grid.json';self.path.write_text('{}')
        self.evidence=bundle()
        self.loaded=patch('launch_ir_preview.load_verified_grid_evidence',return_value=self.evidence)
        self.loaded.start();self.addCleanup(self.loaded.stop)
    def test_recorded_mode_uses_sim_clock_and_explicit_scope(self):
        with patch('launch_ir_preview.subprocess.run') as query:
            p=prepare_parameters(self.path,'recorded_replay')
        query.assert_not_called();self.assertTrue(p['use_sim_time']);self.assertEqual(p['registration_scope'],'recorded_replay')
        self.assertTrue(all(type(v) is float for v in p['expected_intrinsics']))
    def test_live_requires_successful_same_device_sdk_query(self):
        with patch('launch_ir_preview.subprocess.run',return_value=subprocess.CompletedProcess([],0,'sdk','')) as query, \
             patch('launch_ir_preview.build_grid_evidence',return_value=self.evidence):
            p=prepare_parameters(self.path,'live','/test/sdk')
        query.assert_called_once();self.assertFalse(p['use_sim_time']);self.assertEqual(p['registration_scope'],'current_device_at_startup')
    def test_changed_device_cannot_be_labeled_live_verified(self):
        changed=copy.deepcopy(self.evidence);changed['current']['serial']='different'
        with patch('launch_ir_preview.subprocess.run',return_value=subprocess.CompletedProcess([],0,'sdk','')), \
             patch('launch_ir_preview.build_grid_evidence',return_value=changed):
            with self.assertRaises(ValueError):prepare_parameters(self.path,'live','/test/sdk')
    def test_sdk_failure_does_not_fall_back_to_recorded_evidence(self):
        with patch('launch_ir_preview.subprocess.run',side_effect=subprocess.TimeoutExpired('sdk',15)):
            with self.assertRaises(subprocess.TimeoutExpired):prepare_parameters(self.path,'live','/test/sdk')
if __name__=='__main__':unittest.main()

class SupervisorTests(unittest.TestCase):
    def test_ir_exit_keeps_baseline_join_running_until_it_exits(self):
        from unittest.mock import Mock,patch
        from launch_ir_preview import main
        join=Mock();join.poll.return_value=None;join.wait.return_value=0
        producer=Mock();producer.poll.return_value=1
        with patch('sys.argv',['launch','/fake/ir','/fake/grid','--mode','recorded_replay',
                               '--planner-candidates','--join-binary','/fake/join']), \
             patch('launch_ir_preview.prepare_parameters',return_value={}), \
             patch('launch_ir_preview.Path.is_file',return_value=True), \
             patch('launch_ir_preview.subprocess.Popen',side_effect=[join,producer]):
            with self.assertRaises(SystemExit) as result:main()
        self.assertEqual(result.exception.code,0)
        self.assertEqual(join.wait.call_args_list[0].args,())
        producer.terminate.assert_not_called()
