import importlib.util
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch, call

script = Path(__file__).parents[3] / 'tools/dm-import/fetch_dependencies.py'
spec = importlib.util.spec_from_file_location('fetch_dependencies', script)
dependencies = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dependencies)


class ImportDependenciesTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.entry = dict(url='https://example.invalid/repo.git', commit='a' * 40)
        self.stamp = self.root / 'lib/.commit'

    @patch('time.sleep')
    @patch('subprocess.run')
    def test_temporary_outage_retries_same_pin(self, run, sleep):
        run.side_effect = [None, subprocess.CalledProcessError(128, 'git fetch'), None, None]
        with patch('subprocess.check_output', return_value=self.entry['commit'] + '\n'), \
                patch.object(dependencies, 'remove_tree'):
            self.assertTrue(dependencies.fetch('lib', self.entry, self.root))
            self.assertFalse(dependencies.fetch('lib', self.entry, self.root))
        self.assertEqual(run.call_count, 4)
        self.assertEqual(run.call_args_list[1], run.call_args_list[2])
        self.assertEqual(run.call_args_list[1].args[0][-2:], [self.entry['url'], self.entry['commit']])
        sleep.assert_called_once_with(2)
        self.assertEqual(self.stamp.read_text().strip(), self.entry['commit'])

    @patch('time.sleep')
    @patch('subprocess.run')
    def test_outage_still_fails_without_stamp(self, run, sleep):
        run.side_effect = [None] + [subprocess.CalledProcessError(128, 'git fetch')] * 4
        with self.assertRaises(subprocess.CalledProcessError):
            dependencies.fetch('lib', self.entry, self.root)
        self.assertEqual(sleep.call_args_list, [call(2), call(4), call(8)])
        self.assertFalse(self.stamp.exists())
