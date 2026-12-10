import tempfile
import unittest
from pathlib import Path
from unittest import mock

from trader_env_probe import trader_env


def fake_proc(root, pid, argv, env):
    d = Path(root) / str(pid); d.mkdir()
    (d / 'cmdline').write_bytes(b'\0'.join(a.encode() for a in argv) + b'\0')
    (d / 'environ').write_bytes(b'\0'.join(f'{k}={v}'.encode() for k, v in env.items()) + b'\0')


class TraderEnvProbeTest(unittest.TestCase):
    def test_reads_trader_vars_of_event_runner_only(self):
        with tempfile.TemporaryDirectory() as root:
            fake_proc(root, 41, ['/usr/bin/python3', '/opt/x/lib/robot_navigation/event_runner', '--ros-args'],
                      dict(TRADER_EXIT_BY='180', TRADER_BLOCKED_CLOSE='0.1', PATH='/bin'))
            fake_proc(root, 42, ['/usr/bin/python3', 'other_node'], dict(TRADER_EXIT_BY='999'))
            (Path(root) / 'self').mkdir()
            with mock.patch.dict('os.environ', {'TRADER_EXIT_BY': '180'}, clear=False):
                r = trader_env(root)
        self.assertEqual(r['pids'], [41])
        self.assertEqual(r['env'], {'41': {'TRADER_EXIT_BY': '180', 'TRADER_BLOCKED_CLOSE': '0.1'}})
        self.assertEqual(r['harness'].get('TRADER_EXIT_BY'), '180')

    def test_no_process(self):
        with tempfile.TemporaryDirectory() as root:
            self.assertEqual(trader_env(root)['pids'], [])


if __name__ == '__main__':
    unittest.main()
