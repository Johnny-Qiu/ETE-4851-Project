import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_hardware.beeper import beep_command, idle_command  # noqa: E402


class Beeper(unittest.TestCase):
    def test_beep_is_on_then_held_off(self):
        cmd, off = beep_command('gpiochip0', 'GPIO17', 0.5)
        self.assertEqual(cmd, ['gpioset', '-c', 'gpiochip0', '-t', '500ms,0', 'GPIO17=1'])
        self.assertEqual(off, 0)

    def test_clamps_and_ignores_zero(self):
        self.assertIn('5000ms,0', beep_command('gpiochip0', 'GPIO17', 30)[0])
        self.assertIsNone(beep_command('gpiochip0', 'GPIO17', 0))
        self.assertIsNone(beep_command('gpiochip0', 'GPIO17', -1))

    def test_active_low(self):
        self.assertEqual(beep_command('gpiochip0', 'GPIO17', 0.2, active_high=False)[0][-1], 'GPIO17=0')
        self.assertEqual(idle_command('gpiochip0', 'GPIO17', active_high=False)[-1], 'GPIO17=1')


if __name__ == '__main__':
    unittest.main()
