import contextlib
import io
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from robomap.devices import stick_setup

ROOT = Path(__file__).resolve().parents[1]


class NativeImuTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which('c++') or shutil.which('clang++')
        if not compiler:
            raise unittest.SkipTest('native C++ compiler unavailable; full ESP32 firmware also needs arduino-cli')
        directory = tempfile.TemporaryDirectory(prefix='stick-imu-')
        cls.addClassCleanup(directory.cleanup)
        cls.binary = Path(directory.name) / 'imu'
        subprocess.run([
            compiler, '-std=c++11', '-Wall', '-Wextra', '-Werror', '-pedantic',
            '-I', str(ROOT / 'robomap/devices/stick_voice'),
            str(ROOT / 'tests/stick_imu_native.cpp'), '-o', str(cls.binary),
        ], check=True, capture_output=True, text=True)

    def native(self, scenario):
        return subprocess.run([str(self.binary), scenario], check=True, capture_output=True, text=True).stdout

    def test_bounded_packets_decode_to_common_named_axis_contract(self):
        status, engage, sample, release, disable = map(json.loads, self.native('wire').splitlines())
        self.assertEqual(status, {'action': 'status'})
        self.assertEqual(engage, {'robot': 'arm "A"', 'action': 'engage'})
        self.assertEqual(sample, {
            'robot': 'arm "A"', 'action': 'sample',
            'session': '0123456789abcdef0123456789abcdef',
            'token': 'abcdef0123456789abcdef0123456789',
            'yaw_deg': 30, 'pitch_deg': -15, 'age_ms': 99,
        })
        self.assertEqual(release, {
            'robot': 'arm "A"', 'action': 'release', 'session': sample['session'],
        })
        self.assertEqual(disable, {'robot': 'arm "A"', 'action': 'disable'})

    def test_boot_baseline_and_consumed_generation_never_auto_resume(self):
        self.native('selection')

    def test_common_sampler_bounds_freshness_and_no_http_catch_up(self):
        self.native('motion')

    def test_button_priority_requires_fresh_clutch_and_b_exits_before_engage(self):
        self.native('buttons')


class ProvisioningImuTest(unittest.TestCase):
    def refuses_before_serial(self, *arguments):
        output = io.StringIO()
        with patch.object(sys, 'argv', ['stick_setup', '--port', '/unused', *arguments]), \
                patch.object(stick_setup, 'Stick') as serial, contextlib.redirect_stderr(output):
            with self.assertRaises(SystemExit) as error:
                stick_setup.main()
        self.assertEqual(error.exception.code, 2)
        serial.assert_not_called()
        return output.getvalue()

    def test_arm_selection_cannot_bypass_station_through_usb_mode(self):
        self.assertIn('invalid choice', self.refuses_before_serial('--mode', 'arm'))

    def test_manual_lamp_mode_cannot_queue_microphone_recording(self):
        self.assertIn('--talk cannot be used', self.refuses_before_serial('--mode', 'lamp', '--talk', '1'))

    def test_lamp_names_cannot_inject_serial_commands(self):
        for name in ('', '   ', 'lamp\nmode voice', 'lamp\rtalk 1'):
            with self.subTest(name=name):
                self.assertIn('single-line robot name', self.refuses_before_serial('--lamp', name))


if __name__ == '__main__':
    unittest.main()
