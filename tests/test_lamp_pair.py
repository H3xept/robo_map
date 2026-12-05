import contextlib
import io
import sys
import unittest
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

from robomap.station import lamp_pair
from robomap.station.lamp_control import PAIRING_HOME
from robomap.station.settings import Lamp


class PairingTest(unittest.TestCase):
    def setUp(self):
        self.calls = []
        self.grants = ['body']
        self.paths = []
        self.error = None
        self.modules = {name: ModuleType(name) for name in ('lampos', 'lampos.keys', 'lampos.errors')}
        class LampError(Exception):
            pass
        self.LampError = LampError
        async def pair(code, host, **options):
            self.calls.append((code, host, options))
            if self.error:
                raise self.error
            return SimpleNamespace(grants=self.grants)
        def keyring(path):
            self.paths.append(path)
            return 'private fixture keyring'
        self.modules['lampos'].Lamp = SimpleNamespace(pair=pair)
        self.modules['lampos.keys'].Keyring = keyring
        self.modules['lampos.errors'].LampError = LampError

    def run_pair(self, code, pin):
        output = io.StringIO()
        with patch.dict(sys.modules, self.modules), patch.object(sys, 'argv', ['lamp_pair']), \
                patch.object(lamp_pair, 'load', return_value=SimpleNamespace(lamp=Lamp())), \
                patch.object(lamp_pair.getpass, 'getpass', side_effect=[code, pin]), \
                contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            result = lamp_pair.main()
        return result, output.getvalue()

    def test_label_is_not_a_pairing_secret_and_bad_pin_never_contacts(self):
        for code, pin in [('340d', 'a' * 64), ('12345678', 'short'), ('１２３４５６７８', 'a' * 64)]:
            result, _ = self.run_pair(code, pin)
            self.assertEqual(result, 2)
        self.assertEqual(self.calls, [])
        self.assertEqual(self.paths, [])

    def test_real_owner_fields_use_dedicated_identity_and_are_not_printed(self):
        result, output = self.run_pair('12345678', 'a' * 64)
        self.assertEqual(result, 0)
        self.assertEqual(self.calls[0][0:2], ('12345678', 'lamp-340d.local'))
        self.assertEqual(self.calls[0][2]['pin'], 'a' * 64)
        self.assertEqual(self.paths, [PAIRING_HOME])
        self.assertNotIn('12345678', output)
        self.assertNotIn('a' * 64, output)

    def test_missing_grant_and_sdk_refusals_are_not_reported_as_ready(self):
        self.grants = []
        result, output = self.run_pair('12345678', 'a' * 64)
        self.assertEqual(result, 2)
        self.assertIn('without body grant', output)
        self.error = self.LampError('pin refused')
        result, output = self.run_pair('12345678', 'a' * 64)
        self.assertEqual(result, 2)
        self.assertIn('pin refused', output)


if __name__ == '__main__':
    unittest.main()
