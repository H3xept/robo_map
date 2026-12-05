import unittest

from robomap.station import settings


class PolybotSettingsTests(unittest.TestCase):
    def test_camera_cannot_be_assigned_to_two_robots(self):
        text = '''
[[camera]]
name = "head-camera"
kind = "push"
focal_px = 513
[inbox]
token = "local-test-token"
[polybot]
host = "orangepi@pi.local"
camera = "head-camera"
[[robot]]
name = "other"
camera = "head-camera"
'''
        with self.assertRaisesRegex(settings.SettingsError, "one robot only"):
            settings.parse(text)

    def test_polybot_name_must_not_shadow_another_robot(self):
        text = '''
[polybot]
host = "orangepi@pi.local"
name = "arm"
[arm]
host = "root@arm.local"
'''
        with self.assertRaisesRegex(settings.SettingsError, "own name"):
            settings.parse(text)

    def test_ssh_destination_cannot_supply_options_or_multiple_arguments(self):
        for host in ("", "-oProxyCommand=anything", "orangepi@pi.local extra", "pi\nother", "pi\0other"):
            with self.subTest(host=host), self.assertRaises(settings.SettingsError):
                settings.check(settings.Settings(polybot=settings.Polybot(host)))


if __name__ == "__main__":
    unittest.main()
