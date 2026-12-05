"""Explicit owner-initiated pairing for the lamp control link (lamp_move and IMU mode), never run by station startup.

Run only when ready to contact the lamp. The four-hex label is NOT a pairing
code. The owner's app supplies a separate eight-digit code and SHA-256 pin.
Both are prompted, never command-line arguments or repository configuration.
"""
import argparse
import asyncio
import getpass
import sys

from pathlib import Path
from robomap.station.lamp_control import PAIRING_HOME
from robomap.station.settings import SettingsError, load


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=None)
    args = parser.parse_args()
    try:
        config = load(args.config).lamp
        if config is None:
            raise SettingsError('configure [lamp] host and name first')
        try:
            from lampos import Lamp
            from lampos.keys import Keyring
            from lampos.errors import LampError
        except ImportError:
            raise SettingsError("install the station client extra first: python3 -m pip install '.[lamp,lamp-control]'") from None
        code = getpass.getpass('Owner app one-time pairing code (8 digits, NOT the label): ').replace(' ', '')
        pin = getpass.getpass('Owner app certificate SHA-256 pin (64 hex): ').replace(' ', '').replace(':', '').lower()
        if len(code) != 8 or not code.isascii() or not code.isdigit():
            raise SettingsError('pairing code must be the eight digits from the owner app')
        if len(pin) != 64 or any(c not in '0123456789abcdef' for c in pin):
            raise SettingsError('pin must be the complete 64-hex certificate fingerprint from the owner app')
        try:
            pairing = asyncio.run(Lamp.pair(code, config.host, pin=pin, name='robo_map StickS3', keyring=Keyring(PAIRING_HOME)))
        except LampError as error:
            raise SettingsError(str(error)) from None
        if 'body' not in pairing.grants:
            raise SettingsError('paired without body grant; ask the owner to grant body before using IMU mode')
        print(f'Paired {config.host}; private identity in {PAIRING_HOME}. No motion requested.')
        return 0
    except (SettingsError, OSError, RuntimeError, ValueError) as error:
        print(str(error), file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
