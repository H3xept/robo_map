"""Install Polybot's fixed, root-owned control bridge over trusted, key-authenticated SSH.

The station receives no root shell permission: sudo permits only isolated Python running this one helper.
The tracker pairing key remains on the Pi. Installation does not start services or move the robot.
"""
import argparse
import getpass
import re
import shlex
import subprocess
import sys
import tempfile
from pathlib import Path

from robomap.station import settings

HELPER = "/usr/local/libexec/robomap-polybot-control.py"
SOURCE = settings.ROOT / "robomap" / "devices" / "polybot_sidecar.py"


def ssh_options(alias: str) -> list[str]:
    return ["-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=5",
            *(["-o", f"HostKeyAlias={alias}"] if alias else [])]


def run(command: list[str], *, data: str | None = None) -> str:
    result = subprocess.run(command, input=data, capture_output=True, text=True, timeout=30)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or f"{command[0]} failed (exit {result.returncode})")
    return result.stdout.strip()


def install(config: settings.Polybot, password: str) -> None:
    settings.check(settings.Settings(polybot=settings.Polybot(config.host, host_key_alias=config.host_key_alias)))
    if not SOURCE.is_file():
        raise RuntimeError(f"missing helper source: {SOURCE}")
    options = ssh_options(config.host_key_alias)
    ssh = ["ssh", "-T", *options, "--", config.host]
    stage = run([*ssh, "mktemp -d /tmp/robomap-polybot.XXXXXXXXXX"])
    if not re.fullmatch(r"/tmp/robomap-polybot\.[A-Za-z0-9]{10}", stage):
        raise RuntimeError("SSH did not return a private installation directory")
    try:
        user = run([*ssh, "id -un"])
        if not re.fullmatch(r"[a-z_][a-z0-9_-]{0,31}", user):
            raise RuntimeError("the Pi account name cannot be used in a scoped sudo rule")
        with tempfile.TemporaryDirectory(prefix="robomap-polybot-") as local:
            rule = Path(local) / "sudoers"
            rule.write_text(f"{user} ALL=(root) NOPASSWD: /usr/bin/python3 -I {HELPER}\n")
            rule.chmod(0o600)
            run(["scp", "-q", *options, "--", str(SOURCE), f"{config.host}:{stage}/control.py"])
            run(["scp", "-q", *options, "--", str(rule), f"{config.host}:{stage}/sudoers"])
        # Refuse writable or symlinked privilege boundaries rather than silently broadening permissions.
        check = (
            "import os,stat; from pathlib import Path; "
            "paths=['/','/usr','/usr/local','/usr/local/libexec','/etc','/etc/sudoers.d']; "
            "bad=[p for p in paths if Path(p).is_symlink() or os.stat(p).st_uid != 0 "
            "or os.stat(p).st_mode & (stat.S_IWGRP|stat.S_IWOTH)]; "
            "assert not bad, 'unsafe installation directories: '+', '.join(bad)"
        )
        setup = (
            "set -eu; "
            "if [ ! -e /usr/local/libexec ]; then install -d -o root -g root -m 755 /usr/local/libexec; fi; "
            f"/usr/bin/python3 -I -c {shlex.quote(check)}; "
            f"/usr/sbin/visudo -cf {shlex.quote(stage + '/sudoers')}; "
            f"install -o root -g root -m 755 {shlex.quote(stage + '/control.py')} {HELPER}; "
            f"install -o root -g root -m 440 {shlex.quote(stage + '/sudoers')} /etc/sudoers.d/robomap-polybot"
        )
        run([*ssh, "sudo -k -S -p '' /bin/sh -c " + shlex.quote(setup)], data=password + "\n")
    finally:
        run([*ssh, "rm -f " + shlex.quote(stage + "/control.py") + " " + shlex.quote(stage + "/sudoers")
             + "; rmdir " + shlex.quote(stage)])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help="station.toml containing [polybot]")
    parser.add_argument("--host", help="SSH destination; overrides [polybot] host")
    parser.add_argument("--host-key-alias", default=None, help="previously trusted SSH host identity")
    parser.add_argument("--sudo-password-stdin", action="store_true", help="read the Pi sudo password from stdin, not a terminal")
    args = parser.parse_args()
    try:
        config = settings.load(args.config).polybot
        if args.host:
            config = settings.Polybot(args.host, host_key_alias=args.host_key_alias or "")
        elif config and args.host_key_alias is not None:
            config.host_key_alias = args.host_key_alias
        if config is None:
            raise settings.SettingsError("add [polybot] to station.toml or pass --host")
        settings.check(settings.Settings(polybot=settings.Polybot(config.host, host_key_alias=config.host_key_alias)))
        password = sys.stdin.readline().rstrip("\r\n") if args.sudo_password_stdin else getpass.getpass("Pi sudo password: ")
        if not password or "\n" in password or "\r" in password:
            raise ValueError("a nonempty single-line Pi sudo password is required")
        install(config, password)
    except (OSError, ValueError, RuntimeError, settings.SettingsError, subprocess.TimeoutExpired) as error:
        print(f"[polybot install] {error}", file=sys.stderr)
        return 1
    print(f"[polybot install] fixed control helper installed on {config.host}; no services restarted or motors commanded")
    return 0


if __name__ == "__main__":
    sys.exit(main())
