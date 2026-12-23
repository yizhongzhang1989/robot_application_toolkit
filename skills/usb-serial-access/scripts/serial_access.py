#!/usr/bin/env python3
"""Preview or install a Linux udev binding for one physical USB serial adapter."""

import argparse
import os
import pwd
import re
import subprocess
import tempfile
from pathlib import Path

USB = Path("/sys/bus/usb/devices")
TTY = Path("/sys/class/tty")
DEV = Path("/dev")
RULES = Path("/etc/udev/rules.d")


def binding(port, vid_pid, alias, owner, exclude_brltty):
    if not re.fullmatch(r"[0-9]+-[0-9]+(?:\.[0-9]+)*", port):
        raise ValueError("expected USB socket such as 3-4.4")
    if not re.fullmatch(r"[0-9a-f]{4}:[0-9a-f]{4}", vid_pid):
        raise ValueError("expected lowercase VID:PID")
    if not re.fullmatch(r"[a-z][a-z0-9_]*-[a-z0-9_-]{1,48}", alias):
        raise ValueError("use a namespaced device alias such as cell-bus1")
    if not re.fullmatch(r"[a-zA-Z_][a-zA-Z0-9_.-]*", owner):
        raise ValueError("invalid local account")
    vid, pid = vid_pid.split(":")
    device = (USB / port).resolve(strict=True)
    actual = tuple((device / field).read_text().strip() for field in ("idVendor", "idProduct"))
    if actual != (vid, pid):
        raise ValueError(f"USB identity mismatch at {port}, expected {vid_pid}")

    ports = [
        DEV / path.name
        for path in TTY.iterdir()
        if re.fullmatch(r"tty(?:USB|ACM)[0-9]+", path.name)
        and path.resolve().is_relative_to(device)
    ]
    if len(ports) > 1 or (not ports and not exclude_brltty):
        raise ValueError("expected one USB serial interface; inspect the device and driver")
    tty = ports[0] if ports else None
    link = DEV / alias
    if link.is_symlink() or link.exists():
        if not link.is_symlink() or tty is None or not link.samefile(tty):
            raise ValueError(f"alias is already in use: {link}")

    either = "ttyUSB*|ttyACM*"
    kernel = either if tty is None else re.sub(r"[0-9]+$", "*", tty.name)
    rule_name = f"71-{alias}.rules"
    existing = RULES / rule_name
    # Keep a compatible rule across driver disconnects and reattachments.
    if not existing.is_symlink() and existing.is_file():
        old = existing.read_text()
        patterns = (either, "ttyUSB*", "ttyACM*") if tty is None else (either,)
        kernel = next((p for p in patterns if f'KERNEL=="{p}"' in old), kernel)
    rules = {
        rule_name: (
            f'SUBSYSTEM=="tty", KERNEL=="{kernel}", KERNELS=="{port}", '
            f'ATTRS{{idVendor}}=="{vid}", ATTRS{{idProduct}}=="{pid}", '
            f'SYMLINK+="{alias}", OWNER:="{owner}", MODE:="0660"\n'
        )
    }
    if exclude_brltty:
        # Never clear a composite SYSTEMD_WANTS or disable the system-wide service.
        rules[f"86-{alias}.rules"] = (
            f'SUBSYSTEM=="usb", KERNEL=="{port}", ATTR{{idVendor}}=="{vid}", '
            f'ATTR{{idProduct}}=="{pid}", ENV{{SYSTEMD_WANTS}}=="brltty-udev.service", '
            'ENV{SYSTEMD_WANTS}=""\n'
        )
    return tty, rules


def pending_rules(rules):
    pending = {}
    for name, text in rules.items():
        path = RULES / name
        if path.is_symlink():
            raise ValueError(f"refusing symlink: {path}")
        if not path.exists():
            pending[name] = text
            continue
        if not path.is_file():
            raise ValueError(f"not a regular rule file: {path}")
        lines = [
            line.strip()
            for line in path.read_text().splitlines()
            if line.strip() and not line.lstrip().startswith("#")
        ]
        if lines != [text.strip()]:
            raise ValueError(f"existing rule differs; review before replacing: {path}")
    return pending


def verified(tty, link):
    return (
        tty is not None
        and link.is_symlink()
        and link.exists()
        and link.samefile(tty)
        and tty.stat().st_uid == os.getuid()
        and os.access(tty, os.R_OK | os.W_OK)
    )


def install(pending, tty, alias):
    if os.getuid() == 0:
        raise ValueError("run as the intended station account, not as root")
    link = DEV / alias
    if not pending and verified(tty, link):
        print(f"Already configured: {link} -> {tty}, read/write access")
        return
    if pending:
        with tempfile.TemporaryDirectory() as tmp:
            paths = []
            for name, text in pending.items():
                path = Path(tmp) / name
                path.write_text(text)
                paths.append(path)
            subprocess.run(
                ["sudo", "install", "-o", "root", "-g", "root", "-m", "0644", *paths, RULES],
                check=True,
            )
    subprocess.run(["sudo", "udevadm", "control", "--reload-rules"], check=True)
    if tty is None:
        print("Rules installed. No tty yet: replug during downtime and verify the alias.")
        return
    subprocess.run(
        ["sudo", "udevadm", "trigger", "--action=change", "--settle", f"--name-match={tty}"],
        check=True,
    )
    if not verified(tty, link):
        raise ValueError("rules installed, but device binding or access not confirmed")
    print(f"Verified: {link} -> {tty}, owner {tty.owner()}, read/write access")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--usb-port", required=True)
    parser.add_argument("--vid-pid", required=True)
    parser.add_argument("--alias", required=True)
    parser.add_argument(
        "--exclude-brltty", action="store_true", help="confirmed 85-brltty.rules conflict"
    )
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--apply", action="store_true", help="install via sudo; default is preview")
    action.add_argument("--dry-run", action="store_true", help="preview only (default)")
    args = parser.parse_args()
    try:
        owner = pwd.getpwuid(os.getuid()).pw_name
        tty, rules = binding(args.usb_port, args.vid_pid, args.alias, owner, args.exclude_brltty)
        print(f"USB {args.usb_port} ({args.vid_pid}), tty: {tty}, account: {owner}")
        pending = pending_rules(rules)
        for name, rule in rules.items():
            status = "new" if name in pending else "unchanged"
            print(f"{RULES / name} ({status}):\n{rule}", end="", flush=True)
        if args.apply:
            install(pending, tty, args.alias)
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
