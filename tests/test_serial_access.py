"""Exercise the skill against a temporary device tree without root or serial I/O."""

import importlib.util
import os
import shutil
from pathlib import Path

import pytest

script = Path(__file__).resolve().parents[1] / "skills/usb-serial-access/scripts/serial_access.py"
spec = importlib.util.spec_from_file_location("serial_access", script)
access = importlib.util.module_from_spec(spec)
spec.loader.exec_module(access)
TARGET = ("3-4.4", "1a86:7523", "cell-bus1", "operator")


@pytest.fixture
def device(tmp_path, monkeypatch):
    for name in ("USB", "TTY", "DEV", "RULES"):
        path = tmp_path / name
        path.mkdir()
        monkeypatch.setattr(access, name, path)
    device = access.USB / "3-4.4"
    device.mkdir()
    (device / "idVendor").write_text("1a86\n")
    (device / "idProduct").write_text("7523\n")

    def attach(name, parent=device):
        path = parent / name
        path.mkdir()
        (access.TTY / name).symlink_to(path)
        (access.DEV / name).touch()

    return attach


def test_only_designated_adapter_and_preview_never_installs(device, monkeypatch, capsys):
    device("ttyUSB0", access.USB)
    device("ttyUSB7")
    monkeypatch.setattr(access, "install", lambda *_: pytest.fail("preview attempted to install"))
    monkeypatch.setattr(
        "sys.argv",
        [str(script), "--usb-port", "3-4.4", "--vid-pid", "1a86:7523", "--alias", "cell-bus1"],
    )
    access.main()
    preview = capsys.readouterr().out
    assert "ttyUSB7" in preview and "ttyUSB0" not in preview
    assert "brltty" not in preview and not list(access.RULES.iterdir())
    device("ttyUSB8")
    with pytest.raises(ValueError, match="one USB"):
        access.binding(*TARGET, True)


def test_missing_driver_and_replug_preserve_exact_rules(device):
    with pytest.raises(ValueError, match="one USB"):
        access.binding(*TARGET, False)
    tty, rules = access.binding(*TARGET, True)
    assert tty is None
    assert 'KERNEL=="3-4.4"' in rules["86-cell-bus1.rules"]
    assert 'ENV{SYSTEMD_WANTS}=="brltty-udev.service"' in rules["86-cell-bus1.rules"]
    for name, text in rules.items():
        (access.RULES / name).write_text("# installed\n" + text)
    device("ttyUSB2")
    tty, current = access.binding(*TARGET, True)
    assert tty == access.DEV / "ttyUSB2"
    assert not access.pending_rules(current)
    (access.RULES / "71-cell-bus1.rules").write_text("unrelated rule")
    with pytest.raises(ValueError, match="differs"):
        access.pending_rules(current)


def test_refuses_wrong_adapter_unsafe_fields_and_alias_collisions(device):
    device("ttyACM0")
    for index, invalid in enumerate(["3-*", "0403:6001", "../ttyUSB0", 'x", RUN+="bad']):
        args = list(TARGET)
        args[index] = invalid
        with pytest.raises(ValueError):
            access.binding(*args, False)
    (access.DEV / "cell-bus1").touch()
    with pytest.raises(ValueError, match="already in use"):
        access.binding(*TARGET, False)


def test_rejects_redirected_rule(device):
    device("ttyUSB0")
    _, rules = access.binding(*TARGET, False)
    (access.RULES / "71-cell-bus1.rules").symlink_to(access.RULES / "missing")
    with pytest.raises(ValueError, match="symlink"):
        access.pending_rules(rules)


@pytest.mark.skipif(os.getuid() == 0, reason="station account must be non-root")
def test_apply_refreshes_only_the_selected_tty_and_repeat_needs_no_sudo(device, monkeypatch):
    device("ttyACM4")
    tty, rules = access.binding(*TARGET, False)
    commands = []

    def run(args, *, check):
        assert check
        commands.append(args)
        if args[1] == "install":
            assert args[-1] == access.RULES
            shutil.copy(args[-2], access.RULES)
        if "trigger" in args:
            assert args[-1] == f"--name-match={tty}"
            (access.DEV / "cell-bus1").symlink_to(tty)

    monkeypatch.setattr(access.subprocess, "run", run)
    access.install(access.pending_rules(rules), tty, "cell-bus1")
    assert (access.DEV / "cell-bus1").samefile(tty)
    commands.clear()
    access.install(access.pending_rules(rules), tty, "cell-bus1")
    assert not commands
