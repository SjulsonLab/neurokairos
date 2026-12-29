"""Tests for login setup on the Pi images (docs/design/image-login-setup.md).

Three parts:
  * nk_login_setup.py, loaded via importlib like the other Pi scripts, with the
    account database and Raspberry Pi's `userconf` tool faked.
  * The first-login, console and sanitize shell scripts, run for real in a
    temporary directory with their paths rewritten and system commands faked.
  * The image build wiring, checked as text: a build takes half an hour on an
    arm64 host, and a missing copy line only shows up there.
"""
import importlib.util
import os
import pty
import re
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SCRIPTS = REPO_ROOT / "raspberry_pi" / "scripts"
IMAGE = REPO_ROOT / "image"
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "build-image.yml"

SHA512 = "$6$abcdefgh$" + "A" * 86
YESCRYPT = "$y$j9T$VzBtPm03mBbT.oR8L3P6B.$" + "B" * 43
SHA256 = "$5$abcdefghij$" + "C" * 43
SHIPPED = "$y$j9T$shippedshippedshippe.$" + "D" * 43


@pytest.fixture()
def ls():
    path = SCRIPTS / "nk_login_setup.py"
    spec = importlib.util.spec_from_file_location("nk_login_setup", path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


# ---------------------------------------------------------------------------
# parse_userconf
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("pw_hash", [SHA512, YESCRYPT, SHA256])
def test_parse_userconf_accepts_crypt_hashes(ls, pw_hash):
    assert ls.parse_userconf(f"pi:{pw_hash}\n") == ("pi", pw_hash)


@pytest.mark.parametrize("text", [
    f"pi:{SHA512}\r\n",
    f"\ufeffpi:{SHA512}\n",
    f"  pi:{SHA512}  \n\n\n",
    f"\n\npi:{SHA512}",
])
def test_parse_userconf_tolerates_editor_artifacts(ls, text):
    assert ls.parse_userconf(text) == ("pi", SHA512)


@pytest.mark.parametrize("text, reason", [
    ("", "empty"),
    ("\n \n", "empty"),
    ("pi\n", "username:"),
    ("pi:\n", "hash"),
])
def test_parse_userconf_rejects_incomplete_lines(ls, text, reason):
    with pytest.raises(ValueError, match=reason):
        ls.parse_userconf(text)


@pytest.mark.parametrize("bad", ["hunter2", "$6$short", "$6$salt$has space", "*", "!"])
def test_parse_userconf_rejects_plain_text_without_echoing_it(ls, bad):
    # A plain-text password passed on as a hash would lock the user out.
    with pytest.raises(ValueError, match="hash") as exc:
        ls.parse_userconf(f"pi:{bad}\n")
    assert bad not in str(exc.value)


# ---------------------------------------------------------------------------
# check_username
# ---------------------------------------------------------------------------

UIDS = {"root": 0, "gpsd": 103, "neurokairos": 1000}


@pytest.mark.parametrize("name", ["pi", "neurokairos", "lab-user", "a", "x" * 32])
def test_check_username_accepts(ls, name):
    ls.check_username(name, UIDS.get)


@pytest.mark.parametrize("name", ["", "Pi", "1pi", "-pi", "a b", "pi;reboot", "../x", "x" * 33])
def test_check_username_rejects_invalid_names(ls, name):
    with pytest.raises(ValueError):
        ls.check_username(name, UIDS.get)


@pytest.mark.parametrize("name", ["root", "gpsd"])
def test_check_username_rejects_system_accounts(ls, name):
    with pytest.raises(ValueError, match="system"):
        ls.check_username(name, UIDS.get)


# ---------------------------------------------------------------------------
# apply_userconf
# ---------------------------------------------------------------------------

class FakeAccounts:
    """Stands in for /etc/passwd, /etc/shadow and Raspberry Pi's userconf tool."""

    def __init__(self, returncode=0, works=True):
        self.name, self.hash = "neurokairos", SHIPPED
        self.returncode, self.works = returncode, works
        self.calls = []

    def run_userconf(self, name, pw_hash):
        self.calls.append((name, pw_hash))
        if self.works:
            self.name, self.hash = name, pw_hash
        return self.returncode

    def install(self, m, monkeypatch):
        monkeypatch.setattr(m, "run_userconf", self.run_userconf)
        monkeypatch.setattr(m, "login_name", lambda: self.name)
        monkeypatch.setattr(m, "password_hash", lambda name: self.hash if name == self.name else "")
        monkeypatch.setattr(m, "uid_of", lambda n: 1000 if n == self.name else UIDS.get(n) if n != "neurokairos" else None)
        return self


@pytest.mark.parametrize("filename", ["userconf.txt", "userconf"])
def test_apply_userconf_sets_account_and_deletes_file(ls, monkeypatch, tmp_path, filename):
    acc = FakeAccounts().install(ls, monkeypatch)
    (tmp_path / filename).write_text(f"pi:{SHA512}\n")
    assert ls.apply_userconf(str(tmp_path)) is True
    assert acc.calls == [("pi", SHA512)]
    assert list(tmp_path.iterdir()) == []


def test_apply_userconf_can_only_change_the_password(ls, monkeypatch, tmp_path):
    acc = FakeAccounts().install(ls, monkeypatch)
    (tmp_path / "userconf.txt").write_text(f"neurokairos:{SHA512}\n")
    assert ls.apply_userconf(str(tmp_path)) is True
    assert (acc.name, acc.hash) == ("neurokairos", SHA512)


def test_apply_userconf_without_file_does_nothing(ls, monkeypatch, tmp_path):
    acc = FakeAccounts().install(ls, monkeypatch)
    assert ls.apply_userconf(str(tmp_path)) is False
    assert acc.calls == []
    assert list(tmp_path.iterdir()) == []


def test_apply_userconf_rejects_bad_file_and_says_why(ls, monkeypatch, tmp_path):
    acc = FakeAccounts().install(ls, monkeypatch)
    (tmp_path / "userconf.txt").write_text("pi:hunter2\n")
    assert ls.apply_userconf(str(tmp_path)) is False
    assert acc.calls == []
    assert [p.name for p in tmp_path.iterdir()] == ["failed_userconf.txt"]
    report = (tmp_path / "failed_userconf.txt").read_text()
    assert "hash" in report and "hunter2" not in report


def test_apply_userconf_handles_undecodable_file(ls, monkeypatch, tmp_path):
    acc = FakeAccounts().install(ls, monkeypatch)
    (tmp_path / "userconf.txt").write_bytes(b"\xff\xfep\x00i\x00")
    assert ls.apply_userconf(str(tmp_path)) is False
    assert acc.calls == []
    assert (tmp_path / "failed_userconf.txt").exists()


@pytest.mark.parametrize("acc", [
    FakeAccounts(returncode=1, works=False),
    FakeAccounts(returncode=0, works=False),   # reported success, changed nothing
])
def test_apply_userconf_reports_a_failed_change(ls, monkeypatch, tmp_path, acc):
    acc.install(ls, monkeypatch)
    (tmp_path / "userconf.txt").write_text(f"pi:{SHA512}\n")
    assert ls.apply_userconf(str(tmp_path)) is False
    report = (tmp_path / "failed_userconf.txt").read_text()
    assert SHA512 not in report


def test_apply_userconf_success_clears_an_old_failure_report(ls, monkeypatch, tmp_path):
    FakeAccounts().install(ls, monkeypatch)
    (tmp_path / "failed_userconf.txt").write_text("old")
    (tmp_path / "userconf.txt").write_text(f"pi:{SHA512}\n")
    assert ls.apply_userconf(str(tmp_path)) is True
    assert list(tmp_path.iterdir()) == []


# ---------------------------------------------------------------------------
# Marker
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("shipped, current, cleared", [
    (SHIPPED, SHA512, True),
    (SHIPPED, SHIPPED, False),
    ("", SHA512, False),        # marker from an older image: nothing to compare
    (SHIPPED, "", False),       # could not read the current hash
])
def test_clear_marker_if_changed(ls, tmp_path, shipped, current, cleared):
    marker = tmp_path / "default-password"
    marker.write_text(shipped)
    assert ls.clear_marker_if_changed(str(marker), shipped, current) is cleared
    assert marker.exists() is not cleared


@pytest.fixture()
def installed(ls, monkeypatch, tmp_path):
    boot, marker = tmp_path / "boot", tmp_path / "default-password"
    boot.mkdir()
    marker.write_text(SHIPPED + "\n")
    monkeypatch.setattr(ls, "BOOT_DIR", str(boot))
    monkeypatch.setattr(ls, "MARKER", str(marker))
    return boot, marker


def test_main_default_boot_keeps_login_and_prompt(ls, monkeypatch, installed):
    acc = FakeAccounts().install(ls, monkeypatch)
    assert ls.main() == 0
    assert (acc.name, acc.hash) == ("neurokairos", SHIPPED)
    assert installed[1].exists()


def test_main_userconf_means_no_second_password_prompt(ls, monkeypatch, installed):
    acc = FakeAccounts().install(ls, monkeypatch)
    (installed[0] / "userconf.txt").write_text(f"pi:{SHA512}\n")
    assert ls.main() == 0
    assert (acc.name, acc.hash) == ("pi", SHA512)
    assert not installed[1].exists()


def test_main_after_imager_firstrun(ls, monkeypatch, installed):
    # firstrun.sh already renamed the account and set the password.
    acc = FakeAccounts().install(ls, monkeypatch)
    acc.name, acc.hash = "pi", SHA256
    assert ls.main() == 0
    assert not installed[1].exists()


def test_main_bad_userconf_keeps_default_login_and_prompt(ls, monkeypatch, installed):
    acc = FakeAccounts().install(ls, monkeypatch)
    (installed[0] / "userconf.txt").write_text("root:nope\n")
    assert ls.main() == 0
    assert (acc.name, acc.hash) == ("neurokairos", SHIPPED)
    assert installed[1].exists()


def test_main_never_fails_the_boot(ls, monkeypatch, installed):
    def boom(*_):
        raise OSError("read-only file system")
    monkeypatch.setattr(ls, "apply_userconf", boom)
    monkeypatch.setattr(ls, "login_name", boom)
    assert ls.main() == 0


# ---------------------------------------------------------------------------
# Shell scripts, run with rewritten paths and faked commands
# ---------------------------------------------------------------------------

class Sandbox:
    def __init__(self, root, login="neurokairos", uid=1000):
        self.root = root
        self.bin = root / "bin"
        self.log = root / "calls.log"
        self.marker = root / "var/lib/neurokairos/default-password"
        for d in ("bin", "etc/ssh", "var/lib/neurokairos", "var/lib/dbus",
                  "var/lib/chrony", "etc/chrony/sources.d", "usr/local/sbin"):
            (root / d).mkdir(parents=True)
        self.log.touch()
        self.marker.write_text(SHIPPED)
        self.fake("getent", f'''
case "$1 $2" in
  "passwd 1000") echo "{login}:x:1000:1000::/home/{login}:/bin/bash" ;;
  "shadow {login}") echo '{login}:{SHA512}:20000:0:99999:7:::' ;;
  *) exit 2 ;;
esac''')
        self.fake("id", f'''
case "$*" in -u) echo {uid} ;; -un) echo {login if uid == 1000 else "other"} ;; esac''')
        for name in ("passwd", "systemctl", "journalctl", "poweroff"):
            self.fake(name)
        self.fake("chpasswd", 'cat >> "$LOG"')

    def fake(self, name, body=""):
        p = self.bin / name
        p.write_text(f'#!/bin/bash\nLOG="{self.log}"\necho "{name} $*" >> "$LOG"\n{body}\n')
        p.chmod(0o755)

    def script(self, name, **replace):
        text = (SCRIPTS / name).read_text()
        for prefix in ("/etc/", "/var/", "/usr/local/sbin/"):
            text = re.sub(rf"(?<![\w.}}]){re.escape(prefix)}", f"{self.root}{prefix}", text)
        for old, new in replace.items():
            text = text.replace(old, new)
        p = self.root / name
        p.write_text(text)
        return p

    def run(self, path, **kw):
        env = {"PATH": f"{self.bin}:{os.environ['PATH']}", "HOME": str(self.root)}
        return subprocess.run(["bash", str(path)], env=env, text=True, timeout=20,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, **kw)

    def run_on_tty(self, path):
        master, slave = pty.openpty()
        try:
            return self.run(path, stdin=slave)
        finally:
            os.close(master)
            os.close(slave)

    @property
    def calls(self):
        return self.log.read_text()


@pytest.mark.parametrize("login", ["neurokairos", "pi"])
def test_first_login_prompts_the_login_account(tmp_path, login):
    sb = Sandbox(tmp_path, login=login)
    sb.fake("sudo")
    out = sb.run_on_tty(sb.script("nk_first_login.sh")).stdout
    assert f"'{login}'" in out
    assert re.search(r"^sudo -n \S*/nk_set_password$", sb.calls, re.M)


def test_first_login_ignores_other_accounts(tmp_path):
    sb = Sandbox(tmp_path, uid=1001)
    sb.fake("sudo")
    assert sb.run_on_tty(sb.script("nk_first_login.sh")).stdout == ""
    assert "sudo" not in sb.calls


def test_first_login_is_silent_once_a_password_is_set(tmp_path):
    sb = Sandbox(tmp_path)
    sb.fake("sudo")
    sb.marker.unlink()
    assert sb.run_on_tty(sb.script("nk_first_login.sh")).stdout == ""


@pytest.mark.parametrize("login", ["neurokairos", "pi"])
def test_set_password_targets_the_login_account(tmp_path, login):
    sb = Sandbox(tmp_path, login=login)
    assert sb.run(sb.script("nk_set_password.sh")).returncode == 0
    assert f"passwd {login}\n" in sb.calls
    assert not sb.marker.exists()


def test_set_password_refuses_without_marker(tmp_path):
    sb = Sandbox(tmp_path)
    sb.marker.unlink()
    assert sb.run(sb.script("nk_set_password.sh")).returncode == 0
    assert "passwd neurokairos" not in sb.calls


@pytest.mark.parametrize("login, armed", [("neurokairos", True), ("pi", False)])
def test_console_banner_names_the_login_account(tmp_path, login, armed):
    sb = Sandbox(tmp_path, login=login)
    sb.fake("ip")
    sb.fake("hostname", "echo neurokairos-sender")
    if not armed:
        sb.marker.unlink()
    sb.run(sb.script("nk_console_issue.sh"))
    line = next(x for x in (tmp_path / "etc/issue").read_text().splitlines() if "Login:" in x)
    assert f"'{login}'" in line
    assert ("new password" in line) is armed


@pytest.mark.parametrize("login", ["neurokairos", "pi"])
def test_sanitize_resets_the_login_account(tmp_path, login):
    sb = Sandbox(tmp_path, login=login)
    sb.marker.unlink()
    (tmp_path / "etc/ssh/ssh_host_ed25519_key").write_text("key")
    out = sb.run(sb.script("nk_sanitize.sh", **{"$EUID": "0"}))
    assert out.returncode == 0, out.stdout
    assert f"{login}:neurokairos\n" in sb.calls
    assert f"{login} / neurokairos" in out.stdout
    assert sb.marker.read_text().strip() == SHA512      # lets the next boot notice a change
    assert sb.marker.stat().st_mode & 0o077 == 0
    assert not list((tmp_path / "etc/ssh").iterdir())
    # An empty machine-id is not a first boot, so host keys would never be made.
    assert (tmp_path / "etc/machine-id").read_text() == "uninitialized\n"
    assert "poweroff" in sb.calls


def test_sanitize_stops_if_the_password_cannot_be_reset(tmp_path):
    sb = Sandbox(tmp_path)
    sb.fake("chpasswd", "exit 1")
    out = sb.run(sb.script("nk_sanitize.sh", **{"$EUID": "0"}))
    assert out.returncode != 0
    assert "poweroff" not in sb.calls


# ---------------------------------------------------------------------------
# Image build wiring
# ---------------------------------------------------------------------------

BUILD_RECIPES = [WORKFLOW, IMAGE / "README.md"]


def _staged(recipe):
    return set(re.findall(r"install -m \d+ \S*/([\w.-]+) \"\$app/\"", recipe.read_text()))


@pytest.mark.parametrize("recipe", BUILD_RECIPES, ids=lambda p: p.name)
def test_appliance_step_files_are_all_staged(recipe):
    step = (IMAGE / "stage-neurokairos-common/05-appliance/00-run.sh").read_text()
    needed = set(re.findall(r"install -m \d+ files/([\w.-]+)", step))
    assert {"nk_login_setup.py", "nk-login-setup.service"} <= needed
    assert needed == _staged(recipe)


@pytest.mark.parametrize("recipe", BUILD_RECIPES, ids=lambda p: p.name)
def test_build_skips_cloud_init(recipe):
    assert re.search(r"touch \S*pi-gen/stage2/04-cloud-init/SKIP", recipe.read_text())


def test_build_fails_if_cloud_init_seed_is_present():
    step = (IMAGE / "stage-neurokairos-common/05-appliance/00-run.sh").read_text()
    assert "boot/firmware/user-data" in step


def test_chrony_step_does_not_purge_base_packages():
    step = (IMAGE / "stage-neurokairos-common/02-build-chrony/00-run.sh").read_text()
    purge = re.search(r"^apt-get purge -y (.+)$", step, re.M).group(1)
    for var in re.findall(r"\\\$(\w+)", purge):
        purge += " " + re.search(rf'^{var}="([^"]*)"', step, re.M).group(1)
    assert "nettle-dev" in purge
    assert not {"ca-certificates", "wget"} & set(purge.split())


def test_login_setup_runs_before_logins_are_allowed():
    unit = (REPO_ROOT / "raspberry_pi/systemd/nk-login-setup.service").read_text()
    before = " ".join(re.findall(r"^Before=(.*)$", unit, re.M))
    assert "systemd-user-sessions.service" in before and "ssh.service" in before
    assert "RequiresMountsFor=/boot/firmware" in unit
    assert "/usr/local/sbin/nk_login_setup.py" in unit
