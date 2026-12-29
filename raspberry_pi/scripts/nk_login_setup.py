#!/usr/bin/env python3
"""NeuroKairos login setup (both images).

Runs once per boot (oneshot), before anyone can log in, and only while there is
something to do:

  1. /boot/firmware/userconf.txt present -> rename the login account and set its
     password with Raspberry Pi's own `userconf` tool, then delete the file (it
     holds a password hash). A file that can't be used is replaced by
     failed_userconf.txt, which says why, and the login stays as it was.
  2. The first-login marker is set but the password is no longer the one the
     image shipped with (Imager, userconf.txt, passwd, ...) -> clear the marker,
     so the user isn't asked for a new password they have already chosen.

Raspberry Pi Imager 1.x doesn't go through step 1: its firstrun.sh calls
`userconf` itself during an earlier boot, and step 2 then notices the change.

The login account is whoever has UID 1000, since it may have been renamed.

Pure-stdlib. Design: docs/design/image-login-setup.md.
"""
from __future__ import annotations

import os
import pwd
import re
import subprocess
import sys

BOOT_DIR = "/boot/firmware"
MARKER = "/var/lib/neurokairos/default-password"
USERCONF_TOOL = "/usr/lib/userconf-pi/userconf"
LOGIN_UID = 1000

# Same rule as Raspberry Pi's userconf-service.
USERNAME_RE = re.compile(r"[a-z][a-z0-9-]{0,31}")
# What crypt(3) produces: $id$[params$]salt$digest, digest at least 22 characters.
CRYPT_RE = re.compile(r"\$[0-9a-z]+\$(?:[./A-Za-z0-9,=]+\$)+[./A-Za-z0-9]{22,}")


def log(msg):
    print(f"nk-login-setup: {msg}", flush=True)


# ---------------------------------------------------------------------------
# Pure helpers. ValueError messages are written for the user, and never repeat
# what was in the password field.
# ---------------------------------------------------------------------------

def parse_userconf(text):
    """Return (username, password hash) from the first non-blank line."""
    lines = [x.strip() for x in text.lstrip("\ufeff").splitlines() if x.strip()]
    if not lines:
        raise ValueError("The file is empty.")
    user, sep, pw_hash = lines[0].partition(":")
    if not sep:
        raise ValueError("The file needs one line in the form username:password-hash.")
    if not CRYPT_RE.fullmatch(pw_hash):
        raise ValueError(
            "The part after the colon is not a password hash. "
            "Make one with: openssl passwd -6")
    return user, pw_hash


def check_username(name, uid_of):
    """Raise ValueError unless the login account can take this name."""
    if not USERNAME_RE.fullmatch(name):
        raise ValueError(
            "The username must start with a lower-case letter, contain only "
            "lower-case letters, digits and hyphens, and be at most 32 characters.")
    if uid_of(name) not in (None, LOGIN_UID):
        raise ValueError(f"'{name}' is a system account. Choose another username.")


# ---------------------------------------------------------------------------
# I/O (mocked in tests)
# ---------------------------------------------------------------------------

def login_name():
    return pwd.getpwuid(LOGIN_UID).pw_name


def uid_of(name):
    try:
        return pwd.getpwnam(name).pw_uid
    except KeyError:
        return None


def password_hash(name):
    with open("/etc/shadow") as f:
        for line in f:
            fields = line.split(":")
            if fields[0] == name:
                return fields[1]
    return ""


def run_userconf(name, pw_hash):
    r = subprocess.run([USERCONF_TOOL, name, pw_hash], timeout=60)
    return r.returncode


def apply_userconf(boot_dir):
    """Apply userconf.txt if there is one. Returns True if it was applied."""
    paths = (os.path.join(boot_dir, n) for n in ("userconf.txt", "userconf"))
    path = next((p for p in paths if os.path.isfile(p)), None)
    if path is None:
        return False
    report = os.path.join(boot_dir, "failed_userconf.txt")
    try:
        with open(path, encoding="utf-8") as f:
            user, pw_hash = parse_userconf(f.read())
        check_username(user, uid_of)
        run_userconf(user, pw_hash)
        # userconf doesn't stop at a failed step, so its exit code says little.
        if login_name() != user or password_hash(user) != pw_hash:
            raise ValueError("The Pi could not change the account. See: "
                             "journalctl -u nk-login-setup")
    except (ValueError, OSError, subprocess.SubprocessError) as exc:
        # A SubprocessError's text would include the hash.
        reason = str(exc) if type(exc) is ValueError else type(exc).__name__
        log(f"{os.path.basename(path)} not applied: {reason}")
        with open(report, "w") as f:
            f.write(f"{os.path.basename(path)} was not applied.\n{reason}\n")
        os.remove(path)
        return False
    os.remove(path)
    if os.path.exists(report):
        os.remove(report)
    log(f"login account is '{user}', set from {os.path.basename(path)}")
    return True


def clear_marker_if_changed(marker, shipped_hash, current_hash):
    """Remove the marker if the password differs from the shipped one."""
    if not shipped_hash or not current_hash or shipped_hash == current_hash:
        return False
    os.remove(marker)
    log("password is no longer the default; first-login prompt disabled")
    return True


def main():
    # A login problem must not hold up the boot, and either step is still useful
    # if the other fails.
    try:
        apply_userconf(BOOT_DIR)
    except Exception as exc:
        log(f"could not process userconf: {type(exc).__name__}")
    try:
        if os.path.exists(MARKER):
            with open(MARKER) as f:
                shipped = f.read().strip()
            clear_marker_if_changed(MARKER, shipped, password_hash(login_name()))
    except Exception as exc:
        log(f"could not check the default password: {type(exc).__name__}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
