# Login setup on the Pi images

Status: implemented on `mvp-trixie-modernization`; not yet built as an image or tested on a Pi.

## Problem

A lab user flashed the image with Raspberry Pi Imager and reported:

1. The username set in Imager (`pi`) was not created. Only `neurokairos` could log in.
2. A password set in Imager did not replace the image's password. They had to edit `/etc/shadow` by hand.
3. SSH refused to connect after reflashing, because the host key had changed.

### Cause of 1 and 2

Checked in the published `v0.2.0-rc9` sender image and in the sources of pi-gen
(`2026-06-18-raspios-trixie-arm64`), Raspberry Pi Imager and cloud-init 25.2.

- pi-gen installs cloud-init, and puts a `user-data` file on the boot partition.
- `02-build-chrony` then purges its build dependencies. That list named
  `ca-certificates`, which was already in the base image. cloud-init depends on
  `python3-requests`, which depends on `ca-certificates`, so apt removed cloud-init too.
- The `user-data` file stayed behind. Imager 1.x looks for that file in a local
  image to choose its format, so it wrote the username and password for cloud-init.
  Nothing on the Pi reads them.
- Imager 2.x does not apply settings to a local image file at all. A bare file
  carries no metadata that says which format it accepts.
- `userconf.txt`, which the top-level README recommended, had no effect either.
  `userconfig.service` is only enabled when pi-gen's first-boot rename is on.

The documented default login (`neurokairos` / `neurokairos`) does match the hash
in the image, and nothing in its SSH configuration blocks it.

The purge had a second effect: with no CA certificates on the Pi, every HTTPS
request fails verification, including the calibrator's optional ntfy alerts.

### Cause of 3

Expected behavior. Each flash gets new, unique host keys on first boot, and the
user's computer remembers the old one. The keys must stay unique per device.

## Done means

- Imager 1.x: the username and password it is given are the ones that work.
- Any Imager version, or `dd`: a `userconf.txt` on the boot partition does the same.
- Nothing customized: `neurokairos` / `neurokairos` works and asks for a new password.
- A password chosen up front is not asked for again at first login.
- There is one login account, never a second one next to a default password.
- Wi-Fi onboarding, host key generation and the timing services are untouched.
- The docs say what to do about a changed host key.

## Approach

Use Raspberry Pi's own `firstrun.sh` route instead of cloud-init.

**Leave cloud-init out on purpose.** The build creates `stage2/04-cloud-init/SKIP`,
so pi-gen installs neither cloud-init nor its seed files. With no `user-data` and
"pi-gen" in `issue.txt`, Imager 1.x writes `firstrun.sh`. The image already has all
the parts that run it: the initramfs path fix, `imager_custom` and `userconf`.
`userconf` renames the built-in account and sets its password.

**Stop the chrony step from purging base packages.** `ca-certificates` and `wget`
leave the purge list.

**Add `nk-login-setup.service`**, a oneshot that runs before logins are allowed:

1. If `userconf.txt` (or `userconf`) is on the boot partition, validate it and pass
   it to `userconf`. Delete it afterwards, since it holds a password hash.
2. If the first-login marker is set but the password is no longer the shipped one,
   clear the marker, so the user is not asked for another password.

**Stop assuming the name `neurokairos`.** The login account is whoever has UID 1000.
This covers the first-login prompt, its helper, its sudo rule, the console banner
and `nk_sanitize.sh`.

### Rejected: repair cloud-init and rely on it

- cloud-init ignores `passwd` for an account that already exists, so problem 2 would
  remain for `neurokairos`.
- For any other name it creates a second account, and `neurokairos` keeps its
  well-known password.
- It also manages networking, which could interfere with the Wi-Fi onboarding, and
  it has a known race with the mounting of `/boot/firmware`.

## Interfaces

`raspberry_pi/scripts/nk_login_setup.py`

- `parse_userconf(text) -> (user, hash)`; raises `ValueError` with a reason for the user.
- `check_username(name, uid_of)`; raises `ValueError`.
- `apply_userconf(boot_dir) -> bool`; true if an account was set up.
- `clear_marker_if_changed(marker, shipped_hash, current_hash) -> bool`
- `main() -> 0`; it never fails the boot.

`/var/lib/neurokairos/default-password` (the marker, mode 0600) now holds the shipped
password hash. It was empty before. Its presence still means "ask for a new password".

`userconf.txt` is one line, `username:hash`, as in Raspberry Pi's documentation.

## Edge cases

| Case | Behavior |
| --- | --- |
| `userconf.txt` has a plain-text password, a bad name, or no colon | Not applied. `failed_userconf.txt` gives the reason without repeating the password. The default login still works. |
| Name belongs to a system account (`root`, `gpsd`) | Refused, same as above. |
| Windows line endings, BOM, trailing blank lines | Accepted. |
| `userconf` fails or only partly applies | Logged and reported in `failed_userconf.txt`. The marker stays. |
| Password set by any other route (`passwd`, editing `/etc/shadow`) | Marker cleared at next boot. |
| Account renamed without a password (Imager with SSH key only) | Marker stays, and the prompt works for the new name. |
| Marker is empty (made by an older image) | Left alone. |
| `userconf.txt` added to a card that is already in use | Applied at next boot. This is also the way back in after a lost password. |
| Golden image after a rename | `nk_sanitize.sh` resets the password of the current account and prints the login. |
| Golden image, host keys | `nk_sanitize.sh` emptied `/etc/machine-id`. systemd does not treat that as a first boot, so no host keys would be made and SSH would not start. It now writes `uninitialized`. |

## Tests

- `parse_userconf`, `check_username`, `apply_userconf` and the marker logic, with
  `userconf` faked.
- The shell scripts, run in a temporary directory with faked commands, for both the
  default name and a renamed account.
- The build wiring: every file a stage installs is staged by the workflow and by the
  local build steps, cloud-init is skipped in both, and the chrony step purges
  nothing that the base image needs.

## Checked against the real image

On a copy of the published `v0.2.0-rc9` sender image, with this branch's
`05-appliance` step applied and its arm64 programs run under QEMU user emulation:
the `firstrun.sh` that Imager 1.8.5 writes, `userconf.txt` (valid and plain-text),
and no customization at all, each followed by SSH logins to the image's own sshd.
All behaved as in "Done means". The unmodified image with Imager 1.8.5's settings
reproduced problems 1 and 2. `systemd-analyze verify` found no ordering problems.

Not checked: a full pi-gen build, a boot on Pi hardware, Imager's own dialog, and
Wi-Fi set in Imager.
