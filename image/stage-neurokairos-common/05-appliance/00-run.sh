#!/bin/bash -e

# Appliance basics on BOTH images: force the default user to set a new password
# at first login, show the IP/MAC on the HDMI console before login, and install
# the identity-sanitize tool. (SSH host keys are stripped by pi-gen and
# regenerated per-device on first boot, so each unit gets unique keys.)

install -m 755 files/nk_console_issue.sh "${ROOTFS_DIR}/usr/local/sbin/nk_console_issue.sh"
install -m 755 files/nk_sanitize.sh "${ROOTFS_DIR}/usr/local/sbin/nk_sanitize.sh"
install -m 644 files/nk-console-issue.service "${ROOTFS_DIR}/etc/systemd/system/nk-console-issue.service"
install -m 644 files/nk-console-issue.timer "${ROOTFS_DIR}/etc/systemd/system/nk-console-issue.timer"

# Force a password change on first login via a profile.d prompt instead of
# `chage -d 0`. Expiry over SSH re-asks for the current password and disconnects
# after the change; this doesn't. The prompt runs a small root helper
# (nk_set_password) through a scoped NOPASSWD sudoers rule, so it works even
# though this image's user does NOT have blanket passwordless sudo. A marker file
# arms it; the helper removes the marker once a new password is set, and refuses
# to run without it, so the standing grant is harmless afterward.
install -m 644 files/nk_first_login.sh "${ROOTFS_DIR}/etc/profile.d/nk-first-login.sh"
install -m 755 files/nk_set_password.sh "${ROOTFS_DIR}/usr/local/sbin/nk_set_password"
# The marker holds the shipped password's hash, so nk-login-setup can tell when
# the password was set some other way (Imager, userconf.txt) and disarm it.
install -d -m 755 "${ROOTFS_DIR}/var/lib/neurokairos"
marker="${ROOTFS_DIR}/var/lib/neurokairos/default-password"
awk -F: -v user="${FIRST_USER_NAME}" '$1 == user { print $2 }' \
  "${ROOTFS_DIR}/etc/shadow" > "$marker"
chmod 600 "$marker"
if [ ! -s "$marker" ]; then
  echo "error: no password hash found for user '${FIRST_USER_NAME}'" >&2
  exit 1
fi

# Apply a username and password chosen before first boot. Raspberry Pi Imager 1.x
# picks its format from the boot partition: a user-data file there means it writes
# cloud-init settings, which nothing on this image reads, so the seed files must
# not be present (the build skips pi-gen's cloud-init step).
if [ -e "${ROOTFS_DIR}/boot/firmware/user-data" ]; then
  echo "error: cloud-init seed files are on the boot partition." >&2
  echo "Create stage2/04-cloud-init/SKIP in pi-gen (see image/README.md)." >&2
  exit 1
fi
install -m 755 files/nk_login_setup.py "${ROOTFS_DIR}/usr/local/sbin/nk_login_setup.py"
install -m 644 files/nk-login-setup.service "${ROOTFS_DIR}/etc/systemd/system/nk-login-setup.service"

# Scoped NOPASSWD rule: the login account (UID 1000, whatever its name) may run
# only the password helper without a sudo password. sudoers files must be 0440
# and syntactically valid.
cat > "${ROOTFS_DIR}/etc/sudoers.d/010_nk-first-login" <<'SUDOERS'
# Allow the first-login prompt to set the initial password without a sudo
# password (the user hasn't set one yet). Scoped to the single helper, which is
# a no-op once the first-login marker is cleared.
#1000 ALL=(root) NOPASSWD: /usr/local/sbin/nk_set_password
SUDOERS
chmod 0440 "${ROOTFS_DIR}/etc/sudoers.d/010_nk-first-login"

on_chroot << EOF
# Fail the build if the sudoers drop-in is malformed rather than shipping a
# broken sudo config.
visudo -cf /etc/sudoers.d/010_nk-first-login
systemctl enable nk-console-issue.timer
systemctl enable nk-login-setup.service
EOF
