#!/bin/bash -e

# Wipe machine-specific identity so the running system can be turned into a
# clean golden image, then power off. Run as root: sudo nk_sanitize.sh
#
# Removes: SSH host keys (regenerated on next boot), machine-id, the status
# agent's saved name + web password, discovered NTP sources, chrony drift, and
# rotates the journal. Resets the login password back to the default and re-arms
# the first-login prompt so the next first boot forces a new one.

if [[ $EUID -ne 0 ]]; then echo "run as root" >&2; exit 1; fi

echo "Sanitizing NeuroKairos machine identity..."
systemctl stop irig-sender chrony nk-status-agent 2>/dev/null || true

# Restore the default password and re-arm the first-login change prompt. The
# account keeps its name if it was renamed; it can't be renamed back while the
# user running this is logged in. The marker holds the default password's hash,
# so nk_login_setup.py can tell when it has been changed.
login="$(getent passwd 1000 | cut -d: -f1)"
if ! echo "${login}:neurokairos" | chpasswd; then
    echo "Could not reset the password for '${login}'; not powering off." >&2
    exit 1
fi
mkdir -p /var/lib/neurokairos
rm -f /var/lib/neurokairos/default-password
(umask 077; getent shadow "$login" | cut -d: -f2 > /var/lib/neurokairos/default-password)

rm -f /etc/ssh/ssh_host_*                                   # regenerated on next boot
rm -f /var/lib/neurokairos/agent-auth /var/lib/neurokairos/name
rm -f /etc/chrony/sources.d/neurokairos.sources
rm -f /var/lib/chrony/chrony.drift
# Not just emptied: systemd treats an empty machine-id as "not the first boot",
# and then no SSH host keys would be generated and sshd could not start.
echo uninitialized > /etc/machine-id
rm -f /var/lib/dbus/machine-id

journalctl --rotate 2>/dev/null || true
journalctl --vacuum-time=1s 2>/dev/null || true

echo "Login on the new image: ${login} / neurokairos"
echo "Done. Powering off — the SD card is now safe to image."
poweroff
