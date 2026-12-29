#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Cleanly uninstall BaldurControl.app, LaunchAgent, sudoers entry (removed FIRST), and root helper.
set -euo pipefail

# Remove sudoers entry FIRST before touching any helper binary.
sudo rm -f /etc/sudoers.d/baldur-control

launchctl bootout "gui/$(id -u)/org.baldur.control" 2>/dev/null || true
rm -f "${HOME}/Library/LaunchAgents/org.baldur.control.plist"
killall BaldurControl 2>/dev/null || true

sudo rm -rf /Applications/BaldurControl.app
sudo rm -f /Library/PrivilegedHelperTools/org.baldur.control.helper
sudo rm -f /usr/local/libexec/baldur-control-helper

echo "BaldurControl uninstalled."
