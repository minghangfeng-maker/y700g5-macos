#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
APP_SRC="${1:-${SCRIPT_DIR}/BaldurWinHabits.app}"
if [ ! -d "${APP_SRC}" ]; then
    echo "BaldurWinHabits.app not found at: ${APP_SRC}" >&2
    exit 1
fi
echo "[1/2] Installing /Applications/BaldurWinHabits.app ..."
sudo rm -rf /Applications/BaldurWinHabits.app
sudo ditto "${APP_SRC}" /Applications/BaldurWinHabits.app
sudo chown -R root:wheel /Applications/BaldurWinHabits.app
echo "[2/2] Reloading ~/Library/LaunchAgents/org.baldur.winhabits.plist ..."
mkdir -p "${HOME}/Library/LaunchAgents"
cp "${SCRIPT_DIR}/org.baldur.winhabits.plist" "${HOME}/Library/LaunchAgents/org.baldur.winhabits.plist"
chmod 0644 "${HOME}/Library/LaunchAgents/org.baldur.winhabits.plist"
launchctl bootout "gui/$(id -u)/org.baldur.winhabits" 2>/dev/null || true
launchctl bootstrap "gui/$(id -u)" "${HOME}/Library/LaunchAgents/org.baldur.winhabits.plist"
echo "Done! BaldurWinHabits v3 installed and running."
