#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Install BaldurKeyboard.app, optional baldur-kbd-inject CLI, user Aqua LaunchAgent,
# and system LoginWindow LaunchAgent (enabling the virtual keyboard on both Boot
# Login Screen and Lock Screen).
#
# Usage:
#   ./install.sh [--app /path/to/BaldurKeyboard.app] [--no-launch-agent] [--no-loginwindow-agent]
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
APP_SRC=""
INSTALL_USER_AGENT=1
INSTALL_LOGINWINDOW_AGENT=1

while [ $# -gt 0 ]; do
    case "$1" in
        --app)
            if [ $# -lt 2 ]; then
                echo "--app requires a path argument" >&2
                exit 2
            fi
            APP_SRC="$2"
            shift 2
            ;;
        --no-launch-agent)
            INSTALL_USER_AGENT=0
            shift
            ;;
        --no-loginwindow-agent)
            INSTALL_LOGINWINDOW_AGENT=0
            shift
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

if [ -z "${APP_SRC}" ]; then
    if [ -d "${SCRIPT_DIR}/BaldurKeyboard.app" ]; then
        APP_SRC="${SCRIPT_DIR}/BaldurKeyboard.app"
    elif [ -d "${SCRIPT_DIR}/out/BaldurKeyboard.app" ]; then
        APP_SRC="${SCRIPT_DIR}/out/BaldurKeyboard.app"
    else
        APP_SRC="${SCRIPT_DIR}/BaldurKeyboard.app"
    fi
fi

if [ ! -d "${APP_SRC}" ]; then
    echo "BaldurKeyboard.app not found at: ${APP_SRC}" >&2
    echo "Extract baldur-keyboard-arm64.tar.gz or pass --app /path/to/BaldurKeyboard.app." >&2
    exit 1
fi

INJECT_SRC=""
if [ -f "${SCRIPT_DIR}/baldur-kbd-inject" ]; then
    INJECT_SRC="${SCRIPT_DIR}/baldur-kbd-inject"
elif [ -f "${SCRIPT_DIR}/out/baldur-kbd-inject" ]; then
    INJECT_SRC="${SCRIPT_DIR}/out/baldur-kbd-inject"
fi

USER_PLIST_SRC="${SCRIPT_DIR}/org.baldur.keyboard.plist"
LOGINWINDOW_PLIST_SRC="${SCRIPT_DIR}/org.baldur.keyboard.loginwindow.plist"
LOGINWINDOW_PLIST_DST="/Library/LaunchAgents/org.baldur.keyboard.loginwindow.plist"

echo "[1/4] Installing /Applications/BaldurKeyboard.app ..."
sudo rm -rf /Applications/BaldurKeyboard.app
sudo ditto "${APP_SRC}" /Applications/BaldurKeyboard.app
sudo chown -R root:wheel /Applications/BaldurKeyboard.app

if [ -n "${INJECT_SRC}" ]; then
    echo "[2/4] Installing /usr/local/bin/baldur-kbd-inject ..."
    sudo install -d -o root -g wheel -m 0755 /usr/local/bin
    sudo install -o root -g wheel -m 0755 "${INJECT_SRC}" /usr/local/bin/baldur-kbd-inject
else
    echo "[2/4] baldur-kbd-inject not present next to install.sh; skipping CLI install."
fi

if [ "${INSTALL_USER_AGENT}" -eq 1 ] && [ -f "${USER_PLIST_SRC}" ]; then
    echo "[3/4] Installing user Aqua LaunchAgent ~/Library/LaunchAgents/org.baldur.keyboard.plist ..."
    mkdir -p "${HOME}/Library/LaunchAgents"
    cp "${USER_PLIST_SRC}" "${HOME}/Library/LaunchAgents/org.baldur.keyboard.plist"
    chmod 0644 "${HOME}/Library/LaunchAgents/org.baldur.keyboard.plist"
    launchctl bootout "gui/$(id -u)/org.baldur.keyboard" 2>/dev/null || true
    launchctl bootstrap "gui/$(id -u)" "${HOME}/Library/LaunchAgents/org.baldur.keyboard.plist" || open /Applications/BaldurKeyboard.app
else
    echo "[3/4] Skipping user Aqua LaunchAgent."
fi

if [ "${INSTALL_LOGINWINDOW_AGENT}" -eq 1 ] && [ -f "${LOGINWINDOW_PLIST_SRC}" ]; then
    echo "[4/4] Installing system LoginWindow LaunchAgent ${LOGINWINDOW_PLIST_DST} ..."
    sudo install -d -o root -g wheel -m 0755 /Library/LaunchAgents
    sudo install -o root -g wheel -m 0644 "${LOGINWINDOW_PLIST_SRC}" "${LOGINWINDOW_PLIST_DST}"
else
    echo "[4/4] Skipping system LoginWindow LaunchAgent."
fi

echo "Done! BaldurKeyboard.app installed (Aqua + LoginWindow)."
