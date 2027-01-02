#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Install BaldurControl.app, verified root privilege helper, optional narrowly-scoped sudoers rule,
# and optional LaunchAgent for auto-start on login.
#
# Usage:
#   ./install.sh [--app /path/to/BaldurControl.app] [--install-sudoers | --no-sudoers] [--no-launch-agent]
#
# Security defaults:
#   - Passwordless sudoers is OFF by default (--no-sudoers); pass --install-sudoers to opt in.
#   - Helper installs to /Library/PrivilegedHelperTools/org.baldur.control.helper after verifying
#     every ancestor directory component is root-owned, non-symlink, and non-group/other-writable.
#   - Sudoers rule is always removed FIRST before touching or migrating the helper binary.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
APP_SRC=""
INSTALL_SUDOERS=0
INSTALL_AGENT=1

HELPER_DIR="/Library/PrivilegedHelperTools"
HELPER_DST="${HELPER_DIR}/org.baldur.control.helper"
LEGACY_HELPER="/usr/local/libexec/baldur-control-helper"
SUDOERS_DIR="/private/etc/sudoers.d"
SUDOERS_DST="${SUDOERS_DIR}/baldur-control"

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
        --install-sudoers)
            INSTALL_SUDOERS=1
            shift
            ;;
        --no-sudoers)
            INSTALL_SUDOERS=0
            shift
            ;;
        --no-launch-agent)
            INSTALL_AGENT=0
            shift
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

# Align default app path across both tarball layout (./BaldurControl.app) and build.sh layout (./out/BaldurControl.app).
if [ -z "${APP_SRC}" ]; then
    if [ -d "${SCRIPT_DIR}/BaldurControl.app" ]; then
        APP_SRC="${SCRIPT_DIR}/BaldurControl.app"
    elif [ -d "${SCRIPT_DIR}/out/BaldurControl.app" ]; then
        APP_SRC="${SCRIPT_DIR}/out/BaldurControl.app"
    else
        APP_SRC="${SCRIPT_DIR}/BaldurControl.app"
    fi
fi

if [ ! -d "${APP_SRC}" ]; then
    echo "BaldurControl.app not found at: ${APP_SRC}" >&2
    echo "Build it first with build.sh or extract baldur-control-arm64.tar.gz." >&2
    exit 1
fi

HELPER_SRC="${SCRIPT_DIR}/baldur-control-helper"
if [ ! -f "${HELPER_SRC}" ]; then
    HELPER_SRC="${APP_SRC}/Contents/Resources/baldur-control-helper"
fi
if [ ! -f "${HELPER_SRC}" ]; then
    echo "baldur-control-helper not found next to install.sh or inside ${APP_SRC}" >&2
    exit 1
fi
PLIST_SRC="${SCRIPT_DIR}/org.baldur.control.plist"

verify_root_secure_dir() {
    local dir="$1"
    if [ -L "${dir}" ] || [ ! -d "${dir}" ]; then
        echo "Security check failed: ${dir} is missing or a symlink" >&2
        exit 1
    fi
    local uid perm
    uid="$(stat -f '%u' "${dir}")"
    perm="$(stat -f '%Lp' "${dir}")"
    if [ "${uid}" != "0" ]; then
        echo "Security check failed: ${dir} is owned by uid ${uid} (expected 0)" >&2
        exit 1
    fi
    # Reject group-write (0020) or other-write (0002) bits.
    if [ $(( 8#${perm} & 0022 )) -ne 0 ]; then
        echo "Security check failed: ${dir} has unsafe mode ${perm} (group/other writable)" >&2
        exit 1
    fi
}

STAGE_HELPER_DIR=""
STAGE_SUDO_DIR=""
cleanup() {
    if [ -n "${STAGE_HELPER_DIR}" ]; then
        sudo rm -rf "${STAGE_HELPER_DIR}" 2>/dev/null || true
    fi
    if [ -n "${STAGE_SUDO_DIR}" ]; then
        sudo rm -rf "${STAGE_SUDO_DIR}" 2>/dev/null || true
    fi
}
trap cleanup EXIT

echo "[1/4] Removing any existing sudoers rule first & installing /Applications/BaldurControl.app ..."
sudo rm -f "${SUDOERS_DST}"
sudo rm -f "${LEGACY_HELPER}"
sudo rm -rf /Applications/BaldurControl.app
sudo ditto "${APP_SRC}" /Applications/BaldurControl.app
sudo chown -R root:wheel /Applications/BaldurControl.app

echo "[2/4] Verifying parent directories & staging root helper ${HELPER_DST} ..."
verify_root_secure_dir "/"
verify_root_secure_dir "/Library"
if [ ! -e "${HELPER_DIR}" ]; then
    sudo install -d -o root -g wheel -m 0755 "${HELPER_DIR}"
fi
verify_root_secure_dir "${HELPER_DIR}"

# Stage helper inside a root-owned 0700 temp directory on the same filesystem, then move atomically.
STAGE_HELPER_DIR="$(sudo mktemp -d "${HELPER_DIR}/.baldur-stage.XXXXXX")"
sudo chmod 0700 "${STAGE_HELPER_DIR}"
sudo chown root:wheel "${STAGE_HELPER_DIR}"
sudo install -o root -g wheel -m 0755 "${HELPER_SRC}" "${STAGE_HELPER_DIR}/org.baldur.control.helper"
sudo mv -f "${STAGE_HELPER_DIR}/org.baldur.control.helper" "${HELPER_DST}"
sudo rmdir "${STAGE_HELPER_DIR}"
STAGE_HELPER_DIR=""

if [ "${INSTALL_SUDOERS}" -eq 1 ]; then
    echo "[3/4] Staging & verifying narrowly-scoped ${SUDOERS_DST} (--install-sudoers) ..."
    verify_root_secure_dir "/private"
    verify_root_secure_dir "/private/etc"
    if [ ! -e "${SUDOERS_DIR}" ]; then
        sudo install -d -o root -g wheel -m 0755 "${SUDOERS_DIR}"
    fi
    verify_root_secure_dir "${SUDOERS_DIR}"

    # Stage sudoers inside a root-owned 0700 dot-prefixed temp dir on the same filesystem,
    # validate that exact file with visudo -cf, then atomically rename into place.
    STAGE_SUDO_DIR="$(sudo mktemp -d "${SUDOERS_DIR}/.baldur-stage.XXXXXX")"
    sudo chmod 0700 "${STAGE_SUDO_DIR}"
    sudo chown root:wheel "${STAGE_SUDO_DIR}"
    STAGE_SUDO_FILE="${STAGE_SUDO_DIR}/baldur-control"

    sudo tee "${STAGE_SUDO_FILE}" >/dev/null <<EOF
# Narrowly scoped privilege boundary for BaldurControl.app:
# Allows %admin users to toggle integer-only charge/power sysctls without repeated prompts.
# switch-android uses PMIC SDAM one-shot reboot (zero boot_a writes) and always requires admin auth.
%admin ALL=(root) NOPASSWD: ${HELPER_DST} set-charge-limit 0, ${HELPER_DST} set-charge-limit [5-9][0-9], ${HELPER_DST} set-charge-limit 100, ${HELPER_DST} set-bypass [01], ${HELPER_DST} set-profile [012], ${HELPER_DST} set-internal-backlight [01]
EOF
    sudo chown root:wheel "${STAGE_SUDO_FILE}"
    sudo chmod 0440 "${STAGE_SUDO_FILE}"

    if ! sudo /usr/sbin/visudo -cf "${STAGE_SUDO_FILE}"; then
        echo "Error: visudo syntax check failed; aborting sudoers installation." >&2
        exit 1
    fi
    sudo mv -f "${STAGE_SUDO_FILE}" "${SUDOERS_DST}"
    sudo rmdir "${STAGE_SUDO_DIR}"
    STAGE_SUDO_DIR=""
else
    echo "[3/4] Skipping passwordless sudoers (default safe mode; pass --install-sudoers to opt in)."
fi

if [ "${INSTALL_AGENT}" -eq 1 ] && [ -f "${PLIST_SRC}" ]; then
    echo "[4/4] Installing user LaunchAgent ~/Library/LaunchAgents/org.baldur.control.plist ..."
    mkdir -p "${HOME}/Library/LaunchAgents"
    cp "${PLIST_SRC}" "${HOME}/Library/LaunchAgents/org.baldur.control.plist"
    chmod 0644 "${HOME}/Library/LaunchAgents/org.baldur.control.plist"
    launchctl bootout "gui/$(id -u)/org.baldur.control" 2>/dev/null || true
    launchctl bootstrap "gui/$(id -u)" "${HOME}/Library/LaunchAgents/org.baldur.control.plist" || open /Applications/BaldurControl.app
else
    echo "[4/4] Skipping LaunchAgent (--no-launch-agent). Launch manually: open /Applications/BaldurControl.app"
fi

echo "Done! BaldurControl.app installed."
