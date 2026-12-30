#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Build & sign 4 KiB arm64e BaldurControl.app for macOS 27.3 on TB323FU.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
OUT_DIR="${1:-${SCRIPT_DIR}/out}"
APP="${OUT_DIR}/BaldurControl.app"

mkdir -p "${APP}/Contents/MacOS" "${APP}/Contents/Resources"
cp "${SCRIPT_DIR}/Info.plist" "${APP}/Contents/Info.plist"
cp "${SCRIPT_DIR}/baldur-control-helper" "${APP}/Contents/Resources/baldur-control-helper"
chmod 0755 "${APP}/Contents/Resources/baldur-control-helper"

clang \
  -arch arm64e \
  -mmacosx-version-min=15.0 \
  -O2 \
  -Wall -Wextra -Werror \
  -fobjc-arc \
  -fstack-protector-strong \
  -I"${SCRIPT_DIR}" \
  -framework AppKit \
  -framework Foundation \
  -framework CoreFoundation \
  -framework CoreGraphics \
  -framework IOKit \
  "${SCRIPT_DIR}/BaldurTelemetry.m" \
  "${SCRIPT_DIR}/BaldurDisplayMode.m" \
  "${SCRIPT_DIR}/BaldurPrivileged.m" \
  "${SCRIPT_DIR}/BaldurPopoverController.m" \
  "${SCRIPT_DIR}/main.m" \
  -o "${APP}/Contents/MacOS/BaldurControl"

chmod 0755 "${APP}/Contents/MacOS/BaldurControl"

codesign --force --sign - --pagesize 4096 --identifier org.baldur.control "${APP}"
codesign --verify --deep --strict --verbose=2 "${APP}"

echo "--- Binary info ---"
file "${APP}/Contents/MacOS/BaldurControl"
codesign -dvvv "${APP}" 2>&1 | grep -E "Identifier=|Format=|Page size=|Signature size=|CDHash=" || true
