#!/usr/bin/env bash
#
# Build the baldurPkg UEFI firmware (Phase 1, Phase 2, or Phase 3) inside the
# y700g5-uefi-builder container and stage the artifacts in out/uefi/ and out/stage0/.
#
# Usage:
#   PHASE=1 ./scripts/build-uefi.sh RELEASE
#   PHASE=2 ./scripts/build-uefi.sh RELEASE
#   PHASE=3 ./scripts/build-uefi.sh RELEASE
#   ./scripts/build-uefi.sh RELEASE 3          # positional phase
#   ./scripts/build-uefi.sh RELEASE --phase 3
#
# Phase 1 (default): FV-embedded 4 MiB FAT16 UniXNU menu (BaldurRamDiskDxe),
#                    out/uefi/SILICIUM_UEFI-RELEASE.fd (+ phase1 alias)
# Phase 2          : BaldurPayloadDxe (boot_a embedded payload channel, no
#                    Phase-1 FAT16), out/uefi/SILICIUM_UEFI-phase2-RELEASE.fd
# Phase 3          : Stage 0 + BaldurUfsEspDxe + BaldurBootBridgeDxe (LUN 0
#                    baldur_esp ESP boot), out/uefi/SILICIUM_UEFI-esp-RELEASE.fd
#                    + out/uefi/BaldurBootShim-esp.bin + out/stage0/stage0.bin
#
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MU="$ROOT/upstream/Mu-Silicium"

TARGET="RELEASE"
PHASE="${PHASE:-1}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --phase)       PHASE="${2:-}"; shift 2 ;;
    --phase=*)     PHASE="${1#*=}"; shift ;;
    RELEASE|DEBUG) TARGET="$1"; shift ;;
    1|2|3)         PHASE="$1"; shift ;;
    *) echo "ERROR: unknown argument: $1" >&2; exit 2 ;;
  esac
done

if [[ "$PHASE" != "1" && "$PHASE" != "2" && "$PHASE" != "3" ]]; then
  echo "ERROR: PHASE must be 1, 2, or 3 (got '$PHASE')" >&2
  exit 2
fi

echo "[*] building baldurPkg: TARGET=$TARGET PHASE=$PHASE"

mkdir -p "$ROOT/out/uefi" "$ROOT/out/stage0"

# Generate deterministic 4 MiB FAT16 Phase-1 UniXNU menu payload embedded in FVMAIN.
# NOTE: only "reset" and "shutdown" are valid UniXNU action types -- the old
# "fastboot" entry rendered as a red error line at the bottom of the screen.
cat > "$ROOT/out/uefi/unixnu-phase1.toml" <<'EOF'
version = 1
[boot]
timeout = -1
default = "reset"
[ui]
title = "Y700 Gen 5 (TB323FU / baldur) UniXNU Phase 1"
[kits]
autoload = false

[[entry]]
id = "reset"
title = "Restart Device"
type = "action"
action = "reset"

[[entry]]
id = "shutdown"
title = "Power Off"
type = "action"
action = "shutdown"
EOF

# Sync clean-room board package into Mu-Silicium workspace
mkdir -p "$MU/Platforms/Lenovo"
rm -rf "$MU/Platforms/Lenovo/baldurPkg"
cp -a "$ROOT/firmware/Platforms/Lenovo/baldurPkg" "$MU/Platforms/Lenovo/baldurPkg"
if [ -f "$ROOT/firmware/Stage0/handoff.h" ]; then
  cp -f "$ROOT/firmware/Stage0/handoff.h" "$MU/Platforms/Lenovo/baldurPkg/Include/Stage0Handoff.h"
fi
mkdir -p "$MU/Platforms/Lenovo/baldurPkg/Payload"
cp -a "$ROOT/firmware/Configs/baldur.toml" "$MU/Resources/Configs/baldur.toml"

# Ensure UniXNU symlink exists inside Mu-Silicium (container mounts $ROOT at /work)
ln -sfn /work/upstream/UniXNU "$MU/UniXNU"

# Idempotently apply baldur DarwinBoot patches (LZMA kernel expansion)
DARWINBOOT_C="$ROOT/upstream/UniXNU/drivers/DarwinBoot/DarwinBootPkg/Driver/DarwinBoot.c"
if [ -f "$DARWINBOOT_C" ] && ! grep -q "ExpandLzmaKernel" "$DARWINBOOT_C"; then
  echo "[*] Applying firmware/patches/darwinboot/0001-darwinboot-lzma-kernel.patch..."
  patch -p1 -d "$ROOT/upstream/UniXNU/drivers/DarwinBoot" \
    < "$ROOT/firmware/patches/darwinboot/0001-darwinboot-lzma-kernel.patch"
fi

read -r -d '' INNER <<'EOF' || true
set -euo pipefail
git config --global --add safe.directory '*'

if [ "${BALDUR_PHASE}" = "1" ]; then
  # 1. Create 4 MiB FAT16 Phase-1 menu image for BaldurRamDiskDxe
  rm -f Platforms/Lenovo/baldurPkg/Payload/phase1-menu.img
  truncate -s 4194304 Platforms/Lenovo/baldurPkg/Payload/phase1-menu.img
  mformat -i Platforms/Lenovo/baldurPkg/Payload/phase1-menu.img -v BALDURP1 ::
  mmd -i Platforms/Lenovo/baldurPkg/Payload/phase1-menu.img ::/EFI ::/EFI/UniXNU
  mcopy -i Platforms/Lenovo/baldurPkg/Payload/phase1-menu.img /work/out/uefi/unixnu-phase1.toml ::/EFI/UniXNU/unixnu.toml
  mdir -i Platforms/Lenovo/baldurPkg/Payload/phase1-menu.img ::/EFI/UniXNU
else
  # Phase 2: no Phase-1 FAT16 blob in the FV (frees ~4 MiB of FV space)
  rm -f Platforms/Lenovo/baldurPkg/Payload/phase1-menu.img
fi

# 2. Ensure EDK2 extdeps are present
if [ ! -f Mu_Basecore/CryptoPkg/Binaries/onecrypto-bin_extdep/extdep_state.yaml ] || [ ! -f Mu_Basecore/BaseTools/Bin/Mu-Basetools_extdep/extdep_state.yaml ]; then
  python3 Platforms/Lenovo/baldurPkg/DeviceBuild.py --update
fi

# 3. Build baldurPkg UEFI FD (BALDUR_PHASE reaches the DSC/FDF as -D BALDUR_PHASE)
if [ "${BALDUR_CLEAN}" = "1" ]; then
  python3 build_uefi.py -d baldur -r "${TARGET}" -c
else
  python3 build_uefi.py -d baldur -r "${TARGET}"
fi

# 4. Compile relocatable ARM64 BaldurBootShim (+ Stage 0 in Phase 3).
#    Phase 2 shim carries EMBEDDED_PAYLOAD_SIZE and is compiled by
#    scripts/pack-phase2-boot.py once the payload size is known.
if [ "${BALDUR_PHASE}" = "1" ]; then
  clang --target=aarch64-linux-gnu -c /work/firmware/BootShim/BootShim.S \
    -o /work/out/uefi/BaldurBootShim.elf -DFD_BASE=0xc6900000 -DFD_SIZE=0x300000
  llvm-objcopy -O binary /work/out/uefi/BaldurBootShim.elf /work/out/uefi/BaldurBootShim.bin
  llvm-nm -n /work/out/uefi/BaldurBootShim.elf
elif [ "${BALDUR_PHASE}" = "3" ]; then
  clang --target=aarch64-linux-gnu -c /work/firmware/BootShim/BootShim.S \
    -o /work/out/uefi/BaldurBootShim-esp.elf -DFD_BASE=0xc6900000 -DFD_SIZE=0x300000
  llvm-objcopy -O binary /work/out/uefi/BaldurBootShim-esp.elf /work/out/uefi/BaldurBootShim-esp.bin
  llvm-nm -n /work/out/uefi/BaldurBootShim-esp.elf
  # Build Stage 0 flat binary with zero-reloc / .text-only / zero-SIMD checks
  make -C /work/firmware/Stage0 OUT=/work/out/stage0 clean all
  cp -f /work/out/stage0/stage0.bin /work/out/uefi/stage0.bin
fi
EOF

echo "[*] Building baldurPkg ($TARGET, PHASE=$PHASE) + BaldurBootShim inside y700g5-uefi-builder Docker container..."
docker run --rm \
  --network host \
  -u "$(id -u):$(id -g)" \
  -v "$ROOT:/work" \
  -w /work/upstream/Mu-Silicium \
  -e HOME=/tmp \
  -e http_proxy="${http_proxy:-}" -e https_proxy="${https_proxy:-}" \
  -e HTTP_PROXY="${HTTP_PROXY:-}" -e HTTPS_PROXY="${HTTPS_PROXY:-}" \
  -e CLANG_BIN=/usr/bin/ \
  -e CLANGPDB_AARCH64_PREFIX=aarch64-linux-gnu- \
  -e BALDUR_PHASE="$PHASE" \
  -e TARGET="$TARGET" \
  -e BALDUR_CLEAN="${CLEAN:-0}" \
  y700g5-uefi-builder:latest \
  bash -lc "$INNER"

FD_SRC="$MU/Build/baldurPkg/${TARGET}_CLANGPDB/FV/SILICIUM_UEFI.fd"

if [ "$PHASE" = "1" ]; then
  cp -v "$FD_SRC" "$ROOT/out/uefi/SILICIUM_UEFI-${TARGET}.fd"
  cp -v "$FD_SRC" "$ROOT/out/uefi/SILICIUM_UEFI-phase1-${TARGET}.fd"
  if [ -f "$MU/Mu-baldur.img" ]; then
    cp -v "$MU/Mu-baldur.img" "$ROOT/out/uefi/Mu-baldur-${TARGET}.img"
  fi
elif [ "$PHASE" = "2" ]; then
  cp -v "$FD_SRC" "$ROOT/out/uefi/SILICIUM_UEFI-phase2-${TARGET}.fd"
  cp -v "$FD_SRC" "$ROOT/out/uefi/SILICIUM_UEFI-${TARGET}-phase2.fd"
else
  cp -v "$FD_SRC" "$ROOT/out/uefi/SILICIUM_UEFI-esp-${TARGET}.fd"
  cp -v "$FD_SRC" "$ROOT/out/uefi/SILICIUM_UEFI-phase3-${TARGET}.fd"
fi

ls -lh "$ROOT/out/uefi/" | grep -E 'SILICIUM_UEFI|BaldurBootShim|stage0' || true
ls -lh "$ROOT/out/stage0/stage0.bin" 2>/dev/null || true
