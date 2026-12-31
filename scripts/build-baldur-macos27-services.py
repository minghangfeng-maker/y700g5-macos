#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build BALDUR macOS 27.3 OS services archive (libBaldurMacos27Services.a).

Compiles deferred AppleKeyStoreState, SoftwareAES, NativeSoftGpu, plus
BaldurEthernet (en0 for clocksyncd/WindowServer) and Macos27Services.cpp.
"""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from baldur_archive_util import (
    build_compile_cmd,
    coalesce_weak_for_fixup_chains,
    defer_constructor,
    load_compile_record,
    load_helper,
    pack_archive_and_invalidate,
    resolve_context,
)


def main() -> None:
    device, tree, framework, _ = resolve_context()
    target = load_helper("kernel_target", framework / "scripts/kernel_target.py")
    record = load_compile_record(tree, "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json")
    c_record = load_compile_record(tree, "bsd/DEVELOPMENT/bsd_init.o.json")

    aes_dir = framework / "drivers/SoftwareAES"
    if not aes_dir.is_dir():
        raise SystemExit(f"Initialize framework submodule before build: {aes_dir}")

    output = tree / "build/baldur-macos27-services"
    output.mkdir(parents=True, exist_ok=True)

    # Generate build-local OriginalAESABI.h & NativeAES.cpp bound dynamically to live IOAESAccelerator.
    orig_abi = (aes_dir / "OriginalAESABI.h").read_text()
    abi_text = (
        orig_abi.replace(
            "class IOCryptoAccelerator : public IOService {",
            'class __attribute__((visibility("hidden"))) IOCryptoAccelerator : public IOService {',
            1,
        )
        .replace(
            "class IOAESAccelerator : public IOCryptoAccelerator {",
            'class __attribute__((visibility("hidden"))) IOAESAccelerator : public IOCryptoAccelerator {',
            1,
        )
        .replace(
            "OSDeclareDefaultStructors(IOCryptoAccelerator)",
            "protected:\n  IOCryptoAccelerator(const OSMetaClass *meta) : IOService(meta) {}\n  ~IOCryptoAccelerator() override = default;",
            1,
        )
        .replace(
            "OSDeclareDefaultStructors(IOAESAccelerator)",
            "protected:\n  IOAESAccelerator(const OSMetaClass *meta) : IOCryptoAccelerator(meta) { memset(originalFields, 0, sizeof(originalFields)); }\n  ~IOAESAccelerator() override = default;",
            1,
        )
    )
    for decl in (
        "bool start(IOService *) override;",
        "IOWorkLoop *getWorkLoop() const override;",
        "IOReturn callPlatformFunction(const OSSymbol *, bool, void *, void *, void *, void *) override;",
        "virtual const char *getAlgorithmName();",
        "const char *getAlgorithmName() override;",
        "virtual IOReturn performAES(void *, void *, task_t, unsigned long long, IOAESIV *,\n                             IOAESOperation, IOAESKeyData *, IOAESCompletion, void *);",
        "virtual IOReturn performAES(IOMemoryDescriptor *, IOMemoryDescriptor *, unsigned long long,\n                             IOAESIV *, IOAESOperation, IOAESKeyData *, unsigned long long,\n                             unsigned long long, IOAESCompletion, void *);",
        "virtual bool isKeySupported(unsigned);",
        "virtual unsigned getSupportedOptions();",
        "virtual IOReturn performAESQuantum(IOAESAcceleratorCommand *);",
        "virtual void completeAESQuantum(IOAESAcceleratorCommand *);",
        "virtual IOReturn performImmediateAES(IOAESAcceleratorCommand *);",
        "virtual void disableHardwareKey(unsigned);",
        "virtual void createSpecialKeys();",
        "virtual IOReturn _queueLocked(IOAESAcceleratorCommand *);",
        "virtual void _startCommand();",
        "virtual void _completeAES(IOAESAcceleratorCommand *);",
    ):
        if decl not in abi_text:
            raise SystemExit(f"OriginalAESABI.h changed; missing: {decl}")
        abi_text = abi_text.replace(decl, decl[:-1] + " = 0;")
    (output / "OriginalAESABI.h").write_text(abi_text)

    orig_aes = (aes_dir / "NativeAES.cpp").read_text()
    anchor_methods = (
        "  IOReturn performAES(IOMemoryDescriptor *, IOMemoryDescriptor *, unsigned long long,\n"
        "                     IOAESIV *, IOAESOperation, IOAESKeyData *, unsigned long long,\n"
        "                     unsigned long long, IOAESCompletion, void *) override;"
    )
    hw_overrides = anchor_methods + """
  IOReturn performAESQuantum(IOAESAcceleratorCommand *) override { return kIOReturnUnsupported; }
  void completeAESQuantum(IOAESAcceleratorCommand *) override {}
  IOReturn performImmediateAES(IOAESAcceleratorCommand *) override { return kIOReturnUnsupported; }
  void disableHardwareKey(unsigned) override {}
  void createSpecialKeys() override {}
  IOReturn _queueLocked(IOAESAcceleratorCommand *) override { return kIOReturnUnsupported; }
  void _startCommand() override {}
  void _completeAES(IOAESAcceleratorCommand *) override {}"""
    macro_aes = "OSDefineMetaClassAndStructors(NativeAES, IOAESAccelerator)"
    aes_binding = """extern "C" const OSMetaClass *native_baldur_aes_parent(void);
NativeAES::MetaClass NativeAES::gMetaClass;
const OSMetaClass * const NativeAES::metaClass = &NativeAES::gMetaClass;
const OSMetaClass * const NativeAES::superClass = &IOService::gMetaClass;
NativeAES::NativeAES(const OSMetaClass *meta) : IOAESAccelerator(meta) {}
NativeAES::~NativeAES() {}
const OSMetaClass *NativeAES::getMetaClass() const { return &gMetaClass; }
NativeAES::MetaClass::MetaClass()
    : OSMetaClass("NativeAES", native_baldur_aes_parent(), sizeof(NativeAES)) {}
OSDefineBasicStructors(NativeAES, IOAESAccelerator)
OSDefineOperatorMethods(NativeAES)
extern "C" IOService *native_aes_allocate(void) { return OSTypeAlloc(NativeAES); }"""
    gen_aes = output / "NativeAES.cpp"
    gen_aes.write_text(
        orig_aes.replace(anchor_methods, hw_overrides, 1).replace(macro_aes, aes_binding, 1)
    )

    # Generate BaldurEthernetSlots.h from 26C5035r IONetworkingFamily ABI fixture.
    eth_abi = json.loads((device / "scripts/net-ether-26C5035r.json").read_text())
    eth_slots = eth_abi["slots"]
    eth_bindings = eth_abi["bindings"]
    eth_divs = ", ".join(f"{int(d, 16):#06x}" for _, d in eth_slots)
    (output / "BaldurEthernetSlots.h").write_text(
        "#pragma once\n"
        "#include <stdint.h>\n"
        f'#define BALDUR_ETH_METACLASS_VA {int(eth_bindings["__ZN20IOEthernetController10gMetaClassE"], 16):#x}ULL\n'
        f'#define BALDUR_ETH_VTABLE_VA {int(eth_abi["vtable"], 16):#x}ULL\n'
        f'#define BALDUR_ETH_C2_VA {int(eth_bindings["__ZN20IOEthernetControllerC2EPK11OSMetaClass"], 16):#x}ULL\n'
        f'#define BALDUR_ETH_INSTANCE_SIZE {int(eth_abi["instance_size"], 16):#x}U\n'
        f"#define BALDUR_ETH_SLOT_COUNT {len(eth_slots)}U\n"
        f"static const uint16_t baldur_eth_slot_diversity[{len(eth_slots)}] = {{ {eth_divs} }};\n"
    )

    svc_dir = device / "package/BaldurMacos27Services"
    acm_dir = svc_dir / "acm"
    bt_dir = svc_dir / "bt"
    power_dir = svc_dir / "power"
    pmic_dir = svc_dir / "pmic"
    dp_dir = svc_dir / "dp"
    audio_dir = svc_dir / "audio"
    video_dir = svc_dir / "video"
    video_vt_dir = video_dir / "vt"
    turnip_gpu_dir = device / "package/BaldurTurnipGpu"
    wifi_vendor = device / "package/BaldurWifi/vendor"
    touch_dir = device / "package/BaldurTouch"
    includes = [output, svc_dir, acm_dir, bt_dir, power_dir, pmic_dir, dp_dir, audio_dir, video_dir, video_vt_dir, turnip_gpu_dir, wifi_vendor, touch_dir, aes_dir, tree / ".cache/xnu-work/osfmk", tree / ".cache/xnu-work/libkern"]
    sources = [
        (svc_dir / "BaldurKeyStore.cpp", [], False),
        (svc_dir / "BaldurFairPlayIdentity.cpp", [], False),
        (gen_aes, ["-DNATIVE_AES_DARWIN26=1"], False),
        (svc_dir / "BaldurEthernet.cpp", [], False),
        (svc_dir / "BaldurAddonFw.cpp", [], False),
        (svc_dir / "BaldurSysCfg.cpp", [], False),
        (acm_dir / "MinimalAppleACMRegistry.c", [], True),
        (acm_dir / "MinimalAppleACMProbe.cpp", [], False),
        (acm_dir / "BaldurAcmHooks.cpp", [], False),
        (acm_dir / "MinimalAppleACM.cpp", [], False),
        (bt_dir / "qbt_tty.c", ["-Wno-sign-compare", "-Wno-missing-designated-field-initializers"], True),
        (bt_dir / "BaldurBtFirmware.c", [], True),
        (bt_dir / "BaldurBtPower.cpp", [], False),
        (bt_dir / "BaldurBluetooth.cpp", [], False),
        (power_dir / "BaldurBacklight.cpp", [], False),
        (power_dir / "BaldurAppleSmc.cpp", [], False),
        (power_dir / "BaldurPlatformPower.cpp", [], False),
        (power_dir / "BaldurBootSwitch.c", [], True),
        (power_dir / "BaldurSdam.cpp", [], False),
        (power_dir / "BaldurCpuFreq.cpp", [], False),
        (power_dir / "BaldurButtons.cpp", [], False),
        (power_dir / "BaldurSleep.cpp", [], False),
        (pmic_dir / "QcomSmem.c", [], True),
        (pmic_dir / "QcomSmp2p.c", [], True),
        (pmic_dir / "QcomGlink.c", [], True),
        (pmic_dir / "ShengBattmgr.c", [], True),
        (pmic_dir / "BaldurPmicGlue.cpp", [], False),
        (pmic_dir / "WujiSoccp.cpp", [], False),
        (pmic_dir / "WujiPmicGlink.cpp", [], False),
        (pmic_dir / "WujiBattery.cpp", [], False),
        (dp_dir / "BaldurFsa4480.c", [], True),
        (dp_dir / "WujiMdpClock.c", [], True),
        (dp_dir / "WujiDp.cpp", [], False),
        (audio_dir / "Sm8850Platform/Sm8850Gcc.c", [], True),
        (audio_dir / "Sm8850Platform/Sm8850Rpmh.c", [], True),
        (audio_dir / "GeniI2c.c", [], True),
        (audio_dir / "QcomQmp.c", [], True),
        (audio_dir / "QcomRpmh.c", [], True),
        (audio_dir / "WujiAudioReach.c", [], True),
        (audio_dir / "WujiAudioI2c.c", [], True),
        (audio_dir / "WujiAudioAmp.c", [], True),
        (audio_dir / "BaldurSpeakerProtect.c", [], True),
        (audio_dir / "WujiAudioPas.c", [], True),
        (audio_dir / "BaldurMicHw.cpp", [], False),
        (audio_dir / "BaldurMic.c", [], True),
        (audio_dir / "WujiDpAudio.c", [], True),
        (audio_dir / "BaldurAudioGlue.cpp", [], False),
        (audio_dir / "ShengAudioService.cpp", [], False),
        (audio_dir / "WujiAudio.cpp", [], False),
        (video_dir / "BaldurVideoCc.c", [], True),
        (video_dir / "BaldurIrisVpu.c", [], True),
        (video_dir / "BaldurVideoBringup.cpp", [], False),
        (video_vt_dir / "BaldurVideoVTHost.cpp", [], False),
        (video_vt_dir / "BaldurVideoVTParavirt.cpp", [], False),
        (svc_dir / "NativeSoftGpu.cpp", [], False),
        (svc_dir / "Macos27Services.cpp", [], False),
    ]
    deferred_names = {
        "BaldurKeyStore.cpp",
        "NativeAES.cpp",
        "NativeSoftGpu.cpp",
        "BaldurSysCfg.cpp",
        "MinimalAppleACM.cpp",
        "BaldurBacklight.cpp",
        "BaldurAppleSmc.cpp",
        "WujiBattery.cpp",
        "ShengAudioService.cpp",
        "BaldurVideoVTParavirt.cpp",
    }
    objects: list[Path] = []
    for path, extra, is_c in sources:
        obj = output / (path.stem + ".o")
        rec = c_record if is_c else record
        cmd = build_compile_cmd(rec, path, obj, includes, extra, c_only=is_c)
        res = subprocess.run(cmd, cwd=rec["directory"], text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (output / f"{path.stem}.log").write_text(res.stdout)
        if res.returncode:
            raise SystemExit(f"{path.name} compile failed:\n{res.stdout[-6000:]}")
        target.check_object(obj.read_bytes(), path.name)
        if path.name in deferred_names:
            late = obj.with_suffix(".late.o")
            defer_constructor(obj, late, "__GLOBAL__sub_I_" + path.name)
            target.check_object(late.read_bytes(), path.name + " deferred")
            obj = late
        objects.append(obj)

    coalesce_weak_for_fixup_chains(tree, output, objects, "baldur-macos27-services")
    pack_archive_and_invalidate(tree, output / "libBaldurMacos27Services.a", objects, "macos27-services")


if __name__ == "__main__":
    main()
