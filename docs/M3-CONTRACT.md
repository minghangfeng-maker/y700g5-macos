# M3 工程契约：UFS/APFS 校验根存储 + macOS 27.3 服务 + GOP/SoftMetal 软渲桌面

> 本契约用于协调 3 个并行 DS 子代理（写范围严格互斥），完成 **Y700 五代（`TB323FU` / `baldur`，`SM8850P`）** 从 M2（已真机跑通 `bsd_init`）迈向 **M3（UFS/APFS 挂载 + `WindowServer` 软渲进入 macOS 27.3 桌面）** 的全部源码、补丁与云端 CI 流水线。

---

## 0. 已验证基线（不可破坏）

- M2 已在 `TB323FU` 真机上一次点亮 macOS 27.3（`26C5035r`, arm64e, 4 KiB XNU），无 panic 跑通 `VM bootstrap (8G zones / 13G compressor)` → `IONVRAM` → `4096 pages adopted` → `vm swapout/GC threads` → `bsd_init (lockdown_mode)`。
- **零泄密 / 零专有二进制**：不得提交任何 Apple/Qualcomm 二进制、密钥、设备序列号、`dumps/`、`upstream/`、`out/`、`tools/bin/`；所有源码与配置不得残留 `tb322fc`、`TB322FC`、`sm8750`、`SM8750`、`0x16000000`、`0x16080000`。
- Lead 已提前落盘共享工具：[scripts/baldur_archive_util.py](../scripts/baldur_archive_util.py)，DS-1 与 DS-2 直接 `from baldur_archive_util import ...`，**禁止修改该文件**。

---

## 1. SM8850P (`baldur`) M3 硬件事实（权威常量）

| 子系统 | 地址 / 参数 | 说明 / 依据 |
| :--- | :--- | :--- |
| **GICv3** | GICD `0x17000000`, GICR `0x17080000`, stride `0x40000` | 跨核 IPI 走 SGI 1（禁用 `armcpu-spi-ipi`） |
| **APPS SMMU (`qsmmu-v500`)** | Base `0x15000000`, Size **`0x200000`**（81 context banks） | `UniXNU-pudding` SM8850 实测：UFS SID `0x60` 继承 CB0 passthrough；USB SID `0x40` 在 ABL 交接时**未匹配 SMR**，驱动须认领空闲 SMR + CB 配 bypass |
| **UFS HC / PHY** | HC `0x01D84000` (`0x3000`), PHY `0x01D80000` (`0x2000`), SPI `265`, SMMU SID `0x60` | 继承固件已唤醒的 HS-G5 链路与 SID `0x60` identity DMA（`BALDUR_INHERITED_UFS_DMA=1`，不写 SMMU、不强行重配 PHY） |
| **UFS LUN 0 几何** | `lba_bytes = 4096`, `usable_end = 123871226` (472.53 GiB); `userdata` `5661480..123871226` | 默认目标分区名 `BALDUR_ROOT_PARTITION = "unixnu"`，支持 boot-arg `baldur-root-partition=<name>` 覆盖；Stage 1/未分区时只读安全失败 |
| **DWC3 USB (长边全功能口 / 短边 2.0 复用)** | DWC3 `0x0A600000` (core `+0xC000`), QSCRATCH `0x0A6F8800`, GCC `0x00139000`, SPI `133`, SMMU SID `0x40`, VID:PID `1209:323f` | 参照 `upstream/UniXNU-pudding/scripts/pudding_usb.c`：SMMU 映射必须用 `0x200000` 且对未匹配 SID `0x40` 配空闲 SMR+CB bypass |
| **GOP Framebuffer** | Base `0xFC800000`, Aperture `0x2B00000`, `1904×3040`, stride `7616`, `a8r8g8b8`, Write-Combine | `baldur-gop=1`，由 `BaldurGopDisplay` 暴露给 `IOMobileFramebuffer` / `WindowServer` |
| **OS Profile** | `macos-27.3-26C5035r` (`xnu-12377.121.6`, `Mac17,11` / `K114cAP`, `chip_id=0x6050`) | `IOStorageFamily` pin `7edb88fbae296fb7c8ce2f64e115e116e566d51c` |

---

## 2. 跨模块符号与构建契约（强制对齐）

### 2.1 编译宏与 Archive 顺序

`board.toml` `[kernel].archives` 必须按以下顺序排列：
1. `build-corecrypto-14.py`
2. `build-corecrypto-14.py --namespace`
3. `component:ArmDTPlatform`
4. `component:ArmCpu`
5. `build-baldur-armcpu.py`
6. `build-libpthread-kernel.py`
7. `build-baldur-early-console.py`
8. `build-baldur-usb-cdc.py`
9. `build-baldur-source-storage.py`
10. `build-baldur-macos27-services.py`
11. `build-baldur-gop-display.py`

`configs/baldur_macos_defconfig`：
- `CONFIG_XNU_EXTRA_LD_ARCHIVES` 必须 force-load：
  - `{tree}/build/baldur-early-console/libBaldurEarlyConsole.a`
  - `{tree}/build/baldur-usb-cdc/libBaldurUsbCdc.a`
  - `{tree}/build/baldur-source-storage/libBaldurSourceStorage.a`
  - `{tree}/build/baldur-macos27-services/libBaldurMacos27Services.a`
  - `{tree}/build/baldur-gop-display/libBaldurGopDisplay.a`
- `CONFIG_XNU_EXTRA_CFLAGS` 必须包含：
  - `-DXNU_BALDUR_EARLY_CONSOLE=1`
  - `-DXNU_BALDUR_USB_CDC=1`
  - `-DXNU_BALDUR_SOURCE_STORAGE=1`
  - `-DXNU_BALDUR_OWNER_AUTH_OPEN=1`
  - `-DXNU_BALDUR_MACOS27_SERVICES=1`
- 开启 M3 存储与根校验 Kconfig：
  - `CONFIG_XNU_SOURCE_STORAGE=y`
  - `CONFIG_XNU_NATIVE_UFS=n`（由 `BaldurSourceStorage` 延迟注册，禁自动内置 UFS）
  - `CONFIG_XNU_NATIVE_RAM_BLOCK=y`
  - `CONFIG_XNU_VERIFIED_ROOT_PROBE=n`
  - `CONFIG_XNU_OWNER_ROOT_AUDIT=y`
  - `CONFIG_XNU_OWNER_ROOT_TRUST=y`
  - `CONFIG_XNU_OWNER_CACHE_MOUNT=y`
  - `CONFIG_XNU_OWNER_CACHE_STARTUP=y`
  - `CONFIG_XNU_OWNER_BOOT_MANIFEST=y`
  - `CONFIG_XNU_OWNER_DATA_MOUNT=y`
  - `CONFIG_XNU_OWNER_UNION_SYSTEMOS=y`
  - `CONFIG_XNU_OWNER_DATA_VOLUME_UUID="B323F000-8850-4D27-9A01-26C5035F0001"`
  - `CONFIG_XNU_BOOT_PROGRESS=n`
  - `CONFIG_XNU_NATIVE_ADRENO=n`
  - `CONFIG_XNU_NATIVE_LEGACY_DISPLAY=n`

### 2.2 符号所有权表（严禁重复定义、严禁 0 以外的 chained-fixup imports）

| 符号 | 唯一强定义提供方 | 调用方 |
| :--- | :--- | :--- |
| `native_source_storage_start(void)` | `BaldurSourceStorage` (`SourceStorage.cpp`) | XNU `0013` (`bsd_init.c`) |
| `native_source_storage_parent(void)` | `BaldurSourceStorage` (`SourceStorage.cpp`) | `IOBlockStorageDevice.cpp` |
| `native_verified_block_root_authorized(dev_t)` | `BaldurSourceStorage` (`SourceRootBinding.cpp`) | XNU `0014` (`kpi_vfs.c`, `mac_process.c`) |
| `native_boot_watchdog_policy_apply(proc_t, user_addr_t)` | `BaldurSourceStorage` (`BootWatchdogPolicy.c`) | XNU `0013` (`kern_exec.c`) |
| `native_owner_root_accepted`, `native_owner_root_mount_device` | `BaldurSourceStorage` (`SourceRootBinding.cpp`) | XNU OS profile (`bsd_init.c`, `vfs_syscalls.c`) |
| `native_baldur_services_start(void)` | `BaldurMacos27Services` (`Macos27Services.cpp`) | XNU `0013` (`bsd_init.c`) |
| `native_gpu_addon_stage` | `BaldurMacos27Services` (`Macos27Services.cpp`) | XNU OS profile (`kern_exec.c`) |
| `native_exit_trace` | `BaldurMacos27Services` (`Macos27Services.cpp`)（或强定义默认） | XNU OS profile (`kern_exit.c`) |
| `baldur_early_console_init/putc/...` | `BaldurEarlyConsole`（**DS-3 必须删除 M2 留下的 4 个临时 fallback 符号**，避免与 `BaldurSourceStorage`/`BaldurMacos27Services` 重定义冲突！） | XNU `0009` |

> **关键防坑**：每个 archive 编译脚本末尾必须调用 `coalesce_weak_for_fixup_chains()`（来自 `scripts/baldur_archive_util.py`），确保 `ld64 -fixup_chains` 下 **0 chained fixup imports**！

### 2.3 XNU Core 补丁编号（接续 M2 的 `0001..0012`）

- `patches/xnu/core/0013-baldur-source-storage-and-services-hooks.patch`
  - 使用宏 `XNU_BALDUR_SOURCE_STORAGE`、`XNU_BALDUR_MACOS27_SERVICES`、`XNU_BALDUR_OWNER_AUTH_OPEN`
  - 在 `bsd/kern/bsd_init.c` 调用 `native_source_storage_start()` 与 `native_baldur_services_start()`
  - 在 `bsd/kern/kern_exec.c` 调用 `native_boot_watchdog_policy_apply(p, scratch)`
  - 在 `bsd/kern/kern_exit.c` 支持 `disable-watchdogd=1` 抑制 `watchdogd` critical exit panic
  - 在 `bsd/vfs/vfs_syscalls.c` 用 `XNU_BALDUR_OWNER_AUTH_OPEN` 门控 `native_owner_root_authenticated_open`
- `patches/xnu/core/0014-baldur-verified-cryptex-auth.patch`
  - 在 `bsd/vfs/kpi_vfs.c` (`FSIOC_AUTH_FS`) 和 `security/mac_process.c` (`mac_proc_check_launch_constraints`) 对 `native_verified_block_root_authorized(dev)` 返回真的只读 APFS 卷放行（使用 `XNU_BALDUR_SOURCE_STORAGE`）
- `patches/xnu/core/series` 末尾追加 `0013` 和 `0014`。

---

## 3. 并行分工与互斥写范围

| Worker | 任务角色 | 独占写范围（严禁越界） |
| :--- | :--- | :--- |
| **M3-DS1** | UFS + VerifiedRoot 存储与 XNU 0013/0014 补丁 | `package/BaldurUfs/**`, `package/BaldurSourceStorage/**`, `scripts/build-baldur-source-storage.py`, `patches/xnu/core/0013-baldur-source-storage-and-services-hooks.patch`, `patches/xnu/core/0014-baldur-verified-cryptex-auth.patch`, `patches/xnu/core/series` |
| **M3-DS2** | macOS 27.3 Services + GOP Display + SoftMetal GPU | `package/BaldurMacos27Services/**`, `package/BaldurGopDisplay/**`, `package/BaldurSoftMetal/**`, `scripts/build-baldur-macos27-services.py`, `scripts/build-baldur-gop-display.py`, `scripts/build-baldur-soft-metal.py`, `scripts/legacy-display-26C5035r.json`, `scripts/net-ether-26C5035r.json` |
| **M3-DS3** | EarlyConsole 去重 + USB CDC SMMU 修复 + board/defconfig/CI 集成 | `package/BaldurEarlyConsole/baldur_early_console.c`, `package/BaldurUsbCdc/**`, `board.toml`, `configs/baldur_macos_defconfig`, `tools/baldur_bootargs.py`, `tools/ci_audit.py`, `tools/ci_m3_release.py`, `.github/workflows/macos-kernel.yml`, `.github/workflows/macos-m3-release.yml` |

**禁止所有 Worker 修改**：`scripts/baldur_archive_util.py`、`firmware/**`、`dumps/**`、`upstream/**`、`docs/**`、`out/**`、`package/BaldurArmCpu/**`、`soc/**`、`dts/**`。

---

## 4. 验收门禁（每个 Worker 完成前必须自测）

1. **M3-DS1**：
   - `python3 -m py_compile scripts/build-baldur-source-storage.py` → exit 0
   - 零 `tb322fc` / `TB322FC` / `sm8750` / `SM8750` / `0x16000000` 残留（对自身写范围 `grep -rni` 零命中）
   - 在 `/tmp` 对真实 `xnu-12377.121.6` 源码树验证 `0013` 和 `0014` 补丁在全 184 补丁链末尾 `git apply --check` 零冲突（或针对上游 `bsd_init.c` / `kern_exec.c` / `kern_exit.c` / `vfs_syscalls.c` / `kpi_vfs.c` / `mac_process.c` 上下文逐行核对）
   - SM8850P UFS 常量验证：`kUfsSmmuMapBytes = 0x200000`、`UFS_HC_BASE = 0x01d84000`、`BALDUR_ROOT_PARTITION = "unixnu"`、`BALDUR_INHERITED_UFS_DMA = 1`
2. **M3-DS2**：
   - `python3 -m py_compile scripts/build-baldur-macos27-services.py scripts/build-baldur-gop-display.py scripts/build-baldur-soft-metal.py` → exit 0
   - JSON 校验：`scripts/legacy-display-26C5035r.json` 和 `scripts/net-ether-26C5035r.json` 合法 JSON
   - 零 `tb322fc` / `TB322FC` / `sm8750` / `SM8750` / `0x16000000` 残留（对自身写范围 `grep -rni` 零命中）
   - `BaldurGopDisplay` 使用 `0xFC800000` / `0x2B00000` / `1904×3040` / stride `7616` / `baldur-gop`；`BaldurMacos27Services` 强定义 `native_baldur_services_start`、`native_gpu_addon_stage`、`native_exit_trace`（且脚本调用 `coalesce_weak_for_fixup_chains`）
3. **M3-DS3**：
   - `python3 -m py_compile tools/baldur_bootargs.py tools/ci_audit.py tools/ci_m3_release.py` → exit 0
   - YAML `safe_load` 校验 `.github/workflows/macos-kernel.yml` 与 `.github/workflows/macos-m3-release.yml`
   - `python3 tools/baldur_bootargs.py --check --strict` → exit 0（<= 1000 字节，不含 `armcpu-spi-ipi`）
   - `package/BaldurEarlyConsole/baldur_early_console.c` 不再定义 `native_exit_trace`、`native_gpu_addon_stage`、`native_owner_root_accepted`、`native_owner_root_mount_device`
   - `package/BaldurUsbCdc/` SMMU 映射范围改为 `0x200000` 并参考 `upstream/UniXNU-pudding/scripts/pudding_usb.c` 修复未匹配 SID `0x40` 的空闲 SMR + CB bypass 配通逻辑
   - 当 DS-1 / DS-2 落盘后，`python3 tools/ci_audit.py` 全量通过！
