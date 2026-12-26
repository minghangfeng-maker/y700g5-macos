# Y700 Gen 5 (TB323FU / `baldur` / SM8850P) M6.2–M8 生态调研与移植路线图

> 生成日期：2026-12-27（基于同代联想 Y700 无极 `yishisanren/wuji` + 同 SoC 一加 Pad 3 Pro `zhangxucheng018/UniXNU-iceland` + UniXNU 主线 2026-12-26 + TB323FU 本地 DTS 逐项核对）

## 1. 重大生态基线发现（2026-12-27）

| 参考仓库 | 目标设备 / SoC | 对 Y700 Gen 5 (`TB323FU`) 的直接价值 |
|---|---|---|
| [`yishisanren/wuji`](https://github.com/yishisanren/wuji) + [`wuji-macos`](https://github.com/yishisanren/wuji-macos) | Lenovo Y700 无极 `TB324ZC` / SM8850-AC (`kaanapali`) | 同门兄弟机：实机已跑通蓝牙 (`WujiBt.cpp` + `QcaBluetooth`)、双功放音频 (`AW882xx` `0x34/0x37` + ADSP + CoreAudio HAL)、外接 4K60 DP (`WujiDp.cpp` + `WujiExtDisplay.cpp` + `WujiPmicGlink.cpp`)、USB 坞+PD 供电、睡眠、官方 `Ath12kWifi` |
| [`zhangxucheng018/UniXNU-iceland`](https://github.com/zhangxucheng018/UniXNU-iceland) | OnePlus Pad 3 Pro `OPD2513` / **SM8850P** | 与 TB323FU **完全同款 SM8850P**：WCN7860 Wi-Fi/BT、SM8850P ADSP (`0xa1400000`/`0x4600000`) + **同款 WCD9395 麦克风 (GPIO 161)**、`MinimalAppleACM` (`acm=3` 修管理员弹窗)、`IcelandSysCfg` (消除 Safari 5s 卡顿)、M31 eUSB2 + QMP USB3/DP 寄存器字典 |
| [`UniXNU/UniXNU`](https://github.com/UniXNU/UniXNU) (`12-20..12-26`, +46 commits) | 上游框架 | 8 个 arm64e 通用补丁转正、`GopFramebuffer` 4 层/CursorPlane/UBWC/VBlank、`ArmDTPlatform` USB Host 电源父节点、`Ath12kWifi` `aa9a1b0`、`QcaBluetooth` `2e10ce0`、`NativeMetal` YCbCr CSC |

## 2. 今晚已完成并全部 CI 编译通过的里程碑（M6.2 / M6.3 / M6.4）

### M6.2（commit `2ab48eb`，CI Run `51997967571` GREEN）
1. **Wi-Fi Phase 15 `-3` (`PeachMhiTimeout`) 根因定位与多旋钮修复**（`package/BaldurWifi/`）：
   - 干净单字体实机日志证实 Phase 1–14 全通（固件从 `modem_a` 读取、冷校准、PCIe Gen3 x2、MHI M0/EE=2、HTC READY `2/0x800`、WMI READY、HTT v3.143、39 监管信道 `"US"`），失败点精确锁定在 `configure_scan_channels (0x3003)` / `create_scan_vdev (0x5001/0x5008)` 内的 `send_command()` 等 HTC WMI credit 超时 10s。
   - 新增 3 个 boot-arg 旋钮 + 全量 HTC/CE/WMI/MGMT 诊断，单内核可免重编完成全部 A/B 验证：
     - `baldur-wifi-mgmt=0`（新默认）：跳过 HOST4 MGMT SRNG 及 `0x4003/0xf6`，全部管理帧/扫描事件走标准 HTC/CE2；
     - `baldur-wifi-mgmt=2`：保留 HOST4 ring 15，仅跳过 `0x4003/0xf6`；
     - `baldur-wifi-mgmt=1`：原行为（带完整 credit/CE3/MGMT 诊断输出）；
     - `baldur-wifi-2g=1`（仅扫 2.4 GHz）与 `baldur-wifi-halfdbm=1`（`0x3003` half-dBm 编码）。
   - 加入 `iceland` 同款 25s 开机 `airportd` 持久化 `power-OFF` 一次忽略保护，开机默认开启 Wi-Fi。
   - 修复恢复重启时 `wifi_rddm` DMA 泄漏（保留复用）。
2. **USB-C Host / 短边 Hub 回归根因修复**（`package/BaldurUsbHost/BaldurUsbHost.cpp`）：
   - 根因：M6.1 传入 `baldur-usb-cdc=0` 跳过了 `BaldurUsbCdc::hw_init()` 中唯一的 GCC USB30 5 路时钟 + TCSR USB2 refclk (`0x01fd505c`) + M31 eUSB2 PHY (`0x088e3000`) 初始化，导致 `DCTL.CSFTRST` 超时（`dwc3-csftrst-to(e=40f00000)`）并永久终止线程。
   - 修复：`BaldurUsbHost` 新增完全自洽的 `initUsbClocksAndM31Phy()`（含 FSEL 自动检测、`GCC_QUSB2PHY_PRIM_BCR` 复位与 `0x1bc bit 4 HS_DISCONNECT_EN_TX`）以及 `DCTL.CSFTRST` 超时后强制重置 PHY 的自动重试；无论 `baldur-usb-cdc=0` 还是 `1` 均可稳定工作。
3. **M5 实机验证参数内化为内核默认值**：
   - `baldur-gop-threads` 默认 `4 -> 6`（`GopDisplaySupport.cpp`），`baldur-a840-flushall` 默认 `1 -> 0`（`BaldurA840Core.c`），回收 ~45 B boot-args 预算。

### M6.3（commit `80d0b3c`，CI Run `52001258627` GREEN）
- **`MinimalAppleACM`（`acm=3`，默认关闭、按需开启）**：提供 `AppleCredentialManager` IOKit 服务，修复系统设置隐私/安全性/管理员授权密码弹窗（DeepSeek 审查修复 `root == nullptr` 路径后合入，host 单测全通过）。
- **`BaldurSysCfg`（`baldur-syscfg=1`，默认开启）**：提供 `AppleDiagnosticDataAccessReadOnly`，消除 Safari / WebContent 沙盒启动 5 秒卡顿。

### M6.4（commit `0757862`，CI Run `52006111683` GREEN）
- **WCN7860 蓝牙驱动 `BaldurBluetooth`（`baldur-bt=1|2`，默认关闭、零侵入）**：
  - 100% BSD-2-Clause-Patent（复用官方 `QcaBluetooth/qbt_tty.c` + SM8850P 纯 PIO QUP3 SE5 UART18 `0x01994000` + GIC SPI 587 / INTID 619 + `PMH0104@9` GPIO 5 SPMI bus 1 + 互斥串行化 `baldur_wcn_vote_rails()`）。
  - 直接从平板 UFS `bluetooth_a`/`bluetooth_b` 分区（LUN 4, `BTFM.bin`）按需读取 `image/brhbtfw20.tlv` + `image/brhbtnv20.bin`，**不增加 1 字节 `boot_a.img` 体积**。
  - 支持 3.2 Mbps BRAHMA 2.0 握手（含 `0x31 0x00 0xF1 0xFF` peri baud 命令与 `baldur-bt=2` 强制 115200 兜底）、`/dev/cu.BLTH` + `/arm-io/bluetooth` + `IOService("bluetooth")`、LE 连接停顿辅助与 BLE HID 7.5–8.75 ms 低延迟改写。
  - 经 Codex 审查修复 6 项 P1（GCC 投票防覆盖、SPMI bus 1 相对索引、MMIO 失败早退、sysctl 未启用返回 `ENXIO`、POD `Region` 无未构造 `OSSharedPtr`、电源失败早停）后一次过编。

## 3. 后续里程碑蓝图（M7–M8，硬件参数已全部核对 TB323FU DTS）

### M7 — 音频扬声器 + 麦克风（`wuji` 功放/HAL + `iceland` ADSP/Mic 组合）
- **TB323FU 实测硬件（`baldur-audio.dtsi`）**：
  - 双智能功放：`awinic,aw882xx_smartpa`（芯片 ID `0x2308`），位于 I2C4 (`@0x00a90000`) 地址 `0x34`（ch0，reset TLMM **114**）与 `0x37`（ch1，reset TLMM **71**，注意 `wuji` 是 69），音频口 `PRIMARY_MI2S_RX`
  - 编解码器与麦克风：`qcom,wcd9395-codec`，SoundWire `swr2 @0x07630000`，reset TLMM **161**（与 `iceland` 完全一致）
  - ADSP：SM8850P ADSP Q6 内存 `0xa1400000` / `0x4600000`（与 `iceland` 完全一致）
- **移植路径**：复用 `iceland/IcelandAdspProbe.cpp` + `IcelandMicHw.cpp`（WCD9395 GPIO 161 麦克风）+ `wuji/WujiAudioAmp.c`（只改 amp1 reset GPIO 71 并适配 `0x2308` ACF）+ `ShengAudioService` CoreAudio HAL 插件。

### M8 — USB-C 外接 HDMI / DisplayPort 4K60（仅长边口 `port 0` 支持）
- **TB323FU 实测硬件（`baldur-dp.dtsi` & `baldur-power.dtsi`）**：
  - DP 控制器：`mdss_dp0 @0x09ad2000`（`dp_ahb 0x9ad2000`, `dp_aux 0x9ad2200`, `dp_link 0x9ad3000`, `dp_p0 0x9ad4000`, `dp_p1 0x9ad5000`, MDSS IRQ `12`, DPU `INTF_0`）
  - Combo PHY：`usb_dp_qmpphy @0x088e8000`（2-lane USB3+DP 共享，兼容 USB-C Hub 同时接键鼠 + HDMI！）
  - **关键差异（TB323FU 特有）**：SBU/AUX 极性开关是 **`FSA4480 @i2c5 0x43`**（不同于 `wuji` 的 aux GPIO 和 `iceland` 的 WCD9395 `i2c3 0x0e`）
- **移植路径**：以 `wuji/WujiDp.cpp` + `WujiExtDisplay.cpp`（第二个 `IOMobileFramebufferLegacy` 子类，macOS 原生双屏扩展/镜像）+ `WujiPmicGlink.cpp` + `WujiDpAudio.c` 为蓝本，将 SBU 切换替换为 `FSA4480 @i2c5 0x43` I2C 驱动，并对照 `iceland/IcelandDp.c` 的 SM8850P `DISPCC_DPTX0` / QMP v4 时序验证。

### 系统体验补齐（独立低风险）
- `MinimalAppleACM`（`acm=3`）修复系统设置/管理员授权密码弹窗；
- `IcelandSysCfg` 消除 Safari/WebContent 沙盒 5 秒等待；
- 上游 UniXNU `2d8ccca -> ef97191` 精选通用 arm64e 补丁（8 个核心补丁 + `ArmDTPlatform` USB 电源父节点）。
