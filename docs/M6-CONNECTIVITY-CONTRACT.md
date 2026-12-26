# BALDUR (Y700 Gen 5 / TB323FU / SM8850P) M6 外设契约：Wi-Fi / 蓝牙 / 音频 / 背光

> 硬件事实来源：`upstream/tb323fu-linux/kernel/dts/`（`baldur-wifi.dtsi`、`baldur-audio.dtsi`、`baldur-backlight.dtsi`、`baldur-thermal.dtsi`、`baldur-display.dtsi`）与 `dumps/xbl_config_dtbs/`。  
> 参考驱动来源：`upstream/tb322fc-unixnu-macos/package/`（`Tb322fcWifi`、`Tb322fcBluetooth`、`Tb322fcAudio`、`Tb322fcBacklight`）与 `upstream/onepluspad-2pro-macos/drivers/soc/`。

---

## 1. M6.1 Wi-Fi：Qualcomm WCN7860 "Peach"（PCIe0 `17cb:110e`, `ath12k`）

- **控制器与总线**：SM8850P `pcie0`（`0x01c00000`），PCI ID `17cb:110e`（WCN7860 "Peach"，兼容 WCN7850 PMU 时序）。
- **关键引脚（已核对 `baldur-wifi.dtsi`）**：
  - `WLAN_EN`：TLMM **GPIO 16**（active-high, 8 mA, pull-down）
  - `BT_EN`：PMIC **`pmh0104_j_e1_gpios` GPIO 5**（active-high，上电 WLAN 前需先拉低复位）
  - `SW_CTRL`：TLMM **GPIO 18** (`wcn_sw_ctrl`), **GPIO 19** (`wcn_sw`)
  - `HOST_SOL` / `DEV_SOL`：TLMM **GPIO 204**（output-low before power-on） / **GPIO 205**（input）
  - `PCIe0`：PERST# = TLMM **GPIO 102** (active-low), CLKREQ# = **GPIO 103**, WAKE# = **GPIO 104** (active-low)
- **电源轨（TB323FU 独有，区别于 SM8750/MTP）**：
  - `vdd` / `vddaon`: **`vreg_s2j_0p8`**（min 892 mV，注意非 MTP 的 S7G）
  - `vdddig`: **`vreg_s1j_0p8`**（min 892 mV）
  - `vddio`: `vreg_l2g_1p8`，`vddio1p2`: `vreg_l3g_1p2`
  - `vddrfa1p2`: `vreg_s7f_1p2`，`vddrfa1p8`: `vreg_s8f_1p8`，`vreg_l3k_1p2` (always-on)
  - `pcie0_phy`: `vdda-phy` = `vreg_l3i_0p8`, `vdda-pll` = `vreg_l1d_1p2`
  - 时钟：`RPMH_RF_CLK1`
- **固件依赖**（从原厂 ZUXOS 镜像 `dumps/TB323_ZUXOS_2.5.10.055_Tool.7z` 提取并注入 NGPUADD2）：
  - `amss.bin` + `board-2.bin` + `m3.bin`（WCN7860/Peach）
- **移植路径**：
  1. 移植 SM8850P RPMh CMD-DB / VRM 投票器与 PCIe0 RC + PHY 初始化；
  2. 复用 `Tb322fcWifi` (`PianoWifi` + `Tb322fcWifiNet` `en0`)，把板级 GPIO（16/18/19/102/103/104/204/205）与上述 SM8850P 电源轨对齐；
  3. 增加只读 `baldur-wifi=1` 开关，先验 PCIe0 Link Up + `17cb:110e` BAR0 读取，再拉 MHI/QMI/802.11。

---

## 2. M6.2 音频：双 Awinic AW882xx SmartPA + ADSP/Q6APM（及 USB Audio）

- **即时可用过渡路径（M4.9.7 已铺好）**：
  - M4.9.7 已补齐 xHCI `slot 2`（Isochronous 等时中断源）轮询，Type-C / USB 声卡与耳机可直接走 macOS 原生 `AppleUSBAudio` 验证。
- **板载双扬声器硬件（`baldur-audio.dtsi`）**：
  - 功放：2× **`awinic,aw882xx_smartpa`**（chip ID `0x2308`）挂在 **QUP1 SE4 (`i2c4`, 400 kHz)**：
    - `amp0`: I2C `0x34`, reset = TLMM **GPIO 114** (active-high), channel 0
    - `amp1`: I2C `0x37`, reset = TLMM **GPIO 71** (active-high), channel 1
    - 供电依赖 `vreg_l12b_1p8`（与面板 VDDIO 共用，启动即保持 1.8 V）
  - 数字音频口：LPASS `PRIMARY_MI2S_RX`（32-bit slot, `s32le`），TLMM **GPIO 122** (`i2s0_sck`), **125** (`i2s0_ws`), **123** (`i2s0_data0`), **124** (`i2s0_data1` 功放数据线)。
  - ADSP：内存区 `0xa1400000` 大小 `0x4600000`（严格勿超 0x4600000，否则踩踏内核 RAM）；固件 `adsp.mbn` + `adsp_dtb.mbn`。
  - 麦克风：WCD9395 on SoundWire (`reset` TLMM **GPIO 161** active-low, AMIC1 + AMIC4)。
- **移植路径**：
  1. 复用 `Tb322fcAudio`（`NativeIOA2Audio` + `AudioReach` + `Aw88xxx`），适配 SM8850P ADSP PAS/GLINK + QUP1 SE4 I2C + `aw882xx` (ID `0x2308`) 寄存器初始化；
  2. 先做 `baldur-audio=1` 独立 I2C 探测（读 `0x34`/`0x37` chip ID `0x2308`），再接入 ADSP + `PRIMARY_MI2S_RX`。

---

## 3. M6.3 蓝牙：WCN7860 BT over QCA UART

- **控制引脚**：PMIC **`pmh0104_j_e1_gpios` GPIO 5** (`bt-enable-gpios`)，与 WCN7860 共享 `vreg_pmu_btcmx_0p85` / `vdd*` 电源轨。
- **移植路径**：参考 `Tb322fcBluetooth` + `onepluspad-2pro-macos/drivers/soc/bluetooth/ErhaiBtUart*`，在 SM8850P 核对蓝牙 QUP UART SE 基址与引脚后，以 `baldur-bt=1` 门控接入 `IOBluetoothHostControllerUARTTransport`。

---

## 4. M6.4 面板背光（快赢独立项）：Awinic AW99706A on I2C12 @ `0x76`

- **硬件（`baldur-backlight.dtsi`）**：
  - QUP **I2C12** 地址 `0x76`，使能脚 `pmh0110_f_e0_gpios` GPIO 9；
  - 亮度范围 `0..4095`（12-bit，CFG4/CFG5 寄存器，ABL 默认 `0x07ff` = 2047，最大电流 28 mA）；
  - 可直接对接 `GopDisplaySupport.cpp` 已预留的弱符号 `baldur_backlight_power(bool on)` 及 macOS 亮度滑块。
