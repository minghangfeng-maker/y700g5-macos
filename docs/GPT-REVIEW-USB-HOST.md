# GPT 审查意见 · Y700 五代 USB Host

2026-12-25 ｜ TB323FU / baldur · SM8850P / kaanapali · macOS 27.3 26C5035r · UniXNU EL1 / Gunyah EL2

审查基线为 HEAD `55b0e2e` 加当时工作区未提交改动。本文供 Gemini 和实机调试者参考，行号可能漂移，请按函数名复核。本文未修改驱动、未上机，Linux 上游用作对照。SOCCP 默认策略、pmih0108 专有配置和 Apple 私有驱动分支仍待验证。

## 首轮目标与操作

先证明长边口能在 xHCI 运行后稳定检测 USB2 设备。先用已知正常的 USB-C OTG 转 USB-A 加有线鼠标，再换无源 Hub，最后试支持边充边传数据的 PD 坞。保留插拔时刻和物理 VBUS 读数。

1. 先把下文的只读监视与自动切口分开。当前固定端口会跳过整个监视线程，启动失败也进不了该线程。
2. 启动参数用 `baldur-usb-port=0 baldur-usbhost-irq=0`。固定长边 GPIO30=0，先用 1 ms 轮询。短边 GPIO30=1，仅 USB2。
3. A 组从 CDC 切 Host 后拔 PC，等几秒再插鼠标。B 组冷启动预插鼠标，不让 CDC 与 PC 建链。C 组不接 PC，Host 运行后热插。保持其余条件一致。CDC 停止后用内存缓冲保存日志，确认有可用的回收路径。
4. 若轮询成功，仅把 irq 改为 1 重测。若鼠标成功而 Hub 失败，先对比带载电压、Hub 的 USB2 路径和上下游枚举事件。

## P0 · 源码中先处理的观测盲点

位置均在 [BaldurUsbHost.cpp](../package/BaldurUsbHost/BaldurUsbHost.cpp)，另有说明的除外。

| 位置 | 审查发现与建议 |
|---|---|
| selectUsbPort、runAutoPortWatchLoop，约 913、1116–1176、1537 行 | 默认 mode=2，未见连接时每 4 秒翻转 GPIO30。固定端口后仍应采集状态，仅给切口动作加条件。按端口分别保存原值，当前 portsc0 可能被其他已连接端口覆盖。插拔后 2 秒每 20–50 ms 采样，变化才输出。更短事件用事件环核对。 |
| configureEusb2RepeaterHost，约 457–532 行 | 当前仅凭 owner==0 进入写分支。先要求 r0 成功，避免读失败时用零做 RMW。记录 APID、owner、读写结果和 ready，失败单独上报。 |
| switchDwc3ToHost，约 1023–1050 行 | GSTS.CURMOD 超时仍继续，首次等待 CNR 的循环也没有超时出口。建议分别记录失败阶段、原值并停止后续写入。在 start 失败返回前也保存快照。 |
| SMMU 初始化，约 1374–1397 行 | S1 失败会自动回退 bypass。记录最终生效模式、CB、SID 与返回码，保留首个 fault 再清，避免将 bypass 当成 S1 成功。 |
| [BaldurXhciHost.cpp](../package/BaldurUsbHost/BaldurXhciHost.cpp) 约 85–110 行 | 计数先递增，n<=8 且开中断才打印，早期写入可能全部漏掉。用预分配环形缓冲记录时间、读写、base、offset、value，在线程上下文导出。 |

## P0 · CC、VBUS 与控制器启动

DWC3 Host、Type-C 数据角色、供电角色和 GPIO30 分别验证。没有公开依据保证这版 SOCCP 在 AP 未初始化 UCSI 时自动进入 Source/DFP。CDC 断开也不能证明完成角色交换。无源 OTG 组用支持 CC 透传的仪表测接入前后 VBUS、方向、带载跌落，有条件记录 CC 和 PD 数据角色。PD 坞可能让平板作为 Sink + DFP，有 5V 仍需核对数据角色。不要在 SOCCP 所有权、对端角色及反灌保护未确认时手动强开 PMIC Boost。

- TLMM GPIO30 基址 0x0f100000 + 30×0x1000。CFG[5:2]=0、OE[9]=1，IN_OUT(+4)[1]=0，另记输入采样 bit0。插入后复读，排除重新配置。
- CDC 停止提交，清 RUN_STOP 并等 DEVCTRLHLT，确保旧 DMA 与中断处理已停，再换 SID 映射。DWC3 0x0a600000，读 GCTL(+0xc110)[13:12]=1、GSTS(+0xc118)[1:0]=1。记录 CSFTRST 前后 GUSB2PHYCFG(+0xc200)[6,8]、GUSB3PIPECTL(+0xc2c0)[17]、GUCTL[14]、GUCTL1[10]。
- QSCRATCH 0x0a6f8800。+0x10 清 bit20/28，+0x30 清 bit24。+0x08 先置 bit8，等待，置 bit0/3，等待，再清 bit8，最终 (v & 0x109)==0x009。当前流程与上游方向一致。PP 和 VBUS_VALID 都不能证明端口实测有 5V，勿靠强置 Device session valid 修复 Host。
- 手动 HCRST 完成应 HCRST=0、CNR=0、HCH=1。Apple 接管且进入运行态后应 RS=1、HCH=0、CNR=0、HSE=0、HCE=0、MaxSlotsEn>0。单看 host switch OK 无法证明 Apple 已运行。

## P1 · Repeater 与 M31

SPMI1 v8 bus 1、SID 7、PPID 0x07fd。校验 APID 和访问权限。按掩码检查 +0x46 & 0x80、+0xe8 & 0x40、+0xed & 0x40，另限时轮询 +0x08 的 RPTR_OK bit7。区分读失败与读到 0。设置后、CSFTRST 后、HCRST 后、Apple start 后、插入后复读。上游 Repeater 匹配表未直接列 pmih0108，需结合厂商实现验证。

CDC 已能工作，若供电、时钟和 PHY 状态保留，先保留 M31 配置。上游 M31 set_mode 将模式下传给 Repeater，完整 reset 位于 init。先比较 0x088e3000 下列偏移的切换前后读数。

| 偏移 | 关注字段 |
|---|---|
| 0x03c、0x050 | SLEEPM[0]、POR[1]，初始化结束 POR=0 |
| 0x054 | PHY_ENABLE[0]=1、SIDDQ[2]=0、FSEL[6:4] 按实际 refclk 核对 |
| 0x064、0x094 | SUSPEND_N[2]、SUSPEND_N_SEL[3]，初始化结束 SEL=0、CMN_OVERRIDE[1]=0 |
| 0x0b8、0x154、0x15c | FSEL_SEL、PLL_EN、PLL_LOCK_TIME。上游设置过程中 PLL_EN 写 0，单看此位无法判定失锁 |

M31 的 38.4 MHz 配置示例 FSEL=6 与 Repeater 强制 19.2 MHz 分开判断。仅在供电、角色、Mux、Repeater 和运行态正常仍无 CCS，或 PHY 明显掉状态时，再对照厂商表做完整初始化。顺序为电源、Repeater init、参考时钟、PHY reset 拉起 5 μs 后释放、setup、FSEL、板级 tuning、强制退出 suspend、SLEEPM、退出 SIDDQ、释放 POR 和 override、设置 Repeater Host。保留 Lenovo 调优值。

## P1 · xHCI 寄存器与端口归属

CAP=0x0a600000，OP=CAP+(CAPLENGTH & 0xff)，RT=CAP+(RTSOFF & ~0x1f)，DB=CAP+(DBOFF & ~3)。以下偏移均为十六进制。

| 基址 | 快照 |
|---|---|
| CAP | +00 长度/版本，+04 HCSPARAMS1，+08 HCSPARAMS2，+10 HCCPARAMS1，+14 DBOFF，+18 RTSOFF |
| OP | +00 USBCMD RS[0]/HCRST[1]/INTE[2]，+04 USBSTS HCH[0]/HSE[2]/EINT[3]/PCD[4]/CNR[11]/HCE[12]，+08 PAGESIZE，+38 CONFIG |
| OP | +18 CRCR，+30 DCBAAP。记录原始写值，CRCR 部分字段读回有限制 |
| RT | +20 IMAN IP[0]/IE[1]，+24 IMOD，+28 ERSTSZ，+30 ERSTBA，+38 ERDP 含 EHB[3]。此处为 interrupter 0 |
| OP | +400+10×(n−1) PORTSC，n 从 1 到 HCSPARAMS1[31:24] |

从 HCCPARAMS1[31:16]×4 找首个扩展能力，后续按 Next 指针相对当前项以 DWORD 前进，检查边界及循环。ID=2 的 Supported Protocol 记录版本、端口起号、数量及速度表。UTMI 代 PIPE 不会保证隐藏 SS 端口。USB3 Hub 可以只枚举 USB2 侧，监视 SS 口是否反复 PLC、Polling、Recovery、Warm Reset。先保留真实 MaxPorts 和端口编号。

PORTSC 只读记录 CCS[0]、PED[1]、OCA[3]、PR[4]、PLS[8:5]、PP[9]、Speed[13:10]、CSC[17]、PEC[18]、WRC[19]、OCC[20]、PRC[21]、PLC[22]、CEC[23]。避免整值写回误清 RW1C。常规 USB2 速度 ID 1/2/3 对应 FS/LS/HS，优先按协议表解码。直连鼠标可能仅 LS/FS。

## P1 · DMA 与 AppleUSBXHCI

- APPS SMMU 0x15000000、SID 0x40。当前恒等映射 [0x80000000,0xfc000000) 和 [0x8c0000000,0xc00000000)。抓 CB SCTLR、FSR(+0x58)、FAR(+0x60)、FSYNR0(+0x68)。FSR=0 仍可能地址截断，例如 0x8c1234000 截断为已映射的 0xc1234000。AC64=0 时使用可达低地址 DMA 或低 IOVA 映射，不能靠高端恒等映射解决。
- 检查 CRCR、DCBAAP、ERSTBA 基址 64B 对齐，ERDP 指针 16B 对齐，保留低位语义。继续核对 DCBAA[0]、Scratchpad、Device/Input Context、ERST 段、Transfer Buffer。核实 CSZ、PAGESIZE 与 XNU 页粒度、IOMapper、地址宽度、页表更新和 TLB 同步。
- WB Inner-Shareable 不能单独证明 DMA 一致性。检查提交 TRB 到 Doorbell 的顺序和读取 Event TRB 前的同步。DSB 不能代替非一致性 DMA 所需的缓存维护。
- 现有读低后高、写高后低。确认 CRCR/DCBAAP/ERSTBA/ERDP 都走预期访问路径，注意内联访问。Nub 只映射 0x8000，低层映射 0x10000。用实际偏移核对 Doorbell、已使用 interrupter、端口和扩展能力链全部落在 Nub 窗口。
- 记录 Resources、provider 类型、mapDeviceMemoryWithIndex(0)、bus-number 类型、interrupt source 0 注册及 enable 返回值、workloop、PM tree、注册电源状态数量、实际 ordinal、start/stop 和端口服务。defaultPowerState=3 不能代表实际已上电。启动后 100 ms、1/5/15 s 复查 RS、SUSPHY、IMAN、端口。IOUSBHostDevice 和 Interface 发布后才排 HID 匹配。

## P2 · GIC 与事件消费

SPI 133 即 INTID 165，level-high。核对 GICD_ISENABLER/ISPENDR/ISACTIVER[5] bit5、ICFGR[10] bits11:10=00、IROUTER、CPU Group、优先级和目标 CPU。Gunyah 下 EL1 可能只看到虚拟视图。核对平台 IAR/EOIR 和 split EOI 下 deactivate，避免重复 EOI 或与 Apple 同时清 USB 源。没有确认该组合存在特定中断勘误。

轮询回调次数不等于事件完成数。并列记录 hwEntries、delivered、enable/disable、storm、IMAN、ERDP、Event TRB 类型、Cycle 和 Completion Code。关注 Port Status Change、Command Completion、Transfer Event。

## 今晚回传模板与判断

每条带单调时间和阶段。T0 CDC 正常，T1 Host 模式已确认，T2 手动 HCRST 后，T3 Apple start 返回，T4 热插。只读当前模式及电源状态允许访问的寄存器，T0 不碰 Host 专用区。

```text
time= stage= bootargs= accessory= VBUS= direction= CC/PD=
mux_cfg= mux_io= apid= owner= read/write_ok= st/en/e8/ed=
M31[03c,050,054,064,094,0b8,154,15c]= QS[08,10,30]=
GCTL= GSTS= U2PHY= U3PIPE= GUCTL= GUCTL1=
CAP= HCS1= HCS2= HCC1= DBOFF= RTSOFF= protocol_ranges=
CMD= STS= PAGESIZE= CONFIG= CRCR= DCBAAP=
port_n= protocol= PORTSC= CCS= PED= PP= PLS= SPD= changes=
IMAN= IMOD= ERSTSZ= ERSTBA= ERDP= event_type= cycle= completion=
SMMU_mode= CB= SCTLR= FSR= FAR= FSYNR0=
irq_hw= delivered= poll= enabled= storm= resources= start= power=
```

| 最早失败点 | 下一步 |
|---|---|
| start 失败、HCH/CNR 不退 | 查 CURMOD、时钟、复位、Nub 映射、ABI 和 PM |
| HSE/HCE | 优先保存首个 SMMU fault、DMA 地址与环配置 |
| RUN 正常、USB2 CCS=0 | PPC 支持时先看 PP。无源组无 5V 查 CC/SOCCP，有 5V 查数据角色、Mux、Repeater、M31 |
| CCS=1、PED=0 | 无 PR 查端口事件与 Root Hub，PR 不退查 PHY 和供电稳定性 |
| PED=1、无命令完成 | 查 CRCR、Doorbell、DMA 和缓存可见性 |
| 事件已写入、ERDP 不动 | 查 IMAN/EHB、filter 和 workloop。若仅硬中断失败再查 GIC |
| 命令完成、描述符失败 | 查 EP0、Context、Transfer TRB 和完成码 |
| 已发布设备和接口 | 查 Hub 下游端口、HID personalities |

## 公开对照资料

- [Qualcomm UCSI GLINK](https://github.com/torvalds/linux/blob/master/drivers/usb/typec/ucsi/ucsi_glink.c) · [DWC3 QCOM](https://github.com/torvalds/linux/blob/master/drivers/usb/dwc3/dwc3-qcom.c)
- [Kaanapali M31 兼容性补丁](https://patchew.org/linux/20251021-knp-usb-v2-0-a2809fffcfab%40oss.qualcomm.com/20251021-knp-usb-v2-2-a2809fffcfab%40oss.qualcomm.com/) · [M31 PHY](https://github.com/torvalds/linux/blob/master/drivers/phy/qualcomm/phy-qcom-m31-eusb2.c) · [Repeater](https://github.com/torvalds/linux/blob/master/drivers/phy/qualcomm/phy-qcom-eusb2-repeater.c)
- [xHCI 寄存器](https://github.com/torvalds/linux/blob/master/drivers/usb/host/xhci.h) · [事件环](https://github.com/torvalds/linux/blob/master/drivers/usb/host/xhci-ring.c)

上游 master 链接会变化，移植时请复核具体版本和本板 DTS。
