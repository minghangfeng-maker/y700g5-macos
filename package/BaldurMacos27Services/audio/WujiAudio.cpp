// SPDX-License-Identifier: BSD-2-Clause-Patent
// wuji audio (wuji-f 0x4): the audio DSP (ADSP, LPASS Q6) of wuji (Lenovo TB324ZC, SM8850 "canoe") and the speaker path behind it.
// Milestone 1: the ADSP started (or found running), SMP2P and GLINK to it, the GPR channel "adsp_apps" up, the DSP's signal processing
// framework (SPF) ready, the two AW882xx amplifiers answering on their I2C bus, the speaker graphs accepted by the DSP. wuji-f 0x400
// goes on, once per boot and with the battery at 30 % or more, to a 1 s 1 kHz tone at -24 dBFS (10 ms ramps, zeros around it) through
// the primary MI2S SD1 and both AW88480 amplifiers (WujiAudioAmp.c: loaded, on, unmuted while zeros stream, polled, muted and down
// before the graph stops, on every path). Bits: WujiAudio.h.
//
// Taken over (reuse, not rewrite):
//   - wuji's WujiSoccp.cpp (itself UniXNU-sheng package/AdspProbe.cpp, whose DSP this is): windows (mapWindow), SMEM under the TCSR
//     mutex (lockSmem, allocItem, item), the crash reason, the survey, serviceSmp2p, serviceGlink, forceOpens (pandora bm_step), waitEvents,
//     startSmp2p, startGlink with its resume of a running remote's indices, and start()'s wait for ready (WujiSoccp.cpp:77-485), with the
//     ADSP's numbers: pid 2, SMP2P 443 in / 429 out, crash item 423, IPCC client 3 (LPASS), as pandora_adsp.c AD_PID, AD_ITEM_P2P_IN/OUT,
//     AD_ITEM_CRASH and sheng's QCOM_IPCC_CLIENT_LPASS. The QcomSmem / QcomSmp2p / QcomGlink libraries are the ones WujiSoccp.cpp links.
//   - UniXNU-sheng package/AudioProbe.cpp: the answer ring, command() (one APM command, its basic result), openGraphs, graphs(), submit,
//     the tone (playTone; its kSine became a 1 kHz -24 dBFS quarter table, b6), the PRM commands from the PRM's own port (i504), the
//     DSP address = PA | stream index << 32 (i491-i495), low DRAM for the buffer because the DSP refuses buffers above 4 GiB (i491-i495).
//   - wuji's TouchProbe.cpp smmuStreams mode 3: the S2CR of the firmware's GPI stream 0xb6 (stage 1 off, stage 2 bypass) copied to a free
//     stream match register for each of the DSP's streams; sheng's lesson that translating contexts for audio streams reset the board.
//
// What differs from WujiSoccp.cpp, and why:
//   - Doorbells from the ADSP are not taken from the IPCC: WujiSoccp.cpp's ipccIrq owns SPI 246 and RECV_ID, and reads and clears every
//     pending id, dropping the ones that are not the SOCCP's. This thread polls the shared memory instead (SMP2P item, GLINK indices): 1 ms
//     while it waits for something, 20 ms while a tone plays, 250 ms when idle. wuji_audio_ipcc_doorbell is the hook WujiSoccp.cpp can call
//     with the ids it does not own (a two-line change, see the notes); then the idle thread sleeps until the DSP rings.
//   - All state is allocated at run time (the kernel's __DATA has no room for GLINK's channel tables twice), strings stay in __DATA_CONST.
//   - SMEM allocation waits until the SOCCP thread is past its own allocations (both use the same TCSR mutex with the same owner value 1,
//     so two apps threads cannot exclude each other through it: a hold by the other apps thread reads back as our own, so neither ever
//     spins on the other - no deadlock, but no exclusion either). A hold by a remote processor (its own owner value) is tried 1000
//     times 10 us apart, never more.
//   - apfs-106 (hang review): the SMEM window, the TCSR mutex and the IPCC page are the same physical pages WujiSoccp.cpp maps (same
//     addresses, same uncached Device attributes, so the second mapping is harmless). The look mode (wuji-f 0x40000) now maps only SMEM
//     and reads it; the mutex and the IPCC page are mapped only on the way to the attach (attachWindows). Every "next:" line is followed
//     by a 1.2 s pause (nextPause), so the disk log (flushed about once a second) names the region before a possible hang.
//
// The service (b8, the official way: UniXNU-sheng 639d6a0 package/AudioProbe.cpp serve section, ShengAudioService.cpp verbatim, the
// HAL plug-in hal/ShengAudioPlugIn.c through ShengAudioAbi.h): after SPF ready (and the tone, if any) the path comes up once (pathUp:
// SMMU streams, buffer, pins, PRM, graphs opened, buffer mapped) and this thread serves the plug-in's start and stop requests. b8e: the
// shared control page and rings are made and ShengAudio is published early (wuji_audio_publish, ~52 s, no hardware), so audiomxd's
// plug-in connects at Initialize as on sheng; a start asked for before serving is remembered (publishEarly, sheng_audio_request).
// Sheng's logic (setupShared, framesNow, syncPlayback, submit from the
// ring with every taken frame cleared, kKeepMs, the request / memory / diag entry points, publishService) in
// wuji's idiom: WUJI_LOG / WA_STR, everything in the run-time State, gPending bit 2 for a request, the polled link. wuji-specific: the
// AW88480 ladder at each start (zeros proven back, ON, 60 ms of zeros with a return, 8 slots of zeros queued, UNMUTE; down: 80 ms of
// zeros, DOWN, then the graph stops) and the b6 safety rules; without wuji-f 0x400 or 0x1000000 (or with the battery under 30 %, a
// latched amplifier fault, three DSP stalls, or after wuji_audio_quiesce) the same ladder runs "dry": the same timing, the amplifiers
// never called. b10: 0x1000000 (WUJI_F_AUDIO_SPEAKERS) is the service with the speakers and no boot tone (loadForService).
// The microphones (WujiMic.c) run on this thread too, a step at a time and never waiting, unless wuji-mic=0 (g->mic). So does the sound through
// the external display (WujiDpAudio.c, macOS only: nothing at all on iPadOS), on a GPR port of its own.
#include <IOKit/IOLib.h>
#include "WujiLog.h"
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <pexpert/pexpert.h>
SYSCTL_DECL(_kern);
extern "C" {
#include "QcomGlink.h"
#include "QcomScm.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
#include "WujiAudio.h"
#include "BaldurSpeakerProtect.h"
#include "WujiAudioReach.h"
#include "WujiSensors.h"
#include "WujiSns.h"
#include "WujiMic.h"
#include "WujiDpAudio.h"
#include "ShengAudioAbi.h"
}
#include "AppsSmmuLock.h"

extern "C" volatile int32_t wuji_soccp_stats[16] __attribute__((weak_import));
extern "C" volatile int32_t native_battery_stats[16] __attribute__((weak_import));   // WujiBattery.cpp: [0] 4 published, [1] percent
// BootLog.c prints these (weak there). native_adsp_stats: [0] stage (Stage; negative: the step that failed), [1] last error, [2] DSP
// doorbells forwarded by WujiSoccp.cpp, [3] slave-kernel bits (-1 no item), [4] items (bit 0 SMP2P in 443, 1 out 429, 2 GLINK 478, 3 479,
// 4 480, 8 apps-ADSP partition, 9 global partition), [5] the GLINK descriptor found: our FIFO tail | head << 16, [6] theirs, [7] 1 started by
// us, 2 found running, [8] ms from PAS start to ready, [9] GLINK messages in, [10] out, [11] adsp_apps up | version agreed << 14 | broken
// << 15, [12] channel opens nobody serves, [13] PAS start result, [14] ms from GLINK start to version agreed, [15] SPF queries until ready.
// native_audio_stats (BootLog [audio] row): [0] stage (AudioStage), [1] last DSP status, [2] answers, [3] map handle, [4] buffers sent,
// [5] returned, [6] amplifiers answering, [7] PLL locked, [8] graph steps failed (bit per step), [9] SMMU result, [10] I2C open result,
// [11] PRM results (macro | dcodec << 8 | clock << 16), [12] last opcode, [13] I2C failures, [14] tone starts, [15] ms from thread start to
// SPF ready. native_audio_amps[i]: (addr << 16 | id register), reset pin control << 8 | io, SYSST, script registers << 16 | playing VOL.
extern "C" {
volatile int32_t native_adsp_stats[16];
char native_adsp_text[96];
volatile int32_t native_audio_stats[16];
volatile uint32_t native_audio_amps[6][4];
volatile int32_t native_adsp_audio[8];
void wuji_audio_ipcc_doorbell(uint32_t id);
// The service's rows (BootLog.c, weak there; sheng AudioProbe.cpp's meanings). native_audio_sync: [0] playback resyncs, [1] least and
// [2] most drift from the run's steady lead (frames), [3] capture (none here), [4] the steady lead; [1] and [2] are set at run time (no
// initialized __DATA). native_audio_requests: the plug-in's last 16 requests, ms << 4 | selector, [16] the next slot.
volatile int32_t native_audio_sync[5];
volatile uint64_t native_audio_requests[17];
volatile int32_t native_audio_passed;
volatile uint64_t native_audio_pa;
// native_audio_serve (BootLog [audio-serve], wuji): [0] the last start ran dry (1) or with the speakers (0), [1] ms of its ladder,
// [2] loud periods dropped while a ladder ran (lost), [3] starts, [4] starts that ran dry, [5] aborted runs, [6] status checks (amplifier
// reads with the speakers, the same 50 ms check points dry), [7] the largest gap between two check points (ms).
volatile int32_t native_audio_serve[8];
const ShengAudioDiag *sheng_audio_diag(void);
IOBufferMemoryDescriptor *sheng_audio_memory(uint32_t type);
int sheng_audio_request(uint32_t selector);
// ShengAudioService.cpp (its static initializer kept out of __mod_init_func by the build) and ButtonProbe.cpp.
extern volatile int32_t native_audio_service[8];
void native_audio_service_static_init(void) __asm__("__GLOBAL__sub_I_ShengAudioService.cpp");
void sheng_audio_service_start(void);
}
extern kmod_info_t g_kernel_kmod_info;

namespace {
#define WA_CONST __attribute__((section("__DATA_CONST,__const")))
#define WA_STR(id, text) static const char id[] WA_CONST = text
WA_STR(kSlaveKernel, "slave-kernel");
WA_STR(kMasterKernel, "master-kernel");
WA_STR(kChannelName, "adsp_apps");
WA_STR(kThreadName, "wuji-audio");
WA_STR(kCrashPrefix, "crash: ");
WA_STR(kOpenPrefix, "open: ");
WA_STR(kBootArg, "wuji-f");
WA_STR(kBatteryArg, "wuji-battery");
WA_STR(kFatalText, "FATAL");
WA_STR(kReadyText, "ready");
WA_STR(kNotReadyText, "not ready");
WA_STR(kUp, "up");
WA_STR(kDown, "down");
WA_STR(kAccepted, "accepted");
WA_STR(kRefused, "REFUSED");
WA_STR(kPlaying, "playing");
WA_STR(kStopping, "stopping");
WA_STR(kDone, "done");
WA_STR(kStopped, "stopped");
WA_STR(kDry, "dry");
WA_STR(kSpeakers, "speakers");
WA_STR(kAborted, "ABORTED");
// abortOutput's reasons (index into kWhy).
enum Why {WhyNone, WhyAmp, WhyStall, WhyWrite, WhyLadder, WhyGraphs};
WA_STR(kWhy0, "stop");
WA_STR(kWhy1, "amplifier fault");
WA_STR(kWhy2, "no buffer back for 200 ms");
WA_STR(kWhy3, "write not sent or refused");
WA_STR(kWhy4, "ladder");
WA_STR(kWhy5, "graphs");
const char *const kWhy[6] WA_CONST = {kWhy0, kWhy1, kWhy2, kWhy3, kWhy4, kWhy5};

enum Stage {StMapped = 1, StSurveyed = 2, StWaited = 3, StSmp2p = 4, StStarted = 5, StReady = 6, StGlink = 7, StChannel = 8, StSpf = 9};
enum AudioStage {AuAmps = 10, AuLook = 11, AuSmmu = 20, AuPins = 21, AuPrm = 30, AuGraphs = 40, AuMapped = 50, AuPlaying = 60,
                 AuToneDone = 70, AuGraphsChecked = 45, AuServing = 80};

// WujiSoccp.cpp kSmem, kSmemSize, kMutex, kIpcc (wuji DT; pandora_adsp.c agrees).
constexpr uint64_t kSmem = 0x81d00000, kSmemSize = 0x200000, kMutex = 0x1f40000 + 3 * 0x1000, kIpcc = 0x1106000;
// pandora_adsp.c AD_PID 2, AD_ITEM_P2P_IN 443, AD_ITEM_P2P_OUT 429, AD_ITEM_CRASH 423; wuji DT qcom,smp2p-adsp qcom,smem <443 429>,
// remote-pid 2, mboxes <&ipcc 3 2>; adsp glink-edge mboxes <&ipcc 3 0>.
constexpr uint32_t kRemotePid = 2, kItemIn = 443, kItemOut = 429, kItemCrash = 423, kClient = QCOM_IPCC_CLIENT_LPASS;
constexpr uint32_t kItemGlinkDesc = 478, kItemGlinkTx = 479, kItemGlinkRx = 480, kGlinkFifo = 0x4000;
constexpr uint32_t kFatal = 1u << 0, kReady = 1u << 1, kHandover = 1u << 2;   // qcom_q6v5: fatal, ready, handover
constexpr uint32_t kOpenByMs = 5000;
// sheng AudioProbe.cpp kIntentSize, kIntentCount; wuji DT gpr qcom,intents <0x200 0x14>.
constexpr uint32_t kIntentSize = 512, kIntentCount = 20, kRing = 16;
constexpr uint32_t kPort = 0x2001;   // sheng kPort: our GPR port

// The tone: sheng's kPeriodFrames / kSlots / kInFlight / kBufferBytes at 48 kHz stereo. b6 speaker safety: 1 kHz (48 samples a cycle,
// 10 whole cycles a period: every period is DC-free), -24 dBFS, 100 periods = 1 s, the first and the last period ramped (10 ms).
constexpr uint32_t kRate = 48000, kChannels = 2, kPeriodFrames = 480, kSlots = 8, kInFlight = 4, kBufferBytes = 64 * 1024;
constexpr uint32_t kTonePeriods = 100, kTailMs = 120, kBatteryMin = 30, kWriteMs = 30;
// The service (sheng AudioProbe.cpp kRingFrames, kLeadFrames, kKeepMs; ShengAudioAbi.h): the least lead the plug-in is given (300 ms;
// syncPlayback raises it to what the DSP's queue needs, at most 24000 frames), the path kept up 5 s after a stop. wuji: amplifier status
// (or the dry check point) every kCheckMs, 200 ms without a returned buffer aborts, at most kMaxStalls DSP stalls a boot with the
// speakers (then dry), the dry ladder's stand-ins for the amplifier calls (apfs-123: ON about 6 ms an amplifier, UNMUTE about 22 ms).
constexpr uint32_t kRingFrames = SHENG_AUDIO_RING_FRAMES, kLeadFrames = 30 * kPeriodFrames, kKeepMs = 5000;
constexpr uint32_t kCheckMs = 50, kStallMs = 200, kMaxStalls = 3, kDryOnMs = 12, kDryUnmuteMs = 44;
constexpr int64_t kDriftLimit = 3 * kPeriodFrames;
static_assert(kPeriodFrames == SHENG_AUDIO_PERIOD_FRAMES && kRate == SHENG_AUDIO_RATE && kChannels == SHENG_AUDIO_OUT_CHANNELS, "ABI");
static_assert((kRingFrames & (kRingFrames - 1)) == 0, "the ring index wraps with a mask");
// Low DRAM for the DSP's buffer (sheng setupBuffer: the DSP refuses buffers above 4 GiB, and xnu owns only 0x8c0000000 up on wuji).
// 0xAF000000 lies in UEFI's "DBI_Dump" (0xAA980000 + 0x5770000, NoHob), which Android's /memory node gives to the HLOS (0xa5a00000 +
// 0x1e3d0000) and nothing of wuji's boot uses after UEFI: an assumption, logged before the first store.
constexpr uint64_t kBufferPa = 0xaf000000ULL;
// The DSP's audio streams: wuji DT msm-audio-ion iommus <&apps_smmu 0x1001 0x80>, <&apps_smmu 0x1041 0x20>; qcom,smmu-sid-mask 0xf: the
// DSP takes buffer addresses as stream index (0x1001 & 0xf = 1) << 32 | PA, as sheng's client sends them.
constexpr uint64_t kSmmu = 0x15000000;
constexpr uint32_t kDspStreamIndex = 1;
// Primary MI2S: wuji DT canoe_snd qcom,pri-mi2s-gpios: GPIO 122 SCK, 123 DATA0, 124 DATA1, 125 WS, function 1, 8 mA, no pull; sleep:
// GPIO, 2 mA, pull-down, input. The board's ACDB (every speaker graph's I2S sink: sd_line 2) and resourcemanager put the speakers' RX
// on SD1 = GPIO 124 and the amplifiers' V/I feedback (their DATAO) on SD0 = GPIO 123: 123 stays an input in its sleep state.
constexpr unsigned kSck = 122, kSd0 = 123, kSd1 = 124, kWs = 125;

// A quarter of a 1 kHz cycle at 48 kHz, peak 2048 (-24.08 dBFS): round(2048 * sin(2 pi j / 48)), j = 0..12.
const int16_t kQuarter[13] WA_CONST = {0, 267, 530, 784, 1024, 1247, 1448, 1625, 1774, 1892, 1978, 2030, 2048};

struct Window {IOMemoryMap *map; volatile uint8_t *va;};

struct State {
    Window smem, mutex, ipcc, smmu, buffer;
    QcomSmem sm;
    QcomSmemPartition part;
    QcomSmp2p p2p;
    int masterEntry;
    uint32_t slave;
    QcomGlink glink;
    QcomGlinkChannel *channel;
    uint8_t *storage;
    bool glinkStarted, agreedNoted, startedByUs, handedOver;
    bool sns, sending;   // sns: wuji-f 0x40, the sensors' two channels on this link (WujiSns.c); false changes nothing below
    bool mic, commanding;   // mic: not with wuji-mic=0 (WujiMic.c); false changes nothing below. commanding: command() waits for the speaker
    volatile uint32_t micGen;   // how many times the plug-in asked for the input
    uint64_t glinkAt, threadAt;
    uint32_t flags;
    // Answers (sheng's ring, parsed on arrival: the receive callback runs on this thread inside qcom_glink_poll).
    WarAnswer ring[kRing];
    uint32_t ringHead, ringCount, dropped;
    uint32_t token, handle;
    // Tone (and the service: next / done / first are absolute timeline periods there).
    uint64_t dspAddr;
    uint64_t next, done, first;
    uint32_t inFlight, bits, toneLeft, ampsOn;
    uint64_t doneAt;
    // The path (pathUp: once; the tone path takes it down again).
    bool smmuDone, pathReady, loadTried, mapped;
    unsigned ampsLoaded;
    // The service (sheng Audio's fields; ShengAudioAbi.h).
    IOBufferMemoryDescriptor *control, *outRing, *inRing;
    ShengAudioControl *ctl;
    int16_t *out;
    // b8e: published (the plug-in may map and ask; set at the early publish, ~52 s), serving (the path is up and serve() runs), dead
    // (the bring-up ended without serving: starts are refused from then on). threadStarted / publishTried: once a boot each.
    volatile uint32_t want, serving, startGen, published, dead;
    bool threadStarted, publishTried;
    uint32_t failedGen;
    bool running, warm, dry, ampFault, unstopped;   // unstopped: a graph refused or did not answer the last stop
    uint64_t syncFirst, stopAsked, checkedAt, runAt;
    int64_t baseLead;
    uint32_t stalls, why, runLost;
    int32_t runSent, runDone;
    // The amplifiers' reset pins (GPIO 114, 71), mapped once for wuji_audio_quiesce (no mapping, lock or I2C there).
    Window rst[2];
    volatile uint32_t quiesced, quiescing;
    // M13.6 speaker protection chain (final mix point in submitRing(), gated by baldur-audio-prot=1).
    bool protEnabled;
    uint64_t protStoppedAt;
    BaldurSpkProt prot;
};
State *g;
volatile uint32_t gPending;
struct sysctl_oid gAudioSysctlOid;
volatile uint32_t gAudioSysctlReg;
WA_STR(kAudioSysctlName, "baldur_audio");
WA_STR(kAudioSysctlFmt, "A");
WA_STR(kAudioSysctlDescr, "AW88461 dual-speaker telemetry and protection state");
WA_STR(kAudioSysctlTextFmt,
       "amps_present=0x%x amps_loaded=0x%x amps_on=0x%x "
       "bop_tgt=0x%x bop_hw=0x%x hw_valid=0x%x "
       "vol_tgt=0x%03x/0x%03x vol_hw=0x%03x/0x%03x "
       "prot=%u shift=%u lim_hits=%llu rms_hits=%llu comp_hits=%llu "
       "peak_in=%u peak_out=%u stage=%d adsp=%d");
// The machine goes to sleep: requests are kept, none is served. AsStop asked; AsStill the audio thread has seen all of it stopped; AsWake asked
// to go on; AsLost it does not: the DSP has gone.
enum : uint32_t {AsOn, AsStop, AsStill, AsWake, AsLost};
volatile uint32_t gAsleep;

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
uint32_t rd(const Window &w, uint64_t at) {return *reinterpret_cast<volatile uint32_t *>(w.va + at);}
void wr(const Window &w, uint64_t at, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(w.va + at) = value; __asm__ volatile("dsb sy" ::: "memory");}
void fail(int step, int error) {native_adsp_stats[1] = error; __atomic_store_n(&native_adsp_stats[0], -step, __ATOMIC_RELEASE); WUJI_LOG("audio: adsp step %d failed: %d\n", step, error);}
void stage(int value) {__atomic_store_n(&native_adsp_stats[0], value, __ATOMIC_RELEASE);}
void afail(int step, int error) {native_audio_stats[1] = error; __atomic_store_n(&native_audio_stats[0], -step, __ATOMIC_RELEASE); WUJI_LOG("audio: step %d failed: %d\n", step, error);}
void astage(int value) {__atomic_store_n(&native_audio_stats[0], value, __ATOMIC_RELEASE);}
// review: hides a WA_STR constant from the optimizer, which otherwise folds the short prefixes into __TEXT,__literal8 (16 bytes).
const char *opaque(const char *p) {__asm__ volatile("" : "+r"(p)); return p;}
uint32_t hide(uint32_t v) {__asm__ volatile("" : "+r"(v)); return v;}
void note(const char *prefix, const char *text) {
    prefix = opaque(prefix);
    size_t at = 0;
    for (; prefix[at] && at < sizeof native_adsp_text - 1; ++at) native_adsp_text[at] = prefix[at];
    for (size_t i = 0; text[i] && at < sizeof native_adsp_text - 1; ++i) native_adsp_text[at++] = text[i];
    native_adsp_text[at] = 0;
}
// After every "next:" line: the disk log flushes about once a second, so a hang in the access that follows is named on disk.
constexpr uint32_t kNextPauseMs = 1200;
void nextPause() {IOSleep(kNextPauseMs);}
uint64_t nowMs() {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000;}
uint64_t msSince(uint64_t t0) {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns); return ns / 1000000;}

// WujiSoccp.cpp waitEvents: an event (the doorbell hook) or ms milliseconds; returns the event bits.
uint32_t waitEvents(uint32_t ms) {
    uint32_t bits = __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
    if (bits) return bits;
    assert_wait_timeout((event_t)&gPending, THREAD_UNINT, ms, kMillisecondScale);
    bits = __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
    if (bits) {clear_wait(current_thread(), THREAD_AWAKENED); return bits;}
    thread_block(THREAD_CONTINUE_NULL);
    return __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
}

void ring(uint32_t signal) {if (g->ipcc.va) wr(g->ipcc, QCOM_IPCC_SEND, qcom_ipcc_id(kClient, signal));}
void kickGlink(void *) {ring(QCOM_IPCC_SIGNAL_GLINK_QMP);}
void kickSmp2p() {ring(QCOM_IPCC_SIGNAL_SMP2P);}

// ---- SMEM (WujiSoccp.cpp lockSmem / allocItem / item) ----
// Bounded (1000 tries, 10 us apart: 10 ms): a remote processor's hold is never waited out. Owner value 1 (Linux's
// QCOM_MUTEX_APPS_PROC_ID), the same as WujiSoccp.cpp's: see the header for what that means for the two apps threads.
bool lockSmem() {
    if (!g->mutex.va) return false;
    uint32_t seen = 0;
    for (unsigned i = 0; i < 1000; ++i) {
        wr(g->mutex, 0, 1);
        if ((seen = rd(g->mutex, 0)) == 1) return true;
        IODelay(10);
    }
    WUJI_LOG("audio: TCSR mutex held by owner %#x for 10 ms: not taken\n", seen);
    return false;
}
void unlockSmem() {wr(g->mutex, 0, 0);}
int allocItem(uint16_t id, uint32_t size) {
    if (!lockSmem()) return -16;
    const int rc = qcom_smem_alloc(&g->sm, &g->part, id, size);
    unlockSmem();
    return rc == QcomSmemExists ? 0 : rc;
}
volatile uint8_t *item(uint16_t id, uint32_t *size) {
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_find(&g->sm, &g->part, id, &at, &bytes)) return nullptr;
    if (size) *size = bytes;
    return g->smem.va + at;
}

// After a crash (Opd2515Rproc.cpp dumpCrashReason): 80 ms for the firmware to finish its text, the edge's own partition when the global
// one has no item, and a line even when there is nothing. The survey (crashed false) only looks.
void readCrashReason(bool crashed = true) {
    QcomSmemPartition global;
    uint32_t at = 0, size = 0;
    if (crashed) IOSleep(80);
    if ((qcom_smem_partition(&g->sm, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
         qcom_smem_find(&g->sm, &global, kItemCrash, &at, &size) || !size) &&
        (!crashed || qcom_smem_find(&g->sm, &g->part, kItemCrash, &at, &size)))
        size = 0;
    char text[128];
    size_t n = 0;
    for (; n < sizeof text - 1 && n < size; ++n) {const char c = (char)g->smem.va[at + n]; if (!c) break; text[n] = c >= 32 && c < 127 ? c : '.';}
    text[n] = 0;
    if (n) {note(kCrashPrefix, text); WUJI_LOG("audio: adsp crash reason \"%s\"\n", text);}
    else if (crashed) WUJI_LOG("audio: adsp crashed without a reason\n");
}

// ---- survey (WujiSoccp.cpp survey, the ADSP's items): reads only ----
void survey() {
    int32_t bits = 0;
    if (!qcom_smem_partition(&g->sm, QCOM_SMEM_HOST_APPS, kRemotePid, &g->part)) {
        bits |= 1 << 8;
        const uint16_t ids[5] = {kItemIn, kItemOut, kItemGlinkDesc, kItemGlinkTx, kItemGlinkRx};
        for (unsigned i = 0; i < 5; ++i) if (item(ids[i], nullptr)) bits |= 1 << i;
    }
    QcomSmemPartition global;
    if (!qcom_smem_partition(&g->sm, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global)) bits |= 1 << 9;
    native_adsp_stats[4] = bits;
    native_adsp_stats[3] = -1;
    if (volatile uint8_t *in = (bits & (1 << 8)) ? item(kItemIn, nullptr) : nullptr) {
        QcomSmp2p view = {};
        view.in = reinterpret_cast<volatile uint32_t *>(in);
        view.local_pid = 0; view.remote_pid = kRemotePid;
        const int check = qcom_smp2p_check_in(view.in, 0, kRemotePid);
        const int index = check ? -1 : qcom_smp2p_find_in(&view, kSlaveKernel);
        if (index >= 0) {g->slave = qcom_smp2p_in_value(&view, index); native_adsp_stats[3] = (int32_t)g->slave;}
        WUJI_LOG("audio: adsp smp2p in %08x %08x %08x %08x check %d entry %d\n", view.in[0], view.in[1], view.in[2], view.in[3], check, index);
    }
    uint32_t dsize = 0;
    volatile uint8_t *desc = (bits & (1 << 8)) ? item(kItemGlinkDesc, &dsize) : nullptr;
    if (desc && dsize >= 16) {
        const volatile uint32_t *d = reinterpret_cast<const volatile uint32_t *>(desc);
        native_adsp_stats[5] = (int32_t)((d[0] & 0xffff) | (d[1] & 0xffff) << 16);
        native_adsp_stats[6] = (int32_t)((d[2] & 0xffff) | (d[3] & 0xffff) << 16);
    }
    readCrashReason(false);
    WUJI_LOG("audio: adsp survey items %#x sk %#x ours %#x theirs %#x\n", (unsigned)bits, (unsigned)native_adsp_stats[3],
             (unsigned)native_adsp_stats[5], (unsigned)native_adsp_stats[6]);
}

// ---- the link (WujiSoccp.cpp serviceSmp2p / serviceGlink / forceOpens, polled) ----
void serviceSmp2p() {
    if (!g->p2p.out) return;
    if (!g->p2p.in) {
        if (volatile uint8_t *in = item(kItemIn, nullptr)) {
            if (qcom_smp2p_check_in(reinterpret_cast<volatile uint32_t *>(in), 0, kRemotePid)) return;   // not written yet
            g->p2p.in = reinterpret_cast<volatile uint32_t *>(in);
        } else {
            return;
        }
    }
    uint32_t value = 0, changed = 0;
    if (qcom_smp2p_service(&g->p2p, kSlaveKernel, &value, &changed)) kickSmp2p();
    g->slave = value;
    native_adsp_stats[3] = (int32_t)value;
    if (changed) WUJI_LOG("audio: adsp slave-kernel %#x (changed %#x)\n", value, changed);
    if (changed & value & kFatal) readCrashReason();
    if ((changed & value & kHandover) && !g->handedOver && g->startedByUs) {
        g->handedOver = true;
        wuji_audio_pas_handover();   // qcom_pas_handover: the proxy votes go back
    }
}

void forceOpens() {
    if (!g->glink.version_agreed || msSince(g->glinkAt) < kOpenByMs) return;
    QcomGlinkChannel *c = g->channel;
    if (!c || c->initiator || c->remote_open || c->up) return;
    c->initiator = 1;
    c->open_sent = 0;
    WUJI_LOG("audio: the ADSP did not open %s: opening it\n", c->name);
}

void serviceGlink() {
    if (!g->glinkStarted) return;
    if (!g->glink.rx.data) {
        uint32_t size = 0;
        if (volatile uint8_t *rx = item(kItemGlinkRx, &size)) qcom_glink_set_rx(&g->glink, rx, size);
    }
    qcom_glink_poll(&g->glink);
    forceOpens();
    const uint32_t up = g->channel && g->channel->up ? 1u : 0u;
    native_adsp_stats[9] = (int32_t)g->glink.rx_messages;
    native_adsp_stats[10] = (int32_t)g->glink.tx_messages;
    native_adsp_stats[11] = (int32_t)(up | (uint32_t)g->glink.version_agreed << 14 | (uint32_t)g->glink.broken << 15);
    native_adsp_stats[12] = (int32_t)g->glink.unknown_opens;
    if (g->glink.unknown_opens && strncmp(native_adsp_text, opaque(kCrashPrefix), 7)) note(kOpenPrefix, g->glink.unknown_names);
    if (g->glink.version_agreed && !g->agreedNoted) {
        g->agreedNoted = true;
        native_adsp_stats[14] = (int32_t)msSince(g->glinkAt);
        WUJI_LOG("audio: adsp GLINK version agreed after %d ms\n", native_adsp_stats[14]);
    }
}

void service() {serviceSmp2p(); serviceGlink();}
// The sensor thread's messages out, after the sound's own: never in the middle of one of its sends.
void serviceSns() {
    if (g->sns && !g->sending) wuji_sns_service(&g->glink, (g->slave & kFatal) || g->glink.broken);
}
uint32_t wanted() {return __atomic_load_n(&gAsleep, __ATOMIC_ACQUIRE) ? 0u : __atomic_load_n(&g->want, __ATOMIC_ACQUIRE);}
// The microphone's next step, in the same places; no command of its own while the speaker starts, stops or waits for one.
void serviceMic() {
    if (g->mic && g->serving && !g->sending)
        wuji_mic_turn((wanted() & ShengAudioInputRunning) != 0, __atomic_load_n(&g->micGen, __ATOMIC_ACQUIRE),
                      g->warm || g->commanding, (g->slave & kFatal) || g->glink.broken);
}
// The external display's, too.
void serviceDp() {
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (g->serving && !g->sending) wuji_dpaudio_turn(g->warm || g->commanding, (g->slave & kFatal) || g->glink.broken);
#endif
}
uint32_t idleMs() {
    const uint32_t ms = g->sns ? wuji_sns_idle_ms() : 250;
    return wuji_dpaudio_idle_ms(g->mic ? wuji_mic_idle_ms(ms) : ms);
}

// Runs the link until done() holds or ms pass, looking every step ms (or at once when the doorbell hook rings).
template <typename F> bool waitUntil(uint32_t ms, uint32_t step, F done) {
    const uint64_t end = nowMs() + ms;
    for (;;) {
        service();
        if (done()) return true;
        if (nowMs() >= end) return false;
        serviceSns();
        serviceMic();
        serviceDp();
        (void)waitEvents(step);
    }
}

// ---- answers and sends (sheng AudioProbe.cpp dspReceive / nextAnswer / send / command, on one thread) ----
void receive(void *, QcomGlinkChannel *, const uint8_t *data, uint32_t length) {
    WarAnswer a;
    if (wuji_ar_parse(data, length, &a) == WarBad) return;
    if (wuji_dpaudio_answer(&a)) return;         // by its port
    if (g->mic && wuji_mic_answer(&a)) return;   // before the ring: whoever waits on it (command, play, pump, serve) sees only the speaker's
    native_audio_stats[2] = native_audio_stats[2] + 1;
    native_audio_stats[12] = (int32_t)a.opcode;
    if (g->ringCount == kRing) {g->dropped++; return;}
    g->ring[(g->ringHead + g->ringCount) % kRing] = a;
    g->ringCount++;
}
void channelState(void *, QcomGlinkChannel *c, int up) {WUJI_LOG("audio: channel %s %s\n", c->name, up ? kUp : kDown);}

bool pop(WarAnswer &a) {
    if (!g->ringCount) return false;
    a = g->ring[g->ringHead];
    g->ringHead = (g->ringHead + 1) % kRing;
    g->ringCount--;
    return true;
}
bool nextAnswer(WarAnswer &a, uint32_t ms, uint32_t step) {
    if (pop(a)) return true;
    return waitUntil(ms, step, [&a] {return pop(a);});
}

// One GPR packet out; waits (polling) for a remote intent or FIFO room, up to ms (2 s).
bool send(const uint8_t *packet, uint32_t length, uint32_t ms = 2000) {
    if (!length || !g->channel) return false;
    int rc = QcomGlinkAgain;
    g->sending = true;
    const bool sent = waitUntil(ms, 1, [&] {
        if (!g->channel->up) return false;
        rc = qcom_glink_send(&g->glink, g->channel, packet, length);
        if (rc == QcomGlinkOk) native_adsp_audio[0] = native_adsp_audio[0] + 1;
        else if (rc == QcomGlinkAgain) native_adsp_audio[1] = native_adsp_audio[1] + 1;
        return rc != QcomGlinkAgain;
    });
    g->sending = false;
    if (!sent || rc != QcomGlinkOk) {
        native_adsp_audio[2] = native_adsp_audio[2] + 1;
        native_adsp_audio[7] = (int32_t)length;
        return false;
    }
    serviceGlink();   // push it out now
    return true;
}

void handleWriteDone(const WarAnswer &a);
// sheng command(): sends and waits for the command's basic result (the map: its handle; PRM: its done), buffer answers on the side.
bool command(uint32_t length, const uint8_t *packet, uint32_t opcode) {
    struct Commanding {Commanding() {g->commanding = true;} ~Commanding() {g->commanding = false;}} commanding;
    if (!send(packet, length)) return false;
    const uint64_t end = nowMs() + 2000;
    WarAnswer a;
    while (nowMs() < end) {
        if (!nextAnswer(a, 2000, 1)) break;
        if (a.opcode == WAR_OP_MEM_MAP_DONE && opcode == WAR_OP_MEM_MAP) {g->handle = a.handle; native_audio_stats[3] = (int32_t)a.handle; return true;}
        if (a.opcode == WGPR_OP_BASIC_RESULT && a.result_opcode == opcode) {
            native_audio_stats[1] = (int32_t)a.status;
            if (a.status) WUJI_LOG("audio: opcode %#x -> status %#x\n", opcode, a.status);
            return a.status == 0;
        }
        if ((a.opcode == WAR_OP_PRM_REQUEST_DONE && opcode == WAR_OP_PRM_REQUEST) ||
            (a.opcode == WAR_OP_PRM_RELEASE_DONE && opcode == WAR_OP_PRM_RELEASE)) {
            native_audio_stats[1] = (int32_t)a.status;
            return a.status == 0;
        }
        if (a.opcode == WAR_OP_WRITE_DONE) {   // sheng: a buffer answer during a command belongs to the running stream
            handleWriteDone(a);
            if (g->serving) native_audio_passed = native_audio_passed + 1;
        }
    }
    native_audio_stats[1] = -60;
    WUJI_LOG("audio: opcode %#x: no answer\n", opcode);
    return false;
}

// ---- the attach and start (WujiSoccp.cpp startSmp2p / start / startGlink with the ADSP's numbers) ----
// The TCSR mutex page and the apps IPCC page, first touched here (not in the look mode). Same pages as WujiSoccp.cpp's gMutex and
// gIpcc (wuji DT hwlock 3 of syscon@1f40000, qcom,ipcc@1106000), only the apps client's own registers (SEND, RECV_ENABLE) are written.
bool attachWindows() {
    if (g->mutex.va && g->ipcc.va) return true;
    WUJI_LOG("audio: next: TCSR mutex %#llx (bounded tries), IPCC %#llx (SEND, RECV_ENABLE of client %u)\n", kMutex, kIpcc, kClient);
    nextPause();
    return (g->mutex.va || mapWindow(g->mutex, kMutex, 0x1000)) && (g->ipcc.va || mapWindow(g->ipcc, kIpcc, 0x1000));
}

bool startSmp2p() {
    if (!attachWindows()) {fail(StSmp2p, -12); return false;}
    int rc = allocItem(kItemOut, QCOM_SMP2P_ITEM_BYTES);
    uint32_t size = 0;
    volatile uint8_t *out = rc ? nullptr : item(kItemOut, &size);
    if (!out || size < QCOM_SMP2P_ITEM_BYTES) {fail(StSmp2p, rc ? rc : -5); return false;}
    qcom_smp2p_init_out(&g->p2p, reinterpret_cast<volatile uint32_t *>(out), 0, kRemotePid);
    g->masterEntry = qcom_smp2p_add_entry(&g->p2p, kMasterKernel);
    // RECV_ENABLE of the DSP's two doorbells: RECV_ID shows only enabled ids, so WujiSoccp.cpp's ipccIrq can forward them (hook).
    wr(g->ipcc, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(kClient, QCOM_IPCC_SIGNAL_SMP2P));
    wr(g->ipcc, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(kClient, QCOM_IPCC_SIGNAL_GLINK_QMP));
    kickSmp2p();
    stage(StSmp2p);
    serviceSmp2p();
    WUJI_LOG("audio: adsp slave-kernel %#x at attach (%s)\n", g->slave,
             (g->slave & kFatal) ? kFatalText : (g->slave & kReady) ? kReadyText : kNotReadyText);
    return true;
}

// qcom_pas_start + qcom_q6v5_wait_for_start: up to 5 s for ready, fatal failing at once.
bool startDsp() {
    const uint64_t t = mach_absolute_time();
    const int rc = wuji_audio_pas_start();
    native_adsp_stats[13] = rc;
    if (rc) {fail(StStarted, rc); return false;}
    g->startedByUs = true;
    native_adsp_stats[7] = 1;
    stage(StStarted);
    const bool came = waitUntil(5000, 1, [] {return (g->slave & (kReady | kFatal)) != 0;});
    native_adsp_stats[8] = (int32_t)msSince(t);
    WUJI_LOG("audio: adsp started, slave-kernel %#x after %d ms\n", g->slave, native_adsp_stats[8]);
    if (!came || (g->slave & kFatal)) {
        readCrashReason();   // nothing taken back: a PAS shutdown can hang TrustZone here, and the DSP may still run on its votes
        fail(StReady, came ? -14 : -60);
        return false;
    }
    if ((g->slave & kHandover) && !g->handedOver) {g->handedOver = true; wuji_audio_pas_handover();}
    return true;
}

bool startGlink() {
    uint32_t dsize = 0, was[4] = {0, 0, 0, 0};
    volatile uint8_t *old = item(kItemGlinkDesc, &dsize);
    if (old && dsize >= 16)
        for (unsigned i = 0; i < 4; ++i) was[i] = reinterpret_cast<const volatile uint32_t *>(old)[i];
    int rc = allocItem(kItemGlinkDesc, 32);
    if (!rc) rc = allocItem(kItemGlinkTx, kGlinkFifo);
    uint32_t size = 0;
    volatile uint8_t *desc = item(kItemGlinkDesc, &dsize), *txf = item(kItemGlinkTx, &size);
    if (rc || !desc || !txf || dsize < 32) {fail(StGlink, rc ? rc : -2); return false;}
    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    const QcomGlinkFifo tx = {&d[1], &d[0], txf, size}, rx = {&d[3], &d[2], nullptr, 0};
    qcom_glink_init(&g->glink, tx, rx, kickGlink, nullptr);
    if (old && !g->startedByUs) {   // WujiSoccp.cpp startGlink: a running remote keeps its session's indices
        const bool keep = was[2] < kGlinkFifo && !(was[2] & 7u);
        d[1] = d[0];
        d[2] = keep ? was[2] : d[3];
        __asm__ volatile("dsb sy" ::: "memory");
        WUJI_LOG("audio: adsp GLINK resumed: ours %u/%u theirs %u/%u\n", d[0], d[1], d[2], d[3]);
    }
    g->storage = static_cast<uint8_t *>(IOMallocData((vm_size_t)kIntentSize * kIntentCount));
    const QcomGlinkClient client = {channelState, receive};   // copied into the channel (WujiSoccp.cpp applyClients' glue)
    g->channel = g->storage ? qcom_glink_channel(&g->glink, kChannelName, kIntentSize, kIntentCount, g->storage, &client, nullptr, 0) : nullptr;
    if (!g->channel) {fail(StGlink, -12); return false;}
    if (g->flags & WUJI_F_SENSORS) g->sns = wuji_sns_channels(&g->glink) == 0;   // before the first poll; a failure costs only the sensors
    g->glinkAt = mach_absolute_time();
    g->glinkStarted = true;
    stage(StGlink);
    serviceGlink();
    return true;
}

// sheng gpr_spf_*: GET_SPF_STATE every 100 ms until the APM says 1 (ready), up to 15 s.
bool spfReady() {
    uint8_t b[WGPR_HEADER_BYTES];
    for (uint32_t q = 1; q <= 150; ++q) {
        native_adsp_stats[15] = (int32_t)q;
        if (!send(b, wuji_gpr_spf_query(b, sizeof b, kPort, ++g->token))) return false;
        WarAnswer a;
        const uint64_t end = nowMs() + 100;
        for (uint64_t now = nowMs(); now < end && nextAnswer(a, (uint32_t)(end - now), 1); now = nowMs()) {
            if (a.opcode == WGPR_OP_APM_SPF_STATE && a.status == 1) return true;
        }
    }
    return false;
}

// ---- the speaker path (sheng AudioProbe.cpp setupSmmu / setupBuffer / setupPins / openGraphs / graphs / submit / playTone) ----
// TouchProbe.cpp smmuStreams mode 3 for the DSP's two streams. 0: matched (or already were) | bit per stream written << 4; negative errors.
int smmuStreams() {
    WUJI_LOG("audio: next: apps SMMU %#llx (sCR0, SMR/S2CR reads)\n", kSmmu);
    nextPause();
    if (!g->smmu.va && !mapWindow(g->smmu, kSmmu, 0x1000)) return -12;
    const uint32_t scr0 = rd(g->smmu, 0);
    uint32_t nsmr = rd(g->smmu, 0x20) & 0xff;
    if (nsmr > 128) nsmr = 128;   // review: SMMUv2 has at most 128 groups; S2CR 0xc00 + 4 * i must stay inside the 4 KiB window
    WUJI_LOG("audio: smmu sCR0=%#x NSMR %u\n", scr0, nsmr);
    uint32_t s2cr = 0;
    bool found = false;
    static const uint32_t refSids[2] = {0xb6u, 0x60u};
    for (unsigned r = 0; r < 2u && !found; ++r) {
        for (uint32_t i = 0; i < nsmr && !found; i++) {
            const uint32_t smr = rd(g->smmu, 0x800 + 4 * i);
            if ((smr & 0x80000000u) && ((refSids[r] ^ smr) & ~(smr >> 16) & 0x7fff) == 0) {
                s2cr = rd(g->smmu, 0xc00 + 4 * i);
                found = true;
            }
        }
    }
    if (!found) return -2;
    static const uint16_t sid[2][2] WA_CONST = {{0x1001, 0x80}, {0x1041, 0x20}};
    int result = 0;
    // The free-SMR pick and its writes under the apps-SMMU lock (sheng AudioProbe.cpp setupSmmu): touch and Wi-Fi pick too.
    AppsSmmuLock smmuGuard;
    if (!smmuGuard.ready()) return -12;
    for (unsigned s = 0; s < 2; ++s) {
        const uint32_t id = sid[s][0], mask = sid[s][1];
        uint32_t i, freei = ~0u;
        for (i = 0; i < nsmr; i++) {
            const uint32_t smr = rd(g->smmu, 0x800 + 4 * i);
            if (!(smr & 0x80000000u)) {if (freei == ~0u) freei = i; continue;}
            if (((id ^ smr) & ~((smr >> 16) | mask) & 0x7fff) == 0) break;   // an SMR that already takes some of these streams
        }
        if (i < nsmr) {
            WUJI_LOG("audio: sid %#x/%#x already matched by SMR %u (%#x, S2CR %#x)\n", id, mask, i, rd(g->smmu, 0x800 + 4 * i), rd(g->smmu, 0xc00 + 4 * i));
            continue;
        }
        if (freei == ~0u) return -3;
        WUJI_LOG("audio: next: SMR %u = sid %#x mask %#x -> S2CR %#x\n", freei, id, mask, s2cr);
        nextPause();
        wr(g->smmu, 0xc00 + 4 * freei, s2cr);
        wr(g->smmu, 0x800 + 4 * freei, 0x80000000u | mask << 16 | id);
        result |= 1 << (4 + s);
    }
    return result;
}

bool setupBuffer() {
    if (!g->buffer.va) {   // mapped once (the tone, then the service)
        WUJI_LOG("audio: next: buffer %#llx + %#x (low DRAM, Device mapping)\n", kBufferPa, kBufferBytes);
        nextPause();
        if (!mapWindow(g->buffer, kBufferPa, kBufferBytes)) return false;
    }
    native_audio_pa = kBufferPa;
    for (uint32_t o = 0; o < kBufferBytes; o += 4) *reinterpret_cast<volatile uint32_t *>(g->buffer.va + o) = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    g->dspAddr = kBufferPa | (uint64_t)kDspStreamIndex << 32;
    return true;
}

uint32_t periodBytes() {return kPeriodFrames * kChannels * 2;}   // the stream is always 16-bit; the converter widens for 32-bit slots

bool openGraphs(const WarFormat &stream, const WarFormat &dev) {
    uint8_t b[WGPR_MAX_PACKET];
    static const WarI2s i2s WA_CONST = {WAR_I2S_PRIMARY, WAR_I2S_SD1, WAR_WS_INTERNAL};   // the ACDB's speaker sink: SD1
    int failed = 0;
    if (!command(wuji_ar_open_speaker_device(b, sizeof b, kPort, ++g->token), b, WAR_OP_GRAPH_OPEN)) failed |= 1;
    if (!failed && !command(wuji_ar_config_speaker_device(b, sizeof b, kPort, ++g->token, &dev, &i2s), b, WAR_OP_SET_CFG)) failed |= 2;
    if (!failed && !command(wuji_ar_open_playback_stream(b, sizeof b, kPort, ++g->token), b, WAR_OP_GRAPH_OPEN)) failed |= 4;
    if (!failed && !command(wuji_ar_config_playback_stream(b, sizeof b, kPort, ++g->token, &stream, &dev), b, WAR_OP_SET_CFG)) failed |= 8;
    if (!failed && !command(wuji_ar_config_playback_shmem(b, sizeof b, kPort, ++g->token, &stream), b, WAR_OP_SET_CFG)) failed |= 16;
    native_audio_stats[8] = failed;
    return !failed;
}

// sheng graphs(): the device subgraph first, but the stream first when stopping (and closing).
bool graphs(uint32_t opcode) {
    uint8_t b[WGPR_MAX_PACKET];
    const bool streamFirst = opcode == WAR_OP_GRAPH_STOP || opcode == WAR_OP_GRAPH_CLOSE;
    const uint32_t first = streamFirst ? WAR_SG_PLAY : WAR_SG_SPEAKER, second = streamFirst ? WAR_SG_SPEAKER : WAR_SG_PLAY;
    const bool a = command(wuji_ar_graph_command(b, sizeof b, kPort, ++g->token, opcode, first), b, opcode);
    const bool c = command(wuji_ar_graph_command(b, sizeof b, kPort, ++g->token, opcode, second), b, opcode);
    if (opcode == WAR_OP_GRAPH_STOP) g->unstopped = !a || !c;
    return a && c;
}

// One sample of the 1 kHz cycle (k = 0..47) from the quarter table.
int32_t sine(uint32_t k) {
    return k <= 12 ? kQuarter[k] : k <= 24 ? kQuarter[24 - k] : k <= 36 ? -kQuarter[k - 24] : -kQuarter[48 - k];
}
// Fills slot n % kSlots with the next period, using aligned 32-bit stores (Device memory), then sends it: a tone period while
// toneLeft counts down (the first ramped up, the last down), zeros otherwise.
// Note (WUJI_F_AUDIO_TONE 0x400, default off): this diagnostic boot tone is strictly a fixed 1 s, 1 kHz sine capped at <= 2048
// (-24.08 dBFS, ~10 dB below the -14 dBFS thermal RMS cap and ~23 dB below the -1 dBFS peak ceiling), halved again when
// baldur-audio-prot=0; it never carries arbitrary user audio.
bool submit() {
    uint8_t b[WGPR_MAX_PACKET];
    const uint32_t slot = (uint32_t)(g->next % kSlots), bytes = periodBytes();
    volatile uint32_t *dst = reinterpret_cast<volatile uint32_t *>(g->buffer.va + slot * bytes);
    const uint32_t left = g->toneLeft;
    for (uint32_t i = 0; i < kPeriodFrames; ++i) {
        int32_t v = 0;
        if (left) {
            const uint32_t gain = left == kTonePeriods ? i : left == 1 ? kPeriodFrames - 1 - i : kPeriodFrames;
            v = sine(i % 48) * (int32_t)gain / (int32_t)kPeriodFrames;
            if (v > 2048) v = 2048;
            else if (v < -2048) v = -2048;
            if (!g->protEnabled) v >>= 1;
        }
        const uint32_t s16 = (uint16_t)(int16_t)v;
        dst[i] = s16 | s16 << 16;
    }
    if (left) g->toneLeft = left - 1;
    __asm__ volatile("dsb sy" ::: "memory");
    // While an amplifier is on a write may not block the status reads: kWriteMs, then the caller mutes.
    if (!send(b, wuji_ar_write(b, sizeof b, kPort, (uint32_t)g->next, g->dspAddr + slot * bytes, g->handle, bytes), g->ampsOn ? kWriteMs : 2000))
        return false;
    native_audio_stats[4] = native_audio_stats[4] + 1;
    g->next++;
    g->inFlight++;
    return true;
}
void syncPlayback();
void handleWriteDone(const WarAnswer &a) {
    if (g->inFlight) g->inFlight--;
    g->done++;
    g->doneAt = nowMs();
    native_audio_stats[5] = native_audio_stats[5] + 1;
    if (a.status) native_audio_stats[1] = (int32_t)a.status;
    if (g->running) {   // a service run (sheng handle(): the frames consumed, the lead kept)
        g->runDone++;
        g->ctl->out_frames = (g->done - g->first) * kPeriodFrames;
        syncPlayback();
    }
}
// Keeps kInFlight periods queued for ms milliseconds. While an amplifier is on, its status is read on entry and then every 50 ms
// (b6: at most 100 ms apart; every step between two reads is bounded: one write of at most kWriteMs, or a 20 ms answer wait). False
// at once on an amplifier fault, a write that fails or is refused, or no buffer returned for 200 ms: the caller mutes.
bool play(uint32_t ms) {
    const uint64_t end = nowMs() + ms;
    uint64_t checked = 0;
    g->doneAt = nowMs();
    while (nowMs() < end) {
        if (g->ampsOn && nowMs() - checked >= 50) {
            checked = nowMs();
            if (wuji_audio_amp_check()) return false;
        }
        if (nowMs() - g->doneAt > 200) {WUJI_LOG("audio: no buffer back for 200 ms\n"); return false;}
        if (g->inFlight < kInFlight) {
            if (!submit()) {WUJI_LOG("audio: write not sent\n"); return false;}
            continue;
        }
        WarAnswer a;
        if (!nextAnswer(a, 20, 2)) continue;
        if (a.opcode == WAR_OP_WRITE_DONE) handleWriteDone(a);
        else if (a.opcode == WGPR_OP_BASIC_RESULT && a.status) {   // a command the DSP refused
            WUJI_LOG("audio: opcode %#x refused: %#x\n", a.result_opcode, a.status);
            native_audio_stats[1] = (int32_t)a.status;
            if (a.result_opcode == WAR_OP_WRITE) return false;
        }
    }
    return true;
}

// The PRM's votes and the bit clock, from the PRM's own port (sheng micPrm, i504). Non-fatal: the I2S endpoint may vote itself.
void prm(bool on, uint32_t bitHz) {
    uint8_t b[WGPR_MAX_PACKET];
    const uint32_t op = on ? WAR_OP_PRM_REQUEST : WAR_OP_PRM_RELEASE;
    auto run = [&](uint32_t n) -> uint32_t {
        native_audio_stats[1] = -1;
        if (command(n, b, op)) return 0;
        return native_audio_stats[1] == -1 || native_audio_stats[1] == -60 ? 0xffu : ((uint32_t)native_audio_stats[1] & 0xffu) | 0x80u;
    };
    uint32_t r = 0;
    if (on) {
        r |= run(wuji_ar_prm_vote(b, sizeof b, WAR_PRM_IID, ++g->token, WAR_HW_MACRO, 1));
        r |= run(wuji_ar_prm_vote(b, sizeof b, WAR_PRM_IID, ++g->token, WAR_HW_DCODEC, 1)) << 8;
        r |= run(wuji_ar_prm_clock(b, sizeof b, WAR_PRM_IID, ++g->token, WAR_CLK_PRI_MI2S_IBIT, bitHz, WAR_CLK_ATTR_COUPLE_NO)) << 16;
        native_audio_stats[11] = (int32_t)r;
        WUJI_LOG("audio: PRM votes and %u Hz bit clock -> %#x\n", bitHz, r);
    } else {
        (void)run(wuji_ar_prm_clock(b, sizeof b, WAR_PRM_IID, ++g->token, WAR_CLK_PRI_MI2S_IBIT, 0, 0));
        (void)run(wuji_ar_prm_vote(b, sizeof b, WAR_PRM_IID, ++g->token, WAR_HW_DCODEC, 0));
        (void)run(wuji_ar_prm_vote(b, sizeof b, WAR_PRM_IID, ++g->token, WAR_HW_MACRO, 0));
    }
}

// The I2S pins: SCK and WS as Android's active state (function 1, 8 mA, no pull), SD1 the same at 2 mA (b6: the first run bounds the
// current into a wrongly driven line); SD0 in Android's sleep state (GPIO input, pull-down, 2 mA), never driven. off: all back to sleep.
void pins(bool on) {
    wuji_audio_gpio(kSd0, 0, 1, 2, -1);
    wuji_audio_gpio(kSck, on ? 1 : 0, on ? 0 : 1, on ? 8 : 2, -1);
    wuji_audio_gpio(kWs, on ? 1 : 0, on ? 0 : 1, on ? 8 : 2, -1);
    wuji_audio_gpio(kSd1, on ? 1 : 0, on ? 0 : 1, 2, -1);
}

// The formats: the stream always 16-bit stereo, the I2S slots 16 or 32 bits (wuji-f 0x4000000).
const WarFormat kStream WA_CONST = {kRate, 16, kChannels};
WarFormat devFormat() {
    WarFormat dev = {kRate, 16, kChannels};
    dev.bits = (uint16_t)g->bits;
    return dev;
}

void pathDown() {
    g->protStoppedAt = nowMs();
    baldur_spk_prot_stream_reset(&g->prot, 0);
    graphs(WAR_OP_GRAPH_CLOSE);
    prm(false, 0);
    pins(false);
    g->pathReady = false;
}

// critic b8 4: the path up, shared by the tone and the service (sheng setupSmmu / setupBuffer / setupPins / PRM / openGraphs + map).
// Once is enough for the SMMU streams, the buffer's mapping and its map at the DSP (MEM_MAP's handle outlives the graphs: the tone's
// close leaves it, so the service's pathUp after a tone does not map the buffer a second time). A failure takes back what it raised.
bool pathUp() {
    if (g->pathReady) return true;
    if (!g->smmuDone) {
        const int smmu = smmuStreams();
        native_audio_stats[9] = smmu;
        if (smmu < 0) {afail(AuSmmu, smmu); return false;}
        g->smmuDone = true;
    }
    astage(AuSmmu);
    if (!setupBuffer()) {afail(AuMapped, -12); return false;}
    pins(true);
    astage(AuPins);
    prm(true, kRate * kChannels * g->bits);
    astage(AuPrm);
    const WarFormat dev = devFormat();
    uint8_t b[WGPR_MAX_PACKET];
    bool ok = openGraphs(kStream, dev);
    WUJI_LOG("audio: graphs %s (failed steps %#x)\n", ok ? kAccepted : kRefused, native_audio_stats[8]);
    if (!ok) {
        afail(AuGraphs, native_audio_stats[1]);
    } else if (astage(AuGraphs), !g->mapped) {
        ok = command(wuji_ar_map(b, sizeof b, kPort, ++g->token, g->dspAddr, kBufferBytes), b, WAR_OP_MEM_MAP);
        g->mapped = ok;
        if (!ok) afail(AuMapped, native_audio_stats[1]);
    }
    if (!ok) {pathDown(); return false;}
    astage(AuMapped);
    g->pathReady = true;
    return true;
}

// The speakers may play: the boot tone's bit (0x400) or b10's service-only bit (0x1000000). Each start still checks the battery, the
// loaded scripts, a latched fault, the stalls and the quiesce (startOutput).
bool speakersAsked() {return (g->flags & (WUJI_F_AUDIO_TONE | WUJI_F_AUDIO_SPEAKERS)) != 0;}
// Both amplifiers' scripts read, written and read back (LOAD: powered down and muted afterwards, no I2S clock needed); once a boot.
unsigned loadAmps() {
    const unsigned scripts = wuji_audio_amp_load();
    g->loadTried = true;
    const unsigned loaded = scripts ? wuji_audio_amp_power(WUJI_AMP_LOAD) : 0u;
    __atomic_store_n(&g->ampsLoaded, loaded, __ATOMIC_RELAXED);
    WUJI_LOG("audio: amplifiers loaded %#x (scripts %#x)\n", loaded, scripts);
    return loaded;
}

// The boot tone (wuji-f 0x400, b6), before the service: once a boot, the battery at kBatteryMin % or more (BOP and the boost run from
// VBAT), both amplifiers' scripts written and read back before anything clocks. The path goes down again after it (the service brings
// it up once more). Without 0x400 nothing here: the service's pathUp is the graphs' check.
void speaker() {
    if (!(g->flags & WUJI_F_AUDIO_TONE)) return;
    const int32_t state = &native_battery_stats ? native_battery_stats[0] : -1, percent = state == 4 ? native_battery_stats[1] : -1;
    if (native_audio_stats[14] || percent < (int32_t)kBatteryMin) {
        WUJI_LOG("audio: tone skipped: battery %d%% (state %d), tones %d\n", percent, state, native_audio_stats[14]);
        return;
    }
    if (!loadAmps() || !pathUp()) return;
    if (graphs(WAR_OP_GRAPH_PREPARE) && graphs(WAR_OP_GRAPH_START)) {
        native_audio_stats[14] = native_audio_stats[14] + 1;
        g->next = g->done = 0;
        g->inFlight = g->toneLeft = 0;
        __atomic_store_n(&g->ampsOn, 0u, __ATOMIC_RELAXED);
        // Zeros first: the bit clock runs before the PLLs lock, and HMUTE goes off only while zeros stream. "Stream" is proven, not
        // assumed: the DSP has returned zero periods before the power-up, and one of the periods sent in the last zeros window before
        // the unmute (returns come in order, so done > first means a buffer sent in that window came back).
        bool ok = play(100) && g->done > 0;
        if (ok) __atomic_store_n(&g->ampsOn, wuji_audio_amp_power(WUJI_AMP_ON), __ATOMIC_RELAXED);
        const uint64_t first = g->next;
        ok = ok && g->ampsOn && play(60) && g->done > first;
        // Every slot queued with zeros (80 ms; play() reuses a slot only after its return) so the unmute (~16 ms an amplifier) runs
        // well inside streaming zeros, not into an underrun.
        while (ok && g->inFlight < kSlots) ok = submit();
        const unsigned on = g->ampsOn, unmuted = ok ? wuji_audio_amp_power(WUJI_AMP_UNMUTE) : 0;
        ok = ok && unmuted == on;                   // all on, or none plays
        WUJI_LOG("audio: amplifiers on %#x unmuted %#x (zeros returned %u, window from %u): %s\n", on, unmuted, (unsigned)g->done,
                 (unsigned)first, ok ? kPlaying : kStopping);
        if (ok) {
            astage(AuPlaying);
            g->toneLeft = kTonePeriods;
            ok = play(kTonePeriods * 10 + kTailMs);  // the tone, then zeros through the queue
        }
        (void)wuji_audio_amp_power(WUJI_AMP_DOWN);   // muted and down before the graph stops, on every path
        __atomic_store_n(&g->ampsOn, 0u, __ATOMIC_RELAXED);
        graphs(WAR_OP_GRAPH_STOP);
        WUJI_LOG("audio: tone %s: sent %d returned %d status %d\n", ok ? kDone : kStopped, native_audio_stats[4],
                 native_audio_stats[5], native_audio_stats[1]);
        if (ok) astage(AuToneDone); else afail(AuPlaying, native_audio_stats[1]);
    } else {
        afail(AuPlaying, native_audio_stats[1]);
    }
    (void)wuji_audio_amp_power(WUJI_AMP_DOWN);       // nothing to do unless an amplifier is still on
    g->inFlight = 0;                                 // STOP does not return what was queued
    pathDown();
}

// ---- the service (sheng AudioProbe.cpp setupShared / framesNow / syncPlayback / submit(n) / startOutput / stopOutput / serve) ----
// sheng setupShared: the control page and the two rings (kernel memory the plug-in maps), the one timeline anchored now (128-bit
// ticks per frame: 1e9 * 12 << 32 overflows 64 bits on the 19.2 MHz timer), the magic last. In the run-time State, not static.
bool setupShared() {
    const IOOptionBits shared = static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    const uint32_t outBytes = kRingFrames * SHENG_AUDIO_OUT_CHANNELS * 2, inBytes = kRingFrames * SHENG_AUDIO_IN_CHANNELS * 2;
    g->control = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, 4096, 4096);
    g->outRing = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, outBytes, 4096);
    g->inRing = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, inBytes, 4096);
    if (!g->control || !g->outRing || !g->inRing) return false;
    g->ctl = static_cast<ShengAudioControl *>(g->control->getBytesNoCopy());
    g->out = static_cast<int16_t *>(g->outRing->getBytesNoCopy());
    memset(g->ctl, 0, 4096);
    memset(g->out, 0, outBytes);
    memset(g->inRing->getBytesNoCopy(), 0, inBytes);
    native_audio_sync[1] = 0x7fffffff;
    native_audio_sync[2] = -0x7fffffff;
    mach_timebase_info_data_t tb;
    clock_timebase_info(&tb);
    ShengAudioControl *c = g->ctl;
    // hide(): kept out of a vector store, whose constant the compiler would put in __TEXT,__literal16 / __literal8.
    c->rate = hide(kRate); c->out_channels = hide(SHENG_AUDIO_OUT_CHANNELS); c->in_channels = hide(SHENG_AUDIO_IN_CHANNELS);
    c->period_frames = hide(kPeriodFrames); c->ring_frames = hide(kRingFrames); c->lead_frames = hide(kLeadFrames);
    c->ticks_per_frame_q32 = (uint64_t)(((__uint128_t)1000000000ULL * tb.denom << 32) / ((uint64_t)kRate * tb.numer));
    c->out_anchor_host = mach_absolute_time();
    c->in_anchor_host = c->out_anchor_host;
    c->version = SHENG_AUDIO_VERSION;
    __atomic_store_n(&c->magic, SHENG_AUDIO_MAGIC, __ATOMIC_RELEASE);
    return true;
}

// The frame of the shared timeline that plays now.
uint64_t framesNow() {
    const uint64_t now = mach_absolute_time(), anchor = g->ctl->out_anchor_host;
    return now > anchor ? (uint64_t)(((__uint128_t)(now - anchor) << 32) / g->ctl->ticks_per_frame_q32) : 0;
}

// sheng syncPlayback: the steady distance between the next period and the play position is taken once a run (after 2 x kInFlight
// returns), published as the plug-in's lead (+ 2 periods, at least kLeadFrames, at most 24000), and the next period set back to it when
// the clocks drift 3 periods from it. wuji: counted from the end of the ladder (syncFirst), not from the run's first period: the
// ladder queues all 8 slots, and a lead taken then would be 4 periods long and resync (skip) once the queue settles at kInFlight.
void syncPlayback() {
    if (g->warm || g->done < g->syncFirst + 2 * kInFlight) return;
    const uint64_t now = framesNow();
    const int64_t lead = (int64_t)(g->next * kPeriodFrames) - (int64_t)now;
    if (g->done == g->syncFirst + 2 * kInFlight) {
        g->baseLead = lead;
        native_audio_sync[4] = (int32_t)lead;
        const int64_t want = lead + 2 * (int64_t)kPeriodFrames;
        g->ctl->lead_frames = (uint32_t)(want < (int64_t)kLeadFrames ? kLeadFrames : want > 24000 ? 24000 : want);
        return;
    }
    const int64_t drift = lead - g->baseLead;
    if (drift < native_audio_sync[1]) native_audio_sync[1] = (int32_t)drift;
    if (drift > native_audio_sync[2]) native_audio_sync[2] = (int32_t)drift;
    if (drift > kDriftLimit || drift < -kDriftLimit) {
        g->next = (uint64_t)((int64_t)now + g->baseLead + kPeriodFrames / 2) / kPeriodFrames;
        native_audio_sync[0] = native_audio_sync[0] + 1;
    }
}

// [audio-service] peak=: the largest sample magnitude of the plug-in's playback (low half; the boot tone is not counted).
void notePeak(uint32_t peak) {
    if (peak > 0x7fff) peak = 0x7fff;
    const uint32_t now = (uint32_t)native_audio_service[7];
    if (peak > (now & 0xffffu)) native_audio_service[7] = (int32_t)((now & ~0xffffu) | peak);
}

// sheng submit(n): timeline period n (frames n * kPeriodFrames on) from the ring through DSP slot n % kSlots; every frame taken is
// cleared, so a frame the plug-in did not write in time plays as silence, never as what the ring held one turn earlier (no buzz on an
// underrun); late / hole / peak bookkeeping as sheng. wuji: one aligned 32-bit store per frame into the Device slot (L | R << 16);
// zeros while warm (the ladder, the stop's tail); when baldur-audio-prot=1 (default) routed through BaldurSpeakerProtect (HPF +
// compressor + per-channel thermal RMS cap + look-ahead limiter), or halved (>> 1, -6 dB fallback) when baldur-audio-prot=0; every
// loud period dropped while warm is counted (lost). A write is waited for kWriteMs at most (the status reads may not wait longer).
bool submitRing(uint64_t n) {
    uint8_t b[WGPR_MAX_PACKET];
    const uint32_t slot = (uint32_t)(n % kSlots), bytes = periodBytes();
    volatile uint32_t *dst = reinterpret_cast<volatile uint32_t *>(g->buffer.va + slot * bytes);
    uint32_t *ring = reinterpret_cast<uint32_t *>(g->out);
    const uint32_t at = (uint32_t)((n * kPeriodFrames) & (kRingFrames - 1));
    uint32_t run = 0, longest = 0, loud = 0, peak = 0;
    for (uint32_t i = 0; i < kPeriodFrames; ++i) {
        const uint32_t f = (at + i) & (kRingFrames - 1), v = ring[f];
        ring[f] = 0;
        const int32_t l = (int16_t)(uint16_t)v, r = (int16_t)(uint16_t)(v >> 16);
        const uint32_t al = (uint32_t)(l < 0 ? -l : l), ar = (uint32_t)(r < 0 ? -r : r);
        if (al > peak) peak = al;
        if (ar > peak) peak = ar;
        run = v ? 0 : run + 1;
        if (run > longest) longest = run;
        if (v) loud++;
        if (g->warm) {
            dst[i] = 0u;
        } else if (g->protEnabled) {
            int32_t pl = l, pr = r;
            baldur_spk_prot_process_frame(&g->prot, &pl, &pr);
            dst[i] = (uint32_t)(uint16_t)(int16_t)pl | (uint32_t)(uint16_t)(int16_t)pr << 16;
        } else {
            dst[i] = (uint32_t)(uint16_t)(int16_t)(l >> 1) | (uint32_t)(uint16_t)(int16_t)(r >> 1) << 16;
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    ShengAudioControl *c = g->ctl;
    const bool asked = (__atomic_load_n(&g->want, __ATOMIC_ACQUIRE) & ShengAudioOutputRunning) != 0;
    uint64_t recent = 0;
    nanoseconds_to_absolutetime(100000000ULL, &recent);
    if (asked && mach_absolute_time() - c->out_written_host < recent && c->out_written < (n + 1) * kPeriodFrames)
        c->out_late = c->out_late + 1;   // late: the audio server runs and had not written the period yet
    else if (asked && c->out_written >= (n + 1) * kPeriodFrames && longest >= 64 && loud)
        c->out_holes = c->out_holes + 1; // a hole: a written period with 64 silent frames in a row while sound plays
    notePeak(peak);
    if (g->warm && loud) {g->runLost++; native_audio_serve[2] = native_audio_serve[2] + 1;}
    if (!send(b, wuji_ar_write(b, sizeof b, kPort, (uint32_t)n, g->dspAddr + slot * bytes, g->handle, bytes), kWriteMs)) return false;
    native_audio_stats[4] = native_audio_stats[4] + 1;
    g->runSent++;
    g->inFlight++;
    return true;
}

// One check point: the amplifiers' status while one is on (b6 rule 4; dry: the same point, counted and timed). False (and why) on a
// fault, which latches the speakers off for the boot.
bool statusCheck() {
    const uint64_t now = nowMs();
    const uint32_t gap = (uint32_t)(now - g->checkedAt);
    if (gap > (uint32_t)native_audio_serve[7]) native_audio_serve[7] = (int32_t)gap;
    g->checkedAt = now;
    native_audio_serve[6] = native_audio_serve[6] + 1;
    if (g->ampsOn && wuji_audio_amp_check()) {g->ampFault = true; g->why = WhyAmp; return false;}
    return true;
}
// Every kCheckMs a check point; false (and why) on a fault or 200 ms without a returned buffer.
bool tick() {
    if (nowMs() - g->checkedAt >= kCheckMs && !statusCheck()) return false;
    if (nowMs() - g->doneAt > kStallMs) {g->why = WhyStall; return false;}
    return true;
}

// sheng serve's inner step, polled: keeps target periods queued for up to ms (or until done() holds), the answers handled on the way
// (wuji play()'s shape). False on a fault, a stall, or a write not sent or refused.
bool pump(uint32_t ms, uint32_t target, bool (*until)() = nullptr) {
    const uint64_t end = nowMs() + ms;
    while (nowMs() < end) {
        if (until && until()) return true;
        if (!tick()) return false;
        if (g->inFlight < target) {
            if (!submitRing(g->next)) {g->why = WhyWrite; return false;}
            g->next++;
            continue;
        }
        WarAnswer a;
        if (!nextAnswer(a, 20, 2)) continue;
        if (a.opcode == WAR_OP_WRITE_DONE) {
            handleWriteDone(a);
        } else if (a.opcode == WGPR_OP_BASIC_RESULT && a.status) {
            WUJI_LOG("audio: opcode %#x refused: %#x\n", a.result_opcode, a.status);
            native_audio_stats[1] = (int32_t)a.status;
            if (a.result_opcode == WAR_OP_WRITE) {g->why = WhyWrite; return false;}
        }
    }
    return until ? until() : true;
}

// One line a run (critic b8 3: the console has the result even if a reset comes before BootLog writes its rows).
void runLine(const char *what) {
    const ShengAudioDiag *d = sheng_audio_diag();
    WUJI_LOG("audio: serve %s (%s, %s): %u ms, sent %d returned %d, lost %u, late %u holes %u, peak %d, ahead %d..%d, lead %u, "
             "resyncs %d, checks %d maxgap %d ms\n", what, g->dry ? kDry : kSpeakers, kWhy[g->why < 6 ? g->why : 0],
             (unsigned)(nowMs() - g->runAt), g->runSent, g->runDone, g->runLost, g->ctl->out_late, g->ctl->out_holes,
             native_audio_service[7] & 0xffff, d ? d->ahead_min : 0, d ? d->ahead_max : 0, g->ctl->lead_frames, native_audio_sync[0],
             native_audio_serve[6], native_audio_serve[7]);
}

// The only error path (section 3 abort, b6 rule 3): the amplifiers down first, then the graphs stop. An amplifier fault latches the
// speakers off for the boot, a DSP stall counts (kMaxStalls, then dry); either way the run ends and no start follows until the
// plug-in asks again.
void abortOutput() {
    if (!g->dry) (void)wuji_audio_amp_power(WUJI_AMP_DOWN);
    // b10 review: a latched amplifier fault (a bad status, a failed status read, one that did not come on or unmute) also drives both
    // reset pins low (wuji_audio_quiesce: one TLMM write each, no I2C), before the graph stops: the I2C DOWN above returns no result
    // and may not have reached a part whose bus just failed. With b10 the ladder runs at every system sound, not once a boot. The rest
    // of the boot is dry either way (ampFault, quiesced).
    if (!g->dry && g->ampFault) {
        wuji_audio_quiesce();
        WUJI_LOG("audio: amplifiers held in reset\n");
    }
    __atomic_store_n(&g->ampsOn, 0u, __ATOMIC_RELAXED);
    g->protStoppedAt = nowMs();
    baldur_spk_prot_stream_reset(&g->prot, 0);
    graphs(WAR_OP_GRAPH_STOP);
    g->running = g->warm = false;
    g->inFlight = 0;   // STOP does not return what was queued
    g->failedGen = g->startGen;
    __atomic_and_fetch(&g->ctl->state, ~(uint32_t)ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    native_audio_serve[5] = native_audio_serve[5] + 1;
    if (g->why == WhyStall || g->why == WhyWrite) g->stalls++;
    runLine(kAborted);
}

// sheng stopOutput, wuji order (b6 rule 3): 80 ms of zeros through the queue (sheng playTone's serve(80)), the amplifiers down, then
// the graphs stop. The path stays up (pins, PRM, graphs open, buffer mapped) while the service runs.
void stopOutput() {
    g->warm = true;
    g->why = WhyNone;
    if (!pump(80, kInFlight)) {abortOutput(); return;}
    if (!g->dry) (void)wuji_audio_amp_power(WUJI_AMP_DOWN);
    __atomic_store_n(&g->ampsOn, 0u, __ATOMIC_RELAXED);
    g->protStoppedAt = nowMs();
    baldur_spk_prot_stream_reset(&g->prot, 0);
    graphs(WAR_OP_GRAPH_STOP);
    g->running = g->warm = false;
    g->inFlight = 0;
    __atomic_and_fetch(&g->ctl->state, ~(uint32_t)ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    runLine(kStopped);
}

bool returnedFirst() {return g->done > g->first;}

// sheng startOutput with the wuji ladder (section 3, b6 rule 2): graphs PREPARE + START, the run's first period the one that plays now,
// kInFlight periods of zeros queued; zeros proven back (100 ms) -> ON (all loaded amplifiers or none) -> 60 ms of zeros with a return
// from that window -> all 8 slots queued (80 ms of zeros) -> UNMUTE (all that came on or none) -> from the next period the ring plays.
// Dry (speakers not allowed): the same steps and timing, the amplifier calls replaced by their measured durations.
bool startOutput() {
    if (g->running) return true;
    g->runAt = nowMs();
    const int32_t state = &native_battery_stats ? native_battery_stats[0] : -1, percent = state == 4 ? native_battery_stats[1] : -1;
    const bool asked = speakersAsked();
    // Neither the tone nor loadForService loaded them (the battery was under kBatteryMin then): the scripts once, here.
    if (asked && !g->loadTried && percent >= (int32_t)kBatteryMin) (void)loadAmps();
    const bool speakers = asked && g->ampsLoaded && !g->ampFault && g->stalls < kMaxStalls && !g->quiesced &&
                          percent >= (int32_t)kBatteryMin;
    g->dry = !speakers;
    g->why = WhyNone;
    g->runSent = g->runDone = 0;
    g->runLost = 0;
    native_audio_serve[0] = g->dry ? 1 : 0;
    native_audio_serve[3] = native_audio_serve[3] + 1;
    if (g->dry) native_audio_serve[4] = native_audio_serve[4] + 1;
    if (!graphs(WAR_OP_GRAPH_PREPARE) || !graphs(WAR_OP_GRAPH_START)) {
        graphs(WAR_OP_GRAPH_STOP);
        g->why = WhyGraphs;
        native_audio_serve[5] = native_audio_serve[5] + 1;
        WUJI_LOG("audio: serve start %d: graphs not started (status %d)\n", native_audio_serve[3], native_audio_stats[1]);
        return false;
    }
    // The plug-in adds each IO context's mix to the ring: nothing of the last run may stay in it.
    memset(g->out, 0, kRingFrames * kChannels * 2);
    g->next = g->done = g->first = (framesNow() + kPeriodFrames - 1) / kPeriodFrames;
    g->syncFirst = ~0ULL >> 1;
    g->ctl->out_frames = 0;
    g->inFlight = 0;
    __atomic_store_n(&g->ampsOn, 0u, __ATOMIC_RELAXED);
    g->warm = g->running = true;
    g->doneAt = g->checkedAt = nowMs();
    __atomic_or_fetch(&g->ctl->state, ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    bool ok = pump(100, kInFlight, returnedFirst);
    if (!ok && g->why == WhyNone) g->why = WhyStall;   // no zeros back within 100 ms
    if (ok) {
        (void)statusCheck();        // the point before the power-up (nothing on yet): the gap across it is ON's length
        if (g->dry) {
            IOSleep(kDryOnMs);
        } else {
            const unsigned onMask = wuji_audio_amp_power(WUJI_AMP_ON);
            __atomic_store_n(&g->ampsOn, onMask, __ATOMIC_RELAXED);
            ok = onMask && onMask == g->ampsLoaded;
        }
        ok = ok && statusCheck();   // what the power-up latched, at once
    }
    const uint64_t window = g->next;
    ok = ok && pump(60, kInFlight);
    if (ok && g->done <= window) {ok = false; g->why = WhyStall;}   // nothing of the window came back
    while (ok && g->inFlight < kSlots) {   // up to 4 writes of kWriteMs each: the check points go on meanwhile
        ok = tick();
        if (ok) ok = submitRing(g->next);
        if (ok) g->next++; else if (g->why == WhyNone) g->why = WhyWrite;
    }
    // A check point right before and right after the unmute (~22 ms an amplifier, no status read of its own): the gap across it is
    // the unmute's length, not that plus the time since the last 50 ms point (b6 rule 4; plan step 2's maxgap <= 60).
    ok = ok && statusCheck();
    if (ok) {
        if (g->dry) {
            IOSleep(kDryUnmuteMs);
            ok = statusCheck();
        } else {
            const unsigned on = g->ampsOn, unmuted = wuji_audio_amp_power(WUJI_AMP_UNMUTE);
            ok = unmuted == on && statusCheck();
        }
    }
    {
        const uint64_t now = nowMs();
        const uint64_t elapsed = (g->protStoppedAt && now >= g->protStoppedAt) ? (now - g->protStoppedAt) : 5000ULL;
        baldur_spk_prot_stream_reset(&g->prot, elapsed);
    }
    g->warm = false;
    g->syncFirst = g->next;
    native_audio_serve[1] = (int32_t)(nowMs() - g->runAt);
    WUJI_LOG("audio: serve start %d (%s): battery %d%%, amplifiers on %#x, ladder %d ms, period %llu, zeros returned %d: %s\n",
             native_audio_serve[3], g->dry ? kDry : kSpeakers, percent, g->ampsOn, native_audio_serve[1], g->first, g->runDone,
             ok ? kPlaying : kStopping);
    if (!ok) {
        if (g->why == WhyNone) {      // only an amplifier that did not come on or unmute is left: latched like a fault
            g->why = WhyLadder;
            g->ampFault = true;
        }
        abortOutput();
        return false;
    }
    return true;
}

// sheng serve(0): want re-read every turn; a start once the plug-in asks (again after a failed or aborted run only on a new request),
// the stop kKeepMs after the plug-in's (the path stays up and plays zeros meanwhile: a power-up would cut the next sound); input
// requests are serviceMic's (with wuji-mic=0 nothing captures: the plug-in's input reads silence). Running: 20 ms pumps (2 ms link
// polls, the checks every 50 ms); idle: the link every 250 ms (idleMs: more often with the sensors on), or at once on a request
// (gPending bit 2).
void serve() {
    if (g->sns) wuji_sns_serving();
    for (;;) {
        uint32_t wake = AsWake;
        (void)__atomic_compare_exchange_n(&gAsleep, &wake, (g->slave & kFatal) || g->glink.broken ? AsLost : AsOn, false, __ATOMIC_ACQ_REL,
                                          __ATOMIC_ACQUIRE);
        const uint32_t want = wanted();
        if (want & ShengAudioOutputRunning) {
            g->stopAsked = 0;
            const uint32_t gen = __atomic_load_n(&g->startGen, __ATOMIC_ACQUIRE);
            if (!g->running && gen != g->failedGen && !startOutput()) g->failedGen = gen;
        } else if (g->running && !g->stopAsked) {
            g->stopAsked = nowMs();
        } else if (g->running && (nowMs() - g->stopAsked >= kKeepMs || __atomic_load_n(&gAsleep, __ATOMIC_ACQUIRE))) {
            g->stopAsked = 0;
            stopOutput();
        }
        if (g->running) {
            if (!pump(20, kInFlight)) abortOutput();
        } else {
            (void)waitEvents(idleMs());
            service();
            serviceSns();
            serviceMic();
            serviceDp();
            WarAnswer a;
            while (pop(a)) {}
            // Nothing plays and nothing records, the graphs have said so and the amplifiers too (or they are held in reset).
            uint32_t asked = AsStop;
            if (__atomic_load_n(&gAsleep, __ATOMIC_ACQUIRE) == AsStop && !g->unstopped && !g->inFlight && (!g->mic || wuji_mic_idle()) &&
                wuji_dpaudio_idle() && (g->quiesced || !wuji_audio_amps_up()))
                (void)__atomic_compare_exchange_n(&gAsleep, &asked, AsStill, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
        }
    }
}

// sheng publishService: the classes of ShengAudioService.cpp registered with the kernel's module (as WujiWifiProbe.cpp does for
// WifiNet.cpp), then the service started on the platform.
bool publishService() {
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return false;
    native_audio_service_static_init();
    if (OSMetaClass::postModLoad(handle)) return false;
    sheng_audio_service_start();
    return true;
}

// b8e: ShengAudio published before the audio server loads the plug-in. Sheng's plug-in connects in Initialize (and the HAL creates its
// device with the latency and safety offset it reads then); sheng meets that because its DSP firmware comes from "modem:" in the kernel
// and its service is up before launchd. wuji's ADSP firmware lives on the Data volume (addon, ~58 s) and SPF is ready ~25 s after the
// audio thread starts, after audiomxd's Initialize (apfs-127: Initialize 63.96 s, publish 130.08 s, opens=0 to the end). So the shared
// page (one timeline, anchored now; lead_frames = kLeadFrames, what sheng's plug-in reads at its connect) and the service come first,
// with no hardware access; the path and serve() follow when the DSP is ready. Once per boot: a second registration would register the
// classes twice. native_audio_service[0] != 1: the service did not attach or start (sheng_audio_service_start reports only there).
bool publishEarly() {
    g->publishTried = true;
    if (!g->ctl && !setupShared()) {afail(AuServing, -12); return false;}
    __atomic_store_n(&g->published, 1u, __ATOMIC_RELEASE);   // before the publish: the plug-in may map at once
    if (!publishService() || native_audio_service[0] != 1) {
        __atomic_store_n(&g->published, 0u, __ATOMIC_RELEASE);
        afail(AuServing, -2);
        return false;
    }
    return true;
}

// The path up, then serving (published early by wuji_audio_publish; here only if that step never ran). A start the plug-in asked for
// before this (published, not serving) is still in want: serve() runs it through startOutput's whole ladder, which zeroes the ring first.
void serviceUp() {
    if (!pathUp()) {WUJI_LOG("audio: service not serving: path down (stage %d)\n", native_audio_stats[0]); return;}
    if (!__atomic_load_n(&g->published, __ATOMIC_ACQUIRE) && (g->publishTried || !publishEarly())) {
        WUJI_LOG("audio: service not published\n");
        return;
    }
    if (g->mic) {
        const WujiMicLink link = {g->buffer.va, g->dspAddr, g->handle, static_cast<int16_t *>(g->inRing->getBytesNoCopy()), g->ctl};
        wuji_mic_attach(&link);
    }
    const WujiDpAudioLink link = {g->buffer.va, g->dspAddr, g->handle};
    wuji_dpaudio_attach(&link);
    __atomic_store_n(&g->serving, 1u, __ATOMIC_RELEASE);
    __atomic_or_fetch(&g->ctl->state, ShengAudioOutputReady, __ATOMIC_ACQ_REL);
    native_audio_serve[0] = speakersAsked() ? 0 : 1;
    astage(AuServing);
    WUJI_LOG("audio: service serving (%d, %s) after %d ms, %d requests before, want %#x\n", native_audio_service[0],
             speakersAsked() ? kSpeakers : kDry, (int32_t)msSince(g->threadAt), native_audio_service[3],
             __atomic_load_n(&g->want, __ATOMIC_ACQUIRE));
    serve();
}

// b10 (wuji-f 0x1000000 without 0x400): the scripts once, before the path comes up, in the boot tone's proven order (speaker(): load,
// then pathUp); nothing is powered (LOAD leaves both amplifiers down and muted). With the battery under kBatteryMin now, startOutput
// loads them at the first start that finds it at kBatteryMin or more.
void loadForService() {
    if (!(g->flags & WUJI_F_AUDIO_SPEAKERS) || (g->flags & WUJI_F_AUDIO_TONE) || g->loadTried) return;
    const int32_t state = &native_battery_stats ? native_battery_stats[0] : -1, percent = state == 4 ? native_battery_stats[1] : -1;
    if (percent >= (int32_t)kBatteryMin) (void)loadAmps();
    else WUJI_LOG("audio: amplifiers not loaded yet: battery %d%% (state %d)\n", percent, state);
}

// For wuji_audio_quiesce: the amplifiers' reset pins (WujiAudioAmp.c wa_reset, DT reset-gpio <&tlmm 0x72 0> / <&tlmm 0x47 0>), mapped
// now so that the reboot and panic paths need no mapping.
void mapResets() {
    static const uint16_t pins[2] WA_CONST = {114, 71};
    for (unsigned i = 0; i < 2; ++i) (void)mapWindow(g->rst[i], 0x0f100000ULL + pins[i] * 0x1000ULL, 0x1000);
}

// Waits (up to 60 s) for the SOCCP thread to be past its SMEM allocations: same TCSR mutex, same owner value.
// review: WujiSoccp.cpp's stages are not monotonic: with wuji-battery=3 start() sets StStart (8) before ping (5) and startGlink (6,
// its last allocation), so "stage >= 6" let 8 through before the GLINK items were made; only 6 (StGlink) and 7 (StChannel) mean done.
// wuji-battery below 2 (the existing argument, read only) never allocates: no wait (its survey parks at stage 2 for good).
void waitSoccp() {
    if (!&wuji_soccp_stats) return;
    uint32_t battery = 2;
    (void)PE_parse_boot_argn(kBatteryArg, &battery, sizeof battery);
    if (battery < 2) return;
    for (unsigned s = 0; s < 600; ++s) {
        const int32_t st = wuji_soccp_stats[0];
        if (st == 0 || st < 0 || st == 6 || st == 7) return;
        IOSleep(100);
    }
    WUJI_LOG("audio: SOCCP thread still at stage %d: going on\n", wuji_soccp_stats[0]);
}

// The bring-up; returns only when it ends without serving (serve() never returns).
void bringUp() {
    g->threadAt = mach_absolute_time();
    const bool look = (g->flags & WUJI_F_AUDIO_LOOK) != 0;
    // Reads only until the attach: the SMEM window (WujiSoccp.cpp reads the same one at the same time without harm).
    WUJI_LOG("audio: next: SMEM %#llx + %#llx (survey: header, partitions, items; reads only)\n", kSmem, kSmemSize);
    nextPause();
    if (!mapWindow(g->smem, kSmem, kSmemSize)) {
        fail(StMapped, -12);
        return;
    }
    g->sm = {g->smem.va, (uint32_t)kSmemSize};
    stage(StMapped);
    survey();
    stage(StSurveyed);
    // No RPMh vote, no reset pulse: the reset pins read and released (apfs-111 read id 0 with them untouched), then the
    // amplifiers' bus: its pins muxed if still GPIOs, the wrapper 1 clock vote (taken back after), SE4 read once its branches report
    // on, FIFO mode (GeniI2c.c), then the id reads.
    if (look) {
        const unsigned seen = wuji_audio_amp_probe();
        astage(AuLook);
        WUJI_LOG("audio: amplifiers answering %#x\n", seen);
        return;
    }
    // review: the Data volume first, then the SOCCP thread's SMEM allocations, then the amplifiers. The draft probed the amplifiers
    // (two RPMh VRM votes) at once and checked the SOCCP stage before it: wuji_soccp_stats[0] is still 0 because the SOCCP thread
    // was created a moment earlier. The RPMh votes no longer need this wait (every voter shares Sm8850Platform/Sm8850Rpmh.c's
    // lock); our SMEM allocations still do (same TCSR mutex, same owner value as the SOCCP thread). Bounded: 600 s, then 60 s.
    const bool files = wuji_audio_files_ready(600) == 0;
    waitSoccp();
    const unsigned amps = wuji_audio_amp_probe();
    astage(AuAmps);
    WUJI_LOG("audio: amplifiers answering %#x\n", amps);
    mapResets();
    if (!(native_adsp_stats[4] & (1 << 8))) {fail(StSmp2p, -19); return;}   // no apps-ADSP partition
    if (!(g->slave & kReady) && !files) {fail(StWaited, EAGAIN); return;}
    stage(StWaited);
    if (!startSmp2p()) return;
    if (g->slave & kReady) {
        native_adsp_stats[7] = 2;
        WUJI_LOG("audio: adsp already running: attached\n");
    } else if (!startDsp()) {
        return;
    }
    stage(StReady);
    if (!startGlink()) return;
    if (!waitUntil(60000, 1, [] {return g->channel->up != 0;})) {fail(StChannel, -60); return;}
    stage(StChannel);
    if (!spfReady()) {fail(StSpf, -60); return;}
    native_audio_stats[15] = (int32_t)msSince(g->threadAt);
    stage(StSpf);
    WUJI_LOG("audio: SPF ready after %d ms\n", native_audio_stats[15]);
    speaker();
    loadForService();
    serviceUp();   // serves for good once serving
    // Without the service the link is kept alive (the DSP's messages read, SMP2P answered): every 250 ms, or at once when WujiSoccp.cpp
    // forwards one of the DSP's doorbells.
    __atomic_store_n(&g->dead, 1u, __ATOMIC_RELEASE);
    if (g->sns) wuji_sns_serving();
    for (;;) {
        (void)waitEvents(idleMs());
        service();
        serviceSns();
        WarAnswer a;
        while (pop(a)) {}
    }
}

// Every way out of the bring-up (the early returns included) leaves the service dead: a start the plug-in asks for from then on is
// refused (kIOReturnNotReady, the HAL's NotRunning), never remembered for a path that will not come.
void audioThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), kThreadName);
    bringUp();
    if (g->sns) wuji_sns_service(&g->glink, 1);   // nobody runs the link any more: the sensor thread must not wait for it
    if (!__atomic_load_n(&g->dead, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&g->dead, 1u, __ATOMIC_RELEASE);
        WUJI_LOG("audio: bring-up ended (stage %d, adsp %d): starts refused\n", native_audio_stats[0], native_adsp_stats[0]);
    }
}

State *makeState(uint32_t flags) {
    State *s = static_cast<State *>(IOMallocZero(sizeof(State)));
    if (!s) {fail(StMapped, -12); return nullptr;}
    s->flags = flags;
    s->bits = (flags & WUJI_F_AUDIO_32) ? 32 : 16;
    s->failedGen = ~0u;
    s->masterEntry = -1;
    s->protEnabled = wuji_audio_prot_enabled();
    baldur_spk_prot_init(&s->prot);
    s->mic = wuji_mic_init() != 0;
    wuji_dpaudio_init();
    __atomic_store_n(&g, s, __ATOMIC_RELEASE);
    return s;
}

int baldurAudioSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    const State *s = __atomic_load_n(&g, __ATOMIC_ACQUIRE);
    const unsigned present = wuji_audio_amp_present_mask();
    const unsigned loaded = s ? __atomic_load_n(&s->ampsLoaded, __ATOMIC_RELAXED) : 0u;
    const unsigned on = s ? __atomic_load_n(&s->ampsOn, __ATOMIC_RELAXED) : 0u;
    const unsigned bopTgt = wuji_audio_amp_bop_target_mask();
    unsigned hwValid = wuji_audio_amp_hw_valid_mask();
    const unsigned bopHw = wuji_audio_amp_bop_mask();
    const unsigned volTgt0 = wuji_audio_amp_target_vol(0);
    const unsigned volTgt1 = wuji_audio_amp_target_vol(1);
    unsigned volHw0 = wuji_audio_amp_hw_vol(0);
    unsigned volHw1 = wuji_audio_amp_hw_vol(1);
    if (wuji_audio_amp_hw_valid_mask() != hwValid) {
        hwValid = 0u;
        volHw0 = 0x3ffu;
        volHw1 = 0x3ffu;
    }
    const unsigned prot = wuji_audio_prot_enabled() ? 1u : 0u;
    const unsigned long long limHits = s ? (unsigned long long)__atomic_load_n(&s->prot.lim_hits, __ATOMIC_RELAXED) : 0ull;
    const unsigned long long rmsHits = s ? (unsigned long long)__atomic_load_n(&s->prot.rms_hits, __ATOMIC_RELAXED) : 0ull;
    const unsigned long long compHits = s ? (unsigned long long)__atomic_load_n(&s->prot.comp_hits, __ATOMIC_RELAXED) : 0ull;
    const unsigned peakIn = s ? (unsigned)__atomic_load_n(&s->prot.peak_in, __ATOMIC_RELAXED) : 0u;
    const unsigned peakOut = s ? (unsigned)__atomic_load_n(&s->prot.peak_out, __ATOMIC_RELAXED) : 0u;
    const int audioStage = (int)__atomic_load_n(&native_audio_stats[0], __ATOMIC_ACQUIRE);
    const int adspStage = (int)__atomic_load_n(&native_adsp_stats[0], __ATOMIC_ACQUIRE);
    char buf[384];
    const int n = snprintf(buf, sizeof buf, opaque(kAudioSysctlTextFmt),
                           present, loaded, on, bopTgt, bopHw, hwValid,
                           volTgt0, volTgt1, volHw0, volHw1, prot, prot ? 0u : 1u,
                           limHits, rmsHits, compHits, peakIn, peakOut,
                           audioStage, adspStage);
    const size_t len = (n < 0) ? 0u : ((size_t)n >= sizeof buf ? sizeof buf - 1u : (size_t)n);
    return SYSCTL_OUT(req, buf, len + 1u);
}

void registerAudioSysctl() {
    if (__atomic_exchange_n(&gAudioSysctlReg, 1u, __ATOMIC_ACQ_REL)) return;
    gAudioSysctlOid.oid_parent = &sysctl__kern_children;
    gAudioSysctlOid.oid_number = OID_AUTO;
    gAudioSysctlOid.oid_kind = (int)(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gAudioSysctlOid.oid_name = opaque(kAudioSysctlName);
    gAudioSysctlOid.oid_handler = baldurAudioSysctl;
    gAudioSysctlOid.oid_fmt = opaque(kAudioSysctlFmt);
    gAudioSysctlOid.oid_descr = opaque(kAudioSysctlDescr);
    gAudioSysctlOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gAudioSysctlOid);
}
}  // namespace

// The DSP's doorbells, from whoever reads the IPCC (WujiSoccp.cpp's ipccIrq, interrupt context): wake the thread, nothing else.
extern "C" void wuji_audio_ipcc_doorbell(uint32_t id) {
    if (!g || (id >> 16) != kClient) return;   // review: nothing at all while wuji-f 0x4 is clear
    native_adsp_stats[2] = native_adsp_stats[2] + 1;
    __atomic_fetch_or(&gPending, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gPending);
}

// The sensor thread (WujiSns.c, wuji-f 0x40) has a message to send: gPending bit 4.
extern "C" void wuji_audio_wake(void) {
    __atomic_fetch_or(&gPending, 4u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gPending);
}

// For WujiMic.c, on the audio thread only.
extern "C" int wuji_audio_try_send(const uint8_t *packet, uint32_t length) {
    if (!length || !g->channel->up) return -1;
    const int rc = qcom_glink_send(&g->glink, g->channel, packet, length);
    return rc == QcomGlinkOk ? 1 : rc == QcomGlinkAgain ? 0 : -1;
}
extern "C" uint64_t wuji_audio_frames(void) {return framesNow();}

// LegacyDisplayProbe.cpp's feature thread, ~52 s (before launchd runs, so before audiomxd loads the plug-in at ~64 s): ShengAudio
// published early (publishEarly). No hardware: allocations, the class registration, the service on the platform. Nothing unless wuji-f
// has WUJI_F_AUDIO; nothing in the look mode (it never serves).
extern "C" void wuji_audio_publish(void) {
    uint32_t flags = WUJI_F_AUDIO | WUJI_F_AUDIO_SPEAKERS | WUJI_F_AUDIO_32;
    (void)PE_parse_boot_argn(kBootArg, &flags, sizeof flags);
    if (!(flags & WUJI_F_AUDIO) || (flags & WUJI_F_AUDIO_LOOK) || g) return;
    if (!makeState(flags)) return;
    registerAudioSysctl();
    if (publishEarly()) WUJI_LOG("audio: service published early (%d), lead %u\n", native_audio_service[0], g->ctl->lead_frames);
}

// LegacyDisplayProbe.cpp's feature thread, last step: the bring-up thread (once). Default ON (disable via wuji-f=0).
extern "C" void wuji_audio_start(void) {
    uint32_t flags = WUJI_F_AUDIO | WUJI_F_AUDIO_SPEAKERS | WUJI_F_AUDIO_32;
    (void)PE_parse_boot_argn(kBootArg, &flags, sizeof flags);
    if (!(flags & WUJI_F_AUDIO)) return;
    if (!g && !makeState(flags)) return;
    registerAudioSysctl();
    if (g->threadStarted) return;
    g->threadStarted = true;
    thread_t thread = nullptr;
    if (kernel_thread_start(audioThread, nullptr, &thread) != KERN_SUCCESS) {
        __atomic_store_n(&g->dead, 1u, __ATOMIC_RELEASE);
        fail(StMapped, -7);
        return;
    }
    thread_deallocate(thread);
}

// ---- the service's entry points (sheng AudioProbe.cpp, verbatim apart from the State and the wake) ----
// The plug-in's record of unanswered properties (ShengAudioDiag in the control page), for the log.
extern "C" const ShengAudioDiag *sheng_audio_diag(void) {
    return g && g->ctl ? reinterpret_cast<const ShengAudioDiag *>(reinterpret_cast<const uint8_t *>(g->ctl) + SHENG_AUDIO_DIAG_OFFSET) : nullptr;
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// The external display's page and ring, made once a plug-in that knows of them asks. Without the memory there is no such device.
static IOBufferMemoryDescriptor *displayMemory(unsigned which) {
    void *have = wuji_dpaudio_memory(which, nullptr, nullptr);
    if (have) return static_cast<IOBufferMemoryDescriptor *>(have);
    const IOOptionBits shared = static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    const uint32_t bytes = which ? kRingFrames * SHENG_AUDIO_OUT_CHANNELS * 2 : 4096;
    IOBufferMemoryDescriptor *made = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, bytes, 4096);
    if (!made) return nullptr;
    memset(made->getBytesNoCopy(), 0, bytes);
    have = wuji_dpaudio_memory(which, made, made->getBytesNoCopy());
    if (have != made) made->release();   // another caller was faster
    return static_cast<IOBufferMemoryDescriptor *>(have);
}
#endif
extern "C" IOBufferMemoryDescriptor *sheng_audio_memory(uint32_t type) {
    if (!g || !__atomic_load_n(&g->published, __ATOMIC_ACQUIRE)) return nullptr;
    IOBufferMemoryDescriptor *m = type == ShengAudioMemoryControl ? g->control : type == ShengAudioMemoryOutput ? g->outRing :
                                  type == ShengAudioMemoryInput ? g->inRing : nullptr;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (type == ShengAudioMemoryDisplay || type == ShengAudioMemoryDisplayRing) m = displayMemory(type == ShengAudioMemoryDisplayRing);
#endif
    if (m) m->retain();
    return m;
}

// From the plug-in's user client (any thread): the request recorded, want updated, the audio thread woken (gPending bit 2: it may sit
// in its 250 ms idle wait). b8e: taken once published. Published but not yet serving, a start is remembered (want, startGen) and
// served when the path is up: the plug-in returns NotRunning on a refused StartIO and the HAL does not ask again by itself, so a refusal
// here would lose the device for the session (sheng never had this window: its publish and serving are a few instructions apart).
// Dead (the bring-up ended without serving): starts refused, stops taken.
extern "C" int sheng_audio_request(uint32_t selector) {
    if (!g || !__atomic_load_n(&g->published, __ATOMIC_ACQUIRE)) return -1;
    const uint64_t slot = __atomic_fetch_add(&native_audio_requests[16], 1, __ATOMIC_RELAXED) % 16;
    native_audio_requests[slot] = nowMs() << 4 | (selector & 15);
    if (__atomic_load_n(&g->dead, __ATOMIC_ACQUIRE) && (selector == ShengAudioStartOutput || selector == ShengAudioStartInput)) return -1;
    switch (selector) {
    case ShengAudioStartOutput:   // the generation first: serve() never sees the request's want with the previous generation
        __atomic_fetch_add(&g->startGen, 1u, __ATOMIC_ACQ_REL);
        __atomic_or_fetch(&g->want, ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
        break;
    case ShengAudioStopOutput: __atomic_and_fetch(&g->want, ~(uint32_t)ShengAudioOutputRunning, __ATOMIC_ACQ_REL); break;
    case ShengAudioStartInput:
        if (g->mic) {
            (void)wuji_mic_prepare();   // in the caller's thread; a failure keeps the microphone off, the input then reads silence
            __atomic_fetch_add(&g->micGen, 1u, __ATOMIC_ACQ_REL);
        }
        __atomic_or_fetch(&g->want, ShengAudioInputRunning, __ATOMIC_ACQ_REL);
        break;
    case ShengAudioStopInput: __atomic_and_fetch(&g->want, ~(uint32_t)ShengAudioInputRunning, __ATOMIC_ACQ_REL); break;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    case ShengAudioStartDisplay: return wuji_dpaudio_request(true);
    case ShengAudioStopDisplay: return wuji_dpaudio_request(false);
#endif
    default: return -1;
    }
    __atomic_fetch_or(&gPending, 2u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gPending);
    return 0;
}

// Section 4 rule 7 / critic b8 7: the orderly reboot paths (patch 0069: the held reboot, wuji-autoreset's reset) and the panic path
// call this. Both amplifiers' reset pins driven low, one TLMM write each through the windows mapped at start: no lock, no mapping, no
// I2C (an I2C transfer may be in flight on the audio thread), bounded, fine in panic context. A pin only if it is still a GPIO output
// (WujiAudioAmp.c releases only those). Afterwards starts run dry. A watchdog bite after a hang runs no software at all; after a panic
// the ADSP keeps running and its shared-memory endpoint plays zeros (the amplifiers are in reset) until the watchdog resets the board.
extern "C" void wuji_audio_quiesce(void) {
    State *s = __atomic_load_n(&g, __ATOMIC_ACQUIRE);
    if (!s) {
        wuji_audio_amp_invalidate_hw();
        return;
    }
    __atomic_store_n(&s->quiesced, 1u, __ATOMIC_RELEASE);
    // One caller at a time: a nested panic raised inside this (or a second CPU's reboot) does not enter again; the pins are low or
    // about to be.
    if (__atomic_exchange_n(&s->quiescing, 1u, __ATOMIC_ACQUIRE)) return;
    for (unsigned i = 0; i < 2; ++i) {
        volatile uint8_t *va = s->rst[i].va;
        if (!va) continue;
        const uint32_t ctl = *reinterpret_cast<volatile uint32_t *>(va);
        if (((ctl >> 2) & 0xfu) == 0 && (ctl & 0x200u)) {
            *reinterpret_cast<volatile uint32_t *>(va + 4) = 0;
            __asm__ volatile("dsb sy" ::: "memory");
        }
    }
    wuji_audio_amp_invalidate_hw();
    __atomic_store_n(&s->quiescing, 0u, __ATOMIC_RELEASE);
}

// ---- the whole machine's sleep (WujiSleep.cpp) ----
// A program plays or records, a test of the microphone is on, or the sound is still on its way up.
extern "C" bool wuji_audio_busy(void) {
    if (!g || __atomic_load_n(&g->dead, __ATOMIC_ACQUIRE)) return false;
    return !__atomic_load_n(&g->serving, __ATOMIC_ACQUIRE) || (g->mic && !wuji_mic_idle()) || !wuji_dpaudio_idle() ||
           (__atomic_load_n(&g->want, __ATOMIC_ACQUIRE) & (ShengAudioOutputRunning | ShengAudioInputRunning));
}
// For kern.wuji_cell (WujiMpss.c).
extern "C" int wuji_audio_settled(void) {
    uint32_t flags = WUJI_F_AUDIO | WUJI_F_AUDIO_SPEAKERS | WUJI_F_AUDIO_32;
    (void)PE_parse_boot_argn(kBootArg, &flags, sizeof flags);
    if (!g) return !(flags & WUJI_F_AUDIO);
    return __atomic_load_n(&g->dead, __ATOMIC_ACQUIRE) || __atomic_load_n(&g->serving, __ATOMIC_ACQUIRE);
}
extern "C" bool wuji_audio_still(void) {return __atomic_load_n(&gAsleep, __ATOMIC_ACQUIRE) == AsStill;}
extern "C" int wuji_audio_asleep(void) {
    const uint32_t s = __atomic_load_n(&gAsleep, __ATOMIC_ACQUIRE);
    return s == AsStop || s == AsStill;
}
// 1 the audio thread goes on and the DSP is there, 0 not yet, -1 lost.
extern "C" int wuji_audio_woke(void) {
    const uint32_t s = __atomic_load_n(&gAsleep, __ATOMIC_ACQUIRE);
    return !g || __atomic_load_n(&g->dead, __ATOMIC_ACQUIRE) || s == AsLost ? -1 : s == AsOn;
}
// The amplifiers off and the graphs stopped at once instead of 5 s after the last sound, in the audio thread's own words. 0; ENOTSUP: no
// sound on this image; ENXIO: it did not come up; ETIMEDOUT. The DSP stays on.
extern "C" int wuji_audio_sleep(uint32_t limit) {
    if (!g) return ENOTSUP;
    if (__atomic_load_n(&g->dead, __ATOMIC_ACQUIRE) || !__atomic_load_n(&g->serving, __ATOMIC_ACQUIRE)) return ENXIO;
    __atomic_store_n(&gAsleep, AsStop, __ATOMIC_RELEASE);
    for (const uint64_t until = nowMs() + limit; !wuji_audio_still();) {
        if (nowMs() >= until) return ETIMEDOUT;
        if (__atomic_load_n(&g->dead, __ATOMIC_ACQUIRE)) return EIO;
        wuji_audio_wake();
        IOSleep(20);
    }
    return 0;
}
extern "C" void wuji_audio_resume(void) {
    if (!wuji_audio_asleep()) return;
    __atomic_store_n(&gAsleep, AsWake, __ATOMIC_RELEASE);
    // A recording asked for meanwhile found its supplies refused (wuji_mic_prepare).
    if (g->mic && (__atomic_load_n(&g->want, __ATOMIC_ACQUIRE) & ShengAudioInputRunning)) (void)wuji_mic_prepare();
    wuji_audio_wake();
}
