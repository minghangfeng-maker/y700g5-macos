// SPDX-License-Identifier: BSD-2-Clause-Patent
// What WujiPmicGlink.cpp decides, without the kernel: the messages of the USB-C owner (UCSI) and of the DisplayPort owner (altmode) on the
// SOCCP's PMIC GLINK channel, one round of UCSI commands, and which registers the census may read. Hosted: work/t115d/host.
// Wire formats and CCI bits: UniXNU-pandora's opd2515 board (Opd2515UsbProto.h, from ucsi_qti_glink.ko and altmode-glink.ko); commands and
// status words: Linux drivers/usb/typec/ucsi/ucsi.h.
#ifndef WUJI_PMIC_GLINK_CORE_H
#define WUJI_PMIC_GLINK_CORE_H
#include <stdint.h>
#include <string.h>

namespace pmic {
constexpr uint32_t kOwnerUcsi = 0x800b, kOwnerDp = 0x800c;   // 0x800a is the battery's
constexpr uint32_t kRequest = 1, kNotice = 2;                // also what an answer to a request has
constexpr uint32_t kHeader = 12, kLargest = 544;
inline uint32_t get32(const uint8_t *p) {uint32_t v; memcpy(&v, p, 4); return v;}
inline void put32(uint8_t *p, uint32_t v) {memcpy(p, &v, 4);}
inline uint32_t header(uint8_t *out, uint32_t owner, uint32_t opcode) {
    put32(out, owner); put32(out + 4, kRequest); put32(out + 8, opcode);
    return kHeader;
}

// ---- UCSI ----
constexpr uint32_t kRead = 0x11, kWrite = 0x12, kNotify = 0x13;
constexpr uint32_t kCciUnsupported = 1u << 25, kCciCancelled = 1u << 26, kCciReset = 1u << 27, kCciBusy = 1u << 28, kCciAck = 1u << 29,
                   kCciError = 1u << 30, kCciDone = 1u << 31, kCciFlags = 0x7fu << 25;
inline unsigned cciChange(uint32_t cci) {return cci >> 1 & 0x7f;}
inline unsigned cciLength(uint32_t cci) {return cci >> 8 & 0xff;}
// Ports as bits: 1, 2. A connector that is neither could be either; and a PPM that has reset itself knows nothing of both.
inline unsigned ucsiPorts(unsigned connector) {return connector == 1 || connector == 2 ? connector : 3;}
inline unsigned cciPorts(uint32_t cci) {return cci & kCciReset ? 3 : cciChange(cci) ? ucsiPorts(cciChange(cci)) : 0;}
// As Android asks this tablet's for (its driver's own log): a command's end and an error first, everything once the ports have been read, with bit 16
// too. PPM_RESET is for kern.wuji_typec=3 alone (Ucsi::reset), with what Android sends after it.
constexpr uint64_t kAckCommand = 0x04 | 1ull << 17, kAckChange = 1ull << 16, kNotices = 0x05, kNoticesFirst = kNotices | 0x8001ull << 16,
                   kNoticesAll = kNotices | 0x1dbe7ull << 16, kGetCapability = 0x06, kGetPdos = 0x10, kGetStatus = 0x12, kPpmReset = 0x01, kGetConnector = 0x07;
constexpr uint32_t kHasAltModes = 1u << 2, kHasPdos = 1u << 4, kHasExternalSupply = 1u << 6, kHasPdReset = 1u << 7;   // of the capabilities
constexpr unsigned kPorts = 2;
// The versions whose layout is known, and the bytes of the buffer that goes with each.
inline uint32_t ucsiBytes(uint16_t version) {
    return version == 0x0100 || version == 0x0110 || version == 0x0120 ? 48 : version == 0x0200 || version == 0x0210 ? 528 : 0;
}
// Linux ucsi_get_supported_notifications. How the port is fed (bit 2) and how the battery charges (bit 9) are news to nobody here, but without them, and so
// with the same asked for twice, this tablet's PPM said of a port with the computer in it that it was empty, from the next status on (boots 89 to 94;
// not on boot 82, nor under Android). Asked for everything it soon tells of port 1, whose changes since power-on nobody has acknowledged: the round
// after that does, and then it is quiet. It would tell of those two anew each time, so this is asked for once (ucsiStart).
inline uint64_t ucsiNotices(uint32_t has) {
    return kNoticesAll & ~((has & kHasAltModes ? 0 : 1ull << 24) | (has & kHasPdos ? 0 : 1ull << 21 | 1ull << 22) |
                           (has & kHasExternalSupply ? 0 : 1ull << 17) | (has & kHasPdReset ? 0 : 1ull << 23));
}
// How a round ended; WujiPmicGlink.cpp has the words for the log.
enum Why : uint8_t {WhyRunning, WhyGood, WhyTimeout, WhyDown, WhyUnsent, WhyReturned, WhyError, WhyUnsupported,
                    WhyCancelled, WhyReset, WhyLength, WhyPorts, WhyLeft, WhyFlags, WhyLost, WhyChange, WhyCount};
// From StepMore on: what the capabilities allow besides. Both ports have been read then, and how it goes changes nothing for them.
enum Step : uint8_t {StepNone, StepLook, StepFirst, StepLeftAck, StepEnable, StepEnableAck, StepCap, StepCapAck, StepStatus, StepStatusAck,
                     StepMore, StepMoreAck, StepPdos, StepPdosAck, StepReset, StepConn, StepConnAck};   // the last three: Ucsi::reset; the log has the numbers
enum Reset : uint8_t {ResetNo, ResetAsked, ResetSent, ResetFound};   // Found: it was reset already, and nobody has told it anything since
struct UcsiPort {uint32_t status, rdo, pdo[4]; uint8_t pdos; bool read;};
struct Ucsi {
    Step step;
    Why why, more;                // the ports, and what came after them (WhyRunning: did not come to that)
    bool full, brief, poll, looked;   // brief: see ucsiStart; poll: ask for the buffer again before long; looked: what is below is of a look
    Reset reset;
    uint8_t ports, port, changed; // connectors the PPM has; the one being asked, from 1; those that may have changed since they were asked for
    uint16_t version;
    uint32_t bytes, has;          // of the PPM's buffer, 0 before the first good look; capability bits
    uint32_t cci, returned, message[4];   // the last look, also one that is refused
    uint32_t left;                // the flags of the old completion the round began with
    UcsiPort at[kPorts];
};

// known: of a full round that was good on this connection. Then the PPM has been told what to tell, and what it can do is known: only the ports are
// asked for, as Linux does.
inline uint32_t ucsiStart(Ucsi &u, bool full, const Ucsi *known, uint8_t *out, bool reset = false) {
    const Ucsi was = known ? *known : Ucsi{};
    memset(&u, 0, sizeof u);
    u.full = full;
    u.reset = reset ? ResetAsked : ResetNo;
    if ((u.brief = known != nullptr)) {u.ports = was.ports; u.has = was.has; u.version = was.version; u.bytes = was.bytes;}
    u.step = full ? StepFirst : StepLook;
    return header(out, kOwnerUcsi, kRead);
}
inline bool ucsiRunning(const Ucsi &u) {return u.step != StepNone && u.why == WhyRunning;}
inline void ucsiEnd(Ucsi &u, Why why) {
    if (!ucsiRunning(u)) return;
    u.poll = false;
    // A PPM that has reset itself, or messages that got lost, take the ports with them at any time.
    // After our own reset the notifications are off until StepMoreAck, and nobody would hear of a plug: that is not good.
    const bool more = (u.step == StepMore || u.step == StepMoreAck) && (!u.reset || why == WhyGood);
    const bool after = (more || u.step == StepPdos || u.step == StepPdosAck) && why != WhyReset && why != WhyDown && why != WhyLost;
    if (after) u.more = why;
    u.why = after ? WhyGood : why;
}
inline uint32_t ucsiIssue(Ucsi &u, Step step, uint64_t control, uint8_t *out) {
    const uint32_t total = kHeader + u.bytes + 4;
    memset(out, 0, total);
    header(out, kOwnerUcsi, kWrite);
    put32(out + kHeader + 8, (uint32_t)control);
    put32(out + kHeader + 12, (uint32_t)(control >> 32));
    u.step = step; u.poll = false;
    return total;
}
inline uint32_t ucsiStatus(Ucsi &u, unsigned port, uint8_t *out) {
    u.port = (uint8_t)port;
    u.changed &= (uint8_t)~ucsiPorts(port);   // from here on: what the answer says may be from before a change that comes before the answer
    return ucsiIssue(u, StepStatus, kGetStatus | (uint64_t)port << 16, out);
}
// The next port's status; after a reset what the connector can do comes first, as with Android.
inline uint32_t ucsiPort(Ucsi &u, unsigned port, uint8_t *out) {
    if (!u.reset) return ucsiStatus(u, port, out);
    u.port = (uint8_t)port;
    return ucsiIssue(u, StepConn, kGetConnector | (uint64_t)port << 16, out);
}
// The next port with a PD contract, for the other side's PDOs: what a source offers us, or what a sink takes from us.
inline uint32_t ucsiPdos(Ucsi &u, unsigned after, uint8_t *out) {
    for (unsigned p = after + 1; (u.has & kHasPdos) && p <= kPorts; ++p) {
        const uint32_t s = u.at[p - 1].status;
        if (!u.at[p - 1].read || !(s >> 19 & 1) || (s >> 16 & 7) != 3) continue;
        u.port = (uint8_t)p;
        return ucsiIssue(u, StepPdos, kGetPdos | (uint64_t)p << 16 | 1ull << 23 | 3ull << 32 | (s >> 20 & 1 ? 0 : 1ull << 34), out);
    }
    ucsiEnd(u, WhyGood);
    return 0;
}
inline uint32_t ucsiFirst(Ucsi &u, uint8_t *out) {
    // A change that is still to be told of: something was plugged or pulled, and what the caller knew of the ports is old. A reset found counts as one in `changed`.
    if (u.reset && (cciChange(u.cci) || (u.changed && !(u.cci & kCciReset)))) {ucsiEnd(u, WhyChange); return 0;}
    if (u.reset) u.reset = u.cci & kCciReset ? ResetFound : ResetSent;
    if (u.reset == ResetSent) return ucsiIssue(u, StepReset, kPpmReset, out);
    return u.brief ? ucsiStatus(u, 1, out) : ucsiIssue(u, StepEnable, kNoticesFirst, out);
}
// One look at the PPM's buffer in a full round: what to send next (0: nothing now). Every command is acknowledged before the next one, and
// the completion it waits for is never the one of the step before, so what the PPM has not replaced yet is not taken for an answer. Two
// completions at once, or one with an error, are none, and BUSY and a reset come alone (UCSI 1.2, CCI).
inline uint32_t ucsiAdvance(Ucsi &u, uint8_t *out) {
    const uint32_t cci = u.cci, flags = cci & kCciFlags;
    u.poll = true;
    if (flags == kCciBusy) return 0;
    if ((flags & kCciReset) && u.step != StepFirst && u.step != StepLeftAck && u.step != StepReset && u.step != StepEnable) {ucsiEnd(u, WhyReset); return 0;}
    if (u.step == StepFirst) {
        // An old completion would be taken for ours, so it is acknowledged first: a round that broke off leaves one, and every later one would
        // find it there. Old acknowledgements and resets are never taken for ours.
        if (flags & kCciBusy) {ucsiEnd(u, WhyFlags); return 0;}   // with anything else
        if (flags & kCciReset) u.brief = false;   // of long ago or not: it has forgotten what it was told
        u.left = flags & ~(kCciAck | kCciReset);
        return u.left ? ucsiIssue(u, StepLeftAck, kAckCommand, out) : ucsiFirst(u, out);
    }
    if (u.step == StepLeftAck) {
        if (flags & u.left) return 0;   // not replaced yet
        if (flags != kCciAck) {ucsiEnd(u, WhyLeft); return 0;}
        return ucsiFirst(u, out);
    }
    const bool ack = u.step == StepEnableAck || u.step == StepCapAck || u.step == StepStatusAck || u.step == StepMoreAck || u.step == StepPdosAck ||
                     u.step == StepConnAck;
    const uint32_t wanted = ack ? kCciAck : u.step == StepReset ? kCciReset : kCciDone;
    if (flags != wanted) {
        // Not replaced yet: a command still finds the acknowledgement before it, the first one also the reset of long ago; an
        // acknowledgement still finds the completion it is for.
        if (!(flags & ~(ack ? kCciDone : u.step == StepEnable ? kCciAck | kCciReset : kCciAck))) return 0;
        ucsiEnd(u, flags & kCciError ? WhyError : flags & kCciUnsupported ? WhyUnsupported : flags & kCciCancelled ? WhyCancelled : WhyFlags);
        return 0;
    }
    // UCSI 1.2: 16 bytes of capabilities, 2 of a connector's (4 since), 9 of a status (more since), 4 of each PDO, none of anything else; MESSAGE_IN has
    // 16 in 1.x.
    const unsigned length = cciLength(cci);
    if (u.step == StepCap ? length != 16 : u.step == StepStatus ? length < 9 || (u.bytes == 48 && length > 16) :
        u.step == StepPdos ? length > 16 || length % 4 : u.step == StepConn ? length < 2 || length > 4 : length != 0) {ucsiEnd(u, WhyLength); return 0;}
    UcsiPort *at = u.port ? &u.at[u.port - 1] : nullptr;
    switch (u.step) {
    case StepReset: return ucsiIssue(u, StepEnable, kNoticesFirst, out);
    case StepEnable: return ucsiIssue(u, StepEnableAck, kAckCommand, out);
    case StepEnableAck: return ucsiIssue(u, StepCap, kGetCapability, out);
    case StepCap:
        u.ports = (uint8_t)(u.message[1] & 0x7f);
        u.has = u.message[1] >> 8 & 0xffff;
        if (!u.ports) {ucsiEnd(u, WhyPorts); return 0;}
        return ucsiIssue(u, StepCapAck, kAckCommand, out);
    case StepCapAck: return ucsiPort(u, 1, out);
    case StepConn: return ucsiIssue(u, StepConnAck, kAckCommand, out);
    case StepConnAck: return ucsiStatus(u, u.port, out);
    case StepStatus:
        *at = UcsiPort{u.message[0], u.message[1], {}, 0, true};
        // Only a change the CCI tells of is acknowledged, as Linux does, and only as its own port's: with another port there it is not said whose
        // it would be, and that waits for the next round.
        return ucsiIssue(u, StepStatusAck, kAckCommand | (cciChange(cci) == u.port ? kAckChange : 0), out);
    case StepStatusAck:
        if (u.port < kPorts && u.port < u.ports) return ucsiPort(u, u.port + 1u, out);
        return u.brief ? ucsiPdos(u, 0, out) : ucsiIssue(u, StepMore, ucsiNotices(u.has), out);
    case StepMore: return ucsiIssue(u, StepMoreAck, kAckCommand, out);
    case StepMoreAck: return ucsiPdos(u, 0, out);
    case StepPdos:
        at->pdos = (uint8_t)(length / 4);
        for (unsigned i = 0; i < at->pdos; ++i) at->pdo[i] = u.message[i];
        return ucsiIssue(u, StepPdosAck, kAckCommand, out);
    default: return ucsiPdos(u, u.port, out);   // StepPdosAck
    }
}
// Whether this can be the answer to the request that is out: nothing else in it says what it answers. A read's version is one that is known,
// with its length, and the round's from the first good look on; before that, the last one is kept for the log.
inline bool ucsiFits(Ucsi &u, uint32_t due, const uint8_t *m, uint32_t length) {
    if (get32(m + 4) != kRequest || get32(m + 8) != due) return false;
    if (due == kWrite) return length == 16;
    if (length != 64 && length != 544) return false;
    const uint16_t version = (uint16_t)get32(m + kHeader);
    if (!u.bytes) u.version = version;
    return version == u.version && ucsiBytes(version) == length - 16;
}
// The answer to the request that is out (ucsiFits). Returns the bytes to send.
inline uint32_t ucsiAnswer(Ucsi &u, const uint8_t *m, uint32_t length, uint8_t *out) {
    if (!ucsiRunning(u)) return 0;
    if (get32(m + 8) == kWrite) {
        if ((u.returned = get32(m + 12))) {ucsiEnd(u, WhyReturned); return 0;}
        if (u.step == StepReset) {u.poll = true; return 0;}   // it takes its time (Linux: 20 ms before the first look)
        return header(out, kOwnerUcsi, kRead);
    }
    u.returned = get32(m + length - 4);
    u.cci = get32(m + kHeader + 4);
    memcpy(u.message, m + kHeader + 16, sizeof u.message);
    u.looked = true;
    if (u.returned) {ucsiEnd(u, u.cci & kCciReset ? WhyReset : WhyReturned); return 0;}
    u.bytes = length - 16;
    if (!u.full) {ucsiEnd(u, WhyGood); return 0;}
    return ucsiAdvance(u, out);
}

// ---- DisplayPort (altmode-glink) ----
constexpr uint32_t kDpCommand = 0x15, kDpNotice = 0x16, kPanEnable = 0x10, kPanAck = 0x11, kPanBytes = 24, kSvidDp = 0xff01;
inline uint32_t panCommand(uint8_t *out, uint32_t command, uint8_t port) {
    memset(out, 0, kPanBytes);
    header(out, kOwnerDp, kDpCommand);
    put32(out + 12, command);
    out[16] = port;
    return kPanBytes;
}
struct Pan {uint16_t svid; uint8_t port, orientation, mux, state;};   // state: pins in bits 5:0 (1 to 6: A to F), 6 HPD, 7 HPD interrupt
// A notice that is owed an ACK.
inline bool panParse(const uint8_t *m, uint32_t length, Pan &p) {
    if (length != 32 || get32(m + 4) != kNotice || (get32(m + 8) & 0xff) != kDpNotice || m[12] > 3) return false;
    p = {(uint16_t)(get32(m + 8) >> 16), m[12], m[13], m[14], m[20]};
    return true;
}
inline uint8_t panLanes(unsigned pins) {return !pins ? 0 : pins == 3 || pins == 5 ? 4 : 2;}   // C and E
// Whether port 0, whose lanes alone reach the DP controller, has a display: only when everything about it fits together. mux as in Linux: 0
// nothing is connected, whatever else is still in the notice, 2 four lanes, 3 two and USB.
inline bool panDisplay(const Pan &p) {
    const unsigned pins = p.state & 0x3f;
    return p.svid == kSvidDp && pins >= 1 && pins <= 6 && p.orientation <= 1 && p.mux == (panLanes(pins) == 4 ? 2 : 3);
}

// ---- the register census ----
// Three parts, each asked for by itself. PartUp: what is always there to be read. The others only behind clocks that PartUp's registers
// show, read again right before; a part ends at the first region that cannot be shown to be safe.
enum Reg : uint8_t {Gpio30, Gpio30Io, Gpio60, Gpio60Io, UsbRef, PhyGdsc, PhyCfg, UsbCore, UsbIface, UsbAggr, UsbUtmi, UsbSleep, UsbBcr,
                    UsbGdsc, UsbCfg, UsbAux, UsbAuxCom, UsbPipe, UsbAuxRcg, DispAhb,
                    MdssGdsc, MdssCfg, MdpClk, MdpRcg, MdpSource, LinkClk, LinkIntf, PixelClk, DpAux, DispccAhb, Dwc3Id, Dwc3Version, Regs};
#define PMIC_CONST __attribute__((section("__DATA_CONST,__const")))
static const uint32_t kRegAt[Regs] PMIC_CONST = {
    0x0f11e000, 0x0f11e004, 0x0f13c000, 0x0f13c004, 0x01fd504c, 0x00150018, 0x0015001c, 0x00139018, 0x00139090, 0x00139094, 0x0013902c,
    0x00139028, 0x00139000, 0x00139004, 0x00139008, 0x00139068, 0x0013906c, 0x00139070, 0x00139078, 0x00127004,
    0x09bab000, 0x09bab004, 0x09baa010, 0x09baa164, 0x09baa168, 0x09baa05c, 0x09baa064, 0x09baa06c, 0x09baa074, 0x09baa0c4,
    0x0a60c120, 0x0a60c1a0};
enum Part : uint8_t {PartUp, PartDisplay, PartUsb, Parts};
enum Region : uint8_t {RegionGpio30, RegionGpio60, RegionTcsr, RegionPhy, RegionUsb, RegionDisp, RegionMdss, RegionDispcc, RegionDwc3, Regions};
static const uint8_t kRegion[Regions][3] PMIC_CONST = {{PartUp, Gpio30, Gpio30Io}, {PartUp, Gpio60, Gpio60Io}, {PartUp, UsbRef, UsbRef},
    {PartUp, PhyGdsc, PhyCfg}, {PartUp, UsbCore, UsbAuxRcg}, {PartUp, DispAhb, DispAhb}, {PartDisplay, MdssGdsc, MdssCfg},
    {PartDisplay, MdpClk, DispccAhb}, {PartUsb, Dwc3Id, Dwc3Version}};   // one page each
// How a part ended; BlockNone: not asked for. BlockGuard: whatever was read, the guard over it could not be taken back.
enum Block : uint8_t {BlockNone, BlockDone, BlockGuard, BlockLog, BlockMap, BlockPermit, BlockDomain, BlockConflict, BlockFalling, BlockClock, BlockHeld,
                      BlockId, Blocks};
struct Census {uint32_t got; uint32_t value[Regs];   // of the last part asked for
               Block part[Parts]; uint8_t region[Parts], clock[Parts];};   // where it ended; the clock of BlockClock
struct CensusAccess {
    bool (*say)(void *, unsigned region);          // which one is next, on the disk; false: it is not there
    bool (*map)(void *, uint32_t page);            // stays until the part is over
    bool (*enter)(void *, Part);                   // nobody stops what the part needs from here on
    uint32_t (*read)(void *, uint32_t at);
    void (*leave)(void *, Part);
    void *context;
};
inline bool clockRuns(uint32_t cbcr) {return cbcr && cbcr != ~0u && !(cbcr >> 31);}
// Linux gdsc.c POLL_CFG_GDSCR: bit 16 of the word after the GDSCR counts; the GDSCR's own bit 31 only has to agree.
inline Block domain(uint32_t gdscr, uint32_t cfg) {
    if (gdscr == ~0u || cfg == ~0u || (gdscr >> 31) != (cfg >> 16 & 1)) return BlockConflict;
    return cfg >> 16 & 1 ? BlockNone : BlockDomain;
}
inline uint32_t censusRead(Census &c, const CensusAccess &a, unsigned r) {
    c.got |= 1u << r;
    return c.value[r] = a.read(a.context, kRegAt[r]);
}
inline Block censusClock(Census &c, const CensusAccess &a, Part part, unsigned r) {
    c.clock[part] = (uint8_t)r;
    return clockRuns(censusRead(c, a, r)) ? BlockNone : BlockClock;
}
// Whether a region may be read, by what is upstream of it at this moment; with the permit, or the moment means nothing.
inline Block censusUpstream(Census &c, const CensusAccess &a, unsigned region) {
    if (region == RegionMdss || region == RegionDispcc)
        if (Block b = censusClock(c, a, PartDisplay, DispAhb)) return b;
    if (region == RegionDispcc) {
        const uint32_t gdscr = censusRead(c, a, MdssGdsc);
        return domain(gdscr, censusRead(c, a, MdssCfg));
    }
    if (region != RegionDwc3) return BlockNone;
    for (unsigned r = UsbCore; r <= UsbSleep; ++r) if (Block b = censusClock(c, a, PartUsb, r)) return b;
    if (censusRead(c, a, UsbBcr) & 1) return BlockHeld;
    const uint32_t gdscr = censusRead(c, a, UsbGdsc);
    if (Block b = domain(gdscr, censusRead(c, a, UsbCfg))) return b;
    return gdscr & 3 ? BlockFalling : BlockNone;   // SW_COLLAPSE, HW_CONTROL: on, but not for sure at the next read (WujiUsbCdc.c, powered)
}
inline Block censusRegion(Census &c, const CensusAccess &a, unsigned region) {
    const uint8_t *r = kRegion[region];
    const Part part = (Part)r[0];
    // Everything that takes time first: the line on the disk, the pages of the region and of what is upstream of it.
    if (!a.say(a.context, region)) return BlockLog;
    const uint8_t pages[] = {r[1], (uint8_t)(part == PartDisplay ? DispAhb : part == PartUsb ? UsbCore : r[1]), (uint8_t)(part == PartDisplay ? MdssGdsc : r[1])};
    for (uint8_t page : pages) if (!a.map(a.context, kRegAt[page] & ~0xfffu)) return BlockMap;
    if (!a.enter(a.context, part)) return BlockPermit;
    Block b = censusUpstream(c, a, region);
    for (unsigned i = r[1]; !b && i <= r[2]; ++i) if (censusRead(c, a, i) >> 16 != 0x3331 && i == Dwc3Id) b = BlockId;   // DWC_usb31
    a.leave(a.context, part);
    return b;
}
inline Block census(Census &c, Part part, const CensusAccess &a) {
    Block b = BlockDone;
    c.got = 0;
    memset(c.value, 0, sizeof c.value);
    for (unsigned i = 0; b == BlockDone && i < Regions; ++i) if (kRegion[i][0] == part) {
        c.region[part] = (uint8_t)i;
        if (Block stop = censusRegion(c, a, i)) b = stop;
    }
    return c.part[part] = b;
}
}  // namespace pmic
#endif
