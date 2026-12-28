// SPDX-License-Identifier: BSD-2-Clause-Patent
// Standard HID 1.11 Absolute Pointer + Left/Right Button + Wheel + AC Pan descriptor,
// display rotation mapping (M4.5-CONTRACT.md §1.4), and desktop gesture state machine.
#pragma once
#include <stdint.h>

namespace baldurtouch {

// Vendor 0x1af4 / Product 0x5054 so IOHIDEventDriver claims the pointer directly.
constexpr uint32_t kVendorId = 0x1af4u;
constexpr uint32_t kProductId = 0x5054u;
constexpr uint32_t kLocationId = 0x42445400u;

constexpr int32_t kPanelWidth = 1904;
constexpr int32_t kPanelHeight = 3040;
constexpr int32_t kHidLogicalMax = 32767;

constexpr uint8_t kReportId = 1u;
constexpr unsigned kPointerBytes = 8u;
constexpr uint8_t kBtnLeft = 1u << 0;
constexpr uint8_t kBtnRight = 1u << 1;

// HID 1.11 Absolute Pointer + Left/Right Buttons + Vertical Wheel + Horizontal AC Pan:
//   byte 0: Report ID (1)
//   byte 1: Buttons (bit 0 = Left, bit 1 = Right, bits 2..7 = padding)
//   byte 2..3: X (LE16, 0..32767, Absolute)
//   byte 4..5: Y (LE16, 0..32767, Absolute)
//   byte 6: Wheel (-127..127, Relative)
//   byte 7: AC Pan (-127..127, Relative)
constexpr uint8_t kTouchDescriptorBytes[] = {
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x02,        // Usage (Mouse)
    0xa1, 0x01,        // Collection (Application)
    0x85, kReportId,   //   Report ID (1)
    0x09, 0x01,        //   Usage (Pointer)
    0xa1, 0x00,        //   Collection (Physical)
    0x05, 0x09,        //     Usage Page (Button)
    0x19, 0x01,        //     Usage Minimum (1)
    0x29, 0x02,        //     Usage Maximum (2)
    0x15, 0x00,        //     Logical Minimum (0)
    0x25, 0x01,        //     Logical Maximum (1)
    0x95, 0x02,        //     Report Count (2)
    0x75, 0x01,        //     Report Size (1)
    0x81, 0x02,        //     Input (Data, Variable, Absolute)
    0x95, 0x01,        //     Report Count (1)
    0x75, 0x06,        //     Report Size (6)
    0x81, 0x03,        //     Input (Constant, Variable, Absolute)
    0x05, 0x01,        //     Usage Page (Generic Desktop)
    0x09, 0x30,        //     Usage (X)
    0x09, 0x31,        //     Usage (Y)
    0x15, 0x00,        //     Logical Minimum (0)
    0x26, 0xff, 0x7f,  //     Logical Maximum (32767)
    0x75, 0x10,        //     Report Size (16)
    0x95, 0x02,        //     Report Count (2)
    0x81, 0x02,        //     Input (Data, Variable, Absolute)
    0x09, 0x38,        //     Usage (Wheel)
    0x15, 0x81,        //     Logical Minimum (-127)
    0x25, 0x7f,        //     Logical Maximum (127)
    0x75, 0x08,        //     Report Size (8)
    0x95, 0x01,        //     Report Count (1)
    0x81, 0x06,        //     Input (Data, Variable, Relative)
    0x05, 0x0c,        //     Usage Page (Consumer)
    0x0a, 0x38, 0x02,  //     Usage (AC Pan)
    0x15, 0x81,        //     Logical Minimum (-127)
    0x25, 0x7f,        //     Logical Maximum (127)
    0x75, 0x08,        //     Report Size (8)
    0x95, 0x01,        //     Report Count (1)
    0x81, 0x06,        //     Input (Data, Variable, Relative)
    0xc0,              //   End Collection (Physical)
    0xc0               // End Collection (Application)
};

struct TouchDescriptor {
    const uint8_t *bytes;
    unsigned length;
};

constexpr TouchDescriptor kTouchDescriptor = {
    kTouchDescriptorBytes,
    static_cast<unsigned>(sizeof(kTouchDescriptorBytes))
};

struct LogicalPoint {
    int32_t x;
    int32_t y;
    int32_t width;
    int32_t height;
};

inline uint32_t normalizeRotation(uint32_t deg)
{
    switch (deg % 360u) {
    case 90u:  return 90u;
    case 180u: return 180u;
    case 270u: return 270u;
    default:   return 0u;
    }
}

// Physical portrait (px in [0, 1903], py in [0, 3039]) -> rotated logical screen coordinates.
// Matches M4.5-CONTRACT.md §1.4 inverse of BaldurGopDisplay scanout rotation.
inline LogicalPoint rotateTouchPoint(uint32_t degrees, int32_t px, int32_t py)
{
    if (px < 0) px = 0;
    if (px >= kPanelWidth) px = kPanelWidth - 1;
    if (py < 0) py = 0;
    if (py >= kPanelHeight) py = kPanelHeight - 1;

    switch (normalizeRotation(degrees)) {
    case 90u:
        return { (kPanelHeight - 1) - py, px, kPanelHeight, kPanelWidth };
    case 180u:
        return { (kPanelWidth - 1) - px, (kPanelHeight - 1) - py, kPanelWidth, kPanelHeight };
    case 270u:
        return { py, (kPanelWidth - 1) - px, kPanelHeight, kPanelWidth };
    default:
        return { px, py, kPanelWidth, kPanelHeight };
    }
}

inline uint16_t scaleToHid(int32_t v, int32_t size)
{
    if (size < 2) {
        return 0u;
    }
    if (v < 0) {
        v = 0;
    }
    if (v > size - 1) {
        v = size - 1;
    }
    return static_cast<uint16_t>((static_cast<uint64_t>(v) * static_cast<uint64_t>(kHidLogicalMax)) /
                                 static_cast<uint64_t>(size - 1));
}

struct PointerEvent {
    uint8_t buttons;
    int32_t x;
    int32_t y;
    int32_t width;
    int32_t height;
    int8_t wheel;
    int8_t pan;
};

inline void encodePointerReport(const PointerEvent &ev, uint8_t out[kPointerBytes])
{
    const uint16_t hx = scaleToHid(ev.x, ev.width);
    const uint16_t hy = scaleToHid(ev.y, ev.height);
    out[0] = kReportId;
    out[1] = ev.buttons;
    out[2] = static_cast<uint8_t>(hx & 0xffu);
    out[3] = static_cast<uint8_t>(hx >> 8);
    out[4] = static_cast<uint8_t>(hy & 0xffu);
    out[5] = static_cast<uint8_t>(hy >> 8);
    out[6] = static_cast<uint8_t>(ev.wheel);
    out[7] = static_cast<uint8_t>(ev.pan);
}

struct GestureContact {
    uint8_t id;
    int32_t x;
    int32_t y;
};

struct GestureConfig {
    bool gestures = true;
    int32_t slopPx = 28;
    int32_t scrollPx = 14;
    uint32_t longPressMs = 550u;
};

struct GestureOut {
    PointerEvent events[4];
    unsigned count = 0;

    void push(uint8_t buttons, int32_t x, int32_t y, int32_t w, int32_t h, int8_t wheel = 0, int8_t pan = 0)
    {
        if (count < 4u) {
            events[count++] = PointerEvent{buttons, x, y, w, h, wheel, pan};
        }
    }
};

enum class GestureState : uint8_t {
    Idle = 0,
    SinglePending,
    Dragging,
    RightClicked,
    Scrolling,
    DirectDown,
};

struct GestureMachine {
    GestureConfig cfg{};
    GestureState state = GestureState::Idle;
    uint8_t primaryId = 0;
    int32_t anchorX = 0;
    int32_t anchorY = 0;
    int32_t lastX = 0;
    int32_t lastY = 0;
    int32_t width = kPanelWidth;
    int32_t height = kPanelHeight;
    uint64_t downMs = 0;
    int32_t prevMidX = 0;
    int32_t prevMidY = 0;
    int32_t accumX = 0;
    int32_t accumY = 0;
};

inline void gestureReset(GestureMachine &g, const GestureConfig &cfg, int32_t w, int32_t h)
{
    g = GestureMachine{};
    g.cfg = cfg;
    g.width = w;
    g.height = h;
    g.lastX = w / 2;
    g.lastY = h / 2;
}

inline int8_t consumeScrollAxis(int32_t &accum, int32_t step)
{
    if (step <= 0) {
        return 0;
    }
    int32_t ticks = accum / step;
    if (!ticks) {
        return 0;
    }
    accum -= ticks * step;
    if (ticks > 127) {
        ticks = 127;
    } else if (ticks < -127) {
        ticks = -127;
    }
    return static_cast<int8_t>(ticks);
}

inline void gestureUpdate(GestureMachine &g, const GestureContact *contacts, unsigned count,
                          uint64_t nowMs, GestureOut &out)
{
    out.count = 0;

    if (!g.cfg.gestures) {
        if (count == 0u) {
            if (g.state == GestureState::DirectDown) {
                out.push(0u, g.lastX, g.lastY, g.width, g.height);
                g.state = GestureState::Idle;
            }
            return;
        }
        const int32_t x = contacts[0].x;
        const int32_t y = contacts[0].y;
        if (g.state != GestureState::DirectDown) {
            out.push(0u, x, y, g.width, g.height);
            out.push(kBtnLeft, x, y, g.width, g.height);
            g.state = GestureState::DirectDown;
        } else if (x != g.lastX || y != g.lastY) {
            out.push(kBtnLeft, x, y, g.width, g.height);
        }
        g.lastX = x;
        g.lastY = y;
        return;
    }

    if (count == 0u) {
        switch (g.state) {
        case GestureState::SinglePending:
            out.push(kBtnLeft, g.anchorX, g.anchorY, g.width, g.height);
            out.push(0u, g.anchorX, g.anchorY, g.width, g.height);
            break;
        case GestureState::Dragging:
        case GestureState::RightClicked:
            out.push(0u, g.lastX, g.lastY, g.width, g.height);
            break;
        case GestureState::Scrolling:
        case GestureState::DirectDown:
            out.push(0u, g.lastX, g.lastY, g.width, g.height);
            break;
        case GestureState::Idle:
            break;
        }
        g.state = GestureState::Idle;
        g.primaryId = 0;
        g.accumX = 0;
        g.accumY = 0;
        return;
    }

    if (count >= 2u) {
        const int32_t midX = (contacts[0].x + contacts[1].x) / 2;
        const int32_t midY = (contacts[0].y + contacts[1].y) / 2;
        if (g.state != GestureState::Scrolling) {
            if (g.state == GestureState::Dragging || g.state == GestureState::RightClicked ||
                g.state == GestureState::DirectDown) {
                out.push(0u, g.lastX, g.lastY, g.width, g.height);
            }
            g.state = GestureState::Scrolling;
            g.prevMidX = midX;
            g.prevMidY = midY;
            g.accumX = 0;
            g.accumY = 0;
            return;
        }
        g.accumX += (midX - g.prevMidX);
        g.accumY += (midY - g.prevMidY);
        g.prevMidX = midX;
        g.prevMidY = midY;

        const int8_t pan = consumeScrollAxis(g.accumX, g.cfg.scrollPx);
        const int8_t wheel = consumeScrollAxis(g.accumY, g.cfg.scrollPx);
        if (wheel != 0 || pan != 0) {
            out.push(0u, g.lastX, g.lastY, g.width, g.height, wheel, pan);
        }
        return;
    }

    // Single finger active (count == 1)
    const GestureContact &c = contacts[0];
    if (g.state == GestureState::Idle || g.state == GestureState::Scrolling) {
        g.state = GestureState::SinglePending;
        g.primaryId = c.id;
        g.anchorX = c.x;
        g.anchorY = c.y;
        g.lastX = c.x;
        g.lastY = c.y;
        g.downMs = nowMs;
        out.push(0u, c.x, c.y, g.width, g.height);
        return;
    }

    if (g.state == GestureState::SinglePending) {
        const int32_t dx = c.x - g.anchorX;
        const int32_t dy = c.y - g.anchorY;
        const int64_t distSq = static_cast<int64_t>(dx) * dx + static_cast<int64_t>(dy) * dy;
        const int64_t slopSq = static_cast<int64_t>(g.cfg.slopPx) * g.cfg.slopPx;

        if (distSq > slopSq) {
            g.state = GestureState::Dragging;
            out.push(kBtnLeft, g.anchorX, g.anchorY, g.width, g.height);
            out.push(kBtnLeft, c.x, c.y, g.width, g.height);
            g.lastX = c.x;
            g.lastY = c.y;
        } else if (nowMs >= g.downMs && (nowMs - g.downMs) >= g.cfg.longPressMs) {
            g.state = GestureState::RightClicked;
            out.push(kBtnRight, g.anchorX, g.anchorY, g.width, g.height);
            g.lastX = g.anchorX;
            g.lastY = g.anchorY;
        } else {
            g.lastX = c.x;
            g.lastY = c.y;
        }
        return;
    }

    if (g.state == GestureState::Dragging) {
        if (c.x != g.lastX || c.y != g.lastY) {
            out.push(kBtnLeft, c.x, c.y, g.width, g.height);
            g.lastX = c.x;
            g.lastY = c.y;
        }
        return;
    }
}

inline void gestureTick(GestureMachine &g, uint64_t nowMs, GestureOut &out)
{
    out.count = 0;
    if (g.cfg.gestures && g.state == GestureState::SinglePending &&
        nowMs >= g.downMs && (nowMs - g.downMs) >= g.cfg.longPressMs) {
        g.state = GestureState::RightClicked;
        out.push(kBtnRight, g.anchorX, g.anchorY, g.width, g.height);
        g.lastX = g.anchorX;
        g.lastY = g.anchorY;
    }
}

// -----------------------------------------------------------------------------
// Standard HID 1.11 Multi-Touch Touch Screen Digitizer (0x0D / 0x04)
// Matches macOS 27.3 direct-touch stack (IOHIDEventDriver + WindowServer/BackBoard)
// when paired with Built-In, DisplayIntegrated, DigitizerCollectionDispatch, and
// displayUUID == internal IOMFBUUID.
//
// Report (ID 1, 49 bytes): eight 6-byte Finger logical collection slots:
//   byte 0: bit 0 Tip Switch, bit 1 In Range, bit 2 Touch Valid, bit 3 Untouch
//   byte 1: Contact Identifier (0 = empty, 1..8 = slot + 1)
//   bytes 2..3: X (LE16, 0..32767)
//   bytes 4..5: Y (LE16, 0..32767)
// -----------------------------------------------------------------------------
constexpr uint32_t kScreenVendorId = 0x1af4u;    // Non-Apple VID -> claimed by IOHIDEventDriver
constexpr uint32_t kScreenProductId = 0x5453u;   // 'TS' (distinct from legacy 0x5054 pointer)
constexpr uint32_t kScreenLocationId = 0x42445300u;
constexpr unsigned kScreenSlots = 8u;
constexpr unsigned kScreenSlotBytes = 6u;
constexpr unsigned kScreenReportBytes = 1u + kScreenSlots * kScreenSlotBytes;  // 49
constexpr uint8_t kScreenReportId = 1u;
constexpr int32_t kScreenMax = 32767;
// TB323FU 8.8-inch panel physical dimensions in 0.1 mm (portrait 119 x 190 mm).
constexpr int32_t kPanelPhysPortraitW = 1190;
constexpr int32_t kPanelPhysPortraitH = 1900;

constexpr uint8_t kPageGenericDesktop = 0x01u;
constexpr uint8_t kPageDigitizer = 0x0du;
constexpr uint8_t kUsageX = 0x30u;
constexpr uint8_t kUsageY = 0x31u;
constexpr uint8_t kUsageTouchScreen = 0x04u;
constexpr uint8_t kUsageFinger = 0x22u;
constexpr uint8_t kUsageInRange = 0x32u;
constexpr uint8_t kUsageUntouch = 0x34u;
constexpr uint8_t kUsageTipSwitch = 0x42u;
constexpr uint8_t kUsageTouchValid = 0x47u;
constexpr uint8_t kUsageContactId = 0x51u;

constexpr uint8_t kSlotTip = 0x01u;
constexpr uint8_t kSlotInRange = 0x02u;
constexpr uint8_t kSlotValid = 0x04u;
constexpr uint8_t kSlotUntouch = 0x08u;

struct ScreenDescriptor {
    uint8_t bytes[768];
    unsigned length;
};

constexpr ScreenDescriptor makeScreenDescriptor(int32_t physW, int32_t physH)
{
    ScreenDescriptor d = {};
    unsigned n = 0;
    auto item = [&](uint8_t tag, int32_t value, unsigned size) {
        d.bytes[n++] = uint8_t(tag | size);
        for (unsigned i = 0; i < size; ++i) {
            d.bytes[n++] = uint8_t(uint32_t(value) >> (8u * i));
        }
    };
    item(0x04u, kPageDigitizer, 1u);
    item(0x08u, kUsageTouchScreen, 1u);   // Usage Page (Digitizer), Usage (Touch Screen)
    item(0xa0u, 0x01, 1u);                // Collection (Application)
    item(0x84u, kScreenReportId, 1u);     //   Report ID (1)
    for (unsigned s = 0; s < kScreenSlots; ++s) {
        item(0x04u, kPageDigitizer, 1u);
        item(0x08u, kUsageFinger, 1u);    //   Usage Page (Digitizer), Usage (Finger)
        item(0xa0u, 0x02, 1u);            //   Collection (Logical)
        item(0x64u, 0, 1u);
        item(0x54u, 0, 1u);               //     Unit (none), Unit Exponent (0)
        item(0x34u, 0, 1u);
        item(0x44u, 0, 1u);               //     Physical 0..0 (= logical)
        item(0x08u, kUsageTipSwitch, 1u);
        item(0x08u, kUsageInRange, 1u);
        item(0x08u, kUsageTouchValid, 1u);
        item(0x08u, kUsageUntouch, 1u);
        item(0x14u, 0, 1u);
        item(0x24u, 1, 1u);               //     Logical 0..1
        item(0x74u, 1, 1u);
        item(0x94u, 4, 1u);
        item(0x80u, 0x02, 1u);            //     1 bit x 4, Input (Data, Variable, Absolute)
        item(0x94u, 4, 1u);
        item(0x80u, 0x03, 1u);            //     1 bit x 4, Input (Constant, Variable)
        item(0x08u, kUsageContactId, 1u); //     Usage (Contact Identifier)
        item(0x24u, 255, 2u);             //     Logical 0..255
        item(0x74u, 8, 1u);
        item(0x94u, 1, 1u);
        item(0x80u, 0x02, 1u);            //     8 bits, Input (Data, Variable, Absolute)
        item(0x04u, kPageGenericDesktop, 1u);
        item(0x24u, kScreenMax, 2u);      //     Logical 0..32767
        item(0x64u, 0x11, 1u);
        item(0x54u, 0x0e, 1u);            //     Unit (SI linear cm), Exponent (-2) = 0.1 mm
        item(0x74u, 16, 1u);
        item(0x94u, 1, 1u);               //     16 bits x 1
        item(0x44u, physW, 2u);
        item(0x08u, kUsageX, 1u);         //     Physical 0..physW, Usage (X)
        item(0x80u, 0x02, 1u);
        item(0x44u, physH, 2u);
        item(0x08u, kUsageY, 1u);         //     Physical 0..physH, Usage (Y)
        item(0x80u, 0x02, 1u);
        d.bytes[n++] = 0xc0u;             //   End Collection
    }
    d.bytes[n++] = 0xc0u;                 // End Collection
    d.length = n;
    return d;
}

constexpr ScreenDescriptor kScreenDescriptorPortrait =
    makeScreenDescriptor(kPanelPhysPortraitW, kPanelPhysPortraitH);
constexpr ScreenDescriptor kScreenDescriptorLandscape =
    makeScreenDescriptor(kPanelPhysPortraitH, kPanelPhysPortraitW);
static_assert(kScreenDescriptorPortrait.length < sizeof(kScreenDescriptorPortrait.bytes),
              "portrait digitizer descriptor fits");
static_assert(kScreenDescriptorLandscape.length < sizeof(kScreenDescriptorLandscape.bytes),
              "landscape digitizer descriptor fits");

struct ScreenSlot {
    uint8_t flags;
    uint8_t contact;
    uint16_t x;
    uint16_t y;
};

inline uint16_t screenScale(int32_t v, int32_t size)
{
    if (size < 2) {
        return 0u;
    }
    if (v < 0) {
        v = 0;
    }
    if (v > size - 1) {
        v = size - 1;
    }
    return uint16_t((int64_t(v) * kScreenMax) / (size - 1));
}

inline bool screenUuidValid(const char *u)
{
    if (!u) {
        return false;
    }
    for (unsigned i = 0; i < 36u; ++i) {
        const char c = u[i];
        if (i == 8u || i == 13u || i == 18u || i == 23u) {
            if (c != '-') {
                return false;
            }
        } else if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) {
            return false;
        }
    }
    return u[36] == '\0';
}

inline unsigned encodeScreenReport(const ScreenSlot slots[kScreenSlots], uint8_t out[kScreenReportBytes])
{
    out[0] = kScreenReportId;
    for (unsigned s = 0; s < kScreenSlots; ++s) {
        uint8_t *p = out + 1u + s * kScreenSlotBytes;
        p[0] = uint8_t(slots[s].flags & 0x0fu);
        p[1] = slots[s].contact;
        p[2] = uint8_t(slots[s].x);
        p[3] = uint8_t(slots[s].x >> 8);
        p[4] = uint8_t(slots[s].y);
        p[5] = uint8_t(slots[s].y >> 8);
    }
    return kScreenReportBytes;
}

struct NativeContact {
    uint8_t id;
    bool palm;
    int32_t x;
    int32_t y;
};

enum class NativeSlotState : uint8_t { Free, Touching, Lifting };

struct NativeSlotRec {
    NativeSlotState state = NativeSlotState::Free;
    uint8_t track = 0u;
    uint16_t x = 0u;
    uint16_t y = 0u;
};

struct NativeRouter {
    NativeSlotRec slot[kScreenSlots];
    bool blocked = false;
    uint32_t reports = 0u;
    uint32_t downs = 0u;
    uint32_t ups = 0u;
    uint32_t cancels = 0u;
    uint32_t palms = 0u;
    uint32_t maxFingers = 0u;
};

constexpr unsigned kNativeMaxReports = 2u;

struct NativeOut {
    unsigned count = 0u;
    bool stateChanged = false;   // true on down/up/cancel/palm (bypass move throttle)
    bool moved = false;          // true if any active slot coordinate changed
    uint8_t report[kNativeMaxReports][kScreenReportBytes];
};

inline void nativeReset(NativeRouter &r)
{
    r = NativeRouter{};
}

inline bool nativeHasActive(const NativeRouter &r)
{
    if (r.blocked) {
        return true;
    }
    for (unsigned s = 0; s < kScreenSlots; ++s) {
        if (r.slot[s].state == NativeSlotState::Touching) {
            return true;
        }
    }
    return false;
}

inline void nativeEmit(NativeRouter &r, NativeOut &o, const ScreenSlot slots[kScreenSlots])
{
    if (o.count >= kNativeMaxReports) {
        return;
    }
    encodeScreenReport(slots, o.report[o.count++]);
    ++r.reports;
}

inline void nativeCancelAll(NativeRouter &r, NativeOut &o)
{
    ScreenSlot a[kScreenSlots] = {};
    ScreenSlot b[kScreenSlots] = {};
    bool any = false;
    for (unsigned s = 0; s < kScreenSlots; ++s) {
        NativeSlotRec &k = r.slot[s];
        if (k.state != NativeSlotState::Touching) {
            continue;
        }
        any = true;
        a[s] = ScreenSlot{uint8_t(kSlotTip | kSlotInRange | kSlotValid | kSlotUntouch),
                          uint8_t(s + 1u), k.x, k.y};
        b[s] = ScreenSlot{kSlotValid, uint8_t(s + 1u), k.x, k.y};
    }
    for (unsigned s = 0; s < kScreenSlots; ++s) {
        r.slot[s] = NativeSlotRec{};
    }
    if (!any) {
        return;
    }
    ++r.cancels;
    o.stateChanged = true;
    nativeEmit(r, o, a);
    nativeEmit(r, o, b);
}

inline void nativeCancel(NativeRouter &r, NativeOut &o)
{
    o = NativeOut{};
    nativeCancelAll(r, o);
    r.blocked = false;
}

inline void nativeUpdate(NativeRouter &r, const NativeContact *c, unsigned n,
                         int32_t logicalW, int32_t logicalH, NativeOut &o)
{
    o = NativeOut{};
    for (unsigned s = 0; s < kScreenSlots; ++s) {
        if (r.slot[s].state == NativeSlotState::Lifting) {
            r.slot[s] = NativeSlotRec{};
        }
    }
    if (r.blocked) {
        if (n == 0u) {
            r.blocked = false;
        }
        return;
    }
    for (unsigned i = 0; i < n; ++i) {
        if (!c[i].palm) {
            continue;
        }
        for (unsigned s = 0; s < kScreenSlots; ++s) {
            if (r.slot[s].state == NativeSlotState::Touching && r.slot[s].track == c[i].id) {
                ++r.palms;
                nativeCancelAll(r, o);
                r.blocked = (n > 0u);
                return;
            }
        }
    }

    ScreenSlot out[kScreenSlots] = {};
    bool send = false;
    for (unsigned s = 0; s < kScreenSlots; ++s) {
        NativeSlotRec &k = r.slot[s];
        if (k.state != NativeSlotState::Touching) {
            continue;
        }
        const NativeContact *found = nullptr;
        for (unsigned i = 0; i < n && !found; ++i) {
            if (!c[i].palm && c[i].id == k.track) {
                found = &c[i];
            }
        }
        send = true;
        if (found) {
            const uint16_t nx = screenScale(found->x, logicalW);
            const uint16_t ny = screenScale(found->y, logicalH);
            if (nx != k.x || ny != k.y) {
                o.moved = true;
                k.x = nx;
                k.y = ny;
            }
            out[s] = ScreenSlot{uint8_t(kSlotTip | kSlotInRange | kSlotValid),
                                uint8_t(s + 1u), k.x, k.y};
        } else {
            out[s] = ScreenSlot{kSlotValid, uint8_t(s + 1u), k.x, k.y};
            k.state = NativeSlotState::Lifting;
            ++r.ups;
            o.stateChanged = true;
        }
    }

    for (unsigned i = 0; i < n; ++i) {
        if (c[i].palm) {
            continue;
        }
        bool known = false;
        for (unsigned s = 0; s < kScreenSlots; ++s) {
            if (r.slot[s].state != NativeSlotState::Free && r.slot[s].track == c[i].id) {
                known = true;
                break;
            }
        }
        if (known) {
            continue;
        }
        unsigned s = 0;
        while (s < kScreenSlots && r.slot[s].state != NativeSlotState::Free) {
            ++s;
        }
        if (s == kScreenSlots) {
            continue;
        }
        NativeSlotRec &k = r.slot[s];
        k.state = NativeSlotState::Touching;
        k.track = c[i].id;
        k.x = screenScale(c[i].x, logicalW);
        k.y = screenScale(c[i].y, logicalH);
        out[s] = ScreenSlot{uint8_t(kSlotTip | kSlotInRange | kSlotValid),
                            uint8_t(s + 1u), k.x, k.y};
        send = true;
        ++r.downs;
        o.stateChanged = true;
    }

    unsigned touching = 0u;
    for (unsigned s = 0; s < kScreenSlots; ++s) {
        if (r.slot[s].state == NativeSlotState::Touching) {
            ++touching;
        }
    }
    if (touching > r.maxFingers) {
        r.maxFingers = touching;
    }
    if (send) {
        nativeEmit(r, o, out);
    }
}

}  // namespace baldurtouch
