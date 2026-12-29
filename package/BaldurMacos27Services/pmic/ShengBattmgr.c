/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* From UniXNU-sheng package/ShengBattmgr.{c,h} (commit 639d6a0), unchanged except the lines marked "wuji": on wuji the same
 * Qualcomm battery manager protocol runs on the SOCCP (PMIC_RTR_SOCCP_APPS, WujiSoccp.cpp), and its firmware numbers the battery
 * properties as Qualcomm does rather than as Xiaomi's (ShengBattmgr.h qti_ids). */
#include "ShengBattmgr.h"

/* Battery properties as this board's firmware numbers them (one more after charge control limit max than the common list): status 0,
 * health 1, present 2, charge type 3, capacity 4 (hundredths of a percent), SOH 5, OCV 6, voltage now 7 (uV), voltage max 8, current
 * now 9 (uA), thermal level 10, its max 11, charge current 12 (uA), temperature 13 (hundredths of a degree), technology 14, charge
 * counter 15 (uAh), cycle count 16, full design 17 (uAh), full 18 (uAh), model 19 (a string), time to full 20 (s), time to empty 21 (s).
 * USB: online 0, voltage now 1 (uV), voltage max 2, current now 3 (uA), current max 4, input current limit 5, type 6, adapter type 7.
 * Board: battery authenticated 3, adapter type 7, PD adapter authenticated 0x18, input suspended 0x2a, adapter watts 0x33, the fuel
 * gauges 0x8a/0x8b and 0xa6/0xa7, second cell authenticated 0xa5. */
static const struct {uint8_t opcode, property, slow;} kFields[BmFields] = {
    [BmStatus] = {SHENG_BATTMGR_OP_BATTERY_GET, 0, 0},
    [BmPresent] = {SHENG_BATTMGR_OP_BATTERY_GET, 2, 0},
    [BmCapacity] = {SHENG_BATTMGR_OP_BATTERY_GET, 4, 0},
    [BmVoltage] = {SHENG_BATTMGR_OP_BATTERY_GET, 7, 0},
    [BmCurrent] = {SHENG_BATTMGR_OP_BATTERY_GET, 9, 0},
    [BmTemperature] = {SHENG_BATTMGR_OP_BATTERY_GET, 13, 0},
    [BmCharge] = {SHENG_BATTMGR_OP_BATTERY_GET, 15, 0},
    [BmUsbOnline] = {SHENG_BATTMGR_OP_USB_GET, 0, 0},
    [BmUsbType] = {SHENG_BATTMGR_OP_USB_GET, 6, 0},
    [BmUsbVoltage] = {SHENG_BATTMGR_OP_USB_GET, 1, 0},
    [BmUsbCurrent] = {SHENG_BATTMGR_OP_USB_GET, 3, 0},
    [BmTimeToEmpty] = {SHENG_BATTMGR_OP_BATTERY_GET, 21, 0},
    [BmTimeToFull] = {SHENG_BATTMGR_OP_BATTERY_GET, 20, 0},
    /* the fuel gauges: remaining and full charge of each (mAh) */
    [BmGauge1Remaining] = {SHENG_BATTMGR_OP_BOARD_GET, 0x8a, 0},
    [BmGauge1Full] = {SHENG_BATTMGR_OP_BOARD_GET, 0x8b, 0},
    [BmGauge2Remaining] = {SHENG_BATTMGR_OP_BOARD_GET, 0xa6, 0},
    [BmGauge2Full] = {SHENG_BATTMGR_OP_BOARD_GET, 0xa7, 0},
    [BmFull] = {SHENG_BATTMGR_OP_BATTERY_GET, 18, 1},
    [BmDesign] = {SHENG_BATTMGR_OP_BATTERY_GET, 17, 1},
    [BmCycles] = {SHENG_BATTMGR_OP_BATTERY_GET, 16, 1},
    [BmUsbAdapter] = {SHENG_BATTMGR_OP_USB_GET, 7, 0},
    [BmUsbLimit] = {SHENG_BATTMGR_OP_USB_GET, 5, 0},
    [BmUsbMax] = {SHENG_BATTMGR_OP_USB_GET, 4, 0},
    [BmChargeType] = {SHENG_BATTMGR_OP_BATTERY_GET, 3, 0},
    [BmThermalLevel] = {SHENG_BATTMGR_OP_BATTERY_GET, 10, 0},
    [BmChargeCurrent] = {SHENG_BATTMGR_OP_BATTERY_GET, 12, 0},
    [BmRealType] = {SHENG_BATTMGR_OP_BOARD_GET, 0x07, 0},
    [BmPowerMax] = {SHENG_BATTMGR_OP_BOARD_GET, 0x33, 0},
    [BmPdVerified] = {SHENG_BATTMGR_OP_BOARD_GET, 0x18, 0},
    [BmAuthentic] = {SHENG_BATTMGR_OP_BOARD_GET, 0x03, 1},
    [BmSlaveAuthentic] = {SHENG_BATTMGR_OP_BOARD_GET, 0xa5, 1},
    [BmInputSuspend] = {SHENG_BATTMGR_OP_BOARD_GET, 0x2a, 0},
    [BmChargeLimitMax] = {SHENG_BATTMGR_OP_BATTERY_GET, SHENG_BATTMGR_PROP_CHG_CTRL_LIM_MAX, 1},
    /* qti_ids standard props 24, 25, 26 (property_of subtracts 1 for p > 12 when qti_ids != 0). */
    [BmChgCtrlEn] = {SHENG_BATTMGR_OP_BATTERY_GET, SHENG_BATTMGR_PROP_CHG_CTRL_EN + 1u, 1},
    [BmChgCtrlStart] = {SHENG_BATTMGR_OP_BATTERY_GET, SHENG_BATTMGR_PROP_CHG_CTRL_START + 1u, 1},
    [BmChgCtrlEnd] = {SHENG_BATTMGR_OP_BATTERY_GET, SHENG_BATTMGR_PROP_CHG_CTRL_END + 1u, 1},
};
#define NO_CYCLE 0xff

static void put32(uint8_t *p, uint32_t v) {p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);}
static uint32_t le32(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;}
static void header(uint8_t *out, uint32_t opcode)
{
    put32(out, SHENG_BATTMGR_OWNER);
    put32(out + 4, SHENG_BATTMGR_TYPE_REQUEST);
    put32(out + 8, opcode);
}

void sheng_battmgr_init(ShengBattmgr *b)
{
    for (unsigned i = 0; i < sizeof *b; ++i) ((uint8_t *)b)[i] = 0;
    b->cursor = NO_CYCLE;
    b->readback_field = NO_CYCLE;
    b->last_timeout = -1;
    b->sdp_limit_ua = 900000;  /* a configured USB 3 port's 900 mA; the firmware's current limiting backs off if the port sags */
    b->limit_port = -1;
    b->keyboard_wanted = b->keyboard_acked = b->keyboard_in_flight = -1;
}

void sheng_battmgr_keyboard(ShengBattmgr *b, int attached)
{
    attached = attached != 0;
    if (b->keyboard_wanted == attached) return;
    b->keyboard_wanted = (int8_t)attached;
    b->keyboard_tries = 0;
    sheng_battmgr_refresh(b, 0);
}

uint32_t sheng_battmgr_enable_request(uint8_t out[SHENG_BATTMGR_ENABLE_BYTES])
{
    header(out, SHENG_BATTMGR_OP_REQUEST_NOTIFICATION);
    put32(out + 12, 0);    /* battery 0 */
    put32(out + 16, 0);    /* power state */
    put32(out + 20, 1);    /* low capacity notification threshold, percent */
    put32(out + 24, 100);  /* high */
    return SHENG_BATTMGR_ENABLE_BYTES;
}

/* wuji: with qti_ids the common numbering (Linux qcom_battmgr.c: temperature 12, technology 13, charge counter 14, cycle count 15,
 * full design 16, full 17, model 18, time to full 19, time to empty 20): the board's ids above 12 are one lower. */
static uint32_t property_of(const ShengBattmgr *b, unsigned field)
{
    const uint32_t p = kFields[field].property;
    return b->qti_ids && kFields[field].opcode == SHENG_BATTMGR_OP_BATTERY_GET && p > 12 ? p - 1 : p;
}

static int field_supported(const ShengBattmgr *b, unsigned field)
{
    if (field >= BmFields) return 0;
    if (field == BmChargeLimitMax || field == BmChgCtrlEn || field == BmChgCtrlStart || field == BmChgCtrlEnd)
        return b->qti_ids != 0;
    if (b->qti_ids && (kFields[field].opcode == SHENG_BATTMGR_OP_BOARD_GET || field == BmChargeCurrent))
        return 0;
    return 1;
}

/* wuji: with qti_ids the fields Qualcomm's firmware does not have are never asked (each would wait out the owner's request timer):
 * the board owner opcode 0x50 and the charge current at 12, which is the temperature there. */
static int unwanted(const ShengBattmgr *b, unsigned field)
{
    if (kFields[field].slow && !b->slow_due) return 1;
    return !field_supported(b, field);
}

static void skip_to_wanted(ShengBattmgr *b)
{
    while (b->cursor < BmFields && unwanted(b, b->cursor)) b->cursor++;
}

static void advance(ShengBattmgr *b)
{
    b->in_flight = 0;
    b->cursor++;
    skip_to_wanted(b);
}

void sheng_battmgr_refresh(ShengBattmgr *b, int slow)
{
    if (b->cursor != NO_CYCLE) {b->refresh_wanted = 1 + (slow != 0); return;}
    b->keyboard_tries = 0;  /* periodic cycles retry an unacknowledged state, at most three sends per cycle */
    b->slow_due = slow || !(b->valid & (1ull << BmFull));
    b->cursor = 0;
    b->in_flight = 0;
    skip_to_wanted(b);
}

int sheng_battmgr_busy(const ShengBattmgr *b)
{
    return b->in_flight || b->limit_in_flight || b->keyboard_in_flight >= 0 || b->chg_ctrl_in_flight || b->chg_curr_in_flight;
}

uint32_t sheng_battmgr_encode_chg_ctrl(uint8_t out[SHENG_BATTMGR_REQUEST_BYTES],
                                       uint8_t enable, uint8_t target_soc, uint8_t delta_soc)
{
    header(out, SHENG_BATTMGR_OP_CHG_CTRL_LIMIT_EN);
    put32(out + 12, enable ? 1u : 0u);
    put32(out + 16, (uint32_t)target_soc);
    put32(out + 20, (uint32_t)delta_soc);
    return SHENG_BATTMGR_REQUEST_BYTES;
}

uint32_t sheng_battmgr_encode_chg_current(uint8_t out[SHENG_BATTMGR_REQUEST_BYTES], uint32_t ua)
{
    header(out, SHENG_BATTMGR_OP_BATTERY_SET);
    put32(out + 12, 0u);
    put32(out + 16, SHENG_BATTMGR_PROP_CHG_CTRL_LIM);
    put32(out + 20, ua);
    return SHENG_BATTMGR_REQUEST_BYTES;
}

void sheng_battmgr_set_chg_ctrl(ShengBattmgr *b, uint8_t enable, uint8_t target_soc, uint8_t delta_soc, uint32_t gen)
{
    b->chg_ctrl_enable = enable ? 1u : 0u;
    b->chg_ctrl_target_soc = target_soc;
    b->chg_ctrl_delta_soc = delta_soc;
    b->chg_ctrl_gen = gen;
    b->chg_ctrl_due = 1u;
    /* Invalidate prior confirmation immediately so stale ACKs can never mask a pending write. */
    b->chg_ctrl_acked_valid = 0u;
    b->chg_ctrl_receipt = 0u;
}

void sheng_battmgr_cancel_chg_ctrl(ShengBattmgr *b)
{
    b->chg_ctrl_due = 0u;
}

void sheng_battmgr_set_chg_current(ShengBattmgr *b, uint32_t ua, uint32_t gen)
{
    b->chg_curr_ua = ua;
    b->chg_curr_gen = gen;
    b->chg_curr_due = 1u;
    /* Invalidate prior confirmation immediately so stale ACKs can never prevent restoration. */
    b->chg_curr_acked_valid = 0u;
    b->chg_curr_receipt = 0u;
}

void sheng_battmgr_cancel_chg_current(ShengBattmgr *b)
{
    b->chg_curr_due = 0u;
}

void sheng_battmgr_request_readback(ShengBattmgr *b, uint64_t mask)
{
    b->readback_mask |= mask;
}

uint32_t sheng_battmgr_next(ShengBattmgr *b, uint8_t out[SHENG_BATTMGR_REQUEST_BYTES])
{
    if (sheng_battmgr_busy(b)) return 0;
    if (b->keyboard_wanted >= 0 && b->keyboard_wanted != b->keyboard_acked && b->keyboard_tries < 3) {
        header(out, SHENG_BATTMGR_OP_BOARD_SET);
        put32(out + 12, 0);
        put32(out + 16, SHENG_BATTMGR_KEYBOARD_PLUGIN);
        put32(out + 20, (uint32_t)b->keyboard_wanted);
        b->keyboard_in_flight = b->keyboard_wanted;
        b->keyboard_acked = -1;  /* after a timeout the firmware may still have applied this write */
        b->keyboard_tries++;
        return SHENG_BATTMGR_REQUEST_BYTES;
    }
    if (b->chg_curr_due) {
        b->chg_curr_in_flight = 1u;
        b->chg_curr_due = 0u;
        b->chg_curr_if_ua = b->chg_curr_ua;
        b->chg_curr_if_gen = b->chg_curr_gen;
        b->chg_curr_acked_valid = 0u;
        b->chg_curr_receipt = 0u;
        b->valid &= ~(1ull << BmThermalLevel);
        return sheng_battmgr_encode_chg_current(out, b->chg_curr_if_ua);
    }
    if (b->chg_ctrl_due) {
        b->chg_ctrl_in_flight = 1u;
        b->chg_ctrl_due = 0u;
        b->chg_ctrl_if_enable = b->chg_ctrl_enable;
        b->chg_ctrl_if_target = b->chg_ctrl_target_soc;
        b->chg_ctrl_if_delta = b->chg_ctrl_delta_soc;
        b->chg_ctrl_if_gen = b->chg_ctrl_gen;
        b->chg_ctrl_acked_valid = 0u;
        b->chg_ctrl_receipt = 0u;
        b->valid &= ~((1ull << BmChgCtrlEn) | (1ull << BmChgCtrlStart) | (1ull << BmChgCtrlEnd));
        return sheng_battmgr_encode_chg_ctrl(out, b->chg_ctrl_if_enable, b->chg_ctrl_if_target, b->chg_ctrl_if_delta);
    }
    while (b->readback_mask) {
        unsigned fld = 0;
        while (fld < BmFields && !((b->readback_mask >> fld) & 1ull)) fld++;
        if (fld >= BmFields) {
            b->readback_mask = 0;
            break;
        }
        b->readback_mask &= ~(1ull << fld);
        if (!field_supported(b, fld)) continue;
        header(out, kFields[fld].opcode);
        put32(out + 12, 0);
        put32(out + 16, property_of(b, fld));
        put32(out + 20, 0);
        b->readback_field = (uint8_t)fld;
        b->in_flight = 1;
        return SHENG_BATTMGR_REQUEST_BYTES;
    }
    if (b->limit_due) {
        header(out, SHENG_BATTMGR_OP_USB_SET);
        put32(out + 12, 0);
        put32(out + 16, 5);  /* input current limit */
        put32(out + 20, b->limit_due);
        b->limit_in_flight = b->limit_due;
        b->limit_due = 0;
        b->limit_tries++;
        return SHENG_BATTMGR_REQUEST_BYTES;
    }
    if (b->cursor == NO_CYCLE || b->cursor >= BmFields) return 0;
    header(out, kFields[b->cursor].opcode);
    put32(out + 12, 0);
    put32(out + 16, property_of(b, b->cursor));  /* wuji: the firmware's numbering (qti_ids) */
    put32(out + 20, 0);
    b->readback_field = NO_CYCLE;
    b->in_flight = 1;
    return SHENG_BATTMGR_REQUEST_BYTES;
}

/* The input current limit a port type gets from the host side: a standard port (SDP 1) the configured value, a charging downstream port
 * (CDP 3) its 1.5 A; others (dedicated chargers, Type-C current, PD contracts) are the firmware's own. */
static uint32_t wanted_limit(const ShengBattmgr *b, int port)
{
    return port == 1 ? b->sdp_limit_ua : port == 3 ? 1500000u : 0u;
}

/* After a cycle: a set is due when the port wants a higher limit than the firmware reports, at most three tries per port type. */
static void check_limit(ShengBattmgr *b)
{
    const int port = (b->valid >> BmUsbAdapter) & 1 ? b->value[BmUsbAdapter] : (b->valid >> BmUsbType) & 1 ? b->value[BmUsbType] : 0;
    if (port != b->limit_port) {b->limit_port = port; b->limit_tries = 0;}
    const uint32_t want = wanted_limit(b, port);
    if (!want || b->limit_tries >= 3) return;
    if ((b->valid >> BmUsbLimit) & 1 && b->value[BmUsbLimit] >= (int32_t)want - 100000) return;  /* 100 mA under it: input limiting */
    b->limit_due = want;
}

/* Ends the cycle when the cursor ran past the last field; starts the remembered one. Returns 1 when a cycle ended. */
static int finish(ShengBattmgr *b)
{
    if (b->cursor == NO_CYCLE || b->cursor < BmFields) return 0;
    b->cursor = NO_CYCLE;
    b->cycles_done++;
    check_limit(b);
    if (b->refresh_wanted) {
        const int slow = b->refresh_wanted == 2;
        b->refresh_wanted = 0;
        sheng_battmgr_refresh(b, slow);
    }
    return 1;
}

void sheng_battmgr_send_failed(ShengBattmgr *b)
{
    if (b->keyboard_in_flight >= 0) {b->keyboard_in_flight = -1; b->keyboard_result = -5; return;}
    if (b->chg_curr_in_flight) {
        b->chg_curr_in_flight = 0;
        b->chg_curr_acked_valid = 0;
        b->chg_curr_receipt = 0;
        b->chg_curr_result = -5;
        return;
    }
    if (b->chg_ctrl_in_flight) {
        b->chg_ctrl_in_flight = 0;
        b->chg_ctrl_acked_valid = 0;
        b->chg_ctrl_receipt = 0;
        b->chg_ctrl_result = -5;
        return;
    }
    if (b->limit_in_flight) {b->limit_in_flight = 0; b->limit_result = -5; return;}
    if (!b->in_flight) return;
    if (b->readback_field != NO_CYCLE) {
        b->valid &= ~(1ull << b->readback_field);
        b->readback_field = NO_CYCLE;
        b->in_flight = 0;
        return;
    }
    if (b->cursor == NO_CYCLE) {b->in_flight = 0; return;}
    b->valid &= ~(1ull << b->cursor);
    advance(b);
    finish(b);
}

void sheng_battmgr_timeout(ShengBattmgr *b)
{
    if (b->keyboard_in_flight >= 0) {b->keyboard_in_flight = -1; b->keyboard_result = -60; b->timeouts++; return;}
    if (b->chg_curr_in_flight) {
        b->chg_curr_in_flight = 0;
        b->chg_curr_acked_valid = 0;
        b->chg_curr_receipt = 0;
        b->chg_curr_needs_readback = 1;
        if (b->chg_curr_stale_owed < 255u) b->chg_curr_stale_owed++;
        b->readback_mask |= (1ull << BmThermalLevel) | (1ull << BmChargeLimitMax);
        b->chg_curr_result = -60;
        b->timeouts++;
        return;
    }
    if (b->chg_ctrl_in_flight) {
        b->chg_ctrl_in_flight = 0;
        b->chg_ctrl_acked_valid = 0;
        b->chg_ctrl_receipt = 0;
        b->chg_ctrl_needs_readback = 1;
        if (b->chg_ctrl_stale_owed < 255u) b->chg_ctrl_stale_owed++;
        if (b->qti_ids)
            b->readback_mask |= (1ull << BmChgCtrlEn) | (1ull << BmChgCtrlStart) | (1ull << BmChgCtrlEnd);
        b->chg_ctrl_result = -60;
        b->timeouts++;
        return;
    }
    if (b->limit_in_flight) {b->limit_in_flight = 0; b->limit_result = -60; b->timeouts++; return;}
    if (!b->in_flight) return;
    b->timeouts++;
    if (b->readback_field != NO_CYCLE) {
        b->last_timeout = b->readback_field;
        b->valid &= ~(1ull << b->readback_field);
        b->readback_field = NO_CYCLE;
        b->in_flight = 0;
        return;
    }
    if (b->cursor == NO_CYCLE) {b->in_flight = 0; return;}
    b->last_timeout = b->cursor;
    b->valid &= ~(1ull << b->cursor);
    advance(b);
    finish(b);
}

int sheng_battmgr_receive(ShengBattmgr *b, const uint8_t *data, uint32_t length)
{
    if (length < 12 || le32(data) != SHENG_BATTMGR_OWNER) {b->ignored++; return BmIgnored;}
    const uint32_t type = le32(data + 4), opcode = le32(data + 8);
    if (opcode == SHENG_BATTMGR_OP_NOTIFICATION) {
        b->notifications++;
        sheng_battmgr_refresh(b, 0);
        return BmNotified;
    }
    if (type != SHENG_BATTMGR_TYPE_REQUEST) {b->ignored++; return BmIgnored;}
    if (opcode == SHENG_BATTMGR_OP_REQUEST_NOTIFICATION) {b->enabled = 1; return BmEnabled;}
    if (opcode == SHENG_BATTMGR_OP_BOARD_SET) {
        if (b->keyboard_in_flight < 0 || length < 24 || le32(data + 12) != SHENG_BATTMGR_KEYBOARD_PLUGIN) {
            b->ignored++; return BmIgnored;
        }
        b->keyboard_result = (int32_t)le32(data + 20);
        if (!b->keyboard_result) {
            b->keyboard_acked = b->keyboard_in_flight;
            b->keyboard_sets++;
            sheng_battmgr_refresh(b, 0);
        } else b->errors++;
        b->keyboard_in_flight = -1;
        return BmAnswer;
    }
    if (opcode == SHENG_BATTMGR_OP_BATTERY_SET) {
        /* Exact length whitelist: 12 (header-only receipt), 16 (hdr+rc), or 24 (hdr+prop+val+rc). */
        if (length != 12u && length != 16u && length != 24u) {b->ignored++; return BmIgnored;}
        if (length == 24u && le32(data + 12) != SHENG_BATTMGR_PROP_CHG_CTRL_LIM) {b->ignored++; return BmIgnored;}
        if (!b->chg_curr_in_flight) {
            if (b->chg_curr_stale_owed > 0u) {
                b->chg_curr_stale_owed--;
                b->chg_curr_needs_readback = 1u;
                b->readback_mask |= (1ull << BmThermalLevel) | (1ull << BmChargeLimitMax);
            }
            b->ignored++;
            return BmIgnored;
        }
        if (b->chg_curr_stale_owed > 0u) {
            /* Late reply after timeout cannot be attributed safely: force GET readback to confirm state. */
            b->chg_curr_stale_owed--;
            b->chg_curr_in_flight = 0u;
            b->chg_curr_acked_valid = 0u;
            b->chg_curr_receipt = 1u;
            b->chg_curr_needs_readback = 1u;
            b->readback_mask |= (1ull << BmThermalLevel) | (1ull << BmChargeLimitMax);
            return BmAnswer;
        }
        if (length == 12u) {
            /* Header-only ACK counts at most as receipt; hardware readback is required to confirm. */
            b->chg_curr_result = 0;
            b->chg_curr_receipt = 1u;
            b->chg_curr_acked_valid = 0u;
            b->chg_curr_needs_readback = 1u;
            b->readback_mask |= (1ull << BmThermalLevel);
            b->chg_curr_in_flight = 0u;
            return BmAnswer;
        }
        const int32_t rc = (length == 24u) ? (int32_t)le32(data + 20) : (int32_t)le32(data + 12);
        b->chg_curr_result = rc;
        if (!rc) {
            b->chg_curr_acked_ua = b->chg_curr_if_ua;
            b->chg_curr_acked_gen = b->chg_curr_if_gen;
            b->chg_curr_acked_valid = 1u;
            b->chg_curr_receipt = 1u;
            b->chg_curr_needs_readback = 1u;
            b->chg_curr_sets++;
        } else {
            b->chg_curr_acked_valid = 0u;
            b->chg_curr_receipt = 0u;
            b->chg_curr_needs_readback = 1u;
            b->errors++;
        }
        b->readback_mask |= (1ull << BmThermalLevel);
        b->chg_curr_in_flight = 0u;
        return BmAnswer;
    }
    if (opcode == SHENG_BATTMGR_OP_CHG_CTRL_LIMIT_EN) {
        /* Exact length whitelist: 12 (header-only receipt), 16 (hdr+rc), or 24 (hdr+...+rc). */
        if (length != 12u && length != 16u && length != 24u) {b->ignored++; return BmIgnored;}
        if (!b->chg_ctrl_in_flight) {
            if (b->chg_ctrl_stale_owed > 0u) {
                b->chg_ctrl_stale_owed--;
                b->chg_ctrl_needs_readback = 1u;
                if (b->qti_ids)
                    b->readback_mask |= (1ull << BmChgCtrlEn) | (1ull << BmChgCtrlStart) | (1ull << BmChgCtrlEnd);
            }
            b->ignored++;
            return BmIgnored;
        }
        if (b->chg_ctrl_stale_owed > 0u) {
            /* Late reply after timeout cannot be attributed safely: force readback. */
            b->chg_ctrl_stale_owed--;
            b->chg_ctrl_in_flight = 0u;
            b->chg_ctrl_acked_valid = 0u;
            b->chg_ctrl_receipt = 1u;
            b->chg_ctrl_needs_readback = 1u;
            if (b->qti_ids)
                b->readback_mask |= (1ull << BmChgCtrlEn) | (1ull << BmChgCtrlStart) | (1ull << BmChgCtrlEnd);
            return BmAnswer;
        }
        if (length == 12u) {
            /* Header-only ACK counts at most as receipt; readback required for confirmation. */
            b->chg_ctrl_result = 0;
            b->chg_ctrl_receipt = 1u;
            b->chg_ctrl_acked_valid = 0u;
            b->chg_ctrl_needs_readback = 1u;
            if (b->qti_ids)
                b->readback_mask |= (1ull << BmChgCtrlEn) | (1ull << BmChgCtrlStart) | (1ull << BmChgCtrlEnd);
            b->chg_ctrl_in_flight = 0u;
            return BmAnswer;
        }
        const int32_t rc = (length == 24u) ? (int32_t)le32(data + 20) : (int32_t)le32(data + 12);
        b->chg_ctrl_result = rc;
        if (!rc) {
            b->chg_ctrl_acked_enable = b->chg_ctrl_if_enable;
            b->chg_ctrl_acked_target = b->chg_ctrl_if_target;
            b->chg_ctrl_acked_delta = b->chg_ctrl_if_delta;
            b->chg_ctrl_acked_gen = b->chg_ctrl_if_gen;
            b->chg_ctrl_acked_valid = 1u;
            b->chg_ctrl_receipt = 1u;
            b->chg_ctrl_needs_readback = b->qti_ids ? 1u : 0u;
            b->chg_ctrl_sets++;
        } else {
            b->chg_ctrl_acked_valid = 0u;
            b->chg_ctrl_receipt = 0u;
            b->chg_ctrl_needs_readback = b->qti_ids ? 1u : 0u;
            b->errors++;
        }
        if (b->qti_ids)
            b->readback_mask |= (1ull << BmChgCtrlEn) | (1ull << BmChgCtrlStart) | (1ull << BmChgCtrlEnd);
        b->chg_ctrl_in_flight = 0u;
        return BmAnswer;
    }
    if (opcode == SHENG_BATTMGR_OP_USB_SET) {
        if (!b->limit_in_flight || length < 24 || le32(data + 12) != 5) {b->ignored++; return BmIgnored;}
        b->limit_result = (int32_t)le32(data + 20);
        if (!b->limit_result) b->limit_sets++;
        b->limit_in_flight = 0;
        sheng_battmgr_refresh(b, 0);  /* read the limit back */
        return BmAnswer;
    }
    const uint8_t fld = (b->readback_field != NO_CYCLE) ? b->readback_field : b->cursor;
    if (fld == NO_CYCLE || fld >= BmFields || !b->in_flight || length < 24) {b->ignored++; return BmIgnored;}
    const uint32_t property = le32(data + 12), value = le32(data + 16), result = le32(data + 20);
    if (opcode != kFields[fld].opcode || property != property_of(b, fld)) {b->ignored++; return BmIgnored;}  /* wuji: qti_ids */
    b->responses++;
    if (result) {
        b->errors++;
        b->valid &= ~(1ull << fld);
        if (fld == BmChgCtrlEnd) b->chg_ctrl_needs_readback = 0u;
    } else {
        b->value[fld] = (int32_t)value;
        b->valid |= 1ull << fld;
        b->charge_known |= (1ull << fld) & ((1ull << BmStatus) | (1ull << BmUsbOnline));
        if (fld == BmThermalLevel) b->chg_curr_needs_readback = 0u;
        if (fld == BmChgCtrlEnd) b->chg_ctrl_needs_readback = 0u;
    }
    if (b->readback_field != NO_CYCLE) {
        b->readback_field = NO_CYCLE;
        b->in_flight = 0;
        return BmAnswer;
    }
    advance(b);
    return finish(b) ? BmCycleDone : BmAnswer;
}

/* POWER_SUPPLY_USB_TYPE (unknown 0, SDP 1, DCP 2, CDP 3, ACA 4, C 5, PD 6, PD_DRP 7, PD_PPS 8) to the kIOPSFamilyCode values (the
 * USB family's error space, 0xe0004000 + n: host 0, dedicated charging port 4, downstream charging port 5, unknown 7, Type-C 9, PD 10). */
static uint32_t family(int type)
{
    switch (type) {
    case 1: return 0xe0004000u;
    case 2: return 0xe0004004u;
    case 3: return 0xe0004005u;
    case 5: return 0xe0004009u;
    case 6: case 7: case 8: return 0xe000400au;
    default: return 0xe0004007u;
    }
}

void sheng_battmgr_snapshot(const ShengBattmgr *b, ShengBatterySnapshot *s)
{
#define HAS(f) (((b->valid | b->charge_known) >> (f)) & 1ull)
#define V(f) (b->value[(f)])
    const int status = HAS(BmStatus) ? V(BmStatus) : 0;  /* POWER_SUPPLY_STATUS: 1 charging, 2 discharging, 3 not charging, 4 full */
    s->present = HAS(BmPresent) ? V(BmPresent) != 0 : HAS(BmCapacity);
    s->external_known = HAS(BmUsbOnline);
    s->status_known = HAS(BmStatus);
    s->external = HAS(BmUsbOnline) && V(BmUsbOnline) != 0;
    const int gauges = HAS(BmGauge1Remaining) && HAS(BmGauge1Full) && HAS(BmGauge2Remaining) && HAS(BmGauge2Full);
    const int64_t remaining = gauges ? (int64_t)(uint32_t)V(BmGauge1Remaining) + (uint32_t)V(BmGauge2Remaining) : 0;
    const int64_t full = gauges ? (int64_t)(uint32_t)V(BmGauge1Full) + (uint32_t)V(BmGauge2Full) : 0;
    int percent = full > 0 ? (int)((remaining * 100 + full / 2) / full) : HAS(BmCapacity) ? (V(BmCapacity) + 50) / 100 : 0;
    s->percent = percent < 0 ? 0 : percent > 100 ? 100 : percent;
    s->charge_known = full > 0 || HAS(BmCapacity);
    s->charging = s->external && status == 1;
    s->fully_charged = s->external && (status == 4 || s->percent == 100);
    s->critical = s->present && s->external_known && !s->external && s->percent <= 2;
    s->voltage_mv = HAS(BmVoltage) ? V(BmVoltage) / 1000 : 0;
    if (HAS(BmCurrent)) {
        /* Widen before negation to avoid UB on INT32_MIN and reject bogus sentinel readings (>50 A). */
        const int64_t raw_ua = (int64_t)V(BmCurrent);
        s->current_ma = (raw_ua >= -50000000ll && raw_ua <= 50000000ll) ? (int)(-raw_ua / 1000ll) : 0;
    } else {
        s->current_ma = 0;
    }
    /* -40 to 90 C; the firmware answers a fixed out-of-range value when it has no reading */
    s->temperature_valid = HAS(BmTemperature) && V(BmTemperature) >= -4000 && V(BmTemperature) <= 9000;
    s->temperature = s->temperature_valid ? V(BmTemperature) : 0;
    s->raw_mah = gauges && remaining > 0 ? (int)(remaining > 100000 ? remaining / 1000 : remaining)
                                         : HAS(BmCharge) ? V(BmCharge) / 1000 : 0;
    s->full_mah = HAS(BmFull) ? V(BmFull) / 1000 : 0;
    s->design_mah = HAS(BmDesign) ? V(BmDesign) / 1000 : 0;
    s->cycles = HAS(BmCycles) ? V(BmCycles) : 0;
    /* The gauge reports times in seconds, and a negative or huge value when it has none. */
    s->time_to_empty_min = HAS(BmTimeToEmpty) && V(BmTimeToEmpty) > 0 && V(BmTimeToEmpty) < 100 * 3600 ? V(BmTimeToEmpty) / 60 : -1;
    s->time_to_full_min = HAS(BmTimeToFull) && V(BmTimeToFull) > 0 && V(BmTimeToFull) < 100 * 3600 ? V(BmTimeToFull) / 60 : -1;
    if (s->external) {
        int adapter = HAS(BmUsbAdapter) && V(BmUsbAdapter) > 0 ? V(BmUsbAdapter) : HAS(BmUsbType) ? V(BmUsbType) : 0;
        if (adapter < 6 && HAS(BmRealType) && V(BmRealType) >= 6 && V(BmRealType) <= 8) adapter = V(BmRealType);
        s->adapter_family = family(adapter);
        s->adapter_mv = HAS(BmUsbVoltage) ? V(BmUsbVoltage) / 1000 : 0;
        s->adapter_ma = HAS(BmUsbMax) && V(BmUsbMax) > 0 ? V(BmUsbMax) / 1000 : HAS(BmUsbCurrent) ? V(BmUsbCurrent) / 1000 : 0;
        if (s->adapter_mv < 0) s->adapter_mv = 0;
        if (s->adapter_ma < 0) s->adapter_ma = -s->adapter_ma;
        const int measured_watts = (int)(((int64_t)s->adapter_mv * s->adapter_ma + 500000) / 1000000);
        const int verified_pd = adapter >= 6 && adapter <= 8 && HAS(BmPdVerified) && V(BmPdVerified) != 0;
        s->adapter_watts = HAS(BmPowerMax) && V(BmPowerMax) > 0 && (verified_pd || measured_watts <= 0)
            ? V(BmPowerMax) : measured_watts;
    } else {
        s->adapter_family = 0;
        s->adapter_mv = s->adapter_ma = s->adapter_watts = 0;
    }
#undef HAS
#undef V
}
