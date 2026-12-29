/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The battery manager the audio DSP runs (PMIC GLINK, channel "PMIC_RTR_ADSP_APPS"): messages start with a 12-byte header (owner, type,
 * opcode); a property read is a request {battery 0, property, 0} answered by {property, value, result}; the DSP also sends notifications
 * when something changed. This is the message codec, the refresh cycle (one request in flight, the next one only when it is answered
 * or the owner's timer gives up on it) and the mapping to what iOS reads from a power source. No I/O, no waits: the owner sends the
 * bytes and feeds back what arrives. Charging itself stays with the DSP firmware; settings written here are keyboard attachment and the USB input current
 * limit on a computer's port, which the firmware keeps low until the host side asks for more (as a USB device stack does once the
 * port configured it). */
#ifndef SHENG_BATTMGR_H
#define SHENG_BATTMGR_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define SHENG_BATTMGR_OWNER 32778u  /* the battery manager; 32779 is the USB-C port manager on the same channel */
#define SHENG_BATTMGR_TYPE_REQUEST 1u
#define SHENG_BATTMGR_TYPE_NOTIFY 2u
#define SHENG_BATTMGR_OP_REQUEST_NOTIFICATION 0x04u
#define SHENG_BATTMGR_OP_NOTIFICATION 0x07u
#define SHENG_BATTMGR_OP_BATTERY_GET 0x30u
#define SHENG_BATTMGR_OP_BATTERY_SET 0x31u
#define SHENG_BATTMGR_OP_USB_GET 0x32u
#define SHENG_BATTMGR_OP_USB_SET 0x33u
#define SHENG_BATTMGR_OP_CHG_CTRL_LIMIT_EN 0x48u
#define SHENG_BATTMGR_OP_BOARD_GET 0x50u  /* the board's own properties, same request and answer shape: fuel gauges, charger state */
#define SHENG_BATTMGR_OP_BOARD_SET 0x51u
#define SHENG_BATTMGR_PROP_CHG_CTRL_LIM 10u      /* BATT_CHG_CTRL_LIM (uA), Qualcomm & vendor layouts */
#define SHENG_BATTMGR_PROP_CHG_CTRL_LIM_MAX 11u  /* BATT_CHG_CTRL_LIM_MAX (uA), Qualcomm & vendor layouts */
#define SHENG_BATTMGR_PROP_CHG_CTRL_EN 24u       /* BATT_CHG_CTRL_EN (QTI standard numbering) */
#define SHENG_BATTMGR_PROP_CHG_CTRL_START 25u    /* BATT_CHG_CTRL_START_THR (QTI standard numbering) */
#define SHENG_BATTMGR_PROP_CHG_CTRL_END 26u      /* BATT_CHG_CTRL_END_THR (QTI standard numbering) */
#define SHENG_BATTMGR_KEYBOARD_PLUGIN 0xe4u
#define SHENG_BATTMGR_REQUEST_BYTES 24u
#define SHENG_BATTMGR_ENABLE_BYTES 28u

/* The fields one refresh reads, in order (at most 64: valid has a bit per field). */
enum {
    BmStatus, BmPresent, BmCapacity, BmVoltage, BmCurrent, BmTemperature, BmCharge, BmUsbOnline, BmUsbType, BmUsbVoltage,
    BmUsbCurrent, BmTimeToEmpty, BmTimeToFull, BmGauge1Remaining, BmGauge1Full, BmGauge2Remaining, BmGauge2Full, BmFull, BmDesign,
    BmCycles,
    /* the charger's state: port type as charger detection saw it, input current limit and the most the port offers (uA), charge type,
     * thermal level / BATT_CHG_CTRL_LIM, the charge current the charger runs, the board's view of the adapter (type, watts, PD
     * authenticated), battery authentication of both cells, input suspended, BATT_CHG_CTRL_LIM_MAX & charge control readback (qti_ids) */
    BmUsbAdapter, BmUsbLimit, BmUsbMax, BmChargeType, BmThermalLevel, BmChargeCurrent, BmRealType, BmPowerMax, BmPdVerified,
    BmAuthentic, BmSlaveAuthentic, BmInputSuspend, BmChargeLimitMax, BmChgCtrlEn, BmChgCtrlStart, BmChgCtrlEnd, BmFields
};

typedef struct {
    int32_t value[BmFields];
    uint64_t valid;               /* bit per field in the latest refresh */
    uint64_t charge_known;        /* last successful status/USB-online readings survive transient errors */
    uint64_t readback_mask;       /* targeted high-priority GET readback mask (e.g. after SET or during shutdown) */
    uint8_t cursor, readback_field, in_flight, enabled, slow_due;
    uint32_t cycles_done, responses, notifications, errors, timeouts, ignored;
    uint32_t refresh_wanted;      /* a notification asked for a new cycle while one ran */
    /* wuji: the firmware is Qualcomm's own battery charger (Lenovo's build on the SOCCP, DT qcom,battery-charger), not Xiaomi's: the
     * battery properties are the common list (no charge current at 12, so temperature is 12 and every later one is one lower, as
     * Linux's qcom_battmgr.c numbers them) and there is no board owner opcode 0x50. Set by the owner after init; 0 is sheng's board. */
    uint8_t qti_ids;
    int last_timeout;             /* the field the last timeout skipped, -1 none */
    /* the input current limit on a computer's port: what a standard port (SDP) gets, 0 to leave the firmware's; the port type the
     * tries count for; the value due to be sent, the one in flight, tries for this port type, sets the firmware took, the last result
     * (the firmware's, or -60 timed out) */
    uint32_t sdp_limit_ua;
    int32_t limit_port;
    uint32_t limit_due, limit_in_flight, limit_tries, limit_sets;
    int32_t limit_result;
    int8_t keyboard_wanted, keyboard_acked, keyboard_in_flight; /* -1 unknown/none, 0 detached, 1 attached */
    uint8_t keyboard_tries;
    uint32_t keyboard_sets;
    int32_t keyboard_result;
    /* Charge control threshold write (BATTMGR_CHG_CTRL_LIMIT_EN 0x48: enable, target_soc, delta_soc). */
    uint8_t chg_ctrl_due, chg_ctrl_in_flight;
    uint8_t chg_ctrl_enable, chg_ctrl_target_soc, chg_ctrl_delta_soc;
    uint8_t chg_ctrl_if_enable, chg_ctrl_if_target, chg_ctrl_if_delta;
    uint32_t chg_ctrl_gen, chg_ctrl_if_gen, chg_ctrl_acked_gen;
    uint8_t chg_ctrl_acked_valid, chg_ctrl_acked_enable, chg_ctrl_acked_target, chg_ctrl_acked_delta;
    uint8_t chg_ctrl_receipt, chg_ctrl_needs_readback, chg_ctrl_stale_owed;
    uint32_t chg_ctrl_sets;
    int32_t chg_ctrl_result;
    /* Fast-charge current limit write (BATTMGR_BAT_PROPERTY_SET 0x31, BATT_CHG_CTRL_LIM=10, uA). */
    uint8_t chg_curr_due, chg_curr_in_flight, chg_curr_acked_valid;
    uint8_t chg_curr_receipt, chg_curr_needs_readback, chg_curr_stale_owed;
    uint32_t chg_curr_ua, chg_curr_if_ua, chg_curr_acked_ua;
    uint32_t chg_curr_gen, chg_curr_if_gen, chg_curr_acked_gen;
    uint32_t chg_curr_sets;
    int32_t chg_curr_result;
} ShengBattmgr;

/* What a power source shows. Temperatures are hundredths of a degree Celsius, as the firmware reports them. The charge comes from the
 * board's two fuel gauges (remaining over full, both summed) when they answer, else from the battery's capacity property; the board
 * reports the current with discharge positive, the power source with charge positive. */
typedef struct {
    int present, external, charging, fully_charged, critical;
    int percent;                  /* 0..100 */
    int charge_known;             /* percent comes from a reading, not a default */
    int external_known, status_known; /* unknown charger state must not publish a disconnect */
    int voltage_mv, current_ma;   /* current: positive while the battery takes charge */
    int temperature, temperature_valid;  /* valid: a reading in the range a battery can have */
    int raw_mah, full_mah, design_mah, cycles;
    int time_to_empty_min, time_to_full_min;  /* -1 unknown */
    uint32_t adapter_family;      /* kIOPSFamilyCode value, 0 when no adapter */
    int adapter_mv, adapter_ma, adapter_watts;
} ShengBatterySnapshot;

enum {BmIgnored = 0, BmAnswer = 1, BmCycleDone = 2, BmNotified = 3, BmEnabled = 4};

void sheng_battmgr_init(ShengBattmgr *b);
/* Queue the latest cover state. Calls are serialized by the battery work loop. */
void sheng_battmgr_keyboard(ShengBattmgr *b, int attached);
/* The notification enable request (sent once the channel is up). */
uint32_t sheng_battmgr_enable_request(uint8_t out[SHENG_BATTMGR_ENABLE_BYTES]);
/* Starts a refresh cycle (no effect while one runs: it is remembered and runs after). slow: also the fields that hardly change. */
void sheng_battmgr_refresh(ShengBattmgr *b, int slow);
/* The next request: the latest keyboard state, a due input current limit, or the running cycle's next field; 0 when nothing is to be
 * sent now (one in flight, or nothing due). */
uint32_t sheng_battmgr_next(ShengBattmgr *b, uint8_t out[SHENG_BATTMGR_REQUEST_BYTES]);
/* The owner's request timer ran out: the field is skipped (a limit set counts as tried). */
void sheng_battmgr_timeout(ShengBattmgr *b);
/* A message from the channel; returns one of the Bm* results. */
int sheng_battmgr_receive(ShengBattmgr *b, const uint8_t *data, uint32_t length);
/* The power source values from the fields read so far. */
void sheng_battmgr_snapshot(const ShengBattmgr *b, ShengBatterySnapshot *s);
/* Non-zero while any read or write request is awaiting a response. */
int sheng_battmgr_busy(const ShengBattmgr *b);
/* Send failed locally (e.g. GLINK queue full): clear in-flight state immediately instead of waiting for timeout. */
void sheng_battmgr_send_failed(ShengBattmgr *b);
/* Queue or replace a BATTMGR_CHG_CTRL_LIMIT_EN (0x48) threshold update; invalidates previous ACK. */
void sheng_battmgr_set_chg_ctrl(ShengBattmgr *b, uint8_t enable, uint8_t target_soc, uint8_t delta_soc, uint32_t gen);
/* Cancel an unsent queued 0x48 write. */
void sheng_battmgr_cancel_chg_ctrl(ShengBattmgr *b);
/* Queue or replace a BATTMGR_BAT_PROPERTY_SET (0x31, BATT_CHG_CTRL_LIM=10) fast-charge current limit update (uA); invalidates previous ACK. */
void sheng_battmgr_set_chg_current(ShengBattmgr *b, uint32_t ua, uint32_t gen);
/* Cancel an unsent queued 0x31 write. */
void sheng_battmgr_cancel_chg_current(ShengBattmgr *b);
/* Queue high-priority targeted GET readbacks for the bits set in mask (e.g. BmThermalLevel, BmChargeLimitMax, BmChgCtrl*). */
void sheng_battmgr_request_readback(ShengBattmgr *b, uint64_t mask);
/* Encode standalone 24-byte control requests. */
uint32_t sheng_battmgr_encode_chg_ctrl(uint8_t out[SHENG_BATTMGR_REQUEST_BYTES],
                                       uint8_t enable, uint8_t target_soc, uint8_t delta_soc);
uint32_t sheng_battmgr_encode_chg_current(uint8_t out[SHENG_BATTMGR_REQUEST_BYTES], uint32_t ua);

#ifdef __cplusplus
}
#endif
#endif
