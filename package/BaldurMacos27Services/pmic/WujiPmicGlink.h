/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The two USB-C ports as the SOCCP tells of them (WujiPmicGlink.cpp, macOS builds): what is in each, and the display's plug. Port 0 is the
 * middle port on the long side (UCSI connector 1, the only one whose lanes reach the DisplayPort controller), port 1 the tail port. */
#ifndef WUJI_PMIC_GLINK_H
#define WUJI_PMIC_GLINK_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "ShengAdsp.h"
#ifdef __cplusplus
extern "C" {
#endif

struct wuji_typec {
    uint32_t generation;    /* another one: read again since, or changed */
    uint32_t status, rdo;   /* UCSI GET_CONNECTOR_STATUS, words 0 and 1 */
    bool connected;
    uint8_t partner;        /* UCSI: 1 DFP (a computer, a charger), 2 UFP (a device), 3 powered cable, 4 that with a UFP, 5 debug, 6 audio */
    uint8_t mode;           /* UCSI: 1 default current, 2 BC 1.2, 3 PD, 4 1.5 A, 5 3 A */
    bool pd, power_source;  /* we feed the port */
    bool role_known, host;  /* our data role: the partner is a UFP. A role, not a connection: a plain charger has one too */
    bool usb;               /* the partner says that it talks USB. Whether the controller is routed to this port, and has a link, is not known here */
};
/* 0, EINVAL no such port, ENODATA: not read (kern.wuji_typec=2), failed, or anything has happened since: a notice (also altmode's that
 * nothing is connected), a reset, the channel gone, a message lost. Any thread, not an interrupt. */
int wuji_typec_state(unsigned port, struct wuji_typec *out);

struct wuji_dp_link {
    uint32_t generation;    /* another one: something of the below has changed, or an HPD interrupt came. Without the interrupts: only the former */
    uint32_t interrupts;    /* HPD interrupts seen */
    uint8_t orientation;    /* 0 normal, 1 reversed */
    uint8_t pins;           /* 0 nothing plugged, 1 to 6: pin assignment A to F */
    uint8_t lanes;          /* 4 for C and E, 2 for the others, 0 */
    uint8_t mux;
    bool hpd;
    uint32_t connection;    /* another one: in between nothing was plugged in. HPD alone comes and goes on the same one */
};
/* 0, ENODATA: no display that is known of: none since listening began (kern.wuji_dp=1), unplugged, a notice that makes no sense, or an ACK
 * or a message was lost on this connection (then until the next one). */
int wuji_dp_link(struct wuji_dp_link *out);
/* The last notice said that nothing is plugged into the middle port. The USB controller does not say so when a computer's cable is pulled.
 * false: something is, or nothing was heard of it since listening began. */
bool wuji_port0_empty(void);

/* WujiBattery.cpp, which owns the channel. Values as the battery manager has them; valid: bit n for the nth value. */
struct wuji_power {uint32_t asked, cycle, valid; int32_t mv, ma, online, status, usb_type, usb_mv, usb_ma; bool cell;   /* cell: its charge and temperature were read in this cycle too, and no older answer can be among them */
                   uint32_t connection;};               /* the one it was asked on */
uint32_t wuji_pmic_connection(void);
void wuji_battery_cycle(uint32_t number);           /* a whole new cycle; the reading after it has asked >= number */
void wuji_pmic_power(const struct wuji_power *);
void wuji_pmic_start(void);                         /* before the channel is asked for */
void wuji_pmic_channel(ShengAdspChannel *);
void wuji_pmic_state(int up);                       /* these three on the SOCCP's thread */
bool wuji_pmic_receive(const uint8_t *data, uint32_t length);   /* true: not the battery's */
void wuji_pmic_sent(void *context, uint32_t ticket, int result);
void wuji_pmic_lost(void *context);

/* WujiSleep.cpp. idle: no command is on, nothing of ours is in a queue, and no answer is due. ask: a reading of a cycle that begins now;
 * answered: 1 it is in, with charge, voltage, temperature and outer power, all of this connection; -1 it is in, but not whole; 0 not yet. ask gives 0
 * without a battery channel. */
bool wuji_pmic_idle(void);
uint32_t wuji_pmic_ask(void);
int wuji_pmic_answered(uint32_t number);
/* The battery's last cycle: charge (%) and temperature (0.01 C), both read in it as were voltage and outer power, and its age in seconds. low: under
 * 3.6 V in it, or the low-battery guard is at work now. -1: no battery on this image; -2: that cycle lacked one of the four, or there was none on this
 * connection yet; the values say nothing then. */
struct wuji_cell {int32_t percent, temperature; bool low;};
int32_t wuji_battery_cell(struct wuji_cell *cell);

/* BootDiagExport.c: kern.wuji_typec, kern.wuji_dp. The commands wait for what they started; errno. EBUSY of kern.wuji_typec: another
 * command, or an answer is still due from one that ran out, which only the next connection settles if it never comes. */
int wuji_typec_command(int value);
int wuji_dp_command(int value);
size_t wuji_typec_text(char *text, size_t room);    /* bytes with the final 0 */
size_t wuji_dp_text(char *text, size_t room);

/* Register reads that need somebody's clocks (the census) against whoever stops clocks or domains: the panel's standby, the machine's sleep.
 * The one who stops takes the permit, stops, and gives it back when the clocks run again or what he has stopped is known elsewhere
 * (wuji_display_on). Takers count; threads only, no lock held that wuji_display_on or wuji_usb_hold takes. A read is over in microseconds.
 * take: 0, or ETIMEDOUT: a read is still on, nothing is held, and nothing may be stopped. */
int wuji_clocks_take(uint32_t ms);
void wuji_clocks_give(void);
bool wuji_display_on(void);                         /* WujiDisplayStandby.cpp: known to be on, and nobody wants it off */
/* What the middle port's plug leads to, against two who switch it over at the same moment: the display's side (the QMP PHY's common part, its
 * lanes, the AUX switch) and USB's (the controller's role and the clock it takes for PIPE). Only while switching: afterwards both run side by side.
 * Threads only, and no lock held. take: 0, or ETIMEDOUT: the other side is at it, try again later. The first host role of a boot takes seconds. */
int wuji_port0_take(uint32_t ms);
void wuji_port0_give(void);
/* WujiUsb.cpp. hold(true): the port is served, and until hold(false) nobody takes the controller's clocks, reset or domain away: no round of
 * kern.wuji_usbhost starts, and whoever stops the port, also after an error, first sees to it that no hold is given any more and then waits for
 * the one that is out. false: nothing is held, and there is nothing to let go. The holder has the census' own permit already (wuji_clocks_take
 * fails meanwhile) and gives that back last; it only reads registers, a few microseconds, without sleeping, logging or a lock. hold(false) must
 * always be taken, also when the port is not served any more. read: only with the hold, through its own windows. */
bool wuji_usb_hold(bool hold);
uint32_t wuji_usb_read(uint32_t at);
#ifdef __cplusplus
}
#endif
#endif
