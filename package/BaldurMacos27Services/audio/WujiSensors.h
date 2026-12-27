/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* wuji's sensors (WujiSensors.c, wuji-f bit 0x40). Callers:
 *   LegacyDisplayProbe.cpp     wuji_sensors_start() once, after wuji_battery_start() (reads the gate only)
 *   the IPC router owner       (WujiSns.c) wuji_sensors_attach() when the DSP announces service 0x190, wuji_sensors_receive() for every
 *                              data packet from it, wuji_sensors_detach() when it goes away, the samples stop or the DSP dies;
 *                              all from its one thread, none blocks
 *   BootDiagExport.c           wuji_sensors_degrees() for kern.wuji_orientation, wuji_sensors_accel for kern.wuji_accel
 *   the future HID device      wuji_sensors_set_sink() for orientation changes (UIDeviceOrientation numbers, WSN_ORIENT_*) */
#ifndef WUJI_SENSORS_H
#define WUJI_SENSORS_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define WUJI_F_SENSORS 0x40u

/* Queues one QMI message to service 0x190 on the DSP's node; 0 when queued. Must not block. */
typedef int (*WujiSensorsSend)(void *context, const uint8_t *message, uint32_t length);
/* An orientation change and the accelerometer sample (x, y, z in mm/s^2, display frame) that decided it. */
typedef void (*WujiSensorsSink)(void *context, uint32_t orientation, const int32_t *accel_mms2);

void wuji_sensors_start(void);
int wuji_sensors_attach(WujiSensorsSend send, void *context);
void wuji_sensors_detach(void);
void wuji_sensors_receive(const uint8_t *data, uint32_t length);
/* Asks for the wanted sensors' SUIDs again: the DSP knows a sensor only once it has read its registry. */
void wuji_sensors_lookup(void);
/* Whether the accelerometer has been told to stream. */
int wuji_sensors_streaming(void);
/* Tells the DSP to stop every stream (the owner's thread, before the machine sleeps); wuji_sensors_detach and the next attach start them
 * again. 0: queued, or nothing streams. quieted: the DSP has said yes to each of them (from any thread). */
int wuji_sensors_quiet(void);
int wuji_sensors_quieted(void);
/* As quiet, for the dark: the direction is unknown from here on, whatever is still under way. resting (any thread): until the detach. */
int wuji_sensors_rest(void);
int wuji_sensors_resting(void);
/* The display rotation the tablet is held for: 0/90/180/270, -1 unknown (off, no samples, flat since the start). */
int32_t wuji_sensors_degrees(void);
/* The sensor -> display frame (WUJI_AXES_*), and the orientation decided anew. */
#define WUJI_AXES_SWAP_XY 1u
#define WUJI_AXES_NEGATE_X 2u         /* after the swap */
#define WUJI_AXES_NEGATE_Y 4u
void wuji_sensors_set_axes(uint32_t axes);
void wuji_sensors_set_sink(WujiSensorsSink sink, void *context);

extern volatile int32_t wuji_sensors_stats[16];
extern volatile int32_t wuji_sensors_accel[4];
extern volatile int32_t wuji_sensors_lux[2];
extern volatile uint32_t wuji_sensors_orientation;

#ifdef __cplusplus
}
#endif
#endif
