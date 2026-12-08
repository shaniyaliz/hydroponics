#ifndef HYDRO_MQTT_H
#define HYDRO_MQTT_H

/*
 * Connection to the cloud server over MQTT.
 *
 * Topics (<id> = CONFIG_HYDRO_DEVICE_ID):
 *   hydro/<id>/status       -> "online" / "offline" (retained; offline is the last will)
 *   hydro/<id>/telemetry    -> sensor readings every CONFIG_HYDRO_TELEMETRY_PERIOD_S
 *   hydro/<id>/events       -> dosing, pump, light and error events
 *   hydro/<id>/config       <- settings from the app (retained), applied via hydro_config
 *   hydro/<id>/config/ack   -> {"version":N,"ok":true|false,"error":"..."}
 *
 * Camera board (separate ESP32-S3, same tank id):
 *   hydro/<id>/camera/request -> {"id":N}  "take a picture now" (only sent while
 *                                no motor is running)
 *   hydro/<id>/camera/done    <- {"id":N,"ok":true|false}  picture sent / failed
 *   hydro/<id>/camera/status  <- "online" / "offline" (retained)
 *   hydro/<id>/camera         (the JPEG itself, camera -> server; not read here)
 *
 * The app only monitors: there are no remote controls (no cmd topic).
 *
 * Nothing here blocks the control tasks: events are put in a queue that the
 * wireless task (priority 2) sends, and are dropped while the server is
 * unreachable.
 */

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Connect to the broker and start sending readings. Safe to call on every
 * IP event; only the first call does anything (the client reconnects itself). */
void hydro_mqtt_start(void);

bool hydro_mqtt_connected(void);

/* Report an event. extra_json is extra JSON fields without braces, e.g.
 * "\"pump\":\"ph_up\",\"ms\":10", or NULL. */
void hydro_mqtt_event(const char *type, const char *extra_json);

/* Send a log message as a "log" event (printf-style, max ~140 chars).
 * Only sent when CONFIG_HYDRO_SEND_LOGS is on; turn it off for the final
 * product so users only see readings, events and alerts. */
void hydro_mqtt_logf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* True while the camera board is connected to the server. */
bool hydro_mqtt_camera_online(void);

/* Ask the camera board for a picture and wait until it says it's done.
 * Blocks for up to timeout_ms. Returns true if the camera sent a picture.
 * The caller makes sure no motor is running (and none starts) meanwhile. */
bool hydro_mqtt_request_picture(uint32_t timeout_ms);

/* In main.cpp: the app confirmed water was added (message on hydro/<id>/maintenance). */
void hydro_water_refilled(void);

#ifdef __cplusplus
}
#endif

#endif
