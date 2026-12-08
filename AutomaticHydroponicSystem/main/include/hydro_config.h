#ifndef HYDRO_CONFIG_H
#define HYDRO_CONFIG_H

/*
 * Settings the mobile app can change through the server: only the pH/TDS
 * target ranges. Pump/light timings and dosing amounts are fixed in main.cpp.
 * Loaded from flash (NVS) at boot, so the last settings survive reboots and
 * keep being used when Wi-Fi or the server is down.
 *
 * Field names match the server's config JSON (server/app/models.py).
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t version;               // config version from the server (0 = built-in defaults)

    float    ph_min;
    float    ph_max;
    int32_t  tds_min;               // ppm
    int32_t  tds_max;               // ppm

} hydro_config_t;

/* Load settings from NVS (or defaults). Call once, after nvs_flash_init(). */
void hydro_config_init(void);

/* Copy the current settings (thread-safe). */
void hydro_config_get(hydro_config_t *out);

/* Increments every time new settings are applied. Tasks compare it to notice changes. */
uint32_t hydro_config_generation(void);

/*
 * Apply settings received from the server as JSON. Fields that are missing
 * keep their current value. On success the settings are saved to NVS.
 * Returns true if applied; otherwise writes a reason into err.
 * *version_out receives the "version" field (0 if absent).
 */
bool hydro_config_apply_json(const char *json, size_t len, uint32_t *version_out,
                             char *err, size_t err_len);

#ifdef __cplusplus
}
#endif

#endif
