#include <string.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "nvs.h"
#include "cJSON.h"

#include "../include/hydro_config.h"

static const char *TAG = "CONFIG";

#define NVS_NAMESPACE   "hydro"
#define NVS_KEY         "cfg"

/*
 * Built-in pH/TDS ranges. Settings sent from the app replace these and are
 * kept in flash. (Timings and dosing are fixed in main.cpp, not settable.)
 */
static const hydro_config_t DEFAULTS = {
    .version = 0,
    .ph_min = 5.5f,
    .ph_max = 6.5f,
    .tds_min = 700,
    .tds_max = 1100,
};

static hydro_config_t s_cfg;
static SemaphoreHandle_t s_lock;
static volatile uint32_t s_generation;

/* Same rules as the server, so a bad value can never reach the control loop. */
static bool validate(const hydro_config_t *c, char *err, size_t err_len)
{
#define CHECK(cond, msg) do { if (!(cond)) { snprintf(err, err_len, "%s", msg); return false; } } while (0)
    CHECK(c->ph_min >= 0 && c->ph_max <= 14, "pH limits must be between 0 and 14");
    CHECK(c->ph_min < c->ph_max, "ph_min must be less than ph_max");
    CHECK(c->tds_min >= 0 && c->tds_max <= 5000, "TDS limits must be between 0 and 5000");
    CHECK(c->tds_min < c->tds_max, "tds_min must be less than tds_max");
#undef CHECK
    return true;
}

static void save_to_nvs(const hydro_config_t *c)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, NVS_KEY, c, sizeof(*c));
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to save settings: %s", esp_err_to_name(err));
    }
}

void hydro_config_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    s_cfg = DEFAULTS;

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        hydro_config_t stored;
        size_t size = sizeof(stored);
        char err[64];
        // Only accept a blob of the exact current layout that passes validation.
        if (nvs_get_blob(h, NVS_KEY, &stored, &size) == ESP_OK &&
            size == sizeof(stored) && validate(&stored, err, sizeof(err))) {
            s_cfg = stored;
        }
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Using settings version %lu (pH %.2f-%.2f, TDS %ld-%ld)",
             (unsigned long)s_cfg.version, s_cfg.ph_min, s_cfg.ph_max,
             (long)s_cfg.tds_min, (long)s_cfg.tds_max);
}

void hydro_config_get(hydro_config_t *out)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_cfg;
    xSemaphoreGive(s_lock);
}

uint32_t hydro_config_generation(void)
{
    return s_generation;
}

static void read_float(const cJSON *root, const char *name, float *field)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(root, name);
    if (cJSON_IsNumber(item)) *field = (float)item->valuedouble;
}

static void read_int(const cJSON *root, const char *name, int32_t *field)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(root, name);
    if (cJSON_IsNumber(item)) *field = (int32_t)item->valuedouble;
}

bool hydro_config_apply_json(const char *json, size_t len, uint32_t *version_out,
                             char *err, size_t err_len)
{
    *version_out = 0;
    cJSON *root = cJSON_ParseWithLength(json, len);
    if (!cJSON_IsObject(root)) {
        cJSON_Delete(root);
        snprintf(err, err_len, "settings are not valid JSON");
        return false;
    }

    hydro_config_t next;
    hydro_config_get(&next);

    const cJSON *ver = cJSON_GetObjectItemCaseSensitive(root, "version");
    if (cJSON_IsNumber(ver) && ver->valuedouble >= 0) {
        *version_out = (uint32_t)ver->valuedouble;
    }

    read_float(root, "ph_min", &next.ph_min);
    read_float(root, "ph_max", &next.ph_max);
    read_int(root, "tds_min", &next.tds_min);
    read_int(root, "tds_max", &next.tds_max);
    cJSON_Delete(root);

    if (!validate(&next, err, err_len)) {
        ESP_LOGW(TAG, "Rejected settings v%lu: %s", (unsigned long)*version_out, err);
        return false;
    }
    next.version = *version_out;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool changed = memcmp(&next, &s_cfg, sizeof(next)) != 0;
    s_cfg = next;
    xSemaphoreGive(s_lock);

    if (changed) {
        save_to_nvs(&next);
        s_generation++;
    }
    ESP_LOGI(TAG, "Applied settings v%lu (pH %.2f-%.2f, TDS %ld-%ld)%s",
             (unsigned long)next.version, next.ph_min, next.ph_max,
             (long)next.tds_min, (long)next.tds_max, changed ? "" : " (unchanged)");
    return true;
}
