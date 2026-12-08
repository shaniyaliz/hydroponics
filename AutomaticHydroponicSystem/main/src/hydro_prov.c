/*
 * Wi-Fi setup from the phone app over Bluetooth (BLE).
 *
 *  - No Wi-Fi saved yet: the board advertises as "HYDRO_xxxxxx" and waits for
 *    the app to send the network name and password (encrypted, protected by the
 *    setup code CONFIG_HYDRO_PROV_POP). They are saved in flash, so this happens once.
 *  - Wi-Fi saved: the board just connects. After that the app talks to it
 *    through the cloud server, not Bluetooth.
 *  - Saved network unreachable for CONFIG_HYDRO_PROV_REOPEN_AFTER_S: Bluetooth
 *    setup opens again (e.g. the tank moved to a new house) while it keeps
 *    retrying the old network. It closes again if the old network comes back.
 *  - Hold the BOOT button (CONFIG_HYDRO_PROV_RESET_GPIO) for 3 s: forget the
 *    Wi-Fi and restart into Bluetooth setup.
 *  - School/work networks (WPA2-Enterprise, e.g. MWireless): the app sends the
 *    network name, username and password to the "hydro-ent" endpoint instead.
 *    They're saved in our own NVS namespace (the Wi-Fi driver doesn't save
 *    enterprise logins) and re-applied at every boot.
 *
 * Uses ESP-IDF's wifi_provisioning manager, so the app can use Espressif's
 * provisioning library (esp-idf-provisioning-android).
 */
#include "sdkconfig.h"

#if CONFIG_HYDRO_BLE_PROVISIONING

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_eap_client.h"
#include "nvs.h"
#include "cJSON.h"
#include "wifi_provisioning/manager.h"
#include "wifi_provisioning/scheme_ble.h"

#include "../include/hydro_prov.h"

static const char *TAG = "WIFI_SETUP";

#define RESET_HOLD_MS     3000
#define STOP_AFTER_UP_MS  5000           // old network back for this long -> close setup
#define RETRY_OLD_MS      30000          // during setup, retry the saved network this often
#define INFO_ENDPOINT     "hydro-info"   // app reads the device ID from here
#define ENT_ENDPOINT      "hydro-ent"    // app sends a WPA2-Enterprise login here
#define ENT_NVS           "hydro_ent"    // where that login is saved
#define ENT_TRIES         6              // connection attempts before reporting failure
#define ENT_RETRY_MS      3000           // pause between attempts (Bluetooth shares the radio)

static volatile bool s_connected;
static volatile bool s_prov_active;
static volatile bool s_prov_done;        // manager finished; deinit from our task
static volatile bool s_cred_recv;        // the app sent a network during this setup
static bool s_have_saved_wifi;
static int64_t s_disconnected_since_us;
static int64_t s_connected_since_us;
static char s_service_name[16];

/* Enterprise login sent from the app, while it is being tried. */
static volatile bool s_ent_pending;
static volatile int s_ent_tries;
static volatile int s_ent_fail_reason;   // last disconnect reason, 0 = none yet
static int64_t s_ent_up_since_us;
static int64_t s_ent_retry_at_us;        // setup_task reconnects at this time, 0 = none

/* Replies to the app with this tank's ID so it can find it on the server. */
static esp_err_t info_handler(uint32_t session_id, const uint8_t *inbuf, ssize_t inlen,
                              uint8_t **outbuf, ssize_t *outlen, void *priv)
{
    char resp[96];
#if CONFIG_HYDRO_MQTT_ENABLE
    snprintf(resp, sizeof(resp), "{\"device_id\":\"%s\"}", CONFIG_HYDRO_DEVICE_ID);
#else
    snprintf(resp, sizeof(resp), "{}");
#endif
    *outbuf = (uint8_t *)strdup(resp);
    if (*outbuf == NULL) return ESP_ERR_NO_MEM;
    *outlen = strlen(resp);
    return ESP_OK;
}

/* Turns on WPA2-Enterprise (PEAP / MSCHAPv2, which is what MWireless uses)
 * with this login. domain: the RADIUS server's certificate name to check
 * against the built-in public CA list, or "" to skip the check. */
static void ent_apply(const char *user, const char *pass, const char *domain)
{
    esp_eap_client_set_identity((const uint8_t *)user, strlen(user));
    esp_eap_client_set_username((const uint8_t *)user, strlen(user));
    esp_eap_client_set_password((const uint8_t *)pass, strlen(pass));
    esp_eap_client_set_eap_methods(ESP_EAP_TYPE_PEAP);
    if (domain[0]) {
        esp_eap_client_use_default_cert_bundle(true);
        esp_eap_client_set_domain_name(domain);
    } else {
        esp_eap_client_use_default_cert_bundle(false);
        esp_eap_client_set_domain_name(NULL);
    }
    esp_wifi_sta_enterprise_enable();
}

/* Forgets a saved enterprise login (e.g. the app sent a normal home network). */
static void ent_forget(void)
{
    nvs_handle_t h;
    if (nvs_open(ENT_NVS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
    esp_wifi_sta_enterprise_disable();
    esp_eap_client_clear_identity();
    esp_eap_client_clear_username();
    esp_eap_client_clear_password();
}

/* At boot: re-applies the saved enterprise login if the saved network is it. */
static void ent_load(const char *saved_ssid)
{
    nvs_handle_t h;
    if (nvs_open(ENT_NVS, NVS_READONLY, &h) != ESP_OK) return;
    char ssid[33] = "", user[128] = "", pass[128] = "", domain[128] = "";
    size_t n;
    n = sizeof(ssid);   nvs_get_str(h, "ssid", ssid, &n);
    n = sizeof(user);   nvs_get_str(h, "user", user, &n);
    n = sizeof(pass);   nvs_get_str(h, "pass", pass, &n);
    n = sizeof(domain); nvs_get_str(h, "domain", domain, &n);
    nvs_close(h);
    if (ssid[0] && user[0] && strcmp(ssid, saved_ssid) == 0) {
        ESP_LOGI(TAG, "\"%s\" is a school/work network: logging in as %s", ssid, user);
        wifi_config_t wc;
        esp_wifi_get_config(WIFI_IF_STA, &wc);
        wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;      // pick the strongest access point
        wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
        wc.sta.failure_retry_cnt = 2;
        esp_wifi_set_config(WIFI_IF_STA, &wc);
        ent_apply(user, pass, domain);
    }
}

/* Two kinds of request from the app:
 *   {"ssid":"MWireless","username":"...","password":"...","domain":"..."}
 *      -> save, then join. Replies {"ok":true}.
 *   {"status":true}
 *      -> how joining is going: {"state":"connecting"|"connected"|"failed","reason":N} */
static esp_err_t ent_handler(uint32_t session_id, const uint8_t *inbuf, ssize_t inlen,
                             uint8_t **outbuf, ssize_t *outlen, void *priv)
{
    char resp[96];
    cJSON *req = cJSON_ParseWithLength((const char *)inbuf, inlen);
    const char *ssid = req ? cJSON_GetStringValue(cJSON_GetObjectItem(req, "ssid")) : NULL;
    const char *user = req ? cJSON_GetStringValue(cJSON_GetObjectItem(req, "username")) : NULL;
    const char *pass = req ? cJSON_GetStringValue(cJSON_GetObjectItem(req, "password")) : NULL;
    const char *domain = req ? cJSON_GetStringValue(cJSON_GetObjectItem(req, "domain")) : NULL;
    if (!domain) domain = "";

    if (req && cJSON_IsTrue(cJSON_GetObjectItem(req, "status"))) {
        const char *state = s_connected ? "connected"
                          : s_ent_tries >= ENT_TRIES ? "failed" : "connecting";
        snprintf(resp, sizeof(resp), "{\"state\":\"%s\",\"reason\":%d}", state, s_ent_fail_reason);
    } else if (ssid && user && pass && ssid[0] && strlen(ssid) <= 32 && user[0] &&
               strlen(user) < 128 && strlen(pass) < 128 && strlen(domain) < 128) {
        ESP_LOGI(TAG, "Got school/work Wi-Fi \"%s\" (user %s) from the app, connecting...", ssid, user);
        nvs_handle_t h;
        if (nvs_open(ENT_NVS, NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_str(h, "ssid", ssid);
            nvs_set_str(h, "user", user);
            nvs_set_str(h, "pass", pass);
            nvs_set_str(h, "domain", domain);
            nvs_commit(h);
            nvs_close(h);
        }
        wifi_config_t wc = {0};
        memcpy(wc.sta.ssid, ssid, strlen(ssid));
        // Campus networks have many access points: scan them all and pick the
        // strongest, instead of the first one found.
        wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
        wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
        wc.sta.failure_retry_cnt = 2;            // try the next-best access point too
        esp_wifi_disconnect();
        esp_wifi_set_config(WIFI_IF_STA, &wc);   // saved in flash, like a normal network
        ent_apply(user, pass, domain);
        s_cred_recv = true;                      // stop retrying the old network
        s_connected = false;
        s_ent_tries = 0;
        s_ent_fail_reason = 0;
        s_ent_up_since_us = 0;
        s_ent_retry_at_us = 0;
        s_ent_pending = true;
        esp_wifi_connect();
        snprintf(resp, sizeof(resp), "{\"ok\":true}");
    } else {
        snprintf(resp, sizeof(resp), "{\"ok\":false}");
    }
    cJSON_Delete(req);

    *outbuf = (uint8_t *)strdup(resp);
    if (*outbuf == NULL) return ESP_ERR_NO_MEM;
    *outlen = strlen(resp);
    return ESP_OK;
}

/* Arduino's initArduino() frees the Bluetooth memory at boot unless the program
 * says it uses BLE (this overrides Arduino's weak default, which returns false).
 * Without it, starting Bluetooth setup crashes and the board reboots in a loop. */
bool bleInUse(void)
{
    return true;
}

static void start_ble_setup(const char *why)
{
    if (s_prov_active) return;

    wifi_prov_mgr_config_t cfg = {
        .scheme = wifi_prov_scheme_ble,
        // Keep the Bluetooth stack in memory so setup can be reopened later.
        .scheme_event_handler = WIFI_PROV_EVENT_HANDLER_NONE,
    };
    if (wifi_prov_mgr_init(cfg) != ESP_OK) {
        ESP_LOGE(TAG, "Could not start Bluetooth setup");
        return;
    }

    // Fixed service UUID so the app can filter for hydroponic tanks.
    static uint8_t service_uuid[] = {
        0x21, 0x4d, 0x0a, 0x47, 0x9b, 0x3c, 0x4e, 0x2a,
        0x8f, 0x61, 0x73, 0x34, 0x1d, 0x6f, 0x79, 0x48,
    };
    wifi_prov_scheme_ble_set_service_uuid(service_uuid);
    wifi_prov_mgr_endpoint_create(INFO_ENDPOINT);
    wifi_prov_mgr_endpoint_create(ENT_ENDPOINT);

    // Set before starting so wifi.c doesn't fight the manager over connecting.
    s_prov_active = true;
    s_cred_recv = false;
    s_ent_pending = false;
    esp_err_t err = wifi_prov_mgr_start_provisioning(WIFI_PROV_SECURITY_1, CONFIG_HYDRO_PROV_POP,
                                                     s_service_name, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not start Bluetooth setup: %s", esp_err_to_name(err));
        wifi_prov_mgr_deinit();
        s_prov_active = false;
        return;
    }
    wifi_prov_mgr_endpoint_register(INFO_ENDPOINT, info_handler, NULL);
    wifi_prov_mgr_endpoint_register(ENT_ENDPOINT, ent_handler, NULL);
    ESP_LOGW(TAG, "%s. Bluetooth setup is open as \"%s\": use the app to choose a Wi-Fi network.",
             why, s_service_name);
}

static void event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_PROV_EVENT) {
        switch (id) {
        case WIFI_PROV_CRED_RECV: {
            wifi_sta_config_t *sta = (wifi_sta_config_t *)data;
            s_cred_recv = true;
            s_ent_pending = false;
            ent_forget();   // a normal (password) network replaces any school login
            ESP_LOGI(TAG, "Got Wi-Fi \"%s\" from the app, connecting...", (const char *)sta->ssid);
            break;
        }
        case WIFI_PROV_CRED_FAIL: {
            wifi_prov_sta_fail_reason_t *r = (wifi_prov_sta_fail_reason_t *)data;
            ESP_LOGW(TAG, "Could not join that network (%s). Waiting for the app to try again.",
                     *r == WIFI_PROV_STA_AUTH_ERROR ? "wrong password" : "network not found");
            wifi_prov_mgr_reset_sm_state_on_failure();
            break;
        }
        case WIFI_PROV_CRED_SUCCESS:
            s_have_saved_wifi = true;
            ESP_LOGI(TAG, "Wi-Fi set up. Saved for next time.");
            break;
        case WIFI_PROV_END:
            // Can't deinit inside the manager's own event; the setup task does it.
            s_prov_done = true;
            break;
        default:
            break;
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_connected) s_disconnected_since_us = esp_timer_get_time();
        s_connected = false;
        int reason = ((wifi_event_sta_disconnected_t *)data)->reason;
        // ASSOC_LEAVE is our own esp_wifi_disconnect() before trying the new network.
        if (s_ent_pending && s_prov_active && reason != WIFI_REASON_ASSOC_LEAVE) {
            // wifi.c doesn't reconnect while setup is open, so retry here.
            s_ent_fail_reason = reason;
            ESP_LOGW(TAG, "School/work Wi-Fi attempt %d failed (reason %d)", s_ent_tries + 1, reason);
            if (++s_ent_tries < ENT_TRIES) {
                s_ent_retry_at_us = esp_timer_get_time() + ENT_RETRY_MS * 1000LL;
            } else {
                ESP_LOGW(TAG, "Could not join the school/work network (reason %d). "
                         "Waiting for the app to try again.", s_ent_fail_reason);
            }
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        if (!s_connected) s_connected_since_us = esp_timer_get_time();
        s_connected = true;
        if (s_ent_pending) {
            s_have_saved_wifi = true;
            s_ent_up_since_us = esp_timer_get_time();
            ESP_LOGI(TAG, "School/work Wi-Fi set up. Saved for next time.");
        }
    }
}

/* Watches the BOOT button and how long Wi-Fi has been down. */
static void setup_task(void *arg)
{
    int64_t pressed_since_us = 0;
    int64_t last_retry_us = 0;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(200));
        int64_t now = esp_timer_get_time();

        if (s_prov_done) {
            s_prov_done = false;
            wifi_prov_mgr_deinit();
            s_prov_active = false;
            ESP_LOGI(TAG, "Bluetooth setup closed");
        }

#if CONFIG_HYDRO_PROV_RESET_GPIO >= 0
        if (gpio_get_level(CONFIG_HYDRO_PROV_RESET_GPIO) == 0) {
            if (pressed_since_us == 0) pressed_since_us = now;
            if (now - pressed_since_us > RESET_HOLD_MS * 1000LL) {
                ESP_LOGW(TAG, "Button held: forgetting Wi-Fi and restarting into Bluetooth setup");
                ent_forget();
                esp_wifi_restore();
                vTaskDelay(pdMS_TO_TICKS(200));
                esp_restart();
            }
        } else {
            pressed_since_us = 0;
        }
#endif

#if CONFIG_HYDRO_PROV_REOPEN_AFTER_S > 0
        if (!s_connected && !s_prov_active &&
            now - s_disconnected_since_us > CONFIG_HYDRO_PROV_REOPEN_AFTER_S * 1000000LL) {
            start_ble_setup("Can't reach the saved Wi-Fi");
        } else if (s_connected && s_prov_active && !s_cred_recv &&
                   now - s_connected_since_us > STOP_AFTER_UP_MS * 1000LL) {
            // The old network came back before anyone used the app.
            wifi_prov_mgr_stop_provisioning();
        }
#endif
        if (s_ent_retry_at_us && now >= s_ent_retry_at_us) {
            s_ent_retry_at_us = 0;
            if (s_ent_pending && !s_connected) esp_wifi_connect();
        }

        // Joined a school/work network from the app: give the app a few seconds
        // to read "connected", then close Bluetooth setup.
        if (s_ent_pending && s_prov_active && s_ent_up_since_us &&
            now - s_ent_up_since_us > STOP_AFTER_UP_MS * 1000LL) {
            s_ent_pending = false;
            wifi_prov_mgr_stop_provisioning();
        }

        // While setup is open, wifi.c leaves connecting to the manager; keep
        // trying the saved network now and then until the app sends a new one.
        if (s_prov_active && s_have_saved_wifi && !s_cred_recv && !s_connected &&
            now - last_retry_us > RETRY_OLD_MS * 1000LL) {
            last_retry_us = now;
            esp_wifi_connect();
        }
    }
}

void hydro_prov_start(void)
{
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(s_service_name, sizeof(s_service_name), "HYDRO_%02X%02X%02X", mac[3], mac[4], mac[5]);

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_PROV_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &event_handler, NULL));

#if CONFIG_HYDRO_PROV_RESET_GPIO >= 0
    gpio_config_t btn = {
        .pin_bit_mask = 1ULL << CONFIG_HYDRO_PROV_RESET_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&btn);
#endif

    // Ask the manager whether Wi-Fi was saved before (it reads the Wi-Fi NVS).
    bool provisioned = false;
    wifi_prov_mgr_config_t cfg = { .scheme = wifi_prov_scheme_ble,
                                   .scheme_event_handler = WIFI_PROV_EVENT_HANDLER_NONE };
    ESP_ERROR_CHECK(wifi_prov_mgr_init(cfg));
    wifi_prov_mgr_is_provisioned(&provisioned);
    wifi_prov_mgr_deinit();

    s_disconnected_since_us = esp_timer_get_time();
    s_have_saved_wifi = provisioned;
    if (provisioned) {
        wifi_config_t saved;
        esp_wifi_get_config(WIFI_IF_STA, &saved);
        ESP_LOGI(TAG, "Connecting to saved Wi-Fi \"%s\"", (const char *)saved.sta.ssid);
        ent_load((const char *)saved.sta.ssid);
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_start());   // the STA_START handler in wifi.c connects
    } else {
        start_ble_setup("No Wi-Fi saved yet");
    }

    xTaskCreate(setup_task, "wifi_setup", 4096, NULL, 3, NULL);
}

bool hydro_prov_active(void)
{
    return s_prov_active;
}

#endif /* CONFIG_HYDRO_BLE_PROVISIONING */
