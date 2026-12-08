#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_netif_sntp.h"
#include "mqtt_client.h"
#include "cJSON.h"
#include "sdkconfig.h"

#include "../include/hydro_mqtt.h"
#include "../include/hydro_config.h"
#include "../include/sensor_data.h"

static const char *TAG = "MQTT";

#define MIN_VALID_EPOCH     1700000000  // clock counts as synced after Nov 2023

#if CONFIG_HYDRO_MQTT_ENABLE

static esp_mqtt_client_handle_t s_client;
static volatile bool s_connected;
static bool s_started;

static char s_topic_status[64];
static char s_topic_telemetry[64];
static char s_topic_events[64];
static char s_topic_config[64];
static char s_topic_ack[64];
static char s_topic_maint[64];
static char s_topic_cam_request[64];
static char s_topic_cam_done[64];
static char s_topic_cam_status[64];

/* Camera board handshake (see hydro_mqtt_request_picture). */
static SemaphoreHandle_t s_cam_done;      // given when the camera answers the request we wait on
static volatile uint32_t s_cam_wait_id;   // request id being waited on, 0 = none
static volatile bool s_cam_ok;
static volatile bool s_cam_online;

/* Outgoing events/alerts/logs. The control tasks only put messages in this
 * queue; wireless_task (priority 2) does the actual sending, so a pump or
 * dosing step never waits on Wi-Fi or the broker. */
#define OUT_QUEUE_LEN       16
#define OUT_MSG_LEN         200
#define WIRELESS_TASK_PRIO  2
typedef struct {
    uint8_t qos;
    char json[OUT_MSG_LEN];
} out_msg_t;
static QueueHandle_t s_out_q;

static bool clock_synced(void)
{
    return time(NULL) > MIN_VALID_EPOCH;
}

/* Queue a message without waiting on the network. Dropped when offline so
 * the outbox can't fill memory during a long outage. */
static void publish(const char *topic, const char *data, int qos, bool retain)
{
    if (!s_connected || s_client == NULL) return;
    esp_mqtt_client_enqueue(s_client, topic, data, 0, qos, retain, true);
}

static bool topic_is(const esp_mqtt_event_handle_t ev, const char *topic)
{
    size_t n = strlen(topic);
    return ev->topic_len == (int)n && strncmp(ev->topic, topic, n) == 0;
}

static void handle_config(const char *data, int len)
{
    uint32_t version = 0;
    char err[96] = "";
    bool ok = hydro_config_apply_json(data, (size_t)len, &version, err, sizeof(err));

    cJSON *ack = cJSON_CreateObject();
    cJSON_AddNumberToObject(ack, "version", version);
    cJSON_AddBoolToObject(ack, "ok", ok);
    if (!ok) cJSON_AddStringToObject(ack, "error", err);
    char *text = cJSON_PrintUnformatted(ack);
    if (text) {
        publish(s_topic_ack, text, 1, false);
        cJSON_free(text);
    }
    cJSON_Delete(ack);
}

static void handle_camera_done(const char *data, int len)
{
    cJSON *msg = cJSON_ParseWithLength(data, (size_t)len);
    if (msg == NULL) {
        ESP_LOGW(TAG, "Bad camera/done message");
        return;
    }
    const cJSON *id = cJSON_GetObjectItem(msg, "id");
    const cJSON *ok = cJSON_GetObjectItem(msg, "ok");
    // Ignore late answers to a request we already gave up on.
    if (cJSON_IsNumber(id) && s_cam_wait_id != 0 && (uint32_t)id->valuedouble == s_cam_wait_id) {
        s_cam_ok = cJSON_IsTrue(ok);
        xSemaphoreGive(s_cam_done);
    }
    cJSON_Delete(msg);
}

static void mqtt_event_handler(void *args, esp_event_base_t base, int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t ev = (esp_mqtt_event_handle_t)event_data;

    switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "Connected to %s", CONFIG_HYDRO_MQTT_BROKER_URI);
        s_connected = true;
        esp_mqtt_client_publish(s_client, s_topic_status, "online", 0, 1, 1);
        // The retained config arrives right after subscribing, so the board
        // picks up any change made in the app while it was offline.
        esp_mqtt_client_subscribe(s_client, s_topic_config, 1);
        // Camera board: its answers, and whether it's online (retained).
        esp_mqtt_client_subscribe(s_client, s_topic_cam_done, 1);
        esp_mqtt_client_subscribe(s_client, s_topic_cam_status, 1);
        // "Water added" confirmations from the app (water-low pause, main.cpp).
        esp_mqtt_client_subscribe(s_client, s_topic_maint, 1);
        break;

    case MQTT_EVENT_DISCONNECTED:
        if (s_connected) ESP_LOGW(TAG, "Disconnected from server, retrying");
        s_connected = false;
        break;

    case MQTT_EVENT_DATA:
        // Settings are small; ignore anything split over several packets.
        if (ev->current_data_offset != 0 || ev->data_len != ev->total_data_len) {
            ESP_LOGW(TAG, "Ignoring oversized message (%d bytes)", ev->total_data_len);
            break;
        }
        if (topic_is(ev, s_topic_config)) {
            handle_config(ev->data, ev->data_len);
        } else if (topic_is(ev, s_topic_maint)) {
            if (ev->data_len > 0) hydro_water_refilled();
        } else if (topic_is(ev, s_topic_cam_done)) {
            handle_camera_done(ev->data, ev->data_len);
        } else if (topic_is(ev, s_topic_cam_status)) {
            bool online = ev->data_len == 6 && strncmp(ev->data, "online", 6) == 0;
            if (online != s_cam_online) ESP_LOGI(TAG, "Camera board %s", online ? "online" : "offline");
            s_cam_online = online;
        }
        break;

    case MQTT_EVENT_ERROR:
        ESP_LOGW(TAG, "Connection error");
        break;

    default:
        break;
    }
}

/* Build one telemetry message from the latest readings. Returns false if
 * there is nothing to report yet. */
static bool build_telemetry(char *buf, size_t size)
{
    int n = snprintf(buf, size, "{");
    bool first = true;
#define ADD_FIELD(fmt, ...) do { \
        n += snprintf(buf + n, size - n, "%s" fmt, first ? "" : ",", __VA_ARGS__); \
        first = false; } while (0)
    if (clock_synced())      ADD_FIELD("\"ts\":%lld", (long long)time(NULL));
    int before = n;
    if (pH_valid())          ADD_FIELD("\"ph\":%.2f", get_pH());
    if (TDS_valid())         ADD_FIELD("\"tds\":%.1f", get_TDS());
    if (water_temp_valid())  ADD_FIELD("\"water_temp\":%.2f", get_water_temp());
    if (water_level_valid()) ADD_FIELD("\"water_level\":%.1f", get_water_level());
    if (water_flow_valid())  ADD_FIELD("\"flow\":%.2f", get_water_flow());
#undef ADD_FIELD
    snprintf(buf + n, size - n, "}");
    // Nothing to report until at least one sensor has a reading (a bare
    // timestamp would only fill the server with empty rows).
    return n > before;
}

/*
 * Wireless communication task (priority 2, the lowest of the system tasks).
 * Sends everything that goes to the server:
 *   - events, alerts and log messages queued by the control tasks
 *   - sensor readings for the server's archive, every CONFIG_HYDRO_TELEMETRY_PERIOD_S
 * Camera pictures go straight from the camera board to the server; this board
 * only asks for them (camera_task in main.cpp).
 */
static void wireless_task(void *arg)
{
    const TickType_t period = pdMS_TO_TICKS(CONFIG_HYDRO_TELEMETRY_PERIOD_S * 1000);
    TickType_t next_telemetry = xTaskGetTickCount() + period;
    char buf[256];
    out_msg_t msg;

    while (true) {
        // Sleep until a message is queued or the next telemetry report is due.
        TickType_t now = xTaskGetTickCount();
        TickType_t wait = (int32_t)(next_telemetry - now) > 0 ? next_telemetry - now : 0;
        if (xQueueReceive(s_out_q, &msg, wait) == pdTRUE) {
            publish(s_topic_events, msg.json, msg.qos, false);
            continue;   // drain the queue before checking the clock again
        }

        next_telemetry = xTaskGetTickCount() + period;
        if (s_connected && build_telemetry(buf, sizeof(buf))) {
            publish(s_topic_telemetry, buf, 0, false);
        }
    }
}

void hydro_mqtt_start(void)
{
    if (s_started) return;
    s_started = true;

    const char *id = CONFIG_HYDRO_DEVICE_ID;
    snprintf(s_topic_status, sizeof(s_topic_status), "hydro/%s/status", id);
    snprintf(s_topic_telemetry, sizeof(s_topic_telemetry), "hydro/%s/telemetry", id);
    snprintf(s_topic_events, sizeof(s_topic_events), "hydro/%s/events", id);
    snprintf(s_topic_config, sizeof(s_topic_config), "hydro/%s/config", id);
    snprintf(s_topic_ack, sizeof(s_topic_ack), "hydro/%s/config/ack", id);
    snprintf(s_topic_maint, sizeof(s_topic_maint), "hydro/%s/maintenance", id);
    snprintf(s_topic_cam_request, sizeof(s_topic_cam_request), "hydro/%s/camera/request", id);
    snprintf(s_topic_cam_done, sizeof(s_topic_cam_done), "hydro/%s/camera/done", id);
    snprintf(s_topic_cam_status, sizeof(s_topic_cam_status), "hydro/%s/camera/status", id);
    s_cam_done = xSemaphoreCreateBinary();
    s_out_q = xQueueCreate(OUT_QUEUE_LEN, sizeof(out_msg_t));

    // Real time for readings. Until it syncs, the server timestamps them.
    esp_sntp_config_t sntp_cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    esp_netif_sntp_init(&sntp_cfg);

    esp_mqtt_client_config_t cfg = {
        .broker.address.uri = CONFIG_HYDRO_MQTT_BROKER_URI,
        .credentials.username = CONFIG_HYDRO_MQTT_USERNAME,
        .credentials.client_id = id,
        .credentials.authentication.password = CONFIG_HYDRO_MQTT_PASSWORD,
        .session.keepalive = 30,
        .session.last_will.topic = s_topic_status,
        .session.last_will.msg = "offline",
        .session.last_will.qos = 1,
        .session.last_will.retain = 1,
    };
    s_client = esp_mqtt_client_init(&cfg);
    if (s_client == NULL) {
        ESP_LOGE(TAG, "Could not create MQTT client");
        return;
    }
    esp_mqtt_client_register_event(s_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(s_client);

    xTaskCreate(wireless_task, "wireless", 4096, NULL, WIRELESS_TASK_PRIO, NULL);
    ESP_LOGI(TAG, "Connecting to %s as %s", CONFIG_HYDRO_MQTT_BROKER_URI, id);
}

bool hydro_mqtt_connected(void)
{
    return s_connected;
}

/* Format an event and hand it to wireless_task. Never blocks: if the queue
 * is full the message is dropped. Log messages only use the first half of the
 * queue, so they can never crowd out an alert. */
static void queue_event(const char *type, const char *extra_json, int qos, bool is_log)
{
    if (!s_connected || s_out_q == NULL) return;
    if (is_log && uxQueueMessagesWaiting(s_out_q) >= OUT_QUEUE_LEN / 2) return;

    out_msg_t msg;
    msg.qos = (uint8_t)qos;
    size_t size = sizeof(msg.json);
    int n = snprintf(msg.json, size, "{\"type\":\"%s\"", type);
    if (clock_synced()) {
        n += snprintf(msg.json + n, size - n, ",\"ts\":%lld", (long long)time(NULL));
    }
    if (extra_json && extra_json[0] && n < (int)size) {
        n += snprintf(msg.json + n, size - n, ",%s", extra_json);
    }
    if (n >= (int)size - 1) {
        ESP_LOGW(TAG, "Event '%s' too long, not sent", type);
        return;
    }
    snprintf(msg.json + n, size - n, "}");
    if (xQueueSend(s_out_q, &msg, 0) != pdTRUE && !is_log) {
        ESP_LOGW(TAG, "Send queue full, event '%s' dropped", type);
    }
}

void hydro_mqtt_event(const char *type, const char *extra_json)
{
    queue_event(type, extra_json, 1, false);
}

void hydro_mqtt_logf(const char *fmt, ...)
{
#if CONFIG_HYDRO_SEND_LOGS
    char text[140];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    // Keep the JSON valid: quotes and backslashes become ', control chars spaces.
    for (char *c = text; *c; c++) {
        if (*c == '"' || *c == '\\') *c = '\'';
        else if ((unsigned char)*c < 0x20) *c = ' ';
    }
    char extra[160];
    snprintf(extra, sizeof(extra), "\"msg\":\"%s\"", text);
    queue_event("log", extra, 0, true);
#else
    (void)fmt;
#endif
}

bool hydro_mqtt_camera_online(void)
{
    return s_connected && s_cam_online;
}

bool hydro_mqtt_request_picture(uint32_t timeout_ms)
{
    static uint32_t s_next_id;
    if (!hydro_mqtt_camera_online() || s_cam_done == NULL) return false;

    uint32_t id = ++s_next_id;
    if (id == 0) id = ++s_next_id;              // 0 means "not waiting"
    xSemaphoreTake(s_cam_done, 0);              // clear an answer that came in too late last time
    s_cam_ok = false;
    s_cam_wait_id = id;

    char buf[32];
    snprintf(buf, sizeof(buf), "{\"id\":%lu}", (unsigned long)id);
    publish(s_topic_cam_request, buf, 1, false);
    ESP_LOGI(TAG, "Asked camera for picture %lu", (unsigned long)id);

    bool answered = xSemaphoreTake(s_cam_done, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
    s_cam_wait_id = 0;

    if (!answered) {
        ESP_LOGW(TAG, "Camera didn't answer picture %lu within %lu ms",
                 (unsigned long)id, (unsigned long)timeout_ms);
        return false;
    }
    if (!s_cam_ok) ESP_LOGW(TAG, "Camera couldn't take picture %lu", (unsigned long)id);
    else ESP_LOGI(TAG, "Camera sent picture %lu", (unsigned long)id);
    return s_cam_ok;
}

#else  /* !CONFIG_HYDRO_MQTT_ENABLE: server connection turned off in menuconfig */

void hydro_mqtt_start(void) {}
bool hydro_mqtt_connected(void) { return false; }
void hydro_mqtt_event(const char *type, const char *extra_json) { (void)type; (void)extra_json; }
void hydro_mqtt_logf(const char *fmt, ...) { (void)fmt; }
bool hydro_mqtt_camera_online(void) { return false; }
bool hydro_mqtt_request_picture(uint32_t timeout_ms) { (void)timeout_ms; return false; }

#endif
