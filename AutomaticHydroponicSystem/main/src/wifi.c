/*
 * WI-FI STATION code:
 * SPDX-FileCopyrightText: 2006-2016 ARM Limited
 * SPDX-FileCopyrightText: 2015-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

 /*
    TCP SERVER code:

    MIT License

    Copyright (c) 2024 Pedro Bertoleti

    Permission is hereby granted, free of charge, to any person obtaining a copy
    of this software and associated documentation files (the "Software"), to deal
    in the Software without restriction, including without limitation the rights
    to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
    copies of the Software, and to permit persons to whom the Software is
    furnished to do so, subject to the following conditions:

    The above copyright notice and this permission notice shall be included in all
    copies or substantial portions of the Software.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
    FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
    AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
    LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
    SOFTWARE.
 */


 /*
  Modified: 
  Enterprise Wifi -- Modified so that user can select PEAP with MSCHAPV2 (phase 2)
  Personal Wifi -- can use home internet
  Added debug messages & notify to not start the wifi sending task until ip is assigned
  */

#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_eap_client.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include <stdint.h>

#include "esp_err.h"
#include "lwip/err.h"
#include "lwip/sys.h"
#include "lwip/sockets.h"
#include <lwip/netdb.h>
#include <esp_task_wdt.h>

#include <errno.h>
#include <math.h>
#include <sys/time.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>

#include "../include/wifi.h"
#include "../include/sensor_data.h"
#include "../include/hydro_mqtt.h"
#include "../include/hydro_prov.h"

// /* The examples use simple WiFi configuration that you can set via
//    project configuration menu.

//    If you'd rather not, just change the below entries to strings with
//    the config you want - ie #define WIFI_SSID "mywifissid"

//    You can choose EAP method via project configuration according to the
//    configuration of AP.
// */
// #define WIFI_SSID CONFIG_WIFI_SSID
// #define CONFIG_EAP_METHOD CONFIG_EAP_METHOD

// #define CONFIG_EAP_ID CONFIG_EAP_ID
// #define CONFIG_EAP_USERNAME CONFIG_EAP_USERNAME
// #define CONFIG_EAP_PASSWORD CONFIG_EAP_PASSWORD
// #define CONFIG_SERVER_CERT_DOMAIN CONFIG_CONFIG_SERVER_CERT_DOMAIN

// Task notify is more memory efficient & faster than semaphores
TaskHandle_t wifi_taskH;

bool send_updated_data = false;

/* FreeRTOS event group to signal when we are connected & ready to make a request */
static EventGroupHandle_t wifi_event_group;

/* esp netif object representing the WIFI station */
static esp_netif_t *sta_netif = NULL;

/* The event group allows multiple bits for each event,
   but we only care about one event - are we connected
   to the AP with an IP? */
const int CONNECTED_BIT = BIT0;

static const char *TAG = "Wifi";

/* CA cert, taken from ca.pem
   Client cert, taken from client.crt
   Client key, taken from client.key

   The PEM, CRT and KEY file were provided by the person or organization
   who configured the AP with wifi enterprise.

   To embed it in the app binary, the PEM, CRT and KEY file is named
   in the component.mk COMPONENT_EMBED_TXTFILES variable.
*/
#if defined(CONFIG_VALIDATE_SERVER_CERT) || \
    defined(CONFIG_WPA3_ENTERPRISE) || \
    defined(CONFIG_WPA3_192BIT_ENTERPRISE) || \
    defined(CONFIG_ESP_WIFI_EAP_TLS1_3)
#define SERVER_CERT_VALIDATION_ENABLED
#endif

#ifdef SERVER_CERT_VALIDATION_ENABLED
extern uint8_t ca_pem_start[] asm("_binary_ca_pem_start");
extern uint8_t ca_pem_end[]   asm("_binary_ca_pem_end");
#endif /* SERVER_CERT_VALIDATION_ENABLED */

#ifdef CONFIG_EAP_METHOD_TLS
extern uint8_t client_crt_start[] asm("_binary_client_crt_start");
extern uint8_t client_crt_end[]   asm("_binary_client_crt_end");
extern uint8_t client_key_start[] asm("_binary_client_key_start");
extern uint8_t client_key_end[]   asm("_binary_client_key_end");
#endif /* CONFIG_EAP_METHOD_TLS */

#if defined CONFIG_EAP_METHOD_TTLS
esp_eap_ttls_phase2_types TTLS_PHASE2_METHOD = CONFIG_EAP_METHOD_TTLS_PHASE_2;
#endif /* CONFIG_EAP_METHOD_TTLS */

#if defined CONFIG_EAP_METHOD_PEAP
esp_eap_ttls_phase2_types PEAP_PHASE2_METHOD = CONFIG_EAP_METHOD_PEAP_PHASE_2;
#endif /* CONFIG_EAP_METHOD_PEAP */

// ========================================================
// tcp server
/* Defines - task aguments and CPU */
#define PARAMS_TCP_SOCKET_SERVER           NULL
#define CPU_TCP_SOCKET_SERVER              1

/* Defines - debug */
#define SOCKET_TCP_SERVER_TAG "SOCKET_TCP_SERVER"

/* Static variables */
static int listen_sock = 0;
static struct sockaddr_storage source_addr;
static char addr_str[128] = {0};
static int sock = 0;
static char socket_tcp_rx_buffer[WIFI_SOCKET_TCP_SERVER_RECV_BUFFER_SIZE] = {0};
static char socket_tcp_tx_buffer[WIFI_SOCKET_TCP_SERVER_RECV_BUFFER_SIZE+20] = {0};

/* Socket task handler */
TaskHandle_t socket_task_handler;
// SemaphoreHandle_t socket_task_ready;
bool socket_task_ready = false;

bool client_connected = false;
// ============================================================================

static void event_handler(void* arg, esp_event_base_t event_base,
                                int32_t event_id, void* event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "Wifi connection event start");
        // While Bluetooth setup is open, the setup manager connects when the app sends a network.
        if (!hydro_prov_active()) esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *event = (wifi_event_sta_disconnected_t *)event_data;
        ESP_LOGI(TAG, "Wifi disconnected %d", event->reason);
        if (!hydro_prov_active()) esp_wifi_connect();
        xEventGroupClearBits(wifi_event_group, CONNECTED_BIT);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ESP_LOGI(TAG, "Wifi got IP");
        xEventGroupSetBits(wifi_event_group, CONNECTED_BIT);

        esp_netif_ip_info_t ip;
        memset(&ip, 0, sizeof(esp_netif_ip_info_t));

        if (esp_netif_get_ip_info(sta_netif, &ip) == 0) {
            ESP_LOGI(TAG, "~~~~~~~~~~~");
            ESP_LOGI(TAG, "IP:"IPSTR, IP2STR(&ip.ip));
            ESP_LOGI(TAG, "MASK:"IPSTR, IP2STR(&ip.netmask));
            ESP_LOGI(TAG, "GW:"IPSTR, IP2STR(&ip.gw));
            ESP_LOGI(TAG, "~~~~~~~~~~~");
        }

        // This event fires again after every Wi-Fi reconnect: start the local
        // TCP server only once instead of creating a duplicate task each time.
        if (!socket_task_ready) {
            tcp_socket_server_init();
        }
        // Cloud server connection (does nothing after the first call; the MQTT
        // client reconnects on its own).
        hydro_mqtt_start();
    }
}

void initialise_wifi(void)
{
    esp_eap_method_t  eap_methods  = ESP_EAP_TYPE_ALL;
#ifdef SERVER_CERT_VALIDATION_ENABLED
    unsigned int ca_pem_bytes = ca_pem_end - ca_pem_start;
#endif /* SERVER_CERT_VALIDATION_ENABLED */

#ifdef CONFIG_EAP_METHOD_TLS
    unsigned int client_crt_bytes = client_crt_end - client_crt_start;
    unsigned int client_key_bytes = client_key_end - client_key_start;
    eap_methods  = ESP_EAP_TYPE_TLS;
#endif /* CONFIG_EAP_METHOD_TLS */

    ESP_ERROR_CHECK(esp_netif_init());
    wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    sta_netif = esp_netif_create_default_wifi_sta();
    assert(sta_netif);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &event_handler, NULL));

#if CONFIG_HYDRO_BLE_PROVISIONING
    // Wi-Fi name/password come from the phone app over Bluetooth and are saved in
    // flash (not the menuconfig values below). See hydro_prov.c.
    hydro_prov_start();
    return;
#endif
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    wifi_config_t wifi_config = {
        .sta = {
            .ssid = CONFIG_WIFI_SSID,
#if defined (CONFIG_WPA3_192BIT_ENTERPRISE) || defined (CONFIG_WPA3_ENTERPRISE)
            .pmf_cfg = {
                .required = true
            },
#endif

// added flexibility to do home internet as well
#if defined (CONFIG_WPA2_PERSONAL)
            .password = CONFIG_WIFI_PASSWORD,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
#elif defined (CONFIG_WPA3_PERSONAL)
            .password = CONFIG_WIFI_PASSWORD,
            .threshold.authmode = WIFI_AUTH_WPA3_PSK,
#endif

        },
    };
    ESP_LOGI(TAG, "Setting WiFi configuration SSID %s...", wifi_config.sta.ssid);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA) );
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config) );
#if defined (CONFIG_WPA3_192BIT_ENTERPRISE) || defined (CONFIG_WPA3_ENTERPRISE) || defined (CONFIG_WPA2_ENTERPRISE)
    ESP_ERROR_CHECK(esp_eap_client_set_identity((uint8_t *)CONFIG_EAP_ID, strlen(CONFIG_EAP_ID)) );
#endif
#if defined(SERVER_CERT_VALIDATION_ENABLED) && !defined(CONFIG_USE_DEFAULT_CERT_BUNDLE)
    // main/ca.pem: only for a network whose RADIUS server uses that CA. Real
    // networks like MWireless use a public CA, so turn on "Use default cert bundle".
    ESP_ERROR_CHECK(esp_eap_client_set_ca_cert(ca_pem_start, ca_pem_bytes) );
#endif

#ifdef CONFIG_EAP_METHOD_TLS
    ESP_ERROR_CHECK(esp_eap_client_set_certificate_and_key(client_crt_start, client_crt_bytes,
                                      client_key_start, client_key_bytes, NULL, 0) );
#endif /* CONFIG_EAP_METHOD_TLS */

#if defined (CONFIG_EAP_METHOD_PEAP) || \
    defined (CONFIG_EAP_METHOD_TTLS)
    ESP_ERROR_CHECK(esp_eap_client_set_username((uint8_t *)CONFIG_EAP_USERNAME, strlen(CONFIG_EAP_USERNAME)) );
    ESP_ERROR_CHECK(esp_eap_client_set_password((uint8_t *)CONFIG_EAP_PASSWORD, strlen(CONFIG_EAP_PASSWORD)) );
#endif /* CONFIG_EAP_METHOD_PEAP || CONFIG_EAP_METHOD_TTLS */

#if defined CONFIG_EAP_METHOD_TTLS
    ESP_ERROR_CHECK(esp_eap_client_set_ttls_phase2_method(TTLS_PHASE2_METHOD) );
    eap_methods  = ESP_EAP_TYPE_TTLS;
#endif /* CONFIG_EAP_METHOD_TTLS */
#if defined (CONFIG_EAP_METHOD_PEAP)
    eap_methods  = ESP_EAP_TYPE_PEAP;
#endif /* CONFIG_EAP_METHOD_PEAP */

#if defined (CONFIG_WPA3_192BIT_ENTERPRISE)
    ESP_LOGI(TAG, "Enabling 192 bit certification");
    ESP_ERROR_CHECK(esp_eap_client_set_suiteb_192bit_certification(true));
#endif
#ifdef CONFIG_USE_DEFAULT_CERT_BUNDLE
    ESP_ERROR_CHECK(esp_eap_client_use_default_cert_bundle(true));
#endif
#ifdef CONFIG_VALIDATE_SERVER_CERT_DOMAIN
    ESP_ERROR_CHECK(esp_eap_client_set_domain_name(CONFIG_SERVER_CERT_DOMAIN));
#endif
#if defined (CONFIG_WPA3_192BIT_ENTERPRISE) || defined (CONFIG_WPA3_ENTERPRISE) || defined (CONFIG_WPA2_ENTERPRISE)
    ESP_ERROR_CHECK(esp_eap_client_set_eap_methods (eap_methods ));
    ESP_ERROR_CHECK(esp_wifi_sta_enterprise_enable());
#endif
    ESP_ERROR_CHECK(esp_wifi_start());
}

// void wifi_enterprise_task(void *pvParameters)
// {
//     esp_netif_ip_info_t ip;
//     memset(&ip, 0, sizeof(esp_netif_ip_info_t));
//     vTaskDelay(2000 / portTICK_PERIOD_MS);

//     // blocked until receiving IP address
//     ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

//     if (esp_netif_get_ip_info(sta_netif, &ip) == 0) {
//         ESP_LOGI(TAG, "~~~~~~~~~~~");
//         ESP_LOGI(TAG, "IP:"IPSTR, IP2STR(&ip.ip));
//         ESP_LOGI(TAG, "MASK:"IPSTR, IP2STR(&ip.netmask));
//         ESP_LOGI(TAG, "GW:"IPSTR, IP2STR(&ip.gw));
//         ESP_LOGI(TAG, "~~~~~~~~~~~");
//     }

//     while (1) {
//         vTaskDelay(2000 / portTICK_PERIOD_MS);
        
//         packet_t sample_data;
//         sample_data.msg_id = WATER_TEMP_DATA;
//         sample_data.len = 1;
//         sample_data.payload = water_temp;


        
//     }
// }

// ===============================================================
// source: https://github.com/phfbertoleti/esp32_tcp_ip_socket_server_example 
/* Module: socket tcp server */

/* Tasks */
static void tcp_socket_server_task(void *arg);

static uint8_t calc_datalength(int payload) {
    uint8_t data_length = 1;
    int num = payload;
    
    while (num < -128 || num > 127) {
        num = num >> 8;
        data_length++;
    }
    
    if (data_length > 8) {
        ESP_LOGE("DATALENGTH CALC", "payload too long %d -- %d bytes", num, data_length);
    }

    return data_length;
}

/* Function: init TCP socket server
 * Params: none
 * Return: none
 */
void tcp_socket_server_init(void)
{
    xTaskCreatePinnedToCore(tcp_socket_server_task, "tcp_socket_server_task",
                            SOCKET_TCP_TAM_TASK_STACK,
                            PARAMS_TCP_SOCKET_SERVER,
                            PRIO_TASK_SOCKET_TCP,
                            &socket_task_handler,
                            CPU_TCP_SOCKET_SERVER);
    // xSemaphoreGive(socket_task_ready);
    socket_task_ready = true;
    
    
}

/* this socket task was generated by chat gpt*/
/* modified to send multiple tcp packets that we need */
static void tcp_socket_server_task(void *arg)
{
    struct sockaddr_in server_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(WIFI_PORT_SOCKET_TCP_SERVER),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };

    int listen_sock = -1;
    int client_sock = -1;

    // Do not register this task with the TWDT if it spends most of
    // its time blocked waiting for network traffic.

    listen_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (listen_sock < 0) {
        ESP_LOGE(SOCKET_TCP_SERVER_TAG, "socket failed: errno %d", errno);
        goto cleanup;
    }

    int opt = 1;
    setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    if (bind(listen_sock, (struct sockaddr *)&server_addr,
             sizeof(server_addr)) < 0) {
        ESP_LOGE(SOCKET_TCP_SERVER_TAG, "bind failed: errno %d", errno);
        goto cleanup;
    }

    if (listen(listen_sock, 1) < 0) {
        ESP_LOGE(SOCKET_TCP_SERVER_TAG, "listen failed: errno %d", errno);
        goto cleanup;
    }

    ESP_LOGI(SOCKET_TCP_SERVER_TAG, "Listening on port %d",
             WIFI_PORT_SOCKET_TCP_SERVER);

    while (true) {
        struct sockaddr_storage client_addr;
        socklen_t client_addr_len = sizeof(client_addr);

        // Block until a client connects.
        client_sock = accept(listen_sock,
                             (struct sockaddr *)&client_addr,
                             &client_addr_len);

        if (client_sock < 0) {
            ESP_LOGE(SOCKET_TCP_SERVER_TAG, "accept failed: errno %d", errno);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        // Periodically wake from recv so a disconnected/idle client
        // cannot hold this task indefinitely.
        struct timeval timeout = {
            .tv_sec = 1,
            .tv_usec = 0
        };
        setsockopt(client_sock, SOL_SOCKET, SO_RCVTIMEO,
                   &timeout, sizeof(timeout));
        setsockopt(client_sock, SOL_SOCKET, SO_SNDTIMEO,
                   &timeout, sizeof(timeout));

        ESP_LOGI(SOCKET_TCP_SERVER_TAG, "Client connected");

        while (true) {
            // Read the fixed four-byte request header:
            // AA 55 <message ID> <payload length>
            uint8_t request[4];
            size_t received = 0;

            while (received < sizeof(request)) {
                int n = recv(client_sock, request + received,
                             sizeof(request) - received, 0);

                if (n == 0) {
                    ESP_LOGI(SOCKET_TCP_SERVER_TAG, "Client disconnected");
                    goto client_done;
                }

                if (n < 0) {
                    if (errno == EAGAIN || errno == EWOULDBLOCK ||
                        errno == EINTR) {
                        continue;
                    }

                    ESP_LOGW(SOCKET_TCP_SERVER_TAG,
                             "recv failed: errno %d", errno);
                    goto client_done;
                }

                received += (size_t)n;
            }

            if (request[0] != 0xAA || request[1] != 0x55) {
                ESP_LOGW(SOCKET_TCP_SERVER_TAG, "Invalid request marker");
                continue;
            }

            if (request[2] != 0x11) {
                ESP_LOGW(SOCKET_TCP_SERVER_TAG,
                         "Unsupported request ID: 0x%02X", request[2]);
                continue;
            }

            if (water_level_valid()) {
                float level = get_water_level();

                // if (!isfinite(level) || level < 0.0f || level > 655.35f) {
                //     ESP_LOGW(SOCKET_TCP_SERVER_TAG, "Invalid water level: %.2f",
                //             (double)level);
                //     continue;
                // }

                uint16_t raw = (uint16_t)lroundf(level * 100.0f);

                const uint8_t response[] = {
                    0xAA, 0x55, WATER_LEVEL_DATA, 0x02,
                    (uint8_t)(raw >> 8),
                    (uint8_t)(raw & 0xFF)
                };

                size_t sent = 0;
                while (sent < sizeof(response)) {
                    int n = send(client_sock, response + sent,
                                sizeof(response) - sent, 0);

                    if (n <= 0) {
                        ESP_LOGW(SOCKET_TCP_SERVER_TAG,
                                "send failed: errno %d", errno);
                        goto client_done;
                    }

                    sent += (size_t)n;
                }
            }

            if (pH_valid()) {
                float ph = get_pH();

                uint16_t raw = (uint16_t)lroundf(ph * 100.0f);

                const uint8_t response[] = {
                    0xAA, 0x55, PH_DATA, 0x02,
                    (uint8_t)(raw >> 8),
                    (uint8_t)(raw & 0xFF)
                };

                size_t sent = 0;
                while (sent < sizeof(response)) {
                    int n = send(client_sock, response + sent,
                                sizeof(response) - sent, 0);

                    if (n <= 0) {
                        ESP_LOGW(SOCKET_TCP_SERVER_TAG,
                                "send failed: errno %d", errno);
                        goto client_done;
                    }

                    sent += (size_t)n;
                }

            }

            if (TDS_valid()) {
                float tds = get_TDS();

                uint16_t raw = (uint16_t)lroundf(tds * 100.0f);

                const uint8_t response[] = {
                    0xAA, 0x55, TDS_DATA, 0x02,
                    (uint8_t)(raw >> 8),
                    (uint8_t)(raw & 0xFF)
                };

                size_t sent = 0;
                while (sent < sizeof(response)) {
                    int n = send(client_sock, response + sent,
                                sizeof(response) - sent, 0);

                    if (n <= 0) {
                        ESP_LOGW(SOCKET_TCP_SERVER_TAG,
                                "send failed: errno %d", errno);
                        goto client_done;
                    }

                    sent += (size_t)n;
                }
            }

            if (water_temp_valid()) {
                float temp = get_water_temp();

                uint16_t raw = (uint16_t)lroundf(temp * 100.0f);

                const uint8_t response[] = {
                    0xAA, 0x55, WATER_TEMP_DATA, 0x02,
                    (uint8_t)(raw >> 8),
                    (uint8_t)(raw & 0xFF)
                };

                size_t sent = 0;
                while (sent < sizeof(response)) {
                    int n = send(client_sock, response + sent,
                                sizeof(response) - sent, 0);

                    if (n <= 0) {
                        ESP_LOGW(SOCKET_TCP_SERVER_TAG,
                                "send failed: errno %d", errno);
                        goto client_done;
                    }

                    sent += (size_t)n;
                }
            }
        }

client_done:
        shutdown(client_sock, SHUT_RDWR);
        close(client_sock);
        client_sock = -1;
    }

cleanup:
    if (client_sock >= 0) {
        close(client_sock);
    }
    if (listen_sock >= 0) {
        close(listen_sock);
    }

    vTaskDelete(NULL);
}


/* Function: terminate TCP socket server
 * Params: none
 * Return: none
 */
void terminate_TCP_socket_server(void)
{
    close(listen_sock);
    vTaskDelete(socket_task_handler);
}