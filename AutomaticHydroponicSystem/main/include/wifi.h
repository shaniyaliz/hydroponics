#ifndef WIFI_H
#define WIFI_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define WATER_TEMP_DATA     0x01
#define WATER_LEVEL_DATA    0x02
#define PH_DATA             0x03
#define TDS_DATA            0x04
#define CAMERA_STREAM_DATA  0x05
#define LED_LIGHT_STATUS    0x06

/* Defines: TCP socket server params */
#define WIFI_PORT_SOCKET_TCP_SERVER                  5000
#define WIFI_SOCKET_TCP_SERVER_KEEPALIVE_IDLE        5
#define WIFI_SOCKET_TCP_SERVER_KEEPALIVE_INTERVAL    5
#define WIFI_SOCKET_TCP_SERVER_KEEPALIVE_COUNT       10
#define WIFI_SOCKET_TCP_SERVER_RECV_BUFFER_SIZE      1024

#define SOCKET_TCP_TAM_TASK_STACK                    4096
#define PRIO_TASK_SOCKET_TCP                         7

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t start[2];
    uint8_t msg_id;
    uint8_t len;
    uint64_t payload;
} packet_t;

void initialise_wifi(void);

// void wifi_enterprise_task(void *pvParameters);

void tcp_socket_server_init(void);
void terminate_TCP_socket_server(void);

extern TaskHandle_t socket_task_handler;
// extern SemaphoreHandle_t socket_task_ready;
extern bool socket_task_ready;

#ifdef __cplusplus
}
#endif

#endif