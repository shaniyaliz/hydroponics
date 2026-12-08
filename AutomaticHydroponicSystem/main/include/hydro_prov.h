#pragma once

#include <stdbool.h>
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

#if CONFIG_HYDRO_BLE_PROVISIONING
/* Call after esp_wifi_init(). Connects to the saved Wi-Fi, or opens Bluetooth
 * setup so the phone app can send one. */
void hydro_prov_start(void);

/* True while Bluetooth setup is open (the setup manager decides when to connect). */
bool hydro_prov_active(void);
#else
static inline bool hydro_prov_active(void) { return false; }
#endif

#ifdef __cplusplus
}
#endif
