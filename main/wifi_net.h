#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t wifi_net_init_and_connect(uint32_t timeout_ms);
bool wifi_net_is_connected(void);
bool wifi_net_check_backend_health(void);

#ifdef __cplusplus
}
#endif