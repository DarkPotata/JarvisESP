#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Колбэк вызывается после записи команды (16 кГц, 16-бит, моно, очищенный AFE PCM)
typedef void (*wake_cmd_callback_t)(const int16_t *pcm, size_t samples, uint32_t sample_rate);

esp_err_t wake_afe_start(wake_cmd_callback_t on_command_cb);

#ifdef __cplusplus
}
#endif