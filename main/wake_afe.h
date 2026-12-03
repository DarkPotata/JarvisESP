#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Колбэк вызывается после записи команды (16 кГц, 16-бит, моно, очищенный AFE PCM)
typedef void (*wake_cmd_callback_t)(const int16_t *pcm, size_t samples,
                                    uint32_t sample_rate, bool in_dialogue);

esp_err_t wake_afe_start(wake_cmd_callback_t on_command_cb);

// Запросить продолжение диалога (ждать ответную фразу без слова "Джарвис")
void wake_afe_trigger_followup(void);

#ifdef __cplusplus
}
#endif