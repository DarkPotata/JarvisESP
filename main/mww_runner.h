
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Инициализация microWakeWord и TFLite Micro.
esp_err_t mww_runner_init(void);

// Передача обработанного AFE аудио (16 кГц, mono, int16).
// Возвращает true только при обнаружении слова "Джарвис".
bool mww_runner_process(const int16_t *pcm, size_t samples);

#ifdef __cplusplus
}
#endif
