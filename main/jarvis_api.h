#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Колбэк вызывается после завершения ответа бэкенда, если сервер прислал expect_followup=true
typedef void (*jarvis_followup_cb_t)(bool expect_followup);

// Запускает фоновую задачу сетевого клиента на Core 0
esp_err_t jarvis_api_init(jarvis_followup_cb_t followup_cb);

// Копирует записанный PCM (16 кГц, 16-бит, моно) в PSRAM и ставит в очередь отправки на Core 0.
// Возвращает управление мгновенно (не блокирует Core 1 / AFE).
esp_err_t jarvis_api_submit_voice(const int16_t *pcm, size_t samples,
                                  uint32_t sample_rate, bool in_dialogue);

// true, пока идёт отправка запроса или приём потокового ответа
bool jarvis_api_is_busy(void);

// Асинхронный прогрев и проверка /health в фоне на Core 0 (не блокирует старт микрофона)
void jarvis_api_start_health_warmup(void);

#ifdef __cplusplus
}
#endif