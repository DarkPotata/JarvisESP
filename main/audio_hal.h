#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t audio_hal_init(void);

// Поставить WAV-файл из SPIFFS в единую очередь речи
esp_err_t audio_hal_enqueue_wav(const char *filepath);

// Поставить PCM-буфер в единую очередь речи (для TTS-чанков в Сборке 2).
// Если take_ownership == true, audio_hal сам вызовет free(pcm_data) после воспроизведения.
esp_err_t audio_hal_enqueue_pcm(int16_t *pcm_data, size_t sample_count,
                                uint32_t sample_rate, uint8_t channels,
                                bool take_ownership);

// Проверить состояние плеера и дождаться окончания всей очереди речи
bool audio_hal_is_playing(void);
int64_t audio_hal_last_play_end_ms(void);
bool audio_hal_wait_idle(uint32_t timeout_ms);

// Громкость речи (0..100) и программный mute
void audio_hal_set_volume(int percent);
int audio_hal_get_volume(void);

// Чтение сэмплов с INMP441 (16 кГц, 16-бит, моно)
esp_err_t audio_hal_mic_read(int16_t *dst_mono, size_t sample_count, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif