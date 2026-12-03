#include "audio_hal.h"
#include "board_pins.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *TAG = "AUDIO_HAL";

#define DAC_OUT_RATE        44100
#define MIC_IN_RATE         16000
#define MIC_GAIN            1.5f   // +8 дБ для тихого голоса и речи издалека без клиппинга вблизи
#define SPEECH_QUEUE_LEN    16
#define RX_SCRATCH_SAMPLES  1024

#define BIT_AUDIO_IDLE      BIT0

typedef enum {
    AUDIO_ITEM_WAV_FILE = 0,
    AUDIO_ITEM_PCM_BUF,
} audio_item_type_t;

typedef struct {
    audio_item_type_t type;
    char filepath[64];
    int16_t *pcm_data;
    size_t sample_count;
    uint32_t sample_rate;
    uint8_t channels;
    bool take_ownership;
} audio_item_t;

static i2s_chan_handle_t s_tx_chan = NULL;
static i2s_chan_handle_t s_rx_chan = NULL;
static QueueHandle_t s_speech_queue = NULL;
static EventGroupHandle_t s_audio_ev = NULL;
static int32_t *s_rx_raw_buf = NULL;

#define AUDIO_DEFAULT_VOLUME_PCT  40     // Громкость при старте (0..100%)
#define AUDIO_MAX_GAIN            0.25f  // Потолок под TPA3118 на 19В (если всё ещё громко — поставь 0.15f)

static volatile int s_volume_pct = AUDIO_DEFAULT_VOLUME_PCT;

static inline int32_t volume_to_q15(int percent)
{
    if (percent <= 0) return 0;
    if (percent > 100) percent = 100;
    float norm = (float)percent / 100.0f;
    float gain = norm * norm * AUDIO_MAX_GAIN;
    int32_t q15 = (int32_t)(gain * 32768.0f);
    return (q15 > 32768) ? 32768 : q15;
}

static volatile bool s_is_playing = false;
static volatile int64_t s_last_play_end_ms = 0;

static inline int16_t clamp16(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static void write_silence_ms(uint32_t ms)
{
    static int16_t zeros[512] = {0}; // 256 стерео-фреймов
    size_t total_frames = (DAC_OUT_RATE * ms) / 1000;
    size_t sent = 0;
    while (sent < total_frames) {
        size_t chunk_frames = total_frames - sent;
        if (chunk_frames > 256) chunk_frames = 256;
        size_t written = 0;
        i2s_channel_write(s_tx_chan, zeros, chunk_frames * 2 * sizeof(int16_t),
                          &written, pdMS_TO_TICKS(100));
        sent += chunk_frames;
    }
}

static void amp_unmute(bool *amp_active)
{
    if (*amp_active) return;
    write_silence_ms(30);
    gpio_set_level(PIN_AMP_MUTE, AMP_UNMUTE_LEVEL);
    // Даём TPA3118 + PC817 полностью выйти из MUTE, чтобы не съедать начало коротких звуков
    vTaskDelay(pdMS_TO_TICKS(50));
    write_silence_ms(30);
    *amp_active = true;
}

static void amp_mute(bool *amp_active)
{
    if (!(*amp_active)) return;
    gpio_set_level(PIN_AMP_MUTE, AMP_MUTE_LEVEL);
    *amp_active = false;
}

// Вывод моно PCM с ресемплингом в 44100 Гц стерео (дублирование в оба канала для LROUT)
static void output_pcm_block(const int16_t *src, size_t frames,
                             uint32_t src_rate, uint8_t channels,
                             int16_t *prev_sample, double *phase)
{
    int16_t out_stereo[512]; // 256 стерео-фреймов
    size_t out_idx = 0;
    int32_t gain_q15 = volume_to_q15(s_volume_pct);
    size_t written = 0;

    if (src_rate == DAC_OUT_RATE) {
        for (size_t i = 0; i < frames; i++) {
            int32_t mono = (channels == 2)
                ? (((int32_t)src[i * 2] + (int32_t)src[i * 2 + 1]) / 2)
                : (int32_t)src[i];
            int16_t s = clamp16((mono * gain_q15) >> 15);
            out_stereo[out_idx++] = s;
            out_stereo[out_idx++] = s;
            if (out_idx >= 512) {
                i2s_channel_write(s_tx_chan, out_stereo, sizeof(out_stereo),
                                  &written, portMAX_DELAY);
                out_idx = 0;
            }
        }
    } else if (src_rate == 22050) {
        for (size_t i = 0; i < frames; i++) {
            int32_t cur = (channels == 2)
                ? (((int32_t)src[i * 2] + (int32_t)src[i * 2 + 1]) / 2)
                : (int32_t)src[i];
            int32_t mid = ((int32_t)(*prev_sample) + cur) / 2;
            *prev_sample = (int16_t)cur;

            int16_t s0 = clamp16((mid * gain_q15) >> 15);
            int16_t s1 = clamp16((cur * gain_q15) >> 15);

            out_stereo[out_idx++] = s0;
            out_stereo[out_idx++] = s0;
            out_stereo[out_idx++] = s1;
            out_stereo[out_idx++] = s1;
            if (out_idx >= 512) {
                i2s_channel_write(s_tx_chan, out_stereo, sizeof(out_stereo),
                                  &written, portMAX_DELAY);
                out_idx = 0;
            }
        }
    } else {
        double step = (double)src_rate / (double)DAC_OUT_RATE;
        double pos = *phase;
        while (pos < (double)frames) {
            size_t idx = (size_t)pos;
            double frac = pos - (double)idx;
            int32_t s_a = (channels == 2)
                ? (((int32_t)src[idx * 2] + (int32_t)src[idx * 2 + 1]) / 2)
                : (int32_t)src[idx];
            int32_t s_b = (idx + 1 < frames)
                ? ((channels == 2)
                    ? (((int32_t)src[(idx + 1) * 2] + (int32_t)src[(idx + 1) * 2 + 1]) / 2)
                    : (int32_t)src[idx + 1])
                : s_a;
            int32_t interp = (int32_t)(s_a + (s_b - s_a) * frac);
            int16_t s = clamp16((interp * gain_q15) >> 15);
            out_stereo[out_idx++] = s;
            out_stereo[out_idx++] = s;
            if (out_idx >= 512) {
                i2s_channel_write(s_tx_chan, out_stereo, sizeof(out_stereo),
                                  &written, portMAX_DELAY);
                out_idx = 0;
            }
            pos += step;
        }
        *phase = pos - (double)frames;
    }

    if (out_idx > 0) {
        i2s_channel_write(s_tx_chan, out_stereo, out_idx * sizeof(int16_t),
                          &written, portMAX_DELAY);
    }
}

static void play_spiffs_wav(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        ESP_LOGE(TAG, "Не удалось открыть WAV: %s", path);
        return;
    }

    uint8_t riff[12];
    if (fread(riff, 1, 12, f) != 12 ||
        memcmp(riff, "RIFF", 4) != 0 ||
        memcmp(riff + 8, "WAVE", 4) != 0) {
        ESP_LOGE(TAG, "Некорректный RIFF/WAVE заголовок: %s", path);
        fclose(f);
        return;
    }

    uint16_t audio_fmt = 0, channels = 1, bits = 16;
    uint32_t sample_rate = 22050, data_bytes = 0;
    bool found_fmt = false, found_data = false;

    while (!found_data) {
        uint8_t hdr[8];
        if (fread(hdr, 1, 8, f) != 8) break;
        uint32_t sz = (uint32_t)hdr[4] | ((uint32_t)hdr[5] << 8) |
                      ((uint32_t)hdr[6] << 16) | ((uint32_t)hdr[7] << 24);

        if (memcmp(hdr, "fmt ", 4) == 0 && sz >= 16) {
            uint8_t fmt[16];
            if (fread(fmt, 1, 16, f) != 16) break;
            audio_fmt   = (uint16_t)(fmt[0] | (fmt[1] << 8));
            channels    = (uint16_t)(fmt[2] | (fmt[3] << 8));
            sample_rate = (uint32_t)fmt[4] | ((uint32_t)fmt[5] << 8) |
                          ((uint32_t)fmt[6] << 16) | ((uint32_t)fmt[7] << 24);
            bits        = (uint16_t)(fmt[14] | (fmt[15] << 8));
            found_fmt   = true;
            if (sz > 16) fseek(f, (long)(sz - 16), SEEK_CUR);
        } else if (memcmp(hdr, "data", 4) == 0) {
            data_bytes = sz;
            found_data = true;
        } else {
            fseek(f, (long)(sz + (sz & 1)), SEEK_CUR);
        }
    }

    if (!found_fmt || !found_data || audio_fmt != 1 || bits != 16) {
        ESP_LOGE(TAG, "Неподдерживаемый WAV (%s): fmt=%u bits=%u", path, audio_fmt, bits);
        fclose(f);
        return;
    }

    ESP_LOGI(TAG, "Воспроизведение %s (%lu Гц, %u кан, %lu Б)",
             path, (unsigned long)sample_rate, channels, (unsigned long)data_bytes);

    int16_t read_buf[512];
    int16_t prev = 0;
    double phase = 0.0;
    uint32_t remaining = data_bytes;
    size_t frame_bytes = channels * sizeof(int16_t);

    while (remaining >= frame_bytes) {
        size_t to_read = sizeof(read_buf);
        if (to_read > remaining) to_read = remaining;
        to_read -= (to_read % frame_bytes);
        size_t got = fread(read_buf, 1, to_read, f);
        if (got < frame_bytes) break;

        output_pcm_block(read_buf, got / frame_bytes, sample_rate,
                         (uint8_t)channels, &prev, &phase);
        remaining -= got;
    }

    fclose(f);
}

static void audio_tx_task(void *arg)
{
    audio_item_t item;
    bool amp_active = false;

    while (1) {
        // Если усилитель ещё включён, ждём следующий чанк 130 мс перед глушением
        TickType_t wait_ticks = amp_active ? pdMS_TO_TICKS(130) : portMAX_DELAY;
        if (xQueueReceive(s_speech_queue, &item, wait_ticks) == pdTRUE) {
            xEventGroupClearBits(s_audio_ev, BIT_AUDIO_IDLE);
            s_is_playing = true;
            amp_unmute(&amp_active);

            if (item.type == AUDIO_ITEM_WAV_FILE) {
                play_spiffs_wav(item.filepath);
            } else if (item.type == AUDIO_ITEM_PCM_BUF && item.pcm_data && item.sample_count > 0) {
                int16_t prev = 0;
                double phase = 0.0;
                size_t frames = item.sample_count / (item.channels ? item.channels : 1);
                output_pcm_block(item.pcm_data, frames, item.sample_rate,
                                 item.channels ? item.channels : 1, &prev, &phase);
                if (item.take_ownership) {
                    free(item.pcm_data);
                }
            }

            // Проталкиваем тишину в DMA, чтобы не обрезать хвост фразы
            write_silence_ms(50);

            if (uxQueueMessagesWaiting(s_speech_queue) == 0) {
                s_last_play_end_ms = esp_timer_get_time() / 1000;
                s_is_playing = false;
                xEventGroupSetBits(s_audio_ev, BIT_AUDIO_IDLE);
            }
        } else {
            // Очередь пуста 130 мс -> глушим TPA3118 через PC817
            amp_mute(&amp_active);
            s_is_playing = false;
            xEventGroupSetBits(s_audio_ev, BIT_AUDIO_IDLE);
        }
    }
}

esp_err_t audio_hal_init(void)
{
    // 1. Сразу глушим усилитель до инициализации I2S
    gpio_config_t mute_cfg = {
        .pin_bit_mask = (1ULL << PIN_AMP_MUTE),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&mute_cfg));
    gpio_set_level(PIN_AMP_MUTE, AMP_MUTE_LEVEL);

    // 2. I2S_0 TX -> PCM5102A (44100 Гц, 16-бит, стерео)
    i2s_chan_config_t tx_chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    tx_chan_cfg.dma_desc_num = 8;
    tx_chan_cfg.dma_frame_num = 256;
    tx_chan_cfg.auto_clear = true;
    ESP_ERROR_CHECK(i2s_new_channel(&tx_chan_cfg, &s_tx_chan, NULL));

    i2s_std_config_t tx_std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(DAC_OUT_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = PIN_DAC_BCK,
            .ws   = PIN_DAC_LCK,
            .dout = PIN_DAC_DIN,
            .din  = I2S_GPIO_UNUSED,
            .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false },
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx_chan, &tx_std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(s_tx_chan));

    // 3. I2S_1 RX -> INMP441 (16000 Гц, 32-бит слот, левый канал)
    i2s_chan_config_t rx_chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    rx_chan_cfg.dma_desc_num = 8;
    rx_chan_cfg.dma_frame_num = 256;
    ESP_ERROR_CHECK(i2s_new_channel(&rx_chan_cfg, NULL, &s_rx_chan));

    i2s_std_config_t rx_std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(MIC_IN_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = PIN_MIC_SCK,
            .ws   = PIN_MIC_WS,
            .dout = I2S_GPIO_UNUSED,
            .din  = PIN_MIC_SD,
            .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false },
        },
    };
    rx_std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_rx_chan, &rx_std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(s_rx_chan));

    s_rx_raw_buf = heap_caps_malloc(RX_SCRATCH_SAMPLES * sizeof(int32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_rx_raw_buf) return ESP_ERR_NO_MEM;

    s_speech_queue = xQueueCreate(SPEECH_QUEUE_LEN, sizeof(audio_item_t));
    s_audio_ev = xEventGroupCreate();
    xEventGroupSetBits(s_audio_ev, BIT_AUDIO_IDLE);

    // Задача вывода звука на Core 1
    xTaskCreatePinnedToCore(audio_tx_task, "audio_tx", 6144, NULL, 6, NULL, 1);

    ESP_LOGI(TAG, "Audio HAL готов: DAC I2S_0 (%d/%d/%d), MIC I2S_1 (%d/%d/%d), MUTE=%d, MIC_GAIN=%.1f",
             PIN_DAC_BCK, PIN_DAC_LCK, PIN_DAC_DIN,
             PIN_MIC_SCK, PIN_MIC_WS, PIN_MIC_SD, PIN_AMP_MUTE, MIC_GAIN);
    return ESP_OK;
}

esp_err_t audio_hal_enqueue_wav(const char *filepath)
{
    if (!filepath || !s_speech_queue) return ESP_ERR_INVALID_STATE;
    audio_item_t item = {0};
    item.type = AUDIO_ITEM_WAV_FILE;
    strncpy(item.filepath, filepath, sizeof(item.filepath) - 1);
    xEventGroupClearBits(s_audio_ev, BIT_AUDIO_IDLE);
    if (xQueueSend(s_speech_queue, &item, pdMS_TO_TICKS(500)) != pdTRUE) {
        ESP_LOGW(TAG, "Очередь речи переполнена, пропуск %s", filepath);
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

esp_err_t audio_hal_enqueue_pcm(int16_t *pcm_data, size_t sample_count,
                                uint32_t sample_rate, uint8_t channels,
                                bool take_ownership)
{
    if (!pcm_data || sample_count == 0 || !s_speech_queue) return ESP_ERR_INVALID_ARG;
    audio_item_t item = {
        .type = AUDIO_ITEM_PCM_BUF,
        .pcm_data = pcm_data,
        .sample_count = sample_count,
        .sample_rate = sample_rate,
        .channels = channels,
        .take_ownership = take_ownership,
    };
    xEventGroupClearBits(s_audio_ev, BIT_AUDIO_IDLE);
    if (xQueueSend(s_speech_queue, &item, pdMS_TO_TICKS(2000)) != pdTRUE) {
        if (take_ownership) free(pcm_data);
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

bool audio_hal_is_playing(void)
{
    return s_is_playing || (s_speech_queue && uxQueueMessagesWaiting(s_speech_queue) > 0);
}

int64_t audio_hal_last_play_end_ms(void)
{
    return s_last_play_end_ms;
}

bool audio_hal_wait_idle(uint32_t timeout_ms)
{
    if (!s_audio_ev) return true;
    EventBits_t bits = xEventGroupWaitBits(s_audio_ev, BIT_AUDIO_IDLE, pdFALSE, pdTRUE,
                                           pdMS_TO_TICKS(timeout_ms));
    return (bits & BIT_AUDIO_IDLE) != 0;
}

void audio_hal_set_volume(int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    s_volume_pct = percent;
}

int audio_hal_get_volume(void)
{
    return s_volume_pct;
}

static float s_dc_prev_x = 0.0f;
static float s_dc_prev_y = 0.0f;

esp_err_t audio_hal_mic_read(int16_t *dst_mono, size_t sample_count, uint32_t timeout_ms)
{
    if (!s_rx_chan || !dst_mono || !s_rx_raw_buf) return ESP_ERR_INVALID_STATE;

    size_t done = 0;
    while (done < sample_count) {
        size_t chunk = sample_count - done;
        if (chunk > RX_SCRATCH_SAMPLES) chunk = RX_SCRATCH_SAMPLES;

        size_t bytes_read = 0;
        esp_err_t err = i2s_channel_read(s_rx_chan, s_rx_raw_buf,
                                         chunk * sizeof(int32_t),
                                         &bytes_read, pdMS_TO_TICKS(timeout_ms));
        if (err != ESP_OK) return err;

        size_t got = bytes_read / sizeof(int32_t);
        for (size_t i = 0; i < got; i++) {
            float x = (float)(s_rx_raw_buf[i] >> 14);
            float y = x - s_dc_prev_x + 0.988f * s_dc_prev_y;
            s_dc_prev_x = x;
            s_dc_prev_y = y;
            dst_mono[done + i] = clamp16((int32_t)(y * MIC_GAIN));
        }
        done += got;
        if (got == 0) break;
    }
    return ESP_OK;
}