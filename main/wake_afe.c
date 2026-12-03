#include "wake_afe.h"
#include "audio_hal.h"
#include "jarvis_api.h"
#include "mww_runner.h"

#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "esp_afe_config.h"
#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "model_path.h"

static const char *TAG = "WAKE_AFE";

#define AFE_SAMPLE_RATE         16000
#define MAX_CMD_SECONDS         10
#define MAX_CMD_SAMPLES         (AFE_SAMPLE_RATE * MAX_CMD_SECONDS)
#define PREROLL_MS              400
#define PREROLL_SAMPLES         ((AFE_SAMPLE_RATE * PREROLL_MS) / 1000)

#define WAKE_VAD_IGNORE_MS      250   // Игнорируем хвост VAD от самого слова "Джарвис"
#define WAKE_PAUSE_WINDOW_MS    650   // Пауза > 650 мс -> играем wake_1..3.wav
#define SPEECH_CONFIRM_MS       140   // Устойчивая речь выше фона для слитной фразы
#define CMD_WAIT_TIMEOUT_MS     4500  // Ожидание начала фразы после "Да, сэр"
#define FOLLOWUP_WAIT_MS        6000  // Ожидание ответной реплики в режиме диалога
#define CMD_END_SILENCE_MS      650   // Тишина в конце команды (быстрее отправка)
#define CMD_END_TRIM_MS         350   // Сколько тишины срезаем с хвоста записи
#define POST_PLAY_COOLDOWN_MS   350   // Защита от эха в комнате после речи колонки
#define MWW_FLUSH_FRAMES        15    // ~480 мс тишины для сброса окна MWW после речи

#define CONTINUOUS_MIN_RMS      220.0f
#define CONTINUOUS_SNR_RATIO    1.45f

typedef enum {
    STATE_IDLE = 0,
    STATE_POST_WAKE_WAIT,
    STATE_PLAYING_WAKE,
    STATE_WAIT_CMD_START,
    STATE_RECORDING,
} wake_state_t;

static const esp_afe_sr_iface_t *s_afe_handle = NULL;
static esp_afe_sr_data_t *s_afe_data = NULL;
static wake_cmd_callback_t s_cmd_cb = NULL;
static volatile bool s_followup_req = false;

static int16_t *s_cap_buf = NULL;
static size_t s_cap_len = 0;

static int16_t *s_preroll_buf = NULL;
static size_t s_preroll_head = 0;
static size_t s_preroll_count = 0;

static const int16_t s_zero_frame[512] = {0};

static float calc_frame_rms(const int16_t *samples, size_t n)
{
    if (!samples || n == 0) return 0.0f;
    double acc = 0.0;
    for (size_t i = 0; i < n; i++) {
        double v = (double)samples[i];
        acc += v * v;
    }
    return (float)sqrt(acc / (double)n);
}

static void preroll_reset(void)
{
    s_preroll_head = 0;
    s_preroll_count = 0;
}

static void preroll_push(const int16_t *samples, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        s_preroll_buf[s_preroll_head] = samples[i];
        s_preroll_head = (s_preroll_head + 1) % PREROLL_SAMPLES;
        if (s_preroll_count < PREROLL_SAMPLES) s_preroll_count++;
    }
}

static void preroll_copy_to_capture(void)
{
    s_cap_len = 0;
    if (s_preroll_count == 0) return;

    size_t start = (s_preroll_head + PREROLL_SAMPLES - s_preroll_count) % PREROLL_SAMPLES;
    for (size_t i = 0; i < s_preroll_count && s_cap_len < MAX_CMD_SAMPLES; i++) {
        s_cap_buf[s_cap_len++] = s_preroll_buf[(start + i) % PREROLL_SAMPLES];
    }
}

static void capture_append(const int16_t *samples, size_t n)
{
    size_t space = MAX_CMD_SAMPLES - s_cap_len;
    if (n > space) n = space;
    if (n > 0) {
        memcpy(s_cap_buf + s_cap_len, samples, n * sizeof(int16_t));
        s_cap_len += n;
    }
}

static void mww_feed_silence(size_t n_samples)
{
    size_t off = 0;
    while (off < n_samples) {
        size_t chunk = n_samples - off;
        if (chunk > 512) chunk = 512;
        (void)mww_runner_process(s_zero_frame, chunk);
        off += chunk;
    }
}

static void afe_feed_task(void *arg)
{
    int chunk = s_afe_handle->get_feed_chunksize(s_afe_data);
    int nch = s_afe_handle->get_feed_channel_num(s_afe_data);
    int16_t *feed_buf = heap_caps_malloc(chunk * nch * sizeof(int16_t),
                                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!feed_buf) {
        ESP_LOGE(TAG, "Нет памяти под feed_buf");
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Feed task запущен (chunk=%d, nch=%d)", chunk, nch);
    int warmup_frames = 0;
    int rms_frames = 0;
    int16_t peak = 0;
    double rms_accum = 0.0;
    bool rms_logged = false;

    while (1) {
        if (audio_hal_mic_read(feed_buf, chunk, 200) == ESP_OK) {
            if (!rms_logged) {
                if (warmup_frames < 20) {
                    warmup_frames++;
                } else {
                    for (int i = 0; i < chunk; i++) {
                        int16_t a = feed_buf[i] < 0 ? -feed_buf[i] : feed_buf[i];
                        if (a > peak) peak = a;
                        double v = feed_buf[i];
                        rms_accum += v * v;
                    }
                    rms_frames++;
                    if (rms_frames >= 30) {
                        double rms = sqrt(rms_accum / (double)(rms_frames * chunk));
                        ESP_LOGI(TAG, "INMP441 после DC-фильтра и гейна: RMS=%.1f, peak=%d (в тишине норма < 500)",
                                 rms, peak);
                        rms_logged = true;
                    }
                }
            }
            s_afe_handle->feed(s_afe_data, feed_buf);
        }
    }
}

static void afe_fetch_task(void *arg)
{
    static const char *kWakeFiles[3] = {
        "/spiffs/wake_1.wav",
        "/spiffs/wake_2.wav",
        "/spiffs/wake_3.wav",
    };
    static int s_last_wake_idx = -1;

    wake_state_t state = STATE_IDLE;
    int64_t state_start_ms = 0;
    int speech_ms = 0;
    int silence_ms = 0;
    float bg_rms = 200.0f;
    bool in_dialogue_turn = false;
    int mww_flush_frames = 0;

    ESP_LOGI(TAG, "Fetch task запущен — жду слово \"Джарвис\"...");

    while (1) {
        afe_fetch_result_t *res = s_afe_handle->fetch(s_afe_data);
        if (!res || res->ret_value == ESP_FAIL) continue;

        int64_t now_ms = esp_timer_get_time() / 1000;
        size_t n_samples = res->data_size / sizeof(int16_t);
        int frame_ms = (int)((n_samples * 1000) / AFE_SAMPLE_RATE);
        if (frame_ms <= 0) frame_ms = 32;

        float frame_rms = calc_frame_rms(res->data, n_samples);

        bool speaking_out = audio_hal_is_playing();
        bool in_cooldown = (now_ms - audio_hal_last_play_end_ms()) < POST_PLAY_COOLDOWN_MS;
        bool api_busy = jarvis_api_is_busy();

        switch (state) {
        case STATE_IDLE:
            if (speaking_out || in_cooldown || api_busy) {
                mww_flush_frames = MWW_FLUSH_FRAMES;
                break;
            }

            // Переход в продолжение диалога по команде бэкенда (expect_followup=true)
            if (s_followup_req) {
                s_followup_req = false;
                in_dialogue_turn = true;
                preroll_reset();
                s_cap_len = 0;
                speech_ms = 0;
                silence_ms = 0;
                state_start_ms = now_ms;
                state = STATE_WAIT_CMD_START;
                ESP_LOGI(TAG, "Режим диалога: слушаю продолжение без \"Джарвис\"...");
                break;
            }

            // Сбрасываем хвост MWW тишиной после окончания речи колонки
            if (mww_flush_frames > 0) {
                mww_feed_silence(n_samples);
                mww_flush_frames--;
                break;
            }

            if (res->vad_state == VAD_SILENCE) {
                bg_rms = 0.96f * bg_rms + 0.04f * frame_rms;
            }

            if (mww_runner_process(res->data, n_samples)) {
                ESP_LOGI(TAG, ">>> WAKE WORD: ДЖАРВИС (bg_rms=%.1f) <<<", bg_rms);
                in_dialogue_turn = false;
                preroll_reset();
                s_cap_len = 0;
                speech_ms = 0;
                silence_ms = 0;
                state_start_ms = now_ms;
                state = STATE_POST_WAKE_WAIT;
            }
            break;

        case STATE_POST_WAKE_WAIT: {
            preroll_push(res->data, n_samples);
            float voice_gate = fmaxf(bg_rms * CONTINUOUS_SNR_RATIO, CONTINUOUS_MIN_RMS);
            if ((now_ms - state_start_ms) >= WAKE_VAD_IGNORE_MS) {
                if (res->vad_state == VAD_SPEECH && frame_rms >= voice_gate) {
                    speech_ms += frame_ms;
                    if (speech_ms >= SPEECH_CONFIRM_MS) {
                        ESP_LOGI(TAG, "Слитная фраза (rms=%.1f > gate=%.1f) — пишу команду сразу",
                                 frame_rms, voice_gate);
                        preroll_copy_to_capture();
                        silence_ms = 0;
                        state = STATE_RECORDING;
                        break;
                    }
                } else if (speech_ms > 0) {
                    speech_ms = (speech_ms > frame_ms / 2) ? (speech_ms - frame_ms / 2) : 0;
                }
            }
            if ((now_ms - state_start_ms) >= WAKE_PAUSE_WINDOW_MS) {
                int idx = (int)(esp_random() % 3);
                if (idx == s_last_wake_idx) idx = (idx + 1) % 3;
                s_last_wake_idx = idx;
                const char *wav = kWakeFiles[idx];
                ESP_LOGI(TAG, "Пауза после активации (bg=%.0f, gate=%.0f) -> отвечаю %s",
                         bg_rms, voice_gate, wav);
                audio_hal_enqueue_wav(wav);
                state_start_ms = now_ms;
                state = STATE_PLAYING_WAKE;
            }
            break;
        }

        case STATE_PLAYING_WAKE:
            if ((now_ms - state_start_ms) > 120 && !speaking_out && !in_cooldown) {
                preroll_reset();
                s_cap_len = 0;
                speech_ms = 0;
                state_start_ms = now_ms;
                state = STATE_WAIT_CMD_START;
                ESP_LOGI(TAG, "Слушаю команду...");
            }
            break;

        case STATE_WAIT_CMD_START: {
            preroll_push(res->data, n_samples);
            int wait_limit = in_dialogue_turn ? FOLLOWUP_WAIT_MS : CMD_WAIT_TIMEOUT_MS;
            if (res->vad_state == VAD_SPEECH) {
                speech_ms += frame_ms;
                if (speech_ms >= 100) {
                    preroll_copy_to_capture();
                    silence_ms = 0;
                    state = STATE_RECORDING;
                    ESP_LOGI(TAG, "Речь обнаружена, идёт запись...");
                }
            } else {
                speech_ms = 0;
                if ((now_ms - state_start_ms) >= wait_limit) {
                    ESP_LOGI(TAG, "Таймаут ожидания команды — возврат в режим сна");
                    in_dialogue_turn = false;
                    mww_flush_frames = MWW_FLUSH_FRAMES;
                    state = STATE_IDLE;
                }
            }
            break;
        }

        case STATE_RECORDING:
            capture_append(res->data, n_samples);
            if (res->vad_state == VAD_SILENCE) {
                silence_ms += frame_ms;
            } else {
                silence_ms = 0;
            }

            if (silence_ms >= CMD_END_SILENCE_MS || s_cap_len >= MAX_CMD_SAMPLES) {
                size_t trim = (AFE_SAMPLE_RATE * CMD_END_TRIM_MS) / 1000;
                if (s_cap_len > trim + (AFE_SAMPLE_RATE * 250) / 1000) {
                    s_cap_len -= trim;
                }
                ESP_LOGI(TAG, "Запись завершена: %.2f сек (%u сэмплов)",
                         (float)s_cap_len / (float)AFE_SAMPLE_RATE, (unsigned)s_cap_len);

                if (s_cmd_cb && s_cap_len > 0) {
                    s_cmd_cb(s_cap_buf, s_cap_len, AFE_SAMPLE_RATE, in_dialogue_turn);
                }
                in_dialogue_turn = false;
                mww_flush_frames = MWW_FLUSH_FRAMES;
                state = STATE_IDLE;
            }
            break;
        }
    }
}

void wake_afe_trigger_followup(void)
{
    s_followup_req = true;
}

esp_err_t wake_afe_start(wake_cmd_callback_t on_command_cb)
{
    s_cmd_cb = on_command_cb;

    s_cap_buf = heap_caps_malloc(MAX_CMD_SAMPLES * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_preroll_buf = heap_caps_malloc(PREROLL_SAMPLES * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_cap_buf || !s_preroll_buf) {
        ESP_LOGE(TAG, "Не удалось выделить аудиобуферы в PSRAM");
        return ESP_ERR_NO_MEM;
    }

    srmodel_list_t *models = esp_srmodel_init("model");
    if (!models || models->num == 0) {
        ESP_LOGE(TAG, "Модели ESP-SR не найдены в разделе 'model'!");
        return ESP_FAIL;
    }

    for (int i = 0; i < models->num; i++) {
        ESP_LOGI(TAG, "Найдена модель ESP-SR [%d]: %s", i, models->model_name[i]);
    }

    afe_config_t *afe_cfg = afe_config_init("M", models, AFE_TYPE_SR, AFE_MODE_LOW_COST);
    if (!afe_cfg) {
        ESP_LOGE(TAG, "afe_config_init вернул NULL");
        return ESP_FAIL;
    }

    afe_cfg->wakenet_init = false;
    afe_cfg->vad_init = true;
    afe_cfg->vad_mode = VAD_MODE_1;
    afe_cfg->vad_min_noise_ms = 200;
    afe_cfg->agc_init = true;
    afe_cfg->agc_mode = AFE_AGC_MODE_WEBRTC;
    afe_cfg->agc_compression_gain_db = 9;
    afe_cfg->aec_init = false;
    afe_cfg->afe_perferred_core = 1;
    afe_cfg->memory_alloc_mode = AFE_MEMORY_ALLOC_MORE_PSRAM;

    s_afe_handle = esp_afe_handle_from_config(afe_cfg);
    s_afe_data = s_afe_handle->create_from_config(afe_cfg);
    afe_config_free(afe_cfg);

    if (!s_afe_data) {
        ESP_LOGE(TAG, "Не удалось создать экземпляр AFE");
        return ESP_FAIL;
    }

    esp_err_t mww_ret = mww_runner_init();
    if (mww_ret != ESP_OK) {
        ESP_LOGE(TAG, "Не удалось инициализировать microWakeWord");
        return mww_ret;
    }

    xTaskCreatePinnedToCore(afe_feed_task, "afe_feed", 4096, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(afe_fetch_task, "afe_fetch", 10240, NULL, 5, NULL, 1);
    return ESP_OK;
}