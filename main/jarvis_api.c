#include "jarvis_api.h"
#include "audio_hal.h"
#include "secrets.h"
#include "wifi_net.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "cJSON.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "mbedtls/base64.h"

static const char *TAG = "JARVIS_API";

#define API_TASK_STACK_BYTES            10240
#define API_TASK_PRIO                   5
#define API_HTTP_TIMEOUT_MS             45000
#define API_RX_CHUNK_BYTES              8192
#define API_TX_CHUNK_BYTES              8192
#define API_LINE_INIT_CAP               (64 * 1024)
#define API_LINE_MAX_CAP                (1536 * 1024)

// Умный keep-alive: пинг раз в 2 мин, пауза ночью (00:00–07:00) и после 2 ч простоя
#define API_KEEPALIVE_INTERVAL_SEC      120
#define API_KEEPALIVE_IDLE_OFF_SEC      (2 * 60 * 60)
#define API_KEEPALIVE_NIGHT_START_HOUR  0
#define API_KEEPALIVE_NIGHT_END_HOUR    7

#define MP_BOUNDARY                     "----JarvisESPBoundary7MA4YWxk"

typedef struct {
    int16_t *pcm;
    size_t samples;
    uint32_t sample_rate;
    bool in_dialogue;
} voice_job_t;

static QueueHandle_t s_job_q = NULL;
static volatile bool s_busy = false;
static volatile int64_t s_last_backend_ok_ms = 0;
static volatile int64_t s_last_user_activity_ms = 0;
static char s_session_id[96] = {0};
static jarvis_followup_cb_t s_followup_cb = NULL;

static inline void write_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static inline void write_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static inline uint16_t read_u16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void build_url(char *dst, size_t dst_sz, const char *path)
{
    size_t base_len = strlen(JARVIS_API_URL);
    bool base_slash = (base_len > 0 && JARVIS_API_URL[base_len - 1] == '/');
    bool path_slash = (path[0] == '/');

    if (base_slash && path_slash) {
        snprintf(dst, dst_sz, "%s%s", JARVIS_API_URL, path + 1);
    } else if (!base_slash && !path_slash) {
        snprintf(dst, dst_sz, "%s/%s", JARVIS_API_URL, path);
    } else {
        snprintf(dst, dst_sz, "%s%s", JARVIS_API_URL, path);
    }
}

static void build_wav_header(uint8_t hdr[44], uint32_t sample_rate,
                             uint16_t channels, uint16_t bits_per_sample,
                             uint32_t data_bytes)
{
    uint32_t byte_rate = sample_rate * channels * (bits_per_sample / 8);
    uint16_t block_align = channels * (bits_per_sample / 8);

    memcpy(hdr + 0, "RIFF", 4);
    write_u32_le(hdr + 4, 36 + data_bytes);
    memcpy(hdr + 8, "WAVE", 4);
    memcpy(hdr + 12, "fmt ", 4);
    write_u32_le(hdr + 16, 16);
    write_u16_le(hdr + 20, 1);
    write_u16_le(hdr + 22, channels);
    write_u32_le(hdr + 24, sample_rate);
    write_u32_le(hdr + 28, byte_rate);
    write_u16_le(hdr + 32, block_align);
    write_u16_le(hdr + 34, bits_per_sample);
    memcpy(hdr + 36, "data", 4);
    write_u32_le(hdr + 40, data_bytes);
}

static esp_err_t http_write_all(esp_http_client_handle_t client,
                                const uint8_t *buf, size_t len)
{
    size_t sent = 0;
    while (sent < len) {
        size_t chunk = len - sent;
        if (chunk > API_TX_CHUNK_BYTES) chunk = API_TX_CHUNK_BYTES;
        int w = esp_http_client_write(client, (const char *)(buf + sent), (int)chunk);
        if (w <= 0) {
            ESP_LOGE(TAG, "Ошибка отправки HTTP-данных (%u/%u)",
                     (unsigned)sent, (unsigned)len);
            return ESP_FAIL;
        }
        sent += (size_t)w;
    }
    return ESP_OK;
}

static void enqueue_wav_memory(const uint8_t *wav, size_t wav_len)
{
    if (wav_len < 44 || memcmp(wav, "RIFF", 4) != 0 || memcmp(wav + 8, "WAVE", 4) != 0) {
        ESP_LOGW(TAG, "Некорректный WAV-чанк (%u Б)", (unsigned)wav_len);
        return;
    }

    uint16_t channels = 1;
    uint32_t sample_rate = 22050;
    uint16_t bits = 16;
    const uint8_t *data_ptr = NULL;
    size_t data_len = 0;

    size_t off = 12;
    while (off + 8 <= wav_len) {
        uint32_t csize = read_u32_le(wav + off + 4);
        size_t avail = wav_len - (off + 8);

        if (memcmp(wav + off, "fmt ", 4) == 0 && csize >= 16 && avail >= 16) {
            channels = read_u16_le(wav + off + 10);
            sample_rate = read_u32_le(wav + off + 12);
            bits = read_u16_le(wav + off + 22);
        } else if (memcmp(wav + off, "data", 4) == 0) {
            data_ptr = wav + off + 8;
            data_len = (csize == 0 || csize > avail) ? avail : csize;
            break;
        }

        if (csize > avail) break;
        off += 8 + csize + (csize & 1);
    }

    if (!data_ptr || data_len < 2 || bits != 16 || (channels != 1 && channels != 2)) {
        ESP_LOGW(TAG, "Неподдерживаемый формат WAV: sr=%lu ch=%u bits=%u data=%u",
                 (unsigned long)sample_rate, channels, bits, (unsigned)data_len);
        return;
    }

    size_t frame_bytes = (size_t)channels * sizeof(int16_t);
    size_t aligned_bytes = (data_len / frame_bytes) * frame_bytes;
    size_t sample_count = aligned_bytes / sizeof(int16_t);

    int16_t *pcm = (int16_t *)heap_caps_malloc(aligned_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!pcm) {
        ESP_LOGE(TAG, "Нет PSRAM под PCM-чанк (%u Б)", (unsigned)aligned_bytes);
        return;
    }
    memcpy(pcm, data_ptr, aligned_bytes);

    ESP_LOGI(TAG, "TTS чанк -> очередь: %.2f сек (%lu Гц, %u ch, %u Б)",
             (float)sample_count / (float)(sample_rate * channels),
             (unsigned long)sample_rate, channels, (unsigned)aligned_bytes);

    esp_err_t err = audio_hal_enqueue_pcm(pcm, sample_count, sample_rate, (uint8_t)channels, true);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Не удалось поставить TTS-чанк в очередь: %s", esp_err_to_name(err));
        free(pcm);
    }
}

static bool extract_json_string_span(const char *json, const char *key,
                                     const char **out_start, size_t *out_len)
{
    char pattern[64];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *p = strstr(json, pattern);
    if (!p) return false;

    p += strlen(pattern);
    while (*p && (*p == ' ' || *p == '\t' || *p == ':')) p++;
    if (*p != '"') return false;
    p++;

    const char *start = p;
    while (*p && *p != '"') {
        if (*p == '\\' && *(p + 1)) p += 2;
        else p++;
    }
    if (*p != '"') return false;

    *out_start = start;
    *out_len = (size_t)(p - start);
    return true;
}

static bool handle_audio_line_fast(const char *line)
{
    const char *b64 = NULL;
    size_t b64_len = 0;

    if (!extract_json_string_span(line, "audio_wav_base64", &b64, &b64_len) &&
        !extract_json_string_span(line, "audio_b64", &b64, &b64_len)) {
        return false;
    }
    if (b64_len == 0) return true;

    size_t dec_cap = (b64_len * 3) / 4 + 8;
    uint8_t *wav_buf = (uint8_t *)heap_caps_malloc(dec_cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!wav_buf) {
        ESP_LOGE(TAG, "Нет PSRAM под Base64 декодирование (%u Б)", (unsigned)dec_cap);
        return true;
    }

    size_t dec_len = 0;
    int rc = mbedtls_base64_decode(wav_buf, dec_cap, &dec_len,
                                   (const unsigned char *)b64, b64_len);
    if (rc == 0 && dec_len > 0) {
        enqueue_wav_memory(wav_buf, dec_len);
    } else {
        ESP_LOGW(TAG, "Ошибка mbedtls_base64_decode: rc=%d (len=%u)", rc, (unsigned)b64_len);
    }

    free(wav_buf);
    return true;
}

static void execute_device_actions(cJSON *actions)
{
    if (!cJSON_IsArray(actions)) return;

    cJSON *item = NULL;
    cJSON_ArrayForEach(item, actions) {
        cJSON *act = cJSON_GetObjectItem(item, "action");
        if (!cJSON_IsString(act)) act = cJSON_GetObjectItem(item, "type");
        if (!cJSON_IsString(act)) continue;

        const char *name = act->valuestring;
        if (strcmp(name, "set_volume") == 0) {
            cJSON *val = cJSON_GetObjectItem(item, "value");
            if (!cJSON_IsNumber(val)) val = cJSON_GetObjectItem(item, "volume");
            if (cJSON_IsNumber(val)) {
                audio_hal_set_volume(val->valueint);
                ESP_LOGI(TAG, "Действие: громкость = %d%%", val->valueint);
            }
        } else if (strcmp(name, "volume_up") == 0) {
            int cur = audio_hal_get_volume();
            int step = cJSON_IsNumber(cJSON_GetObjectItem(item, "step"))
                           ? cJSON_GetObjectItem(item, "step")->valueint : 15;
            audio_hal_set_volume(cur + step);
        } else if (strcmp(name, "volume_down") == 0) {
            int cur = audio_hal_get_volume();
            int step = cJSON_IsNumber(cJSON_GetObjectItem(item, "step"))
                           ? cJSON_GetObjectItem(item, "step")->valueint : 15;
            audio_hal_set_volume(cur - step);
        } else {
            ESP_LOGI(TAG, "device_action \"%s\" -> для Сборки 3 / DS18B20", name);
        }
    }
}

typedef struct {
    bool got_audio;
    bool got_error;
    bool expect_followup;
} stream_state_t;

static void handle_ndjson_line(const char *line, stream_state_t *st)
{
    while (*line == ' ' || *line == '\t' || *line == '\r') line++;
    if (*line == '\0') return;

    if (strstr(line, "\"audio_wav_base64\"") != NULL ||
        strstr(line, "\"audio_b64\"") != NULL) {
        if (handle_audio_line_fast(line)) {
            st->got_audio = true;
            return;
        }
    }

    cJSON *root = cJSON_Parse(line);
    if (!root) {
        ESP_LOGW(TAG, "Не удалось разобрать NDJSON-строку: %.120s", line);
        return;
    }

    cJSON *type = cJSON_GetObjectItem(root, "type");
    const char *t = cJSON_IsString(type) ? type->valuestring : "";

    if (strcmp(t, "transcript") == 0) {
        cJSON *txt = cJSON_GetObjectItem(root, "text");
        if (!cJSON_IsString(txt)) txt = cJSON_GetObjectItem(root, "transcript");
        ESP_LOGI(TAG, "STT: \"%s\"", cJSON_IsString(txt) ? txt->valuestring : "");
    } else if (strcmp(t, "meta") == 0) {
        cJSON *sid = cJSON_GetObjectItem(root, "session_id");
        if (cJSON_IsString(sid) && sid->valuestring[0] != '\0') {
            strncpy(s_session_id, sid->valuestring, sizeof(s_session_id) - 1);
            s_session_id[sizeof(s_session_id) - 1] = '\0';
        }
        cJSON *fu = cJSON_GetObjectItem(root, "expect_followup");
        if (!cJSON_IsBool(fu)) fu = cJSON_GetObjectItem(root, "dialogue_active");
        if (cJSON_IsBool(fu)) {
            st->expect_followup = cJSON_IsTrue(fu);
        }

        cJSON *reply = cJSON_GetObjectItem(root, "reply");
        if (!cJSON_IsString(reply)) reply = cJSON_GetObjectItem(root, "reply_text");
        if (!cJSON_IsString(reply)) reply = cJSON_GetObjectItem(root, "text");
        if (cJSON_IsString(reply)) {
            ESP_LOGI(TAG, "LLM: \"%s\" (followup=%d, sid=%s)",
                     reply->valuestring, st->expect_followup,
                     s_session_id[0] ? s_session_id : "-");
        }

        cJSON *music = cJSON_GetObjectItem(root, "music");
        if (cJSON_IsObject(music)) {
            cJSON *act = cJSON_GetObjectItem(music, "action");
            cJSON *artist = cJSON_GetObjectItem(music, "artist");
            cJSON *title = cJSON_GetObjectItem(music, "title");
            ESP_LOGI(TAG, "Музыка из meta: action=%s | %s - %s (плеер подключим в Сборке 3)",
                     cJSON_IsString(act) ? act->valuestring : "-",
                     cJSON_IsString(artist) ? artist->valuestring : "",
                     cJSON_IsString(title) ? title->valuestring : "");
        }

        execute_device_actions(cJSON_GetObjectItem(root, "device_actions"));
    } else if (strcmp(t, "error") == 0) {
        cJSON *msg = cJSON_GetObjectItem(root, "message");
        if (!cJSON_IsString(msg)) msg = cJSON_GetObjectItem(root, "detail");
        ESP_LOGE(TAG, "Ошибка от бэкенда: %s", cJSON_IsString(msg) ? msg->valuestring : "unknown");
        st->got_error = true;
    } else if (strcmp(t, "done") == 0) {
        ESP_LOGI(TAG, "Поток ответа завершён (done)");
    } else {
        ESP_LOGI(TAG, "NDJSON [%s]: %.200s", t, line);
    }

    cJSON_Delete(root);
}

static void process_voice_job(const voice_job_t *job)
{
    if (!wifi_net_is_connected()) {
        ESP_LOGW(TAG, "Нет Wi-Fi — запрос отменён");
        audio_hal_enqueue_wav("/spiffs/err_wifi.wav");
        return;
    }

    int64_t t0 = esp_timer_get_time();

    char url[256];
    build_url(url, sizeof(url), "/api/ask_voice/stream");

    char client_state[256];
    snprintf(client_state, sizeof(client_state),
             "{\"volume\":%d,\"muted\":false,\"music_playing\":false,\"pc_audio_active\":false}",
             audio_hal_get_volume());

    char prefix[1024];
    int p_len = 0;
    if (s_session_id[0] != '\0') {
        p_len += snprintf(prefix + p_len, sizeof(prefix) - p_len,
                          "--" MP_BOUNDARY "\r\n"
                          "Content-Disposition: form-data; name=\"session_id\"\r\n\r\n"
                          "%s\r\n", s_session_id);
    }
    p_len += snprintf(prefix + p_len, sizeof(prefix) - p_len,
                      "--" MP_BOUNDARY "\r\n"
                      "Content-Disposition: form-data; name=\"in_dialogue\"\r\n\r\n"
                      "%s\r\n"
                      "--" MP_BOUNDARY "\r\n"
                      "Content-Disposition: form-data; name=\"client_state\"\r\n\r\n"
                      "%s\r\n"
                      "--" MP_BOUNDARY "\r\n"
                      "Content-Disposition: form-data; name=\"file\"; filename=\"command.wav\"\r\n"
                      "Content-Type: audio/wav\r\n\r\n",
                      job->in_dialogue ? "true" : "false",
                      client_state);

    const char *suffix = "\r\n--" MP_BOUNDARY "--\r\n";
    size_t suffix_len = strlen(suffix);
    uint32_t pcm_bytes = (uint32_t)(job->samples * sizeof(int16_t));
    int total_len = p_len + 44 + (int)pcm_bytes + (int)suffix_len;

    uint8_t wav_hdr[44];
    build_wav_header(wav_hdr, job->sample_rate, 1, 16, pcm_bytes);

    esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = API_HTTP_TIMEOUT_MS,
        .buffer_size = 8192,
        .buffer_size_tx = 8192,
        .keep_alive_enable = true,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) {
        ESP_LOGE(TAG, "esp_http_client_init failed");
        audio_hal_enqueue_wav("/spiffs/err_server.wav");
        return;
    }

    esp_http_client_set_header(client, "X-API-Key", JARVIS_API_KEY);
    esp_http_client_set_header(client, "Content-Type",
                               "multipart/form-data; boundary=" MP_BOUNDARY);
    esp_http_client_set_header(client, "Accept", "application/x-ndjson");

    ESP_LOGI(TAG, "Отправка POST %s (%d Б, in_dialogue=%d)...",
             url, total_len, job->in_dialogue);

    esp_err_t err = esp_http_client_open(client, total_len);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Не удалось открыть соединение: %s", esp_err_to_name(err));
        esp_http_client_cleanup(client);
        audio_hal_enqueue_wav("/spiffs/err_server.wav");
        return;
    }

    err = http_write_all(client, (const uint8_t *)prefix, (size_t)p_len);
    if (err == ESP_OK) err = http_write_all(client, wav_hdr, sizeof(wav_hdr));
    if (err == ESP_OK) err = http_write_all(client, (const uint8_t *)job->pcm, pcm_bytes);
    if (err == ESP_OK) err = http_write_all(client, (const uint8_t *)suffix, suffix_len);

    if (err != ESP_OK) {
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        audio_hal_enqueue_wav("/spiffs/err_server.wav");
        return;
    }

    int64_t content_len = esp_http_client_fetch_headers(client);
    int status = esp_http_client_get_status_code(client);
    ESP_LOGI(TAG, "Ответ сервера: HTTP %d (content_len=%lld, за %lld мс)",
             status, (long long)content_len, (long long)((esp_timer_get_time() - t0) / 1000));

    if (status < 200 || status >= 300) {
        char err_body[256] = {0};
        int r = esp_http_client_read(client, err_body, sizeof(err_body) - 1);
        if (r > 0) err_body[r] = '\0';
        ESP_LOGE(TAG, "HTTP %d body: %s", status, err_body);
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        audio_hal_enqueue_wav("/spiffs/err_server.wav");
        return;
    }

    s_last_backend_ok_ms = esp_timer_get_time() / 1000;

    size_t line_cap = API_LINE_INIT_CAP;
    size_t line_len = 0;
    char *line_buf = (char *)heap_caps_malloc(line_cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    char *rx_buf = (char *)heap_caps_malloc(API_RX_CHUNK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    stream_state_t st = {0};

    if (!line_buf || !rx_buf) {
        ESP_LOGE(TAG, "Не хватило PSRAM под буферы NDJSON");
        free(line_buf);
        free(rx_buf);
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        audio_hal_enqueue_wav("/spiffs/err_server.wav");
        return;
    }

    while (true) {
        int r = esp_http_client_read(client, rx_buf, API_RX_CHUNK_BYTES);
        if (r < 0) {
            ESP_LOGE(TAG, "Ошибка чтения потока: r=%d", r);
            st.got_error = true;
            break;
        }
        if (r == 0) break;

        if (line_len + (size_t)r + 1 > line_cap) {
            size_t new_cap = line_cap * 2;
            while (new_cap < line_len + (size_t)r + 1) new_cap *= 2;
            if (new_cap > API_LINE_MAX_CAP) {
                ESP_LOGE(TAG, "NDJSON-строка превысила лимит %u Б", (unsigned)API_LINE_MAX_CAP);
                st.got_error = true;
                break;
            }
            char *grown = (char *)heap_caps_realloc(line_buf, new_cap,
                                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!grown) {
                ESP_LOGE(TAG, "Не удалось расширить буфер NDJSON до %u Б", (unsigned)new_cap);
                st.got_error = true;
                break;
            }
            line_buf = grown;
            line_cap = new_cap;
        }

        size_t prev_len = line_len;
        memcpy(line_buf + line_len, rx_buf, (size_t)r);
        line_len += (size_t)r;
        line_buf[line_len] = '\0';

        char *scan = line_buf;
        char *search = line_buf + prev_len;
        char *nl = NULL;
        while ((nl = strchr(search, '\n')) != NULL) {
            *nl = '\0';
            handle_ndjson_line(scan, &st);
            scan = nl + 1;
            search = scan;
        }

        size_t rem = (size_t)(line_buf + line_len - scan);
        if (rem > 0 && scan != line_buf) {
            memmove(line_buf, scan, rem);
        }
        line_len = rem;
        line_buf[line_len] = '\0';
    }

    if (line_len > 0) {
        handle_ndjson_line(line_buf, &st);
    }

    free(line_buf);
    free(rx_buf);
    esp_http_client_close(client);
    esp_http_client_cleanup(client);

    s_last_backend_ok_ms = esp_timer_get_time() / 1000;

    ESP_LOGI(TAG, "Запрос завершён за %lld мс (audio=%d, err=%d, followup=%d)",
             (long long)((esp_timer_get_time() - t0) / 1000),
             st.got_audio, st.got_error, st.expect_followup);

    if (st.got_error && !st.got_audio) {
        audio_hal_enqueue_wav("/spiffs/err_server.wav");
    }

    if (s_followup_cb && st.expect_followup) {
        audio_hal_wait_idle(20000);
        s_followup_cb(true);
    }
}

static void api_worker_task(void *arg)
{
    (void)arg;
    voice_job_t job;
    while (true) {
        if (xQueueReceive(s_job_q, &job, portMAX_DELAY) == pdTRUE) {
            s_busy = true;
            process_voice_job(&job);
            free(job.pcm);
            s_busy = false;
        }
    }
}

static bool is_keepalive_night_hours(int *out_hour, int *out_min)
{
    time_t now = 0;
    time(&now);
    if (now < 1700000000) {
        // Время по SNTP ещё не синхронизировано
        return false;
    }
    struct tm tm_now = {0};
    localtime_r(&now, &tm_now);
    if (out_hour) *out_hour = tm_now.tm_hour;
    if (out_min) *out_min = tm_now.tm_min;
    return (tm_now.tm_hour >= API_KEEPALIVE_NIGHT_START_HOUR &&
            tm_now.tm_hour < API_KEEPALIVE_NIGHT_END_HOUR);
}

static bool ping_health_once(int timeout_ms)
{
    if (!wifi_net_is_connected()) return false;

    char url[256];
    build_url(url, sizeof(url), "/health");

    int64_t t0 = esp_timer_get_time();
    esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_GET,
        .timeout_ms = timeout_ms,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };
    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) return false;

    esp_http_client_set_header(client, "X-API-Key", JARVIS_API_KEY);
    esp_err_t err = esp_http_client_perform(client);
    int status = (err == ESP_OK) ? esp_http_client_get_status_code(client) : -1;
    esp_http_client_cleanup(client);

    int64_t ms = (esp_timer_get_time() - t0) / 1000;
    if (err == ESP_OK && status >= 200 && status < 300) {
        s_last_backend_ok_ms = esp_timer_get_time() / 1000;
        ESP_LOGI(TAG, "Health OK: HTTP %d за %lld мс", status, (long long)ms);
        return true;
    }

    ESP_LOGW(TAG, "Health fail за %lld мс: err=%s HTTP=%d",
             (long long)ms, esp_err_to_name(err), status);
    return false;
}

static void health_warmup_task(void *arg)
{
    (void)arg;

    // Ждём появления Wi-Fi, даже если роутер ответил позже таймаута при старте
    while (!wifi_net_is_connected()) {
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    s_last_user_activity_ms = esp_timer_get_time() / 1000;

    // 1. Первичный прогрев контейнера при включении (до 2 попыток по 45 с)
    for (int attempt = 1; attempt <= 2; attempt++) {
        if (ping_health_once(45000)) break;
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    // 2. Периодический keep-alive: выкл ночью (00:00–07:00) и после 2 часов простоя
#if API_KEEPALIVE_INTERVAL_SEC > 0
    int pause_reason = 0; // 0=активен, 1=ночь, 2=простой > 2ч
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(10000));
        if (!wifi_net_is_connected() || s_busy) continue;

        int cur_h = -1, cur_m = -1;
        if (is_keepalive_night_hours(&cur_h, &cur_m)) {
            if (pause_reason != 1) {
                ESP_LOGI(TAG, "Keep-alive на паузе: ночной режим (%02d:%02d, тихо 00:00-07:00)",
                         cur_h, cur_m);
                pause_reason = 1;
            }
            continue;
        }

        int64_t now_ms = esp_timer_get_time() / 1000;
        if ((now_ms - s_last_user_activity_ms) >= (int64_t)API_KEEPALIVE_IDLE_OFF_SEC * 1000) {
            if (pause_reason != 2) {
                ESP_LOGI(TAG, "Keep-alive на паузе: простой более 2 часов");
                pause_reason = 2;
            }
            continue;
        }

        if (pause_reason != 0) {
            ESP_LOGI(TAG, "Keep-alive возобновлён");
            pause_reason = 0;
        }

        if ((now_ms - s_last_backend_ok_ms) >= (int64_t)API_KEEPALIVE_INTERVAL_SEC * 1000) {
            ping_health_once(35000);
        }
    }
#else
    vTaskDelete(NULL);
#endif
}

esp_err_t jarvis_api_init(jarvis_followup_cb_t followup_cb)
{
    s_followup_cb = followup_cb;
    s_job_q = xQueueCreate(1, sizeof(voice_job_t));
    if (!s_job_q) return ESP_ERR_NO_MEM;

    BaseType_t ok = xTaskCreatePinnedToCore(
        api_worker_task, "jarvis_api", API_TASK_STACK_BYTES,
        NULL, API_TASK_PRIO, NULL, 0);
    return (ok == pdPASS) ? ESP_OK : ESP_FAIL;
}

esp_err_t jarvis_api_submit_voice(const int16_t *pcm, size_t samples,
                                  uint32_t sample_rate, bool in_dialogue)
{
    if (!s_job_q || !pcm || samples == 0) return ESP_ERR_INVALID_ARG;
    if (s_busy) {
        ESP_LOGW(TAG, "Предыдущий запрос ещё выполняется, новая команда пропущена");
        return ESP_ERR_INVALID_STATE;
    }

    size_t bytes = samples * sizeof(int16_t);
    int16_t *copy = (int16_t *)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!copy) return ESP_ERR_NO_MEM;
    memcpy(copy, pcm, bytes);

    s_last_user_activity_ms = esp_timer_get_time() / 1000;

    voice_job_t job = {
        .pcm = copy,
        .samples = samples,
        .sample_rate = sample_rate,
        .in_dialogue = in_dialogue,
    };

    if (xQueueSend(s_job_q, &job, 0) != pdTRUE) {
        free(copy);
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

bool jarvis_api_is_busy(void)
{
    return s_busy;
}

void jarvis_api_start_health_warmup(void)
{
    xTaskCreatePinnedToCore(health_warmup_task, "health_warm", 6144, NULL, 3, NULL, 0);
}