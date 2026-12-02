#include <math.h>
#include <stdio.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_spiffs.h"
#include "nvs_flash.h"

#include "audio_hal.h"
#include "wake_afe.h"
#include "wifi_net.h"

static const char *TAG = "JARVIS_MAIN";

static esp_err_t mount_spiffs(void)
{
    esp_vfs_spiffs_conf_t conf = {
        .base_path = "/spiffs",
        .partition_label = "storage",
        .max_files = 5,
        .format_if_mount_failed = false,
    };
    esp_err_t err = esp_vfs_spiffs_register(&conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Ошибка монтирования SPIFFS: %s", esp_err_to_name(err));
        return err;
    }
    size_t total = 0, used = 0;
    esp_spiffs_info("storage", &total, &used);
    ESP_LOGI(TAG, "SPIFFS готов: %u / %u КБ", (unsigned)(used / 1024), (unsigned)(total / 1024));
    return ESP_OK;
}

// Колбэк Сборки 1: подтверждаем запись команды и выводим её параметры.
// В Сборке 2 сюда напрямую подключится jarvis_api_ask_voice_stream().
static void on_voice_command(const int16_t *pcm, size_t samples, uint32_t sample_rate)
{
    double sum_sq = 0.0;
    for (size_t i = 0; i < samples; i++) {
        double v = pcm[i];
        sum_sq += v * v;
    }
    double rms = (samples > 0) ? sqrt(sum_sq / (double)samples) : 0.0;

    ESP_LOGI(TAG, "Команда готова к отправке: %.2f сек | %u Б | RMS=%.1f | PSRAM=%u КБ | SRAM=%u КБ",
             (float)samples / (float)sample_rate,
             (unsigned)(samples * sizeof(int16_t)),
             rms,
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));

    audio_hal_enqueue_wav("/spiffs/chime_wake.wav");
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Запуск JarvisESP (Сборка 1) ===");
    ESP_LOGI(TAG, "Свободно: PSRAM=%u КБ, Internal RAM=%u КБ",
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(mount_spiffs());
    ESP_ERROR_CHECK(audio_hal_init());

    // Wi-Fi + проверка бэкенда + звуковое приветствие
    if (wifi_net_init_and_connect(15000) == ESP_OK) {
        if (wifi_net_check_backend_health()) {
            audio_hal_enqueue_wav("/spiffs/sys_ready.wav");
        } else {
            audio_hal_enqueue_wav("/spiffs/err_server.wav");
        }
    } else {
        audio_hal_enqueue_wav("/spiffs/err_wifi.wav");
    }

    audio_hal_wait_idle(10000);

    // Запуск оффлайн-распознавания "Джарвис"
    ESP_ERROR_CHECK(wake_afe_start(on_voice_command));
    ESP_LOGI(TAG, "Система в строю. Скажите \"Джарвис\"!");
}