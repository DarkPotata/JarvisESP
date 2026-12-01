#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <dirent.h>
#include <sys/stat.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_spiffs.h"

#include "board_pins.h"

static const char *TAG = "JARVIS_INIT";

static void amp_mute_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_AMP_MUTE),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(PIN_AMP_MUTE, AMP_MUTE_LEVEL);
    ESP_LOGI(TAG, "AMP_MUTE (GPIO %d) -> HIGH (усилитель заглушен)", PIN_AMP_MUTE);
}

static void inspect_wav(const char *path, const char *name)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        ESP_LOGW(TAG, "  %s: не удалось открыть", name);
        return;
    }

    uint8_t riff[12];
    if (fread(riff, 1, 12, f) != 12 || memcmp(riff, "RIFF", 4) != 0 || memcmp(riff + 8, "WAVE", 4) != 0) {
        ESP_LOGW(TAG, "  %s: невалидный WAV-заголовок!", name);
        fclose(f);
        return;
    }

    uint16_t audio_fmt = 0, channels = 0, bits = 0;
    uint32_t sample_rate = 0, data_bytes = 0;

    while (!feof(f)) {
        uint8_t chunk_hdr[8];
        if (fread(chunk_hdr, 1, 8, f) != 8) break;

        uint32_t chunk_size = (uint32_t)chunk_hdr[4]
                            | ((uint32_t)chunk_hdr[5] << 8)
                            | ((uint32_t)chunk_hdr[6] << 16)
                            | ((uint32_t)chunk_hdr[7] << 24);

        if (memcmp(chunk_hdr, "fmt ", 4) == 0 && chunk_size >= 16) {
            uint8_t fmt[16];
            if (fread(fmt, 1, 16, f) == 16) {
                audio_fmt   = fmt[0] | (fmt[1] << 8);
                channels    = fmt[2] | (fmt[3] << 8);
                sample_rate = (uint32_t)fmt[4] | ((uint32_t)fmt[5] << 8)
                            | ((uint32_t)fmt[6] << 16) | ((uint32_t)fmt[7] << 24);
                bits        = fmt[14] | (fmt[15] << 8);
            }
            if (chunk_size > 16) fseek(f, chunk_size - 16, SEEK_CUR);
        } else if (memcmp(chunk_hdr, "data", 4) == 0) {
            data_bytes = chunk_size;
            break;
        } else {
            fseek(f, chunk_size + (chunk_size & 1), SEEK_CUR);
        }
    }

    fclose(f);
    ESP_LOGI(TAG, "  %-20s | fmt=%u | %" PRIu32 " Hz | %uch | %u-bit | PCM=%" PRIu32 " B",
             name, audio_fmt, sample_rate, channels, bits, data_bytes);
}

static void check_spiffs_sounds(void)
{
    esp_vfs_spiffs_conf_t conf = {
        .base_path = "/spiffs",
        .partition_label = "storage",
        .max_files = 5,
        .format_if_mount_failed = false,
    };

    esp_err_t ret = esp_vfs_spiffs_register(&conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Ошибка монтирования SPIFFS: %s", esp_err_to_name(ret));
        return;
    }

    size_t total = 0, used = 0;
    esp_spiffs_info(conf.partition_label, &total, &used);
    ESP_LOGI(TAG, "SPIFFS смонтирован: занято %u / %u КБ", (unsigned)(used / 1024), (unsigned)(total / 1024));

    DIR *dir = opendir("/spiffs");
    if (!dir) {
        ESP_LOGE(TAG, "Не удалось открыть /spiffs");
        return;
    }

    int count = 0;
    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        char full_path[300];
        snprintf(full_path, sizeof(full_path), "/spiffs/%s", entry->d_name);
        inspect_wav(full_path, entry->d_name);
        count++;
    }
    closedir(dir);
    ESP_LOGI(TAG, "Найдено файлов в /spiffs: %d", count);
}

void app_main(void)
{
    ESP_LOGI(TAG, ">>> APP_MAIN START <<<");

    vTaskDelay(pdMS_TO_TICKS(1000));

    ESP_LOGI(TAG, ">>> BEFORE AMP MUTE <<<");
    amp_mute_init();

    ESP_LOGI(TAG, ">>> BEFORE MEMORY CHECK <<<");

    uint32_t flash_size = 0;
    esp_err_t err = esp_flash_get_size(NULL, &flash_size);

    ESP_LOGI(TAG, "Flash result: %s", esp_err_to_name(err));

    size_t psram_size = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    size_t internal_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);

    ESP_LOGI(TAG, "Flash: %" PRIu32 " MB", flash_size / (1024 * 1024));
    ESP_LOGI(TAG, "PSRAM: %u MB", (unsigned)(psram_size / (1024 * 1024)));
    ESP_LOGI(TAG, "Internal RAM: %u KB", (unsigned)(internal_free / 1024));

    ESP_LOGI(TAG, ">>> BEFORE SPIFFS <<<");
    check_spiffs_sounds();

    ESP_LOGI(TAG, ">>> APP_MAIN FINISHED <<<");
}