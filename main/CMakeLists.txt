
idf_component_register(
    SRCS
        "main.c"
        "audio_hal.c"
        "wifi_net.c"
        "wake_afe.c"
        "mww_runner.cc"
        "jarvis_api.c"

    INCLUDE_DIRS
        "."

    EMBED_FILES
        "jarvis_ru.tflite"
)

spiffs_create_partition_image(storage ../spiffs_data FLASH_IN_PROJECT)
