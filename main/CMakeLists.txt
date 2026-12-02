idf_component_register(
    SRCS
        "main.c"
        "audio_hal.c"
        "wifi_net.c"
        "wake_afe.c"
    INCLUDE_DIRS "."
)

spiffs_create_partition_image(storage ../spiffs_data FLASH_IN_PROJECT)