idf_component_register(
    SRCS "app_main.c"
    INCLUDE_DIRS "."
    REQUIRES dsp_core audio_capture reporter calib nvs_flash esp_timer
)
