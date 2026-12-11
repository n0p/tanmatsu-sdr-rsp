idf_component_register(
    SRCS "src/rspdx.c" "src/rspdx_tune.c" "src/rspdx_usb.c" "src/fw_pps.c"
    INCLUDE_DIRS "src"
    REQUIRES sdr_source usb log esp_timer freertos
)
