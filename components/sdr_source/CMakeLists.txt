if(DEFINED ENV{SDRPLAY} AND "$ENV{SDRPLAY}" STREQUAL "1")
    # The network source (components-sdrplay/sdrplay_net) provides the sdr_* symbols.
    idf_component_register(INCLUDE_DIRS "include")
else()
    idf_component_register(
        SRCS "sdr_source_rtl.c"
        INCLUDE_DIRS "include"
        REQUIRES esp_rtl_sdr
    )
endif()
