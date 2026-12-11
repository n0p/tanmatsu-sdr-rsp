idf_build_get_property(idf_target IDF_TARGET)

set(extra_requires "")
if(DEFINED ENV{SDRPLAY} AND "$ENV{SDRPLAY}" STREQUAL "1")
	list(APPEND extra_requires esp_rspdx)
endif()

idf_component_register(
	SRCS
		"main.c"
		"radio.c"
		"dsp.c"
		"capture.c"
		"audio.c"
		"console.c"
		"decoder.c"
		"follow.c"
		"aprs_app.c"
		"wfm_app.c"
		"calllog.c"
		"digi_app.c"
		"memory.c"
		"ui.c"
		"recfmt.c"
		"rec.c"
		"leds.c"
		"battery.c"
		"msglog.c"
		"shot.c"
	PRIV_REQUIRES
		esp_lcd
		fatfs
		wear_levelling
		nvs_flash
		badge-bsp
		sdr_source
		aprs_rx
		wfm_rds
		nxdn_rx
		p25_rx
		dstar_rx
		ysf_rx
		m17_rx
		codec2
		dmr_vocoder
		imbe_vocoder
		dstar_vocoder
		dmr_rx
		tetra_rx
		tetra_ul
		tetra_codec
		esp_timer
		esp_driver_i2s
		esp_driver_gpio
		esp_driver_usb_serial_jtag
		esp_driver_sdmmc
		sdmmc
		esp_hw_support
		opus
		${extra_requires}
	INCLUDE_DIRS
		"."
)

idf_build_set_property(COMPILE_OPTIONS "-Wno-error=unused-variable" APPEND)
idf_build_set_property(COMPILE_OPTIONS "-Wno-error=unused-const-variable" APPEND)

# The decoder panel lines are fixed-width and meant to be cut off at the panel edge.
set_source_files_properties(decoder.c PROPERTIES COMPILE_OPTIONS "-Wno-format-truncation")
# File names and notices: the buffers are sized for the values that occur, not for INT_MIN.
set_source_files_properties(rec.c console.c msglog.c shot.c PROPERTIES COMPILE_OPTIONS "-Wno-format-truncation")
