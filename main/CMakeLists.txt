
# -------------------------------------------------------
# SquareLine Studio export (main/ui/)
# -------------------------------------------------------
# Picked up by folder, so a re-export that adds, renames or drops a screen,
# image or font needs no change here. CONFIGURE_DEPENDS makes the build notice
# new or deleted files without a manual reconfigure.
#
# Images or fonts SquareLine no longer uses stay on disk after an export and
# still get compiled, but cost no flash: the linker drops anything nothing
# refers to.
#
# Left out on purpose:
#   ui/ui_events.c      SquareLine's empty event stubs. The real handlers live
#                       in our own files (ui_state.c etc.), and compiling both
#                       would clash.
#   ui/components/      empty leftover from the LVGL 8 export.
#   ui/CMakeLists.txt   SquareLine's own build file - not used.
#
# ESP-IDF also reads this file once in CMake "script mode" (to collect
# component requirements), where CONFIGURE_DEPENDS is not allowed.
if(CMAKE_SCRIPT_MODE_FILE)
    set(UI_GLOB_FLAGS "")
else()
    set(UI_GLOB_FLAGS CONFIGURE_DEPENDS)
endif()
file(GLOB UI_SRCS ${UI_GLOB_FLAGS}
    "${CMAKE_CURRENT_SOURCE_DIR}/ui/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/ui/screens/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/ui/images/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/ui/fonts/*.c"
)
list(FILTER UI_SRCS EXCLUDE REGEX "/ui/ui_events\\.c$")

# -------------------------------------------------------
# Component
# -------------------------------------------------------

idf_component_register(
    SRCS
        "main.c"
        "shared_state.c"
        "gauge_ui.c"
        "afr.c"
        "afr_display.c"
        "gps.c"
        "gps_display.c"
        "sensors.c"
        "engine_display.c"
        "speedo.c"
        "headlights.c"
        "brightness.c"
        "ui_state.c"
        "cpu_stats.c"
        "debug_log.c"
        "health.c"
        "voice_alert.c"
        "ui_offset.c"
        "wifi_files.c"
        "debug_level.c"
        "fuel_check.c"
        "timezone.c"
        "odo_set.c"
        "display_units.c"
        "day_night.c"
        "touch_timeout.c"
        "odometer/odometer.c"
        "gps_wrap/gps_wrapper.cpp"
        ${UI_SRCS}

    INCLUDE_DIRS
        "./ui"
        "./odometer"
        "./gps_wrap"
        "."

    EMBED_FILES
        "audio/check_engine_temp_16k_stereo.pcm"
)

# Sends the BSP's touch-chip I2C setup through main/touch_timeout.c, which adds
# a 50 ms limit to each touch read (it was "wait forever").
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_lcd_new_panel_io_i2c_v2"
                      "-Wl,-u,__wrap_esp_lcd_new_panel_io_i2c_v2")
