
# -------------------------------------------------------
# Component
# -------------------------------------------------------

idf_component_register(
    SRCS
        "main.c"
        "shared_state.c"
        "gauge_ui.c"
        "afr.c"
        "gps.c"
        "sensors.c"
        "speedo.c"
        "brightness.c"
        "demo.c"
        "ui_state.c"
        "cpu_stats.c"
        "debug_log.c"
        "voice_alert.c"
        "ui_offset.c"
        "wifi_files.c"
        "debug_level.c"
        "timezone.c"
        "odo_set.c"
        "display_units.c"
        "day_night.c"
        # SquareLine export - keep in step with ui/CMakeLists.txt after each re-export
        "ui/ui.c"
        "ui/ui_helpers.c"
        "ui/screens/ui_BootScreen.c"
        "ui/screens/ui_MainSpeedo.c"
        "ui/screens/ui_RPMAFR.c"
        "ui/screens/ui_SetOdo.c"
        "ui/screens/ui_Settings1.c"
        "ui/screens/ui_Settings2.c"
        "ui/screens/ui_Settings3.c"
        "ui/images/ui_img_bootscreen_png.c"
        "ui/images/ui_img_gauge_background_png.c"
        "ui/images/ui_img_gauge_backgroundkm_png.c"
        "ui/images/ui_img_gauge_needle_png.c"
        "ui/images/ui_img_tach_background_800_png.c"
        "ui/images/ui_img_tach_scale_800_low_png.c"
        "ui/images/ui_img_tach_scale_800_high_png.c"
        "ui/images/ui_img_thermometer_icon_dm_png.c"
        "ui/fonts/ui_font_DIN_1451__96.c"
        "ui/fonts/ui_font_DIN_1451_Mittelschrift_.c"
        "ui/fonts/ui_font_DSGE7_Classic_24.c"
        "ui/fonts/ui_font_DSGE7_Classic_48.c"
        "ui/fonts/ui_font_DSGE7_Classic_80.c"
        "ui/fonts/ui_font_DSGE7_Classic_140.c"
        "odometer/odometer.c"
        "gps_wrap/gps_wrapper.cpp"


    INCLUDE_DIRS 
        "./ui"
        "./odometer"
        "./gps_wrap"
        "."

    EMBED_FILES
        "audio/check_engine_temp_16k_stereo.pcm"
)
