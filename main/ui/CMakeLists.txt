SET(SOURCES screens/ui_BootScreen.c
    screens/ui_MainSpeedo.c
    screens/ui_RPMAFR.c
    screens/ui_SetOdo.c
    screens/ui_Settings1.c
    screens/ui_Settings2.c
    screens/ui_Settings3.c
    ui.c
    components/ui_comp_hook.c
    ui_helpers.c
    ui_events.c
    images/ui_img_bootscreen_png.c
    images/ui_img_gauge_background_png.c
    images/ui_img_gauge_backgroundkm_png.c
    images/ui_img_gauge_needle_png.c
    images/ui_img_tach_background_800_png.c
    images/ui_img_tach_scale_800_low_png.c
    images/ui_img_tach_scale_800_high_png.c
    images/ui_img_thermometer_icon_dm_png.c
    fonts/ui_font_DIN_1451_Mittelschrift_.c
    fonts/ui_font_DIN_1451__96.c
    fonts/ui_font_DSGE7_Classic_140.c
    fonts/ui_font_DSGE7_Classic_48.c
    fonts/ui_font_DSGE7_Classic_80.c
    fonts/ui_font_DSGE7_Classic_24.c)

add_library(ui ${SOURCES})
